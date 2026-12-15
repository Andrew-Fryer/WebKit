// Copyright (C) 2008-2023, 2026 Apple Inc. All rights reserved.
// Copyright (C) 2008 Cameron Zwarich <cwzwarich@uwaterloo.ca>
// Copyright (C) 2012 Igalia, S.L.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
//
// 1.  Redistributions of source code must retain the above copyright
//     notice, this list of conditions and the following disclaimer.
// 2.  Redistributions in binary form must reproduce the above copyright
//     notice, this list of conditions and the following disclaimer in the
//     documentation and/or other materials provided with the distribution.
// 3.  Neither the name of Apple Inc. ("Apple") nor the names of
//     its contributors may be used to endorse or promote products derived
//     from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY APPLE AND ITS CONTRIBUTORS "AS IS" AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
// WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
// DISCLAIMED. IN NO EVENT SHALL APPLE OR ITS CONTRIBUTORS BE LIABLE FOR ANY
// DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
// (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
// ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
// THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

internal import JSCSwiftBoundary

// MARK: CallArguments

extension CallArguments {
    init(
        _ generator: inout BytecodeGenerator,
        _ argumentsNode: ArgumentsNode?,
        additionalArguments: UInt32 = 0,
        in context: inout GeneratorContext
    ) {
        self.argumentsNode = argumentsNode
        // 'this' register.
        var argumentCountIncludingThis = 1 + Int(additionalArguments)
        var node = argumentsNode?.listNode
        while let current = node {
            argumentCountIncludingThis += 1
            node = generator.argumentListNode(current).next
        }

        assert(JSC.stackAlignmentRegisters() == 2)
        var argvSize = argumentCountIncludingThis
        if (Int(callFrameHeaderSizeInRegisters) + argvSize) % Int(JSC.stackAlignmentRegisters()) != 0 {
            argvSize += 1
        }
        // For stackOffset adjustment case.
        argvSize += 1

        // Do not initialize index 0. The temporaries are consecutive locals, the first allocated the lowest, so the
        // range is its highest register and its count, and a call makes no array of them.
        // One more for the alignment register below.
        var last: RegisterID?
        var count = 0
        generator.newTemporaries(argvSize - 1, in: &context) { register in
            assert(last.map { register.index == $0.index - 1 } ?? true)
            last = register
            count += 1
        }
        var top = generator.unwrap(last)
        // Every one is retained before the alignment register below is allocated, since that allocation reclaims
        // temporaries nothing retains.
        for distance in 0..<count {
            generator.scratch.value.registers.retainUse(top.localBelow(distance))
        }

        // We initialize 0 based on offset. And adjust m_argv based on that.
        if (-top.index + callFrameHeaderSizeInRegisters) % Int32(JSC.stackAlignmentRegisters()) != 0 {
            let first = generator.newTemporary(in: &context)
            assert(first.index == top.index - 1)
            generator.scratch.value.registers.retainUse(first)
            top = first
            count += 1
        }
        precondition(argumentCountIncludingThis <= count)
        highest = top
        registerCount = count
        argumentCount = argumentCountIncludingThis
    }

    // Releases every allocated register. Mutating rather than consuming so a `defer` can call
    // it (a defer may not consume a noncopyable value it captures).
    mutating func release(in generator: inout BytecodeGenerator) {
        for distance in 0..<registerCount {
            generator.scratch.value.registers.releaseUse(highest.localBelow(distance))
        }
        registerCount = 0
    }
}

// MARK: Constants

extension BytecodeGenerator {
    // The register of constant pool entry `index`.
    @inline(always)
    private func constantRegister(_ index: UInt32) -> RegisterID {
        scratch.value.registers.constant(Int(index), JSC.VirtualRegister(FirstConstantRegisterIndex + Int32(index)))
    }

    mutating func addConstantIndex(in context: inout GeneratorContext) -> UInt32 {
        let index = UInt32(nextConstantOffset)
        _ = scratch.value.registers.newConstant(JSC.VirtualRegister(FirstConstantRegisterIndex + nextConstantOffset))
        nextConstantOffset += 1
        return index
    }

    mutating func addConstant(_ identifier: JSC.Identifier, in context: inout GeneratorContext) -> UInt32 {
        addConstant(key: key(of: identifier, in: &context), in: &context)
    }

    // The same, for a name whose key the caller has (a variable's).
    mutating func addConstant(key: IdentifierKey, in context: inout GeneratorContext) -> UInt32 {
        if let lastIdentifierConstant, lastIdentifierConstant.key == key {
            return lastIdentifierConstant.index
        }
        let index: UInt32
        switch scratch.value.identifierMap.probe(for: key) {
        case .found(let position):
            index = scratch.value.identifierMap.value(at: position)
        case .absent(let slot):
            index = context.addIdentifier(key.contextKey)
            scratch.value.identifierMap.append(key, index, at: slot)
        }
        lastIdentifierConstant = (key: key, index: index)
        return index
    }

    // We can't hash JSValue(), so we use a dedicated data member to cache it.
    mutating func addConstantEmptyValue(in context: inout GeneratorContext) -> RegisterID {
        if let emptyValueRegister {
            return emptyValueRegister
        }
        let index = addConstantIndex(in: &context)
        let added = context.addConstant(GeneratorContext.encodedEmpty(), .Other)
        assert(added == index)
        let register = constantRegister(index)
        emptyValueRegister = register
        return register
    }

    mutating func addConstantValue(
        _ value: JSC.JSGenValue,
        _ representation: JSC.SourceCodeRepresentation = .Other,
        in context: inout GeneratorContext
    ) -> RegisterID {
        if value.isEmpty() {
            return addConstantEmptyValue(in: &context)
        }

        let value = representation == .Double ? GeneratorContext.encodedAsDoubleIfInt32(value) : value
        let key = ConstantKey(encodedValue: UInt64(bitPattern: value.bits()), representation: representation)
        switch scratch.value.jsValueMap.probe(for: key) {
        case .found(let position):
            return constantRegister(scratch.value.jsValueMap.value(at: position))
        case .absent(let slot):
            let index = addConstantIndex(in: &context)
            scratch.value.jsValueMap.append(key, index, at: slot)
            let added = context.addConstant(value, representation)
            assert(added == index)
            return constantRegister(index)
        }
    }

    @discardableResult
    mutating func moveLinkTimeConstant(_ dst: RegisterID?, _ type: JSC.LinkTimeConstant, in context: inout GeneratorContext) -> RegisterID {
        let constant: RegisterID
        let key = LinkTimeConstantKey(rawValue: Int32(type.rawValue))
        switch scratch.value.linkTimeConstantRegisters.probe(for: key) {
        case .found(let position):
            constant = scratch.value.linkTimeConstantRegisters.value(at: position)
        case .absent(let slot):
            let index = addConstantIndex(in: &context)
            let added = context.addLinkTimeConstant(type)
            assert(added == index)
            constant = constantRegister(index)
            scratch.value.linkTimeConstantRegisters.append(key, constant, at: slot)
        }
        guard let dst else {
            return constant
        }
        return move(dst, constant, in: &context) ?? constant
    }

    @discardableResult
    mutating func moveEmptyValue(_ dst: RegisterID?, in context: inout GeneratorContext) -> RegisterID {
        let emptyValue = addConstantEmptyValue(in: &context)
        scratch.value.registers.retainUse(emptyValue)
        defer { scratch.value.registers.releaseUse(emptyValue) }
        return move(dst, emptyValue, in: &context) ?? emptyValue
    }

    mutating func addStringConstant(_ identifier: JSC.Identifier, in context: inout GeneratorContext) -> JSC.JSGenValue {
        let key = key(of: identifier, in: &context)
        switch scratch.value.stringMap.probe(for: key) {
        case .found(let position):
            return context.constantValue(scratch.value.stringMap.value(at: position).virtualRegister)
        case .absent(let slot):
            let string = context.makeString(identifier)
            let constant = addConstantValue(string, in: &context)
            scratch.value.stringMap.append(key, constant, at: slot)
            return string
        }
    }

    // The JSCellButterfly holding the elements of a constant array literal keeps them alive, so they do not need constant
    // registers: the VM's string for the name, which is the string constant where the generator already has one.
    mutating func stringForArrayBufferElement(_ identifier: JSC.Identifier, in context: inout GeneratorContext) -> JSC.JSGenValue {
        var existing = GeneratorContext.encodedEmpty()
        if let constant = scratch.value.stringMap[key(of: identifier, in: &context)] {
            existing = context.constantValue(constant.virtualRegister)
        }
        return context.stringForArrayBufferElement(identifier, existing)
    }

    mutating func addBigIntConstant(
        _ identifier: JSC.Identifier,
        radix: UInt8,
        sign: Bool,
        in context: inout GeneratorContext
    ) -> JSC.JSGenValue {
        let key = BigIntKey(identifier: key(of: identifier, in: &context), radix: radix, sign: sign)
        switch scratch.value.bigIntMap.probe(for: key) {
        case .found(let position):
            return context.constantValue(scratch.value.bigIntMap.value(at: position).virtualRegister)
        case .absent(let slot):
            let bigInt = context.makeBigInt(identifier, radix, sign)
            let constant = addConstantValue(bigInt, in: &context)
            scratch.value.bigIntMap.append(key, constant, at: slot)
            return bigInt
        }
    }

    // The template strings appended to the context so far become the descriptor; the context keeps the descriptor
    // set and the per-end-offset map.
    mutating func addTemplateObjectConstant(endOffset: Int32, in context: inout GeneratorContext) -> RegisterID {
        let index = addConstantIndex(in: &context)
        let added = context.takeTemplateStringsAsConstant(endOffset)
        assert(added == index)
        return constantRegister(index)
    }

    // MARK: Loads

    @discardableResult
    mutating func emitLoad(_ dst: RegisterID?, _ value: Bool, in context: inout GeneratorContext) -> RegisterID? {
        emitLoad(dst, GeneratorContext.encodedBoolean(value), in: &context)
    }

    // The constant's own register in the pool, added on first use: a load with no destination.
    mutating func loadConstant(_ identifier: JSC.Identifier, in context: inout GeneratorContext) -> RegisterID {
        let key = key(of: identifier, in: &context)
        switch scratch.value.stringMap.probe(for: key) {
        case .found(let position):
            return scratch.value.stringMap.value(at: position)
        case .absent(let slot):
            let constant = addConstantValue(context.makeOwnedString(identifier), in: &context)
            scratch.value.stringMap.append(key, constant, at: slot)
            return constant
        }
    }

    mutating func loadConstant(
        _ value: JSC.JSGenValue,
        _ representation: JSC.SourceCodeRepresentation = .Other,
        in context: inout GeneratorContext
    ) -> RegisterID {
        addConstantValue(value, representation, in: &context)
    }

    @discardableResult
    mutating func emitLoad(_ dst: RegisterID?, _ identifier: JSC.Identifier, in context: inout GeneratorContext) -> RegisterID? {
        let constant = loadConstant(identifier, in: &context)
        if let dst {
            return move(dst, constant, in: &context)
        }
        return constant
    }

    @discardableResult
    mutating func emitLoad(
        _ dst: RegisterID?,
        _ value: JSC.JSGenValue,
        _ representation: JSC.SourceCodeRepresentation = .Other,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        let constant = loadConstant(value, representation, in: &context)
        if let dst {
            return move(dst, constant, in: &context)
        }
        return constant
    }

    @discardableResult
    mutating func emitLoad(
        _ dst: RegisterID?,
        excludedList: borrowing UniqueArray<JSC.Identifier>,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        for position in excludedList.indices {
            context.identifierListAppend(excludedList[position])
        }
        let setIndex = context.takeIdentifierListAsSetConstant()
        return emitLoad(dst, GeneratorContext.encodedNumber(setIndex), in: &context)
    }

    @discardableResult
    mutating func emitMove(_ dst: RegisterID, _ src: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        scratch.value.staticPropertyAnalyzer.mov(dst, src, sink: &sink, context: &context)
        if canDoPeepholeOptimization && sink.lastOpcodeID == OpMov.opcodeID {
            let op = OpMov.decode(at: sink.lastInstruction.offset, size: sink.lastInstruction.size, of: &sink, context: &context)
            if op.dst == dst.virtualRegister {
                rewind(in: &context)
            }
        }
        OpMov.emit(into: &sink, context: &context, dst: dst.virtualRegister, src: src.virtualRegister)
        return dst
    }
}

// MARK: Unary, binary and equality ops

extension BytecodeGenerator {
    // The template emitUnaryOp<UnaryOp>: the unary ops but op_negate, op_bitnot, op_to_number and op_to_numeric, chosen
    // by their opcode.
    @discardableResult
    mutating func emitUnaryOp(_ opcodeID: OpcodeID, dst: RegisterID, _ src: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        switch opcodeID {
        case OpNot.opcodeID:
            OpNot.emit(into: &sink, context: &context, dst: dst.virtualRegister, operand: src.virtualRegister)
        case OpToString.opcodeID:
            OpToString.emit(into: &sink, context: &context, dst: dst.virtualRegister, operand: src.virtualRegister)
        case OpTypeof.opcodeID:
            OpTypeof.emit(into: &sink, context: &context, dst: dst.virtualRegister, value: src.virtualRegister)
        case OpEqNull.opcodeID:
            OpEqNull.emit(into: &sink, context: &context, dst: dst.virtualRegister, operand: src.virtualRegister)
        case OpNeqNull.opcodeID:
            OpNeqNull.emit(into: &sink, context: &context, dst: dst.virtualRegister, operand: src.virtualRegister)
        case OpUnsigned.opcodeID:
            let profileIndex = context.addUnaryArithProfile()
            OpUnsigned.emit(
                into: &sink,
                context: &context,
                dst: dst.virtualRegister,
                operand: src.virtualRegister,
                profileIndex: profileIndex
            )
        default:
            preconditionFailure("not a unary op emitUnaryOp<> takes")
        }
        return dst
    }

    @discardableResult
    mutating func emitUnaryOp(
        _ opcodeID: OpcodeID,
        dst: RegisterID,
        _ src: RegisterID,
        _ type: JSC.ResultType,
        in context: inout GeneratorContext
    ) -> RegisterID {
        switch opcodeID {
        case OpNot.opcodeID:
            emitUnaryOp(OpNot.opcodeID, dst: dst, src, in: &context)
        case OpNegate.opcodeID:
            let profileIndex = context.addUnaryArithProfile()
            OpNegate.emit(
                into: &sink,
                context: &context,
                dst: dst.virtualRegister,
                operand: src.virtualRegister,
                profileIndex: profileIndex,
                resultType: type
            )
        case OpBitnot.opcodeID:
            let profileIndex = context.addUnaryArithProfile()
            OpBitnot.emit(
                into: &sink,
                context: &context,
                dst: dst.virtualRegister,
                operand: src.virtualRegister,
                profileIndex: profileIndex
            )
        case OpToNumber.opcodeID:
            let profileIndex = context.addUnaryArithProfile()
            OpToNumber.emit(
                into: &sink,
                context: &context,
                dst: dst.virtualRegister,
                operand: src.virtualRegister,
                profileIndex: profileIndex
            )
        case OpToNumeric.opcodeID:
            let profileIndex = context.addUnaryArithProfile()
            OpToNumeric.emit(
                into: &sink,
                context: &context,
                dst: dst.virtualRegister,
                operand: src.virtualRegister,
                profileIndex: profileIndex
            )
        default:
            assertionFailure("not a unary op")
        }
        return dst
    }

    // The template emitBinaryOp<BinaryOp>: the instruction alone, with the arith profile the op takes. The ops that take
    // one take it here, in emission order.
    @discardableResult
    mutating func emitBinaryOpInstruction(
        _ opcodeID: OpcodeID,
        dst: RegisterID,
        _ src1: RegisterID,
        _ src2: RegisterID,
        _ types: JSC.OperandTypes = JSC.OperandTypes(),
        in context: inout GeneratorContext
    ) -> RegisterID {
        let (target, lhs, rhs) = (dst.virtualRegister, src1.virtualRegister, src2.virtualRegister)
        switch opcodeID {
        case OpAdd.opcodeID:
            let profileIndex = context.addBinaryArithProfile()
            OpAdd.emit(into: &sink, context: &context, dst: target, lhs: lhs, rhs: rhs, profileIndex: profileIndex, operandTypes: types)
        case OpMul.opcodeID:
            let profileIndex = context.addBinaryArithProfile()
            OpMul.emit(into: &sink, context: &context, dst: target, lhs: lhs, rhs: rhs, profileIndex: profileIndex, operandTypes: types)
        case OpSub.opcodeID:
            let profileIndex = context.addBinaryArithProfile()
            OpSub.emit(into: &sink, context: &context, dst: target, lhs: lhs, rhs: rhs, profileIndex: profileIndex, operandTypes: types)
        case OpDiv.opcodeID:
            let profileIndex = context.addBinaryArithProfile()
            OpDiv.emit(into: &sink, context: &context, dst: target, lhs: lhs, rhs: rhs, profileIndex: profileIndex, operandTypes: types)
        case OpBitand.opcodeID:
            let profileIndex = context.addBinaryArithProfile()
            OpBitand.emit(into: &sink, context: &context, dst: target, lhs: lhs, rhs: rhs, profileIndex: profileIndex, operandTypes: types)
        case OpBitor.opcodeID:
            let profileIndex = context.addBinaryArithProfile()
            OpBitor.emit(into: &sink, context: &context, dst: target, lhs: lhs, rhs: rhs, profileIndex: profileIndex, operandTypes: types)
        case OpBitxor.opcodeID:
            let profileIndex = context.addBinaryArithProfile()
            OpBitxor.emit(into: &sink, context: &context, dst: target, lhs: lhs, rhs: rhs, profileIndex: profileIndex, operandTypes: types)
        case OpLshift.opcodeID:
            let profileIndex = context.addBinaryArithProfile()
            OpLshift.emit(into: &sink, context: &context, dst: target, lhs: lhs, rhs: rhs, profileIndex: profileIndex)
        case OpRshift.opcodeID:
            let profileIndex = context.addBinaryArithProfile()
            OpRshift.emit(into: &sink, context: &context, dst: target, lhs: lhs, rhs: rhs, profileIndex: profileIndex)
        case OpEq.opcodeID:
            OpEq.emit(into: &sink, context: &context, dst: target, lhs: lhs, rhs: rhs)
        case OpNeq.opcodeID:
            OpNeq.emit(into: &sink, context: &context, dst: target, lhs: lhs, rhs: rhs)
        case OpStricteq.opcodeID:
            OpStricteq.emit(into: &sink, context: &context, dst: target, lhs: lhs, rhs: rhs)
        case OpNstricteq.opcodeID:
            OpNstricteq.emit(into: &sink, context: &context, dst: target, lhs: lhs, rhs: rhs)
        case OpLess.opcodeID:
            OpLess.emit(into: &sink, context: &context, dst: target, lhs: lhs, rhs: rhs)
        case OpLesseq.opcodeID:
            OpLesseq.emit(into: &sink, context: &context, dst: target, lhs: lhs, rhs: rhs)
        case OpGreater.opcodeID:
            OpGreater.emit(into: &sink, context: &context, dst: target, lhs: lhs, rhs: rhs)
        case OpGreatereq.opcodeID:
            OpGreatereq.emit(into: &sink, context: &context, dst: target, lhs: lhs, rhs: rhs)
        case OpBelow.opcodeID:
            OpBelow.emit(into: &sink, context: &context, dst: target, lhs: lhs, rhs: rhs)
        case OpBeloweq.opcodeID:
            OpBeloweq.emit(into: &sink, context: &context, dst: target, lhs: lhs, rhs: rhs)
        case OpMod.opcodeID:
            OpMod.emit(into: &sink, context: &context, dst: target, lhs: lhs, rhs: rhs)
        case OpPow.opcodeID:
            OpPow.emit(into: &sink, context: &context, dst: target, lhs: lhs, rhs: rhs)
        case OpUrshift.opcodeID:
            OpUrshift.emit(into: &sink, context: &context, dst: target, lhs: lhs, rhs: rhs)
        default:
            preconditionFailure("not a binary op")
        }
        return dst
    }

    // The emitBinaryOp taking an OpcodeID, with its peepholes: `typeof x < "u"` and `typeof x > "u"`, and an add of the
    // empty string, which becomes a conversion.
    @discardableResult
    mutating func emitBinaryOp(
        _ opcodeID: OpcodeID,
        dst: RegisterID,
        _ src1: RegisterID,
        _ src2: RegisterID,
        _ types: JSC.OperandTypes = JSC.OperandTypes(),
        in context: inout GeneratorContext
    ) -> RegisterID {
        switch opcodeID {
        case OpLess.opcodeID:
            if tryEmitTypeofIsUndefinedForStringComparison(isNotTypeofUndefined: true, dst: dst, src1, src2, in: &context) {
                return dst
            }
        case OpGreater.opcodeID:
            if tryEmitTypeofIsUndefinedForStringComparison(isNotTypeofUndefined: false, dst: dst, src1, src2, in: &context) {
                return dst
            }
        case OpAdd.opcodeID:
            if isConstantEmptyString(src1, in: &context) {
                emitToPrimitive(dst, src2, in: &context)
                return emitToString(dst, dst, in: &context)
            }
            if isConstantEmptyString(src2, in: &context) {
                emitToPrimitive(dst, src1, in: &context)
                return emitToString(dst, dst, in: &context)
            }
        default:
            break
        }
        return emitBinaryOpInstruction(opcodeID, dst: dst, src1, src2, types, in: &context)
    }

    private func isConstantEmptyString(_ src: RegisterID, in context: inout GeneratorContext) -> Bool {
        src.virtualRegister.isConstant() && context.constantStringKind(src.virtualRegister) == .Empty
    }

    // We treat `typeof x > "u"` as `typeof x === "undefined`
    private mutating func tryEmitTypeofIsUndefinedForStringComparison(
        isNotTypeofUndefined: Bool,
        dst: RegisterID,
        _ src1: RegisterID,
        _ src2: RegisterID,
        in context: inout GeneratorContext
    ) -> Bool {
        guard canDoPeepholeOptimization, sink.lastOpcodeID == OpTypeof.opcodeID else {
            return false
        }

        let op = OpTypeof.decode(at: sink.lastInstruction.offset, size: sink.lastInstruction.size, of: &sink, context: &context)
        guard src1.virtualRegister == op.dst, scratch.value.registers.isTemporary(src1), src2.virtualRegister.isConstant(),
            context.constantStringKind(src2.virtualRegister) == .U
        else {
            return false
        }

        rewind(in: &context)
        if isNotTypeofUndefined {
            let temp = newRetainedTemporary(in: &context)
            defer { scratch.value.registers.releaseUse(temp) }
            OpTypeofIsUndefined.emit(into: &sink, context: &context, dst: temp.virtualRegister, operand: op.value)
            emitUnaryOp(OpNot.opcodeID, dst: dst, temp, in: &context)
        } else {
            OpTypeofIsUndefined.emit(into: &sink, context: &context, dst: dst.virtualRegister, operand: op.value)
        }
        return true
    }

    mutating func emitEqualityOpImpl(_ dst: RegisterID, _ src1: RegisterID, _ src2: RegisterID, in context: inout GeneratorContext) -> Bool
    {
        guard canDoPeepholeOptimization, sink.lastOpcodeID == OpTypeof.opcodeID else {
            return false
        }

        let op = OpTypeof.decode(at: sink.lastInstruction.offset, size: sink.lastInstruction.size, of: &sink, context: &context)
        guard src1.virtualRegister == op.dst, scratch.value.registers.isTemporary(src1), src2.virtualRegister.isConstant() else {
            return false
        }

        let (target, value) = (dst.virtualRegister, op.value)
        switch context.constantStringKind(src2.virtualRegister) {
        case .Undefined:
            rewind(in: &context)
            OpTypeofIsUndefined.emit(into: &sink, context: &context, dst: target, operand: value)
        case .Boolean:
            rewind(in: &context)
            OpIsBoolean.emit(into: &sink, context: &context, dst: target, operand: value)
        case .Number:
            rewind(in: &context)
            OpIsNumber.emit(into: &sink, context: &context, dst: target, operand: value)
        case .String:
            rewind(in: &context)
            OpIsCellWithType.emit(into: &sink, context: &context, dst: target, operand: value, type: JSC.StringType)
        case .Symbol:
            rewind(in: &context)
            OpIsCellWithType.emit(into: &sink, context: &context, dst: target, operand: value, type: JSC.SymbolType)
        case .BigInt:
            rewind(in: &context)
            OpIsCellWithType.emit(into: &sink, context: &context, dst: target, operand: value, type: JSC.HeapBigIntType)
        case .Object:
            rewind(in: &context)
            OpTypeofIsObject.emit(into: &sink, context: &context, dst: target, operand: value)
        case .Function:
            rewind(in: &context)
            OpTypeofIsFunction.emit(into: &sink, context: &context, dst: target, operand: value)
        default:
            return false
        }
        return true
    }
}

// MARK: Conversions

extension BytecodeGenerator {
    mutating func emitToObject(
        _ dst: RegisterID,
        _ src: RegisterID,
        message: JSC.Identifier,
        in context: inout GeneratorContext
    ) -> RegisterID {
        let messageIndex = addConstant(message, in: &context)
        let valueProfile = nextValueProfileIndex(in: &context)
        OpToObject.emit(
            into: &sink,
            context: &context,
            dst: dst.virtualRegister,
            operand: src.virtualRegister,
            message: messageIndex,
            valueProfile: valueProfile
        )
        return dst
    }

    @discardableResult
    mutating func emitToNumber(_ dst: RegisterID, _ src: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        emitUnaryOp(OpToNumber.opcodeID, dst: dst, src, JSC.ResultType.unknownType(), in: &context)
    }

    @discardableResult
    mutating func emitToNumeric(_ dst: RegisterID, _ src: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        emitUnaryOp(OpToNumeric.opcodeID, dst: dst, src, JSC.ResultType.unknownType(), in: &context)
    }

    @discardableResult
    mutating func emitToString(_ dst: RegisterID, _ src: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        emitUnaryOp(OpToString.opcodeID, dst: dst, src, in: &context)
    }

    mutating func emitTypeOf(_ dst: RegisterID, _ src: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        emitUnaryOp(OpTypeof.opcodeID, dst: dst, src, in: &context)
    }

    @discardableResult
    mutating func emitToThis(_ srcDst: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        let killed = kill(srcDst, in: &context)
        let valueProfile = nextValueProfileIndex(in: &context)
        OpToThis.emit(into: &sink, context: &context, srcDst: killed.virtualRegister, ecmaMode: ecmaMode, valueProfile: valueProfile)
        return srcDst
    }

    @discardableResult
    mutating func emitInc(_ srcDst: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        let profileIndex = context.addUnaryArithProfile()
        OpInc.emit(into: &sink, context: &context, srcDst: srcDst.virtualRegister, profileIndex: profileIndex)
        return srcDst
    }

    @discardableResult
    mutating func emitDec(_ srcDst: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        let profileIndex = context.addUnaryArithProfile()
        OpDec.emit(into: &sink, context: &context, srcDst: srcDst.virtualRegister, profileIndex: profileIndex)
        return srcDst
    }

    mutating func emitStrcat(_ dst: RegisterID, _ src: RegisterID, count: Int32, in context: inout GeneratorContext) -> RegisterID {
        OpStrcat.emit(into: &sink, context: &context, dst: dst.virtualRegister, src: src.virtualRegister, count: count)
        return dst
    }

    mutating func emitToPrimitive(_ dst: RegisterID, _ src: RegisterID, in context: inout GeneratorContext) {
        OpToPrimitive.emit(into: &sink, context: &context, dst: dst.virtualRegister, src: src.virtualRegister)
    }

    @discardableResult
    mutating func emitToPropertyKey(_ dst: RegisterID, _ src: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        OpToPropertyKey.emit(into: &sink, context: &context, dst: dst.virtualRegister, src: src.virtualRegister)
        return dst
    }

    @discardableResult
    mutating func emitToPropertyKeyOrNumber(_ dst: RegisterID, _ src: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        OpToPropertyKeyOrNumber.emit(into: &sink, context: &context, dst: dst.virtualRegister, src: src.virtualRegister)
        return dst
    }

    mutating func emitInstanceof(
        _ dst: RegisterID,
        value: RegisterID,
        constructor: RegisterID,
        hasInstanceOrPrototype: RegisterID,
        in context: inout GeneratorContext
    ) -> RegisterID {
        let hasInstanceValueProfile = nextValueProfileIndex(in: &context)
        let prototypeValueProfile = nextValueProfileIndex(in: &context)
        OpInstanceof.emit(
            into: &sink,
            context: &context,
            dst: dst.virtualRegister,
            value: value.virtualRegister,
            constructor: constructor.virtualRegister,
            hasInstanceOrPrototype: hasInstanceOrPrototype.virtualRegister,
            hasInstanceValueProfile: hasInstanceValueProfile,
            prototypeValueProfile: prototypeValueProfile
        )
        return dst
    }

    mutating func emitIdWithProfile(_ src: RegisterID, profile: JSC.SpeculatedType, in context: inout GeneratorContext) -> RegisterID {
        OpIdentityWithProfile.emit(
            into: &sink,
            context: &context,
            srcDst: src.virtualRegister,
            topProfile: UInt32(truncatingIfNeeded: profile >> 32),
            bottomProfile: UInt32(truncatingIfNeeded: profile)
        )
        return src
    }

    mutating func emitGetArgument(_ dst: RegisterID, index: Int32, in context: inout GeneratorContext) -> RegisterID {
        let valueProfile = nextValueProfileIndex(in: &context)
        // Including |this|.
        OpGetArgument.emit(into: &sink, context: &context, dst: dst.virtualRegister, index: index &+ 1, valueProfile: valueProfile)
        return dst
    }

    mutating func emitSuperSamplerBegin(in context: inout GeneratorContext) {
        OpSuperSamplerBegin.emit(into: &sink, context: &context)
    }

    mutating func emitSuperSamplerEnd(in context: inout GeneratorContext) {
        OpSuperSamplerEnd.emit(into: &sink, context: &context)
    }

    mutating func emitUnreachable(in context: inout GeneratorContext) {
        OpUnreachable.emit(into: &sink, context: &context)
    }

    mutating func emitProfileControlFlow(_ textOffset: Int32, in context: inout GeneratorContext) {
        if shouldEmitControlFlowProfilerHooks {
            precondition(textOffset >= 0)

            OpProfileControlFlow.emit(into: &sink, context: &context, textOffset: textOffset)
            context.addOpProfileControlFlowBytecodeOffset(UInt32(sink.lastInstruction.offset))
        }
    }
}

// MARK: Object, array and generator creation

extension BytecodeGenerator {
    mutating func emitCreateThis(_ dst: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        OpCreateThis.emit(into: &sink, context: &context, dst: dst.virtualRegister, callee: dst.virtualRegister, inlineCapacity: 0)
        scratch.value.staticPropertyAnalyzer.createThis(dst, instructionAt: sink.lastInstruction.offset)
        return dst
    }

    mutating func emitCreatePromise(_ dst: RegisterID, newTarget: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        OpCreatePromise.emit(into: &sink, context: &context, dst: dst.virtualRegister, callee: newTarget.virtualRegister)
        return dst
    }

    mutating func emitNewPromise(_ dst: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        OpNewPromise.emit(into: &sink, context: &context, dst: dst.virtualRegister)
        return dst
    }

    mutating func emitCreateGenerator(_ dst: RegisterID, newTarget: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        OpCreateGenerator.emit(into: &sink, context: &context, dst: dst.virtualRegister, callee: newTarget.virtualRegister)
        return dst
    }

    mutating func emitNewAsyncFunctionGenerator(_ dst: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        OpNewAsyncFunctionGenerator.emit(into: &sink, context: &context, dst: dst.virtualRegister)
        return dst
    }

    mutating func emitCreateAsyncGenerator(_ dst: RegisterID, newTarget: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        OpCreateAsyncGenerator.emit(into: &sink, context: &context, dst: dst.virtualRegister, callee: newTarget.virtualRegister)
        return dst
    }

    mutating func emitNewObject(_ dst: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        OpNewObject.emit(into: &sink, context: &context, dst: dst.virtualRegister, inlineCapacity: 0)
        scratch.value.staticPropertyAnalyzer.newObject(dst, instructionAt: sink.lastInstruction.offset, sink: &sink, context: &context)
        return dst
    }

    // `constantArray` is the constant the context made of the values appended to it (takeConstantArrayAsConstant):
    // the cell is new, so addConstantValue always adds it.
    mutating func emitNewArrayBuffer(
        _ dst: RegisterID,
        constantArray: UInt32,
        recommendedIndexingType: JSC.IndexingType,
        in context: inout GeneratorContext
    ) -> RegisterID {
        let index = addConstantIndex(in: &context)
        assert(index == constantArray)
        OpNewArrayBuffer.emit(
            into: &sink,
            context: &context,
            dst: dst.virtualRegister,
            immutableButterfly: constantRegister(index).virtualRegister,
            recommendedIndexingType: recommendedIndexingType
        )
        return dst
    }

    mutating func emitNewArrayWithSize(_ dst: RegisterID, length: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        OpNewArrayWithSize.emit(into: &sink, context: &context, dst: dst.virtualRegister, length: length.virtualRegister)
        return dst
    }

    mutating func emitNewArrayWithSpecies(
        _ dst: RegisterID,
        length: RegisterID,
        array: RegisterID,
        in context: inout GeneratorContext
    ) -> RegisterID {
        let valueProfile = nextValueProfileIndex(in: &context)
        OpNewArrayWithSpecies.emit(
            into: &sink,
            context: &context,
            dst: dst.virtualRegister,
            length: length.virtualRegister,
            array: array.virtualRegister,
            valueProfile: valueProfile
        )
        return dst
    }

    // `regExp` is the literal's cell (makeRegExp). The VM's RegExp cache gives two literals with the same pattern and
    // flags the same cell, so addConstantValue gives them one constant.
    mutating func emitNewRegExp(_ dst: RegisterID, _ regExp: JSC.JSGenValue, in context: inout GeneratorContext) -> RegisterID {
        let constant = addConstantValue(regExp, in: &context)
        OpNewRegExp.emit(into: &sink, context: &context, dst: dst.virtualRegister, regexp: constant.virtualRegister)
        return dst
    }
}

// MARK: Values the generator always has, and registers held for a node's code

extension BytecodeGenerator {
    // A value the generator always has (a register, node, label or try range); a missing one is a generator bug
    // and traps, naming the call site, since one helper serves every kind of value.
    @inline(always)
    func unwrap<Value>(_ value: Value?, file: StaticString = #fileID, line: UInt = #line) -> Value {
        guard let value else {
            preconditionFailure("a value the generator always has is missing", file: file, line: line)
        }
        return value
    }

    // The argument list node an argument list's link names; a link to any other node is a generator bug and traps.
    func argumentListNode(_ node: ExprID) -> ArgumentListNode {
        guard case .argumentList(let list) = arena.value[node].kind else {
            preconditionFailure("an argument list holds only argument list nodes")
        }
        return list
    }

    // Takes a reference on a register so it is not reused; pair with `release` where the register's use ends.
    @discardableResult
    mutating func retain(_ register: RegisterID?) -> RegisterID? {
        if let register {
            scratch.value.registers.retainUse(register)
        }
        return register
    }

    mutating func release(_ register: RegisterID?) {
        if let register {
            scratch.value.registers.releaseUse(register)
        }
    }

    @discardableResult
    mutating func emitLoadUndefined(_ dst: RegisterID?, in context: inout GeneratorContext) -> RegisterID? {
        emitLoad(dst, GeneratorContext.encodedUndefined(), in: &context)
    }
}

// MARK: Type checks, coercions and small emitters

extension BytecodeGenerator {
    @discardableResult
    mutating func emitIsCellWithType(
        _ dst: RegisterID,
        _ src: RegisterID,
        _ type: JSC.JSType,
        in context: inout GeneratorContext
    ) -> RegisterID {
        OpIsCellWithType.emit(
            into: &sink,
            context: &context,
            dst: dst.virtualRegister,
            operand: src.virtualRegister,
            type: type
        )
        return dst
    }

    @discardableResult
    mutating func emitIsObject(_ dst: RegisterID, _ src: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        OpIsObject.emit(into: &sink, context: &context, dst: dst.virtualRegister, operand: src.virtualRegister)
        return dst
    }

    @discardableResult
    mutating func emitIsCallable(_ dst: RegisterID, _ src: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        OpIsCallable.emit(into: &sink, context: &context, dst: dst.virtualRegister, operand: src.virtualRegister)
        return dst
    }

    @discardableResult
    mutating func emitIsConstructor(_ dst: RegisterID, _ src: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        OpIsConstructor.emit(into: &sink, context: &context, dst: dst.virtualRegister, operand: src.virtualRegister)
        return dst
    }

    @discardableResult
    mutating func emitIsUndefinedOrNull(_ dst: RegisterID, _ src: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        OpIsUndefinedOrNull.emit(into: &sink, context: &context, dst: dst.virtualRegister, operand: src.virtualRegister)
        return dst
    }

    @discardableResult
    mutating func emitIsEmpty(_ dst: RegisterID, _ src: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        OpIsEmpty.emit(into: &sink, context: &context, dst: dst.virtualRegister, operand: src.virtualRegister)
        return dst
    }

    mutating func emitRequireObjectCoercible(_ value: RegisterID, error: StaticErrorMessage, in context: inout GeneratorContext) {
        let target = newLabel()
        defer { sink.labels.releaseUse(target) }
        let boundTarget = sink.labels.bind(target)
        OpJnundefinedOrNull.emit(into: &sink, context: &context, value: value.virtualRegister, targetLabel: boundTarget)
        emitThrowTypeError(error, in: &context)
        emitLabel(target, in: &context)
    }

    mutating func emitRequireObjectCoercibleForDestructuring(
        _ value: RegisterID,
        propertyName: JSC.Identifier?,
        in context: inout GeneratorContext
    ) {
        let target = newLabel()
        defer { sink.labels.releaseUse(target) }
        let boundTarget = sink.labels.bind(target)
        OpJnundefinedOrNull.emit(into: &sink, context: &context, value: value.virtualRegister, targetLabel: boundTarget)

        if let propertyName, !propertyName.isNull() {
            // The message is a function of the name, so its constant is too: C++ builds and atomizes it again for
            // each pattern and finds the constant the first one added (m_stringMap, then m_jsValueMap).
            let name = key(of: propertyName, in: &context)
            switch scratch.value.destructuringErrorMessages.probe(for: name) {
            case .found(let position):
                let message = scratch.value.destructuringErrorMessages.value(at: position)
                OpThrowStaticError.emit(into: &sink, context: &context, message: message.virtualRegister, errorType: .TypeError)
            case .absent(let slot):
                if let errorMessage = Optional(fromCxx: context.destructuringErrorMessage(propertyName)) {
                    let message = loadConstant(errorMessage, in: &context)
                    scratch.value.destructuringErrorMessages.append(name, message, at: slot)
                    OpThrowStaticError.emit(into: &sink, context: &context, message: message.virtualRegister, errorType: .TypeError)
                } else {
                    emitThrowTypeError(.destructureNullOrUndefined, in: &context)
                }
            }
        } else {
            emitThrowTypeError(.destructureNullOrUndefined, in: &context)
        }

        emitLabel(target, in: &context)
    }

    @discardableResult
    mutating func emitRestParameter(_ result: RegisterID, numParametersToSkip: UInt32, in context: inout GeneratorContext) -> RegisterID {
        OpCreateRest.emit(into: &sink, context: &context, dst: result.virtualRegister, numParametersToSkip: numParametersToSkip)

        return result
    }

    mutating func emitReadOnlyExceptionIfNeeded(_ variable: Variable, in context: inout GeneratorContext) -> Bool {
        // If we're in strict mode, we always throw.
        // If we're not in strict mode, we throw for "const" variables but not the function callee.
        if ecmaMode.isStrict() || variable.isConst {
            emitThrowTypeError(message: context.readonlyPropertyWriteErrorMessage(), in: &context)
            return true
        }
        return false
    }

    @discardableResult
    mutating func emitArgumentCount(_ dst: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        OpArgumentCount.emit(into: &sink, context: &context, dst: dst.virtualRegister)
        return dst
    }

    @discardableResult
    mutating func emitThrowExpressionTooDeepException(in context: inout GeneratorContext) -> RegisterID? {
        // It would be nice to do an even better job of identifying exactly where the expression is.
        // And we could make the caller pass the node pointer in, if there was some way of getting
        // that from an arbitrary node. However, calling emitExpressionInfo without any useful data
        // is still good enough to get us an accurate line number.
        expressionTooDeep = true
        return newTemporary(in: &context)
    }

    mutating func emitSetFunctionName(_ value: RegisterID, _ name: JSC.Identifier, in context: inout GeneratorContext) {
        let temporary = newTemporary(in: &context)
        guard let name = emitLoad(temporary, name, in: &context) else {
            preconditionFailure("emitLoad into a register returns it")
        }
        scratch.value.registers.retainUse(name)
        defer { scratch.value.registers.releaseUse(name) }

        // FIXME: We should use an op_call to an internal function here instead.
        // https://bugs.webkit.org/show_bug.cgi?id=155547
        OpSetFunctionName.emit(into: &sink, context: &context, function: value.virtualRegister, name: name.virtualRegister)
    }

    mutating func emitSetFunctionName(_ value: RegisterID, _ name: RegisterID, in context: inout GeneratorContext) {
        // FIXME: We should use an op_call to an internal function here instead.
        // https://bugs.webkit.org/show_bug.cgi?id=155547
        OpSetFunctionName.emit(into: &sink, context: &context, function: value.virtualRegister, name: name.virtualRegister)
    }

    // Initialize object with generator fields (@generatorThis, @generatorNext, @generatorState, @generatorFrame)
    mutating func emitPutGeneratorFields(nextFunction: RegisterID, in context: inout GeneratorContext) {
        let generator = unwrap(generatorRegister)
        emitPutInternalField(generator, index: context.internalFieldIndex(.GeneratorNext), value: nextFunction, in: &context)

        // We do not store 'this' in arrow function within constructor,
        // because it might be not initialized, if super is called later.
        if !(isDerivedConstructorContext && parseMode == .AsyncArrowFunctionMode) {
            emitPutInternalField(generator, index: context.internalFieldIndex(.GeneratorThis), value: thisRegister, in: &context)
        }
    }

    mutating func emitPutAsyncGeneratorFields(nextFunction: RegisterID, in context: inout GeneratorContext) {
        assert(JSC.isAsyncGeneratorWrapperParseMode(parseMode))

        let generator = unwrap(generatorRegister)
        emitPutInternalField(generator, index: context.internalFieldIndex(.AsyncGeneratorNext), value: nextFunction, in: &context)
        emitPutInternalField(generator, index: context.internalFieldIndex(.AsyncGeneratorThis), value: thisRegister, in: &context)
    }

    mutating func expectedFunctionForIdentifier(_ identifier: JSC.Identifier, in context: inout GeneratorContext) -> ExpectedFunction {
        if shouldEmitDebugHooks {
            return .noExpectedFunction
        }
        let identifierKey = key(of: identifier, in: &context)
        if identifierKey == key(.object, in: &context) || identifierKey == key(.objectPrivateName, in: &context) {
            return .expectObjectConstructor
        }
        if identifierKey == key(.array, in: &context) || identifierKey == key(.arrayPrivateName, in: &context) {
            return .expectArrayConstructor
        }
        return .noExpectedFunction
    }

    func computeFeaturesForCallDirectEval() -> JSC.LexicallyScopedFeatures {
        var features = lexicallyScopedFeatures

        var index = scratch.value.lexicalScopeStack.count
        while index > 0 {
            index -= 1
            if scratch.value.lexicalScopeStack[index].isWithScope {
                features |= JSC.TaintedByWithScopeLexicallyScopedFeature
                break
            }
        }

        return features
    }
}

// MARK: Type profiler, debugger and shadow chicken hooks

extension BytecodeGenerator {
    private mutating func emitTypeProfilerExpressionInfo(
        startDivot: JSC.JSTextPosition,
        endDivot: JSC.JSTextPosition,
        in context: inout GeneratorContext
    ) {
        assert(shouldEmitTypeProfilerHooks)

        // Ranges are inclusive of their endpoints, AND 0 indexed.
        let start = UInt32(bitPattern: startDivot.offset)
        // End Ranges already go one past the inclusive range, so subtract 1.
        let end = UInt32(bitPattern: endDivot.offset) &- 1
        // Unsigned arithmetic: an instruction was just emitted, so the size is at least 1.
        let instructionOffset = context.position() &- 1
        context.addTypeProfilerExpressionInfo(instructionOffset, start, end)
    }

    // This doesn't emit expression info. If using this, make sure you shouldn't be emitting text offset.
    mutating func emitProfileType(_ registerToProfile: RegisterID?, _ flag: JSC.ProfileTypeBytecodeFlag, in context: inout GeneratorContext)
    {
        if !shouldEmitTypeProfilerHooks {
            return
        }

        guard let registerToProfile else {
            return
        }

        let type = resolveType(in: &context)
        OpProfileType.emit(
            into: &sink,
            context: &context,
            targetVirtualRegister: registerToProfile.virtualRegister,
            symbolTableOrScopeDepth: JSC.SymbolTableOrScopeDepth(),
            flag: flag,
            identifier: 0,
            resolveType: type
        )

        // Don't emit expression info for this version of profile type. This generally means
        // we're profiling information for something that isn't in the actual text of a JavaScript
        // program. For example, implicit return undefined from a function call.
    }

    // These variables are associated with variables in a program. They could be Locals, ResolvedClosureVar, or ClosureVar.
    mutating func emitProfileType(
        _ registerToProfile: RegisterID?,
        _ variable: Variable,
        startDivot: JSC.JSTextPosition,
        endDivot: JSC.JSTextPosition,
        in context: inout GeneratorContext
    ) {
        if !shouldEmitTypeProfilerHooks {
            return
        }

        guard let registerToProfile else {
            return
        }

        let flag: JSC.ProfileTypeBytecodeFlag
        let symbolTableOrScopeDepth: JSC.SymbolTableOrScopeDepth
        if variable.local != nil || variable.offset.isScope() {
            flag = JSC.ProfileTypeBytecodeLocallyResolved
            assert(variable.symbolTableConstantIndex != 0)
            symbolTableOrScopeDepth = .symbolTable(JSC.VirtualRegister(variable.symbolTableConstantIndex))
        } else {
            flag = JSC.ProfileTypeBytecodeClosureVar
            symbolTableOrScopeDepth = .scopeDepth(localScopeDepth)
        }

        let identifier = addConstant(key: variable.key, in: &context)
        let type = resolveType(in: &context)
        OpProfileType.emit(
            into: &sink,
            context: &context,
            targetVirtualRegister: registerToProfile.virtualRegister,
            symbolTableOrScopeDepth: symbolTableOrScopeDepth,
            flag: flag,
            identifier: identifier,
            resolveType: type
        )
        emitTypeProfilerExpressionInfo(startDivot: startDivot, endDivot: endDivot, in: &context)
    }

    mutating func emitProfileType(
        _ registerToProfile: RegisterID?,
        _ flag: JSC.ProfileTypeBytecodeFlag,
        startDivot: JSC.JSTextPosition,
        endDivot: JSC.JSTextPosition,
        in context: inout GeneratorContext
    ) {
        if !shouldEmitTypeProfilerHooks {
            return
        }

        guard let registerToProfile else {
            return
        }

        let type = resolveType(in: &context)
        OpProfileType.emit(
            into: &sink,
            context: &context,
            targetVirtualRegister: registerToProfile.virtualRegister,
            symbolTableOrScopeDepth: JSC.SymbolTableOrScopeDepth(),
            flag: flag,
            identifier: 0,
            resolveType: type
        )
        emitTypeProfilerExpressionInfo(startDivot: startDivot, endDivot: endDivot, in: &context)
    }

    // These are not associated with variables and don't have a global id.
    mutating func emitProfileType(
        _ registerToProfile: RegisterID?,
        startDivot: JSC.JSTextPosition,
        endDivot: JSC.JSTextPosition,
        in context: inout GeneratorContext
    ) {
        emitProfileType(
            registerToProfile,
            JSC.ProfileTypeBytecodeDoesNotHaveGlobalID,
            startDivot: startDivot,
            endDivot: endDivot,
            in: &context
        )
    }

    mutating func emitDebugHook(
        _ type: JSC.DebugHookType,
        _ position: JSC.JSTextPosition,
        data: RegisterID? = nil,
        in context: inout GeneratorContext
    ) {
        if !shouldEmitDebugHooks {
            return
        }

        if lastDebugHook.position == position && lastDebugHook.type == type {
            return
        }

        lastDebugHook.position = position
        lastDebugHook.type = type

        emitExpressionInfo(divot: position, divotStart: position, divotEnd: position, in: &context)

        let data = data ?? loadConstant(GeneratorContext.encodedUndefined(), in: &context)
        OpDebug.emit(into: &sink, context: &context, debugHookType: type, data: data.virtualRegister)
    }

    mutating func emitDebugHook(_ node: StmtID, data: RegisterID? = nil, in context: inout GeneratorContext) {
        // DebuggerStatementNode will output its own special debug hook.
        if case .debugger = arena.value[node].kind {
            return
        }

        emitDebugHook(JSC.WillExecuteStatement, arena.value[node].header.position, data: data, in: &context)
    }

    mutating func emitDebugHook(_ node: ExprID, data: RegisterID? = nil, in context: inout GeneratorContext) {
        emitDebugHook(JSC.WillExecuteStatement, arena.value[node].position, data: data, in: &context)
    }

    mutating func emitWillLeaveCallFrameDebugHook(in context: inout GeneratorContext) {
        emitDebugHook(JSC.WillLeaveCallFrame, scopeNode.header.position, in: &context)
    }

    mutating func emitLogShadowChickenPrologueIfNecessary(in context: inout GeneratorContext) {
        if !shouldEmitDebugHooks && !options.alwaysUseShadowChicken {
            return
        }
        let scope = unwrap(scopeRegister)
        OpLogShadowChickenPrologue.emit(into: &sink, context: &context, scope: scope.virtualRegister)
    }

    mutating func emitLogShadowChickenTailIfNecessary(in context: inout GeneratorContext) {
        if !shouldEmitDebugHooks && !options.alwaysUseShadowChicken {
            return
        }
        let scope = unwrap(scopeRegister)
        OpLogShadowChickenTail.emit(
            into: &sink,
            context: &context,
            thisValue: thisRegister.virtualRegister,
            scope: scope.virtualRegister
        )
    }
}
