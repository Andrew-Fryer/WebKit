// Copyright (C) 2026 Apple Inc. All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
// 1. Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright
//    notice, this list of conditions and the following disclaimer in the
//    documentation and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS''
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
// THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS
// BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
// THE POSSIBILITY OF SUCH DAMAGE.

// What the generated emitters (BytecodeEmitters.swift) need from the generator they write into. The encodings
// are BytecodeStructs.h's: an instruction is its opcode, prefixed by op_wide16 or op_wide32 when wide, then each
// operand in the size's width, little endian, as Fits<T, size>::convert in Fits.h encodes it.

internal import JSCSwiftBoundary

enum OpcodeSize: Int {
    case narrow = 1
    case wide16 = 2
    case wide32 = 4

    var bitWidth: Int { rawValue * 8 }

    // The offset of the first operand from the start of the instruction: the prefix, then the one-byte opcode.
    var firstOperandOffset: Int { self == .narrow ? 1 : 2 }

    init(ofInstructionStartingWith byte: UInt8) {
        switch byte {
        case OpcodeID.wide32.rawValue:
            self = .wide32
        case OpcodeID.wide16.rawValue:
            self = .wide16
        default:
            self = .narrow
        }
    }
}

extension Span where Element == UInt8 {
    // Whether the bytes are exactly one instruction of a bytecode opcode, read as Instruction.h's opcodeID() and
    // size() read one: what a sink checks before it stores an instruction, since appendInstruction takes bytes.
    // On the emitters' constant encodings it folds away; the span's reads check that a prefix is not the last byte,
    // and a prefix's opcode is not another prefix.
    @inline(always)
    var isOneInstruction: Bool {
        let size = OpcodeSize(ofInstructionStartingWith: self[0])
        let opcodeByte = self[size.firstOperandOffset - 1]
        guard let opcodeID = OpcodeID(rawValue: opcodeByte),
            size == .narrow || OpcodeSize(ofInstructionStartingWith: opcodeByte) == .narrow
        else {
            return false
        }
        return count == size.firstOperandOffset + opcodeID.length * size.rawValue
    }
}

// Where the emitters write. The bytes live in the sink's context, which every requirement takes `inout`: for the
// generator, the C++ BytecodeGeneratorContext on the entry's stack, which lives for the call (a stored `inout` is not a
// language feature), so the generator passes it to each call beside its sink, which holds the Swift state (labels, the
// last instruction).
protocol BytecodeInstructionSink: ~Copyable {
    // What a jump to a label not yet placed refers to the label by.
    associatedtype Label
    // What holds the instruction stream.
    associatedtype Context: ~Copyable

    // The offset the next instruction starts at.
    func instructionPosition(in context: inout Context) -> Int

    mutating func appendInstruction(_ bytes: Span<UInt8>, to context: inout Context)
    // Writes the low `size` bytes of `bits`, little-endian, at `offset`: one operand of the instruction starting at
    // `instructionOffset`, in the size it was emitted in.
    mutating func patchOperand(
        at offset: Int,
        ofInstructionAt instructionOffset: Int,
        bits: UInt32,
        size: OpcodeSize,
        in context: inout Context
    )
    func instructionByte(at offset: Int, in context: inout Context) -> UInt8

    mutating func recordOpcode(_ opcodeID: OpcodeID, size: OpcodeSize, in context: inout Context)
    mutating func addMetadata(for opcodeID: OpcodeID, in context: inout Context) -> UInt32
    mutating func setUsesCheckpoints(in context: inout Context)

    // Records that the jump starting at `instructionOffset`, an `opcodeID` emitted in `size`, targets `label`, which
    // patches it when placed.
    mutating func addUnresolvedJump(
        to label: Label,
        at instructionOffset: Int,
        opcodeID: OpcodeID,
        size: OpcodeSize,
        in context: inout Context
    )
}

// A jump target, as a label is bound when the jump is emitted.
enum BoundLabel<Label> {
    // A target relative to the jump.
    case offset(Int32)
    // A label already placed, at an offset in the instruction stream.
    case placed(at: Int)
    // A label not yet placed: written as 0 and patched when it is.
    case unplaced(Label)

    func relativeTarget(from instructionPosition: Int) -> Int32 {
        switch self {
        case .offset(let target):
            target
        case .placed(let location):
            Int32(truncatingIfNeeded: location - instructionPosition)
        case .unplaced:
            0
        }
    }
}

extension BytecodeInstructionSink where Self: ~Copyable {
    mutating func addUnresolvedJump(
        from label: BoundLabel<Label>,
        at instructionOffset: Int,
        opcodeID: OpcodeID,
        size: OpcodeSize,
        in context: inout Context
    ) {
        if case .unplaced(let label) = label {
            addUnresolvedJump(to: label, at: instructionOffset, opcodeID: opcodeID, size: size, in: &context)
        }
    }

    // Writes `value` over operand `index` of the instruction at `offset`, in the size it was emitted in, or the value
    // `fallback` gives when `value` does not fit that size.
    mutating func setOperand<Operand: BytecodeOperand>(
        _ value: Operand,
        index: Int,
        ofInstruction opcodeID: OpcodeID,
        at offset: Int,
        in context: inout Context,
        orElse fallback: () -> Operand
    ) {
        let size = instructionSize(at: offset, ofInstruction: opcodeID, in: &context)
        setOperand(value, index: index, ofInstructionAt: offset, size: size, in: &context, orElse: fallback)
    }

    // The same, for an instruction whose size the caller recorded when it was emitted: no read of its prefix.
    mutating func setOperand<Operand: BytecodeOperand>(
        _ value: Operand,
        index: Int,
        ofInstructionAt offset: Int,
        size: OpcodeSize,
        in context: inout Context,
        orElse fallback: () -> Operand
    ) {
        let operand = value.fits(in: size) ? value : fallback()
        patchOperand(
            at: offset + size.firstOperandOffset + index * size.rawValue,
            ofInstructionAt: offset,
            bits: operand.encoded(for: size),
            size: size,
            in: &context
        )
    }

    // The size of the instruction at `offset`, an `opcodeID`.
    func instructionSize(at offset: Int, ofInstruction opcodeID: OpcodeID, in context: inout Context) -> OpcodeSize {
        let size = OpcodeSize(ofInstructionStartingWith: instructionByte(at: offset, in: &context))
        assert(instructionByte(at: offset + size.firstOperandOffset - 1, in: &context) == opcodeID.rawValue)
        return size
    }

    // Operand `index` of the instruction at `offset`, emitted in `size`, as Fits<T, size>::convert reads it back.
    func operand<Operand: BytecodeOperand>(
        _ index: Int,
        ofInstructionAt offset: Int,
        size: OpcodeSize,
        in context: inout Context
    ) -> Operand {
        let start = offset + size.firstOperandOffset + index * size.rawValue
        var bits: UInt32 = 0
        for byte in 0..<size.rawValue {
            bits |= UInt32(instructionByte(at: start + byte, in: &context)) << (byte * 8)
        }
        return Operand.decoded(bits, size: size)
    }
}

// An operand type of BytecodeList.rb, encoded as Fits<T, size> encodes it.
protocol BytecodeOperand {
    // Fits<T, size>::check.
    func fits(in size: OpcodeSize) -> Bool
    // Fits<T, size>::convert, as the bits of the size's unsigned type.
    func encoded(for size: OpcodeSize) -> UInt32
    // The inverse Fits<T, size>::convert, from the bits of the size's unsigned type.
    static func decoded(_ bits: UInt32, size: OpcodeSize) -> Self
}

extension InlineArray where Element == UInt8 {
    @inline(always)
    mutating func storeOperand<Operand: BytecodeOperand>(_ operand: Operand, at index: Int, size: OpcodeSize) {
        let bits = operand.encoded(for: size)
        for byte in 0..<size.rawValue {
            self[index + byte] = UInt8(truncatingIfNeeded: bits >> (byte * 8))
        }
    }
}

// MARK: Integers

// An integer of the size's width is copied; another must be in the range of the size's type of its signedness.
extension BytecodeOperand where Self: FixedWidthInteger {
    func fits(in size: OpcodeSize) -> Bool {
        if Self.bitWidth == size.bitWidth {
            return true
        }
        let value = Int64(self)
        if Self.isSigned {
            return value >= -(1 << (size.bitWidth - 1)) && value < 1 << (size.bitWidth - 1)
        }
        return value < 1 << size.bitWidth
    }

    func encoded(for size: OpcodeSize) -> UInt32 {
        UInt32(truncatingIfNeeded: self) & UInt32(truncatingIfNeeded: (1 << size.bitWidth) - 1)
    }

    // Sign-extended from the size's width when signed, zero-extended when not.
    static func decoded(_ bits: UInt32, size: OpcodeSize) -> Self {
        guard Self.isSigned else {
            return Self(truncatingIfNeeded: bits)
        }
        let shift = UInt32(UInt32.bitWidth - size.bitWidth)
        return Self(truncatingIfNeeded: Int32(bitPattern: bits << shift) >> shift)
    }
}

extension UInt8: BytecodeOperand {}
extension UInt16: BytecodeOperand {}
extension UInt32: BytecodeOperand {}
extension Int8: BytecodeOperand {}
extension Int16: BytecodeOperand {}
extension Int32: BytecodeOperand {}

extension Bool: BytecodeOperand {
    func fits(in size: OpcodeSize) -> Bool {
        true
    }

    func encoded(for size: OpcodeSize) -> UInt32 {
        self ? 1 : 0
    }

    static func decoded(_ bits: UInt32, size: OpcodeSize) -> Self {
        UInt8(truncatingIfNeeded: bits) != 0
    }
}

// An enumeration is encoded as its underlying type.
extension BytecodeOperand where Self: RawRepresentable, RawValue: BytecodeOperand {
    func fits(in size: OpcodeSize) -> Bool {
        rawValue.fits(in: size)
    }

    func encoded(for size: OpcodeSize) -> UInt32 {
        rawValue.encoded(for: size)
    }

    static func decoded(_ bits: UInt32, size: OpcodeSize) -> Self {
        decodedEnumerator(RawValue.decoded(bits, size: size))
    }
}

private func decodedEnumerator<Enumeration: RawRepresentable>(_ rawValue: Enumeration.RawValue) -> Enumeration {
    guard let value = Enumeration(rawValue: rawValue) else {
        preconditionFailure("not an enumerator")
    }
    return value
}

extension JSC.DebugHookType: BytecodeOperand {}
extension JSC.ErrorTypeWithExtension: BytecodeOperand {}
extension JSC.JSType: BytecodeOperand {}
extension JSC.ProfileTypeBytecodeFlag: BytecodeOperand {}
extension JSC.ResolveType: BytecodeOperand {}

// MARK: Operand classes

// Narrow:
// -128..-1  local variables
//    0..15  arguments
//   16..127 constants
//
// Wide16:
// -2**15..-1  local variables
//      0..64  arguments
//     64..2**15-1 constants
extension JSC.VirtualRegister: BytecodeOperand {
    private static func firstConstantIndex(for size: OpcodeSize) -> Int32 {
        size == .narrow ? 16 : 64
    }

    func fits(in size: OpcodeSize) -> Bool {
        if size == .wide32 {
            return true
        }
        let firstConstantIndex = Self.firstConstantIndex(for: size)
        if isConstant() {
            return Int64(firstConstantIndex) + Int64(toConstantIndex()) < 1 << (size.bitWidth - 1)
        }
        return Int64(offset()) >= -(1 << (size.bitWidth - 1)) && offset() < firstConstantIndex
    }

    func encoded(for size: OpcodeSize) -> UInt32 {
        if size == .wide32 || !isConstant() {
            return offset().encoded(for: size)
        }
        return (Self.firstConstantIndex(for: size) + toConstantIndex()).encoded(for: size)
    }

    static func decoded(_ bits: UInt32, size: OpcodeSize) -> Self {
        let index = Int32.decoded(bits, size: size)
        guard size != .wide32 && index >= Self.firstConstantIndex(for: size) else {
            return Self(index)
        }
        return Self(index - Self.firstConstantIndex(for: size) + FirstConstantRegisterIndex)
    }
}

extension JSC.SymbolTableOrScopeDepth: BytecodeOperand {
    func fits(in size: OpcodeSize) -> Bool {
        raw().fits(in: size)
    }

    func encoded(for size: OpcodeSize) -> UInt32 {
        raw().encoded(for: size)
    }

    static func decoded(_ bits: UInt32, size: OpcodeSize) -> Self {
        Self.raw(UInt32.decoded(bits, size: size))
    }
}

extension JSC.GetPutInfo: BytecodeOperand {
    // isStrict, resolve type, initialization mode and resolve mode, as 0|0000|00|0.
    func fits(in size: OpcodeSize) -> Bool {
        if size == .wide32 {
            return true
        }
        return resolveType().rawValue < 1 << 4 && initializationMode().rawValue < 1 << 2 && resolveMode().rawValue < 1 << 1
    }

    func encoded(for size: OpcodeSize) -> UInt32 {
        if size == .wide32 {
            return operand()
        }
        let isStrict: UInt32 = ecmaMode().isStrict() ? 1 : 0
        return isStrict << 7 | UInt32(resolveType().rawValue) << 3 | UInt32(initializationMode().rawValue) << 1
            | UInt32(resolveMode().rawValue)
    }

    static func decoded(_ bits: UInt32, size: OpcodeSize) -> Self {
        if size == .wide32 {
            return Self(bits)
        }
        let ecmaMode = bits & 1 << 7 != 0 ? JSC.ECMAMode.strict() : JSC.ECMAMode.sloppy()
        return Self(
            decodedEnumerator(bits & 1) as JSC.ResolveMode,
            decodedEnumerator(bits >> 3 & 0xf) as JSC.ResolveType,
            decodedEnumerator(bits >> 1 & 3) as JSC.InitializationMode,
            ecmaMode
        )
    }
}

extension JSC.PutByIdFlags: BytecodeOperand {
    // isStrict and isDirect, as 000000|0|0.
    func fits(in size: OpcodeSize) -> Bool {
        true
    }

    func encoded(for size: OpcodeSize) -> UInt32 {
        (ecmaMode().isStrict() ? 2 : 0) | (isDirect() ? 1 : 0)
    }

    static func decoded(_ bits: UInt32, size: OpcodeSize) -> Self {
        let ecmaMode = bits & 2 != 0 ? JSC.ECMAMode.strict() : JSC.ECMAMode.sloppy()
        return bits & 1 != 0 ? Self.createDirect(ecmaMode) : Self.create(ecmaMode)
    }
}

extension JSC.ResultType: BytecodeOperand {
    func fits(in size: OpcodeSize) -> Bool {
        true
    }

    func encoded(for size: OpcodeSize) -> UInt32 {
        UInt32(bits())
    }

    static func decoded(_ bits: UInt32, size: OpcodeSize) -> Self {
        Self(UInt8(truncatingIfNeeded: bits))
    }
}

extension JSC.OperandTypes: BytecodeOperand {
    // In a narrow instruction, each type in 4 bits, the unknown type as 0.
    private static let typeWidth: UInt32 = 4
    private static let maxType: UInt32 = (1 << typeWidth) - 1

    private var narrowTypes: (first: UInt32, second: UInt32) {
        let unknown = UInt32(JSC.ResultType.unknownType().bits())
        let firstType = UInt32(first().bits())
        let secondType = UInt32(second().bits())
        return (firstType == unknown ? 0 : firstType, secondType == unknown ? 0 : secondType)
    }

    func fits(in size: OpcodeSize) -> Bool {
        guard size == .narrow else {
            return true
        }
        let types = narrowTypes
        return types.first <= Self.maxType && types.second <= Self.maxType
    }

    func encoded(for size: OpcodeSize) -> UInt32 {
        guard size == .narrow else {
            return UInt32(first().bits()) | UInt32(second().bits()) << 8
        }
        let types = narrowTypes
        return types.first << Self.typeWidth | types.second
    }

    // A narrow type of 0 reads back as the unknown type.
    static func decoded(_ bits: UInt32, size: OpcodeSize) -> Self {
        guard size == .narrow else {
            return Self(JSC.ResultType(UInt8(truncatingIfNeeded: bits)), JSC.ResultType(UInt8(truncatingIfNeeded: bits >> 8)))
        }
        let unknown = JSC.ResultType.unknownType()
        let first = bits >> Self.typeWidth
        let second = bits & Self.maxType
        return Self(
            first == 0 ? unknown : JSC.ResultType(UInt8(truncatingIfNeeded: first)),
            second == 0 ? unknown : JSC.ResultType(UInt8(truncatingIfNeeded: second))
        )
    }
}

extension JSC.ECMAMode: BytecodeOperand {
    func fits(in size: OpcodeSize) -> Bool {
        true
    }

    func encoded(for size: OpcodeSize) -> UInt32 {
        UInt32(value())
    }

    static func decoded(_ bits: UInt32, size: OpcodeSize) -> Self {
        Self.fromByte(UInt8(truncatingIfNeeded: bits))
    }
}

extension JSC.PrivateFieldPutKind: BytecodeOperand {
    func fits(in size: OpcodeSize) -> Bool {
        true
    }

    func encoded(for size: OpcodeSize) -> UInt32 {
        UInt32(value())
    }

    static func decoded(_ bits: UInt32, size: OpcodeSize) -> Self {
        Self.fromByte(UInt8(truncatingIfNeeded: bits))
    }
}
