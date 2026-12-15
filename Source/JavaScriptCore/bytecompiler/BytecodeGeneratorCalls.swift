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

// MARK: Calls and constructs

/// The registers of a call frame's header, which a call reserves before the frame of its arguments, held inline (as the
/// C++ `Vector<RefPtr<RegisterID>, CallFrame::headerSizeInRegisters>` does), so that a call allocates no array for them.
typealias ReservedCallFrame = InlineArray<5, RegisterID>

extension BytecodeGenerator {
    mutating func reserveCallFrame(in context: inout GeneratorContext) -> ReservedCallFrame {
        assert(ReservedCallFrame.count == Int(callFrameHeaderSizeInRegisters))
        return ReservedCallFrame { _ in newRetainedTemporary(in: &context) }
    }

    mutating func releaseCallFrame(_ callFrame: ReservedCallFrame) {
        for index in callFrame.indices {
            scratch.value.registers.releaseUse(callFrame[index])
        }
    }
}

extension BytecodeGenerator {
    // The varargs opcode of a call opcode.
    private static func varargsOpcode(for opcodeID: OpcodeID) -> OpcodeID {
        switch opcodeID {
        case OpCall.opcodeID, OpCallIgnoreResult.opcodeID, OpCallDirectEval.opcodeID: OpCallVarargs.opcodeID
        case OpTailCall.opcodeID: OpTailCallVarargs.opcodeID
        case OpConstruct.opcodeID: OpConstructVarargs.opcodeID
        case OpSuperConstruct.opcodeID: OpSuperConstructVarargs.opcodeID
        default: preconditionFailure("no varargs form")
        }
    }

    // The single spread argument of `f(...x)`, if the call has one.
    private func spreadArgument(of arguments: borrowing CallArguments) -> SpreadExpressionNode? {
        guard let list = arguments.argumentsNode?.listNode,
            case .argumentList(let node) = arena.value[list].kind,
            case .spread(let spread) = arena.value[node.expr].kind
        else {
            return nil
        }
        precondition(node.next == nil)
        return spread
    }

    // Evaluates elements into a fresh descending range of registers, spreading where marked, and
    // returns the index of the bit vector that says which elements were spread.
    mutating func emitSpreadElements(
        _ elements: ElementID?,
        argv: inout UniqueArray<RegisterID>,
        in context: inout GeneratorContext
    ) -> UInt32 {
        // The bits are the context's only once the elements are emitted: an element's own spread call or array
        // (`[...a, ...f(...b)]`) takes a bit vector of its own in between, so this one is kept apart until then.
        var spreadBits = scratch.value.spreadBitLists.take()
        defer { scratch.value.spreadBitLists.give(&spreadBits) }
        var node = elements
        while let current = node {
            spreadBits.append(arena.value[current].value.kind(in: arena.value.expressions).isSpreadExpression)

            let register = newRetainedTemporary(in: &context)
            argv.append(register)
            // The consuming opcodes require the values to be a sequential range of registers.
            precondition(argv.count == 1 || argv[argv.count - 1].index == argv[argv.count - 2].index - 1)
            node = arena.value[current].next
        }

        precondition(!argv.isEmpty)

        do {
            var i = 0
            var node = elements
            while let current = node {
                let value = arena.value[current].value
                if case .spread(let spread) = arena.value[value].kind {
                    let expression = spread.expression
                    let tmp = newRetainedTemporary(in: &context)
                    defer { scratch.value.registers.releaseUse(tmp) }
                    emitNode(tmp, expression, in: &context)

                    emitExpressionInfo(
                        divot: spread.exceptionData.divot,
                        divotStart: spread.exceptionData.divotStart,
                        divotEnd: spread.exceptionData.divotEnd,
                        in: &context
                    )
                    OpSpread.emit(into: &sink, context: &context, dst: argv[i].virtualRegister, argument: tmp.virtualRegister)
                } else {
                    emitNode(argv[i], value, in: &context)
                }
                i += 1
                node = arena.value[current].next
            }
        }

        for position in spreadBits.indices {
            context.bitVectorListAppend(spreadBits[position])
        }
        return context.takeBitVectorListAsBitVector()
    }

    // The public emitCall and the template emitCall<CallOp>: op_call, op_call_ignore_result or op_tail_call.
    @discardableResult
    mutating func emitCall(
        _ dst: RegisterID,
        _ function: RegisterID,
        _ expectedFunction: ExpectedFunction,
        _ arguments: inout CallArguments,
        divot: JSC.JSTextPosition,
        divotStart: JSC.JSTextPosition,
        divotEnd: JSC.JSTextPosition,
        _ debuggableCall: DebuggableCall,
        in context: inout GeneratorContext
    ) -> RegisterID {
        emitCall(
            OpCall.opcodeID,
            dst,
            function,
            expectedFunction,
            &arguments,
            divot: divot,
            divotStart: divotStart,
            divotEnd: divotEnd,
            debuggableCall,
            in: &context
        )
    }

    mutating func emitCallIgnoreResult(
        _ dst: RegisterID,
        _ function: RegisterID,
        _ expectedFunction: ExpectedFunction,
        _ arguments: inout CallArguments,
        divot: JSC.JSTextPosition,
        divotStart: JSC.JSTextPosition,
        divotEnd: JSC.JSTextPosition,
        _ debuggableCall: DebuggableCall,
        in context: inout GeneratorContext
    ) {
        emitCall(
            OpCallIgnoreResult.opcodeID,
            dst,
            function,
            expectedFunction,
            &arguments,
            divot: divot,
            divotStart: divotStart,
            divotEnd: divotEnd,
            debuggableCall,
            in: &context
        )
    }

    @discardableResult
    mutating func emitCallInTailPosition(
        _ dst: RegisterID,
        _ function: RegisterID,
        _ expectedFunction: ExpectedFunction,
        _ arguments: inout CallArguments,
        divot: JSC.JSTextPosition,
        divotStart: JSC.JSTextPosition,
        divotEnd: JSC.JSTextPosition,
        _ debuggableCall: DebuggableCall,
        in context: inout GeneratorContext
    ) -> RegisterID {
        let opcodeID: OpcodeID
        if allowTailCallOptimization {
            context.setHasTailCalls()
            opcodeID = OpTailCall.opcodeID
        } else if allowCallIgnoreResultOptimization {
            opcodeID = OpCallIgnoreResult.opcodeID
        } else {
            opcodeID = OpCall.opcodeID
        }
        return emitCall(
            opcodeID,
            dst,
            function,
            expectedFunction,
            &arguments,
            divot: divot,
            divotStart: divotStart,
            divotEnd: divotEnd,
            debuggableCall,
            in: &context
        )
    }

    @discardableResult
    mutating func emitCallDirectEval(
        _ dst: RegisterID,
        _ function: RegisterID,
        _ arguments: inout CallArguments,
        divot: JSC.JSTextPosition,
        divotStart: JSC.JSTextPosition,
        divotEnd: JSC.JSTextPosition,
        _ debuggableCall: DebuggableCall,
        in context: inout GeneratorContext
    ) -> RegisterID {
        emitCall(
            OpCallDirectEval.opcodeID,
            dst,
            function,
            .noExpectedFunction,
            &arguments,
            divot: divot,
            divotStart: divotStart,
            divotEnd: divotEnd,
            debuggableCall,
            in: &context
        )
    }

    // Helper for emitCall() and emitConstruct(). This works because the set of
    // expected functions have identical behavior for both call and construct
    // (i.e. "Object()" is identical to "new Object()").
    private mutating func emitExpectedFunctionSnippet(
        _ dst: RegisterID,
        _ function: RegisterID,
        _ expectedFunction: ExpectedFunction,
        _ arguments: inout CallArguments,
        done: Label,
        in context: inout GeneratorContext
    ) -> ExpectedFunction {
        let realCall = newLabel()
        defer { sink.labels.releaseUse(realCall) }
        switch expectedFunction {
        case .expectObjectConstructor:
            // If the number of arguments is non-zero, then we can't do anything interesting.
            if arguments.argumentCountIncludingThis >= 2 {
                return .noExpectedFunction
            }

            let object = moveLinkTimeConstant(nil, .Object, in: &context)
            let boundRealCall = sink.labels.bind(realCall)
            OpJneqPtr.emit(
                into: &sink,
                context: &context,
                value: function.virtualRegister,
                specialPointer: object.virtualRegister,
                targetLabel: boundRealCall
            )

            if !dst.isIgnoredResult {
                _ = emitNewObject(dst, in: &context)
            }

        case .expectArrayConstructor:
            // If you're doing anything other than "new Array()" or "new Array(foo)" then we
            // don't do inline it, for now. The only reason is that call arguments are in
            // the opposite order of what op_new_array expects, so we'd either need to change
            // how op_new_array works or we'd need an op_new_array_reverse. Neither of these
            // things sounds like it's worth it.
            if arguments.argumentCountIncludingThis > 2 {
                return .noExpectedFunction
            }

            let array = moveLinkTimeConstant(nil, .Array, in: &context)
            let boundRealCall = sink.labels.bind(realCall)
            OpJneqPtr.emit(
                into: &sink,
                context: &context,
                value: function.virtualRegister,
                specialPointer: array.virtualRegister,
                targetLabel: boundRealCall
            )

            if !dst.isIgnoredResult {
                if arguments.argumentCountIncludingThis == 2 {
                    _ = emitNewArrayWithSize(dst, length: arguments.argumentRegister(0), in: &context)
                } else {
                    assert(arguments.argumentCountIncludingThis == 1)
                    OpNewArray.emit(
                        into: &sink,
                        context: &context,
                        dst: dst.virtualRegister,
                        argv: JSC.VirtualRegister(0),
                        argc: 0,
                        recommendedIndexingType: JSC.ArrayWithUndecided
                    )
                }
            }

        case .noExpectedFunction:
            return .noExpectedFunction
        }

        let boundDone = sink.labels.bind(done)
        OpJmp.emit(into: &sink, context: &context, targetLabel: boundDone)
        emitLabel(realCall, in: &context)

        return expectedFunction
    }

    @discardableResult
    mutating func emitCall(
        _ opcodeID: OpcodeID,
        _ dst: RegisterID,
        _ function: RegisterID,
        _ expectedFunction: ExpectedFunction,
        _ arguments: inout CallArguments,
        divot: JSC.JSTextPosition,
        divotStart: JSC.JSTextPosition,
        divotEnd: JSC.JSTextPosition,
        _ debuggableCall: DebuggableCall,
        in context: inout GeneratorContext
    ) -> RegisterID {
        assert(
            opcodeID == OpCall.opcodeID || opcodeID == OpCallDirectEval.opcodeID || opcodeID == OpTailCall.opcodeID
                || opcodeID == OpCallIgnoreResult.opcodeID
        )
        assert(scratch.value.registers.refCount(of: function) != 0)

        // Generate code for arguments.
        var argument = 0
        if let argumentsNode = arguments.argumentsNode {
            if let spread = spreadArgument(of: arguments) {
                return emitSpreadCall(
                    spread,
                    opcodeID,
                    dst,
                    function,
                    arguments,
                    divot: divot,
                    divotStart: divotStart,
                    divotEnd: divotEnd,
                    debuggableCall,
                    in: &context
                )
            }
            var node = argumentsNode.listNode
            while let current = node {
                emitNode(arguments.argumentRegister(argument), current, in: &context)
                argument += 1
                node = argumentListNode(current).next
            }
        }

        let callFrame = reserveCallFrame(in: &context)
        defer { releaseCallFrame(callFrame) }

        if shouldEmitDebugHooks && debuggableCall == .yes {
            emitDebugHook(JSC.WillExecuteExpression, divotStart, in: &context)
        }

        emitExpressionInfo(divot: divot, divotStart: divotStart, divotEnd: divotEnd, in: &context)

        let done = newLabel()
        defer { sink.labels.releaseUse(done) }
        let expectedFunction = emitExpectedFunctionSnippet(dst, function, expectedFunction, &arguments, done: done, in: &context)

        if opcodeID == OpTailCall.opcodeID {
            emitLogShadowChickenTailIfNecessary(in: &context)
        }

        // Emit call.
        assert(!dst.isIgnoredResult)
        let argumentCountIncludingThis = arguments.argumentCountIncludingThis
        let stackOffset = arguments.stackOffset
        switch opcodeID {
        case OpCallDirectEval.opcodeID:
            let scope = unwrap(scopeRegister)
            let features = computeFeaturesForCallDirectEval()
            let valueProfile = nextValueProfileIndex(in: &context)
            OpCallDirectEval.emit(
                into: &sink,
                context: &context,
                dst: dst.virtualRegister,
                callee: function.virtualRegister,
                argc: argumentCountIncludingThis,
                argv: stackOffset,
                thisValue: thisRegister.virtualRegister,
                scope: scope.virtualRegister,
                lexicallyScopedFeatures: UInt32(features),
                valueProfile: valueProfile
            )
        case OpCallIgnoreResult.opcodeID:
            OpCallIgnoreResult.emit(
                into: &sink,
                context: &context,
                callee: function.virtualRegister,
                argc: argumentCountIncludingThis,
                argv: stackOffset
            )
            if shouldEmitTypeProfilerHooks {
                emitLoad(dst, GeneratorContext.encodedUndefined(), in: &context)
            }
        case OpTailCall.opcodeID:
            OpTailCall.emit(
                into: &sink,
                context: &context,
                dst: dst.virtualRegister,
                callee: function.virtualRegister,
                argc: argumentCountIncludingThis,
                argv: stackOffset
            )
        default:
            let valueProfile = nextValueProfileIndex(in: &context)
            OpCall.emit(
                into: &sink,
                context: &context,
                dst: dst.virtualRegister,
                callee: function.virtualRegister,
                argc: argumentCountIncludingThis,
                argv: stackOffset,
                valueProfile: valueProfile
            )
        }

        if expectedFunction != .noExpectedFunction {
            emitLabel(done, in: &context)
        }

        return dst
    }

    // `f(...x)`: the spread argument's call, as a varargs call. Out of line: rare beside a call with a plain
    // argument list, and inlined it would be copied into every call emitter.
    @inline(never)
    private mutating func emitSpreadCall(
        _ spread: SpreadExpressionNode,
        _ opcodeID: OpcodeID,
        _ dst: RegisterID,
        _ function: RegisterID,
        _ arguments: borrowing CallArguments,
        divot: JSC.JSTextPosition,
        divotStart: JSC.JSTextPosition,
        divotEnd: JSC.JSTextPosition,
        _ debuggableCall: DebuggableCall,
        in context: inout GeneratorContext
    ) -> RegisterID {
        precondition(opcodeID != OpCallDirectEval.opcodeID)
        let expression = spread.expression
        if case .array(let arrayNode) = arena.value[expression].kind {
            let elements = arrayNode.elements
            if let elements, arena.value[elements].next == nil,
                case .spread(let innerSpread) = arena.value[arena.value[elements].value].kind
            {
                let expression = innerSpread.expression
                let argumentRegister = tempDestination(
                    emitNode(arguments.argumentRegister(0), expression, in: &context),
                    in: &context
                )
                scratch.value.registers.retainUse(argumentRegister)
                defer { scratch.value.registers.releaseUse(argumentRegister) }
                emitExpressionInfo(
                    divot: innerSpread.exceptionData.divot,
                    divotStart: innerSpread.exceptionData.divotStart,
                    divotEnd: innerSpread.exceptionData.divotEnd,
                    in: &context
                )
                OpSpread.emit(
                    into: &sink,
                    context: &context,
                    dst: argumentRegister.virtualRegister,
                    argument: argumentRegister.virtualRegister
                )

                let firstFree = newTemporary(in: &context)
                return emitCallVarargs(
                    Self.varargsOpcode(for: opcodeID),
                    dst,
                    function,
                    thisRegister: arguments.thisRegister,
                    arguments: argumentRegister,
                    firstFreeRegister: firstFree,
                    firstVarArgOffset: 0,
                    divot: divot,
                    divotStart: divotStart,
                    divotEnd: divotEnd,
                    debuggableCall,
                    in: &context
                )
            }

            if Self.varargsOpcode(for: opcodeID) == OpCallVarargs.opcodeID, elements != nil {
                // This array literal is the one the parser synthesizes for f(a, ...b, c), so it
                // never has holes: unlike a user-written literal, its elements come straight from
                // the argument list. op_call_varargs_with_spread cannot express holes.
                assert(!arena.value.hasElision(arrayNode))
                return emitCallVarargsWithSpread(
                    dst,
                    function,
                    thisRegister: arguments.thisRegister,
                    elements,
                    divot: divot,
                    divotStart: divotStart,
                    divotEnd: divotEnd,
                    debuggableCall,
                    in: &context
                )
            }
        }
        let argumentRegister = emitBytecode(expression, arguments.argumentRegister(0), in: &context)
        if let argumentRegister { scratch.value.registers.retainUse(argumentRegister) }
        defer { if let argumentRegister { scratch.value.registers.releaseUse(argumentRegister) } }
        let firstFree = newTemporary(in: &context)
        return emitCallVarargs(
            Self.varargsOpcode(for: opcodeID),
            dst,
            function,
            thisRegister: arguments.thisRegister,
            arguments: argumentRegister,
            firstFreeRegister: firstFree,
            firstVarArgOffset: 0,
            divot: divot,
            divotStart: divotStart,
            divotEnd: divotEnd,
            debuggableCall,
            in: &context
        )
    }

    @discardableResult
    mutating func emitCallVarargsWithSpread(
        _ dst: RegisterID,
        _ function: RegisterID,
        thisRegister: RegisterID?,
        _ elements: ElementID?,
        divot: JSC.JSTextPosition,
        divotStart: JSC.JSTextPosition,
        divotEnd: JSC.JSTextPosition,
        _ debuggableCall: DebuggableCall,
        in context: inout GeneratorContext
    ) -> RegisterID {
        var argv = scratch.value.registerLists.take()
        defer {
            for position in argv.indices {
                scratch.value.registers.releaseUse(argv[position])
            }
            scratch.value.registerLists.give(&argv)
        }
        let bitVectorIndex = emitSpreadElements(elements, argv: &argv, in: &context)
        // firstFree must be below every argv register so that numUsedStackSlots (= -firstFree) covers the
        // whole argument block and the callee frame is placed beneath it.
        let firstFreeRegister = newRetainedTemporary(in: &context)
        defer { scratch.value.registers.releaseUse(firstFreeRegister) }

        if shouldEmitDebugHooks && debuggableCall == .yes {
            emitDebugHook(JSC.WillExecuteExpression, divotStart, in: &context)
        }

        emitExpressionInfo(divot: divot, divotStart: divotStart, divotEnd: divotEnd, in: &context)
        assert(!dst.isIgnoredResult)
        let thisValue = unwrap(thisRegister)
        let valueProfile = nextValueProfileIndex(in: &context)
        OpCallVarargsWithSpread.emit(
            into: &sink,
            context: &context,
            dst: dst.virtualRegister,
            callee: function.virtualRegister,
            thisValue: thisValue.virtualRegister,
            firstFree: firstFreeRegister.virtualRegister,
            argv: argv[0].virtualRegister,
            argc: UInt32(argv.count),
            bitVector: bitVectorIndex,
            valueProfile: valueProfile
        )
        return dst
    }

    // The public emitCallVarargs and the template emitCallVarargs<CallOp>: op_call_varargs, op_tail_call_varargs or op_construct_varargs.
    @discardableResult
    mutating func emitCallVarargs(
        _ dst: RegisterID,
        _ function: RegisterID,
        thisRegister: RegisterID?,
        arguments: RegisterID?,
        firstFreeRegister: RegisterID,
        firstVarArgOffset: Int32,
        divot: JSC.JSTextPosition,
        divotStart: JSC.JSTextPosition,
        divotEnd: JSC.JSTextPosition,
        _ debuggableCall: DebuggableCall,
        in context: inout GeneratorContext
    ) -> RegisterID {
        emitCallVarargs(
            OpCallVarargs.opcodeID,
            dst,
            function,
            thisRegister: thisRegister,
            arguments: arguments,
            firstFreeRegister: firstFreeRegister,
            firstVarArgOffset: firstVarArgOffset,
            divot: divot,
            divotStart: divotStart,
            divotEnd: divotEnd,
            debuggableCall,
            in: &context
        )
    }

    @discardableResult
    mutating func emitCallVarargsInTailPosition(
        _ dst: RegisterID,
        _ function: RegisterID,
        thisRegister: RegisterID?,
        arguments: RegisterID?,
        firstFreeRegister: RegisterID,
        firstVarArgOffset: Int32,
        divot: JSC.JSTextPosition,
        divotStart: JSC.JSTextPosition,
        divotEnd: JSC.JSTextPosition,
        _ debuggableCall: DebuggableCall,
        in context: inout GeneratorContext
    ) -> RegisterID {
        emitCallVarargs(
            allowTailCallOptimization ? OpTailCallVarargs.opcodeID : OpCallVarargs.opcodeID,
            dst,
            function,
            thisRegister: thisRegister,
            arguments: arguments,
            firstFreeRegister: firstFreeRegister,
            firstVarArgOffset: firstVarArgOffset,
            divot: divot,
            divotStart: divotStart,
            divotEnd: divotEnd,
            debuggableCall,
            in: &context
        )
    }

    @discardableResult
    mutating func emitConstructVarargs(
        _ dst: RegisterID,
        _ function: RegisterID,
        thisRegister: RegisterID?,
        arguments: RegisterID?,
        firstFreeRegister: RegisterID,
        firstVarArgOffset: Int32,
        divot: JSC.JSTextPosition,
        divotStart: JSC.JSTextPosition,
        divotEnd: JSC.JSTextPosition,
        _ debuggableCall: DebuggableCall,
        in context: inout GeneratorContext
    ) -> RegisterID {
        emitCallVarargs(
            OpConstructVarargs.opcodeID,
            dst,
            function,
            thisRegister: thisRegister,
            arguments: arguments,
            firstFreeRegister: firstFreeRegister,
            firstVarArgOffset: firstVarArgOffset,
            divot: divot,
            divotStart: divotStart,
            divotEnd: divotEnd,
            debuggableCall,
            in: &context
        )
    }

    private mutating func emitCallVarargs(
        _ opcodeID: OpcodeID,
        _ dst: RegisterID,
        _ function: RegisterID,
        thisRegister: RegisterID?,
        arguments: RegisterID?,
        firstFreeRegister: RegisterID,
        firstVarArgOffset: Int32,
        divot: JSC.JSTextPosition,
        divotStart: JSC.JSTextPosition,
        divotEnd: JSC.JSTextPosition,
        _ debuggableCall: DebuggableCall,
        in context: inout GeneratorContext
    ) -> RegisterID {
        if shouldEmitDebugHooks && debuggableCall == .yes {
            emitDebugHook(JSC.WillExecuteExpression, divotStart, in: &context)
        }

        emitExpressionInfo(divot: divot, divotStart: divotStart, divotEnd: divotEnd, in: &context)

        if opcodeID == OpTailCallVarargs.opcodeID {
            emitLogShadowChickenTailIfNecessary(in: &context)
        }

        // Emit call.
        assert(!dst.isIgnoredResult)
        let thisValue = unwrap(thisRegister).virtualRegister
        let argumentsRegister = arguments?.virtualRegister ?? JSC.VirtualRegister(0)
        switch opcodeID {
        case OpTailCallVarargs.opcodeID:
            OpTailCallVarargs.emit(
                into: &sink,
                context: &context,
                dst: dst.virtualRegister,
                callee: function.virtualRegister,
                thisValue: thisValue,
                arguments: argumentsRegister,
                firstFree: firstFreeRegister.virtualRegister,
                firstVarArg: firstVarArgOffset
            )
        case OpConstructVarargs.opcodeID:
            let valueProfile = nextValueProfileIndex(in: &context)
            OpConstructVarargs.emit(
                into: &sink,
                context: &context,
                dst: dst.virtualRegister,
                callee: function.virtualRegister,
                thisValue: thisValue,
                arguments: argumentsRegister,
                firstFree: firstFreeRegister.virtualRegister,
                firstVarArg: firstVarArgOffset,
                valueProfile: valueProfile
            )
        case OpSuperConstructVarargs.opcodeID:
            let valueProfile = nextValueProfileIndex(in: &context)
            OpSuperConstructVarargs.emit(
                into: &sink,
                context: &context,
                dst: dst.virtualRegister,
                callee: function.virtualRegister,
                thisValue: thisValue,
                arguments: argumentsRegister,
                firstFree: firstFreeRegister.virtualRegister,
                firstVarArg: firstVarArgOffset,
                valueProfile: valueProfile
            )
        default:
            assert(opcodeID == OpCallVarargs.opcodeID)
            let valueProfile = nextValueProfileIndex(in: &context)
            OpCallVarargs.emit(
                into: &sink,
                context: &context,
                dst: dst.virtualRegister,
                callee: function.virtualRegister,
                thisValue: thisValue,
                arguments: argumentsRegister,
                firstFree: firstFreeRegister.virtualRegister,
                firstVarArg: firstVarArgOffset,
                valueProfile: valueProfile
            )
        }
        return dst
    }

    @discardableResult
    mutating func emitConstruct(
        _ dst: RegisterID,
        _ function: RegisterID,
        lazyThis: RegisterID?,
        _ expectedFunction: ExpectedFunction,
        _ arguments: inout CallArguments,
        divot: JSC.JSTextPosition,
        divotStart: JSC.JSTextPosition,
        divotEnd: JSC.JSTextPosition,
        in context: inout GeneratorContext
    ) -> RegisterID {
        emitConstructImpl(
            OpConstruct.opcodeID,
            dst,
            function,
            lazyThis: lazyThis,
            expectedFunction,
            &arguments,
            divot: divot,
            divotStart: divotStart,
            divotEnd: divotEnd,
            isDefaultDerivedConstructorCall: false,
            in: &context
        )
    }

    @discardableResult
    mutating func emitSuperConstruct(
        _ dst: RegisterID,
        _ function: RegisterID,
        lazyThis: RegisterID?,
        _ expectedFunction: ExpectedFunction,
        _ arguments: inout CallArguments,
        divot: JSC.JSTextPosition,
        divotStart: JSC.JSTextPosition,
        divotEnd: JSC.JSTextPosition,
        isDefaultDerivedConstructorCall: Bool,
        in context: inout GeneratorContext
    ) -> RegisterID {
        emitConstructImpl(
            OpSuperConstruct.opcodeID,
            dst,
            function,
            lazyThis: lazyThis,
            expectedFunction,
            &arguments,
            divot: divot,
            divotStart: divotStart,
            divotEnd: divotEnd,
            isDefaultDerivedConstructorCall: isDefaultDerivedConstructorCall,
            in: &context
        )
    }

    // The template emitConstructImpl<ConstructOp>: op_construct or op_super_construct.
    private mutating func emitConstructImpl(
        _ opcodeID: OpcodeID,
        _ dst: RegisterID,
        _ function: RegisterID,
        lazyThis: RegisterID?,
        _ expectedFunction: ExpectedFunction,
        _ arguments: inout CallArguments,
        divot: JSC.JSTextPosition,
        divotStart: JSC.JSTextPosition,
        divotEnd: JSC.JSTextPosition,
        isDefaultDerivedConstructorCall: Bool,
        in context: inout GeneratorContext
    ) -> RegisterID {
        assert(scratch.value.registers.refCount(of: function) != 0)
        // Generate code for arguments.
        var argument = 0
        if let argumentsNode = arguments.argumentsNode {
            if let spread = spreadArgument(of: arguments) {
                let expression = spread.expression
                if case .array(let arrayNode) = arena.value[expression].kind, let elements = arrayNode.elements,
                    arena.value[elements].next == nil,
                    case .spread(let innerSpread) = arena.value[arena.value[elements].value].kind
                {
                    let expression = innerSpread.expression
                    let argumentRegister = tempDestination(
                        emitNode(arguments.argumentRegister(0), expression, in: &context),
                        in: &context
                    )
                    scratch.value.registers.retainUse(argumentRegister)
                    defer { scratch.value.registers.releaseUse(argumentRegister) }
                    if !isDefaultDerivedConstructorCall {
                        emitExpressionInfo(
                            divot: innerSpread.exceptionData.divot,
                            divotStart: innerSpread.exceptionData.divotStart,
                            divotEnd: innerSpread.exceptionData.divotEnd,
                            in: &context
                        )
                        OpSpread.emit(
                            into: &sink,
                            context: &context,
                            dst: argumentRegister.virtualRegister,
                            argument: argumentRegister.virtualRegister
                        )
                    }
                    move(arguments.thisRegister, unwrap(lazyThis), in: &context)
                    let firstFree = newTemporary(in: &context)
                    return emitCallVarargs(
                        Self.varargsOpcode(for: opcodeID),
                        dst,
                        function,
                        thisRegister: arguments.thisRegister,
                        arguments: argumentRegister,
                        firstFreeRegister: firstFree,
                        firstVarArgOffset: 0,
                        divot: divot,
                        divotStart: divotStart,
                        divotEnd: divotEnd,
                        .no,
                        in: &context
                    )
                }
                let argumentRegister = emitBytecode(expression, arguments.argumentRegister(0), in: &context)
                if let argumentRegister { scratch.value.registers.retainUse(argumentRegister) }
                defer { if let argumentRegister { scratch.value.registers.releaseUse(argumentRegister) } }
                move(arguments.thisRegister, unwrap(lazyThis), in: &context)
                let firstFree = newTemporary(in: &context)
                return emitCallVarargs(
                    Self.varargsOpcode(for: opcodeID),
                    dst,
                    function,
                    thisRegister: arguments.thisRegister,
                    arguments: argumentRegister,
                    firstFreeRegister: firstFree,
                    firstVarArgOffset: 0,
                    divot: divot,
                    divotStart: divotStart,
                    divotEnd: divotEnd,
                    .no,
                    in: &context
                )
            }
            var node = argumentsNode.listNode
            while let current = node {
                emitNode(arguments.argumentRegister(argument), current, in: &context)
                argument += 1
                node = argumentListNode(current).next
            }
        }

        move(arguments.thisRegister, unwrap(lazyThis), in: &context)

        let callFrame = reserveCallFrame(in: &context)
        defer { releaseCallFrame(callFrame) }

        emitExpressionInfo(divot: divot, divotStart: divotStart, divotEnd: divotEnd, in: &context)

        let done = newLabel()
        defer { sink.labels.releaseUse(done) }
        let expectedFunction = emitExpectedFunctionSnippet(dst, function, expectedFunction, &arguments, done: done, in: &context)

        let argumentCountIncludingThis = arguments.argumentCountIncludingThis
        let stackOffset = arguments.stackOffset
        let valueProfile = nextValueProfileIndex(in: &context)
        if opcodeID == OpSuperConstruct.opcodeID {
            OpSuperConstruct.emit(
                into: &sink,
                context: &context,
                dst: dst.virtualRegister,
                callee: function.virtualRegister,
                argc: argumentCountIncludingThis,
                argv: stackOffset,
                valueProfile: valueProfile
            )
        } else {
            assert(opcodeID == OpConstruct.opcodeID)
            OpConstruct.emit(
                into: &sink,
                context: &context,
                dst: dst.virtualRegister,
                callee: function.virtualRegister,
                argc: argumentCountIncludingThis,
                argv: stackOffset,
                valueProfile: valueProfile
            )
        }

        if expectedFunction != .noExpectedFunction {
            emitLabel(done, in: &context)
        }

        return dst
    }
}
