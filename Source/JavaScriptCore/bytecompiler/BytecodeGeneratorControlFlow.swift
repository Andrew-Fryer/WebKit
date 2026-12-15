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

// MARK: Finally contexts

extension BytecodeGenerator {
    // The FinallyContext constructor: the context is the generator's until releaseFinallyContext(_:).
    mutating func newFinallyContext(finallyLabel: Label, in context: inout GeneratorContext) -> FinallyContextID {
        let completionTypeRegister = newRetainedTemporary(in: &context)
        let completionValueRegister = newRetainedTemporary(in: &context)
        let finallyContext = FinallyContext(
            outerContext: currentFinallyContext,
            finallyLabel: finallyLabel,
            completionTypeRegister: completionTypeRegister,
            completionValueRegister: completionValueRegister
        )
        emitLoad(completionTypeRegister, .normal, in: &context)
        moveEmptyValue(completionValueRegister, in: &context)
        scratch.value.usedTables.insert(.finallyContexts)
        scratch.value.finallyContexts.append(finallyContext)
        return FinallyContextID(index: scratch.value.finallyContexts.count - 1)
    }

    // The FinallyContext destructor: its completion record's registers, then its jumps' labels.
    mutating func releaseFinallyContext(_ finallyContext: FinallyContextID) {
        precondition(finallyContext.index == scratch.value.finallyContexts.count - 1)
        let released = scratch.value.finallyContexts.removeLast()
        scratch.value.registers.releaseUse(released.completionValueRegister)
        scratch.value.registers.releaseUse(released.completionTypeRegister)
        for position in released.jumps.indices {
            sink.labels.releaseUse(released.jumps[position].targetLabel)
        }
    }

    mutating func pushFinallyControlFlowScope(_ finallyContext: FinallyContextID) {
        scratch.value.usedTables.insert(.controlFlowScopeStack)
        scratch.value.controlFlowScopeStack.appendWithoutInlinedGrowth(
            .finally(lexicalScopeIndex: currentLexicalScopeIndex, finallyContext)
        )

        finallyDepth += 1
        currentFinallyContext = finallyContext
    }

    mutating func popFinallyControlFlowScope() {
        assert(!scratch.value.controlFlowScopeStack.isEmpty)
        assert(scratch.value.controlFlowScopeStack[scratch.value.controlFlowScopeStack.count - 1].isFinallyScope)
        assert(finallyDepth > 0)
        guard let current = currentFinallyContext else { preconditionFailure("no finally context") }
        currentFinallyContext = scratch.value.finallyContexts[current.index].outerContext
        finallyDepth -= 1
        scratch.value.controlFlowScopeStack.removeLast()
    }

    mutating func emitJumpViaFinallyIfNeeded(targetLabelScopeDepth: Int32, _ jumpTarget: Label, in context: inout GeneratorContext) -> Bool
    {
        assert(Int32(labelScopeDepth) - targetLabelScopeDepth >= 0)
        var numberOfScopesToCheckForFinally = labelScopeDepth - Int(targetLabelScopeDepth)
        assert(numberOfScopesToCheckForFinally <= scratch.value.controlFlowScopeStack.count)
        if numberOfScopesToCheckForFinally == 0 {
            return false
        }

        var innermostFinallyContext: FinallyContextID?
        var outermostFinallyContext: FinallyContextID?
        var scopeIndex = scratch.value.controlFlowScopeStack.count - 1
        while numberOfScopesToCheckForFinally > 0 {
            numberOfScopesToCheckForFinally -= 1
            let scope = scratch.value.controlFlowScopeStack[scopeIndex]
            scopeIndex -= 1
            if case .finally(_, let finallyContext) = scope {
                if innermostFinallyContext == nil {
                    innermostFinallyContext = finallyContext
                }
                outermostFinallyContext = finallyContext
                scratch.value.finallyContexts[finallyContext.index].incNumberOfBreaksOrContinues()
            }
        }
        // No finallys to thread through.
        guard let outermostFinallyContext, let innermostFinallyContext else {
            return false
        }

        let jumpID = CompletionType(jumpIDForBytecodeOffset: UInt32(instructionCount(in: &context)))
        let lexicalScopeIndex = labelScopeDepthToLexicalScopeIndex(targetLabelScopeDepth)
        sink.labels.retainUse(jumpTarget)
        scratch.value.finallyContexts[outermostFinallyContext.index]
            .registerJump(jumpID, lexicalScopeIndex: lexicalScopeIndex, targetLabel: jumpTarget)

        let innermost = scratch.value.finallyContexts[innermostFinallyContext.index].completion
        emitLoad(innermost.completionTypeRegister, jumpID, in: &context)
        emitJump(innermost.finallyLabel, in: &context)
        // We'll be jumping to a finally block.
        return true
    }

    mutating func emitReturnViaFinallyIfNeeded(_ returnRegister: RegisterID, in context: inout GeneratorContext) -> Bool {
        var innermostFinallyContext: FinallyContextID?
        var index = scratch.value.controlFlowScopeStack.count
        while index > 0 {
            index -= 1
            if case .finally(_, let finallyContext) = scratch.value.controlFlowScopeStack[index] {
                if innermostFinallyContext == nil {
                    innermostFinallyContext = finallyContext
                }
                scratch.value.finallyContexts[finallyContext.index].setHandlesReturns()
            }
        }
        // No finallys to thread through.
        guard let innermostFinallyContext else {
            return false
        }

        let innermost = scratch.value.finallyContexts[innermostFinallyContext.index].completion
        emitLoad(innermost.completionTypeRegister, .return, in: &context)
        move(innermost.completionValueRegister, returnRegister, in: &context)
        emitJump(innermost.finallyLabel, in: &context)
        // We'll be jumping to a finally block.
        return true
    }

    private mutating func emitJumpIfCompletionType(
        _ finallyContext: FinallyCompletion,
        is type: CompletionType,
        _ target: Label,
        jumpIfEqual: Bool,
        in context: inout GeneratorContext
    ) {
        let isType = emitEqualityOp(
            .stricteq,
            dst: newTemporary(in: &context),
            finallyContext.completionTypeRegister,
            loadConstant(type, in: &context),
            in: &context
        )
        if jumpIfEqual {
            emitJumpIfTrue(isType, target, in: &context)
        } else {
            emitJumpIfFalse(isType, target, in: &context)
        }
    }

    mutating func emitFinallyCompletion(
        _ finallyContextID: FinallyContextID,
        normalCompletionLabel: Label,
        in context: inout GeneratorContext
    ) {
        let finallyContext = scratch.value.finallyContexts[finallyContextID.index].completion
        let numberOfBreaksOrContinues = scratch.value.finallyContexts[finallyContextID.index].numberOfBreaksOrContinues
        let handlesReturns = scratch.value.finallyContexts[finallyContextID.index].handlesReturns
        let completionTypeRegister = finallyContext.completionTypeRegister
        let completionValueRegister = finallyContext.completionValueRegister
        if numberOfBreaksOrContinues > 0 || handlesReturns {
            emitJumpIfCompletionType(finallyContext, is: .normal, normalCompletionLabel, jumpIfEqual: true, in: &context)

            let outerContext = finallyContext.outerContext.map { scratch.value.finallyContexts[$0.index].completion }
            let numberOfJumps = scratch.value.finallyContexts[finallyContextID.index].jumps.count
            assert(outerContext != nil || numberOfJumps == Int(numberOfBreaksOrContinues))

            // Handle Break or Continue completions that jumps into this FinallyContext, read in place: the loop
            // registers no jump in this context.
            for jumpPosition in 0..<numberOfJumps {
                let jump = scratch.value.finallyContexts[finallyContextID.index].jumps[jumpPosition]
                let nextLabel = newLabel()
                defer { sink.labels.releaseUse(nextLabel) }
                emitJumpIfCompletionType(finallyContext, is: jump.jumpID, nextLabel, jumpIfEqual: false, in: &context)

                // This case is for Break / Continue completions from an inner finally context
                // with a jump target that is not beyond the next outer finally context:
                //
                //     try {
                //         for (... stuff ...) {
                //             try {
                //                 continue; // Sets completionType to jumpID of top of the for loop.
                //             } finally {
                //             } // Jump to top of the for loop on completion.
                //         }
                //     } finally {
                //     }
                //
                // Since the jumpID is targetting a label that is inside the outer finally context,
                // we can jump to it directly on completion of this finally context: there is no intermediate
                // finally blocks to run. After the Break / Continue, we will contnue execution as normal.
                // So, we'll set the completionType to Normal (on behalf of the target) before we jump.
                // We can also set the completion value to undefined, but it will never be used for normal
                // completion anyway. So, we'll skip setting it.
                restoreScopeRegister(jump.targetLexicalScopeIndex, in: &context)
                emitLoad(completionTypeRegister, .normal, in: &context)
                emitJump(jump.targetLabel, in: &context)

                emitLabel(nextLabel, in: &context)
            }

            // Handle completions that take us out of this FinallyContext.
            if let outerContext {
                if handlesReturns {
                    let isNotReturnLabel = newLabel()
                    defer { sink.labels.releaseUse(isNotReturnLabel) }
                    emitJumpIfCompletionType(finallyContext, is: .return, isNotReturnLabel, jumpIfEqual: false, in: &context)

                    // This case is for Return completion from an inner finally context:
                    //
                    //     try {
                    //         try {
                    //             return result; // Sets completionType to Return, and completionValue to result.
                    //         } finally {
                    //         } // Jump to outer finally on completion.
                    //     } finally {
                    //     }
                    //
                    // Since we know there's at least one outer finally context (beyond the current context),
                    // we cannot actually return from here. Instead, we pass the completionType and completionValue
                    // on to the next outer finally, and let it decide what to do next on its completion. The
                    // outer finally may or may not actual return depending on whether it encounters an abrupt
                    // completion in its body that overrrides this Return completion.
                    move(outerContext.completionTypeRegister, completionTypeRegister, in: &context)
                    move(outerContext.completionValueRegister, completionValueRegister, in: &context)
                    emitJump(outerContext.finallyLabel, in: &context)

                    emitLabel(isNotReturnLabel, in: &context)
                }

                let hasBreaksOrContinuesThatEscapeCurrentFinally = Int(numberOfBreaksOrContinues) > numberOfJumps
                if hasBreaksOrContinuesThatEscapeCurrentFinally {
                    let isThrowOrNormalLabel = newLabel()
                    defer { sink.labels.releaseUse(isThrowOrNormalLabel) }
                    let isThrowOrNormal = emitBinaryOp(
                        .beloweq,
                        dst: newTemporary(in: &context),
                        completionTypeRegister,
                        loadConstant(CompletionType.throw, in: &context),
                        in: &context
                    )
                    emitJumpIfTrue(isThrowOrNormal, isThrowOrNormalLabel, in: &context)

                    // A completionType above Throw means we have a Break or Continue encoded as a jumpID.
                    // We already ruled out Return above.
                    // This case is for Break / Continue completions in an inner finally context:
                    //
                    // 10: label:
                    // 11: try {
                    // 12:     try {
                    // 13:         for (... stuff ...)
                    // 14:             break label; // Sets completionType to jumpID of label.
                    // 15:     } finally {
                    // 16:     } // Jumps to outer finally on completion.
                    // 17:  } finally {
                    // 18:  }
                    //
                    // The break (line 14) says to continue execution at the label at line 10. Before we can
                    // goto line 10, the inner context's finally (line 15) needs to be run, followed by the
                    // outer context's finally (line 17). 'outerContext' being non-null above tells us that
                    // there is at least one outer finally context that we need to run after we complete the
                    // current finally. Note that unless the body of the outer finally abruptly completes in a
                    // different way, that outer finally also needs to complete with a Break / Continue to
                    // the same target label. Hence, we need to pass the jumpID in this finally's completionTypeRegister
                    // to the outer finally. The completion value for Break and Continue according to the spec
                    // is undefined, but it won't ever be used. So, we'll skip setting it.
                    //
                    // Note that all we're doing here is passing the Break / Continue completion to the next
                    // outer finally context. We don't worry about finally contexts beyond that. It is the
                    // responsibility of the next outer finally to determine what to do next at its completion,
                    // and pass on to the next outer context if present and needed.
                    move(outerContext.completionTypeRegister, completionTypeRegister, in: &context)
                    emitJump(outerContext.finallyLabel, in: &context)

                    emitLabel(isThrowOrNormalLabel, in: &context)
                }
            } else {
                // We are the outermost finally.
                if handlesReturns {
                    let notReturnLabel = newLabel()
                    defer { sink.labels.releaseUse(notReturnLabel) }
                    emitJumpIfCompletionType(finallyContext, is: .return, notReturnLabel, jumpIfEqual: false, in: &context)

                    // This case is for Return completion from the outermost finally context:
                    //
                    //     try {
                    //         return result; // Sets completionType to Return, and completionValue to result.
                    //     } finally {
                    //     } // Executes the return of the completionValue.
                    //
                    // Since we know there's no outer finally context (beyond the current context) to run,
                    // we can actually execute a return for this Return completion. The value to return
                    // is whatever is in the completionValueRegister.
                    emitWillLeaveCallFrameDebugHook(in: &context)
                    emitReturn(completionValueRegister, in: &context)

                    emitLabel(notReturnLabel, in: &context)
                }
            }
        }

        // By now, we've rule out all Break / Continue / Return completions above. The only remaining
        // possibilities are Normal or Throw.
        emitJumpIfCompletionType(finallyContext, is: .throw, normalCompletionLabel, jumpIfEqual: false, in: &context)

        // We get here because we entered this finally context with Throw completionType (i.e. we have
        // an exception that we need to rethrow), and we didn't encounter a different abrupt completion
        // that overrides that incoming completionType. All we have to do here is re-throw the exception
        // captured in the completionValue.
        //
        // Note that unlike for Break / Continue / Return, we don't need to worry about outer finally
        // contexts. This is because any outer finally context (if present) will have its own exception
        // handler, which will take care of receiving the Throw completion, and re-capturing the exception
        // in its completionValue.
        emitThrow(completionValueRegister, in: &context)
    }
}

// MARK: Try ranges and exception handlers

extension BytecodeGenerator {
    // Start a try block. 'start' must have been emitted.
    mutating func pushTry(start: Label, handlerLabel: Label, _ handlerType: JSC.HandlerType) -> TryDataID {
        sink.labels.retainUse(handlerLabel)
        scratch.value.usedTables.insert(.tryData)
        scratch.value.tryData.append(TryData(target: handlerLabel, handlerType: handlerType))
        let result = TryDataID(index: scratch.value.tryData.count - 1)

        sink.labels.retainUse(start)
        scratch.value.usedTables.insert(.tryContextStack)
        scratch.value.tryContextStack.append(TryContext(start: start, tryData: result))

        return result
    }

    // End a try block. 'end' must have been emitted.
    mutating func popTry(_ tryData: TryDataID, end: Label) {
        usesExceptions = true

        precondition(!scratch.value.tryContextStack.isEmpty, "no try context")
        let tryContext = scratch.value.tryContextStack.removeLast()
        assert(tryContext.tryData == tryData)

        // The range takes over the context's reference to its start.
        sink.labels.retainUse(end)
        scratch.value.usedTables.insert(.tryRanges)
        scratch.value.tryRanges.append(TryRange(start: tryContext.start, end: end, tryData: tryContext.tryData))
    }

    mutating func emitOutOfLineCatchHandler(
        thrownValueRegister: RegisterID,
        completionTypeRegister: RegisterID?,
        _ tryData: TryDataID,
        in context: inout GeneratorContext
    ) {
        let unused = newTemporary(in: &context)
        emitOutOfLineExceptionHandler(
            exceptionRegister: unused,
            thrownValueRegister: thrownValueRegister,
            completionTypeRegister: completionTypeRegister,
            tryData
        )
    }

    mutating func emitOutOfLineFinallyHandler(
        exceptionRegister: RegisterID,
        completionTypeRegister: RegisterID,
        _ tryData: TryDataID,
        in context: inout GeneratorContext
    ) {
        let unused = newTemporary(in: &context)
        emitOutOfLineExceptionHandler(
            exceptionRegister: exceptionRegister,
            thrownValueRegister: unused,
            completionTypeRegister: completionTypeRegister,
            tryData
        )
    }

    private mutating func emitOutOfLineExceptionHandler(
        exceptionRegister: RegisterID,
        thrownValueRegister: RegisterID,
        completionTypeRegister: RegisterID?,
        _ tryData: TryDataID
    ) {
        scratch.value.usedTables.insert(.exceptionHandlersToEmit)
        scratch.value.exceptionHandlersToEmit.append(
            CatchEntry(
                tryData: tryData,
                exceptionRegister: exceptionRegister.virtualRegister,
                thrownValueRegister: thrownValueRegister.virtualRegister,
                completionTypeRegister: completionTypeRegister?.virtualRegister ?? JSC.VirtualRegister()
            )
        )
    }

    mutating func asyncFuncParametersTryCatchWrap(in context: inout GeneratorContext, _ emitBytecode: Body) {
        var tryData: TryDataID?
        if let info = asyncFuncParametersTryCatchInfo {
            guard let catchStartLabel = info.catchStartLabel, info.thrownValue != nil else {
                preconditionFailure("no catch for the parameters")
            }
            let tryStartLabel = newEmittedLabel(in: &context)
            defer { sink.labels.releaseUse(tryStartLabel) }
            tryData = pushTry(start: tryStartLabel, handlerLabel: catchStartLabel, .SynthesizedCatch)
        }

        emitBytecode(&self, &context)

        if let info = asyncFuncParametersTryCatchInfo, let tryData, let thrownValue = info.thrownValue {
            let tryEndLabel = newEmittedLabel(in: &context)
            defer { sink.labels.releaseUse(tryEndLabel) }
            popTry(tryData, end: tryEndLabel)

            emitOutOfLineCatchHandler(thrownValueRegister: thrownValue, completionTypeRegister: nil, tryData, in: &context)
        }
    }

    mutating func emitThrow(_ exception: RegisterID, in context: inout GeneratorContext) {
        usesExceptions = true
        OpThrow.emit(into: &sink, context: &context, value: exception.virtualRegister)
    }

    mutating func emitThrowStaticError(_ errorType: JSC.ErrorTypeWithExtension, _ raw: RegisterID, in context: inout GeneratorContext) {
        let message = newRetainedTemporary(in: &context)
        defer { scratch.value.registers.releaseUse(message) }
        emitToString(message, raw, in: &context)
        OpThrowStaticError.emit(into: &sink, context: &context, message: message.virtualRegister, errorType: errorType)
    }

    mutating func emitThrowStaticError(_ errorType: JSC.ErrorTypeWithExtension, message: JSC.Identifier, in context: inout GeneratorContext)
    {
        let message = loadConstant(message, in: &context)
        OpThrowStaticError.emit(into: &sink, context: &context, message: message.virtualRegister, errorType: errorType)
    }

    private mutating func identifier(of message: StaticErrorMessage, in context: inout GeneratorContext) -> JSC.Identifier {
        if scratch.value.staticErrorMessageIdentifiers.isEmpty {
            scratch.value.usedTables.insert(.staticErrorMessageIdentifiers)
            scratch.value.staticErrorMessageIdentifiers = UniqueArray(repeating: nil, count: StaticErrorMessage.allCases.count)
        }
        if let identifier = scratch.value.staticErrorMessageIdentifiers[message.rawValue] {
            return identifier
        }
        let identifier = context.identifierFromASCII(std.string(message.text))
        scratch.value.staticErrorMessageIdentifiers[message.rawValue] = identifier
        return identifier
    }

    mutating func emitThrowReferenceError(_ message: StaticErrorMessage, in context: inout GeneratorContext) {
        emitThrowStaticError(.ReferenceError, message: identifier(of: message, in: &context), in: &context)
    }

    mutating func emitThrowTypeError(_ message: StaticErrorMessage, in context: inout GeneratorContext) {
        emitThrowStaticError(.TypeError, message: identifier(of: message, in: &context), in: &context)
    }

    mutating func emitThrowTypeError(message: JSC.Identifier, in context: inout GeneratorContext) {
        emitThrowStaticError(.TypeError, message: message, in: &context)
    }

    mutating func emitThrowRangeError(message: JSC.Identifier, in context: inout GeneratorContext) {
        emitThrowStaticError(.RangeError, message: message, in: &context)
    }

    mutating func emitThrowOutOfMemoryError(in context: inout GeneratorContext) {
        emitThrowStaticError(.OutOfMemoryError, message: context.commonIdentifier(.EmptyIdentifier), in: &context)
    }
}

// MARK: Finally blocks that do not shadow the exception

extension BytecodeGenerator {
    mutating func emitTryWithFinallyThatDoesNotShadowException(emitTry: Body, emitFinally: Body, in context: inout GeneratorContext) {
        let finallyLabel = newLabel()
        defer { sink.labels.releaseUse(finallyLabel) }
        let finallyContext = newFinallyContext(finallyLabel: finallyLabel, in: &context)
        defer { releaseFinallyContext(finallyContext) }
        pushFinallyControlFlowScope(finallyContext)
        emitTryWithFinallyThatDoesNotShadowException(finallyContext, emitTry: emitTry, emitFinally: emitFinally, in: &context)
        popFinallyControlFlowScope()
    }

    mutating func emitTryWithFinallyThatDoesNotShadowException(
        _ finallyContextID: FinallyContextID,
        emitTry: Body,
        emitFinally: Body,
        in context: inout GeneratorContext
    ) {
        let finallyContext = scratch.value.finallyContexts[finallyContextID.index].completion
        let tryStartLabel = newEmittedLabel(in: &context)
        defer { sink.labels.releaseUse(tryStartLabel) }
        let tryData = pushTry(start: tryStartLabel, handlerLabel: finallyContext.finallyLabel, .SynthesizedFinally)
        emitTry(&self, &context)
        let tryEndLabel = newEmittedLabel(in: &context)
        defer { sink.labels.releaseUse(tryEndLabel) }
        popTry(tryData, end: tryEndLabel)

        do {
            let done = newLabel()
            defer { sink.labels.releaseUse(done) }

            emitLabel(finallyContext.finallyLabel, in: &context)
            emitOutOfLineFinallyHandler(
                exceptionRegister: finallyContext.completionValueRegister,
                completionTypeRegister: finallyContext.completionTypeRegister,
                tryData,
                in: &context
            )

            let tryInFinallyStartLabel = newEmittedLabel(in: &context)
            defer { sink.labels.releaseUse(tryInFinallyStartLabel) }
            let catchInFinallyLabel = newLabel()
            defer { sink.labels.releaseUse(catchInFinallyLabel) }
            let tryInFinallyData = pushTry(start: tryInFinallyStartLabel, handlerLabel: catchInFinallyLabel, .SynthesizedCatch)
            emitFinally(&self, &context)
            let tryInFinallyEndLabel = newEmittedLabel(in: &context)
            defer { sink.labels.releaseUse(tryInFinallyEndLabel) }
            popTry(tryInFinallyData, end: tryInFinallyEndLabel)

            emitFinallyCompletion(finallyContextID, normalCompletionLabel: done, in: &context)

            // Catch block for exceptions that may be thrown while executing the finally block.
            // The only reason we need this catch block is because if the above finally block
            // is entered due to a thrown exception, then we want to rethrow the original exception
            // on exiting the finally block. Otherwise, we would let any new exception pass through.
            do {
                emitLabel(catchInFinallyLabel, in: &context)

                let exceptionRegister = newRetainedTemporary(in: &context)
                defer { scratch.value.registers.releaseUse(exceptionRegister) }
                emitOutOfLineCatchHandler(
                    thrownValueRegister: exceptionRegister,
                    completionTypeRegister: nil,
                    tryInFinallyData,
                    in: &context
                )
                // Since this is a synthesized catch block and we are guaranteed to never need to
                // resolve any symbols from the scope, we can skip restoring the scope register here.

                emitJumpIfCompletionType(finallyContext, is: .throw, tryInFinallyEndLabel, jumpIfEqual: true, in: &context)
                emitThrow(exceptionRegister, in: &context)
            }

            emitLabel(done, in: &context)
        }
    }
}

// MARK: Using declarations

extension BytecodeGenerator {
    mutating func emitPrepareDisposable(
        _ value: RegisterID,
        divot: JSC.JSTextPosition,
        isAsync: Bool = false,
        in context: inout GeneratorContext
    ) {
        precondition(!scratch.value.usingScopeStack.isEmpty, "no using scope")
        let scopeIndex = scratch.value.usingScopeStack.count - 1
        assert(Int(scratch.value.usingScopeStack[scopeIndex].nextSlot) < scratch.value.usingScopeStack[scopeIndex].slots.count)
        let slotIndex = Int(scratch.value.usingScopeStack[scopeIndex].nextSlot)
        scratch.value.usingScopeStack[scopeIndex].nextSlot += 1
        scratch.value.usingScopeStack[scopeIndex].slots[slotIndex].isAsync = isAsync
        let slot = scratch.value.usingScopeStack[scopeIndex].slots[slotIndex]
        move(slot.value, value, in: &context)

        let getDisposeMethodFunc = moveLinkTimeConstant(
            nil,
            isAsync ? .getAsyncDisposeMethod : .getDisposeMethod,
            in: &context
        )
        scratch.value.registers.retainUse(getDisposeMethodFunc)
        defer { scratch.value.registers.releaseUse(getDisposeMethodFunc) }
        var arguments = CallArguments(&self, nil, additionalArguments: 1, in: &context)
        defer { arguments.release(in: &self) }
        emitLoad(arguments.thisRegister, GeneratorContext.encodedUndefined(), in: &context)
        move(arguments.argumentRegister(0), value, in: &context)
        emitCall(
            slot.method,
            getDisposeMethodFunc,
            .noExpectedFunction,
            &arguments,
            divot: divot,
            divotStart: divot,
            divotEnd: divot,
            .no,
            in: &context
        )

        // Mark reached only after method lookup succeeds; if the above call threw, reached stays
        // false so the finally block skips this slot entirely (spec: no resource record is added).
        if isAsync {
            assert(scratch.value.usingScopeStack[scopeIndex].hasAwaitUsing)
            assert(slot.reached != nil)
            emitLoad(slot.reached, true, in: &context)
        }
    }

    mutating func emitUsingBodyScope(usingCount: UInt32, hasAwaitUsing: Bool, emitBody: Body, in context: inout GeneratorContext) {
        assert(!hasAwaitUsing || JSC.isAsyncFunctionParseMode(parseMode) || JSC.isModuleParseMode(parseMode))

        // Pre-allocate slots and initialize method registers to undefined BEFORE the try block.
        // This ensures that if an initializer throws, the method register has a known value (undefined)
        // so the finally block can safely check it.
        scratch.value.usedTables.insert(.usingScopeStack)
        scratch.value.usingScopeStack.append(UsingScope(hasAwaitUsing: hasAwaitUsing))
        let scopeIndex = scratch.value.usingScopeStack.count - 1
        for _ in 0..<usingCount {
            let valueCopy = newRetainedTemporary(in: &context)
            let method = newRetainedTemporary(in: &context)
            var reached: RegisterID?
            emitLoad(valueCopy, GeneratorContext.encodedUndefined(), in: &context)
            emitLoad(method, GeneratorContext.encodedUndefined(), in: &context)
            if hasAwaitUsing {
                let register = newRetainedTemporary(in: &context)
                reached = register
                emitLoad(register, false, in: &context)
            }
            scratch.value.usingScopeStack[scopeIndex].slots.append(UsingSlot(value: valueCopy, method: method, reached: reached))
        }

        let thrownValue = newRetainedTemporary(in: &context)
        defer { scratch.value.registers.releaseUse(thrownValue) }
        emitLoad(thrownValue, GeneratorContext.encodedUndefined(), in: &context)

        let finallyLabel = newLabel()
        defer { sink.labels.releaseUse(finallyLabel) }
        let finallyContextID = newFinallyContext(finallyLabel: finallyLabel, in: &context)
        defer { releaseFinallyContext(finallyContextID) }
        let finallyContext = scratch.value.finallyContexts[finallyContextID.index].completion
        pushFinallyControlFlowScope(finallyContextID)

        let tryStartLabel = newEmittedLabel(in: &context)
        defer { sink.labels.releaseUse(tryStartLabel) }
        let tryData = pushTry(start: tryStartLabel, handlerLabel: finallyLabel, .SynthesizedFinally)
        emitBody(&self, &context)
        let tryEndLabel = newEmittedLabel(in: &context)
        defer { sink.labels.releaseUse(tryEndLabel) }
        popTry(tryData, end: tryEndLabel)

        // Finally block: unrolled dispose calls in reverse order.
        let done = newLabel()
        defer { sink.labels.releaseUse(done) }

        emitLabel(finallyLabel, in: &context)
        emitOutOfLineExceptionHandler(
            exceptionRegister: finallyContext.completionValueRegister,
            thrownValueRegister: thrownValue,
            completionTypeRegister: finallyContext.completionTypeRegister,
            tryData
        )

        let pendingError = newRetainedTemporary(in: &context)
        defer { scratch.value.registers.releaseUse(pendingError) }
        let hasError = newRetainedTemporary(in: &context)
        defer { scratch.value.registers.releaseUse(hasError) }
        let disposeThrew = newRetainedTemporary(in: &context)
        defer { scratch.value.registers.releaseUse(disposeThrew) }
        emitLoad(pendingError, GeneratorContext.encodedUndefined(), in: &context)
        emitLoad(hasError, false, in: &context)
        emitLoad(disposeThrew, false, in: &context)

        // If body threw, seed pendingError with the thrown value.
        do {
            let afterInit = newLabel()
            defer { sink.labels.releaseUse(afterInit) }
            emitJumpIfCompletionType(finallyContext, is: .throw, afterInit, jumpIfEqual: false, in: &context)
            move(pendingError, thrownValue, in: &context)
            emitLoad(hasError, true, in: &context)
            emitLabel(afterInit, in: &context)
        }

        let divot = JSC.JSTextPosition(scopeNode.header.position.offset)

        // Async disposal state (per DisposeResources spec): needsAwait / hasAwaited.
        // Only allocated when this scope contains at least one await using declaration.
        var awaitState: (needsAwait: RegisterID, hasAwaited: RegisterID)?
        if hasAwaitUsing {
            let needsAwait = newRetainedTemporary(in: &context)
            let hasAwaited = newRetainedTemporary(in: &context)
            awaitState = (needsAwait, hasAwaited)
            emitLoad(needsAwait, false, in: &context)
            emitLoad(hasAwaited, false, in: &context)
        }
        defer {
            if let awaitState {
                scratch.value.registers.releaseUse(awaitState.hasAwaited)
                scratch.value.registers.releaseUse(awaitState.needsAwait)
            }
        }

        // Shared temporaries for the catch handler (one pair is enough across all slots).
        let caughtException = newRetainedTemporary(in: &context)
        defer { scratch.value.registers.releaseUse(caughtException) }
        let caughtValue = newRetainedTemporary(in: &context)
        defer { scratch.value.registers.releaseUse(caughtValue) }
        let suppressedErrorConstructor = newRetainedTemporary(in: &context)
        defer { scratch.value.registers.releaseUse(suppressedErrorConstructor) }

        func emitSuppressedErrorCatch(_ trySlotData: TryDataID, _ catchLabel: Label) {
            emitLabel(catchLabel, in: &context)
            emitOutOfLineExceptionHandler(
                exceptionRegister: caughtException,
                thrownValueRegister: caughtValue,
                completionTypeRegister: nil,
                trySlotData
            )

            let afterCatch = newLabel()
            defer { sink.labels.releaseUse(afterCatch) }
            let firstError = newLabel()
            defer { sink.labels.releaseUse(firstError) }
            emitJumpIfFalse(hasError, firstError, in: &context)

            moveLinkTimeConstant(suppressedErrorConstructor, .SuppressedError, in: &context)
            var suppressedErrorArguments = CallArguments(&self, nil, additionalArguments: 2, in: &context)
            defer { suppressedErrorArguments.release(in: &self) }
            move(suppressedErrorArguments.argumentRegister(0), caughtValue, in: &context)
            move(suppressedErrorArguments.argumentRegister(1), pendingError, in: &context)
            _ = emitConstruct(
                pendingError,
                suppressedErrorConstructor,
                lazyThis: suppressedErrorConstructor,
                .noExpectedFunction,
                &suppressedErrorArguments,
                divot: divot,
                divotStart: divot,
                divotEnd: divot,
                in: &context
            )
            emitJump(afterCatch, in: &context)

            emitLabel(firstError, in: &context)
            move(pendingError, caughtValue, in: &context)
            emitLoad(hasError, true, in: &context)

            emitLabel(afterCatch, in: &context)
            emitLoad(disposeThrew, true, in: &context)
        }

        func emitAwaitUndefined() {
            let undefined = newRetainedTemporary(in: &context)
            defer { scratch.value.registers.releaseUse(undefined) }
            emitLoad(undefined, GeneratorContext.encodedUndefined(), in: &context)
            _ = emitAwait(undefined, undefined, divot, in: &context)
        }

        // An async slot's disposal reads the state only an await using declaration makes.
        func requireAwaitState() -> (needsAwait: RegisterID, hasAwaited: RegisterID) {
            guard let awaitState else { preconditionFailure("an async disposal is in a scope with await using") }
            return awaitState
        }

        // Dispose each resource in reverse declaration order.
        // Track whether we've processed an async slot so far: needsAwait can only become
        // true after an async slot's null-value case, so Step 3.d before the first async
        // slot in disposal order is always dead and can be elided at compile time.
        var sawAsyncSlotInDisposalOrder = false
        // The slots are read in place, last first: disposing adds no slot to this scope.
        var slotPosition = scratch.value.usingScopeStack[scopeIndex].slots.count
        while slotPosition > 0 {
            slotPosition -= 1
            let slot = scratch.value.usingScopeStack[scopeIndex].slots[slotPosition]
            let skipSlot = newLabel()
            defer { sink.labels.releaseUse(skipSlot) }

            if slot.isAsync {
                sawAsyncSlotInDisposalOrder = true
                // Async disposal slot.
                // If the declaration was never reached (reached == false), skip entirely
                // without setting needsAwait; the spec only adds a resource record on evaluation.
                guard let reached = slot.reached else { preconditionFailure("an async slot records whether it was reached") }
                emitJumpIfFalse(reached, skipSlot, in: &context)

                let methodDefined = newLabel()
                defer { sink.labels.releaseUse(methodDefined) }
                emitJumpIfFalse(emitIsUndefined(newTemporary(in: &context), slot.method, in: &context), methodDefined, in: &context)

                // method is undefined (await using x = null/undefined).
                // Per DisposeResources step 3.f: set needsAwait to true, no call.
                emitLoad(requireAwaitState().needsAwait, true, in: &context)
                emitJump(skipSlot, in: &context)

                // method is defined: call it and Await the result.
                emitLabel(methodDefined, in: &context)
                let catchLabel = newLabel()
                defer { sink.labels.releaseUse(catchLabel) }
                let trySlotStart = newEmittedLabel(in: &context)
                defer { sink.labels.releaseUse(trySlotStart) }
                let trySlotData = pushTry(start: trySlotStart, handlerLabel: catchLabel, .SynthesizedCatch)

                let result = newRetainedTemporary(in: &context)
                defer { scratch.value.registers.releaseUse(result) }
                var disposeArguments = CallArguments(&self, nil, in: &context)
                defer { disposeArguments.release(in: &self) }
                move(disposeArguments.thisRegister, slot.value, in: &context)
                emitCall(
                    result,
                    slot.method,
                    .noExpectedFunction,
                    &disposeArguments,
                    divot: divot,
                    divotStart: divot,
                    divotEnd: divot,
                    .no,
                    in: &context
                )

                // Set hasAwaited before Await: emitAwait throws on rejection, but a rejected
                // Await still implies a microtask boundary has occurred.
                emitLoad(requireAwaitState().hasAwaited, true, in: &context)
                _ = emitAwait(result, result, divot, in: &context)

                emitJump(skipSlot, in: &context)
                let trySlotEnd = newEmittedLabel(in: &context)
                defer { sink.labels.releaseUse(trySlotEnd) }
                popTry(trySlotData, end: trySlotEnd)

                emitSuppressedErrorCatch(trySlotData, catchLabel)
            } else {
                // Sync disposal slot.
                // Per DisposeResources step 3.d: if needsAwait && !hasAwaited, Await(undefined) first.
                // Only emit if an async slot was already processed (otherwise needsAwait is provably false).
                if sawAsyncSlotInDisposalOrder {
                    let (needsAwait, hasAwaited) = requireAwaitState()
                    let skipAwaitCheck = newLabel()
                    defer { sink.labels.releaseUse(skipAwaitCheck) }
                    emitJumpIfFalse(needsAwait, skipAwaitCheck, in: &context)
                    emitJumpIfTrue(hasAwaited, skipAwaitCheck, in: &context)
                    emitAwaitUndefined()
                    emitLoad(needsAwait, false, in: &context)
                    emitLabel(skipAwaitCheck, in: &context)
                }

                emitJumpIfTrue(emitIsUndefined(newTemporary(in: &context), slot.method, in: &context), skipSlot, in: &context)

                let catchLabel = newLabel()
                defer { sink.labels.releaseUse(catchLabel) }
                let trySlotStart = newEmittedLabel(in: &context)
                defer { sink.labels.releaseUse(trySlotStart) }
                let trySlotData = pushTry(start: trySlotStart, handlerLabel: catchLabel, .SynthesizedCatch)

                var disposeArguments = CallArguments(&self, nil, in: &context)
                defer { disposeArguments.release(in: &self) }
                move(disposeArguments.thisRegister, slot.value, in: &context)
                emitCallIgnoreResult(
                    newTemporary(in: &context),
                    slot.method,
                    .noExpectedFunction,
                    &disposeArguments,
                    divot: divot,
                    divotStart: divot,
                    divotEnd: divot,
                    .no,
                    in: &context
                )

                emitJump(skipSlot, in: &context)
                let trySlotEnd = newEmittedLabel(in: &context)
                defer { sink.labels.releaseUse(trySlotEnd) }
                popTry(trySlotData, end: trySlotEnd)

                emitSuppressedErrorCatch(trySlotData, catchLabel)
            }

            emitLabel(skipSlot, in: &context)
        }

        // Per DisposeResources step 6: trailing Await(undefined) if needsAwait && !hasAwaited.
        // If the first-declared slot is sync, its Step 3.d (above) already consumed any pending
        // needsAwait, so this trailing check is provably dead and elided.
        if hasAwaitUsing && scratch.value.usingScopeStack[scopeIndex].slots[0].isAsync {
            let (needsAwait, hasAwaited) = requireAwaitState()
            let skipFinalAwait = newLabel()
            defer { sink.labels.releaseUse(skipFinalAwait) }
            emitJumpIfFalse(needsAwait, skipFinalAwait, in: &context)
            emitJumpIfTrue(hasAwaited, skipFinalAwait, in: &context)
            emitAwaitUndefined()
            emitLabel(skipFinalAwait, in: &context)
        }

        // If any dispose threw, throw the pending error (which may be a SuppressedError chain).
        // This takes priority over break/continue/return completions.
        do {
            let afterDisposeCheck = newLabel()
            defer { sink.labels.releaseUse(afterDisposeCheck) }
            emitJumpIfFalse(disposeThrew, afterDisposeCheck, in: &context)
            emitThrow(pendingError, in: &context)
            emitLabel(afterDisposeCheck, in: &context)
        }

        emitFinallyCompletion(finallyContextID, normalCompletionLabel: done, in: &context)
        emitLabel(done, in: &context)

        popFinallyControlFlowScope()
        let scope = scratch.value.usingScopeStack.removeLast()
        for position in scope.slots.indices {
            let slot = scope.slots[position]
            if let reached = slot.reached {
                scratch.value.registers.releaseUse(reached)
            }
            scratch.value.registers.releaseUse(slot.method)
            scratch.value.registers.releaseUse(slot.value)
        }
    }

    mutating func emitBodyWithUsingIfNeeded(usingCount: UInt32, hasAwaitUsing: Bool, emitBody: Body, in context: inout GeneratorContext) {
        if usingCount != 0 {
            emitUsingBodyScope(usingCount: usingCount, hasAwaitUsing: hasAwaitUsing, emitBody: emitBody, in: &context)
        } else {
            emitBody(&self, &context)
        }
    }
}

// MARK: Jumps

extension BytecodeGenerator {
    mutating func emitEnter(in context: inout GeneratorContext) {
        OpEnter.emit(into: &sink, context: &context)

        if options.optimizeRecursiveTailCalls {
            // We must add the end of op_enter as a potential jump target, because the bytecode parser may decide to split its basic block
            // to have somewhere to jump to if there is a recursive tail-call that points to this function.
            // This disables peephole optimizations when an instruction is a jump target
            disablePeepholeOptimization()
        }
    }

    mutating func emitLoopHint(in context: inout GeneratorContext) {
        OpLoopHint.emit(into: &sink, context: &context)
        emitCheckTraps(in: &context)
    }

    mutating func emitJump(_ target: Label, in context: inout GeneratorContext) {
        OpJmp.emit(into: &sink, context: &context, targetLabel: sink.labels.bind(target))
    }

    mutating func emitCheckTraps(in context: inout GeneratorContext) {
        OpCheckTraps.emit(into: &sink, context: &context)
    }

    // Whether `condition` is the result of the last instruction, a temporary nothing else holds, so that the last
    // instruction can be rewound and fused into a jump.
    private mutating func canFuseLastInstruction(writing dst: Int32, into condition: RegisterID) -> Bool {
        condition.index == dst && scratch.value.registers.isTemporary(condition) && scratch.value.registers.refCount(of: condition) == 0
    }

    private mutating func lastCompareOperands(
        _ binaryOp: OpcodeID,
        in context: inout GeneratorContext
    ) -> (
        dst: Int32, lhs: JSC.VirtualRegister, rhs: JSC.VirtualRegister
    ) {
        let offset = sink.lastInstruction.offset
        let size = sink.lastInstruction.size
        switch binaryOp {
        case .less:
            let op = OpLess.decode(at: offset, size: size, of: &sink, context: &context)
            return (op.dst.offset(), op.lhs, op.rhs)
        case .lesseq:
            let op = OpLesseq.decode(at: offset, size: size, of: &sink, context: &context)
            return (op.dst.offset(), op.lhs, op.rhs)
        case .greater:
            let op = OpGreater.decode(at: offset, size: size, of: &sink, context: &context)
            return (op.dst.offset(), op.lhs, op.rhs)
        case .greatereq:
            let op = OpGreatereq.decode(at: offset, size: size, of: &sink, context: &context)
            return (op.dst.offset(), op.lhs, op.rhs)
        case .eq:
            let op = OpEq.decode(at: offset, size: size, of: &sink, context: &context)
            return (op.dst.offset(), op.lhs, op.rhs)
        case .stricteq:
            let op = OpStricteq.decode(at: offset, size: size, of: &sink, context: &context)
            return (op.dst.offset(), op.lhs, op.rhs)
        case .neq:
            let op = OpNeq.decode(at: offset, size: size, of: &sink, context: &context)
            return (op.dst.offset(), op.lhs, op.rhs)
        case .nstricteq:
            let op = OpNstricteq.decode(at: offset, size: size, of: &sink, context: &context)
            return (op.dst.offset(), op.lhs, op.rhs)
        case .below:
            let op = OpBelow.decode(at: offset, size: size, of: &sink, context: &context)
            return (op.dst.offset(), op.lhs, op.rhs)
        case .beloweq:
            let op = OpBeloweq.decode(at: offset, size: size, of: &sink, context: &context)
            return (op.dst.offset(), op.lhs, op.rhs)
        default: preconditionFailure("not a compare op")
        }
    }

    private mutating func lastTestOperands(
        _ unaryOp: OpcodeID,
        in context: inout GeneratorContext
    ) -> (dst: Int32, operand: JSC.VirtualRegister) {
        let offset = sink.lastInstruction.offset
        let size = sink.lastInstruction.size
        switch unaryOp {
        case .not:
            let op = OpNot.decode(at: offset, size: size, of: &sink, context: &context)
            return (op.dst.offset(), op.operand)
        case .eqNull:
            let op = OpEqNull.decode(at: offset, size: size, of: &sink, context: &context)
            return (op.dst.offset(), op.operand)
        case .neqNull:
            let op = OpNeqNull.decode(at: offset, size: size, of: &sink, context: &context)
            return (op.dst.offset(), op.operand)
        case .isUndefinedOrNull:
            let op = OpIsUndefinedOrNull.decode(at: offset, size: size, of: &sink, context: &context)
            return (op.dst.offset(), op.operand)
        default: preconditionFailure("not a test op")
        }
    }

    // The template fuseCompareAndJump<BinOp, JmpOp>: the compare op the last instruction is, and the jump to fuse it into.
    mutating func fuseCompareAndJump(
        _ binaryOp: OpcodeID,
        _ jumpOp: OpcodeID,
        _ condition: RegisterID,
        _ target: Label,
        swapOperands: Bool = false,
        in context: inout GeneratorContext
    ) -> Bool {
        assert(canDoPeepholeOptimization)
        var binop = lastCompareOperands(binaryOp, in: &context)
        guard canFuseLastInstruction(writing: binop.dst, into: condition) else {
            return false
        }
        rewind(in: &context)

        if swapOperands {
            swap(&binop.lhs, &binop.rhs)
        }

        let targetLabel = sink.labels.bind(target)
        let (lhs, rhs) = (binop.lhs, binop.rhs)
        switch jumpOp {
        case .jless: OpJless.emit(into: &sink, context: &context, lhs: lhs, rhs: rhs, targetLabel: targetLabel)
        case .jlesseq: OpJlesseq.emit(into: &sink, context: &context, lhs: lhs, rhs: rhs, targetLabel: targetLabel)
        case .jgreater: OpJgreater.emit(into: &sink, context: &context, lhs: lhs, rhs: rhs, targetLabel: targetLabel)
        case .jgreatereq: OpJgreatereq.emit(into: &sink, context: &context, lhs: lhs, rhs: rhs, targetLabel: targetLabel)
        case .jnless: OpJnless.emit(into: &sink, context: &context, lhs: lhs, rhs: rhs, targetLabel: targetLabel)
        case .jnlesseq: OpJnlesseq.emit(into: &sink, context: &context, lhs: lhs, rhs: rhs, targetLabel: targetLabel)
        case .jngreater: OpJngreater.emit(into: &sink, context: &context, lhs: lhs, rhs: rhs, targetLabel: targetLabel)
        case .jngreatereq: OpJngreatereq.emit(into: &sink, context: &context, lhs: lhs, rhs: rhs, targetLabel: targetLabel)
        case .jeq: OpJeq.emit(into: &sink, context: &context, lhs: lhs, rhs: rhs, targetLabel: targetLabel)
        case .jneq: OpJneq.emit(into: &sink, context: &context, lhs: lhs, rhs: rhs, targetLabel: targetLabel)
        case .jstricteq: OpJstricteq.emit(into: &sink, context: &context, lhs: lhs, rhs: rhs, targetLabel: targetLabel)
        case .jnstricteq: OpJnstricteq.emit(into: &sink, context: &context, lhs: lhs, rhs: rhs, targetLabel: targetLabel)
        case .jbelow: OpJbelow.emit(into: &sink, context: &context, lhs: lhs, rhs: rhs, targetLabel: targetLabel)
        case .jbeloweq: OpJbeloweq.emit(into: &sink, context: &context, lhs: lhs, rhs: rhs, targetLabel: targetLabel)
        default: preconditionFailure("not a compare jump")
        }
        return true
    }

    // The template fuseTestAndJmp<UnaryOp, JmpOp>.
    mutating func fuseTestAndJmp(
        _ unaryOp: OpcodeID,
        _ jumpOp: OpcodeID,
        _ condition: RegisterID,
        _ target: Label,
        in context: inout GeneratorContext
    ) -> Bool {
        assert(canDoPeepholeOptimization)
        let unop = lastTestOperands(unaryOp, in: &context)
        guard canFuseLastInstruction(writing: unop.dst, into: condition) else {
            return false
        }
        rewind(in: &context)

        let targetLabel = sink.labels.bind(target)
        switch jumpOp {
        case .jtrue: OpJtrue.emit(into: &sink, context: &context, condition: unop.operand, targetLabel: targetLabel)
        case .jeqNull: OpJeqNull.emit(into: &sink, context: &context, value: unop.operand, targetLabel: targetLabel)
        case .jneqNull: OpJneqNull.emit(into: &sink, context: &context, value: unop.operand, targetLabel: targetLabel)
        case .jundefinedOrNull: OpJundefinedOrNull.emit(into: &sink, context: &context, value: unop.operand, targetLabel: targetLabel)
        case .jnundefinedOrNull: OpJnundefinedOrNull.emit(into: &sink, context: &context, value: unop.operand, targetLabel: targetLabel)
        default: preconditionFailure("not a test jump")
        }
        return true
    }

    mutating func emitJumpIfTrue(_ condition: RegisterID, _ target: Label, in context: inout GeneratorContext) {
        if canDoPeepholeOptimization {
            let fused =
                switch lastOpcodeID {
                case .less: fuseCompareAndJump(.less, .jless, condition, target, in: &context)
                case .lesseq: fuseCompareAndJump(.lesseq, .jlesseq, condition, target, in: &context)
                case .greater: fuseCompareAndJump(.greater, .jgreater, condition, target, in: &context)
                case .greatereq: fuseCompareAndJump(.greatereq, .jgreatereq, condition, target, in: &context)
                case .eq: fuseCompareAndJump(.eq, .jeq, condition, target, in: &context)
                case .stricteq: fuseCompareAndJump(.stricteq, .jstricteq, condition, target, in: &context)
                case .neq: fuseCompareAndJump(.neq, .jneq, condition, target, in: &context)
                case .nstricteq: fuseCompareAndJump(.nstricteq, .jnstricteq, condition, target, in: &context)
                case .below: fuseCompareAndJump(.below, .jbelow, condition, target, in: &context)
                case .beloweq: fuseCompareAndJump(.beloweq, .jbeloweq, condition, target, in: &context)
                case .eqNull: fuseTestAndJmp(.eqNull, .jeqNull, condition, target, in: &context)
                case .neqNull: fuseTestAndJmp(.neqNull, .jneqNull, condition, target, in: &context)
                case .isUndefinedOrNull: fuseTestAndJmp(.isUndefinedOrNull, .jundefinedOrNull, condition, target, in: &context)
                default: false
                }
            if fused {
                return
            }
        }

        OpJtrue.emit(into: &sink, context: &context, condition: condition.virtualRegister, targetLabel: sink.labels.bind(target))
    }

    mutating func emitJumpIfFalse(_ condition: RegisterID, _ target: Label, in context: inout GeneratorContext) {
        if canDoPeepholeOptimization {
            let fused =
                switch lastOpcodeID {
                case .less: fuseCompareAndJump(.less, .jnless, condition, target, in: &context)
                case .lesseq: fuseCompareAndJump(.lesseq, .jnlesseq, condition, target, in: &context)
                case .greater: fuseCompareAndJump(.greater, .jngreater, condition, target, in: &context)
                case .greatereq: fuseCompareAndJump(.greatereq, .jngreatereq, condition, target, in: &context)
                case .eq: fuseCompareAndJump(.eq, .jneq, condition, target, in: &context)
                case .stricteq: fuseCompareAndJump(.stricteq, .jnstricteq, condition, target, in: &context)
                case .neq: fuseCompareAndJump(.neq, .jeq, condition, target, in: &context)
                case .nstricteq: fuseCompareAndJump(.nstricteq, .jstricteq, condition, target, in: &context)
                case .below: fuseCompareAndJump(.below, .jbeloweq, condition, target, swapOperands: true, in: &context)
                case .beloweq: fuseCompareAndJump(.beloweq, .jbelow, condition, target, swapOperands: true, in: &context)
                case .not: fuseTestAndJmp(.not, .jtrue, condition, target, in: &context)
                case .eqNull: fuseTestAndJmp(.eqNull, .jneqNull, condition, target, in: &context)
                case .neqNull: fuseTestAndJmp(.neqNull, .jeqNull, condition, target, in: &context)
                case .isUndefinedOrNull: fuseTestAndJmp(.isUndefinedOrNull, .jnundefinedOrNull, condition, target, in: &context)
                default: false
                }
            if fused {
                return
            }
        }

        OpJfalse.emit(into: &sink, context: &context, condition: condition.virtualRegister, targetLabel: sink.labels.bind(target))
    }

    private mutating func emitJumpIfNotLinkTimeConstant(
        _ condition: RegisterID,
        _ constant: JSC.LinkTimeConstant,
        _ target: Label,
        in context: inout GeneratorContext
    ) {
        let specialPointer = moveLinkTimeConstant(nil, constant, in: &context)
        OpJneqPtr.emit(
            into: &sink,
            context: &context,
            value: condition.virtualRegister,
            specialPointer: specialPointer.virtualRegister,
            targetLabel: sink.labels.bind(target)
        )
    }

    private mutating func emitJumpIfLinkTimeConstant(
        _ condition: RegisterID,
        _ constant: JSC.LinkTimeConstant,
        _ target: Label,
        in context: inout GeneratorContext
    ) {
        let specialPointer = moveLinkTimeConstant(nil, constant, in: &context)
        OpJeqPtr.emit(
            into: &sink,
            context: &context,
            value: condition.virtualRegister,
            specialPointer: specialPointer.virtualRegister,
            targetLabel: sink.labels.bind(target)
        )
    }

    mutating func emitJumpIfNotFunctionCall(_ condition: RegisterID, _ target: Label, in context: inout GeneratorContext) {
        emitJumpIfNotLinkTimeConstant(condition, .callFunction, target, in: &context)
    }

    mutating func emitJumpIfNotFunctionApply(_ condition: RegisterID, _ target: Label, in context: inout GeneratorContext) {
        emitJumpIfNotLinkTimeConstant(condition, .applyFunction, target, in: &context)
    }

    mutating func emitJumpIfNotReflectConstruct(_ condition: RegisterID, _ target: Label, in context: inout GeneratorContext) {
        emitJumpIfNotLinkTimeConstant(condition, .reflectConstructFunction, target, in: &context)
    }

    mutating func emitJumpIfNotEvalFunction(_ condition: RegisterID, _ target: Label, in context: inout GeneratorContext) {
        emitJumpIfNotLinkTimeConstant(condition, .evalFunction, target, in: &context)
    }

    mutating func emitJumpIfEmptyPropertyNameEnumerator(_ condition: RegisterID, _ target: Label, in context: inout GeneratorContext) {
        emitJumpIfLinkTimeConstant(condition, .emptyPropertyNameEnumerator, target, in: &context)
    }

    mutating func emitJumpIfSentinelString(_ condition: RegisterID, _ target: Label, in context: inout GeneratorContext) {
        emitJumpIfLinkTimeConstant(condition, .sentinelString, target, in: &context)
    }

    mutating func emitWideJumpIfNotFunctionHasOwnProperty(
        _ condition: RegisterID,
        _ target: Label,
        in context: inout GeneratorContext
    ) -> UInt32 {
        let specialPointer = moveLinkTimeConstant(nil, .hasOwnPropertyFunction, in: &context)
        OpJneqPtr.emit(
            into: &sink,
            context: &context,
            value: condition.virtualRegister,
            specialPointer: specialPointer.virtualRegister,
            targetLabel: sink.labels.bind(target),
            size: .wide32
        )
        return UInt32(sink.lastInstruction.offset)
    }

    mutating func recordHasOwnPropertyInForInLoop(_ forInContext: Int, branchOffset: UInt32, genericPath: Label) {
        precondition(sink.labels.isBound(genericPath))
        precondition(!sink.labels.isForward(genericPath))
        let genericPathTarget = sink.labels.location(of: genericPath)
        scratch.value.forInContextStack[forInContext].addHasOwnPropertyJump(branchOffset, genericPathTarget: genericPathTarget)
    }

    @discardableResult
    mutating func emitReturn(_ src: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        // Normal functions and naked constructors do not handle `return` specially.
        if isConstructor && constructorKind != .Naked {
            let isDerived = constructorKind == .Extends
            let srcIsThis = src.index == thisRegister.index

            if !srcIsThis {
                let isObjectLabel = newLabel()
                defer { sink.labels.releaseUse(isObjectLabel) }
                emitJumpIfTrue(emitIsObject(newTemporary(in: &context), src, in: &context), isObjectLabel, in: &context)

                if isDerived {
                    let isUndefinedLabel = newLabel()
                    defer { sink.labels.releaseUse(isUndefinedLabel) }
                    emitJumpIfTrue(emitIsUndefined(newTemporary(in: &context), src, in: &context), isUndefinedLabel, in: &context)
                    emitThrowNonObjectReturnFromDerivedConstructor(in: &context)
                    emitLabel(isUndefinedLabel, in: &context)
                }

                OpRet.emit(into: &sink, context: &context, value: ensureThis(in: &context).virtualRegister)
                emitLabel(isObjectLabel, in: &context)
            }
        }

        OpRet.emit(into: &sink, context: &context, value: src.virtualRegister)
        return src
    }

    private mutating func emitThrowNonObjectReturnFromDerivedConstructor(in context: inout GeneratorContext) {
        guard case .function(let function) = scopeNode.kind else { preconditionFailure("a derived constructor is a function") }
        let className = identifier(function.identifier, in: &context)
        if let message = Optional(fromCxx: context.derivedConstructorReturnTypeErrorMessage(className)) {
            emitThrowTypeError(message: message, in: &context)
        } else {
            emitThrowTypeError(.derivedConstructorReturnedNonObject, in: &context)
        }
    }
}

// MARK: Optional chains

extension BytecodeGenerator {
    mutating func pushOptionalChainTarget() {
        scratch.value.usedTables.insert(.optionalChainTargetStack)
        scratch.value.optionalChainTargetStack.append(newLabel())
    }

    mutating func pushOptionalChainTarget(_ target: Label) {
        sink.labels.retainUse(target)
        scratch.value.usedTables.insert(.optionalChainTargetStack)
        scratch.value.optionalChainTargetStack.append(target)
    }

    mutating func popOptionalChainTarget(in context: inout GeneratorContext) {
        precondition(!scratch.value.optionalChainTargetStack.isEmpty, "no optional chain target")
        let target = scratch.value.optionalChainTargetStack.removeLast()
        defer { sink.labels.releaseUse(target) }
        emitLabel(target, in: &context)
    }

    mutating func popOptionalChainTarget(_ dst: RegisterID, isDelete: Bool, in context: inout GeneratorContext) {
        let endLabel = newLabel()
        defer { sink.labels.releaseUse(endLabel) }
        emitJump(endLabel, in: &context)
        popOptionalChainTarget(in: &context)
        if isDelete {
            emitLoad(dst, true, in: &context)
        } else {
            emitLoad(dst, GeneratorContext.encodedUndefined(), in: &context)
        }
        emitLabel(endLabel, in: &context)
    }

    mutating func discardOptionalChainTarget() {
        precondition(!scratch.value.optionalChainTargetStack.isEmpty, "no optional chain target")
        let target = scratch.value.optionalChainTargetStack.removeLast()
        sink.labels.releaseUse(target)
    }

    mutating func emitOptionalCheck(_ src: RegisterID, in context: inout GeneratorContext) {
        precondition(!scratch.value.optionalChainTargetStack.isEmpty, "no optional chain target")
        let target = scratch.value.optionalChainTargetStack[scratch.value.optionalChainTargetStack.count - 1]
        emitJumpIfTrue(emitIsUndefinedOrNull(newTemporary(in: &context), src, in: &context), target, in: &context)
    }
}

// MARK: Switches

extension BytecodeGenerator {
    mutating func beginSwitch(_ scrutinee: RegisterID, _ switchType: JSC.SwitchInfo.SwitchType, in context: inout GeneratorContext) {
        let tableIndex: UInt32
        switch switchType {
        case .Immediate, .ImmediateList:
            tableIndex = context.addSwitchJumpTable()
            OpSwitchImm.emit(into: &sink, context: &context, tableIndex: tableIndex, scrutinee: scrutinee.virtualRegister)
        case .Character, .CharacterList:
            tableIndex = context.addSwitchJumpTable()
            OpSwitchChar.emit(into: &sink, context: &context, tableIndex: tableIndex, scrutinee: scrutinee.virtualRegister)
        case .String:
            tableIndex = context.addStringSwitchJumpTable()
            OpSwitchString.emit(into: &sink, context: &context, tableIndex: tableIndex, scrutinee: scrutinee.virtualRegister)
        default:
            preconditionFailure("a switch has a type")
        }

        scratch.value.usedTables.insert(.switchContextStack)
        scratch.value.switchContextStack.append(
            SwitchInfo(bytecodeOffset: UInt32(sink.lastInstruction.offset), switchType: switchType, tableIndex: tableIndex)
        )
    }

    // The jump offset of a clause label, relative to the switch instruction.
    private mutating func switchOffset(of label: Label, _ switchInfo: SwitchInfo) -> Int32 {
        // We're emitting this after the clause labels should have been fixed, so
        // the labels should not be "forward" references
        assert(!sink.labels.isForward(label))
        return sink.labels.bind(label, from: switchInfo.bytecodeOffset)
    }

    // The clause's key: a number for an immediate switch, the clause's one character for a character switch.
    private mutating func switchKey(_ node: ExprID, _ switchType: JSC.SwitchInfo.SwitchType, in context: inout GeneratorContext) -> Int32 {
        switch arena.value[node].kind {
        case .number(let number):
            assert(switchType == .Immediate || switchType == .ImmediateList)
            return Int32(number.value)
        case .string(let string):
            assert(switchType == .Character || switchType == .CharacterList)
            return Int32(context.singleCharacter(identifier(string, in: &context)))
        default:
            preconditionFailure("a switch clause is a number or a string")
        }
    }

    mutating func endSwitch(
        _ labels: borrowing UniqueArray<Label>,
        _ nodes: borrowing UniqueArray<ExprID>,
        defaultLabel: Label,
        min: Int32,
        max: Int32,
        in context: inout GeneratorContext
    ) {
        precondition(!scratch.value.switchContextStack.isEmpty, "no switch")
        let switchInfo = scratch.value.switchContextStack.removeLast()
        let tableIndex = switchInfo.tableIndex
        assert(tableIndex == switchTableIndexInStream(switchInfo, in: &context))

        switch switchInfo.switchType {
        case .Immediate, .Character:
            // The whole table, an offset per key from min and 0 for a key no clause has, built here and handed to the
            // context in one call, as the list and string arms are.
            var branchOffsets = scratch.value.jumpTableLists.take()
            defer { scratch.value.jumpTableLists.give(&branchOffsets) }
            let count = Int(UInt32(bitPattern: max &- min &+ 1))
            branchOffsets.reserveCapacity(count)
            branchOffsets.append(copying: repeatElement(0, count: count))
            for position in labels.indices {
                let (label, node) = (labels[position], nodes[position])
                let extracted = switchKey(node, switchInfo.switchType, in: &context)
                assert(extracted >= min && extracted <= max)
                let offset = switchOffset(of: label, switchInfo)
                // The first clause with a key wins, as UnlinkedSimpleJumpTable::add.
                let index = Int(extracted &- min)
                if branchOffsets[index] == 0 {
                    branchOffsets[index] = offset
                }
            }
            assert(!sink.labels.isForward(defaultLabel))
            JSC.bytecodeGeneratorFillSimpleJumpTable(
                &context,
                tableIndex,
                min,
                false,
                branchOffsets.span,
                switchOffset(of: defaultLabel, switchInfo)
            )
        case .ImmediateList, .CharacterList:
            var branchOffsets = scratch.value.jumpTableLists.take()
            defer { scratch.value.jumpTableLists.give(&branchOffsets) }
            branchOffsets.reserveCapacity(labels.count * 2)
            // The keys listed so far, sorted, from the same pool and with room for every clause's key up front: a
            // binary search finds a duplicate without hashing, and the list never grows while the clauses are listed.
            var alreadyHandled = scratch.value.jumpTableLists.take()
            defer { scratch.value.jumpTableLists.give(&alreadyHandled) }
            alreadyHandled.reserveCapacity(labels.count)
            for position in labels.indices {
                let (label, node) = (labels[position], nodes[position])
                let key = switchKey(node, switchInfo.switchType, in: &context)
                // There is a chance that we may list up duplicate keys. In this case, the first one wins.
                guard Self.insertIfAbsent(key, intoSorted: &alreadyHandled) else {
                    continue
                }
                branchOffsets.append(key)
                branchOffsets.append(switchOffset(of: label, switchInfo))
            }
            assert(!sink.labels.isForward(defaultLabel))
            JSC.bytecodeGeneratorFillSimpleJumpTable(
                &context,
                tableIndex,
                .max,
                true,
                branchOffsets.span,
                switchOffset(of: defaultLabel, switchInfo)
            )
        case .String:
            // Each clause's name and offset, then one context call that adds them in this order: the names stay parse
            // handles, so no Identifier crosses to Swift and back per clause.
            var clauses = scratch.value.jumpTableLists.take()
            defer { scratch.value.jumpTableLists.give(&clauses) }
            clauses.reserveCapacity(labels.count * 2)
            for position in labels.indices {
                let (label, node) = (labels[position], nodes[position])
                guard case .string(let clause) = arena.value[node].kind else { preconditionFailure("a string switch clause is a string") }
                clauses.append(Int32(bitPattern: clause.index))
                clauses.append(switchOffset(of: label, switchInfo))
            }
            assert(!sink.labels.isForward(defaultLabel))
            JSC.bytecodeGeneratorFillStringJumpTable(&context, tableIndex, clauses.span, switchOffset(of: defaultLabel, switchInfo))
        default:
            preconditionFailure("a switch has a type")
        }
    }

    // The table index the switch instruction was emitted with, read back from the stream (Debug check of SwitchInfo).
    private mutating func switchTableIndexInStream(_ switchInfo: SwitchInfo, in context: inout GeneratorContext) -> UInt32 {
        let offset = Int(switchInfo.bytecodeOffset)
        switch switchInfo.switchType {
        case .Immediate, .ImmediateList:
            return OpSwitchImm.decode(at: offset, of: &sink, context: &context).tableIndex
        case .Character, .CharacterList:
            return OpSwitchChar.decode(at: offset, of: &sink, context: &context).tableIndex
        default:
            return OpSwitchString.decode(at: offset, of: &sink, context: &context).tableIndex
        }
    }

    // Inserts `key` into the ascending `keys` where it is absent, and says whether it was: HashSet<int32_t>::add's
    // isNewEntry for the C++'s alreadyHandled, by a binary search.
    private static func insertIfAbsent(_ key: Int32, intoSorted keys: inout UniqueArray<Int32>) -> Bool {
        var low = 0
        var high = keys.count
        while low < high {
            let middle = low + (high - low) / 2
            if keys[middle] < key {
                low = middle + 1
            } else {
                high = middle
            }
        }
        if low < keys.count && keys[low] == key {
            return false
        }
        keys.append(key)
        var position = keys.count - 1
        while position > low {
            keys[position] = keys[position - 1]
            position -= 1
        }
        keys[low] = key
        return true
    }
}

// MARK: For-in

extension BytecodeGenerator {
    mutating func emitGetPropertyEnumerator(_ dst: RegisterID, base: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        OpGetPropertyEnumerator.emit(into: &sink, context: &context, dst: dst.virtualRegister, base: base.virtualRegister)
        return dst
    }

    mutating func emitEnumeratorNext(
        propertyName: RegisterID,
        mode: RegisterID,
        index: RegisterID,
        base: RegisterID,
        enumerator: RegisterID,
        in context: inout GeneratorContext
    ) {
        OpEnumeratorNext.emit(
            into: &sink,
            context: &context,
            propertyName: propertyName.virtualRegister,
            mode: mode.virtualRegister,
            index: index.virtualRegister,
            base: base.virtualRegister,
            enumerator: enumerator.virtualRegister
        )
    }

    mutating func emitEnumeratorHasOwnProperty(
        _ dst: RegisterID,
        base: RegisterID,
        mode: RegisterID,
        propertyName: RegisterID,
        index: RegisterID,
        enumerator: RegisterID,
        in context: inout GeneratorContext
    ) -> RegisterID {
        OpEnumeratorHasOwnProperty.emit(
            into: &sink,
            context: &context,
            dst: dst.virtualRegister,
            base: base.virtualRegister,
            mode: mode.virtualRegister,
            propertyName: propertyName.virtualRegister,
            index: index.virtualRegister,
            enumerator: enumerator.virtualRegister
        )
        return dst
    }

    mutating func pushForInScope(
        local: RegisterID,
        propertyName: RegisterID,
        propertyOffset: RegisterID,
        enumerator: RegisterID,
        mode: RegisterID,
        base: Variable?,
        in context: inout GeneratorContext
    ) {
        let bodyBytecodeStartOffset = UInt32(instructionCount(in: &context))
        for register in [local, propertyName, propertyOffset, enumerator, mode] {
            scratch.value.registers.retainUse(register)
        }
        scratch.value.usedTables.insert(.forInContextStack)
        scratch.value.forInContextStack.append(
            ForInContext(
                local: local,
                propertyName: propertyName,
                propertyOffset: propertyOffset,
                enumerator: enumerator,
                mode: mode,
                baseVariable: base?.identity,
                bodyBytecodeStartOffset: bodyBytecodeStartOffset
            )
        )
        disablePeepholeOptimization()
    }

    mutating func popForInScope(local: RegisterID, in context: inout GeneratorContext) {
        let bodyBytecodeEndOffset = UInt32(instructionCount(in: &context))
        precondition(!scratch.value.forInContextStack.isEmpty, "no for-in context")
        let forInContext = scratch.value.forInContextStack.removeLast()
        forInContext.finalize(&self, bodyBytecodeEndOffset: bodyBytecodeEndOffset, in: &context)
        // In the C++ destructor's order.
        scratch.value.registers.releaseUse(forInContext.mode)
        scratch.value.registers.releaseUse(forInContext.enumerator)
        scratch.value.registers.releaseUse(forInContext.propertyOffset)
        scratch.value.registers.releaseUse(forInContext.propertyName)
        scratch.value.registers.releaseUse(forInContext.local)
    }

    func findForInContext(_ property: RegisterID) -> Int? {
        scratch.value.innermostForInContext(enumerating: property)
    }
}

// MARK: Iterators

extension BytecodeGenerator {
    mutating func emitIteratorOpen(
        _ iterator: RegisterID,
        nextOrIndex: RegisterID,
        symbolIterator: RegisterID,
        iterable: inout CallArguments,
        _ node: ThrowableExpressionData,
        in context: inout GeneratorContext
    ) {
        let callFrame = reserveCallFrame(in: &context)
        defer { releaseCallFrame(callFrame) }

        if shouldEmitDebugHooks {
            emitDebugHook(JSC.WillExecuteExpression, node.divotStart, in: &context)
        }

        emitExpressionInfo(divot: node.divot, divotStart: node.divotStart, divotEnd: node.divotEnd, in: &context)
        OpIteratorOpen.emit(
            into: &sink,
            context: &context,
            iterator: iterator.virtualRegister,
            next: nextOrIndex.virtualRegister,
            symbolIterator: symbolIterator.virtualRegister,
            iterable: iterable.thisRegister.virtualRegister,
            stackOffset: iterable.stackOffset,
            iterableValueProfile: nextValueProfileIndex(in: &context),
            iteratorValueProfile: nextValueProfileIndex(in: &context),
            nextValueProfile: nextValueProfileIndex(in: &context)
        )
    }

    mutating func emitIteratorNext(
        done: RegisterID,
        value: RegisterID,
        iterable: RegisterID,
        nextOrIndex: RegisterID,
        iterator: inout CallArguments,
        _ node: ThrowableExpressionData,
        in context: inout GeneratorContext
    ) {
        let callFrame = reserveCallFrame(in: &context)
        defer { releaseCallFrame(callFrame) }

        if shouldEmitDebugHooks {
            emitDebugHook(JSC.WillExecuteExpression, node.divotStart, in: &context)
        }

        emitExpressionInfo(divot: node.divot, divotStart: node.divotStart, divotEnd: node.divotEnd, in: &context)
        assert(scratch.value.registers.isTemporary(iterable) && scratch.value.registers.isTemporary(nextOrIndex))
        OpIteratorNext.emit(
            into: &sink,
            context: &context,
            done: done.virtualRegister,
            value: value.virtualRegister,
            iterable: iterable.virtualRegister,
            next: nextOrIndex.virtualRegister,
            iterator: iterator.thisRegister.virtualRegister,
            stackOffset: iterator.stackOffset,
            nextResultValueProfile: nextValueProfileIndex(in: &context),
            doneValueProfile: nextValueProfileIndex(in: &context),
            valueValueProfile: nextValueProfileIndex(in: &context)
        )
    }

    private mutating func emitCallIterator(
        _ iterator: RegisterID,
        argument: RegisterID,
        _ node: ThrowableExpressionData,
        in context: inout GeneratorContext
    ) -> RegisterID {
        var arguments = CallArguments(&self, nil, in: &context)
        move(arguments.thisRegister, argument, in: &context)
        emitCall(
            iterator,
            iterator,
            .noExpectedFunction,
            &arguments,
            divot: node.divot,
            divotStart: node.divotStart,
            divotEnd: node.divotEnd,
            .no,
            in: &context
        )
        arguments.release(in: &self)
        return iterator
    }

    mutating func emitGetGenericIterator(
        _ argument: RegisterID,
        _ node: ThrowableExpressionData,
        in context: inout GeneratorContext
    ) -> RegisterID {
        emitExpressionInfo(divot: node.divot, divotStart: node.divotStart, divotEnd: node.divotEnd, in: &context)
        let iterator = emitGetById(
            newTemporary(in: &context),
            base: argument,
            property: .iteratorSymbol,
            in: &context
        )
        scratch.value.registers.retainUse(iterator)
        defer { scratch.value.registers.releaseUse(iterator) }
        _ = emitCallIterator(iterator, argument: argument, node, in: &context)
        return iterator
    }

    mutating func emitIteratorGenericNext(
        _ dst: RegisterID,
        nextMethod: RegisterID,
        iterator: RegisterID,
        _ node: ThrowableExpressionData,
        _ emitAwait: EmitAwait = .no,
        in context: inout GeneratorContext
    ) -> RegisterID {
        var nextArguments = CallArguments(&self, nil, in: &context)
        move(nextArguments.thisRegister, iterator, in: &context)
        emitCall(
            dst,
            nextMethod,
            .noExpectedFunction,
            &nextArguments,
            divot: node.divot,
            divotStart: node.divotStart,
            divotEnd: node.divotEnd,
            .no,
            in: &context
        )
        if emitAwait == .yes {
            _ = self.emitAwait(dst, dst, node.divot, in: &context)
        }
        nextArguments.release(in: &self)

        let typeIsObject = newLabel()
        defer { sink.labels.releaseUse(typeIsObject) }
        emitJumpIfTrue(emitIsObject(newTemporary(in: &context), dst, in: &context), typeIsObject, in: &context)
        emitThrowTypeError(.iteratorResultNotObject, in: &context)
        emitLabel(typeIsObject, in: &context)
        return dst
    }

    mutating func emitIteratorGenericNextWithValue(
        _ dst: RegisterID,
        nextMethod: RegisterID,
        iterator: RegisterID,
        value: RegisterID,
        _ node: ThrowableExpressionData,
        in context: inout GeneratorContext
    ) -> RegisterID {
        var nextArguments = CallArguments(&self, nil, additionalArguments: 1, in: &context)
        move(nextArguments.thisRegister, iterator, in: &context)
        move(nextArguments.argumentRegister(0), value, in: &context)
        emitCall(
            dst,
            nextMethod,
            .noExpectedFunction,
            &nextArguments,
            divot: node.divot,
            divotStart: node.divotStart,
            divotEnd: node.divotEnd,
            .no,
            in: &context
        )
        nextArguments.release(in: &self)
        return dst
    }

    mutating func emitIteratorGenericClose(
        _ iterator: RegisterID,
        _ node: ThrowableExpressionData,
        _ emitAwait: EmitAwait = .no,
        in context: inout GeneratorContext
    ) {
        let done = newLabel()
        defer { sink.labels.releaseUse(done) }
        let returnMethod = emitGetById(
            newTemporary(in: &context),
            base: iterator,
            property: .returnKeyword,
            in: &context
        )
        scratch.value.registers.retainUse(returnMethod)
        defer { scratch.value.registers.releaseUse(returnMethod) }
        emitJumpIfTrue(emitIsUndefinedOrNull(newTemporary(in: &context), returnMethod, in: &context), done, in: &context)

        let value = newRetainedTemporary(in: &context)
        defer { scratch.value.registers.releaseUse(value) }
        var returnArguments = CallArguments(&self, nil, in: &context)
        defer { returnArguments.release(in: &self) }
        move(returnArguments.thisRegister, iterator, in: &context)
        emitCall(
            value,
            returnMethod,
            .noExpectedFunction,
            &returnArguments,
            divot: node.divot,
            divotStart: node.divotStart,
            divotEnd: node.divotEnd,
            .no,
            in: &context
        )

        if emitAwait == .yes {
            _ = self.emitAwait(value, value, node.divot, in: &context)
        }

        emitJumpIfTrue(emitIsObject(newTemporary(in: &context), value, in: &context), done, in: &context)
        emitThrowTypeError(.iteratorResultNotObject, in: &context)
        emitLabel(done, in: &context)
    }

    // One shared copy out of line, so that the close and its generic close are not copied into every array pattern
    // and for-of site.
    @inline(never)
    mutating func emitIteratorClose(
        _ iterator: RegisterID,
        nextOrIndex: RegisterID,
        iterable: RegisterID,
        _ node: ThrowableExpressionData,
        in context: inout GeneratorContext
    ) {
        let done = newLabel()
        defer { sink.labels.releaseUse(done) }
        OpIteratorCloseCheck.emit(
            into: &sink,
            context: &context,
            iterator: iterator.virtualRegister,
            next: nextOrIndex.virtualRegister,
            iterable: iterable.virtualRegister,
            targetLabel: sink.labels.bind(done)
        )
        emitIteratorGenericClose(iterator, node, in: &context)
        emitLabel(done, in: &context)
    }

    mutating func emitAsyncIteratorOpen(
        _ iterator: RegisterID,
        next: RegisterID,
        symbolIterator: RegisterID,
        iterable: inout CallArguments,
        _ node: ThrowableExpressionData,
        in context: inout GeneratorContext
    ) {
        // Reserve space for call frame. Mirrors emitIteratorOpen.
        let callFrame = reserveCallFrame(in: &context)
        defer { releaseCallFrame(callFrame) }

        if shouldEmitDebugHooks {
            emitDebugHook(JSC.WillExecuteExpression, node.divotStart, in: &context)
        }

        emitExpressionInfo(divot: node.divot, divotStart: node.divotStart, divotEnd: node.divotEnd, in: &context)
        OpAsyncIteratorOpen.emit(
            into: &sink,
            context: &context,
            iterator: iterator.virtualRegister,
            next: next.virtualRegister,
            symbolIterator: symbolIterator.virtualRegister,
            iterable: iterable.thisRegister.virtualRegister,
            stackOffset: iterable.stackOffset,
            iterableValueProfile: nextValueProfileIndex(in: &context),
            iteratorValueProfile: nextValueProfileIndex(in: &context),
            nextValueProfile: nextValueProfileIndex(in: &context)
        )
    }

    mutating func emitGetGenericAsyncIterator(
        _ iterator: RegisterID,
        next: RegisterID,
        subject: RegisterID,
        _ node: ThrowableExpressionData,
        in context: inout GeneratorContext
    ) {
        emitExpressionInfo(divot: node.divot, divotStart: node.divotStart, divotEnd: node.divotEnd, in: &context)
        let symbolAsyncIterator = emitGetById(
            newTemporary(in: &context),
            base: subject,
            property: .asyncIteratorSymbol,
            in: &context
        )
        scratch.value.registers.retainUse(symbolAsyncIterator)
        defer { scratch.value.registers.releaseUse(symbolAsyncIterator) }
        var arguments = CallArguments(&self, nil, in: &context)
        defer { arguments.release(in: &self) }
        move(arguments.thisRegister, subject, in: &context)
        emitAsyncIteratorOpen(iterator, next: next, symbolIterator: symbolAsyncIterator, iterable: &arguments, node, in: &context)
    }

    mutating func emitAsyncIteratorNext(
        _ dst: RegisterID,
        next: RegisterID,
        iterator: RegisterID,
        value: RegisterID?,
        _ node: ThrowableExpressionData,
        in context: inout GeneratorContext
    ) -> RegisterID {
        // dst is allowed to alias value (emitDelegateYield's async path reuses one temporary for both):
        // value is read into the call's argument register below before dst is written by OpAsyncIteratorNext::emit.
        var nextArguments = CallArguments(&self, nil, additionalArguments: value == nil ? 0 : 1, in: &context)
        defer { nextArguments.release(in: &self) }
        move(nextArguments.thisRegister, iterator, in: &context)
        if let value {
            move(nextArguments.argumentRegister(0), value, in: &context)
        }

        // Reserve space for call frame. Mirrors emitIteratorNext / emitAsyncIteratorOpen; the generic
        // branch of op_async_iterator_next makes a real next.call(iterator), so numCalleeLocals must
        // cover the callee frame header sitting below argv.
        let callFrame = reserveCallFrame(in: &context)
        defer { releaseCallFrame(callFrame) }

        emitExpressionInfo(divot: node.divot, divotStart: node.divotStart, divotEnd: node.divotEnd, in: &context)
        guard let generator = generatorRegister else { preconditionFailure("an async iteration is in a generator") }
        OpAsyncIteratorNext.emit(
            into: &sink,
            context: &context,
            dst: kill(dst, in: &context).virtualRegister,
            next: next.virtualRegister,
            iterator: nextArguments.thisRegister.virtualRegister,
            driver: generator.virtualRegister,
            hasValue: value != nil,
            stackOffset: nextArguments.stackOffset,
            valueProfile: nextValueProfileIndex(in: &context)
        )
        return dst
    }
}

// MARK: Generators and async functions

extension BytecodeGenerator {
    // JSAsyncGenerator::reasonShift; the C++ context static_asserts that the two are equal.
    private static let reasonShift: Int32 = 2

    mutating func emitYieldPoint(_ argument: RegisterID, _ reason: JSC.JSGenAsyncGeneratorSuspendReason, in context: inout GeneratorContext)
    {
        let mergePoint = newLabel()
        defer { sink.labels.releaseUse(mergePoint) }
        let yieldPointIndex = yieldPoints
        yieldPoints += 1
        var state = Int32(yieldPointIndex) + 1
        if parseMode == .AsyncGeneratorBodyMode {
            state = (state << Self.reasonShift) | Int32(reason.rawValue)
        }
        emitGeneratorStateChange(state, in: &context)

        // Split the try range here.
        let savePoint = newEmittedLabel(in: &context)
        defer { sink.labels.releaseUse(savePoint) }
        for index in scratch.value.tryContextStack.indices.reversed() {
            let tryContext = scratch.value.tryContextStack[index]
            // The range takes over the context's reference to its start.
            sink.labels.retainUse(savePoint)
            scratch.value.usedTables.insert(.tryRanges)
            scratch.value.tryRanges.append(TryRange(start: tryContext.start, end: savePoint, tryData: tryContext.tryData))
            // Try range will be restared at the merge point.
            sink.labels.retainUse(mergePoint)
            scratch.value.tryContextStack[index] = TryContext(start: mergePoint, tryData: tryContext.tryData)
        }

        let savedTryContextStack = exchange(&scratch.value.tryContextStack, with: UniqueArray())
        OpYield.emit(into: &sink, context: &context, yieldPoint: yieldPointIndex, argument: argument.virtualRegister)

        // Restore the try contexts, which start offset is updated to the merge point.
        scratch.value.usedTables.insert(.tryContextStack)
        scratch.value.tryContextStack = savedTryContextStack
        emitLabel(mergePoint, in: &context)

        // The body is resumed with an undefined |this| because super() may not have run when the generator was created.
        if parseMode == .AsyncArrowFunctionBodyMode && isDerivedConstructorContext && (scopeNode.usesThis || scopeNode.usesSuperProperty) {
            emitLoadThisFromArrowFunctionLexicalEnvironment(in: &context)
        }
    }

    mutating func emitGeneratorStateChange(_ state: Int32, in context: inout GeneratorContext) {
        // FIXME: It seems like this will create a lot of constants if there are many yield points. Maybe we should op_inc the old state. https://bugs.webkit.org/show_bug.cgi?id=222254
        let completedState = loadConstant(GeneratorContext.encodedNumber(state), in: &context)
        guard let generator = generatorRegister else { preconditionFailure("a yield point is in a generator") }
        let field: JSC.JSGenInternalField = JSC.isModuleParseMode(parseMode) ? .ModuleRecordState : .GeneratorState
        emitPutInternalField(generator, index: context.internalFieldIndex(field), value: completedState, in: &context)
    }

    private mutating func emitJumpIfResumeMode(_ mode: JSC.JSGenGeneratorResumeMode, _ target: Label, in context: inout GeneratorContext) {
        let isMode = emitEqualityOp(
            .stricteq,
            dst: newTemporary(in: &context),
            generatorResumeModeRegister,
            loadConstant(mode, in: &context),
            in: &context
        )
        emitJumpIfTrue(isMode, target, in: &context)
    }

    mutating func emitYield(_ argument: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        // For async generators the operand is Awaited by the driver (reason Yield), not here, so there is no
        // extra yield point. `yield*` instead suspends with YieldNoAwait (see emitDelegateYield) so the driver
        // skips that await.
        emitYieldPoint(argument, .Yield, in: &context)

        let normalLabel = newLabel()
        defer { sink.labels.releaseUse(normalLabel) }
        emitJumpIfResumeMode(.NormalMode, normalLabel, in: &context)

        let throwLabel = newLabel()
        defer { sink.labels.releaseUse(throwLabel) }
        emitJumpIfResumeMode(.ThrowMode, throwLabel, in: &context)

        // Return.
        let returnRegister = generatorValueRegister
        scratch.value.registers.retainUse(returnRegister)
        let hasFinally = emitReturnViaFinallyIfNeeded(returnRegister, in: &context)
        if !hasFinally {
            emitReturn(returnRegister, in: &context)
        }
        scratch.value.registers.releaseUse(returnRegister)

        // Throw.
        emitLabel(throwLabel, in: &context)
        emitThrow(generatorValueRegister, in: &context)

        // Normal.
        emitLabel(normalLabel, in: &context)
        return generatorValueRegister
    }

    mutating func emitAwait(
        _ dst: RegisterID,
        _ src: RegisterID,
        _ position: JSC.JSTextPosition,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        emitDebugHook(JSC.WillAwait, position, data: generatorRegister, in: &context)
        emitYieldPoint(src, .Await, in: &context)

        let normalLabel = newLabel()
        defer { sink.labels.releaseUse(normalLabel) }
        emitJumpIfResumeMode(.NormalMode, normalLabel, in: &context)
        emitThrow(generatorValueRegister, in: &context)

        emitLabel(normalLabel, in: &context)
        // nil for an ignored result (an `await` statement), where move() returns nil.
        let result = move(dst, generatorValueRegister, in: &context)
        emitDebugHook(JSC.DidAwait, position, data: generatorRegister, in: &context)
        return result
    }
}

// MARK: For-of and yield*

extension BytecodeGenerator {
    mutating func emitEnumeration(
        _ node: ThrowableExpressionData,
        subject subjectNode: ExprID,
        forOf forLoopNode: StmtID? = nil,
        forLoopSymbolTable: RegisterID? = nil,
        in context: inout GeneratorContext,
        _ callBack: (inout BytecodeGenerator, inout GeneratorContext, RegisterID) -> Void
    ) {
        let forOfLoop = forLoopNode.map { forOfLoop($0) }
        if let forOfLoop, forOfLoop.isForAwait {
            assert(JSC.isAsyncFunctionParseMode(parseMode) || JSC.isModuleParseMode(parseMode))

            let subject = newRetainedTemporary(in: &context)
            defer { scratch.value.registers.releaseUse(subject) }
            emitNode(subject, subjectNode, in: &context)

            let iterator = newRetainedTemporary(in: &context)
            defer { scratch.value.registers.releaseUse(iterator) }
            let nextMethod = newRetainedTemporary(in: &context)
            defer { scratch.value.registers.releaseUse(nextMethod) }

            emitGetGenericAsyncIterator(iterator, next: nextMethod, subject: subject, node, in: &context)

            let loopDone = newLabel()
            defer { sink.labels.releaseUse(loopDone) }

            let finallyLabel = newLabel()
            defer { sink.labels.releaseUse(finallyLabel) }
            let finallyContext = newFinallyContext(finallyLabel: finallyLabel, in: &context)
            defer { releaseFinallyContext(finallyContext) }
            pushFinallyControlFlowScope(finallyContext)

            do {
                let scope = newLabelScope(.loop)
                defer { scratch.value.labelScopes.releaseUse(scope) }
                guard let continueTarget = scratch.value.labelScopes[scope].continueTarget else {
                    preconditionFailure("a loop has a continue target")
                }
                let value = newRetainedTemporary(in: &context)
                defer { scratch.value.registers.releaseUse(value) }
                emitLoad(value, GeneratorContext.encodedUndefined(), in: &context)

                emitJump(continueTarget, in: &context)

                let loopStart = newLabel()
                defer { sink.labels.releaseUse(loopStart) }
                emitLabel(loopStart, in: &context)
                emitLoopHint(in: &context)

                emitTryWithFinallyThatDoesNotShadowException(
                    finallyContext,
                    emitTry: { generator, context in
                        callBack(&generator, &context, value)
                        generator.emitJump(continueTarget, in: &context)
                    },
                    emitFinally: { generator, context in
                        generator.emitIteratorGenericClose(iterator, node, .yes, in: &context)
                    },
                    in: &context
                )

                emitLabel(continueTarget, in: &context)
                prepareLexicalScopeForNextForLoopIteration(
                    VariableEnvironmentNode(lexicalVariables: forOfLoop.enumeration.lexicalVariables),
                    forLoopSymbolTable,
                    in: &context
                )
                emitDebugHook(forOfLoop.enumeration.lexpr, in: &context)

                do {
                    _ = emitAsyncIteratorNext(value, next: nextMethod, iterator: iterator, value: nil, node, in: &context)
                    _ = emitAwait(value, value, node.divot, in: &context)

                    let typeIsObject = newLabel()
                    defer { sink.labels.releaseUse(typeIsObject) }
                    emitJumpIfTrue(emitIsObject(newTemporary(in: &context), value, in: &context), typeIsObject, in: &context)
                    emitThrowTypeError(.iteratorResultNotObject, in: &context)
                    emitLabel(typeIsObject, in: &context)

                    emitJumpIfTrue(
                        emitGetById(newTemporary(in: &context), base: value, property: .done, in: &context),
                        loopDone,
                        in: &context
                    )
                    _ = emitGetById(value, base: value, property: .value, in: &context)
                    emitJump(loopStart, in: &context)
                }

                let breakLabelIsBound = scratch.value.labelScopes.breakTargetMayBeBound(scope, labels: sink.labels)
                if breakLabelIsBound {
                    emitLabel(scratch.value.labelScopes[scope].breakTarget, in: &context)
                }
                popFinallyControlFlowScope()
                if breakLabelIsBound {
                    // IteratorClose sequence for break-ed control flow.
                    emitIteratorGenericClose(iterator, node, .yes, in: &context)
                }
            }
            emitLabel(loopDone, in: &context)
            return
        }

        let iterable = newRetainedTemporary(in: &context)
        defer { scratch.value.registers.releaseUse(iterable) }
        emitNode(iterable, subjectNode, in: &context)

        let nextOrIndex = newRetainedTemporary(in: &context)
        defer { scratch.value.registers.releaseUse(nextOrIndex) }
        let iterator = newRetainedTemporary(in: &context)
        defer { scratch.value.registers.releaseUse(iterator) }
        do {
            emitExpressionInfo(divot: node.divot, divotStart: node.divotStart, divotEnd: node.divotEnd, in: &context)
            let iteratorSymbol = emitGetById(
                newTemporary(in: &context),
                base: iterable,
                property: .iteratorSymbol,
                in: &context
            )
            scratch.value.registers.retainUse(iteratorSymbol)
            defer { scratch.value.registers.releaseUse(iteratorSymbol) }
            var arguments = CallArguments(&self, nil, in: &context)
            defer { arguments.release(in: &self) }
            move(arguments.thisRegister, iterable, in: &context)
            emitIteratorOpen(iterator, nextOrIndex: nextOrIndex, symbolIterator: iteratorSymbol, iterable: &arguments, node, in: &context)
        }

        let loopDone = newLabel()
        defer { sink.labels.releaseUse(loopDone) }

        // iterator's lifetime must be longer than IteratorCloseContext.
        let finallyLabel = newLabel()
        defer { sink.labels.releaseUse(finallyLabel) }
        let finallyContext = newFinallyContext(finallyLabel: finallyLabel, in: &context)
        defer { releaseFinallyContext(finallyContext) }
        pushFinallyControlFlowScope(finallyContext)

        do {
            let scope = newLabelScope(.loop)
            defer { scratch.value.labelScopes.releaseUse(scope) }
            guard let continueTarget = scratch.value.labelScopes[scope].continueTarget else {
                preconditionFailure("a loop has a continue target")
            }
            let value = newRetainedTemporary(in: &context)
            defer { scratch.value.registers.releaseUse(value) }
            emitLoad(value, GeneratorContext.encodedUndefined(), in: &context)

            let loopStart = newLabel()
            defer { sink.labels.releaseUse(loopStart) }
            emitLabel(loopStart, in: &context)
            emitLabel(continueTarget, in: &context)
            emitLoopHint(in: &context)

            if let forOfLoop {
                prepareLexicalScopeForNextForLoopIteration(
                    VariableEnvironmentNode(lexicalVariables: forOfLoop.enumeration.lexicalVariables),
                    forLoopSymbolTable,
                    in: &context
                )
                emitDebugHook(forOfLoop.enumeration.lexpr, in: &context)
            }

            do {
                let done = newRetainedTemporary(in: &context)
                defer { scratch.value.registers.releaseUse(done) }
                var nextArguments = CallArguments(&self, nil, in: &context)
                defer { nextArguments.release(in: &self) }
                move(nextArguments.thisRegister, iterator, in: &context)

                emitIteratorNext(
                    done: done,
                    value: value,
                    iterable: iterable,
                    nextOrIndex: nextOrIndex,
                    iterator: &nextArguments,
                    node,
                    in: &context
                )
                emitJumpIfTrue(done, loopDone, in: &context)
            }

            emitTryWithFinallyThatDoesNotShadowException(
                finallyContext,
                emitTry: { generator, context in
                    callBack(&generator, &context, value)
                    generator.emitJump(loopStart, in: &context)
                },
                emitFinally: { generator, context in
                    generator.emitIteratorClose(iterator, nextOrIndex: nextOrIndex, iterable: iterable, node, in: &context)
                },
                in: &context
            )

            let breakLabelIsBound = scratch.value.labelScopes.breakTargetMayBeBound(scope, labels: sink.labels)
            if breakLabelIsBound {
                emitLabel(scratch.value.labelScopes[scope].breakTarget, in: &context)
            }
            popFinallyControlFlowScope()
            if breakLabelIsBound {
                // IteratorClose sequence for break-ed control flow.
                emitIteratorClose(iterator, nextOrIndex: nextOrIndex, iterable: iterable, node, in: &context)
            }
        }
        emitLabel(loopDone, in: &context)
    }

    // A for-of loop's enumeration, as ForOfNode reads it.
    private func forOfLoop(_ node: StmtID) -> (enumeration: EnumerationStatement, isForAwait: Bool) {
        guard case .forOf(let enumeration, let isForAwait) = arena.value[node].kind else { preconditionFailure("not a for-of loop") }
        return (enumeration, isForAwait)
    }

    mutating func emitDelegateYield(
        _ argument: RegisterID,
        _ node: ThrowableExpressionData,
        in context: inout GeneratorContext
    ) -> RegisterID {
        let isAsync = parseMode == .AsyncGeneratorBodyMode
        let emitAwaitInClose: EmitAwait = isAsync ? .yes : .no

        let value = newRetainedTemporary(in: &context)
        defer { scratch.value.registers.releaseUse(value) }
        do {
            let iterator: RegisterID
            let nextMethod: RegisterID
            if isAsync {
                iterator = newRetainedTemporary(in: &context)
                nextMethod = newRetainedTemporary(in: &context)
                emitGetGenericAsyncIterator(iterator, next: nextMethod, subject: argument, node, in: &context)
            } else {
                iterator = emitGetGenericIterator(argument, node, in: &context)
                scratch.value.registers.retainUse(iterator)
                nextMethod = emitGetById(
                    newTemporary(in: &context),
                    base: iterator,
                    property: .next,
                    in: &context
                )
                scratch.value.registers.retainUse(nextMethod)
            }
            defer {
                scratch.value.registers.releaseUse(nextMethod)
                scratch.value.registers.releaseUse(iterator)
            }

            let loopDone = newLabel()
            defer { sink.labels.releaseUse(loopDone) }
            do {
                let nextElement = newLabel()
                defer { sink.labels.releaseUse(nextElement) }
                emitLoad(value, GeneratorContext.encodedUndefined(), in: &context)

                emitJump(nextElement, in: &context)

                let loopStart = newLabel()
                defer { sink.labels.releaseUse(loopStart) }
                emitLabel(loopStart, in: &context)
                emitLoopHint(in: &context)

                let branchOnResult = newLabel()
                defer { sink.labels.releaseUse(branchOnResult) }
                do {
                    // `yield*` delegates the inner iterator's value without an enclosing Await (for the async
                    // case, the iterator result is already Awaited below). YieldNoAwait tells the async driver
                    // not to await it again.
                    emitYieldPoint(value, .YieldNoAwait, in: &context)
                    move(value, generatorValueRegister, in: &context)

                    let normalLabel = newLabel()
                    defer { sink.labels.releaseUse(normalLabel) }
                    emitJumpIfResumeMode(.NormalMode, normalLabel, in: &context)

                    let returnLabel = newLabel()
                    defer { sink.labels.releaseUse(returnLabel) }
                    emitJumpIfResumeMode(.ReturnMode, returnLabel, in: &context)

                    // Throw. throw()/return() have no dedicated opcode, so call them generically (the fast
                    // async driver path only applies to the normal-mode next() below).
                    do {
                        let throwMethodFound = newLabel()
                        defer { sink.labels.releaseUse(throwMethodFound) }
                        let throwMethod = emitGetById(
                            newTemporary(in: &context),
                            base: iterator,
                            property: .throwKeyword,
                            in: &context
                        )
                        scratch.value.registers.retainUse(throwMethod)
                        defer { scratch.value.registers.releaseUse(throwMethod) }
                        emitJumpIfFalse(
                            emitIsUndefinedOrNull(newTemporary(in: &context), throwMethod, in: &context),
                            throwMethodFound,
                            in: &context
                        )

                        emitIteratorGenericClose(iterator, node, emitAwaitInClose, in: &context)

                        emitThrowTypeError(
                            .yieldDelegateWithoutThrow,
                            in: &context
                        )

                        emitLabel(throwMethodFound, in: &context)
                        var throwArguments = CallArguments(&self, nil, additionalArguments: 1, in: &context)
                        defer { throwArguments.release(in: &self) }
                        move(throwArguments.thisRegister, iterator, in: &context)
                        move(throwArguments.argumentRegister(0), value, in: &context)
                        emitCall(
                            value,
                            throwMethod,
                            .noExpectedFunction,
                            &throwArguments,
                            divot: node.divot,
                            divotStart: node.divotStart,
                            divotEnd: node.divotEnd,
                            .no,
                            in: &context
                        )

                        emitJump(branchOnResult, in: &context)
                    }

                    // Return.
                    emitLabel(returnLabel, in: &context)
                    do {
                        let returnMethodFound = newLabel()
                        defer { sink.labels.releaseUse(returnMethodFound) }
                        let returnMethod = emitGetById(
                            newTemporary(in: &context),
                            base: iterator,
                            property: .returnKeyword,
                            in: &context
                        )
                        scratch.value.registers.retainUse(returnMethod)
                        defer { scratch.value.registers.releaseUse(returnMethod) }
                        emitJumpIfFalse(
                            emitIsUndefinedOrNull(newTemporary(in: &context), returnMethod, in: &context),
                            returnMethodFound,
                            in: &context
                        )

                        if isAsync {
                            _ = emitAwait(value, value, node.divot, in: &context)
                        }

                        let returnSequence = newLabel()
                        defer { sink.labels.releaseUse(returnSequence) }
                        emitJump(returnSequence, in: &context)

                        emitLabel(returnMethodFound, in: &context)
                        var returnArguments = CallArguments(&self, nil, additionalArguments: 1, in: &context)
                        defer { returnArguments.release(in: &self) }
                        move(returnArguments.thisRegister, iterator, in: &context)
                        move(returnArguments.argumentRegister(0), value, in: &context)
                        emitCall(
                            value,
                            returnMethod,
                            .noExpectedFunction,
                            &returnArguments,
                            divot: node.divot,
                            divotStart: node.divotStart,
                            divotEnd: node.divotEnd,
                            .no,
                            in: &context
                        )

                        if isAsync {
                            _ = emitAwait(value, value, node.divot, in: &context)
                        }

                        let returnIteratorResultIsObject = newLabel()
                        defer { sink.labels.releaseUse(returnIteratorResultIsObject) }
                        emitJumpIfTrue(
                            emitIsObject(newTemporary(in: &context), value, in: &context),
                            returnIteratorResultIsObject,
                            in: &context
                        )
                        emitThrowTypeError(.iteratorResultNotObject, in: &context)

                        emitLabel(returnIteratorResultIsObject, in: &context)

                        let returnFromGenerator = newLabel()
                        defer { sink.labels.releaseUse(returnFromGenerator) }
                        emitJumpIfTrue(
                            emitGetById(newTemporary(in: &context), base: value, property: .done, in: &context),
                            returnFromGenerator,
                            in: &context
                        )

                        _ = emitGetById(value, base: value, property: .value, in: &context)
                        emitJump(loopStart, in: &context)

                        emitLabel(returnFromGenerator, in: &context)
                        _ = emitGetById(value, base: value, property: .value, in: &context)

                        emitLabel(returnSequence, in: &context)
                        let hasFinally = emitReturnViaFinallyIfNeeded(value, in: &context)
                        if !hasFinally {
                            emitReturn(value, in: &context)
                        }
                    }

                    // Normal.
                    emitLabel(normalLabel, in: &context)
                }

                emitLabel(nextElement, in: &context)
                if isAsync {
                    _ = emitAsyncIteratorNext(value, next: nextMethod, iterator: iterator, value: value, node, in: &context)
                } else {
                    _ = emitIteratorGenericNextWithValue(
                        value,
                        nextMethod: nextMethod,
                        iterator: iterator,
                        value: value,
                        node,
                        in: &context
                    )
                }

                emitLabel(branchOnResult, in: &context)

                if isAsync {
                    _ = emitAwait(value, value, node.divot, in: &context)
                }

                let iteratorValueIsObject = newLabel()
                defer { sink.labels.releaseUse(iteratorValueIsObject) }
                emitJumpIfTrue(emitIsObject(newTemporary(in: &context), value, in: &context), iteratorValueIsObject, in: &context)
                emitThrowTypeError(.iteratorResultNotObject, in: &context)
                emitLabel(iteratorValueIsObject, in: &context)

                emitJumpIfTrue(
                    emitGetById(newTemporary(in: &context), base: value, property: .done, in: &context),
                    loopDone,
                    in: &context
                )
                _ = emitGetById(value, base: value, property: .value, in: &context)

                emitJump(loopStart, in: &context)
            }
            emitLabel(loopDone, in: &context)
        }

        _ = emitGetById(value, base: value, property: .value, in: &context)
        return value
    }
}
