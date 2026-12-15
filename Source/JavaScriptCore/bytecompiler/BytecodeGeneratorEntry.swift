// Copyright (C) 2008-2024 Apple Inc. All rights reserved.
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

// MARK: The generate entries

// The entry the C++ context's generate functions call, with the generator's inputs held on the caller's stack under
// DeferGC; the caller maps the outcome to a ParserError. The generator is constructed over the root, then generate();
// the root kind is the scope node's, and the init dispatches on it.
//
// FIXME: Take the parsed root itself rather than a handle into the root table once a ~Copyable struct can be exposed
// to C++ (rdar://126558127).
@_expose(Cxx)
func generateBytecode(_ context: inout JSC.BytecodeGeneratorContext, _ handle: JSC.ParsedRootHandle) -> JSC.JSGenOutcome {
    let traits = context.codeBlockTraits()
    var codeGenerationMode = CodeGenerationMode()
    if traits.usesTypeProfiler {
        codeGenerationMode.insert(.typeProfiler)
    }
    if traits.usesControlFlowProfiler {
        codeGenerationMode.insert(.controlFlowProfiler)
    }
    if traits.usesDebugger {
        codeGenerationMode.insert(.debugger)
    }
    var parameterNames = UniqueArray<IdentifierKey>()
    if let count = Optional(fromCxx: context.wrapperFunctionParameterNamesSnapshot()) {
        parameterNames.reserveCapacity(Int(count))
        for index in 0..<count {
            parameterNames.append(IdentifierKey.of(context.snapshotName(index), in: &context))
        }
    }
    let codeBlock = CodeBlockTraits(
        isConstructor: traits.isConstructor,
        isArrowFunction: traits.isArrowFunction,
        isClassContext: traits.isClassContext,
        privateBrandRequirement: traits.privateBrandRequirement,
        constructorKind: traits.constructorKind,
        superBinding: traits.superBinding,
        scriptMode: traits.scriptMode,
        needsClassFieldInitializer: traits.needsClassFieldInitializer,
        parseMode: traits.parseMode,
        evalContextType: traits.evalContextType,
        isBuiltinFunction: traits.isBuiltinFunction,
        isBuiltinDefaultClassConstructor: traits.isBuiltinDefaultClassConstructor,
        isArrowFunctionContext: traits.isArrowFunctionContext,
        derivedContextType: traits.derivedContextType
    )
    // The root and its cell's generator scratch stay in the cell for the call, and the generator reads them there.
    return ParsedRootSwift.withRootAndGeneratorScratch(handle) { arena, scope, scratch in
        var generator = BytecodeGenerator(
            arena: Ref(arena),
            scratch: MutableRef(&scratch),
            scopeNode: scope,
            codeBlock: codeBlock,
            codeType: traits.codeType,
            codeGenerationMode: codeGenerationMode,
            generatorOrAsyncWrapperFunctionParameterNames: exchange(&parameterNames, with: UniqueArray()),
            in: &context
        )
        let outcome = generator.generate(in: &context)
        generator.finish()
        return outcome
    }
}

// MARK: Generation

extension BytecodeGenerator {
    // The root's bytecode, the catch handlers and the async parameters' rejection, the
    // exception handlers, generatorification, then the code block finalized. The instruction count
    // is the context's (finalizeCodeBlock records it), which the entry's compile-time log reads.
    mutating func generate(in context: inout GeneratorContext) -> JSC.JSGenOutcome {
        if outOfMemoryDuringConstruction {
            return .OutOfMemory
        }

        var callingNonCallableConstructor = false
        switch constructorKind {
        case .None:
            break
        case .Naked, .Base, .Extends:
            callingNonCallableConstructor = !isConstructor
        @unknown default:
            preconditionFailure("not a constructor kind")
        }

        context.setThisRegister(thisRegister.virtualRegister)

        emitLogShadowChickenPrologueIfNecessary(in: &context)

        if !callingNonCallableConstructor {
            // If we have declared a variable named "arguments" and we are using arguments then we should
            // perform that assignment now.
            if needToInitializeArguments {
                guard let argumentsRegister else { preconditionFailure("arguments to initialize without a register") }
                _ = initializeVariable(variable(name(.Arguments, in: &context), in: &context), value: argumentsRegister, in: &context)
            }

            emitFunctionsToInitialize(in: &context)

            emitScopeNodeBytecode(in: &context)
        } else {
            // At this point we would have emitted an unconditional throw followed by some nonsense that's
            // just an artifact of how this generator is structured. That code never runs, but it confuses
            // bytecode analyses because it constitutes an unterminated basic block. So, we terminate the
            // basic block the strongest way possible.
            emitUnreachable(in: &context)
        }

        emitExceptionHandlers(in: &context)

        if let info = asyncFuncParametersTryCatchInfo {
            emitAsyncFuncParametersCatch(info, in: &context)
        }

        scratch.value.staticPropertyAnalyzer.kill(sink: &sink, context: &context)

        addExceptionHandlers(in: &context)

        if needsGeneratorification {
            let dump = options.dumpBytecodesBeforeGeneratorification
            if dump {
                context.dumpBytecodesForGeneratorification(false)
            }
            performGeneratorification(in: &context)
            if dump {
                context.dumpBytecodesForGeneratorification(true)
            }
        }

        precondition(context.numCalleeLocals() < UInt32(FirstConstantRegisterIndex))
        let size = instructionCount(in: &context)
        if !context.finalizeCodeBlock() {
            return .OutOfMemory
        }

        // We limit total bytecode sequence size to int32_t so that we can use int32_t jump offsets.
        // Also, this allows us to use one bit of bytecode for some flag, including "ignore-result-flag".
        if size > Int(Int32.max) {
            return .OutOfMemory
        }

        if expressionTooDeep {
            return .OutOfMemory
        }
        return .Generated
    }

    // The functions the constructor queued (m_functionsToInitialize), created and bound in order.
    private mutating func emitFunctionsToInitialize(in context: inout GeneratorContext) {
        let shouldHoistInEval = codeType == JSC.EvalCode && !ecmaMode.isStrict()
        var topLevelScope: RegisterID?
        defer {
            if let topLevelScope {
                scratch.value.registers.releaseUse(topLevelScope)
            }
        }
        // Nothing below queues a function, so the count read once is the list's (as the C++ loop over the Vector).
        let functionCount = scratch.value.functionsToInitialize.count
        defer { assert(scratch.value.functionsToInitialize.count == functionCount) }
        for position in 0..<functionCount {
            let function = scratch.value.functionsToInitialize[position]
            let metadata = function.metadata
            switch function.type {
            case .normalFunctionVariable:
                let variable = variable(context.functionMetadataName(metadata.index), in: &context)
                if let local = variable.local {
                    _ = emitNewFunction(local, metadata, in: &context)
                } else {
                    let temp = newRetainedTemporary(in: &context)
                    defer { scratch.value.registers.releaseUse(temp) }
                    _ = emitNewFunction(temp, metadata, in: &context)
                    _ = initializeVariable(variable, value: temp, in: &context)
                }
            case .topLevelFunctionVariable:
                let temp = newRetainedTemporary(in: &context)
                defer { scratch.value.registers.releaseUse(temp) }
                _ = emitNewFunction(temp, metadata, in: &context)
                let identifier = context.functionMetadataName(metadata.index)
                if topLevelScope == nil {
                    // We know this will resolve to the top level scope or global object because our parser/global initialization code
                    // doesn't allow let/const/class variables to have the same names as functions.
                    // This is a top level function, and it's an error to ever create a top level function
                    // name that would resolve to a lexical variable. E.g:
                    // ```
                    //     function f() {
                    //         {
                    //             let x;
                    //             {
                    //             //// error thrown here
                    //                  eval("function x(){}");
                    //             }
                    //         }
                    //     }
                    // ```
                    // Therefore, we're guaranteed to have this resolve to a top level variable.
                    let resolvedScope =
                        shouldHoistInEval
                        ? emitResolveScopeForHoistingFuncDeclInEval(nil, identifier, in: &context)
                        : emitResolveScope(nil, Variable(key: key(of: identifier, in: &context)), in: &context)
                    guard let topLevelObjectScope = resolvedScope else {
                        preconditionFailure("a top level function resolves to the global scope")
                    }
                    scratch.value.registers.retainUse(topLevelObjectScope)
                    defer { scratch.value.registers.releaseUse(topLevelObjectScope) }

                    let scope = newBlockScopeVariable(in: &context)
                    scratch.value.registers.retainUse(scope)
                    topLevelScope = scope
                    move(scope, topLevelObjectScope, in: &context)
                }
                guard let scope = topLevelScope else { preconditionFailure("the top level scope is resolved") }
                if shouldHoistInEval {
                    _ = emitPutToScopeDynamic(
                        scope,
                        identifier,
                        value: temp,
                        JSC.ThrowIfNotFound,
                        .NotInitialization,
                        in: &context
                    )
                } else {
                    _ = emitPutToScope(
                        scope,
                        Variable(key: key(of: identifier, in: &context)),
                        value: temp,
                        JSC.ThrowIfNotFound,
                        .NotInitialization,
                        in: &context
                    )
                }
            }
        }
    }

    // The catch handlers the try contexts queued (m_exceptionHandlersToEmit): each op_catch becomes its try data's
    // target, and jumps to the target the try was pushed with.
    private mutating func emitExceptionHandlers(in context: inout GeneratorContext) {
        // The handlers queued before the first is emitted, in order.
        for handlerIndex in 0..<scratch.value.exceptionHandlersToEmit.count {
            let handler = scratch.value.exceptionHandlersToEmit[handlerIndex]
            let realCatchTarget = newLabel()
            let tryDataIndex = handler.tryData.index

            OpCatch.emit(
                into: &sink,
                context: &context,
                exception: handler.exceptionRegister,
                thrownValue: handler.thrownValueRegister
            )
            sink.setLocation(of: realCatchTarget, to: UInt32(sink.lastInstruction.offset), context: &context)
            if handler.completionTypeRegister.isValid() {
                let completionTypeRegister = RegisterID(.unpooled, handler.completionTypeRegister)
                let handlerType = scratch.value.tryData[tryDataIndex].handlerType
                let completionType: CompletionType =
                    handlerType == .Finally || handlerType == .SynthesizedFinally ? .throw : .normal
                _ = emitLoad(completionTypeRegister, completionType, in: &context)
            }

            emitJump(scratch.value.tryData[tryDataIndex].target, in: &context)
            // tryData->target = WTF::move(realCatchTarget): the try data takes the new label's reference and drops the
            // old one's.
            let previousTarget = scratch.value.tryData[tryDataIndex].target
            scratch.value.tryData[tryDataIndex].target = realCatchTarget
            sink.labels.releaseUse(previousTarget)
        }
    }

    // The async function's parameter rejection (m_asyncFuncParametersTryCatchInfo): the catch the parameters' try was
    // pushed with rejects the promise, or returns a rejected one when none was created yet.
    private mutating func emitAsyncFuncParametersCatch(_ info: AsyncFuncParametersTryCatchInfo, in context: inout GeneratorContext) {
        guard let catchStartLabel = info.catchStartLabel, let thrownValue = info.thrownValue else {
            preconditionFailure("the async parameters' try catch is set up")
        }
        emitLabel(catchStartLabel, in: &context)
        let divot = JSC.JSTextPosition(scopeNode.header.startOffset)
        if let promiseRegister {
            let rejectPromise = moveLinkTimeConstant(
                nil,
                .rejectPromiseWithFirstResolvingFunctionCallCheck,
                in: &context
            )
            scratch.value.registers.retainUse(rejectPromise)
            defer { scratch.value.registers.releaseUse(rejectPromise) }
            var args = CallArguments(&self, nil, additionalArguments: 2, in: &context)
            _ = emitLoad(args.thisRegister, GeneratorContext.encodedUndefined(), in: &context)
            move(args.argumentRegister(0), promiseRegister, in: &context)
            move(args.argumentRegister(1), thrownValue, in: &context)
            emitCallIgnoreResult(
                newTemporary(in: &context),
                rejectPromise,
                .noExpectedFunction,
                &args,
                divot: divot,
                divotStart: divot,
                divotEnd: divot,
                .no,
                in: &context
            )
            _ = emitReturn(promiseRegister, in: &context)
            args.release(in: &self)
        } else {
            // If we are not creating a promise yet, we can just do `return @newRejectedPromise(thrownValue)`.
            let newRejectedPromise = moveLinkTimeConstant(nil, .newRejectedPromise, in: &context)
            scratch.value.registers.retainUse(newRejectedPromise)
            defer { scratch.value.registers.releaseUse(newRejectedPromise) }
            var args = CallArguments(&self, nil, additionalArguments: 1, in: &context)
            _ = emitLoad(args.thisRegister, GeneratorContext.encodedUndefined(), in: &context)
            move(args.argumentRegister(0), thrownValue, in: &context)
            let result = newRetainedTemporary(in: &context)
            defer { scratch.value.registers.releaseUse(result) }
            _ = emitCall(
                result,
                newRejectedPromise,
                .noExpectedFunction,
                &args,
                divot: divot,
                divotStart: divot,
                divotEnd: divot,
                .no,
                in: &context
            )
            _ = emitReturn(result, in: &context)
            args.release(in: &self)
        }
    }

    // The try ranges as the code block's exception handlers (m_tryRanges), skipping the empty ones.
    private mutating func addExceptionHandlers(in context: inout GeneratorContext) {
        for rangeIndex in 0..<scratch.value.tryRanges.count {
            let range = scratch.value.tryRanges[rangeIndex]
            let start = sink.labels.location(of: range.start)
            let end = sink.labels.location(of: range.end)

            // This will happen for empty try blocks and for some cases of finally blocks:
            //
            // try {
            //    try {
            //    } finally {
            //        return 42;
            //        // *HERE*
            //    }
            // } finally {
            //    print("things");
            // }
            //
            // The return will pop scopes to execute the outer finally block. But this includes
            // popping the try context for the inner try. The try context is live in the fall-through
            // part of the finally block not because we will emit a handler that overlaps the finally,
            // but because we haven't yet had a chance to plant the catch target. Then when we finish
            // emitting code for the outer finally block, we repush the try contex, this time with a
            // new start index. But that means that the start index for the try range corresponding
            // to the inner-finally-following-the-return (marked as "*HERE*" above) will be greater
            // than the end index of the try block. This is harmless since end < start handlers will
            // never get matched in our logic, but we do the runtime a favor and choose to not emit
            // such handlers at all.
            if Int32(bitPattern: end) <= Int32(bitPattern: start) {
                continue
            }

            let data = scratch.value.tryData[range.tryData.index]
            let target = sink.labels.location(of: data.target)
            context.addExceptionHandler(JSC.UnlinkedHandlerInfo(start, end, target, data.handlerType))
        }
    }
}
