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

// MARK: Constructors and parameters

extension BytecodeGenerator {
    mutating func initializeProgram(in context: inout GeneratorContext) {
        allocateCalleeSaveSpace(in: &context)

        context.setNumParameters(1) // Allocate space for "this"

        emitEnter(in: &context)

        allocateScope(in: &context)

        for position in 0..<scopeNode.functionStack.count {
            let function = arena.value.functionStackEntry(scopeNode.functionStack, position)
            scratch.value.usedTables.insert(.functionsToInitialize)
            scratch.value.functionsToInitialize.append(FunctionToInitialize(metadata: function, type: .topLevelFunctionVariable))
        }

        if options.validateBytecode {
            for index in snapshotEnvironment(scopeNode.varDeclarations, in: &context) {
                precondition(context.snapshotEnvironmentEntryBits(index).contains(.isVar))
            }
        }
        context.setVariableDeclarations(scopeNode.varDeclarations.index)
        context.setLexicalDeclarations(scopeNode.lexicalVariables.index)
        // Even though this program may have lexical variables that go under TDZ, when linking the get_from_scope/put_to_scope
        // operations we emit we will have ResolveTypes that implictly do TDZ checks. Therefore, we don't need
        // additional TDZ checks on top of those. This is why we can omit pushing programNode->lexicalVariables()
        // to the TDZ stack.

        if needsToUpdateArrowFunctionContext {
            initializeArrowFunctionContextScopeIfNeeded(in: &context)
            emitPutThisToArrowFunctionContextScope(in: &context)
        }
    }

    // An arrow function's this (for this or super) and new.target, loaded from the lexical environment when the body
    // uses them. initializeFunction loads them before the default parameters when there are any (and for an async
    // arrow function's body), and after the parameters otherwise.
    @inline(never)
    private mutating func emitLoadArrowFunctionThisAndNewTarget(in context: inout GeneratorContext) {
        if scopeNode.usesThis || scopeNode.usesSuperProperty {
            emitLoadThisFromArrowFunctionLexicalEnvironment(in: &context)
        }

        if scopeNode.needsNewTargetRegisterForThisScope {
            _ = emitLoadNewTargetFromArrowFunctionLexicalEnvironment(in: &context)
        }
    }

    mutating func initializeFunction(_ functionNode: ScopeNode.FunctionData, in context: inout GeneratorContext) {
        allocateCalleeSaveSpace(in: &context)

        let ecmaMode = self.ecmaMode
        pushPrivateAccessNames(context.parentPrivateNames(), in: &context)

        let functionSymbolTable = context.createSymbolTable(.VarScope)
        context.setUsesSloppyEval(functionSymbolTable, usesSloppyEval)
        var symbolTableConstantIndex: Int32 = 0

        cachedParentTDZ = context.parentTDZLink()

        let parameters = functionNode.parameters
        // http://www.ecma-international.org/ecma-262/6.0/index.html#sec-functiondeclarationinstantiation
        // This implements IsSimpleParameterList in the Ecma 2015 spec.
        // If IsSimpleParameterList is false, we will create a strict-mode like arguments object.
        // IsSimpleParameterList is false if the argument list contains any default parameter values,
        // a rest parameter, or any destructuring patterns.
        // If we do have default parameters, destructuring parameters, or a rest parameter, our parameters will be allocated in a different scope.
        let isSimpleParameterList = parameters.isSimpleParameterList

        let parseMode = codeBlock.parseMode

        let containsArrowOrEvalButNotInArrowBlock =
            ((scopeNode.usesArrowFunction && scopeNode.doAnyInnerArrowFunctionsUseAnyFeature) || usesEval)
            && !codeBlock.isArrowFunction
        let hasCapturedVariables = context.environmentHasCapturedVariables(scopeNode.varDeclarations.index)
        var shouldCaptureSomeOfTheThings =
            shouldEmitDebugHooks || scopeNode.needsActivation(hasCapturedVariables: hasCapturedVariables)
            || containsArrowOrEvalButNotInArrowBlock

        var shouldCaptureAllOfTheThings = shouldEmitDebugHooks || usesEval
        needsArguments = {
            if parseMode != .ClassFieldInitializerMode {
                if !codeBlock.isArrowFunction {
                    if scopeNode.usesArrowFunction && isArgumentsUsedInInnerArrowFunction() {
                        return true
                    }
                    if scopeNode.usesArguments {
                        return true
                    }
                    if shouldEmitDebugHooks {
                        return true
                    }
                }
                if usesEval {
                    return true
                }
            }
            return false
        }()

        let isInlinedAsyncFunction = JSC.isAsyncFunctionWrapperParseMode(parseMode) && scopeNode.isAsyncFunctionWithoutAwait
        if JSC.isGeneratorOrAsyncFunctionBodyParseMode(parseMode) {
            needsGeneratorification = true
            // Generator and AsyncFunction never provides "arguments". "arguments" reference will be resolved in an upper generator function scope.
            needsArguments = false
        } else if JSC.isGeneratorOrAsyncFunctionWrapperParseMode(parseMode) {
            // Generator does not provide "arguments". Instead, wrapping GeneratorFunction provides "arguments".
            // This is because arguments of a generator should be evaluated before starting it.
            // To workaround it, we evaluate these arguments as arguments of a wrapping generator function, and reference it from a generator.
            //
            //    function *gen(a, b = hello())
            //    {
            //        return {
            //            @generatorNext: function (@generator, @generatorState, @generatorValue, @generatorResumeMode, @generatorFrame)
            //            {
            //                arguments;  // This `arguments` should reference to the gen's arguments.
            //                ...
            //            }
            //        }
            //    }
            //
            // For async functions without await, the body is inlined directly - no body function exists.
            // So we don't need to capture parameters for the body function to access them.
            if !isInlinedAsyncFunction {
                if needsArguments {
                    shouldCaptureSomeOfTheThings = true
                }
                if parameters.count != 0 {
                    shouldCaptureSomeOfTheThings = true
                    shouldCaptureAllOfTheThings = true
                }
            }
        }

        if shouldCaptureAllOfTheThings {
            context.environmentMarkAllVariablesAsCaptured(scopeNode.varDeclarations.index)
        }

        let captureSome = shouldCaptureSomeOfTheThings
        let needsArguments = self.needsArguments
        let argumentsKey = key(.arguments, in: &context)
        // An async function with no await is inlined. Any other generator or async wrapper
        // has a separate body that resolves this frame's arguments.
        let separateBodyResolvesArguments = JSC.isGeneratorOrAsyncFunctionWrapperParseMode(parseMode) && !isInlinedAsyncFunction
        let argumentsAlwaysCaptured =
            separateBodyResolvesArguments || scopeNode.features & JSC.WithFeature != 0
            || (scopeNode.usesArrowFunction && isArgumentsUsedInInnerArrowFunction())
        let varDeclarations = scopeNode.varDeclarations.index
        let captures: (JSC.Identifier, inout GeneratorContext) -> Bool = { identifier, context in
            if !captureSome {
                return false
            }
            if needsArguments && IdentifierKey.of(identifier, in: &context) == argumentsKey {
                return argumentsAlwaysCaptured || context.environmentCaptures(varDeclarations, identifier)
            }
            return context.environmentCaptures(varDeclarations, identifier)
        }
        // `captures` for a name of the var declarations' walk, from its entry's bits: VariableEnvironment::captures
        // answers true when everything is captured (read once: nothing below marks it) and the entry's captured bit
        // otherwise, so the walk asks C++ nothing per name.
        let everythingCaptured = captureSome && context.environmentIsEverythingCaptured(varDeclarations)
        let entryCaptures: (JSC.Identifier, VariableEnvironmentEntryBits, inout GeneratorContext) -> Bool = {
            identifier,
            bits,
            context in
            if !captureSome {
                return false
            }
            if everythingCaptured || bits.contains(.isCaptured) {
                return true
            }
            return needsArguments && argumentsAlwaysCaptured && IdentifierKey.of(identifier, in: &context) == argumentsKey
        }
        initializeParameters(parameters, in: &context)
        assert(!(isSimpleParameterList && restParameter != nil))

        emitEnter(in: &context)

        if JSC.isGeneratorOrAsyncFunctionBodyParseMode(parseMode) {
            generatorRegister = generatorArgumentRegister
        }

        allocateScope(in: &context)

        switch constructorKind {
        case .None:
            break
        case .Naked:
            if !isConstructor {
                emitConstructorCallError(functionNode, isClassConstructor: false, in: &context)
                return
            }
        case .Base, .Extends:
            if !isConstructor {
                emitConstructorCallError(functionNode, isClassConstructor: true, in: &context)
                return
            }
        @unknown default:
            preconditionFailure("unknown constructor kind")
        }

        let functionName = identifier(functionNode.identifier, in: &context)
        // functionNameIsInScope's test, on the Identifier: the helper takes a UniquedStringImpl*.
        if !functionName.isNull() && functionNode.functionMode == .FunctionExpression {
            assert(parseMode != .GeneratorBodyMode)
            assert(!JSC.isAsyncFunctionBodyParseMode(parseMode))
            let isDynamicScope = JSC.functionNameScopeIsDynamic(usesEval, ecmaMode.isStrict())
            let isFunctionNameCaptured = captures(functionName, &context)
            let markAsCaptured = isDynamicScope || isFunctionNameCaptured
            emitPushFunctionNameScope(functionName, calleeRegister, isCaptured: markAsCaptured, in: &context)
        }

        if shouldCaptureSomeOfTheThings {
            lexicalEnvironmentRegister = addVar(in: &context)
        }

        if JSC.isGeneratorOrAsyncFunctionBodyParseMode(parseMode) || shouldCaptureSomeOfTheThings || shouldEmitTypeProfilerHooks {
            symbolTableConstantIndex = addSymbolTableConstantValue(functionSymbolTable, in: &context).index
        }

        // We can allocate the "var" environment if we don't have default parameter expressions. If we have
        // default parameter expressions, we have to hold off on allocating the "var" environment because
        // the parent scope of the "var" environment is the parameter environment.
        if isSimpleParameterList {
            initializeVarLexicalEnvironment(
                symbolTableConstantIndex,
                functionSymbolTable,
                hasCapturedVariables: shouldCaptureSomeOfTheThings,
                in: &context
            )
        }

        // Need to know what our functions are called. Parameters have some goofy behaviors when it
        // comes to functions of the same name.
        for position in 0..<scopeNode.functionStack.count {
            let function = arena.value.functionStackEntry(scopeNode.functionStack, position)
            scratch.value.functions.insert(key(of: context.functionMetadataName(function.index), in: &context))
        }

        if !layOutParametersAndArguments(
            parameters,
            isSimpleParameterList: isSimpleParameterList,
            functionSymbolTable,
            symbolTableConstantIndex: symbolTableConstantIndex,
            captures: captures,
            in: &context
        ) {
            return
        }

        let shouldCreateArgumentsVariableInParameterScope = createFunctionVariables(
            parameters,
            isSimpleParameterList: isSimpleParameterList,
            functionSymbolTable,
            argumentsKey: argumentsKey,
            captures: captures,
            entryCaptures: entryCaptures,
            in: &context
        )

        emitThisAndGeneratorRegisters(in: &context)

        // We need load |super| & |this| for arrow function before initializeDefaultParameterValuesAndSetupFunctionScopeStack
        // if we have default parameter expression. Because |super| & |this| values can be used there
        let isArrowFunctionMode = parseMode == .ArrowFunctionMode || parseMode == .AsyncArrowFunctionMode
        if (isArrowFunctionMode && !isSimpleParameterList) || parseMode == .AsyncArrowFunctionBodyMode {
            emitLoadArrowFunctionThisAndNewTarget(in: &context)
        }

        if needsToUpdateArrowFunctionContext && !codeBlock.isArrowFunction {
            initializeArrowFunctionContext(functionSymbolTable, canReuseLexicalEnvironment: isSimpleParameterList, in: &context)
        }

        if JSC.isAsyncFunctionWrapperParseMode(parseMode) && !isSimpleParameterList {
            let catchStartLabel = newLabel()
            // Held for the generator's lifetime, so no later temporary reuses it.
            let thrownValue = newRetainedTemporary(in: &context)
            asyncFuncParametersTryCatchInfo = AsyncFuncParametersTryCatchInfo(
                catchStartLabel: catchStartLabel,
                thrownValue: thrownValue
            )
        }

        // A simple parameter list has no parameter scope and no parameters try/catch.
        assert(!isSimpleParameterList || !shouldCreateArgumentsVariableInParameterScope)
        if !isSimpleParameterList {
            let tableIndex = symbolTableConstantIndex
            let createArgumentsInParameterScope = shouldCreateArgumentsVariableInParameterScope
            asyncFuncParametersTryCatchWrap(in: &context) { generator, context in
                // All "addVar()"s needs to happen before "initializeDefaultParameterValuesAndSetupFunctionScopeStack()" is called
                // because a function's default parameter ExpressionNodes will use temporary registers.
                generator.initializeDefaultParameterValuesAndSetupFunctionScopeStack(
                    parameters,
                    functionSymbolTable,
                    symbolTableConstantIndex: tableIndex,
                    captures: captures,
                    shouldCreateArgumentsVariableInParameterScope: createArgumentsInParameterScope,
                    in: &context
                )
            }
        }

        // If we don't have  default parameter expression, then loading |this| inside an arrow function must be done
        // after initializeDefaultParameterValuesAndSetupFunctionScopeStack() because that function sets up the
        // SymbolTable stack and emitLoadThisFromArrowFunctionLexicalEnvironment() consults the SymbolTable stack
        if isArrowFunctionMode && isSimpleParameterList {
            emitLoadArrowFunctionThisAndNewTarget(in: &context)
        }

        if let generatorRegister {
            if JSC.isGeneratorWrapperParseMode(parseMode) {
                _ = emitCreateGenerator(generatorRegister, newTarget: calleeRegister, in: &context)
            } else if JSC.isAsyncGeneratorWrapperParseMode(parseMode) {
                _ = emitCreateAsyncGenerator(generatorRegister, newTarget: calleeRegister, in: &context)
            }
        }

        // Set up the lexical environment scope as the generator frame. We store the saved and resumed generator registers into
        // scope slots that have no symbol table entries, so these variables cannot be reached from the usual code.
        // FIXME: The saved registers no longer need a symbol table, so the generator frame can be a JSCellButterfly.
        if JSC.isGeneratorOrAsyncFunctionBodyParseMode(parseMode) {
            setUpGeneratorFrame(functionSymbolTable, symbolTableConstantIndex: symbolTableConstantIndex, in: &context)
        }

        if scopeNode.usedPrivateNameCount != 0 {
            allocatePrivateNameRegisters(in: &context)
        }

        let shouldInitializeBlockScopedFunctions = false // We generate top-level function declarations in ::generate().
        pushLexicalScope(
            VariableEnvironmentNode(lexicalVariables: scopeNode.lexicalVariables),
            .letConstScope,
            .optimize,
            .isNotNested,
            shouldInitializeBlockScopedFunctions: shouldInitializeBlockScopedFunctions,
            in: &context
        )
    }

    // The rare setup below is out of line, so that initializeFunction's common path holds none of it.
    @inline(never)
    private mutating func allocatePrivateNameRegisters(in context: inout GeneratorContext) {
        let privateNameRegisterCount = min(Int(scopeNode.usedPrivateNameCount), Self.maxPrivateNameRegisters)
        for _ in 0..<privateNameRegisterCount {
            // Held for the whole code block: unreferenced, the
            // register is reclaimed and a temporary (a field's value) overwrites the loaded private name.
            let privateNameRegister = newBlockScopeVariable(in: &context)
            scratch.value.registers.retainUse(privateNameRegister)
            scratch.value.usedTables.insert(.privateNameRegisters)
            scratch.value.privateNameRegisters.append(privateNameRegister)
        }
    }

    /// The parameter phase of `initializeFunction`.
    ///
    /// The arguments register, then each simple parameter's binding (the arguments object's slot, the scope or the
    /// stack), then the arguments object. False when the symbol table runs out of memory.
    private mutating func layOutParametersAndArguments(
        _ parameters: ParameterRange,
        isSimpleParameterList: Bool,
        _ functionSymbolTable: JSC.JSGenSymbolTable,
        symbolTableConstantIndex: Int32,
        captures: (JSC.Identifier, inout GeneratorContext) -> Bool,
        in context: inout GeneratorContext
    ) -> Bool {
        let ecmaMode = self.ecmaMode
        if needsArguments {
            // Create the arguments object now. We may put the arguments object into the activation if
            // it is captured. Either way, we create two arguments object variables: one is our
            // private variable that is immutable, and another that is the user-visible variable. The
            // immutable one is only used here, or during formal parameter resolutions if we opt for
            // DirectArguments.
            let arguments = addVar(in: &context)
            argumentsRegister = arguments
            scratch.value.registers.retainUse(arguments)
        }

        if needsArguments && !ecmaMode.isStrict() && isSimpleParameterList {
            if !layOutParametersInArgumentsObject(
                parameters,
                functionSymbolTable,
                symbolTableConstantIndex: symbolTableConstantIndex,
                captures: captures,
                in: &context
            ) {
                return false
            }
        } else if isSimpleParameterList {
            // Create the formal parameters the normal way. Any of them could be captured, or not. If
            // captured, lift them into the scope. We cannot do this if we have default parameter expressions
            // because when default parameter expressions exist, they belong in their own lexical environment
            // separate from the "var" lexical environment.
            for index in 0..<parameters.count {
                let pattern = arena.value.parameter(at: Int(index), of: parameters).pattern
                guard let name = visibleNameForParameter(pattern, in: &context) else { continue }

                if !captures(name, &context) {
                    // This is the easy case - just tell the symbol table about the argument. It will
                    // be accessed directly.
                    context.symbolTableSet(
                        functionSymbolTable,
                        name,
                        JSC.SymbolTableEntry(JSC.VarOffset(JSC.virtualRegisterForArgumentIncludingThis(Int32(1 + index), 0)), 0)
                    )
                    continue
                }

                let offset = context.takeNextScopeOffset(functionSymbolTable)
                context.symbolTableSet(functionSymbolTable, name, JSC.SymbolTableEntry(JSC.VarOffset(offset), 0))

                guard let lexicalEnvironmentRegister else { preconditionFailure("no lexical environment register") }
                let constant = addConstant(name, in: &context)
                OpPutToScope.emit(
                    into: &sink,
                    context: &context,
                    scope: lexicalEnvironmentRegister.virtualRegister,
                    var: constant,
                    value: JSC.virtualRegisterForArgumentIncludingThis(Int32(1 + index), 0),
                    getPutInfo: JSC.GetPutInfo(JSC.ThrowIfNotFound, JSC.ResolvedClosureVar, .NotInitialization, ecmaMode),
                    symbolTableOrScopeDepth: .symbolTable(JSC.VirtualRegister(symbolTableConstantIndex)),
                    offset: offset.offset()
                )
            }
        }

        if needsArguments && (ecmaMode.isStrict() || !isSimpleParameterList) {
            // Allocate a cloned arguments object.
            guard let argumentsRegister else { preconditionFailure("no arguments register") }
            OpCreateClonedArguments.emit(into: &sink, context: &context, dst: argumentsRegister.virtualRegister)
        }

        return true
    }

    /// The parameters of a sloppy function with a simple parameter list that uses `arguments`.
    ///
    /// Each lives in the scoped or the direct arguments object. False when the symbol table runs out of memory.
    @inline(never)
    private mutating func layOutParametersInArgumentsObject(
        _ parameters: ParameterRange,
        _ functionSymbolTable: JSC.JSGenSymbolTable,
        symbolTableConstantIndex: Int32,
        captures: (JSC.Identifier, inout GeneratorContext) -> Bool,
        in context: inout GeneratorContext
    ) -> Bool {
        let ecmaMode = self.ecmaMode
        // If we captured any formal parameter by name, then we use ScopedArguments. Otherwise we
        // use DirectArguments. With ScopedArguments, we lift all of our arguments into the
        // activation.
        var capturesAnyParameterByName = false
        // Read again: shouldCaptureAllOfTheThings has marked every variable captured since the first read.
        if context.environmentHasCapturedVariables(scopeNode.varDeclarations.index) {
            for index in 0..<Int(parameters.count) {
                let pattern = arena.value.parameter(at: index, of: parameters).pattern
                if captures(boundIdentifier(of: pattern, in: &context), &context) {
                    capturesAnyParameterByName = true
                    break
                }
            }
        }

        if capturesAnyParameterByName {
            guard let lexicalEnvironmentRegister, let argumentsRegister else {
                preconditionFailure("scoped arguments need the lexical environment and arguments registers")
            }
            let success = context.trySetArgumentsLength(functionSymbolTable, parameters.count)
            if !success {
                outOfMemoryDuringConstruction = true
                return false
            }

            // For each parameter, we have two possibilities:
            // Either it's a binding node with no function overlap, in which case it gets a name
            // in the symbol table - or it just gets space reserved in the symbol table. Either
            // way we lift the value into the scope.
            for index in 0..<parameters.count {
                let offset = context.takeNextScopeOffset(functionSymbolTable)
                let success = context.trySetArgumentOffset(functionSymbolTable, index, offset)
                if !success {
                    outOfMemoryDuringConstruction = true
                    return false
                }

                var varOrAnonymous = UInt32.max

                let pattern = arena.value.parameter(at: Int(index), of: parameters).pattern
                if let name = visibleNameForParameter(pattern, in: &context) {
                    context.symbolTableSet(functionSymbolTable, name, JSC.SymbolTableEntry(JSC.VarOffset(offset), 0))
                    varOrAnonymous = addConstant(name, in: &context)
                }

                OpPutToScope.emit(
                    into: &sink,
                    context: &context,
                    scope: lexicalEnvironmentRegister.virtualRegister,
                    var: varOrAnonymous,
                    value: JSC.virtualRegisterForArgumentIncludingThis(Int32(1 + index), 0),
                    getPutInfo: JSC.GetPutInfo(
                        JSC.ThrowIfNotFound,
                        JSC.ResolvedClosureVar,
                        .ScopedArgumentInitialization,
                        ecmaMode
                    ),
                    symbolTableOrScopeDepth: .symbolTable(JSC.VirtualRegister(symbolTableConstantIndex)),
                    offset: offset.offset()
                )
            }

            // This creates a scoped arguments object and copies the overflow arguments into the
            // scope. It's the equivalent of calling ScopedArguments::createByCopying().
            OpCreateScopedArguments.emit(
                into: &sink,
                context: &context,
                dst: argumentsRegister.virtualRegister,
                scope: lexicalEnvironmentRegister.virtualRegister
            )
        } else {
            // We're going to put all parameters into the DirectArguments object. First ensure
            // that the symbol table knows that this is happening.
            for index in 0..<parameters.count {
                let pattern = arena.value.parameter(at: Int(index), of: parameters).pattern
                if let name = visibleNameForParameter(pattern, in: &context) {
                    context.symbolTableSet(
                        functionSymbolTable,
                        name,
                        JSC.SymbolTableEntry(JSC.VarOffset(JSC.DirectArgumentsOffset(index)), 0)
                    )
                }
            }

            guard let argumentsRegister else { preconditionFailure("no arguments register") }
            OpCreateDirectArguments.emit(into: &sink, context: &context, dst: argumentsRegister.virtualRegister)
        }
        return true
    }

    /// The `arguments` variable of a function that uses `arguments`.
    ///
    /// True when it is created in the parameter scope instead.
    @inline(never)
    private mutating func createArgumentsVariable(
        _ parameters: ParameterRange,
        isSimpleParameterList: Bool,
        _ functionSymbolTable: JSC.JSGenSymbolTable,
        argumentsKey: IdentifierKey,
        captures: (JSC.Identifier, inout GeneratorContext) -> Bool,
        in context: inout GeneratorContext
    ) -> Bool {
        // If "arguments" is overridden by a function or destructuring parameter name, then it's
        // OK for us to call createVariable() because it won't change anything. It's also OK for
        // us to them tell BytecodeGenerator::generate() to write to it because it will do so
        // before it initializes functions and destructuring parameters. But if "arguments" is
        // overridden by a "simple" function parameter, then we have to bail: createVariable()
        // would assert and BytecodeGenerator::generate() would write the "arguments" after the
        // argument value had already been properly initialized.

        var haveParameterNamedArguments = false
        for index in 0..<Int(parameters.count) {
            let pattern = arena.value.parameter(at: index, of: parameters).pattern
            if let name = visibleNameForParameter(pattern, in: &context), key(of: name, in: &context) == argumentsKey {
                haveParameterNamedArguments = true
                break
            }
        }

        let shouldCreateArgumentsVariable =
            !haveParameterNamedArguments
            && ![.ArrowFunctionMode, .AsyncArrowFunctionMode, .ClassFieldInitializerMode].contains(codeBlock.parseMode)
        let shouldCreateArgumentsVariableInParameterScope = shouldCreateArgumentsVariable && !isSimpleParameterList
        // Do not create arguments variable in case of Arrow function. Value will be loaded from parent scope
        if shouldCreateArgumentsVariable && !shouldCreateArgumentsVariableInParameterScope {
            let arguments = name(.Arguments, in: &context)
            createVariable(arguments, captures(arguments, &context) ? .Scope : .Stack, functionSymbolTable, in: &context)

            needToInitializeArguments = true
        }
        return shouldCreateArgumentsVariableInParameterScope
    }

    /// The variable phase of `initializeFunction`.
    ///
    /// The `arguments` variable, the hoisted functions, the `var`s and the new.target register. True when
    /// `arguments` is created in the parameter scope instead.
    private mutating func createFunctionVariables(
        _ parameters: ParameterRange,
        isSimpleParameterList: Bool,
        _ functionSymbolTable: JSC.JSGenSymbolTable,
        argumentsKey: IdentifierKey,
        captures: (JSC.Identifier, inout GeneratorContext) -> Bool,
        entryCaptures: (JSC.Identifier, VariableEnvironmentEntryBits, inout GeneratorContext) -> Bool,
        in context: inout GeneratorContext
    ) -> Bool {
        func varKind(_ identifier: JSC.Identifier, _ context: inout GeneratorContext) -> JSC.VarKind {
            captures(identifier, &context) ? .Scope : .Stack
        }
        // There are some variables that need to be preinitialized to something other than Undefined:
        //
        // - "arguments": unless it's used as a function or parameter, this should refer to the
        //   arguments object.
        //
        // - functions: these always override everything else.
        //
        // The most logical way to do all of this is to initialize none of the variables until now,
        // and then initialize them in BytecodeGenerator::generate() in such an order that the rules
        // for how these things override each other end up holding. We would initialize "arguments" first,
        // then all arguments, then the functions.
        //
        // But some arguments are already initialized by default, since if they aren't captured and we
        // don't have "arguments" then we just point the symbol table at the stack slot of those
        // arguments. We end up initializing the rest of the arguments that have an uncomplicated
        // binding (i.e. don't involve destructuring) above when figuring out how to lay them out,
        // because that's just the simplest thing. This means that when we initialize them, we have to
        // watch out for the things that override arguments (namely, functions).

        // This is our final act of weirdness. "arguments" is overridden by everything except the
        // callee. We add it to the symbol table if it's not already there and it's not an argument.
        let shouldCreateArgumentsVariableInParameterScope =
            needsArguments
            && createArgumentsVariable(
                parameters,
                isSimpleParameterList: isSimpleParameterList,
                functionSymbolTable,
                argumentsKey: argumentsKey,
                captures: captures,
                in: &context
            )

        for position in 0..<scopeNode.functionStack.count {
            let function = arena.value.functionStackEntry(scopeNode.functionStack, position)
            let ident = context.functionMetadataName(function.index)
            createVariable(ident, varKind(ident, &context), functionSymbolTable, in: &context)
            scratch.value.usedTables.insert(.functionsToInitialize)
            scratch.value.functionsToInitialize.append(FunctionToInitialize(metadata: function, type: .normalFunctionVariable))
        }
        for index in snapshotEnvironment(scopeNode.varDeclarations, in: &context) {
            let bits = context.snapshotEnvironmentEntryBits(index)
            assert(!bits.contains(.isLet) && !bits.contains(.isConst))
            if !bits.contains(.isVar) { // This is either a parameter or callee.
                continue
            }
            let identifier = context.snapshotName(index)
            if shouldCreateArgumentsVariableInParameterScope && key(of: identifier, in: &context) == argumentsKey {
                continue
            }
            if !generatorOrAsyncWrapperFunctionParameterNames.isEmpty
                && isGeneratorOrAsyncWrapperFunctionParameterName(key(of: identifier, in: &context))
            {
                continue
            }
            let kind: JSC.VarKind = entryCaptures(identifier, bits, &context) ? .Scope : .Stack
            createVariable(identifier, kind, functionSymbolTable, .ignoreExisting, in: &context)
        }

        if scopeNode.needsNewTargetRegisterForThisScope || isNewTargetUsedInInnerArrowFunction() || usesEval {
            newTargetRegister = addVar(in: &context)
        }

        return shouldCreateArgumentsVariableInParameterScope
    }

    // The generator and promise registers of an async function (not its body), and its to_this.
    @inline(never)
    private mutating func emitAsyncFunctionRegisters(
        _ parseMode: JSC.SourceParseMode,
        shouldEmitToThis: Bool,
        in context: inout GeneratorContext
    ) {
        assert(!isConstructor)
        assert(constructorKind == .None)

        let isAsyncFunctionWithoutAwait = scopeNode.isAsyncFunctionWithoutAwait
        // Check if this async function body doesn't use await.
        // If so, we can skip generator creation entirely.
        if !isAsyncFunctionWithoutAwait {
            generatorRegister = addVar(in: &context)
            promiseRegister = addVar(in: &context)
        }

        var willEmitToThis = false
        if parseMode != .AsyncArrowFunctionMode {
            // FIXME: Emit to_this only when AsyncFunctionBody uses it.
            // https://bugs.webkit.org/show_bug.cgi?id=151586
            if isAsyncFunctionWithoutAwait {
                willEmitToThis = shouldEmitToThis
            } else {
                willEmitToThis = true
            }
        }
        if willEmitToThis {
            emitToThis(thisRegister, in: &context)
        }

        if !isAsyncFunctionWithoutAwait, let generatorRegister, let promiseRegister {
            _ = emitNewPromise(promiseRegister, in: &context)
            _ = emitNewAsyncFunctionGenerator(generatorRegister, in: &context)
            _ = emitPutInternalField(
                generatorRegister,
                index: context.internalFieldIndex(.AsyncFunctionGeneratorContext),
                value: promiseRegister,
                in: &context
            )
        }
    }

    // A constructor's this: created (with its private brand and instance fields), moved from new.target, or empty.
    @inline(never)
    private mutating func emitConstructorThis(in context: inout GeneratorContext) {
        if let newTargetRegister {
            move(newTargetRegister, thisRegister, in: &context)
        }
        switch constructorKind {
        case .Naked:
            // Naked constructor not create |this| automatically.
            break
        case .None, .Base:
            _ = emitCreateThis(thisRegister, in: &context)
            if privateBrandRequirement == .Needed {
                emitInstallPrivateBrand(thisRegister, in: &context)
            }

            let position = scopeNode.header.position
            _ = emitInstanceFieldInitializationIfNeeded(
                thisRegister,
                constructor: calleeRegister,
                divot: position,
                divotStart: position,
                divotEnd: position,
                in: &context
            )
        case .Extends:
            _ = moveEmptyValue(thisRegister, in: &context)
        @unknown default:
            preconditionFailure("unknown constructor kind")
        }
    }

    // The arrow function context scope of a function whose inner arrow functions use this, super or new.target.
    @inline(never)
    private mutating func initializeArrowFunctionContext(
        _ functionSymbolTable: JSC.JSGenSymbolTable,
        canReuseLexicalEnvironment: Bool,
        in context: inout GeneratorContext
    ) {
        initializeArrowFunctionContextScopeIfNeeded(
            functionSymbolTable,
            canReuseLexicalEnvironment: canReuseLexicalEnvironment,
            in: &context
        )
        emitPutThisToArrowFunctionContextScope(in: &context)
        emitPutNewTargetToArrowFunctionContextScope(in: &context)
        emitPutDerivedConstructorToArrowFunctionContextScope(in: &context)
    }

    /// Per parse mode, the generator and promise registers, `to_this`, and a constructor's `this`.
    private mutating func emitThisAndGeneratorRegisters(in context: inout GeneratorContext) {
        let ecmaMode = self.ecmaMode
        let parseMode = codeBlock.parseMode
        func shouldEmitToThis() -> Bool {
            if scopeNode.usesThis || usesEval || scopeNode.doAnyInnerArrowFunctionsUseThis
                || scopeNode.doAnyInnerArrowFunctionsUseEval
            {
                return true
            }
            if (scopeNode.usesSuperProperty || scopeNode.doAnyInnerArrowFunctionsUseSuperProperty) && !ecmaMode.isStrict() {
                // We must emit to_this when we're not in strict mode because we
                // will convert |this| to an object, and that object may be passed
                // to a strict function as |this|. This is observable because that
                // strict function's to_this will just return the object.
                //
                // We don't need to emit this for strict-mode code because
                // strict-mode code may call another strict function, which will
                // to_this if it directly uses this; this is OK, because we defer
                // to_this until |this| is used directly. Strict-mode code might
                // also call a sloppy mode function, and that will to_this, which
                // will defer the conversion, again, until necessary.
                return true
            }
            return false
        }

        switch parseMode {
        case .GeneratorWrapperFunctionMode, .GeneratorWrapperMethodMode, .AsyncGeneratorWrapperMethodMode,
            .AsyncGeneratorWrapperFunctionMode:
            generatorRegister = addVar(in: &context)

            // FIXME: Emit to_this only when Generator uses it.
            // https://bugs.webkit.org/show_bug.cgi?id=151586
            emitToThis(thisRegister, in: &context)

        case .AsyncArrowFunctionMode, .AsyncMethodMode, .AsyncFunctionMode:
            emitAsyncFunctionRegisters(parseMode, shouldEmitToThis: shouldEmitToThis(), in: &context)

        case .AsyncGeneratorBodyMode, .AsyncFunctionBodyMode, .AsyncArrowFunctionBodyMode, .GeneratorBodyMode:
            // |this| is already filled correctly before here.
            if let newTargetRegister {
                emitLoad(newTargetRegister, GeneratorContext.encodedUndefined(), in: &context)
            }

        case .ArrowFunctionMode:
            break

        default:
            if isConstructor {
                emitConstructorThis(in: &context)
            } else {
                switch constructorKind {
                case .None:
                    if shouldEmitToThis() {
                        emitToThis(thisRegister, in: &context)
                    }
                default:
                    preconditionFailure("a non-constructor has no constructor kind")
                }
            }
        }
    }

    // The generator frame of a generator or async function body (initializeFunction tests the mode).
    @inline(never)
    private mutating func setUpGeneratorFrame(
        _ functionSymbolTable: JSC.JSGenSymbolTable,
        symbolTableConstantIndex: Int32,
        in context: inout GeneratorContext
    ) {
        generatorFrameSymbolTable = functionSymbolTable
        context.setGeneratorFrameSymbolTable(functionSymbolTable)
        if let lexicalEnvironmentRegister {
            move(generatorFrameRegister, lexicalEnvironmentRegister, in: &context)
        } else {
            // It would be possible that generator does not need to suspend and resume any registers.
            // In this case, we would like to avoid creating a lexical environment as much as possible.
            // op_create_generator_frame_environment is a marker, which is similar to op_yield.
            // Generatorification inserts lexical environment creation if necessary. Otherwise, we convert it to op_mov frame, `undefined`.
            let initialValue = addConstantValue(GeneratorContext.encodedUndefined(), in: &context)
            OpCreateGeneratorFrameEnvironment.emit(
                into: &sink,
                context: &context,
                dst: generatorFrameRegister.virtualRegister,
                scope: requiredScopeRegister.virtualRegister,
                symbolTable: JSC.VirtualRegister(symbolTableConstantIndex),
                initialValue: initialValue.virtualRegister
            )
        }
        guard let generatorRegister else { preconditionFailure("no generator register") }
        _ = emitPutInternalField(
            generatorRegister,
            index: context.internalFieldIndex(.GeneratorFrame),
            value: generatorFrameRegister,
            in: &context
        )
    }

    // A class constructor called without `new` throws; the message names the constructor when it has a name.
    @inline(never)
    private mutating func emitConstructorCallError(
        _ functionNode: ScopeNode.FunctionData,
        isClassConstructor: Bool,
        in context: inout GeneratorContext
    ) {
        var message = JSC.Identifier()
        if context.constructorCallErrorMessage(identifier(functionNode.identifier, in: &context), isClassConstructor, &message) {
            emitThrowTypeError(message: message, in: &context)
        } else if isClassConstructor {
            emitThrowTypeError(.classConstructorWithoutNew, in: &context)
        } else {
            emitThrowTypeError(.constructorWithoutNew, in: &context)
        }
    }

    mutating func initializeEval(in context: inout GeneratorContext) {
        allocateCalleeSaveSpace(in: &context)

        context.setNumParameters(1)

        pushPrivateAccessNames(context.parentPrivateNames(), in: &context)

        cachedParentTDZ = context.parentTDZLink()

        emitEnter(in: &context)
        allocateScope(in: &context)
        let topLevelScope = addVar(in: &context)
        topLevelScopeRegister = topLevelScope
        scratch.value.registers.retainUse(topLevelScope)
        move(topLevelScope, requiredScopeRegister, in: &context)

        for position in 0..<scopeNode.functionStack.count {
            let function = arena.value.functionStackEntry(scopeNode.functionStack, position)
            let executable = makeFunction(function, in: &context)
            _ = context.addFunctionDecl(executable)
            scratch.value.usedTables.insert(.functionsToInitialize)
            scratch.value.functionsToInitialize.append(FunctionToInitialize(metadata: function, type: .topLevelFunctionVariable))
        }

        let varDeclarations = environmentEntries(scopeNode.varDeclarations, in: &context)
        for (identifier, bits) in varDeclarations {
            assert(bits.contains(.isVar))
            if !bits.contains(.isSloppyModeHoistedFunction) && !bits.contains(.isFunction) {
                context.identifierListAppend(identifier)
            }
        }
        context.takeIdentifierListAsEvalVariables()
        for (identifier, bits) in varDeclarations where bits.contains(.isVar) && bits.contains(.isSloppyModeHoistedFunction) {
            context.identifierListAppend(identifier)
        }
        context.takeIdentifierListAsEvalHoistingCandidates()

        if scopeNode.needsNewTargetRegisterForThisScope {
            newTargetRegister = addVar(in: &context)
        }

        if codeBlock.isArrowFunctionContext && (scopeNode.usesThis || scopeNode.usesSuperProperty) {
            emitLoadThisFromArrowFunctionLexicalEnvironment(in: &context)
        }

        if scopeNode.needsNewTargetRegisterForThisScope {
            _ = emitLoadNewTargetFromArrowFunctionLexicalEnvironment(in: &context)
        }

        if needsToUpdateArrowFunctionContext && !codeBlock.isArrowFunctionContext && !isDerivedConstructorContext {
            initializeArrowFunctionContextScopeIfNeeded(in: &context)
            emitPutThisToArrowFunctionContextScope(in: &context)
        }

        let shouldInitializeBlockScopedFunctions = false // We generate top-level function declarations in ::generate().
        pushLexicalScope(
            VariableEnvironmentNode(lexicalVariables: scopeNode.lexicalVariables),
            .letConstScope,
            .optimize,
            .isNotNested,
            shouldInitializeBlockScopedFunctions: shouldInitializeBlockScopedFunctions,
            in: &context
        )
    }

    mutating func initializeModuleProgram(in context: inout GeneratorContext) {
        allocateCalleeSaveSpace(in: &context)

        context.setVariableDeclarations(scopeNode.varDeclarations.index)

        let moduleEnvironmentSymbolTable = context.createSymbolTable(.LexicalScope)
        context.setUsesSloppyEval(moduleEnvironmentSymbolTable, usesSloppyEval)

        let shouldCaptureAllOfTheThings = shouldEmitDebugHooks || usesEval
        if shouldCaptureAllOfTheThings {
            context.environmentMarkAllVariablesAsCaptured(scopeNode.varDeclarations.index)
        }

        // Read once: instantiateLexicalVariables holds the context while it asks. VariableEnvironment::captures answers
        // true for every name once everything is captured (debug hooks or eval), the lexical names included.
        let everythingCaptured = context.environmentIsEverythingCaptured(scopeNode.varDeclarations.index)
        let varDeclarations = scopeNode.varDeclarations.index
        let lookUpVarKind: (JSC.Identifier, VariableEnvironmentEntryBits, inout GeneratorContext) -> JSC.VarKind = {
            identifier,
            bits,
            context in
            // Allocate the exported variables in the module environment.
            if bits.contains(.isExported) {
                return .Scope
            }

            // Allocate the namespace variables in the module environment to instantiate
            // it from the outside of the module code.
            if bits.contains(.isImportedNamespace) {
                return .Scope
            }

            if bits.contains(.isCaptured) {
                return .Scope
            }
            if everythingCaptured {
                return .Scope
            }
            // ScopeNode::captures, as the C++ asks it: whether the var declarations capture the name.
            return context.environmentCaptures(varDeclarations, identifier) ? .Scope : .Stack
        }

        if scopeNode.usesAwait {
            needsGeneratorification = true
            _ = initializeNextParameter(in: &context) // |this|
            for _ in 0..<JSC.JSGenGeneratorArgument.Frame.rawValue {
                _ = initializeNextParameter(in: &context)
            }
            generatorRegister = generatorArgumentRegister
        }

        emitEnter(in: &context)
        allocateScope(in: &context)
        let topLevelScope = addVar(in: &context)
        topLevelScopeRegister = topLevelScope
        scratch.value.registers.retainUse(topLevelScope)
        move(topLevelScope, requiredScopeRegister, in: &context)

        // Allocate space for "this" + async module arguments.
        context.setNumParameters(UInt32(JSC.JSGenGeneratorArgument.Frame.rawValue) + 1)

        // Now declare all variables.

        createVariable(name(.StarNamespacePrivateName, in: &context), .Scope, moduleEnvironmentSymbolTable, .verifyExisting, in: &context)
        if scopeNode.features & JSC.ImportMetaFeature != 0 {
            createVariable(name(.MetaPrivateName, in: &context), .Scope, moduleEnvironmentSymbolTable, .verifyExisting, in: &context)
        }

        for index in snapshotEnvironment(scopeNode.varDeclarations, in: &context) {
            let bits = context.snapshotEnvironmentEntryBits(index)
            assert(!bits.contains(.isLet) && !bits.contains(.isConst))
            if !bits.contains(.isVar) { // This is either a parameter or callee.
                continue
            }
            // Imported bindings are not allocated in the module environment as usual variables' way.
            // These references remain the "Dynamic" in the unlinked code block. Later, when linking
            // the code block, we resolve the reference to the "ModuleVar".
            if bits.isImportedButNotNamespace {
                continue
            }
            let identifier = context.snapshotName(index)
            let varKind = lookUpVarKind(identifier, bits, &context)
            createVariable(
                identifier,
                varKind,
                moduleEnvironmentSymbolTable,
                .ignoreExisting,
                in: &context
            )
        }

        let lexicalVariables = scopeNode.lexicalVariables
        // One snapshot of the environment for the three walks below: none of them, nor anything between them, changes
        // the environment.
        let lexicalEntries = environmentEntries(lexicalVariables, in: &context)
        var stackLocalsToPrefill = UniqueArray<RegisterID>()
        _ = instantiateLexicalVariables(
            lexicalVariables,
            lexicalEntries,
            .letConstScope,
            moduleEnvironmentSymbolTable,
            .block,
            stackLocalsToPrefill: &stackLocalsToPrefill,
            in: &context,
            lookUpVarKind: lookUpVarKind
        )

        // We keep the symbol table in the constant pool.
        let constantSymbolTable: RegisterID
        if shouldEmitTypeProfilerHooks || scopeNode.usesAwait {
            constantSymbolTable = addSymbolTableConstantValue(moduleEnvironmentSymbolTable, in: &context)
        } else {
            constantSymbolTable = addSymbolTableConstantValue(context.cloneScopePart(moduleEnvironmentSymbolTable), in: &context)
        }

        if scopeNode.usesAwait {
            generatorFrameSymbolTable = moduleEnvironmentSymbolTable
            context.setGeneratorFrameSymbolTable(moduleEnvironmentSymbolTable)
            guard let generatorRegister else { preconditionFailure("no generator register") }
            _ = emitPutInternalField(
                generatorRegister,
                index: context.internalFieldIndex(.ModuleRecordFrame),
                value: generatorFrameRegister,
                in: &context
            )
        }

        pushTDZVariables(lexicalEntries, .optimize, .underTDZ, in: &context)
        let isWithScope = false

        pushLexicalScope(
            LexicalScopeStackEntry(
                symbolTable: moduleEnvironmentSymbolTable,
                scope: topLevelScope,
                isWithScope: isWithScope,
                symbolTableConstantIndex: constantSymbolTable.index
            ),
            in: &context
        )
        emitPrefillStackTDZVariables(&stackLocalsToPrefill, .underTDZ, in: &context)

        // makeFunction assumes that there's correct TDZ stack entries.
        // So it should be called after putting our lexical environment to the TDZ stack correctly.

        for position in 0..<scopeNode.functionStack.count {
            let function = arena.value.functionStackEntry(scopeNode.functionStack, position)
            let functionName = context.functionMetadataName(function.index)
            guard let found = Optional(fromCxx: context.environmentFind(lexicalVariables.index, functionName)) else {
                preconditionFailure("a module's function is lexically declared")
            }
            let bits = VariableEnvironmentEntryBits(rawValue: found)
            precondition(!bits.contains(.isImported))

            let varKind = lookUpVarKind(functionName, bits, &context)
            if varKind == .Scope {
                // http://www.ecma-international.org/ecma-262/6.0/#sec-moduledeclarationinstantiation
                // Section 15.2.1.16.4, step 16-a-iv-1.
                // All heap allocated function declarations should be instantiated when the module environment
                // is created. They include the exported function declarations and not-exported-but-heap-allocated
                // function declarations. This is required because exported function should be instantiated before
                // executing the any module in the dependency graph. This enables the modules to link the imported
                // bindings before executing the any module code.
                //
                // And since function declarations are instantiated before executing the module body code, the spec
                // allows the functions inside the module to be executed before its module body is executed under
                // the circular dependencies. The following is the example.
                //
                // Module A (executed first):
                //    import { b } from "B";
                //    // Here, the module "B" is not executed yet, but the function declaration is already instantiated.
                //    // So we can call the function exported from "B".
                //    b();
                //
                //    export function a() {
                //    }
                //
                // Module B (executed second):
                //    import { a } from "A";
                //
                //    export function b() {
                //        c();
                //    }
                //
                //    // c is not exported, but since it is referenced from the b, we should instantiate it before
                //    // executing the "B" module code.
                //    function c() {
                //        a();
                //    }
                //
                // Module Entrypoint (executed last):
                //    import "B";
                //    import "A";
                let executable = makeFunction(function, in: &context)
                _ = context.addFunctionDecl(executable)
            } else {
                // Stack allocated functions can be allocated when executing the module's body.
                scratch.value.usedTables.insert(.functionsToInitialize)
                scratch.value.functionsToInitialize.append(FunctionToInitialize(metadata: function, type: .normalFunctionVariable))
            }
        }

        // Remember the constant register offset to the top-most symbol table. This symbol table will be
        // cloned in the code block linking. After that, to create the module environment, we retrieve
        // the cloned symbol table from the linked code block by using this offset.
        context.setModuleEnvironmentSymbolTableConstantRegisterOffset(constantSymbolTable.index)
    }
}

extension BytecodeGenerator {
    /// The parameter scope of a function whose parameter list is not simple.
    ///
    /// Default values, destructuring or a rest parameter need it; a plain function has none, so this stays out of
    /// `initializeFunction`'s line.
    @inline(never)
    mutating func initializeDefaultParameterValuesAndSetupFunctionScopeStack(
        _ parameters: ParameterRange,
        _ functionSymbolTable: JSC.JSGenSymbolTable,
        symbolTableConstantIndex: Int32,
        captures: (JSC.Identifier, inout GeneratorContext) -> Bool,
        shouldCreateArgumentsVariableInParameterScope: Bool,
        in context: inout GeneratorContext
    ) {
        var valuesToMoveIntoVars = scratch.value.identifierRegisterLists.take()
        defer { scratch.value.identifierRegisterLists.give(&valuesToMoveIntoVars) }
        // Refer to the ES6 spec section 9.2.12: http://www.ecma-international.org/ecma-262/6.0/index.html#sec-functiondeclarationinstantiation
        // This implements step 21.
        let environment = context.createEnvironment()
        var allParameterNames = scratch.value.identifierLists.take()
        defer { scratch.value.identifierLists.give(&allParameterNames) }
        for index in 0..<Int(parameters.count) {
            collectBoundIdentifiers(arena.value.parameter(at: index, of: parameters).pattern, into: &allParameterNames, in: &context)
        }
        if shouldCreateArgumentsVariableInParameterScope {
            allParameterNames.append(name(.Arguments, in: &context))
        }
        // The C++ HashSet of the names' impls: a name bound twice is in it once.
        var parameterSet = GeneratorMap<IdentifierKey, Void>()
        parameterSet.reserveCapacity(allParameterNames.count)
        for position in allParameterNames.indices {
            let ident = allParameterNames[position]
            parameterSet.insert(key(of: ident, in: &context))
            // When we have default parameter expressions, parameters act like "let" variables.
            var bits: VariableEnvironmentEntryBits = .isLet
            if captures(ident, &context) {
                bits.insert(.isCaptured)
            }
            context.environmentAdd(environment, ident, bits.rawValue)
        }
        // This implements step 25 of section 9.2.12.
        pushLexicalScopeInternal(
            VariableEnvironmentHandle(index: environment),
            .optimize,
            .isNotNested,
            .underTDZ,
            .letConstScope,
            .block,
            in: &context
        )

        if shouldCreateArgumentsVariableInParameterScope {
            guard let argumentsRegister else { preconditionFailure("no arguments register") }
            let argumentsVariable = variable(name(.Arguments, in: &context), in: &context)
            initializeVariable(argumentsVariable, value: argumentsRegister, in: &context)
            liftTDZCheckIfPossible(argumentsVariable, in: &context)
        }

        let temp = newRetainedTemporary(in: &context)
        for index in 0..<Int(parameters.count) {
            let parameter = arena.value.parameter(at: index, of: parameters)
            if arena.value[parameter.pattern].isRestParameter {
                continue
            }
            if index + 1 < scratch.value.registers.argumentCount {
                move(
                    temp,
                    scratch.value.registers.argument(index + 1, JSC.virtualRegisterForArgumentIncludingThis(Int32(index + 1), 0)),
                    in: &context
                )
            } else {
                _ = emitGetArgument(temp, index: Int32(index), in: &context)
            }
            if let defaultValue = parameter.defaultValue {
                let skipDefaultParameterBecauseNotUndefined = newLabel()
                emitJumpIfFalse(
                    emitIsUndefined(newTemporary(in: &context), temp, in: &context),
                    skipDefaultParameterBecauseNotUndefined,
                    in: &context
                )
                _ = emitNode(temp, defaultValue, in: &context)
                emitLabel(skipDefaultParameterBecauseNotUndefined, in: &context)
            }

            bindValue(parameter.pattern, temp, in: &context)
        }

        if let restParameter {
            emitRestParameter(restParameter, in: &context)
        }

        // Final act of weirdness for default parameters. If a "var" also
        // has the same name as a parameter, it should start out as the
        // value of that parameter. Note, though, that they will be distinct
        // bindings.
        // This is step 28 of section 9.2.12.
        for index in snapshotEnvironment(scopeNode.varDeclarations, in: &context) {
            if !context.snapshotEnvironmentEntryBits(index).contains(.isVar) { // This is either a parameter or callee.
                continue
            }

            let identifier = context.snapshotName(index)
            if parameterSet.contains(key(of: identifier, in: &context)) {
                let variable = variable(identifier, in: &context)
                let scope = emitResolveScope(nil, variable, in: &context)
                let value = emitGetFromScope(newTemporary(in: &context), scope: scope, variable, JSC.DoNotThrowIfNotFound, in: &context)
                scratch.value.registers.retainUse(value)
                valuesToMoveIntoVars.append((identifier: identifier, register: value))
            }
        }

        // Functions with default parameter expressions must have a separate environment
        // record for parameters and "var"s. The "var" environment record must have the
        // parameter environment record as its parent.
        // See step 28 of section 9.2.12.
        let hasCapturedVariables = lexicalEnvironmentRegister != nil
        initializeVarLexicalEnvironment(
            symbolTableConstantIndex,
            functionSymbolTable,
            hasCapturedVariables: hasCapturedVariables,
            in: &context
        )
        scratch.value.registers.releaseUse(temp)

        // This completes step 28 of section 9.2.12.
        for position in valuesToMoveIntoVars.indices {
            let identifier = valuesToMoveIntoVars[position].identifier
            let value = valuesToMoveIntoVars[position].register
            let variable = variable(identifier, in: &context)
            let scope = emitResolveScope(nil, variable, in: &context)
            emitPutToScope(scope, variable, value: value, JSC.DoNotThrowIfNotFound, .NotInitialization, in: &context)
        }
        for position in valuesToMoveIntoVars.indices {
            scratch.value.registers.releaseUse(valuesToMoveIntoVars[position].register)
        }
    }

    // The parameter registers follow the code block's parameter count, which only these set until the constructor
    // sets the module's.
    mutating func initializeNextParameter(in context: inout GeneratorContext) -> RegisterID {
        let virtualRegister = JSC.virtualRegisterForArgumentIncludingThis(Int32(scratch.value.registers.argumentCount), 0)
        let parameter = scratch.value.registers.newArgument(virtualRegister)
        context.setNumParameters(UInt32(scratch.value.registers.argumentCount))
        return parameter
    }

    mutating func initializeParameters(_ parameters: ParameterRange, in context: inout GeneratorContext) {
        // Make sure the code block knows about all of our parameters, and make sure that parameters
        // needing destructuring are noted.
        let this = initializeNextParameter(in: &context) // this
        assert(this.virtualRegister.offset() == thisRegister.virtualRegister.offset())

        var nonSimpleArguments = false
        for index in 0..<Int(parameters.count) {
            let parameter = arena.value.parameter(at: index, of: parameters)
            if arena.value[parameter.pattern].isRestParameter {
                precondition(restParameter == nil)
                restParameter = parameter.pattern
                nonSimpleArguments = true
                continue
            }
            if parameter.defaultValue != nil {
                nonSimpleArguments = true
                continue
            }
            if !nonSimpleArguments {
                _ = initializeNextParameter(in: &context)
            }
        }
    }

    // The name a simple parameter binds, unless a function declaration of the same name overrides it.
    func visibleNameForParameter(_ pattern: PatternID, in context: inout GeneratorContext) -> JSC.Identifier? {
        guard case .binding(let binding) = arena.value[pattern].kind else { return nil }
        let ident = identifier(binding.boundProperty, in: &context)
        if scratch.value.functions.contains(key(of: ident, in: &context)) {
            return nil
        }
        return ident
    }

    private func boundIdentifier(of pattern: PatternID, in context: inout GeneratorContext) -> JSC.Identifier {
        guard case .binding(let binding) = arena.value[pattern].kind else { preconditionFailure("a simple parameter is a binding") }
        return identifier(binding.boundProperty, in: &context)
    }

    private var generatorArgumentRegister: RegisterID {
        let index = Int(JSC.JSGenGeneratorArgument.Generator.rawValue)
        return scratch.value.registers.argument(index, JSC.virtualRegisterForArgumentIncludingThis(Int32(index), 0))
    }

    // The function's bound parameter names, appended to `parameterNames` in the C++'s order.
    func collectParameterNames(into parameterNames: inout UniqueArray<JSC.Identifier>, in context: inout GeneratorContext) {
        guard case .function(let function) = scopeNode.kind else { preconditionFailure("not a function") }
        for index in 0..<Int(function.parameters.count) {
            collectBoundIdentifiers(arena.value.parameter(at: index, of: function.parameters).pattern, into: &parameterNames, in: &context)
        }
    }

    mutating func makeFunction(_ metadata: FunctionMetadataHandle, in context: inout GeneratorContext) -> JSC.JSGenFunctionExecutable {
        let traits = context.functionMetadataTraits(metadata.index)
        var newDerivedContextType = JSC.DerivedContextType.None
        var newEvalContextType = JSC.EvalContextType.FunctionEvalContext

        var needsClassFieldInitializer: JSC.NeedsClassFieldInitializer = traits.isConstructorAndNeedsClassFieldInitializer ? .Yes : .No
        var privateBrandRequirement = traits.privateBrandRequirement
        if [.ArrowFunctionMode, .AsyncArrowFunctionMode, .AsyncArrowFunctionBodyMode].contains(traits.parseMode) {
            if constructorKind == .Extends || isDerivedConstructorContext {
                newDerivedContextType = .DerivedConstructorContext
                needsClassFieldInitializer = codeBlock.needsClassFieldInitializer
                privateBrandRequirement = codeBlock.privateBrandRequirement
            } else if codeBlock.isClassContext || isDerivedClassContext {
                newDerivedContextType = .DerivedMethodContext
            }
            newEvalContextType = codeBlock.evalContextType
        }

        let variablesUnderTDZ = getVariablesUnderTDZ(in: &context)
        let parentPrivateNameEnvironment = getAvailablePrivateAccessNames(in: &context)

        // FIXME: These flags, ParserModes and propagation to XXXCodeBlocks should be reorganized.
        // https://bugs.webkit.org/show_bug.cgi?id=151547
        let parseMode = traits.parseMode
        var constructAbility = JSC.constructAbilityForParseMode(parseMode)
        if parseMode == .MethodMode && traits.constructorKind != .None {
            constructAbility = .CanConstruct
        }

        var hasParameterNames = false
        if JSC.isGeneratorOrAsyncFunctionWrapperParseMode(codeBlock.parseMode) && JSC.isGeneratorOrAsyncFunctionBodyParseMode(parseMode) {
            var parameterNames = scratch.value.identifierLists.take()
            collectParameterNames(into: &parameterNames, in: &context)
            for position in parameterNames.indices {
                context.identifierListAppend(parameterNames[position])
            }
            scratch.value.identifierLists.give(&parameterNames)
            hasParameterNames = true
        }

        return context.createFunctionExecutable(
            metadata.index,
            isBuiltinFunction ? JSC.UnlinkedBuiltinFunction : JSC.UnlinkedNormalFunction,
            constructAbility,
            scriptMode,
            variablesUnderTDZ,
            hasParameterNames,
            parentPrivateNameEnvironment ?? JSC.JSGenPrivateNames(),
            newDerivedContextType,
            newEvalContextType,
            needsClassFieldInitializer,
            privateBrandRequirement,
            false
        )
    }

    mutating func tryResolveVariable(_ expression: ExprID, in context: inout GeneratorContext) -> Variable? {
        switch arena.value[expression].kind {
        case .resolve(let resolve):
            return variable(identifier(resolve.identifier, in: &context), in: &context)
        case .assignResolve(let assign):
            return variable(identifier(assign.identifier, in: &context), in: &context)
        case .this:
            // After generator.ensureThis (which must be invoked in |base|'s materialization), we can ensure that |this| is in local this-register.
            return variable(name(.ThisPrivateName, in: &context), .local, in: &context)
        case .comma(var node):
            while let next = node.next, case .comma(let nextNode) = arena.value[next].kind {
                node = nextNode
            }
            return tryResolveVariable(node.expr, in: &context)
        default:
            return nil
        }
    }
}
