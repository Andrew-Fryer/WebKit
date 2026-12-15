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

// VariableEnvironmentEntry's traits, as the context's environment snapshot reads them (VariableEnvironment.h).
struct VariableEnvironmentEntryBits: OptionSet {
    let rawValue: UInt16

    static let isCaptured = Self(rawValue: 1 << 0)
    static let isConst = Self(rawValue: 1 << 1)
    static let isVar = Self(rawValue: 1 << 2)
    static let isLet = Self(rawValue: 1 << 3)
    static let isExported = Self(rawValue: 1 << 4)
    static let isImported = Self(rawValue: 1 << 5)
    static let isImportedNamespace = Self(rawValue: 1 << 6)
    static let isFunction = Self(rawValue: 1 << 7)
    static let isSloppyModeHoistedFunction = Self(rawValue: 1 << 9)

    var isImportedButNotNamespace: Bool { contains(.isImported) && !contains(.isImportedNamespace) }
}

extension JSC.BytecodeGeneratorContext {
    // The traits of entry `index` of the last environment snapshot (environmentSnapshot).
    mutating func snapshotEnvironmentEntryBits(_ index: UInt32) -> VariableEnvironmentEntryBits {
        VariableEnvironmentEntryBits(rawValue: snapshotBits(index))
    }
}

// MARK: Identifier keys

// A name the generator compares or hashes: the address of the identifier's uniqued string, as `IdentifierRepHash`
// hashes it, and the context's handle for reading the string back (JSGenIdentifierKey). Equality and hashing use the
// address only: one string can come from more than one source (a parse identifier, a key name, another Identifier),
// each with its own handle. Made only here, from the context's keys, so the address is always the handle's string's,
// which the context keeps referenced while the generator lives (the generator lives inside the context).
struct IdentifierKey: Hashable, GeneratorMapKey {
    private let key: JSC.JSGenIdentifierKey

    fileprivate init(_ key: JSC.JSGenIdentifierKey) {
        self.key = key
    }

    // The key of no name (a null identifier).
    static let null = Self(JSC.JSGenIdentifierKey())

    // The key of an Identifier: the context keeps its string alive while it lives.
    static func of(_ identifier: JSC.Identifier, in context: inout GeneratorContext) -> Self {
        Self(context.identifierKey(identifier))
    }

    var address: UInt { key.address }

    var hashBits: UInt64 { UInt64(key.address) }

    // The key as the context's members take it.
    var contextKey: JSC.JSGenIdentifierKey { key }

    static func == (lhs: Self, rhs: Self) -> Bool { lhs.key.address == rhs.key.address }

    func hash(into hasher: inout Swift.Hasher) { hasher.combine(key.address) }
}

// The names whose keys the generator compares against or reads by on hot paths (a dot access tests for `length`, every
// variable lookup for `thisPrivateName`, an iteration reads `next`, `done` and `value`); the context makes their keys
// once, when its state is made.
enum WellKnownKey {
    case arguments, length, name, underscoreProto, object, objectPrivateName, array, arrayPrivateName, assertPrivateName
    case thisPrivateName, privateClassBrandPrivateName, privateBrandPrivateName
    case iteratorSymbol, asyncIteratorSymbol, returnKeyword, throwKeyword, next, done, value

    var keyName: JSC.JSGenKeyName {
        switch self {
        case .arguments: .Arguments
        case .length: .Length
        case .name: .Name
        case .underscoreProto: .UnderscoreProto
        case .object: .Object
        case .objectPrivateName: .ObjectPrivateName
        case .array: .Array
        case .arrayPrivateName: .ArrayPrivateName
        case .assertPrivateName: .AssertPrivateName
        case .thisPrivateName: .ThisPrivateName
        case .privateClassBrandPrivateName: .PrivateClassBrandPrivateName
        case .privateBrandPrivateName: .PrivateBrandPrivateName
        case .iteratorSymbol: .IteratorSymbol
        case .asyncIteratorSymbol: .AsyncIteratorSymbol
        case .returnKeyword: .ReturnKeyword
        case .throwKeyword: .ThrowKeyword
        case .next: .Next
        case .done: .Done
        case .value: .Value
        }
    }
}

// MARK: Scopes, variables and TDZ

extension BytecodeGenerator {
    // An identifier of the parse, as the code block's: the parsed root keeps the parse's identifier table.
    func identifier(_ name: JSC.JSParseIdentifier, in context: inout GeneratorContext) -> JSC.Identifier {
        context.parseIdentifier(name)
    }

    func key(of identifier: JSC.Identifier, in context: inout GeneratorContext) -> IdentifierKey {
        IdentifierKey.of(identifier, in: &context)
    }

    // Whether a wrapper function's parameter has the name, in the names' order (the C++ contains()).
    func isGeneratorOrAsyncWrapperFunctionParameterName(_ name: IdentifierKey) -> Bool {
        for index in generatorOrAsyncWrapperFunctionParameterNames.indices
        where generatorOrAsyncWrapperFunctionParameterNames[index] == name {
            return true
        }
        return false
    }

    // The key of a well-known name, from the context's table.
    func key(_ name: WellKnownKey, in context: inout GeneratorContext) -> IdentifierKey {
        IdentifierKey(context.keyNameKey(name.keyName))
    }

    // The key of a parse identifier, from the parsed root's identifier table.
    func key(of name: JSC.JSParseIdentifier, in context: inout GeneratorContext) -> IdentifierKey {
        IdentifierKey(context.parseIdentifierKey(name))
    }

    // The well-known names the scope code compares against (propertyNames() and its builtinNames()).
    func name(_ name: JSC.JSGenName, in context: inout GeneratorContext) -> JSC.Identifier {
        context.wellKnownName(name)
    }

    mutating func variable(
        _ property: JSC.Identifier,
        _ thisResolutionType: ThisResolutionType = .local,
        in context: inout GeneratorContext
    ) -> Variable {
        let propertyKey = key(of: property, in: &context)
        if propertyKey == key(.thisPrivateName, in: &context) && thisResolutionType == .local {
            return Variable(
                key: propertyKey,
                offset: JSC.VarOffset(thisRegister.virtualRegister),
                local: thisRegister,
                attributes: JSC.PropertyAttribute.ReadOnly.rawValue,
                kind: .specialVariable,
                symbolTableConstantIndex: 0,
                isLexicallyScoped: false
            )
        }

        // We can optimize lookups if the lexical variable is found before a "with" or "catch"
        // scope because we're guaranteed static resolution. If we have to pass through
        // a "with" or "catch" scope we loose this guarantee.
        // We can't optimize cases like this:
        // {
        //     let x = ...;
        //     with (o) {
        //         doSomethingWith(x);
        //     }
        // }
        // Because we can't gaurantee static resolution on x.
        // But, in this case, we are guaranteed static resolution:
        // {
        //     let x = ...;
        //     with (o) {
        //         let x = ...;
        //         doSomethingWith(x);
        //     }
        // }
        //
        // The context walks the stack's mirror from the top in one call (resolveVariable): a with scope or no table
        // holding the name is level -1, else the level of the first table that holds it, with its entry and scope type.
        assert(context.resolutionScopeCount() == UInt32(scratch.value.lexicalScopeStack.count))
        let resolved = context.resolveVariable(propertyKey.contextKey)
        guard resolved.level >= 0 else {
            return Variable(key: propertyKey)
        }
        let stackEntry = scratch.value.lexicalScopeStack[Int(resolved.level)]
        assert(!stackEntry.isWithScope)
        var resultIsCallee = false
        let scopeType = resolved.scopeType
        if scopeType == .FunctionNameScope {
            if usesSloppyEval {
                // We don't know if an eval has introduced a "var" named the same thing as the function name scope variable name.
                // We resort to dynamic lookup to answer this question.
                return Variable(key: propertyKey)
            }
            resultIsCallee = true
        }
        var result = variableForLocalEntry(
            key: propertyKey,
            resolved.entry,
            symbolTableConstantIndex: stackEntry.symbolTableConstantIndex,
            isLexicallyScoped: scopeType == .LexicalScope
        )
        if resultIsCallee {
            result.setIsReadOnly()
        }
        return result
    }

    // Every push and pop of the lexical scope stack goes through these, so the context's mirror that variable() resolves
    // against holds the same tables at the same levels.
    mutating func pushLexicalScope(_ entry: LexicalScopeStackEntry, in context: inout GeneratorContext) {
        scratch.value.usedTables.insert(.lexicalScopeStack)
        scratch.value.lexicalScopeStack.appendWithoutInlinedGrowth(entry)
        context.pushResolutionScope(entry.symbolTable, entry.isWithScope)
    }

    mutating func popLexicalScope(in context: inout GeneratorContext) -> LexicalScopeStackEntry {
        context.popResolutionScope()
        return scratch.value.lexicalScopeStack.removeLast()
    }

    // Creates the variable, or asserts that the already-created variable is sufficiently compatible.
    mutating func createVariable(
        _ property: JSC.Identifier,
        _ varKind: JSC.VarKind,
        _ symbolTable: JSC.JSGenSymbolTable,
        _ existingVariableMode: ExistingVariableMode = .verifyExisting,
        in context: inout GeneratorContext
    ) {
        assert(key(of: property, in: &context) != key(.thisPrivateName, in: &context))
        let entry = context.symbolTableGet(symbolTable, property)

        if !entry.isNull() {
            if existingVariableMode == .ignoreExisting {
                return
            }

            // Do some checks to ensure that the variable we're being asked to create is sufficiently
            // compatible with the one we have already created.
            let offset = entry.varOffset()

            // We can't change our minds about whether it's captured.
            precondition(offset.kind() == varKind, "Trying to add a variable as another kind than it was already added as")
            return
        }

        let varOffset: JSC.VarOffset
        if varKind == .Scope {
            varOffset = JSC.VarOffset(context.takeNextScopeOffset(symbolTable))
        } else {
            assert(varKind == .Stack)
            varOffset = JSC.VarOffset(JSC.virtualRegisterForLocal(Int32(scratch.value.registers.localCount)))
        }
        context.symbolTableAdd(symbolTable, property, JSC.SymbolTableEntry(varOffset, 0))

        if varKind == .Stack {
            let local = addVar(in: &context)
            precondition(local.virtualRegister.offset() == varOffset.stackOffset().offset())
        }
    }

    mutating func emitTDZCheck(_ target: RegisterID, in context: inout GeneratorContext) {
        OpCheckTdz.emit(into: &sink, context: &context, targetVirtualRegister: target.virtualRegister)
    }

    mutating func needsTDZCheck(_ variable: Variable, in context: inout GeneratorContext) -> Bool {
        let identifierKey = variable.key
        if let level = Self.tdzStackLevel(of: identifierKey, in: scratch.value.tdzStack) {
            return level != .notNeeded
        }
        return parentTDZLinkContains(variable.key, in: &context)
    }

    // The TDZ stack's answer for a name: the level of the topmost entry whose map holds it, each map read where the
    // stack holds it. The walk borrows the stack as a parameter, so the span over it lives as long as the parameter;
    // a span taken from scratch.value in needsTDZCheck depends on that accessor's single access and may not outlive
    // it, which a return from inside the loop would. No map is an operand of a call (GeneratorMap.indexedValue takes
    // the map's spans), so none is stored to the stack first.
    private static func tdzStackLevel(
        of key: IdentifierKey,
        in stack: borrowing UniqueArray<TDZStackEntry>
    ) -> TDZNecessityLevel? {
        let entries = stack.span
        var index = entries.count
        while index > 0 {
            // Wrapping: index > 0.
            index &-= 1
            if let level = entries[index].map.scanLevel(of: key) {
                return level
            }
        }
        return nil
    }

    // tdzLinkChainContains for the parent link, which the entry made, not the generator, and which does not change
    // while the generator lives: each name crosses once, and its answer is kept (emptied with the scratch).
    mutating func parentTDZLinkContains(_ name: IdentifierKey, in context: inout GeneratorContext) -> Bool {
        if cachedParentTDZ.index == 0 {
            return false
        }
        if let known = scratch.value.parentTDZAnswers.scanAnswer(of: name) {
            assert(known == context.tdzLinkChainContains(cachedParentTDZ, name.contextKey))
            return known
        }
        let answer = context.tdzLinkChainContains(cachedParentTDZ, name.contextKey)
        scratch.value.parentTDZAnswers.append(name, answer)
        return answer
    }

    mutating func emitTDZCheckIfNecessary(
        _ variable: Variable,
        _ target: RegisterID?,
        _ scope: RegisterID?,
        in context: inout GeneratorContext
    ) {
        if needsTDZCheck(variable, in: &context) {
            if let target {
                emitTDZCheck(target, in: &context)
            } else {
                precondition(!variable.isLocal && scope != nil)
                let result = emitGetFromScope(newTemporary(in: &context), scope: scope, variable, JSC.DoNotThrowIfNotFound, in: &context)
                scratch.value.registers.retainUse(result)
                defer { scratch.value.registers.releaseUse(result) }
                emitTDZCheck(result, in: &context)
            }
        }
    }

    mutating func liftTDZCheckIfPossible(_ variable: Variable, in context: inout GeneratorContext) {
        let identifierKey = variable.key
        for index in scratch.value.tdzStack.indices.reversed() {
            guard let position = scratch.value.tdzStack[index].map.position(of: identifierKey) else { continue }
            if scratch.value.tdzStack[index].map.entries[position].value.level == .optimize {
                scratch.value.tdzStack[index].map.setLevel(.notNeeded, at: position)
            }
            break
        }
    }

    mutating func hoistSloppyModeFunctionIfNecessary(_ metadata: FunctionMetadataHandle, in context: inout GeneratorContext) {
        guard context.functionMetadataTraits(metadata.index).isSloppyModeHoistedFunction else { return }
        let functionName = context.functionMetadataName(metadata.index)
        let functionNameKey = key(of: functionName, in: &context)
        if isGeneratorOrAsyncWrapperFunctionParameterName(functionNameKey) {
            return
        }
        let currentFunctionVariable = variable(functionName, in: &context)
        let currentValue: RegisterID
        if let local = currentFunctionVariable.local {
            currentValue = local
        } else {
            let scope = emitResolveScope(nil, currentFunctionVariable, in: &context)
            if let scope { scratch.value.registers.retainUse(scope) }
            defer { if let scope { scratch.value.registers.releaseUse(scope) } }
            currentValue = emitGetFromScope(
                newTemporary(in: &context),
                scope: scope,
                currentFunctionVariable,
                JSC.DoNotThrowIfNotFound,
                in: &context
            )
        }
        scratch.value.registers.retainUse(currentValue)
        defer { scratch.value.registers.releaseUse(currentValue) }

        switch codeType {
        case JSC.FunctionCode:
            guard let varScopeIndex = varScopeLexicalScopeStackIndex else { preconditionFailure("no var scope") }
            assert(varScopeIndex < scratch.value.lexicalScopeStack.count)
            var varScope = scratch.value.lexicalScopeStack[varScopeIndex]
            assert(context.symbolTableScopeType(varScope.symbolTable) == .VarScope)
            var entry = context.symbolTableGet(varScope.symbolTable, functionName)
            if functionNameKey == key(.arguments, in: &context) && entry.isNull() {
                // "arguments" might be put in the parameter scope when we have a non-simple
                // parameter list since "arguments" is visible to expressions inside the
                // parameter evaluation list.
                // e.g:
                // function foo(x = arguments) { { function arguments() { } } }
                precondition(varScopeIndex > 0)
                varScope = scratch.value.lexicalScopeStack[varScopeIndex - 1]
                entry = context.symbolTableGet(varScope.symbolTable, functionName)
            }
            precondition(!entry.isNull())
            let isLexicallyScoped = false
            emitPutToScope(
                varScope.scope,
                variableForLocalEntry(
                    key: key(of: functionName, in: &context),
                    entry,
                    symbolTableConstantIndex: varScope.symbolTableConstantIndex,
                    isLexicallyScoped: isLexicallyScoped
                ),
                value: currentValue,
                JSC.DoNotThrowIfNotFound,
                .NotInitialization,
                in: &context
            )
        case JSC.GlobalCode, JSC.EvalCode:
            let scopeId = emitResolveScopeForHoistingFuncDeclInEval(newTemporary(in: &context), functionName, in: &context)
            scratch.value.registers.retainUse(scopeId)
            defer { scratch.value.registers.releaseUse(scopeId) }
            let isNotVarScopeLabel = newLabel()
            defer { sink.labels.releaseUse(isNotVarScopeLabel) }
            emitJumpIfTrue(emitIsUndefined(newTemporary(in: &context), scopeId, in: &context), isNotVarScopeLabel, in: &context)
            // Put to outer scope
            emitPutToScopeDynamic(scopeId, functionName, value: currentValue, JSC.DoNotThrowIfNotFound, .NotInitialization, in: &context)
            emitLabel(isNotVarScopeLabel, in: &context)
        default:
            preconditionFailure("module code hoists no sloppy-mode function")
        }
    }

    mutating func pushClassHeadLexicalScope(_ environment: VariableEnvironmentHandle, in context: inout GeneratorContext) {
        _ = pushLexicalScopeInternal(environment, .optimize, .isNested, .underTDZ, .letConstScope, .block, in: &context)
    }

    mutating func popClassHeadLexicalScope(_ environment: VariableEnvironmentHandle, in context: inout GeneratorContext) {
        popLexicalScopeInternal(environment, in: &context)
    }

    mutating func restoreScopeRegister(in context: inout GeneratorContext) {
        restoreScopeRegister(currentLexicalScopeIndex, in: &context)
    }

    mutating func restoreScopeRegister(_ lexicalScopeIndex: Int32, in context: inout GeneratorContext) {
        if lexicalScopeIndex == Self.currentLexicalScopeIndex {
            // No change needed.
            return
        }

        if lexicalScopeIndex != Self.outermostLexicalScopeIndex {
            assert(lexicalScopeIndex < Int32(scratch.value.lexicalScopeStack.count))
            let endIndex = Int(lexicalScopeIndex) + 1
            for index in (0..<endIndex).reversed() {
                if let scope = scratch.value.lexicalScopeStack[index].scope {
                    move(scopeRegister, scope, in: &context)
                    return
                }
            }
        }
        // Note that if we don't find a local scope in the current function/program,
        // we must grab the outer-most scope of this bytecode generation.
        if let topLevelScopeRegister {
            move(scopeRegister, topLevelScopeRegister, in: &context)
        } else {
            OpGetScope.emit(into: &sink, context: &context, dst: requiredScopeRegister.virtualRegister)
        }
    }

    func labelScopeDepthToLexicalScopeIndex(_ targetLabelScopeDepth: Int32) -> Int32 {
        assert(Int32(labelScopeDepth) - targetLabelScopeDepth >= 0)
        let scopeDelta = Int(Int32(labelScopeDepth) - targetLabelScopeDepth)
        assert(scopeDelta <= scratch.value.controlFlowScopeStack.count)
        if scopeDelta == 0 {
            return Self.currentLexicalScopeIndex
        }

        return scratch.value.controlFlowScopeStack[Int(targetLabelScopeDepth)].lexicalScopeIndex
    }

    mutating func emitPushCatchScope(_ environment: VariableEnvironmentHandle, _ scopeType: ScopeType, in context: inout GeneratorContext) {
        _ = pushLexicalScopeInternal(environment, .optimize, .isNotNested, .underTDZ, scopeType, .block, in: &context)
    }

    mutating func emitPopCatchScope(_ environment: VariableEnvironmentHandle, in context: inout GeneratorContext) {
        popLexicalScopeInternal(environment, in: &context)
    }

    mutating func emitPushWithScope(_ objectScope: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        pushLocalControlFlowScope()
        let newScope = newBlockScopeVariable(in: &context)
        scratch.value.registers.retainUse(newScope)

        OpPushWithScope.emit(
            into: &sink,
            context: &context,
            dst: newScope.virtualRegister,
            currentScope: requiredScopeRegister.virtualRegister,
            newScope: objectScope.virtualRegister
        )
        move(scopeRegister, newScope, in: &context)

        pushLexicalScope(
            LexicalScopeStackEntry(symbolTable: JSC.JSGenSymbolTable(), scope: newScope, isWithScope: true, symbolTableConstantIndex: 0),
            in: &context
        )
        return newScope
    }

    mutating func emitPopWithScope(in context: inout GeneratorContext) {
        _ = emitGetParentScope(requiredScopeRegister, requiredScopeRegister, in: &context)
        popLocalControlFlowScope()
        let stackEntry = popLexicalScope(in: &context)
        guard let scope = stackEntry.scope else { preconditionFailure("a with scope has a register") }
        scratch.value.registers.releaseUse(scope)
        precondition(stackEntry.isWithScope)
    }

    func isSuperUsedInInnerArrowFunction() -> Bool {
        scopeNode.doAnyInnerArrowFunctionsUseSuperCall || scopeNode.doAnyInnerArrowFunctionsUseSuperProperty
            || scopeNode.doAnyInnerArrowFunctionsUseEval || usesEval
    }

    func isSuperCallUsedInInnerArrowFunction() -> Bool {
        scopeNode.doAnyInnerArrowFunctionsUseSuperCall || scopeNode.doAnyInnerArrowFunctionsUseEval || usesEval
    }

    func isThisUsedInInnerArrowFunction() -> Bool {
        scopeNode.doAnyInnerArrowFunctionsUseThis || scopeNode.doAnyInnerArrowFunctionsUseSuperProperty
            || scopeNode.doAnyInnerArrowFunctionsUseSuperCall || scopeNode.doAnyInnerArrowFunctionsUseEval || usesEval
    }

    @discardableResult
    mutating func pushLexicalScope(
        _ node: VariableEnvironmentNode,
        _ scopeType: ScopeType,
        _ tdzCheckOptimization: TDZCheckOptimization,
        _ nestedScopeType: NestedScopeType = .isNotNested,
        shouldInitializeBlockScopedFunctions: Bool = true,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        let environment = node.lexicalVariables
        let constantSymbolTable = pushLexicalScopeInternal(
            environment,
            tdzCheckOptimization,
            nestedScopeType,
            .underTDZ,
            scopeType,
            .block,
            in: &context
        )

        if shouldInitializeBlockScopedFunctions {
            initializeBlockScopedFunctions(environment, node.functionStack, constantSymbolTable, in: &context)
        }

        return constantSymbolTable
    }

    mutating func popLexicalScope(_ node: VariableEnvironmentNode, in context: inout GeneratorContext) {
        popLexicalScopeInternal(node.lexicalVariables, in: &context)
    }

    mutating func prepareLexicalScopeForNextForLoopIteration(
        _ node: VariableEnvironmentNode,
        _ loopSymbolTable: RegisterID?,
        in context: inout GeneratorContext
    ) {
        let environment = node.lexicalVariables
        if context.environmentSize(environment.index) == 0 {
            return
        }
        if shouldEmitDebugHooks {
            context.environmentMarkAllVariablesAsCaptured(environment.index)
        }
        if !context.environmentHasCapturedVariables(environment.index) {
            return
        }

        guard let loopSymbolTable else { preconditionFailure("a captured loop scope has a symbol table") }

        // This function needs to do setup for a for loop's activation if any of
        // the for loop's lexically declared variables are captured (that is, variables
        // declared in the loop header, not the loop body). This function needs to
        // make a copy of the current activation and copy the values from the previous
        // activation into the new activation because each iteration of a for loop
        // gets a new activation.

        let stackEntry = scratch.value.lexicalScopeStack[scratch.value.lexicalScopeStack.count - 1]
        let symbolTable = stackEntry.symbolTable
        guard let loopScope = stackEntry.scope else { preconditionFailure("a captured loop scope has a register") }
        let loopSymbolTableIndex = loopSymbolTable.virtualRegister.offset()

        // The symbol table's entries in its own (WTF hash) order, which the bytecode follows.
        var names = scratch.value.identifierLists.take()
        defer { scratch.value.identifierLists.give(&names) }
        let count = context.symbolTableSnapshot(symbolTable)
        for index in 0..<count {
            names.append(context.snapshotName(index))
        }
        var activationValuesToCopyOver = scratch.value.identifierRegisterLists.take()
        defer { scratch.value.identifierRegisterLists.give(&activationValuesToCopyOver) }
        for position in names.indices {
            let identifier = names[position]
            let entry = context.symbolTableGet(symbolTable, identifier)
            if !entry.varOffset().isScope() {
                continue
            }
            let transitionValue = newBlockScopeVariable(in: &context)
            scratch.value.registers.retainUse(transitionValue)
            _ = emitGetFromScope(
                transitionValue,
                scope: loopScope,
                variableForLocalEntry(
                    key: key(of: identifier, in: &context),
                    entry,
                    symbolTableConstantIndex: loopSymbolTableIndex,
                    isLexicallyScoped: true
                ),
                JSC.DoNotThrowIfNotFound,
                in: &context
            )
            activationValuesToCopyOver.append((identifier: identifier, register: transitionValue))
        }

        // We need this dynamic behavior of the executing code to ensure
        // each loop iteration has a new activation object. (It's pretty ugly).
        // Also, this new activation needs to be assigned to the same register
        // as the previous scope because the loop body is compiled under
        // the assumption that the scope's register index is constant even
        // though the value in that register will change on each loop iteration.
        _ = emitGetParentScope(requiredScopeRegister, loopScope, in: &context)
        OpCreateLexicalEnvironment.emit(
            into: &sink,
            context: &context,
            dst: loopScope.virtualRegister,
            scope: requiredScopeRegister.virtualRegister,
            symbolTable: loopSymbolTable.virtualRegister,
            initialValue: addConstantEmptyValue(in: &context).virtualRegister
        )
        move(scopeRegister, loopScope, in: &context)

        for position in activationValuesToCopyOver.indices {
            let identifier = activationValuesToCopyOver[position].identifier
            let transitionValue = activationValuesToCopyOver[position].register
            let entry = context.symbolTableGet(symbolTable, identifier)
            precondition(!entry.isNull())
            emitPutToScope(
                loopScope,
                variableForLocalEntry(
                    key: key(of: identifier, in: &context),
                    entry,
                    symbolTableConstantIndex: loopSymbolTableIndex,
                    isLexicallyScoped: true
                ),
                value: transitionValue,
                JSC.DoNotThrowIfNotFound,
                .NotInitialization,
                in: &context
            )
            scratch.value.registers.releaseUse(transitionValue)
        }
    }

    mutating func pushLocalControlFlowScope() {
        scratch.value.usedTables.insert(.controlFlowScopeStack)
        scratch.value.controlFlowScopeStack.appendWithoutInlinedGrowth(.label(lexicalScopeIndex: currentLexicalScopeIndex))
        localScopeDepthValue += 1
        localScopeCount += 1
    }

    mutating func popLocalControlFlowScope() {
        assert(!scratch.value.controlFlowScopeStack.isEmpty)
        assert(!scratch.value.controlFlowScopeStack[scratch.value.controlFlowScopeStack.count - 1].isFinallyScope)
        scratch.value.controlFlowScopeStack.removeLast()
        localScopeDepthValue -= 1
    }

    mutating func preserveTDZStack(_ preserved: inout PreservedTDZStack) {
        preserved.links.removeAll()
        preserved.levels.removeAll()
        for index in scratch.value.tdzStack.indices {
            preserved.links.append(scratch.value.tdzStack[index].link)
            for position in scratch.value.tdzStack[index].map.entries.indices {
                preserved.levels.append(scratch.value.tdzStack[index].map.entries[position].value.level)
            }
        }
    }

    mutating func restoreTDZStack(_ preserved: borrowing PreservedTDZStack) {
        assert(preserved.links.count == scratch.value.tdzStack.count)
        var levelIndex = 0
        for index in scratch.value.tdzStack.indices {
            scratch.value.tdzStack[index].link = preserved.links[index]
            for position in scratch.value.tdzStack[index].map.entries.indices {
                scratch.value.tdzStack[index].map.setLevel(preserved.levels[levelIndex], at: position)
                levelIndex += 1
            }
        }
        assert(levelIndex == preserved.levels.count)
    }

    // This should be called only with PrivateNames available.
    func getPrivateTraits(_ name: JSC.Identifier, in context: inout GeneratorContext) -> JSC.PrivateNameEntry {
        // By index, in place, as `variable` walks the lexical scopes.
        var index = scratch.value.privateNamesStack.count
        while index > 0 {
            index -= 1
            let names = scratch.value.privateNamesStack[index]
            if let entry = Optional(fromCxx: context.privateNamesFind(names, name)) {
                return entry
            }
        }
        preconditionFailure("a private name outside its class")
    }

    mutating func pushPrivateAccessNames(_ environment: JSC.JSGenPrivateNames, in context: inout GeneratorContext) {
        if environment.index == 0 || context.privateNamesIsEmpty(environment) {
            return
        }

        scratch.value.usedTables.insert(.privateNamesStack)
        scratch.value.privateNamesStack.append(environment)
        invalidateLoadedPrivateNames()
    }

    mutating func popPrivateAccessNames() {
        assert(!scratch.value.privateNamesStack.isEmpty)
        scratch.value.privateNamesStack.removeLast()
        invalidateLoadedPrivateNames()
    }

    mutating func emitLoadPrivateName(_ variable: Variable, in context: inout GeneratorContext) -> RegisterID {
        let identifierKey = variable.key
        for index in scratch.value.loadedPrivateNames.indices where scratch.value.loadedPrivateNames[index] == identifierKey {
            return scratch.value.privateNameRegisters[index]
        }

        guard let scope = emitResolveScope(nil, variable, in: &context) else {
            // Private names are always captured.
            preconditionFailure("a private name resolves to a scope")
        }
        scratch.value.registers.retainUse(scope)
        defer { scratch.value.registers.releaseUse(scope) }
        if scratch.value.loadedPrivateNames.count == scratch.value.privateNameRegisters.count {
            return emitGetFromScope(newTemporary(in: &context), scope: scope, variable, JSC.DoNotThrowIfNotFound, in: &context)
        }

        scratch.value.usedTables.insert(.loadedPrivateNames)
        scratch.value.loadedPrivateNames.append(identifierKey)
        return emitGetFromScope(
            scratch.value.privateNameRegisters[scratch.value.loadedPrivateNames.count - 1],
            scope: scope,
            variable,
            JSC.DoNotThrowIfNotFound,
            in: &context
        )
    }

    @discardableResult
    mutating func pushLexicalScopeInternal(
        _ environment: VariableEnvironmentHandle,
        _ tdzCheckOptimization: TDZCheckOptimization,
        _ nestedScopeType: NestedScopeType,
        _ tdzRequirement: TDZRequirement,
        _ scopeType: ScopeType,
        _ scopeRegisterType: ScopeRegisterType,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        if context.environmentSize(environment.index) == 0 {
            return nil
        }

        if shouldEmitDebugHooks {
            context.environmentMarkAllVariablesAsCaptured(environment.index)
        }

        let symbolTableScopeType: JSC.JSGenScopeType
        switch scopeType {
        case .catchScope:
            symbolTableScopeType = .CatchScope
        case .catchScopeWithSimpleParameter:
            symbolTableScopeType = .CatchScopeWithSimpleParameter
        case .letConstScope, .classScope:
            symbolTableScopeType = .LexicalScope
        case .functionNameScope:
            symbolTableScopeType = .FunctionNameScope
        }
        let symbolTable = context.createSymbolTable(symbolTableScopeType)

        if nestedScopeType == .isNested {
            context.markIsNestedLexicalScope(symbolTable)
        }

        // One snapshot of the environment for the three walks below: none of them changes the environment.
        let entries = environmentEntries(environment, in: &context)
        // Filled from the generator's register lists by instantiateLexicalVariables and given back by
        // emitPrefillStackTDZVariables, both out of line, so that this function, which its callers inline, does not grow.
        var stackLocalsToPrefill = UniqueArray<RegisterID>()
        let hasCapturedVariables = instantiateLexicalVariables(
            environment,
            entries,
            scopeType,
            symbolTable,
            scopeRegisterType,
            stackLocalsToPrefill: &stackLocalsToPrefill,
            in: &context,
            lookUpVarKind: { _, bits, _ in bits.contains(.isCaptured) ? .Scope : .Stack }
        )

        var newScope: RegisterID?
        var constantSymbolTable: RegisterID?
        var symbolTableConstantIndex: Int32 = 0
        if shouldEmitTypeProfilerHooks {
            let constant = addSymbolTableConstantValue(symbolTable, in: &context)
            constantSymbolTable = constant
            symbolTableConstantIndex = constant.virtualRegister.offset()
        }
        var constantSymbolTableResult: RegisterID?
        if hasCapturedVariables {
            let scope: RegisterID
            if scopeRegisterType == .block {
                scope = newBlockScopeVariable(in: &context)
                scratch.value.registers.retainUse(scope)
            } else {
                scope = addVar(in: &context)
            }
            newScope = scope
            if constantSymbolTable == nil {
                assert(!shouldEmitTypeProfilerHooks)
                let constant = addSymbolTableConstantValue(context.cloneScopePart(symbolTable), in: &context)
                constantSymbolTable = constant
                symbolTableConstantIndex = constant.virtualRegister.offset()
            }
            constantSymbolTableResult = constantSymbolTable

            let initialValue =
                tdzRequirement == .underTDZ
                ? addConstantEmptyValue(in: &context) : addConstantValue(GeneratorContext.encodedUndefined(), in: &context)
            OpCreateLexicalEnvironment.emit(
                into: &sink,
                context: &context,
                dst: scope.virtualRegister,
                scope: requiredScopeRegister.virtualRegister,
                symbolTable: JSC.VirtualRegister(symbolTableConstantIndex),
                initialValue: initialValue.virtualRegister
            )

            move(scopeRegister, scope, in: &context)

            pushLocalControlFlowScope()
        }

        let isWithScope = false
        pushLexicalScope(
            LexicalScopeStackEntry(
                symbolTable: symbolTable,
                scope: newScope,
                isWithScope: isWithScope,
                symbolTableConstantIndex: symbolTableConstantIndex
            ),
            in: &context
        )
        pushTDZVariables(entries, tdzCheckOptimization, tdzRequirement, in: &context)
        emitPrefillStackTDZVariables(&stackLocalsToPrefill, tdzRequirement, in: &context)
        return constantSymbolTableResult
    }

    private mutating func initializeBlockScopedFunctions(
        _ environment: VariableEnvironmentHandle,
        _ functionStack: FunctionStackRange,
        _ constantSymbolTable: RegisterID?,
        in context: inout GeneratorContext
    ) {
        // We must transform block scoped function declarations in strict mode like so:
        //
        // function foo() {
        //     if (c) {
        //           function foo() { ... }
        //           if (bar) { ... }
        //           else { ... }
        //           function baz() { ... }
        //     }
        // }
        //
        // to:
        //
        // function foo() {
        //     if (c) {
        //         let foo = function foo() { ... }
        //         let baz = function baz() { ... }
        //         if (bar) { ... }
        //         else { ... }
        //     }
        // }
        //
        // But without the TDZ checks.

        if context.environmentSize(environment.index) == 0 {
            precondition(functionStack.count == 0)
            return
        }

        if functionStack.count == 0 {
            return
        }

        let stackEntry = scratch.value.lexicalScopeStack[scratch.value.lexicalScopeStack.count - 1]
        let symbolTable = stackEntry.symbolTable
        let scope = stackEntry.scope
        let temp = newRetainedTemporary(in: &context)
        defer { scratch.value.registers.releaseUse(temp) }
        let symbolTableIndex = constantSymbolTable?.virtualRegister.offset() ?? 0
        for position in 0..<functionStack.count {
            let function = arena.value.functionStackEntry(functionStack, position)
            let name = context.functionMetadataName(function.index)
            guard let bits = Optional(fromCxx: context.environmentFind(environment.index, name)) else {
                preconditionFailure("a block function is declared")
            }
            precondition(VariableEnvironmentEntryBits(rawValue: bits).contains(.isFunction))
            // We purposefully don't hold the symbol table lock around this loop because
            // emitNewFunctionExpressionCommon may GC.
            let entry = context.symbolTableGet(symbolTable, name)
            precondition(!entry.isNull())
            emitNewFunctionExpressionCommon(temp, function, in: &context)
            let isLexicallyScoped = true
            emitPutToScope(
                scope,
                variableForLocalEntry(
                    key: key(of: name, in: &context),
                    entry,
                    symbolTableConstantIndex: symbolTableIndex,
                    isLexicallyScoped: isLexicallyScoped
                ),
                value: temp,
                JSC.DoNotThrowIfNotFound,
                .Initialization,
                in: &context
            )
        }
    }

    private mutating func popLexicalScopeInternal(_ environment: VariableEnvironmentHandle, in context: inout GeneratorContext) {
        // NOTE: This function only makes sense for scopes that aren't ScopeRegisterType::Var (only function name scope right now is ScopeRegisterType::Var).
        // This doesn't make sense for ScopeRegisterType::Var because we deref RegisterIDs here.
        if context.environmentSize(environment.index) == 0 {
            return
        }

        if shouldEmitDebugHooks {
            context.environmentMarkAllVariablesAsCaptured(environment.index)
        }

        let stackEntry = popLexicalScope(in: &context)
        let symbolTable = stackEntry.symbolTable
        var hasCapturedVariables = false
        for index in snapshotEnvironment(environment, in: &context) {
            if context.snapshotEnvironmentEntryBits(index).contains(.isCaptured) {
                hasCapturedVariables = true
                continue
            }
            let identifier = context.snapshotName(index)
            let symbolTableEntry = context.symbolTableGet(symbolTable, identifier)
            assert(!symbolTableEntry.isNull())
            let offset = symbolTableEntry.varOffset()
            assert(offset.isStack())
            scratch.value.registers.releaseUse(register(for: offset.stackOffset()))
        }

        if hasCapturedVariables {
            guard let scope = stackEntry.scope else { preconditionFailure("a captured scope has a register") }
            _ = emitGetParentScope(requiredScopeRegister, scope, in: &context)
            popLocalControlFlowScope()
            scratch.value.registers.releaseUse(scope)
        }

        popTDZVariables()
    }

    // The popped entry's map is kept, emptied, for the next push.
    mutating func popTDZVariables() {
        let entry = scratch.value.tdzStack.removeLast()
        var map = entry.map
        map.removeAll()
        scratch.value.spareTDZMaps.append(map)
    }

    // Snapshots the environment for a walk by index, which reads context.snapshotName(i) and
    // context.snapshotEnvironmentEntryBits(i), so that the walk copies only the names it uses and builds no array. The
    // walk's body must take no other snapshot (an environment, a symbol table, private names or the private accessor
    // order), which would replace this one. The order is the environment's own (WTF hash) order, as environmentEntries'.
    func snapshotEnvironment(
        _ environment: VariableEnvironmentHandle,
        in context: inout GeneratorContext
    ) -> Range<UInt32> {
        0..<context.environmentSnapshot(environment.index)
    }

    // The environment's entries in its own (WTF hash) order; the order does not reach the output.
    func environmentEntries(
        _ environment: VariableEnvironmentHandle,
        in context: inout GeneratorContext
    ) -> [(identifier: JSC.Identifier, bits: VariableEnvironmentEntryBits)] {
        let count = context.environmentSnapshot(environment.index)
        var entries: [(identifier: JSC.Identifier, bits: VariableEnvironmentEntryBits)] = []
        entries.reserveCapacity(Int(count))
        for index in 0..<count {
            entries.append((context.snapshotName(index), VariableEnvironmentEntryBits(rawValue: context.snapshotBits(index))))
        }
        return entries
    }

    mutating func instantiateLexicalVariables(
        _ environment: VariableEnvironmentHandle,
        _ entries: [(identifier: JSC.Identifier, bits: VariableEnvironmentEntryBits)],
        _ scopeType: ScopeType,
        _ symbolTable: JSC.JSGenSymbolTable,
        _ scopeRegisterType: ScopeRegisterType,
        stackLocalsToPrefill: inout UniqueArray<RegisterID>,
        in context: inout GeneratorContext,
        lookUpVarKind: (JSC.Identifier, VariableEnvironmentEntryBits, inout GeneratorContext) -> JSC.VarKind
    ) -> Bool {
        // The caller hands an empty list; emitPrefillStackTDZVariables gives it back.
        stackLocalsToPrefill = scratch.value.registerLists.take()
        var hasCapturedVariables = false
        // Read once for the walk: the environment holds a private name to find only when it has any, and nothing below
        // adds one to it.
        let environmentHasPrivateNames = context.environmentPrivateNamesSize(environment.index) != 0
        // Only a class scope reads these.
        let isClassScope = scopeType == .classScope
        let hasPrivateNames = isClassScope && environmentHasPrivateNames
        let privateClassBrandKey =
            isClassScope ? key(.privateClassBrandPrivateName, in: &context) : .null
        let privateBrandKey =
            isClassScope ? key(.privateBrandPrivateName, in: &context) : .null
        // We need to ensure that @privateClassBrand and @privateBrand offsets are 0 and 1 respectively.
        // To ensure that, we first define them, and later, we filter them out from lexicalVariables.
        if scopeType == .classScope {
            if hasPrivateNames {
                hasCapturedVariables = true
                let privateClassBrandOffset = JSC.VarOffset(context.takeNextScopeOffset(symbolTable))
                context.symbolTableAdd(
                    symbolTable,
                    name(.PrivateClassBrandPrivateName, in: &context),
                    JSC.SymbolTableEntry(privateClassBrandOffset, JSC.PropertyAttribute.ReadOnly.rawValue)
                )

                let privateBrandOffset = JSC.VarOffset(context.takeNextScopeOffset(symbolTable))
                context.symbolTableAdd(
                    symbolTable,
                    name(.PrivateBrandPrivateName, in: &context),
                    JSC.SymbolTableEntry(privateBrandOffset, JSC.PropertyAttribute.ReadOnly.rawValue)
                )
            }
        }

        for (identifier, bits) in entries {
            assert(bits.contains(.isLet) || bits.contains(.isConst) || bits.contains(.isFunction))
            assert(!bits.contains(.isVar))

            // Only a class scope compares the name, so only a class scope keys it.
            if isClassScope {
                let identifierKey = key(of: identifier, in: &context)
                if hasPrivateNames {
                    if identifierKey == privateClassBrandKey || identifierKey == privateBrandKey {
                        assert(bits.contains(.isConst))
                        continue
                    }
                } else {
                    assert(identifierKey != privateClassBrandKey && identifierKey != privateBrandKey)
                }
            }

            assert(context.symbolTableGet(symbolTable, identifier).isNull())

            // Imported bindings which are not the namespace bindings are not allocated
            // in the module environment as usual variables' way.
            // And since these types of the variables only seen in the module environment,
            // other lexical environment need not to take care this.
            if bits.isImportedButNotNamespace {
                continue
            }

            let varKind = lookUpVarKind(identifier, bits, &context)
            let varOffset: JSC.VarOffset
            if varKind == .Scope {
                varOffset = JSC.VarOffset(context.takeNextScopeOffset(symbolTable))
                hasCapturedVariables = true
            } else {
                assert(varKind == .Stack)
                let local: RegisterID
                if scopeRegisterType == .block {
                    local = newBlockScopeVariable(in: &context)
                    scratch.value.registers.retainUse(local)
                } else {
                    local = addVar(in: &context)
                }
                varOffset = JSC.VarOffset(local.virtualRegister)
                // emitPrefillStackTDZVariables' locals, in the walk's order: a function starts initialized.
                if !bits.contains(.isFunction) {
                    stackLocalsToPrefill.append(local)
                }
            }

            let attributes = bits.contains(.isConst) ? JSC.PropertyAttribute.ReadOnly.rawValue : JSC.PropertyAttribute.None.rawValue
            context.symbolTableAdd(symbolTable, identifier, JSC.SymbolTableEntry(varOffset, attributes))

            // FIXME: only do this if there is an eval() within a nested scope --- otherwise it isn't needed.
            // https://bugs.webkit.org/show_bug.cgi?id=206663

            guard environmentHasPrivateNames else { continue }
            guard let privateName = Optional(fromCxx: context.environmentPrivateNameFind(environment.index, identifier)) else { continue }
            context.symbolTableAddPrivateName(symbolTable, identifier, privateName)
        }
        return hasCapturedVariables
    }

    // Prefill stack variables with the TDZ empty value, under TDZ, and give the list back to the generator's register
    // lists either way. Scope variables will be initialized to the TDZ empty value when JSLexicalEnvironment is allocated.
    //
    // The locals are those instantiateLexicalVariables gave the environment's names, in the environment's order: each
    // name that is not an imported binding (other than a namespace), not a function and has a stack offset. They are
    // the offsets instantiating the names has just made, so none is looked up in the symbol table again.
    //
    // Out of line, as the walk is: the loop and the hand-back stay out of pushLexicalScopeInternal, which its callers
    // inline. A scope that has stack locals pays one call for them.
    @inline(never)
    mutating func emitPrefillStackTDZVariables(
        _ stackLocalsToPrefill: inout UniqueArray<RegisterID>,
        _ tdzRequirement: TDZRequirement,
        in context: inout GeneratorContext
    ) {
        if tdzRequirement == .underTDZ {
            for index in stackLocalsToPrefill.indices {
                _ = moveEmptyValue(register(for: stackLocalsToPrefill[index].virtualRegister), in: &context)
            }
        }
        scratch.value.registerLists.give(&stackLocalsToPrefill)
    }

    private mutating func emitGetParentScope(_ dst: RegisterID, _ scope: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        OpGetParentScope.emit(into: &sink, context: &context, dst: dst.virtualRegister, scope: scope.virtualRegister)
        return dst
    }

    mutating func emitPushFunctionNameScope(
        _ property: JSC.Identifier,
        _ value: RegisterID,
        isCaptured: Bool,
        in context: inout GeneratorContext
    ) {
        // There is some nuance here:
        // If we're in strict mode code, the function name scope variable acts exactly like a "const" variable.
        // If we're not in strict mode code, we want to allow bogus assignments to the name scoped variable.
        // This means any assignment to the variable won't throw, but it won't actually assign a new value to it.
        // To accomplish this, we don't report that this scope is a lexical scope. This will prevent
        // any throws when trying to assign to the variable (while still ensuring it keeps its original
        // value). There is some ugliness and exploitation of a leaky abstraction here, but it's better than
        // having a completely new op code and a class to handle name scopes which are so close in functionality
        // to lexical environments.
        let nameScopeEnvironment = context.createEnvironment()
        var bits: VariableEnvironmentEntryBits = []
        if isCaptured {
            bits.insert(.isCaptured)
        }
        // The function name scope name acts like a const variable.
        bits.insert(.isConst)
        context.environmentAdd(nameScopeEnvironment, property, bits.rawValue)
        let numVars = context.numVars()
        pushLexicalScopeInternal(
            VariableEnvironmentHandle(index: nameScopeEnvironment),
            .optimize,
            .isNotNested,
            .notUnderTDZ,
            .functionNameScope,
            .var,
            in: &context
        )
        // Should have only created one new "var" for the function name scope.
        assert(context.numVars() == numVars + 1)
        let shouldTreatAsLexicalVariable = ecmaMode.isStrict()
        let last = scratch.value.lexicalScopeStack[scratch.value.lexicalScopeStack.count - 1]
        let functionVar = variableForLocalEntry(
            key: key(of: property, in: &context),
            context.symbolTableGet(last.symbolTable, property),
            symbolTableConstantIndex: last.symbolTableConstantIndex,
            isLexicallyScoped: shouldTreatAsLexicalVariable
        )
        emitPutToScope(last.scope, functionVar, value: value, JSC.ThrowIfNotFound, .NotInitialization, in: &context)
    }

    func isNewTargetUsedInInnerArrowFunction() -> Bool {
        scopeNode.doAnyInnerArrowFunctionsUseNewTarget || scopeNode.doAnyInnerArrowFunctionsUseSuperCall
            || scopeNode.doAnyInnerArrowFunctionsUseEval || usesEval
    }

    func isArgumentsUsedInInnerArrowFunction() -> Bool {
        scopeNode.doAnyInnerArrowFunctionsUseArguments || scopeNode.doAnyInnerArrowFunctionsUseEval
    }

    mutating func allocateCalleeSaveSpace(in context: inout GeneratorContext) {
        for _ in 0..<GeneratorContext.llintBaselineCalleeSaveSpaceAsVirtualRegisters() {
            _ = addVar(in: &context)
        }
    }

    private func variableForLocalEntry(
        key: IdentifierKey,
        _ entry: JSC.SymbolTableEntry.Fast,
        symbolTableConstantIndex: Int32,
        isLexicallyScoped: Bool
    ) -> Variable {
        let offset = entry.varOffset()

        let local: RegisterID? = offset.isStack() ? register(for: offset.stackOffset()) : nil

        return Variable(
            key: key,
            offset: offset,
            local: local,
            attributes: entry.getAttributes(),
            kind: .normalVariable,
            symbolTableConstantIndex: symbolTableConstantIndex,
            isLexicallyScoped: isLexicallyScoped
        )
    }

    mutating func allocateScope(in context: inout GeneratorContext) {
        let scope = addVar(in: &context)
        scopeRegister = scope
        scratch.value.registers.retainUse(scope)
        context.setScopeRegister(scope.virtualRegister)
    }

    // This will be allocated in the temporary region of registers, but it will
    // not be marked as a temporary. This will ensure that finalDestination() does
    // not overwrite a block scope variable that it mistakes as a temporary. These
    // registers can be (and are) reclaimed when the lexical scope they belong to
    // is no longer on the symbol table stack.
    mutating func newBlockScopeVariable(in context: inout GeneratorContext) -> RegisterID {
        reclaimFreeRegisters()

        return newRegister(in: &context)
    }

    // The symbol table as a constant (addConstantValue of a cell): a new constant register each time, as a new cell is
    // never already in the constant map.
    mutating func addSymbolTableConstantValue(_ table: JSC.JSGenSymbolTable, in context: inout GeneratorContext) -> RegisterID {
        let index = Int(nextConstantOffset)
        _ = addConstantIndex(in: &context)
        _ = context.addSymbolTableConstant(table)
        return scratch.value.registers.constant(index, JSC.VirtualRegister(FirstConstantRegisterIndex + Int32(index)))
    }

    var requiredScopeRegister: RegisterID {
        guard let scopeRegister else { preconditionFailure("no scope register") }
        return scopeRegister
    }

    mutating func getVariablesUnderTDZ(in context: inout GeneratorContext) -> JSC.JSGenTDZLink {
        var parent = cachedParentTDZ
        if scratch.value.tdzStack.isEmpty {
            return parent
        }

        if scratch.value.tdzStack[scratch.value.tdzStack.count - 1].link.index != 0 {
            return scratch.value.tdzStack[scratch.value.tdzStack.count - 1].link
        }

        for index in scratch.value.tdzStack.indices {
            if scratch.value.tdzStack[index].link.index == 0 {
                // A set: the order its names are added in does not reach the output.
                for position in scratch.value.tdzStack[index].map.entries.indices
                where scratch.value.tdzStack[index].map.entries[position].value.level != .notNeeded {
                    let namePosition = Int(scratch.value.tdzStack[index].map.entries[position].value.namePosition)
                    context.identifierListAppend(scratch.value.tdzStack[index].names[namePosition].identifier)
                }
                scratch.value.tdzStack[index].link = context.takeIdentifierListAsTDZLink(parent)
            }
            parent = scratch.value.tdzStack[index].link
        }

        return parent
    }

    // A private name environment is a map: the order its names are added in does not reach the output. From the top
    // of the stack, each environment's names the result does not hold yet are added to it (an inner name hides an
    // outer one), in one call a level.
    mutating func getAvailablePrivateAccessNames(in context: inout GeneratorContext) -> JSC.JSGenPrivateNames? {
        let result = context.createPrivateNames(JSC.JSGenPrivateNames())
        var size = 0
        var stackIndex = scratch.value.privateNamesStack.count
        while stackIndex > 0 {
            stackIndex -= 1
            size += Int(context.privateNamesAddAbsent(result, scratch.value.privateNamesStack[stackIndex]))
        }
        if size == 0 {
            return nil
        }
        return result
    }

    mutating func initializeVarLexicalEnvironment(
        _ symbolTableConstantIndex: Int32,
        _ functionSymbolTable: JSC.JSGenSymbolTable,
        hasCapturedVariables: Bool,
        in context: inout GeneratorContext
    ) {
        if hasCapturedVariables {
            guard let lexicalEnvironmentRegister else { preconditionFailure("no lexical environment register") }
            OpCreateLexicalEnvironment.emit(
                into: &sink,
                context: &context,
                dst: lexicalEnvironmentRegister.virtualRegister,
                scope: requiredScopeRegister.virtualRegister,
                symbolTable: JSC.VirtualRegister(symbolTableConstantIndex),
                initialValue: addConstantValue(GeneratorContext.encodedUndefined(), in: &context).virtualRegister
            )

            move(scopeRegister, lexicalEnvironmentRegister, in: &context)

            pushLocalControlFlowScope()
        }
        let isWithScope = false
        pushLexicalScope(
            LexicalScopeStackEntry(
                symbolTable: functionSymbolTable,
                scope: lexicalEnvironmentRegister,
                isWithScope: isWithScope,
                symbolTableConstantIndex: symbolTableConstantIndex
            ),
            in: &context
        )
        varScopeLexicalScopeStackIndex = scratch.value.lexicalScopeStack.count - 1
    }

    mutating func initializeArrowFunctionContextScopeIfNeeded(
        _ functionSymbolTable: JSC.JSGenSymbolTable? = nil,
        canReuseLexicalEnvironment: Bool = false,
        in context: inout GeneratorContext
    ) {
        assert(arrowFunctionContextLexicalEnvironmentRegister == nil)

        if canReuseLexicalEnvironment, let lexicalEnvironmentRegister {
            precondition(!codeBlock.isArrowFunction)
            guard let functionSymbolTable else { preconditionFailure("a reused environment has a symbol table") }

            arrowFunctionContextLexicalEnvironmentRegister = lexicalEnvironmentRegister

            if isThisUsedInInnerArrowFunction() {
                let offset = context.takeNextScopeOffset(functionSymbolTable)
                context.symbolTableAdd(
                    functionSymbolTable,
                    name(.ThisPrivateName, in: &context),
                    JSC.SymbolTableEntry(JSC.VarOffset(offset), 0)
                )
            }

            if codeType == JSC.FunctionCode && isNewTargetUsedInInnerArrowFunction() {
                let offset = context.takeNextScopeOffset(functionSymbolTable)
                context.symbolTableAdd(
                    functionSymbolTable,
                    name(.NewTargetLocalPrivateName, in: &context),
                    JSC.SymbolTableEntry(JSC.VarOffset(offset), 0)
                )
            }

            if needsDerivedConstructorInArrowFunctionLexicalEnvironment() {
                let offset = context.takeNextScopeOffset(functionSymbolTable)
                context.symbolTableAdd(
                    functionSymbolTable,
                    name(.DerivedConstructorPrivateName, in: &context),
                    JSC.SymbolTableEntry(JSC.VarOffset(offset), 0)
                )
            }

            return
        }

        let environment = context.createEnvironment()
        let capturedLet: VariableEnvironmentEntryBits = [.isCaptured, .isLet]

        if isThisUsedInInnerArrowFunction() {
            context.environmentAdd(environment, name(.ThisPrivateName, in: &context), capturedLet.rawValue)
        }

        if codeType == JSC.FunctionCode && isNewTargetUsedInInnerArrowFunction() {
            context.environmentAdd(environment, name(.NewTargetLocalPrivateName, in: &context), capturedLet.rawValue)
        }

        if needsDerivedConstructorInArrowFunctionLexicalEnvironment() {
            context.environmentAdd(environment, name(.DerivedConstructorPrivateName, in: &context), capturedLet.rawValue)
        }

        if context.environmentSize(environment) > 0 {
            let size = scratch.value.lexicalScopeStack.count
            pushLexicalScopeInternal(
                VariableEnvironmentHandle(index: environment),
                .optimize,
                .isNotNested,
                .underTDZ,
                .letConstScope,
                .block,
                in: &context
            )

            assert(scratch.value.lexicalScopeStack.count == size + 1)

            arrowFunctionContextLexicalEnvironmentRegister =
                scratch.value.lexicalScopeStack[scratch.value.lexicalScopeStack.count - 1].scope
        }
    }

    func needsDerivedConstructorInArrowFunctionLexicalEnvironment() -> Bool {
        assert(codeBlock.isClassContext || !(isConstructor && constructorKind == .Extends))
        return codeBlock.isClassContext && isSuperUsedInInnerArrowFunction()
    }

    mutating func pushTDZVariables(
        _ entries: [(identifier: JSC.Identifier, bits: VariableEnvironmentEntryBits)],
        _ tdzCheckOptimization: TDZCheckOptimization,
        _ tdzRequirement: TDZRequirement,
        in context: inout GeneratorContext
    ) {
        if entries.isEmpty {
            return
        }

        let level: TDZNecessityLevel
        if tdzRequirement == .underTDZ {
            level = tdzCheckOptimization == .optimize ? .optimize : .doNotOptimize
        } else {
            level = .notNeeded
        }

        var map = scratch.value.spareTDZMaps.isEmpty ? TDZMap() : scratch.value.spareTDZMaps.removeLast()
        map.reserveCapacity(entries.count)
        for namePosition in entries.indices {
            let identifierKey = key(of: entries[namePosition].identifier, in: &context)
            let entryLevel: TDZNecessityLevel = entries[namePosition].bits.contains(.isFunction) ? .notNeeded : level
            // A name pushed twice keeps its first position: both positions hold the same uniqued string.
            switch map.probe(for: identifierKey) {
            case .found(let position):
                map.setLevel(entryLevel, at: position)
            case .absent(let slot):
                map.append(identifierKey, TDZMapEntry(namePosition: Int32(namePosition), level: entryLevel), at: slot)
            }
        }

        scratch.value.tdzStack.appendWithoutInlinedGrowth(
            TDZStackEntry(map: map, names: entries, link: JSC.JSGenTDZLink())
        )
    }
}
