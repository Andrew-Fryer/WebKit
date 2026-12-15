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

// MARK: Scope resolution

extension BytecodeGenerator {
    func resolveType(in context: inout GeneratorContext) -> JSC.ResolveType {
        // By index, in place, as `variable` walks the stack.
        var index = scratch.value.lexicalScopeStack.count
        while index > 0 {
            index -= 1
            let entry = scratch.value.lexicalScopeStack[index]
            if entry.isWithScope {
                return JSC.Dynamic
            }
            if usesSloppyEval && context.symbolTableScopeType(entry.symbolTable) == .FunctionNameScope {
                // We never want to assign to a FunctionNameScope. Returning Dynamic here achieves this goal.
                // If we aren't in non-strict eval mode, then NodesCodeGen needs to take care not to emit
                // a put_to_scope with the destination being the function name scope variable.
                return JSC.Dynamic
            }
        }

        if usesSloppyEval {
            return JSC.GlobalPropertyWithVarInjectionChecks
        }
        return JSC.GlobalProperty
    }

    mutating func emitResolveScope(_ dst: RegisterID?, _ variable: Variable, in context: inout GeneratorContext) -> RegisterID? {
        switch variable.offset.kind() {
        case .Stack:
            return nil

        case .DirectArgument:
            return argumentsRegister

        case .Scope:
            // This always refers to the activation that *we* allocated, and not the current scope that code
            // lives in. Note that this will change once we have proper support for block scoping. Once that
            // changes, it will be correct for this code to return scopeRegister(). The only reason why we
            // don't do that already is that m_lexicalEnvironment is required by ConstDeclNode. ConstDeclNode
            // requires weird things because it is a shameful pile of nonsense, but block scoping would make
            // that code sensible and obviate the need for us to do bad things.
            var index = scratch.value.lexicalScopeStack.count
            while index > 0 {
                index -= 1
                let entry = scratch.value.lexicalScopeStack[index]
                // We should not resolve a variable to VarKind::Scope if a "with" scope lies in between the current
                // scope and the resolved scope.
                precondition(!entry.isWithScope)

                if context.symbolTableGet(entry.symbolTable, variable.key.contextKey).isNull() {
                    continue
                }

                guard let scope = entry.scope else {
                    preconditionFailure("a scope that holds the variable has a register")
                }
                return scope
            }

            preconditionFailure("a scope variable resolves to a scope on the stack")

        case .Invalid:
            // Indicates non-local resolution.

            let dst = tempDestination(dst, in: &context)
            let killed = kill(dst, in: &context)
            let scope = unwrap(scopeRegister)
            let variableIndex = addConstant(key: variable.key, in: &context)
            let type = resolveType(in: &context)
            OpResolveScope.emit(
                into: &sink,
                context: &context,
                dst: killed.virtualRegister,
                scope: scope.virtualRegister,
                var: variableIndex,
                resolveType: type,
                localScopeDepth: localScopeDepth
            )
            return dst

        @unknown default:
            preconditionFailure("an unknown VarKind")
        }
    }

    @discardableResult
    mutating func emitGetFromScope(
        _ dst: RegisterID,
        scope: RegisterID?,
        _ variable: Variable,
        _ resolveMode: JSC.ResolveMode,
        in context: inout GeneratorContext
    ) -> RegisterID {
        switch variable.offset.kind() {
        case .Stack:
            return unwrap(move(dst, unwrap(variable.local), in: &context))

        case .DirectArgument:
            let killed = kill(dst, in: &context)
            let scope = unwrap(scope)
            let valueProfile = nextValueProfileIndex(in: &context)
            OpGetFromArguments.emit(
                into: &sink,
                context: &context,
                dst: killed.virtualRegister,
                arguments: scope.virtualRegister,
                index: variable.offset.capturedArgumentsOffset().offset(),
                valueProfile: valueProfile
            )
            return dst

        case .Scope, .Invalid:
            let killed = kill(dst, in: &context)
            let scope = unwrap(scope)
            let variableIndex = addConstant(key: variable.key, in: &context)
            let isScope = variable.offset.isScope()
            let type = isScope ? JSC.ResolvedClosureVar : resolveType(in: &context)
            let getPutInfo = JSC.GetPutInfo(resolveMode, type, JSC.InitializationMode.NotInitialization, ecmaMode)
            let offset = isScope ? variable.offset.scopeOffset().offset() : 0
            let valueProfile = nextValueProfileIndex(in: &context)
            OpGetFromScope.emit(
                into: &sink,
                context: &context,
                dst: killed.virtualRegister,
                scope: scope.virtualRegister,
                var: variableIndex,
                getPutInfo: getPutInfo,
                localScopeDepth: localScopeDepth,
                offset: offset,
                valueProfile: valueProfile
            )
            return dst

        @unknown default:
            preconditionFailure("an unknown VarKind")
        }
    }

    @discardableResult
    mutating func emitPutToScope(
        _ scope: RegisterID?,
        _ variable: Variable,
        value: RegisterID,
        _ resolveMode: JSC.ResolveMode,
        _ initializationMode: JSC.InitializationMode,
        in context: inout GeneratorContext
    ) -> RegisterID {
        switch variable.offset.kind() {
        case .Stack:
            move(unwrap(variable.local), value, in: &context)
            return value

        case .DirectArgument:
            let scope = unwrap(scope)
            OpPutToArguments.emit(
                into: &sink,
                context: &context,
                arguments: scope.virtualRegister,
                index: variable.offset.capturedArgumentsOffset().offset(),
                value: value.virtualRegister
            )
            return value

        case .Scope, .Invalid:
            let getPutInfo: JSC.GetPutInfo
            let symbolTableOrScopeDepth: JSC.SymbolTableOrScopeDepth
            // The scope offset, or 0 when the variable is not in a scope.
            var offset: UInt32 = 0
            if variable.offset.isScope() {
                offset = variable.offset.scopeOffset().offset()
                getPutInfo = JSC.GetPutInfo(resolveMode, JSC.ResolvedClosureVar, initializationMode, ecmaMode)
                symbolTableOrScopeDepth = .symbolTable(JSC.VirtualRegister(variable.symbolTableConstantIndex))
            } else {
                let type = resolveType(in: &context)
                assert(type != JSC.ResolvedClosureVar)
                getPutInfo = JSC.GetPutInfo(resolveMode, type, initializationMode, ecmaMode)
                symbolTableOrScopeDepth = .scopeDepth(localScopeDepth)
            }
            let scope = unwrap(scope)
            let variableIndex = addConstant(key: variable.key, in: &context)
            OpPutToScope.emit(
                into: &sink,
                context: &context,
                scope: scope.virtualRegister,
                var: variableIndex,
                value: value.virtualRegister,
                getPutInfo: getPutInfo,
                symbolTableOrScopeDepth: symbolTableOrScopeDepth,
                offset: offset
            )
            return value

        @unknown default:
            preconditionFailure("an unknown VarKind")
        }
    }

    @discardableResult
    mutating func emitPutToScopeDynamic(
        _ scope: RegisterID,
        _ identifier: JSC.Identifier,
        value: RegisterID,
        _ resolveMode: JSC.ResolveMode,
        _ initializationMode: JSC.InitializationMode,
        in context: inout GeneratorContext
    ) -> RegisterID {
        let getPutInfo = JSC.GetPutInfo(resolveMode, JSC.Dynamic, initializationMode, ecmaMode)
        let scopeOffset: UInt32 = 0
        let identifierIndex = addConstant(identifier, in: &context)
        OpPutToScope.emit(
            into: &sink,
            context: &context,
            scope: scope.virtualRegister,
            var: identifierIndex,
            value: value.virtualRegister,
            getPutInfo: getPutInfo,
            symbolTableOrScopeDepth: .scopeDepth(localScopeDepth),
            offset: scopeOffset
        )
        return value
    }

    mutating func emitResolveScopeForHoistingFuncDeclInEval(
        _ dst: RegisterID?,
        _ property: JSC.Identifier,
        in context: inout GeneratorContext
    ) -> RegisterID {
        let result = finalDestination(dst, in: &context)
        scratch.value.registers.retainUse(result)
        defer { scratch.value.registers.releaseUse(result) }
        let scope = newRetainedTemporary(in: &context)
        defer { scratch.value.registers.releaseUse(scope) }
        if let topLevelScopeRegister {
            move(scope, topLevelScopeRegister, in: &context)
        } else {
            OpGetScope.emit(into: &sink, context: &context, dst: scope.virtualRegister)
        }
        let killed = kill(result, in: &context)
        let propertyIndex = addConstant(property, in: &context)
        OpResolveScopeForHoistingFuncDeclInEval.emit(
            into: &sink,
            context: &context,
            dst: killed.virtualRegister,
            scope: scope.virtualRegister,
            property: propertyIndex
        )
        return result
    }

    @discardableResult
    mutating func initializeVariable(_ variable: Variable, value: RegisterID, in context: inout GeneratorContext) -> RegisterID {
        precondition(variable.offset.kind() != .Invalid)
        let scope = emitResolveScope(nil, variable, in: &context)
        return emitPutToScope(scope, variable, value: value, JSC.ThrowIfNotFound, .NotInitialization, in: &context)
    }
}

// MARK: Arrow function lexical environment

extension BytecodeGenerator {
    mutating func emitLoadArrowFunctionLexicalEnvironment(_ identifier: JSC.Identifier, in context: inout GeneratorContext) -> RegisterID? {
        // FIXME: Assert that this is an arrow function, an arrow function context, a derived constructor, eval code or
        // a class field initializer once CodeBlockTraits carries isArrowFunctionContext; without it the assertion
        // would fire in an arrow function context.

        let variable = variable(identifier, .scoped, in: &context)
        return emitResolveScope(nil, variable, in: &context)
    }

    mutating func emitLoadThisFromArrowFunctionLexicalEnvironment(in context: inout GeneratorContext) {
        let thisPrivateName = context.commonIdentifier(.ThisPrivateName)
        let scope = emitLoadArrowFunctionLexicalEnvironment(thisPrivateName, in: &context)
        let variable = variable(thisPrivateName, .scoped, in: &context)
        emitGetFromScope(thisRegister, scope: scope, variable, JSC.DoNotThrowIfNotFound, in: &context)
    }

    mutating func emitLoadNewTargetFromArrowFunctionLexicalEnvironment(in context: inout GeneratorContext) -> RegisterID {
        let newTargetLocalPrivateName = context.commonIdentifier(.NewTargetLocalPrivateName)
        let newTargetVar = variable(newTargetLocalPrivateName, in: &context)

        let scope = emitLoadArrowFunctionLexicalEnvironment(newTargetLocalPrivateName, in: &context)
        return emitGetFromScope(newTarget, scope: scope, newTargetVar, JSC.ThrowIfNotFound, in: &context)
    }

    mutating func emitLoadDerivedConstructorFromArrowFunctionLexicalEnvironment(in context: inout GeneratorContext) -> RegisterID {
        let derivedConstructorPrivateName = context.commonIdentifier(.DerivedConstructorPrivateName)
        let protoScopeVar = variable(derivedConstructorPrivateName, in: &context)
        let dst = newTemporary(in: &context)
        let scope = emitLoadArrowFunctionLexicalEnvironment(derivedConstructorPrivateName, in: &context)
        return emitGetFromScope(dst, scope: scope, protoScopeVar, JSC.ThrowIfNotFound, in: &context)
    }

    mutating func emitLoadDerivedConstructor(in context: inout GeneratorContext) -> RegisterID {
        assert(constructorKind == .Extends || isDerivedConstructorContext)
        if constructorKind == .Extends {
            return calleeRegister
        }
        return emitLoadDerivedConstructorFromArrowFunctionLexicalEnvironment(in: &context)
    }

    @discardableResult
    mutating func ensureThis(in context: inout GeneratorContext) -> RegisterID {
        if constructorKind == .Extends || isDerivedConstructorContext {
            if (needsToUpdateArrowFunctionContext && isSuperCallUsedInInnerArrowFunction())
                || parseMode == .AsyncArrowFunctionBodyMode
            {
                emitLoadThisFromArrowFunctionLexicalEnvironment(in: &context)
            }

            emitTDZCheck(thisRegister, in: &context)
        }

        return thisRegister
    }

    mutating func emitPutNewTargetToArrowFunctionContextScope(in context: inout GeneratorContext) {
        if isNewTargetUsedInInnerArrowFunction() {
            assert(arrowFunctionContextLexicalEnvironmentRegister != nil)

            let newTargetVar = variable(context.commonIdentifier(.NewTargetLocalPrivateName), in: &context)
            emitPutToScope(
                arrowFunctionContextLexicalEnvironmentRegister,
                newTargetVar,
                value: newTarget,
                JSC.DoNotThrowIfNotFound,
                .Initialization,
                in: &context
            )
        }
    }

    mutating func emitPutDerivedConstructorToArrowFunctionContextScope(in context: inout GeneratorContext) {
        if needsDerivedConstructorInArrowFunctionLexicalEnvironment() {
            assert(arrowFunctionContextLexicalEnvironmentRegister != nil)

            let protoScope = variable(context.commonIdentifier(.DerivedConstructorPrivateName), in: &context)
            emitPutToScope(
                arrowFunctionContextLexicalEnvironmentRegister,
                protoScope,
                value: calleeRegister,
                JSC.DoNotThrowIfNotFound,
                .Initialization,
                in: &context
            )
        }
    }

    mutating func emitPutThisToArrowFunctionContextScope(in context: inout GeneratorContext) {
        if isThisUsedInInnerArrowFunction() || (scopeNode.usesSuperCall && codeType == JSC.EvalCode) {
            assert(isDerivedConstructorContext || arrowFunctionContextLexicalEnvironmentRegister != nil)

            let thisPrivateName = context.commonIdentifier(.ThisPrivateName)
            let thisVar = variable(thisPrivateName, .scoped, in: &context)
            let scope =
                isDerivedConstructorContext
                ? emitLoadArrowFunctionLexicalEnvironment(thisPrivateName, in: &context)
                : arrowFunctionContextLexicalEnvironmentRegister

            emitPutToScope(scope, thisVar, value: thisRegister, JSC.ThrowIfNotFound, .NotInitialization, in: &context)
        }
    }
}
