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

// Object creation: arrays, functions, private brands, defined properties and template objects.

// MARK: Arrays with elements

extension BytecodeGenerator {
    // stops at first elision
    @discardableResult
    mutating func emitNewArray(
        _ dst: RegisterID,
        _ elements: ElementID?,
        length: UInt32,
        recommendedIndexingType: JSC.IndexingType,
        in context: inout GeneratorContext
    ) -> RegisterID {
        // op_new_array requires the initial values to be a sequential range of registers, so the range is its first
        // register and its count, and a literal makes no array of them.
        var first: RegisterID?
        var count = 0
        defer {
            if let first {
                for distance in 0..<count {
                    scratch.value.registers.releaseUse(scratch.value.registers.local(distance, after: first))
                }
            }
        }
        var length = length
        var node = elements
        while let current = node {
            if length == 0 {
                break
            }
            length -= 1
            let value = arena.value[current].value
            assert(!value.kind(in: arena.value.expressions).isSpreadExpression)
            let register = newRetainedTemporary(in: &context)
            if let first {
                assert(register == scratch.value.registers.local(count, after: first))
            } else {
                first = register
            }
            count += 1
            emitNode(register, value, in: &context)
            node = arena.value[current].next
        }
        assert(length == 0)
        OpNewArray.emit(
            into: &sink,
            context: &context,
            dst: dst.virtualRegister,
            argv: first?.virtualRegister ?? JSC.VirtualRegister(0),
            argc: UInt32(count),
            recommendedIndexingType: recommendedIndexingType
        )
        return dst
    }

    @discardableResult
    mutating func emitNewArrayByReversingArguments(
        _ dst: RegisterID,
        _ arguments: inout CallArguments,
        in context: inout GeneratorContext
    ) -> RegisterID {
        // The count includes `this`, so this never wraps.
        let length = arguments.argumentCountIncludingThis &- 1
        let temporary = newRetainedTemporary(in: &context)
        defer { scratch.value.registers.releaseUse(temporary) }
        for index in 0..<Int(length / 2) {
            let low = arguments.argumentRegister(index)
            let high = arguments.argumentRegister(Int(length) - 1 - index)
            move(temporary, low, in: &context)
            move(low, high, in: &context)
            move(high, temporary, in: &context)
        }
        OpNewArray.emit(
            into: &sink,
            context: &context,
            dst: dst.virtualRegister,
            argv: length != 0 ? arguments.argumentRegister(Int(length) - 1).virtualRegister : JSC.VirtualRegister(0),
            argc: length,
            recommendedIndexingType: JSC.ArrayWithUndecided
        )
        return dst
    }

    // FIXME: new_array_with_spread should use an array allocation profile and take a recommendedIndexingType
    @discardableResult
    mutating func emitNewArrayWithSpread(_ dst: RegisterID, _ elements: ElementID?, in context: inout GeneratorContext) -> RegisterID {
        var argv = scratch.value.registerLists.take()
        defer {
            for position in argv.indices {
                scratch.value.registers.releaseUse(argv[position])
            }
            scratch.value.registerLists.give(&argv)
        }
        let bitVectorIndex = emitSpreadElements(elements, argv: &argv, in: &context)
        OpNewArrayWithSpread.emit(
            into: &sink,
            context: &context,
            dst: dst.virtualRegister,
            argv: argv[0].virtualRegister,
            argc: UInt32(argv.count),
            bitVector: bitVectorIndex
        )
        return dst
    }
}

// MARK: Function creation

extension BytecodeGenerator {
    mutating func emitNewFunctionExpressionCommon(
        _ dst: RegisterID,
        _ metadata: FunctionMetadataHandle,
        in context: inout GeneratorContext
    ) {
        let function = makeFunction(metadata, in: &context)
        let index = context.addFunctionExpr(function)
        let scope = unwrap(scopeRegister).virtualRegister

        switch context.functionMetadataTraits(metadata.index).parseMode {
        case .GeneratorWrapperFunctionMode, .GeneratorWrapperMethodMode:
            OpNewGeneratorFuncExp.emit(into: &sink, context: &context, dst: dst.virtualRegister, scope: scope, functionDecl: index)
        case .AsyncFunctionMode, .AsyncMethodMode, .AsyncArrowFunctionMode:
            OpNewAsyncFuncExp.emit(into: &sink, context: &context, dst: dst.virtualRegister, scope: scope, functionDecl: index)
        case .AsyncGeneratorWrapperFunctionMode, .AsyncGeneratorWrapperMethodMode:
            OpNewAsyncGeneratorFuncExp.emit(into: &sink, context: &context, dst: dst.virtualRegister, scope: scope, functionDecl: index)
        default:
            OpNewFuncExp.emit(into: &sink, context: &context, dst: dst.virtualRegister, scope: scope, functionDecl: index)
        }
    }

    @discardableResult
    mutating func emitNewFunctionExpression(_ dst: RegisterID, _ node: ExprID, in context: inout GeneratorContext) -> RegisterID {
        guard case .funcExpr(let function) = arena.value[node].kind else {
            preconditionFailure("a function expression node")
        }
        emitNewFunctionExpressionCommon(dst, function.metadata, in: &context)
        return dst
    }

    @discardableResult
    mutating func emitNewArrowFunctionExpression(_ dst: RegisterID, _ node: ExprID, in context: inout GeneratorContext) -> RegisterID {
        guard case .arrowFuncExpr(let function) = arena.value[node].kind else {
            preconditionFailure("an arrow function node")
        }
        assert(
            [JSC.SourceParseMode.ArrowFunctionMode, .AsyncArrowFunctionMode]
                .contains(
                    context.functionMetadataTraits(function.metadata.index).parseMode
                )
        )
        emitNewFunctionExpressionCommon(dst, function.metadata, in: &context)
        return dst
    }

    @discardableResult
    mutating func emitNewMethodDefinition(_ dst: RegisterID, _ node: ExprID, in context: inout GeneratorContext) -> RegisterID {
        guard case .methodDefinition(let function) = arena.value[node].kind else {
            preconditionFailure("a method definition node")
        }
        assert(JSC.isMethodParseMode(context.functionMetadataTraits(function.metadata.index).parseMode))
        emitNewFunctionExpressionCommon(dst, function.metadata, in: &context)
        return dst
    }

    @discardableResult
    mutating func emitNewDefaultConstructor(
        _ dst: RegisterID,
        _ constructorKind: JSC.ConstructorKind,
        name: JSC.Identifier,
        ecmaName: JSC.Identifier,
        classSource: JSC.JSParseExtent,
        _ needsClassFieldInitializer: JSC.NeedsClassFieldInitializer,
        _ privateBrandRequirement: JSC.PrivateBrandRequirement,
        in context: inout GeneratorContext
    ) -> RegisterID {
        let executable = context.createDefaultConstructor(
            constructorKind,
            name,
            ecmaName,
            classSource,
            needsClassFieldInitializer,
            privateBrandRequirement
        )

        let index = context.addFunctionExpr(executable)

        let scope = unwrap(scopeRegister)
        OpNewFuncExp.emit(into: &sink, context: &context, dst: dst.virtualRegister, scope: scope.virtualRegister, functionDecl: index)
        return dst
    }

    @discardableResult
    mutating func emitNewClassFieldInitializerFunction(
        _ dst: RegisterID,
        _ classElementDefinitions: borrowing UniqueArray<ClassElementDefinition>,
        isDerived: Bool,
        in context: inout GeneratorContext
    ) -> RegisterID {
        let newDerivedContextType: JSC.DerivedContextType
        let superBinding: JSC.SuperBinding
        if !isDerived {
            newDerivedContextType = .None
            superBinding = .NotNeeded
        } else {
            newDerivedContextType = .DerivedMethodContext
            superBinding = .Needed
        }

        let variablesUnderTDZ = getVariablesUnderTDZ(in: &context)
        let parentPrivateNameEnvironment = getAvailablePrivateAccessNames(in: &context)

        for position in classElementDefinitions.indices {
            let definition = classElementDefinitions[position]
            context.classElementDefinitionAppend(
                definition.ident,
                definition.position,
                definition.initializerPosition != nil,
                definition.initializerPosition ?? JSC.JSTextPosition(),
                definition.kind.rawValue
            )
        }
        let initializer = context.createClassFieldInitializerFunction(
            isBuiltinFunction ? JSC.UnlinkedBuiltinFunction : JSC.UnlinkedNormalFunction,
            scriptMode,
            variablesUnderTDZ,
            parentPrivateNameEnvironment ?? JSC.JSGenPrivateNames(),
            newDerivedContextType,
            superBinding
        )

        let index = context.addFunctionExpr(initializer)
        let scope = unwrap(scopeRegister)
        OpNewFuncExp.emit(into: &sink, context: &context, dst: dst.virtualRegister, scope: scope.virtualRegister, functionDecl: index)
        return dst
    }

    @discardableResult
    mutating func emitNewFunction(_ dst: RegisterID, _ metadata: FunctionMetadataHandle, in context: inout GeneratorContext) -> RegisterID {
        let function = makeFunction(metadata, in: &context)
        let index = context.addFunctionDecl(function)
        let parseMode = context.functionMetadataTraits(metadata.index).parseMode
        let scope = unwrap(scopeRegister).virtualRegister
        if JSC.isGeneratorWrapperParseMode(parseMode) {
            OpNewGeneratorFunc.emit(into: &sink, context: &context, dst: dst.virtualRegister, scope: scope, functionDecl: index)
        } else if parseMode == .AsyncFunctionMode {
            OpNewAsyncFunc.emit(into: &sink, context: &context, dst: dst.virtualRegister, scope: scope, functionDecl: index)
        } else if JSC.isAsyncGeneratorWrapperParseMode(parseMode) {
            OpNewAsyncGeneratorFunc.emit(into: &sink, context: &context, dst: dst.virtualRegister, scope: scope, functionDecl: index)
        } else {
            OpNewFunc.emit(into: &sink, context: &context, dst: dst.virtualRegister, scope: scope, functionDecl: index)
        }
        return dst
    }

    mutating func shouldSetFunctionName(_ node: ExprID, in context: inout GeneratorContext) -> Bool {
        switch arena.value[node].kind {
        case .funcExpr(let function), .arrowFuncExpr(let function), .methodDefinition(let function):
            if !context.functionMetadataEcmaName(function.metadata.index).isNull() {
                return false
            }
        case .classExpr(let classID):
            let classExprNode = arena.value[classID]
            if !classExprNode.ecmaName.isNull {
                return false
            }
            let nameKey = key(.name, in: &context).address
            let hasStaticProperty = arena.value.hasStaticProperty(
                classExprNode,
                nameKey,
                identifierKey: { context.parseIdentifierKey($0).address }
            )
            if hasStaticProperty {
                return false
            }
        default:
            return false
        }

        return true
    }

    @discardableResult
    mutating func emitInstanceFieldInitializationIfNeeded(
        _ dst: RegisterID,
        constructor: RegisterID,
        divot: JSC.JSTextPosition,
        divotStart: JSC.JSTextPosition,
        divotEnd: JSC.JSTextPosition,
        in context: inout GeneratorContext
    ) -> RegisterID {
        if !(isConstructor || isDerivedConstructorContext) || needsClassFieldInitializer == .No {
            return dst
        }

        let initializer = emitDirectGetById(
            newTemporary(in: &context),
            base: constructor,
            property: context.commonIdentifier(.InstanceFieldInitializerPrivateName),
            in: &context
        )
        scratch.value.registers.retainUse(initializer)
        defer { scratch.value.registers.releaseUse(initializer) }
        var arguments = CallArguments(&self, nil, in: &context)
        emitMove(arguments.thisRegister, dst, in: &context)
        emitCallIgnoreResult(
            newTemporary(in: &context),
            initializer,
            .noExpectedFunction,
            &arguments,
            divot: divot,
            divotStart: divotStart,
            divotEnd: divotEnd,
            .no,
            in: &context
        )
        arguments.release(in: &self)

        return dst
    }
}

// MARK: Private brands

extension BytecodeGenerator {
    mutating func emitCreatePrivateBrand(
        divot: JSC.JSTextPosition,
        divotStart: JSC.JSTextPosition,
        divotEnd: JSC.JSTextPosition,
        in context: inout GeneratorContext
    ) {
        let createPrivateSymbol = moveLinkTimeConstant(nil, .createPrivateSymbol, in: &context)
        scratch.value.registers.retainUse(createPrivateSymbol)
        defer { scratch.value.registers.releaseUse(createPrivateSymbol) }

        var arguments = CallArguments(&self, nil, additionalArguments: 1, in: &context)
        emitLoad(arguments.thisRegister, GeneratorContext.encodedUndefined(), in: &context)
        // FIXME: The private brand's description argument is the constant true, not the empty string (the empty-string
        // cell resolved to emitLoad's boolean overload); the bytecode keeps it until that is fixed in both generators.
        emitLoad(arguments.argumentRegister(0), true, in: &context)
        let newSymbol = emitCall(
            finalDestination(nil, createPrivateSymbol, in: &context),
            createPrivateSymbol,
            .noExpectedFunction,
            &arguments,
            divot: divot,
            divotStart: divotStart,
            divotEnd: divotEnd,
            .no,
            in: &context
        )

        let privateBrandVar = variable(context.commonIdentifier(.PrivateBrandPrivateName), in: &context)

        emitPutToScope(scopeRegister, privateBrandVar, value: newSymbol, JSC.DoNotThrowIfNotFound, .ConstInitialization, in: &context)
        arguments.release(in: &self)
    }

    mutating func emitInstallPrivateBrand(_ target: RegisterID, in context: inout GeneratorContext) {
        let privateBrandVar = variable(context.commonIdentifier(.PrivateBrandPrivateName), in: &context)
        let privateBrandVarScope = emitResolveScope(nil, privateBrandVar, in: &context)
        if let privateBrandVarScope { scratch.value.registers.retainUse(privateBrandVarScope) }
        defer {
            if let privateBrandVarScope { scratch.value.registers.releaseUse(privateBrandVarScope) }
        }
        let isStatic = false
        let privateBrandSymbol = emitGetPrivateBrand(
            newTemporary(in: &context),
            scope: unwrap(privateBrandVarScope),
            isStatic: isStatic,
            in: &context
        )
        OpSetPrivateBrand.emit(into: &sink, context: &context, base: target.virtualRegister, brand: privateBrandSymbol.virtualRegister)
    }

    mutating func emitInstallPrivateClassBrand(_ target: RegisterID, in context: inout GeneratorContext) {
        let privateBrandVar = variable(context.commonIdentifier(.PrivateClassBrandPrivateName), in: &context)
        emitPutToScope(scopeRegister, privateBrandVar, value: target, JSC.DoNotThrowIfNotFound, .ConstInitialization, in: &context)
    }

    @discardableResult
    mutating func emitGetPrivateBrand(
        _ dst: RegisterID,
        scope: RegisterID,
        isStatic: Bool,
        in context: inout GeneratorContext
    ) -> RegisterID {
        let killed = kill(dst, in: &context)
        let brandName = context.commonIdentifier(isStatic ? .PrivateClassBrandPrivateName : .PrivateBrandPrivateName)
        let brandIndex = addConstant(brandName, in: &context)
        let getPutInfo = JSC.GetPutInfo(JSC.ThrowIfNotFound, JSC.ResolvedClosureVar, JSC.InitializationMode.NotInitialization, ecmaMode)
        let valueProfile = nextValueProfileIndex(in: &context)
        OpGetFromScope.emit(
            into: &sink,
            context: &context,
            dst: killed.virtualRegister,
            scope: scope.virtualRegister,
            var: brandIndex,
            getPutInfo: getPutInfo,
            localScopeDepth: 0,
            offset: isStatic ? GeneratorContext.privateClassBrandOffset() : GeneratorContext.privateBrandOffset(),
            valueProfile: valueProfile
        )
        return dst
    }

    @discardableResult
    mutating func emitHasPrivateBrand(
        _ dst: RegisterID,
        base: RegisterID,
        brand: RegisterID,
        isStatic: Bool,
        in context: inout GeneratorContext
    ) -> RegisterID {
        if isStatic {
            let isObjectLabel = newLabel()
            defer { sink.labels.releaseUse(isObjectLabel) }
            emitJumpIfTrue(emitIsObject(newTemporary(in: &context), base, in: &context), isObjectLabel, in: &context)
            emitThrowTypeError(.staticPrivateMethodOrAccessorOfNonObject, in: &context)
            emitLabel(isObjectLabel, in: &context)
            _ = emitEqualityOp(.stricteq, dst: dst, base, brand, in: &context)
        } else {
            OpHasPrivateBrand.emit(
                into: &sink,
                context: &context,
                dst: dst.virtualRegister,
                base: base.virtualRegister,
                brand: brand.virtualRegister
            )
        }
        return dst
    }

    mutating func emitCheckPrivateBrand(_ base: RegisterID, brand: RegisterID, isStatic: Bool, in context: inout GeneratorContext) {
        if isStatic {
            let brandCheckOkLabel = newLabel()
            defer { sink.labels.releaseUse(brandCheckOkLabel) }
            emitJumpIfTrue(
                emitEqualityOp(.stricteq, dst: newTemporary(in: &context), base, brand, in: &context),
                brandCheckOkLabel,
                in: &context
            )
            emitThrowTypeError(.staticPrivateMethodOrAccessor, in: &context)
            emitLabel(brandCheckOkLabel, in: &context)
            return
        }
        OpCheckPrivateBrand.emit(into: &sink, context: &context, base: base.virtualRegister, brand: brand.virtualRegister)
    }
}

// MARK: Define property and template objects

extension BytecodeGenerator {
    mutating func emitCallDefineProperty(
        _ newObject: RegisterID,
        propertyNameRegister: RegisterID,
        valueRegister: RegisterID?,
        getterRegister: RegisterID?,
        setterRegister: RegisterID?,
        options: UInt32,
        _ position: JSC.JSTextPosition,
        in context: inout GeneratorContext
    ) {
        var attributes = JSC.DefinePropertyAttributes()
        if options & PropertyDescriptorOption.propertyConfigurable.rawValue != 0 {
            attributes.setConfigurable(true)
        }

        if options & PropertyDescriptorOption.propertyWritable.rawValue != 0 {
            attributes.setWritable(true)
        } else if valueRegister != nil {
            attributes.setWritable(false)
        }

        if options & PropertyDescriptorOption.propertyEnumerable.rawValue != 0 {
            attributes.setEnumerable(true)
        }

        if valueRegister != nil {
            attributes.setValue()
        }
        if getterRegister != nil {
            attributes.setGet()
        }
        if setterRegister != nil {
            attributes.setSet()
        }

        assert(valueRegister == nil || (getterRegister == nil && setterRegister == nil))

        emitExpressionInfo(divot: position, divotStart: position, divotEnd: position, in: &context)

        if attributes.hasGet() || attributes.hasSet() {
            var throwTypeErrorFunction: RegisterID?
            if !attributes.hasGet() || !attributes.hasSet() {
                let function = moveLinkTimeConstant(nil, .throwTypeErrorFunction, in: &context)
                scratch.value.registers.retainUse(function)
                throwTypeErrorFunction = function
            }
            defer {
                if let throwTypeErrorFunction { scratch.value.registers.releaseUse(throwTypeErrorFunction) }
            }

            let getter = unwrap(attributes.hasGet() ? getterRegister : throwTypeErrorFunction)
            scratch.value.registers.retainUse(getter)
            defer { scratch.value.registers.releaseUse(getter) }

            let setter = unwrap(attributes.hasSet() ? setterRegister : throwTypeErrorFunction)
            scratch.value.registers.retainUse(setter)
            defer { scratch.value.registers.releaseUse(setter) }

            let attributesRegister = unwrap(
                emitLoad(nil, GeneratorContext.encodedNumber(attributes.rawRepresentation()), in: &context)
            )
            OpDefineAccessorProperty.emit(
                into: &sink,
                context: &context,
                base: newObject.virtualRegister,
                property: propertyNameRegister.virtualRegister,
                getter: getter.virtualRegister,
                setter: setter.virtualRegister,
                attributes: attributesRegister.virtualRegister
            )
        } else {
            let value = unwrap(valueRegister)
            let attributesRegister = unwrap(
                emitLoad(nil, GeneratorContext.encodedNumber(attributes.rawRepresentation()), in: &context)
            )
            OpDefineDataProperty.emit(
                into: &sink,
                context: &context,
                base: newObject.virtualRegister,
                property: propertyNameRegister.virtualRegister,
                value: value.virtualRegister,
                attributes: attributesRegister.virtualRegister
            )
        }
    }

    mutating func emitGetTemplateObject(_ dst: RegisterID?, _ node: ExprID, in context: inout GeneratorContext) -> RegisterID {
        guard case .taggedTemplate(let taggedTemplate) = arena.value[node].kind,
            case .templateLiteral(let templateLiteral) = arena.value[taggedTemplate.templateLiteral].kind
        else {
            preconditionFailure("a tagged template node")
        }

        var templateString: ExpressionListID? = templateLiteral.templateStrings
        while let current = templateString {
            guard case .templateString(let string) = arena.value[arena.value[current].value].kind else {
                preconditionFailure("a template literal's strings are template string nodes")
            }
            guard let raw = string.raw else {
                preconditionFailure("a template string has its raw string")
            }
            let rawString = identifier(raw, in: &context)
            if let cooked = string.cooked {
                context.templateStringAppend(rawString, true, identifier(cooked, in: &context))
            } else {
                context.templateStringAppend(rawString, false, JSC.Identifier())
            }
            templateString = arena.value[current].next
        }
        let constant = addTemplateObjectConstant(endOffset: arena.value[node].endOffset, in: &context)
        scratch.value.registers.retainUse(constant)
        defer { scratch.value.registers.releaseUse(constant) }
        guard let dst else {
            return constant
        }
        return unwrap(move(dst, constant, in: &context))
    }
}
