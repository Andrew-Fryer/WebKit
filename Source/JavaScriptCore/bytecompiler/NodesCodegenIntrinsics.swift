//  Copyright (C) 1999-2002 Harri Porten (porten@kde.org)
//  Copyright (C) 2001 Peter Kelly (pmk@post.com)
//  Copyright (C) 2003-2022 Apple Inc. All rights reserved.
//  Copyright (C) 2007 Cameron Zwarich (cwzwarich@uwaterloo.ca)
//  Copyright (C) 2007 Maks Orlovich
//  Copyright (C) 2007 Eric Seidel <eric@webkit.org>
// Copyright (C) 2012 Igalia, S.L.
//
//  This library is free software; you can redistribute it and/or
//  modify it under the terms of the GNU Library General Public
//  License as published by the Free Software Foundation; either
//  version 2 of the License, or (at your option) any later version.
//
//  This library is distributed in the hope that it will be useful,
//  but WITHOUT ANY WARRANTY; without even the implied warranty of
//  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
//  Library General Public License for more details.
//
//  You should have received a copy of the GNU Library General Public License
//  along with this library; see the file COPYING.LIB.  If not, write to
//  the Free Software Foundation, Inc., 51 Franklin Street, Fifth Floor,
//  Boston, MA 02110-1301, USA.

internal import JSCSwiftBoundary

// MARK: BytecodeIntrinsicNode

extension BytecodeGenerator {
    mutating func emitBytecode(_ node: BytecodeIntrinsicNode, _ dst: RegisterID?, in context: inout GeneratorContext) -> RegisterID? {
        if node.entry.type() == .Emitter {
            return emitIntrinsic(node, dst, in: &context)
        }
        if dst.isIgnoredResult {
            return nil
        }
        return moveLinkTimeConstant(dst, node.entry.linkTimeConstant(), in: &context)
    }

    private mutating func emitIntrinsic(
        _ node: BytecodeIntrinsicNode,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        let id = node.entry.intrinsicID()
        switch id {
        case .argumentIntrinsic:
            return emitIntrinsicArgument(node, dst, in: &context)
        case .argumentCountIntrinsic:
            return emitIntrinsicArgumentCount(node, dst, in: &context)
        case .arrayPushIntrinsic:
            return emitIntrinsicArrayPush(node, dst, in: &context)
        case .getByIdDirectIntrinsic:
            return emitIntrinsicGetByIdDirect(node, dst, isPrivate: false, in: &context)
        case .getByIdDirectPrivateIntrinsic:
            return emitIntrinsicGetByIdDirect(node, dst, isPrivate: true, in: &context)
        case .getByValWithThisIntrinsic:
            return emitIntrinsicGetByValWithThis(node, dst, in: &context)
        case .getPrototypeOfIntrinsic:
            return emitIntrinsicGetPrototypeOf(node, dst, in: &context)
        case .getGeneratorInternalFieldIntrinsic:
            return emitIntrinsicGetInternalField(node, dst, Self.generatorInternalField, in: &context)
        case .getIteratorHelperInternalFieldIntrinsic:
            return emitIntrinsicGetInternalField(node, dst, Self.iteratorHelperInternalField, in: &context)
        case .getAsyncDisposableStackInternalFieldIntrinsic:
            return emitIntrinsicGetInternalField(node, dst, Self.asyncDisposableStackInternalField, in: &context)
        case .getArrayIteratorInternalFieldIntrinsic:
            return emitIntrinsicGetInternalField(node, dst, Self.arrayIteratorInternalField, in: &context)
        case .getProxyInternalFieldIntrinsic:
            return emitIntrinsicGetInternalField(node, dst, Self.proxyInternalField, in: &context)
        case .getWrapForValidIteratorInternalFieldIntrinsic:
            return emitIntrinsicGetInternalField(node, dst, Self.wrapForValidIteratorInternalField, in: &context)
        case .getDisposableStackInternalFieldIntrinsic:
            return emitIntrinsicGetInternalField(node, dst, Self.disposableStackInternalField, in: &context)
        case .idWithProfileIntrinsic:
            return emitIntrinsicIdWithProfile(node, dst, in: &context)
        case .isAsyncDisposableStackIntrinsic:
            return emitIntrinsicIntoTemporary(node, dst, in: &context) { $0.emitIsAsyncDisposableStack($1, $2, in: &$3) }
        case .isObjectIntrinsic:
            return emitIntrinsicIntoTemporary(node, dst, in: &context) { $0.emitIsObject($1, $2, in: &$3) }
        case .isCallableIntrinsic:
            return emitIntrinsicIntoTemporary(node, dst, in: &context) { $0.emitIsCallable($1, $2, in: &$3) }
        case .isConstructorIntrinsic:
            return emitIntrinsicIntoTemporary(node, dst, in: &context) { $0.emitIsConstructor($1, $2, in: &$3) }
        case .isJSArrayIntrinsic:
            return emitIntrinsicIntoTemporary(node, dst, in: &context) { $0.emitIsJSArray($1, $2, in: &$3) }
        case .isProxyObjectIntrinsic:
            return emitIntrinsicIntoTemporary(node, dst, in: &context) { $0.emitIsProxyObject($1, $2, in: &$3) }
        case .isDerivedArrayIntrinsic:
            return emitIntrinsicIntoTemporary(node, dst, in: &context) { $0.emitIsDerivedArray($1, $2, in: &$3) }
        case .isGeneratorIntrinsic:
            return emitIntrinsicIntoTemporary(node, dst, in: &context) { $0.emitIsGenerator($1, $2, in: &$3) }
        case .isIteratorHelperIntrinsic:
            return emitIntrinsicIntoTemporary(node, dst, in: &context) { $0.emitIsIteratorHelper($1, $2, in: &$3) }
        case .isPromiseIntrinsic:
            return emitIntrinsicIntoTemporary(node, dst, in: &context) { $0.emitIsPromise($1, $2, in: &$3) }
        case .isRegExpObjectIntrinsic:
            return emitIntrinsicIntoTemporary(node, dst, in: &context) { $0.emitIsRegExpObject($1, $2, in: &$3) }
        case .isMapIntrinsic:
            return emitIntrinsicIntoTemporary(node, dst, in: &context) { $0.emitIsMap($1, $2, in: &$3) }
        case .isSetIntrinsic:
            return emitIntrinsicIntoTemporary(node, dst, in: &context) { $0.emitIsSet($1, $2, in: &$3) }
        case .isArrayIteratorIntrinsic:
            return emitIntrinsicIntoTemporary(node, dst, in: &context) { $0.emitIsArrayIterator($1, $2, in: &$3) }
        case .isUndefinedOrNullIntrinsic:
            return emitIntrinsicIntoTemporary(node, dst, in: &context) { $0.emitIsUndefinedOrNull($1, $2, in: &$3) }
        case .isWrapForValidIteratorIntrinsic:
            return emitIntrinsicIntoTemporary(node, dst, in: &context) { $0.emitIsWrapForValidIterator($1, $2, in: &$3) }
        case .isDisposableStackIntrinsic:
            return emitIntrinsicIntoTemporary(node, dst, in: &context) { $0.emitIsDisposableStack($1, $2, in: &$3) }
        case .throwTypeErrorIntrinsic:
            return emitIntrinsicThrow(node, dst, .TypeError, in: &context)
        case .throwRangeErrorIntrinsic:
            return emitIntrinsicThrow(node, dst, .RangeError, in: &context)
        case .throwOutOfMemoryErrorIntrinsic:
            return emitIntrinsicThrowOutOfMemoryError(node, dst, in: &context)
        case .putByIdDirectIntrinsic:
            return emitIntrinsicPutByIdDirect(node, dst, isPrivate: false, in: &context)
        case .putByIdDirectPrivateIntrinsic:
            return emitIntrinsicPutByIdDirect(node, dst, isPrivate: true, in: &context)
        case .putByValDirectIntrinsic:
            return emitIntrinsicPutByValDirect(node, dst, in: &context)
        case .putByValWithThisSloppyIntrinsic:
            emitIntrinsicPutByValWithThis(node, .sloppy(), in: &context)
            return dst
        case .putByValWithThisStrictIntrinsic:
            emitIntrinsicPutByValWithThis(node, .strict(), in: &context)
            return dst
        case .putGeneratorInternalFieldIntrinsic:
            return emitIntrinsicPutInternalField(node, dst, Self.generatorInternalField, in: &context)
        case .putAsyncDisposableStackInternalFieldIntrinsic:
            return emitIntrinsicPutInternalField(node, dst, Self.asyncDisposableStackInternalField, in: &context)
        case .putArrayIteratorInternalFieldIntrinsic:
            return emitIntrinsicPutInternalField(node, dst, Self.arrayIteratorInternalField, in: &context)
        case .putDisposableStackInternalFieldIntrinsic:
            return emitIntrinsicPutInternalField(node, dst, Self.disposableStackInternalField, in: &context)
        case .superSamplerBeginIntrinsic:
            return emitIntrinsicSuperSamplerBegin(node, dst, in: &context)
        case .superSamplerEndIntrinsic:
            return emitIntrinsicSuperSamplerEnd(node, dst, in: &context)
        case .toNumberIntrinsic:
            return emitIntrinsicIntoTemporary(node, dst, in: &context) { $0.emitToNumber($1, $2, in: &$3) }
        case .toStringIntrinsic:
            return emitIntrinsicIntoTemporary(node, dst, in: &context) { $0.emitToString($1, $2, in: &$3) }
        case .toPropertyKeyIntrinsic:
            return emitIntrinsicIntoTemporary(node, dst, in: &context) { $0.emitToPropertyKey($1, $2, in: &$3) }
        case .toObjectIntrinsic:
            return emitIntrinsicToObject(node, dst, in: &context)
        case .toThisIntrinsic:
            return emitIntrinsicToThis(node, dst, in: &context)
        case .mustValidateResultOfProxyGetAndSetTrapsIntrinsic:
            let flags = GeneratorContext.proxyGetAndSetTrapsValidationFlags()
            return emitIntrinsicIntoTemporary(node, dst, in: &context) { $0.emitHasStructureWithFlags($1, $2, flags: flags, in: &$3) }
        case .mustValidateResultOfProxyTrapsExceptGetAndSetIntrinsic:
            let flags = GeneratorContext.proxyTrapsExceptGetAndSetValidationFlags()
            return emitIntrinsicIntoTemporary(node, dst, in: &context) { $0.emitHasStructureWithFlags($1, $2, flags: flags, in: &$3) }
        case .newArrayWithSizeIntrinsic:
            return emitIntrinsicNewArrayWithSize(node, dst, in: &context)
        case .newArrayWithSpeciesIntrinsic:
            return emitIntrinsicNewArrayWithSpecies(node, dst, in: &context)
        case .newPromiseIntrinsic:
            return emitIntrinsicNewPromise(node, dst, in: &context)
        case .iteratorGenericCloseIntrinsic:
            return emitIntrinsicIteratorGenericClose(node, dst, in: &context)
        case .iteratorGenericNextIntrinsic:
            return emitIntrinsicIteratorGenericNext(node, dst, in: &context)
        case .ifAbruptCloseIteratorIntrinsic:
            return emitIntrinsicIfAbruptCloseIterator(node, dst, in: &context)
        case .createPromiseIntrinsic:
            return emitIntrinsicCreatePromise(node, dst, in: &context)
        case .undefinedIntrinsic, .InfinityIntrinsic, .iterationKindKeyIntrinsic, .iterationKindValueIntrinsic,
            .iterationKindEntriesIntrinsic, .MAX_ARRAY_INDEXIntrinsic, .MAX_STRING_LENGTHIntrinsic, .MAX_SAFE_INTEGERIntrinsic,
            .ModuleFetchIntrinsic, .ModuleTranslateIntrinsic, .ModuleInstantiateIntrinsic, .ModuleSatisfyIntrinsic,
            .ModuleLinkIntrinsic, .ModuleReadyIntrinsic, .proxyFieldTargetIntrinsic, .proxyFieldHandlerIntrinsic,
            .generatorFieldStateIntrinsic, .generatorFieldNextIntrinsic, .generatorFieldThisIntrinsic,
            .generatorFieldFrameIntrinsic, .GeneratorResumeModeNormalIntrinsic, .GeneratorResumeModeThrowIntrinsic,
            .GeneratorResumeModeReturnIntrinsic, .GeneratorStateCompletedIntrinsic, .GeneratorStateExecutingIntrinsic,
            .GeneratorStateInitIntrinsic, .iteratorHelperFieldGeneratorIntrinsic, .iteratorHelperFieldUnderlyingIteratorIntrinsic,
            .arrayIteratorFieldIndexIntrinsic, .arrayIteratorFieldIteratedObjectIntrinsic, .arrayIteratorFieldKindIntrinsic,
            .wrapForValidIteratorFieldIteratedIteratorIntrinsic, .wrapForValidIteratorFieldIteratedNextMethodIntrinsic,
            .disposableStackFieldStateIntrinsic, .disposableStackFieldCapabilityIntrinsic, .DisposableStackStatePendingIntrinsic,
            .DisposableStackStateDisposedIntrinsic, .asyncDisposableStackFieldStateIntrinsic,
            .asyncDisposableStackFieldCapabilityIntrinsic, .AsyncDisposableStackStatePendingIntrinsic,
            .AsyncDisposableStackStateDisposedIntrinsic, .InternalMicrotaskAsyncFromSyncIteratorContinueIntrinsic,
            .InternalMicrotaskAsyncFromSyncIteratorDoneIntrinsic, .orderedHashTableSentinelIntrinsic:
            return emitIntrinsicConstant(node, id, dst, in: &context)
        }
    }
}

// MARK: Arguments and operands

extension BytecodeGenerator {
    private func intrinsicArgument(_ listNode: ExprID) -> ArgumentListNode {
        guard case .argumentList(let argument) = arena.value[listNode].kind else {
            preconditionFailure("an intrinsic's argument is an argument list node")
        }
        return argument
    }

    // An intrinsic's required argument; a missing one traps.
    private func requireIntrinsicArgument(_ listNode: ExprID?) -> ExprID {
        guard let listNode else {
            preconditionFailure("an intrinsic called with too few arguments")
        }
        return listNode
    }

    private func firstIntrinsicArgument(_ node: BytecodeIntrinsicNode) -> ExprID {
        requireIntrinsicArgument(node.args?.listNode)
    }

    private func nextIntrinsicArgument(_ listNode: ExprID) -> ExprID {
        requireIntrinsicArgument(intrinsicArgument(listNode).next)
    }

    private func isLastIntrinsicArgument(_ listNode: ExprID) -> Bool {
        intrinsicArgument(listNode).next == nil
    }

    private func hasNoIntrinsicArguments(_ node: BytecodeIntrinsicNode) -> Bool {
        node.args?.listNode == nil
    }

    // An argument that must be a string literal; another kind traps.
    private func intrinsicStringArgument(_ listNode: ExprID, in context: inout GeneratorContext) -> JSC.Identifier {
        guard case .string(let value) = arena.value[intrinsicArgument(listNode).expr].kind else {
            preconditionFailure("an intrinsic argument that must be a string literal")
        }
        return identifier(value, in: &context)
    }

    // A register an operand needs; a missing one traps.
    private func requireIntrinsicOperand(_ register: RegisterID?) -> RegisterID {
        guard let register else {
            preconditionFailure("a required register is missing")
        }
        return register
    }

    private mutating func refIntrinsicOperand(_ register: RegisterID?) {
        if let register {
            scratch.value.registers.retainUse(register)
        }
    }

    private mutating func derefIntrinsicOperand(_ register: RegisterID?) {
        if let register {
            scratch.value.registers.releaseUse(register)
        }
    }
}

// MARK: Property access

extension BytecodeGenerator {
    private mutating func emitIntrinsicGetByIdDirect(
        _ node: BytecodeIntrinsicNode,
        _ dst: RegisterID?,
        isPrivate: Bool,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        var argument = firstIntrinsicArgument(node)
        let base = emitNode(argument, in: &context)
        refIntrinsicOperand(base)
        defer { derefIntrinsicOperand(base) }
        argument = nextIntrinsicArgument(argument)
        var property = intrinsicStringArgument(argument, in: &context)
        if isPrivate {
            property = context.privateNameIdentifier(property)
            assert(!property.isEmpty())
        }
        assert(isLastIntrinsicArgument(argument))
        return emitDirectGetById(finalDestination(dst, in: &context), base: requireIntrinsicOperand(base), property: property, in: &context)
    }

    private mutating func emitIntrinsicGetByValWithThis(
        _ node: BytecodeIntrinsicNode,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        var argument = firstIntrinsicArgument(node)
        let base = emitNode(argument, in: &context)
        refIntrinsicOperand(base)
        defer { derefIntrinsicOperand(base) }
        argument = nextIntrinsicArgument(argument)
        let thisValue = emitNode(argument, in: &context)
        refIntrinsicOperand(thisValue)
        defer { derefIntrinsicOperand(thisValue) }
        argument = nextIntrinsicArgument(argument)
        let property = emitNodeForProperty(argument, in: &context)
        refIntrinsicOperand(property)
        defer { derefIntrinsicOperand(property) }

        assert(isLastIntrinsicArgument(argument))

        return emitGetByVal(
            finalDestination(dst, in: &context),
            base: requireIntrinsicOperand(base),
            thisValue: requireIntrinsicOperand(thisValue),
            property: requireIntrinsicOperand(property),
            in: &context
        )
    }

    private mutating func emitIntrinsicPutByValWithThis(
        _ node: BytecodeIntrinsicNode,
        _ ecmaMode: JSC.ECMAMode,
        in context: inout GeneratorContext
    ) {
        var argument = firstIntrinsicArgument(node)
        let base = emitNode(argument, in: &context)
        refIntrinsicOperand(base)
        defer { derefIntrinsicOperand(base) }
        argument = nextIntrinsicArgument(argument)
        let thisValue = emitNode(argument, in: &context)
        refIntrinsicOperand(thisValue)
        defer { derefIntrinsicOperand(thisValue) }
        argument = nextIntrinsicArgument(argument)
        let property = emitNodeForProperty(argument, in: &context)
        refIntrinsicOperand(property)
        defer { derefIntrinsicOperand(property) }
        argument = nextIntrinsicArgument(argument)
        let value = emitNodeForProperty(argument, in: &context)
        refIntrinsicOperand(value)
        defer { derefIntrinsicOperand(value) }

        assert(isLastIntrinsicArgument(argument))

        emitPutByValWithECMAMode(
            requireIntrinsicOperand(base),
            thisValue: requireIntrinsicOperand(thisValue),
            property: requireIntrinsicOperand(property),
            value: requireIntrinsicOperand(value),
            ecmaMode,
            in: &context
        )
    }

    private mutating func emitIntrinsicGetPrototypeOf(
        _ node: BytecodeIntrinsicNode,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        let argument = firstIntrinsicArgument(node)
        let value = emitNode(argument, in: &context)
        refIntrinsicOperand(value)
        defer { derefIntrinsicOperand(value) }
        assert(isLastIntrinsicArgument(argument))
        return emitGetPrototypeOf(finalDestination(dst, in: &context), value: requireIntrinsicOperand(value), in: &context)
    }

    private mutating func emitIntrinsicArrayPush(
        _ node: BytecodeIntrinsicNode,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        var argument = firstIntrinsicArgument(node)
        let base = emitNode(argument, in: &context)
        refIntrinsicOperand(base)
        defer { derefIntrinsicOperand(base) }
        argument = nextIntrinsicArgument(argument)
        let value = emitNode(argument, in: &context)
        refIntrinsicOperand(value)
        defer { derefIntrinsicOperand(value) }

        assert(isLastIntrinsicArgument(argument))

        let length = emitGetLength(newTemporary(in: &context), base: requireIntrinsicOperand(base), in: &context)
        scratch.value.registers.retainUse(length)
        defer { scratch.value.registers.releaseUse(length) }
        let stored = emitDirectPutByVal(
            requireIntrinsicOperand(base),
            property: length,
            value: requireIntrinsicOperand(value),
            in: &context
        )
        return move(dst, stored, in: &context)
    }

    private mutating func emitIntrinsicPutByIdDirect(
        _ node: BytecodeIntrinsicNode,
        _ dst: RegisterID?,
        isPrivate: Bool,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        var argument = firstIntrinsicArgument(node)
        let base = emitNode(argument, in: &context)
        refIntrinsicOperand(base)
        defer { derefIntrinsicOperand(base) }
        argument = nextIntrinsicArgument(argument)
        var property = intrinsicStringArgument(argument, in: &context)
        if isPrivate {
            property = context.privateNameIdentifier(property)
            assert(!property.isEmpty())
        }
        argument = nextIntrinsicArgument(argument)
        let value = emitNode(argument, in: &context)
        refIntrinsicOperand(value)
        defer { derefIntrinsicOperand(value) }

        assert(isLastIntrinsicArgument(argument))

        let stored = emitDirectPutById(
            requireIntrinsicOperand(base),
            property: property,
            value: requireIntrinsicOperand(value),
            in: &context
        )
        return move(dst, stored, in: &context)
    }

    private mutating func emitIntrinsicPutByValDirect(
        _ node: BytecodeIntrinsicNode,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        var argument = firstIntrinsicArgument(node)
        let base = emitNode(argument, in: &context)
        refIntrinsicOperand(base)
        defer { derefIntrinsicOperand(base) }
        argument = nextIntrinsicArgument(argument)
        let index = emitNodeForProperty(argument, in: &context)
        refIntrinsicOperand(index)
        defer { derefIntrinsicOperand(index) }
        argument = nextIntrinsicArgument(argument)
        let value = emitNode(argument, in: &context)
        refIntrinsicOperand(value)
        defer { derefIntrinsicOperand(value) }

        assert(isLastIntrinsicArgument(argument))

        let stored = emitDirectPutByVal(
            requireIntrinsicOperand(base),
            property: requireIntrinsicOperand(index),
            value: requireIntrinsicOperand(value),
            in: &context
        )
        return move(dst, stored, in: &context)
    }
}

// MARK: Internal fields

extension BytecodeGenerator {
    private static func generatorInternalField(_ id: JSC.BytecodeIntrinsicID) -> JSC.JSGenInternalField {
        switch id {
        case .generatorFieldStateIntrinsic: .GeneratorState
        case .generatorFieldNextIntrinsic: .GeneratorNext
        case .generatorFieldThisIntrinsic: .GeneratorThis
        case .generatorFieldFrameIntrinsic: .GeneratorFrame
        default: preconditionFailure("not a generator field")
        }
    }

    private static func iteratorHelperInternalField(_ id: JSC.BytecodeIntrinsicID) -> JSC.JSGenInternalField {
        switch id {
        case .iteratorHelperFieldGeneratorIntrinsic: .IteratorHelperGenerator
        case .iteratorHelperFieldUnderlyingIteratorIntrinsic: .IteratorHelperUnderlyingIterator
        default: preconditionFailure("not an iterator helper field")
        }
    }

    private static func arrayIteratorInternalField(_ id: JSC.BytecodeIntrinsicID) -> JSC.JSGenInternalField {
        switch id {
        case .arrayIteratorFieldIndexIntrinsic: .ArrayIteratorIndex
        case .arrayIteratorFieldIteratedObjectIntrinsic: .ArrayIteratorIteratedObject
        case .arrayIteratorFieldKindIntrinsic: .ArrayIteratorKind
        default: preconditionFailure("not an array iterator field")
        }
    }

    private static func proxyInternalField(_ id: JSC.BytecodeIntrinsicID) -> JSC.JSGenInternalField {
        switch id {
        case .proxyFieldTargetIntrinsic: .ProxyTarget
        case .proxyFieldHandlerIntrinsic: .ProxyHandler
        default: preconditionFailure("not a proxy field")
        }
    }

    private static func wrapForValidIteratorInternalField(_ id: JSC.BytecodeIntrinsicID) -> JSC.JSGenInternalField {
        switch id {
        case .wrapForValidIteratorFieldIteratedIteratorIntrinsic: .WrapForValidIteratorIteratedIterator
        case .wrapForValidIteratorFieldIteratedNextMethodIntrinsic: .WrapForValidIteratorIteratedNextMethod
        default: preconditionFailure("not a wrap-for-valid-iterator field")
        }
    }

    private static func disposableStackInternalField(_ id: JSC.BytecodeIntrinsicID) -> JSC.JSGenInternalField {
        switch id {
        case .disposableStackFieldStateIntrinsic: .DisposableStackState
        case .disposableStackFieldCapabilityIntrinsic: .DisposableStackCapability
        default: preconditionFailure("not a disposable stack field")
        }
    }

    private static func asyncDisposableStackInternalField(_ id: JSC.BytecodeIntrinsicID) -> JSC.JSGenInternalField {
        switch id {
        case .asyncDisposableStackFieldStateIntrinsic: .AsyncDisposableStackState
        case .asyncDisposableStackFieldCapabilityIntrinsic: .AsyncDisposableStackCapability
        default: preconditionFailure("not an async disposable stack field")
        }
    }

    private mutating func intrinsicInternalFieldIndex(
        _ listNode: ExprID,
        _ field: (JSC.BytecodeIntrinsicID) -> JSC.JSGenInternalField,
        in context: inout GeneratorContext
    ) -> UInt32 {
        guard case .bytecodeIntrinsic(let fieldNode) = arena.value[intrinsicArgument(listNode).expr].kind else {
            preconditionFailure("an internal field argument that is not an intrinsic")
        }
        assert(fieldNode.entry.type() == .Emitter)
        return context.internalFieldIndex(field(fieldNode.entry.intrinsicID()))
    }

    private mutating func emitIntrinsicGetInternalField(
        _ node: BytecodeIntrinsicNode,
        _ dst: RegisterID?,
        _ field: (JSC.BytecodeIntrinsicID) -> JSC.JSGenInternalField,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        var argument = firstIntrinsicArgument(node)
        let base = emitNode(argument, in: &context)
        refIntrinsicOperand(base)
        defer { derefIntrinsicOperand(base) }
        argument = nextIntrinsicArgument(argument)
        let index = intrinsicInternalFieldIndex(argument, field, in: &context)
        assert(isLastIntrinsicArgument(argument))

        return emitGetInternalField(finalDestination(dst, in: &context), base: requireIntrinsicOperand(base), index: index, in: &context)
    }

    private mutating func emitIntrinsicPutInternalField(
        _ node: BytecodeIntrinsicNode,
        _ dst: RegisterID?,
        _ field: (JSC.BytecodeIntrinsicID) -> JSC.JSGenInternalField,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        var argument = firstIntrinsicArgument(node)
        let base = emitNode(argument, in: &context)
        refIntrinsicOperand(base)
        defer { derefIntrinsicOperand(base) }
        argument = nextIntrinsicArgument(argument)
        let index = intrinsicInternalFieldIndex(argument, field, in: &context)
        argument = nextIntrinsicArgument(argument)
        let value = emitNode(argument, in: &context)
        refIntrinsicOperand(value)
        defer { derefIntrinsicOperand(value) }

        assert(isLastIntrinsicArgument(argument))

        let stored = emitPutInternalField(requireIntrinsicOperand(base), index: index, value: requireIntrinsicOperand(value), in: &context)
        return move(dst, stored, in: &context)
    }
}

// MARK: Arguments, errors and the sampler

extension BytecodeGenerator {
    private mutating func emitIntrinsicArgument(
        _ node: BytecodeIntrinsicNode,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        let argument = firstIntrinsicArgument(node)
        guard case .number(let number) = arena.value[intrinsicArgument(argument).expr].kind else {
            preconditionFailure("an argument index that is not a number literal")
        }
        // An index out of the Int32 range traps.
        let index = Int32(number.value)
        assert(number.value == Double(index))
        assert(index >= 0)
        assert(isLastIntrinsicArgument(argument))

        // The body functions of generator and async have different mechanism for arguments.
        assert(parseMode != .GeneratorBodyMode)
        assert(!JSC.isAsyncFunctionBodyParseMode(parseMode))

        return emitGetArgument(finalDestination(dst, in: &context), index: index, in: &context)
    }

    private mutating func emitIntrinsicArgumentCount(
        _ node: BytecodeIntrinsicNode,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        assert(hasNoIntrinsicArguments(node))

        return emitArgumentCount(finalDestination(dst, in: &context), in: &context)
    }

    private mutating func emitIntrinsicSuperSamplerBegin(
        _ node: BytecodeIntrinsicNode,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        assert(hasNoIntrinsicArguments(node))
        emitLoad(dst, GeneratorContext.encodedUndefined(), in: &context)
        emitSuperSamplerBegin(in: &context)

        return dst
    }

    private mutating func emitIntrinsicSuperSamplerEnd(
        _ node: BytecodeIntrinsicNode,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        assert(hasNoIntrinsicArguments(node))
        emitSuperSamplerEnd(in: &context)
        emitLoad(dst, GeneratorContext.encodedUndefined(), in: &context)

        return dst
    }

    private mutating func emitIntrinsicThrow(
        _ node: BytecodeIntrinsicNode,
        _ dst: RegisterID?,
        _ errorType: JSC.ErrorTypeWithExtension,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        let argument = firstIntrinsicArgument(node)
        assert(isLastIntrinsicArgument(argument))
        if intrinsicArgument(argument).expr.kind(in: arena.value.expressions).isString {
            let message = intrinsicStringArgument(argument, in: &context)
            if errorType == .TypeError {
                emitThrowTypeError(message: message, in: &context)
            } else {
                emitThrowRangeError(message: message, in: &context)
            }
        } else {
            let message = emitNode(argument, in: &context)
            refIntrinsicOperand(message)
            defer { derefIntrinsicOperand(message) }
            emitThrowStaticError(errorType, requireIntrinsicOperand(message), in: &context)
        }
        return dst
    }

    private mutating func emitIntrinsicThrowOutOfMemoryError(
        _ node: BytecodeIntrinsicNode,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        assert(hasNoIntrinsicArguments(node))

        emitThrowOutOfMemoryError(in: &context)
        return dst
    }
}

// MARK: Conversions, type checks and allocation

extension BytecodeGenerator {
    private mutating func emitIntrinsicIntoTemporary(
        _ node: BytecodeIntrinsicNode,
        _ dst: RegisterID?,
        in context: inout GeneratorContext,
        _ emit: (inout BytecodeGenerator, RegisterID, RegisterID, inout GeneratorContext) -> RegisterID
    ) -> RegisterID? {
        let argument = firstIntrinsicArgument(node)
        let src = emitNode(argument, in: &context)
        refIntrinsicOperand(src)
        defer { derefIntrinsicOperand(src) }
        assert(isLastIntrinsicArgument(argument))

        let temporary = tempDestination(dst, in: &context)
        let result = emit(&self, temporary, requireIntrinsicOperand(src), &context)
        return move(dst, result, in: &context)
    }

    private mutating func emitIntrinsicToObject(
        _ node: BytecodeIntrinsicNode,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        let argument = firstIntrinsicArgument(node)
        let src = emitNode(argument, in: &context)
        refIntrinsicOperand(src)
        defer { derefIntrinsicOperand(src) }
        let messageArgument = intrinsicArgument(argument).next

        let temporary = tempDestination(dst, in: &context)
        scratch.value.registers.retainUse(temporary)
        defer { scratch.value.registers.releaseUse(temporary) }
        let message: JSC.Identifier
        if let messageArgument {
            message = intrinsicStringArgument(messageArgument, in: &context)
            assert(isLastIntrinsicArgument(messageArgument))
        } else {
            message = context.commonIdentifier(.EmptyIdentifier)
        }
        let object = emitToObject(temporary, requireIntrinsicOperand(src), message: message, in: &context)
        return move(dst, object, in: &context)
    }

    private mutating func emitIntrinsicToThis(
        _ node: BytecodeIntrinsicNode,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        let argument = firstIntrinsicArgument(node)
        let src = emitNode(argument, in: &context)
        refIntrinsicOperand(src)
        defer { derefIntrinsicOperand(src) }
        assert(isLastIntrinsicArgument(argument))

        return move(dst, emitToThis(requireIntrinsicOperand(src), in: &context), in: &context)
    }

    private mutating func emitIntrinsicIdWithProfile(
        _ node: BytecodeIntrinsicNode,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        var argument = firstIntrinsicArgument(node)
        let idValue = newRetainedTemporary(in: &context)
        defer { scratch.value.registers.releaseUse(idValue) }
        emitNode(idValue, argument, in: &context)
        var speculation: JSC.SpeculatedType = 0
        while let next = intrinsicArgument(argument).next {
            argument = next
            speculation |= context.speculationFromString(intrinsicStringArgument(argument, in: &context))
        }

        return move(dst, emitIdWithProfile(idValue, profile: speculation, in: &context), in: &context)
    }

    private mutating func emitIntrinsicNewArrayWithSize(
        _ node: BytecodeIntrinsicNode,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        let argument = firstIntrinsicArgument(node)
        let size = emitNode(argument, in: &context)
        refIntrinsicOperand(size)
        defer { derefIntrinsicOperand(size) }
        assert(isLastIntrinsicArgument(argument))

        let destination = finalDestination(dst, in: &context)
        scratch.value.registers.retainUse(destination)
        defer { scratch.value.registers.releaseUse(destination) }
        _ = emitNewArrayWithSize(destination, length: requireIntrinsicOperand(size), in: &context)
        return destination
    }

    private mutating func emitIntrinsicNewArrayWithSpecies(
        _ node: BytecodeIntrinsicNode,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        var argument = firstIntrinsicArgument(node)
        let size = emitNode(argument, in: &context)
        refIntrinsicOperand(size)
        defer { derefIntrinsicOperand(size) }
        argument = nextIntrinsicArgument(argument)
        let array = emitNode(argument, in: &context)
        refIntrinsicOperand(array)
        defer { derefIntrinsicOperand(array) }
        assert(isLastIntrinsicArgument(argument))

        let destination = finalDestination(dst, in: &context)
        scratch.value.registers.retainUse(destination)
        defer { scratch.value.registers.releaseUse(destination) }
        _ = emitNewArrayWithSpecies(destination, length: requireIntrinsicOperand(size), array: requireIntrinsicOperand(array), in: &context)
        return destination
    }

    private mutating func emitIntrinsicCreatePromise(
        _ node: BytecodeIntrinsicNode,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        let argument = firstIntrinsicArgument(node)
        let newTarget = emitNode(argument, in: &context)
        refIntrinsicOperand(newTarget)
        defer { derefIntrinsicOperand(newTarget) }
        assert(isLastIntrinsicArgument(argument))

        return emitCreatePromise(finalDestination(dst, in: &context), newTarget: requireIntrinsicOperand(newTarget), in: &context)
    }

    private mutating func emitIntrinsicNewPromise(
        _ node: BytecodeIntrinsicNode,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        assert(hasNoIntrinsicArguments(node))
        let destination = finalDestination(dst, in: &context)
        scratch.value.registers.retainUse(destination)
        defer { scratch.value.registers.releaseUse(destination) }
        _ = emitNewPromise(destination, in: &context)
        return destination
    }
}

// MARK: Iterators

extension BytecodeGenerator {
    private mutating func emitIntrinsicIteratorGenericClose(
        _ node: BytecodeIntrinsicNode,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        let argument = firstIntrinsicArgument(node)
        let iterator = emitNode(argument, in: &context)
        refIntrinsicOperand(iterator)
        defer { derefIntrinsicOperand(iterator) }
        assert(isLastIntrinsicArgument(argument))

        emitIteratorGenericClose(requireIntrinsicOperand(iterator), node.exceptionData, in: &context)
        return dst
    }

    private mutating func emitIntrinsicIteratorGenericNext(
        _ node: BytecodeIntrinsicNode,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        var argument = firstIntrinsicArgument(node)
        let nextMethod = emitNode(argument, in: &context)
        refIntrinsicOperand(nextMethod)
        defer { derefIntrinsicOperand(nextMethod) }
        argument = nextIntrinsicArgument(argument)
        let iterator = emitNode(argument, in: &context)
        refIntrinsicOperand(iterator)
        defer { derefIntrinsicOperand(iterator) }
        assert(isLastIntrinsicArgument(argument))

        return emitIteratorGenericNext(
            finalDestination(dst, in: &context),
            nextMethod: requireIntrinsicOperand(nextMethod),
            iterator: requireIntrinsicOperand(iterator),
            node.exceptionData,
            in: &context
        )
    }

    private mutating func emitIntrinsicIfAbruptCloseIterator(
        _ node: BytecodeIntrinsicNode,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        var argument = firstIntrinsicArgument(node)
        let iterator = emitNode(argument, in: &context)
        refIntrinsicOperand(iterator)
        defer { derefIntrinsicOperand(iterator) }
        argument = nextIntrinsicArgument(argument)
        assert(isLastIntrinsicArgument(argument))

        let end = newLabel()
        defer { sink.labels.releaseUse(end) }
        let secondArgument = argument
        let closedIterator = requireIntrinsicOperand(iterator)
        let exceptionData = node.exceptionData

        emitTryWithFinallyThatDoesNotShadowException(
            emitTry: { generator, context in
                generator.emitNode(secondArgument, in: &context)
                generator.emitJump(end, in: &context)
            },
            emitFinally: { generator, context in
                generator.emitIteratorGenericClose(closedIterator, exceptionData, in: &context)
            },
            in: &context
        )
        emitLabel(end, in: &context)

        return dst
    }
}

// MARK: Constants

extension BytecodeGenerator {
    private mutating func emitIntrinsicConstant(
        _ node: BytecodeIntrinsicNode,
        _ id: JSC.BytecodeIntrinsicID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        assert(node.args == nil)
        assert(node.type == .constant)
        if dst.isIgnoredResult {
            return nil
        }
        return emitLoad(dst, context.intrinsicConstantValue(id), in: &context)
    }
}
