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
//
// Copyright (C) 2026 Apple Inc. All rights reserved.

internal import JSCSwiftBoundary

// Operators: assignments, prefix and postfix, unary and binary operators, the logical, coalesce,
// conditional and comma nodes, and the condition-context dispatch. A register held across a node's code is a
// reference taken where it is declared and dropped by a `defer`, so it is freed when its scope ends.

// MARK: Register and label holders

extension BytecodeGenerator {
    // A held register assigned again: the old one is released after the new one is held.
    fileprivate mutating func reassignOperand(_ holder: inout RegisterID?, _ value: RegisterID?) {
        retain(value)
        release(holder)
        holder = value
    }
}

extension JSC.Identifier {
    fileprivate var lengthAsAdjustment: Int32 { Int32(truncatingIfNeeded: length()) }
}

// MARK: Shared helpers

extension BytecodeGenerator {
    // ThrowableExpressionData::emitThrowReferenceError
    mutating func emitThrowReferenceError(
        _ data: ThrowableExpressionData,
        _ message: StaticErrorMessage,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
        emitThrowReferenceError(message, in: &context)
        if let dst {
            return dst
        }
        return newTemporary(in: &context)
    }

    fileprivate func identifierKind(_ node: ExprID) -> ResolveNode? {
        if case .resolve(let resolve) = arena.value[node].kind { return resolve }
        return nil
    }
}

// MARK: Condition-context dispatch

extension BytecodeGenerator {
    // BytecodeGenerator::emitNodeInConditionContext and the per-kind emitBytecodeInConditionContext overrides, in one
    // function: every condition (if, loops, ?:, the logical operators, the per-kind cases' own operands) calls this
    // one copy of the switch, which is not inlined into each caller.
    @inline(never)
    mutating func emitNodeInConditionContext(
        _ node: ExprID,
        trueTarget: Label,
        falseTarget: Label,
        fallThroughMode: JSC.FallThroughMode,
        in context: inout GeneratorContext
    ) {
        guard context.isSafeToRecurse() else {
            emitThrowExpressionTooDeepException(in: &context)
            return
        }
        switch arena.value[node].kind {
        case .null, .boolean, .number, .string, .bigInt:
            emitConstantBytecodeInConditionContext(
                node,
                trueTarget: trueTarget,
                falseTarget: falseTarget,
                fallThroughMode: fallThroughMode,
                in: &context
            )
        case .optionalChain:
            emitOptionalChainBytecodeInConditionContext(
                node,
                trueTarget: trueTarget,
                falseTarget: falseTarget,
                fallThroughMode: fallThroughMode,
                in: &context
            )
        case .unaryOp(let unary) where unary.operation == .logicalNot:
            emitLogicalNotBytecodeInConditionContext(
                node,
                unary,
                trueTarget: trueTarget,
                falseTarget: falseTarget,
                fallThroughMode: fallThroughMode,
                in: &context
            )
        case .binaryOp(let binary):
            emitBinaryOpBytecodeInConditionContext(
                node,
                binary,
                trueTarget: trueTarget,
                falseTarget: falseTarget,
                fallThroughMode: fallThroughMode,
                in: &context
            )
        case .instanceOf(let throwable), .in(let throwable):
            emitBinaryOpBytecodeInConditionContext(
                node,
                throwable.binary,
                trueTarget: trueTarget,
                falseTarget: falseTarget,
                fallThroughMode: fallThroughMode,
                in: &context
            )
        case .logicalOp(let logical):
            emitLogicalOpBytecodeInConditionContext(
                node,
                logical,
                trueTarget: trueTarget,
                falseTarget: falseTarget,
                fallThroughMode: fallThroughMode,
                in: &context
            )
        case .coalesce(let coalesce):
            emitCoalesceBytecodeInConditionContext(
                node,
                coalesce,
                trueTarget: trueTarget,
                falseTarget: falseTarget,
                fallThroughMode: fallThroughMode,
                in: &context
            )
        case .conditional(let conditional):
            emitConditionalBytecodeInConditionContext(
                node,
                conditional,
                trueTarget: trueTarget,
                falseTarget: falseTarget,
                fallThroughMode: fallThroughMode,
                in: &context
            )
        case .comma(let comma):
            emitCommaBytecodeInConditionContext(
                node,
                comma,
                trueTarget: trueTarget,
                falseTarget: falseTarget,
                fallThroughMode: fallThroughMode,
                in: &context
            )
        default:
            emitExpressionBytecodeInConditionContext(
                node,
                trueTarget: trueTarget,
                falseTarget: falseTarget,
                fallThroughMode: fallThroughMode,
                in: &context
            )
        }
    }
}

// MARK: PostfixNode

extension BytecodeGenerator {
    fileprivate mutating func emitIncOrDec(
        _ srcDst: RegisterID,
        _ oper: Operator,
        in context: inout GeneratorContext
    )
        -> RegisterID
    {
        oper == .plusPlus ? emitInc(srcDst, in: &context) : emitDec(srcDst, in: &context)
    }

    fileprivate mutating func emitPostIncOrDec(
        _ dst: RegisterID?,
        _ srcDst: RegisterID,
        _ oper: Operator,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        if dst == srcDst {
            return emitToNumeric(finalDestination(dst, in: &context), srcDst, in: &context)
        }
        let tmp = emitToNumeric(newTemporary(in: &context), srcDst, in: &context)
        scratch.value.registers.retainUse(tmp)
        defer { scratch.value.registers.releaseUse(tmp) }
        let result = tempDestination(srcDst, in: &context)
        scratch.value.registers.retainUse(result)
        defer { scratch.value.registers.releaseUse(result) }
        move(result, tmp, in: &context)
        _ = emitIncOrDec(result, oper, in: &context)
        move(srcDst, result, in: &context)
        return move(dst, tmp, in: &context)
    }

    // PostfixNode::emitResolve
    private mutating func emitPostfixResolve(
        _ node: PrefixNode,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        if dst.isIgnoredResult {
            return emitPrefixResolve(node, dst, in: &context)
        }

        guard let resolve = identifierKind(node.expr) else {
            preconditionFailure("not a resolve node")
        }
        let ident = identifier(resolve.identifier, in: &context)
        let data = node.exceptionData

        let variable = variable(ident, in: &context)
        let newDivot = data.divotStart.advanced(by: ident.lengthAsAdjustment)
        if let local = variable.local {
            emitExpressionInfo(divot: newDivot, divotStart: data.divotStart, divotEnd: newDivot, in: &context)
            emitTDZCheckIfNecessary(variable, local, nil, in: &context)
            var localReg: RegisterID? = retain(local)
            defer { release(localReg) }
            if variable.isReadOnly {
                _ = emitReadOnlyExceptionIfNeeded(variable, in: &context)
                reassignOperand(&localReg, move(tempDestination(dst, in: &context), local, in: &context))
            }
            let localRegister = unwrap(localReg)
            let oldValue = retain(
                emitPostIncOrDec(finalDestination(dst, in: &context), localRegister, node.operator, in: &context)
            )
            defer { release(oldValue) }
            emitProfileType(
                localRegister,
                variable,
                startDivot: data.divotStart,
                endDivot: data.divotEnd,
                in: &context
            )
            return oldValue
        }

        emitExpressionInfo(divot: newDivot, divotStart: data.divotStart, divotEnd: newDivot, in: &context)
        let scope = retain(emitResolveScope(nil, variable, in: &context))
        defer { release(scope) }
        let value = emitGetFromScope(newTemporary(in: &context), scope: scope, variable, JSC.ThrowIfNotFound, in: &context)
        scratch.value.registers.retainUse(value)
        defer { scratch.value.registers.releaseUse(value) }
        emitTDZCheckIfNecessary(variable, value, nil, in: &context)
        if variable.isReadOnly {
            let threwException = emitReadOnlyExceptionIfNeeded(variable, in: &context)
            if threwException {
                return value
            }
        }
        let oldValue = retain(
            emitPostIncOrDec(finalDestination(dst, in: &context), value, node.operator, in: &context)
        )
        defer { release(oldValue) }
        if !variable.isReadOnly {
            emitPutToScope(
                scope,
                variable,
                value: value,
                ecmaMode.isStrict() ? JSC.ThrowIfNotFound : JSC.DoNotThrowIfNotFound,
                .NotInitialization,
                in: &context
            )
            emitProfileType(value, variable, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)
        }

        return oldValue
    }

    // PostfixNode::emitBracket
    private mutating func emitPostfixBracket(
        _ node: PrefixNode,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        if dst.isIgnoredResult {
            return emitPrefixBracket(node, dst, in: &context)
        }

        guard case .bracketAccessor(let bracketAccessor) = arena.value[node.expr].kind else {
            preconditionFailure("not a bracket accessor")
        }
        let baseNode = bracketAccessor.base
        let subscriptNode = bracketAccessor.subscript
        let data = node.exceptionData

        let base = unwrap(
            emitNodeForLeftHandSide(
                baseNode,
                rightHasAssignments: bracketAccessor.subscriptHasAssignments,
                rightIsPure: isPure(subscriptNode, in: &context),
                in: &context
            )
        )
        defer { scratch.value.registers.releaseUse(base) }
        var property = retain(emitNodeForProperty(subscriptNode, in: &context))
        defer { release(property) }
        if !subscriptNode.kind(in: arena.value.expressions).isNumber && !subscriptNode.kind(in: arena.value.expressions).isString {
            // Never double-evaluate the subscript expression;
            // don't even evaluate it once if the base isn't subscriptable.
            emitRequireObjectCoercible(base, error: .propertyOfUndefinedOrNull, in: &context)
            reassignOperand(
                &property,
                emitToPropertyKeyOrNumber(newTemporary(in: &context), unwrap(property), in: &context)
            )
        }
        let propertyRegister = unwrap(property)

        emitExpressionInfo(
            divot: bracketAccessor.exceptionData.divot,
            divotStart: bracketAccessor.exceptionData.divotStart,
            divotEnd: bracketAccessor.exceptionData.divotEnd,
            in: &context
        )
        var value: RegisterID? = nil
        var thisValue: RegisterID? = nil
        defer {
            release(value)
            release(thisValue)
        }
        let baseIsSuper = baseNode.kind(in: arena.value.expressions).isSuperNode
        if baseIsSuper {
            reassignOperand(&thisValue, ensureThis(in: &context))
            reassignOperand(
                &value,
                emitGetByVal(
                    newTemporary(in: &context),
                    base: base,
                    thisValue: unwrap(thisValue),
                    property: propertyRegister,
                    in: &context
                )
            )
        } else {
            reassignOperand(
                &value,
                emitGetByVal(newTemporary(in: &context), base: base, property: propertyRegister, in: &context)
            )
        }
        let valueRegister = unwrap(value)
        let oldValue = emitPostIncOrDec(tempDestination(dst, in: &context), valueRegister, node.operator, in: &context)
        emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
        if baseIsSuper {
            _ = emitPutByVal(
                base,
                thisValue: unwrap(thisValue),
                property: propertyRegister,
                value: valueRegister,
                in: &context
            )
        } else {
            _ = emitPutByVal(base, property: propertyRegister, value: valueRegister, in: &context)
        }
        emitProfileType(valueRegister, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)
        return move(dst, unwrap(oldValue), in: &context)
    }

    // The private getter and setter call of PostfixNode::emitDot and PrefixNode::emitDot.
    // dst nil: a new temporary taken at the call, after the accessor's own registers.
    private mutating func emitPrivateAccessorCall(
        _ accessorName: JSC.JSGenCommonIdentifier,
        _ dst: RegisterID?,
        scope: RegisterID,
        _ variable: Variable,
        base: RegisterID,
        argument: RegisterID?,
        position: JSC.JSTextPosition,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        let getterSetterObj = emitGetFromScope(
            newTemporary(in: &context),
            scope: scope,
            variable,
            JSC.ThrowIfNotFound,
            in: &context
        )
        scratch.value.registers.retainUse(getterSetterObj)
        defer { scratch.value.registers.releaseUse(getterSetterObj) }
        let accessorFunction = emitDirectGetById(
            newTemporary(in: &context),
            base: getterSetterObj,
            property: context.commonIdentifier(accessorName),
            in: &context
        )
        scratch.value.registers.retainUse(accessorFunction)
        defer { scratch.value.registers.releaseUse(accessorFunction) }
        var args = CallArguments(&self, nil, additionalArguments: argument == nil ? 0 : 1, in: &context)
        move(args.thisRegister, base, in: &context)
        guard let argument else {
            let callDst = dst ?? newTemporary(in: &context)
            let result = emitCall(
                callDst,
                accessorFunction,
                .noExpectedFunction,
                &args,
                divot: position,
                divotStart: position,
                divotEnd: position,
                .yes,
                in: &context
            )
            args.release(in: &self)
            return result
        }
        move(args.argumentRegister(0), argument, in: &context)
        let callDst = dst ?? newTemporary(in: &context)
        emitCallIgnoreResult(
            callDst,
            accessorFunction,
            .noExpectedFunction,
            &args,
            divot: position,
            divotStart: position,
            divotEnd: position,
            .yes,
            in: &context
        )
        args.release(in: &self)
        return nil
    }

    // PostfixNode::emitDot
    private mutating func emitPostfixDot(
        _ node: PrefixNode,
        _ dst: RegisterID?,
        position: JSC.JSTextPosition,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        if dst.isIgnoredResult {
            return emitPrefixDot(node, dst, position: position, in: &context)
        }

        guard case .dotAccessor(let dotAccessor) = arena.value[node.expr].kind else {
            preconditionFailure("not a dot accessor")
        }
        let baseNode = dotAccessor.base
        let baseIsSuper = baseNode.kind(in: arena.value.expressions).isSuperNode
        let ident = identifier(dotAccessor.identifier, in: &context)
        let data = node.exceptionData

        let base = unwrap(retain(emitNode(baseNode, in: &context)))
        defer { scratch.value.registers.releaseUse(base) }

        emitExpressionInfo(
            divot: dotAccessor.exceptionData.divot,
            divotStart: dotAccessor.exceptionData.divotStart,
            divotEnd: dotAccessor.exceptionData.divotEnd,
            in: &context
        )

        if dotAccessor.isPrivateMember {
            assert(!baseIsSuper)
            let privateTraits = getPrivateTraits(ident, in: &context)

            if privateTraits.isField() {
                let variable = variable(ident, in: &context)
                let privateName = emitLoadPrivateName(variable, in: &context)
                scratch.value.registers.retainUse(privateName)
                defer { scratch.value.registers.releaseUse(privateName) }

                let value = emitGetPrivateName(newTemporary(in: &context), base: base, property: privateName, in: &context)
                scratch.value.registers.retainUse(value)
                defer { scratch.value.registers.releaseUse(value) }
                let oldValue = unwrap(
                    retain(emitPostIncOrDec(tempDestination(dst, in: &context), value, node.operator, in: &context))
                )
                defer { scratch.value.registers.releaseUse(oldValue) }
                emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
                _ = emitPrivateFieldPut(base, property: privateName, value: value, in: &context)
                emitProfileType(value, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)
                return move(dst, oldValue, in: &context)
            }

            if privateTraits.isMethod() {
                let variable = variable(ident, in: &context)
                let scope = unwrap(retain(emitResolveScope(nil, variable, in: &context)))
                defer { scratch.value.registers.releaseUse(scope) }
                // Private names are always captured.
                let privateBrandSymbol = emitGetPrivateBrand(
                    newTemporary(in: &context),
                    scope: scope,
                    isStatic: privateTraits.isStatic(),
                    in: &context
                )
                scratch.value.registers.retainUse(privateBrandSymbol)
                defer { scratch.value.registers.releaseUse(privateBrandSymbol) }
                emitCheckPrivateBrand(base, brand: privateBrandSymbol, isStatic: privateTraits.isStatic(), in: &context)

                emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
                emitThrowTypeError(.undefinedPrivateSetter, in: &context)
                return tempDestination(dst, in: &context)
            }

            let variable = variable(ident, in: &context)
            let scope = unwrap(retain(emitResolveScope(nil, variable, in: &context)))
            defer { scratch.value.registers.releaseUse(scope) }
            // Private names are always captured.
            let privateBrandSymbol = emitGetPrivateBrand(
                newTemporary(in: &context),
                scope: scope,
                isStatic: privateTraits.isStatic(),
                in: &context
            )
            scratch.value.registers.retainUse(privateBrandSymbol)
            defer { scratch.value.registers.releaseUse(privateBrandSymbol) }
            emitCheckPrivateBrand(base, brand: privateBrandSymbol, isStatic: privateTraits.isStatic(), in: &context)

            var value: RegisterID? = nil
            defer { release(value) }
            guard privateTraits.isGetter() else {
                emitThrowTypeError(.undefinedPrivateGetter, in: &context)
                return tempDestination(dst, in: &context)
            }
            reassignOperand(
                &value,
                emitPrivateAccessorCall(
                    .GetPrivateName,
                    nil,
                    scope: scope,
                    variable,
                    base: base,
                    argument: nil,
                    position: position,
                    in: &context
                )
            )
            let valueRegister = unwrap(value)

            let oldValue = unwrap(
                retain(
                    emitPostIncOrDec(tempDestination(dst, in: &context), valueRegister, node.operator, in: &context)
                )
            )
            defer { scratch.value.registers.releaseUse(oldValue) }
            emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)

            if privateTraits.isSetter() {
                _ = emitPrivateAccessorCall(
                    .SetPrivateName,
                    nil,
                    scope: scope,
                    variable,
                    base: base,
                    argument: valueRegister,
                    position: position,
                    in: &context
                )
                emitProfileType(valueRegister, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)
                return move(dst, oldValue, in: &context)
            }

            emitThrowTypeError(.undefinedPrivateGetter, in: &context)
            return move(dst, oldValue, in: &context)
        }

        var value: RegisterID? = nil
        var thisValue: RegisterID? = nil
        defer {
            release(value)
            release(thisValue)
        }
        if baseIsSuper {
            reassignOperand(&thisValue, ensureThis(in: &context))
            reassignOperand(
                &value,
                emitGetById(
                    newTemporary(in: &context),
                    base: base,
                    thisValue: unwrap(thisValue),
                    property: ident,
                    in: &context
                )
            )
        } else {
            reassignOperand(&value, emitGetById(newTemporary(in: &context), base: base, property: ident, in: &context))
        }
        let valueRegister = unwrap(value)
        let oldValue = emitPostIncOrDec(tempDestination(dst, in: &context), valueRegister, node.operator, in: &context)
        emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
        if baseIsSuper {
            _ = emitPutById(
                base,
                thisValue: unwrap(thisValue),
                property: ident,
                value: valueRegister,
                in: &context
            )
        } else {
            _ = emitPutById(base, property: ident, value: valueRegister, in: &context)
        }
        emitProfileType(valueRegister, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)
        return move(dst, unwrap(oldValue), in: &context)
    }

    // PostfixNode::emitBytecode
    mutating func emitPostfixBytecode(
        _ node: ExprID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    )
        -> RegisterID?
    {
        guard case .postfix(let postfix) = arena.value[node].kind else {
            preconditionFailure("not a postfix node")
        }
        let operand = arena.value[postfix.expr]
        if operand.isResolveNode {
            return emitPostfixResolve(postfix, dst, in: &context)
        }

        if operand.isBracketAccessorNode {
            return emitPostfixBracket(postfix, dst, in: &context)
        }

        if operand.isDotAccessorNode {
            return emitPostfixDot(postfix, dst, position: arena.value[node].position, in: &context)
        }

        assert(operand.isFunctionCall)
        emitNode(postfix.expr, in: &context)
        return emitThrowReferenceError(
            postfix.exceptionData.base,
            postfix.operator == .plusPlus
                ? .postfixIncrementNotReference
                : .postfixDecrementNotReference,
            dst,
            in: &context
        )
    }
}

// MARK: Delete, void and typeof

extension BytecodeGenerator {
    // DeleteResolveNode::emitBytecode
    mutating func emitDeleteResolveBytecode(
        _ node: ExprID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    )
        -> RegisterID?
    {
        guard case .deleteResolve(let delete) = arena.value[node].kind else {
            preconditionFailure("not a delete resolve node")
        }
        let ident = identifier(delete.identifier, in: &context)
        let variable = variable(ident, in: &context)
        if variable.local != nil {
            return emitLoad(finalDestination(dst, in: &context), false, in: &context)
        }

        let data = delete.exceptionData
        emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
        let base = unwrap(retain(emitResolveScope(dst, variable, in: &context)))
        defer { scratch.value.registers.releaseUse(base) }
        return emitDeleteById(finalDestination(dst, base, in: &context), base: base, property: ident, in: &context)
    }

    // DeleteBracketNode::emitBytecode
    mutating func emitDeleteBracketBytecode(
        _ node: ExprID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    )
        -> RegisterID?
    {
        guard case .deleteBracket(let delete) = arena.value[node].kind else {
            preconditionFailure("not a delete bracket node")
        }
        let finalDest = finalDestination(dst, in: &context)
        scratch.value.registers.retainUse(finalDest)
        defer { scratch.value.registers.releaseUse(finalDest) }
        let r0 = unwrap(retain(emitNode(delete.base, in: &context)))
        defer { scratch.value.registers.releaseUse(r0) }

        if arena.value[delete.base].isOptionalChainBase {
            emitOptionalCheck(r0, in: &context)
        }

        let r1 = unwrap(retain(emitNode(delete.subscript, in: &context)))
        defer { scratch.value.registers.releaseUse(r1) }
        let data = delete.exceptionData
        emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
        if delete.base.kind(in: arena.value.expressions).isSuperNode {
            return emitThrowReferenceError(data, .deleteSuperProperty, dst, in: &context)
        }
        return emitDeleteByVal(finalDest, base: r0, property: r1, in: &context)
    }

    // DeleteDotNode::emitBytecode
    mutating func emitDeleteDotBytecode(
        _ node: ExprID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    )
        -> RegisterID?
    {
        guard case .deleteDot(let delete) = arena.value[node].kind else {
            preconditionFailure("not a delete dot node")
        }
        let finalDest = finalDestination(dst, in: &context)
        scratch.value.registers.retainUse(finalDest)
        defer { scratch.value.registers.releaseUse(finalDest) }
        let r0 = unwrap(retain(emitNode(delete.base, in: &context)))
        defer { scratch.value.registers.releaseUse(r0) }

        let baseNode = arena.value[delete.base]
        if baseNode.isOptionalChainBase {
            emitOptionalCheck(r0, in: &context)
        }

        let data = delete.exceptionData
        emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
        if baseNode.isSuperNode {
            return emitThrowReferenceError(data, .deleteSuperProperty, dst, in: &context)
        }
        return emitDeleteById(
            finalDest,
            base: r0,
            property: identifier(delete.identifier, in: &context),
            in: &context
        )
    }

    // DeleteValueNode::emitBytecode
    mutating func emitDeleteValueBytecode(
        _ node: ExprID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    )
        -> RegisterID?
    {
        guard case .deleteValue(let expr) = arena.value[node].kind else {
            preconditionFailure("not a delete value node")
        }
        emitNodeInIgnoreResultPosition(expr, in: &context)

        // delete on a non-location expression ignores the value and returns true
        return emitLoad(finalDestination(dst, in: &context), true, in: &context)
    }

    // VoidNode::emitBytecode
    mutating func emitVoidBytecode(
        _ node: ExprID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    )
        -> RegisterID?
    {
        guard case .void(let expr) = arena.value[node].kind else {
            preconditionFailure("not a void node")
        }
        if dst.isIgnoredResult {
            emitNodeInIgnoreResultPosition(expr, in: &context)
            return nil
        }
        emitNodeInIgnoreResultPosition(expr, in: &context)
        return emitLoad(dst, GeneratorContext.encodedUndefined(), in: &context)
    }

    // TypeOfResolveNode::emitBytecode
    mutating func emitTypeOfResolveBytecode(
        _ node: ExprID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    )
        -> RegisterID?
    {
        guard case .typeOfResolve(let typeOf) = arena.value[node].kind else {
            preconditionFailure("not a typeof resolve node")
        }
        let ident = identifier(typeOf.identifier, in: &context)
        let data = typeOf.exceptionData
        let variable = variable(ident, in: &context)
        let newDivot = data.divotEnd.advanced(by: 0 &- ident.lengthAsAdjustment)
        if let local = variable.local {
            emitExpressionInfo(divot: newDivot, divotStart: newDivot, divotEnd: data.divotEnd, in: &context)
            emitTDZCheckIfNecessary(variable, local, nil, in: &context)
            if dst.isIgnoredResult {
                return nil
            }
            return emitTypeOf(finalDestination(dst, in: &context), local, in: &context)
        }

        let scope = retain(emitResolveScope(dst, variable, in: &context))
        defer { release(scope) }
        let value = emitGetFromScope(
            newTemporary(in: &context),
            scope: scope,
            variable,
            JSC.DoNotThrowIfNotFound,
            in: &context
        )
        scratch.value.registers.retainUse(value)
        defer { scratch.value.registers.releaseUse(value) }
        emitExpressionInfo(divot: newDivot, divotStart: newDivot, divotEnd: data.divotEnd, in: &context)
        emitTDZCheckIfNecessary(variable, value, nil, in: &context)
        if dst.isIgnoredResult {
            return nil
        }
        return emitTypeOf(finalDestination(dst, scope, in: &context), value, in: &context)
    }

    // TypeOfValueNode::emitBytecode
    mutating func emitTypeOfValueBytecode(
        _ node: ExprID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    )
        -> RegisterID?
    {
        guard case .typeOfValue(let expr) = arena.value[node].kind else {
            preconditionFailure("not a typeof value node")
        }
        if dst.isIgnoredResult {
            emitNodeInIgnoreResultPosition(expr, in: &context)
            return nil
        }
        let src = unwrap(retain(emitNode(expr, in: &context)))
        defer { scratch.value.registers.releaseUse(src) }
        return emitTypeOf(finalDestination(dst, in: &context), src, in: &context)
    }
}

// MARK: PrefixNode

extension BytecodeGenerator {
    // PrefixNode::emitResolve
    private mutating func emitPrefixResolve(
        _ node: PrefixNode,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    )
        -> RegisterID?
    {
        guard let resolve = identifierKind(node.expr) else {
            preconditionFailure("not a resolve node")
        }
        let ident = identifier(resolve.identifier, in: &context)
        let data = node.exceptionData

        let variable = variable(ident, in: &context)
        if let local = variable.local {
            emitTDZCheckIfNecessary(variable, local, nil, in: &context)
            var localReg: RegisterID? = retain(local)
            defer { release(localReg) }
            if variable.isReadOnly {
                _ = emitReadOnlyExceptionIfNeeded(variable, in: &context)
                reassignOperand(&localReg, move(tempDestination(dst, in: &context), unwrap(localReg), in: &context))
            } else if shouldEmitTypeProfilerHooks {
                let tempDst = tempDestination(dst, in: &context)
                scratch.value.registers.retainUse(tempDst)
                defer { scratch.value.registers.releaseUse(tempDst) }
                let localRegister = unwrap(localReg)
                move(tempDst, localRegister, in: &context)
                _ = emitIncOrDec(tempDst, node.operator, in: &context)
                move(localRegister, tempDst, in: &context)
                emitProfileType(localRegister, variable, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)
                return move(dst, tempDst, in: &context)
            }
            let localRegister = unwrap(localReg)
            _ = emitIncOrDec(localRegister, node.operator, in: &context)
            return move(dst, localRegister, in: &context)
        }

        emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
        let scope = retain(emitResolveScope(dst, variable, in: &context))
        defer { release(scope) }
        let value = emitGetFromScope(newTemporary(in: &context), scope: scope, variable, JSC.ThrowIfNotFound, in: &context)
        scratch.value.registers.retainUse(value)
        defer { scratch.value.registers.releaseUse(value) }
        emitTDZCheckIfNecessary(variable, value, nil, in: &context)
        if variable.isReadOnly {
            let threwException = emitReadOnlyExceptionIfNeeded(variable, in: &context)
            if threwException {
                return value
            }
        }

        _ = emitIncOrDec(value, node.operator, in: &context)
        if !variable.isReadOnly {
            emitPutToScope(
                scope,
                variable,
                value: value,
                ecmaMode.isStrict() ? JSC.ThrowIfNotFound : JSC.DoNotThrowIfNotFound,
                .NotInitialization,
                in: &context
            )
            emitProfileType(value, variable, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)
        }
        return move(dst, value, in: &context)
    }

    // PrefixNode::emitBracket
    private mutating func emitPrefixBracket(
        _ node: PrefixNode,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    )
        -> RegisterID?
    {
        guard case .bracketAccessor(let bracketAccessor) = arena.value[node.expr].kind else {
            preconditionFailure("not a bracket accessor")
        }
        let baseNode = bracketAccessor.base
        let subscriptNode = bracketAccessor.subscript
        let data = node.exceptionData

        let base = unwrap(
            emitNodeForLeftHandSide(
                baseNode,
                rightHasAssignments: bracketAccessor.subscriptHasAssignments,
                rightIsPure: isPure(subscriptNode, in: &context),
                in: &context
            )
        )
        defer { scratch.value.registers.releaseUse(base) }
        var property = retain(emitNodeForProperty(subscriptNode, in: &context))
        defer { release(property) }
        if !subscriptNode.kind(in: arena.value.expressions).isNumber && !subscriptNode.kind(in: arena.value.expressions).isString {
            // Never double-evaluate the subscript expression;
            // don't even evaluate it once if the base isn't subscriptable.
            emitRequireObjectCoercible(base, error: .propertyOfUndefinedOrNull, in: &context)
            reassignOperand(
                &property,
                emitToPropertyKeyOrNumber(newTemporary(in: &context), unwrap(property), in: &context)
            )
        }
        let propertyRegister = unwrap(property)
        let propDst = tempDestination(dst, in: &context)
        scratch.value.registers.retainUse(propDst)
        defer { scratch.value.registers.releaseUse(propDst) }

        emitExpressionInfo(
            divot: bracketAccessor.exceptionData.divot,
            divotStart: bracketAccessor.exceptionData.divotStart,
            divotEnd: bracketAccessor.exceptionData.divotEnd,
            in: &context
        )
        let value: RegisterID
        var thisValue: RegisterID? = nil
        defer { release(thisValue) }
        let baseIsSuper = baseNode.kind(in: arena.value.expressions).isSuperNode
        if baseIsSuper {
            reassignOperand(&thisValue, ensureThis(in: &context))
            value = emitGetByVal(
                propDst,
                base: base,
                thisValue: unwrap(thisValue),
                property: propertyRegister,
                in: &context
            )
        } else {
            value = emitGetByVal(propDst, base: base, property: propertyRegister, in: &context)
        }
        _ = emitIncOrDec(value, node.operator, in: &context)
        emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
        if baseIsSuper {
            _ = emitPutByVal(
                base,
                thisValue: unwrap(thisValue),
                property: propertyRegister,
                value: value,
                in: &context
            )
        } else {
            _ = emitPutByVal(base, property: propertyRegister, value: value, in: &context)
        }
        emitProfileType(value, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)
        return move(dst, propDst, in: &context)
    }

    // PrefixNode::emitDot
    private mutating func emitPrefixDot(
        _ node: PrefixNode,
        _ dst: RegisterID?,
        position: JSC.JSTextPosition,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        guard case .dotAccessor(let dotAccessor) = arena.value[node.expr].kind else {
            preconditionFailure("not a dot accessor")
        }
        let baseNode = dotAccessor.base
        let ident = identifier(dotAccessor.identifier, in: &context)
        let data = node.exceptionData

        let base = unwrap(retain(emitNode(baseNode, in: &context)))
        defer { scratch.value.registers.releaseUse(base) }
        let propDst = tempDestination(dst, in: &context)
        scratch.value.registers.retainUse(propDst)
        defer { scratch.value.registers.releaseUse(propDst) }

        emitExpressionInfo(
            divot: dotAccessor.exceptionData.divot,
            divotStart: dotAccessor.exceptionData.divotStart,
            divotEnd: dotAccessor.exceptionData.divotEnd,
            in: &context
        )
        let value: RegisterID
        if dotAccessor.isPrivateMember {
            let privateTraits = getPrivateTraits(ident, in: &context)
            if privateTraits.isField() {
                assert(!baseNode.kind(in: arena.value.expressions).isSuperNode)
                let variable = variable(ident, in: &context)
                let privateName = emitLoadPrivateName(variable, in: &context)
                scratch.value.registers.retainUse(privateName)
                defer { scratch.value.registers.releaseUse(privateName) }

                let fieldValue = emitGetPrivateName(propDst, base: base, property: privateName, in: &context)
                _ = emitIncOrDec(fieldValue, node.operator, in: &context)
                emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
                _ = emitPrivateFieldPut(base, property: privateName, value: fieldValue, in: &context)
                emitProfileType(fieldValue, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)
                return move(dst, propDst, in: &context)
            }

            if privateTraits.isMethod() {
                let variable = variable(ident, in: &context)
                let scope = unwrap(retain(emitResolveScope(nil, variable, in: &context)))
                defer { scratch.value.registers.releaseUse(scope) }
                // Private names are always captured.
                let privateBrandSymbol = emitGetPrivateBrand(
                    newTemporary(in: &context),
                    scope: scope,
                    isStatic: privateTraits.isStatic(),
                    in: &context
                )
                scratch.value.registers.retainUse(privateBrandSymbol)
                defer { scratch.value.registers.releaseUse(privateBrandSymbol) }
                emitCheckPrivateBrand(base, brand: privateBrandSymbol, isStatic: privateTraits.isStatic(), in: &context)

                emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
                emitThrowTypeError(.undefinedPrivateSetter, in: &context)
                return move(dst, propDst, in: &context)
            }

            let variable = variable(ident, in: &context)
            let scope = unwrap(retain(emitResolveScope(nil, variable, in: &context)))
            defer { scratch.value.registers.releaseUse(scope) }
            // Private names are always captured.
            let privateBrandSymbol = emitGetPrivateBrand(
                newTemporary(in: &context),
                scope: scope,
                isStatic: privateTraits.isStatic(),
                in: &context
            )
            scratch.value.registers.retainUse(privateBrandSymbol)
            defer { scratch.value.registers.releaseUse(privateBrandSymbol) }
            emitCheckPrivateBrand(base, brand: privateBrandSymbol, isStatic: privateTraits.isStatic(), in: &context)

            guard privateTraits.isGetter() else {
                emitThrowTypeError(.undefinedPrivateGetter, in: &context)
                return move(dst, propDst, in: &context)
            }
            let accessorValue = unwrap(
                emitPrivateAccessorCall(
                    .GetPrivateName,
                    propDst,
                    scope: scope,
                    variable,
                    base: base,
                    argument: nil,
                    position: position,
                    in: &context
                )
            )

            _ = emitIncOrDec(accessorValue, node.operator, in: &context)
            emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)

            if privateTraits.isSetter() {
                _ = emitPrivateAccessorCall(
                    .SetPrivateName,
                    nil,
                    scope: scope,
                    variable,
                    base: base,
                    argument: accessorValue,
                    position: position,
                    in: &context
                )
                emitProfileType(accessorValue, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)
                return move(dst, propDst, in: &context)
            }

            emitThrowTypeError(.undefinedPrivateGetter, in: &context)
            return move(dst, propDst, in: &context)
        }

        var thisValue: RegisterID? = nil
        defer { release(thisValue) }
        let baseIsSuper = baseNode.kind(in: arena.value.expressions).isSuperNode
        if baseIsSuper {
            reassignOperand(&thisValue, ensureThis(in: &context))
            value = emitGetById(propDst, base: base, thisValue: unwrap(thisValue), property: ident, in: &context)
        } else {
            value = emitGetById(propDst, base: base, property: ident, in: &context)
        }
        _ = emitIncOrDec(value, node.operator, in: &context)
        emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
        if baseIsSuper {
            _ = emitPutById(base, thisValue: unwrap(thisValue), property: ident, value: value, in: &context)
        } else {
            _ = emitPutById(base, property: ident, value: value, in: &context)
        }
        emitProfileType(value, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)
        return move(dst, propDst, in: &context)
    }

    // PrefixNode::emitBytecode
    mutating func emitPrefixBytecode(
        _ node: ExprID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    )
        -> RegisterID?
    {
        guard case .prefix(let prefix) = arena.value[node].kind else {
            preconditionFailure("not a prefix node")
        }
        let operand = arena.value[prefix.expr]
        if operand.isResolveNode {
            return emitPrefixResolve(prefix, dst, in: &context)
        }

        if operand.isBracketAccessorNode {
            return emitPrefixBracket(prefix, dst, in: &context)
        }

        if operand.isDotAccessorNode {
            return emitPrefixDot(prefix, dst, position: arena.value[node].position, in: &context)
        }

        assert(operand.isFunctionCall)
        emitNode(prefix.expr, in: &context)
        return emitThrowReferenceError(
            prefix.exceptionData.base,
            prefix.operator == .plusPlus
                ? .prefixIncrementNotReference
                : .prefixDecrementNotReference,
            dst,
            in: &context
        )
    }
}

// MARK: Unary operators

extension BytecodeGenerator {
    // UnaryOpNode::emitBytecode, and UnaryPlusNode::emitBytecode for the plus operation.
    mutating func emitUnaryOpBytecode(
        _ node: ExprID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    )
        -> RegisterID?
    {
        guard case .unaryOp(let unary) = arena.value[node].kind else {
            preconditionFailure("not a unary op node")
        }
        let position = arena.value[node].position
        if unary.operation == .plus {
            assert(unary.opcodeID == .toNumber)
            let src = unwrap(retain(emitNode(unary.expr, in: &context)))
            defer { scratch.value.registers.releaseUse(src) }
            emitExpressionInfo(divot: position, divotStart: position, divotEnd: position, in: &context)
            return emitToNumber(finalDestination(dst, in: &context), src, in: &context)
        }

        if dst.isIgnoredResult {
            // op_not is not user-observable. We can skip it completely if the result is not used.
            // This is used in the wild, for example,
            // ```
            //     !(function (a) {
            //          ...
            //     })(a);
            // ```
            if unary.opcodeID == .not {
                emitNodeInIgnoreResultPosition(unary.expr, in: &context)
                return nil
            }
        }
        let src = unwrap(retain(emitNode(unary.expr, in: &context)))
        defer { scratch.value.registers.releaseUse(src) }
        emitExpressionInfo(divot: position, divotStart: position, divotEnd: position, in: &context)
        return emitUnaryOp(
            unary.opcodeID,
            dst: finalDestination(dst, in: &context),
            src,
            arena.value[unary.expr].resultDescriptor,
            in: &context
        )
    }

    // LogicalNotNode::emitBytecodeInConditionContext
    private mutating func emitLogicalNotBytecodeInConditionContext(
        _ node: ExprID,
        _ unary: UnaryOpNode,
        trueTarget: Label,
        falseTarget: Label,
        fallThroughMode: JSC.FallThroughMode,
        in context: inout GeneratorContext
    ) {
        if arena.value[node].needsDebugHook {
            emitDebugHook(node, in: &context)
        }

        // Reverse the true and false targets.
        emitNodeInConditionContext(
            unary.expr,
            trueTarget: falseTarget,
            falseTarget: trueTarget,
            fallThroughMode: JSC.invert(fallThroughMode),
            in: &context
        )
    }
}

// MARK: Binary operators

// The TriState BinaryOpNode::tryFoldToBranch computes.
enum FoldedBranch {
    case indeterminate
    case `true`
    case `false`
}

extension BytecodeGenerator {
    private func isStringAdd(_ node: ExprID) -> BinaryOpNode? {
        guard case .binaryOp(let binary) = arena.value[node].kind, binary.operation == .add,
            arena.value[node].resultDescriptor.definitelyIsString()
        else {
            return nil
        }
        return binary
    }

    // BinaryOpNode::emitStrcat:
    //
    // This node generates an op_strcat operation.  This opcode can handle concatenation of three or
    // more values, where we can determine a set of separate op_add operations would be operating on
    // string values.
    //
    // This function expects to be operating on a graph of AST nodes looking something like this:
    //
    //     (a)...     (b)
    //          \   /
    //           (+)     (c)
    //              \   /
    //      [d]     ((+))
    //         \    /
    //          [+=]
    //
    // The assignment operation is optional, if it exists the register holding the value on the
    // lefthand side of the assignment should be passing as the optional 'lhs' argument.
    //
    // The method should be called on the node at the root of the tree of regular binary add
    // operations (marked in the diagram with a double set of parentheses).  This node must
    // be performing a string concatenation (determined by statically detecting that at least
    // one child must be a string).
    //
    // Since the minimum number of values being concatenated together is expected to be 3, if
    // a lhs to a concatenating assignment is not provided then the  root add should have at
    // least one left child that is also an add that can be determined to be operating on strings.
    // Out of line: a string concatenation is rare beside the common binary op.
    @inline(never)
    fileprivate mutating func emitStrcat(
        _ add: BinaryOpNode,
        _ dst: RegisterID?,
        lhs: RegisterID? = nil,
        emitExpressionInfoForMe: ThrowableExpressionData? = nil,
        in context: inout GeneratorContext
    ) -> RegisterID {
        // Create a list of expressions for all the adds in the tree of nodes we can convert into
        // a string concatenation.  The rightmost node (c) is added first.  The rightmost node is
        // added first, and the leftmost child is never added, so the vector produced for the
        // example above will be [ c, b ].
        var reverseExpressionList = scratch.value.expressionLists.take()
        defer { scratch.value.expressionLists.give(&reverseExpressionList) }
        reverseExpressionList.reserveCapacity(16)
        reverseExpressionList.append(add.rhs)

        // Examine the left child of the add.  So long as this is a string add, add its right-child
        // to the list, and keep processing along the left fork.
        var leftMostAddChild = add.lhs
        while let leftAdd = isStringAdd(leftMostAddChild) {
            reverseExpressionList.append(leftAdd.rhs)
            leftMostAddChild = leftAdd.lhs
        }

        var temporaryRegisters = scratch.value.registerLists.take()
        temporaryRegisters.reserveCapacity(16)
        defer {
            for position in temporaryRegisters.indices { scratch.value.registers.releaseUse(temporaryRegisters[position]) }
            scratch.value.registerLists.give(&temporaryRegisters)
        }
        func appendTemporary(_ generator: inout BytecodeGenerator, _ context: inout GeneratorContext) {
            let temporary = generator.newTemporary(in: &context)
            generator.scratch.value.registers.retainUse(temporary)
            temporaryRegisters.append(temporary)
        }

        // If there is an assignment, allocate a temporary to hold the lhs after conversion.
        // We could possibly avoid this (the lhs is converted last anyway, we could let the
        // op_strcat node handle its conversion if required).
        if lhs != nil {
            appendTemporary(&self, &context)
        }

        // Emit code for the leftmost node ((a) in the example).
        appendTemporary(&self, &context)
        var leftMostAddChildTempRegister: RegisterID? = temporaryRegisters[temporaryRegisters.count - 1]
        emitNode(leftMostAddChildTempRegister, leftMostAddChild, in: &context)

        // Note on ordering of conversions:
        //
        // We maintain the same ordering of conversions as we would see if the concatenations
        // was performed as a sequence of adds (otherwise this optimization could change
        // behaviour should an object have been provided a valueOf or toString method).
        //
        // Considering the above example, the sequnce of execution is:
        //     * evaluate operand (a)
        //     * evaluate operand (b)
        //     * convert (a) to primitive   <-  (this would be triggered by the first add)
        //     * convert (b) to primitive   <-  (ditto)
        //     * evaluate operand (c)
        //     * convert (c) to primitive   <-  (this would be triggered by the second add)
        // And optionally, if there is an assignment:
        //     * convert (d) to primitive   <-  (this would be triggered by the assigning addition)
        //
        // As such we do not plant an op to convert the leftmost child now.  Instead, use
        // 'leftMostAddChildTempRegister' as a flag to trigger generation of the conversion
        // once the second node has been generated.  However, if the leftmost child is an
        // immediate we can trivially determine that no conversion will be required.
        // If this is the case
        if leftMostAddChild.kind(in: arena.value.expressions).isString {
            leftMostAddChildTempRegister = nil
        }

        while !reverseExpressionList.isEmpty {
            let node = reverseExpressionList.removeLast()
            // Emit the code for the current node.
            appendTemporary(&self, &context)
            let current = temporaryRegisters[temporaryRegisters.count - 1]
            emitNode(current, node, in: &context)

            // On the first iteration of this loop, when we first reach this point we have just
            // generated the second node, which means it is time to convert the leftmost operand.
            if let leftMost = leftMostAddChildTempRegister {
                emitToPrimitive(leftMost, leftMost, in: &context)
                leftMostAddChildTempRegister = nil // Only do this once.
            }
            // Plant a conversion for this node, if necessary.
            if !node.kind(in: arena.value.expressions).isString {
                emitToPrimitive(current, current, in: &context)
            }
        }
        assert(temporaryRegisters.count >= 3)

        // Certain read-modify nodes require expression info to be emitted *after* m_right has been generated.
        // If this is required the node is passed as 'emitExpressionInfoForMe'; do so now.
        if let data = emitExpressionInfoForMe {
            emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
        }
        // If there is an assignment convert the lhs now.  This will also copy lhs to
        // the temporary register we allocated for it.
        if let lhs {
            emitToPrimitive(temporaryRegisters[0], lhs, in: &context)
        }

        return emitStrcat(
            finalDestination(dst, temporaryRegisters[0], in: &context),
            temporaryRegisters[0],
            count: Int32(truncatingIfNeeded: temporaryRegisters.count),
            in: &context
        )
    }

    // BinaryOpNode::emitBytecodeInConditionContext
    private mutating func emitBinaryOpBytecodeInConditionContext(
        _ node: ExprID,
        _ binary: BinaryOpNode,
        trueTarget: Label,
        falseTarget: Label,
        fallThroughMode: JSC.FallThroughMode,
        in context: inout GeneratorContext
    ) {
        let (branchCondition, branchExpression) = tryFoldToBranch(binary, in: &context)

        if arena.value[node].needsDebugHook {
            if branchCondition != .indeterminate {
                emitDebugHook(node, in: &context)
            }
        }

        switch branchCondition {
        case .indeterminate:
            emitExpressionBytecodeInConditionContext(
                node,
                trueTarget: trueTarget,
                falseTarget: falseTarget,
                fallThroughMode: fallThroughMode,
                in: &context
            )
        case .true:
            emitNodeInConditionContext(
                requireExpression(branchExpression),
                trueTarget: trueTarget,
                falseTarget: falseTarget,
                fallThroughMode: fallThroughMode,
                in: &context
            )
        case .false:
            emitNodeInConditionContext(
                requireExpression(branchExpression),
                trueTarget: falseTarget,
                falseTarget: trueTarget,
                fallThroughMode: JSC.invert(fallThroughMode),
                in: &context
            )
        }
    }

    private func requireExpression(_ node: ExprID?) -> ExprID {
        guard let node else {
            preconditionFailure("a folded branch has an expression")
        }
        return node
    }

    // What canFoldToBranch and tryFoldToBranch read of a constant's JSValue; nil is the empty JSValue.
    private struct FoldedConstant {
        var isBoolean: Bool
        var int32: Int32?
        var pureToBooleanIsFalse: Bool
    }

    private mutating func foldedConstant(_ node: ExprID, in context: inout GeneratorContext) -> FoldedConstant? {
        let value = constantValue(node, in: &context)
        if value.isEmpty() {
            return nil
        }
        return FoldedConstant(
            isBoolean: GeneratorContext.encodedIsBoolean(value),
            int32: GeneratorContext.encodedIsInt32(value) ? GeneratorContext.encodedAsInt32(value) : nil,
            pureToBooleanIsFalse: context.pureToBoolean(value) == .False
        )
    }

    // canFoldToBranch
    private func canFoldToBranch(_ opcodeID: OpcodeID, _ branchExpression: ExprID, _ constant: FoldedConstant) -> Bool {
        let expressionType = arena.value[branchExpression].resultDescriptor

        if expressionType.definitelyIsBoolean() && constant.isBoolean {
            return true
        } else if expressionType.definitelyIsBoolean(), let value = constant.int32, value == 0 || value == 1 {
            return opcodeID == .eq || opcodeID == .neq // Strict equality is false in the case of type mismatch.
        } else if expressionType.isInt32(), constant.int32 == 0 {
            return true
        }

        return false
    }

    // BinaryOpNode::tryFoldToBranch
    private mutating func tryFoldToBranch(
        _ binary: BinaryOpNode,
        in context: inout GeneratorContext
    )
        -> (FoldedBranch, ExprID?)
    {
        let constant: ExprID
        let branchExpression: ExprID
        if binary.lhs.kind(in: arena.value.expressions).isConstant {
            constant = binary.lhs
            branchExpression = binary.rhs
        } else if binary.rhs.kind(in: arena.value.expressions).isConstant {
            constant = binary.rhs
            branchExpression = binary.lhs
        } else {
            return (.indeterminate, nil)
        }

        let opcodeID = binary.opcodeID
        guard let value = foldedConstant(constant, in: &context) else {
            return (.indeterminate, branchExpression)
        }
        guard canFoldToBranch(opcodeID, branchExpression, value) else {
            return (.indeterminate, branchExpression)
        }

        if opcodeID == .eq || opcodeID == .stricteq {
            return (!value.pureToBooleanIsFalse ? .true : .false, branchExpression)
        } else if opcodeID == .neq || opcodeID == .nstricteq {
            return (value.pureToBooleanIsFalse ? .true : .false, branchExpression)
        }
        return (.indeterminate, branchExpression)
    }

    // An operand known to be a uint32: an unsigned right shift, or a non-negative int32 constant.
    private enum UInt32Operand { case uint32, constant }

    private func uint32Operand(_ node: ExprID) -> UInt32Operand? {
        if case .binaryOp(let operand) = arena.value[node].kind, operand.opcodeID == .urshift {
            return .uint32
        }
        if case .number(let number) = arena.value[node].kind, number.isIntegerNode {
            if let value = Int32(exactly: number.value), value >= 0, !(number.value == 0 && number.value.sign == .minus) {
                return .constant
            }
        }
        return nil
    }

    // Both operands are uint32 and one is a shift, so the comparison is an unsigned one.
    private func isUInt32Comparison(_ binary: BinaryOpNode) -> Bool {
        guard let leftResult = uint32Operand(binary.lhs), let rightResult = uint32Operand(binary.rhs) else {
            return false
        }
        return leftResult == .uint32 || rightResult == .uint32
    }

    // A comparison of uint32 operands (rare), out of line so the common binary op stays small.
    @inline(never)
    private mutating func emitUInt32ComparisonBytecode(
        _ binary: BinaryOpNode,
        _ opcodeID: OpcodeID,
        _ position: JSC.JSTextPosition,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        let left = binary.lhs
        let right = binary.rhs
        // A result type is the parser's, so it is read before the operands are emitted.
        let leftType = arena.value[left].resultDescriptor
        let rightType = arena.value[right].resultDescriptor
        for operand in [left, right] {
            if case .binaryOp(let operandBinary) = arena.value[operand].kind {
                assert(operandBinary.opcodeID == .urshift)
                unsignedResultOmitted.insert(operand)
            }
        }
        var src1 = unwrap(
            emitNodeForLeftHandSide(
                left,
                rightHasAssignments: binary.rightHasAssignments,
                rightIsPure: isPure(right, in: &context),
                in: &context
            )
        )
        var src2 = unwrap(retain(emitNode(right, in: &context)))
        defer {
            scratch.value.registers.releaseUse(src1)
            scratch.value.registers.releaseUse(src2)
        }
        emitExpressionInfo(divot: position, divotStart: position, divotEnd: position, in: &context)

        // Since the both sides only accept Int32, replacing operands is not observable to users.
        let resultOp: OpcodeID
        let replaceOperands: Bool
        switch opcodeID {
        case .less:
            (resultOp, replaceOperands) = (.below, false)
        case .lesseq:
            (resultOp, replaceOperands) = (.beloweq, false)
        case .greater:
            (resultOp, replaceOperands) = (.below, true)
        case .greatereq:
            (resultOp, replaceOperands) = (.beloweq, true)
        default:
            preconditionFailure("unreachable")
        }
        var operandTypes = JSC.OperandTypes(leftType, rightType)
        if replaceOperands {
            swap(&src1, &src2)
            operandTypes = JSC.OperandTypes(rightType, leftType)
        }
        return emitBinaryOp(
            resultOp,
            dst: finalDestination(dst, src1, in: &context),
            src1,
            src2,
            operandTypes,
            in: &context
        )
    }

    // BinaryOpNode::emitBytecode. The node is read by binaryOpPlan, in a frame of its own, and the special forms are
    // emitted by emitSpecialBinaryOpBytecode: an unoptimized build gives each node, kind and payload temporary of
    // those reads a stack slot, and in this frame they would stay on the stack at every level of a nested operand.
    mutating func emitBinaryOpBytecode(
        _ node: ExprID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    )
        -> RegisterID?
    {
        switch binaryOpPlan(node) {
        case .special(let special):
            return emitSpecialBinaryOpBytecode(special, dst, in: &context)
        case .operands(let operands):
            let opcodeID = operands.opcodeID

            let src1 = unwrap(
                emitNodeForLeftHandSide(
                    operands.left,
                    rightHasAssignments: operands.rightHasAssignments,
                    rightIsPure: isPure(operands.right, in: &context),
                    in: &context
                )
            )
            defer { scratch.value.registers.releaseUse(src1) }
            let wasTypeof = lastOpcodeID == .typeof
            let src2 = unwrap(retain(emitNode(operands.right, in: &context)))
            defer { scratch.value.registers.releaseUse(src2) }
            let position = operands.position
            emitExpressionInfo(divot: position, divotStart: position, divotEnd: position, in: &context)
            if wasTypeof && (opcodeID == .neq || opcodeID == .nstricteq) {
                return emitNegatedTypeofComparison(opcodeID, dst, src1, src2, in: &context)
            }
            let result = emitBinaryOp(
                opcodeID,
                dst: finalDestination(dst, src1, in: &context),
                src1,
                src2,
                operands.operandTypes,
                in: &context
            )
            if opcodeID == .urshift && !dst.isIgnoredResult && !unsignedResultOmitted.contains(node) {
                return emitUnaryOp(.unsigned, dst: result, result, in: &context)
            }
            return result
        }
    }

    // What emitBinaryOpBytecode emits for a binary op node: one of the special forms, or the common op of its operands.
    private enum BinaryOpPlan {
        case special(SpecialBinaryOp)
        case operands(BinaryOpOperands)
    }

    // The binary op forms emitSpecialBinaryOpBytecode emits instead of the common op.
    private enum SpecialBinaryOp {
        case equal(BinaryOpNode)
        case strictEqual(BinaryOpNode)
        case uint32Comparison(BinaryOpNode, OpcodeID, JSC.JSTextPosition)
        case stringAdd(BinaryOpNode, JSC.JSTextPosition)
        case notEqualNull(BinaryOpNode)
    }

    // The common binary op's operands, in emission order, and what it emits after them.
    private struct BinaryOpOperands {
        let opcodeID: OpcodeID
        let position: JSC.JSTextPosition
        let left: ExprID
        let right: ExprID
        let operandTypes: JSC.OperandTypes
        let rightHasAssignments: Bool
    }

    private func binaryOpPlan(_ node: ExprID) -> BinaryOpPlan {
        guard case .binaryOp(let binary) = arena.value[node].kind else {
            preconditionFailure("not a binary op node")
        }
        switch binary.operation {
        case .equal:
            return .special(.equal(binary))
        case .strictEqual:
            return .special(.strictEqual(binary))
        default:
            break
        }

        let opcodeID = binary.opcodeID
        let position = arena.value[node].position

        if opcodeID == .less || opcodeID == .lesseq || opcodeID == .greater || opcodeID == .greatereq,
            isUInt32Comparison(binary)
        {
            return .special(.uint32Comparison(binary, opcodeID, position))
        }

        if opcodeID == .add, let leftAdd = isStringAdd(binary.lhs) {
            _ = leftAdd
            return .special(.stringAdd(binary, position))
        }

        if opcodeID == .neq {
            if binary.lhs.kind(in: arena.value.expressions).isNull || binary.rhs.kind(in: arena.value.expressions).isNull {
                return .special(.notEqualNull(binary))
            }
        }

        var left = binary.lhs
        var right = binary.rhs
        if opcodeID == .neq || opcodeID == .nstricteq {
            if left.kind(in: arena.value.expressions).isString {
                swap(&left, &right)
            }
        }
        // Read before the operands are emitted: a result type is the parser's.
        return .operands(
            BinaryOpOperands(
                opcodeID: opcodeID,
                position: position,
                left: left,
                right: right,
                operandTypes: JSC.OperandTypes(arena.value[left].resultDescriptor, arena.value[right].resultDescriptor),
                rightHasAssignments: binary.rightHasAssignments
            )
        )
    }

    private mutating func emitSpecialBinaryOpBytecode(
        _ special: SpecialBinaryOp,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        switch special {
        case .equal(let binary):
            return emitEqualBytecode(binary, dst, in: &context)
        case .strictEqual(let binary):
            return emitStrictEqualBytecode(binary, dst, in: &context)
        case .uint32Comparison(let binary, let opcodeID, let position):
            return emitUInt32ComparisonBytecode(binary, opcodeID, position, dst, in: &context)
        case .stringAdd(let binary, let position):
            emitExpressionInfo(divot: position, divotStart: position, divotEnd: position, in: &context)
            return emitStrcat(binary, dst, in: &context)
        case .notEqualNull(let binary):
            return emitNotEqualNullBytecode(binary, dst, in: &context)
        }
    }

    // `x != null`: one neq_null of the other operand (rare beside the common binary op).
    @inline(never)
    private mutating func emitNotEqualNullBytecode(
        _ binary: BinaryOpNode,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        let src = unwrap(
            retain(emitNode(binary.lhs.kind(in: arena.value.expressions).isNull ? binary.rhs : binary.lhs, in: &context))
        )
        defer { scratch.value.registers.releaseUse(src) }
        return emitUnaryOp(.neqNull, dst: finalDestination(dst, src, in: &context), src, in: &context)
    }

    // `typeof x != y` / `!==`: the equality op then a not (rare beside the common binary op).
    @inline(never)
    private mutating func emitNegatedTypeofComparison(
        _ opcodeID: OpcodeID,
        _ dst: RegisterID?,
        _ src1: RegisterID,
        _ src2: RegisterID,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        let tmp = tempDestination(dst, in: &context)
        scratch.value.registers.retainUse(tmp)
        defer { scratch.value.registers.releaseUse(tmp) }
        _ = emitEqualityOp(
            opcodeID == .neq ? .eq : .stricteq,
            dst: finalDestination(tmp, src1, in: &context),
            src1,
            src2,
            in: &context
        )
        return emitUnaryOp(.not, dst: finalDestination(dst, tmp, in: &context), tmp, in: &context)
    }

    // EqualNode::emitBytecode. Out of line: `==` as a value (not a condition) is rare beside the other binary ops.
    @inline(never)
    private mutating func emitEqualBytecode(
        _ binary: BinaryOpNode,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    )
        -> RegisterID?
    {
        if binary.lhs.kind(in: arena.value.expressions).isNull || binary.rhs.kind(in: arena.value.expressions).isNull {
            let src = unwrap(
                retain(emitNode(binary.lhs.kind(in: arena.value.expressions).isNull ? binary.rhs : binary.lhs, in: &context))
            )
            defer { scratch.value.registers.releaseUse(src) }
            return emitUnaryOp(.eqNull, dst: finalDestination(dst, src, in: &context), src, in: &context)
        }

        var left = binary.lhs
        var right = binary.rhs
        if left.kind(in: arena.value.expressions).isString {
            swap(&left, &right)
        }

        let src1 = unwrap(
            emitNodeForLeftHandSide(
                left,
                rightHasAssignments: binary.rightHasAssignments,
                rightIsPure: isPure(binary.rhs, in: &context),
                in: &context
            )
        )
        defer { scratch.value.registers.releaseUse(src1) }
        let src2 = unwrap(retain(emitNode(right, in: &context)))
        defer { scratch.value.registers.releaseUse(src2) }
        return emitEqualityOp(.eq, dst: finalDestination(dst, src1, in: &context), src1, src2, in: &context)
    }

    // StrictEqualNode::emitBytecode. Out of line, as `==`.
    @inline(never)
    private mutating func emitStrictEqualBytecode(
        _ binary: BinaryOpNode,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        var left = binary.lhs
        var right = binary.rhs
        if left.kind(in: arena.value.expressions).isString {
            swap(&left, &right)
        }

        let src1 = unwrap(
            emitNodeForLeftHandSide(
                left,
                rightHasAssignments: binary.rightHasAssignments,
                rightIsPure: isPure(binary.rhs, in: &context),
                in: &context
            )
        )
        defer { scratch.value.registers.releaseUse(src1) }
        let src2 = unwrap(retain(emitNode(right, in: &context)))
        defer { scratch.value.registers.releaseUse(src2) }
        return emitEqualityOp(.stricteq, dst: finalDestination(dst, src1, in: &context), src1, src2, in: &context)
    }

    // InstanceOfNode::emitBytecode
    mutating func emitInstanceOfBytecode(
        _ node: ExprID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    )
        -> RegisterID?
    {
        guard case .instanceOf(let instanceOf) = arena.value[node].kind else {
            preconditionFailure("not an instanceof node")
        }
        let binary = instanceOf.binary
        let data = instanceOf.exceptionData
        let value = unwrap(
            emitNodeForLeftHandSide(
                binary.lhs,
                rightHasAssignments: binary.rightHasAssignments,
                rightIsPure: isPure(binary.rhs, in: &context),
                in: &context
            )
        )
        defer { scratch.value.registers.releaseUse(value) }
        let dstReg = finalDestination(dst, value, in: &context)
        scratch.value.registers.retainUse(dstReg)
        defer { scratch.value.registers.releaseUse(dstReg) }
        let constructor = unwrap(retain(emitNode(binary.rhs, in: &context)))
        defer { scratch.value.registers.releaseUse(constructor) }
        let hasInstanceOrPrototype = newRetainedTemporary(in: &context)
        defer { scratch.value.registers.releaseUse(hasInstanceOrPrototype) }
        emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
        return emitInstanceof(
            dstReg,
            value: value,
            constructor: constructor,
            hasInstanceOrPrototype: hasInstanceOrPrototype,
            in: &context
        )
    }

    // InNode::emitBytecode
    mutating func emitInBytecode(_ node: ExprID, _ dst: RegisterID?, in context: inout GeneratorContext) -> RegisterID? {
        guard case .in(let inNode) = arena.value[node].kind else {
            preconditionFailure("not an in node")
        }
        let binary = inNode.binary
        let data = inNode.exceptionData
        if case .privateIdentifier(let name) = arena.value[binary.lhs].kind {
            let base = unwrap(retain(emitNode(binary.rhs, in: &context)))
            defer { scratch.value.registers.releaseUse(base) }

            let ident = identifier(name, in: &context)
            let privateTraits = getPrivateTraits(ident, in: &context)
            let variable = variable(ident, in: &context)

            if privateTraits.isField() {
                let privateName = emitLoadPrivateName(variable, in: &context)
                scratch.value.registers.retainUse(privateName)
                defer { scratch.value.registers.releaseUse(privateName) }
                return emitHasPrivateName(
                    finalDestination(dst, base, in: &context),
                    base: base,
                    property: privateName,
                    in: &context
                )
            }

            assert(privateTraits.isPrivateMethodOrAccessor())
            let scope = unwrap(retain(emitResolveScope(nil, variable, in: &context)))
            defer { scratch.value.registers.releaseUse(scope) }
            // Private names are always captured.
            let privateBrand = emitGetPrivateBrand(
                newTemporary(in: &context),
                scope: scope,
                isStatic: privateTraits.isStatic(),
                in: &context
            )
            scratch.value.registers.retainUse(privateBrand)
            defer { scratch.value.registers.releaseUse(privateBrand) }
            return emitHasPrivateBrand(
                finalDestination(dst, base, in: &context),
                base: base,
                brand: privateBrand,
                isStatic: privateTraits.isStatic(),
                in: &context
            )
        }

        if nonIndexStringElement(binary.lhs, in: &context) != nil, case .string(let value) = arena.value[binary.lhs].kind {
            let base = unwrap(retain(emitNode(binary.rhs, in: &context)))
            defer { scratch.value.registers.releaseUse(base) }
            emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
            return emitInById(
                finalDestination(dst, base, in: &context),
                base: base,
                property: identifier(value, in: &context),
                in: &context
            )
        }

        let key = unwrap(
            emitNodeForLeftHandSide(
                binary.lhs,
                rightHasAssignments: binary.rightHasAssignments,
                rightIsPure: isPure(binary.rhs, in: &context),
                in: &context
            )
        )
        defer { scratch.value.registers.releaseUse(key) }
        let base = unwrap(retain(emitNode(binary.rhs, in: &context)))
        defer { scratch.value.registers.releaseUse(base) }
        emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
        return emitInByVal(finalDestination(dst, key, in: &context), property: key, base: base, in: &context)
    }
}

// MARK: Logical, coalesce, conditional and comma

extension BytecodeGenerator {
    // LogicalOpNode::emitBytecode
    mutating func emitLogicalOpBytecode(
        _ node: ExprID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    )
        -> RegisterID?
    {
        guard case .logicalOp(let logical) = arena.value[node].kind else {
            preconditionFailure("not a logical op node")
        }
        if dst.isIgnoredResult {
            let afterExpr1 = newLabel()
            defer { sink.labels.releaseUse(afterExpr1) }
            let afterExpr2 = newLabel()
            defer { sink.labels.releaseUse(afterExpr2) }
            if logical.operator == .and {
                emitNodeInConditionContext(
                    logical.expr1,
                    trueTarget: afterExpr1,
                    falseTarget: afterExpr2,
                    fallThroughMode: JSC.FallThroughMeansTrue,
                    in: &context
                )
            } else {
                emitNodeInConditionContext(
                    logical.expr1,
                    trueTarget: afterExpr2,
                    falseTarget: afterExpr1,
                    fallThroughMode: JSC.FallThroughMeansFalse,
                    in: &context
                )
            }
            emitLabel(afterExpr1, in: &context)

            emitNodeInTailPosition(dst, logical.expr2, in: &context)
            emitLabel(afterExpr2, in: &context)
            return dst
        }

        let temp = tempDestination(dst, in: &context)
        scratch.value.registers.retainUse(temp)
        defer { scratch.value.registers.releaseUse(temp) }
        let target = newLabel()
        defer { sink.labels.releaseUse(target) }

        emitNode(temp, logical.expr1, in: &context)
        if logical.operator == .and {
            emitJumpIfFalse(temp, target, in: &context)
        } else {
            emitJumpIfTrue(temp, target, in: &context)
        }
        emitNodeInTailPosition(temp, logical.expr2, in: &context)
        emitLabel(target, in: &context)

        return move(dst, temp, in: &context)
    }

    // LogicalOpNode::emitBytecodeInConditionContext
    private mutating func emitLogicalOpBytecodeInConditionContext(
        _ node: ExprID,
        _ logical: LogicalOpNode,
        trueTarget: Label,
        falseTarget: Label,
        fallThroughMode: JSC.FallThroughMode,
        in context: inout GeneratorContext
    ) {
        if arena.value[node].needsDebugHook {
            emitDebugHook(node, in: &context)
        }

        let afterExpr1 = newLabel()
        defer { sink.labels.releaseUse(afterExpr1) }
        if logical.operator == .and {
            emitNodeInConditionContext(
                logical.expr1,
                trueTarget: afterExpr1,
                falseTarget: falseTarget,
                fallThroughMode: JSC.FallThroughMeansTrue,
                in: &context
            )
        } else {
            emitNodeInConditionContext(
                logical.expr1,
                trueTarget: trueTarget,
                falseTarget: afterExpr1,
                fallThroughMode: JSC.FallThroughMeansFalse,
                in: &context
            )
        }
        emitLabel(afterExpr1, in: &context)

        emitNodeInConditionContext(
            logical.expr2,
            trueTarget: trueTarget,
            falseTarget: falseTarget,
            fallThroughMode: fallThroughMode,
            in: &context
        )
    }

    // CoalesceNode::emitBytecode
    mutating func emitCoalesceBytecode(
        _ node: ExprID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    )
        -> RegisterID?
    {
        guard case .coalesce(let coalesce) = arena.value[node].kind else {
            preconditionFailure("not a coalesce node")
        }
        let temp = tempDestination(dst, in: &context)
        scratch.value.registers.retainUse(temp)
        defer { scratch.value.registers.releaseUse(temp) }
        let endLabel = newLabel()
        defer { sink.labels.releaseUse(endLabel) }

        if coalesce.hasAbsorbedOptionalChain {
            pushOptionalChainTarget()
        }
        emitNode(temp, coalesce.expr1, in: &context)
        emitJumpIfFalse(emitIsUndefinedOrNull(newTemporary(in: &context), temp, in: &context), endLabel, in: &context)

        if coalesce.hasAbsorbedOptionalChain {
            popOptionalChainTarget(in: &context)
        }
        emitNodeInTailPosition(temp, coalesce.expr2, in: &context)

        emitLabel(endLabel, in: &context)
        return move(dst, temp, in: &context)
    }

    // CoalesceNode::emitBytecodeInConditionContext
    private mutating func emitCoalesceBytecodeInConditionContext(
        _ node: ExprID,
        _ coalesce: CoalesceNode,
        trueTarget: Label,
        falseTarget: Label,
        fallThroughMode: JSC.FallThroughMode,
        in context: inout GeneratorContext
    ) {
        if arena.value[node].needsDebugHook {
            emitDebugHook(node, in: &context)
        }

        let nullishTarget = newLabel()
        defer { sink.labels.releaseUse(nullishTarget) }

        if coalesce.hasAbsorbedOptionalChain {
            pushOptionalChainTarget(nullishTarget)
        }
        let value = unwrap(retain(emitNode(coalesce.expr1, in: &context)))
        defer { scratch.value.registers.releaseUse(value) }
        emitJumpIfTrue(emitIsUndefinedOrNull(newTemporary(in: &context), value, in: &context), nullishTarget, in: &context)
        if coalesce.hasAbsorbedOptionalChain {
            discardOptionalChainTarget()
        }

        if fallThroughMode == JSC.FallThroughMeansTrue {
            emitJumpIfFalse(value, falseTarget, in: &context)
            emitJump(trueTarget, in: &context)
        } else {
            emitJumpIfTrue(value, trueTarget, in: &context)
            emitJump(falseTarget, in: &context)
        }

        emitLabel(nullishTarget, in: &context)
        emitNodeInConditionContext(
            coalesce.expr2,
            trueTarget: trueTarget,
            falseTarget: falseTarget,
            fallThroughMode: fallThroughMode,
            in: &context
        )
    }

    // ConditionalNode::emitBytecode
    mutating func emitConditionalBytecode(
        _ node: ExprID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    )
        -> RegisterID?
    {
        guard case .conditional(let conditional) = arena.value[node].kind else {
            preconditionFailure("not a conditional node")
        }
        let newDst = finalDestination(dst, in: &context)
        scratch.value.registers.retainUse(newDst)
        defer { scratch.value.registers.releaseUse(newDst) }
        let beforeElse = newLabel()
        defer { sink.labels.releaseUse(beforeElse) }
        let afterElse = newLabel()
        defer { sink.labels.releaseUse(afterElse) }

        let beforeThen = newLabel()
        defer { sink.labels.releaseUse(beforeThen) }
        emitNodeInConditionContext(
            conditional.logical,
            trueTarget: beforeThen,
            falseTarget: beforeElse,
            fallThroughMode: JSC.FallThroughMeansTrue,
            in: &context
        )
        emitLabel(beforeThen, in: &context)

        emitProfileControlFlow(Int32(truncatingIfNeeded: arena.value[conditional.expr1].startOffset), in: &context)
        emitNodeInTailPosition(newDst, conditional.expr1, in: &context)
        emitJump(afterElse, in: &context)

        emitLabel(beforeElse, in: &context)
        // endOffset is an int: adding 1 in int arithmetic turns -1 (unset) into 0.
        emitProfileControlFlow(arena.value[conditional.expr1].endOffset &+ 1, in: &context)
        emitNodeInTailPosition(newDst, conditional.expr2, in: &context)

        emitLabel(afterElse, in: &context)

        emitProfileControlFlow(arena.value[conditional.expr2].endOffset &+ 1, in: &context)

        return newDst
    }

    // ConditionalNode::emitBytecodeInConditionContext
    private mutating func emitConditionalBytecodeInConditionContext(
        _ node: ExprID,
        _ conditional: ConditionalNode,
        trueTarget: Label,
        falseTarget: Label,
        fallThroughMode: JSC.FallThroughMode,
        in context: inout GeneratorContext
    ) {
        if arena.value[node].needsDebugHook {
            emitDebugHook(node, in: &context)
        }

        let beforeThen = newLabel()
        defer { sink.labels.releaseUse(beforeThen) }
        let beforeElse = newLabel()
        defer { sink.labels.releaseUse(beforeElse) }
        let end = newLabel()
        defer { sink.labels.releaseUse(end) }

        emitNodeInConditionContext(
            conditional.logical,
            trueTarget: beforeThen,
            falseTarget: beforeElse,
            fallThroughMode: JSC.FallThroughMeansTrue,
            in: &context
        )
        emitLabel(beforeThen, in: &context)

        emitNodeInConditionContext(
            conditional.expr1,
            trueTarget: trueTarget,
            falseTarget: falseTarget,
            fallThroughMode: fallThroughMode,
            in: &context
        )
        emitJump(end, in: &context)

        emitLabel(beforeElse, in: &context)
        emitNodeInConditionContext(
            conditional.expr2,
            trueTarget: trueTarget,
            falseTarget: falseTarget,
            fallThroughMode: fallThroughMode,
            in: &context
        )

        emitLabel(end, in: &context)
    }

    // CommaNode::emitBytecode
    mutating func emitCommaBytecode(
        _ node: ExprID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    )
        -> RegisterID?
    {
        guard case .comma(var comma) = arena.value[node].kind else {
            preconditionFailure("not a comma node")
        }
        while let next = comma.next {
            emitNodeInIgnoreResultPosition(comma.expr, in: &context)
            guard case .comma(let nextComma) = arena.value[next].kind else {
                preconditionFailure("a comma list links comma nodes")
            }
            comma = nextComma
        }
        return emitNodeInTailPosition(dst, comma.expr, in: &context)
    }

    // CommaNode::emitBytecodeInConditionContext
    private mutating func emitCommaBytecodeInConditionContext(
        _ node: ExprID,
        _ first: CommaNode,
        trueTarget: Label,
        falseTarget: Label,
        fallThroughMode: JSC.FallThroughMode,
        in context: inout GeneratorContext
    ) {
        if arena.value[node].needsDebugHook {
            emitDebugHook(node, in: &context)
        }

        var comma = first
        while let next = comma.next {
            emitNodeInIgnoreResultPosition(comma.expr, in: &context)
            guard case .comma(let nextComma) = arena.value[next].kind else {
                preconditionFailure("a comma list links comma nodes")
            }
            comma = nextComma
        }
        emitNodeInConditionContext(
            comma.expr,
            trueTarget: trueTarget,
            falseTarget: falseTarget,
            fallThroughMode: fallThroughMode,
            in: &context
        )
    }
}

// MARK: Assignments

// initializationModeForAssignmentContext
func initializationMode(for assignmentContext: AssignmentContext) -> JSC.InitializationMode {
    switch assignmentContext {
    case .declarationStatement:
        .Initialization
    case .constDeclarationStatement, .usingDeclarationStatement, .awaitUsingDeclarationStatement:
        .ConstInitialization
    case .assignmentExpression:
        .NotInitialization
    }
}

extension AssignmentContext {
    // isUsingOrAwaitUsingAssignmentContext
    var isUsingOrAwaitUsing: Bool { self == .usingDeclarationStatement || self == .awaitUsingDeclarationStatement }
}

extension BytecodeGenerator {
    // emitReadModifyAssignment
    fileprivate mutating func emitReadModifyAssignment(
        _ dst: RegisterID,
        _ src1: RegisterID,
        _ right: ExprID,
        _ oper: Operator,
        _ types: JSC.OperandTypes,
        emitExpressionInfoForMe: ThrowableExpressionData? = nil,
        emitReadOnlyExceptionIfNeededForMe: Variable? = nil,
        in context: inout GeneratorContext
    ) -> RegisterID {
        let opcodeID: OpcodeID
        switch oper {
        case .multEq:
            opcodeID = .mul
        case .divEq:
            opcodeID = .div
        case .plusEq:
            if let add = isStringAdd(right) {
                let result = emitStrcat(
                    add,
                    dst,
                    lhs: src1,
                    emitExpressionInfoForMe: emitExpressionInfoForMe,
                    in: &context
                )
                if let variable = emitReadOnlyExceptionIfNeededForMe {
                    _ = emitReadOnlyExceptionIfNeeded(variable, in: &context)
                }
                return result
            }

            opcodeID = .add
        case .minusEq:
            opcodeID = .sub
        case .lShift:
            opcodeID = .lshift
        case .rShift:
            opcodeID = .rshift
        case .urShift:
            opcodeID = .urshift
        case .bitAndEq:
            opcodeID = .bitand
        case .bitXOrEq:
            opcodeID = .bitxor
        case .bitOrEq:
            opcodeID = .bitor
        case .modEq:
            opcodeID = .mod
        case .powEq:
            opcodeID = .pow
        default:
            preconditionFailure("not a read-modify operator")
        }

        let src2 = unwrap(emitNode(right, in: &context))

        if let variable = emitReadOnlyExceptionIfNeededForMe {
            let threwException = emitReadOnlyExceptionIfNeeded(variable, in: &context)
            if threwException {
                return src2
            }
        }

        // Certain read-modify nodes require expression info to be emitted *after* m_right has been generated.
        // If this is required the node is passed as 'emitExpressionInfoForMe'; do so now.
        if let data = emitExpressionInfoForMe {
            emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
        }

        let result = emitBinaryOp(opcodeID, dst: dst, src1, src2, types, in: &context)
        if oper == .urShift {
            return emitUnaryOp(.unsigned, dst: result, result, in: &context)
        }
        return result
    }

    private func readModifyTypes(_ right: ExprID) -> JSC.OperandTypes {
        JSC.OperandTypes(.unknownType(), arena.value[right].resultDescriptor)
    }

    private var resolveModeForPut: JSC.ResolveMode {
        ecmaMode.isStrict() ? JSC.ThrowIfNotFound : JSC.DoNotThrowIfNotFound
    }

    // ReadModifyResolveNode::emitBytecode
    mutating func emitReadModifyResolveBytecode(
        _ node: ExprID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        guard case .readModifyResolve(let readModify) = arena.value[node].kind else {
            preconditionFailure("not a read-modify resolve node")
        }
        let ident = identifier(readModify.identifier, in: &context)
        let data = readModify.exceptionData
        let right = readModify.right
        let newDivot = data.divotStart.advanced(by: ident.lengthAsAdjustment)
        let variable = variable(ident, in: &context)
        if let local = variable.local {
            emitTDZCheckIfNecessary(variable, local, nil, in: &context)
            if variable.isReadOnly {
                return emitReadModifyReadOnlyLocal(readModify, variable, local, dst, in: &context)
            }

            if leftHandSideNeedsCopy(
                rightHasAssignments: readModify.rightHasAssignments,
                rightIsPure: isPure(right, in: &context)
            ) {
                return emitReadModifyCopiedLocal(readModify, local, dst, in: &context)
            }

            let result = emitReadModifyAssignment(
                local,
                local,
                right,
                readModify.operator,
                readModifyTypes(right),
                in: &context
            )
            emitProfileType(result, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)
            return move(dst, result, in: &context)
        }

        emitExpressionInfo(divot: newDivot, divotStart: data.divotStart, divotEnd: newDivot, in: &context)
        let scope = retain(emitResolveScope(nil, variable, in: &context))
        defer { release(scope) }
        let value = emitGetFromScope(newTemporary(in: &context), scope: scope, variable, JSC.ThrowIfNotFound, in: &context)
        scratch.value.registers.retainUse(value)
        defer { scratch.value.registers.releaseUse(value) }
        emitTDZCheckIfNecessary(variable, value, nil, in: &context)
        let result = emitReadModifyAssignment(
            finalDestination(dst, value, in: &context),
            value,
            right,
            readModify.operator,
            readModifyTypes(right),
            emitExpressionInfoForMe: data,
            emitReadOnlyExceptionIfNeededForMe: variable.isReadOnly ? variable : nil,
            in: &context
        )
        scratch.value.registers.retainUse(result)
        defer { scratch.value.registers.releaseUse(result) }
        var returnResult = result
        if !variable.isReadOnly {
            returnResult = emitPutToScope(scope, variable, value: result, resolveModeForPut, .NotInitialization, in: &context)
            emitProfileType(result, variable, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)
        }
        return returnResult
    }

    // `x op= y` on a read-only local (a `const`): the operation, then the read-only error. Out of line: rare beside a
    // read-modify of a writable local.
    @inline(never)
    private mutating func emitReadModifyReadOnlyLocal(
        _ readModify: ReadModifyResolveNode,
        _ variable: Variable,
        _ local: RegisterID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        let data = readModify.exceptionData
        let right = readModify.right
        let result = emitReadModifyAssignment(
            finalDestination(dst, in: &context),
            local,
            right,
            readModify.operator,
            readModifyTypes(right),
            emitReadOnlyExceptionIfNeededForMe: variable,
            in: &context
        )
        emitProfileType(result, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)
        return result
    }

    // `x op= y` on a local whose right side may assign it: the operation on a copy, then the copy stored back. Out of
    // line: rare beside the in-place read-modify.
    @inline(never)
    private mutating func emitReadModifyCopiedLocal(
        _ readModify: ReadModifyResolveNode,
        _ local: RegisterID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        let data = readModify.exceptionData
        let right = readModify.right
        let result = newRetainedTemporary(in: &context)
        defer { scratch.value.registers.releaseUse(result) }
        move(result, local, in: &context)
        _ = emitReadModifyAssignment(
            result,
            result,
            right,
            readModify.operator,
            readModifyTypes(right),
            in: &context
        )
        move(local, result, in: &context)
        emitProfileType(local, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)
        return move(dst, result, in: &context)
    }

    // emitShortCircuitAssignment
    fileprivate mutating func emitShortCircuitAssignment(
        _ value: RegisterID,
        _ oper: Operator,
        _ afterAssignment: Label,
        in context: inout GeneratorContext
    ) {
        switch oper {
        case .coalesceEq:
            emitJumpIfFalse(emitIsUndefinedOrNull(newTemporary(in: &context), value, in: &context), afterAssignment, in: &context)

        case .orEq:
            emitJumpIfTrue(value, afterAssignment, in: &context)

        case .andEq:
            emitJumpIfFalse(value, afterAssignment, in: &context)

        default:
            preconditionFailure("not a short-circuit operator")
        }
    }

    // ShortCircuitReadModifyResolveNode::emitBytecode
    mutating func emitShortCircuitReadModifyResolveBytecode(
        _ node: ExprID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        guard case .shortCircuitReadModifyResolve(let readModify) = arena.value[node].kind else {
            preconditionFailure("not a short-circuit read-modify resolve node")
        }
        let ident = identifier(readModify.identifier, in: &context)
        let data = readModify.exceptionData
        let right = readModify.right
        let newDivot = data.divotStart.advanced(by: ident.lengthAsAdjustment)

        let variable = variable(ident, in: &context)
        let isReadOnly = variable.isReadOnly

        if let local = retain(variable.local) {
            defer { scratch.value.registers.releaseUse(local) }
            emitTDZCheckIfNecessary(variable, local, nil, in: &context)

            if isReadOnly {
                let result = tempDestination(dst, in: &context)
                scratch.value.registers.retainUse(result)
                defer { scratch.value.registers.releaseUse(result) }
                move(result, local, in: &context)

                let afterAssignment = newLabel()
                defer { sink.labels.releaseUse(afterAssignment) }
                emitShortCircuitAssignment(result, readModify.operator, afterAssignment, in: &context)

                emitNode(result, right, in: &context) // Execute side effects first.
                let threwException = emitReadOnlyExceptionIfNeeded(variable, in: &context)

                if !threwException {
                    emitProfileType(result, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)
                }

                emitLabel(afterAssignment, in: &context)
                return move(dst, result, in: &context)
            }

            if leftHandSideNeedsCopy(
                rightHasAssignments: readModify.rightHasAssignments,
                rightIsPure: isPure(right, in: &context)
            ) {
                let result = tempDestination(dst, in: &context)
                scratch.value.registers.retainUse(result)
                defer { scratch.value.registers.releaseUse(result) }
                move(result, local, in: &context)

                let afterAssignment = newLabel()
                defer { sink.labels.releaseUse(afterAssignment) }
                emitShortCircuitAssignment(result, readModify.operator, afterAssignment, in: &context)

                emitNode(result, right, in: &context)
                move(local, result, in: &context)
                emitProfileType(result, variable, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)

                emitLabel(afterAssignment, in: &context)
                return move(dst, result, in: &context)
            }

            let result = local
            scratch.value.registers.retainUse(result)
            defer { scratch.value.registers.releaseUse(result) }

            let afterAssignment = newLabel()
            defer { sink.labels.releaseUse(afterAssignment) }
            emitShortCircuitAssignment(result, readModify.operator, afterAssignment, in: &context)

            emitNode(result, right, in: &context)
            emitProfileType(result, variable, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)

            emitLabel(afterAssignment, in: &context)
            return move(dst, result, in: &context)
        }

        emitExpressionInfo(divot: newDivot, divotStart: data.divotStart, divotEnd: newDivot, in: &context)
        let scope = retain(emitResolveScope(nil, variable, in: &context))
        defer { release(scope) }

        let uncheckedResult = newRetainedTemporary(in: &context)
        defer { scratch.value.registers.releaseUse(uncheckedResult) }

        _ = emitGetFromScope(uncheckedResult, scope: scope, variable, JSC.ThrowIfNotFound, in: &context)
        emitTDZCheckIfNecessary(variable, uncheckedResult, nil, in: &context)

        let afterAssignment = newLabel()
        defer { sink.labels.releaseUse(afterAssignment) }
        emitShortCircuitAssignment(uncheckedResult, readModify.operator, afterAssignment, in: &context)

        emitNode(uncheckedResult, right, in: &context) // Execute side effects first.

        let threwException = isReadOnly && emitReadOnlyExceptionIfNeeded(variable, in: &context)

        if !threwException {
            emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
        }

        if !isReadOnly {
            _ = emitPutToScope(scope, variable, value: uncheckedResult, resolveModeForPut, .NotInitialization, in: &context)
            emitProfileType(uncheckedResult, variable, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)
        }

        emitLabel(afterAssignment, in: &context)
        return move(finalDestination(dst, uncheckedResult, in: &context), uncheckedResult, in: &context)
    }

    // AssignResolveNode::emitBytecode
    mutating func emitAssignResolveBytecode(
        _ node: ExprID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    )
        -> RegisterID?
    {
        guard case .assignResolve(let assign) = arena.value[node].kind else {
            preconditionFailure("not an assign resolve node")
        }
        let ident = identifier(assign.identifier, in: &context)
        let data = assign.exceptionData
        let assignmentContext = assign.assignmentContext
        let variable = variable(ident, in: &context)
        let isReadOnly =
            variable.isReadOnly && assignmentContext != .constDeclarationStatement
            && !assignmentContext.isUsingOrAwaitUsing
        let newDivot = data.divotStart.advanced(by: ident.lengthAsAdjustment)
        if let local = variable.local {
            let result: RegisterID?

            if isReadOnly {
                result = emitNode(dst, assign.right, in: &context) // Execute side effects first.

                if assignmentContext == .assignmentExpression {
                    emitExpressionInfo(divot: newDivot, divotStart: data.divotStart, divotEnd: newDivot, in: &context)
                    emitTDZCheckIfNecessary(variable, local, nil, in: &context)
                }

                _ = emitReadOnlyExceptionIfNeeded(variable, in: &context)
                emitProfileType(result, variable, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)
            } else if (assignmentContext == .assignmentExpression && needsTDZCheck(variable, in: &context))
                || variable.isSpecial
            {
                let tempDst = tempDestination(dst, in: &context)
                scratch.value.registers.retainUse(tempDst)
                defer { scratch.value.registers.releaseUse(tempDst) }
                emitNode(tempDst, assign.right, in: &context) // Execute side effects first.

                if assignmentContext == .assignmentExpression {
                    emitExpressionInfo(divot: newDivot, divotStart: data.divotStart, divotEnd: newDivot, in: &context)
                    emitTDZCheckIfNecessary(variable, local, nil, in: &context)
                }

                move(local, tempDst, in: &context)
                emitProfileType(local, variable, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)
                result = move(dst, tempDst, in: &context)
            } else {
                let right = unwrap(emitNode(local, assign.right, in: &context))
                emitProfileType(right, variable, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)
                result = move(dst, right, in: &context)
            }

            if assignmentContext.isUsingOrAwaitUsing {
                emitPrepareDisposable(
                    local,
                    divot: data.divotStart,
                    isAsync: assignmentContext == .awaitUsingDeclarationStatement,
                    in: &context
                )
            }

            if assignmentContext != .assignmentExpression {
                liftTDZCheckIfPossible(variable, in: &context)
            }
            return result
        }

        if ecmaMode.isStrict() {
            emitExpressionInfo(divot: newDivot, divotStart: data.divotStart, divotEnd: newDivot, in: &context)
        }
        let scope = retain(emitResolveScope(nil, variable, in: &context))
        defer { release(scope) }
        if assignmentContext == .assignmentExpression {
            emitExpressionInfo(divot: newDivot, divotStart: data.divotStart, divotEnd: newDivot, in: &context)
            emitTDZCheckIfNecessary(variable, nil, scope, in: &context)
        }
        let destination = dst.isIgnoredResult ? nil : dst
        let result = unwrap(retain(emitNode(destination, assign.right, in: &context))) // Execute side effects first.
        defer { scratch.value.registers.releaseUse(result) }
        emitExpressionInfo(divot: newDivot, divotStart: data.divotStart, divotEnd: newDivot, in: &context)
        if isReadOnly {
            let threwException = emitReadOnlyExceptionIfNeeded(variable, in: &context)
            if threwException {
                return result
            }
        }
        var returnResult = result
        if !isReadOnly {
            returnResult = emitPutToScope(
                scope,
                variable,
                value: result,
                resolveModeForPut,
                initializationMode(for: assignmentContext),
                in: &context
            )
            emitProfileType(result, variable, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)
        }

        if assignmentContext.isUsingOrAwaitUsing {
            emitPrepareDisposable(
                result,
                divot: data.divotStart,
                isAsync: assignmentContext == .awaitUsingDeclarationStatement,
                in: &context
            )
        }

        if assignmentContext != .assignmentExpression {
            liftTDZCheckIfPossible(variable, in: &context)
        }
        return returnResult
    }

    // AssignDotNode::emitBytecode
    mutating func emitAssignDotBytecode(
        _ node: ExprID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    )
        -> RegisterID?
    {
        guard case .assignDot(let assign) = arena.value[node].kind else {
            preconditionFailure("not an assign dot node")
        }
        let data = assign.exceptionData
        let base = unwrap(
            emitNodeForLeftHandSide(
                assign.base,
                rightHasAssignments: assign.rightHasAssignments,
                rightIsPure: isPure(assign.right, in: &context),
                in: &context
            )
        )
        defer { scratch.value.registers.releaseUse(base) }
        let value = retain(destinationForAssignResult(dst, in: &context))
        defer { release(value) }
        let result = unwrap(retain(emitNode(value, assign.right, in: &context)))
        defer { scratch.value.registers.releaseUse(result) }
        emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
        let forwardResult =
            dst.isIgnoredResult ? result : unwrap(move(tempDestination(result, in: &context), result, in: &context))
        scratch.value.registers.retainUse(forwardResult)
        defer { scratch.value.registers.releaseUse(forwardResult) }
        _ = emitPutProperty(assign, at: arena.value[node].position, base: base, value: forwardResult, in: &context)
        emitProfileType(forwardResult, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)
        return move(dst, forwardResult, in: &context)
    }

    // ReadModifyDotNode::emitBytecode
    mutating func emitReadModifyDotBytecode(
        _ node: ExprID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    )
        -> RegisterID?
    {
        guard case .readModifyDot(let readModify) = arena.value[node].kind else {
            preconditionFailure("not a read-modify dot node")
        }
        let data = readModify.exceptionData
        let base = unwrap(
            emitNodeForLeftHandSide(
                readModify.base,
                rightHasAssignments: readModify.rightHasAssignments,
                rightIsPure: isPure(readModify.right, in: &context),
                in: &context
            )
        )
        defer { scratch.value.registers.releaseUse(base) }

        emitExpressionInfo(
            divot: data.subexpressionDivot,
            divotStart: data.subexpressionStart,
            divotEnd: data.subexpressionEnd,
            in: &context
        )
        var thisValue: RegisterID? = nil
        defer { release(thisValue) }
        let value = emitGetPropertyValue(
            readModify,
            at: arena.value[node].position,
            tempDestination(dst, in: &context),
            base: base,
            thisValue: &thisValue,
            in: &context
        )
        scratch.value.registers.retainUse(value)
        defer { scratch.value.registers.releaseUse(value) }

        let updatedValue = emitReadModifyAssignment(
            finalDestination(dst, value, in: &context),
            value,
            readModify.right,
            readModify.operator,
            readModifyTypes(readModify.right),
            in: &context
        )

        emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
        let ret = emitPutProperty(
            readModify,
            at: arena.value[node].position,
            base: base,
            value: updatedValue,
            thisValue: &thisValue,
            in: &context
        )
        scratch.value.registers.retainUse(ret)
        defer { scratch.value.registers.releaseUse(ret) }
        emitProfileType(updatedValue, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)
        return ret
    }

    // ShortCircuitReadModifyDotNode::emitBytecode
    mutating func emitShortCircuitReadModifyDotBytecode(
        _ node: ExprID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        guard case .shortCircuitReadModifyDot(let readModify) = arena.value[node].kind else {
            preconditionFailure("not a short-circuit read-modify dot node")
        }
        let data = readModify.exceptionData
        let base = unwrap(
            emitNodeForLeftHandSide(
                readModify.base,
                rightHasAssignments: readModify.rightHasAssignments,
                rightIsPure: isPure(readModify.right, in: &context),
                in: &context
            )
        )
        defer { scratch.value.registers.releaseUse(base) }
        var thisValue: RegisterID? = nil
        defer { release(thisValue) }

        let result = tempDestination(dst, in: &context)
        scratch.value.registers.retainUse(result)
        defer { scratch.value.registers.releaseUse(result) }

        emitExpressionInfo(
            divot: data.subexpressionDivot,
            divotStart: data.subexpressionStart,
            divotEnd: data.subexpressionEnd,
            in: &context
        )
        _ = emitGetPropertyValue(readModify, at: arena.value[node].position, result, base: base, thisValue: &thisValue, in: &context)
        let afterAssignment = newLabel()
        defer { sink.labels.releaseUse(afterAssignment) }
        emitShortCircuitAssignment(result, readModify.operator, afterAssignment, in: &context)

        emitNode(result, readModify.right, in: &context)
        emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
        _ = emitPutProperty(readModify, at: arena.value[node].position, base: base, value: result, thisValue: &thisValue, in: &context)
        emitProfileType(result, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)

        emitLabel(afterAssignment, in: &context)
        return move(dst, result, in: &context)
    }

    // AssignErrorNode::emitBytecode
    mutating func emitAssignErrorBytecode(
        _ node: ExprID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    )
        -> RegisterID?
    {
        guard case .assignError(let assign) = arena.value[node].kind else {
            preconditionFailure("not an assign error node")
        }
        assert(arena.value[assign.left].isFunctionCall)
        emitNode(assign.left, in: &context)
        return emitThrowReferenceError(assign.exceptionData, .assignmentNotReference, dst, in: &context)
    }

    // The subscript of AssignBracketNode, ReadModifyBracketNode and ShortCircuitReadModifyBracketNode: never evaluated
    // twice, and converted to a key once the base is known to be subscriptable.
    private mutating func emitBracketSubscript(
        _ subscriptNode: ExprID,
        base: RegisterID,
        rightHasAssignments: Bool,
        right: ExprID,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        var property = emitNodeForLeftHandSideForProperty(
            subscriptNode,
            rightHasAssignments: rightHasAssignments,
            rightIsPure: isPure(right, in: &context),
            in: &context
        )
        if !subscriptNode.kind(in: arena.value.expressions).isNumber && !subscriptNode.kind(in: arena.value.expressions).isString {
            // Never double-evaluate the subscript expression;
            // don't even evaluate it once if the base isn't subscriptable.
            emitRequireObjectCoercible(base, error: .propertyOfUndefinedOrNull, in: &context)
            reassignOperand(
                &property,
                emitToPropertyKeyOrNumber(newTemporary(in: &context), unwrap(property), in: &context)
            )
        }
        return property
    }

    // AssignBracketNode::emitBytecode
    mutating func emitAssignBracketBytecode(
        _ node: ExprID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    )
        -> RegisterID?
    {
        guard case .assignBracket(let assign) = arena.value[node].kind else {
            preconditionFailure("not an assign bracket node")
        }
        var forInContext: Int? = nil
        if let resolve = identifierKind(assign.subscript) {
            let argumentVariable = variable(identifier(resolve.identifier, in: &context), in: &context)
            if argumentVariable.isLocal, let property = argumentVariable.local {
                forInContext = findForInContext(property)
            }
        }

        let data = assign.exceptionData
        let base = unwrap(
            emitNodeForLeftHandSide(
                assign.base,
                rightHasAssignments: assign.subscriptHasAssignments || assign.rightHasAssignments,
                rightIsPure: isPure(assign.subscript, in: &context) && isPure(assign.right, in: &context),
                in: &context
            )
        )
        defer { scratch.value.registers.releaseUse(base) }
        let property = unwrap(
            emitNodeForLeftHandSideForProperty(
                assign.subscript,
                rightHasAssignments: assign.rightHasAssignments,
                rightIsPure: isPure(assign.right, in: &context),
                in: &context
            )
        )
        defer { scratch.value.registers.releaseUse(property) }
        let value = retain(destinationForAssignResult(dst, in: &context))
        defer { release(value) }
        let result = unwrap(retain(emitNode(value, assign.right, in: &context)))
        defer { scratch.value.registers.releaseUse(result) }

        emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
        let forwardResult =
            dst.isIgnoredResult ? result : unwrap(move(tempDestination(result, in: &context), result, in: &context))

        if nonIndexStringElement(assign.subscript, in: &context) != nil, case .string(let name) = arena.value[assign.subscript].kind {
            let ident = identifier(name, in: &context)
            if assign.base.kind(in: arena.value.expressions).isSuperNode {
                let thisValue = ensureThis(in: &context)
                scratch.value.registers.retainUse(thisValue)
                _ = emitPutById(base, thisValue: thisValue, property: ident, value: forwardResult, in: &context)
                scratch.value.registers.releaseUse(thisValue)
            } else {
                _ = emitPutById(base, property: ident, value: forwardResult, in: &context)
            }
        } else {
            if assign.base.kind(in: arena.value.expressions).isSuperNode {
                let thisValue = ensureThis(in: &context)
                scratch.value.registers.retainUse(thisValue)
                _ = emitPutByVal(base, thisValue: thisValue, property: property, value: forwardResult, in: &context)
                scratch.value.registers.releaseUse(thisValue)
            } else {
                if let forInContext {
                    _ = emitEnumeratorPutByVal(forInContext, base: base, property: property, value: forwardResult, in: &context)
                } else {
                    _ = emitPutByVal(base, property: property, value: forwardResult, in: &context)
                }
            }
        }

        emitProfileType(forwardResult, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)
        return move(dst, forwardResult, in: &context)
    }

    // ReadModifyBracketNode::emitBytecode
    mutating func emitReadModifyBracketBytecode(
        _ node: ExprID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    )
        -> RegisterID?
    {
        guard case .readModifyBracket(let readModify) = arena.value[node].kind else {
            preconditionFailure("not a read-modify bracket node")
        }
        let data = readModify.exceptionData
        let base = unwrap(
            emitNodeForLeftHandSide(
                readModify.base,
                rightHasAssignments: readModify.subscriptHasAssignments || readModify.rightHasAssignments,
                rightIsPure: isPure(readModify.subscript, in: &context) && isPure(readModify.right, in: &context),
                in: &context
            )
        )
        defer { scratch.value.registers.releaseUse(base) }
        let property = unwrap(
            emitBracketSubscript(
                readModify.subscript,
                base: base,
                rightHasAssignments: readModify.rightHasAssignments,
                right: readModify.right,
                in: &context
            )
        )
        defer { scratch.value.registers.releaseUse(property) }

        emitExpressionInfo(
            divot: data.subexpressionDivot,
            divotStart: data.subexpressionStart,
            divotEnd: data.subexpressionEnd,
            in: &context
        )
        var thisValue: RegisterID? = nil
        defer { release(thisValue) }
        let value: RegisterID
        if readModify.base.kind(in: arena.value.expressions).isSuperNode {
            reassignOperand(&thisValue, ensureThis(in: &context))
            value = emitGetByVal(
                tempDestination(dst, in: &context),
                base: base,
                thisValue: unwrap(thisValue),
                property: property,
                in: &context
            )
        } else {
            value = emitGetByVal(tempDestination(dst, in: &context), base: base, property: property, in: &context)
        }
        scratch.value.registers.retainUse(value)
        defer { scratch.value.registers.releaseUse(value) }
        let updatedValue = emitReadModifyAssignment(
            finalDestination(dst, value, in: &context),
            value,
            readModify.right,
            readModify.operator,
            readModifyTypes(readModify.right),
            in: &context
        )

        emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
        if readModify.base.kind(in: arena.value.expressions).isSuperNode {
            _ = emitPutByVal(
                base,
                thisValue: unwrap(thisValue),
                property: property,
                value: updatedValue,
                in: &context
            )
        } else {
            _ = emitPutByVal(base, property: property, value: updatedValue, in: &context)
        }
        emitProfileType(updatedValue, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)

        return updatedValue
    }

    // ShortCircuitReadModifyBracketNode::emitBytecode
    mutating func emitShortCircuitReadModifyBracketBytecode(
        _ node: ExprID,
        _ dst: RegisterID?,
        in context: inout GeneratorContext
    ) -> RegisterID? {
        guard case .shortCircuitReadModifyBracket(let readModify) = arena.value[node].kind else {
            preconditionFailure("not a short-circuit read-modify bracket node")
        }
        let data = readModify.exceptionData
        let base = unwrap(
            emitNodeForLeftHandSide(
                readModify.base,
                rightHasAssignments: readModify.subscriptHasAssignments || readModify.rightHasAssignments,
                rightIsPure: isPure(readModify.subscript, in: &context) && isPure(readModify.right, in: &context),
                in: &context
            )
        )
        defer { scratch.value.registers.releaseUse(base) }
        let property = unwrap(
            emitBracketSubscript(
                readModify.subscript,
                base: base,
                rightHasAssignments: readModify.rightHasAssignments,
                right: readModify.right,
                in: &context
            )
        )
        defer { scratch.value.registers.releaseUse(property) }

        var thisValue: RegisterID? = nil
        defer { release(thisValue) }
        let result = tempDestination(dst, in: &context)
        scratch.value.registers.retainUse(result)
        defer { scratch.value.registers.releaseUse(result) }

        emitExpressionInfo(
            divot: data.subexpressionDivot,
            divotStart: data.subexpressionStart,
            divotEnd: data.subexpressionEnd,
            in: &context
        )
        if readModify.base.kind(in: arena.value.expressions).isSuperNode {
            reassignOperand(&thisValue, ensureThis(in: &context))
            _ = emitGetByVal(result, base: base, thisValue: unwrap(thisValue), property: property, in: &context)
        } else {
            _ = emitGetByVal(result, base: base, property: property, in: &context)
        }

        let afterAssignment = newLabel()
        defer { sink.labels.releaseUse(afterAssignment) }
        emitShortCircuitAssignment(result, readModify.operator, afterAssignment, in: &context)

        emitNode(result, readModify.right, in: &context)
        emitExpressionInfo(divot: data.divot, divotStart: data.divotStart, divotEnd: data.divotEnd, in: &context)
        if readModify.base.kind(in: arena.value.expressions).isSuperNode {
            _ = emitPutByVal(base, thisValue: unwrap(thisValue), property: property, value: result, in: &context)
        } else {
            _ = emitPutByVal(base, property: property, value: result, in: &context)
        }
        emitProfileType(result, startDivot: data.divotStart, endDivot: data.divotEnd, in: &context)

        emitLabel(afterAssignment, in: &context)
        return move(dst, result, in: &context)
    }
}
