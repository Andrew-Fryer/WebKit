//  Copyright (C) 1999-2000 Harri Porten (porten@kde.org)
//  Copyright (C) 2001 Peter Kelly (pmk@post.com)
//  Copyright (C) 2003-2025 Apple Inc. All rights reserved.
//  Copyright (C) 2007 Cameron Zwarich (cwzwarich@uwaterloo.ca)
//  Copyright (C) 2007 Maks Orlovich
//  Copyright (C) 2007 Eric Seidel <eric@webkit.org>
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

// The destructuring patterns of bindings, assignments and parameters. A pattern is a value of the pattern buffer;
// the entries of an array or object pattern and the parameters of a function are cells of their own buffers, linked
// in the order they were parsed.

/// An entry of an `ArrayPatternNode`.
typealias ArrayPatternElementID = ASTNodeIndex<ArrayPatternElement>

/// An entry of an `ObjectPatternNode`.
typealias ObjectPatternElementID = ASTNodeIndex<ObjectPatternElement>

/// One parameter of a `FunctionParameters`.
typealias ParameterID = ASTNodeIndex<ParameterNode>

/// A `DestructuringPatternNode`.
struct DestructuringPatternNode {
    var kind: PatternKind

    var isBindingNode: Bool {
        if case .binding = kind { return true }
        return false
    }

    var isRestParameter: Bool {
        if case .rest = kind { return true }
        return false
    }
}

enum PatternKind {
    case array(ArrayPattern)
    case object(ObjectPattern)
    case binding(BindingPattern)
    case rest(RestParameterPattern)
    case assignmentElement(AssignmentElementPattern)
}

enum ArrayPatternBindingType: UInt8 {
    case elision
    case element
    case restElement
}

enum ObjectPatternBindingType: UInt8 {
    case element
    case restElement
}

/// An `ArrayPatternNode`.
struct ArrayPattern {
    var exceptionData = ThrowableExpressionData()
    var first: ArrayPatternElementID?
    var last: ArrayPatternElementID?
}

/// An `ArrayPatternNode::Entry`.
struct ArrayPatternElement {
    var bindingType: ArrayPatternBindingType
    var pattern: PatternID?
    var defaultValue: ExprID?
    var next: ArrayPatternElementID?
}

/// An `ObjectPatternNode`.
struct ObjectPattern {
    var exceptionData = ThrowableExpressionData()
    var containsRestElement = false
    var containsComputedProperty = false
    var first: ObjectPatternElementID?
    var last: ObjectPatternElementID?
}

/// An `ObjectPatternNode::Entry`.
///
/// The name of an entry whose key is computed is the null identifier.
struct ObjectPatternElement {
    var propertyName: JSC.JSParseIdentifier
    var propertyExpression: ExprID?
    var wasString: Bool
    var pattern: PatternID
    var defaultValue: ExprID?
    var bindingType: ObjectPatternBindingType
    var next: ObjectPatternElementID?
}

/// A `BindingNode`.
struct BindingPattern {
    var boundProperty: JSC.JSParseIdentifier
    var divotStart: JSC.JSTextPosition
    var divotEnd: JSC.JSTextPosition
    var bindingContext: AssignmentContext
}

/// A `RestParameterNode`.
struct RestParameterPattern {
    var pattern: PatternID
    var numParametersToSkip: UInt32
}

/// An `AssignmentElementNode`.
struct AssignmentElementPattern {
    var assignmentTarget: ExprID
    var divotStart: JSC.JSTextPosition
    var divotEnd: JSC.JSTextPosition
}

extension ASTArena {
    mutating func makeArrayPattern() -> PatternID {
        make(DestructuringPatternNode(kind: .array(ArrayPattern())))
    }

    mutating func makeObjectPattern() -> PatternID {
        make(DestructuringPatternNode(kind: .object(ObjectPattern())))
    }

    mutating func makeBindingPattern(
        _ boundProperty: JSC.JSParseIdentifier,
        start: JSC.JSTextPosition,
        end: JSC.JSTextPosition,
        context: AssignmentContext
    ) -> PatternID {
        make(
            DestructuringPatternNode(
                kind: .binding(
                    BindingPattern(
                        boundProperty: boundProperty,
                        divotStart: start,
                        divotEnd: end,
                        bindingContext: context
                    )
                )
            )
        )
    }

    mutating func makeRestParameter(_ pattern: PatternID, numParametersToSkip: UInt32) -> PatternID {
        make(
            DestructuringPatternNode(
                kind: .rest(RestParameterPattern(pattern: pattern, numParametersToSkip: numParametersToSkip))
            )
        )
    }

    mutating func makeAssignmentElement(
        _ assignmentTarget: ExprID,
        start: JSC.JSTextPosition,
        end: JSC.JSTextPosition
    ) -> PatternID {
        make(
            DestructuringPatternNode(
                kind: .assignmentElement(
                    AssignmentElementPattern(assignmentTarget: assignmentTarget, divotStart: start, divotEnd: end)
                )
            )
        )
    }

    /// `ArrayPatternNode::appendIndex`.
    mutating func appendIndex(
        to array: PatternID,
        _ bindingType: ArrayPatternBindingType,
        pattern: PatternID?,
        defaultValue: ExprID?
    ) {
        guard case .array(let current) = self[array].kind else {
            preconditionFailure("not an array pattern")
        }
        let element = statementLists.arrayPatternElements.append(
            ArrayPatternElement(bindingType: bindingType, pattern: pattern, defaultValue: defaultValue),
            sourceLength: sourceLength
        )
        if let last = current.last {
            statementLists.arrayPatternElements.modify(last) { $0.next = element }
        }
        modify(array) { node in
            guard case .array(var array) = node.kind else { return }
            array.first = array.first ?? element
            array.last = element
            node.kind = .array(array)
        }
    }

    /// `ObjectPatternNode::appendEntry`.
    mutating func appendEntry(
        to object: PatternID,
        propertyName: JSC.JSParseIdentifier,
        propertyExpression: ExprID?,
        wasString: Bool,
        pattern: PatternID,
        defaultValue: ExprID?,
        bindingType: ObjectPatternBindingType
    ) {
        guard case .object(let current) = self[object].kind else {
            preconditionFailure("not an object pattern")
        }
        let element = statementLists.objectPatternElements.append(
            ObjectPatternElement(
                propertyName: propertyName,
                propertyExpression: propertyExpression,
                wasString: wasString,
                pattern: pattern,
                defaultValue: defaultValue,
                bindingType: bindingType
            ),
            sourceLength: sourceLength
        )
        if let last = current.last {
            statementLists.objectPatternElements.modify(last) { $0.next = element }
        }
        modify(object) { node in
            guard case .object(var object) = node.kind else { return }
            object.first = object.first ?? element
            object.last = element
            node.kind = .object(object)
        }
    }

    mutating func setContainsRestElement(_ value: Bool, of object: PatternID) {
        modify(object) { node in
            guard case .object(var object) = node.kind else {
                preconditionFailure("not an object pattern")
            }
            object.containsRestElement = value
            node.kind = .object(object)
        }
    }

    mutating func setContainsComputedProperty(_ value: Bool, of object: PatternID) {
        modify(object) { node in
            guard case .object(var object) = node.kind else {
                preconditionFailure("not an object pattern")
            }
            object.containsComputedProperty = value
            node.kind = .object(object)
        }
    }

    mutating func setExceptionSourceCode(
        of pattern: PatternID,
        divot: JSC.JSTextPosition,
        divotStart: JSC.JSTextPosition,
        divotEnd: JSC.JSTextPosition
    ) {
        modify(pattern) { node in
            switch node.kind {
            case .array(var array):
                array.exceptionData.setExceptionSourceCode(divot: divot, divotStart: divotStart, divotEnd: divotEnd)
                node.kind = .array(array)
            case .object(var object):
                object.exceptionData.setExceptionSourceCode(divot: divot, divotStart: divotStart, divotEnd: divotEnd)
                node.kind = .object(object)
            default:
                preconditionFailure("only array and object patterns throw")
            }
        }
    }
}
