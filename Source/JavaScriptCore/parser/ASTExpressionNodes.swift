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
//  Copyright (C) 2009-2023 Apple Inc. All rights reserved.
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
//  Copyright (C) 1999-2002 Harri Porten (porten@kde.org)
//  Copyright (C) 2001 Peter Kelly (pmk@post.com)
//  Copyright (C) 2003-2009, 2013, 2016 Apple Inc. All rights reserved.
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

enum Operator: UInt8 {
    case equal
    case plusEq
    case minusEq
    case multEq
    case divEq
    case plusPlus
    case minusMinus
    case bitAndEq
    case bitXOrEq
    case bitOrEq
    case modEq
    case powEq
    case coalesceEq
    case orEq
    case andEq
    case lShift
    case rShift
    case urShift
}

enum LogicalOperator: UInt8 {
    case and
    case or
}

enum DotType: UInt8 {
    case name
    case privateMember
}

enum ClassElementTag: UInt8 {
    case no
    case instance
    case `static`
}

/// The range of the parsed source that `SourceCode::subExpression` makes a `SourceCode` of.
struct SourceRange: Hashable {
    var startOffset: UInt32
    var endOffset: UInt32
}

// MARK: ExprID

/// An expression: its kind, in the handle, and the index of its node.
///
/// The bits are `code:8 (31...24) | low:24 (23...0)`. A code below `primaryCodes` is the node's `ExprKind` and `low`
/// is its index, so a reader of the handle knows the kind without a load. The expressions past the first 2^24 of a
/// parse get an overflow handle instead, `overflowBit | index`: bit 31 set and the index in the 31 bits below it, whose
/// kind is read from the node (`kind(in:)`). No parse that fits in memory runs out of handles (2^31 expressions of 56
/// bytes is 120 GB), and below 2^24 expressions every handle is primary.
///
/// Reading the index takes no branch (`index`). Every copy of a node's handle carries the same bits, so equality and
/// hashing over `raw` are the node's. The debug hook is in the node's flags (`ExpressionNode.needsDebugHook`), read
/// after the generator's load.
struct ExprID: Hashable, Sendable {
    let raw: UInt32

    static let indexBits: UInt32 = 24
    static let indexMask: UInt32 = 0xFF_FFFF
    static let overflowBit: UInt32 = 1 << 31
    /// The codes that name a kind: `ExprKind.allCases.count`.
    static let primaryCodes: UInt32 = 73
    /// The most expressions one parse can make: every index below the overflow bit.
    static let capacity = Int(overflowBit)

    var code: UInt32 { raw >> Self.indexBits }
    /// Whether the code names a kind. Codes from `primaryCodes` up to the overflow bit are never made; testing the
    /// range rather than bit 31 lets the optimizer drop `primaryKind`'s check.
    var isPrimary: Bool { raw < Self.primaryCodes << Self.indexBits }

    /// The node's index in the arena's one expression buffer: `low`, or for an overflow handle the 31 bits below bit 31.
    ///
    /// Bit 31 spread over the word selects the page bits, so the read has no branch to an overflow path.
    var index: UInt32 {
        let overflowMask = UInt32(bitPattern: Int32(bitPattern: raw) >> 31)
        return raw & Self.indexMask | raw & overflowMask & ~Self.overflowBit & ~Self.indexMask
    }

    /// The kind of a primary handle.
    var primaryKind: ExprKind {
        assert(isPrimary)
        // A code below `primaryCodes` names a kind, so the optimizer folds the check once `isPrimary` is known.
        guard let kind = ExprKind(rawValue: UInt8(truncatingIfNeeded: code)) else {
            preconditionFailure("a primary handle's code names a kind")
        }
        return kind
    }

    /// The kind: from the handle, or for an overflow handle from its node in `expressions`, the arena's expression
    /// buffer, passed as `arena.value.expressions` so that no other buffer of the arena is loaded.
    func kind(in expressions: borrowing ExpressionBuffer) -> ExprKind {
        if isPrimary {
            return primaryKind
        }
        return expressions.overflowKind(of: self)
    }

    /// The handle of the node at `index` in the expression buffer, of kind `kind`.
    ///
    /// A parse past `capacity` expressions traps. The overflow handle is built out of line, so each inlined make keeps
    /// one test and a call, not the trap's block.
    init(kind: ExprKind, index: UInt32) {
        raw = index <= Self.indexMask ? UInt32(kind.rawValue) << Self.indexBits | index : Self.overflowRaw(index)
    }

    /// The bits of the overflow handle of the node at `index`, past the first 2^24 expressions of a parse.
    @inline(never)
    private static func overflowRaw(_ index: UInt32) -> UInt32 {
        precondition(Int(index) < capacity, "a parse makes fewer than 2^31 expressions")
        return overflowBit | index
    }
}

/// The arena's expression buffer, indexed by `ExprID.index`.
typealias ExpressionBuffer = ASTNodeBuffer<ASTNodeIndex<ExpressionNode>, ExpressionNode, ASTNodeReservation.Expressions>

extension ASTNodeBuffer where Node == ExpressionNode, ID == ASTNodeIndex<ExpressionNode> {
    /// The kind of an expression past the first 2^24 of its parse, which its handle does not hold.
    @inline(never)
    func overflowKind(of id: ExprID) -> ExprKind {
        self[ASTNodeIndex(index: id.index)].kind.exprKind
    }
}

/// An expression's kind: the cases of `ExpressionNode.Kind`, in its order, without their payloads.
enum ExprKind: UInt8, CaseIterable {
    case null
    case boolean
    case number
    case string
    case bigInt
    case templateString
    case templateLiteral
    case taggedTemplate
    case regExp
    case this
    case `super`
    case `import`
    case newTarget
    case importMeta
    case resolve
    case privateIdentifier
    case array
    case propertyList
    case objectLiteral
    case bracketAccessor
    case dotAccessor
    case spread
    case objectSpread
    case argumentList
    case new
    case evalFunctionCall
    case functionCallValue
    case staticBlockFunctionCall
    case functionCallResolve
    case functionCallBracket
    case functionCallDot
    case callFunctionCallDot
    case applyFunctionCallDot
    case hasOwnPropertyFunctionCallDot
    case reflectConstructFunctionCallDot
    case bytecodeIntrinsic
    case deleteResolve
    case deleteBracket
    case deleteDot
    case deleteValue
    case void
    case typeOfResolve
    case typeOfValue
    case prefix
    case postfix
    case unaryOp
    case binaryOp
    case instanceOf
    case `in`
    case logicalOp
    case coalesce
    case optionalChain
    case conditional
    case readModifyResolve
    case shortCircuitReadModifyResolve
    case assignResolve
    case readModifyBracket
    case shortCircuitReadModifyBracket
    case assignBracket
    case assignDot
    case readModifyDot
    case shortCircuitReadModifyDot
    case assignError
    case comma
    case emptyVar
    case emptyLet
    case funcExpr
    case arrowFuncExpr
    case methodDefinition
    case yield
    case await
    case classExpr
    case destructuringAssignment
}

// MARK: Kind queries

// The tests of `ExpressionNode` that depend on the case alone, asked of the kind its handle holds.
extension ExprKind {
    var isNumber: Bool { self == .number }
    var isString: Bool { self == .string }
    var isArrayLiteral: Bool { self == .array }
    var isNull: Bool { self == .null }
    var isResolveNode: Bool { self == .resolve }
    var isThisNode: Bool { self == .this }
    var isSuperNode: Bool { self == .super }
    var isSpreadExpression: Bool { self == .spread }
    var isNewTarget: Bool { self == .newTarget }
    var isImportMeta: Bool { self == .importMeta }

    var isConstant: Bool {
        switch self {
        case .null, .boolean, .number, .string, .bigInt: true
        default: false
        }
    }

    var isLocation: Bool {
        switch self {
        case .resolve, .bracketAccessor, .dotAccessor: true
        default: false
        }
    }

    var isAssignmentLocation: Bool { self == .destructuringAssignment || isLocation }

    var isFuncExprNode: Bool { self == .funcExpr || self == .methodDefinition }

    var isMetaProperty: Bool { self == .newTarget || self == .importMeta }

    var isDeleteNode: Bool {
        switch self {
        case .deleteResolve, .deleteBracket, .deleteDot, .deleteValue: true
        default: false
        }
    }
}

/// What an expression's node records beside its kind: whether it is an optional chain's base, whether it is
/// parenthesized, and whether it was given a debug hook.
struct ExprFlags: OptionSet {
    let rawValue: UInt8

    static let optionalChainBase = ExprFlags(rawValue: 1 << 0)
    static let parenthesized = ExprFlags(rawValue: 1 << 1)
    static let debugHook = ExprFlags(rawValue: 1 << 2)
}

// MARK: ExpressionNode

struct ExpressionNode: ASTNode {
    var position: JSC.JSTextPosition
    var endOffset: Int32 = -1
    let resultDescriptor: JSC.ResultType
    private(set) var flags: ExprFlags = []
    var kind: Kind

    init(_ location: JSC.JSTokenLocation, resultType: JSC.ResultType = .unknownType(), _ kind: Kind) {
        position = JSC.JSTextPosition(location)
        resultDescriptor = resultType
        self.kind = kind
    }

    var isOptionalChainBase: Bool { flags.contains(.optionalChainBase) }
    // Parentheses are otherwise transparent here, but `(x) = f` must not name f "x" the way
    // `x = f` does: the spec's IsIdentifierRef is false for a parenthesized operand.
    var isParenthesized: Bool { flags.contains(.parenthesized) }

    mutating func setIsOptionalChainBase() { flags.insert(.optionalChainBase) }
    mutating func setIsParenthesized() { flags.insert(.parenthesized) }
    var needsDebugHook: Bool { flags.contains(.debugHook) }
    mutating func setNeedsDebugHook() { flags.insert(.debugHook) }

    enum Kind {
        case null
        case boolean(Bool)
        case number(NumberNode)
        case string(JSC.JSParseIdentifier)
        case bigInt(BigIntNode)
        case templateString(TemplateStringNode)
        case templateLiteral(TemplateLiteralNode)
        case taggedTemplate(TaggedTemplateNode)
        case regExp(RegExpNode)
        case this
        case `super`
        case `import`(ImportNode)
        case newTarget
        case importMeta(ExprID?)
        case resolve(ResolveNode)
        // Dummy expression to hold the LHS of `#x in obj`.
        case privateIdentifier(JSC.JSParseIdentifier)
        case array(ArrayNode)
        case propertyList(PropertyListNode)
        case objectLiteral(list: ExprID?)
        case bracketAccessor(BracketAccessorNode)
        case dotAccessor(DotAccessorNode)
        case spread(SpreadExpressionNode)
        case objectSpread(SpreadExpressionNode)
        case argumentList(ArgumentListNode)
        case new(NewExprNode)
        case evalFunctionCall(EvalFunctionCallNode)
        case functionCallValue(FunctionCallValueNode)
        case staticBlockFunctionCall(StaticBlockFunctionCallNode)
        case functionCallResolve(FunctionCallResolveNode)
        case functionCallBracket(FunctionCallBracketNode)
        case functionCallDot(FunctionCallDotNode)
        case callFunctionCallDot(FunctionCallDotNode, distanceToInnermostCallOrApply: UInt16)
        case applyFunctionCallDot(FunctionCallDotNode, distanceToInnermostCallOrApply: UInt16)
        case hasOwnPropertyFunctionCallDot(FunctionCallDotNode)
        case reflectConstructFunctionCallDot(FunctionCallDotNode)
        case bytecodeIntrinsic(BytecodeIntrinsicNode)
        case deleteResolve(DeleteResolveNode)
        case deleteBracket(DeleteBracketNode)
        case deleteDot(DeleteDotNode)
        case deleteValue(ExprID)
        case void(ExprID)
        case typeOfResolve(TypeOfResolveNode)
        case typeOfValue(ExprID)
        case prefix(PrefixNode)
        case postfix(PrefixNode)
        case unaryOp(UnaryOpNode)
        case binaryOp(BinaryOpNode)
        case instanceOf(ThrowableBinaryOpNode)
        case `in`(ThrowableBinaryOpNode)
        // expr1 && expr2, expr1 || expr2
        case logicalOp(LogicalOpNode)
        case coalesce(CoalesceNode)
        case optionalChain(OptionalChainNode)
        // The ternary operator, "logical ? expr1 : expr2"
        case conditional(ConditionalNode)
        case readModifyResolve(ReadModifyResolveNode)
        case shortCircuitReadModifyResolve(ReadModifyResolveNode)
        case assignResolve(AssignResolveNode)
        case readModifyBracket(ReadModifyBracketNode)
        case shortCircuitReadModifyBracket(ReadModifyBracketNode)
        case assignBracket(AssignBracketNode)
        case assignDot(AssignDotNode)
        case readModifyDot(ReadModifyDotNode)
        case shortCircuitReadModifyDot(ReadModifyDotNode)
        case assignError(AssignErrorNode)
        case comma(CommaNode)
        case emptyVar(JSC.JSParseIdentifier)
        case emptyLet(JSC.JSParseIdentifier)
        case funcExpr(BaseFuncExprNode)
        case arrowFuncExpr(BaseFuncExprNode)
        case methodDefinition(BaseFuncExprNode)
        case yield(YieldExprNode)
        case await(AwaitExprNode)
        case classExpr(ClassExprID)
        case destructuringAssignment(DestructuringAssignmentNode)

        /// The case, which the node's handle holds.
        var exprKind: ExprKind {
            switch self {
            case .null: .null
            case .boolean: .boolean
            case .number: .number
            case .string: .string
            case .bigInt: .bigInt
            case .templateString: .templateString
            case .templateLiteral: .templateLiteral
            case .taggedTemplate: .taggedTemplate
            case .regExp: .regExp
            case .this: .this
            case .super: .super
            case .import: .import
            case .newTarget: .newTarget
            case .importMeta: .importMeta
            case .resolve: .resolve
            case .privateIdentifier: .privateIdentifier
            case .array: .array
            case .propertyList: .propertyList
            case .objectLiteral: .objectLiteral
            case .bracketAccessor: .bracketAccessor
            case .dotAccessor: .dotAccessor
            case .spread: .spread
            case .objectSpread: .objectSpread
            case .argumentList: .argumentList
            case .new: .new
            case .evalFunctionCall: .evalFunctionCall
            case .functionCallValue: .functionCallValue
            case .staticBlockFunctionCall: .staticBlockFunctionCall
            case .functionCallResolve: .functionCallResolve
            case .functionCallBracket: .functionCallBracket
            case .functionCallDot: .functionCallDot
            case .callFunctionCallDot: .callFunctionCallDot
            case .applyFunctionCallDot: .applyFunctionCallDot
            case .hasOwnPropertyFunctionCallDot: .hasOwnPropertyFunctionCallDot
            case .reflectConstructFunctionCallDot: .reflectConstructFunctionCallDot
            case .bytecodeIntrinsic: .bytecodeIntrinsic
            case .deleteResolve: .deleteResolve
            case .deleteBracket: .deleteBracket
            case .deleteDot: .deleteDot
            case .deleteValue: .deleteValue
            case .void: .void
            case .typeOfResolve: .typeOfResolve
            case .typeOfValue: .typeOfValue
            case .prefix: .prefix
            case .postfix: .postfix
            case .unaryOp: .unaryOp
            case .binaryOp: .binaryOp
            case .instanceOf: .instanceOf
            case .in: .in
            case .logicalOp: .logicalOp
            case .coalesce: .coalesce
            case .optionalChain: .optionalChain
            case .conditional: .conditional
            case .readModifyResolve: .readModifyResolve
            case .shortCircuitReadModifyResolve: .shortCircuitReadModifyResolve
            case .assignResolve: .assignResolve
            case .readModifyBracket: .readModifyBracket
            case .shortCircuitReadModifyBracket: .shortCircuitReadModifyBracket
            case .assignBracket: .assignBracket
            case .assignDot: .assignDot
            case .readModifyDot: .readModifyDot
            case .shortCircuitReadModifyDot: .shortCircuitReadModifyDot
            case .assignError: .assignError
            case .comma: .comma
            case .emptyVar: .emptyVar
            case .emptyLet: .emptyLet
            case .funcExpr: .funcExpr
            case .arrowFuncExpr: .arrowFuncExpr
            case .methodDefinition: .methodDefinition
            case .yield: .yield
            case .await: .await
            case .classExpr: .classExpr
            case .destructuringAssignment: .destructuringAssignment
            }
        }
    }
}

// MARK: Queries

extension ExpressionNode {
    var isNumber: Bool {
        if case .number = kind { true } else { false }
    }

    var isString: Bool {
        if case .string = kind { true } else { false }
    }

    var isObjectLiteral: Bool {
        if case .objectLiteral = kind { true } else { false }
    }

    var isArrayLiteral: Bool {
        if case .array = kind { true } else { false }
    }

    var isNull: Bool {
        if case .null = kind { true } else { false }
    }

    var isBoolean: Bool {
        if case .boolean = kind { true } else { false }
    }

    var isConstant: Bool {
        switch kind {
        case .null, .boolean, .number, .string, .bigInt: true
        default: false
        }
    }

    var isLocation: Bool {
        switch kind {
        case .resolve, .bracketAccessor, .dotAccessor: true
        default: false
        }
    }

    var isPrivateLocation: Bool {
        if case .dotAccessor(let node) = kind { node.isPrivateMember } else { false }
    }

    var isAssignmentLocation: Bool {
        if case .destructuringAssignment = kind { true } else { isLocation }
    }

    var isResolveNode: Bool {
        if case .resolve = kind { true } else { false }
    }

    var isAssignResolveNode: Bool {
        if case .assignResolve = kind { true } else { false }
    }

    var isBracketAccessorNode: Bool {
        if case .bracketAccessor = kind { true } else { false }
    }

    var isDotAccessorNode: Bool {
        if case .dotAccessor = kind { true } else { false }
    }

    var isFuncExprNode: Bool {
        switch kind {
        case .funcExpr, .methodDefinition: true
        default: false
        }
    }

    var isThisNode: Bool {
        if case .this = kind { true } else { false }
    }

    var isSpreadExpression: Bool {
        if case .spread = kind { true } else { false }
    }

    var isSuperNode: Bool {
        if case .super = kind { true } else { false }
    }

    var isMetaProperty: Bool {
        switch kind {
        case .newTarget, .importMeta: true
        default: false
        }
    }

    var isNewTarget: Bool {
        if case .newTarget = kind { true } else { false }
    }

    var isImportMeta: Bool {
        if case .importMeta = kind { true } else { false }
    }

    var isBinaryOpNode: Bool {
        switch kind {
        case .binaryOp, .instanceOf, .in: true
        default: false
        }
    }

    var isFunctionCall: Bool {
        switch kind {
        case .evalFunctionCall, .functionCallValue, .staticBlockFunctionCall, .functionCallResolve, .functionCallBracket,
            .functionCallDot, .callFunctionCallDot, .applyFunctionCallDot, .hasOwnPropertyFunctionCallDot,
            .reflectConstructFunctionCallDot:
            true
        case .bytecodeIntrinsic(let node): node.type == .function
        default: false
        }
    }

    var isDeleteNode: Bool {
        switch kind {
        case .deleteResolve, .deleteBracket, .deleteDot, .deleteValue: true
        default: false
        }
    }

    var isOptionalCall: Bool {
        switch kind {
        case .functionCallValue(let node): node.isOptionalCall
        case .functionCallResolve(let node): node.isOptionalCall
        case .functionCallBracket(let node): node.isOptionalCall
        case .functionCallDot(let node), .callFunctionCallDot(let node, _), .applyFunctionCallDot(let node, _),
            .hasOwnPropertyFunctionCallDot(let node), .reflectConstructFunctionCallDot(let node):
            node.isOptionalCall
        default: false
        }
    }

    /// `ResolveNode::isArguments`: the node reads the identifier `arguments`, whose key `argumentsKey` is.
    func isArguments(argumentsKey: UInt, identifierKey: (JSC.JSParseIdentifier) -> UInt) -> Bool {
        if case .resolve(let node) = kind { identifierKey(node.identifier) == argumentsKey } else { false }
    }
}

// MARK: Constants

struct NumberNode {
    let value: Double
    let isIntegerNode: Bool

    // An integer node represent a number represented as an integer (e.g. 42 instead of 42., 42.0, 42e0)
    static func integer(_ value: Double) -> NumberNode { NumberNode(value: value, isIntegerNode: true) }
    static func double(_ value: Double) -> NumberNode { NumberNode(value: value, isIntegerNode: false) }

    /// The result type, which says whether `JSValue(value)` is an int32.
    var resultType: JSC.ResultType {
        Self.isStrictInt32(value) ? .numberTypeIsInt32() : .numberType()
    }

    private static func isStrictInt32(_ value: Double) -> Bool {
        guard let asInt32 = Int32(exactly: value) else {
            return false
        }
        return Double(asInt32).bitPattern == value.bitPattern
    }
}

struct BigIntNode {
    let value: JSC.JSParseIdentifier
    let radix: UInt8
    let sign: Bool

    init(value: JSC.JSParseIdentifier, radix: UInt8, sign: Bool = false) {
        self.value = value
        self.radix = radix
        self.sign = sign
    }

    var identifier: JSC.JSParseIdentifier { value }
}

// MARK: Exception positions

struct ThrowableSubExpressionData {
    private(set) var base = ThrowableExpressionData()
    private var subexpressionDivotOffset: UInt16 = 0
    private var subexpressionEndOffset: UInt16 = 0

    init() {}

    init(divot: JSC.JSTextPosition, divotStart: JSC.JSTextPosition, divotEnd: JSC.JSTextPosition) {
        base = ThrowableExpressionData(divot: divot, divotStart: divotStart, divotEnd: divotEnd)
    }

    var divot: JSC.JSTextPosition { base.divot }
    var divotStart: JSC.JSTextPosition { base.divotStart }
    var divotEnd: JSC.JSTextPosition { base.divotEnd }

    mutating func setExceptionSourceCode(
        divot: JSC.JSTextPosition,
        divotStart: JSC.JSTextPosition,
        divotEnd: JSC.JSTextPosition
    ) {
        base.setExceptionSourceCode(divot: divot, divotStart: divotStart, divotEnd: divotEnd)
    }

    mutating func setSubexpressionInfo(_ subexpressionDivot: JSC.JSTextPosition, _ subexpressionOffset: Int32) {
        assert(subexpressionDivot.offset <= divot.offset)
        // Overflow means we can't do this safely, so just point at the primary divot.
        let divotOffset = divot.offset - subexpressionDivot.offset
        let endOffset = divotEnd.offset - subexpressionOffset
        guard divotOffset & ~0xFFFF == 0, endOffset & ~0xFFFF == 0 else {
            return
        }
        subexpressionDivotOffset = UInt16(divotOffset)
        subexpressionEndOffset = UInt16(endOffset)
    }

    var subexpressionDivot: JSC.JSTextPosition { JSC.JSTextPosition(divot.offset - Int32(subexpressionDivotOffset)) }
    var subexpressionStart: JSC.JSTextPosition { divotStart }
    var subexpressionEnd: JSC.JSTextPosition { JSC.JSTextPosition(divotEnd.offset - Int32(subexpressionEndOffset)) }
}

struct ThrowablePrefixedSubExpressionData {
    private(set) var base = ThrowableExpressionData()
    private var subexpressionDivotOffset: UInt16 = 0
    private var subexpressionStartOffset: UInt16 = 0

    init() {}

    init(divot: JSC.JSTextPosition, divotStart: JSC.JSTextPosition, divotEnd: JSC.JSTextPosition) {
        base = ThrowableExpressionData(divot: divot, divotStart: divotStart, divotEnd: divotEnd)
    }

    var divot: JSC.JSTextPosition { base.divot }
    var divotStart: JSC.JSTextPosition { base.divotStart }
    var divotEnd: JSC.JSTextPosition { base.divotEnd }

    mutating func setExceptionSourceCode(
        divot: JSC.JSTextPosition,
        divotStart: JSC.JSTextPosition,
        divotEnd: JSC.JSTextPosition
    ) {
        base.setExceptionSourceCode(divot: divot, divotStart: divotStart, divotEnd: divotEnd)
    }

    mutating func setSubexpressionInfo(_ subexpressionDivot: JSC.JSTextPosition, _ subexpressionOffset: Int32) {
        assert(subexpressionDivot.offset >= divot.offset)
        // Overflow means we can't do this safely, so just point at the primary divot.
        let divotOffset = subexpressionDivot.offset - divot.offset
        let startOffset = subexpressionOffset - divotStart.offset
        guard divotOffset & ~0xFFFF == 0, startOffset & ~0xFFFF == 0 else {
            return
        }
        subexpressionDivotOffset = UInt16(divotOffset)
        subexpressionStartOffset = UInt16(startOffset)
    }

    var subexpressionDivot: JSC.JSTextPosition { JSC.JSTextPosition(divot.offset + Int32(subexpressionDivotOffset)) }
    var subexpressionStart: JSC.JSTextPosition {
        JSC.JSTextPosition(divotStart.offset + Int32(subexpressionStartOffset))
    }
    var subexpressionEnd: JSC.JSTextPosition { divotEnd }
}

// MARK: Templates and literals

/// A cell of a template literal's list of strings (`TemplateStringListNode`, whose values are `templateString` nodes) or
/// of its list of substitutions (`TemplateExpressionListNode`).
struct ExpressionListNode {
    let value: ExprID
    fileprivate(set) var next: ExpressionListID?
}

struct TemplateStringNode {
    let cooked: JSC.JSParseIdentifier?
    let raw: JSC.JSParseIdentifier?
}

struct TemplateLiteralNode {
    let templateStrings: ExpressionListID
    var templateExpressions: ExpressionListID? = nil
}

struct TaggedTemplateNode {
    var exceptionData = ThrowableExpressionData()
    let tag: ExprID
    let templateLiteral: ExprID
}

struct RegExpNode {
    var exceptionData = ThrowableExpressionData()
    let pattern: JSC.JSParseIdentifier
    let flags: JSC.JSParseIdentifier
}

struct ImportNode {
    var exceptionData = ThrowableExpressionData()
    let expr: ExprID
    let option: ExprID?
    let deferred: Bool
}

struct ResolveNode {
    let identifier: JSC.JSParseIdentifier
    let start: JSC.JSTextPosition
}

struct ElementNode {
    let elision: Int32
    let value: ExprID
    fileprivate(set) var next: ElementID?
}

struct ArrayNode {
    let elements: ElementID?
    let elision: Int32

    init(elision: Int32 = 0, elements: ElementID? = nil) {
        self.elements = elements
        self.elision = elision
    }
}

// MARK: Properties

struct PropertyNode {
    struct PropertyType: OptionSet {
        let rawValue: UInt16

        static let constant = PropertyType(rawValue: 1)
        static let getter = PropertyType(rawValue: 2)
        static let setter = PropertyType(rawValue: 4)
        static let computed = PropertyType(rawValue: 8)
        static let shorthand = PropertyType(rawValue: 16)
        static let spread = PropertyType(rawValue: 32)
        static let privateField = PropertyType(rawValue: 64)
        static let privateMethod = PropertyType(rawValue: 128)
        static let privateSetter = PropertyType(rawValue: 256)
        static let privateGetter = PropertyType(rawValue: 512)
        static let block = PropertyType(rawValue: 1024)
    }

    let name: JSC.JSParseIdentifier?
    let expressionName: ExprID?
    let assign: ExprID?
    let type: PropertyType
    let needsSuperBinding: Bool
    let classElementTag: ClassElementTag

    init(
        name: JSC.JSParseIdentifier? = nil,
        expressionName: ExprID? = nil,
        assign: ExprID? = nil,
        type: PropertyType,
        superBinding: JSC.SuperBinding,
        classElementTag: ClassElementTag
    ) {
        assert(name.map { !$0.isNull } ?? true)
        self.name = name
        self.expressionName = expressionName
        self.assign = assign
        self.type = type
        needsSuperBinding = superBinding == .Needed
        self.classElementTag = classElementTag
    }

    var isClassProperty: Bool { classElementTag != .no }
    var isStaticClassProperty: Bool { classElementTag == .static }
    var isInstanceClassProperty: Bool { classElementTag == .instance }
    var isClassField: Bool { isClassProperty && !needsSuperBinding }
    var isInstanceClassField: Bool { isInstanceClassProperty && !needsSuperBinding }
    var isStaticClassField: Bool { isStaticClassProperty && !needsSuperBinding }
    var isStaticClassBlock: Bool { type.contains(.block) }
    var isStaticClassElement: Bool { isStaticClassBlock || isStaticClassField }
    var isPrivate: Bool { !type.isDisjoint(with: [.privateField, .privateMethod, .privateGetter, .privateSetter]) }
    var hasComputedName: Bool { expressionName != nil }
    var isComputedClassField: Bool { isClassField && hasComputedName }

    func isUnderscoreProtoSetter(underscoreProtoKey: UInt, identifierKey: (JSC.JSParseIdentifier) -> UInt) -> Bool {
        Self.isUnderscoreProtoSetter(
            name: name,
            type: type,
            needsSuperBinding: needsSuperBinding,
            isClassProperty: isClassProperty,
            underscoreProtoKey: underscoreProtoKey,
            identifierKey: identifierKey
        )
    }

    static func isUnderscoreProtoSetter(
        name: JSC.JSParseIdentifier?,
        type: PropertyType,
        needsSuperBinding: Bool,
        isClassProperty: Bool,
        underscoreProtoKey: UInt,
        identifierKey: (JSC.JSParseIdentifier) -> UInt
    ) -> Bool {
        guard let name else {
            return false
        }
        return identifierKey(name) == underscoreProtoKey && type == .constant && !needsSuperBinding && !isClassProperty
    }
}

struct PropertyListNode {
    let node: ClassElementID
    fileprivate(set) var next: ExprID?
    private(set) var hasPrivateAccessors = false

    init(node: ClassElementID) {
        self.node = node
    }

    mutating func setHasPrivateAccessors(_ hasPrivateAccessors: Bool) { self.hasPrivateAccessors = hasPrivateAccessors }
}

// MARK: Accessors

/// `BaseDotNode`: a property access by name, `base.identifier` or `base.#identifier`.
protocol BaseDotNode {
    var base: ExprID { get }
    var identifier: JSC.JSParseIdentifier { get }
    var type: DotType { get }
}

extension BaseDotNode {
    var isPrivateMember: Bool { type == .privateMember }
}

struct BracketAccessorNode {
    var exceptionData = ThrowableExpressionData()
    let base: ExprID
    let `subscript`: ExprID
    let subscriptHasAssignments: Bool
}

struct DotAccessorNode: BaseDotNode {
    var exceptionData = ThrowableExpressionData()
    let base: ExprID
    let identifier: JSC.JSParseIdentifier
    let type: DotType
}

struct SpreadExpressionNode {
    var exceptionData = ThrowableExpressionData()
    let expression: ExprID
}

// MARK: Calls

struct ArgumentListNode {
    let expr: ExprID
    fileprivate(set) var next: ExprID?
}

/// A call's arguments: the head of its `argumentList` nodes.
struct ArgumentsNode {
    var listNode: ExprID?
    var hasAssignments = false
}

struct NewExprNode {
    var exceptionData = ThrowableExpressionData()
    let expr: ExprID
    var args: ArgumentsNode?
}

struct EvalFunctionCallNode {
    var exceptionData: ThrowableExpressionData
    var args: ArgumentsNode
}

struct FunctionCallValueNode {
    var exceptionData: ThrowableExpressionData
    let expr: ExprID
    var args: ArgumentsNode
    let isOptionalCall: Bool
}

struct StaticBlockFunctionCallNode {
    var exceptionData: ThrowableExpressionData
    let expr: ExprID
}

struct FunctionCallResolveNode {
    var exceptionData: ThrowableExpressionData
    let identifier: JSC.JSParseIdentifier
    var args: ArgumentsNode
    let isOptionalCall: Bool
}

struct FunctionCallBracketNode {
    var exceptionData: ThrowableSubExpressionData
    let base: ExprID
    let `subscript`: ExprID
    var args: ArgumentsNode
    let subscriptHasAssignments: Bool
    let isOptionalCall: Bool
}

/// A call of `base.identifier(args)`; `callFunctionCallDot`, `applyFunctionCallDot`, `hasOwnPropertyFunctionCallDot`
/// and `reflectConstructFunctionCallDot` are this node too.
struct FunctionCallDotNode: BaseDotNode {
    var exceptionData: ThrowableSubExpressionData
    let base: ExprID
    let identifier: JSC.JSParseIdentifier
    let type: DotType
    var args: ArgumentsNode
    let isOptionalCall: Bool
}

struct BytecodeIntrinsicNode {
    enum IntrinsicType: UInt8 {
        case constant
        case function
    }

    var exceptionData: ThrowableExpressionData
    let entry: JSC.BytecodeIntrinsicEntry
    let identifier: JSC.JSParseIdentifier
    var args: ArgumentsNode?
    let type: IntrinsicType
}

// MARK: Unary operators

struct DeleteResolveNode {
    var exceptionData: ThrowableExpressionData
    let identifier: JSC.JSParseIdentifier
}

struct DeleteBracketNode {
    var exceptionData: ThrowableExpressionData
    let base: ExprID
    let `subscript`: ExprID
}

struct DeleteDotNode {
    var exceptionData: ThrowableExpressionData
    let base: ExprID
    let identifier: JSC.JSParseIdentifier
}

struct TypeOfResolveNode {
    var exceptionData: ThrowableExpressionData
    let identifier: JSC.JSParseIdentifier
}

/// `++x`, `--x`, and as the `postfix` kind, `x++` and `x--`.
struct PrefixNode {
    var exceptionData: ThrowablePrefixedSubExpressionData
    let expr: ExprID
    let `operator`: Operator
}

struct UnaryOpNode {
    enum Operation: UInt8 {
        case plus
        case negate
        case bitwiseNot
        case logicalNot
    }

    let expr: ExprID
    let operation: Operation

    var opcodeID: OpcodeID {
        switch operation {
        case .plus: .toNumber
        case .negate: .negate
        case .bitwiseNot: .bitnot
        case .logicalNot: .not
        }
    }

    func resultType(operand: JSC.ResultType) -> JSC.ResultType {
        switch operation {
        // UnaryPlus is guaranteed to always return a number, never a BigInt.
        // See https://tc39.es/ecma262/#sec-unary-plus-operator-runtime-semantics-evaluation
        case .plus: .numberType()
        case .negate: .forUnaryArith(operand)
        case .bitwiseNot: .forBitOp()
        case .logicalNot: .booleanType()
        }
    }
}

// MARK: Binary operators

struct BinaryOpNode {
    enum Operation: UInt8 {
        case pow
        case mult
        case div
        case mod
        case add
        case sub
        case leftShift
        case rightShift
        case unsignedRightShift
        case less
        case greater
        case lessEq
        case greaterEq
        case instanceOf
        case `in`
        case equal
        case notEqual
        case strictEqual
        case notStrictEqual
        case bitAnd
        case bitOr
        case bitXOr

        var opcodeID: OpcodeID {
            switch self {
            case .pow: .pow
            case .mult: .mul
            case .div: .div
            case .mod: .mod
            case .add: .add
            case .sub: .sub
            case .leftShift: .lshift
            case .rightShift: .rshift
            case .unsignedRightShift: .urshift
            case .less: .less
            case .greater: .greater
            case .lessEq: .lesseq
            case .greaterEq: .greatereq
            case .instanceOf: .instanceof
            case .in: .inByVal
            case .equal: .eq
            case .notEqual: .neq
            case .strictEqual: .stricteq
            case .notStrictEqual: .nstricteq
            case .bitAnd: .bitand
            case .bitOr: .bitor
            case .bitXOr: .bitxor
            }
        }

        func resultType(lhs: JSC.ResultType, rhs: JSC.ResultType) -> JSC.ResultType {
            switch self {
            case .pow, .mult, .div, .mod, .sub: .forNonAddArith(lhs, rhs)
            case .add: .forAdd(lhs, rhs)
            case .leftShift, .rightShift, .bitAnd, .bitOr, .bitXOr: .forBitOp()
            case .unsignedRightShift: .numberType()
            case .less, .greater, .lessEq, .greaterEq, .instanceOf, .equal, .notEqual, .strictEqual, .notStrictEqual:
                .booleanType()
            case .in: .unknownType()
            }
        }
    }

    let rightHasAssignments: Bool
    let operation: Operation
    let lhs: ExprID
    let rhs: ExprID

    init(operation: Operation, lhs: ExprID, rhs: ExprID, rightHasAssignments: Bool) {
        self.rightHasAssignments = rightHasAssignments
        self.operation = operation
        self.lhs = lhs
        self.rhs = rhs
    }

    var opcodeID: OpcodeID { operation.opcodeID }
}

/// `instanceof` and `in`, which can throw.
struct ThrowableBinaryOpNode {
    var exceptionData = ThrowableExpressionData()
    var binary: BinaryOpNode
}

struct LogicalOpNode {
    let `operator`: LogicalOperator
    let expr1: ExprID
    let expr2: ExprID
}

struct CoalesceNode {
    let expr1: ExprID
    let expr2: ExprID
    let hasAbsorbedOptionalChain: Bool
}

struct OptionalChainNode {
    var expr: ExprID
    let isOutermost: Bool

    mutating func setExpr(_ expr: ExprID) { self.expr = expr }
}

struct ConditionalNode {
    let logical: ExprID
    let expr1: ExprID
    let expr2: ExprID
}

// MARK: Assignments

/// `x op= right`, and as the `shortCircuitReadModifyResolve` kind, `x &&= right`, `x ||= right` and `x ??= right`.
struct ReadModifyResolveNode {
    var exceptionData: ThrowableExpressionData
    let identifier: JSC.JSParseIdentifier
    let right: ExprID
    let `operator`: Operator
    let rightHasAssignments: Bool
}

struct AssignResolveNode {
    var exceptionData = ThrowableExpressionData()
    let identifier: JSC.JSParseIdentifier
    let right: ExprID
    let assignmentContext: AssignmentContext
}

/// `base[subscript] op= right`, and as the `shortCircuitReadModifyBracket` kind, its logical assignments.
struct ReadModifyBracketNode {
    var exceptionData: ThrowableSubExpressionData
    let base: ExprID
    let `subscript`: ExprID
    let right: ExprID
    let `operator`: Operator
    let subscriptHasAssignments: Bool
    let rightHasAssignments: Bool
}

struct AssignBracketNode {
    var exceptionData: ThrowableExpressionData
    let base: ExprID
    let `subscript`: ExprID
    let right: ExprID
    let subscriptHasAssignments: Bool
    let rightHasAssignments: Bool
}

struct AssignDotNode: BaseDotNode {
    var exceptionData: ThrowableExpressionData
    let base: ExprID
    let identifier: JSC.JSParseIdentifier
    let type: DotType
    let right: ExprID
    let rightHasAssignments: Bool
}

/// `base.identifier op= right`, and as the `shortCircuitReadModifyDot` kind, its logical assignments.
struct ReadModifyDotNode: BaseDotNode {
    var exceptionData: ThrowableSubExpressionData
    let base: ExprID
    let identifier: JSC.JSParseIdentifier
    let type: DotType
    let right: ExprID
    let `operator`: Operator
    let rightHasAssignments: Bool
}

struct AssignErrorNode {
    var exceptionData: ThrowableExpressionData
    let left: ExprID
}

struct CommaNode {
    let expr: ExprID
    var next: ExprID?

    init(expr: ExprID) {
        self.expr = expr
    }

    mutating func setNext(_ next: ExprID) { self.next = next }
}

// MARK: Functions and classes

/// A function expression, an arrow function or a method definition: the function's metadata, which the parse finishes
/// with `FunctionMetadataNode::finishParsing` when it makes the node.
struct BaseFuncExprNode {
    let metadata: FunctionMetadataHandle
}

struct YieldExprNode {
    var exceptionData = ThrowableExpressionData()
    let argument: ExprID?
    let delegate: Bool
}

struct AwaitExprNode {
    var exceptionData = ThrowableExpressionData()
    let argument: ExprID
}

struct ClassExprNode {
    var exceptionData = ThrowableExpressionData()
    var environment: VariableEnvironmentNode
    let classHeadEnvironment: VariableEnvironmentHandle
    let classSource: SourceRange
    let name: JSC.JSParseIdentifier
    private(set) var ecmaName: JSC.JSParseIdentifier
    let constructorExpression: ExprID?
    let classHeritage: ExprID?
    let classElements: ExprID?
    let needsLexicalScope: Bool

    mutating func setEcmaName(_ name: JSC.JSParseIdentifier) { ecmaName = self.name.isNull ? name : self.name }
}

struct DestructuringAssignmentNode {
    let bindings: PatternID
    let initializer: ExprID?
}

// MARK: Making nodes

extension ASTArena {
    /// A number literal; `isInteger` makes an `IntegerNode`, for a literal written as an integer.
    mutating func makeNumber(_ location: JSC.JSTokenLocation, _ value: Double, isInteger: Bool) -> ExprID {
        let node = isInteger ? NumberNode.integer(value) : NumberNode.double(value)
        return make(.number, ExpressionNode(location, resultType: node.resultType, .number(node)))
    }

    mutating func makeNull(_ location: JSC.JSTokenLocation) -> ExprID {
        make(.null, ExpressionNode(location, resultType: .nullType(), .null))
    }

    mutating func makeBoolean(_ location: JSC.JSTokenLocation, _ value: Bool) -> ExprID {
        make(.boolean, ExpressionNode(location, resultType: .booleanType(), .boolean(value)))
    }

    mutating func makeString(_ location: JSC.JSTokenLocation, _ value: JSC.JSParseIdentifier) -> ExprID {
        make(.string, ExpressionNode(location, resultType: .stringType(), .string(value)))
    }

    mutating func makeBigInt(_ location: JSC.JSTokenLocation, _ node: BigIntNode) -> ExprID {
        make(.bigInt, ExpressionNode(location, resultType: .bigIntType(), .bigInt(node)))
    }

    mutating func makeTypeOfResolve(_ location: JSC.JSTokenLocation, _ node: TypeOfResolveNode) -> ExprID {
        make(.typeOfResolve, ExpressionNode(location, resultType: .stringType(), .typeOfResolve(node)))
    }

    mutating func makeTypeOfValue(_ location: JSC.JSTokenLocation, _ expr: ExprID) -> ExprID {
        make(.typeOfValue, ExpressionNode(location, resultType: .stringType(), .typeOfValue(expr)))
    }

    mutating func makeUnaryOp(_ location: JSC.JSTokenLocation, _ operation: UnaryOpNode.Operation, _ expr: ExprID) -> ExprID {
        let node = UnaryOpNode(expr: expr, operation: operation)
        return make(.unaryOp, ExpressionNode(location, resultType: node.resultType(operand: self[expr].resultDescriptor), .unaryOp(node)))
    }

    /// A binary operator; `instanceof` and `in` are made as the `instanceOf` and `in` kinds, with `exceptionData`.
    mutating func makeBinaryOp(
        _ location: JSC.JSTokenLocation,
        _ operation: BinaryOpNode.Operation,
        _ lhs: ExprID,
        _ rhs: ExprID,
        rightHasAssignments: Bool,
        exceptionData: ThrowableExpressionData = ThrowableExpressionData()
    ) -> ExprID {
        let binary = BinaryOpNode(operation: operation, lhs: lhs, rhs: rhs, rightHasAssignments: rightHasAssignments)
        let resultType = operation.resultType(lhs: self[lhs].resultDescriptor, rhs: self[rhs].resultDescriptor)
        let (exprKind, kind): (ExprKind, ExpressionNode.Kind) =
            switch operation {
            case .instanceOf: (.instanceOf, .instanceOf(ThrowableBinaryOpNode(exceptionData: exceptionData, binary: binary)))
            case .in: (.in, .in(ThrowableBinaryOpNode(exceptionData: exceptionData, binary: binary)))
            default: (.binaryOp, .binaryOp(binary))
            }
        return make(exprKind, ExpressionNode(location, resultType: resultType, kind))
    }

    mutating func makeLogicalOp(
        _ location: JSC.JSTokenLocation,
        _ expr1: ExprID,
        _ expr2: ExprID,
        _ logicalOperator: LogicalOperator
    ) -> ExprID {
        let resultType = JSC.ResultType.forLogicalOp(self[expr1].resultDescriptor, self[expr2].resultDescriptor)
        let node = LogicalOpNode(operator: logicalOperator, expr1: expr1, expr2: expr2)
        return make(.logicalOp, ExpressionNode(location, resultType: resultType, .logicalOp(node)))
    }

    mutating func makeCoalesce(
        _ location: JSC.JSTokenLocation,
        _ expr1: ExprID,
        _ expr2: ExprID,
        hasAbsorbedOptionalChain: Bool
    ) -> ExprID {
        let resultType = JSC.ResultType.forCoalesce(self[expr1].resultDescriptor, self[expr2].resultDescriptor)
        let node = CoalesceNode(expr1: expr1, expr2: expr2, hasAbsorbedOptionalChain: hasAbsorbedOptionalChain)
        return make(.coalesce, ExpressionNode(location, resultType: resultType, .coalesce(node)))
    }

    /// An element of an array literal, appended to the list ending with `previous`.
    mutating func makeElement(elision: Int32, value: ExprID, after previous: ElementID? = nil) -> ElementID {
        let element = make(ElementNode(elision: elision, value: value))
        if let previous {
            modify(previous) { $0.next = element }
        }
        return element
    }

    /// A cell of a template literal's list of strings or of substitutions, appended to the list ending with `previous`.
    mutating func makeExpressionList(_ value: ExprID, after previous: ExpressionListID? = nil) -> ExpressionListID {
        let cell = make(ExpressionListNode(value: value))
        if let previous {
            modify(previous) { $0.next = cell }
        }
        return cell
    }

    /// An argument, appended to the argument list ending with `previous`.
    mutating func makeArgumentList(_ location: JSC.JSTokenLocation, _ expr: ExprID, after previous: ExprID? = nil) -> ExprID {
        let argument = make(.argumentList, ExpressionNode(location, .argumentList(ArgumentListNode(expr: expr))))
        if let previous {
            modify(previous) { node in
                guard case .argumentList(var list) = node.kind else {
                    preconditionFailure("an argument list continues only an argument list")
                }
                list.next = argument
                node.kind = .argumentList(list)
            }
        }
        return argument
    }

    /// A property of an object literal or an element of a class, appended to the property list ending with `previous`.
    mutating func makePropertyList(
        _ location: JSC.JSTokenLocation,
        _ property: ClassElementID,
        after previous: ExprID? = nil
    ) -> ExprID {
        let list = make(.propertyList, ExpressionNode(location, .propertyList(PropertyListNode(node: property))))
        if let previous {
            modify(previous) { node in
                guard case .propertyList(var previousList) = node.kind else {
                    preconditionFailure("a property list continues only a property list")
                }
                previousList.next = list
                node.kind = .propertyList(previousList)
            }
        }
        return list
    }

    mutating func makeClassExpr(
        _ location: JSC.JSTokenLocation,
        name: JSC.JSParseIdentifier,
        classSource: SourceRange,
        classHeadEnvironment: VariableEnvironmentHandle,
        classEnvironment: VariableEnvironmentHandle,
        constructorExpression: ExprID?,
        classHeritage: ExprID?,
        classElements: ExprID?
    ) -> ExprID {
        let node = ClassExprNode(
            environment: VariableEnvironmentNode(lexicalVariables: classEnvironment),
            classHeadEnvironment: classHeadEnvironment,
            classSource: classSource,
            name: name,
            ecmaName: name,
            constructorExpression: constructorExpression,
            classHeritage: classHeritage,
            classElements: classElements,
            needsLexicalScope: shouldCreateLexicalScopeForClass(classElements)
        )
        return make(.classExpr, ExpressionNode(location, .classExpr(make(node))))
    }
}

// MARK: Lists

extension ASTArena {
    /// The property list node `id` is, which the caller knows it to be.
    func propertyList(_ id: ExprID) -> PropertyListNode {
        guard case .propertyList(let list) = self[id].kind else {
            preconditionFailure("not a property list")
        }
        return list
    }

    /// Calls `body` with each property of the property list starting at `head`, until it returns true.
    private func containsProperty(from head: ExprID?, where body: (PropertyNode) -> Bool) -> Bool {
        var current = head
        while let id = current {
            let list = propertyList(id)
            if body(self[list.node]) {
                return true
            }
            current = list.next
        }
        return false
    }

    func hasStaticallyNamedProperty(
        _ list: ExprID,
        _ propertyNameKey: UInt,
        identifierKey: (JSC.JSParseIdentifier) -> UInt
    ) -> Bool {
        containsProperty(from: list) { property in
            guard property.isStaticClassProperty, let name = property.name else {
                return false
            }
            return identifierKey(name) == propertyNameKey
        }
    }

    // FIXME: calculate this feature once when parsing the property list.
    // https://bugs.webkit.org/show_bug.cgi?id=206174
    func shouldCreateLexicalScopeForClass(_ list: ExprID?) -> Bool {
        containsProperty(from: list) { $0.isComputedClassField || $0.isPrivate }
    }

    // FIXME: calculate this feature once when parsing the property list.
    // https://bugs.webkit.org/show_bug.cgi?id=206174
    func hasInstanceFields(_ list: ExprID) -> Bool {
        containsProperty(from: list) { $0.isInstanceClassField }
    }

    func hasStaticProperty(
        _ classNode: ClassExprNode,
        _ propertyNameKey: UInt,
        identifierKey: (JSC.JSParseIdentifier) -> UInt
    ) -> Bool {
        guard let classElements = classNode.classElements else {
            return false
        }
        return hasStaticallyNamedProperty(classElements, propertyNameKey, identifierKey: identifierKey)
    }

    func hasInstanceFields(_ classNode: ClassExprNode) -> Bool {
        guard let classElements = classNode.classElements else {
            return false
        }
        return hasInstanceFields(classElements)
    }

    // True if any array slot is a hole, either between elements or trailing. Spread-based
    // emission (op_new_array_with_spread, op_call_varargs_with_spread) cannot express holes.
    func hasElision(_ array: ArrayNode) -> Bool {
        if array.elision != 0 {
            return true
        }
        var current = array.elements
        while let id = current {
            let element = self[id]
            if element.elision != 0 {
                return true
            }
            current = element.next
        }
        return false
    }

    /// `ExpressionNode::isSimpleArray`: an array literal with no hole and no spread.
    func isSimpleArray(_ id: ExprID) -> Bool {
        guard case .array(let array) = self[id].kind, array.elision == 0 else {
            return false
        }
        var current = array.elements
        while let elementID = current {
            let element = self[elementID]
            if element.elision != 0 || self[element.value].isSpreadExpression {
                return false
            }
            current = element.next
        }
        return true
    }

    /// `BaseDotNode::isArgumentsLengthAccess`: `arguments.length`.
    ///
    /// False where `isArgumentsLengthAccess` is false whatever the keys: the node reads no property by name.
    @inline(always)
    func mayBeArgumentsLengthAccess(_ id: ExprID) -> Bool {
        switch self[id].kind {
        case .dotAccessor, .functionCallDot, .callFunctionCallDot, .applyFunctionCallDot,
            .hasOwnPropertyFunctionCallDot, .reflectConstructFunctionCallDot, .assignDot, .readModifyDot, .shortCircuitReadModifyDot:
            true
        default:
            false
        }
    }

    func isArgumentsLengthAccess(
        _ id: ExprID,
        argumentsKey: UInt,
        lengthKey: UInt,
        identifierKey: (JSC.JSParseIdentifier) -> UInt
    ) -> Bool {
        guard let names = argumentsLengthAccessNames(id) else {
            return false
        }
        return identifierKey(names.base) == argumentsKey && identifierKey(names.property) == lengthKey
    }

    /// The names `isArgumentsLengthAccess` compares: the identifier the base resolves and the property's, or nil
    /// where the node is not a dot access on a resolved name.
    func argumentsLengthAccessNames(_ id: ExprID) -> (base: JSC.JSParseIdentifier, property: JSC.JSParseIdentifier)? {
        let base: ExprID
        let identifier: JSC.JSParseIdentifier
        switch self[id].kind {
        case .dotAccessor(let node): (base, identifier) = (node.base, node.identifier)
        case .functionCallDot(let node), .callFunctionCallDot(let node, _), .applyFunctionCallDot(let node, _),
            .hasOwnPropertyFunctionCallDot(let node), .reflectConstructFunctionCallDot(let node):
            (base, identifier) = (node.base, node.identifier)
        case .assignDot(let node): (base, identifier) = (node.base, node.identifier)
        case .readModifyDot(let node), .shortCircuitReadModifyDot(let node): (base, identifier) = (node.base, node.identifier)
        default: return nil
        }
        guard case .resolve(let resolve) = self[base].kind else {
            return nil
        }
        return (resolve.identifier, identifier)
    }
}
