// Copyright (C) 2010-2019 Apple Inc. All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
// 1. Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright
//    notice, this list of conditions and the following disclaimer in the
//    documentation and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS''
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
// THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS
// BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
// THE POSSIBILITY OF SUCH DAMAGE.

internal import JSCSwiftBoundary

// MARK: The builder

/// The parser's tree builder: it makes the parse's nodes in its arena.
///
/// The facade is not copyable and the parser passes it as an inout borrow, so the builder cannot store it; each member
/// takes it as a parameter.
struct ASTBuilder: TreeBuilder, ~Copyable {
    /// A node as the parser holds it: an index into one of the arena's families, or a value the parser passes
    /// back to the builder (the arguments of a call, a list being built).
    enum Node: TreeHandle {
        case none
        case expression(ExprID)
        case property(ClassElementID)
        case element(ElementID)
        case expressionList(ExpressionListID)
        case arguments(ArgumentsNode)
        case functionMetadata(FunctionMetadataHandle)
        case statement(StmtID)
        case sourceElements(SourceElementsID)
        case pattern(PatternID)
        case parameters(index: Int)
        case clause(CaseClauseID)
        case clauseList(index: Int)
        case moduleItem(ModuleItemID)
        case moduleItemList(index: Int)

        static var null: Node { .none }
        var isNull: Bool {
            if case .none = self { true } else { false }
        }

        var expression: ExprID? {
            if case .expression(let id) = self { id } else { nil }
        }
    }

    typealias Property = Node
    typealias SavedBinaryExpression = Int32

    struct BinaryOpInfo: BitwiseCopyable {
        var start: JSC.JSTextPosition
        var divot: JSC.JSTextPosition
        var end: JSC.JSTextPosition
        var hasAssignment: Bool

        init(start: JSC.JSTextPosition, divot: JSC.JSTextPosition, end: JSC.JSTextPosition, hasAssignment: Bool) {
            self.start = start
            self.divot = divot
            self.end = end
            self.hasAssignment = hasAssignment
        }

        init(_ lhs: BinaryOpInfo, _ rhs: BinaryOpInfo) {
            start = lhs.start
            divot = rhs.start
            end = rhs.end
            hasAssignment = lhs.hasAssignment || rhs.hasAssignment
        }
    }

    struct BinaryOperand: BitwiseCopyable {
        var expression: ExprID
        var info: BinaryOpInfo
    }

    fileprivate struct AssignmentInfo {
        var node: ExprID
        var start: JSC.JSTextPosition
        var divot: JSC.JSTextPosition
        var initAssignments: Int32
        var `operator`: Operator
    }

    fileprivate struct BinaryOperator {
        var token: Int32
        var precedence: Int32
    }

    fileprivate struct UnaryToken {
        var type: Int32
        var start: JSC.JSTextPosition
    }

    static var createsAST: Bool { true }
    static var needsFreeVariableInfo: Bool { true }
    static var dontBuildKeywords: LexerFlags { [] }
    static var dontBuildStrings: LexerFlags { [] }

    /// The builder's buffers that no node points into: the operator stacks and the lists the parser appends to.
    ///
    /// A parse's end empties them, and the table keeps one set beside its spare arenas for the next parse
    /// (`ASTBuilder(reservingFor:parser:)`), so a run of small parses allocates none of them.
    struct Scratch: ~Copyable {
        // The operator stacks are as deep as an expression nests, so a small fixed capacity holds most parses
        // without growing.
        fileprivate var binaryOperandStack = UniqueArray<BinaryOperand>(capacity: 16)
        fileprivate var assignmentInfoStack = UniqueArray<AssignmentInfo>(capacity: 16)
        fileprivate var binaryOperatorStack = UniqueArray<BinaryOperator>(capacity: 16)
        fileprivate var unaryTokenStack = UniqueArray<UnaryToken>(capacity: 16)
        // The lists the parser appends to after making them; a node holds the index of its list. Each has one owner, so
        // appending and emptying check no uniqueness.
        var parameterLists = UniqueArray<FunctionParameters>()
        var clauseLists = UniqueArray<CaseClauseList>()
        var moduleItemLists = UniqueArray<ModuleItemList>()

        init() {}

        /// The bytes the buffers hold room for, which a kept set keeps.
        var reservedBytes: Int {
            binaryOperandStack.capacity * MemoryLayout<BinaryOperand>.stride
                + assignmentInfoStack.capacity * MemoryLayout<AssignmentInfo>.stride
                + binaryOperatorStack.capacity * MemoryLayout<BinaryOperator>.stride
                + unaryTokenStack.capacity * MemoryLayout<UnaryToken>.stride
                + parameterLists.capacity * MemoryLayout<FunctionParameters>.stride
                + clauseLists.capacity * MemoryLayout<CaseClauseList>.stride
                + moduleItemLists.capacity * MemoryLayout<ModuleItemList>.stride
        }

        /// Empties the buffers for another parse, keeping their room: nothing in them holds a reference.
        mutating func removeAll() {
            binaryOperandStack.removeAll()
            assignmentInfoStack.removeAll()
            binaryOperatorStack.removeAll()
            unaryTokenStack.removeAll()
            parameterLists.removeAll()
            clauseLists.removeAll()
            moduleItemLists.removeAll()
        }
    }

    var arena: ASTArena
    var scratch: Scratch
    /// The slot the builder's init reserved, whose cell the arena may have come from and the root goes into; the cell
    /// is read in the table where it is needed (`install` or `recycle`), not held by the builder.
    let slot: UInt32

    private(set) var codeFeatures: JSC.CodeFeatures = 0
    private(set) var evalCount: Int32 = 0

    /// The end of a failed parse: the arena goes to the table's failed-parse arena or back to its cell, and the
    /// scratch and the parser's buffers to the table's spares.
    consuming func recycleBuffers(sparing parserBuffers: consuming ParserBuffers) {
        ParsedRootSwift.recycle(arena, scratch, parserBuffers, slot: slot)
    }
}

// MARK: Features

extension ASTBuilder {
    mutating func usesThis() { codeFeatures |= JSC.ThisFeature }
    mutating func usesArrowFunction() { codeFeatures |= JSC.ArrowFunctionFeature }
    mutating func usesArguments() { codeFeatures |= JSC.ArgumentsFeature }
    mutating func usesWith() { codeFeatures |= JSC.WithFeature }
    mutating func usesSuperCall() { codeFeatures |= JSC.SuperCallFeature }
    mutating func usesSuperProperty() { codeFeatures |= JSC.SuperPropertyFeature }
    mutating func usesEval() {
        evalCount += 1
        codeFeatures |= JSC.EvalFeature
    }
    mutating func usesNewTarget() { codeFeatures |= JSC.NewTargetFeature }
    mutating func usesAwait() { codeFeatures |= JSC.AwaitFeature }

    mutating func features(_ facade: inout JSC.JSParseFacade) -> Int32 { Int32(codeFeatures) }
    mutating func propagateArgumentsUse(_ facade: inout JSC.JSParseFacade) { usesArguments() }

    mutating func isCallOrApplyDotAccessor(_ facade: inout JSC.JSParseFacade, _ expression: Node) -> Bool {
        guard let id = expression.expression, case .dotAccessor(let dot) = arena[id].kind else {
            return false
        }
        return isWellKnown(&facade, dot.identifier, .callPublicName) || isWellKnown(&facade, dot.identifier, .applyPublicName)
    }

    mutating func setClassElementsHasPrivateAccessors(
        _ facade: inout JSC.JSParseFacade,
        _ classElements: Node,
        _ hasPrivateAccessors: Bool
    ) {
        guard let id = classElements.expression else {
            preconditionFailure("class elements are a property list")
        }
        arena.modify(id) { expression in
            guard case .propertyList(var list) = expression.kind else {
                preconditionFailure("class elements are a property list")
            }
            list.setHasPrivateAccessors(hasPrivateAccessors)
            expression.kind = .propertyList(list)
        }
    }

    mutating func appendFunctionDeclaration(
        _ facade: inout JSC.JSParseFacade,
        _ body: Node,
        to scope: JSC.JSParseScope,
        isSloppyModeHoistingCandidate: Bool
    ) {
        guard case .functionMetadata(let metadata) = body else {
            preconditionFailure("a function declaration's body is its metadata")
        }
        facade.appendRootFunctionMetadata(scope, metadata.index, isSloppyModeHoistingCandidate)
    }
    mutating func hasArgumentsFeature(_ facade: inout JSC.JSParseFacade) -> Bool {
        codeFeatures & JSC.ArgumentsFeature != 0
    }

    // ASTBuilder keeps its operator and operand stacks itself.
    mutating func enterBinaryExpression() -> Int32 { 0 }
    mutating func leaveBinaryExpression(_ saved: Int32) {}
    mutating func enterUnaryExpression() -> Int32 { 0 }
    mutating func leaveUnaryExpression(_ saved: Int32) {}
}

// MARK: Shared helpers

extension ASTBuilder {
    /// The expression a node the parser passes as an expression holds.
    func expression(_ node: Node) -> ExprID {
        guard case .expression(let id) = node else {
            preconditionFailure("the parser passes an expression here")
        }
        return id
    }

    /// The expression a node the parser passes as an optional expression holds (a class field's initializer,
    /// which C++ passes as a possibly null `ExpressionNode*`).
    func optionalExpression(_ node: Node) -> ExprID? {
        node.isNull ? nil : expression(node)
    }

    func expressionNode(_ node: Node) -> ExpressionNode { arena[expression(node)] }
    /// The kind its handle holds: no load below 2^24 expressions.
    func expressionKind(_ node: Node) -> ExprKind { expression(node).kind(in: arena.expressions) }

    /// The function metadata a function's body is.
    func functionMetadata(_ node: Node) -> FunctionMetadataHandle {
        guard case .functionMetadata(let handle) = node else {
            preconditionFailure("a function's body is its metadata")
        }
        return handle
    }

    /// Moves a scope's environment into the parsed root, which keeps it for the generator.
    mutating func rootEnvironment(_ facade: inout JSC.JSParseFacade, _ environment: JSC.JSParseEnvironment) -> VariableEnvironmentHandle {
        VariableEnvironmentHandle(index: facade.adoptEnvironment(environment))
    }

    func isWellKnown(_ facade: inout JSC.JSParseFacade, _ identifier: JSC.JSParseIdentifier, _ name: JSC.JSParseWellKnownName) -> Bool {
        facade.identifierKey(identifier) == facade.wellKnownKey(name)
    }

    /// The name a function or a class expression takes from where it is assigned (`setEcmaName`).
    ///
    /// Inlined, so the assignment of anything else tests the node's kind and makes no call.
    @inline(always)
    mutating func inferName(_ facade: inout JSC.JSParseFacade, _ name: JSC.JSParseIdentifier, for expression: ExprID) {
        switch arena[expression].kind {
        case .funcExpr, .arrowFuncExpr, .methodDefinition, .classExpr:
            setInferredName(&facade, name, for: expression)
        default:
            break
        }
    }

    @inline(never)
    private mutating func setInferredName(
        _ facade: inout JSC.JSParseFacade,
        _ name: JSC.JSParseIdentifier,
        for expression: ExprID
    ) {
        switch arena[expression].kind {
        case .funcExpr(let function), .arrowFuncExpr(let function), .methodDefinition(let function):
            facade.setFunctionMetadataEcmaName(function.metadata.index, name)
        case .classExpr(let classNode):
            arena.modify(classNode) { $0.setEcmaName(name) }
        default:
            break
        }
    }

    /// Inlined, so a target with no dot access (`isArgumentsLengthAccess` is false for it) makes no call.
    @inline(always)
    mutating func checkArgumentsLengthModification(_ facade: inout JSC.JSParseFacade, _ expression: ExprID?) {
        // Since we exclude pattern `arguments.length` to enable ArgumentsFeature,
        // we need re-enable ArgumentsFeature for `arguments.length` modification.
        guard let expression, arena.mayBeArgumentsLengthAccess(expression) else {
            return
        }
        checkArgumentsLengthAccess(&facade, expression)
    }

    @inline(never)
    private mutating func checkArgumentsLengthAccess(_ facade: inout JSC.JSParseFacade, _ expression: ExprID) {
        let argumentsKey = facade.wellKnownKey(.arguments)
        let lengthKey = facade.wellKnownKey(.length)
        if arena.isArgumentsLengthAccess(
            expression,
            argumentsKey: argumentsKey,
            lengthKey: lengthKey,
            identifierKey: { facade.identifierKey($0) }
        ) {
            usesArguments()
        }
    }

    @inline(always)
    private mutating func make(_ location: JSC.JSTokenLocation, _ exprKind: ExprKind, _ kind: ExpressionNode.Kind) -> Node {
        .expression(arena.make(exprKind, ExpressionNode(location, kind)))
    }

    // The positions a node that can throw reports. Every position is set; asserted in Debug.
    static func exceptionData(
        divot: JSC.JSTextPosition,
        divotStart: JSC.JSTextPosition,
        divotEnd: JSC.JSTextPosition
    ) -> ThrowableExpressionData {
        assert(divot.offset >= 0 && divotStart.offset >= 0 && divotEnd.offset >= 0)
        return ThrowableExpressionData(divot: divot, divotStart: divotStart, divotEnd: divotEnd)
    }
}

// MARK: Number folding

extension ASTBuilder {
    @inline(always)
    private mutating func makeIntegerLikeNumber(_ location: JSC.JSTokenLocation, _ value: Double) -> Node {
        .expression(arena.makeNumber(location, value, isInteger: true))
    }

    @inline(always)
    private mutating func makeDoubleLikeNumber(_ location: JSC.JSTokenLocation, _ value: Double) -> Node {
        .expression(arena.makeNumber(location, value, isInteger: false))
    }

    private mutating func makeNumber(_ location: JSC.JSTokenLocation, _ value: Double, from a: NumberNode, _ b: NumberNode) -> Node {
        a.isIntegerNode && b.isIntegerNode ? makeIntegerLikeNumber(location, value) : makeDoubleLikeNumber(location, value)
    }

    private mutating func makeNumber(_ location: JSC.JSTokenLocation, _ value: Double, from original: NumberNode) -> Node {
        original.isIntegerNode ? makeIntegerLikeNumber(location, value) : makeDoubleLikeNumber(location, value)
    }

    private func number(_ id: ExprID) -> NumberNode? {
        if case .number(let number) = arena[id].kind { number } else { nil }
    }

    private func numbers(_ lhs: ExprID, _ rhs: ExprID) -> (NumberNode, NumberNode)? {
        guard let a = number(lhs), let b = number(rhs) else {
            return nil
        }
        return (a, b)
    }

    /// The binary operators `makeBinaryNode` makes with no folding, by token.
    private static func plainBinaryOperation(_ token: JSC.JSTokenType) -> BinaryOpNode.Operation? {
        switch token {
        case .eqEq: .equal
        case .ne: .notEqual
        case .strEq: .strictEqual
        case .strNEq: .notStrictEqual
        case .lt: .less
        case .gt: .greater
        case .le: .lessEq
        case .ge: .greaterEq
        default: nil
        }
    }

    private mutating func makeBinaryNode(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ token: Int32,
        _ lhs: BinaryOperand,
        _ rhs: BinaryOperand
    ) -> Node {
        let expr1 = lhs.expression
        let expr2 = rhs.expression
        let rightHasAssignments = rhs.info.hasAssignment
        let tokenType = JSC.JSTokenType(rawValue: JSC.JSTokenType.RawValue(truncatingIfNeeded: token))
        if let operation = Self.plainBinaryOperation(tokenType) {
            return .expression(arena.makeBinaryOp(location, operation, expr1, expr2, rightHasAssignments: rightHasAssignments))
        }
        switch tokenType {
        case .coalesce:
            return makeCoalesceNode(location, expr1, expr2)
        case .or:
            return .expression(arena.makeLogicalOp(location, expr1, expr2, .or))
        case .and:
            return .expression(arena.makeLogicalOp(location, expr1, expr2, .and))
        case .instanceofKeyword, .inKeyword:
            let operation: BinaryOpNode.Operation = tokenType == .inKeyword ? .in : .instanceOf
            let exceptionData = Self.exceptionData(divot: rhs.info.start, divotStart: lhs.info.start, divotEnd: rhs.info.end)
            return .expression(
                arena.makeBinaryOp(
                    location,
                    operation,
                    expr1,
                    expr2,
                    rightHasAssignments: rightHasAssignments,
                    exceptionData: exceptionData
                )
            )
        case .bitOr:
            return makeIntegerFold(location, expr1, expr2, .bitOr, rightHasAssignments) { JSC.toInt32($0) | JSC.toInt32($1) }
        case .bitXor:
            return makeIntegerFold(location, expr1, expr2, .bitXOr, rightHasAssignments) { JSC.toInt32($0) ^ JSC.toInt32($1) }
        case .bitAnd:
            return makeIntegerFold(location, expr1, expr2, .bitAnd, rightHasAssignments) { JSC.toInt32($0) & JSC.toInt32($1) }
        case .lShift:
            return makeIntegerFold(location, expr1, expr2, .leftShift, rightHasAssignments) {
                JSC.toInt32($0) &<< (JSC.toUInt32($1) & 0x1f)
            }
        case .rShift:
            return makeIntegerFold(location, expr1, expr2, .rightShift, rightHasAssignments) {
                JSC.toInt32($0) &>> (JSC.toUInt32($1) & 0x1f)
            }
        case .urShift:
            guard let (a, b) = numbers(expr1, expr2) else {
                return .expression(
                    arena.makeBinaryOp(location, .unsignedRightShift, expr1, expr2, rightHasAssignments: rightHasAssignments)
                )
            }
            return makeIntegerLikeNumber(location, Double(JSC.toUInt32(a.value) &>> (JSC.toUInt32(b.value) & 0x1f)))
        case .plus:
            return makeArithmeticFold(location, expr1, expr2, .add, rightHasAssignments, +)
        case .minus:
            return makeArithmeticFold(location, expr1, expr2, .sub, rightHasAssignments, -)
        case .times:
            return makeMultNode(location, expr1, expr2, rightHasAssignments)
        case .divide:
            return makeDivNode(location, expr1, expr2, rightHasAssignments)
        case .mod:
            guard let (a, b) = numbers(expr1, expr2) else {
                return .expression(arena.makeBinaryOp(location, .mod, expr1, expr2, rightHasAssignments: rightHasAssignments))
            }
            return makeIntegerLikeNumber(location, a.value.truncatingRemainder(dividingBy: b.value))
        case .pow:
            return makeArithmeticFold(location, expr1, expr2, .pow, rightHasAssignments) { JSC.JSParseMathPow($0, $1) }
        default:
            preconditionFailure("not a binary operator token")
        }
    }

    /// A bitwise or shift operator, folded to an integer when both operands are numbers.
    private mutating func makeIntegerFold(
        _ location: JSC.JSTokenLocation,
        _ expr1: ExprID,
        _ expr2: ExprID,
        _ operation: BinaryOpNode.Operation,
        _ rightHasAssignments: Bool,
        _ fold: (Double, Double) -> Int32
    ) -> Node {
        guard let (a, b) = numbers(expr1, expr2) else {
            return .expression(arena.makeBinaryOp(location, operation, expr1, expr2, rightHasAssignments: rightHasAssignments))
        }
        return makeIntegerLikeNumber(location, Double(fold(a.value, b.value)))
    }

    /// An arithmetic operator, folded to an integer node when both operands are.
    private mutating func makeArithmeticFold(
        _ location: JSC.JSTokenLocation,
        _ expr1: ExprID,
        _ expr2: ExprID,
        _ operation: BinaryOpNode.Operation,
        _ rightHasAssignments: Bool,
        _ fold: (Double, Double) -> Double
    ) -> Node {
        guard let (a, b) = numbers(expr1, expr2) else {
            return .expression(arena.makeBinaryOp(location, operation, expr1, expr2, rightHasAssignments: rightHasAssignments))
        }
        return makeNumber(location, fold(a.value, b.value), from: a, b)
    }

    private mutating func makeMultNode(
        _ location: JSC.JSTokenLocation,
        _ expr1: ExprID,
        _ expr2: ExprID,
        _ rightHasAssignments: Bool
    ) -> Node {
        if let (a, b) = numbers(expr1, expr2) {
            return makeNumber(location, a.value * b.value, from: a, b)
        }
        if let a = number(expr1), a.value == 1 {
            return createUnaryPlus(location, expr2)
        }
        if let b = number(expr2), b.value == 1 {
            return createUnaryPlus(location, expr1)
        }
        return .expression(arena.makeBinaryOp(location, .mult, expr1, expr2, rightHasAssignments: rightHasAssignments))
    }

    private mutating func makeDivNode(
        _ location: JSC.JSTokenLocation,
        _ expr1: ExprID,
        _ expr2: ExprID,
        _ rightHasAssignments: Bool
    ) -> Node {
        guard let (a, b) = numbers(expr1, expr2) else {
            return .expression(arena.makeBinaryOp(location, .div, expr1, expr2, rightHasAssignments: rightHasAssignments))
        }
        let result = a.value / b.value
        if Double(WTF.truncateDoubleToInt64(result)) == result {
            return makeNumber(location, result, from: a, b)
        }
        return makeDoubleLikeNumber(location, result)
    }

    private mutating func makeCoalesceNode(_ location: JSC.JSTokenLocation, _ expr1: ExprID, _ expr2: ExprID) -> Node {
        // Optimization for `x?.y ?? z`.
        if case .optionalChain(let optionalChain) = arena[expr1].kind, !optionalChain.expr.kind(in: arena.expressions).isDeleteNode {
            return .expression(arena.makeCoalesce(location, optionalChain.expr, expr2, hasAbsorbedOptionalChain: true))
        }
        return .expression(arena.makeCoalesce(location, expr1, expr2, hasAbsorbedOptionalChain: false))
    }

    private mutating func createUnaryPlus(_ location: JSC.JSTokenLocation, _ expr: ExprID) -> Node {
        // Unary plus is ToNumber, which is the identity for Number. For anything else, it is observable.
        if arena[expr].resultDescriptor.definitelyIsNumber() {
            return .expression(expr)
        }
        return .expression(arena.makeUnaryOp(location, .plus, expr))
    }
}

// MARK: Unary operators

extension ASTBuilder {
    mutating func createLogicalNot(_ facade: inout JSC.JSParseFacade, _ location: JSC.JSTokenLocation, _ expr: Node) -> Node {
        let id = expression(expr)
        if let number = number(id) {
            return .expression(arena.makeBoolean(location, number.value == 0 || number.value.isNaN))
        }
        return .expression(arena.makeUnaryOp(location, .logicalNot, id))
    }

    mutating func createUnaryPlus(_ facade: inout JSC.JSParseFacade, _ location: JSC.JSTokenLocation, _ expr: Node) -> Node {
        createUnaryPlus(location, expression(expr))
    }

    mutating func makeNegateNode(_ facade: inout JSC.JSParseFacade, _ location: JSC.JSTokenLocation, _ expr: Node) -> Node {
        let id = expression(expr)
        switch arena[id].kind {
        case .number(let number):
            return makeNumber(location, -number.value, from: number)
        case .bigInt(let bigInt):
            return .expression(arena.makeBigInt(location, BigIntNode(value: bigInt.identifier, radix: bigInt.radix, sign: !bigInt.sign)))
        default:
            return .expression(arena.makeUnaryOp(location, .negate, id))
        }
    }

    mutating func makeBitwiseNotNode(_ facade: inout JSC.JSParseFacade, _ location: JSC.JSTokenLocation, _ expr: Node) -> Node {
        let id = expression(expr)
        if let number = number(id) {
            return makeIntegerLikeNumber(location, Double(~JSC.toInt32(number.value)))
        }
        return .expression(arena.makeUnaryOp(location, .bitwiseNot, id))
    }

    mutating func createVoid(_ facade: inout JSC.JSParseFacade, _ location: JSC.JSTokenLocation, _ expr: Node) -> Node {
        make(location, .void, .void(expression(expr)))
    }

    mutating func makeTypeOfNode(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ expr: Node,
        _ start: JSC.JSTextPosition,
        _ divot: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition
    ) -> Node {
        let id = expression(expr)
        if case .resolve(let resolve) = arena[id].kind {
            let node = TypeOfResolveNode(
                exceptionData: Self.exceptionData(divot: start, divotStart: divot, divotEnd: end),
                identifier: resolve.identifier
            )
            return .expression(arena.makeTypeOfResolve(location, node))
        }
        return .expression(arena.makeTypeOfValue(location, id))
    }

    mutating func makeDeleteNode(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ expr: Node,
        _ start: JSC.JSTextPosition,
        _ divot: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition
    ) -> Node {
        .expression(makeDeleteNode(&facade, location, expression(expr), start, divot, end))
    }

    private mutating func makeDeleteNode(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ expr: ExprID,
        _ start: JSC.JSTextPosition,
        _ divot: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition
    ) -> ExprID {
        let node = arena[expr]
        if case .optionalChain(var optionalChain) = node.kind, optionalChain.expr.kind(in: arena.expressions).isLocation {
            assert(!optionalChain.expr.kind(in: arena.expressions).isResolveNode)
            optionalChain.setExpr(makeDeleteNode(&facade, location, optionalChain.expr, start, divot, end))
            arena.modify(expr) { $0.kind = .optionalChain(optionalChain) }
            return expr
        }
        let exceptionData = Self.exceptionData(divot: divot, divotStart: start, divotEnd: end)
        switch node.kind {
        case .resolve(let resolve):
            return arena.make(
                .deleteResolve,
                ExpressionNode(location, .deleteResolve(DeleteResolveNode(exceptionData: exceptionData, identifier: resolve.identifier)))
            )
        case .bracketAccessor(let bracket):
            let delete = DeleteBracketNode(exceptionData: exceptionData, base: bracket.base, subscript: bracket.subscript)
            return arena.make(.deleteBracket, ExpressionNode(location, .deleteBracket(delete)))
        case .dotAccessor(let dot):
            checkArgumentsLengthModification(&facade, expr)
            let delete = DeleteDotNode(exceptionData: exceptionData, base: dot.base, identifier: dot.identifier)
            return arena.make(.deleteDot, ExpressionNode(location, .deleteDot(delete)))
        default:
            assert(!node.isLocation)
            return arena.make(.deleteValue, ExpressionNode(location, .deleteValue(expr)))
        }
    }

    mutating func makePrefixNode(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ expr: Node,
        _ op: JSC.Operator,
        _ start: JSC.JSTextPosition,
        _ divot: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition
    ) -> Node {
        let id = expression(expr)
        checkArgumentsLengthModification(&facade, id)
        return make(location, .prefix, .prefix(makePrefix(id, op, start, divot, end)))
    }

    mutating func makePostfixNode(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ expr: Node,
        _ op: JSC.Operator,
        _ start: JSC.JSTextPosition,
        _ divot: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition
    ) -> Node {
        let id = expression(expr)
        checkArgumentsLengthModification(&facade, id)
        return make(location, .postfix, .postfix(makePrefix(id, op, start, divot, end)))
    }

    private func makePrefix(
        _ expr: ExprID,
        _ op: JSC.Operator,
        _ start: JSC.JSTextPosition,
        _ divot: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition
    ) -> PrefixNode {
        PrefixNode(
            exceptionData: ThrowablePrefixedSubExpressionData(divot: divot, divotStart: start, divotEnd: end),
            expr: expr,
            operator: Operator(op)
        )
    }
}

// MARK: Primary expressions

extension ASTBuilder {
    mutating func createThisExpr(_ facade: inout JSC.JSParseFacade, _ location: JSC.JSTokenLocation) -> Node {
        usesThis()
        return make(location, .this, .this)
    }

    mutating func createSuperExpr(_ facade: inout JSC.JSParseFacade, _ location: JSC.JSTokenLocation) -> Node {
        make(location, .super, .super)
    }

    mutating func createImportExpr(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ expr: Node,
        _ option: Node,
        _ deferred: Bool,
        _ start: JSC.JSTextPosition,
        _ divot: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition
    ) -> Node {
        let node = ImportNode(
            exceptionData: Self.exceptionData(divot: divot, divotStart: start, divotEnd: end),
            expr: expression(expr),
            option: option.expression,
            deferred: deferred
        )
        return make(location, .import, .import(node))
    }

    mutating func createNewTargetExpr(_ facade: inout JSC.JSParseFacade, _ location: JSC.JSTokenLocation) -> Node {
        usesNewTarget()
        return make(location, .newTarget, .newTarget)
    }

    mutating func createImportMetaExpr(_ facade: inout JSC.JSParseFacade, _ location: JSC.JSTokenLocation, _ expr: Node) -> Node {
        make(location, .importMeta, .importMeta(expr.expression))
    }

    mutating func setIsParenthesized(_ facade: inout JSC.JSParseFacade, _ expr: Node) {
        arena.modify(expression(expr)) { $0.setIsParenthesized() }
    }

    mutating func isMetaProperty(_ facade: inout JSC.JSParseFacade, _ node: Node) -> Bool { expressionKind(node).isMetaProperty }
    mutating func isNewTarget(_ facade: inout JSC.JSParseFacade, _ node: Node) -> Bool { expressionKind(node).isNewTarget }
    mutating func isImportMeta(_ facade: inout JSC.JSParseFacade, _ node: Node) -> Bool { expressionKind(node).isImportMeta }

    mutating func createResolve(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ ident: JSC.JSParseIdentifier,
        _ start: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition,
        _ needToCheckUsesArguments: Bool
    ) -> Node {
        if needToCheckUsesArguments && isWellKnown(&facade, ident, .arguments) {
            usesArguments()
        }

        if facade.isSymbol(ident), let entry = Optional(fromCxx: facade.lookUpBytecodeIntrinsic(ident)) {
            let node = BytecodeIntrinsicNode(
                exceptionData: Self.exceptionData(divot: start, divotStart: start, divotEnd: end),
                entry: entry,
                identifier: ident,
                args: nil,
                type: .constant
            )
            return make(location, .bytecodeIntrinsic, .bytecodeIntrinsic(node))
        }

        return make(location, .resolve, .resolve(ResolveNode(identifier: ident, start: start)))
    }

    mutating func createPrivateIdentifierNode(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ ident: JSC.JSParseIdentifier
    ) -> Node {
        make(location, .privateIdentifier, .privateIdentifier(ident))
    }

    mutating func createObjectLiteral(_ facade: inout JSC.JSParseFacade, _ location: JSC.JSTokenLocation) -> Node {
        make(location, .objectLiteral, .objectLiteral(list: nil))
    }

    mutating func createObjectLiteral(_ facade: inout JSC.JSParseFacade, _ location: JSC.JSTokenLocation, _ properties: Node) -> Node {
        make(location, .objectLiteral, .objectLiteral(list: expression(properties)))
    }

    mutating func createArray(_ facade: inout JSC.JSParseFacade, _ location: JSC.JSTokenLocation, _ elisions: Int32) -> Node {
        make(location, .array, .array(ArrayNode(elision: elisions)))
    }

    mutating func createArray(_ facade: inout JSC.JSParseFacade, _ location: JSC.JSTokenLocation, _ elems: Node) -> Node {
        make(location, .array, .array(ArrayNode(elements: elementList(elems))))
    }

    mutating func createArray(_ facade: inout JSC.JSParseFacade, _ location: JSC.JSTokenLocation, _ elisions: Int32, _ elems: Node) -> Node
    {
        make(location, .array, .array(ArrayNode(elision: elisions, elements: elementList(elems))))
    }

    mutating func createDoubleExpr(_ facade: inout JSC.JSParseFacade, _ location: JSC.JSTokenLocation, _ d: Double) -> Node {
        makeDoubleLikeNumber(location, d)
    }

    mutating func createIntegerExpr(_ facade: inout JSC.JSParseFacade, _ location: JSC.JSTokenLocation, _ d: Double) -> Node {
        makeIntegerLikeNumber(location, d)
    }

    mutating func createBigInt(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ bigInt: JSC.JSParseIdentifier,
        _ radix: UInt8
    ) -> Node {
        .expression(arena.makeBigInt(location, BigIntNode(value: bigInt, radix: radix)))
    }

    mutating func createString(_ facade: inout JSC.JSParseFacade, _ location: JSC.JSTokenLocation, _ string: JSC.JSParseIdentifier) -> Node
    {
        assert(!string.isNull)
        return .expression(arena.makeString(location, string))
    }

    mutating func createBoolean(_ facade: inout JSC.JSParseFacade, _ location: JSC.JSTokenLocation, _ b: Bool) -> Node {
        .expression(arena.makeBoolean(location, b))
    }

    mutating func createNull(_ facade: inout JSC.JSParseFacade, _ location: JSC.JSTokenLocation) -> Node {
        .expression(arena.makeNull(location))
    }

    mutating func createRegExp(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ pattern: JSC.JSParseIdentifier,
        _ flags: JSC.JSParseIdentifier,
        _ start: JSC.JSTextPosition,
        _ skipSyntaxCheck: Bool
    ) -> Node {
        if !skipSyntaxCheck && facade.checkRegularExpressionSyntax(pattern, flags) != 0 {
            return .none
        }
        // + 2 for the two /'s
        let size = Int32(facade.identifierLength(pattern)) + 2
        let end = JSC.JSTextPosition(start.offset + size)
        return make(
            location,
            .regExp,
            .regExp(
                RegExpNode(exceptionData: Self.exceptionData(divot: end, divotStart: start, divotEnd: end), pattern: pattern, flags: flags)
            )
        )
    }

    mutating func createTemplateString(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ cooked: JSC.JSParseIdentifier,
        _ raw: JSC.JSParseIdentifier
    ) -> Node {
        make(
            location,
            .templateString,
            .templateString(TemplateStringNode(cooked: cooked.isNull ? nil : cooked, raw: raw.isNull ? nil : raw))
        )
    }

    mutating func createTemplateStringList(_ facade: inout JSC.JSParseFacade, _ templateString: Node) -> Node {
        .expressionList(arena.makeExpressionList(expression(templateString)))
    }

    mutating func createTemplateStringList(_ facade: inout JSC.JSParseFacade, _ templateStringList: Node, _ templateString: Node) -> Node {
        .expressionList(arena.makeExpressionList(expression(templateString), after: expressionList(templateStringList)))
    }

    mutating func createTemplateExpressionList(_ facade: inout JSC.JSParseFacade, _ expression: Node) -> Node {
        .expressionList(arena.makeExpressionList(self.expression(expression)))
    }

    mutating func createTemplateExpressionList(
        _ facade: inout JSC.JSParseFacade,
        _ templateExpressionListNode: Node,
        _ expression: Node
    ) -> Node {
        .expressionList(arena.makeExpressionList(self.expression(expression), after: expressionList(templateExpressionListNode)))
    }

    mutating func createTemplateLiteral(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ templateStringList: Node
    ) -> Node {
        make(location, .templateLiteral, .templateLiteral(TemplateLiteralNode(templateStrings: expressionList(templateStringList))))
    }

    mutating func createTemplateLiteral(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ templateStringList: Node,
        _ templateExpressionList: Node
    ) -> Node {
        let literal = TemplateLiteralNode(
            templateStrings: expressionList(templateStringList),
            templateExpressions: expressionList(templateExpressionList)
        )
        return make(location, .templateLiteral, .templateLiteral(literal))
    }

    mutating func createTaggedTemplate(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ base: Node,
        _ templateLiteral: Node,
        _ start: JSC.JSTextPosition,
        _ divot: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition
    ) -> Node {
        let node = TaggedTemplateNode(
            exceptionData: Self.exceptionData(divot: divot, divotStart: start, divotEnd: end),
            tag: expression(base),
            templateLiteral: expression(templateLiteral)
        )
        var expression = ExpressionNode(location, .taggedTemplate(node))
        expression.endOffset = end.offset
        return .expression(arena.make(.taggedTemplate, expression))
    }

    private func expressionList(_ node: Node) -> ExpressionListID {
        guard case .expressionList(let id) = node else {
            preconditionFailure("the parser passes a template list here")
        }
        return id
    }

    private func elementList(_ node: Node) -> ElementID {
        guard case .element(let id) = node else {
            preconditionFailure("the parser passes an element list here")
        }
        return id
    }
}

// MARK: Accessors, calls and new

extension ASTBuilder {
    mutating func createBracketAccess(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ base: Node,
        _ property: Node,
        _ propertyHasAssignments: Bool,
        _ start: JSC.JSTextPosition,
        _ divot: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition
    ) -> Node {
        let baseID = expression(base)
        if baseID.kind(in: arena.expressions).isSuperNode {
            usesSuperProperty()
        }
        let node = BracketAccessorNode(
            exceptionData: Self.exceptionData(divot: divot, divotStart: start, divotEnd: end),
            base: baseID,
            subscript: expression(property),
            subscriptHasAssignments: propertyHasAssignments
        )
        return make(location, .bracketAccessor, .bracketAccessor(node))
    }

    mutating func createDotAccess(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ base: Node,
        _ property: JSC.JSParseIdentifier,
        _ type: JSC.DotType,
        _ start: JSC.JSTextPosition,
        _ divot: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition
    ) -> Node {
        let baseID = expression(base)
        if baseID.kind(in: arena.expressions).isSuperNode {
            usesSuperProperty()
        }
        let node = DotAccessorNode(
            exceptionData: Self.exceptionData(divot: divot, divotStart: start, divotEnd: end),
            base: baseID,
            identifier: property,
            type: DotType(type)
        )
        return make(location, .dotAccessor, .dotAccessor(node))
    }

    mutating func createSpreadExpression(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ expression: Node,
        _ start: JSC.JSTextPosition,
        _ divot: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition
    ) -> Node {
        make(
            location,
            .spread,
            .spread(
                SpreadExpressionNode(
                    exceptionData: Self.exceptionData(divot: divot, divotStart: start, divotEnd: end),
                    expression: self.expression(expression)
                )
            )
        )
    }

    mutating func createObjectSpreadExpression(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ expression: Node,
        _ start: JSC.JSTextPosition,
        _ divot: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition
    ) -> Node {
        make(
            location,
            .objectSpread,
            .objectSpread(
                SpreadExpressionNode(
                    exceptionData: Self.exceptionData(divot: divot, divotStart: start, divotEnd: end),
                    expression: self.expression(expression)
                )
            )
        )
    }

    mutating func createNewExpr(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ expr: Node,
        _ arguments: Node,
        _ start: JSC.JSTextPosition,
        _ divot: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition
    ) -> Node {
        make(
            location,
            .new,
            .new(
                NewExprNode(
                    exceptionData: Self.exceptionData(divot: divot, divotStart: start, divotEnd: end),
                    expr: expression(expr),
                    args: self.arguments(arguments)
                )
            )
        )
    }

    mutating func createNewExpr(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ expr: Node,
        _ start: JSC.JSTextPosition,
        _ divot: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition
    ) -> Node {
        make(
            location,
            .new,
            .new(NewExprNode(exceptionData: Self.exceptionData(divot: divot, divotStart: start, divotEnd: end), expr: expression(expr)))
        )
    }

    mutating func createOptionalChain(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ base: Node,
        _ expr: Node,
        _ isOutermost: Bool
    ) -> Node {
        if let base = base.expression {
            arena.modify(base) { $0.setIsOptionalChainBase() }
        }
        return make(location, .optionalChain, .optionalChain(OptionalChainNode(expr: expression(expr), isOutermost: isOutermost)))
    }

    mutating func createConditionalExpr(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ condition: Node,
        _ lhs: Node,
        _ rhs: Node
    ) -> Node {
        make(
            location,
            .conditional,
            .conditional(ConditionalNode(logical: expression(condition), expr1: expression(lhs), expr2: expression(rhs)))
        )
    }

    mutating func createArguments(_ facade: inout JSC.JSParseFacade) -> Node {
        .arguments(ArgumentsNode())
    }

    mutating func createArguments(_ facade: inout JSC.JSParseFacade, _ args: Node, _ hasAssignments: Bool) -> Node {
        .arguments(ArgumentsNode(listNode: expression(args), hasAssignments: hasAssignments))
    }

    mutating func createArgumentsList(_ facade: inout JSC.JSParseFacade, _ location: JSC.JSTokenLocation, _ arg: Node) -> Node {
        .expression(arena.makeArgumentList(location, expression(arg)))
    }

    mutating func createArgumentsList(_ facade: inout JSC.JSParseFacade, _ location: JSC.JSTokenLocation, _ args: Node, _ arg: Node) -> Node
    {
        .expression(arena.makeArgumentList(location, expression(arg), after: expression(args)))
    }

    private func arguments(_ node: Node) -> ArgumentsNode {
        guard case .arguments(let arguments) = node else {
            preconditionFailure("the parser passes the arguments of a call here")
        }
        return arguments
    }

    private func argumentList(_ id: ExprID) -> ArgumentListNode {
        guard case .argumentList(let list) = arena[id].kind else {
            preconditionFailure("an argument list holds arguments")
        }
        return list
    }

    mutating func makeStaticBlockFunctionCallNode(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ function: Node,
        _ divot: JSC.JSTextPosition,
        _ divotStart: JSC.JSTextPosition,
        _ divotEnd: JSC.JSTextPosition
    ) -> Node {
        let node = StaticBlockFunctionCallNode(
            exceptionData: Self.exceptionData(divot: divot, divotStart: divotStart, divotEnd: divotEnd),
            expr: expression(function)
        )
        return make(location, .staticBlockFunctionCall, .staticBlockFunctionCall(node))
    }

    mutating func makeFunctionCallNode(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ function: Node,
        _ previousBaseWasSuper: Bool,
        _ args: Node,
        _ divotStart: JSC.JSTextPosition,
        _ divot: JSC.JSTextPosition,
        _ divotEnd: JSC.JSTextPosition,
        _ callOrApplyChildDepth: UInt16,
        _ isOptionalCall: Bool
    ) -> Node {
        let call = FunctionCall(
            arguments: arguments(args),
            divot: divot,
            divotStart: divotStart,
            divotEnd: divotEnd,
            callOrApplyChildDepth: callOrApplyChildDepth,
            isOptionalCall: isOptionalCall
        )
        return .expression(makeFunctionCallNode(&facade, location, expression(function), previousBaseWasSuper, call))
    }

    /// What every kind of call node takes from the call.
    private struct FunctionCall {
        var arguments: ArgumentsNode
        var divot: JSC.JSTextPosition
        var divotStart: JSC.JSTextPosition
        var divotEnd: JSC.JSTextPosition
        var callOrApplyChildDepth: UInt16
        var isOptionalCall: Bool

        var exceptionData: ThrowableExpressionData { ASTBuilder.exceptionData(divot: divot, divotStart: divotStart, divotEnd: divotEnd) }
    }

    private mutating func makeFunctionCallNode(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ function: ExprID,
        _ previousBaseWasSuper: Bool,
        _ call: FunctionCall
    ) -> ExprID {
        let functionNode = arena[function]
        if functionNode.isSuperNode {
            usesSuperCall()
        }

        if case .bytecodeIntrinsic(let intrinsic) = functionNode.kind {
            assert(!call.isOptionalCall)
            if intrinsic.type == .constant && intrinsic.entry.type() == .Emitter {
                let node = BytecodeIntrinsicNode(
                    exceptionData: call.exceptionData,
                    entry: intrinsic.entry,
                    identifier: intrinsic.identifier,
                    args: call.arguments,
                    type: .function
                )
                return arena.make(.bytecodeIntrinsic, ExpressionNode(location, .bytecodeIntrinsic(node)))
            }
        }

        if call.isOptionalCall, case .optionalChain(let optionalChain) = functionNode.kind,
            optionalChain.expr.kind(in: arena.expressions).isLocation
        {
            assert(!optionalChain.expr.kind(in: arena.expressions).isResolveNode)
            // We must take care to preserve our `this` value in cases like `a?.b?.()`.
            return makeFunctionCallNode(&facade, location, optionalChain.expr, previousBaseWasSuper, call)
        }

        switch functionNode.kind {
        case .resolve(let resolve):
            if isWellKnown(&facade, resolve.identifier, .eval) && !call.isOptionalCall {
                usesEval()
                return arena.make(
                    .evalFunctionCall,
                    ExpressionNode(
                        location,
                        .evalFunctionCall(EvalFunctionCallNode(exceptionData: call.exceptionData, args: call.arguments))
                    )
                )
            }
            let node = FunctionCallResolveNode(
                exceptionData: call.exceptionData,
                identifier: resolve.identifier,
                args: call.arguments,
                isOptionalCall: call.isOptionalCall
            )
            return arena.make(.functionCallResolve, ExpressionNode(location, .functionCallResolve(node)))
        case .bracketAccessor(let bracket):
            var exceptionData = ThrowableSubExpressionData(divot: call.divot, divotStart: call.divotStart, divotEnd: call.divotEnd)
            exceptionData.setSubexpressionInfo(bracket.exceptionData.divot, bracket.exceptionData.divotEnd.offset)
            let node = FunctionCallBracketNode(
                exceptionData: exceptionData,
                base: bracket.base,
                subscript: bracket.subscript,
                args: call.arguments,
                subscriptHasAssignments: bracket.subscriptHasAssignments,
                isOptionalCall: call.isOptionalCall
            )
            return arena.make(.functionCallBracket, ExpressionNode(location, .functionCallBracket(node)))
        case .dotAccessor(let dot):
            let (exprKind, kind) = makeFunctionCallDotNode(&facade, dot, previousBaseWasSuper, call)
            return arena.make(exprKind, ExpressionNode(location, kind))
        default:
            assert(!functionNode.isLocation)
            let node = FunctionCallValueNode(
                exceptionData: call.exceptionData,
                expr: function,
                args: call.arguments,
                isOptionalCall: call.isOptionalCall
            )
            return arena.make(.functionCallValue, ExpressionNode(location, .functionCallValue(node)))
        }
    }

    private mutating func makeFunctionCallDotNode(
        _ facade: inout JSC.JSParseFacade,
        _ dot: DotAccessorNode,
        _ previousBaseWasSuper: Bool,
        _ call: FunctionCall
    ) -> (ExprKind, ExpressionNode.Kind) {
        var exceptionData = ThrowableSubExpressionData(divot: call.divot, divotStart: call.divotStart, divotEnd: call.divotEnd)
        exceptionData.setSubexpressionInfo(dot.exceptionData.divot, dot.exceptionData.divotEnd.offset)
        let node = FunctionCallDotNode(
            exceptionData: exceptionData,
            base: dot.base,
            identifier: dot.identifier,
            type: dot.type,
            args: call.arguments,
            isOptionalCall: call.isOptionalCall
        )
        let distance = call.callOrApplyChildDepth
        let baseResolve: JSC.JSParseIdentifier? =
            if case .resolve(let resolve) = arena[dot.base].kind { resolve.identifier } else { nil }
        let baseIsReflect = baseResolve.map { isWellKnown(&facade, $0, .Reflect) } ?? false

        if !previousBaseWasSuper
            && (isWellKnown(&facade, dot.identifier, .callPublicName) || isWellKnown(&facade, dot.identifier, .callPrivateName))
        {
            return (.callFunctionCallDot, .callFunctionCallDot(node, distanceToInnermostCallOrApply: distance))
        }
        if !previousBaseWasSuper
            && (isWellKnown(&facade, dot.identifier, .applyPublicName) || isWellKnown(&facade, dot.identifier, .applyPrivateName))
        {
            // FIXME: This check is only needed because we haven't taught the bytecode generator to inline
            // Reflect.apply yet. See https://bugs.webkit.org/show_bug.cgi?id=190668.
            if !baseIsReflect {
                return (.applyFunctionCallDot, .applyFunctionCallDot(node, distanceToInnermostCallOrApply: distance))
            }
            return (.functionCallDot, .functionCallDot(node))
        }
        let firstArgument = call.arguments.listNode.map { argumentList($0) }
        if !previousBaseWasSuper
            && isWellKnown(&facade, dot.identifier, .hasOwnProperty)
            && firstArgument.map({ $0.expr.kind(in: arena.expressions).isResolveNode && $0.next == nil }) ?? false
            && (baseResolve != nil || dot.base.kind(in: arena.expressions).isThisNode)
        {
            // We match the AST pattern:
            // <resolveNode|thisNode>.hasOwnProperty(<resolveNode>)
            // i.e:
            // o.hasOwnProperty(p)
            return (.hasOwnPropertyFunctionCallDot, .hasOwnPropertyFunctionCallDot(node))
        }
        if isWellKnown(&facade, dot.identifier, .construct) && baseIsReflect && firstArgument?.next != nil {
            return (.reflectConstructFunctionCallDot, .reflectConstructFunctionCallDot(node))
        }
        return (.functionCallDot, .functionCallDot(node))
    }
}

// MARK: Binary expressions

extension ASTBuilder {
    mutating func appendBinaryExpressionInfo(
        _ facade: inout JSC.JSParseFacade,
        _ operandStackDepth: inout Int32,
        _ current: Node,
        _ exprStart: JSC.JSTextPosition,
        _ lhs: JSC.JSTextPosition,
        _ rhs: JSC.JSTextPosition,
        _ hasAssignments: Bool
    ) {
        operandStackDepth += 1
        scratch.binaryOperandStack.append(
            BinaryOperand(
                expression: expression(current),
                info: BinaryOpInfo(start: exprStart, divot: lhs, end: rhs, hasAssignment: hasAssignments)
            )
        )
    }

    // Logic to handle datastructures used during parsing of binary expressions
    mutating func operatorStackPop(_ facade: inout JSC.JSParseFacade, _ operatorStackDepth: inout Int32) {
        operatorStackDepth -= 1
        scratch.binaryOperatorStack.removeLast()
    }

    mutating func operatorStackShouldReduce(_ facade: inout JSC.JSParseFacade, _ precedence: Int32) -> Bool {
        // If the current precedence of the operator stack is the same to the one of the given operator,
        // it depends on the associative whether we reduce the stack.
        // If the operator is right associative, we should not reduce the stack right now.
        let last = scratch.binaryOperatorStack[scratch.binaryOperatorStack.count - 1]
        if precedence == last.precedence {
            return JSC.JSTokenType.RawValue(truncatingIfNeeded: last.token) & JSC.RightAssociativeBinaryOpTokenFlag.rawValue == 0
        }
        return precedence < last.precedence
    }

    mutating func getFromOperandStack(_ facade: inout JSC.JSParseFacade, _ i: Int32) -> BinaryOperand {
        scratch.binaryOperandStack[scratch.binaryOperandStack.count + Int(i)]
    }

    mutating func shrinkOperandStackBy(_ facade: inout JSC.JSParseFacade, _ operandStackDepth: inout Int32, _ amount: Int32) {
        operandStackDepth -= amount
        assert(operandStackDepth >= 0)
        precondition(amount >= 0 && Int(amount) <= scratch.binaryOperandStack.count)
        scratch.binaryOperandStack.removeLast(Int(amount))
    }

    mutating func appendBinaryOperation(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ operandStackDepth: inout Int32,
        _ operatorStackDepth: inout Int32,
        _ lhs: BinaryOperand,
        _ rhs: BinaryOperand
    ) {
        operandStackDepth += 1
        let token = scratch.binaryOperatorStack[scratch.binaryOperatorStack.count - 1].token
        let node = makeBinaryNode(&facade, location, token, lhs, rhs)
        scratch.binaryOperandStack.append(
            BinaryOperand(expression: expression(node), info: BinaryOpInfo(lhs.info, rhs.info))
        )
    }

    mutating func operatorStackAppend(
        _ facade: inout JSC.JSParseFacade,
        _ operatorStackDepth: inout Int32,
        _ op: Int32,
        _ precedence: Int32
    ) {
        operatorStackDepth += 1
        scratch.binaryOperatorStack.append(BinaryOperator(token: op, precedence: precedence))
    }

    mutating func popOperandStack(_ facade: inout JSC.JSParseFacade, _ depth: inout Int32) -> Node {
        .expression(scratch.binaryOperandStack.removeLast().expression)
    }

    mutating func appendUnaryToken(
        _ facade: inout JSC.JSParseFacade,
        _ tokenStackDepth: inout Int32,
        _ type: Int32,
        _ start: JSC.JSTextPosition
    ) {
        tokenStackDepth += 1
        scratch.unaryTokenStack.append(UnaryToken(type: type, start: start))
    }

    mutating func unaryTokenStackLastType(_ facade: inout JSC.JSParseFacade, _ depth: inout Int32) -> Int32 {
        scratch.unaryTokenStack[scratch.unaryTokenStack.count - 1].type
    }

    mutating func unaryTokenStackLastStart(_ facade: inout JSC.JSParseFacade, _ depth: inout Int32) -> JSC.JSTextPosition {
        scratch.unaryTokenStack[scratch.unaryTokenStack.count - 1].start
    }

    mutating func unaryTokenStackRemoveLast(_ facade: inout JSC.JSParseFacade, _ tokenStackDepth: inout Int32) {
        tokenStackDepth -= 1
        scratch.unaryTokenStack.removeLast()
    }

    mutating func unaryTokenStackDepth(_ facade: inout JSC.JSParseFacade) -> Int32 {
        Int32(scratch.unaryTokenStack.count)
    }

    mutating func setUnaryTokenStackDepth(_ facade: inout JSC.JSParseFacade, _ oldDepth: Int32) {
        scratch.unaryTokenStack.removeLast(scratch.unaryTokenStack.count - Int(oldDepth))
    }

    mutating func createCommaExpr(_ facade: inout JSC.JSParseFacade, _ location: JSC.JSTokenLocation, _ node: Node) -> Node {
        make(location, .comma, .comma(CommaNode(expr: expression(node))))
    }

    mutating func appendToCommaExpr(_ facade: inout JSC.JSParseFacade, _ location: JSC.JSTokenLocation, _ tail: Node, _ next: Node) -> Node
    {
        let tailID = expression(tail)
        let newTail = arena.make(.comma, ExpressionNode(location, .comma(CommaNode(expr: expression(next)))))
        arena.modify(tailID) { node in
            guard case .comma(var comma) = node.kind else {
                preconditionFailure("a comma expression continues only a comma expression")
            }
            comma.setNext(newTail)
            node.kind = .comma(comma)
        }
        return .expression(newTail)
    }
}

// MARK: Assignment

extension ASTBuilder {
    mutating func assignmentStackAppend(
        _ facade: inout JSC.JSParseFacade,
        _ assignmentStackDepth: inout Int32,
        _ node: Node,
        _ start: JSC.JSTextPosition,
        _ divot: JSC.JSTextPosition,
        _ assignmentCount: Int32,
        _ op: JSC.Operator
    ) {
        assignmentStackDepth += 1
        scratch.assignmentInfoStack.append(
            AssignmentInfo(node: expression(node), start: start, divot: divot, initAssignments: assignmentCount, operator: Operator(op))
        )
    }

    mutating func createAssignment(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ assignmentStackDepth: inout Int32,
        _ rhs: Node,
        _ initialAssignmentCount: Int32,
        _ currentAssignmentCount: Int32,
        _ lastTokenEnd: JSC.JSTextPosition
    ) -> Node {
        let info = scratch.assignmentInfoStack[scratch.assignmentInfoStack.count - 1]
        checkArgumentsLengthModification(&facade, info.node)
        let result = makeAssignNode(
            &facade,
            location,
            info.node,
            info.operator,
            expression(rhs),
            leftHasAssignments: info.initAssignments != initialAssignmentCount,
            rightHasAssignments: info.initAssignments != currentAssignmentCount,
            start: info.start,
            divot: JSC.JSTextPosition(info.divot.offset + 1),
            end: lastTokenEnd
        )
        scratch.assignmentInfoStack.removeLast()
        assignmentStackDepth -= 1
        return .expression(result)
    }

    private mutating func makeAssignNode(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ loc: ExprID,
        _ op: Operator,
        _ expr: ExprID,
        leftHasAssignments: Bool,
        rightHasAssignments: Bool,
        start: JSC.JSTextPosition,
        divot: JSC.JSTextPosition,
        end: JSC.JSTextPosition
    ) -> ExprID {
        let locNode = arena[loc]
        let isShortCircuit = op == .coalesceEq || op == .orEq || op == .andEq
        let exprKind: ExprKind
        let kind: ExpressionNode.Kind
        switch locNode.kind {
        case .resolve(let resolve):
            if (op == .equal || isShortCircuit) && !locNode.isParenthesized {
                inferName(&facade, resolve.identifier, for: expr)
            }
            if op == .equal {
                let node = AssignResolveNode(
                    exceptionData: Self.exceptionData(divot: divot, divotStart: start, divotEnd: end),
                    identifier: resolve.identifier,
                    right: expr,
                    assignmentContext: .assignmentExpression
                )
                exprKind = .assignResolve
                kind = .assignResolve(node)
            } else {
                let node = ReadModifyResolveNode(
                    exceptionData: Self.exceptionData(divot: divot, divotStart: start, divotEnd: end),
                    identifier: resolve.identifier,
                    right: expr,
                    operator: op,
                    rightHasAssignments: rightHasAssignments
                )
                exprKind = isShortCircuit ? .shortCircuitReadModifyResolve : .readModifyResolve
                kind = isShortCircuit ? .shortCircuitReadModifyResolve(node) : .readModifyResolve(node)
            }
        case .bracketAccessor(let bracket):
            if op == .equal {
                let node = AssignBracketNode(
                    exceptionData: Self.exceptionData(divot: bracket.exceptionData.divot, divotStart: start, divotEnd: end),
                    base: bracket.base,
                    subscript: bracket.subscript,
                    right: expr,
                    subscriptHasAssignments: leftHasAssignments,
                    rightHasAssignments: rightHasAssignments
                )
                exprKind = .assignBracket
                kind = .assignBracket(node)
            } else {
                let node = ReadModifyBracketNode(
                    exceptionData: subexpressionData(divot, start, end, of: bracket.exceptionData),
                    base: bracket.base,
                    subscript: bracket.subscript,
                    right: expr,
                    operator: op,
                    subscriptHasAssignments: leftHasAssignments,
                    rightHasAssignments: rightHasAssignments
                )
                exprKind = isShortCircuit ? .shortCircuitReadModifyBracket : .readModifyBracket
                kind = isShortCircuit ? .shortCircuitReadModifyBracket(node) : .readModifyBracket(node)
            }
        case .dotAccessor(let dot):
            if op == .equal {
                let node = AssignDotNode(
                    exceptionData: Self.exceptionData(divot: dot.exceptionData.divot, divotStart: start, divotEnd: end),
                    base: dot.base,
                    identifier: dot.identifier,
                    type: dot.type,
                    right: expr,
                    rightHasAssignments: rightHasAssignments
                )
                exprKind = .assignDot
                kind = .assignDot(node)
            } else {
                let node = ReadModifyDotNode(
                    exceptionData: subexpressionData(divot, start, end, of: dot.exceptionData),
                    base: dot.base,
                    identifier: dot.identifier,
                    type: dot.type,
                    right: expr,
                    operator: op,
                    rightHasAssignments: rightHasAssignments
                )
                exprKind = isShortCircuit ? .shortCircuitReadModifyDot : .readModifyDot
                kind = isShortCircuit ? .shortCircuitReadModifyDot(node) : .readModifyDot(node)
            }
        default:
            assert(locNode.isFunctionCall)
            exprKind = .assignError
            kind = .assignError(
                AssignErrorNode(exceptionData: Self.exceptionData(divot: divot, divotStart: start, divotEnd: end), left: loc)
            )
        }
        return arena.make(exprKind, ExpressionNode(location, kind))
    }

    /// The exception data of a read-modify-write of an accessor, whose subexpression is the accessor's.
    private func subexpressionData(
        _ divot: JSC.JSTextPosition,
        _ start: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition,
        of accessor: ThrowableExpressionData
    ) -> ThrowableSubExpressionData {
        var data = ThrowableSubExpressionData(divot: divot, divotStart: start, divotEnd: end)
        data.setSubexpressionInfo(accessor.divot, accessor.divotEnd.offset)
        return data
    }

    mutating func createAssignResolve(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ ident: JSC.JSParseIdentifier,
        _ rhs: Node,
        _ start: JSC.JSTextPosition,
        _ divot: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition,
        _ assignmentContext: JSC.AssignmentContext
    ) -> Node {
        let right = expression(rhs)
        inferName(&facade, ident, for: right)
        let context = AssignmentContext(assignmentContext)
        if context == .awaitUsingDeclarationStatement {
            usesAwait()
        }
        let node = AssignResolveNode(
            exceptionData: Self.exceptionData(divot: divot, divotStart: start, divotEnd: end),
            identifier: ident,
            right: right,
            assignmentContext: context
        )
        return make(location, .assignResolve, .assignResolve(node))
    }

    mutating func createDestructuringAssignment(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ pattern: Node,
        _ initializer: Node
    ) -> Node {
        guard case .pattern(let bindings) = pattern else {
            preconditionFailure("a destructuring assignment binds a pattern")
        }
        return make(
            location,
            .destructuringAssignment,
            .destructuringAssignment(DestructuringAssignmentNode(bindings: bindings, initializer: expression(initializer)))
        )
    }

    mutating func createEmptyVarExpression(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ identifier: JSC.JSParseIdentifier
    ) -> Node {
        make(location, .emptyVar, .emptyVar(identifier))
    }

    mutating func createEmptyLetExpression(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ identifier: JSC.JSParseIdentifier
    ) -> Node {
        make(location, .emptyLet, .emptyLet(identifier))
    }

    mutating func isLocation(_ facade: inout JSC.JSParseFacade, _ node: Node) -> Bool { expressionKind(node).isLocation }
    mutating func isAssignmentLocation(_ facade: inout JSC.JSParseFacade, _ node: Node) -> Bool {
        expressionKind(node).isAssignmentLocation
    }
    mutating func isPrivateLocation(_ facade: inout JSC.JSParseFacade, _ node: Node) -> Bool {
        // An optional chain is a private location when its expression is (OptionalChainNode::isPrivateLocation).
        var expression = expressionNode(node)
        while case .optionalChain(let chain) = expression.kind {
            expression = arena[chain.expr]
        }
        return expression.isPrivateLocation
    }
    mutating func isObjectOrArrayLiteral(_ facade: inout JSC.JSParseFacade, _ node: Node) -> Bool {
        let expression = expressionNode(node)
        return expression.isObjectLiteral || expression.isArrayLiteral
    }
    mutating func isFunctionCall(_ facade: inout JSC.JSParseFacade, _ node: Node) -> Bool { expressionNode(node).isFunctionCall }
    mutating func isResolve(_ facade: inout JSC.JSParseFacade, _ expr: Node) -> Bool { expressionKind(expr).isResolveNode }
}

// MARK: Generators and async functions

extension ASTBuilder {
    mutating func createYield(_ facade: inout JSC.JSParseFacade, _ location: JSC.JSTokenLocation) -> Node {
        make(location, .yield, .yield(YieldExprNode(argument: nil, delegate: false)))
    }

    mutating func createYield(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ argument: Node,
        _ delegate: Bool,
        _ start: JSC.JSTextPosition,
        _ divot: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition
    ) -> Node {
        make(
            location,
            .yield,
            .yield(
                YieldExprNode(
                    exceptionData: Self.exceptionData(divot: divot, divotStart: start, divotEnd: end),
                    argument: argument.expression,
                    delegate: delegate
                )
            )
        )
    }

    mutating func createAwait(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ argument: Node,
        _ start: JSC.JSTextPosition,
        _ divot: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition
    ) -> Node {
        usesAwait()
        return make(
            location,
            .await,
            .await(
                AwaitExprNode(
                    exceptionData: Self.exceptionData(divot: divot, divotStart: start, divotEnd: end),
                    argument: expression(argument)
                )
            )
        )
    }
}

// MARK: Object literals and properties

extension ASTBuilder {
    mutating func createGetterOrSetterProperty(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ type: JSC.PropertyNode.`Type`,
        _ name: JSC.JSParseIdentifier,
        _ functionInfo: FunctionInfo<Self>,
        _ tag: JSC.ClassElementTag
    ) -> Property {
        assert(!name.isNull)
        let metadata = functionMetadata(functionInfo.body)
        facade.setFunctionMetadataEcmaName(metadata.index, name)
        let method = makeAccessorMethod(&facade, location, functionInfo)
        return makeProperty(
            PropertyNode(
                name: name,
                assign: method,
                type: PropertyNode.PropertyType(type),
                superBinding: .Needed,
                classElementTag: ClassElementTag(tag)
            )
        )
    }

    mutating func createGetterOrSetterProperty(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ type: JSC.PropertyNode.`Type`,
        _ name: Node,
        _ functionInfo: FunctionInfo<Self>,
        _ tag: JSC.ClassElementTag
    ) -> Property {
        let method = makeAccessorMethod(&facade, location, functionInfo)
        let property = PropertyNode(
            expressionName: expression(name),
            assign: method,
            type: PropertyNode.PropertyType(type),
            superBinding: .Needed,
            classElementTag: ClassElementTag(tag)
        )
        return makeProperty(property)
    }

    mutating func createGetterOrSetterProperty(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ type: JSC.PropertyNode.`Type`,
        _ name: Double,
        _ functionInfo: FunctionInfo<Self>,
        _ tag: JSC.ClassElementTag
    ) -> Property {
        let metadata = functionMetadata(functionInfo.body)
        let identifier = facade.makeNumericIdentifier(name)
        facade.setFunctionMetadataEcmaName(metadata.index, identifier)
        let method = makeAccessorMethod(&facade, location, functionInfo)
        return makeProperty(
            PropertyNode(
                name: identifier,
                assign: method,
                type: PropertyNode.PropertyType(type),
                superBinding: .Needed,
                classElementTag: ClassElementTag(tag)
            )
        )
    }

    /// The method of a getter or a setter, which is anonymous: its property names it.
    private mutating func makeAccessorMethod(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ functionInfo: FunctionInfo<Self>
    ) -> ExprID {
        let metadata = functionMetadata(functionInfo.body)
        let nullIdentifier = facade.wellKnownIdentifier(.nullIdentifier)
        facade.finishParsingFunctionMetadata(
            metadata.index,
            functionInfo.startOffset,
            functionInfo.endOffset,
            nullIdentifier,
            .MethodDefinition,
            Int32(bitPattern: location.startOffset)
        )
        return arena.make(.methodDefinition, ExpressionNode(location, .methodDefinition(BaseFuncExprNode(metadata: metadata))))
    }

    private mutating func makeProperty(_ property: PropertyNode) -> Property {
        .property(arena.make(property))
    }

    mutating func createProperty(
        _ facade: inout JSC.JSParseFacade,
        _ propertyName: JSC.JSParseIdentifier,
        _ type: JSC.PropertyNode.`Type`,
        _ superBinding: JSC.SuperBinding,
        _ tag: JSC.ClassElementTag
    ) -> Property {
        makeProperty(
            PropertyNode(
                name: propertyName,
                type: PropertyNode.PropertyType(type),
                superBinding: superBinding,
                classElementTag: ClassElementTag(tag)
            )
        )
    }

    mutating func createProperty(
        _ facade: inout JSC.JSParseFacade,
        _ propertyName: JSC.JSParseIdentifier,
        _ node: Node,
        _ type: JSC.PropertyNode.`Type`,
        _ superBinding: JSC.SuperBinding,
        _ inferName: JSC.InferName,
        _ tag: JSC.ClassElementTag
    ) -> Property {
        let assign = optionalExpression(node)
        if inferName == .Allowed, let assign {
            self.inferName(&facade, propertyName, for: assign)
        }
        let property = PropertyNode(
            name: propertyName,
            assign: assign,
            type: PropertyNode.PropertyType(type),
            superBinding: superBinding,
            classElementTag: ClassElementTag(tag)
        )
        return makeProperty(property)
    }

    mutating func createProperty(
        _ facade: inout JSC.JSParseFacade,
        _ node: Node,
        _ type: JSC.PropertyNode.`Type`,
        _ superBinding: JSC.SuperBinding,
        _ tag: JSC.ClassElementTag
    ) -> Property {
        makeProperty(
            PropertyNode(
                assign: expression(node),
                type: PropertyNode.PropertyType(type),
                superBinding: superBinding,
                classElementTag: ClassElementTag(tag)
            )
        )
    }

    mutating func createProperty(
        _ facade: inout JSC.JSParseFacade,
        _ propertyName: Double,
        _ node: Node,
        _ type: JSC.PropertyNode.`Type`,
        _ superBinding: JSC.SuperBinding,
        _ tag: JSC.ClassElementTag
    ) -> Property {
        let property = PropertyNode(
            name: facade.makeNumericIdentifier(propertyName),
            assign: expression(node),
            type: PropertyNode.PropertyType(type),
            superBinding: superBinding,
            classElementTag: ClassElementTag(tag)
        )
        return makeProperty(property)
    }

    mutating func createProperty(
        _ facade: inout JSC.JSParseFacade,
        _ propertyName: Node,
        _ node: Node,
        _ type: JSC.PropertyNode.`Type`,
        _ superBinding: JSC.SuperBinding,
        _ tag: JSC.ClassElementTag
    ) -> Property {
        let property = PropertyNode(
            expressionName: expression(propertyName),
            assign: expression(node),
            type: PropertyNode.PropertyType(type),
            superBinding: superBinding,
            classElementTag: ClassElementTag(tag)
        )
        return makeProperty(property)
    }

    mutating func createProperty(
        _ facade: inout JSC.JSParseFacade,
        _ identifier: JSC.JSParseIdentifier,
        _ propertyName: Node,
        _ node: Node,
        _ type: JSC.PropertyNode.`Type`,
        _ superBinding: JSC.SuperBinding,
        _ tag: JSC.ClassElementTag
    ) -> Property {
        let property = PropertyNode(
            name: identifier,
            expressionName: expression(propertyName),
            assign: optionalExpression(node),
            type: PropertyNode.PropertyType(type),
            superBinding: superBinding,
            classElementTag: ClassElementTag(tag)
        )
        return makeProperty(property)
    }

    mutating func createPropertyList(_ facade: inout JSC.JSParseFacade, _ location: JSC.JSTokenLocation, _ property: Property) -> Node {
        .expression(arena.makePropertyList(location, classElement(property)))
    }

    mutating func createPropertyList(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ property: Property,
        _ tail: Node
    ) -> Node {
        .expression(arena.makePropertyList(location, classElement(property), after: expression(tail)))
    }

    mutating func isUnderscoreProtoSetter(_ facade: inout JSC.JSParseFacade, _ property: Property) -> Bool {
        let underscoreProtoKey = facade.wellKnownKey(.underscoreProto)
        return arena[classElement(property)]
            .isUnderscoreProtoSetter(underscoreProtoKey: underscoreProtoKey, identifierKey: { facade.identifierKey($0) })
    }

    private func classElement(_ property: Property) -> ClassElementID {
        guard case .property(let id) = property else {
            preconditionFailure("the parser passes a property here")
        }
        return id
    }

    mutating func createElementList(_ facade: inout JSC.JSParseFacade, _ elisions: Int32, _ expr: Node) -> Node {
        .element(arena.makeElement(elision: elisions, value: expression(expr)))
    }

    mutating func createElementList(_ facade: inout JSC.JSParseFacade, _ elems: Node, _ elisions: Int32, _ expr: Node) -> Node {
        .element(arena.makeElement(elision: elisions, value: expression(expr), after: elementList(elems)))
    }

    /// The elements of an array literal made from an argument list.
    mutating func createElementList(_ facade: inout JSC.JSParseFacade, _ elems: Node) -> Node {
        var arguments = argumentList(expression(elems))
        let head = arena.makeElement(elision: 0, value: arguments.expr)
        var tail = head
        while let next = arguments.next {
            arguments = argumentList(next)
            tail = arena.makeElement(elision: 0, value: arguments.expr, after: tail)
        }
        return .element(head)
    }
}

// MARK: Functions and classes

extension ASTBuilder {
    /// A function expression's node: `finishParsing` gives its metadata its source and its name.
    private mutating func makeFunctionExpression(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ functionInfo: FunctionInfo<Self>,
        endOffset: UInt32,
        mode: JSC.FunctionMode,
        kind exprKind: ExprKind,
        _ kind: (BaseFuncExprNode) -> ExpressionNode.Kind
    ) -> ExprID {
        let metadata = functionMetadata(functionInfo.body)
        facade.finishParsingFunctionMetadata(
            metadata.index,
            functionInfo.startOffset,
            endOffset,
            functionInfo.name,
            mode,
            Int32(bitPattern: location.startOffset)
        )
        return arena.make(exprKind, ExpressionNode(location, kind(BaseFuncExprNode(metadata: metadata))))
    }

    /// The end of an arrow function's source, which leaves out the token after an expression body.
    private func arrowFunctionEndOffset(_ facade: inout JSC.JSParseFacade, _ functionInfo: FunctionInfo<Self>) -> UInt32 {
        let isExpressionBody = facade.functionMetadataIsArrowFunctionBodyExpression(functionMetadata(functionInfo.body).index)
        return isExpressionBody ? functionInfo.endOffset &- 1 : functionInfo.endOffset
    }

    mutating func createFunctionExpr(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ functionInfo: FunctionInfo<Self>
    ) -> Node {
        .expression(
            makeFunctionExpression(
                &facade,
                location,
                functionInfo,
                endOffset: functionInfo.endOffset,
                mode: .FunctionExpression,
                kind: .funcExpr
            ) {
                .funcExpr($0)
            }
        )
    }

    mutating func createGeneratorFunctionBody(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ functionInfo: FunctionInfo<Self>,
        _ name: JSC.JSParseIdentifier
    ) -> Node {
        let result = createFunctionExpr(&facade, location, functionInfo)
        if !name.isNull {
            facade.setFunctionMetadataEcmaName(functionMetadata(functionInfo.body).index, name)
        }
        return result
    }

    mutating func createAsyncFunctionBody(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ functionInfo: FunctionInfo<Self>,
        _ parseMode: JSC.SourceParseMode,
        _ name: JSC.JSParseIdentifier
    ) -> Node {
        let endOffset = parseMode == .AsyncArrowFunctionBodyMode ? arrowFunctionEndOffset(&facade, functionInfo) : functionInfo.endOffset
        let result = makeFunctionExpression(
            &facade,
            location,
            functionInfo,
            endOffset: endOffset,
            mode: .FunctionExpression,
            kind: .funcExpr
        ) {
            .funcExpr($0)
        }
        if !name.isNull {
            facade.setFunctionMetadataEcmaName(functionMetadata(functionInfo.body).index, name)
        }
        return .expression(result)
    }

    mutating func createMethodDefinition(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ functionInfo: FunctionInfo<Self>
    ) -> Node {
        .expression(
            makeFunctionExpression(
                &facade,
                location,
                functionInfo,
                endOffset: functionInfo.endOffset,
                mode: .MethodDefinition,
                kind: .methodDefinition
            ) {
                .methodDefinition($0)
            }
        )
    }

    mutating func createArrowFunctionExpr(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ functionInfo: FunctionInfo<Self>
    ) -> Node {
        usesArrowFunction()
        let endOffset = arrowFunctionEndOffset(&facade, functionInfo)
        return .expression(
            makeFunctionExpression(
                &facade,
                location,
                functionInfo,
                endOffset: endOffset,
                mode: .FunctionExpression,
                kind: .arrowFuncExpr
            ) { .arrowFuncExpr($0) }
        )
    }

    mutating func createClassExpr(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ classInfo: ClassInfo,
        _ classHeadEnvironment: JSC.JSParseEnvironment,
        _ classEnvironment: JSC.JSParseEnvironment,
        _ constructor: Node,
        _ parentClass: Node,
        _ classElements: Node,
        _ start: JSC.JSTextPosition,
        _ divot: JSC.JSTextPosition,
        _ end: JSC.JSTextPosition
    ) -> Node {
        let headEnvironment = rootEnvironment(&facade, classHeadEnvironment)
        let environment = rootEnvironment(&facade, classEnvironment)
        // An anonymous class expression's name is the well-known null identifier; the tree holds it as the null
        // handle, which is what its readers (ecmaName, the class head scope) test, as C++ tests Identifier::isNull().
        let name =
            classInfo.className.index == facade.wellKnownIdentifier(.nullIdentifier).index
            ? JSC.JSParseIdentifier() : classInfo.className
        let node = arena.makeClassExpr(
            location,
            name: name,
            classSource: SourceRange(startOffset: classInfo.startOffset, endOffset: classInfo.endOffset),
            classHeadEnvironment: headEnvironment,
            classEnvironment: environment,
            constructorExpression: constructor.expression,
            classHeritage: parentClass.expression,
            classElements: classElements.expression
        )
        if case .classExpr(let classNode) = arena[node].kind {
            arena.modify(classNode) { $0.exceptionData.setExceptionSourceCode(divot: divot, divotStart: start, divotEnd: end) }
        }
        return .expression(node)
    }

    mutating func createDefineField(
        _ facade: inout JSC.JSParseFacade,
        _ location: JSC.JSTokenLocation,
        _ ident: JSC.JSParseIdentifier,
        _ initializer: Node,
        _ type: JSC.DefineFieldNode.`Type`
    ) -> Node {
        let fieldType = DefineFieldStatement.FieldType(type)
        if let initializer = initializer.expression, fieldType != .computedName {
            inferName(&facade, ident, for: initializer)
        }
        return .statement(
            arena.makeStatement(
                .defineField(DefineFieldStatement(identifier: ident, assign: initializer.expression, type: fieldType)),
                at: location
            )
        )
    }
}

// MARK: The C++ enumerations

extension Operator {
    init(_ op: JSC.Operator) {
        self =
            switch op {
            case .Equal: .equal
            case .PlusEq: .plusEq
            case .MinusEq: .minusEq
            case .MultEq: .multEq
            case .DivEq: .divEq
            case .PlusPlus: .plusPlus
            case .MinusMinus: .minusMinus
            case .BitAndEq: .bitAndEq
            case .BitXOrEq: .bitXOrEq
            case .BitOrEq: .bitOrEq
            case .ModEq: .modEq
            case .PowEq: .powEq
            case .CoalesceEq: .coalesceEq
            case .OrEq: .orEq
            case .AndEq: .andEq
            case .LShift: .lShift
            case .RShift: .rShift
            case .URShift: .urShift
            @unknown default: preconditionFailure("no such operator")
            }
    }
}

extension DotType {
    init(_ type: JSC.DotType) {
        self = type == .PrivateMember ? .privateMember : .name
    }
}

extension ClassElementTag {
    init(_ tag: JSC.ClassElementTag) {
        self =
            switch tag {
            case .No: .no
            case .Instance: .instance
            case .Static: .static
            case .LastTag: preconditionFailure("LastTag only counts the tags")
            @unknown default: preconditionFailure("no such class element tag")
            }
    }
}

extension AssignmentContext {
    init(_ context: JSC.AssignmentContext) {
        self =
            switch context {
            case .DeclarationStatement: .declarationStatement
            case .ConstDeclarationStatement: .constDeclarationStatement
            case .UsingDeclarationStatement: .usingDeclarationStatement
            case .AwaitUsingDeclarationStatement: .awaitUsingDeclarationStatement
            case .AssignmentExpression: .assignmentExpression
            @unknown default: preconditionFailure("no such assignment context")
            }
    }
}

extension PropertyNode.PropertyType {
    init(_ type: JSC.PropertyNode.`Type`) {
        self.init(rawValue: UInt16(type.rawValue))
    }
}

extension DefineFieldStatement.FieldType {
    init(_ type: JSC.DefineFieldNode.`Type`) {
        self =
            switch type {
            case .Name: .name
            case .PrivateName: .privateName
            case .ComputedName: .computedName
            @unknown default: preconditionFailure("no such field type")
            }
    }
}
