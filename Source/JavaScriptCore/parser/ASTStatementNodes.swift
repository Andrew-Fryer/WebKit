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

// The statement half of the parse's nodes: statements, the lists they hang from and the module declarations. A node
// holds the indices of its children, so a statement list is walked through `next` and no node owns another.

/// A `CaseClauseNode`, which also holds the `ClauseListNode` link that follows it.
typealias CaseClauseID = ASTNodeIndex<CaseClauseNode>

/// The function declarations a scope hoists (`FunctionStack`): a run of `StatementListBuffers.functionStacks`.
///
/// A scope is popped whole, so its stack is stored in one piece.
struct FunctionStackRange: Hashable, Sendable {
    var start: UInt32 = 0
    var count: UInt32 = 0
}

/// A `SourceElements`: the statements of a block, a scope or a case clause, linked through `StatementNode.next`.
struct SourceElements {
    var head: StmtID?
    var tail: StmtID?
}

/// A `StatementNode`.
struct StatementNode {
    var header: NodeHeader
    var next: StmtID?
    var kind: StatementKind

    init(location: JSC.JSTokenLocation, kind: StatementKind) {
        header = NodeHeader(location: location)
        self.kind = kind
    }
}

/// Every `StatementNode` subclass of Nodes.h, module declarations included.
enum StatementKind {
    case empty
    case debugger
    case expression(ExprID)
    case declaration(ExprID)
    case block(BlockStatement)
    case ifElse(IfElseStatement)
    case doWhile(DoWhileStatement)
    case `while`(WhileStatement)
    case `for`(ForStatement)
    case forIn(EnumerationStatement)
    case forOf(EnumerationStatement, isForAwait: Bool)
    case `continue`(JumpStatement)
    case `break`(JumpStatement)
    case `return`(ReturnStatement)
    case with(WithStatement)
    case label(LabelStatement)
    case `throw`(ThrowStatement)
    case `try`(TryStatement)
    case `switch`(SwitchStatement)
    case functionDeclaration(FunctionMetadataHandle)
    case classDeclaration(ExprID)
    case defineField(DefineFieldStatement)
    case importDeclaration(ImportDeclaration)
    case exportAllDeclaration(ExportAllDeclaration)
    case exportDefaultDeclaration(ExportDefaultDeclaration)
    case exportLocalDeclaration(StmtID)
    case exportNamedDeclaration(ExportNamedDeclaration)
}

struct BlockStatement {
    var statements: SourceElementsID?
    var lexicalVariables: VariableEnvironmentHandle
    var functionStack: FunctionStackRange
}

struct IfElseStatement {
    var condition: ExprID
    var ifBlock: StmtID
    var elseBlock: StmtID?
}

struct DoWhileStatement {
    var statement: StmtID
    var condition: ExprID
}

struct WhileStatement {
    var condition: ExprID
    var statement: StmtID
}

struct ForStatement {
    var initializer: ExprID?
    var condition: ExprID?
    var increment: ExprID?
    var statement: StmtID
    var lexicalVariables: VariableEnvironmentHandle
    var initializerContainsClosure: Bool
}

/// An `EnumerationNode`, the part of a for-in and a for-of statement that they share.
struct EnumerationStatement {
    var lexpr: ExprID
    var expr: ExprID
    var statement: StmtID
    var lexicalVariables: VariableEnvironmentHandle
    var exceptionData = ThrowableExpressionData()
}

/// A `ContinueNode` or a `BreakNode`.
struct JumpStatement {
    var identifier: JSC.JSParseIdentifier
    var exceptionData = ThrowableExpressionData()
}

struct ReturnStatement {
    var value: ExprID?
    var exceptionData = ThrowableExpressionData()
}

struct WithStatement {
    var expr: ExprID
    var statement: StmtID
    var divot: JSC.JSTextPosition
    var expressionLength: UInt32
}

struct LabelStatement {
    var name: JSC.JSParseIdentifier
    var statement: StmtID
    var exceptionData = ThrowableExpressionData()
}

struct ThrowStatement {
    var expr: ExprID
    var exceptionData = ThrowableExpressionData()
}

struct TryStatement {
    var tryBlock: StmtID
    var catchPattern: PatternID?
    var catchBlock: StmtID?
    var finallyBlock: StmtID?
    var catchEnvironment: VariableEnvironmentHandle
}

/// A `SwitchNode` with its `CaseBlockNode`.
struct SwitchStatement {
    var expr: ExprID
    var firstClauses: CaseClauseID?
    var defaultClause: CaseClauseID?
    var secondClauses: CaseClauseID?
    var lexicalVariables: VariableEnvironmentHandle
    var functionStack: FunctionStackRange
}

struct DefineFieldStatement {
    enum FieldType {
        case name
        case privateName
        case computedName
    }

    var identifier: JSC.JSParseIdentifier
    var assign: ExprID?
    var type: FieldType
}

/// A `CaseClauseNode` and, in `next`, its `ClauseListNode`.
struct CaseClauseNode {
    var expr: ExprID?
    var statements: SourceElementsID?
    var startOffset: Int32 = 0
    var next: CaseClauseID?
}

/// A `ClauseList`: the clauses before or after the default one, in the order they were parsed.
struct CaseClauseList {
    var head: CaseClauseID?
    var tail: CaseClauseID?
}

// MARK: Module declarations

enum ImportType: UInt8 {
    case normal
    case deferred
}

/// A `ModuleNameNode`, `ImportSpecifierNode`, `ExportSpecifierNode` or one entry of an `ImportAttributesListNode`.
struct ModuleItemNode {
    enum Kind {
        case moduleName(JSC.JSParseIdentifier)
        case importSpecifier(importedName: JSC.JSParseIdentifier, localName: JSC.JSParseIdentifier)
        case exportSpecifier(localName: JSC.JSParseIdentifier, exportedName: JSC.JSParseIdentifier)
        case importAttribute(key: JSC.JSParseIdentifier, value: JSC.JSParseIdentifier)
    }

    var header: NodeHeader
    var next: ModuleItemID?
    var kind: Kind
}

/// An `ImportSpecifierListNode`, an `ImportAttributesListNode` or an `ExportSpecifierListNode`: items linked through
/// `ModuleItemNode.next`.
///
/// An absent list and an empty one read alike.
struct ModuleItemList {
    var head: ModuleItemID?
    var tail: ModuleItemID?
}

struct ImportDeclaration {
    var type: ImportType
    var specifiers: ModuleItemList
    var moduleName: ModuleItemID
    var attributes: ModuleItemList
}

struct ExportAllDeclaration {
    var moduleName: ModuleItemID
    var attributes: ModuleItemList
}

struct ExportDefaultDeclaration {
    var declaration: StmtID
    var localName: JSC.JSParseIdentifier
}

struct ExportNamedDeclaration {
    var specifiers: ModuleItemList
    var moduleName: ModuleItemID?
    var attributes: ModuleItemList
}

// MARK: Storage

/// The statement half's lists that are not nodes of a family.
///
/// The plain lists have one owner, so appending and
/// emptying check no uniqueness.
struct StatementListBuffers: ~Copyable {
    // The node lists reserve as `ASTArena.removeAll(sourceLength:)` says.
    var caseClauses = ASTNodeBuffer<CaseClauseID, CaseClauseNode, ASTNodeReservation.CaseClauses>()
    var functionStacks = UniqueArray<FunctionMetadataHandle>()
    var parameters = ASTNodeBuffer<ParameterID, ParameterNode, ASTNodeReservation.Parameters>()
    var parameterTable = UniqueArray<(PatternID, ExprID?)>()
    var arrayPatternElements =
        ASTNodeBuffer<ArrayPatternElementID, ArrayPatternElement, ASTNodeReservation.PatternElements>()
    var objectPatternElements =
        ASTNodeBuffer<ObjectPatternElementID, ObjectPatternElement, ASTNodeReservation.PatternElements>()

    init() {}

    /// Empties the lists for another parse, keeping their room.
    mutating func removeAll() {
        caseClauses.removeAll()
        functionStacks.removeAll()
        parameters.removeAll()
        parameterTable.removeAll()
        arrayPatternElements.removeAll()
        objectPatternElements.removeAll()
    }

    // A sum of allocated sizes, which cannot overflow.
    var reservedBytes: Int {
        caseClauses.reservedBytes &+ functionStacks.capacity &* MemoryLayout<FunctionMetadataHandle>.stride
            &+ parameters.reservedBytes &+ parameterTable.capacity &* MemoryLayout<(PatternID, ExprID?)>.stride
            &+ arrayPatternElements.reservedBytes &+ objectPatternElements.reservedBytes
    }
}

extension ASTNodeReservation {
    enum CaseClauses: ASTNodeReservationRule {
        static var reservation: ASTNodeReservation { .capped(charactersPerNode: 256) }
    }

    /// Most sources make a parameter per few hundred characters, so a parse past the capped first reservation doubles
    /// from there: one jump to the whole estimate reserved about four times what it held.
    enum Parameters: ASTNodeReservationRule {
        static var reservation: ASTNodeReservation { .capped(charactersPerNode: 64, growsToEstimate: false) }
    }

    /// The array and the object pattern entries'.
    enum PatternElements: ASTNodeReservationRule {
        static var reservation: ASTNodeReservation { .capped(charactersPerNode: 256) }
    }
}

extension ASTArena {
    // MARK: Statements

    /// A statement whose start is `startOffset` rather than its location's, written with the rest of the node.
    @inline(always)
    mutating func makeStatement(
        _ kind: StatementKind,
        at location: JSC.JSTokenLocation,
        startOffset: Int32? = nil
    ) -> StmtID {
        var statement = StatementNode(location: location, kind: kind)
        if let startOffset {
            statement.header.startOffset = startOffset
        }
        return make(statement)
    }

    /// Keeps a function stack, a scope's hoisted function declarations, as one run: `function(index)` for each
    /// index below `count`, appended in place.
    mutating func makeFunctionStack(
        count: UInt32,
        _ function: (UInt32) -> FunctionMetadataHandle
    ) -> FunctionStackRange {
        let range = FunctionStackRange(start: UInt32(statementLists.functionStacks.count), count: count)
        for index in 0..<count {
            statementLists.functionStacks.append(function(index))
        }
        return range
    }

    // The function at `index` of the run `range` (index below range.count).
    func functionStackEntry(_ range: FunctionStackRange, _ index: UInt32) -> FunctionMetadataHandle {
        assert(index < range.count)
        return statementLists.functionStacks[Int(range.start) + Int(index)]
    }

    // MARK: Source elements

    mutating func makeSourceElements() -> SourceElementsID {
        make(SourceElements())
    }

    mutating func append(_ statement: StmtID, to elements: SourceElementsID) {
        if case .empty = self[statement].kind {
            return
        }
        guard let tail = self[elements].tail else {
            modify(elements) {
                $0.head = statement
                $0.tail = statement
            }
            return
        }
        modify(tail) { $0.next = statement }
        modify(elements) { $0.tail = statement }
    }

    func singleStatement(of elements: SourceElementsID?) -> StmtID? {
        guard let elements else { return nil }
        let list = self[elements]
        return list.head == list.tail ? list.head : nil
    }

    func lastStatement(of elements: SourceElementsID?) -> StmtID? {
        elements.flatMap { self[$0].tail }
    }

    func hasCompletionValue(_ elements: SourceElementsID?) -> Bool {
        guard let elements else { return false }
        var statement = self[elements].head
        while let id = statement {
            if hasCompletionValue(id) {
                return true
            }
            statement = self[id].next
        }
        return false
    }

    // Out of line: only code whose completion value is observed (program and eval code) asks, so the scan stays out of
    // the statement walk of every function body.
    @inline(never)
    func lastStatementWithCompletionValue(_ elements: SourceElementsID) -> StmtID? {
        var result: StmtID?
        var statement = self[elements].head
        while let id = statement {
            if hasCompletionValue(id) {
                result = id
            }
            statement = self[id].next
        }
        return result
    }

    func hasEarlyBreakOrContinue(_ elements: SourceElementsID?) -> Bool {
        guard let elements else { return false }
        var statement = self[elements].head
        while let id = statement {
            if hasEarlyBreakOrContinue(id) {
                return true
            }
            if hasCompletionValue(id) {
                return false
            }
            statement = self[id].next
        }
        return false
    }

    func singleStatement(of block: BlockStatement) -> StmtID? {
        singleStatement(of: block.statements)
    }

    func lastStatement(of block: BlockStatement) -> StmtID? {
        lastStatement(of: block.statements)
    }

    // MARK: Statement predicates

    func hasCompletionValue(_ statement: StmtID) -> Bool {
        var current = statement
        while true {
            switch self[current].kind {
            case .label(let label):
                current = label.statement
            case .block(let block):
                return hasCompletionValue(block.statements)
            case .empty, .debugger, .declaration, .continue, .break, .functionDeclaration, .classDeclaration,
                .importDeclaration, .exportAllDeclaration, .exportDefaultDeclaration, .exportLocalDeclaration,
                .exportNamedDeclaration:
                return false
            case .expression, .ifElse, .doWhile, .while, .for, .forIn, .forOf, .return, .with, .throw, .try, .switch,
                .defineField:
                return true
            }
        }
    }

    func hasEarlyBreakOrContinue(_ statement: StmtID) -> Bool {
        var current = statement
        while true {
            switch self[current].kind {
            case .label(let label):
                current = label.statement
            case .block(let block):
                return hasEarlyBreakOrContinue(block.statements)
            case .continue, .break:
                return true
            default:
                return false
            }
        }
    }

    // MARK: Case clauses

    mutating func makeCaseClause(expr: ExprID?, statements: SourceElementsID?) -> CaseClauseID {
        statementLists.caseClauses.append(CaseClauseNode(expr: expr, statements: statements), sourceLength: sourceLength)
    }

    mutating func setStartOffset(_ offset: Int32, of clause: CaseClauseID) {
        statementLists.caseClauses.modify(clause) { $0.startOffset = offset }
    }

    mutating func append(_ clause: CaseClauseID, to list: inout CaseClauseList) {
        if let tail = list.tail {
            statementLists.caseClauses.modify(tail) { $0.next = clause }
        } else {
            list.head = clause
        }
        list.tail = clause
    }

    // MARK: Module items

    mutating func append(_ item: ModuleItemID, to list: inout ModuleItemList) {
        if let tail = list.tail {
            modify(tail) { $0.next = item }
        } else {
            list.head = item
        }
        list.tail = item
    }

    /// `SourceElements::analyzeModule`: `analyze` is the declaration's own `analyzeModule`.
    func analyzeModule(_ elements: SourceElementsID?, _ analyze: (StmtID, StatementNode) -> Bool) -> Bool {
        guard let elements else { return true }
        // In the module analyzer phase, only module declarations are included in the top-level SourceElements.
        var statement = self[elements].head
        while let id = statement {
            let node = self[id]
            switch node.kind {
            case .importDeclaration, .exportAllDeclaration, .exportDefaultDeclaration, .exportLocalDeclaration,
                .exportNamedDeclaration:
                break
            default:
                assertionFailure("a module's top-level statements are module declarations")
            }
            if !analyze(id, node) {
                return false
            }
            statement = node.next
        }
        return true
    }
}
