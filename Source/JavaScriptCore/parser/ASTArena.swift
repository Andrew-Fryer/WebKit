// Copyright (C) 1999-2000 Harri Porten (porten@kde.org)
// Copyright (C) 2001 Peter Kelly (pmk@post.com)
// Copyright (C) 2003-2025 Apple Inc. All rights reserved.
// Copyright (C) 2007 Cameron Zwarich (cwzwarich@uwaterloo.ca)
// Copyright (C) 2007 Maks Orlovich
// Copyright (C) 2007 Eric Seidel <eric@webkit.org>
// Copyright (C) 2026 Apple Inc. All rights reserved.
//
// This library is free software; you can redistribute it and/or
// modify it under the terms of the GNU Library General Public
// License as published by the Free Software Foundation; either
// version 2 of the License, or (at your option) any later version.
//
// This library is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
// Library General Public License for more details.
//
// You should have received a copy of the GNU Library General Public License
// along with this library; see the file COPYING.LIB.  If not, write to
// the Free Software Foundation, Inc., 51 Franklin Street, Fifth Floor,
// Boston, MA 02110-1301, USA.

internal import JSCSwiftBoundary

// The nodes of one parse. Every node is a value in its family's buffer and refers to other nodes by index, so a node
// cannot outlive the parse or be read as another family's node, and the tree is freed buffer by buffer, without a
// walk, however deep it is. A child that may be absent is an optional index.

/// A node index: the position of the node in its family's buffer.
protocol ASTNodeID: Hashable, Sendable {
    // A factory, not an init requirement, which an imported C++ type could meet with its zero-filling init().
    static func atIndex(_ index: UInt32) -> Self
    var index: UInt32 { get }
}

/// The index of a node of type `Node`: one type per family, so an index cannot be read from another family's buffer.
struct ASTNodeIndex<Node>: ASTNodeID {
    let index: UInt32
    static func atIndex(_ index: UInt32) -> Self { Self(index: index) }
}

/// A `StatementNode`.
typealias StmtID = ASTNodeIndex<StatementNode>

/// A `DestructuringPatternNode`.
typealias PatternID = ASTNodeIndex<DestructuringPatternNode>

/// A `SourceElements` list.
typealias SourceElementsID = ASTNodeIndex<SourceElements>

/// A `PropertyNode`: a property of an object literal or an element of a class.
typealias ClassElementID = ASTNodeIndex<PropertyNode>

/// A `ModuleNameNode`, `ImportSpecifierNode` or `ExportSpecifierNode`.
typealias ModuleItemID = ASTNodeIndex<ModuleItemNode>

/// An `ElementNode`: one element of an array literal and the elisions before it.
typealias ElementID = ASTNodeIndex<ElementNode>

/// A cell of a `TemplateStringListNode` or a `TemplateExpressionListNode`.
typealias ExpressionListID = ASTNodeIndex<ExpressionListNode>

/// A `ClassExprNode`, which a `classExpr` expression names rather than holds: it is the largest expression payload by
/// far and one of the rarest, so held inline it would set every expression's size.
typealias ClassExprID = ASTNodeIndex<ClassExprNode>

/// A `FunctionMetadataNode`, which stays in C++: its index in the parsed root's function metadata table
/// (`ParsedRootStorage::functionMetadata`).
struct FunctionMetadataHandle: Hashable, Sendable {
    let index: UInt32
}

/// A `VariableEnvironment` a node holds: its index in the parsed root's environment table
/// (`ParsedRootStorage::environment`).
struct VariableEnvironmentHandle: Hashable, Sendable {
    let index: UInt32
}

/// What every node holds: where it starts and ends in the source.
protocol ASTNode {
    var position: JSC.JSTextPosition { get set }
    var endOffset: Int32 { get set }
}

extension ASTNode {
    var startOffset: Int32 {
        get { position.offset }
        set { position.offset = newValue }
    }
}

extension JSC.JSTextPosition {
    init(_ location: JSC.JSTokenLocation) {
        self.init(Int32(bitPattern: location.startOffset))
    }
}

/// What a statement, a module item and a scope node hold: where it starts and ends in the source.
struct NodeHeader: ASTNode {
    var position: JSC.JSTextPosition
    var endOffset: Int32 = -1
    var needsDebugHook = false

    init(location: JSC.JSTokenLocation) {
        position = JSC.JSTextPosition(location)
    }

    mutating func setNeedsDebugHook() { needsDebugHook = true }
}

/// Where a node that can throw reports the exception: the divot and the range around it.
struct ThrowableExpressionData {
    private(set) var divot = JSC.JSTextPosition()
    private(set) var divotStart = JSC.JSTextPosition()
    private(set) var divotEnd = JSC.JSTextPosition()

    init() {}

    init(divot: JSC.JSTextPosition, divotStart: JSC.JSTextPosition, divotEnd: JSC.JSTextPosition) {
        self.divot = divot
        self.divotStart = divotStart
        self.divotEnd = divotEnd
        checkConsistency()
    }

    mutating func setExceptionSourceCode(
        divot: JSC.JSTextPosition,
        divotStart: JSC.JSTextPosition,
        divotEnd: JSC.JSTextPosition
    ) {
        self.divot = divot
        self.divotStart = divotStart
        self.divotEnd = divotEnd
        checkConsistency()
    }

    func checkConsistency() {
        assert(divot.offset >= divotStart.offset)
        assert(divotEnd.offset >= divot.offset)
    }
}

/// A node with a lexical scope: its lexically declared variables and the functions declared in it.
struct VariableEnvironmentNode {
    var lexicalVariables: VariableEnvironmentHandle
    var functionStack = FunctionStackRange()
}

enum AssignmentContext: UInt8 {
    case declarationStatement
    case constDeclarationStatement
    case usingDeclarationStatement
    case awaitUsingDeclarationStatement
    case assignmentExpression
}

/// The nodes of one family, in the order they were made.
///
/// A node holds no reference (`BitwiseCopyable`), so reading or making one copies its bytes, growing the buffer is a
/// move of its bytes, and freeing the buffer visits no node: a node kind that held an array or a class would make every
/// read of every family a call to the type's copy and destroy witnesses. The buffer has one owner (`UniqueArray`), so
/// an append is a capacity test and a store, with no shared-storage check and no object header to allocate.
///
/// How much room the family reserves is a constant of its `Rule`, and the source length it is worked out from is the
/// arena's, passed to `append`, so the buffer is its nodes' storage and count alone, and an arena moved by value moves
/// nothing else.
struct ASTNodeBuffer<ID: ASTNodeID, Node: BitwiseCopyable, Rule: ASTNodeReservationRule>: ~Copyable {
    private var nodes = UniqueArray<Node>()

    init() {}

    var count: Int { nodes.count }

    /// The bytes the buffer holds room for, which a reused arena keeps.
    // The size of storage already allocated, so it cannot overflow.
    var reservedBytes: Int { nodes.capacity &* MemoryLayout<Node>.stride }

    /// Empties the buffer for another parse, keeping its room: the nodes hold no reference, so nothing is visited.
    mutating func removeAll() {
        nodes.removeAll()
    }

    /// Inlined into the creator that makes the node, so the node is written into its slot rather than built on the
    /// stack and copied by a call; only growing is a call.
    ///
    /// The node is stored through the buffer's output span, which traps rather than grows when full, because
    /// `UniqueArray.append` inlines its own reallocation (an allocation, a move and a free) into every creator, where
    /// that path never runs after `grow(sourceLength:)`.
    ///
    /// `sourceLength` is the arena's (`ASTArena.sourceLength`), read only when the buffer is full.
    @inline(always)
    mutating func append(_ node: Node, sourceLength: Int) -> ID {
        let id = ID.atIndex(UInt32(nodes.count))
        if nodes.freeCapacity == 0 {
            grow(sourceLength: sourceLength)
        }
        nodes.edit { $0.append(node) }
        return id
    }

    /// The first node reserves the family's first reservation for the source; a buffer that fills it grows to the whole
    /// estimate where its family says so and that is more than twice its room, and otherwise doubles, so a large parse
    /// copies its nodes a few times, not once per half again.
    ///
    /// A family whose estimate is zero starts with room for one node, as `UniqueArray.append` would give it.
    @inline(never)
    private mutating func grow(sourceLength: Int) {
        let reservation = Rule.reservation
        let initialCapacity = reservation.initialCapacity(sourceLength: sourceLength)
        let target =
            nodes.capacity < initialCapacity ? initialCapacity : reservation.estimatedCapacity(sourceLength: sourceLength)
        nodes.reserveCapacity(max(target, 2 * nodes.capacity, 1))
    }

    subscript(id: ID) -> Node {
        @inline(always)
        get { nodes[Int(id.index)] }
    }

    @inline(always)
    mutating func modify<Result, Failure: Error>(
        _ id: ID,
        _ body: (inout Node) throws(Failure) -> Result
    ) throws(Failure) -> Result {
        try body(&nodes[Int(id.index)])
    }
}

extension ASTNodeBuffer: Sendable where Node: Sendable {}

/// How many nodes of one family a parse of a source reserves room for: one per `charactersPerNode` characters, at least
/// `minimum`.
struct ASTNodeReservation {
    var charactersPerNode: Int
    var minimum: Int
    /// The most the first node reserves room for, so a family the parse makes many of does not grow by doubling from
    /// one node, and a family the parse never makes allocates nothing.
    var maximumInitialCapacity: Int
    /// Whether a buffer that fills its first reservation grows to the whole estimate when that is more than twice its
    /// room, rather than doubling.
    ///
    /// A parse whose first reservation was capped below its estimate then copies its nodes once more, not once per
    /// doubling.
    var growsToEstimate: Bool

    /// A family of nodes that most sources make few of: none for a source too short to hold one by its estimate, and a
    /// first reservation that stops at the estimate for `ASTArena.maximumEstimatedSourceLength` characters, past which
    /// it grows once to the whole estimate, or doubles where `growsToEstimate` is false.
    static func capped(charactersPerNode: Int, growsToEstimate: Bool = true) -> ASTNodeReservation {
        ASTNodeReservation(
            charactersPerNode: charactersPerNode,
            minimum: 0,
            maximumInitialCapacity: ASTArena.maximumEstimatedSourceLength / charactersPerNode,
            growsToEstimate: growsToEstimate
        )
    }

    /// A family that every source makes: at least `minimum` nodes, with no cap.
    static func uncapped(charactersPerNode: Int, minimum: Int) -> ASTNodeReservation {
        ASTNodeReservation(
            charactersPerNode: charactersPerNode,
            minimum: minimum,
            maximumInitialCapacity: .max,
            growsToEstimate: false
        )
    }

    /// The expressions': one per three characters, at least 16, and a first reservation capped at
    /// `ASTArena.maximumInitialExpressionCapacity`, past which a parse grows once to the whole estimate.
    enum Expressions: ASTNodeReservationRule {
        static var reservation: ASTNodeReservation {
            ASTNodeReservation(
                charactersPerNode: 3,
                minimum: 16,
                maximumInitialCapacity: ASTArena.maximumInitialExpressionCapacity,
                growsToEstimate: true
            )
        }
    }

    enum Statements: ASTNodeReservationRule {
        static var reservation: ASTNodeReservation { .uncapped(charactersPerNode: 24, minimum: 8) }
    }

    enum Patterns: ASTNodeReservationRule {
        static var reservation: ASTNodeReservation { .uncapped(charactersPerNode: 64, minimum: 4) }
    }

    enum SourceElements: ASTNodeReservationRule {
        static var reservation: ASTNodeReservation { .uncapped(charactersPerNode: 40, minimum: 4) }
    }

    enum ClassElements: ASTNodeReservationRule {
        static var reservation: ASTNodeReservation { .uncapped(charactersPerNode: 128, minimum: 4) }
    }

    enum ModuleItems: ASTNodeReservationRule {
        static var reservation: ASTNodeReservation { .uncapped(charactersPerNode: 128, minimum: 4) }
    }

    enum Elements: ASTNodeReservationRule {
        static var reservation: ASTNodeReservation { .uncapped(charactersPerNode: 64, minimum: 4) }
    }

    enum ExpressionLists: ASTNodeReservationRule {
        static var reservation: ASTNodeReservation { .uncapped(charactersPerNode: 32, minimum: 4) }
    }

    enum ClassExpressions: ASTNodeReservationRule {
        static var reservation: ASTNodeReservation { .capped(charactersPerNode: 2048) }
    }

    func estimate(sourceLength: Int) -> Int { max(sourceLength / charactersPerNode, minimum) }

    func initialCapacity(sourceLength: Int) -> Int {
        min(estimate(sourceLength: sourceLength), maximumInitialCapacity)
    }

    func estimatedCapacity(sourceLength: Int) -> Int {
        growsToEstimate ? estimate(sourceLength: sourceLength) : 0
    }
}

/// A family's reservation, a constant of a caseless type (`ASTNodeReservation.Statements`, ...) that its buffer is
/// generic over, so no buffer stores it.
protocol ASTNodeReservationRule {
    static var reservation: ASTNodeReservation { get }
}

/// Every node of one parse.
///
/// The parse makes it, the bytecode generator reads it, and it is freed when the parsed root
/// is released.
struct ASTArena: ~Copyable {
    private(set) var expressions = ExpressionBuffer()
    private(set) var statements = ASTNodeBuffer<StmtID, StatementNode, ASTNodeReservation.Statements>()
    private(set) var patterns = ASTNodeBuffer<PatternID, DestructuringPatternNode, ASTNodeReservation.Patterns>()
    private(set) var sourceElements =
        ASTNodeBuffer<SourceElementsID, SourceElements, ASTNodeReservation.SourceElements>()
    private(set) var classElements = ASTNodeBuffer<ClassElementID, PropertyNode, ASTNodeReservation.ClassElements>()
    private(set) var moduleItems = ASTNodeBuffer<ModuleItemID, ModuleItemNode, ASTNodeReservation.ModuleItems>()
    private(set) var elements = ASTNodeBuffer<ElementID, ElementNode, ASTNodeReservation.Elements>()
    private(set) var expressionLists =
        ASTNodeBuffer<ExpressionListID, ExpressionListNode, ASTNodeReservation.ExpressionLists>()
    private(set) var classExpressions =
        ASTNodeBuffer<ClassExprID, ClassExprNode, ASTNodeReservation.ClassExpressions>()
    /// The lists statement nodes hold that are not nodes themselves: case clauses, parameters, specifier lists.
    var statementLists = StatementListBuffers()
    /// The length of the source the nodes are made for, from which a buffer works out its family's reservation when it
    /// grows: one store per parse, for every family.
    private(set) var sourceLength: Int

    /// An arena for a parse of `sourceLength` characters, each family reserving room for the nodes such a source
    /// usually makes (one expression per three characters, one statement per 24, ...) when its first node is made,
    /// and at least a few, so a parse whose source is like most rarely grows a family: one per five held too few for
    /// dense code (template-heavy source grew its expressions twice, copying them each time).
    ///
    /// The room is address space: a large allocation's pages are touched only as nodes are written into them.
    init(sourceLength: Int = 0) {
        self.sourceLength = sourceLength
    }

    /// Empties a released parse's arena for a parse of `sourceLength` characters, keeping the room its buffers hold
    /// (`ParsedRootSwift.reserveArena`): a family whose room the estimate exceeds grows to the estimate at its next node.
    ///
    /// The expressions' first reservation stops at `maximumInitialExpressionCapacity`, above which the estimate only
    /// overstates: a program of a few megabytes makes far fewer expressions than one per three characters. A parse that
    /// fills the capped reservation grows once to the whole estimate.
    ///
    /// The lists that most sources make few of (class expressions, case clauses, parameters, pattern entries) reserve
    /// nothing for a source too short to hold one by their estimate, and their first reservation stops at the estimate
    /// for `maximumEstimatedSourceLength` characters, past which they too grow once to the whole estimate, except the
    /// parameters, which double from there.
    ///
    /// Each family's reservation (`ASTNodeReservationRule`, a constant of its buffer's type) is worked out when its
    /// buffer grows, so emptying the arena empties the buffers, stores the length once, and works out none of them.
    mutating func removeAll(sourceLength: Int) {
        expressions.removeAll()
        statements.removeAll()
        patterns.removeAll()
        sourceElements.removeAll()
        classElements.removeAll()
        moduleItems.removeAll()
        elements.removeAll()
        expressionLists.removeAll()
        classExpressions.removeAll()
        statementLists.removeAll()
        self.sourceLength = sourceLength
    }

    /// The source length whose estimates the capped first reservations of the lists hold.
    ///
    /// It is not tied to `maximumInitialExpressionCapacity`: that cap's 786,432 characters would let the lists reserve
    /// eight times more.
    static let maximumEstimatedSourceLength = 98_304

    /// The most expressions the first one reserves room for: 262,144 of 56 bytes, 14 MiB of address space, whose pages
    /// are touched only as nodes are written.
    ///
    /// It caps only sources of more than 786,432 characters, so a source of up to a few megabytes rarely grows, as a
    /// reservation capped below its count would (copying the nodes at each doubling, every parse, since an arena that
    /// large is not kept), and a large minified program does not reserve room for far more expressions than it makes.
    static let maximumInitialExpressionCapacity = 256 * 1024

    /// The bytes the arena's buffers hold room for: a sum of allocated sizes, which cannot overflow.
    var reservedBytes: Int {
        expressions.reservedBytes &+ statements.reservedBytes &+ patterns.reservedBytes &+ sourceElements.reservedBytes
            &+ classElements.reservedBytes &+ moduleItems.reservedBytes &+ elements.reservedBytes
            &+ expressionLists.reservedBytes &+ classExpressions.reservedBytes &+ statementLists.reservedBytes
    }

    // MARK: Expressions

    /// The handle of a new expression node of kind `kind`.
    ///
    /// The handle holds the node's kind beside its index in the one expression buffer; past the first 2^24 expressions
    /// it holds an overflow page instead of the kind (`ExprID`). Each maker passes `kind`, the case it builds, as a
    /// constant, so no make runs the 73-way switch from a payload to its kind.
    @inline(always)
    mutating func make(_ kind: ExprKind, _ node: ExpressionNode) -> ExprID {
        assert(node.kind.exprKind == kind, "a node is made with its own kind")
        let slot = expressions.append(node, sourceLength: sourceLength)
        return ExprID(kind: kind, index: slot.index)
    }
    subscript(id: ExprID) -> ExpressionNode {
        @inline(always)
        get { expressions[ASTNodeIndex(index: id.index)] }
    }
    @inline(always)
    mutating func modify<Result, Failure: Error>(
        _ id: ExprID,
        _ body: (inout ExpressionNode) throws(Failure) -> Result
    ) throws(Failure) -> Result {
        try expressions.modify(ASTNodeIndex(index: id.index), body)
    }

    // MARK: Statements

    @inline(always)
    mutating func make(_ node: StatementNode) -> StmtID { statements.append(node, sourceLength: sourceLength) }
    subscript(id: StmtID) -> StatementNode {
        @inline(always)
        get { statements[id] }
    }
    @inline(always)
    mutating func modify<Result, Failure: Error>(
        _ id: StmtID,
        _ body: (inout StatementNode) throws(Failure) -> Result
    ) throws(Failure) -> Result {
        try statements.modify(id, body)
    }

    // MARK: Patterns

    @inline(always)
    mutating func make(_ node: DestructuringPatternNode) -> PatternID { patterns.append(node, sourceLength: sourceLength) }
    subscript(id: PatternID) -> DestructuringPatternNode {
        @inline(always)
        get { patterns[id] }
    }
    @inline(always)
    mutating func modify<Result, Failure: Error>(
        _ id: PatternID,
        _ body: (inout DestructuringPatternNode) throws(Failure) -> Result
    ) throws(Failure) -> Result {
        try patterns.modify(id, body)
    }

    // MARK: Source elements

    @inline(always)
    mutating func make(_ node: SourceElements) -> SourceElementsID {
        sourceElements.append(node, sourceLength: sourceLength)
    }
    subscript(id: SourceElementsID) -> SourceElements {
        @inline(always)
        get { sourceElements[id] }
    }
    @inline(always)
    mutating func modify<Result, Failure: Error>(
        _ id: SourceElementsID,
        _ body: (inout SourceElements) throws(Failure) -> Result
    ) throws(Failure) -> Result {
        try sourceElements.modify(id, body)
    }

    // MARK: Properties and class elements

    @inline(always)
    mutating func make(_ node: PropertyNode) -> ClassElementID { classElements.append(node, sourceLength: sourceLength) }
    subscript(id: ClassElementID) -> PropertyNode {
        @inline(always)
        get { classElements[id] }
    }
    @inline(always)
    mutating func modify<Result, Failure: Error>(
        _ id: ClassElementID,
        _ body: (inout PropertyNode) throws(Failure) -> Result
    ) throws(Failure) -> Result {
        try classElements.modify(id, body)
    }

    // MARK: Module items

    @inline(always)
    mutating func make(_ node: ModuleItemNode) -> ModuleItemID { moduleItems.append(node, sourceLength: sourceLength) }
    subscript(id: ModuleItemID) -> ModuleItemNode {
        @inline(always)
        get { moduleItems[id] }
    }
    @inline(always)
    mutating func modify<Result, Failure: Error>(
        _ id: ModuleItemID,
        _ body: (inout ModuleItemNode) throws(Failure) -> Result
    ) throws(Failure) -> Result {
        try moduleItems.modify(id, body)
    }

    // MARK: Array elements

    @inline(always)
    mutating func make(_ node: ElementNode) -> ElementID { elements.append(node, sourceLength: sourceLength) }
    subscript(id: ElementID) -> ElementNode {
        @inline(always)
        get { elements[id] }
    }
    @inline(always)
    mutating func modify<Result, Failure: Error>(
        _ id: ElementID,
        _ body: (inout ElementNode) throws(Failure) -> Result
    ) throws(Failure) -> Result {
        try elements.modify(id, body)
    }

    // MARK: Template lists

    @inline(always)
    mutating func make(_ node: ExpressionListNode) -> ExpressionListID {
        expressionLists.append(node, sourceLength: sourceLength)
    }
    subscript(id: ExpressionListID) -> ExpressionListNode {
        @inline(always)
        get { expressionLists[id] }
    }
    @inline(always)
    mutating func modify<Result, Failure: Error>(
        _ id: ExpressionListID,
        _ body: (inout ExpressionListNode) throws(Failure) -> Result
    ) throws(Failure) -> Result {
        try expressionLists.modify(id, body)
    }

    // MARK: Class expressions

    @inline(always)
    mutating func make(_ node: ClassExprNode) -> ClassExprID { classExpressions.append(node, sourceLength: sourceLength) }
    subscript(id: ClassExprID) -> ClassExprNode {
        @inline(always)
        get { classExpressions[id] }
    }
    @inline(always)
    mutating func modify<Result, Failure: Error>(
        _ id: ClassExprID,
        _ body: (inout ClassExprNode) throws(Failure) -> Result
    ) throws(Failure) -> Result {
        try classExpressions.modify(id, body)
    }
}
