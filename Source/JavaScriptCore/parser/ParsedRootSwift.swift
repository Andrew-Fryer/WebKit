// Copyright (C) 2026 Apple Inc. All rights reserved.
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

internal import JSCSwiftBoundary
import Synchronization

// The result of a parse: the arena and the root's scope node, which the parsed root's handle names. The C++
// ParsedRoot holds the handle and the values its readers read (ParsedRoot.h), made here when the parse ends, so that
// no read crosses into Swift; the bytecode generator reaches the arena through the handle.

/// A parse's tree, as the table of roots holds it: its arena and its root's scope node, in a cell of the table at its
/// handle's index.
///
/// A reader (the generate entry, the module analyzer) reads the tree in its cell under the cell's lock, so the table's
/// lock is held only to find the cell, never while a reader runs, and no two readers share the arena.
enum ParsedRootSwift {
    /// The function metadata of a program that is one expression statement whose expression is a function
    /// expression: the reads `ProgramNode::singleStatement()` serves BuiltinExecutables with.
    fileprivate static func singleFunctionExpression(
        _ arena: borrowing ASTArena,
        _ scope: ScopeNode
    ) -> FunctionMetadataHandle? {
        guard let statement = arena.singleStatement(of: scope),
            case .expression(let expression) = arena[statement].kind
        else {
            return nil
        }
        switch arena[expression].kind {
        case .funcExpr(let function), .methodDefinition(let function):
            return function.metadata
        default:
            return nil
        }
    }

    /// The function metadata of a program that is one function declaration: the reads
    /// `ProgramNode::singleStatement()` serves the Function constructor with (CodeCache.cpp).
    fileprivate static func singleFunctionDeclaration(
        _ arena: borrowing ASTArena,
        _ scope: ScopeNode
    ) -> FunctionMetadataHandle? {
        guard let statement = arena.singleStatement(of: scope),
            case .functionDeclaration(let function) = arena[statement].kind
        else {
            return nil
        }
        return function
    }
}

// MARK: The table of roots

/// A live root's place: the table's slot holds the cell, and a reader reads the root where it lies, under the cell's
/// own lock, so that a read moves neither the arena nor the scope node out of the table and back.
///
/// A slot keeps its cell when its root is released, and the cell keeps the root's arena as it is, when it is one of
/// the few free cells that keep one (`ParsedRootSlots.freeCellsKeepingArenas`). The next parse to reserve the
/// slot takes that arena and gives it back to the same cell with its root (`install`): a run of small parses
/// allocates no cell and no arena buffer, and moves an arena only into its builder and back. A kept arena is emptied
/// once, by the builder that takes it (`ASTBuilder(reservingFor:parser:)`), not also when it is released: its nodes
/// are plain values (`ASTNodeBuffer`'s `Node: BitwiseCopyable`), so a released root's nodes retain nothing, and no
/// handle reaches them, the slot's generation having moved on.
///
/// A slot's cell lives as long as the table. The parse that reserves a slot keeps only its index: the cell is read in
/// the table under the table's lock where it is needed, so no builder holds a reference to a cell.
final class ParsedRootCell: Sendable {
    fileprivate let state = Mutex(ParsedRootCellState())

    fileprivate init() {}
}

/// A cell's root, and the scratch the generators of its roots use in place (`withRootAndGeneratorScratch`).
///
/// A live cell holds an arena, a scope node and the generation of its root's handle; a free cell no scope node,
/// generation 0, and a released root's arena, which its taker empties, or none; a reserved cell neither, its arena
/// being in the builder of the parse that reserved it.
///
/// A reader checks its handle's generation here, under the cell's lock, so that a root released and replaced in the
/// same cell after the reader found the cell is not lent under the old handle.
private struct ParsedRootCellState: ~Copyable, Sendable {
    var arena: ASTArena? = nil
    var scope: ScopeNode? = nil
    var generation: UInt32 = 0
    var generatorScratch = GeneratorScratch()

    /// The body of `withRootAndGeneratorScratch`, run under the cell's lock.
    mutating func lend<Result>(
        generation handleGeneration: UInt32,
        _ body: (inout ASTArena, ScopeNode, inout GeneratorScratch) -> Result
    ) -> sending Result {
        guard generation == handleGeneration, let scope, arena != nil else {
            preconditionFailure("a parsed root is read after it is released")
        }
        // Unwrapped in place, so that the arena is read where it lies rather than moved out of the cell and back.
        // swift-format-ignore: NeverForceUnwrap
        let result = body(&arena!, scope, &generatorScratch)
        generatorScratch.removeAll(keepingAtMost: ParsedRootSwift.maximumSpareGeneratorScratchBytes)
        return result
    }

    /// The arena a free cell keeps, if any, for the parse that reserved its slot.
    ///
    /// This is the first of the two moves of a parse's arena; `install` makes the second, back into the cell.
    mutating func takeKeptArena() -> ASTArena? {
        precondition(scope == nil, "a free slot's cell holds no root")
        return arena.take()
    }

    /// Empties the cell of its root, keeping the arena as it is, for the next parse to empty, when `keepingArena` and
    /// it is no larger than a cell keeps, and freeing it otherwise. Returns whether the arena was kept.
    mutating func release(keepingArena: Bool) -> Bool {
        precondition(scope != nil, "a parsed root is released once")
        scope = nil
        generation = 0
        // Read through the optional, in the cell: a force unwrap would copy the arena out of the cell and back.
        if keepingArena {
            guard let reservedBytes = arena?.reservedBytes else {
                preconditionFailure("a live cell holds an arena")
            }
            if reservedBytes <= ParsedRootSwift.maximumSpareArenaBytes {
                return true
            }
        }
        arena = nil
        return false
    }
}

/// A slot of the table of roots: its cell, the generation its handles carry, which counts its releases so that a
/// handle names one parse's root only, and whether its cell, while the slot is free, keeps its released root's arena.
private struct ParsedRootSlot {
    let cell: ParsedRootCell
    var generation: UInt32
    var keepsArena = false
}

/// The live roots, by `ParsedRootHandle` index (0 is no root).
///
/// A slot's generation is 0 at index 0, whose cell holds no root, and when it would wrap: such a slot is retired, not
/// reused. Each slot is one record, in a table held alone (no copy-on-write check per access).
private struct ParsedRootSlots: ~Copyable {
    /// Room for the roots a process usually holds at once, so that the first parses do not grow the table one by one.
    var slots = UniqueArray<ParsedRootSlot>(capacity: 64)
    var freeIndices = UniqueArray<UInt32>(capacity: 64)
    /// How many free cells keep an arena: at most `maximumSpareArenaCount`, so that what stays allocated between
    /// parses does not grow with the number of cells.
    var freeCellsKeepingArenas = 0
    /// A finished parse's builder scratch, emptied, for the next parse.
    var spareScratch: ASTBuilder.Scratch? = nil
    /// A finished parse's parser stacks and lexer buffers, emptied, for the next parse.
    var spareParserBuffers: ParserBuffers? = nil
    /// A failed parse's arena, for the next parse whose slot's cell keeps none, which empties it: a run of failing
    /// parses (a failing eval, a syntax check) gives its arena back and takes it again without taking a cell's lock.
    var failedParseArena: ASTArena? = nil

    /// Slot 0, which names no root.
    init() {
        slots.append(ParsedRootSlot(cell: ParsedRootCell(), generation: 0))
    }

    /// A slot for a parse, a free one or a new one with a new cell (the one place a cell is allocated), and whether its
    /// cell keeps an arena.
    ///
    /// A cell whose slot keeps none holds none.
    mutating func reserveSlot() -> (index: UInt32, cellKeepsArena: Bool) {
        guard !freeIndices.isEmpty else {
            slots.append(ParsedRootSlot(cell: ParsedRootCell(), generation: 1))
            return (UInt32(slots.count - 1), false)
        }
        let index = freeIndices.removeLast()
        guard slots[Int(index)].keepsArena else {
            return (index, false)
        }
        slots[Int(index)].keepsArena = false
        freeCellsKeepingArenas -= 1
        return (index, true)
    }

    /// Whether the cell of a slot being freed is to keep its arena, counted at once, under the lock that decides it,
    /// so that releases on two threads do not both take the last place.
    mutating func claimArenaKeeping() -> Bool {
        guard freeCellsKeepingArenas < ParsedRootSwift.maximumSpareArenaCount else {
            return false
        }
        freeCellsKeepingArenas += 1
        return true
    }

    /// Gives back a place `claimArenaKeeping` counted when the cell discarded an oversized arena instead of keeping it.
    mutating func releaseArenaKeepingClaim() {
        precondition(freeCellsKeepingArenas > 0)
        freeCellsKeepingArenas -= 1
    }

    /// Gives a slot back to the free list, marked as keeping the arena `claimArenaKeeping` counted for it.
    mutating func freeSlot(_ index: UInt32, keepingArena: Bool) {
        precondition(slots[Int(index)].generation != 0, "a retired slot is not reused")
        freeIndices.append(index)
        slots[Int(index)].keepsArena = keepingArena
    }
}

private let liveRoots = Mutex(ParsedRootSlots())

extension ParsedRootSwift {
    /// A parse adds its root, into the cell of the slot `ASTBuilder(reservingFor:parser:)` reserved for it: the handle
    /// goes to the C++ ParsedRoot, whose destructor makes the one release.
    ///
    /// One section of the table's lock, with the cell's lock taken inside it (the order `releaseSpareArenas` states):
    /// the builder's scratch goes to the table's spares and the root into its slot's cell, which is read in the table
    /// rather than held by the builder. No reader holds the handle before this returns it.
    fileprivate static func install(
        _ arena: consuming ASTArena,
        _ scope: ScopeNode,
        slot: UInt32,
        sparing scratch: consuming ASTBuilder.Scratch,
        _ parserBuffers: consuming ParserBuffers
    ) -> JSC.ParsedRootHandle {
        var spare = Self.spare(scratch)
        var spareParser = Self.spare(parserBuffers)
        var pending = Optional(arena)
        // Moved in with one take each: a swap with the table's empty spare copies each value three times.
        return liveRoots.withLock { table in
            if table.spareScratch == nil {
                table.spareScratch = spare.take()
            }
            if table.spareParserBuffers == nil {
                table.spareParserBuffers = spareParser.take()
            }
            table.slots[Int(slot)].cell.state
                .withLock { state in
                    precondition(state.scope == nil && state.arena == nil, "a reserved slot's cell is empty")
                    state.arena = pending.take()
                    state.scope = scope
                    state.generation = table.slots[Int(slot)].generation
                }
            return JSC.ParsedRootHandle(index: slot, generation: table.slots[Int(slot)].generation)
        }
    }

    /// The cell of the root a handle names; the root stays live until the handle is released.
    private static func cell(_ handle: JSC.ParsedRootHandle) -> ParsedRootCell {
        liveRoots.withLock { table in
            let slot = Int(handle.index)
            precondition(table.slots[slot].generation == handle.generation, "a parsed root is read after it is released")
            return table.slots[slot].cell
        }
    }

    /// Lends the arena and the scope node of the root a handle names to `body`, in its cell and under the cell's lock
    /// for the length of the call: the table's lock is not held while `body` runs, and one reader at a time reads a
    /// root.
    static func withRoot<Result>(
        _ handle: JSC.ParsedRootHandle,
        _ body: (inout ASTArena, ScopeNode) -> Result
    ) -> Result {
        let rootCell = cell(handle)
        return rootCell.state.withLock { state in
            guard state.generation == handle.generation, let scope = state.scope, state.arena != nil else {
                preconditionFailure("a parsed root is read after it is released")
            }
            // Unwrapped in place, so that the arena is read where it lies rather than moved out of the cell and back.
            // swift-format-ignore: NeverForceUnwrap
            return body(&state.arena!, scope)
        }
    }

    /// The one release of the root a handle names (`jscReleaseParsedRoot`, ParserEntry.swift).
    ///
    /// The cell keeps the arena, for the next parse to empty, when fewer than `maximumSpareArenaCount` free cells keep
    /// one, and frees it otherwise; the slot is free for the next parse only once its cell is emptied of its root, under
    /// the cell's lock. A slot whose generation wrapped is retired, its cell emptied of its arena too.
    static func release(_ handle: JSC.ParsedRootHandle) {
        precondition(handle.index != 0)
        let (cell, retired, claimedArenaKeeping) = liveRoots.withLock { table in
            let index = Int(handle.index)
            precondition(table.slots[index].generation == handle.generation, "a parsed root is released once")
            table.slots[index].generation &+= 1
            let retired = table.slots[index].generation == 0
            return (table.slots[index].cell, retired, !retired && table.claimArenaKeeping())
        }
        let keptArena = cell.state.withLock { state in
            state.release(keepingArena: claimedArenaKeeping)
        }
        if !retired {
            liveRoots.withLock { table in
                if claimedArenaKeeping && !keptArena {
                    table.releaseArenaKeepingClaim()
                }
                table.freeSlot(handle.index, keepingArena: keptArena)
            }
        }
    }

    // MARK: Spare arenas

    // The C++ ParserArena allocates one pool per parse and frees it with the tree; a Swift arena allocates a buffer per
    // node family it uses, so a run of small parses (a function compiled at its first call, a failing eval) would pay
    // a dozen allocations and frees each. A few free cells keep their released roots' arenas, emptied, for the next
    // parses to reserve their slots.

    /// How many free cells keep an arena, and the largest arena or builder scratch kept: what stays allocated between
    /// parses is at most this many arenas and the table's failed-parse arena, scratch and parser buffers, each at most
    /// this size, and `jscReleaseSpareParseArenas` frees it.
    static let maximumSpareArenaCount = 2
    static let maximumSpareArenaBytes = 1 << 20

    /// A failed parse's end: its arena goes to the table's failed-parse arena when that is empty, or else back to the
    /// cell of the slot it reserved (or is freed, as `release` does), in either place for the next parse to empty; the
    /// slot goes to the free list, and its builder scratch and parser buffers to the table's spares.
    ///
    /// When the table keeps the arena, the whole end is one section of the table's lock, and no cell's lock is taken.
    /// Otherwise the slot's cell is read in that section and, when it keeps the arena, locked after the table's lock
    /// is given up; the slot is freed in a second section. An arena nothing keeps is freed after the locks are given
    /// up.
    static func recycle(
        _ arena: consuming ASTArena,
        _ scratch: consuming ASTBuilder.Scratch,
        _ parserBuffers: consuming ParserBuffers,
        slot: UInt32
    ) {
        let fits = arena.reservedBytes <= maximumSpareArenaBytes
        var spare = Self.spare(scratch)
        var spareParser = Self.spare(parserBuffers)
        // Taken once on each path: into the table in its section, into the cell in the cell's, or freed at the end.
        var pending = Optional(arena)
        let keeper = liveRoots.withLock { table -> FailedParseArenaKeeper in
            if table.spareScratch == nil {
                swap(&table.spareScratch, &spare)
            }
            if table.spareParserBuffers == nil {
                swap(&table.spareParserBuffers, &spareParser)
            }
            if fits && table.failedParseArena == nil {
                table.failedParseArena = pending.take()
                table.freeSlot(slot, keepingArena: false)
                return .keptByTable
            }
            guard fits && table.claimArenaKeeping() else {
                return .free
            }
            return .keepIn(table.slots[Int(slot)].cell)
        }
        switch keeper {
        case .keptByTable:
            return
        case .keepIn(let cell):
            cell.state.withLock { state in
                precondition(state.scope == nil && state.arena == nil, "a reserved slot's cell is empty")
                state.arena = pending.take()
            }
            liveRoots.withLock { table in
                table.freeSlot(slot, keepingArena: true)
            }
        case .free:
            liveRoots.withLock { table in
                table.freeSlot(slot, keepingArena: false)
            }
            // Freed here, after the locks are given up, when nothing keeps it.
            _ = consume pending
        }
    }

    /// Where the table's section of `recycle` puts a failed parse's arena: in the table, which took it in that
    /// section; in the slot's cell, which takes it in its own section; or nowhere, so that it is freed.
    private enum FailedParseArenaKeeper {
        case keptByTable
        case keepIn(ParsedRootCell)
        case free
    }

    /// A parser's buffers emptied for the table, or nil (freed here) when they are larger than the table keeps.
    private static func spare(_ buffers: consuming ParserBuffers) -> ParserBuffers? {
        guard buffers.reservedBytes <= maximumSpareArenaBytes else {
            return nil
        }
        buffers.removeAll()
        return buffers
    }

    /// A builder scratch emptied for the table, or nil (freed here) when it is larger than the table keeps.
    private static func spare(_ scratch: consuming ASTBuilder.Scratch) -> ASTBuilder.Scratch? {
        guard scratch.reservedBytes <= maximumSpareArenaBytes else {
            return nil
        }
        scratch.removeAll()
        return scratch
    }

    /// Frees the arenas free cells keep, the table's failed-parse arena and kept scratch, and every cell's generator
    /// scratch (`jscReleaseSpareParseArenas`, ParserEntry.swift).
    ///
    /// The lock order: a cell's lock may be taken while the table's is held (`ASTBuilder(reservingFor:parser:)` and
    /// `install` do), and the table's lock is never taken while a cell's is held: a reader, a generator included, holds
    /// its cell's lock and takes no other, and every other site gives up one lock before taking the other. Here each
    /// cell's lock is taken after the table's is given up, so that the table's section does not wait on a generator. A
    /// cell whose slot does not keep an arena holds none while it is free or reserved, so a parse takes a cell's lock
    /// before its root goes in only for a cell that keeps one.
    static func releaseSpareArenas() {
        var scratch: ASTBuilder.Scratch? = nil
        var parserBuffers: ParserBuffers? = nil
        var failedParseArena: ASTArena? = nil
        let cells = liveRoots.withLock { table in
            swap(&table.spareScratch, &scratch)
            swap(&table.spareParserBuffers, &parserBuffers)
            swap(&table.failedParseArena, &failedParseArena)
            // The free cells stay counted as keeping arenas until the next parses reserve them, so that releases
            // meanwhile keep no new ones.
            var cells = UniqueArray<ParsedRootCell>()
            cells.reserveCapacity(table.slots.count)
            for slot in table.slots.indices {
                cells.append(table.slots[slot].cell)
            }
            return cells
        }
        // Freed here, after the table's lock is given up.
        scratch = nil
        parserBuffers = nil
        failedParseArena = nil
        for index in cells.indices {
            cells[index].state
                .withLock { state in
                    // A free cell's arena; a live cell's is its root's, and a reserved cell's is in its builder.
                    if state.scope == nil {
                        state.arena = nil
                    }
                    state.generatorScratch = GeneratorScratch()
                }
        }
    }

    // MARK: The generator scratch

    // A generator's tables of plain values (GeneratorScratch) are allocated per table it touches; a root's cell keeps
    // the last generator's, emptied, for the next generator of a root in that cell, as a free cell keeps an arena for
    // the next parse. It is lent to the generator in place with the root, under the cell's lock, so it is never moved.

    /// The largest scratch a cell keeps: a generator of a larger function frees its own.
    static let maximumSpareGeneratorScratchBytes = 1 << 18

    /// Lends the arena and scope node of the root a handle names and its cell's generator scratch to `body`, as
    /// `withRoot` lends the root; the scratch is emptied after `body`, or freed when it is larger than a cell keeps.
    static func withRootAndGeneratorScratch<Result>(
        _ handle: JSC.ParsedRootHandle,
        _ body: (inout ASTArena, ScopeNode, inout GeneratorScratch) -> Result
    ) -> Result {
        let rootCell = cell(handle)
        return rootCell.state.withLock { state in
            state.lend(generation: handle.generation, body)
        }
    }
}

// MARK: Reserving the buffers

extension ASTBuilder {
    /// A builder for a parse of `sourceLength` characters, with a slot for its root.
    ///
    /// The builder gets the arena the slot's cell keeps (or, when it keeps none, the table's failed-parse arena, or a
    /// new one), emptied, and the table's kept builder scratch; `parserBuffers`, which the caller makes empty, gets the
    /// table's kept parser buffers when it keeps some. What the table keeps is taken under its lock, and the cell's
    /// arena under the cell's lock inside it.
    ///
    /// The arena and the scratch go into the builder where it is made, and the parser buffers where the caller
    /// holds them, rather than through a value that holds all three. Each is taken out of the table once: a swap
    /// with an empty local copies each value three times.
    init(reservingFor sourceLength: Int, parser parserBuffers: inout ParserBuffers) {
        var keptScratch: Scratch? = nil
        var reservedIndex: UInt32 = 0
        // Returned out of the table's section, so that it is moved into the builder once.
        let keptArena = liveRoots.withLock { table -> ASTArena? in
            keptScratch = table.spareScratch.take()
            switch table.spareParserBuffers.take() {
            case .some(let kept):
                parserBuffers = kept
            case .none:
                break
            }
            let reserved = table.reserveSlot()
            reservedIndex = reserved.index
            guard reserved.cellKeepsArena else {
                return table.failedParseArena.take()
            }
            return table.slots[Int(reserved.index)].cell.state.withLock { $0.takeKeptArena() }
        }
        slot = reservedIndex
        switch consume keptArena {
        case .some(let kept):
            arena = kept
        case .none:
            arena = ASTArena()
        }
        switch keptScratch.take() {
        case .some(let kept):
            scratch = kept
        case .none:
            scratch = Scratch()
        }
        // The one emptying of a kept arena: neither `release` nor `recycle` empties it.
        arena.removeAll(sourceLength: sourceLength)
    }
}

// MARK: Making the root

/// What the parse knows of the root when it ends.
struct ParsedRootDescription {
    var kind: JSC.JSParseRootKind
    var startLocation: JSC.JSTokenLocation
    var endLocation: JSC.JSTokenLocation
    var source: JSC.JSParseExtent
    var sourceElements: SourceElementsID?
    /// A function root's parameters (an index into the builder's parameter lists), and its name and mode.
    var parameters: Int?
    var calleeName: JSC.JSParseIdentifier
    var functionMode: JSC.FunctionMode
    var rootScope: JSC.JSParseScope
    var features: JSC.CodeFeatures
    var lexicallyScopedFeatures: JSC.LexicallyScopedFeatures
    var innerArrowFunctionFeatures: JSC.InnerArrowFunctionCodeFeatures
    var usedPrivateNameCount: UInt32
}

extension ASTBuilder {
    /// The end of a successful parse: moves the root scope's environments to the parsed root's storage, makes the
    /// root's scope node and takes the arena, which the builder gives up.
    ///
    /// What the C++ `ParsedRoot` is made from goes in `result`: the handle, the values its readers read and the
    /// function metadata of a program that is one function expression or declaration (BuiltinExecutables, the Function
    /// constructor).
    consuming func makeParsedRoot(
        _ facade: inout JSC.JSParseFacade,
        _ description: ParsedRootDescription,
        sparing parserBuffers: consuming ParserBuffers,
        into result: inout JSC.JSParseResult
    ) {
        let rootScope = facade.adoptRootScope(description.rootScope)
        let functionStack = adoptRootFunctionStack(&facade, count: rootScope.functionCount)
        let kind: ScopeNode.Kind
        switch description.kind {
        case .Program:
            kind = .program
        case .Eval:
            kind = .eval
        case .ModuleProgram:
            kind = .moduleProgram(.init(moduleScopeData: ModuleScopeDataHandle(index: facade.addModuleScopeData())))
        case .Function:
            let parameters = finishParameters(description.parameters) ?? ParameterRange()
            kind = .function(
                .init(identifier: description.calleeName, functionMode: description.functionMode, parameters: parameters)
            )
        @unknown default:
            preconditionFailure("not a root kind")
        }
        var scope = ScopeNode(
            start: description.startLocation,
            end: description.endLocation,
            source: description.source,
            statements: description.sourceElements,
            varDeclarations: VariableEnvironmentHandle(index: rootScope.varDeclarations),
            functionStack: functionStack,
            lexicalVariables: VariableEnvironmentHandle(index: rootScope.lexicalVariables),
            features: description.features,
            lexicallyScopedFeatures: description.lexicallyScopedFeatures,
            innerArrowFunctionCodeFeatures: description.innerArrowFunctionFeatures,
            kind: kind
        )
        scope.usedPrivateNameCount = description.usedPrivateNameCount
        scope.header.endOffset = Int32(bitPattern: description.endLocation.startOffset)
        scope.header.startOffset = Int32(bitPattern: description.endLocation.startOffset)

        result.rootInfo.features = scope.features
        result.rootInfo.lexicallyScopedFeatures = scope.lexicallyScopedFeatures
        result.rootInfo.hasCapturedVariables = facade.environmentHasCapturedVariables(rootScope.varDeclarations)
        result.rootInfo.usedPrivateNameCount = scope.usedPrivateNameCount
        if let function = ParsedRootSwift.singleFunctionExpression(arena, scope) {
            result.singleFunctionExpression = .init(function.index)
        }
        if let function = ParsedRootSwift.singleFunctionDeclaration(arena, scope) {
            result.singleFunctionDeclaration = .init(function.index)
        }
        result.rootHandle = ParsedRootSwift.install(arena, scope, slot: slot, sparing: scratch, parserBuffers)
    }

    /// The root scope's function declarations, as the facade's table has them: the parsed root's storage takes the
    /// first `count` entries it was given (`adoptRootScope` registers them).
    private mutating func adoptRootFunctionStack(
        _ facade: inout JSC.JSParseFacade,
        count: UInt32
    ) -> FunctionStackRange {
        arena.makeFunctionStack(count: count) {
            FunctionMetadataHandle(index: facade.adoptRootFunction($0))
        }
    }
}

// MARK: The module root

extension ParsedRootSwift {
    /// The walk of `ModuleProgramNode::analyzeModule` and `ModuleAnalyzer::analyze` (ModuleAnalyzer.cpp): reports
    /// each of the module's declarations to the sink, in order, straight from the arena's lists, then the root's
    /// environments.
    ///
    /// False when a declaration's import attributes fail, with the sink holding the error. The module's variable
    /// environments and `ModuleScopeData` are C++ state the sink reads through the indices it is given.
    static func analyzeModule(
        _ arena: borrowing ASTArena,
        _ scope: ScopeNode,
        _ sink: inout JSC.JSModuleAnalysisSink
    ) -> Bool {
        guard case .moduleProgram(let module) = scope.kind else {
            preconditionFailure("the module analyzer reads a module's parsed root")
        }
        let analyzed = arena.analyzeModule(scope) { _, statement in
            Self.analyze(statement.kind, arena, &sink)
        }
        guard analyzed else {
            return false
        }
        sink.setRootEnvironments(scope.varDeclarations.index, scope.lexicalVariables.index, module.moduleScopeData.index)
        return true
    }

    // @cxx-comment: ImportDeclarationNode::analyzeModule and its siblings.
    private static func analyze(
        _ kind: StatementKind,
        _ arena: borrowing ASTArena,
        _ sink: inout JSC.JSModuleAnalysisSink
    ) -> Bool {
        switch kind {
        case .importDeclaration(let declaration):
            appendAttributes(declaration.attributes, arena, &sink)
            guard sink.importDeclaration(moduleName(declaration.moduleName, arena), declaration.type == .deferred) else {
                return false
            }
            forEachItem(declaration.specifiers, arena) { kind in
                guard case .importSpecifier(let imported, let local) = kind else {
                    preconditionFailure("not an import specifier")
                }
                sink.importSpecifier(imported, local)
            }
        case .exportAllDeclaration(let declaration):
            appendAttributes(declaration.attributes, arena, &sink)
            return sink.exportAllDeclaration(moduleName(declaration.moduleName, arena))
        case .exportDefaultDeclaration, .exportLocalDeclaration:
            break
        case .exportNamedDeclaration(let declaration):
            guard let moduleName = declaration.moduleName.map({ moduleName($0, arena) }) else {
                return true
            }
            appendAttributes(declaration.attributes, arena, &sink)
            guard sink.exportNamedDeclaration(moduleName) else {
                return false
            }
            forEachItem(declaration.specifiers, arena) { kind in
                guard case .exportSpecifier(let local, let exported) = kind else {
                    preconditionFailure("not an export specifier")
                }
                sink.exportSpecifier(local, exported)
            }
        default:
            preconditionFailure("a module's top-level statements are module declarations")
        }
        return true
    }

    private static func forEachItem(
        _ list: ModuleItemList,
        _ arena: borrowing ASTArena,
        _ body: (ModuleItemNode.Kind) -> Void
    ) {
        var next = list.head
        while let id = next {
            let item = arena[id]
            body(item.kind)
            next = item.next
        }
    }

    private static func moduleName(_ id: ModuleItemID, _ arena: borrowing ASTArena) -> JSC.JSParseIdentifier {
        guard case .moduleName(let name) = arena[id].kind else {
            preconditionFailure("not a module name")
        }
        return name
    }

    private static func appendAttributes(
        _ list: ModuleItemList,
        _ arena: borrowing ASTArena,
        _ sink: inout JSC.JSModuleAnalysisSink
    ) {
        forEachItem(list, arena) { kind in
            guard case .importAttribute(let key, let value) = kind else {
                preconditionFailure("not an import attribute")
            }
            sink.appendAttribute(key, value)
        }
    }
}
