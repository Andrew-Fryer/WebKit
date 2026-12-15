// Copyright (C) 2015-2023 Apple Inc. All rights reserved.
// Copyright (C) 2005-2024 Apple Inc. All rights reserved.
// Copyright (C) 2010 Patrick Gansterer <paroga@paroga.com>
// Copyright (C) 2008 David Levin <levin@chromium.org>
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
// THE POSSIBILITY OF SUCH DAMAGE.

// FIXME: Use one generic type when Swift specializes a generic type's metadata at compile time rather than making it at run time on first use.
/// A set of integers that iterates in the order WTF::HashSet<Element> iterates.
///
/// The content extension compiler's output depends on that order where it iterates a set. This has the operations
/// those sets use: insertion, lookup, copy and iteration. OrderedUInt32Set, OrderedUInt64Set and
/// NoncopyableOrderedUInt64Set store it for each element type.
///
/// The compiler's sets own their tables alone, so they are not copyable: a copy is made with `copy()`, as WTF's copy
/// constructor makes one, and the elements are visited with `forEachElement(_:)`. The matcher's OrderedUInt64Set is
/// copied by assignment, which keeps its iteration order, and is a Sequence.
protocol OrderedIntegerSet: ~Copyable {
    associatedtype Element: FixedWidthInteger & UnsignedInteger
    associatedtype Table: OrderedIntegerSetTable & ~Copyable where Table.Element == Element
    associatedtype SpareTables: OrderedIntegerSetSpareTables & ~Copyable where SpareTables.Table == Table

    /// An empty set, with no table.
    static func makeEmpty() -> Self

    // One table, as WTF's, holding each key plus one: 0 is the empty slot, so Element.max cannot be stored. No caller
    // reaches it: node identifiers stay far below it, and action keys keep their top bits clear (ActionFlagMask).
    var keys: Table { get set }
    var count: Int { get set }

    /// The table's slots, read in place: the protocol's `keys` is read through an accessor whose borrow ends with the
    /// expression.
    var slots: Span<Element> {
        @_lifetime(borrow self)
        borrowing get
    }

    /// Called as an insertion adds an element, with the element's table hash.
    ///
    /// A set that keeps a hash of its elements adds to it here. A copy calls it for each element it copies; rehashes
    /// move elements without calling it.
    mutating func elementWasInserted(hash: Int)
}

/// The table of an `OrderedIntegerSet`: an Array for a set copied by assignment, a UniqueArray for one that owns its
/// table alone.
protocol OrderedIntegerSetTable: ~Copyable {
    associatedtype Element: FixedWidthInteger & UnsignedInteger

    /// A table of no slots, which allocates nothing.
    static func makeEmpty() -> Self

    /// A table of `tableSize` empty slots.
    static func withEmptySlots(_ tableSize: Int) -> Self

    var count: Int { get }
    var isEmpty: Bool { get }
    var span: Span<Element> {
        @_lifetime(borrow self)
        borrowing get
    }

    /// `mutableSpan`, returned rather than yielded: through a property requirement, a generic caller's
    /// `var slots = table.mutableSpan` is rejected, as the table's span "is borrowed and cannot be consumed".
    // FIXME: Make this a property requirement when a generic caller can take a mutable span from one.
    @_lifetime(&self)
    mutating func mutableSlots() -> MutableSpan<Element>
}

extension Array: OrderedIntegerSetTable where Element: FixedWidthInteger & UnsignedInteger {
    /// Built from `repeatElement`, whose specialized copy allocates the storage from its cached concrete type:
    /// `Array(repeating:count:)` calls the standard library's unspecialized allocation, which looks the storage type
    /// up in the runtime's generic metadata cache at every table.
    // FIXME: Use Array(repeating:count:) when its allocation is specialized.
    static func withEmptySlots(_ tableSize: Int) -> Self {
        Self(repeatElement(0, count: tableSize))
    }

    static func makeEmpty() -> Self {
        []
    }

    @_lifetime(&self)
    mutating func mutableSlots() -> MutableSpan<Element> {
        mutableSpan
    }
}

extension UniqueArray: OrderedIntegerSetTable where Element: FixedWidthInteger & UnsignedInteger {
    static func withEmptySlots(_ tableSize: Int) -> Self {
        Self(repeating: 0, count: tableSize)
    }

    static func makeEmpty() -> Self {
        Self()
    }

    @_lifetime(&self)
    mutating func mutableSlots() -> MutableSpan<Element> {
        mutableSpan
    }
}

/// Tables that dropped sets leave, by size, for new tables of a set to reuse instead of allocating.
///
/// A reused table is cleared, so a set built from these iterates as one built without them.
protocol OrderedIntegerSetSpareTables: ~Copyable {
    associatedtype Table: OrderedIntegerSetTable & ~Copyable

    // Most tables are of the minimum size, so those are kept in a list of their own, reached without indexing the
    // list of lists.
    var minimumSizeTables: UniqueArray<Table> { get set }
    var tablesBySizeLog2: UniqueArray<UniqueArray<Table>> { get set }
}

/// An `OrderedIntegerSet` of UInt32, which iterates as WTF::HashSet<uint32_t> does.
struct OrderedUInt32Set: OrderedIntegerSet, ~Copyable {
    typealias Element = UInt32
    typealias Table = UniqueArray<UInt32>

    struct SpareTables: OrderedIntegerSetSpareTables, ~Copyable {
        typealias Table = UniqueArray<UInt32>

        var minimumSizeTables = UniqueArray<UniqueArray<UInt32>>()
        var tablesBySizeLog2 = UniqueArray<UniqueArray<UniqueArray<UInt32>>>()

        init() {
        }
    }

    var keys = UniqueArray<UInt32>()
    var count = 0

    var slots: Span<UInt32> {
        @_lifetime(borrow self)
        borrowing get {
            keys.span
        }
    }

    init() {
    }

    static func makeEmpty() -> Self {
        Self()
    }
}

/// An `OrderedIntegerSet` of UInt64, copied by assignment, which iterates as WTF::HashSet<uint64_t> does.
struct OrderedUInt64Set: OrderedIntegerSet, Sequence {
    typealias Element = UInt64
    typealias Table = [UInt64]

    /// Visits the table's slots in order.
    ///
    /// The set's iterator has its own `next()`: one shared through a protocol reads the table through the protocol's
    /// requirement, which retains and releases it at every step.
    struct Iterator: IteratorProtocol {
        let keys: [UInt64]
        var index: Int

        mutating func next() -> UInt64? {
            while index < keys.count {
                let current = index
                // `current` is below the table's count, so this cannot overflow.
                index = current + 1
                let key = keys[current]
                if key != 0 {
                    return key &- 1
                }
            }
            return nil
        }
    }

    struct SpareTables: OrderedIntegerSetSpareTables, ~Copyable {
        typealias Table = [UInt64]

        var minimumSizeTables = UniqueArray<[UInt64]>()
        var tablesBySizeLog2 = UniqueArray<UniqueArray<[UInt64]>>()

        init() {
        }
    }

    var keys: [UInt64] = []
    var count = 0

    var slots: Span<UInt64> {
        @_lifetime(borrow self)
        borrowing get {
            keys.span
        }
    }

    init() {
    }

    static func makeEmpty() -> Self {
        Self()
    }

    func makeIterator() -> Iterator {
        Iterator(keys: keys, index: 0)
    }

    /// The table's lookup, chosen over Sequence's `contains(_:)`, which visits every element.
    @inline(always)
    func contains(_ element: UInt64) -> Bool {
        tableContains(element)
    }
}

/// An `OrderedIntegerSet` of UInt64 that owns its table alone, for the compiler, and iterates as WTF::HashSet<uint64_t> does.
struct NoncopyableOrderedUInt64Set: OrderedIntegerSet, ~Copyable {
    typealias Element = UInt64
    typealias Table = UniqueArray<UInt64>

    struct SpareTables: OrderedIntegerSetSpareTables, ~Copyable {
        typealias Table = UniqueArray<UInt64>

        var minimumSizeTables = UniqueArray<UniqueArray<UInt64>>()
        var tablesBySizeLog2 = UniqueArray<UniqueArray<UniqueArray<UInt64>>>()

        init() {
        }
    }

    var keys = UniqueArray<UInt64>()
    var count = 0

    var slots: Span<UInt64> {
        @_lifetime(borrow self)
        borrowing get {
            keys.span
        }
    }

    init() {
    }

    static func makeEmpty() -> Self {
        Self()
    }
}

extension OrderedUInt64Set {
    /// An empty set with a table of `tableSize` slots, the size another set grew to; none for 0.
    init(tableSize: Int) {
        precondition(tableSize == 0 || (tableSize >= HashTableCapacity.minimumTableSize && tableSize & (tableSize - 1) == 0))
        self.init()
        if tableSize > 0 {
            keys = Table.withEmptySlots(tableSize)
        }
    }
}

extension OrderedIntegerSet where Self: ~Copyable {
    /// HashSet's initializer list constructor.
    init(_ elements: some Collection<Element>) {
        self = Self.makeEmpty()
        keys = Table.withEmptySlots(Self.bestTableSize(keyCount: elements.count))
        for element in elements {
            insert(element)
        }
    }

    @inline(always)
    mutating func elementWasInserted(hash: Int) {
    }

    /// The number of slots in the table, 0 before the first insertion.
    var tableSize: Int {
        keys.count
    }

    var isEmpty: Bool {
        count == 0
    }

    @inline(always)
    func contains(_ element: Element) -> Bool {
        tableContains(element)
    }

    /// `contains(_:)`, under a name a conformer's own `contains(_:)` can call.
    @inline(always)
    fileprivate func tableContains(_ element: Element) -> Bool {
        let slots = slots
        guard !slots.isEmpty else {
            return false
        }
        let mask = slots.count - 1
        let storedElement = element &+ 1
        var index = Self.hash(element) & mask
        var probeCount = 0
        while true {
            let key = slots[index]
            if key == 0 {
                return false
            }
            if key == storedElement {
                return true
            }
            index = HashTableHashing.nextProbeIndex(index, probeCount: &probeCount, mask: mask)
        }
    }

    /// Calls `body` with each element, in iteration order.
    @inline(always)
    func forEachElement(_ body: (Element) -> Void) {
        let slots = slots
        for index in slots.indices {
            let key = slots[index]
            if key != 0 {
                body(key &- 1)
            }
        }
    }

    /// Returns false when the set already holds `element`.
    @discardableResult
    mutating func insert(_ element: Element) -> Bool {
        if keys.isEmpty {
            rehash(tableSize: HashTableCapacity.minimumTableSize)
        }
        guard insertWithoutExpanding(element) else {
            return false
        }
        if let tableSize = expandedTableSize {
            rehash(tableSize: tableSize)
        }
        return true
    }

    /// `insert(_:)`, taking a new table from `spareTables` and keeping there the table it replaces.
    @discardableResult
    mutating func insert(_ element: Element, reusing spareTables: inout SpareTables) -> Bool {
        if keys.isEmpty {
            keys = spareTables.emptyTable(HashTableCapacity.minimumTableSize)
        }
        guard insertWithoutExpanding(element) else {
            return false
        }
        if let tableSize = expandedTableSize {
            spareTables.reclaim(rehash(into: spareTables.emptyTable(tableSize)))
        }
        return true
    }

    /// Probes and writes the table through one mutable span.
    ///
    /// The table moves out of the set for the probe: a mutable span of `keys` itself is taken through the
    /// conformance's witness, at every insertion.
    @inline(always)
    fileprivate mutating func insertWithoutExpanding(_ element: Element) -> Bool {
        precondition(element != .max, "The table holds each key plus one; 0 is the empty slot")
        var table = Table.makeEmpty()
        swap(&table, &keys)
        defer {
            swap(&table, &keys)
        }
        let storedElement = element &+ 1
        var slots = table.mutableSlots()
        let mask = slots.count - 1
        let hash = Self.hash(element)
        var index = hash & mask
        var probeCount = 0
        while true {
            let key = slots[index]
            if key == 0 {
                break
            }
            if key == storedElement {
                return false
            }
            index = HashTableHashing.nextProbeIndex(index, probeCount: &probeCount, mask: mask)
        }
        slots[index] = storedElement
        count += 1
        elementWasInserted(hash: hash)
        return true
    }

    /// The size of the table the set rehashes into after an insertion, or nil when it keeps its table.
    @inline(always)
    fileprivate var expandedTableSize: Int? {
        guard Self.shouldExpand(keyCount: count, tableSize: keys.count) else {
            return nil
        }
        return HashTableCapacity.expandedTableSize(keyCount: count, tableSize: keys.count)
    }

    mutating func formUnion(_ elements: some Sequence<Element>) {
        for element in elements {
            insert(element)
        }
    }

    /// `formUnion(_:)` over the elements of a span.
    mutating func formUnion(_ elements: Span<Element>) {
        for index in elements.indices {
            insert(elements[index])
        }
    }

    /// `formUnion(_:)`, taking new tables from `spareTables` as `insert(_:reusing:)` does.
    mutating func formUnion(_ elements: some Sequence<Element>, reusing spareTables: inout SpareTables) {
        for element in elements {
            insert(element, reusing: &spareTables)
        }
    }

    /// `formUnion(_:reusing:)` over the elements of a span, which reads them without retaining their storage.
    mutating func formUnion(_ elements: Span<Element>, reusing spareTables: inout SpareTables) {
        for index in elements.indices {
            insert(elements[index], reusing: &spareTables)
        }
    }

    /// HashSet's copy constructor.
    ///
    /// The copy is sized for its count, so it can iterate in a different order from the original.
    func copy() -> Self {
        guard count > 0 else {
            return Self.makeEmpty()
        }
        return copy(into: Table.withEmptySlots(Self.bestTableSize(keyCount: count)))
    }

    /// `copy()`, taking the copy's table from `spareTables`.
    func copy(reusingTablesOf spareTables: inout SpareTables) -> Self {
        guard count > 0 else {
            return Self.makeEmpty()
        }
        return copy(into: spareTables.emptyTable(Self.bestTableSize(keyCount: count)))
    }

    /// A copy whose table is `table`, an empty table sized for the count.
    private func copy(into table: consuming Table) -> Self {
        var result = Self.makeEmpty()
        do {
            var newSlots = table.mutableSlots()
            let oldSlots = slots
            for index in oldSlots.indices {
                let storedElement = oldSlots[index]
                if storedElement != 0 {
                    result.elementWasInserted(hash: Self.reinsert(storedElement &- 1, into: &newSlots))
                }
            }
        }
        result.keys = table
        result.count = count
        return result
    }

    @inline(always)
    private static func hash(_ element: Element) -> Int {
        Int(HashTableHashing.intHash(UInt64(element)))
    }

    private static func shouldExpand(keyCount: Int, tableSize: Int) -> Bool {
        HashTableCapacity.shouldExpand(keyCount: keyCount, tableSize: tableSize)
    }

    fileprivate static func bestTableSize(keyCount: Int) -> Int {
        HashTableCapacity.bestTableSize(keyCount: keyCount)
    }

    /// Puts `element`, which `slots` does not hold, in the first empty slot of its probe, and returns its table hash.
    @inline(always)
    private static func reinsert(_ element: Element, into slots: inout MutableSpan<Element>) -> Int {
        let mask = slots.count - 1
        let hash = Self.hash(element)
        var index = hash & mask
        var probeCount = 0
        while slots[index] != 0 {
            index = HashTableHashing.nextProbeIndex(index, probeCount: &probeCount, mask: mask)
        }
        slots[index] = element &+ 1
        return hash
    }

    private mutating func rehash(tableSize: Int) {
        _ = rehash(into: Table.withEmptySlots(tableSize))
    }

    /// Moves the elements into `newKeys`, an empty table, and returns the table they were in.
    fileprivate mutating func rehash(into newKeys: consuming Table) -> Table {
        var table = newKeys
        do {
            var newSlots = table.mutableSlots()
            let oldSlots = slots
            for index in oldSlots.indices {
                let storedElement = oldSlots[index]
                if storedElement != 0 {
                    _ = Self.reinsert(storedElement &- 1, into: &newSlots)
                }
            }
        }
        swap(&table, &keys)
        return table
    }
}

extension OrderedIntegerSetSpareTables where Self: ~Copyable {
    /// Keeps the table of `set`.
    mutating func reclaim<HashSet: OrderedIntegerSet & ~Copyable>(_ set: consuming HashSet) where HashSet.Table == Table {
        var table = Table.makeEmpty()
        swap(&table, &set.keys)
        reclaim(table)
    }

    fileprivate mutating func reclaim(_ table: consuming Table) {
        guard !table.isEmpty else {
            return
        }
        if table.count == HashTableCapacity.minimumTableSize {
            Self.append(table, to: &minimumSizeTables)
            return
        }
        let sizeLog2 = table.count.trailingZeroBitCount
        while tablesBySizeLog2.count <= sizeLog2 {
            tablesBySizeLog2.append(UniqueArray())
        }
        Self.append(table, to: &tablesBySizeLog2[sizeLog2])
    }

    /// Appends `table` to `tables`, giving an empty list the first capacity of WTF::Vector, 16 elements: the lists
    /// start empty for each compile, and from one element they would grow four more times to reach 16.
    private static func append(_ table: consuming Table, to tables: inout UniqueArray<Table>) {
        if tables.capacity == 0 {
            tables.reserveCapacity(16)
        }
        tables.append(table)
    }

    fileprivate mutating func emptyTable(_ tableSize: Int) -> Table {
        if tableSize == HashTableCapacity.minimumTableSize {
            guard var table = minimumSizeTables.popLast() else {
                return Table.withEmptySlots(tableSize)
            }
            clear(&table)
            return table
        }
        let sizeLog2 = tableSize.trailingZeroBitCount
        guard sizeLog2 < tablesBySizeLog2.count, var table = tablesBySizeLog2[sizeLog2].popLast() else {
            return Table.withEmptySlots(tableSize)
        }
        clear(&table)
        return table
    }

    private func clear(_ table: inout Table) {
        var slots = table.mutableSlots()
        for index in slots.indices {
            slots[index] = 0
        }
    }
}

// A content rule list matcher holds these sets and moves into its collection's lock.
extension OrderedUInt64Set: Sendable {}
