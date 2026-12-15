// Copyright (C) 2015 Apple Inc. All rights reserved.
// Copyright (C) 2015-2023 Apple Inc. All rights reserved.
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

// MARK: Partition

private struct Partition: ~Copyable {
    private struct SetDescriptor {
        var start: Int
        var size: Int
        var markedCount = 0

        // A set lies inside the partition's elements and its marked elements inside the set, so neither sum can wrap.

        var indexAfterMarkedElements: Int {
            start &+ markedCount
        }

        var end: Int {
            start &+ size
        }
    }

    // The sets, three words each in a Vector: start, size and marked count.
    //
    // Each setter writes only the word it names.
    private struct SetTable: ~Copyable {
        private static let wordCount = 3
        private static var startOffset: Int { 0 }
        private static var sizeOffset: Int { 1 }
        private static var markedCountOffset: Int { 2 }

        private var words = UInt32Vector()

        var count: Int {
            words.count / Self.wordCount
        }

        mutating func reserveCapacity(_ setCount: Int) {
            words.reserveCapacity(setCount * Self.wordCount)
        }

        mutating func append(_ set: SetDescriptor) {
            words.append(UInt32(set.start))
            words.append(UInt32(set.size))
            words.append(UInt32(set.markedCount))
        }

        @inline(always)
        subscript(index: Int) -> SetDescriptor {
            let set = words.span.extracting(index * Self.wordCount..<(index + 1) * Self.wordCount)
            return SetDescriptor(
                start: Int(set[Self.startOffset]),
                size: Int(set[Self.sizeOffset]),
                markedCount: Int(set[Self.markedCountOffset])
            )
        }

        @inline(always)
        func start(at index: Int) -> Int {
            Int(words[index * Self.wordCount + Self.startOffset])
        }

        @inline(always)
        mutating func setStart(_ start: Int, at index: Int) {
            words[index * Self.wordCount + Self.startOffset] = UInt32(start)
        }

        @inline(always)
        mutating func setSize(_ size: Int, at index: Int) {
            words[index * Self.wordCount + Self.sizeOffset] = UInt32(size)
        }

        @inline(always)
        mutating func setMarkedCount(_ markedCount: Int, at index: Int) {
            words[index * Self.wordCount + Self.markedCountOffset] = UInt32(markedCount)
        }
    }

    // List of sets.
    private var sets = SetTable()

    // All the element indices such that two elements of the same set never have a element of a different set between them.
    private var partitionedElements = UInt32Vector()

    // Map elementIndex->position in the partitionedElements.
    private var elementPositionInPartitionedNodes = UInt32Vector()

    // Map elementIndex->SetIndex.
    private var elementToSetMap = UInt32Vector()

    // List of sets with any marked node. Each set can appear at most once.
    private var setsMarkedInCurrentGeneration = UInt32Vector()

    init() {
    }

    init(size: Int) {
        guard size > 0 else {
            return
        }
        // Each set holds at least one element, so the sets never outnumber the elements.
        sets.reserveCapacity(size)
        partitionedElements = UInt32Vector(0..<UInt32(size))
        elementPositionInPartitionedNodes = UInt32Vector(0..<UInt32(size))
        elementToSetMap = UInt32Vector(repeating: 0, count: size)
        sets.append(SetDescriptor(start: 0, size: size))
    }

    var setCount: Int {
        sets.count
    }

    /// Places every element, given each element's position in the partition and its set, after the sets are added.
    mutating func setElementsUnchecked(positionsInPartition: consuming UInt32Vector, setIndices: consuming UInt32Vector) {
        assert(positionsInPartition.count == setIndices.count)
        var partitionedElements = UInt32Vector(repeating: 0, count: positionsInPartition.count)
        do {
            var elements = partitionedElements.mutableSpan
            for elementIndex in positionsInPartition.indices {
                elements[Int(positionsInPartition[elementIndex])] = UInt32(elementIndex)
            }
        }
        self.partitionedElements = partitionedElements
        elementPositionInPartitionedNodes = positionsInPartition
        elementToSetMap = setIndices
    }

    mutating func addSetUnchecked(start: Int, size: Int) {
        sets.append(SetDescriptor(start: start, size: size))
    }

    mutating func markElementInCurrentGeneration(_ elementIndex: Int) {
        markElementsInCurrentGeneration(count: 1) { _ in elementIndex }
    }

    /// Marks each element in turn; the tables are borrowed once for all of them.
    mutating func markElementsInCurrentGeneration(count: Int, _ element: (Int) -> Int) {
        let elementToSetMap = elementToSetMap.span
        var partitionedElements = partitionedElements.mutableSpan
        var elementPositionInPartitionedNodes = elementPositionInPartitionedNodes.mutableSpan
        for i in 0..<count {
            let elementIndex = element(i)
            // Swap the node with the first unmarked node.
            let setIndex = Int(elementToSetMap[elementIndex])
            let elementPositionInPartition = Int(elementPositionInPartitionedNodes[elementIndex])
            let set = sets[setIndex]
            assert(elementPositionInPartition >= set.start)
            assert(elementPositionInPartition < set.end)

            let firstUnmarkedElementPositionInPartition = set.indexAfterMarkedElements
            assert(firstUnmarkedElementPositionInPartition >= set.start)
            assert(firstUnmarkedElementPositionInPartition < set.end)

            // Swap the nodes in the set.
            let firstUnmarkedElement = Int(partitionedElements[firstUnmarkedElementPositionInPartition])
            partitionedElements[firstUnmarkedElementPositionInPartition] = UInt32(elementIndex)
            partitionedElements[elementPositionInPartition] = UInt32(firstUnmarkedElement)

            // Update their index.
            elementPositionInPartitionedNodes[elementIndex] = UInt32(firstUnmarkedElementPositionInPartition)
            elementPositionInPartitionedNodes[firstUnmarkedElement] = UInt32(elementPositionInPartition)

            if set.markedCount == 0 {
                assert(
                    !setsMarkedInCurrentGeneration.span.indices.contains {
                        setsMarkedInCurrentGeneration[$0] == UInt32(setIndex)
                    }
                )
                setsMarkedInCurrentGeneration.append(UInt32(setIndex))
            }
            // The element was unmarked, so the count stays at most the set's size and cannot overflow.
            sets.setMarkedCount(set.markedCount + 1, at: setIndex)
        }
    }

    @discardableResult
    mutating func refineGeneration() -> Range<Int> {
        let firstNewSetIndex = sets.count
        for position in setsMarkedInCurrentGeneration.indices {
            let setIndex = Int(setsMarkedInCurrentGeneration[position])
            let setDescriptor = sets[setIndex]
            if setDescriptor.markedCount == setDescriptor.size {
                // Everything is marked, there is nothing to refine.
                sets.setMarkedCount(0, at: setIndex)
                continue
            }

            // Here the marked count is below the set's size, which is below the count of a [UInt32], so none of this
            // arithmetic can wrap.
            let newSet: SetDescriptor
            if setDescriptor.markedCount &* 2 <= setDescriptor.size {
                // Less than half of the nodes have been marked.
                newSet = SetDescriptor(start: setDescriptor.start, size: setDescriptor.markedCount)
                sets.setStart(setDescriptor.indexAfterMarkedElements, at: setIndex)
            } else {
                newSet = SetDescriptor(
                    start: setDescriptor.indexAfterMarkedElements,
                    size: setDescriptor.size &- setDescriptor.markedCount
                )
            }
            sets.setSize(setDescriptor.size &- newSet.size, at: setIndex)
            sets.setMarkedCount(0, at: setIndex)

            let newSetIndex = UInt32(sets.count)
            sets.append(newSet)
            let newSetElements = partitionedElements.span.extracting(newSet.start..<newSet.end)
            var elementToSetMap = elementToSetMap.mutableSpan
            for position in newSetElements.indices {
                elementToSetMap[Int(newSetElements[position])] = newSetIndex
            }
        }
        setsMarkedInCurrentGeneration.removeAll()
        return firstNewSetIndex..<sets.count
    }

    @_lifetime(borrow self)
    func elements(inSet setIndex: Int) -> Span<UInt32> {
        let set = sets[setIndex]
        return partitionedElements.span.extracting(set.start..<set.end)
    }

    // Index of the set containing the Node.
    func setIndex(ofElement elementIndex: Int) -> Int {
        Int(elementToSetMap[elementIndex])
    }

    // NodeIndex of the first element in the set.
    func firstElement(inSet setIndex: Int) -> Int {
        Int(partitionedElements[sets.start(at: setIndex)])
    }
}

// MARK: FullGraphPartition

private struct FullGraphPartition: ~Copyable {
    private let flattenedTransitionsStartOffsetPerNode: UInt32Vector
    private let flattenedTransitionsSizePerNode: UInt32Vector
    private let flattenedTransitionSources: UInt32Vector
    private var nodePartition: Partition
    private var transitionPartition: Partition
    private var nextTransitionSetToProcess = 0

    init(_ dfa: borrowing DFA) {
        nodePartition = Partition(size: dfa.nodeCount)
        var transitionPartition = Partition()

        let singularTransitions = Self.singularTransitions(of: dfa)

        // Count the number of transition for each singular range. This will give us the bucket size
        // for the transition partition, where transitions are partitioned by "symbol".
        var rangeIndexAccumulator = 0
        var nextPositionPerRange: [UInt32] = []
        nextPositionPerRange.reserveCapacity(singularTransitions.count)
        for transition in singularTransitions {
            transitionPartition.addSetUnchecked(start: rangeIndexAccumulator, size: transition.count)
            nextPositionPerRange.append(UInt32(rangeIndexAccumulator))
            rangeIndexAccumulator += transition.count
        }

        // Count the number of incoming transitions per node.
        var flattenedTransitionsStartOffsetPerNode = UInt32Vector(repeating: 0, count: dfa.nodeCount)
        let singularTransitionsFirsts = singularTransitions.map(\.first)
        do {
            var incomingTransitionCounts = flattenedTransitionsStartOffsetPerNode.mutableSpan
            for nodeIndex in dfa.nodeIndices {
                let node = dfa.node(at: nodeIndex)
                if node.isKilled {
                    continue
                }
                Self.iterateIntersections(singularTransitionsFirsts, node.transitionIndices, in: dfa) { _, transitionIndex in
                    incomingTransitionCounts[Int(dfa.transitionDestination(at: transitionIndex))] += 1
                }
            }
        }

        // Accumulate the offsets. This gives us the start position of each bucket.
        var transitionAccumulator: UInt32 = 0
        for index in flattenedTransitionsStartOffsetPerNode.indices {
            let transitionsCountForNode = flattenedTransitionsStartOffsetPerNode[index]
            flattenedTransitionsStartOffsetPerNode[index] = transitionAccumulator
            transitionAccumulator += transitionsCountForNode
        }
        let flattenedTransitionsSize = Int(transitionAccumulator)
        assert(
            flattenedTransitionsSize == rangeIndexAccumulator,
            "The number of transitions should be the same, regardless of how they are arranged in buckets."
        )

        // Next, let's fill the transition table and set up the size of each group at the same time.
        var flattenedTransitionsSizePerNode = UInt32Vector(repeating: 0, count: dfa.nodeCount)
        var flattenedTransitionSources = UInt32Vector(repeating: 0, count: flattenedTransitionsSize)
        var transitionPositionsInPartition = UInt32Vector(repeating: 0, count: flattenedTransitionsSize)
        var transitionSetIndices = UInt32Vector(repeating: 0, count: flattenedTransitionsSize)
        do {
            var sizes = flattenedTransitionsSizePerNode.mutableSpan
            var sources = flattenedTransitionSources.mutableSpan
            var positionsInPartition = transitionPositionsInPartition.mutableSpan
            var setIndices = transitionSetIndices.mutableSpan
            var nextPositions = nextPositionPerRange.mutableSpan
            for nodeIndex in dfa.nodeIndices {
                let node = dfa.node(at: nodeIndex)
                if node.isKilled {
                    continue
                }
                Self.iterateIntersections(singularTransitionsFirsts, node.transitionIndices, in: dfa) {
                    singularTransitionIndex,
                    transitionIndex in
                    let targetNodeIndex = Int(dfa.transitionDestination(at: transitionIndex))
                    let positionInFlattenedTransitions =
                        Int(flattenedTransitionsStartOffsetPerNode[targetNodeIndex] + sizes[targetNodeIndex])
                    sources[positionInFlattenedTransitions] = UInt32(nodeIndex)
                    positionsInPartition[positionInFlattenedTransitions] = nextPositions[singularTransitionIndex]
                    nextPositions[singularTransitionIndex] += 1
                    setIndices[positionInFlattenedTransitions] = UInt32(singularTransitionIndex)
                    sizes[targetNodeIndex] += 1
                }
            }
        }
        transitionPartition.setElementsUnchecked(positionsInPartition: transitionPositionsInPartition, setIndices: transitionSetIndices)

        self.flattenedTransitionsStartOffsetPerNode = flattenedTransitionsStartOffsetPerNode
        self.flattenedTransitionsSizePerNode = flattenedTransitionsSizePerNode
        self.flattenedTransitionSources = flattenedTransitionSources
        self.transitionPartition = transitionPartition
    }

    /// The ranges of characters no live node's transition starts or ends inside, each with the number of transitions
    /// that cover it, in character order: the ranges, and counts, of a range list extended with every live node's
    /// transitions.
    private static func singularTransitions(of dfa: borrowing DFA) -> [(first: UInt8, count: Int)] {
        let characterCount = Int(UInt8.max) + 1
        // One slot per character and one past the last: a fixed size, so kept inline rather than allocated per DFA.
        var coverageChanges = InlineArray<257, Int>(repeating: 0)
        var isBoundary = InlineArray<257, Bool>(repeating: false)
        for nodeIndex in dfa.nodeIndices {
            let node = dfa.node(at: nodeIndex)
            if node.isKilled {
                continue
            }
            for index in node.transitionIndices {
                let range = dfa.transitionRange(at: index)
                coverageChanges[Int(range.first)] += 1
                coverageChanges[Int(range.last) + 1] -= 1
                isBoundary[Int(range.first)] = true
                isBoundary[Int(range.last) + 1] = true
            }
        }

        // A range starts at each boundary but the last: one allocation of the size the ranges need.
        var boundaryCount = 0
        for character in 0...characterCount where isBoundary[character] {
            boundaryCount += 1
        }
        var singularTransitions: [(first: UInt8, count: Int)] = []
        singularTransitions.reserveCapacity(max(boundaryCount - 1, 0))
        var coverage = 0
        var rangeFirst: Int?
        for character in 0...characterCount where isBoundary[character] {
            if let first = rangeFirst, coverage > 0 {
                singularTransitions.append((first: UInt8(first), count: coverage))
            }
            coverage += coverageChanges[character]
            rangeFirst = character
        }
        return singularTransitions
    }

    private static func iterateIntersections(
        _ singularTransitionsFirsts: [UInt8],
        _ transitionIndices: Range<Int>,
        in dfa: borrowing DFA,
        intersectionHandler: (Int, Int) -> Void
    ) {
        assert(!singularTransitionsFirsts.isEmpty)
        var singularTransitionsFirstsIndex = 0
        for transitionIndex in transitionIndices {
            let range = dfa.transitionRange(at: transitionIndex)
            while singularTransitionsFirstsIndex < singularTransitionsFirsts.count
                && singularTransitionsFirsts[singularTransitionsFirstsIndex] != range.first
            {
                singularTransitionsFirstsIndex += 1
            }

            intersectionHandler(singularTransitionsFirstsIndex, transitionIndex)
            singularTransitionsFirstsIndex += 1

            while singularTransitionsFirstsIndex < singularTransitionsFirsts.count
                && singularTransitionsFirsts[singularTransitionsFirstsIndex] <= range.last
            {
                intersectionHandler(singularTransitionsFirstsIndex, transitionIndex)
                singularTransitionsFirstsIndex += 1
            }
        }
    }

    mutating func markNode(_ nodeIndex: Int) {
        nodePartition.markElementInCurrentGeneration(nodeIndex)
    }

    mutating func refinePartitions() {
        for smallestSetIndex in nodePartition.refineGeneration() {
            let nodes = nodePartition.elements(inSet: smallestSetIndex)
            for position in nodes.indices {
                let nodeIndex = nodes[position]
                let incomingTransitionsStartForNode = Int(flattenedTransitionsStartOffsetPerNode[Int(nodeIndex)])
                let incomingTransitionsSizeForNode = Int(flattenedTransitionsSizePerNode[Int(nodeIndex)])
                transitionPartition.markElementsInCurrentGeneration(count: incomingTransitionsSizeForNode) {
                    incomingTransitionsStartForNode + $0
                }
            }

            // We only need to split the transitions, we handle the new sets through the main loop.
            transitionPartition.refineGeneration()
        }
    }

    mutating func splitByUniqueTransitions() {
        while nextTransitionSetToProcess < transitionPartition.setCount {
            // We use the known splitters to refine the set.
            do {
                let transitions = transitionPartition.elements(inSet: nextTransitionSetToProcess)
                let sources = flattenedTransitionSources.span
                nodePartition.markElementsInCurrentGeneration(count: transitions.count) { Int(sources[Int(transitions[$0])]) }
            }
            refinePartitions()
            nextTransitionSetToProcess += 1
        }
    }

    func nodeReplacement(_ nodeIndex: Int) -> Int {
        nodePartition.firstElement(inSet: nodePartition.setIndex(ofElement: nodeIndex))
    }
}

// MARK: DFAMinimizer

enum DFAMinimizer {
    static func minimize(_ dfa: inout DFA) {
        var fullGraphPartition = FullGraphPartition(dfa)

        // Unlike traditional minimization final states can be differentiated by their action.
        // Instead of creating a single set for the final state, we partition by actions from
        // the start.
        // Each entry's actions are `actionsStart..<actionsEnd` in the DFA's actions; its final states are a list
        // linked through `nextFinalState`, from `firstFinalState` to `lastFinalState`, in the order they were found.
        var finalStateSlots = HashTableSlots()
        var actionsStart = UInt32Vector()
        var actionsEnd = UInt32Vector()
        var firstFinalState = UInt32Vector()
        var lastFinalState = UInt32Vector()
        var finalStates = UInt32Vector()
        var nextFinalState = UInt32Vector()
        let endOfList = UInt32.max
        for nodeIndex in dfa.nodeIndices {
            let node = dfa.node(at: nodeIndex)
            if !node.hasActions {
                continue
            }
            // FIXME: Sort the actions in the dfa to make nodes that have the same actions in different order equal.
            let actions = node.actionIndices
            let hash = HashTableHashing.superFastHash(dfa.actions.span.extracting(actions))
            let (entry, isNewEntry) = finalStateSlots.findOrInsert(hash: hash) { entry in
                let all = dfa.actions.span
                let existing = Int(actionsStart[entry])..<Int(actionsEnd[entry])
                guard existing.count == actions.count else {
                    return false
                }
                for offset in 0..<actions.count where all[existing.lowerBound + offset] != all[actions.lowerBound + offset] {
                    return false
                }
                return true
            }
            let finalState = UInt32(finalStates.count)
            finalStates.append(UInt32(nodeIndex))
            nextFinalState.append(endOfList)
            if isNewEntry {
                actionsStart.append(UInt32(actions.lowerBound))
                actionsEnd.append(UInt32(actions.upperBound))
                firstFinalState.append(finalState)
                lastFinalState.append(finalState)
            } else {
                nextFinalState[Int(lastFinalState[entry])] = finalState
                lastFinalState[entry] = finalState
            }
        }

        finalStateSlots.forEachEntryInIterationOrder { entry in
            var finalState = firstFinalState[entry]
            while finalState != endOfList {
                fullGraphPartition.markNode(Int(finalStates[Int(finalState)]))
                finalState = nextFinalState[Int(finalState)]
            }
            fullGraphPartition.refinePartitions()
        }

        // Use every splitter to refine the node partitions.
        fullGraphPartition.splitByUniqueTransitions()

        var relocationVector = UInt32Vector(0..<UInt32(dfa.nodeCount))

        // Update all the transitions.
        for nodeIndex in dfa.nodeIndices {
            let replacement = fullGraphPartition.nodeReplacement(nodeIndex)
            if nodeIndex != replacement {
                relocationVector[nodeIndex] = UInt32(replacement)
                dfa.killNode(at: nodeIndex)
            }
        }

        dfa.root = relocationVector[Int(dfa.root)]

        for nodeIndex in dfa.nodeIndices {
            let node = dfa.node(at: nodeIndex)
            if node.isKilled {
                continue
            }
            for transitionIndex in node.transitionIndices {
                let target = Int(dfa.transitionDestination(at: transitionIndex))
                dfa.setTransitionDestination(at: transitionIndex, to: relocationVector[target])
            }
        }
    }
}
