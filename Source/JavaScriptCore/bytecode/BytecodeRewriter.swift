// Copyright (C) 2016 Yusuke Suzuki <utatane.tea@gmail.com>
// Copyright (C) 2016-2026 Apple Inc. All rights reserved.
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

// BytecodeRewriter offers the ability to insert and remove the bytecodes including jump operations.
//
// We use the original bytecode offsets as labels. When you emit some jumps, you can specify the jump target by
// using the original bytecode offsets. These bytecode offsets are later converted appropriate values by the
// rewriter. And we also use the labels to represents the position the new bytecodes inserted.
//
//                      |  [bytecode]  |  [bytecode]  |
//   offsets            A              B              C
//
// We can use the above "A", "B", and "C" offsets as labels. And the rewriter has the ability to insert bytecode fragments
// before and after the label. For example, if you insert the fragment after "B", the layout becomes like this.
//
//                      |  [bytecode]  |  [fragment]  [bytecode]  |
//   offsets            A              B                          C
//
//  And even if you remove some original bytecodes, the offset remains as labels. For example, when you remove the A's bytecode,
//  the layout becomes like this.
//
//                      |              |  [bytecode]  |
//   offsets            A              B              C
//
//  And still you can insert fragments before and after "A".
//
//                      |  [fragment]  |  [bytecode]  |
//   offsets            A              B              C
//
//   We can insert bytecode fragments "Before" and "After" the labels. This inserted position, either "Before" and "After",
//   has effect when the label is involved with jumps. For example, when you have jump to the position "B",
//
//                      |  [bytecode]  |  [bytecode]  |
//   offsets            A              B              C
//                                     ^
//                                     jump to here.
//
//  and you insert the bytecode before/after "B",
//
//                      |  [bytecode] [before]  |  [after] [bytecode]  |
//   offsets            A                       B              C
//                                              ^
//                                              jump to here.
//
//  as you can see, the execution jumping into "B" does not execute [before] code.

// A fragment's instructions, emitted by the generated emitters into a buffer of its own (the C++ fragment's writer):
// metadata goes to the code block, as the generator's own instructions' does. A fragment holds no jump to a label.
// The fragment is appended to the rewriter's buffer of every fragment's bytes, lent to the sink while the fragment is
// emitted; its offsets are from its own start.
struct BytecodeFragmentSink: ~Copyable, BytecodeInstructionSink {
    typealias Label = Never
    typealias Context = JSC.BytecodeGeneratorContext

    private var bytes: UniqueArray<UInt8>
    let start: Int
    private(set) var includeBranch = false

    init(appendingTo bytes: consuming UniqueArray<UInt8>) {
        start = bytes.count
        self.bytes = bytes
    }

    // The buffer, with this fragment at its end.
    consuming func takeBytes() -> UniqueArray<UInt8> { bytes }

    func instructionPosition(in context: inout Context) -> Int { bytes.count - start }

    mutating func appendInstruction(_ instruction: Span<UInt8>, to context: inout Context) {
        precondition(instruction.isOneInstruction)
        for index in instruction.indices {
            bytes.append(instruction[index])
        }
    }

    mutating func patchOperand(
        at offset: Int,
        ofInstructionAt instructionOffset: Int,
        bits: UInt32,
        size: OpcodeSize,
        in context: inout Context
    ) {
        for byte in 0..<size.rawValue {
            bytes[start + offset + byte] = UInt8(truncatingIfNeeded: bits >> (byte * 8))
        }
    }

    func instructionByte(at offset: Int, in context: inout Context) -> UInt8 { bytes[start + offset] }

    mutating func recordOpcode(_ opcodeID: OpcodeID, size: OpcodeSize, in context: inout Context) {
        // isBranch(Op::opcodeID): the only branch a rewrite pass inserts is a switch, whose table the pass fills.
        if opcodeID == .switchImm {
            includeBranch = true
        }
    }

    mutating func addMetadata(for opcodeID: OpcodeID, in context: inout Context) -> UInt32 {
        UInt32(context.addMetadata(JSC.OpcodeID(rawValue: UInt32(opcodeID.rawValue))))
    }

    mutating func setUsesCheckpoints(in context: inout Context) {
        context.setHasCheckpoints()
    }

    mutating func addUnresolvedJump(
        to label: Never,
        at instructionOffset: Int,
        opcodeID: OpcodeID,
        size: OpcodeSize,
        in context: inout Context
    ) {}
}

// Noncopyable: its lists have one owner, so an append checks no reference count.
struct BytecodeRewriter: ~Copyable {
    enum Position: Int8, Comparable {
        case entrypoint = -2
        case before = -1
        case labelPoint = 0
        case after = 1
        case originalBytecodePoint = 2

        static func < (lhs: Position, rhs: Position) -> Bool { lhs.rawValue < rhs.rawValue }
    }

    struct InsertionPoint: Comparable {
        var bytecodeOffset: Int32
        var position: Position

        static func < (lhs: InsertionPoint, rhs: InsertionPoint) -> Bool {
            if lhs.bytecodeOffset == rhs.bytecodeOffset {
                return lhs.position < rhs.position
            }
            return lhs.bytecodeOffset < rhs.bytecodeOffset
        }
    }

    private struct Insertion {
        enum Kind {
            // The fragment's bytes in `fragmentBytes`.
            case insert(start: Int, count: Int)
            case remove(Int)
        }

        var index: InsertionPoint
        var kind: Kind
        var includeBranch: Bool

        var signedLength: Int32 {
            switch kind {
            case .insert(_, let count): Int32(count)
            case .remove(let length): -Int32(length)
            }
        }
    }

    private var insertions = UniqueArray<Insertion>()
    // Every inserted fragment's bytes, in the order they were emitted.
    private var fragmentBytes = UniqueArray<UInt8>()
    // Entry i is the sum of the signed lengths of the first i sorted insertions, filled by the sort: a difference is
    // two reads rather than a walk.
    private var prefixLength = UniqueArray<Int32>()
    private var sorted = false

    init() {}

    var insertionCount: Int { insertions.count }

    mutating func insertFragmentBefore(
        _ instructionOffset: Int,
        in context: inout JSC.BytecodeGeneratorContext,
        _ body: (inout BytecodeFragmentSink, inout JSC.BytecodeGeneratorContext) -> Void
    ) {
        insert(InsertionPoint(bytecodeOffset: Int32(instructionOffset), position: .before), in: &context, body)
    }

    mutating func insertFragmentAfter(
        _ instructionOffset: Int,
        in context: inout JSC.BytecodeGeneratorContext,
        _ body: (inout BytecodeFragmentSink, inout JSC.BytecodeGeneratorContext) -> Void
    ) {
        insert(InsertionPoint(bytecodeOffset: Int32(instructionOffset), position: .after), in: &context, body)
    }

    mutating func replaceBytecodeWithFragment(
        _ instructionOffset: Int,
        in context: inout JSC.BytecodeGeneratorContext,
        _ body: (inout BytecodeFragmentSink, inout JSC.BytecodeGeneratorContext) -> Void
    ) {
        let length = Int(context.instructionLength(UInt32(instructionOffset)))
        insertions.append(
            Insertion(
                index: InsertionPoint(bytecodeOffset: Int32(instructionOffset), position: .originalBytecodePoint),
                kind: .remove(length),
                includeBranch: false
            )
        )
        insertFragmentAfter(instructionOffset, in: &context, body)
    }

    private mutating func insert(
        _ point: InsertionPoint,
        in context: inout JSC.BytecodeGeneratorContext,
        _ body: (inout BytecodeFragmentSink, inout JSC.BytecodeGeneratorContext) -> Void
    ) {
        assert(point.position == .before || point.position == .after)
        var bytes = UniqueArray<UInt8>()
        swap(&bytes, &fragmentBytes)
        var fragment = BytecodeFragmentSink(appendingTo: bytes)
        body(&fragment, &context)
        let start = fragment.start
        let includeBranch = fragment.includeBranch
        fragmentBytes = fragment.takeBytes()
        insertions.append(
            Insertion(index: point, kind: .insert(start: start, count: fragmentBytes.count - start), includeBranch: includeBranch)
        )
    }

    // WTF::bubbleSort: stable, so insertions at one point keep the order they were made in. An insertion sort in
    // place, which is stable too: an insertion moves only past those whose point is after its own.
    private mutating func sortInsertions() {
        guard !sorted else {
            return
        }
        for position in insertions.indices.dropFirst() {
            let insertion = insertions[position]
            var target = position
            while target > 0 && insertion.index < insertions[target - 1].index {
                insertions[target] = insertions[target - 1]
                target -= 1
            }
            insertions[target] = insertion
        }
        var sum: Int32 = 0
        prefixLength = UniqueArray<Int32>(capacity: insertions.count + 1)
        prefixLength.append(sum)
        for position in insertions.indices {
            sum += insertions[position].signedLength
            prefixLength.append(sum)
        }
        sorted = true
    }

    private func difference(_ range: Range<Int>) -> Int32 {
        precondition(sorted && prefixLength.count == insertions.count + 1)
        return prefixLength[range.upperBound] - prefixLength[range.lowerBound]
    }

    // std::lower_bound over the sorted insertions: the first whose point is not before `point`.
    private func lowerBound(_ point: InsertionPoint) -> Int {
        var low = 0
        var high = insertions.count
        while low < high {
            let middle = low + (high - low) / 2
            if insertions[middle].index < point {
                low = middle + 1
            } else {
                high = middle
            }
        }
        return low
    }

    func adjustJumpTarget(_ startPoint: InsertionPoint, _ jumpTargetPoint: InsertionPoint) -> Int32 {
        if startPoint < jumpTargetPoint {
            var jumpTarget = jumpTargetPoint.bytecodeOffset
            let start = lowerBound(startPoint)
            if start != insertions.count {
                jumpTarget += difference(start..<lowerBound(jumpTargetPoint))
            }
            return jumpTarget - startPoint.bytecodeOffset
        }
        if startPoint == jumpTargetPoint {
            return 0
        }
        return -adjustJumpTarget(jumpTargetPoint, startPoint)
    }

    func adjustAbsoluteOffset(_ absoluteOffset: Int32) -> Int32 {
        adjustJumpTarget(
            InsertionPoint(bytecodeOffset: 0, position: .entrypoint),
            InsertionPoint(bytecodeOffset: absoluteOffset, position: .labelPoint)
        )
    }

    // The offset a fragment's first instruction ends at: its point plus every insertion sorted before it.
    func finalOffset(ofInsertion index: Int) -> Int32 {
        insertions[index].index.bytecodeOffset + difference(0..<index)
    }

    // Whether the insertion is a fragment with a branch at the point, for the pass to adjust its targets (the switch
    // table).
    func insertionIncludesBranch(_ index: Int, at point: InsertionPoint) -> Bool {
        insertions[index].includeBranch && insertions[index].index == point
    }

    // forEachLabelPoint as steps (GA2/GA3): each distinct insertion offset, what an original offset there and an
    // original offset past it (to the next one) move by.
    private func offsetRemap() -> UniqueArray<JSC.BytecodeOffsetRemap> {
        var steps = UniqueArray<JSC.BytecodeOffsetRemap>()
        var previousBytecodeOffset: Int32 = -1
        for position in insertions.indices where insertions[position].index.bytecodeOffset != previousBytecodeOffset {
            let offset = insertions[position].index.bytecodeOffset
            previousBytecodeOffset = offset
            steps.append(
                JSC.BytecodeOffsetRemap(
                    offset: UInt32(offset),
                    deltaAt: adjustAbsoluteOffset(offset) - offset,
                    deltaPast: difference(0..<lowerBound(InsertionPoint(bytecodeOffset: offset + 1, position: .entrypoint)))
                )
            )
        }
        return steps
    }

    // execute(): sorts the insertions, remaps every stored offset in the code block (adjustJumpTargets and
    // UnlinkedCodeBlockGenerator::applyModification), then rebuilds the stream front to back in one call: the bytes
    // between insertion points copied once, each fragment written at its point and each removed range skipped, in the
    // sorted order. At one offset that order is the fragments before, those after, then the removal, the layout the
    // C++ rewrite from the end gave (applyModification).
    // `prepare` runs after the sort, before any byte moves, for the pass to fill the tables of the fragments' branches; it
    // takes the context as a parameter, since `execute` holds it inout.
    mutating func execute(
        in context: inout JSC.BytecodeGeneratorContext,
        prepare: (borrowing BytecodeRewriter, inout JSC.BytecodeGeneratorContext) -> Void
    ) {
        sortInsertions()
        prepare(self, &context)
        let steps = offsetRemap()
        JSC.bytecodeGeneratorRemapOffsets(&context, steps.span)
        var edits = UniqueArray<JSC.BytecodeStreamEdit>(capacity: insertions.count)
        for insertionIndex in insertions.indices {
            let insertion = insertions[insertionIndex]
            let offset = UInt32(insertion.index.bytecodeOffset)
            switch insertion.kind {
            case .remove(let length):
                edits.append(JSC.BytecodeStreamEdit(offset: offset, removeLength: UInt32(length), fragmentStart: 0, fragmentLength: 0))
            case .insert(let start, let count):
                edits.append(
                    JSC.BytecodeStreamEdit(offset: offset, removeLength: 0, fragmentStart: UInt32(start), fragmentLength: UInt32(count))
                )
            }
        }
        JSC.bytecodeGeneratorRewriteStream(&context, edits.span, fragmentBytes.span)
        insertions.removeAll()
        prefixLength.removeAll()
        fragmentBytes.removeAll()
        sorted = false
    }
}
