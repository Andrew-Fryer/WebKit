// Copyright (C) 2008-2019 Apple Inc. All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
//
// 1.  Redistributions of source code must retain the above copyright
//     notice, this list of conditions and the following disclaimer.
// 2.  Redistributions in binary form must reproduce the above copyright
//     notice, this list of conditions and the following disclaimer in the
//     documentation and/or other materials provided with the distribution.
// 3.  Neither the name of Apple Inc. ("Apple") nor the names of
//     its contributors may be used to endorse or promote products derived
//     from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY APPLE AND ITS CONTRIBUTORS "AS IS" AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
// WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
// DISCLAIMED. IN NO EVENT SHALL APPLE OR ITS CONTRIBUTORS BE LIABLE FOR ANY
// DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
// (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
// ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
// THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//
// Copyright (C) 2008-2025 Apple Inc. All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
//
// 1.  Redistributions of source code must retain the above copyright
//     notice, this list of conditions and the following disclaimer.
// 2.  Redistributions in binary form must reproduce the above copyright
//     notice, this list of conditions and the following disclaimer in the
//     documentation and/or other materials provided with the distribution.
// 3.  Neither the name of Apple Inc. ("Apple") nor the names of
//     its contributors may be used to endorse or promote products derived
//     from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY APPLE AND ITS CONTRIBUTORS "AS IS" AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
// WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
// DISCLAIMED. IN NO EVENT SHALL APPLE OR ITS CONTRIBUTORS BE LIABLE FOR ANY
// DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
// (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
// ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
// THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//
// Copyright (C) 2008-2023, 2026 Apple Inc. All rights reserved.
// Copyright (C) 2008 Cameron Zwarich <cwzwarich@uwaterloo.ca>
// Copyright (C) 2012 Igalia, S.L.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
//
// 1.  Redistributions of source code must retain the above copyright
//     notice, this list of conditions and the following disclaimer.
// 2.  Redistributions in binary form must reproduce the above copyright
//     notice, this list of conditions and the following disclaimer in the
//     documentation and/or other materials provided with the distribution.
// 3.  Neither the name of Apple Inc. ("Apple") nor the names of
//     its contributors may be used to endorse or promote products derived
//     from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY APPLE AND ITS CONTRIBUTORS "AS IS" AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
// WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
// DISCLAIMED. IN NO EVENT SHALL APPLE OR ITS CONTRIBUTORS BE LIABLE FOR ANY
// DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
// (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
// ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
// THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//
// Copyright (C) 2019 Apple Inc. All rights reserved.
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
// THIS SOFTWARE IS PROVIDED BY APPLE INC. ``AS IS'' AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE INC. OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
// EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
// PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
// OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

// A jump target of the generator, a slot of a LabelPool.
struct Label: Equatable {
    fileprivate let slot: UInt32
}

// The generator's labels and the count of references to each. The pool reuses a label once its count and the count of
// every label after it are 0.
struct LabelPool: ~Copyable {
    struct Entry {
        static let invalidLocation = UInt32.max

        var refCount: Int32 = 0
        var location = invalidLocation
        var isBound = false
        // The label's unresolved jumps, a list through `jumps`, in the order they were added; -1 when empty.
        var firstJump: Int32 = -1
        var lastJump: Int32 = -1

        var isForward: Bool { location == Self.invalidLocation }
    }

    // An unresolved jump: the offset of its instruction, its opcode and the size it was emitted in (so placing the label
    // patches it with no read of the stream, as Label::setLocation does in C++), and the next jump to the same label,
    // -1 for none.
    struct Jump {
        let instructionOffset: Int
        let opcodeID: OpcodeID
        let size: OpcodeSize
        var next: Int32
    }

    // Slots past `count` are free.
    private var entries = UniqueArray<Entry>()
    private(set) var count = 0
    // The unresolved jumps of every label, emptied whenever no label is in use.
    private var jumps = UniqueArray<Jump>()

    // Room the generator reserves at its start (labels and jumps of a function's first few statements).
    mutating func reserveCapacity(labels labelCapacity: Int, jumps jumpCapacity: Int) {
        entries.reserveCapacity(labelCapacity)
        jumps.reserveCapacity(jumpCapacity)
    }

    // Empties the pool for the next generator, keeping its storage (GeneratorScratch).
    mutating func removeAll() {
        entries.removeAll()
        count = 0
        jumps.removeAll()
    }

    var retainedBytes: Int {
        entries.capacity &* MemoryLayout<Entry>.stride &+ jumps.capacity &* MemoryLayout<Jump>.stride
    }

    private func checked(_ label: Label) -> Int {
        let slot = Int(label.slot)
        precondition(slot < count)
        return slot
    }

    // The caller holds the one reference to the new label. The new entry is written with that reference, and its slot
    // is below the live count by construction: one bound check for the slot, not a second through retainUse.
    mutating func newLabel() -> Label {
        var live = count
        while live > 0, entries[live - 1].refCount == 0 {
            live -= 1
        }
        if live == 0 {
            jumps.removeAll()
        }

        // Allocate new label ID.
        if live == entries.count {
            entries.appendWithoutInlinedGrowth(Entry(refCount: 1))
        } else {
            entries[live] = Entry(refCount: 1)
        }
        count = live &+ 1
        assert(entries[live].refCount == 1)
        return Label(slot: UInt32(live))
    }

    mutating func retainUse(_ label: Label) {
        entries[checked(label)].refCount += 1
    }

    mutating func releaseUse(_ label: Label) {
        let slot = checked(label)
        entries[slot].refCount -= 1
        assert(entries[slot].refCount >= 0)
    }

    func refCount(of label: Label) -> Int32 {
        entries[checked(label)].refCount
    }

    func hasOneRef(_ label: Label) -> Bool {
        refCount(of: label) == 1
    }

    func isForward(_ label: Label) -> Bool {
        entries[checked(label)].isForward
    }

    func isBound(_ label: Label) -> Bool {
        entries[checked(label)].isBound
    }

    mutating func location(of label: Label) -> UInt32 {
        let slot = checked(label)
        assert(!entries[slot].isForward)
        entries[slot].isBound = true
        return entries[slot].location
    }

    // The target of a jump about to be emitted.
    mutating func bind(_ label: Label) -> BoundLabel<Label> {
        let slot = checked(label)
        entries[slot].isBound = true
        if !entries[slot].isForward {
            return .placed(at: Int(entries[slot].location))
        }
        return .unplaced(label)
    }

    // The target of a placed label relative to the instruction at `offset`: a switch table's clause, written after its
    // labels are placed.
    mutating func bind(_ label: Label, from offset: UInt32) -> Int32 {
        let slot = checked(label)
        precondition(!entries[slot].isForward)
        entries[slot].isBound = true
        return Int32(truncatingIfNeeded: entries[slot].location &- offset)
    }

    private mutating func appendJump(to slot: Int, _ jump: Jump) {
        let index = Int32(jumps.count)
        jumps.appendWithoutInlinedGrowth(jump)
        let last = entries[slot].lastJump
        if last < 0 {
            entries[slot].firstJump = index
        } else {
            jumps[Int(last)].next = index
        }
        entries[slot].lastJump = index
    }

    mutating func addUnresolvedJump(to label: Label, at instructionOffset: Int, opcodeID: OpcodeID, size: OpcodeSize) {
        appendJump(to: checked(label), Jump(instructionOffset: instructionOffset, opcodeID: opcodeID, size: size, next: -1))
    }

    // Sets the label's location, and returns the first of the jumps to patch (`jump(_:)` walks them), -1 for none.
    mutating func setLocation(_ label: Label, _ location: UInt32) -> Int32 {
        let slot = checked(label)
        entries[slot].location = location
        return entries[slot].firstJump
    }

    func jump(_ jump: Int32) -> Jump {
        jumps[Int(jump)]
    }
}

// MARK: LabelScope

// A loop, switch or labeled statement that break and continue statements can target, a slot of a LabelScopeStack.
struct LabelScope: Equatable {
    enum Kind: UInt8 {
        case loop
        case `switch`
        case namedLabel
    }

    fileprivate let slot: UInt32
}

// The generator's label scopes and the count of references to each. A scope's break and continue targets are released
// when the stack reuses its slot, so a label scope holds its labels until the next scope is made or looked up.
struct LabelScopeStack<Name: Equatable>: ~Copyable {
    struct Entry {
        let kind: LabelScope.Kind
        let name: Name?
        let scopeDepth: Int32
        let breakTarget: Label
        let continueTarget: Label?
        fileprivate(set) var refCount: Int32 = 0
    }

    private var entries = UniqueArray<Entry>()

    var count: Int { entries.count }

    // Empties the stack for the next generator, keeping its storage (GeneratorScratch).
    mutating func removeAll() {
        entries.removeAll()
    }

    var retainedBytes: Int { entries.capacity &* MemoryLayout<Entry>.stride }

    subscript(scope: LabelScope) -> Entry {
        entries[Int(scope.slot)]
    }

    // Releasing a scope releases its labels.
    private mutating func shrinkToFit(_ labels: inout LabelPool) {
        while !entries.isEmpty, entries[entries.count - 1].refCount == 0 {
            let entry = entries.removeLast()
            labels.releaseUse(entry.breakTarget)
            if let continueTarget = entry.continueTarget {
                labels.releaseUse(continueTarget)
            }
        }
    }

    // The caller holds the one reference to the new scope.
    mutating func newLabelScope(
        _ kind: LabelScope.Kind,
        name: Name?,
        scopeDepth: Int32,
        labels: inout LabelPool
    )
        -> LabelScope
    {
        shrinkToFit(&labels)

        // Allocate new label scope.
        let breakTarget = labels.newLabel()
        // Only loops have continue targets.
        let continueTarget = kind == .loop ? labels.newLabel() : nil
        entries.append(
            Entry(kind: kind, name: name, scopeDepth: scopeDepth, breakTarget: breakTarget, continueTarget: continueTarget)
        )
        let scope = LabelScope(slot: UInt32(entries.count - 1))
        retainUse(scope)
        return scope
    }

    mutating func retainUse(_ scope: LabelScope) {
        entries[Int(scope.slot)].refCount += 1
    }

    mutating func releaseUse(_ scope: LabelScope) {
        entries[Int(scope.slot)].refCount -= 1
        assert(entries[Int(scope.slot)].refCount >= 0)
    }

    func hasOneRef(_ scope: LabelScope) -> Bool {
        entries[Int(scope.slot)].refCount == 1
    }

    func breakTargetMayBeBound(_ scope: LabelScope, labels: borrowing LabelPool) -> Bool {
        if !hasOneRef(scope) {
            return true
        }
        let breakTarget = self[scope].breakTarget
        if !labels.hasOneRef(breakTarget) {
            return true
        }
        return labels.isBound(breakTarget)
    }

    // `name` is nil for a break with no label.
    mutating func breakTarget(named name: Name?, labels: inout LabelPool) -> LabelScope? {
        shrinkToFit(&labels)

        guard !entries.isEmpty else {
            return nil
        }

        // We special-case the following, which is a syntax error in Firefox:
        // label:
        //     break;
        guard let name else {
            for slot in entries.indices.reversed() where entries[slot].kind != .namedLabel {
                return LabelScope(slot: UInt32(slot))
            }
            return nil
        }

        for slot in entries.indices.reversed() where entries[slot].name == name {
            return LabelScope(slot: UInt32(slot))
        }
        return nil
    }

    // `name` is nil for a continue with no label.
    mutating func continueTarget(named name: Name?, labels: inout LabelPool) -> LabelScope? {
        shrinkToFit(&labels)

        guard !entries.isEmpty else {
            return nil
        }

        guard let name else {
            for slot in entries.indices.reversed() where entries[slot].kind == .loop {
                assert(entries[slot].continueTarget != nil)
                return LabelScope(slot: UInt32(slot))
            }
            return nil
        }

        // Continue to the loop nested nearest to the label scope that matches
        // 'name'.
        var result: LabelScope?
        for slot in entries.indices.reversed() {
            if entries[slot].kind == .loop {
                assert(entries[slot].continueTarget != nil)
                result = LabelScope(slot: UInt32(slot))
            }
            if entries[slot].name == name {
                // may be null.
                return result
            }
        }
        return nil
    }
}

// A generator's stack is kept for the next generator, which may run on another thread (GeneratorScratch).
extension LabelScopeStack: Sendable where Name: Sendable {}
extension LabelScopeStack.Entry: Sendable where Name: Sendable {}
