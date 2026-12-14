// Copyright (C) 1999 Lars Knoll (knoll@kde.org)
//           (C) 2004-2005 Allan Sandfeld Jensen (kde@carewolf.com)
// Copyright (C) 2006, 2007 Nicholas Shanks (webkit@nickshanks.com)
// Copyright (C) 2003-2026 Apple Inc. All rights reserved.
// Copyright (C) 2007 Alexey Proskuryakov <ap@webkit.org>
// Copyright (C) 2007, 2008 Eric Seidel <eric@webkit.org>
// Copyright (C) 2008, 2009 Torch Mobile Inc. All rights reserved. (http://www.torchmobile.com/)
// Copyright (c) 2011, Code Aurora Forum. All rights reserved.
// Copyright (C) Research In Motion Limited 2011. All rights reserved.
// Copyright (C) 2012, 2013 Google Inc. All rights reserved.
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

internal import WebCore_Private.Core.CSSSelector
internal import WebCore_Private.Core.CSSSelectorDOMAccessors
internal import WebCore_Private.Core.CSSSelectorList
internal import WebCore_Private.Core.CSSSelectorSwiftInterop
internal import WebCore_Private.Core.Document
internal import WebCore_Private.Core.Element
internal import WebCore_Private.Core.Node
internal import WebCore_Private.Core.QualifiedName
internal import WebCore_Private.Core.RuleFeature
internal import WebCore_Private.Core.ShadowRoot
internal import wtf.Core.Stopwatch

#if canImport(JavaScriptCore_Private)
internal import JavaScriptCore_Private.Cxx.Snippet
internal import JavaScriptCore_Private.Cxx.DOMJITCallDOMGetterSnippet
internal import JavaScriptCore_Private.Cxx.WasmInstanceAnchor
internal import JavaScriptCore_Private.Cxx.WasmCalleeGroup
internal import JavaScriptCore_Private.Cxx.WasmModule
internal import JavaScriptCore_Private.Cxx.WasmModuleDebugInfo
#endif

struct PendingMatchElementEntry {
    let frozen: FrozenRuleSet
    let isNegation: Bool
    let scopeSelector: SwiftHasScopeSelector?
}

private struct CachedInvalidationEntry {
    let matchElement: SwiftMatchElement
    let frozen: FrozenRuleSet
    let isNegation: Bool
    let invalidationSelector: SwiftSelectorRef?
    let scopeSelector: SwiftHasScopeSelector?
}

@inline(always)
private func invCursorHasElement(_ cursor: WebCore.ElementCursor) -> Bool {
    !cursor.isNull()
}

private struct ReusableMatchElementMap {
    struct Bucket {
        var matchElement: SwiftMatchElement
        var entries: ContiguousArray<PendingMatchElementEntry>
    }

    var buckets = ContiguousArray<Bucket>()
    var activeCount: Int = 0

    var isEmpty: Bool {
        @inline(always)
        get { activeCount == 0 }
    }

    mutating func clear() {
        var i = 0
        while i < activeCount {
            buckets[i].entries.removeAll(keepingCapacity: true)
            i &+= 1
        }
        activeCount = 0
    }

    @inline(always)
    func withBucket<R>(
        at index: Int,
        _ body: (SwiftMatchElement, Span<PendingMatchElementEntry>) -> R
    ) -> R {
        let bucket = buckets[index]
        return body(bucket.matchElement, bucket.entries.span)
    }

    @inline(never)
    private mutating func addEntry(
        target: SwiftMatchElement,
        entry: consuming PendingMatchElementEntry
    ) {
        var i = 0
        while i < activeCount {
            if buckets[i].matchElement == target {
                buckets[i].entries.append(entry)
                return
            }
            i &+= 1
        }
        if activeCount < buckets.count {
            buckets[activeCount].matchElement = target
            buckets[activeCount].entries.append(entry)
        } else {
            var list = ContiguousArray<PendingMatchElementEntry>()
            list.reserveCapacity(4)
            list.append(entry)
            buckets.append(Bucket(matchElement: target, entries: list))
        }
        activeCount &+= 1
    }

    mutating func add(
        _ invalidationRuleSet: borrowing SwiftInvalidationRuleSet,
        respectNegation: Bool = false
    ) {
        addEntry(
            target: invalidationRuleSet.matchElement,
            entry: PendingMatchElementEntry(
                frozen: ensureFrozenRuleSet(invalidationRuleSet.ruleSet),
                isNegation: respectNegation && (invalidationRuleSet.isNegation == .Yes),
                scopeSelector: invalidationRuleSet.scopeSelector
            )
        )
    }

    mutating func addCached(
        _ cached: borrowing CachedInvalidationEntry,
        respectNegation: Bool = false
    ) {
        addEntry(
            target: cached.matchElement,
            entry: PendingMatchElementEntry(
                frozen: cached.frozen,
                isNegation: respectNegation && cached.isNegation,
                scopeSelector: cached.scopeSelector
            )
        )
    }
}

private let invValiditySubtreeInvalid: UInt32 = 4
private let invValidityElementInvalid: UInt32 = 3
private let invElemFlagIsSlot: UInt32 = 1 << 3
private let invElemFlagFirstChildState: UInt32 = 1 << 4
private let invElemFlagLastChildState: UInt32 = 1 << 5
private let invElemFlagShadowIsUA: UInt32 = 1 << 6
private let invElemFlagShadowHasPartMappings: UInt32 = 1 << 7
private let invElemFlagIsMediaElement: UInt32 = 1 << 8
private let invElemFlagHasRenderStyle: UInt32 = 1 << 9

private struct InvalidatorRuleInformation {
    var hasSlottedPseudoElementRules = false
    var hasRulesMatchingShadowHost = false
    var hasHostPseudoClassRulesMatchingInShadowTree = false
    var hasUserAgentPartRules = false
    var hasCuePseudoElementRules = false
    var hasPartPseudoElementRules = false

    init(_ entries: Span<PendingMatchElementEntry>) {
        var i = 0
        let count = entries.count
        while i < count {
            let frozen = entries[i].frozen
            i &+= 1
            let mask = frozen.nonEmptyMask
            if (mask & FrozenRuleSet.maskSlotted) != 0 {
                hasSlottedPseudoElementRules = true
            }
            if (mask & FrozenRuleSet.maskAnyHost) != 0 {
                hasRulesMatchingShadowHost = true
            }
            if frozen.hasHostPseudoClassRulesMatchingInShadowTree {
                hasHostPseudoClassRulesMatchingInShadowTree = true
            }
            if (mask & FrozenRuleSet.maskShadowPseudo) != 0 {
                hasUserAgentPartRules = true
            }
            if (mask & FrozenRuleSet.maskCue) != 0 {
                hasCuePseudoElementRules = true
            }
            if (mask & FrozenRuleSet.maskPart) != 0 {
                hasPartPseudoElementRules = true
            }
        }
    }
}

private struct ElementCursorStack {
    var inline = InlineArray<32, WebCore.ElementCursor>(repeating: WebCore.ElementCursor())
    var count: Int = 0
    var overflow: [WebCore.ElementCursor] = []

    var isEmpty: Bool {
        @inline(always)
        get { count == 0 }
    }

    @inline(always)
    mutating func push(_ cursor: WebCore.ElementCursor) {
        if count < 32 {
            inline[count] = cursor
        } else {
            overflow.append(cursor)
        }
        count &+= 1
    }

    @inline(always)
    func top() -> WebCore.ElementCursor {
        let idx = count &- 1
        return idx < 32 ? inline[idx] : overflow[idx &- 32]
    }

    @inline(always)
    func at(_ idx: Int) -> WebCore.ElementCursor {
        idx < 32 ? inline[idx] : overflow[idx &- 32]
    }

    @inline(always)
    mutating func pop() -> WebCore.ElementCursor {
        count &-= 1
        if count < 32 {
            return inline[count]
        }
        return overflow.removeLast()
    }
}

/// Pooled 4 KB 2-probe counting Bloom filter state matching `WTF::CountingBloomFilter<12>`.
///
/// Backed by static `.bss` storage `s_invBloomPools[poolIdx]` passed as `MutableSpan<UInt8>` at `@_expose(Cxx)` entry
/// points (4 disjoint 4 KB sub-tables per session), with a `ContiguousArray<UInt8>` fallback on deep recursion.
/// Stores parent hash start offsets and hashes in fixed-capacity `InlineArray`s (zero COW/ARC on the fast path), and
/// never persists `ElementCursor` handles across steps (preserving `cursorStepDescendant` alternating-slot safety).
private struct BloomFilterState: ~Copyable {
    private static let tableMask: UInt32 = 4095
    private static let inlineParentCap: Int = 64
    private static let inlineHashCap: Int = 512

    var slotId: UInt8 = 0xFF
    var isActive: Bool = false
    var hasSaturated: Bool = false
    var depth: Int = 0
    var flatCount: Int = 0
    var inlineParentStarts = InlineArray<64, Int32>(repeating: 0)
    var inlineFlatHashes = InlineArray<512, UInt32>(repeating: 0)
    var overflowParentStarts = ContiguousArray<Int32>()
    var overflowFlatHashes = ContiguousArray<UInt32>()
    var fallbackCounts = ContiguousArray<UInt8>()

    var isInitialized: Bool {
        @inline(always)
        get { depth > 0 }
    }

    @inline(never)
    private mutating func storeOverflowParentStart(_ start: Int32, at index: Int) {
        let ovIdx = index &- Self.inlineParentCap
        if ovIdx >= overflowParentStarts.count {
            var newCap = overflowParentStarts.count == 0 ? 64 : overflowParentStarts.count &* 2
            while newCap <= ovIdx {
                newCap &*= 2
            }
            var next = ContiguousArray<Int32>(repeating: 0, count: newCap)
            var i = 0
            let oldCount = overflowParentStarts.count
            while i < oldCount {
                next[i] = overflowParentStarts[i]
                i &+= 1
            }
            overflowParentStarts = next
        }
        overflowParentStarts[ovIdx] = start
    }

    @inline(never)
    private mutating func growOverflowFlatHashes(minCapacity: Int) {
        var newCap = overflowFlatHashes.count == 0 ? 512 : overflowFlatHashes.count &* 2
        while newCap < minCapacity {
            newCap &*= 2
        }
        var next = ContiguousArray<UInt32>(repeating: 0, count: newCap)
        let copyCount = flatCount > Self.inlineHashCap ? (flatCount &- Self.inlineHashCap) : 0
        var i = 0
        while i < copyCount {
            next[i] = overflowFlatHashes[i]
            i &+= 1
        }
        overflowFlatHashes = next
    }

    @inline(always)
    mutating func attachSlot(_ slot: UInt8, hasPool: Bool) {
        slotId = slot
        isActive = true
        hasSaturated = false
        if (slot >= 4 || !hasPool) && fallbackCounts.count != 4096 {
            fallbackCounts = ContiguousArray<UInt8>(repeating: 0, count: 4096)
        }
    }

    @inline(always)
    mutating func detachSlot() {
        slotId = 0xFF
        isActive = false
    }

    @inline(always)
    private static func clearTable(_ span: inout MutableSpan<UInt8>, base: Int) {
        var i = 0
        while i < 4096 {
            span[base &+ i] = 0
            i &+= 1
        }
    }

    @inline(always)
    private static func addHash(_ span: inout MutableSpan<UInt8>, base: Int, _ hash: UInt32, _ hasSaturated: inout Bool) {
        let slot1 = base &+ Int(hash & tableMask)
        let c1 = span[slot1]
        if c1 < UInt8.max {
            let next1 = c1 &+ 1
            span[slot1] = next1
            if next1 == UInt8.max {
                hasSaturated = true
            }
        } else {
            hasSaturated = true
        }
        let slot2 = base &+ Int((hash >> 12) & tableMask)
        let c2 = span[slot2]
        if c2 < UInt8.max {
            let next2 = c2 &+ 1
            span[slot2] = next2
            if next2 == UInt8.max {
                hasSaturated = true
            }
        } else {
            hasSaturated = true
        }
    }

    @inline(always)
    private static func removeHash(_ span: inout MutableSpan<UInt8>, base: Int, _ hash: UInt32) {
        let slot1 = base &+ Int(hash & tableMask)
        let c1 = span[slot1]
        if c1 > 0 && c1 < UInt8.max {
            span[slot1] = c1 &- 1
        }
        let slot2 = base &+ Int((hash >> 12) & tableMask)
        let c2 = span[slot2]
        if c2 > 0 && c2 < UInt8.max {
            span[slot2] = c2 &- 1
        }
    }

    @inline(never)
    private mutating func pushParentHashesOverflow(
        buf: borrowing InlineArray<16, WebCore.CSSSelectorMutableUInt32Span.Element>,
        count: Int,
        bloomPool: inout MutableSpan<UInt8>,
        base: Int
    ) {
        let neededOverflow = (flatCount &+ count) &- Self.inlineHashCap
        if neededOverflow > overflowFlatHashes.count {
            growOverflowFlatHashes(minCapacity: neededOverflow)
        }
        var outIdx = flatCount
        var i = 0
        while i < count {
            let h = UInt32(buf[i])
            Self.addHash(&bloomPool, base: base, h, &hasSaturated)
            if outIdx < Self.inlineHashCap {
                inlineFlatHashes[outIdx] = h
            } else {
                overflowFlatHashes[outIdx &- Self.inlineHashCap] = h
            }
            outIdx &+= 1
            i &+= 1
        }
        flatCount = outIdx
    }

    @inline(never)
    private func removeHashRangeOverflow(
        _ bloomPool: inout MutableSpan<UInt8>,
        base: Int,
        start: Int,
        end: Int
    ) {
        let inlineEnd = end < Self.inlineHashCap ? end : Self.inlineHashCap
        var i = start
        while i < inlineEnd {
            Self.removeHash(&bloomPool, base: base, inlineFlatHashes[i])
            i &+= 1
        }
        if end > Self.inlineHashCap {
            let ovSpan = overflowFlatHashes.span
            var j = start > Self.inlineHashCap ? (start &- Self.inlineHashCap) : 0
            let ovEnd = end &- Self.inlineHashCap
            while j < ovEnd {
                Self.removeHash(&bloomPool, base: base, ovSpan[j])
                j &+= 1
            }
        }
    }

    @inline(always)
    mutating func pushParentFast(
        _ parent: WebCore.ElementCursor,
        _ bloomPool: inout MutableSpan<UInt8>,
        base: Int
    ) {
        let start32 = Int32(truncatingIfNeeded: flatCount)
        if depth < Self.inlineParentCap {
            inlineParentStarts[depth] = start32
        } else {
            storeOverflowParentStart(start32, at: depth)
        }
        depth &+= 1

        var buf = InlineArray<16, WebCore.CSSSelectorMutableUInt32Span.Element>(repeating: 0)
        var offset: UInt32 = 0
        while true {
            var bufSpan = buf.mutableSpan
            let count = Int(WebCore.cursorFillFilterHashes(parent, offset, &bufSpan))
            if count > 0 {
                let needed = flatCount &+ count
                if needed <= Self.inlineHashCap {
                    var outIdx = flatCount
                    var i = 0
                    while i < count {
                        let h = UInt32(buf[i])
                        Self.addHash(&bloomPool, base: base, h, &hasSaturated)
                        inlineFlatHashes[outIdx] = h
                        outIdx &+= 1
                        i &+= 1
                    }
                    flatCount = outIdx
                } else {
                    pushParentHashesOverflow(buf: buf, count: count, bloomPool: &bloomPool, base: base)
                }
            }
            if count < 16 {
                break
            }
            offset &+= 16
        }
    }

    mutating func pushParent(_ parent: WebCore.ElementCursor, _ bloomPool: inout MutableSpan<UInt8>) {
        if slotId < 4 && bloomPool.count >= 16384 {
            pushParentFast(parent, &bloomPool, base: Int(slotId) &* 4096)
        } else {
            pushParentFallback(parent)
        }
    }

    @inline(never)
    private mutating func pushParentFallback(_ parent: WebCore.ElementCursor) {
        let start32 = Int32(truncatingIfNeeded: flatCount)
        if depth < Self.inlineParentCap {
            inlineParentStarts[depth] = start32
        } else {
            storeOverflowParentStart(start32, at: depth)
        }
        depth &+= 1

        var buf = InlineArray<16, WebCore.CSSSelectorMutableUInt32Span.Element>(repeating: 0)
        var offset: UInt32 = 0
        while true {
            var bufSpan = buf.mutableSpan
            let count = Int(WebCore.cursorFillFilterHashes(parent, offset, &bufSpan))
            if count > 0 {
                let needed = flatCount &+ count
                if needed > Self.inlineHashCap {
                    let neededOv = needed &- Self.inlineHashCap
                    if neededOv > overflowFlatHashes.count {
                        growOverflowFlatHashes(minCapacity: neededOv)
                    }
                }
                var outIdx = flatCount
                var i = 0
                while i < count {
                    let hash = UInt32(buf[i])
                    let slot1 = Int(hash & Self.tableMask)
                    let c1 = fallbackCounts[slot1]
                    if c1 < UInt8.max {
                        let next = c1 &+ 1
                        fallbackCounts[slot1] = next
                        if next == UInt8.max { hasSaturated = true }
                    } else {
                        hasSaturated = true
                    }
                    let slot2 = Int((hash >> 12) & Self.tableMask)
                    let c2 = fallbackCounts[slot2]
                    if c2 < UInt8.max {
                        let next = c2 &+ 1
                        fallbackCounts[slot2] = next
                        if next == UInt8.max { hasSaturated = true }
                    } else {
                        hasSaturated = true
                    }
                    if outIdx < Self.inlineHashCap {
                        inlineFlatHashes[outIdx] = hash
                    } else {
                        overflowFlatHashes[outIdx &- Self.inlineHashCap] = hash
                    }
                    outIdx &+= 1
                    i &+= 1
                }
                flatCount = outIdx
            }
            if count < 16 {
                break
            }
            offset &+= 16
        }
    }

    mutating func pushParentInitializingIfNeeded(
        _ parent: WebCore.ElementCursor,
        _ bloomPool: inout MutableSpan<UInt8>
    ) {
        if depth == 0 {
            var ancestors = ElementCursorStack()
            var cur = parent
            while !cur.isNull() {
                ancestors.push(cur)
                cur = cur.parentElement()
            }
            if slotId < 4 && bloomPool.count >= 16384 {
                let base = Int(slotId) &* 4096
                while !ancestors.isEmpty {
                    pushParentFast(ancestors.pop(), &bloomPool, base: base)
                }
            } else {
                while !ancestors.isEmpty {
                    pushParentFallback(ancestors.pop())
                }
            }
            return
        }
        pushParent(parent, &bloomPool)
    }

    @inline(always)
    mutating func popToDepthFast(
        _ targetDepth: Int,
        _ bloomPool: inout MutableSpan<UInt8>,
        base: Int
    ) {
        if targetDepth >= depth {
            return
        }
        let start =
            targetDepth < Self.inlineParentCap
            ? Int(inlineParentStarts[targetDepth])
            : Int(overflowParentStarts[targetDepth &- Self.inlineParentCap])
        let end = flatCount
        if start < end {
            if end <= Self.inlineHashCap {
                var i = start
                while i < end {
                    Self.removeHash(&bloomPool, base: base, inlineFlatHashes[i])
                    i &+= 1
                }
            } else {
                removeHashRangeOverflow(&bloomPool, base: base, start: start, end: end)
            }
        }
        flatCount = start
        depth = targetDepth
    }

    @inline(always)
    mutating func popParentsFast(
        _ count: Int32,
        _ bloomPool: inout MutableSpan<UInt8>,
        base: Int
    ) {
        if count <= 0 || depth == 0 {
            return
        }
        let targetDepth = max(0, depth &- Int(count))
        popToDepthFast(targetDepth, &bloomPool, base: base)
    }

    mutating func popToDepth(_ targetDepth: Int, _ bloomPool: inout MutableSpan<UInt8>) {
        if targetDepth >= depth {
            return
        }
        if slotId < 4 && bloomPool.count >= 16384 {
            popToDepthFast(targetDepth, &bloomPool, base: Int(slotId) &* 4096)
            return
        }
        let start =
            targetDepth < Self.inlineParentCap
            ? Int(inlineParentStarts[targetDepth])
            : Int(overflowParentStarts[targetDepth &- Self.inlineParentCap])
        let end = flatCount
        if start < end && fallbackCounts.count == 4096 {
            popParentFallback(start: start, end: end)
        }
        flatCount = start
        depth = targetDepth
    }

    mutating func popParents(_ count: Int32, _ bloomPool: inout MutableSpan<UInt8>) {
        if count <= 0 || depth == 0 {
            return
        }
        popToDepth(max(0, depth &- Int(count)), &bloomPool)
    }

    mutating func reset(_ bloomPool: inout MutableSpan<UInt8>) {
        if flatCount > 0 || hasSaturated {
            if slotId < 4 && bloomPool.count >= 16384 {
                let base = Int(slotId) &* 4096
                if hasSaturated {
                    Self.clearTable(&bloomPool, base: base)
                } else if flatCount <= Self.inlineHashCap {
                    var i = 0
                    let end = flatCount
                    while i < end {
                        Self.removeHash(&bloomPool, base: base, inlineFlatHashes[i])
                        i &+= 1
                    }
                } else {
                    removeHashRangeOverflow(&bloomPool, base: base, start: 0, end: flatCount)
                }
            } else if fallbackCounts.count == 4096 {
                resetFallback()
            }
        }
        hasSaturated = false
        depth = 0
        flatCount = 0
    }

    @inline(never)
    private mutating func resetFallback() {
        if hasSaturated {
            var i = 0
            while i < 4096 {
                fallbackCounts[i] = 0
                i &+= 1
            }
        } else {
            popParentFallback(start: 0, end: flatCount)
        }
    }

    @inline(never)
    private mutating func popParentFallback(start: Int, end: Int) {
        let inlineEnd = end < Self.inlineHashCap ? end : Self.inlineHashCap
        var i = start
        while i < inlineEnd {
            let hash = inlineFlatHashes[i]
            let slot1 = Int(hash & Self.tableMask)
            let c1 = fallbackCounts[slot1]
            if c1 > 0 && c1 < UInt8.max {
                fallbackCounts[slot1] = c1 &- 1
            }
            let slot2 = Int((hash >> 12) & Self.tableMask)
            let c2 = fallbackCounts[slot2]
            if c2 > 0 && c2 < UInt8.max {
                fallbackCounts[slot2] = c2 &- 1
            }
            i &+= 1
        }
        if end > Self.inlineHashCap {
            let ovSpan = overflowFlatHashes.span
            var j = start > Self.inlineHashCap ? (start &- Self.inlineHashCap) : 0
            let ovEnd = end &- Self.inlineHashCap
            while j < ovEnd {
                let hash = ovSpan[j]
                let slot1 = Int(hash & Self.tableMask)
                let c1 = fallbackCounts[slot1]
                if c1 > 0 && c1 < UInt8.max {
                    fallbackCounts[slot1] = c1 &- 1
                }
                let slot2 = Int((hash >> 12) & Self.tableMask)
                let c2 = fallbackCounts[slot2]
                if c2 > 0 && c2 < UInt8.max {
                    fallbackCounts[slot2] = c2 &- 1
                }
                j &+= 1
            }
        }
    }
}

private final class InvalidatorBloomFilter {
    var state = BloomFilterState()

    @inline(never)
    func resetState(_ bloomPool: inout MutableSpan<UInt8>) {
        state.reset(&bloomPool)
    }
}

@inline(always)
private func invBloomMissingHash(_ counts: Span<UInt8>, _ base: Int, _ h: UInt32) -> Bool {
    counts[base &+ Int(h & 4095)] == 0 || counts[base &+ Int((h >> 12) & 4095)] == 0
}

@inline(always)
private func invBloomFastRejectEntry(_ counts: Span<UInt8>, _ base: Int, _ cand: HotRuleEntry) -> Bool {
    if cand.hash0 == 0 {
        return false
    }
    if invBloomMissingHash(counts, base, cand.hash0) {
        return true
    }
    if cand.hash1 == 0 {
        return false
    }
    if invBloomMissingHash(counts, base, cand.hash1) {
        return true
    }
    if cand.hash2 == 0 {
        return false
    }
    if invBloomMissingHash(counts, base, cand.hash2) {
        return true
    }
    if cand.hash3 == 0 {
        return false
    }
    return invBloomMissingHash(counts, base, cand.hash3)
}

@inline(always)
private func invElementFlags(_ element: borrowing WebCore.Element) -> UInt32 {
    WebCore.elementSelectorQueryUInt32(element, 15, WTF.AtomString())
}

@inline(always)
private func invElementAssignedSlot(_ element: borrowing WebCore.Element) -> WebCore.Element? {
    WebCore.Style.styleInvalidationSlotElementAt(element, 0xFFFF_FFFF)
}

@inline(always)
private func invElementLastChild(_ element: borrowing WebCore.Element) -> WebCore.Element? {
    WebCore.elementTraverse(element, nil, 12)
}

@inline(never)
private func invScopeRuleSetsObjectForElement(
    _ element: borrowing WebCore.Element,
    _ session: borrowing SwiftInvalidationSession
) -> SwiftScopeRuleSetsObject? {
    session.resolvedScope = nil
    if WebCore.elementSelectorQueryUInt32(element, 16, WTF.AtomString()) == 0 {
        return nil
    }
    let result = session.resolvedScope
    session.resolvedScope = nil
    return result
}

@inline(never)
private func invShadowScopeRuleSetsObjectForHost(
    _ element: borrowing WebCore.Element,
    _ session: borrowing SwiftInvalidationSession
) -> SwiftScopeRuleSetsObject? {
    session.resolvedScope = nil
    if WebCore.elementSelectorQueryUInt32(element, 17, WTF.AtomString()) == 0 {
        return nil
    }
    let result = session.resolvedScope
    session.resolvedScope = nil
    return result
}

private struct InvFeatureScopes {
    var primary: FrozenScopeFeatures
    var primaryMayAffectShadow: Bool
    var extraCount: Int = 0
    var extra0: FrozenScopeFeatures? = nil
    var extra1: FrozenScopeFeatures? = nil
    var extra2: FrozenScopeFeatures? = nil
    var extra3: FrozenScopeFeatures? = nil
    var overflow: [FrozenScopeFeatures] = []

    @inline(always)
    func extra(at index: Int) -> FrozenScopeFeatures {
        switch index {
        case 0: return extra0!
        case 1: return extra1!
        case 2: return extra2!
        case 3: return extra3!
        default: return overflow[index &- 4]
        }
    }

    mutating func appendExtra(_ f: FrozenScopeFeatures) {
        switch extraCount {
        case 0: extra0 = f
        case 1: extra1 = f
        case 2: extra2 = f
        case 3: extra3 = f
        default: overflow.append(f)
        }
        extraCount &+= 1
    }
}

@inline(never)
private func invCollectFeatureScopes(
    _ element: borrowing WebCore.Element,
    _ cursor: WebCore.ElementCursor,
    elementScope: borrowing SwiftScopeRuleSetsObject,
    _ session: borrowing SwiftInvalidationSession
) -> InvFeatureScopes {
    let ff = cursor.fastFlags()
    if (ff & ((1 << 11) | (1 << 10) | (1 << 16))) == 0 {
        return InvFeatureScopes(
            primary: elementScope.ensureFrozenFeatures(),
            primaryMayAffectShadow: false
        )
    }

    let hasShadow = (ff & (1 << 11)) != 0
    var mayAffectShadow = false
    if hasShadow {
        let flags = invElementFlags(element)
        if (flags & invElemFlagShadowIsUA) != 0 {
            if elementScope.hasUserAgentPartRules {
                mayAffectShadow = true
            } else if (flags & invElemFlagIsMediaElement) != 0 && elementScope.hasCuePseudoElementRules {
                mayAffectShadow = true
            }
        }
    }

    var out = InvFeatureScopes(
        primary: elementScope.ensureFrozenFeatures(),
        primaryMayAffectShadow: mayAffectShadow
    )

    if hasShadow, let shadowScopeObj = invShadowScopeRuleSetsObjectForHost(element, session) {
        if shadowScopeObj.hasHostOrShadowTreeHostRules {
            out.appendExtra(shadowScopeObj.ensureFrozenFeatures())
        }
    }

    if (ff & (1 << 16)) != 0 {
        var slotOpt = invElementAssignedSlot(element)
        while let slot = slotOpt {
            if let slotScopeObj = invScopeRuleSetsObjectForElement(slot, session),
                slotScopeObj.hasSlottedPseudoElementRules
            {
                out.appendExtra(slotScopeObj.ensureFrozenFeatures())
            }
            slotOpt = invElementAssignedSlot(slot)
        }
    }

    if (ff & (1 << 10)) != 0 {
        WebCore.Style.styleInvalidationElementMutate(element, 4, 0)
    }
    return out
}

@inline(always)
private func invMatchInvalidationSelectorFast(
    storage: borrowing WebCore.CSSSelectorListStorage,
    startIndex: UInt32,
    element: WebCore.ElementCursor,
    scopeOrdinal: Int8
) -> Bool {
    if scopeOrdinal == 0 {
        if (element.fastFlags() & (1 << 14)) != 0 {
            let fast = WebCore.cursorMatchesRightmostCompoundFast(element, storage, false, startIndex)
            if fast == 0 {
                return false
            }
            if fast == 1 {
                return true
            }
        }
        let jitRes = WebCore.Style.styleInvalidationTryJITOrHas(
            element,
            WebCore.ElementCursor(),
            storage,
            startIndex,
            0,
            0
        )
        if jitRes >= 0 {
            return jitRes != 0
        }
    }
    return selectorCheckerMatchInvalidationFast(
        storage: storage,
        startIndex: startIndex,
        element: element,
        scopeOrdinal: scopeOrdinal,
        matchesAllHasScopes: false
    )
}

@inline(never)
private func invMatchInvalidationSelectorSlow(
    frozen: borrowing FrozenRuleSet,
    listSpan: Span<WebCore.CSSSelectorList>,
    slot: Int,
    startIndex: UInt32,
    element: WebCore.ElementCursor,
    scopeOrdinal: Int8
) -> Bool {
    if scopeOrdinal == 0 {
        if (element.fastFlags() & (1 << 14)) != 0 {
            let fast = WebCore.cursorMatchesListRightmostFast(
                element,
                listSpan[slot],
                false,
                startIndex,
                0,
                true
            )
            if fast >= 0 {
                return fast != 0
            }
        }
        let storage = frozen.selectorStorages[slot]
        let jitRes = WebCore.Style.styleInvalidationTryJITOrHas(
            element,
            WebCore.ElementCursor(),
            storage,
            startIndex,
            0,
            0
        )
        if jitRes >= 0 {
            return jitRes != 0
        }
        return selectorCheckerMatchInvalidationFast(
            storage: storage,
            startIndex: startIndex,
            element: element,
            scopeOrdinal: scopeOrdinal,
            matchesAllHasScopes: false
        )
    }
    return selectorCheckerMatchInvalidationFast(
        storage: frozen.selectorStorages[slot],
        startIndex: startIndex,
        element: element,
        scopeOrdinal: scopeOrdinal,
        matchesAllHasScopes: false
    )
}

private func invMatchesBucketRange(
    offset: Int,
    count: Int,
    frozen: borrowing FrozenRuleSet,
    hotSpan: Span<HotRuleEntry>,
    coldSpan: Span<ColdRuleMetadata>,
    listSpan: Span<WebCore.CSSSelectorList>,
    elementCursor: WebCore.ElementCursor,
    scopeOrdinal: Int32,
    bloomCounts: Span<UInt8>,
    bloomBase: Int = 0
) -> Bool {
    if count <= 0 {
        return false
    }
    let checkBloom = bloomCounts.count >= bloomBase &+ 4096
    let ord8 = Int8(truncatingIfNeeded: scopeOrdinal)
    let qf = elementCursor.fastFlags()
    let canUsePureFastHash =
        (qf & ((1 << 3) | (1 << 13))) == ((1 << 3) | (1 << 13))
        && ord8 == 0
    let hashNone = UInt8(WebCore.Style.MatchBasedOnRuleHash.None.rawValue)
    let end = offset &+ count
    var idx = offset
    while idx < end {
        let cand = hotSpan[idx]
        let curIdx = idx
        idx &+= 1
        let flags = cand.flags
        if (flags & HotRuleEntry.flagIsEnabled) == 0
            || (flags & HotRuleEntry.flagHasEmptyProperties) != 0
        {
            continue
        }
        if checkBloom && invBloomFastRejectEntry(bloomCounts, bloomBase, cand) {
            continue
        }
        if canUsePureFastHash
            && cand.matchBasedOnRuleHash != hashNone
            && (flags & HotRuleEntry.flagIsPureFastHash) != 0
            && (flags & HotRuleEntry.flagHasContainerOrScope) == 0
            && cand.h0 == 0
        {
            return true
        }
        let cold = coldSpan[curIdx]
        let slot = Int(cold.storageSlot)
        if slot < listSpan.count {
            if invMatchInvalidationSelectorSlow(
                frozen: frozen,
                listSpan: listSpan,
                slot: slot,
                startIndex: cold.selectorIndex,
                element: elementCursor,
                scopeOrdinal: ord8
            ) {
                return true
            }
        }
    }
    return false
}

@inline(always)
private func invCheckBucket(
    _ offset: Int,
    _ count: Int,
    frozen: borrowing FrozenRuleSet,
    hotSpan: Span<HotRuleEntry>,
    coldSpan: Span<ColdRuleMetadata>,
    listSpan: Span<WebCore.CSSSelectorList>,
    cursor: WebCore.ElementCursor,
    scopeOrdinal: Int32 = 0,
    bloomCounts: Span<UInt8>,
    bloomBase: Int = 0
) -> Bool {
    count > 0
        && invMatchesBucketRange(
            offset: offset,
            count: count,
            frozen: frozen,
            hotSpan: hotSpan,
            coldSpan: coldSpan,
            listSpan: listSpan,
            elementCursor: cursor,
            scopeOrdinal: scopeOrdinal,
            bloomCounts: bloomCounts,
            bloomBase: bloomBase
        )
}

@inline(always)
private func invCheckBucketRange(
    _ range: RuleBucketRange,
    frozen: borrowing FrozenRuleSet,
    hotSpan: Span<HotRuleEntry>,
    coldSpan: Span<ColdRuleMetadata>,
    listSpan: Span<WebCore.CSSSelectorList>,
    cursor: WebCore.ElementCursor,
    scopeOrdinal: Int32 = 0,
    bloomCounts: Span<UInt8>,
    bloomBase: Int = 0
) -> Bool {
    range.count > 0
        && invMatchesBucketRange(
            offset: Int(range.offset),
            count: Int(range.count),
            frozen: frozen,
            hotSpan: hotSpan,
            coldSpan: coldSpan,
            listSpan: listSpan,
            elementCursor: cursor,
            scopeOrdinal: scopeOrdinal,
            bloomCounts: bloomCounts,
            bloomBase: bloomBase
        )
}

@inline(always)
private func invElementMatchesAnyRuleWithSpans(
    frozen: borrowing FrozenRuleSet,
    bucketsSpan: Span<RuleBucketSlot>,
    hotSpan: Span<HotRuleEntry>,
    coldSpan: Span<ColdRuleMetadata>,
    listSpan: Span<WebCore.CSSSelectorList>,
    cursor: WebCore.ElementCursor,
    bloomCounts: Span<UInt8>,
    bloomBase: Int = 0
) -> Bool {
    let mask = frozen.nonEmptyMask
    let qf = cursor.fastFlags()
    let isHTMLElement = (qf & (1 << 3)) != 0
    let pseudoMask = isHTMLElement ? frozen.universalHTMLPseudoTypesMask : frozen.universalPseudoTypesMask
    if mask == 0 && pseudoMask == 0 {
        return false
    }
    let isCaseInsensitiveForHTML = isHTMLElement && (qf & (1 << 13)) != 0
    let emptyBloom = Span<UInt8>()

    if (mask & FrozenRuleSet.maskShadowPseudo) != 0 && (qf & (1 << 10)) != 0 {
        let uaKey = WebCore.cursorAtomKey(cursor, 4, 0)
        if uaKey != 0 {
            let (off, cnt) = frozen.lookupShadowPseudo(bucketsSpan, uaKey)
            if invCheckBucket(off, cnt, frozen: frozen, hotSpan: hotSpan, coldSpan: coldSpan, listSpan: listSpan, cursor: cursor, bloomCounts: bloomCounts, bloomBase: bloomBase) {
                return true
            }
        }
    }

    if (mask & FrozenRuleSet.maskId) != 0 && (qf & (1 << 0)) != 0 {
        let idKey = WebCore.cursorAtomKey(cursor, 0, 0)
        if idKey != 0 {
            let (off, cnt) = frozen.lookupId(bucketsSpan, idKey)
            if invCheckBucket(off, cnt, frozen: frozen, hotSpan: hotSpan, coldSpan: coldSpan, listSpan: listSpan, cursor: cursor, bloomCounts: bloomCounts, bloomBase: bloomBase) {
                return true
            }
        }
    }

    if (mask & FrozenRuleSet.maskClass) != 0 && (qf & (1 << 1)) != 0 {
        var inlineClasses = InlineArray<8, WebCore.CSSSelectorMutableUInt64Span.Element>(repeating: 0)
        var inlineSpan = inlineClasses.mutableSpan
        let total = Int(WebCore.cursorFillClassKeys(cursor, &inlineSpan))
        let inlineLimit = total < 8 ? total : 8
        var i = 0
        while i < inlineLimit {
            let classKey = UInt64(inlineClasses[i])
            if classKey != 0 {
                let (off, cnt) = frozen.lookupClass(bucketsSpan, classKey)
                if invCheckBucket(off, cnt, frozen: frozen, hotSpan: hotSpan, coldSpan: coldSpan, listSpan: listSpan, cursor: cursor, bloomCounts: bloomCounts, bloomBase: bloomBase) {
                    return true
                }
            }
            i &+= 1
        }
        var j = 8
        while j < total {
            let classKey = WebCore.cursorAtomKey(cursor, 1, UInt32(truncatingIfNeeded: j))
            if classKey != 0 {
                let (off, cnt) = frozen.lookupClass(bucketsSpan, classKey)
                if invCheckBucket(off, cnt, frozen: frozen, hotSpan: hotSpan, coldSpan: coldSpan, listSpan: listSpan, cursor: cursor, bloomCounts: bloomCounts, bloomBase: bloomBase) {
                    return true
                }
            }
            j &+= 1
        }
    }

    let attrMask = isCaseInsensitiveForHTML ? FrozenRuleSet.maskAttrLower : FrozenRuleSet.maskAttrLocal
    if (mask & attrMask) != 0 && (qf & (1 << 2)) != 0 {
        var inlineAttrs = InlineArray<16, WebCore.CSSSelectorMutableUInt64Span.Element>(repeating: 0)
        var inlineSpan = inlineAttrs.mutableSpan
        let total = Int(WebCore.cursorFillAttrKeys(cursor, &inlineSpan, isCaseInsensitiveForHTML))
        let inlineLimit = total < 16 ? total : 16
        var i = 0
        while i < inlineLimit {
            let key = UInt64(inlineAttrs[i])
            let (off, cnt) =
                isCaseInsensitiveForHTML
                ? frozen.lookupAttrLower(bucketsSpan, key)
                : frozen.lookupAttrLocal(bucketsSpan, key)
            if invCheckBucket(off, cnt, frozen: frozen, hotSpan: hotSpan, coldSpan: coldSpan, listSpan: listSpan, cursor: cursor, bloomCounts: bloomCounts, bloomBase: bloomBase) {
                return true
            }
            i &+= 1
        }
        if total > 16 {
            var overflow = [WebCore.CSSSelectorMutableUInt64Span.Element](repeating: 0, count: total)
            var overflowSpan = overflow.mutableSpan
            _ = WebCore.cursorFillAttrKeys(cursor, &overflowSpan, isCaseInsensitiveForHTML)
            var j = 16
            while j < total {
                let key = UInt64(overflow[j])
                let (off, cnt) =
                    isCaseInsensitiveForHTML
                    ? frozen.lookupAttrLower(bucketsSpan, key)
                    : frozen.lookupAttrLocal(bucketsSpan, key)
                if invCheckBucket(off, cnt, frozen: frozen, hotSpan: hotSpan, coldSpan: coldSpan, listSpan: listSpan, cursor: cursor, bloomCounts: bloomCounts, bloomBase: bloomBase) {
                    return true
                }
                j &+= 1
            }
        }
    }

    if (mask & FrozenRuleSet.maskLink) != 0
        && (qf & (1 << 9)) != 0
        && invCheckBucketRange(frozen.linkRulesRange, frozen: frozen, hotSpan: hotSpan, coldSpan: coldSpan, listSpan: listSpan, cursor: cursor, bloomCounts: bloomCounts, bloomBase: bloomBase)
    {
        return true
    }

    if (mask & FrozenRuleSet.maskFocus) != 0
        && invCheckBucketRange(frozen.focusRulesRange, frozen: frozen, hotSpan: hotSpan, coldSpan: coldSpan, listSpan: listSpan, cursor: cursor, bloomCounts: bloomCounts, bloomBase: bloomBase)
    {
        return true
    }

    if (mask & FrozenRuleSet.maskFocusVisible) != 0
        && invCheckBucketRange(frozen.focusVisibleRulesRange, frozen: frozen, hotSpan: hotSpan, coldSpan: coldSpan, listSpan: listSpan, cursor: cursor, bloomCounts: bloomCounts, bloomBase: bloomBase)
    {
        return true
    }

    if (mask & FrozenRuleSet.maskFullscreen) != 0
        && invCheckBucketRange(frozen.fullscreenRulesRange, frozen: frozen, hotSpan: hotSpan, coldSpan: coldSpan, listSpan: listSpan, cursor: cursor, bloomCounts: bloomCounts, bloomBase: bloomBase)
    {
        return true
    }

    if (mask & FrozenRuleSet.maskRoot) != 0
        && cursor == cursor.step(WebCore.ElementCursor(), 2)
        && invCheckBucketRange(frozen.rootElementRulesRange, frozen: frozen, hotSpan: hotSpan, coldSpan: coldSpan, listSpan: listSpan, cursor: cursor, bloomCounts: bloomCounts, bloomBase: bloomBase)
    {
        return true
    }

    let tagMask = isCaseInsensitiveForHTML ? FrozenRuleSet.maskTagLower : FrozenRuleSet.maskTagUpper
    if (mask & tagMask) != 0 {
        if isCaseInsensitiveForHTML {
            let tagKey = WebCore.cursorAtomKey(cursor, 2, 0)
            let (off, cnt) = frozen.lookupTagLower(bucketsSpan, tagKey)
            if invCheckBucket(off, cnt, frozen: frozen, hotSpan: hotSpan, coldSpan: coldSpan, listSpan: listSpan, cursor: cursor, bloomCounts: bloomCounts, bloomBase: bloomBase) {
                return true
            }
        } else if let element = cursor.targetElement() {
            let (off, cnt) = frozen.lookupTagUpper(bucketsSpan, WebCore.atomStringIdentity(WebCore.elementLocalNameCopy(element)))
            if invCheckBucket(off, cnt, frozen: frozen, hotSpan: hotSpan, coldSpan: coldSpan, listSpan: listSpan, cursor: cursor, bloomCounts: bloomCounts, bloomBase: bloomBase) {
                return true
            }
        }
    }

    if (mask & FrozenRuleSet.maskUniversal) != 0
        && invCheckBucketRange(frozen.universalRulesRange, frozen: frozen, hotSpan: hotSpan, coldSpan: coldSpan, listSpan: listSpan, cursor: cursor, bloomCounts: bloomCounts, bloomBase: bloomBase)
    {
        return true
    }

    if pseudoMask != 0 {
        return true
    }

    if (mask & FrozenRuleSet.maskSlotted) != 0
        && cursor.hasFlag(16)
        && invCheckBucketRange(frozen.slottedRulesRange, frozen: frozen, hotSpan: hotSpan, coldSpan: coldSpan, listSpan: listSpan, cursor: cursor, scopeOrdinal: 1, bloomCounts: emptyBloom)
    {
        return true
    }

    if (qf & (1 << 11)) != 0 {
        if (mask & FrozenRuleSet.maskShadowHostUniversal) != 0
            && invCheckBucketRange(frozen.shadowHostUniversalRulesRange, frozen: frozen, hotSpan: hotSpan, coldSpan: coldSpan, listSpan: listSpan, cursor: cursor, scopeOrdinal: 127, bloomCounts: emptyBloom)
        {
            return true
        }
        if (mask & FrozenRuleSet.maskHost) != 0
            && invCheckBucketRange(frozen.hostRulesRange, frozen: frozen, hotSpan: hotSpan, coldSpan: coldSpan, listSpan: listSpan, cursor: cursor, scopeOrdinal: 127, bloomCounts: emptyBloom)
        {
            return true
        }
    }

    if (mask & FrozenRuleSet.maskPart) != 0
        && (qf & (1 << 10)) != 0
        && cursor.hasFlag(17)
        && invCheckBucketRange(frozen.partRulesRange, frozen: frozen, hotSpan: hotSpan, coldSpan: coldSpan, listSpan: listSpan, cursor: cursor, scopeOrdinal: 0, bloomCounts: emptyBloom)
    {
        return true
    }

    return false
}

private func invElementMatchesAnyRule(
    frozen: borrowing FrozenRuleSet,
    cursor: WebCore.ElementCursor,
    bloomCounts: Span<UInt8>,
    bloomBase: Int = 0
) -> Bool {
    invElementMatchesAnyRuleWithSpans(
        frozen: frozen,
        bucketsSpan: frozen.allBuckets.span,
        hotSpan: frozen.hotEntries.span,
        coldSpan: frozen.coldEntries.span,
        listSpan: frozen.selectorLists.span,
        cursor: cursor,
        bloomCounts: bloomCounts,
        bloomBase: bloomBase
    )
}

@inline(never)
private func invInvalidateAssignedElements(_ slotElement: borrowing WebCore.Element) {
    var index: UInt32 = 0
    while let assigned = WebCore.Style.styleInvalidationSlotElementAt(slotElement, index) {
        index &+= 1
        let assignedFlags = invElementFlags(assigned)
        let assignedSnap = WebCore.elementSelectorSnapshot(assigned)
        if (assignedFlags & invElemFlagIsSlot) != 0
            && (assignedSnap.flags & WebCore.ElementSelectorSnapshot.isInShadowTree) != 0
        {
            invInvalidateAssignedElements(assigned)
            continue
        }
        assigned.invalidateStyle()
        if let uaFirst = WebCore.elementTraverse(assigned, nil, 14) {
            var topOpt: WebCore.Element? = uaFirst
            while let top = topOpt {
                var curOpt: WebCore.Element? = top
                while let cur = curOpt {
                    if !WebCore.elementUserAgentPartCopy(cur).isEmpty() {
                        cur.invalidateStyle()
                    }
                    curOpt = WebCore.elementNextDescendant(cur, top, false)
                }
                topOpt = WebCore.elementNextSibling(top)
            }
        }
    }
}

private func invInvalidateShadowPartsFromFirstChild(_ firstShadowChild: WebCore.Element?) {
    if let first = firstShadowChild {
        WebCore.Style.styleInvalidationElementMutate(first, 7, 0)
    }
}

private func invInvalidateUserAgentParts(
    firstShadowChild: WebCore.Element?,
    entries: Span<PendingMatchElementEntry>
) {
    var topOpt = firstShadowChild
    while let top = topOpt {
        var curOpt: WebCore.Element? = top
        while let cur = curOpt {
            let part = WebCore.elementUserAgentPartCopy(cur)
            if !part.isEmpty() {
                let partId = WebCore.atomStringIdentity(part)
                var i = 0
                let count = entries.count
                while i < count {
                    if entries[i].frozen.lookupShadowPseudo(partId).count > 0 {
                        cur.invalidateStyle()
                        break
                    }
                    i &+= 1
                }
            }
            curOpt = WebCore.elementNextDescendant(cur, top, false)
        }
        topOpt = WebCore.elementNextSibling(top)
    }
}

@inline(never)
private func invInvalidateInShadowTreeIfNeeded(
    cursor: WebCore.ElementCursor,
    session: borrowing SwiftInvalidationSession,
    entries: Span<PendingMatchElementEntry>,
    ruleInfo: InvalidatorRuleInformation,
    bloomPool: inout MutableSpan<UInt8>,
    traversalCount: inout Int
) {
    let firstShadowCursor = cursor.step(WebCore.ElementCursor(), 0)
    guard !firstShadowCursor.isNull(), let element = cursor.targetElement() else {
        return
    }
    let flags = invElementFlags(element)
    let isUAShadow = (flags & invElemFlagShadowIsUA) != 0

    if ruleInfo.hasUserAgentPartRules && isUAShadow {
        invInvalidateUserAgentParts(firstShadowChild: firstShadowCursor.targetElement(), entries: entries)
    }

    if ruleInfo.hasHostPseudoClassRulesMatchingInShadowTree {
        var shadowFilter: InvalidatorBloomFilter? = nil
        var childCursor = firstShadowCursor
        while !childCursor.isNull() {
            if let f = shadowFilter {
                f.state.reset(&bloomPool)
            }
            invInvalidateStyleForTree(
                root: childCursor,
                session: session,
                entries: entries,
                ruleInfo: ruleInfo,
                useBloom: true,
                bloomFilter: &shadowFilter,
                bloomPool: &bloomPool,
                traversalCount: &traversalCount
            )
            childCursor = childCursor.nextElementSibling()
        }
        if let f = shadowFilter {
            session.releaseBloomFilter(f, &bloomPool)
        }
    }

    if ruleInfo.hasCuePseudoElementRules && (flags & invElemFlagIsMediaElement) != 0 {
        element.invalidateStyleForSubtree()
    }

    if ruleInfo.hasPartPseudoElementRules && !isUAShadow {
        invInvalidateShadowPartsFromFirstChild(firstShadowCursor.targetElement())
    }
}

/// Returns `true` when descendants of `cursor` should also be checked (`CheckDescendants::Yes`).
private func invInvalidateIfNeeded(
    cursor: WebCore.ElementCursor,
    session: borrowing SwiftInvalidationSession,
    entries: Span<PendingMatchElementEntry>,
    ruleInfo: InvalidatorRuleInformation,
    bloomPool: inout MutableSpan<UInt8>,
    bloomBase: Int = -1,
    fallbackCounts: Span<UInt8> = Span<UInt8>(),
    traversalCount: inout Int
) -> Bool {
    traversalCount &+= 1
    let ff = cursor.fastFlags()
    if (ff & (1 << 11)) != 0 {
        invInvalidateInShadowTreeIfNeeded(
            cursor: cursor,
            session: session,
            entries: entries,
            ruleInfo: ruleInfo,
            bloomPool: &bloomPool,
            traversalCount: &traversalCount
        )
    }

    if ruleInfo.hasSlottedPseudoElementRules && (ff & (1 << 22)) != 0,
        let slotEl = cursor.targetElement()
    {
        invInvalidateAssignedElements(slotEl)
    }

    let qf = cursor.quickFlags()
    if (qf & (1 << 21)) != 0 {
        return false
    }
    if (qf & ((1 << 19) | (1 << 20))) == ((1 << 19) | (1 << 20)) {
        return true
    }

    if bloomBase >= 0 {
        let bloomCounts = bloomPool.span
        var eIdx = 0
        let eCount = entries.count
        while eIdx < eCount {
            let entry = entries[eIdx]
            let matched = invElementMatchesAnyRule(
                frozen: entry.frozen,
                cursor: cursor,
                bloomCounts: bloomCounts,
                bloomBase: bloomBase
            )
            if entry.isNegation ? !matched : matched {
                cursor.targetElement()?.invalidateStyle()
                break
            }
            eIdx &+= 1
        }
    } else {
        var eIdx = 0
        let eCount = entries.count
        while eIdx < eCount {
            let entry = entries[eIdx]
            let matched = invElementMatchesAnyRule(
                frozen: entry.frozen,
                cursor: cursor,
                bloomCounts: fallbackCounts,
                bloomBase: 0
            )
            if entry.isNegation ? !matched : matched {
                cursor.targetElement()?.invalidateStyle()
                break
            }
            eIdx &+= 1
        }
    }
    return true
}

@inline(never)
private func invInvalidateIfNeededFallback(
    cursor: WebCore.ElementCursor,
    session: borrowing SwiftInvalidationSession,
    entries: Span<PendingMatchElementEntry>,
    ruleInfo: InvalidatorRuleInformation,
    bf: inout BloomFilterState,
    bloomPool: inout MutableSpan<UInt8>,
    traversalCount: inout Int
) -> Bool {
    return invInvalidateIfNeeded(
        cursor: cursor,
        session: session,
        entries: entries,
        ruleInfo: ruleInfo,
        bloomPool: &bloomPool,
        bloomBase: -1,
        fallbackCounts: bf.fallbackCounts.span,
        traversalCount: &traversalCount
    )
}

/// Checks whether `cursor` needs invalidation using the active Bloom filter's 4 KB table.
@inline(always)
private func invInvalidateIfNeededWithState(
    cursor: WebCore.ElementCursor,
    session: borrowing SwiftInvalidationSession,
    entries: Span<PendingMatchElementEntry>,
    ruleInfo: InvalidatorRuleInformation,
    useBloom: Bool,
    bloomState: inout BloomFilterState,
    bloomPool: inout MutableSpan<UInt8>,
    traversalCount: inout Int
) -> Bool {
    if useBloom && bloomState.isActive && bloomState.isInitialized {
        if bloomState.slotId < 4 && bloomPool.count >= 16384 {
            return invInvalidateIfNeeded(
                cursor: cursor,
                session: session,
                entries: entries,
                ruleInfo: ruleInfo,
                bloomPool: &bloomPool,
                bloomBase: Int(bloomState.slotId) &* 4096,
                traversalCount: &traversalCount
            )
        }
        return invInvalidateIfNeededFallback(
            cursor: cursor,
            session: session,
            entries: entries,
            ruleInfo: ruleInfo,
            bf: &bloomState,
            bloomPool: &bloomPool,
            traversalCount: &traversalCount
        )
    }
    return invInvalidateIfNeeded(
        cursor: cursor,
        session: session,
        entries: entries,
        ruleInfo: ruleInfo,
        bloomPool: &bloomPool,
        bloomBase: -1,
        traversalCount: &traversalCount
    )
}

@inline(always)
private func invInvalidateIfNeededWithFilter(
    cursor: WebCore.ElementCursor,
    session: borrowing SwiftInvalidationSession,
    entries: Span<PendingMatchElementEntry>,
    ruleInfo: InvalidatorRuleInformation,
    useBloom: Bool,
    bloomFilter: InvalidatorBloomFilter?,
    bloomPool: inout MutableSpan<UInt8>,
    traversalCount: inout Int
) -> Bool {
    if useBloom, let bf = bloomFilter {
        return invInvalidateIfNeededWithState(
            cursor: cursor,
            session: session,
            entries: entries,
            ruleInfo: ruleInfo,
            useBloom: true,
            bloomState: &bf.state,
            bloomPool: &bloomPool,
            traversalCount: &traversalCount
        )
    }
    return invInvalidateIfNeeded(
        cursor: cursor,
        session: session,
        entries: entries,
        ruleInfo: ruleInfo,
        bloomPool: &bloomPool,
        bloomBase: -1,
        traversalCount: &traversalCount
    )
}

@inline(always)
private func invInvalidateSingleEntryIfNeeded(
    cursor: WebCore.ElementCursor,
    session: borrowing SwiftInvalidationSession,
    entries: Span<PendingMatchElementEntry>,
    singleFrozen: borrowing FrozenRuleSet,
    singleIsNeg: Bool,
    bucketsSpan: Span<RuleBucketSlot>,
    hotSpan: Span<HotRuleEntry>,
    coldSpan: Span<ColdRuleMetadata>,
    listSpan: Span<WebCore.CSSSelectorList>,
    ruleInfo: InvalidatorRuleInformation,
    hasSlotted: Bool,
    usePoolBloom: Bool,
    poolBloomBase: Int,
    fallbackCounts: Span<UInt8>,
    bloomPool: inout MutableSpan<UInt8>,
    traversalCount: inout Int
) -> Bool {
    traversalCount &+= 1
    let ff = cursor.fastFlags()
    if (ff & ((1 << 11) | (1 << 22))) != 0 {
        if (ff & (1 << 11)) != 0 {
            invInvalidateInShadowTreeIfNeeded(
                cursor: cursor,
                session: session,
                entries: entries,
                ruleInfo: ruleInfo,
                bloomPool: &bloomPool,
                traversalCount: &traversalCount
            )
        }
        if hasSlotted && (ff & (1 << 22)) != 0,
            let slotEl = cursor.targetElement()
        {
            invInvalidateAssignedElements(slotEl)
        }
    }

    let qf = cursor.quickFlags()
    if (qf & (1 << 21)) != 0 {
        return false
    }
    if (qf & ((1 << 19) | (1 << 20))) == ((1 << 19) | (1 << 20)) {
        return true
    }

    let matched: Bool
    if usePoolBloom {
        matched = invElementMatchesAnyRuleWithSpans(
            frozen: singleFrozen,
            bucketsSpan: bucketsSpan,
            hotSpan: hotSpan,
            coldSpan: coldSpan,
            listSpan: listSpan,
            cursor: cursor,
            bloomCounts: bloomPool.span,
            bloomBase: poolBloomBase
        )
    } else {
        matched = invElementMatchesAnyRuleWithSpans(
            frozen: singleFrozen,
            bucketsSpan: bucketsSpan,
            hotSpan: hotSpan,
            coldSpan: coldSpan,
            listSpan: listSpan,
            cursor: cursor,
            bloomCounts: fallbackCounts,
            bloomBase: 0
        )
    }
    if singleIsNeg ? !matched : matched {
        cursor.targetElement()?.invalidateStyle()
    }
    return true
}

@inline(never)
private func invWalkDescendantsSingleWithBloom(
    root: WebCore.ElementCursor,
    firstChild: WebCore.ElementCursor,
    session: borrowing SwiftInvalidationSession,
    entries: Span<PendingMatchElementEntry>,
    singleFrozen: borrowing FrozenRuleSet,
    singleIsNeg: Bool,
    ruleInfo: InvalidatorRuleInformation,
    bloomState: inout BloomFilterState,
    bloomPool: inout MutableSpan<UInt8>,
    traversalCount: inout Int
) {
    let bucketsSpan = singleFrozen.allBuckets.span
    let hotSpan = singleFrozen.hotEntries.span
    let coldSpan = singleFrozen.coldEntries.span
    let listSpan = singleFrozen.selectorLists.span
    bloomState.pushParentInitializingIfNeeded(root, &bloomPool)
    let parentDepth = bloomState.depth &- 1
    let hasSlotted = ruleInfo.hasSlottedPseudoElementRules
    let usePoolBloom = bloomState.slotId < 4 && bloomPool.count >= 16384
    let poolBloomBase = usePoolBloom ? (Int(bloomState.slotId) &* 4096) : -1
    var cur = firstChild

    if usePoolBloom {
        let emptyFallback = Span<UInt8>()
        while !cur.isNull() {
            let checkDescendants = invInvalidateSingleEntryIfNeeded(
                cursor: cur,
                session: session,
                entries: entries,
                singleFrozen: singleFrozen,
                singleIsNeg: singleIsNeg,
                bucketsSpan: bucketsSpan,
                hotSpan: hotSpan,
                coldSpan: coldSpan,
                listSpan: listSpan,
                ruleInfo: ruleInfo,
                hasSlotted: hasSlotted,
                usePoolBloom: true,
                poolBloomBase: poolBloomBase,
                fallbackCounts: emptyFallback,
                bloomPool: &bloomPool,
                traversalCount: &traversalCount
            )
            var popCount: Int32 = 0
            let next = WebCore.cursorStepDescendant(cur, root, checkDescendants, &popCount)
            if !next.isNull() {
                if popCount < 0 {
                    bloomState.pushParentFast(cur, &bloomPool, base: poolBloomBase)
                } else if popCount > 0 {
                    bloomState.popParentsFast(popCount, &bloomPool, base: poolBloomBase)
                }
            }
            cur = next
        }
        bloomState.popToDepthFast(parentDepth, &bloomPool, base: poolBloomBase)
    } else {
        while !cur.isNull() {
            let checkDescendants = invInvalidateSingleEntryIfNeeded(
                cursor: cur,
                session: session,
                entries: entries,
                singleFrozen: singleFrozen,
                singleIsNeg: singleIsNeg,
                bucketsSpan: bucketsSpan,
                hotSpan: hotSpan,
                coldSpan: coldSpan,
                listSpan: listSpan,
                ruleInfo: ruleInfo,
                hasSlotted: hasSlotted,
                usePoolBloom: false,
                poolBloomBase: -1,
                fallbackCounts: bloomState.fallbackCounts.span,
                bloomPool: &bloomPool,
                traversalCount: &traversalCount
            )
            var popCount: Int32 = 0
            let next = WebCore.cursorStepDescendant(cur, root, checkDescendants, &popCount)
            if !next.isNull() {
                if popCount < 0 {
                    bloomState.pushParent(cur, &bloomPool)
                } else if popCount > 0 {
                    bloomState.popParents(popCount, &bloomPool)
                }
            }
            cur = next
        }
        bloomState.popToDepth(parentDepth, &bloomPool)
    }
}

@inline(never)
private func invInvalidateStyleForDescendantsSingle(
    root: WebCore.ElementCursor,
    firstChild: WebCore.ElementCursor,
    session: borrowing SwiftInvalidationSession,
    entries: Span<PendingMatchElementEntry>,
    singleFrozen: borrowing FrozenRuleSet,
    singleIsNeg: Bool,
    ruleInfo: InvalidatorRuleInformation,
    useBloom: Bool,
    bloomFilter: inout InvalidatorBloomFilter?,
    bloomPool: inout MutableSpan<UInt8>,
    traversalCount: inout Int
) {
    if useBloom {
        let bf: InvalidatorBloomFilter
        if let existing = bloomFilter {
            bf = existing
        } else {
            bf = session.acquireBloomFilter(hasPool: bloomPool.count >= 16384)
            bloomFilter = bf
        }
        invWalkDescendantsSingleWithBloom(
            root: root,
            firstChild: firstChild,
            session: session,
            entries: entries,
            singleFrozen: singleFrozen,
            singleIsNeg: singleIsNeg,
            ruleInfo: ruleInfo,
            bloomState: &bf.state,
            bloomPool: &bloomPool,
            traversalCount: &traversalCount
        )
        return
    }
    let bucketsSpan = singleFrozen.allBuckets.span
    let hotSpan = singleFrozen.hotEntries.span
    let coldSpan = singleFrozen.coldEntries.span
    let listSpan = singleFrozen.selectorLists.span
    let hasSlotted = ruleInfo.hasSlottedPseudoElementRules
    let emptyFallback = Span<UInt8>()
    var cur = firstChild
    while !cur.isNull() {
        let checkDescendants = invInvalidateSingleEntryIfNeeded(
            cursor: cur,
            session: session,
            entries: entries,
            singleFrozen: singleFrozen,
            singleIsNeg: singleIsNeg,
            bucketsSpan: bucketsSpan,
            hotSpan: hotSpan,
            coldSpan: coldSpan,
            listSpan: listSpan,
            ruleInfo: ruleInfo,
            hasSlotted: hasSlotted,
            usePoolBloom: false,
            poolBloomBase: -1,
            fallbackCounts: emptyFallback,
            bloomPool: &bloomPool,
            traversalCount: &traversalCount
        )
        var popCount: Int32 = 0
        cur = WebCore.cursorStepDescendant(cur, root, checkDescendants, &popCount)
    }
}

@inline(never)
private func invWalkDescendantsMultiWithBloom(
    root: WebCore.ElementCursor,
    firstChild: WebCore.ElementCursor,
    session: borrowing SwiftInvalidationSession,
    entries: Span<PendingMatchElementEntry>,
    ruleInfo: InvalidatorRuleInformation,
    bloomState: inout BloomFilterState,
    bloomPool: inout MutableSpan<UInt8>,
    traversalCount: inout Int
) {
    bloomState.pushParentInitializingIfNeeded(root, &bloomPool)
    let parentDepth = bloomState.depth &- 1
    let usePoolBloom = bloomState.slotId < 4 && bloomPool.count >= 16384
    let poolBloomBase = usePoolBloom ? (Int(bloomState.slotId) &* 4096) : -1
    var cur = firstChild

    if usePoolBloom {
        while !cur.isNull() {
            let checkDescendants = invInvalidateIfNeeded(
                cursor: cur,
                session: session,
                entries: entries,
                ruleInfo: ruleInfo,
                bloomPool: &bloomPool,
                bloomBase: poolBloomBase,
                traversalCount: &traversalCount
            )
            var popCount: Int32 = 0
            let next = WebCore.cursorStepDescendant(cur, root, checkDescendants, &popCount)
            if !next.isNull() {
                if popCount < 0 {
                    bloomState.pushParentFast(cur, &bloomPool, base: poolBloomBase)
                } else if popCount > 0 {
                    bloomState.popParentsFast(popCount, &bloomPool, base: poolBloomBase)
                }
            }
            cur = next
        }
        bloomState.popToDepthFast(parentDepth, &bloomPool, base: poolBloomBase)
    } else {
        while !cur.isNull() {
            let checkDescendants = invInvalidateIfNeededFallback(
                cursor: cur,
                session: session,
                entries: entries,
                ruleInfo: ruleInfo,
                bf: &bloomState,
                bloomPool: &bloomPool,
                traversalCount: &traversalCount
            )
            var popCount: Int32 = 0
            let next = WebCore.cursorStepDescendant(cur, root, checkDescendants, &popCount)
            if !next.isNull() {
                if popCount < 0 {
                    bloomState.pushParent(cur, &bloomPool)
                } else if popCount > 0 {
                    bloomState.popParents(popCount, &bloomPool)
                }
            }
            cur = next
        }
        bloomState.popToDepth(parentDepth, &bloomPool)
    }
}

private func invInvalidateStyleForDescendants(
    root: WebCore.ElementCursor,
    session: borrowing SwiftInvalidationSession,
    entries: Span<PendingMatchElementEntry>,
    ruleInfo: InvalidatorRuleInformation,
    useBloom: Bool,
    bloomFilter: inout InvalidatorBloomFilter?,
    bloomPool: inout MutableSpan<UInt8>,
    traversalCount: inout Int
) {
    var dummyPop: Int32 = 0
    let firstChild = WebCore.cursorStepDescendant(root, root, true, &dummyPop)
    if firstChild.isNull() {
        return
    }
    if entries.count == 1 {
        let singleEntry = entries[0]
        invInvalidateStyleForDescendantsSingle(
            root: root,
            firstChild: firstChild,
            session: session,
            entries: entries,
            singleFrozen: singleEntry.frozen,
            singleIsNeg: singleEntry.isNegation,
            ruleInfo: ruleInfo,
            useBloom: useBloom,
            bloomFilter: &bloomFilter,
            bloomPool: &bloomPool,
            traversalCount: &traversalCount
        )
        return
    }
    if useBloom {
        let bf: InvalidatorBloomFilter
        if let existing = bloomFilter {
            bf = existing
        } else {
            bf = session.acquireBloomFilter(hasPool: bloomPool.count >= 16384)
            bloomFilter = bf
        }
        invWalkDescendantsMultiWithBloom(
            root: root,
            firstChild: firstChild,
            session: session,
            entries: entries,
            ruleInfo: ruleInfo,
            bloomState: &bf.state,
            bloomPool: &bloomPool,
            traversalCount: &traversalCount
        )
        return
    }
    var cur = firstChild
    while !cur.isNull() {
        let checkDescendants = invInvalidateIfNeeded(
            cursor: cur,
            session: session,
            entries: entries,
            ruleInfo: ruleInfo,
            bloomPool: &bloomPool,
            bloomBase: -1,
            traversalCount: &traversalCount
        )
        var popCount: Int32 = 0
        cur = WebCore.cursorStepDescendant(cur, root, checkDescendants, &popCount)
    }
}

@inline(never)
private func invInvalidateTreeRootWithBloomState(
    root: WebCore.ElementCursor,
    session: borrowing SwiftInvalidationSession,
    entries: Span<PendingMatchElementEntry>,
    singleFrozen: borrowing FrozenRuleSet,
    singleIsNeg: Bool,
    bucketsSpan: Span<RuleBucketSlot>,
    hotSpan: Span<HotRuleEntry>,
    coldSpan: Span<ColdRuleMetadata>,
    listSpan: Span<WebCore.CSSSelectorList>,
    ruleInfo: InvalidatorRuleInformation,
    bloomState: inout BloomFilterState,
    bloomPool: inout MutableSpan<UInt8>,
    traversalCount: inout Int
) -> Bool {
    if bloomState.isActive && bloomState.isInitialized {
        if bloomState.slotId < 4 && bloomPool.count >= 16384 {
            return invInvalidateSingleEntryIfNeeded(
                cursor: root,
                session: session,
                entries: entries,
                singleFrozen: singleFrozen,
                singleIsNeg: singleIsNeg,
                bucketsSpan: bucketsSpan,
                hotSpan: hotSpan,
                coldSpan: coldSpan,
                listSpan: listSpan,
                ruleInfo: ruleInfo,
                hasSlotted: ruleInfo.hasSlottedPseudoElementRules,
                usePoolBloom: true,
                poolBloomBase: Int(bloomState.slotId) &* 4096,
                fallbackCounts: Span<UInt8>(),
                bloomPool: &bloomPool,
                traversalCount: &traversalCount
            )
        }
        return invInvalidateSingleEntryIfNeeded(
            cursor: root,
            session: session,
            entries: entries,
            singleFrozen: singleFrozen,
            singleIsNeg: singleIsNeg,
            bucketsSpan: bucketsSpan,
            hotSpan: hotSpan,
            coldSpan: coldSpan,
            listSpan: listSpan,
            ruleInfo: ruleInfo,
            hasSlotted: ruleInfo.hasSlottedPseudoElementRules,
            usePoolBloom: false,
            poolBloomBase: -1,
            fallbackCounts: bloomState.fallbackCounts.span,
            bloomPool: &bloomPool,
            traversalCount: &traversalCount
        )
    }
    return invInvalidateSingleEntryIfNeeded(
        cursor: root,
        session: session,
        entries: entries,
        singleFrozen: singleFrozen,
        singleIsNeg: singleIsNeg,
        bucketsSpan: bucketsSpan,
        hotSpan: hotSpan,
        coldSpan: coldSpan,
        listSpan: listSpan,
        ruleInfo: ruleInfo,
        hasSlotted: ruleInfo.hasSlottedPseudoElementRules,
        usePoolBloom: false,
        poolBloomBase: -1,
        fallbackCounts: Span<UInt8>(),
        bloomPool: &bloomPool,
        traversalCount: &traversalCount
    )
}

private func invInvalidateStyleForTreeSingle(
    root: WebCore.ElementCursor,
    session: borrowing SwiftInvalidationSession,
    entries: Span<PendingMatchElementEntry>,
    singleFrozen: borrowing FrozenRuleSet,
    singleIsNeg: Bool,
    ruleInfo: InvalidatorRuleInformation,
    useBloom: Bool,
    bloomFilter: inout InvalidatorBloomFilter?,
    bloomPool: inout MutableSpan<UInt8>,
    traversalCount: inout Int
) {
    let bucketsSpan = singleFrozen.allBuckets.span
    let hotSpan = singleFrozen.hotEntries.span
    let coldSpan = singleFrozen.coldEntries.span
    let listSpan = singleFrozen.selectorLists.span
    let checkDescendants: Bool
    if useBloom, let bf = bloomFilter {
        checkDescendants = invInvalidateTreeRootWithBloomState(
            root: root,
            session: session,
            entries: entries,
            singleFrozen: singleFrozen,
            singleIsNeg: singleIsNeg,
            bucketsSpan: bucketsSpan,
            hotSpan: hotSpan,
            coldSpan: coldSpan,
            listSpan: listSpan,
            ruleInfo: ruleInfo,
            bloomState: &bf.state,
            bloomPool: &bloomPool,
            traversalCount: &traversalCount
        )
    } else {
        checkDescendants = invInvalidateSingleEntryIfNeeded(
            cursor: root,
            session: session,
            entries: entries,
            singleFrozen: singleFrozen,
            singleIsNeg: singleIsNeg,
            bucketsSpan: bucketsSpan,
            hotSpan: hotSpan,
            coldSpan: coldSpan,
            listSpan: listSpan,
            ruleInfo: ruleInfo,
            hasSlotted: ruleInfo.hasSlottedPseudoElementRules,
            usePoolBloom: false,
            poolBloomBase: -1,
            fallbackCounts: Span<UInt8>(),
            bloomPool: &bloomPool,
            traversalCount: &traversalCount
        )
    }
    if !checkDescendants {
        return
    }
    var dummyPop: Int32 = 0
    let firstChild = WebCore.cursorStepDescendant(root, root, true, &dummyPop)
    if firstChild.isNull() {
        return
    }
    invInvalidateStyleForDescendantsSingle(
        root: root,
        firstChild: firstChild,
        session: session,
        entries: entries,
        singleFrozen: singleFrozen,
        singleIsNeg: singleIsNeg,
        ruleInfo: ruleInfo,
        useBloom: useBloom,
        bloomFilter: &bloomFilter,
        bloomPool: &bloomPool,
        traversalCount: &traversalCount
    )
}

@inline(never)
private func invInvalidateStyleForTree(
    root: WebCore.ElementCursor,
    session: borrowing SwiftInvalidationSession,
    entries: Span<PendingMatchElementEntry>,
    ruleInfo: InvalidatorRuleInformation,
    useBloom: Bool,
    bloomFilter: inout InvalidatorBloomFilter?,
    bloomPool: inout MutableSpan<UInt8>,
    traversalCount: inout Int
) {
    if entries.count == 1 {
        let singleEntry = entries[0]
        invInvalidateStyleForTreeSingle(
            root: root,
            session: session,
            entries: entries,
            singleFrozen: singleEntry.frozen,
            singleIsNeg: singleEntry.isNegation,
            ruleInfo: ruleInfo,
            useBloom: useBloom,
            bloomFilter: &bloomFilter,
            bloomPool: &bloomPool,
            traversalCount: &traversalCount
        )
        return
    }
    let checkDescendants = invInvalidateIfNeededWithFilter(
        cursor: root,
        session: session,
        entries: entries,
        ruleInfo: ruleInfo,
        useBloom: useBloom,
        bloomFilter: bloomFilter,
        bloomPool: &bloomPool,
        traversalCount: &traversalCount
    )
    if !checkDescendants {
        return
    }
    invInvalidateStyleForDescendants(
        root: root,
        session: session,
        entries: entries,
        ruleInfo: ruleInfo,
        useBloom: useBloom,
        bloomFilter: &bloomFilter,
        bloomPool: &bloomPool,
        traversalCount: &traversalCount
    )
}

@inline(always)
private func invNextComplexSpanStart(
    _ records: Span<WebCore.CSSSelectorRecord>,
    from startIndex: UInt32
) -> UInt32 {
    let count = records.count
    var index = Int(startIndex)
    while index < count {
        let flags = records[index].flags
        index &+= 1
        if (flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0 {
            break
        }
    }
    return UInt32(truncatingIfNeeded: index)
}

/// Matches a simple peer selector record against `cursor`.
private func invSimplePeerMatchesCursor(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ record: WebCore.CSSSelectorRecord,
    _ index: UInt32,
    cursor: WebCore.ElementCursor
) -> Bool {
    let m = WebCore.CSSSelector.Match.self

    if (record.flags & WebCore.CSSSelectorRecord.flagIsEquivalentToClass) != 0 {
        return WebCore.matchElementAtom(cursor, storage, record.auxIndex, 0)
    }

    switch record.match {
    case m.Tag.rawValue:
        return WebCore.matchElementTag(cursor, storage, record.primaryIndex)
    case m.Id.rawValue:
        return WebCore.matchElementAtom(cursor, storage, record.primaryIndex, 2)
    case m.Class.rawValue:
        return WebCore.matchElementAtom(cursor, storage, record.primaryIndex, 0)
    case m.ForgivingUnknown.rawValue,
        m.ForgivingUnknownNestContaining.rawValue,
        m.NestingParent.rawValue:
        return false
    case m.PseudoClass.rawValue:
        let pc = WebCore.CSSSelectorPseudoClass.self
        switch record.pseudoType {
        case pc.Is.rawValue, pc.Where.rawValue, pc.WebKitAny.rawValue:
            guard let sublist = selectorRecordSublist(storage, record) else {
                return false
            }
            let subList = WebCore.CSSSelectorList(sublist)
            let subRecords: Span<WebCore.CSSSelectorRecord> = subList.records()
            var subStart: UInt32 = 0
            while Int(subStart) < subRecords.count {
                if invMatchInvalidationSelectorFast(
                    storage: sublist,
                    startIndex: subStart,
                    element: cursor,
                    scopeOrdinal: 0
                ) {
                    return true
                }
                subStart = invNextComplexSpanStart(subRecords, from: subStart)
            }
            return false
        case pc.Not.rawValue:
            guard let sublist = selectorRecordSublist(storage, record) else {
                return true
            }
            let subList = WebCore.CSSSelectorList(sublist)
            let subRecords: Span<WebCore.CSSSelectorRecord> = subList.records()
            var subStart: UInt32 = 0
            while Int(subStart) < subRecords.count {
                if invMatchInvalidationSelectorFast(
                    storage: sublist,
                    startIndex: subStart,
                    element: cursor,
                    scopeOrdinal: 0
                ) {
                    return false
                }
                subStart = invNextComplexSpanStart(subRecords, from: subStart)
            }
            return true
        default:
            return true
        }
    default:
        if selectorRecordIsAttribute(record.match) {
            guard (cursor.fastFlags() & (1 << 2)) != 0, let element = cursor.targetElement() else {
                return false
            }
            let attrCount = WebCore.elementSynchronizedAttributeCount(element)
            var i: UInt32 = 0
            while i < attrCount {
                if selectorCheckerAttributeSelectorMatches(
                    element,
                    attributeName: WebCore.elementTagQNameCopy(element, i),
                    attributeValue: WebCore.elementSelectorQueryAtom(element, 0, i, WTF.AtomString()),
                    storage: storage,
                    selectorIndex: index
                ) {
                    return true
                }
                i &+= 1
            }
            return false
        }
        return true
    }
}

/// Matches a `:has()` scope selector against `cursor`.
private func invMatchesHasScopeSelector(
    _ scope: SwiftHasScopeSelector,
    cursor: WebCore.ElementCursor
) -> Bool {
    if scope.isUniversalWeakScope {
        return true
    }
    for peer in scope.compoundPeers {
        let peerList = WebCore.CSSSelectorList(peer.storage)
        let peerRecords: Span<WebCore.CSSSelectorRecord> = peerList.records()
        guard Int(peer.index) < peerRecords.count else { return false }
        if !invSimplePeerMatchesCursor(
            peer.storage,
            peerRecords[Int(peer.index)],
            peer.index,
            cursor: cursor
        ) {
            return false
        }
    }
    guard let left = scope.leftStart else {
        return true
    }
    let rel = WebCore.CSSSelector.Relation.self
    switch scope.compoundRelation {
    case rel.Child.rawValue:
        let parent = cursor.parentElement()
        guard invCursorHasElement(parent) else {
            return false
        }
        return invMatchInvalidationSelectorFast(
            storage: left.storage,
            startIndex: left.index,
            element: parent,
            scopeOrdinal: 0
        )
    case rel.DirectAdjacent.rawValue:
        let prev = cursor.previousElementSibling()
        guard invCursorHasElement(prev) else {
            return false
        }
        return invMatchInvalidationSelectorFast(
            storage: left.storage,
            startIndex: left.index,
            element: prev,
            scopeOrdinal: 0
        )
    case rel.IndirectAdjacent.rawValue:
        var prev = cursor.previousElementSibling()
        while invCursorHasElement(prev) {
            if invMatchInvalidationSelectorFast(
                storage: left.storage,
                startIndex: left.index,
                element: prev,
                scopeOrdinal: 0
            ) {
                return true
            }
            prev = prev.previousElementSibling()
        }
        return false
    case rel.ShadowDescendant.rawValue:
        let host = cursor.step(WebCore.ElementCursor(), 11)
        guard invCursorHasElement(host) else {
            return false
        }
        return invMatchInvalidationSelectorFast(
            storage: left.storage,
            startIndex: left.index,
            element: host,
            scopeOrdinal: 0
        )
    default:
        var anc = cursor.parentElement()
        while invCursorHasElement(anc) {
            if invMatchInvalidationSelectorFast(
                storage: left.storage,
                startIndex: left.index,
                element: anc,
                scopeOrdinal: 0
            ) {
                return true
            }
            anc = anc.parentElement()
        }
        return false
    }
}

private func invMatchHasCompoundsWithScope(
    storage: borrowing WebCore.CSSSelectorListStorage,
    records: Span<WebCore.CSSSelectorRecord>,
    compoundStart: UInt32,
    cursor: WebCore.ElementCursor,
    scope: SwiftHasScopeSelector,
    skipCompoundCheck: Bool
) -> Bool {
    let rel = WebCore.CSSSelector.Relation.self
    let count = records.count
    guard Int(compoundStart) < count else { return false }

    var rightmostIdx = compoundStart
    while true {
        let rec = records[Int(rightmostIdx)]
        if !skipCompoundCheck
            && !invSimplePeerMatchesCursor(storage, rec, rightmostIdx, cursor: cursor)
        {
            return false
        }
        if rec.relation != rel.Subselector.rawValue
            || (rec.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0
            || Int(rightmostIdx &+ 1) >= count
        {
            break
        }
        rightmostIdx &+= 1
    }

    let rightmostRec = records[Int(rightmostIdx)]
    let relRaw = rightmostRec.relation
    let nextOpt: UInt32? =
        (rightmostRec.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) == 0
            && Int(rightmostIdx &+ 1) < count
        ? rightmostIdx &+ 1 : nil
    let reachesHasScope: Bool =
        if let nextIdx = nextOpt {
            records[Int(nextIdx)].match == WebCore.CSSSelector.Match.HasScope.rawValue
        } else {
            true
        }

    if reachesHasScope {
        switch relRaw {
        case rel.Child.rawValue:
            let parent = cursor.parentElement()
            return !parent.isNull() && invMatchesHasScopeSelector(scope, cursor: parent)
        case rel.DirectAdjacent.rawValue:
            let prev = cursor.previousElementSibling()
            return !prev.isNull() && invMatchesHasScopeSelector(scope, cursor: prev)
        case rel.IndirectAdjacent.rawValue:
            var prev = cursor.previousElementSibling()
            while !prev.isNull() {
                if invMatchesHasScopeSelector(scope, cursor: prev) {
                    return true
                }
                prev = prev.previousElementSibling()
            }
            return false
        case rel.ShadowDescendant.rawValue:
            let host = cursor.step(WebCore.ElementCursor(), 11)
            return !host.isNull() && invMatchesHasScopeSelector(scope, cursor: host)
        default:
            var anc = cursor.parentElement()
            while !anc.isNull() {
                if invMatchesHasScopeSelector(scope, cursor: anc) {
                    return true
                }
                anc = anc.parentElement()
            }
            return false
        }
    }

    guard let nextCompound = nextOpt else {
        return false
    }
    switch relRaw {
    case rel.Child.rawValue:
        let parent = cursor.parentElement()
        guard !parent.isNull() else { return false }
        return invMatchHasCompoundsWithScope(
            storage: storage,
            records: records,
            compoundStart: nextCompound,
            cursor: parent,
            scope: scope,
            skipCompoundCheck: false
        )
    case rel.DirectAdjacent.rawValue:
        let prev = cursor.previousElementSibling()
        guard !prev.isNull() else { return false }
        return invMatchHasCompoundsWithScope(
            storage: storage,
            records: records,
            compoundStart: nextCompound,
            cursor: prev,
            scope: scope,
            skipCompoundCheck: false
        )
    case rel.IndirectAdjacent.rawValue:
        var prev = cursor.previousElementSibling()
        while !prev.isNull() {
            if invMatchHasCompoundsWithScope(
                storage: storage,
                records: records,
                compoundStart: nextCompound,
                cursor: prev,
                scope: scope,
                skipCompoundCheck: false
            ) {
                return true
            }
            prev = prev.previousElementSibling()
        }
        return false
    case rel.ShadowDescendant.rawValue:
        let host = cursor.step(WebCore.ElementCursor(), 11)
        guard !host.isNull() else { return false }
        return invMatchHasCompoundsWithScope(
            storage: storage,
            records: records,
            compoundStart: nextCompound,
            cursor: host,
            scope: scope,
            skipCompoundCheck: false
        )
    default:
        var anc = cursor.parentElement()
        while !anc.isNull() {
            if invMatchHasCompoundsWithScope(
                storage: storage,
                records: records,
                compoundStart: nextCompound,
                cursor: anc,
                scope: scope,
                skipCompoundCheck: false
            ) {
                return true
            }
            anc = anc.parentElement()
        }
        return false
    }
}

/// Matches a `:has()` invalidation selector and its optional scope selector against `cursor`.
private func invMatchHasInvalidationSelector(
    _ selRef: borrowing SwiftSelectorRef,
    scope: SwiftHasScopeSelector?,
    cursor: WebCore.ElementCursor
) -> Bool {
    if !selectorCheckerMatchInvalidationFast(
        storage: selRef.storage,
        startIndex: selRef.index,
        element: cursor,
        scopeOrdinal: 0,
        matchesAllHasScopes: true
    ) {
        return false
    }
    guard let scope else {
        return true
    }
    let list = WebCore.CSSSelectorList(selRef.storage)
    let records: Span<WebCore.CSSSelectorRecord> = list.records()
    return invMatchHasCompoundsWithScope(
        storage: selRef.storage,
        records: records,
        compoundStart: selRef.index,
        cursor: cursor,
        scope: scope,
        skipCompoundCheck: true
    )
}

@inline(always)
private func invFirstParentChild(_ cursor: WebCore.ElementCursor) -> WebCore.ElementCursor {
    let parent = cursor.parentElement()
    if !parent.isNull() {
        return parent.firstElementChild()
    }
    var first = cursor
    while true {
        let prev = first.previousElementSibling()
        if prev.isNull() {
            return first
        }
        first = prev
    }
}

private func invInvalidateStyleWithMatchElement(
    cursor: WebCore.ElementCursor,
    session: borrowing SwiftInvalidationSession,
    matchElement: SwiftMatchElement,
    entries: Span<PendingMatchElementEntry>,
    ruleInfo: InvalidatorRuleInformation,
    bloomPool: inout MutableSpan<UInt8>,
    traversalCount: inout Int
) {
    guard let hasRelation = matchElement.hasRelation else {
        switch matchElement.relation {
        case .Subject:
            _ = invInvalidateIfNeeded(
                cursor: cursor,
                session: session,
                entries: entries,
                ruleInfo: ruleInfo,
                bloomPool: &bloomPool,
                traversalCount: &traversalCount
            )
        case .Parent:
            var dummyPop: Int32 = 0
            var child = WebCore.cursorStepDescendant(cursor, cursor, true, &dummyPop)
            while !child.isNull() {
                _ = invInvalidateIfNeeded(
                    cursor: child,
                    session: session,
                    entries: entries,
                    ruleInfo: ruleInfo,
                    bloomPool: &bloomPool,
                    traversalCount: &traversalCount
                )
                child = WebCore.cursorStepDescendant(child, cursor, false, &dummyPop)
            }
        case .Ancestor:
            var filter: InvalidatorBloomFilter? = nil
            invInvalidateStyleForDescendants(
                root: cursor,
                session: session,
                entries: entries,
                ruleInfo: ruleInfo,
                useBloom: true,
                bloomFilter: &filter,
                bloomPool: &bloomPool,
                traversalCount: &traversalCount
            )
            if let f = filter {
                session.releaseBloomFilter(f, &bloomPool)
            }
        case .DirectSibling:
            let sibling = cursor.nextElementSibling()
            if !sibling.isNull() {
                _ = invInvalidateIfNeeded(
                    cursor: sibling,
                    session: session,
                    entries: entries,
                    ruleInfo: ruleInfo,
                    bloomPool: &bloomPool,
                    traversalCount: &traversalCount
                )
            }
        case .IndirectSibling:
            var sib = cursor.nextElementSibling()
            while !sib.isNull() {
                _ = invInvalidateIfNeeded(
                    cursor: sib,
                    session: session,
                    entries: entries,
                    ruleInfo: ruleInfo,
                    bloomPool: &bloomPool,
                    traversalCount: &traversalCount
                )
                sib = sib.nextElementSibling()
            }
        case .AnySibling:
            var sib = invFirstParentChild(cursor)
            while !sib.isNull() {
                _ = invInvalidateIfNeeded(
                    cursor: sib,
                    session: session,
                    entries: entries,
                    ruleInfo: ruleInfo,
                    bloomPool: &bloomPool,
                    traversalCount: &traversalCount
                )
                sib = sib.nextElementSibling()
            }
        case .ParentSibling:
            var sib = cursor.nextElementSibling()
            while !sib.isNull() {
                var dummyPop: Int32 = 0
                var child = WebCore.cursorStepDescendant(sib, sib, true, &dummyPop)
                while !child.isNull() {
                    _ = invInvalidateIfNeeded(
                        cursor: child,
                        session: session,
                        entries: entries,
                        ruleInfo: ruleInfo,
                        bloomPool: &bloomPool,
                        traversalCount: &traversalCount
                    )
                    child = WebCore.cursorStepDescendant(child, sib, false, &dummyPop)
                }
                sib = sib.nextElementSibling()
            }
        case .AncestorSibling:
            var filter: InvalidatorBloomFilter? = nil
            var sib = cursor.nextElementSibling()
            while !sib.isNull() {
                invInvalidateStyleForDescendants(
                    root: sib,
                    session: session,
                    entries: entries,
                    ruleInfo: ruleInfo,
                    useBloom: true,
                    bloomFilter: &filter,
                    bloomPool: &bloomPool,
                    traversalCount: &traversalCount
                )
                sib = sib.nextElementSibling()
            }
            if let f = filter {
                session.releaseBloomFilter(f, &bloomPool)
            }
        case .ParentAnySibling:
            var sib = invFirstParentChild(cursor)
            while !sib.isNull() {
                var dummyPop: Int32 = 0
                var child = WebCore.cursorStepDescendant(sib, sib, true, &dummyPop)
                while !child.isNull() {
                    _ = invInvalidateIfNeeded(
                        cursor: child,
                        session: session,
                        entries: entries,
                        ruleInfo: ruleInfo,
                        bloomPool: &bloomPool,
                        traversalCount: &traversalCount
                    )
                    child = WebCore.cursorStepDescendant(child, sib, false, &dummyPop)
                }
                sib = sib.nextElementSibling()
            }
        case .AncestorAnySibling:
            var filter: InvalidatorBloomFilter? = nil
            var sib = invFirstParentChild(cursor)
            while !sib.isNull() {
                invInvalidateStyleForDescendants(
                    root: sib,
                    session: session,
                    entries: entries,
                    ruleInfo: ruleInfo,
                    useBloom: true,
                    bloomFilter: &filter,
                    bloomPool: &bloomPool,
                    traversalCount: &traversalCount
                )
                sib = sib.nextElementSibling()
            }
            if let f = filter {
                session.releaseBloomFilter(f, &bloomPool)
            }
        case .Host:
            if (cursor.fastFlags() & (1 << 11)) != 0 {
                invInvalidateInShadowTreeIfNeeded(
                    cursor: cursor,
                    session: session,
                    entries: entries,
                    ruleInfo: ruleInfo,
                    bloomPool: &bloomPool,
                    traversalCount: &traversalCount
                )
            }
        case .HostChild:
            let host = cursor.step(WebCore.ElementCursor(), 11)
            if !host.isNull() {
                var hostChild = host.firstElementChild()
                while !hostChild.isNull() {
                    _ = invInvalidateIfNeeded(
                        cursor: hostChild,
                        session: session,
                        entries: entries,
                        ruleInfo: ruleInfo,
                        bloomPool: &bloomPool,
                        traversalCount: &traversalCount
                    )
                    hostChild = hostChild.nextElementSibling()
                }
            }
        default:
            break
        }
        return
    }

    if matchElement.relation != .Subject {
        if matchElement.relation == .Parent && hasRelation == .Child {
            var sib = invFirstParentChild(cursor)
            if !sib.isNull() {
                let filter = session.acquireBloomFilter(hasPool: bloomPool.count >= 16384)
                let parent = cursor.parentElement()
                if !parent.isNull() {
                    filter.state.pushParentInitializingIfNeeded(parent, &bloomPool)
                }
                let poolBase = (filter.state.isInitialized && filter.state.slotId < 4 && bloomPool.count >= 16384)
                    ? (Int(filter.state.slotId) &* 4096) : -1
                while !sib.isNull() {
                    if poolBase >= 0 {
                        _ = invInvalidateIfNeeded(
                            cursor: sib,
                            session: session,
                            entries: entries,
                            ruleInfo: ruleInfo,
                            bloomPool: &bloomPool,
                            bloomBase: poolBase,
                            traversalCount: &traversalCount
                        )
                    } else {
                        _ = invInvalidateIfNeededWithState(
                            cursor: sib,
                            session: session,
                            entries: entries,
                            ruleInfo: ruleInfo,
                            useBloom: true,
                            bloomState: &filter.state,
                            bloomPool: &bloomPool,
                            traversalCount: &traversalCount
                        )
                    }
                    sib = sib.nextElementSibling()
                }
                session.releaseBloomFilter(filter, &bloomPool)
            }
            return
        }
        if matchElement.relation == .Parent && hasRelation == .Descendant {
            var ancestors = ElementCursorStack()
            var cur = cursor.parentElement()
            while !cur.isNull() {
                ancestors.push(cur)
                cur = cur.parentElement()
            }
            if !ancestors.isEmpty {
                let filter = session.acquireBloomFilter(hasPool: bloomPool.count >= 16384)
                let poolBase = (filter.state.slotId < 4 && bloomPool.count >= 16384)
                    ? (Int(filter.state.slotId) &* 4096) : -1
                while !ancestors.isEmpty {
                    let anc = ancestors.pop()
                    filter.state.pushParent(anc, &bloomPool)
                    var child = anc.firstElementChild()
                    while !child.isNull() {
                        if poolBase >= 0 {
                            _ = invInvalidateIfNeeded(
                                cursor: child,
                                session: session,
                                entries: entries,
                                ruleInfo: ruleInfo,
                                bloomPool: &bloomPool,
                                bloomBase: poolBase,
                                traversalCount: &traversalCount
                            )
                        } else {
                            _ = invInvalidateIfNeededWithState(
                                cursor: child,
                                session: session,
                                entries: entries,
                                ruleInfo: ruleInfo,
                                useBloom: true,
                                bloomState: &filter.state,
                                bloomPool: &bloomPool,
                                traversalCount: &traversalCount
                            )
                        }
                        child = child.nextElementSibling()
                    }
                }
                session.releaseBloomFilter(filter, &bloomPool)
            }
            return
        }
        if matchElement.relation == .Ancestor && hasRelation == .Child {
            let parent = cursor.parentElement()
            if !parent.isNull() {
                var filter: InvalidatorBloomFilter? = nil
                invInvalidateStyleForDescendants(
                    root: parent,
                    session: session,
                    entries: entries,
                    ruleInfo: ruleInfo,
                    useBloom: true,
                    bloomFilter: &filter,
                    bloomPool: &bloomPool,
                    traversalCount: &traversalCount
                )
                if let f = filter {
                    session.releaseBloomFilter(f, &bloomPool)
                }
            }
            return
        }
        if hasRelation == .HostDescendant {
            var shadowChild = cursor.step(WebCore.ElementCursor(), 9)
            let host = cursor.step(WebCore.ElementCursor(), 11)
            if shadowChild.isNull() && host.isNull() {
                return
            }
            if !shadowChild.isNull() {
                var shadowFilter: InvalidatorBloomFilter? = nil
                while !shadowChild.isNull() {
                    if let f = shadowFilter {
                        f.state.reset(&bloomPool)
                    }
                    _ = invInvalidateIfNeededWithFilter(
                        cursor: shadowChild,
                        session: session,
                        entries: entries,
                        ruleInfo: ruleInfo,
                        useBloom: true,
                        bloomFilter: shadowFilter,
                        bloomPool: &bloomPool,
                        traversalCount: &traversalCount
                    )
                    invInvalidateStyleForDescendants(
                        root: shadowChild,
                        session: session,
                        entries: entries,
                        ruleInfo: ruleInfo,
                        useBloom: true,
                        bloomFilter: &shadowFilter,
                        bloomPool: &bloomPool,
                        traversalCount: &traversalCount
                    )
                    shadowChild = shadowChild.nextElementSibling()
                }
                if let f = shadowFilter {
                    session.releaseBloomFilter(f, &bloomPool)
                }
            }
            if !host.isNull() {
                _ = invInvalidateIfNeeded(
                    cursor: host,
                    session: session,
                    entries: entries,
                    ruleInfo: ruleInfo,
                    bloomPool: &bloomPool,
                    traversalCount: &traversalCount
                )
            }
            return
        }
        if matchElement.relation == .Ancestor && hasRelation == .Descendant {
            var ancestors = ElementCursorStack()
            var cur = cursor.parentElement()
            while !cur.isNull() {
                ancestors.push(cur)
                cur = cur.parentElement()
            }
            let nullCursor = WebCore.ElementCursor()
            var scopeCursor = nullCursor
            let eCount = entries.count
            outer: while !ancestors.isEmpty {
                let anc = ancestors.pop()
                var ei = 0
                while ei < eCount {
                    let entry = entries[ei]
                    ei &+= 1
                    guard let scopeSel = entry.scopeSelector else {
                        scopeCursor = cursor.step(nullCursor, 2)
                        break outer
                    }
                    if invMatchesHasScopeSelector(scopeSel, cursor: anc) {
                        scopeCursor = anc
                        break outer
                    }
                }
            }
            if !scopeCursor.isNull() {
                var filter: InvalidatorBloomFilter? = nil
                invInvalidateStyleForDescendants(
                    root: scopeCursor,
                    session: session,
                    entries: entries,
                    ruleInfo: ruleInfo,
                    useBloom: true,
                    bloomFilter: &filter,
                    bloomPool: &bloomPool,
                    traversalCount: &traversalCount
                )
                if let f = filter {
                    session.releaseBloomFilter(f, &bloomPool)
                }
            }
            return
        }

        var hasScopeBreaking = false
        var sbIdx = 0
        let sbCount = entries.count
        while sbIdx < sbCount {
            if entries[sbIdx].scopeSelector == nil {
                hasScopeBreaking = true
                break
            }
            sbIdx &+= 1
        }
        if hasScopeBreaking {
            let docEl = cursor.step(WebCore.ElementCursor(), 2)
            if !docEl.isNull() {
                var filter: InvalidatorBloomFilter? = nil
                invInvalidateStyleForDescendants(
                    root: docEl,
                    session: session,
                    entries: entries,
                    ruleInfo: ruleInfo,
                    useBloom: true,
                    bloomFilter: &filter,
                    bloomPool: &bloomPool,
                    traversalCount: &traversalCount
                )
                if let f = filter {
                    session.releaseBloomFilter(f, &bloomPool)
                }
            }
            return
        }

        if matchElement.relation == .Parent && hasRelation == .DirectSibling {
            let scopeEl = cursor.previousElementSibling()
            if !scopeEl.isNull() {
                var child = scopeEl.firstElementChild()
                if !child.isNull() {
                    let filter = session.acquireBloomFilter(hasPool: bloomPool.count >= 16384)
                    filter.state.pushParentInitializingIfNeeded(scopeEl, &bloomPool)
                    let poolBase = (filter.state.slotId < 4 && bloomPool.count >= 16384)
                        ? (Int(filter.state.slotId) &* 4096) : -1
                    while !child.isNull() {
                        if poolBase >= 0 {
                            _ = invInvalidateIfNeeded(
                                cursor: child,
                                session: session,
                                entries: entries,
                                ruleInfo: ruleInfo,
                                bloomPool: &bloomPool,
                                bloomBase: poolBase,
                                traversalCount: &traversalCount
                            )
                        } else {
                            _ = invInvalidateIfNeededWithState(
                                cursor: child,
                                session: session,
                                entries: entries,
                                ruleInfo: ruleInfo,
                                useBloom: true,
                                bloomState: &filter.state,
                                bloomPool: &bloomPool,
                                traversalCount: &traversalCount
                            )
                        }
                        child = child.nextElementSibling()
                    }
                    session.releaseBloomFilter(filter, &bloomPool)
                }
            }
            return
        }
        if matchElement.relation == .Ancestor && hasRelation == .DirectSibling {
            let scopeEl = cursor.previousElementSibling()
            if !scopeEl.isNull() {
                var filter: InvalidatorBloomFilter? = nil
                invInvalidateStyleForDescendants(
                    root: scopeEl,
                    session: session,
                    entries: entries,
                    ruleInfo: ruleInfo,
                    useBloom: true,
                    bloomFilter: &filter,
                    bloomPool: &bloomPool,
                    traversalCount: &traversalCount
                )
                if let f = filter {
                    session.releaseBloomFilter(f, &bloomPool)
                }
            }
            return
        }
        if matchElement.relation == .Parent && hasRelation == .IndirectSibling {
            var scopeEl = cursor.previousElementSibling()
            if !scopeEl.isNull() {
                let filter = session.acquireBloomFilter(hasPool: bloomPool.count >= 16384)
                let poolBase = (filter.state.slotId < 4 && bloomPool.count >= 16384)
                    ? (Int(filter.state.slotId) &* 4096) : -1
                while !scopeEl.isNull() {
                    filter.state.reset(&bloomPool)
                    filter.state.pushParentInitializingIfNeeded(scopeEl, &bloomPool)
                    var child = scopeEl.firstElementChild()
                    while !child.isNull() {
                        if poolBase >= 0 {
                            _ = invInvalidateIfNeeded(
                                cursor: child,
                                session: session,
                                entries: entries,
                                ruleInfo: ruleInfo,
                                bloomPool: &bloomPool,
                                bloomBase: poolBase,
                                traversalCount: &traversalCount
                            )
                        } else {
                            _ = invInvalidateIfNeededWithState(
                                cursor: child,
                                session: session,
                                entries: entries,
                                ruleInfo: ruleInfo,
                                useBloom: true,
                                bloomState: &filter.state,
                                bloomPool: &bloomPool,
                                traversalCount: &traversalCount
                            )
                        }
                        child = child.nextElementSibling()
                    }
                    scopeEl = scopeEl.previousElementSibling()
                }
                session.releaseBloomFilter(filter, &bloomPool)
            }
            return
        }
        if matchElement.relation == .Ancestor && hasRelation == .IndirectSibling {
            var filter: InvalidatorBloomFilter? = nil
            var scopeEl = cursor.previousElementSibling()
            while !scopeEl.isNull() {
                if let f = filter {
                    f.state.reset(&bloomPool)
                }
                invInvalidateStyleForDescendants(
                    root: scopeEl,
                    session: session,
                    entries: entries,
                    ruleInfo: ruleInfo,
                    useBloom: true,
                    bloomFilter: &filter,
                    bloomPool: &bloomPool,
                    traversalCount: &traversalCount
                )
                scopeEl = scopeEl.previousElementSibling()
            }
            if let f = filter {
                session.releaseBloomFilter(f, &bloomPool)
            }
            return
        }

        let docEl = cursor.step(WebCore.ElementCursor(), 2)
        if !docEl.isNull() {
            var filter: InvalidatorBloomFilter? = nil
            invInvalidateStyleForDescendants(
                root: docEl,
                session: session,
                entries: entries,
                ruleInfo: ruleInfo,
                useBloom: true,
                bloomFilter: &filter,
                bloomPool: &bloomPool,
                traversalCount: &traversalCount
            )
            if let f = filter {
                session.releaseBloomFilter(f, &bloomPool)
            }
        }
        return
    }

    switch hasRelation {
    case .Child:
        let parent = cursor.parentElement()
        if !parent.isNull() {
            _ = invInvalidateIfNeeded(
                cursor: parent,
                session: session,
                entries: entries,
                ruleInfo: ruleInfo,
                bloomPool: &bloomPool,
                traversalCount: &traversalCount
            )
        }
    case .Descendant:
        var ancestors = ElementCursorStack()
        var cur = cursor.parentElement()
        while !cur.isNull() {
            ancestors.push(cur)
            cur = cur.parentElement()
        }
        if !ancestors.isEmpty {
            let filter = session.acquireBloomFilter(hasPool: bloomPool.count >= 16384)
            let poolBase = (filter.state.slotId < 4 && bloomPool.count >= 16384)
                ? (Int(filter.state.slotId) &* 4096) : -1
            var first = true
            while !ancestors.isEmpty {
                let anc = ancestors.pop()
                if first {
                    first = false
                    _ = invInvalidateIfNeeded(
                        cursor: anc,
                        session: session,
                        entries: entries,
                        ruleInfo: ruleInfo,
                        bloomPool: &bloomPool,
                        bloomBase: -1,
                        traversalCount: &traversalCount
                    )
                } else if poolBase >= 0 {
                    _ = invInvalidateIfNeeded(
                        cursor: anc,
                        session: session,
                        entries: entries,
                        ruleInfo: ruleInfo,
                        bloomPool: &bloomPool,
                        bloomBase: poolBase,
                        traversalCount: &traversalCount
                    )
                } else {
                    _ = invInvalidateIfNeededWithState(
                        cursor: anc,
                        session: session,
                        entries: entries,
                        ruleInfo: ruleInfo,
                        useBloom: true,
                        bloomState: &filter.state,
                        bloomPool: &bloomPool,
                        traversalCount: &traversalCount
                    )
                }
                filter.state.pushParent(anc, &bloomPool)
            }
            session.releaseBloomFilter(filter, &bloomPool)
        }
    case .HostDescendant:
        let host = cursor.step(WebCore.ElementCursor(), 11)
        if !host.isNull() {
            _ = invInvalidateIfNeeded(
                cursor: host,
                session: session,
                entries: entries,
                ruleInfo: ruleInfo,
                bloomPool: &bloomPool,
                traversalCount: &traversalCount
            )
        }
    case .DirectSibling:
        let prev = cursor.previousElementSibling()
        if !prev.isNull() {
            _ = invInvalidateIfNeeded(
                cursor: prev,
                session: session,
                entries: entries,
                ruleInfo: ruleInfo,
                bloomPool: &bloomPool,
                traversalCount: &traversalCount
            )
        }
    case .IndirectSibling:
        var prev = cursor.previousElementSibling()
        if !prev.isNull() {
            let filter = session.acquireBloomFilter(hasPool: bloomPool.count >= 16384)
            let parent = cursor.parentElement()
            if !parent.isNull() {
                filter.state.pushParentInitializingIfNeeded(parent, &bloomPool)
            }
            let poolBase = (filter.state.isInitialized && filter.state.slotId < 4 && bloomPool.count >= 16384)
                ? (Int(filter.state.slotId) &* 4096) : -1
            while !prev.isNull() {
                if poolBase >= 0 {
                    _ = invInvalidateIfNeeded(
                        cursor: prev,
                        session: session,
                        entries: entries,
                        ruleInfo: ruleInfo,
                        bloomPool: &bloomPool,
                        bloomBase: poolBase,
                        traversalCount: &traversalCount
                    )
                } else {
                    _ = invInvalidateIfNeededWithState(
                        cursor: prev,
                        session: session,
                        entries: entries,
                        ruleInfo: ruleInfo,
                        useBloom: true,
                        bloomState: &filter.state,
                        bloomPool: &bloomPool,
                        traversalCount: &traversalCount
                    )
                }
                prev = prev.previousElementSibling()
            }
            session.releaseBloomFilter(filter, &bloomPool)
        }
    case .SiblingChild, .SiblingDescendant:
        var chain = ElementCursorStack()
        chain.push(cursor)
        var cur = cursor.parentElement()
        while !cur.isNull() {
            chain.push(cur)
            cur = cur.parentElement()
        }
        let filter = session.acquireBloomFilter(hasPool: bloomPool.count >= 16384)
        let poolBase = (filter.state.slotId < 4 && bloomPool.count >= 16384)
            ? (Int(filter.state.slotId) &* 4096) : -1
        var hasPushed = false
        while !chain.isEmpty {
            let node = chain.pop()
            var prev = node.previousElementSibling()
            while !prev.isNull() {
                if !hasPushed {
                    _ = invInvalidateIfNeeded(
                        cursor: prev,
                        session: session,
                        entries: entries,
                        ruleInfo: ruleInfo,
                        bloomPool: &bloomPool,
                        bloomBase: -1,
                        traversalCount: &traversalCount
                    )
                } else if poolBase >= 0 {
                    _ = invInvalidateIfNeeded(
                        cursor: prev,
                        session: session,
                        entries: entries,
                        ruleInfo: ruleInfo,
                        bloomPool: &bloomPool,
                        bloomBase: poolBase,
                        traversalCount: &traversalCount
                    )
                } else {
                    _ = invInvalidateIfNeededWithState(
                        cursor: prev,
                        session: session,
                        entries: entries,
                        ruleInfo: ruleInfo,
                        useBloom: true,
                        bloomState: &filter.state,
                        bloomPool: &bloomPool,
                        traversalCount: &traversalCount
                    )
                }
                prev = prev.previousElementSibling()
            }
            filter.state.pushParent(node, &bloomPool)
            hasPushed = true
        }
        session.releaseBloomFilter(filter, &bloomPool)
    default:
        break
    }
}

private func invRunMatchElementRuleSets(
    element: borrowing WebCore.Element,
    elementScope: borrowing SwiftScopeRuleSetsObject,
    session: borrowing SwiftInvalidationSession,
    map: borrowing ReusableMatchElementMap,
    bloomPool: inout MutableSpan<UInt8>
) {
    if map.isEmpty {
        return
    }
    let savedInvalidating = elementScope.isInvalidatingStyleWithRuleSets
    elementScope.isInvalidatingStyleWithRuleSets = true
    WebCore.Style.styleInvalidationElementMutate(element, 6, 1)
    defer {
        WebCore.Style.styleInvalidationElementMutate(element, 6, 0)
        elementScope.isInvalidatingStyleWithRuleSets = savedInvalidating
    }

    let cursor = WebCore.makeElementCursor(element)
    var totalTraversals = 0
    var bucketIdx = 0
    while bucketIdx < map.activeCount {
        let curIdx = bucketIdx
        bucketIdx &+= 1
        var count = 0
        map.withBucket(at: curIdx) { matchElement, entriesSpan in
            let info = InvalidatorRuleInformation(entriesSpan)
            invInvalidateStyleWithMatchElement(
                cursor: cursor,
                session: session,
                matchElement: matchElement,
                entries: entriesSpan,
                ruleInfo: info,
                bloomPool: &bloomPool,
                traversalCount: &count
            )
        }
        totalTraversals &+= count
    }
    if totalTraversals > 0 {
        WebCore.Style.styleInvalidationElementMutate(
            element,
            5,
            UInt32(truncatingIfNeeded: totalTraversals)
        )
    }
}

private struct InvPseudoKeyList {
    var count: Int = 0
    var inlineKeys = InlineArray<8, SwiftPseudoClassInvalidationKey>(
        repeating: SwiftPseudoClassInvalidationKey(pseudoClass: 0, keyType: .Universal)
    )
    var overflow: [SwiftPseudoClassInvalidationKey] = []

    @inline(always)
    mutating func append(_ key: SwiftPseudoClassInvalidationKey) {
        if count < 8 {
            inlineKeys[count] = key
        } else {
            overflow.append(key)
        }
        count &+= 1
    }

    @inline(always)
    func at(_ index: Int) -> SwiftPseudoClassInvalidationKey {
        index < 8 ? inlineKeys[index] : overflow[index &- 8]
    }
}

private func invCollectPseudoClassInvalidationKeys(
    pseudoClass: UInt8,
    cursor: WebCore.ElementCursor,
    element: borrowing WebCore.Element
) -> InvPseudoKeyList {
    var out = InvPseudoKeyList()
    let ff = cursor.fastFlags()
    if (ff & (1 << 0)) != 0 {
        let id = WebCore.elementIdForStyleResolutionCopy(element)
        if !id.isEmpty() {
            out.append(ruleFeatureMakePseudoClassInvalidationKey(pseudoClass, keyType: .Id, key: id))
        }
    }

    if (ff & (1 << 1)) != 0 {
        let classCount = WebCore.cursorFilterHash(cursor, 2, 0)
        var i: UInt32 = 0
        while i < classCount {
            out.append(
                ruleFeatureMakePseudoClassInvalidationKey(
                    pseudoClass,
                    keyType: .Class,
                    key: WebCore.elementClassAt(element, i)
                )
            )
            i &+= 1
        }
    }

    if (ff & (1 << 2)) != 0 {
        let attrCount = WebCore.elementSynchronizedAttributeCount(element)
        var i: UInt32 = 0
        while i < attrCount {
            let lower = WebCore.qualifiedNameLocalNameLowercaseCopy(WebCore.elementTagQNameCopy(copy element, i))
            if !ruleFeatureUnlikelyToHaveSelectorForAttribute(lower) {
                out.append(ruleFeatureMakePseudoClassInvalidationKey(pseudoClass, keyType: .Attribute, key: lower))
            }
            i &+= 1
        }
    }

    out.append(
        ruleFeatureMakePseudoClassInvalidationKey(
            pseudoClass,
            keyType: .Tag,
            key: WebCore.elementLocalNameLowercaseCopy(element)
        )
    )
    out.append(ruleFeatureMakePseudoClassInvalidationKey(pseudoClass, keyType: .Universal))
    return out
}

private struct PendingPseudoGroupRule {
    var originIndex: UInt8
    var styleRuleToken: UInt32
    var selectorStorage: WebCore.CSSSelectorListStorage
    var selectorIndex: UInt32
    var selectorListIndex: UInt32
}

private struct PendingPseudoGroup {
    var relationRaw: UInt8
    var hasRelationRaw: UInt8
    var isNegation: Bool
    var rules: [PendingPseudoGroupRule]
}

private struct ClassDiffItem {
    var key: UInt64
    var isAdd: Bool
}

private struct ClassInvalidationScratch {
    var oldIds: [UInt64] = []
    var newIds: [UInt64] = []
    var matchedOld: [Bool] = []
    var changes: [ClassDiffItem] = []

    mutating func clear() {
        oldIds.removeAll(keepingCapacity: true)
        newIds.removeAll(keepingCapacity: true)
        matchedOld.removeAll(keepingCapacity: true)
        changes.removeAll(keepingCapacity: true)
    }
}

private struct PendingInvalidationSlot {
    enum Kind: UInt8 {
        case unused = 0
        case single = 1
        case pseudoClass = 2
    }

    var kind: Kind = .unused
    var token: UInt32 = 0
    var element: WebCore.Element?
    var primaryMap = ReusableMatchElementMap()
    var afterMap = ReusableMatchElementMap()

    mutating func clearElementAndKind() {
        kind = .unused
        token = 0
        element = nil
    }

    mutating func promoteAfterToPrimary() {
        kind = .single
        swap(&primaryMap, &afterMap)
        afterMap.clear()
    }
}

private struct InvalidationWorkspace: ~Copyable {
    var slots: [PendingInvalidationSlot] = []
    var freeSlotIndices: [Int] = []
    var nextGeneration: UInt32 = 1
    var mapPool: [ReusableMatchElementMap] = []
    var classScratch = ClassInvalidationScratch()
    var classScratchInUse = false

    @inline(always)
    mutating func acquireMatchMap() -> ReusableMatchElementMap {
        if var reused = mapPool.popLast() {
            reused.clear()
            return reused
        }
        return ReusableMatchElementMap()
    }

    @inline(always)
    mutating func releaseMatchMap(_ map: inout ReusableMatchElementMap) {
        map.clear()
        if mapPool.count < 8 {
            var empty = ReusableMatchElementMap()
            swap(&empty, &map)
            mapPool.append(empty)
        }
    }

    @inline(always)
    mutating func acquireClassScratch() -> ClassInvalidationScratch {
        if !classScratchInUse {
            classScratchInUse = true
            var out = ClassInvalidationScratch()
            swap(&out, &classScratch)
            out.clear()
            return out
        }
        return ClassInvalidationScratch()
    }

    @inline(always)
    mutating func releaseClassScratch(_ scratch: inout ClassInvalidationScratch) {
        scratch.clear()
        if classScratchInUse {
            swap(&classScratch, &scratch)
            classScratchInUse = false
        }
    }

    func resolveSlotIndex(_ token: UInt32) -> Int? {
        guard token != 0 else { return nil }
        let idx = Int(token & 0xFFF)
        guard idx < slots.count,
            slots[idx].token == token,
            slots[idx].kind != .unused
        else {
            return nil
        }
        return idx
    }

    mutating func allocSlot() -> (Int, UInt32) {
        var gen = (nextGeneration &+ 1) & 0x000F_FFFF
        if gen == 0 {
            gen = 1
        }
        nextGeneration = gen
        let idx: Int
        if let reused = freeSlotIndices.popLast() {
            idx = reused
        } else {
            idx = slots.count
            slots.append(PendingInvalidationSlot())
        }
        return (idx, (gen << 12) | UInt32(idx & 0xFFF))
    }

    mutating func freeToken(_ token: UInt32) {
        guard let idx = resolveSlotIndex(token) else { return }
        slots[idx].clearElementAndKind()
        slots[idx].primaryMap.clear()
        slots[idx].afterMap.clear()
        freeSlotIndices.append(idx)
    }

    mutating func allocateSingleToken(
        element: borrowing WebCore.Element,
        map: inout ReusableMatchElementMap
    ) -> UInt32 {
        let (idx, token) = allocSlot()
        slots[idx].kind = .single
        slots[idx].token = token
        slots[idx].element = copy element
        slots[idx].primaryMap.clear()
        swap(&slots[idx].primaryMap, &map)
        releaseMatchMap(&map)
        return token
    }

    mutating func takeSingleMap(_ token: UInt32, removeSlot: Bool) -> ReusableMatchElementMap {
        guard let idx = resolveSlotIndex(token), slots[idx].kind == .single else {
            return acquireMatchMap()
        }
        var out = acquireMatchMap()
        swap(&out, &slots[idx].primaryMap)
        if removeSlot {
            slots[idx].clearElementAndKind()
            slots[idx].afterMap.clear()
            freeSlotIndices.append(idx)
        }
        return out
    }

    mutating func storeOrAllocateSingleToken(
        _ existingToken: UInt32,
        element: borrowing WebCore.Element,
        map: inout ReusableMatchElementMap
    ) -> UInt32 {
        if let idx = resolveSlotIndex(existingToken) {
            slots[idx].kind = .single
            slots[idx].element = copy element
            slots[idx].primaryMap.clear()
            swap(&slots[idx].primaryMap, &map)
            releaseMatchMap(&map)
            return existingToken
        }
        return allocateSingleToken(element: element, map: &map)
    }

    mutating func takePseudoMaps(
        _ existingToken: UInt32
    ) -> (ReusableMatchElementMap, ReusableMatchElementMap) {
        guard let idx = resolveSlotIndex(existingToken), slots[idx].kind == .pseudoClass else {
            return (acquireMatchMap(), acquireMatchMap())
        }
        var b = acquireMatchMap()
        var a = acquireMatchMap()
        swap(&b, &slots[idx].primaryMap)
        swap(&a, &slots[idx].afterMap)
        return (b, a)
    }

    mutating func storeOrAllocatePseudoToken(
        _ existingToken: UInt32,
        element: borrowing WebCore.Element,
        before: inout ReusableMatchElementMap,
        after: inout ReusableMatchElementMap
    ) -> UInt32 {
        let idx: Int
        let token: UInt32
        if let existing = resolveSlotIndex(existingToken) {
            idx = existing
            token = existingToken
        } else {
            (idx, token) = allocSlot()
            slots[idx].token = token
        }
        slots[idx].kind = .pseudoClass
        slots[idx].element = copy element
        slots[idx].primaryMap.clear()
        slots[idx].afterMap.clear()
        swap(&slots[idx].primaryMap, &before)
        swap(&slots[idx].afterMap, &after)
        releaseMatchMap(&before)
        releaseMatchMap(&after)
        return token
    }

    mutating func stepPseudoBefore(
        _ token: UInt32
    ) -> (WebCore.Element, ReusableMatchElementMap)? {
        guard let idx = resolveSlotIndex(token),
            slots[idx].kind == .pseudoClass,
            let el = slots[idx].element
        else {
            return nil
        }
        var before = acquireMatchMap()
        swap(&before, &slots[idx].primaryMap)
        if slots[idx].afterMap.isEmpty {
            slots[idx].clearElementAndKind()
            slots[idx].afterMap.clear()
            freeSlotIndices.append(idx)
        } else {
            slots[idx].promoteAfterToPrimary()
        }
        return (el, before)
    }

    mutating func popFinishToken(
        _ token: UInt32
    ) -> (WebCore.Element, ReusableMatchElementMap)? {
        guard let idx = resolveSlotIndex(token), let el = slots[idx].element else {
            return nil
        }
        let kind = slots[idx].kind
        var out = acquireMatchMap()
        if kind == .single {
            swap(&out, &slots[idx].primaryMap)
            slots[idx].afterMap.clear()
        } else {
            swap(&out, &slots[idx].afterMap)
            slots[idx].primaryMap.clear()
        }
        slots[idx].clearElementAndKind()
        freeSlotIndices.append(idx)
        return (el, out)
    }
}

private struct ScopeInvalidationState: ~Copyable {
    var frozenFeatures = FrozenScopeFeatures()
    var workspace = InvalidationWorkspace()
    var idInvalidationRuleSetsCache: [UInt64: ContiguousArray<CachedInvalidationEntry>] = [:]
    var classInvalidationRuleSetsCache: [UInt64: ContiguousArray<CachedInvalidationEntry>] = [:]
    var attributeInvalidationRuleSetsCache: [UInt64: ContiguousArray<CachedInvalidationEntry>] = [:]
    var pseudoClassInvalidationRuleSetsCache: [SwiftPseudoClassInvalidationKey: [SwiftInvalidationRuleSet]] = [:]
    var hasPseudoClassInvalidationRuleSetsCache: [SwiftPseudoClassInvalidationKey: [SwiftInvalidationRuleSet]] = [:]

    mutating func clearCaches() {
        idInvalidationRuleSetsCache.removeAll()
        classInvalidationRuleSetsCache.removeAll()
        attributeInvalidationRuleSetsCache.removeAll()
        pseudoClassInvalidationRuleSetsCache.removeAll()
        hasPseudoClassInvalidationRuleSetsCache.removeAll()
    }

    @inline(never)
    private static func freezeEntries(_ built: [SwiftInvalidationRuleSet]) -> ContiguousArray<CachedInvalidationEntry> {
        var cached = ContiguousArray<CachedInvalidationEntry>()
        cached.reserveCapacity(built.count)
        for invRS in built {
            cached.append(
                CachedInvalidationEntry(
                    matchElement: invRS.matchElement,
                    frozen: ensureFrozenRuleSet(invRS.ruleSet),
                    isNegation: invRS.isNegation == .Yes,
                    invalidationSelector: invRS.invalidationSelector,
                    scopeSelector: invRS.scopeSelector
                )
            )
        }
        return cached
    }

    @inline(never)
    mutating func buildAndCacheIdEntries(_ idKey: UInt64) -> ContiguousArray<CachedInvalidationEntry> {
        guard let features = frozenFeatures.idRules[idKey], !features.isEmpty else {
            let empty = ContiguousArray<CachedInvalidationEntry>()
            idInvalidationRuleSetsCache[idKey] = empty
            return empty
        }
        let cached = Self.freezeEntries(swiftBuildInvalidationRuleSets(from: features))
        idInvalidationRuleSetsCache[idKey] = cached
        return cached
    }

    @inline(never)
    mutating func buildAndCacheClassEntries(_ classKey: UInt64) -> ContiguousArray<CachedInvalidationEntry> {
        guard let features = frozenFeatures.classRules[classKey], !features.isEmpty else {
            let empty = ContiguousArray<CachedInvalidationEntry>()
            classInvalidationRuleSetsCache[classKey] = empty
            return empty
        }
        let cached = Self.freezeEntries(swiftBuildInvalidationRuleSets(from: features))
        classInvalidationRuleSetsCache[classKey] = cached
        return cached
    }

    @inline(never)
    mutating func buildAndCacheAttributeEntries(_ attrKey: UInt64) -> ContiguousArray<CachedInvalidationEntry> {
        guard let features = frozenFeatures.attributeRules[attrKey], !features.isEmpty else {
            let empty = ContiguousArray<CachedInvalidationEntry>()
            attributeInvalidationRuleSetsCache[attrKey] = empty
            return empty
        }
        let cached = Self.freezeEntries(swiftBuildInvalidationRuleSets(from: features))
        attributeInvalidationRuleSetsCache[attrKey] = cached
        return cached
    }

    mutating func idEntries(_ idKey: UInt64) -> ContiguousArray<CachedInvalidationEntry>? {
        guard idKey != 0 else { return nil }
        if let cached = idInvalidationRuleSetsCache[idKey] {
            return cached.isEmpty ? nil : cached
        }
        let built = buildAndCacheIdEntries(idKey)
        return built.isEmpty ? nil : built
    }

    mutating func classEntries(_ classKey: UInt64) -> ContiguousArray<CachedInvalidationEntry>? {
        guard classKey != 0 else { return nil }
        if let cached = classInvalidationRuleSetsCache[classKey] {
            return cached.isEmpty ? nil : cached
        }
        let built = buildAndCacheClassEntries(classKey)
        return built.isEmpty ? nil : built
    }

    mutating func attributeEntries(_ attrKey: UInt64) -> ContiguousArray<CachedInvalidationEntry>? {
        guard attrKey != 0 else { return nil }
        if let cached = attributeInvalidationRuleSetsCache[attrKey] {
            return cached.isEmpty ? nil : cached
        }
        let built = buildAndCacheAttributeEntries(attrKey)
        return built.isEmpty ? nil : built
    }

    mutating func pseudoClassRuleSets(
        _ key: SwiftPseudoClassInvalidationKey
    ) -> [SwiftInvalidationRuleSet]? {
        if let cached = pseudoClassInvalidationRuleSetsCache[key] {
            return cached.isEmpty ? nil : cached
        }
        guard let features = frozenFeatures.pseudoClassRules[key], !features.isEmpty else {
            pseudoClassInvalidationRuleSetsCache[key] = []
            return nil
        }
        let built = swiftBuildInvalidationRuleSets(from: features)
        pseudoClassInvalidationRuleSetsCache[key] = built
        return built.isEmpty ? nil : built
    }

    mutating func hasPseudoClassRuleSets(
        _ key: SwiftPseudoClassInvalidationKey
    ) -> [SwiftInvalidationRuleSet]? {
        if let cached = hasPseudoClassInvalidationRuleSetsCache[key] {
            return cached.isEmpty ? nil : cached
        }
        guard let features = frozenFeatures.hasPseudoClassRules[key], !features.isEmpty else {
            hasPseudoClassInvalidationRuleSetsCache[key] = []
            return nil
        }
        let built = swiftBuildInvalidationRuleSets(from: features)
        hasPseudoClassInvalidationRuleSetsCache[key] = built
        return built.isEmpty ? nil : built
    }
}

/// Direct Swift backing object owned by each `WebCore::Style::ScopeRuleSets` via `UniqueRef<SwiftScopeRuleSetsHolder>`.
@_expose(Cxx)
final class SwiftScopeRuleSetsObject {
    fileprivate var isInvalidatingStyleWithRuleSets: Bool = false
    fileprivate var defaultStyleObj: SwiftRuleSetObject?
    fileprivate var uaMQStyleObj: SwiftRuleSetObject?
    fileprivate var authorStyleObj: SwiftRuleSetObject?
    fileprivate var userStyleObj: SwiftRuleSetObject?
    fileprivate var quirkStyleObj: SwiftRuleSetObject?

    fileprivate var cachedContainerCustomPropertyAtoms: [WTF.AtomString]?
    fileprivate var cachedSelectorsForStyleAttribute: SwiftSelectorsForStyleAttribute?
    fileprivate var pendingPseudoGroups: [PendingPseudoGroup] = []

    fileprivate var invState = ScopeInvalidationState()

    @_expose(Cxx)
    init() {}

    @inline(always)
    fileprivate func withInvState<R>(_ body: (inout ScopeInvalidationState) -> R) -> R {
        body(&invState)
    }

    fileprivate func clearInvalidationCaches() {
        invState.clearCaches()
        cachedContainerCustomPropertyAtoms = nil
        cachedSelectorsForStyleAttribute = nil
    }

    @inline(always)
    fileprivate func ensureFrozenFeatures() -> FrozenScopeFeatures {
        invState.frozenFeatures
    }

    fileprivate var hasUserAgentPartRules: Bool {
        if let authorRS = authorStyleObj, ensureFrozenRuleSet(authorRS).hasUserAgentPartRules {
            return true
        }
        if let userRS = userStyleObj, ensureFrozenRuleSet(userRS).hasUserAgentPartRules {
            return true
        }
        if let quirkRS = quirkStyleObj, ensureFrozenRuleSet(quirkRS).hasUserAgentPartRules {
            return true
        }
        return false
    }

    fileprivate var hasCuePseudoElementRules: Bool {
        if let authorRS = authorStyleObj, (ensureFrozenRuleSet(authorRS).nonEmptyMask & FrozenRuleSet.maskCue) != 0 {
            return true
        }
        if let userRS = userStyleObj, (ensureFrozenRuleSet(userRS).nonEmptyMask & FrozenRuleSet.maskCue) != 0 {
            return true
        }
        if let quirkRS = quirkStyleObj, (ensureFrozenRuleSet(quirkRS).nonEmptyMask & FrozenRuleSet.maskCue) != 0 {
            return true
        }
        return false
    }

    fileprivate var hasHostOrShadowTreeHostRules: Bool {
        if let authorRS = authorStyleObj {
            let f = ensureFrozenRuleSet(authorRS)
            if f.hasRulesMatchingShadowHost || f.hasHostPseudoClassRulesMatchingInShadowTree {
                return true
            }
        }
        if let userRS = userStyleObj {
            let f = ensureFrozenRuleSet(userRS)
            if f.hasRulesMatchingShadowHost || f.hasHostPseudoClassRulesMatchingInShadowTree {
                return true
            }
        }
        if let quirkRS = quirkStyleObj {
            let f = ensureFrozenRuleSet(quirkRS)
            if f.hasRulesMatchingShadowHost || f.hasHostPseudoClassRulesMatchingInShadowTree {
                return true
            }
        }
        return false
    }

    fileprivate var hasShadowRootHostRules: Bool {
        if let authorRS = authorStyleObj, ensureFrozenRuleSet(authorRS).hasRulesMatchingShadowHost {
            return true
        }
        if let userRS = userStyleObj, ensureFrozenRuleSet(userRS).hasRulesMatchingShadowHost {
            return true
        }
        if let quirkRS = quirkStyleObj, ensureFrozenRuleSet(quirkRS).hasRulesMatchingShadowHost {
            return true
        }
        return false
    }

    fileprivate var hasSlottedPseudoElementRules: Bool {
        if let authorRS = authorStyleObj, (ensureFrozenRuleSet(authorRS).nonEmptyMask & FrozenRuleSet.maskSlotted) != 0 {
            return true
        }
        if let userRS = userStyleObj, (ensureFrozenRuleSet(userRS).nonEmptyMask & FrozenRuleSet.maskSlotted) != 0 {
            return true
        }
        if let quirkRS = quirkStyleObj, (ensureFrozenRuleSet(quirkRS).nonEmptyMask & FrozenRuleSet.maskSlotted) != 0 {
            return true
        }
        return false
    }

    fileprivate func idInvalidationEntries(_ idKey: UInt64) -> ContiguousArray<CachedInvalidationEntry>? {
        invState.idEntries(idKey)
    }

    fileprivate func classInvalidationEntries(_ classKey: UInt64) -> ContiguousArray<CachedInvalidationEntry>? {
        invState.classEntries(classKey)
    }

    fileprivate func attributeInvalidationEntries(_ attrKey: UInt64) -> ContiguousArray<CachedInvalidationEntry>? {
        invState.attributeEntries(attrKey)
    }

    fileprivate func pseudoClassInvalidationRuleSets(
        _ key: SwiftPseudoClassInvalidationKey
    ) -> [SwiftInvalidationRuleSet]? {
        invState.pseudoClassRuleSets(key)
    }

    fileprivate func hasPseudoClassInvalidationRuleSets(
        _ key: SwiftPseudoClassInvalidationKey
    ) -> [SwiftInvalidationRuleSet]? {
        invState.hasPseudoClassRuleSets(key)
    }

    @_expose(Cxx)
    func clearOriginRuleSets() {
        defaultStyleObj = nil
        uaMQStyleObj = nil
        authorStyleObj = nil
        userStyleObj = nil
        quirkStyleObj = nil
    }

    @_expose(Cxx)
    func bindOriginRuleSet(_ slot: UInt8, _ rsObj: borrowing SwiftRuleSetObject) {
        switch slot {
        case 0:
            defaultStyleObj = copy rsObj
        case 1:
            uaMQStyleObj = copy rsObj
        case 2:
            authorStyleObj = copy rsObj
        case 3:
            userStyleObj = copy rsObj
        default:
            quirkStyleObj = copy rsObj
        }
    }

    @_expose(Cxx)
    func collectFeatures() {
        precondition(!isInvalidatingStyleWithRuleSets)

        let defaultRS = defaultStyleObj
        let uaRS = uaMQStyleObj
        let authorRS = authorStyleObj
        let userRS = userStyleObj
        let quirkRS = quirkStyleObj

        var merged = SwiftRuleFeatureSet()
        if let defaultRS {
            defaultRS.withState { merged.add($0.features) }
        }
        if let uaRS {
            uaRS.withState { merged.add($0.features) }
        }
        if let authorRS {
            authorRS.withState { merged.add($0.features) }
        }
        if let userRS {
            userRS.withState { merged.add($0.features) }
        }
        if let quirkRS {
            quirkRS.withState { merged.add($0.features) }
        }
        merged.shrinkToFit()

        invState.frozenFeatures = FrozenScopeFeatures(merged)
        clearInvalidationCaches()
    }

    @_expose(Cxx)
    func featureAtomAt(_ index: UInt32) -> WTF.AtomString {
        let idx = Int(index)
        if cachedContainerCustomPropertyAtoms == nil {
            let authorRS = authorStyleObj
            let userRS = userStyleObj
            let quirkRS = quirkStyleObj
            var seenIds: Set<UInt64> = []
            var atoms: [WTF.AtomString] = []

            func appendFrom(_ rsObj: SwiftRuleSetObject?) {
                guard let rsObj else { return }
                let rsAtoms = ensureFrozenRuleSet(rsObj).containerCustomPropertyAtoms
                if atoms.isEmpty && !rsAtoms.isEmpty {
                    atoms.reserveCapacity(rsAtoms.count)
                }
                for atom in rsAtoms {
                    let id = WebCore.atomStringIdentity(atom)
                    if id != 0 && seenIds.insert(id).inserted {
                        atoms.append(atom)
                    }
                }
            }

            appendFrom(authorRS)
            appendFrom(userRS)
            appendFrom(quirkRS)
            cachedContainerCustomPropertyAtoms = atoms
        }
        guard let list = cachedContainerCustomPropertyAtoms, idx < list.count else {
            return WTF.AtomString()
        }
        return list[idx]
    }

    @_expose(Cxx)
    func hasSelectorForAttribute(_ atomKey: UInt64, _ isHTML: Bool) -> Bool {
        isHTML
            ? invState.frozenFeatures.attributeLowercaseLocalNamesInRules.contains(atomKey)
            : invState.frozenFeatures.attributeLocalNamesInRules.contains(atomKey)
    }

    @_expose(Cxx)
    func selectorsForStyleAttribute() -> UInt8 {
        if let cached = cachedSelectorsForStyleAttribute {
            return cached.rawValue
        }
        let computed: SwiftSelectorsForStyleAttribute
        if !invState.frozenFeatures.attributeRules.isEmpty {
            let styleKey = WebCore.atomStringIdentity(makeAtomString("style"))
            if let ruleSets = attributeInvalidationEntries(styleKey) {
                var foundNonSubject = false
                for entry in ruleSets where entry.matchElement.relation != .Subject {
                    foundNonSubject = true
                    break
                }
                computed = foundNonSubject ? .nonSubjectPosition : .subjectPositionOnly
            } else {
                computed = .none
            }
        } else {
            computed = .none
        }
        cachedSelectorsForStyleAttribute = computed
        return computed.rawValue
    }

    @_expose(Cxx)
    func pseudoGroupHeaderAt(_ groupIndex: UInt32) -> UInt64 {
        if groupIndex == UInt32.max {
            return UInt64(invState.frozenFeatures.classRules.count)
        }
        let g = Int(groupIndex)
        guard g < pendingPseudoGroups.count else {
            return 0
        }
        let grp = pendingPseudoGroups[g]
        return UInt64(grp.rules.count)
            | (UInt64(grp.relationRaw & 0xF) << 32)
            | (UInt64(grp.hasRelationRaw & 0xF) << 36)
            | (grp.isNegation ? (UInt64(1) << 40) : 0)
    }

    @_expose(Cxx)
    func pseudoGroupRuleSourceAt(_ groupIndex: UInt32, _ ruleIndex: UInt32) -> UInt64 {
        let g = Int(groupIndex)
        let r = Int(ruleIndex)
        guard g < pendingPseudoGroups.count, r < pendingPseudoGroups[g].rules.count else {
            return 0
        }
        let item = pendingPseudoGroups[g].rules[r]
        return UInt64(item.styleRuleToken) | (UInt64(item.originIndex) << 32)
    }

    @_expose(Cxx)
    func commitPseudoGroupRule(
        _ groupIndex: UInt32,
        _ ruleIndex: UInt32,
        _ targetRSObj: borrowing SwiftRuleSetObject,
        _ newStyleRuleToken: UInt32,
        _ ruleFlags: UInt32
    ) {
        let g = Int(groupIndex)
        let r = Int(ruleIndex)
        var itemOpt: PendingPseudoGroupRule?
        var isLastInGroup = false
        var isLastGroup = false
        do {
            if g < pendingPseudoGroups.count, r < pendingPseudoGroups[g].rules.count {
                itemOpt = pendingPseudoGroups[g].rules[r]
                isLastInGroup = (r + 1 == pendingPseudoGroups[g].rules.count)
                isLastGroup = isLastInGroup && (g + 1 == pendingPseudoGroups.count)
            }
        }
        guard let item = itemOpt else {
            return
        }
        targetRSObj.addInvalidationRule(
            styleRuleToken: newStyleRuleToken,
            storage: item.selectorStorage,
            selectorIndex: item.selectorIndex,
            selectorListIndex: item.selectorListIndex,
            hasDocumentSecurityOrigin: (ruleFlags & 8) != 0,
            hasEmptyProperties: (ruleFlags & 2) != 0,
            hasGeneratedContentProperty: (ruleFlags & 4) != 0
        )
        if isLastInGroup {
            targetRSObj.withMutableState { $0.shrinkToFit() }
            if isLastGroup {
                pendingPseudoGroups.removeAll()
            }
        }
    }
}

/// Groups pseudo-class invalidation rules matching `(pseudoClass, keyTypeRaw, keyAtom)` on `scopeObj`.
@_expose(Cxx)
func swiftBeginPseudoClassInvalidationBuild(
    _ scopeObj: borrowing SwiftScopeRuleSetsObject,
    _ pseudoClass: UInt16,
    _ keyTypeRaw: UInt8,
    _ keyAtom: WTF.AtomString
) -> UInt32 {
    scopeObj.pendingPseudoGroups.removeAll(keepingCapacity: true)
    guard let pseudoClassByte = UInt8(exactly: pseudoClass) else {
        return 0
    }
    let keyType = WebCore.Style.InvalidationKeyType(rawValue: keyTypeRaw) ?? .Universal
    let lookupKey = SwiftPseudoClassInvalidationKey(
        pseudoClass: pseudoClassByte,
        keyType: keyType,
        keyAtom: keyAtom
    )
    let origins: [(UInt8, SwiftRuleSetObject?)] = [
        (0, scopeObj.defaultStyleObj),
        (1, scopeObj.uaMQStyleObj),
        (2, scopeObj.authorStyleObj),
        (3, scopeObj.userStyleObj),
        (4, scopeObj.quirkStyleObj),
    ]
    var groupIndexByKey: [InvalidationRuleSetGroupingKey: Int] = [:]
    var builtGroups: [PendingPseudoGroup] = []

    for (originIndex, rsObjOpt) in origins {
        guard let rsObj = rsObjOpt else {
            continue
        }
        rsObj.withState { rsState in
            guard let features = rsState.features.pseudoClassRules[lookupKey] else {
                return
            }
            if builtGroups.isEmpty {
                builtGroups.reserveCapacity(features.count)
            }
            for rf in features {
                guard let token = rsState.findStyleRuleToken(position: rf.rulePosition) else {
                    continue
                }
                let groupKey = InvalidationRuleSetGroupingKey(
                    matchElement: rf.matchElement,
                    isNegation: rf.isNegation,
                    invalidationSelector: rf.invalidationSelector,
                    scopeSelector: rf.scopeSelector
                )
                let groupIdx: Int
                if let existing = groupIndexByKey[groupKey] {
                    groupIdx = existing
                } else {
                    groupIdx = builtGroups.count
                    groupIndexByKey[groupKey] = groupIdx
                    builtGroups.append(
                        PendingPseudoGroup(
                            relationRaw: rf.matchElement.relation.rawValue,
                            hasRelationRaw: rf.matchElement.hasRelation?.rawValue ?? 0xF,
                            isNegation: rf.isNegation == .Yes,
                            rules: []
                        )
                    )
                }
                builtGroups[groupIdx].rules
                    .append(
                        PendingPseudoGroupRule(
                            originIndex: originIndex,
                            styleRuleToken: token,
                            selectorStorage: rf.selectorStorage,
                            selectorIndex: UInt32(rf.selectorIndex),
                            selectorListIndex: UInt32(rf.selectorListIndex)
                        )
                    )
            }
        }
    }
    scopeObj.pendingPseudoGroups = builtGroups
    return UInt32(builtGroups.count)
}

/// Stack-scoped session bridging DOM scope queries, `Style::Invalidator` rule sets, and `:has()` child lists without global state.
@_expose(Cxx)
final class SwiftInvalidationSession {
    fileprivate var resolvedScope: SwiftScopeRuleSetsObject?
    fileprivate var invalidatorEntries: [PendingMatchElementEntry] = []
    fileprivate var insertedElements: [WebCore.Element] = []
    fileprivate var bloomSlot0: InvalidatorBloomFilter? = nil
    fileprivate var bloomSlot1: InvalidatorBloomFilter? = nil
    fileprivate var bloomSlotMask: UInt8 = 0

    @_expose(Cxx)
    init() {}

    fileprivate func acquireBloomFilter(hasPool: Bool) -> InvalidatorBloomFilter {
        let b: InvalidatorBloomFilter
        if let pooled = bloomSlot0.take() {
            b = pooled
        } else if let pooled = bloomSlot1.take() {
            b = pooled
        } else {
            b = InvalidatorBloomFilter()
        }

        let mask = bloomSlotMask
        var slot: UInt8 = 0xFF
        if (mask & 1) == 0 {
            bloomSlotMask = mask | 1
            slot = 0
        } else if (mask & 2) == 0 {
            bloomSlotMask = mask | 2
            slot = 1
        } else if (mask & 4) == 0 {
            bloomSlotMask = mask | 4
            slot = 2
        } else if (mask & 8) == 0 {
            bloomSlotMask = mask | 8
            slot = 3
        }
        b.state.attachSlot(slot, hasPool: hasPool)
        return b
    }

    @inline(never)
    fileprivate func releaseBloomFilter(_ filter: InvalidatorBloomFilter, _ bloomPool: inout MutableSpan<UInt8>) {
        if !filter.state.isActive {
            return
        }
        let slot = filter.state.slotId
        filter.state.reset(&bloomPool)
        filter.state.detachSlot()
        if slot < 4 {
            bloomSlotMask &= ~(UInt8(1) << slot)
        }
        if bloomSlot0 == nil {
            bloomSlot0 = filter
        } else if bloomSlot1 == nil {
            bloomSlot1 = filter
        }
    }

    @_expose(Cxx)
    func bindResolvedScope(_ scope: borrowing SwiftScopeRuleSetsObject) {
        resolvedScope = copy scope
    }

    @_expose(Cxx)
    func addInvalidatorRuleSet(_ rsObj: borrowing SwiftRuleSetObject, _ isNegation: Bool) {
        invalidatorEntries.append(
            PendingMatchElementEntry(
                frozen: ensureFrozenRuleSet(rsObj),
                isNegation: isNegation,
                scopeSelector: nil
            )
        )
    }

    @_expose(Cxx)
    func addInsertedElement(_ element: borrowing WebCore.Element) {
        insertedElements.append(copy element)
    }

    @_expose(Cxx)
    func resetForReuse() {
        resolvedScope = nil
        invalidatorEntries.removeAll(keepingCapacity: true)
        insertedElements.removeAll(keepingCapacity: true)
    }
}

/// Executes `Style::Invalidator` operations across `Document`, `ShadowRoot`, or `Element` subtrees.
///
/// C++ owner: `s_invBloomPools[poolIdx]` in static `.bss` storage acquired exclusively by `ScopedInvalidationSession`
/// for the duration of this synchronous call (`16384` bytes = 4 disjoint 4096-byte Bloom tables at `slotId * 4096`, or
/// `0` bytes on deep recursion fallback). Single-threaded on the main thread; nested `ScopedInvalidationSession`s
/// acquire distinct `poolIdx`s and nested shadow invalidations within a session acquire distinct `slotId`s (`0..3`)
/// via `session.bloomSlotMask`. `UInt8` has no invalid bit patterns.
/// FIXME: (rdar://186723514) Receive MutableSpan directly once C++ interop supports safe span parameters.
@_expose(Cxx)
func swiftInvalidatorRun(
    _ session: borrowing SwiftInvalidationSession,
    _ rootElement: WebCore.Element?,
    _ shadowHost: WebCore.Element?,
    _ mode: UInt8,
    _ skipShadowParts: Bool,
    _ bloomPool: WebCore.CSSSelectorMutableUInt8Span
) {
    defer { session.resetForReuse() }
    switch mode {
    case 3:
        if !skipShadowParts {
            invInvalidateShadowPartsFromFirstChild(rootElement)
        }
        return

    case 4, 5:
        if mode == 5 {
            var childOpt = copy rootElement
            while let child = childOpt {
                child.invalidateStyleForSubtree()
                childOpt = WebCore.elementNextSibling(child)
            }
        }
        guard let host = shadowHost else {
            return
        }
        let shadowScopeObj = session.resolvedScope
        session.resolvedScope = nil
        if shadowScopeObj?.hasShadowRootHostRules ?? true {
            host.invalidateStyle()
        }
        if shadowScopeObj?.hasSlottedPseudoElementRules ?? true {
            var hostChildOpt = WebCore.elementFirstChild(host)
            while let hostChild = hostChildOpt {
                hostChild.invalidateStyle()
                hostChildOpt = WebCore.elementNextSibling(hostChild)
            }
        }
        return

    default:
        break
    }

    let entries = session.invalidatorEntries
    if entries.isEmpty {
        return
    }
    let entriesSpan = entries.span
    let ruleInfo = InvalidatorRuleInformation(entriesSpan)
    var bloomPoolSpan = unsafe MutableSpan(_unsafeCxxSpan: bloomPool)
    var traversalCount = 0

    switch mode {
    case 0:
        guard let docElement = rootElement else {
            return
        }
        var filter: InvalidatorBloomFilter? = nil
        invInvalidateStyleForTree(
            root: WebCore.makeElementCursor(docElement),
            session: session,
            entries: entriesSpan,
            ruleInfo: ruleInfo,
            useBloom: true,
            bloomFilter: &filter,
            bloomPool: &bloomPoolSpan,
            traversalCount: &traversalCount
        )
        if let f = filter {
            session.releaseBloomFilter(f, &bloomPoolSpan)
        }
    case 1:
        if ruleInfo.hasRulesMatchingShadowHost, let host = shadowHost {
            host.invalidateStyle()
        }
        var filter: InvalidatorBloomFilter? = nil
        var childCursor = rootElement.map { WebCore.makeElementCursor($0) } ?? WebCore.ElementCursor()
        while !childCursor.isNull() {
            if let f = filter {
                f.resetState(&bloomPoolSpan)
            }
            invInvalidateStyleForTree(
                root: childCursor,
                session: session,
                entries: entriesSpan,
                ruleInfo: ruleInfo,
                useBloom: true,
                bloomFilter: &filter,
                bloomPool: &bloomPoolSpan,
                traversalCount: &traversalCount
            )
            childCursor = childCursor.nextElementSibling()
        }
        if let f = filter {
            session.releaseBloomFilter(f, &bloomPoolSpan)
        }
    case 2:
        guard let target = rootElement else {
            return
        }
        var noFilter: InvalidatorBloomFilter? = nil
        invInvalidateStyleForTree(
            root: WebCore.makeElementCursor(target),
            session: session,
            entries: entriesSpan,
            ruleInfo: ruleInfo,
            useBloom: false,
            bloomFilter: &noFilter,
            bloomPool: &bloomPoolSpan,
            traversalCount: &traversalCount
        )
    default:
        break
    }
}

/// Dispatches element attribute, class, id, and pseudo-class invalidation steps (`op == 0..5`).
///
/// C++ owner: `s_invBloomPools[poolIdx]` in static `.bss` storage acquired exclusively by `ScopedInvalidationSession`
/// for the duration of this synchronous call (`16384` bytes = 4 disjoint 4096-byte Bloom tables at `slotId * 4096`, or
/// `0` bytes on deep recursion fallback). Single-threaded on the main thread; nested `ScopedInvalidationSession`s
/// acquire distinct `poolIdx`s and nested shadow invalidations within a session acquire distinct `slotId`s (`0..3`)
/// via `session.bloomSlotMask`. `UInt8` has no invalid bit patterns.
/// FIXME: (rdar://186723514) Receive MutableSpan directly once C++ interop supports safe span parameters.
@_expose(Cxx)
func swiftRunElementInvalidation(
    _ scopeObj: borrowing SwiftScopeRuleSetsObject,
    _ session: borrowing SwiftInvalidationSession,
    _ element: borrowing WebCore.Element,
    _ op: UInt8,
    _ token: UInt32,
    _ packed: UInt32,
    _ bloomPool: WebCore.CSSSelectorMutableUInt8Span
) -> UInt32 {
    var bloomPoolSpan = unsafe MutableSpan(_unsafeCxxSpan: bloomPool)
    switch op {
    case 0:
        swiftInvalidateFinishToken(scopeObj, session, token, &bloomPoolSpan)
        return 0
    case 1:
        return swiftInvalidateAttributeBegin(scopeObj, session, element, &bloomPoolSpan)
    case 2:
        return swiftInvalidateClassBegin(scopeObj, session, element, &bloomPoolSpan)
    case 3:
        return swiftInvalidateIdStep(scopeObj, session, element, token, packed != 0, &bloomPoolSpan)
    case 4:
        return swiftInvalidatePseudoClassStep(
            scopeObj,
            session,
            element,
            UInt8(truncatingIfNeeded: packed),
            UInt8(truncatingIfNeeded: packed >> 8),
            UInt8(truncatingIfNeeded: packed >> 16),
            token
        )
    case 5:
        swiftInvalidatePseudoClassBefore(scopeObj, session, token, &bloomPoolSpan)
        return 0
    default:
        return 0
    }
}

@inline(never)
private func swiftInvalidateAttributeBeginShadow(
    _ scopeObj: borrowing SwiftScopeRuleSetsObject,
    _ session: borrowing SwiftInvalidationSession,
    _ element: borrowing WebCore.Element,
    cursor: WebCore.ElementCursor,
    isHTMLElement: Bool,
    documentIsHTML: Bool,
    isHTML: Bool,
    hasShadow: Bool,
    attrLocal: borrowing WTF.AtomString,
    attrLower: borrowing WTF.AtomString,
    localKey: UInt64,
    lowerKey: UInt64,
    oldValue: WTF.AtomString,
    newValue: WTF.AtomString,
    _ bloomPool: inout MutableSpan<UInt8>
) -> UInt32 {
    var shouldInvalidateCurrent = false
    var mayAffectStyleInShadowTree = false

    let scopes = invCollectFeatureScopes(element, cursor, elementScope: scopeObj, session)
    let primary = scopes.primary
    if scopes.primaryMayAffectShadow {
        let affected =
            isHTML
            ? primary.attributeLowercaseLocalNamesInRules.contains(localKey)
            : primary.attributeLocalNamesInRules.contains(localKey)
        if affected {
            mayAffectStyleInShadowTree = true
        }
    }
    if primary.attributesAffectingHost.contains(lowerKey) {
        shouldInvalidateCurrent = true
    }
    var sIdx = 0
    while sIdx < scopes.extraCount {
        let features = scopes.extra(at: sIdx)
        sIdx &+= 1
        if features.attributesAffectingHost.contains(lowerKey) {
            shouldInvalidateCurrent = true
        }
    }

    let substCode = WebCore.elementSelectorQueryUInt32(element, 25, attrLower)
    if substCode != 0 {
        shouldInvalidateCurrent = true
        if substCode == 2 && hasShadow {
            mayAffectStyleInShadowTree = true
        }
    }

    if mayAffectStyleInShadowTree {
        element.invalidateStyleForSubtree()
    }
    if shouldInvalidateCurrent {
        element.invalidateStyle()
    }

    let primaryRules = scopeObj.attributeInvalidationEntries(lowerKey)
    let shadowRules =
        hasShadow
        ? invShadowScopeRuleSetsObjectForHost(element, session)?.attributeInvalidationEntries(lowerKey)
        : nil
    if primaryRules == nil && shadowRules == nil {
        return 0
    }

    let attributeName = WebCore.QualifiedName(
        WebCore.cssSwiftActiveAtom(0, 0),
        attrLocal,
        WebCore.cssSwiftActiveAtom(0, 2)
    )
    var matchElementRuleSets: ReusableMatchElementMap? = scopeObj.withInvState { state in
        var outMap: ReusableMatchElementMap? = nil
        if let primaryRules {
            invCollectAttributeInvalidation(
                entries: primaryRules.span,
                ws: &state.workspace,
                isHTMLElement: isHTMLElement,
                documentIsHTML: documentIsHTML,
                attributeName: attributeName,
                oldValue: oldValue,
                newValue: newValue,
                onlyHost: false,
                into: &outMap
            )
        }
        if let shadowRules {
            invCollectAttributeInvalidation(
                entries: shadowRules.span,
                ws: &state.workspace,
                isHTMLElement: isHTMLElement,
                documentIsHTML: documentIsHTML,
                attributeName: attributeName,
                oldValue: oldValue,
                newValue: newValue,
                onlyHost: true,
                into: &outMap
            )
        }
        return outMap
    }

    guard var map = matchElementRuleSets, !map.isEmpty else {
        if var unused = matchElementRuleSets {
            scopeObj.withInvState { $0.workspace.releaseMatchMap(&unused) }
        }
        return 0
    }
    matchElementRuleSets = nil
    invRunMatchElementRuleSets(element: element, elementScope: scopeObj, session: session, map: map, bloomPool: &bloomPool)
    return scopeObj.withInvState { $0.workspace.allocateSingleToken(element: element, map: &map) }
}

@inline(never)
private func swiftInvalidateAttributeBegin(
    _ scopeObj: borrowing SwiftScopeRuleSetsObject,
    _ session: borrowing SwiftInvalidationSession,
    _ element: borrowing WebCore.Element,
    _ bloomPool: inout MutableSpan<UInt8>
) -> UInt32 {
    let oldValue = WebCore.cssSwiftActiveAtom(0, 3)
    let newValue = WebCore.cssSwiftActiveAtom(0, 4)
    if WebCore.atomStringIdentity(oldValue) == WebCore.atomStringIdentity(newValue) {
        return 0
    }

    let cursor = WebCore.makeElementCursor(element)
    let ff = cursor.fastFlags()
    let isHTMLElement = (ff & (1 << 3)) != 0
    let documentIsHTML = (ff & (1 << 13)) != 0
    let isHTML = isHTMLElement && documentIsHTML
    let hasShadow = (ff & (1 << 11)) != 0

    let attrLocal = WebCore.cssSwiftActiveAtom(0, 1)
    let attrLower = attrLocal.convertToASCIILowercase()
    let localKey = WebCore.atomStringIdentity(attrLocal)
    let lowerKey = WebCore.atomStringIdentity(attrLower)

    if (ff & ((1 << 11) | (1 << 10) | (1 << 16))) != 0 {
        return swiftInvalidateAttributeBeginShadow(
            scopeObj,
            session,
            element,
            cursor: cursor,
            isHTMLElement: isHTMLElement,
            documentIsHTML: documentIsHTML,
            isHTML: isHTML,
            hasShadow: hasShadow,
            attrLocal: attrLocal,
            attrLower: attrLower,
            localKey: localKey,
            lowerKey: lowerKey,
            oldValue: oldValue,
            newValue: newValue,
            &bloomPool
        )
    }

    let (affectsHost, collectedMap): (Bool, ReusableMatchElementMap?) = scopeObj.withInvState { state in
        let hostHit = state.frozenFeatures.attributesAffectingHost.contains(lowerKey)
        guard let primaryRules = state.attributeEntries(lowerKey) else {
            return (hostHit, nil)
        }
        let attributeName = WebCore.QualifiedName(
            WebCore.cssSwiftActiveAtom(0, 0),
            attrLocal,
            WebCore.cssSwiftActiveAtom(0, 2)
        )
        var outMap: ReusableMatchElementMap? = nil
        invCollectAttributeInvalidation(
            entries: primaryRules.span,
            ws: &state.workspace,
            isHTMLElement: isHTMLElement,
            documentIsHTML: documentIsHTML,
            attributeName: attributeName,
            oldValue: oldValue,
            newValue: newValue,
            onlyHost: false,
            into: &outMap
        )
        return (hostHit, outMap)
    }

    let substCode = WebCore.elementSelectorQueryUInt32(element, 25, attrLower)
    if affectsHost || substCode != 0 {
        element.invalidateStyle()
    }

    guard var map = collectedMap, !map.isEmpty else {
        if var unused = collectedMap {
            scopeObj.withInvState { $0.workspace.releaseMatchMap(&unused) }
        }
        return 0
    }
    invRunMatchElementRuleSets(element: element, elementScope: scopeObj, session: session, map: map, bloomPool: &bloomPool)
    return scopeObj.withInvState { $0.workspace.allocateSingleToken(element: element, map: &map) }
}

/// Collects attribute invalidation rule sets whose selectors are affected by the attribute change.
private func invCollectAttributeInvalidation(
    entries: Span<CachedInvalidationEntry>,
    ws: inout InvalidationWorkspace,
    isHTMLElement: Bool,
    documentIsHTML: Bool,
    attributeName: borrowing WebCore.QualifiedName,
    oldValue: borrowing WTF.AtomString,
    newValue: borrowing WTF.AtomString,
    onlyHost: Bool,
    into outMap: inout ReusableMatchElementMap?
) {
    let count = entries.count
    var idx = 0
    while idx < count {
        let entry = entries[idx]
        idx &+= 1
        if onlyHost && entry.matchElement.relation != .Host {
            continue
        }
        guard let selRef = entry.invalidationSelector else {
            continue
        }
        let list = WebCore.CSSSelectorList(selRef.storage)
        let records: Span<WebCore.CSSSelectorRecord> = list.records()
        guard Int(selRef.index) < records.count else {
            continue
        }
        if selectorCheckerAttributeChangeAffects(
            isHTMLElement: isHTMLElement,
            documentIsHTML: documentIsHTML,
            attributeName: attributeName,
            oldValue: oldValue,
            newValue: newValue,
            record: records[Int(selRef.index)],
            storage: selRef.storage
        ) {
            if outMap == nil {
                outMap = ws.acquireMatchMap()
            }
            outMap!.addCached(entry)
        }
    }
}

@inline(never)
private func swiftInvalidateFinishToken(
    _ scopeObj: borrowing SwiftScopeRuleSetsObject,
    _ session: borrowing SwiftInvalidationSession,
    _ token: UInt32,
    _ bloomPool: inout MutableSpan<UInt8>
) {
    guard let popped = scopeObj.withInvState({ $0.workspace.popFinishToken(token) }) else {
        return
    }
    var map = popped.1
    if !map.isEmpty {
        invRunMatchElementRuleSets(element: popped.0, elementScope: scopeObj, session: session, map: map, bloomPool: &bloomPool)
    }
    scopeObj.withInvState { $0.workspace.releaseMatchMap(&map) }
}

@inline(always)
private func invApplyClassEntries(
    _ entries: Span<CachedInvalidationEntry>,
    isAdd: Bool,
    ws: inout InvalidationWorkspace,
    onlyHost: Bool,
    beforeMap: inout ReusableMatchElementMap?,
    afterMap: inout ReusableMatchElementMap?
) {
    let count = entries.count
    var idx = 0
    while idx < count {
        let entry = entries[idx]
        idx &+= 1
        if onlyHost && entry.matchElement.relation != .Host {
            continue
        }
        let rel = entry.matchElement.relation
        let bothPhases =
            rel == .AnySibling || rel == .ParentAnySibling || rel == .AncestorAnySibling
        let isNeg = entry.isNegation
        let runBefore = bothPhases || (!isAdd ? !isNeg : isNeg)
        let runAfter = bothPhases || (isAdd ? !isNeg : isNeg)
        if runBefore {
            if beforeMap == nil { beforeMap = ws.acquireMatchMap() }
            beforeMap!.addCached(entry)
        }
        if runAfter {
            if afterMap == nil { afterMap = ws.acquireMatchMap() }
            afterMap!.addCached(entry)
        }
    }
}

@inline(never)
private func invFinishClassMaps(
    scopeObj: borrowing SwiftScopeRuleSetsObject,
    session: borrowing SwiftInvalidationSession,
    element: borrowing WebCore.Element,
    beforeMap: consuming ReusableMatchElementMap?,
    afterMap: consuming ReusableMatchElementMap?,
    bloomPool: inout MutableSpan<UInt8>
) -> UInt32 {
    var bMapOpt = consume beforeMap
    let aMapOpt = consume afterMap
    if var bMap = bMapOpt {
        bMapOpt = nil
        if !bMap.isEmpty {
            invRunMatchElementRuleSets(element: element, elementScope: scopeObj, session: session, map: bMap, bloomPool: &bloomPool)
        }
        return scopeObj.withInvState { state in
            state.workspace.releaseMatchMap(&bMap)
            guard var aMap = aMapOpt, !aMap.isEmpty else {
                if var unused = aMapOpt {
                    state.workspace.releaseMatchMap(&unused)
                }
                return 0
            }
            return state.workspace.allocateSingleToken(element: element, map: &aMap)
        }
    }
    guard var aMap = aMapOpt, !aMap.isEmpty else {
        if var unused = aMapOpt {
            scopeObj.withInvState { $0.workspace.releaseMatchMap(&unused) }
        }
        return 0
    }
    return scopeObj.withInvState { $0.workspace.allocateSingleToken(element: element, map: &aMap) }
}

@inline(never)
private func swiftInvalidateClassBeginShadow(
    _ scopeObj: borrowing SwiftScopeRuleSetsObject,
    _ session: borrowing SwiftInvalidationSession,
    _ element: borrowing WebCore.Element,
    cursor: WebCore.ElementCursor,
    hasShadow: Bool,
    diffInline: InlineArray<32, ClassDiffItem>,
    diffCount: Int,
    _ bloomPool: inout MutableSpan<UInt8>
) -> UInt32 {
    var shouldInvalidateCurrent = false
    var mayAffectStyleInShadowTree = false
    let scopes = invCollectFeatureScopes(element, cursor, elementScope: scopeObj, session)
    let primary = scopes.primary
    do {
        let primaryMayAffect = scopes.primaryMayAffectShadow
        var cIdx = 0
        while cIdx < diffCount {
            let key = diffInline[cIdx].key
            cIdx &+= 1
            if primaryMayAffect && primary.classRules[key] != nil {
                mayAffectStyleInShadowTree = true
            }
            if primary.classesAffectingHost.contains(key) {
                shouldInvalidateCurrent = true
            }
        }
    }
    var sIdx = 0
    while sIdx < scopes.extraCount {
        let features = scopes.extra(at: sIdx)
        sIdx &+= 1
        var cIdx = 0
        while cIdx < diffCount {
            let key = diffInline[cIdx].key
            cIdx &+= 1
            if features.classesAffectingHost.contains(key) {
                shouldInvalidateCurrent = true
            }
        }
    }

    if mayAffectStyleInShadowTree {
        element.invalidateStyleForSubtree()
    }
    if shouldInvalidateCurrent {
        element.invalidateStyle()
    }

    let hasLocalClasses = !primary.classRules.isEmpty
    let shadowScope = hasShadow ? invShadowScopeRuleSetsObjectForHost(element, session) : nil
    let hasShadowClasses = shadowScope.map { !$0.ensureFrozenFeatures().classRules.isEmpty } ?? false
    if !hasLocalClasses && !hasShadowClasses {
        return 0
    }

    var beforeMap: ReusableMatchElementMap? = nil
    var afterMap: ReusableMatchElementMap? = nil
    if hasLocalClasses {
        scopeObj.withInvState { state in
            var cIdx = 0
            while cIdx < diffCount {
                let change = diffInline[cIdx]
                cIdx &+= 1
                if let entries = state.classEntries(change.key) {
                    invApplyClassEntries(
                        entries.span,
                        isAdd: change.isAdd,
                        ws: &state.workspace,
                        onlyHost: false,
                        beforeMap: &beforeMap,
                        afterMap: &afterMap
                    )
                }
            }
        }
    }
    if hasShadowClasses, let shadowScope {
        var cIdx = 0
        while cIdx < diffCount {
            let change = diffInline[cIdx]
            cIdx &+= 1
            if let entries = shadowScope.classInvalidationEntries(change.key) {
                scopeObj.withInvState { state in
                    invApplyClassEntries(
                        entries.span,
                        isAdd: change.isAdd,
                        ws: &state.workspace,
                        onlyHost: true,
                        beforeMap: &beforeMap,
                        afterMap: &afterMap
                    )
                }
            }
        }
    }
    return invFinishClassMaps(
        scopeObj: scopeObj,
        session: session,
        element: element,
        beforeMap: beforeMap,
        afterMap: afterMap,
        bloomPool: &bloomPool
    )
}

@inline(never)
private func swiftInvalidateClassBeginOverflow(
    _ scopeObj: borrowing SwiftScopeRuleSetsObject,
    _ session: borrowing SwiftInvalidationSession,
    _ element: borrowing WebCore.Element,
    cursor: WebCore.ElementCursor,
    hasShadow: Bool,
    oldInline: borrowing InlineArray<16, WebCore.CSSSelectorMutableUInt64Span.Element>,
    oldTotal: Int,
    newInline: borrowing InlineArray<16, WebCore.CSSSelectorMutableUInt64Span.Element>,
    newTotal: Int,
    _ bloomPool: inout MutableSpan<UInt8>
) -> UInt32 {
    var scratch = scopeObj.withInvState { $0.workspace.acquireClassScratch() }
    if scratch.oldIds.capacity < oldTotal {
        scratch.oldIds.reserveCapacity(oldTotal)
    }
    let oldInlineLimit = oldTotal < 16 ? oldTotal : 16
    var oCopy = 0
    while oCopy < oldInlineLimit {
        scratch.oldIds.append(UInt64(oldInline[oCopy]))
        oCopy &+= 1
    }
    var oIdx: UInt32 = 16
    while Int(oIdx) < oldTotal {
        let atom = WebCore.cssSwiftActiveAtom(1, oIdx)
        if atom.isNull() { break }
        scratch.oldIds.append(WebCore.atomStringIdentity(atom))
        oIdx &+= 1
    }
    if scratch.newIds.capacity < newTotal {
        scratch.newIds.reserveCapacity(newTotal)
    }
    let newInlineLimit = newTotal < 16 ? newTotal : 16
    var nCopy = 0
    while nCopy < newInlineLimit {
        scratch.newIds.append(UInt64(newInline[nCopy]))
        nCopy &+= 1
    }
    var nIdx2: UInt32 = 16
    while Int(nIdx2) < newTotal {
        let atom = WebCore.cssSwiftActiveAtom(2, nIdx2)
        if atom.isNull() { break }
        scratch.newIds.append(WebCore.atomStringIdentity(atom))
        nIdx2 &+= 1
    }
    let oCount = scratch.oldIds.count
    let nCount = scratch.newIds.count
    if scratch.changes.capacity < oCount + nCount {
        scratch.changes.reserveCapacity(oCount + nCount)
    }
    if scratch.matchedOld.capacity < oCount {
        scratch.matchedOld.reserveCapacity(oCount)
    }
    var k = 0
    while k < oCount {
        scratch.matchedOld.append(false)
        k &+= 1
    }
    var ni = 0
    while ni < nCount {
        let newId = scratch.newIds[ni]
        ni &+= 1
        var found = false
        var i = 0
        while i < oCount {
            if newId == scratch.oldIds[i] {
                scratch.matchedOld[i] = true
                found = true
            }
            i &+= 1
        }
        if !found {
            scratch.changes.append(ClassDiffItem(key: newId, isAdd: true))
        }
    }
    var i = 0
    while i < oCount {
        if !scratch.matchedOld[i] {
            scratch.changes.append(ClassDiffItem(key: scratch.oldIds[i], isAdd: false))
        }
        i &+= 1
    }
    if scratch.changes.isEmpty {
        scopeObj.withInvState { $0.workspace.releaseClassScratch(&scratch) }
        return 0
    }
    var shouldInvalidateCurrent = false
    var mayAffectStyleInShadowTree = false
    let diffCount = scratch.changes.count
    let scopes = invCollectFeatureScopes(element, cursor, elementScope: scopeObj, session)
    do {
        let primary = scopes.primary
        let primaryMayAffect = scopes.primaryMayAffectShadow
        var cIdx = 0
        while cIdx < diffCount {
            let key = scratch.changes[cIdx].key
            cIdx &+= 1
            if primaryMayAffect && primary.classRules[key] != nil {
                mayAffectStyleInShadowTree = true
            }
            if primary.classesAffectingHost.contains(key) {
                shouldInvalidateCurrent = true
            }
        }
    }
    var sIdx = 0
    while sIdx < scopes.extraCount {
        let features = scopes.extra(at: sIdx)
        sIdx &+= 1
        var cIdx = 0
        while cIdx < diffCount {
            let key = scratch.changes[cIdx].key
            cIdx &+= 1
            if features.classesAffectingHost.contains(key) {
                shouldInvalidateCurrent = true
            }
        }
    }
    if mayAffectStyleInShadowTree {
        element.invalidateStyleForSubtree()
    }
    if shouldInvalidateCurrent {
        element.invalidateStyle()
    }
    var beforeMap: ReusableMatchElementMap? = nil
    var afterMap: ReusableMatchElementMap? = nil
    scopeObj.withInvState { state in
        var cIdx = 0
        while cIdx < diffCount {
            let change = scratch.changes[cIdx]
            cIdx &+= 1
            if let entries = state.classEntries(change.key) {
                invApplyClassEntries(
                    entries.span,
                    isAdd: change.isAdd,
                    ws: &state.workspace,
                    onlyHost: false,
                    beforeMap: &beforeMap,
                    afterMap: &afterMap
                )
            }
        }
    }
    if hasShadow, let shadowScope = invShadowScopeRuleSetsObjectForHost(element, session) {
        var cIdx = 0
        while cIdx < diffCount {
            let change = scratch.changes[cIdx]
            cIdx &+= 1
            if let entries = shadowScope.classInvalidationEntries(change.key) {
                scopeObj.withInvState { state in
                    invApplyClassEntries(
                        entries.span,
                        isAdd: change.isAdd,
                        ws: &state.workspace,
                        onlyHost: true,
                        beforeMap: &beforeMap,
                        afterMap: &afterMap
                    )
                }
            }
        }
    }
    scopeObj.withInvState { $0.workspace.releaseClassScratch(&scratch) }
    return invFinishClassMaps(
        scopeObj: scopeObj,
        session: session,
        element: element,
        beforeMap: beforeMap,
        afterMap: afterMap,
        bloomPool: &bloomPool
    )
}

@inline(never)
private func swiftInvalidateClassBegin(
    _ scopeObj: borrowing SwiftScopeRuleSetsObject,
    _ session: borrowing SwiftInvalidationSession,
    _ element: borrowing WebCore.Element,
    _ bloomPool: inout MutableSpan<UInt8>
) -> UInt32 {
    var oldInline = InlineArray<16, WebCore.CSSSelectorMutableUInt64Span.Element>(repeating: 0)
    var oldSpan = oldInline.mutableSpan
    let oldTotal = Int(WebCore.cssSwiftFillActiveClassKeys(1, &oldSpan))

    var newInline = InlineArray<16, WebCore.CSSSelectorMutableUInt64Span.Element>(repeating: 0)
    var newSpan = newInline.mutableSpan
    let newTotal = Int(WebCore.cssSwiftFillActiveClassKeys(2, &newSpan))

    let cursor = WebCore.makeElementCursor(element)
    let ff = cursor.fastFlags()
    let hasShadow = (ff & (1 << 11)) != 0

    if oldTotal > 16 || newTotal > 16 {
        return swiftInvalidateClassBeginOverflow(
            scopeObj,
            session,
            element,
            cursor: cursor,
            hasShadow: hasShadow,
            oldInline: oldInline,
            oldTotal: oldTotal,
            newInline: newInline,
            newTotal: newTotal,
            &bloomPool
        )
    }

    let oldCount = oldTotal
    let newCount = newTotal
    var diffInline = InlineArray<32, ClassDiffItem>(repeating: ClassDiffItem(key: 0, isAdd: false))
    var diffCount = 0
    if oldCount == 0 {
        var k = 0
        while k < newCount {
            diffInline[diffCount] = ClassDiffItem(key: UInt64(newInline[k]), isAdd: true)
            diffCount &+= 1
            k &+= 1
        }
    } else if newCount == 0 {
        var k = 0
        while k < oldCount {
            diffInline[diffCount] = ClassDiffItem(key: UInt64(oldInline[k]), isAdd: false)
            diffCount &+= 1
            k &+= 1
        }
    } else {
        var matchedMask: UInt16 = 0
        var nIdx = 0
        while nIdx < newCount {
            let newId = UInt64(newInline[nIdx])
            nIdx &+= 1
            var found = false
            var i = 0
            while i < oldCount {
                if newId == UInt64(oldInline[i]) {
                    matchedMask |= (UInt16(1) << UInt16(truncatingIfNeeded: i))
                    found = true
                }
                i &+= 1
            }
            if !found {
                diffInline[diffCount] = ClassDiffItem(key: newId, isAdd: true)
                diffCount &+= 1
            }
        }
        var i = 0
        while i < oldCount {
            if (matchedMask & (UInt16(1) << UInt16(truncatingIfNeeded: i))) == 0 {
                diffInline[diffCount] = ClassDiffItem(key: UInt64(oldInline[i]), isAdd: false)
                diffCount &+= 1
            }
            i &+= 1
        }
    }

    if diffCount == 0 {
        return 0
    }

    if (ff & ((1 << 11) | (1 << 10) | (1 << 16))) != 0 {
        return swiftInvalidateClassBeginShadow(
            scopeObj,
            session,
            element,
            cursor: cursor,
            hasShadow: hasShadow,
            diffInline: diffInline,
            diffCount: diffCount,
            &bloomPool
        )
    }

    let (shouldInvalidateCurrent, fastToken, beforeMap, afterMap): (
        Bool, UInt32, ReusableMatchElementMap?, ReusableMatchElementMap?
    ) = scopeObj.withInvState { state in
        var hostHit = false
        var cIdx = 0
        while cIdx < diffCount {
            if state.frozenFeatures.classesAffectingHost.contains(diffInline[cIdx].key) {
                hostHit = true
                break
            }
            cIdx &+= 1
        }
        if state.frozenFeatures.classRules.isEmpty {
            return (hostHit, 0, nil, nil)
        }
        var bMap: ReusableMatchElementMap? = nil
        var aMap: ReusableMatchElementMap? = nil
        cIdx = 0
        while cIdx < diffCount {
            let change = diffInline[cIdx]
            cIdx &+= 1
            if let entries = state.classEntries(change.key) {
                invApplyClassEntries(
                    entries.span,
                    isAdd: change.isAdd,
                    ws: &state.workspace,
                    onlyHost: false,
                    beforeMap: &bMap,
                    afterMap: &aMap
                )
            }
        }
        if bMap == nil {
            if var after = aMap, !after.isEmpty {
                let tok = state.workspace.allocateSingleToken(element: element, map: &after)
                return (hostHit, tok, nil, nil)
            }
            if var unused = aMap {
                state.workspace.releaseMatchMap(&unused)
            }
            return (hostHit, 0, nil, nil)
        }
        return (hostHit, 0, bMap, aMap)
    }

    if shouldInvalidateCurrent {
        element.invalidateStyle()
    }
    if beforeMap == nil {
        return fastToken
    }
    return invFinishClassMaps(
        scopeObj: scopeObj,
        session: session,
        element: element,
        beforeMap: beforeMap,
        afterMap: afterMap,
        bloomPool: &bloomPool
    )
}

@inline(never)
private func swiftInvalidateIdStep(
    _ scopeObj: borrowing SwiftScopeRuleSetsObject,
    _ session: borrowing SwiftInvalidationSession,
    _ element: borrowing WebCore.Element,
    _ existingToken: UInt32,
    _ isAfter: Bool,
    _ bloomPool: inout MutableSpan<UInt8>
) -> UInt32 {
    let changedId = WebCore.cssSwiftActiveAtom(0, 0)
    var map = scopeObj.withInvState { state in
        existingToken != 0
            ? state.workspace.takeSingleMap(existingToken, removeSlot: isAfter)
            : state.workspace.acquireMatchMap()
    }

    if !changedId.isEmpty() {
        let cursor = WebCore.makeElementCursor(element)
        let idKey = WebCore.atomStringIdentity(changedId)
        var mayAffectStyle = false
        var mayAffectStyleInShadowTree = false

        let scopes = invCollectFeatureScopes(element, cursor, elementScope: scopeObj, session)
        if scopes.primary.idsInRules.contains(idKey) {
            mayAffectStyle = true
            if scopes.primaryMayAffectShadow {
                mayAffectStyleInShadowTree = true
            }
        }
        var sIdx = 0
        while sIdx < scopes.extraCount {
            let features = scopes.extra(at: sIdx)
            sIdx &+= 1
            if features.idsInRules.contains(idKey) {
                mayAffectStyle = true
            }
        }

        if mayAffectStyle {
            if mayAffectStyleInShadowTree {
                element.invalidateStyleForSubtree()
            } else {
                element.invalidateStyle()
                invCollectIdInvalidation(from: scopeObj, element: element, idKey: idKey, onlyHost: false, into: &map)
                if (cursor.fastFlags() & (1 << 11)) != 0,
                    let shadowScope = invShadowScopeRuleSetsObjectForHost(element, session)
                {
                    invCollectIdInvalidation(
                        from: shadowScope,
                        element: element,
                        idKey: idKey,
                        onlyHost: true,
                        into: &map
                    )
                }
            }
        }
    }

    if !map.isEmpty {
        invRunMatchElementRuleSets(element: element, elementScope: scopeObj, session: session, map: map, bloomPool: &bloomPool)
    }
    if isAfter || map.isEmpty {
        scopeObj.withInvState { state in
            if !isAfter && existingToken != 0 {
                state.workspace.freeToken(existingToken)
            }
            state.workspace.releaseMatchMap(&map)
        }
        return 0
    }
    return scopeObj.withInvState {
        $0.workspace.storeOrAllocateSingleToken(existingToken, element: element, map: &map)
    }
}

private func invCollectIdInvalidation(
    from scopeTarget: borrowing SwiftScopeRuleSetsObject,
    element: borrowing WebCore.Element,
    idKey: UInt64,
    onlyHost: Bool,
    into outMap: inout ReusableMatchElementMap
) {
    if scopeTarget.ensureFrozenFeatures().idsMatchingAncestorsInRules.contains(idKey) {
        element.invalidateStyleForSubtree()
    } else {
        element.invalidateStyle()
    }
    if let entries = scopeTarget.idInvalidationEntries(idKey) {
        let span = entries.span
        var i = 0
        let count = span.count
        while i < count {
            let entry = span[i]
            i &+= 1
            if onlyHost && entry.matchElement.relation != .Host {
                continue
            }
            outMap.addCached(entry)
        }
    }
}

private func invCollectPseudoInvalidation(
    from scopeTarget: borrowing SwiftScopeRuleSetsObject,
    key: SwiftPseudoClassInvalidationKey,
    isUniversalKey: Bool,
    valueRaw: UInt8,
    scopeRaw: UInt8,
    onlyHost: Bool,
    beforeMap: inout ReusableMatchElementMap,
    afterMap: inout ReusableMatchElementMap
) {
    guard let invalidationRuleSets = scopeTarget.pseudoClassInvalidationRuleSets(key) else {
        return
    }
    for invRS in invalidationRuleSets {
        if onlyHost && invRS.matchElement.relation != .Host {
            continue
        }
        let invalidatesAllDescendants = invRS.matchElement.relation == .Ancestor && isUniversalKey
        let shouldRun: Bool
        switch scopeRaw {
        case 1:
            shouldRun = !invalidatesAllDescendants
        case 2:
            shouldRun = invalidatesAllDescendants
        default:
            shouldRun = true
        }
        if !shouldRun {
            continue
        }
        if valueRaw == 2 {
            beforeMap.add(invRS)
            afterMap.add(invRS)
            continue
        }
        let valueIsTrue = valueRaw == 1
        let runBefore = (invRS.isNegation == .Yes) ? valueIsTrue : !valueIsTrue
        if runBefore {
            beforeMap.add(invRS)
        } else {
            afterMap.add(invRS)
        }
    }
}

@inline(never)
private func swiftInvalidatePseudoClassStep(
    _ scopeObj: borrowing SwiftScopeRuleSetsObject,
    _ session: borrowing SwiftInvalidationSession,
    _ element: borrowing WebCore.Element,
    _ pseudoClass: UInt8,
    _ valueRaw: UInt8,
    _ scopeRaw: UInt8,
    _ existingToken: UInt32
) -> UInt32 {
    var (beforeMap, afterMap) = scopeObj.withInvState { state in
        existingToken != 0
            ? state.workspace.takePseudoMaps(existingToken)
            : (state.workspace.acquireMatchMap(), state.workspace.acquireMatchMap())
    }

    let cursor = WebCore.makeElementCursor(element)
    let hasShadow = (cursor.fastFlags() & (1 << 11)) != 0
    var shouldInvalidateCurrent = false
    var mayAffectStyleInShadowTree = false

    let scopes = invCollectFeatureScopes(element, cursor, elementScope: scopeObj, session)
    if scopes.primaryMayAffectShadow && scopes.primary.pseudoClassesBits.contains(pseudoClass) {
        mayAffectStyleInShadowTree = true
    }
    if hasShadow && scopes.primary.pseudoClassesAffectingHostBits.contains(pseudoClass) {
        shouldInvalidateCurrent = true
    }
    var sIdx = 0
    while sIdx < scopes.extraCount {
        let features = scopes.extra(at: sIdx)
        sIdx &+= 1
        if hasShadow && features.pseudoClassesAffectingHostBits.contains(pseudoClass) {
            shouldInvalidateCurrent = true
        }
    }

    if mayAffectStyleInShadowTree {
        element.invalidateStyleForSubtree()
    }
    if shouldInvalidateCurrent {
        element.invalidateStyle()
    }

    let shadowScope = hasShadow ? invShadowScopeRuleSetsObjectForHost(element, session) : nil
    let hasLocalPseudo = !scopes.primary.pseudoClassRules.isEmpty
    let hasShadowPseudo =
        shadowScope.map { !$0.ensureFrozenFeatures().pseudoClassRules.isEmpty } ?? false

    if hasLocalPseudo || hasShadowPseudo {
        let keys = invCollectPseudoClassInvalidationKeys(
            pseudoClass: pseudoClass,
            cursor: cursor,
            element: element
        )
        var kIdx = 0
        while kIdx < keys.count {
            let key = keys.at(kIdx)
            kIdx &+= 1
            let isUniversalKey = ruleFeatureIsUniversalInvalidation(key)
            if hasLocalPseudo {
                invCollectPseudoInvalidation(
                    from: scopeObj,
                    key: key,
                    isUniversalKey: isUniversalKey,
                    valueRaw: valueRaw,
                    scopeRaw: scopeRaw,
                    onlyHost: false,
                    beforeMap: &beforeMap,
                    afterMap: &afterMap
                )
            }
            if hasShadowPseudo, let shadowScope {
                invCollectPseudoInvalidation(
                    from: shadowScope,
                    key: key,
                    isUniversalKey: isUniversalKey,
                    valueRaw: valueRaw,
                    scopeRaw: scopeRaw,
                    onlyHost: true,
                    beforeMap: &beforeMap,
                    afterMap: &afterMap
                )
            }
        }
    }

    if beforeMap.isEmpty && afterMap.isEmpty {
        scopeObj.withInvState { state in
            if existingToken != 0 {
                state.workspace.freeToken(existingToken)
            }
            state.workspace.releaseMatchMap(&beforeMap)
            state.workspace.releaseMatchMap(&afterMap)
        }
        return 0
    }
    return scopeObj.withInvState {
        $0.workspace.storeOrAllocatePseudoToken(
            existingToken,
            element: element,
            before: &beforeMap,
            after: &afterMap
        )
    }
}

@inline(never)
private func swiftInvalidatePseudoClassBefore(
    _ scopeObj: borrowing SwiftScopeRuleSetsObject,
    _ session: borrowing SwiftInvalidationSession,
    _ token: UInt32,
    _ bloomPool: inout MutableSpan<UInt8>
) {
    guard let stepped = scopeObj.withInvState({ $0.workspace.stepPseudoBefore(token) }) else {
        return
    }
    var beforeMap = stepped.1
    if !beforeMap.isEmpty {
        invRunMatchElementRuleSets(element: stepped.0, elementScope: scopeObj, session: session, map: beforeMap, bloomPool: &bloomPool)
    }
    scopeObj.withInvState { $0.workspace.releaseMatchMap(&beforeMap) }
}

private enum InvChangedElementRelation {
    case selfOrDescendant
    case sibling
    case firstOrLastChild
}

private struct MatchedRuleSetTracker {
    var inline = InlineArray<8, ObjectIdentifier?>(repeating: nil)
    var inlineCount: Int = 0
    var overflow: Set<ObjectIdentifier> = []

    @inline(always)
    func contains(_ id: ObjectIdentifier) -> Bool {
        var i = 0
        while i < inlineCount {
            if inline[i] == id {
                return true
            }
            i &+= 1
        }
        return inlineCount >= 8 && overflow.contains(id)
    }

    @inline(always)
    mutating func insert(_ id: ObjectIdentifier) {
        if contains(id) {
            return
        }
        if inlineCount < 8 {
            inline[inlineCount] = id
            inlineCount &+= 1
        } else {
            overflow.insert(id)
        }
    }
}

private func invIsSiblingHasRelation(_ matchElement: SwiftMatchElement) -> Bool {
    guard let hr = matchElement.hasRelation else {
        return false
    }
    switch hr {
    case .DirectSibling, .IndirectSibling, .SiblingChild, .SiblingDescendant:
        return true
    default:
        return false
    }
}

private func invChildChangeInvalidateForElement(
    changedCursor: WebCore.ElementCursor,
    parentCursor: WebCore.ElementCursor,
    scopeObj: borrowing SwiftScopeRuleSetsObject,
    session: borrowing SwiftInvalidationSession,
    prevCursor: WebCore.ElementCursor,
    nextCursor: WebCore.ElementCursor,
    matchingHasSelectors: inout MatchedRuleSetTracker,
    relation: InvChangedElementRelation,
    bloomPool: inout MutableSpan<UInt8>
) {
    guard let changedElement = changedCursor.targetElement() else {
        return
    }
    var matchElementRuleSets: ReusableMatchElementMap? = nil
    let isChild = changedCursor.parentElement() == parentCursor
    let pseudoHas = WebCore.CSSSelectorPseudoClass.Has.rawValue

    let keys = invCollectPseudoClassInvalidationKeys(
        pseudoClass: pseudoHas,
        cursor: changedCursor,
        element: changedElement
    )
    var kIdx = 0
    while kIdx < keys.count {
        let key = keys.at(kIdx)
        kIdx &+= 1
        guard let invalidationRuleSets = scopeObj.hasPseudoClassInvalidationRuleSets(key) else {
            continue
        }
        for invRS in invalidationRuleSets {
            if let hr = invRS.matchElement.hasRelation {
                switch hr {
                case .Child, .DirectSibling, .IndirectSibling:
                    if !isChild {
                        continue
                    }
                default:
                    break
                }
            }
            if relation == .sibling && !invRS.hasArgumentProperties.contains(.orderSensitive) {
                continue
            }
            guard let selRef = invRS.invalidationSelector else {
                continue
            }
            let ruleSetIdentity = ObjectIdentifier(invRS.ruleSet)
            let isNegated = invRS.isNegation == WebCore.Style.IsNegation.Yes
            let canProbeNeighbor: Bool
            if !isChild || isNegated || invIsSiblingHasRelation(invRS.matchElement) {
                canProbeNeighbor = false
            } else {
                switch relation {
                case .selfOrDescendant:
                    canProbeNeighbor = prevCursor == changedCursor.previousElementSibling()
                case .sibling:
                    canProbeNeighbor =
                        invRS.hasArgumentProperties.contains(.structuralSibling) && nextCursor.isNull()
                case .firstOrLastChild:
                    canProbeNeighbor = false
                }
            }

            if canProbeNeighbor {
                let neighborCursor: WebCore.ElementCursor =
                    relation == .sibling
                    ? changedCursor
                    : (!prevCursor.isNull() ? prevCursor : nextCursor)
                if !neighborCursor.isNull(),
                    invMatchHasInvalidationSelector(
                        selRef,
                        scope: invRS.scopeSelector,
                        cursor: neighborCursor
                    )
                {
                    matchingHasSelectors.insert(ruleSetIdentity)
                    continue
                }
            }

            if matchingHasSelectors.contains(ruleSetIdentity) {
                continue
            }

            if invMatchHasInvalidationSelector(
                selRef,
                scope: invRS.scopeSelector,
                cursor: changedCursor
            ) {
                matchingHasSelectors.insert(ruleSetIdentity)
                if matchElementRuleSets == nil {
                    matchElementRuleSets = scopeObj.withInvState { $0.workspace.acquireMatchMap() }
                }
                matchElementRuleSets!.add(invRS, respectNegation: true)
            }
        }
    }

    if var map = matchElementRuleSets {
        if !map.isEmpty {
            invRunMatchElementRuleSets(
                element: changedElement,
                elementScope: scopeObj,
                session: session,
                map: map,
                bloomPool: &bloomPool
            )
        }
        scopeObj.withInvState { $0.workspace.releaseMatchMap(&map) }
    }
}

private func invVisitChildHasInclusive(
    _ rootCursor: WebCore.ElementCursor,
    parentCursor: WebCore.ElementCursor,
    scopeObj: borrowing SwiftScopeRuleSetsObject,
    session: borrowing SwiftInvalidationSession,
    prevCursor: WebCore.ElementCursor,
    nextCursor: WebCore.ElementCursor,
    needsDescendants: Bool,
    matchingHasSelectors: inout MatchedRuleSetTracker,
    bloomPool: inout MutableSpan<UInt8>
) {
    if rootCursor.isNull() { return }
    invChildChangeInvalidateForElement(
        changedCursor: rootCursor,
        parentCursor: parentCursor,
        scopeObj: scopeObj,
        session: session,
        prevCursor: prevCursor,
        nextCursor: nextCursor,
        matchingHasSelectors: &matchingHasSelectors,
        relation: .selfOrDescendant,
        bloomPool: &bloomPool
    )
    if !needsDescendants {
        return
    }
    var cur = rootCursor.firstElementChild()
    while !cur.isNull() {
        invChildChangeInvalidateForElement(
            changedCursor: cur,
            parentCursor: parentCursor,
            scopeObj: scopeObj,
            session: session,
            prevCursor: prevCursor,
            nextCursor: nextCursor,
            matchingHasSelectors: &matchingHasSelectors,
            relation: .selfOrDescendant,
            bloomPool: &bloomPool
        )
        cur = cur.step(rootCursor, 4)
    }
}

/// Runs `:has()` child-change invalidation before (`isAfter == false`) or after (`isAfter == true`) DOM mutation.
///
/// `flags`: bit 0 = `isInsertion`, bit 1 = `isAllChildrenReplaced`, bit 2 = `isAfter`,
/// bit 4 = positional/sibling mode (bit 5 = `afterFinishedParsing`, bit 6 = `isElementRemoval`).
///
/// C++ owner: `s_invBloomPools[poolIdx]` in static `.bss` storage acquired exclusively by `ScopedInvalidationSession`
/// for the duration of this synchronous call (`16384` bytes = 4 disjoint 4096-byte Bloom tables at `slotId * 4096`, or
/// `0` bytes on deep recursion fallback). Single-threaded on the main thread; nested `ScopedInvalidationSession`s
/// acquire distinct `poolIdx`s and nested shadow invalidations within a session acquire distinct `slotId`s (`0..3`)
/// via `session.bloomSlotMask`. `UInt8` has no invalid bit patterns.
/// FIXME: (rdar://186723514) Receive MutableSpan directly once C++ interop supports safe span parameters.
@_expose(Cxx)
func swiftChildChangeInvalidateForHas(
    _ session: borrowing SwiftInvalidationSession,
    _ parentElement: WebCore.Element?,
    _ prevSibling: borrowing WebCore.Element?,
    _ nextSibling: borrowing WebCore.Element?,
    _ siblingChanged: WebCore.Element?,
    _ flags: UInt8,
    _ bloomPool: WebCore.CSSSelectorMutableUInt8Span
) {
    defer { session.resetForReuse() }
    if (flags & 0x10) != 0 {
        if (flags & 0x20) != 0 {
            if let parentElement {
                swiftChildChangeInvalidateAfterFinishedParsing(parentElement)
            }
        } else {
            swiftChildChangeInvalidateSiblings(parentElement, prevSibling, nextSibling, (flags & 0x40) != 0)
        }
        return
    }
    let addedElements = session.insertedElements
    session.insertedElements.removeAll(keepingCapacity: true)

    guard let parentElement, let scopeObj = invScopeRuleSetsObjectForElement(parentElement, session) else {
        return
    }
    let features = scopeObj.ensureFrozenFeatures()
    if features.hasPseudoClassRules.isEmpty {
        return
    }

    let parentCursor = WebCore.makeElementCursor(parentElement)
    let prevCursor = prevSibling.map { WebCore.makeElementCursor($0) } ?? WebCore.ElementCursor()
    let nextCursor = nextSibling.map { WebCore.makeElementCursor($0) } ?? WebCore.ElementCursor()
    let isInsertion = (flags & 1) != 0
    let isAllChildrenReplaced = (flags & 2) != 0
    let isAfter = (flags & 4) != 0
    let needsDescendants = features.usesHasPseudoClass
    var matchingHasSelectors = MatchedRuleSetTracker()
    var bloomPoolSpan = unsafe MutableSpan(_unsafeCxxSpan: bloomPool)

    if !isAfter {
        if !isInsertion || isAllChildrenReplaced {
            var cur = !prevCursor.isNull() ? prevCursor.nextElementSibling() : parentCursor.firstElementChild()
            while !cur.isNull() && !(cur == nextCursor) {
                invVisitChildHasInclusive(
                    cur,
                    parentCursor: parentCursor,
                    scopeObj: scopeObj,
                    session: session,
                    prevCursor: prevCursor,
                    nextCursor: nextCursor,
                    needsDescendants: needsDescendants,
                    matchingHasSelectors: &matchingHasSelectors,
                    bloomPool: &bloomPoolSpan
                )
                cur = cur.nextElementSibling()
            }
        }
    } else if isInsertion {
        if let siblingChanged {
            invVisitChildHasInclusive(
                WebCore.makeElementCursor(siblingChanged),
                parentCursor: parentCursor,
                scopeObj: scopeObj,
                session: session,
                prevCursor: prevCursor,
                nextCursor: nextCursor,
                needsDescendants: needsDescendants,
                matchingHasSelectors: &matchingHasSelectors,
                bloomPool: &bloomPoolSpan
            )
        } else {
            for el in addedElements {
                invVisitChildHasInclusive(
                    WebCore.makeElementCursor(el),
                    parentCursor: parentCursor,
                    scopeObj: scopeObj,
                    session: session,
                    prevCursor: prevCursor,
                    nextCursor: nextCursor,
                    needsDescendants: needsDescendants,
                    matchingHasSelectors: &matchingHasSelectors,
                    bloomPool: &bloomPoolSpan
                )
            }
        }
    }

    let affectedBack = parentElement.affectedByHasWithBackwardSiblingRelationship()
    let affectedFwd = parentElement.affectedByHasWithForwardSiblingRelationship()
    let affectedAdj = parentElement.affectedByHasWithAdjacentSiblingRelationship()

    if affectedBack || affectedAdj {
        var sib = prevCursor
        while !sib.isNull() {
            invChildChangeInvalidateForElement(
                changedCursor: sib,
                parentCursor: parentCursor,
                scopeObj: scopeObj,
                session: session,
                prevCursor: prevCursor,
                nextCursor: nextCursor,
                matchingHasSelectors: &matchingHasSelectors,
                relation: .sibling,
                bloomPool: &bloomPoolSpan
            )
            if !affectedBack {
                break
            }
            sib = sib.previousElementSibling()
        }
    }

    if affectedFwd || affectedAdj {
        var sib = nextCursor
        while !sib.isNull() {
            invChildChangeInvalidateForElement(
                changedCursor: sib,
                parentCursor: parentCursor,
                scopeObj: scopeObj,
                session: session,
                prevCursor: prevCursor,
                nextCursor: nextCursor,
                matchingHasSelectors: &matchingHasSelectors,
                relation: .sibling,
                bloomPool: &bloomPoolSpan
            )
            if !affectedFwd {
                break
            }
            sib = sib.nextElementSibling()
        }
    }

    let checkEndpointsNow = !isAfter ? isInsertion : !isInsertion
    if checkEndpointsNow {
        if !nextCursor.isNull(),
            parentElement.childrenAffectedByFirstChildRules(),
            nextCursor.previousElementSibling().isNull()
        {
            invChildChangeInvalidateForElement(
                changedCursor: nextCursor,
                parentCursor: parentCursor,
                scopeObj: scopeObj,
                session: session,
                prevCursor: prevCursor,
                nextCursor: nextCursor,
                matchingHasSelectors: &matchingHasSelectors,
                relation: .firstOrLastChild,
                bloomPool: &bloomPoolSpan
            )
        }
        if !prevCursor.isNull(),
            parentElement.childrenAffectedByLastChildRules(),
            prevCursor.nextElementSibling().isNull()
        {
            invChildChangeInvalidateForElement(
                changedCursor: prevCursor,
                parentCursor: parentCursor,
                scopeObj: scopeObj,
                session: session,
                prevCursor: prevCursor,
                nextCursor: nextCursor,
                matchingHasSelectors: &matchingHasSelectors,
                relation: .firstOrLastChild,
                bloomPool: &bloomPoolSpan
            )
        }
    }
}

private func invInvalidateForBackwardPositionalRules(
    parent: WebCore.Element,
    elementBeforeChange: WebCore.Element?
) {
    let childrenAffected = parent.childrenAffectedByBackwardPositionalRules()
    let descendantsAffected = parent.descendantsAffectedByBackwardPositionalRules()
    if !childrenAffected && !descendantsAffected {
        return
    }
    var sibOpt = elementBeforeChange
    while let sib = sibOpt {
        if childrenAffected {
            sib.invalidateStyle()
        }
        if descendantsAffected {
            var childOpt = WebCore.elementFirstChild(sib)
            while let child = childOpt {
                child.invalidateStyleForSubtree()
                childOpt = WebCore.elementNextSibling(child)
            }
        }
        sibOpt = WebCore.elementPreviousSibling(sib)
    }
}

/// Invalidates `:last-child` and `:nth-last-child` states after the HTML/XML parser finishes a parent's children.
private func swiftChildChangeInvalidateAfterFinishedParsing(_ parent: WebCore.Element) {
    guard let lastChild = invElementLastChild(parent) else {
        return
    }
    if parent.childrenAffectedByLastChildRules() {
        if (invElementFlags(lastChild) & invElemFlagLastChildState) == 0 {
            lastChild.invalidateStyleForSubtree()
        }
    }
    invInvalidateForBackwardPositionalRules(parent: parent, elementBeforeChange: lastChild)
}

/// Invalidates `:first-child`, `:last-child`, sibling combinators, and positional rules after a DOM child mutation.
private func swiftChildChangeInvalidateSiblings(
    _ parentElement: WebCore.Element?,
    _ elementBeforeChange: WebCore.Element?,
    _ elementAfterChange: WebCore.Element?,
    _ isElementRemoval: Bool
) {
    guard let parent = parentElement else {
        return
    }

    let parentCursor = WebCore.makeElementCursor(parent)
    let nullCursor = WebCore.ElementCursor()
    if parent.childrenAffectedByFirstChildRules(), let afterChange = elementAfterChange {
        let newFirstCursor = parentCursor.firstElementChild()
        let afterCursor = WebCore.makeElementCursor(afterChange)
        if !(newFirstCursor == afterCursor) {
            let flags = invElementFlags(afterChange)
            if (flags & invElemFlagHasRenderStyle) == 0 || (flags & invElemFlagFirstChildState) != 0 {
                afterChange.invalidateStyleForSubtree()
            }
        }
        if isElementRemoval, !newFirstCursor.isNull(), newFirstCursor == afterCursor, let newFirst = newFirstCursor.targetElement() {
            if (invElementFlags(newFirst) & invElemFlagFirstChildState) == 0 {
                newFirst.invalidateStyleForSubtree()
            }
        }
    }

    if parent.childrenAffectedByLastChildRules(), let beforeChange = elementBeforeChange {
        let newLastCursor = parentCursor.step(nullCursor, 1)
        let beforeCursor = WebCore.makeElementCursor(beforeChange)
        if !(newLastCursor == beforeCursor) {
            let flags = invElementFlags(beforeChange)
            if (flags & invElemFlagHasRenderStyle) == 0 || (flags & invElemFlagLastChildState) != 0 {
                beforeChange.invalidateStyleForSubtree()
            }
        }
        if isElementRemoval, !newLastCursor.isNull(), newLastCursor == beforeCursor, let newLast = newLastCursor.targetElement() {
            if (invElementFlags(newLast) & invElemFlagLastChildState) == 0 {
                newLast.invalidateStyleForSubtree()
            }
        }
    }

    var sibOpt = elementAfterChange
    while let sib = sibOpt {
        if sib.styleIsAffectedByPreviousSibling() {
            sib.invalidateStyle()
        }
        if sib.descendantsAffectedByPreviousSibling() {
            var childOpt = WebCore.elementFirstChild(sib)
            while let child = childOpt {
                child.invalidateStyleForSubtree()
                childOpt = WebCore.elementNextSibling(child)
            }
        }
        if !sib.affectsNextSiblingElementStyle() {
            break
        }
        sibOpt = WebCore.elementNextSibling(sib)
    }

    let fwdChildren = parent.childrenAffectedByForwardPositionalRules()
    let fwdDescendants = parent.descendantsAffectedByForwardPositionalRules()
    if fwdChildren || fwdDescendants {
        var fwdOpt = elementAfterChange
        while let sib = fwdOpt {
            if fwdChildren {
                sib.invalidateStyle()
            }
            if fwdDescendants {
                var childOpt = WebCore.elementFirstChild(sib)
                while let child = childOpt {
                    child.invalidateStyleForSubtree()
                    childOpt = WebCore.elementNextSibling(child)
                }
            }
            fwdOpt = WebCore.elementNextSibling(sib)
        }
    }

    invInvalidateForBackwardPositionalRules(parent: parent, elementBeforeChange: elementBeforeChange)
}

/// Direct O(index) pseudo-class invalidation key lookup avoiding per-call `[SwiftPseudoClassInvalidationKey]` allocation.
private func invPseudoClassKeyEntryAt(
    _ element: borrowing WebCore.Element,
    _ index: UInt32
) -> (keyType: UInt8, atom: WTF.AtomString) {
    let snapshot = WebCore.elementSelectorSnapshot(element)
    var remaining = index

    if (snapshot.flags & WebCore.ElementSelectorSnapshot.hasID) != 0 {
        let id = WebCore.elementIdForStyleResolutionCopy(element)
        if !id.isEmpty() {
            if remaining == 0 {
                return (WebCore.Style.InvalidationKeyType.Id.rawValue, id)
            }
            remaining &-= 1
        }
    }

    if (snapshot.flags & WebCore.ElementSelectorSnapshot.hasClass) != 0 && snapshot.classCount > 0 {
        if remaining < snapshot.classCount {
            return (WebCore.Style.InvalidationKeyType.Class.rawValue, WebCore.elementClassAt(element, remaining))
        }
        remaining &-= snapshot.classCount
    }

    if (snapshot.flags & WebCore.ElementSelectorSnapshot.hasAttributes) != 0 {
        let attrCount = WebCore.elementSynchronizedAttributeCount(element)
        var i: UInt32 = 0
        while i < attrCount {
            let lower = WebCore.qualifiedNameLocalNameLowercaseCopy(WebCore.elementTagQNameCopy(copy element, i))
            if !ruleFeatureUnlikelyToHaveSelectorForAttribute(lower) {
                if remaining == 0 {
                    return (WebCore.Style.InvalidationKeyType.Attribute.rawValue, lower)
                }
                remaining &-= 1
            }
            i &+= 1
        }
    }

    if remaining == 0 {
        return (
            WebCore.Style.InvalidationKeyType.Tag.rawValue,
            WebCore.elementLocalNameLowercaseCopy(element)
        )
    }
    if remaining == 1 {
        return (WebCore.Style.InvalidationKeyType.Universal.rawValue, WTF.AtomString())
    }
    return (0xFF, WTF.AtomString())
}

@_expose(Cxx)
func pseudoClassInvalidationKeyTypeAt(_ element: WebCore.ElementCursor, _ index: UInt32) -> UInt8 {
    guard let el = element.targetElement() else {
        return 0xFF
    }
    return invPseudoClassKeyEntryAt(el, index).keyType
}

@_expose(Cxx)
func pseudoClassInvalidationKeyAtomAt(_ element: WebCore.ElementCursor, _ index: UInt32) -> WTF.AtomString {
    guard let el = element.targetElement() else {
        return WTF.AtomString()
    }
    return invPseudoClassKeyEntryAt(el, index).atom
}
