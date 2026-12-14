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

internal import WebCore_Private.Core.CSSSelector
internal import WebCore_Private.Core.CSSSelectorDOMAccessors
internal import WebCore_Private.Core.CSSSelectorList
internal import WebCore_Private.Core.CSSSelectorSwiftInterop
internal import WebCore_Private.Core.Element
internal import WebCore_Private.Core.Node
internal import WebCore_Private.Core.QualifiedName
internal import WebCore_Private.Core.RuleData
internal import wtf.Core.Stopwatch

#if canImport(JavaScriptCore_Private)
internal import JavaScriptCore_Private.Cxx.Snippet
internal import JavaScriptCore_Private.Cxx.DOMJITCallDOMGetterSnippet
internal import JavaScriptCore_Private.Cxx.WasmInstanceAnchor
internal import JavaScriptCore_Private.Cxx.WasmCalleeGroup
internal import JavaScriptCore_Private.Cxx.WasmModule
internal import JavaScriptCore_Private.Cxx.WasmModuleDebugInfo
#endif

private enum CollectorDeclarationOrigin: UInt8 {
    case userAgent = 0
    case user = 1
    case author = 2
    case quirk = 3
}

private enum CollectorScopeOrdinal {
    static let containingHostLimit: Int8 = Int8.min
    static let containingHost: Int8 = -1
    static let element: Int8 = 0
    static let firstSlot: Int8 = 1
    static let slotLimit: Int8 = Int8.max - 1
    static let shadow: Int8 = Int8.max
}

private enum CollectorCheckingMode: UInt8 {
    case resolvingStyle = 0
    case collectingRules = 1
    case styleInvalidation = 2
    case queryingRules = 3
    case collectingRulesIgnoringVirtualPseudoElements = 4
}

private struct CollectorMatchedRule: BitwiseCopyable {
    var ruleSetSlot: UInt32
    var styleRuleToken: UInt32
    var rulePosition: UInt32
    var specificity: UInt32
    var scopingRootDistance: UInt32
    var styleScopeOrdinal: Int8
    var cascadeLayerPriority: UInt16
    var linkMatchType: UInt8
    var propertyAllowlist: UInt8
    var isStartingStyle: Bool

    static let empty = CollectorMatchedRule(
        ruleSetSlot: 0,
        styleRuleToken: 0,
        rulePosition: 0,
        specificity: 0,
        scopingRootDistance: 0,
        styleScopeOrdinal: 0,
        cascadeLayerPriority: 0,
        linkMatchType: 0,
        propertyAllowlist: 0,
        isStartingStyle: false
    )
}

private struct CollectorScopingRoot: BitwiseCopyable {
    var elementCursor: WebCore.ElementCursor
    var distance: UInt32
    var matchesVisited: Bool
}

private let collectorCascadeLayerPriorityForUnlayered: UInt16 = UInt16.max
private let collectorUnscopedDistance: UInt32 = UInt32.max
private let collectorAfterUnscopedDistance: UInt32 = UInt32.max - 1
private let collectorSpecificityClassA: UInt32 = 0x01_0000
private let collectorSpecificityClassB: UInt32 = 0x00_0100
private let collectorSpecificityClassC: UInt32 = 0x00_0001

private func collectorCompareMatchedRules(_ lhs: CollectorMatchedRule, _ rhs: CollectorMatchedRule) -> Bool {
    if lhs.styleScopeOrdinal != rhs.styleScopeOrdinal {
        return lhs.styleScopeOrdinal > rhs.styleScopeOrdinal
    }
    if lhs.cascadeLayerPriority != rhs.cascadeLayerPriority {
        return lhs.cascadeLayerPriority < rhs.cascadeLayerPriority
    }
    if lhs.specificity != rhs.specificity {
        return lhs.specificity < rhs.specificity
    }
    if lhs.scopingRootDistance != rhs.scopingRootDistance {
        return rhs.scopingRootDistance < lhs.scopingRootDistance
    }
    return lhs.rulePosition < rhs.rulePosition
}

private struct CollectorConfig: BitwiseCopyable {
    var mode: CollectorCheckingMode = .resolvingStyle
    var shouldIncludeEmptyRules: Bool = false
    var matchAuthorAndUserStyles: Bool = false
    var includeSMILProperties: Bool = false
    var hasRequestedPseudoElement: Bool = false
    var hasSelectorFilter: Bool = false
    var inUAShadowTree: Bool = false
    var isUAPartFallback: Bool = false
    var isJITEnabled: Bool = false
    var hasNamedViewTransitionPseudo: Bool = false
    var hasPrecomputedFlags: Bool = false
    var matchesFocus: Bool = false
    var matchesFocusVisible: Bool = false
    var docHasFullscreenElement: Bool = false
    var hasAuthorShadowHostRules: Bool = true
    var requestedPseudoType: UInt32 = 0xFFFF
    var requestedPseudoNameHash: UInt32 = 0
    var fastFlags: UInt32 = 0
}

private struct RuleVisitParams: BitwiseCopyable {
    var ruleSetSlot: UInt32
    var defaultDistance: UInt32
    var bucketMode: UInt8
    var scopeOrdinal: Int8
    var hasDisabled: Bool
}

@inline(always)
private func isRuleDisabled(
    pos: UInt32,
    workspace: borrowing CollectorWorkspace,
    collector: borrowing WebCore.Style.ElementRuleCollectorFacade
) -> Bool {
    if pos < 512 {
        return (workspace.disabledWords[Int(pos >> 6)] & (UInt64(1) << (pos & 63))) != 0
    }
    return (collector.disabledWord(pos >> 6) & (UInt64(1) << (pos & 63))) != 0
}

private struct FrozenRuleSetCache: ~Copyable {
    var keys: ContiguousArray<UInt32> = []
    var frozens: ContiguousArray<FrozenRuleSet?> = []
}

@inline(always)
private func collectorNullCursor() -> WebCore.ElementCursor {
    WebCore.ElementCursor()
}

@inline(always)
private func collectorCursor(_ element: WebCore.Element) -> WebCore.ElementCursor {
    WebCore.makeElementCursor(element)
}

private struct ScopeMemoValue: BitwiseCopyable {
    var matches: Bool = false
    var hasRoots: Bool = false
    var rootsOffset: UInt32 = 0
    var rootsCount: UInt32 = 0
}

private struct ScopeMemoDirectSlot: BitwiseCopyable {
    var generation: UInt32 = 0
    var value = ScopeMemoValue()
}

private struct ScopeMemoOverflowSlot: BitwiseCopyable {
    var generation: UInt32 = 0
    var key: UInt64 = 0
    var value = ScopeMemoValue()
}

/// Persisted `~Copyable` heap-backed scratch buffers reused across elements in `SwiftCollectorSession`.
private struct CollectorSessionBuffers: ~Copyable {
    var matchedRules: ContiguousArray<CollectorMatchedRule> = []

    var scopeSlots: ContiguousArray<WebCore.ElementCursor> = []
    var scopeUAHostSlots: ContiguousArray<WebCore.ElementCursor> = []
    var scopePartCursors: ContiguousArray<WebCore.ElementCursor> = []

    var overflowClassIds: ContiguousArray<WebCore.CSSSelectorMutableUInt64Span.Element> = []
    var overflowAttrLowerIds: ContiguousArray<WebCore.CSSSelectorMutableUInt64Span.Element> = []
    var overflowAttrLocalIds: ContiguousArray<WebCore.CSSSelectorMutableUInt64Span.Element> = []

    var memoGeneration: UInt32 = 0
    var memoDirectSlots: ContiguousArray<ScopeMemoDirectSlot> = []
    var memoOverflowSlots: ContiguousArray<ScopeMemoOverflowSlot> = []
    var memoOverflowShift: UInt32 = 60
    var memoOverflowUsed: Int = 0
    var memoRootsPool: ContiguousArray<CollectorScopingRoot> = []
    var scopeScratchA: ContiguousArray<CollectorScopingRoot> = []
    var scopeScratchB: ContiguousArray<CollectorScopingRoot> = []
    var scopeWithinScratch: ContiguousArray<CollectorScopingRoot> = []
    var hasScratchToReset: Bool = false
}

/// Stack-local `~Copyable` collector workspace (`0` COW on `<= 16` matched rules and `disabledWords`, `0` `swift_beginAccess`).
private struct CollectorWorkspace: ~Copyable {
    var buffers: CollectorSessionBuffers
    var inlineMatched = InlineArray<16, CollectorMatchedRule>(repeating: .empty)
    var inlineMatchedCount: Int = 0
    var usingMatchedOverflow: Bool = false
    var transferIndex: Int = 0
    var disabledWords = InlineArray<8, UInt64>(repeating: 0)

    init(buffers: consuming CollectorSessionBuffers) {
        self.buffers = buffers
    }

    consuming func takeBuffers() -> CollectorSessionBuffers {
        buffers
    }

    @inline(always)
    var hasMatchedRules: Bool {
        usingMatchedOverflow ? !buffers.matchedRules.isEmpty : inlineMatchedCount > 0
    }

    @inline(always)
    var matchedCount: Int {
        usingMatchedOverflow ? buffers.matchedRules.count : inlineMatchedCount
    }

    @inline(always)
    mutating func appendMatchedRule(_ rule: CollectorMatchedRule) {
        if !usingMatchedOverflow && inlineMatchedCount < 16 {
            inlineMatched[inlineMatchedCount] = rule
            inlineMatchedCount &+= 1
            return
        }
        appendMatchedRuleOverflow(rule)
    }

    @inline(never)
    private mutating func appendMatchedRuleOverflow(_ rule: CollectorMatchedRule) {
        if !usingMatchedOverflow {
            buffers.matchedRules.removeAll(keepingCapacity: true)
            if buffers.matchedRules.capacity < 32 {
                buffers.matchedRules.reserveCapacity(32)
            }
            var i = 0
            while i < inlineMatchedCount {
                buffers.matchedRules.append(inlineMatched[i])
                i &+= 1
            }
            usingMatchedOverflow = true
        }
        buffers.matchedRules.append(rule)
    }

    @inline(always)
    mutating func clearMatched() {
        inlineMatchedCount = 0
        transferIndex = 0
        if usingMatchedOverflow {
            buffers.matchedRules.removeAll(keepingCapacity: true)
            usingMatchedOverflow = false
        }
    }

    @inline(always)
    mutating func sortMatched() {
        if usingMatchedOverflow {
            if buffers.matchedRules.count > 1 {
                sortOverflowMatchedSlow()
            }
        } else if inlineMatchedCount > 1 {
            sortInlineMatchedSlow()
        }
    }

    @inline(never)
    private mutating func sortInlineMatchedSlow() {
        let count = inlineMatchedCount
        var i = 1
        while i < count {
            let key = inlineMatched[i]
            var j = i &- 1
            while j >= 0 && collectorCompareMatchedRules(key, inlineMatched[j]) {
                inlineMatched[j &+ 1] = inlineMatched[j]
                j &-= 1
            }
            inlineMatched[j &+ 1] = key
            i &+= 1
        }
    }

    @inline(never)
    private mutating func sortOverflowMatchedSlow() {
        buffers.matchedRules.sort(by: collectorCompareMatchedRules)
    }

    @inline(always)
    mutating func advanceScopeMemoGeneration() {
        buffers.memoGeneration &+= 1
        buffers.memoOverflowUsed = 0
        if buffers.memoGeneration == 0 {
            clearScopeMemoOnWrap()
        }
    }

    @inline(never)
    private mutating func clearScopeMemoOnWrap() {
        buffers.memoGeneration = 1
        var i = 0
        while i < buffers.memoDirectSlots.count {
            buffers.memoDirectSlots[i].generation = 0
            i &+= 1
        }
        i = 0
        while i < buffers.memoOverflowSlots.count {
            buffers.memoOverflowSlots[i].generation = 0
            i &+= 1
        }
    }

    @inline(always)
    func lookupScopeMemo(scopeRuleId: UInt32, scopeOrdinal: Int8) -> ScopeMemoValue? {
        let gen = buffers.memoGeneration
        if scopeOrdinal == CollectorScopeOrdinal.element && scopeRuleId < 256 {
            let idx = Int(scopeRuleId)
            if idx < buffers.memoDirectSlots.count && buffers.memoDirectSlots[idx].generation == gen {
                return buffers.memoDirectSlots[idx].value
            }
            return nil
        }
        let n = buffers.memoOverflowSlots.count
        if n == 0 {
            return nil
        }
        let packedKey = UInt64(scopeRuleId) | (UInt64(UInt8(bitPattern: scopeOrdinal)) << 32)
        let mask = n &- 1
        var idx = Int(truncatingIfNeeded: (packedKey &* 0x9E37_79B9_7F4A_7C15) >> buffers.memoOverflowShift)
        while true {
            let s = buffers.memoOverflowSlots[idx]
            if s.generation != gen {
                return nil
            }
            if s.key == packedKey {
                return s.value
            }
            idx = (idx &+ 1) & mask
        }
    }

    mutating func storeScopeMemo(scopeRuleId: UInt32, scopeOrdinal: Int8, value: ScopeMemoValue) {
        let gen = buffers.memoGeneration
        if scopeOrdinal == CollectorScopeOrdinal.element && scopeRuleId < 256 {
            if buffers.memoDirectSlots.isEmpty {
                buffers.memoDirectSlots = ContiguousArray<ScopeMemoDirectSlot>(repeating: ScopeMemoDirectSlot(), count: 256)
            }
            buffers.memoDirectSlots[Int(scopeRuleId)] = ScopeMemoDirectSlot(generation: gen, value: value)
            return
        }
        if (buffers.memoOverflowUsed &+ 1) &* 2 > buffers.memoOverflowSlots.count {
            let newCap = buffers.memoOverflowSlots.isEmpty ? 16 : buffers.memoOverflowSlots.count &* 2
            let newShift = UInt32(64 &- newCap.trailingZeroBitCount)
            var next = ContiguousArray<ScopeMemoOverflowSlot>(repeating: ScopeMemoOverflowSlot(), count: newCap)
            let mask = newCap &- 1
            var i = 0
            while i < buffers.memoOverflowSlots.count {
                let s = buffers.memoOverflowSlots[i]
                if s.generation == gen {
                    var idx = Int(truncatingIfNeeded: (s.key &* 0x9E37_79B9_7F4A_7C15) >> newShift)
                    while next[idx].generation == gen {
                        idx = (idx &+ 1) & mask
                    }
                    next[idx] = s
                }
                i &+= 1
            }
            buffers.memoOverflowSlots = next
            buffers.memoOverflowShift = newShift
        }
        let packedKey = UInt64(scopeRuleId) | (UInt64(UInt8(bitPattern: scopeOrdinal)) << 32)
        let mask = buffers.memoOverflowSlots.count &- 1
        var idx = Int(truncatingIfNeeded: (packedKey &* 0x9E37_79B9_7F4A_7C15) >> buffers.memoOverflowShift)
        while true {
            let s = buffers.memoOverflowSlots[idx]
            if s.generation != gen {
                buffers.memoOverflowSlots[idx] = ScopeMemoOverflowSlot(generation: gen, key: packedKey, value: value)
                buffers.memoOverflowUsed &+= 1
                return
            }
            if s.key == packedKey {
                buffers.memoOverflowSlots[idx].value = value
                return
            }
            idx = (idx &+ 1) & mask
        }
    }

    @inline(never)
    mutating func resetAfterElement() {
        inlineMatchedCount = 0
        transferIndex = 0
        if usingMatchedOverflow {
            buffers.matchedRules.removeAll(keepingCapacity: true)
            usingMatchedOverflow = false
        }
        if buffers.hasScratchToReset {
            buffers.hasScratchToReset = false
            if !buffers.scopeSlots.isEmpty {
                buffers.scopeSlots.removeAll(keepingCapacity: true)
            }
            if !buffers.scopeUAHostSlots.isEmpty {
                buffers.scopeUAHostSlots.removeAll(keepingCapacity: true)
            }
            if !buffers.scopePartCursors.isEmpty {
                buffers.scopePartCursors.removeAll(keepingCapacity: true)
            }
            if !buffers.memoRootsPool.isEmpty {
                buffers.memoRootsPool.removeAll(keepingCapacity: true)
            }
            if !buffers.scopeScratchA.isEmpty {
                buffers.scopeScratchA.removeAll(keepingCapacity: true)
            }
            if !buffers.scopeScratchB.isEmpty {
                buffers.scopeScratchB.removeAll(keepingCapacity: true)
            }
            if !buffers.scopeWithinScratch.isEmpty {
                buffers.scopeWithinScratch.removeAll(keepingCapacity: true)
            }
        }
    }
}

/// Stack-local per-element state passed by `inout` across RuleSet visits (keeps `CollectorWorkspace` small & copy-free).
private struct ElementPassState {
    static let lazyQueriedUAPart: UInt16 = 1 << 0
    static let lazyQueriedCue: UInt16 = 1 << 1
    static let lazyQueriedFocus: UInt16 = 1 << 2
    static let lazyQueriedFullscreen: UInt16 = 1 << 3
    static let lazyQueriedId: UInt16 = 1 << 4
    static let lazyQueriedTagLower: UInt16 = 1 << 5
    static let lazyQueriedTagUpper: UInt16 = 1 << 6
    static let lazyQueriedClasses: UInt16 = 1 << 7
    static let lazyQueriedAttrLower: UInt16 = 1 << 8
    static let lazyQueriedAttrLocal: UInt16 = 1 << 9
    static let lazyQueriedIsRoot: UInt16 = 1 << 10

    static let lazyFlagMayMatchCue: UInt8 = 1 << 0
    static let lazyFlagMatchesFocus: UInt8 = 1 << 1
    static let lazyFlagMatchesFocusVisible: UInt8 = 1 << 2
    static let lazyFlagDocFullscreen: UInt8 = 1 << 3
    static let lazyFlagIsRoot: UInt8 = 1 << 4

    var cfg: CollectorConfig
    var cursor: WebCore.ElementCursor
    var requestedPseudoNameOpt: WTF.AtomString?
    var presentRuleSetsMask: UInt8
    var hasContainingUAShadowHost: Bool = false

    var lazyQueriedMask: UInt16 = 0
    var lazyResultFlags: UInt8 = 0
    var cachedUAPartId: UInt64 = 0
    var cachedIdKey: UInt64 = 0
    var cachedTagLowerKey: UInt64 = 0
    var cachedTagUpperKey: UInt64 = 0
    var cachedClassCount: Int = 0
    var inlineClassIds = InlineArray<8, WebCore.CSSSelectorMutableUInt64Span.Element>(repeating: 0)

    var cachedAttrLowerCount: Int = 0
    var inlineAttrLowerIds = InlineArray<8, WebCore.CSSSelectorMutableUInt64Span.Element>(repeating: 0)
    var cachedAttrLocalCount: Int = 0
    var inlineAttrLocalIds = InlineArray<8, WebCore.CSSSelectorMutableUInt64Span.Element>(repeating: 0)

    @inline(always)
    mutating func ensureUAPartId() -> UInt64 {
        if (lazyQueriedMask & Self.lazyQueriedUAPart) == 0 {
            lazyQueriedMask |= Self.lazyQueriedUAPart
            cachedUAPartId = WebCore.cursorAtomKey(cursor, 4, 0)
        }
        return cachedUAPartId
    }

    @inline(always)
    mutating func ensureMayMatchCue() -> Bool {
        if (lazyQueriedMask & Self.lazyQueriedCue) == 0 {
            return ensureMayMatchCueSlow()
        }
        return (lazyResultFlags & Self.lazyFlagMayMatchCue) != 0
    }

    @inline(never)
    private mutating func ensureMayMatchCueSlow() -> Bool {
        lazyQueriedMask |= Self.lazyQueriedCue
        if (lazyResultFlags & Self.lazyFlagMayMatchCue) == 0, let el = cursor.targetElement() {
            if (WebCore.elementSelectorQueryUInt32(el, 10, WTF.AtomString()) & 1) != 0 {
                lazyResultFlags |= Self.lazyFlagMayMatchCue
            }
        }
        return (lazyResultFlags & Self.lazyFlagMayMatchCue) != 0
    }

    @inline(always)
    mutating func ensureFocusFlags() -> UInt8 {
        if cfg.hasPrecomputedFlags {
            var flags: UInt8 = 0
            if cfg.matchesFocus {
                flags |= Self.lazyFlagMatchesFocus
            }
            if cfg.matchesFocusVisible {
                flags |= Self.lazyFlagMatchesFocusVisible
            }
            return flags
        }
        if (lazyQueriedMask & Self.lazyQueriedFocus) == 0 {
            return ensureFocusFlagsSlow()
        }
        return lazyResultFlags
    }

    @inline(never)
    private mutating func ensureFocusFlagsSlow() -> UInt8 {
        lazyQueriedMask |= Self.lazyQueriedFocus
        if let el = cursor.targetElement() {
            let f8 = WebCore.elementSelectorQueryUInt32(el, 8, WTF.AtomString())
            if (f8 & 1) != 0 || (((f8 & 24) != 0) && (f8 & 128) != 0) {
                lazyResultFlags |= Self.lazyFlagMatchesFocus
            }
            if (f8 & 2) != 0 || (((f8 & 32) != 0) && (f8 & 128) != 0) {
                lazyResultFlags |= Self.lazyFlagMatchesFocusVisible
            }
        }
        return lazyResultFlags
    }

    @inline(always)
    mutating func ensureDocFullscreen() -> Bool {
        if cfg.hasPrecomputedFlags {
            return cfg.docHasFullscreenElement
        }
        if (lazyQueriedMask & Self.lazyQueriedFullscreen) == 0 {
            return ensureDocFullscreenSlow()
        }
        return (lazyResultFlags & Self.lazyFlagDocFullscreen) != 0
    }

    @inline(never)
    private mutating func ensureDocFullscreenSlow() -> Bool {
        lazyQueriedMask |= Self.lazyQueriedFullscreen
        if let el = cursor.targetElement(),
            (WebCore.elementSelectorQueryUInt32(el, 9, WTF.AtomString()) & 8) != 0
        {
            lazyResultFlags |= Self.lazyFlagDocFullscreen
        }
        return (lazyResultFlags & Self.lazyFlagDocFullscreen) != 0
    }

    @inline(always)
    mutating func ensureIsRoot() -> Bool {
        if (lazyQueriedMask & Self.lazyQueriedIsRoot) == 0 {
            return ensureIsRootSlow()
        }
        return (lazyResultFlags & Self.lazyFlagIsRoot) != 0
    }

    @inline(never)
    private mutating func ensureIsRootSlow() -> Bool {
        lazyQueriedMask |= Self.lazyQueriedIsRoot
        if (cfg.fastFlags & (1 << 10)) == 0 && cursor == cursor.step(collectorNullCursor(), 2) {
            lazyResultFlags |= Self.lazyFlagIsRoot
            return true
        }
        return false
    }

    @inline(always)
    mutating func ensureIdKey() -> UInt64 {
        if (lazyQueriedMask & Self.lazyQueriedId) == 0 {
            lazyQueriedMask |= Self.lazyQueriedId
            cachedIdKey = WebCore.cursorAtomKey(cursor, 0, 0)
        }
        return cachedIdKey
    }

    @inline(always)
    mutating func ensureTagLowerKey() -> UInt64 {
        if (lazyQueriedMask & Self.lazyQueriedTagLower) == 0 {
            lazyQueriedMask |= Self.lazyQueriedTagLower
            cachedTagLowerKey = WebCore.cursorAtomKey(cursor, 2, 0)
        }
        return cachedTagLowerKey
    }

    @inline(always)
    mutating func ensureTagUpperKey() -> UInt64 {
        if (lazyQueriedMask & Self.lazyQueriedTagUpper) == 0 {
            return ensureTagUpperKeySlow()
        }
        return cachedTagUpperKey
    }

    @inline(never)
    private mutating func ensureTagUpperKeySlow() -> UInt64 {
        lazyQueriedMask |= Self.lazyQueriedTagUpper
        if let el = cursor.targetElement() {
            cachedTagUpperKey = WebCore.atomStringIdentity(WebCore.elementLocalNameCopy(el))
        }
        return cachedTagUpperKey
    }

    @inline(always)
    mutating func ensureClassIds(ws: inout CollectorWorkspace) {
        if (lazyQueriedMask & Self.lazyQueriedClasses) != 0 {
            return
        }
        lazyQueriedMask |= Self.lazyQueriedClasses
        var inlineSpan = inlineClassIds.mutableSpan
        let total = Int(WebCore.cursorFillClassKeys(cursor, &inlineSpan))
        cachedClassCount = total
        if total > 8 {
            fillOverflowClassIds(ws: &ws, total: total)
        }
    }

    @inline(never)
    private mutating func fillOverflowClassIds(ws: inout CollectorWorkspace, total: Int) {
        if ws.buffers.overflowClassIds.count < total {
            ws.buffers.overflowClassIds.append(
                contentsOf: repeatElement(0, count: total &- ws.buffers.overflowClassIds.count)
            )
        }
        var overflowSpan = ws.buffers.overflowClassIds.mutableSpan
        _ = WebCore.cursorFillClassKeys(cursor, &overflowSpan)
    }

    @inline(always)
    mutating func ensureAttrLowerIds(ws: inout CollectorWorkspace) {
        if (lazyQueriedMask & Self.lazyQueriedAttrLower) != 0 {
            return
        }
        lazyQueriedMask |= Self.lazyQueriedAttrLower
        var inlineSpan = inlineAttrLowerIds.mutableSpan
        let total = Int(WebCore.cursorFillAttrKeys(cursor, &inlineSpan, true))
        cachedAttrLowerCount = total
        if total > 8 {
            fillOverflowAttrLowerIds(ws: &ws, total: total)
        }
    }

    @inline(never)
    private mutating func fillOverflowAttrLowerIds(ws: inout CollectorWorkspace, total: Int) {
        if ws.buffers.overflowAttrLowerIds.count < total {
            ws.buffers.overflowAttrLowerIds.append(
                contentsOf: repeatElement(0, count: total &- ws.buffers.overflowAttrLowerIds.count)
            )
        }
        var overflowSpan = ws.buffers.overflowAttrLowerIds.mutableSpan
        _ = WebCore.cursorFillAttrKeys(cursor, &overflowSpan, true)
    }

    @inline(always)
    mutating func ensureAttrLocalIds(ws: inout CollectorWorkspace) {
        if (lazyQueriedMask & Self.lazyQueriedAttrLocal) != 0 {
            return
        }
        lazyQueriedMask |= Self.lazyQueriedAttrLocal
        var inlineSpan = inlineAttrLocalIds.mutableSpan
        let total = Int(WebCore.cursorFillAttrKeys(cursor, &inlineSpan, false))
        cachedAttrLocalCount = total
        if total > 8 {
            fillOverflowAttrLocalIds(ws: &ws, total: total)
        }
    }

    @inline(never)
    private mutating func fillOverflowAttrLocalIds(ws: inout CollectorWorkspace, total: Int) {
        if ws.buffers.overflowAttrLocalIds.count < total {
            ws.buffers.overflowAttrLocalIds.append(
                contentsOf: repeatElement(0, count: total &- ws.buffers.overflowAttrLocalIds.count)
            )
        }
        var overflowSpan = ws.buffers.overflowAttrLocalIds.mutableSpan
        _ = WebCore.cursorFillAttrKeys(cursor, &overflowSpan, false)
    }
}

/// Pooled collector session reusing workspace scratch buffers across elements (`Optional.take()` + `consume` at pass boundary).
@_expose(Cxx)
final class SwiftCollectorSession {
    fileprivate var buffers: CollectorSessionBuffers? = CollectorSessionBuffers()
    fileprivate var frozenCache: FrozenRuleSetCache? = FrozenRuleSetCache()
    fileprivate var visitedRuleSet: SwiftRuleSetObject?

    @_expose(Cxx)
    init() {}

    @_expose(Cxx)
    func bindVisitedRuleSet(_ rsObj: borrowing SwiftRuleSetObject) {
        visitedRuleSet = copy rsObj
    }

    @inline(always)
    func clearVisitedRuleSet() {
        visitedRuleSet = nil
    }

    @inline(always)
    func currentVisitedObject() -> SwiftRuleSetObject? {
        visitedRuleSet
    }
}

@inline(never)
private func buildCollectorScopeChains(
    ws: inout CollectorWorkspace,
    pass: inout ElementPassState,
    inUAShadow: Bool,
    uaPartIsNonNull: Bool
) {
    let elementCursor = pass.cursor
    let fastFlags = pass.cfg.fastFlags
    let nullCursor = collectorNullCursor()

    if (fastFlags & (1 << 16)) != 0, let element = elementCursor.targetElement() {
        if ws.buffers.scopeSlots.capacity == 0 {
            ws.buffers.scopeSlots.reserveCapacity(4)
        }
        var slotOrd = Int32(CollectorScopeOrdinal.firstSlot)
        var curSlotOpt = WebCore.Style.styleInvalidationSlotElementAt(element, 0xFFFF_FFFF)
        while slotOrd < Int32(CollectorScopeOrdinal.slotLimit), let curSlot = curSlotOpt {
            ws.buffers.hasScratchToReset = true
            ws.buffers.scopeSlots.append(collectorCursor(curSlot))
            slotOrd &+= 1
            curSlotOpt = WebCore.Style.styleInvalidationSlotElementAt(curSlot, 0xFFFF_FFFF)
        }
    }

    let uaHostCursor: WebCore.ElementCursor = inUAShadow ? elementCursor.step(nullCursor, 11) : nullCursor
    pass.hasContainingUAShadowHost = !uaHostCursor.isNull()
    if !uaHostCursor.isNull() && uaHostCursor.hasFlag(16), let uaHostEl = uaHostCursor.targetElement() {
        if ws.buffers.scopeUAHostSlots.capacity == 0 {
            ws.buffers.scopeUAHostSlots.reserveCapacity(4)
        }
        var hOrd = Int32(CollectorScopeOrdinal.firstSlot)
        var curSlotOpt = WebCore.Style.styleInvalidationSlotElementAt(uaHostEl, 0xFFFF_FFFF)
        while hOrd < Int32(CollectorScopeOrdinal.slotLimit), let curSlot = curSlotOpt {
            ws.buffers.hasScratchToReset = true
            ws.buffers.scopeUAHostSlots.append(collectorCursor(curSlot))
            hOrd &+= 1
            curSlotOpt = WebCore.Style.styleInvalidationSlotElementAt(curSlot, 0xFFFF_FFFF)
        }
    }

    if (fastFlags & (1 << 10)) != 0 {
        let isUAPart: Bool = inUAShadow && uaPartIsNonNull
        let baseCursor: WebCore.ElementCursor = isUAPart ? uaHostCursor : elementCursor
        if !baseCursor.isNull() {
            let baseInShadow = !isUAPart || baseCursor.hasFlag(10)
            let baseHasPartNames =
                !isUAPart
                ? ((fastFlags & (1 << 17)) != 0)
                : baseCursor.hasFlag(17)
            if baseInShadow && baseHasPartNames {
                if ws.buffers.scopePartCursors.capacity == 0 {
                    ws.buffers.scopePartCursors.reserveCapacity(4)
                }
                var cur = baseCursor
                var ord = CollectorScopeOrdinal.element
                while !cur.isNull() && ord > CollectorScopeOrdinal.containingHostLimit {
                    ws.buffers.hasScratchToReset = true
                    ws.buffers.scopePartCursors.append(!isUAPart && ord == CollectorScopeOrdinal.element ? nullCursor : cur)
                    if ord != CollectorScopeOrdinal.element && !cur.hasFlag(18) {
                        break
                    }
                    cur = cur.step(nullCursor, 11)
                    ord &-= 1
                }
            }
        }
    }
}

@inline(always)
private func finishScopeEvaluation(
    workspace: inout CollectorWorkspace,
    scopeRuleId: UInt32,
    scopeOrdinal: Int8,
    result: ScopeMemoValue
) -> ScopeMemoValue {
    if !workspace.buffers.scopeScratchA.isEmpty {
        workspace.buffers.scopeScratchA.removeAll(keepingCapacity: true)
    }
    if !workspace.buffers.scopeScratchB.isEmpty {
        workspace.buffers.scopeScratchB.removeAll(keepingCapacity: true)
    }
    if !workspace.buffers.scopeWithinScratch.isEmpty {
        workspace.buffers.scopeWithinScratch.removeAll(keepingCapacity: true)
    }
    workspace.storeScopeMemo(scopeRuleId: scopeRuleId, scopeOrdinal: scopeOrdinal, value: result)
    return result
}

@inline(__always)
private func collectorListRecordCount(_ list: borrowing WebCore.CSSSelectorList) -> UInt32 {
    let recs: Span<WebCore.CSSSelectorRecord> = list.records()
    return UInt32(truncatingIfNeeded: recs.count)
}

@inline(__always)
private func collectorListNextComplexStart(_ list: borrowing WebCore.CSSSelectorList, _ selIdx: UInt32) -> UInt32 {
    let recs: Span<WebCore.CSSSelectorRecord> = list.records()
    return selectorNextComplexStartSpan(recs, selIdx)
}

/// Evaluates `@scope` chain rules for `scopeRuleId` against `elementCursor` and caches the result in `workspace`.
@inline(never)
private func evaluateScopeRules(
    collector: inout WebCore.Style.ElementRuleCollectorFacade,
    workspace: inout CollectorWorkspace,
    elementCursor: WebCore.ElementCursor,
    fastFlags: UInt32,
    resolvingMode: UInt8,
    frozen: borrowing FrozenRuleSet,
    scopeRuleId: UInt32,
    scopeOrdinal: Int8
) -> ScopeMemoValue {
    if !frozen.hasScopeRules {
        return ScopeMemoValue(matches: true, hasRoots: false, rootsOffset: 0, rootsCount: 0)
    }
    let (chainOffset, chainCount) = frozen.scopeChainRange(for: scopeRuleId)
    if chainCount == 0 {
        return ScopeMemoValue(matches: true, hasRoots: false, rootsOffset: 0, rootsCount: 0)
    }

    if let cached = workspace.lookupScopeMemo(scopeRuleId: scopeRuleId, scopeOrdinal: scopeOrdinal) {
        return cached
    }

    let stopsAtShadowBoundary =
        (fastFlags & (1 << 10)) != 0
        || scopeOrdinal == CollectorScopeOrdinal.shadow
    let isQuirksMode = (fastFlags & (1 << 14)) == 0

    let nullCursor = collectorNullCursor()
    let emptyRoot = CollectorScopingRoot(elementCursor: nullCursor, distance: 0, matchesVisited: false)
    var curInline = InlineArray<4, CollectorScopingRoot>(repeating: emptyRoot)
    var prevInline = InlineArray<4, CollectorScopingRoot>(repeating: emptyRoot)
    var curCount = 0
    var prevCount = 0
    var curOverflow = false
    var prevOverflow = false

    var isFirstScope = true
    let scopeRulesSpan = frozen.scopeRules.span
    let scopeRulesCount = scopeRulesSpan.count
    let scopeChainSpan = frozen.scopeChainIds.span
    let chainEnd = chainOffset &+ chainCount
    var chainIdx = chainOffset

    while chainIdx < chainEnd {
        let scopeId = scopeChainSpan[chainIdx]
        chainIdx &+= 1

        prevInline = curInline
        prevCount = curCount
        prevOverflow = curOverflow
        if prevOverflow {
            swap(&workspace.buffers.scopeScratchA, &workspace.buffers.scopeScratchB)
            workspace.buffers.scopeScratchA.removeAll(keepingCapacity: true)
        }
        curCount = 0
        curOverflow = false

        let scopeEntryIdx = Int(scopeId &- 1)
        let hasScopeEntry = scopeId > 0 && scopeEntryIdx < scopeRulesCount
        let startCount: UInt32 =
            hasScopeEntry ? collectorListRecordCount(scopeRulesSpan[scopeEntryIdx].scopeStartList) : 0
        if startCount > 0 {
            var distance: UInt32 = 0
            var ancCursor = elementCursor
            var shadowHostCrossed = false
            while !ancCursor.isNull() && !shadowHostCrossed {
                if !isFirstScope {
                    var anyWithin = false
                    var pIdx = 0
                    while pIdx < prevCount {
                        let prevDist = prevOverflow ? workspace.buffers.scopeScratchB[pIdx].distance : prevInline[pIdx].distance
                        if distance <= prevDist {
                            anyWithin = true
                            break
                        }
                        pIdx &+= 1
                    }
                    if !anyWithin {
                        break
                    }
                }
                var subOrd = scopeOrdinal
                if stopsAtShadowBoundary && ancCursor.hasFlag(11) {
                    if let ancEl = ancCursor.targetElement(),
                        (WebCore.elementSelectorQueryUInt32(ancEl, 15, WTF.AtomString()) & 64) == 0
                    {
                        subOrd = CollectorScopeOrdinal.shadow
                        shadowHostCrossed = true
                    }
                }
                var selIdx: UInt32 = 0
                while selIdx < startCount {
                    let fast = WebCore.cursorMatchesListRightmostFast(
                        ancCursor,
                        scopeRulesSpan[scopeEntryIdx].scopeStartList,
                        isQuirksMode,
                        selIdx,
                        Int32(subOrd),
                        resolvingMode != 0
                    )
                    if fast == 0 {
                        selIdx = collectorListNextComplexStart(scopeRulesSpan[scopeEntryIdx].scopeStartList, selIdx)
                        continue
                    }
                    if isFirstScope {
                        let matched: Bool
                        let visited: Bool
                        if fast == 1 && subOrd != CollectorScopeOrdinal.shadow {
                            matched = true
                            visited = false
                        } else if let startStorage = scopeRulesSpan[scopeEntryIdx].scopeStart {
                            (matched, visited) = selectorCheckerMatchScopeFast(
                                storage: startStorage,
                                startIndex: selIdx,
                                candidate: ancCursor,
                                scopeRoot: nullCursor,
                                scopeIsDocument: false,
                                hasExplicitScope: false,
                                resolvingMode: resolvingMode,
                                styleScopeOrdinal: subOrd,
                                isEvaluatingScopingRoot: true,
                                collector: &collector
                            )
                        } else {
                            matched = false
                            visited = false
                        }
                        if matched {
                            let newRoot = CollectorScopingRoot(
                                elementCursor: ancCursor,
                                distance: distance,
                                matchesVisited: visited
                            )
                            if !curOverflow && curCount < 4 {
                                curInline[curCount] = newRoot
                            } else {
                                if !curOverflow {
                                    workspace.buffers.hasScratchToReset = true
                                    workspace.buffers.scopeScratchA.removeAll(keepingCapacity: true)
                                    if workspace.buffers.scopeScratchA.capacity < 8 {
                                        workspace.buffers.scopeScratchA.reserveCapacity(8)
                                    }
                                    if workspace.buffers.scopeScratchB.capacity < 8 {
                                        workspace.buffers.scopeScratchB.reserveCapacity(8)
                                    }
                                    var k = 0
                                    while k < curCount {
                                        workspace.buffers.scopeScratchA.append(curInline[k])
                                        k &+= 1
                                    }
                                    curOverflow = true
                                }
                                workspace.buffers.scopeScratchA.append(newRoot)
                            }
                            curCount &+= 1
                        }
                    } else if let startStorage = scopeRulesSpan[scopeEntryIdx].scopeStart {
                        var pIdx = 0
                        while pIdx < prevCount {
                            let prev = prevOverflow ? workspace.buffers.scopeScratchB[pIdx] : prevInline[pIdx]
                            pIdx &+= 1
                            if distance > prev.distance {
                                continue
                            }
                            let (matched, visited) = selectorCheckerMatchScopeFast(
                                storage: startStorage,
                                startIndex: selIdx,
                                candidate: ancCursor,
                                scopeRoot: prev.elementCursor,
                                scopeIsDocument: prev.elementCursor.isNull(),
                                hasExplicitScope: true,
                                resolvingMode: resolvingMode,
                                styleScopeOrdinal: subOrd,
                                isEvaluatingScopingRoot: true,
                                collector: &collector
                            )
                            if matched {
                                let newRoot = CollectorScopingRoot(
                                    elementCursor: ancCursor,
                                    distance: distance,
                                    matchesVisited: visited
                                )
                                if !curOverflow && curCount < 4 {
                                    curInline[curCount] = newRoot
                                } else {
                                    if !curOverflow {
                                        workspace.buffers.hasScratchToReset = true
                                        workspace.buffers.scopeScratchA.removeAll(keepingCapacity: true)
                                        workspace.buffers.scopeScratchA.reserveCapacity(8)
                                        var k = 0
                                        while k < curCount {
                                            workspace.buffers.scopeScratchA.append(curInline[k])
                                            k &+= 1
                                        }
                                        curOverflow = true
                                    }
                                    workspace.buffers.scopeScratchA.append(newRoot)
                                }
                                curCount &+= 1
                            }
                        }
                    }
                    selIdx = collectorListNextComplexStart(scopeRulesSpan[scopeEntryIdx].scopeStartList, selIdx)
                }
                distance &+= 1
                let nextParent = ancCursor.parentElement()
                ancCursor = !nextParent.isNull() ? nextParent : ancCursor.step(nullCursor, 10)
            }
            if curCount == 0 {
                return finishScopeEvaluation(
                    workspace: &workspace,
                    scopeRuleId: scopeRuleId,
                    scopeOrdinal: scopeOrdinal,
                    result: ScopeMemoValue(matches: false, hasRoots: false, rootsOffset: 0, rootsCount: 0)
                )
            }
        } else {
            var slotIdx: UInt32 = 0
            while true {
                let kind = Int32(collector.evalOrCheck(6, nil, scopeId, slotIdx, 0)) - 2
                if kind == -2 {
                    return finishScopeEvaluation(
                        workspace: &workspace,
                        scopeRuleId: scopeRuleId,
                        scopeOrdinal: scopeOrdinal,
                        result: ScopeMemoValue(matches: false, hasRoots: false, rootsOffset: 0, rootsCount: 0)
                    )
                }
                if kind < 0 {
                    break
                }
                if kind > 0 {
                    let rootCursor: WebCore.ElementCursor =
                        kind == 1 ? (collector.targetElement(true).map(collectorCursor) ?? nullCursor) : nullCursor
                    var curCursor = elementCursor
                    var dist: UInt32 = 0
                    while !curCursor.isNull() {
                        if !rootCursor.isNull() && curCursor == rootCursor {
                            break
                        }
                        curCursor = curCursor.parentElement()
                        dist &+= 1
                    }
                    let newRoot = CollectorScopingRoot(elementCursor: rootCursor, distance: dist, matchesVisited: false)
                    if !curOverflow && curCount < 4 {
                        curInline[curCount] = newRoot
                    } else {
                        if !curOverflow {
                            workspace.buffers.hasScratchToReset = true
                            workspace.buffers.scopeScratchA.removeAll(keepingCapacity: true)
                            workspace.buffers.scopeScratchA.reserveCapacity(8)
                            var k = 0
                            while k < curCount {
                                workspace.buffers.scopeScratchA.append(curInline[k])
                                k &+= 1
                            }
                            curOverflow = true
                        }
                        workspace.buffers.scopeScratchA.append(newRoot)
                    }
                    curCount &+= 1
                }
                slotIdx &+= 1
            }
            if curCount == 0 {
                return finishScopeEvaluation(
                    workspace: &workspace,
                    scopeRuleId: scopeRuleId,
                    scopeOrdinal: scopeOrdinal,
                    result: ScopeMemoValue(matches: false, hasRoots: false, rootsOffset: 0, rootsCount: 0)
                )
            }
        }

        let endCount: UInt32 =
            hasScopeEntry ? collectorListRecordCount(scopeRulesSpan[scopeEntryIdx].scopeEndList) : 0
        if endCount > 0 {
            var nextInline = InlineArray<4, CollectorScopingRoot>(repeating: emptyRoot)
            var nextCount = 0
            var nextOverflow = false
            if curOverflow {
                workspace.buffers.scopeWithinScratch.removeAll(keepingCapacity: true)
                if workspace.buffers.scopeWithinScratch.capacity < curCount {
                    workspace.buffers.scopeWithinScratch.reserveCapacity(curCount)
                }
            }
            var rIdx = 0
            while rIdx < curCount {
                let root = curOverflow ? workspace.buffers.scopeScratchA[rIdx] : curInline[rIdx]
                rIdx &+= 1
                let rootCursor = root.elementCursor
                let rootIsDoc = rootCursor.isNull()
                var anyLimitMatch = false
                var endIdx: UInt32 = 0
                while !anyLimitMatch && endIdx < endCount {
                    var ancCursor = elementCursor
                    while !ancCursor.isNull() {
                        let fast = WebCore.cursorMatchesListRightmostFast(
                            ancCursor,
                            scopeRulesSpan[scopeEntryIdx].scopeEndList,
                            isQuirksMode,
                            endIdx,
                            Int32(scopeOrdinal),
                            resolvingMode != 0
                        )
                        if fast == 1 && scopeOrdinal != CollectorScopeOrdinal.shadow {
                            anyLimitMatch = true
                            break
                        }
                        if fast != 0, let endStorage = scopeRulesSpan[scopeEntryIdx].scopeEnd {
                            let (matched, _) = selectorCheckerMatchScopeFast(
                                storage: endStorage,
                                startIndex: endIdx,
                                candidate: ancCursor,
                                scopeRoot: rootCursor,
                                scopeIsDocument: rootIsDoc,
                                hasExplicitScope: true,
                                resolvingMode: resolvingMode,
                                styleScopeOrdinal: scopeOrdinal,
                                isEvaluatingScopingRoot: false,
                                collector: &collector
                            )
                            if matched {
                                anyLimitMatch = true
                                break
                            }
                        }
                        if !rootCursor.isNull() && ancCursor == rootCursor {
                            break
                        }
                        let nextParent = ancCursor.parentElement()
                        ancCursor = !nextParent.isNull() ? nextParent : ancCursor.step(nullCursor, 10)
                    }
                    endIdx = collectorListNextComplexStart(scopeRulesSpan[scopeEntryIdx].scopeEndList, endIdx)
                }
                if !anyLimitMatch {
                    if !nextOverflow && nextCount < 4 {
                        nextInline[nextCount] = root
                    } else {
                        if !nextOverflow {
                            workspace.buffers.hasScratchToReset = true
                            workspace.buffers.scopeWithinScratch.removeAll(keepingCapacity: true)
                            workspace.buffers.scopeWithinScratch.reserveCapacity(8)
                            var k = 0
                            while k < nextCount {
                                workspace.buffers.scopeWithinScratch.append(nextInline[k])
                                k &+= 1
                            }
                            nextOverflow = true
                        }
                        workspace.buffers.scopeWithinScratch.append(root)
                    }
                    nextCount &+= 1
                }
            }
            if nextCount == 0 {
                return finishScopeEvaluation(
                    workspace: &workspace,
                    scopeRuleId: scopeRuleId,
                    scopeOrdinal: scopeOrdinal,
                    result: ScopeMemoValue(matches: false, hasRoots: false, rootsOffset: 0, rootsCount: 0)
                )
            }
            curInline = nextInline
            curCount = nextCount
            curOverflow = nextOverflow
            if nextOverflow {
                swap(&workspace.buffers.scopeScratchA, &workspace.buffers.scopeWithinScratch)
            }
        }
        isFirstScope = false
    }

    let poolOffset = UInt32(truncatingIfNeeded: workspace.buffers.memoRootsPool.count)
    let neededPool = workspace.buffers.memoRootsPool.count &+ curCount
    if workspace.buffers.memoRootsPool.capacity < neededPool {
        workspace.buffers.memoRootsPool.reserveCapacity(neededPool)
    }
    workspace.buffers.hasScratchToReset = true
    var copyIdx = 0
    while copyIdx < curCount {
        workspace.buffers.memoRootsPool.append(curOverflow ? workspace.buffers.scopeScratchA[copyIdx] : curInline[copyIdx])
        copyIdx &+= 1
    }
    return finishScopeEvaluation(
        workspace: &workspace,
        scopeRuleId: scopeRuleId,
        scopeOrdinal: scopeOrdinal,
        result: ScopeMemoValue(
            matches: true,
            hasRoots: true,
            rootsOffset: poolOffset,
            rootsCount: UInt32(truncatingIfNeeded: curCount)
        )
    )
}

@inline(always)
private func collectorBloomFastReject(
    _ table: borrowing Span<UInt8>,
    _ h0: UInt32,
    _ h1: UInt32,
    _ h2: UInt32,
    _ h3: UInt32
) -> Bool {
    if h0 == 0 {
        return false
    }
    if table[Int(h0 & bloomKeyMask)] == 0 || table[Int((h0 >> 12) & bloomKeyMask)] == 0 {
        return true
    }
    if h1 == 0 {
        return false
    }
    if table[Int(h1 & bloomKeyMask)] == 0 || table[Int((h1 >> 12) & bloomKeyMask)] == 0 {
        return true
    }
    if h2 == 0 {
        return false
    }
    if table[Int(h2 & bloomKeyMask)] == 0 || table[Int((h2 >> 12) & bloomKeyMask)] == 0 {
        return true
    }
    if h3 == 0 {
        return false
    }
    return table[Int(h3 & bloomKeyMask)] == 0 || table[Int((h3 >> 12) & bloomKeyMask)] == 0
}

/// Cold `@inline(never)` helper for candidates with `@container` or `@scope` rules so the hot candidate loop stays tiny.
@inline(never)
private func collectorVisitScopedOrContainerCandidate(
    candIdx: Int,
    hot: HotRuleEntry,
    cold: ColdRuleMetadata,
    workspace: inout CollectorWorkspace,
    collector: inout WebCore.Style.ElementRuleCollectorFacade,
    frozen: borrowing FrozenRuleSet,
    pass: borrowing ElementPassState,
    params: borrowing RuleVisitParams
) -> Bool {
    let ruleSetSlot = params.ruleSetSlot
    let bucketMode = params.bucketMode
    let scopeOrdinal = params.scopeOrdinal
    let defaultDistance = params.defaultDistance
    let flags = hot.flags
    let canMatchPseudo = (flags & HotRuleEntry.flagCanMatchPseudo) != 0
    let isPropsEmpty = (flags & HotRuleEntry.flagHasEmptyProperties) != 0
    let isStarting = (flags & HotRuleEntry.flagIsStartingStyle) != 0
    let generatesBox = (flags & HotRuleEntry.flagGeneratesPseudoBox) != 0
    let layerPriority = hot.layerPriority
    let ruleHashKind = hot.matchBasedOnRuleHash
    let cfg = pass.cfg
    let ordByte = UInt64(UInt8(bitPattern: scopeOrdinal))
    let isInvalidationMode = cfg.mode == .styleInvalidation
    let resolvingMode = cfg.mode.rawValue
    let reqPseudoByte: UInt8 =
        cfg.hasRequestedPseudoElement ? UInt8(truncatingIfNeeded: cfg.requestedPseudoType) : 0xFF
    let canUseNoJITFast =
        (!cfg.isJITEnabled || scopeOrdinal == CollectorScopeOrdinal.shadow)
        && !cfg.hasNamedViewTransitionPseudo
    let checkOp: UInt8 = 2
    let nullCursor = collectorNullCursor()
    let csMeta = candIdx < frozen.containerScopeEntries.count
        ? frozen.containerScopeEntries[candIdx]
        : ColdContainerScopeMeta(containerQueryId: 0, scopeRuleId: 0)

    if csMeta.containerQueryId != 0 {
        let packedListIdx =
            (cold.selectorIndex & 0xFFFF)
            | (bucketMode == 3 ? 0x4000_0000 : 0)
            | (canMatchPseudo ? 0x8000_0000 : 0)
        let packedCq = UInt64(csMeta.containerQueryId & 0xFF_FFFF) | (ordByte << 24)
        if collector.evalOrCheck(1, nil, cold.styleRuleToken, packedListIdx, packedCq) == 0 {
            if generatesBox {
                collector.commitStep(1, 0, 0, 0, 1)
            }
            return false
        }
    }

    let baseSelIdx =
        (cold.selectorIndex & 0xFFFF)
        | ((cold.selectorListIndex & 0x3FFF) << 16)
        | (generatesBox ? 0x8000_0000 : 0)

    if csMeta.scopeRuleId != 0 {
        if !cfg.hasRequestedPseudoElement
            && scopeOrdinal == CollectorScopeOrdinal.element
        {
            let isQuirks = (cfg.fastFlags & (1 << 14)) == 0
            let slot = Int(cold.storageSlot)
            if !isQuirks {
                if resolvingMode == 0 && slot < frozen.selectorStorages.count {
                    if WebCore.cursorMatchesRightmostCompoundFast(
                        pass.cursor,
                        frozen.selectorStorages.span[slot],
                        false,
                        cold.selectorIndex
                    ) == 0 {
                        return false
                    }
                } else if slot < frozen.selectorLists.count {
                    if WebCore.cursorMatchesListRightmostFast(
                        pass.cursor,
                        frozen.selectorLists.span[slot],
                        false,
                        cold.selectorIndex,
                        0,
                        resolvingMode != 0
                    ) == 0 {
                        return false
                    }
                }
            }
        }
        let scopeResult = evaluateScopeRules(
            collector: &collector,
            workspace: &workspace,
            elementCursor: pass.cursor,
            fastFlags: cfg.fastFlags,
            resolvingMode: resolvingMode,
            frozen: frozen,
            scopeRuleId: csMeta.scopeRuleId,
            scopeOrdinal: scopeOrdinal
        )
        if !scopeResult.matches {
            return false
        }
        if isPropsEmpty && !cfg.shouldIncludeEmptyRules {
            return false
        }
        if scopeResult.hasRoots {
            let rootsStart = Int(scopeResult.rootsOffset)
            let rootsEnd = rootsStart &+ Int(scopeResult.rootsCount)
            let slot = Int(cold.storageSlot)
            let storagesSpan = frozen.selectorStorages.span
            let listsSpan = frozen.selectorLists.span
            let canBorrowNoJIT = canUseNoJITFast && slot < storagesSpan.count && slot < listsSpan.count
            var rIdx = rootsStart
            while rIdx < rootsEnd {
                let root = workspace.buffers.memoRootsPool[rIdx]
                rIdx &+= 1
                let rootMatched: Bool
                let spec: UInt32
                if canBorrowNoJIT {
                    let (m, pseudoMask) = selectorCheckerMatchCollectorNoJITWithList(
                        storage: storagesSpan[slot],
                        list: listsSpan[slot],
                        startIndex: cold.selectorIndex,
                        element: pass.cursor,
                        scopeRoot: root.elementCursor,
                        scopeIsDocument: root.elementCursor.isNull(),
                        hasExplicitScope: true,
                        scopingRootMatchesVisited: root.matchesVisited,
                        hasSelectorMatchingState: pass.cfg.hasSelectorFilter,
                        resolvingMode: resolvingMode,
                        requestedPseudoType: reqPseudoByte,
                        requestedPseudoName: pass.requestedPseudoNameOpt ?? WTF.AtomString(),
                        styleScopeOrdinal: scopeOrdinal,
                        skipRightmostFast: false,
                        collector: &collector
                    )
                    if pseudoMask != 0 {
                        collector.commitStep(1, 0, pseudoMask, 0, generatesBox ? 1 : 0)
                    }
                    rootMatched = m
                    spec = cold.specificity
                } else {
                    let isDoc = root.elementCursor.isNull()
                    let selArg = baseSelIdx | (isDoc ? 0x4000_0000 : 0)
                    let scopeArg = ordByte | (root.matchesVisited ? 0x100 : 0) | 0x200
                    let res = collector.evalOrCheck(
                        checkOp,
                        isDoc ? nil : root.elementCursor.targetElement(),
                        cold.styleRuleToken,
                        selArg,
                        scopeArg
                    )
                    rootMatched = (res & (1 << 62)) != 0
                    spec = (res & (1 << 61)) != 0 ? UInt32(truncatingIfNeeded: res & 0x3FFF_FFFF) : cold.specificity
                }
                if rootMatched {
                    workspace.appendMatchedRule(
                        CollectorMatchedRule(
                            ruleSetSlot: ruleSetSlot,
                            styleRuleToken: cold.styleRuleToken,
                            rulePosition: hot.position,
                            specificity: spec,
                            scopingRootDistance: root.distance,
                            styleScopeOrdinal: scopeOrdinal,
                            cascadeLayerPriority: layerPriority,
                            linkMatchType: cold.linkMatchType,
                            propertyAllowlist: cold.propertyAllowlist,
                            isStartingStyle: isStarting
                        )
                    )
                    if isInvalidationMode {
                        return true
                    }
                }
            }
            return false
        }
    }

    if isPropsEmpty && !cfg.shouldIncludeEmptyRules {
        return false
    }

    let isHTMLElement = (cfg.fastFlags & (1 << 3)) != 0
    let canUsePureFastHash =
        isHTMLElement
        && scopeOrdinal != CollectorScopeOrdinal.shadow
        && !cfg.hasRequestedPseudoElement
    let hashNone = UInt8(WebCore.Style.MatchBasedOnRuleHash.None.rawValue)
    let hashUniversal = UInt8(WebCore.Style.MatchBasedOnRuleHash.Universal.rawValue)
    let hashClassA = UInt8(WebCore.Style.MatchBasedOnRuleHash.ClassA.rawValue)
    let hashClassB = UInt8(WebCore.Style.MatchBasedOnRuleHash.ClassB.rawValue)
    let hashClassC = UInt8(WebCore.Style.MatchBasedOnRuleHash.ClassC.rawValue)

    var matched = false
    var specificity: UInt32 = 0

    if canUsePureFastHash
        && ruleHashKind != hashNone
        && (flags & HotRuleEntry.flagIsPureFastHash) != 0
    {
        matched = true
        switch ruleHashKind {
        case hashUniversal: specificity = 0
        case hashClassA: specificity = collectorSpecificityClassA
        case hashClassB: specificity = collectorSpecificityClassB
        case hashClassC: specificity = collectorSpecificityClassC
        default: specificity = 0
        }
    } else if canUseNoJITFast {
        let slot = Int(cold.storageSlot)
        let storagesSpan = frozen.selectorStorages.span
        let listsSpan = frozen.selectorLists.span
        if slot < storagesSpan.count && slot < listsSpan.count {
            let (m, pseudoMask) = selectorCheckerMatchCollectorNoJITWithList(
                storage: storagesSpan[slot],
                list: listsSpan[slot],
                startIndex: cold.selectorIndex,
                element: pass.cursor,
                scopeRoot: nullCursor,
                scopeIsDocument: false,
                hasExplicitScope: false,
                scopingRootMatchesVisited: false,
                hasSelectorMatchingState: pass.cfg.hasSelectorFilter,
                resolvingMode: resolvingMode,
                requestedPseudoType: reqPseudoByte,
                requestedPseudoName: pass.requestedPseudoNameOpt ?? WTF.AtomString(),
                styleScopeOrdinal: scopeOrdinal,
                skipRightmostFast: false,
                collector: &collector
            )
            if pseudoMask != 0 {
                collector.commitStep(1, 0, pseudoMask, 0, generatesBox ? 1 : 0)
            }
            if m {
                matched = true
                specificity = cold.specificity
            }
        } else {
            let res = collector.evalOrCheck(checkOp, nil, cold.styleRuleToken, baseSelIdx, ordByte)
            if (res & (1 << 62)) != 0 {
                matched = true
                specificity = (res & (1 << 61)) != 0 ? UInt32(truncatingIfNeeded: res & 0x3FFF_FFFF) : cold.specificity
            }
        }
    } else {
        let res = collector.evalOrCheck(checkOp, nil, cold.styleRuleToken, baseSelIdx, ordByte)
        if (res & (1 << 62)) != 0 {
            matched = true
            specificity = (res & (1 << 61)) != 0 ? UInt32(truncatingIfNeeded: res & 0x3FFF_FFFF) : cold.specificity
        }
    }

    if matched {
        workspace.appendMatchedRule(
            CollectorMatchedRule(
                ruleSetSlot: ruleSetSlot,
                styleRuleToken: cold.styleRuleToken,
                rulePosition: hot.position,
                specificity: specificity,
                scopingRootDistance: defaultDistance,
                styleScopeOrdinal: scopeOrdinal,
                cascadeLayerPriority: layerPriority,
                linkMatchType: cold.linkMatchType,
                propertyAllowlist: cold.propertyAllowlist,
                isStartingStyle: isStarting
            )
        )
        if isInvalidationMode {
            return true
        }
    }
    return false
}

/// Cold `@inline(never)` fallback for NoJIT multi-compound / pseudo-class candidates when `checkRuleFast` returns `UInt64.max`.
@inline(never)
private func collectorRunNoJITCandidate(
    cold: ColdRuleMetadata,
    generatesBox: Bool,
    scopeOrdinal: Int8,
    frozen: borrowing FrozenRuleSet,
    pass: borrowing ElementPassState,
    collector: inout WebCore.Style.ElementRuleCollectorFacade
) -> (Bool, UInt32) {
    let slot = Int(cold.storageSlot)
    let storagesSpan = frozen.selectorStorages.span
    let listsSpan = frozen.selectorLists.span
    guard slot < storagesSpan.count && slot < listsSpan.count else {
        return (false, 0)
    }
    let cfg = pass.cfg
    let reqPseudoByte: UInt8 =
        cfg.hasRequestedPseudoElement ? UInt8(truncatingIfNeeded: cfg.requestedPseudoType) : 0xFF
    let (m, pseudoMask) = selectorCheckerMatchCollectorNoJITWithList(
        storage: storagesSpan[slot],
        list: listsSpan[slot],
        startIndex: cold.selectorIndex,
        element: pass.cursor,
        scopeRoot: collectorNullCursor(),
        scopeIsDocument: false,
        hasExplicitScope: false,
        scopingRootMatchesVisited: false,
        hasSelectorMatchingState: cfg.hasSelectorFilter,
        resolvingMode: cfg.mode.rawValue,
        requestedPseudoType: reqPseudoByte,
        requestedPseudoName: pass.requestedPseudoNameOpt ?? WTF.AtomString(),
        styleScopeOrdinal: scopeOrdinal,
        skipRightmostFast: true,
        collector: &collector
    )
    if pseudoMask != 0 {
        collector.commitStep(1, 0, pseudoMask, 0, generatesBox ? 1 : 0)
    }
    return m ? (true, cold.specificity) : (false, 0)
}

/// Cold `@inline(never)` post-Bloom matcher (JIT, NoJIT, and shadow) so `collectorVisitCandidateSpan` keeps `filterBytes` in a register with `RefC = 0` and `COW = 0`.
@inline(never)
private func collectorMatchPostBloomJITCandidate(
    candIdx: Int,
    hot: HotRuleEntry,
    coldSpan: Span<ColdRuleMetadata>,
    workspace: inout CollectorWorkspace,
    collector: inout WebCore.Style.ElementRuleCollectorFacade,
    frozen: borrowing FrozenRuleSet,
    pass: borrowing ElementPassState,
    params: borrowing RuleVisitParams
) -> Bool {
    let flags = hot.flags
    if (flags & HotRuleEntry.flagHasContainerOrScope) != 0 {
        return collectorVisitScopedOrContainerCandidate(
            candIdx: candIdx,
            hot: hot,
            cold: coldSpan[candIdx],
            workspace: &workspace,
            collector: &collector,
            frozen: frozen,
            pass: pass,
            params: params
        )
    }

    let cfg = pass.cfg
    if (flags & HotRuleEntry.flagHasEmptyProperties) != 0 && !cfg.shouldIncludeEmptyRules {
        return false
    }

    let scopeOrdinal = params.scopeOrdinal
    let isHTMLElement = (cfg.fastFlags & (1 << 3)) != 0
    let ruleHashKind = hot.matchBasedOnRuleHash
    let layerPriority = hot.layerPriority
    let isStarting = (flags & HotRuleEntry.flagIsStartingStyle) != 0
    let hashNone = UInt8(WebCore.Style.MatchBasedOnRuleHash.None.rawValue)

    if isHTMLElement
        && scopeOrdinal != CollectorScopeOrdinal.shadow
        && ruleHashKind != hashNone
        && (flags & HotRuleEntry.flagIsPureFastHash) != 0
        && hot.h0 == 0
    {
        let fastSpec: UInt32
        switch ruleHashKind {
        case UInt8(WebCore.Style.MatchBasedOnRuleHash.Universal.rawValue): fastSpec = 0
        case UInt8(WebCore.Style.MatchBasedOnRuleHash.ClassA.rawValue): fastSpec = collectorSpecificityClassA
        case UInt8(WebCore.Style.MatchBasedOnRuleHash.ClassB.rawValue): fastSpec = collectorSpecificityClassB
        case UInt8(WebCore.Style.MatchBasedOnRuleHash.ClassC.rawValue): fastSpec = collectorSpecificityClassC
        default: fastSpec = 0
        }
        workspace.appendMatchedRule(
            CollectorMatchedRule(
                ruleSetSlot: params.ruleSetSlot,
                styleRuleToken: hot.h1,
                rulePosition: hot.position,
                specificity: fastSpec,
                scopingRootDistance: params.defaultDistance,
                styleScopeOrdinal: scopeOrdinal,
                cascadeLayerPriority: layerPriority,
                linkMatchType: UInt8(truncatingIfNeeded: SelectorLinkMatchMask.matchAll),
                propertyAllowlist: WebCore.Style.PropertyAllowlist.None.rawValue,
                isStartingStyle: isStarting
            )
        )
        return cfg.mode == .styleInvalidation
    }

    let cold = coldSpan[candIdx]
    let generatesBox = (flags & HotRuleEntry.flagGeneratesPseudoBox) != 0
    let baseSelIdx =
        (cold.selectorIndex & 0xFFFF)
        | ((cold.selectorListIndex & 0x3FFF) << 16)
        | (generatesBox ? 0x8000_0000 : 0)
    let res = collector.checkRuleFast(cold.styleRuleToken, baseSelIdx, scopeOrdinal)
    let matched: Bool
    let specificity: UInt32
    if res == UInt64.max {
        (matched, specificity) = collectorRunNoJITCandidate(
            cold: cold,
            generatesBox: generatesBox,
            scopeOrdinal: scopeOrdinal,
            frozen: frozen,
            pass: pass,
            collector: &collector
        )
    } else if (res & (1 << 62)) != 0 {
        matched = true
        specificity = (res & (1 << 61)) != 0 ? UInt32(truncatingIfNeeded: res & 0x3FFF_FFFF) : cold.specificity
    } else {
        return false
    }

    if matched {
        workspace.appendMatchedRule(
            CollectorMatchedRule(
                ruleSetSlot: params.ruleSetSlot,
                styleRuleToken: cold.styleRuleToken,
                rulePosition: hot.position,
                specificity: specificity,
                scopingRootDistance: params.defaultDistance,
                styleScopeOrdinal: scopeOrdinal,
                cascadeLayerPriority: layerPriority,
                linkMatchType: cold.linkMatchType,
                propertyAllowlist: cold.propertyAllowlist,
                isStartingStyle: isStarting
            )
        )
        return cfg.mode == .styleInvalidation
    }
    return false
}

/// General post-Bloom matcher for disabled rules, requested pseudo-elements, or named view-transition pseudos.
@inline(never)
private func collectorMatchGeneralCandidate(
    candIdx: Int,
    hot: HotRuleEntry,
    coldSpan: Span<ColdRuleMetadata>,
    workspace: inout CollectorWorkspace,
    collector: inout WebCore.Style.ElementRuleCollectorFacade,
    frozen: borrowing FrozenRuleSet,
    pass: borrowing ElementPassState,
    params: borrowing RuleVisitParams
) -> Bool {
    let flags = hot.flags
    if (flags & HotRuleEntry.flagHasContainerOrScope) != 0 {
        return collectorVisitScopedOrContainerCandidate(
            candIdx: candIdx,
            hot: hot,
            cold: coldSpan[candIdx],
            workspace: &workspace,
            collector: &collector,
            frozen: frozen,
            pass: pass,
            params: params
        )
    }

    let cfg = pass.cfg
    if (flags & HotRuleEntry.flagHasEmptyProperties) != 0 && !cfg.shouldIncludeEmptyRules {
        return false
    }

    let scopeOrdinal = params.scopeOrdinal
    let isHTMLElement = (cfg.fastFlags & (1 << 3)) != 0
    let canUsePureFastHash =
        isHTMLElement
        && scopeOrdinal != CollectorScopeOrdinal.shadow
        && !cfg.hasRequestedPseudoElement
    let ruleHashKind = hot.matchBasedOnRuleHash
    let layerPriority = hot.layerPriority
    let isStarting = (flags & HotRuleEntry.flagIsStartingStyle) != 0

    if canUsePureFastHash
        && ruleHashKind != UInt8(WebCore.Style.MatchBasedOnRuleHash.None.rawValue)
        && (flags & HotRuleEntry.flagIsPureFastHash) != 0
        && hot.h0 == 0
    {
        let fastSpec: UInt32
        switch ruleHashKind {
        case UInt8(WebCore.Style.MatchBasedOnRuleHash.Universal.rawValue): fastSpec = 0
        case UInt8(WebCore.Style.MatchBasedOnRuleHash.ClassA.rawValue): fastSpec = collectorSpecificityClassA
        case UInt8(WebCore.Style.MatchBasedOnRuleHash.ClassB.rawValue): fastSpec = collectorSpecificityClassB
        case UInt8(WebCore.Style.MatchBasedOnRuleHash.ClassC.rawValue): fastSpec = collectorSpecificityClassC
        default: fastSpec = 0
        }
        workspace.appendMatchedRule(
            CollectorMatchedRule(
                ruleSetSlot: params.ruleSetSlot,
                styleRuleToken: hot.h1,
                rulePosition: hot.position,
                specificity: fastSpec,
                scopingRootDistance: params.defaultDistance,
                styleScopeOrdinal: scopeOrdinal,
                cascadeLayerPriority: layerPriority,
                linkMatchType: UInt8(truncatingIfNeeded: SelectorLinkMatchMask.matchAll),
                propertyAllowlist: WebCore.Style.PropertyAllowlist.None.rawValue,
                isStartingStyle: isStarting
            )
        )
        return cfg.mode == .styleInvalidation
    }

    let cold = coldSpan[candIdx]
    let generatesBox = (flags & HotRuleEntry.flagGeneratesPseudoBox) != 0
    let baseSelIdx =
        (cold.selectorIndex & 0xFFFF)
        | ((cold.selectorListIndex & 0x3FFF) << 16)
        | (generatesBox ? 0x8000_0000 : 0)
    var matched = false
    var specificity: UInt32 = 0

    if !cfg.hasNamedViewTransitionPseudo {
        let res = collector.checkRuleFast(cold.styleRuleToken, baseSelIdx, scopeOrdinal)
        if res == UInt64.max {
            (matched, specificity) = collectorRunNoJITCandidate(
                cold: cold,
                generatesBox: generatesBox,
                scopeOrdinal: scopeOrdinal,
                frozen: frozen,
                pass: pass,
                collector: &collector
            )
        } else if (res & (1 << 62)) != 0 {
            matched = true
            specificity = (res & (1 << 61)) != 0 ? UInt32(truncatingIfNeeded: res & 0x3FFF_FFFF) : cold.specificity
        }
    } else {
        let ordByte = UInt64(UInt8(bitPattern: scopeOrdinal))
        let res = collector.evalOrCheck(2, nil, cold.styleRuleToken, baseSelIdx, ordByte)
        if (res & (1 << 62)) != 0 {
            matched = true
            specificity = (res & (1 << 61)) != 0 ? UInt32(truncatingIfNeeded: res & 0x3FFF_FFFF) : cold.specificity
        }
    }

    if matched {
        workspace.appendMatchedRule(
            CollectorMatchedRule(
                ruleSetSlot: params.ruleSetSlot,
                styleRuleToken: cold.styleRuleToken,
                rulePosition: hot.position,
                specificity: specificity,
                scopingRootDistance: params.defaultDistance,
                styleScopeOrdinal: scopeOrdinal,
                cascadeLayerPriority: layerPriority,
                linkMatchType: cold.linkMatchType,
                propertyAllowlist: cold.propertyAllowlist,
                isStartingStyle: isStarting
            )
        )
        return cfg.mode == .styleInvalidation
    }
    return false
}

/// Cold general loop for disabled rules, requested pseudo-elements, or named view-transition pseudos.
@inline(never)
private func collectorVisitCandidateSpanGeneral(
    offset: Int,
    endIdx: Int,
    hotSpan: Span<HotRuleEntry>,
    coldSpan: Span<ColdRuleMetadata>,
    filterBytes: Span<UInt8>,
    workspace: inout CollectorWorkspace,
    collector: inout WebCore.Style.ElementRuleCollectorFacade,
    frozen: borrowing FrozenRuleSet,
    pass: borrowing ElementPassState,
    params: borrowing RuleVisitParams
) -> Bool {
    let hasDisabled = params.hasDisabled
    let hasRequestedPseudoElement = pass.cfg.hasRequestedPseudoElement
    var idx = offset
    if params.bucketMode == 0 && filterBytes.count >= bloomTableSize {
        while idx < endIdx {
            let candIdx = idx
            let hot = hotSpan[candIdx]
            idx &+= 1
            let flags = hot.flags
            if (flags & HotRuleEntry.flagIsEnabled) == 0 {
                continue
            }
            if hasDisabled, isRuleDisabled(pos: hot.position, workspace: workspace, collector: collector) {
                continue
            }
            if (flags & HotRuleEntry.flagCanMatchPseudo) == 0 && hasRequestedPseudoElement {
                continue
            }
            if hot.h0 != 0 && collectorBloomFastReject(filterBytes, hot.h0, hot.h1, hot.h2, hot.h3) {
                continue
            }
            if collectorMatchGeneralCandidate(
                candIdx: candIdx,
                hot: hot,
                coldSpan: coldSpan,
                workspace: &workspace,
                collector: &collector,
                frozen: frozen,
                pass: pass,
                params: params
            ) {
                return true
            }
        }
    } else {
        while idx < endIdx {
            let candIdx = idx
            let hot = hotSpan[candIdx]
            idx &+= 1
            let flags = hot.flags
            if (flags & HotRuleEntry.flagIsEnabled) == 0 {
                continue
            }
            if hasDisabled, isRuleDisabled(pos: hot.position, workspace: workspace, collector: collector) {
                continue
            }
            if (flags & HotRuleEntry.flagCanMatchPseudo) == 0 && hasRequestedPseudoElement {
                continue
            }
            if collectorMatchGeneralCandidate(
                candIdx: candIdx,
                hot: hot,
                coldSpan: coldSpan,
                workspace: &workspace,
                collector: &collector,
                frozen: frozen,
                pass: pass,
                params: params
            ) {
                return true
            }
        }
    }
    return false
}

/// Evaluates `hotSpan[offset ..< offset + count]` in-place, returning `true` when `styleInvalidation` mode matched early.
private func collectorVisitCandidateSpan(
    offset: Int,
    count: Int,
    hotSpan: Span<HotRuleEntry>,
    coldSpan: Span<ColdRuleMetadata>,
    filterBytes: Span<UInt8>,
    workspace: inout CollectorWorkspace,
    collector: inout WebCore.Style.ElementRuleCollectorFacade,
    frozen: borrowing FrozenRuleSet,
    pass: borrowing ElementPassState,
    params: RuleVisitParams
) -> Bool {
    let safeLimit = min(hotSpan.count, coldSpan.count)
    if count <= 0 || offset < 0 || offset >= safeLimit {
        return false
    }
    let endIdx = min(offset &+ count, safeLimit)
    let cfg = pass.cfg
    if params.hasDisabled
        || cfg.hasRequestedPseudoElement
        || cfg.hasNamedViewTransitionPseudo
    {
        return collectorVisitCandidateSpanGeneral(
            offset: offset,
            endIdx: endIdx,
            hotSpan: hotSpan,
            coldSpan: coldSpan,
            filterBytes: filterBytes,
            workspace: &workspace,
            collector: &collector,
            frozen: frozen,
            pass: pass,
            params: params
        )
    }

    var idx = offset
    if params.bucketMode == 0 && filterBytes.count >= bloomTableSize {
        while idx < endIdx {
            let candIdx = idx
            let hot = hotSpan[candIdx]
            idx &+= 1
            if (hot.flags & HotRuleEntry.flagIsEnabled) == 0 {
                continue
            }
            if hot.h0 != 0 && collectorBloomFastReject(filterBytes, hot.h0, hot.h1, hot.h2, hot.h3) {
                continue
            }
            if collectorMatchPostBloomJITCandidate(
                candIdx: candIdx,
                hot: hot,
                coldSpan: coldSpan,
                workspace: &workspace,
                collector: &collector,
                frozen: frozen,
                pass: pass,
                params: params
            ) {
                return true
            }
        }
    } else {
        while idx < endIdx {
            let candIdx = idx
            let hot = hotSpan[candIdx]
            idx &+= 1
            if (hot.flags & HotRuleEntry.flagIsEnabled) == 0 {
                continue
            }
            if collectorMatchPostBloomJITCandidate(
                candIdx: candIdx,
                hot: hot,
                coldSpan: coldSpan,
                workspace: &workspace,
                collector: &collector,
                frozen: frozen,
                pass: pass,
                params: params
            ) {
                return true
            }
        }
    }
    return false
}

/// Outlined handler for non-default `bucketMode` (1=host, 2=slotted, 3=part, 4=cue/shadowPseudo) so `visitFrozenRuleSetDirect` stays lean.
@inline(never)
private func visitFrozenRuleSetSpecialBuckets(
    frozen: borrowing FrozenRuleSet,
    mask: UInt32,
    bucketsSpan: Span<RuleBucketSlot>,
    hotSpan: Span<HotRuleEntry>,
    coldSpan: Span<ColdRuleMetadata>,
    filterSpan: Span<UInt8>,
    ws: inout CollectorWorkspace,
    pass: inout ElementPassState,
    collector: inout WebCore.Style.ElementRuleCollectorFacade,
    params: RuleVisitParams
) {
    switch params.bucketMode {
    case 1:
        if (mask & FrozenRuleSet.maskHost) != 0 {
            let r = frozen.hostRulesRange
            if r.count > 0 && collectorVisitCandidateSpan(
                offset: Int(r.offset), count: Int(r.count),
                hotSpan: hotSpan, coldSpan: coldSpan, filterBytes: filterSpan,
                workspace: &ws, collector: &collector, frozen: frozen,
                pass: pass, params: params
            ) { return }
        }
        if (mask & FrozenRuleSet.maskShadowHostUniversal) != 0 {
            let r = frozen.shadowHostUniversalRulesRange
            if r.count > 0 {
                _ = collectorVisitCandidateSpan(
                    offset: Int(r.offset), count: Int(r.count),
                    hotSpan: hotSpan, coldSpan: coldSpan, filterBytes: filterSpan,
                    workspace: &ws, collector: &collector, frozen: frozen,
                    pass: pass, params: params
                )
            }
        }

    case 2:
        if (mask & FrozenRuleSet.maskSlotted) != 0 {
            let r = frozen.slottedRulesRange
            if r.count > 0 {
                _ = collectorVisitCandidateSpan(
                    offset: Int(r.offset), count: Int(r.count),
                    hotSpan: hotSpan, coldSpan: coldSpan, filterBytes: filterSpan,
                    workspace: &ws, collector: &collector, frozen: frozen,
                    pass: pass, params: params
                )
            }
        }

    case 3:
        if (mask & FrozenRuleSet.maskPart) != 0 {
            let r = frozen.partRulesRange
            if r.count > 0 {
                _ = collectorVisitCandidateSpan(
                    offset: Int(r.offset), count: Int(r.count),
                    hotSpan: hotSpan, coldSpan: coldSpan, filterBytes: filterSpan,
                    workspace: &ws, collector: &collector, frozen: frozen,
                    pass: pass, params: params
                )
            }
        }

    default:
        if (mask & FrozenRuleSet.maskCue) != 0 && pass.ensureMayMatchCue() {
            let r = frozen.cueRulesRange
            if r.count > 0 && collectorVisitCandidateSpan(
                offset: Int(r.offset), count: Int(r.count),
                hotSpan: hotSpan, coldSpan: coldSpan, filterBytes: filterSpan,
                workspace: &ws, collector: &collector, frozen: frozen,
                pass: pass, params: params
            ) { return }
        }
        if (mask & FrozenRuleSet.maskShadowPseudo) != 0 {
            let partId = pass.ensureUAPartId()
            if partId != 0 {
                let (off, cnt) = frozen.lookupShadowPseudo(bucketsSpan, partId)
                if cnt > 0 {
                    _ = collectorVisitCandidateSpan(
                        offset: off, count: cnt,
                        hotSpan: hotSpan, coldSpan: coldSpan, filterBytes: filterSpan,
                        workspace: &ws, collector: &collector, frozen: frozen,
                        pass: pass, params: params
                    )
                }
            }
        }
    }
}

/// Visits matching buckets in `rsObj` in-place in exact cascade visitation order without `candidateScratch` copying.
///
/// `collector` is an `ElementRuleCollectorState` constructed on `ElementRuleCollector::runCollector`'s stack for this
/// synchronous collection pass; none of the C++ callbacks (`collector.evalOrCheck`, `collector.commitStep`) can reach
/// `collector` except through the `inout` facade reference.
///
/// `filterBytes` is `SelectorMatchingState::selectorFilter.m_ancestorIdentifierFilter` (`std::array<uint8_t, 4096>`,
/// or an empty span when no `SelectorMatchingState` is bound), owned by `Style::TreeResolver` and staying allocated at
/// its full length for the synchronous call. Nothing mutates `selectorFilter` during rule collection (all C++ selector,
private func visitFrozenRuleSetDirect(
    frozen: borrowing FrozenRuleSet,
    ruleSetSlot: UInt32,
    hasDisabled: Bool,
    ws: inout CollectorWorkspace,
    pass: inout ElementPassState,
    collector: inout WebCore.Style.ElementRuleCollectorFacade,
    filterSpan: Span<UInt8>,
    bucketMode: UInt8,
    orderAfterUnscoped: Bool,
    scopeOrdinalRaw: Int32
) {
    let scopeOrdinal = Int8(truncatingIfNeeded: scopeOrdinalRaw)
    let defaultDistance = orderAfterUnscoped ? collectorAfterUnscopedDistance : collectorUnscopedDistance
    let fastFlags = pass.cfg.fastFlags
    let isHTMLElement = (fastFlags & (1 << 3)) != 0
    let isCaseInsensitiveHTML =
        isHTMLElement && (fastFlags & (1 << 13)) != 0

    let mask = frozen.nonEmptyMask
    let univMask = isHTMLElement ? frozen.universalHTMLPseudoTypesMask : frozen.universalPseudoTypesMask
    let univBox = isHTMLElement ? frozen.universalHTMLPseudoGeneratesBox : frozen.universalPseudoGeneratesBox

    if bucketMode == 0 && !pass.cfg.hasRequestedPseudoElement {
        if univMask != 0 || univBox {
            collector.commitStep(
                1,
                0,
                UInt32(truncatingIfNeeded: univMask),
                UInt32(truncatingIfNeeded: univMask >> 32),
                univBox ? 1 : 0
            )
        }
    }

    if mask == 0 {
        return
    }

    if frozen.hasScopeRules {
        ws.advanceScopeMemoGeneration()
    }

    let params = RuleVisitParams(
        ruleSetSlot: ruleSetSlot,
        defaultDistance: defaultDistance,
        bucketMode: bucketMode,
        scopeOrdinal: scopeOrdinal,
        hasDisabled: hasDisabled
    )
    if hasDisabled {
        var w: UInt32 = 0
        while w < 8 {
            ws.disabledWords[Int(w)] = collector.disabledWord(w)
            w &+= 1
        }
    }
    let bucketsSpan = frozen.allBuckets.span
    let hotSpan = frozen.hotEntries.span
    let coldSpan = frozen.coldEntries.span

    if bucketMode != 0 {
        visitFrozenRuleSetSpecialBuckets(
            frozen: frozen,
            mask: mask,
            bucketsSpan: bucketsSpan,
            hotSpan: hotSpan,
            coldSpan: coldSpan,
            filterSpan: filterSpan,
            ws: &ws,
            pass: &pass,
            collector: &collector,
            params: params
        )
        return
    }

    // Exact cascade bucket visitation order:
    // uaShadowPseudo -> id -> class[0..<classCount] -> attr[0..<attrCount] -> namedPseudoElement
    // -> link -> focus -> focusVisible -> fullscreen -> root -> tag -> universal -> universalPseudoElement.
    if pass.cfg.inUAShadowTree {
        if (mask & FrozenRuleSet.maskCue) != 0 && pass.ensureMayMatchCue() {
            let r = frozen.cueRulesRange
            if r.count > 0 && collectorVisitCandidateSpan(
                offset: Int(r.offset), count: Int(r.count),
                hotSpan: hotSpan, coldSpan: coldSpan, filterBytes: filterSpan,
                workspace: &ws, collector: &collector, frozen: frozen,
                pass: pass, params: params
            ) { return }
        }
        if (mask & FrozenRuleSet.maskShadowPseudo) != 0 {
            let partId = pass.ensureUAPartId()
            if partId != 0 {
                let (off, cnt) = frozen.lookupShadowPseudo(bucketsSpan, partId)
                if cnt > 0 && collectorVisitCandidateSpan(
                    offset: off, count: cnt,
                    hotSpan: hotSpan, coldSpan: coldSpan, filterBytes: filterSpan,
                    workspace: &ws, collector: &collector, frozen: frozen,
                    pass: pass, params: params
                ) { return }
            }
        }
    }

    if (mask & FrozenRuleSet.maskId) != 0 && (fastFlags & (1 << 0)) != 0 {
        let idKey = pass.ensureIdKey()
        if idKey != 0 {
            let (off, cnt) = frozen.lookupId(bucketsSpan, idKey)
            if cnt > 0 && collectorVisitCandidateSpan(
                offset: off, count: cnt,
                hotSpan: hotSpan, coldSpan: coldSpan, filterBytes: filterSpan,
                workspace: &ws, collector: &collector, frozen: frozen,
                pass: pass, params: params
            ) { return }
        }
    }

    if (mask & FrozenRuleSet.maskClass) != 0 && (fastFlags & (1 << 1)) != 0 {
        pass.ensureClassIds(ws: &ws)
        let totalClasses = pass.cachedClassCount
        if totalClasses > 0 {
            let inlineLimit = totalClasses < 8 ? totalClasses : 8
            var i = 0
            while i < inlineLimit {
                let (off, cnt) = frozen.lookupClass(bucketsSpan, UInt64(pass.inlineClassIds[i]))
                if cnt > 0 && collectorVisitCandidateSpan(
                    offset: off, count: cnt,
                    hotSpan: hotSpan, coldSpan: coldSpan, filterBytes: filterSpan,
                    workspace: &ws, collector: &collector, frozen: frozen,
                    pass: pass, params: params
                ) { return }
                i &+= 1
            }
            if totalClasses > 8 {
                let limit = min(totalClasses, ws.buffers.overflowClassIds.count)
                var k = 8
                while k < limit {
                    let (off, cnt) = frozen.lookupClass(bucketsSpan, UInt64(ws.buffers.overflowClassIds[k]))
                    if cnt > 0 && collectorVisitCandidateSpan(
                        offset: off, count: cnt,
                        hotSpan: hotSpan, coldSpan: coldSpan, filterBytes: filterSpan,
                        workspace: &ws, collector: &collector, frozen: frozen,
                        pass: pass, params: params
                    ) { return }
                    k &+= 1
                }
            }
        }
    }

    let attrMask = isCaseInsensitiveHTML ? FrozenRuleSet.maskAttrLower : FrozenRuleSet.maskAttrLocal
    if (mask & attrMask) != 0 && (fastFlags & (1 << 2)) != 0 {
        if isCaseInsensitiveHTML {
            pass.ensureAttrLowerIds(ws: &ws)
            let totalAttrs = pass.cachedAttrLowerCount
            var i = 0
            while i < totalAttrs {
                let attrKey = totalAttrs <= 8 ? UInt64(pass.inlineAttrLowerIds[i]) : UInt64(ws.buffers.overflowAttrLowerIds[i])
                let (off, cnt) = frozen.lookupAttrLower(bucketsSpan, attrKey)
                if cnt > 0 && collectorVisitCandidateSpan(
                    offset: off, count: cnt,
                    hotSpan: hotSpan, coldSpan: coldSpan, filterBytes: filterSpan,
                    workspace: &ws, collector: &collector, frozen: frozen,
                    pass: pass, params: params
                ) { return }
                i &+= 1
            }
        } else {
            pass.ensureAttrLocalIds(ws: &ws)
            let totalAttrs = pass.cachedAttrLocalCount
            var i = 0
            while i < totalAttrs {
                let attrKey = totalAttrs <= 8 ? UInt64(pass.inlineAttrLocalIds[i]) : UInt64(ws.buffers.overflowAttrLocalIds[i])
                let (off, cnt) = frozen.lookupAttrLocal(bucketsSpan, attrKey)
                if cnt > 0 && collectorVisitCandidateSpan(
                    offset: off, count: cnt,
                    hotSpan: hotSpan, coldSpan: coldSpan, filterBytes: filterSpan,
                    workspace: &ws, collector: &collector, frozen: frozen,
                    pass: pass, params: params
                ) { return }
                i &+= 1
            }
        }
    }

    if pass.cfg.requestedPseudoType != 0xFFFF && pass.cfg.requestedPseudoNameHash != 0 {
        if pass.cfg.isUAPartFallback {
            if (mask & FrozenRuleSet.maskShadowPseudo) != 0 {
                let (idOff, idCnt) = frozen.lookupShadowPseudoHashIds(bucketsSpan, pass.cfg.requestedPseudoNameHash)
                if idCnt > 0 {
                    let hashIdsSpan = frozen.shadowPseudoHashIds.span
                    let idEnd = idOff &+ idCnt
                    var k = idOff
                    while k < idEnd {
                        let (off, cnt) = frozen.lookupShadowPseudo(bucketsSpan, hashIdsSpan[k])
                        if cnt > 0 && collectorVisitCandidateSpan(
                            offset: off, count: cnt,
                            hotSpan: hotSpan, coldSpan: coldSpan, filterBytes: filterSpan,
                            workspace: &ws, collector: &collector, frozen: frozen,
                            pass: pass, params: params
                        ) { return }
                        k &+= 1
                    }
                }
            }
        } else if (mask & FrozenRuleSet.maskNamedPseudo) != 0 {
            let (off, cnt) = frozen.lookupNamedPseudo(bucketsSpan, pass.cfg.requestedPseudoNameHash)
            if cnt > 0 && collectorVisitCandidateSpan(
                offset: off, count: cnt,
                hotSpan: hotSpan, coldSpan: coldSpan, filterBytes: filterSpan,
                workspace: &ws, collector: &collector, frozen: frozen,
                pass: pass, params: params
            ) { return }
        }
    }

    if (mask & FrozenRuleSet.maskLink) != 0 && (fastFlags & (1 << 9)) != 0 {
        let r = frozen.linkRulesRange
        if r.count > 0 && collectorVisitCandidateSpan(
            offset: Int(r.offset), count: Int(r.count),
            hotSpan: hotSpan, coldSpan: coldSpan, filterBytes: filterSpan,
            workspace: &ws, collector: &collector, frozen: frozen,
            pass: pass, params: params
        ) { return }
    }
    if (mask & (FrozenRuleSet.maskFocus | FrozenRuleSet.maskFocusVisible)) != 0 {
        let focusFlags = pass.ensureFocusFlags()
        if (focusFlags & ElementPassState.lazyFlagMatchesFocus) != 0
            && (mask & FrozenRuleSet.maskFocus) != 0
        {
            let r = frozen.focusRulesRange
            if r.count > 0 && collectorVisitCandidateSpan(
                offset: Int(r.offset), count: Int(r.count),
                hotSpan: hotSpan, coldSpan: coldSpan, filterBytes: filterSpan,
                workspace: &ws, collector: &collector, frozen: frozen,
                pass: pass, params: params
            ) { return }
        }
        if (focusFlags & ElementPassState.lazyFlagMatchesFocusVisible) != 0
            && (mask & FrozenRuleSet.maskFocusVisible) != 0
        {
            let r = frozen.focusVisibleRulesRange
            if r.count > 0 && collectorVisitCandidateSpan(
                offset: Int(r.offset), count: Int(r.count),
                hotSpan: hotSpan, coldSpan: coldSpan, filterBytes: filterSpan,
                workspace: &ws, collector: &collector, frozen: frozen,
                pass: pass, params: params
            ) { return }
        }
    }
    if (mask & FrozenRuleSet.maskFullscreen) != 0 && pass.ensureDocFullscreen() {
        let r = frozen.fullscreenRulesRange
        if r.count > 0 && collectorVisitCandidateSpan(
            offset: Int(r.offset), count: Int(r.count),
            hotSpan: hotSpan, coldSpan: coldSpan, filterBytes: filterSpan,
            workspace: &ws, collector: &collector, frozen: frozen,
            pass: pass, params: params
        ) { return }
    }
    if (mask & FrozenRuleSet.maskRoot) != 0 && pass.ensureIsRoot() {
        let r = frozen.rootElementRulesRange
        if r.count > 0 && collectorVisitCandidateSpan(
            offset: Int(r.offset), count: Int(r.count),
            hotSpan: hotSpan, coldSpan: coldSpan, filterBytes: filterSpan,
            workspace: &ws, collector: &collector, frozen: frozen,
            pass: pass, params: params
        ) { return }
    }

    let tagMask = isCaseInsensitiveHTML ? FrozenRuleSet.maskTagLower : FrozenRuleSet.maskTagUpper
    if (mask & tagMask) != 0 {
        if isCaseInsensitiveHTML {
            let tagId = pass.ensureTagLowerKey()
            let (off, cnt) = frozen.lookupTagLower(bucketsSpan, tagId)
            if cnt > 0 && collectorVisitCandidateSpan(
                offset: off, count: cnt,
                hotSpan: hotSpan, coldSpan: coldSpan, filterBytes: filterSpan,
                workspace: &ws, collector: &collector, frozen: frozen,
                pass: pass, params: params
            ) { return }
        } else {
            let tagId = pass.ensureTagUpperKey()
            let (off, cnt) = frozen.lookupTagUpper(bucketsSpan, tagId)
            if cnt > 0 && collectorVisitCandidateSpan(
                offset: off, count: cnt,
                hotSpan: hotSpan, coldSpan: coldSpan, filterBytes: filterSpan,
                workspace: &ws, collector: &collector, frozen: frozen,
                pass: pass, params: params
            ) { return }
        }
    }

    if (mask & FrozenRuleSet.maskUniversal) != 0 {
        let r = frozen.universalRulesRange
        if r.count > 0 && collectorVisitCandidateSpan(
            offset: Int(r.offset), count: Int(r.count),
            hotSpan: hotSpan, coldSpan: coldSpan, filterBytes: filterSpan,
            workspace: &ws, collector: &collector, frozen: frozen,
            pass: pass, params: params
        ) { return }
    }
    if (mask & FrozenRuleSet.maskUniversalPseudo) != 0
        && pass.cfg.requestedPseudoType < 64
        && (univMask & (1 << UInt64(pass.cfg.requestedPseudoType))) != 0
    {
        let r = frozen.universalPseudoRulesRange
        if r.count > 0 {
            _ = collectorVisitCandidateSpan(
                offset: Int(r.offset), count: Int(r.count),
                hotSpan: hotSpan, coldSpan: coldSpan, filterBytes: filterSpan,
                workspace: &ws, collector: &collector, frozen: frozen,
                pass: pass, params: params
            )
        }
    }
}

@inline(never)
private func visitRuleSetSlow(
    _ session: borrowing SwiftCollectorSession,
    _ frozenCache: inout FrozenRuleSetCache,
    _ ws: inout CollectorWorkspace,
    _ pass: inout ElementPassState,
    _ collector: inout WebCore.Style.ElementRuleCollectorFacade,
    _ filterSpan: Span<UInt8>,
    _ ruleSetSlot: UInt32,
    _ hasDisabled: Bool,
    _ cacheKey: UInt32,
    _ bucketMode: UInt8,
    _ orderAfterUnscoped: Bool,
    _ scopeOrdinalRaw: Int32
) {
    _ = collector.evalOrCheck(7, nil, ruleSetSlot, 0, 0)
    guard let rsObj = session.currentVisitedObject() else {
        return
    }
    let built = ensureFrozenRuleSet(rsObj)
    session.clearVisitedRuleSet()
    if cacheKey != 0 {
        if frozenCache.keys.count != 64 {
            frozenCache.keys = ContiguousArray<UInt32>(repeating: 0, count: 64)
            frozenCache.frozens = ContiguousArray<FrozenRuleSet?>(repeating: nil, count: 64)
        }
        let base = Int((cacheKey &* 0x9E37_79B1) >> 26) & ~1
        frozenCache.keys[base &+ 1] = frozenCache.keys[base]
        frozenCache.frozens[base &+ 1] = frozenCache.frozens[base]
        frozenCache.keys[base] = cacheKey
        frozenCache.frozens[base] = built
    }
    visitFrozenRuleSetDirect(
        frozen: built,
        ruleSetSlot: ruleSetSlot,
        hasDisabled: hasDisabled,
        ws: &ws,
        pass: &pass,
        collector: &collector,
        filterSpan: filterSpan,
        bucketMode: bucketMode,
        orderAfterUnscoped: orderAfterUnscoped,
        scopeOrdinalRaw: scopeOrdinalRaw
    )
}

@inline(never)
private func visitRuleSetDirect(
    _ session: borrowing SwiftCollectorSession,
    _ frozenCache: inout FrozenRuleSetCache,
    _ ws: inout CollectorWorkspace,
    _ pass: inout ElementPassState,
    _ collector: inout WebCore.Style.ElementRuleCollectorFacade,
    _ filterSpan: Span<UInt8>,
    _ scopeCursor: WebCore.ElementCursor,
    _ kind: UInt8,
    _ sub: UInt8,
    _ bucketMode: UInt8,
    _ orderAfterUnscoped: Bool,
    _ scopeOrdinalRaw: Int32
) {
    var slotAndMeta: UInt64 = 0
    guard collector.acquireRuleSetForVisit(scopeCursor, kind, sub, bucketMode, &slotAndMeta) else {
        return
    }
    let ruleSetSlot = UInt32(truncatingIfNeeded: slotAndMeta & 0x7FFF_FFFF)
    let hasDisabled = (slotAndMeta & 0x8000_0000) != 0
    let cacheKey = UInt32(truncatingIfNeeded: slotAndMeta >> 32)
    if cacheKey != 0 && frozenCache.keys.count == 64 {
        let base = Int((cacheKey &* 0x9E37_79B1) >> 26) & ~1
        let keysSpan = frozenCache.keys.span
        if keysSpan[base] == cacheKey, let frozen = frozenCache.frozens[base] {
            visitFrozenRuleSetDirect(
                frozen: frozen,
                ruleSetSlot: ruleSetSlot,
                hasDisabled: hasDisabled,
                ws: &ws,
                pass: &pass,
                collector: &collector,
                filterSpan: filterSpan,
                bucketMode: bucketMode,
                orderAfterUnscoped: orderAfterUnscoped,
                scopeOrdinalRaw: scopeOrdinalRaw
            )
            return
        }
        let alt = base &+ 1
        if keysSpan[alt] == cacheKey, let frozen = frozenCache.frozens[alt] {
            visitFrozenRuleSetDirect(
                frozen: frozen,
                ruleSetSlot: ruleSetSlot,
                hasDisabled: hasDisabled,
                ws: &ws,
                pass: &pass,
                collector: &collector,
                filterSpan: filterSpan,
                bucketMode: bucketMode,
                orderAfterUnscoped: orderAfterUnscoped,
                scopeOrdinalRaw: scopeOrdinalRaw
            )
            return
        }
    }
    visitRuleSetSlow(
        session,
        &frozenCache,
        &ws,
        &pass,
        &collector,
        filterSpan,
        ruleSetSlot,
        hasDisabled,
        cacheKey,
        bucketMode,
        orderAfterUnscoped,
        scopeOrdinalRaw
    )
}

@inline(never)
private func collectOriginRules(
    collector: inout WebCore.Style.ElementRuleCollectorFacade,
    session: borrowing SwiftCollectorSession,
    frozenCache: inout FrozenRuleSetCache,
    ws: inout CollectorWorkspace,
    pass: inout ElementPassState,
    filterSpan: Span<UInt8>,
    origin: CollectorDeclarationOrigin
) {
    let originSub = origin.rawValue
    let isInvMode = pass.cfg.mode == .styleInvalidation
    let nullCursor = collectorNullCursor()

    switch origin {
    case .author:
        visitRuleSetDirect(session, &frozenCache, &ws, &pass, &collector, filterSpan, nullCursor, 0, 5, 0, false, Int32(CollectorScopeOrdinal.element))
        if isInvMode && ws.hasMatchedRules { return }
        visitRuleSetDirect(session, &frozenCache, &ws, &pass, &collector, filterSpan, nullCursor, 0, 7, 4, true, Int32(CollectorScopeOrdinal.containingHost))
        if isInvMode && ws.hasMatchedRules { return }
    case .user:
        if (pass.presentRuleSetsMask & (1 << 2)) != 0 {
            visitRuleSetDirect(session, &frozenCache, &ws, &pass, &collector, filterSpan, nullCursor, 0, 4, 0, false, Int32(CollectorScopeOrdinal.element))
            if isInvMode && ws.hasMatchedRules { return }
        }
    case .quirk:
        if (pass.presentRuleSetsMask & (1 << 3)) != 0 {
            visitRuleSetDirect(session, &frozenCache, &ws, &pass, &collector, filterSpan, nullCursor, 0, 6, 0, false, Int32(CollectorScopeOrdinal.element))
            if isInvMode && ws.hasMatchedRules { return }
        }
    case .userAgent:
        return
    }

    let slotCount = ws.buffers.scopeSlots.count
    if slotCount > 0 {
        var ord = CollectorScopeOrdinal.firstSlot
        var i = 0
        while i < slotCount && ord < CollectorScopeOrdinal.slotLimit {
            let slotCursor = ws.buffers.scopeSlots[i]
            i &+= 1
            visitRuleSetDirect(session, &frozenCache, &ws, &pass, &collector, filterSpan, slotCursor, 2, originSub, 2, false, Int32(ord))
            if isInvMode && ws.hasMatchedRules {
                return
            }
            ord &+= 1
        }
    }

    if (pass.cfg.fastFlags & (1 << 11)) != 0 {
        if origin != .author || pass.cfg.hasAuthorShadowHostRules {
            visitRuleSetDirect(session, &frozenCache, &ws, &pass, &collector, filterSpan, nullCursor, 1, originSub, 1, false, Int32(CollectorScopeOrdinal.shadow))
            if isInvMode && ws.hasMatchedRules {
                return
            }
        }
    }

    if pass.hasContainingUAShadowHost {
        visitRuleSetDirect(session, &frozenCache, &ws, &pass, &collector, filterSpan, nullCursor, 3, originSub, 4, false, Int32(CollectorScopeOrdinal.containingHost))
        if isInvMode && ws.hasMatchedRules {
            return
        }
    }

    let partCount = ws.buffers.scopePartCursors.count
    if partCount > 0 {
        var ord = CollectorScopeOrdinal.element
        var i = 0
        while i < partCount && ord > CollectorScopeOrdinal.containingHostLimit {
            let scopeCursor = ws.buffers.scopePartCursors[i]
            i &+= 1
            visitRuleSetDirect(session, &frozenCache, &ws, &pass, &collector, filterSpan, scopeCursor, 2, originSub, 3, false, Int32(ord))
            if isInvMode && ws.hasMatchedRules {
                return
            }
            ord &-= 1
        }
    }

    let uaSlotCount = ws.buffers.scopeUAHostSlots.count
    if uaSlotCount > 0 {
        var ord = CollectorScopeOrdinal.firstSlot
        var i = 0
        while i < uaSlotCount && ord < CollectorScopeOrdinal.slotLimit {
            let uaSlotCursor = ws.buffers.scopeUAHostSlots[i]
            i &+= 1
            visitRuleSetDirect(session, &frozenCache, &ws, &pass, &collector, filterSpan, uaSlotCursor, 2, originSub, 2, false, Int32(ord))
            if isInvMode && ws.hasMatchedRules {
                return
            }
            ord &+= 1
        }
    }
}

@inline(never)
private func transferMatchedRules(
    collector: inout WebCore.Style.ElementRuleCollectorFacade,
    ws: inout CollectorWorkspace,
    origin: CollectorDeclarationOrigin,
    minimumScopeOrdinal: Int8 = CollectorScopeOrdinal.containingHostLimit
) {
    var idx = ws.transferIndex
    let count = ws.matchedCount
    let isOverflow = ws.usingMatchedOverflow
    while idx < count {
        let rule = isOverflow ? ws.buffers.matchedRules[idx] : ws.inlineMatched[idx]
        if rule.styleScopeOrdinal < minimumScopeOrdinal {
            break
        }
        idx &+= 1
        let packedMeta =
            UInt32(origin.rawValue)
            | (UInt32(rule.linkMatchType) << 4)
            | (UInt32(rule.propertyAllowlist) << 8)
            | (UInt32(rule.isStartingStyle ? 1 : 0) << 12)
            | (UInt32(rule.cascadeLayerPriority) << 16)
        collector.commitStep(
            3,
            rule.ruleSetSlot,
            rule.styleRuleToken,
            packedMeta,
            Int32(rule.styleScopeOrdinal)
        )
    }
    ws.transferIndex = idx
}

@inline(never)
private func collectUARules(
    collector: inout WebCore.Style.ElementRuleCollectorFacade,
    session: borrowing SwiftCollectorSession,
    frozenCache: inout FrozenRuleSetCache,
    ws: inout CollectorWorkspace,
    pass: inout ElementPassState,
    filterSpan: Span<UInt8>
) {
    let present = pass.presentRuleSetsMask
    let nullCursor = collectorNullCursor()
    var slot: UInt8 = 0
    while slot < 4 {
        let shouldVisit: Bool = switch slot {
        case 0: true
        case 1: (present & (1 << 4)) != 0
        case 2: (present & (1 << 0)) != 0
        case 3: (present & (1 << 1)) != 0
        default: false
        }
        if shouldVisit {
            ws.clearMatched()
            visitRuleSetDirect(session, &frozenCache, &ws, &pass, &collector, filterSpan, nullCursor, 0, slot, 0, false, Int32(CollectorScopeOrdinal.element))
            if ws.hasMatchedRules {
                ws.sortMatched()
                transferMatchedRules(collector: &collector, ws: &ws, origin: .userAgent)
            }
        }
        slot &+= 1
    }
}

/// Runs `ElementRuleCollector` rule collection and cascade sorting using `session` for scratch storage.
///
/// `filterBytes` is owned by `Style::SelectorMatchingState::selectorFilter` on the calling C++ frame (`TreeResolver`),
/// stays allocated and unmutated at its length for this synchronous call (ancestor stack mutations only occur between
/// elements outside this call), and `UInt8` has no invalid bit patterns.
///
/// `configFlags` bit layout:
/// - bits `0..2`: `entryOp` (0=all, 1=UA, 2=author, 3=user, 4=quirk, 5=matchesAnyAuthor)
/// - bits `3..5`: `SelectorChecker::Mode`
/// - bit `6`: `shouldIncludeEmptyRules`
/// - bit `7`: `matchAuthorAndUserStyles`
/// - bit `8`: `includeSMILProperties`
/// - bit `9`: `hasRequestedPseudoElement`
/// - bit `10`: `hasSelectorFilter`
/// - bit `11`: `isUAPartFallback`
/// - bit `12`: `isJITEnabled`
/// - bit `13`: `hasNamedViewTransitionPseudo`
/// - bit `14`: `hasPrecomputedFlags` (bits `15, 29, 30, 31` populated)
/// - bit `15`: `matchesFocus`
/// - bits `16..23`: `requestedPseudoType` (`0xFF` when `!hasRequestedPseudoElement`)
/// - bits `24..28`: `presentRuleSetsMask`:
///   - bit `24`: `m_userAgentMediaQueryStyle != nullptr` (`kind == 0, sub == 2`)
///   - bit `25`: `m_dynamicViewTransitionsStyle != nullptr` (`kind == 0, sub == 3`)
///   - bit `26`: `m_userStyle != nullptr` (`kind == 0, sub == 4`)
///   - bit `27`: `m_quirkStyle != nullptr` (`kind == 0, sub == 6`)
///   - bit `28`: `inQuirksMode && UserAgentStyle::sheets().defaultQuirksStyle != nullptr` (`kind == 0, sub == 1`)
/// - bit `29`: `matchesFocusVisible`
/// - bit `30`: `docHasFullscreenElement`
/// - bit `31`: `hasAuthorShadowHostRules`
/// - bits `32..63`: `requestedPseudoNameHash`
/// FIXME: (rdar://186723514) Receive Span directly once @_expose(Cxx) supports it.
@_expose(Cxx)
func swiftElementCollectorMatchRules(
    _ session: borrowing SwiftCollectorSession,
    _ collector: inout WebCore.Style.ElementRuleCollectorFacade,
    _ elementCursor: WebCore.ElementCursor,
    _ filterBytes: WebCore.CSSSelectorUInt8Span,
    _ requestedPseudoName: consuming WTF.AtomString,
    _ configFlags: UInt64
) -> UInt32 {
    // SAFETY: filterBytes is owned by Style::TreeResolver, stays allocated and unmutated for this synchronous call, and UInt8 has no invalid bit patterns (U1, rdar://186723514).
    let filterSpan = unsafe Span(_unsafeCxxSpan: filterBytes)
    if elementCursor.isNull() {
        return 0
    }

    var ws = CollectorWorkspace(buffers: session.buffers.take() ?? CollectorSessionBuffers())
    var frozenCache = session.frozenCache.take() ?? FrozenRuleSetCache()

    let fastFlags = elementCursor.fastFlags()
    let entryOp = UInt8(truncatingIfNeeded: configFlags & 0x7)
    let rawMode = UInt8(truncatingIfNeeded: (configFlags >> 3) & 0x7)
    let mode = CollectorCheckingMode(rawValue: rawMode) ?? .resolvingStyle

    let inUAShadow = (fastFlags & (1 << 15)) != 0
    var uaPartIsNonNull = false

    let hasReqPseudo = (configFlags & (1 << 9)) != 0
    let rawPseudoType: UInt32 = hasReqPseudo ? UInt32(truncatingIfNeeded: (configFlags >> 16) & 0xFF) : 0xFFFF
    let hasNamedVTPseudo =
        (configFlags & (1 << 13)) != 0
        || (hasReqPseudo
            && (rawPseudoType == UInt32(WebCore.PseudoElementType.ViewTransitionGroup.rawValue)
                || rawPseudoType == UInt32(WebCore.PseudoElementType.ViewTransitionImagePair.rawValue)
                || rawPseudoType == UInt32(WebCore.PseudoElementType.ViewTransitionOld.rawValue)
                || rawPseudoType == UInt32(WebCore.PseudoElementType.ViewTransitionNew.rawValue)))

    let hasPrecomputedFlags = (configFlags & (1 << 14)) != 0
    let cfg = CollectorConfig(
        mode: mode,
        shouldIncludeEmptyRules: (configFlags & (1 << 6)) != 0,
        matchAuthorAndUserStyles: (configFlags & (1 << 7)) != 0,
        includeSMILProperties: (configFlags & (1 << 8)) != 0,
        hasRequestedPseudoElement: hasReqPseudo,
        hasSelectorFilter: (configFlags & (1 << 10)) != 0,
        inUAShadowTree: inUAShadow,
        isUAPartFallback: (configFlags & (1 << 11)) != 0,
        isJITEnabled: (configFlags & (1 << 12)) != 0,
        hasNamedViewTransitionPseudo: hasNamedVTPseudo,
        hasPrecomputedFlags: hasPrecomputedFlags,
        matchesFocus: hasPrecomputedFlags && (configFlags & (1 << 15)) != 0,
        matchesFocusVisible: hasPrecomputedFlags && (configFlags & (1 << 29)) != 0,
        docHasFullscreenElement: hasPrecomputedFlags && (configFlags & (1 << 30)) != 0,
        hasAuthorShadowHostRules: !hasPrecomputedFlags || (configFlags & (1 << 31)) != 0,
        requestedPseudoType: rawPseudoType,
        requestedPseudoNameHash: UInt32(truncatingIfNeeded: configFlags >> 32),
        fastFlags: fastFlags
    )

    var pass = ElementPassState(
        cfg: cfg,
        cursor: elementCursor,
        requestedPseudoNameOpt: hasReqPseudo ? requestedPseudoName : nil,
        presentRuleSetsMask: UInt8(truncatingIfNeeded: (configFlags >> 24) & 0x1F)
    )
    if inUAShadow, let element = elementCursor.targetElement() {
        let uaPart = WebCore.elementSelectorQueryAtom(element, 1, 0, WTF.AtomString())
        uaPartIsNonNull = !uaPart.isNull()
        pass.lazyQueriedMask |= ElementPassState.lazyQueriedUAPart
        pass.cachedUAPartId = uaPart.isEmpty() ? 0 : WebCore.atomStringIdentity(uaPart)
        if ruleFeatureAtomEqualsASCII(uaPart, "cue")
            || ruleFeatureAtomEqualsASCII(uaPart, "-internal-cue-background")
        {
            pass.lazyQueriedMask |= ElementPassState.lazyQueriedCue
            pass.lazyResultFlags |= ElementPassState.lazyFlagMayMatchCue
        }
    }

    let needsScopeChains =
        (entryOp != 1)
        && (inUAShadow || (fastFlags & ((1 << 16) | (1 << 10))) != 0)
    if needsScopeChains {
        buildCollectorScopeChains(
            ws: &ws,
            pass: &pass,
            inUAShadow: inUAShadow,
            uaPartIsNonNull: uaPartIsNonNull
        )
    }

    let hasAnyUserStyle = (pass.presentRuleSetsMask & (1 << 2)) != 0
    let hasAnyQuirkStyle = (pass.presentRuleSetsMask & (1 << 3)) != 0
    let result: UInt32
    switch entryOp {
    case 0:
        collectUARules(collector: &collector, session: session, frozenCache: &frozenCache, ws: &ws, pass: &pass, filterSpan: filterSpan)
        if cfg.matchAuthorAndUserStyles && hasAnyUserStyle {
            ws.clearMatched()
            collectOriginRules(collector: &collector, session: session, frozenCache: &frozenCache, ws: &ws, pass: &pass, filterSpan: filterSpan, origin: .user)
            if ws.hasMatchedRules {
                ws.sortMatched()
                transferMatchedRules(collector: &collector, ws: &ws, origin: .user)
            }
        }
        collector.commitStep(4, 0, 0, 0, 0)
        if cfg.matchAuthorAndUserStyles {
            ws.clearMatched()
            collectOriginRules(collector: &collector, session: session, frozenCache: &frozenCache, ws: &ws, pass: &pass, filterSpan: filterSpan, origin: .author)
            if ws.hasMatchedRules {
                ws.sortMatched()
                transferMatchedRules(
                    collector: &collector,
                    ws: &ws,
                    origin: .author,
                    minimumScopeOrdinal: CollectorScopeOrdinal.element
                )
            }
            collector.commitStep(4, 0, cfg.includeSMILProperties ? 1 : 0, 0, 1)
            if ws.transferIndex < ws.matchedCount {
                transferMatchedRules(collector: &collector, ws: &ws, origin: .author)
            }

            if hasAnyQuirkStyle {
                ws.clearMatched()
                collectOriginRules(collector: &collector, session: session, frozenCache: &frozenCache, ws: &ws, pass: &pass, filterSpan: filterSpan, origin: .quirk)
                if ws.hasMatchedRules {
                    ws.sortMatched()
                    transferMatchedRules(collector: &collector, ws: &ws, origin: .quirk)
                }
            }
        }
        result = 0
    case 1:
        collectUARules(collector: &collector, session: session, frozenCache: &frozenCache, ws: &ws, pass: &pass, filterSpan: filterSpan)
        result = 0
    case 2:
        ws.clearMatched()
        collectOriginRules(collector: &collector, session: session, frozenCache: &frozenCache, ws: &ws, pass: &pass, filterSpan: filterSpan, origin: .author)
        if ws.hasMatchedRules {
            ws.sortMatched()
            transferMatchedRules(collector: &collector, ws: &ws, origin: .author)
        }
        result = 0
    case 3:
        if hasAnyUserStyle {
            ws.clearMatched()
            collectOriginRules(collector: &collector, session: session, frozenCache: &frozenCache, ws: &ws, pass: &pass, filterSpan: filterSpan, origin: .user)
            if ws.hasMatchedRules {
                ws.sortMatched()
                transferMatchedRules(collector: &collector, ws: &ws, origin: .user)
            }
        }
        result = 0
    case 4:
        if hasAnyQuirkStyle {
            ws.clearMatched()
            collectOriginRules(collector: &collector, session: session, frozenCache: &frozenCache, ws: &ws, pass: &pass, filterSpan: filterSpan, origin: .quirk)
            if ws.hasMatchedRules {
                ws.sortMatched()
                transferMatchedRules(collector: &collector, ws: &ws, origin: .quirk)
            }
        }
        result = 0
    case 5:
        ws.clearMatched()
        collectOriginRules(collector: &collector, session: session, frozenCache: &frozenCache, ws: &ws, pass: &pass, filterSpan: filterSpan, origin: .author)
        result = ws.hasMatchedRules ? 1 : 0
    default:
        result = 0
    }
    if ws.usingMatchedOverflow || ws.buffers.hasScratchToReset {
        ws.resetAfterElement()
    }
    session.frozenCache = consume frozenCache
    session.buffers = (consume ws).takeBuffers()
    return result
}

/// Stack-scoped list of matched `@page` rule indices for `PageRuleCollector::matchAllPageRules`.
@_expose(Cxx)
final class SwiftPageMatchList {
    fileprivate var matchedIndices: [UInt32] = []

    @_expose(Cxx)
    init() {}

    @_expose(Cxx)
    func count() -> UInt32 {
        UInt32(matchedIndices.count)
    }

    @_expose(Cxx)
    func indexAt(_ pos: UInt32) -> UInt32 {
        let idx = Int(pos)
        return idx < matchedIndices.count ? matchedIndices[idx] : 0
    }
}

/// Evaluates and sorts `@page` rules in `rsObj` for `(pageIndex, isAnyLeftToRight)` into `matchList`, returning matched count.
@_expose(Cxx)
func pageRuleCollectorBeginMatch(
    _ matchList: borrowing SwiftPageMatchList,
    _ rsObj: borrowing SwiftRuleSetObject,
    _ pageIndex: Int32,
    _ isAnyLeftToRight: Bool
) -> UInt32 {
    matchList.matchedIndices.removeAll(keepingCapacity: true)
    let pageStorages = rsObj.pageStorages()
    let count = UInt32(pageStorages.count)
    if count == 0 {
        return 0
    }

    let isLeftPage = ((pageIndex &+ (!isAnyLeftToRight ? 1 : 0)) % 2) != 0
    let isFirstPage = pageIndex == 0
    let pageName = makeAtomString("")

    var matched: [(index: UInt32, specificity: UInt32, order: UInt32)] = []
    matched.reserveCapacity(Int(count))
    var orderCounter: UInt32 = 0
    var idx: UInt32 = 0
    while idx < count {
        if let storage = pageStorages[Int(idx)], storage.recordCount() > 0 {
            let (matches, specificity, _) = cssSelectorEvaluatePageCompound(
                storage,
                startIndex: 0,
                checkMatch: true,
                isLeftPage: isLeftPage,
                isFirstPage: isFirstPage,
                pageName: pageName
            )
            if matches {
                matched.append((idx, specificity, orderCounter))
                orderCounter &+= 1
            }
        } else {
            matched.append((idx, 0, orderCounter))
            orderCounter &+= 1
        }
        idx &+= 1
    }
    matched.sort { lhs, rhs in
        if lhs.specificity != rhs.specificity {
            return lhs.specificity < rhs.specificity
        }
        return lhs.order < rhs.order
    }
    matchList.matchedIndices.reserveCapacity(matched.count)
    for item in matched {
        matchList.matchedIndices.append(item.index)
    }
    return UInt32(matchList.matchedIndices.count)
}
