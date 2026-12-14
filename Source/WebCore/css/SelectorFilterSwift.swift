// Copyright (C) 1999 Lars Knoll (knoll@kde.org)
//           (C) 2004-2005 Allan Sandfeld Jensen (kde@carewolf.com)
// Copyright (C) 2006, 2007 Nicholas Shanks (webkit@nickshanks.com)
// Copyright (C) 2005-2026 Apple Inc. All rights reserved.
// Copyright (C) 2007 Alexey Proskuryakov <ap@webkit.org>
// Copyright (C) 2007, 2008 Eric Seidel <eric@webkit.org>
// Copyright (C) 2008, 2009 Torch Mobile Inc. All rights reserved. (http://www.torchmobile.com/)
// Copyright (c) 2011, Code Aurora Forum. All rights reserved.
// Copyright (C) Research In Motion Limited 2011. All rights reserved.
// Copyright (C) 2012 Google Inc. All rights reserved.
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
internal import WebCore_Private.Core.SelectorFilter
internal import wtf.Core.Stopwatch

#if canImport(JavaScriptCore_Private)
internal import JavaScriptCore_Private.Cxx.Snippet
internal import JavaScriptCore_Private.Cxx.DOMJITCallDOMGetterSnippet
internal import JavaScriptCore_Private.Cxx.WasmInstanceAnchor
internal import JavaScriptCore_Private.Cxx.WasmCalleeGroup
internal import JavaScriptCore_Private.Cxx.WasmModule
internal import JavaScriptCore_Private.Cxx.WasmModuleDebugInfo
#endif

private let bloomKeyBits: UInt32 = 12
let bloomTableSize: Int = 1 << 12
let bloomKeyMask: UInt32 = (1 << 12) - 1
let bloomGoldenRatioHash: UInt32 = 0x9e37_79b9
private let bloomMaxCount: UInt8 = 255

private let tagNameSalt: UInt32 = 13
private let idSalt: UInt32 = 17
private let classSalt: UInt32 = 19
private let attributeSalt: UInt32 = 23
private let hoverSalt: UInt32 = 101

private struct FixedUniqueHash4 {
    var h0: UInt32 = 0
    var h1: UInt32 = 0
    var h2: UInt32 = 0
    var h3: UInt32 = 0
    var count: Int = 0

    @inline(always)
    mutating func appendUnique(_ hash: UInt32) {
        if count >= 4 {
            return
        }
        if (count > 0 && h0 == hash)
            || (count > 1 && h1 == hash)
            || (count > 2 && h2 == hash)
        {
            return
        }
        switch count {
        case 0: h0 = hash
        case 1: h1 = hash
        case 2: h2 = hash
        default: h3 = hash
        }
        count &+= 1
    }

    @inline(always)
    func value(at index: Int) -> UInt32 {
        switch index {
        case 0: return h0
        case 1: return h1
        case 2: return h2
        default: return h3
        }
    }
}

private struct InlineSelectorHashBuckets {
    var ids = FixedUniqueHash4()
    var classes = FixedUniqueHash4()
    var tags = FixedUniqueHash4()
    var attributes = FixedUniqueHash4()
}

private struct CollectedSelectorHashBuckets {
    var ids: [UInt32] = []
    var classes: [UInt32] = []
    var tags: [UInt32] = []
    var attributes: [UInt32] = []
}

private func isStarAtom(_ atom: WTF.AtomString) -> Bool {
    WebCore.isStarAtomString(atom)
}

private func collectSimpleRecordHashInline(
    _ buckets: inout InlineSelectorHashBuckets,
    _ record: WebCore.CSSSelectorRecord,
    _ storage: borrowing WebCore.CSSSelectorListStorage
) {
    let matchId = WebCore.CSSSelector.Match.Id.rawValue
    let matchClass = WebCore.CSSSelector.Match.Class.rawValue
    let matchTag = WebCore.CSSSelector.Match.Tag.rawValue
    let matchExact = WebCore.CSSSelector.Match.Exact.rawValue
    let matchSet = WebCore.CSSSelector.Match.Set.rawValue
    let matchList = WebCore.CSSSelector.Match.List.rawValue
    let matchHyphen = WebCore.CSSSelector.Match.Hyphen.rawValue
    let matchContain = WebCore.CSSSelector.Match.Contain.rawValue
    let matchBegin = WebCore.CSSSelector.Match.Begin.rawValue
    let matchEnd = WebCore.CSSSelector.Match.End.rawValue
    let matchPseudoClass = WebCore.CSSSelector.Match.PseudoClass.rawValue

    switch record.match {
    case matchId:
        let value = storage.atomAt(record.primaryIndex)
        if !value.isEmpty() {
            buckets.ids.appendUnique(value.existingHash() &* idSalt)
        }
    case matchClass:
        let value = storage.atomAt(record.primaryIndex)
        if !value.isEmpty() {
            buckets.classes.appendUnique(value.existingHash() &* classSalt)
        }
    case matchTag:
        let tagLower = WebCore.qualifiedNameLocalNameLowercaseCopy(storage.qnameAt(record.primaryIndex))
        if !isStarAtom(tagLower) {
            buckets.tags.appendUnique(tagLower.existingHash() &* tagNameSalt)
        }
    case matchExact, matchSet, matchList, matchHyphen, matchContain, matchBegin, matchEnd:
        if (record.flags & WebCore.CSSSelectorRecord.flagIsEquivalentToClass) != 0 {
            let value = storage.atomAt(record.auxIndex)
            buckets.classes.appendUnique(value.existingHash() &* classSalt)
            return
        }
        let attrLower = WebCore.qualifiedNameLocalNameLowercaseCopy(storage.qnameAt(record.primaryIndex))
        if !WebCore.isSelectorFilterExcludedAttribute(attrLower) {
            buckets.attributes.appendUnique(attrLower.existingHash() &* attributeSalt)
        }
    case matchPseudoClass:
        let pseudoIs = WebCore.CSSSelectorPseudoClass.Is.rawValue
        let pseudoWhere = WebCore.CSSSelectorPseudoClass.Where.rawValue
        if record.pseudoType == pseudoIs || record.pseudoType == pseudoWhere,
            record.auxIndex != WebCore.CSSSelectorRecord.noIndex,
            let sublist = storage.sublistAt(storage.rarePayloadAt(record.auxIndex).sublistIndex)
        {
            let subCount = sublist.recordCount()
            var complexCount = 0
            var idx: UInt32 = 0
            while idx < subCount {
                if (sublist.recordAt(idx).flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0 {
                    complexCount &+= 1
                    if complexCount > 1 {
                        break
                    }
                }
                idx &+= 1
            }
            if complexCount == 1 {
                collectComplexRecordHashesInline(&buckets, sublist, startIndex: 0, includeRightmost: true)
            }
        }
    default:
        break
    }
}

private func collectComplexRecordHashesInline(
    _ buckets: inout InlineSelectorHashBuckets,
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    startIndex: UInt32,
    includeRightmost: Bool
) {
    let count = storage.recordCount()
    guard startIndex < count else { return }

    let relSubselector = WebCore.CSSSelector.Relation.Subselector.rawValue
    let relDescendant = WebCore.CSSSelector.Relation.DescendantSpace.rawValue
    let relChild = WebCore.CSSSelector.Relation.Child.rawValue

    var index = startIndex
    var relation = relSubselector
    var skipOverSubselectors = false

    if !includeRightmost {
        let firstRecord = storage.recordAt(startIndex)
        if (firstRecord.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0 {
            return
        }
        relation = firstRecord.relation
        skipOverSubselectors = true
        index = startIndex &+ 1
    }

    while index < count {
        let record = storage.recordAt(index)
        switch relation {
        case relSubselector:
            if !skipOverSubselectors {
                collectSimpleRecordHashInline(&buckets, record, storage)
            }
        case relDescendant, relChild:
            skipOverSubselectors = false
            collectSimpleRecordHashInline(&buckets, record, storage)
        default:
            skipOverSubselectors = true
        }
        relation = record.relation
        let isFirst = (record.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0
        index &+= 1
        if isFirst {
            break
        }
    }
}

private func collectSimpleRecordHash(
    _ buckets: inout CollectedSelectorHashBuckets,
    _ record: WebCore.CSSSelectorRecord,
    _ storage: borrowing WebCore.CSSSelectorListStorage
) {
    let matchId = WebCore.CSSSelector.Match.Id.rawValue
    let matchClass = WebCore.CSSSelector.Match.Class.rawValue
    let matchTag = WebCore.CSSSelector.Match.Tag.rawValue
    let matchExact = WebCore.CSSSelector.Match.Exact.rawValue
    let matchSet = WebCore.CSSSelector.Match.Set.rawValue
    let matchList = WebCore.CSSSelector.Match.List.rawValue
    let matchHyphen = WebCore.CSSSelector.Match.Hyphen.rawValue
    let matchContain = WebCore.CSSSelector.Match.Contain.rawValue
    let matchBegin = WebCore.CSSSelector.Match.Begin.rawValue
    let matchEnd = WebCore.CSSSelector.Match.End.rawValue
    let matchPseudoClass = WebCore.CSSSelector.Match.PseudoClass.rawValue

    switch record.match {
    case matchId:
        let value = storage.atomAt(record.primaryIndex)
        if !value.isEmpty() {
            buckets.ids.append(value.existingHash() &* idSalt)
        }
    case matchClass:
        let value = storage.atomAt(record.primaryIndex)
        if !value.isEmpty() {
            buckets.classes.append(value.existingHash() &* classSalt)
        }
    case matchTag:
        let tagLower = WebCore.qualifiedNameLocalNameLowercaseCopy(storage.qnameAt(record.primaryIndex))
        if !isStarAtom(tagLower) {
            buckets.tags.append(tagLower.existingHash() &* tagNameSalt)
        }
    case matchExact, matchSet, matchList, matchHyphen, matchContain, matchBegin, matchEnd:
        if (record.flags & WebCore.CSSSelectorRecord.flagIsEquivalentToClass) != 0 {
            let value = storage.atomAt(record.auxIndex)
            buckets.classes.append(value.existingHash() &* classSalt)
            return
        }
        let attrLower = WebCore.qualifiedNameLocalNameLowercaseCopy(storage.qnameAt(record.primaryIndex))
        if !WebCore.isSelectorFilterExcludedAttribute(attrLower) {
            buckets.attributes.append(attrLower.existingHash() &* attributeSalt)
        }
    case matchPseudoClass:
        let pseudoIs = WebCore.CSSSelectorPseudoClass.Is.rawValue
        let pseudoWhere = WebCore.CSSSelectorPseudoClass.Where.rawValue
        if record.pseudoType == pseudoIs || record.pseudoType == pseudoWhere,
            record.auxIndex != WebCore.CSSSelectorRecord.noIndex,
            let sublist = storage.sublistAt(storage.rarePayloadAt(record.auxIndex).sublistIndex)
        {
            // Single-argument :is() / :where(): count complex selectors in sublist.
            let subCount = sublist.recordCount()
            var complexCount = 0
            var idx: UInt32 = 0
            while idx < subCount {
                if (sublist.recordAt(idx).flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0 {
                    complexCount += 1
                    if complexCount > 1 {
                        break
                    }
                }
                idx &+= 1
            }
            if complexCount == 1 {
                collectComplexRecordHashes(&buckets, sublist, startIndex: 0, includeRightmost: true)
            }
        }
    default:
        break
    }
}

private func collectComplexRecordHashes(
    _ buckets: inout CollectedSelectorHashBuckets,
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    startIndex: UInt32,
    includeRightmost: Bool
) {
    let count = storage.recordCount()
    guard startIndex < count else { return }

    let relSubselector = WebCore.CSSSelector.Relation.Subselector.rawValue
    let relDescendant = WebCore.CSSSelector.Relation.DescendantSpace.rawValue
    let relChild = WebCore.CSSSelector.Relation.Child.rawValue

    var index = startIndex
    var relation = relSubselector
    var skipOverSubselectors = false

    if !includeRightmost {
        let firstRecord = storage.recordAt(startIndex)
        if (firstRecord.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0 {
            return
        }
        relation = firstRecord.relation
        skipOverSubselectors = true
        index = startIndex &+ 1
    }

    while index < count {
        let record = storage.recordAt(index)
        switch relation {
        case relSubselector:
            if !skipOverSubselectors {
                collectSimpleRecordHash(&buckets, record, storage)
            }
        case relDescendant, relChild:
            skipOverSubselectors = false
            collectSimpleRecordHash(&buckets, record, storage)
        default:
            skipOverSubselectors = true
        }
        relation = record.relation
        let isFirst = (record.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0
        index &+= 1
        if isFirst {
            break
        }
    }
}

/// Tests whether any non-zero selector hash in `hashes` is absent from the 4096-entry counting Bloom filter `filterBytes`.
///
/// `filterBytes` is `SelectorFilter::m_ancestorIdentifierFilter` (`std::array<uint8_t, 4096>`) and `hashes` is the
/// caller's fixed `std::array<unsigned, 4>`, both owned by their C++ callers and staying allocated at their full
/// lengths for the synchronous call. Nothing writes either buffer during the call (this function calls no C++), and
/// `UInt8` and `UInt32` have no invalid bit patterns.
/// FIXME: (rdar://186723514) Receive Span parameters directly once @_expose(Cxx) supports them.
@_expose(Cxx)
func selectorFilterFastReject(
    _ filterBytes: WebCore.CSSSelectorUInt8Span,
    _ hashes: WebCore.CSSSelectorUInt32Span
) -> Bool {
    let table = unsafe Span(_unsafeCxxSpan: filterBytes)
    let hashSpan = unsafe Span(_unsafeCxxSpan: hashes)
    guard table.count >= bloomTableSize else { return false }

    for i in hashSpan.indices {
        let hash = hashSpan[i]
        if hash == 0 {
            return false
        }
        let first = Int(hash & bloomKeyMask)
        let second = Int((hash >> 12) & bloomKeyMask)
        if table[first] == 0 || table[second] == 0 {
            return true
        }
    }
    return false
}

/// Increments the 8-bit saturating counters in `filterBytes` for every hash in `hashes`.
///
/// `filterBytes` is `SelectorFilter::m_ancestorIdentifierFilter` (`std::array<uint8_t, 4096>`) and `hashes` is
/// `ParentStackFrame::identifierHashes` (`Vector<unsigned, 4>`), both owned by `SelectorFilter` and staying allocated
/// at their lengths for the synchronous call. Nothing else reads or writes `filterBytes` and nothing writes `hashes`
/// during the call (this function calls no C++), `UInt8` and `UInt32` have no invalid bit patterns, and `filterBytes`
/// and `hashes` are distinct member and frame allocations that do not overlap.
/// FIXME: (rdar://186723514) Receive MutableSpan and Span parameters directly once @_expose(Cxx) supports them.
@_expose(Cxx)
func selectorFilterAddHashes(
    _ filterBytes: WebCore.CSSSelectorMutableUInt8Span,
    _ hashes: WebCore.CSSSelectorUInt32Span
) {
    var table = unsafe MutableSpan(_unsafeCxxSpan: filterBytes)
    let hashSpan = unsafe Span(_unsafeCxxSpan: hashes)
    guard table.count >= bloomTableSize else { return }

    for i in hashSpan.indices {
        let hash = hashSpan[i]
        let first = Int(hash & bloomKeyMask)
        let second = Int((hash >> 12) & bloomKeyMask)
        if table[first] < bloomMaxCount {
            table[first] &+= 1
        }
        if table[second] < bloomMaxCount {
            table[second] &+= 1
        }
    }
}

/// Decrements non-saturated 8-bit counters in `filterBytes` for every hash in `hashes`.
///
/// `filterBytes` is `SelectorFilter::m_ancestorIdentifierFilter` (`std::array<uint8_t, 4096>`) and `hashes` is
/// `ParentStackFrame::identifierHashes` (`Vector<unsigned, 4>`), both owned by `SelectorFilter` and staying allocated
/// at their lengths for the synchronous call. Nothing else reads or writes `filterBytes` and nothing writes `hashes`
/// during the call (this function calls no C++), `UInt8` and `UInt32` have no invalid bit patterns, and `filterBytes`
/// and `hashes` are distinct member and frame allocations that do not overlap.
/// FIXME: (rdar://186723514) Receive MutableSpan and Span parameters directly once @_expose(Cxx) supports them.
@_expose(Cxx)
func selectorFilterRemoveHashes(
    _ filterBytes: WebCore.CSSSelectorMutableUInt8Span,
    _ hashes: WebCore.CSSSelectorUInt32Span
) {
    var table = unsafe MutableSpan(_unsafeCxxSpan: filterBytes)
    let hashSpan = unsafe Span(_unsafeCxxSpan: hashes)
    guard table.count >= bloomTableSize else { return }

    for i in hashSpan.indices {
        let hash = hashSpan[i]
        let first = Int(hash & bloomKeyMask)
        let second = Int((hash >> 12) & bloomKeyMask)
        if table[first] > 0 && table[first] < bloomMaxCount {
            table[first] &-= 1
        }
        if table[second] > 0 && table[second] < bloomMaxCount {
            table[second] &-= 1
        }
    }
}

private func addElementToHasFilter(
    _ words: inout MutableSpan<UInt32>,
    _ cursor: WebCore.ElementCursor
) {
    func put(_ h: UInt32, _ isHovered: Bool, _ words: inout MutableSpan<UInt32>) {
        let m1 = Int(h & bloomKeyMask)
        words[m1 >> 5] |= 1 << (m1 & 31)
        let m2 = Int((h >> 12) & bloomKeyMask)
        words[m2 >> 5] |= 1 << (m2 & 31)
        if isHovered {
            let s = h &* hoverSalt
            let s1 = Int(s & bloomKeyMask)
            words[s1 >> 5] |= 1 << (s1 & 31)
            let s2 = Int((s >> 12) & bloomKeyMask)
            words[s2 >> 5] |= 1 << (s2 & 31)
        }
    }
    let ff = cursor.fastFlags()
    let isHovered = (cursor.quickFlags() & 128) != 0
    put(WebCore.cursorFilterHash(cursor, 0, 0) &* tagNameSalt, isHovered, &words)
    if (ff & 1) != 0 {
        let idHash = WebCore.cursorFilterHash(cursor, 1, 0)
        if idHash != 0 {
            put(idHash &* idSalt, isHovered, &words)
        }
    }
    if (ff & 2) != 0 {
        let classCount = WebCore.cursorFilterHash(cursor, 2, 0)
        var i: UInt32 = 0
        while i < classCount {
            put(WebCore.cursorFilterHash(cursor, 3, i) &* classSalt, isHovered, &words)
            i &+= 1
        }
    }
    if (ff & 4) != 0 {
        let attrCount = WebCore.cursorFilterHash(cursor, 4, 0)
        var attrIndex: UInt32 = 0
        while attrIndex < attrCount {
            let attrHash = WebCore.cursorFilterHash(cursor, 5, attrIndex)
            if attrHash != 0 {
                put(attrHash &* attributeSalt, isHovered, &words)
            }
            attrIndex &+= 1
        }
    }
}

/// Populates the 128-word `:has()` Bloom filter `filterWords` starting from `firstChild` across its siblings or subtree.
///
/// `filterWords` is `HasSelectorFilter::m_filter` (`std::array<uint32_t, 128>`), owned by `HasSelectorFilter`'s
/// constructor and staying allocated at its 128-word length for the synchronous call. Nothing else reads or writes
/// `filterWords` during the call, including the read-only C++ DOM traversal and element/attribute snapshot accessors
/// Swift invokes on `firstChild`'s parent subtree, `UInt32` has no invalid bit patterns, and `filterWords` does not
/// overlap the DOM.
/// FIXME: (rdar://186723514) Receive MutableSpan directly once @_expose(Cxx) supports it.
@_expose(Cxx)
func hasSelectorFilterBuild(
    _ filterWords: WebCore.CSSSelectorMutableUInt32Span,
    _ firstChild: WebCore.Element,
    _ childrenOnly: Bool
) {
    var words = unsafe MutableSpan(_unsafeCxxSpan: filterWords)
    guard words.count >= 128 else { return }
    let firstCursor = WebCore.makeElementCursor(firstChild)
    let root = firstCursor.parentElement()
    var cur = firstCursor
    while !cur.isNull() {
        addElementToHasFilter(&words, cur)
        cur = childrenOnly ? cur.nextElementSibling() : cur.step(root, 4)
    }
}

/// Tests whether `key` is absent from the 128-word `:has()` Bloom filter `filterWords`.
///
/// `filterWords` is `HasSelectorFilter::m_filter` (`std::array<uint32_t, 128>`), owned by the active
/// `HasSelectorFilter` and staying allocated at its 128-word length for the synchronous call. Nothing writes
/// `filterWords` during the call (this function calls no C++), and `UInt32` has no invalid bit patterns.
/// FIXME: (rdar://186723514) Receive Span directly once @_expose(Cxx) supports it.
@_expose(Cxx)
func hasSelectorFilterReject(
    _ filterWords: WebCore.CSSSelectorUInt32Span,
    _ key: UInt32
) -> Bool {
    let words = unsafe Span(_unsafeCxxSpan: filterWords)
    if key == 0 || words.count < 128 {
        return false
    }
    let k1 = key & bloomKeyMask
    let k2 = (key >> 12) & bloomKeyMask
    let bit1 = (words[Int(k1 >> 5)] & (1 << (k1 & 31))) != 0
    let bit2 = (words[Int(k2 >> 5)] & (1 << (k2 & 31))) != 0
    return !(bit1 && bit2)
}

/// Computes `HasSelectorFilter::makeKey` for the leading compound of `storage` starting at `startIndex`.
func hasSelectorFilterMakeKeyForStorage(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ startIndex: UInt32
) -> UInt32 {
    let count = storage.recordCount()
    guard startIndex < count else { return 0 }

    var buckets = InlineSelectorHashBuckets()
    var hasHoverInCompound = false
    let matchPseudoClass = WebCore.CSSSelector.Match.PseudoClass.rawValue
    let pseudoHover = WebCore.CSSSelectorPseudoClass.Hover.rawValue
    let relSubselector = WebCore.CSSSelector.Relation.Subselector.rawValue

    var index = startIndex
    while index < count {
        let record = storage.recordAt(index)
        if record.match == matchPseudoClass && record.pseudoType == pseudoHover {
            hasHoverInCompound = true
        }
        collectSimpleRecordHashInline(&buckets, record, storage)
        if buckets.ids.count > 0 {
            break
        }
        if record.relation != relSubselector || (record.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0 {
            break
        }
        index &+= 1
    }

    let hash: UInt32
    if buckets.ids.count > 0 {
        hash = buckets.ids.h0
    } else if buckets.classes.count > 0 {
        hash = buckets.classes.h0
    } else if buckets.attributes.count > 0 {
        hash = buckets.attributes.h0
    } else if buckets.tags.count > 0 {
        hash = buckets.tags.h0
    } else {
        return 0
    }
    return hasHoverInCompound ? (hash &* hoverSalt) : hash
}

/// Returns `(1 << 32) | UInt64(hash)` for `index` in `bucket` (`0` = IDs, `1` = classes, `2` = tags, `3` = attributes), or `0` when out of range.
@_expose(Cxx)
func selectorFilterTestingHashAt(
    _ storage: WebCore.CSSSelectorListStorage,
    _ startIndex: UInt32,
    _ bucket: UInt8,
    _ index: UInt32
) -> UInt64 {
    var buckets = CollectedSelectorHashBuckets()
    collectComplexRecordHashes(&buckets, storage, startIndex: startIndex, includeRightmost: false)
    let source: [UInt32]
    switch bucket {
    case 0:
        source = buckets.ids
    case 1:
        source = buckets.classes
    case 2:
        source = buckets.tags
    case 3:
        source = buckets.attributes
    default:
        return 0
    }
    let i = Int(index)
    guard i < source.count else {
        return 0
    }
    return (1 << 32) | UInt64(source[i])
}

/// Yields every Bloom-filter identifier hash for `element` in a single linear pass (`O(1 + C + A)`).
func forEachElementSelectorFilterHash(
    _ element: borrowing WebCore.Element,
    _ body: (UInt32) -> Void
) {
    let cursor = WebCore.makeElementCursor(element)
    let ff = cursor.fastFlags()
    body(WebCore.cursorFilterHash(cursor, 0, 0) &* tagNameSalt)

    if (ff & 1) != 0 {
        let idHash = WebCore.cursorFilterHash(cursor, 1, 0)
        if idHash != 0 {
            body(idHash &* idSalt)
        }
    }

    if (ff & 2) != 0 {
        let classCount = WebCore.cursorFilterHash(cursor, 2, 0)
        var i: UInt32 = 0
        while i < classCount {
            body(WebCore.cursorFilterHash(cursor, 3, i) &* classSalt)
            i &+= 1
        }
    }

    if (ff & 4) != 0 {
        let attrCount = WebCore.cursorFilterHash(cursor, 4, 0)
        var attrIndex: UInt32 = 0
        while attrIndex < attrCount {
            let attrHash = WebCore.cursorFilterHash(cursor, 5, attrIndex)
            if attrHash != 0 {
                body(attrHash &* attributeSalt)
            }
            attrIndex &+= 1
        }
    }
}

/// Collects all Bloom-filter identifier hashes for `element` into `out` in a single pass and returns the total hash count.
///
/// When the returned count exceeds `out`'s length, the first `out.count` hashes are written and the caller can resize
/// its destination buffer to the returned count and call again.
///
/// `out` is a caller-owned stack array or `ParentStackFrame::identifierHashes` buffer in
/// `SelectorFilter::collectElementIdentifierHashes`, staying allocated at its length for the synchronous call. Nothing
/// else reads or writes `out` during the call, including the read-only C++ element and attribute accessors invoked on
/// `element`, `UInt32` has no invalid bit patterns, and `out` does not overlap `element` or its attribute storage.
/// FIXME: (rdar://186723514) Receive MutableSpan directly once @_expose(Cxx) supports it.
@_expose(Cxx)
func selectorFilterCollectElementHashes(
    _ element: borrowing WebCore.Element,
    _ out: WebCore.CSSSelectorMutableUInt32Span
) -> UInt32 {
    var outSpan = unsafe MutableSpan(_unsafeCxxSpan: out)
    let capacity = outSpan.count
    let cursor = WebCore.makeElementCursor(element)
    let ff = cursor.fastFlags()

    let tagHash = WebCore.cursorFilterHash(cursor, 0, 0) &* tagNameSalt
    if capacity > 0 {
        outSpan[0] = tagHash
    }
    var total: UInt32 = 1

    if (ff & 1) != 0 {
        let idHash = WebCore.cursorFilterHash(cursor, 1, 0)
        if idHash != 0 {
            let writeIndex = Int(total)
            if writeIndex < capacity {
                outSpan[writeIndex] = idHash &* idSalt
            }
            total &+= 1
        }
    }

    if (ff & 2) != 0 {
        let classCount = WebCore.cursorFilterHash(cursor, 2, 0)
        var i: UInt32 = 0
        while i < classCount {
            let writeIndex = Int(total)
            if writeIndex < capacity {
                outSpan[writeIndex] = WebCore.cursorFilterHash(cursor, 3, i) &* classSalt
            }
            total &+= 1
            i &+= 1
        }
    }

    if (ff & 4) != 0 {
        let attrCount = WebCore.cursorFilterHash(cursor, 4, 0)
        var attrIndex: UInt32 = 0
        while attrIndex < attrCount {
            let attrHash = WebCore.cursorFilterHash(cursor, 5, attrIndex)
            if attrHash != 0 {
                let writeIndex = Int(total)
                if writeIndex < capacity {
                    outSpan[writeIndex] = attrHash &* attributeSalt
                }
                total &+= 1
            }
            attrIndex &+= 1
        }
    }

    return total
}
