// Copyright (C) 1999 Lars Knoll (knoll@kde.org)
//           (C) 2004-2005 Allan Sandfeld Jensen (kde@carewolf.com)
// Copyright (C) 2006, 2007 Nicholas Shanks (webkit@nickshanks.com)
// Copyright (C) 2003-2026 Apple Inc. All rights reserved.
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

internal import WebCore_Private.Core.CSSParserSwiftState
internal import WebCore_Private.Core.CSSSelector
internal import WebCore_Private.Core.CSSSelectorDOMAccessors
internal import WebCore_Private.Core.CSSSelectorList
internal import WebCore_Private.Core.CSSSelectorSwiftInterop
internal import WebCore_Private.Core.PropertyAllowlist
internal import WebCore_Private.Core.QualifiedName
internal import WebCore_Private.Core.RuleData
internal import WebCore_Private.Core.RuleFeature
internal import wtf.Core.Stopwatch

#if canImport(JavaScriptCore_Private)
internal import JavaScriptCore_Private.Cxx.Snippet
internal import JavaScriptCore_Private.Cxx.DOMJITCallDOMGetterSnippet
internal import JavaScriptCore_Private.Cxx.WasmInstanceAnchor
internal import JavaScriptCore_Private.Cxx.WasmCalleeGroup
internal import JavaScriptCore_Private.Cxx.WasmModule
internal import JavaScriptCore_Private.Cxx.WasmModuleDebugInfo
#endif

private let rfSpecificityClassA: UInt32 = 0x010000
private let rfSpecificityClassB: UInt32 = 0x000100
private let rfSpecificityClassC: UInt32 = 0x000001

private let rfTagNameSalt: UInt32 = 13
private let rfIdSalt: UInt32 = 17
private let rfClassSalt: UInt32 = 19
private let rfAttributeSalt: UInt32 = 23

enum SelectorLinkMatchMask {
    static let matchDefault: UInt32 = 0
    static let matchLink: UInt32 = 1
    static let matchVisited: UInt32 = 2
    static let matchAll: UInt32 = 3
}

struct RuleFeatureAtomCache {}

@inline(always)
func rfQNameLocal(_ q: borrowing WebCore.QualifiedName) -> WTF.AtomString {
    WebCore.qualifiedNameAtom(q, 0)
}

@inline(always)
func rfQNameLower(_ q: borrowing WebCore.QualifiedName) -> WTF.AtomString {
    WebCore.qualifiedNameAtom(q, 1)
}

@inline(always)
func rfQNamePrefix(_ q: borrowing WebCore.QualifiedName) -> WTF.AtomString {
    WebCore.qualifiedNameAtom(q, 2)
}

@inline(always)
func rfQNameNS(_ q: borrowing WebCore.QualifiedName) -> WTF.AtomString {
    WebCore.qualifiedNameAtom(q, 3)
}

@inline(always)
func rfIsStarAtom(_ atom: borrowing WTF.AtomString) -> Bool {
    if atom.length() == 1 {
        return atom[0] == 0x2A
    }
    return false
}

@inline(always)
func rfIsAnyQName(_ q: borrowing WebCore.QualifiedName) -> Bool {
    let local = rfQNameLocal(q)
    guard rfIsStarAtom(local) else {
        return false
    }
    let prefix = rfQNamePrefix(q)
    guard prefix.isNull() else {
        return false
    }
    let ns = rfQNameNS(q)
    return rfIsStarAtom(ns)
}

@inline(always)
func rfIsExcludedAttr(_ name: borrowing WTF.AtomString) -> Bool {
    switch name.length() {
    case 2:
        if name[0] == 0x69 {
            return name[1] == 0x64
        }
        return false
    case 5:
        let c0 = name[0]
        if c0 == 0x63 {
            if name[1] != 0x6C { return false }
            if name[2] != 0x61 { return false }
            if name[3] != 0x73 { return false }
            return name[4] == 0x73
        }
        if c0 == 0x73 {
            if name[1] != 0x74 { return false }
            if name[2] != 0x79 { return false }
            if name[3] != 0x6C { return false }
            return name[4] == 0x65
        }
        return false
    default:
        return false
    }
}

@inline(always)
func selectorFollowingInCompoundSpan(
    _ records: Span<WebCore.CSSSelectorRecord>,
    _ index: UInt32
) -> UInt32? {
    let count = UInt32(truncatingIfNeeded: records.count)
    guard index < count else { return nil }
    let record = records[Int(index)]
    if record.relation != WebCore.CSSSelector.Relation.Subselector.rawValue {
        return nil
    }
    if (record.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0 {
        return nil
    }
    let next = index &+ 1
    return next < count ? next : nil
}

@inline(always)
func selectorPrecedingInComplexSpan(
    _ records: Span<WebCore.CSSSelectorRecord>,
    _ index: UInt32
) -> UInt32? {
    let count = UInt32(truncatingIfNeeded: records.count)
    guard index < count else { return nil }
    let record = records[Int(index)]
    if (record.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0 {
        return nil
    }
    let next = index &+ 1
    return next < count ? next : nil
}

@inline(always)
func selectorLeftmostInCompoundSpan(
    _ records: Span<WebCore.CSSSelectorRecord>,
    _ index: UInt32
) -> UInt32 {
    let relSubselector = WebCore.CSSSelector.Relation.Subselector.rawValue
    var current = index
    while current > 0 {
        let currentRecord = records[Int(current)]
        if (currentRecord.flags & WebCore.CSSSelectorRecord.flagIsLastInComplex) != 0 {
            break
        }
        let prev = current &- 1
        if records[Int(prev)].relation != relSubselector {
            break
        }
        current = prev
    }
    return current
}

@inline(always)
func selectorNextComplexStartSpan(
    _ records: Span<WebCore.CSSSelectorRecord>,
    _ startIndex: UInt32
) -> UInt32 {
    let count = UInt32(truncatingIfNeeded: records.count)
    var index = startIndex
    while index < count {
        let flags = records[Int(index)].flags
        index &+= 1
        if (flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0 {
            break
        }
    }
    return index
}

@inline(always)
func ruleFeatureAtomEqualsASCII(_ atom: borrowing WTF.AtomString, _ ascii: Swift.String) -> Bool {
    let utf8 = ascii.utf8
    let length = atom.length()
    guard Int(length) == utf8.count else {
        return false
    }
    var idx = utf8.startIndex
    var i: UInt32 = 0
    while i < length {
        if atom[i] != UInt16(utf8[idx]) {
            return false
        }
        utf8.formIndex(after: &idx)
        i &+= 1
    }
    return true
}

func selectorRecordIsAttribute(_ match: UInt8) -> Bool {
    switch match {
    case WebCore.CSSSelector.Match.Exact.rawValue,
        WebCore.CSSSelector.Match.Set.rawValue,
        WebCore.CSSSelector.Match.List.rawValue,
        WebCore.CSSSelector.Match.Hyphen.rawValue,
        WebCore.CSSSelector.Match.Contain.rawValue,
        WebCore.CSSSelector.Match.Begin.rawValue,
        WebCore.CSSSelector.Match.End.rawValue:
        return true
    default:
        return false
    }
}

func selectorRecordIsEquivalentToClass(_ record: WebCore.CSSSelectorRecord) -> Bool {
    (record.flags & WebCore.CSSSelectorRecord.flagIsEquivalentToClass) != 0
}

func selectorRecordIsHostPseudoClass(_ record: WebCore.CSSSelectorRecord) -> Bool {
    record.match == WebCore.CSSSelector.Match.PseudoClass.rawValue
        && record.pseudoType == WebCore.CSSSelectorPseudoClass.Host.rawValue
}

func selectorRecordIsHasPseudoClass(_ record: WebCore.CSSSelectorRecord) -> Bool {
    record.match == WebCore.CSSSelector.Match.PseudoClass.rawValue
        && record.pseudoType == WebCore.CSSSelectorPseudoClass.Has.rawValue
}

func selectorPseudoClassIsLogicalCombination(_ pseudoType: UInt8) -> Bool {
    switch pseudoType {
    case WebCore.CSSSelectorPseudoClass.Is.rawValue,
        WebCore.CSSSelectorPseudoClass.Where.rawValue,
        WebCore.CSSSelectorPseudoClass.WebKitAny.rawValue,
        WebCore.CSSSelectorPseudoClass.Not.rawValue,
        WebCore.CSSSelectorPseudoClass.Has.rawValue:
        return true
    default:
        return false
    }
}

func selectorPseudoClassIsRelativeToSiblings(_ pseudoType: UInt8) -> Bool {
    switch pseudoType {
    case WebCore.CSSSelectorPseudoClass.Empty.rawValue,
        WebCore.CSSSelectorPseudoClass.FirstChild.rawValue,
        WebCore.CSSSelectorPseudoClass.FirstOfType.rawValue,
        WebCore.CSSSelectorPseudoClass.LastChild.rawValue,
        WebCore.CSSSelectorPseudoClass.LastOfType.rawValue,
        WebCore.CSSSelectorPseudoClass.OnlyChild.rawValue,
        WebCore.CSSSelectorPseudoClass.OnlyOfType.rawValue,
        WebCore.CSSSelectorPseudoClass.NthChild.rawValue,
        WebCore.CSSSelectorPseudoClass.NthOfType.rawValue,
        WebCore.CSSSelectorPseudoClass.NthLastChild.rawValue,
        WebCore.CSSSelectorPseudoClass.NthLastOfType.rawValue:
        return true
    default:
        return false
    }
}

func selectorPseudoElementIsElementBacked(_ pseudoType: UInt8) -> Bool {
    switch pseudoType {
    case WebCore.CSSSelectorPseudoElement.Part.rawValue,
        WebCore.CSSSelectorPseudoElement.Picker.rawValue,
        WebCore.CSSSelectorPseudoElement.Slotted.rawValue,
        WebCore.CSSSelectorPseudoElement.UserAgentPart.rawValue,
        WebCore.CSSSelectorPseudoElement.UserAgentPartLegacyAlias.rawValue:
        return true
    default:
        let cue = UInt8(WebCore.CSSParserSwiftCuePseudoElement)
        return cue != UInt8(WebCore.CSSParserSwiftNoPseudoElement) && pseudoType == cue
    }
}

func selectorRecordSublist(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ record: WebCore.CSSSelectorRecord
) -> WebCore.CSSSelectorListStorage? {
    let isPseudo =
        record.match == WebCore.CSSSelector.Match.PseudoClass.rawValue
        || record.match == WebCore.CSSSelector.Match.PseudoElement.rawValue
    guard isPseudo, record.auxIndex != WebCore.CSSSelectorRecord.noIndex else {
        return nil
    }
    let payload = storage.rarePayloadAt(record.auxIndex)
    guard payload.sublistIndex != WebCore.CSSSelectorRecord.noIndex else {
        return nil
    }
    return storage.sublistAt(payload.sublistIndex)
}

func selectorRecordMatchingValue(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ record: WebCore.CSSSelectorRecord
) -> WTF.AtomString {
    if selectorRecordIsAttribute(record.match) {
        return storage.atomAt(record.auxIndex)
    }
    return storage.atomAt(record.primaryIndex)
}

func selectorPrecedingInComplexIndex(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ index: UInt32
) -> UInt32? {
    let count = storage.recordCount()
    guard index < count else { return nil }
    let record = storage.recordAt(index)
    if (record.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0 {
        return nil
    }
    let next = index &+ 1
    return next < count ? next : nil
}

func selectorFollowingInCompoundIndex(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ index: UInt32
) -> UInt32? {
    let count = storage.recordCount()
    guard index < count else { return nil }
    let record = storage.recordAt(index)
    if record.relation != WebCore.CSSSelector.Relation.Subselector.rawValue {
        return nil
    }
    if (record.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0 {
        return nil
    }
    let next = index &+ 1
    return next < count ? next : nil
}

func selectorLeftmostInCompoundIndex(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ index: UInt32
) -> UInt32 {
    let relSubselector = WebCore.CSSSelector.Relation.Subselector.rawValue
    var current = index
    while current > 0 {
        let currentRecord = storage.recordAt(current)
        if (currentRecord.flags & WebCore.CSSSelectorRecord.flagIsLastInComplex) != 0 {
            break
        }
        let prev = current &- 1
        if storage.recordAt(prev).relation != relSubselector {
            break
        }
        current = prev
    }
    return current
}

func selectorRightmostInCompoundIndex(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ index: UInt32
) -> UInt32 {
    var current = index
    while let next = selectorFollowingInCompoundIndex(storage, current) {
        current = next
    }
    return current
}

func selectorNextComplexStartIndex(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ startIndex: UInt32
) -> UInt32 {
    let count = storage.recordCount()
    var index = startIndex
    while index < count {
        let record = storage.recordAt(index)
        index &+= 1
        if (record.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0 {
            break
        }
    }
    return index
}

func selectorSublistSingleComplexStart(
    _ storage: borrowing WebCore.CSSSelectorListStorage
) -> Bool {
    let count = storage.recordCount()
    guard count > 0 else { return false }
    var complexCount = 0
    var index: UInt32 = 0
    while index < count {
        if (storage.recordAt(index).flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0 {
            complexCount += 1
            if complexCount > 1 {
                return false
            }
        }
        index &+= 1
    }
    return complexCount == 1
}

/// Summary of rightmost-compound flags used for rule bucketing and fast-path eligibility.
struct RightmostCompoundFlags: BitwiseCopyable, Sendable {
    var hasId: Bool = false
    var hasClass: Bool = false
    var hasTag: Bool = false
    var hasAttribute: Bool = false
    var hasLinkPseudoClass: Bool = false
    var hasFocusPseudoClass: Bool = false
    var hasFocusVisiblePseudoClass: Bool = false
    var hasRootPseudoClass: Bool = false
    var hasHostPseudoClass: Bool = false
    var hasSlottedPseudoElement: Bool = false
    var hasPartPseudoElement: Bool = false
    var hasUserAgentPartPseudoElement: Bool = false
    var hasCuePseudoElement: Bool = false
    var hasHostMatchingInShadowTree: Bool = false
    var disablesSelectorFiltering: Bool = false

    /// Whether the rightmost compound has a concrete ID, class, tag, attribute, or common pseudo-class key rather than matching universally.
    var canCommonlyAffectElements: Bool {
        !(hasId || hasClass || hasTag || hasAttribute || hasLinkPseudoClass || hasFocusPseudoClass
            || hasFocusVisiblePseudoClass || hasRootPseudoClass || hasHostPseudoClass
            || hasSlottedPseudoElement || hasPartPseudoElement || hasUserAgentPartPseudoElement
            || hasCuePseudoElement)
    }
}

/// Pure-Swift representation of `WebCore::Style::RuleData` selector analysis fields, specificity, and identifier hashes.
struct SwiftRuleData: BitwiseCopyable {
    static let maximumSelectorComponentCount: UInt32 = 8192

    var storageSlot: UInt32
    var selectorIndex: UInt16
    var selectorListIndex: UInt16
    var position: UInt32
    var specificity: UInt32
    var matchBasedOnRuleHash: WebCore.Style.MatchBasedOnRuleHash
    var canMatchPseudoElement: Bool
    var linkMatchType: UInt32
    var propertyAllowlistRawValue: UInt8
    var isStartingStyle: WebCore.Style.IsStartingStyle
    var isEnabled: Bool
    var pseudoElementBoxGeneration: UInt8
    var rightmostFlags: RightmostCompoundFlags

    var canCommonlyAffectElements: Bool {
        rightmostFlags.canCommonlyAffectElements
    }
}

private func rfAddSaturatingSpecificity(_ lhs: UInt32, _ rhs: UInt32) -> UInt32 {
    var result = lhs
    for mask: UInt32 in [0xFF0000, 0x00FF00, 0x0000FF] {
        let other = rhs & mask
        if (((result & mask) &+ other) & ~mask) != 0 {
            result |= mask
        } else {
            result &+= other
        }
    }
    return result
}

private func rfMaxSublistSpecificity(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    ignorePseudoElement: Bool
) -> UInt32 {
    let count = storage.recordCount()
    var best: UInt32 = 0
    var index: UInt32 = 0
    while index < count {
        let current = rfComputeComplexSpecificity(storage, startIndex: index, ignorePseudoElement: ignorePseudoElement)
        if current.specificity > best {
            best = current.specificity
        }
        index = current.nextStart
    }
    return best
}

private func rfComputeSimpleSpecificity(
    _ record: WebCore.CSSSelectorRecord,
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    ignorePseudoElement: Bool
) -> UInt32 {
    if (record.flags & WebCore.CSSSelectorRecord.flagIsImplicit) != 0 {
        return 0
    }

    switch record.match {
    case WebCore.CSSSelector.Match.Id.rawValue:
        return rfSpecificityClassA
    case WebCore.CSSSelector.Match.Class.rawValue,
        WebCore.CSSSelector.Match.ClassPrefix.rawValue,
        WebCore.CSSSelector.Match.Exact.rawValue,
        WebCore.CSSSelector.Match.Set.rawValue,
        WebCore.CSSSelector.Match.List.rawValue,
        WebCore.CSSSelector.Match.Hyphen.rawValue,
        WebCore.CSSSelector.Match.Contain.rawValue,
        WebCore.CSSSelector.Match.Begin.rawValue,
        WebCore.CSSSelector.Match.End.rawValue:
        return rfSpecificityClassB
    case WebCore.CSSSelector.Match.Tag.rawValue:
        if storage.tagIsUniversalAt(record.primaryIndex) {
            return 0
        }
        return rfSpecificityClassC
    case WebCore.CSSSelector.Match.PseudoClass.rawValue:
        if record.pseudoType == WebCore.CSSSelectorPseudoClass.Where.rawValue {
            return 0
        }
        let sublist = selectorRecordSublist(storage, record)
        if record.pseudoType == WebCore.CSSSelectorPseudoClass.Is.rawValue {
            guard let sublist else { return 0 }
            return rfMaxSublistSpecificity(sublist, ignorePseudoElement: true)
        }
        if record.pseudoType == WebCore.CSSSelectorPseudoClass.Not.rawValue
            || record.pseudoType == WebCore.CSSSelectorPseudoClass.Has.rawValue
        {
            guard let sublist else { return 0 }
            return rfMaxSublistSpecificity(sublist, ignorePseudoElement: false)
        }
        if record.pseudoType == WebCore.CSSSelectorPseudoClass.NthChild.rawValue
            || record.pseudoType == WebCore.CSSSelectorPseudoClass.NthLastChild.rawValue
            || record.pseudoType == WebCore.CSSSelectorPseudoClass.Host.rawValue
        {
            guard let sublist else { return rfSpecificityClassB }
            return rfAddSaturatingSpecificity(
                rfSpecificityClassB,
                rfMaxSublistSpecificity(sublist, ignorePseudoElement: false)
            )
        }
        return rfSpecificityClassB
    case WebCore.CSSSelector.Match.PseudoElement.rawValue:
        if ignorePseudoElement {
            return 0
        }
        if record.pseudoType == WebCore.CSSSelectorPseudoElement.Slotted.rawValue {
            guard let sublist = selectorRecordSublist(storage, record) else { return 0 }
            return rfMaxSublistSpecificity(sublist, ignorePseudoElement: false)
        }
        if record.pseudoType == WebCore.CSSSelectorPseudoElement.Highlight.rawValue
            || record.pseudoType == WebCore.CSSSelectorPseudoElement.ViewTransitionGroup.rawValue
            || record.pseudoType == WebCore.CSSSelectorPseudoElement.ViewTransitionImagePair.rawValue
            || record.pseudoType == WebCore.CSSSelectorPseudoElement.ViewTransitionNew.rawValue
            || record.pseudoType == WebCore.CSSSelectorPseudoElement.ViewTransitionOld.rawValue
        {
            if record.listCount == 1 && record.auxIndex != WebCore.CSSSelectorRecord.noIndex {
                let payload = storage.rarePayloadAt(record.auxIndex)
                if storage.atomAt(payload.listOffset).isEmpty() {
                    return 0
                }
            }
        }
        return rfSpecificityClassC
    default:
        return 0
    }
}

private func rfComputeComplexSpecificity(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    startIndex: UInt32,
    ignorePseudoElement: Bool
) -> (specificity: UInt32, nextStart: UInt32) {
    let count = storage.recordCount()
    var total: UInt32 = 0
    var index = startIndex
    while index < count {
        let record = storage.recordAt(index)
        total = rfAddSaturatingSpecificity(
            total,
            rfComputeSimpleSpecificity(record, storage, ignorePseudoElement: ignorePseudoElement)
        )
        index &+= 1
        if (record.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0 {
            break
        }
    }
    return (total, index)
}

func ruleDataComputeSpecificity(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    startIndex: UInt32
) -> UInt32 {
    rfComputeComplexSpecificity(storage, startIndex: startIndex, ignorePseudoElement: false).specificity
}

func ruleDataIsCommonPseudoClassSelector(_ record: WebCore.CSSSelectorRecord) -> Bool {
    guard record.match == WebCore.CSSSelector.Match.PseudoClass.rawValue else {
        return false
    }
    switch record.pseudoType {
    case WebCore.CSSSelectorPseudoClass.Link.rawValue,
        WebCore.CSSSelectorPseudoClass.AnyLink.rawValue,
        WebCore.CSSSelectorPseudoClass.Visited.rawValue,
        WebCore.CSSSelectorPseudoClass.Focus.rawValue:
        return true
    default:
        return false
    }
}

func ruleDataComputeMatchBasedOnRuleHash(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    startIndex: UInt32,
    atoms: RuleFeatureAtomCache = RuleFeatureAtomCache()
) -> WebCore.Style.MatchBasedOnRuleHash {
    guard startIndex < storage.recordCount() else {
        return .None
    }
    let record = storage.recordAt(startIndex)
    // Only single-component complex selectors (`!selector.precedingInComplexSelector()`) classify here.
    if (record.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) == 0 {
        return .None
    }

    if record.match == WebCore.CSSSelector.Match.Tag.rawValue {
        if !storage.tagIsUniversalAt(record.primaryIndex) {
            return WebCore.selectorTagHasHTMLOrStarNS(storage, record.primaryIndex) ? .ClassC : .None
        }
        let tagQName = storage.qnameAt(record.primaryIndex)
        let ns = WebCore.qualifiedNameNamespaceURICopy(tagQName)
        let matchesStarNS = WebCore.isStarAtomString(ns)
        if matchesStarNS || ruleFeatureAtomEqualsASCII(ns, "http://www.w3.org/1999/xhtml") {
            if matchesStarNS && !tagQName.hasPrefix() {
                return .Universal
            }
            return .ClassC
        }
        return .None
    }

    if ruleDataIsCommonPseudoClassSelector(record) {
        return .ClassB
    }
    if record.match == WebCore.CSSSelector.Match.Id.rawValue {
        return .ClassA
    }
    if record.match == WebCore.CSSSelector.Match.Class.rawValue {
        return .ClassB
    }
    return .None
}

/// Computes `PropertyAllowlist` raw value across pseudo-elements (`::marker`, `::cue`, `::-internal-cue-background`,
/// `::cue(...)`, `::first-letter`, `::first-line`, `::highlight`, `::selection`, `::target-text`, `::grammar-error`,
/// `::spelling-error`), matching `RuleData.cpp:determinePropertyAllowlist`.
func ruleDataDeterminePropertyAllowlist(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    startIndex: UInt32,
    atoms: RuleFeatureAtomCache = RuleFeatureAtomCache()
) -> UInt8 {
    let count = storage.recordCount()
    let allowNone = WebCore.Style.PropertyAllowlist.None.rawValue
    guard startIndex < count else {
        return allowNone
    }

    let allowMarker = WebCore.Style.PropertyAllowlist.Marker.rawValue
    let allowHighlight = WebCore.Style.PropertyAllowlist.Highlight.rawValue
    let allowFirstLetter = WebCore.Style.PropertyAllowlist.FirstLetter.rawValue
    let allowFirstLine = WebCore.Style.PropertyAllowlist.FirstLine.rawValue
    // Under ENABLE(VIDEO), PropertyAllowlist inserts Cue (2), CueSelector (3), CueBackground (4) before Highlight (5).
    let videoEnabled = allowHighlight == 5
    let allowCue: UInt8 = 2
    let allowCueSelector: UInt8 = 3
    let allowCueBackground: UInt8 = 4
    let cuePseudoRaw = UInt8(WebCore.CSSParserSwiftCuePseudoElement)
    let hasCuePseudo = cuePseudoRaw != UInt8(WebCore.CSSParserSwiftNoPseudoElement)

    let firstRecord = storage.recordAt(startIndex)
    let firstSublist = selectorRecordSublist(storage, firstRecord)

    var index = startIndex
    while index < count {
        let record = storage.recordAt(index)
        if record.match == WebCore.CSSSelector.Match.PseudoElement.rawValue {
            switch record.pseudoType {
            case WebCore.CSSSelectorPseudoElement.GrammarError.rawValue,
                WebCore.CSSSelectorPseudoElement.Highlight.rawValue,
                WebCore.CSSSelectorPseudoElement.Selection.rawValue,
                WebCore.CSSSelectorPseudoElement.SpellingError.rawValue,
                WebCore.CSSSelectorPseudoElement.TargetText.rawValue:
                return allowHighlight
            case WebCore.CSSSelectorPseudoElement.Marker.rawValue:
                return allowMarker
            case WebCore.CSSSelectorPseudoElement.FirstLetter.rawValue:
                return allowFirstLetter
            case WebCore.CSSSelectorPseudoElement.FirstLine.rawValue:
                return allowFirstLine
            case WebCore.CSSSelectorPseudoElement.UserAgentPart.rawValue:
                if videoEnabled {
                    let val = storage.atomAt(record.primaryIndex)
                    if ruleFeatureAtomEqualsASCII(val, "cue") {
                        return allowCue
                    }
                    if ruleFeatureAtomEqualsASCII(val, "-internal-cue-background") {
                        return allowCueBackground
                    }
                }
            default:
                if videoEnabled && hasCuePseudo && record.pseudoType == cuePseudoRaw {
                    return allowCueSelector
                }
            }
        }

        // Replicate RuleData.cpp:113 (`selector.selectorList()`) and also inspect component sublists if present.
        let sublist = (index == startIndex) ? firstSublist : (firstSublist ?? selectorRecordSublist(storage, record))
        if let sublist {
            let subCount = sublist.recordCount()
            var subStart: UInt32 = 0
            while subStart < subCount {
                let subAllow = ruleDataDeterminePropertyAllowlist(sublist, startIndex: subStart, atoms: atoms)
                if subAllow != allowNone {
                    return subAllow
                }
                subStart = selectorNextComplexStartIndex(sublist, subStart)
            }
        }

        let isFirst = (record.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0
        index &+= 1
        if isFirst {
            break
        }
    }
    return allowNone
}

/// Computes `SelectorChecker::determineLinkMatchType` (`MatchDefault`, `MatchLink`, `MatchVisited`, `MatchAll`)
/// across `:link`, `:visited`, `:any-link`, `:scope`, `:not(...)`, `:is(...)`, and `:where(...)`.
func ruleDataDetermineLinkMatchType(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    startIndex: UInt32,
    scopeStart: WebCore.CSSSelectorListStorage? = nil,
    scopeEnd: WebCore.CSSSelectorListStorage? = nil
) -> UInt32 {
    let count = storage.recordCount()
    guard startIndex < count else {
        return SelectorLinkMatchMask.matchAll
    }

    let matchPseudoClass = WebCore.CSSSelector.Match.PseudoClass.rawValue
    let pseudoLink = WebCore.CSSSelectorPseudoClass.Link.rawValue
    let pseudoVisited = WebCore.CSSSelectorPseudoClass.Visited.rawValue
    let pseudoScope = WebCore.CSSSelectorPseudoClass.Scope.rawValue
    let relSubselector = WebCore.CSSSelector.Relation.Subselector.rawValue
    let relDescendant = WebCore.CSSSelector.Relation.DescendantSpace.rawValue
    let relChild = WebCore.CSSSelector.Relation.Child.rawValue

    var linkMatchType = SelectorLinkMatchMask.matchAll
    var index = startIndex
    while index < count {
        let record = storage.recordAt(index)
        if record.match == matchPseudoClass {
            switch record.pseudoType {
            case pseudoLink:
                linkMatchType &= ~SelectorLinkMatchMask.matchVisited
            case pseudoVisited:
                linkMatchType &= ~SelectorLinkMatchMask.matchLink
            case pseudoScope:
                if let scopeStart, scopeStart.recordCount() > 0 {
                    var scopeMask = ruleDataDetermineLinkMatchType(scopeStart, startIndex: 0)
                    if let scopeEnd, scopeEnd.recordCount() > 0 {
                        scopeMask &= ruleDataDetermineLinkMatchType(scopeEnd, startIndex: 0)
                    }
                    linkMatchType &= scopeMask
                }
            default:
                // :any-link, :not(...), :is(...), :where(...) preserve linkMatchType (MatchAll unless constrained).
                break
            }
        }

        let isFirst = (record.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0
        let relation = record.relation
        index &+= 1
        if isFirst {
            break
        }
        if relation == relSubselector {
            continue
        }
        if relation != relDescendant && relation != relChild {
            return linkMatchType
        }
        if linkMatchType != SelectorLinkMatchMask.matchAll {
            return linkMatchType
        }
    }
    return linkMatchType
}

func ruleDataCanMatchPseudoElement(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    startIndex: UInt32
) -> Bool {
    let count = storage.recordCount()
    let matchPseudoElement = WebCore.CSSSelector.Match.PseudoElement.rawValue
    var index = startIndex
    while index < count {
        let record = storage.recordAt(index)
        if record.match == matchPseudoElement {
            return true
        }
        if let sublist = selectorRecordSublist(storage, record) {
            let subCount = sublist.recordCount()
            var subStart: UInt32 = 0
            while subStart < subCount {
                if ruleDataCanMatchPseudoElement(sublist, startIndex: subStart) {
                    return true
                }
                subStart = selectorNextComplexStartIndex(sublist, subStart)
            }
        }
        let isFirst = (record.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0
        index &+= 1
        if isFirst {
            break
        }
    }
    return false
}

func ruleDataSelectorHasBeforeAfterOrMarker(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    startIndex: UInt32
) -> Bool {
    let count = storage.recordCount()
    let matchPseudoElement = WebCore.CSSSelector.Match.PseudoElement.rawValue
    let pseudoBefore = WebCore.CSSSelectorPseudoElement.Before.rawValue
    let pseudoAfter = WebCore.CSSSelectorPseudoElement.After.rawValue
    let pseudoMarker = WebCore.CSSSelectorPseudoElement.Marker.rawValue

    var index = startIndex
    while index < count {
        let record = storage.recordAt(index)
        if record.match == matchPseudoElement {
            if record.pseudoType == pseudoBefore || record.pseudoType == pseudoAfter
                || record.pseudoType == pseudoMarker
            {
                return true
            }
        }
        let isFirst = (record.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0
        index &+= 1
        if isFirst {
            break
        }
    }
    return false
}

func ruleDataComputePseudoElementBoxGeneration(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    startIndex: UInt32,
    hasGeneratedContentProperty: Bool
) -> UInt8 {
    if !ruleDataSelectorHasBeforeAfterOrMarker(storage, startIndex: startIndex) {
        return 0
    }
    return hasGeneratedContentProperty ? 1 : 0
}

/// Stack-allocated fixed-capacity hash collector holding up to 4 unique hashes per priority tier with zero heap allocations.
struct InlineHashBucket4: BitwiseCopyable, Sendable {
    var id0: UInt32 = 0
    var id1: UInt32 = 0
    var id2: UInt32 = 0
    var id3: UInt32 = 0
    var attr0: UInt32 = 0
    var attr1: UInt32 = 0
    var attr2: UInt32 = 0
    var attr3: UInt32 = 0
    var cls0: UInt32 = 0
    var cls1: UInt32 = 0
    var cls2: UInt32 = 0
    var cls3: UInt32 = 0
    var tag0: UInt32 = 0
    var tag1: UInt32 = 0
    var tag2: UInt32 = 0
    var tag3: UInt32 = 0
    var idCount: UInt8 = 0
    var attrCount: UInt8 = 0
    var clsCount: UInt8 = 0
    var tagCount: UInt8 = 0

    @inline(always)
    mutating func appendId(_ h: UInt32) {
        if h == 0 || idCount >= 4 { return }
        switch idCount {
        case 0:
            id0 = h
            idCount = 1
        case 1:
            if id0 != h { id1 = h; idCount = 2 }
        case 2:
            if id0 != h && id1 != h { id2 = h; idCount = 3 }
        default:
            if id0 != h && id1 != h && id2 != h { id3 = h; idCount = 4 }
        }
    }

    @inline(always)
    mutating func appendAttr(_ h: UInt32) {
        if h == 0 || attrCount >= 4 { return }
        switch attrCount {
        case 0:
            attr0 = h
            attrCount = 1
        case 1:
            if attr0 != h { attr1 = h; attrCount = 2 }
        case 2:
            if attr0 != h && attr1 != h { attr2 = h; attrCount = 3 }
        default:
            if attr0 != h && attr1 != h && attr2 != h { attr3 = h; attrCount = 4 }
        }
    }

    @inline(always)
    mutating func appendClass(_ h: UInt32) {
        if h == 0 || clsCount >= 4 { return }
        switch clsCount {
        case 0:
            cls0 = h
            clsCount = 1
        case 1:
            if cls0 != h { cls1 = h; clsCount = 2 }
        case 2:
            if cls0 != h && cls1 != h { cls2 = h; clsCount = 3 }
        default:
            if cls0 != h && cls1 != h && cls2 != h { cls3 = h; clsCount = 4 }
        }
    }

    @inline(always)
    mutating func appendTag(_ h: UInt32) {
        if h == 0 || tagCount >= 4 { return }
        switch tagCount {
        case 0:
            tag0 = h
            tagCount = 1
        case 1:
            if tag0 != h { tag1 = h; tagCount = 2 }
        case 2:
            if tag0 != h && tag1 != h { tag2 = h; tagCount = 3 }
        default:
            if tag0 != h && tag1 != h && tag2 != h { tag3 = h; tagCount = 4 }
        }
    }

    @inline(always)
    func finalizeTuple() -> (UInt32, UInt32, UInt32, UInt32) {
        var r0: UInt32 = 0
        var r1: UInt32 = 0
        var r2: UInt32 = 0
        var r3: UInt32 = 0
        var outCount: UInt8 = 0

        @inline(always)
        func push(_ h: UInt32) -> Bool {
            switch outCount {
            case 0:
                r0 = h
                outCount = 1
                return false
            case 1:
                if r0 != h {
                    r1 = h
                    outCount = 2
                }
                return false
            case 2:
                if r0 != h && r1 != h {
                    r2 = h
                    outCount = 3
                }
                return false
            case 3:
                if r0 != h && r1 != h && r2 != h {
                    r3 = h
                    outCount = 4
                    return true
                }
                return false
            default:
                return true
            }
        }

        if idCount > 0 && push(id0) { return (r0, r1, r2, r3) }
        if idCount > 1 && push(id1) { return (r0, r1, r2, r3) }
        if idCount > 2 && push(id2) { return (r0, r1, r2, r3) }
        if idCount > 3 && push(id3) { return (r0, r1, r2, r3) }

        if attrCount > 0 && push(attr0) { return (r0, r1, r2, r3) }
        if attrCount > 1 && push(attr1) { return (r0, r1, r2, r3) }
        if attrCount > 2 && push(attr2) { return (r0, r1, r2, r3) }
        if attrCount > 3 && push(attr3) { return (r0, r1, r2, r3) }

        if clsCount > 0 && push(cls0) { return (r0, r1, r2, r3) }
        if clsCount > 1 && push(cls1) { return (r0, r1, r2, r3) }
        if clsCount > 2 && push(cls2) { return (r0, r1, r2, r3) }
        if clsCount > 3 && push(cls3) { return (r0, r1, r2, r3) }

        if tagCount > 0 && push(tag0) { return (r0, r1, r2, r3) }
        if tagCount > 1 && push(tag1) { return (r0, r1, r2, r3) }
        if tagCount > 2 && push(tag2) { return (r0, r1, r2, r3) }
        if tagCount > 3 && push(tag3) { return (r0, r1, r2, r3) }

        return (r0, r1, r2, r3)
    }

    @inline(always)
    func finalize() -> InlineArray<4, UInt32> {
        let (h0, h1, h2, h3) = finalizeTuple()
        return [h0, h1, h2, h3]
    }
}

/// Collects Bloom filter hashes for a single simple selector record (and single-selector `:is`/`:where` sublists).
func collectSimpleSelectorFilterHash(
    _ buckets: inout InlineHashBucket4,
    _ record: WebCore.CSSSelectorRecord,
    _ storage: borrowing WebCore.CSSSelectorListStorage
) {
    switch record.match {
    case WebCore.CSSSelector.Match.Id.rawValue:
        let value = storage.atomAt(record.primaryIndex)
        if !value.isEmpty() {
            buckets.appendId(value.existingHash() &* rfIdSalt)
        }
    case WebCore.CSSSelector.Match.Class.rawValue:
        let value = storage.atomAt(record.primaryIndex)
        if !value.isEmpty() {
            buckets.appendClass(value.existingHash() &* rfClassSalt)
        }
    case WebCore.CSSSelector.Match.Tag.rawValue:
        if !storage.tagIsUniversalAt(record.primaryIndex) {
            let tagLower = rfQNameLower(storage.qnameAt(record.primaryIndex))
            buckets.appendTag(tagLower.existingHash() &* rfTagNameSalt)
        }
    case WebCore.CSSSelector.Match.Exact.rawValue,
        WebCore.CSSSelector.Match.Set.rawValue,
        WebCore.CSSSelector.Match.List.rawValue,
        WebCore.CSSSelector.Match.Hyphen.rawValue,
        WebCore.CSSSelector.Match.Contain.rawValue,
        WebCore.CSSSelector.Match.Begin.rawValue,
        WebCore.CSSSelector.Match.End.rawValue:
        if selectorRecordIsEquivalentToClass(record) {
            let value = storage.atomAt(record.auxIndex)
            buckets.appendClass(value.existingHash() &* rfClassSalt)
            return
        }
        let attrLower = rfQNameLower(storage.qnameAt(record.primaryIndex))
        if !rfIsExcludedAttr(attrLower) {
            buckets.appendAttr(attrLower.existingHash() &* rfAttributeSalt)
        }
    case WebCore.CSSSelector.Match.PseudoClass.rawValue:
        if record.pseudoType == WebCore.CSSSelectorPseudoClass.Is.rawValue
            || record.pseudoType == WebCore.CSSSelectorPseudoClass.Where.rawValue,
            let sublist = selectorRecordSublist(storage, record),
            sublist.recordCount() > 0
        {
            let subList = WebCore.CSSSelectorList(sublist)
            let subRecords: Span<WebCore.CSSSelectorRecord> = subList.records()
            if selectorNextComplexStartSpan(subRecords, 0) == UInt32(truncatingIfNeeded: subRecords.count) {
                collectSublistSelectorFilterHashes(&buckets, subRecords, sublist, startIndex: 0, includeRightmost: true)
            }
        }
    default:
        break
    }
}

func collectSublistSelectorFilterHashes(
    _ buckets: inout InlineHashBucket4,
    _ records: Span<WebCore.CSSSelectorRecord>,
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    startIndex: UInt32,
    includeRightmost: Bool
) {
    let count = UInt32(truncatingIfNeeded: records.count)
    guard startIndex < count else { return }

    let relSubselector = WebCore.CSSSelector.Relation.Subselector.rawValue
    let relDescendant = WebCore.CSSSelector.Relation.DescendantSpace.rawValue
    let relChild = WebCore.CSSSelector.Relation.Child.rawValue

    var index = startIndex
    var relation = relSubselector
    var skipOverSubselectors = false

    if !includeRightmost {
        let firstRecord = records[Int(startIndex)]
        if (firstRecord.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0 {
            return
        }
        relation = firstRecord.relation
        skipOverSubselectors = true
        index = startIndex &+ 1
    }

    while index < count {
        let record = records[Int(index)]
        switch relation {
        case relSubselector:
            if !skipOverSubselectors {
                collectSimpleSelectorFilterHash(&buckets, record, storage)
            }
        case relDescendant, relChild:
            skipOverSubselectors = false
            collectSimpleSelectorFilterHash(&buckets, record, storage)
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

/// Collects up to 4 unique salted ancestor identifier hashes in priority order (`ids`, `attributes`, `classes`, `tags`),
/// matching `SelectorFilter::collectHashes` and `SelectorFilterSwift.swift`.
func ruleDataCollectIdentifierHashes(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    startIndex: UInt32
) -> InlineArray<4, UInt32> {
    guard startIndex < storage.recordCount() else {
        return [0, 0, 0, 0]
    }
    var buckets = InlineHashBucket4()
    let list = WebCore.CSSSelectorList(storage)
    let records: Span<WebCore.CSSSelectorRecord> = list.records()
    collectSublistSelectorFilterHashes(&buckets, records, storage, startIndex: startIndex, includeRightmost: false)
    return buckets.finalize()
}

private func rfIsHostSelectorMatchingInShadowTree(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    startIndex: UInt32
) -> Bool {
    let count = storage.recordCount()
    let relSubselector = WebCore.CSSSelector.Relation.Subselector.rawValue
    var hasOnlyOneCompound = true
    var hasHostInLastCompound = false
    var index = startIndex

    while index < count {
        let record = storage.recordAt(index)
        if selectorRecordIsHostPseudoClass(record) {
            hasHostInLastCompound = true
        }
        if let sublist = selectorRecordSublist(storage, record) {
            let subCount = sublist.recordCount()
            var subStart: UInt32 = 0
            while subStart < subCount {
                if rfIsHostSelectorMatchingInShadowTree(sublist, startIndex: subStart) {
                    return true
                }
                subStart = selectorNextComplexStartIndex(sublist, subStart)
            }
        }
        let isFirst = (record.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0
        if !isFirst && record.relation != relSubselector {
            hasOnlyOneCompound = false
            hasHostInLastCompound = false
        }
        index &+= 1
        if isFirst {
            break
        }
    }
    return !hasOnlyOneCompound && hasHostInLastCompound
}

func ruleDataAnalyzeRightmostCompound(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    startIndex: UInt32
) -> RightmostCompoundFlags {
    var flags = RightmostCompoundFlags()
    guard startIndex < storage.recordCount() else {
        return flags
    }

    let cueRaw = UInt8(WebCore.CSSParserSwiftCuePseudoElement)
    let hasCue = cueRaw != UInt8(WebCore.CSSParserSwiftNoPseudoElement)

    func inspectCompound(_ compoundStorage: borrowing WebCore.CSSSelectorListStorage, _ firstSimpleIndex: UInt32) {
        var currentOpt: UInt32? = firstSimpleIndex
        while let current = currentOpt {
            let record = compoundStorage.recordAt(current)
            switch record.match {
            case WebCore.CSSSelector.Match.Id.rawValue:
                flags.hasId = true
            case WebCore.CSSSelector.Match.Class.rawValue:
                flags.hasClass = true
            case WebCore.CSSSelector.Match.List.rawValue:
                if selectorRecordIsEquivalentToClass(record) {
                    flags.hasClass = true
                } else {
                    flags.hasAttribute = true
                }
            case WebCore.CSSSelector.Match.Exact.rawValue,
                WebCore.CSSSelector.Match.Set.rawValue,
                WebCore.CSSSelector.Match.Hyphen.rawValue,
                WebCore.CSSSelector.Match.Contain.rawValue,
                WebCore.CSSSelector.Match.Begin.rawValue,
                WebCore.CSSSelector.Match.End.rawValue:
                flags.hasAttribute = true
            case WebCore.CSSSelector.Match.Tag.rawValue:
                if !compoundStorage.tagIsUniversalAt(record.primaryIndex) {
                    flags.hasTag = true
                }
            case WebCore.CSSSelector.Match.PseudoElement.rawValue:
                switch record.pseudoType {
                case WebCore.CSSSelectorPseudoElement.Slotted.rawValue:
                    flags.hasSlottedPseudoElement = true
                    flags.disablesSelectorFiltering = true
                case WebCore.CSSSelectorPseudoElement.Part.rawValue:
                    flags.hasPartPseudoElement = true
                    flags.disablesSelectorFiltering = true
                case WebCore.CSSSelectorPseudoElement.Picker.rawValue,
                    WebCore.CSSSelectorPseudoElement.UserAgentPart.rawValue,
                    WebCore.CSSSelectorPseudoElement.UserAgentPartLegacyAlias.rawValue:
                    flags.hasUserAgentPartPseudoElement = true
                    flags.disablesSelectorFiltering = true
                default:
                    if hasCue && record.pseudoType == cueRaw {
                        flags.hasCuePseudoElement = true
                    }
                }
            case WebCore.CSSSelector.Match.PseudoClass.rawValue:
                switch record.pseudoType {
                case WebCore.CSSSelectorPseudoClass.Link.rawValue,
                    WebCore.CSSSelectorPseudoClass.Visited.rawValue,
                    WebCore.CSSSelectorPseudoClass.AnyLink.rawValue:
                    flags.hasLinkPseudoClass = true
                case WebCore.CSSSelectorPseudoClass.Focus.rawValue:
                    flags.hasFocusPseudoClass = true
                case WebCore.CSSSelectorPseudoClass.FocusVisible.rawValue:
                    flags.hasFocusVisiblePseudoClass = true
                case WebCore.CSSSelectorPseudoClass.Root.rawValue:
                    flags.hasRootPseudoClass = true
                case WebCore.CSSSelectorPseudoClass.Host.rawValue:
                    flags.hasHostPseudoClass = true
                case WebCore.CSSSelectorPseudoClass.Is.rawValue,
                    WebCore.CSSSelectorPseudoClass.Where.rawValue:
                    if let sublist = selectorRecordSublist(compoundStorage, record),
                        selectorSublistSingleComplexStart(sublist)
                    {
                        inspectCompound(sublist, 0)
                    }
                default:
                    break
                }
            default:
                break
            }
            currentOpt = selectorFollowingInCompoundIndex(compoundStorage, current)
        }
    }

    inspectCompound(storage, startIndex)
    flags.hasHostMatchingInShadowTree = rfIsHostSelectorMatchingInShadowTree(storage, startIndex: startIndex)
    return flags
}

func makeSwiftRuleData(
    storage: borrowing WebCore.CSSSelectorListStorage,
    storageSlot: UInt32 = 0,
    selectorIndex: UInt32,
    selectorListIndex: UInt32,
    position: UInt32,
    isStartingStyle: WebCore.Style.IsStartingStyle,
    hasGeneratedContentProperty: Bool = false,
    atoms: RuleFeatureAtomCache = RuleFeatureAtomCache()
) -> SwiftRuleData {
    let rightmost = ruleDataAnalyzeRightmostCompound(storage, startIndex: selectorIndex)
    var hashes = ruleDataCollectIdentifierHashes(storage, startIndex: selectorIndex)
    if rightmost.disablesSelectorFiltering {
        hashes[0] = 0
    }
    return SwiftRuleData(
        storageSlot: storageSlot,
        selectorIndex: UInt16(truncatingIfNeeded: selectorIndex),
        selectorListIndex: UInt16(truncatingIfNeeded: selectorListIndex),
        position: position,
        specificity: ruleDataComputeSpecificity(storage, startIndex: selectorIndex),
        matchBasedOnRuleHash: ruleDataComputeMatchBasedOnRuleHash(storage, startIndex: selectorIndex, atoms: atoms),
        canMatchPseudoElement: ruleDataCanMatchPseudoElement(storage, startIndex: selectorIndex),
        linkMatchType: ruleDataDetermineLinkMatchType(storage, startIndex: selectorIndex),
        propertyAllowlistRawValue: ruleDataDeterminePropertyAllowlist(storage, startIndex: selectorIndex, atoms: atoms),
        isStartingStyle: isStartingStyle,
        isEnabled: true,
        pseudoElementBoxGeneration: ruleDataComputePseudoElementBoxGeneration(
            storage,
            startIndex: selectorIndex,
            hasGeneratedContentProperty: hasGeneratedContentProperty
        ),
        rightmostFlags: rightmost
    )
}

func ruleFeatureCollectSelectorRecords(_ storage: borrowing WebCore.CSSSelectorListStorage) -> UInt32 {
    let count = storage.recordCount()
    var hasCount: UInt32 = 0
    let matchPseudoClass = WebCore.CSSSelector.Match.PseudoClass.rawValue
    let pseudoHas = WebCore.CSSSelectorPseudoClass.Has.rawValue
    var index: UInt32 = 0
    while index < count {
        let record = storage.recordAt(index)
        if record.match == matchPseudoClass && record.pseudoType == pseudoHas {
            hasCount &+= 1
        }
        index &+= 1
    }
    return hasCount
}

/// Value-type reference to a specific simple selector record within a `CSSSelectorListStorage`.
struct SwiftSelectorRef {
    var storage: WebCore.CSSSelectorListStorage
    var index: UInt32
}

/// Pure-Swift representation of `WebCore::Style::MatchElement` (`Relation` + optional `HasRelation`).
struct SwiftMatchElement: Hashable {
    var relation: WebCore.Style.MatchElement.Relation
    var hasRelation: WebCore.Style.MatchElement.HasRelation?

    var isHasNonSubject: Bool {
        hasRelation != nil && relation != .Subject
    }

    var isSiblingRule: Bool {
        switch relation {
        case .DirectSibling,
            .IndirectSibling,
            .AnySibling,
            .ParentSibling,
            .AncestorSibling,
            .ParentAnySibling,
            .AncestorAnySibling:
            return true
        default:
            if let hasRelation {
                switch hasRelation {
                case .DirectSibling,
                    .IndirectSibling,
                    .SiblingChild,
                    .SiblingDescendant:
                    return true
                default:
                    return false
                }
            }
            return false
        }
    }

    func hash(into hasher: inout Swift.Hasher) {
        hasher.combine(relation.rawValue)
        hasher.combine(hasRelation?.rawValue ?? 255)
    }

    static func == (lhs: SwiftMatchElement, rhs: SwiftMatchElement) -> Bool {
        lhs.relation.rawValue == rhs.relation.rawValue
            && (lhs.hasRelation?.rawValue ?? 255) == (rhs.hasRelation?.rawValue ?? 255)
    }
}

/// Hashable wrapper around `WTF.AtomString` using `AtomString::existingHash` and `AtomString::operator==`.
struct SwiftAtomKey: Hashable {
    var atom: WTF.AtomString

    init(_ atom: WTF.AtomString) {
        self.atom = atom
    }

    func hash(into hasher: inout Swift.Hasher) {
        hasher.combine(atom.existingHash())
    }

    static func == (lhs: SwiftAtomKey, rhs: SwiftAtomKey) -> Bool {
        lhs.atom == rhs.atom
    }
}

/// Pure-Swift representation of `WebCore::Style::PseudoClassInvalidationKey`.
struct SwiftPseudoClassInvalidationKey: Hashable, BitwiseCopyable {
    var pseudoClass: UInt8
    var keyType: WebCore.Style.InvalidationKeyType
    var keyAtomIdentity: UInt64

    init(
        pseudoClass: UInt8,
        keyType: WebCore.Style.InvalidationKeyType,
        keyAtomIdentity: UInt64 = 0
    ) {
        self.pseudoClass = pseudoClass
        self.keyType = keyType
        self.keyAtomIdentity = keyType == .Universal ? 0 : keyAtomIdentity
    }

    init(
        pseudoClass: UInt8,
        keyType: WebCore.Style.InvalidationKeyType,
        keyAtom: borrowing WTF.AtomString
    ) {
        self.pseudoClass = pseudoClass
        self.keyType = keyType
        let id = keyType == .Universal ? 0 : WebCore.atomStringIdentity(keyAtom)
        self.keyAtomIdentity = id
    }

    init(
        pseudoClass: UInt8,
        keyType: WebCore.Style.InvalidationKeyType,
        keyAtom: SwiftAtomKey
    ) {
        self.pseudoClass = pseudoClass
        self.keyType = keyType
        self.keyAtomIdentity = keyType == .Universal ? 0 : WebCore.atomStringIdentity(keyAtom.atom)
    }

    var isUniversal: Bool {
        keyType == .Universal
    }

    func hash(into hasher: inout Swift.Hasher) {
        let packed =
            (UInt64(pseudoClass) << 56)
            ^ (UInt64(keyType.rawValue) << 48)
            ^ keyAtomIdentity
        hasher.combine(packed)
    }

    static func == (lhs: SwiftPseudoClassInvalidationKey, rhs: SwiftPseudoClassInvalidationKey) -> Bool {
        lhs.pseudoClass == rhs.pseudoClass
            && lhs.keyType.rawValue == rhs.keyType.rawValue
            && lhs.keyAtomIdentity == rhs.keyAtomIdentity
    }
}

func ruleFeatureMakePseudoClassInvalidationKey(
    _ pseudoClass: UInt8,
    keyType: WebCore.Style.InvalidationKeyType
) -> SwiftPseudoClassInvalidationKey {
    SwiftPseudoClassInvalidationKey(
        pseudoClass: pseudoClass,
        keyType: keyType,
        keyAtomIdentity: 0
    )
}

func ruleFeatureMakePseudoClassInvalidationKey(
    _ pseudoClass: UInt8,
    keyType: WebCore.Style.InvalidationKeyType,
    key: borrowing WTF.AtomString
) -> SwiftPseudoClassInvalidationKey {
    SwiftPseudoClassInvalidationKey(
        pseudoClass: pseudoClass,
        keyType: keyType,
        keyAtom: key
    )
}

@inline(always)
func ruleFeatureIsUniversalInvalidation(_ key: SwiftPseudoClassInvalidationKey) -> Bool {
    key.isUniversal
}

@inline(always)
func ruleFeatureUnlikelyToHaveSelectorForAttribute(_ lowerName: borrowing WTF.AtomString) -> Bool {
    rfIsExcludedAttr(lowerName)
}

///Synthesized `:has()` scope selector representation matching `CSSSelectorParser::makeHasScopeSelector`.
struct SwiftHasScopeSelector {
    var isUniversalWeakScope: Bool
    var compoundPeers: [SwiftSelectorRef]
    var compoundRelation: UInt8
    var leftStart: SwiftSelectorRef?
}

/// Pure-Swift representation of `WebCore::Style::RuleFeature` for invalidation rule sets.
struct SwiftRuleFeature {
    var selectorStorage: WebCore.CSSSelectorListStorage
    var selectorIndex: UInt16
    var selectorListIndex: UInt16
    var rulePosition: UInt32
    var matchElement: SwiftMatchElement
    var isNegation: WebCore.Style.IsNegation
    var invalidationSelector: SwiftSelectorRef?
    var scopeSelector: SwiftHasScopeSelector?
}

private func rfIsSiblingOrSubject(_ relation: WebCore.Style.MatchElement.Relation) -> Bool {
    switch relation {
    case .Subject,
        .IndirectSibling,
        .DirectSibling,
        .AnySibling,
        .Host,
        .HostChild:
        return true
    case .Parent,
        .Ancestor,
        .ParentSibling,
        .AncestorSibling,
        .ParentAnySibling,
        .AncestorAnySibling:
        return false
    default:
        return false
    }
}

func ruleFeatureComputeNextRelation(
    _ relation: WebCore.Style.MatchElement.Relation,
    _ selectorRelationRaw: UInt8
) -> WebCore.Style.MatchElement.Relation {
    let relSubselector = WebCore.CSSSelector.Relation.Subselector.rawValue
    let relDescendant = WebCore.CSSSelector.Relation.DescendantSpace.rawValue
    let relChild = WebCore.CSSSelector.Relation.Child.rawValue
    let relIndirectAdjacent = WebCore.CSSSelector.Relation.IndirectAdjacent.rawValue
    let relDirectAdjacent = WebCore.CSSSelector.Relation.DirectAdjacent.rawValue
    let relShadowDescendant = WebCore.CSSSelector.Relation.ShadowDescendant.rawValue
    let relShadowPartDescendant = WebCore.CSSSelector.Relation.ShadowPartDescendant.rawValue
    let relShadowSlotted = WebCore.CSSSelector.Relation.ShadowSlotted.rawValue

    if rfIsSiblingOrSubject(relation) {
        switch selectorRelationRaw {
        case relSubselector:
            return relation
        case relDescendant:
            return .Ancestor
        case relChild:
            return .Parent
        case relIndirectAdjacent:
            if relation == .AnySibling {
                return .AnySibling
            }
            return .IndirectSibling
        case relDirectAdjacent:
            if relation == .AnySibling {
                return .AnySibling
            }
            return relation == .Subject ? .DirectSibling : .IndirectSibling
        case relShadowDescendant, relShadowPartDescendant:
            return .Host
        case relShadowSlotted:
            return .HostChild
        default:
            return relation
        }
    }

    switch selectorRelationRaw {
    case relSubselector:
        return relation
    case relDescendant, relChild:
        return .Ancestor
    case relIndirectAdjacent, relDirectAdjacent:
        return relation == .Parent ? .ParentSibling : .AncestorSibling
    case relShadowDescendant, relShadowPartDescendant:
        return .Host
    case relShadowSlotted:
        return .HostChild
    default:
        return relation
    }
}

private func rfToHasRelation(
    _ relation: WebCore.Style.MatchElement.Relation
) -> WebCore.Style.MatchElement.HasRelation {
    switch relation {
    case .Parent:
        return .Child
    case .Ancestor:
        return .Descendant
    case .DirectSibling:
        return .DirectSibling
    case .IndirectSibling, .AnySibling:
        return .IndirectSibling
    case .ParentSibling:
        return .SiblingChild
    case .AncestorSibling, .ParentAnySibling, .AncestorAnySibling:
        return .SiblingDescendant
    case .Host:
        return .HostDescendant
    case .Subject, .HostChild:
        return .Child
    default:
        return .Child
    }
}

func ruleFeatureComputeHasArgumentRelation(
    _ records: Span<WebCore.CSSSelectorRecord>,
    startIndex: UInt32
) -> WebCore.Style.MatchElement.HasRelation {
    let count = UInt32(truncatingIfNeeded: records.count)
    guard startIndex < count else {
        return .Child
    }
    let relShadowDescendant = WebCore.CSSSelector.Relation.ShadowDescendant.rawValue
    if records[Int(startIndex)].relation == relShadowDescendant {
        return .HostDescendant
    }

    var relation = WebCore.Style.MatchElement.Relation.Subject
    var index = startIndex
    while let next = selectorPrecedingInComplexSpan(records, index) {
        let record = records[Int(index)]
        if record.relation == relShadowDescendant {
            return .HostDescendant
        }
        relation = ruleFeatureComputeNextRelation(relation, record.relation)
        index = next
    }
    return rfToHasRelation(relation)
}

func ruleFeatureComputeHasArgumentRelation(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    startIndex: UInt32
) -> WebCore.Style.MatchElement.HasRelation {
    let list = WebCore.CSSSelectorList(storage)
    return ruleFeatureComputeHasArgumentRelation(list.records(), startIndex: startIndex)
}

private func rfIsSiblingCombinator(_ relationRaw: UInt8) -> Bool {
    relationRaw == WebCore.CSSSelector.Relation.DirectAdjacent.rawValue
        || relationRaw == WebCore.CSSSelector.Relation.IndirectAdjacent.rawValue
}

private func rfCompoundContainsHostPseudoClass(
    _ records: Span<WebCore.CSSSelectorRecord>,
    _ anySimpleIndex: UInt32
) -> Bool {
    var currentOpt: UInt32? = selectorLeftmostInCompoundSpan(records, anySimpleIndex)
    while let current = currentOpt {
        if selectorRecordIsHostPseudoClass(records[Int(current)]) {
            return true
        }
        currentOpt = selectorFollowingInCompoundSpan(records, current)
    }
    return false
}

private func rfComputeSubSelectorMatchElement(
    _ matchElement: SwiftMatchElement,
    _ records: Span<WebCore.CSSSelectorRecord>,
    _ selectorIndex: UInt32,
    _ subRecords: Span<WebCore.CSSSelectorRecord>,
    _ subStartIndex: UInt32
) -> SwiftMatchElement {
    let record = records[Int(selectorIndex)]
    if record.match == WebCore.CSSSelector.Match.PseudoClass.rawValue {
        let pseudo = record.pseudoType
        if pseudo == WebCore.CSSSelectorPseudoClass.NthChild.rawValue
            || pseudo == WebCore.CSSSelectorPseudoClass.NthLastChild.rawValue
        {
            if matchElement.relation == .Parent {
                return SwiftMatchElement(relation: .ParentAnySibling, hasRelation: matchElement.hasRelation)
            }
            if matchElement.relation == .Ancestor {
                return SwiftMatchElement(relation: .AncestorAnySibling, hasRelation: matchElement.hasRelation)
            }
            return SwiftMatchElement(relation: .AnySibling, hasRelation: matchElement.hasRelation)
        }
        if pseudo == WebCore.CSSSelectorPseudoClass.Host.rawValue {
            return SwiftMatchElement(relation: .Host, hasRelation: matchElement.hasRelation)
        }
        if pseudo == WebCore.CSSSelectorPseudoClass.Has.rawValue {
            var hasArgumentRelation = ruleFeatureComputeHasArgumentRelation(subRecords, startIndex: subStartIndex)
            if rfCompoundContainsHostPseudoClass(records, selectorIndex) {
                if hasArgumentRelation == .Child || hasArgumentRelation == .Descendant {
                    hasArgumentRelation = .HostDescendant
                }
            }
            return SwiftMatchElement(relation: matchElement.relation, hasRelation: hasArgumentRelation)
        }
    } else if record.match == WebCore.CSSSelector.Match.PseudoElement.rawValue {
        if record.pseudoType == WebCore.CSSSelectorPseudoElement.Slotted.rawValue {
            return SwiftMatchElement(relation: .Host, hasRelation: matchElement.hasRelation)
        }
    }
    return matchElement
}

private func rfIsHasScopeBreakingCombinator(
    _ relationRaw: UInt8,
    _ hasRelation: WebCore.Style.MatchElement.HasRelation
) -> Bool {
    if relationRaw == WebCore.CSSSelector.Relation.DescendantSpace.rawValue {
        return true
    }
    if relationRaw == WebCore.CSSSelector.Relation.Child.rawValue {
        return hasRelation != .Child
    }
    if rfIsSiblingCombinator(relationRaw) {
        switch hasRelation {
        case .DirectSibling, .IndirectSibling:
            return true
        case .Child, .Descendant, .SiblingChild, .SiblingDescendant, .HostDescendant:
            return false
        default:
            return false
        }
    }
    return false
}

@inline(never)
func makeHasScopeSelectorFromSources(_ compoundSelectors: [SwiftSelectorRef]) -> SwiftHasScopeSelector? {
    guard let first = compoundSelectors.first else {
        return nil
    }
    let outermostRightmostIndex = selectorRightmostInCompoundIndex(first.storage, first.index)
    let outermostRightmostRecord = first.storage.recordAt(outermostRightmostIndex)
    let leftStart: SwiftSelectorRef? =
        if let prec = selectorPrecedingInComplexIndex(first.storage, outermostRightmostIndex) {
            SwiftSelectorRef(storage: first.storage, index: prec)
        } else {
            nil
        }

    let matchPseudoElement = WebCore.CSSSelector.Match.PseudoElement.rawValue
    let matchTag = WebCore.CSSSelector.Match.Tag.rawValue

    var mergedPeers: [SwiftSelectorRef] = []
    mergedPeers.reserveCapacity(compoundSelectors.count * 2)
    var peers: [SwiftSelectorRef] = []
    peers.reserveCapacity(4)
    for i in compoundSelectors.indices {
        let compound = compoundSelectors[i]
        peers.removeAll(keepingCapacity: true)
        var hasTagPeer = false
        let compList = WebCore.CSSSelectorList(compound.storage)
        let compRecords: Span<WebCore.CSSSelectorRecord> = compList.records()
        var cursorOpt: UInt32? = selectorLeftmostInCompoundSpan(compRecords, compound.index)
        while let cursor = cursorOpt {
            if cursor != compound.index {
                let rec = compRecords[Int(cursor)]
                if rec.match != matchPseudoElement {
                    if rec.match == matchTag {
                        hasTagPeer = true
                    }
                    peers.append(SwiftSelectorRef(storage: compound.storage, index: cursor))
                }
            }
            cursorOpt = selectorFollowingInCompoundSpan(compRecords, cursor)
        }
        if peers.isEmpty {
            continue
        }
        if i > 0 && hasTagPeer {
            continue
        }
        mergedPeers.append(contentsOf: peers)
    }

    if mergedPeers.isEmpty {
        return SwiftHasScopeSelector(
            isUniversalWeakScope: true,
            compoundPeers: [],
            compoundRelation: WebCore.CSSSelector.Relation.Subselector.rawValue,
            leftStart: nil
        )
    }
    return SwiftHasScopeSelector(
        isUniversalWeakScope: false,
        compoundPeers: mergedPeers,
        compoundRelation: outermostRightmostRecord.relation,
        leftStart: leftStart
    )
}

func makePseudoClassInvalidationKey(
    _ pseudoClassRaw: UInt8,
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ records: Span<WebCore.CSSSelectorRecord>,
    _ selectorIndex: UInt32,
    atoms: RuleFeatureAtomCache
) -> SwiftPseudoClassInvalidationKey {
    var attributeName = WTF.AtomString()
    var className = WTF.AtomString()
    var tagName = WTF.AtomString()

    let matchId = WebCore.CSSSelector.Match.Id.rawValue
    let matchClass = WebCore.CSSSelector.Match.Class.rawValue
    let matchTag = WebCore.CSSSelector.Match.Tag.rawValue

    var simpleOpt: UInt32? = selectorLeftmostInCompoundSpan(records, selectorIndex)
    while let simpleIdx = simpleOpt {
        let simple = records[Int(simpleIdx)]
        if simple.match == matchId {
            return SwiftPseudoClassInvalidationKey(
                pseudoClass: pseudoClassRaw,
                keyType: .Id,
                keyAtomIdentity: storage.atomIdentityAt(simple.primaryIndex)
            )
        }
        if (simple.match == matchClass || selectorRecordIsEquivalentToClass(simple)) && className.isNull() {
            className = selectorRecordMatchingValue(storage, simple)
        }
        if simple.match == matchTag {
            tagName = rfQNameLower(storage.qnameAt(simple.primaryIndex))
        }
        if selectorRecordIsAttribute(simple.match) && !selectorRecordIsEquivalentToClass(simple) {
            let lower = rfQNameLower(storage.qnameAt(simple.primaryIndex))
            if !rfIsExcludedAttr(lower) {
                attributeName = lower
            }
        }
        simpleOpt = selectorFollowingInCompoundSpan(records, simpleIdx)
    }

    if !attributeName.isEmpty() {
        return SwiftPseudoClassInvalidationKey(
            pseudoClass: pseudoClassRaw,
            keyType: .Attribute,
            keyAtom: attributeName
        )
    }
    if !className.isEmpty() {
        return SwiftPseudoClassInvalidationKey(
            pseudoClass: pseudoClassRaw,
            keyType: .Class,
            keyAtom: className
        )
    }
    if !tagName.isEmpty() {
        if !WebCore.isStarAtomString(tagName) {
            return SwiftPseudoClassInvalidationKey(
                pseudoClass: pseudoClassRaw,
                keyType: .Tag,
                keyAtom: tagName
            )
        }
    }
    return SwiftPseudoClassInvalidationKey(
        pseudoClass: pseudoClassRaw,
        keyType: .Universal,
        keyAtomIdentity: 0
    )
}

@inline(always)
private func rfMixUInt64(_ acc: UInt64, _ value: UInt64) -> UInt64 {
    var h = (acc ^ value) &* 0x9E37_79B9_7F4A_7C15
    h ^= h >> 32
    return h
}

@inline(always)
private func rfShouldSkipForDeduplication(_ record: WebCore.CSSSelectorRecord) -> Bool {
    record.match == WebCore.CSSSelector.Match.PseudoElement.rawValue
        && !selectorPseudoElementIsElementBacked(record.pseudoType)
}

private func selectorListsEqualFull(
    _ lhs: borrowing WebCore.CSSSelectorListStorage,
    _ rhs: borrowing WebCore.CSSSelectorListStorage
) -> Bool {
    let lhsCount = lhs.recordCount()
    let rhsCount = rhs.recordCount()
    if (lhsCount == 0) != (rhsCount == 0) {
        return false
    }
    if lhsCount == 0 {
        return true
    }
    let lhsList = WebCore.CSSSelectorList(lhs)
    let rhsList = WebCore.CSSSelectorList(rhs)
    let lhsRecords: Span<WebCore.CSSSelectorRecord> = lhsList.records()
    let rhsRecords: Span<WebCore.CSSSelectorRecord> = rhsList.records()
    var lStart: UInt32 = 0
    var rStart: UInt32 = 0
    while lStart < lhsCount && rStart < rhsCount {
        if !selectorComplexEqual(lhs, lhsRecords, lStart, rhs, rhsRecords, rStart, ignoreNonElementBackedPseudoElements: false) {
            return false
        }
        lStart = selectorNextComplexStartSpan(lhsRecords, lStart)
        rStart = selectorNextComplexStartSpan(rhsRecords, rStart)
    }
    return (lStart >= lhsCount) == (rStart >= rhsCount)
}

@inline(never)
private func selectorSimpleEqualRare(
    _ lhsStorage: borrowing WebCore.CSSSelectorListStorage,
    _ lhsRecord: WebCore.CSSSelectorRecord,
    _ rhsStorage: borrowing WebCore.CSSSelectorListStorage,
    _ rhsRecord: WebCore.CSSSelectorRecord
) -> Bool {
    let lhsHasRare = lhsRecord.auxIndex != WebCore.CSSSelectorRecord.noIndex
    let rhsHasRare = rhsRecord.auxIndex != WebCore.CSSSelectorRecord.noIndex
    if lhsHasRare != rhsHasRare {
        return false
    }
    guard lhsHasRare else {
        return true
    }

    let lhsPayload = lhsStorage.rarePayloadAt(lhsRecord.auxIndex)
    let rhsPayload = rhsStorage.rarePayloadAt(rhsRecord.auxIndex)
    if lhsPayload.nthA != rhsPayload.nthA
        || lhsPayload.nthB != rhsPayload.nthB
        || lhsPayload.listKind != rhsPayload.listKind
        || lhsRecord.listCount != rhsRecord.listCount
    {
        return false
    }
    if lhsStorage.atomIdentityAt(lhsPayload.serializingValueAtom)
        != rhsStorage.atomIdentityAt(rhsPayload.serializingValueAtom)
    {
        return false
    }
    if lhsStorage.atomIdentityAt(lhsPayload.argumentAtom) != rhsStorage.atomIdentityAt(rhsPayload.argumentAtom) {
        return false
    }

    let lhsSub: WebCore.CSSSelectorListStorage?
    if lhsPayload.sublistIndex != WebCore.CSSSelectorRecord.noIndex {
        lhsSub = lhsStorage.sublistAt(lhsPayload.sublistIndex)
    } else {
        lhsSub = nil
    }
    let rhsSub: WebCore.CSSSelectorListStorage?
    if rhsPayload.sublistIndex != WebCore.CSSSelectorRecord.noIndex {
        rhsSub = rhsStorage.sublistAt(rhsPayload.sublistIndex)
    } else {
        rhsSub = nil
    }
    if (lhsSub == nil) != (rhsSub == nil) {
        return false
    }
    if let lhsSub, let rhsSub {
        if !selectorListsEqualFull(lhsSub, rhsSub) {
            return false
        }
    }

    let count = UInt32(lhsRecord.listCount)
    switch lhsPayload.listKind {
    case .Strings:
        var i: UInt32 = 0
        while i < count {
            if lhsStorage.atomIdentityAt(lhsPayload.listOffset &+ i)
                != rhsStorage.atomIdentityAt(rhsPayload.listOffset &+ i)
            {
                return false
            }
            i &+= 1
        }
    case .Identifiers:
        var i: UInt32 = 0
        while i < count {
            let lOff = lhsPayload.listOffset &+ i
            let rOff = rhsPayload.listOffset &+ i
            if (lhsStorage.intItemAt(lOff) != 0) != (rhsStorage.intItemAt(rOff) != 0) {
                return false
            }
            if lhsStorage.atomIdentityAt(lOff) != rhsStorage.atomIdentityAt(rOff) {
                return false
            }
            i &+= 1
        }
    case .Integers:
        var i: UInt32 = 0
        while i < count {
            if lhsStorage.intItemAt(lhsPayload.listOffset &+ i) != rhsStorage.intItemAt(rhsPayload.listOffset &+ i) {
                return false
            }
            i &+= 1
        }
    default:
        break
    }
    return true
}

func selectorSimpleEqual(
    _ lhsStorage: borrowing WebCore.CSSSelectorListStorage,
    _ lhsRecord: WebCore.CSSSelectorRecord,
    _ rhsStorage: borrowing WebCore.CSSSelectorListStorage,
    _ rhsRecord: WebCore.CSSSelectorRecord
) -> Bool {
    let flagMask: UInt16 =
        ~(WebCore.CSSSelectorRecord.flagIsFirstInComplex | WebCore.CSSSelectorRecord.flagIsLastInComplex)
    if lhsRecord.match != rhsRecord.match
        || (lhsRecord.flags & flagMask) != (rhsRecord.flags & flagMask)
        || lhsRecord.pseudoType != rhsRecord.pseudoType
        || lhsRecord.attributeMatchType != rhsRecord.attributeMatchType
    {
        return false
    }

    let match = lhsRecord.match
    if match == WebCore.CSSSelector.Match.Class.rawValue
        || match == WebCore.CSSSelector.Match.Id.rawValue
    {
        guard lhsStorage.atomIdentityAt(lhsRecord.primaryIndex)
            == rhsStorage.atomIdentityAt(rhsRecord.primaryIndex)
        else {
            return false
        }
        if lhsRecord.auxIndex == WebCore.CSSSelectorRecord.noIndex
            && rhsRecord.auxIndex == WebCore.CSSSelectorRecord.noIndex
        {
            return true
        }
        return selectorSimpleEqualRare(lhsStorage, lhsRecord, rhsStorage, rhsRecord)
    }
    if match == WebCore.CSSSelector.Match.Tag.rawValue {
        return lhsStorage.qnameIdentityAt(lhsRecord.primaryIndex)
            == rhsStorage.qnameIdentityAt(rhsRecord.primaryIndex)
    }
    if selectorRecordIsAttribute(match) {
        guard lhsStorage.qnameIdentityAt(lhsRecord.primaryIndex)
            == rhsStorage.qnameIdentityAt(rhsRecord.primaryIndex)
        else {
            return false
        }
        return lhsStorage.atomIdentityAt(lhsRecord.auxIndex) == rhsStorage.atomIdentityAt(rhsRecord.auxIndex)
    }
    if lhsStorage.atomIdentityAt(lhsRecord.primaryIndex) != rhsStorage.atomIdentityAt(rhsRecord.primaryIndex) {
        return false
    }
    if lhsRecord.auxIndex == WebCore.CSSSelectorRecord.noIndex
        && rhsRecord.auxIndex == WebCore.CSSSelectorRecord.noIndex
    {
        return true
    }
    return selectorSimpleEqualRare(lhsStorage, lhsRecord, rhsStorage, rhsRecord)
}

private func rfQualifiedNamesEqual(
    _ lhs: borrowing WebCore.QualifiedName,
    _ rhs: borrowing WebCore.QualifiedName
) -> Bool {
    guard WebCore.atomStringIdentity(rfQNameLocal(lhs)) == WebCore.atomStringIdentity(rfQNameLocal(rhs)) else {
        return false
    }
    guard WebCore.atomStringIdentity(rfQNameNS(lhs)) == WebCore.atomStringIdentity(rfQNameNS(rhs)) else {
        return false
    }
    return WebCore.atomStringIdentity(rfQNamePrefix(lhs)) == WebCore.atomStringIdentity(rfQNamePrefix(rhs))
}

private func rfQualifiedNameHash(_ qname: borrowing WebCore.QualifiedName) -> UInt64 {
    let localHash = UInt64(rfQNameLocal(qname).existingHash())
    let nsHash = UInt64(rfQNameNS(qname).existingHash())
    let prefixHash = UInt64(rfQNamePrefix(qname).existingHash())
    return rfMixUInt64(localHash | (nsHash << 32), prefixHash)
}

/// Accumulates a hash over rare payload fields and nested selector sublists of `record`.
@inline(never)
private func selectorSimpleHashAccRare(
    _ initialH: UInt64,
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ record: WebCore.CSSSelectorRecord
) -> UInt64 {
    var h = initialH
    let payload = storage.rarePayloadAt(record.auxIndex)
    let nthPacked =
        UInt64(UInt32(bitPattern: payload.nthA))
        | (UInt64(UInt32(bitPattern: payload.nthB)) << 32)
    h = rfMixUInt64(rfMixUInt64(h, 1), nthPacked)
    let rareMeta =
        UInt64(payload.listKind.rawValue)
        | (UInt64(record.listCount) << 8)
    h = rfMixUInt64(h, rareMeta)
    h = rfMixUInt64(h, storage.atomIdentityAt(payload.serializingValueAtom))
    h = rfMixUInt64(h, storage.atomIdentityAt(payload.argumentAtom))

    let sub: WebCore.CSSSelectorListStorage?
    if payload.sublistIndex != WebCore.CSSSelectorRecord.noIndex {
        sub = storage.sublistAt(payload.sublistIndex)
    } else {
        sub = nil
    }
    if let sub {
        h = rfMixUInt64(h, 1)
        let subCount = sub.recordCount()
        if subCount > 0 {
            let subList = WebCore.CSSSelectorList(sub)
            let subRecords: Span<WebCore.CSSSelectorRecord> = subList.records()
            var subStart: UInt32 = 0
            while subStart < subCount {
                h = selectorComplexHashAcc(
                    rfMixUInt64(h, 1),
                    sub,
                    subRecords,
                    subStart,
                    ignoreNonElementBackedPseudoElements: false
                )
                subStart = selectorNextComplexStartSpan(subRecords, subStart)
            }
        }
        h = rfMixUInt64(h, 0)
    } else {
        h = rfMixUInt64(h, 0)
    }

    let count = UInt32(record.listCount)
    switch payload.listKind {
    case .Strings:
        var i: UInt32 = 0
        while i < count {
            h = rfMixUInt64(h, storage.atomIdentityAt(payload.listOffset &+ i))
            i &+= 1
        }
    case .Identifiers:
        var i: UInt32 = 0
        while i < count {
            let off = payload.listOffset &+ i
            let quotedBit: UInt64 = storage.intItemAt(off) != 0 ? 1 : 0
            h = rfMixUInt64(rfMixUInt64(h, storage.atomIdentityAt(off)), quotedBit)
            i &+= 1
        }
    case .Integers:
        var i: UInt32 = 0
        while i < count {
            h = rfMixUInt64(h, UInt64(UInt32(bitPattern: storage.intItemAt(payload.listOffset &+ i))))
            i &+= 1
        }
    default:
        break
    }
    return h
}

private func selectorSimpleHashAcc(
    _ acc: UInt64,
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ record: WebCore.CSSSelectorRecord
) -> UInt64 {
    let flagMask: UInt16 =
        ~(WebCore.CSSSelectorRecord.flagIsFirstInComplex | WebCore.CSSSelectorRecord.flagIsLastInComplex)
    let header =
        UInt64(record.match)
        | (UInt64(record.pseudoType) << 8)
        | (UInt64(record.attributeMatchType) << 16)
        | (UInt64(record.flags & flagMask) << 32)
    var h = rfMixUInt64(acc, header)

    let match = record.match
    if match == WebCore.CSSSelector.Match.Class.rawValue
        || match == WebCore.CSSSelector.Match.Id.rawValue
    {
        h = rfMixUInt64(h, storage.atomIdentityAt(record.primaryIndex))
        if record.auxIndex == WebCore.CSSSelectorRecord.noIndex {
            return rfMixUInt64(h, 0)
        }
        return selectorSimpleHashAccRare(h, storage, record)
    }
    if match == WebCore.CSSSelector.Match.Tag.rawValue {
        return rfMixUInt64(h, storage.qnameIdentityAt(record.primaryIndex))
    }
    if selectorRecordIsAttribute(match) {
        h = rfMixUInt64(h, storage.qnameIdentityAt(record.primaryIndex))
        return rfMixUInt64(h, storage.atomIdentityAt(record.auxIndex))
    }
    h = rfMixUInt64(h, storage.atomIdentityAt(record.primaryIndex))

    guard record.auxIndex != WebCore.CSSSelectorRecord.noIndex else {
        return rfMixUInt64(h, 0)
    }
    return selectorSimpleHashAccRare(h, storage, record)
}

func selectorSimpleHash(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ record: WebCore.CSSSelectorRecord,
    into hasher: inout Swift.Hasher
) {
    let acc = selectorSimpleHashAcc(0xCBF2_9CE4_8422_2325, storage, record)
    hasher.combine(Int(truncatingIfNeeded: acc))
}

func selectorComplexEqual(
    _ lhsStorage: borrowing WebCore.CSSSelectorListStorage,
    _ lhsRecords: Span<WebCore.CSSSelectorRecord>,
    _ lhsStart: UInt32,
    _ rhsStorage: borrowing WebCore.CSSSelectorListStorage,
    _ rhsRecords: Span<WebCore.CSSSelectorRecord>,
    _ rhsStart: UInt32,
    ignoreNonElementBackedPseudoElements: Bool
) -> Bool {
    let lhsCount = UInt32(truncatingIfNeeded: lhsRecords.count)
    let rhsCount = UInt32(truncatingIfNeeded: rhsRecords.count)
    let firstFlag = WebCore.CSSSelectorRecord.flagIsFirstInComplex
    var aIdx = lhsStart
    var bIdx = rhsStart
    var aHas = aIdx < lhsCount
    var bHas = bIdx < rhsCount
    var lhsRelationToRight = WebCore.CSSSelector.Relation.Subselector.rawValue
    var rhsRelationToRight = WebCore.CSSSelector.Relation.Subselector.rawValue

    while true {
        if ignoreNonElementBackedPseudoElements {
            while aHas {
                let aRec = lhsRecords[Int(aIdx)]
                guard rfShouldSkipForDeduplication(aRec) else {
                    break
                }
                lhsRelationToRight = aRec.relation
                if (aRec.flags & firstFlag) != 0 {
                    aHas = false
                } else {
                    aIdx &+= 1
                    aHas = aIdx < lhsCount
                }
            }
            while bHas {
                let bRec = rhsRecords[Int(bIdx)]
                guard rfShouldSkipForDeduplication(bRec) else {
                    break
                }
                rhsRelationToRight = bRec.relation
                if (bRec.flags & firstFlag) != 0 {
                    bHas = false
                } else {
                    bIdx &+= 1
                    bHas = bIdx < rhsCount
                }
            }
        }
        guard aHas && bHas else {
            return !aHas && !bHas
        }
        if lhsRelationToRight != rhsRelationToRight {
            return false
        }
        let aRec = lhsRecords[Int(aIdx)]
        let bRec = rhsRecords[Int(bIdx)]
        if !selectorSimpleEqual(lhsStorage, aRec, rhsStorage, bRec) {
            return false
        }
        let aLast = (aRec.flags & firstFlag) != 0
        let bLast = (bRec.flags & firstFlag) != 0
        if aLast || bLast {
            if aLast && bLast {
                return true
            }
            lhsRelationToRight = aRec.relation
            rhsRelationToRight = bRec.relation
            aHas = !aLast && (aIdx &+ 1) < lhsCount
            bHas = !bLast && (bIdx &+ 1) < rhsCount
            if aHas { aIdx &+= 1 }
            if bHas { bIdx &+= 1 }
            continue
        }
        lhsRelationToRight = aRec.relation
        rhsRelationToRight = bRec.relation
        aIdx &+= 1
        bIdx &+= 1
        aHas = aIdx < lhsCount
        bHas = bIdx < rhsCount
    }
}

func selectorComplexEqual(
    _ lhsStorage: borrowing WebCore.CSSSelectorListStorage,
    _ lhsStart: UInt32,
    _ rhsStorage: borrowing WebCore.CSSSelectorListStorage,
    _ rhsStart: UInt32,
    ignoreNonElementBackedPseudoElements: Bool
) -> Bool {
    let lhsList = WebCore.CSSSelectorList(lhsStorage)
    let rhsList = WebCore.CSSSelectorList(rhsStorage)
    return selectorComplexEqual(
        lhsStorage,
        lhsList.records(),
        lhsStart,
        rhsStorage,
        rhsList.records(),
        rhsStart,
        ignoreNonElementBackedPseudoElements: ignoreNonElementBackedPseudoElements
    )
}

private func selectorComplexHashAcc(
    _ initialAcc: UInt64,
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ records: Span<WebCore.CSSSelectorRecord>,
    _ startIndex: UInt32,
    ignoreNonElementBackedPseudoElements: Bool
) -> UInt64 {
    let count = UInt32(truncatingIfNeeded: records.count)
    let firstFlag = WebCore.CSSSelectorRecord.flagIsFirstInComplex
    var acc = initialAcc
    var idx = startIndex
    var relationToRight = WebCore.CSSSelector.Relation.Subselector.rawValue

    while idx < count {
        var record = records[Int(idx)]
        if ignoreNonElementBackedPseudoElements {
            while rfShouldSkipForDeduplication(record) {
                relationToRight = record.relation
                if (record.flags & firstFlag) != 0 {
                    return rfMixUInt64(acc, 0)
                }
                idx &+= 1
                if idx >= count {
                    return rfMixUInt64(acc, 0)
                }
                record = records[Int(idx)]
            }
        }
        acc = rfMixUInt64(acc, 0x0100 | UInt64(relationToRight))
        acc = selectorSimpleHashAcc(acc, storage, record)
        if (record.flags & firstFlag) != 0 {
            return rfMixUInt64(acc, 0)
        }
        relationToRight = record.relation
        idx &+= 1
    }
    return rfMixUInt64(acc, 0)
}

@inline(always)
func selectorComplexHashValue(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ records: Span<WebCore.CSSSelectorRecord>,
    _ startIndex: UInt32,
    ignoreNonElementBackedPseudoElements: Bool
) -> UInt64 {
    selectorComplexHashAcc(
        0xCBF2_9CE4_8422_2325,
        storage,
        records,
        startIndex,
        ignoreNonElementBackedPseudoElements: ignoreNonElementBackedPseudoElements
    )
}

func selectorComplexHashValue(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ startIndex: UInt32,
    ignoreNonElementBackedPseudoElements: Bool
) -> UInt64 {
    let list = WebCore.CSSSelectorList(storage)
    return selectorComplexHashValue(
        storage,
        list.records(),
        startIndex,
        ignoreNonElementBackedPseudoElements: ignoreNonElementBackedPseudoElements
    )
}

func selectorComplexHash(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ startIndex: UInt32,
    ignoreNonElementBackedPseudoElements: Bool,
    into hasher: inout Swift.Hasher
) {
    let acc = selectorComplexHashValue(
        storage,
        startIndex,
        ignoreNonElementBackedPseudoElements: ignoreNonElementBackedPseudoElements
    )
    hasher.combine(Int(truncatingIfNeeded: acc))
}

/// Bitwise-copyable deduplication entry indexing `SwiftRuleSetState.selectorStorages` without C++ refcount traffic.
struct SwiftSelectorDeduplicationKey: Hashable, BitwiseCopyable {
    static let emptySlot: UInt32 = 0xFFFF_FFFF

    var storageSlot: UInt32
    var startIndex: UInt32
    var precomputedHash: Int

    func hash(into hasher: inout Swift.Hasher) {
        hasher.combine(precomputedHash)
    }
}

/// Scope `@scope (start) to (end)` selector storage pair passed into `SwiftRuleFeatureSet.collectFeatures`.
struct SwiftScopeRulePair {
    var scopeStart: WebCore.CSSSelectorListStorage?
    var scopeEnd: WebCore.CSSSelectorListStorage?
}

/// 256-bit inline bitset for `UInt8` `CSSSelector::PseudoClass` raw values (O(1) single-shift lookup, zero heap allocation).
struct PseudoClassBitset256: BitwiseCopyable, Sendable {
    var w0: UInt64 = 0
    var w1: UInt64 = 0
    var w2: UInt64 = 0
    var w3: UInt64 = 0

    @inline(always)
    mutating func insert(_ raw: UInt8) {
        let bit = UInt64(1) << (raw & 63)
        switch raw >> 6 {
        case 0: w0 |= bit
        case 1: w1 |= bit
        case 2: w2 |= bit
        default: w3 |= bit
        }
    }

    @inline(always)
    mutating func formUnion(_ other: PseudoClassBitset256) {
        w0 |= other.w0
        w1 |= other.w1
        w2 |= other.w2
        w3 |= other.w3
    }

    @inline(always)
    func contains(_ raw: UInt8) -> Bool {
        let bit = UInt64(1) << (raw & 63)
        switch raw >> 6 {
        case 0: return (w0 & bit) != 0
        case 1: return (w1 & bit) != 0
        case 2: return (w2 & bit) != 0
        default: return (w3 & bit) != 0
        }
    }
}

/// Flat open-addressed Fibonacci-hashed `UInt64` atom identity set with zero SipHash overhead.
struct AtomIdSet: Sendable {
    private var slots: ContiguousArray<UInt64> = []
    private var shift: UInt32 = 63
    private var nonZeroCount: Int = 0
    private var hasZero: Bool = false

    @inline(always)
    var count: Int {
        nonZeroCount &+ (hasZero ? 1 : 0)
    }

    @inline(always)
    var isEmpty: Bool {
        nonZeroCount == 0 && !hasZero
    }

    @inline(always)
    func contains(_ key: UInt64) -> Bool {
        if key == 0 {
            return hasZero
        }
        let s = slots.span
        let n = s.count
        if n == 0 {
            return false
        }
        let mask = n &- 1
        var idx = Int(truncatingIfNeeded: (key &* 0x9E37_79B9_7F4A_7C15) >> shift)
        while true {
            let cur = s[idx]
            if cur == key {
                return true
            }
            if cur == 0 {
                return false
            }
            idx = (idx &+ 1) & mask
        }
    }

    @inline(never)
    private mutating func rehash(to newCap: Int) {
        let newShift = UInt32(64 &- newCap.trailingZeroBitCount)
        var next = ContiguousArray<UInt64>(repeating: 0, count: newCap)
        let mask = newCap &- 1
        do {
            let oldSpan = slots.span
            let oldCount = oldSpan.count
            var nextSpan = next.mutableSpan
            var i = 0
            while i < oldCount {
                let k = oldSpan[i]
                if k != 0 {
                    var idx = Int(truncatingIfNeeded: (k &* 0x9E37_79B9_7F4A_7C15) >> newShift)
                    while nextSpan[idx] != 0 {
                        idx = (idx &+ 1) & mask
                    }
                    nextSpan[idx] = k
                }
                i &+= 1
            }
        }
        slots = next
        shift = newShift
    }

    mutating func reserveCapacity(_ minimumCapacity: Int) {
        if minimumCapacity <= 0 {
            return
        }
        var cap = slots.isEmpty ? 16 : slots.count
        while minimumCapacity &* 10 > cap &* 7 {
            cap &*= 2
        }
        if cap > slots.count {
            rehash(to: cap)
        }
    }

    @discardableResult
    mutating func insert(_ key: UInt64) -> (inserted: Bool, memberAfterInsert: UInt64) {
        if key == 0 {
            if hasZero {
                return (false, 0)
            }
            hasZero = true
            return (true, 0)
        }
        if (nonZeroCount &+ 1) &* 10 > slots.count &* 7 {
            rehash(to: slots.isEmpty ? 16 : slots.count &* 2)
        }
        var s = slots.mutableSpan
        let mask = s.count &- 1
        var idx = Int(truncatingIfNeeded: (key &* 0x9E37_79B9_7F4A_7C15) >> shift)
        while true {
            let cur = s[idx]
            if cur == key {
                return (false, key)
            }
            if cur == 0 {
                s[idx] = key
                nonZeroCount &+= 1
                return (true, key)
            }
            idx = (idx &+ 1) & mask
        }
    }

    mutating func formUnion(_ other: borrowing AtomIdSet) {
        if other.isEmpty {
            return
        }
        if isEmpty {
            hasZero = other.hasZero
            nonZeroCount = other.nonZeroCount
            slots = other.slots
            shift = other.shift
            return
        }
        if other.hasZero {
            hasZero = true
        }
        if other.nonZeroCount > 0 {
            reserveCapacity(nonZeroCount &+ other.nonZeroCount)
            let otherSpan = other.slots.span
            let otherLen = otherSpan.count
            var i = 0
            while i < otherLen {
                let k = otherSpan[i]
                if k != 0 {
                    _ = insert(k)
                }
                i &+= 1
            }
        }
    }

    mutating func removeAll(keepingCapacity: Bool = false) {
        hasZero = false
        nonZeroCount = 0
        if keepingCapacity && !slots.isEmpty {
            var s = slots.mutableSpan
            let n = s.count
            var i = 0
            while i < n {
                s[i] = 0
                i &+= 1
            }
        } else {
            slots.removeAll()
            shift = 63
        }
    }
}

private struct PackedRuleFeature: BitwiseCopyable {
    var storageSlot: UInt32
    var selectorIndex: UInt16
    var selectorListIndex: UInt16
    var rulePosition: UInt32
    var relationRaw: UInt8
    var hasRelationRaw: UInt8       // 255 = nil
    var isNegationRaw: UInt8
    var _pad: UInt8 = 0
    var invStorageSlot: UInt32      // UInt32.max = nil
    var invSelectorIndex: UInt32
    var scopeSlot: UInt32           // UInt32.max = nil
    var next: UInt32 = RuleFeatureTable.noIndex
}

/// Open-addressed Fibonacci-hashed table mapping `UInt64` atom identities to pooled `BitwiseCopyable`
/// `PackedRuleFeature` chains with deduplicated `CSSSelectorListStorage` and `SwiftHasScopeSelector` pools.
struct RuleFeatureTable {
    static let noIndex: UInt32 = .max
    private static let fibMultiplier: UInt64 = 0x9E37_79B9_7F4A_7C15

    private struct Slot: BitwiseCopyable {
        var key: UInt64 = 0
        var head: UInt32 = RuleFeatureTable.noIndex
        var count: UInt32 = 0
    }

    private var slots: ContiguousArray<Slot> = []
    private var shift: Int = 63
    private var keyCount: Int = 0
    private var entries: ContiguousArray<PackedRuleFeature> = []
    private var storages: ContiguousArray<WebCore.CSSSelectorListStorage> = []
    private var lastStorageId: UInt = 0
    private var lastStorageSlot: UInt32 = .max
    private var scopePool: ContiguousArray<SwiftHasScopeSelector> = []

    var isEmpty: Bool { keyCount == 0 }
    var count: Int { keyCount }

    @inline(never)
    private mutating func appendNewStorage(_ storage: borrowing WebCore.CSSSelectorListStorage, id: UInt) -> UInt32 {
        let slot = UInt32(truncatingIfNeeded: storages.count)
        storages.append(copy storage)
        lastStorageId = id
        lastStorageSlot = slot
        return slot
    }

    @inline(always)
    private mutating func internStorage(_ storage: borrowing WebCore.CSSSelectorListStorage) -> UInt32 {
        let id = storage.storageIdentity()
        if id == lastStorageId && lastStorageSlot != Self.noIndex {
            return lastStorageSlot
        }
        return appendNewStorage(storage, id: id)
    }

    @inline(never)
    private mutating func rehash(to newCap: Int) {
        let cap = newCap < 8 ? 8 : newCap
        let mask = cap &- 1
        let newShift = 64 &- cap.trailingZeroBitCount
        var newSlots = ContiguousArray<Slot>(repeating: Slot(), count: cap)
        do {
            let oldSpan = slots.span
            let oldCap = oldSpan.count
            var newSpan = newSlots.mutableSpan
            var i = 0
            while i < oldCap {
                let s = oldSpan[i]
                if s.key != 0 {
                    var slot = Int((s.key &* Self.fibMultiplier) >> newShift)
                    while newSpan[slot].key != 0 {
                        slot = (slot &+ 1) & mask
                    }
                    newSpan[slot] = s
                }
                i &+= 1
            }
        }
        slots = newSlots
        shift = newShift
    }

    mutating func reserveCapacity(_ minimumKeys: Int) {
        guard minimumKeys > 0 else { return }
        let needed = minimumKeys &* 2
        if needed <= slots.count { return }
        var cap = slots.isEmpty ? 8 : slots.count
        while cap < needed {
            cap &*= 2
        }
        rehash(to: cap)
    }

    @inline(never)
    private mutating func appendPackedEntry(_ packedValue: PackedRuleFeature, forKey key: UInt64) {
        if slots.isEmpty {
            rehash(to: 8)
        } else if (keyCount &+ 1) &* 10 >= slots.count &* 7 {
            rehash(to: slots.count &* 2)
        }
        var packed = packedValue
        var slotsSpan = slots.mutableSpan
        let mask = slotsSpan.count &- 1
        var slot = Int((key &* Self.fibMultiplier) >> shift)
        while true {
            let s = slotsSpan[slot]
            if s.key == key {
                packed.next = s.head
                let entryIdx = UInt32(truncatingIfNeeded: entries.count)
                entries.append(packed)
                slotsSpan[slot] = Slot(key: key, head: entryIdx, count: s.count &+ 1)
                return
            }
            if s.key == 0 {
                packed.next = Self.noIndex
                let entryIdx = UInt32(truncatingIfNeeded: entries.count)
                entries.append(packed)
                slotsSpan[slot] = Slot(key: key, head: entryIdx, count: 1)
                keyCount &+= 1
                return
            }
            slot = (slot &+ 1) & mask
        }
    }

    mutating func appendPacked(
        selectorStorage: borrowing WebCore.CSSSelectorListStorage,
        selectorIndex: UInt16,
        selectorListIndex: UInt16,
        rulePosition: UInt32,
        matchElement: SwiftMatchElement,
        isNegation: WebCore.Style.IsNegation,
        invalidationSelector: SwiftSelectorRef?,
        scopeSelector: SwiftHasScopeSelector?,
        forKey key: UInt64
    ) {
        guard key != 0 else { return }
        let storageSlot = internStorage(selectorStorage)
        let invStorageSlot: UInt32
        let invSelectorIndex: UInt32
        if let inv = invalidationSelector {
            invStorageSlot = internStorage(inv.storage)
            invSelectorIndex = inv.index
        } else {
            invStorageSlot = Self.noIndex
            invSelectorIndex = 0
        }
        let scopeSlot: UInt32
        if let scope = scopeSelector {
            scopeSlot = UInt32(truncatingIfNeeded: scopePool.count)
            scopePool.append(scope)
        } else {
            scopeSlot = Self.noIndex
        }
        let packed = PackedRuleFeature(
            storageSlot: storageSlot,
            selectorIndex: selectorIndex,
            selectorListIndex: selectorListIndex,
            rulePosition: rulePosition,
            relationRaw: matchElement.relation.rawValue,
            hasRelationRaw: matchElement.hasRelation?.rawValue ?? 255,
            isNegationRaw: isNegation == .Yes ? 1 : 0,
            invStorageSlot: invStorageSlot,
            invSelectorIndex: invSelectorIndex,
            scopeSlot: scopeSlot
        )
        appendPackedEntry(packed, forKey: key)
    }

    @inline(never)
    mutating func appendPackedRaw(
        selectorStorage: borrowing WebCore.CSSSelectorListStorage,
        selectorIndex: UInt16,
        selectorListIndex: UInt16,
        rulePosition: UInt32,
        relationRaw: UInt8,
        hasRelationRaw: UInt8,
        isNegationRaw: UInt8,
        invStorageSameAsRule: Bool,
        invStorage: WebCore.CSSSelectorListStorage?,
        invSelectorIndex: UInt32,
        scopeSelector: SwiftHasScopeSelector?,
        forKey key: UInt64
    ) {
        guard key != 0 else { return }
        let storageSlot = internStorage(selectorStorage)
        let invStorageSlot: UInt32
        let invIdx: UInt32
        if invStorageSameAsRule {
            invStorageSlot = storageSlot
            invIdx = invSelectorIndex
        } else if let invStorage {
            invStorageSlot = internStorage(invStorage)
            invIdx = invSelectorIndex
        } else {
            invStorageSlot = Self.noIndex
            invIdx = 0
        }
        let scopeSlot: UInt32
        if let scope = scopeSelector {
            scopeSlot = UInt32(truncatingIfNeeded: scopePool.count)
            scopePool.append(scope)
        } else {
            scopeSlot = Self.noIndex
        }
        let packed = PackedRuleFeature(
            storageSlot: storageSlot,
            selectorIndex: selectorIndex,
            selectorListIndex: selectorListIndex,
            rulePosition: rulePosition,
            relationRaw: relationRaw,
            hasRelationRaw: hasRelationRaw,
            isNegationRaw: isNegationRaw,
            invStorageSlot: invStorageSlot,
            invSelectorIndex: invIdx,
            scopeSlot: scopeSlot
        )
        appendPackedEntry(packed, forKey: key)
    }

    mutating func append(_ feature: borrowing SwiftRuleFeature, forKey key: UInt64) {
        appendPacked(
            selectorStorage: feature.selectorStorage,
            selectorIndex: feature.selectorIndex,
            selectorListIndex: feature.selectorListIndex,
            rulePosition: feature.rulePosition,
            matchElement: feature.matchElement,
            isNegation: feature.isNegation,
            invalidationSelector: feature.invalidationSelector,
            scopeSelector: feature.scopeSelector,
            forKey: key
        )
    }

    mutating func merge(from other: borrowing RuleFeatureTable) {
        guard !other.entries.isEmpty else { return }
        if entries.isEmpty {
            slots = other.slots
            shift = other.shift
            keyCount = other.keyCount
            entries = other.entries
            storages = other.storages
            lastStorageId = other.lastStorageId
            lastStorageSlot = other.lastStorageSlot
            scopePool = other.scopePool
            return
        }
        reserveCapacity(keyCount &+ other.keyCount)
        entries.reserveCapacity(entries.count &+ other.entries.count)

        let otherStorageCount = other.storages.count
        if otherStorageCount > 0 {
            storages.reserveCapacity(storages.count &+ otherStorageCount)
        }
        var smallRemap = InlineArray<16, UInt32>(repeating: 0)
        var overflowRemap: ContiguousArray<UInt32> = []
        if otherStorageCount > 16 {
            overflowRemap.reserveCapacity(otherStorageCount &- 16)
        }
        var s = 0
        while s < otherStorageCount {
            let mapped = internStorage(other.storages[s])
            if s < 16 {
                smallRemap[s] = mapped
            } else {
                overflowRemap.append(mapped)
            }
            s &+= 1
        }

        let scopeBase = UInt32(truncatingIfNeeded: scopePool.count)
        if !other.scopePool.isEmpty {
            scopePool.reserveCapacity(scopePool.count &+ other.scopePool.count)
            scopePool.append(contentsOf: other.scopePool)
        }

        let otherSlotsSpan = other.slots.span
        let otherEntriesSpan = other.entries.span
        let cap = otherSlotsSpan.count
        var smallChain = InlineArray<32, UInt32>(repeating: 0)
        var overflowChain: ContiguousArray<UInt32> = []
        var i = 0
        while i < cap {
            let slot = otherSlotsSpan[i]
            if slot.key != 0 && slot.head != Self.noIndex {
                var chainLen = 0
                var idx = slot.head
                while idx != Self.noIndex {
                    if chainLen < 32 {
                        smallChain[chainLen] = idx
                    } else {
                        if chainLen == 32 {
                            overflowChain.removeAll(keepingCapacity: true)
                        }
                        overflowChain.append(idx)
                    }
                    chainLen &+= 1
                    idx = otherEntriesSpan[Int(idx)].next
                }
                var rev = chainLen
                while rev > 0 {
                    rev &-= 1
                    let eIdx = rev < 32 ? smallChain[rev] : overflowChain[rev &- 32]
                    var packed = otherEntriesSpan[Int(eIdx)]
                    let srcSlot = Int(packed.storageSlot)
                    packed.storageSlot = srcSlot < 16 ? smallRemap[srcSlot] : overflowRemap[srcSlot &- 16]
                    if packed.invStorageSlot != Self.noIndex {
                        let invSrc = Int(packed.invStorageSlot)
                        packed.invStorageSlot = invSrc < 16 ? smallRemap[invSrc] : overflowRemap[invSrc &- 16]
                    }
                    if packed.scopeSlot != Self.noIndex {
                        packed.scopeSlot &+= scopeBase
                    }
                    appendPackedEntry(packed, forKey: slot.key)
                }
            }
            i &+= 1
        }
    }

    mutating func append(contentsOf other: borrowing RuleFeatureTable) {
        merge(from: other)
    }

    private func unpack(_ packed: PackedRuleFeature) -> SwiftRuleFeature {
        let relation = WebCore.Style.MatchElement.Relation(rawValue: packed.relationRaw) ?? .Subject
        let hasRelation: WebCore.Style.MatchElement.HasRelation? =
            packed.hasRelationRaw == 255
            ? nil
            : WebCore.Style.MatchElement.HasRelation(rawValue: packed.hasRelationRaw)
        let isNegation: WebCore.Style.IsNegation = packed.isNegationRaw != 0 ? .Yes : .No
        let invSelector: SwiftSelectorRef? =
            packed.invStorageSlot == Self.noIndex
            ? nil
            : SwiftSelectorRef(
                storage: storages[Int(packed.invStorageSlot)],
                index: packed.invSelectorIndex
            )
        let scopeSelector: SwiftHasScopeSelector? =
            packed.scopeSlot == Self.noIndex
            ? nil
            : scopePool[Int(packed.scopeSlot)]
        return SwiftRuleFeature(
            selectorStorage: storages[Int(packed.storageSlot)],
            selectorIndex: packed.selectorIndex,
            selectorListIndex: packed.selectorListIndex,
            rulePosition: packed.rulePosition,
            matchElement: SwiftMatchElement(relation: relation, hasRelation: hasRelation),
            isNegation: isNegation,
            invalidationSelector: invSelector,
            scopeSelector: scopeSelector
        )
    }

    subscript(_ key: UInt64) -> [SwiftRuleFeature]? {
        guard key != 0, !slots.isEmpty else { return nil }
        let slotsSpan = slots.span
        let mask = slotsSpan.count &- 1
        var slot = Int((key &* Self.fibMultiplier) >> shift)
        while true {
            let s = slotsSpan[slot]
            if s.key == key {
                var result: [SwiftRuleFeature] = []
                result.reserveCapacity(Int(s.count))
                let entriesSpan = entries.span
                var idx = s.head
                while idx != Self.noIndex {
                    let packed = entriesSpan[Int(idx)]
                    result.append(unpack(packed))
                    idx = packed.next
                }
                result.reverse()
                return result
            }
            if s.key == 0 {
                return nil
            }
            slot = (slot &+ 1) & mask
        }
    }

    mutating func removeAll(keepingCapacity: Bool = false) {
        keyCount = 0
        entries.removeAll(keepingCapacity: keepingCapacity)
        storages.removeAll(keepingCapacity: keepingCapacity)
        lastStorageId = 0
        lastStorageSlot = Self.noIndex
        scopePool.removeAll(keepingCapacity: keepingCapacity)
        if keepingCapacity && !slots.isEmpty {
            var s = slots.mutableSpan
            let n = s.count
            var i = 0
            while i < n {
                s[i] = Slot()
                i &+= 1
            }
        } else {
            slots.removeAll()
            shift = 63
        }
    }
}

/// Immutable `let`-only snapshot of aggregated `ScopeRuleSets` features, read via a single pointer load with zero
/// `swift_beginAccess` or struct value-witness copies.
final class FrozenScopeFeatures {
    let retainedAtoms: ContiguousArray<WTF.AtomString>
    let idsInRules: AtomIdSet
    let idsMatchingAncestorsInRules: AtomIdSet
    let classesInRules: AtomIdSet
    let attributeLowercaseLocalNamesInRules: AtomIdSet
    let attributeLocalNamesInRules: AtomIdSet
    let contentAttributeNamesInRules: AtomIdSet
    let partNamesInRules: AtomIdSet
    let idRules: RuleFeatureTable
    let classRules: RuleFeatureTable
    let attributeRules: RuleFeatureTable
    let pseudoClassRules: [SwiftPseudoClassInvalidationKey: [SwiftRuleFeature]]
    let hasPseudoClassRules: [SwiftPseudoClassInvalidationKey: [SwiftRuleFeature]]
    let siblingRules: [SwiftRuleFeature]
    let uncommonAttributeRules: [SwiftRuleFeature]
    let classesAffectingHost: AtomIdSet
    let attributesAffectingHost: AtomIdSet
    let pseudoClassesAffectingHostBits: PseudoClassBitset256
    let pseudoClassesBits: PseudoClassBitset256
    let usesFirstLineRules: Bool
    let usesFirstLetterRules: Bool
    let hasStartingStyleRules: Bool
    let usesHasPseudoClass: Bool
    let usesMatchElementMask: UInt32

    init() {
        self.retainedAtoms = []
        self.idsInRules = AtomIdSet()
        self.idsMatchingAncestorsInRules = AtomIdSet()
        self.classesInRules = AtomIdSet()
        self.attributeLowercaseLocalNamesInRules = AtomIdSet()
        self.attributeLocalNamesInRules = AtomIdSet()
        self.contentAttributeNamesInRules = AtomIdSet()
        self.partNamesInRules = AtomIdSet()
        self.idRules = RuleFeatureTable()
        self.classRules = RuleFeatureTable()
        self.attributeRules = RuleFeatureTable()
        self.pseudoClassRules = [:]
        self.hasPseudoClassRules = [:]
        self.siblingRules = []
        self.uncommonAttributeRules = []
        self.classesAffectingHost = AtomIdSet()
        self.attributesAffectingHost = AtomIdSet()
        self.pseudoClassesAffectingHostBits = PseudoClassBitset256()
        self.pseudoClassesBits = PseudoClassBitset256()
        self.usesFirstLineRules = false
        self.usesFirstLetterRules = false
        self.hasStartingStyleRules = false
        self.usesHasPseudoClass = false
        self.usesMatchElementMask = 0
    }

    init(_ source: consuming SwiftRuleFeatureSet) {
        self.retainedAtoms = source.retainedAtoms
        self.idsInRules = source.idsInRules
        self.idsMatchingAncestorsInRules = source.idsMatchingAncestorsInRules
        self.classesInRules = source.classesInRules
        self.attributeLowercaseLocalNamesInRules = source.attributeLowercaseLocalNamesInRules
        self.attributeLocalNamesInRules = source.attributeLocalNamesInRules
        self.contentAttributeNamesInRules = source.contentAttributeNamesInRules
        self.partNamesInRules = source.partNamesInRules
        self.idRules = source.idRules
        self.classRules = source.classRules
        self.attributeRules = source.attributeRules
        self.pseudoClassRules = source.pseudoClassRules
        self.hasPseudoClassRules = source.hasPseudoClassRules
        self.siblingRules = source.siblingRules
        self.uncommonAttributeRules = source.uncommonAttributeRules
        self.classesAffectingHost = source.classesAffectingHost
        self.attributesAffectingHost = source.attributesAffectingHost
        self.pseudoClassesAffectingHostBits = source.pseudoClassesAffectingHostBits
        self.pseudoClassesBits = source.pseudoClassesBits
        self.usesFirstLineRules = source.usesFirstLineRules
        self.usesFirstLetterRules = source.usesFirstLetterRules
        self.hasStartingStyleRules = source.hasStartingStyleRules
        self.usesHasPseudoClass = source.usesHasPseudoClass
        self.usesMatchElementMask = source.usesMatchElementMask
    }
}

/// Pure-Swift implementation of `WebCore::Style::RuleFeatureSet` invalidation feature collection and set merging.
struct SwiftRuleFeatureSet: ~Copyable {
    fileprivate struct CollectedInvalidationFeature: BitwiseCopyable {
        static let kindId: UInt8 = 0
        static let kindClass: UInt8 = 1
        static let kindAttribute: UInt8 = 2
        static let kindPseudoClass: UInt8 = 3
        static let kindHasPseudoClass: UInt8 = 4
        static let noStorageSlot: UInt32 = 0xFFFF_FFFF
        static let currentRuleStorageSlot: UInt32 = 0xFFFF_FFFE

        var atomKey: UInt64 = 0
        var invalidationKey = SwiftPseudoClassInvalidationKey(pseudoClass: 0, keyType: .Universal, keyAtomIdentity: 0)
        var selectorStorageSlot: UInt32 = CollectedInvalidationFeature.noStorageSlot
        var selectorIndex: UInt32 = 0
        var scopeSourceOffset: UInt32 = 0
        var scopeSourceCount: UInt16 = 0
        var kind: UInt8 = 0
        var relationRaw: UInt8 = 0
        var hasRelationRaw: UInt8 = 255
        var isNegationRaw: UInt8 = 0
        var isExcludedAttr: Bool = false
    }

    fileprivate struct SelectorFeatures {
        var items: ContiguousArray<CollectedInvalidationFeature> = []
        var scratchStorages: ContiguousArray<WebCore.CSSSelectorListStorage> = []
        var scratchScopeSources: ContiguousArray<SwiftSelectorRef> = []

        mutating func prepareForRule() {
            if items.capacity == 0 {
                items.reserveCapacity(16)
            } else {
                items.removeAll(keepingCapacity: true)
            }
            if !scratchStorages.isEmpty {
                scratchStorages.removeAll(keepingCapacity: true)
            }
            if !scratchScopeSources.isEmpty {
                scratchScopeSources.removeAll(keepingCapacity: true)
            }
        }

        mutating func clearKeepingCapacity() {
            items.removeAll(keepingCapacity: true)
            if !scratchStorages.isEmpty {
                scratchStorages.removeAll(keepingCapacity: true)
            }
            if !scratchScopeSources.isEmpty {
                scratchScopeSources.removeAll(keepingCapacity: true)
            }
        }

        @inline(never)
        mutating func internScratchStorage(_ storage: borrowing WebCore.CSSSelectorListStorage) -> UInt32 {
            let slot = UInt32(truncatingIfNeeded: scratchStorages.count)
            scratchStorages.append(copy storage)
            return slot
        }

        @inline(never)
        mutating func appendScopeSources(
            hasRef: SwiftSelectorRef,
            outerSlice: ArraySlice<SwiftSelectorRef>
        ) -> (offset: UInt32, count: UInt16) {
            let offset = UInt32(truncatingIfNeeded: scratchScopeSources.count)
            scratchScopeSources.append(contentsOf: outerSlice)
            scratchScopeSources.append(hasRef)
            return (offset, UInt16(truncatingIfNeeded: outerSlice.count &+ 1))
        }
    }

    fileprivate struct ExcludedAttrKeys {
        var classKey: UInt64 = 0
        var idKey: UInt64 = 0
        var styleKey: UInt64 = 0
        var atoms: ContiguousArray<WTF.AtomString> = []

        @inline(never)
        mutating func ensurePopulated() {
            let classAtom = makeAtomString("class")
            let idAtom = makeAtomString("id")
            let styleAtom = makeAtomString("style")
            classKey = WebCore.atomStringIdentity(classAtom)
            idKey = WebCore.atomStringIdentity(idAtom)
            styleKey = WebCore.atomStringIdentity(styleAtom)
            atoms.removeAll(keepingCapacity: true)
            atoms.reserveCapacity(3)
            atoms.append(classAtom)
            atoms.append(idAtom)
            atoms.append(styleAtom)
        }

        @inline(always)
        mutating func isExcluded(_ lowerId: UInt64) -> Bool {
            if classKey == 0 {
                ensurePopulated()
            }
            return lowerId == classKey || lowerId == idKey || lowerId == styleKey
        }
    }

    struct CollectionContext: ~Copyable {
        private var seenSelectorSubcomponents: ContiguousArray<SwiftSelectorDeduplicationKey> = []
        private var occupiedCount: Int = 0
        fileprivate var scratchFeatures = SelectorFeatures()
        fileprivate var scratchOuterCompounds: ContiguousArray<SwiftSelectorRef> = []
        fileprivate var excludedAttrKeys = ExcludedAttrKeys()

        mutating func reset() {
            if occupiedCount > 0 {
                let emptyKey = SwiftSelectorDeduplicationKey(
                    storageSlot: SwiftSelectorDeduplicationKey.emptySlot,
                    startIndex: 0,
                    precomputedHash: 0
                )
                var i = 0
                let n = seenSelectorSubcomponents.count
                while i < n {
                    seenSelectorSubcomponents[i] = emptyKey
                    i &+= 1
                }
                occupiedCount = 0
            }
            scratchFeatures.clearKeepingCapacity()
            scratchOuterCompounds.removeAll(keepingCapacity: true)
        }

        mutating func reserveForRules(_ count: Int) {
            if scratchOuterCompounds.capacity < 8 {
                scratchOuterCompounds.reserveCapacity(8)
            }
            let minTable = (count &* 10) / 7 &+ 1
            if seenSelectorSubcomponents.count < minTable {
                var newCap = seenSelectorSubcomponents.isEmpty ? 256 : seenSelectorSubcomponents.count &* 2
                while newCap < minTable && newCap < 16384 {
                    newCap &*= 2
                }
                growTable(to: newCap)
            }
        }

        @inline(never)
        private mutating func growTable(to requestedCapacity: Int = 0) {
            let newCapacity =
                requestedCapacity > 0
                ? requestedCapacity
                : (seenSelectorSubcomponents.isEmpty ? 256 : seenSelectorSubcomponents.count &* 2)
            let empty = SwiftSelectorDeduplicationKey(
                storageSlot: SwiftSelectorDeduplicationKey.emptySlot,
                startIndex: 0,
                precomputedHash: 0
            )
            var nextTable = ContiguousArray<SwiftSelectorDeduplicationKey>(repeating: empty, count: newCapacity)
            let mask = newCapacity &- 1
            do {
                let oldSpan = seenSelectorSubcomponents.span
                let oldCount = oldSpan.count
                var nextSpan = nextTable.mutableSpan
                var i = 0
                while i < oldCount {
                    let entry = oldSpan[i]
                    if entry.storageSlot != SwiftSelectorDeduplicationKey.emptySlot {
                        var pos = entry.precomputedHash & mask
                        while nextSpan[pos].storageSlot != SwiftSelectorDeduplicationKey.emptySlot {
                            pos = (pos &+ 1) & mask
                        }
                        nextSpan[pos] = entry
                    }
                    i &+= 1
                }
            }
            seenSelectorSubcomponents = nextTable
        }

        @inline(never)
        private static func isDuplicateSelector(
            existing: SwiftSelectorDeduplicationKey,
            storage: borrowing WebCore.CSSSelectorListStorage,
            records: Span<WebCore.CSSSelectorRecord>,
            startIndex: UInt32,
            selectorStorages: Span<WebCore.CSSSelectorListStorage>
        ) -> Bool {
            let idx = Int(existing.storageSlot)
            guard idx < selectorStorages.count else {
                return false
            }
            let existingStorage = selectorStorages[idx]
            let existingList = WebCore.CSSSelectorList(existingStorage)
            let existingRecords: Span<WebCore.CSSSelectorRecord> = existingList.records()
            return selectorComplexEqual(
                existingStorage,
                existingRecords,
                existing.startIndex,
                storage,
                records,
                startIndex,
                ignoreNonElementBackedPseudoElements: true
            )
        }

        /// Inserts `(storageSlot, startIndex)` into the deduplication table if not already present.
        mutating func insertIfUnique(
            _ storage: borrowing WebCore.CSSSelectorListStorage,
            records: Span<WebCore.CSSSelectorRecord>,
            storageSlot: UInt32,
            startIndex: UInt32,
            selectorStorages: Span<WebCore.CSSSelectorListStorage>
        ) -> Bool {
            if (occupiedCount &+ 1) &* 10 > seenSelectorSubcomponents.count &* 7 {
                growTable()
            }
            let rawHash: UInt64
            if startIndex == 0 {
                let cached = storage.cachedDedupHash0()
                if cached != 0 {
                    rawHash = cached
                } else {
                    let computed =
                        selectorComplexHashValue(
                            storage,
                            records,
                            0,
                            ignoreNonElementBackedPseudoElements: true
                        ) | 1
                    storage.setCachedDedupHash0(computed)
                    rawHash = computed
                }
            } else {
                rawHash = selectorComplexHashValue(
                    storage,
                    records,
                    startIndex,
                    ignoreNonElementBackedPseudoElements: true
                )
            }
            let hashValue = Int(truncatingIfNeeded: rawHash)
            var tableSpan = seenSelectorSubcomponents.mutableSpan
            let mask = tableSpan.count &- 1
            var pos = hashValue & mask
            while true {
                let existing = tableSpan[pos]
                if existing.storageSlot == SwiftSelectorDeduplicationKey.emptySlot {
                    tableSpan[pos] = SwiftSelectorDeduplicationKey(
                        storageSlot: storageSlot,
                        startIndex: startIndex,
                        precomputedHash: hashValue
                    )
                    occupiedCount &+= 1
                    return true
                }
                if existing.precomputedHash == hashValue {
                    if existing.storageSlot == storageSlot && existing.startIndex == startIndex {
                        return false
                    }
                    if Self.isDuplicateSelector(
                        existing: existing,
                        storage: storage,
                        records: records,
                        startIndex: startIndex,
                        selectorStorages: selectorStorages
                    ) {
                        return false
                    }
                }
                pos = (pos &+ 1) & mask
            }
        }
    }

    private struct RecursiveCollectionContext {
        var matchElement: SwiftMatchElement = SwiftMatchElement(relation: .Subject, hasRelation: nil)
        var isNegation: WebCore.Style.IsNegation = .No
        var hasPseudoClass: SwiftSelectorRef?
        var isNestedInLogicalCombination: Bool = false
        var crossedScopeBreakingCombinator: Bool = false
        var hasInNonSubjectCompoundOfLogical: Bool = false
    }

    fileprivate var retainedAtomIds = AtomIdSet()
    var retainedAtoms: ContiguousArray<WTF.AtomString> = []
    var idRuleAtoms: ContiguousArray<WTF.AtomString> = []

    var idsInRules = AtomIdSet()
    var idsMatchingAncestorsInRules = AtomIdSet()
    var classesInRules = AtomIdSet()
    var attributeLowercaseLocalNamesInRules = AtomIdSet()
    var attributeLocalNamesInRules = AtomIdSet()
    var contentAttributeNamesInRules = AtomIdSet()
    var partNamesInRules = AtomIdSet()

    var idRules = RuleFeatureTable()
    var classRules = RuleFeatureTable()
    var attributeRules = RuleFeatureTable()
    var pseudoClassRules: [SwiftPseudoClassInvalidationKey: [SwiftRuleFeature]] = [:]
    var hasPseudoClassRules: [SwiftPseudoClassInvalidationKey: [SwiftRuleFeature]] = [:]
    var siblingRules: [SwiftRuleFeature] = []
    var uncommonAttributeRules: [SwiftRuleFeature] = []

    var classesAffectingHost = AtomIdSet()
    var attributesAffectingHost = AtomIdSet()
    var pseudoClassesAffectingHostBits = PseudoClassBitset256()
    var pseudoClassesBits = PseudoClassBitset256()

    var usesFirstLineRules: Bool = false
    var usesFirstLetterRules: Bool = false
    var hasStartingStyleRules: Bool = false
    var usesHasPseudoClass: Bool = false
    var usesMatchElementMask: UInt32 = 0

    var attributeCanonicalLocalNamesInRules: AtomIdSet {
        borrowing get { attributeLowercaseLocalNamesInRules }
    }

    var hasFirstLineRules: Bool {
        borrowing get { usesFirstLineRules }
    }

    var hasFirstLetterRules: Bool {
        borrowing get { usesFirstLetterRules }
    }

    @inline(always)
    private mutating func retainOwnedAtom(_ atom: WTF.AtomString) -> UInt64 {
        let id = WebCore.atomStringIdentity(atom)
        if id != 0 && retainedAtomIds.insert(id).inserted {
            retainedAtoms.append(atom)
        }
        return id
    }

    @inline(always)
    private mutating func retainStorageAtom(
        _ storage: borrowing WebCore.CSSSelectorListStorage,
        at atomIndex: UInt32
    ) -> UInt64 {
        let id = storage.atomIdentityAt(atomIndex)
        if id != 0 && retainedAtomIds.insert(id).inserted {
            retainedAtoms.append(storage.atomAt(atomIndex))
        }
        return id
    }

    @inline(always)
    private mutating func insertIdInRules(
        _ storage: borrowing WebCore.CSSSelectorListStorage,
        at atomIndex: UInt32
    ) -> UInt64 {
        let id = storage.atomIdentityAt(atomIndex)
        if id != 0 && idsInRules.insert(id).inserted {
            let atom = storage.atomAt(atomIndex)
            idRuleAtoms.append(atom)
            if retainedAtomIds.insert(id).inserted {
                retainedAtoms.append(atom)
            }
        }
        return id
    }

    @inline(always)
    private mutating func insertAttributeQNameInRules(
        _ storage: borrowing WebCore.CSSSelectorListStorage,
        at qnameIndex: UInt32
    ) -> UInt64 {
        let lowerId = storage.tagLocalNameIdentityAt(qnameIndex, true)
        let localId = storage.tagLocalNameIdentityAt(qnameIndex, false)
        let newLower = lowerId != 0 && attributeLowercaseLocalNamesInRules.insert(lowerId).inserted
        let newLocal = localId != 0 && attributeLocalNamesInRules.insert(localId).inserted
        if newLower || newLocal {
            retainAttributeQNameAtoms(storage, at: qnameIndex, lowerId: lowerId, localId: localId)
        }
        return lowerId
    }

    @inline(never)
    private mutating func retainAttributeQNameAtoms(
        _ storage: borrowing WebCore.CSSSelectorListStorage,
        at qnameIndex: UInt32,
        lowerId: UInt64,
        localId: UInt64
    ) {
        let qname = storage.qnameAt(qnameIndex)
        if lowerId != 0 && retainedAtomIds.insert(lowerId).inserted {
            retainedAtoms.append(rfQNameLower(qname))
        }
        if localId != 0 && retainedAtomIds.insert(localId).inserted {
            retainedAtoms.append(rfQNameLocal(qname))
        }
    }

    @inline(never)
    private mutating func makeRetainedPseudoClassInvalidationKey(
        _ pseudoClassRaw: UInt8,
        _ storage: borrowing WebCore.CSSSelectorListStorage,
        _ records: Span<WebCore.CSSSelectorRecord>,
        _ selectorIndex: UInt32,
        atoms: RuleFeatureAtomCache
    ) -> SwiftPseudoClassInvalidationKey {
        let key = makePseudoClassInvalidationKey(pseudoClassRaw, storage, records, selectorIndex, atoms: atoms)
        if key.keyType == .Tag || key.keyType == .Attribute || key.keyType == .Class || key.keyType == .Id {
            if key.keyAtomIdentity != 0 && !retainedAtomIds.contains(key.keyAtomIdentity) {
                var simpleOpt: UInt32? = selectorLeftmostInCompoundSpan(records, selectorIndex)
                while let simpleIdx = simpleOpt {
                    let simple = records[Int(simpleIdx)]
                    if simple.match == WebCore.CSSSelector.Match.Id.rawValue {
                        _ = retainStorageAtom(storage, at: simple.primaryIndex)
                    } else if simple.match == WebCore.CSSSelector.Match.Class.rawValue
                        || selectorRecordIsEquivalentToClass(simple)
                    {
                        let idx = selectorRecordIsAttribute(simple.match) ? simple.auxIndex : simple.primaryIndex
                        _ = retainStorageAtom(storage, at: idx)
                    } else if simple.match == WebCore.CSSSelector.Match.Tag.rawValue
                        || selectorRecordIsAttribute(simple.match)
                    {
                        _ = retainOwnedAtom(rfQNameLower(storage.qnameAt(simple.primaryIndex)))
                    }
                    simpleOpt = selectorFollowingInCompoundSpan(records, simpleIdx)
                }
            }
        }
        return key
    }

    borrowing func usesMatchElement(_ relation: WebCore.Style.MatchElement.Relation) -> Bool {
        (usesMatchElementMask & (1 << UInt32(relation.rawValue))) != 0
    }

    mutating func recordMatchElement(_ matchElement: SwiftMatchElement) {
        usesMatchElementMask |= (1 << UInt32(matchElement.relation.rawValue))
    }

    mutating func registerContentAttribute(_ attributeName: WTF.AtomString) {
        guard !attributeName.isEmpty() else { return }
        let id = retainOwnedAtom(attributeName)
        contentAttributeNamesInRules.insert(id)
        if id != 0 {
            attributeLowercaseLocalNamesInRules.insert(id)
            attributeLocalNamesInRules.insert(id)
        }
    }

    mutating func collectPseudoElementFeatures(
        _ ruleData: borrowing SwiftRuleData,
        records: Span<WebCore.CSSSelectorRecord>
    ) {
        guard ruleData.canMatchPseudoElement else { return }
        let matchPseudoElement = WebCore.CSSSelector.Match.PseudoElement.rawValue
        let firstLine = WebCore.CSSSelectorPseudoElement.FirstLine.rawValue
        let firstLetter = WebCore.CSSSelectorPseudoElement.FirstLetter.rawValue
        let count = UInt32(truncatingIfNeeded: records.count)
        let startIdx = UInt32(ruleData.selectorIndex)
        guard startIdx < count else { return }

        var simpleOpt: UInt32? = startIdx
        while let simpleIdx = simpleOpt {
            let simple = records[Int(simpleIdx)]
            if simple.match == matchPseudoElement {
                if simple.pseudoType == firstLine {
                    usesFirstLineRules = true
                } else if simple.pseudoType == firstLetter {
                    usesFirstLetterRules = true
                }
            }
            simpleOpt = selectorFollowingInCompoundSpan(records, simpleIdx)
        }
    }

    private mutating func collectFeaturesFromSelector(
        _ selectorFeatures: inout SelectorFeatures,
        _ outerCompounds: inout ContiguousArray<SwiftSelectorRef>,
        _ excludedAttrKeys: inout ExcludedAttrKeys,
        _ storage: borrowing WebCore.CSSSelectorListStorage,
        records: Span<WebCore.CSSSelectorRecord>,
        startIndex: UInt32,
        matchElement: SwiftMatchElement = SwiftMatchElement(relation: .Subject, hasRelation: nil),
        isTopLevelRuleStorage: Bool = true
    ) {
        if !outerCompounds.isEmpty {
            outerCompounds.removeAll(keepingCapacity: true)
        }
        recursivelyCollectFeaturesFromSelector(
            &selectorFeatures,
            &outerCompounds,
            &excludedAttrKeys,
            storage,
            records: records,
            startIndex: startIndex,
            context: RecursiveCollectionContext(matchElement: matchElement),
            isTopLevelRuleStorage: isTopLevelRuleStorage
        )
    }

    @inline(never)
    private static func recordScopeSourcesForHasPseudo(
        _ selectorFeatures: inout SelectorFeatures,
        context: RecursiveCollectionContext,
        crossedScopeBreakingCombinator: Bool,
        outerSlice: ArraySlice<SwiftSelectorRef>
    ) -> (offset: UInt32, count: UInt16) {
        if context.hasInNonSubjectCompoundOfLogical {
            return (0, 0)
        }
        if context.isNestedInLogicalCombination && crossedScopeBreakingCombinator {
            return (0, 0)
        }
        guard let hasRef = context.hasPseudoClass else {
            return (0, 0)
        }
        return selectorFeatures.appendScopeSources(hasRef: hasRef, outerSlice: outerSlice)
    }

    /// Recursively collects invalidation features from `storage` and any nested selector sublists.
    private mutating func recursivelyCollectFeaturesFromSelector(
        _ selectorFeatures: inout SelectorFeatures,
        _ outerCompounds: inout ContiguousArray<SwiftSelectorRef>,
        _ excludedAttrKeys: inout ExcludedAttrKeys,
        _ storage: borrowing WebCore.CSSSelectorListStorage,
        records: Span<WebCore.CSSSelectorRecord>,
        startIndex: UInt32,
        context: RecursiveCollectionContext,
        isTopLevelRuleStorage: Bool
    ) {
        let totalRecords = UInt32(truncatingIfNeeded: records.count)
        guard startIndex < totalRecords else { return }

        var matchElement = context.matchElement
        var index = startIndex
        var isRightmostCompound = true
        var crossedScopeBreakingCombinator = context.crossedScopeBreakingCombinator
        var crossedCombinator = false

        let matchId = WebCore.CSSSelector.Match.Id.rawValue
        let matchClass = WebCore.CSSSelector.Match.Class.rawValue
        let matchPseudoElement = WebCore.CSSSelector.Match.PseudoElement.rawValue
        let matchPseudoClass = WebCore.CSSSelector.Match.PseudoClass.rawValue
        let matchHasScope = WebCore.CSSSelector.Match.HasScope.rawValue
        let pseudoNot = WebCore.CSSSelectorPseudoClass.Not.rawValue
        let pseudoHas = WebCore.CSSSelectorPseudoClass.Has.rawValue
        let pseudoPart = WebCore.CSSSelectorPseudoElement.Part.rawValue
        let relSubselector = WebCore.CSSSelector.Relation.Subselector.rawValue
        let emptyAtoms = RuleFeatureAtomCache()

        let outerEnd = outerCompounds.count
        let isNegationRaw: UInt8 = context.isNegation == .Yes ? 1 : 0

        while true {
            let record = records[Int(index)]
            let relRaw = matchElement.relation.rawValue
            let hasRelRaw = matchElement.hasRelation?.rawValue ?? 255

            if record.match == matchId {
                let idKey = insertIdInRules(storage, at: record.primaryIndex)
                if matchElement.relation == .Parent || matchElement.relation == .Ancestor {
                    idsMatchingAncestorsInRules.insert(idKey)
                } else if matchElement.hasRelation != nil || matchElement.relation != .Subject {
                    let (srcOff, srcCnt) = context.hasPseudoClass != nil
                        ? Self.recordScopeSourcesForHasPseudo(
                            &selectorFeatures,
                            context: context,
                            crossedScopeBreakingCombinator: crossedScopeBreakingCombinator,
                            outerSlice: outerCompounds[0..<outerEnd]
                        )
                        : (0, 0)
                    selectorFeatures.items.append(
                        CollectedInvalidationFeature(
                            atomKey: idKey,
                            scopeSourceOffset: srcOff,
                            scopeSourceCount: srcCnt,
                            kind: CollectedInvalidationFeature.kindId,
                            relationRaw: relRaw,
                            hasRelationRaw: hasRelRaw,
                            isNegationRaw: isNegationRaw
                        )
                    )
                }
            } else if record.match == matchClass || selectorRecordIsEquivalentToClass(record) {
                let atomIdx = selectorRecordIsAttribute(record.match) ? record.auxIndex : record.primaryIndex
                let classId = retainStorageAtom(storage, at: atomIdx)
                classesInRules.insert(classId)
                let (srcOff, srcCnt) = context.hasPseudoClass != nil
                    ? Self.recordScopeSourcesForHasPseudo(
                        &selectorFeatures,
                        context: context,
                        crossedScopeBreakingCombinator: crossedScopeBreakingCombinator,
                        outerSlice: outerCompounds[0..<outerEnd]
                    )
                    : (0, 0)
                selectorFeatures.items.append(
                    CollectedInvalidationFeature(
                        atomKey: classId,
                        scopeSourceOffset: srcOff,
                        scopeSourceCount: srcCnt,
                        kind: CollectedInvalidationFeature.kindClass,
                        relationRaw: relRaw,
                        hasRelationRaw: hasRelRaw,
                        isNegationRaw: isNegationRaw
                    )
                )
            } else if selectorRecordIsAttribute(record.match) {
                let lowerId = insertAttributeQNameInRules(storage, at: record.primaryIndex)
                let isExcluded = excludedAttrKeys.isExcluded(lowerId)
                let (srcOff, srcCnt) = context.hasPseudoClass != nil
                    ? Self.recordScopeSourcesForHasPseudo(
                        &selectorFeatures,
                        context: context,
                        crossedScopeBreakingCombinator: crossedScopeBreakingCombinator,
                        outerSlice: outerCompounds[0..<outerEnd]
                    )
                    : (0, 0)
                let selStorageSlot =
                    isTopLevelRuleStorage
                    ? CollectedInvalidationFeature.currentRuleStorageSlot
                    : selectorFeatures.internScratchStorage(storage)
                selectorFeatures.items.append(
                    CollectedInvalidationFeature(
                        atomKey: lowerId,
                        selectorStorageSlot: selStorageSlot,
                        selectorIndex: index,
                        scopeSourceOffset: srcOff,
                        scopeSourceCount: srcCnt,
                        kind: CollectedInvalidationFeature.kindAttribute,
                        relationRaw: relRaw,
                        hasRelationRaw: hasRelRaw,
                        isNegationRaw: isNegationRaw,
                        isExcludedAttr: isExcluded
                    )
                )
            } else if record.match == matchPseudoElement {
                if record.pseudoType == pseudoPart && record.auxIndex != WebCore.CSSSelectorRecord.noIndex {
                    let payload = storage.rarePayloadAt(record.auxIndex)
                    if payload.listKind == .Strings {
                        var itemIdx: UInt32 = 0
                        let itemCount = UInt32(record.listCount)
                        while itemIdx < itemCount {
                            let partId = retainStorageAtom(storage, at: payload.listOffset &+ itemIdx)
                            partNamesInRules.insert(partId)
                            itemIdx &+= 1
                        }
                    }
                }
            } else if record.match == matchPseudoClass {
                if !selectorPseudoClassIsLogicalCombination(record.pseudoType) {
                    let (srcOff, srcCnt) = context.hasPseudoClass != nil
                        ? Self.recordScopeSourcesForHasPseudo(
                            &selectorFeatures,
                            context: context,
                            crossedScopeBreakingCombinator: crossedScopeBreakingCombinator,
                            outerSlice: outerCompounds[0..<outerEnd]
                        )
                        : (0, 0)
                    let invKey = makeRetainedPseudoClassInvalidationKey(
                        record.pseudoType,
                        storage,
                        records,
                        index,
                        atoms: emptyAtoms
                    )
                    selectorFeatures.items.append(
                        CollectedInvalidationFeature(
                            atomKey: UInt64(record.pseudoType),
                            invalidationKey: invKey,
                            scopeSourceOffset: srcOff,
                            scopeSourceCount: srcCnt,
                            kind: CollectedInvalidationFeature.kindPseudoClass,
                            relationRaw: relRaw,
                            hasRelationRaw: hasRelRaw,
                            isNegationRaw: isNegationRaw
                        )
                    )
                }
            }

            // Collect :has() compound features at the direct :has() rightmost compound or at sibling/positional boundaries.
            if context.hasPseudoClass != nil && record.match != matchHasScope {
                var shouldEmitHasFeature = isRightmostCompound && !context.isNestedInLogicalCombination
                if !shouldEmitHasFeature {
                    if rfIsSiblingCombinator(record.relation) {
                        shouldEmitHasFeature = true
                    } else {
                        var simpleOpt: UInt32? = index
                        while let simpleIdx = simpleOpt {
                            let simple = records[Int(simpleIdx)]
                            if simple.match == matchPseudoClass
                                && selectorPseudoClassIsRelativeToSiblings(simple.pseudoType)
                            {
                                shouldEmitHasFeature = true
                                break
                            }
                            simpleOpt = selectorFollowingInCompoundSpan(records, simpleIdx)
                        }
                    }
                }
                if shouldEmitHasFeature {
                    let invKey = makeRetainedPseudoClassInvalidationKey(
                        pseudoHas,
                        storage,
                        records,
                        index,
                        atoms: emptyAtoms
                    )
                    let selStorageSlot =
                        isTopLevelRuleStorage
                        ? CollectedInvalidationFeature.currentRuleStorageSlot
                        : selectorFeatures.internScratchStorage(storage)
                    let (srcOff, srcCnt) = Self.recordScopeSourcesForHasPseudo(
                        &selectorFeatures,
                        context: context,
                        crossedScopeBreakingCombinator: crossedScopeBreakingCombinator,
                        outerSlice: outerCompounds[0..<outerEnd]
                    )
                    selectorFeatures.items.append(
                        CollectedInvalidationFeature(
                            invalidationKey: invKey,
                            selectorStorageSlot: selStorageSlot,
                            selectorIndex: index,
                            scopeSourceOffset: srcOff,
                            scopeSourceCount: srcCnt,
                            kind: CollectedInvalidationFeature.kindHasPseudoClass,
                            relationRaw: relRaw,
                            hasRelationRaw: hasRelRaw,
                            isNegationRaw: isNegationRaw
                        )
                    )
                }
            }

            if (record.match == matchPseudoClass || record.match == matchPseudoElement)
                && record.auxIndex != WebCore.CSSSelectorRecord.noIndex,
                let sublist = selectorRecordSublist(storage, record)
            {
                var subSelectorIsNegation = context.isNegation
                if record.match == matchPseudoClass && record.pseudoType == pseudoNot {
                    subSelectorIsNegation = context.isNegation == .No ? .Yes : .No
                }

                let subCount = sublist.recordCount()
                if subCount > 0 {
                    let subList = WebCore.CSSSelectorList(sublist)
                    let subRecords: Span<WebCore.CSSSelectorRecord> = subList.records()
                    var subStart: UInt32 = 0
                    while subStart < subCount {
                        let subResult = rfComputeSubSelectorMatchElement(
                            matchElement,
                            records,
                            index,
                            subRecords,
                            subStart
                        )
                        var subContext = RecursiveCollectionContext(
                            matchElement: subResult,
                            isNegation: subSelectorIsNegation,
                            hasPseudoClass: context.hasPseudoClass,
                            isNestedInLogicalCombination: context.isNestedInLogicalCombination,
                            crossedScopeBreakingCombinator: crossedScopeBreakingCombinator,
                            hasInNonSubjectCompoundOfLogical: context.hasInNonSubjectCompoundOfLogical
                        )

                        let savedOuterCount = outerCompounds.count
                        if record.match == matchPseudoClass
                            && selectorPseudoClassIsLogicalCombination(record.pseudoType)
                            && record.pseudoType != pseudoHas
                        {
                            if subContext.hasPseudoClass != nil {
                                subContext.isNestedInLogicalCombination = true
                            } else {
                                outerCompounds.append(SwiftSelectorRef(storage: copy storage, index: index))
                            }
                        }

                        if selectorRecordIsHasPseudoClass(record) {
                            subContext.hasPseudoClass = SwiftSelectorRef(storage: copy storage, index: index)
                            if savedOuterCount > 0 && crossedCombinator {
                                subContext.hasInNonSubjectCompoundOfLogical = true
                            }
                        }

                        recursivelyCollectFeaturesFromSelector(
                            &selectorFeatures,
                            &outerCompounds,
                            &excludedAttrKeys,
                            sublist,
                            records: subRecords,
                            startIndex: subStart,
                            context: subContext,
                            isTopLevelRuleStorage: false
                        )
                        if outerCompounds.count > savedOuterCount {
                            outerCompounds.removeSubrange(savedOuterCount..<outerCompounds.count)
                        }
                        subStart = selectorNextComplexStartSpan(subRecords, subStart)
                    }
                }
            }

            guard let nextIndex = selectorPrecedingInComplexSpan(records, index) else {
                break
            }

            let relation = record.relation
            isRightmostCompound = false
            if relation != relSubselector {
                crossedCombinator = true
            }
            if context.isNestedInLogicalCombination,
                let hasRel = matchElement.hasRelation,
                rfIsHasScopeBreakingCombinator(relation, hasRel)
            {
                crossedScopeBreakingCombinator = true
            }

            matchElement.relation = ruleFeatureComputeNextRelation(matchElement.relation, relation)
            index = nextIndex
        }
    }

    /// Collects features from a `@scope` start or end selector list.
    @inline(never)
    private mutating func collectFeaturesFromScopeList(
        _ scopeStorage: WebCore.CSSSelectorListStorage?,
        selectorFeatures: inout SelectorFeatures,
        outerCompounds: inout ContiguousArray<SwiftSelectorRef>,
        excludedAttrKeys: inout ExcludedAttrKeys
    ) {
        guard let scopeStorage else { return }
        let count = scopeStorage.recordCount()
        guard count > 0 else { return }
        let scopeList = WebCore.CSSSelectorList(scopeStorage)
        let scopeRecords: Span<WebCore.CSSSelectorRecord> = scopeList.records()
        var subStart: UInt32 = 0
        while subStart < count {
            collectFeaturesFromSelector(
                &selectorFeatures,
                &outerCompounds,
                &excludedAttrKeys,
                scopeStorage,
                records: scopeRecords,
                startIndex: subStart,
                matchElement: SwiftMatchElement(relation: .Ancestor, hasRelation: nil),
                isTopLevelRuleStorage: false
            )
            collectFeaturesFromSelector(
                &selectorFeatures,
                &outerCompounds,
                &excludedAttrKeys,
                scopeStorage,
                records: scopeRecords,
                startIndex: subStart,
                matchElement: SwiftMatchElement(relation: .Subject, hasRelation: nil),
                isTopLevelRuleStorage: false
            )
            subStart = selectorNextComplexStartSpan(scopeRecords, subStart)
        }
    }

    /// Fast path for single-record `#id` / `.class` / `tag` selectors with no scope, pseudo, or sublist (RS-1).
    mutating func collectSingleRecordSimpleFeature(
        collectionContext: inout CollectionContext,
        storage: borrowing WebCore.CSSSelectorListStorage,
        records: Span<WebCore.CSSSelectorRecord>,
        storageSlot: UInt32,
        selectorStorages: Span<WebCore.CSSSelectorListStorage>,
        selectorIndex: UInt16,
        selectorListIndex: UInt16,
        position: UInt32,
        record: WebCore.CSSSelectorRecord,
        isStartingStyle: WebCore.Style.IsStartingStyle,
        hasEmptyStyleProperties: Bool
    ) {
        if hasEmptyStyleProperties {
            return
        }
        if isStartingStyle == .Yes {
            hasStartingStyleRules = true
        }
        if record.match == WebCore.CSSSelector.Match.Id.rawValue {
            _ = insertIdInRules(storage, at: record.primaryIndex)
            return
        }
        if record.match == WebCore.CSSSelector.Match.Class.rawValue {
            guard
                collectionContext.insertIfUnique(
                    storage,
                    records: records,
                    storageSlot: storageSlot,
                    startIndex: UInt32(selectorIndex),
                    selectorStorages: selectorStorages
                )
            else {
                return
            }
            let classId = retainStorageAtom(storage, at: record.primaryIndex)
            classesInRules.insert(classId)
            let subjectMatch = SwiftMatchElement(relation: .Subject, hasRelation: nil)
            classRules.appendPacked(
                selectorStorage: storage,
                selectorIndex: selectorIndex,
                selectorListIndex: selectorListIndex,
                rulePosition: position,
                matchElement: subjectMatch,
                isNegation: .No,
                invalidationSelector: nil,
                scopeSelector: nil,
                forKey: classId
            )
            recordMatchElement(subjectMatch)
        }
    }

    @inline(always)
    private static func isSiblingMatchElementRaw(_ relationRaw: UInt8, _ hasRelationRaw: UInt8) -> Bool {
        if let rel = WebCore.Style.MatchElement.Relation(rawValue: relationRaw) {
            switch rel {
            case .DirectSibling,
                .IndirectSibling,
                .AnySibling,
                .ParentSibling,
                .AncestorSibling,
                .ParentAnySibling,
                .AncestorAnySibling:
                return true
            default:
                break
            }
        }
        if hasRelationRaw != 255, let hRel = WebCore.Style.MatchElement.HasRelation(rawValue: hasRelationRaw) {
            switch hRel {
            case .DirectSibling,
                .IndirectSibling,
                .SiblingChild,
                .SiblingDescendant:
                return true
            default:
                return false
            }
        }
        return false
    }

    @inline(never)
    private static func buildScopeSelector(
        _ entry: CollectedInvalidationFeature,
        scratchScopeSources: Span<SwiftSelectorRef>
    ) -> SwiftHasScopeSelector? {
        guard entry.scopeSourceCount > 0 else {
            return nil
        }
        let start = Int(entry.scopeSourceOffset)
        let count = Int(entry.scopeSourceCount)
        var sources: [SwiftSelectorRef] = []
        sources.reserveCapacity(count)
        var i = 0
        while i < count {
            sources.append(scratchScopeSources[start &+ i])
            i &+= 1
        }
        return makeHasScopeSelectorFromSources(sources)
    }

    @inline(never)
    private mutating func appendSiblingOrUncommonFeature(
        storage: borrowing WebCore.CSSSelectorListStorage,
        ruleData: borrowing SwiftRuleData,
        entry: CollectedInvalidationFeature,
        scopeSelector: SwiftHasScopeSelector?,
        scratchStorages: Span<WebCore.CSSSelectorListStorage>,
        addSibling: Bool,
        addUncommon: Bool
    ) {
        let relation = WebCore.Style.MatchElement.Relation(rawValue: entry.relationRaw) ?? .Subject
        let hasRelation: WebCore.Style.MatchElement.HasRelation? =
            entry.hasRelationRaw == 255
            ? nil
            : WebCore.Style.MatchElement.HasRelation(rawValue: entry.hasRelationRaw)
        let isNegation: WebCore.Style.IsNegation = entry.isNegationRaw != 0 ? .Yes : .No
        let invSelector: SwiftSelectorRef?
        if entry.selectorStorageSlot == CollectedInvalidationFeature.currentRuleStorageSlot {
            invSelector = SwiftSelectorRef(storage: copy storage, index: entry.selectorIndex)
        } else if entry.selectorStorageSlot != CollectedInvalidationFeature.noStorageSlot {
            invSelector = SwiftSelectorRef(
                storage: scratchStorages[Int(entry.selectorStorageSlot)],
                index: entry.selectorIndex
            )
        } else {
            invSelector = nil
        }
        let feature = SwiftRuleFeature(
            selectorStorage: copy storage,
            selectorIndex: ruleData.selectorIndex,
            selectorListIndex: ruleData.selectorListIndex,
            rulePosition: ruleData.position,
            matchElement: SwiftMatchElement(relation: relation, hasRelation: hasRelation),
            isNegation: isNegation,
            invalidationSelector: invSelector,
            scopeSelector: scopeSelector
        )
        if addSibling {
            siblingRules.append(feature)
        }
        if addUncommon {
            uncommonAttributeRules.append(feature)
        }
    }

    @inline(never)
    private mutating func appendPseudoOrHasFeature(
        storage: borrowing WebCore.CSSSelectorListStorage,
        ruleData: borrowing SwiftRuleData,
        entry: CollectedInvalidationFeature,
        scratchStorages: Span<WebCore.CSSSelectorListStorage>,
        scratchScopeSources: Span<SwiftSelectorRef>
    ) {
        let relation = WebCore.Style.MatchElement.Relation(rawValue: entry.relationRaw) ?? .Subject
        let hasRelation: WebCore.Style.MatchElement.HasRelation? =
            entry.hasRelationRaw == 255
            ? nil
            : WebCore.Style.MatchElement.HasRelation(rawValue: entry.hasRelationRaw)
        let isNegation: WebCore.Style.IsNegation = entry.isNegationRaw != 0 ? .Yes : .No
        let scopeSelector =
            entry.scopeSourceCount == 0
            ? nil
            : Self.buildScopeSelector(entry, scratchScopeSources: scratchScopeSources)
        let invSelector: SwiftSelectorRef?
        if entry.kind == CollectedInvalidationFeature.kindHasPseudoClass {
            if entry.selectorStorageSlot == CollectedInvalidationFeature.currentRuleStorageSlot {
                invSelector = SwiftSelectorRef(storage: copy storage, index: entry.selectorIndex)
            } else if entry.selectorStorageSlot != CollectedInvalidationFeature.noStorageSlot {
                invSelector = SwiftSelectorRef(
                    storage: scratchStorages[Int(entry.selectorStorageSlot)],
                    index: entry.selectorIndex
                )
            } else {
                invSelector = nil
            }
        } else {
            invSelector = nil
        }
        let matchElement = SwiftMatchElement(relation: relation, hasRelation: hasRelation)
        let feature = SwiftRuleFeature(
            selectorStorage: copy storage,
            selectorIndex: ruleData.selectorIndex,
            selectorListIndex: ruleData.selectorListIndex,
            rulePosition: ruleData.position,
            matchElement: matchElement,
            isNegation: isNegation,
            invalidationSelector: invSelector,
            scopeSelector: scopeSelector
        )
        usesMatchElementMask |= (1 << UInt32(entry.relationRaw))
        if entry.kind == CollectedInvalidationFeature.kindPseudoClass {
            let pseudoType = UInt8(truncatingIfNeeded: entry.atomKey)
            pseudoClassRules[entry.invalidationKey, default: []].append(feature)
            if relation == .Host {
                pseudoClassesAffectingHostBits.insert(pseudoType)
            }
            pseudoClassesBits.insert(pseudoType)
        } else {
            hasPseudoClassRules[entry.invalidationKey, default: []].append(feature)
            usesHasPseudoClass = true
        }
        if matchElement.isSiblingRule {
            siblingRules.append(feature)
        }
    }

    mutating func collectFeatures(
        collectionContext: inout CollectionContext,
        ruleData: borrowing SwiftRuleData,
        storage: borrowing WebCore.CSSSelectorListStorage,
        records: Span<WebCore.CSSSelectorRecord>,
        selectorStorages: Span<WebCore.CSSSelectorListStorage>,
        scopeRules: Span<SwiftScopeRulePair>,
        hasEmptyStyleProperties: Bool = false
    ) {
        if hasEmptyStyleProperties {
            return
        }

        var selectorFeatures = SelectorFeatures()
        var outerCompounds: ContiguousArray<SwiftSelectorRef> = []
        var excludedAttrKeys = ExcludedAttrKeys()
        swap(&selectorFeatures, &collectionContext.scratchFeatures)
        swap(&outerCompounds, &collectionContext.scratchOuterCompounds)
        swap(&excludedAttrKeys, &collectionContext.excludedAttrKeys)
        selectorFeatures.prepareForRule()
        defer {
            swap(&selectorFeatures, &collectionContext.scratchFeatures)
            swap(&outerCompounds, &collectionContext.scratchOuterCompounds)
            swap(&excludedAttrKeys, &collectionContext.excludedAttrKeys)
        }

        let startIndex = UInt32(ruleData.selectorIndex)

        if collectionContext.insertIfUnique(
            storage,
            records: records,
            storageSlot: ruleData.storageSlot,
            startIndex: startIndex,
            selectorStorages: selectorStorages
        ) {
            collectFeaturesFromSelector(
                &selectorFeatures,
                &outerCompounds,
                &excludedAttrKeys,
                storage,
                records: records,
                startIndex: startIndex,
                isTopLevelRuleStorage: true
            )
        }

        if ruleData.canMatchPseudoElement {
            collectPseudoElementFeatures(ruleData, records: records)
        }

        var scopeIdx = 0
        while scopeIdx < scopeRules.count {
            let scopeRule = scopeRules[scopeIdx]
            scopeIdx &+= 1
            collectFeaturesFromScopeList(
                scopeRule.scopeStart,
                selectorFeatures: &selectorFeatures,
                outerCompounds: &outerCompounds,
                excludedAttrKeys: &excludedAttrKeys
            )
            collectFeaturesFromScopeList(
                scopeRule.scopeEnd,
                selectorFeatures: &selectorFeatures,
                outerCompounds: &outerCompounds,
                excludedAttrKeys: &excludedAttrKeys
            )
        }

        if ruleData.isStartingStyle == .Yes {
            hasStartingStyleRules = true
        }

        let totalNewFeatures = selectorFeatures.items.count
        if totalNewFeatures == 0 {
            return
        }

        do {
            let itemsSpan = selectorFeatures.items.span
            let scratchStoragesSpan = selectorFeatures.scratchStorages.span
            let scratchScopeSpan = selectorFeatures.scratchScopeSources.span
            let hostRaw = WebCore.Style.MatchElement.Relation.Host.rawValue

            var i = 0
            while i < totalNewFeatures {
                let entry = itemsSpan[i]
                i &+= 1
                switch entry.kind {
                case CollectedInvalidationFeature.kindClass:
                    let scopeSelector =
                        entry.scopeSourceCount == 0
                        ? nil
                        : Self.buildScopeSelector(entry, scratchScopeSources: scratchScopeSpan)
                    classRules.appendPackedRaw(
                        selectorStorage: storage,
                        selectorIndex: ruleData.selectorIndex,
                        selectorListIndex: ruleData.selectorListIndex,
                        rulePosition: ruleData.position,
                        relationRaw: entry.relationRaw,
                        hasRelationRaw: entry.hasRelationRaw,
                        isNegationRaw: entry.isNegationRaw,
                        invStorageSameAsRule: false,
                        invStorage: nil,
                        invSelectorIndex: 0,
                        scopeSelector: scopeSelector,
                        forKey: entry.atomKey
                    )
                    usesMatchElementMask |= (1 << UInt32(entry.relationRaw))
                    if Self.isSiblingMatchElementRaw(entry.relationRaw, entry.hasRelationRaw) {
                        appendSiblingOrUncommonFeature(
                            storage: storage,
                            ruleData: ruleData,
                            entry: entry,
                            scopeSelector: scopeSelector,
                            scratchStorages: scratchStoragesSpan,
                            addSibling: true,
                            addUncommon: false
                        )
                    }
                    if entry.relationRaw == hostRaw {
                        classesAffectingHost.insert(entry.atomKey)
                    }

                case CollectedInvalidationFeature.kindId:
                    let scopeSelector =
                        entry.scopeSourceCount == 0
                        ? nil
                        : Self.buildScopeSelector(entry, scratchScopeSources: scratchScopeSpan)
                    idRules.appendPackedRaw(
                        selectorStorage: storage,
                        selectorIndex: ruleData.selectorIndex,
                        selectorListIndex: ruleData.selectorListIndex,
                        rulePosition: ruleData.position,
                        relationRaw: entry.relationRaw,
                        hasRelationRaw: entry.hasRelationRaw,
                        isNegationRaw: entry.isNegationRaw,
                        invStorageSameAsRule: false,
                        invStorage: nil,
                        invSelectorIndex: 0,
                        scopeSelector: scopeSelector,
                        forKey: entry.atomKey
                    )
                    usesMatchElementMask |= (1 << UInt32(entry.relationRaw))
                    if Self.isSiblingMatchElementRaw(entry.relationRaw, entry.hasRelationRaw) {
                        appendSiblingOrUncommonFeature(
                            storage: storage,
                            ruleData: ruleData,
                            entry: entry,
                            scopeSelector: scopeSelector,
                            scratchStorages: scratchStoragesSpan,
                            addSibling: true,
                            addUncommon: false
                        )
                    }

                case CollectedInvalidationFeature.kindAttribute:
                    let scopeSelector =
                        entry.scopeSourceCount == 0
                        ? nil
                        : Self.buildScopeSelector(entry, scratchScopeSources: scratchScopeSpan)
                    let invSame = entry.selectorStorageSlot == CollectedInvalidationFeature.currentRuleStorageSlot
                    let invOther: WebCore.CSSSelectorListStorage? =
                        (!invSame && entry.selectorStorageSlot != CollectedInvalidationFeature.noStorageSlot)
                        ? scratchStoragesSpan[Int(entry.selectorStorageSlot)]
                        : nil
                    attributeRules.appendPackedRaw(
                        selectorStorage: storage,
                        selectorIndex: ruleData.selectorIndex,
                        selectorListIndex: ruleData.selectorListIndex,
                        rulePosition: ruleData.position,
                        relationRaw: entry.relationRaw,
                        hasRelationRaw: entry.hasRelationRaw,
                        isNegationRaw: entry.isNegationRaw,
                        invStorageSameAsRule: invSame,
                        invStorage: invOther,
                        invSelectorIndex: entry.selectorIndex,
                        scopeSelector: scopeSelector,
                        forKey: entry.atomKey
                    )
                    usesMatchElementMask |= (1 << UInt32(entry.relationRaw))
                    let isSibling = Self.isSiblingMatchElementRaw(entry.relationRaw, entry.hasRelationRaw)
                    let isUncommon = !entry.isExcludedAttr
                    if isSibling || isUncommon {
                        appendSiblingOrUncommonFeature(
                            storage: storage,
                            ruleData: ruleData,
                            entry: entry,
                            scopeSelector: scopeSelector,
                            scratchStorages: scratchStoragesSpan,
                            addSibling: isSibling,
                            addUncommon: isUncommon
                        )
                    }
                    if entry.relationRaw == hostRaw {
                        attributesAffectingHost.insert(entry.atomKey)
                    }

                default:
                    appendPseudoOrHasFeature(
                        storage: storage,
                        ruleData: ruleData,
                        entry: entry,
                        scratchStorages: scratchStoragesSpan,
                        scratchScopeSources: scratchScopeSpan
                    )
                }
            }
        }
    }

    mutating func add(_ other: borrowing SwiftRuleFeatureSet) {
        let idAtomCount = other.idRuleAtoms.count
        let retainedCount = other.retainedAtoms.count

        if retainedAtoms.isEmpty && idRuleAtoms.isEmpty && idsInRules.isEmpty {
            retainedAtomIds = other.retainedAtomIds
            retainedAtoms = other.retainedAtoms
            idsInRules = other.idsInRules
            idRuleAtoms = other.idRuleAtoms
        } else {
            if retainedCount > 0 {
                retainedAtomIds.reserveCapacity(retainedAtomIds.count + retainedCount)
                retainedAtoms.reserveCapacity(retainedAtoms.count + retainedCount)
            }
            if idAtomCount > 0 {
                idsInRules.reserveCapacity(idsInRules.count + idAtomCount)
                idRuleAtoms.reserveCapacity(idRuleAtoms.count + idAtomCount)
            }
            let otherIdAtoms = other.idRuleAtoms.span
            var i = 0
            while i < idAtomCount {
                let atom = otherIdAtoms[i]
                let id = retainOwnedAtom(atom)
                if id != 0 && idsInRules.insert(id).inserted {
                    idRuleAtoms.append(atom)
                }
                i &+= 1
            }
            let otherRetained = other.retainedAtoms.span
            i = 0
            while i < retainedCount {
                _ = retainOwnedAtom(otherRetained[i])
                i &+= 1
            }
        }

        attributeLowercaseLocalNamesInRules.formUnion(other.attributeLowercaseLocalNamesInRules)
        attributeLocalNamesInRules.formUnion(other.attributeLocalNamesInRules)
        idsMatchingAncestorsInRules.formUnion(other.idsMatchingAncestorsInRules)
        classesInRules.formUnion(other.classesInRules)
        contentAttributeNamesInRules.formUnion(other.contentAttributeNamesInRules)
        partNamesInRules.formUnion(other.partNamesInRules)

        idRules.merge(from: other.idRules)
        classRules.merge(from: other.classRules)
        classesAffectingHost.formUnion(other.classesAffectingHost)

        attributeRules.merge(from: other.attributeRules)
        attributesAffectingHost.formUnion(other.attributesAffectingHost)

        if !other.pseudoClassRules.isEmpty {
            if pseudoClassRules.isEmpty {
                pseudoClassRules = other.pseudoClassRules
            } else {
                pseudoClassRules.reserveCapacity(pseudoClassRules.count + other.pseudoClassRules.count)
                for (key, features) in other.pseudoClassRules {
                    pseudoClassRules[key, default: []].append(contentsOf: features)
                }
            }
        }
        pseudoClassesAffectingHostBits.formUnion(other.pseudoClassesAffectingHostBits)
        pseudoClassesBits.formUnion(other.pseudoClassesBits)

        if !other.hasPseudoClassRules.isEmpty {
            if hasPseudoClassRules.isEmpty {
                hasPseudoClassRules = other.hasPseudoClassRules
            } else {
                hasPseudoClassRules.reserveCapacity(hasPseudoClassRules.count + other.hasPseudoClassRules.count)
                for (key, features) in other.hasPseudoClassRules {
                    hasPseudoClassRules[key, default: []].append(contentsOf: features)
                }
            }
        }

        if !other.siblingRules.isEmpty {
            if siblingRules.isEmpty {
                siblingRules = other.siblingRules
            } else {
                siblingRules.reserveCapacity(siblingRules.count + other.siblingRules.count)
                siblingRules.append(contentsOf: other.siblingRules)
            }
        }
        if !other.uncommonAttributeRules.isEmpty {
            if uncommonAttributeRules.isEmpty {
                uncommonAttributeRules = other.uncommonAttributeRules
            } else {
                uncommonAttributeRules.reserveCapacity(uncommonAttributeRules.count + other.uncommonAttributeRules.count)
                uncommonAttributeRules.append(contentsOf: other.uncommonAttributeRules)
            }
        }

        if other.usesFirstLineRules {
            usesFirstLineRules = true
        }
        if other.usesFirstLetterRules {
            usesFirstLetterRules = true
        }
        if other.hasStartingStyleRules {
            hasStartingStyleRules = true
        }
        if other.usesHasPseudoClass {
            usesHasPseudoClass = true
        }
        usesMatchElementMask |= other.usesMatchElementMask
    }

    mutating func shrinkToFit() {}

    mutating func clear() {
        retainedAtomIds.removeAll()
        retainedAtoms.removeAll()
        idRuleAtoms.removeAll()
        idsInRules.removeAll()
        idsMatchingAncestorsInRules.removeAll()
        classesInRules.removeAll()
        attributeLowercaseLocalNamesInRules.removeAll()
        attributeLocalNamesInRules.removeAll()
        contentAttributeNamesInRules.removeAll()
        partNamesInRules.removeAll()
        idRules.removeAll()
        classRules.removeAll()
        hasPseudoClassRules.removeAll()
        classesAffectingHost.removeAll()
        attributeRules.removeAll()
        attributesAffectingHost.removeAll()
        pseudoClassRules.removeAll()
        pseudoClassesAffectingHostBits = PseudoClassBitset256()
        pseudoClassesBits = PseudoClassBitset256()
        siblingRules.removeAll()
        uncommonAttributeRules.removeAll()
        usesFirstLineRules = false
        usesFirstLetterRules = false
        hasStartingStyleRules = false
        usesHasPseudoClass = false
        usesMatchElementMask = 0
    }
}
