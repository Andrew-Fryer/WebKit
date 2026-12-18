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

internal import Synchronization
internal import WebCore_Private.Core.CSSParserEnum
internal import WebCore_Private.Core.CSSParserSwiftState
internal import WebCore_Private.Core.CSSSelector
internal import WebCore_Private.Core.CSSSelectorDOMAccessors
internal import WebCore_Private.Core.CSSSelectorList
internal import WebCore_Private.Core.CSSSelectorSwiftInterop
internal import WebCore_Private.Core.Element
internal import WebCore_Private.Core.MediaQuery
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

enum SwiftCascadeLayerPriorityConstants {
    static let presentationalHints: UInt16 = UInt16.min
    static let unlayered: UInt16 = UInt16.max
}

typealias SwiftCascadeLayerIdentifier = UInt32
typealias SwiftContainerQueryIdentifier = UInt32
typealias SwiftScopeRuleIdentifier = UInt32
typealias SwiftRuleToken = UInt32

private let rsSpecificityClassA: UInt32 = 0x01_0000
private let rsSpecificityClassB: UInt32 = 0x00_0100
private let rsSpecificityClassC: UInt32 = 0x00_0001

private func rsHeadingTagAtom(_ level: Int) -> WTF.AtomString {
    switch level {
    case 1: return makeAtomString("h1")
    case 2: return makeAtomString("h2")
    case 3: return makeAtomString("h3")
    case 4: return makeAtomString("h4")
    case 5: return makeAtomString("h5")
    default: return makeAtomString("h6")
    }
}

private func isSVGAnimatableAttribute(_ atom: borrowing WTF.AtomString) -> Bool {
    switch atom.length() {
    case 1:
        let c0 = atom[0]
        return c0 == 0x72 || c0 == 0x78 || c0 == 0x79 || c0 == 0x7A
    case 2:
        if ruleFeatureAtomEqualsASCII(atom, "cx") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "cy") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "dx") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "dy") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "fx") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "fy") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "in") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "k1") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "k2") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "k3") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "k4") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "rx") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "ry") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "x1") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "x2") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "y1") { return true }
        return ruleFeatureAtomEqualsASCII(atom, "y2")
    case 3:
        return ruleFeatureAtomEqualsASCII(atom, "in2")
    case 4:
        if ruleFeatureAtomEqualsASCII(atom, "bias") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "href") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "mode") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "refX") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "refY") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "seed") { return true }
        return ruleFeatureAtomEqualsASCII(atom, "type")
    case 5:
        if ruleFeatureAtomEqualsASCII(atom, "class") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "order") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "scale") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "slope") { return true }
        return ruleFeatureAtomEqualsASCII(atom, "width")
    case 6:
        if ruleFeatureAtomEqualsASCII(atom, "height") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "method") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "offset") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "orient") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "radius") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "result") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "rotate") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "target") { return true }
        return ruleFeatureAtomEqualsASCII(atom, "values")
    case 7:
        if ruleFeatureAtomEqualsASCII(atom, "azimuth") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "divisor") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "spacing") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "targetX") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "targetY") { return true }
        return ruleFeatureAtomEqualsASCII(atom, "viewBox")
    case 8:
        if ruleFeatureAtomEqualsASCII(atom, "edgeMode") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "exponent") { return true }
        return ruleFeatureAtomEqualsASCII(atom, "operator")
    case 9:
        if ruleFeatureAtomEqualsASCII(atom, "amplitude") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "elevation") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "intercept") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "maskUnits") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "pointsAtX") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "pointsAtY") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "pointsAtZ") { return true }
        return ruleFeatureAtomEqualsASCII(atom, "transform")
    case 10:
        if ruleFeatureAtomEqualsASCII(atom, "numOctaves") { return true }
        return ruleFeatureAtomEqualsASCII(atom, "pathLength")
    case 11:
        if ruleFeatureAtomEqualsASCII(atom, "filterUnits") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "markerUnits") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "markerWidth") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "startOffset") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "stitchTiles") { return true }
        return ruleFeatureAtomEqualsASCII(atom, "tableValues")
    case 12:
        if ruleFeatureAtomEqualsASCII(atom, "kernelMatrix") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "lengthAdjust") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "markerHeight") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "patternUnits") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "spreadMethod") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "stdDeviation") { return true }
        return ruleFeatureAtomEqualsASCII(atom, "surfaceScale")
    case 13:
        if ruleFeatureAtomEqualsASCII(atom, "baseFrequency") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "clipPathUnits") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "gradientUnits") { return true }
        return ruleFeatureAtomEqualsASCII(atom, "preserveAlpha")
    case 14:
        return ruleFeatureAtomEqualsASCII(atom, "primitiveUnits")
    case 15:
        return ruleFeatureAtomEqualsASCII(atom, "diffuseConstant")
    case 16:
        if ruleFeatureAtomEqualsASCII(atom, "kernelUnitLength") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "maskContentUnits") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "patternTransform") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "specularConstant") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "specularExponent") { return true }
        if ruleFeatureAtomEqualsASCII(atom, "xChannelSelector") { return true }
        return ruleFeatureAtomEqualsASCII(atom, "yChannelSelector")
    case 17:
        if ruleFeatureAtomEqualsASCII(atom, "gradientTransform") { return true }
        return ruleFeatureAtomEqualsASCII(atom, "limitingConeAngle")
    case 19:
        if ruleFeatureAtomEqualsASCII(atom, "patternContentUnits") { return true }
        return ruleFeatureAtomEqualsASCII(atom, "preserveAspectRatio")
    default:
        return false
    }
}

/// `@scope` chain node (`RuleSet::ScopeAndParent`).
struct SwiftScopeRuleEntry {
    var scopeRuleToken: SwiftRuleToken
    var scopeStart: WebCore.CSSSelectorListStorage?
    var scopeEnd: WebCore.CSSSelectorListStorage?
    let scopeStartList: WebCore.CSSSelectorList
    let scopeEndList: WebCore.CSSSelectorList
    var parent: SwiftScopeRuleIdentifier
}

/// Maps `CSSSelector::PseudoElement` raw value to `WebCore::PseudoElementType` (`CSSSelector::stylePseudoElementTypeFor`).
func ruleSetStylePseudoElementType(for pseudoElementRaw: UInt8) -> WebCore.PseudoElementType? {
    switch pseudoElementRaw {
    case WebCore.CSSSelectorPseudoElement.Before.rawValue:
        return .Before
    case WebCore.CSSSelectorPseudoElement.After.rawValue:
        return .After
    case WebCore.CSSSelectorPseudoElement.Backdrop.rawValue:
        return .Backdrop
    case WebCore.CSSSelectorPseudoElement.Checkmark.rawValue:
        return .Checkmark
    case WebCore.CSSSelectorPseudoElement.FirstLetter.rawValue:
        return .FirstLetter
    case WebCore.CSSSelectorPseudoElement.FirstLine.rawValue:
        return .FirstLine
    case WebCore.CSSSelectorPseudoElement.GrammarError.rawValue:
        return .GrammarError
    case WebCore.CSSSelectorPseudoElement.Highlight.rawValue:
        return .Highlight
    case WebCore.CSSSelectorPseudoElement.Marker.rawValue:
        return .Marker
    case WebCore.CSSSelectorPseudoElement.PickerIcon.rawValue:
        return .PickerIcon
    case WebCore.CSSSelectorPseudoElement.Selection.rawValue:
        return .Selection
    case WebCore.CSSSelectorPseudoElement.SpellingError.rawValue:
        return .SpellingError
    case WebCore.CSSSelectorPseudoElement.TargetText.rawValue:
        return .TargetText
    case WebCore.CSSSelectorPseudoElement.ViewTransition.rawValue:
        return .ViewTransition
    case WebCore.CSSSelectorPseudoElement.ViewTransitionGroup.rawValue:
        return .ViewTransitionGroup
    case WebCore.CSSSelectorPseudoElement.ViewTransitionImagePair.rawValue:
        return .ViewTransitionImagePair
    case WebCore.CSSSelectorPseudoElement.ViewTransitionOld.rawValue:
        return .ViewTransitionOld
    case WebCore.CSSSelectorPseudoElement.ViewTransitionNew.rawValue:
        return .ViewTransitionNew
    case WebCore.CSSSelectorPseudoElement.WebKitScrollbar.rawValue:
        return .WebKitScrollbar
    case WebCore.CSSSelectorPseudoElement.WebKitScrollbarThumb.rawValue:
        return .WebKitScrollbarThumb
    case WebCore.CSSSelectorPseudoElement.WebKitScrollbarButton.rawValue:
        return .WebKitScrollbarButton
    case WebCore.CSSSelectorPseudoElement.WebKitScrollbarTrack.rawValue:
        return .WebKitScrollbarTrack
    case WebCore.CSSSelectorPseudoElement.WebKitScrollbarTrackPiece.rawValue:
        return .WebKitScrollbarTrackPiece
    case WebCore.CSSSelectorPseudoElement.WebKitScrollbarCorner.rawValue:
        return .WebKitScrollbarCorner
    case WebCore.CSSSelectorPseudoElement.WebKitResizer.rawValue:
        return .WebKitResizer
    case WebCore.CSSSelectorPseudoElement.InternalWritingSuggestions.rawValue:
        return .InternalWritingSuggestions
    default:
        return nil
    }
}

/// Builds `AtomString("picker(" + argAtom + ")")` in safe Swift (`RuleSet.cpp:324`).
private func rsMakePickerUserAgentPartAtom(_ argAtom: borrowing WTF.AtomString) -> WTF.AtomString {
    let limit = argAtom.length()
    var units: [Unicode.UTF16.CodeUnit] = []
    units.reserveCapacity(8 + Int(limit))
    // "picker("
    units.append(0x0070)
    units.append(0x0069)
    units.append(0x0063)
    units.append(0x006B)
    units.append(0x0065)
    units.append(0x0072)
    units.append(0x0028)
    var idx: UInt32 = 0
    while idx < limit {
        units.append(argAtom[idx])
        idx &+= 1
    }
    // ")"
    units.append(0x0029)
    return WTF.AtomString(WTF.String(units.span))
}

private func rsShouldHaveBucketForAttributeName(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ record: WebCore.CSSSelectorRecord
) -> Bool {
    let qname = storage.qnameAt(record.primaryIndex)
    let lower = rfQNameLower(qname)
    if ruleFeatureAtomEqualsASCII(lower, "style") {
        return false
    }
    let local = rfQNameLocal(qname)
    if isSVGAnimatableAttribute(local) {
        return false
    }
    return true
}

@inline(always)
private func rsFollowingInCompoundIndex(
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
private func rsPrecedingInComplexIndex(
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
private func rsLeftmostInCompoundIndex(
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
private func rsNextComplexStartIndex(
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

private func rsAddSaturatingSpecificity(_ lhs: UInt32, _ rhs: UInt32) -> UInt32 {
    var result = lhs
    let m0: UInt32 = 0xFF0000
    let o0 = rhs & m0
    if (((result & m0) &+ o0) & ~m0) != 0 {
        result |= m0
    } else {
        result &+= o0
    }
    let m1: UInt32 = 0x00FF00
    let o1 = rhs & m1
    if (((result & m1) &+ o1) & ~m1) != 0 {
        result |= m1
    } else {
        result &+= o1
    }
    let m2: UInt32 = 0x0000FF
    let o2 = rhs & m2
    if (((result & m2) &+ o2) & ~m2) != 0 {
        result |= m2
    } else {
        result &+= o2
    }
    return result
}

private func rsMaxSublistSpecificity(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    ignorePseudoElement: Bool
) -> UInt32 {
    let count = storage.recordCount()
    guard count > 0 else { return 0 }
    let list = WebCore.CSSSelectorList(storage)
    let records: Span<WebCore.CSSSelectorRecord> = list.records()
    var best: UInt32 = 0
    var index: UInt32 = 0
    while index < count {
        var total: UInt32 = 0
        while index < count {
            let rec = records[Int(index)]
            total = rsAddSaturatingSpecificity(
                total,
                rsComputeSimpleSpecificity(rec, storage, ignorePseudoElement: ignorePseudoElement)
            )
            index &+= 1
            if (rec.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0 {
                break
            }
        }
        if total > best {
            best = total
        }
    }
    return best
}

private func rsComputeSimpleSpecificity(
    _ record: WebCore.CSSSelectorRecord,
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    ignorePseudoElement: Bool
) -> UInt32 {
    if (record.flags & WebCore.CSSSelectorRecord.flagIsImplicit) != 0 {
        return 0
    }

    switch record.match {
    case WebCore.CSSSelector.Match.Id.rawValue:
        return rsSpecificityClassA
    case WebCore.CSSSelector.Match.Class.rawValue,
        WebCore.CSSSelector.Match.ClassPrefix.rawValue,
        WebCore.CSSSelector.Match.Exact.rawValue,
        WebCore.CSSSelector.Match.Set.rawValue,
        WebCore.CSSSelector.Match.List.rawValue,
        WebCore.CSSSelector.Match.Hyphen.rawValue,
        WebCore.CSSSelector.Match.Contain.rawValue,
        WebCore.CSSSelector.Match.Begin.rawValue,
        WebCore.CSSSelector.Match.End.rawValue:
        return rsSpecificityClassB
    case WebCore.CSSSelector.Match.Tag.rawValue:
        if storage.tagIsUniversalAt(record.primaryIndex) {
            return 0
        }
        return rsSpecificityClassC
    case WebCore.CSSSelector.Match.PseudoClass.rawValue:
        if record.pseudoType == WebCore.CSSSelectorPseudoClass.Where.rawValue {
            return 0
        }
        let sublist = selectorRecordSublist(storage, record)
        if record.pseudoType == WebCore.CSSSelectorPseudoClass.Is.rawValue {
            guard let sublist else { return 0 }
            return rsMaxSublistSpecificity(sublist, ignorePseudoElement: true)
        }
        if record.pseudoType == WebCore.CSSSelectorPseudoClass.Not.rawValue
            || record.pseudoType == WebCore.CSSSelectorPseudoClass.Has.rawValue
        {
            guard let sublist else { return 0 }
            return rsMaxSublistSpecificity(sublist, ignorePseudoElement: false)
        }
        if record.pseudoType == WebCore.CSSSelectorPseudoClass.NthChild.rawValue
            || record.pseudoType == WebCore.CSSSelectorPseudoClass.NthLastChild.rawValue
            || record.pseudoType == WebCore.CSSSelectorPseudoClass.Host.rawValue
        {
            guard let sublist else { return rsSpecificityClassB }
            return rsAddSaturatingSpecificity(
                rsSpecificityClassB,
                rsMaxSublistSpecificity(sublist, ignorePseudoElement: false)
            )
        }
        return rsSpecificityClassB
    case WebCore.CSSSelector.Match.PseudoElement.rawValue:
        if ignorePseudoElement {
            return 0
        }
        if record.pseudoType == WebCore.CSSSelectorPseudoElement.Slotted.rawValue {
            guard let sublist = selectorRecordSublist(storage, record) else { return 0 }
            return rsMaxSublistSpecificity(sublist, ignorePseudoElement: false)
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
        return rsSpecificityClassC
    default:
        return 0
    }
}

private func rsIsHostSelectorMatchingInShadowTree(
    _ records: Span<WebCore.CSSSelectorRecord>,
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    startIndex: UInt32
) -> Bool {
    let count = UInt32(truncatingIfNeeded: records.count)
    let relSubselector = WebCore.CSSSelector.Relation.Subselector.rawValue
    var hasOnlyOneCompound = true
    var hasHostInLastCompound = false
    var index = startIndex

    while index < count {
        let record = records[Int(index)]
        if selectorRecordIsHostPseudoClass(record) {
            hasHostInLastCompound = true
        }
        if let sublist = selectorRecordSublist(storage, record),
            rsSublistHasHostMatchingInShadowTree(sublist)
        {
            return true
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

private func rsSublistHasHostMatchingInShadowTree(
    _ sublist: borrowing WebCore.CSSSelectorListStorage
) -> Bool {
    let subCount = sublist.recordCount()
    guard subCount > 0 else { return false }
    let subList = WebCore.CSSSelectorList(sublist)
    let subRecords: Span<WebCore.CSSSelectorRecord> = subList.records()
    var subStart: UInt32 = 0
    while subStart < subCount {
        if rsIsHostSelectorMatchingInShadowTree(subRecords, sublist, startIndex: subStart) {
            return true
        }
        subStart = rsNextComplexStartIndex(subRecords, subStart)
    }
    return false
}

@inline(always)
private func rsDirectPseudoElementAllowlist(
    _ record: WebCore.CSSSelectorRecord,
    storage: borrowing WebCore.CSSSelectorListStorage,
    videoEnabled: Bool,
    hasCuePseudo: Bool,
    cuePseudoRaw: UInt8
) -> UInt8 {
    switch record.pseudoType {
    case WebCore.CSSSelectorPseudoElement.GrammarError.rawValue,
        WebCore.CSSSelectorPseudoElement.Highlight.rawValue,
        WebCore.CSSSelectorPseudoElement.Selection.rawValue,
        WebCore.CSSSelectorPseudoElement.SpellingError.rawValue,
        WebCore.CSSSelectorPseudoElement.TargetText.rawValue:
        return WebCore.Style.PropertyAllowlist.Highlight.rawValue
    case WebCore.CSSSelectorPseudoElement.Marker.rawValue:
        return WebCore.Style.PropertyAllowlist.Marker.rawValue
    case WebCore.CSSSelectorPseudoElement.FirstLetter.rawValue:
        return WebCore.Style.PropertyAllowlist.FirstLetter.rawValue
    case WebCore.CSSSelectorPseudoElement.FirstLine.rawValue:
        return WebCore.Style.PropertyAllowlist.FirstLine.rawValue
    case WebCore.CSSSelectorPseudoElement.UserAgentPart.rawValue:
        if videoEnabled {
            let val = storage.atomAt(record.primaryIndex)
            if ruleFeatureAtomEqualsASCII(val, "cue") {
                return 2
            }
            if ruleFeatureAtomEqualsASCII(val, "-internal-cue-background") {
                return 4
            }
        }
        return WebCore.Style.PropertyAllowlist.None.rawValue
    default:
        if videoEnabled && hasCuePseudo && record.pseudoType == cuePseudoRaw {
            return 3
        }
        return WebCore.Style.PropertyAllowlist.None.rawValue
    }
}

private func rsSublistPropertyAllowlist(
    _ sublist: borrowing WebCore.CSSSelectorListStorage
) -> UInt8 {
    let allowNone = WebCore.Style.PropertyAllowlist.None.rawValue
    let subCount = sublist.recordCount()
    guard subCount > 0 else { return allowNone }
    let subList = WebCore.CSSSelectorList(sublist)
    let subRecords: Span<WebCore.CSSSelectorRecord> = subList.records()
    var subStart: UInt32 = 0
    while subStart < subCount {
        let subAllow = ruleDataDeterminePropertyAllowlist(sublist, startIndex: subStart)
        if subAllow != allowNone {
            return subAllow
        }
        subStart = rsNextComplexStartIndex(subRecords, subStart)
    }
    return allowNone
}

private func rsComputeMatchBasedOnRuleHash(
    _ firstRecord: WebCore.CSSSelectorRecord,
    _ storage: borrowing WebCore.CSSSelectorListStorage
) -> WebCore.Style.MatchBasedOnRuleHash {
    if (firstRecord.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) == 0 {
        return .None
    }
    if firstRecord.match == WebCore.CSSSelector.Match.Tag.rawValue {
        if !storage.tagIsUniversalAt(firstRecord.primaryIndex) {
            return WebCore.selectorTagHasHTMLOrStarNS(storage, firstRecord.primaryIndex) ? .ClassC : .None
        }
        let tagQName = storage.qnameAt(firstRecord.primaryIndex)
        let ns = rfQNameNS(tagQName)
        let matchesStarNS = rfIsStarAtom(ns)
        if matchesStarNS || ruleFeatureAtomEqualsASCII(ns, "http://www.w3.org/1999/xhtml") {
            if matchesStarNS && rfQNamePrefix(tagQName).isNull() {
                return .Universal
            }
            return .ClassC
        }
        return .None
    }
    if ruleDataIsCommonPseudoClassSelector(firstRecord) {
        return .ClassB
    }
    if firstRecord.match == WebCore.CSSSelector.Match.Id.rawValue {
        return .ClassA
    }
    if firstRecord.match == WebCore.CSSSelector.Match.Class.rawValue {
        return .ClassB
    }
    return .None
}

/// Contiguous `(offset, count)` slice descriptor into `FrozenRuleSet` rule or identifier slabs.
struct RuleBucketRange: BitwiseCopyable, Sendable {
    var offset: UInt32 = 0
    var count: UInt32 = 0
}

/// Contiguous `(offset, count, shift)` slice descriptor into `FrozenRuleSet.allBuckets`.
struct FrozenBucketSlice: BitwiseCopyable, Sendable {
    var offset: UInt32 = 0
    var count: UInt32 = 0
    var shift: UInt32 = 63
}

/// Probes a power-of-two `RuleBucketSlot` slice inside `FrozenRuleSet.allBuckets` using Fibonacci hashing.
@inline(always)
func lookupRuleBucketSlice(
    _ allBuckets: Span<RuleBucketSlot>,
    _ slice: FrozenBucketSlice,
    key: UInt64
) -> (offset: Int, count: Int) {
    let n = Int(slice.count)
    if key == 0 || n == 0 {
        return (0, 0)
    }
    let base = Int(slice.offset)
    let mask = n &- 1
    var idx = Int(truncatingIfNeeded: (key &* 0x9E37_79B9_7F4A_7C15) >> slice.shift)
    while true {
        let slot = allBuckets[base &+ idx]
        if slot.key == key {
            return (Int(slot.offset), Int(slot.count))
        }
        if slot.key == 0 {
            return (0, 0)
        }
        idx = (idx &+ 1) & mask
    }
}

/// Open-addressed hash slot mapping a non-zero `UInt64` identity or hash key to a contiguous rule range.
struct RuleBucketSlot: BitwiseCopyable, Sendable {
    var key: UInt64 = 0
    var offset: UInt32 = 0
    var count: UInt32 = 0
}

/// Probes a power-of-two `RuleBucketSlot` table using Fibonacci hashing.
@inline(always)
func lookupRuleBucket(
    _ table: Span<RuleBucketSlot>,
    shift: UInt32,
    key: UInt64
) -> (offset: Int, count: Int) {
    let n = table.count
    if key == 0 || n == 0 {
        return (0, 0)
    }
    let mask = n &- 1
    var idx = Int(truncatingIfNeeded: (key &* 0x9E37_79B9_7F4A_7C15) >> shift)
    while true {
        let slot = table[idx]
        if slot.key == key {
            return (Int(slot.offset), Int(slot.count))
        }
        if slot.key == 0 {
            return (0, 0)
        }
        idx = (idx &+ 1) & mask
    }
}

/// 24-byte hot candidate entry holding raw 32-bit Bloom hashes, cascade position, and fast-path flags.
struct HotRuleEntry: BitwiseCopyable, Sendable {
    static let flagCanMatchPseudo: UInt8 = 1 << 0
    static let flagIsEnabled: UInt8 = 1 << 1
    static let flagHasEmptyProperties: UInt8 = 1 << 2
    static let flagIsStartingStyle: UInt8 = 1 << 3
    static let flagSameSecurityOriginOnly: UInt8 = 1 << 4
    static let flagGeneratesPseudoBox: UInt8 = 1 << 5
    static let flagHasContainerOrScope: UInt8 = 1 << 6
    static let flagIsPureFastHash: UInt8 = 1 << 7

    var h0: UInt32
    var h1: UInt32
    var h2: UInt32
    var h3: UInt32
    var position: UInt32
    var packedHotFlags: UInt32

    @inline(always)
    static func packHotFlags(
        flags: UInt8,
        matchBasedOnRuleHash: UInt8,
        layerPriority: UInt16,
        hasContainerQuery: Bool,
        hasScopeRule: Bool
    ) -> UInt32 {
        var combinedFlags = flags
        if hasContainerQuery || hasScopeRule {
            combinedFlags |= Self.flagHasContainerOrScope
        }
        return UInt32(combinedFlags)
            | (UInt32(matchBasedOnRuleHash) << 8)
            | (UInt32(layerPriority) << 16)
    }

    @inline(always)
    var hash0: UInt32 { h0 }

    @inline(always)
    var hash1: UInt32 { h1 }

    @inline(always)
    var hash2: UInt32 { h2 }

    @inline(always)
    var hash3: UInt32 { h3 }

    @inline(always)
    var flags: UInt8 {
        UInt8(truncatingIfNeeded: packedHotFlags)
    }

    @inline(always)
    var matchBasedOnRuleHash: UInt8 {
        UInt8(truncatingIfNeeded: packedHotFlags >> 8)
    }

    @inline(always)
    var layerPriority: UInt16 {
        UInt16(truncatingIfNeeded: packedHotFlags >> 16)
    }
}

/// Cold per-rule metadata indexed only after fast-path and Bloom-filter rejection pass (16 bytes, power-of-two stride).
struct ColdRuleMetadata: BitwiseCopyable, Sendable {
    var styleRuleToken: UInt32
    var specificity: UInt32
    var rawStorageSlot: UInt16
    var rawSelectorIndex: UInt16
    var rawSelectorListIndex: UInt16
    var allowlistAndLink: UInt16

    @inline(always)
    static func packAllowlistAndLink(
        propertyAllowlist: UInt8,
        linkMatchType: UInt8
    ) -> UInt16 {
        UInt16(propertyAllowlist) | (UInt16(linkMatchType) << 8)
    }

    @inline(always)
    var storageSlot: UInt32 { UInt32(rawStorageSlot) }

    @inline(always)
    var selectorIndex: UInt32 { UInt32(rawSelectorIndex) }

    @inline(always)
    var selectorListIndex: UInt32 { UInt32(rawSelectorListIndex) }

    @inline(always)
    var propertyAllowlist: UInt8 {
        UInt8(truncatingIfNeeded: allowlistAndLink)
    }

    @inline(always)
    var linkMatchType: UInt8 {
        UInt8(truncatingIfNeeded: allowlistAndLink >> 8)
    }
}

/// Side-table entry holding `@container` and `@scope` IDs, populated only when a `FrozenRuleSet` has any.
struct ColdContainerScopeMeta: BitwiseCopyable, Sendable {
    var containerQueryId: UInt32
    var scopeRuleId: UInt32
}

/// Compact `BitwiseCopyable` rule entry stored directly in `SwiftRuleSetState` buckets.
struct StoredSwiftRuleEntry: Sendable, BitwiseCopyable {
    static let flagCanMatchPseudo: UInt8 = 1 << 0
    static let flagIsEnabled: UInt8 = 1 << 1
    static let flagHasEmptyProperties: UInt8 = 1 << 2
    static let flagIsStartingStyle: UInt8 = 1 << 3
    static let flagSameSecurityOriginOnly: UInt8 = 1 << 4
    static let flagGeneratesPseudoBox: UInt8 = 1 << 5
    static let flagIsPureFastHash: UInt8 = 1 << 7

    var styleRuleToken: UInt32
    var storageSlot: UInt32
    var selectorIndex: UInt32
    var selectorListIndex: UInt32
    var position: UInt32
    var specificity: UInt32
    var hash0: UInt32
    var hash1: UInt32
    var hash2: UInt32
    var hash3: UInt32
    var layerId: UInt32
    var containerQueryId: UInt32
    var scopeRuleId: UInt32
    var matchBasedOnRuleHash: UInt8
    var linkMatchType: UInt8
    var propertyAllowlist: UInt8
    var flags: UInt8
}

/// 8-byte intrusive linked-list node indexing `SwiftRuleSetState.pendingRules`.
struct RuleBuilderNode: BitwiseCopyable, Sendable {
    static let none: UInt32 = 0xFFFF_FFFF

    var ruleIndex: UInt32
    var next: UInt32
}

/// 8-byte intrusive prepend-order list head indexing `SwiftRuleSetState.bucketNodes` (zero per-bucket heap storage).
struct FixedRuleList: BitwiseCopyable, Sendable {
    var head: UInt32 = RuleBuilderNode.none
    var count: UInt32 = 0

    @inline(always)
    mutating func append(ruleIndex: UInt32, nodes: inout ContiguousArray<RuleBuilderNode>) {
        let nodeIdx = UInt32(truncatingIfNeeded: nodes.count)
        nodes.append(RuleBuilderNode(ruleIndex: ruleIndex, next: head))
        head = nodeIdx
        count &+= 1
    }
}

/// Flat open-addressed Fibonacci-hashed builder bucket table with zero per-bucket heap allocations and zero SipHash.
struct RuleBuilderTable: Sendable {
    struct Slot: BitwiseCopyable, Sendable {
        var key: UInt64 = 0
        var head: UInt32 = RuleBuilderNode.none
        var count: UInt32 = 0
    }

    var slots: ContiguousArray<Slot> = []
    var shift: UInt32 = 63
    var bucketCount: Int = 0
    var totalEntries: Int = 0

    @inline(always)
    borrowing func count(forKey key: UInt64) -> Int {
        let slotsSpan = slots.span
        let n = slotsSpan.count
        if key == 0 || n == 0 {
            return 0
        }
        let mask = n &- 1
        var idx = Int(truncatingIfNeeded: (key &* 0x9E37_79B9_7F4A_7C15) >> shift)
        while true {
            let s = slotsSpan[idx]
            if s.key == key {
                return Int(s.count)
            }
            if s.key == 0 {
                return 0
            }
            idx = (idx &+ 1) & mask
        }
    }

    @inline(never)
    private mutating func rehash(to newCap: Int) {
        let newShift = UInt32(64 &- newCap.trailingZeroBitCount)
        var nextSlots = ContiguousArray<Slot>(repeating: Slot(), count: newCap)
        let mask = newCap &- 1
        do {
            let oldSpan = slots.span
            let oldLen = oldSpan.count
            var nextSpan = nextSlots.mutableSpan
            var i = 0
            while i < oldLen {
                let s = oldSpan[i]
                if s.key != 0 {
                    var idx = Int(truncatingIfNeeded: (s.key &* 0x9E37_79B9_7F4A_7C15) >> newShift)
                    while nextSpan[idx].key != 0 {
                        idx = (idx &+ 1) & mask
                    }
                    nextSpan[idx] = s
                }
                i &+= 1
            }
        }
        slots = nextSlots
        shift = newShift
    }

    mutating func reserveBuckets(_ minBuckets: Int) {
        if minBuckets <= 0 {
            return
        }
        var cap = slots.isEmpty ? 32 : slots.count
        while minBuckets &* 2 > cap {
            cap &*= 2
        }
        if cap > slots.count {
            rehash(to: cap)
        }
    }

    @discardableResult
    @inline(never)
    mutating func append(
        key: UInt64,
        ruleIndex: UInt32,
        nodes: inout ContiguousArray<RuleBuilderNode>,
        initialCapacity: Int = 32
    ) -> Bool {
        if key == 0 {
            return false
        }
        if (bucketCount &+ 1) &* 2 > slots.count {
            rehash(to: slots.isEmpty ? initialCapacity : slots.count &* 2)
        }
        var slotsSpan = slots.mutableSpan
        let mask = slotsSpan.count &- 1
        var idx = Int(truncatingIfNeeded: (key &* 0x9E37_79B9_7F4A_7C15) >> shift)
        while true {
            let s = slotsSpan[idx]
            if s.key == 0 {
                let nodeIdx = UInt32(truncatingIfNeeded: nodes.count)
                nodes.append(RuleBuilderNode(ruleIndex: ruleIndex, next: RuleBuilderNode.none))
                slotsSpan[idx] = Slot(key: key, head: nodeIdx, count: 1)
                bucketCount &+= 1
                totalEntries &+= 1
                return true
            }
            if s.key == key {
                let nodeIdx = UInt32(truncatingIfNeeded: nodes.count)
                nodes.append(RuleBuilderNode(ruleIndex: ruleIndex, next: s.head))
                slotsSpan[idx] = Slot(key: key, head: nodeIdx, count: s.count &+ 1)
                totalEntries &+= 1
                return false
            }
            idx = (idx &+ 1) & mask
        }
    }
}

/// Consolidated value-type state for `SwiftRuleSetObject` (`1` `swift_beginAccess` per call, `UInt64` atom identity buckets,
/// `nonEmptyMask` bitmask, and O(1) `disabledWordBits` dynamic media-query toggle).
struct SwiftRuleSetState: ~Copyable {
    static let maskId: UInt32 = 1 << 0
    static let maskClass: UInt32 = 1 << 1
    static let maskAttrLower: UInt32 = 1 << 2
    static let maskAttrLocal: UInt32 = 1 << 3
    static let maskTagLower: UInt32 = 1 << 4
    static let maskTagUpper: UInt32 = 1 << 5
    static let maskShadowPseudo: UInt32 = 1 << 6
    static let maskNamedPseudo: UInt32 = 1 << 7
    static let maskLink: UInt32 = 1 << 8
    static let maskFocus: UInt32 = 1 << 9
    static let maskFocusVisible: UInt32 = 1 << 10
    static let maskFullscreen: UInt32 = 1 << 11
    static let maskRoot: UInt32 = 1 << 12
    static let maskHost: UInt32 = 1 << 13
    static let maskShadowHostUniversal: UInt32 = 1 << 14
    static let maskSlotted: UInt32 = 1 << 15
    static let maskPart: UInt32 = 1 << 16
    static let maskCue: UInt32 = 1 << 17
    static let maskUniversal: UInt32 = 1 << 18
    static let maskUniversalPseudo: UInt32 = 1 << 19
    static let maskAnyAttr: UInt32 = maskAttrLower | maskAttrLocal
    static let maskAnyHost: UInt32 = maskHost | maskShadowHostUniversal

    var pendingRules: ContiguousArray<StoredSwiftRuleEntry> = []
    var bucketNodes: ContiguousArray<RuleBuilderNode> = []
    var idRules = RuleBuilderTable()
    var classRules = RuleBuilderTable()
    var attrLowerRules = RuleBuilderTable()
    var attrLocalRules = RuleBuilderTable()
    var tagLowercaseLocalNameRules = RuleBuilderTable()
    var tagUppercaseLocalNameRules = RuleBuilderTable()
    var shadowPseudoElementRules = RuleBuilderTable()
    var shadowPseudoHashToIds: [UInt32: [UInt64]] = [:]
    var namedPseudoElementRules = RuleBuilderTable()

    var linkPseudoClassRules = FixedRuleList()
    var focusPseudoClassRules = FixedRuleList()
    var focusVisiblePseudoClassRules = FixedRuleList()
    var fullscreenPseudoClassRules = FixedRuleList()
    var rootElementRules = FixedRuleList()
    var hostPseudoClassRules = FixedRuleList()
    var shadowHostRulesInUniversalBucket = FixedRuleList()
    var slottedPseudoElementRules = FixedRuleList()
    var partPseudoElementRules = FixedRuleList()
    var cuePseudoRules = FixedRuleList()
    var universalRules = FixedRuleList()
    var universalPseudoElementRules = FixedRuleList()

    var nonEmptyMask: UInt32 = 0
    var universalHTMLPseudoTypesMask: UInt64 = 0
    var universalPseudoTypesMask: UInt64 = 0
    var universalHTMLPseudoGeneratesBox: Bool = false
    var universalPseudoGeneratesBox: Bool = false

    var selectorStorages: ContiguousArray<WebCore.CSSSelectorListStorage> = []
    var styleRuleTokenForPosition: ContiguousArray<UInt32> = []
    var retainedAtomIds = AtomIdSet()
    var retainedAtoms: ContiguousArray<WTF.AtomString> = []

    var layerParents: [UInt32: UInt32] = [:]
    var layerChildren: [UInt32: [UInt32]] = [:]
    var layerKeyToId: [UInt64: UInt32] = [:]
    var layerPriorities: [UInt32: UInt16] = [:]
    var nextLayerId: UInt32 = 1

    var scopeRules: ContiguousArray<SwiftScopeRuleEntry> = []
    var pageRuleStorages: [WebCore.CSSSelectorListStorage?] = []
    var pendingCueStorages: [WebCore.CSSSelectorListStorage] = []

    var containerCustomPropertyAtoms: [WTF.AtomString] = []
    var containerCustomPropertyIds = AtomIdSet()

    var ruleCount: UInt32 = 0
    var containerCount: UInt32 = 0
    var nextCueRuleToken: UInt32 = 0

    var features = SwiftRuleFeatureSet()
    var collectionContext = SwiftRuleFeatureSet.CollectionContext()
    var hasHostPseudoClassRulesMatchingInShadowTree: Bool = false
    var hasUnsyncedFeatures: Bool = false
    var isFrozen: Bool = false

    var hasAttributeRules: Bool {
        borrowing get { (nonEmptyMask & Self.maskAnyAttr) != 0 }
    }

    var hasUserAgentPartRules: Bool {
        borrowing get { (nonEmptyMask & Self.maskShadowPseudo) != 0 }
    }

    var hasRulesMatchingShadowHost: Bool {
        borrowing get { (nonEmptyMask & Self.maskAnyHost) != 0 }
    }

    @inline(always)
    mutating func retainOwnedAtom(_ atom: WTF.AtomString) -> UInt64 {
        let id = WebCore.atomStringIdentity(atom)
        if id != 0 && retainedAtomIds.insert(id).inserted {
            retainedAtoms.append(atom)
        }
        return id
    }

    @inline(always)
    mutating func retainStorageAtom(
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
    mutating func retainOwnedAtomForBucket(_ atom: WTF.AtomString, maskBit: UInt32) -> UInt64 {
        let id = retainOwnedAtom(atom)
        if id != 0 {
            nonEmptyMask |= maskBit
        }
        return id
    }

    @inline(always)
    mutating func retainStorageAtomForBucket(
        _ storage: borrowing WebCore.CSSSelectorListStorage,
        atomIndex: UInt32,
        maskBit: UInt32
    ) -> UInt64 {
        let id = storage.atomIdentityAt(atomIndex)
        if id != 0 {
            nonEmptyMask |= maskBit
        }
        return id
    }

    @inline(never)
    mutating func ensureInitialArenaCapacity() {
        if pendingRules.capacity == 0 {
            pendingRules.reserveCapacity(128)
        }
        if bucketNodes.capacity == 0 {
            bucketNodes.reserveCapacity(128)
        }
        if styleRuleTokenForPosition.capacity == 0 {
            styleRuleTokenForPosition.reserveCapacity(128)
        }
        if selectorStorages.capacity == 0 {
            selectorStorages.reserveCapacity(64)
        }
    }

    @inline(always)
    private mutating func appendPendingRule(_ entry: StoredSwiftRuleEntry) -> UInt32 {
        let idx = UInt32(truncatingIfNeeded: pendingRules.count)
        pendingRules.append(entry)
        return idx
    }

    @inline(always)
    private static func appendFixedRule(
        _ entry: StoredSwiftRuleEntry,
        maskBit: UInt32,
        nonEmptyMask: inout UInt32,
        pendingRules: inout ContiguousArray<StoredSwiftRuleEntry>,
        bucketNodes: inout ContiguousArray<RuleBuilderNode>,
        to list: inout FixedRuleList
    ) {
        nonEmptyMask |= maskBit
        let rIdx = UInt32(truncatingIfNeeded: pendingRules.count)
        pendingRules.append(entry)
        list.append(ruleIndex: rIdx, nodes: &bucketNodes)
    }

    mutating func appendShadowPseudoBucket(
        _ atom: WTF.AtomString,
        entry: StoredSwiftRuleEntry
    ) {
        let id = retainOwnedAtom(atom)
        guard id != 0 else { return }
        let hash = atom.existingHash()
        nonEmptyMask |= Self.maskShadowPseudo
        let rIdx = appendPendingRule(entry)
        let isNew = shadowPseudoElementRules.append(key: id, ruleIndex: rIdx, nodes: &bucketNodes)
        if isNew && hash != 0 {
            shadowPseudoHashToIds[hash, default: []].append(id)
        }
    }

    mutating func registerStorage(_ storage: borrowing WebCore.CSSSelectorListStorage) -> UInt32 {
        let slot = UInt32(truncatingIfNeeded: selectorStorages.count)
        selectorStorages.append(copy storage)
        return slot
    }

    mutating func reserveForRules(_ count: UInt32) {
        let target = Int(ruleCount &+ count)
        if styleRuleTokenForPosition.capacity < target {
            styleRuleTokenForPosition.reserveCapacity(target)
        }
        if pendingRules.capacity < target {
            pendingRules.reserveCapacity(target)
        }
        if bucketNodes.capacity < target {
            bucketNodes.reserveCapacity(target)
        }
        if selectorStorages.capacity < target {
            selectorStorages.reserveCapacity(target)
        }
        if target >= 16 {
            if classRules.slots.isEmpty {
                classRules.reserveBuckets(min(target / 2, 4096))
            }
        }
        if target >= 32 {
            if tagLowercaseLocalNameRules.slots.isEmpty {
                tagLowercaseLocalNameRules.reserveBuckets(min(target / 4, 256))
            }
            if tagUppercaseLocalNameRules.slots.isEmpty {
                tagUppercaseLocalNameRules.reserveBuckets(min(target / 4, 256))
            }
        }
        if target >= 256 {
            if idRules.slots.isEmpty {
                idRules.reserveBuckets(min(target / 4, 2048))
            }
        }
        collectionContext.reserveForRules(target)
    }

    mutating func finalizeCascadeLayers() {
        layerPriorities.removeAll(keepingCapacity: true)
        var nextPriority: UInt16 = 1
        var stack: [(UInt32, Int)] = []
        stack.reserveCapacity(8)
        stack.append((0, 0))
        while let (node, idx) = stack.last {
            stack.removeLast()
            let children = layerChildren[node] ?? []
            if idx < children.count {
                stack.append((node, idx + 1))
                stack.append((children[idx], 0))
            } else if node != 0 {
                layerPriorities[node] = nextPriority
                if nextPriority < UInt16.max - 1 {
                    nextPriority &+= 1
                }
            }
        }
    }

    borrowing func scopeChain(_ scopeId: UInt32) -> [UInt32] {
        if scopeId == 0 || scopeRules.isEmpty {
            return []
        }
        var chain: [UInt32] = []
        chain.reserveCapacity(4)
        var cur = scopeId
        while cur > 0 && Int(cur &- 1) < scopeRules.count {
            chain.append(cur)
            cur = scopeRules[Int(cur &- 1)].parent
        }
        chain.reverse()
        return chain
    }

    borrowing func activeScopeEntries(for scopeId: UInt32) -> [SwiftScopeRuleEntry] {
        guard scopeId > 0 && !scopeRules.isEmpty else {
            return []
        }
        var chain: [SwiftScopeRuleEntry] = []
        chain.reserveCapacity(4)
        var current = scopeId
        while current > 0 && Int(current &- 1) < scopeRules.count {
            let entry = scopeRules[Int(current &- 1)]
            chain.append(entry)
            current = entry.parent
        }
        chain.reverse()
        return chain
    }

    borrowing func findStyleRuleToken(position: UInt32) -> UInt32? {
        let idx = Int(position)
        return idx < styleRuleTokenForPosition.count ? styleRuleTokenForPosition[idx] : nil
    }

    mutating func shrinkToFit() {
        features.shrinkToFit()
    }

    private struct RareUACandidate {
        var customPrevKind: UInt8 = 0
        var pickerPrevKind: UInt8 = 0
        var customPartAtom: WTF.AtomString? = nil
        var pickerArgAtom: WTF.AtomString? = nil
        var customCueBgStorage: WebCore.CSSSelectorListStorage? = nil
    }

    private struct RightmostBucketCandidates: BitwiseCopyable {
        var flags = RightmostCompoundFlags()
        var classBucketSize: Int = -1
        var idKey: UInt64 = 0
        var classKey: UInt64 = 0
        var attrLocalKey: UInt64 = 0
        var attrLowerKey: UInt64 = 0
        var tagLocalKey: UInt64 = 0
        var tagLowerKey: UInt64 = 0
        var namedPseudoHash: UInt32 = 0
        var headingHighestLevel: UInt8 = 0
        var otherPseudoTypeRaw: UInt8 = 0xFF
        var otherPseudoIsHTML: Bool = false
        var hasClassCandidate: Bool = false
        var hasAttrCandidate: Bool = false
        var hasCustomPseudo: Bool = false
        var hasPickerPseudo: Bool = false
        var hasNamedPseudo: Bool = false
        var hasLinkSelector: Bool = false
        var hasFocusSelector: Bool = false
        var hasFocusVisibleSelector: Bool = false
        var hasRootElementSelector: Bool = false
        var hasHostPseudoClassSelector: Bool = false
        var hasFullscreenPseudoClassSelector: Bool = false
        var hasSlottedPseudoElementSelector: Bool = false
        var hasPartPseudoElementSelector: Bool = false
        var hasCuePseudoElementSelector: Bool = false
    }

    private static func uaPrecedingKind(
        _ records: Span<WebCore.CSSSelectorRecord>,
        index: UInt32
    ) -> UInt8 {
        guard let prevIdx = rsPrecedingInComplexIndex(records, index) else {
            return 0
        }
        let prev = records[Int(prevIdx)]
        if prev.match == WebCore.CSSSelector.Match.PseudoElement.rawValue {
            if prev.pseudoType == WebCore.CSSSelectorPseudoElement.Part.rawValue {
                return 1
            }
            if prev.pseudoType == WebCore.CSSSelectorPseudoElement.Slotted.rawValue {
                return 2
            }
        }
        return 0
    }

    private borrowing func inspectRightmostSimpleRecord(
        _ current: WebCore.CSSSelectorRecord,
        storage: borrowing WebCore.CSSSelectorListStorage,
        records: Span<WebCore.CSSSelectorRecord>,
        index: UInt32,
        rareUA: inout RareUACandidate?,
        hasCuePseudo: Bool,
        cuePseudoRaw: UInt8,
        fullscreenEnabled: Bool,
        fullscreenBase: UInt8,
        candidates: inout RightmostBucketCandidates
    ) {
        switch current.match {
        case WebCore.CSSSelector.Match.Id.rawValue:
            candidates.flags.hasId = true
            candidates.idKey = storage.atomIdentityAt(current.primaryIndex)

        case WebCore.CSSSelector.Match.List.rawValue:
            if !selectorRecordIsEquivalentToClass(current) {
                candidates.flags.hasAttribute = true
                if rsShouldHaveBucketForAttributeName(storage, current) {
                    candidates.hasAttrCandidate = true
                    candidates.attrLocalKey = storage.tagLocalNameIdentityAt(current.primaryIndex, false)
                    candidates.attrLowerKey = storage.tagLocalNameIdentityAt(current.primaryIndex, true)
                }
                break
            }
            fallthrough

        case WebCore.CSSSelector.Match.Class.rawValue:
            candidates.flags.hasClass = true
            let atomIdx = selectorRecordIsAttribute(current.match) ? current.auxIndex : current.primaryIndex
            let classId = storage.atomIdentityAt(atomIdx)
            if !candidates.hasClassCandidate {
                candidates.hasClassCandidate = true
                candidates.classKey = classId
                candidates.classBucketSize = -1
            } else {
                if candidates.classBucketSize < 0 {
                    candidates.classBucketSize = classRules.count(forKey: candidates.classKey)
                }
                if candidates.classBucketSize > 0 {
                    let newSize = classRules.count(forKey: classId)
                    if newSize < candidates.classBucketSize {
                        candidates.classKey = classId
                        candidates.classBucketSize = newSize
                    }
                }
            }

        case WebCore.CSSSelector.Match.Exact.rawValue,
            WebCore.CSSSelector.Match.Set.rawValue,
            WebCore.CSSSelector.Match.Hyphen.rawValue,
            WebCore.CSSSelector.Match.Contain.rawValue,
            WebCore.CSSSelector.Match.Begin.rawValue,
            WebCore.CSSSelector.Match.End.rawValue:
            candidates.flags.hasAttribute = true
            if rsShouldHaveBucketForAttributeName(storage, current) {
                candidates.hasAttrCandidate = true
                candidates.attrLocalKey = storage.tagLocalNameIdentityAt(current.primaryIndex, false)
                candidates.attrLowerKey = storage.tagLocalNameIdentityAt(current.primaryIndex, true)
            }

        case WebCore.CSSSelector.Match.Tag.rawValue:
            if !storage.tagIsUniversalAt(current.primaryIndex) {
                candidates.flags.hasTag = true
                candidates.tagLocalKey = storage.tagLocalNameIdentityAt(current.primaryIndex, false)
                candidates.tagLowerKey = storage.tagLocalNameIdentityAt(current.primaryIndex, true)
            }

        case WebCore.CSSSelector.Match.PseudoElement.rawValue,
            WebCore.CSSSelector.Match.PseudoClass.rawValue:
            inspectRightmostPseudoRecord(
                current,
                storage: storage,
                records: records,
                index: index,
                rareUA: &rareUA,
                hasCuePseudo: hasCuePseudo,
                cuePseudoRaw: cuePseudoRaw,
                fullscreenEnabled: fullscreenEnabled,
                fullscreenBase: fullscreenBase,
                candidates: &candidates
            )

        default:
            break
        }
    }

    @inline(never)
    private borrowing func inspectRightmostPseudoRecord(
        _ current: WebCore.CSSSelectorRecord,
        storage: borrowing WebCore.CSSSelectorListStorage,
        records: Span<WebCore.CSSSelectorRecord>,
        index: UInt32,
        rareUA: inout RareUACandidate?,
        hasCuePseudo: Bool,
        cuePseudoRaw: UInt8,
        fullscreenEnabled: Bool,
        fullscreenBase: UInt8,
        candidates: inout RightmostBucketCandidates
    ) {
        switch current.match {
        case WebCore.CSSSelector.Match.PseudoElement.rawValue:
            switch current.pseudoType {
            case WebCore.CSSSelectorPseudoElement.Picker.rawValue:
                candidates.flags.hasUserAgentPartPseudoElement = true
                candidates.flags.disablesSelectorFiltering = true
                candidates.hasPickerPseudo = true
                var ua = rareUA ?? RareUACandidate()
                ua.pickerPrevKind = Self.uaPrecedingKind(records, index: index)
                if current.auxIndex != WebCore.CSSSelectorRecord.noIndex && current.listCount > 0 {
                    let payload = storage.rarePayloadAt(current.auxIndex)
                    ua.pickerArgAtom = storage.atomAt(payload.listOffset)
                } else {
                    ua.pickerArgAtom = nil
                }
                rareUA = ua
            case WebCore.CSSSelectorPseudoElement.UserAgentPart.rawValue,
                WebCore.CSSSelectorPseudoElement.UserAgentPartLegacyAlias.rawValue:
                candidates.flags.hasUserAgentPartPseudoElement = true
                candidates.flags.disablesSelectorFiltering = true
                candidates.hasCustomPseudo = true
                var ua = rareUA ?? RareUACandidate()
                ua.customPrevKind = Self.uaPrecedingKind(records, index: index)
                let partValue = storage.atomAt(current.primaryIndex)
                ua.customPartAtom = partValue
                ua.customCueBgStorage = nil
                if hasCuePseudo && ruleFeatureAtomEqualsASCII(partValue, "cue") {
                    var hasNullArgument = true
                    if current.auxIndex != WebCore.CSSSelectorRecord.noIndex {
                        let payload = storage.rarePayloadAt(current.auxIndex)
                        if payload.argumentAtom != WebCore.CSSSelectorRecord.noIndex {
                            hasNullArgument = storage.atomAt(payload.argumentAtom).isNull()
                        }
                    }
                    if hasNullArgument {
                        ua.customCueBgStorage = cloneCueBackgroundSelectorStorage(storage, customIndex: index)
                    }
                }
                rareUA = ua
            case WebCore.CSSSelectorPseudoElement.Slotted.rawValue:
                candidates.flags.hasSlottedPseudoElement = true
                candidates.flags.disablesSelectorFiltering = true
                candidates.hasSlottedPseudoElementSelector = true
            case WebCore.CSSSelectorPseudoElement.Part.rawValue:
                candidates.flags.hasPartPseudoElement = true
                candidates.flags.disablesSelectorFiltering = true
                candidates.hasPartPseudoElementSelector = true
            case WebCore.CSSSelectorPseudoElement.ViewTransitionGroup.rawValue,
                WebCore.CSSSelectorPseudoElement.ViewTransitionImagePair.rawValue,
                WebCore.CSSSelectorPseudoElement.ViewTransitionOld.rawValue,
                WebCore.CSSSelectorPseudoElement.ViewTransitionNew.rawValue:
                if current.auxIndex != WebCore.CSSSelectorRecord.noIndex && current.listCount > 0 {
                    let payload = storage.rarePayloadAt(current.auxIndex)
                    if payload.listKind == .Strings {
                        let firstName = storage.atomAt(payload.listOffset)
                        if !rfIsStarAtom(firstName) {
                            candidates.hasNamedPseudo = true
                            candidates.namedPseudoHash = firstName.existingHash()
                        }
                    }
                }
            default:
                if hasCuePseudo && current.pseudoType == cuePseudoRaw {
                    candidates.flags.hasCuePseudoElement = true
                    candidates.hasCuePseudoElementSelector = true
                } else {
                    var eligibleRaw: UInt8 = 0xFF
                    var eligibleIsHTML = false
                    if rsPrecedingInComplexIndex(records, index) == nil,
                        let stylePseudoType = ruleSetStylePseudoElementType(for: current.pseudoType)
                    {
                        let leftmostIdx = rsLeftmostInCompoundIndex(records, index)
                        if rsPrecedingInComplexIndex(records, leftmostIdx) == index {
                            let leftmostRec = records[Int(leftmostIdx)]
                            if leftmostRec.match == WebCore.CSSSelector.Match.Tag.rawValue
                                && storage.tagIsUniversalAt(leftmostRec.primaryIndex)
                            {
                                let qname = storage.qnameAt(leftmostRec.primaryIndex)
                                let isHTML = ruleFeatureAtomEqualsASCII(rfQNameNS(qname), "http://www.w3.org/1999/xhtml")
                                if isHTML || rfIsAnyQName(qname) {
                                    eligibleRaw = stylePseudoType.rawValue
                                    eligibleIsHTML = isHTML
                                }
                            }
                        } else if leftmostIdx == index {
                            eligibleRaw = stylePseudoType.rawValue
                        }
                    }
                    candidates.otherPseudoTypeRaw = eligibleRaw
                    candidates.otherPseudoIsHTML = eligibleIsHTML
                }
            }

        case WebCore.CSSSelector.Match.PseudoClass.rawValue:
            switch current.pseudoType {
            case WebCore.CSSSelectorPseudoClass.Link.rawValue,
                WebCore.CSSSelectorPseudoClass.Visited.rawValue,
                WebCore.CSSSelectorPseudoClass.AnyLink.rawValue:
                candidates.flags.hasLinkPseudoClass = true
                candidates.hasLinkSelector = true
            case WebCore.CSSSelectorPseudoClass.Focus.rawValue:
                candidates.flags.hasFocusPseudoClass = true
                candidates.hasFocusSelector = true
            case WebCore.CSSSelectorPseudoClass.FocusVisible.rawValue:
                candidates.flags.hasFocusVisiblePseudoClass = true
                candidates.hasFocusVisibleSelector = true
            case WebCore.CSSSelectorPseudoClass.Host.rawValue:
                candidates.flags.hasHostPseudoClass = true
                candidates.hasHostPseudoClassSelector = true
            case WebCore.CSSSelectorPseudoClass.Root.rawValue:
                candidates.flags.hasRootPseudoClass = true
                candidates.hasRootElementSelector = true
            case WebCore.CSSSelectorPseudoClass.Heading.rawValue:
                var highest: UInt8 = 0
                if current.auxIndex != WebCore.CSSSelectorRecord.noIndex {
                    let payload = storage.rarePayloadAt(current.auxIndex)
                    if payload.listKind == .Integers {
                        var idx: UInt32 = 0
                        let count = UInt32(current.listCount)
                        while idx < count {
                            let level = storage.intItemAt(payload.listOffset &+ idx)
                            if level >= 1 && level <= 9 {
                                let clamped = UInt8(min(level, 6))
                                if clamped > highest {
                                    highest = clamped
                                }
                            }
                            idx &+= 1
                        }
                    } else {
                        highest = 6
                    }
                } else {
                    highest = 6
                }
                candidates.headingHighestLevel = highest
            case WebCore.CSSSelectorPseudoClass.Is.rawValue,
                WebCore.CSSSelectorPseudoClass.Where.rawValue:
                if current.auxIndex != WebCore.CSSSelectorRecord.noIndex,
                    let sublist = selectorRecordSublist(storage, current),
                    sublist.recordCount() > 0
                {
                    let subList = WebCore.CSSSelectorList(sublist)
                    let subRecords: Span<WebCore.CSSSelectorRecord> = subList.records()
                    let subCount = UInt32(truncatingIfNeeded: subRecords.count)
                    if rsNextComplexStartIndex(subRecords, 0) == subCount {
                        var compoundEnd: UInt32 = 1
                        var probe: UInt32 = 0
                        while let next = rsFollowingInCompoundIndex(subRecords, probe) {
                            compoundEnd = next &+ 1
                            probe = next
                        }
                        var revIdx = compoundEnd
                        while revIdx > 0 {
                            revIdx &-= 1
                            inspectRightmostSimpleRecord(
                                subRecords[Int(revIdx)],
                                storage: sublist,
                                records: subRecords,
                                index: revIdx,
                                rareUA: &rareUA,
                                hasCuePseudo: hasCuePseudo,
                                cuePseudoRaw: cuePseudoRaw,
                                fullscreenEnabled: fullscreenEnabled,
                                fullscreenBase: fullscreenBase,
                                candidates: &candidates
                            )
                        }
                    }
                }
            default:
                if fullscreenEnabled {
                    let p = current.pseudoType
                    if p == WebCore.CSSSelectorPseudoClass.FocusWithin.rawValue &+ 1
                        || p == WebCore.CSSSelectorPseudoClass.InternalHTMLDocument.rawValue &+ 1
                        || p == fullscreenBase &+ 1
                        || p == fullscreenBase
                    {
                        candidates.hasFullscreenPseudoClassSelector = true
                    }
                }
            }

        default:
            break
        }
    }

    @inline(never)
    private static func scopeLinkMatchMask(_ activeScopes: Span<SwiftScopeRuleEntry>) -> UInt32 {
        if activeScopes.isEmpty {
            return SelectorLinkMatchMask.matchAll
        }
        let innermost = activeScopes[activeScopes.count - 1]
        if let scopeStart = innermost.scopeStart, scopeStart.recordCount() > 0 {
            var scopeMask = ruleDataDetermineLinkMatchType(scopeStart, startIndex: 0)
            if let scopeEnd = innermost.scopeEnd, scopeEnd.recordCount() > 0 {
                scopeMask &= ruleDataDetermineLinkMatchType(scopeEnd, startIndex: 0)
            }
            return scopeMask
        }
        return SelectorLinkMatchMask.matchAll
    }

    /// Analyzes one complex selector in a single linear pass over `records`, collects invalidation features, and inserts it into its rightmost-compound bucket.
    @discardableResult
    mutating func addComplexSelectorRule(
        storage: borrowing WebCore.CSSSelectorListStorage,
        records: Span<WebCore.CSSSelectorRecord>,
        storageSlot: UInt32,
        startIndex: UInt32,
        selectorListIndex: UInt32,
        styleRuleToken: UInt32,
        isStartingStyle: WebCore.Style.IsStartingStyle,
        hasEmptyProperties: Bool,
        hasGeneratedContentProperty: Bool,
        hasDocumentSecurityOrigin: Bool,
        layerId: UInt32,
        containerId: UInt32,
        scopeId: UInt32,
        activeScopes: Span<SwiftScopeRuleEntry>,
        scopePairs: Span<SwiftScopeRulePair>,
        shouldCollectFeatures: Bool
    ) -> UInt32 {
        let recordCount = UInt32(truncatingIfNeeded: records.count)
        guard startIndex < recordCount else {
            return recordCount
        }

        let position = ruleCount
        ruleCount &+= 1
        styleRuleTokenForPosition.append(styleRuleToken)

        let firstRec = records[Int(startIndex)]
        let isSingleRecord = (firstRec.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0
        let allowNone = WebCore.Style.PropertyAllowlist.None.rawValue

        // RS-1: Fast path for single-record `#id` / `.class` / non-universal `tag` selectors (no scope, no sublist).
        if isSingleRecord && scopeId == 0 && firstRec.auxIndex == WebCore.CSSSelectorRecord.noIndex {
            let match = firstRec.match
            if match == WebCore.CSSSelector.Match.Id.rawValue
                || match == WebCore.CSSSelector.Match.Class.rawValue
                || match == WebCore.CSSSelector.Match.Tag.rawValue
            {
                var fastCanHandle = true
                var fastSpec: UInt32 = 0
                var fastMatchBased = WebCore.Style.MatchBasedOnRuleHash.None

                if match == WebCore.CSSSelector.Match.Id.rawValue {
                    fastSpec = (firstRec.flags & WebCore.CSSSelectorRecord.flagIsImplicit) != 0 ? 0 : rsSpecificityClassA
                    fastMatchBased = .ClassA
                } else if match == WebCore.CSSSelector.Match.Class.rawValue {
                    fastSpec = (firstRec.flags & WebCore.CSSSelectorRecord.flagIsImplicit) != 0 ? 0 : rsSpecificityClassB
                    fastMatchBased = .ClassB
                } else {
                    if storage.tagIsUniversalAt(firstRec.primaryIndex) {
                        fastCanHandle = false
                    } else {
                        fastSpec = (firstRec.flags & WebCore.CSSSelectorRecord.flagIsImplicit) != 0 ? 0 : rsSpecificityClassC
                        if WebCore.selectorTagHasHTMLOrStarNS(storage, firstRec.primaryIndex) {
                            fastMatchBased = .ClassC
                        }
                    }
                }

                if fastCanHandle {
                    if shouldCollectFeatures {
                        features.collectSingleRecordSimpleFeature(
                            collectionContext: &collectionContext,
                            storage: storage,
                            records: records,
                            storageSlot: storageSlot,
                            selectorStorages: selectorStorages.span,
                            selectorIndex: UInt16(truncatingIfNeeded: startIndex),
                            selectorListIndex: UInt16(truncatingIfNeeded: selectorListIndex),
                            position: position,
                            record: firstRec,
                            isStartingStyle: isStartingStyle,
                            hasEmptyStyleProperties: hasEmptyProperties
                        )
                    }

                    var packedFlags: UInt8 = StoredSwiftRuleEntry.flagIsEnabled
                    if hasEmptyProperties {
                        packedFlags |= StoredSwiftRuleEntry.flagHasEmptyProperties
                    }
                    if isStartingStyle == .Yes {
                        packedFlags |= StoredSwiftRuleEntry.flagIsStartingStyle
                    }
                    if !hasDocumentSecurityOrigin {
                        packedFlags |= StoredSwiftRuleEntry.flagSameSecurityOriginOnly
                    }
                    if (firstRec.flags & WebCore.CSSSelectorRecord.flagMatchLowerCase) == 0 {
                        packedFlags |= StoredSwiftRuleEntry.flagIsPureFastHash
                    }

                    let stored = StoredSwiftRuleEntry(
                        styleRuleToken: styleRuleToken,
                        storageSlot: storageSlot,
                        selectorIndex: startIndex,
                        selectorListIndex: selectorListIndex,
                        position: position,
                        specificity: fastSpec,
                        hash0: 0,
                        hash1: 0,
                        hash2: 0,
                        hash3: 0,
                        layerId: layerId,
                        containerQueryId: containerId,
                        scopeRuleId: 0,
                        matchBasedOnRuleHash: UInt8(fastMatchBased.rawValue),
                        linkMatchType: UInt8(truncatingIfNeeded: SelectorLinkMatchMask.matchAll),
                        propertyAllowlist: allowNone,
                        flags: packedFlags
                    )

                    if match == WebCore.CSSSelector.Match.Id.rawValue {
                        let id = retainStorageAtomForBucket(
                            storage,
                            atomIndex: firstRec.primaryIndex,
                            maskBit: Self.maskId
                        )
                        if id != 0 {
                            let rIdx = appendPendingRule(stored)
                            _ = idRules.append(key: id, ruleIndex: rIdx, nodes: &bucketNodes)
                        }
                    } else if match == WebCore.CSSSelector.Match.Class.rawValue {
                        let id = retainStorageAtomForBucket(
                            storage,
                            atomIndex: firstRec.primaryIndex,
                            maskBit: Self.maskClass
                        )
                        if id != 0 {
                            let rIdx = appendPendingRule(stored)
                            _ = classRules.append(key: id, ruleIndex: rIdx, nodes: &bucketNodes, initialCapacity: 64)
                        }
                    } else {
                        let localId = storage.tagLocalNameIdentityAt(firstRec.primaryIndex, false)
                        let lowerId = storage.tagLocalNameIdentityAt(firstRec.primaryIndex, true)
                        if localId != 0 {
                            nonEmptyMask |= Self.maskTagUpper
                        }
                        if lowerId != 0 {
                            nonEmptyMask |= Self.maskTagLower
                        }
                        if localId != 0 || lowerId != 0 {
                            let rIdx = appendPendingRule(stored)
                            if localId != 0 {
                                _ = tagUppercaseLocalNameRules.append(key: localId, ruleIndex: rIdx, nodes: &bucketNodes)
                            }
                            if lowerId != 0 {
                                _ = tagLowercaseLocalNameRules.append(key: lowerId, ruleIndex: rIdx, nodes: &bucketNodes)
                            }
                        }
                    }
                    return startIndex &+ 1
                }
            }
        }

        return addComplexSelectorRuleGeneral(
            storage: storage,
            records: records,
            storageSlot: storageSlot,
            startIndex: startIndex,
            selectorListIndex: selectorListIndex,
            styleRuleToken: styleRuleToken,
            position: position,
            isSingleRecord: isSingleRecord,
            isStartingStyle: isStartingStyle,
            hasEmptyProperties: hasEmptyProperties,
            hasGeneratedContentProperty: hasGeneratedContentProperty,
            hasDocumentSecurityOrigin: hasDocumentSecurityOrigin,
            layerId: layerId,
            containerId: containerId,
            scopeId: scopeId,
            activeScopes: activeScopes,
            scopePairs: scopePairs,
            shouldCollectFeatures: shouldCollectFeatures
        )
    }

    @inline(never)
    private mutating func addComplexSelectorRuleGeneral(
        storage: borrowing WebCore.CSSSelectorListStorage,
        records: Span<WebCore.CSSSelectorRecord>,
        storageSlot: UInt32,
        startIndex: UInt32,
        selectorListIndex: UInt32,
        styleRuleToken: UInt32,
        position: UInt32,
        isSingleRecord: Bool,
        isStartingStyle: WebCore.Style.IsStartingStyle,
        hasEmptyProperties: Bool,
        hasGeneratedContentProperty: Bool,
        hasDocumentSecurityOrigin: Bool,
        layerId: UInt32,
        containerId: UInt32,
        scopeId: UInt32,
        activeScopes: Span<SwiftScopeRuleEntry>,
        scopePairs: Span<SwiftScopeRulePair>,
        shouldCollectFeatures: Bool
    ) -> UInt32 {
        let recordCount = UInt32(truncatingIfNeeded: records.count)
        let firstRec = records[Int(startIndex)]
        let allowNone = WebCore.Style.PropertyAllowlist.None.rawValue

        let cuePseudoRaw = UInt8(WebCore.CSSParserSwiftCuePseudoElement)
        let hasCuePseudo = cuePseudoRaw != UInt8(WebCore.CSSParserSwiftNoPseudoElement)
        let fullscreenEnabled =
            (WebCore.CSSSelectorPseudoClass.InternalMediaDocument.rawValue
                &- WebCore.CSSSelectorPseudoClass.InternalHTMLDocument.rawValue) == 2
        let fullscreenBase: UInt8 =
            (WebCore.CSSSelectorPseudoClass.InternalHTMLDocument.rawValue &- (fullscreenEnabled ? 2 : 0)) == 1 ? 1 : 0

        let relSubselector = WebCore.CSSSelector.Relation.Subselector.rawValue
        let relDescendant = WebCore.CSSSelector.Relation.DescendantSpace.rawValue
        let relChild = WebCore.CSSSelector.Relation.Child.rawValue
        let matchPseudoElement = WebCore.CSSSelector.Match.PseudoElement.rawValue
        let matchPseudoClass = WebCore.CSSSelector.Match.PseudoClass.rawValue
        let pseudoBefore = WebCore.CSSSelectorPseudoElement.Before.rawValue
        let pseudoAfter = WebCore.CSSSelectorPseudoElement.After.rawValue
        let pseudoMarker = WebCore.CSSSelectorPseudoElement.Marker.rawValue
        let videoEnabled = WebCore.Style.PropertyAllowlist.Highlight.rawValue == 5

        let firstSublist: WebCore.CSSSelectorListStorage? =
            (firstRec.match == matchPseudoClass || firstRec.match == matchPseudoElement)
                && firstRec.auxIndex != WebCore.CSSSelectorRecord.noIndex
            ? selectorRecordSublist(storage, firstRec)
            : nil

        var candidates = RightmostBucketCandidates()
        var rareUA: RareUACandidate? = nil
        var inRightmostCompound = true

        var hashBuckets = InlineHashBucket4()
        var hashRelation = firstRec.relation
        var skipOverSubselectors = true

        var specificity: UInt32 = 0
        var canMatchPseudoElement = false
        var hasBeforeAfterOrMarker = false
        var hasOnlyOneCompound = true
        var hasHostInLastCompound = false
        var hasHostMatchingInSublist = false

        var linkMatchType = SelectorLinkMatchMask.matchAll
        var linkMatchDone = false
        var propertyAllowlist = allowNone

        var walkIndex = startIndex
        while walkIndex < recordCount {
            let rec = records[Int(walkIndex)]
            let isFirst = (rec.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0

            if inRightmostCompound {
                inspectRightmostSimpleRecord(
                    rec,
                    storage: storage,
                    records: records,
                    index: walkIndex,
                    rareUA: &rareUA,
                    hasCuePseudo: hasCuePseudo,
                    cuePseudoRaw: cuePseudoRaw,
                    fullscreenEnabled: fullscreenEnabled,
                    fullscreenBase: fullscreenBase,
                    candidates: &candidates
                )
            }

            let simpleSpec: UInt32
            if (rec.flags & WebCore.CSSSelectorRecord.flagIsImplicit) != 0 {
                simpleSpec = 0
            } else if rec.match == WebCore.CSSSelector.Match.Id.rawValue {
                simpleSpec = rsSpecificityClassA
            } else if rec.match == WebCore.CSSSelector.Match.Class.rawValue {
                simpleSpec = rsSpecificityClassB
            } else if rec.match == WebCore.CSSSelector.Match.Tag.rawValue {
                simpleSpec = storage.tagIsUniversalAt(rec.primaryIndex) ? 0 : rsSpecificityClassC
            } else {
                simpleSpec = rsComputeSimpleSpecificity(rec, storage, ignorePseudoElement: false)
            }
            specificity = rsAddSaturatingSpecificity(specificity, simpleSpec)

            if !isSingleRecord && walkIndex > startIndex {
                if !inRightmostCompound && !candidates.flags.disablesSelectorFiltering {
                    switch hashRelation {
                    case relSubselector:
                        if !skipOverSubselectors {
                            collectSimpleSelectorFilterHash(&hashBuckets, rec, storage)
                        }
                    case relDescendant, relChild:
                        skipOverSubselectors = false
                        collectSimpleSelectorFilterHash(&hashBuckets, rec, storage)
                    default:
                        skipOverSubselectors = true
                    }
                }
                hashRelation = rec.relation
            }

            let recSublist: WebCore.CSSSelectorListStorage? =
                (walkIndex == startIndex)
                ? firstSublist
                : ((rec.match == matchPseudoClass || rec.match == matchPseudoElement)
                    && rec.auxIndex != WebCore.CSSSelectorRecord.noIndex
                    ? selectorRecordSublist(storage, rec)
                    : nil)

            if rec.match == matchPseudoElement {
                canMatchPseudoElement = true
                if hasGeneratedContentProperty && !hasBeforeAfterOrMarker {
                    if rec.pseudoType == pseudoBefore
                        || rec.pseudoType == pseudoAfter
                        || rec.pseudoType == pseudoMarker
                    {
                        hasBeforeAfterOrMarker = true
                    }
                }
                if propertyAllowlist == allowNone {
                    propertyAllowlist = rsDirectPseudoElementAllowlist(
                        rec,
                        storage: storage,
                        videoEnabled: videoEnabled,
                        hasCuePseudo: hasCuePseudo,
                        cuePseudoRaw: cuePseudoRaw
                    )
                }
            } else if rec.match == matchPseudoClass {
                if rec.pseudoType == WebCore.CSSSelectorPseudoClass.Host.rawValue {
                    hasHostInLastCompound = true
                }
                if !linkMatchDone {
                    switch rec.pseudoType {
                    case WebCore.CSSSelectorPseudoClass.Link.rawValue:
                        linkMatchType &= ~SelectorLinkMatchMask.matchVisited
                    case WebCore.CSSSelectorPseudoClass.Visited.rawValue:
                        linkMatchType &= ~SelectorLinkMatchMask.matchLink
                    case WebCore.CSSSelectorPseudoClass.Scope.rawValue:
                        if !activeScopes.isEmpty {
                            linkMatchType &= Self.scopeLinkMatchMask(activeScopes)
                        }
                    default:
                        break
                    }
                }
            }

            if let recSublist {
                if !canMatchPseudoElement && ruleDataCanMatchPseudoElement(recSublist, startIndex: 0) {
                    canMatchPseudoElement = true
                }
                if !hasHostPseudoClassRulesMatchingInShadowTree
                    && !hasHostMatchingInSublist
                    && rsSublistHasHostMatchingInShadowTree(recSublist)
                {
                    hasHostMatchingInSublist = true
                }
            }

            if propertyAllowlist == allowNone {
                if walkIndex == startIndex {
                    if let firstSublist {
                        let subAllow = rsSublistPropertyAllowlist(firstSublist)
                        if subAllow != allowNone {
                            propertyAllowlist = subAllow
                        }
                    }
                } else if firstSublist == nil, let recSublist {
                    let subAllow = rsSublistPropertyAllowlist(recSublist)
                    if subAllow != allowNone {
                        propertyAllowlist = subAllow
                    }
                }
            }

            if !isFirst {
                let rel = rec.relation
                if rel != relSubselector {
                    inRightmostCompound = false
                    hasOnlyOneCompound = false
                    hasHostInLastCompound = false
                    if !linkMatchDone {
                        if (rel != relDescendant && rel != relChild)
                            || linkMatchType != SelectorLinkMatchMask.matchAll
                        {
                            linkMatchDone = true
                        }
                    }
                }
            }

            walkIndex &+= 1
            if isFirst {
                break
            }
        }
        let nextComplexStart = walkIndex

        if !hasHostPseudoClassRulesMatchingInShadowTree
            && (hasHostMatchingInSublist || (!hasOnlyOneCompound && hasHostInLastCompound))
        {
            candidates.flags.hasHostMatchingInShadowTree = true
            hasHostPseudoClassRulesMatchingInShadowTree = true
        }

        let (h0, h1, h2, h3): (UInt32, UInt32, UInt32, UInt32) =
            (!isSingleRecord && !candidates.flags.disablesSelectorFiltering)
            ? hashBuckets.finalizeTuple()
            : (0, 0, 0, 0)

        let pseudoBoxGen: UInt8 = (hasGeneratedContentProperty && hasBeforeAfterOrMarker) ? 1 : 0
        let matchBasedOnHash = rsComputeMatchBasedOnRuleHash(firstRec, storage)

        if shouldCollectFeatures && !hasEmptyProperties {
            let ruleData = SwiftRuleData(
                storageSlot: storageSlot,
                selectorIndex: UInt16(truncatingIfNeeded: startIndex),
                selectorListIndex: UInt16(truncatingIfNeeded: selectorListIndex),
                position: position,
                specificity: specificity,
                matchBasedOnRuleHash: matchBasedOnHash,
                canMatchPseudoElement: canMatchPseudoElement,
                linkMatchType: linkMatchType,
                propertyAllowlistRawValue: propertyAllowlist,
                isStartingStyle: isStartingStyle,
                isEnabled: true,
                pseudoElementBoxGeneration: pseudoBoxGen,
                rightmostFlags: candidates.flags
            )
            features.collectFeatures(
                collectionContext: &collectionContext,
                ruleData: ruleData,
                storage: storage,
                records: records,
                selectorStorages: selectorStorages.span,
                scopeRules: scopePairs,
                hasEmptyStyleProperties: hasEmptyProperties
            )
        }

        var packedFlags: UInt8 = StoredSwiftRuleEntry.flagIsEnabled
        if canMatchPseudoElement {
            packedFlags |= StoredSwiftRuleEntry.flagCanMatchPseudo
        }
        if hasEmptyProperties {
            packedFlags |= StoredSwiftRuleEntry.flagHasEmptyProperties
        }
        if isStartingStyle == .Yes {
            packedFlags |= StoredSwiftRuleEntry.flagIsStartingStyle
        }
        if !hasDocumentSecurityOrigin {
            packedFlags |= StoredSwiftRuleEntry.flagSameSecurityOriginOnly
        }
        if pseudoBoxGen != 0 {
            packedFlags |= StoredSwiftRuleEntry.flagGeneratesPseudoBox
        }
        if firstRec.match != matchPseudoClass
            && (firstRec.flags & WebCore.CSSSelectorRecord.flagMatchLowerCase) == 0
        {
            packedFlags |= StoredSwiftRuleEntry.flagIsPureFastHash
        }

        let stored = StoredSwiftRuleEntry(
            styleRuleToken: styleRuleToken,
            storageSlot: storageSlot,
            selectorIndex: startIndex,
            selectorListIndex: selectorListIndex,
            position: position,
            specificity: specificity,
            hash0: h0,
            hash1: h1,
            hash2: h2,
            hash3: h3,
            layerId: layerId,
            containerQueryId: containerId,
            scopeRuleId: scopeId,
            matchBasedOnRuleHash: UInt8(matchBasedOnHash.rawValue),
            linkMatchType: UInt8(truncatingIfNeeded: linkMatchType),
            propertyAllowlist: propertyAllowlist,
            flags: packedFlags
        )

        dispatchRuleToBucket(
            stored: stored,
            candidates: candidates,
            rareUA: rareUA,
            storage: storage,
            startIndex: startIndex,
            styleRuleToken: styleRuleToken,
            hasCuePseudo: hasCuePseudo,
            hasEmptyProperties: hasEmptyProperties,
            hasGeneratedContentProperty: hasGeneratedContentProperty,
            hasDocumentSecurityOrigin: hasDocumentSecurityOrigin,
            pseudoBoxGen: pseudoBoxGen
        )
        return nextComplexStart
    }

    private mutating func dispatchRuleToBucket(
        stored: StoredSwiftRuleEntry,
        candidates: RightmostBucketCandidates,
        rareUA: borrowing RareUACandidate?,
        storage: borrowing WebCore.CSSSelectorListStorage,
        startIndex: UInt32,
        styleRuleToken: UInt32,
        hasCuePseudo: Bool,
        hasEmptyProperties: Bool,
        hasGeneratedContentProperty: Bool,
        hasDocumentSecurityOrigin: Bool,
        pseudoBoxGen: UInt8
    ) {
        let hasHighPriorityRare =
            (hasCuePseudo && candidates.hasCuePseudoElementSelector)
            || candidates.hasSlottedPseudoElementSelector || candidates.hasPartPseudoElementSelector
            || candidates.hasCustomPseudo || candidates.hasPickerPseudo || candidates.hasHostPseudoClassSelector
        if !hasHighPriorityRare {
            if candidates.flags.hasId {
                let id = candidates.idKey
                if id != 0 {
                    nonEmptyMask |= Self.maskId
                    let rIdx = appendPendingRule(stored)
                    _ = idRules.append(key: id, ruleIndex: rIdx, nodes: &bucketNodes)
                }
                return
            }
            if candidates.hasClassCandidate {
                let id = candidates.classKey
                if id != 0 {
                    nonEmptyMask |= Self.maskClass
                    let rIdx = appendPendingRule(stored)
                    _ = classRules.append(key: id, ruleIndex: rIdx, nodes: &bucketNodes, initialCapacity: 64)
                }
                return
            }
            if candidates.hasAttrCandidate {
                let localId = candidates.attrLocalKey
                let lowerId = candidates.attrLowerKey
                if localId != 0 { nonEmptyMask |= Self.maskAttrLocal }
                if lowerId != 0 { nonEmptyMask |= Self.maskAttrLower }
                if localId != 0 || lowerId != 0 {
                    let rIdx = appendPendingRule(stored)
                    if localId != 0 { _ = attrLocalRules.append(key: localId, ruleIndex: rIdx, nodes: &bucketNodes) }
                    if lowerId != 0 { _ = attrLowerRules.append(key: lowerId, ruleIndex: rIdx, nodes: &bucketNodes) }
                }
                return
            }
            let hasMidPriorityRare =
                candidates.hasLinkSelector || candidates.hasFocusSelector || candidates.hasFocusVisibleSelector
                || candidates.hasFullscreenPseudoClassSelector || candidates.hasNamedPseudo
                || candidates.hasRootElementSelector
            if !hasMidPriorityRare && candidates.flags.hasTag {
                let localId = candidates.tagLocalKey
                let lowerId = candidates.tagLowerKey
                if localId != 0 { nonEmptyMask |= Self.maskTagUpper }
                if lowerId != 0 { nonEmptyMask |= Self.maskTagLower }
                if localId != 0 || lowerId != 0 {
                    let rIdx = appendPendingRule(stored)
                    if localId != 0 {
                        _ = tagUppercaseLocalNameRules.append(key: localId, ruleIndex: rIdx, nodes: &bucketNodes)
                    }
                    if lowerId != 0 {
                        _ = tagLowercaseLocalNameRules.append(key: lowerId, ruleIndex: rIdx, nodes: &bucketNodes)
                    }
                }
                return
            }
        }
        dispatchRuleToRareBucket(
            stored: stored, candidates: candidates, rareUA: rareUA, storage: storage,
            startIndex: startIndex, styleRuleToken: styleRuleToken, hasCuePseudo: hasCuePseudo,
            hasEmptyProperties: hasEmptyProperties, hasGeneratedContentProperty: hasGeneratedContentProperty,
            hasDocumentSecurityOrigin: hasDocumentSecurityOrigin, pseudoBoxGen: pseudoBoxGen
        )
    }

    @inline(never)
    private mutating func dispatchRuleToRareBucket(
        stored initialStored: StoredSwiftRuleEntry,
        candidates: RightmostBucketCandidates,
        rareUA: borrowing RareUACandidate?,
        storage: borrowing WebCore.CSSSelectorListStorage,
        startIndex: UInt32,
        styleRuleToken: UInt32,
        hasCuePseudo: Bool,
        hasEmptyProperties: Bool,
        hasGeneratedContentProperty: Bool,
        hasDocumentSecurityOrigin: Bool,
        pseudoBoxGen: UInt8
    ) {
        var stored = initialStored

        if hasCuePseudo && candidates.hasCuePseudoElementSelector {
            Self.appendFixedRule(
                stored, maskBit: Self.maskCue, nonEmptyMask: &nonEmptyMask,
                pendingRules: &pendingRules, bucketNodes: &bucketNodes, to: &cuePseudoRules
            )
            return
        }

        if candidates.hasSlottedPseudoElementSelector {
            stored.hash0 = 0
            Self.appendFixedRule(
                stored, maskBit: Self.maskSlotted, nonEmptyMask: &nonEmptyMask,
                pendingRules: &pendingRules, bucketNodes: &bucketNodes, to: &slottedPseudoElementRules
            )
            return
        }

        if candidates.hasPartPseudoElementSelector {
            stored.hash0 = 0
            Self.appendFixedRule(
                stored, maskBit: Self.maskPart, nonEmptyMask: &nonEmptyMask,
                pendingRules: &pendingRules, bucketNodes: &bucketNodes, to: &partPseudoElementRules
            )
            return
        }

        if candidates.hasCustomPseudo || candidates.hasPickerPseudo {
            stored.hash0 = 0
            if let ua = copy rareUA {
                let prevKind = candidates.hasCustomPseudo ? ua.customPrevKind : ua.pickerPrevKind
                if prevKind == 1 {
                    Self.appendFixedRule(
                        stored, maskBit: Self.maskPart, nonEmptyMask: &nonEmptyMask,
                        pendingRules: &pendingRules, bucketNodes: &bucketNodes, to: &partPseudoElementRules
                    )
                    return
                }
                if prevKind == 2 {
                    Self.appendFixedRule(
                        stored, maskBit: Self.maskSlotted, nonEmptyMask: &nonEmptyMask,
                        pendingRules: &pendingRules, bucketNodes: &bucketNodes, to: &slottedPseudoElementRules
                    )
                    return
                }
                if candidates.hasPickerPseudo && !candidates.hasCustomPseudo {
                    if let argAtom = ua.pickerArgAtom {
                        let pickerPart = rsMakePickerUserAgentPartAtom(argAtom)
                        appendShadowPseudoBucket(pickerPart, entry: stored)
                    }
                    return
                }
                if candidates.hasCustomPseudo, let partValue = ua.customPartAtom {
                    appendShadowPseudoBucket(partValue, entry: stored)
                    if let bgStorage = ua.customCueBgStorage, bgStorage.recordCount() > 0 {
                        _ = WebCore.CSSSelectorList(bgStorage)
                        let clonedToken: UInt32
                        if nextCueRuleToken != 0 {
                            clonedToken = nextCueRuleToken
                            nextCueRuleToken &+= 1
                            pendingCueStorages.append(bgStorage)
                        } else {
                            clonedToken = styleRuleToken
                        }
                        let bgSlot = registerStorage(bgStorage)
                        let bgList = WebCore.CSSSelectorList(bgStorage)
                        let bgRecords: Span<WebCore.CSSSelectorRecord> = bgList.records()
                        _ = addComplexSelectorRule(
                            storage: bgStorage,
                            records: bgRecords,
                            storageSlot: bgSlot,
                            startIndex: 0,
                            selectorListIndex: 0,
                            styleRuleToken: clonedToken,
                            isStartingStyle: .No,
                            hasEmptyProperties: hasEmptyProperties,
                            hasGeneratedContentProperty: hasGeneratedContentProperty,
                            hasDocumentSecurityOrigin: hasDocumentSecurityOrigin,
                            layerId: 0,
                            containerId: 0,
                            scopeId: 0,
                            activeScopes: Span(),
                            scopePairs: Span(),
                            shouldCollectFeatures: false
                        )
                    }
                }
            }
            return
        }

        if candidates.hasHostPseudoClassSelector {
            Self.appendFixedRule(
                stored, maskBit: Self.maskHost, nonEmptyMask: &nonEmptyMask,
                pendingRules: &pendingRules, bucketNodes: &bucketNodes, to: &hostPseudoClassRules
            )
            return
        }

        if candidates.hasLinkSelector {
            Self.appendFixedRule(
                stored, maskBit: Self.maskLink, nonEmptyMask: &nonEmptyMask,
                pendingRules: &pendingRules, bucketNodes: &bucketNodes, to: &linkPseudoClassRules
            )
            return
        }

        if candidates.hasFocusSelector {
            Self.appendFixedRule(
                stored, maskBit: Self.maskFocus, nonEmptyMask: &nonEmptyMask,
                pendingRules: &pendingRules, bucketNodes: &bucketNodes, to: &focusPseudoClassRules
            )
            return
        }

        if candidates.hasFocusVisibleSelector {
            Self.appendFixedRule(
                stored, maskBit: Self.maskFocusVisible, nonEmptyMask: &nonEmptyMask,
                pendingRules: &pendingRules, bucketNodes: &bucketNodes, to: &focusVisiblePseudoClassRules
            )
            return
        }

        if candidates.hasFullscreenPseudoClassSelector {
            Self.appendFixedRule(
                stored, maskBit: Self.maskFullscreen, nonEmptyMask: &nonEmptyMask,
                pendingRules: &pendingRules, bucketNodes: &bucketNodes, to: &fullscreenPseudoClassRules
            )
            return
        }

        if candidates.hasNamedPseudo {
            let nameHash = candidates.namedPseudoHash
            if nameHash != 0 {
                nonEmptyMask |= Self.maskNamedPseudo
                let rIdx = appendPendingRule(stored)
                _ = namedPseudoElementRules.append(key: UInt64(nameHash), ruleIndex: rIdx, nodes: &bucketNodes)
            }
            return
        }

        if candidates.hasRootElementSelector {
            Self.appendFixedRule(
                stored, maskBit: Self.maskRoot, nonEmptyMask: &nonEmptyMask,
                pendingRules: &pendingRules, bucketNodes: &bucketNodes, to: &rootElementRules
            )
            return
        }

        if candidates.headingHighestLevel > 0 {
            let limit = Int(candidates.headingHighestLevel)
            tagUppercaseLocalNameRules.reserveBuckets(max(tagUppercaseLocalNameRules.bucketCount, limit))
            tagLowercaseLocalNameRules.reserveBuckets(max(tagLowercaseLocalNameRules.bucketCount, limit))
            let rIdx = appendPendingRule(stored)
            var level = 1
            while level <= limit {
                let tagAtom = rsHeadingTagAtom(level)
                let upperId = retainOwnedAtomForBucket(tagAtom, maskBit: Self.maskTagUpper)
                if upperId != 0 {
                    _ = tagUppercaseLocalNameRules.append(key: upperId, ruleIndex: rIdx, nodes: &bucketNodes)
                }
                let lowerId = retainOwnedAtomForBucket(tagAtom, maskBit: Self.maskTagLower)
                if lowerId != 0 {
                    _ = tagLowercaseLocalNameRules.append(key: lowerId, ruleIndex: rIdx, nodes: &bucketNodes)
                }
                level &+= 1
            }
            return
        }

        if candidates.otherPseudoTypeRaw != 0xFF {
            Self.appendFixedRule(
                stored, maskBit: Self.maskUniversalPseudo, nonEmptyMask: &nonEmptyMask,
                pendingRules: &pendingRules, bucketNodes: &bucketNodes, to: &universalPseudoElementRules
            )
            let bit = UInt64(1) << UInt64(candidates.otherPseudoTypeRaw)
            universalHTMLPseudoTypesMask |= bit
            if !candidates.otherPseudoIsHTML {
                universalPseudoTypesMask |= bit
            }
            if hasGeneratedContentProperty && pseudoBoxGen != 0 {
                universalHTMLPseudoGeneratesBox = true
                if !candidates.otherPseudoIsHTML {
                    universalPseudoGeneratesBox = true
                }
            }
            return
        }

        nonEmptyMask |= Self.maskUniversal
        let rIdx = appendPendingRule(stored)
        universalRules.append(ruleIndex: rIdx, nodes: &bucketNodes)
        if selectorCheckerIsCompoundAllowedToMatchFeaturelessShadowHost(storage, firstInCompound: startIndex) {
            nonEmptyMask |= Self.maskShadowHostUniversal
            shadowHostRulesInUniversalBucket.append(ruleIndex: rIdx, nodes: &bucketNodes)
        }
    }
}

private func frozenBucketTableConfig(entryCount: Int) -> (capacity: Int, shift: UInt32) {
    if entryCount == 0 {
        return (0, 63)
    }
    var cap = 4
    let needed = entryCount &* 2
    while cap < needed {
        cap &*= 2
    }
    return (cap, UInt32(64 &- cap.trailingZeroBitCount))
}

@inline(always)
private func writeFrozenEntryItem(
    _ item: StoredSwiftRuleEntry,
    at dstIdx: Int,
    layers: Span<UInt16>,
    hasContainerOrScope: Bool,
    hotSpan: inout MutableSpan<HotRuleEntry>,
    coldSpan: inout MutableSpan<ColdRuleMetadata>,
    containerScopeSpan: inout MutableSpan<ColdContainerScopeMeta>
) {
    let lid = Int(item.layerId)
    let layerPrio = (item.layerId != 0 && lid < layers.count) ? layers[lid] : UInt16.max
    let h1Val = item.hash0 == 0 ? item.styleRuleToken : item.hash1
    hotSpan[dstIdx] = HotRuleEntry(
        h0: item.hash0,
        h1: h1Val,
        h2: item.hash2,
        h3: item.hash3,
        position: item.position,
        packedHotFlags: HotRuleEntry.packHotFlags(
            flags: item.flags,
            matchBasedOnRuleHash: item.matchBasedOnRuleHash,
            layerPriority: layerPrio,
            hasContainerQuery: item.containerQueryId != 0,
            hasScopeRule: item.scopeRuleId != 0
        )
    )
    coldSpan[dstIdx] = ColdRuleMetadata(
        styleRuleToken: item.styleRuleToken,
        specificity: item.specificity,
        rawStorageSlot: UInt16(truncatingIfNeeded: item.storageSlot),
        rawSelectorIndex: UInt16(truncatingIfNeeded: item.selectorIndex),
        rawSelectorListIndex: UInt16(truncatingIfNeeded: item.selectorListIndex),
        allowlistAndLink: ColdRuleMetadata.packAllowlistAndLink(
            propertyAllowlist: item.propertyAllowlist,
            linkMatchType: item.linkMatchType
        )
    )
    if hasContainerOrScope {
        containerScopeSpan[dstIdx] = ColdContainerScopeMeta(
            containerQueryId: item.containerQueryId,
            scopeRuleId: item.scopeRuleId
        )
    }
}

private func buildFrozenFixedList(
    _ list: FixedRuleList,
    pendingRules: Span<StoredSwiftRuleEntry>,
    nodes: Span<RuleBuilderNode>,
    layers: Span<UInt16>,
    hasContainerOrScope: Bool,
    cursor: inout Int,
    hotSpan: inout MutableSpan<HotRuleEntry>,
    coldSpan: inout MutableSpan<ColdRuleMetadata>,
    containerScopeSpan: inout MutableSpan<ColdContainerScopeMeta>
) -> RuleBucketRange {
    let count = Int(list.count)
    if count == 0 {
        return RuleBucketRange(offset: 0, count: 0)
    }
    let startOffset = cursor
    cursor &+= count
    var writeIdx = cursor
    var cur = list.head
    while cur != RuleBuilderNode.none {
        let node = nodes[Int(cur)]
        writeIdx &-= 1
        writeFrozenEntryItem(
            pendingRules[Int(node.ruleIndex)],
            at: writeIdx,
            layers: layers,
            hasContainerOrScope: hasContainerOrScope,
            hotSpan: &hotSpan,
            coldSpan: &coldSpan,
            containerScopeSpan: &containerScopeSpan
        )
        cur = node.next
    }
    return RuleBucketRange(offset: UInt32(truncatingIfNeeded: startOffset), count: list.count)
}

private func buildFrozenIntoBucketSlice(
    _ builder: borrowing RuleBuilderTable,
    sliceOffset: Int,
    pendingRules: Span<StoredSwiftRuleEntry>,
    nodes: Span<RuleBuilderNode>,
    layers: Span<UInt16>,
    hasContainerOrScope: Bool,
    entryCursor: inout Int,
    bucketsSpan: inout MutableSpan<RuleBucketSlot>,
    hotSpan: inout MutableSpan<HotRuleEntry>,
    coldSpan: inout MutableSpan<ColdRuleMetadata>,
    containerScopeSpan: inout MutableSpan<ColdContainerScopeMeta>
) -> FrozenBucketSlice {
    if builder.bucketCount == 0 || builder.slots.isEmpty {
        return FrozenBucketSlice()
    }
    let slotsSpan = builder.slots.span
    let cap = slotsSpan.count
    var i = 0
    while i < cap {
        let s = slotsSpan[i]
        if s.key != 0 && s.count > 0 {
            let count = Int(s.count)
            let startOffset = entryCursor
            entryCursor &+= count
            var writeIdx = entryCursor
            var cur = s.head
            while cur != RuleBuilderNode.none {
                let node = nodes[Int(cur)]
                writeIdx &-= 1
                writeFrozenEntryItem(
                    pendingRules[Int(node.ruleIndex)],
                    at: writeIdx,
                    layers: layers,
                    hasContainerOrScope: hasContainerOrScope,
                    hotSpan: &hotSpan,
                    coldSpan: &coldSpan,
                    containerScopeSpan: &containerScopeSpan
                )
                cur = node.next
            }
            bucketsSpan[sliceOffset &+ i] = RuleBucketSlot(
                key: s.key,
                offset: UInt32(truncatingIfNeeded: startOffset),
                count: s.count
            )
        }
        i &+= 1
    }
    return FrozenBucketSlice(
        offset: UInt32(truncatingIfNeeded: sliceOffset),
        count: UInt32(truncatingIfNeeded: cap),
        shift: builder.shift
    )
}

private func buildFrozenShadowHashIntoBucketSlice(
    _ dict: [UInt32: [UInt64]],
    sliceOffset: Int,
    cap: Int,
    shift: UInt32,
    totalIds: Int,
    bucketsOut: inout ContiguousArray<RuleBucketSlot>
) -> (slice: FrozenBucketSlice, ids: ContiguousArray<UInt64>) {
    if cap == 0 || totalIds == 0 {
        return (FrozenBucketSlice(), [])
    }
    var ids = ContiguousArray<UInt64>()
    ids.reserveCapacity(totalIds)
    let mask = cap &- 1
    for (rawKey, list) in dict {
        if rawKey == 0 || list.isEmpty {
            continue
        }
        let key = UInt64(rawKey)
        let offset = UInt32(truncatingIfNeeded: ids.count)
        ids.append(contentsOf: list)
        var idx = Int(truncatingIfNeeded: (key &* 0x9E37_79B9_7F4A_7C15) >> shift)
        while bucketsOut[sliceOffset &+ idx].key != 0 {
            idx = (idx &+ 1) & mask
        }
        bucketsOut[sliceOffset &+ idx] = RuleBucketSlot(
            key: key,
            offset: offset,
            count: UInt32(truncatingIfNeeded: list.count)
        )
    }
    return (
        FrozenBucketSlice(
            offset: UInt32(truncatingIfNeeded: sliceOffset),
            count: UInt32(truncatingIfNeeded: cap),
            shift: shift
        ),
        ids
    )
}

private func buildFrozenScopeChains(
    _ scopeParents: ContiguousArray<UInt32>
) -> (ids: ContiguousArray<UInt32>, ranges: ContiguousArray<RuleBucketRange>) {
    let scopeCount = scopeParents.count
    if scopeCount == 0 {
        return ([], [])
    }
    var ranges = ContiguousArray<RuleBucketRange>()
    ranges.reserveCapacity(scopeCount + 1)
    ranges.append(RuleBucketRange(offset: 0, count: 0))

    var chainIds = ContiguousArray<UInt32>()
    chainIds.reserveCapacity(scopeCount * 2)
    var scratch = ContiguousArray<UInt32>()
    scratch.reserveCapacity(8)

    var scopeIdx = 0
    while scopeIdx < scopeCount {
        scratch.removeAll(keepingCapacity: true)
        var cur = UInt32(scopeIdx &+ 1)
        while cur > 0 && Int(cur &- 1) < scopeCount {
            scratch.append(cur)
            cur = scopeParents[Int(cur &- 1)]
        }
        let startOffset = UInt32(truncatingIfNeeded: chainIds.count)
        let chainLen = scratch.count
        chainIds.reserveCapacity(chainIds.count + chainLen)
        var rev = chainLen
        while rev > 0 {
            rev &-= 1
            chainIds.append(scratch[rev])
        }
        ranges.append(
            RuleBucketRange(
                offset: startOffset,
                count: UInt32(truncatingIfNeeded: chainLen)
            )
        )
        scopeIdx &+= 1
    }
    return (chainIds, ranges)
}

/// Immutable rule-set snapshot with flat open-addressed bucket tables and split hot/cold rule slabs.
final class FrozenRuleSet {
    static let maskId: UInt32 = SwiftRuleSetState.maskId
    static let maskClass: UInt32 = SwiftRuleSetState.maskClass
    static let maskAttrLower: UInt32 = SwiftRuleSetState.maskAttrLower
    static let maskAttrLocal: UInt32 = SwiftRuleSetState.maskAttrLocal
    static let maskTagLower: UInt32 = SwiftRuleSetState.maskTagLower
    static let maskTagUpper: UInt32 = SwiftRuleSetState.maskTagUpper
    static let maskShadowPseudo: UInt32 = SwiftRuleSetState.maskShadowPseudo
    static let maskNamedPseudo: UInt32 = SwiftRuleSetState.maskNamedPseudo
    static let maskLink: UInt32 = SwiftRuleSetState.maskLink
    static let maskFocus: UInt32 = SwiftRuleSetState.maskFocus
    static let maskFocusVisible: UInt32 = SwiftRuleSetState.maskFocusVisible
    static let maskFullscreen: UInt32 = SwiftRuleSetState.maskFullscreen
    static let maskRoot: UInt32 = SwiftRuleSetState.maskRoot
    static let maskHost: UInt32 = SwiftRuleSetState.maskHost
    static let maskShadowHostUniversal: UInt32 = SwiftRuleSetState.maskShadowHostUniversal
    static let maskSlotted: UInt32 = SwiftRuleSetState.maskSlotted
    static let maskPart: UInt32 = SwiftRuleSetState.maskPart
    static let maskCue: UInt32 = SwiftRuleSetState.maskCue
    static let maskUniversal: UInt32 = SwiftRuleSetState.maskUniversal
    static let maskUniversalPseudo: UInt32 = SwiftRuleSetState.maskUniversalPseudo
    static let maskAnyAttr: UInt32 = SwiftRuleSetState.maskAnyAttr
    static let maskAnyHost: UInt32 = SwiftRuleSetState.maskAnyHost

    let hotEntries: ContiguousArray<HotRuleEntry>
    let coldEntries: ContiguousArray<ColdRuleMetadata>
    let containerScopeEntries: ContiguousArray<ColdContainerScopeMeta>

    let allBuckets: ContiguousArray<RuleBucketSlot>
    let idSlice: FrozenBucketSlice
    let classSlice: FrozenBucketSlice
    let attrLowerSlice: FrozenBucketSlice
    let attrLocalSlice: FrozenBucketSlice
    let tagLowerSlice: FrozenBucketSlice
    let tagUpperSlice: FrozenBucketSlice
    let shadowPseudoSlice: FrozenBucketSlice
    let namedPseudoSlice: FrozenBucketSlice
    let shadowPseudoHashSlice: FrozenBucketSlice
    let shadowPseudoHashIds: ContiguousArray<UInt64>

    let linkRulesRange: RuleBucketRange
    let focusRulesRange: RuleBucketRange
    let focusVisibleRulesRange: RuleBucketRange
    let fullscreenRulesRange: RuleBucketRange
    let rootElementRulesRange: RuleBucketRange
    let hostRulesRange: RuleBucketRange
    let shadowHostUniversalRulesRange: RuleBucketRange
    let slottedRulesRange: RuleBucketRange
    let partRulesRange: RuleBucketRange
    let cueRulesRange: RuleBucketRange
    let universalRulesRange: RuleBucketRange
    let universalPseudoRulesRange: RuleBucketRange
    let pageRulesRange: RuleBucketRange

    let selectorStorages: ContiguousArray<WebCore.CSSSelectorListStorage>
    let selectorLists: ContiguousArray<WebCore.CSSSelectorList>
    let styleRuleTokenForPosition: ContiguousArray<UInt32>
    let retainedAtoms: ContiguousArray<WTF.AtomString>
    let containerQueries: [WTF.AtomString]
    let scopeRules: ContiguousArray<SwiftScopeRuleEntry>
    let scopeParents: ContiguousArray<UInt32>
    let scopeChainIds: ContiguousArray<UInt32>
    let scopeChainRanges: ContiguousArray<RuleBucketRange>
    let layers: ContiguousArray<UInt16>
    let layerParents: ContiguousArray<UInt32>

    let nonEmptyMask: UInt32
    let universalHTMLPseudoTypesMask: UInt64
    let universalPseudoTypesMask: UInt64
    let universalHTMLPseudoGeneratesBox: Bool
    let universalPseudoGeneratesBox: Bool
    let hasHostPseudoClassRulesMatchingInShadowTree: Bool
    let hasScopeRules: Bool
    let ruleCount: UInt32
    let pageCount: UInt32
    let containerCount: UInt32

    var hasAttributeRules: Bool {
        @inline(always)
        get { (nonEmptyMask & Self.maskAnyAttr) != 0 }
    }

    var hasUserAgentPartRules: Bool {
        @inline(always)
        get { (nonEmptyMask & Self.maskShadowPseudo) != 0 }
    }

    var hasRulesMatchingShadowHost: Bool {
        @inline(always)
        get { (nonEmptyMask & Self.maskAnyHost) != 0 }
    }

    var containerCustomPropertyAtoms: [WTF.AtomString] {
        @inline(always)
        get { containerQueries }
    }

    @inline(always)
    func layerPriority(for layerId: UInt32) -> UInt16 {
        let idx = Int(layerId)
        return (layerId != 0 && idx < layers.count) ? layers[idx] : UInt16.max
    }

    @inline(always)
    func scopeChainRange(for scopeId: UInt32) -> (offset: Int, count: Int) {
        let idx = Int(scopeId)
        guard idx > 0 && idx < scopeChainRanges.count else {
            return (0, 0)
        }
        let r = scopeChainRanges[idx]
        return (Int(r.offset), Int(r.count))
    }

    @inline(always)
    func lookupId(_ buckets: Span<RuleBucketSlot>, _ key: UInt64) -> (offset: Int, count: Int) {
        lookupRuleBucketSlice(buckets, idSlice, key: key)
    }

    @inline(always)
    func lookupId(_ key: UInt64) -> (offset: Int, count: Int) {
        lookupRuleBucketSlice(allBuckets.span, idSlice, key: key)
    }

    @inline(always)
    func lookupClass(_ buckets: Span<RuleBucketSlot>, _ key: UInt64) -> (offset: Int, count: Int) {
        lookupRuleBucketSlice(buckets, classSlice, key: key)
    }

    @inline(always)
    func lookupClass(_ key: UInt64) -> (offset: Int, count: Int) {
        lookupRuleBucketSlice(allBuckets.span, classSlice, key: key)
    }

    @inline(always)
    func lookupAttrLower(_ buckets: Span<RuleBucketSlot>, _ key: UInt64) -> (offset: Int, count: Int) {
        lookupRuleBucketSlice(buckets, attrLowerSlice, key: key)
    }

    @inline(always)
    func lookupAttrLower(_ key: UInt64) -> (offset: Int, count: Int) {
        lookupRuleBucketSlice(allBuckets.span, attrLowerSlice, key: key)
    }

    @inline(always)
    func lookupAttrLocal(_ buckets: Span<RuleBucketSlot>, _ key: UInt64) -> (offset: Int, count: Int) {
        lookupRuleBucketSlice(buckets, attrLocalSlice, key: key)
    }

    @inline(always)
    func lookupAttrLocal(_ key: UInt64) -> (offset: Int, count: Int) {
        lookupRuleBucketSlice(allBuckets.span, attrLocalSlice, key: key)
    }

    @inline(always)
    func lookupTagLower(_ buckets: Span<RuleBucketSlot>, _ key: UInt64) -> (offset: Int, count: Int) {
        lookupRuleBucketSlice(buckets, tagLowerSlice, key: key)
    }

    @inline(always)
    func lookupTagLower(_ key: UInt64) -> (offset: Int, count: Int) {
        lookupRuleBucketSlice(allBuckets.span, tagLowerSlice, key: key)
    }

    @inline(always)
    func lookupTagUpper(_ buckets: Span<RuleBucketSlot>, _ key: UInt64) -> (offset: Int, count: Int) {
        lookupRuleBucketSlice(buckets, tagUpperSlice, key: key)
    }

    @inline(always)
    func lookupTagUpper(_ key: UInt64) -> (offset: Int, count: Int) {
        lookupRuleBucketSlice(allBuckets.span, tagUpperSlice, key: key)
    }

    @inline(always)
    func lookupShadowPseudo(_ buckets: Span<RuleBucketSlot>, _ key: UInt64) -> (offset: Int, count: Int) {
        lookupRuleBucketSlice(buckets, shadowPseudoSlice, key: key)
    }

    @inline(always)
    func lookupShadowPseudo(_ key: UInt64) -> (offset: Int, count: Int) {
        lookupRuleBucketSlice(allBuckets.span, shadowPseudoSlice, key: key)
    }

    @inline(always)
    func lookupNamedPseudo(_ buckets: Span<RuleBucketSlot>, _ nameHash: UInt32) -> (offset: Int, count: Int) {
        lookupRuleBucketSlice(buckets, namedPseudoSlice, key: UInt64(nameHash))
    }

    @inline(always)
    func lookupNamedPseudo(_ nameHash: UInt32) -> (offset: Int, count: Int) {
        lookupRuleBucketSlice(allBuckets.span, namedPseudoSlice, key: UInt64(nameHash))
    }

    @inline(always)
    func lookupShadowPseudoHashIds(_ buckets: Span<RuleBucketSlot>, _ nameHash: UInt32) -> (offset: Int, count: Int) {
        lookupRuleBucketSlice(buckets, shadowPseudoHashSlice, key: UInt64(nameHash))
    }

    @inline(always)
    func lookupShadowPseudoHashIds(_ nameHash: UInt32) -> (offset: Int, count: Int) {
        lookupRuleBucketSlice(allBuckets.span, shadowPseudoHashSlice, key: UInt64(nameHash))
    }

    @inline(always)
    func findStyleRuleToken(position: UInt32) -> UInt32? {
        let idx = Int(position)
        return idx < styleRuleTokenForPosition.count ? styleRuleTokenForPosition[idx] : nil
    }

    fileprivate init(from state: inout SwiftRuleSetState) {
        if state.nextLayerId > 1 && state.layerPriorities.isEmpty {
            state.finalizeCascadeLayers()
        }

        let denseLayers: ContiguousArray<UInt16>
        let denseLayerParents: ContiguousArray<UInt32>
        if state.nextLayerId > 1 {
            let layerCap = Int(state.nextLayerId)
            var prios = ContiguousArray<UInt16>(repeating: UInt16.max, count: layerCap)
            for (lid, prio) in state.layerPriorities {
                let idx = Int(lid)
                if idx < layerCap {
                    prios[idx] = prio
                }
            }
            var parents = ContiguousArray<UInt32>(repeating: 0, count: layerCap)
            for (lid, pid) in state.layerParents {
                let idx = Int(lid)
                if idx < layerCap {
                    parents[idx] = pid
                }
            }
            denseLayers = prios
            denseLayerParents = parents
        } else {
            denseLayers = []
            denseLayerParents = []
        }

        let totalEntries =
            Int(state.linkPseudoClassRules.count)
            + Int(state.focusPseudoClassRules.count)
            + Int(state.focusVisiblePseudoClassRules.count)
            + Int(state.fullscreenPseudoClassRules.count)
            + Int(state.rootElementRules.count)
            + Int(state.hostPseudoClassRules.count)
            + Int(state.shadowHostRulesInUniversalBucket.count)
            + Int(state.slottedPseudoElementRules.count)
            + Int(state.partPseudoElementRules.count)
            + Int(state.cuePseudoRules.count)
            + Int(state.universalRules.count)
            + Int(state.universalPseudoElementRules.count)
            + state.idRules.totalEntries
            + state.classRules.totalEntries
            + state.attrLowerRules.totalEntries
            + state.attrLocalRules.totalEntries
            + state.tagLowercaseLocalNameRules.totalEntries
            + state.tagUppercaseLocalNameRules.totalEntries
            + state.shadowPseudoElementRules.totalEntries
            + state.namedPseudoElementRules.totalEntries

        let hasContainerOrScope = state.containerCount > 0 || !state.scopeRules.isEmpty
        var hot: ContiguousArray<HotRuleEntry> =
            totalEntries > 0
            ? ContiguousArray<HotRuleEntry>(
                repeating: HotRuleEntry(h0: 0, h1: 0, h2: 0, h3: 0, position: 0, packedHotFlags: 0),
                count: totalEntries
            )
            : []
        var cold: ContiguousArray<ColdRuleMetadata> =
            totalEntries > 0
            ? ContiguousArray<ColdRuleMetadata>(
                repeating: ColdRuleMetadata(
                    styleRuleToken: 0,
                    specificity: 0,
                    rawStorageSlot: 0,
                    rawSelectorIndex: 0,
                    rawSelectorListIndex: 0,
                    allowlistAndLink: 0
                ),
                count: totalEntries
            )
            : []
        var containerScope: ContiguousArray<ColdContainerScopeMeta> =
            (totalEntries > 0 && hasContainerOrScope)
            ? ContiguousArray<ColdContainerScopeMeta>(
                repeating: ColdContainerScopeMeta(containerQueryId: 0, scopeRuleId: 0),
                count: totalEntries
            )
            : []

        let idCap = state.idRules.totalEntries > 0 ? state.idRules.slots.count : 0
        let classCap = state.classRules.totalEntries > 0 ? state.classRules.slots.count : 0
        let attrLowerCap = state.attrLowerRules.totalEntries > 0 ? state.attrLowerRules.slots.count : 0
        let attrLocalCap = state.attrLocalRules.totalEntries > 0 ? state.attrLocalRules.slots.count : 0
        let tagLowerCap = state.tagLowercaseLocalNameRules.totalEntries > 0 ? state.tagLowercaseLocalNameRules.slots.count : 0
        let tagUpperCap = state.tagUppercaseLocalNameRules.totalEntries > 0 ? state.tagUppercaseLocalNameRules.slots.count : 0
        let shadowPseudoCap = state.shadowPseudoElementRules.totalEntries > 0 ? state.shadowPseudoElementRules.slots.count : 0
        let namedPseudoCap = state.namedPseudoElementRules.totalEntries > 0 ? state.namedPseudoElementRules.slots.count : 0

        var shadowHashCap = 0
        var shadowHashShift: UInt32 = 63
        var shadowHashTotalIds = 0
        if !state.shadowPseudoHashToIds.isEmpty {
            var nonEmptyCount = 0
            for (rawKey, list) in state.shadowPseudoHashToIds where rawKey != 0 && !list.isEmpty {
                nonEmptyCount &+= 1
                shadowHashTotalIds &+= list.count
            }
            if nonEmptyCount > 0 {
                (shadowHashCap, shadowHashShift) = frozenBucketTableConfig(entryCount: nonEmptyCount)
            }
        }

        let totalBucketSlots =
            idCap + classCap + attrLowerCap + attrLocalCap + tagLowerCap + tagUpperCap + shadowPseudoCap + namedPseudoCap + shadowHashCap
        var bucketsOut: ContiguousArray<RuleBucketSlot> =
            totalBucketSlots > 0
            ? ContiguousArray<RuleBucketSlot>(repeating: RuleBucketSlot(key: 0, offset: 0, count: 0), count: totalBucketSlots)
            : []
        var bucketCursor = 0
        var entryCursor = 0

        let builtIdSlice: FrozenBucketSlice
        let builtClassSlice: FrozenBucketSlice
        let builtAttrLowerSlice: FrozenBucketSlice
        let builtAttrLocalSlice: FrozenBucketSlice
        let builtTagLowerSlice: FrozenBucketSlice
        let builtTagUpperSlice: FrozenBucketSlice
        let builtShadowPseudoSlice: FrozenBucketSlice
        let builtNamedPseudoSlice: FrozenBucketSlice
        let builtLink: RuleBucketRange
        let builtFocus: RuleBucketRange
        let builtFocusVis: RuleBucketRange
        let builtFullscreen: RuleBucketRange
        let builtRoot: RuleBucketRange
        let builtHost: RuleBucketRange
        let builtShadowHostUniv: RuleBucketRange
        let builtSlotted: RuleBucketRange
        let builtPart: RuleBucketRange
        let builtCue: RuleBucketRange
        let builtUniversal: RuleBucketRange
        let builtUniversalPseudo: RuleBucketRange
        do {
            let pendingSpan = state.pendingRules.span
            let nodesSpan = state.bucketNodes.span
            let layersLocal = denseLayers
            let denseLayersSpan = layersLocal.span
            var bucketsSpan = bucketsOut.mutableSpan
            var hotSpan = hot.mutableSpan
            var coldSpan = cold.mutableSpan
            var containerScopeSpan = containerScope.mutableSpan

            builtIdSlice = buildFrozenIntoBucketSlice(
                state.idRules, sliceOffset: bucketCursor, pendingRules: pendingSpan, nodes: nodesSpan,
                layers: denseLayersSpan, hasContainerOrScope: hasContainerOrScope, entryCursor: &entryCursor,
                bucketsSpan: &bucketsSpan, hotSpan: &hotSpan, coldSpan: &coldSpan, containerScopeSpan: &containerScopeSpan
            )
            bucketCursor &+= idCap
            builtClassSlice = buildFrozenIntoBucketSlice(
                state.classRules, sliceOffset: bucketCursor, pendingRules: pendingSpan, nodes: nodesSpan,
                layers: denseLayersSpan, hasContainerOrScope: hasContainerOrScope, entryCursor: &entryCursor,
                bucketsSpan: &bucketsSpan, hotSpan: &hotSpan, coldSpan: &coldSpan, containerScopeSpan: &containerScopeSpan
            )
            bucketCursor &+= classCap
            builtAttrLowerSlice = buildFrozenIntoBucketSlice(
                state.attrLowerRules, sliceOffset: bucketCursor, pendingRules: pendingSpan, nodes: nodesSpan,
                layers: denseLayersSpan, hasContainerOrScope: hasContainerOrScope, entryCursor: &entryCursor,
                bucketsSpan: &bucketsSpan, hotSpan: &hotSpan, coldSpan: &coldSpan, containerScopeSpan: &containerScopeSpan
            )
            bucketCursor &+= attrLowerCap
            builtAttrLocalSlice = buildFrozenIntoBucketSlice(
                state.attrLocalRules, sliceOffset: bucketCursor, pendingRules: pendingSpan, nodes: nodesSpan,
                layers: denseLayersSpan, hasContainerOrScope: hasContainerOrScope, entryCursor: &entryCursor,
                bucketsSpan: &bucketsSpan, hotSpan: &hotSpan, coldSpan: &coldSpan, containerScopeSpan: &containerScopeSpan
            )
            bucketCursor &+= attrLocalCap
            builtTagLowerSlice = buildFrozenIntoBucketSlice(
                state.tagLowercaseLocalNameRules, sliceOffset: bucketCursor, pendingRules: pendingSpan, nodes: nodesSpan,
                layers: denseLayersSpan, hasContainerOrScope: hasContainerOrScope, entryCursor: &entryCursor,
                bucketsSpan: &bucketsSpan, hotSpan: &hotSpan, coldSpan: &coldSpan, containerScopeSpan: &containerScopeSpan
            )
            bucketCursor &+= tagLowerCap
            builtTagUpperSlice = buildFrozenIntoBucketSlice(
                state.tagUppercaseLocalNameRules, sliceOffset: bucketCursor, pendingRules: pendingSpan, nodes: nodesSpan,
                layers: denseLayersSpan, hasContainerOrScope: hasContainerOrScope, entryCursor: &entryCursor,
                bucketsSpan: &bucketsSpan, hotSpan: &hotSpan, coldSpan: &coldSpan, containerScopeSpan: &containerScopeSpan
            )
            bucketCursor &+= tagUpperCap
            builtShadowPseudoSlice = buildFrozenIntoBucketSlice(
                state.shadowPseudoElementRules, sliceOffset: bucketCursor, pendingRules: pendingSpan, nodes: nodesSpan,
                layers: denseLayersSpan, hasContainerOrScope: hasContainerOrScope, entryCursor: &entryCursor,
                bucketsSpan: &bucketsSpan, hotSpan: &hotSpan, coldSpan: &coldSpan, containerScopeSpan: &containerScopeSpan
            )
            bucketCursor &+= shadowPseudoCap
            builtNamedPseudoSlice = buildFrozenIntoBucketSlice(
                state.namedPseudoElementRules, sliceOffset: bucketCursor, pendingRules: pendingSpan, nodes: nodesSpan,
                layers: denseLayersSpan, hasContainerOrScope: hasContainerOrScope, entryCursor: &entryCursor,
                bucketsSpan: &bucketsSpan, hotSpan: &hotSpan, coldSpan: &coldSpan, containerScopeSpan: &containerScopeSpan
            )
            bucketCursor &+= namedPseudoCap

            builtLink = buildFrozenFixedList(
                state.linkPseudoClassRules, pendingRules: pendingSpan, nodes: nodesSpan,
                layers: denseLayersSpan, hasContainerOrScope: hasContainerOrScope, cursor: &entryCursor,
                hotSpan: &hotSpan, coldSpan: &coldSpan, containerScopeSpan: &containerScopeSpan
            )
            builtFocus = buildFrozenFixedList(
                state.focusPseudoClassRules, pendingRules: pendingSpan, nodes: nodesSpan,
                layers: denseLayersSpan, hasContainerOrScope: hasContainerOrScope, cursor: &entryCursor,
                hotSpan: &hotSpan, coldSpan: &coldSpan, containerScopeSpan: &containerScopeSpan
            )
            builtFocusVis = buildFrozenFixedList(
                state.focusVisiblePseudoClassRules, pendingRules: pendingSpan, nodes: nodesSpan,
                layers: denseLayersSpan, hasContainerOrScope: hasContainerOrScope, cursor: &entryCursor,
                hotSpan: &hotSpan, coldSpan: &coldSpan, containerScopeSpan: &containerScopeSpan
            )
            builtFullscreen = buildFrozenFixedList(
                state.fullscreenPseudoClassRules, pendingRules: pendingSpan, nodes: nodesSpan,
                layers: denseLayersSpan, hasContainerOrScope: hasContainerOrScope, cursor: &entryCursor,
                hotSpan: &hotSpan, coldSpan: &coldSpan, containerScopeSpan: &containerScopeSpan
            )
            builtRoot = buildFrozenFixedList(
                state.rootElementRules, pendingRules: pendingSpan, nodes: nodesSpan,
                layers: denseLayersSpan, hasContainerOrScope: hasContainerOrScope, cursor: &entryCursor,
                hotSpan: &hotSpan, coldSpan: &coldSpan, containerScopeSpan: &containerScopeSpan
            )
            builtHost = buildFrozenFixedList(
                state.hostPseudoClassRules, pendingRules: pendingSpan, nodes: nodesSpan,
                layers: denseLayersSpan, hasContainerOrScope: hasContainerOrScope, cursor: &entryCursor,
                hotSpan: &hotSpan, coldSpan: &coldSpan, containerScopeSpan: &containerScopeSpan
            )
            builtShadowHostUniv = buildFrozenFixedList(
                state.shadowHostRulesInUniversalBucket, pendingRules: pendingSpan, nodes: nodesSpan,
                layers: denseLayersSpan, hasContainerOrScope: hasContainerOrScope, cursor: &entryCursor,
                hotSpan: &hotSpan, coldSpan: &coldSpan, containerScopeSpan: &containerScopeSpan
            )
            builtSlotted = buildFrozenFixedList(
                state.slottedPseudoElementRules, pendingRules: pendingSpan, nodes: nodesSpan,
                layers: denseLayersSpan, hasContainerOrScope: hasContainerOrScope, cursor: &entryCursor,
                hotSpan: &hotSpan, coldSpan: &coldSpan, containerScopeSpan: &containerScopeSpan
            )
            builtPart = buildFrozenFixedList(
                state.partPseudoElementRules, pendingRules: pendingSpan, nodes: nodesSpan,
                layers: denseLayersSpan, hasContainerOrScope: hasContainerOrScope, cursor: &entryCursor,
                hotSpan: &hotSpan, coldSpan: &coldSpan, containerScopeSpan: &containerScopeSpan
            )
            builtCue = buildFrozenFixedList(
                state.cuePseudoRules, pendingRules: pendingSpan, nodes: nodesSpan,
                layers: denseLayersSpan, hasContainerOrScope: hasContainerOrScope, cursor: &entryCursor,
                hotSpan: &hotSpan, coldSpan: &coldSpan, containerScopeSpan: &containerScopeSpan
            )
            builtUniversal = buildFrozenFixedList(
                state.universalRules, pendingRules: pendingSpan, nodes: nodesSpan,
                layers: denseLayersSpan, hasContainerOrScope: hasContainerOrScope, cursor: &entryCursor,
                hotSpan: &hotSpan, coldSpan: &coldSpan, containerScopeSpan: &containerScopeSpan
            )
            builtUniversalPseudo = buildFrozenFixedList(
                state.universalPseudoElementRules, pendingRules: pendingSpan, nodes: nodesSpan,
                layers: denseLayersSpan, hasContainerOrScope: hasContainerOrScope, cursor: &entryCursor,
                hotSpan: &hotSpan, coldSpan: &coldSpan, containerScopeSpan: &containerScopeSpan
            )
        }
        let (builtShadowHashSlice, builtShadowHashIds) = buildFrozenShadowHashIntoBucketSlice(
            state.shadowPseudoHashToIds, sliceOffset: bucketCursor, cap: shadowHashCap,
            shift: shadowHashShift, totalIds: shadowHashTotalIds, bucketsOut: &bucketsOut
        )

        var builtScopeParents = ContiguousArray<UInt32>()
        if !state.scopeRules.isEmpty {
            builtScopeParents.reserveCapacity(state.scopeRules.count)
            var sIdx = 0
            while sIdx < state.scopeRules.count {
                builtScopeParents.append(state.scopeRules[sIdx].parent)
                sIdx &+= 1
            }
        }
        let (builtScopeChainIds, builtScopeChainRanges) = buildFrozenScopeChains(builtScopeParents)
        let builtPageCount = UInt32(truncatingIfNeeded: state.pageRuleStorages.count)

        self.hotEntries = hot
        self.coldEntries = cold
        self.containerScopeEntries = containerScope
        self.allBuckets = bucketsOut
        self.idSlice = builtIdSlice
        self.classSlice = builtClassSlice
        self.attrLowerSlice = builtAttrLowerSlice
        self.attrLocalSlice = builtAttrLocalSlice
        self.tagLowerSlice = builtTagLowerSlice
        self.tagUpperSlice = builtTagUpperSlice
        self.shadowPseudoSlice = builtShadowPseudoSlice
        self.namedPseudoSlice = builtNamedPseudoSlice
        self.shadowPseudoHashSlice = builtShadowHashSlice
        self.shadowPseudoHashIds = builtShadowHashIds

        self.linkRulesRange = builtLink
        self.focusRulesRange = builtFocus
        self.focusVisibleRulesRange = builtFocusVis
        self.fullscreenRulesRange = builtFullscreen
        self.rootElementRulesRange = builtRoot
        self.hostRulesRange = builtHost
        self.shadowHostUniversalRulesRange = builtShadowHostUniv
        self.slottedRulesRange = builtSlotted
        self.partRulesRange = builtPart
        self.cueRulesRange = builtCue
        self.universalRulesRange = builtUniversal
        self.universalPseudoRulesRange = builtUniversalPseudo
        self.pageRulesRange = RuleBucketRange(offset: 0, count: builtPageCount)

        var builtLists = ContiguousArray<WebCore.CSSSelectorList>()
        builtLists.reserveCapacity(state.selectorStorages.count)
        let storagesSpan = state.selectorStorages.span
        var si = 0
        while si < storagesSpan.count {
            builtLists.append(WebCore.CSSSelectorList(storagesSpan[si]))
            si &+= 1
        }
        self.selectorStorages = state.selectorStorages
        self.selectorLists = builtLists
        self.styleRuleTokenForPosition = state.styleRuleTokenForPosition
        self.retainedAtoms = state.retainedAtoms
        self.containerQueries = state.containerCustomPropertyAtoms
        self.scopeRules = state.scopeRules
        self.scopeParents = builtScopeParents
        self.scopeChainIds = builtScopeChainIds
        self.scopeChainRanges = builtScopeChainRanges
        self.layers = denseLayers
        self.layerParents = denseLayerParents

        self.nonEmptyMask = state.nonEmptyMask
        self.universalHTMLPseudoTypesMask = state.universalHTMLPseudoTypesMask
        self.universalPseudoTypesMask = state.universalPseudoTypesMask
        self.universalHTMLPseudoGeneratesBox = state.universalHTMLPseudoGeneratesBox
        self.universalPseudoGeneratesBox = state.universalPseudoGeneratesBox
        self.hasHostPseudoClassRulesMatchingInShadowTree = state.hasHostPseudoClassRulesMatchingInShadowTree
        self.hasScopeRules = !state.scopeRules.isEmpty
        self.ruleCount = state.ruleCount
        self.pageCount = builtPageCount
        self.containerCount = state.containerCount
    }
}

/// Pure-Swift bitmask for `WebCore::Style::HasArgumentProperty` (`StyleScopeRuleSets.h:50-61`).
struct SwiftHasArgumentProperty: OptionSet, Hashable {
    let rawValue: UInt8

    static let orderSensitive = SwiftHasArgumentProperty(rawValue: 1 << 0)
    static let structuralSibling = SwiftHasArgumentProperty(rawValue: 1 << 1)
}

private struct HasArgumentSiblingScanInfo {
    var hasSiblingCombinator: Bool = false
    var hasPositionalPseudo: Bool = false
    var hasNonLogicalPseudo: Bool = false

    func properties() -> SwiftHasArgumentProperty {
        var result: SwiftHasArgumentProperty = []
        if hasSiblingCombinator || hasPositionalPseudo {
            result.insert(.orderSensitive)
        }
        if hasSiblingCombinator && !hasNonLogicalPseudo {
            result.insert(.structuralSibling)
        }
        return result
    }
}

private func rsScanHasArgument(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    startIndex: UInt32,
    info: inout HasArgumentSiblingScanInfo
) {
    let count = storage.recordCount()
    guard startIndex < count else { return }
    let list = WebCore.CSSSelectorList(storage)
    let records: Span<WebCore.CSSSelectorRecord> = list.records()

    let relDirectAdjacent = WebCore.CSSSelector.Relation.DirectAdjacent.rawValue
    let relIndirectAdjacent = WebCore.CSSSelector.Relation.IndirectAdjacent.rawValue
    let matchPseudoClass = WebCore.CSSSelector.Match.PseudoClass.rawValue

    var curOpt: UInt32? = startIndex
    while let curIdx = curOpt {
        let record = records[Int(curIdx)]
        if record.relation == relDirectAdjacent || record.relation == relIndirectAdjacent {
            info.hasSiblingCombinator = true
        }
        if record.match == matchPseudoClass && !selectorPseudoClassIsLogicalCombination(record.pseudoType) {
            info.hasNonLogicalPseudo = true
            if selectorPseudoClassIsRelativeToSiblings(record.pseudoType) {
                info.hasPositionalPseudo = true
            }
        }
        if let sublist = selectorRecordSublist(storage, record), sublist.recordCount() > 0 {
            let subList = WebCore.CSSSelectorList(sublist)
            let subRecords: Span<WebCore.CSSSelectorRecord> = subList.records()
            let subCount = UInt32(truncatingIfNeeded: subRecords.count)
            var subStart: UInt32 = 0
            while subStart < subCount {
                rsScanHasArgument(sublist, startIndex: subStart, info: &info)
                subStart = rsNextComplexStartIndex(subRecords, subStart)
            }
        }
        curOpt = rsPrecedingInComplexIndex(records, curIdx)
    }
}

/// Classifies `:has()` argument properties (`OrderSensitive`, `StructuralSibling`) matching `StyleScopeRuleSets.cpp:323-366`.
func ruleSetComputeHasArgumentProperties(_ argument: SwiftSelectorRef?) -> SwiftHasArgumentProperty {
    guard let argument else {
        return []
    }
    var info = HasArgumentSiblingScanInfo()
    rsScanHasArgument(argument.storage, startIndex: argument.index, info: &info)
    return info.properties()
}

private func rsHasScopeSelectorsEqual(
    _ lhs: SwiftHasScopeSelector?,
    _ rhs: SwiftHasScopeSelector?
) -> Bool {
    guard let lhs, let rhs else {
        return (lhs == nil) && (rhs == nil)
    }
    if lhs.isUniversalWeakScope != rhs.isUniversalWeakScope
        || lhs.compoundPeers.count != rhs.compoundPeers.count
    {
        return false
    }
    for i in lhs.compoundPeers.indices {
        let lPeer = lhs.compoundPeers[i]
        let rPeer = rhs.compoundPeers[i]
        if !selectorSimpleEqual(
            lPeer.storage,
            lPeer.storage.recordAt(lPeer.index),
            rPeer.storage,
            rPeer.storage.recordAt(rPeer.index)
        ) {
            return false
        }
    }
    if let lLeft = lhs.leftStart {
        guard let rLeft = rhs.leftStart else {
            return false
        }
        if lhs.compoundRelation != rhs.compoundRelation {
            return false
        }
        return selectorComplexEqual(
            lLeft.storage,
            lLeft.index,
            rLeft.storage,
            rLeft.index,
            ignoreNonElementBackedPseudoElements: false
        )
    }
    return rhs.leftStart == nil
}

private func rsHashHasScopeSelector(
    _ scope: SwiftHasScopeSelector?,
    into hasher: inout Swift.Hasher
) {
    guard let scope else {
        hasher.combine(UInt8(0))
        return
    }
    hasher.combine(UInt8(1))
    hasher.combine(scope.isUniversalWeakScope)
    hasher.combine(scope.compoundPeers.count)
    for peer in scope.compoundPeers {
        selectorSimpleHash(peer.storage, peer.storage.recordAt(peer.index), into: &hasher)
    }
    if let left = scope.leftStart {
        hasher.combine(UInt8(1))
        hasher.combine(scope.compoundRelation)
        selectorComplexHash(
            left.storage,
            left.index,
            ignoreNonElementBackedPseudoElements: false,
            into: &hasher
        )
    } else {
        hasher.combine(UInt8(0))
    }
}

/// Pure-Swift representation of `WebCore::Style::InvalidationRuleSet` (`StyleScopeRuleSets.h:63-80`).
struct SwiftInvalidationRuleSet {
    var ruleSet: SwiftRuleSetObject
    var invalidationSelector: SwiftSelectorRef?
    var matchElement: SwiftMatchElement
    var isNegation: WebCore.Style.IsNegation
    var hasArgumentProperties: SwiftHasArgumentProperty
    var scopeSelector: SwiftHasScopeSelector?
}

struct InvalidationRuleSetGroupingKey: Hashable {
    var matchElement: SwiftMatchElement
    var isNegation: WebCore.Style.IsNegation
    var invalidationSelector: SwiftSelectorRef?
    var scopeSelector: SwiftHasScopeSelector?

    func hash(into hasher: inout Swift.Hasher) {
        hasher.combine(matchElement)
        hasher.combine(isNegation == .Yes)
        if let inv = invalidationSelector {
            hasher.combine(UInt8(1))
            selectorComplexHash(
                inv.storage,
                inv.index,
                ignoreNonElementBackedPseudoElements: false,
                into: &hasher
            )
        } else {
            hasher.combine(UInt8(0))
        }
        rsHashHasScopeSelector(scopeSelector, into: &hasher)
    }

    static func == (lhs: InvalidationRuleSetGroupingKey, rhs: InvalidationRuleSetGroupingKey) -> Bool {
        guard lhs.matchElement == rhs.matchElement,
            (lhs.isNegation == .Yes) == (rhs.isNegation == .Yes)
        else {
            return false
        }
        let invEqual: Bool
        if let lInv = lhs.invalidationSelector {
            if let rInv = rhs.invalidationSelector {
                invEqual = selectorComplexEqual(
                    lInv.storage,
                    lInv.index,
                    rInv.storage,
                    rInv.index,
                    ignoreNonElementBackedPseudoElements: false
                )
            } else {
                invEqual = false
            }
        } else {
            invEqual = (rhs.invalidationSelector == nil)
        }
        guard invEqual else { return false }
        return rsHasScopeSelectorsEqual(lhs.scopeSelector, rhs.scopeSelector)
    }
}

/// Builds deduplicated `SwiftInvalidationRuleSet`s from `SwiftRuleFeature` entries (`StyleScopeRuleSets.cpp:368-433`).
func swiftBuildInvalidationRuleSets(
    from features: [SwiftRuleFeature]
) -> [SwiftInvalidationRuleSet] {
    guard !features.isEmpty else {
        return []
    }

    var groupIndexByKey: [InvalidationRuleSetGroupingKey: Int] = [:]
    var orderedKeys: [InvalidationRuleSetGroupingKey] = []
    var orderedRuleSets: [SwiftRuleSetObject] = []
    orderedKeys.reserveCapacity(features.count)
    orderedRuleSets.reserveCapacity(features.count)

    for feature in features {
        let key = InvalidationRuleSetGroupingKey(
            matchElement: feature.matchElement,
            isNegation: feature.isNegation,
            invalidationSelector: feature.invalidationSelector,
            scopeSelector: feature.scopeSelector
        )
        let groupIndex: Int
        if let existing = groupIndexByKey[key] {
            groupIndex = existing
        } else {
            groupIndex = orderedRuleSets.count
            groupIndexByKey[key] = groupIndex
            orderedKeys.append(key)
            orderedRuleSets.append(SwiftRuleSetObject())
        }

        orderedRuleSets[groupIndex]
            .addInvalidationRule(
                styleRuleToken: feature.rulePosition,
                storage: feature.selectorStorage,
                selectorIndex: UInt32(feature.selectorIndex),
                selectorListIndex: UInt32(feature.selectorListIndex),
                hasDocumentSecurityOrigin: true,
                hasEmptyProperties: false,
                hasGeneratedContentProperty: false
            )
    }

    var results: [SwiftInvalidationRuleSet] = []
    results.reserveCapacity(orderedRuleSets.count)
    for i in orderedRuleSets.indices {
        let key = orderedKeys[i]
        let rsObj = orderedRuleSets[i]
        results.append(
            SwiftInvalidationRuleSet(
                ruleSet: rsObj,
                invalidationSelector: key.invalidationSelector,
                matchElement: key.matchElement,
                isNegation: key.isNegation,
                hasArgumentProperties: ruleSetComputeHasArgumentProperties(key.invalidationSelector),
                scopeSelector: key.scopeSelector
            )
        )
    }
    return results
}

/// Pure-Swift representation of `WebCore::Style::SelectorsForStyleAttribute` (`StyleScopeRuleSets.h:82`).
enum SwiftSelectorsForStyleAttribute: UInt8 {
    case none = 0
    case subjectPositionOnly = 1
    case nonSubjectPosition = 2
}

private let liveSwiftRuleSetCount = Atomic<Int>(0)

private func cloneCueBackgroundSelectorStorage(
    _ sourceStorage: borrowing WebCore.CSSSelectorListStorage,
    customIndex: UInt32
) -> WebCore.CSSSelectorListStorage {
    let sourceList = WebCore.CSSSelectorList(sourceStorage)
    let sourceRecords: Span<WebCore.CSSSelectorRecord> = sourceList.records()
    var count = 1
    var countOpt = rsPrecedingInComplexIndex(sourceRecords, customIndex)
    while let cur = countOpt {
        count &+= 1
        countOpt = rsPrecedingInComplexIndex(sourceRecords, cur)
    }

    let dest = WebCore.CSSSelectorListStorage.createWithCapacities(count, 0, 0).get()
    let customRec = sourceRecords[Int(customIndex)]
    let firstPrecedingOpt = rsPrecedingInComplexIndex(sourceRecords, customIndex)

    let relSubselector = WebCore.CSSSelector.Relation.Subselector.rawValue
    let relDescendant = WebCore.CSSSelector.Relation.DescendantSpace.rawValue
    let relIndirectAdjacent = WebCore.CSSSelector.Relation.IndirectAdjacent.rawValue
    let relShadowDescendant = WebCore.CSSSelector.Relation.ShadowDescendant.rawValue
    let relShadowPartDescendant = WebCore.CSSSelector.Relation.ShadowPartDescendant.rawValue
    let relShadowSlotted = WebCore.CSSSelector.Relation.ShadowSlotted.rawValue

    var firstFields = WebCore.CSSSelectorFields()
    firstFields.match = WebCore.CSSSelector.Match.PseudoElement.rawValue
    firstFields.pseudoType = WebCore.CSSSelectorPseudoElement.UserAgentPart.rawValue
    if firstPrecedingOpt != nil {
        firstFields.relation = customRec.relation
    } else if customRec.relation == relSubselector || customRec.relation > relIndirectAdjacent {
        firstFields.relation = relDescendant
    } else {
        firstFields.relation = customRec.relation
    }

    var firstFlags: UInt16 = 0
    if (customRec.flags & WebCore.CSSSelectorRecord.flagIsImplicit) != 0 {
        firstFlags |= UInt16(WebCore.CSSSelectorFields.Implicit.rawValue)
    }
    if (customRec.flags & WebCore.CSSSelectorRecord.flagIsForPage) != 0 {
        firstFlags |= UInt16(WebCore.CSSSelectorFields.ForPage.rawValue)
    }
    firstFields.flags = firstFlags
    dest.appendSimpleSelector(firstFields, makeAtomString("-internal-cue-background"))

    var crossesShadow =
        firstFields.relation == relShadowDescendant
        || firstFields.relation == relShadowPartDescendant
        || firstFields.relation == relShadowSlotted
    var curOpt = firstPrecedingOpt
    while let cur = curOpt {
        let nextOpt = rsPrecedingInComplexIndex(sourceRecords, cur)
        var rel = sourceRecords[Int(cur)].relation
        if nextOpt != nil {
            crossesShadow =
                crossesShadow
                || rel == relShadowDescendant
                || rel == relShadowPartDescendant
                || rel == relShadowSlotted
        } else if (rel == relSubselector && !crossesShadow) || rel > relIndirectAdjacent {
            rel = relDescendant
        }
        cssSelectorCopyRecordToStorage(
            from: sourceStorage,
            index: cur,
            into: dest,
            relation: rel,
            continuesComplex: true
        )
        curOpt = nextOpt
    }

    _ = WebCore.CSSSelectorList(dest)
    return dest
}

@inline(always)
func ensureFrozenRuleSet(_ rsObj: borrowing SwiftRuleSetObject) -> FrozenRuleSet {
    rsObj.ensureFrozenImpl()
}

/// Direct Swift backing object owned by each `WebCore::Style::RuleSet` via `UniqueRef<SwiftRuleSetHolder>`.
///
/// Consolidates all mutable buckets and metadata into a single `~Copyable` `SwiftRuleSetState` value (`0` copies).
@_expose(Cxx)
final class SwiftRuleSetObject {
    fileprivate var state = SwiftRuleSetState()
    fileprivate var frozenCache: FrozenRuleSet?

    @_expose(Cxx)
    init() {
        _ = liveSwiftRuleSetCount.wrappingAdd(1, ordering: .relaxed)
    }

    deinit {
        if liveSwiftRuleSetCount.wrappingSubtract(1, ordering: .relaxed).oldValue == 1 {
            clearCompiledMQRegistry()
            clearCompiledCQRegistry()
        }
    }

    @inline(always)
    fileprivate func ensureFrozenImpl() -> FrozenRuleSet {
        if let cached = frozenCache {
            return cached
        }
        return buildAndCacheFrozen()
    }

    @inline(never)
    private func buildAndCacheFrozen() -> FrozenRuleSet {
        let built = FrozenRuleSet(from: &state)
        state.isFrozen = true
        frozenCache = built
        return built
    }

    @inline(always)
    func withState<R>(_ body: (borrowing SwiftRuleSetState) -> R) -> R {
        body(state)
    }

    @inline(always)
    func withMutableState<R>(_ body: (inout SwiftRuleSetState) -> R) -> R {
        if state.isFrozen {
            state.isFrozen = false
            frozenCache = nil
        }
        return body(&state)
    }

    @inline(always)
    fileprivate func withFeatureSyncState<R>(_ body: (inout SwiftRuleSetState) -> R) -> R {
        body(&state)
    }

    func pageStorages() -> [WebCore.CSSSelectorListStorage?] {
        withState { $0.pageRuleStorages }
    }

    func addInvalidationRule(
        styleRuleToken: UInt32,
        storage: WebCore.CSSSelectorListStorage,
        selectorIndex: UInt32,
        selectorListIndex: UInt32,
        hasDocumentSecurityOrigin: Bool,
        hasEmptyProperties: Bool,
        hasGeneratedContentProperty: Bool
    ) {
        guard storage.recordCount() > 0 else { return }
        withMutableState { s in
            if s.pendingRules.capacity == 0 {
                s.ensureInitialArenaCapacity()
            }
            s.nextCueRuleToken = 0
            let list = WebCore.CSSSelectorList(storage)
            let records: Span<WebCore.CSSSelectorRecord> = list.records()
            let slot = s.registerStorage(storage)
            _ = s.addComplexSelectorRule(
                storage: storage,
                records: records,
                storageSlot: slot,
                startIndex: selectorIndex,
                selectorListIndex: selectorListIndex,
                styleRuleToken: styleRuleToken,
                isStartingStyle: .No,
                hasEmptyProperties: hasEmptyProperties,
                hasGeneratedContentProperty: hasGeneratedContentProperty,
                hasDocumentSecurityOrigin: hasDocumentSecurityOrigin,
                layerId: 0,
                containerId: 0,
                scopeId: 0,
                activeScopes: Span(),
                scopePairs: Span(),
                shouldCollectFeatures: false
            )
        }
    }

    @_expose(Cxx)
    func featureAtomAt(_ kind: UInt8, _ index: UInt32) -> WTF.AtomString {
        let idx = Int(index)
        return withState { s in
            switch kind {
            case 0:
                return idx < s.features.idRuleAtoms.count ? s.features.idRuleAtoms[idx] : WTF.AtomString()
            default:
                return WTF.AtomString()
            }
        }
    }

    @_expose(Cxx)
    func op(_ opCode: UInt8, _ arg0: UInt32, _ arg1: UInt32) -> UInt32 {
        switch opCode {
        case 1:
            if arg0 == 0 {
                return UInt32(UInt16.max)
            }
            if let frozen = frozenCache {
                return UInt32(frozen.layerPriority(for: arg0))
            }
            return withState { UInt32($0.layerPriorities[arg0] ?? UInt16.max) }
        case 3:
            if let frozen = frozenCache {
                var cur = arg0
                var rem = arg1
                let parents = frozen.layerParents.span
                while rem > 0 && cur != 0 {
                    let idx = Int(cur)
                    cur = idx < parents.count ? parents[idx] : 0
                    rem &-= 1
                }
                return cur
            }
            return withState { s in
                var cur = arg0
                var rem = arg1
                while rem > 0 && cur != 0 {
                    cur = s.layerParents[cur] ?? 0
                    rem &-= 1
                }
                return cur
            }
        case 4:
            withMutableState { $0.finalizeCascadeLayers() }
            return 0
        case 7:
            withFeatureSyncState { $0.shrinkToFit() }
            return 0
        case 8:
            let m = frozenCache?.nonEmptyMask ?? withState { $0.nonEmptyMask }
            return UInt32(
                ((m & SwiftRuleSetState.maskAnyHost) != 0 ? 1 : 0)
                    | ((m & SwiftRuleSetState.maskSlotted) != 0 ? 2 : 0)
                    | ((m & SwiftRuleSetState.maskPart) != 0 ? 4 : 0)
                    | ((m & (SwiftRuleSetState.maskCue | SwiftRuleSetState.maskShadowPseudo)) != 0 ? 8 : 0)
            )
        case 9:
            return withState { UInt32($0.features.classRules.count) }
        case 10:
            return withFeatureSyncState { s in
                guard s.hasUnsyncedFeatures else {
                    return 0
                }
                s.hasUnsyncedFeatures = false
                s.collectionContext.reset()
                return 1
                    | (s.features.usesHasPseudoClass ? 2 : 0)
                    | (s.features.usesFirstLineRules ? 4 : 0)
                    | (s.features.usesFirstLetterRules ? 8 : 0)
                    | (s.features.hasStartingStyleRules ? 16 : 0)
            }
        case 11:
            return withState { s in
                switch arg0 {
                case 0: return UInt32(s.features.idRuleAtoms.count)
                default: return 0
                }
            }
        case 12:
            withMutableState { s in
                s.containerCount &+= (arg0 == 0 ? 1 : arg0)
            }
            return 0
        case 13:
            withMutableState { $0.reserveForRules(arg0) }
            return 0
        default:
            return 0
        }
    }
}

@_expose(Cxx)
func swiftRuleSetAddPageRule(
    _ rsObj: borrowing SwiftRuleSetObject,
    _ storage: WebCore.CSSSelectorListStorage?
) {
    rsObj.withMutableState { state in
        state.pageRuleStorages.append(storage)
    }
}

@_expose(Cxx)
func swiftRuleSetPushScope(
    _ rsObj: borrowing SwiftRuleSetObject,
    _ parent: UInt32,
    _ scopeStart: WebCore.CSSSelectorListStorage?,
    _ scopeEnd: WebCore.CSSSelectorListStorage?
) {
    rsObj.withMutableState { state in
        let sid = UInt32(state.scopeRules.count &+ 1)
        state.scopeRules.append(
            SwiftScopeRuleEntry(
                scopeRuleToken: sid,
                scopeStart: scopeStart,
                scopeEnd: scopeEnd,
                scopeStartList: scopeStart.map { WebCore.CSSSelectorList($0) } ?? WebCore.CSSSelectorList(),
                scopeEndList: scopeEnd.map { WebCore.CSSSelectorList($0) } ?? WebCore.CSSSelectorList(),
                parent: parent
            )
        )
    }
}

@_expose(Cxx)
func swiftRuleSetTakeCueBackgroundStorage(
    _ rsObj: borrowing SwiftRuleSetObject
) -> WebCore.CSSSelectorListStorage? {
    rsObj.withFeatureSyncState { state in
        guard !state.pendingCueStorages.isEmpty else {
            return nil
        }
        return state.pendingCueStorages.removeFirst()
    }
}

/// Pushes one cascade-layer segment onto `rsObj` under `parentLayerId` and returns the assigned layer identifier.
@_expose(Cxx)
func swiftRuleSetPushLayer(
    _ rsObj: borrowing SwiftRuleSetObject,
    _ parentLayerId: UInt32,
    _ segment: consuming WTF.AtomString,
    _ isAnonymous: Bool
) -> UInt32 {
    let segHash = isAnonymous ? 0 : segment.existingHash()
    let segLen = isAnonymous ? 0 : UInt64(segment.length() & 0xFFFF)
    let key = (UInt64(parentLayerId) << 32) ^ (segLen << 24) ^ UInt64(segHash)
    return rsObj.withMutableState { state in
        if !isAnonymous, let existing = state.layerKeyToId[key] {
            return existing
        }
        let assigned = state.nextLayerId
        state.nextLayerId &+= 1
        state.layerParents[assigned] = parentLayerId
        if !isAnonymous {
            state.layerKeyToId[key] = assigned
        }
        state.layerChildren[parentLayerId, default: []].append(assigned)
        return assigned
    }
}

func makeImplicitWhereScopeSelectorStorage() -> WebCore.CSSSelectorListStorage {
    let implicitFlag = UInt16(WebCore.CSSSelectorFields.Implicit.rawValue)
    let scopeSublist = WebCore.CSSSelectorListStorage.createWithCapacities(1, 0, 0).get()
    var scopeFields = WebCore.CSSSelectorFields()
    scopeFields.match = WebCore.CSSSelector.Match.PseudoClass.rawValue
    scopeFields.relation = WebCore.CSSSelector.Relation.DescendantSpace.rawValue
    scopeFields.pseudoType = WebCore.CSSSelectorPseudoClass.Scope.rawValue
    scopeFields.flags = implicitFlag
    scopeSublist.appendSimpleSelector(scopeFields, WTF.AtomString())
    _ = WebCore.CSSSelectorList(scopeSublist)

    let out = WebCore.CSSSelectorListStorage.createWithCapacities(1, 0, 0).get()
    var whereFields = WebCore.CSSSelectorFields()
    whereFields.match = WebCore.CSSSelector.Match.PseudoClass.rawValue
    whereFields.relation = WebCore.CSSSelector.Relation.DescendantSpace.rawValue
    whereFields.pseudoType = WebCore.CSSSelectorPseudoClass.Where.rawValue
    whereFields.flags = implicitFlag
    out.appendSelector(
        whereFields,
        WTF.AtomString(),
        WebCore.elementTagQNameCopy(nil),
        WTF.AtomString(),
        0,
        0,
        scopeSublist,
        0
    )
    _ = WebCore.CSSSelectorList(out)
    return out
}

/// Records custom property names referenced in a `@container` condition on `rsObj`.
///
/// `conditionText` is `CQ::ContainerCondition::condition.serializedText` (`WTF::String`) owned by the immutable
/// `StyleRuleContainer` being visited in `RuleSetBuilder::addChildRule`. While `conditionText` is live, Swift calls
/// only `WTF::String` code-unit readers (when `compiledHint` misses) and `AtomString::fromUTF8`, none of which can
/// reach or mutate `StyleRuleContainer` or `conditionText`.
@_expose(Cxx)
func swiftRuleSetRecordContainerCondition(
    _ rsObj: borrowing SwiftRuleSetObject,
    _ compiledHint: UInt32,
    _ conditionText: borrowing WTF.String
) {
    let names = cqCustomPropertyNamesForCondition(compiledHint, conditionText)
    var propAtoms: [WTF.AtomString] = []
    propAtoms.reserveCapacity(names.count)
    for name in names {
        propAtoms.append(makeUnicodeAtomString(name))
    }
    rsObj.withMutableState { state in
        state.containerCount &+= 1
        for atom in propAtoms {
            let id = state.retainOwnedAtom(atom)
            if id != 0 && state.containerCustomPropertyIds.insert(id).inserted {
                state.containerCustomPropertyAtoms.append(atom)
            }
        }
    }
}

/// Analyzes and buckets all complex selectors in `storage` for `styleRuleToken` into `rsObj`.
@_expose(Cxx)
func swiftRuleSetAddStyleRule(
    _ rsObj: borrowing SwiftRuleSetObject,
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ styleRuleToken: UInt32,
    _ ruleFlags: UInt32,
    _ layerId: UInt32,
    _ containerId: UInt32,
    _ scopeId: UInt32
) -> UInt32 {
    let count = storage.recordCount()
    if count == 0 {
        return 0
    }

    let isStarting: WebCore.Style.IsStartingStyle = (ruleFlags & 1) != 0 ? .Yes : .No
    let hasEmptyProps = (ruleFlags & 2) != 0
    let hasGenContent = (ruleFlags & 4) != 0
    let hasDocOrigin = (ruleFlags & 8) != 0
    let shouldCollectFeatures = (ruleFlags & 32) != 0

    return rsObj.withMutableState { state in
        if state.pendingRules.capacity == 0 {
            state.ensureInitialArenaCapacity()
        }
        let basePos = state.ruleCount
        state.nextCueRuleToken = styleRuleToken &+ 1
        defer {
            state.nextCueRuleToken = 0
        }

        let activeScopes = scopeId != 0 ? state.activeScopeEntries(for: scopeId) : []
        var scopePairs: [SwiftScopeRulePair] = []
        if shouldCollectFeatures && !activeScopes.isEmpty {
            scopePairs.reserveCapacity(activeScopes.count)
            for scope in activeScopes {
                scopePairs.append(SwiftScopeRulePair(scopeStart: scope.scopeStart, scopeEnd: scope.scopeEnd))
            }
        }

        let list = WebCore.CSSSelectorList(storage)
        let records: Span<WebCore.CSSSelectorRecord> = list.records()
        let activeScopesSpan = activeScopes.span
        let scopePairsSpan = scopePairs.span
        let storageSlot = state.registerStorage(storage)
        var selectorListIndex: UInt32 = 0
        var selectorIndex: UInt32 = 0
        while selectorIndex < count {
            selectorIndex = state.addComplexSelectorRule(
                storage: storage,
                records: records,
                storageSlot: storageSlot,
                startIndex: selectorIndex,
                selectorListIndex: selectorListIndex,
                styleRuleToken: styleRuleToken,
                isStartingStyle: isStarting,
                hasEmptyProperties: hasEmptyProps,
                hasGeneratedContentProperty: hasGenContent,
                hasDocumentSecurityOrigin: hasDocOrigin,
                layerId: layerId,
                containerId: containerId,
                scopeId: scopeId,
                activeScopes: activeScopesSpan,
                scopePairs: scopePairsSpan,
                shouldCollectFeatures: shouldCollectFeatures
            )
            selectorListIndex &+= 1
        }

        let addedCount = state.ruleCount &- basePos
        if shouldCollectFeatures && addedCount > 0 {
            state.hasUnsyncedFeatures = true
        }
        return addedCount | (state.pendingCueStorages.isEmpty ? 0 : 0x8000_0000)
    }
}
