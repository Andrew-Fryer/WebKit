// Copyright (C) 1999-2003 Lars Knoll (knoll@kde.org)
//               1999 Waldo Bastian (bastian@kde.org)
//               2001 Andreas Schlapbach (schlpbch@iam.unibe.ch)
//               2001-2003 Dirk Mueller (mueller@kde.org)
// Copyright (C) 2002-2026 Apple Inc. All rights reserved.
// Copyright (C) 2008 David Smith (catfish.man@gmail.com)
// Copyright (C) 2010 Google Inc. All rights reserved.
// Copyright 2014-2017 The Chromium Authors. All rights reserved.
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
internal import wtf.Core.Stopwatch

#if canImport(JavaScriptCore_Private)
internal import JavaScriptCore_Private.Cxx.Snippet
internal import JavaScriptCore_Private.Cxx.DOMJITCallDOMGetterSnippet
internal import JavaScriptCore_Private.Cxx.WasmInstanceAnchor
internal import JavaScriptCore_Private.Cxx.WasmCalleeGroup
internal import JavaScriptCore_Private.Cxx.WasmModule
internal import JavaScriptCore_Private.Cxx.WasmModuleDebugInfo
#endif

private let selectorSpecificityClassA: UInt32 = 0x01_0000
private let selectorSpecificityClassB: UInt32 = 0x00_0100
private let selectorSpecificityClassC: UInt32 = 0x00_0001

/// Whether `match` is one of the seven attribute selector `CSSSelector::Match` kinds.
func cssSelectorIsAttributeMatch(_ match: UInt8) -> Bool {
    match == WebCore.CSSSelector.Match.Exact.rawValue
        || match == WebCore.CSSSelector.Match.Set.rawValue
        || match == WebCore.CSSSelector.Match.List.rawValue
        || match == WebCore.CSSSelector.Match.Hyphen.rawValue
        || match == WebCore.CSSSelector.Match.Contain.rawValue
        || match == WebCore.CSSSelector.Match.Begin.rawValue
        || match == WebCore.CSSSelector.Match.End.rawValue
}

/// Whether `atom` is the single-character `*` atom (`starAtom()`).
func cssSelectorIsStarAtom(_ atom: borrowing WTF.AtomString) -> Bool {
    guard atom.length() == 1 else {
        return false
    }
    return atom[0] == 0x2A
}

/// Returns the nested `CSSSelectorListStorage` of a functional pseudo-class or pseudo-element record, if present.
///
/// Attribute selectors store an atom index in `auxIndex`, so `rarePayloadAt` is consulted only for pseudo records.
func cssSelectorRecordSublist(
    _ record: WebCore.CSSSelectorRecord,
    _ storage: borrowing WebCore.CSSSelectorListStorage
) -> WebCore.CSSSelectorListStorage? {
    let isPseudo =
        record.match == WebCore.CSSSelector.Match.PseudoClass.rawValue
        || record.match == WebCore.CSSSelector.Match.PseudoElement.rawValue
    guard isPseudo, record.auxIndex != WebCore.CSSSelectorRecord.noIndex else {
        return nil
    }
    let sublistIndex = storage.rarePayloadAt(record.auxIndex).sublistIndex
    guard sublistIndex != WebCore.CSSSelectorRecord.noIndex else {
        return nil
    }
    return storage.sublistAt(sublistIndex)
}

/// Returns `CSSSelector::serializingValue()` for `record`.
func cssSelectorRecordSerializingValue(
    _ record: WebCore.CSSSelectorRecord,
    _ storage: borrowing WebCore.CSSSelectorListStorage
) -> WTF.AtomString {
    if record.match == WebCore.CSSSelector.Match.Tag.rawValue {
        return WTF.AtomString()
    }
    if cssSelectorIsAttributeMatch(record.match) {
        return record.auxIndex != WebCore.CSSSelectorRecord.noIndex
            ? storage.atomAt(record.auxIndex)
            : WTF.AtomString()
    }
    if record.auxIndex != WebCore.CSSSelectorRecord.noIndex {
        let payload = storage.rarePayloadAt(record.auxIndex)
        return storage.atomAt(payload.serializingValueAtom)
    }
    return storage.atomAt(record.primaryIndex)
}

/// Returns `CSSSelector::argument()` for `record`, or the null atom when absent.
func cssSelectorRecordArgument(
    _ record: WebCore.CSSSelectorRecord,
    _ storage: borrowing WebCore.CSSSelectorListStorage
) -> WTF.AtomString {
    if record.match == WebCore.CSSSelector.Match.Tag.rawValue || cssSelectorIsAttributeMatch(record.match) {
        return WTF.AtomString()
    }
    guard record.auxIndex != WebCore.CSSSelectorRecord.noIndex else {
        return WTF.AtomString()
    }
    return storage.atomAt(storage.rarePayloadAt(record.auxIndex).argumentAtom)
}

/// Returns the exclusive end index of the complex selector starting at `startIndex` in `storage`.
func cssSelectorComplexEndIndex(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    startIndex: UInt32
) -> UInt32 {
    let count = storage.recordCount()
    var index = startIndex
    while index < count {
        let flags = storage.recordAt(index).flags
        index &+= 1
        if (flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0 {
            break
        }
    }
    return index
}

/// Returns the number of complex selectors (`CSSSelectorList::size()`) in `storage`.
func cssSelectorComplexSelectorCount(_ storage: borrowing WebCore.CSSSelectorListStorage) -> Int {
    let count = storage.recordCount()
    var complexCount = 0
    var index: UInt32 = 0
    while index < count {
        if (storage.recordAt(index).flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0 {
            complexCount &+= 1
        }
        index &+= 1
    }
    return complexCount
}

/// Returns the index of `CSSSelector::leftmostInCompound()` (the first simple selector in source order of the compound
/// containing `index`).
func cssSelectorLeftmostInCompound(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    index: UInt32
) -> UInt32 {
    let subselector = WebCore.CSSSelector.Relation.Subselector.rawValue
    var current = index
    while current > 0 && (storage.recordAt(current).flags & WebCore.CSSSelectorRecord.flagIsLastInComplex) == 0 {
        let previous = current &- 1
        if storage.recordAt(previous).relation != subselector {
            break
        }
        current = previous
    }
    return current
}

/// Returns the index of `CSSSelector::rightmostInCompound()` (the last simple selector in source order of the compound
/// containing `index`, whose `relation` links to the preceding compound).
func cssSelectorRightmostInCompound(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    index: UInt32
) -> UInt32 {
    let count = storage.recordCount()
    let subselector = WebCore.CSSSelector.Relation.Subselector.rawValue
    var current = index
    while current &+ 1 < count {
        let record = storage.recordAt(current)
        if (record.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0 || record.relation != subselector {
            break
        }
        current &+= 1
    }
    return current
}

/// Returns the index of `CSSSelector::followingInCompound()`, or `nil` at the end of the compound.
func cssSelectorFollowingInCompound(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    index: UInt32
) -> UInt32? {
    let count = storage.recordCount()
    guard index < count else {
        return nil
    }
    let record = storage.recordAt(index)
    guard record.relation == WebCore.CSSSelector.Relation.Subselector.rawValue,
        (record.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) == 0,
        index &+ 1 < count
    else {
        return nil
    }
    return index &+ 1
}

/// Adds two packed `(A, B, C)` specificity values, clamping each 8-bit component at `0xFF`.
func cssSelectorAddSaturatingSpecificity(_ lhs: UInt32, _ rhs: UInt32) -> UInt32 {
    var result = lhs
    for mask: UInt32 in [0xFF_0000, 0x00_FF00, 0x00_00FF] {
        let other = rhs & mask
        if (((result & mask) &+ other) & ~mask) != 0 {
            result |= mask
        } else {
            result &+= other
        }
    }
    return result
}

private func maxSublistSpecificity(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    ignorePseudoElement: Bool
) -> UInt32 {
    let count = storage.recordCount()
    var best: UInt32 = 0
    var index: UInt32 = 0
    while index < count {
        let current = cssSelectorComputeComplexSpecificity(
            storage,
            startIndex: index,
            ignorePseudoElement: ignorePseudoElement
        )
        if current.specificity > best {
            best = current.specificity
        }
        index = current.nextComplexStart
    }
    return best
}

/// Computes `simpleSelectorSpecificity` for a single `CSSSelectorRecord`.
func cssSelectorComputeSimpleSpecificity(
    _ record: WebCore.CSSSelectorRecord,
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    ignorePseudoElement: Bool
) -> UInt32 {
    if (record.flags & WebCore.CSSSelectorRecord.flagIsImplicit) != 0 {
        return 0
    }

    let matchUnknown = WebCore.CSSSelector.Match.Unknown.rawValue
    let matchTag = WebCore.CSSSelector.Match.Tag.rawValue
    let matchId = WebCore.CSSSelector.Match.Id.rawValue
    let matchClass = WebCore.CSSSelector.Match.Class.rawValue
    let matchClassPrefix = WebCore.CSSSelector.Match.ClassPrefix.rawValue
    let matchExact = WebCore.CSSSelector.Match.Exact.rawValue
    let matchSet = WebCore.CSSSelector.Match.Set.rawValue
    let matchList = WebCore.CSSSelector.Match.List.rawValue
    let matchHyphen = WebCore.CSSSelector.Match.Hyphen.rawValue
    let matchPseudoClass = WebCore.CSSSelector.Match.PseudoClass.rawValue
    let matchPseudoElement = WebCore.CSSSelector.Match.PseudoElement.rawValue
    let matchContain = WebCore.CSSSelector.Match.Contain.rawValue
    let matchBegin = WebCore.CSSSelector.Match.Begin.rawValue
    let matchEnd = WebCore.CSSSelector.Match.End.rawValue

    switch record.match {
    case matchId:
        return selectorSpecificityClassA
    case matchClass, matchClassPrefix, matchExact, matchSet, matchList, matchHyphen, matchContain, matchBegin, matchEnd:
        return selectorSpecificityClassB
    case matchTag:
        let local = WebCore.qualifiedNameLocalNameCopy(storage.qnameAt(record.primaryIndex))
        if cssSelectorIsStarAtom(local) {
            return 0
        }
        return selectorSpecificityClassC
    case matchPseudoClass:
        let pseudoIs = WebCore.CSSSelectorPseudoClass.Is.rawValue
        let pseudoNot = WebCore.CSSSelectorPseudoClass.Not.rawValue
        let pseudoHas = WebCore.CSSSelectorPseudoClass.Has.rawValue
        let pseudoWhere = WebCore.CSSSelectorPseudoClass.Where.rawValue
        let pseudoNthChild = WebCore.CSSSelectorPseudoClass.NthChild.rawValue
        let pseudoNthLastChild = WebCore.CSSSelectorPseudoClass.NthLastChild.rawValue
        let pseudoHost = WebCore.CSSSelectorPseudoClass.Host.rawValue

        if record.pseudoType == pseudoWhere {
            return 0
        }
        let sublist = cssSelectorRecordSublist(record, storage)
        if record.pseudoType == pseudoIs {
            guard let sublist else { return 0 }
            return maxSublistSpecificity(sublist, ignorePseudoElement: true)
        }
        if record.pseudoType == pseudoNot || record.pseudoType == pseudoHas {
            guard let sublist else { return 0 }
            return maxSublistSpecificity(sublist, ignorePseudoElement: false)
        }
        if record.pseudoType == pseudoNthChild || record.pseudoType == pseudoNthLastChild || record.pseudoType == pseudoHost {
            guard let sublist else { return selectorSpecificityClassB }
            return cssSelectorAddSaturatingSpecificity(
                selectorSpecificityClassB,
                maxSublistSpecificity(sublist, ignorePseudoElement: false)
            )
        }
        return selectorSpecificityClassB
    case matchPseudoElement:
        if ignorePseudoElement {
            return 0
        }
        let slotted = WebCore.CSSSelectorPseudoElement.Slotted.rawValue
        let highlight = WebCore.CSSSelectorPseudoElement.Highlight.rawValue
        let vtGroup = WebCore.CSSSelectorPseudoElement.ViewTransitionGroup.rawValue
        let vtPair = WebCore.CSSSelectorPseudoElement.ViewTransitionImagePair.rawValue
        let vtNew = WebCore.CSSSelectorPseudoElement.ViewTransitionNew.rawValue
        let vtOld = WebCore.CSSSelectorPseudoElement.ViewTransitionOld.rawValue

        if record.pseudoType == slotted {
            guard let sublist = cssSelectorRecordSublist(record, storage) else {
                return 0
            }
            return maxSublistSpecificity(sublist, ignorePseudoElement: false)
        }
        if record.pseudoType == highlight || record.pseudoType == vtGroup || record.pseudoType == vtPair
            || record.pseudoType == vtNew || record.pseudoType == vtOld
        {
            // Standalone universal pseudo-element argument (`*`, stored as emptyAtom()) has 0 specificity.
            if record.listCount == 1 && record.auxIndex != WebCore.CSSSelectorRecord.noIndex {
                let payload = storage.rarePayloadAt(record.auxIndex)
                if storage.atomAt(payload.listOffset).isEmpty() {
                    return 0
                }
            }
        }
        return selectorSpecificityClassC
    case matchUnknown:
        return 0
    default:
        return 0
    }
}

/// Computes specificity for the complex selector starting at `startIndex` and returns the next complex start index.
func cssSelectorComputeComplexSpecificity(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    startIndex: UInt32,
    ignorePseudoElement: Bool
) -> (specificity: UInt32, nextComplexStart: UInt32) {
    let count = storage.recordCount()
    var total: UInt32 = 0
    var index = startIndex
    while index < count {
        let record = storage.recordAt(index)
        total = cssSelectorAddSaturatingSpecificity(
            total,
            cssSelectorComputeSimpleSpecificity(record, storage, ignorePseudoElement: ignorePseudoElement)
        )
        index &+= 1
        if (record.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0 {
            break
        }
    }
    return (total, index)
}

/// Evaluates matching (when `checkMatch` is true) and computes `@page` specificity for the compound starting at `startIndex`.
func cssSelectorEvaluatePageCompound(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    startIndex: UInt32,
    checkMatch: Bool,
    isLeftPage: Bool,
    isFirstPage: Bool,
    pageName: borrowing WTF.AtomString
) -> (matches: Bool, specificity: UInt32, nextIndex: UInt32) {
    let count = storage.recordCount()
    let endIdx = cssSelectorComplexEndIndex(storage, startIndex: startIndex)
    guard startIndex < count else {
        return (false, 0, endIdx)
    }

    let matchTag = WebCore.CSSSelector.Match.Tag.rawValue
    let matchPagePseudo = WebCore.CSSSelector.Match.PagePseudoClass.rawValue
    let pageFirst = WebCore.CSSSelector.PagePseudoClass.First.rawValue
    let pageLeft = WebCore.CSSSelector.PagePseudoClass.Left.rawValue
    let pageRight = WebCore.CSSSelector.PagePseudoClass.Right.rawValue

    let startRec = storage.recordAt(startIndex)
    let startIsStarTag =
        startRec.match == matchTag
        && cssSelectorIsStarAtom(WebCore.qualifiedNameLocalNameCopy(storage.qnameAt(startRec.primaryIndex)))

    var specificity: UInt32 = 0
    var index = startIndex
    while index < endIdx {
        let component = storage.recordAt(index)
        if component.match == matchTag {
            if checkMatch {
                let local = WebCore.qualifiedNameLocalNameCopy(storage.qnameAt(component.primaryIndex))
                if !cssSelectorIsStarAtom(local) {
                    if !(local == pageName) {
                        return (false, 0, endIdx)
                    }
                }
            }
            specificity &+= startIsStarTag ? 0 : 4
        } else if component.match == matchPagePseudo {
            if component.pseudoType == pageFirst {
                if checkMatch && !isFirstPage {
                    return (false, 0, endIdx)
                }
                specificity &+= 2
            } else if component.pseudoType == pageLeft {
                if checkMatch && !isLeftPage {
                    return (false, 0, endIdx)
                }
                specificity &+= 1
            } else if component.pseudoType == pageRight {
                if checkMatch && isLeftPage {
                    return (false, 0, endIdx)
                }
                specificity &+= 1
            }
        }
        index &+= 1
    }
    return (true, specificity, endIdx)
}

/// Computes `CSSSelector::specificityForPage()` for an `@page` complex selector starting at `startIndex`.
func cssSelectorComputePageSpecificity(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    startIndex: UInt32
) -> UInt32 {
    cssSelectorEvaluatePageCompound(
        storage,
        startIndex: startIndex,
        checkMatch: false,
        isLeftPage: false,
        isFirstPage: false,
        pageName: WTF.AtomString()
    )
    .specificity
}

/// Evaluates `CSSSelector::RareData::matchNth(count)` for `:nth-*` selectors, widening to 64-bit signed arithmetic so
/// extreme `Int32` values (`Int32.min`) cannot trap or overflow.
func cssSelectorMatchNth(a: Int32, b: Int32, count: Int32) -> Bool {
    let a64 = Int64(a)
    let b64 = Int64(b)
    let c64 = Int64(count)
    if a64 > 0 {
        return c64 >= b64 && ((c64 - b64) % a64) == 0
    }
    if a64 < 0 {
        return c64 <= b64 && ((b64 - c64) % (-a64)) == 0
    }
    return c64 == b64
}

/// Evaluates `matchNth(count)` for a functional `:nth-*` `CSSSelectorRecord`.
func cssSelectorRecordMatchNth(
    _ record: WebCore.CSSSelectorRecord,
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    count: Int32
) -> Bool {
    guard record.auxIndex != WebCore.CSSSelectorRecord.noIndex, !cssSelectorIsAttributeMatch(record.match) else {
        return false
    }
    let payload = storage.rarePayloadAt(record.auxIndex)
    return cssSelectorMatchNth(a: payload.nthA, b: payload.nthB, count: count)
}

private struct CompoundSlice {
    var start: Int = 0
    var endExclusive: Int = 0
    var tagAtCompoundStart: Bool = false
    var stripLeadingSpaceFromRightSeparator: Bool = false
    var relationToLeft: UInt8 = 0
    var hasLeftCompound: Bool = false
}

private struct CompoundSliceBuffer {
    var s0 = CompoundSlice()
    var s1 = CompoundSlice()
    var s2 = CompoundSlice()
    var s3 = CompoundSlice()
    var s4 = CompoundSlice()
    var s5 = CompoundSlice()
    var s6 = CompoundSlice()
    var s7 = CompoundSlice()
    var overflow: [CompoundSlice]?
    var count: Int = 0

    var isEmpty: Bool {
        count == 0
    }

    @inline(never)
    private mutating func pushOverflow(_ slice: CompoundSlice) {
        if overflow == nil {
            var buf: [CompoundSlice] = []
            buf.reserveCapacity(8)
            buf.append(slice)
            overflow = buf
        } else {
            overflow?.append(slice)
        }
    }

    @inline(always)
    mutating func push(_ slice: CompoundSlice) {
        switch count {
        case 0: s0 = slice
        case 1: s1 = slice
        case 2: s2 = slice
        case 3: s3 = slice
        case 4: s4 = slice
        case 5: s5 = slice
        case 6: s6 = slice
        case 7: s7 = slice
        default: pushOverflow(slice)
        }
        count &+= 1
    }

    @inline(always)
    subscript(_ index: Int) -> CompoundSlice {
        switch index {
        case 0: return s0
        case 1: return s1
        case 2: return s2
        case 3: return s3
        case 4: return s4
        case 5: return s5
        case 6: return s6
        case 7: return s7
        default:
            guard let overflow else {
                return CompoundSlice()
            }
            return overflow[index &- 8]
        }
    }
}

@inline(always)
private func appendASCIIByte(_ byte: UInt8, _ output: inout WebCore.CSSStringBuilderFacade) {
    output.appendASCII(UInt64(byte))
}

@inline(always)
private func appendASCII(_ text: Swift.String, _ output: inout WebCore.CSSStringBuilderFacade) {
    var packed: UInt64 = 0
    var count: UInt64 = 0
    for byte in text.utf8 {
        if byte >= 0x80 {
            if count > 0 {
                output.appendASCII(count == 1 ? packed : (packed | (count << 56)))
                packed = 0
                count = 0
            }
            output.appendCodeUnit(UInt16(byte))
            continue
        }
        packed |= UInt64(byte) << (count &* 8)
        count &+= 1
        if count == 7 {
            output.appendASCII(packed | (7 << 56))
            packed = 0
            count = 0
        }
    }
    if count > 0 {
        output.appendASCII(count == 1 ? packed : (packed | (count << 56)))
    }
}

@inline(always)
private func appendAtomRaw(_ atom: borrowing WTF.AtomString, _ output: inout WebCore.CSSStringBuilderFacade) {
    if !atom.isEmpty() {
        output.appendOutput(0xFFFF, atom)
    }
}

@inline(always)
private func appendIdentifierOrStar(
    _ identifier: borrowing WTF.AtomString,
    _ output: inout WebCore.CSSStringBuilderFacade
) {
    if cssSelectorIsStarAtom(identifier) {
        appendASCIIByte(0x2A, &output)
    } else {
        output.appendIdentifierEscaped(identifier)
    }
}

private func appendControlHexEscape(_ codeUnit: UInt16, _ output: inout WebCore.CSSStringBuilderFacade) {
    var packed: UInt64 = 0x5C
    var count: UInt64 = 1
    let high = codeUnit >> 4
    if high != 0 {
        let h = UInt64(high < 10 ? (0x30 &+ high) : (0x57 &+ high))
        packed |= h << (count &* 8)
        count &+= 1
    }
    let low = codeUnit & 0x0F
    let l = UInt64(low < 10 ? (0x30 &+ low) : (0x57 &+ low))
    packed |= l << (count &* 8)
    count &+= 1
    packed |= UInt64(0x20) << (count &* 8)
    count &+= 1
    output.appendASCII(packed | (count << 56))
}

/// Appends `string` serialized as a double-quoted CSS string (`WebCore::serializeString`).
func appendCSSStringEscaped(_ string: borrowing WTF.AtomString, _ output: inout WebCore.CSSStringBuilderFacade) {
    appendASCIIByte(0x22, &output)
    let length = string.length()
    var index: UInt32 = 0
    while index < length {
        let unit = string[index]
        index &+= 1
        if unit <= 0x1F || unit == 0x7F {
            appendControlHexEscape(unit, &output)
        } else if unit == 0x22 || unit == 0x5C {
            output.appendASCII(0x5C | (UInt64(unit) << 8) | (2 << 56))
        } else if unit < 0x80 {
            appendASCIIByte(UInt8(truncatingIfNeeded: unit), &output)
        } else {
            output.appendCodeUnit(unit)
        }
    }
    appendASCIIByte(0x22, &output)
}

private func appendInt32Decimal(_ value: Int32, _ output: inout WebCore.CSSStringBuilderFacade) {
    let isNegative = value < 0
    var magnitude: UInt32 = isNegative ? UInt32(bitPattern: 0 &- value) : UInt32(bitPattern: value)
    var d0: UInt8 = 0
    var d1: UInt8 = 0
    var d2: UInt8 = 0
    var d3: UInt8 = 0
    var d4: UInt8 = 0
    var d5: UInt8 = 0
    var d6: UInt8 = 0
    var d7: UInt8 = 0
    var d8: UInt8 = 0
    var d9: UInt8 = 0
    var count = 0
    repeat {
        let digit = UInt8(truncatingIfNeeded: magnitude % 10) &+ 0x30
        magnitude /= 10
        switch count {
        case 0: d0 = digit
        case 1: d1 = digit
        case 2: d2 = digit
        case 3: d3 = digit
        case 4: d4 = digit
        case 5: d5 = digit
        case 6: d6 = digit
        case 7: d7 = digit
        case 8: d8 = digit
        default: d9 = digit
        }
        count &+= 1
    } while magnitude > 0

    var packed: UInt64 = isNegative ? 0x2D : 0
    var packedCount: UInt64 = isNegative ? 1 : 0
    while count > 0 {
        count &-= 1
        let byte: UInt8 =
            switch count {
            case 0: d0
            case 1: d1
            case 2: d2
            case 3: d3
            case 4: d4
            case 5: d5
            case 6: d6
            case 7: d7
            case 8: d8
            default: d9
            }
        packed |= UInt64(byte) << (packedCount &* 8)
        packedCount &+= 1
        if packedCount == 7 {
            output.appendASCII(packed | (7 << 56))
            packed = 0
            packedCount = 0
        }
    }
    if packedCount > 0 {
        output.appendASCII(packedCount == 1 ? packed : (packed | (packedCount << 56)))
    }
}

private func appendNthFirstTerm(_ a: Int32, _ output: inout WebCore.CSSStringBuilderFacade) {
    if a == 1 {
        return
    }
    if a == -1 {
        appendASCIIByte(0x2D, &output)
        return
    }
    appendInt32Decimal(a, &output)
}

/// Serializes `<an+b>` for `:nth-child()` and `:nth-last-child()` (`outputNthChildAnPlusB`).
private func appendNthChildAnPlusB(
    _ record: WebCore.CSSSelectorRecord,
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ output: inout WebCore.CSSStringBuilderFacade
) {
    guard record.auxIndex != WebCore.CSSSelectorRecord.noIndex else {
        return
    }
    let payload = storage.rarePayloadAt(record.auxIndex)
    guard payload.argumentAtom != WebCore.CSSSelectorRecord.noIndex else {
        return
    }
    let a = payload.nthA
    let b = payload.nthB
    if a == 0 && b == 0 {
        appendASCIIByte(0x30, &output)
    } else if a == 0 {
        appendInt32Decimal(b, &output)
    } else if b == 0 {
        appendNthFirstTerm(a, &output)
        appendASCIIByte(0x6E, &output)
    } else if b < 0 {
        appendNthFirstTerm(a, &output)
        appendASCIIByte(0x6E, &output)
        appendInt32Decimal(b, &output)
    } else {
        appendNthFirstTerm(a, &output)
        appendASCII("n+", &output)
        appendInt32Decimal(b, &output)
    }
}

/// Returns the canonical `:pseudo-class` prefix string (`CSSSelector::selectorTextForPseudoClass`).
///
/// Conditional `ENABLE(...)` entries in `CSSSelectorEnums.h` shift raw values depending on the active build
/// configuration; their presence is determined from the raw-value deltas between adjacent unconditional cases.
private func pseudoClassSelectorText(_ pseudoType: UInt8) -> Swift.String {
    typealias P = WebCore.CSSSelectorPseudoClass
    switch pseudoType {
    case P.InternalHTMLDocument.rawValue: return ":-internal-html-document"
    case P.InternalMediaDocument.rawValue: return ":-internal-media-document"
    case P.InternalSelectPopover.rawValue: return ":-internal-select-popover"
    case P.InternalSelectPreferredSizeOne.rawValue: return ":-internal-select-preferred-size-one"
    case P.InternalUsesMenulist.rawValue: return ":-internal-uses-menulist"
    case P.WebKitAny.rawValue: return ":-webkit-any"
    case P.WebKitAutofillAndObscured.rawValue: return ":-webkit-autofill-and-obscured"
    case P.WebKitAutofillStrongPassword.rawValue: return ":-webkit-autofill-strong-password"
    case P.WebKitAutofillStrongPasswordViewable.rawValue: return ":-webkit-autofill-strong-password-viewable"
    case P.WebKitDrag.rawValue: return ":-webkit-drag"
    case P.Active.rawValue: return ":active"
    case P.ActiveViewTransition.rawValue: return ":active-view-transition"
    case P.ActiveViewTransitionType.rawValue: return ":active-view-transition-type"
    case P.AnyLink.rawValue: return ":any-link"
    case P.Autofill.rawValue: return ":autofill"
    case P.Checked.rawValue: return ":checked"
    case P.CornerPresent.rawValue: return ":corner-present"
    case P.Decrement.rawValue: return ":decrement"
    case P.Default.rawValue: return ":default"
    case P.Defined.rawValue: return ":defined"
    case P.Dir.rawValue: return ":dir"
    case P.Disabled.rawValue: return ":disabled"
    case P.DoubleButton.rawValue: return ":double-button"
    case P.Empty.rawValue: return ":empty"
    case P.Enabled.rawValue: return ":enabled"
    case P.End.rawValue: return ":end"
    case P.EvenLessGood.rawValue: return ":even-less-good"
    case P.FirstChild.rawValue: return ":first-child"
    case P.FirstOfType.rawValue: return ":first-of-type"
    case P.Focus.rawValue: return ":focus"
    case P.FocusVisible.rawValue: return ":focus-visible"
    case P.FocusWithin.rawValue: return ":focus-within"
    case P.Has.rawValue: return ":has"
    case P.Heading.rawValue: return ":heading"
    case P.Horizontal.rawValue: return ":horizontal"
    case P.Host.rawValue: return ":host"
    case P.Hover.rawValue: return ":hover"
    case P.InRange.rawValue: return ":in-range"
    case P.Increment.rawValue: return ":increment"
    case P.Indeterminate.rawValue: return ":indeterminate"
    case P.Invalid.rawValue: return ":invalid"
    case P.Is.rawValue: return ":is"
    case P.Lang.rawValue: return ":lang"
    case P.LastChild.rawValue: return ":last-child"
    case P.LastOfType.rawValue: return ":last-of-type"
    case P.Link.rawValue: return ":link"
    case P.Modal.rawValue: return ":modal"
    case P.NoButton.rawValue: return ":no-button"
    case P.Not.rawValue: return ":not"
    case P.NthChild.rawValue: return ":nth-child"
    case P.NthLastChild.rawValue: return ":nth-last-child"
    case P.NthLastOfType.rawValue: return ":nth-last-of-type"
    case P.NthOfType.rawValue: return ":nth-of-type"
    case P.OnlyChild.rawValue: return ":only-child"
    case P.OnlyOfType.rawValue: return ":only-of-type"
    case P.Open.rawValue: return ":open"
    case P.Optimum.rawValue: return ":optimum"
    case P.Optional.rawValue: return ":optional"
    case P.OutOfRange.rawValue: return ":out-of-range"
    case P.PlaceholderShown.rawValue: return ":placeholder-shown"
    case P.PopoverOpen.rawValue: return ":popover-open"
    case P.ReadOnly.rawValue: return ":read-only"
    case P.ReadWrite.rawValue: return ":read-write"
    case P.Required.rawValue: return ":required"
    case P.Root.rawValue: return ":root"
    case P.Scope.rawValue: return ":scope"
    case P.State.rawValue: return ":state"
    case P.SingleButton.rawValue: return ":single-button"
    case P.Start.rawValue: return ":start"
    case P.Suboptimum.rawValue: return ":suboptimum"
    case P.Target.rawValue: return ":target"
    case P.UserInvalid.rawValue: return ":user-invalid"
    case P.UserValid.rawValue: return ":user-valid"
    case P.Valid.rawValue: return ":valid"
    case P.Vertical.rawValue: return ":vertical"
    case P.Visited.rawValue: return ":visited"
    case P.Where.rawValue: return ":where"
    case P.WindowInactive.rawValue: return ":window-inactive"
    default:
        break
    }

    let hasFullscreen = (P.InternalMediaDocument.rawValue &- P.InternalHTMLDocument.rawValue) == 2
    let hasAttachment = (P.InternalHTMLDocument.rawValue &- (hasFullscreen ? 2 : 0)) == 1
    let hasVideo = (P.Checked.rawValue &- P.Autofill.rawValue) == 2
    let hasImmersive = (P.InRange.rawValue &- P.Hover.rawValue) == 2
    let hasPictureInPicture = (P.PlaceholderShown.rawValue &- P.OutOfRange.rawValue &- (hasVideo ? 2 : 0)) == 2

    if hasAttachment && pseudoType == 0 {
        return ":-apple-has-attachment"
    }
    if hasFullscreen {
        let fullscreenBase: UInt8 = hasAttachment ? 1 : 0
        if pseudoType == fullscreenBase {
            return ":-internal-animating-fullscreen-transition"
        }
        if pseudoType == fullscreenBase &+ 1 {
            return ":-internal-fullscreen-document"
        }
        if pseudoType == P.InternalHTMLDocument.rawValue &+ 1 {
            return ":-internal-in-window-fullscreen"
        }
        if pseudoType == P.FocusWithin.rawValue &+ 1 {
            return ":fullscreen"
        }
    }
    if hasVideo {
        if pseudoType == P.Autofill.rawValue &+ 1 {
            return ":buffering"
        }
        if pseudoType == P.FocusWithin.rawValue &+ (hasFullscreen ? 2 : 1) {
            return ":future"
        }
        if pseudoType == P.Modal.rawValue &+ 1 {
            return ":muted"
        }
        if pseudoType == P.OutOfRange.rawValue &+ 1 {
            return ":past"
        }
        if pseudoType == P.OutOfRange.rawValue &+ 2 {
            return ":paused"
        }
        if pseudoType == P.PlaceholderShown.rawValue &+ 1 {
            return ":playing"
        }
        if pseudoType == P.Scope.rawValue &+ 1 {
            return ":seeking"
        }
        if pseudoType == P.Scope.rawValue &+ 2 {
            return ":stalled"
        }
        if pseudoType == P.Visited.rawValue &+ 1 {
            return ":volume-locked"
        }
    }
    if hasImmersive && pseudoType == P.Hover.rawValue &+ 1 {
        return ":immersive"
    }
    if hasPictureInPicture && pseudoType == P.OutOfRange.rawValue &+ (hasVideo ? 3 : 1) {
        return ":picture-in-picture"
    }
    return ""
}

private func serializeTagQName(
    _ record: WebCore.CSSSelectorRecord,
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ output: inout WebCore.CSSStringBuilderFacade
) {
    let qname = storage.qnameAt(record.primaryIndex)
    let prefix = WebCore.qualifiedNamePrefixCopy(qname)
    if !prefix.isNull() {
        appendIdentifierOrStar(prefix, &output)
        appendASCIIByte(0x7C, &output)
    }
    appendIdentifierOrStar(WebCore.qualifiedNameLocalNameCopy(qname), &output)
}

private func serializeNonTagSimpleSelector(
    _ record: WebCore.CSSSelectorRecord,
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ output: inout WebCore.CSSStringBuilderFacade
) {
    typealias M = WebCore.CSSSelector.Match
    typealias PC = WebCore.CSSSelectorPseudoClass
    typealias PE = WebCore.CSSSelectorPseudoElement

    switch record.match {
    case M.Id.rawValue:
        appendASCIIByte(0x23, &output)
        output.appendIdentifierEscaped(cssSelectorRecordSerializingValue(record, storage))
    case M.NestingParent.rawValue:
        appendASCIIByte(0x26, &output)
    case M.Class.rawValue:
        appendASCIIByte(0x2E, &output)
        output.appendIdentifierEscaped(cssSelectorRecordSerializingValue(record, storage))
    case M.ClassPrefix.rawValue:
        appendASCIIByte(0x2E, &output)
        output.appendIdentifierEscaped(cssSelectorRecordSerializingValue(record, storage))
        appendASCIIByte(0x2A, &output)
    case M.ForgivingUnknown.rawValue, M.ForgivingUnknownNestContaining.rawValue:
        appendAtomRaw(storage.atomAt(record.primaryIndex), &output)
    case M.PseudoClass.rawValue:
        appendASCII(pseudoClassSelectorText(record.pseudoType), &output)
        switch record.pseudoType {
        case PC.Host.rawValue:
            if let sublist = cssSelectorRecordSublist(record, storage) {
                appendASCIIByte(0x28, &output)
                serializeCSSSelectorStorage(sublist, &output)
                appendASCIIByte(0x29, &output)
            }
        case PC.Lang.rawValue:
            appendASCIIByte(0x28, &output)
            if record.auxIndex != WebCore.CSSSelectorRecord.noIndex {
                let payload = storage.rarePayloadAt(record.auxIndex)
                let count = UInt32(record.listCount)
                var item: UInt32 = 0
                while item < count {
                    if item > 0 {
                        appendASCII(", ", &output)
                    }
                    let itemIndex = payload.listOffset &+ item
                    let ident = storage.atomAt(itemIndex)
                    if storage.intItemAt(itemIndex) != 0 {
                        appendCSSStringEscaped(ident, &output)
                    } else {
                        output.appendIdentifierEscaped(ident)
                    }
                    item &+= 1
                }
            }
            appendASCIIByte(0x29, &output)
        case PC.NthChild.rawValue, PC.NthLastChild.rawValue:
            appendASCIIByte(0x28, &output)
            appendNthChildAnPlusB(record, storage, &output)
            if let sublist = cssSelectorRecordSublist(record, storage) {
                appendASCII(" of ", &output)
                serializeCSSSelectorStorage(sublist, &output)
            }
            appendASCIIByte(0x29, &output)
        case PC.Dir.rawValue, PC.NthOfType.rawValue, PC.NthLastOfType.rawValue:
            appendASCIIByte(0x28, &output)
            appendAtomRaw(cssSelectorRecordArgument(record, storage), &output)
            appendASCIIByte(0x29, &output)
        case PC.Has.rawValue, PC.Is.rawValue, PC.Not.rawValue, PC.Where.rawValue, PC.WebKitAny.rawValue:
            appendASCIIByte(0x28, &output)
            if let sublist = cssSelectorRecordSublist(record, storage) {
                serializeCSSSelectorStorage(sublist, &output)
            }
            appendASCIIByte(0x29, &output)
        case PC.State.rawValue:
            appendASCIIByte(0x28, &output)
            output.appendIdentifierEscaped(cssSelectorRecordArgument(record, storage))
            appendASCIIByte(0x29, &output)
        case PC.Heading.rawValue:
            if record.listCount > 0 && record.auxIndex != WebCore.CSSSelectorRecord.noIndex {
                let payload = storage.rarePayloadAt(record.auxIndex)
                appendASCIIByte(0x28, &output)
                let count = UInt32(record.listCount)
                var item: UInt32 = 0
                while item < count {
                    if item > 0 {
                        appendASCII(", ", &output)
                    }
                    appendInt32Decimal(storage.intItemAt(payload.listOffset &+ item), &output)
                    item &+= 1
                }
                appendASCIIByte(0x29, &output)
            }
        case PC.ActiveViewTransitionType.rawValue:
            appendASCIIByte(0x28, &output)
            if record.auxIndex != WebCore.CSSSelectorRecord.noIndex {
                let payload = storage.rarePayloadAt(record.auxIndex)
                let count = UInt32(record.listCount)
                var item: UInt32 = 0
                while item < count {
                    if item > 0 {
                        appendASCII(", ", &output)
                    }
                    output.appendIdentifierEscaped(storage.atomAt(payload.listOffset &+ item))
                    item &+= 1
                }
            }
            appendASCIIByte(0x29, &output)
        default:
            break
        }
    case M.PseudoElement.rawValue:
        let cue = UInt8(WebCore.CSSParserSwiftCuePseudoElement)
        if cue != UInt8(WebCore.CSSParserSwiftNoPseudoElement) && record.pseudoType == cue {
            appendASCII("::cue", &output)
            if let sublist = cssSelectorRecordSublist(record, storage) {
                appendASCIIByte(0x28, &output)
                serializeCSSSelectorStorage(sublist, &output)
                appendASCIIByte(0x29, &output)
            }
            return
        }
        switch record.pseudoType {
        case PE.Slotted.rawValue:
            appendASCII("::slotted(", &output)
            if let sublist = cssSelectorRecordSublist(record, storage) {
                serializeCSSSelectorStorage(sublist, &output)
            }
            appendASCIIByte(0x29, &output)
        case PE.Highlight.rawValue, PE.ViewTransitionGroup.rawValue, PE.ViewTransitionImagePair.rawValue,
            PE.ViewTransitionOld.rawValue, PE.ViewTransitionNew.rawValue:
            appendASCII("::", &output)
            appendAtomRaw(cssSelectorRecordSerializingValue(record, storage), &output)
            appendASCIIByte(0x28, &output)
            if record.auxIndex != WebCore.CSSSelectorRecord.noIndex {
                let payload = storage.rarePayloadAt(record.auxIndex)
                let count = UInt32(record.listCount)
                var item: UInt32 = 0
                while item < count {
                    if item > 0 {
                        appendASCIIByte(0x2E, &output)
                    }
                    let nameOrClass = storage.atomAt(payload.listOffset &+ item)
                    if nameOrClass.isEmpty() {
                        appendASCIIByte(0x2A, &output)
                    } else {
                        output.appendIdentifierEscaped(nameOrClass)
                    }
                    item &+= 1
                }
            }
            appendASCIIByte(0x29, &output)
        case PE.Part.rawValue:
            appendASCII("::part(", &output)
            if record.auxIndex != WebCore.CSSSelectorRecord.noIndex {
                let payload = storage.rarePayloadAt(record.auxIndex)
                let count = UInt32(record.listCount)
                var item: UInt32 = 0
                while item < count {
                    if item > 0 {
                        appendASCIIByte(0x20, &output)
                    }
                    output.appendIdentifierEscaped(storage.atomAt(payload.listOffset &+ item))
                    item &+= 1
                }
            }
            appendASCIIByte(0x29, &output)
        case PE.Picker.rawValue:
            appendASCII("::picker(", &output)
            if record.listCount > 0 && record.auxIndex != WebCore.CSSSelectorRecord.noIndex {
                let payload = storage.rarePayloadAt(record.auxIndex)
                appendAtomRaw(storage.atomAt(payload.listOffset), &output)
            }
            appendASCIIByte(0x29, &output)
        default:
            appendASCII("::", &output)
            output.appendIdentifierEscaped(cssSelectorRecordSerializingValue(record, storage))
        }
    case M.Exact.rawValue, M.Set.rawValue, M.List.rawValue, M.Hyphen.rawValue,
        M.Contain.rawValue, M.Begin.rawValue, M.End.rawValue:
        appendASCIIByte(0x5B, &output)
        let attr = storage.qnameAt(record.primaryIndex)
        let prefix = WebCore.qualifiedNamePrefixCopy(attr)
        if !prefix.isEmpty() {
            appendIdentifierOrStar(prefix, &output)
            appendASCIIByte(0x7C, &output)
        }
        appendIdentifierOrStar(WebCore.qualifiedNameLocalNameCopy(attr), &output)
        if record.match == M.Set.rawValue {
            appendASCIIByte(0x5D, &output)
        } else {
            switch record.match {
            case M.Exact.rawValue: appendASCIIByte(0x3D, &output)
            case M.List.rawValue: appendASCII("~=", &output)
            case M.Hyphen.rawValue: appendASCII("|=", &output)
            case M.Begin.rawValue: appendASCII("^=", &output)
            case M.End.rawValue: appendASCII("$=", &output)
            case M.Contain.rawValue: appendASCII("*=", &output)
            default: break
            }
            appendCSSStringEscaped(cssSelectorRecordSerializingValue(record, storage), &output)
            switch record.attributeMatchType {
            case WebCore.CSSSelector.AttributeMatchType.CaseInsensitive.rawValue:
                appendASCII(" i]", &output)
            case WebCore.CSSSelector.AttributeMatchType.CaseSensitive.rawValue:
                appendASCII(" s]", &output)
            default:
                appendASCIIByte(0x5D, &output)
            }
        }
    case M.PagePseudoClass.rawValue:
        switch record.pseudoType {
        case WebCore.CSSSelector.PagePseudoClass.First.rawValue:
            appendASCII(":first", &output)
        case WebCore.CSSSelector.PagePseudoClass.Left.rawValue:
            appendASCII(":left", &output)
        case WebCore.CSSSelector.PagePseudoClass.Right.rawValue:
            appendASCII(":right", &output)
        default:
            break
        }
    default:
        break
    }
}

private func appendNestingRelativeSeparator(_ relation: UInt8, _ output: inout WebCore.CSSStringBuilderFacade) {
    switch relation {
    case WebCore.CSSSelector.Relation.Child.rawValue:
        appendASCII("> ", &output)
    case WebCore.CSSSelector.Relation.DirectAdjacent.rawValue:
        appendASCII("+ ", &output)
    case WebCore.CSSSelector.Relation.IndirectAdjacent.rawValue:
        appendASCII("~ ", &output)
    default:
        break
    }
}

private func appendCombinatorSeparator(
    _ relation: UInt8,
    stripLeadingSpace: Bool,
    _ output: inout WebCore.CSSStringBuilderFacade
) {
    switch relation {
    case WebCore.CSSSelector.Relation.DescendantSpace.rawValue:
        if !stripLeadingSpace {
            appendASCIIByte(0x20, &output)
        }
    case WebCore.CSSSelector.Relation.Child.rawValue:
        appendASCII(stripLeadingSpace ? "> " : " > ", &output)
    case WebCore.CSSSelector.Relation.DirectAdjacent.rawValue:
        appendASCII(stripLeadingSpace ? "+ " : " + ", &output)
    case WebCore.CSSSelector.Relation.IndirectAdjacent.rawValue:
        appendASCII(stripLeadingSpace ? "~ " : " ~ ", &output)
    default:
        // ShadowDescendant, ShadowPartDescendant, ShadowSlotted serialize without a space.
        break
    }
}

/// Serializes the complex selector starting at `startIndex` in `storage`, returning the next complex start index.
@discardableResult
func serializeCSSComplexSelector(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    startIndex: UInt32,
    _ output: inout WebCore.CSSStringBuilderFacade
) -> UInt32 {
    let complexEnd = Int(cssSelectorComplexEndIndex(storage, startIndex: startIndex))
    let start = Int(startIndex)
    guard start < complexEnd else {
        return UInt32(complexEnd)
    }

    let matchTag = WebCore.CSSSelector.Match.Tag.rawValue
    let matchHasScope = WebCore.CSSSelector.Match.HasScope.rawValue
    let relSubselector = WebCore.CSSSelector.Relation.Subselector.rawValue
    let flagImplicit = WebCore.CSSSelectorRecord.flagIsImplicit
    let flagFirst = WebCore.CSSSelectorRecord.flagIsFirstInComplex
    let flagNamespaceTag = WebCore.CSSSelectorRecord.flagTagIsForNamespaceRule

    var compounds = CompoundSliceBuffer()
    var cStart = start
    while cStart < complexEnd {
        var idx = cStart
        var hitHasScope = false
        var hitImplicit = false
        while true {
            let rec = storage.recordAt(UInt32(idx))
            if (rec.flags & flagImplicit) != 0 {
                hitImplicit = true
                break
            }
            if rec.match == matchHasScope {
                hitHasScope = true
                break
            }
            if rec.relation != relSubselector || (rec.flags & flagFirst) != 0 || idx &+ 1 >= complexEnd {
                break
            }
            idx &+= 1
        }
        if hitHasScope {
            if compounds.isEmpty {
                return UInt32(complexEnd)
            }
            compounds.push(
                CompoundSlice(
                    start: idx,
                    endExclusive: idx,
                    tagAtCompoundStart: false,
                    stripLeadingSpaceFromRightSeparator: true,
                    relationToLeft: 0,
                    hasLeftCompound: false
                )
            )
            break
        }
        let startRec = storage.recordAt(UInt32(cStart))
        let tagAtStart = startRec.match == matchTag && (startRec.flags & flagNamespaceTag) == 0
        let endExclusive = hitImplicit ? idx : (idx &+ 1)
        let endRec = storage.recordAt(UInt32(idx))
        let hasLeft = (endRec.flags & flagFirst) == 0 && (idx &+ 1) < complexEnd
        compounds.push(
            CompoundSlice(
                start: cStart,
                endExclusive: endExclusive,
                tagAtCompoundStart: tagAtStart,
                stripLeadingSpaceFromRightSeparator: hitImplicit,
                relationToLeft: endRec.relation,
                hasLeftCompound: hasLeft
            )
        )
        if !hasLeft {
            break
        }
        cStart = idx &+ 1
    }

    guard !compounds.isEmpty else {
        return UInt32(complexEnd)
    }

    let leftmost = compounds[compounds.count &- 1]
    if !leftmost.hasLeftCompound {
        appendNestingRelativeSeparator(leftmost.relationToLeft, &output)
    }

    var k = compounds.count
    while k > 0 {
        k &-= 1
        let slice = compounds[k]
        if slice.tagAtCompoundStart {
            serializeTagQName(storage.recordAt(UInt32(slice.start)), storage, &output)
        }
        var i = slice.start
        while i < slice.endExclusive {
            let rec = storage.recordAt(UInt32(i))
            if rec.match != matchTag {
                serializeNonTagSimpleSelector(rec, storage, &output)
            }
            i &+= 1
        }
        if k > 0 {
            appendCombinatorSeparator(
                compounds[k &- 1].relationToLeft,
                stripLeadingSpace: slice.stripLeadingSpaceFromRightSeparator,
                &output
            )
        }
    }

    return UInt32(complexEnd)
}

/// Serializes all comma-separated complex selectors in `storage` (`CSSSelectorList::buildSelectorsText`).
func serializeCSSSelectorStorage(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ output: inout WebCore.CSSStringBuilderFacade
) {
    let count = storage.recordCount()
    var index: UInt32 = 0
    var first = true
    while index < count {
        if !first {
            appendASCII(", ", &output)
        }
        first = false
        index = serializeCSSComplexSelector(storage, startIndex: index, &output)
    }
}

private func serializeComplexSelectorInSpan(
    _ records: Span<WebCore.CSSSelectorRecord>,
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    startIndex: Int,
    _ output: inout WebCore.CSSStringBuilderFacade
) -> Int {
    var complexEnd = startIndex
    while complexEnd < records.count {
        let flags = records[complexEnd].flags
        complexEnd &+= 1
        if (flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0 {
            break
        }
    }
    guard startIndex < complexEnd else {
        return complexEnd
    }

    let matchTag = WebCore.CSSSelector.Match.Tag.rawValue
    let matchHasScope = WebCore.CSSSelector.Match.HasScope.rawValue
    let relSubselector = WebCore.CSSSelector.Relation.Subselector.rawValue
    let flagImplicit = WebCore.CSSSelectorRecord.flagIsImplicit
    let flagFirst = WebCore.CSSSelectorRecord.flagIsFirstInComplex
    let flagNamespaceTag = WebCore.CSSSelectorRecord.flagTagIsForNamespaceRule

    var compounds = CompoundSliceBuffer()
    var cStart = startIndex
    while cStart < complexEnd {
        var idx = cStart
        var hitHasScope = false
        var hitImplicit = false
        while true {
            let rec = records[idx]
            if (rec.flags & flagImplicit) != 0 {
                hitImplicit = true
                break
            }
            if rec.match == matchHasScope {
                hitHasScope = true
                break
            }
            if rec.relation != relSubselector || (rec.flags & flagFirst) != 0 || idx &+ 1 >= complexEnd {
                break
            }
            idx &+= 1
        }
        if hitHasScope {
            if compounds.isEmpty {
                return complexEnd
            }
            compounds.push(
                CompoundSlice(
                    start: idx,
                    endExclusive: idx,
                    tagAtCompoundStart: false,
                    stripLeadingSpaceFromRightSeparator: true,
                    relationToLeft: 0,
                    hasLeftCompound: false
                )
            )
            break
        }
        let startRec = records[cStart]
        let tagAtStart = startRec.match == matchTag && (startRec.flags & flagNamespaceTag) == 0
        let endExclusive = hitImplicit ? idx : (idx &+ 1)
        let endRec = records[idx]
        let hasLeft = (endRec.flags & flagFirst) == 0 && (idx &+ 1) < complexEnd
        compounds.push(
            CompoundSlice(
                start: cStart,
                endExclusive: endExclusive,
                tagAtCompoundStart: tagAtStart,
                stripLeadingSpaceFromRightSeparator: hitImplicit,
                relationToLeft: endRec.relation,
                hasLeftCompound: hasLeft
            )
        )
        if !hasLeft {
            break
        }
        cStart = idx &+ 1
    }

    guard !compounds.isEmpty else {
        return complexEnd
    }

    let leftmost = compounds[compounds.count &- 1]
    if !leftmost.hasLeftCompound {
        appendNestingRelativeSeparator(leftmost.relationToLeft, &output)
    }

    var k = compounds.count
    while k > 0 {
        k &-= 1
        let slice = compounds[k]
        if slice.tagAtCompoundStart {
            serializeTagQName(records[slice.start], storage, &output)
        }
        var i = slice.start
        while i < slice.endExclusive {
            let rec = records[i]
            if rec.match != matchTag {
                serializeNonTagSimpleSelector(rec, storage, &output)
            }
            i &+= 1
        }
        if k > 0 {
            appendCombinatorSeparator(
                compounds[k &- 1].relationToLeft,
                stripLeadingSpace: slice.stripLeadingSpaceFromRightSeparator,
                &output
            )
        }
    }

    return complexEnd
}

/// Appends the canonical CSS serialization of `records` into `output`.
func serializeCSSSelectorRecords(
    _ records: Span<WebCore.CSSSelectorRecord>,
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ output: inout WebCore.CSSStringBuilderFacade,
    singleComplex: Bool = false
) {
    guard !records.isEmpty else {
        return
    }
    if singleComplex {
        _ = serializeComplexSelectorInSpan(records, storage, startIndex: 0, &output)
        return
    }
    var index = 0
    var first = true
    while index < records.count {
        if !first {
            appendASCII(", ", &output)
        }
        first = false
        index = serializeComplexSelectorInSpan(records, storage, startIndex: index, &output)
    }
}

/// Visits simple selectors starting at `startIndex` in breadth-first order (`CSSSelector::visitSimpleSelectors`),
/// stopping early and returning `true` if `predicate` returns `true`.
func cssSelectorVisitSimpleSelectors(
    _ storage: WebCore.CSSSelectorListStorage,
    startIndex: UInt32,
    visitFunctionalPseudoClasses: Bool = false,
    visitOnlySubject: Bool = false,
    _ predicate: (WebCore.CSSSelectorListStorage, UInt32, WebCore.CSSSelectorRecord) -> Bool
) -> Bool {
    guard startIndex < storage.recordCount() else {
        return false
    }
    let relSubselector = WebCore.CSSSelector.Relation.Subselector.rawValue
    let flagFirst = WebCore.CSSSelectorRecord.flagIsFirstInComplex

    var queue: [(storage: WebCore.CSSSelectorListStorage, index: UInt32)] = []
    queue.reserveCapacity(8)
    queue.append((storage, startIndex))
    var head = 0
    while head < queue.count {
        let entry = queue[head]
        head &+= 1
        let currentStorage = entry.storage
        let currentIndex = entry.index
        guard currentIndex < currentStorage.recordCount() else {
            continue
        }
        let record = currentStorage.recordAt(currentIndex)
        if predicate(currentStorage, currentIndex, record) {
            return true
        }
        if visitFunctionalPseudoClasses, let sublist = cssSelectorRecordSublist(record, currentStorage) {
            let subCount = sublist.recordCount()
            var subStart: UInt32 = 0
            while subStart < subCount {
                queue.append((sublist, subStart))
                subStart = cssSelectorComplexEndIndex(sublist, startIndex: subStart)
            }
        }
        if (record.flags & flagFirst) == 0 && (currentIndex &+ 1) < currentStorage.recordCount() {
            if record.relation == relSubselector || !visitOnlySubject {
                queue.append((currentStorage, currentIndex &+ 1))
            }
        }
    }
    return false
}

/// Checks whether the top-level complex selector starting at `startIndex` contains `:scope` (`CSSSelector::hasScope()`).
func cssSelectorStorageHasScope(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ startIndex: UInt32
) -> Bool {
    let count = storage.recordCount()
    let matchPseudoClass = WebCore.CSSSelector.Match.PseudoClass.rawValue
    let pseudoScope = WebCore.CSSSelectorPseudoClass.Scope.rawValue
    var index = startIndex
    while index < count {
        let record = storage.recordAt(index)
        if record.match == matchPseudoClass && record.pseudoType == pseudoScope {
            return true
        }
        let isFirst = (record.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0
        index &+= 1
        if isFirst {
            break
        }
    }
    return false
}

/// Returns `true` if the complex selector at `startIndex` or any nested sublist contains a pseudo-element
/// (`complexSelectorCanMatchPseudoElement`).
func cssSelectorComplexCanMatchPseudoElement(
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
        if let sublist = cssSelectorRecordSublist(record, storage) {
            let subCount = sublist.recordCount()
            var subStart: UInt32 = 0
            while subStart < subCount {
                if cssSelectorComplexCanMatchPseudoElement(sublist, startIndex: subStart) {
                    return true
                }
                subStart = cssSelectorComplexEndIndex(sublist, startIndex: subStart)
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

/// Returns `true` if the subject compound of the complex selector at `startIndex` matches an element-backed
/// pseudo-element and no non-element-backed pseudo-element (`complexSelectorMatchesElementBackedPseudoElement`).
func cssSelectorComplexMatchesElementBackedPseudoElement(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    startIndex: UInt32
) -> Bool {
    typealias PE = WebCore.CSSSelectorPseudoElement
    let count = storage.recordCount()
    let matchPseudoElement = WebCore.CSSSelector.Match.PseudoElement.rawValue
    let relSubselector = WebCore.CSSSelector.Relation.Subselector.rawValue

    var result = false
    var index = startIndex
    while index < count {
        let record = storage.recordAt(index)
        if record.match == matchPseudoElement {
            let isBacked =
                record.pseudoType == PE.Slotted.rawValue
                || record.pseudoType == PE.Part.rawValue
                || record.pseudoType == PE.Picker.rawValue
                || record.pseudoType == PE.UserAgentPart.rawValue
                || record.pseudoType == PE.UserAgentPartLegacyAlias.rawValue
            if !isBacked {
                return false
            }
            result = true
        }
        if record.relation != relSubselector || (record.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0 {
            break
        }
        index &+= 1
    }
    return result
}

private func storageHasExplicitNestingParent(_ storage: borrowing WebCore.CSSSelectorListStorage) -> Bool {
    let count = storage.recordCount()
    let nestingParent = WebCore.CSSSelector.Match.NestingParent.rawValue
    let forgivingNest = WebCore.CSSSelector.Match.ForgivingUnknownNestContaining.rawValue
    var index: UInt32 = 0
    while index < count {
        let record = storage.recordAt(index)
        if record.match == nestingParent || record.match == forgivingNest {
            return true
        }
        if let sublist = cssSelectorRecordSublist(record, storage),
            storageHasExplicitNestingParent(sublist)
        {
            return true
        }
        index &+= 1
    }
    return false
}

private func storageHasExplicitScope(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ startIndex: UInt32
) -> Bool {
    let count = storage.recordCount()
    let matchPseudoClass = WebCore.CSSSelector.Match.PseudoClass.rawValue
    let pseudoScope = WebCore.CSSSelectorPseudoClass.Scope.rawValue
    var index = startIndex
    while index < count {
        let record = storage.recordAt(index)
        if record.match == matchPseudoClass && record.pseudoType == pseudoScope {
            return true
        }
        if let sublist = cssSelectorRecordSublist(record, storage) {
            let subCount = sublist.recordCount()
            var subStart: UInt32 = 0
            while subStart < subCount {
                if storageHasExplicitScope(sublist, subStart) {
                    return true
                }
                subStart = cssSelectorComplexEndIndex(sublist, startIndex: subStart)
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

@_expose(Cxx)
func cssSelectorStorageQuery(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ kind: UInt8,
    _ startIndex: UInt32
) -> UInt32 {
        switch kind {
        case 0:
            return cssSelectorComputeComplexSpecificity(
                storage,
                startIndex: startIndex,
                ignorePseudoElement: false
            )
            .specificity
        case 1:
            return storageHasExplicitNestingParent(storage) ? 1 : 0
        case 2:
            return complexHasExplicitNestingParent(storage, startIndex) ? 1 : 0
        case 3:
            return cssSelectorHashStorage(storage)
        case 4:
            return hasSelectorFilterMakeKeyForStorage(storage, startIndex)
        case 5:
            return storageHasExplicitScope(storage, startIndex) ? 1 : 0
        case 6...9:
            return selectorCheckerDetermineLinkMatchTypeWithScope(
                storage,
                startIndex: startIndex,
                scopingRootLinkMatchType: UInt32(kind &- 6)
            )
        case 10:
            return cssSelectorComplexMatchesElementBackedPseudoElement(storage, startIndex: startIndex) ? 1 : 0
        case 11:
            let matchPseudoClass = WebCore.CSSSelector.Match.PseudoClass.rawValue
            let pseudoScope = WebCore.CSSSelectorPseudoClass.Scope.rawValue
            let found = cssSelectorVisitSimpleSelectors(storage, startIndex: startIndex) { _, _, rec in
                rec.match == matchPseudoClass && rec.pseudoType == pseudoScope
            }
            return found ? 1 : 0
        case 12:
            guard startIndex < storage.recordCount() else {
                return 0
            }
            let rec = storage.recordAt(startIndex)
            let isHost =
                rec.match == WebCore.CSSSelector.Match.PseudoClass.rawValue
                && rec.pseudoType == WebCore.CSSSelectorPseudoClass.Host.rawValue
            return isHost ? 1 : 0
        case 13:
            let count = storage.recordCount()
            guard startIndex < count else { return 0 }
            let rel = WebCore.CSSSelector.Relation.self
            let pc = WebCore.CSSSelectorPseudoClass.self
            let matchPC = WebCore.CSSSelector.Match.PseudoClass.rawValue
            var canJIT: UInt32 = 2
            var state: UInt8 = 0
            var i = startIndex
            while i < count {
                let r = storage.recordAt(i)
                if r.match == matchPC,
                    r.pseudoType == pc.Is.rawValue || r.pseudoType == pc.Not.rawValue
                        || r.pseudoType == pc.Where.rawValue || r.pseudoType == pc.WebKitAny.rawValue
                        || r.pseudoType == pc.Has.rawValue
                {
                    canJIT = 0
                }
                if (r.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0 {
                    break
                }
                let rv = r.relation
                if rv == rel.DirectAdjacent.rawValue || rv == rel.IndirectAdjacent.rawValue {
                    canJIT = 0
                }
                let sibOrSubj = state == 0 || state == 3 || state == 4 || state >= 7
                if rv == rel.DescendantSpace.rawValue {
                    state = 2
                } else if rv == rel.Child.rawValue {
                    state = sibOrSubj ? 1 : 2
                } else if rv == rel.IndirectAdjacent.rawValue || rv == rel.DirectAdjacent.rawValue {
                    state = sibOrSubj ? ((state == 0 && rv == rel.DirectAdjacent.rawValue) ? 3 : 4) : (state == 1 ? 5 : 6)
                } else if rv == rel.ShadowDescendant.rawValue || rv == rel.ShadowPartDescendant.rawValue {
                    state = 7
                } else if rv == rel.ShadowSlotted.rawValue {
                    state = 8
                }
                i &+= 1
            }
            let kindBits: UInt32 = state == 2 ? 1 : ((state == 3 || state == 4) ? 2 : ((state == 5 || state == 6) ? 3 : 0))
            return 1 | canJIT | (kindBits << 2)
        case 14:
            let count = storage.recordCount()
            var complexes: UInt32 = 0
            var i: UInt32 = 0
            while i < count {
                if (storage.recordAt(i).flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0 {
                    complexes &+= 1
                }
                i &+= 1
            }
            return complexes
        default:
            return 0
        }
}

/// Comparison mode matching `WebCore::ComplexSelectorsEqualMode`.
enum CSSComplexSelectorsEqualMode: UInt8 {
    case full = 0
    case ignoreNonElementBackedPseudoElements = 1
}

private func qualifiedNamesEqual(
    _ lhs: borrowing WebCore.QualifiedName,
    _ rhs: borrowing WebCore.QualifiedName
) -> Bool {
    guard WebCore.qualifiedNamePrefixCopy(lhs) == WebCore.qualifiedNamePrefixCopy(rhs) else {
        return false
    }
    guard WebCore.qualifiedNameLocalNameCopy(lhs) == WebCore.qualifiedNameLocalNameCopy(rhs) else {
        return false
    }
    return WebCore.qualifiedNameNamespaceURICopy(lhs) == WebCore.qualifiedNameNamespaceURICopy(rhs)
}

private func shouldSkipForEqualMode(
    _ record: WebCore.CSSSelectorRecord,
    mode: CSSComplexSelectorsEqualMode
) -> Bool {
    guard mode == .ignoreNonElementBackedPseudoElements,
        record.match == WebCore.CSSSelector.Match.PseudoElement.rawValue
    else {
        return false
    }
    guard record.pseudoType <= WebCore.CSSSelectorPseudoElement.WebKitUnknown.rawValue,
        let pseudo = WebCore.CSSSelectorPseudoElement(rawValue: record.pseudoType)
    else {
        return true
    }
    return !WebCore.isElementBackedPseudoElement(pseudo)
}

/// Structural simple-selector equality (`CSSSelector::simpleSelectorEqual`).
func cssSelectorSimpleSelectorsEqual(
    _ storageA: borrowing WebCore.CSSSelectorListStorage,
    _ indexA: UInt32,
    _ storageB: borrowing WebCore.CSSSelectorListStorage,
    _ indexB: UInt32
) -> Bool {
    let recA = storageA.recordAt(indexA)
    let recB = storageB.recordAt(indexB)

    let comparedFlagMask =
        WebCore.CSSSelectorRecord.flagTagIsForNamespaceRule | WebCore.CSSSelectorRecord.flagIsImplicit
    guard recA.match == recB.match,
        recA.pseudoType == recB.pseudoType,
        recA.attributeMatchType == recB.attributeMatchType,
        (recA.flags & comparedFlagMask) == (recB.flags & comparedFlagMask)
    else {
        return false
    }

    if recA.match == WebCore.CSSSelector.Match.Tag.rawValue {
        return qualifiedNamesEqual(storageA.qnameAt(recA.primaryIndex), storageB.qnameAt(recB.primaryIndex))
    }

    if cssSelectorIsAttributeMatch(recA.match) {
        return qualifiedNamesEqual(storageA.qnameAt(recA.primaryIndex), storageB.qnameAt(recB.primaryIndex))
            && storageA.atomAt(recA.auxIndex) == storageB.atomAt(recB.auxIndex)
    }

    let hasRareA = recA.auxIndex != WebCore.CSSSelectorRecord.noIndex
    let hasRareB = recB.auxIndex != WebCore.CSSSelectorRecord.noIndex
    guard hasRareA == hasRareB else {
        return false
    }
    guard storageA.atomAt(recA.primaryIndex) == storageB.atomAt(recB.primaryIndex) else {
        return false
    }
    guard hasRareA else {
        return true
    }

    let payA = storageA.rarePayloadAt(recA.auxIndex)
    let payB = storageB.rarePayloadAt(recB.auxIndex)
    guard storageA.atomAt(payA.serializingValueAtom) == storageB.atomAt(payB.serializingValueAtom),
        payA.nthA == payB.nthA,
        payA.nthB == payB.nthB,
        storageA.atomAt(payA.argumentAtom) == storageB.atomAt(payB.argumentAtom),
        payA.listKind == payB.listKind,
        recA.listCount == recB.listCount
    else {
        return false
    }

    let subA = payA.sublistIndex != WebCore.CSSSelectorRecord.noIndex ? storageA.sublistAt(payA.sublistIndex) : nil
    let subB = payB.sublistIndex != WebCore.CSSSelectorRecord.noIndex ? storageB.sublistAt(payB.sublistIndex) : nil
    if !cssSelectorStoragesEqual(subA, subB) {
        return false
    }

    let itemCount = UInt32(recA.listCount)
    switch payA.listKind {
    case .None:
        return true
    case .Integers:
        var i: UInt32 = 0
        while i < itemCount {
            if storageA.intItemAt(payA.listOffset &+ i) != storageB.intItemAt(payB.listOffset &+ i) {
                return false
            }
            i &+= 1
        }
        return true
    case .Strings:
        var i: UInt32 = 0
        while i < itemCount {
            if storageA.atomAt(payA.listOffset &+ i) != storageB.atomAt(payB.listOffset &+ i) {
                return false
            }
            i &+= 1
        }
        return true
    case .Identifiers:
        var i: UInt32 = 0
        while i < itemCount {
            let offA = payA.listOffset &+ i
            let offB = payB.listOffset &+ i
            if (storageA.intItemAt(offA) != 0) != (storageB.intItemAt(offB) != 0)
                || storageA.atomAt(offA) != storageB.atomAt(offB)
            {
                return false
            }
            i &+= 1
        }
        return true
    @unknown default:
        return true
    }
}

/// Structural complex-selector equality (`WebCore::complexSelectorsEqual`).
func cssSelectorComplexSelectorsEqual(
    _ storageA: borrowing WebCore.CSSSelectorListStorage,
    _ startA: UInt32,
    _ storageB: borrowing WebCore.CSSSelectorListStorage,
    _ startB: UInt32,
    mode: CSSComplexSelectorsEqualMode = .full
) -> Bool {
    let endA = cssSelectorComplexEndIndex(storageA, startIndex: startA)
    let endB = cssSelectorComplexEndIndex(storageB, startIndex: startB)
    var aRelation = WebCore.CSSSelector.Relation.Subselector.rawValue
    var bRelation = WebCore.CSSSelector.Relation.Subselector.rawValue

    var curA: UInt32? = startA < endA ? startA : nil
    var curB: UInt32? = startB < endB ? startB : nil

    while curA != nil || curB != nil {
        if let idxA = curA {
            let recA = storageA.recordAt(idxA)
            if shouldSkipForEqualMode(recA, mode: mode) {
                aRelation = recA.relation
                curA = (idxA &+ 1 < endA) ? (idxA &+ 1) : nil
            }
        }
        if let idxB = curB {
            let recB = storageB.recordAt(idxB)
            if shouldSkipForEqualMode(recB, mode: mode) {
                bRelation = recB.relation
                curB = (idxB &+ 1 < endB) ? (idxB &+ 1) : nil
            }
        }
        guard let idxA = curA, let idxB = curB else {
            return curA == nil && curB == nil
        }
        if aRelation != bRelation {
            return false
        }
        if !cssSelectorSimpleSelectorsEqual(storageA, idxA, storageB, idxB) {
            return false
        }
        aRelation = storageA.recordAt(idxA).relation
        bRelation = storageB.recordAt(idxB).relation
        curA = (idxA &+ 1 < endA) ? (idxA &+ 1) : nil
        curB = (idxB &+ 1 < endB) ? (idxB &+ 1) : nil
    }
    return true
}

/// Structural equality of two selector list storages (`CSSSelectorList::operator==`).
func cssSelectorStoragesEqual(
    _ storageA: WebCore.CSSSelectorListStorage?,
    _ storageB: WebCore.CSSSelectorListStorage?
) -> Bool {
    let countA = storageA?.recordCount() ?? 0
    let countB = storageB?.recordCount() ?? 0
    guard countA == countB else {
        return false
    }
    guard countA > 0, let storageA, let storageB else {
        return true
    }
    var idxA: UInt32 = 0
    var idxB: UInt32 = 0
    while idxA < countA && idxB < countB {
        if !cssSelectorComplexSelectorsEqual(storageA, idxA, storageB, idxB, mode: .full) {
            return false
        }
        idxA = cssSelectorComplexEndIndex(storageA, startIndex: idxA)
        idxB = cssSelectorComplexEndIndex(storageB, startIndex: idxB)
    }
    return idxA == countA && idxB == countB
}

@inline(always)
private func mixHash(_ seed: UInt32, _ value: UInt32) -> UInt32 {
    var h = seed ^ (value &+ 0x9E37_79B9 &+ (seed &<< 6) &+ (seed &>> 2))
    h ^= h &>> 16
    return h
}

/// Computes a deterministic 32-bit structural hash of a complex selector consistent with `cssSelectorComplexSelectorsEqual`.
func cssSelectorHashComplexSelector(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ startIndex: UInt32,
    mode: CSSComplexSelectorsEqualMode = .full
) -> UInt32 {
    let endIndex = cssSelectorComplexEndIndex(storage, startIndex: startIndex)
    var hash: UInt32 = 0x811C_9DC5
    var relationToRight = WebCore.CSSSelector.Relation.Subselector.rawValue
    var index = startIndex
    while index < endIndex {
        let record = storage.recordAt(index)
        if shouldSkipForEqualMode(record, mode: mode) {
            relationToRight = record.relation
            index &+= 1
            continue
        }
        hash = mixHash(hash, UInt32(relationToRight))
        hash = mixHash(hash, UInt32(record.match))
        if record.match == WebCore.CSSSelector.Match.Tag.rawValue {
            let qname = storage.qnameAt(record.primaryIndex)
            hash = mixHash(hash, WebCore.qualifiedNamePrefixCopy(qname).existingHash())
            hash = mixHash(hash, WebCore.qualifiedNameLocalNameCopy(qname).existingHash())
            hash = mixHash(hash, WebCore.qualifiedNameNamespaceURICopy(qname).existingHash())
        } else if record.match == WebCore.CSSSelector.Match.PseudoClass.rawValue
            || record.match == WebCore.CSSSelector.Match.PseudoElement.rawValue
        {
            hash = mixHash(hash, UInt32(record.pseudoType))
        } else if cssSelectorIsAttributeMatch(record.match) {
            let qname = storage.qnameAt(record.primaryIndex)
            hash = mixHash(hash, WebCore.qualifiedNamePrefixCopy(qname).existingHash())
            hash = mixHash(hash, WebCore.qualifiedNameLocalNameCopy(qname).existingHash())
            hash = mixHash(hash, WebCore.qualifiedNameNamespaceURICopy(qname).existingHash())
            hash = mixHash(hash, storage.atomAt(record.auxIndex).existingHash())
        } else {
            hash = mixHash(hash, storage.atomAt(record.primaryIndex).existingHash())
        }
        if let sublist = cssSelectorRecordSublist(record, storage) {
            hash = mixHash(hash, cssSelectorHashStorage(sublist))
        }
        relationToRight = record.relation
        index &+= 1
    }
    return hash
}

/// Computes a deterministic 32-bit structural hash of all complex selectors in `storage`.
func cssSelectorHashStorage(_ storage: borrowing WebCore.CSSSelectorListStorage) -> UInt32 {
    let count = storage.recordCount()
    var hash: UInt32 = 0x811C_9DC5
    var index: UInt32 = 0
    while index < count {
        hash = mixHash(hash, cssSelectorHashComplexSelector(storage, index, mode: .full))
        index = cssSelectorComplexEndIndex(storage, startIndex: index)
    }
    return hash
}

/// Identifies one compound selector's simple-selector anchor inside a `CSSSelectorListStorage`.
struct CSSSelectorCompoundEntry {
    var storage: WebCore.CSSSelectorListStorage
    var recordIndex: UInt32
}

private func isNthOrDirOrStatePseudoClass(_ match: UInt8, _ pseudoType: UInt8) -> Bool {
    guard match == WebCore.CSSSelector.Match.PseudoClass.rawValue else {
        return false
    }
    typealias PC = WebCore.CSSSelectorPseudoClass
    return pseudoType == PC.NthChild.rawValue
        || pseudoType == PC.NthLastChild.rawValue
        || pseudoType == PC.NthOfType.rawValue
        || pseudoType == PC.NthLastOfType.rawValue
        || pseudoType == PC.Dir.rawValue
        || pseudoType == PC.State.rawValue
}

/// Copies a single record from `sourceStorage` at `index` into an unsealed `destStorage` with updated `relation`,
/// `continuesComplex` flag, and optional replacement sublist.
func cssSelectorCopyRecordToStorage(
    from sourceStorage: borrowing WebCore.CSSSelectorListStorage,
    index: UInt32,
    into destStorage: WebCore.CSSSelectorListStorage,
    relation: UInt8,
    continuesComplex: Bool,
    overrideSublist: WebCore.CSSSelectorListStorage? = nil,
    useOverrideSublist: Bool = false
) {
    let record = sourceStorage.recordAt(index)
    var fields = WebCore.CSSSelectorFields()
    fields.match = record.match
    fields.relation = relation
    fields.pseudoType = record.pseudoType
    fields.attributeMatchType = record.attributeMatchType

    var outFlags: UInt16 = 0
    if continuesComplex {
        outFlags |= UInt16(WebCore.CSSSelectorFields.ContinuesComplexSelector.rawValue)
    }
    if (record.flags & WebCore.CSSSelectorRecord.flagMatchLowerCase) != 0 {
        outFlags |= UInt16(WebCore.CSSSelectorFields.MatchLowerCase.rawValue)
    }
    if (record.flags & WebCore.CSSSelectorRecord.flagIsImplicit) != 0 {
        outFlags |= UInt16(WebCore.CSSSelectorFields.Implicit.rawValue)
    }
    if (record.flags & WebCore.CSSSelectorRecord.flagIsForPage) != 0 {
        outFlags |= UInt16(WebCore.CSSSelectorFields.ForPage.rawValue)
    }
    if (record.flags & WebCore.CSSSelectorRecord.flagTagIsForNamespaceRule) != 0 {
        outFlags |= UInt16(WebCore.CSSSelectorFields.TagIsForNamespaceRule.rawValue)
    }
    if (record.flags & WebCore.CSSSelectorRecord.flagIsEquivalentToClass) != 0 {
        outFlags |= UInt16(WebCore.CSSSelectorFields.EquivalentToClass.rawValue)
    }
    fields.flags = outFlags

    if record.match == WebCore.CSSSelector.Match.Tag.rawValue {
        destStorage.appendSelector(
            fields,
            WTF.AtomString(),
            sourceStorage.qnameAt(record.primaryIndex),
            WTF.AtomString(),
            0,
            0,
            nil,
            0
        )
        return
    }

    if cssSelectorIsAttributeMatch(record.match) {
        let value =
            record.auxIndex != WebCore.CSSSelectorRecord.noIndex
            ? sourceStorage.atomAt(record.auxIndex)
            : WTF.AtomString()
        destStorage.appendSelector(
            fields,
            value,
            sourceStorage.qnameAt(record.primaryIndex),
            WTF.AtomString(),
            0,
            0,
            nil,
            0
        )
        return
    }

    let serializingValue = cssSelectorRecordSerializingValue(record, sourceStorage)
    let isPseudo =
        record.match == WebCore.CSSSelector.Match.PseudoClass.rawValue
        || record.match == WebCore.CSSSelector.Match.PseudoElement.rawValue
    if !isPseudo {
        destStorage.appendSimpleSelector(fields, serializingValue)
        return
    }

    let effectiveSublist =
        useOverrideSublist ? overrideSublist : cssSelectorRecordSublist(record, sourceStorage)
    let hasListItems = record.listCount > 0 && record.auxIndex != WebCore.CSSSelectorRecord.noIndex
    let requiresFunctional =
        effectiveSublist != nil || hasListItems || isNthOrDirOrStatePseudoClass(record.match, record.pseudoType)

    if !requiresFunctional {
        destStorage.appendSimpleSelector(fields, serializingValue)
        return
    }

    let payload = sourceStorage.rarePayloadAt(record.auxIndex)
    let argument = storageAtomOrNull(sourceStorage, payload.argumentAtom)
    let nullName = sourceStorage.qnameAt(WebCore.CSSSelectorRecord.noIndex)

    switch payload.listKind {
    case .None:
        fields.list = .None
    case .Strings:
        fields.list = .Strings
    case .Identifiers:
        fields.list = .Identifiers
    case .Integers:
        fields.list = .Integers
    @unknown default:
        fields.list = .None
    }

    let itemCount = hasListItems ? UInt32(record.listCount) : 0
    destStorage.appendSelector(
        fields,
        serializingValue,
        nullName,
        argument,
        payload.nthA,
        payload.nthB,
        effectiveSublist,
        itemCount
    )

    if hasListItems {
        var i: UInt32 = 0
        while i < itemCount {
            let srcOffset = payload.listOffset &+ i
            switch payload.listKind {
            case .Integers:
                destStorage.setListItem(Int(i), WTF.AtomString(), sourceStorage.intItemAt(srcOffset))
            case .Strings:
                destStorage.setListItem(Int(i), sourceStorage.atomAt(srcOffset), 0)
            case .Identifiers:
                let quoted: Int32 = sourceStorage.intItemAt(srcOffset) != 0 ? 1 : 0
                destStorage.setListItem(Int(i), sourceStorage.atomAt(srcOffset), quoted)
            default:
                break
            }
            i &+= 1
        }
    }
}

@inline(always)
private func storageAtomOrNull(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ atomIndex: UInt32
) -> WTF.AtomString {
    atomIndex != WebCore.CSSSelectorRecord.noIndex ? storage.atomAt(atomIndex) : WTF.AtomString()
}

private func canInlineNestingParent(
    nestedStorage: borrowing WebCore.CSSSelectorListStorage,
    nestingIndex: UInt32,
    parentStorage: borrowing WebCore.CSSSelectorListStorage,
    parentComplexCount: Int
) -> Bool {
    if parentComplexCount != 1 {
        return false
    }
    if cssSelectorComplexCanMatchPseudoElement(parentStorage, startIndex: 0) {
        return false
    }
    let matchTag = WebCore.CSSSelector.Match.Tag.rawValue
    let parentHasTag = parentStorage.recordAt(cssSelectorLeftmostInCompound(parentStorage, index: 0)).match == matchTag
    let nestedHasTag =
        nestedStorage.recordAt(cssSelectorLeftmostInCompound(nestedStorage, index: nestingIndex)).match == matchTag
    if parentHasTag && nestedHasTag {
        return false
    }
    if (nestedStorage.recordAt(nestingIndex).flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0 {
        return true
    }
    let parentSubjectRightmost = cssSelectorRightmostInCompound(parentStorage, index: 0)
    return (parentStorage.recordAt(parentSubjectRightmost).flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0
}

private func makeScopePseudoSublist() -> WebCore.CSSSelectorListStorage {
    let scopeStorage = WebCore.CSSSelectorListStorage.createWithCapacities(1, 0, 0).get()
    var fields = WebCore.CSSSelectorFields()
    fields.match = WebCore.CSSSelector.Match.PseudoClass.rawValue
    fields.relation = WebCore.CSSSelector.Relation.DescendantSpace.rawValue
    fields.pseudoType = WebCore.CSSSelectorPseudoClass.Scope.rawValue
    scopeStorage.appendSimpleSelector(fields, WTF.AtomString())
    _ = WebCore.CSSSelectorList(scopeStorage)
    return scopeStorage
}

private func makeEmptyForgivingSublist() -> WebCore.CSSSelectorListStorage {
    let emptyStorage = WebCore.CSSSelectorListStorage.createWithCapacities(1, 0, 0).get()
    var fields = WebCore.CSSSelectorFields()
    fields.match = WebCore.CSSSelector.Match.ForgivingUnknown.rawValue
    fields.relation = WebCore.CSSSelector.Relation.DescendantSpace.rawValue
    emptyStorage.appendSimpleSelector(fields, WTF.AtomString())
    _ = WebCore.CSSSelectorList(emptyStorage)
    return emptyStorage
}

/// Resolves `&` nesting selectors across `nestedStorage` (`CSSSelectorParser::resolveNestingParent`).
func cssSelectorResolveNestingParent(
    nestedStorage: WebCore.CSSSelectorListStorage?,
    parentStorage: WebCore.CSSSelectorListStorage?,
    hasParentList: Bool,
    parentRuleIsScope: Bool
) -> WebCore.CSSSelectorListStorage? {
    guard let nestedStorage, nestedStorage.recordCount() > 0 else {
        return nil
    }

    let matchNesting = WebCore.CSSSelector.Match.NestingParent.rawValue
    let parentRecordCount = Int(parentStorage?.recordCount() ?? 0)
    let parentComplexCount = parentStorage.map { cssSelectorComplexSelectorCount($0) } ?? 0

    // Precompute exact output capacity.
    let nestedCount = nestedStorage.recordCount()
    var totalRecords = 0
    var scanIdx: UInt32 = 0
    while scanIdx < nestedCount {
        let rec = nestedStorage.recordAt(scanIdx)
        if rec.match == matchNesting && hasParentList && !parentRuleIsScope,
            let parentStorage,
            canInlineNestingParent(
                nestedStorage: nestedStorage,
                nestingIndex: scanIdx,
                parentStorage: parentStorage,
                parentComplexCount: parentComplexCount
            )
        {
            totalRecords &+= parentRecordCount
        } else {
            totalRecords &+= 1
        }
        scanIdx &+= 1
    }

    guard totalRecords > 0 else {
        return nil
    }

    let resultStorage = WebCore.CSSSelectorListStorage.createWithCapacities(totalRecords, 0, 0).get()
    let nullName = nestedStorage.qnameAt(WebCore.CSSSelectorRecord.noIndex)

    var complexStart: UInt32 = 0
    while complexStart < nestedCount {
        let complexEnd = cssSelectorComplexEndIndex(nestedStorage, startIndex: complexStart)
        var continuesComplex = false
        var idx = complexStart
        while idx < complexEnd {
            let rec = nestedStorage.recordAt(idx)
            if rec.match == matchNesting {
                if hasParentList && !parentRuleIsScope {
                    if let parentStorage,
                        canInlineNestingParent(
                            nestedStorage: nestedStorage,
                            nestingIndex: idx,
                            parentStorage: parentStorage,
                            parentComplexCount: parentComplexCount
                        )
                    {
                        let pEnd = parentStorage.recordCount()
                        var pIdx: UInt32 = 0
                        while pIdx < pEnd {
                            let isLastParentRecord = (pIdx &+ 1 == pEnd)
                            let rel = isLastParentRecord ? rec.relation : parentStorage.recordAt(pIdx).relation
                            cssSelectorCopyRecordToStorage(
                                from: parentStorage,
                                index: pIdx,
                                into: resultStorage,
                                relation: rel,
                                continuesComplex: continuesComplex
                            )
                            continuesComplex = true
                            pIdx &+= 1
                        }
                    } else {
                        let isSublist = parentStorage ?? makeEmptyForgivingSublist()
                        var fields = WebCore.CSSSelectorFields()
                        fields.match = WebCore.CSSSelector.Match.PseudoClass.rawValue
                        fields.relation = rec.relation
                        fields.pseudoType = WebCore.CSSSelectorPseudoClass.Is.rawValue
                        if continuesComplex {
                            fields.flags = UInt16(WebCore.CSSSelectorFields.ContinuesComplexSelector.rawValue)
                        }
                        resultStorage.appendSelector(
                            fields,
                            WTF.AtomString(),
                            nullName,
                            WTF.AtomString(),
                            0,
                            0,
                            isSublist,
                            0
                        )
                        continuesComplex = true
                    }
                } else {
                    let scopeSublist = makeScopePseudoSublist()
                    var fields = WebCore.CSSSelectorFields()
                    fields.match = WebCore.CSSSelector.Match.PseudoClass.rawValue
                    fields.relation = rec.relation
                    fields.pseudoType = WebCore.CSSSelectorPseudoClass.Where.rawValue
                    if continuesComplex {
                        fields.flags = UInt16(WebCore.CSSSelectorFields.ContinuesComplexSelector.rawValue)
                    }
                    resultStorage.appendSelector(
                        fields,
                        WTF.AtomString(),
                        nullName,
                        WTF.AtomString(),
                        0,
                        0,
                        scopeSublist,
                        0
                    )
                    continuesComplex = true
                }
            } else {
                var resolvedSublist: WebCore.CSSSelectorListStorage?
                var replaceSublist = false
                if let sub = cssSelectorRecordSublist(rec, nestedStorage),
                    storageHasExplicitNestingParent(sub)
                {
                    resolvedSublist = cssSelectorResolveNestingParent(
                        nestedStorage: sub,
                        parentStorage: parentStorage,
                        hasParentList: hasParentList,
                        parentRuleIsScope: parentRuleIsScope
                    )
                    replaceSublist = true
                }
                cssSelectorCopyRecordToStorage(
                    from: nestedStorage,
                    index: idx,
                    into: resultStorage,
                    relation: rec.relation,
                    continuesComplex: continuesComplex,
                    overrideSublist: resolvedSublist,
                    useOverrideSublist: replaceSublist
                )
                continuesComplex = true
            }
            idx &+= 1
        }
        complexStart = complexEnd
    }

    _ = WebCore.CSSSelectorList(resultStorage)
    return resultStorage
}

func complexHasExplicitNestingParent(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ startIndex: UInt32
) -> Bool {
    let count = storage.recordCount()
    let nestingParent = WebCore.CSSSelector.Match.NestingParent.rawValue
    let forgivingNest = WebCore.CSSSelector.Match.ForgivingUnknownNestContaining.rawValue
    var index = startIndex
    while index < count {
        let record = storage.recordAt(index)
        if record.match == nestingParent || record.match == forgivingNest {
            return true
        }
        if let sublist = cssSelectorRecordSublist(record, storage),
            storageHasExplicitNestingParent(sublist)
        {
            return true
        }
        let isFirst = (record.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0
        index &+= 1
        if isFirst {
            break
        }
    }
    return false
}

/// Copies one complex selector (`maxCount == 0`) or whole complex selectors up to `maxCount` components
/// starting at `start` from `source` into `destination`, seals `destination`, and returns the next record index.
@_expose(Cxx)
func cssSelectorSliceStorage(
    _ source: borrowing WebCore.CSSSelectorListStorage,
    _ destination: borrowing WebCore.CSSSelectorListStorage,
    _ start: UInt32,
    _ maxCount: UInt32
) -> UInt32 {
    let total = source.recordCount()
    guard start < total else {
        _ = WebCore.CSSSelectorList(destination)
        return total
    }

    var end = cssSelectorComplexEndIndex(source, startIndex: start)
    if maxCount > 0 {
        while end < total {
            let nextEnd = cssSelectorComplexEndIndex(source, startIndex: end)
            if (end &- start) &+ (nextEnd &- end) > maxCount {
                break
            }
            end = nextEnd
        }
    }

    let relSubselector = WebCore.CSSSelector.Relation.Subselector.rawValue
    let relDescendant = WebCore.CSSSelector.Relation.DescendantSpace.rawValue
    let relIndirectAdjacent = WebCore.CSSSelector.Relation.IndirectAdjacent.rawValue
    let relShadowDescendant = WebCore.CSSSelector.Relation.ShadowDescendant.rawValue
    let relShadowPartDescendant = WebCore.CSSSelector.Relation.ShadowPartDescendant.rawValue
    let relShadowSlotted = WebCore.CSSSelector.Relation.ShadowSlotted.rawValue

    var continuesComplex = false
    var crossesShadow = false
    var index = start
    while index < end {
        let record = source.recordAt(index)
        let isFirst = (record.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0
        var relation = record.relation
        if !isFirst {
            if relation == relShadowDescendant || relation == relShadowPartDescendant
                || relation == relShadowSlotted
            {
                crossesShadow = true
            }
        } else if (relation == relSubselector && !crossesShadow) || relation > relIndirectAdjacent {
            relation = relDescendant
        }
        cssSelectorCopyRecordToStorage(
            from: source,
            index: index,
            into: destination,
            relation: relation,
            continuesComplex: continuesComplex
        )
        if isFirst {
            continuesComplex = false
            crossesShadow = false
        } else {
            continuesComplex = true
        }
        index &+= 1
    }

    _ = WebCore.CSSSelectorList(destination)
    return end
}
