// Copyright (C) 1999 Lars Knoll (knoll@kde.org)
//           (C) 2004-2005 Allan Sandfeld Jensen (kde@carewolf.com)
// Copyright (C) 2006, 2007 Nicholas Shanks (webkit@nickshanks.com)
// Copyright (C) 2005-2026 Apple Inc. All rights reserved.
// Copyright (C) 2007 Alexey Proskuryakov <ap@webkit.org>
// Copyright (C) 2007, 2008 Eric Seidel <eric@webkit.org>
// Copyright (C) 2008, 2009 Torch Mobile Inc. All rights reserved. (http://www.torchmobile.com/)
// Copyright (c) 2011, Code Aurora Forum. All rights reserved.
// Copyright (C) Research In Motion Limited 2011. All rights reserved.
// Copyright (C) 2014 Yusuke Suzuki <utatane.tea@gmail.com>
// Copyright (C) 2014 Dhi Aurrahman <diorahman@rockybars.com>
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
internal import wtf.Core.Stopwatch

#if canImport(JavaScriptCore_Private)
internal import JavaScriptCore_Private.Cxx.Snippet
internal import JavaScriptCore_Private.Cxx.DOMJITCallDOMGetterSnippet
internal import JavaScriptCore_Private.Cxx.WasmInstanceAnchor
internal import JavaScriptCore_Private.Cxx.WasmCalleeGroup
internal import JavaScriptCore_Private.Cxx.WasmModule
internal import JavaScriptCore_Private.Cxx.WasmModuleDebugInfo
#endif

@inline(always)
private func isSameElement(_ lhs: WebCore.Element, _ rhs: WebCore.Element) -> Bool {
    lhs.isSameNode(rhs)
}

private enum SelectorResolvingMode: UInt8, BitwiseCopyable {
    case resolvingStyle = 0
    case collectingRules = 1
    case styleInvalidation = 2
    case queryingRules = 3

    init(rawMode: UInt8) {
        self = SelectorResolvingMode(rawValue: rawMode) ?? .resolvingStyle
    }
}

private enum VisitedMatchMode: UInt8, BitwiseCopyable {
    case disabled = 0
    case enabled = 1
}

private enum SelectorMatchStatus: UInt8, BitwiseCopyable {
    case matches = 0
    case failsLocally = 1
    case failsAllSiblings = 2
    case failsCompletely = 3
}

private enum SelectorMatchKind: UInt8, BitwiseCopyable {
    case element = 0
    case virtualPseudoElementOnly = 1
}

private struct SelectorMatchOutcome: BitwiseCopyable {
    var status: SelectorMatchStatus
    var matchKind: SelectorMatchKind

    static func matches(_ matchKind: SelectorMatchKind) -> SelectorMatchOutcome {
        SelectorMatchOutcome(status: .matches, matchKind: matchKind)
    }

    static func fails(_ status: SelectorMatchStatus) -> SelectorMatchOutcome {
        SelectorMatchOutcome(status: status, matchKind: .element)
    }

    static func updatingMatchKind(_ result: SelectorMatchOutcome, with matchKind: SelectorMatchKind) -> SelectorMatchOutcome {
        if matchKind == .virtualPseudoElementOnly {
            return SelectorMatchOutcome(status: result.status, matchKind: .virtualPseudoElementOnly)
        }
        return result
    }
}

// Mirrors WebCore::Style::Relation::Type ordinals in StyleRelations.h.
private enum StyleRelationKind: UInt8 {
    case affectedByEmpty = 0
    case affectedByPreviousSibling = 1
    case descendantsAffectedByPreviousSibling = 2
    case affectsNextSibling = 3
    case childrenAffectedByForwardPositionalRules = 4
    case descendantsAffectedByForwardPositionalRules = 5
    case childrenAffectedByBackwardPositionalRules = 6
    case descendantsAffectedByBackwardPositionalRules = 7
    case childrenAffectedByFirstChildRules = 8
    case childrenAffectedByLastChildRules = 9
    case firstChild = 10
    case lastChild = 11
    case nthChildIndex = 12
    case affectedByHasWithBackwardSiblingRelationship = 13
    case affectedByHasWithForwardSiblingRelationship = 14
    case affectedByHasWithAdjacentSiblingRelationship = 15
}

private protocol SelectorCheckingBackend: ~Copyable {
    mutating func appendStyleRelation(_ element: WebCore.ElementCursor, _ kind: UInt8, _ value: UInt32)
    mutating func checkScopeOrClassCursor(_ element: WebCore.ElementCursor, _ kind: UInt8, _ name: WTF.AtomString) -> Bool
    mutating func scrollbarContextPacked() -> UInt64
    mutating func fetchRequestedPseudoName() -> WTF.AtomString
    mutating func hasCacheOrFilter(
        _ element: WebCore.ElementCursor,
        _ sublist: borrowing WebCore.CSSSelectorListStorage,
        _ subStart: UInt32,
        _ op: UInt8,
        _ code: UInt8
    ) -> UInt8
    mutating func tryRunHasArgumentFast(
        _ scopeElement: WebCore.ElementCursor,
        _ scopeRoot: WebCore.ElementCursor,
        _ sublist: borrowing WebCore.CSSSelectorListStorage,
        _ subStart: UInt32,
        _ subCount: UInt32,
        _ packedFlags: UInt64
    ) -> Int8
}

extension WebCore.SelectorCheckingFacade: SelectorCheckingBackend {
    @inline(always)
    mutating func appendStyleRelation(_ element: WebCore.ElementCursor, _ kind: UInt8, _ value: UInt32) {
        _ = checkOp(element, WebCore.ElementCursor(), nil, (UInt32(kind) << 8) | (value & 0xFF), 2, WTF.AtomString())
    }

    @inline(always)
    mutating func checkScopeOrClassCursor(_ element: WebCore.ElementCursor, _ kind: UInt8, _ name: WTF.AtomString) -> Bool {
        checkOp(element, WebCore.ElementCursor(), nil, UInt32(kind), 3, name) != 0
    }

    @inline(always)
    mutating func scrollbarContextPacked() -> UInt64 {
        checkOp(WebCore.ElementCursor(), WebCore.ElementCursor(), nil, 0, 1, WTF.AtomString())
    }

    @inline(always)
    mutating func fetchRequestedPseudoName() -> WTF.AtomString {
        requestedPseudoName()
    }

    @inline(always)
    mutating func hasCacheOrFilter(
        _ element: WebCore.ElementCursor,
        _ sublist: borrowing WebCore.CSSSelectorListStorage,
        _ subStart: UInt32,
        _ op: UInt8,
        _ code: UInt8
    ) -> UInt8 {
        UInt8(truncatingIfNeeded: checkOp(element, WebCore.ElementCursor(), copy sublist, subStart, 8 &+ (op & 3) &+ (code << 2), WTF.AtomString()))
    }

    @inline(always)
    mutating func tryRunHasArgumentFast(
        _ scopeElement: WebCore.ElementCursor,
        _ scopeRoot: WebCore.ElementCursor,
        _ sublist: borrowing WebCore.CSSSelectorListStorage,
        _ subStart: UInt32,
        _ subCount: UInt32,
        _ packedFlags: UInt64
    ) -> Int8 {
        runHasArgumentFast(scopeElement, scopeRoot, sublist, subStart, subCount, packedFlags & 7)
    }
}

extension WebCore.Style.ElementRuleCollectorFacade: SelectorCheckingBackend {
    @inline(always)
    mutating func appendStyleRelation(_ element: WebCore.ElementCursor, _ kind: UInt8, _ value: UInt32) {
        _ = collectorMatchOp(element, WebCore.ElementCursor(), nil, (UInt32(kind) << 8) | (value & 0xFF), 2, WTF.AtomString())
    }

    @inline(always)
    mutating func checkScopeOrClassCursor(_ element: WebCore.ElementCursor, _ kind: UInt8, _ name: WTF.AtomString) -> Bool {
        collectorMatchOp(element, WebCore.ElementCursor(), nil, UInt32(kind), 3, name) != 0
    }

    @inline(always)
    mutating func scrollbarContextPacked() -> UInt64 {
        collectorMatchOp(WebCore.ElementCursor(), WebCore.ElementCursor(), nil, 0, 1, WTF.AtomString())
    }

    @inline(always)
    mutating func fetchRequestedPseudoName() -> WTF.AtomString {
        WTF.AtomString()
    }

    @inline(always)
    mutating func hasCacheOrFilter(
        _ element: WebCore.ElementCursor,
        _ sublist: borrowing WebCore.CSSSelectorListStorage,
        _ subStart: UInt32,
        _ op: UInt8,
        _ code: UInt8
    ) -> UInt8 {
        UInt8(truncatingIfNeeded: collectorMatchOp(element, WebCore.ElementCursor(), copy sublist, subStart, 8 &+ (op & 3) &+ (code << 2), WTF.AtomString()))
    }

    @inline(always)
    mutating func tryRunHasArgumentFast(
        _ scopeElement: WebCore.ElementCursor,
        _ scopeRoot: WebCore.ElementCursor,
        _ sublist: borrowing WebCore.CSSSelectorListStorage,
        _ subStart: UInt32,
        _ subCount: UInt32,
        _ packedFlags: UInt64
    ) -> Int8 {
        runHasArgumentFast(scopeElement, scopeRoot, sublist, subStart, subCount, packedFlags & 7)
    }
}

private struct InvalidationCheckingBackend: SelectorCheckingBackend {
    @inline(always)
    mutating func appendStyleRelation(_ element: WebCore.ElementCursor, _ kind: UInt8, _ value: UInt32) {}

    @inline(always)
    mutating func checkScopeOrClassCursor(_ element: WebCore.ElementCursor, _ kind: UInt8, _ name: WTF.AtomString) -> Bool {
        false
    }

    @inline(always)
    mutating func scrollbarContextPacked() -> UInt64 { 0 }

    @inline(always)
    mutating func fetchRequestedPseudoName() -> WTF.AtomString { WTF.AtomString() }

    @inline(always)
    mutating func hasCacheOrFilter(
        _ element: WebCore.ElementCursor,
        _ sublist: borrowing WebCore.CSSSelectorListStorage,
        _ subStart: UInt32,
        _ op: UInt8,
        _ code: UInt8
    ) -> UInt8 {
        UInt8(
            truncatingIfNeeded: WebCore.Style.styleInvalidationTryJITOrHas(
                element,
                WebCore.ElementCursor(),
                sublist,
                subStart,
                0,
                2 &+ (op & 3) &+ (code << 2)
            )
        )
    }

    @inline(always)
    mutating func tryRunHasArgumentFast(
        _ scopeElement: WebCore.ElementCursor,
        _ scopeRoot: WebCore.ElementCursor,
        _ sublist: borrowing WebCore.CSSSelectorListStorage,
        _ subStart: UInt32,
        _ subCount: UInt32,
        _ packedFlags: UInt64
    ) -> Int8 {
        if (packedFlags & (1 | 2 | 8 | 16)) != 0 {
            return -2
        }
        return WebCore.Style.styleInvalidationTryJITOrHas(scopeElement, scopeRoot, sublist, subStart, subCount, 1)
    }
}

private struct PseudoElementMask: BitwiseCopyable {
    var rawBits: UInt32 = 0

    var isEmpty: Bool { rawBits == 0 }

    mutating func insert(_ type: WebCore.PseudoElementType) {
        let bit = UInt32(type.rawValue)
        if bit < 32 {
            rawBits |= (1 &<< bit)
        }
    }

    func contains(_ type: WebCore.PseudoElementType) -> Bool {
        let bit = UInt32(type.rawValue)
        guard bit < 32 else { return false }
        return (rawBits & (1 &<< bit)) != 0
    }

    func containsRaw(_ rawType: UInt8) -> Bool {
        let bit = UInt32(rawType)
        guard bit < 32 else { return false }
        return (rawBits & (1 &<< bit)) != 0
    }

    var publicMask: UInt32 {
        let lastPublicBit = UInt32(WebCore.PseudoElementType.ViewTransitionNew.rawValue)
        let allPublicMask: UInt32 = (1 &<< (lastPublicBit &+ 1)) &- 1
        return rawBits & allPublicMask
    }

    var hasViewTransitionPseudoElement: Bool {
        var mask: UInt32 = 0
        mask |= (1 &<< UInt32(WebCore.PseudoElementType.ViewTransition.rawValue))
        mask |= (1 &<< UInt32(WebCore.PseudoElementType.ViewTransitionGroup.rawValue))
        mask |= (1 &<< UInt32(WebCore.PseudoElementType.ViewTransitionImagePair.rawValue))
        mask |= (1 &<< UInt32(WebCore.PseudoElementType.ViewTransitionNew.rawValue))
        mask |= (1 &<< UInt32(WebCore.PseudoElementType.ViewTransitionOld.rawValue))
        return (rawBits & mask) != 0
    }

    var hasScrollbarPseudoElement: Bool {
        var mask: UInt32 = 0
        mask |= (1 &<< UInt32(WebCore.PseudoElementType.WebKitScrollbar.rawValue))
        mask |= (1 &<< UInt32(WebCore.PseudoElementType.WebKitScrollbarThumb.rawValue))
        mask |= (1 &<< UInt32(WebCore.PseudoElementType.WebKitScrollbarButton.rawValue))
        mask |= (1 &<< UInt32(WebCore.PseudoElementType.WebKitScrollbarTrack.rawValue))
        mask |= (1 &<< UInt32(WebCore.PseudoElementType.WebKitScrollbarTrackPiece.rawValue))
        mask |= (1 &<< UInt32(WebCore.PseudoElementType.WebKitScrollbarCorner.rawValue))
        mask |= (1 &<< UInt32(WebCore.PseudoElementType.WebKitResizer.rawValue))
        return (rawBits & mask) != 0
    }
}

private func stylePseudoElementType(for rawPseudoElement: UInt8) -> WebCore.PseudoElementType? {
    let pe = WebCore.CSSSelectorPseudoElement.self
    switch rawPseudoElement {
    case pe.FirstLine.rawValue:
        return .FirstLine
    case pe.FirstLetter.rawValue:
        return .FirstLetter
    case pe.GrammarError.rawValue:
        return .GrammarError
    case pe.Highlight.rawValue:
        return .Highlight
    case pe.Marker.rawValue:
        return .Marker
    case pe.Before.rawValue:
        return .Before
    case pe.After.rawValue:
        return .After
    case pe.Selection.rawValue:
        return .Selection
    case pe.Backdrop.rawValue:
        return .Backdrop
    case pe.WebKitScrollbar.rawValue:
        return .WebKitScrollbar
    case pe.SpellingError.rawValue:
        return .SpellingError
    case pe.TargetText.rawValue:
        return .TargetText
    case pe.Checkmark.rawValue:
        return .Checkmark
    case pe.PickerIcon.rawValue:
        return .PickerIcon
    case pe.ViewTransition.rawValue:
        return .ViewTransition
    case pe.ViewTransitionGroup.rawValue:
        return .ViewTransitionGroup
    case pe.ViewTransitionImagePair.rawValue:
        return .ViewTransitionImagePair
    case pe.ViewTransitionOld.rawValue:
        return .ViewTransitionOld
    case pe.ViewTransitionNew.rawValue:
        return .ViewTransitionNew
    case pe.WebKitScrollbarThumb.rawValue:
        return .WebKitScrollbarThumb
    case pe.WebKitScrollbarButton.rawValue:
        return .WebKitScrollbarButton
    case pe.WebKitScrollbarTrack.rawValue:
        return .WebKitScrollbarTrack
    case pe.WebKitScrollbarTrackPiece.rawValue:
        return .WebKitScrollbarTrackPiece
    case pe.WebKitScrollbarCorner.rawValue:
        return .WebKitScrollbarCorner
    case pe.WebKitResizer.rawValue:
        return .WebKitResizer
    case pe.InternalWritingSuggestions.rawValue:
        return .InternalWritingSuggestions
    default:
        return nil
    }
}

private let noRequestedPseudoType: UInt8 = 0xFF

private struct LocalSelectorContext: BitwiseCopyable {
    private static let flagIsMatchElement: UInt16 = 1 << 0
    private static let flagIsSubjectOrAdjacentElement: UInt16 = 1 << 1
    private static let flagInFunctionalPseudoClass: UInt16 = 1 << 2
    private static let flagPseudoElementEffective: UInt16 = 1 << 3
    private static let flagHasScrollbarPseudo: UInt16 = 1 << 4
    private static let flagHasSelectionPseudo: UInt16 = 1 << 5
    private static let flagHasViewTransitionPseudo: UInt16 = 1 << 6
    private static let flagMustMatchHostPseudoClass: UInt16 = 1 << 7
    private static let flagMatchedHostPseudoClass: UInt16 = 1 << 8
    private static let flagIsNegation: UInt16 = 1 << 9

    static let defaultFlags: UInt16 =
        flagIsMatchElement | flagIsSubjectOrAdjacentElement | flagPseudoElementEffective

    var selectorIndex: UInt32
    var firstSelectorOfFragment: UInt32
    var flags: UInt16
    var visitedMatchMode: VisitedMatchMode
    var requestedPseudoType: UInt8

    @inline(always)
    init(
        selectorIndex: UInt32,
        firstSelectorOfFragment: UInt32,
        visitedMatchMode: VisitedMatchMode,
        requestedPseudoType: UInt8 = noRequestedPseudoType,
        flags: UInt16 = LocalSelectorContext.defaultFlags
    ) {
        self.selectorIndex = selectorIndex
        self.firstSelectorOfFragment = firstSelectorOfFragment
        self.flags = flags
        self.visitedMatchMode = visitedMatchMode
        self.requestedPseudoType = requestedPseudoType
    }

    @inline(always)
    private mutating func setFlag(_ mask: UInt16, _ enabled: Bool) {
        if enabled {
            flags |= mask
        } else {
            flags &= ~mask
        }
    }

    var isMatchElement: Bool {
        @inline(always)
        get {
            (flags & Self.flagIsMatchElement) != 0
        }
        @inline(always)
        set {
            setFlag(Self.flagIsMatchElement, newValue)
        }
    }

    var isSubjectOrAdjacentElement: Bool {
        @inline(always)
        get {
            (flags & Self.flagIsSubjectOrAdjacentElement) != 0
        }
        @inline(always)
        set {
            setFlag(Self.flagIsSubjectOrAdjacentElement, newValue)
        }
    }

    var inFunctionalPseudoClass: Bool {
        @inline(always)
        get {
            (flags & Self.flagInFunctionalPseudoClass) != 0
        }
        @inline(always)
        set {
            setFlag(Self.flagInFunctionalPseudoClass, newValue)
        }
    }

    var pseudoElementEffective: Bool {
        @inline(always)
        get {
            (flags & Self.flagPseudoElementEffective) != 0
        }
        @inline(always)
        set {
            setFlag(Self.flagPseudoElementEffective, newValue)
        }
    }

    var hasScrollbarPseudo: Bool {
        @inline(always)
        get {
            (flags & Self.flagHasScrollbarPseudo) != 0
        }
        @inline(always)
        set {
            setFlag(Self.flagHasScrollbarPseudo, newValue)
        }
    }

    var hasSelectionPseudo: Bool {
        @inline(always)
        get {
            (flags & Self.flagHasSelectionPseudo) != 0
        }
        @inline(always)
        set {
            setFlag(Self.flagHasSelectionPseudo, newValue)
        }
    }

    var hasViewTransitionPseudo: Bool {
        @inline(always)
        get {
            (flags & Self.flagHasViewTransitionPseudo) != 0
        }
        @inline(always)
        set {
            setFlag(Self.flagHasViewTransitionPseudo, newValue)
        }
    }

    var mustMatchHostPseudoClass: Bool {
        @inline(always)
        get {
            (flags & Self.flagMustMatchHostPseudoClass) != 0
        }
        @inline(always)
        set {
            setFlag(Self.flagMustMatchHostPseudoClass, newValue)
        }
    }

    var matchedHostPseudoClass: Bool {
        @inline(always)
        get {
            (flags & Self.flagMatchedHostPseudoClass) != 0
        }
        @inline(always)
        set {
            setFlag(Self.flagMatchedHostPseudoClass, newValue)
        }
    }

    var isNegation: Bool {
        @inline(always)
        get {
            (flags & Self.flagIsNegation) != 0
        }
        @inline(always)
        set {
            setFlag(Self.flagIsNegation, newValue)
        }
    }
}

// Per-evaluation state mirroring SelectorChecker::CheckingContext fields as trivial scalars + ElementCursors (zero destructor witness).
private struct ActiveCheckingSession: BitwiseCopyable {
    static let flagStrictParsing: UInt16 = 1 << 0
    static let flagIsHTMLDocument: UInt16 = 1 << 1
    static let flagHasScopeNode: UInt16 = 1 << 2
    static let flagScopeIsDocumentNode: UInt16 = 1 << 3
    static let flagHasCacheEnabled: UInt16 = 1 << 4
    static let flagUseFacadeScope: UInt16 = 1 << 5
    static let flagUseFacadeHasScope: UInt16 = 1 << 6
    static let flagMatchesAllHasScopes: UInt16 = 1 << 7
    static let flagIsEvaluatingScopingRoot: UInt16 = 1 << 8
    static let flagScopingRootMatchesVisited: UInt16 = 1 << 9
    static let flagDisallowHasPseudoClass: UInt16 = 1 << 10
    static let flagIsInsideHasArgument: UInt16 = 1 << 11
    static let flagMatchedInsideScope: UInt16 = 1 << 12
    static let flagNeedsRelations: UInt16 = 1 << 13
    static let flagPrecomputedPickerMatched: UInt16 = 1 << 14
    static let flagHasPrecomputedPicker: UInt16 = 1 << 15

    var scopeCursor: WebCore.ElementCursor = WebCore.ElementCursor()
    var hasScopeCursor: WebCore.ElementCursor = WebCore.ElementCursor()
    var requestedPseudoNameId: UInt64 = 0
    var styleScopeOrdinal: Int32
    var sessionFlags: UInt16
    var resolvingMode: SelectorResolvingMode
    var requestedPseudoType: UInt8
    var precomputedViewTransitionState: UInt8 = 0xFF

    @inline(always)
    private mutating func setFlag(_ mask: UInt16, _ on: Bool) {
        if on { sessionFlags |= mask } else { sessionFlags &= ~mask }
    }

    var strictParsing: Bool {
        @inline(always)
        get { (sessionFlags & Self.flagStrictParsing) != 0 }
    }
    var isHTMLDocument: Bool {
        @inline(always)
        get { (sessionFlags & Self.flagIsHTMLDocument) != 0 }
    }
    var hasScopeNode: Bool {
        @inline(always)
        get { (sessionFlags & Self.flagHasScopeNode) != 0 }
    }
    var scopeIsDocumentNode: Bool {
        @inline(always)
        get { (sessionFlags & Self.flagScopeIsDocumentNode) != 0 }
    }
    var hasCacheEnabled: Bool {
        @inline(always)
        get { (sessionFlags & Self.flagHasCacheEnabled) != 0 }
    }
    var useFacadeScope: Bool {
        @inline(always)
        get { (sessionFlags & Self.flagUseFacadeScope) != 0 }
    }
    var useFacadeHasScope: Bool {
        @inline(always)
        get { (sessionFlags & Self.flagUseFacadeHasScope) != 0 }
    }
    var matchesAllHasScopes: Bool {
        @inline(always)
        get { (sessionFlags & Self.flagMatchesAllHasScopes) != 0 }
    }
    var isEvaluatingScopingRoot: Bool {
        @inline(always)
        get { (sessionFlags & Self.flagIsEvaluatingScopingRoot) != 0 }
    }
    var disallowHasPseudoClass: Bool {
        @inline(always)
        get { (sessionFlags & Self.flagDisallowHasPseudoClass) != 0 }
    }
    var isInsideHasArgument: Bool {
        @inline(always)
        get { (sessionFlags & Self.flagIsInsideHasArgument) != 0 }
    }
    var needsRelations: Bool {
        @inline(always)
        get { (sessionFlags & Self.flagNeedsRelations) != 0 }
    }

    var scopingRootMatchesVisited: Bool {
        @inline(always)
        get { (sessionFlags & Self.flagScopingRootMatchesVisited) != 0 }
        @inline(always)
        set { setFlag(Self.flagScopingRootMatchesVisited, newValue) }
    }

    var matchedInsideScope: Bool {
        @inline(always)
        get { (sessionFlags & Self.flagMatchedInsideScope) != 0 }
        @inline(always)
        set { setFlag(Self.flagMatchedInsideScope, newValue) }
    }
}

private struct CheckingFrame: BitwiseCopyable {
    var session: ActiveCheckingSession
    var context: LocalSelectorContext
    var collectedPseudoElements: PseudoElementMask
    var stepMatchKind: SelectorMatchKind = .element
}

@inline(always)
private func recordStyleRelation<Backend: SelectorCheckingBackend & ~Copyable>(
    _ session: borrowing ActiveCheckingSession,
    _ backend: inout Backend,
    _ element: WebCore.ElementCursor,
    _ kind: StyleRelationKind,
    value: UInt32 = 1
) {
    guard session.needsRelations else {
        return
    }
    if !session.isInsideHasArgument {
        backend.appendStyleRelation(element, kind.rawValue, value)
        return
    }
    switch kind {
    case .childrenAffectedByForwardPositionalRules, .descendantsAffectedByForwardPositionalRules:
        backend.appendStyleRelation(element, StyleRelationKind.affectedByHasWithForwardSiblingRelationship.rawValue, 1)
    case .childrenAffectedByBackwardPositionalRules, .descendantsAffectedByBackwardPositionalRules:
        backend.appendStyleRelation(element, StyleRelationKind.affectedByHasWithBackwardSiblingRelationship.rawValue, 1)
    case .childrenAffectedByFirstChildRules, .childrenAffectedByLastChildRules, .affectedByEmpty:
        backend.appendStyleRelation(element, kind.rawValue, value)
    case .affectedByPreviousSibling, .affectsNextSibling:
        let parent = element.parentElement()
        if !parent.isNull() {
            backend.appendStyleRelation(parent, StyleRelationKind.affectedByHasWithAdjacentSiblingRelationship.rawValue, 1)
        }
    case .descendantsAffectedByPreviousSibling:
        let parent = element.parentElement()
        if !parent.isNull() {
            backend.appendStyleRelation(parent, StyleRelationKind.affectedByHasWithForwardSiblingRelationship.rawValue, 1)
        }
    case .firstChild, .lastChild, .nthChildIndex,
        .affectedByHasWithBackwardSiblingRelationship,
        .affectedByHasWithForwardSiblingRelationship,
        .affectedByHasWithAdjacentSiblingRelationship:
        break
    }
}

private func isASCIIWhitespaceCodeUnit(_ unit: UInt16) -> Bool {
    unit == 0x20 || unit == 0x09 || unit == 0x0A || unit == 0x0C || unit == 0x0D
}

private func toASCIILowerCodeUnit(_ unit: UInt16) -> UInt16 {
    if unit >= 0x41 && unit <= 0x5A {
        return unit | 0x20
    }
    return unit
}

private func atomEqualsASCII(_ atom: WTF.AtomString, _ ascii: Swift.String) -> Bool {
    let bytes = ascii.utf8Span.span
    let length = atom.length()
    guard Int(length) == bytes.count else {
        return false
    }
    var i = 0
    let count = bytes.count
    while i < count {
        if atom[UInt32(truncatingIfNeeded: i)] != UInt16(bytes[i]) {
            return false
        }
        i &+= 1
    }
    return true
}

private func atomEqualsIgnoringASCIICaseASCII(_ atom: WTF.AtomString, _ lowercaseASCII: Swift.String) -> Bool {
    let bytes = lowercaseASCII.utf8Span.span
    let length = atom.length()
    guard Int(length) == bytes.count else {
        return false
    }
    var i = 0
    let count = bytes.count
    while i < count {
        if toASCIILowerCodeUnit(atom[UInt32(truncatingIfNeeded: i)]) != UInt16(bytes[i]) {
            return false
        }
        i &+= 1
    }
    return true
}

private func atomStartsWithIgnoringASCIICaseASCII(_ atom: WTF.AtomString, _ lowercaseASCII: Swift.String) -> Bool {
    let bytes = lowercaseASCII.utf8Span.span
    let prefixLength = bytes.count
    guard Int(atom.length()) >= prefixLength else {
        return false
    }
    var i = 0
    while i < prefixLength {
        if toASCIILowerCodeUnit(atom[UInt32(truncatingIfNeeded: i)]) != UInt16(bytes[i]) {
            return false
        }
        i &+= 1
    }
    return true
}

private func atomEqualsRange(
    _ haystack: WTF.AtomString,
    start: UInt32,
    needle: WTF.AtomString,
    caseSensitive: Bool
) -> Bool {
    let needleLength = needle.length()
    guard start &+ needleLength <= haystack.length() else {
        return false
    }
    if caseSensitive {
        var i: UInt32 = 0
        while i < needleLength {
            if haystack[start &+ i] != needle[i] {
                return false
            }
            i &+= 1
        }
    } else {
        var i: UInt32 = 0
        while i < needleLength {
            if toASCIILowerCodeUnit(haystack[start &+ i]) != toASCIILowerCodeUnit(needle[i]) {
                return false
            }
            i &+= 1
        }
    }
    return true
}

private func atomStartsWith(_ value: WTF.AtomString, prefix: WTF.AtomString, caseSensitive: Bool) -> Bool {
    atomEqualsRange(value, start: 0, needle: prefix, caseSensitive: caseSensitive)
}

private func atomEndsWith(_ value: WTF.AtomString, suffix: WTF.AtomString, caseSensitive: Bool) -> Bool {
    let valueLength = value.length()
    let suffixLength = suffix.length()
    guard valueLength >= suffixLength else {
        return false
    }
    return atomEqualsRange(value, start: valueLength &- suffixLength, needle: suffix, caseSensitive: caseSensitive)
}

private func atomFind(
    _ haystack: WTF.AtomString,
    needle: WTF.AtomString,
    start: UInt32,
    caseSensitive: Bool
) -> UInt32? {
    let haystackLength = haystack.length()
    let needleLength = needle.length()
    if needleLength == 0 {
        return start <= haystackLength ? start : nil
    }
    guard needleLength <= haystackLength, start <= haystackLength &- needleLength else {
        return nil
    }
    let limit = haystackLength &- needleLength
    let firstNeedle = caseSensitive ? needle[0] : toASCIILowerCodeUnit(needle[0])
    var pos = start
    while pos <= limit {
        let unit = caseSensitive ? haystack[pos] : toASCIILowerCodeUnit(haystack[pos])
        if unit == firstNeedle && atomEqualsRange(haystack, start: pos, needle: needle, caseSensitive: caseSensitive) {
            return pos
        }
        pos &+= 1
    }
    return nil
}

private func atomContainsASCIIWhitespace(_ atom: WTF.AtomString) -> Bool {
    let length = atom.length()
    var i: UInt32 = 0
    while i < length {
        if isASCIIWhitespaceCodeUnit(atom[i]) {
            return true
        }
        i &+= 1
    }
    return false
}

// https://html.spec.whatwg.org/multipage/semantics-other.html#case-sensitivity-of-selectors
private func isHTMLCaseInsensitiveAttributeLocalName(_ localName: WTF.AtomString) -> Bool {
    switch localName.length() {
    case 3:
        return atomEqualsASCII(localName, "dir")
            || atomEqualsASCII(localName, "rel")
            || atomEqualsASCII(localName, "rev")
    case 4:
        return atomEqualsASCII(localName, "axis")
            || atomEqualsASCII(localName, "face")
            || atomEqualsASCII(localName, "lang")
            || atomEqualsASCII(localName, "link")
            || atomEqualsASCII(localName, "text")
            || atomEqualsASCII(localName, "type")
    case 5:
        return atomEqualsASCII(localName, "align")
            || atomEqualsASCII(localName, "alink")
            || atomEqualsASCII(localName, "clear")
            || atomEqualsASCII(localName, "color")
            || atomEqualsASCII(localName, "defer")
            || atomEqualsASCII(localName, "frame")
            || atomEqualsASCII(localName, "media")
            || atomEqualsASCII(localName, "rules")
            || atomEqualsASCII(localName, "scope")
            || atomEqualsASCII(localName, "shape")
            || atomEqualsASCII(localName, "vlink")
    case 6:
        return atomEqualsASCII(localName, "accept")
            || atomEqualsASCII(localName, "method")
            || atomEqualsASCII(localName, "nohref")
            || atomEqualsASCII(localName, "nowrap")
            || atomEqualsASCII(localName, "target")
            || atomEqualsASCII(localName, "valign")
    case 7:
        return atomEqualsASCII(localName, "bgcolor")
            || atomEqualsASCII(localName, "charset")
            || atomEqualsASCII(localName, "checked")
            || atomEqualsASCII(localName, "compact")
            || atomEqualsASCII(localName, "declare")
            || atomEqualsASCII(localName, "enctype")
            || atomEqualsASCII(localName, "noshade")
    case 8:
        return atomEqualsASCII(localName, "codetype")
            || atomEqualsASCII(localName, "disabled")
            || atomEqualsASCII(localName, "hreflang")
            || atomEqualsASCII(localName, "language")
            || atomEqualsASCII(localName, "multiple")
            || atomEqualsASCII(localName, "noresize")
            || atomEqualsASCII(localName, "readonly")
            || atomEqualsASCII(localName, "selected")
    case 9:
        return atomEqualsASCII(localName, "direction")
            || atomEqualsASCII(localName, "scrolling")
            || atomEqualsASCII(localName, "valuetype")
    case 10:
        return atomEqualsASCII(localName, "http-equiv")
    case 14:
        return atomEqualsASCII(localName, "accept-charset")
    default:
        return false
    }
}

private func isHTMLCaseSensitiveAttribute(_ attributeName: WebCore.QualifiedName) -> Bool {
    let isPossibleHTMLAttr = !attributeName.hasPrefix() && WebCore.qualifiedNameNamespaceURICopy(attributeName).isNull()
    if !isPossibleHTMLAttr {
        return true
    }
    return !isHTMLCaseInsensitiveAttributeLocalName(WebCore.qualifiedNameLocalNameCopy(attributeName))
}

private func isAttributeSelectorMatch(_ match: UInt8) -> Bool {
    let m = WebCore.CSSSelector.Match.self
    return match == m.Exact.rawValue
        || match == m.Set.rawValue
        || match == m.List.rawValue
        || match == m.Hyphen.rawValue
        || match == m.Contain.rawValue
        || match == m.Begin.rawValue
        || match == m.End.rawValue
}

private func attributeValueMatches(
    _ value: WTF.AtomString,
    match: UInt8,
    selectorValue: WTF.AtomString,
    caseSensitive: Bool
) -> Bool {
    let m = WebCore.CSSSelector.Match.self
    switch match {
    case m.Set.rawValue:
        return true
    case m.Exact.rawValue:
        if caseSensitive {
            return selectorValue == value
        }
        return WTF.equalIgnoringASCIICase(selectorValue, value)
    case m.List.rawValue:
        if selectorValue.isEmpty() || atomContainsASCIIWhitespace(selectorValue) {
            return false
        }
        let valueLength = value.length()
        let selectorLength = selectorValue.length()
        var startSearchAt: UInt32 = 0
        while let foundPos = atomFind(value, needle: selectorValue, start: startSearchAt, caseSensitive: caseSensitive) {
            if foundPos == 0 || isASCIIWhitespaceCodeUnit(value[foundPos &- 1]) {
                let endStr = foundPos &+ selectorLength
                if endStr == valueLength || isASCIIWhitespaceCodeUnit(value[endStr]) {
                    return true
                }
            }
            startSearchAt = foundPos &+ 1
        }
        return false
    case m.Contain.rawValue:
        if selectorValue.isEmpty() {
            return false
        }
        return atomFind(value, needle: selectorValue, start: 0, caseSensitive: caseSensitive) != nil
    case m.Begin.rawValue:
        if selectorValue.isEmpty() {
            return false
        }
        return atomStartsWith(value, prefix: selectorValue, caseSensitive: caseSensitive)
    case m.End.rawValue:
        if selectorValue.isEmpty() {
            return false
        }
        return atomEndsWith(value, suffix: selectorValue, caseSensitive: caseSensitive)
    case m.Hyphen.rawValue:
        let valueLength = value.length()
        let selectorLength = selectorValue.length()
        if valueLength < selectorLength {
            return false
        }
        if !atomStartsWith(value, prefix: selectorValue, caseSensitive: caseSensitive) {
            return false
        }
        return valueLength == selectorLength || value[selectorLength] == 0x2D
    default:
        return false
    }
}

private func resolveAttributeCaseSensitivity(
    attributeMatchType: UInt8,
    selectorAttr: WebCore.QualifiedName,
    documentIsHTML: Bool,
    isHTMLElement: Bool
) -> Bool {
    let matchType = WebCore.CSSSelector.AttributeMatchType.self
    switch attributeMatchType {
    case matchType.CaseInsensitive.rawValue:
        return false
    case matchType.CaseSensitive.rawValue:
        return true
    default:
        return !(documentIsHTML && isHTMLElement && !isHTMLCaseSensitiveAttribute(selectorAttr))
    }
}

private func attributeQNameMatchesSelector(
    _ attributeName: WebCore.QualifiedName,
    selectorPrefix: WTF.AtomString,
    selectorLocalName: WTF.AtomString,
    selectorNamespaceURI: WTF.AtomString
) -> Bool {
    if selectorLocalName != WebCore.qualifiedNameLocalNameCopy(attributeName) {
        return false
    }
    if WebCore.isStarAtomString(selectorPrefix) {
        return true
    }
    return selectorNamespaceURI == WebCore.qualifiedNameNamespaceURICopy(attributeName)
}

@inline(never)
private func matchElementAttributeCursor(
    _ element: WebCore.ElementCursor,
    record: WebCore.CSSSelectorRecord,
    storage: borrowing WebCore.CSSSelectorListStorage,
    isHTMLDocument: Bool
) -> Bool {
    let count = WebCore.cursorFilterHash(element, 6, 0)
    guard count > 0 else {
        return false
    }
    let isHTMLElement = (element.fastFlags() & (1 << 3)) != 0
    let isHTML = isHTMLElement && isHTMLDocument
    let m = WebCore.CSSSelector.Match.self
    let attrFlags: UInt8 =
        (isHTML ? 1 : 0)
        | (record.match == m.Set.rawValue ? 2 : 0)
        | (record.match == m.Exact.rawValue ? 4 : 0)
        | ((record.attributeMatchType & 3) << 3)

    var index: UInt32 = 0
    while index < count {
        let step = WebCore.cursorMatchAttrNameAndExact(
            element,
            index,
            storage,
            record.primaryIndex,
            record.auxIndex,
            attrFlags
        )
        if step == 2 {
            return true
        }
        if step >= 0, let elem = element.targetElement(),
            attributeValueMatches(
                WebCore.elementSelectorQueryAtom(elem, 0, index, WTF.AtomString()),
                match: record.match,
                selectorValue: storage.atomAt(record.auxIndex),
                caseSensitive: step == 0
            )
        {
            return true
        }
        index &+= 1
    }
    return false
}

private let scopeOrdinalElement: Int32 = 0
private let scopeOrdinalFirstSlot: Int32 = 1
private let scopeOrdinalShadow: Int32 = 127

@inline(always)
private func loadSelectorRecord(
    _ records: Span<WebCore.CSSSelectorRecord>,
    at index: UInt32
) -> WebCore.CSSSelectorRecord {
    records[Int(index)]
}

@inline(always)
private func precedingIndex(
    after record: WebCore.CSSSelectorRecord,
    at index: UInt32,
    count: Int
) -> UInt32? {
    if (record.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0 {
        return nil
    }
    let next = index &+ 1
    return Int(next) < count ? next : nil
}

@inline(always)
private func nextComplexSpanStart(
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

private func precedingRecordIndex(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ index: UInt32
) -> UInt32? {
    let record = storage.recordAt(index)
    if (record.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0 {
        return nil
    }
    let next = index &+ 1
    return next < storage.recordCount() ? next : nil
}

private func nextComplexSelectorStart(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    from startIndex: UInt32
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

private func sublistStorage(
    for record: WebCore.CSSSelectorRecord,
    in storage: borrowing WebCore.CSSSelectorListStorage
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

private func isSimpleRecordAllowedToMatchFeaturelessShadowHost(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    record: WebCore.CSSSelectorRecord
) -> Bool {
    let m = WebCore.CSSSelector.Match.self
    if record.match == m.PseudoElement.rawValue || record.match == m.HasScope.rawValue {
        return true
    }
    if record.match != m.PseudoClass.rawValue {
        return false
    }
    let pc = WebCore.CSSSelectorPseudoClass.self
    if record.pseudoType == pc.Host.rawValue || record.pseudoType == pc.Scope.rawValue {
        return true
    }
    if record.pseudoType == pc.Is.rawValue
        || record.pseudoType == pc.Where.rawValue
        || record.pseudoType == pc.WebKitAny.rawValue
        || record.pseudoType == pc.Not.rawValue
    {
        return isSelectorListAllowedToMatchFeaturelessShadowHost(sublistStorage(for: record, in: storage))
    }
    return false
}

private func isCompoundAllowedToMatchFeaturelessShadowHost(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    firstInCompound: UInt32
) -> Bool {
    let count = storage.recordCount()
    let matchPseudoClass = WebCore.CSSSelector.Match.PseudoClass.rawValue
    let pseudoHas = WebCore.CSSSelectorPseudoClass.Has.rawValue
    let relSubselector = WebCore.CSSSelector.Relation.Subselector.rawValue

    var hasAllowedSimpleSelector = false
    var index = firstInCompound
    while index < count {
        let record = storage.recordAt(index)
        let isHas = record.match == matchPseudoClass && record.pseudoType == pseudoHas
        if !isHas {
            if !isSimpleRecordAllowedToMatchFeaturelessShadowHost(storage, record: record) {
                return false
            }
            hasAllowedSimpleSelector = true
        }
        if record.relation != relSubselector || (record.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0 {
            break
        }
        index &+= 1
    }
    return hasAllowedSimpleSelector
}

private func isSelectorListAllowedToMatchFeaturelessShadowHost(
    _ sublist: WebCore.CSSSelectorListStorage?
) -> Bool {
    guard let sublist else {
        return false
    }
    let count = sublist.recordCount()
    var subStart: UInt32 = 0
    while subStart < count {
        if isCompoundAllowedToMatchFeaturelessShadowHost(sublist, firstInCompound: subStart) {
            return true
        }
        subStart = nextComplexSelectorStart(sublist, from: subStart)
    }
    return false
}

@inline(never)
private func isScopeOnlyCompoundSelector(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ records: Span<WebCore.CSSSelectorRecord>,
    _ index: UInt32
) -> Bool {
    guard Int(index) < records.count else {
        return false
    }
    let record = records[Int(index)]
    if record.match != WebCore.CSSSelector.Match.PseudoClass.rawValue {
        return false
    }
    if precedingIndex(after: record, at: index, count: records.count) != nil {
        return false
    }
    let pc = WebCore.CSSSelectorPseudoClass.self
    if record.pseudoType == pc.Scope.rawValue {
        return true
    }
    if record.pseudoType == pc.Is.rawValue || record.pseudoType == pc.Where.rawValue {
        guard let sublist = sublistStorage(for: record, in: storage) else {
            return false
        }
        let subList = WebCore.CSSSelectorList(sublist)
        let subRecords: Span<WebCore.CSSSelectorRecord> = subList.records()
        var subStart: UInt32 = 0
        while Int(subStart) < subRecords.count {
            if isScopeOnlyCompoundSelector(sublist, subRecords, subStart) {
                return true
            }
            subStart = nextComplexSpanStart(subRecords, from: subStart)
        }
    }
    return false
}

@inline(never)
private func canMatchHoverOrActiveInQuirksMode(
    storage: borrowing WebCore.CSSSelectorListStorage,
    records: Span<WebCore.CSSSelectorRecord>,
    context: LocalSelectorContext
) -> Bool {
    if context.inFunctionalPseudoClass {
        return true
    }
    let m = WebCore.CSSSelector.Match.self
    let pc = WebCore.CSSSelectorPseudoClass.self
    let rel = WebCore.CSSSelector.Relation.self
    let count = records.count

    var currentIndex: UInt32? = context.firstSelectorOfFragment
    while let idx = currentIndex, Int(idx) < count {
        let record = records[Int(idx)]
        switch record.match {
        case m.Tag.rawValue:
            if !WebCore.isAnyQualifiedName(storage.qnameAt(record.primaryIndex)) {
                return true
            }
        case m.PseudoClass.rawValue:
            if record.pseudoType != pc.Hover.rawValue && record.pseudoType != pc.Active.rawValue {
                return true
            }
        case m.Id.rawValue,
            m.Class.rawValue,
            m.ClassPrefix.rawValue,
            m.Exact.rawValue,
            m.Set.rawValue,
            m.List.rawValue,
            m.Hyphen.rawValue,
            m.Contain.rawValue,
            m.Begin.rawValue,
            m.End.rawValue,
            m.PagePseudoClass.rawValue,
            m.PseudoElement.rawValue:
            return true
        default:
            break
        }

        if record.relation == rel.ShadowDescendant.rawValue || record.relation == rel.ShadowPartDescendant.rawValue {
            return true
        }
        if record.relation != rel.Subselector.rawValue {
            return false
        }
        currentIndex = precedingIndex(after: record, at: idx, count: count)
    }
    return false
}

@inline(always)
private func advanceContextForParent(
    _ context: inout LocalSelectorContext,
    element: WebCore.ElementCursor
) {
    if (element.fastFlags() & (1 << 9)) != 0 {
        context.visitedMatchMode = .disabled
    }
    context.isMatchElement = false
    context.isSubjectOrAdjacentElement = false
}

private func atomEqualsPickerFunction(_ candidate: WTF.AtomString, argument: WTF.AtomString) -> Bool {
    let argLength = argument.length()
    let expectedLength = argLength &+ 8 // "picker(" (7) + argument + ")" (1)
    guard candidate.length() == expectedLength else {
        return false
    }
    guard candidate[0] == 0x70,
        candidate[1] == 0x69,
        candidate[2] == 0x63,
        candidate[3] == 0x6B,
        candidate[4] == 0x65,
        candidate[5] == 0x72,
        candidate[6] == 0x28,
        candidate[expectedLength &- 1] == 0x29
    else {
        return false
    }
    return atomEqualsRange(candidate, start: 7, needle: argument, caseSensitive: true)
}

private func matchRequestedPseudoName<Backend: SelectorCheckingBackend & ~Copyable>(
    _ session: ActiveCheckingSession,
    _ backend: inout Backend,
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ atomIdx: UInt32
) -> Bool {
    guard session.requestedPseudoType != noRequestedPseudoType else {
        return false
    }
    if atomIdx == WebCore.CSSSelectorRecord.noIndex {
        return true
    }
    let atom = storage.atomAt(atomIdx & 0x7FFF_FFFF)
    if (atomIdx & 0x8000_0000) != 0 {
        if (session.sessionFlags & ActiveCheckingSession.flagHasPrecomputedPicker) != 0 {
            return (session.sessionFlags & ActiveCheckingSession.flagPrecomputedPickerMatched) != 0
        }
        return atomEqualsPickerFunction(backend.fetchRequestedPseudoName(), argument: atom)
    }
    if atom.isEmpty() || WebCore.isStarAtomString(atom) {
        return true
    }
    return session.requestedPseudoNameId == WebCore.atomStringIdentity(atom)
}

@inline(always)
private func matchFinishFail(
    _ frame: inout CheckingFrame,
    entryContext: LocalSelectorContext,
    rootPseudos: PseudoElementMask,
    crossedChildCombinator: Bool,
    status: SelectorMatchStatus
) -> SelectorMatchOutcome {
    frame.context = entryContext
    frame.collectedPseudoElements = rootPseudos
    if status == .failsCompletely {
        return .fails(.failsCompletely)
    }
    return .fails(crossedChildCombinator ? .failsAllSiblings : status)
}

@inline(always)
private func matchFinishOutcome(
    _ frame: inout CheckingFrame,
    entryContext: LocalSelectorContext,
    rootPseudos: PseudoElementMask,
    matchKind: SelectorMatchKind,
    crossedChildCombinator: Bool,
    rootDisabledVisited: Bool,
    result: SelectorMatchOutcome
) -> SelectorMatchOutcome {
    if result.status == .matches {
        var ctx = entryContext
        if rootDisabledVisited {
            ctx.visitedMatchMode = .disabled
        }
        frame.context = ctx
        frame.collectedPseudoElements = rootPseudos
        return .updatingMatchKind(result, with: matchKind)
    }
    return matchFinishFail(
        &frame,
        entryContext: entryContext,
        rootPseudos: rootPseudos,
        crossedChildCombinator: crossedChildCombinator,
        status: result.status
    )
}

@inline(never)
private func matchRecursivelyPseudoElement<Backend: SelectorCheckingBackend & ~Copyable>(
    _ frame: borrowing CheckingFrame,
    _ backend: inout Backend,
    storage: borrowing WebCore.CSSSelectorListStorage,
    record: WebCore.CSSSelectorRecord,
    element: WebCore.ElementCursor,
    isRootStep: Bool,
    stepPseudos: inout PseudoElementMask,
    rootPseudos: inout PseudoElementMask,
    matchKind: inout SelectorMatchKind
) -> SelectorMatchStatus {
    let pe = WebCore.CSSSelectorPseudoElement.self
    let frameContext = frame.context
    let frameSession = frame.session
    switch record.pseudoType {
    case pe.UserAgentPart.rawValue, pe.UserAgentPartLegacyAlias.rawValue:
        if frameContext.inFunctionalPseudoClass { return .failsCompletely }
        if frameContext.requestedPseudoType == WebCore.PseudoElementType.UserAgentPartFallback.rawValue {
            if !matchRequestedPseudoName(frameSession, &backend, storage, record.primaryIndex) {
                return .failsLocally
            }
            stepPseudos.insert(.UserAgentPartFallback)
            if isRootStep { rootPseudos = stepPseudos }
            matchKind = .virtualPseudoElementOnly
        } else {
            guard (element.fastFlags() & (1 << 15)) != 0,
                WebCore.cursorAtomKey(element, 4, 0) == WebCore.atomStringIdentity(storage.atomAt(record.primaryIndex))
            else { return .failsLocally }
        }
    case pe.Picker.rawValue:
        if frameContext.inFunctionalPseudoClass { return .failsCompletely }
        guard record.auxIndex != WebCore.CSSSelectorRecord.noIndex, record.listCount > 0 else {
            return .failsLocally
        }
        let payload = storage.rarePayloadAt(record.auxIndex)
        if frameContext.requestedPseudoType == WebCore.PseudoElementType.UserAgentPartFallback.rawValue {
            if !matchRequestedPseudoName(frameSession, &backend, storage, payload.listOffset | 0x8000_0000) {
                return .failsLocally
            }
            stepPseudos.insert(.UserAgentPartFallback)
            if isRootStep { rootPseudos = stepPseudos }
            matchKind = .virtualPseudoElementOnly
        } else {
            let pickerIdent = storage.atomAt(payload.listOffset)
            guard (element.fastFlags() & (1 << 15)) != 0,
                let elem = element.targetElement(),
                atomEqualsPickerFunction(WebCore.elementUserAgentPartCopy(elem), argument: pickerIdent),
                WebCore.elementShadowHostSupportsPickerPseudoElement(elem)
            else { return .failsLocally }
        }
    case pe.WebKitUnknown.rawValue:
        return .failsLocally
    default:
        if !frameContext.pseudoElementEffective || frameSession.resolvingMode == .queryingRules {
            return .failsCompletely
        }
        if let styleType = stylePseudoElementType(for: record.pseudoType) {
            stepPseudos.insert(styleType)
            if isRootStep { rootPseudos = stepPseudos }
        }
        matchKind = .virtualPseudoElementOnly
    }
    return .matches
}

@inline(never)
private func matchRecursivelyShadowCombinator<Backend: SelectorCheckingBackend & ~Copyable>(
    _ frame: inout CheckingFrame,
    _ backend: inout Backend,
    storage: borrowing WebCore.CSSSelectorListStorage,
    records: Span<WebCore.CSSSelectorRecord>,
    element: WebCore.ElementCursor,
    relation: UInt8,
    stepPseudos: PseudoElementMask,
    nextContext initialNextContext: LocalSelectorContext
) -> SelectorMatchOutcome {
    let rel = WebCore.CSSSelector.Relation.self
    let nullCursor = WebCore.ElementCursor()
    var nextContext = initialNextContext

    switch relation {
    case rel.ShadowDescendant.rawValue:
        nextContext.firstSelectorOfFragment = nextContext.selectorIndex
        nextContext.isSubjectOrAdjacentElement = false
        let target: WebCore.ElementCursor =
            stepPseudos.contains(.UserAgentPartFallback)
            ? element
            : element.step(nullCursor, 11)
        if target.isNull() { return .fails(.failsCompletely) }
        frame.context = nextContext
        frame.collectedPseudoElements = PseudoElementMask()
        return matchRecursively(
            &frame,
            &backend,
            storage: storage,
            records: records,
            element: target
        )

    case rel.ShadowPartDescendant.rawValue:
        let host: WebCore.ElementCursor
        if frame.session.styleScopeOrdinal == scopeOrdinalElement {
            host = element.step(nullCursor, 11)
        } else {
            guard let elem = element.targetElement(),
                let hostEl = WebCore.hostForScopeOrdinal(elem, frame.session.styleScopeOrdinal)
            else { return .fails(.failsCompletely) }
            host = WebCore.makeElementCursor(hostEl)
        }
        if host.isNull() { return .fails(.failsCompletely) }
        nextContext.firstSelectorOfFragment = nextContext.selectorIndex
        nextContext.isSubjectOrAdjacentElement = false
        nextContext.mustMatchHostPseudoClass = (frame.session.styleScopeOrdinal == scopeOrdinalElement)
        frame.context = nextContext
        frame.collectedPseudoElements = PseudoElementMask()
        return matchRecursively(
            &frame,
            &backend,
            storage: storage,
            records: records,
            element: host
        )

    case rel.ShadowSlotted.rawValue:
        if frame.session.styleScopeOrdinal < scopeOrdinalFirstSlot { return .fails(.failsCompletely) }
        guard let elem = element.targetElement(),
            let slotEl = WebCore.assignedSlotForScopeOrdinal(elem, frame.session.styleScopeOrdinal)
        else { return .fails(.failsCompletely) }
        nextContext.firstSelectorOfFragment = nextContext.selectorIndex
        nextContext.isSubjectOrAdjacentElement = false
        frame.context = nextContext
        frame.collectedPseudoElements = PseudoElementMask()
        return matchRecursively(
            &frame,
            &backend,
            storage: storage,
            records: records,
            element: WebCore.makeElementCursor(slotEl)
        )

    default:
        return .fails(.failsCompletely)
    }
}

private func matchRecursively<Backend: SelectorCheckingBackend & ~Copyable>(
    _ frame: inout CheckingFrame,
    _ backend: inout Backend,
    storage: borrowing WebCore.CSSSelectorListStorage,
    records: Span<WebCore.CSSSelectorRecord>,
    element startElement: WebCore.ElementCursor
) -> SelectorMatchOutcome {
    let m = WebCore.CSSSelector.Match.self
    let rel = WebCore.CSSSelector.Relation.self
    let recordCount = records.count
    let nullCursor = WebCore.ElementCursor()

    var entryContext = frame.context
    var rootPseudos = frame.collectedPseudoElements
    var stepPseudos = rootPseudos
    var element = startElement
    var matchKind: SelectorMatchKind = .element
    var isRootStep = true
    var crossedChildCombinator = false
    var rootDisabledVisited = false

    combinatorLoop: while true {
        var isFirstSubselector = true
        var record: WebCore.CSSSelectorRecord
        var leftIndex: UInt32 = 0

        while true {
            let currentIndex = frame.context.selectorIndex
            record = loadSelectorRecord(records, at: currentIndex)
            frame.stepMatchKind = .element

            let ok: Bool
            if !frame.context.mustMatchHostPseudoClass {
                if record.match == m.Tag.rawValue {
                    ok = WebCore.matchElementTag(element, storage, record.primaryIndex)
                } else if record.match == m.Class.rawValue {
                    ok = WebCore.matchElementAtom(element, storage, record.primaryIndex, 0)
                } else if (record.flags & WebCore.CSSSelectorRecord.flagIsEquivalentToClass) != 0 {
                    ok = WebCore.matchElementAtom(element, storage, record.auxIndex, 0)
                } else if record.match == m.Id.rawValue {
                    ok = WebCore.matchElementAtom(element, storage, record.primaryIndex, 2)
                } else if record.match == m.ClassPrefix.rawValue {
                    ok = WebCore.matchElementAtom(element, storage, record.primaryIndex, 1)
                } else if isAttributeSelectorMatch(record.match) {
                    ok = matchElementAttributeCursor(
                        element,
                        record: record,
                        storage: storage,
                        isHTMLDocument: frame.session.isHTMLDocument
                    )
                } else {
                    ok = checkOne(&frame, &backend, storage: storage, records: records, element: element)
                }
            } else {
                ok = checkOne(&frame, &backend, storage: storage, records: records, element: element)
            }

            if isRootStep {
                if isFirstSubselector {
                    var wb = frame.context
                    wb.selectorIndex = entryContext.selectorIndex
                    entryContext = wb
                } else if frame.context.matchedHostPseudoClass {
                    entryContext.matchedHostPseudoClass = true
                }
            }
            if !ok {
                return matchFinishFail(&frame, entryContext: entryContext, rootPseudos: rootPseudos, crossedChildCombinator: crossedChildCombinator, status: .failsLocally)
            }
            if frame.stepMatchKind == .virtualPseudoElementOnly { matchKind = .virtualPseudoElementOnly }

            if record.match == m.PseudoElement.rawValue {
                let peStatus = matchRecursivelyPseudoElement(
                    frame,
                    &backend,
                    storage: storage,
                    record: record,
                    element: element,
                    isRootStep: isRootStep,
                    stepPseudos: &stepPseudos,
                    rootPseudos: &rootPseudos,
                    matchKind: &matchKind
                )
                if peStatus != .matches {
                    return matchFinishFail(&frame, entryContext: entryContext, rootPseudos: rootPseudos, crossedChildCombinator: crossedChildCombinator, status: peStatus)
                }
            }

            guard let nextLeft = precedingIndex(after: record, at: currentIndex, count: recordCount) else {
                if frame.context.mustMatchHostPseudoClass && !frame.context.matchedHostPseudoClass {
                    return matchFinishFail(&frame, entryContext: entryContext, rootPseudos: rootPseudos, crossedChildCombinator: crossedChildCombinator, status: .failsCompletely)
                }
                if isRootStep {
                    if frame.context.visitedMatchMode == .disabled { entryContext.visitedMatchMode = .disabled }
                } else if rootDisabledVisited {
                    entryContext.visitedMatchMode = .disabled
                }
                frame.context = entryContext
                frame.collectedPseudoElements = rootPseudos
                return .matches(matchKind)
            }
            leftIndex = nextLeft
            if record.relation != rel.Subselector.rawValue { break }

            let wasMatchElement = frame.context.isMatchElement
            frame.context.selectorIndex = leftIndex
            frame.context.hasScrollbarPseudo = stepPseudos.hasScrollbarPseudoElement
            frame.context.hasSelectionPseudo = stepPseudos.contains(.Selection)
            frame.context.hasViewTransitionPseudo = stepPseudos.hasViewTransitionPseudoElement
            let nextRecord = loadSelectorRecord(records, at: leftIndex)
            if (wasMatchElement || frame.session.resolvingMode == .collectingRules)
                && !stepPseudos.isEmpty
                && !frame.context.hasSelectionPseudo
                && !((frame.context.hasScrollbarPseudo || frame.context.hasViewTransitionPseudo)
                    && nextRecord.match == m.PseudoClass.rawValue)
            {
                return matchFinishFail(&frame, entryContext: entryContext, rootPseudos: rootPseudos, crossedChildCombinator: crossedChildCombinator, status: .failsCompletely)
            }
            isFirstSubselector = false
        }

        if frame.context.requestedPseudoType != noRequestedPseudoType,
            !stepPseudos.containsRaw(frame.context.requestedPseudoType)
        {
            return matchFinishFail(&frame, entryContext: entryContext, rootPseudos: rootPseudos, crossedChildCombinator: crossedChildCombinator, status: .failsCompletely)
        }
        let curContext = frame.context
        if isRootStep && curContext.visitedMatchMode == .disabled {
            rootDisabledVisited = true
        }
        var nextContext = curContext
        nextContext.selectorIndex = leftIndex
        if record.relation != rel.Child.rawValue && record.relation != rel.DescendantSpace.rawValue {
            nextContext.visitedMatchMode = .disabled
        }
        nextContext.requestedPseudoType = noRequestedPseudoType
        if record.relation != rel.ShadowDescendant.rawValue {
            nextContext.pseudoElementEffective = false
        }
        nextContext.isMatchElement = false

        switch record.relation {
        case rel.Child.rawValue:
            var parentContext = nextContext
            advanceContextForParent(&parentContext, element: element)
            var parentElement = nullCursor
            if !parentContext.mustMatchHostPseudoClass {
                let directParent = element.parentElement()
                if !directParent.isNull() {
                    parentElement = directParent
                } else {
                    let shadowHost = element.step(nullCursor, 10)
                    if !shadowHost.isNull() {
                        parentElement = shadowHost
                        parentContext.mustMatchHostPseudoClass = true
                    }
                }
            }
            if parentElement.isNull() {
                if frame.session.scopeIsDocumentNode,
                    isScopeOnlyCompoundSelector(storage, records, nextContext.selectorIndex)
                {
                    let parentMatches =
                        frame.session.useFacadeScope
                        ? backend.checkScopeOrClassCursor(element, 2, WTF.AtomString())
                        : (element == element.step(nullCursor, 2))
                    if parentMatches {
                        if rootDisabledVisited { entryContext.visitedMatchMode = .disabled }
                        frame.context = entryContext
                        frame.collectedPseudoElements = rootPseudos
                        return .matches(matchKind)
                    }
                }
                return matchFinishFail(&frame, entryContext: entryContext, rootPseudos: rootPseudos, crossedChildCombinator: crossedChildCombinator, status: .failsCompletely)
            }
            parentContext.firstSelectorOfFragment = parentContext.selectorIndex
            element = parentElement
            frame.context = parentContext
            stepPseudos = PseudoElementMask()
            isRootStep = false
            crossedChildCombinator = true
            continue combinatorLoop

        case rel.DirectAdjacent.rawValue:
            let relationKind: StyleRelationKind =
                curContext.isMatchElement ? .affectedByPreviousSibling : .descendantsAffectedByPreviousSibling
            recordStyleRelation(frame.session, &backend, element, relationKind)
            let previousElement = element.previousElementSibling()
            if previousElement.isNull() {
                return matchFinishFail(&frame, entryContext: entryContext, rootPseudos: rootPseudos, crossedChildCombinator: crossedChildCombinator, status: .failsAllSiblings)
            }
            recordStyleRelation(frame.session, &backend, previousElement, .affectsNextSibling)
            nextContext.firstSelectorOfFragment = nextContext.selectorIndex
            element = previousElement
            frame.context = nextContext
            stepPseudos = PseudoElementMask()
            isRootStep = false
            continue combinatorLoop

        case rel.DescendantSpace.rawValue:
            var currentContext = nextContext
            advanceContextForParent(&currentContext, element: element)
            currentContext.firstSelectorOfFragment = currentContext.selectorIndex
            var currentParent = nullCursor
            if !currentContext.mustMatchHostPseudoClass {
                let directParent = element.parentElement()
                if !directParent.isNull() {
                    currentParent = directParent
                } else {
                    let shadowHost = element.step(nullCursor, 10)
                    if !shadowHost.isNull() {
                        currentParent = shadowHost
                        currentContext.mustMatchHostPseudoClass = true
                    }
                }
            }
            // Fast path: when the left-hand tail is a single compound with no further combinators,
            // pseudo-elements, :host/:host-context/:has, test ancestors iteratively in-place.
            if !currentParent.isNull() && !currentContext.mustMatchHostPseudoClass {
                let pc = WebCore.CSSSelectorPseudoClass.self
                var isSingleSimpleCompound = true
                var scanIdx = leftIndex
                while true {
                    let scanRec = loadSelectorRecord(records, at: scanIdx)
                    if scanRec.match == m.PseudoElement.rawValue
                        || (scanRec.match == m.PseudoClass.rawValue
                            && (scanRec.pseudoType == pc.Host.rawValue
                                || scanRec.pseudoType == pc.Has.rawValue))
                    {
                        isSingleSimpleCompound = false
                        break
                    }
                    guard let next = precedingIndex(after: scanRec, at: scanIdx, count: recordCount) else {
                        break
                    }
                    if scanRec.relation != rel.Subselector.rawValue {
                        isSingleSimpleCompound = false
                        break
                    }
                    scanIdx = next
                }
                if isSingleSimpleCompound {
                    let isHTMLDoc = frame.session.isHTMLDocument
                    while !currentParent.isNull() && !currentContext.mustMatchHostPseudoClass {
                        frame.context = currentContext
                        frame.collectedPseudoElements = PseudoElementMask()
                        var subIdx = leftIndex
                        var compoundMatched = true
                        var tailMatchKind: SelectorMatchKind = .element
                        while true {
                            let subRec = loadSelectorRecord(records, at: subIdx)
                            let subOk: Bool
                            if subRec.match == m.Tag.rawValue {
                                subOk = WebCore.matchElementTag(currentParent, storage, subRec.primaryIndex)
                            } else if subRec.match == m.Class.rawValue {
                                subOk = WebCore.matchElementAtom(currentParent, storage, subRec.primaryIndex, 0)
                            } else if (subRec.flags & WebCore.CSSSelectorRecord.flagIsEquivalentToClass) != 0 {
                                subOk = WebCore.matchElementAtom(currentParent, storage, subRec.auxIndex, 0)
                            } else if subRec.match == m.Id.rawValue {
                                subOk = WebCore.matchElementAtom(currentParent, storage, subRec.primaryIndex, 2)
                            } else if subRec.match == m.ClassPrefix.rawValue {
                                subOk = WebCore.matchElementAtom(currentParent, storage, subRec.primaryIndex, 1)
                            } else if isAttributeSelectorMatch(subRec.match) {
                                subOk = matchElementAttributeCursor(
                                    currentParent,
                                    record: subRec,
                                    storage: storage,
                                    isHTMLDocument: isHTMLDoc
                                )
                            } else {
                                frame.context.selectorIndex = subIdx
                                frame.stepMatchKind = .element
                                subOk = checkOne(&frame, &backend, storage: storage, records: records, element: currentParent)
                                if frame.stepMatchKind == .virtualPseudoElementOnly {
                                    tailMatchKind = .virtualPseudoElementOnly
                                }
                            }
                            if !subOk {
                                compoundMatched = false
                                break
                            }
                            guard let nextSub = precedingIndex(after: subRec, at: subIdx, count: recordCount) else {
                                break
                            }
                            subIdx = nextSub
                        }
                        if compoundMatched {
                            return matchFinishOutcome(
                                &frame,
                                entryContext: entryContext,
                                rootPseudos: rootPseudos,
                                matchKind: matchKind,
                                crossedChildCombinator: crossedChildCombinator,
                                rootDisabledVisited: rootDisabledVisited,
                                result: .matches(tailMatchKind)
                            )
                        }
                        currentContext.visitedMatchMode = frame.context.visitedMatchMode
                        advanceContextForParent(&currentContext, element: currentParent)
                        currentContext.firstSelectorOfFragment = currentContext.selectorIndex
                        let directParent = currentParent.parentElement()
                        if !directParent.isNull() {
                            currentParent = directParent
                        } else {
                            let shadowHost = currentParent.step(nullCursor, 10)
                            currentParent = shadowHost
                            if !shadowHost.isNull() { currentContext.mustMatchHostPseudoClass = true }
                        }
                    }
                }
            }
            while !currentParent.isNull() {
                frame.context = currentContext
                frame.collectedPseudoElements = PseudoElementMask()
                let result = matchRecursively(
                    &frame,
                    &backend,
                    storage: storage,
                    records: records,
                    element: currentParent
                )
                currentContext = frame.context
                if result.status == .matches || result.status == .failsCompletely {
                    return matchFinishOutcome(
                        &frame,
                        entryContext: entryContext,
                        rootPseudos: rootPseudos,
                        matchKind: matchKind,
                        crossedChildCombinator: crossedChildCombinator,
                        rootDisabledVisited: rootDisabledVisited,
                        result: result
                    )
                }
                advanceContextForParent(&currentContext, element: currentParent)
                currentContext.firstSelectorOfFragment = currentContext.selectorIndex
                if currentContext.mustMatchHostPseudoClass { break }
                let directParent = currentParent.parentElement()
                if !directParent.isNull() {
                    currentParent = directParent
                } else {
                    let shadowHost = currentParent.step(nullCursor, 10)
                    currentParent = shadowHost
                    if !shadowHost.isNull() { currentContext.mustMatchHostPseudoClass = true }
                }
            }
            if frame.session.scopeIsDocumentNode,
                isScopeOnlyCompoundSelector(storage, records, nextContext.selectorIndex)
            {
                let rootMatches =
                    frame.session.useFacadeScope
                    ? backend.checkScopeOrClassCursor(element, 1, WTF.AtomString())
                    : ((element.fastFlags() & ((1 << 6) | (1 << 10))) == (1 << 6))
                if rootMatches {
                    if rootDisabledVisited { entryContext.visitedMatchMode = .disabled }
                    frame.context = entryContext
                    frame.collectedPseudoElements = rootPseudos
                    return .matches(matchKind)
                }
            }
            return matchFinishFail(&frame, entryContext: entryContext, rootPseudos: rootPseudos, crossedChildCombinator: crossedChildCombinator, status: .failsCompletely)

        case rel.IndirectAdjacent.rawValue:
            let relationKind: StyleRelationKind =
                curContext.isMatchElement ? .affectedByPreviousSibling : .descendantsAffectedByPreviousSibling
            recordStyleRelation(frame.session, &backend, element, relationKind)
            var sibling = element.previousElementSibling()
            while !sibling.isNull() {
                recordStyleRelation(frame.session, &backend, sibling, .affectsNextSibling)
                var siblingContext = nextContext
                siblingContext.firstSelectorOfFragment = siblingContext.selectorIndex
                frame.context = siblingContext
                frame.collectedPseudoElements = PseudoElementMask()
                let result = matchRecursively(
                    &frame,
                    &backend,
                    storage: storage,
                    records: records,
                    element: sibling
                )
                if result.status == .matches || result.status == .failsAllSiblings || result.status == .failsCompletely {
                    return matchFinishOutcome(
                        &frame,
                        entryContext: entryContext,
                        rootPseudos: rootPseudos,
                        matchKind: matchKind,
                        crossedChildCombinator: crossedChildCombinator,
                        rootDisabledVisited: rootDisabledVisited,
                        result: result
                    )
                }
                sibling = sibling.previousElementSibling()
            }
            return matchFinishFail(&frame, entryContext: entryContext, rootPseudos: rootPseudos, crossedChildCombinator: crossedChildCombinator, status: .failsAllSiblings)

        case rel.ShadowDescendant.rawValue,
            rel.ShadowPartDescendant.rawValue,
            rel.ShadowSlotted.rawValue:
            let result = matchRecursivelyShadowCombinator(
                &frame,
                &backend,
                storage: storage,
                records: records,
                element: element,
                relation: record.relation,
                stepPseudos: stepPseudos,
                nextContext: nextContext
            )
            return matchFinishOutcome(
                &frame,
                entryContext: entryContext,
                rootPseudos: rootPseudos,
                matchKind: matchKind,
                crossedChildCombinator: crossedChildCombinator,
                rootDisabledVisited: rootDisabledVisited,
                result: result
            )

        default:
            return matchFinishFail(&frame, entryContext: entryContext, rootPseudos: rootPseudos, crossedChildCombinator: crossedChildCombinator, status: .failsCompletely)
        }
    }
}

@inline(never)
private func matchSelectorList<Backend: SelectorCheckingBackend & ~Copyable>(
    _ frame: inout CheckingFrame,
    _ backend: inout Backend,
    baseContext: LocalSelectorContext,
    element: WebCore.ElementCursor,
    sublist: borrowing WebCore.CSSSelectorListStorage
) -> Bool {
    let subList = WebCore.CSSSelectorList(sublist)
    let subRecords: Span<WebCore.CSSSelectorRecord> = subList.records()
    let count = subRecords.count
    let savedContext = frame.context
    let savedPseudos = frame.collectedPseudoElements
    var subStart: UInt32 = 0
    while Int(subStart) < count {
        var subContext = baseContext
        subContext.selectorIndex = subStart
        subContext.firstSelectorOfFragment = subStart
        subContext.inFunctionalPseudoClass = true
        subContext.pseudoElementEffective = false
        frame.context = subContext
        frame.collectedPseudoElements = PseudoElementMask()
        let result = matchRecursively(
            &frame,
            &backend,
            storage: sublist,
            records: subRecords,
            element: element
        )
        if result.status == .matches {
            frame.context = savedContext
            frame.collectedPseudoElements = savedPseudos
            return true
        }
        subStart = nextComplexSpanStart(subRecords, from: subStart)
    }
    frame.context = savedContext
    frame.collectedPseudoElements = savedPseudos
    return false
}

@inline(never)
private func matchHostPseudoClassRecord<Backend: SelectorCheckingBackend & ~Copyable>(
    _ frame: inout CheckingFrame,
    _ backend: inout Backend,
    record: WebCore.CSSSelectorRecord,
    storage: borrowing WebCore.CSSSelectorListStorage,
    element: WebCore.ElementCursor
) -> Bool {
    if (element.fastFlags() & (1 << 11)) == 0 { return false }
    if let sublist = sublistStorage(for: record, in: storage) {
        let subList = WebCore.CSSSelectorList(sublist)
        let subRecords: Span<WebCore.CSSSelectorRecord> = subList.records()
        if !subRecords.isEmpty {
            let savedContext = frame.context
            let savedPseudos = frame.collectedPseudoElements
            var hostContext = LocalSelectorContext(
                selectorIndex: 0,
                firstSelectorOfFragment: 0,
                visitedMatchMode: .enabled
            )
            hostContext.inFunctionalPseudoClass = true
            hostContext.pseudoElementEffective = false
            frame.context = hostContext
            frame.collectedPseudoElements = PseudoElementMask()
            let result = matchRecursively(
                &frame,
                &backend,
                storage: sublist,
                records: subRecords,
                element: element
            )
            frame.context = savedContext
            frame.collectedPseudoElements = savedPseudos
            if result.status != .matches { return false }
        }
    }
    return true
}

private enum HasWalkRelationState: UInt8 {
    case subject = 0
    case parent = 1
    case ancestor = 2
    case directSibling = 3
    case indirectSibling = 4
    case parentSibling = 5
    case ancestorSibling = 6
    case host = 7
    case hostChild = 8
}

private enum HasTraversalKind: UInt8 {
    case children = 0
    case descendants = 1
    case siblings = 2
    case siblingDescendants = 3
}

private func computeHasTraversalKind(
    _ records: Span<WebCore.CSSSelectorRecord>,
    startIndex: UInt32
) -> HasTraversalKind {
    let rel = WebCore.CSSSelector.Relation.self
    let count = records.count
    var state: HasWalkRelationState = .subject
    var idx = startIndex
    while Int(idx) < count {
        let record = records[Int(idx)]
        guard precedingIndex(after: record, at: idx, count: count) != nil else {
            break
        }
        let selRel = record.relation
        let isSiblingOrSubject =
            state == .subject
            || state == .directSibling
            || state == .indirectSibling
            || state == .host
            || state == .hostChild
        if isSiblingOrSubject {
            switch selRel {
            case rel.Subselector.rawValue:
                break
            case rel.DescendantSpace.rawValue:
                state = .ancestor
            case rel.Child.rawValue:
                state = .parent
            case rel.IndirectAdjacent.rawValue:
                state = .indirectSibling
            case rel.DirectAdjacent.rawValue:
                state = (state == .subject) ? .directSibling : .indirectSibling
            case rel.ShadowDescendant.rawValue, rel.ShadowPartDescendant.rawValue:
                state = .host
            case rel.ShadowSlotted.rawValue:
                state = .hostChild
            default:
                break
            }
        } else {
            switch selRel {
            case rel.Subselector.rawValue:
                break
            case rel.DescendantSpace.rawValue, rel.Child.rawValue:
                state = .ancestor
            case rel.IndirectAdjacent.rawValue, rel.DirectAdjacent.rawValue:
                state = (state == .parent) ? .parentSibling : .ancestorSibling
            case rel.ShadowDescendant.rawValue, rel.ShadowPartDescendant.rawValue:
                state = .host
            case rel.ShadowSlotted.rawValue:
                state = .hostChild
            default:
                break
            }
        }
        idx &+= 1
    }
    switch state {
    case .parent:
        return .children
    case .ancestor:
        return .descendants
    case .directSibling, .indirectSibling:
        return .siblings
    case .parentSibling, .ancestorSibling:
        return .siblingDescendants
    case .subject, .host, .hostChild:
        return .children
    }
}

// Cache match codes returned by SelectorCheckingFacade.lookupHasCache / storeHasCache:
// 0 = None, 1 = Matches, 2 = Fails, 3 = FailsSubtree.
private let hasCacheNone: UInt8 = 0
private let hasCacheMatches: UInt8 = 1
private let hasCacheFails: UInt8 = 2
private let hasCacheFailsSubtree: UInt8 = 3

@inline(always)
private func checkHasRelativeElement<Backend: SelectorCheckingBackend & ~Copyable>(
    _ hasFrame: inout CheckingFrame,
    _ backend: inout Backend,
    sublist: borrowing WebCore.CSSSelectorListStorage,
    subRecords: Span<WebCore.CSSSelectorRecord>,
    subStart: UInt32,
    candidate: WebCore.ElementCursor,
    matchedInsideScope: inout Bool
) -> Bool {
    hasFrame.session.matchedInsideScope = false
    var hasContext = LocalSelectorContext(
        selectorIndex: subStart,
        firstSelectorOfFragment: subStart,
        visitedMatchMode: .disabled
    )
    hasContext.inFunctionalPseudoClass = true
    hasContext.pseudoElementEffective = false
    hasFrame.context = hasContext
    hasFrame.collectedPseudoElements = PseudoElementMask()
    let result = matchRecursively(
        &hasFrame,
        &backend,
        storage: sublist,
        records: subRecords,
        element: candidate
    )
    if hasFrame.session.matchedInsideScope { matchedInsideScope = true }
    return result.status == .matches
}

private func checkHasDescendants<Backend: SelectorCheckingBackend & ~Copyable>(
    _ hasFrame: inout CheckingFrame,
    _ backend: inout Backend,
    rootElement: WebCore.ElementCursor,
    inShadowRoot: Bool,
    sublist: borrowing WebCore.CSSSelectorListStorage,
    subRecords: Span<WebCore.CSSSelectorRecord>,
    subStart: UInt32,
    hasCacheEnabled: Bool,
    matchedInsideScope: inout Bool
) -> Bool {
    var descendant = inShadowRoot ? rootElement.step(WebCore.ElementCursor(), 0) : rootElement.firstElementChild()
    while !descendant.isNull() {
        if checkHasRelativeElement(
            &hasFrame,
            &backend,
            sublist: sublist,
            subRecords: subRecords,
            subStart: subStart,
            candidate: descendant,
            matchedInsideScope: &matchedInsideScope
        ) {
            return true
        }
        if hasCacheEnabled, !descendant.firstElementChild().isNull() {
            if backend.hasCacheOrFilter(descendant, sublist, subStart, 0, 0) == hasCacheFailsSubtree {
                descendant = descendant.step(rootElement, inShadowRoot ? 7 : 6)
                continue
            }
        }
        descendant = descendant.step(rootElement, inShadowRoot ? 5 : 4)
    }
    return false
}

@inline(never)
private func matchHasArgumentSelectorSlow<Backend: SelectorCheckingBackend & ~Copyable>(
    _ session: inout ActiveCheckingSession,
    _ backend: inout Backend,
    element: WebCore.ElementCursor,
    sublist: borrowing WebCore.CSSSelectorListStorage,
    subStart: UInt32,
    fastRes: Int8,
    matchingHost: Bool
) -> Bool {
    let hasCacheEnabled = session.hasCacheEnabled
    let subList = WebCore.CSSSelectorList(sublist)
    let subRecords: Span<WebCore.CSSSelectorRecord> = subList.records()

    let slotMeta = sublist.hasArgumentSlotMeta(subStart)
    let rawTraversalKind = UInt8(truncatingIfNeeded: slotMeta >> 32)
    let traversalKind: HasTraversalKind =
        (slotMeta != 0 && rawTraversalKind < 4)
        ? (HasTraversalKind(rawValue: rawTraversalKind) ?? .children)
        : computeHasTraversalKind(subRecords, startIndex: subStart)
    let traversesShadowTree = matchingHost && (element.fastFlags() & (1 << 11)) != 0

    if fastRes == -2 {
        switch traversalKind {
        case .children, .descendants:
            let first = traversesShadowTree ? element.step(WebCore.ElementCursor(), 0) : element.firstElementChild()
            if first.isNull() { return false }
        case .siblings, .siblingDescendants:
            if traversesShadowTree || element.nextElementSibling().isNull() { return false }
        }
        if hasCacheEnabled {
            let cached = backend.hasCacheOrFilter(element, sublist, subStart, 0, 0)
            if cached == hasCacheMatches { return true }
            if cached == hasCacheFails || cached == hasCacheFailsSubtree { return false }
            if !traversesShadowTree {
                if traversalKind == .children && backend.hasCacheOrFilter(element, sublist, subStart, 2, 0) != 0 {
                    return false
                }
                if traversalKind == .descendants && backend.hasCacheOrFilter(element, sublist, subStart, 3, 0) != 0 {
                    return false
                }
            }
        }
    }

    let preservedMask: UInt16 =
        ActiveCheckingSession.flagStrictParsing | ActiveCheckingSession.flagIsHTMLDocument
        | ActiveCheckingSession.flagHasScopeNode | ActiveCheckingSession.flagScopeIsDocumentNode
        | ActiveCheckingSession.flagHasCacheEnabled | ActiveCheckingSession.flagUseFacadeScope
        | ActiveCheckingSession.flagNeedsRelations
    let hasSession = ActiveCheckingSession(
        scopeCursor: session.scopeCursor,
        hasScopeCursor: element,
        styleScopeOrdinal: scopeOrdinalElement,
        sessionFlags: (session.sessionFlags & preservedMask)
            | ActiveCheckingSession.flagDisallowHasPseudoClass
            | ActiveCheckingSession.flagIsInsideHasArgument,
        resolvingMode: .resolvingStyle,
        requestedPseudoType: noRequestedPseudoType
    )
    var hasFrame = CheckingFrame(
        session: hasSession,
        context: LocalSelectorContext(
            selectorIndex: subStart,
            firstSelectorOfFragment: subStart,
            visitedMatchMode: .disabled
        ),
        collectedPseudoElements: PseudoElementMask()
    )
    var matchedInsideScope = false
    var matched = false
    switch traversalKind {
    case .children:
        var child = traversesShadowTree ? element.step(WebCore.ElementCursor(), 0) : element.firstElementChild()
        while !child.isNull() {
            if checkHasRelativeElement(
                &hasFrame,
                &backend,
                sublist: sublist,
                subRecords: subRecords,
                subStart: subStart,
                candidate: child,
                matchedInsideScope: &matchedInsideScope
            ) {
                matched = true
                break
            }
            child = child.nextElementSibling()
        }
    case .descendants:
        if hasCacheEnabled && !traversesShadowTree {
            var ancestor = element.parentElement()
            while !ancestor.isNull() {
                if backend.hasCacheOrFilter(ancestor, sublist, subStart, 0, 0) == hasCacheFailsSubtree {
                    _ = backend.hasCacheOrFilter(element, sublist, subStart, 1, hasCacheFailsSubtree)
                    return false
                }
                ancestor = ancestor.parentElement()
            }
        }
        matched = checkHasDescendants(
            &hasFrame,
            &backend,
            rootElement: element,
            inShadowRoot: traversesShadowTree,
            sublist: sublist,
            subRecords: subRecords,
            subStart: subStart,
            hasCacheEnabled: hasCacheEnabled,
            matchedInsideScope: &matchedInsideScope
        )
    case .siblings:
        var sibling = element.nextElementSibling()
        while !sibling.isNull() {
            if checkHasRelativeElement(
                &hasFrame,
                &backend,
                sublist: sublist,
                subRecords: subRecords,
                subStart: subStart,
                candidate: sibling,
                matchedInsideScope: &matchedInsideScope
            ) {
                matched = true
                break
            }
            sibling = sibling.nextElementSibling()
        }
    case .siblingDescendants:
        var sibling = element.nextElementSibling()
        while !sibling.isNull() {
            if checkHasDescendants(
                &hasFrame,
                &backend,
                rootElement: sibling,
                inShadowRoot: false,
                sublist: sublist,
                subRecords: subRecords,
                subStart: subStart,
                hasCacheEnabled: hasCacheEnabled,
                matchedInsideScope: &matchedInsideScope
            ) {
                matched = true
                break
            }
            sibling = sibling.nextElementSibling()
        }
    }
    if hasCacheEnabled {
        let code: UInt8 = matched ? hasCacheMatches : (matchedInsideScope ? hasCacheFails : hasCacheFailsSubtree)
        _ = backend.hasCacheOrFilter(element, sublist, subStart, 1, code)
    }
    return matched
}

private func matchHasPseudoClass<Backend: SelectorCheckingBackend & ~Copyable>(
    _ session: inout ActiveCheckingSession,
    _ backend: inout Backend,
    element: WebCore.ElementCursor,
    sublist: borrowing WebCore.CSSSelectorListStorage,
    matchingHost: Bool
) -> Bool {
    if session.disallowHasPseudoClass { return false }
    let count = sublist.recordCount()
    if count == 0 { return false }
    let fastFlags: UInt64 =
        (matchingHost ? 2 : 0)
        | ((session.sessionFlags & ActiveCheckingSession.flagScopeIsDocumentNode) != 0 ? 4 : 0)
        | ((session.sessionFlags & ActiveCheckingSession.flagHasScopeNode) != 0 ? 1 : 0)
        | (session.styleScopeOrdinal != scopeOrdinalElement ? 8 : 0)
        | ((session.sessionFlags & ActiveCheckingSession.flagMatchesAllHasScopes) != 0 ? 16 : 0)
    var subStart: UInt32 = 0
    while subStart < count {
        let fastRes = backend.tryRunHasArgumentFast(element, session.scopeCursor, sublist, subStart, count, fastFlags)
        if fastRes >= 0 {
            if fastRes != 0 { return true }
            subStart = nextComplexSelectorStart(sublist, from: subStart)
            continue
        }
        if matchHasArgumentSelectorSlow(
            &session,
            &backend,
            element: element,
            sublist: sublist,
            subStart: subStart,
            fastRes: fastRes,
            matchingHost: matchingHost
        ) {
            return true
        }
        subStart = nextComplexSelectorStart(sublist, from: subStart)
    }
    return false
}

private func checkOne<Backend: SelectorCheckingBackend & ~Copyable>(
    _ frame: inout CheckingFrame,
    _ backend: inout Backend,
    storage: borrowing WebCore.CSSSelectorListStorage,
    records: Span<WebCore.CSSSelectorRecord>,
    element: WebCore.ElementCursor
) -> Bool {
    let m = WebCore.CSSSelector.Match.self
    let pc = WebCore.CSSSelectorPseudoClass.self
    let record = loadSelectorRecord(records, at: frame.context.selectorIndex)

    if frame.context.mustMatchHostPseudoClass {
        let isHas = record.match == m.PseudoClass.rawValue && record.pseudoType == pc.Has.rawValue
        if !isHas && !isSimpleRecordAllowedToMatchFeaturelessShadowHost(storage, record: record) {
            return false
        }
    }

    if record.match == m.Tag.rawValue {
        return WebCore.matchElementTag(element, storage, record.primaryIndex)
    }

    if record.match == m.Class.rawValue {
        return WebCore.matchElementAtom(element, storage, record.primaryIndex, 0)
    }

    if (record.flags & WebCore.CSSSelectorRecord.flagIsEquivalentToClass) != 0 {
        return WebCore.matchElementAtom(element, storage, record.auxIndex, 0)
    }

    if record.match == m.ClassPrefix.rawValue {
        return WebCore.matchElementAtom(element, storage, record.primaryIndex, 1)
    }

    if record.match == m.Id.rawValue {
        return WebCore.matchElementAtom(element, storage, record.primaryIndex, 2)
    }

    if isAttributeSelectorMatch(record.match) {
        return matchElementAttributeCursor(
            element,
            record: record,
            storage: storage,
            isHTMLDocument: frame.session.isHTMLDocument
        )
    }

    if record.match == m.ForgivingUnknown.rawValue
        || record.match == m.ForgivingUnknownNestContaining.rawValue
        || record.match == m.NestingParent.rawValue
    {
        return false
    }

    if record.match == m.HasScope.rawValue {
        frame.session.matchedInsideScope = true
        let matchesScope: Bool =
            if frame.session.matchesAllHasScopes {
                true
            } else if frame.session.useFacadeHasScope {
                backend.checkScopeOrClassCursor(element, 3, WTF.AtomString())
            } else if !frame.session.hasScopeCursor.isNull() {
                element == frame.session.hasScopeCursor
            } else {
                false
            }
        if matchesScope && frame.context.mustMatchHostPseudoClass && (element.fastFlags() & (1 << 11)) != 0 {
            frame.context.matchedHostPseudoClass = true
        }
        return matchesScope
    }

    if record.match == m.PseudoClass.rawValue {
        if record.pseudoType == pc.Not.rawValue {
            let sublist = sublistStorage(for: record, in: storage)
            if frame.context.mustMatchHostPseudoClass {
                if !isSelectorListAllowedToMatchFeaturelessShadowHost(sublist) { return false }
                frame.context.matchedHostPseudoClass = true
            }
            guard let sublist else { return true }
            let subList = WebCore.CSSSelectorList(sublist)
            let subRecords: Span<WebCore.CSSSelectorRecord> = subList.records()
            if !frame.context.mustMatchHostPseudoClass && subRecords.count == 1 {
                let subRec = subRecords[0]
                if subRec.match == m.Class.rawValue {
                    return !WebCore.matchElementAtom(element, sublist, subRec.primaryIndex, 0)
                }
                if subRec.match == m.Tag.rawValue {
                    return !WebCore.matchElementTag(element, sublist, subRec.primaryIndex)
                }
                if subRec.match == m.Id.rawValue {
                    return !WebCore.matchElementAtom(element, sublist, subRec.primaryIndex, 2)
                }
                if (subRec.flags & WebCore.CSSSelectorRecord.flagIsEquivalentToClass) != 0 {
                    return !WebCore.matchElementAtom(element, sublist, subRec.auxIndex, 0)
                }
                if isAttributeSelectorMatch(subRec.match) {
                    return !matchElementAttributeCursor(
                        element,
                        record: subRec,
                        storage: sublist,
                        isHTMLDocument: frame.session.isHTMLDocument
                    )
                }
            }
            let savedContext = frame.context
            let savedPseudos = frame.collectedPseudoElements
            let savedStepMatchKind = frame.stepMatchKind
            let allowRightmostFast = !savedContext.mustMatchHostPseudoClass && frame.session.strictParsing
            var subStart: UInt32 = 0
            while Int(subStart) < subRecords.count {
                if allowRightmostFast {
                    let fast = WebCore.cursorMatchesRightmostCompoundFast(element, sublist, false, subStart)
                    if fast == 0 {
                        subStart = nextComplexSpanStart(subRecords, from: subStart)
                        continue
                    }
                    if fast > 0 {
                        frame.context = savedContext
                        frame.collectedPseudoElements = savedPseudos
                        frame.stepMatchKind = savedStepMatchKind
                        return false
                    }
                }
                var subContext = savedContext
                subContext.isNegation = !savedContext.isNegation
                subContext.inFunctionalPseudoClass = true
                subContext.pseudoElementEffective = false
                subContext.selectorIndex = subStart
                subContext.firstSelectorOfFragment = 0
                frame.context = subContext
                frame.collectedPseudoElements = PseudoElementMask()
                let result = matchRecursively(
                    &frame,
                    &backend,
                    storage: sublist,
                    records: subRecords,
                    element: element
                )
                if result.status == .matches {
                    frame.context = savedContext
                    frame.collectedPseudoElements = savedPseudos
                    frame.stepMatchKind = savedStepMatchKind
                    return false
                }
                subStart = nextComplexSpanStart(subRecords, from: subStart)
            }
            frame.context = savedContext
            frame.collectedPseudoElements = savedPseudos
            frame.stepMatchKind = savedStepMatchKind
            return true
        }
        if frame.context.hasScrollbarPseudo {
            return checkScrollbarPseudoClass(&backend, element: element, rawPseudoClass: record.pseudoType)
        }
        if frame.context.hasViewTransitionPseudo {
            return checkViewTransitionPseudoClass(&frame.session, &backend, element: element, rawPseudoClass: record.pseudoType)
        }
        return checkElementPseudoClass(
            &frame,
            &backend,
            storage: storage,
            records: records,
            element: element
        )
    }

    if record.match == m.PseudoElement.rawValue {
        return checkElementPseudoElement(
            &frame,
            &backend,
            storage: storage,
            record: record,
            element: element
        )
    }

    return true
}

private func isFirstOfType(
    _ element: borrowing WebCore.Element,
    typeQName: WebCore.QualifiedName
) -> Bool {
    var siblingOpt = WebCore.elementPreviousSibling(element)
    while let sibling = siblingOpt {
        if typeQName.matches(WebCore.elementTagQNameCopy(sibling)) {
            return false
        }
        siblingOpt = WebCore.elementPreviousSibling(sibling)
    }
    return true
}

private func isLastOfType(
    _ element: borrowing WebCore.Element,
    typeQName: WebCore.QualifiedName
) -> Bool {
    var siblingOpt = WebCore.elementNextSibling(element)
    while let sibling = siblingOpt {
        if typeQName.matches(WebCore.elementTagQNameCopy(sibling)) {
            return false
        }
        siblingOpt = WebCore.elementNextSibling(sibling)
    }
    return true
}

private func countElementsBefore(_ element: borrowing WebCore.Element) -> Int64 {
    var count: Int64 = 0
    var siblingOpt = WebCore.elementPreviousSibling(element)
    while let sibling = siblingOpt {
        let index = WebCore.elementChildIndex(sibling)
        if index != 0 {
            count &+= Int64(index)
            break
        }
        count &+= 1
        siblingOpt = WebCore.elementPreviousSibling(sibling)
    }
    return count
}

private func countElementsAfter(_ element: borrowing WebCore.Element) -> Int64 {
    var count: Int64 = 0
    var siblingOpt = WebCore.elementNextSibling(element)
    while let sibling = siblingOpt {
        count &+= 1
        siblingOpt = WebCore.elementNextSibling(sibling)
    }
    return count
}

private func countElementsOfTypeBefore(
    _ element: borrowing WebCore.Element,
    typeQName: WebCore.QualifiedName
) -> Int64 {
    var count: Int64 = 0
    var siblingOpt = WebCore.elementPreviousSibling(element)
    while let sibling = siblingOpt {
        if typeQName.matches(WebCore.elementTagQNameCopy(sibling)) {
            count &+= 1
        }
        siblingOpt = WebCore.elementPreviousSibling(sibling)
    }
    return count
}

private func countElementsOfTypeAfter(
    _ element: borrowing WebCore.Element,
    typeQName: WebCore.QualifiedName
) -> Int64 {
    var count: Int64 = 0
    var siblingOpt = WebCore.elementNextSibling(element)
    while let sibling = siblingOpt {
        if typeQName.matches(WebCore.elementTagQNameCopy(sibling)) {
            count &+= 1
        }
        siblingOpt = WebCore.elementNextSibling(sibling)
    }
    return count
}

private func matchNthEquation(nthA: Int32, nthB: Int32, count: Int64) -> Bool {
    let a = Int64(nthA)
    let b = Int64(nthB)
    if a > 0 {
        return count >= b && ((count - b) % a) == 0
    }
    if a < 0 {
        return count <= b && ((b - count) % (-a)) == 0
    }
    return count == b
}

private func atomFindHyphen(_ atom: WTF.AtomString, start: UInt32, limit: UInt32) -> UInt32 {
    var idx = start
    while idx < limit {
        if atom[idx] == 0x2D {
            return idx
        }
        idx &+= 1
    }
    return limit
}

private func atomSliceEqualsIgnoringASCIICase(
    _ lhs: WTF.AtomString,
    lhsStart: UInt32,
    lhsEnd: UInt32,
    _ rhs: WTF.AtomString,
    rhsStart: UInt32,
    rhsEnd: UInt32
) -> Bool {
    let lhsLen = lhsEnd &- lhsStart
    let rhsLen = rhsEnd &- rhsStart
    guard lhsLen == rhsLen else {
        return false
    }
    var offset: UInt32 = 0
    while offset < lhsLen {
        if toASCIILowerCodeUnit(lhs[lhsStart &+ offset]) != toASCIILowerCodeUnit(rhs[rhsStart &+ offset]) {
            return false
        }
        offset &+= 1
    }
    return true
}

private func containsLanguageSubtagMatchingRange(
    _ language: WTF.AtomString,
    range: WTF.AtomString,
    rangeStart: UInt32,
    rangeEnd: UInt32,
    languageLength: UInt32,
    position: inout UInt32
) -> Bool {
    var languageSubtagsStartIndex = position
    let isAsteriskRange = (rangeEnd &- rangeStart == 1) && range[rangeStart] == 0x2A
    repeat {
        if languageSubtagsStartIndex > 0 {
            languageSubtagsStartIndex &+= 1
        }
        let languageSubtagsEndIndex = atomFindHyphen(language, start: languageSubtagsStartIndex, limit: languageLength)
        if languageSubtagsStartIndex > languageSubtagsEndIndex {
            return false
        }
        let subtagLength = languageSubtagsEndIndex &- languageSubtagsStartIndex
        let isEqual = atomSliceEqualsIgnoringASCIICase(
            range,
            lhsStart: rangeStart,
            lhsEnd: rangeEnd,
            language,
            rhsStart: languageSubtagsStartIndex,
            rhsEnd: languageSubtagsEndIndex
        )
        if !isAsteriskRange && !isEqual {
            if languageSubtagsStartIndex == 0 || (subtagLength == 1 && languageSubtagsStartIndex > 0) {
                return false
            }
        }
        languageSubtagsStartIndex = languageSubtagsEndIndex
        if isEqual || isAsteriskRange {
            position = languageSubtagsStartIndex
            return true
        }
    } while languageSubtagsStartIndex < languageLength
    return false
}

private func languageTagMatchesIdentifier(
    language: WTF.AtomString,
    identifier: WTF.AtomString
) -> Bool {
    if language.isEmpty() || identifier.isEmpty() {
        return false
    }
    if WebCore.isStarAtomString(identifier) {
        return true
    }
    if WTF.equalIgnoringASCIICase(language, identifier) {
        return true
    }
    let languageLength = language.length()
    let rangeLength = identifier.length()
    var rangeSubtagsStartIndex: UInt32 = 0
    var lastMatchedLanguageSubtagIndex: UInt32 = 0

    repeat {
        if rangeSubtagsStartIndex > 0 {
            rangeSubtagsStartIndex &+= 1
        }
        if rangeSubtagsStartIndex > languageLength {
            return false
        }
        let rangeSubtagsEndIndex = atomFindHyphen(identifier, start: rangeSubtagsStartIndex, limit: rangeLength)
        if !containsLanguageSubtagMatchingRange(
            language,
            range: identifier,
            rangeStart: rangeSubtagsStartIndex,
            rangeEnd: rangeSubtagsEndIndex,
            languageLength: languageLength,
            position: &lastMatchedLanguageSubtagIndex
        ) {
            return false
        }
        rangeSubtagsStartIndex = rangeSubtagsEndIndex
    } while rangeSubtagsStartIndex < rangeLength

    return true
}

@inline(never)
private func matchesLangRecord(
    _ element: borrowing WebCore.Element,
    record: WebCore.CSSSelectorRecord,
    storage: borrowing WebCore.CSSSelectorListStorage
) -> Bool {
    guard record.auxIndex != WebCore.CSSSelectorRecord.noIndex, record.listCount > 0 else {
        return false
    }
    let language = WebCore.elementLangForSelectorCopy(element)
    if language.isEmpty() {
        return false
    }
    let payload = storage.rarePayloadAt(record.auxIndex)
    let count = UInt32(record.listCount)
    var i: UInt32 = 0
    while i < count {
        let rangeIdent = storage.atomAt(payload.listOffset &+ i)
        if !rangeIdent.isEmpty() {
            if WebCore.isStarAtomString(rangeIdent) || WTF.equalIgnoringASCIICase(language, rangeIdent) {
                return true
            }
            let languageLength = language.length()
            let rangeLength = rangeIdent.length()
            var rangeSubtagsStartIndex: UInt32 = 0
            var lastMatchedLanguageSubtagIndex: UInt32 = 0
            var matchedRange = true
            repeat {
                if rangeSubtagsStartIndex > 0 {
                    rangeSubtagsStartIndex &+= 1
                }
                if rangeSubtagsStartIndex > languageLength {
                    // Mirrors SelectorCheckerTestFunctions.h early return when range offset exceeds language length.
                    return false
                }
                let rangeSubtagsEndIndex = atomFindHyphen(rangeIdent, start: rangeSubtagsStartIndex, limit: rangeLength)
                if !containsLanguageSubtagMatchingRange(
                    language,
                    range: rangeIdent,
                    rangeStart: rangeSubtagsStartIndex,
                    rangeEnd: rangeSubtagsEndIndex,
                    languageLength: languageLength,
                    position: &lastMatchedLanguageSubtagIndex
                ) {
                    matchedRange = false
                    break
                }
                rangeSubtagsStartIndex = rangeSubtagsEndIndex
            } while rangeSubtagsStartIndex < rangeLength

            if matchedRange {
                return true
            }
        }
        i &+= 1
    }
    return false
}

// Effective text direction codes from WebCore.elementEffectiveTextDirection: 1 = LTR, 2 = RTL.
@inline(never)
private func matchesDirPseudoClass(
    _ element: borrowing WebCore.Element,
    argument: WTF.AtomString
) -> Bool {
    switch WebCore.elementEffectiveTextDirection(element) {
    case 1:
        return atomEqualsIgnoringASCIICaseASCII(argument, "ltr")
    case 2:
        return atomEqualsIgnoringASCIICaseASCII(argument, "rtl")
    default:
        return false
    }
}

@inline(never)
private func matchesHeadingPseudoClass(
    _ element: borrowing WebCore.Element,
    record: WebCore.CSSSelectorRecord,
    storage: borrowing WebCore.CSSSelectorListStorage
) -> Bool {
    let level = WebCore.elementHeadingLevel(element)
    guard level > 0 else {
        return false
    }
    if record.listCount == 0 || record.auxIndex == WebCore.CSSSelectorRecord.noIndex {
        return true
    }
    let payload = storage.rarePayloadAt(record.auxIndex)
    let count = UInt32(record.listCount)
    var i: UInt32 = 0
    while i < count {
        if storage.intItemAt(payload.listOffset &+ i) == level {
            return true
        }
        i &+= 1
    }
    return false
}

@inline(never)
private func matchesActiveViewTransitionTypePseudoClass(
    _ element: borrowing WebCore.Element,
    record: WebCore.CSSSelectorRecord,
    storage: borrowing WebCore.CSSSelectorListStorage
) -> Bool {
    guard record.auxIndex != WebCore.CSSSelectorRecord.noIndex, record.listCount > 0 else {
        return false
    }
    guard let docElem = WebCore.elementDocumentElement(element), isSameElement(element, docElem) else {
        return false
    }
    let payload = storage.rarePayloadAt(record.auxIndex)
    let count = UInt32(record.listCount)
    var i: UInt32 = 0
    while i < count {
        let typeIdent = storage.atomAt(payload.listOffset &+ i)
        if !atomEqualsIgnoringASCIICaseASCII(typeIdent, "none")
            && !atomStartsWithIgnoringASCIICaseASCII(typeIdent, "-ua-")
        {
            if WebCore.elementDocumentHasActiveViewTransitionType(element, typeIdent) {
                return true
            }
        }
        i &+= 1
    }
    return false
}

// Packed UInt64 layout of SelectorCheckingFacade.scrollbarStatePacked():
//   bit 0:      hasScrollbarState
//   bit 1:      enabled
//   bit 2:      scrollCornerIsVisible
//   bit 3:      orientationIsVertical (0 = Horizontal, 1 = Vertical)
//   bits 4..7:  buttonsPlacement (0 = None, 1 = Single, 2 = DoubleStart, 3 = DoubleEnd, 4 = DoubleBoth)
//   bits 16..31: scrollbarPart (ScrollbarPart bitmask up to TrackBGPart = 1 << 8; AllParts clamped to 0xFFFF)
//   bits 32..47: hoveredPart
//   bits 48..63: pressedPart
private let scrollbarPartNoPart: UInt16 = 0
private let scrollbarPartBackButtonStart: UInt16 = 1 << 0
private let scrollbarPartForwardButtonStart: UInt16 = 1 << 1
private let scrollbarPartBackTrack: UInt16 = 1 << 2
private let scrollbarPartThumb: UInt16 = 1 << 3
private let scrollbarPartForwardTrack: UInt16 = 1 << 4
private let scrollbarPartBackButtonEnd: UInt16 = 1 << 5
private let scrollbarPartForwardButtonEnd: UInt16 = 1 << 6
private let scrollbarPartScrollbarBG: UInt16 = 1 << 7
private let scrollbarPartTrackBG: UInt16 = 1 << 8

private let scrollbarButtonsNone: UInt8 = 0
private let scrollbarButtonsSingle: UInt8 = 1
private let scrollbarButtonsDoubleStart: UInt8 = 2
private let scrollbarButtonsDoubleEnd: UInt8 = 3
private let scrollbarButtonsDoubleBoth: UInt8 = 4

@inline(never)
private func checkScrollbarPseudoClass<Backend: SelectorCheckingBackend & ~Copyable>(
    _ backend: inout Backend,
    element: WebCore.ElementCursor,
    rawPseudoClass: UInt8
) -> Bool {
    let pc = WebCore.CSSSelectorPseudoClass.self
    if rawPseudoClass == pc.WindowInactive.rawValue {
        guard let elem = element.targetElement() else { return false }
        return WebCore.cssSelectorMatchesTestPredicate(elem, 25)
    }
    let packed = backend.scrollbarContextPacked()
    guard (packed & 1) != 0 else {
        return false
    }
    let enabled = (packed & (1 << 1)) != 0
    let cornerVisible = (packed & (1 << 2)) != 0
    let isVertical = (packed & (1 << 3)) != 0
    let buttonsPlacement = UInt8((packed >> 4) & 0xF)
    let scrollbarPart = UInt16((packed >> 16) & 0xFFFF)
    let hoveredPart = UInt16((packed >> 32) & 0xFFFF)
    let pressedPart = UInt16((packed >> 48) & 0xFFFF)

    switch rawPseudoClass {
    case pc.Enabled.rawValue:
        return enabled
    case pc.Disabled.rawValue:
        return !enabled
    case pc.Hover.rawValue:
        if scrollbarPart == scrollbarPartScrollbarBG {
            return hoveredPart != scrollbarPartNoPart
        }
        if scrollbarPart == scrollbarPartTrackBG {
            return hoveredPart == scrollbarPartBackTrack
                || hoveredPart == scrollbarPartForwardTrack
                || hoveredPart == scrollbarPartThumb
        }
        return scrollbarPart == hoveredPart
    case pc.Active.rawValue:
        if scrollbarPart == scrollbarPartScrollbarBG {
            return pressedPart != scrollbarPartNoPart
        }
        if scrollbarPart == scrollbarPartTrackBG {
            return pressedPart == scrollbarPartBackTrack
                || pressedPart == scrollbarPartForwardTrack
                || pressedPart == scrollbarPartThumb
        }
        return scrollbarPart == pressedPart
    case pc.Horizontal.rawValue:
        return !isVertical
    case pc.Vertical.rawValue:
        return isVertical
    case pc.Decrement.rawValue:
        return scrollbarPart == scrollbarPartBackButtonStart
            || scrollbarPart == scrollbarPartBackButtonEnd
            || scrollbarPart == scrollbarPartBackTrack
    case pc.Increment.rawValue:
        return scrollbarPart == scrollbarPartForwardButtonStart
            || scrollbarPart == scrollbarPartForwardButtonEnd
            || scrollbarPart == scrollbarPartForwardTrack
    case pc.Start.rawValue:
        return scrollbarPart == scrollbarPartBackButtonStart
            || scrollbarPart == scrollbarPartForwardButtonStart
            || scrollbarPart == scrollbarPartBackTrack
    case pc.End.rawValue:
        return scrollbarPart == scrollbarPartBackButtonEnd
            || scrollbarPart == scrollbarPartForwardButtonEnd
            || scrollbarPart == scrollbarPartForwardTrack
    case pc.DoubleButton.rawValue:
        if scrollbarPart == scrollbarPartBackButtonStart
            || scrollbarPart == scrollbarPartForwardButtonStart
            || scrollbarPart == scrollbarPartBackTrack
        {
            return buttonsPlacement == scrollbarButtonsDoubleStart || buttonsPlacement == scrollbarButtonsDoubleBoth
        }
        if scrollbarPart == scrollbarPartBackButtonEnd
            || scrollbarPart == scrollbarPartForwardButtonEnd
            || scrollbarPart == scrollbarPartForwardTrack
        {
            return buttonsPlacement == scrollbarButtonsDoubleEnd || buttonsPlacement == scrollbarButtonsDoubleBoth
        }
        return false
    case pc.SingleButton.rawValue:
        if scrollbarPart == scrollbarPartBackButtonStart
            || scrollbarPart == scrollbarPartForwardButtonEnd
            || scrollbarPart == scrollbarPartBackTrack
            || scrollbarPart == scrollbarPartForwardTrack
        {
            return buttonsPlacement == scrollbarButtonsSingle
        }
        return false
    case pc.NoButton.rawValue:
        if scrollbarPart == scrollbarPartBackTrack {
            return buttonsPlacement == scrollbarButtonsNone || buttonsPlacement == scrollbarButtonsDoubleEnd
        }
        if scrollbarPart == scrollbarPartForwardTrack {
            return buttonsPlacement == scrollbarButtonsNone || buttonsPlacement == scrollbarButtonsDoubleStart
        }
        return false
    case pc.CornerPresent.rawValue:
        return cornerVisible
    default:
        return false
    }
}

// Packed UInt8 flags returned by WebCore.elementViewTransitionNamedElementState(element, nameOrPart):
//   bit 0: isDocumentElement
//   bit 1: namedElementsSizeIsOne
//   bit 2: containsNamedElement
//   bit 3: capturedHasOldImage
//   bit 4: capturedHasNewElement
@inline(never)
private func checkViewTransitionPseudoClass<Backend: SelectorCheckingBackend & ~Copyable>(
    _ session: inout ActiveCheckingSession,
    _ backend: inout Backend,
    element: WebCore.ElementCursor,
    rawPseudoClass: UInt8
) -> Bool {
    guard rawPseudoClass == WebCore.CSSSelectorPseudoClass.OnlyChild.rawValue,
        session.requestedPseudoType != noRequestedPseudoType
    else {
        return false
    }
    let pt = WebCore.PseudoElementType.self
    switch session.requestedPseudoType {
    case pt.ViewTransition.rawValue:
        return false
    case pt.ViewTransitionImagePair.rawValue:
        return true
    case pt.ViewTransitionGroup.rawValue, pt.ViewTransitionOld.rawValue, pt.ViewTransitionNew.rawValue:
        let vt: UInt8
        if session.precomputedViewTransitionState != 0xFF {
            vt = session.precomputedViewTransitionState
        } else {
            guard let elem = element.targetElement() else { return false }
            vt = WebCore.elementViewTransitionNamedElementState(elem, backend.fetchRequestedPseudoName())
        }
        if session.requestedPseudoType == pt.ViewTransitionGroup.rawValue {
            return (vt & 6) == 6
        }
        return session.requestedPseudoType == pt.ViewTransitionOld.rawValue ? (vt & 20) == 4 : (vt & 12) == 4
    default:
        return false
    }
}

@inline(always)
private func countElementsBeforeCursor(_ element: WebCore.ElementCursor) -> Int64 {
    var count: Int64 = 0
    var sibling = element.previousElementSibling()
    while !sibling.isNull() {
        count &+= 1
        sibling = sibling.previousElementSibling()
    }
    return count
}

@inline(always)
private func countElementsAfterCursor(_ element: WebCore.ElementCursor) -> Int64 {
    var count: Int64 = 0
    var sibling = element.nextElementSibling()
    while !sibling.isNull() {
        count &+= 1
        sibling = sibling.nextElementSibling()
    }
    return count
}

@inline(never)
private func matchNthChildWithSublist<Backend: SelectorCheckingBackend & ~Copyable>(
    _ frame: inout CheckingFrame,
    _ backend: inout Backend,
    element: WebCore.ElementCursor,
    sublist: borrowing WebCore.CSSSelectorListStorage,
    nthA: Int32,
    nthB: Int32
) -> Bool {
    let baseContext = frame.context
    if !matchSelectorList(&frame, &backend, baseContext: baseContext, element: element, sublist: sublist) {
        return false
    }
    var count: Int64 = 1
    var sibling = element.previousElementSibling()
    while !sibling.isNull() {
        if matchSelectorList(&frame, &backend, baseContext: baseContext, element: sibling, sublist: sublist) {
            count &+= 1
        }
        sibling = sibling.previousElementSibling()
    }
    return matchNthEquation(nthA: nthA, nthB: nthB, count: count)
}

@inline(never)
private func matchNthLastChildWithSublist<Backend: SelectorCheckingBackend & ~Copyable>(
    _ frame: inout CheckingFrame,
    _ backend: inout Backend,
    element: WebCore.ElementCursor,
    parent: WebCore.ElementCursor,
    sublist: borrowing WebCore.CSSSelectorListStorage,
    nthA: Int32,
    nthB: Int32
) -> Bool {
    let baseContext = frame.context
    if !parent.isNull() {
        if !matchSelectorList(&frame, &backend, baseContext: baseContext, element: element, sublist: sublist) {
            return false
        }
        recordStyleRelation(frame.session, &backend, parent, .childrenAffectedByBackwardPositionalRules)
        if frame.session.resolvingMode != .queryingRules && (parent.fastFlags() & (1 << 8)) == 0 { return false }
    }
    var count: Int64 = 1
    var sibling = element.nextElementSibling()
    while !sibling.isNull() {
        if matchSelectorList(&frame, &backend, baseContext: baseContext, element: sibling, sublist: sublist) {
            count &+= 1
        }
        sibling = sibling.nextElementSibling()
    }
    return matchNthEquation(nthA: nthA, nthB: nthB, count: count)
}

private func checkElementPseudoClass<Backend: SelectorCheckingBackend & ~Copyable>(
    _ frame: inout CheckingFrame,
    _ backend: inout Backend,
    storage: borrowing WebCore.CSSSelectorListStorage,
    records: Span<WebCore.CSSSelectorRecord>,
    element: WebCore.ElementCursor
) -> Bool {
    let m = WebCore.CSSSelector.Match.self
    let pc = WebCore.CSSSelectorPseudoClass.self
    let record = loadSelectorRecord(records, at: frame.context.selectorIndex)

    switch record.pseudoType {
    case pc.Is.rawValue, pc.Where.rawValue, pc.WebKitAny.rawValue:
        guard let sublist = sublistStorage(for: record, in: storage) else { return false }
        let subList = WebCore.CSSSelectorList(sublist)
        let subRecords: Span<WebCore.CSSSelectorRecord> = subList.records()
        let subCount = subRecords.count
        var hasMatchedAnything = false
        var localMatchKind: SelectorMatchKind = .virtualPseudoElementOnly
        let savedContext = frame.context
        let savedPseudos = frame.collectedPseudoElements
        let savedStepMatchKind = frame.stepMatchKind
        var updatedHost = savedContext.matchedHostPseudoClass
        var updatedVisited = savedContext.visitedMatchMode
        let allowRightmostFast = !savedContext.mustMatchHostPseudoClass && frame.session.strictParsing
        var subStart: UInt32 = 0
        while Int(subStart) < subCount {
            let subRec = subRecords[Int(subStart)]
            if !savedContext.mustMatchHostPseudoClass
                && (subRec.flags & WebCore.CSSSelectorRecord.flagIsFirstInComplex) != 0
            {
                if subRec.match == m.Class.rawValue {
                    if WebCore.matchElementAtom(element, sublist, subRec.primaryIndex, 0) {
                        hasMatchedAnything = true
                        localMatchKind = .element
                        break
                    }
                    subStart &+= 1
                    continue
                }
                if subRec.match == m.Tag.rawValue {
                    if WebCore.matchElementTag(element, sublist, subRec.primaryIndex) {
                        hasMatchedAnything = true
                        localMatchKind = .element
                        break
                    }
                    subStart &+= 1
                    continue
                }
                if subRec.match == m.Id.rawValue {
                    if WebCore.matchElementAtom(element, sublist, subRec.primaryIndex, 2) {
                        hasMatchedAnything = true
                        localMatchKind = .element
                        break
                    }
                    subStart &+= 1
                    continue
                }
            }
            if allowRightmostFast {
                let fast = WebCore.cursorMatchesRightmostCompoundFast(element, sublist, false, subStart)
                if fast == 0 {
                    subStart = nextComplexSpanStart(subRecords, from: subStart)
                    continue
                }
                if fast > 0 {
                    hasMatchedAnything = true
                    localMatchKind = .element
                    break
                }
            }
            var subContext = savedContext
            subContext.inFunctionalPseudoClass = true
            subContext.pseudoElementEffective = savedContext.pseudoElementEffective
            subContext.selectorIndex = subStart
            subContext.firstSelectorOfFragment = subStart
            subContext.requestedPseudoType = noRequestedPseudoType
            frame.context = subContext
            frame.collectedPseudoElements = PseudoElementMask()
            let result = matchRecursively(
                &frame,
                &backend,
                storage: sublist,
                records: subRecords,
                element: element
            )
            if frame.collectedPseudoElements.isEmpty && result.status == .matches {
                if frame.context.matchedHostPseudoClass { updatedHost = true }
                if frame.context.visitedMatchMode == .disabled { updatedVisited = .disabled }
                hasMatchedAnything = true
                if result.matchKind == .element {
                    localMatchKind = .element
                    break
                }
            }
            subStart = nextComplexSpanStart(subRecords, from: subStart)
        }
        var restored = savedContext
        restored.matchedHostPseudoClass = updatedHost
        restored.visitedMatchMode = updatedVisited
        frame.context = restored
        frame.collectedPseudoElements = savedPseudos
        frame.stepMatchKind = hasMatchedAnything ? localMatchKind : savedStepMatchKind
        return hasMatchedAnything

    case pc.Has.rawValue:
        guard let sublist = sublistStorage(for: record, in: storage) else { return false }
        return matchHasPseudoClass(
            &frame.session,
            &backend,
            element: element,
            sublist: sublist,
            matchingHost: frame.context.mustMatchHostPseudoClass
        )

    case pc.AnyLink.rawValue, pc.Link.rawValue:
        return (element.fastFlags() & (1 << 9)) != 0

    case pc.Visited.rawValue:
        if frame.context.inFunctionalPseudoClass { return false }
        if (element.fastFlags() & (1 << 9)) == 0 || frame.context.visitedMatchMode != .enabled { return false }
        if frame.session.isEvaluatingScopingRoot { frame.session.scopingRootMatchesVisited = true }
        return true

    case pc.Scope.rawValue:
        if frame.session.resolvingMode == .styleInvalidation { return !frame.context.isNegation }
        let matchesReferenceNode: Bool
        if frame.session.hasScopeNode {
            if frame.session.useFacadeScope {
                matchesReferenceNode = backend.checkScopeOrClassCursor(element, 0, WTF.AtomString())
            } else if !frame.session.scopeCursor.isNull() {
                matchesReferenceNode = element == frame.session.scopeCursor
            } else {
                matchesReferenceNode = false
            }
        } else {
            matchesReferenceNode = element == element.step(WebCore.ElementCursor(), 2)
        }
        if !matchesReferenceNode { return false }
        if (element.fastFlags() & (1 << 11)) != 0 { frame.context.matchedHostPseudoClass = true }
        if frame.session.scopingRootMatchesVisited && frame.context.visitedMatchMode == .disabled { return false }
        if frame.session.scopingRootMatchesVisited { frame.context.visitedMatchMode = .disabled }
        return true

    case pc.Host.rawValue:
        if !frame.context.mustMatchHostPseudoClass { return false }
        if !matchHostPseudoClassRecord(&frame, &backend, record: record, storage: storage, element: element) {
            return false
        }
        frame.context.matchedHostPseudoClass = true
        return true

    case pc.FirstChild.rawValue:
        let firstChild = element.previousElementSibling().isNull()
        let parent = element.parentElement()
        if !parent.isNull() {
            recordStyleRelation(frame.session, &backend, parent, .childrenAffectedByFirstChildRules)
        }
        if !firstChild { return false }
        recordStyleRelation(frame.session, &backend, element, .firstChild)
        return true

    case pc.LastChild.rawValue:
        var lastChild = element.nextElementSibling().isNull()
        let parent = element.parentElement()
        if !parent.isNull() {
            if frame.session.resolvingMode != .queryingRules && (parent.fastFlags() & (1 << 8)) == 0 { lastChild = false }
            recordStyleRelation(frame.session, &backend, parent, .childrenAffectedByLastChildRules)
        }
        if !lastChild { return false }
        recordStyleRelation(frame.session, &backend, element, .lastChild)
        return true

    case pc.OnlyChild.rawValue:
        let firstChild = element.previousElementSibling().isNull()
        var onlyChild = firstChild ? element.nextElementSibling().isNull() : false
        let parent = element.parentElement()
        if !parent.isNull() {
            recordStyleRelation(frame.session, &backend, parent, .childrenAffectedByFirstChildRules)
            recordStyleRelation(frame.session, &backend, parent, .childrenAffectedByLastChildRules)
            if frame.session.resolvingMode != .queryingRules && (parent.fastFlags() & (1 << 8)) == 0 { onlyChild = false }
        }
        if firstChild { recordStyleRelation(frame.session, &backend, element, .firstChild) }
        if onlyChild { recordStyleRelation(frame.session, &backend, element, .lastChild) }
        return onlyChild

    case pc.NthChild.rawValue:
        guard record.auxIndex != WebCore.CSSSelectorRecord.noIndex else { return false }
        let payload = storage.rarePayloadAt(record.auxIndex)
        let parent = element.parentElement()
        if !parent.isNull() {
            let rel: StyleRelationKind =
                frame.context.isSubjectOrAdjacentElement
                ? .childrenAffectedByForwardPositionalRules : .descendantsAffectedByForwardPositionalRules
            recordStyleRelation(frame.session, &backend, parent, rel)
        }
        if payload.sublistIndex != WebCore.CSSSelectorRecord.noIndex,
            let sublist = storage.sublistAt(payload.sublistIndex)
        {
            return matchNthChildWithSublist(
                &frame,
                &backend,
                element: element,
                sublist: sublist,
                nthA: payload.nthA,
                nthB: payload.nthB
            )
        }
        let count: Int64 = 1 &+ countElementsBeforeCursor(element)
        recordStyleRelation(frame.session, &backend, element, .nthChildIndex, value: UInt32(truncatingIfNeeded: count))
        return matchNthEquation(nthA: payload.nthA, nthB: payload.nthB, count: count)

    case pc.NthLastChild.rawValue:
        guard record.auxIndex != WebCore.CSSSelectorRecord.noIndex else { return false }
        let payload = storage.rarePayloadAt(record.auxIndex)
        let parent = element.parentElement()
        if payload.sublistIndex != WebCore.CSSSelectorRecord.noIndex,
            let sublist = storage.sublistAt(payload.sublistIndex)
        {
            return matchNthLastChildWithSublist(
                &frame,
                &backend,
                element: element,
                parent: parent,
                sublist: sublist,
                nthA: payload.nthA,
                nthB: payload.nthB
            )
        }
        if !parent.isNull() {
            let rel: StyleRelationKind =
                frame.context.isSubjectOrAdjacentElement
                ? .childrenAffectedByBackwardPositionalRules : .descendantsAffectedByBackwardPositionalRules
            recordStyleRelation(frame.session, &backend, parent, rel)
            if frame.session.resolvingMode != .queryingRules && (parent.fastFlags() & (1 << 8)) == 0 { return false }
        }
        let count: Int64 = 1 &+ countElementsAfterCursor(element)
        return matchNthEquation(nthA: payload.nthA, nthB: payload.nthB, count: count)

    default:
        return checkElementPseudoClassOnElement(
            &frame,
            &backend,
            storage: storage,
            records: records,
            record: record,
            element: element
        )
    }
}

@inline(never)
private func checkElementPseudoClassOnElement<Backend: SelectorCheckingBackend & ~Copyable>(
    _ frame: inout CheckingFrame,
    _ backend: inout Backend,
    storage: borrowing WebCore.CSSSelectorListStorage,
    records: Span<WebCore.CSSSelectorRecord>,
    record: WebCore.CSSSelectorRecord,
    element: WebCore.ElementCursor
) -> Bool {
    guard let elem = element.targetElement() else {
        return false
    }
    let pc = WebCore.CSSSelectorPseudoClass.self

    switch record.pseudoType {
    case pc.Empty.rawValue:
        let isEmpty = WebCore.elementIsEmptyForSelector(elem)
        recordStyleRelation(frame.session, &backend, element, .affectedByEmpty, value: isEmpty ? 1 : 0)
        return isEmpty

    case pc.FirstOfType.rawValue:
        let parent = element.parentElement()
        if !parent.isNull() {
            let rel: StyleRelationKind =
                frame.context.isSubjectOrAdjacentElement
                ? .childrenAffectedByForwardPositionalRules : .descendantsAffectedByForwardPositionalRules
            recordStyleRelation(frame.session, &backend, parent, rel)
        }
        return isFirstOfType(elem, typeQName: WebCore.elementTagQNameCopy(copy elem))

    case pc.LastOfType.rawValue:
        let parent = element.parentElement()
        if !parent.isNull() {
            let rel: StyleRelationKind =
                frame.context.isSubjectOrAdjacentElement
                ? .childrenAffectedByBackwardPositionalRules : .descendantsAffectedByBackwardPositionalRules
            recordStyleRelation(frame.session, &backend, parent, rel)
            if frame.session.resolvingMode != .queryingRules && (parent.fastFlags() & (1 << 8)) == 0 { return false }
        }
        return isLastOfType(elem, typeQName: WebCore.elementTagQNameCopy(copy elem))

    case pc.OnlyOfType.rawValue:
        let parent = element.parentElement()
        if !parent.isNull() {
            let forwardRel: StyleRelationKind =
                frame.context.isSubjectOrAdjacentElement
                ? .childrenAffectedByForwardPositionalRules : .descendantsAffectedByForwardPositionalRules
            recordStyleRelation(frame.session, &backend, parent, forwardRel)
            let backwardRel: StyleRelationKind =
                frame.context.isSubjectOrAdjacentElement
                ? .childrenAffectedByBackwardPositionalRules : .descendantsAffectedByBackwardPositionalRules
            recordStyleRelation(frame.session, &backend, parent, backwardRel)
            if frame.session.resolvingMode != .queryingRules && (parent.fastFlags() & (1 << 8)) == 0 { return false }
        }
        let qname = WebCore.elementTagQNameCopy(copy elem)
        if !isFirstOfType(elem, typeQName: qname) { return false }
        return isLastOfType(elem, typeQName: qname)

    case pc.PlaceholderShown.rawValue:
        return WebCore.elementIsPlaceholderVisible(elem)

    case pc.Heading.rawValue:
        return matchesHeadingPseudoClass(elem, record: record, storage: storage)

    case pc.NthOfType.rawValue:
        guard record.auxIndex != WebCore.CSSSelectorRecord.noIndex else { return false }
        let payload = storage.rarePayloadAt(record.auxIndex)
        let parent = element.parentElement()
        if !parent.isNull() {
            let rel: StyleRelationKind =
                frame.context.isSubjectOrAdjacentElement
                ? .childrenAffectedByForwardPositionalRules : .descendantsAffectedByForwardPositionalRules
            recordStyleRelation(frame.session, &backend, parent, rel)
        }
        let count: Int64 = 1 &+ countElementsOfTypeBefore(elem, typeQName: WebCore.elementTagQNameCopy(copy elem))
        return matchNthEquation(nthA: payload.nthA, nthB: payload.nthB, count: count)

    case pc.NthLastOfType.rawValue:
        guard record.auxIndex != WebCore.CSSSelectorRecord.noIndex else { return false }
        let payload = storage.rarePayloadAt(record.auxIndex)
        let parent = element.parentElement()
        if !parent.isNull() {
            let rel: StyleRelationKind =
                frame.context.isSubjectOrAdjacentElement
                ? .childrenAffectedByBackwardPositionalRules : .descendantsAffectedByBackwardPositionalRules
            recordStyleRelation(frame.session, &backend, parent, rel)
            if frame.session.resolvingMode != .queryingRules && (parent.fastFlags() & (1 << 8)) == 0 { return false }
        }
        let count: Int64 = 1 &+ countElementsOfTypeAfter(elem, typeQName: WebCore.elementTagQNameCopy(copy elem))
        return matchNthEquation(nthA: payload.nthA, nthB: payload.nthB, count: count)

    case pc.Target.rawValue:
        return WebCore.elementIsTargetOrForced(elem)

    case pc.Autofill.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 10)
    case pc.WebKitAutofillStrongPassword.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 11)
    case pc.WebKitAutofillStrongPasswordViewable.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 12)
    case pc.WebKitAutofillAndObscured.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 13)

    case pc.WebKitDrag.rawValue:
        return WebCore.elementIsBeingDragged(elem)

    case pc.Focus.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 45)
    case pc.FocusVisible.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 46)
    case pc.FocusWithin.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 47)

    case pc.Hover.rawValue:
        var allowHover = frame.session.strictParsing || (element.fastFlags() & (1 << 9)) != 0
        if !allowHover {
            allowHover = canMatchHoverOrActiveInQuirksMode(
                storage: storage,
                records: records,
                context: frame.context
            )
        }
        return allowHover ? WebCore.elementIsHoveredOrForced(elem) : false

    case pc.Active.rawValue:
        var allowActive = frame.session.strictParsing || (element.fastFlags() & (1 << 9)) != 0
        if !allowActive {
            allowActive = canMatchHoverOrActiveInQuirksMode(
                storage: storage,
                records: records,
                context: frame.context
            )
        }
        return allowActive ? WebCore.elementIsActiveOrForced(elem) : false

    case pc.Default.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 14)
    case pc.Disabled.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 15)
    case pc.Enabled.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 16)
    case pc.ReadOnly.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 27)
    case pc.ReadWrite.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 28)
    case pc.Optional.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 22)
    case pc.Required.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 23)
    case pc.Valid.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 24)
    case pc.Invalid.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 21)
    case pc.Checked.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 18)
    case pc.Indeterminate.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 29)
    case pc.InRange.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 19)
    case pc.OutOfRange.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 20)
    case pc.UserInvalid.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 51)
    case pc.UserValid.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 52)

    case pc.Root.rawValue:
        if element == element.step(WebCore.ElementCursor(), 2) { return true }
        #if ENABLE_VIDEO
        if (element.fastFlags() & (1 << 15)) != 0, atomEqualsASCII(WebCore.elementUserAgentPartCopy(elem), "cue") {
            return true
        }
        #endif
        return false

    case pc.Lang.rawValue:
        return matchesLangRecord(elem, record: record, storage: storage)

    #if ENABLE_FULLSCREEN_API
    case pc.Fullscreen.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 30)
    case pc.InternalAnimatingFullscreenTransition.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 31)
    case pc.InternalFullscreenDocument.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 32)
    case pc.InternalInWindowFullscreen.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 33)
    #endif

    #if ENABLE_PICTURE_IN_PICTURE_API
    case pc.PictureInPicture.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 34)
    #endif

    #if ENABLE_MODEL_ELEMENT_IMMERSIVE
    case pc.Immersive.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 35)
    #endif

    #if ENABLE_VIDEO
    case pc.Future.rawValue: return WebCore.cssSelectorMatchesTestPredicate(elem, 36)
    case pc.Past.rawValue: return WebCore.cssSelectorMatchesTestPredicate(elem, 37)
    case pc.Playing.rawValue: return WebCore.cssSelectorMatchesTestPredicate(elem, 38)
    case pc.Paused.rawValue: return WebCore.cssSelectorMatchesTestPredicate(elem, 39)
    case pc.Seeking.rawValue: return WebCore.cssSelectorMatchesTestPredicate(elem, 40)
    case pc.Buffering.rawValue: return WebCore.cssSelectorMatchesTestPredicate(elem, 41)
    case pc.Stalled.rawValue: return WebCore.cssSelectorMatchesTestPredicate(elem, 42)
    case pc.Muted.rawValue: return WebCore.cssSelectorMatchesTestPredicate(elem, 43)
    case pc.VolumeLocked.rawValue: return WebCore.cssSelectorMatchesTestPredicate(elem, 44)
    #endif

    case pc.State.rawValue:
        guard record.auxIndex != WebCore.CSSSelectorRecord.noIndex else { return false }
        return WebCore.elementHasCustomState(elem, storage.atomAt(storage.rarePayloadAt(record.auxIndex).argumentAtom))

    case pc.Defined.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 1)
    case pc.WindowInactive.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 25)

    case pc.Horizontal.rawValue,
        pc.Vertical.rawValue,
        pc.Decrement.rawValue,
        pc.Increment.rawValue,
        pc.Start.rawValue,
        pc.End.rawValue,
        pc.DoubleButton.rawValue,
        pc.SingleButton.rawValue,
        pc.NoButton.rawValue,
        pc.CornerPresent.rawValue:
        return false

    case pc.Dir.rawValue:
        guard record.auxIndex != WebCore.CSSSelectorRecord.noIndex else { return false }
        return matchesDirPseudoClass(elem, argument: storage.atomAt(storage.rarePayloadAt(record.auxIndex).argumentAtom))

    #if ENABLE_ATTACHMENT_ELEMENT
    case pc.AppleHasAttachment.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 26)
    #endif

    case pc.InternalHTMLDocument.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 2)
    case pc.InternalMediaDocument.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 17)
    case pc.InternalSelectPopover.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 57)
    case pc.InternalSelectPreferredSizeOne.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 58)
    case pc.InternalUsesMenulist.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 56)

    case pc.Open.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 50)
    case pc.PopoverOpen.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 49)
    case pc.Modal.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 48)
    case pc.ActiveViewTransition.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 3)
    case pc.ActiveViewTransitionType.rawValue:
        return matchesActiveViewTransitionTypePseudoClass(elem, record: record, storage: storage)
    case pc.EvenLessGood.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 53)
    case pc.Optimum.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 54)
    case pc.Suboptimum.rawValue:
        return WebCore.cssSelectorMatchesTestPredicate(elem, 55)

    default:
        return false
    }
}

@inline(never)
private func elementMatchesPartSelector(
    _ element: WebCore.ElementCursor,
    record: WebCore.CSSSelectorRecord,
    storage: borrowing WebCore.CSSSelectorListStorage,
    styleScopeOrdinal: Int32
) -> Bool {
    guard record.auxIndex != WebCore.CSSSelectorRecord.noIndex, record.listCount > 0 else {
        return false
    }
    guard (element.fastFlags() & (1 << 17)) != 0 else {
        return false
    }
    let payload = storage.rarePayloadAt(record.auxIndex)
    let matchingHostCursor: WebCore.ElementCursor
    if styleScopeOrdinal == scopeOrdinalElement || styleScopeOrdinal == -1 {
        matchingHostCursor = element.step(WebCore.ElementCursor(), 11)
    } else if let elem = element.targetElement(), let scopeHost = WebCore.hostForScopeOrdinal(elem, styleScopeOrdinal) {
        matchingHostCursor = WebCore.makeElementCursor(scopeHost)
    } else {
        matchingHostCursor = WebCore.ElementCursor()
    }
    return WebCore.cursorMatchesPartNames(
        element,
        matchingHostCursor,
        storage,
        payload.listOffset,
        UInt32(record.listCount)
    )
}

@inline(never)
private func checkElementPseudoElement<Backend: SelectorCheckingBackend & ~Copyable>(
    _ frame: inout CheckingFrame,
    _ backend: inout Backend,
    storage: borrowing WebCore.CSSSelectorListStorage,
    record: WebCore.CSSSelectorRecord,
    element: WebCore.ElementCursor
) -> Bool {
    let pe = WebCore.CSSSelectorPseudoElement.self

    switch record.pseudoType {
    #if ENABLE_VIDEO
    case pe.Cue.rawValue:
        guard let sublist = sublistStorage(for: record, in: storage) else { return true }
        let subList = WebCore.CSSSelectorList(sublist)
        let subRecords: Span<WebCore.CSSSelectorRecord> = subList.records()
        let subCount = subRecords.count
        let savedContext = frame.context
        let savedPseudos = frame.collectedPseudoElements
        var subStart: UInt32 = 0
        while Int(subStart) < subCount {
            var subContext = savedContext
            subContext.selectorIndex = subStart
            subContext.firstSelectorOfFragment = subStart
            subContext.inFunctionalPseudoClass = true
            subContext.pseudoElementEffective = false
            frame.context = subContext
            frame.collectedPseudoElements = PseudoElementMask()
            let result = matchRecursively(
                &frame,
                &backend,
                storage: sublist,
                records: subRecords,
                element: element
            )
            if result.status == .matches {
                frame.context = savedContext
                frame.collectedPseudoElements = savedPseudos
                return true
            }
            subStart = nextComplexSpanStart(subRecords, from: subStart)
        }
        frame.context = savedContext
        frame.collectedPseudoElements = savedPseudos
        return false
    #endif

    case pe.Slotted.rawValue:
        let ff = element.fastFlags()
        guard (ff & (1 << 16)) != 0 && (ff & ((1 << 22) | (1 << 10))) != ((1 << 22) | (1 << 10)) else { return false }
        guard let sublist = sublistStorage(for: record, in: storage) else { return false }
        let subList = WebCore.CSSSelectorList(sublist)
        let subRecords: Span<WebCore.CSSSelectorRecord> = subList.records()
        guard !subRecords.isEmpty else { return false }
        let savedContext = frame.context
        let savedPseudos = frame.collectedPseudoElements
        var subContext = savedContext
        subContext.selectorIndex = 0
        subContext.firstSelectorOfFragment = 0
        subContext.pseudoElementEffective = false
        subContext.inFunctionalPseudoClass = true
        frame.context = subContext
        frame.collectedPseudoElements = PseudoElementMask()
        let result = matchRecursively(
            &frame,
            &backend,
            storage: sublist,
            records: subRecords,
            element: element
        )
        frame.context = savedContext
        frame.collectedPseudoElements = savedPseudos
        return result.status == .matches

    case pe.Part.rawValue:
        return elementMatchesPartSelector(
            element,
            record: record,
            storage: storage,
            styleScopeOrdinal: frame.session.styleScopeOrdinal
        )

    case pe.Highlight.rawValue,
        pe.ViewTransitionGroup.rawValue,
        pe.ViewTransitionImagePair.rawValue,
        pe.ViewTransitionOld.rawValue,
        pe.ViewTransitionNew.rawValue:
        guard frame.session.requestedPseudoType != noRequestedPseudoType else { return true }
        guard let expectedStyleType = stylePseudoElementType(for: record.pseudoType),
            frame.session.requestedPseudoType == expectedStyleType.rawValue,
            record.auxIndex != WebCore.CSSSelectorRecord.noIndex,
            record.listCount > 0
        else {
            return false
        }
        let payload = storage.rarePayloadAt(record.auxIndex)
        if !matchRequestedPseudoName(frame.session, &backend, storage, payload.listOffset) {
            return false
        }
        if record.listCount == 1 { return true }
        let count = UInt32(record.listCount)
        var i: UInt32 = 1
        while i < count {
            if !backend.checkScopeOrClassCursor(element, 4, storage.atomAt(payload.listOffset &+ i)) {
                return false
            }
            i &+= 1
        }
        return true

    default:
        return true
    }
}

func selectorCheckerIsCompoundAllowedToMatchFeaturelessShadowHost(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    firstInCompound: UInt32
) -> Bool {
    isCompoundAllowedToMatchFeaturelessShadowHost(storage, firstInCompound: firstInCompound)
}

func selectorCheckerAttributeChangeAffects(
    isHTMLElement: Bool,
    documentIsHTML: Bool,
    attributeName: borrowing WebCore.QualifiedName,
    oldValue: WTF.AtomString,
    newValue: WTF.AtomString,
    record: WebCore.CSSSelectorRecord,
    storage: borrowing WebCore.CSSSelectorListStorage
) -> Bool {
    guard isAttributeSelectorMatch(record.match) else { return false }
    let isSetMatch = record.match == WebCore.CSSSelector.Match.Set.rawValue
    if isSetMatch && oldValue.isNull() == newValue.isNull() {
        return false
    }
    let selectorAttr = storage.qnameAt(record.primaryIndex)
    let selectorLocal =
        (isHTMLElement && documentIsHTML)
        ? WebCore.qualifiedNameLocalNameLowercaseCopy(selectorAttr)
        : WebCore.qualifiedNameLocalNameCopy(selectorAttr)
    if !attributeQNameMatchesSelector(
        attributeName,
        selectorPrefix: WebCore.qualifiedNamePrefixCopy(selectorAttr),
        selectorLocalName: selectorLocal,
        selectorNamespaceURI: WebCore.qualifiedNameNamespaceURICopy(selectorAttr)
    ) {
        return false
    }
    if isSetMatch {
        return true
    }
    let caseSensitive = resolveAttributeCaseSensitivity(
        attributeMatchType: record.attributeMatchType,
        selectorAttr: selectorAttr,
        documentIsHTML: documentIsHTML,
        isHTMLElement: isHTMLElement
    )
    let selectorValue = storage.atomAt(record.auxIndex)
    let matchesOld = attributeValueMatches(
        oldValue,
        match: record.match,
        selectorValue: selectorValue,
        caseSensitive: caseSensitive
    )
    let matchesNew = attributeValueMatches(
        newValue,
        match: record.match,
        selectorValue: selectorValue,
        caseSensitive: caseSensitive
    )
    return matchesOld != matchesNew
}

func selectorCheckerAttributeSelectorMatches(
    _ element: borrowing WebCore.Element,
    attributeName: WebCore.QualifiedName,
    attributeValue: WTF.AtomString,
    storage: borrowing WebCore.CSSSelectorListStorage,
    selectorIndex: UInt32
) -> Bool {
    let record = storage.recordAt(selectorIndex)
    guard isAttributeSelectorMatch(record.match) else { return false }
    let cursor = WebCore.makeElementCursor(element)
    let ff = cursor.fastFlags()
    let isHTMLElement = (ff & (1 << 3)) != 0
    let documentIsHTML = (ff & (1 << 13)) != 0
    let selectorAttr = storage.qnameAt(record.primaryIndex)
    let selectorLocal =
        (isHTMLElement && documentIsHTML)
        ? WebCore.qualifiedNameLocalNameLowercaseCopy(selectorAttr)
        : WebCore.qualifiedNameLocalNameCopy(selectorAttr)
    if !attributeQNameMatchesSelector(
        attributeName,
        selectorPrefix: WebCore.qualifiedNamePrefixCopy(selectorAttr),
        selectorLocalName: selectorLocal,
        selectorNamespaceURI: WebCore.qualifiedNameNamespaceURICopy(selectorAttr)
    ) {
        return false
    }
    let caseSensitive = resolveAttributeCaseSensitivity(
        attributeMatchType: record.attributeMatchType,
        selectorAttr: selectorAttr,
        documentIsHTML: documentIsHTML,
        isHTMLElement: isHTMLElement
    )
    return attributeValueMatches(
        attributeValue,
        match: record.match,
        selectorValue: storage.atomAt(record.auxIndex),
        caseSensitive: caseSensitive
    )
}

func selectorCheckerMatchRecords(
    _ records: Span<WebCore.CSSSelectorRecord>,
    _ element: WebCore.ElementCursor,
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ packedCtx: UInt64,
    _ checker: inout WebCore.SelectorCheckingFacade
) -> Bool {
    guard !records.isEmpty, !element.isNull() else { return false }
    let hasRequestedPseudoElement = (packedCtx & (1 << 17)) != 0
    let styleScopeOrdinal = Int32(bitPattern: UInt32(truncatingIfNeeded: packedCtx >> 32))
    let isStrictParsing = (packedCtx & (1 << 26)) != 0
    let resolvingMode = SelectorResolvingMode(rawMode: UInt8(truncatingIfNeeded: packedCtx))
    let requestedPseudoType: UInt8 =
        hasRequestedPseudoElement ? UInt8(truncatingIfNeeded: packedCtx >> 8) : noRequestedPseudoType

    var sFlags: UInt16 = ActiveCheckingSession.flagUseFacadeScope | ActiveCheckingSession.flagUseFacadeHasScope
    if isStrictParsing { sFlags |= ActiveCheckingSession.flagStrictParsing }
    if (packedCtx & (1 << 25)) != 0 { sFlags |= ActiveCheckingSession.flagIsHTMLDocument }
    if (packedCtx & (1 << 18)) != 0 { sFlags |= ActiveCheckingSession.flagHasScopeNode }
    if (packedCtx & (1 << 19)) != 0 { sFlags |= ActiveCheckingSession.flagScopeIsDocumentNode }
    if (packedCtx & (1 << 20)) != 0 { sFlags |= ActiveCheckingSession.flagMatchesAllHasScopes }
    if (packedCtx & (1 << 21)) != 0 { sFlags |= ActiveCheckingSession.flagIsEvaluatingScopingRoot }
    if (packedCtx & (1 << 22)) != 0 { sFlags |= ActiveCheckingSession.flagScopingRootMatchesVisited }
    if (packedCtx & (1 << 23)) != 0 { sFlags |= ActiveCheckingSession.flagDisallowHasPseudoClass }
    if (packedCtx & (1 << 24)) != 0 { sFlags |= ActiveCheckingSession.flagHasCacheEnabled }
    if resolvingMode == .resolvingStyle { sFlags |= ActiveCheckingSession.flagNeedsRelations }

    let requestedPseudoNameId: UInt64 =
        hasRequestedPseudoElement ? WebCore.atomStringIdentity(checker.requestedPseudoName()) : 0
    let session = ActiveCheckingSession(
        requestedPseudoNameId: requestedPseudoNameId,
        styleScopeOrdinal: styleScopeOrdinal,
        sessionFlags: sFlags,
        resolvingMode: resolvingMode,
        requestedPseudoType: requestedPseudoType
    )

    let visitedMode: VisitedMatchMode = (resolvingMode == .queryingRules) ? .disabled : .enabled
    var context = LocalSelectorContext(
        selectorIndex: 0,
        firstSelectorOfFragment: 0,
        visitedMatchMode: visitedMode,
        requestedPseudoType: requestedPseudoType
    )
    if session.styleScopeOrdinal == scopeOrdinalShadow { context.mustMatchHostPseudoClass = true }
    var frame = CheckingFrame(
        session: session,
        context: context,
        collectedPseudoElements: PseudoElementMask()
    )

    if (packedCtx & (1 << 16)) != 0 {
        let hostRecord = records[0]
        let hostMatched = matchHostPseudoClassRecord(
            &frame,
            &checker,
            record: hostRecord,
            storage: storage,
            element: element
        )
        let hostFlags: UInt8 =
            (frame.session.matchedInsideScope ? 2 : 0) | (frame.session.scopingRootMatchesVisited ? 4 : 0)
        if hostFlags != 0 { checker.commitResult(0, hostFlags) }
        return hostMatched
    }

    let result = matchRecursively(
        &frame,
        &checker,
        storage: storage,
        records: records,
        element: element
    )

    var commitFlags: UInt8 =
        (frame.session.matchedInsideScope ? 2 : 0) | (frame.session.scopingRootMatchesVisited ? 4 : 0)
    if result.status != .matches {
        if commitFlags != 0 { checker.commitResult(0, commitFlags) }
        return false
    }
    if requestedPseudoType != noRequestedPseudoType {
        if commitFlags != 0 { checker.commitResult(0, commitFlags) }
        return frame.collectedPseudoElements.containsRaw(requestedPseudoType)
    }
    if !frame.collectedPseudoElements.isEmpty {
        if resolvingMode == .resolvingStyle { commitFlags |= 1 }
        if commitFlags != 0 { checker.commitResult(frame.collectedPseudoElements.publicMask, commitFlags) }
        return resolvingMode == .styleInvalidation || result.matchKind == .element
    }
    if commitFlags != 0 { checker.commitResult(0, commitFlags) }
    return true
}

func selectorCheckerMatchScopeFast(
    storage: borrowing WebCore.CSSSelectorListStorage,
    startIndex: UInt32,
    candidate: WebCore.ElementCursor,
    scopeRoot: WebCore.ElementCursor,
    scopeIsDocument: Bool,
    hasExplicitScope: Bool,
    resolvingMode: UInt8,
    styleScopeOrdinal: Int8,
    isEvaluatingScopingRoot: Bool,
    collector: inout WebCore.Style.ElementRuleCollectorFacade
) -> (matched: Bool, scopingRootMatchesVisited: Bool) {
    if candidate.isNull() { return (false, false) }
    let qf = candidate.fastFlags()
    let isStrictParsing = (qf & (1 << 14)) != 0
    if isStrictParsing && styleScopeOrdinal == 0 {
        let fast = WebCore.cursorMatchesRightmostCompoundFast(candidate, storage, false, startIndex)
        if fast == 0 { return (false, false) }
        if fast == 1 { return (true, false) }
    }
    let list = WebCore.CSSSelectorList(storage)
    let records: Span<WebCore.CSSSelectorRecord> = list.records()
    guard Int(startIndex) < records.count else { return (false, false) }
    let mode = SelectorResolvingMode(rawMode: resolvingMode)
    var sFlags: UInt16 = 0
    if isStrictParsing { sFlags |= ActiveCheckingSession.flagStrictParsing }
    if (qf & (1 << 13)) != 0 { sFlags |= ActiveCheckingSession.flagIsHTMLDocument }
    if hasExplicitScope {
        sFlags |= ActiveCheckingSession.flagHasScopeNode
        if scopeIsDocument { sFlags |= ActiveCheckingSession.flagScopeIsDocumentNode }
    }
    if isEvaluatingScopingRoot { sFlags |= ActiveCheckingSession.flagIsEvaluatingScopingRoot }
    if mode == .resolvingStyle { sFlags |= ActiveCheckingSession.flagNeedsRelations }

    let session = ActiveCheckingSession(
        scopeCursor: (hasExplicitScope && !scopeIsDocument) ? scopeRoot : WebCore.ElementCursor(),
        styleScopeOrdinal: Int32(styleScopeOrdinal),
        sessionFlags: sFlags,
        resolvingMode: mode,
        requestedPseudoType: noRequestedPseudoType
    )
    let visitedMode: VisitedMatchMode = (mode == .queryingRules) ? .disabled : .enabled
    var context = LocalSelectorContext(
        selectorIndex: startIndex,
        firstSelectorOfFragment: startIndex,
        visitedMatchMode: visitedMode
    )
    if session.styleScopeOrdinal == scopeOrdinalShadow { context.mustMatchHostPseudoClass = true }
    var frame = CheckingFrame(
        session: session,
        context: context,
        collectedPseudoElements: PseudoElementMask()
    )
    let result = matchRecursively(
        &frame,
        &collector,
        storage: storage,
        records: records,
        element: candidate
    )
    if result.status != .matches { return (false, frame.session.scopingRootMatchesVisited) }
    if !frame.collectedPseudoElements.isEmpty {
        return (mode == .styleInvalidation || result.matchKind == .element, frame.session.scopingRootMatchesVisited)
    }
    return (true, frame.session.scopingRootMatchesVisited)
}

func selectorCheckerMatchCollectorNoJITFast(
    storage: borrowing WebCore.CSSSelectorListStorage,
    startIndex: UInt32,
    element: WebCore.ElementCursor,
    scopeRoot: WebCore.ElementCursor,
    scopeIsDocument: Bool,
    hasExplicitScope: Bool,
    scopingRootMatchesVisited: Bool,
    hasSelectorMatchingState: Bool,
    resolvingMode: UInt8,
    requestedPseudoType: UInt8,
    requestedPseudoName: WTF.AtomString,
    styleScopeOrdinal: Int8,
    collector: inout WebCore.Style.ElementRuleCollectorFacade
) -> (matched: Bool, publicPseudoMask: UInt32) {
    let list = WebCore.CSSSelectorList(storage)
    return selectorCheckerMatchCollectorNoJITWithList(
        storage: storage,
        list: list,
        startIndex: startIndex,
        element: element,
        scopeRoot: scopeRoot,
        scopeIsDocument: scopeIsDocument,
        hasExplicitScope: hasExplicitScope,
        scopingRootMatchesVisited: scopingRootMatchesVisited,
        hasSelectorMatchingState: hasSelectorMatchingState,
        resolvingMode: resolvingMode,
        requestedPseudoType: requestedPseudoType,
        requestedPseudoName: requestedPseudoName,
        styleScopeOrdinal: styleScopeOrdinal,
        skipRightmostFast: false,
        collector: &collector
    )
}

func selectorCheckerMatchCollectorNoJITWithList(
    storage: borrowing WebCore.CSSSelectorListStorage,
    list: borrowing WebCore.CSSSelectorList,
    startIndex: UInt32,
    element: WebCore.ElementCursor,
    scopeRoot: WebCore.ElementCursor,
    scopeIsDocument: Bool,
    hasExplicitScope: Bool,
    scopingRootMatchesVisited: Bool,
    hasSelectorMatchingState: Bool,
    resolvingMode: UInt8,
    requestedPseudoType: UInt8,
    requestedPseudoName: WTF.AtomString,
    styleScopeOrdinal: Int8,
    skipRightmostFast: Bool,
    collector: inout WebCore.Style.ElementRuleCollectorFacade
) -> (matched: Bool, publicPseudoMask: UInt32) {
    if element.isNull() { return (false, 0) }
    let hasReqPseudo = requestedPseudoType != noRequestedPseudoType
    let qf = element.fastFlags()
    let isStrictParsing = (qf & (1 << 14)) != 0
    if !skipRightmostFast && isStrictParsing && !hasReqPseudo && styleScopeOrdinal == 0 {
        let fast = WebCore.cursorMatchesRightmostCompoundFast(element, storage, false, startIndex)
        if fast == 0 { return (false, 0) }
        if fast == 1 { return (true, 0) }
    }
    let records: Span<WebCore.CSSSelectorRecord> = list.records()
    guard Int(startIndex) < records.count else { return (false, 0) }
    let mode = SelectorResolvingMode(rawMode: resolvingMode)
    var sFlags: UInt16 = 0
    if isStrictParsing { sFlags |= ActiveCheckingSession.flagStrictParsing }
    if (qf & (1 << 13)) != 0 { sFlags |= ActiveCheckingSession.flagIsHTMLDocument }
    if hasExplicitScope {
        sFlags |= ActiveCheckingSession.flagHasScopeNode
        if scopeIsDocument { sFlags |= ActiveCheckingSession.flagScopeIsDocumentNode }
        if scopingRootMatchesVisited { sFlags |= ActiveCheckingSession.flagScopingRootMatchesVisited }
    }
    if hasSelectorMatchingState { sFlags |= ActiveCheckingSession.flagHasCacheEnabled }
    if mode == .resolvingStyle { sFlags |= ActiveCheckingSession.flagNeedsRelations }

    var precomputedVT: UInt8 = 0xFF
    if hasReqPseudo {
        let pt = WebCore.PseudoElementType.self
        if requestedPseudoType == pt.ViewTransitionGroup.rawValue
            || requestedPseudoType == pt.ViewTransitionOld.rawValue
            || requestedPseudoType == pt.ViewTransitionNew.rawValue
        {
            if let elem = element.targetElement() {
                precomputedVT = WebCore.elementViewTransitionNamedElementState(elem, requestedPseudoName)
            }
        } else if requestedPseudoType == pt.UserAgentPartFallback.rawValue {
            var scanIdx = startIndex
            let recCount = records.count
            while Int(scanIdx) < recCount {
                let rec = records[Int(scanIdx)]
                if rec.match == WebCore.CSSSelector.Match.PseudoElement.rawValue
                    && rec.pseudoType == WebCore.CSSSelectorPseudoElement.Picker.rawValue
                    && rec.auxIndex != WebCore.CSSSelectorRecord.noIndex
                    && rec.listCount > 0
                {
                    sFlags |= ActiveCheckingSession.flagHasPrecomputedPicker
                    let payload = storage.rarePayloadAt(rec.auxIndex)
                    if atomEqualsPickerFunction(requestedPseudoName, argument: storage.atomAt(payload.listOffset)) {
                        sFlags |= ActiveCheckingSession.flagPrecomputedPickerMatched
                    }
                    break
                }
                guard rec.relation == WebCore.CSSSelector.Relation.Subselector.rawValue,
                    let next = precedingIndex(after: rec, at: scanIdx, count: recCount)
                else { break }
                scanIdx = next
            }
        }
    }

    let session = ActiveCheckingSession(
        scopeCursor: (hasExplicitScope && !scopeIsDocument) ? scopeRoot : WebCore.ElementCursor(),
        requestedPseudoNameId: hasReqPseudo ? WebCore.atomStringIdentity(requestedPseudoName) : 0,
        styleScopeOrdinal: Int32(styleScopeOrdinal),
        sessionFlags: sFlags,
        resolvingMode: mode,
        requestedPseudoType: requestedPseudoType,
        precomputedViewTransitionState: precomputedVT
    )
    let visitedMode: VisitedMatchMode = (mode == .queryingRules) ? .disabled : .enabled
    var context = LocalSelectorContext(
        selectorIndex: startIndex,
        firstSelectorOfFragment: startIndex,
        visitedMatchMode: visitedMode,
        requestedPseudoType: requestedPseudoType
    )
    if session.styleScopeOrdinal == scopeOrdinalShadow { context.mustMatchHostPseudoClass = true }
    var frame = CheckingFrame(
        session: session,
        context: context,
        collectedPseudoElements: PseudoElementMask()
    )
    let result = matchRecursively(
        &frame,
        &collector,
        storage: storage,
        records: records,
        element: element
    )
    if result.status != .matches { return (false, 0) }
    if requestedPseudoType != noRequestedPseudoType {
        return (frame.collectedPseudoElements.containsRaw(requestedPseudoType), 0)
    }
    if !frame.collectedPseudoElements.isEmpty {
        let mask = (mode == .resolvingStyle) ? frame.collectedPseudoElements.publicMask : 0
        return (mode == .styleInvalidation || result.matchKind == .element, mask)
    }
    return (true, 0)
}

func selectorCheckerMatchInvalidationFast(
    storage: borrowing WebCore.CSSSelectorListStorage,
    startIndex: UInt32,
    element: WebCore.ElementCursor,
    scopeOrdinal: Int8,
    matchesAllHasScopes: Bool
) -> Bool {
    if element.isNull() { return false }
    let qf = element.fastFlags()
    let isStrictParsing = (qf & (1 << 14)) != 0
    if isStrictParsing && scopeOrdinal == 0 {
        let fast = WebCore.cursorMatchesRightmostCompoundFast(element, storage, false, startIndex)
        if fast == 0 { return false }
        if fast == 1 { return true }
    }
    let list = WebCore.CSSSelectorList(storage)
    let records: Span<WebCore.CSSSelectorRecord> = list.records()
    guard Int(startIndex) < records.count else { return false }
    var sFlags: UInt16 = ActiveCheckingSession.flagHasCacheEnabled
    if isStrictParsing { sFlags |= ActiveCheckingSession.flagStrictParsing }
    if (qf & (1 << 13)) != 0 { sFlags |= ActiveCheckingSession.flagIsHTMLDocument }
    if matchesAllHasScopes { sFlags |= ActiveCheckingSession.flagMatchesAllHasScopes }

    let session = ActiveCheckingSession(
        styleScopeOrdinal: Int32(scopeOrdinal),
        sessionFlags: sFlags,
        resolvingMode: .styleInvalidation,
        requestedPseudoType: noRequestedPseudoType
    )
    var context = LocalSelectorContext(
        selectorIndex: startIndex,
        firstSelectorOfFragment: startIndex,
        visitedMatchMode: .enabled
    )
    if session.styleScopeOrdinal == scopeOrdinalShadow { context.mustMatchHostPseudoClass = true }
    var frame = CheckingFrame(
        session: session,
        context: context,
        collectedPseudoElements: PseudoElementMask()
    )
    var backend = InvalidationCheckingBackend()
    let result = matchRecursively(
        &frame,
        &backend,
        storage: storage,
        records: records,
        element: element
    )
    return result.status == .matches
}

private let linkMatchNone: UInt32 = 0
private let linkMatchLink: UInt32 = 1
private let linkMatchVisited: UInt32 = 2
private let linkMatchAll: UInt32 = 3

func selectorCheckerDetermineLinkMatchTypeWithScope(
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    startIndex: UInt32,
    scopingRootLinkMatchType: UInt32
) -> UInt32 {
    let count = storage.recordCount()
    guard startIndex < count else {
        return linkMatchAll
    }
    let matchPseudoClass = WebCore.CSSSelector.Match.PseudoClass.rawValue
    let pc = WebCore.CSSSelectorPseudoClass.self
    let rel = WebCore.CSSSelector.Relation.self

    var linkMatchType = linkMatchAll
    var currentIndex: UInt32? = startIndex
    while let idx = currentIndex {
        let record = storage.recordAt(idx)
        if record.match == matchPseudoClass {
            switch record.pseudoType {
            case pc.Link.rawValue:
                linkMatchType &= ~linkMatchVisited
            case pc.Visited.rawValue:
                linkMatchType &= ~linkMatchLink
            case pc.Scope.rawValue:
                linkMatchType &= scopingRootLinkMatchType
            default:
                break
            }
        }
        if record.relation == rel.Subselector.rawValue {
            currentIndex = precedingRecordIndex(storage, idx)
            continue
        }
        let isDescendantOrChild =
            record.relation == rel.Child.rawValue
            || record.relation == rel.DescendantSpace.rawValue
        if !isDescendantOrChild {
            return linkMatchType
        }
        if linkMatchType != linkMatchAll {
            return linkMatchType
        }
        currentIndex = precedingRecordIndex(storage, idx)
    }
    return linkMatchType
}

// Bit definitions for compact Element state snapshots in CSSSelectorDOMAccessors.h:
//
// elementCustomAndDocumentFlags(element) -> UInt8:
//   bit 0: isDefinedCustomElement
//   bit 1: isUncustomizedCustomElement
//   bit 2: isHTMLDocument
//   bit 3: isMediaDocument
//   bit 4: isWindowInactive
//   bit 5: hasActiveViewTransition
//   bit 6: hasAttachment
//
// elementInputAndFormFlags(element) -> UInt16:
//   bit 0:  isInputAutofilled
//   bit 1:  hasAutofillStrongPasswordButton
//   bit 2:  isInputAutofilledAndViewable
//   bit 3:  isInputAutofilledAndObscured
//   bit 4:  matchesDefaultPseudoClass
//   bit 5:  isHTMLElement
//   bit 6:  isActuallyDisabled
//   bit 7:  canBeActuallyDisabled
//   bit 8:  isChecked
//   bit 9:  isInRange
//   bit 10: isOutOfRange
//   bit 11: matchesInvalidPseudoClass
//   bit 12: isOptionalFormControl
//   bit 13: isRequiredFormControl
//   bit 14: matchesValidPseudoClass
//   bit 15: matchesReadWritePseudoClass
//
// elementExtendedFormAndUIFlags(element) -> UInt16:
//   bit 0:     matchesIndeterminatePseudoClass
//   bit 1:     matchesUserInvalidPseudoClass
//   bit 2:     matchesUserValidPseudoClass
//   bit 3:     isDialogElement
//   bit 4:     isDialogModal
//   bit 5:     isPopoverShowing
//   bit 6:     isOpenDialogOrDetailsOrSelectOrInputPicker
//   bit 7:     isMeterElement
//   bits 8..9: meterGaugeRegion (0 = Optimum, 1 = Suboptimal, 2 = EvenLessGood)
//   bit 10:    selectUsesMenuList
//   bit 11:    isSelectPopoverElement
//   bit 12:    selectPreferredSizeIsOne
//
// elementFocusFlags(element) -> UInt8:
//   bit 0: forceFocus
//   bit 1: forceFocusVisible
//   bit 2: forceFocusWithin
//   bit 3: elementFocused
//   bit 4: shadowTreeContainsFocusedElement
//   bit 5: hasFocusVisible
//   bit 6: hasFocusWithin
//   bit 7: isFrameFocused
//
// elementFullscreenAndImmersiveFlags(element) -> UInt8:
//   bit 0: hasFullscreenFlag
//   bit 1: shadowRootFullscreenMatchesElement
//   bit 2: isDocumentFullscreenElement
//   bit 3: hasAnyDocumentFullscreenElement
//   bit 4: isAnimatingFullscreen
//   bit 5: isVideoFullscreenModeInWindow
//   bit 6: isPictureInPictureElement
//   bit 7: isImmersiveElement
//
// elementMediaAndVTTFlags(element) -> UInt16:
//   bit 0: isWebVTTElement
//   bit 1: isVTTPastNode
//   bit 2: isMediaElement
//   bit 3: isMediaPaused
//   bit 4: isMediaSeeking
//   bit 5: isMediaBuffering
//   bit 6: isMediaStalled
//   bit 7: isMediaMuted
//   bit 8: isMediaVolumeLocked

private func evaluateSelectorTestPredicate(
    _ element: borrowing WebCore.Element,
    predicateId: UInt8
) -> Bool {
    switch predicateId {
    case 1: // isDefinedElement
        let flags = WebCore.elementCustomAndDocumentFlags(element)
        return (flags & ((1 << 0) | (1 << 1))) != 0

    case 2: // matchesHtmlDocumentPseudoClass
        return (WebCore.elementCustomAndDocumentFlags(element) & (1 << 2)) != 0

    case 3: // matchesActiveViewTransitionPseudoClass
        guard (WebCore.elementSelectorQueryUInt32(element, 24, WTF.AtomString()) & 1) != 0 else {
            return false
        }
        return (WebCore.elementCustomAndDocumentFlags(element) & (1 << 5)) != 0

    case 10: // isAutofilled
        return (WebCore.elementInputAndFormFlags(element) & (1 << 0)) != 0

    case 11: // isAutofilledStrongPassword
        let flags = WebCore.elementInputAndFormFlags(element)
        return (flags & (1 << 0)) != 0 && (flags & (1 << 1)) != 0

    case 12: // isAutofilledStrongPasswordViewable
        return (WebCore.elementInputAndFormFlags(element) & (1 << 2)) != 0

    case 13: // isAutofilledAndObscured
        return (WebCore.elementInputAndFormFlags(element) & (1 << 3)) != 0

    case 14: // matchesDefaultPseudoClass
        return WebCore.elementSelectorQueryUInt32(element, 13, WTF.AtomString()) != 0

    case 15: // matchesDisabledPseudoClass
        let flags = WebCore.elementInputAndFormFlags(element)
        return (flags & (1 << 5)) != 0 && (flags & (1 << 6)) != 0

    case 16: // matchesEnabledPseudoClass
        let flags = WebCore.elementInputAndFormFlags(element)
        return (flags & (1 << 5)) != 0 && (flags & (1 << 7)) != 0 && (flags & (1 << 6)) == 0

    case 17: // isMediaDocument
        return (WebCore.elementCustomAndDocumentFlags(element) & (1 << 3)) != 0

    case 18: // isChecked
        return (WebCore.elementInputAndFormFlags(element) & (1 << 8)) != 0

    case 19: // isInRange
        return (WebCore.elementFormValidationFlags(element) & (1 << 0)) != 0

    case 20: // isOutOfRange
        return (WebCore.elementFormValidationFlags(element) & (1 << 1)) != 0

    case 21: // isInvalid
        return (WebCore.elementFormValidationFlags(element) & (1 << 2)) != 0

    case 22: // isOptionalFormControl
        return (WebCore.elementFormValidationFlags(element) & (1 << 3)) != 0

    case 23: // isRequiredFormControl
        return (WebCore.elementFormValidationFlags(element) & (1 << 4)) != 0

    case 24: // isValid
        return (WebCore.elementFormValidationFlags(element) & (1 << 5)) != 0

    case 25: // isWindowInactive
        return (WebCore.elementCustomAndDocumentFlags(element) & (1 << 4)) != 0

    case 26: // hasAttachment
        #if ENABLE_ATTACHMENT_ELEMENT
        return (WebCore.elementCustomAndDocumentFlags(element) & (1 << 6)) != 0
        #else
        return false
        #endif

    case 27: // matchesReadOnlyPseudoClass
        return (WebCore.elementFormValidationFlags(element) & (1 << 6)) == 0

    case 28: // matchesReadWritePseudoClass
        return (WebCore.elementFormValidationFlags(element) & (1 << 6)) != 0

    case 29: // matchesIndeterminatePseudoClass
        return (WebCore.elementExtendedFormAndUIFlags(element) & (1 << 0)) != 0

    case 30: // matchesFullscreenPseudoClass
        #if ENABLE_FULLSCREEN_API
        let flags = WebCore.elementFullscreenAndImmersiveFlags(element)
        return (flags & (1 << 0)) != 0 || (flags & (1 << 1)) != 0
        #else
        return false
        #endif

    case 31: // matchesAnimatingFullscreenTransitionPseudoClass
        #if ENABLE_FULLSCREEN_API
        let flags = WebCore.elementFullscreenAndImmersiveFlags(element)
        return (flags & (1 << 2)) != 0 && (flags & (1 << 4)) != 0
        #else
        return false
        #endif

    case 32: // matchesFullscreenDocumentPseudoClass
        #if ENABLE_FULLSCREEN_API
        return (WebCore.elementFullscreenAndImmersiveFlags(element) & (1 << 3)) != 0
        #else
        return false
        #endif

    case 33: // matchesInWindowFullscreenPseudoClass
        #if ENABLE_FULLSCREEN_API && ENABLE_VIDEO
        let flags = WebCore.elementFullscreenAndImmersiveFlags(element)
        return (flags & (1 << 2)) != 0 && (flags & (1 << 5)) != 0
        #else
        return false
        #endif

    case 34: // matchesPictureInPicturePseudoClass
        #if ENABLE_PICTURE_IN_PICTURE_API
        return (WebCore.elementFullscreenAndImmersiveFlags(element) & (1 << 6)) != 0
        #else
        return false
        #endif

    case 35: // matchesImmersivePseudoClass
        #if ENABLE_MODEL_ELEMENT_IMMERSIVE
        return (WebCore.elementFullscreenAndImmersiveFlags(element) & (1 << 7)) != 0
        #else
        return false
        #endif

    case 36: // matchesFutureCuePseudoClass
        #if ENABLE_VIDEO
        let flags = WebCore.elementMediaAndVTTFlags(element)
        return (flags & (1 << 0)) != 0 && (flags & (1 << 1)) == 0
        #else
        return false
        #endif

    case 37: // matchesPastCuePseudoClass
        #if ENABLE_VIDEO
        let flags = WebCore.elementMediaAndVTTFlags(element)
        return (flags & (1 << 0)) != 0 && (flags & (1 << 1)) != 0
        #else
        return false
        #endif

    case 38: // matchesPlayingPseudoClass
        #if ENABLE_VIDEO
        let flags = WebCore.elementMediaAndVTTFlags(element)
        return (flags & (1 << 2)) != 0 && (flags & (1 << 3)) == 0
        #else
        return false
        #endif

    case 39: // matchesPausedPseudoClass
        #if ENABLE_VIDEO
        let flags = WebCore.elementMediaAndVTTFlags(element)
        return (flags & (1 << 2)) != 0 && (flags & (1 << 3)) != 0
        #else
        return false
        #endif

    case 40: // matchesSeekingPseudoClass
        #if ENABLE_VIDEO
        let flags = WebCore.elementMediaAndVTTFlags(element)
        return (flags & (1 << 2)) != 0 && (flags & (1 << 4)) != 0
        #else
        return false
        #endif

    case 41: // matchesBufferingPseudoClass
        #if ENABLE_VIDEO
        let flags = WebCore.elementMediaAndVTTFlags(element)
        return (flags & (1 << 2)) != 0 && (flags & (1 << 5)) != 0
        #else
        return false
        #endif

    case 42: // matchesStalledPseudoClass
        #if ENABLE_VIDEO
        let flags = WebCore.elementMediaAndVTTFlags(element)
        return (flags & (1 << 2)) != 0 && (flags & (1 << 6)) != 0
        #else
        return false
        #endif

    case 43: // matchesMutedPseudoClass
        #if ENABLE_VIDEO
        let flags = WebCore.elementMediaAndVTTFlags(element)
        return (flags & (1 << 2)) != 0 && (flags & (1 << 7)) != 0
        #else
        return false
        #endif

    case 44: // matchesVolumeLockedPseudoClass
        #if ENABLE_VIDEO
        let flags = WebCore.elementMediaAndVTTFlags(element)
        return (flags & (1 << 2)) != 0 && (flags & (1 << 8)) != 0
        #else
        return false
        #endif

    case 45: // matchesFocusPseudoClass
        let flags = WebCore.elementFocusFlags(element)
        if (flags & (1 << 0)) != 0 {
            return true
        }
        return ((flags & (1 << 3)) != 0 || (flags & (1 << 4)) != 0) && (flags & (1 << 7)) != 0

    case 46: // matchesFocusVisiblePseudoClass
        let flags = WebCore.elementFocusFlags(element)
        if (flags & (1 << 1)) != 0 {
            return true
        }
        return (flags & (1 << 5)) != 0 && (flags & (1 << 7)) != 0

    case 47: // matchesFocusWithinPseudoClass
        let flags = WebCore.elementFocusFlags(element)
        if (flags & (1 << 2)) != 0 {
            return true
        }
        return (flags & (1 << 6)) != 0 && (flags & (1 << 7)) != 0

    case 48: // matchesModalPseudoClass
        let uiFlags = WebCore.elementExtendedFormAndUIFlags(element)
        if (uiFlags & (1 << 3)) != 0 {
            return (uiFlags & (1 << 4)) != 0
        }
        #if ENABLE_FULLSCREEN_API
        return (WebCore.elementFullscreenAndImmersiveFlags(element) & (1 << 0)) != 0
        #else
        return false
        #endif

    case 49: // matchesPopoverOpenPseudoClass
        return (WebCore.elementExtendedFormAndUIFlags(element) & (1 << 5)) != 0

    case 50: // matchesOpenPseudoClass
        return (WebCore.elementExtendedFormAndUIFlags(element) & (1 << 6)) != 0

    case 51: // matchesUserInvalidPseudoClass
        return (WebCore.elementExtendedFormAndUIFlags(element) & (1 << 1)) != 0

    case 52: // matchesUserValidPseudoClass
        return (WebCore.elementExtendedFormAndUIFlags(element) & (1 << 2)) != 0

    case 53: // matchesEvenLessGoodPseudoClass
        let flags = WebCore.elementExtendedFormAndUIFlags(element)
        return (flags & (1 << 7)) != 0 && ((flags >> 8) & 0x3) == 2

    case 54: // matchesOptimumPseudoClass
        let flags = WebCore.elementExtendedFormAndUIFlags(element)
        return (flags & (1 << 7)) != 0 && ((flags >> 8) & 0x3) == 0

    case 55: // matchesSuboptimumPseudoClass
        let flags = WebCore.elementExtendedFormAndUIFlags(element)
        return (flags & (1 << 7)) != 0 && ((flags >> 8) & 0x3) == 1

    case 56: // matchesUsesMenulistPseudoClass
        return (WebCore.elementExtendedFormAndUIFlags(element) & (1 << 10)) != 0

    case 57: // matchesSelectPopoverPseudoClass
        return (WebCore.elementExtendedFormAndUIFlags(element) & (1 << 11)) != 0

    case 58: // matchesSelectPreferredSizeOnePseudoClass
        return (WebCore.elementExtendedFormAndUIFlags(element) & (1 << 12)) != 0

    default:
        return false
    }
}

extension WebCore {
    @cxx
    @implementation
    static func cssSelectorMatchesTestPredicate(
        _ element: borrowing WebCore.Element,
        _ predicateId: UInt8
    ) -> Bool {
        evaluateSelectorTestPredicate(element, predicateId: predicateId)
    }

    @cxx
    @implementation
    static func cssSelectorMatchesLangItem(
        _ element: borrowing WebCore.Element,
        _ identifier: WTF.AtomString,
        _ wasQuoted: Bool
    ) -> Bool {
        _ = wasQuoted
        return languageTagMatchesIdentifier(
            language: WebCore.elementLangForSelectorCopy(element),
            identifier: identifier
        )
    }

    @inline(always)
    static func qualifiedNameLocalNameCopy(_ q: borrowing WebCore.QualifiedName) -> WTF.AtomString {
        WebCore.qualifiedNameAtom(q, 0)
    }

    @inline(always)
    static func qualifiedNameLocalNameLowercaseCopy(_ q: borrowing WebCore.QualifiedName) -> WTF.AtomString {
        WebCore.qualifiedNameAtom(q, 1)
    }

    @inline(always)
    static func qualifiedNamePrefixCopy(_ q: borrowing WebCore.QualifiedName) -> WTF.AtomString {
        WebCore.qualifiedNameAtom(q, 2)
    }

    @inline(always)
    static func qualifiedNameNamespaceURICopy(_ q: borrowing WebCore.QualifiedName) -> WTF.AtomString {
        WebCore.qualifiedNameAtom(q, 3)
    }

    @inline(always)
    static func isStarAtomString(_ atom: WTF.AtomString) -> Bool {
        atom.length() == 1 && atom[0] == 0x2A
    }

    @inline(always)
    static func isAnyQualifiedName(_ q: borrowing WebCore.QualifiedName) -> Bool {
        guard isStarAtomString(qualifiedNameLocalNameCopy(q)) else {
            return false
        }
        guard qualifiedNamePrefixCopy(q).isNull() else {
            return false
        }
        return isStarAtomString(qualifiedNameNamespaceURICopy(q))
    }

    @inline(always)
    static func isSelectorFilterExcludedAttribute(_ name: WTF.AtomString) -> Bool {
        switch name.length() {
        case 2:
            return name[0] == 0x69 && name[1] == 0x64
        case 5:
            let c0 = name[0]
            if c0 == 0x63 {
                return name[1] == 0x6C && name[2] == 0x61
                    && name[3] == 0x73 && name[4] == 0x73
            }
            return c0 == 0x73 && name[1] == 0x74 && name[2] == 0x79
                && name[3] == 0x6C && name[4] == 0x65
        default:
            return false
        }
    }

    @inline(always)
    static func elementIdForStyleResolutionCopy(_ e: borrowing WebCore.Element) -> WTF.AtomString {
        WebCore.elementSelectorQueryAtom(e, 5, 0, WTF.AtomString())
    }

    @inline(always)
    static func elementLocalNameCopy(_ e: borrowing WebCore.Element) -> WTF.AtomString {
        WebCore.elementSelectorQueryAtom(e, 6, 0, WTF.AtomString())
    }

    @inline(always)
    static func elementLocalNameLowercaseCopy(_ e: borrowing WebCore.Element) -> WTF.AtomString {
        WebCore.elementSelectorQueryAtom(e, 7, 0, WTF.AtomString())
    }

    @inline(always)
    static func elementClassAt(_ e: borrowing WebCore.Element, _ index: UInt32) -> WTF.AtomString {
        WebCore.elementSelectorQueryAtom(e, 8, index, WTF.AtomString())
    }

    @inline(always)
    static func elementDocumentElement(_ e: borrowing WebCore.Element) -> WebCore.Element? {
        WebCore.elementTraverse(e, nil, 11)
    }

    @inline(always)
    static func elementParentElement(_ e: borrowing WebCore.Element) -> WebCore.Element? {
        WebCore.elementTraverse(e, nil, 0)
    }

    @inline(always)
    static func elementFirstChild(_ e: borrowing WebCore.Element) -> WebCore.Element? {
        WebCore.elementTraverse(e, nil, 1)
    }

    @inline(always)
    static func elementNextSibling(_ e: borrowing WebCore.Element) -> WebCore.Element? {
        WebCore.elementTraverse(e, nil, 2)
    }

    @inline(always)
    static func elementPreviousSibling(_ e: borrowing WebCore.Element) -> WebCore.Element? {
        WebCore.elementTraverse(e, nil, 3)
    }

    @inline(always)
    static func elementShadowRootFirstChild(_ e: borrowing WebCore.Element) -> WebCore.Element? {
        WebCore.elementTraverse(e, nil, 4)
    }

    @inline(always)
    static func elementShadowHost(_ e: borrowing WebCore.Element) -> WebCore.Element? {
        WebCore.elementTraverse(e, nil, 5)
    }

    @inline(always)
    static func elementParentIsShadowRootHost(_ e: borrowing WebCore.Element) -> WebCore.Element? {
        WebCore.elementTraverse(e, nil, 6)
    }

    @inline(always)
    static func elementNextDescendant(
        _ e: borrowing WebCore.Element,
        _ root: WebCore.Element,
        _ inShadowRoot: Bool
    ) -> WebCore.Element? {
        WebCore.elementTraverse(e, root, inShadowRoot ? 9 : 7)
    }

    @inline(always)
    static func elementNextDescendantSkippingChildren(
        _ e: borrowing WebCore.Element,
        _ root: WebCore.Element,
        _ inShadowRoot: Bool
    ) -> WebCore.Element? {
        WebCore.elementTraverse(e, root, inShadowRoot ? 10 : 8)
    }

    @inline(always)
    static func elementSynchronizedAttributeCount(_ e: borrowing WebCore.Element) -> UInt32 {
        WebCore.cursorFilterHash(WebCore.makeElementCursor(e), 6, 0)
    }

    @inline(always)
    static func elementChildIndex(_ e: borrowing WebCore.Element) -> UInt32 {
        WebCore.elementSelectorQueryUInt32(e, 1, WTF.AtomString())
    }

    @inline(always)
    static func elementHeadingLevel(_ e: borrowing WebCore.Element) -> UInt32 {
        WebCore.elementSelectorQueryUInt32(e, 2, WTF.AtomString())
    }

    @inline(always)
    static func elementEffectiveTextDirection(_ e: borrowing WebCore.Element) -> UInt8 {
        UInt8(truncatingIfNeeded: WebCore.elementSelectorQueryUInt32(e, 3, WTF.AtomString()))
    }

    @inline(always)
    static func elementPartCount(_ e: borrowing WebCore.Element) -> UInt32 {
        WebCore.elementSelectorQueryUInt32(e, 4, WTF.AtomString())
    }

    @inline(always)
    static func elementCustomAndDocumentFlags(_ e: borrowing WebCore.Element) -> UInt32 {
        WebCore.elementSelectorQueryUInt32(e, 5, WTF.AtomString())
    }

    @inline(always)
    static func elementInputAndFormFlags(_ e: borrowing WebCore.Element) -> UInt32 {
        WebCore.elementSelectorQueryUInt32(e, 6, WTF.AtomString())
    }

    @inline(always)
    static func elementFormValidationFlags(_ e: borrowing WebCore.Element) -> UInt32 {
        WebCore.elementSelectorQueryUInt32(e, 12, WTF.AtomString())
    }

    @inline(always)
    static func elementExtendedFormAndUIFlags(_ e: borrowing WebCore.Element) -> UInt32 {
        WebCore.elementSelectorQueryUInt32(e, 7, WTF.AtomString())
    }

    @inline(always)
    static func elementFocusFlags(_ e: borrowing WebCore.Element) -> UInt32 {
        WebCore.elementSelectorQueryUInt32(e, 8, WTF.AtomString())
    }

    @inline(always)
    static func elementFullscreenAndImmersiveFlags(_ e: borrowing WebCore.Element) -> UInt32 {
        WebCore.elementSelectorQueryUInt32(e, 9, WTF.AtomString())
    }

    @inline(always)
    static func elementMediaAndVTTFlags(_ e: borrowing WebCore.Element) -> UInt32 {
        WebCore.elementSelectorQueryUInt32(e, 10, WTF.AtomString())
    }

    @inline(always)
    static func elementIsInUserAgentShadowTree(_ e: borrowing WebCore.Element) -> Bool {
        (WebCore.elementSelectorQueryUInt32(e, 11, WTF.AtomString()) & (1 << 0)) != 0
    }

    @inline(always)
    static func elementShadowHostSupportsPickerPseudoElement(_ e: borrowing WebCore.Element) -> Bool {
        (WebCore.elementSelectorQueryUInt32(e, 11, WTF.AtomString()) & (1 << 1)) != 0
    }

    @inline(always)
    static func elementIsEmptyForSelector(_ e: borrowing WebCore.Element) -> Bool {
        WebCore.elementSelectorQueryUInt32(e, 14, WTF.AtomString()) != 0
    }

    @inline(always)
    static func elementIsPlaceholderVisible(_ e: borrowing WebCore.Element) -> Bool {
        (WebCore.elementSelectorQueryUInt32(e, 11, WTF.AtomString()) & (1 << 4)) != 0
    }

    @inline(always)
    static func elementIsTargetOrForced(_ e: borrowing WebCore.Element) -> Bool {
        (WebCore.elementSelectorQueryUInt32(e, 11, WTF.AtomString()) & (1 << 5)) != 0
    }

    @inline(always)
    static func elementIsBeingDragged(_ e: borrowing WebCore.Element) -> Bool {
        (WebCore.elementSelectorQueryUInt32(e, 11, WTF.AtomString()) & (1 << 6)) != 0
    }

    @inline(always)
    static func elementIsHoveredOrForced(_ e: borrowing WebCore.Element) -> Bool {
        (WebCore.elementSelectorQueryUInt32(e, 11, WTF.AtomString()) & (1 << 7)) != 0
    }

    @inline(always)
    static func elementIsActiveOrForced(_ e: borrowing WebCore.Element) -> Bool {
        (WebCore.elementSelectorQueryUInt32(e, 11, WTF.AtomString()) & (1 << 8)) != 0
    }

    @inline(always)
    static func elementCanMatchSlotted(_ e: borrowing WebCore.Element) -> Bool {
        (WebCore.elementSelectorQueryUInt32(e, 11, WTF.AtomString()) & (1 << 9)) != 0
    }

    @inline(always)
    static func elementUserAgentPartCopy(_ e: borrowing WebCore.Element) -> WTF.AtomString {
        WebCore.elementSelectorQueryAtom(e, 1, 0, WTF.AtomString())
    }

    @inline(always)
    static func elementLangForSelectorCopy(_ e: borrowing WebCore.Element) -> WTF.AtomString {
        WebCore.elementSelectorQueryAtom(e, 2, 0, WTF.AtomString())
    }

    @inline(always)
    static func elementPartAt(_ e: borrowing WebCore.Element, _ index: UInt32) -> WTF.AtomString {
        WebCore.elementSelectorQueryAtom(e, 3, index, WTF.AtomString())
    }

    @inline(always)
    static func containingShadowRootMappedPartAt(
        _ e: borrowing WebCore.Element,
        _ name: WTF.AtomString,
        _ index: UInt32
    ) -> WTF.AtomString {
        WebCore.elementSelectorQueryAtom(e, 4, index, name)
    }

    @inline(always)
    static func elementHasCustomState(_ e: borrowing WebCore.Element, _ state: WTF.AtomString) -> Bool {
        WebCore.elementSelectorQueryUInt32(e, 20, state) != 0
    }

    @inline(always)
    static func elementDocumentHasActiveViewTransitionType(
        _ e: borrowing WebCore.Element,
        _ typeIdent: WTF.AtomString
    ) -> Bool {
        WebCore.elementSelectorQueryUInt32(e, 21, typeIdent) != 0
    }

    @inline(always)
    static func elementViewTransitionNamedElementState(
        _ e: borrowing WebCore.Element,
        _ nameOrPart: WTF.AtomString
    ) -> UInt8 {
        UInt8(truncatingIfNeeded: WebCore.elementSelectorQueryUInt32(e, 22, nameOrPart))
    }

    @inline(always)
    static func containingShadowRootMappedPartCount(
        _ e: borrowing WebCore.Element,
        _ name: WTF.AtomString
    ) -> UInt32 {
        WebCore.elementSelectorQueryUInt32(e, 23, name)
    }

    @inline(always)
    static func elementScopeHostOrSlot(_ e: borrowing WebCore.Element, _ ordinal: Int32, _ isSlot: Bool) -> WebCore.Element? {
        if !isSlot {
            var host = WebCore.elementTraverse(e, nil, 5)
            var d: Int32 = -1
            while let cur = host, d != ordinal {
                host = WebCore.elementTraverse(cur, nil, 5)
                d &-= 1
            }
            return host
        }
        var slot: WebCore.Element? =
            ordinal >= 1 ? WebCore.Style.styleInvalidationSlotElementAt(e, 0xFFFF_FFFF) : nil
        var d: Int32 = 1
        while let cur = slot, d != ordinal {
            slot = WebCore.Style.styleInvalidationSlotElementAt(cur, 0xFFFF_FFFF)
            d &+= 1
        }
        return slot
    }

    @inline(always)
    static func hostForScopeOrdinal(_ e: borrowing WebCore.Element, _ ordinal: Int32) -> WebCore.Element? {
        elementScopeHostOrSlot(e, ordinal, false)
    }

    @inline(always)
    static func assignedSlotForScopeOrdinal(_ e: borrowing WebCore.Element, _ ordinal: Int32) -> WebCore.Element? {
        elementScopeHostOrSlot(e, ordinal, true)
    }
}
