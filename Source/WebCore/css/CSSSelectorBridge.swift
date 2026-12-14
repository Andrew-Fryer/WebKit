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

internal import WebCore_Private.Core.CSSSelectorDOMAccessors
internal import WebCore_Private.Core.CSSSelectorList
internal import WebCore_Private.Core.CSSSelectorSwiftInterop
internal import WebCore_Private.Core.Element
internal import WebCore_Private.Core.GenericMediaQueryTypes
internal import wtf.Core.Stopwatch

// Without these, no operator in this file type-checks: WebCore's C++ operators name types these modules define.
#if canImport(JavaScriptCore_Private) // Not a module outside Apple platforms, where the headers are textual.
internal import JavaScriptCore_Private.Cxx.Snippet
internal import JavaScriptCore_Private.Cxx.DOMJITCallDOMGetterSnippet
internal import JavaScriptCore_Private.Cxx.WasmInstanceAnchor
internal import JavaScriptCore_Private.Cxx.WasmCalleeGroup
internal import JavaScriptCore_Private.Cxx.WasmModule
internal import JavaScriptCore_Private.Cxx.WasmModuleDebugInfo
#endif

extension WebCore.CSSSelectorRecord {
    static var flagIsFirstInComplex: UInt16 { 1 << 0 }
    static var flagIsLastInComplex: UInt16 { 1 << 1 }
    static var flagIsImplicit: UInt16 { 1 << 2 }
    static var flagIsForPage: UInt16 { 1 << 3 }
    static var flagMatchLowerCase: UInt16 { 1 << 4 }
    static var flagIsEquivalentToClass: UInt16 { 1 << 5 }
    static var flagTagIsForNamespaceRule: UInt16 { 1 << 6 }
    static var noIndex: UInt32 { 0xFFFF_FFFF }
}

extension WebCore.ElementCursor {
    @inline(always)
    func parentElement() -> WebCore.ElementCursor { step(WebCore.ElementCursor(), 12) }

    @inline(always)
    func previousElementSibling() -> WebCore.ElementCursor { step(WebCore.ElementCursor(), 13) }

    @inline(always)
    func nextElementSibling() -> WebCore.ElementCursor { step(WebCore.ElementCursor(), 14) }

    @inline(always)
    func firstElementChild() -> WebCore.ElementCursor { step(WebCore.ElementCursor(), 15) }
}

extension WebCore {
    struct ElementSelectorSnapshot {
        static var hasID: UInt32 { 1 << 0 }
        static var hasClass: UInt32 { 1 << 1 }
        static var hasAttributes: UInt32 { 1 << 2 }
        static var isHTMLElement: UInt32 { 1 << 3 }
        static var isSVGElement: UInt32 { 1 << 4 }
        static var isMathMLElement: UInt32 { 1 << 5 }
        static var isHTMLDocument: UInt32 { 1 << 6 }
        static var inQuirksMode: UInt32 { 1 << 7 }
        static var isLink: UInt32 { 1 << 8 }
        static var isDefinedCustomElement: UInt32 { 1 << 9 }
        static var hasShadowRoot: UInt32 { 1 << 10 }
        static var isInShadowTree: UInt32 { 1 << 11 }
        static var isConnected: UInt32 { 1 << 12 }
        static var isHovered: UInt32 { 1 << 13 }
        static var isInUAShadowTree: UInt32 { 1 << 15 }
        static var hasAssignedSlot: UInt32 { 1 << 16 }
        static var hasPartNames: UInt32 { 1 << 17 }
        static var isShadowRootPartExported: UInt32 { 1 << 18 }
        static var styleValidityShift: UInt32 { 19 }
        static var styleValidityMask: UInt32 { 7 << 19 }
        static var isSlot: UInt32 { 1 << 22 }
        static var isMediaElement: UInt32 { 1 << 23 }

        var flags: UInt32 = 0
        var classCount: UInt32 = 0
    }

    @inline(always)
    static func elementSelectorSnapshot(_ element: borrowing WebCore.Element) -> ElementSelectorSnapshot {
        let c = WebCore.makeElementCursor(element)
        let qf = c.fastFlags()
        let flags =
            (qf & 0x3F)
            | ((qf & 8192) != 0 ? (1 << 6) : 0)
            | ((qf & 16384) == 0 ? (1 << 7) : 0)
            | ((qf & 512) != 0 ? (1 << 8) : 0)
            | ((qf & 4096) != 0 ? (1 << 9) : 0)
            | ((qf & 2048) != 0 ? (1 << 10) : 0)
            | ((qf & 1024) != 0 ? (1 << 11) : 0)
            | ((qf & 64) != 0 ? (1 << 12) : 0)
            | (qf & 0x00C7_8000)
        let classCount: UInt32 = (qf & 2) != 0 ? WebCore.cursorFilterHash(c, 2, 0) : 0
        return ElementSelectorSnapshot(flags: flags, classCount: classCount)
    }

    @inline(always)
    static func elementTagQNameCopy(_ element: WebCore.Element?) -> WebCore.QualifiedName {
        WebCore.elementTagQNameCopy(element, UInt32.max)
    }

    @inline(always)
    static func elementTraverse(
        _ element: borrowing WebCore.Element,
        _ root: WebCore.Element?,
        _ op: UInt8
    ) -> WebCore.Element? {
        let c = WebCore.makeElementCursor(element)
        let nullC = WebCore.ElementCursor()
        switch op {
        case 0: return c.parentElement().targetElement()
        case 1: return c.firstElementChild().targetElement()
        case 2: return c.nextElementSibling().targetElement()
        case 3: return c.previousElementSibling().targetElement()
        case 4: return c.step(nullC, 0).targetElement()
        case 5: return c.step(nullC, 11).targetElement()
        case 6: return c.step(nullC, 10).targetElement()
        case 7, 8, 9, 10:
            guard let root else { return nil }
            let stepOp: UInt8 = op == 7 ? 4 : (op == 8 ? 6 : (op == 9 ? 5 : 7))
            return c.step(WebCore.makeElementCursor(root), stepOp).targetElement()
        case 11: return c.step(nullC, 2).targetElement()
        case 12: return c.step(nullC, 1).targetElement()
        case 13: return c.step(nullC, 3).targetElement()
        case 14: return c.step(nullC, 8).targetElement()
        default: return c.step(nullC, 9).targetElement()
        }
    }
}

@inline(always)
func != (_ lhs: WTF.AtomString, _ rhs: WTF.AtomString) -> Bool {
    !(lhs == rhs)
}

extension WebCore.SelectorCheckingFacade {
    mutating func commitResult(_ publicPseudoMask: UInt32, _ flags: UInt8) {
        _ = checkOp(WebCore.ElementCursor(), WebCore.ElementCursor(), nil, publicPseudoMask, flags | 0x80, WTF.AtomString())
    }
}

extension WebCore.CSSStringBuilderFacade {
    mutating func appendCodeUnit(_ codeUnit: UInt16) {
        appendOutput(UInt64(codeUnit), WTF.AtomString())
    }

    mutating func appendIdentifierEscaped(_ ident: WTF.AtomString) {
        appendOutput(0, ident)
    }

    mutating func appendBulkString(_ text: Swift.String) {
        if !text.isEmpty {
            appendOutput(1, makeUnicodeAtomString(text))
        }
    }

    mutating func appendPlainString(_ text: Swift.String) {
        let empty = WTF.AtomString()
        let bytes = text.utf8Span.span
        let count = bytes.count
        var i = 0
        var hasNonASCII = false
        while i < count {
            if bytes[i] >= 0x80 {
                hasNonASCII = true
                break
            }
            i &+= 1
        }
        if hasNonASCII {
            for cu in text.utf16 {
                appendOutput(UInt64(cu), empty)
            }
            return
        }
        i = 0
        while i &+ 7 <= count {
            let word =
                UInt64(bytes[i])
                | (UInt64(bytes[i &+ 1]) << 8)
                | (UInt64(bytes[i &+ 2]) << 16)
                | (UInt64(bytes[i &+ 3]) << 24)
                | (UInt64(bytes[i &+ 4]) << 32)
                | (UInt64(bytes[i &+ 5]) << 40)
                | (UInt64(bytes[i &+ 6]) << 48)
                | (UInt64(7) << 56)
            appendOutput(word, empty)
            i &+= 7
        }
        let rem = count &- i
        if rem > 0 {
            var word = UInt64(truncatingIfNeeded: rem) << 56
            var k = 0
            while k < rem {
                word |= UInt64(bytes[i &+ k]) << (k &* 8)
                k &+= 1
            }
            appendOutput(word, empty)
        }
    }
}

// Boundary preconditions:
// Selector record spans (WebCore.CSSSelectorRecordSpan) come from a sealed CSSSelectorListStorage whose reference
// the calling C++ frame holds alive for the entire synchronous call. Nothing reached during a call can mutate or
// reallocate a sealed storage's m_records vector, and CSSSelectorRecord consists solely of fixed-width unsigned
// integers with no invalid bit patterns. Each entry converts the incoming std::span to a Swift Span once at entry
// and never stores or escapes it.
// FIXME: (rdar://186723514) Receive a Span directly once @_expose(Cxx) supports Span parameters.
//
// Each stack facade (CSSSelectorSwiftInterop.h) is an empty, non-copyable, non-relocatable base of a concrete
// WTF_FORBID_HEAP_ALLOCATION state constructed on the C++ caller's stack for this single call and destroyed after it
// returns, passed inout so Swift holds exclusive access for the call's duration. Nested selector evaluations stay in
// Swift or construct distinct stack states without mutating or destroying an active caller's facade state.

/// Evaluates the flat selector records in `records` against `target` using `checker`.
///
/// `records` is owned by a sealed `CSSSelectorListStorage` held alive by the calling C++ frame at its record count for
/// the entire synchronous call. Nothing writes or reallocates a sealed storage's records during the call, including the
/// C++ helpers Swift calls, and `CSSSelectorRecord` consists solely of fixed-width unsigned integers with no invalid
/// bit patterns. `target` is a stack-constructed `ElementCursor` over the `const Element&` held alive by
/// `SelectorChecker::match`'s caller, and the read-only DOM/selector C++ helpers Swift calls during matching do not
/// mutate or destroy `target` or that `Element`; `inout` facade exclusivity: see boundary note above.
/// FIXME: (rdar://186723514) Receive a Span directly once @_expose(Cxx) supports Span parameters.
@_expose(Cxx)
func cssSelectorMatchRecords(
    _ records: WebCore.CSSSelectorRecordSpan,
    _ storage: borrowing WebCore.CSSSelectorListStorage,
    _ target: WebCore.ElementCursor,
    _ packedCtx: UInt64,
    _ checker: inout WebCore.SelectorCheckingFacade
) -> Bool {
    guard !target.isNull() else {
        return false
    }
    let recordSpan = unsafe Span(_unsafeCxxSpan: records)
    return selectorCheckerMatchRecords(recordSpan, target, storage, packedCtx, &checker)
}

/// Resolves CSS nesting or implicit `@scope` selector lists into a sealed `CSSSelectorListStorage`.
@_expose(Cxx)
func cssSelectorTransformStorage(
    _ primary: WebCore.CSSSelectorListStorage?,
    _ aux: WebCore.CSSSelectorListStorage?,
    _ mode: UInt8
) -> WebCore.CSSSelectorListStorage? {
    if mode == 0x4C {
        return makeImplicitWhereScopeSelectorStorage()
    }
    return cssSelectorResolveNestingParent(
        nestedStorage: primary,
        parentStorage: aux,
        hasParentList: (mode & 1) != 0,
        parentRuleIsScope: (mode & 2) != 0
    )
}

/// Appends the canonical CSS serialization of `records` (or runs query helper `mode`s) into `output`.
///
/// `records` is owned by a sealed `CSSSelectorListStorage` (or is an empty span for query helper modes) held
/// alive by the calling C++ frame at its length for the entire synchronous call. Nothing writes or reallocates
/// `records` during the call, including the C++ helpers Swift calls, `CSSSelectorRecord` consists solely of fixed-width
/// unsigned integers with no invalid bit patterns, and `output` writes into a distinct `StringBuilder` that does not
/// overlap `records`.
/// FIXME: (rdar://186723514) Receive a Span directly once @_expose(Cxx) supports Span parameters.
@_expose(Cxx)
func cssSelectorSerializeRecords(
    _ records: WebCore.CSSSelectorRecordSpan,
    _ storage: borrowing WebCore.CSSSelectorListStorage?,
    _ output: inout WebCore.CSSStringBuilderFacade,
    _ mode: UInt8
) {
    let recordSpan = unsafe Span(_unsafeCxxSpan: records)
    switch mode & 0xF0 {
    case 0x10:
        parseMediaQueryListIntoFacade(&output, contextFlags: mode & 0x0F)
    case 0x20:
        parseMediaConditionIntoFacade(&output, contextFlags: mode & 0x0F)
    case 0x30:
        parseContainerQueryIntoFacade(
            &output,
            scrollStateEnabled: (mode & 0x01) != 0,
            treeCountingEnabled: (mode & 0x02) != 0
        )
    default:
        if let storage = copy storage {
            serializeCSSSelectorRecords(recordSpan, storage, &output, singleComplex: (mode & 1) != 0)
        }
    }
}

/// Evaluates a media (`kind == 0` or `3`), container (`kind == 1`), or `if()` (`kind == 2`) query against `evaluator`.
///
/// `compiledOps` is owned by the calling C++ frame's `MQ::Condition::compiledOps` vector (or is an empty span) held
/// alive and unmutated at its length for the entire synchronous call, and `MQ::CompiledQueryOp` consists solely of
/// fixed-width scalar fields with no invalid bit patterns. `inout` facade exclusivity: see boundary note above.
/// FIXME: (rdar://186723514) Receive a Span directly once @_expose(Cxx) supports Span parameters.
@_expose(Cxx)
func cssSelectorEvaluateQuery(
    _ evaluator: inout WebCore.Style.QueryEvaluationFacade,
    _ compiledOps: WebCore.MQ.CompiledQueryOpSpan,
    _ envMask: UInt16,
    _ kind: UInt8,
    _ packed: UInt64,
    _ metricA: Double,
    _ metricB: Double,
    _ metricC: Double
) -> UInt16 {
    let opSpan = unsafe Span(_unsafeCxxSpan: compiledOps)
    if kind == 0 || kind == 3 {
        return evaluateMediaQueryWithFacade(
            &evaluator,
            compiledOps: opSpan,
            envMask: envMask,
            collectDepsOnly: kind == 3,
            packed: packed,
            widthTicks: Int32(metricA),
            heightTicks: Int32(metricB),
            scaleFactor: Float(metricC)
        )
    }
    return evaluateContainerOrIfQueryWithFacade(
        &evaluator,
        compiledOps: opSpan,
        envMask: envMask,
        kind: kind,
        statePacked: packed,
        precomputedWidthPx: metricA,
        precomputedHeightPx: metricB,
        precomputedUsedZoom: metricC
    )
}

/// Evaluates a precompiled media query against a presnapped viewport/appearance environment without `QueryEvaluationState`.
///
/// `compiledOps` is owned by the calling C++ frame's `MQ::Condition::compiledOps` vector, stays allocated and
/// unmutated for this synchronous call, and `MQ::CompiledQueryOp` consists solely of fixed-width scalar fields.
/// FIXME: (rdar://186723514) Receive a Span directly once @_expose(Cxx) supports Span parameters.
@_expose(Cxx)
func swiftEvaluateCompiledMQSnap(
    _ compiledOps: WebCore.MQ.CompiledQueryOpSpan,
    _ envMask: UInt16,
    _ baseFlags: UInt32,
    _ widthTicks: Int32,
    _ heightTicks: Int32,
    _ scaleFactor: Float
) -> UInt8 {
    let opSpan = unsafe Span(_unsafeCxxSpan: compiledOps)
    return evaluateCompiledMQSnapFast(
        opSpan,
        envMask: envMask,
        baseFlags: baseFlags,
        widthTicks: widthTicks,
        heightTicks: heightTicks,
        scaleFactor: scaleFactor
    )
}

/// Evaluates a pure compiled size container query from precomputed raw `LayoutUnit` ticks without `QueryEvaluationState`.
///
/// `compiledOps` is owned by the calling C++ frame's `MQ::Condition::compiledOps` vector, stays allocated and
/// unmutated for this synchronous call, and `MQ::CompiledQueryOp` consists solely of fixed-width scalar fields.
/// FIXME: (rdar://186723514) Receive a Span directly once @_expose(Cxx) supports Span parameters.
@_expose(Cxx)
func swiftEvaluateCompiledCQSizeFast(
    _ compiledOps: WebCore.MQ.CompiledQueryOpSpan,
    _ boundFlags: UInt64,
    _ widthTicks: Int32,
    _ heightTicks: Int32,
    _ usedZoom: Float
) -> UInt8 {
    let opSpan = unsafe Span(_unsafeCxxSpan: compiledOps)
    return evaluateCompiledCQSizeFast(
        opSpan,
        statePacked: boundFlags,
        widthTicks: widthTicks,
        heightTicks: heightTicks,
        usedZoom: Double(usedZoom)
    )
}
