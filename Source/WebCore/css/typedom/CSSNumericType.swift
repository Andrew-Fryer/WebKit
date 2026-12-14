// Copyright (C) 2021-2026 Apple Inc. All rights reserved.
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
// BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY,
// OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
// THE POSSIBILITY OF SUCH DAMAGE.

internal import WebCore_Private.Core.CSSNumericBaseType
internal import WebCore_Private.Core.CSSNumericValue
internal import WebCore_Private.Core.CSSTypedOMSwiftBridge
internal import wtf

// Swift operators import every visible C++ operator of the same name; these modules define reference types that some of
// them name.
#if canImport(JavaScriptCore_Private)
internal import JavaScriptCore_Private.Cxx.DOMJITCallDOMGetterSnippet
internal import JavaScriptCore_Private.Cxx.Snippet
internal import JavaScriptCore_Private.Cxx.WasmCalleeGroup
internal import JavaScriptCore_Private.Cxx.WasmInstanceAnchor
internal import JavaScriptCore_Private.Cxx.WasmModule
internal import JavaScriptCore_Private.Cxx.WasmModuleDebugInfo
#endif

// MARK: - Numeric Type

struct CSSNumericTypeValue: Equatable {
    @inline(always)
    static var emptySentinel: Int32 { .min }

    @inline(always)
    static var noPercentHint: UInt8 { 0xFF }

    private var rawExponents: InlineArray<7, Int32>
    var percentHint: UInt8?

    @inline(always)
    init() {
        self.rawExponents = InlineArray(repeating: Self.emptySentinel)
        self.percentHint = nil
    }

    @inline(always)
    init(_ raw: WebCore.CSSTypedOMNumericType) {
        self.rawExponents = [
            raw.exponents.0, raw.exponents.1, raw.exponents.2,
            raw.exponents.3, raw.exponents.4, raw.exponents.5, raw.exponents.6,
        ]
        self.percentHint = raw.percentHint == Self.noPercentHint ? nil : raw.percentHint
    }

    @inline(always)
    static func == (lhs: Self, rhs: Self) -> Bool {
        if lhs.percentHint != rhs.percentHint {
            return false
        }
        let ls = lhs.rawExponents.span
        let rs = rhs.rawExponents.span
        for index in 0..<7 where ls[index] != rs[index] {
            return false
        }
        return true
    }

    subscript(_ index: Int) -> Int32? {
        @inline(always)
        get {
            let value = rawExponents.span[index]
            return value == Self.emptySentinel ? nil : value
        }
        @inline(always)
        set {
            var ms = rawExponents.mutableSpan
            ms[index] = newValue ?? Self.emptySentinel
        }
    }

    @inline(always)
    func cxxValue(valid: Bool = true) -> WebCore.CSSTypedOMNumericType {
        let s = rawExponents.span
        return WebCore.CSSTypedOMNumericType(
            exponents: (s[0], s[1], s[2], s[3], s[4], s[5], s[6]),
            percentHint: percentHint ?? Self.noPercentHint,
            valid: valid
        )
    }

    static var invalidCxxValue: WebCore.CSSTypedOMNumericType {
        CSSNumericTypeValue().cxxValue(valid: false)
    }

    static func create(unit: WebCore.CSSUnitType, exponent: Int32 = 1) -> CSSNumericTypeValue? {
        // https://drafts.css-houdini.org/css-typed-om/#cssnumericvalue-create-a-type
        var type = CSSNumericTypeValue()
        switch WebCore.unitCategory(unit) {
        case .Number: return type
        case .Percent:
            type[6] = exponent
            return type
        case .AbsoluteLength, .FontRelativeLength, .ViewportPercentageLength, .ContainerPercentageLength:
            type[0] = exponent
            return type
        case .Angle:
            type[1] = exponent
            return type
        case .Time:
            type[2] = exponent
            return type
        case .Frequency:
            type[3] = exponent
            return type
        case .Resolution:
            type[4] = exponent
            return type
        case .Flex:
            type[5] = exponent
            return type
        case .Other: return nil
        @unknown default: return nil
        }
    }

    private static func checkedAdd(_ lhs: Int32?, _ rhs: Int32?) -> (value: Int32?, overflow: Bool) {
        guard let left = lhs else { return (rhs, false) }
        guard let right = rhs else { return (left, false) }
        let (sum, overflow) = left.addingReportingOverflow(right)
        return (overflow || sum == Self.emptySentinel) ? (nil, true) : (sum, false)
    }

    mutating func applyPercentHint(_ hint: UInt8) -> Bool {
        // https://drafts.css-houdini.org/css-typed-om/#apply-the-percent-hint
        let idx = Int(hint)
        guard idx < 7 else { return false }
        var current = self[idx] ?? 0
        if let pct = self[6] {
            self[6] = 0
            let (sum, overflow) = current.addingReportingOverflow(pct)
            if overflow || sum == Self.emptySentinel { return false }
            current = sum
        }
        self[idx] = current
        percentHint = hint
        return true
    }

    static func add(_ lhs: CSSNumericTypeValue, _ rhs: CSSNumericTypeValue) -> CSSNumericTypeValue? {
        // https://drafts.css-houdini.org/css-typed-om/#cssnumericvalue-add-two-types
        if let aHint = lhs.percentHint, let bHint = rhs.percentHint, aHint != bHint { return nil }
        var a = lhs
        var b = rhs
        if let aHint = a.percentHint, !b.applyPercentHint(aHint) { return nil }
        if let bHint = b.percentHint, !a.applyPercentHint(bHint) { return nil }
        if a == b { return a }
        for baseType: UInt8 in 0..<6 {
            let idx = Int(baseType)
            if a[idx] == nil && b[idx] == nil { continue }
            if !a.applyPercentHint(baseType) || !b.applyPercentHint(baseType) { return nil }
            if a[idx] != b[idx] { return nil }
        }
        return a
    }

    static func multiply(_ lhs: CSSNumericTypeValue, _ rhs: CSSNumericTypeValue) -> CSSNumericTypeValue? {
        // https://drafts.css-houdini.org/css-typed-om/#cssnumericvalue-multiply-two-types
        if let aHint = lhs.percentHint, let bHint = rhs.percentHint, aHint != bHint { return nil }
        var result = CSSNumericTypeValue()
        for idx in 0..<7 {
            let (sum, overflow) = checkedAdd(lhs[idx], rhs[idx])
            if overflow { return nil }
            result[idx] = sum
        }
        result.percentHint = lhs.percentHint ?? rhs.percentHint
        return result
    }

    func negated() -> CSSNumericTypeValue {
        // https://drafts.css-houdini.org/css-typed-om/#type-of-a-cssmathvalue
        var result = self
        for idx in 0..<7 {
            if let value = result[idx] {
                result[idx] = -value
            }
        }
        return result
    }

    @inline(always)
    func nonZeroEntryCount() -> Int {
        var count = 0
        let s = rawExponents.span
        for idx in 0..<7 {
            let value = s[idx]
            if value != Self.emptySentinel && value != 0 { count += 1 }
        }
        return count
    }

    @inline(always)
    func matches(_ baseType: WebCore.CSSNumericBaseType) -> Bool {
        let idx = Int(baseType.rawValue)
        return (baseType == .Percent || percentHint == nil)
            && nonZeroEntryCount() == 1
            && (self[idx] ?? 0) != 0
    }

    @inline(always)
    func matchesNumber() -> Bool {
        nonZeroEntryCount() == 0 && percentHint == nil
    }
}

@_expose(Cxx)
func cssTypedOMNumericTypeCreate(_ unit: WebCore.CSSUnitType, _ exponent: Int32) -> WebCore.CSSTypedOMNumericType {
    CSSNumericTypeValue.create(unit: unit, exponent: exponent)?.cxxValue() ?? CSSNumericTypeValue.invalidCxxValue
}
