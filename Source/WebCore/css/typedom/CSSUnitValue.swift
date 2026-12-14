// Copyright (C) 2019-2026 Apple Inc. All rights reserved.
// Copyright (C) 2026 Samuel Weinig <sam@webkit.org>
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

internal import WebCore_Private.Core.CSSCalcSwiftTypes
internal import WebCore_Private.Core.CSSNumericValue
internal import WebCore_Private.Core.CSSPrimitiveValue
internal import WebCore_Private.Core.CSSTypedOMSwiftBridge
internal import WebCore_Private.Core.CSSUnitValue
internal import WebCore_Private.Core.ExceptionCode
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

// MARK: - Unit Parsing & Conversion

private func matchesASCIIExact<Unit: CSSCodeUnit>(_ span: Span<Unit>, _ expected: Span<UInt8>) -> Bool {
    guard span.count == expected.count else { return false }
    for i in 0..<expected.count where UInt64(truncatingIfNeeded: span[i]) != UInt64(expected[i]) {
        return false
    }
    return true
}

private func parseUnitSpan<Unit: CSSCodeUnit>(_ span: Span<Unit>) -> WebCore.CSSUnitType {
    // "number" and "percent" match case-sensitively; other unit names match ASCII case-insensitively.
    if span.count == 6 && matchesASCIIExact(span, "number".utf8Span.span) {
        return .Number
    }
    if span.count == 7 && matchesASCIIExact(span, "percent".utf8Span.span) {
        return .Percentage
    }
    return WebCore.CSSUnitType(rawValue: cssParserUnitType(span)) ?? .Unknown
}

func parseCSSUnitType(_ unit: borrowing WTF.String) -> WebCore.CSSUnitType {
    guard !unit.isEmpty() else { return .Unknown }
    if unit.is8Bit() {
        return parseUnitSpan(WTF.bytesOfLatin1Characters(unit.span8()))
    }
    return parseUnitSpan(unit.checkedSpan16())
}

func isValidCSSNumericUnit(_ unit: WebCore.CSSUnitType) -> Bool {
    WebCore.unitCategory(unit) != .Other
}

func canonicalScaleFactor(for unit: WebCore.CSSUnitType) -> Double {
    switch unit {
    case .Ms: return WebCore.CSS.secondsPerMillisecond
    case .Cm: return WebCore.CSS.pixelsPerCm
    case .Dpcm: return WebCore.CSS.dppxPerDpcm
    case .Mm: return WebCore.CSS.pixelsPerMm
    case .Q: return WebCore.CSS.pixelsPerQ
    case .In: return WebCore.CSS.pixelsPerInch
    case .Dpi: return WebCore.CSS.dppxPerDpi
    case .Pt: return WebCore.CSS.pixelsPerPt
    case .Pc: return WebCore.CSS.pixelsPerPc
    case .Rad: return 180.0 / Double.pi
    case .Grad: return 360.0 / 400.0
    case .Turn: return 360.0
    case .Khz: return WebCore.CSS.hertzPerKilohertz
    default: return 1.0
    }
}

func convertUnitValue(_ value: Double, from sourceUnit: WebCore.CSSUnitType, to targetUnit: WebCore.CSSUnitType) -> Double? {
    // https://drafts.css-houdini.org/css-typed-om/#convert-a-cssunitvalue
    guard WebCore.unitCategory(sourceUnit) == WebCore.unitCategory(targetUnit) else {
        return nil
    }
    return value * canonicalScaleFactor(for: sourceUnit) / canonicalScaleFactor(for: targetUnit)
}

// MARK: - CSSUnitValue Operations

@_expose(Cxx)
func cssTypedOMUnitParseUnit(_ unit: consuming WTF.String) -> WebCore.CSSUnitType {
    parseCSSUnitType(unit)
}

@_expose(Cxx)
func cssTypedOMUnitCreate(_ value: Double, _ unit: consuming WTF.String) -> WebCore.CSSTypedOMResult {
    let parsedUnit = parseCSSUnitType(unit)
    guard parsedUnit != .Unknown, isValidCSSNumericUnit(parsedUnit) else {
        return failTypedOMResult(.TypeError)
    }
    return okTypedOMResult(WebCore.CSSUnitValue.create(value, parsedUnit).get())
}

extension WebCore.CSSUnitValue {
    @cxx
    @implementation
    func unit() -> WTF.String {
        switch unitType() {
        case .Number:
            return makeASCIIWTFString("number")
        case .Percentage:
            return makeASCIIWTFString("percent")
        default:
            return makeASCIIWTFString(unitSerializationName(unitType()))
        }
    }

    @cxx
    @implementation
    override func toCSSValue() -> WebCore.CSSTypedOMCSSValueRef {
        WebCore.CSSTypedOMCSSValueRef(WebCore.CSSPrimitiveValue.create(self.value(), self.unitEnum()).get())
    }

    @cxx
    @implementation
    func convertTo(_ targetUnit: WebCore.CSSUnitType) -> WebCore.CSSTypedOMUnitValueRef {
        guard let converted = convertUnitValue(self.value(), from: self.unitEnum(), to: targetUnit) else {
            return WebCore.CSSTypedOMUnitValueRef()
        }
        return WebCore.CSSTypedOMUnitValueRef(WebCore.CSSUnitValue.create(converted, targetUnit).get())
    }

    @cxx
    @implementation
    override func equals(_ other: borrowing WebCore.CSSNumericValue) -> Bool {
        // https://drafts.css-houdini.org/css-typed-om/#equal-numeric-value
        let rhs = copy other
        return rhs.styleValueType() == .CSSUnitValue
            && self.value() == rhs.unitValue()
            && self.unitEnum() == rhs.unitType()
    }
}
