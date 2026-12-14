// Copyright (C) 2022-2026 Apple Inc. All rights reserved.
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
// THIS SOFTWARE IS PROVIDED BY APPLE INC. ``AS IS'' AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
// EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
// PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
// OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

internal import WebCore_Private.Core.CSSNumericValue
internal import WebCore_Private.Core.CSSOMColorValue
internal import WebCore_Private.Core.CSSOMKeywordValue
internal import WebCore_Private.Core.CSSStyleValue
internal import WebCore_Private.Core.CSSTypedOMSwiftBridge
internal import WebCore_Private.Core.CSSUnitValue
internal import WebCore_Private.Core.CSSUnits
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

// MARK: - Color Channel Kinds & ASCII Case-Insensitive "none" Check

enum ColorChannelKind: UInt8 {
    case percent
    case angle
    case number
    case rgbComp
}

@inline(always)
private func toASCIILower(_ unit: UInt16) -> UInt16 {
    (unit >= 0x41 && unit <= 0x5A) ? (unit | 0x20) : unit
}

@inline(always)
func isASCIICaseInsensitiveNone(_ value: borrowing WTF.String) -> Bool {
    if value.length() != 4 {
        return false
    }
    if value.is8Bit() {
        let bytes: Span<UInt8> = WTF.bytesOfLatin1Characters(value.span8())
        return (bytes[0] | 0x20) == 0x6E
            && (bytes[1] | 0x20) == 0x6F
            && (bytes[2] | 0x20) == 0x6E
            && (bytes[3] | 0x20) == 0x65
    }
    let units: Span<UInt16> = value.checkedSpan16()
    return toASCIILower(units[0]) == 0x6E
        && toASCIILower(units[1]) == 0x6F
        && toASCIILower(units[2]) == 0x6E
        && toASCIILower(units[3]) == 0x65
}

// MARK: - Channel Rectification Core

private enum ColorChannelInputTag: UInt8 {
    case number = 0
    case numeric = 1
    case string = 2
    case keyword = 3
}

@inline(always)
private func makeColorError(_ message: Swift.String) -> WebCore.CSSTypedOMResult {
    var result = WebCore.CSSTypedOMResult()
    result.exceptionMessage = makeASCIIWTFString(message)
    result.hasException = true
    return result
}

@inline(always)
private func makeColorValueResult(_ value: WebCore.CSSStyleValue) -> WebCore.CSSTypedOMResult {
    var res = WebCore.CSSTypedOMResult()
    res.value = WebCore.CSSTypedOMStyleValueRef(value)
    return res
}

@inline(always)
func rectifyChannel(
    tag: UInt8,
    number: Double,
    numeric: WebCore.CSSNumericValue?,
    keyword: WebCore.CSSOMKeywordValue?,
    stringValue: borrowing WTF.String,
    doubleScale: Double,
    doubleUnit: WebCore.CSSUnitType,
    errorMessage: Swift.String,
    validateNumeric: (CSSNumericTypeValue) -> Bool
) -> WebCore.CSSTypedOMResult {
    switch ColorChannelInputTag(rawValue: tag) {
    case .number:
        return makeColorValueResult(WebCore.CSSUnitValue.create(number * doubleScale, doubleUnit).get())

    case .numeric:
        guard let numeric else {
            return makeColorError(errorMessage)
        }
        let type = CSSNumericTypeValue(WebCore.cssTypedOMNumericBridgeType(numeric))
        guard validateNumeric(type) else {
            return makeColorError(errorMessage)
        }
        return makeColorValueResult(numeric)

    case .string:
        return makeColorValueResult(WebCore.CSSOMKeywordValue.createUnchecked(stringValue).get())

    case .keyword:
        guard let keyword, isASCIICaseInsensitiveNone(stringValue) else {
            return makeColorError(errorMessage)
        }
        return makeColorValueResult(keyword)

    case nil:
        return makeColorError(errorMessage)
    }
}

@inline(always)
private func channelKind(for model: WebCore.CSSStyleValueType, index: UInt8) -> ColorChannelKind {
    if let kind = srgbChannelKind(model: model, index: index) {
        return kind
    }
    return perceptualChannelKind(model: model, index: index) ?? .percent
}

// MARK: - C++ Interop Entry Point (All 7 Color Models)

@_expose(Cxx)
func cssTypedOMRectifyColorChannel(
    _ model: WebCore.CSSStyleValueType,
    _ channelIndex: UInt8,
    _ tag: UInt8,
    _ number: Double,
    _ numeric: WebCore.CSSNumericValue?,
    _ keyword: WebCore.CSSOMKeywordValue?,
    _ stringValue: consuming WTF.String
) -> WebCore.CSSTypedOMResult {
    switch channelKind(for: model, index: channelIndex) {
    case .percent:
        return rectifyColorPercent(
            tag: tag,
            number: number,
            numeric: numeric,
            keyword: keyword,
            stringValue: stringValue
        )
    case .angle:
        return rectifyColorAngle(
            tag: tag,
            number: number,
            numeric: numeric,
            keyword: keyword,
            stringValue: stringValue
        )
    case .number:
        return rectifyColorNumber(
            tag: tag,
            number: number,
            numeric: numeric,
            keyword: keyword,
            stringValue: stringValue
        )
    case .rgbComp:
        return rectifyColorRGBComp(
            tag: tag,
            number: number,
            numeric: numeric,
            keyword: keyword,
            stringValue: stringValue
        )
    }
}
