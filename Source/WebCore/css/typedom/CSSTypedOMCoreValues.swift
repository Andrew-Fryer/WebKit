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

internal import WebCore_Private.Core.CSSOMKeywordValue
internal import WebCore_Private.Core.CSSStyleValue
internal import WebCore_Private.Core.CSSTypedOMSwiftBridge
internal import WebCore_Private.Core.CSSValue
internal import WebCore_Private.Core.Document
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

@_expose(Cxx)
func cssTypedOMStyleValueParse(
    _ document: WebCore.Document,
    _ property: consuming WTF.AtomString,
    _ cssText: consuming WTF.String
) -> WebCore.CSSTypedOMResult {
    let propertyText = atomStringToWTFString(property)
    let parsed = parseStyleValueImpl(document, property, cssText, false)
    if parsed.hasException {
        var result = WebCore.CSSTypedOMResult()
        result.exceptionCode = parsed.exceptionCode
        result.exceptionMessage = parsed.exceptionMessage
        result.hasException = true
        return result
    }
    if parsed.values.isEmpty {
        var buffer = CodeUnitBuffer()
        buffer.appendWTFString(cssText)
        buffer.appendASCII(" cannot be parsed as a ")
        buffer.appendWTFString(propertyText)
        return failTypedOMResult(.SyntaxError, buffer.makeWTFString())
    }
    var result = WebCore.CSSTypedOMResult()
    result.value = WebCore.CSSTypedOMStyleValueRef(parsed.values[0])
    return result
}

@_expose(Cxx)
func cssTypedOMKeywordSerialize(_ value: consuming WTF.String) -> WTF.String {
    serializeCSSIdentifier(value)
}

private func appendLowerHexEscape(_ codeUnit: UInt16, to buffer: inout CodeUnitBuffer) {
    buffer.appendASCII(0x5C)
    var digits = InlineArray<4, UInt8>(repeating: 0)
    var count = 0
    var value = codeUnit
    repeat {
        let nibble = UInt8(value & 0xF)
        digits[count] = nibble < 10 ? (0x30 + nibble) : (0x61 + nibble - 10)
        value >>= 4
        count += 1
    } while value > 0
    while count > 0 {
        count -= 1
        buffer.appendASCII(digits[count])
    }
    buffer.appendASCII(0x20)
}

private func appendSerializedIdentifierUnit(
    _ cu: UInt16,
    at index: Int,
    count: Int,
    firstUnit: UInt16,
    into buffer: inout CodeUnitBuffer
) {
    if cu == 0 {
        buffer.appendCodeUnit(0xFFFD)
    } else if cu <= 0x1F || cu == 0x7F || (index == 0 && cu >= 0x30 && cu <= 0x39)
        || (index == 1 && cu >= 0x30 && cu <= 0x39 && firstUnit == 0x2D)
    {
        appendLowerHexEscape(cu, to: &buffer)
    } else if index == 0 && count == 1 && cu == 0x2D {
        buffer.appendASCII(0x5C)
        buffer.appendASCII(0x2D)
    } else if cu >= 0x80 || cu == 0x2D || cu == 0x5F
        || (cu >= 0x30 && cu <= 0x39) || (cu >= 0x41 && cu <= 0x5A) || (cu >= 0x61 && cu <= 0x7A)
    {
        buffer.appendCodeUnit(cu)
    } else {
        buffer.appendASCII(0x5C)
        buffer.appendCodeUnit(cu)
    }
}

@inline(always)
private func isPlainASCIIIdentifier(_ bytes: Span<UInt8>) -> Bool {
    let count = bytes.count
    let first = bytes[0]
    if first == 0x2D {
        if count == 1 { return false }
        let second = bytes[1]
        if second >= 0x30 && second <= 0x39 { return false }
    } else if !((first >= 0x61 && first <= 0x7A) || (first >= 0x41 && first <= 0x5A) || first == 0x5F) {
        return false
    }
    for i in 1..<count {
        let b = bytes[i]
        if !((b >= 0x61 && b <= 0x7A) || (b >= 0x41 && b <= 0x5A)
            || (b >= 0x30 && b <= 0x39) || b == 0x2D || b == 0x5F)
        {
            return false
        }
    }
    return true
}

func serializeCSSIdentifier(_ value: WTF.String) -> WTF.String {
    if value.isEmpty() {
        return WTF.String()
    }
    if value.is8Bit() {
        let bytes: Span<UInt8> = WTF.bytesOfLatin1Characters(value.span8())
        if isPlainASCIIIdentifier(bytes) {
            return value
        }
        var buffer = CodeUnitBuffer()
        let count = bytes.count
        buffer.reserveCapacity(count)
        let firstUnit = UInt16(bytes[0])
        for i in 0..<count {
            appendSerializedIdentifierUnit(UInt16(bytes[i]), at: i, count: count, firstUnit: firstUnit, into: &buffer)
        }
        return buffer.makeWTFString()
    }
    var buffer = CodeUnitBuffer()
    let span16: Span<UInt16> = value.checkedSpan16()
    let count = span16.count
    buffer.reserveCapacity(count)
    let firstUnit = span16[0]
    for i in 0..<count {
        appendSerializedIdentifierUnit(span16[i], at: i, count: count, firstUnit: firstUnit, into: &buffer)
    }
    return buffer.makeWTFString()
}
