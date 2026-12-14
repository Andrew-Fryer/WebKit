// Copyright (C) 2021-2026 Apple Inc. All rights reserved.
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

internal import WebCore_Private.Core.CSSStyleValue
internal import WebCore_Private.Core.CSSTypedOMSwiftBridge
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

struct LookedUpProperty {
    let propertyID: WebCore.CSSPropertyID
    let nameAtom: WTF.AtomString
    let isShorthand: Bool
    let isListValued: Bool

    static func lookup(
        _ propertyText: WTF.String = WTF.String(),
        existingID: WebCore.CSSPropertyID = .Invalid,
        document: WebCore.Document,
        checkExposed: Bool = false
    ) -> LookedUpProperty {
        var flags: UInt8 = 0
        var nameAtom = WTF.AtomString()
        let propertyID = WebCore.cssTypedOMLookupProperty(
            propertyText,
            existingID,
            document,
            checkExposed,
            &flags,
            &nameAtom
        )
        return LookedUpProperty(
            propertyID: propertyID,
            nameAtom: nameAtom,
            isShorthand: (flags & 1) != 0,
            isListValued: (flags & 2) != 0
        )
    }
}

struct ParsedStyleValues {
    var values: [WebCore.CSSStyleValue] = []
    var exceptionCode: UInt8 = 0
    var exceptionMessage: WTF.String = WTF.String()
    var hasException: Bool = false

    static func fail(_ code: WebCore.ExceptionCode, _ message: WTF.String) -> ParsedStyleValues {
        ParsedStyleValues(
            values: [],
            exceptionCode: code.rawValue,
            exceptionMessage: message,
            hasException: true
        )
    }
}

func constructShorthandStyleValueImpl(
    _ document: WebCore.Document,
    _ serialization: WTF.String,
    _ propertyID: WebCore.CSSPropertyID
) -> WebCore.CSSTypedOMResult {
    var result = WebCore.CSSTypedOMResult()
    if serialization.isNull() {
        return result
    }
    let hasVar = stringContainsVarCall(serialization)
    result.value = WebCore.cssTypedOMMakeTokenizedStyleValue(
        document,
        serialization,
        propertyID,
        hasVar
    )
    return result
}

private func parseStyleValueForCustomPropertyImpl(
    _ document: WebCore.Document,
    _ cssText: WTF.String
) -> ParsedStyleValues {
    if cssText.isEmpty() {
        return .fail(.TypeError, makeASCIIWTFString("Value cannot be parsed."))
    }
    var result = ParsedStyleValues()
    let unparsed = WebCore.cssTypedOMMakeTokenizedStyleValue(document, cssText, .Invalid, true)
    if let value = unparsed.get() {
        result.values.append(value)
    }
    return result
}

private func parseStyleValueForKnownPropertyImpl(
    _ document: WebCore.Document,
    _ propertyID: WebCore.CSSPropertyID,
    _ isListValued: Bool,
    _ cssText: WTF.String,
    _ parseMultiple: Bool
) -> ParsedStyleValues {
    if cssText.isEmpty() {
        return .fail(.TypeError, makeASCIIWTFString("Value cannot be parsed."))
    }
    var parseOK = false
    var shorthandText = WTF.String()
    let parsedValue = WebCore.cssTypedOMParseKnownCSSValue(
        document,
        propertyID,
        cssText,
        &shorthandText,
        &parseOK
    )
    if !parseOK {
        return .fail(.TypeError, concatWTFAndASCII(cssText, " cannot be parsed."))
    }

    if !shorthandText.isNull() {
        let shorthand = constructShorthandStyleValueImpl(document, shorthandText, propertyID)
        var out = ParsedStyleValues()
        if let value = shorthand.value.get() {
            out.values.append(value)
        }
        return out
    }

    var out = ParsedStyleValues()
    guard let rootValue = parsedValue.get() else {
        return out
    }
    var list = WebCore.CSSTypedOMCSSValueList()
    if isListValued && rootValue.containsVector() {
        _ = WebCore.cssTypedOMUnpackCSSValueVector(rootValue, &list)
    }
    let vectorCount = list.items.size()
    if vectorCount > 0 {
        let limit = parseMultiple ? vectorCount : 1
        out.values.reserveCapacity(limit)
        for index in 0..<limit {
            let item = list.at(index).get()
            let reified = reifyValueImpl(
                document,
                item,
                propertyID,
                WTF.AtomString(),
                isListValued: isListValued
            )
            if reified.hasException {
                let code = WebCore.ExceptionCode(rawValue: reified.exceptionCode) ?? .TypeError
                return .fail(code, reified.exceptionMessage)
            }
            if let value = reified.value.get() {
                out.values.append(value)
            }
        }
        return out
    }

    let reified = reifyValueImpl(
        document,
        rootValue,
        propertyID,
        WTF.AtomString(),
        isListValued: isListValued
    )
    if reified.hasException {
        return .fail(
            WebCore.ExceptionCode(rawValue: reified.exceptionCode) ?? .TypeError,
            reified.exceptionMessage
        )
    }
    if let value = reified.value.get() {
        out.values.append(value)
    }
    return out
}

func parseStyleValueImpl(
    _ document: WebCore.Document,
    _ property: WTF.AtomString,
    _ cssText: WTF.String,
    _ parseMultiple: Bool
) -> ParsedStyleValues {
    let propertyText = atomStringToWTFString(property)
    if isCustomPropertyNameString(propertyText) {
        return parseStyleValueForCustomPropertyImpl(document, cssText)
    }
    let lowered = asciiLowercasedWTFString(propertyText)
    let info = LookedUpProperty.lookup(lowered, document: document)
    if info.propertyID == .Invalid {
        return .fail(.TypeError, makeASCIIWTFString("Property String is not a valid CSS property."))
    }
    return parseStyleValueForKnownPropertyImpl(
        document,
        info.propertyID,
        info.isListValued,
        cssText,
        parseMultiple
    )
}

@_expose(Cxx)
func cssTypedOMParseStyleValue(
    _ document: WebCore.Document,
    _ property: consuming WTF.AtomString,
    _ cssText: consuming WTF.String,
    _ parseMultiple: Bool
) -> WebCore.CSSTypedOMResult {
    let parsed = parseStyleValueImpl(document, property, cssText, parseMultiple)
    if parsed.hasException {
        let code = WebCore.ExceptionCode(rawValue: parsed.exceptionCode) ?? .TypeError
        return failTypedOMResult(code, parsed.exceptionMessage)
    }
    var out = WebCore.CSSTypedOMResult()
    out.values.items.reserveCapacity(parsed.values.count)
    for value in parsed.values {
        out.values.append(WebCore.CSSTypedOMStyleValueRef(value))
    }
    return out
}

func vectorFromStyleValuesOrStringsImpl(
    _ document: WebCore.Document,
    _ isCustom: Bool,
    _ propertyID: WebCore.CSSPropertyID,
    _ isListValued: Bool,
    _ values: borrowing WebCore.CSSTypedOMResult
) -> ParsedStyleValues {
    var result = ParsedStyleValues()
    let count = values.values.items.size()
    result.values.reserveCapacity(count)
    for index in 0..<count {
        if let styleValue = values.values.at(index).get() {
            result.values.append(styleValue)
        } else {
            let text = values.texts.at(index)
            let parsed =
                isCustom
                ? parseStyleValueForCustomPropertyImpl(document, text)
                : parseStyleValueForKnownPropertyImpl(document, propertyID, isListValued, text, true)
            if parsed.hasException {
                return parsed
            }
            result.values.append(contentsOf: parsed.values)
        }
    }
    return result
}
