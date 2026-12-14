// Copyright (C) 2022-2026 Apple Inc. All rights reserved.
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
internal import WebCore_Private.Core.StylePropertyMap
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

private func checkAssociatedProperties(
    _ targetAtom: borrowing WTF.AtomString,
    _ values: borrowing WebCore.CSSTypedOMResult
) -> (WebCore.ExceptionCode, WTF.String)? {
    var cachedTargetName: WTF.String?
    for index in 0..<values.values.items.size() where values.values.at(index).get() != nil {
        let assocName = values.texts.at(index)
        if !assocName.isEmpty() {
            let targetName: WTF.String
            if let existing = cachedTargetName {
                targetName = existing
            } else {
                targetName = atomStringToWTFString(targetAtom)
                cachedTargetName = targetName
            }
            if !codePointEqual(assocName, targetName) {
                var buffer = CodeUnitBuffer()
                buffer.appendASCII("Attempting to use a CSSStyleValue with [[associatedProperty]] '")
                buffer.appendWTFString(assocName)
                buffer.appendASCII("' to set property '")
                buffer.appendWTFString(targetName)
                buffer.appendASCII(0x27)
                return (.TypeError, buffer.makeWTFString())
            }
        }
    }
    return nil
}

private func failFromList(_ list: ParsedStyleValues) -> WebCore.CSSTypedOMResult {
    failTypedOMResult(
        WebCore.ExceptionCode(rawValue: list.exceptionCode) ?? .TypeError,
        list.exceptionMessage
    )
}

private func commitResult(_ status: UInt8) -> WebCore.CSSTypedOMResult {
    if status == 0 {
        return WebCore.CSSTypedOMResult()
    }
    if status == 2 {
        return failTypedOMResult(
            .TypeError,
            "Invalid value: This property doesn't allow <number> input"
        )
    }
    return failTypedOMResult(.TypeError, "Invalid values")
}

private func mutateCustomProperty(
    _ map: WebCore.StylePropertyMap,
    _ document: WebCore.Document,
    _ property: consuming WTF.AtomString,
    _ values: borrowing WebCore.CSSTypedOMResult,
    _ isAppend: Bool
) -> WebCore.CSSTypedOMResult {
    // NOTE: This check exists to provide a nicer error message. Strictly following the spec steps,
    // a custom property would fail in step 3, as custom properties do not qualify as list-valued properties.
    if isAppend {
        return failTypedOMResult(.TypeError, "Cannot append to custom properties")
    }
    if let (code, message) = checkAssociatedProperties(property, values) {
        return failTypedOMResult(code, message)
    }
    let styleValues = vectorFromStyleValuesOrStringsImpl(document, true, .Invalid, true, values)
    if styleValues.hasException {
        return failFromList(styleValues)
    }
    if styleValues.values.count != 1 || styleValues.values[0].styleValueType() != .CSSUnparsedValue {
        return failTypedOMResult(.TypeError, "Invalid values")
    }
    var cssList = WebCore.CSSTypedOMCSSValueList()
    if let cssValue = styleValues.values[0].toCSSValue().get() {
        cssList.append(cssValue)
    }
    return commitResult(
        WebCore.cssTypedOMCommitCSSValues(map, document, .Invalid, property, cssList, false)
    )
}

@_expose(Cxx)
func cssTypedOMPropertyMapMutate(
    _ map: WebCore.StylePropertyMap,
    _ document: WebCore.Document,
    _ property: consuming WTF.AtomString,
    _ values: consuming WebCore.CSSTypedOMResult,
    _ isAppend: Bool
) -> WebCore.CSSTypedOMResult {
    let valueCount = values.values.items.size()
    // FIXME: This early return is wrong per-spec in cases when an exception should be thrown.
    if isAppend && valueCount == 0 {
        return WebCore.CSSTypedOMResult()
    }
    let propertyText = atomStringToWTFString(property)
    if isCustomPropertyNameString(propertyText) {
        return mutateCustomProperty(map, document, property, values, isAppend)
    }

    let info = LookedUpProperty.lookup(propertyText, document: document, checkExposed: true)
    let propertyID = info.propertyID
    if propertyID == .Invalid {
        return failTypedOMResult(.TypeError, concatASCIIAndWTF("Invalid property ", propertyText))
    }
    if isAppend && !info.isListValued {
        return failTypedOMResult(
            .TypeError,
            concatWTFAndASCII(propertyText, " does not support multiple values")
        )
    }
    if !isAppend && !info.isListValued && valueCount > 1 {
        return failTypedOMResult(
            .TypeError,
            concatWTFAndASCII(
                propertyText,
                " is not a list-valued property but more than one value was provided"
            )
        )
    }
    if let (code, message) = checkAssociatedProperties(info.nameAtom, values) {
        return failTypedOMResult(code, message)
    }

    if !isAppend && info.isShorthand {
        if valueCount != 1 {
            return failTypedOMResult(.TypeError, "Wrong number of values for shorthand CSS property")
        }
        let firstValue = values.values.at(0).get()
        let text = firstValue?.toString() ?? values.texts.at(0)
        if text.isEmpty() || !map.setShorthandProperty(propertyID, text) {
            return failTypedOMResult(.TypeError, "Bad value for shorthand CSS property")
        }
        return WebCore.CSSTypedOMResult()
    }

    // Fast path for single pre-parsed CSSStyleValue in StylePropertyMap.set.
    if !isAppend && valueCount == 1, let singleValue = values.values.at(0).get() {
        var cssList = WebCore.CSSTypedOMCSSValueList()
        if let cssValue = singleValue.toCSSValueWithProperty(propertyID).get() {
            cssList.append(cssValue)
        }
        return commitResult(
            WebCore.cssTypedOMCommitCSSValues(map, document, propertyID, WTF.AtomString(), cssList, false)
        )
    }

    let styleValues = vectorFromStyleValuesOrStringsImpl(
        document,
        false,
        propertyID,
        info.isListValued,
        values
    )
    if styleValues.hasException {
        return failFromList(styleValues)
    }
    if !isAppend && styleValues.values.count > 1 {
        for item in styleValues.values where item.styleValueType() == .CSSUnparsedValue {
            return failTypedOMResult(
                .TypeError,
                "There is more than one value and one is either a CSSVariableReferenceValue or a CSSUnparsedValue"
            )
        }
    }
    var cssList = WebCore.CSSTypedOMCSSValueList()
    cssList.items.reserveCapacity(styleValues.values.count)
    if isAppend, let currentValue = map.propertyValue(propertyID).get() {
        if currentValue.isValueList() {
            _ = WebCore.cssTypedOMUnpackCSSValueVector(currentValue, &cssList)
        } else {
            cssList.append(currentValue)
        }
    }
    for item in styleValues.values {
        if isAppend && item.styleValueType() == .CSSUnparsedValue {
            return failTypedOMResult(.TypeError, "Values cannot contain a CSSUnparsedValue")
        }
        let cssRef = item.toCSSValueWithProperty(propertyID)
        if let cssValue = cssRef.get() {
            if isAppend && cssValue.isSubstitutionValue() {
                return failTypedOMResult(.TypeError, "Values cannot contain a CSSVariableReferenceValue")
            }
            cssList.append(cssValue)
        }
    }
    let status = WebCore.cssTypedOMCommitCSSValues(
        map,
        document,
        propertyID,
        WTF.AtomString(),
        cssList,
        isAppend
    )
    return commitResult(status)
}

@_expose(Cxx)
func cssTypedOMPropertyMapRemove(
    _ map: WebCore.StylePropertyMap,
    _ document: WebCore.Document,
    _ property: consuming WTF.AtomString
) -> WebCore.CSSTypedOMResult {
    let propertyText = atomStringToWTFString(property)
    if isCustomPropertyNameString(propertyText) {
        map.removeCustomProperty(property)
        return WebCore.CSSTypedOMResult()
    }
    let info = LookedUpProperty.lookup(propertyText, document: document, checkExposed: true)
    let propertyID = info.propertyID
    if propertyID == .Invalid {
        return failTypedOMResult(.TypeError, concatASCIIAndWTF("Invalid property ", propertyText))
    }
    map.removeProperty(propertyID)
    return WebCore.CSSTypedOMResult()
}
