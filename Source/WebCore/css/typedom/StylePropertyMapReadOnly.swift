// Copyright (C) 2018-2026 Apple Inc. All rights reserved.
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

internal import WebCore_Private.Core.CSSTypedOMSwiftBridge
internal import WebCore_Private.Core.Document
internal import WebCore_Private.Core.ExceptionCode
internal import WebCore_Private.Core.MainThreadStylePropertyMapReadOnly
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

private func reifyOptionalValue(
    _ document: WebCore.Document,
    _ cssValue: WebCore.CSSValue?,
    _ propertyID: WebCore.CSSPropertyID,
    _ customName: WTF.AtomString,
    isListValued: Bool
) -> WebCore.CSSTypedOMResult {
    guard let cssValue else {
        return WebCore.CSSTypedOMResult()
    }
    let reified = reifyValueImpl(
        document,
        cssValue,
        propertyID,
        customName,
        isListValued: isListValued
    )
    if reified.hasException {
        return WebCore.CSSTypedOMResult()
    }
    return reified
}

private func cssTypedOMPropertyMapGet(
    _ map: WebCore.MainThreadStylePropertyMapReadOnly,
    _ document: WebCore.Document?,
    _ property: borrowing WTF.AtomString,
    _ all: Bool
) -> WebCore.CSSTypedOMResult {
    guard let document else { return WebCore.CSSTypedOMResult() }
    let propertyText = atomStringToWTFString(property)
    if isCustomPropertyNameString(propertyText) {
        let value = map.customPropertyValue(property)
        return all
            ? reifyValueToVectorImpl(document, value.get(), .Invalid, property, true)
            : reifyOptionalValue(document, value.get(), .Invalid, property, isListValued: true)
    }
    let info = LookedUpProperty.lookup(propertyText, document: document, checkExposed: true)
    if info.propertyID == .Invalid {
        return failTypedOMResult(.TypeError, concatASCIIAndWTF("Invalid property ", propertyText))
    }
    if info.isShorthand {
        let serialization = map.shorthandPropertySerialization(info.propertyID)
        let shorthand = constructShorthandStyleValueImpl(document, serialization, info.propertyID)
        if !all { return shorthand }
        var out = WebCore.CSSTypedOMResult()
        if let value = shorthand.value.get() {
            out.values.append(WebCore.CSSTypedOMStyleValueRef(value))
        }
        return out
    }
    let value = map.propertyValue(info.propertyID)
    return all
        ? reifyValueToVectorImpl(
            document,
            value.get(),
            info.propertyID,
            WTF.AtomString(),
            info.isListValued
        )
        : reifyOptionalValue(
            document,
            value.get(),
            info.propertyID,
            WTF.AtomString(),
            isListValued: info.isListValued
        )
}

@_expose(Cxx)
func cssTypedOMReifyEntry(
    _ document: WebCore.Document,
    _ propertyID: WebCore.CSSPropertyID,
    _ customName: consuming WTF.AtomString,
    _ cssValue: consuming WebCore.CSSTypedOMCSSValueRef,
    _ singleValueOnly: Bool
) -> WebCore.CSSTypedOMResult {
    let emptyCustom = WTF.AtomString()
    if singleValueOnly {
        var single = WebCore.CSSTypedOMResult()
        if let value = cssValue.get() {
            let reified = reifyValueImpl(document, value, propertyID, emptyCustom)
            single.value = reified.hasException ? WebCore.CSSTypedOMStyleValueRef() : reified.value
        }
        return single
    }
    if propertyID == .Custom || propertyID == .Invalid || !customName.isNull() {
        return reifyValueToVectorImpl(document, cssValue.get(), .Invalid, customName, true)
    }
    let info = LookedUpProperty.lookup(existingID: propertyID, document: document)
    return reifyValueToVectorImpl(document, cssValue.get(), propertyID, emptyCustom, info.isListValued)
}

extension WebCore.MainThreadStylePropertyMapReadOnly {
    @cxx
    @implementation
    func getSwift(
        _ document: WebCore.Document?,
        _ property: WTF.AtomString,
        _ all: Bool
    ) -> WebCore.CSSTypedOMResult {
        cssTypedOMPropertyMapGet(self, document, property, all)
    }
}
