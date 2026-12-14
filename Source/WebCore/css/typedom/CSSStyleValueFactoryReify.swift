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

private func isGridPlacementProperty(_ propertyID: WebCore.CSSPropertyID) -> Bool {
    propertyID == .GridRowStart
        || propertyID == .GridRowEnd
        || propertyID == .GridColumnStart
        || propertyID == .GridColumnEnd
}

func reifyValueImpl(
    _ document: WebCore.Document,
    _ cssValue: WebCore.CSSValue,
    _ propertyID: WebCore.CSSPropertyID,
    _ customName: WTF.AtomString,
    isListValued knownListValued: Bool? = nil
) -> WebCore.CSSTypedOMResult {
    if cssValue.isValueList() {
        // Reifying the first value in value list.
        // FIXME: Verify this is the expected behavior.
        // Refer to LayoutTests/imported/w3c/web-platform-tests/css/css-typed-om/the-stylepropertymap/inline/get.html
        var items = WebCore.CSSTypedOMCSSValueList()
        _ = WebCore.cssTypedOMUnpackCSSValueVector(cssValue, &items)
        let count = items.items.size()
        if count == 0 {
            return failTypedOMResult(.TypeError, "The CSSValueList should not be empty.")
        }
        let isListValued: Bool
        if let knownListValued {
            isListValued = knownListValued
        } else if propertyID != .Invalid {
            isListValued = LookedUpProperty.lookup(existingID: propertyID, document: document).isListValued
        } else {
            isListValued = false
        }
        let maySingle = propertyID == .Invalid || !isGridPlacementProperty(propertyID)
        if (count == 1 && maySingle) || propertyID == .Invalid || isListValued {
            return reifyValueImpl(
                document,
                items.at(0).get(),
                propertyID,
                customName,
                isListValued: isListValued
            )
        }
        return WebCore.cssTypedOMReifyCSSValueLeaf(document, cssValue, propertyID, customName, false)
    }

    return WebCore.cssTypedOMReifyCSSValueLeaf(document, cssValue, propertyID, customName, false)
}

func reifyValueToVectorImpl(
    _ document: WebCore.Document,
    _ cssValue: WebCore.CSSValue?,
    _ propertyID: WebCore.CSSPropertyID,
    _ customName: WTF.AtomString,
    _ isListValued: Bool
) -> WebCore.CSSTypedOMResult {
    var out = WebCore.CSSTypedOMResult()
    guard let cssValue else {
        return out
    }
    if cssValue.isValueList() && (propertyID == .Invalid || isListValued) {
        var items = WebCore.CSSTypedOMCSSValueList()
        _ = WebCore.cssTypedOMUnpackCSSValueVector(cssValue, &items)
        let count = items.items.size()
        out.values.items.reserveCapacity(count)
        for index in 0..<count {
            let item = items.at(index).get()
            let reified = reifyValueImpl(
                document,
                item,
                propertyID,
                customName,
                isListValued: isListValued
            )
            out.values.append(reified.hasException ? WebCore.CSSTypedOMStyleValueRef() : reified.value)
        }
        return out
    }
    let reified = reifyValueImpl(
        document,
        cssValue,
        propertyID,
        customName,
        isListValued: isListValued
    )
    out.values.append(reified.hasException ? WebCore.CSSTypedOMStyleValueRef() : reified.value)
    return out
}
