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

internal import WebCore_Private.Core.CSSNumericValue
internal import WebCore_Private.Core.CSSStyleValue
internal import WebCore_Private.Core.CSSTypedOMSwiftBridge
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

// MARK: - Variadic Math Type Combination

@_expose(Cxx)
func cssTypedOMNumericTypeCombineList(
    _ values: consuming WebCore.CSSTypedOMNumericList,
    _ multiply: Bool
) -> WebCore.CSSTypedOMNumericType {
    let count = values.items.size()
    guard count > 0 else {
        return CSSNumericTypeValue.invalidCxxValue
    }
    var combined = CSSNumericTypeValue(WebCore.cssTypedOMNumericBridgeType(values.at(0).get()))
    for i in 1..<count {
        let next = CSSNumericTypeValue(WebCore.cssTypedOMNumericBridgeType(values.at(i).get()))
        guard
            let updated = multiply
                ? CSSNumericTypeValue.multiply(combined, next)
                : CSSNumericTypeValue.add(combined, next)
        else {
            return CSSNumericTypeValue.invalidCxxValue
        }
        combined = updated
    }
    return combined.cxxValue()
}
