// Copyright (C) 2021-2026 Apple Inc. All rights reserved.
// Copyright (C) 2024 Samuel Weinig <sam@webkit.org>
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

internal import WebCore_Private.Core.CSSMathValue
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

// MARK: - Clamp Type & Unified Structural Equality

private func computeMathClampType(
    _ lower: WebCore.CSSNumericValue,
    _ value: WebCore.CSSNumericValue,
    _ upper: WebCore.CSSNumericValue
) -> WebCore.CSSTypedOMNumericType {
    let lowerType = CSSNumericTypeValue(WebCore.cssTypedOMNumericBridgeType(lower))
    let valueType = CSSNumericTypeValue(WebCore.cssTypedOMNumericBridgeType(value))
    let upperType = CSSNumericTypeValue(WebCore.cssTypedOMNumericBridgeType(upper))
    guard let firstSum = CSSNumericTypeValue.add(lowerType, valueType),
        let finalType = CSSNumericTypeValue.add(firstSum, upperType)
    else {
        return CSSNumericTypeValue.invalidCxxValue
    }
    return finalType.cxxValue()
}

private func mathValuesEqual(_ lhs: WebCore.CSSNumericValue, _ rhs: WebCore.CSSNumericValue) -> Bool {
    // https://drafts.css-houdini.org/css-typed-om/#equal-numeric-value
    let kind = lhs.styleValueType()
    guard kind == rhs.styleValueType() else { return false }
    if kind == .CSSUnitValue {
        return lhs.unitValue() == rhs.unitValue() && lhs.unitType() == rhs.unitType()
    }
    var index = 0
    while true {
        let lhsChild = lhs.mathOperand(index)
        let rhsChild = rhs.mathOperand(index)
        if lhsChild == nil && rhsChild == nil {
            return true
        }
        guard let a = lhsChild, let b = rhsChild else {
            return false
        }
        if !mathValuesEqual(a, b) {
            return false
        }
        index += 1
    }
}

@_expose(Cxx)
func cssTypedOMMathInvertType(_ value: WebCore.CSSNumericValue) -> WebCore.CSSTypedOMNumericType {
    CSSNumericTypeValue(WebCore.cssTypedOMNumericBridgeType(value)).negated().cxxValue()
}

@_expose(Cxx)
func cssTypedOMMathClampType(
    _ lower: WebCore.CSSNumericValue,
    _ value: WebCore.CSSNumericValue,
    _ upper: WebCore.CSSNumericValue
) -> WebCore.CSSTypedOMNumericType {
    computeMathClampType(lower, value, upper)
}

extension WebCore.CSSMathValue {
    @cxx
    @implementation
    override func equals(_ other: borrowing WebCore.CSSNumericValue) -> Bool {
        let rhs = copy other
        return mathValuesEqual(self, rhs)
    }
}
