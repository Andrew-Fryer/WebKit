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

internal import WebCore_Private.Core.CSSFunctionValue
internal import WebCore_Private.Core.CSSNumericValue
internal import WebCore_Private.Core.CSSOMKeywordValue
internal import WebCore_Private.Core.CSSPerspective
internal import WebCore_Private.Core.CSSSkew
internal import WebCore_Private.Core.CSSSkewX
internal import WebCore_Private.Core.CSSSkewY
internal import WebCore_Private.Core.CSSTransformComponent
internal import WebCore_Private.Core.CSSTypedOMSwiftBridge
internal import WebCore_Private.Core.CSSUnitValue
internal import WebCore_Private.Core.Document
internal import WebCore_Private.Core.ExceptionCode
internal import WebCore_Private.Core.TransformationMatrix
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

// MARK: - CSSSkew, CSSSkewX, CSSSkewY
private func zeroDeg() -> WebCore.CSSNumericValue { WebCore.CSSUnitValue.create(0.0, .Deg).get() }
private func skewCreate(
    _ ax: WebCore.CSSNumericValue,
    _ ay: WebCore.CSSNumericValue
)
    -> WebCore.CSSTypedOMResult
{
    guard matchesTransformNumeric(ax, kind: .angle), matchesTransformNumeric(ay, kind: .angle) else {
        return failTypedOMResult(.TypeError)
    }
    var nums = WebCore.CSSTypedOMNumericList()
    nums.append(ax)
    nums.append(ay)
    return okTransformComponent(
        WebCore.cssTypedOMMakeTransform(.Skew, true, nums, nil, WebCore.TransformationMatrix(), true).get()
    )
}
private func skewXCreate(_ ax: WebCore.CSSNumericValue) -> WebCore.CSSTypedOMResult {
    guard matchesTransformNumeric(ax, kind: .angle) else { return failTypedOMResult(.TypeError) }
    var nums = WebCore.CSSTypedOMNumericList()
    nums.append(ax)
    return okTransformComponent(
        WebCore.cssTypedOMMakeTransform(.SkewX, true, nums, nil, WebCore.TransformationMatrix(), true).get()
    )
}
private func skewYCreate(_ ay: WebCore.CSSNumericValue) -> WebCore.CSSTypedOMResult {
    guard matchesTransformNumeric(ay, kind: .angle) else { return failTypedOMResult(.TypeError) }
    var nums = WebCore.CSSTypedOMNumericList()
    nums.append(ay)
    return okTransformComponent(
        WebCore.cssTypedOMMakeTransform(.SkewY, true, nums, nil, WebCore.TransformationMatrix(), true).get()
    )
}
func skewFromFunction(
    _ name: WebCore.CSSValueID,
    _ fnArgs: borrowing WebCore.CSSTypedOMCSSValueList,
    _ doc: WebCore.Document
) -> WebCore.CSSTypedOMResult {
    guard name == .Skew else { return skewCreate(zeroDeg(), zeroDeg()) }
    var args = WebCore.CSSTypedOMNumericList()
    if let error = reifyFunctionNumerics(fnArgs, doc, into: &args) { return error }
    let count = args.items.size()
    guard count == 1 || count == 2 else {
        return failTypedOMResult(.TypeError, "Unexpected number of values.")
    }
    return skewCreate(args.at(0).get(), count == 2 ? args.at(1).get() : zeroDeg())
}
func skewAxisFromFunction(
    _ name: WebCore.CSSValueID,
    _ fnArgs: borrowing WebCore.CSSTypedOMCSSValueList,
    _ doc: WebCore.Document,
    isX: Bool
) -> WebCore.CSSTypedOMResult {
    guard name == (isX ? .SkewX : .SkewY) else {
        return isX ? skewXCreate(zeroDeg()) : skewYCreate(zeroDeg())
    }
    var args = WebCore.CSSTypedOMNumericList()
    if let error = reifyFunctionNumerics(fnArgs, doc, into: &args) { return error }
    guard args.items.size() == 1 else {
        return failTypedOMResult(.TypeError, "Unexpected number of values.")
    }
    return isX ? skewXCreate(args.at(0).get()) : skewYCreate(args.at(0).get())
}

func skewMatrix(
    _ ax: WebCore.CSSNumericValue?,
    _ ay: WebCore.CSSNumericValue?
)
    -> WebCore.CSSTypedOMMatrixResult
{
    var xDeg = 0.0
    var yDeg = 0.0
    if let ax {
        guard ax.styleValueType() == .CSSUnitValue,
            let deg = convertUnitValue(ax.unitValue(), from: ax.unitType(), to: .Deg)
        else { return failMatrixResult("") }
        xDeg = deg
    }
    if let ay {
        guard ay.styleValueType() == .CSSUnitValue,
            let deg = convertUnitValue(ay.unitValue(), from: ay.unitType(), to: .Deg)
        else { return failMatrixResult("") }
        yDeg = deg
    }
    var matrix = WebCore.TransformationMatrix()
    transformationMatrixSkew(&matrix, xDeg, yDeg)
    return okMatrixResult(matrix, is2D: true)
}

extension WebCore.CSSSkew {
    @cxx
    @implementation
    override func toCSSValue() -> WebCore.CSSTypedOMCSSValueRef {
        guard let axCSS = ax().toCSSValue().get(), let ayCSS = ay().toCSSValue().get() else {
            return .init()
        }
        let omitY = ay().styleValueType() == .CSSUnitValue && ay().unitValue() == 0.0
        return omitY ? makeFunctionCSSValue(.Skew, axCSS) : makeFunctionCSSValue(.Skew, axCSS, ayCSS)
    }
}

extension WebCore.CSSSkewX {
    @cxx
    @implementation
    override func toCSSValue() -> WebCore.CSSTypedOMCSSValueRef {
        guard let axCSS = ax().toCSSValue().get() else { return WebCore.CSSTypedOMCSSValueRef() }
        return makeFunctionCSSValue(.SkewX, axCSS)
    }
}

extension WebCore.CSSSkewY {
    @cxx
    @implementation
    override func toCSSValue() -> WebCore.CSSTypedOMCSSValueRef {
        guard let ayCSS = ay().toCSSValue().get() else { return WebCore.CSSTypedOMCSSValueRef() }
        return makeFunctionCSSValue(.SkewY, ayCSS)
    }
}

// MARK: - CSSPerspective

func perspectiveFromFunction(
    _ name: WebCore.CSSValueID,
    _ fnArgs: borrowing WebCore.CSSTypedOMCSSValueList,
    _ doc: WebCore.Document
) -> WebCore.CSSTypedOMResult {
    guard name == .Perspective else {
        let noneStr = makeASCIIWTFString("none")
        let none = WebCore.CSSOMKeywordValue.createUnchecked(noneStr).get()
        return okTransformComponent(
            WebCore.cssTypedOMMakeTransform(
                .Perspective,
                false,
                WebCore.CSSTypedOMNumericList(),
                none,
                WebCore.TransformationMatrix(),
                true
            )
            .get()
        )
    }
    guard fnArgs.items.size() == 1 else {
        return failTypedOMResult(.TypeError, "Unexpected number of values.")
    }
    let item = fnArgs.at(0).get()
    guard item.isPrimitiveValue() || item.isKeywordValue() else {
        return failTypedOMResult(.TypeError, "Expected a CSSNumericValue or CSSKeywordValue.")
    }
    let reified = WebCore.cssTypedOMReifyCSSValueLeaf(doc, item, .Invalid, WTF.AtomString(), false)
    if reified.hasException { return reified }
    guard let styleValue = reified.value.get() else { return failTypedOMResult(.TypeError) }
    if let numeric = reified.numeric.get() {
        guard matchesTransformNumeric(numeric, kind: .length) else { return failTypedOMResult(.TypeError) }
        var nums = WebCore.CSSTypedOMNumericList()
        nums.append(numeric)
        return okTransformComponent(
            WebCore.cssTypedOMMakeTransform(
                .Perspective,
                false,
                nums,
                nil,
                WebCore.TransformationMatrix(),
                true
            )
            .get()
        )
    }
    if styleValue.styleValueType() == .CSSOMKeywordValue {
        let text = styleValue.toString()
        guard isASCIICaseInsensitiveNone(text) else { return failTypedOMResult(.TypeError) }
        let keyword = WebCore.CSSOMKeywordValue.createUnchecked(text).get()
        return okTransformComponent(
            WebCore.cssTypedOMMakeTransform(
                .Perspective,
                false,
                WebCore.CSSTypedOMNumericList(),
                keyword,
                WebCore.TransformationMatrix(),
                true
            )
            .get()
        )
    }
    return failTypedOMResult(.TypeError, "Expected a CSSNumericValue or CSSKeywordValue.")
}

extension WebCore.CSSPerspective {
    @cxx
    @implementation
    override func setIs2D(_: Bool) {}

    @cxx
    @implementation
    override func toCSSValue() -> WebCore.CSSTypedOMCSSValueRef {
        if let numeric = WebCore.cssTypedOMTransformNumericAt(self, 0) {
            guard let cssValue = numeric.toCSSValue().get() else {
                return WebCore.CSSTypedOMCSSValueRef()
            }
            return makeFunctionCSSValue(.Perspective, cssValue)
        }
        let extra = WebCore.cssTypedOMReadTransformExtra(self)
        guard extra.flag else {
            return WebCore.CSSTypedOMCSSValueRef()
        }
        guard let keywordCSSValue = WebCore.CSSOMKeywordValue.createUnchecked(extra.text).get().toCSSValue().get() else {
            return WebCore.CSSTypedOMCSSValueRef()
        }
        return makeFunctionCSSValue(.Perspective, keywordCSSValue)
    }
}
// MARK: - C++ Interop Entry Points
@_expose(Cxx)
func cssTypedOMSkewCreate(
    _ ax: WebCore.CSSNumericValue,
    _ ay: WebCore.CSSNumericValue
) -> WebCore.CSSTypedOMResult { skewCreate(ax, ay) }
@_expose(Cxx)
func cssTypedOMSkewXCreate(_ ax: WebCore.CSSNumericValue) -> WebCore.CSSTypedOMResult {
    skewXCreate(ax)
}
@_expose(Cxx)
func cssTypedOMSkewYCreate(_ ay: WebCore.CSSNumericValue) -> WebCore.CSSTypedOMResult {
    skewYCreate(ay)
}
@_expose(Cxx)
func cssTypedOMValidatePerspectiveKeyword(_ value: consuming WTF.String) -> Bool {
    isASCIICaseInsensitiveNone(value)
}
