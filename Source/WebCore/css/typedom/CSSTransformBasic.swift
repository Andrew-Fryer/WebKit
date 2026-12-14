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
internal import WebCore_Private.Core.CSSRotate
internal import WebCore_Private.Core.CSSScale
internal import WebCore_Private.Core.CSSTransformComponent
internal import WebCore_Private.Core.CSSTranslate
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
private func unitValue(_ value: Double, _ unit: WebCore.CSSUnitType) -> WebCore.CSSNumericValue {
    WebCore.CSSUnitValue.create(value, unit).get()
}
private func badArgCount() -> WebCore.CSSTypedOMResult {
    failTypedOMResult(.TypeError, "Unexpected number of values.")
}
// MARK: - CSSTranslate
private func translateCreate(
    _ x: WebCore.CSSNumericValue,
    _ y: WebCore.CSSNumericValue,
    _ z: WebCore.CSSNumericValue?
) -> WebCore.CSSTypedOMResult {
    let resolvedZ = z ?? unitValue(0.0, .Px)
    guard matchesTransformNumeric(x, kind: .lengthPercentage), matchesTransformNumeric(y, kind: .lengthPercentage),
        matchesTransformNumeric(resolvedZ, kind: .length)
    else { return failTypedOMResult(.TypeError) }
    var nums = WebCore.CSSTypedOMNumericList()
    nums.append(x)
    nums.append(y)
    nums.append(resolvedZ)
    return okTransformComponent(
        WebCore.cssTypedOMMakeTransform(.Translate, z == nil, nums, nil, WebCore.TransformationMatrix(), true).get()
    )
}
func translateFromFunction(
    _ name: WebCore.CSSValueID,
    _ fnArgs: borrowing WebCore.CSSTypedOMCSSValueList,
    _ doc: WebCore.Document
) -> WebCore.CSSTypedOMResult {
    var args = WebCore.CSSTypedOMNumericList()
    if let error = reifyFunctionNumerics(fnArgs, doc, into: &args) { return error }
    let count = args.items.size()
    let zeroPx = unitValue(0.0, .Px)
    switch name {
    case .TranslateX: return count == 1 ? translateCreate(args.at(0).get(), zeroPx, nil) : badArgCount()
    case .TranslateY: return count == 1 ? translateCreate(zeroPx, args.at(0).get(), nil) : badArgCount()
    case .TranslateZ:
        return count == 1 ? translateCreate(zeroPx, zeroPx, args.at(0).get()) : badArgCount()
    case .Translate:
        let yArg = count == 2 ? args.at(1).get() : zeroPx
        return (count == 1 || count == 2)
            ? translateCreate(args.at(0).get(), yArg, nil) : badArgCount()
    case .Translate3d:
        return count == 3 ? translateCreate(args.at(0).get(), args.at(1).get(), args.at(2).get()) : badArgCount()
    default: return translateCreate(zeroPx, zeroPx, nil)
    }
}
extension WebCore.CSSTranslate {
    @cxx
    @implementation
    override func toCSSValue() -> WebCore.CSSTypedOMCSSValueRef {
        guard let xCSS = x().toCSSValue().get(), let yCSS = y().toCSSValue().get() else {
            return .init()
        }
        if is2D() { return makeFunctionCSSValue(.Translate, xCSS, yCSS) }
        guard let zCSS = z().toCSSValue().get() else { return .init() }
        return makeFunctionCSSValue(.Translate3d, xCSS, yCSS, zCSS)
    }
}
// MARK: - CSSRotate
private func rotateCreate3D(
    _ x: WebCore.CSSNumericValue,
    _ y: WebCore.CSSNumericValue,
    _ z: WebCore.CSSNumericValue,
    _ angle: WebCore.CSSNumericValue
) -> WebCore.CSSTypedOMResult {
    guard matchesTransformNumeric(angle, kind: .angle),
        matchesTransformNumeric(x, kind: .number), matchesTransformNumeric(y, kind: .number),
        matchesTransformNumeric(z, kind: .number)
    else { return failTypedOMResult(.TypeError) }
    var nums = WebCore.CSSTypedOMNumericList()
    nums.append(x)
    nums.append(y)
    nums.append(z)
    nums.append(angle)
    return okTransformComponent(
        WebCore.cssTypedOMMakeTransform(.Rotate, false, nums, nil, WebCore.TransformationMatrix(), true).get()
    )
}
private func rotateCreate2D(_ angle: WebCore.CSSNumericValue) -> WebCore.CSSTypedOMResult {
    guard matchesTransformNumeric(angle, kind: .angle) else { return failTypedOMResult(.TypeError) }
    var nums = WebCore.CSSTypedOMNumericList()
    nums.append(unitValue(0.0, .Number))
    nums.append(unitValue(0.0, .Number))
    nums.append(unitValue(1.0, .Number))
    nums.append(angle)
    return okTransformComponent(
        WebCore.cssTypedOMMakeTransform(.Rotate, true, nums, nil, WebCore.TransformationMatrix(), true).get()
    )
}
func rotateFromFunction(
    _ name: WebCore.CSSValueID,
    _ fnArgs: borrowing WebCore.CSSTypedOMCSSValueList,
    _ doc: WebCore.Document
) -> WebCore.CSSTypedOMResult {
    var args = WebCore.CSSTypedOMNumericList()
    if let error = reifyFunctionNumerics(fnArgs, doc, into: &args) { return error }
    let count = args.items.size()
    let zero = unitValue(0.0, .Number)
    let one = unitValue(1.0, .Number)
    switch name {
    case .RotateX: return count == 1 ? rotateCreate3D(one, zero, zero, args.at(0).get()) : badArgCount()
    case .RotateY: return count == 1 ? rotateCreate3D(zero, one, zero, args.at(0).get()) : badArgCount()
    case .RotateZ: return count == 1 ? rotateCreate3D(zero, zero, one, args.at(0).get()) : badArgCount()
    case .Rotate: return count == 1 ? rotateCreate2D(args.at(0).get()) : badArgCount()
    case .Rotate3d:
        return count == 4
            ? rotateCreate3D(args.at(0).get(), args.at(1).get(), args.at(2).get(), args.at(3).get())
            : badArgCount()
    default: return rotateCreate2D(unitValue(0.0, .Deg))
    }
}
extension WebCore.CSSRotate {
    @cxx
    @implementation
    override func toCSSValue() -> WebCore.CSSTypedOMCSSValueRef {
        guard let aCSS = transformNumeric(self, 3).toCSSValue().get() else { return .init() }
        if is2D() { return makeFunctionCSSValue(.Rotate, aCSS) }
        guard let xCSS = transformNumeric(self, 0).toCSSValue().get(),
            let yCSS = transformNumeric(self, 1).toCSSValue().get(),
            let zCSS = transformNumeric(self, 2).toCSSValue().get()
        else { return .init() }
        return makeFunctionCSSValue(.Rotate3d, xCSS, yCSS, zCSS, aCSS)
    }
}
// MARK: - CSSScale
private func scaleCreate(
    _ x: WebCore.CSSNumericValue,
    _ y: WebCore.CSSNumericValue,
    _ z: WebCore.CSSNumericValue?
) -> WebCore.CSSTypedOMResult {
    let resolvedZ = z ?? unitValue(1.0, .Number)
    guard matchesTransformNumeric(x, kind: .number), matchesTransformNumeric(y, kind: .number),
        matchesTransformNumeric(resolvedZ, kind: .number)
    else { return failTypedOMResult(.TypeError) }
    var nums = WebCore.CSSTypedOMNumericList()
    nums.append(x)
    nums.append(y)
    nums.append(resolvedZ)
    return okTransformComponent(
        WebCore.cssTypedOMMakeTransform(.Scale, z == nil, nums, nil, WebCore.TransformationMatrix(), true).get()
    )
}
func scaleFromFunction(
    _ name: WebCore.CSSValueID,
    _ fnArgs: borrowing WebCore.CSSTypedOMCSSValueList,
    _ doc: WebCore.Document
) -> WebCore.CSSTypedOMResult {
    var args = WebCore.CSSTypedOMNumericList()
    if let error = reifyFunctionNumerics(fnArgs, doc, into: &args) { return error }
    let count = args.items.size()
    let one = unitValue(1.0, .Number)
    switch name {
    case .ScaleX: return count == 1 ? scaleCreate(args.at(0).get(), one, nil) : badArgCount()
    case .ScaleY: return count == 1 ? scaleCreate(one, args.at(0).get(), nil) : badArgCount()
    case .ScaleZ: return count == 1 ? scaleCreate(one, one, args.at(0).get()) : badArgCount()
    case .Scale:
        let yArg = count == 2 ? args.at(1).get() : args.at(0).get()
        return (count == 1 || count == 2) ? scaleCreate(args.at(0).get(), yArg, nil) : badArgCount()
    case .Scale3d:
        return count == 3 ? scaleCreate(args.at(0).get(), args.at(1).get(), args.at(2).get()) : badArgCount()
    default: return scaleCreate(one, one, nil)
    }
}
extension WebCore.CSSScale {
    @cxx
    @implementation
    override func toCSSValue() -> WebCore.CSSTypedOMCSSValueRef {
        guard let xCSS = transformNumeric(self, 0).toCSSValue().get(),
            let yCSS = transformNumeric(self, 1).toCSSValue().get()
        else {
            return .init()
        }
        if is2D() { return makeFunctionCSSValue(.Scale, xCSS, yCSS) }
        guard let zCSS = transformNumeric(self, 2).toCSSValue().get() else { return .init() }
        return makeFunctionCSSValue(.Scale3d, xCSS, yCSS, zCSS)
    }
}
// MARK: - C++ Interop Entry Points
@_expose(Cxx)
func cssTypedOMTranslateCreate(
    _ x: WebCore.CSSNumericValue,
    _ y: WebCore.CSSNumericValue,
    _ z: WebCore.CSSNumericValue?
) -> WebCore.CSSTypedOMResult { translateCreate(x, y, z) }
@_expose(Cxx)
func cssTypedOMRotateCreate3D(
    _ x: WebCore.CSSNumericValue,
    _ y: WebCore.CSSNumericValue,
    _ z: WebCore.CSSNumericValue,
    _ angle: WebCore.CSSNumericValue
) -> WebCore.CSSTypedOMResult { rotateCreate3D(x, y, z, angle) }
@_expose(Cxx)
func cssTypedOMRotateCreate2D(_ angle: WebCore.CSSNumericValue) -> WebCore.CSSTypedOMResult {
    rotateCreate2D(angle)
}
@_expose(Cxx)
func cssTypedOMScaleCreate(
    _ x: WebCore.CSSNumericValue,
    _ y: WebCore.CSSNumericValue,
    _ z: WebCore.CSSNumericValue?
) -> WebCore.CSSTypedOMResult { scaleCreate(x, y, z) }
