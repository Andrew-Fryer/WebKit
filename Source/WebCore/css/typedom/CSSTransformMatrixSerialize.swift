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
internal import WebCore_Private.Core.CSSMatrixComponent
internal import WebCore_Private.Core.CSSNumericValue
internal import WebCore_Private.Core.CSSPrimitiveValue
internal import WebCore_Private.Core.CSSTransformComponent
internal import WebCore_Private.Core.CSSTransformValue
internal import WebCore_Private.Core.CSSTypedOMSwiftBridge
internal import WebCore_Private.Core.CSSValue
internal import WebCore_Private.Core.Document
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

// MARK: - Matrix Helpers & Component Serialization

@inline(always)
private func appendNumeric(_ numeric: WebCore.CSSNumericValue, to buffer: inout CodeUnitBuffer) {
    serializeNumericValue(numeric, nested: false, withoutParens: false, into: &buffer)
}

private func appendMatrixElements(
    _ m: WebCore.TransformationMatrix,
    is2D: Bool,
    to buffer: inout CodeUnitBuffer
) {
    if is2D {
        buffer.appendFormattedNumber(m.a(), cssFormatted: false)
        buffer.appendASCII(0x2C, 0x20)
        buffer.appendFormattedNumber(m.b(), cssFormatted: false)
        buffer.appendASCII(0x2C, 0x20)
        buffer.appendFormattedNumber(m.c(), cssFormatted: false)
        buffer.appendASCII(0x2C, 0x20)
        buffer.appendFormattedNumber(m.d(), cssFormatted: false)
        buffer.appendASCII(0x2C, 0x20)
        buffer.appendFormattedNumber(m.e(), cssFormatted: false)
        buffer.appendASCII(0x2C, 0x20)
        buffer.appendFormattedNumber(m.f(), cssFormatted: false)
        return
    }
    buffer.appendFormattedNumber(m.m11(), cssFormatted: false)
    buffer.appendASCII(0x2C, 0x20)
    buffer.appendFormattedNumber(m.m12(), cssFormatted: false)
    buffer.appendASCII(0x2C, 0x20)
    buffer.appendFormattedNumber(m.m13(), cssFormatted: false)
    buffer.appendASCII(0x2C, 0x20)
    buffer.appendFormattedNumber(m.m14(), cssFormatted: false)
    buffer.appendASCII(0x2C, 0x20)
    buffer.appendFormattedNumber(m.m21(), cssFormatted: false)
    buffer.appendASCII(0x2C, 0x20)
    buffer.appendFormattedNumber(m.m22(), cssFormatted: false)
    buffer.appendASCII(0x2C, 0x20)
    buffer.appendFormattedNumber(m.m23(), cssFormatted: false)
    buffer.appendASCII(0x2C, 0x20)
    buffer.appendFormattedNumber(m.m24(), cssFormatted: false)
    buffer.appendASCII(0x2C, 0x20)
    buffer.appendFormattedNumber(m.m31(), cssFormatted: false)
    buffer.appendASCII(0x2C, 0x20)
    buffer.appendFormattedNumber(m.m32(), cssFormatted: false)
    buffer.appendASCII(0x2C, 0x20)
    buffer.appendFormattedNumber(m.m33(), cssFormatted: false)
    buffer.appendASCII(0x2C, 0x20)
    buffer.appendFormattedNumber(m.m34(), cssFormatted: false)
    buffer.appendASCII(0x2C, 0x20)
    buffer.appendFormattedNumber(m.m41(), cssFormatted: false)
    buffer.appendASCII(0x2C, 0x20)
    buffer.appendFormattedNumber(m.m42(), cssFormatted: false)
    buffer.appendASCII(0x2C, 0x20)
    buffer.appendFormattedNumber(m.m43(), cssFormatted: false)
    buffer.appendASCII(0x2C, 0x20)
    buffer.appendFormattedNumber(m.m44(), cssFormatted: false)
}

private func appendMatrixCSSValues(
    _ m: WebCore.TransformationMatrix,
    is2D: Bool,
    to list: inout WebCore.CSSTypedOMCSSValueList
) {
    if is2D {
        list.items.reserveCapacity(6)
        list.append(WebCore.CSSPrimitiveValue.create(m.a()).get())
        list.append(WebCore.CSSPrimitiveValue.create(m.b()).get())
        list.append(WebCore.CSSPrimitiveValue.create(m.c()).get())
        list.append(WebCore.CSSPrimitiveValue.create(m.d()).get())
        list.append(WebCore.CSSPrimitiveValue.create(m.e()).get())
        list.append(WebCore.CSSPrimitiveValue.create(m.f()).get())
        return
    }
    list.items.reserveCapacity(16)
    list.append(WebCore.CSSPrimitiveValue.create(m.m11()).get())
    list.append(WebCore.CSSPrimitiveValue.create(m.m12()).get())
    list.append(WebCore.CSSPrimitiveValue.create(m.m13()).get())
    list.append(WebCore.CSSPrimitiveValue.create(m.m14()).get())
    list.append(WebCore.CSSPrimitiveValue.create(m.m21()).get())
    list.append(WebCore.CSSPrimitiveValue.create(m.m22()).get())
    list.append(WebCore.CSSPrimitiveValue.create(m.m23()).get())
    list.append(WebCore.CSSPrimitiveValue.create(m.m24()).get())
    list.append(WebCore.CSSPrimitiveValue.create(m.m31()).get())
    list.append(WebCore.CSSPrimitiveValue.create(m.m32()).get())
    list.append(WebCore.CSSPrimitiveValue.create(m.m33()).get())
    list.append(WebCore.CSSPrimitiveValue.create(m.m34()).get())
    list.append(WebCore.CSSPrimitiveValue.create(m.m41()).get())
    list.append(WebCore.CSSPrimitiveValue.create(m.m42()).get())
    list.append(WebCore.CSSPrimitiveValue.create(m.m43()).get())
    list.append(WebCore.CSSPrimitiveValue.create(m.m44()).get())
}

private func serializeTwoOrThree(
    _ prefix: Swift.String,
    _ a: WebCore.CSSNumericValue,
    _ b: WebCore.CSSNumericValue?,
    _ c: WebCore.CSSNumericValue?,
    into buffer: inout CodeUnitBuffer
) {
    buffer.appendASCII(prefix)
    appendNumeric(a, to: &buffer)
    if let b {
        buffer.appendASCII(0x2C, 0x20)
        appendNumeric(b, to: &buffer)
    }
    if let c {
        buffer.appendASCII(0x2C, 0x20)
        appendNumeric(c, to: &buffer)
    }
    buffer.appendASCII(0x29)
}

private func serializePerspective(
    _ numeric: WebCore.CSSNumericValue?,
    _ keyword: WTF.String,
    _ isKeywordValue: Bool,
    into buffer: inout CodeUnitBuffer
) {
    buffer.appendASCII("perspective(")
    if let numeric {
        let wrap = numeric.styleValueType() == .CSSUnitValue && numeric.unitValue() < 0.0
        if wrap { buffer.appendASCII(0x63, 0x61, 0x6C, 0x63, 0x28) }
        appendNumeric(numeric, to: &buffer)
        if wrap { buffer.appendASCII(0x29) }
    } else if isKeywordValue {
        buffer.appendWTFString(cssTypedOMKeywordSerialize(keyword))
    } else {
        buffer.appendWTFString(keyword)
    }
    buffer.appendASCII(0x29)
}

// MARK: - CSSMatrixComponent & Function Dispatch

private func matrixComponentFromFunction(
    _ name: WebCore.CSSValueID,
    _ fnArgs: borrowing WebCore.CSSTypedOMCSSValueList,
    _ doc: WebCore.Document
) -> WebCore.CSSTypedOMResult {
    var args = WebCore.CSSTypedOMNumericList()
    if let error = reifyFunctionNumerics(fnArgs, doc, into: &args, unitOnly: true) { return error }
    let count = args.items.size()
    switch name {
    case .Matrix:
        guard count == 6 else {
            return failTypedOMResult(.TypeError, "Unexpected number of values.")
        }
        let m = WebCore.TransformationMatrix(
            args.at(0).get().unitValue(),
            args.at(1).get().unitValue(),
            args.at(2).get().unitValue(),
            args.at(3).get().unitValue(),
            args.at(4).get().unitValue(),
            args.at(5).get().unitValue()
        )
        return okTransformComponent(
            WebCore.cssTypedOMMakeTransform(
                .MatrixComponent,
                true,
                WebCore.CSSTypedOMNumericList(),
                nil,
                m,
                true
            )
            .get()
        )
    case .Matrix3d:
        guard count == 16 else {
            return failTypedOMResult(.TypeError, "Unexpected number of values.")
        }
        let m = WebCore.TransformationMatrix(
            args.at(0).get().unitValue(),
            args.at(1).get().unitValue(),
            args.at(2).get().unitValue(),
            args.at(3).get().unitValue(),
            args.at(4).get().unitValue(),
            args.at(5).get().unitValue(),
            args.at(6).get().unitValue(),
            args.at(7).get().unitValue(),
            args.at(8).get().unitValue(),
            args.at(9).get().unitValue(),
            args.at(10).get().unitValue(),
            args.at(11).get().unitValue(),
            args.at(12).get().unitValue(),
            args.at(13).get().unitValue(),
            args.at(14).get().unitValue(),
            args.at(15).get().unitValue()
        )
        return okTransformComponent(
            WebCore.cssTypedOMMakeTransform(
                .MatrixComponent,
                false,
                WebCore.CSSTypedOMNumericList(),
                nil,
                m,
                false
            )
            .get()
        )
    default:
        let mat = WebCore.TransformationMatrix()
        return okTransformComponent(
            WebCore.cssTypedOMMakeTransform(
                .MatrixComponent,
                true,
                WebCore.CSSTypedOMNumericList(),
                nil,
                mat,
                true
            )
            .get()
        )
    }
}

func createTransformComponentFromFunction(
    _ name: WebCore.CSSValueID,
    _ a: borrowing WebCore.CSSTypedOMCSSValueList,
    _ doc: WebCore.Document
) -> WebCore.CSSTypedOMResult {
    switch name {
    case .TranslateX, .TranslateY, .TranslateZ, .Translate, .Translate3d:
        return translateFromFunction(name, a, doc)
    case .ScaleX, .ScaleY, .ScaleZ, .Scale, .Scale3d: return scaleFromFunction(name, a, doc)
    case .RotateX, .RotateY, .RotateZ, .Rotate, .Rotate3d: return rotateFromFunction(name, a, doc)
    case .SkewX: return skewAxisFromFunction(name, a, doc, isX: true)
    case .SkewY: return skewAxisFromFunction(name, a, doc, isX: false)
    case .Skew: return skewFromFunction(name, a, doc)
    case .Perspective: return perspectiveFromFunction(name, a, doc)
    case .Matrix, .Matrix3d: return matrixComponentFromFunction(name, a, doc)
    default: return failTypedOMResult(.TypeError, "Unexpected function value type")
    }
}

// MARK: - MatrixComponent & Value Serialization

private func serializeMatrixComponent(
    _ component: WebCore.CSSTransformComponent,
    into buffer: inout CodeUnitBuffer
) {
    let is2D = component.is2D()
    if is2D {
        buffer.appendASCII(0x6D, 0x61, 0x74, 0x72)
        buffer.appendASCII(0x69, 0x78, 0x28)
    } else {
        buffer.appendASCII(0x6D, 0x61, 0x74, 0x72, 0x69)
        buffer.appendASCII(0x78, 0x33, 0x64, 0x28)
    }
    appendMatrixElements(
        WebCore.cssTypedOMReadTransformExtra(component).matrix,
        is2D: is2D,
        to: &buffer
    )
    buffer.appendASCII(0x29)
}

private func matrixComponentToMatrix(
    _ component: WebCore.CSSTransformComponent
)
    -> WebCore.CSSTypedOMMatrixResult
{
    let stored = WebCore.cssTypedOMReadTransformExtra(component)
    if !component.is2D() { return okMatrixResult(stored.matrix, is2D: stored.flag) }
    let m = stored.matrix
    return okMatrixResult(
        WebCore.TransformationMatrix(m.a(), m.b(), m.c(), m.d(), m.e(), m.f()),
        is2D: true
    )
}

extension WebCore.CSSTransformComponent {
    @cxx
    @implementation
    func toString() -> WTF.String {
        var buffer = CodeUnitBuffer()
        serializeTransformComponent(self, into: &buffer)
        return buffer.makeWTFString()
    }
}

func transformNumeric(
    _ component: WebCore.CSSTransformComponent,
    _ index: UInt8
)
    -> WebCore.CSSNumericValue
{
    guard let value = WebCore.cssTypedOMTransformNumericAt(component, index) else {
        preconditionFailure()
    }
    return value
}

private func serializeTransformComponent(
    _ component: WebCore.CSSTransformComponent,
    into buffer: inout CodeUnitBuffer
) {
    switch component.transformType() {
    case .Translate:
        let x = transformNumeric(component, 0)
        let y = transformNumeric(component, 1)
        let z = component.is2D() ? nil : WebCore.cssTypedOMTransformNumericAt(component, 2)
        serializeTwoOrThree(component.is2D() ? "translate(" : "translate3d(", x, y, z, into: &buffer)
    case .Rotate:
        let angle = transformNumeric(component, 3)
        if component.is2D() {
            serializeTwoOrThree("rotate(", angle, nil, nil, into: &buffer)
            return
        }
        buffer.appendASCII(0x72, 0x6F, 0x74, 0x61, 0x74)
        buffer.appendASCII(0x65, 0x33, 0x64, 0x28)
        appendNumeric(transformNumeric(component, 0), to: &buffer)
        buffer.appendASCII(0x2C, 0x20)
        appendNumeric(transformNumeric(component, 1), to: &buffer)
        buffer.appendASCII(0x2C, 0x20)
        appendNumeric(transformNumeric(component, 2), to: &buffer)
        buffer.appendASCII(0x2C, 0x20)
        appendNumeric(angle, to: &buffer)
        buffer.appendASCII(0x29)
    case .Scale:
        let x = transformNumeric(component, 0)
        let y = transformNumeric(component, 1)
        let z = component.is2D() ? nil : WebCore.cssTypedOMTransformNumericAt(component, 2)
        serializeTwoOrThree(component.is2D() ? "scale(" : "scale3d(", x, y, z, into: &buffer)
    case .Skew:
        let ax = transformNumeric(component, 0)
        let ay = transformNumeric(component, 1)
        let omitY = ay.styleValueType() == .CSSUnitValue && ay.unitValue() == 0.0
        serializeTwoOrThree("skew(", ax, omitY ? nil : ay, nil, into: &buffer)
    case .SkewX:
        serializeTwoOrThree("skewX(", transformNumeric(component, 0), nil, nil, into: &buffer)
    case .SkewY:
        serializeTwoOrThree("skewY(", transformNumeric(component, 0), nil, nil, into: &buffer)
    case .Perspective:
        let extra = WebCore.cssTypedOMReadTransformExtra(component)
        serializePerspective(
            WebCore.cssTypedOMTransformNumericAt(component, 0),
            extra.text,
            extra.flag,
            into: &buffer
        )
    case .MatrixComponent:
        serializeMatrixComponent(component, into: &buffer)
    @unknown default:
        break
    }
}

@_expose(Cxx)
func cssTypedOMTransformComponentToMatrix(
    _ component: WebCore.CSSTransformComponent
)
    -> WebCore.CSSTypedOMMatrixResult
{
    switch component.transformType() {
    case .Translate:
        let xVal = transformNumeric(component, 0)
        let yVal = transformNumeric(component, 1)
        let zVal = transformNumeric(component, 2)
        guard xVal.styleValueType() == .CSSUnitValue, yVal.styleValueType() == .CSSUnitValue,
            zVal.styleValueType() == .CSSUnitValue,
            let xPx = convertUnitValue(xVal.unitValue(), from: xVal.unitType(), to: .Px),
            let yPx = convertUnitValue(yVal.unitValue(), from: yVal.unitType(), to: .Px),
            let zPx = convertUnitValue(zVal.unitValue(), from: zVal.unitType(), to: .Px)
        else { return failMatrixResult("") }
        var matrix = WebCore.TransformationMatrix()
        if component.is2D() {
            matrix.translateBy(xPx, yPx)
        } else {
            transformationMatrixTranslate3d(&matrix, xPx, yPx, zPx)
        }
        return okMatrixResult(matrix, is2D: component.is2D())
    case .Rotate:
        let xVal = transformNumeric(component, 0)
        let yVal = transformNumeric(component, 1)
        let zVal = transformNumeric(component, 2)
        let aVal = transformNumeric(component, 3)
        guard xVal.styleValueType() == .CSSUnitValue, yVal.styleValueType() == .CSSUnitValue,
            zVal.styleValueType() == .CSSUnitValue, aVal.styleValueType() == .CSSUnitValue,
            let deg = convertUnitValue(aVal.unitValue(), from: aVal.unitType(), to: .Deg)
        else { return failMatrixResult("") }
        var matrix = WebCore.TransformationMatrix()
        if component.is2D() {
            transformationMatrixRotate(&matrix, deg, true)
        } else {
            transformationMatrixRotate3d(
                &matrix,
                xVal.unitValue(),
                yVal.unitValue(),
                zVal.unitValue(),
                deg,
                true
            )
        }
        return okMatrixResult(matrix, is2D: component.is2D())
    case .Scale:
        let xVal = transformNumeric(component, 0)
        let yVal = transformNumeric(component, 1)
        let zVal = transformNumeric(component, 2)
        guard xVal.styleValueType() == .CSSUnitValue, yVal.styleValueType() == .CSSUnitValue,
            zVal.styleValueType() == .CSSUnitValue
        else { return failMatrixResult("") }
        var matrix = WebCore.TransformationMatrix()
        if component.is2D() {
            transformationMatrixScaleNonUniform(&matrix, xVal.unitValue(), yVal.unitValue())
        } else {
            transformationMatrixScale3d(&matrix, xVal.unitValue(), yVal.unitValue(), zVal.unitValue())
        }
        return okMatrixResult(matrix, is2D: component.is2D())
    case .Skew:
        return skewMatrix(
            WebCore.cssTypedOMTransformNumericAt(component, 0),
            WebCore.cssTypedOMTransformNumericAt(component, 1)
        )
    case .SkewX:
        return skewMatrix(WebCore.cssTypedOMTransformNumericAt(component, 0), nil)
    case .SkewY:
        return skewMatrix(nil, WebCore.cssTypedOMTransformNumericAt(component, 0))
    case .Perspective:
        guard let length = WebCore.cssTypedOMTransformNumericAt(component, 0) else {
            return okMatrixResult(WebCore.TransformationMatrix(), is2D: true)
        }
        guard length.styleValueType() == .CSSUnitValue else { return failMatrixResult("") }
        guard let valuePx = convertUnitValue(length.unitValue(), from: length.unitType(), to: .Px)
        else {
            return failMatrixResult("Length unit is not compatible with 'px'")
        }
        var matrix = WebCore.TransformationMatrix()
        transformationMatrixApplyPerspective(&matrix, valuePx)
        return okMatrixResult(matrix, is2D: false)
    case .MatrixComponent:
        return matrixComponentToMatrix(component)
    @unknown default:
        return failMatrixResult("")
    }
}

extension WebCore.CSSMatrixComponent {
    @cxx
    @implementation
    override func toCSSValue() -> WebCore.CSSTypedOMCSSValueRef {
        var list = WebCore.CSSTypedOMCSSValueList()
        appendMatrixCSSValues(
            WebCore.cssTypedOMReadTransformExtra(self).matrix,
            is2D: is2D(),
            to: &list
        )
        return WebCore.cssTypedOMMakeCSSValueList(is2D() ? .Matrix : .Matrix3d, list)
    }
}

@_expose(Cxx)
func cssTypedOMTransformFromFunction(
    _ name: WebCore.CSSValueID,
    _ fnArgs: consuming WebCore.CSSTypedOMCSSValueList,
    _ doc: WebCore.Document,
    _ expected: WebCore.CSSTransformType
) -> WebCore.CSSTypedOMResult {
    switch expected {
    case .Translate: return translateFromFunction(name, fnArgs, doc)
    case .Rotate: return rotateFromFunction(name, fnArgs, doc)
    case .Scale: return scaleFromFunction(name, fnArgs, doc)
    case .Skew: return skewFromFunction(name, fnArgs, doc)
    case .SkewX: return skewAxisFromFunction(name, fnArgs, doc, isX: true)
    case .SkewY: return skewAxisFromFunction(name, fnArgs, doc, isX: false)
    case .Perspective: return perspectiveFromFunction(name, fnArgs, doc)
    case .MatrixComponent: return matrixComponentFromFunction(name, fnArgs, doc)
    @unknown default: return failTypedOMResult(.TypeError)
    }
}

extension WebCore.CSSTransformValue {
    @cxx
    @implementation
    func serializeSwift() -> WTF.String {
        var buffer = CodeUnitBuffer()
        let count = self.length()
        buffer.reserveCapacity(count * 16)
        for i in 0..<count {
            if i > 0 { buffer.appendASCII(0x20) }
            if let comp = self.item(i).get() {
                serializeTransformComponent(comp, into: &buffer)
            }
        }
        return buffer.makeWTFString()
    }
}

@_expose(Cxx)
func cssTypedOMTransformValueToMatrix(
    _ value: WebCore.CSSTransformValue
)
    -> WebCore.CSSTypedOMMatrixResult
{
    var matrix = WebCore.TransformationMatrix()
    var is2D = true
    let count = value.length()
    for i in 0..<count {
        guard let comp = value.item(i).get() else { continue }
        let compResult = cssTypedOMTransformComponentToMatrix(comp)
        if compResult.hasException { return compResult }
        if !compResult.flag { is2D = false }
        transformationMatrixMultiply(&matrix, compResult.matrix)
    }
    return okMatrixResult(matrix, is2D: is2D)
}
