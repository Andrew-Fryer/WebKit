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
internal import WebCore_Private.Core.CSSTransformComponent
internal import WebCore_Private.Core.CSSTransformListValue
internal import WebCore_Private.Core.CSSTransformValue
internal import WebCore_Private.Core.CSSTypedOMSwiftBridge
internal import WebCore_Private.Core.CSSValue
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

// MARK: - Shared Transform Helpers

enum TransformNumericKind: UInt8 {
    case length = 0
    case angle = 1
    case number = 2
    case lengthPercentage = 3
}

func okTransformComponent(_ component: WebCore.CSSTransformComponent) -> WebCore.CSSTypedOMResult {
    var result = WebCore.CSSTypedOMResult()
    result.component = WebCore.CSSTypedOMTransformComponentRef(component)
    return result
}

func okMatrixResult(_ matrix: WebCore.TransformationMatrix, is2D: Bool) -> WebCore.CSSTypedOMMatrixResult {
    var result = WebCore.CSSTypedOMMatrixResult()
    result.matrix = matrix
    result.flag = is2D
    return result
}

private func matchesBaseType(_ type: CSSNumericTypeValue, index: Int) -> Bool {
    (index == 6 || type.percentHint == nil) && type.nonZeroEntryCount() == 1
        && (type[index] ?? 0) != 0
}

func matchesTransformNumeric(_ value: WebCore.CSSNumericValue, kind: TransformNumericKind) -> Bool {
    let type = CSSNumericTypeValue(WebCore.cssTypedOMNumericBridgeType(value))
    switch kind {
    case .length: return matchesBaseType(type, index: 0)
    case .angle: return matchesBaseType(type, index: 1)
    case .number: return type.nonZeroEntryCount() == 0 && type.percentHint == nil
    case .lengthPercentage: return matchesBaseType(type, index: 0) || matchesBaseType(type, index: 6)
    }
}

func reifyFunctionNumerics(
    _ args: borrowing WebCore.CSSTypedOMCSSValueList,
    _ doc: WebCore.Document,
    into out: inout WebCore.CSSTypedOMNumericList,
    unitOnly: Bool = false
) -> WebCore.CSSTypedOMResult? {
    let count = args.items.size()
    out.items.reserveCapacity(count)
    for i in 0..<count {
        let item = args.at(i).get()
        guard item.isPrimitiveValue() else {
            return failTypedOMResult(.TypeError)
        }
        let reified = WebCore.cssTypedOMReifyCSSValueLeaf(doc, item, .Invalid, WTF.AtomString(), unitOnly)
        if reified.hasException { return reified }
        guard let numeric = reified.numeric.get() else {
            return failTypedOMResult(.TypeError)
        }
        if unitOnly && numeric.styleValueType() != .CSSUnitValue {
            return failTypedOMResult(.TypeError)
        }
        out.append(numeric)
    }
    return nil
}

func makeFunctionCSSValue(
    _ name: WebCore.CSSValueID,
    _ v0: WebCore.CSSValue
) -> WebCore.CSSTypedOMCSSValueRef {
    var list = WebCore.CSSTypedOMCSSValueList()
    list.items.reserveCapacity(1)
    list.append(v0)
    return WebCore.cssTypedOMMakeCSSValueList(name, list)
}

func makeFunctionCSSValue(
    _ name: WebCore.CSSValueID,
    _ v0: WebCore.CSSValue,
    _ v1: WebCore.CSSValue
) -> WebCore.CSSTypedOMCSSValueRef {
    var list = WebCore.CSSTypedOMCSSValueList()
    list.items.reserveCapacity(2)
    list.append(v0)
    list.append(v1)
    return WebCore.cssTypedOMMakeCSSValueList(name, list)
}

func makeFunctionCSSValue(
    _ name: WebCore.CSSValueID,
    _ v0: WebCore.CSSValue,
    _ v1: WebCore.CSSValue,
    _ v2: WebCore.CSSValue
) -> WebCore.CSSTypedOMCSSValueRef {
    var list = WebCore.CSSTypedOMCSSValueList()
    list.items.reserveCapacity(3)
    list.append(v0)
    list.append(v1)
    list.append(v2)
    return WebCore.cssTypedOMMakeCSSValueList(name, list)
}

func makeFunctionCSSValue(
    _ name: WebCore.CSSValueID,
    _ v0: WebCore.CSSValue,
    _ v1: WebCore.CSSValue,
    _ v2: WebCore.CSSValue,
    _ v3: WebCore.CSSValue
) -> WebCore.CSSTypedOMCSSValueRef {
    var list = WebCore.CSSTypedOMCSSValueList()
    list.items.reserveCapacity(4)
    list.append(v0)
    list.append(v1)
    list.append(v2)
    list.append(v3)
    return WebCore.cssTypedOMMakeCSSValueList(name, list)
}

// MARK: - @cxx @implementation on CSSTransformValue

extension WebCore.CSSTransformValue {
    @cxx
    @implementation
    func is2D() -> Bool {
        // https://drafts.css-houdini.org/css-typed-om/#dom-csstransformvalue-is2d
        let count = length()
        for i in 0..<count {
            if let component = item(i).get(), !component.is2D() { return false }
        }
        return true
    }

    @cxx
    @implementation
    override func toCSSValue() -> WebCore.CSSTypedOMCSSValueRef {
        var list = WebCore.CSSTypedOMCSSValueList()
        let count = length()
        list.items.reserveCapacity(count)
        for i in 0..<count {
            if let component = item(i).get(), let cssValue = component.toCSSValue().get() {
                list.append(cssValue)
            }
        }
        return WebCore.cssTypedOMMakeCSSValueList(.Invalid, list)
    }
}

// MARK: - C++ Interop Entry Points

@_expose(Cxx)
func cssTypedOMValidateTransformNumeric(_ value: WebCore.CSSNumericValue, _ kindRaw: UInt8) -> Bool {
    guard let kind = TransformNumericKind(rawValue: kindRaw) else { return false }
    return matchesTransformNumeric(value, kind: kind)
}

/// Converts a C++ transform function list into `CSSTransformComponent` items appended to `components`.
///
/// `components` is owned by the C++ caller (`CSSTransformValue::create`), which outlives this call and takes
/// ownership of the appended component references upon return.
@_expose(Cxx)
func cssTypedOMTransformValueCreateFromList(
    _ list: consuming WebCore.CSSTypedOMCSSValueList,
    _ document: WebCore.Document,
    _ components: inout WebCore.CSSTypedOMTransformList
) -> WebCore.CSSTypedOMResult {
    let count = list.items.size()
    components.items.reserveCapacity(count)
    for i in 0..<count {
        var args = WebCore.CSSTypedOMCSSValueList()
        let name = WebCore.cssTypedOMUnpackCSSValueVector(list.at(i).get(), &args)
        if name == .Invalid {
            return failTypedOMResult(.TypeError, "Expected only function values in a transform list.")
        }
        let created = createTransformComponentFromFunction(name, args, document)
        if created.hasException { return created }
        if let comp = created.component.get() { components.append(comp) }
    }
    return WebCore.CSSTypedOMResult()
}
