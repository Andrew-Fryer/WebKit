// Copyright (C) 2019-2026 Apple Inc. All rights reserved.
// Copyright (C) 2025-2026 Samuel Weinig <sam@webkit.org>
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
internal import WebCore_Private.Core.CSSUnitValue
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

// MARK: - Helpers

private func prependBase(
    _ base: WebCore.CSSNumericValue,
    matching kind: WebCore.CSSStyleValueType,
    to list: inout [WebCore.CSSNumericValue]
) {
    if base.styleValueType() == kind {
        list.reserveCapacity(list.count + 4)
        var index = 0
        while let child = base.mathOperand(index) {
            list.append(child)
            index += 1
        }
    } else {
        list.append(base)
    }
}

private func makeUnaryMath(
    _ kind: WebCore.CSSStyleValueType,
    _ numeric: WebCore.CSSNumericValue
)
    -> WebCore.CSSNumericValue
{
    var list = WebCore.CSSTypedOMNumericList()
    list.append(numeric)
    guard let created = WebCore.cssTypedOMCreateMath(kind, list).numeric.get() else {
        preconditionFailure("Unary math creation cannot fail")
    }
    return created
}

private func negated(_ numeric: WebCore.CSSNumericValue) -> WebCore.CSSNumericValue {
    // https://drafts.css-houdini.org/css-typed-om/#cssmath-negate-a-cssnumericvalue
    if numeric.styleValueType() == .CSSMathNegate, let inner = numeric.mathOperand(0) {
        return inner
    }
    if numeric.styleValueType() == .CSSUnitValue {
        return WebCore.CSSUnitValue.create(-numeric.unitValue(), numeric.unitType()).get()
    }
    return makeUnaryMath(.CSSMathNegate, numeric)
}

private func inverted(_ numeric: WebCore.CSSNumericValue) -> WebCore.CSSNumericValue? {
    // https://drafts.css-houdini.org/css-typed-om/#cssmath-invert-a-cssnumericvalue
    if numeric.styleValueType() == .CSSMathInvert, let inner = numeric.mathOperand(0) {
        return inner
    }
    if numeric.styleValueType() == .CSSUnitValue && numeric.unitType() == .Number {
        let raw = numeric.unitValue()
        if raw == 0.0 {
            return nil
        }
        return WebCore.CSSUnitValue.create(1.0 / raw, .Number).get()
    }
    return makeUnaryMath(.CSSMathInvert, numeric)
}

private func toNumericList(_ items: [WebCore.CSSNumericValue]) -> WebCore.CSSTypedOMNumericList {
    var list = WebCore.CSSTypedOMNumericList()
    list.items.reserveCapacity(items.count)
    for item in items {
        list.append(item)
    }
    return list
}

private func combineSameUnit(
    _ list: [WebCore.CSSNumericValue],
    _ op: (Double, Double) -> Double
)
    -> WebCore.CSSTypedOMResult?
{
    guard let first = list.first, first.styleValueType() == .CSSUnitValue else { return nil }
    let unit = first.unitType()
    var result = first.unitValue()
    for item in list.dropFirst() {
        guard item.styleValueType() == .CSSUnitValue, item.unitType() == unit else { return nil }
        result = op(result, item.unitValue())
    }
    let combined = WebCore.CSSUnitValue.create(result, unit)
    return okTypedOMResult(combined.get())
}

private func multiplyList(_ list: [WebCore.CSSNumericValue]) -> WebCore.CSSTypedOMResult {
    var allUnits = !list.isEmpty
    var nonNumberUnit: WebCore.CSSUnitType?
    var multipleUnits = false
    for item in list {
        guard item.styleValueType() == .CSSUnitValue else {
            allUnits = false
            break
        }
        let unit = item.unitType()
        if unit != .Number {
            if nonNumberUnit != nil {
                multipleUnits = true
                break
            }
            nonNumberUnit = unit
        }
    }
    if allUnits && !multipleUnits {
        var product = 1.0
        for item in list {
            product *= item.unitValue()
        }
        let combined = WebCore.CSSUnitValue.create(product, nonNumberUnit ?? .Number)
        return okTypedOMResult(combined.get())
    }
    return WebCore.cssTypedOMCreateMath(.CSSMathProduct, toNumericList(list))
}

private enum NumericBatchOp: UInt8 {
    case add = 0
    case sub = 1
    case mul = 2
    case div = 3
    case min = 4
    case max = 5
}

private func tryFastSameUnitFold(
    _ op: NumericBatchOp,
    _ base: WebCore.CSSNumericValue,
    _ items: borrowing WebCore.CSSTypedOMNumericList,
    _ count: Int
) -> WebCore.CSSTypedOMResult? {
    guard base.styleValueType() == .CSSUnitValue else {
        return nil
    }
    let baseUnit = base.unitType()
    switch op {
    case .add, .sub, .min, .max:
        var acc = base.unitValue()
        for index in 0..<count {
            let item = items.at(index).get()
            guard item.styleValueType() == .CSSUnitValue, item.unitType() == baseUnit else {
                return nil
            }
            let rhs = item.unitValue()
            switch op {
            case .add: acc += rhs
            case .sub: acc -= rhs
            case .min: acc = rhs < acc ? rhs : acc
            case .max: acc = acc < rhs ? rhs : acc
            case .mul, .div: break
            }
        }
        return okTypedOMResult(WebCore.CSSUnitValue.create(acc, baseUnit).get())
    case .mul, .div:
        var product = base.unitValue()
        var nonNumberUnit: WebCore.CSSUnitType? = baseUnit == .Number ? nil : baseUnit
        for index in 0..<count {
            let item = items.at(index).get()
            guard item.styleValueType() == .CSSUnitValue else {
                return nil
            }
            let unit = item.unitType()
            let val = item.unitValue()
            if op == .div {
                if unit != .Number {
                    return nil
                }
                if val == 0.0 {
                    return failTypedOMResult(.RangeError)
                }
                product *= (1.0 / val)
            } else {
                if unit != .Number {
                    if nonNumberUnit != nil {
                        return nil
                    }
                    nonNumberUnit = unit
                }
                product *= val
            }
        }
        return okTypedOMResult(WebCore.CSSUnitValue.create(product, nonNumberUnit ?? .Number).get())
    }
}

// MARK: - Arithmetic & Comparison

func okTypedOMResult(_ value: WebCore.CSSNumericValue) -> WebCore.CSSTypedOMResult {
    var result = WebCore.CSSTypedOMResult()
    result.value = WebCore.CSSTypedOMStyleValueRef(value)
    result.numeric = WebCore.CSSTypedOMNumericRef(value)
    return result
}

@_expose(Cxx)
func cssTypedOMNumericApply(
    _ opRaw: UInt8,
    _ base: WebCore.CSSNumericValue,
    _ items: consuming WebCore.CSSTypedOMNumericList
) -> WebCore.CSSTypedOMResult {
    let op = NumericBatchOp(rawValue: opRaw) ?? .max
    let count = items.items.size()
    if let fast = tryFastSameUnitFold(op, base, items, count) {
        return fast
    }
    var list: [WebCore.CSSNumericValue] = []
    list.reserveCapacity(count + 1)
    switch op {
    case .add:
        prependBase(base, matching: .CSSMathSum, to: &list)
        for i in 0..<count { list.append(items.at(i).get()) }
        return combineSameUnit(list, +)
            ?? WebCore.cssTypedOMCreateMath(.CSSMathSum, toNumericList(list))
    case .sub:
        prependBase(base, matching: .CSSMathSum, to: &list)
        for i in 0..<count { list.append(negated(items.at(i).get())) }
        return combineSameUnit(list, +)
            ?? WebCore.cssTypedOMCreateMath(.CSSMathSum, toNumericList(list))
    case .mul:
        prependBase(base, matching: .CSSMathProduct, to: &list)
        for i in 0..<count { list.append(items.at(i).get()) }
        return multiplyList(list)
    case .div:
        prependBase(base, matching: .CSSMathProduct, to: &list)
        for i in 0..<count {
            guard let inv = inverted(items.at(i).get()) else {
                return failTypedOMResult(.RangeError)
            }
            list.append(inv)
        }
        return multiplyList(list)
    case .min:
        prependBase(base, matching: .CSSMathMin, to: &list)
        for i in 0..<count { list.append(items.at(i).get()) }
        // Match C++ std::min<double>: (b < a) ? b : a.
        return combineSameUnit(list, { $1 < $0 ? $1 : $0 })
            ?? WebCore.cssTypedOMCreateMath(.CSSMathMin, toNumericList(list))
    case .max:
        prependBase(base, matching: .CSSMathMax, to: &list)
        for i in 0..<count { list.append(items.at(i).get()) }
        // Match C++ std::max<double>: (a < b) ? b : a.
        return combineSameUnit(list, { $0 < $1 ? $1 : $0 })
            ?? WebCore.cssTypedOMCreateMath(.CSSMathMax, toNumericList(list))
    }
}

@_expose(Cxx)
func cssTypedOMNumericEquals(
    _ base: WebCore.CSSNumericValue,
    _ items: consuming WebCore.CSSTypedOMNumericList
) -> Bool {
    let count = items.items.size()
    for i in 0..<count where !base.equals(items.at(i).get()) {
        return false
    }
    return true
}
