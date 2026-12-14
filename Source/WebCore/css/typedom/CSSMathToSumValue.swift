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

// MARK: - SumValue

private struct CSSNumericUnitExponent: Equatable {
    var unit: WebCore.CSSUnitType
    var exponent: Int32
}

private struct UnitMap: Equatable {
    private var inline = InlineArray<4, CSSNumericUnitExponent>(
        repeating: CSSNumericUnitExponent(unit: .Unknown, exponent: 0)
    )
    private var inlineCount = 0
    private var overflow: [CSSNumericUnitExponent] = []

    var count: Int {
        overflow.isEmpty ? inlineCount : overflow.count
    }

    var isEmpty: Bool {
        count == 0
    }

    @inline(always)
    init() {}

    @inline(always)
    init(single entry: CSSNumericUnitExponent) {
        var ms = inline.mutableSpan
        ms[0] = entry
        inlineCount = 1
    }

    @inline(always)
    mutating func reserveCapacity(_ capacity: Int) {
        if capacity > 4 {
            overflow.reserveCapacity(capacity)
        }
    }

    subscript(index: Int) -> CSSNumericUnitExponent {
        @inline(always)
        get {
            overflow.isEmpty ? inline.span[index] : overflow[index]
        }
        @inline(always)
        set {
            if overflow.isEmpty {
                var ms = inline.mutableSpan
                ms[index] = newValue
            } else {
                overflow[index] = newValue
            }
        }
    }

    @inline(always)
    mutating func append(_ entry: CSSNumericUnitExponent) {
        if overflow.isEmpty {
            if inlineCount < 4 {
                var ms = inline.mutableSpan
                ms[inlineCount] = entry
                inlineCount += 1
                return
            }
            overflow.reserveCapacity(8)
            let s = inline.span
            for i in 0..<4 {
                overflow.append(s[i])
            }
        }
        overflow.append(entry)
    }

    @inline(always)
    static func == (lhs: UnitMap, rhs: UnitMap) -> Bool {
        let count = lhs.count
        if count != rhs.count { return false }
        if lhs.overflow.isEmpty && rhs.overflow.isEmpty {
            let ls = lhs.inline.span
            let rs = rhs.inline.span
            for i in 0..<count where ls[i] != rs[i] {
                return false
            }
            return true
        }
        for i in 0..<count where lhs[i] != rhs[i] {
            return false
        }
        return true
    }
}

private struct CSSNumericSumAddend {
    var value: Double
    var units: UnitMap
}

enum CSSNumericSumUnitsResult {
    case ok([(value: Double, unit: WebCore.CSSUnitType)])
    case noSumValue
    case nonUnitAddend
}

private func unitMapToNumericType(_ units: UnitMap) -> CSSNumericTypeValue? {
    // https://drafts.css-houdini.org/css-typed-om/#create-a-type-from-a-unit-map
    var type = CSSNumericTypeValue()
    for i in 0..<units.count {
        let entry = units[i]
        guard let unitType = CSSNumericTypeValue.create(unit: entry.unit, exponent: entry.exponent),
            let multiplied = CSSNumericTypeValue.multiply(type, unitType)
        else {
            return nil
        }
        type = multiplied
    }
    return type
}

private func multiplyUnitMaps(
    _ lhs: UnitMap,
    _ rhs: UnitMap
) -> UnitMap? {
    // https://drafts.css-houdini.org/css-typed-om/#product-of-two-unit-maps
    var result = UnitMap()
    var i = 0
    var j = 0
    let lhsCount = lhs.count
    let rhsCount = rhs.count
    result.reserveCapacity(lhsCount + rhsCount)
    while i < lhsCount && j < rhsCount {
        let a = lhs[i]
        let b = rhs[j]
        if a.unit.rawValue < b.unit.rawValue {
            result.append(a)
            i += 1
        } else if b.unit.rawValue < a.unit.rawValue {
            result.append(b)
            j += 1
        } else {
            let (sum, overflow) = a.exponent.addingReportingOverflow(b.exponent)
            if overflow || sum == CSSNumericTypeValue.emptySentinel {
                return nil
            }
            if sum != 0 {
                result.append(CSSNumericUnitExponent(unit: a.unit, exponent: sum))
            }
            i += 1
            j += 1
        }
    }
    while i < lhsCount {
        result.append(lhs[i])
        i += 1
    }
    while j < rhsCount {
        result.append(rhs[j])
        j += 1
    }
    return result
}

private func computeSumValue(_ numeric: WebCore.CSSNumericValue) -> [CSSNumericSumAddend]? {
    // https://drafts.css-houdini.org/css-typed-om/#create-a-sum-value
    switch numeric.styleValueType() {
    case .CSSUnitValue:
        let sourceUnit = numeric.unitType()
        var canonicalUnit = WebCore.canonicalUnitTypeForUnitType(sourceUnit)
        if canonicalUnit == .Unknown { canonicalUnit = sourceUnit }
        let scale = canonicalScaleFactor(for: sourceUnit) / canonicalScaleFactor(for: canonicalUnit)
        let converted = numeric.unitValue() * scale
        if sourceUnit == .Number {
            return [CSSNumericSumAddend(value: converted, units: UnitMap())]
        }
        let unitExp = CSSNumericUnitExponent(unit: canonicalUnit, exponent: 1)
        return [CSSNumericSumAddend(value: converted, units: UnitMap(single: unitExp))]

    case .CSSMathNegate:
        guard let operand = numeric.mathOperand(0), var values = computeSumValue(operand) else { return nil }
        for i in 0..<values.count { values[i].value *= -1.0 }
        return values

    case .CSSMathInvert:
        guard let operand = numeric.mathOperand(0),
            var values = computeSumValue(operand), values.count == 1
        else { return nil }
        if values[0].value == 0.0 { return nil }
        values[0].value = 1.0 / values[0].value
        for i in 0..<values[0].units.count {
            let exp = values[0].units[i].exponent
            if exp == CSSNumericTypeValue.emptySentinel { return nil }
            values[0].units[i].exponent = -exp
        }
        return values

    case .CSSMathSum:
        var values: [CSSNumericSumAddend] = []
        values.reserveCapacity(4)
        var index = 0
        while let item = numeric.mathOperand(index) {
            guard let subvalues = computeSumValue(item) else { return nil }
            for sub in subvalues {
                if let existing = values.firstIndex(where: { $0.units == sub.units }) {
                    values[existing].value += sub.value
                } else {
                    values.append(sub)
                }
            }
            index += 1
        }
        guard !values.isEmpty, var type = unitMapToNumericType(values[0].units) else { return nil }
        for i in 1..<values.count {
            guard let next = unitMapToNumericType(values[i].units),
                let combined = CSSNumericTypeValue.add(type, next)
            else { return nil }
            type = combined
        }
        return values

    case .CSSMathProduct:
        var values = [CSSNumericSumAddend(value: 1.0, units: UnitMap())]
        var index = 0
        while let item = numeric.mathOperand(index) {
            guard let nextValues = computeSumValue(item) else { return nil }
            var temp: [CSSNumericSumAddend] = []
            temp.reserveCapacity(values.count * nextValues.count)
            for lhs in values {
                for rhs in nextValues {
                    guard let merged = multiplyUnitMaps(lhs.units, rhs.units) else { return nil }
                    temp.append(CSSNumericSumAddend(value: lhs.value * rhs.value, units: merged))
                }
            }
            values = temp
            index += 1
        }
        return values

    case .CSSMathMin, .CSSMathMax:
        let isMax = numeric.styleValueType() == .CSSMathMax
        guard let first = numeric.mathOperand(0), var best = computeSumValue(first), best.count == 1 else { return nil }
        var index = 1
        while let item = numeric.mathOperand(index) {
            guard let current = computeSumValue(item),
                current.count == 1, current[0].units == best[0].units
            else { return nil }
            if isMax ? (current[0].value > best[0].value) : (current[0].value < best[0].value) {
                best = current
            }
            index += 1
        }
        return best

    case .CSSMathClamp:
        guard let lNode = numeric.mathOperand(0),
            let vNode = numeric.mathOperand(1),
            let uNode = numeric.mathOperand(2),
            let lower = computeSumValue(lNode), lower.count == 1,
            var value = computeSumValue(vNode), value.count == 1, value[0].units == lower[0].units,
            let upper = computeSumValue(uNode), upper.count == 1, upper[0].units == lower[0].units
        else { return nil }
        let clampedUpper = upper[0].value < value[0].value ? upper[0].value : value[0].value
        value[0].value = lower[0].value < clampedUpper ? clampedUpper : lower[0].value
        return value

    default:
        return nil
    }
}

private func extractFlatSumUnitAddends(_ numeric: WebCore.CSSNumericValue) -> CSSNumericSumUnitsResult? {
    var addends: [(value: Double, unit: WebCore.CSSUnitType)] = []
    addends.reserveCapacity(4)
    var index = 0
    while let item = numeric.mathOperand(index) {
        if item.styleValueType() != .CSSUnitValue {
            return nil
        }
        let sourceUnit = item.unitType()
        let canonicalUnit: WebCore.CSSUnitType
        let converted: Double
        if sourceUnit == .Number {
            canonicalUnit = .Number
            converted = item.unitValue()
        } else {
            let resolved = WebCore.canonicalUnitTypeForUnitType(sourceUnit)
            canonicalUnit = resolved == .Unknown ? sourceUnit : resolved
            let scale = canonicalScaleFactor(for: sourceUnit) / canonicalScaleFactor(for: canonicalUnit)
            converted = item.unitValue() * scale
        }
        var found = false
        for i in 0..<addends.count where addends[i].unit == canonicalUnit {
            addends[i].value += converted
            found = true
            break
        }
        if !found {
            addends.append((converted, canonicalUnit))
        }
        index += 1
    }
    guard !addends.isEmpty else {
        return .noSumValue
    }
    guard
        var type = addends[0].unit == .Number
            ? CSSNumericTypeValue()
            : CSSNumericTypeValue.create(unit: addends[0].unit, exponent: 1)
    else {
        return .noSumValue
    }
    for i in 1..<addends.count {
        guard
            let next = addends[i].unit == .Number
                ? CSSNumericTypeValue()
                : CSSNumericTypeValue.create(unit: addends[i].unit, exponent: 1),
            let combined = CSSNumericTypeValue.add(type, next)
        else {
            return .noSumValue
        }
        type = combined
    }
    return .ok(addends)
}

func extractSumUnitAddends(_ numeric: WebCore.CSSNumericValue) -> CSSNumericSumUnitsResult {
    switch numeric.styleValueType() {
    case .CSSUnitValue:
        let sourceUnit = numeric.unitType()
        if sourceUnit == .Number {
            return .ok([(numeric.unitValue(), .Number)])
        }
        var canonicalUnit = WebCore.canonicalUnitTypeForUnitType(sourceUnit)
        if canonicalUnit == .Unknown { canonicalUnit = sourceUnit }
        let scale = canonicalScaleFactor(for: sourceUnit) / canonicalScaleFactor(for: canonicalUnit)
        return .ok([(numeric.unitValue() * scale, canonicalUnit)])
    case .CSSMathSum:
        if let fast = extractFlatSumUnitAddends(numeric) {
            return fast
        }
    default:
        break
    }
    guard let sumValue = computeSumValue(numeric) else {
        return .noSumValue
    }
    var addends: [(value: Double, unit: WebCore.CSSUnitType)] = []
    addends.reserveCapacity(sumValue.count)
    for addend in sumValue {
        if addend.units.count > 1 {
            return .nonUnitAddend
        }
        if addend.units.count == 1 && addend.units[0].exponent != 1 {
            return .nonUnitAddend
        }
        addends.append((addend.value, addend.units.isEmpty ? .Number : addend.units[0].unit))
    }
    return .ok(addends)
}
