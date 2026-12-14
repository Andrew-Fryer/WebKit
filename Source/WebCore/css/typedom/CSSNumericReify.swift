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

internal import WebCore_Private.Core.CSSCalcSwiftTypes
internal import WebCore_Private.Core.CSSNumericValue
internal import WebCore_Private.Core.CSSParserToken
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

// MARK: - Math Tree Reification

@inline(always)
private func calcMathStyleValueType(_ kind: CalcKind) -> WebCore.CSSStyleValueType? {
    switch kind {
    case .Sum: return .CSSMathSum
    case .Product: return .CSSMathProduct
    case .Min: return .CSSMathMin
    case .Max: return .CSSMathMax
    case .Negate: return .CSSMathNegate
    case .Invert: return .CSSMathInvert
    default: return nil
    }
}

private func reifyCalcNode(
    _ nodes: Span<WebCore.CSSCalcNodeRecord>,
    at index: Int,
    error: inout WebCore.CSSTypedOMResult?
) -> WebCore.CSSNumericValue? {
    // https://drafts.css-houdini.org/css-typed-om/#reify-a-math-expression
    let record = nodes[index]
    guard let kind = CalcKind(rawValue: record.kind) else {
        return nil
    }
    switch kind {
    case .Number, .Percentage, .CanonicalDimension, .NonCanonicalDimension:
        let rawUnit: UInt8 =
            kind == .Percentage
            ? WebCore.CSSUnitType.Percentage.rawValue
            : UInt8(truncatingIfNeeded: record.unit)
        let unit = WebCore.CSSUnitType(rawValue: rawUnit) ?? .Unknown
        return WebCore.CSSUnitValue.create(record.value, unit).get()

    case .Sum, .Product, .Min, .Max, .Negate, .Invert:
        let childCount = Int(record.childCount)
        guard childCount > 0, let mathType = calcMathStyleValueType(kind) else {
            return nil
        }
        var operands = WebCore.CSSTypedOMNumericList()
        operands.items.reserveCapacity(childCount)
        var childIndex = index + 1
        for _ in 0..<childCount {
            guard let childValue = reifyCalcNode(nodes, at: childIndex, error: &error) else {
                return nil
            }
            operands.append(childValue)
            childIndex += Int(nodes[childIndex].subtreeSize)
        }
        let result = WebCore.cssTypedOMCreateMath(mathType, operands)
        if result.hasException {
            error = result
            return nil
        }
        return result.numeric.get()

    case .Clamp:
        // A `none` bound cannot be reified; check min, value, then max to preserve first-exception ordering.
        guard (record.flags & CalcNodeFlags.minIsNone) == 0 else {
            return nil
        }
        let minIndex = index + 1
        guard let minValue = reifyCalcNode(nodes, at: minIndex, error: &error) else {
            return nil
        }
        let valueIndex = minIndex + Int(nodes[minIndex].subtreeSize)
        guard let midValue = reifyCalcNode(nodes, at: valueIndex, error: &error) else {
            return nil
        }
        guard (record.flags & CalcNodeFlags.maxIsNone) == 0 else {
            return nil
        }
        let maxIndex = valueIndex + Int(nodes[valueIndex].subtreeSize)
        guard let maxValue = reifyCalcNode(nodes, at: maxIndex, error: &error) else {
            return nil
        }
        var operands = WebCore.CSSTypedOMNumericList()
        operands.items.reserveCapacity(3)
        operands.append(minValue)
        operands.append(midValue)
        operands.append(maxValue)
        let result = WebCore.cssTypedOMCreateMath(.CSSMathClamp, operands)
        if result.hasException {
            error = result
            return nil
        }
        return result.numeric.get()

    default:
        return nil
    }
}

/// Reifies `nodes` from a C++ `CSSCalc::Tree` into a `CSSNumericValue` or exception.
@_expose(Cxx)
func cssTypedOMReifyCalcTree(_ nodes: WebCore.CSSCalcNodeSpan) -> WebCore.CSSTypedOMResult {
    // Safety: `nodes` is a contiguous view into the C++ caller's `CSSCalc::TreeStorage::nodes` buffer, which outlives this call.
    let span = unsafe Span(_unsafeCxxSpan: nodes)
    guard span.count > 0 else {
        return failTypedOMResult(.UnknownError)
    }
    var error: WebCore.CSSTypedOMResult?
    if let numeric = reifyCalcNode(span, at: 0, error: &error) {
        return okTypedOMResult(numeric)
    }
    return error ?? failTypedOMResult(.UnknownError)
}

// MARK: - Primitive Reification

@_expose(Cxx)
func cssTypedOMUnitReifyValue(
    _ value: Double,
    _ unit: WebCore.CSSUnitType,
    _ isValid: Bool
)
    -> WebCore.CSSTypedOMResult
{
    guard isValid else {
        return failTypedOMResult(.TypeError)
    }
    let resolvedUnit: WebCore.CSSUnitType = unit == .Integer ? .Number : unit
    return okTypedOMResult(WebCore.CSSUnitValue.create(value, resolvedUnit).get())
}

// MARK: - CSSNumericValue.parse Token Dispatch

private func parseSyntaxError() -> WebCore.CSSTypedOMResult {
    failTypedOMResult(.SyntaxError, "Failed to parse CSS text")
}

/// Dispatches the single component value token for `CSSNumericValue::parse`.
///
/// Returns an empty non-error result when the token is a supported math function (`calc`, `min`, `max`, `clamp`) so
/// C++ runs `CSSCalc::parseAndSimplify`.
@_expose(Cxx)
func cssTypedOMNumericParseToken(
    _ tokenType: UInt8,
    _ numericValue: Double,
    _ unitType: WebCore.CSSUnitType,
    _ functionID: UInt16
) -> WebCore.CSSTypedOMResult {
    // https://drafts.css-houdini.org/css-typed-om/#dom-cssnumericvalue-parse
    switch tokenType {
    case UInt8(WebCore.DimensionToken.rawValue):
        guard isValidCSSNumericUnit(unitType) else {
            return parseSyntaxError()
        }
        return okTypedOMResult(WebCore.CSSUnitValue.create(numericValue, unitType).get())

    case UInt8(WebCore.NumberToken.rawValue), UInt8(WebCore.PercentageToken.rawValue):
        return okTypedOMResult(WebCore.CSSUnitValue.create(numericValue, unitType).get())

    case UInt8(WebCore.FunctionToken.rawValue):
        if let id = WebCore.CSSValueID(rawValue: functionID),
            id == .Calc || id == .Min || id == .Max || id == .Clamp
        {
            return WebCore.CSSTypedOMResult()
        }
        return parseSyntaxError()

    default:
        return parseSyntaxError()
    }
}
