// Copyright (C) 2021-2026 Apple Inc. All rights reserved.
// Copyright (C) 2024-2026 Samuel Weinig <sam@webkit.org>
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
// THIS SOFTWARE IS PROVIDED BY APPLE INC. ``AS IS'' AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE INC. OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
// EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
// PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
// OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

internal import WebCore_Private.Core.CSSUnits
internal import WebCore_Private.Core.CSSValuesSwiftTypes
internal import wtf.Core.Stopwatch

// Without these, no operator in this file type-checks: WebCore's C++ operators name types these modules define.
#if canImport(JavaScriptCore_Private) // Not a module outside Apple platforms, where the headers are textual.
internal import JavaScriptCore_Private.Cxx.DOMJITCallDOMGetterSnippet
internal import JavaScriptCore_Private.Cxx.Snippet
internal import JavaScriptCore_Private.Cxx.WasmCalleeGroup
internal import JavaScriptCore_Private.Cxx.WasmInstanceAnchor
internal import JavaScriptCore_Private.Cxx.WasmModule
internal import JavaScriptCore_Private.Cxx.WasmModuleDebugInfo
#endif

// MARK: - CSSKeywordColor

@inline(always)
private func isVGAPaletteColor(_ id: WebCore.CSSValueID) -> Bool {
    // https://drafts.csswg.org/css-color-4/#named-colors
    // "16 of CSS’s named colors come from the VGA palette originally, and were then adopted into HTML"
    id.rawValue >= WebCore.CSSValueID.Aqua.rawValue
        && id.rawValue <= WebCore.CSSValueID.Grey.rawValue
}

@inline(always)
private func isNonVGANamedColor(_ id: WebCore.CSSValueID) -> Bool {
    // https://drafts.csswg.org/css-color-4/#named-colors
    id.rawValue >= WebCore.CSSValueID.Aliceblue.rawValue
        && id.rawValue <= WebCore.CSSValueID.Yellowgreen.rawValue
}

extension WebCore.CSS {
    /// True for the named colors, `alpha`, and `transparent` (CSS Color 4 `<absolute-color-base>` keywords).
    @cxx
    @implementation
    public static func isAbsoluteColorKeyword(_ id: WebCore.CSSValueID) -> Bool {
        // https://drafts.csswg.org/css-color-4/#typedef-absolute-color
        isVGAPaletteColor(id)
            || isNonVGANamedColor(id)
            || id == .Alpha
            || id == .Transparent
    }

    /// True for `currentcolor`.
    @cxx
    @implementation
    public static func isCurrentColorKeyword(_ id: WebCore.CSSValueID) -> Bool {
        id == .Currentcolor
    }

    /// True for CSS Color 4 system colors, WebKit's internal system colors, and the deprecated system colors.
    @cxx
    @implementation
    public static func isSystemColorKeyword(_ id: WebCore.CSSValueID) -> Bool {
        // https://drafts.csswg.org/css-color-4/#css-system-colors
        (id.rawValue >= WebCore.CSSValueID.Canvas.rawValue
            && id.rawValue <= WebCore.CSSValueID.InternalDocumentTextColor.rawValue)
            || isDeprecatedSystemColorKeyword(id)
    }

    /// True for CSS Color 4 deprecated system colors, and `text` when the SDK still allows it as a color.
    @cxx
    @implementation
    public static func isDeprecatedSystemColorKeyword(_ id: WebCore.CSSValueID) -> Bool {
        if id == .Text {
            return WebCore.cssValuesAllowLegacyTextColorKeyword()
        }

        // https://drafts.csswg.org/css-color-4/#deprecated-system-colors
        let isDeprecatedRange =
            id.rawValue >= WebCore.CSSValueID.Activeborder.rawValue
            && id.rawValue <= WebCore.CSSValueID.Windowtext.rawValue
        return isDeprecatedRange || id == .Menu
    }

    @cxx
    @implementation
    static func isColorKeyword(_ id: WebCore.CSSValueID) -> Bool {
        isAbsoluteColorKeyword(id) || isCurrentColorKeyword(id) || isSystemColorKeyword(id)
    }
}

private enum CSSColorTypeBit {
    static let absolute: UInt8 = 1 << 0
    static let current: UInt8 = 1 << 1
    static let system: UInt8 = 1 << 2
}

/// Checks whether `id` matches any color category in `allowedColorTypeBits` (`CSS::ColorType`).
@_expose(Cxx)
func cssKeywordColorMatchesAllowedTypes(_ id: WebCore.CSSValueID, _ allowedColorTypeBits: UInt8) -> Bool {
    ((allowedColorTypeBits & CSSColorTypeBit.absolute) != 0 && WebCore.CSS.isAbsoluteColorKeyword(id))
        || ((allowedColorTypeBits & CSSColorTypeBit.current) != 0 && WebCore.CSS.isCurrentColorKeyword(id))
        || ((allowedColorTypeBits & CSSColorTypeBit.system) != 0 && WebCore.CSS.isSystemColorKeyword(id))
}

// MARK: - Primitive Numeric Computed Style Dependencies

private enum CSSLengthUnitDependencyBit {
    static let fontSize: UInt8 = 1 << 0
    static let lineHeight: UInt8 = 1 << 1
    static let rootFontSize: UInt8 = 1 << 2
    static let rootLineHeight: UInt8 = 1 << 3
    static let containerDimensions: UInt8 = 1 << 4
    static let viewportDimensions: UInt8 = 1 << 5
}

/// Returns the computed-style dependency bitmask for `unit`.
@_expose(Cxx)
func cssLengthUnitDependencyBits(_ unit: WebCore.CSSUnitType) -> UInt8 {
    switch unit {
    case .Rcap, .Rch, .Rex, .Ric, .Rem:
        return CSSLengthUnitDependencyBit.rootFontSize
    case .Rlh:
        return CSSLengthUnitDependencyBit.rootFontSize | CSSLengthUnitDependencyBit.rootLineHeight
    case .Em, .QuirkyEm, .Ex, .Cap, .Ch, .Ic:
        return CSSLengthUnitDependencyBit.fontSize
    case .Lh:
        return CSSLengthUnitDependencyBit.fontSize | CSSLengthUnitDependencyBit.lineHeight
    case .Cqw, .Cqh, .Cqi, .Cqb, .Cqmin, .Cqmax:
        return CSSLengthUnitDependencyBit.containerDimensions
    case .Vw, .Vh, .Vmin, .Vmax, .Vb, .Vi,
        .Svw, .Svh, .Svmin, .Svmax, .Svb, .Svi,
        .Lvw, .Lvh, .Lvmin, .Lvmax, .Lvb, .Lvi,
        .Dvw, .Dvh, .Dvmin, .Dvmax, .Dvb, .Dvi:
        return CSSLengthUnitDependencyBit.viewportDimensions
    case .Px, .Cm, .Mm, .In, .Pt, .Pc, .Q:
        return 0
    default:
        return 0
    }
}

// MARK: - Unevaluated Calc

@inline(always)
private func clampToFiniteRange(_ value: Double, min minValue: Double, max maxValue: Double) -> Double {
    let lower = max(minValue, -Double.greatestFiniteMagnitude)
    let upper = min(maxValue, Double.greatestFiniteMagnitude)
    if value >= upper {
        return upper
    }
    if value <= lower {
        return lower
    }
    return value
}

/// Clamps a top-level evaluated CSS calculation to its permitted category and range.
@_expose(Cxx)
func cssUnevaluatedCalcClampToPermittedRange(
    _ category: WebCore.CSS.Category,
    _ minValue: Double,
    _ maxValue: Double,
    _ value: Double
) -> Double {
    // If a top-level calculation would produce a value whose numeric part is NaN,
    // it instead act as though the numeric part is 0.
    var result = value.isNaN ? 0.0 : value

    // Signed zeros do not escape a top-level calculation; they are censored into the
    // "unsigned" (positive) zero. https://drafts.csswg.org/css-values-4/#calc-ieee
    if result == 0.0 {
        result = 0.0
    }

    // If an <angle> must be converted due to exceeding the implementation-defined range of supported values,
    // it must be clamped to the nearest supported multiple of 360deg.
    if category == .Angle && result.isInfinite {
        return 0.0
    }

    if category == .Integer {
        result = (result + 0.5).rounded(.down)
    }

    return clampToFiniteRange(result, min: minValue, max: maxValue)
}

/// Returns the `CSSUnitType` associated with an unevaluated calculation expression.
@_expose(Cxx)
func cssUnevaluatedCalcPrimitiveType(
    _ category: WebCore.CSS.Category,
    _ hasPercentHint: Bool,
    _ rootIsPercentage: Bool
) -> WebCore.CSSUnitType {
    // This returns the CSSUnitType associated with the value returned by evaluate(), or, if CSSUnitType::CalcPercentageWithLength, that a call to createCalculationValue() is needed.
    switch category {
    case .Integer:
        return .Integer
    case .Number:
        return .Number
    case .Percentage:
        return .Percentage
    case .Length:
        return .Px
    case .Angle:
        return .Deg
    case .Time:
        return .S
    case .Frequency:
        return .Hz
    case .Resolution:
        return .Dppx
    case .Flex:
        return .Fr
    case .LengthPercentage:
        if !hasPercentHint {
            return .Px
        }
        return rootIsPercentage ? .Percentage : .CalcPercentageWithLength
    case .AnglePercentage:
        if !hasPercentHint {
            return .Deg
        }
        return rootIsPercentage ? .Percentage : .CalcPercentageWithAngle
    @unknown default:
        assertionFailure()
        return .Number
    }
}
