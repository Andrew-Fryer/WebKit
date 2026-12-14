// Copyright (C) 2019-2026 Apple Inc. All rights reserved.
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

internal import WebCore_Private.Core.CSSCalcSwiftTypes
internal import WebCore_Private.Core.CSSUnitValue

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

// MARK: - Property Range & Calc Wrapping

private func isNonNegativeProperty(_ propertyID: WebCore.CSSPropertyID) -> Bool {
    switch propertyID {
    case .AnimationDuration, .AnimationIterationCount, .BackgroundSize, .BlockSize,
        .BorderBlockEndWidth, .BorderBlockStartWidth, .BorderBottomLeftRadius, .BorderBottomRightRadius,
        .BorderBottomWidth, .BorderImageOutset, .BorderImageSlice, .BorderImageWidth,
        .BorderInlineEndWidth, .BorderInlineStartWidth, .BorderLeftWidth, .BorderRightWidth,
        .BorderTopLeftRadius, .BorderTopRightRadius, .BorderTopWidth, .ColumnGap, .ColumnRuleWidth,
        .ColumnWidth, .FlexBasis, .FlexGrow, .FlexShrink, .FontSize, .FontSizeAdjust, .FontWidth,
        .GridAutoColumns, .GridAutoRows, .GridTemplateColumns, .GridTemplateRows, .InlineSize,
        .LineHeight, .MaxBlockSize, .MaxInlineSize, .MaxHeight, .MaxWidth, .MinBlockSize, .MinInlineSize,
        .OutlineWidth, .Perspective, .R, .RowGap, .Rx, .Ry, .ScrollPaddingBlockEnd,
        .ScrollPaddingBlockStart, .ScrollPaddingBottom, .ScrollPaddingInlineEnd, .ScrollPaddingInlineStart,
        .ScrollPaddingLeft, .ScrollPaddingRight, .ScrollPaddingTop, .StrokeDasharray, .StrokeMiterlimit,
        .StrokeWidth, .TransitionDuration:
        return true
    default:
        return false
    }
}

// FIXME: This function could be mostly generated from CSSProperties.json.
private func isValueOutOfRange(
    _ propertyID: WebCore.CSSPropertyID,
    _ value: Double,
    _ unit: WebCore.CSSUnitType,
    _ isNonNegativeSimpleLength: Bool
) -> Bool {
    if isNonNegativeSimpleLength && value < 0 {
        return true
    }
    let rounded = value.rounded(.toNearestOrAwayFromZero)
    switch propertyID {
    case .Order, .ZIndex:
        return rounded != value
    case .TabSize:
        return value < 0 || (unit == .Number && rounded != value)
    case .Orphans, .Widows, .ColumnCount:
        return rounded != value || value < 1
    case .FontWeight:
        return value < 1 || value > 1000
    default:
        return isNonNegativeProperty(propertyID) && value < 0
    }
}

private func isNonNegativeRange(_ propertyID: WebCore.CSSPropertyID, _ isNonNegativeSimpleLength: Bool) -> Bool {
    if isNonNegativeSimpleLength || isNonNegativeProperty(propertyID) {
        return true
    }
    switch propertyID {
    case .TabSize:
        return true
    // FIXME: Support more fine-grain ranges: `<number [1,1000]>`
    case .FontWeight:
        return true
    // FIXME: Support more fine-grain ranges: `<integer [1,∞]>`
    case .Orphans, .Widows, .ColumnCount:
        return true
    // FIXME: Support more fine-grain ranges: `<integer>`
    case .Order, .ZIndex:
        return false
    default:
        return false
    }
}

// FIXME: This should be looking up the supported calculation categories for the CSSPropertyID
// and picking the one that best matches the unit.
private func calculationCategoryForUnit(_ unit: WebCore.CSSUnitType) -> WebCore.CSS.Category {
    switch WebCore.unitCategory(unit) {
    case .Number: return .Number
    case .Percent: return .Percentage
    case .AbsoluteLength, .FontRelativeLength, .ViewportPercentageLength, .ContainerPercentageLength: return .Length
    case .Angle: return .Angle
    case .Time: return .Time
    case .Frequency: return .Frequency
    case .Resolution: return .Resolution
    case .Flex: return .Flex
    default: return .Number
    }
}

/// Returns 0xFF when in range (no calc() wrap needed); otherwise bits 0..6 hold `CSS::Category` and bit 7 marks
/// `CSS::Nonnegative`.
@_expose(Cxx)
func cssTypedOMUnitCSSValuePlan(
    _ propertyID: WebCore.CSSPropertyID,
    _ value: Double,
    _ unit: WebCore.CSSUnitType,
    _ isNonNegativeSimpleLength: Bool
) -> UInt8 {
    guard isValueOutOfRange(propertyID, value, unit, isNonNegativeSimpleLength) else {
        return 0xFF
    }
    return calculationCategoryForUnit(unit).rawValue | (isNonNegativeRange(propertyID, isNonNegativeSimpleLength) ? 0x80 : 0)
}
