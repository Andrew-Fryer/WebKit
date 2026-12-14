// Copyright (C) 2016-2026 Apple Inc. All rights reserved.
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
// THIS SOFTWARE IS PROVIDED BY APPLE INC. ``AS IS'' AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE INC. OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
// EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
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

// MARK: - Deprecated CSSOM Constants

private enum DeprecatedCSSOMValueTypeConstants {
    static let cssInherit: UInt16 = 0
    static let cssPrimitiveValue: UInt16 = 1
    // These values are exposed in the DOM, but constants for them are not.
    static let cssInitial: UInt16 = 4
    static let cssUnset: UInt16 = 5
    static let cssRevert: UInt16 = 6
}

private enum DeprecatedCSSOMUnitTypeConstants {
    static let cssUnknown: UInt16 = 0
    static let cssNumber: UInt16 = 1
    static let cssPercentage: UInt16 = 2
    static let cssEms: UInt16 = 3
    static let cssExs: UInt16 = 4
    static let cssPx: UInt16 = 5
    static let cssCm: UInt16 = 6
    static let cssMm: UInt16 = 7
    static let cssIn: UInt16 = 8
    static let cssPt: UInt16 = 9
    static let cssPc: UInt16 = 10
    static let cssDeg: UInt16 = 11
    static let cssRad: UInt16 = 12
    static let cssGrad: UInt16 = 13
    static let cssMs: UInt16 = 14
    static let cssS: UInt16 = 15
    static let cssHz: UInt16 = 16
    static let cssKhz: UInt16 = 17
    static let cssDimension: UInt16 = 18
    static let cssString: UInt16 = 19
    static let cssURI: UInt16 = 20
    static let cssIdent: UInt16 = 21
    static let cssCounter: UInt16 = 23
    static let cssRect: UInt16 = 24
    static let cssRGBColor: UInt16 = 25
}

private func deprecatedCSSOMUnitType(for unitType: WebCore.CSSUnitType) -> UInt16 {
    switch unitType {
    case .Cm:
        return DeprecatedCSSOMUnitTypeConstants.cssCm
    case .Deg:
        return DeprecatedCSSOMUnitTypeConstants.cssDeg
    case .Em:
        return DeprecatedCSSOMUnitTypeConstants.cssEms
    case .Ex:
        return DeprecatedCSSOMUnitTypeConstants.cssExs
    case .Grad:
        return DeprecatedCSSOMUnitTypeConstants.cssGrad
    case .Hz:
        return DeprecatedCSSOMUnitTypeConstants.cssHz
    case .Integer:
        return DeprecatedCSSOMUnitTypeConstants.cssNumber
    case .In:
        return DeprecatedCSSOMUnitTypeConstants.cssIn
    case .Khz:
        return DeprecatedCSSOMUnitTypeConstants.cssKhz
    case .Mm:
        return DeprecatedCSSOMUnitTypeConstants.cssMm
    case .Ms:
        return DeprecatedCSSOMUnitTypeConstants.cssMs
    case .Number:
        return DeprecatedCSSOMUnitTypeConstants.cssNumber
    case .Pc:
        return DeprecatedCSSOMUnitTypeConstants.cssPc
    case .Percentage:
        return DeprecatedCSSOMUnitTypeConstants.cssPercentage
    case .Pt:
        return DeprecatedCSSOMUnitTypeConstants.cssPt
    case .Px:
        return DeprecatedCSSOMUnitTypeConstants.cssPx
    case .Rad:
        return DeprecatedCSSOMUnitTypeConstants.cssRad
    case .S:
        return DeprecatedCSSOMUnitTypeConstants.cssS
    default:
        // All other, including newer types, should return UNKNOWN.
        return DeprecatedCSSOMUnitTypeConstants.cssUnknown
    }
}

private func cssUnitType(forDeprecatedUnitType unitType: UInt16) -> WebCore.CSSUnitType? {
    switch unitType {
    case DeprecatedCSSOMUnitTypeConstants.cssCm:
        return .Cm
    case DeprecatedCSSOMUnitTypeConstants.cssDeg:
        return .Deg
    case DeprecatedCSSOMUnitTypeConstants.cssEms:
        return .Em
    case DeprecatedCSSOMUnitTypeConstants.cssExs:
        return .Ex
    case DeprecatedCSSOMUnitTypeConstants.cssGrad:
        return .Grad
    case DeprecatedCSSOMUnitTypeConstants.cssHz:
        return .Hz
    case DeprecatedCSSOMUnitTypeConstants.cssIn:
        return .In
    case DeprecatedCSSOMUnitTypeConstants.cssKhz:
        return .Khz
    case DeprecatedCSSOMUnitTypeConstants.cssMm:
        return .Mm
    case DeprecatedCSSOMUnitTypeConstants.cssMs:
        return .Ms
    case DeprecatedCSSOMUnitTypeConstants.cssNumber:
        return .Number
    case DeprecatedCSSOMUnitTypeConstants.cssPc:
        return .Pc
    case DeprecatedCSSOMUnitTypeConstants.cssPercentage:
        return .Percentage
    case DeprecatedCSSOMUnitTypeConstants.cssPt:
        return .Pt
    case DeprecatedCSSOMUnitTypeConstants.cssPx:
        return .Px
    case DeprecatedCSSOMUnitTypeConstants.cssRad:
        return .Rad
    case DeprecatedCSSOMUnitTypeConstants.cssS:
        return .S
    default:
        return nil
    }
}

// MARK: - DeprecatedCSSOMPrimitiveValue Logic

/// Implements `DeprecatedCSSOMPrimitiveValue::cssValueType()`.
@_expose(Cxx)
func deprecatedCSSOMPrimitiveCSSValueType(_ keywordID: WebCore.CSSValueID, _ isKeyword: Bool) -> UInt16 {
    if isKeyword {
        switch keywordID {
        case .Inherit:
            return DeprecatedCSSOMValueTypeConstants.cssInherit
        case .Initial:
            return DeprecatedCSSOMValueTypeConstants.cssInitial
        case .Unset:
            return DeprecatedCSSOMValueTypeConstants.cssUnset
        case .Revert:
            return DeprecatedCSSOMValueTypeConstants.cssRevert
        default:
            break
        }
    }
    return DeprecatedCSSOMValueTypeConstants.cssPrimitiveValue
}

/// Implements `DeprecatedCSSOMPrimitiveValue::primitiveType()` for `DeprecatedCSSOMPrimitiveValueData::value`.
@_expose(Cxx)
func deprecatedCSSOMPrimitiveType(_ variantIndex: UInt8, _ unitType: WebCore.CSSUnitType) -> UInt16 {
    switch variantIndex {
    case 0: // TypeErasedValue
        return DeprecatedCSSOMUnitTypeConstants.cssUnknown
    case 1, 2: // NumericRaw, NumericCalc
        return deprecatedCSSOMUnitType(for: unitType)
    case 3, 4: // CustomIdent, Keyword
        return DeprecatedCSSOMUnitTypeConstants.cssIdent
    case 5, 6: // String, FontFamilyName
        return DeprecatedCSSOMUnitTypeConstants.cssString
    case 7: // URL
        return DeprecatedCSSOMUnitTypeConstants.cssURI
    case 8: // Color
        return DeprecatedCSSOMUnitTypeConstants.cssRGBColor
    case 9, 10: // ContentCounterFunction, ContentCountersFunction
        return DeprecatedCSSOMUnitTypeConstants.cssCounter
    case 11: // ClipRect
        return DeprecatedCSSOMUnitTypeConstants.cssRect
    default:
        assertionFailure("Unexpected DeprecatedCSSOMPrimitiveValueData variant index")
        return DeprecatedCSSOMUnitTypeConstants.cssUnknown
    }
}

/// Implements `DeprecatedCSSOMPrimitiveValue::getFloatValue(unsigned short unitType)` unit validation and conversion.
@_expose(Cxx)
func deprecatedCSSOMPrimitiveConvertFloatValue(
    _ doubleValue: Double,
    _ selfUnitType: WebCore.CSSUnitType,
    _ hasSelfUnit: Bool,
    _ requestedDeprecatedUnitType: UInt16
) -> Double? {
    if requestedDeprecatedUnitType == DeprecatedCSSOMUnitTypeConstants.cssDimension {
        return doubleValue
    }

    guard var targetUnitType = cssUnitType(forDeprecatedUnitType: requestedDeprecatedUnitType) else {
        return nil
    }

    guard hasSelfUnit else {
        return nil
    }
    var sourceUnitType = selfUnitType

    if targetUnitType == sourceUnitType {
        return doubleValue
    }

    let sourceCategory = WebCore.unitCategory(sourceUnitType)
    assert(sourceCategory != .Other)
    let targetCategory = WebCore.unitCategory(targetUnitType)
    assert(targetCategory != .Other)

    // Cannot convert between unrelated unit categories if one of them is not CSSUnitCategory::Number.
    if sourceCategory != targetCategory && sourceCategory != .Number && targetCategory != .Number {
        return nil
    }

    if targetCategory == .Number {
        // Cannot convert between numbers and percent.
        if sourceCategory == .Percent {
            return nil
        }
        // We interpret conversion to CSSUnitType::Number as conversion to a canonical unit in this value's category.
        targetUnitType = WebCore.canonicalUnitTypeForCategory(sourceCategory)
        if targetUnitType == .Unknown {
            return nil
        }
    }

    if sourceUnitType == .Number || sourceUnitType == .Integer {
        // Cannot convert between numbers and percent.
        if targetCategory == .Percent {
            return nil
        }
        // We interpret conversion from CSSUnitType::Number in the same way as CSSParser::validUnit() while using non-strict mode.
        sourceUnitType = WebCore.canonicalUnitTypeForCategory(targetCategory)
        if sourceUnitType == .Unknown {
            return nil
        }
    }

    var convertedValue = doubleValue

    // If we don't need to scale it, don't worry about if we can scale it.
    if sourceUnitType == targetUnitType {
        return convertedValue
    }

    // First convert the value from the source unit type to the canonical type.
    guard let sourceFactor = cssUnitsConversionToCanonicalUnitsScaleFactor(sourceUnitType) else {
        return nil
    }
    convertedValue *= sourceFactor

    // Now convert from canonical type to the target unitType.
    guard let targetFactor = cssUnitsConversionToCanonicalUnitsScaleFactor(targetUnitType) else {
        return nil
    }
    convertedValue /= targetFactor

    return convertedValue
}
