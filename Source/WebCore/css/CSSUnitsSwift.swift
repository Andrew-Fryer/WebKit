// (C) 1999-2003 Lars Knoll (knoll@kde.org)
// Copyright (C) 2004, 2005, 2006, 2007, 2008, 2012, 2013, 2019, 2026 Apple Inc. All rights reserved.
// Copyright (C) 2026 Samuel Weinig <sam@webkit.org>
//
// This library is free software; you can redistribute it and/or
// modify it under the terms of the GNU Library General Public
// License as published by the Free Software Foundation; either
// version 2 of the License, or (at your option) any later version.
//
// This library is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
// Library General Public License for more details.
//
// You should have received a copy of the GNU Library General Public License
// along with this library; see the file COPYING.LIB.  If not, write to
// the Free Software Foundation, Inc., 51 Franklin Street, Fifth Floor,
// Boston, MA 02110-1301, USA.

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

// MARK: - Shared Literal Table Indices

/// Indices into `s_cssValuesLiterals` in `CSSValuesSwiftBridge.cpp`.
enum CSSValuesLiteralID: UInt8 {
    case empty = 0
    case cap = 1
    case ch = 2
    case cm = 3
    case cqb = 4
    case cqh = 5
    case cqi = 6
    case cqmax = 7
    case cqmin = 8
    case cqw = 9
    case deg = 10
    case dpcm = 11
    case dpi = 12
    case dppx = 13
    case dvb = 14
    case dvh = 15
    case dvi = 16
    case dvmax = 17
    case dvmin = 18
    case dvw = 19
    case em = 20
    case ex = 21
    case fr = 22
    case grad = 23
    case hz = 24
    case ic = 25
    case inch = 26
    case khz = 27
    case lh = 28
    case lvb = 29
    case lvh = 30
    case lvi = 31
    case lvmax = 32
    case lvmin = 33
    case lvw = 34
    case mm = 35
    case ms = 36
    case pc = 37
    case percent = 38
    case pt = 39
    case px = 40
    case q = 41
    case rad = 42
    case rcap = 43
    case rch = 44
    case rem = 45
    case rex = 46
    case ric = 47
    case rlh = 48
    case s = 49
    case svb = 50
    case svh = 51
    case svi = 52
    case svmax = 53
    case svmin = 54
    case svw = 55
    case turn = 56
    case vb = 57
    case vh = 58
    case vi = 59
    case vmax = 60
    case vmin = 61
    case vw = 62
    case x = 63
    case uppercaseQ = 64
    case spaceSeparator = 65
    case commaSeparator = 66
    case slashSeparator = 67
    case categoryNumber = 68
    case categoryPercent = 69
    case categoryAbsoluteLength = 70
    case categoryViewportPercentageLength = 71
    case categoryContainerPercentageLength = 72
    case categoryFontRelativeLength = 73
    case categoryAngle = 74
    case categoryTime = 75
    case categoryFrequency = 76
    case categoryResolution = 77
    case categoryFlex = 78
    case categoryOther = 79
    case textStreamUnknown = 80
    case textStreamNumber = 81
    case textStreamInteger = 82
    case textStreamPercentage = 83
    case textStreamCalc = 84
    case textStreamCalcPercentageWithAngle = 85
    case textStreamCalcPercentageWithLength = 86
    case textStreamQuirkyEm = 87
}

// MARK: - Canonical Scale Constants

private enum CSSUnitScaleConstants {
    static let pixelsPerInch = 96.0
    static let pointsPerInch = 72.0
    static let picasPerInch = 6.0
    static let mmPerInch = 25.4
    static let cmPerInch = 2.54
    static let qPerInch = 25.4 * 4.0

    static let pixelsPerCm = pixelsPerInch / cmPerInch
    static let pixelsPerMm = pixelsPerInch / mmPerInch
    static let pixelsPerQ = pixelsPerInch / qPerInch
    static let pixelsPerPt = pixelsPerInch / pointsPerInch
    static let pixelsPerPc = pixelsPerInch / picasPerInch
    static let dppxPerDpi = 1.0 / pixelsPerInch
    static let dppxPerDpcm = cmPerInch / pixelsPerInch
    static let secondsPerMillisecond = 1.0 / 1000.0
    static let hertzPerKilohertz = 1000.0

    static let degreesPerRadian = 180.0 / Double.pi
    static let degreesPerGradient = 360.0 / 400.0
    static let degreesPerTurn = 360.0
}

// MARK: - WebCore Unit Functions

extension WebCore {
    /// Classifies a CSS unit into its CSS Values 4 unit category.
    @cxx
    @implementation
    public static func unitCategory(_ type: WebCore.CSSUnitType) -> WebCore.CSSUnitCategory {
        switch type {
        case .Number, .Integer:
            return .Number
        case .Percentage:
            return .Percent
        // https://drafts.csswg.org/css-values-4/#absolute-lengths
        case .Px, .Cm, .Mm, .In, .Pt, .Pc, .Q:
            return .AbsoluteLength
        // https://drafts.csswg.org/css-values-4/#font-relative-lengths
        case .Em, .Ex, .Cap, .Ch, .Ic, .Lh, .Rcap, .Rch, .Rem, .Rex, .Ric, .Rlh:
            return .FontRelativeLength
        // https://drafts.csswg.org/css-values-4/#viewport-relative-lengths
        case .Vw, .Svw, .Lvw, .Dvw,
            .Vh, .Svh, .Lvh, .Dvh,
            .Vi, .Svi, .Lvi, .Dvi,
            .Vb, .Svb, .Lvb, .Dvb,
            .Vmin, .Lvmin, .Svmin, .Dvmin,
            .Vmax, .Svmax, .Lvmax, .Dvmax:
            return .ViewportPercentageLength
        // https://drafts.csswg.org/css-conditional-5/#container-lengths
        case .Cqw, .Cqh, .Cqi, .Cqb, .Cqmin, .Cqmax:
            return .ContainerPercentageLength
        // https://drafts.csswg.org/css-values-4/#time
        case .Ms, .S:
            return .Time
        // https://drafts.csswg.org/css-values-4/#angles
        case .Deg, .Rad, .Grad, .Turn:
            return .Angle
        // https://drafts.csswg.org/css-values-4/#frequency
        case .Hz, .Khz:
            return .Frequency
        // https://drafts.csswg.org/css-values-4/#resolution
        case .Dppx, .X, .Dpi, .Dpcm:
            return .Resolution
        case .Fr:
            return .Flex
        case .Calc, .CalcPercentageWithAngle, .CalcPercentageWithLength, .QuirkyEm, .Unknown:
            return .Other
        @unknown default:
            assertionFailure()
            return .Other
        }
    }

    /// Canonical base unit for a category (`Px`, `S`, `Deg`, `Hz`, `Dppx`, `Fr`, `Number`, `Percentage`), or `Unknown`.
    @cxx
    @implementation
    public static func canonicalUnitTypeForCategory(_ category: WebCore.CSSUnitCategory) -> WebCore.CSSUnitType {
        switch category {
        case .Number:
            return .Number
        case .AbsoluteLength:
            return .Px
        case .Percent:
            return .Percentage
        case .Time:
            return .S
        case .Angle:
            return .Deg
        case .Frequency:
            return .Hz
        case .Resolution:
            return .Dppx
        case .Flex:
            return .Fr
        case .FontRelativeLength, .ViewportPercentageLength, .ContainerPercentageLength, .Other:
            return .Unknown
        @unknown default:
            assertionFailure()
            return .Unknown
        }
    }

    /// Canonical base unit for the category of `unitType`, or `Unknown`.
    @cxx
    @implementation
    public static func canonicalUnitTypeForUnitType(_ unitType: WebCore.CSSUnitType) -> WebCore.CSSUnitType {
        canonicalUnitTypeForCategory(unitCategory(unitType))
    }

    /// True for font-, viewport-, container-, and calc-dependent units whose conversion needs layout data.
    @cxx
    @implementation
    public static func conversionToCanonicalUnitRequiresConversionData(_ unit: WebCore.CSSUnitType) -> Bool {
        switch unit {
        case .Cm, .Mm, .Q, .In, .Pt, .Pc,
            .Em, .Ex, .Lh, .Cap, .Ch, .Ic,
            .Rcap, .Rch, .Rem, .Rex, .Ric, .Rlh,
            .Vw, .Vh, .Vmin, .Vmax, .Vb, .Vi,
            .Svw, .Svh, .Svmin, .Svmax, .Svb, .Svi,
            .Lvw, .Lvh, .Lvmin, .Lvmax, .Lvb, .Lvi,
            .Dvw, .Dvh, .Dvmin, .Dvmax, .Dvb, .Dvi,
            .Cqw, .Cqh, .Cqi, .Cqb, .Cqmin, .Cqmax:
            return true
        case .Number, .Integer, .Percentage, .Px,
            .Deg, .Rad, .Grad, .Turn,
            .S, .Ms,
            .Hz, .Khz,
            .Dppx, .X, .Dpi, .Dpcm,
            .Fr,
            .Calc, .CalcPercentageWithAngle, .CalcPercentageWithLength, .QuirkyEm, .Unknown:
            return false
        @unknown default:
            return false
        }
    }
}

// MARK: - Exposed Unit Helpers

// FIXME: Move to @cxx @implementation once it writes the engaged flag for 16-byte std::optional returns.
/// Returns the canonical unit scale factor for `unit`, or `nil` if none.
@_expose(Cxx)
func cssUnitsConversionToCanonicalUnitsScaleFactor(
    _ unit: WebCore.CSSUnitType
) -> Double? {
    switch unit {
    case .Px, .Deg, .S, .Hz, .Dppx:
        return 1.0
    case .Ms:
        return CSSUnitScaleConstants.secondsPerMillisecond
    case .Cm:
        return CSSUnitScaleConstants.pixelsPerCm
    case .Dpcm:
        return CSSUnitScaleConstants.dppxPerDpcm
    case .Mm:
        return CSSUnitScaleConstants.pixelsPerMm
    case .Q:
        return CSSUnitScaleConstants.pixelsPerQ
    case .In:
        return CSSUnitScaleConstants.pixelsPerInch
    case .Dpi:
        return CSSUnitScaleConstants.dppxPerDpi
    case .Pt:
        return CSSUnitScaleConstants.pixelsPerPt
    case .Pc:
        return CSSUnitScaleConstants.pixelsPerPc
    case .Rad:
        return CSSUnitScaleConstants.degreesPerRadian
    case .Grad:
        return CSSUnitScaleConstants.degreesPerGradient
    case .Turn:
        return CSSUnitScaleConstants.degreesPerTurn
    case .Khz:
        return CSSUnitScaleConstants.hertzPerKilohertz
    default:
        return nil
    }
}

@inline(always)
func cssUnitTypeStringLiteralID(_ unitType: WebCore.CSSUnitType) -> CSSValuesLiteralID {
    switch unitType {
    case .Cap:
        return .cap
    case .Ch:
        return .ch
    case .Cm:
        return .cm
    case .Cqb:
        return .cqb
    case .Cqh:
        return .cqh
    case .Cqi:
        return .cqi
    case .Cqmax:
        return .cqmax
    case .Cqmin:
        return .cqmin
    case .Cqw:
        return .cqw
    case .Deg:
        return .deg
    case .Dpcm:
        return .dpcm
    case .Dpi:
        return .dpi
    case .Dppx:
        return .dppx
    case .Dvb:
        return .dvb
    case .Dvh:
        return .dvh
    case .Dvi:
        return .dvi
    case .Dvmax:
        return .dvmax
    case .Dvmin:
        return .dvmin
    case .Dvw:
        return .dvw
    case .Em:
        return .em
    case .Ex:
        return .ex
    case .Fr:
        return .fr
    case .Grad:
        return .grad
    case .Hz:
        return .hz
    case .Ic:
        return .ic
    case .In:
        return .inch
    case .Khz:
        return .khz
    case .Lh:
        return .lh
    case .Lvb:
        return .lvb
    case .Lvh:
        return .lvh
    case .Lvi:
        return .lvi
    case .Lvmax:
        return .lvmax
    case .Lvmin:
        return .lvmin
    case .Lvw:
        return .lvw
    case .Mm:
        return .mm
    case .Ms:
        return .ms
    case .Pc:
        return .pc
    case .Percentage:
        return .percent
    case .Pt:
        return .pt
    case .Px:
        return .px
    case .Q:
        return .q
    case .Rad:
        return .rad
    case .Rcap:
        return .rcap
    case .Rch:
        return .rch
    case .Rem:
        return .rem
    case .Rex:
        return .rex
    case .Ric:
        return .ric
    case .Rlh:
        return .rlh
    case .S:
        return .s
    case .Svb:
        return .svb
    case .Svh:
        return .svh
    case .Svi:
        return .svi
    case .Svmax:
        return .svmax
    case .Svmin:
        return .svmin
    case .Svw:
        return .svw
    case .Turn:
        return .turn
    case .Vb:
        return .vb
    case .Vh:
        return .vh
    case .Vi:
        return .vi
    case .Vmax:
        return .vmax
    case .Vmin:
        return .vmin
    case .Vw:
        return .vw
    case .X:
        return .x
    case .Calc, .CalcPercentageWithAngle, .CalcPercentageWithLength, .Integer, .Number, .QuirkyEm, .Unknown:
        return .empty
    @unknown default:
        assertionFailure()
        return .empty
    }
}

/// Returns the literal table index for `unitTypeString(unitType)`.
@_expose(Cxx)
func cssUnitsUnitTypeStringLiteralID(_ unitType: WebCore.CSSUnitType) -> UInt8 {
    cssUnitTypeStringLiteralID(unitType).rawValue
}

/// Returns the literal table index for `TextStream::operator<<(CSSUnitCategory)`.
@_expose(Cxx)
func cssUnitsCategoryTextStreamLiteralID(_ category: WebCore.CSSUnitCategory) -> UInt8 {
    let literalID: CSSValuesLiteralID =
        switch category {
        case .Number:
            .categoryNumber
        case .Percent:
            .categoryPercent
        case .AbsoluteLength:
            .categoryAbsoluteLength
        case .ViewportPercentageLength:
            .categoryViewportPercentageLength
        case .ContainerPercentageLength:
            .categoryContainerPercentageLength
        case .FontRelativeLength:
            .categoryFontRelativeLength
        case .Angle:
            .categoryAngle
        case .Time:
            .categoryTime
        case .Frequency:
            .categoryFrequency
        case .Resolution:
            .categoryResolution
        case .Flex:
            .categoryFlex
        case .Other:
            .categoryOther
        @unknown default:
            .empty
        }
    return literalID.rawValue
}

/// Returns the literal table index for `TextStream::operator<<(CSSUnitType)`.
@_expose(Cxx)
func cssUnitsUnitTypeTextStreamLiteralID(_ unitType: WebCore.CSSUnitType) -> UInt8 {
    switch unitType {
    case .Unknown:
        return CSSValuesLiteralID.textStreamUnknown.rawValue
    case .Number:
        return CSSValuesLiteralID.textStreamNumber.rawValue
    case .Integer:
        return CSSValuesLiteralID.textStreamInteger.rawValue
    case .Percentage:
        return CSSValuesLiteralID.textStreamPercentage.rawValue
    case .Calc:
        return CSSValuesLiteralID.textStreamCalc.rawValue
    case .CalcPercentageWithAngle:
        return CSSValuesLiteralID.textStreamCalcPercentageWithAngle.rawValue
    case .CalcPercentageWithLength:
        return CSSValuesLiteralID.textStreamCalcPercentageWithLength.rawValue
    case .QuirkyEm:
        return CSSValuesLiteralID.textStreamQuirkyEm.rawValue
    default:
        return cssUnitTypeStringLiteralID(unitType).rawValue
    }
}
