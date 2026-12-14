// Copyright (C) 2003-2022, 2026 Apple Inc. All rights reserved.
// Copyright (C) 2026 Sam Weinig. All rights reserved.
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
// BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
// THE POSSIBILITY OF SUCH DAMAGE.

internal import WebCore_Private.Core.CSSValuesSwiftTypes
internal import wtf.Core.Stopwatch

#if canImport(Darwin)
internal import Darwin
#elseif canImport(ucrt)
internal import ucrt
#elseif canImport(Glibc)
internal import Glibc
#elseif hasFeature(Embedded)
internal import SwiftGlibc
#endif

// Without these, no operator in this file type-checks: WebCore's C++ operators name types these modules define.
#if canImport(JavaScriptCore_Private) // Not a module outside Apple platforms, where the headers are textual.
internal import JavaScriptCore_Private.Cxx.DOMJITCallDOMGetterSnippet
internal import JavaScriptCore_Private.Cxx.Snippet
internal import JavaScriptCore_Private.Cxx.WasmCalleeGroup
internal import JavaScriptCore_Private.Cxx.WasmInstanceAnchor
internal import JavaScriptCore_Private.Cxx.WasmModule
internal import JavaScriptCore_Private.Cxx.WasmModuleDebugInfo
#endif

// MARK: - C++ ColorComponents Accessors

extension WebCore.CSSValuesColorComponents {
    @inline(always)
    init(c0: Float, c1: Float, c2: Float, alpha: Float) {
        self.init()
        self.components[0] = c0
        self.components[1] = c1
        self.components[2] = c2
        self.components[3] = alpha
    }

    @inline(always)
    var c0: Float { components[0] }

    @inline(always)
    var c1: Float { components[1] }

    @inline(always)
    var c2: Float { components[2] }

    @inline(always)
    var alpha: Float { components[3] }
}

extension WebCore.CSSValuesColorComponents3 {
    @inline(always)
    init(c0: Float, c1: Float, c2: Float) {
        self.init()
        self.components[0] = c0
        self.components[1] = c1
        self.components[2] = c2
    }

    @inline(always)
    var c0: Float { components[0] }

    @inline(always)
    var c1: Float { components[1] }

    @inline(always)
    var c2: Float { components[2] }
}

// MARK: - Color Space Properties

extension WebCore.ColorSpaceName {
    fileprivate var whitePoint: ColorWhitePoint {
        switch self {
        case .Lab, .LCH, .ProPhotoRGB, .ExtendedProPhotoRGB, .XYZ_D50:
            .d50
        default:
            .d65
        }
    }

    fileprivate var rgbFamily: ColorRGBFamily? {
        switch self {
        case .SRGB, .LinearSRGB, .ExtendedSRGB, .ExtendedLinearSRGB, .HSL, .HWB:
            .srgb
        case .DisplayP3, .LinearDisplayP3, .ExtendedDisplayP3, .ExtendedLinearDisplayP3:
            .displayP3
        case .A98RGB, .ExtendedA98RGB:
            .a98RGB
        case .ProPhotoRGB, .ExtendedProPhotoRGB:
            .proPhotoRGB
        case .Rec2020, .ExtendedRec2020:
            .rec2020
        case .Lab, .LCH, .OKLab, .OKLCH, .XYZ_D50, .XYZ_D65:
            nil
        @unknown default:
            nil
        }
    }

    fileprivate var isBoundedRGB: Bool {
        switch self {
        case .A98RGB, .DisplayP3, .LinearDisplayP3, .LinearSRGB, .ProPhotoRGB, .Rec2020, .SRGB:
            true
        default:
            false
        }
    }

    fileprivate var isLinearRGB: Bool {
        switch self {
        case .LinearSRGB, .ExtendedLinearSRGB, .LinearDisplayP3, .ExtendedLinearDisplayP3:
            true
        default:
            false
        }
    }

    fileprivate func convertsWithoutXYZ(to other: WebCore.ColorSpaceName) -> Bool {
        if self == other {
            return true
        }
        if let family = rgbFamily, family == other.rgbFamily {
            return true
        }
        switch (self, other) {
        case (.Lab, .LCH), (.LCH, .Lab), (.OKLab, .OKLCH), (.OKLCH, .OKLab):
            return true
        default:
            return false
        }
    }
}

private enum ColorWhitePoint {
    case d50
    case d65
}

private enum ColorRGBFamily {
    case srgb
    case displayP3
    case a98RGB
    case proPhotoRGB
    case rec2020

    var whitePoint: ColorWhitePoint {
        self == .proPhotoRGB ? .d50 : .d65
    }

    var linearToXYZ: ColorMatrix3x3 {
        switch self {
        case .srgb:
            ColorMatrices.srgbLinearToXYZ
        case .displayP3:
            ColorMatrices.displayP3LinearToXYZ
        case .a98RGB:
            ColorMatrices.a98RGBLinearToXYZ
        case .proPhotoRGB:
            ColorMatrices.proPhotoRGBLinearToXYZ
        case .rec2020:
            ColorMatrices.rec2020LinearToXYZ
        }
    }

    var xyzToLinear: ColorMatrix3x3 {
        switch self {
        case .srgb:
            ColorMatrices.srgbXYZToLinear
        case .displayP3:
            ColorMatrices.displayP3XYZToLinear
        case .a98RGB:
            ColorMatrices.a98RGBXYZToLinear
        case .proPhotoRGB:
            ColorMatrices.proPhotoRGBXYZToLinear
        case .rec2020:
            ColorMatrices.rec2020XYZToLinear
        }
    }

    fileprivate var transferParameters: TransferParameters {
        switch self {
        case .srgb, .displayP3:
            TransferParameters.srgb
        case .a98RGB:
            TransferParameters.a98RGB
        case .proPhotoRGB:
            TransferParameters.proPhotoRGB
        case .rec2020:
            TransferParameters.rec2020
        }
    }
}

// MARK: - Math & IEEE-754 Helpers

private enum ColorMathConstants {
    static let radiansPerDegreeFloat: Float = Float.pi / 180.0
    static let degreesPerRadianFloat: Float = 180.0 / Float.pi

    // Single rounding from Double matches C++ HSLA<float>::Model::powerlessHueEpsilon / 100.0f (0x3727c5ac).
    static let hslScaledPowerlessHueEpsilon: Float = Float(0.001 / Double(Float(100.0)))
    static let hwbScaledPowerlessHueEpsilon: Float = Float(0.001 / Double(Float(100.0)))
    static let lchPowerlessHueEpsilon: Float = Float(0.0015)
    static let oklchPowerlessHueEpsilon: Float = Float(0.000004)

    static let labEpsilon: Float = Float(216.0 / 24_389.0)
    static let labKappa: Float = Float(24_389.0 / 27.0)

    static let d50WhitePointX: Float = Float(0.3457 / 0.3585)
    static let d50WhitePointY: Float = 1.0
    static let d50WhitePointZ: Float = Float((1.0 - 0.3457 - 0.3585) / 0.3585)
}

private struct TransferParameters {
    let threshold: Float
    let linearThreshold: Float
    let slope: Float
    let scale: Float
    let offset: Float
    let exponent: Float

    static let a98RGB = TransferParameters(
        threshold: 0,
        linearThreshold: 0,
        slope: 1,
        scale: 1,
        offset: 0,
        exponent: Float(563.0 / 256.0)
    )

    static let proPhotoRGB = TransferParameters(
        threshold: Float(16.0 / 512.0),
        linearThreshold: Float(1.0 / 512.0),
        slope: 16,
        scale: 1,
        offset: 0,
        exponent: Float(1.8)
    )

    static let rec2020 = TransferParameters(
        threshold: 0,
        linearThreshold: 0,
        slope: 1,
        scale: 1,
        offset: 0,
        exponent: Float(2.4)
    )

    static let srgb = TransferParameters(
        threshold: Float(0.04045),
        linearThreshold: Float(0.0031308),
        slope: Float(12.92),
        scale: Float(1.055),
        offset: Float(0.055),
        exponent: Float(2.4)
    )

    @inline(always)
    func toGammaEncoded(_ c: Float, clamped: Bool) -> Float {
        let magnitude = abs(c)
        let result: Float
        if magnitude <= linearThreshold {
            result = c * slope
        } else {
            result = Float(signOf: c, magnitudeOf: scale * powf(magnitude, 1.0 / exponent) - offset)
        }
        return clamped ? clampPreservingNaN(result, min: 0.0, max: 1.0) : result
    }

    @inline(always)
    func toLinear(_ c: Float, clamped: Bool) -> Float {
        let magnitude = abs(c)
        let result: Float
        if magnitude <= threshold {
            result = c / slope
        } else {
            result = Float(signOf: c, magnitudeOf: powf((magnitude + offset) / scale, exponent))
        }
        return clamped ? clampPreservingNaN(result, min: 0.0, max: 1.0) : result
    }
}

struct ColorMatrix3x3 {
    let m00: Float
    let m01: Float
    let m02: Float
    let m10: Float
    let m11: Float
    let m12: Float
    let m20: Float
    let m21: Float
    let m22: Float

    init(_ m: WebCore.CSSValuesColorMatrix3x3) {
        self.m00 = m.at(0, 0)
        self.m01 = m.at(0, 1)
        self.m02 = m.at(0, 2)
        self.m10 = m.at(1, 0)
        self.m11 = m.at(1, 1)
        self.m12 = m.at(1, 2)
        self.m20 = m.at(2, 0)
        self.m21 = m.at(2, 1)
        self.m22 = m.at(2, 2)
    }

    init(
        _ m00: Double,
        _ m01: Double,
        _ m02: Double,
        _ m10: Double,
        _ m11: Double,
        _ m12: Double,
        _ m20: Double,
        _ m21: Double,
        _ m22: Double
    ) {
        self.m00 = Float(m00)
        self.m01 = Float(m01)
        self.m02 = Float(m02)
        self.m10 = Float(m10)
        self.m11 = Float(m11)
        self.m12 = Float(m12)
        self.m20 = Float(m20)
        self.m21 = Float(m21)
        self.m22 = Float(m22)
    }

    @inline(always)
    func transform(_ c0: Float, _ c1: Float, _ c2: Float) -> (Float, Float, Float) {
        // Matches ColorMatrix::transformedColorComponents accumulation order starting from 0.0f.
        var r0: Float = 0.0
        r0 += m00 * c0
        r0 += m01 * c1
        r0 += m02 * c2

        var r1: Float = 0.0
        r1 += m10 * c0
        r1 += m11 * c1
        r1 += m12 * c2

        var r2: Float = 0.0
        r2 += m20 * c0
        r2 += m21 * c1
        r2 += m22 * c2

        return (r0, r1, r2)
    }

    @inline(always)
    func transform(_ components: WebCore.CSSValuesColorComponents) -> WebCore.CSSValuesColorComponents {
        let (r0, r1, r2) = transform(components.c0, components.c1, components.c2)
        return WebCore.CSSValuesColorComponents(c0: r0, c1: r1, c2: r2, alpha: components.alpha)
    }
}

private enum ColorMatrices {
    static let srgbXYZToLinear = ColorMatrix3x3(
        12_831.0 / 3_959.0,
        -329.0 / 214.0,
        -1_974.0 / 3_959.0,
        -851_781.0 / 878_810.0,
        1_648_619.0 / 878_810.0,
        36_519.0 / 878_810.0,
        705.0 / 12_673.0,
        -2_585.0 / 12_673.0,
        705.0 / 667.0
    )

    static let srgbLinearToXYZ = ColorMatrix3x3(
        506_752.0 / 1_228_815.0,
        87_881.0 / 245_763.0,
        12_673.0 / 70_218.0,
        87_098.0 / 409_605.0,
        175_762.0 / 245_763.0,
        12_673.0 / 175_545.0,
        7_918.0 / 409_605.0,
        87_881.0 / 737_289.0,
        1_001_167.0 / 1_053_270.0
    )

    static let a98RGBXYZToLinear = ColorMatrix3x3(
        1_829_569.0 / 896_150.0,
        -506_331.0 / 896_150.0,
        -308_931.0 / 896_150.0,
        -851_781.0 / 878_810.0,
        1_648_619.0 / 878_810.0,
        36_519.0 / 878_810.0,
        16_779.0 / 1_248_040.0,
        -147_721.0 / 1_248_040.0,
        1_266_979.0 / 1_248_040.0
    )

    static let a98RGBLinearToXYZ = ColorMatrix3x3(
        573_536.0 / 994_567.0,
        263_643.0 / 1_420_810.0,
        187_206.0 / 994_567.0,
        591_459.0 / 1_989_134.0,
        6_239_551.0 / 9_945_670.0,
        374_412.0 / 4_972_835.0,
        53_769.0 / 1_989_134.0,
        351_524.0 / 4_972_835.0,
        4_929_758.0 / 4_972_835.0
    )

    static let displayP3XYZToLinear = ColorMatrix3x3(
        446_124.0 / 178_915.0,
        -333_277.0 / 357_830.0,
        -72_051.0 / 178_915.0,
        -14_852.0 / 17_905.0,
        63_121.0 / 35_810.0,
        423.0 / 17_905.0,
        11_844.0 / 330_415.0,
        -50_337.0 / 660_830.0,
        316_169.0 / 330_415.0
    )

    static let displayP3LinearToXYZ = ColorMatrix3x3(
        608_311.0 / 1_250_200.0,
        189_793.0 / 714_400.0,
        198_249.0 / 1_000_160.0,
        35_783.0 / 156_275.0,
        247_089.0 / 357_200.0,
        198_249.0 / 2_500_400.0,
        0.0 / 1.0,
        32_229.0 / 714_400.0,
        5_220_557.0 / 5_000_800.0
    )

    static let proPhotoRGBXYZToLinear = ColorMatrix3x3(
        1.34578688164715830,
        -0.25557208737979464,
        -0.05110186497554526,
        -0.54463070512490190,
        1.50824774284514680,
        0.02052744743642139,
        0.00000000000000000,
        0.00000000000000000,
        1.21196754563894520
    )

    static let proPhotoRGBLinearToXYZ = ColorMatrix3x3(
        0.79776664490064230,
        0.13518129740053308,
        0.03134773412839220,
        0.28807482881940130,
        0.71183523424187300,
        0.00008993693872564,
        0.00000000000000000,
        0.00000000000000000,
        0.82510460251046020
    )

    static let rec2020XYZToLinear = ColorMatrix3x3(
        30_757_411.0 / 17_917_100.0,
        -6_372_589.0 / 17_917_100.0,
        -4_539_589.0 / 17_917_100.0,
        -19_765_991.0 / 29_648_200.0,
        47_925_759.0 / 29_648_200.0,
        467_509.0 / 29_648_200.0,
        792_561.0 / 44_930_125.0,
        -1_921_689.0 / 44_930_125.0,
        42_328_811.0 / 44_930_125.0
    )

    static let rec2020LinearToXYZ = ColorMatrix3x3(
        63_426_534.0 / 99_577_255.0,
        20_160_776.0 / 139_408_157.0,
        47_086_771.0 / 278_816_314.0,
        26_158_966.0 / 99_577_255.0,
        472_592_308.0 / 697_040_785.0,
        8_267_143.0 / 139_408_157.0,
        0.0 / 1.0,
        19_567_812.0 / 697_040_785.0,
        295_819_943.0 / 278_816_314.0
    )

    static let bradfordD65ToD50 = ColorMatrix3x3(
        1.0479297925449969,
        0.022946870601609652,
        -0.05019226628920524,
        0.02962780877005599,
        0.9904344267538799,
        -0.017073799063418826,
        -0.009243040646204504,
        0.015055191490298152,
        0.7518742814281371
    )

    static let bradfordD50ToD65 = ColorMatrix3x3(
        0.955473421488075,
        -0.02309845494876471,
        0.06325924320057072,
        -0.0283697093338637,
        1.0099953980813041,
        0.021041441191917323,
        0.012314014864481998,
        -0.020507649298898964,
        1.330365926242124
    )

    static let linearLMSToXYZD65 = ColorMatrix3x3(
        1.2268798758459243,
        -0.5578149944602171,
        0.2813910456659647,
        -0.0405757452148008,
        1.1122868032803170,
        -0.0717110580655164,
        -0.0763729366746601,
        -0.4214933324022432,
        1.5869240198367816
    )

    static let okLabToNonLinearLMS = ColorMatrix3x3(
        1.0000000000000000,
        0.3963377773761749,
        0.2158037573099136,
        1.0000000000000000,
        -0.1055613458156586,
        -0.0638541728258133,
        1.0000000000000000,
        -0.0894841775298119,
        -1.2914855480194092
    )

    static let xyzD65ToLinearLMS = ColorMatrix3x3(
        0.8190224379967030,
        0.3619062600528904,
        -0.1288737815209879,
        0.0329836539323885,
        0.9292868615863434,
        0.0361446663506424,
        0.0481771893596242,
        0.2642395317527308,
        0.6335478284694309
    )

    static let nonLinearLMSToOKLab = ColorMatrix3x3(
        0.2104542683093140,
        0.7936177747023054,
        -0.0040720430116193,
        1.9779985324311684,
        -2.4285922420485799,
        0.4505937096174110,
        0.0259040424655478,
        0.7827717124575296,
        -0.8086757549230774
    )
}

// C++ std::min(a, b) semantics: (b < a) ? b : a.
@inline(always)
private func cppMin(_ a: Float, _ b: Float) -> Float {
    b < a ? b : a
}

// C++ std::max(a, b) semantics: (a < b) ? b : a.
@inline(always)
private func cppMax(_ a: Float, _ b: Float) -> Float {
    a < b ? b : a
}

// Returns the last largest equivalent element, matching std::minmax({ a, b, c }).second on signed zeros.
@inline(always)
private func cppMaxLast(_ a: Float, _ b: Float) -> Float {
    b < a ? a : b
}

// C++ std::clamp(value, low, high) semantics, preserving NaN.
@inline(always)
func clampPreservingNaN(_ value: Float, min low: Float, max high: Float) -> Float {
    if value < low {
        return low
    }
    if high < value {
        return high
    }
    return value
}

/// C++ `std::midpoint<float>` semantics.
private func midpointFloat(_ a: Float, _ b: Float) -> Float {
    let low = Float.leastNormalMagnitude * 2.0
    let high = Float.greatestFiniteMagnitude / 2.0
    let absA = abs(a)
    let absB = abs(b)
    if absA <= high && absB <= high {
        return (a + b) / 2.0
    }
    if absA < low {
        return a + b / 2.0
    }
    if absB < low {
        return a / 2.0 + b
    }
    return a / 2.0 + b / 2.0
}

@inline(always)
private func resolveComponent(_ value: Float) -> Float {
    value.isNaN ? 0.0 : value
}

@inline(always)
private func resolveComponents(_ components: WebCore.CSSValuesColorComponents) -> WebCore.CSSValuesColorComponents {
    WebCore.CSSValuesColorComponents(
        c0: resolveComponent(components.c0),
        c1: resolveComponent(components.c1),
        c2: resolveComponent(components.c2),
        alpha: resolveComponent(components.alpha)
    )
}

func normalizeHueFloat(_ hue: Float) -> Float {
    Float(fmod(fmod(Double(hue), 360.0) + 360.0, 360.0))
}

@inline(always)
func clampFloatToByte(_ value: Float) -> UInt8 {
    if value.isNaN || value <= 0.0 {
        return 0
    }
    if value >= 1.0 {
        return 255
    }
    return UInt8((value * 255.0).rounded(.toNearestOrAwayFromZero))
}

// MARK: - ColorConversion.cpp

private func convertToPolarForm(
    _ components: WebCore.CSSValuesColorComponents,
    powerlessHueEpsilon: Float
) -> WebCore.CSSValuesColorComponents {
    // https://drafts.csswg.org/css-color/#lab-to-lch
    let resolved = resolveComponents(components)
    let chroma = hypotf(resolved.c1, resolved.c2)
    if chroma <= powerlessHueEpsilon {
        return WebCore.CSSValuesColorComponents(c0: resolved.c0, c1: 0.0, c2: Float.nan, alpha: resolved.alpha)
    }

    let hue = atan2f(resolved.c2, resolved.c1) * ColorMathConstants.degreesPerRadianFloat
    return WebCore.CSSValuesColorComponents(
        c0: resolved.c0,
        c1: chroma,
        c2: hue >= 0.0 ? hue : hue + 360.0,
        alpha: resolved.alpha
    )
}

private func convertToRectangularForm(_ components: WebCore.CSSValuesColorComponents) -> WebCore.CSSValuesColorComponents {
    // https://drafts.csswg.org/css-color/#lch-to-lab
    let resolved = resolveComponents(components)
    if components.c2.isNaN {
        return WebCore.CSSValuesColorComponents(c0: resolved.c0, c1: 0.0, c2: 0.0, alpha: resolved.alpha)
    }

    let hueAngleRadians = resolved.c2 * ColorMathConstants.radiansPerDegreeFloat
    let a = resolved.c1 * cosf(hueAngleRadians)
    let b = resolved.c1 * sinf(hueAngleRadians)
    return WebCore.CSSValuesColorComponents(c0: resolved.c0, c1: a, c2: b, alpha: resolved.alpha)
}

/// `ColorConversion<HSLA<float>, ExtendedSRGBA<float>>::convert`.
@_expose(Cxx)
func cssColorConvertExtendedSRGBToHSL(_ color: WebCore.CSSValuesColorComponents) -> WebCore.CSSValuesColorComponents {
    // https://drafts.csswg.org/css-color-4/#hsl-to-rgb
    let resolved = resolveComponents(color)
    let red = resolved.c0
    let green = resolved.c1
    let blue = resolved.c2
    let alpha = resolved.alpha

    let minComponent = cppMin(cppMin(red, green), blue)
    let maxComponent = cppMaxLast(cppMaxLast(red, green), blue)
    let d = maxComponent - minComponent

    var hue = Float.nan
    let lightness = midpointFloat(minComponent, maxComponent)
    var saturation: Float

    if d != 0.0 {
        if lightness == 0.0 || lightness == 1.0 {
            saturation = 0.0
        } else {
            saturation = (maxComponent - lightness) / cppMin(lightness, 1.0 - lightness)
        }

        if maxComponent == red {
            hue = ((green - blue) / d) + (green < blue ? 6.0 : 0.0)
        } else if maxComponent == green {
            hue = ((blue - red) / d) + 2.0
        } else {
            hue = ((red - green) / d) + 4.0
        }

        hue *= 60.0

        if saturation < 0.0 {
            hue += 180.0
            saturation = abs(saturation)
        }

        if saturation <= ColorMathConstants.hslScaledPowerlessHueEpsilon {
            hue = Float.nan
        } else if hue >= 360.0 {
            hue -= 360.0
        }
    } else {
        saturation = 0.0
    }

    return WebCore.CSSValuesColorComponents(
        c0: hue,
        c1: saturation * 100.0,
        c2: lightness * 100.0,
        alpha: alpha
    )
}

/// `ColorConversion<ExtendedSRGBA<float>, HSLA<float>>::convert`.
@_expose(Cxx)
func cssColorConvertHSLToExtendedSRGB(_ color: WebCore.CSSValuesColorComponents) -> WebCore.CSSValuesColorComponents {
    // https://drafts.csswg.org/css-color-4/#hsl-to-rgb
    let resolved = resolveComponents(color)
    let scaledHue = resolved.c0 / 30.0
    let scaledSaturation = resolved.c1 * (1.0 / 100.0)
    let scaledLightness = resolved.c2 * (1.0 / 100.0)
    let a = scaledSaturation * cppMin(scaledLightness, 1.0 - scaledLightness)

    func hueToRGB(_ n: Float) -> Float {
        let k = fmodf(n + scaledHue, 12.0)
        return scaledLightness - (a * cppMax(-1.0, cppMin(cppMin(k - 3.0, 9.0 - k), 1.0)))
    }

    return WebCore.CSSValuesColorComponents(
        c0: hueToRGB(0.0),
        c1: hueToRGB(8.0),
        c2: hueToRGB(4.0),
        alpha: resolved.alpha
    )
}

/// `ColorConversion<HWBA<float>, ExtendedSRGBA<float>>::convert`.
@_expose(Cxx)
func cssColorConvertExtendedSRGBToHWB(_ color: WebCore.CSSValuesColorComponents) -> WebCore.CSSValuesColorComponents {
    // https://drafts.csswg.org/css-color-4/#rgb-to-hwb
    let resolved = resolveComponents(color)
    let red = resolved.c0
    let green = resolved.c1
    let blue = resolved.c2
    let alpha = resolved.alpha

    let minComponent = cppMin(cppMin(red, green), blue)
    let maxComponent = cppMaxLast(cppMaxLast(red, green), blue)
    let d = maxComponent - minComponent

    let whiteness = minComponent
    let blackness = 1.0 - maxComponent

    var hue: Float
    if d == 0.0 || Double(whiteness + blackness) >= 1.0 - Double(ColorMathConstants.hwbScaledPowerlessHueEpsilon) {
        hue = Float.nan
    } else {
        // Compute `hue` as done in conversion to HSLA, but don't adjust for negative saturation, in order to respect out-of-gamut colors.
        if maxComponent == red {
            hue = ((green - blue) / d) + (green < blue ? 6.0 : 0.0)
        } else if maxComponent == green {
            hue = ((blue - red) / d) + 2.0
        } else {
            hue = ((red - green) / d) + 4.0
        }

        hue *= 60.0

        if hue >= 360.0 {
            hue -= 360.0
        }
    }

    return WebCore.CSSValuesColorComponents(
        c0: hue,
        c1: whiteness * 100.0,
        c2: blackness * 100.0,
        alpha: alpha
    )
}

/// `ColorConversion<ExtendedSRGBA<float>, HWBA<float>>::convert`.
@_expose(Cxx)
func cssColorConvertHWBToExtendedSRGB(_ color: WebCore.CSSValuesColorComponents) -> WebCore.CSSValuesColorComponents {
    // https://drafts.csswg.org/css-color-4/#hwb-to-rgb
    let resolved = resolveComponents(color)
    let scaledWhiteness = resolved.c1 / 100.0
    let scaledBlackness = resolved.c2 / 100.0

    if scaledWhiteness + scaledBlackness >= 1.0 {
        let grey = scaledWhiteness / (scaledWhiteness + scaledBlackness)
        return WebCore.CSSValuesColorComponents(c0: grey, c1: grey, c2: grey, alpha: resolved.alpha)
    }

    let scaledHue = resolved.c0 / 30.0
    let whitenessBlacknessFactor = 1.0 - scaledWhiteness - scaledBlackness

    func hueToRGB(_ n: Float) -> Float {
        // Perform RGB selection from HSL conversion as if called with [ hue, 100%, 50% ].
        let k = fmodf(n + scaledHue, 12.0)
        let component = 0.5 - (cppMax(-1.0, cppMin(cppMin(k - 3.0, 9.0 - k), 1.0)) / 2.0)

        // Then apply whiteness/blackness to the component.
        return (component * whitenessBlacknessFactor) + scaledWhiteness
    }

    return WebCore.CSSValuesColorComponents(
        c0: hueToRGB(0.0),
        c1: hueToRGB(8.0),
        c2: hueToRGB(4.0),
        alpha: resolved.alpha
    )
}

/// `ColorConversion<XYZA<float, WhitePoint::D50>, Lab<float>>::convert`.
@_expose(Cxx)
func cssColorConvertLabToXYZD50(_ color: WebCore.CSSValuesColorComponents) -> WebCore.CSSValuesColorComponents {
    let resolved = resolveComponents(color)
    let lightness = resolved.c0
    let a = resolved.c1
    let b = resolved.c2

    let lightness116 = lightness / 116.0
    let a500 = a / 500.0
    let b200 = b / 200.0

    let f1 = lightness116 + (16.0 / 116.0)
    let f0 = f1 + a500
    let f2 = f1 - b200

    func computeXAndZ(_ t: Float, _ linear: Float) -> Float {
        let tCubed = t * t * t
        if tCubed > ColorMathConstants.labEpsilon {
            return tCubed
        }
        return linear * (116.0 / ColorMathConstants.labKappa)
    }

    func computeY(_ t: Float) -> Float {
        if t > (ColorMathConstants.labKappa * ColorMathConstants.labEpsilon) {
            let value = Float((Double(t) + 16.0) / 116.0)
            return value * value * value
        }
        return t / ColorMathConstants.labKappa
    }

    let x = ColorMathConstants.d50WhitePointX * computeXAndZ(f0, lightness116 + a500)
    let y = ColorMathConstants.d50WhitePointY * computeY(lightness)
    let z = ColorMathConstants.d50WhitePointZ * computeXAndZ(f2, lightness116 - b200)
    return WebCore.CSSValuesColorComponents(c0: x, c1: y, c2: z, alpha: resolved.alpha)
}

/// `ColorConversion<Lab<float>, XYZA<float, WhitePoint::D50>>::convert`.
@_expose(Cxx)
func cssColorConvertXYZD50ToLab(_ color: WebCore.CSSValuesColorComponents) -> WebCore.CSSValuesColorComponents {
    let resolved = resolveComponents(color)
    let adjustedX = resolved.c0 / ColorMathConstants.d50WhitePointX
    let adjustedY = resolved.c1 / ColorMathConstants.d50WhitePointY
    let adjustedZ = resolved.c2 / ColorMathConstants.d50WhitePointZ

    func fTransform(_ value: Float) -> Float {
        value > ColorMathConstants.labEpsilon
            ? cbrtf(value)
            : (ColorMathConstants.labKappa * value + 16.0) / 116.0
    }

    let f0 = fTransform(adjustedX)
    let f1 = fTransform(adjustedY)
    let f2 = fTransform(adjustedZ)

    let lightness = clampPreservingNaN((116.0 * f1) - 16.0, min: 0.0, max: 100.0)
    let a = 500.0 * (f0 - f1)
    let b = 200.0 * (f1 - f2)
    return WebCore.CSSValuesColorComponents(c0: lightness, c1: a, c2: b, alpha: resolved.alpha)
}

/// `ColorConversion<LCHA<float>, Lab<float>>::convert`.
@_expose(Cxx)
func cssColorConvertLabToLCH(_ color: WebCore.CSSValuesColorComponents) -> WebCore.CSSValuesColorComponents {
    convertToPolarForm(color, powerlessHueEpsilon: ColorMathConstants.lchPowerlessHueEpsilon)
}

/// `ColorConversion<Lab<float>, LCHA<float>>::convert`.
@_expose(Cxx)
func cssColorConvertLCHToLab(_ color: WebCore.CSSValuesColorComponents) -> WebCore.CSSValuesColorComponents {
    convertToRectangularForm(color)
}

/// `ColorConversion<XYZA<float, WhitePoint::D65>, OKLab<float>>::convert`.
@_expose(Cxx)
func cssColorConvertOKLabToXYZD65(_ color: WebCore.CSSValuesColorComponents) -> WebCore.CSSValuesColorComponents {
    let resolved = resolveComponents(color)

    // 1. Transform from Lab-coordinates into non-linear LMS "approximate cone responses".
    let (l, m, s) = ColorMatrices.okLabToNonLinearLMS.transform(resolved.c0, resolved.c1, resolved.c2)

    // 2. Apply linearity.
    let linearL = l * l * l
    let linearM = m * m * m
    let linearS = s * s * s

    // 3. Convert to XYZ.
    let (x, y, z) = ColorMatrices.linearLMSToXYZD65.transform(linearL, linearM, linearS)
    return WebCore.CSSValuesColorComponents(c0: x, c1: y, c2: z, alpha: resolved.alpha)
}

/// `ColorConversion<OKLab<float>, XYZA<float, WhitePoint::D65>>::convert`.
@_expose(Cxx)
func cssColorConvertXYZD65ToOKLab(_ color: WebCore.CSSValuesColorComponents) -> WebCore.CSSValuesColorComponents {
    let resolved = resolveComponents(color)

    // 1. Convert XYZ into LMS "approximate cone responses".
    let (l, m, s) = ColorMatrices.xyzD65ToLinearLMS.transform(resolved.c0, resolved.c1, resolved.c2)

    // 2. Apply non-linearity.
    let nonLinearL = cbrtf(l)
    let nonLinearM = cbrtf(m)
    let nonLinearS = cbrtf(s)

    // 3. Transform into Lab-coordinates.
    let (rawLightness, a, b) = ColorMatrices.nonLinearLMSToOKLab.transform(nonLinearL, nonLinearM, nonLinearS)
    let lightness = clampPreservingNaN(rawLightness, min: 0.0, max: 1.0)
    return WebCore.CSSValuesColorComponents(c0: lightness, c1: a, c2: b, alpha: resolved.alpha)
}

/// `ColorConversion<OKLCHA<float>, OKLab<float>>::convert`.
@_expose(Cxx)
func cssColorConvertOKLabToOKLCH(_ color: WebCore.CSSValuesColorComponents) -> WebCore.CSSValuesColorComponents {
    convertToPolarForm(color, powerlessHueEpsilon: ColorMathConstants.oklchPowerlessHueEpsilon)
}

/// `ColorConversion<OKLab<float>, OKLCHA<float>>::convert`.
@_expose(Cxx)
func cssColorConvertOKLCHToOKLab(_ color: WebCore.CSSValuesColorComponents) -> WebCore.CSSValuesColorComponents {
    convertToRectangularForm(color)
}

// MARK: - General 22x22 Color Space Conversion

private func convertWithinRGBFamily(
    _ components: WebCore.CSSValuesColorComponents,
    from inputSpace: WebCore.ColorSpaceName,
    to outputSpace: WebCore.ColorSpaceName,
    family: ColorRGBFamily
) -> WebCore.CSSValuesColorComponents {
    var current = components
    var currentSpace = inputSpace

    if currentSpace == .HSL {
        current = cssColorConvertHSLToExtendedSRGB(current)
        currentSpace = .ExtendedSRGB
    } else if currentSpace == .HWB {
        current = cssColorConvertHWBToExtendedSRGB(current)
        currentSpace = .ExtendedSRGB
    }

    if outputSpace == .HSL || outputSpace == .HWB {
        let extendedSRGB = convertWithinRGBFamily(current, from: currentSpace, to: .ExtendedSRGB, family: .srgb)
        return outputSpace == .HSL
            ? cssColorConvertExtendedSRGBToHSL(extendedSRGB)
            : cssColorConvertExtendedSRGBToHWB(extendedSRGB)
    }

    if currentSpace == outputSpace {
        return current
    }

    // Matches ColorConversion::handleRGBFamilyConversion: gammaConversion first, then boundsConversion.
    let resolved = resolveComponents(current)
    let params = family.transferParameters
    var c0 = resolved.c0
    var c1 = resolved.c1
    var c2 = resolved.c2

    if currentSpace.isLinearRGB && !outputSpace.isLinearRGB {
        let clamped = currentSpace.isBoundedRGB
        c0 = params.toGammaEncoded(c0, clamped: clamped)
        c1 = params.toGammaEncoded(c1, clamped: clamped)
        c2 = params.toGammaEncoded(c2, clamped: clamped)
    } else if !currentSpace.isLinearRGB && outputSpace.isLinearRGB {
        let clamped = currentSpace.isBoundedRGB
        c0 = params.toLinear(c0, clamped: clamped)
        c1 = params.toLinear(c1, clamped: clamped)
        c2 = params.toLinear(c2, clamped: clamped)
    }

    if !currentSpace.isBoundedRGB && outputSpace.isBoundedRGB {
        c0 = clampPreservingNaN(c0, min: 0.0, max: 1.0)
        c1 = clampPreservingNaN(c1, min: 0.0, max: 1.0)
        c2 = clampPreservingNaN(c2, min: 0.0, max: 1.0)
    }

    return WebCore.CSSValuesColorComponents(c0: c0, c1: c1, c2: c2, alpha: resolved.alpha)
}

private func convertToReferenceXYZ(
    _ components: WebCore.CSSValuesColorComponents,
    from inputSpace: WebCore.ColorSpaceName
) -> (WebCore.CSSValuesColorComponents, ColorWhitePoint) {
    switch inputSpace {
    case .XYZ_D50:
        return (components, .d50)
    case .XYZ_D65:
        return (components, .d65)
    case .Lab:
        return (cssColorConvertLabToXYZD50(components), .d50)
    case .LCH:
        return (cssColorConvertLabToXYZD50(cssColorConvertLCHToLab(components)), .d50)
    case .OKLab:
        return (cssColorConvertOKLabToXYZD65(components), .d65)
    case .OKLCH:
        return (cssColorConvertOKLabToXYZD65(cssColorConvertOKLCHToOKLab(components)), .d65)
    default:
        guard let family = inputSpace.rgbFamily else {
            return (resolveComponents(components), .d65)
        }
        let extendedLinearSpace: WebCore.ColorSpaceName
        switch family {
        case .srgb:
            extendedLinearSpace = .ExtendedLinearSRGB
        case .displayP3:
            extendedLinearSpace = .ExtendedLinearDisplayP3
        case .a98RGB:
            let resolved = resolveComponents(components)
            let params = TransferParameters.a98RGB
            let clamped = inputSpace.isBoundedRGB
            let linear = WebCore.CSSValuesColorComponents(
                c0: params.toLinear(resolved.c0, clamped: clamped),
                c1: params.toLinear(resolved.c1, clamped: clamped),
                c2: params.toLinear(resolved.c2, clamped: clamped),
                alpha: resolved.alpha
            )
            return (family.linearToXYZ.transform(linear), .d65)
        case .proPhotoRGB:
            let resolved = resolveComponents(components)
            let params = TransferParameters.proPhotoRGB
            let clamped = inputSpace.isBoundedRGB
            let linear = WebCore.CSSValuesColorComponents(
                c0: params.toLinear(resolved.c0, clamped: clamped),
                c1: params.toLinear(resolved.c1, clamped: clamped),
                c2: params.toLinear(resolved.c2, clamped: clamped),
                alpha: resolved.alpha
            )
            return (family.linearToXYZ.transform(linear), .d50)
        case .rec2020:
            let resolved = resolveComponents(components)
            let params = TransferParameters.rec2020
            let clamped = inputSpace.isBoundedRGB
            let linear = WebCore.CSSValuesColorComponents(
                c0: params.toLinear(resolved.c0, clamped: clamped),
                c1: params.toLinear(resolved.c1, clamped: clamped),
                c2: params.toLinear(resolved.c2, clamped: clamped),
                alpha: resolved.alpha
            )
            return (family.linearToXYZ.transform(linear), .d65)
        }
        let linear = convertWithinRGBFamily(components, from: inputSpace, to: extendedLinearSpace, family: family)
        return (family.linearToXYZ.transform(resolveComponents(linear)), family.whitePoint)
    }
}

private func convertFromReferenceXYZ(
    _ xyz: WebCore.CSSValuesColorComponents,
    whitePoint: ColorWhitePoint,
    to outputSpace: WebCore.ColorSpaceName
) -> WebCore.CSSValuesColorComponents {
    var adapted = xyz
    let targetWhitePoint = outputSpace.whitePoint
    if whitePoint != targetWhitePoint {
        let resolvedXYZ = resolveComponents(xyz)
        adapted =
            targetWhitePoint == .d50
            ? ColorMatrices.bradfordD65ToD50.transform(resolvedXYZ)
            : ColorMatrices.bradfordD50ToD65.transform(resolvedXYZ)
    }

    switch outputSpace {
    case .XYZ_D50, .XYZ_D65:
        return adapted
    case .Lab:
        return cssColorConvertXYZD50ToLab(adapted)
    case .LCH:
        return cssColorConvertLabToLCH(cssColorConvertXYZD50ToLab(adapted))
    case .OKLab:
        return cssColorConvertXYZD65ToOKLab(adapted)
    case .OKLCH:
        return cssColorConvertOKLabToOKLCH(cssColorConvertXYZD65ToOKLab(adapted))
    default:
        guard let family = outputSpace.rgbFamily else {
            return adapted
        }
        let linear = family.xyzToLinear.transform(resolveComponents(adapted))
        switch family {
        case .srgb:
            return convertWithinRGBFamily(linear, from: .ExtendedLinearSRGB, to: outputSpace, family: .srgb)
        case .displayP3:
            return convertWithinRGBFamily(linear, from: .ExtendedLinearDisplayP3, to: outputSpace, family: .displayP3)
        case .a98RGB, .proPhotoRGB, .rec2020:
            let params = family.transferParameters
            var c0 = params.toGammaEncoded(linear.c0, clamped: false)
            var c1 = params.toGammaEncoded(linear.c1, clamped: false)
            var c2 = params.toGammaEncoded(linear.c2, clamped: false)
            if outputSpace.isBoundedRGB {
                c0 = clampPreservingNaN(c0, min: 0.0, max: 1.0)
                c1 = clampPreservingNaN(c1, min: 0.0, max: 1.0)
                c2 = clampPreservingNaN(c2, min: 0.0, max: 1.0)
            }
            return WebCore.CSSValuesColorComponents(c0: c0, c1: c1, c2: c2, alpha: linear.alpha)
        }
    }
}

private func convertColorComponents(
    _ components: WebCore.CSSValuesColorComponents,
    from inputSpace: WebCore.ColorSpaceName,
    to outputSpace: WebCore.ColorSpaceName
) -> WebCore.CSSValuesColorComponents {
    if inputSpace == outputSpace {
        return components
    }
    if inputSpace.convertsWithoutXYZ(to: outputSpace) {
        if let family = inputSpace.rgbFamily {
            return convertWithinRGBFamily(components, from: inputSpace, to: outputSpace, family: family)
        }
        switch (inputSpace, outputSpace) {
        case (.Lab, .LCH):
            return cssColorConvertLabToLCH(components)
        case (.LCH, .Lab):
            return cssColorConvertLCHToLab(components)
        case (.OKLab, .OKLCH):
            return cssColorConvertOKLabToOKLCH(components)
        case (.OKLCH, .OKLab):
            return cssColorConvertOKLCHToOKLab(components)
        default:
            return components
        }
    }

    let (xyz, whitePoint) = convertToReferenceXYZ(components, from: inputSpace)
    return convertFromReferenceXYZ(xyz, whitePoint: whitePoint, to: outputSpace)
}

/// `convertAndResolveColorComponents(ColorSpaceName, ColorComponents<float, 4>, ColorSpaceName)`.
@_expose(Cxx)
func cssColorConvertAndResolveComponents(
    _ inputColorSpace: WebCore.ColorSpaceName,
    _ components: WebCore.CSSValuesColorComponents,
    _ outputColorSpace: WebCore.ColorSpaceName
) -> WebCore.CSSValuesColorComponents {
    resolveComponents(convertColorComponents(components, from: inputColorSpace, to: outputColorSpace))
}

// MARK: - ColorGamutMapping.cpp

/// Where the ray from `start` through `end` crosses the surface of the cube `[0, 1]`.
private func castRayThroughLinearRGBGamut(
    start: (Float, Float, Float),
    end: (Float, Float, Float)
) -> (Float, Float, Float)? {
    // https://drafts.csswg.org/css-color-4/#pseudo-raytrace
    // Ray-box intersection against the linear RGB unit cube (https://github.com/w3c/csswg-drafts/issues/9449).

    // The specification's value for 32-bit floats.
    let rayLengthEpsilon: Float = 1e-6

    // 1. The lower and upper bounds of the gamut are 0 and 1 for each component.
    let bmin: Float = 0.0
    let bmax: Float = 1.0

    // 2. Let tfar be infinity.
    var tfar = Float.infinity

    // 3. Let tnear be negative infinity.
    var tnear = -Float.infinity

    // 4-6. Direction, length, and magnitude.
    var length: Float = 0.0
    var magnitude: Float = 0.0

    func stepComponent(_ a: Float, _ b: Float) -> Float? {
        let d = b - a
        length = cppMax(length, abs(d))
        magnitude = cppMax(cppMax(magnitude, abs(a)), abs(b))
        if d != 0.0 {
            let t1 = (bmin - a) / d
            let t2 = (bmax - a) / d
            tnear = cppMax(cppMin(t1, t2), tnear)
            tfar = cppMin(cppMax(t1, t2), tfar)
        } else if a < bmin || a > bmax {
            return nil
        }
        return d
    }

    // 7. For each component i of start and end:
    guard let d0 = stepComponent(start.0, end.0),
        let d1 = stepComponent(start.1, end.1),
        let d2 = stepComponent(start.2, end.2)
    else {
        return nil
    }

    // 8. If length is too small relative to magnitude, there is no intersection.
    if length <= magnitude * rayLengthEpsilon {
        return nil
    }

    // 9. If tnear is greater than tfar, or tfar is less than 0, there is no intersection.
    if tnear > tfar || tfar < 0.0 {
        return nil
    }

    // 10. If tnear is less than 0, set tnear to tfar.
    if tnear < 0.0 {
        tnear = tfar
    }

    // 11. If tnear is still infinite, there is no intersection.
    if tnear.isInfinite {
        return nil
    }

    // 12-13. Return start + direction * tnear.
    return (start.0 + d0 * tnear, start.1 + d1 * tnear, start.2 + d2 * tnear)
}

/// `RayTraceGamutMapping::map(const RGBGamut&, const ColorComponents<float, 3>&)`.
@_expose(Cxx)
func cssColorRayTraceGamutMap(
    _ xyzD65ToLinearRGBRaw: WebCore.CSSValuesColorMatrix3x3,
    _ linearRGBToXYZD65Raw: WebCore.CSSValuesColorMatrix3x3,
    _ linearRGB: WebCore.CSSValuesColorComponents3
) -> WebCore.CSSValuesColorComponents3 {
    // https://drafts.csswg.org/css-color-4/#pseudo-raytrace
    // Iterative ray-trace gamut mapping with OKLCH chroma projection fallback (https://github.com/w3c/csswg-drafts/issues/9449).

    // The specification's value for 32-bit floats.
    let anchorEpsilon: Float = 1e-5

    // Keeps rounding error from mapping colors that are in gamut.
    let inGamutTolerance: Float = 1e-5

    let iterationCount = 4
    let xyzD65ToLinearRGB = ColorMatrix3x3(xyzD65ToLinearRGBRaw)
    let linearRGBToXYZD65 = ColorMatrix3x3(linearRGBToXYZD65Raw)

    func toOKLCH(_ linear: (Float, Float, Float)) -> WebCore.CSSValuesColorComponents {
        let (x, y, z) = linearRGBToXYZD65.transform(linear.0, linear.1, linear.2)
        let okLab = cssColorConvertXYZD65ToOKLab(WebCore.CSSValuesColorComponents(c0: x, c1: y, c2: z, alpha: 1.0))
        return resolveComponents(cssColorConvertOKLabToOKLCH(okLab))
    }

    func toLinear(_ lightness: Float, _ chroma: Float, _ hue: Float) -> (Float, Float, Float) {
        let okLab = cssColorConvertOKLCHToOKLab(WebCore.CSSValuesColorComponents(c0: lightness, c1: chroma, c2: hue, alpha: 1.0))
        let xyz = resolveComponents(cssColorConvertOKLabToXYZD65(okLab))
        return xyzD65ToLinearRGB.transform(xyz.c0, xyz.c1, xyz.c2)
    }

    func isBetween(_ linear: (Float, Float, Float), _ low: Float, _ high: Float) -> Bool {
        linear.0 >= low && linear.0 <= high
            && linear.1 >= low && linear.1 <= high
            && linear.2 >= low && linear.2 <= high
    }

    func clip(_ linear: (Float, Float, Float)) -> (Float, Float, Float) {
        (
            clampPreservingNaN(linear.0, min: 0.0, max: 1.0),
            clampPreservingNaN(linear.1, min: 0.0, max: 1.0),
            clampPreservingNaN(linear.2, min: 0.0, max: 1.0)
        )
    }

    let input = (linearRGB.c0, linearRGB.c1, linearRGB.c2)

    // 2. Let origin_OkLCh be origin converted to OkLCh.
    let origin = toOKLCH(input)

    // 3. If the lightness of origin_OkLCh is 100% or more, return white in the destination.
    if origin.c0 >= 1.0 {
        return WebCore.CSSValuesColorComponents3(c0: 1.0, c1: 1.0, c2: 1.0)
    }

    // 4. If the lightness of origin_OkLCh is 0% or less, return black in the destination.
    if origin.c0 <= 0.0 {
        return WebCore.CSSValuesColorComponents3(c0: 0.0, c1: 0.0, c2: 0.0)
    }

    // 5-6. Let l_origin and h_origin be the lightness and hue of origin_OkLCh.
    let lOrigin = origin.c0
    let hOrigin = origin.c2

    // 7. Let anchor be the achromatic color with lightness l_origin, in the linear-light destination, clipped to its gamut.
    var anchor = clip(toLinear(lOrigin, 0.0, hOrigin))

    // 8. Let origin_rgb be origin in the linear-light destination.
    var originRGB = input

    // 9. If origin_rgb is not in gamut:
    if !isBetween(originRGB, -inGamutTolerance, 1.0 + inGamutTolerance) {
        let low = anchorEpsilon
        let high = 1.0 - anchorEpsilon
        var last = originRGB

        for iteration in 0..<iterationCount {
            if iteration != 0 {
                originRGB = toLinear(lOrigin, toOKLCH(originRGB).c1, hOrigin)
            }

            guard let intersection = castRayThroughLinearRGBGamut(start: anchor, end: originRGB) else {
                originRGB = last
                break
            }

            if iteration != 0 && isBetween(originRGB, low, high) {
                anchor = originRGB
            }

            originRGB = intersection
            last = intersection
        }
    }

    // 11-12. Return clip(origin_rgb).
    let clipped = clip(originRGB)
    return WebCore.CSSValuesColorComponents3(c0: clipped.0, c1: clipped.1, c2: clipped.2)
}
