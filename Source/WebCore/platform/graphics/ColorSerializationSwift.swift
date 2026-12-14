// Copyright (C) 2020-2026 Apple Inc. All rights reserved.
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

// Without these, no operator in this file type-checks: WebCore's C++ operators name types these modules define.
#if canImport(JavaScriptCore_Private) // Not a module outside Apple platforms, where the headers are textual.
internal import JavaScriptCore_Private.Cxx.DOMJITCallDOMGetterSnippet
internal import JavaScriptCore_Private.Cxx.Snippet
internal import JavaScriptCore_Private.Cxx.WasmCalleeGroup
internal import JavaScriptCore_Private.Cxx.WasmInstanceAnchor
internal import JavaScriptCore_Private.Cxx.WasmModule
internal import JavaScriptCore_Private.Cxx.WasmModuleDebugInfo
#endif

// MARK: - ASCII Constants

private let asciiSpace: UInt8 = 0x20
private let asciiHash: UInt8 = 0x23
private let asciiLeftParen: UInt8 = 0x28
private let asciiRightParen: UInt8 = 0x29
private let asciiComma: UInt8 = 0x2C
private let asciiPeriod: UInt8 = 0x2E
private let asciiDigitZero: UInt8 = 0x30

private let lowercaseHexDigits: InlineArray<16, UInt8> = [
    0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37,
    0x38, 0x39, 0x61, 0x62, 0x63, 0x64, 0x65, 0x66,
]

private let uppercaseHexDigits: InlineArray<16, UInt8> = [
    0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37,
    0x38, 0x39, 0x41, 0x42, 0x43, 0x44, 0x45, 0x46,
]

private let literalNone: InlineArray<4, UInt8> = [0x6E, 0x6F, 0x6E, 0x65] // "none"
private let literalCalcOpen: InlineArray<5, UInt8> = [0x63, 0x61, 0x6C, 0x63, 0x28] // "calc("
private let literalSlashSeparator: InlineArray<3, UInt8> = [0x20, 0x2F, 0x20] // " / "
private let literalSpace: InlineArray<1, UInt8> = [0x20] // " "
private let literalPercent: InlineArray<1, UInt8> = [0x25] // "%"
private let literalCloseParen: InlineArray<1, UInt8> = [0x29] // ")"

private let prefixColorA98RGB: InlineArray<14, UInt8> = [
    0x63, 0x6F, 0x6C, 0x6F, 0x72, 0x28, 0x61, 0x39, 0x38, 0x2D, 0x72, 0x67, 0x62, 0x20,
] // "color(a98-rgb "
private let prefixColorDisplayP3: InlineArray<17, UInt8> = [
    0x63, 0x6F, 0x6C, 0x6F, 0x72, 0x28, 0x64, 0x69, 0x73, 0x70, 0x6C, 0x61, 0x79, 0x2D, 0x70, 0x33,
    0x20,
] // "color(display-p3 "
private let prefixColorDisplayP3Linear: InlineArray<24, UInt8> = [
    0x63, 0x6F, 0x6C, 0x6F, 0x72, 0x28, 0x64, 0x69, 0x73, 0x70, 0x6C, 0x61, 0x79, 0x2D, 0x70, 0x33,
    0x2D, 0x6C, 0x69, 0x6E, 0x65, 0x61, 0x72, 0x20,
] // "color(display-p3-linear "
private let prefixColorSRGBLinear: InlineArray<18, UInt8> = [
    0x63, 0x6F, 0x6C, 0x6F, 0x72, 0x28, 0x73, 0x72, 0x67, 0x62, 0x2D, 0x6C, 0x69, 0x6E, 0x65, 0x61,
    0x72, 0x20,
] // "color(srgb-linear "
private let prefixColorProPhotoRGB: InlineArray<19, UInt8> = [
    0x63, 0x6F, 0x6C, 0x6F, 0x72, 0x28, 0x70, 0x72, 0x6F, 0x70, 0x68, 0x6F, 0x74, 0x6F, 0x2D, 0x72,
    0x67, 0x62, 0x20,
] // "color(prophoto-rgb "
private let prefixColorRec2020: InlineArray<14, UInt8> = [
    0x63, 0x6F, 0x6C, 0x6F, 0x72, 0x28, 0x72, 0x65, 0x63, 0x32, 0x30, 0x32, 0x30, 0x20,
] // "color(rec2020 "
private let prefixColorSRGB: InlineArray<11, UInt8> = [
    0x63, 0x6F, 0x6C, 0x6F, 0x72, 0x28, 0x73, 0x72, 0x67, 0x62, 0x20,
] // "color(srgb "
private let prefixColorXYZD50: InlineArray<14, UInt8> = [
    0x63, 0x6F, 0x6C, 0x6F, 0x72, 0x28, 0x78, 0x79, 0x7A, 0x2D, 0x64, 0x35, 0x30, 0x20,
] // "color(xyz-d50 "
private let prefixColorXYZD65: InlineArray<14, UInt8> = [
    0x63, 0x6F, 0x6C, 0x6F, 0x72, 0x28, 0x78, 0x79, 0x7A, 0x2D, 0x64, 0x36, 0x35, 0x20,
] // "color(xyz-d65 "

private let prefixNamedHSL: InlineArray<4, UInt8> = [0x68, 0x73, 0x6C, 0x28] // "hsl("
private let prefixNamedHWB: InlineArray<4, UInt8> = [0x68, 0x77, 0x62, 0x28] // "hwb("
private let prefixNamedLCH: InlineArray<4, UInt8> = [0x6C, 0x63, 0x68, 0x28] // "lch("
private let prefixNamedLab: InlineArray<4, UInt8> = [0x6C, 0x61, 0x62, 0x28] // "lab("
private let prefixNamedOKLCH: InlineArray<6, UInt8> = [0x6F, 0x6B, 0x6C, 0x63, 0x68, 0x28] // "oklch("
private let prefixNamedOKLab: InlineArray<6, UInt8> = [0x6F, 0x6B, 0x6C, 0x61, 0x62, 0x28] // "oklab("

// MARK: - Math Helpers

@inline(always)
private func safeFPDivision(_ u: Float, _ v: Float) -> Float {
    if v < 1.0 && u > v * Float.greatestFiniteMagnitude {
        return Float.greatestFiniteMagnitude
    }
    if v > 1.0 && u < v * Float.leastNormalMagnitude {
        return 0.0
    }
    return u / v
}

@inline(always)
private func areEssentiallyEqual(_ u: Float, _ v: Float) -> Bool {
    if u == v {
        return true
    }
    let delta = abs(u - v)
    let epsilon = Float.ulpOfOne
    return safeFPDivision(delta, abs(u)) <= epsilon && safeFPDivision(delta, abs(v)) <= epsilon
}

// MARK: - Stack Buffer Formatting Helpers

@inline(always)
private func appendDecimalByte(
    _ value: UInt8,
    to buffer: inout InlineArray<32, UInt8>,
    length: inout Int
) {
    if value >= 100 {
        buffer[length] = asciiDigitZero &+ (value / 100)
        buffer[length &+ 1] = asciiDigitZero &+ ((value / 10) % 10)
        buffer[length &+ 2] = asciiDigitZero &+ (value % 10)
        length &+= 3
    } else if value >= 10 {
        buffer[length] = asciiDigitZero &+ (value / 10)
        buffer[length &+ 1] = asciiDigitZero &+ (value % 10)
        length &+= 2
    } else {
        buffer[length] = asciiDigitZero &+ value
        length &+= 1
    }
}

@inline(always)
private func appendHexByte(
    _ value: UInt8,
    digits: InlineArray<16, UInt8>,
    to buffer: inout InlineArray<16, UInt8>,
    length: inout Int
) {
    buffer[length] = digits[Int(value >> 4)]
    buffer[length &+ 1] = digits[Int(value & 0x0F)]
    length &+= 2
}

@inline(always)
private func appendFractionalAlphaDigits(
    _ alphaByte: UInt8,
    to buffer: inout InlineArray<32, UInt8>,
    length: inout Int
) {
    let alpha = Int(alphaByte)
    if (((alpha * 100 + 0x7F) / 0xFF * 0xFF + 50) / 100) != alpha {
        buffer[length] = asciiDigitZero &+ UInt8(alpha * 10 / 0xFF % 10)
        buffer[length &+ 1] = asciiDigitZero &+ UInt8(alpha * 100 / 0xFF % 10)
        buffer[length &+ 2] = asciiDigitZero &+ UInt8((alpha * 1000 + 0x7F) / 0xFF % 10)
        length &+= 3
        return
    }
    let thirdDigit = (alpha * 100 + 0x7F) / 0xFF % 10
    if thirdDigit != 0 {
        buffer[length] = asciiDigitZero &+ UInt8(alpha * 10 / 0xFF)
        buffer[length &+ 1] = asciiDigitZero &+ UInt8(thirdDigit)
        length &+= 2
        return
    }
    buffer[length] = asciiDigitZero &+ UInt8((alpha * 10 + 0x7F) / 0xFF)
    length &+= 1
}

// MARK: - Component & Function Serialization

@inline(always)
private func appendNumericComponent(
    _ value: Float,
    to sink: inout WebCore.CSSValuesSwiftStringSink
) {
    if value.isNaN {
        sink.appendLatin1(literalNone.span)
        return
    }
    if value.isFinite {
        sink.appendFormattedCSSNumber(value)
        return
    }
    sink.appendLatin1(literalCalcOpen.span)
    sink.appendFormattedCSSNumber(value)
    sink.appendLatin1(literalCloseParen.span)
}

@inline(always)
private func appendPercentageComponent(
    _ value: Float,
    to sink: inout WebCore.CSSValuesSwiftStringSink
) {
    if value.isNaN {
        sink.appendLatin1(literalNone.span)
        return
    }
    if value.isFinite {
        sink.appendFormattedCSSNumber(value)
        sink.appendLatin1(literalPercent.span)
        return
    }
    sink.appendLatin1(literalCalcOpen.span)
    sink.appendFormattedCSSNumber(value)
    sink.appendLatin1(literalCloseParen.span)
}

@inline(always)
private func appendColorFunctionPrefix(
    _ colorSpace: WebCore.ColorSpaceName,
    to sink: inout WebCore.CSSValuesSwiftStringSink
) {
    switch colorSpace {
    case .A98RGB, .ExtendedA98RGB:
        sink.appendLatin1(prefixColorA98RGB.span)
    case .DisplayP3, .ExtendedDisplayP3:
        sink.appendLatin1(prefixColorDisplayP3.span)
    case .LinearDisplayP3, .ExtendedLinearDisplayP3:
        sink.appendLatin1(prefixColorDisplayP3Linear.span)
    case .LinearSRGB, .ExtendedLinearSRGB:
        sink.appendLatin1(prefixColorSRGBLinear.span)
    case .ProPhotoRGB, .ExtendedProPhotoRGB:
        sink.appendLatin1(prefixColorProPhotoRGB.span)
    case .Rec2020, .ExtendedRec2020:
        sink.appendLatin1(prefixColorRec2020.span)
    case .SRGB, .ExtendedSRGB:
        sink.appendLatin1(prefixColorSRGB.span)
    case .XYZ_D50:
        sink.appendLatin1(prefixColorXYZD50.span)
    case .XYZ_D65:
        sink.appendLatin1(prefixColorXYZD65.span)
    case .HSL, .HWB, .LCH, .Lab, .OKLCH, .OKLab:
        assertionFailure()
    @unknown default:
        assertionFailure()
    }
}

@inline(always)
private func appendNamedFunctionPrefix(
    _ colorSpace: WebCore.ColorSpaceName,
    to sink: inout WebCore.CSSValuesSwiftStringSink
) {
    switch colorSpace {
    case .HSL:
        sink.appendLatin1(prefixNamedHSL.span)
    case .HWB:
        sink.appendLatin1(prefixNamedHWB.span)
    case .LCH:
        sink.appendLatin1(prefixNamedLCH.span)
    case .Lab:
        sink.appendLatin1(prefixNamedLab.span)
    case .OKLCH:
        sink.appendLatin1(prefixNamedOKLCH.span)
    case .OKLab:
        sink.appendLatin1(prefixNamedOKLab.span)
    default:
        assertionFailure()
    }
}

@inline(always)
private func appendAlphaAndClose(
    _ alpha: Float,
    to sink: inout WebCore.CSSValuesSwiftStringSink
) {
    if areEssentiallyEqual(alpha, 1.0) {
        sink.appendLatin1(literalCloseParen.span)
        return
    }
    sink.appendLatin1(literalSlashSeparator.span)
    appendNumericComponent(alpha, to: &sink)
    sink.appendLatin1(literalCloseParen.span)
}

private func serializeUsingColorFunction(
    _ colorSpace: WebCore.ColorSpaceName,
    c1: Float,
    c2: Float,
    c3: Float,
    alpha: Float,
    to sink: inout WebCore.CSSValuesSwiftStringSink
) {
    appendColorFunctionPrefix(colorSpace, to: &sink)
    appendNumericComponent(c1, to: &sink)
    sink.appendLatin1(literalSpace.span)
    appendNumericComponent(c2, to: &sink)
    sink.appendLatin1(literalSpace.span)
    appendNumericComponent(c3, to: &sink)
    appendAlphaAndClose(alpha, to: &sink)
}

private func serializeUsingNamedFunction(
    _ colorSpace: WebCore.ColorSpaceName,
    c1: Float,
    c2: Float,
    c3: Float,
    alpha: Float,
    to sink: inout WebCore.CSSValuesSwiftStringSink
) {
    appendNamedFunctionPrefix(colorSpace, to: &sink)
    switch colorSpace {
    case .HSL, .HWB:
        appendNumericComponent(normalizeHueFloat(c1), to: &sink)
        sink.appendLatin1(literalSpace.span)
        appendPercentageComponent(c2, to: &sink)
        sink.appendLatin1(literalSpace.span)
        appendPercentageComponent(c3, to: &sink)
    case .LCH, .OKLCH:
        appendNumericComponent(c1, to: &sink)
        sink.appendLatin1(literalSpace.span)
        appendNumericComponent(c2, to: &sink)
        sink.appendLatin1(literalSpace.span)
        appendNumericComponent(normalizeHueFloat(c3), to: &sink)
    case .Lab, .OKLab:
        appendNumericComponent(c1, to: &sink)
        sink.appendLatin1(literalSpace.span)
        appendNumericComponent(c2, to: &sink)
        sink.appendLatin1(literalSpace.span)
        appendNumericComponent(c3, to: &sink)
    default:
        assertionFailure()
    }
    appendAlphaAndClose(alpha, to: &sink)
}

// MARK: - Inline SRGBA<uint8_t> Serialization

private func serializeSRGBABytesCSS(
    red: UInt8,
    green: UInt8,
    blue: UInt8,
    alpha: UInt8,
    to sink: inout WebCore.CSSValuesSwiftStringSink
) {
    // "rgba(255, 255, 255, 0.996)" is at most 26 bytes.
    var buffer = InlineArray<32, UInt8>(repeating: 0)
    var length = 0

    // "rgb(" or "rgba("
    buffer[0] = 0x72 // 'r'
    buffer[1] = 0x67 // 'g'
    buffer[2] = 0x62 // 'b'
    if alpha == 0xFF {
        buffer[3] = asciiLeftParen
        length = 4
    } else {
        buffer[3] = 0x61 // 'a'
        buffer[4] = asciiLeftParen
        length = 5
    }

    appendDecimalByte(red, to: &buffer, length: &length)
    buffer[length] = asciiComma
    buffer[length &+ 1] = asciiSpace
    length &+= 2

    appendDecimalByte(green, to: &buffer, length: &length)
    buffer[length] = asciiComma
    buffer[length &+ 1] = asciiSpace
    length &+= 2

    appendDecimalByte(blue, to: &buffer, length: &length)

    if alpha == 0 {
        buffer[length] = asciiComma
        buffer[length &+ 1] = asciiSpace
        buffer[length &+ 2] = asciiDigitZero
        buffer[length &+ 3] = asciiRightParen
        length &+= 4
    } else if alpha == 0xFF {
        buffer[length] = asciiRightParen
        length &+= 1
    } else {
        buffer[length] = asciiComma
        buffer[length &+ 1] = asciiSpace
        buffer[length &+ 2] = asciiDigitZero
        buffer[length &+ 3] = asciiPeriod
        length &+= 4
        appendFractionalAlphaDigits(alpha, to: &buffer, length: &length)
        buffer[length] = asciiRightParen
        length &+= 1
    }

    sink.appendLatin1(buffer.span.extracting(0..<length))
}

private func serializeSRGBABytes(
    mode: WebCore.CSSValuesColorSerializeMode,
    useColorFunction: Bool,
    red: UInt8,
    green: UInt8,
    blue: UInt8,
    alpha: UInt8,
    to sink: inout WebCore.CSSValuesSwiftStringSink
) {
    if useColorFunction {
        serializeUsingColorFunction(
            .SRGB,
            c1: Float(red) / 255.0,
            c2: Float(green) / 255.0,
            c3: Float(blue) / 255.0,
            alpha: Float(alpha) / 255.0,
            to: &sink
        )
        return
    }

    switch mode {
    case .CSS:
        serializeSRGBABytesCSS(red: red, green: green, blue: blue, alpha: alpha, to: &sink)
    case .HTML:
        if alpha == 0xFF {
            var buffer = InlineArray<16, UInt8>(repeating: 0)
            var length = 1
            buffer[0] = asciiHash
            appendHexByte(red, digits: lowercaseHexDigits, to: &buffer, length: &length)
            appendHexByte(green, digits: lowercaseHexDigits, to: &buffer, length: &length)
            appendHexByte(blue, digits: lowercaseHexDigits, to: &buffer, length: &length)
            sink.appendLatin1(buffer.span.extracting(0..<length))
            return
        }
        serializeSRGBABytesCSS(red: red, green: green, blue: blue, alpha: alpha, to: &sink)
    case .RenderTreeAsText:
        var buffer = InlineArray<16, UInt8>(repeating: 0)
        var length = 1
        buffer[0] = asciiHash
        appendHexByte(red, digits: uppercaseHexDigits, to: &buffer, length: &length)
        appendHexByte(green, digits: uppercaseHexDigits, to: &buffer, length: &length)
        appendHexByte(blue, digits: uppercaseHexDigits, to: &buffer, length: &length)
        if alpha < 0xFF {
            appendHexByte(alpha, digits: uppercaseHexDigits, to: &buffer, length: &length)
        }
        sink.appendLatin1(buffer.span.extracting(0..<length))
    default:
        assertionFailure()
    }
}

// MARK: - Float Color Serialization Dispatch

private func serializeFloatColor(
    mode: WebCore.CSSValuesColorSerializeMode,
    colorSpace: WebCore.ColorSpaceName,
    useColorFunction: Bool,
    c1: Float,
    c2: Float,
    c3: Float,
    alpha: Float,
    to sink: inout WebCore.CSSValuesSwiftStringSink
) {
    let anyComponentIsNone = c1.isNaN || c2.isNaN || c3.isNaN || alpha.isNaN

    switch colorSpace {
    case .HSL:
        if mode == .CSS {
            if anyComponentIsNone {
                serializeUsingNamedFunction(.HSL, c1: c1, c2: c2, c3: c3, alpha: alpha, to: &sink)
                return
            }
            let srgb = cssColorConvertHSLToExtendedSRGB(
                WebCore.CSSValuesColorComponents(c0: c1, c1: c2, c2: c3, alpha: alpha)
            )
            if useColorFunction {
                serializeUsingColorFunction(.ExtendedSRGB, c1: srgb.c0, c2: srgb.c1, c3: srgb.c2, alpha: srgb.alpha, to: &sink)
                return
            }
            serializeSRGBABytes(
                mode: .CSS,
                useColorFunction: false,
                red: clampFloatToByte(srgb.c0),
                green: clampFloatToByte(srgb.c1),
                blue: clampFloatToByte(srgb.c2),
                alpha: clampFloatToByte(srgb.alpha),
                to: &sink
            )
            return
        }
        let srgb = cssColorConvertHSLToExtendedSRGB(
            WebCore.CSSValuesColorComponents(c0: c1, c1: c2, c2: c3, alpha: alpha)
        )
        serializeSRGBABytes(
            mode: mode,
            useColorFunction: useColorFunction,
            red: clampFloatToByte(srgb.c0),
            green: clampFloatToByte(srgb.c1),
            blue: clampFloatToByte(srgb.c2),
            alpha: clampFloatToByte(srgb.alpha),
            to: &sink
        )

    case .HWB:
        if mode == .CSS {
            if anyComponentIsNone {
                serializeUsingNamedFunction(.HWB, c1: c1, c2: c2, c3: c3, alpha: alpha, to: &sink)
                return
            }
            let srgb = cssColorConvertHWBToExtendedSRGB(
                WebCore.CSSValuesColorComponents(c0: c1, c1: c2, c2: c3, alpha: alpha)
            )
            if useColorFunction {
                serializeUsingColorFunction(.ExtendedSRGB, c1: srgb.c0, c2: srgb.c1, c3: srgb.c2, alpha: srgb.alpha, to: &sink)
                return
            }
            serializeSRGBABytes(
                mode: .CSS,
                useColorFunction: false,
                red: clampFloatToByte(srgb.c0),
                green: clampFloatToByte(srgb.c1),
                blue: clampFloatToByte(srgb.c2),
                alpha: clampFloatToByte(srgb.alpha),
                to: &sink
            )
            return
        }
        let srgb = cssColorConvertHWBToExtendedSRGB(
            WebCore.CSSValuesColorComponents(c0: c1, c1: c2, c2: c3, alpha: alpha)
        )
        serializeSRGBABytes(
            mode: mode,
            useColorFunction: useColorFunction,
            red: clampFloatToByte(srgb.c0),
            green: clampFloatToByte(srgb.c1),
            blue: clampFloatToByte(srgb.c2),
            alpha: clampFloatToByte(srgb.alpha),
            to: &sink
        )

    case .SRGB:
        switch mode {
        case .CSS, .RenderTreeAsText:
            if useColorFunction || anyComponentIsNone {
                serializeUsingColorFunction(.SRGB, c1: c1, c2: c2, c3: c3, alpha: alpha, to: &sink)
                return
            }
            serializeSRGBABytes(
                mode: .CSS,
                useColorFunction: false,
                red: clampFloatToByte(c1),
                green: clampFloatToByte(c2),
                blue: clampFloatToByte(c3),
                alpha: clampFloatToByte(alpha),
                to: &sink
            )
        case .HTML:
            if useColorFunction {
                serializeUsingColorFunction(.SRGB, c1: c1, c2: c2, c3: c3, alpha: alpha, to: &sink)
                return
            }
            serializeSRGBABytes(
                mode: .HTML,
                useColorFunction: false,
                red: clampFloatToByte(c1),
                green: clampFloatToByte(c2),
                blue: clampFloatToByte(c3),
                alpha: clampFloatToByte(alpha),
                to: &sink
            )
        default:
            assertionFailure()
        }

    case .LCH, .Lab, .OKLCH, .OKLab:
        serializeUsingNamedFunction(colorSpace, c1: c1, c2: c2, c3: c3, alpha: alpha, to: &sink)

    case .A98RGB,
        .DisplayP3,
        .ExtendedA98RGB,
        .ExtendedDisplayP3,
        .ExtendedLinearDisplayP3,
        .ExtendedLinearSRGB,
        .ExtendedProPhotoRGB,
        .ExtendedRec2020,
        .ExtendedSRGB,
        .LinearDisplayP3,
        .LinearSRGB,
        .ProPhotoRGB,
        .Rec2020,
        .XYZ_D50,
        .XYZ_D65:
        serializeUsingColorFunction(colorSpace, c1: c1, c2: c2, c3: c3, alpha: alpha, to: &sink)
    @unknown default:
        assertionFailure()
    }
}

// MARK: - Label Streaming Helpers

private func appendColorSpaceTextStreamLabel(
    _ spaceRaw: UInt8,
    to sink: inout WebCore.CSSValuesSwiftStringSink
) {
    guard let colorSpace = WebCore.ColorSpaceName(rawValue: spaceRaw) else {
        assertionFailure()
        return
    }
    let label =
        switch colorSpace {
        case .A98RGB: "A98-RGB"
        case .DisplayP3: "DisplayP3"
        case .ExtendedA98RGB: "Extended A98-RGB"
        case .ExtendedDisplayP3: "Extended DisplayP3"
        case .ExtendedLinearDisplayP3: "Extended Linear DisplayP3"
        case .ExtendedLinearSRGB: "Extended Linear sRGB"
        case .ExtendedProPhotoRGB: "Extended ProPhotoRGB"
        case .ExtendedRec2020: "Extended Rec2020"
        case .ExtendedSRGB: "Extended sRGB"
        case .HSL: "HSL"
        case .HWB: "HWB"
        case .LCH: "LCH"
        case .Lab: "Lab"
        case .LinearDisplayP3: "Linear DisplayP3"
        case .LinearSRGB: "Linear sRGB"
        case .OKLCH: "OKLCH"
        case .OKLab: "OKLab"
        case .ProPhotoRGB: "ProPhotoRGB"
        case .Rec2020: "Rec2020"
        case .SRGB: "sRGB"
        case .XYZ_D50: "XYZ-D50"
        case .XYZ_D65: "XYZ-D65"
        @unknown default:
            "sRGB"
        }
    sink.appendLatin1(label.utf8Span.span)
}

private func appendHueInterpolationCSSLabel(
    _ methodRaw: UInt8,
    to sink: inout WebCore.CSSValuesSwiftStringSink
) {
    guard let method = WebCore.HueInterpolationMethod(rawValue: methodRaw) else {
        assertionFailure()
        return
    }
    switch method {
    case .Shorter:
        break
    case .Longer:
        sink.appendLatin1(" longer hue".utf8Span.span)
    case .Increasing:
        sink.appendLatin1(" increasing hue".utf8Span.span)
    case .Decreasing:
        sink.appendLatin1(" decreasing hue".utf8Span.span)
    @unknown default:
        assertionFailure()
    }
}

private func appendInterpolationSpaceTextStreamLabel(
    _ spaceRaw: UInt8,
    to sink: inout WebCore.CSSValuesSwiftStringSink
) {
    guard let space = WebCore.ColorInterpolationColorSpace(rawValue: spaceRaw) else {
        assertionFailure()
        return
    }
    let label =
        switch space {
        case .HSL: "HSL"
        case .HWB: "HWB"
        case .LCH: "LCH"
        case .Lab: "Lab"
        case .OKLCH: "OKLCH"
        case .OKLab: "OKLab"
        case .SRGB: "sRGB"
        case .SRGBLinear: "sRGB linear"
        case .DisplayP3: "Display P3"
        case .DisplayP3Linear: "Display P3 Linear"
        case .A98RGB: "A98 RGB"
        case .ProPhotoRGB: "ProPhoto RGB"
        case .Rec2020: "Rec2020"
        case .XYZD50: "XYZ D50"
        case .XYZD65: "XYZ D65"
        @unknown default:
            "sRGB"
        }
    sink.appendLatin1(label.utf8Span.span)
}

private func appendHueInterpolationTextStreamLabel(
    _ methodRaw: UInt8,
    to sink: inout WebCore.CSSValuesSwiftStringSink
) {
    guard let method = WebCore.HueInterpolationMethod(rawValue: methodRaw) else {
        assertionFailure()
        return
    }
    let label =
        switch method {
        case .Shorter: "shorter"
        case .Longer: "longer"
        case .Increasing: "increasing"
        case .Decreasing: "decreasing"
        @unknown default:
            "shorter"
        }
    sink.appendLatin1(label.utf8Span.span)
}

// MARK: - C++ Entry Points

/// Maps a `ColorSpaceName` to its CSS `ColorInterpolationColorSpace` for `ASCIILiteral serialization(ColorSpaceName)`.
@_expose(Cxx)
func colorInterpolationSpaceForColorSpace(
    _ colorSpace: WebCore.ColorSpaceName
) -> WebCore.ColorInterpolationColorSpace {
    switch colorSpace {
    case .A98RGB, .ExtendedA98RGB: .A98RGB
    case .DisplayP3, .ExtendedDisplayP3: .DisplayP3
    case .HSL: .HSL
    case .HWB: .HWB
    case .LCH: .LCH
    case .Lab: .Lab
    case .LinearDisplayP3, .ExtendedLinearDisplayP3: .DisplayP3Linear
    case .LinearSRGB, .ExtendedLinearSRGB: .SRGBLinear
    case .OKLCH: .OKLCH
    case .OKLab: .OKLab
    case .ProPhotoRGB, .ExtendedProPhotoRGB: .ProPhotoRGB
    case .Rec2020, .ExtendedRec2020: .Rec2020
    case .SRGB, .ExtendedSRGB: .SRGB
    case .XYZ_D50: .XYZD50
    case .XYZ_D65: .XYZD65
    @unknown default:
        .SRGB
    }
}

private func clampFloatChannelToByte(_ value: Float) -> UInt8 {
    if value.isNaN || value <= 0.0 {
        return 0
    }
    if value >= 255.0 {
        return 255
    }
    return UInt8(value)
}

/// Serializes a color or color/interpolation label directly into the caller's StringBuilder sink.
@_expose(Cxx)
func colorSerialize(
    _ mode: WebCore.CSSValuesColorSerializeMode,
    _ isInlineSRGBA: Bool,
    _ colorSpace: WebCore.ColorSpaceName,
    _ useColorFunction: Bool,
    _ components: WebCore.CSSValuesColorComponents,
    _ rawTag: UInt8,
    _ sink: inout WebCore.CSSValuesSwiftStringSink
) {
    switch mode {
    case .ColorSpaceTextStream:
        appendColorSpaceTextStreamLabel(rawTag, to: &sink)
        return
    case .HueInterpolationCSS:
        appendHueInterpolationCSSLabel(rawTag, to: &sink)
        return
    case .InterpolationSpaceTextStream:
        appendInterpolationSpaceTextStreamLabel(rawTag, to: &sink)
        return
    case .HueInterpolationTextStream:
        appendHueInterpolationTextStreamLabel(rawTag, to: &sink)
        return
    case .CSS, .HTML, .RenderTreeAsText:
        break
    @unknown default:
        assertionFailure()
        return
    }
    if isInlineSRGBA {
        serializeSRGBABytes(
            mode: mode,
            useColorFunction: useColorFunction,
            red: clampFloatChannelToByte(components.c0),
            green: clampFloatChannelToByte(components.c1),
            blue: clampFloatChannelToByte(components.c2),
            alpha: clampFloatChannelToByte(components.alpha),
            to: &sink
        )
        return
    }
    serializeFloatColor(
        mode: mode,
        colorSpace: colorSpace,
        useColorFunction: useColorFunction,
        c1: components.c0,
        c2: components.c1,
        c3: components.c2,
        alpha: components.alpha,
        to: &sink
    )
}
