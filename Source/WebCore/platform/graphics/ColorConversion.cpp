/*
 * Copyright (C) 2017-2021, 2026 Apple Inc. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1.  Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 * 2.  Redistributions in binary form must reproduce the above copyright
 *     notice, this list of conditions and the following disclaimer in the
 *     documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY APPLE AND ITS CONTRIBUTORS "AS IS" AND ANY
 * EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL APPLE OR ITS CONTRIBUTORS BE LIABLE FOR ANY
 * DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
 * ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
 * THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "config.h"
#include "ColorConversion.h"

#include "CSSValuesSwiftTypes.h"
#include "Color.h"
#include "ColorSpace.h"
#include "ColorSpaceName.h"
#include "WebCore-Swift.h"

namespace WebCore {

static_assert(HSLA<float>::Model::powerlessHueEpsilon == 0.001 && HWBA<float>::Model::powerlessHueEpsilon == 0.001 && LCHA<float>::Model::powerlessHueEpsilon == 0.0015 && OKLCHA<float>::Model::powerlessHueEpsilon == 0.000004 && LabConstants::epsilon == static_cast<float>(216.0 / 24389.0) && LabConstants::kappa == static_cast<float>(24389.0 / 27.0) && D50WhitePoint[0] == static_cast<float>(0.3457 / 0.3585) && D50WhitePoint[1] == 1.0f && D50WhitePoint[2] == static_cast<float>((1.0 - 0.3457 - 0.3585) / 0.3585));
static_assert(SRGBTransferFunction<float, TransferFunctionMode::Clamped>::parametric.threshold == 0.04045f && SRGBTransferFunction<float, TransferFunctionMode::Clamped>::parametric.linearThreshold == 0.0031308f && SRGBTransferFunction<float, TransferFunctionMode::Clamped>::parametric.slope == 12.92f && SRGBTransferFunction<float, TransferFunctionMode::Clamped>::parametric.scale == 1.055f && SRGBTransferFunction<float, TransferFunctionMode::Clamped>::parametric.offset == 0.055f && SRGBTransferFunction<float, TransferFunctionMode::Clamped>::parametric.exponent == 2.4f && A98RGBTransferFunction<float, TransferFunctionMode::Clamped>::parametric.threshold == 0.0f && A98RGBTransferFunction<float, TransferFunctionMode::Clamped>::parametric.linearThreshold == 0.0f && A98RGBTransferFunction<float, TransferFunctionMode::Clamped>::parametric.slope == 1.0f && A98RGBTransferFunction<float, TransferFunctionMode::Clamped>::parametric.scale == 1.0f && A98RGBTransferFunction<float, TransferFunctionMode::Clamped>::parametric.offset == 0.0f && A98RGBTransferFunction<float, TransferFunctionMode::Clamped>::parametric.exponent == static_cast<float>(563.0 / 256.0) && ProPhotoRGBTransferFunction<float, TransferFunctionMode::Clamped>::parametric.threshold == static_cast<float>(16.0 / 512.0) && ProPhotoRGBTransferFunction<float, TransferFunctionMode::Clamped>::parametric.linearThreshold == static_cast<float>(1.0 / 512.0) && ProPhotoRGBTransferFunction<float, TransferFunctionMode::Clamped>::parametric.slope == 16.0f && ProPhotoRGBTransferFunction<float, TransferFunctionMode::Clamped>::parametric.scale == 1.0f && ProPhotoRGBTransferFunction<float, TransferFunctionMode::Clamped>::parametric.offset == 0.0f && ProPhotoRGBTransferFunction<float, TransferFunctionMode::Clamped>::parametric.exponent == 1.8f && Rec2020TransferFunction<float, TransferFunctionMode::Clamped>::parametric.threshold == 0.0f && Rec2020TransferFunction<float, TransferFunctionMode::Clamped>::parametric.linearThreshold == 0.0f && Rec2020TransferFunction<float, TransferFunctionMode::Clamped>::parametric.slope == 1.0f && Rec2020TransferFunction<float, TransferFunctionMode::Clamped>::parametric.scale == 1.0f && Rec2020TransferFunction<float, TransferFunctionMode::Clamped>::parametric.offset == 0.0f && Rec2020TransferFunction<float, TransferFunctionMode::Clamped>::parametric.exponent == 2.4f);
static_assert(ChromaticAdaptation<WhitePoint::D65, WhitePoint::D50>::matrix == ColorMatrix<3, 3> { 1.0479297925449969, 0.022946870601609652, -0.05019226628920524, 0.02962780877005599, 0.9904344267538799, -0.017073799063418826, -0.009243040646204504, 0.015055191490298152, 0.7518742814281371 } && ChromaticAdaptation<WhitePoint::D50, WhitePoint::D65>::matrix == ColorMatrix<3, 3> { 0.955473421488075, -0.02309845494876471, 0.06325924320057072, -0.0283697093338637, 1.0099953980813041, 0.021041441191917323, 0.012314014864481998, -0.020507649298898964, 1.330365926242124 } && OKLabConstants::linearLMSToXYZD65 == ColorMatrix<3, 3> { 1.2268798758459243, -0.5578149944602171, 0.2813910456659647, -0.0405757452148008, 1.1122868032803170, -0.0717110580655164, -0.0763729366746601, -0.4214933324022432, 1.5869240198367816 } && OKLabConstants::okLabToNonLinearLMS == ColorMatrix<3, 3> { 1.0000000000000000, 0.3963377773761749, 0.2158037573099136, 1.0000000000000000, -0.1055613458156586, -0.0638541728258133, 1.0000000000000000, -0.0894841775298119, -1.2914855480194092 } && OKLabConstants::xyzD65ToLinearLMS == ColorMatrix<3, 3> { 0.8190224379967030, 0.3619062600528904, -0.1288737815209879, 0.0329836539323885, 0.9292868615863434, 0.0361446663506424, 0.0481771893596242, 0.2642395317527308, 0.6335478284694309 } && OKLabConstants::nonLinearLMSToOKLab == ColorMatrix<3, 3> { 0.2104542683093140, 0.7936177747023054, -0.0040720430116193, 1.9779985324311684, -2.4285922420485799, 0.4505937096174110, 0.0259040424655478, 0.7827717124575296, -0.8086757549230774 });
static_assert(SRGBADescriptor::linearToXYZ == ColorMatrix<3, 3> { 506752.0 / 1228815.0, 87881.0 / 245763.0, 12673.0 / 70218.0, 87098.0 / 409605.0, 175762.0 / 245763.0, 12673.0 / 175545.0, 7918.0 / 409605.0, 87881.0 / 737289.0, 1001167.0 / 1053270.0 } && SRGBADescriptor::xyzToLinear == ColorMatrix<3, 3> { 12831.0 / 3959.0, -329.0 / 214.0, -1974.0 / 3959.0, -851781.0 / 878810.0, 1648619.0 / 878810.0, 36519.0 / 878810.0, 705.0 / 12673.0, -2585.0 / 12673.0, 705.0 / 667.0 } && A98RGBDescriptor::linearToXYZ == ColorMatrix<3, 3> { 573536.0 / 994567.0, 263643.0 / 1420810.0, 187206.0 / 994567.0, 591459.0 / 1989134.0, 6239551.0 / 9945670.0, 374412.0 / 4972835.0, 53769.0 / 1989134.0, 351524.0 / 4972835.0, 4929758.0 / 4972835.0 } && A98RGBDescriptor::xyzToLinear == ColorMatrix<3, 3> { 1829569.0 / 896150.0, -506331.0 / 896150.0, -308931.0 / 896150.0, -851781.0 / 878810.0, 1648619.0 / 878810.0, 36519.0 / 878810.0, 16779.0 / 1248040.0, -147721.0 / 1248040.0, 1266979.0 / 1248040.0 } && DisplayP3Descriptor::linearToXYZ == ColorMatrix<3, 3> { 608311.0 / 1250200.0, 189793.0 / 714400.0, 198249.0 / 1000160.0, 35783.0 / 156275.0, 247089.0 / 357200.0, 198249.0 / 2500400.0, 0.0 / 1.0, 32229.0 / 714400.0, 5220557.0 / 5000800.0 } && DisplayP3Descriptor::xyzToLinear == ColorMatrix<3, 3> { 446124.0 / 178915.0, -333277.0 / 357830.0, -72051.0 / 178915.0, -14852.0 / 17905.0, 63121.0 / 35810.0, 423.0 / 17905.0, 11844.0 / 330415.0, -50337.0 / 660830.0, 316169.0 / 330415.0 } && ProPhotoRGBDescriptor::linearToXYZ == ColorMatrix<3, 3> { 0.79776664490064230, 0.13518129740053308, 0.03134773412839220, 0.28807482881940130, 0.71183523424187300, 0.00008993693872564, 0.00000000000000000, 0.00000000000000000, 0.82510460251046020 } && ProPhotoRGBDescriptor::xyzToLinear == ColorMatrix<3, 3> { 1.34578688164715830, -0.25557208737979464, -0.05110186497554526, -0.54463070512490190, 1.50824774284514680, 0.02052744743642139, 0.00000000000000000, 0.00000000000000000, 1.21196754563894520 } && Rec2020Descriptor::linearToXYZ == ColorMatrix<3, 3> { 63426534.0 / 99577255.0, 20160776.0 / 139408157.0, 47086771.0 / 278816314.0, 26158966.0 / 99577255.0, 472592308.0 / 697040785.0, 8267143.0 / 139408157.0, 0.0 / 1.0, 19567812.0 / 697040785.0, 295819943.0 / 278816314.0 } && Rec2020Descriptor::xyzToLinear == ColorMatrix<3, 3> { 30757411.0 / 17917100.0, -6372589.0 / 17917100.0, -4539589.0 / 17917100.0, -19765991.0 / 29648200.0, 47925759.0 / 29648200.0, 467509.0 / 29648200.0, 792561.0 / 44930125.0, -1921689.0 / 44930125.0, 42328811.0 / 44930125.0 });

// FIXME: Replace these C++ template specialization forwarders once Swift supports C++ class template specializations and ColorComponents<float, N> return conversions directly.
HSLA<float> ColorConversion<HSLA<float>, ExtendedSRGBA<float>>::convert(const ExtendedSRGBA<float>& color)
{
    return makeFromComponents<HSLA<float>>(cssColorConvertExtendedSRGBToHSL(asColorComponents(color.unresolved())));
}

ExtendedSRGBA<float> ColorConversion<ExtendedSRGBA<float>, HSLA<float>>::convert(const HSLA<float>& color)
{
    return makeFromComponents<ExtendedSRGBA<float>>(cssColorConvertHSLToExtendedSRGB(asColorComponents(color.unresolved())));
}

HWBA<float> ColorConversion<HWBA<float>, ExtendedSRGBA<float>>::convert(const ExtendedSRGBA<float>& color)
{
    return makeFromComponents<HWBA<float>>(cssColorConvertExtendedSRGBToHWB(asColorComponents(color.unresolved())));
}

ExtendedSRGBA<float> ColorConversion<ExtendedSRGBA<float>, HWBA<float>>::convert(const HWBA<float>& color)
{
    return makeFromComponents<ExtendedSRGBA<float>>(cssColorConvertHWBToExtendedSRGB(asColorComponents(color.unresolved())));
}

XYZA<float, WhitePoint::D50> ColorConversion<XYZA<float, WhitePoint::D50>, Lab<float>>::convert(const Lab<float>& color)
{
    return makeFromComponents<XYZA<float, WhitePoint::D50>>(cssColorConvertLabToXYZD50(asColorComponents(color.unresolved())));
}

Lab<float> ColorConversion<Lab<float>, XYZA<float, WhitePoint::D50>>::convert(const XYZA<float, WhitePoint::D50>& color)
{
    return makeFromComponents<Lab<float>>(cssColorConvertXYZD50ToLab(asColorComponents(color.unresolved())));
}

LCHA<float> ColorConversion<LCHA<float>, Lab<float>>::convert(const Lab<float>& color)
{
    return makeFromComponents<LCHA<float>>(cssColorConvertLabToLCH(asColorComponents(color.unresolved())));
}

Lab<float> ColorConversion<Lab<float>, LCHA<float>>::convert(const LCHA<float>& color)
{
    return makeFromComponents<Lab<float>>(cssColorConvertLCHToLab(asColorComponents(color.unresolved())));
}

XYZA<float, WhitePoint::D65> ColorConversion<XYZA<float, WhitePoint::D65>, OKLab<float>>::convert(const OKLab<float>& color)
{
    return makeFromComponents<XYZA<float, WhitePoint::D65>>(cssColorConvertOKLabToXYZD65(asColorComponents(color.unresolved())));
}

OKLab<float> ColorConversion<OKLab<float>, XYZA<float, WhitePoint::D65>>::convert(const XYZA<float, WhitePoint::D65>& color)
{
    return makeFromComponents<OKLab<float>>(cssColorConvertXYZD65ToOKLab(asColorComponents(color.unresolved())));
}

OKLCHA<float> ColorConversion<OKLCHA<float>, OKLab<float>>::convert(const OKLab<float>& color)
{
    return makeFromComponents<OKLCHA<float>>(cssColorConvertOKLabToOKLCH(asColorComponents(color.unresolved())));
}

OKLab<float> ColorConversion<OKLab<float>, OKLCHA<float>>::convert(const OKLCHA<float>& color)
{
    return makeFromComponents<OKLab<float>>(cssColorConvertOKLCHToOKLab(asColorComponents(color.unresolved())));
}

ColorComponents<float, 4> convertAndResolveColorComponents(ColorSpaceName inputColorSpace, ColorComponents<float, 4> inputColorComponents, ColorSpaceName outputColorSpace)
{
    return cssColorConvertAndResolveComponents(inputColorSpace, inputColorComponents, outputColorSpace);
}

ColorComponents<float, 4> convertAndResolveColorComponents(ColorSpaceName inputColorSpace, ColorComponents<float, 4> inputColorComponents, const ColorSpace& outputColorSpace)
{
#if ENABLE(DESTINATION_COLOR_SPACE_ARBITRARY_CONVERSION)
    return platformConvertColorComponents(inputColorSpace, inputColorComponents, outputColorSpace);
#else
    if (outputColorSpace == ColorSpace::SRGB())
        return convertAndResolveColorComponents(inputColorSpace, inputColorComponents, ColorSpaceName::SRGB);
    if (outputColorSpace == ColorSpace::LinearSRGB())
        return convertAndResolveColorComponents(inputColorSpace, inputColorComponents, ColorSpaceName::LinearSRGB);
#if ENABLE(DESTINATION_COLOR_SPACE_DISPLAY_P3)
    if (outputColorSpace == ColorSpace::DisplayP3())
        return convertAndResolveColorComponents(inputColorSpace, inputColorComponents, ColorSpaceName::DisplayP3);
    if (outputColorSpace == ColorSpace::LinearDisplayP3())
        return convertAndResolveColorComponents(inputColorSpace, inputColorComponents, ColorSpaceName::LinearDisplayP3);
#endif

    ASSERT_NOT_REACHED();
    return convertAndResolveColorComponents(inputColorSpace, inputColorComponents, ColorSpaceName::SRGB);
#endif
}

} // namespace WebCore
