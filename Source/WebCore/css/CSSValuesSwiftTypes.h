/*
 * Copyright (C) 2026 Apple Inc. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS''
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
 * THE POSSIBILITY OF SUCH DAMAGE.
 */

#pragma once

#include <WebCore/CSSPrimitiveNumericCategory.h>
#include <WebCore/CSSUnits.h>
#include <WebCore/CSSValue.h>
#include <WebCore/CSSValueKeywords.h>
#include <WebCore/ColorComponents.h>
#include <WebCore/ColorInterpolationMethod.h>
#include <WebCore/ColorMatrix.h>
#include <WebCore/ColorSpaceName.h>
#include <cstdint>
#include <optional>
#include <span>
#include <type_traits>
#include <wtf/Assertions.h>
#include <wtf/Noncopyable.h>
#include <wtf/text/WTFString.h>
#if !defined(__swift__)
#include <wtf/text/ASCIILiteral.h>
#include <wtf/text/StringView.h>
#endif

namespace WTF {
class StringBuilder;
class TextStream;
}

namespace WebCore {

using CSSValuesLatin1Span = std::span<const uint8_t>;
using CSSValuesUTF16Span = std::span<const char16_t>;
using CSSValuesOptionalDouble = std::optional<double>;
using CSSValuesColorComponents = ColorComponents<float, 4>;
using CSSValuesColorComponents3 = ColorComponents<float, 3>;
using CSSValuesColorMatrix3x3 = ColorMatrix<3, 3>;

// Constants pinned across the C++ and Swift boundary.
static_assert(std::to_underlying(CSSUnitType::QuirkyEm) < 128 && CSS::pixelsPerInch == 96.0 && CSS::pointsPerInch == 72.0 && CSS::picasPerInch == 6.0 && CSS::mmPerInch == 25.4 && CSS::cmPerInch == 2.54 && CSS::QPerInch == 101.6);

// FIXME: Remove once StringBuilder& and TextStream& are directly accepted by @cxx @implementation.
enum class CSSValuesColorSerializeMode : uint8_t { CSS, HTML, RenderTreeAsText, ColorSpaceTextStream, HueInterpolationCSS, InterpolationSpaceTextStream, HueInterpolationTextStream };

// FIXME: Remove once StaticCSSValuePool is accessible directly from Swift.
enum class CSSValuesPoolKind : uint8_t { None, Number, Percentage, Pixel, Invalid };

#if !defined(__swift__)
// FIXME: Remove once ASCIILiteral is directly returnable from @cxx @implementation.
ASCIILiteral cssValuesLiteral(uint8_t literalID);
#endif

// FIXME: Remove once WTF::StringBuilder& is directly importable as an inout parameter in Swift.
// Non-owning stack-bound sink that appends serialized CSS text directly to a
// caller-owned StringBuilder. The user-provided non-trivial destructor
// (~CSSValuesSwiftStringSink() { }, never = default) prevents Swift from
// relocating the sink bitwise or passing it without an address.
class __attribute__((swift_attr("~Sendable"))) CSSValuesSwiftStringSink {
public:
    WTF_MAKE_NONCOPYABLE(CSSValuesSwiftStringSink);
    [[noreturn]] CSSValuesSwiftStringSink(CSSValuesSwiftStringSink&&)
    {
        RELEASE_ASSERT_NOT_REACHED();
    }
    ~CSSValuesSwiftStringSink() { }

    void appendLatin1([[clang::noescape]] std::span<const uint8_t> characters);
    void appendUTF16([[clang::noescape]] std::span<const char16_t> characters);
    void appendFormattedCSSNumber(float value);
protected:
    CSSValuesSwiftStringSink() = default;
};

static_assert(std::is_empty_v<CSSValuesSwiftStringSink> && !std::is_polymorphic_v<CSSValuesSwiftStringSink> && !std::is_default_constructible_v<CSSValuesSwiftStringSink> && !std::is_copy_constructible_v<CSSValuesSwiftStringSink>
    && !std::is_copy_assignable_v<CSSValuesSwiftStringSink> && !std::is_move_assignable_v<CSSValuesSwiftStringSink> && std::is_move_constructible_v<CSSValuesSwiftStringSink> && !std::is_trivially_destructible_v<CSSValuesSwiftStringSink>);

// FIXME: Remove once RuntimeApplicationChecksCocoa is directly callable from Swift.
bool cssValuesAllowLegacyTextColorKeyword();

namespace CSS {
bool isAbsoluteColorKeyword(CSSValueID);
bool isCurrentColorKeyword(CSSValueID);
bool isSystemColorKeyword(CSSValueID);
bool isDeprecatedSystemColorKeyword(CSSValueID);
bool isColorKeyword(CSSValueID);
}

#if !defined(__swift__)
void cssValuesRunColorSerialize(StringBuilder&, CSSValuesColorSerializeMode, bool isInlineSRGBA, ColorSpaceName, bool useColorFunction, CSSValuesColorComponents, uint8_t rawTag = 0);
TextStream& cssValuesStreamColorLabel(TextStream&, CSSValuesColorSerializeMode, uint8_t rawTag);
#endif

} // namespace WebCore
