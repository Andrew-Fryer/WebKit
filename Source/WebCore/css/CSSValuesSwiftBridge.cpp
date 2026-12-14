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

#include "config.h"

#include "CSSPropertyParser.h"
#include "CSSValueKeywords.h"
#include "CSSValuesSwiftTypes.h"
#include "WebCore-Swift.h"
#include <array>
#include <wtf/ForbidHeapAllocation.h>
#include <wtf/text/StringBuilder.h>
#include <wtf/text/StringConcatenateNumbers.h>
#include <wtf/text/TextStream.h>
#if PLATFORM(COCOA)
#include <wtf/cocoa/RuntimeApplicationChecksCocoa.h>
#endif

namespace WebCore {

// Shared static ASCIILiteral table indexed by Swift (unit strings, categories,
// separators, and TextStream names). Indices must stay in sync with
// CSSValuesLiteralID in CSSUnitsSwift.swift.
static constexpr std::array<ASCIILiteral, 88> s_cssValuesLiterals {
    ""_s,
    "cap"_s, "ch"_s, "cm"_s, "cqb"_s, "cqh"_s, "cqi"_s, "cqmax"_s, "cqmin"_s, "cqw"_s,
    "deg"_s, "dpcm"_s, "dpi"_s, "dppx"_s, "dvb"_s, "dvh"_s, "dvi"_s, "dvmax"_s, "dvmin"_s, "dvw"_s,
    "em"_s, "ex"_s, "fr"_s, "grad"_s, "hz"_s, "ic"_s, "in"_s, "khz"_s, "lh"_s,
    "lvb"_s, "lvh"_s, "lvi"_s, "lvmax"_s, "lvmin"_s, "lvw"_s, "mm"_s, "ms"_s, "pc"_s, "%"_s,
    "pt"_s, "px"_s, "q"_s, "rad"_s, "rcap"_s, "rch"_s, "rem"_s, "rex"_s, "ric"_s, "rlh"_s,
    "s"_s, "svb"_s, "svh"_s, "svi"_s, "svmax"_s, "svmin"_s, "svw"_s, "turn"_s,
    "vb"_s, "vh"_s, "vi"_s, "vmax"_s, "vmin"_s, "vw"_s, "x"_s,
    "Q"_s,
    " "_s, ", "_s, " / "_s,
    "Number"_s, "Percent"_s, "AsboluteLength"_s, "ViewportPercentageLength"_s,
    "ContainerPercentageLength"_s, "FontRelativeLength"_s, "Angle"_s, "Time"_s,
    "Frequency"_s, "Resolution"_s, "Flex"_s, "Other"_s,
    "unknown"_s, "number"_s, "integer"_s, "percentage"_s, "calc"_s,
    "calc_percentage_with_angle"_s, "calc_percentage_with_length"_s, "quirky_em"_s,
};

ASCIILiteral cssValuesLiteral(uint8_t literalID)
{
    RELEASE_ASSERT(literalID < s_cssValuesLiterals.size());
    return s_cssValuesLiterals[literalID];
}

namespace {

class SwiftStringSinkState final : public CSSValuesSwiftStringSink {
    WTF_FORBID_HEAP_ALLOCATION;
public:
    explicit SwiftStringSinkState(StringBuilder& builder)
        : builder(builder)
    {
    }

    StringBuilder& builder;
};

} // namespace (anonymous)

void CSSValuesSwiftStringSink::appendLatin1([[clang::noescape]] std::span<const uint8_t> characters)
{
    static_cast<SwiftStringSinkState&>(*this).builder.append(byteCast<Latin1Character>(characters));
}

void CSSValuesSwiftStringSink::appendUTF16([[clang::noescape]] std::span<const char16_t> characters)
{
    static_cast<SwiftStringSinkState&>(*this).builder.append(characters);
}

void CSSValuesSwiftStringSink::appendFormattedCSSNumber(float value)
{
    static_cast<SwiftStringSinkState&>(*this).builder.append(FormattedCSSNumber::create(value));
}

bool cssValuesAllowLegacyTextColorKeyword()
{
#if PLATFORM(COCOA)
    return !linkedOnOrAfterSDKWithBehavior(SDKAlignedBehavior::NoTextValueForCSSColor);
#else
    return false;
#endif
}

// FIXME: Remove StringBuilder/TextStream sink wrappers once Swift imports WTF::StringBuilder& and WTF::TextStream& directly.
void cssValuesRunColorSerialize(StringBuilder& builder, CSSValuesColorSerializeMode mode, bool isInlineSRGBA, ColorSpaceName colorSpace, bool useColorFunction, CSSValuesColorComponents components, uint8_t rawTag)
{
    SwiftStringSinkState sink { builder };
    colorSerialize(mode, isInlineSRGBA, colorSpace, useColorFunction, components, rawTag, sink);
}

TextStream& cssValuesStreamColorLabel(TextStream& ts, CSSValuesColorSerializeMode mode, uint8_t rawTag)
{
    StringBuilder builder;
    SwiftStringSinkState sink { builder };
    colorSerialize(mode, false, ColorSpaceName::SRGB, false, { }, rawTag, sink);
    return ts << StringView { builder };
}

} // namespace WebCore
