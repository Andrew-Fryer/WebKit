/*
 * Copyright (C) 2024 Apple Inc. All rights reserved.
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
 * THIS SOFTWARE IS PROVIDED BY APPLE INC. ``AS IS'' AND ANY
 * EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE INC. OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
 * PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
 * OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "config.h"
#include "CSSKeywordColor.h"

#include "CSSColorType.h"
#include "CSSPlatformColorResolutionState.h"
#include "CSSValueKeywords.h"
#include "CSSValuesSwiftTypes.h"
#include "HashTools.h"
#include "PlatformRenderTheme.h"
#include "RenderTheme.h"
#include "StyleColorOptions.h"
#include "WebCore-Swift.h"
#include <wtf/OptionSet.h>

namespace WebCore::CSS {

static_assert(static_cast<uint8_t>(ColorType::Absolute) == (1u << 0) && static_cast<uint8_t>(ColorType::Current) == (1u << 1) && static_cast<uint8_t>(ColorType::System) == (1u << 2));

bool isColorKeyword(CSSValueID id, OptionSet<ColorType> allowedColorTypes)
{
    // FIXME: Move overload to @cxx @implementation once Swift imports WTF::OptionSet directly.
    return WebCore::cssKeywordColorMatchesAllowedTypes(id, allowedColorTypes.toRaw());
}

WebCore::Color colorFromAbsoluteKeyword(CSSValueID keyword)
{
    ASSERT(isAbsoluteColorKeyword(keyword));

    // TODO: Investigate if this should be a constexpr map for performance.

    if (auto valueName = nameLiteral(keyword)) {
        if (auto namedColor = findColor(valueName.characters(), valueName.length()))
            return asSRGBA(PackedColor::ARGB { namedColor->ARGBValue });
    }
    ASSERT_NOT_REACHED();
    return { };
}

WebCore::Color colorFromKeyword(CSSValueID keyword, OptionSet<StyleColorOptions> options)
{
    if (isAbsoluteColorKeyword(keyword))
        return colorFromAbsoluteKeyword(keyword);

    return RenderTheme::singleton().systemColor(keyword, options);
}

WebCore::Color createColor(const KeywordColor& unresolved, PlatformColorResolutionState& state)
{
    switch (unresolved.valueID) {
    case CSSValueID::InternalDocumentTextColor:
        return state.internalDocumentTextColor();
    case CSSValueID::WebkitLink:
        return state.forVisitedLink == Style::ForVisitedLink::Yes ? state.webkitLinkVisited() : state.webkitLink();
    case CSSValueID::WebkitActivelink:
        return state.webkitActiveLink();
    case CSSValueID::WebkitFocusRingColor:
        return state.webkitFocusRingColor();
    case CSSValueID::Currentcolor:
        return state.currentColor();
    case CSSValueID::Accentcolor:
        return state.accentColor();
    default:
        return colorFromKeyword(unresolved.valueID, state.keywordOptions);
    }
}

bool containsCurrentColor(const KeywordColor& unresolved)
{
    return isCurrentColorKeyword(unresolved.valueID);
}

bool containsColorSchemeDependentColor(const KeywordColor& unresolved)
{
    return isSystemColorKeyword(unresolved.valueID);
}

void Serialize<KeywordColor>::operator()(StringBuilder& builder, const SerializationContext&, const KeywordColor& value)
{
    builder.append(nameLiteralForSerialization(value.valueID));
}

} // namespace WebCore::CSS
