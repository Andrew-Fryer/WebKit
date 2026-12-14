/*
 * Copyright (C) 2023, 2026 Apple Inc. All rights reserved.
 * Copyright (C) 2026 Samuel Weinig <sam@webkit.org>
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1.  Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 * 2.  Redistributions in binary form must reproduce the above copyright
 *     notice, this list of conditions and the following disclaimer in the
 *     documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS'' AND ANY
 * EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS BE LIABLE FOR ANY
 * DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON
 * ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
 * SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "config.h"
#include "ShorthandSerializer.h"

#include "CSSBorderImageWidthValue.h"
#include "CSSCustomIdentValue.h"
#include "CSSGridAutoFlowValue.h"
#include "CSSGridLineValue.h"
#include "CSSGridTemplateAreasValue.h"
#include "CSSGridTemplateListValue.h"
#include "CSSGridTrackSizesValue.h"
#include "CSSKeywordValueInlines.h"
#include "CSSOMSwiftInterop.h"
#include "CSSPrimitiveNumericTypes+Serialization.h"
#include "CSSPropertyNames.h"
#include "CSSPropertyParser.h"
#include "CSSPropertyParserConsumer+Font.h"
#include "CSSSerializationContext.h"
#include "CSSShorthandSubstitutionValue.h"
#include "CSSValueKeywords.h"
#include "CSSValueList.h"
#include "FontSelectionValueInlines.h"
#include "StyleExtractor.h"
#include "StylePropertiesInlines.h"
#include "StylePropertyShorthand.h"
#include "WebCore-Swift.h"
#include <array>
#include <wtf/text/StringBuilder.h>

namespace WebCore {

constexpr unsigned maxShorthandLength = 18; // FIXME: Generate this from CSSProperties.json.

// FIXME: Move these CSSValue downcast and serialization helpers to Swift once CSSValue subclasses and WTF::switchOn import directly.

CSSPropertyID cssomShorthandSubstitutionPropertyID(const CSSValue& value)
{
    auto* substitution = dynamicDowncast<CSSShorthandSubstitutionValue>(value);
    return substitution ? substitution->shorthandPropertyId() : CSSPropertyID::Invalid;
}

String cssomShorthandSubstitutionCSSText(const CSS::SerializationContext& context, const CSSValue& value)
{
    RefPtr substitution = dynamicDowncast<CSSShorthandSubstitutionValue>(value);
    return substitution ? protect(substitution->shorthandValue())->cssText(context) : String();
}

CSSValueID cssomCustomIdentValueKeywordID(const CSSValue& value)
{
    auto* customIdent = dynamicDowncast<CSSCustomIdentValue>(value);
    return customIdent ? cssValueKeywordID(customIdent->customIdent().value) : CSSValueID::Invalid;
}

String cssomSerializeBorderImageWidthForShorthand(const CSS::SerializationContext& context, const CSSValue& value, bool isWebkitBorderImage)
{
    RefPtr width = dynamicDowncast<CSSBorderImageWidthValue>(value);
    if (!width)
        return String();
    auto& widths = width->widths();
    bool overridesBorderWidths = isWebkitBorderImage && widths.values.anyOf([](auto& edge) {
        return edge.isLength();
    });
    if (overridesBorderWidths != widths.overridesBorderWidths())
        return String();
    return CSS::serializationForCSS(context, widths.values);
}

CSSValueID cssomFontWidthKeywordForPrimitiveValue(const CSSValue& value)
{
    Ref widthValue = downcast<CSSPrimitiveValue>(value);
    auto keyword = WTF::switchOn(widthValue.get(),
        [](const CSSPrimitiveValue::Calc&) -> std::optional<CSSValueID> {
            return std::nullopt;
        },
        [](const CSSPrimitiveValue::Raw& raw) -> std::optional<CSSValueID> {
            if (raw.unit != CSSUnitType::Percentage)
                return std::nullopt;
            // If the numeric value does not fit in the fixed point FontSelectionValue, don't convert it to a keyword even if it rounds to a keyword value.
            float valueAsFloat = raw.value;
            FontSelectionValue valueAsFontSelectionValue { valueAsFloat };
            float valueAsFloatAfterRoundTrip = valueAsFontSelectionValue;
            if (raw.value != valueAsFloatAfterRoundTrip)
                return std::nullopt;
            return fontWidthKeyword(valueAsFontSelectionValue);
        }
    );
    return keyword.value_or(CSSValueID::Invalid);
}

bool gridTemplateListIsNone(const CSSValue& value)
{
    if (auto* list = dynamicDowncast<CSSGridTemplateListValue>(value))
        return list->list().isNone();
    return isValueID(value, CSSValueID::None);
}

bool gridTrackSizesIsAuto(const CSSValue& value)
{
    if (auto* trackSizes = dynamicDowncast<CSSGridTrackSizesValue>(value)) {
        if (trackSizes->list().isAuto())
            return true;
        if (trackSizes->list().size() != 1)
            return false;
        return trackSizes->list()[0].isAuto();
    }
    return isValueID(value, CSSValueID::Auto);
}

bool gridAutoFlowIsRow(const CSSValue& value)
{
    if (auto* autoFlowValue = dynamicDowncast<CSSGridAutoFlowValue>(value))
        return autoFlowValue->autoFlow().isRow() && autoFlowValue->autoFlow().isSparse();

    // NOTE: Style::Extractor can create CSSValueList values for `grid-auto-flow`,
    // so we need to check that form as well.
    if (auto* valueList = dynamicDowncast<CSSValueList>(value)) {
        if (valueList->size() != 1)
            return false;
        auto* item = valueList->item(0);
        return item && isValueID(*item, CSSValueID::Row);
    }

    return isValueID(value, CSSValueID::Row);
}

bool gridAutoFlowContains(const CSSValue& value, CSSValueID id)
{
    if (auto* autoFlowValue = dynamicDowncast<CSSGridAutoFlowValue>(value)) {
        switch (id) {
        case CSSValueID::Dense:
            return autoFlowValue->autoFlow().isDense();
        case CSSValueID::Column:
            return autoFlowValue->autoFlow().isColumn();
        case CSSValueID::Row:
            return autoFlowValue->autoFlow().isRow();
        default:
            return false;
        }
    }

    // NOTE: Style::Extractor can create CSSValueList values for `grid-auto-flow`,
    // so we need to check that form as well.
    if (auto* valueList = dynamicDowncast<CSSValueList>(value)) {
        for (auto& currentValue : *valueList) {
            if (isValueID(&currentValue, id))
                return true;
        }
        return false;
    }

    return isValueID(value, id);
}

bool canOmitTrailingGridAreaValue(const CSSValue& value, const CSSValue& trailing)
{
    if (RefPtr gridLineValue = dynamicDowncast<CSSGridLineValue>(value)) {
        if (RefPtr gridLineTrailing = dynamicDowncast<CSSGridLineValue>(trailing)) {
            if (auto customIdent = gridLineValue->line().customIdent()) {
                auto trailingCustomIdent = gridLineTrailing->line().customIdent();
                return trailingCustomIdent && *customIdent == *trailingCustomIdent;
            }
        }
    }
    if (RefPtr gridLineTrailing = dynamicDowncast<CSSGridLineValue>(trailing))
        return gridLineTrailing->line().isAuto();
    return isValueID(trailing, CSSValueID::Auto);
}

bool cssomIsValidExplicitGridTrackList(const CSSValue& value)
{
    auto* templateList = dynamicDowncast<CSSGridTemplateListValue>(value);
    if (!templateList)
        return false;
    return WTF::switchOn(templateList->list(),
        [](CSS::Keyword::None) {
            return false;
        },
        [](const CSS::GridSubgrid&) {
            return false;
        },
        [](const CSS::GridTrackList& trackList) {
            bool hasAtLeastOneTrackSize = false;
            for (auto& track : trackList.value) {
                bool success = WTF::switchOn(track,
                    [](const CSS::GridLineNames&) {
                        return true;
                    },
                    [&](const CSS::GridTrackSize&) {
                        hasAtLeastOneTrackSize = true;
                        return true;
                    },
                    [](const CSS::GridTrackRepeatFunction&) {
                        return false;
                    }
                );
                if (!success)
                    return false;
            }
            return hasAtLeastOneTrackSize;
        }
    );
}

String cssomSerializeGridTemplateAreasRows(const CSS::SerializationContext& context, const CSSValue& rowsValue, const CSSValue& areasValue)
{
    RefPtr rowsTemplateListValue = dynamicDowncast<CSSGridTemplateListValue>(rowsValue);
    RefPtr gridAreasValue = dynamicDowncast<CSSGridTemplateAreasValue>(areasValue);
    if (!rowsTemplateListValue || !gridAreasValue)
        return String();

    StringBuilder result;
    unsigned row = 0;
    bool validForShorthand = WTF::switchOn(rowsTemplateListValue->list(),
        [](const CSS::Keyword::None&) {
            return false;
        },
        [](const CSS::GridSubgrid&) {
            return false;
        },
        [&](const CSS::GridTrackList& trackList) {
            for (auto& track : trackList.value) {
                if (!result.isEmpty())
                    result.append(' ');

                bool trackValid = WTF::switchOn(track,
                    [&](const CSS::GridLineNames& lineNames) {
                        CSS::serializationForCSS(result, context, lineNames);
                        return true;
                    },
                    [&](const CSS::GridTrackSize& trackSize) {
                        result.append('"', gridAreasValue->stringForRow(row), '"');
                        row++;

                        if (!trackSize.isAuto()) {
                            result.append(' ');
                            CSS::serializationForCSS(result, context, trackSize);
                        }
                        return true;
                    },
                    [](const CSS::GridTrackRepeatFunction&) {
                        return false;
                    }
                );
                if (!trackValid)
                    return false;
            }
            return true;
        }
    );
    if (!validForShorthand)
        return String();
    return result.toString();
}

bool cssomIsDefaultAnimationRangeOffset(const CSSValue& value, bool isStart)
{
    RefPtr primitiveValue = dynamicDowncast<CSSPrimitiveValue>(value);
    if (!primitiveValue)
        return false;
    return WTF::switchOn(*primitiveValue,
        [](const CSSPrimitiveValue::Calc&) {
            return false;
        },
        [isStart](const CSSPrimitiveValue::Raw& raw) {
            if (raw.unit != CSSUnitType::Percentage)
                return false;
            return isStart ? raw.value == 0 : raw.value == 100;
        }
    );
}

bool cssomIsAnimationRangeOffset(const CSSValue& value)
{
    RefPtr primitiveValue = dynamicDowncast<CSSPrimitiveValue>(value);
    return primitiveValue && (primitiveValue->isLength() || primitiveValue->isPercentage() || primitiveValue->isCalculatedPercentageWithLength());
}

// FIXME: Move serializeShorthandValue(const CSS::SerializationContext&, const Style::Extractor&, CSSPropertyID) to Swift once Style::Extractor is imported directly.

String serializeShorthandValue(const CSS::SerializationContext& context, const StyleProperties& properties, CSSPropertyID shorthand)
{
    return properties.serializeShorthandValue(context, shorthand);
}

String serializeShorthandValue(const CSS::SerializationContext& context, const Style::Extractor& extractor, CSSPropertyID shorthand)
{
    auto shorthandStruct = shorthandForProperty(shorthand);
    unsigned count = shorthandStruct.length();
    RELEASE_ASSERT(count && count <= maxShorthandLength);
    RELEASE_ASSERT(shorthand != CSSPropertyID::All);

    CSSOMShorthandExtractorInput input;
    auto properties = shorthandStruct.properties();
    for (unsigned i = 0; i < count; ++i) {
        auto longhandValue = extractor.propertyValue(properties[i]);
        if (!longhandValue)
            return emptyString();
        input.m_values.append(longhandValue.releaseNonNull());
    }

    return cssomSerializeShorthandExtractor(context, input, shorthand);
}

} // namespace WebCore
