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

#include <WebCore/CSSCalcSwiftTypes.h>
#include <WebCore/CSSCounterStyleDescriptors.h>
#include <WebCore/CSSCounterStyleRegistry.h>
#include <WebCore/CSSCounterStyleRule.h>
#include <WebCore/CSSKeywordValueInlines.h>
#include <WebCore/CSSMarkup.h>
#include <WebCore/CSSPageDescriptors.h>
#include <WebCore/CSSPositionTryDescriptors.h>
#include <WebCore/CSSPropertyInitialValues.h>
#include <WebCore/CSSPropertyParser.h>
#include <WebCore/CSSRegisteredCounterStyle.h>
#include <WebCore/CSSSerializationContext.h>
#include <WebCore/CSSStyleProperties.h>
#include <WebCore/CSSValuePair.h>
#include <WebCore/MutableStyleProperties.h>
#include <WebCore/PropertySetCSSDescriptors.h>
#include <WebCore/StylePropertiesInlines.h>
#include <WebCore/StylePropertyShorthand.h>
#include <WebCore/StyleRule.h>
#include <WebCore/StyleSheetContents.h>
#include <WebCore/WritingMode.h>
#include <array>
#include <cstdint>
#include <span>
#include <wtf/Assertions.h>
#include <wtf/MainThread.h>
#include <wtf/SwiftBridging.h>
#include <wtf/text/MakeString.h>
#include <wtf/text/StringBuilder.h>
#include <wtf/text/TextBreakIterator.h>

namespace WebCore {

// FIXME: Remove counter-style interop structs and helpers once std::pair, WTF::Vector<Ref<T>>, WTF::HashMap, and CSSValue subclasses import directly into Swift.

struct CSSOMRange {
    int32_t low;
    int32_t high;
};

struct __attribute__((swift_attr("~Sendable"))) CSSOMAdditiveSymbol {
    CSSCounterStyleDescriptors::Symbol symbol;
    unsigned weight;
};

struct __attribute__((swift_attr("~Sendable"))) CSSOMCounterStyleList {
    unsigned count() const
    {
        return m_items.size();
    }
    Ref<CSSRegisteredCounterStyle> at(unsigned index) const
    {
        RELEASE_ASSERT(index < m_items.size());
        return m_items[index].copyRef();
    }
    Vector<Ref<CSSRegisteredCounterStyle>> m_items;
};

inline String cssomStringOf(StringBuilder& builder)
{
    return WTF::move(builder).toString();
}

inline unsigned cssomNumGraphemeClusters(const String& text)
{
    return WTF::numGraphemeClusters(text);
}

// FIXME: Remove unused parameter once Swift can enforce main-thread isolation on CSSCounterStyleRegistry::decimalCounter().
inline Ref<CSSRegisteredCounterStyle> cssomDecimalCounter(const CSSRegisteredCounterStyle&)
{
    RELEASE_ASSERT(isMainThread());
    return CSSCounterStyleRegistry::decimalCounter();
}

inline Ref<CSSRegisteredCounterStyle> cssomDecimalCounterForRegistry(const CSSCounterStyleRegistry&)
{
    RELEASE_ASSERT(isMainThread());
    return CSSCounterStyleRegistry::decimalCounter();
}

CSSOMCounterStyleList cssomRegistryCounterStyles(const CSSCounterStyleRegistry&, bool isUserAgent);
RefPtr<CSSRegisteredCounterStyle> cssomRegistryFindCounterStyle(const CSSCounterStyleRegistry&, const AtomString&, bool isUserAgent);

inline unsigned cssomCounterStyleMetric(const CSSRegisteredCounterStyle& style, uint8_t kind, unsigned index)
{
    if (kind <= 3)
        return kind == 3 ? style.pad().m_padMinimumLength : !kind ? style.ranges().size() : kind == 1 ? style.symbols().size() : style.additiveSymbols().size();
    RELEASE_ASSERT(index < style.additiveSymbols().size());
    return style.additiveSymbols()[index].second;
}

inline CSSOMRange cssomCounterStyleRangeAt(const CSSRegisteredCounterStyle& style, unsigned index)
{
    RELEASE_ASSERT(index < style.ranges().size());
    return { style.ranges()[index].first, style.ranges()[index].second };
}

inline String cssomCounterStyleText(const CSSRegisteredCounterStyle& style, uint8_t kind, unsigned index)
{
    if (kind >= 2)
        return kind == 2 ? style.pad().m_padSymbol.text : kind == 3 ? style.negative().m_prefix.text : style.negative().m_suffix.text;
    RELEASE_ASSERT(index < (!kind ? style.symbols().size() : style.additiveSymbols().size()));
    return !kind ? style.symbols()[index].text : style.additiveSymbols()[index].first.text;
}

inline unsigned cssomDescriptorCount(const CSSCounterStyleDescriptors& d, uint8_t kind)
{
    return !kind ? d.m_ranges.size() : kind == 1 ? d.m_symbols.size() : d.m_additiveSymbols.size();
}

inline CSSOMRange cssomDescriptorRangeAt(const CSSCounterStyleDescriptors& d, unsigned i)
{
    RELEASE_ASSERT(i < d.m_ranges.size());
    return { d.m_ranges[i].first, d.m_ranges[i].second };
}

inline void cssomDescriptorAppendRange(CSSCounterStyleDescriptors& d, int32_t low, int32_t high)
{
    d.m_ranges.append({ low, high });
}

inline CSSCounterStyleDescriptors::Symbol cssomDescriptorSymbolAt(const CSSCounterStyleDescriptors& d, unsigned i)
{
    RELEASE_ASSERT(i < d.m_symbols.size());
    return d.m_symbols[i];
}

inline void cssomDescriptorAppendSymbol(CSSCounterStyleDescriptors& d, bool isCustomIdent, const String& text, int64_t weight)
{
    weight < 0 ? d.m_symbols.append({ isCustomIdent, text }) : d.m_additiveSymbols.append({ { isCustomIdent, text }, static_cast<unsigned>(weight) });
}

inline CSSOMAdditiveSymbol cssomDescriptorAdditiveAt(const CSSCounterStyleDescriptors& d, unsigned i)
{
    RELEASE_ASSERT(i < d.m_additiveSymbols.size());
    return { d.m_additiveSymbols[i].first, d.m_additiveSymbols[i].second };
}

inline void cssomDescriptorClearVector(CSSCounterStyleDescriptors& descriptors, uint8_t kind)
{
    !kind ? descriptors.m_ranges.clear() : kind == 1 ? descriptors.m_symbols.clear() : descriptors.m_additiveSymbols.clear();
}

AtomString cssomCSSValueCustomIdent(const CSSValue&);
String cssomCSSValueString(const CSSValue&);
int32_t cssomCSSValueListCount(const CSSValue&);
Ref<const CSSValue> cssomCSSValueListItemAt(const CSSValue&, unsigned index);
int64_t cssomCSSValueInteger(const CSSValue&, bool nonnegative);

// FIXME: Remove CSSMarkup span typedefs and ShorthandSerializer/StyleProperties helpers once std::span, StylePropertyShorthand, and CSSValue subclasses import directly into Swift.

using CSSOMLatin1Span = std::span<const Latin1Character>;
using CSSOMUTF16Span = std::span<const char16_t>;

struct __attribute__((swift_attr("~Sendable"))) CSSOMShorthandExtractorInput {
    unsigned count() const
    {
        return m_values.size();
    }
    RefPtr<CSSValue> valueAt(unsigned index) const
    {
        RELEASE_ASSERT(index < m_values.size());
        return m_values[index].copyRef();
    }
    String name(uint16_t id, bool isValueID) const
    {
        return isValueID ? String { nameLiteralForSerialization(static_cast<CSSValueID>(id)) } : initialValueTextForLonghand(static_cast<CSSPropertyID>(id));
    }
    Vector<Ref<CSSValue>, 18> m_values;
};

struct CSSOMPropertyHeader {
    CSSPropertyID id;
    bool isImportant;
    bool isImplicit;
    bool isShorthandSubstitution;
};

inline CSSOMPropertyHeader cssomStylePropertyHeaderAt(const StyleProperties& properties, unsigned index)
{
    RELEASE_ASSERT(index < properties.propertyCount());
    auto property = properties.propertyAt(index);
    return { property.id(), property.isImportant(), property.isImplicit(), property.value() && property.value()->isShorthandSubstitutionValue() };
}

inline CSSPropertyID cssomStylePropertyShorthandIDAt(const StyleProperties& properties, unsigned index)
{
    RELEASE_ASSERT(index < properties.propertyCount());
    return properties.propertyAt(index).shorthandID();
}

inline RefPtr<CSSValue> cssomStylePropertyValueAt(const StyleProperties& properties, unsigned index)
{
    RELEASE_ASSERT(index < properties.propertyCount());
    return properties.propertyAt(index).value();
}

inline void cssomAppendLatin1(StringBuilder& builder, [[clang::noescape]] std::span<const uint8_t> bytes)
{
    builder.append(byteCast<Latin1Character>(bytes));
}

inline String cssomJoin(const String& a, const String& b, const String& c, const String& d, bool slash)
{
    return slash ? makeString(a, " / "_s, b) : c.isNull() ? makeString(a, ' ', b) : d.isNull() ? makeString(a, ' ', b, ' ', c) : makeString(a, ' ', b, ' ', c, ' ', d);
}

struct CSSOMShorthand {
    CSSPropertyID id;

    std::span<const CSSPropertyID> properties() const LIFETIME_BOUND
    {
        return shorthandForProperty(id).properties();
    }
};

struct CSSOMPropertyIDList {
    std::array<CSSPropertyID, 16> ids;
    unsigned count;

    ALWAYS_INLINE CSSPropertyID at(unsigned index) const
    {
        RELEASE_ASSERT(index < count && index < 16);
        return ids[index];
    }
};

inline CSSOMPropertyIDList cssomMatchingShorthands(CSSPropertyID propertyID)
{
    auto shorthands = matchingShorthandsForLonghand(propertyID);
    RELEASE_ASSERT(shorthands.size() <= 16);
    CSSOMPropertyIDList result { { }, static_cast<unsigned>(shorthands.size()) };
    for (unsigned i = 0; i < result.count; ++i)
        result.ids[i] = shorthands[i].id();
    return result;
}

inline String cssomName(const StyleProperties&, uint16_t id, uint8_t kind)
{
    return !kind ? initialValueTextForLonghand(static_cast<CSSPropertyID>(id)) : kind == 1 ? nameStringForSerialization(static_cast<CSSValueID>(id)).string() : nameString(static_cast<CSSPropertyID>(id)).string();
}

inline AtomString cssomKeywordNameAtom(const CSSValue&, CSSValueID valueID)
{
    return AtomString { nameLiteralForSerialization(valueID) };
}

inline Ref<CSSValue> cssomInitialCSSValueForLonghand(const StyleProperties&, CSSPropertyID longhand)
{
    RELEASE_ASSERT(isMainThread());
    return initialCSSValueForLonghand(longhand);
}

CSSPropertyID cssomShorthandSubstitutionPropertyID(const CSSValue&);
String cssomShorthandSubstitutionCSSText(const CSS::SerializationContext&, const CSSValue&);
CSSValueID cssomCustomIdentValueKeywordID(const CSSValue&);

String cssomSerializeBorderImageWidthForShorthand(const CSS::SerializationContext&, const CSSValue&, bool isWebkitBorderImage);
CSSValueID cssomFontWidthKeywordForPrimitiveValue(const CSSValue&);

bool gridTemplateListIsNone(const CSSValue&);
bool gridTrackSizesIsAuto(const CSSValue&);
bool gridAutoFlowIsRow(const CSSValue&);
bool gridAutoFlowContains(const CSSValue&, CSSValueID);
bool canOmitTrailingGridAreaValue(const CSSValue& value, const CSSValue& trailing);
bool cssomIsValidExplicitGridTrackList(const CSSValue&);
String cssomSerializeGridTemplateAreasRows(const CSS::SerializationContext&, const CSSValue& rowsValue, const CSSValue& areasValue);

bool cssomIsDefaultAnimationRangeOffset(const CSSValue&, bool isStart);
bool cssomIsAnimationRangeOffset(const CSSValue&);

// FIXME: Remove StyleProperties and CSSStyleProperties interop helpers once CSSCustomPropertyValue and MutableStyleProperties mutation APIs import directly into Swift.

using CSSOMNullableCSSValue = RefPtr<CSSValue>;

AtomString cssomCustomPropertyName(const CSSValue&);

inline CSSPropertyID cssomFindCSSProperty(const String& name)
{
    return cssPropertyID(name);
}

bool cssomPropertySetApplyMutation(PropertySetCSSStyleProperties&, CSSPropertyID, const String& name, const String& value, IsImportant);
struct CSSOMRemovePropertyResult {
    String returnText;
    bool changed { false };
};

CSSOMRemovePropertyResult cssomPropertySetStylePropertiesApplyRemoveProperty(PropertySetCSSStyleProperties&, CSSPropertyID, const String& propertyName);

} // namespace WebCore
