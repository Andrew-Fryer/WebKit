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
#include "CSSOMSwiftInterop.h"

#include "CSSCustomIdentValue.h"
#include "CSSPrimitiveValue.h"
#include "CSSStringValue.h"
#include "CSSValueList.h"
#include "StylePrimitiveNumericTypes+DeprecatedCSSValueConversion.h"
#include <limits>

namespace WebCore {

// FIXME: Remove once WTF::HashMap, dynamicDowncast<CSSValue>, and Style::deprecatedToStyleFromCSSValue import directly into Swift.

CSSOMCounterStyleList cssomRegistryCounterStyles(const CSSCounterStyleRegistry& registry, bool isUserAgent)
{
    const auto& map = isUserAgent ? CSSCounterStyleRegistry::userAgentCounterStyles() : registry.m_authorCounterStyles;
    CSSOMCounterStyleList list;
    list.m_items.reserveInitialCapacity(map.size());
    for (auto& [name, counter] : map)
        list.m_items.append(counter.copyRef());
    return list;
}

RefPtr<CSSRegisteredCounterStyle> cssomRegistryFindCounterStyle(const CSSCounterStyleRegistry& registry, const AtomString& name, bool isUserAgent)
{
    return (isUserAgent ? CSSCounterStyleRegistry::userAgentCounterStyles() : registry.m_authorCounterStyles).get(name);
}

AtomString cssomCSSValueCustomIdent(const CSSValue& value)
{
    auto* ident = dynamicDowncast<CSSCustomIdentValue>(value);
    return ident ? ident->customIdent().value : AtomString();
}

String cssomCSSValueString(const CSSValue& value)
{
    auto* stringValue = dynamicDowncast<CSSStringValue>(value);
    return stringValue ? stringValue->string().value : String();
}

int32_t cssomCSSValueListCount(const CSSValue& value)
{
    auto* list = dynamicDowncast<CSSValueList>(value);
    return list ? static_cast<int32_t>(list->size()) : -1;
}

Ref<const CSSValue> cssomCSSValueListItemAt(const CSSValue& value, unsigned index)
{
    auto* list = dynamicDowncast<CSSValueList>(value);
    RELEASE_ASSERT(list && index < list->size());
    return (*list)[index];
}

int64_t cssomCSSValueInteger(const CSSValue& value, bool nonnegative)
{
    if (RefPtr primitive = dynamicDowncast<CSSPrimitiveValue>(value)) {
        if (nonnegative) {
            if (auto resolved = Style::deprecatedToStyleFromCSSValue<Style::Integer<CSS::Nonnegative, unsigned>>(*primitive))
                return static_cast<int64_t>(resolved->value);
        } else if (auto resolved = Style::deprecatedToStyleFromCSSValue<Style::Integer<>>(*primitive))
            return resolved->value;
    }
    return nonnegative ? -1 : std::numeric_limits<int64_t>::min();
}

} // namespace WebCore
