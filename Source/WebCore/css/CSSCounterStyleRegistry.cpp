/*
 * Copyright (C) 2023 Apple Inc. All rights reserved.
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
#include "CSSCounterStyleRegistry.h"

#include "CSSPrimitiveValue.h"
#include "CSSValuePair.h"
#include "StyleListStyleType.h"
#include "WebCore-Swift.h"
#include <wtf/NeverDestroyed.h>

namespace WebCore {

DEFINE_ALLOCATOR_WITH_HEAP_IDENTIFIER(CSSCounterStyleRegistry);

void CSSCounterStyleRegistry::resolveUserAgentReferences()
{
    CSSCounterStyleRegistry registry;
    WebCore::cssomResolveCounterStyleReferences(registry, true);
}

void CSSCounterStyleRegistry::resolveReferencesIfNeeded()
{
    if (!m_hasUnresolvedReferences)
        return;

    WebCore::cssomResolveCounterStyleReferences(*this, false);
    m_hasUnresolvedReferences = false;
}

void CSSCounterStyleRegistry::addCounterStyle(const CSSCounterStyleDescriptors& descriptors)
{
    m_hasUnresolvedReferences = true;
    m_authorCounterStyles.set(descriptors.m_name, CSSRegisteredCounterStyle::create(descriptors, false));
}

void CSSCounterStyleRegistry::addUserAgentCounterStyle(const CSSCounterStyleDescriptors& descriptors)
{
    userAgentCounterStyles().set(descriptors.m_name, CSSRegisteredCounterStyle::create(descriptors, true));
}

Ref<CSSRegisteredCounterStyle> CSSCounterStyleRegistry::decimalCounter()
{
    auto& userAgentCounters = userAgentCounterStyles();
    auto iterator = userAgentCounters.find("decimal"_s);

    // user agent counter style should always be populated with a counter named decimal if counter-style-at-rule is enabled
    ASSERT(iterator != userAgentCounters.end());
    return iterator->value.get();
}

// A valid map means that the search begins at the author counter style map, otherwise we skip the search to the UA counter styles.
Ref<CSSRegisteredCounterStyle> CSSCounterStyleRegistry::counterStyle(const AtomString& name, NamedCounterStyleMap* map)
{
    if (name.isEmpty())
        return decimalCounter();

    // If there is a map, the search starts from the given map.
    if (map) {
        if (RefPtr counter = map->get(name))
            return counter.releaseNonNull();
    }

    // If there was no map (called for user-agent references resolution), or the counter was not found in the given map, we search at the user-agent map.
    if (RefPtr userAgentCounter = userAgentCounterStyles().get(name))
        return userAgentCounter.releaseNonNull();

    return decimalCounter();
}

Ref<CSSRegisteredCounterStyle> CSSCounterStyleRegistry::resolvedCounterStyle(const Style::CounterStyle& style)
{
    return style.switchOn(
        [&](const Style::CustomIdent& name) -> Ref<CSSRegisteredCounterStyle> {
            resolveReferencesIfNeeded();
            return counterStyle(name.value, &m_authorCounterStyles);
        },
        [&](const Style::SymbolsFunction& symbolsFunction) -> Ref<CSSRegisteredCounterStyle> {
            return resolvedCounterStyle(symbolsFunction);
        }
    );
}

Ref<CSSRegisteredCounterStyle> CSSCounterStyleRegistry::resolvedCounterStyle(const Style::SymbolsFunction& symbolsFunction)
{
    for (auto& [cachedSymbolsFunction, cachedCounterStyle] : m_symbolsFunctionCounterStyles) {
        if (cachedSymbolsFunction == symbolsFunction)
            return cachedCounterStyle.copyRef();
    }

    Ref registeredCounterStyle = CSSRegisteredCounterStyle::create(symbolsFunction);
    m_symbolsFunctionCounterStyles.append({ symbolsFunction, registeredCounterStyle.copyRef() });
    return registeredCounterStyle;
}

NamedCounterStyleMap& CSSCounterStyleRegistry::userAgentCounterStyles()
{
    static NeverDestroyed<NamedCounterStyleMap> counters;
    return counters;
}

bool CSSCounterStyleRegistry::operator==(const CSSCounterStyleRegistry& other) const
{
    // Intentionally doesn't check m_hasUnresolvedReferences.
    return m_authorCounterStyles == other.m_authorCounterStyles;
}

void CSSCounterStyleRegistry::clearAuthorCounterStyles()
{
    if (m_authorCounterStyles.isEmpty() && m_symbolsFunctionCounterStyles.isEmpty())
        return;
    m_authorCounterStyles.clear();
    m_symbolsFunctionCounterStyles.clear();
    invalidate();
}

void CSSCounterStyleRegistry::invalidate()
{
    m_hasUnresolvedReferences = true;
}

} // namespace WebCore
