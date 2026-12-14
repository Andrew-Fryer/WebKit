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

#pragma once

#include "CSSRegisteredCounterStyle.h"
#include <wtf/Assertions.h>
#include <wtf/Forward.h>
#include <wtf/HashMap.h>
#include <wtf/Noncopyable.h>
#include <wtf/SwiftBridging.h>
#include <wtf/text/AtomStringHash.h>

namespace WebCore {

namespace Style {
struct CounterStyle;
}

class StyleRuleCounterStyle;
enum class CSSValueID : uint16_t;

using NamedCounterStyleMap = HashMap<AtomString, Ref<CSSRegisteredCounterStyle>>;
using SymbolsFunctionCounterStyleMap = Vector<std::pair<Style::SymbolsFunction, Ref<CSSRegisteredCounterStyle>>>;

struct CSSOMCounterStyleList;

DECLARE_ALLOCATOR_WITH_HEAP_IDENTIFIER(CSSCounterStyleRegistry);
class __attribute__((swift_attr("~Sendable"))) CSSCounterStyleRegistry {
    WTF_DEPRECATED_MAKE_FAST_ALLOCATED_WITH_HEAP_IDENTIFIER(CSSCounterStyleRegistry, CSSCounterStyleRegistry);
    WTF_MAKE_NONCOPYABLE(CSSCounterStyleRegistry);
public:
    SWIFT_UNSAFE CSSCounterStyleRegistry() = default;
    // FIXME: Remove once noncopyable C++ types without move constructors import as ~Copyable in Swift.
    [[noreturn]] CSSCounterStyleRegistry(CSSCounterStyleRegistry&&)
    {
        RELEASE_ASSERT_NOT_REACHED();
    }

    SWIFT_UNSAFE static Ref<CSSRegisteredCounterStyle> decimalCounter();

    WEBCORE_EXPORT Ref<CSSRegisteredCounterStyle> resolvedCounterStyle(const Style::CounterStyle&);
    Ref<CSSRegisteredCounterStyle> resolvedCounterStyle(const Style::SymbolsFunction&);
    WEBCORE_EXPORT void resolveReferencesIfNeeded();

    WEBCORE_EXPORT void addCounterStyle(const CSSCounterStyleDescriptors&);

    SWIFT_UNSAFE WEBCORE_EXPORT static void addUserAgentCounterStyle(const CSSCounterStyleDescriptors&);
    SWIFT_UNSAFE WEBCORE_EXPORT static void resolveUserAgentReferences();

    bool hasAuthorCounterStyles() const { return !m_authorCounterStyles.isEmpty(); }
    void clearAuthorCounterStyles();

    NODELETE bool operator==(const CSSCounterStyleRegistry&) const;

private:
    friend CSSOMCounterStyleList cssomRegistryCounterStyles(const CSSCounterStyleRegistry&, bool);
    friend RefPtr<CSSRegisteredCounterStyle> cssomRegistryFindCounterStyle(const CSSCounterStyleRegistry&, const AtomString&, bool);

    NODELETE static NamedCounterStyleMap& userAgentCounterStyles();

    static Ref<CSSRegisteredCounterStyle> counterStyle(const AtomString&, NamedCounterStyleMap* = nullptr);

    NODELETE void invalidate();

    NamedCounterStyleMap m_authorCounterStyles;
    SymbolsFunctionCounterStyleMap m_symbolsFunctionCounterStyles;
    bool m_hasUnresolvedReferences { true };
};

} // namespace WebCore
