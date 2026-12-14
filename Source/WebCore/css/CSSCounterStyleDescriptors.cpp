/*
 * Copyright (C) 2022 Apple Inc. All rights reserved.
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
#include "CSSCounterStyleDescriptors.h"

#include "StyleProperties.h"
#include "WebCore-Swift.h"

namespace WebCore {

CSSCounterStyleDescriptors CSSCounterStyleDescriptors::create(AtomString name, Ref<StyleProperties>&& properties)
{
    CSSCounterStyleDescriptors descriptors;
    WebCore::cssomPopulateCounterStyleDescriptors(CSSPropertyID::Invalid, WTF::move(name), properties.ptr(), nullptr, descriptors);
    return descriptors;
}

CSSCounterStyleDescriptors CSSCounterStyleDescriptors::createForSymbolsFunction(System system, Vector<Symbol>&& symbols)
{
    // https://drafts.csswg.org/css-counter-styles-3/#funcdef-symbols
    // Defines an anonymous counter style with no name, a prefix of "" (empty string) and suffix of " "
    // (U+0020 SPACE), a range of auto, a fallback of decimal, a negative of "\2D" ("-" hyphen-minus),
    // a pad of 0 "", and a speak-as of auto.
    return {
        .m_name = { },
        .m_system = system,
        .m_negativeSymbols = { },
        .m_prefix = { },
        .m_suffix = { false, " "_s },
        .m_ranges = { },
        .m_pad = { },
        .m_fallbackName = "decimal"_s,
        .m_symbols = WTF::move(symbols),
        .m_additiveSymbols = { },
        .m_speakAs = SpeakAs::Auto,
        .m_extendsName = { },
        .m_fixedSystemFirstSymbolValue = 1,
        .m_explicitlySetDescriptors = { },
    };
}

bool CSSCounterStyleDescriptors::isValid() const
{
    return areSymbolsValidForSystem(m_system, m_symbols.size(), m_additiveSymbols.size());
}

} // namespace WebCore
