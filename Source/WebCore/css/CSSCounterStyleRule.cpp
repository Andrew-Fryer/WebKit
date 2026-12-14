/*
 * Copyright (C) 2021 Tyler Wilcock <twilco.o@protonmail.com>.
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
#include "CSSCounterStyleRule.h"

#include "CSSCounterStyleDescriptors.h"
#include "CSSOMSwiftInterop.h"
#include "CSSPropertyParser.h"
#include "CSSPropertyParserConsumer+CounterStyles.h"
#include "CSSStyleSheet.h"
#include "CSSTokenizer.h"
#include "WebCore-Swift.h"

namespace WebCore {

StyleRuleCounterStyle::StyleRuleCounterStyle(CSSCounterStyleDescriptors&& descriptors)
    : StyleRuleBase(StyleRuleType::CounterStyle)
    , m_descriptors(WTF::move(descriptors))
{
}

Ref<StyleRuleCounterStyle> StyleRuleCounterStyle::create(CSSCounterStyleDescriptors&& descriptors)
{
    return adoptRef(*new StyleRuleCounterStyle(WTF::move(descriptors)));
}

StyleRuleCounterStyle::~StyleRuleCounterStyle() = default;

Ref<CSSCounterStyleRule> CSSCounterStyleRule::create(StyleRuleCounterStyle& rule, CSSStyleSheet* sheet)
{
    return adoptRef(*new CSSCounterStyleRule(rule, sheet));
}

CSSCounterStyleRule::CSSCounterStyleRule(StyleRuleCounterStyle& counterStyleRule, CSSStyleSheet* parent)
    : CSSRule(parent)
    , m_counterStyleRule(counterStyleRule)
{
}

CSSCounterStyleRule::~CSSCounterStyleRule() = default;

void CSSCounterStyleRule::reattach(StyleRuleBase& rule)
{
    m_counterStyleRule = downcast<StyleRuleCounterStyle>(rule);
}

void CSSCounterStyleRule::setDescriptor(CSSPropertyID propertyID, const String& text)
{
    AtomString parsedName;
    RefPtr<CSSValue> parsedValue;
    if (propertyID == CSSPropertyID::Invalid) {
        auto tokenizer = CSSTokenizer(text);
        auto tokenRange = tokenizer.tokenRange();
        parsedName = CSSPropertyParserHelpers::consumeCounterStyleNameInPrelude(tokenRange);
        if (!parsedName)
            return;
    } else {
        parsedValue = CSSPropertyParser::parseCounterStyleDescriptor(propertyID, text, parserContext());
        if (!parsedValue)
            return;
    }
    CSSStyleSheet::RuleMutationScope mutationScope(this);
    WebCore::cssomPopulateCounterStyleDescriptors(propertyID, WTF::move(parsedName), nullptr, parsedValue.get(), mutableDescriptors());
}

// https://drafts.csswg.org/css-counter-styles-3/#dom-csscounterstylerule-name
void CSSCounterStyleRule::setName(const String& text)
{
    setDescriptor(CSSPropertyID::Invalid, text);
}

void CSSCounterStyleRule::setSystem(const String& text)
{
    setDescriptor(CSSPropertyID::System, text);
}

void CSSCounterStyleRule::setNegative(const String& text)
{
    setDescriptor(CSSPropertyID::Negative, text);
}

void CSSCounterStyleRule::setPrefix(const String& text)
{
    setDescriptor(CSSPropertyID::Prefix, text);
}

void CSSCounterStyleRule::setSuffix(const String& text)
{
    setDescriptor(CSSPropertyID::Suffix, text);
}

void CSSCounterStyleRule::setRange(const String& text)
{
    setDescriptor(CSSPropertyID::Range, text);
}

void CSSCounterStyleRule::setPad(const String& text)
{
    setDescriptor(CSSPropertyID::Pad, text);
}

void CSSCounterStyleRule::setFallback(const String& text)
{
    setDescriptor(CSSPropertyID::Fallback, text);
}

void CSSCounterStyleRule::setSymbols(const String& text)
{
    setDescriptor(CSSPropertyID::Symbols, text);
}

void CSSCounterStyleRule::setAdditiveSymbols(const String& text)
{
    setDescriptor(CSSPropertyID::AdditiveSymbols, text);
}

void CSSCounterStyleRule::setSpeakAs(const String&)
{
    // FIXME: @counter-style speak-as not supported (rdar://103019111).
}

} // namespace WebCore
