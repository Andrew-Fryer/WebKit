/*
 * Copyright (C) 1999 Lars Knoll (knoll@kde.org)
 * Copyright (C) 2003, 2004, 2005, 2006, 2007, 2008, 2009, 2010, 2011, 2013, 2014 Apple Inc. All rights reserved.
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Library General Public
 * License as published by the Free Software Foundation; either
 * version 2 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Library General Public License for more details.
 *
 * You should have received a copy of the GNU Library General Public License
 * along with this library; see the file COPYING.LIB.  If not, write to
 * the Free Software Foundation, Inc., 51 Franklin Street, Fifth Floor,
 * Boston, MA 02110-1301, USA.
 *
 */

#pragma once

#include "MatchResult.h"
#include "MediaQueryEvaluator.h"
#include "PropertyAllowlist.h"
#include "PseudoElementRequest.h"
#include "RuleSet.h"
#include "SelectorChecker.h"
#include "StyleScopeOrdinal.h"
#include <memory>
#include <wtf/RefPtr.h>
#include <wtf/Vector.h>

namespace WebCore::Style {

class ScopeRuleSets;
struct ElementRuleCollectorFacade;
struct SelectorMatchingState;
enum class DeclarationOrigin : uint8_t;

class ElementRuleCollector {
public:
    ElementRuleCollector(const Element&, const ScopeRuleSets&, SelectorMatchingState*, SelectorChecker::Mode = SelectorChecker::Mode::ResolvingStyle);
    ElementRuleCollector(const Element&, Ref<const RuleSet>&& authorStyle, SelectorMatchingState*, SelectorChecker::Mode = SelectorChecker::Mode::ResolvingStyle);

    void setIncludeEmptyRules(bool value) { m_shouldIncludeEmptyRules = value; }

    void matchAllRules(bool matchAuthorAndUserStyles, bool includeSMILProperties);
    void matchUARules();
    void matchAuthorRules();
    void matchQuirkRules();
    void matchUserRules();

    bool matchesAnyAuthorRules();

    void setPseudoElementRequest(const std::optional<PseudoElementRequest>& request) { m_pseudoElementRequest = request; }
    void setMedium(const MQ::MediaQueryEvaluator& medium) { m_isPrintStyle = medium.isPrintMedia(); }


    NODELETE const MatchResult& matchResult() const;
    NODELETE Ref<MatchResult> releaseMatchResult();

    NODELETE const Vector<Ref<const StyleRule>>& matchedRuleList() const;

    EnumSet<PseudoElementType> matchedPseudoElements() const { return m_matchedPseudoElements; }
    PseudoElementBoxGeneration pseudoElementBoxGeneration() const { return m_pseudoElementBoxGeneration; }
    const Relations& styleRelations() const LIFETIME_BOUND { return m_styleRelations; }

    void addAuthorKeyframeRules(const StyleRuleKeyframe&);

private:
    friend struct ElementRuleCollectorFacade;

    uint32_t runCollector(uint8_t entryOp, bool matchAuthorAndUserStyles = false, bool includeSMILProperties = false);

    void addElementStyleProperties(const StyleProperties*, CascadeLayerPriority, IsCacheable = IsCacheable::Yes, FromStyleAttribute = FromStyleAttribute::No);
    void addElementInlineStyleProperties(bool includeSMILProperties);
    NODELETE Vector<MatchedProperties>& declarationsForOrigin(DeclarationOrigin);
    void addMatchedProperties(MatchedProperties&&, DeclarationOrigin);
    [[clang::noinline]] uint64_t facadeEvalOrCheckSlow(uint8_t op, const RuleSet*, const Element* scopeRoot, uint32_t arg0, uint32_t arg1, uint64_t arg2, Element*& outImplicitRoot, SelectorChecker::CheckingContext&);
    void facadeCommitStep(uint8_t op, const RuleSet*, uint32_t arg0, uint32_t arg1, int32_t arg2);

    const Element& element() const { return m_element.get(); }

    const Ref<const Element> m_element;
    const Ref<const RuleSet> m_authorStyle;
    const RefPtr<const RuleSet> m_userStyle;
    const RefPtr<const RuleSet> m_quirkStyle;
    const RefPtr<const RuleSet> m_userAgentMediaQueryStyle;
    const RefPtr<const RuleSet> m_dynamicViewTransitionsStyle;
    const ScopeRuleSets* m_scopeRuleSets { nullptr };
    SelectorMatchingState* m_selectorMatchingState;

    bool m_shouldIncludeEmptyRules { false };
    bool m_isPrintStyle { false };
    std::optional<PseudoElementRequest> m_pseudoElementRequest { };
    const SelectorChecker::Mode m_mode { SelectorChecker::Mode::ResolvingStyle };

    // Output.
    Vector<Ref<const StyleRule>> m_matchedRuleList;
    Ref<MatchResult> m_result;
    Relations m_styleRelations;
    EnumSet<PseudoElementType> m_matchedPseudoElements;
    PseudoElementBoxGeneration m_pseudoElementBoxGeneration { PseudoElementBoxGeneration::NoGeneratedContent };
};

}
