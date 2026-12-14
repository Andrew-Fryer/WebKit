/*
 * Copyright (C) 1999 Lars Knoll (knoll@kde.org)
 * Copyright (C) 2003-2023 Apple Inc. All rights reserved.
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

#include "CSSSelectorList.h"
#include "MediaQuery.h"
#include "RuleData.h"
#include "RuleFeature.h"
#include "StyleRule.h"
#include <wtf/Forward.h>
#include <wtf/HashMap.h>
#include <wtf/ThreadSafeRefCounted.h>
#include <wtf/UniqueRef.h>
#include <wtf/text/AtomString.h>
#include <wtf/text/AtomStringHash.h>

namespace WebCore {

class CSSSelector;
class StyleSheetContents;
class StyleRuleFunction;
class StyleRulePositionTry;
class StyleRuleViewTransition;
#if ENABLE(SPATIAL_PORTAL)
class StyleRuleEnvironmentMap;
#endif

namespace MQ {
class MediaQueryEvaluator;
}

namespace Style {

class Resolver;
class RuleSet;
struct SwiftRuleSetHolder;

using CascadeLayerPriority = uint16_t;

struct RuleSetAndNegation {
    RefPtr<const RuleSet> ruleSet;
    IsNegation isNegation { IsNegation::No };
};
using InvalidationRuleSetVector = Vector<RuleSetAndNegation, 1>;

struct DynamicMediaQueryEvaluationChanges {
    enum class Type { InvalidateStyle, ResetStyle };
    Type type;
    InvalidationRuleSetVector invalidationRuleSets { };

    void append(DynamicMediaQueryEvaluationChanges&& other)
    {
        type = std::max(type, other.type);
        if (type == Type::ResetStyle)
            invalidationRuleSets.clear();
        else
            invalidationRuleSets.appendVector(WTF::move(other.invalidationRuleSets));
    };
};

class RuleSet : public ThreadSafeRefCounted<RuleSet> {
    WTF_MAKE_NONCOPYABLE(RuleSet);
public:
    static Ref<RuleSet> create() { return adoptRef(*new RuleSet); }

    ~RuleSet();

    NODELETE RefPtr<StyleRuleViewTransition> viewTransitionRule() const;
    void shrinkToFit();

    bool hasViewportDependentMediaQueries() const { return m_hasViewportDependentMediaQueries; }

    std::optional<DynamicMediaQueryEvaluationChanges> evaluateDynamicMediaQueryRules(const MQ::MediaQueryEvaluator&);

    const RuleFeatureSet& features() const LIFETIME_BOUND { return m_features; }

    unsigned ruleCount() const { return m_ruleCount; }
    SwiftRuleSetHolder& swiftHolder() const LIFETIME_BOUND { return m_swift.get(); }

    static constexpr auto cascadeLayerPriorityForPresentationalHints = std::numeric_limits<CascadeLayerPriority>::min();
    static constexpr auto cascadeLayerPriorityForUnlayered = std::numeric_limits<CascadeLayerPriority>::max();

    bool hasContainerQueries() const { return !m_containerQueries.isEmpty(); }

    bool hasScopeRules() const { return !m_scopeRules.isEmpty(); }

    const RefPtr<const StyleRulePositionTry> positionTryRuleForName(const AtomString&) const;

#if ENABLE(SPATIAL_PORTAL)
    NODELETE RefPtr<const StyleRuleEnvironmentMap> environmentMapRuleForName(const AtomString&) const;
#endif

private:
    friend class RuleSetBuilder;
    friend class PageRuleCollector;
    friend class ElementRuleCollector;
    friend struct ElementRuleCollectorFacade;
    friend class ScopeRuleSets;

    RuleSet();

    using CascadeLayerIdentifier = unsigned;
    using ContainerQueryIdentifier = unsigned;
    using ScopeRuleIdentifier = unsigned;

    void addPageRule(StyleRulePage&);
    void setViewTransitionRule(StyleRuleViewTransition&);

    struct ResolverMutatingRule {
        Ref<StyleRuleBase> rule;
        CascadeLayerIdentifier layerIdentifier;
    };

    struct CollectedMediaQueryChanges {
        bool requiredFullReset { false };
        Vector<size_t> changedQueryIndexes { };
        Vector<Vector<Ref<const StyleRule>>*> affectedRules { };
    };
    CollectedMediaQueryChanges evaluateDynamicMediaQueryRules(const MQ::MediaQueryEvaluator&, size_t startIndex);

    struct ScopeAndParent {
        Ref<const StyleRuleScope> scopeRule;
        ScopeRuleIdentifier parent;
    };

    struct ContainerQueryAndParent {
        Ref<const StyleRuleContainer> containerRule;
        ContainerQueryIdentifier parent;
    };
    Vector<Ref<const StyleRuleContainer>> containerQueryChainFor(ContainerQueryIdentifier) const;

    struct DynamicMediaQueryRules {
        Vector<Box<const MQ::MediaQueryList>> mediaQueries;
        Vector<size_t> affectedRulePositions;
        Vector<Ref<const StyleRule>> affectedRules;
        bool requiresFullReset { false };
        bool result { true };

        void shrinkToFit()
        {
            mediaQueries.shrinkToFit();
            affectedRulePositions.shrinkToFit();
            affectedRules.shrinkToFit();
        }
    };

    Vector<Ref<const StyleRule>> m_styleRules;
    Vector<Ref<StyleRulePage>> m_pageRules;
    RefPtr<StyleRuleViewTransition> m_viewTransitionRule;
    RuleFeatureSet m_features;
    Vector<DynamicMediaQueryRules> m_dynamicMediaQueryRules;
    HashMap<Vector<size_t>, Ref<const RuleSet>> m_mediaQueryInvalidationRuleSetCache;
    unsigned m_ruleCount { 0 };
    const UniqueRef<SwiftRuleSetHolder> m_swift;

    Vector<ResolverMutatingRule> m_resolverMutatingRulesInLayers;
    Vector<ContainerQueryAndParent> m_containerQueries;
    Vector<ScopeAndParent> m_scopeRules;

    HashMap<AtomString, Ref<const StyleRulePositionTry>> m_positionTryRules;

#if ENABLE(SPATIAL_PORTAL)
    HashMap<AtomString, Ref<const StyleRuleEnvironmentMap>> m_environmentMapRules;
#endif

    bool m_hasViewportDependentMediaQueries { false };
    bool m_isBuilding { false };
};

} // namespace Style
} // namespace WebCore
