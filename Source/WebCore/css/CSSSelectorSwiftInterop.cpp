/*
 * Copyright (C) 1999-2003 Lars Knoll (knoll@kde.org)
 *           (C) 2004-2005 Allan Sandfeld Jensen (kde@carewolf.com)
 * Copyright (C) 2006, 2007 Nicholas Shanks (webkit@nickshanks.com)
 * Copyright (C) 2002-2026 Apple Inc. All rights reserved.
 * Copyright (C) 2007 Alexey Proskuryakov <ap@webkit.org>
 * Copyright (C) 2007, 2008 Eric Seidel <eric@webkit.org>
 * Copyright (C) 2008, 2009 Torch Mobile Inc. All rights reserved. (http://www.torchmobile.com/)
 * Copyright (c) 2011, Code Aurora Forum. All rights reserved.
 * Copyright (C) Research In Motion Limited 2011. All rights reserved.
 * Copyright (C) 2010 Google Inc. All rights reserved.
 * Copyright (C) 2012, 2013 Google Inc. All rights reserved.
 * Copyright (C) 2014 Yusuke Suzuki <utatane.tea@gmail.com>
 * Copyright (C) 2014 Dhi Aurrahman <diorahman@rockybars.com>
 * Copyright 2014-2017 The Chromium Authors. All rights reserved.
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
 */

#include "config.h"
#include "CSSSelectorSwiftInterop.h"

#include "AttributeChangeInvalidation.h"
#include "CSSContentValue.h"
#include "CSSCounterStyleRegistry.h"
#include "CSSCounterStyleRule.h"
#include "CSSCustomPropertyValue.h"
#include "CSSFontSelector.h"
#include "CSSKeyframeRule.h"
#include "CSSKeyframesRule.h"
#include "CSSKeywordValueInlines.h"
#include "CSSMarkup.h"
#include "CSSParserContext.h"
#include "CSSPositionTryRule.h"
#include "CSSPrimitiveNumericUnits.h"
#include "CSSRuleList.h"
#include "CSSSelectorInlines.h"
#include "CSSSelectorParser.h"
#include "CSSSelectorParserContext.h"
#include "CSSStyleRule.h"
#include "CSSStyleSheet.h"
#include "CSSSupportsParser.h"
#include "CSSToLengthConversionData.h"
#include "CSSTokenizer.h"
#include "CSSValueKeywords.h"
#include "CSSValueList.h"
#include "CSSViewTransitionRule.h"
#include "ChildChangeInvalidation.h"
#include "Chrome.h"
#include "ChromeClient.h"
#include "ClassChangeInvalidation.h"
#include "CommonAtomStrings.h"
#include "ComposedTreeAncestorIterator.h"
#include "ContainerNodeInlines.h"
#include "ContainerQuery.h"
#include "ContainerQueryEvaluator.h"
#include "ContainerQueryParser.h"
#include "CustomFunctionRegistry.h"
#include "DeclarationOrigin.h"
#include "DocumentInlines.h"
#include "DocumentPage.h"
#include "DocumentQuirks.h"
#include "ElementChildIteratorInlines.h"
#include "ElementInlines.h"
#include "ElementRareData.h"
#include "ElementRuleCollector.h"
#include "ElementTextDirection.h"
#include "ExtensionStyleSheets.h"
#include "FocusController.h"
#include "ForcedAccessibilityValue.h"
#include "FrameDestructionObserverInlines.h"
#include "FrameSelection.h"
#include "GenericMediaQuerySerialization.h"
#include "HTMLDetailsElement.h"
#include "HTMLDialogElement.h"
#include "HTMLElement.h"
#include "HTMLHeadingElement.h"
#include "HTMLImageElement.h"
#include "HTMLInputElement.h"
#include "HTMLMeterElement.h"
#include "HTMLOptionElement.h"
#include "HTMLSelectElement.h"
#include "HTMLSlotElement.h"
#include "HTMLTextFormControlElement.h"
#include "HasSelectorFilter.h"
#include "IdChangeInvalidation.h"
#include "IfConditionEvaluator.h"
#include "InspectorInstrumentation.h"
#include "LayoutSize.h"
#include "LocalFrameInlines.h"
#include "LocalFrameView.h"
#include "MediaQueryEvaluator.h"
#include "MediaQueryFeatures.h"
#include "MediaQueryParser.h"
#include "NodeRenderStyle.h"
#include "Page.h"
#include "PageRuleCollector.h"
#include "PlatformScreen.h"
#include "PseudoClassChangeInvalidation.h"
#include "RenderBoxInlines.h"
#include "RenderElementStyleInlines.h"
#include "RenderLayer.h"
#include "RenderLayerCompositor.h"
#include "RenderLayerScrollableArea.h"
#include "RenderView.h"
#include "RuleData.h"
#include "RuleFeature.h"
#include "RuleSet.h"
#include "RuleSetBuilder.h"
#include "SVGElement.h"
#include "Screen.h"
#include "ScreenProperties.h"
#include "ScriptController.h"
#include "SelectPopoverElement.h"
#include "SelectorChecker.h"
#include "CSSSubstitutionParser.h"
#include "SelectorCompiler.h"
#include "SelectorFilter.h"
#include "SelectorMatchingState.h"
#include "Settings.h"
#include "ShadowRoot.h"
#include "SpaceSplitString.h"
#include "StyleBuilder.h"
#include "StyleBuilderState.h"
#include "StyleComputedStyle+GettersInlines.h"
#include "StyleComputedStyleBase+GettersInlines.h"
#include "StyleCustomProperty.h"
#include "StyleCustomPropertyRegistry.h"
#include "StyleDocumentScope.h"
#include "StyleInvalidator.h"
#include "StyleLengthResolution.h"
#include "StylePropertiesInlines.h"
#include "StyleResolver.h"
#include "StyleRuleFunction.h"
#include "StyleRuleImport.h"
#include "StyleScope.h"
#include "StyleScopeOrdinal.h"
#include "StyleScopeRuleSets.h"
#include "StyleScrollbarState.h"
#include "StyleSheetContents.h"
#include "StyleZoomPrimitivesInlines.h"
#include "StyledElement.h"
#include "Text.h"
#include "Theme.h"
#include "TreeScopeInlines.h"
#include "TypedElementDescendantIteratorInlines.h"
#include "UserAgentParts.h"
#include "UserAgentStyle.h"
#include "ViewTransition.h"
#include "ViewTransitionTypeSet.h"
#include "ViewportSegments.h"
#include "WebCore-Swift.h"
#include <ranges>
#include <type_traits>
#include <wtf/ForbidHeapAllocation.h>
#include <wtf/Hasher.h>
#include <wtf/MainThread.h>
#include <wtf/NeverDestroyed.h>
#include <wtf/SetForScope.h>
#include <wtf/StdLibExtras.h>
#include <wtf/TZoneMallocInlines.h>
#include <wtf/text/StringBuilder.h>

#if ENABLE(APPLICATION_MANIFEST)
#include "ApplicationManifest.h"
#endif

#if ENABLE(APP_BOUND_DOMAINS)
#include "FrameLoader.h"
#include "LocalFrameLoaderClient.h"
#include <JavaScriptCore/ConsoleTypes.h>
#endif

#if ENABLE(ATTACHMENT_ELEMENT)
#include "HTMLAttachmentElement.h"
#endif

#if ENABLE(FULLSCREEN_API)
#include "DocumentFullscreen.h"
#include "DocumentOrShadowRootFullscreen.h"
#endif

#if ENABLE(MODEL_ELEMENT_IMMERSIVE)
#include "DocumentImmersive.h"
#include "HTMLModelElement.h"
#endif

#if ENABLE(VIDEO)
#include "ElementAncestorIteratorInlines.h"
#include "HTMLMediaElement.h"
#include "TextTrack.h"
#include "TextTrackCue.h"
#include "WebVTTElement.h"
#endif

#if ENABLE(PICTURE_IN_PICTURE_API)
#include "HTMLVideoElement.h"
#endif

#if ENABLE(SPATIAL_PORTAL)
#include "CSSEnvironmentMapRule.h"
#endif

namespace WebCore {

WEBCORE_EXPORT constinit detail::ElementCursorTable detail::g_cursorTable { };

namespace Style {

static uint32_t s_nextFrozenRuleSetId = 0;

struct SwiftRuleSetHolder {
    mutable WebCore::SwiftRuleSetObject impl { WebCore::SwiftRuleSetObject::init() };
    uint32_t frozenId { ++s_nextFrozenRuleSetId ? s_nextFrozenRuleSetId : ++s_nextFrozenRuleSetId }, disabledNonZero { 0 };
    Vector<uint64_t> disabledWords;
    mutable uint8_t shadowBucketMask { 0xFF };
    void setRuleEnabled(size_t pos, bool enabled) {
        size_t w = pos >> 6;
        if (w >= disabledWords.size() && enabled) return;
        while (disabledWords.size() <= w) disabledWords.append(0ull);
        uint64_t prev = disabledWords[w], next = enabled ? (prev & ~(1ull << (pos & 63))) : (prev | (1ull << (pos & 63)));
        if (prev != next) {
            disabledWords[w] = next;
            disabledNonZero += !!next - !!prev;
        }
    }
    WTF_MAKE_TZONE_ALLOCATED_INLINE(SwiftRuleSetHolder);
};

struct SwiftScopeRuleSetsHolder {
    WebCore::SwiftScopeRuleSetsObject impl { WebCore::SwiftScopeRuleSetsObject::init() };
    WebCore::SwiftCollectorSession collectorSession { WebCore::SwiftCollectorSession::init() };
    WebCore::SwiftInvalidationSession invalidationSession { WebCore::SwiftInvalidationSession::init() };
    bool collectorInUse { false }, invalidationInUse { false };
    WTF_MAKE_TZONE_ALLOCATED_INLINE(SwiftScopeRuleSetsHolder);
};

struct ContainerBindCacheEntry {
    const AtomStringImpl* nameImpl { nullptr };
    const Element* container { nullptr };
    const ComputedStyle *style { nullptr }, *parentStyle { nullptr };
    uint64_t bound { 0 };
    int32_t widthTicks { -1 }, heightTicks { -1 };
    float usedZoom { 1.0f };
    uint8_t reqFlags { 0 }, keyModeOrd { 0 }, valid { 0 };
};

struct SWIFT_NONSENDABLE ElementRuleCollectorState final : ElementRuleCollectorFacade {
    ElementRuleCollectorState(ElementRuleCollector& collector, const Element& elementRef, SelectorChecker::Mode mode, SwiftScopeRuleSetsHolder* h) : collector(collector), elementRef(elementRef), usePool(h && !h->collectorInUse), inUse(usePool ? h->collectorInUse : scratch, true), fallbackSession(usePool ? std::nullopt : std::optional { WebCore::SwiftCollectorSession::init() }), session(usePool ? h->collectorSession : *fallbackSession), jitContext(mode) { }
    ElementRuleCollector& collector;
    const Element& elementRef;
    const RuleSet* activeRuleSet { nullptr };
    Element* lastImplicitScopeRoot { nullptr };
    Vector<const RuleSet*, 8> visitedRuleSets;
    bool scratch { false }, usePool { false }, jitEnabled { false }, isQuirksMode { false };
    SetForScope<bool> inUse;
    std::optional<WebCore::SwiftCollectorSession> fallbackSession;
    WebCore::SwiftCollectorSession& session;
    SelectorChecker::CheckingContext jitContext;
    std::optional<SelectorChecker::CheckingContext> hasContext;
    std::array<ContainerBindCacheEntry, 2> cqCache { };
    uint8_t cqCacheNext { 0 };
    WTF_FORBID_HEAP_ALLOCATION;
};

struct SWIFT_NONSENDABLE QueryEvaluationState final : QueryEvaluationFacade {
    QueryEvaluationState(const Document* doc, WTF::String str0, WTF::String str1 = { }, const Element* el = nullptr, const ContainerQueryEvaluationState* cqEval = nullptr, const ComputedStyle* st = nullptr, const ComputedStyle* pst = nullptr, CQ::ContainerRequirements reqs = { }) : document(doc), strings { WTF::move(str0), WTF::move(str1) }, style(st), parentStyle(pst), container(el), cqReqs(reqs), cqEvalState(cqEval) { }
    QueryEvaluationState(Builder& b, const CSSParserContext& ctx, WTF::String str0) : document(&b.state().document()), strings { WTF::move(str0) }, style(&b.state().style()), parentStyle(b.state().parentStyleIfExists()), styleBuilder(&b), parserContext(&ctx) { }
    CheckedPtr<const Document> document;
    std::array<WTF::String, 3> strings;
    const ComputedStyle *style { nullptr }, *parentStyle { nullptr };
    Builder* styleBuilder { nullptr };
    const CSSParserContext* parserContext { nullptr };
    const Element* container { nullptr };
    CQ::ContainerRequirements cqReqs { };
    const ContainerQueryEvaluationState* cqEvalState { nullptr };
    bool inMediaSubquery { false };
    WTF_FORBID_HEAP_ALLOCATION;
};

} // namespace Style

struct SwiftActiveContext {
    SwiftInvalidationSession* invalidationSession { nullptr };
    std::array<const AtomString*, 5> atoms { };
    std::array<const SpaceSplitString*, 2> classes { };
    WTF_FORBID_HEAP_ALLOCATION;
};

struct MQEnvSnapshot {
    const Document* doc { nullptr };
    uint32_t baseFlags { 0 };
    int32_t widthTicks { 0 }, heightTicks { 0 };
    float scaleFactor { 1.0f };
};

static SwiftActiveContext s_swiftActiveContext;
static MQEnvSnapshot* s_activeMQSnapshot = nullptr;
static uint32_t s_compiledHasSelectorsEpoch = 1;
static bool s_invalidationStateDirty = false;

AtomString cssSwiftActiveAtom(uint8_t kind, uint32_t index) {
    RELEASE_ASSERT(isMainThread());
    return !kind ? ((index < s_swiftActiveContext.atoms.size() && s_swiftActiveContext.atoms[index]) ? *s_swiftActiveContext.atoms[index] : nullAtom()) : ((kind <= s_swiftActiveContext.classes.size() && s_swiftActiveContext.classes[kind - 1] && index < s_swiftActiveContext.classes[kind - 1]->size()) ? (*s_swiftActiveContext.classes[kind - 1])[index] : nullAtom());
}

uint32_t cssSwiftFillActiveClassKeys(uint8_t kind, [[clang::noescape]] std::span<uint64_t> out) {
    RELEASE_ASSERT(isMainThread());
    const auto* cls = (kind >= 1 && kind <= s_swiftActiveContext.classes.size()) ? s_swiftActiveContext.classes[kind - 1] : nullptr;
    uint32_t total = cls ? static_cast<uint32_t>(cls->size()) : 0, n = static_cast<uint32_t>(std::min<size_t>(total, out.size()));
    for (uint32_t i = 0; i < n; ++i) out[i] = std::bit_cast<uintptr_t>((*cls)[i].impl());
    return total;
}

struct SWIFT_NONSENDABLE SelectorCheckingState final : SelectorCheckingFacade {
    explicit SelectorCheckingState(SelectorChecker::CheckingContext& context) : context(context) { }
    SelectorChecker::CheckingContext& context;
    std::optional<SelectorChecker::CheckingContext> hasContext;
    WTF_FORBID_HEAP_ALLOCATION;
};

static_assert(isCSSSelectorSwiftFacade<SelectorCheckingFacade> && isCSSSelectorSwiftFacade<CSSStringBuilderFacade> && isCSSSelectorSwiftFacade<Style::ElementRuleCollectorFacade> && isCSSSelectorSwiftFacade<Style::QueryEvaluationFacade>);

static uint64_t packScrollbarState(const std::optional<StyleScrollbarState>& sb) {
    return sb ? (1ull | (sb->enabled ? 2ull : 0) | (sb->scrollCornerIsVisible ? 4ull : 0) | (sb->orientation == ScrollbarOrientation::Vertical ? 8ull : 0) | ((static_cast<uint64_t>(sb->buttonsPlacement) & 0xFull) << 4) | (static_cast<uint64_t>(sb->scrollbarPart & 0xFFFFu) << 16) | (static_cast<uint64_t>(sb->hoveredPart & 0xFFFFu) << 32) | (static_cast<uint64_t>(sb->pressedPart & 0xFFFFu) << 48)) : 0;
}

static HasArgumentCacheSlot& ensureHasSlotReady(const CSSSelectorListStorage& sublist, uint32_t subStart) {
    auto& slot = sublist.ensureHasArgumentSlot(subStart, s_compiledHasSelectorsEpoch);
    if (uint32_t meta = !std::exchange(slot.initialized, true) ? cssSelectorStorageQuery(sublist.mutableSelf(), 13, subStart) : 0) {
        slot.traversalKind = static_cast<uint8_t>((meta >> 2) & 3u);
        slot.relationAndFlags = static_cast<uint8_t>(meta & 3u);
        slot.filterKey = cssSelectorStorageQuery(sublist.mutableSelf(), 4, subStart);
    }
    return slot;
}

static uint8_t runHasCacheOrFilterOp(Style::SelectorMatchingState* ms, ElementCursor el, const CSSSelectorListStorage& sublist, uint32_t subStart, uint8_t op, uint8_t code) {
    const auto* p = el.targetElement();
    if (!ms || !p || subStart >= sublist.recordCount()) return 0;
    if (op == 1) {
        ms->hasPseudoClassMatchCache.set(Style::makeHasPseudoClassCacheKey(*p, sublist.records()[subStart]), static_cast<Style::HasPseudoClassMatch>(code));
        return 0;
    }
    if (!op)
        return std::to_underlying(ms->hasPseudoClassMatchCache.get(Style::makeHasPseudoClassCacheKey(*p, sublist.records()[subStart])));
    auto addRes = ms->hasPseudoClassSelectorFilters.add(Style::makeHasPseudoClassFilterKey(*p, op == 2 ? Style::HasSelectorFilter::Type::Children : Style::HasSelectorFilter::Type::Descendants), nullptr);
    if (!addRes.isNewEntry && !addRes.iterator->value) addRes.iterator->value = makeUnique<Style::HasSelectorFilter>(*p, op == 2 ? Style::HasSelectorFilter::Type::Children : Style::HasSelectorFilter::Type::Descendants);
    return (!addRes.isNewEntry && addRes.iterator->value->reject(ensureHasSlotReady(sublist, subStart).filterKey)) ? 1 : 0;
}

#if ENABLE(CSS_SELECTOR_JIT)
static CompiledSelector* ensureCompiledHasSlot(const CSSSelectorListStorage& sublist, uint32_t subStart, uint8_t purpose = 1) {
    auto& slot = purpose == 1 ? ensureHasSlotReady(sublist, subStart) : sublist.ensureHasArgumentSlot(subStart, s_compiledHasSelectorsEpoch);
    if (purpose == 1 && !(slot.relationAndFlags & 2u)) return nullptr;
    if (slot.compiledPurpose != purpose && subStart < sublist.recordCount()) {
        slot.compiledSelector = makeUnique<CompiledSelector>();
        SelectorCompiler::compileSelector(*slot.compiledSelector, sublist.ensureSelectors()[subStart], SelectorCompiler::SelectorContext::RuleCollector, purpose == 1 ? SelectorCompiler::SelectorPurpose::HasArgument : SelectorCompiler::SelectorPurpose::Normal);
        slot.compiledPurpose = purpose;
    }
    return (slot.compiledSelector && (slot.compiledSelector->status == SelectorCompilationStatus::SimpleSelectorChecker || slot.compiledSelector->status == SelectorCompilationStatus::SelectorCheckerWithCheckingContext)) ? slot.compiledSelector.get() : nullptr;
}
#endif

static int8_t evalHasArgumentFast(Style::SelectorMatchingState* ms, const ContainerNode* ctxScope, ElementCursor scopeEl, ElementCursor scopeRoot, const CSSSelectorListStorage& sublist, uint32_t subStart, uint64_t flags, SelectorChecker::Mode mode, bool matchesAllHasScopes, Style::ScopeOrdinal scopeOrdinal, Style::Relations* outRelations, std::optional<SelectorChecker::CheckingContext>* reusableHasCtx = nullptr) {
    const auto* el = scopeEl.targetElement();
    if (!el || subStart >= sublist.recordCount()) return 0;
    auto& slot = ensureHasSlotReady(sublist, subStart);
    bool shadow = (flags & 2u) && el->shadowRoot();
    if (slot.traversalKind <= 1 ? !(shadow ? ElementTraversal::firstChild(*el->shadowRoot()) : ElementTraversal::firstChild(*el)) : (shadow || !ElementTraversal::nextSibling(*el))) return 0;
    const auto& keyRec = sublist.records()[subStart];
    if (ms) {
        auto cached = ms->hasPseudoClassMatchCache.get(Style::makeHasPseudoClassCacheKey(*el, keyRec));
        if (cached != Style::HasPseudoClassMatch::None) return cached == Style::HasPseudoClassMatch::Matches ? 1 : 0;
        if (!shadow && slot.traversalKind <= 1 && runHasCacheOrFilterOp(ms, scopeEl, sublist, subStart, slot.traversalKind + 2, 0)) {
            ms->hasPseudoClassMatchCache.add(Style::makeHasPseudoClassCacheKey(*el, keyRec), slot.traversalKind == 1 ? Style::HasPseudoClassMatch::FailsSubtree : Style::HasPseudoClassMatch::Fails);
            return 0;
        }
        const auto* anc = (!shadow && slot.traversalKind == 1) ? el->parentElement() : nullptr;
        for (; anc; anc = anc->parentElement()) if (ms->hasPseudoClassMatchCache.get(Style::makeHasPseudoClassCacheKey(*anc, keyRec)) == Style::HasPseudoClassMatch::FailsSubtree) return 0;
    }
#if ENABLE(CSS_SELECTOR_JIT)
    auto* compiled = (!shadow && el->document().settings().cssSelectorJITCompilerEnabled()) ? ensureCompiledHasSlot(sublist, subStart) : nullptr;
    if (!compiled) {
        const auto recs = sublist.records();
        uint32_t endComp = subStart;
        while (endComp < recs.size() && !(recs[endComp].flags & CSSSelectorRecord::FlagIsFirstInComplex) && recs[endComp].relation == std::to_underlying(CSSSelector::Relation::Subselector)) ++endComp;
        uint8_t rel = (!shadow && endComp + 1 < recs.size() && recs[endComp + 1].match == std::to_underlying(CSSSelector::Match::HasScope) && (recs[endComp + 1].flags & CSSSelectorRecord::FlagIsFirstInComplex)) ? recs[endComp].relation : 0xFFu;
        bool isDesc = rel == std::to_underlying(CSSSelector::Relation::DescendantSpace), isChild = rel == std::to_underlying(CSSSelector::Relation::Child), isDirAdj = rel == std::to_underlying(CSSSelector::Relation::DirectAdjacent), isIndAdj = rel == std::to_underlying(CSSSelector::Relation::IndirectAdjacent);
        if (!isDesc && !isChild && !isDirAdj && !isIndAdj) return -1;
        bool inQuirks = el->document().inQuirksMode(), allowStateful = mode != SelectorChecker::Mode::ResolvingStyle, matched = false;
        const Element* cur = (isDesc || isChild) ? ElementTraversal::firstChild(*el) : ElementTraversal::nextSibling(*el);
        while (cur && !matched) {
            int8_t r = elementMatchesRightmostCompoundFast(*cur, sublist, inQuirks, subStart, nullptr, 0, allowStateful, true, true);
            if (r < 0) return -1;
            if (!(matched = r == 1)) cur = isDirAdj ? nullptr : (!isDesc ? ElementTraversal::nextSibling(*cur) : ((ms && ElementTraversal::firstChild(*cur) && ms->hasPseudoClassMatchCache.get(Style::makeHasPseudoClassCacheKey(*cur, keyRec)) == Style::HasPseudoClassMatch::FailsSubtree) ? ElementTraversal::nextSkippingChildren(*cur, el) : ElementTraversal::next(*cur, el)));
        }
        if (matched && mode == SelectorChecker::Mode::ResolvingStyle && outRelations && (isDirAdj || isIndAdj) && el->parentElement()) outRelations->append({ *el->parentElement(), Style::Relation::AffectedByHasWithAdjacentSiblingRelationship });
        if (ms) ms->hasPseudoClassMatchCache.add(Style::makeHasPseudoClassCacheKey(*el, keyRec), matched ? Style::HasPseudoClassMatch::Matches : ((isDirAdj || isIndAdj) ? Style::HasPseudoClassMatch::Fails : Style::HasPseudoClassMatch::FailsSubtree));
        return matched ? 1 : 0;
    }
    bool simple = compiled->status == SelectorCompilationStatus::SimpleSelectorChecker && !(flags & 1u), matchedInsideScope = false, matched = false;
    std::optional<SelectorChecker::CheckingContext> localCtx;
    auto& hasCtx = reusableHasCtx ? (*reusableHasCtx ? **reusableHasCtx : reusableHasCtx->emplace(SelectorChecker::Mode::ResolvingStyle)) : localCtx.emplace(SelectorChecker::Mode::ResolvingStyle);
    hasCtx.styleRelations.shrink(0);
    hasCtx.publicPseudoElements = { };
    hasCtx.scope = scopeRoot.targetElement() ? static_cast<const ContainerNode*>(scopeRoot.targetElement()) : ((flags & 4u) ? static_cast<const ContainerNode*>(&el->document()) : ctxScope);
    hasCtx.hasScope = el;
    hasCtx.disallowHasPseudoClass = true;
    hasCtx.matchesAllHasScopes = matchesAllHasScopes;
    hasCtx.styleScopeOrdinal = scopeOrdinal;
    const auto* top = slot.traversalKind <= 1 ? ElementTraversal::firstChild(*el) : ElementTraversal::nextSibling(*el);
    while (top && !matched) {
        const ContainerNode* root = slot.traversalKind == 1 ? static_cast<const ContainerNode*>(el) : (slot.traversalKind == 3 ? static_cast<const ContainerNode*>(top) : nullptr);
        const auto* cur = slot.traversalKind == 3 ? ElementTraversal::firstChild(*root) : top;
        while (cur && !matched) {
            compiled->wasUsed();
            hasCtx.matchedInsideScope = false;
            unsigned spec = 0;
            matched = simple ? SelectorCompiler::ruleCollectorSimpleSelectorChecker(*compiled, cur, &spec) : SelectorCompiler::ruleCollectorSelectorCheckerWithCheckingContext(*compiled, cur, &hasCtx, &spec);
            matchedInsideScope |= hasCtx.matchedInsideScope;
            cur = (!root || matched) ? nullptr : ((ms && ElementTraversal::firstChild(*cur) && ms->hasPseudoClassMatchCache.get(Style::makeHasPseudoClassCacheKey(*cur, keyRec)) == Style::HasPseudoClassMatch::FailsSubtree) ? ElementTraversal::nextSkippingChildren(*cur, root) : ElementTraversal::next(*cur, root));
        }
        top = slot.traversalKind == 1 ? nullptr : ElementTraversal::nextSibling(*top);
    }
    if (ms) ms->hasPseudoClassMatchCache.add(Style::makeHasPseudoClassCacheKey(*el, keyRec), matched ? Style::HasPseudoClassMatch::Matches : (matchedInsideScope ? Style::HasPseudoClassMatch::Fails : Style::HasPseudoClassMatch::FailsSubtree));
    if (mode == SelectorChecker::Mode::ResolvingStyle && outRelations && !simple)
        for (const auto& r : hasCtx.styleRelations) {
            if (r.type == Style::Relation::ChildrenAffectedByForwardPositionalRules || r.type == Style::Relation::DescendantsAffectedByForwardPositionalRules || r.type == Style::Relation::ChildrenAffectedByBackwardPositionalRules || r.type == Style::Relation::DescendantsAffectedByBackwardPositionalRules || r.type == Style::Relation::ChildrenAffectedByFirstChildRules || r.type == Style::Relation::ChildrenAffectedByLastChildRules || r.type == Style::Relation::AffectedByEmpty) outRelations->append((r.type == Style::Relation::ChildrenAffectedByForwardPositionalRules || r.type == Style::Relation::DescendantsAffectedByForwardPositionalRules) ? Style::Relation { *r.element, Style::Relation::AffectedByHasWithForwardSiblingRelationship } : ((r.type == Style::Relation::ChildrenAffectedByBackwardPositionalRules || r.type == Style::Relation::DescendantsAffectedByBackwardPositionalRules) ? Style::Relation { *r.element, Style::Relation::AffectedByHasWithBackwardSiblingRelationship } : r));
            else if ((r.type == Style::Relation::AffectedByPreviousSibling || r.type == Style::Relation::AffectsNextSibling || r.type == Style::Relation::DescendantsAffectedByPreviousSibling) && r.element->parentElement()) outRelations->append({ *r.element->parentElement(), r.type == Style::Relation::DescendantsAffectedByPreviousSibling ? Style::Relation::AffectedByHasWithForwardSiblingRelationship : Style::Relation::AffectedByHasWithAdjacentSiblingRelationship });
        }
    return matched ? 1 : 0;
#else
    return -1;
#endif
}

static uint64_t dispatchCommonMatchOp(Style::Relations& relations, Style::SelectorMatchingState* ms, ElementCursor a, const CSSSelectorListStorage* sublist, uint32_t arg, uint8_t op) {
    if (op == 2) return (a.targetElement() && (arg >> 8) <= Style::Relation::AffectedByHasWithAdjacentSiblingRelationship) ? (relations.append(Style::Relation { *a.targetElement(), static_cast<Style::Relation::Type>(arg >> 8), static_cast<uint8_t>(arg) }), 0ull) : 0ull;
    return sublist ? runHasCacheOrFilterOp(ms, a, *sublist, arg, (op - 8u) & 3u, (op - 8u) >> 2) : 0;
}

uint64_t SelectorCheckingFacade::checkOp(ElementCursor a, ElementCursor, const CSSSelectorListStorage* sublist, uint32_t arg, uint8_t op, const AtomString& name) {
    auto& c = static_cast<SelectorCheckingState&>(*this).context;
    if (op & 0x80u) {
        if (op & 1u)
            c.publicPseudoElements = EnumSet<PseudoElementType>::fromRaw(arg);
        c.matchedInsideScope |= static_cast<bool>(op & 2u);
        c.scopingRootMatchesVisited |= static_cast<bool>(op & 4u);
        return 0;
    }
    return (op == 1 || op == 3) ? (op == 1 ? packScrollbarState(c.scrollbarState) : (a.targetElement() && (arg <= 3 ? (arg <= 1 ? (c.scope.get() == (!arg ? static_cast<const ContainerNode*>(a.targetElement()) : &a.targetElement()->treeScope().rootNode())) : (arg == 2 ? (c.scope.get() == a.targetElement()->parentNode()) : (c.hasScope.get() == a.targetElement()))) : c.classList.contains(name)))) : dispatchCommonMatchOp(c.styleRelations, c.selectorMatchingState, a, sublist, arg, op);
}

int8_t SelectorCheckingFacade::runHasArgumentFast(ElementCursor element, ElementCursor scopeRoot, const CSSSelectorListStorage& sublist, uint32_t subStart, uint32_t, uint64_t flags) {
    return evalHasArgumentFast(static_cast<SelectorCheckingState&>(*this).context.selectorMatchingState, static_cast<SelectorCheckingState&>(*this).context.scope.get(), element, scopeRoot, sublist, subStart, flags, static_cast<SelectorCheckingState&>(*this).context.resolvingMode, static_cast<SelectorCheckingState&>(*this).context.matchesAllHasScopes, static_cast<SelectorCheckingState&>(*this).context.styleScopeOrdinal, &static_cast<SelectorCheckingState&>(*this).context.styleRelations, &static_cast<SelectorCheckingState&>(*this).hasContext);
}

AtomString SelectorCheckingFacade::requestedPseudoName() const {
    return static_cast<const SelectorCheckingState&>(*this).context.requestedPseudoElement() ? static_cast<const SelectorCheckingState&>(*this).context.requestedPseudoElement()->nameOrPart : nullAtom();
}

void CSSStringBuilderFacade::appendASCII(uint64_t packed) {
    auto& b = static_cast<CSSStringBuilderState&>(*this).builder;
    if (!(packed >> 56)) return packed < 0x100u ? b.append(static_cast<Latin1Character>(packed)) : b.append(static_cast<char16_t>(packed));
    std::array<Latin1Character, 7> buf { static_cast<Latin1Character>(packed), static_cast<Latin1Character>(packed >> 8), static_cast<Latin1Character>(packed >> 16), static_cast<Latin1Character>(packed >> 24), static_cast<Latin1Character>(packed >> 32), static_cast<Latin1Character>(packed >> 40), static_cast<Latin1Character>(packed >> 48) };
    b.append(std::span<const Latin1Character> { buf }.first(packed >> 56));
}

void CSSStringBuilderFacade::appendOutput(uint64_t packed, const AtomString& identifier) {
    if (identifier.isNull()) return appendASCII(packed);
    return packed ? static_cast<CSSStringBuilderState&>(*this).builder.append(identifier) : serializeIdentifier(static_cast<CSSStringBuilderState&>(*this).builder, identifier);
}

void CSSStringBuilderFacade::appendCompiledOp(const MQ::CompiledQueryOp& op) {
    auto& ops = static_cast<CSSStringBuilderState&>(*this).pendingCompiledOps;
    if (ops.isEmpty())
        ops.reserveInitialCapacity(2);
    ops.append(op);
}

WTF::String CSSStringBuilderFacade::queryStep(uint64_t packedMeta, uint32_t totalCount, const AtomString& nameOrType) {
    auto& s = static_cast<CSSStringBuilderState&>(*this);
    if (totalCount == UINT32_MAX) return (!s.inputText.isNull() || s.tokens.empty()) ? s.inputText : CSSParserTokenRange(s.tokens).serialize(CSSParserToken::SerializationMode::CustomProperty);
    auto ops = std::exchange(s.pendingCompiledOps, { });
    String text = (s.builder.isEmpty() && !ops.isEmpty()) ? String { } : s.builder.toString();
    s.builder.clear();
    if (s.mqList) {
        uint8_t dynDeps = (packedMeta & 4) ? static_cast<uint8_t>(0x80u | ((!ops.isEmpty() ? (packedMeta >> 8) : (packedMeta >> 3)) & 7u)) : 0x80u;
        s.mqList->append(MQ::MediaQuery { (packedMeta & 3) ? Markable<MQ::Prefix> { (packedMeta & 3) == 1 ? MQ::Prefix::Not : MQ::Prefix::Only } : Markable<MQ::Prefix> { }, dynDeps, nameOrType, (packedMeta & 4) ? Markable<MQ::Condition, MQ::ConditionMarkableTraits> { MQ::Condition { WTF::move(text), static_cast<uint8_t>(s.mode & 7u), dynDeps, static_cast<uint16_t>(packedMeta >> 8), static_cast<uint32_t>(packedMeta >> 32), WTF::move(ops) } } : Markable<MQ::Condition, MQ::ConditionMarkableTraits> { } });
    } else if (s.cqList) s.cqList->append(CQ::ContainerCondition { nameOrType, MQ::Condition { WTF::move(text), static_cast<uint8_t>(s.mode & 3u), static_cast<uint8_t>(!ops.isEmpty() ? (0x80u | ((packedMeta >> 8) & 7u)) : 0u), static_cast<uint16_t>(packedMeta >> 8), static_cast<uint32_t>(packedMeta >> 32), WTF::move(ops) }, { OptionSet<CQ::Axis>::fromRaw(packedMeta & 0x0F), static_cast<bool>(packedMeta & 0x20) }, (packedMeta & 0x40) ? CQ::ContainsUnknownFeature::Yes : CQ::ContainsUnknownFeature::No });
    return emptyString();
}

WTF::AtomString CSSStringBuilderFacade::tokenRangeAtom(uint32_t start, uint32_t end, uint8_t mode) const {
    const auto& t = static_cast<const CSSStringBuilderState&>(*this).tokens;
    if (mode <= 3) return !mode ? ((start <= end && end <= t.size()) ? AtomString { CSSParserTokenRange(t.subspan(start, end - start)).serialize(CSSParserToken::SerializationMode::CustomProperty) } : nullAtom()) : (mode == 1 ? screenAtom() : (mode == 2 ? printAtom() : allAtom()));
    return (start < t.size() && (t[start].type() == IdentToken || t[start].type() == StringToken || t[start].type() == FunctionToken) && !t[start].value().isNull()) ? (mode == 4 ? t[start].value().convertToASCIILowercaseAtom() : t[start].value().toAtomString()) : nullAtom();
}

uint32_t elementSelectorQueryUInt32(const Element& element, uint8_t kind, const AtomString& arg) {
    if (kind >= 20) {
        auto* vt = element.document().activeViewTransition();
        return kind == 25 ? (Style::Scope::forNode(element).substitutionAttribute(arg) ? (*Style::Scope::forNode(element).substitutionAttribute(arg) == Style::AttributeAffectsShadowTree::Yes ? 2u : 1u) : 0u) : (kind == 20 ? (element.hasCustomState(arg) ? 1 : 0) : (kind == 23 ? (element.containingShadowRoot() ? element.containingShadowRoot()->partMappings().get(arg).size() : 0) : (kind == 21 ? ((vt && vt->types().hasType(arg)) ? 1 : 0) : ((&element == element.document().documentElement() ? 1u : 0) | ((vt && vt->namedElements().size() == 1) ? 2u : 0) | ((kind == 22 && vt && vt->namedElements().find(arg)) ? (4u | (vt->namedElements().find(arg)->oldImage ? 8u : 0) | (vt->namedElements().find(arg)->newElement ? 16u : 0)) : 0)))));
    }
    if (kind >= 15) {
        if (kind > 15) RELEASE_ASSERT(isMainThread());
        auto* scope = kind == 16 ? (element.containingShadowRoot() ? &element.containingShadowRoot()->styleScope() : &element.document().styleScope()) : (element.shadowRoot() ? &element.shadowRoot()->styleScope() : nullptr);
        if (kind == 15 || !s_swiftActiveContext.invalidationSession || !scope) return kind == 15 ? (static_cast<uint32_t>(element.styleValidity()) | (is<HTMLSlotElement>(element) ? 8u : 0) | ((element.existingComputedStyle() && element.existingComputedStyle()->firstChildState()) ? 16u : 0) | ((element.existingComputedStyle() && element.existingComputedStyle()->lastChildState()) ? 32u : 0) | ((element.shadowRoot() && element.shadowRoot()->isUserAgentShadowRoot()) ? 64u : 0) | ((element.shadowRoot() && !element.shadowRoot()->partMappings().isEmpty()) ? 128u : 0) | (element.isMediaElement() ? 256u : 0) | (element.existingComputedStyle() ? 512u : 0)) : 0u;
        return s_swiftActiveContext.invalidationSession->bindResolvedScope(protect(*scope)->resolver().ruleSets().swiftHolder().impl), 1u;
    }
    if (kind == 14) {
        const auto* n = element.firstChild();
        while (n && !n->isElementNode() && (!is<Text>(*n) || downcast<Text>(*n).data().isEmpty())) n = n->nextSibling();
        return n ? 0u : 1u;
    }
    if (kind == 6 || kind == 7) {
        auto* inp = dynamicDowncast<HTMLInputElement>(element);
        if (kind == 6) return (is<HTMLElement>(element) ? (32u | (downcast<HTMLElement>(element).isActuallyDisabled() ? 64u : 0) | (downcast<HTMLElement>(element).canBeActuallyDisabled() ? 128u : 0)) : 0) | (inp ? ((inp->autofilled() ? 1u : 0) | (inp->hasAutofillStrongPasswordButton() ? 2u : 0) | (inp->autofilledAndViewable() ? 4u : 0) | (inp->autofilledAndObscured() ? 8u : 0) | (inp->matchesCheckedPseudoClass() ? 256u : 0)) : ((is<HTMLOptionElement>(element) && downcast<HTMLOptionElement>(element).selected(AllowStyleInvalidation::No)) ? 256u : 0));
        auto* dlg = dynamicDowncast<HTMLDialogElement>(element);
        auto* sel = dynamicDowncast<HTMLSelectElement>(element);
        return (element.matchesIndeterminatePseudoClass() ? 1u : 0) | (element.matchesUserInvalidPseudoClass() ? 2u : 0) | (element.matchesUserValidPseudoClass() ? 4u : 0) | (element.isPopoverShowing() ? 32u : 0) | (is<SelectPopoverElement>(element) ? 2048u : 0) | ((!dlg && ((is<HTMLDetailsElement>(element) && downcast<HTMLDetailsElement>(element).isOpen()) || (inp && inp->isPresentingAttachedView()))) ? 64u : 0) | (dlg ? (8u | (dlg->isModal() ? 16u : 0) | (dlg->isOpen() ? 64u : 0)) : 0) | (sel ? ((sel->isOpen() ? 64u : 0) | (sel->usesMenuList() ? 1024u : 0) | (sel->preferredSize() == 1 ? 4096u : 0)) : 0) | (is<HTMLMeterElement>(element) ? (128u | ((downcast<HTMLMeterElement>(element).gaugeRegion() == HTMLMeterElement::GaugeRegion::Optimum ? 0u : (downcast<HTMLMeterElement>(element).gaugeRegion() == HTMLMeterElement::GaugeRegion::Suboptimal ? 1u : 2u)) << 8)) : 0);
    }
    if (kind == 9) return 0u
#if ENABLE(FULLSCREEN_API)
            | (element.hasFullscreenFlag() ? 1u : 0) | ((element.shadowRoot() && DocumentOrShadowRootFullscreen::fullscreenElement(protect(element.document())) == &element) ? 2u : 0) | (element.document().fullscreenIfExists() && element.document().fullscreenIfExists()->fullscreenElement() ? 8u : 0) | (element.document().fullscreenIfExists() && element.document().fullscreenIfExists()->fullscreenElement() == &element ? (4u | (element.document().fullscreenIfExists()->isAnimatingFullscreen() ? 16u : 0)) : 0)
#if ENABLE(VIDEO)
            | ((element.document().fullscreenIfExists() && element.document().fullscreenIfExists()->fullscreenElement() == &element && is<HTMLMediaElement>(element) && downcast<HTMLMediaElement>(element).fullscreenMode() == HTMLMediaElementEnums::VideoFullscreenModeInWindow) ? 32u : 0)
#endif
#endif
#if ENABLE(PICTURE_IN_PICTURE_API)
            | ((is<HTMLVideoElement>(element) && protect(element.document())->pictureInPictureElement() == &element) ? 64u : 0)
#endif
#if ENABLE(MODEL_ELEMENT_IMMERSIVE)
            | (((is<HTMLModelElement>(element) || is<HTMLImageElement>(element)) && element.document().immersiveIfExists() && element.document().immersiveIfExists()->immersiveElement() && &element.document().immersiveIfExists()->immersiveElement()->asHTMLElement() == &element) ? 128u : 0)
#endif
            ;
    return kind <= 5 ? (kind <= 4 ? (kind == 1 ? element.childIndex() : (kind == 2 ? (is<HTMLHeadingElement>(element) ? downcast<HTMLHeadingElement>(element).level() : 0) : (kind == 3 ? (element.effectiveTextDirection() == TextDirection::LTR ? 1 : 2) : element.partNames().size()))) : ((element.isDefinedCustomElement() ? 1u : 0) | (element.isUncustomizedCustomElement() ? 2u : 0) | (element.document().isHTMLDocument() ? 4u : 0) | (element.document().isMediaDocument() ? 8u : 0) | ((element.document().page() && !element.document().page()->focusController().isActive()) ? 16u : 0) | (element.document().activeViewTransition() ? 32u : 0)
#if ENABLE(ATTACHMENT_ELEMENT)
        | ((is<HTMLImageElement>(element) && downcast<HTMLImageElement>(element).attachmentElement()) ? 64u : 0)
#endif
        )) : (kind == 8 ? ((InspectorInstrumentation::forcePseudoState(element, CSSSelector::PseudoClass::Focus) ? 1u : 0) | (InspectorInstrumentation::forcePseudoState(element, CSSSelector::PseudoClass::FocusVisible) ? 2u : 0) | (InspectorInstrumentation::forcePseudoState(element, CSSSelector::PseudoClass::FocusWithin) ? 4u : 0) | (element.focused() ? 8u : 0) | ((element.shadowRoot() && element.shadowRoot()->containsFocusedElement()) ? 16u : 0) | (element.hasFocusVisible() ? 32u : 0) | (element.hasFocusWithin() ? 64u : 0) | ((element.document().frame() && element.document().frame()->selection().isFocusedAndActive()) ? 128u : 0)) : (kind == 10 ? (
#if ENABLE(VIDEO)
        is<WebVTTElement>(element) ? (1u | (downcast<WebVTTElement>(element).isPastNode() ? 2u : 0)) : (is<HTMLMediaElement>(element) ? (4u | (downcast<HTMLMediaElement>(element).paused() ? 8u : 0) | (downcast<HTMLMediaElement>(element).seeking() ? 16u : 0) | (downcast<HTMLMediaElement>(element).buffering() ? 32u : 0) | (downcast<HTMLMediaElement>(element).stalled() ? 64u : 0) | (downcast<HTMLMediaElement>(element).muted() ? 128u : 0) | (downcast<HTMLMediaElement>(element).volumeLocked() ? 256u : 0)) : 0)
#else
        0u
#endif
        ) : (kind == 11 ? (((element.containingShadowRoot() && element.containingShadowRoot()->mode() == ShadowRootMode::UserAgent) ? 1u : 0) | ((!element.containingShadowRoot() || !is<HTMLSelectElement>(element.containingShadowRoot()->host()) || downcast<HTMLSelectElement>(*element.containingShadowRoot()->host()).supportsPickerPseudoElement()) ? 2u : 0) | ((is<HTMLTextFormControlElement>(element) && downcast<HTMLTextFormControlElement>(element).isPlaceholderVisible()) ? 16u : 0) | ((&element == element.document().cssTarget() || InspectorInstrumentation::forcePseudoState(element, CSSSelector::PseudoClass::Target)) ? 32u : 0) | (element.isBeingDragged() ? 64u : 0) | ((element.hovered() || InspectorInstrumentation::forcePseudoState(element, CSSSelector::PseudoClass::Hover)) ? 128u : 0) | ((element.active() || InspectorInstrumentation::forcePseudoState(element, CSSSelector::PseudoClass::Active)) ? 256u : 0) | ((element.assignedSlot() && !(is<HTMLSlotElement>(element) && element.containingShadowRoot())) ? 512u : 0)) : (kind == 13 ? (element.matchesDefaultPseudoClass() ? 1 : 0) : ((element.isInRange() ? 1u : 0) | (element.isOutOfRange() ? 2u : 0) | (element.matchesInvalidPseudoClass() ? 4u : 0) | (element.isOptionalFormControl() ? 8u : 0) | (element.isRequiredFormControl() ? 16u : 0) | (element.matchesValidPseudoClass() ? 32u : 0) | (element.matchesReadWritePseudoClass() ? 64u : 0))))));
}

AtomString elementSelectorQueryAtom(const Element& element, uint8_t kind, uint32_t index, const AtomString& arg) {
#if ENABLE(VIDEO)
    if (kind == 2 && is<WebVTTElement>(element)) return downcast<WebVTTElement>(element).language();
#endif
    return kind <= 1 ? (!kind ? ((element.hasAttributesWithoutUpdate() && index < element.attributeCount()) ? element.attributeAt(index).value() : nullAtom()) : element.userAgentPart()) : (kind == 2 ? element.effectiveLang() : (kind == 3 ? (index < element.partNames().size() ? element.partNames()[index] : nullAtom()) : (kind == 4 ? ((element.containingShadowRoot() && index < element.containingShadowRoot()->partMappings().get(arg).size()) ? element.containingShadowRoot()->partMappings().get(arg)[index] : nullAtom()) : (kind == 5 ? (element.hasID() ? element.idForStyleResolution() : nullAtom()) : (kind == 6 ? element.localName() : (kind == 7 ? element.localNameLowercase() : ((element.hasClass() && index < element.classNames().size()) ? element.classNames()[index] : nullAtom())))))));
}

WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSSelector);
WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSSelector::RareData);
DEFINE_ALLOCATOR_WITH_HEAP_IDENTIFIER(CSSSelectorRareData);

CSSSelector::CSSSelector(const QualifiedName& tagQName, bool tagIsForNamespaceRule)
    : m_relation(std::to_underlying(Relation::DescendantSpace))
    , m_match(std::to_underlying(Match::Tag))
    , m_tagIsForNamespaceRule(tagIsForNamespaceRule)
    , m_name(tagQName)
{
}

CSSSelector::RareData::RareData(AtomString&& value)
    : matchingValue(value)
    , serializingValue(WTF::move(value))
{
}

CSSSelector::RareData::~RareData() = default;

int CSSSelector::nthA() const
{
    return m_rareData ? m_rareData->a : 0;
}

int CSSSelector::nthB() const
{
    return m_rareData ? m_rareData->b : 0;
}

const CSSSelector* CSSSelector::followingInCompound() const
{
    return relation() == Relation::Subselector ? precedingInComplexSelector() : nullptr;
}

std::pair<RefPtr<CSSSelectorListStorage>, uint32_t> resolveComplexStorage(const CSSSelector& s) {
    uint32_t idx = s.m_storageIndex;
    return (!s.m_ownerStorage || (s.m_ownerStorage->recordAt(idx).flags & CSSSelectorRecord::FlagIsLastInComplex)) ? std::pair<RefPtr<CSSSelectorListStorage>, uint32_t> { s.m_ownerStorage, idx } : std::pair<RefPtr<CSSSelectorListStorage>, uint32_t> { s.m_ownerStorage->sliceRecords(idx, 0, idx), 0 };
}

static uint32_t queryComplexSelector(const CSSSelector& s, uint8_t kind) {
    auto [st, idx] = resolveComplexStorage(s);
    return st ? cssSelectorStorageQuery(st->mutableSelf(), kind, idx) : 0;
}

static void serializeStorageToBuilder(StringBuilder& b, const CSSSelectorListStorage* st, uint32_t idx = 0, bool single = false) {
    if (CSSStringBuilderState state { &b }; st)
        cssSelectorSerializeRecords(st->records().subspan(idx), st->mutableSelf(), state, single ? 1 : 0);
}

unsigned CSSSelector::computeSpecificity() const
{
    return queryComplexSelector(*this, 0);
}

std::array<uint8_t, 3> CSSSelector::computeSpecificityTuple() const
{
    unsigned s = computeSpecificity();
    return { static_cast<uint8_t>(s >> 16), static_cast<uint8_t>(s >> 8), static_cast<uint8_t>(s) };
}

String CSSSelector::selectorText(StringView separator, StringView rightSide) const
{
    StringBuilder builder;
    auto [storage, startIndex] = resolveComplexStorage(*this);
    serializeStorageToBuilder(builder, storage.get(), startIndex, true);
    builder.append(separator, rightSide);
    return builder.toString();
}

bool CSSSelector::hasExplicitNestingParent() const
{
    return queryComplexSelector(*this, 2);
}

void CSSSelectorList::buildSelectorsText(StringBuilder& builder) const {
    serializeStorageToBuilder(builder, m_storage.get());
}

Ref<CSSSelectorListStorage> CSSSelectorListStorage::sliceRecords(uint32_t start, uint32_t maxCount, uint32_t& outEnd) const {
    RELEASE_ASSERT(m_isHeldByList && start < m_records.size());
    Ref destination = createWithCapacities(maxCount ? std::min<size_t>(maxCount, m_records.size() - start) : 8);
    outEnd = cssSelectorSliceStorage(m_self, destination.ptr(), start, maxCount);
    return destination;
}

CSSSelectorList CSSSelectorParser::resolveNestingParent(const CSSSelectorList& nestedSelectorList, const CSSSelectorList* parentResolvedSelectorList, bool parentRuleIsScope)
{
    auto* out = nestedSelectorList.storage() ? cssSelectorTransformStorage(nestedSelectorList.storage(), parentResolvedSelectorList ? parentResolvedSelectorList->storage() : nullptr, (parentResolvedSelectorList ? 1 : 0) | (parentRuleIsScope ? 2 : 0)) : nullptr;
    return out ? CSSSelectorList { Ref { *out } } : CSSSelectorList { };
}

CSSSelectorParserContext::CSSSelectorParserContext(const CSSParserContext& context)
    : mode(context.mode)
#if ENABLE(SERVICE_CONTROLS)
    , imageControlsEnabled(context.imageControlsEnabled)
#endif
    , popoverAttributeEnabled(context.popoverAttributeEnabled)
    , cssClassPrefixSelectorEnabled(context.cssClassPrefixSelectorEnabled)
    , cssPickerPseudoElementEnabled(context.cssPickerPseudoElementEnabled)
    , htmlEnhancedSelectEnabled(context.htmlEnhancedSelectEnabled)
    , targetTextPseudoElementEnabled(context.targetTextPseudoElementEnabled)
    , cssAppearanceBaseEnabled(context.cssAppearanceBaseEnabled)
    , openPseudoClassEnabled(context.openPseudoClassEnabled)
{
}

CSSSelectorParserContext::CSSSelectorParserContext(const Document& document)
    : mode(document.inQuirksMode() ? HTMLQuirksMode : HTMLStandardMode)
#if ENABLE(SERVICE_CONTROLS)
    , imageControlsEnabled(document.settings().imageControlsEnabled())
#endif
    , popoverAttributeEnabled(document.settings().popoverAttributeEnabled())
    , cssClassPrefixSelectorEnabled(document.settings().cssClassPrefixSelectorEnabled())
    , cssPickerPseudoElementEnabled(document.settings().cssPickerPseudoElementEnabled())
    , htmlEnhancedSelectEnabled(document.settings().htmlEnhancedSelectEnabled())
    , targetTextPseudoElementEnabled(document.settings().targetTextPseudoElementEnabled())
    , cssAppearanceBaseEnabled(document.settings().cssAppearanceBaseEnabled())
    , openPseudoClassEnabled(document.settings().openPseudoClassEnabled())
{
}

void add(Hasher& hasher, const CSSSelectorParserContext& context)
{
    auto bits = WTF::packBools(
#if ENABLE(SERVICE_CONTROLS)
        context.imageControlsEnabled,
#endif
        context.popoverAttributeEnabled,
        context.cssClassPrefixSelectorEnabled,
        context.cssPickerPseudoElementEnabled,
        context.htmlEnhancedSelectEnabled,
        context.targetTextPseudoElementEnabled,
        context.cssAppearanceBaseEnabled,
        context.openPseudoClassEnabled
    );
    add(hasher, context.mode, bits);
}

void SelectorFilter::collectElementIdentifierHashes(Element& element, Vector<unsigned, 4>& identifierHashes) {
    ElementCursorScope cursorScope;
    std::array<unsigned, 16> buf;
    uint32_t total = selectorFilterCollectElementHashes(&element, buf);
    return total <= buf.size() ? identifierHashes.append(std::span { buf }.first(total)) : (identifierHashes.grow(identifierHashes.size() + total), (void)selectorFilterCollectElementHashes(&element, identifierHashes.mutableSpan().last(total)));
}

void SelectorFilter::pushParent(Element* parent)
{
    if (!parent) return;
    return m_parentStack.append(ParentStackFrame(parent)), collectElementIdentifierHashes(*parent, m_parentStack.last().identifierHashes), selectorFilterAddHashes(m_ancestorIdentifierFilter, m_parentStack.last().identifierHashes.span());
}

void SelectorFilter::popParent()
{
    if (m_parentStack.isEmpty()) return;
    return selectorFilterRemoveHashes(m_ancestorIdentifierFilter, m_parentStack.last().identifierHashes.span()), m_parentStack.removeLast(), (m_parentStack.isEmpty() ? m_ancestorIdentifierFilter.fill(0) : void());
}

bool SelectorFilter::fastRejectSelector(const Hashes& hashes) const {
    return selectorFilterFastReject(m_ancestorIdentifierFilter, hashes);
}

SelectorFilter::CollectedSelectorHashes SelectorFilter::collectHashesForTesting(const CSSSelector& selector)
{
    CollectedSelectorHashes out;
    if (auto [storage, startIndex] = resolveComplexStorage(selector); storage)
        for (uint8_t b = 0; b < 4; ++b)
            for (uint32_t i = 0; uint64_t r = selectorFilterTestingHashAt(storage.get(), startIndex, b, i); ++i)
                std::array { &out.ids, &out.classes, &out.tags, &out.attributes }[b]->append(static_cast<unsigned>(r));
    return out;
}

namespace Style {

WTF_MAKE_TZONE_ALLOCATED_IMPL(HasSelectorFilter);

HasSelectorFilter::HasSelectorFilter(const Element& element, Type type)
    : m_type(type)
{
    ElementCursorScope cursorScope;
    if (auto* firstChild = ElementTraversal::firstChild(element)) hasSelectorFilterBuild(m_filter, firstChild, type == Type::Children);
}

HasSelectorFilter::Key HasSelectorFilter::makeKey(const CSSSelector& hasSelector) {
    return queryComplexSelector(hasSelector, 4);
}

bool HasSelectorFilter::reject(Key key) const {
    return hasSelectorFilterReject(m_filter, key);
}

} // namespace Style

SelectorChecker::SelectorChecker(Document& document)
    : m_strictParsing(!document.inQuirksMode())
    , m_documentIsHTML(document.isHTMLDocument())
{
}

void SelectorChecker::CheckingContext::setRequestedPseudoElement(Style::PseudoElementIdentifier identifier)
{
    hasRequestedPseudoElement = true;
    pseudoElementType = identifier.type;
    pseudoElementNameArgument = identifier.nameOrPart;
}

std::optional<Style::PseudoElementIdentifier> SelectorChecker::CheckingContext::requestedPseudoElement() const
{
    if (!hasRequestedPseudoElement)
        return std::nullopt;
    return Style::PseudoElementIdentifier { pseudoElementType, pseudoElementNameArgument };
}

static bool matchSelectorStorage(const CSSSelectorListStorage* storage, uint32_t startIndex, const Element& element, SelectorChecker::CheckingContext& context) {
    bool inQuirks = element.document().inQuirksMode();
    auto pseudoId = context.requestedPseudoElement();
    uint32_t resumeIndex = startIndex;
    if (int8_t fast = (!storage || startIndex >= storage->records().size()) ? int8_t { 0 } : ((!inQuirks && !pseudoId && context.styleScopeOrdinal == Style::ScopeOrdinal::Element && !context.isEvaluatingScopingRoot) ? elementMatchesRightmostCompoundFast(element, *storage, false, startIndex, &resumeIndex, 0, context.resolvingMode != SelectorChecker::Mode::ResolvingStyle, true, false, !context.scope || context.resolvingMode != SelectorChecker::Mode::ResolvingStyle) : int8_t { -1 }); fast >= 0)
        return fast != 0;
    ElementCursorScope cursorScope;
    SelectorCheckingState state { context };
    return cssSelectorMatchRecords(storage->records().subspan(resumeIndex), storage->mutableSelf(), makeElementCursor(element), static_cast<uint8_t>(context.resolvingMode) | (pseudoId ? ((static_cast<uint64_t>(std::to_underlying(pseudoId->type)) << 8) | (1ull << 17)) : 0) | (context.scope ? ((1ull << 18) | (context.scope->isDocumentNode() ? (1ull << 19) : 0)) : 0) | (context.matchesAllHasScopes ? (1ull << 20) : 0) | (context.isEvaluatingScopingRoot ? (1ull << 21) : 0) | (context.scopingRootMatchesVisited ? (1ull << 22) : 0) | (context.disallowHasPseudoClass ? (1ull << 23) : 0) | (context.selectorMatchingState ? (1ull << 24) : 0) | (element.document().isHTMLDocument() ? (1ull << 25) : 0) | (!inQuirks ? (1ull << 26) : 0) | (static_cast<uint64_t>(static_cast<uint32_t>(static_cast<int32_t>(context.styleScopeOrdinal))) << 32), state);
}

bool SelectorChecker::match(const CSSSelector& selector, const Element& element, CheckingContext& context) const {
    if (selector.m_ownerStorage && (selector.m_ownerStorage->recordAt(selector.m_storageIndex).flags & CSSSelectorRecord::FlagIsLastInComplex)) return matchSelectorStorage(selector.m_ownerStorage, selector.m_storageIndex, element, context);
    auto [storage, slicedStart] = resolveComplexStorage(selector);
    return matchSelectorStorage(storage.get(), slicedStart, element, context);
}

void SelectorChecker::clearCompiledHasArgumentSelectors()
{
    ++s_compiledHasSelectorsEpoch;
}

namespace Style {

void RuleFeatureSet::add(const RuleFeatureSet& other)
{
    idsInRules.addAll(other.idsInRules);
    usesFirstLineRules = usesFirstLineRules || other.usesFirstLineRules;
    usesFirstLetterRules = usesFirstLetterRules || other.usesFirstLetterRules;
    hasStartingStyleRules = hasStartingStyleRules || other.hasStartingStyleRules;
    usesHasPseudoClass = usesHasPseudoClass || other.usesHasPseudoClass;
}

void RuleFeatureSet::clear()
{
    idsInRules.clear();
    usesFirstLineRules = false;
    usesFirstLetterRules = false;
    hasStartingStyleRules = false;
    usesHasPseudoClass = false;
}

RuleSet::RuleSet()
    : m_swift(makeUniqueRef<SwiftRuleSetHolder>())
{
}

RuleSet::~RuleSet()
{
    RELEASE_ASSERT(isMainThread());
    RELEASE_ASSERT(!m_isBuilding);
}

static uint64_t resolveImplicitScope(const auto& scopeRules, uint32_t scopeId, const Element& target, uint32_t index, Element*& outRoot) {
    outRoot = nullptr;
    auto* sheet = (scopeId && scopeId <= scopeRules.size() && scopeRules[scopeId - 1].scopeRule->styleSheetContents()) ? scopeRules[scopeId - 1].scopeRule->styleSheetContents()->rootStyleSheet() : nullptr;
    if (!sheet) return 0;
    uint32_t cur = 0;
    for (const auto& client : sheet->clients())
        if (CheckedPtr owner = client->ownerNode()) {
            if (cur++ == index) return (outRoot = owner->parentOrShadowHostElement()) ? 3 : 2;
        } else
            for (CheckedRef scope : client->adoptingTreeScopes())
                if (cur++ == index) return (is<ShadowRoot>(scope) && downcast<ShadowRoot>(scope).host() && &downcast<ShadowRoot>(scope).host()->document() == &target.document()) ? ((outRoot = downcast<ShadowRoot>(scope).host()), 3) : (scope.ptr() == &target.document() ? 4 : 2);
    return 1;
}

void RuleSet::addPageRule(StyleRulePage& rule)
{
    m_pageRules.append(rule);
    WebCore::swiftRuleSetAddPageRule(m_swift->impl, rule.selectorList().storage());
    m_swift->frozenId = ++s_nextFrozenRuleSetId ? s_nextFrozenRuleSetId : ++s_nextFrozenRuleSetId;
}

void RuleSet::setViewTransitionRule(StyleRuleViewTransition& rule)
{
    m_viewTransitionRule = rule;
}

RefPtr<StyleRuleViewTransition> RuleSet::viewTransitionRule() const
{
    return m_viewTransitionRule;
}

Vector<Ref<const StyleRuleContainer>> RuleSet::containerQueryChainFor(ContainerQueryIdentifier identifier) const
{
    Vector<Ref<const StyleRuleContainer>> queries;
    while (identifier) {
        auto& query = m_containerQueries[identifier - 1];
        queries.append(query.containerRule);
        identifier = query.parent;
    }
    return queries;
}

std::optional<DynamicMediaQueryEvaluationChanges> RuleSet::evaluateDynamicMediaQueryRules(const MQ::MediaQueryEvaluator& evaluator)
{
    auto collectedChanges = evaluateDynamicMediaQueryRules(evaluator, 0);

    if (collectedChanges.requiredFullReset)
        return { { DynamicMediaQueryEvaluationChanges::Type::ResetStyle } };

    if (collectedChanges.changedQueryIndexes.isEmpty())
        return { };

    auto& ruleSet = m_mediaQueryInvalidationRuleSetCache.ensure(collectedChanges.changedQueryIndexes, [&] {
        auto ruleSet = RuleSet::create();
        RuleSetBuilder builder(ruleSet, MQ::MediaQueryEvaluator { screenAtom(), MQ::EvaluationResult::True }, nullptr, RuleSetBuilder::ShrinkToFit::Enable, false);
        for (auto* rules : collectedChanges.affectedRules) {
            for (auto& rule : *rules)
                builder.addStyleRule(rule);
        }
        return ruleSet;
    }).iterator->value;

    return { { DynamicMediaQueryEvaluationChanges::Type::InvalidateStyle, { { ruleSet.copyRef() } } } };
}

RuleSet::CollectedMediaQueryChanges RuleSet::evaluateDynamicMediaQueryRules(const MQ::MediaQueryEvaluator& evaluator, size_t startIndex)
{
    RELEASE_ASSERT(isMainThread());
    CollectedMediaQueryChanges collectedChanges;
    std::array<uint64_t, 16> seenBits { };
    HashSet<size_t> overflowSeen;
    MQEnvSnapshot mqSnap;
    SetForScope activeMQSnap(s_activeMQSnapshot, &mqSnap);

    for (size_t i = startIndex; i < m_dynamicMediaQueryRules.size(); ++i) {
        auto& dynamicRules = m_dynamicMediaQueryRules[i];
        bool result = true;
        for (auto& queryList : dynamicRules.mediaQueries) {
            if (!evaluator.evaluate(*queryList)) {
                result = false;
                break;
            }
        }

        if (result != dynamicRules.result) {
            dynamicRules.result = result;
            if (dynamicRules.requiresFullReset) {
                collectedChanges.requiredFullReset = true;
                continue;
            }
            for (auto pos : dynamicRules.affectedRulePositions)
                if (m_ruleCount <= 1024 && pos < 1024) {
                    if (!(seenBits[pos >> 6] & (1ull << (pos & 63)))) {
                        seenBits[pos >> 6] |= 1ull << (pos & 63);
                        m_swift->setRuleEnabled(pos, result);
                    }
                } else if (overflowSeen.add(pos).isNewEntry) m_swift->setRuleEnabled(pos, result);
            collectedChanges.changedQueryIndexes.append(i);
            collectedChanges.affectedRules.append(&dynamicRules.affectedRules);
        }
    }

    return collectedChanges;
}

void RuleSet::shrinkToFit()
{
    m_styleRules.shrinkToFit();
    m_pageRules.shrinkToFit();
    for (auto& rule : m_dynamicMediaQueryRules)
        rule.shrinkToFit();
    m_dynamicMediaQueryRules.shrinkToFit();
    m_containerQueries.shrinkToFit();
    m_scopeRules.shrinkToFit();
    m_resolverMutatingRulesInLayers.shrinkToFit();
}

const RefPtr<const StyleRulePositionTry> RuleSet::positionTryRuleForName(const AtomString& name) const
{
    return m_positionTryRules.get(name);
}

#if ENABLE(SPATIAL_PORTAL)
RefPtr<const StyleRuleEnvironmentMap> RuleSet::environmentMapRuleForName(const AtomString& name) const
{
    return m_environmentMapRules.get(name);
}
#endif

RuleSetBuilder::RuleSetBuilder(RuleSet& ruleSet, const MQ::MediaQueryEvaluator& evaluator, Resolver* resolver, ShrinkToFit shrinkToFit, bool collectFeatures)
    : m_ruleSet(&ruleSet)
    , m_mediaQueryCollector({ evaluator })
    , m_resolver(resolver)
    , m_shrinkToFit(shrinkToFit)
    , m_collectFeatures(collectFeatures)
{
    RELEASE_ASSERT(!m_ruleSet->m_isBuilding);
    m_ruleSet->m_isBuilding = true;
}

RuleSetBuilder::RuleSetBuilder(const MQ::MediaQueryEvaluator& evaluator)
    : m_mediaQueryCollector({ evaluator, true, 1ull << 63 })
{
}

RuleSetBuilder::~RuleSetBuilder()
{
    if (!m_ruleSet)
        return;
    m_ruleSet->m_swift->shadowBucketMask = 0xFF;
    auto& impl = m_ruleSet->m_swift->impl;
    if (uint32_t f = m_collectFeatures ? impl.op(10, 0, 0) : 0) {
        auto& feat = m_ruleSet->m_features;
        feat.usesHasPseudoClass |= static_cast<bool>(f & 2u);
        feat.usesFirstLineRules |= static_cast<bool>(f & 4u);
        feat.usesFirstLetterRules |= static_cast<bool>(f & 8u);
        feat.hasStartingStyleRules |= static_cast<bool>(f & 16u);
        uint32_t i = impl.op(11, 0, 0);
        while (i--) feat.idsInRules.add(impl.featureAtomAt(0, i));
    }
    if (m_hasCascadeLayers) impl.op(4, 0, 0);
    updateDynamicMediaQueries();
    addMutatingRulesToResolver();
    if (m_shrinkToFit == ShrinkToFit::Enable)
        m_ruleSet->shrinkToFit();
    m_ruleSet->m_swift->frozenId = ++s_nextFrozenRuleSetId ? s_nextFrozenRuleSetId : ++s_nextFrozenRuleSetId;
    m_ruleSet->m_isBuilding = false;
}

void RuleSetBuilder::addRulesFromSheet(const StyleSheetContents& sheet, const Box<const MQ::MediaQueryList>& sheetQuery)
{
    RELEASE_ASSERT(isMainThread());
    MQEnvSnapshot mqSnap;
    SetForScope activeMQSnap(s_activeMQSnapshot, &mqSnap);
    auto canUseDynamicMediaQueryEvaluation = [&] {
        if (!m_resolver)
            return false;
        RuleSetBuilder dynamicEvaluationScanner(m_mediaQueryCollector.evaluator);
        if (dynamicEvaluationScanner.m_mediaQueryCollector.pushAndEvaluate(sheetQuery))
            dynamicEvaluationScanner.addRulesFromSheetContents(sheet);
        dynamicEvaluationScanner.m_mediaQueryCollector.pop(sheetQuery);
        return !dynamicEvaluationScanner.requiresStaticMediaQueryEvaluation;
    };

    m_mediaQueryCollector.collectDynamic = canUseDynamicMediaQueryEvaluation();
    if (m_mediaQueryCollector.pushAndEvaluate(sheetQuery))
        addRulesFromSheetContents(sheet);
    m_mediaQueryCollector.pop(sheetQuery);
}

void RuleSetBuilder::addChildRules(const Vector<Ref<StyleRuleBase>>& rules)
{
    if (m_ruleSet && rules.size() > 16) m_ruleSet->m_swift->impl.op(13, static_cast<uint32_t>(rules.size()), 0);
    for (auto& rule : rules) {
        if (requiresStaticMediaQueryEvaluation)
            return;
        addChildRule(rule);
    }
}

void RuleSetBuilder::addChildRule(Ref<StyleRuleBase> rule)
{
    switch (rule->type()) {
    case StyleRuleType::StyleWithNesting:
        if (m_ruleSet)
            addStyleRule(uncheckedDowncast<StyleRuleWithNesting>(rule));
        return;

    case StyleRuleType::Style:
        if (m_ruleSet)
            addStyleRule(uncheckedDowncast<StyleRule>(rule));
        return;

    case StyleRuleType::NestedDeclarations:
        if (m_ruleSet)
            addStyleRule(uncheckedDowncast<StyleRuleNestedDeclarations>(rule));
        return;

    case StyleRuleType::Scope: {
        auto scopeRule = uncheckedDowncast<StyleRuleScope>(WTF::move(rule));
        auto previousScopeIdentifier = m_currentScopeIdentifier;
        if (!scopeRule->originalScopeStart().isEmpty() && scopeRule->scopeStart().isEmpty()) scopeRule->setScopeStart(CSSSelectorParser::resolveNestingParent(scopeRule->originalScopeStart(), m_selectorListStack.isEmpty() ? nullptr : m_selectorListStack.last()));
        if (!scopeRule->originalScopeEnd().isEmpty() && scopeRule->scopeEnd().isEmpty()) scopeRule->setScopeEnd(CSSSelectorParser::resolveNestingParent(scopeRule->originalScopeEnd(), &scopeRule->scopeStart()));
        if (m_ruleSet) {
            m_ruleSet->m_scopeRules.append({ scopeRule.copyRef(), previousScopeIdentifier });
            WebCore::swiftRuleSetPushScope(m_ruleSet->m_swift->impl, previousScopeIdentifier, scopeRule->scopeStart().storage(), scopeRule->scopeEnd().storage());
            m_currentScopeIdentifier = m_ruleSet->m_scopeRules.size();
        }

        const auto& scopeStart = scopeRule->scopeStart();
        if (!scopeStart.isEmpty())
            m_selectorListStack.append(&scopeStart);
        m_ancestorStack.append(CSSParserEnum::NestedContextType::Scope);
        addChildRules(scopeRule->childRules());
        m_ancestorStack.removeLast();
        if (!scopeStart.isEmpty())
            m_selectorListStack.removeLast();
        if (m_ruleSet)
            m_currentScopeIdentifier = previousScopeIdentifier;
        return;
    }

    case StyleRuleType::Page:
        if (m_ruleSet)
            m_ruleSet->addPageRule(uncheckedDowncast<StyleRulePage>(rule));
        return;

    case StyleRuleType::Media: {
        auto mediaRule = uncheckedDowncast<StyleRuleMedia>(WTF::move(rule));
        if (m_mediaQueryCollector.pushAndEvaluate(mediaRule->sharedMediaQueries()))
            addChildRules(mediaRule->childRules());
        m_mediaQueryCollector.pop(mediaRule->sharedMediaQueries());
        return;
    }

    case StyleRuleType::Container: {
        auto containerRule = uncheckedDowncast<StyleRuleContainer>(WTF::move(rule));
        auto previousContainerQueryIdentifier = m_currentContainerQueryIdentifier;
        if (m_ruleSet) {
            m_ruleSet->m_containerQueries.append({ containerRule.copyRef(), previousContainerQueryIdentifier });
            for (const auto& query : containerRule->containerQuery()) {
                if (!query.condition.compiledOps.isEmpty() && !query.condition.compiledHint && !query.condition.serializedText.length()) m_ruleSet->m_swift->impl.op(12, 1, 0);
                else WebCore::swiftRuleSetRecordContainerCondition(m_ruleSet->m_swift->impl, query.condition.compiledHint, query.condition.serializedText);
            }
            m_currentContainerQueryIdentifier = m_ruleSet->m_containerQueries.size();
        }
        addChildRules(containerRule->childRules());
        if (m_ruleSet)
            m_currentContainerQueryIdentifier = previousContainerQueryIdentifier;
        return;
    }

    case StyleRuleType::LayerBlock:
    case StyleRuleType::LayerStatement: {
        disallowDynamicMediaQueryEvaluationIfNeeded();
        auto layerRule = uncheckedDowncast<StyleRuleLayer>(WTF::move(rule));
        if (layerRule->isStatement()) {
            registerLayers(layerRule->nameList());
            return;
        }
        pushCascadeLayer(layerRule->name());
        addChildRules(layerRule->childRules());
        popCascadeLayer(layerRule->name());
        return;
    }

    case StyleRuleType::StartingStyle: {
        SetForScope startingStyleScope { m_isStartingStyle, IsStartingStyle::Yes };
        auto startingStyleRule = uncheckedDowncast<StyleRuleStartingStyle>(WTF::move(rule));
        addChildRules(startingStyleRule->childRules());
        return;
    }

    case StyleRuleType::CounterStyle:
    case StyleRuleType::FontFace:
    case StyleRuleType::FontPaletteValues:
    case StyleRuleType::FontFeatureValues:
    case StyleRuleType::Keyframes:
    case StyleRuleType::Property:
    case StyleRuleType::ViewTransition:
    case StyleRuleType::PositionTry:
    case StyleRuleType::EnvironmentMap:
        disallowDynamicMediaQueryEvaluationIfNeeded();
        if (m_resolver)
            m_collectedResolverMutatingRules.append({ rule, m_currentCascadeLayerIdentifier });
        return;

    case StyleRuleType::Supports: {
        auto supportsRule = uncheckedDowncast<StyleRuleSupports>(WTF::move(rule));
        if (supportsRule->conditionIsSupported())
            addChildRules(supportsRule->childRules());
        return;
    }

    case StyleRuleType::Function: {
        disallowDynamicMediaQueryEvaluationIfNeeded();
        auto functionRule = uncheckedDowncast<StyleRuleFunction>(WTF::move(rule));
        m_currentFunctionDeclarationsList.clear();
        addChildRules(functionRule->childRules());
        if (m_resolver) {
            m_functionDeclarationsMap.ensure(functionRule, [&] {
                return std::exchange(m_currentFunctionDeclarationsList, { });
            });
            m_collectedResolverMutatingRules.append({ functionRule, m_currentCascadeLayerIdentifier });
        }
        return;
    }
    case StyleRuleType::FunctionDeclarations:
        disallowDynamicMediaQueryEvaluationIfNeeded();
        m_currentFunctionDeclarationsList.append({ uncheckedDowncast<StyleRuleFunctionDeclarations>(WTF::move(rule)), m_currentContainerQueryIdentifier });
        return;

    case StyleRuleType::Import:
    case StyleRuleType::Margin:
    case StyleRuleType::Namespace:
    case StyleRuleType::FontFeatureValuesBlock:
        return;

    case StyleRuleType::Charset:
    case StyleRuleType::Keyframe:
        ASSERT_NOT_REACHED();
        return;
    }
}

void RuleSetBuilder::addRulesFromSheetContents(const StyleSheetContents& sheet)
{
    for (auto& rule : sheet.layerRulesBeforeImportRules())
        registerLayers(rule->nameList());

    for (auto& rule : sheet.importRules()) {
        if (!rule->styleSheet())
            continue;
        if (m_mediaQueryCollector.pushAndEvaluate(rule->sharedMediaQueries())) {
            auto& cascadeLayerName = rule->cascadeLayerName();
            if (cascadeLayerName) {
                disallowDynamicMediaQueryEvaluationIfNeeded();
                pushCascadeLayer(*cascadeLayerName);
            }
            addRulesFromSheetContents(protect(*rule->styleSheet()));
            if (cascadeLayerName)
                popCascadeLayer(*cascadeLayerName);
        }
        m_mediaQueryCollector.pop(rule->sharedMediaQueries());
    }

    addChildRules(sheet.childRules());
}

void RuleSetBuilder::resolveSelectorListWithNesting(StyleRuleWithNesting& rule)
{
    const CSSSelectorList* parentResolvedSelectorList = nullptr;
    bool parentIsScopeRule = false;
    if (m_selectorListStack.size()) {
        parentResolvedSelectorList = m_selectorListStack.last();
        parentIsScopeRule = m_ancestorStack.last() == CSSParserEnum::NestedContextType::Scope;
    }
    auto resolvedSelectorList = CSSSelectorParser::resolveNestingParent(rule.originalSelectorList(), parentResolvedSelectorList, parentIsScopeRule);
    rule.wrapperAdoptSelectorList(WTF::move(resolvedSelectorList));
}

NODELETE static bool isKeywordOrKeywordList(const CSSValue& value, CSSValueID keyword)
{
    if (auto* list = dynamicDowncast<CSSValueList>(value)) {
        for (auto& item : *list) {
            if (!isValueID(item, keyword))
                return false;
        }
        return true;
    }
    return isValueID(value, keyword);
}

static uint32_t computeStyleRuleFlags(const StyleRule& rule, IsStartingStyle isStarting = IsStartingStyle::No) {
    bool hasGeneratedContent = false;
    for (auto property : rule.properties()) if (!hasGeneratedContent && (property.id() == CSSPropertyID::Content || property.id() == CSSPropertyID::AnimationName || property.id() == CSSPropertyID::TransitionBehavior)) hasGeneratedContent = property.id() == CSSPropertyID::Content ? (!is<CSSContentValue>(*property.value()) || !(downcast<CSSContentValue>(*property.value()).content().isNone() || downcast<CSSContentValue>(*property.value()).content().isNormal())) : !isKeywordOrKeywordList(*property.value(), property.id() == CSSPropertyID::AnimationName ? CSSValueID::None : CSSValueID::Normal);
    return (isStarting == IsStartingStyle::Yes ? 1u : 0) | (rule.properties().isEmpty() ? 2u : 0) | (hasGeneratedContent ? 4u : 0) | (rule.hasDocumentSecurityOrigin() ? 8u : 0);
}

void RuleSetBuilder::addStyleRuleWithSelectorList(const CSSSelectorList& selectorList, const StyleRule& rule)
{
    ASSERT(!selectorList.isEmpty());
    if (!selectorList.storage() || !m_ruleSet) return;
    m_ruleSet->m_styleRules.append(rule);
    unsigned basePos = m_ruleSet->ruleCount();
    uint32_t raw = WebCore::swiftRuleSetAddStyleRule(m_ruleSet->m_swift->impl, selectorList.storage(), m_ruleSet->m_styleRules.size(), computeStyleRuleFlags(rule, m_isStartingStyle) | (m_collectFeatures ? 32u : 0u), m_currentCascadeLayerIdentifier, m_currentContainerQueryIdentifier, m_currentScopeIdentifier);
    if (raw & 0x8000'0000u) while (auto* bg = WebCore::swiftRuleSetTakeCueBackgroundStorage(m_ruleSet->m_swift->impl)) m_ruleSet->m_styleRules.append(StyleRule::create(rule.properties().immutableCopyIfNeeded(), rule.hasDocumentSecurityOrigin(), CSSSelectorList { Ref { *bg } }));
    uint32_t added = raw & 0x7FFF'FFFFu;
    if (!added) return;
    m_ruleSet->m_ruleCount += added;
    if (m_mediaQueryCollector.dynamicContextStack.isEmpty()) return;
    for (unsigned pos = basePos; pos < basePos + added; ++pos) m_mediaQueryCollector.dynamicContextStack.last().affectedRulePositions.append(pos);
    m_mediaQueryCollector.dynamicContextStack.last().affectedRules.add(rule);
}

void RuleSetBuilder::addStyleRule(StyleRuleWithNesting& rule)
{
    ASSERT(!rule.originalSelectorList().isEmpty());
    if (rule.selectorList().isEmpty())
        resolveSelectorListWithNesting(rule);
    const auto& selectorList = rule.selectorList();
    addStyleRuleWithSelectorList(selectorList, rule);
    m_selectorListStack.append(&selectorList);
    m_ancestorStack.append(CSSParserEnum::NestedContextType::Style);
    for (auto& nestedRule : rule.nestedRules())
        addChildRule(nestedRule);
    m_ancestorStack.removeLast();
    m_selectorListStack.removeLast();
}

void RuleSetBuilder::addStyleRule(const StyleRule& rule)
{
    addStyleRuleWithSelectorList(rule.selectorList(), rule);
}

void RuleSetBuilder::addStyleRule(StyleRuleNestedDeclarations& rule)
{
    if (rule.selectorList().isEmpty())
        rule.wrapperAdoptSelectorList(m_ancestorStack.last() == CSSParserEnum::NestedContextType::Style ? CSSSelectorList { *m_selectorListStack.last() } : CSSSelectorList { Ref { *cssSelectorTransformStorage(nullptr, nullptr, 0x4C) } });
    addStyleRuleWithSelectorList(rule.selectorList(), rule);
}

void RuleSetBuilder::disallowDynamicMediaQueryEvaluationIfNeeded()
{
    if (!m_ruleSet && (m_mediaQueryCollector.scannerState & ((1ull << 56) - 1)))
        requiresStaticMediaQueryEvaluation = true;
}

void RuleSetBuilder::registerLayers(const Vector<CascadeLayerName>& names)
{
    for (auto& name : names) {
        pushCascadeLayer(name);
        popCascadeLayer(name);
    }
}

void RuleSetBuilder::pushCascadeLayer(const CascadeLayerName& name)
{
    if (!m_ruleSet)
        return;
    m_hasCascadeLayers = true;
    if (name.isEmpty()) m_currentCascadeLayerIdentifier = WebCore::swiftRuleSetPushLayer(m_ruleSet->m_swift->impl, m_currentCascadeLayerIdentifier, emptyAtom(), true);
    for (auto& nameSegment : name) m_currentCascadeLayerIdentifier = WebCore::swiftRuleSetPushLayer(m_ruleSet->m_swift->impl, m_currentCascadeLayerIdentifier, nameSegment, false);
}

void RuleSetBuilder::popCascadeLayer(const CascadeLayerName& name)
{
    if (m_ruleSet) m_currentCascadeLayerIdentifier = m_ruleSet->m_swift->impl.op(3, m_currentCascadeLayerIdentifier, name.isEmpty() ? 1 : name.size());
}

void RuleSetBuilder::addMutatingRulesToResolver()
{
    if (!m_resolver)
        return;
    auto rulesToAdd = std::exchange(m_ruleSet->m_resolverMutatingRulesInLayers, { });
    rulesToAdd.appendVector(WTF::move(m_collectedResolverMutatingRules));
    if (m_hasCascadeLayers || !rulesToAdd.isEmpty()) std::ranges::stable_sort(rulesToAdd, [&](const auto& a, const auto& b) {
        return m_ruleSet->m_swift->impl.op(1, a.layerIdentifier, 0) < m_ruleSet->m_swift->impl.op(1, b.layerIdentifier, 0);
    });

    Ref resolver = *m_resolver;
    Ref document = resolver->document();
    for (auto& collectedRule : rulesToAdd) {
        if (collectedRule.layerIdentifier)
            m_ruleSet->m_resolverMutatingRulesInLayers.append(collectedRule);
        auto& rule = collectedRule.rule;
        if (RefPtr styleRuleFontFace = dynamicDowncast<StyleRuleFontFace>(rule)) {
            protect(document->fontSelector())->addFontFaceRule(*styleRuleFontFace, false);
            resolver->invalidateMatchedDeclarationsCache();
            continue;
        }
        if (RefPtr styleRuleFontPaletteValues = dynamicDowncast<StyleRuleFontPaletteValues>(rule)) {
            protect(document->fontSelector())->addFontPaletteValuesRule(*styleRuleFontPaletteValues);
            resolver->invalidateMatchedDeclarationsCache();
            continue;
        }
        if (RefPtr styleRuleFontFeatureValues = dynamicDowncast<StyleRuleFontFeatureValues>(rule)) {
            protect(document->fontSelector())->addFontFeatureValuesRule(*styleRuleFontFeatureValues);
            resolver->invalidateMatchedDeclarationsCache();
            continue;
        }
        if (RefPtr styleRuleKeyframes = dynamicDowncast<StyleRuleKeyframes>(rule)) {
            resolver->addKeyframeStyle(*styleRuleKeyframes);
            continue;
        }
        if (RefPtr styleRuleCounterStyle = dynamicDowncast<StyleRuleCounterStyle>(rule)) {
            if (resolver->scopeType() == Resolver::ScopeType::ShadowTree)
                continue;
            auto& registry = document->styleScope().counterStyleRegistry();
            registry.addCounterStyle(styleRuleCounterStyle->descriptors());
            continue;
        }
        if (RefPtr styleRuleProperty = dynamicDowncast<StyleRuleProperty>(rule)) {
            if (resolver->scopeType() == Resolver::ScopeType::ShadowTree)
                continue;
            auto& registry = document->styleScope().customPropertyRegistry();
            registry.registerFromStylesheet(styleRuleProperty->descriptor());
            continue;
        }
        if (RefPtr styleRuleViewTransition = dynamicDowncast<StyleRuleViewTransition>(rule))
            m_ruleSet->setViewTransitionRule(*styleRuleViewTransition);
        if (RefPtr positionTryRule = dynamicDowncast<StyleRulePositionTry>(rule))
            m_ruleSet->m_positionTryRules.set(positionTryRule->name(), *positionTryRule);
#if ENABLE(SPATIAL_PORTAL)
        if (RefPtr environmentMapRule = dynamicDowncast<StyleRuleEnvironmentMap>(rule); environmentMapRule && environmentMapRule->isUsable())
            m_ruleSet->m_environmentMapRules.set(environmentMapRule->name(), *environmentMapRule);
#endif
        if (RefPtr functionRule = dynamicDowncast<StyleRuleFunction>(rule)) {
            auto declarationsList = m_functionDeclarationsMap.get(*functionRule);
            auto declarationBlocks = WTF::map<1>(declarationsList, [&](auto& block) {
                return CustomFunction::DeclarationsBlock { block.declarations->properties(), m_ruleSet->containerQueryChainFor(block.containerQueryIdentifier) };
            });
            CheckedRef registry = resolver->ensureCustomFunctionRegistry();
            registry->registerFunction(*functionRule, WTF::move(declarationBlocks));
            resolver->invalidateMatchedDeclarationsCache();
        }
    }
}

void RuleSetBuilder::updateDynamicMediaQueries()
{
    if (m_mediaQueryCollector.allDynamicDependencies.contains(MQ::MediaQueryDynamicDependency::Viewport))
        m_ruleSet->m_hasViewportDependentMediaQueries = true;
    if (!m_mediaQueryCollector.dynamicMediaQueryRules.isEmpty()) {
        auto firstNewIndex = m_ruleSet->m_dynamicMediaQueryRules.size();
        m_ruleSet->m_dynamicMediaQueryRules.appendVector(WTF::move(m_mediaQueryCollector.dynamicMediaQueryRules));
        m_ruleSet->evaluateDynamicMediaQueryRules(m_mediaQueryCollector.evaluator, firstNewIndex);
    }
}

RuleSetBuilder::MediaQueryCollector::~MediaQueryCollector() = default;

bool RuleSetBuilder::MediaQueryCollector::pushAndEvaluate(const Box<const MQ::MediaQueryList>& mediaQueries)
{
    if (!mediaQueries)
        return true;
    auto dynamicDependencies = evaluator.collectDynamicDependencies(*mediaQueries);
    allDynamicDependencies.add(dynamicDependencies);
    if (scannerState) {
        scannerState = (scannerState & ~(0x3Full << 56)) | (static_cast<uint64_t>(((scannerState >> 56) & 0x3Fu) + 1) << 56) | ((!dynamicDependencies.isEmpty() && ((scannerState >> 56) & 0x3Fu) < 56) ? (1ull << ((scannerState >> 56) & 0x3Fu)) : 0);
        return !dynamicDependencies.isEmpty() || evaluator.evaluate(*mediaQueries);
    }
    if (!dynamicDependencies.isEmpty()) {
        dynamicContextStack.append({ mediaQueries });
        if (collectDynamic)
            return true;
    }
    return evaluator.evaluate(*mediaQueries);
}

void RuleSetBuilder::MediaQueryCollector::pop(const Box<const MQ::MediaQueryList>& mediaQueries)
{
    if (scannerState) {
        if (unsigned depth = mediaQueries ? ((scannerState >> 56) & 0x3Fu) : 0) scannerState = (scannerState & ~(0x3Full << 56) & ~(depth <= 56 ? (1ull << (depth - 1)) : 0)) | (static_cast<uint64_t>(depth - 1) << 56);
        return;
    }
    if (dynamicContextStack.isEmpty() || dynamicContextStack.last().queries.get() != mediaQueries.get())
        return;
    if (!dynamicContextStack.last().affectedRulePositions.isEmpty() || !collectDynamic) {
        RuleSet::DynamicMediaQueryRules rules;
        rules.mediaQueries = WTF::map(dynamicContextStack, [](auto& context) {
            return context.queries;
        });
        if (collectDynamic) {
            rules.affectedRulePositions.appendVector(dynamicContextStack.last().affectedRulePositions);
            rules.affectedRules = copyToVector(dynamicContextStack.last().affectedRules);
        } else
            rules.requiresFullReset = true;
        dynamicMediaQueryRules.append(WTF::move(rules));
    }
    dynamicContextStack.removeLast();
}

static const StyleProperties& leftToRightDeclarationSingleton()
{
    static NeverDestroyed<Ref<const StyleProperties>> declaration = [] {
        auto properties = MutableStyleProperties::create();
        properties->setProperty(CSSPropertyID::Direction, CSSValueID::Ltr);
        return properties;
    }();
    return declaration.get();
}

static const StyleProperties& rightToLeftDeclarationSingleton()
{
    static NeverDestroyed<Ref<const StyleProperties>> declaration = [] {
        auto properties = MutableStyleProperties::create();
        properties->setProperty(CSSPropertyID::Direction, CSSValueID::Rtl);
        return properties;
    }();
    return declaration.get();
}

static Vector<AtomString> classListForNamedViewTransitionPseudoElement(const Document& document, const AtomString& name)
{
    RefPtr activeViewTransition = document.activeViewTransition();
    if (!activeViewTransition)
        return { };

    ASSERT(!name.isNull());

    auto* capturedElement = activeViewTransition->namedElements().find(name);
    if (!capturedElement)
        return { };

    return capturedElement->classList;
}

static bool evalContainerQuery(const Element&, const CQ::ContainerQuery&, ContainerQueryEvaluator::SelectionMode, ScopeOrdinal, const ContainerQueryEvaluationState*, std::array<ContainerBindCacheEntry, 2>* = nullptr, uint8_t* = nullptr);

#if ENABLE(CSS_SELECTOR_JIT)
[[clang::noinline]] static CompiledSelector& compileRuleSelectorSlow(const StyleRule& styleRule, uint32_t selIdx) {
    auto& compiled = styleRule.compiledSelectorForListIndex((selIdx >> 16) & 0x3FFFu);
    return compiled.status == SelectorCompilationStatus::NotCompiled ? (SelectorCompiler::compileSelector(compiled, styleRule.selectorList().selectorAt(selIdx & 0xFFFFu), SelectorCompiler::SelectorContext::RuleCollector), compiled) : compiled;
}
#endif

static ALWAYS_INLINE uint64_t runCollectorJITOrSlow(const Element& el, EnumSet<PseudoElementType>& matchedPseudoElements, PseudoElementBoxGeneration& pseudoElementBoxGeneration, Relations& styleRelations, const StyleRule& styleRule, const Element* scopeRoot, uint32_t arg1, uint64_t arg2, SelectorChecker::CheckingContext& ctx, bool compileIfNeeded, [[maybe_unused]] bool jitEnabled) {
    unsigned spec = 0;
#if ENABLE(CSS_SELECTOR_JIT)
    auto* compiled = (jitEnabled && static_cast<ScopeOrdinal>(static_cast<int8_t>(arg2)) != ScopeOrdinal::Shadow) ? styleRule.compiledSelectorIfExists((arg1 >> 16) & 0x3FFFu) : nullptr;
    if (compileIfNeeded && jitEnabled && static_cast<ScopeOrdinal>(static_cast<int8_t>(arg2)) != ScopeOrdinal::Shadow && (!compiled || compiled->status == SelectorCompilationStatus::NotCompiled)) [[unlikely]] compiled = &compileRuleSelectorSlow(styleRule, arg1);
    if (compiled && compiled->status == SelectorCompilationStatus::SimpleSelectorChecker) [[likely]] return compiled->wasUsed(), (SelectorCompiler::ruleCollectorSimpleSelectorChecker(*compiled, &el, &spec) ? ((1ull << 62) | (1ull << 61) | (spec & 0x3FFF'FFFFull)) : 0);
    if (!compileIfNeeded && (!compiled || compiled->status != SelectorCompilationStatus::SelectorCheckerWithCheckingContext)) return UINT64_MAX;
#else
    if (!compileIfNeeded) return UINT64_MAX;
#endif
    ctx.styleScopeOrdinal = static_cast<ScopeOrdinal>(static_cast<int8_t>(arg2));
    ctx.scope = (arg2 & 0x200u) ? ((arg1 & 0x4000'0000u) ? static_cast<const ContainerNode*>(&el.document()) : scopeRoot) : nullptr;
    ctx.scopingRootMatchesVisited = (arg2 & 0x200u) && (arg2 & 0x100u);
    ctx.publicPseudoElements = { };
    ctx.matchedInsideScope = false;
    ctx.styleRelations.shrink(0);
    bool hasSpec = false, matched = false;
#if ENABLE(CSS_SELECTOR_JIT)
    if ((hasSpec = compiled && compiled->status == SelectorCompilationStatus::SelectorCheckerWithCheckingContext)) matched = (compiled->wasUsed(), SelectorCompiler::ruleCollectorSelectorCheckerWithCheckingContext(*compiled, &el, &ctx, &spec));
    else
#endif
        matched = matchSelectorStorage(styleRule.selectorList().storage(), arg1 & 0xFFFFu, el, ctx);
    if (!ctx.publicPseudoElements.isEmpty()) matchedPseudoElements.add(ctx.publicPseudoElements);
    if (!ctx.publicPseudoElements.isEmpty() && (arg1 & 0x8000'0000u)) pseudoElementBoxGeneration = PseudoElementBoxGeneration::Normal;
    if (!ctx.styleRelations.isEmpty()) styleRelations.appendVector(ctx.styleRelations);
    return !matched ? 0 : (hasSpec ? ((1ull << 62) | (1ull << 61) | (spec & 0x3FFF'FFFFull)) : (1ull << 62));
}

const Element* ElementRuleCollectorFacade::targetElement(bool implicitScopeRoot) {
    return implicitScopeRoot ? static_cast<ElementRuleCollectorState&>(*this).lastImplicitScopeRoot : &static_cast<ElementRuleCollectorState&>(*this).collector.element();
}

[[clang::noinline]] static const RuleSet* resolveNonDirectRuleSet(const Element& el, ElementCursor scopeCursor, uint8_t kind, uint8_t sub) {
#if ENABLE(VIDEO)
    if (!kind && el.isInUserAgentShadowTree() && (el.isWebVTTElement() || el.userAgentPart() == UserAgentParts::cue() || el.userAgentPart() == UserAgentParts::internalCueBackground()))
        if (RefPtr cueBox = lineageOfType<TextTrackCueBox>(el).first(); cueBox && cueBox->getCue() && cueBox->getCue()->track())
            return cueBox->getCue()->track()->embeddedStyleRuleSet();
#endif
    const Element* sn = kind == 2 ? scopeCursor.targetElement() : nullptr;
    auto* sr = kind == 1 ? el.shadowRoot() : (sn ? sn->containingShadowRoot() : el.containingShadowRoot());
    Scope* scope = !kind ? nullptr : (kind <= 2 ? (sr ? &sr->styleScope() : (sn ? &sn->document().styleScope() : nullptr)) : ((sr && sr->mode() == ShadowRootMode::UserAgent && sr->host()) ? &Scope::forNode(*sr->host()) : nullptr));
    auto* sets = scope ? &scope->resolver().ruleSets() : nullptr;
    return (sets && (kind != 2 || sets->isAuthorStyleDefined())) ? sets->styleForDeclarationOrigin(static_cast<DeclarationOrigin>(sub & 3)) : nullptr;
}

bool ElementRuleCollectorFacade::acquireRuleSetForVisit(ElementCursor scopeCursor, uint8_t kind, uint8_t sub, uint8_t bucketMode, uint64_t& outSlotAndMeta) {
    auto& state = static_cast<ElementRuleCollectorState&>(*this);
    const RuleSet* rs = (!kind && sub < 7) ? (sub == 5 ? state.collector.m_authorStyle.ptr() : (sub == 0 ? (state.collector.m_isPrintStyle ? UserAgentStyle::sheets().defaultPrintStyle.get() : UserAgentStyle::sheets().defaultStyle.get()) : (sub == 4 ? state.collector.m_userStyle.get() : (sub == 2 ? state.collector.m_userAgentMediaQueryStyle.get() : (sub == 6 ? state.collector.m_quirkStyle.get() : (sub == 1 ? (state.isQuirksMode ? UserAgentStyle::sheets().defaultQuirksStyle.get() : nullptr) : state.collector.m_dynamicViewTransitionsStyle.get())))))) : resolveNonDirectRuleSet(state.elementRef, scopeCursor, kind, sub);
    if (!rs || !rs->ruleCount()) return false;
    const auto& holder = rs->swiftHolder();
    if (bucketMode >= 1 && bucketMode <= 4 && !((holder.shadowBucketMask == 0xFF ? (holder.shadowBucketMask = static_cast<uint8_t>(holder.impl.op(8, 0, 0))) : holder.shadowBucketMask) & (1u << (bucketMode - 1)))) return false;
    uint32_t slot = (rs == state.activeRuleSet && !state.visitedRuleSets.isEmpty()) ? static_cast<uint32_t>(state.visitedRuleSets.size() - 1) : static_cast<uint32_t>(state.visitedRuleSets.size());
    if (slot == state.visitedRuleSets.size()) {
        state.activeRuleSet = rs;
        state.visitedRuleSets.append(rs);
    }
    outSlotAndMeta = static_cast<uint64_t>(slot) | (holder.disabledNonZero ? (1ull << 31) : 0ull) | (!rs->m_isBuilding ? (static_cast<uint64_t>(holder.frozenId) << 32) : 0ull);
    return true;
}

uint64_t ElementRuleCollectorFacade::evalOrCheck(uint8_t op, const Element* scopeRoot, uint32_t arg0, uint32_t arg1, uint64_t arg2) {
    auto& state = static_cast<ElementRuleCollectorState&>(*this);
    if (op == 7) {
        if (arg0 < state.visitedRuleSets.size())
            state.session.bindVisitedRuleSet(state.visitedRuleSets[arg0]->swiftHolder().impl);
        return 0;
    }
    if (op == 1) {
        for (uint32_t cqId = arg2 & 0xFF'FFFFu; state.activeRuleSet && cqId; cqId = state.activeRuleSet->m_containerQueries[cqId - 1].parent) if (!evalContainerQuery(state.elementRef, state.activeRuleSet->m_containerQueries[cqId - 1].containerRule->containerQuery(), !(arg1 & 0xC000'0000u) ? ContainerQueryEvaluator::SelectionMode::Element : ((arg1 & 0x4000'0000u) ? ContainerQueryEvaluator::SelectionMode::PartPseudoElement : ((state.activeRuleSet->m_styleRules[arg0 - 1]->selectorList().storage() && (arg1 & 0xFFFFu) < state.activeRuleSet->m_styleRules[arg0 - 1]->selectorList().componentCount() && !WebCore::cssSelectorStorageQuery(state.activeRuleSet->m_styleRules[arg0 - 1]->selectorList().storage()->mutableSelf(), 10, arg1 & 0xFFFFu)) ? ContainerQueryEvaluator::SelectionMode::PseudoElement : ContainerQueryEvaluator::SelectionMode::Element)), static_cast<ScopeOrdinal>(static_cast<int8_t>(arg2 >> 24)), state.collector.m_selectorMatchingState ? &state.collector.m_selectorMatchingState->containerQueryEvaluationState : nullptr, &state.cqCache, &state.cqCacheNext)) return 0;
        return 1;
    }
    if (op == 2 && state.activeRuleSet && arg0 && arg0 <= state.activeRuleSet->m_styleRules.size()) [[likely]]
        if (uint64_t fast = runCollectorJITOrSlow(state.elementRef, state.collector.m_matchedPseudoElements, state.collector.m_pseudoElementBoxGeneration, state.collector.m_styleRelations, state.activeRuleSet->m_styleRules[arg0 - 1].get(), scopeRoot, arg1, arg2, state.jitContext, false, state.jitEnabled); fast != UINT64_MAX) [[likely]]
            return fast;
    return state.collector.facadeEvalOrCheckSlow(op, state.activeRuleSet, scopeRoot, arg0, arg1, arg2, state.lastImplicitScopeRoot, state.jitContext);
}

uint64_t ElementRuleCollectorFacade::disabledWord(uint32_t wordIndex) const {
    auto& state = static_cast<const ElementRuleCollectorState&>(*this);
    return (state.activeRuleSet && wordIndex < state.activeRuleSet->swiftHolder().disabledWords.size()) ? state.activeRuleSet->swiftHolder().disabledWords[wordIndex] : 0ull;
}

uint64_t ElementRuleCollectorFacade::checkRuleFast(uint32_t styleRuleToken, uint32_t baseSelIdx, int8_t scopeOrdinal) {
    auto& state = static_cast<ElementRuleCollectorState&>(*this);
    if (!state.activeRuleSet || !styleRuleToken || styleRuleToken > state.activeRuleSet->m_styleRules.size()) return 0;
    const auto& styleRule = state.activeRuleSet->m_styleRules[styleRuleToken - 1].get();
#if ENABLE(CSS_SELECTOR_JIT)
    if (state.jitEnabled && static_cast<ScopeOrdinal>(scopeOrdinal) != ScopeOrdinal::Shadow) {
        auto* compiled = styleRule.compiledSelectorIfExists((baseSelIdx >> 16) & 0x3FFFu);
        if (!compiled || compiled->status == SelectorCompilationStatus::NotCompiled) [[unlikely]] compiled = &compileRuleSelectorSlow(styleRule, baseSelIdx);
        unsigned spec = 0;
        if (compiled->status == SelectorCompilationStatus::SimpleSelectorChecker) [[likely]] return compiled->wasUsed(), (SelectorCompiler::ruleCollectorSimpleSelectorChecker(*compiled, &state.elementRef, &spec) ? ((1ull << 62) | (1ull << 61) | (spec & 0x3FFF'FFFFull)) : 0ull);
        if (compiled->status != SelectorCompilationStatus::CannotCompile) return runCollectorJITOrSlow(state.elementRef, state.collector.m_matchedPseudoElements, state.collector.m_pseudoElementBoxGeneration, state.collector.m_styleRelations, styleRule, nullptr, baseSelIdx, static_cast<uint8_t>(scopeOrdinal), state.jitContext, false, true);
    }
#endif
    if (!state.isQuirksMode && !state.collector.m_pseudoElementRequest && !(baseSelIdx & 0x8000'0000u) && styleRule.selectorList().storage())
        if (int8_t fast = elementMatchesRightmostCompoundFast(state.elementRef, *styleRule.selectorList().storage(), false, baseSelIdx & 0xFFFFu, nullptr, scopeOrdinal); fast >= 0)
            return fast ? (1ull << 62) : 0ull;
    return UINT64_MAX;
}

void ElementRuleCollectorFacade::commitStep(uint8_t op, uint32_t ruleSetSlot, uint32_t arg0, uint32_t arg1, int32_t arg2) {
    static_cast<ElementRuleCollectorState&>(*this).collector.facadeCommitStep(op, (op == 3 && ruleSetSlot < static_cast<ElementRuleCollectorState&>(*this).visitedRuleSets.size()) ? static_cast<ElementRuleCollectorState&>(*this).visitedRuleSets[ruleSetSlot] : nullptr, arg0, arg1, arg2);
}

uint64_t ElementRuleCollectorFacade::collectorMatchOp(ElementCursor a, ElementCursor, const CSSSelectorListStorage* sublist, uint32_t arg, uint8_t op, const AtomString& name) {
    auto& c = static_cast<ElementRuleCollectorState&>(*this).collector;
    return (op == 1 || op == 3) ? (op == 1 ? (c.m_pseudoElementRequest ? packScrollbarState(c.m_pseudoElementRequest->scrollbarState()) : 0) : (a.targetElement() && arg == 4 && c.m_pseudoElementRequest && classListForNamedViewTransitionPseudoElement(protect(a.targetElement()->document()), c.m_pseudoElementRequest->nameOrPart()).contains(name))) : dispatchCommonMatchOp(c.m_styleRelations, c.m_selectorMatchingState, a, sublist, arg, op);
}

int8_t ElementRuleCollectorFacade::runHasArgumentFast(ElementCursor element, ElementCursor scopeRoot, const CSSSelectorListStorage& sublist, uint32_t subStart, uint32_t, uint64_t flags) {
    return evalHasArgumentFast(static_cast<ElementRuleCollectorState&>(*this).collector.m_selectorMatchingState, nullptr, element, scopeRoot, sublist, subStart, flags, static_cast<ElementRuleCollectorState&>(*this).collector.m_mode, false, ScopeOrdinal::Element, &static_cast<ElementRuleCollectorState&>(*this).collector.m_styleRelations, &static_cast<ElementRuleCollectorState&>(*this).hasContext);
}

[[clang::noinline]] uint64_t ElementRuleCollector::facadeEvalOrCheckSlow(uint8_t op, const RuleSet* ruleSet, const Element* scopeRoot, uint32_t arg0, uint32_t arg1, uint64_t arg2, Element*& outImplicitRoot, SelectorChecker::CheckingContext& context) {
    if (op == 6) {
        if (ruleSet)
            return resolveImplicitScope(ruleSet->m_scopeRules, arg0, element(), arg1, outImplicitRoot);
        outImplicitRoot = nullptr;
        return 0;
    }
    return (ruleSet && arg0 && arg0 <= ruleSet->m_styleRules.size()) ? runCollectorJITOrSlow(element(), m_matchedPseudoElements, m_pseudoElementBoxGeneration, m_styleRelations, ruleSet->m_styleRules[arg0 - 1].get(), scopeRoot, arg1, arg2, context, true, element().document().settings().cssSelectorJITCompilerEnabled()) : 0;
}

void ElementRuleCollector::facadeCommitStep(uint8_t op, const RuleSet* ruleSet, uint32_t arg0, uint32_t arg1, int32_t arg2) {
    if (op == 1) return m_matchedPseudoElements.add(EnumSet<PseudoElementType>::fromRaw(static_cast<EnumSet<PseudoElementType>::StorageType>(static_cast<uint64_t>(arg0) | (static_cast<uint64_t>(arg1) << 32))) & allPublicPseudoElementTypes), (arg2 ? (void)(m_pseudoElementBoxGeneration = PseudoElementBoxGeneration::Normal) : void());
    if (op == 3) return (ruleSet && arg0 && arg0 <= ruleSet->m_styleRules.size()) ? (m_mode == SelectorChecker::Mode::CollectingRules ? m_matchedRuleList.append(ruleSet->m_styleRules[arg0 - 1].get()) : addMatchedProperties({ ruleSet->m_styleRules[arg0 - 1]->properties(), static_cast<uint8_t>((arg1 >> 4) & 0xFu), static_cast<PropertyAllowlist>((arg1 >> 8) & 0xFu), static_cast<ScopeOrdinal>(arg2), FromStyleAttribute::No, static_cast<CascadeLayerPriority>(arg1 >> 16), ((arg1 >> 12) & 1u) ? IsStartingStyle::Yes : IsStartingStyle::No }, static_cast<DeclarationOrigin>(arg1 & 0xFu))) : void();
    if (arg2) return addElementInlineStyleProperties(static_cast<bool>(arg0));
    if (auto* styledElement = dynamicDowncast<StyledElement>(element())) {
        if (auto* phs = styledElement->presentationalHintStyle()) addElementStyleProperties(phs, RuleSet::cascadeLayerPriorityForPresentationalHints, (!styledElement->isSVGElement() || phs->refCount() > 4) ? IsCacheable::Yes : IsCacheable::Partially);
        addElementStyleProperties(styledElement->additionalPresentationalHintStyle(), RuleSet::cascadeLayerPriorityForPresentationalHints);
        if (auto* htmlElement = dynamicDowncast<HTMLElement>(element())) if (auto textDirection = computeTextDirectionIfDirIsAuto(*htmlElement)) addMatchedProperties({ *textDirection == TextDirection::LTR ? leftToRightDeclarationSingleton() : rightToLeftDeclarationSingleton() }, DeclarationOrigin::Author);
    }
}

ElementRuleCollector::ElementRuleCollector(const Element& element, const ScopeRuleSets& ruleSets, SelectorMatchingState* selectorMatchingState, SelectorChecker::Mode mode)
    : m_element(element)
    , m_authorStyle(ruleSets.authorStyle())
    , m_userStyle(ruleSets.userStyle())
    , m_quirkStyle(ruleSets.quirkStyle())
    , m_userAgentMediaQueryStyle(ruleSets.userAgentMediaQueryStyle())
    , m_dynamicViewTransitionsStyle(ruleSets.dynamicViewTransitionsStyle())
    , m_scopeRuleSets(&ruleSets)
    , m_selectorMatchingState(selectorMatchingState)
    , m_mode(mode)
    , m_result(MatchResult::create(element.isLink()))
{
}

ElementRuleCollector::ElementRuleCollector(const Element& element, Ref<const RuleSet>&& authorStyle, SelectorMatchingState* selectorMatchingState, SelectorChecker::Mode mode)
    : m_element(element)
    , m_authorStyle(WTF::move(authorStyle))
    , m_selectorMatchingState(selectorMatchingState)
    , m_mode(mode)
    , m_result(MatchResult::create(element.isLink()))
{
}

const MatchResult& ElementRuleCollector::matchResult() const
{
    ASSERT(m_mode == SelectorChecker::Mode::ResolvingStyle);
    return m_result;
}

Ref<MatchResult> ElementRuleCollector::releaseMatchResult()
{
    return WTF::move(m_result);
}

const Vector<Ref<const StyleRule>>& ElementRuleCollector::matchedRuleList() const
{
    ASSERT(m_mode == SelectorChecker::Mode::CollectingRules);
    return m_matchedRuleList;
}

inline void ElementRuleCollector::addElementStyleProperties(const StyleProperties* propertySet, CascadeLayerPriority priority, IsCacheable isCacheable, FromStyleAttribute fromStyleAttribute)
{
    if (!propertySet || propertySet->isEmpty())
        return;

    auto matchedProperty = MatchedProperties { *propertySet };
    matchedProperty.cascadeLayerPriority = priority;
    matchedProperty.fromStyleAttribute = fromStyleAttribute;
    matchedProperty.isCacheable = isCacheable;
    addMatchedProperties(WTF::move(matchedProperty), DeclarationOrigin::Author);
}

Vector<MatchedProperties>& ElementRuleCollector::declarationsForOrigin(DeclarationOrigin declarationOrigin)
{
    switch (declarationOrigin) {
    case DeclarationOrigin::UserAgent: return m_result->userAgentDeclarations;
    case DeclarationOrigin::User: return m_result->userDeclarations;
    case DeclarationOrigin::Author: return m_result->authorDeclarations;
    case DeclarationOrigin::Quirk: return m_result->quirkDeclarations;
    }
    ASSERT_NOT_REACHED();
    return m_result->authorDeclarations;
}

void ElementRuleCollector::addElementInlineStyleProperties(bool includeSMILProperties)
{
    auto* styledElement = dynamicDowncast<StyledElement>(element());
    if (!styledElement)
        return;

    if (auto* inlineStyle = styledElement->inlineStyle()) {
        auto isInlineStyleCacheable = inlineStyle->isMutable() ? IsCacheable::No : IsCacheable::Yes;
        addElementStyleProperties(inlineStyle, RuleSet::cascadeLayerPriorityForUnlayered, isInlineStyleCacheable, FromStyleAttribute::Yes);
    }

    if (includeSMILProperties) {
        if (auto* svgElement = dynamicDowncast<SVGElement>(element()))
            addElementStyleProperties(protect(svgElement->animatedSMILStyleProperties()), RuleSet::cascadeLayerPriorityForUnlayered, IsCacheable::No);
    }
}

void ElementRuleCollector::addMatchedProperties(MatchedProperties&& matchedProperties, DeclarationOrigin declarationOrigin)
{
    auto& declarations = declarationsForOrigin(declarationOrigin);
    if (!declarations.isEmpty() && declarations.last() == matchedProperties)
        return;
    if (matchedProperties.isStartingStyle == IsStartingStyle::Yes)
        m_result->hasStartingStyle = true;

    if (matchedProperties.isCacheable == IsCacheable::Partially && !m_result->isCompletelyNonCacheable) {
        for (auto property : matchedProperties.properties.get())
            m_result->nonCacheablePropertyIds.append(property.id());
    }
    if (matchedProperties.isCacheable == IsCacheable::No) {
        m_result->isCompletelyNonCacheable = true;
        m_result->nonCacheablePropertyIds.clear();
    }

    declarations.append(WTF::move(matchedProperties));
}

void ElementRuleCollector::addAuthorKeyframeRules(const StyleRuleKeyframe& keyframe)
{
    ASSERT(m_result->authorDeclarations.isEmpty());
    auto propertyAllowlist = m_pseudoElementRequest ? propertyAllowlistForPseudoElement(m_pseudoElementRequest->type()) : PropertyAllowlist::None;
    m_result->authorDeclarations.append({ keyframe.properties(), SelectorChecker::MatchAll, propertyAllowlist });
}

uint32_t ElementRuleCollector::runCollector(uint8_t entryOp, bool matchAuthorAndUserStyles, bool includeSMILProperties) {
    ElementCursorScope cursorScope;
    ElementRuleCollectorState state { *this, element(), m_mode, m_scopeRuleSets ? &m_scopeRuleSets->rawSwiftHolder() : nullptr };
    auto& docRef = element().document();
    state.jitContext.selectorMatchingState = m_selectorMatchingState;
    state.isQuirksMode = docRef.inQuirksMode();
    if (m_pseudoElementRequest) {
        state.jitContext.setRequestedPseudoElement(m_pseudoElementRequest->identifier());
        state.jitContext.scrollbarState = m_pseudoElementRequest->scrollbarState();
        state.jitContext.classList = isNamedViewTransitionPseudoElement(m_pseudoElementRequest->identifier()) ? classListForNamedViewTransitionPseudoElement(protect(docRef), m_pseudoElementRequest->nameOrPart()) : Vector<AtomString> { };
    }
#if ENABLE(CSS_SELECTOR_JIT)
    state.jitEnabled = docRef.settings().cssSelectorJITCompilerEnabled();
#endif
    bool hasFocusCheck = docRef.focusedElement() || InspectorInstrumentation::hasFrontends(), frameFocused = hasFocusCheck && docRef.frame() && docRef.frame()->selection().isFocusedAndActive();
    const auto* shadowHostRS = element().shadowRoot() ? element().shadowRoot()->styleScope().resolver().ruleSets().styleForDeclarationOrigin(DeclarationOrigin::Author) : nullptr;
    return WebCore::swiftElementCollectorMatchRules(state.session, state, makeElementCursor(element()), m_selectorMatchingState ? m_selectorMatchingState->selectorFilter.filterBytes() : std::span<const uint8_t> { }, m_pseudoElementRequest ? m_pseudoElementRequest->nameOrPart() : nullAtom(), (m_pseudoElementRequest ? ((static_cast<uint64_t>(std::to_underlying(m_pseudoElementRequest->type())) << 16) | (static_cast<uint64_t>(m_pseudoElementRequest->nameOrPart().isNull() ? 0 : m_pseudoElementRequest->nameOrPart().existingHash()) << 32) | (1ull << 9) | (m_pseudoElementRequest->type() == PseudoElementType::UserAgentPartFallback ? (1ull << 11) : 0) | (isNamedViewTransitionPseudoElement(m_pseudoElementRequest->identifier()) ? (1ull << 13) : 0)) : (0xFFull << 16)) | (entryOp & 7u) | (static_cast<uint64_t>(std::to_underlying(m_mode) & 7u) << 3) | (m_shouldIncludeEmptyRules ? (1ull << 6) : 0) | (matchAuthorAndUserStyles ? (1ull << 7) : 0) | (includeSMILProperties ? (1ull << 8) : 0) | (m_selectorMatchingState ? (1ull << 10) : 0) | (1ull << 14) | ((hasFocusCheck && (InspectorInstrumentation::forcePseudoState(element(), CSSSelector::PseudoClass::Focus) || (frameFocused && (element().focused() || (element().shadowRoot() && element().shadowRoot()->containsFocusedElement()))))) ? (1ull << 15) : 0) | (m_userAgentMediaQueryStyle ? (1ull << 24) : 0) | (m_dynamicViewTransitionsStyle ? (1ull << 25) : 0) | ((m_userStyle || (element().isInShadowTree() && (docRef.extensionStyleSheets().pageUserSheet() || !docRef.extensionStyleSheets().injectedUserStyleSheets().isEmpty() || !docRef.extensionStyleSheets().documentUserStyleSheets().isEmpty()))) ? (1ull << 26) : 0) | ((m_quirkStyle || (element().isInShadowTree() && !docRef.extensionStyleSheets().quirkStyleSheets().isEmpty())) ? (1ull << 27) : 0) | ((state.isQuirksMode && UserAgentStyle::sheets().defaultQuirksStyle) ? (1ull << 28) : 0) | ((hasFocusCheck && (InspectorInstrumentation::forcePseudoState(element(), CSSSelector::PseudoClass::FocusVisible) || (frameFocused && element().hasFocusVisible()))) ? (1ull << 29) : 0) | ((shadowHostRS && shadowHostRS->ruleCount() && ((shadowHostRS->swiftHolder().shadowBucketMask == 0xFF ? (shadowHostRS->swiftHolder().shadowBucketMask = static_cast<uint8_t>(shadowHostRS->swiftHolder().impl.op(8, 0, 0))) : shadowHostRS->swiftHolder().shadowBucketMask) & 1u)) ? (1ull << 31) : 0)
#if ENABLE(FULLSCREEN_API)
        | ((docRef.fullscreenIfExists() && docRef.fullscreenIfExists()->fullscreenElement()) ? (1ull << 30) : 0)
#endif
#if ENABLE(CSS_SELECTOR_JIT)
        | (state.jitEnabled ? (1ull << 12) : 0)
#endif
        );
}

void ElementRuleCollector::matchAllRules(bool matchAuthorAndUserStyles, bool includeSMILProperties)
{
    runCollector(0, matchAuthorAndUserStyles, includeSMILProperties);
}

void ElementRuleCollector::matchUARules()
{
    runCollector(1);
}

void ElementRuleCollector::matchAuthorRules()
{
    runCollector(2);
}

void ElementRuleCollector::matchUserRules()
{
    runCollector(3);
}

void ElementRuleCollector::matchQuirkRules()
{
    if (m_quirkStyle) runCollector(4);
}

bool ElementRuleCollector::matchesAnyAuthorRules()
{
    return runCollector(5) || (m_mode == SelectorChecker::Mode::StyleInvalidation && !m_matchedPseudoElements.isEmpty());
}

void PageRuleCollector::matchAllPageRules(int pageIndex)
{
    auto matchList = WebCore::SwiftPageMatchList::init();
    for (auto* rules : { UserAgentStyle::sheets().defaultPrintStyle.get(), m_ruleSets.userStyle(), m_ruleSets.isAuthorStyleDefined() ? &m_ruleSets.authorStyle() : nullptr }) {
        uint32_t n = rules ? WebCore::pageRuleCollectorBeginMatch(matchList, rules->swiftHolder().impl, pageIndex, m_rootWritingMode.isAnyLeftToRight()) : 0;
        for (uint32_t i = 0; i < n; ++i)
            if (uint32_t idx = matchList.indexAt(i); idx < rules->m_pageRules.size() && !rules->m_pageRules[idx]->properties().isEmpty())
                m_result->authorDeclarations.append(MatchedProperties { Ref { rules->m_pageRules[idx]->properties() } });
    }
}

static constinit std::array<std::array<uint8_t, 16384>, 4> s_invBloomPools { };
static size_t s_invBloomPoolDepth { 0 };

SelectorMatchingState::SelectorMatchingState() noexcept {
    RELEASE_ASSERT(isMainThread());
    ++WebCore::detail::g_cursorTable.scopeDepth;
}

SelectorMatchingState::~SelectorMatchingState() {
    RELEASE_ASSERT(isMainThread());
    if (!--WebCore::detail::g_cursorTable.scopeDepth) WebCore::detail::g_cursorTable.reset();
}

static SelectorMatchingState& invalidationMatchingState(bool reset = false) {
    static NeverDestroyed<SelectorMatchingState> state;
    [[maybe_unused]] static const bool unscoped = [] {
        --WebCore::detail::g_cursorTable.scopeDepth;
        return true;
    }();
    return (reset && std::exchange(s_invalidationStateDirty, false)) ? (state->hasPseudoClassMatchCache.clear(), state->hasPseudoClassSelectorFilters.clear(), state.get()) : state.get();
}

static void invalidateShadowPartsRecursive(ShadowRoot& sr) {
    for (auto& el : descendantsOfType<Element>(sr)) {
        if (el.hasAttributesWithoutUpdate() && el.hasAttributeWithoutSynchronization(HTMLNames::partAttr) && !el.partNames().isEmpty()) el.invalidateStyle();
        if (el.shadowRoot() && !el.shadowRoot()->isUserAgentShadowRoot() && !el.shadowRoot()->partMappings().isEmpty()) invalidateShadowPartsRecursive(*el.shadowRoot());
    }
}

void styleInvalidationElementMutate(Element& element, uint8_t op, uint32_t count) {
    if (op == 4 && element.isInShadowTree() && element.containingShadowRoot() && element.containingShadowRoot()->host()->isConnected()) protect(Style::Scope::forNode(Ref { *element.containingShadowRoot()->host() }))->resolver();
    else if (op == 5) element.document().incrementStyleInvalidationTraversalCountForTesting(count);
    else if (op == 6) element.styleResolver().ruleSets().isInvalidatingStyleWithRuleSets() = static_cast<bool>(count);
    else if (op == 7 && element.containingShadowRoot()) invalidateShadowPartsRecursive(*element.containingShadowRoot());
}

Element* styleInvalidationSlotElementAt(const Element& element, uint32_t index) {
    if (index == UINT32_MAX) return element.assignedSlot();
    if (auto* slot = dynamicDowncast<HTMLSlotElement>(element); slot && slot->assignedNodes())
        for (auto& node : *slot->assignedNodes())
            if (auto* el = dynamicDowncast<Element>(node); el && !index--)
                return el;
    return nullptr;
}

int8_t styleInvalidationTryJITOrHas([[maybe_unused]] ElementCursor element, [[maybe_unused]] ElementCursor scopeRoot, [[maybe_unused]] const CSSSelectorListStorage& storage, [[maybe_unused]] uint32_t startIndex, uint32_t, uint8_t mode) {
    RELEASE_ASSERT(isMainThread());
    if (!s_invBloomPoolDepth) return mode >= 2 ? 0 : -1;
    if (mode) {
        s_invalidationStateDirty |= mode == 1 || static_cast<bool>((mode - 2u) & 3u);
        return mode >= 2 ? static_cast<int8_t>(runHasCacheOrFilterOp(&invalidationMatchingState(), element, storage, startIndex, (mode - 2u) & 3u, (mode - 2u) >> 2)) : evalHasArgumentFast(&invalidationMatchingState(), nullptr, element, scopeRoot, storage, startIndex, 0, SelectorChecker::Mode::StyleInvalidation, false, ScopeOrdinal::Element, nullptr);
    }
#if ENABLE(CSS_SELECTOR_JIT)
    if (auto* compiled = (element.targetElement() && startIndex < storage.recordCount() && element.targetElement()->document().settings().cssSelectorJITCompilerEnabled()) ? ensureCompiledHasSlot(storage, startIndex, 2) : nullptr) {
        unsigned spec = (compiled->wasUsed(), 0u);
        if (compiled->status == SelectorCompilationStatus::SimpleSelectorChecker) return SelectorCompiler::ruleCollectorSimpleSelectorChecker(*compiled, element.targetElement(), &spec) ? 1 : 0;
        SelectorChecker::CheckingContext invCtx { SelectorChecker::Mode::StyleInvalidation };
        invCtx.selectorMatchingState = &invalidationMatchingState();
        s_invalidationStateDirty = true;
        return SelectorCompiler::ruleCollectorSelectorCheckerWithCheckingContext(*compiled, element.targetElement(), &invCtx, &spec) ? 1 : 0;
    }
#endif
    return -1;
}

ScopeRuleSets::ScopeRuleSets(Resolver& styleResolver)
    : m_authorStyle(RuleSet::create())
    , m_styleResolver(styleResolver)
    , m_swift(makeUniqueRef<SwiftScopeRuleSetsHolder>())
{
}

ScopeRuleSets::~ScopeRuleSets()
{
    RELEASE_ASSERT(!m_isInvalidatingStyleWithRuleSets);
}

RuleSet* ScopeRuleSets::userAgentMediaQueryStyle() const
{
    updateUserAgentMediaQueryStyleIfNeeded();
    return m_userAgentMediaQueryStyle.get();
}

void ScopeRuleSets::updateUserAgentMediaQueryStyleIfNeeded() const
{
    auto& userAgentSheets = UserAgentStyle::sheets();
    if (!userAgentSheets.mediaQueryStyleSheet)
        return;

    auto ruleCount = userAgentSheets.mediaQueryStyleSheet->ruleCount();
    if (m_userAgentMediaQueryStyle && ruleCount == m_userAgentMediaQueryRuleCountOnUpdate)
        return;
    m_userAgentMediaQueryRuleCountOnUpdate = ruleCount;

    auto& mediaQueryEvaluator = m_styleResolver->mediaQueryEvaluator();

    m_userAgentMediaQueryStyle = RuleSet::create();

    RuleSetBuilder builder(protect(*m_userAgentMediaQueryStyle), mediaQueryEvaluator, protect(m_styleResolver).ptr());
    builder.addRulesFromSheet(*userAgentSheets.mediaQueryStyleSheet);
}

RuleSet* ScopeRuleSets::dynamicViewTransitionsStyle() const
{
    return m_dynamicViewTransitionsStyle.get();
}

RuleSet* ScopeRuleSets::userStyle() const
{
    if (m_usesSharedUserStyle)
        return protect(m_styleResolver->document().styleScope())->resolver().ruleSets().userStyle();
    return m_userStyle.get();
}

RuleSet* ScopeRuleSets::quirkStyle() const
{
    if (m_usesSharedUserStyle)
        return protect(m_styleResolver->document().styleScope())->resolver().ruleSets().quirkStyle();
    return m_quirkStyle.get();
}

RuleSet* ScopeRuleSets::styleForDeclarationOrigin(DeclarationOrigin origin)
{
    switch (origin) {
    case DeclarationOrigin::Author:
        return m_authorStyle.get();

    case DeclarationOrigin::User:
        return userStyle();

    case DeclarationOrigin::Quirk:
        return quirkStyle();

    case DeclarationOrigin::UserAgent:
        return userAgentMediaQueryStyle();
    }

    ASSERT_NOT_REACHED();
    return nullptr;
}

const Vector<InvalidationRuleSet>* ScopeRuleSets::pseudoClassInvalidationRuleSets(const PseudoClassInvalidationKey& pseudoClassKey) const
{
    features();
    return m_pseudoClassInvalidationRuleSets.ensure(pseudoClassKey, [&] -> std::unique_ptr<Vector<InvalidationRuleSet>> {
        const std::array<const RuleSet*, 5> origins { UserAgentStyle::sheets().defaultStyle.get(), userAgentMediaQueryStyle(), m_authorStyle.get(), userStyle(), quirkStyle() };
        Vector<InvalidationRuleSet> out;
        uint32_t gc = WebCore::swiftBeginPseudoClassInvalidationBuild(m_swift->impl, static_cast<uint16_t>(std::get<0>(pseudoClassKey)), std::get<1>(pseudoClassKey), std::get<2>(pseudoClassKey));
        for (uint32_t g = 0; g < gc; ++g) {
            auto rs = RuleSet::create();
            uint64_t hdr = m_swift->impl.pseudoGroupHeaderAt(g);
            for (uint32_t r = 0; r < (hdr & 0xFFFF'FFFFull); ++r)
                if (uint64_t src = m_swift->impl.pseudoGroupRuleSourceAt(g, r); (src >> 32) < origins.size() && origins[src >> 32] && static_cast<uint32_t>(src) && static_cast<uint32_t>(src) <= origins[src >> 32]->m_styleRules.size())
                    rs->m_styleRules.append(origins[src >> 32]->m_styleRules[static_cast<uint32_t>(src) - 1]), m_swift->impl.commitPseudoGroupRule(g, r, rs->m_swift->impl, ++rs->m_ruleCount, computeStyleRuleFlags(rs->m_styleRules.last()));
            if (rs->m_ruleCount) out.append({ WTF::move(rs), ((hdr >> 40) & 1u) ? IsNegation::Yes : IsNegation::No });
        }
        return out.isEmpty() ? nullptr : makeUnique<Vector<InvalidationRuleSet>>(WTF::move(out));
    }).iterator->value.get();
}

const HashSet<AtomString>& ScopeRuleSets::customPropertyNamesInStyleContainerQueries() const
{
    if (!m_customPropertyNamesInStyleContainerQueries) {
        features();
        m_customPropertyNamesInStyleContainerQueries.emplace();
        uint32_t i = 0;
        AtomString atom;
        while (!(atom = m_swift->impl.featureAtomAt(i++)).isNull()) m_customPropertyNamesInStyleContainerQueries->add(WTF::move(atom));
    }
    return *m_customPropertyNamesInStyleContainerQueries;
}

SelectorsForStyleAttribute ScopeRuleSets::selectorsForStyleAttribute() const
{
    features();
    return static_cast<SelectorsForStyleAttribute>(m_swift->impl.selectorsForStyleAttribute());
}

bool ScopeRuleSets::hasSelectorForAttribute(const AtomString& attributeName, bool isHTML) const {
    features();
    return m_swift->impl.hasSelectorForAttribute(atomStringIdentity(attributeName), isHTML);
}

void ScopeRuleSets::initializeUserStyle()
{
    Ref styleResolver = m_styleResolver;
    CheckedRef extensionStyleSheets = protect(styleResolver->document())->extensionStyleSheets();
    auto& mediaQueryEvaluator = styleResolver->mediaQueryEvaluator();

    auto userStyle = RuleSet::create();

    if (RefPtr pageUserSheet = extensionStyleSheets->pageUserSheet()) {
        RuleSetBuilder builder(userStyle, mediaQueryEvaluator, styleResolver.ptr());
        builder.addRulesFromSheet(protect(pageUserSheet->contents()));
    }

#if ENABLE(APP_BOUND_DOMAINS)
    RefPtr page = styleResolver->document().page();
    RefPtr localMainFrame = page ? dynamicDowncast<LocalFrame>(page->mainFrame()) : nullptr;
    if (!extensionStyleSheets->injectedUserStyleSheets().isEmpty() && page && localMainFrame && localMainFrame->loader().client().shouldEnableInAppBrowserPrivacyProtections())
        protect(styleResolver->document())->addConsoleMessage(MessageSource::Security, MessageLevel::Warning, "Ignoring user style sheet for non-app bound domain."_s);
    else {
        collectRulesFromUserStyleSheets(extensionStyleSheets->injectedUserStyleSheets(), userStyle, mediaQueryEvaluator);
        if (page && localMainFrame && !extensionStyleSheets->injectedUserStyleSheets().isEmpty())
            localMainFrame->loader().client().notifyPageOfAppBoundBehavior();
    }
#else
    collectRulesFromUserStyleSheets(extensionStyleSheets->injectedUserStyleSheets(), userStyle, mediaQueryEvaluator);
#endif
    collectRulesFromUserStyleSheets(extensionStyleSheets->documentUserStyleSheets(), userStyle, mediaQueryEvaluator);

    if (userStyle->ruleCount() > 0 || userStyle->m_pageRules.size() > 0)
        m_userStyle = WTF::move(userStyle);

    auto quirkStyle = RuleSet::create();
    {
        RuleSetBuilder quirkBuilder(quirkStyle, mediaQueryEvaluator, styleResolver.ptr());
        for (auto& sheet : extensionStyleSheets->quirkStyleSheets())
            quirkBuilder.addRulesFromSheet(protect(sheet->contents()));
    }
    if (quirkStyle->ruleCount() > 0)
        m_quirkStyle = WTF::move(quirkStyle);
}

void ScopeRuleSets::collectRulesFromUserStyleSheets(const Vector<Ref<CSSStyleSheet>>& userSheets, RuleSet& userStyle, const MQ::MediaQueryEvaluator& mediaQueryEvaluator)
{
    RuleSetBuilder builder(userStyle, mediaQueryEvaluator, protect(m_styleResolver).ptr());
    for (auto& sheet : userSheets) {
        ASSERT(sheet->contents().isUserStyleSheet());
        builder.addRulesFromSheet(protect(sheet->contents()));
    }
}

void ScopeRuleSets::resetAuthorStyle()
{
    m_isAuthorStyleDefined = true;
    m_authorStyle = RuleSet::create();
}

void ScopeRuleSets::appendAuthorStyleSheets(std::span<const Ref<CSSStyleSheet>> styleSheets, MQ::MediaQueryEvaluator* mediaQueryEvaluator, InspectorCSSOMWrappers& inspectorCSSOMWrappers)
{
    {
        RuleSetBuilder builder(protect(*m_authorStyle), *mediaQueryEvaluator, protect(m_styleResolver).ptr(), RuleSetBuilder::ShrinkToFit::Enable);
        RefPtr<CSSStyleSheet> previous;
        for (auto& cssSheet : styleSheets) {
            ASSERT(!cssSheet->disabled());
            if (previous && &previous->contents() == &cssSheet->contents() && previous->mediaQueries().isEmpty() && cssSheet->mediaQueries().isEmpty()) {
                inspectorCSSOMWrappers.collectFromStyleSheetIfNeeded(cssSheet);
                continue;
            }
            builder.addRulesFromSheet(protect(cssSheet->contents()), cssSheet->sharedMediaQueries());
            inspectorCSSOMWrappers.collectFromStyleSheetIfNeeded(cssSheet);
            previous = cssSheet.ptr();
        }
    }
    collectFeatures();
}

void ScopeRuleSets::resetUserAgentMediaQueryStyle()
{
    m_userAgentMediaQueryStyle = nullptr;
}

bool ScopeRuleSets::hasViewportDependentMediaQueries() const
{
    return m_authorStyle->hasViewportDependentMediaQueries() || (m_userStyle && m_userStyle->hasViewportDependentMediaQueries()) || (m_quirkStyle && m_quirkStyle->hasViewportDependentMediaQueries()) || (m_userAgentMediaQueryStyle && m_userAgentMediaQueryStyle->hasViewportDependentMediaQueries());
}

bool ScopeRuleSets::hasContainerQueries() const
{
    return m_authorStyle->hasContainerQueries() || (m_userStyle && m_userStyle->hasContainerQueries()) || (m_quirkStyle && m_quirkStyle->hasContainerQueries()) || (m_userAgentMediaQueryStyle && m_userAgentMediaQueryStyle->hasContainerQueries());
}

bool ScopeRuleSets::hasScopeRules() const
{
    return m_authorStyle->hasScopeRules() || (m_userStyle && m_userStyle->hasScopeRules()) || (m_quirkStyle && m_quirkStyle->hasScopeRules()) || (m_userAgentMediaQueryStyle && m_userAgentMediaQueryStyle->hasScopeRules());
}

RefPtr<StyleRuleViewTransition> ScopeRuleSets::viewTransitionRule() const
{
    if (auto viewTransitionRule = m_authorStyle->viewTransitionRule())
        return viewTransitionRule;
    if (m_userStyle && m_userStyle->viewTransitionRule())
        return m_userStyle->viewTransitionRule();
    if (m_userAgentMediaQueryStyle && m_userAgentMediaQueryStyle->viewTransitionRule())
        return m_userAgentMediaQueryStyle->viewTransitionRule();
    return nullptr;
}

std::optional<DynamicMediaQueryEvaluationChanges> ScopeRuleSets::evaluateDynamicMediaQueryRules(const MQ::MediaQueryEvaluator& evaluator)
{
    std::optional<DynamicMediaQueryEvaluationChanges> evaluationChanges;

    auto evaluate = [&](RefPtr<RuleSet>&& ruleSet) {
        if (!ruleSet)
            return;
        if (auto changes = ruleSet->evaluateDynamicMediaQueryRules(evaluator)) {
            if (evaluationChanges)
                evaluationChanges->append(WTF::move(*changes));
            else
                evaluationChanges = changes;
        }
    };

    evaluate(&authorStyle());
    evaluate(userStyle());
    evaluate(quirkStyle());
    evaluate(userAgentMediaQueryStyle());

    return evaluationChanges;
}

void ScopeRuleSets::collectFeatures() const
{
    RELEASE_ASSERT(isMainThread());
    RELEASE_ASSERT(!m_isInvalidatingStyleWithRuleSets);

    m_features.clear();
    m_swift->impl.clearOriginRuleSets();
    const std::array<RuleSet*, 5> sets { UserAgentStyle::sheets().defaultStyle.get(), userAgentMediaQueryStyle(), m_authorStyle.get(), userStyle(), quirkStyle() };
    m_defaultStyleVersionOnFeatureCollection = UserAgentStyle::defaultStyleVersion;
    for (uint8_t i = 0; i < 5; ++i) if (RefPtr rs = sets[i]) m_features.add(rs->features()), m_swift->impl.bindOriginRuleSet(i, rs->swiftHolder().impl);
    m_swift->impl.collectFeatures();

    m_pseudoClassInvalidationRuleSets.clear();
    m_customPropertyNamesInStyleContainerQueries = std::nullopt;
}

NODELETE static bool shouldDirtyAllStyle(const Vector<Ref<StyleRuleBase>>& rules)
{
    for (auto& rule : rules) {
        if (auto* styleRuleMedia = dynamicDowncast<StyleRuleMedia>(rule)) {
            if (shouldDirtyAllStyle(styleRuleMedia->childRules()))
                return true;
            continue;
        }
        if (auto* styleRuleWithNesting = dynamicDowncast<StyleRuleWithNesting>(rule)) {
            if (shouldDirtyAllStyle(styleRuleWithNesting->nestedRules()))
                return true;
            continue;
        }
        if (!is<StyleRule>(rule))
            return true;
    }
    return false;
}

NODELETE static bool shouldDirtyAllStyle(const StyleSheetContents& sheet)
{
    for (auto& import : sheet.importRules()) {
        if (!import->styleSheet())
            continue;
        if (shouldDirtyAllStyle(*import->styleSheet()))
            return true;
    }
    if (shouldDirtyAllStyle(sheet.childRules()))
        return true;
    return false;
}

NODELETE static bool shouldDirtyAllStyle(const Vector<Ref<StyleSheetContents>>& sheets)
{
    for (auto& sheet : sheets) {
        if (shouldDirtyAllStyle(sheet))
            return true;
    }
    return false;
}

Invalidator::Invalidator(const Vector<Ref<StyleSheetContents>>& sheets, const MQ::MediaQueryEvaluator& mediaQueryEvaluator)
    : m_ownedRuleSet(RuleSet::create())
    , m_ruleSets({ { m_ownedRuleSet } })
    , m_dirtiesAllStyle(shouldDirtyAllStyle(sheets))
{
    if (m_dirtiesAllStyle)
        return;

    RuleSetBuilder ruleSetBuilder(*m_ownedRuleSet, mediaQueryEvaluator, nullptr, RuleSetBuilder::ShrinkToFit::Disable);

    for (auto& sheet : sheets)
        ruleSetBuilder.addRulesFromSheet(sheet);
}

Invalidator::Invalidator(const InvalidationRuleSetVector& ruleSets)
    : m_ruleSets(ruleSets)
{
    ASSERT(m_ruleSets.size());
}

Invalidator::~Invalidator() = default;

struct ScopedInvalidationSession {
    explicit ScopedInvalidationSession(SwiftScopeRuleSetsHolder* h, std::array<const AtomString*, 5> atoms = { }, std::array<const SpaceSplitString*, 2> classes = { }) : usePool(h && !h->invalidationInUse), inUse(usePool ? h->invalidationInUse : scratch, true), fallback(usePool ? std::nullopt : std::optional { WebCore::SwiftInvalidationSession::init() }), session(usePool ? h->invalidationSession : *fallback), activeContext(s_swiftActiveContext, SwiftActiveContext { &session, atoms, classes }), bloomPool(s_invBloomPoolDepth < 4 ? CSSSelectorMutableUInt8Span { s_invBloomPools[s_invBloomPoolDepth] } : CSSSelectorMutableUInt8Span { }), bloomDepth(s_invBloomPoolDepth, s_invBloomPoolDepth + 1) { }
    ~ScopedInvalidationSession() {
        if (s_invBloomPoolDepth == 1) invalidationMatchingState(true);
    }
    ElementCursorScope cursorScope;
    bool scratch { false }, usePool { false };
    SetForScope<bool> inUse;
    std::optional<WebCore::SwiftInvalidationSession> fallback;
    WebCore::SwiftInvalidationSession& session;
    SetForScope<SwiftActiveContext> activeContext;
    CSSSelectorMutableUInt8Span bloomPool;
    SetForScope<size_t> bloomDepth;
};

static void runInvalidatorWithSets(const InvalidationRuleSetVector& ruleSets, Element* root, Element* host, uint8_t mode, Resolver* shadowResolver = nullptr, bool skipShadowParts = false) {
    ScopedInvalidationSession scope { shadowResolver ? &shadowResolver->ruleSets().rawSwiftHolder() : ((root || host) ? &(root ? *root : *host).styleResolver().ruleSets().rawSwiftHolder() : nullptr) };
    if (shadowResolver) scope.session.bindResolvedScope(shadowResolver->ruleSets().swiftHolder().impl);
    for (const auto& entry : ruleSets) scope.session.addInvalidatorRuleSet(entry.ruleSet->swiftHolder().impl, entry.isNegation == IsNegation::Yes);
    WebCore::swiftInvalidatorRun(scope.session, root, host, mode, skipShadowParts, scope.bloomPool);
}

static uint32_t runElementInvalidation(Element& element, uint8_t op, uint32_t token = 0, uint32_t packed = 0, std::array<const AtomString*, 5> atoms = { }, std::array<const SpaceSplitString*, 2> classes = { }) {
    if (((!op || op == 5) && !token) || (op == 3 && !token && (!atoms[0] || atoms[0]->isEmpty()))) return 0;
    ScopedInvalidationSession scope { &element.styleResolver().ruleSets().rawSwiftHolder(), atoms, classes };
    return WebCore::swiftRunElementInvalidation(element.styleResolver().ruleSets().swiftHolder().impl, scope.session, &element, op, token, packed, scope.bloomPool);
}

void Invalidator::invalidateStyle(Document& document)
{
    ASSERT(!m_dirtiesAllStyle);
    runInvalidatorWithSets(m_ruleSets, document.documentElement(), nullptr, 0);
}

void Invalidator::invalidateStyle(Scope& scope)
{
    if (m_dirtiesAllStyle) {
        invalidateAllStyle(scope);
        return;
    }

    if (RefPtr shadowRoot = scope.shadowRoot()) {
        invalidateStyle(*shadowRoot);
        return;
    }

    invalidateStyle(scope.document());
}

void Invalidator::invalidateStyle(ShadowRoot& shadowRoot)
{
    ASSERT(!m_dirtiesAllStyle);
    runInvalidatorWithSets(m_ruleSets, ElementTraversal::firstChild(shadowRoot), shadowRoot.host(), 1);
}

void Invalidator::invalidateStyle(Element& element)
{
    ASSERT(!m_dirtiesAllStyle);
    runInvalidatorWithSets(m_ruleSets, &element, nullptr, 2);
}

void Invalidator::invalidateShadowParts(ShadowRoot& shadowRoot)
{
    runInvalidatorWithSets({ }, ElementTraversal::firstChild(shadowRoot), nullptr, 3, nullptr, shadowRoot.isUserAgentShadowRoot());
}

void Invalidator::invalidateAllStyle(Scope& scope)
{
    if (RefPtr shadowRoot = scope.shadowRoot()) {
        for (Ref shadowChild : childrenOfType<Element>(*shadowRoot))
            shadowChild->invalidateStyleForSubtree();
        invalidateHostAndSlottedStyleIfNeeded(*shadowRoot);
        return;
    }

    scope.document().scheduleFullStyleRebuild();
}

void Invalidator::invalidateHostAndSlottedStyleIfNeeded(ShadowRoot& shadowRoot)
{
    RefPtr resolver = shadowRoot.styleScope().resolverIfExists();
    runInvalidatorWithSets({ }, nullptr, shadowRoot.host(), 4, resolver.get());
}

void AttributeChangeInvalidation::invalidateStyle(const QualifiedName& attributeName, const AtomString& oldValue, const AtomString& newValue)
{
    m_swiftToken = runElementInvalidation(m_element, 1, 0, 0, { &attributeName.prefix(), &attributeName.localName(), &attributeName.namespaceURI(), &oldValue, &newValue });
}

void AttributeChangeInvalidation::invalidateStyleWithRuleSets()
{
    runElementInvalidation(m_element, 0, m_swiftToken);
}

NODELETE static bool isInsertionForStyle(const ContainerNode::ChildChange& c) {
    return c.type == ContainerNode::ChildChange::Type::ElementMovedInto || c.type == ContainerNode::ChildChange::Type::TextMovedInto || c.type == ContainerNode::ChildChange::Type::NonContentsChildMovedInto || c.isInsertion();
}

NODELETE static bool isElementRemovalForStyle(const ContainerNode::ChildChange& childChange)
{
    return childChange.type == ContainerNode::ChildChange::Type::ElementRemoved || childChange.type == ContainerNode::ChildChange::Type::ElementMovedFrom;
}

bool ChildChangeInvalidation::emptyStateMayChange() const
{
    if (m_childChange.type == ContainerNode::ChildChange::Type::TextChanged)
        return false;
    return isInsertionForStyle(m_childChange) == static_cast<bool>(elementSelectorQueryUInt32(*m_parentElement, 14, nullAtom()));
}

static void runChildHasInvalidation(Element* parent, const ContainerNode::ChildChange* change, uint8_t flags) {
    ScopedInvalidationSession scope { parent ? &parent->styleResolver().ruleSets().rawSwiftHolder() : nullptr };
    if (change && (flags & 4u) && isInsertionForStyle(*change) && !change->siblingChanged && change->insertedChildren) for (Ref node : *change->insertedChildren) if (auto* element = dynamicDowncast<Element>(node)) scope.session.addInsertedElement(element);
    WebCore::swiftChildChangeInvalidateForHas(scope.session, parent, change ? change->previousSiblingElement : nullptr, change ? change->nextSiblingElement : nullptr, change ? change->siblingChanged : nullptr, flags | ((change && !(flags & 0x10u) && isInsertionForStyle(*change)) ? 1u : 0), scope.bloomPool);
}

void ChildChangeInvalidation::invalidateForHasBeforeMutation()
{
    runChildHasInvalidation(m_parentElement.get(), &m_childChange, m_childChange.type == ContainerNode::ChildChange::Type::AllChildrenReplaced ? 2u : 0);
}

void ChildChangeInvalidation::invalidateForHasAfterMutation()
{
    runChildHasInvalidation(m_parentElement.get(), &m_childChange, 4u);
}

void ChildChangeInvalidation::invalidateAfterFinishedParsingChildren(Element& parent)
{
    if (parent.needsStyleInvalidation()) runChildHasInvalidation(&parent, nullptr, 0x30u);
}

void ChildChangeInvalidation::invalidateAfterChange()
{
    if (m_childChange.source != ContainerNode::ChildChange::Source::Parser) runChildHasInvalidation(m_parentElement.get(), &m_childChange, 0x10u | (isElementRemovalForStyle(m_childChange) ? 0x40u : 0));
}

void ClassChangeInvalidation::computeInvalidation(const SpaceSplitString& oldClasses, const SpaceSplitString& newClasses)
{
    m_swiftToken = runElementInvalidation(m_element, 2, 0, 0, { }, { &oldClasses, &newClasses });
}

void ClassChangeInvalidation::invalidateAfterChange()
{
    runElementInvalidation(m_element, 0, m_swiftToken);
}

void IdChangeInvalidation::invalidateStyle(const AtomString& changedId)
{
    m_swiftToken = runElementInvalidation(m_element, 3, m_swiftToken, 0, { &changedId });
}

void IdChangeInvalidation::invalidateStyleWithRuleSets()
{
    m_swiftToken = runElementInvalidation(m_element, 3, m_swiftToken, 1, { &m_newId });
}

Vector<PseudoClassInvalidationKey, 4> makePseudoClassInvalidationKeys(CSSSelector::PseudoClass pseudoClass, const Element& element)
{
    ElementCursorScope cursorScope;
    Vector<PseudoClassInvalidationKey, 4> keys;
    auto cursor = makeElementCursor(element);
    for (uint32_t i = 0; uint8_t ktPlus1 = pseudoClassInvalidationKeyTypeAt(cursor, i) + 1; ++i)
        keys.append({ std::to_underlying(pseudoClass), static_cast<uint8_t>(ktPlus1 - 1), pseudoClassInvalidationKeyAtomAt(cursor, i) });
    return keys;
}

void PseudoClassChangeInvalidation::computeInvalidation(CSSSelector::PseudoClass pseudoClass, Value value, InvalidationScope invalidationScope)
{
    m_swiftToken = runElementInvalidation(m_element, 4, m_swiftToken, std::to_underlying(pseudoClass) | (static_cast<uint32_t>(value) << 8) | (static_cast<uint32_t>(invalidationScope) << 16));
}

void PseudoClassChangeInvalidation::invalidateBeforeChange()
{
    runElementInvalidation(m_element, 5, m_swiftToken);
}

void PseudoClassChangeInvalidation::invalidateAfterChange()
{
    runElementInvalidation(m_element, 0, m_swiftToken);
}

} // namespace Style

static MQ::MediaQueryList runQueryParser(std::span<const CSSParserToken> tokens, uint8_t mode, const CSSParserContext* context = nullptr, CQ::ContainerQuery* cqList = nullptr) {
    MQ::MediaQueryList mqResult;
    CSSStringBuilderState state { nullptr, { }, cqList ? nullptr : &mqResult, cqList, static_cast<uint8_t>(mode | (context ? ((isUASheetBehavior(context->mode) ? 1u : 0) | (context->useSystemAppearance ? 2u : 0) | (context->viewportSegmentsAPIEnabled ? 4u : 0)) : 0)), tokens };
    return cssSelectorSerializeRecords({ }, nullptr, state, state.mode), mqResult;
}

namespace MQ {

MediaQueryEvaluator::MediaQueryEvaluator(const AtomString& mediaType, const Document& document)
    : m_mediaType(mediaType)
    , m_document(document)
{
}

MediaQueryEvaluator::MediaQueryEvaluator(const AtomString& mediaType, EvaluationResult mediaConditionResult)
    : m_mediaType(mediaType)
    , m_staticMediaConditionResult(mediaConditionResult)
{
}

bool MediaQueryEvaluator::isPrintMedia() const
{
    return m_mediaType == printAtom() || equalLettersIgnoringASCIICase(m_mediaType, "print"_s);
}

bool MediaQueryEvaluator::evaluateMediaType(const MediaQuery& query) const
{
    if (query.mediaType.isEmpty() || query.mediaType == m_mediaType || query.mediaType == allAtom() || equalLettersIgnoringASCIICase(query.mediaType, "all"_s))
        return true;
    return !m_mediaType.isEmpty() && equalIgnoringASCIICase(query.mediaType, m_mediaType);
}

#if ENABLE(DARK_MODE_CSS)
static bool frameOwnerElementAncestorsUseDarkAppearance(const Frame& frame)
{
    RefPtr<const Frame> child = &frame;
    RefPtr<const Frame> parent = child->parent();
    while (parent) {
        ASSERT(child);
        auto ownerElementAppearance = protect(parent->virtualView())->appearanceOfOwnerElementOfChildFrame(*child);
        if (ownerElementAppearance.contains(FrameOwnerElementAppearance::ExplicitlySet))
            return ownerElementAppearance.contains(FrameOwnerElementAppearance::IsDark);
        child = parent;
        parent = child->parent();
    }
    return protect(frame.page())->useDarkAppearance();
}
#endif

static uint32_t mediaQueryBaseEnvFlags(const Document& doc, uint16_t envMask) {
    CheckedPtr view = doc.view();
    if (!view || !doc.documentElement()) return 1u;
    auto* page = doc.page();
    const AtomString& mt = (envMask & (1u << 8)) ? view->mediaType() : nullAtom();
    bool pageDark = (envMask & (1u << 9)) && page && page->useDarkAppearance();
    return 3u | (doc.quirks().shouldPreventOrientationMediaQueryFromEvaluatingToLandscape() ? (1u << 17) : 0) | ((page && page->settings().useSystemAppearance()) ? (1u << 18) : 0) | (pageDark ? (1u << 19) : 0) | ((view->pagination().mode != PaginationMode::Unpaginated) ? (1u << 25) : 0) | ((envMask & (1u << 8)) ? ((mt.isEmpty() ? 2u : ((mt == printAtom() || equalLettersIgnoringASCIICase(mt, "print"_s)) ? 1u : 0u)) << 27) : 0)
#if ENABLE(DARK_MODE_CSS)
        | (((envMask & (1u << 9)) && (doc.frame() ? frameOwnerElementAncestorsUseDarkAppearance(*doc.frame()) : pageDark)) ? (1u << 20) : 0)
#endif
        ;
}

bool MediaQueryEvaluator::evaluate(const MediaQuery& query) const {
    bool isNegated = query.prefix && *query.prefix == Prefix::Not;
    if (!evaluateMediaType(query) || !query.condition || !m_document) return (!evaluateMediaType(query) || !query.condition) ? (!evaluateMediaType(query) ? isNegated : !isNegated) : (m_staticMediaConditionResult != EvaluationResult::Unknown && ((m_staticMediaConditionResult == EvaluationResult::True) != isNegated));
    if (s_activeMQSnapshot && s_activeMQSnapshot->doc != m_document.get()) *s_activeMQSnapshot = [&] {
        uint32_t bf = mediaQueryBaseEnvFlags(*m_document, 0xFFFFu);
        return (bf & 2u) ? MQEnvSnapshot { m_document.get(), bf | (1u << 31), LayoutUnit(m_document->renderView() ? Style::unapplyingZoom<int>(m_document->view()->layoutWidth(), *m_document->renderView()) : m_document->view()->layoutWidth()).rawValue(), LayoutUnit(m_document->renderView() ? Style::unapplyingZoom<int>(m_document->view()->layoutHeight(), *m_document->renderView()) : m_document->view()->layoutHeight()).rawValue(), m_document->page() ? m_document->page()->deviceScaleFactor() : 1.0f } : MQEnvSnapshot { m_document.get(), bf, 0, 0, 1.0f };
    }();
    uint32_t envFlags = (s_activeMQSnapshot && (s_activeMQSnapshot->baseFlags & (1u << 31))) ? s_activeMQSnapshot->baseFlags : mediaQueryBaseEnvFlags(*m_document, query.condition->compiledOps.isEmpty() ? 0xFFFFu : query.condition->envMask);
    if (!(envFlags & 2u)) return false;
    uint8_t raw = (!query.condition->compiledOps.isEmpty() && (envFlags & (1u << 31)) && !(query.condition->envMask & ~0x039Fu)) ? WebCore::swiftEvaluateCompiledMQSnap(query.condition->compiledOps.span(), query.condition->envMask, envFlags, s_activeMQSnapshot->widthTicks, s_activeMQSnapshot->heightTicks, s_activeMQSnapshot->scaleFactor) : [&] {
        Style::QueryEvaluationState state { m_document.get(), query.condition->compiledOps.isEmpty() ? query.condition->serializedText : String { }, query.condition->compiledOps.isEmpty() ? m_mediaType.string() : String { } };
        return static_cast<uint8_t>(cssSelectorEvaluateQuery(state, query.condition->compiledOps.span(), query.condition->envMask, 0, static_cast<uint64_t>(envFlags) | (static_cast<uint64_t>(query.condition->parserFlags) << 32) | (query.condition->compiledHint ? ((1ull << 63) | (static_cast<uint64_t>(query.condition->compiledHint) << 35)) : 0), (envFlags & (1u << 31)) ? static_cast<double>(s_activeMQSnapshot->widthTicks) : 0.0, (envFlags & (1u << 31)) ? static_cast<double>(s_activeMQSnapshot->heightTicks) : 0.0, (envFlags & (1u << 31)) ? static_cast<double>(s_activeMQSnapshot->scaleFactor) : 1.0));
    }();
    return raw != std::to_underlying(EvaluationResult::Unknown) && ((raw == std::to_underlying(EvaluationResult::True)) != isNegated);
}

bool MediaQueryEvaluator::evaluate(const MediaQueryList& list) const
{
    if (list.isEmpty())
        return true;

    for (auto& query : list) {
        if (evaluate(query))
            return true;
    }
    return false;
}

OptionSet<MediaQueryDynamicDependency> MediaQueryEvaluator::collectDynamicDependencies(const MediaQuery& query) const {
    if (!evaluateMediaType(query) || !query.condition) return { };
    if (query.condition->dynamicDependencies & 0x80u) return OptionSet<MediaQueryDynamicDependency>::fromRaw(query.condition->dynamicDependencies & 0x07u);
    Style::QueryEvaluationState state { m_document.get(), query.condition->serializedText, m_mediaType.string() };
    return OptionSet<MediaQueryDynamicDependency>::fromRaw(static_cast<uint8_t>(cssSelectorEvaluateQuery(state, query.condition->compiledOps.span(), query.condition->envMask, 3, (static_cast<uint64_t>(query.condition->parserFlags) << 32) | (query.condition->compiledHint ? ((1ull << 63) | (static_cast<uint64_t>(query.condition->compiledHint) << 35)) : 0), 0.0, 0.0, 1.0) >> 8));
}

OptionSet<MediaQueryDynamicDependency> MediaQueryEvaluator::collectDynamicDependencies(const MediaQueryList& queries) const {
    OptionSet<MediaQueryDynamicDependency> result;
    for (auto& query : queries) {
        if ((query.dynamicDependencies & 0x80u) && !(query.dynamicDependencies & 0x07u)) continue;
        if (((query.dynamicDependencies & 0x80u) || query.condition) && evaluateMediaType(query)) result.add((query.dynamicDependencies & 0x80u) ? OptionSet<MediaQueryDynamicDependency>::fromRaw(query.dynamicDependencies & 0x07u) : collectDynamicDependencies(query));
    }
    return result;
}

MediaQueryList MediaQueryParser::parse(const String& string, const CSSParserContext& context)
{
    auto tokenizer = CSSTokenizer::tryCreate(string);
    return tokenizer ? parse(tokenizer->tokenRange(), context) : MediaQueryList { };
}

MediaQueryList MediaQueryParser::parse(CSSParserTokenRange range, const CSSParserContext& context)
{
    range.consumeWhitespace();
    return range.atEnd() ? MediaQueryList { } : runQueryParser(range.span(), 0x10, &context);
}

std::optional<MediaQuery> MediaQueryParser::parseCondition(CSSParserTokenRange range, const CSSParserContext& context)
{
    range.consumeWhitespace();
    if (range.atEnd())
        return MediaQuery { { }, 0x80u, allAtom(), { } };
    auto result = runQueryParser(range.span(), 0x20, &context);
    return result.isEmpty() ? std::nullopt : std::optional<MediaQuery> { WTF::move(result[0]) };
}

void serialize(StringBuilder& builder, const Condition& condition)
{
    builder.append((condition.serializedText.isNull() && !condition.compiledOps.isEmpty()) ? (condition.serializedText = WebCore::cssSelectorFormatCompiledCondition(condition.compiledOps.span())) : condition.serializedText);
}

void serialize(StringBuilder& builder, const MediaQuery& query)
{
    if (query.prefix) {
        switch (*query.prefix) {
        case Prefix::Not:
            builder.append("not "_s);
            break;
        case Prefix::Only:
            builder.append("only "_s);
            break;
        }
    }

    if (!query.mediaType.isEmpty() && (!query.condition || query.prefix || query.mediaType != allAtom())) {
        serializeIdentifier(builder, query.mediaType);
        if (query.condition)
            builder.append(" and "_s);
    }

    if (query.condition)
        serialize(builder, *query.condition);
}

void serialize(StringBuilder& builder, const MediaQueryList& list)
{
    builder.append(interleave(list, [](auto& out, auto& item) {
        MQ::serialize(out, item);
    }, ", "_s));
}

} // namespace MQ

namespace CQ {

void serialize(StringBuilder& builder, const ContainerCondition& condition)
{
    auto name = condition.name;
    serializeIdentifier(builder, name);
    StringBuilder conditionString;
    serialize(conditionString, condition.condition);
    if (!name.isEmpty() && !conditionString.isEmpty())
        builder.append(' ');
    builder.append(conditionString);
}

void serialize(StringBuilder& builder, const ContainerQuery& query)
{
    builder.append(interleave(query, [](auto& out, auto& item) {
        CQ::serialize(out, item);
    }, ", "_s));
}

std::optional<ContainerQuery> ContainerQueryParser::consumeContainerQuery(CSSParserTokenRange& range, const CSSParserContext& context)
{
    range.consumeWhitespace();
    ContainerQuery result;
    if (!range.atEnd())
        runQueryParser(range.span(), 0x30 | (context.cssScrollStateContainerQueriesEnabled ? 1 : 0) | (context.cssTreeCountingFunctionsEnabled ? 2 : 0), nullptr, &result);
    if (result.isEmpty())
        return std::nullopt;
    range = range.span().subspan(range.size());
    return result;
}

} // namespace CQ

namespace Style {

NODELETE static const ComputedStyle* styleForContainerQuery(const Element& container, CQ::ContainerRequirements requirements, const ContainerQueryEvaluationState* evaluationState)
{
    if (!requirements.needsSizeContainer() && evaluationState) {
        if (evaluationState->hostElementStyle && evaluationState->hostElementStyle->element.ptr() == &container)
            return evaluationState->hostElementStyle->style.ptr();
        if (evaluationState->styleUpdate)
            return evaluationState->styleUpdate->elementStyle(container);
        return nullptr;
    }
    return container.existingComputedStyle();
}

double QueryEvaluationFacade::metricAt(uint8_t index) {
    auto& s = static_cast<QueryEvaluationState&>(*this);
    if (index == 8 || index == 3 || index == 4) return index == 8 ? (s.styleBuilder ? s.styleBuilder->state().cssToLengthConversionData().style().usedZoom() : (s.style ? s.style->usedZoom() : 1.0)) : (!s.container ? -1.0 : (is<RenderBox>(s.container->renderer()) ? (index == 3 ? ContainerQueryEvaluator::queryContainerSize(downcast<RenderBox>(*s.container->renderer())).width().toDouble() : ContainerQueryEvaluator::queryContainerSize(downcast<RenderBox>(*s.container->renderer())).height().toDouble()) : 0.0));
    if (index >= 31) {
        if (index == 33 || s.styleBuilder || !s.container || !s.style || !s.document) return index == 33 ? ((!s.document || !s.document->renderView() || s.document->renderView()->writingMode().isHorizontal()) ? 1.0 : 0.0) : ((s.styleBuilder && s.styleBuilder->state().element()) ? (index == 31 ? s.styleBuilder->state().siblingIndex() : s.styleBuilder->state().siblingCount()) : 1);
        auto dummy = ComputedStyle::clone(*s.style);
        auto bs = BuilderState::create(dummy, { .document = *s.document, .parentStyle = s.parentStyle, .element = s.container });
        return index == 31 ? bs->siblingIndex() : bs->siblingCount();
    }
    if (!s.container && (!s.styleBuilder || s.inMediaSubquery) && s.document && s.document->view() && (index <= 1 || (index >= 5 && index <= 7))) return index <= 1 ? (s.document->renderView() ? Style::unapplyingZoom<int>(!index ? s.document->view()->layoutWidth() : s.document->view()->layoutHeight(), *s.document->renderView()) : (!index ? s.document->view()->layoutWidth() : s.document->view()->layoutHeight())) : (index == 7 ? (s.document->page() ? s.document->page()->deviceScaleFactor() : 1.0) : (index == 5 ? (s.document->frame() ? s.document->frame()->screenSize().width() : screenAvailableRect(s.document->view()).width()) : (s.document->frame() ? s.document->frame()->screenSize().height() : screenAvailableRect(s.document->view()).height())));
    using U = CSS::LengthUnit;
    static constexpr std::array kUnits { U::Vw, U::Vh, U::Rem, U::Px, U::Px, U::Px, U::Px, U::Px, U::Px, U::Em, U::Ex, U::Cap, U::Ch, U::Ic, U::Lh, U::Rex, U::Rcap, U::Rch, U::Ric, U::Rlh, U::Svw, U::Svh, U::Lvw, U::Lvh, U::Dvw, U::Dvh, U::Px, U::Cqw, U::Cqh, U::Cqi, U::Cqb };
    auto resolve = [&](const CSSToLengthConversionData& conv, double remFallback = 0) {
        return (index <= 2 || (index >= 9 && index <= 25) || (index >= 27 && index <= 30)) ? ((index == 2 && remFallback > 0) ? remFallback : Style::resolveLength((index <= 1 || index >= 20) ? 100.0 : 1.0, kUnits[index], conv)) : 0.0;
    };
    if (s.container && s.style && s.document) {
        CheckedPtr rootStyle = s.document->documentElement() ? CheckedPtr { styleForContainerQuery(*s.document->documentElement(), s.cqReqs, s.cqEvalState) } : nullptr;
        return resolve(CSSToLengthConversionData { *s.style, rootStyle.get(), s.parentStyle, s.document->renderView(), s.container }, rootStyle ? 0 : 16.0);
    }
    return (s.styleBuilder && !s.inMediaSubquery) ? resolve(s.styleBuilder->state().cssToLengthConversionData()) : (s.document ? resolve(CSSToLengthConversionData { s.document->initialStyle(), &s.document->initialStyle(), &s.document->initialStyle(), s.document->renderView(), nullptr }, s.document->initialStyle().fontDescription().computedSize()) : (index == 2 ? 16.0 : 0));
}

WTF::String QueryEvaluationFacade::stringAt(uint8_t index) {
    return index < static_cast<QueryEvaluationState&>(*this).strings.size() ? static_cast<QueryEvaluationState&>(*this).strings[index] : emptyString();
}

uint64_t QueryEvaluationFacade::extraFlags(uint8_t mode) {
    auto& s = static_cast<QueryEvaluationState&>(*this);
    if (mode >= 2 || s.container) {
        if (mode >= 2) return (s.inMediaSubquery = (mode == 2 && s.parserContext && s.document)) ? MQ::mediaQueryBaseEnvFlags(*s.document, 0xFFFFu) : 0;
        auto snap = s.container->document().styleScope().scrollStateSnapshotFor(*s.container);
        return mode ? 0 : ((((snap.scrollableEdges.top() ? 1ull : 0) | (snap.scrollableEdges.right() ? 2ull : 0) | (snap.scrollableEdges.bottom() ? 4ull : 0) | (snap.scrollableEdges.left() ? 8ull : 0)) << 12) | (((snap.scrolledDirections.top() ? 1ull : 0) | (snap.scrolledDirections.right() ? 2ull : 0) | (snap.scrolledDirections.bottom() ? 4ull : 0) | (snap.scrolledDirections.left() ? 8ull : 0)) << 16));
    }
    if ((s.styleBuilder && !s.inMediaSubquery) || !s.document || !s.document->view()) return 0;
    auto* frame = s.document->frame();
    auto* page = s.document->page();
    auto& settings = s.document->settings();
    Widget* mainView = frame ? frame->mainFrame().virtualView() : s.document->view();
    uint32_t hp = (s.document->quirks().shouldSupportHoverMediaQueries() ? 4u : 0) | ((frame && frame->settings().shouldReportDesktopClassPointingDevice()) ? 8u : 0) | ((page && page->chrome().client().hoverSupportedByPrimaryPointingDevice()) ? 16u : 0) | ((page && page->chrome().client().hoverSupportedByAnyAvailablePointingDevice()) ? 32u : 0) | ((page && page->chrome().client().pointerCharacteristicsOfPrimaryPointingDevice() == PointerCharacteristics::Fine) ? 64u : 0) | ((page && page->chrome().client().pointerCharacteristicsOfPrimaryPointingDevice() == PointerCharacteristics::Coarse) ? 128u : 0) | ((page && page->chrome().client().pointerCharacteristicsOfAllAvailablePointingDevices().contains(PointerCharacteristics::Fine)) ? 256u : 0) | ((page && page->chrome().client().pointerCharacteristicsOfAllAvailablePointingDevices().contains(PointerCharacteristics::Coarse)) ? 512u : 0) | (s.document->quirks().shouldHideCoarsePointerCharacteristics() ? 1024u : 0);
    return mode ? hp : (hp | (screenSupportsExtendedColor(mainView) ? 2048u : 0) | ((settings.forcedSupportsHighDynamicRangeValue() == ForcedAccessibilityValue::On || (settings.forcedSupportsHighDynamicRangeValue() == ForcedAccessibilityValue::System && screenSupportsHighDynamicRange(mainView))) ? 4096u : 0) | (settings.devicePostureAPIEnabled() ? 8192u : 0) | ((page && page->chrome().client().devicePostureType() == DevicePostureType::Folded) ? 16384u : 0) | ((settings.forcedColorsAreInvertedAccessibilityValue() == ForcedAccessibilityValue::On || (settings.forcedColorsAreInvertedAccessibilityValue() == ForcedAccessibilityValue::System && screenHasInvertedColors())) ? (1u << 15) : 0) | ((settings.forcedDisplayIsMonochromeAccessibilityValue() == ForcedAccessibilityValue::On || (settings.forcedDisplayIsMonochromeAccessibilityValue() == ForcedAccessibilityValue::System && screenIsMonochrome(mainView))) ? (1u << 16) : 0) | ((settings.forcedPrefersReducedMotionAccessibilityValue() == ForcedAccessibilityValue::On || (settings.forcedPrefersReducedMotionAccessibilityValue() == ForcedAccessibilityValue::System && Theme::singleton().userPrefersReducedMotion())) ? (1u << 21) : 0) | ((frame && frame->script().canExecuteScripts(ReasonForCallingCanExecuteScripts::NotAboutToExecuteScript)) ? (1u << 22) : 0) | ((s.document->renderView() && s.document->renderView()->compositor().canRender3DTransforms()) ? (1u << 23) : 0) | ((frame && frame->settings().allowsInlineMediaPlayback()) ? (1u << 24) : 0)
#if ENABLE(DOCUMENT_PIP)
        | ((page && page->isDocumentPictureInPicture()) ? (1u << 26) : 0)
#endif
#if ENABLE(APPLICATION_MANIFEST)
        | (((page && page->applicationManifest()) ? (page->applicationManifest()->display == ApplicationManifest::Display::Fullscreen ? 1ull : (page->applicationManifest()->display == ApplicationManifest::Display::Standalone ? 2ull : (page->applicationManifest()->display == ApplicationManifest::Display::MinimalUI ? 3ull : 0ull))) : 0ull) << 52)
#endif
        | ((static_cast<uint64_t>(screenDepthPerComponent(mainView)) & 0xFFull) << 40) | (((settings.forcedPrefersContrastAccessibilityValue() == ForcedAccessibilityValue::On ? 1ull : (settings.forcedPrefersContrastAccessibilityValue() == ForcedAccessibilityValue::Off ? 0ull : std::to_underlying(Theme::singleton().userPreferredContrast()))) & 3ull) << 50) | (page ? ((std::clamp<uint64_t>(page->viewportSegments().columns, 1, 15) << 56) | (std::clamp<uint64_t>(page->viewportSegments().rows, 1, 15) << 60)) : ((1ull << 56) | (1ull << 60))));
}

uint8_t QueryEvaluationFacade::lookupCustomPropertyOrSubquery(uint8_t op, const AtomString& name, const AtomString& expr) {
    auto& s = static_cast<QueryEvaluationState&>(*this);
    if (op == 3 || op == 4) {
        auto res = (s.parserContext && s.document) ? CSSSupportsParser::supportsCondition(expr.string(), *s.parserContext, CSSSupportsParser::ParsingMode::AllowBareDeclarationAndGeneralEnclosed) : CSSSupportsParser::Invalid;
        return res == CSSSupportsParser::Invalid ? 2 : (res == CSSSupportsParser::Supported ? 1 : 0);
    }
    if ((op == 2 || op == 5) && s.styleBuilder && !name.isNull()) s.styleBuilder->applyCustomProperty(name);
    if (!s.parentStyle && s.container && !s.styleBuilder) s.parentStyle = s.container->parentElementInComposedTree() ? styleForContainerQuery(*s.container->parentElementInComposedTree(), s.cqReqs, s.cqEvalState) : s.style;
    const ComputedStyle* target = op == 1 ? s.parentStyle : (s.styleBuilder ? &s.styleBuilder->state().style() : s.style);
    RefPtr actual = (target && !name.isNull()) ? target->customPropertyValue(name) : nullptr;
    uint8_t taint = (actual && actual->isAttrTainted() == IsAttrTainted::Yes) ? 2 : 0;
    if ((op != 1 && !s.parentStyle) || !target || !s.document || op <= 2) {
        if (op <= 2 && target && s.document && (op == 1 || s.parentStyle) && actual && !actual->isGuaranteedInvalid()) s.strings[2] = CSSParserTokenRange(actual->tokens()).serialize(CSSParserToken::SerializationMode::CustomProperty);
        return ((op <= 2 && target && s.document && (op == 1 || s.parentStyle) && actual && !actual->isGuaranteedInvalid()) ? 1 : 0) | taint;
    }
    auto decl = (op == 5 && expr.isEmpty()) ? RefPtr<CSSCustomPropertyValue> { CSSCustomPropertyValue::createEmpty(name) } : CSSSubstitutionParser::parseDeclarationValue(op == 5 ? name : AtomString("--*"_s), CSSTokenizer(expr.string()).tokenRange(), s.parserContext ? *s.parserContext : CSSParserContext(*s.document));
    if (!decl) return 4 | taint;
    auto dummyStyle = ComputedStyle::clone(*target);
    RefPtr resolved = Builder { dummyStyle, { .document = *s.document, .parentStyle = s.parentStyle, .rootElementStyle = s.styleBuilder ? s.styleBuilder->state().rootElementStyle() : (s.document->documentElement() ? styleForContainerQuery(*s.document->documentElement(), s.cqReqs, s.cqEvalState) : nullptr), .element = s.styleBuilder ? s.styleBuilder->state().element() : s.container, .localPropertyRegistry = s.styleBuilder ? s.styleBuilder->state().localPropertyRegistry() : nullptr, .callingContextBuilder = s.styleBuilder ? s.styleBuilder->state().callingContextBuilder() : nullptr }, MatchResult::create().get() }.resolveCustomPropertyForContainerQueries(*decl);
    taint |= (resolved && resolved->isAttrTainted() == IsAttrTainted::Yes) ? 2 : 0;
    if (op == 6 && resolved && !resolved->isGuaranteedInvalid()) s.strings[2] = CSSParserTokenRange(resolved->tokens()).serialize(CSSParserToken::SerializationMode::CustomProperty);
    return (resolved ? ((op == 5 ? (resolved->isGuaranteedInvalid() ? (!actual || actual->isGuaranteedInvalid()) : (actual && actual->valueEquals(*resolved))) : !resolved->isGuaranteedInvalid()) ? 1 : 0) : 0) | taint;
}

uint8_t QueryEvaluationFacade::lookupCustomPropertyBytes(uint8_t op, [[clang::noescape]] CSSSelectorUInt8Span nameBytes, [[clang::noescape]] CSSSelectorUInt8Span exprBytes) {
    auto& s = static_cast<QueryEvaluationState&>(*this);
    AtomString name = AtomStringImpl::lookUp(byteCast<Latin1Character>(nameBytes));
    auto exprSpan = byteCast<Latin1Character>(exprBytes);
    if (!s.parentStyle && s.container && !s.styleBuilder) s.parentStyle = s.container->parentElementInComposedTree() ? styleForContainerQuery(*s.container->parentElementInComposedTree(), s.cqReqs, s.cqEvalState) : s.style;
    if (s.styleBuilder || !s.document || !s.parentStyle || !s.style || (op != 0 && op != 7) || (!name.isNull() && op == 7 && s.document->customPropertyRegistry().get(name))) return lookupCustomPropertyOrSubquery(op == 7 ? 5 : op, name.isNull() ? AtomString(byteCast<Latin1Character>(nameBytes)) : name, AtomString(exprSpan));
    RefPtr actual = !name.isNull() ? s.style->customPropertyValue(name) : nullptr;
    uint8_t taint = (actual && actual->isAttrTainted() == IsAttrTainted::Yes) ? 2 : 0;
    if (!actual || actual->isGuaranteedInvalid() || !op || !actual->isVariableData()) return (op && actual && !actual->isGuaranteedInvalid()) ? lookupCustomPropertyOrSubquery(5, name, AtomString(exprSpan)) : (((actual && !actual->isGuaranteedInvalid()) ? 1 : 0) | taint);
    auto toks = actual->tokens().span();
    while (!toks.empty() && ((toks.front().type() == NonNewlineWhitespaceToken || toks.front().type() == NewlineToken) || (toks.back().type() == NonNewlineWhitespaceToken || toks.back().type() == NewlineToken))) toks = (toks.front().type() == NonNewlineWhitespaceToken || toks.front().type() == NewlineToken) ? toks.subspan(1) : toks.first(toks.size() - 1);
    return ((toks.size() == 1 && toks.front().type() == IdentToken && toks.front().value() == StringView(exprSpan)) ? 1 : 0) | taint;
}

static uint64_t selectAndBindContainerFast(const Element* start, const AtomString* name, const WTF::String* nameStr, ContainerQueryEvaluator::SelectionMode selMode, ScopeOrdinal scopeOrd, const ContainerQueryEvaluationState* cqEval, uint8_t reqFlags, bool needParentStyle, ContainerBindCacheEntry& out) {
    if (!start) return 0;
    CQ::ContainerRequirements reqs { OptionSet<CQ::Axis>::fromRaw(reqFlags & 0x0Fu), static_cast<bool>(reqFlags & 0x10u) };
    auto tryBind = [&](const Element& cand, const Element* host) -> uint64_t {
        CheckedPtr style = styleForContainerQuery(cand, reqs, cqEval);
        if (!style || ((name ? !name->isEmpty() : (nameStr && !nameStr->isEmpty())) && !style->containerNames().containsIf([&](const auto& n) {
            return ((n.scopeOrdinal == ScopeOrdinal::Shadow && host == &cand) || n.scopeOrdinal <= ScopeOrdinal::Element) && (name ? n.name == *name : n.name == *nameStr);
        })) || ((reqFlags & 0x10u) && !style->containerType().hasScrollState()) || ((reqFlags & 0x0Fu) && !style->containerType().hasSize() && (!style->containerType().hasInlineSize() || (cand.renderer() && ((reqFlags & static_cast<uint8_t>(CQ::Axis::Block)) || (reqFlags & static_cast<uint8_t>(cand.renderer()->isHorizontalWritingMode() ? CQ::Axis::Height : CQ::Axis::Width)))))))
            return 0;
        const ComputedStyle* pStyle = needParentStyle ? (cand.parentElementInComposedTree() ? styleForContainerQuery(*cand.parentElementInComposedTree(), reqs, cqEval) : style.get()) : nullptr;
        auto* box = dynamicDowncast<RenderBox>(cand.renderer());
        auto sz = (box && box->parent() && box->hasEligibleContainmentForSizeQuery() && (reqFlags & 0x0Fu)) ? std::optional { ContainerQueryEvaluator::queryContainerSize(*box) } : std::nullopt;
        auto wm = style->writingMode();
        return (out = { out.nameImpl, &cand, style.get(), pStyle, (1ull << 20) | (sz ? (1ull << 22) : 0) | (box ? 1ull : 0) | ((box && box->parent()) ? 2ull : 0) | ((box && box->hasEligibleContainmentForSizeQuery()) ? 4ull : 0) | (wm.isBidiLTR() ? 8ull : 0) | (pStyle ? 16ull : 0) | (cand.document().settings().cssScrollStateContainerQueriesEnabled() ? 32ull : 0) | ((!cand.document().renderView() || cand.document().renderView()->writingMode().isHorizontal()) ? 64ull : 0) | (wm.isHorizontal() ? 128ull : 0) | ((wm.isHorizontal() ? (wm.isBlockFlipped() ? 5ull : 0ull) : ((!wm.isBlockLeftToRight() ? 1ull : 2ull) + (!wm.isVerticalTypographic() ? 2ull : 0ull))) << 8) | (style->usedZoom() != 1.0f ? (1ull << 21) : 0), sz ? sz->width().rawValue() : -1, sz ? sz->height().rawValue() : -1, style->usedZoom(), out.reqFlags, out.keyModeOrd, out.valid }).bound;
    };
    const Element* orig = selMode != ContainerQueryEvaluator::SelectionMode::Element ? start : (static_cast<int8_t>(scopeOrd) >= 0 ? start->assignedSlot() : nullptr);
    for (int8_t d = 1; orig && static_cast<int8_t>(scopeOrd) < 127 && d < static_cast<int8_t>(scopeOrd); ++d)
        orig = orig->assignedSlot();
    uint64_t r = 0;
    if (!orig && cqEval && (reqFlags & 0x0Fu)) {
        size_t i = cqEval->sizeQueryContainers.size();
        while (i-- && !(r = tryBind(cqEval->sizeQueryContainers[i].get(), start->shadowHost()))) { }
    } else {
        const Element *host = (orig ? orig : start)->shadowHost(), *cur = orig ? orig : start->parentElementInComposedTree();
        while (cur && !(r = tryBind(*cur, host))) cur = cur->parentElementInComposedTree();
    }
    return r;
}

ContainerQueryEvaluator::ContainerQueryEvaluator(const Element& element, SelectionMode selectionMode, ScopeOrdinal scopeOrdinal, ContainerQueryEvaluationState* evaluationState)
    : m_element(element)
    , m_selectionMode(selectionMode)
    , m_scopeOrdinal(scopeOrdinal)
    , m_evaluationState(evaluationState)
{
}

ContainerQueryEvaluator::~ContainerQueryEvaluator() = default;

static bool evalContainerQuery(const Element& el, const CQ::ContainerQuery& cq, ContainerQueryEvaluator::SelectionMode selMode, ScopeOrdinal ord, const ContainerQueryEvaluationState* evalState, std::array<ContainerBindCacheEntry, 2>* cache, uint8_t* cacheNext) {
    uint8_t keyMO = (static_cast<uint8_t>(selMode) << 6) | (static_cast<uint8_t>(ord) & 0x3Fu);
    for (const auto& cond : cq) {
        if (cond.containsUnknownFeature == CQ::ContainsUnknownFeature::Yes) continue;
        uint8_t reqFlags = cond.requirements.sizeAxes.toRaw() | (cond.requirements.scrollState ? 16u : 0);
        bool pureSize = !cond.condition.compiledOps.isEmpty() && (reqFlags & 0x0Fu) && !(reqFlags & 0x10u) && !(cond.condition.envMask & ~0x1063u);
        ContainerBindCacheEntry localRes, *resPtr = &localRes;
        if (pureSize && cache) {
            auto* hit = ((*cache)[0].valid && (*cache)[0].nameImpl == cond.name.impl() && (*cache)[0].reqFlags == reqFlags && (*cache)[0].keyModeOrd == keyMO) ? &(*cache)[0] : (((*cache)[1].valid && (*cache)[1].nameImpl == cond.name.impl() && (*cache)[1].reqFlags == reqFlags && (*cache)[1].keyModeOrd == keyMO) ? &(*cache)[1] : nullptr);
            if (!hit) selectAndBindContainerFast(&el, &cond.name, nullptr, selMode, ord, evalState, reqFlags, false, *(hit = &(*cache)[(*cacheNext)++ & 1u]) = { cond.name.impl(), nullptr, nullptr, nullptr, 0, -1, -1, 1.0f, reqFlags, keyMO, 1 });
            resPtr = hit;
        } else selectAndBindContainerFast(&el, &cond.name, nullptr, selMode, ord, evalState, reqFlags, !pureSize && (!(reqFlags & 0x0Fu) || cond.condition.compiledOps.isEmpty() || (cond.condition.envMask & (1u << 7))), localRes);
        if (!resPtr->bound) continue;
        if (pureSize ? (WebCore::swiftEvaluateCompiledCQSizeFast(cond.condition.compiledOps.span(), resPtr->bound, resPtr->widthTicks, resPtr->heightTicks, resPtr->usedZoom) == 1) : [&] {
            QueryEvaluationState state { &el.document(), cond.condition.compiledOps.isEmpty() ? cond.condition.serializedText : emptyString(), cond.condition.compiledOps.isEmpty() ? cond.name.string() : emptyString(), resPtr->container, evalState, resPtr->style, resPtr->parentStyle, { OptionSet<CQ::Axis>::fromRaw(reqFlags & 0x0Fu), static_cast<bool>(reqFlags & 0x10u) } };
            return (cssSelectorEvaluateQuery(state, cond.condition.compiledOps.span(), cond.condition.envMask, 1, resPtr->bound | (static_cast<uint64_t>(reqFlags) << 24) | (static_cast<uint64_t>(cond.condition.parserFlags) << 32) | (cond.condition.compiledHint ? ((1ull << 63) | (static_cast<uint64_t>(cond.condition.compiledHint) << 35)) : 0), resPtr->widthTicks >= 0 ? LayoutUnit::fromRawValue(resPtr->widthTicks).toDouble() : -1.0, resPtr->heightTicks >= 0 ? LayoutUnit::fromRawValue(resPtr->heightTicks).toDouble() : -1.0, resPtr->usedZoom) & 0xFFu) == 1;
        }()) return true;
    }
    return false;
}

bool ContainerQueryEvaluator::evaluate(const CQ::ContainerQuery& containerQuery) const {
    return evalContainerQuery(m_element, containerQuery, m_selectionMode, m_scopeOrdinal, m_evaluationState);
}

RefPtr<const Element> ContainerQueryEvaluator::selectContainer(CQ::ContainerRequirements requirements, const WTF::String& name, const Element& element, SelectionMode selectionMode, ScopeOrdinal scopeOrdinal, const ContainerQueryEvaluationState* evaluationState)
{
    ContainerBindCacheEntry res;
    return selectAndBindContainerFast(&element, nullptr, &name, selectionMode, scopeOrdinal, evaluationState, requirements.sizeAxes.toRaw() | (requirements.scrollState ? 16u : 0), false, res) ? res.container : nullptr;
}

LayoutSize ContainerQueryEvaluator::queryContainerSize(const RenderBox& queryContainer)
{
    auto size = queryContainer.contentBoxSize();
    auto hasGutter = !queryContainer.style().scrollbarGutter().isAuto();
    if (queryContainer.hasAutoScrollbar(ScrollbarOrientation::Vertical) && !(hasGutter && queryContainer.isHorizontalWritingMode()))
        size.expand(queryContainer.verticalScrollbarWidth(), 0);
    if (queryContainer.hasAutoScrollbar(ScrollbarOrientation::Horizontal) && !(hasGutter && !queryContainer.isHorizontalWritingMode()))
        size.expand(0, queryContainer.horizontalScrollbarHeight());
    return size;
}

LayoutSize ContainerQueryEvaluator::queryContainerLogicalSize(const RenderBox& queryContainer)
{
    auto size = queryContainerSize(queryContainer);
    return queryContainer.isHorizontalWritingMode() ? size : size.transposedSize();
}

IfConditionEvaluator::Result IfConditionEvaluator::evaluate(CSSParserTokenRange branchCondition) {
    QueryEvaluationState state { m_styleBuilder, m_context, branchCondition.serialize(CSSParserToken::SerializationMode::CustomProperty) };
    uint16_t out = cssSelectorEvaluateQuery(state, { }, 0, 2, (state.parentStyle ? 16ull : 0) | (m_context.cssScrollStateContainerQueriesEnabled ? 32ull : 0) | ((!state.document->renderView() || state.document->renderView()->writingMode().isHorizontal()) ? 64ull : 0) | (state.style->writingMode().isHorizontal() ? 128ull : 0) | (((m_context.cssScrollStateContainerQueriesEnabled ? 1ull : 0) | (m_context.cssTreeCountingFunctionsEnabled ? 2ull : 0) | (isUASheetBehavior(m_context.mode) ? 4ull : 0) | (m_context.useSystemAppearance ? 8ull : 0) | (m_context.viewportSegmentsAPIEnabled ? 16ull : 0)) << 32), -1.0, -1.0, 1.0);
    if (out & 0x10)
        m_referencedAttrTaintedValue = true;
    return !(out & 3) ? Result::True : ((out & 3) == 1 ? Result::False : Result::Invalid);
}

} // namespace Style

} // namespace WebCore
