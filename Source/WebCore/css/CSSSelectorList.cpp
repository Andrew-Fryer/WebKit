/*
 * Copyright (C) 2008, 2012, 2013, 2014, 2026 Apple Inc. All rights reserved.
 * Copyright (C) 2009 Google Inc. All rights reserved.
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
 * PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF
 * LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "config.h"
#include "CSSSelectorList.h"

#include "CSSSelectorInlines.h"
#include "CommonAtomStrings.h"
#if ENABLE(CSS_SELECTOR_JIT)
#include "CompiledSelector.h"
#endif
#include <algorithm>
#include <limits>
#include <wtf/TZoneMallocInlines.h>
#include <wtf/text/StringBuilder.h>

namespace WebCore {

struct CSSSelectorListStorage::RareStorage {
    WTF_MAKE_STRUCT_TZONE_ALLOCATED(RareStorage);
    Vector<CSSSelector> selectors;
    Vector<Ref<CSSSelectorListStorage>> sublists;
    Vector<CSSSelectorRarePayload> rarePayloads;
    Vector<int32_t> intItems;
    Vector<HasArgumentCacheSlot> hasSlots;
    uint32_t compiledHasEpoch { 0 };
};

WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSSelectorListStorage);
WTF_MAKE_STRUCT_TZONE_ALLOCATED_IMPL(CSSSelectorListStorage::RareStorage);
WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSSelectorList);

CSSSelectorListStorage::~CSSSelectorListStorage() = default;

CSSSelectorListStorage::RareStorage& CSSSelectorListStorage::ensureRare() const {
    return *(m_rare ? m_rare : (m_rare = makeUnique<RareStorage>()));
}

CSSSelectorListStorage* CSSSelectorListStorage::sublistAt(uint32_t index) const {
    return (m_rare && index < m_rare->sublists.size()) ? m_rare->sublists[index].ptr() : nullptr;
}

CSSSelectorRarePayload CSSSelectorListStorage::rarePayloadAt(uint32_t index) const {
    return (m_rare && index < m_rare->rarePayloads.size()) ? m_rare->rarePayloads[index] : CSSSelectorRarePayload { };
}

int32_t CSSSelectorListStorage::intItemAt(uint32_t index) const {
    return (m_rare && index < m_rare->intItems.size()) ? m_rare->intItems[index] : 0;
}

uint64_t CSSSelectorListStorage::hasArgumentSlotMeta(uint32_t index) const {
    return (m_rare && index < m_rare->hasSlots.size()) ? (static_cast<uint64_t>(m_rare->hasSlots[index].filterKey) | (static_cast<uint64_t>(m_rare->hasSlots[index].traversalKind) << 32) | (static_cast<uint64_t>(m_rare->hasSlots[index].relationAndFlags) << 40)) : 0;
}

HasArgumentCacheSlot& CSSSelectorListStorage::ensureHasArgumentSlot(uint32_t index, uint32_t currentEpoch) const {
    RELEASE_ASSERT(m_isHeldByList && index < m_records.size());
    auto& r = ensureRare();
    if (std::exchange(r.compiledHasEpoch, currentEpoch) != currentEpoch) r.hasSlots.clear();
    return index >= r.hasSlots.size() ? (r.hasSlots.grow(m_records.size()), r.hasSlots[index]) : r.hasSlots[index];
}

Ref<CSSSelectorListStorage> CSSSelectorListStorage::createWithCapacities(size_t records, size_t atoms, size_t qnames) {
    Ref s = adoptRef(*new CSSSelectorListStorage());
    return s->m_records.reserveInitialCapacity(records), s->m_atoms.reserveInitialCapacity(atoms), s->m_qnames.reserveInitialCapacity(qnames), s;
}

template<typename T, size_t inlineCapacity>
static uint32_t internRecent(Vector<T, inlineCapacity>& vec, const T& item) {
    size_t i = vec.size(), floor = i > 4 ? i - 4 : 0;
    while (i > floor)
        if (vec[--i] == item) return static_cast<uint32_t>(i);
    vec.append(item);
    return static_cast<uint32_t>(vec.size() - 1);
}

std::span<const CSSSelector> CSSSelectorListStorage::ensureSelectors() const {
    RELEASE_ASSERT(m_isHeldByList);
    if (m_records.isEmpty() || !ensureRare().selectors.isEmpty())
        return m_records.isEmpty() ? std::span<const CSSSelector> { } : m_rare->selectors.span();
    auto& r = *m_rare;
    r.selectors.reserveInitialCapacity(m_records.size());
    for (uint32_t idx = 0; idx < m_records.size(); ++idx) {
        const auto& rec = m_records[idx];
        CSSSelector sel;
        sel.m_match = rec.match;
        sel.m_relation = rec.relation;
        sel.m_pseudoType = rec.pseudoType;
        sel.m_attributeMatchType = rec.attributeMatchType;
        sel.m_storageIndex = idx;
        sel.m_ownerStorage = m_self;
        sel.m_isFirstInComplexSelector = static_cast<bool>(rec.flags & CSSSelectorRecord::FlagIsFirstInComplex);
        sel.m_isLastInComplexSelector = static_cast<bool>(rec.flags & CSSSelectorRecord::FlagIsLastInComplex);
        sel.m_isImplicit = static_cast<bool>(rec.flags & CSSSelectorRecord::FlagIsImplicit);
        sel.m_isForPage = static_cast<bool>(rec.flags & CSSSelectorRecord::FlagIsForPage);
        sel.m_isEquivalentToClassSelector = static_cast<bool>(rec.flags & CSSSelectorRecord::FlagIsEquivalentToClass);
        sel.m_tagIsForNamespaceRule = static_cast<bool>(rec.flags & CSSSelectorRecord::FlagTagIsForNamespaceRule);
        if ((sel.match() == CSSSelector::Match::Tag || sel.isAttributeSelector()) && rec.primaryIndex < m_qnames.size()) sel.m_name = m_qnames[rec.primaryIndex];
        if (sel.isAttributeSelector()) sel.m_rareData = adoptRef(*new CSSSelector::RareData(atomAt(rec.auxIndex)));
        else if (rec.auxIndex < r.rarePayloads.size()) {
            const auto& pay = r.rarePayloads[rec.auxIndex];
            Ref rare = adoptRef(*new CSSSelector::RareData(atomAt(rec.primaryIndex)));
            rare->serializingValue = pay.serializingValueAtom < m_atoms.size() ? m_atoms[pay.serializingValueAtom] : rare->serializingValue;
            rare->argument = atomAt(pay.argumentAtom);
            rare->a = pay.nthA;
            rare->b = pay.nthB;
            if (pay.sublistIndex < r.sublists.size())
                rare->selectorList = makeUnique<CSSSelectorList>(Ref { r.sublists[pay.sublistIndex].get() });
            if (pay.listKind == CSSSelectorRarePayload::ListKind::Strings) rare->stringList = FixedVector<AtomString>(m_atoms.span().subspan(pay.listOffset, rec.listCount));
            else if (pay.listKind == CSSSelectorRarePayload::ListKind::Integers) rare->integerList = FixedVector<int>(r.intItems.span().subspan(pay.listOffset, rec.listCount));
            else if (pay.listKind == CSSSelectorRarePayload::ListKind::Identifiers)
                rare->langList = FixedVector<PossiblyQuotedIdentifier>::createWithSizeFromGenerator(rec.listCount, [&](size_t i) {
                    return PossiblyQuotedIdentifier { m_atoms[pay.listOffset + i], r.intItems[pay.listOffset + i] != 0 };
                });
            sel.m_rareData = WTF::move(rare);
        } else if (sel.match() != CSSSelector::Match::Tag && rec.primaryIndex < m_atoms.size())
            sel.m_value = m_atoms[rec.primaryIndex];
        r.selectors.append(WTF::move(sel));
    }
    return r.selectors.span();
}

ALWAYS_INLINE void CSSSelectorListStorage::appendDirectRecord(CSSSelectorFields fields, CSSSelectorRecord record) {
    RELEASE_ASSERT(!m_isHeldByList && (!m_rare || m_rare->selectors.isEmpty()) && fields.relation <= std::to_underlying(CSSSelector::Relation::ShadowSlotted) && fields.flags <= (CSSSelectorFields::LastFlag << 1) - 1 && (!(fields.flags & CSSSelectorFields::EquivalentToClass) || record.match == std::to_underlying(CSSSelector::Match::List)) && (!(fields.flags & CSSSelectorFields::TagIsForNamespaceRule) || record.match == std::to_underlying(CSSSelector::Match::Tag)));
    if (fields.flags & CSSSelectorFields::ContinuesComplexSelector) {
        RELEASE_ASSERT(!m_records.isEmpty());
        auto pr = static_cast<CSSSelector::Relation>(m_records.last().relation);
        m_crossesShadow |= pr == CSSSelector::Relation::ShadowDescendant || pr == CSSSelector::Relation::ShadowPartDescendant || pr == CSSSelector::Relation::ShadowSlotted;
        m_records.last().flags &= ~CSSSelectorRecord::FlagIsFirstInComplex;
    } else {
        RELEASE_ASSERT(m_records.isEmpty() || (static_cast<CSSSelector::Relation>(m_records.last().relation) == CSSSelector::Relation::Subselector ? m_crossesShadow : static_cast<CSSSelector::Relation>(m_records.last().relation) <= CSSSelector::Relation::IndirectAdjacent));
        m_crossesShadow = false;
        record.flags |= CSSSelectorRecord::FlagIsLastInComplex;
    }
    record.flags |= CSSSelectorRecord::FlagIsFirstInComplex | ((fields.flags & CSSSelectorFields::Implicit) ? CSSSelectorRecord::FlagIsImplicit : 0) | ((fields.flags & CSSSelectorFields::ForPage) ? CSSSelectorRecord::FlagIsForPage : 0) | ((fields.flags & CSSSelectorFields::EquivalentToClass) ? CSSSelectorRecord::FlagIsEquivalentToClass : 0) | ((fields.flags & CSSSelectorFields::TagIsForNamespaceRule) ? CSSSelectorRecord::FlagTagIsForNamespaceRule : 0);
    record.relation = fields.relation;
    m_hasExplicitNestingParent |= record.match == std::to_underlying(CSSSelector::Match::NestingParent) || record.match == std::to_underlying(CSSSelector::Match::ForgivingUnknownNestContaining);
    m_records.append(record);
}

void CSSSelectorListStorage::appendSimpleSelector(CSSSelectorFields fields, const AtomString& value) {
    auto match = static_cast<CSSSelector::Match>(fields.match);
    RELEASE_ASSERT(fields.match <= std::to_underlying(CSSSelector::Match::ForgivingUnknownNestContaining) && fields.list == CSSSelectorFields::List::None && match != CSSSelector::Match::Tag && (match < CSSSelector::Match::Exact || match > CSSSelector::Match::End || match == CSSSelector::Match::PseudoClass || match == CSSSelector::Match::PseudoElement) && (match != CSSSelector::Match::PagePseudoClass || fields.pseudoType <= std::to_underlying(CSSSelector::PagePseudoClass::Right)) && ((match != CSSSelector::Match::Id && match != CSSSelector::Match::Class && match != CSSSelector::Match::ClassPrefix) || !value.isNull()) && (match != CSSSelector::Match::PseudoClass || (fields.pseudoType <= std::to_underlying(CSSSelector::PseudoClass::WindowInactive) && (!CSSSelector::pseudoClassMayHaveArgument(static_cast<CSSSelector::PseudoClass>(fields.pseudoType)) || fields.pseudoType == std::to_underlying(CSSSelector::PseudoClass::Host) || fields.pseudoType == std::to_underlying(CSSSelector::PseudoClass::Heading)))) && (match != CSSSelector::Match::PseudoElement || (fields.pseudoType <= std::to_underlying(CSSSelector::PseudoElement::WebKitUnknown) && !CSSSelector::pseudoElementMayHaveArgument(static_cast<CSSSelector::PseudoElement>(fields.pseudoType)) && (!value.isNull() || (fields.pseudoType != std::to_underlying(CSSSelector::PseudoElement::UserAgentPart) && fields.pseudoType != std::to_underlying(CSSSelector::PseudoElement::UserAgentPartLegacyAlias))))));
    CSSSelectorRecord record { .match = fields.match, .pseudoType = (match == CSSSelector::Match::PseudoClass || match == CSSSelector::Match::PseudoElement || match == CSSSelector::Match::PagePseudoClass) ? fields.pseudoType : uint8_t { 0 } };
    if (!value.isNull()) {
        AtomString lower;
        const AtomString& matching = (fields.flags & CSSSelectorFields::MatchLowerCase) ? (lower = value.convertToASCIILowercase()) : value;
        record.primaryIndex = internRecent(m_atoms, matching);
        if (matching != value) {
            record.flags |= CSSSelectorRecord::FlagMatchLowerCase;
            record.auxIndex = static_cast<uint32_t>(ensureRare().rarePayloads.size());
            m_rare->rarePayloads.append({ .serializingValueAtom = internRecent(m_atoms, value) });
        }
    }
    appendDirectRecord(fields, record);
}

static bool storageArgumentAllowed(CSSSelector::Match match, uint8_t pseudo, bool hasSelectorList, CSSSelectorFields::List list) {
    using List = CSSSelectorFields::List;
    if (match == CSSSelector::Match::PseudoClass) {
        RELEASE_ASSERT(pseudo <= std::to_underlying(CSSSelector::PseudoClass::WindowInactive));
        auto pc = static_cast<CSSSelector::PseudoClass>(pseudo);
        return (pc == CSSSelector::PseudoClass::NthChild || pc == CSSSelector::PseudoClass::NthLastChild) ? list == List::None : ((pc == CSSSelector::PseudoClass::Not || pc == CSSSelector::PseudoClass::Is || pc == CSSSelector::PseudoClass::Where || pc == CSSSelector::PseudoClass::WebKitAny || pc == CSSSelector::PseudoClass::Host || pc == CSSSelector::PseudoClass::Has) ? (hasSelectorList && list == List::None) : (!hasSelectorList && ((pc == CSSSelector::PseudoClass::Heading && list == List::Integers) || (pc == CSSSelector::PseudoClass::Lang && list == List::Identifiers) || (pc == CSSSelector::PseudoClass::ActiveViewTransitionType && list == List::Strings) || ((pc == CSSSelector::PseudoClass::NthOfType || pc == CSSSelector::PseudoClass::NthLastOfType || pc == CSSSelector::PseudoClass::Dir || pc == CSSSelector::PseudoClass::State) && list == List::None))));
    }
    RELEASE_ASSERT(match == CSSSelector::Match::PseudoElement && pseudo <= std::to_underlying(CSSSelector::PseudoElement::WebKitUnknown));
    auto pe = static_cast<CSSSelector::PseudoElement>(pseudo);
    return (pe == CSSSelector::PseudoElement::Slotted
#if ENABLE(VIDEO)
        || pe == CSSSelector::PseudoElement::Cue
#endif
        ) ? (hasSelectorList && list == List::None) : (!hasSelectorList && list == List::Strings && (pe == CSSSelector::PseudoElement::Highlight || pe == CSSSelector::PseudoElement::Picker || pe == CSSSelector::PseudoElement::Part || pe == CSSSelector::PseudoElement::ViewTransitionGroup || pe == CSSSelector::PseudoElement::ViewTransitionImagePair || pe == CSSSelector::PseudoElement::ViewTransitionOld || pe == CSSSelector::PseudoElement::ViewTransitionNew));
}

void CSSSelectorListStorage::appendSelector(CSSSelectorFields fields, const AtomString& value, const QualifiedName& name, const AtomString& argument, int a, int b, CSSSelectorListStorage* selectorList, uint32_t listSize) {
    auto match = static_cast<CSSSelector::Match>(fields.match);
    if (match == CSSSelector::Match::Tag) {
        RELEASE_ASSERT(value.isNull() && argument.isNull() && !selectorList && fields.list == CSSSelectorFields::List::None && !name.localName().isNull());
        return appendDirectRecord(fields, { .match = fields.match, .primaryIndex = internRecent(m_qnames, name) });
    }
    if (match != CSSSelector::Match::PseudoClass && match != CSSSelector::Match::PseudoElement) {
        RELEASE_ASSERT(argument.isNull() && !selectorList && match >= CSSSelector::Match::Exact && match <= CSSSelector::Match::End && fields.attributeMatchType <= std::to_underlying(CSSSelector::AttributeMatchType::CaseSensitive) && fields.list == CSSSelectorFields::List::None && (match == CSSSelector::Match::Set) == value.isNull() && !name.localName().isNull());
        return appendDirectRecord(fields, { .match = fields.match, .attributeMatchType = fields.attributeMatchType, .primaryIndex = internRecent(m_qnames, name), .auxIndex = value.isNull() ? CSSSelectorRecord::NoIndex : internRecent(m_atoms, value) });
    }
    RELEASE_ASSERT(storageArgumentAllowed(match, fields.pseudoType, !!selectorList, fields.list) && (!selectorList || selectorList->recordCount()) && (fields.list == CSSSelectorFields::List::None) == !listSize && listSize <= std::numeric_limits<uint16_t>::max() && (!argument.isNull() || match != CSSSelector::Match::PseudoClass || (fields.pseudoType != std::to_underlying(CSSSelector::PseudoClass::State) && fields.pseudoType != std::to_underlying(CSSSelector::PseudoClass::Dir))) && !m_isHeldByList && (!m_rare || m_rare->selectors.isEmpty()));
    auto& rare = ensureRare();
    AtomString lower;
    const AtomString& matching = (!value.isNull() && (fields.flags & CSSSelectorFields::MatchLowerCase)) ? (lower = value.convertToASCIILowercase()) : value;
    bool isNth = match == CSSSelector::Match::PseudoClass && (fields.pseudoType == std::to_underlying(CSSSelector::PseudoClass::NthChild) || fields.pseudoType == std::to_underlying(CSSSelector::PseudoClass::NthLastChild) || fields.pseudoType == std::to_underlying(CSSSelector::PseudoClass::NthOfType) || fields.pseudoType == std::to_underlying(CSSSelector::PseudoClass::NthLastOfType));
    CSSSelectorRecord record { .match = fields.match, .pseudoType = fields.pseudoType, .flags = static_cast<uint16_t>(matching != value ? CSSSelectorRecord::FlagMatchLowerCase : 0), .listCount = static_cast<uint16_t>(listSize), .primaryIndex = matching.isNull() ? CSSSelectorRecord::NoIndex : internRecent(m_atoms, matching), .auxIndex = static_cast<uint32_t>(rare.rarePayloads.size()) };
    CSSSelectorRarePayload payload { .serializingValueAtom = value.isNull() ? CSSSelectorRecord::NoIndex : internRecent(m_atoms, value), .argumentAtom = argument.isNull() ? CSSSelectorRecord::NoIndex : internRecent(m_atoms, argument), .sublistIndex = selectorList ? static_cast<uint32_t>(rare.sublists.size()) : CSSSelectorRecord::NoIndex, .nthA = isNth ? a : 0, .nthB = isNth ? b : 0, .listOffset = listSize ? static_cast<uint32_t>(fields.list == CSSSelectorFields::List::Identifiers ? std::max(m_atoms.size(), rare.intItems.size()) : (fields.list == CSSSelectorFields::List::Integers ? rare.intItems.size() : m_atoms.size())) : 0u, .listKind = listSize ? static_cast<CSSSelectorRarePayload::ListKind>(fields.list) : CSSSelectorRarePayload::ListKind::None };
    if (selectorList) {
        CSSSelectorList { Ref { *selectorList } };
        m_hasExplicitNestingParent |= selectorList->hasExplicitNestingParent();
        rare.sublists.append(Ref { *selectorList });
    }
    if (listSize && fields.list != CSSSelectorFields::List::Strings) rare.intItems.grow(payload.listOffset + listSize);
    while (listSize && fields.list != CSSSelectorFields::List::Integers && m_atoms.size() < payload.listOffset + listSize) m_atoms.append(emptyAtom());
    rare.rarePayloads.append(payload);
    return appendDirectRecord(fields, record);
}

void CSSSelectorListStorage::setListItem(size_t item, const AtomString& atom, int integerOrQuoted) {
    RELEASE_ASSERT(!m_isHeldByList && !m_records.isEmpty() && m_rare && item < m_records.last().listCount && m_records.last().auxIndex < m_rare->rarePayloads.size());
    const auto& pay = m_rare->rarePayloads[m_records.last().auxIndex];
    RELEASE_ASSERT(pay.listKind != CSSSelectorRarePayload::ListKind::None && (pay.listKind == CSSSelectorRarePayload::ListKind::Integers) == atom.isNull() && (pay.listKind != CSSSelectorRarePayload::ListKind::Strings || !integerOrQuoted));
    if (pay.listKind != CSSSelectorRarePayload::ListKind::Integers) m_atoms[pay.listOffset + item] = atom;
    if (pay.listKind != CSSSelectorRarePayload::ListKind::Strings) m_rare->intItems[pay.listOffset + item] = pay.listKind == CSSSelectorRarePayload::ListKind::Identifiers ? (integerOrQuoted ? 1 : 0) : integerOrQuoted;
}

CSSSelectorList::CSSSelectorList(Ref<CSSSelectorListStorage>&& storage) {
    if (!std::exchange(storage->m_isHeldByList, true))
        RELEASE_ASSERT(storage->m_records.isEmpty() || ((static_cast<CSSSelector::Relation>(storage->m_records.last().relation) == CSSSelector::Relation::Subselector ? storage->m_crossesShadow : static_cast<CSSSelector::Relation>(storage->m_records.last().relation) <= CSSSelector::Relation::IndirectAdjacent) && (storage->m_records.first().flags & CSSSelectorRecord::FlagIsLastInComplex) && (storage->m_records.last().flags & CSSSelectorRecord::FlagIsFirstInComplex)));
    if (!storage->m_records.isEmpty()) m_storage = WTF::move(storage);
}

String CSSSelectorList::selectorsText() const
{
    StringBuilder result;
    buildSelectorsText(result);
    return result.toString();
}

} // namespace WebCore
