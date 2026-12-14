/*
 * Copyright (C) 2008, 2014, 2026 Apple Inc. All rights reserved.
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

#pragma once

#include <WebCore/CSSSelector.h>
#include <WebCore/CommonAtomStrings.h>
#include <bit>
#include <iterator>
#include <memory>
#include <span>
#include <wtf/FixedVector.h>
#include <wtf/RefCounted.h>
#include <wtf/SwiftBridging.h>
#include <wtf/TZoneMalloc.h>

namespace WebCore {

#if ENABLE(CSS_SELECTOR_JIT)
struct CompiledSelector;
#endif

struct SWIFT_UNAVAILABLE_IN_SWIFT HasArgumentCacheSlot {
    uint32_t filterKey { 0 };
    uint8_t relationAndFlags { 0 }, traversalKind { 0 }, compiledPurpose { 0 };
    bool initialized { false };
#if ENABLE(CSS_SELECTOR_JIT)
    std::unique_ptr<CompiledSelector> compiledSelector;
#endif
};

// Flat 16-byte trivially copyable selector record read by Swift via Span<CSSSelectorRecord> and backed by side vectors
// on a sealed CSSSelectorListStorage.
struct CSSSelectorRecord {
    enum : uint16_t { FlagIsFirstInComplex = 1u << 0, FlagIsLastInComplex = 1u << 1, FlagIsImplicit = 1u << 2, FlagIsForPage = 1u << 3, FlagMatchLowerCase = 1u << 4, FlagIsEquivalentToClass = 1u << 5, FlagTagIsForNamespaceRule = 1u << 6 };
    static constexpr uint32_t NoIndex = 0xFFFFFFFFu;
    uint8_t match { 0 }, relation { 0 }, pseudoType { 0 }, attributeMatchType { 0 };
    uint16_t flags { 0 }, listCount { 0 };
    uint32_t primaryIndex { NoIndex }, auxIndex { NoIndex };
};

static_assert(sizeof(CSSSelectorRecord) == 16 && std::is_trivially_copyable_v<CSSSelectorRecord>);

using CSSSelectorRecordSpan = std::span<const CSSSelectorRecord>;

struct CSSSelectorRarePayload {
    enum class ListKind : uint8_t { None = 0, Strings = 1, Identifiers = 2, Integers = 3 };

    uint32_t serializingValueAtom { CSSSelectorRecord::NoIndex }, argumentAtom { CSSSelectorRecord::NoIndex }, sublistIndex { CSSSelectorRecord::NoIndex };
    int32_t nthA { 0 }, nthB { 0 };
    uint32_t listOffset { 0 };
    ListKind listKind { ListKind::None };
};

static_assert(std::is_trivially_copyable_v<CSSSelectorRarePayload>);

// The scalar fields of one record a parser writes into a CSSSelectorListStorage, as raw values: the writer checks each.
struct CSSSelectorFields {
    enum Flag : uint16_t { ContinuesComplexSelector = 1 << 0, MatchLowerCase = 1 << 1, Implicit = 1 << 2, ForPage = 1 << 3, TagIsForNamespaceRule = 1 << 4, EquivalentToClass = 1 << 5, LastFlag = EquivalentToClass };
    enum class List : uint8_t { None, Strings, Identifiers, Integers };
    uint8_t match { 0 }, relation { std::to_underlying(CSSSelector::Relation::DescendantSpace) }, pseudoType { 0 }, attributeMatchType { 0 };
    uint16_t flags { 0 };
    List list { List::None };
};

// The records of a CSSSelectorList, shared by its copies. Once sealed into a CSSSelectorList, neither m_records nor any
// side vector is mutated again; m_selectors is either populated at construction or lazily materialized once for C++
// readers (such as SelectorCompiler JIT).
class SWIFT_NONSENDABLE CSSSelectorListStorage : public RefCounted<CSSSelectorListStorage> {
    WTF_MAKE_TZONE_ALLOCATED(CSSSelectorListStorage);
public:
    struct RareStorage;
    static Ref<CSSSelectorListStorage> createWithCapacities(size_t records, size_t atoms = 0, size_t qnames = 0);
    WEBCORE_EXPORT ~CSSSelectorListStorage();

    CSSSelectorListStorage* mutableSelf() const { return m_self; }
    Ref<CSSSelectorListStorage> sliceRecords(uint32_t start, uint32_t maxCount, uint32_t& outEnd) const SWIFT_UNAVAILABLE_IN_SWIFT;
    HasArgumentCacheSlot& ensureHasArgumentSlot(uint32_t index, uint32_t currentEpoch) const SWIFT_UNAVAILABLE_IN_SWIFT;

    uint32_t recordCount() const { return m_records.size(); }
    bool hasExplicitNestingParent() const { return m_hasExplicitNestingParent; }
    CSSSelectorRecord recordAt(uint32_t index) const { return index < m_records.size() ? m_records[index] : CSSSelectorRecord { }; }
    CSSSelectorRecordSpan records() const LIFETIME_BOUND { RELEASE_ASSERT(m_isHeldByList); return m_records.span(); }
    const AtomString& atomRefAt(uint32_t index) const LIFETIME_BOUND SWIFT_UNAVAILABLE_IN_SWIFT { RELEASE_ASSERT(index < m_atoms.size()); return m_atoms[index]; }
    const QualifiedName& qnameRefAt(uint32_t index) const LIFETIME_BOUND SWIFT_UNAVAILABLE_IN_SWIFT { RELEASE_ASSERT(index < m_qnames.size()); return m_qnames[index]; }
    AtomString atomAt(uint32_t index) const { return index < m_atoms.size() ? m_atoms[index] : nullAtom(); }
    uint64_t atomIdentityAt(uint32_t index) const { return index < m_atoms.size() ? std::bit_cast<uintptr_t>(m_atoms[index].impl()) : 0; }
    QualifiedName qnameAt(uint32_t index) const { return index < m_qnames.size() ? m_qnames[index] : nullQName(); }
    uint64_t qnameIdentityAt(uint32_t index) const { return index < m_qnames.size() ? std::bit_cast<uintptr_t>(m_qnames[index].impl()) : 0; }
    ALWAYS_INLINE bool tagIsUniversalAt(uint32_t index) const { return index < m_qnames.size() && m_qnames[index].localName() == starAtom(); }
    ALWAYS_INLINE uint64_t tagLocalNameIdentityAt(uint32_t index, bool lowercase) const { return index < m_qnames.size() ? std::bit_cast<uintptr_t>((lowercase ? m_qnames[index].localNameLowercase() : m_qnames[index].localName()).impl()) : 0; }
    CSSSelectorListStorage* sublistAt(uint32_t index) const;
    CSSSelectorList sublistViewAt(uint32_t i) const;
    CSSSelectorRarePayload rarePayloadAt(uint32_t index) const;
    int32_t intItemAt(uint32_t index) const;
    uint64_t hasArgumentSlotMeta(uint32_t index) const;
    uintptr_t storageIdentity() const { return std::bit_cast<uintptr_t>(this); }
    uint64_t cachedDedupHash0() const { return m_cachedDedupHash0; }
    void setCachedDedupHash0(uint64_t hash) const { m_cachedDedupHash0 = hash; }
    unsigned complexCount() const { if (!m_complexCount) for (const auto& r : m_records) m_complexCount += static_cast<bool>(r.flags & CSSSelectorRecord::FlagIsFirstInComplex); return m_complexCount; }

    WEBCORE_EXPORT std::span<const CSSSelector> ensureSelectors() const LIFETIME_BOUND SWIFT_UNAVAILABLE_IN_SWIFT;

    // The writer: one whole record per call, in the list's order. Each call traps on a value CSSSelector cannot hold,
    // on an argument the record's readers dereference unchecked and it lacks, and once a list holds the storage, so
    // the records are a valid list after every call. Atoms and names are taken by value.
    // A simple selector with no name and no argument (id, class, a pseudo-class or pseudo-element without one, ...).
    void appendSimpleSelector(CSSSelectorFields, const AtomString& value);
    // A type selector (`name`), an attribute selector (`name`, `value`) or a pseudo-class or pseudo-element with an
    // argument: `selectorList`, a storage written before, becomes its list (a list holds it from then on), and its
    // argument list has `listSize` items, null or 0 until setListItem sets them.
    void appendSelector(CSSSelectorFields, const AtomString& value, const QualifiedName& name, const AtomString& argument, int a, int b, CSSSelectorListStorage* selectorList, uint32_t listSize);
    // Item `item` of the last record's argument list: `atom` (and `integerOrQuoted` != 0 for a quoted identifier),
    // or the integer `integerOrQuoted`.
    void setListItem(size_t item, const AtomString& atom, int integerOrQuoted);

private:
    friend class CSSSelectorList;
    CSSSelectorListStorage() = default;

    RareStorage& ensureRare() const;
    ALWAYS_INLINE void appendDirectRecord(CSSSelectorFields, CSSSelectorRecord);

    // End of a multipart selector is indicated by m_isLastInComplexSelector bit in the last item.
    CSSSelectorListStorage* m_self { this };
    Vector<CSSSelectorRecord, 2> m_records;
    Vector<AtomString, 4> m_atoms;
    Vector<QualifiedName, 1> m_qnames;
    mutable std::unique_ptr<RareStorage> m_rare;
    mutable uint64_t m_cachedDedupHash0 { 0 };
    mutable uint32_t m_complexCount { 0 };
    bool m_isHeldByList { false }, m_hasExplicitNestingParent { false }, m_crossesShadow { false };
} DERIVED_CLASS_SWIFT_SHARED_REFERENCE(.ref, .deref);

// A value handle on a CSSSelectorListStorage: copying a list shares its records. An empty list holds none.
class __attribute__((swift_attr("~Sendable"))) CSSSelectorList {
    WTF_MAKE_TZONE_ALLOCATED(CSSSelectorList);
public:
    CSSSelectorList() = default;
    CSSSelectorList(const CSSSelectorList&) = default;
    CSSSelectorList(CSSSelectorList&&) = default;
    explicit CSSSelectorList(Ref<CSSSelectorListStorage>&&);
    ALWAYS_INLINE explicit CSSSelectorList(CSSSelectorListStorage& storage) : m_storage((storage.m_isHeldByList && !storage.m_records.isEmpty()) ? &storage : nullptr) {
        if (!storage.m_isHeldByList) [[unlikely]] *this = CSSSelectorList(Ref { storage });
    }

    CSSSelectorListStorage* storage() const { return m_storage.get(); }
    CSSSelectorRecordSpan records() const LIFETIME_BOUND { return m_storage ? m_storage->records() : CSSSelectorRecordSpan { }; }

    bool isEmpty() const { return !componentCount(); }
    const CSSSelector& first() const LIFETIME_BOUND { return selectorAt(0); }
    const CSSSelector& selectorAt(size_t index) const LIFETIME_BOUND
    {
        auto span = selectors();
        RELEASE_ASSERT(index < span.size());
        return span[index];
    }

    struct const_iterator {
        friend class CSSSelectorList;
        using value_type = CSSSelector;
        using difference_type = std::ptrdiff_t;
        using pointer = const CSSSelector*;
        using reference = const CSSSelector&;
        using iterator_category = std::forward_iterator_tag;
        reference operator*() const { return *m_ptr; }
        pointer operator->() const { return m_ptr; }
        bool operator==(const const_iterator&) const = default;
        const_iterator() = default;
        const_iterator(pointer ptr)
            : m_ptr(ptr)
        { }

WTF_ALLOW_UNSAFE_BUFFER_USAGE_BEGIN
        const_iterator& operator++()
        {
            // Skip subparts of compound selectors.
            while (m_ptr->precedingInComplexSelector())
                ++m_ptr;
            ++m_ptr;
            return *this;
        }
WTF_ALLOW_UNSAFE_BUFFER_USAGE_END

        const_iterator operator++(int)
        {
            const_iterator temp = *this;
            ++*this;
            return temp;
        }

    private:
        pointer m_ptr = nullptr;
    };
    const_iterator begin() const LIFETIME_BOUND { return { selectors().data() }; }
    const_iterator end() const LIFETIME_BOUND { return { std::to_address(selectors().end()) }; }

    bool hasExplicitNestingParent() const
    {
        return m_storage && m_storage->hasExplicitNestingParent();
    }

    WEBCORE_EXPORT String selectorsText() const;
    void buildSelectorsText(StringBuilder&) const;

    unsigned componentCount() const { return m_storage ? m_storage->recordCount() : 0; }
    unsigned size() const { return m_storage ? m_storage->complexCount() : 0; }

    CSSSelectorList& operator=(CSSSelectorList&&) = default;

private:
    std::span<const CSSSelector> selectors() const LIFETIME_BOUND { return m_storage ? m_storage->ensureSelectors() : std::span<const CSSSelector> { }; }

    RefPtr<CSSSelectorListStorage> m_storage;
};

ALWAYS_INLINE CSSSelectorList CSSSelectorListStorage::sublistViewAt(uint32_t i) const {
    auto* sub = sublistAt(i);
    return sub ? CSSSelectorList { *sub } : CSSSelectorList { };
}

} // namespace WebCore
