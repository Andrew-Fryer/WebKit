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

#pragma once

#include <WebCore/Attribute.h>
#include <WebCore/CSSSelectorList.h>
#include <WebCore/CommonAtomStrings.h>
#include <WebCore/ContainerNode.h>
#include <WebCore/Document.h>
#include <WebCore/ElementInlines.h>
#include <WebCore/ElementTraversal.h>
#include <WebCore/HTMLDocument.h>
#include <WebCore/HTMLNames.h>
#include <WebCore/NodeInlines.h>
#include <WebCore/QualifiedName.h>
#include <WebCore/ShadowRoot.h>
#include <WebCore/Text.h>
#include <algorithm>
#include <array>
#include <bit>
#include <span>
#include <type_traits>
#include <wtf/ASCIICType.h>
#include <wtf/MainThread.h>
#include <wtf/NeverDestroyed.h>
#include <wtf/SwiftBridging.h>
#include <wtf/Vector.h>
#include <wtf/text/AtomString.h>

namespace WebCore {

// FIXME: Move these helpers to Swift when Element and Document move to Swift.

namespace detail {
struct SWIFT_UNAVAILABLE_IN_SWIFT ElementCursorTable {
    std::array<const Element*, 262144> slots;
    std::array<const Element*, 4096> mruPtr;
    std::array<uint64_t, 4096> mruPacked;
    std::array<uint16_t, 3> slotGen { 0, 0, 0 };
    uint32_t count { 3 };
    uint16_t epoch { 1 }, scopeDepth { 0 }, travGen { 1 }, travOwnerDepth { 0 };
    ALWAYS_INLINE void enterScope() {
        RELEASE_ASSERT(isMainThread() && scopeDepth < std::numeric_limits<uint16_t>::max());
        ++scopeDepth;
    }
    ALWAYS_INLINE void clearTraversalSlots() {
        slotGen = { 0, 0, 0 };
        travOwnerDepth = 0;
        for (uint32_t i = 1; i < 3u; ++i)
            if (const Element* p = std::exchange(slots[i], nullptr))
                p->deref();
    }
    ALWAYS_INLINE void leaveScope() {
        RELEASE_ASSERT(isMainThread() && scopeDepth);
        uint16_t leavingDepth = scopeDepth--;
        if (!scopeDepth)
            reset();
        else if (leavingDepth == travOwnerDepth) [[unlikely]]
            clearTraversalSlots();
    }
    ALWAYS_INLINE void reset() {
        uint32_t n = std::exchange(count, 3u);
        slotGen = { 0, 0, 0 };
        travOwnerDepth = 0;
        uint16_t nextEpoch = static_cast<uint16_t>((epoch + 1u) & 0x3FFFu);
        if (!nextEpoch) [[unlikely]] {
            nextEpoch = 1u;
            mruPtr = { };
            mruPacked = { };
        }
        epoch = nextEpoch;
        for (uint32_t i = 1; i < n; ++i) if (const Element* p = std::exchange(slots[i], nullptr)) p->deref();
    }
    NEVER_INLINE uint64_t internMiss(const Element* p, uint32_t idx) {
        RELEASE_ASSERT(isMainThread() && scopeDepth);
        if (count >= 262144u) [[unlikely]]
            return 0ull;
        uint32_t s = count++;
        const auto& doc = p->document();
        const auto* ed = p->elementData();
        const bool inShadow = p->isInShadowTree(), hasAttrs = ed && !ed->isEmpty(), isHTML = p->isHTMLElement();
        const auto* sr = p->shadowRoot();
        p->ref();
        slots[s] = p;
        mruPtr[idx] = p;
        return mruPacked[idx] = (static_cast<uint64_t>(((ed && ed->hasID()) ? 1u : 0) | ((ed && ed->hasClass()) ? 2u : 0) | (hasAttrs ? 4u : 0) | (isHTML ? 8u : 0) | (p->isSVGElement() ? 16u : 0) | (p->isMathMLElement() ? 32u : 0) | (p->isConnected() ? 64u : 0) | (p->isFinishedParsingChildren() ? 256u : 0) | (p->isLink() ? 512u : 0) | (inShadow ? 1024u : 0) | (sr ? 2048u : 0) | (p->isDefinedCustomElement() ? 4096u : 0) | (doc.isHTMLDocument() ? 8192u : 0) | (!doc.inQuirksMode() ? 16384u : 0) | ((inShadow && p->isInUserAgentShadowTree()) ? (1u << 15) : 0) | ((p->parentElement() && p->parentElement()->shadowRoot() && p->assignedSlot()) ? (1u << 16) : 0) | ((inShadow && hasAttrs && p->hasAttributeWithoutSynchronization(HTMLNames::partAttr) && !p->partNames().isEmpty()) ? (1u << 17) : 0) | ((sr && !sr->partMappings().isEmpty()) ? (1u << 18) : 0) | ((isHTML && p->hasTagName(HTMLNames::slotTag)) ? (1u << 22) : 0)) << 32) | (static_cast<uint64_t>(epoch) << 18) | s;
    }
};
WEBCORE_EXPORT extern ElementCursorTable g_cursorTable;
inline bool mappedPartReachesTarget(const AtomString& name, const Element* scopeElement, const Element* hostPtr, const AtomString& targetPart) SWIFT_UNAVAILABLE_IN_SWIFT {
    const auto* h = scopeElement->shadowHost();
    return (!h || h == hostPtr) ? (name == targetPart) : (scopeElement->containingShadowRoot() && scopeElement->containingShadowRoot()->partMappings().find(name) != scopeElement->containingShadowRoot()->partMappings().end() && std::ranges::any_of(scopeElement->containingShadowRoot()->partMappings().find(name)->value, [&](const auto& m) { return mappedPartReachesTarget(m, h, hostPtr, targetPart); }));
}
} // namespace detail

struct SWIFT_UNAVAILABLE_IN_SWIFT ElementCursorScope {
    WTF_MAKE_NONCOPYABLE(ElementCursorScope);
    ElementCursorScope() { detail::g_cursorTable.enterScope(); }
    ~ElementCursorScope() { detail::g_cursorTable.leaveScope(); }
};

struct SWIFT_NONSENDABLE ElementCursor {
    ElementCursor() = default;
    explicit ElementCursor(uint64_t pk) SWIFT_UNAVAILABLE_IN_SWIFT : m_handle(static_cast<uint32_t>(pk)), m_fastFlags(static_cast<uint32_t>(pk >> 32)) { }
    static ALWAYS_INLINE ElementCursor intern(const Element* p) SWIFT_UNAVAILABLE_IN_SWIFT {
        uint32_t idx = p ? (static_cast<uint32_t>((std::bit_cast<uintptr_t>(p) >> 5) ^ (std::bit_cast<uintptr_t>(p) >> 15)) & 4095u) : 0u;
        return !p ? ElementCursor { } : ElementCursor { (detail::g_cursorTable.mruPtr[idx] == p && (static_cast<uint32_t>(detail::g_cursorTable.mruPacked[idx]) >> 18) == detail::g_cursorTable.epoch) ? detail::g_cursorTable.mruPacked[idx] : detail::g_cursorTable.internMiss(p, idx) };
    }
    static ALWAYS_INLINE ElementCursor internTraversal(const Element* p, ElementCursor prev, uint32_t inheritedFlags) SWIFT_UNAVAILABLE_IN_SWIFT {
        RELEASE_ASSERT(isMainThread() && detail::g_cursorTable.scopeDepth);
        if (!detail::g_cursorTable.travOwnerDepth) [[unlikely]]
            detail::g_cursorTable.travOwnerDepth = detail::g_cursorTable.scopeDepth;
        else if (detail::g_cursorTable.travOwnerDepth != detail::g_cursorTable.scopeDepth) [[unlikely]]
            return intern(p);
        uint32_t s = (prev.m_handle & 0x3FFFFu) == 1u ? 2u : 1u;
        uint16_t g = static_cast<uint16_t>((detail::g_cursorTable.travGen + 1u) & 0x3FFFu);
        if (!g) [[unlikely]]
            g = 1u;
        if (g == detail::g_cursorTable.slotGen[3u - s]) [[unlikely]]
            g = g < 0x3FFFu ? static_cast<uint16_t>(g + 1u) : static_cast<uint16_t>(1u);
        detail::g_cursorTable.travGen = g;
        detail::g_cursorTable.slotGen[s] = g;
        p->ref();
        if (const Element* old = std::exchange(detail::g_cursorTable.slots[s], p))
            old->deref();
        const auto* ed = p->elementData();
        return ElementCursor { (static_cast<uint64_t>(inheritedFlags | (ed ? ((ed->hasID() ? 1u : 0) | (ed->hasClass() ? 2u : 0) | (!ed->isEmpty() ? 4u : 0)) : 0) | (p->isHTMLElement() ? (8u | (p->hasTagName(HTMLNames::slotTag) ? (1u << 22) : 0)) : 0) | (p->isSVGElement() ? 16u : 0) | (p->isMathMLElement() ? 32u : 0) | (p->isFinishedParsingChildren() ? 256u : 0) | (p->isLink() ? 512u : 0) | (p->isDefinedCustomElement() ? 4096u : 0) | ((p->parentElement() && p->parentElement()->shadowRoot() && p->assignedSlot()) ? (1u << 16) : 0)) << 32) | (static_cast<uint64_t>(g) << 18) | s };
    }
    ALWAYS_INLINE const Element* targetElement() const { uint32_t s = m_handle & 0x3FFFFu; return (s && (m_handle >> 18) == (s < 3u ? detail::g_cursorTable.slotGen[s] : detail::g_cursorTable.epoch) && s < detail::g_cursorTable.count) ? detail::g_cursorTable.slots[s] : nullptr; }
    ALWAYS_INLINE bool isNull() const { return !m_handle; }
    ALWAYS_INLINE bool operator==(const ElementCursor& o) const { return m_handle == o.m_handle || targetElement() == o.targetElement(); }
    ALWAYS_INLINE ElementCursor step(ElementCursor within, uint8_t op) const {
        const auto* p = targetElement();
        if (!p || op >= 12) return !p ? ElementCursor { } : intern(op == 12 ? p->parentElement() : (op == 13 ? ElementTraversal::previousSibling(*p) : (op == 14 ? ElementTraversal::nextSibling(*p) : ElementTraversal::firstChild(*p))));
        const ContainerNode* root = (!op || op == 8 || op == 9) ? (!op ? static_cast<const ContainerNode*>(p->shadowRoot()) : (op == 8 ? p->userAgentShadowRoot() : p->containingShadowRoot())) : ((op & 1) ? (within.targetElement() ? static_cast<const ContainerNode*>(within.targetElement()->shadowRoot()) : nullptr) : within.targetElement());
        return intern((!op || op == 8 || op == 9) ? (root ? ElementTraversal::firstChild(*root) : nullptr) : (op <= 3 ? (op == 1 ? ElementTraversal::lastChild(*p) : (op == 2 ? p->document().documentElement() : p->parentElementInComposedTree())) : (op >= 10 ? (op == 11 ? p->shadowHost() : (is<ShadowRoot>(p->parentNode()) ? downcast<ShadowRoot>(*p->parentNode()).host() : nullptr)) : (root ? (op >= 6 ? ElementTraversal::nextSkippingChildren(*p, root) : ElementTraversal::next(*p, root)) : nullptr))));
    }
    ALWAYS_INLINE uint32_t fastFlags() const { return m_fastFlags; }
    ALWAYS_INLINE bool hasFlag(uint8_t bit) const { return bit < 32 && ((((0x0047FF7Fu >> bit) & 1u) ? m_fastFlags : quickFlags()) & (1u << bit)) != 0; }
    ALWAYS_INLINE uint32_t quickFlags() const { const auto* p = targetElement(); return p ? (m_fastFlags | (p->hovered() ? 128u : 0) | ((static_cast<uint32_t>(p->styleValidity()) & 7u) << 19)) : 0; }
private:
    uint32_t m_handle { 0 }, m_fastFlags { 0 };
};

static_assert(sizeof(ElementCursor) == 8 && std::is_trivially_copyable_v<ElementCursor>);

ALWAYS_INLINE ElementCursor makeElementCursor(const Element& element) { RELEASE_ASSERT(isMainThread() && detail::g_cursorTable.scopeDepth); return ElementCursor::intern(&element); }

ALWAYS_INLINE bool matchElementAtom(ElementCursor el, const CSSSelectorListStorage& st, uint32_t atomIdx, uint8_t kind) { const auto* p = el.targetElement(); return p && (!kind ? p->hasClassName(st.atomRefAt(atomIdx)) : (kind == 1 ? p->hasClassNamePrefix(st.atomRefAt(atomIdx)) : (p->hasID() && p->elementData()->idForStyleResolution() == st.atomRefAt(atomIdx)))); }
ALWAYS_INLINE bool matchElementTag(ElementCursor el, const CSSSelectorListStorage& st, uint32_t qnameIdx) { const auto* p = el.targetElement(); const auto& qn = st.qnameRefAt(qnameIdx); return p && (qn == anyQName() || ((((p->isHTMLElement() && p->document().isHTMLDocument()) ? qn.localNameLowercase() : qn.localName()) == starAtom() || ((p->isHTMLElement() && p->document().isHTMLDocument()) ? qn.localNameLowercase() : qn.localName()) == p->localName()) && (qn.namespaceURI() == starAtom() || qn.namespaceURI() == p->namespaceURI()))); }
ALWAYS_INLINE bool selectorTagHasHTMLOrStarNS(const CSSSelectorListStorage& st, uint32_t qnameIdx) { const auto& ns = st.qnameRefAt(qnameIdx).namespaceURI(); return ns == starAtom() || ns == HTMLNames::xhtmlNamespaceURI; }

ALWAYS_INLINE int8_t cursorMatchAttrNameAndExact(ElementCursor el, uint32_t attrIdx, const CSSSelectorListStorage& st, uint32_t qnameIdx, uint32_t valAtomIdx, uint8_t flags) { const auto* p = el.targetElement(); const auto& qn = st.qnameRefAt(qnameIdx); return (!p || !p->hasAttributesWithoutUpdate() || attrIdx >= p->attributeCount() || !p->attributeAt(attrIdx).matches(qn.prefix(), (flags & 1u) ? qn.localNameLowercase() : qn.localName(), qn.namespaceURI())) ? -1 : (((flags & 2u) || ((flags & 4u) && valAtomIdx != CSSSelectorRecord::NoIndex && p->attributeAt(attrIdx).value() == st.atomRefAt(valAtomIdx))) ? 2 : (((flags >> 3) == std::to_underlying(CSSSelector::AttributeMatchType::CaseInsensitive) || ((flags >> 3) != std::to_underlying(CSSSelector::AttributeMatchType::CaseSensitive) && (flags & 1u) && !HTMLDocument::isCaseSensitiveAttribute(qn))) ? 1 : 0)); }
ALWAYS_INLINE uint32_t cursorFilterHash(ElementCursor el, uint8_t kind, uint32_t index) { const auto* p = el.targetElement(); return (!p || (kind == 5 && (!p->hasAttributesWithoutUpdate() || index >= p->attributeCount()))) ? 0u : (kind != 5 ? (kind == 6 ? ((p->elementData() && p->hasAttributes()) ? p->attributeCount() : 0u) : (!kind ? p->localNameLowercase().impl()->existingHash() : (kind == 1 ? (p->hasID() ? p->elementData()->idForStyleResolution().impl()->existingHash() : 0u) : (kind == 2 ? (p->hasClass() ? p->elementData()->classNames().size() : 0u) : (kind == 3 ? ((p->hasClass() && index < p->elementData()->classNames().size()) ? p->elementData()->classNames()[index].impl()->existingHash() : 0u) : (p->hasAttributesWithoutUpdate() ? p->attributeCount() : 0u)))))) : ((p->attributeAt(index).localNameLowercase() != HTMLNames::classAttr->localName() && p->attributeAt(index).localNameLowercase() != HTMLNames::idAttr->localName() && p->attributeAt(index).localNameLowercase() != HTMLNames::styleAttr->localName()) ? p->attributeAt(index).localNameLowercase().impl()->existingHash() : 0u)); }

ALWAYS_INLINE uint64_t atomStringIdentity(const AtomString& atom) { return std::bit_cast<uintptr_t>(atom.impl()); }
ALWAYS_INLINE AtomString qualifiedNameAtom(const QualifiedName& name, uint8_t part) { return !part ? name.localName() : (part == 1 ? name.localNameLowercase() : (part == 2 ? name.prefix() : name.namespaceURI())); }
ALWAYS_INLINE QualifiedName elementTagQNameCopy(const Element* element, uint32_t attrIndex) { return attrIndex == std::numeric_limits<uint32_t>::max() ? (element ? element->tagQName() : anyQName()) : ((element && element->hasAttributesWithoutUpdate() && attrIndex < element->attributeCount()) ? element->attributeAt(attrIndex).name() : nullQName()); }
using CSSSelectorMutableUInt32Span = std::span<uint32_t>;
using CSSSelectorMutableUInt64Span = std::span<uint64_t>;
ALWAYS_INLINE uint64_t cursorAtomKey(ElementCursor el, uint8_t kind, uint32_t index) { const auto* p = el.targetElement(); return !p ? 0 : (!kind ? (p->hasID() ? std::bit_cast<uintptr_t>(p->idForStyleResolution().impl()) : 0) : (kind == 1 ? ((p->hasClass() && index < p->classNames().size()) ? std::bit_cast<uintptr_t>(p->classNames()[index].impl()) : 0) : (kind == 2 ? std::bit_cast<uintptr_t>(p->localNameLowercase().impl()) : (kind == 3 ? std::bit_cast<uintptr_t>(p->tagQName().impl()) : (kind == 4 ? std::bit_cast<uintptr_t>(p->userAgentPart().impl()) : 0))))); }
ALWAYS_INLINE uint32_t cursorFillAttrKeys(ElementCursor el, [[clang::noescape]] CSSSelectorMutableUInt64Span out, bool lowercase) {
    const auto* p = el.targetElement();
    uint32_t total = (p && p->hasAttributesWithoutUpdate()) ? p->attributeCount() : 0;
    for (uint32_t i = 0, limit = static_cast<uint32_t>(std::min<size_t>(total, out.size())); i < limit; ++i) out[i] = std::bit_cast<uintptr_t>((lowercase ? p->attributeAt(i).localNameLowercase() : p->attributeAt(i).localName()).impl());
    return total;
}

ALWAYS_INLINE uint32_t cursorFillClassKeys(ElementCursor el, [[clang::noescape]] CSSSelectorMutableUInt64Span out) {
    const auto* p = el.targetElement();
    uint32_t total = (p && p->hasClass()) ? static_cast<uint32_t>(p->elementData()->classNames().size()) : 0;
    for (uint32_t i = 0, limit = static_cast<uint32_t>(std::min<size_t>(total, out.size())); i < limit; ++i) out[i] = std::bit_cast<uintptr_t>(p->elementData()->classNames()[i].impl());
    return total;
}

ALWAYS_INLINE bool elementMatchesPartNames(const Element& el, const Element* hostPtr, const CSSSelectorListStorage& st, uint32_t spanStart, uint32_t spanLen) SWIFT_UNAVAILABLE_IN_SWIFT {
    if (!spanLen || !el.isInShadowTree() || !el.hasAttributesWithoutUpdate() || !el.hasAttributeWithoutSynchronization(HTMLNames::partAttr) || el.partNames().isEmpty()) return false;
    const auto parts = el.partNames();
    const Element* directHost = el.shadowHost();
    if (directHost && directHost != hostPtr) for (const Element* h = directHost; h && h != hostPtr; h = h->shadowHost()) if (!h->shadowRoot() || h->shadowRoot()->partMappings().isEmpty()) return false;
    for (uint32_t k = 0; k < spanLen; ++k)
        if (const auto& target = st.atomRefAt(spanStart + k); (!directHost || directHost == hostPtr) ? !parts.contains(target) : !std::ranges::any_of(parts, [&](const auto& pn) { return detail::mappedPartReachesTarget(pn, &el, hostPtr, target); })) return false;
    return true;
}

ALWAYS_INLINE bool cursorMatchesPartNames(ElementCursor el, ElementCursor matchingHost, const CSSSelectorListStorage& st, uint32_t spanStart, uint32_t spanLen) { return el.targetElement() && elementMatchesPartNames(*el.targetElement(), matchingHost.targetElement(), st, spanStart, spanLen); }

ALWAYS_INLINE uint32_t cursorFillFilterHashes(ElementCursor el, uint32_t startOffset, [[clang::noescape]] CSSSelectorMutableUInt32Span out) {
    const auto* p = el.targetElement();
    if (!p) return 0;
    uint32_t total = 0, count = 0, cap = static_cast<uint32_t>(out.size());
    auto emit = [&](uint32_t h) { if (total++ >= startOffset && count < cap) out[count++] = h; };
    emit(p->localNameLowercase().impl()->existingHash() * 13u);
    if (p->hasID() && p->elementData()->idForStyleResolution().impl()->existingHash()) emit(p->elementData()->idForStyleResolution().impl()->existingHash() * 17u);
    if (p->hasClass()) for (const auto& cls : p->elementData()->classNames()) emit(cls.impl()->existingHash() * 19u);
    if (p->hasAttributesWithoutUpdate()) for (unsigned i = 0, n = p->attributeCount(); i < n; ++i) if (const auto& l = p->attributeAt(i).localNameLowercase(); l != HTMLNames::classAttr->localName() && l != HTMLNames::idAttr->localName() && l != HTMLNames::styleAttr->localName() && l.impl()->existingHash()) emit(l.impl()->existingHash() * 23u);
    return count;
}

ALWAYS_INLINE ElementCursor cursorStepDescendant(ElementCursor cur, ElementCursor root, bool descend, int32_t& outPopCount) {
    const auto *p = cur.targetElement(), *r = root.targetElement();
    const Element* next = (p && r && descend) ? ElementTraversal::firstChild(*p) : nullptr;
    int32_t pops = next ? -1 : 0;
    if (p && r && !next) {
        for (const Element* n = p; n && n != r && !next; n = n->parentElement()) {
            next = ElementTraversal::nextSibling(*n);
            pops += !next;
        }
    }
    outPopCount = pops;
    return (!next ? ElementCursor { } : ((!next->shadowRoot() && !(root.fastFlags() & 1024u)) ? ElementCursor::internTraversal(next, cur, root.fastFlags() & 0x6040u) : ElementCursor::intern(next)));
}

inline int8_t elementMatchesRightmostCompoundFast(const Element& el, const CSSSelectorListStorage& st, bool isQuirksMode, uint32_t startIndex = 0, uint32_t* outResumeIndex = nullptr, int32_t scopeOrdinal = 0, bool allowStatefulPseudos = false, bool allowBooleanPositive = false, bool stopAtHasScope = false, bool allowMultiCompoundAccept = true) SWIFT_UNAVAILABLE_IN_SWIFT;

namespace detail {
ALWAYS_INLINE int8_t undecidedWithResumeIndex(uint32_t* outResumeIndex, uint32_t resumeIndex) SWIFT_UNAVAILABLE_IN_SWIFT {
    if (outResumeIndex)
        *outResumeIndex = resumeIndex;
    return -1;
}

inline bool matchesStructuralPseudoFast(const Element& el, const CSSSelectorListStorage& st, const CSSSelectorRecord& r, int8_t& decided) SWIFT_UNAVAILABLE_IN_SWIFT {
    if (r.pseudoType == std::to_underlying(CSSSelector::PseudoClass::Empty)) {
        const Node* n = el.firstChild();
        while (n && !n->isElementNode() && (!is<Text>(*n) || downcast<Text>(*n).data().isEmpty()))
            n = n->nextSibling();
        decided = 1;
        return !n;
    }
    bool back = r.pseudoType == std::to_underlying(CSSSelector::PseudoClass::LastChild) || r.pseudoType == std::to_underlying(CSSSelector::PseudoClass::OnlyChild) || r.pseudoType == std::to_underlying(CSSSelector::PseudoClass::LastOfType) || r.pseudoType == std::to_underlying(CSSSelector::PseudoClass::OnlyOfType) || r.pseudoType == std::to_underlying(CSSSelector::PseudoClass::NthLastChild) || r.pseudoType == std::to_underlying(CSSSelector::PseudoClass::NthLastOfType), ofType = r.pseudoType == std::to_underlying(CSSSelector::PseudoClass::FirstOfType) || r.pseudoType == std::to_underlying(CSSSelector::PseudoClass::LastOfType) || r.pseudoType == std::to_underlying(CSSSelector::PseudoClass::OnlyOfType) || r.pseudoType == std::to_underlying(CSSSelector::PseudoClass::NthOfType) || r.pseudoType == std::to_underlying(CSSSelector::PseudoClass::NthLastOfType);
    auto cnt = [&](bool fwd, bool once) {
        int64_t c = 1;
        for (const Element* s = fwd ? ElementTraversal::previousSibling(el) : ElementTraversal::nextSibling(el); s; s = fwd ? ElementTraversal::previousSibling(*s) : ElementTraversal::nextSibling(*s)) {
            if (ofType && !el.tagQName().matches(s->tagQName()))
                continue;
            if (once)
                return int64_t { 2 };
            ++c;
        }
        return c;
    };
    if (back && el.parentElement() && !el.parentElement()->isFinishedParsingChildren()) {
        decided = 0;
        return false;
    }
    if (r.pseudoType == std::to_underlying(CSSSelector::PseudoClass::FirstChild) || r.pseudoType == std::to_underlying(CSSSelector::PseudoClass::FirstOfType) || r.pseudoType == std::to_underlying(CSSSelector::PseudoClass::LastChild) || r.pseudoType == std::to_underlying(CSSSelector::PseudoClass::LastOfType) || r.pseudoType == std::to_underlying(CSSSelector::PseudoClass::OnlyChild) || r.pseudoType == std::to_underlying(CSSSelector::PseudoClass::OnlyOfType)) {
        decided = 1;
        return (r.pseudoType == std::to_underlying(CSSSelector::PseudoClass::OnlyChild) || r.pseudoType == std::to_underlying(CSSSelector::PseudoClass::OnlyOfType)) ? (cnt(true, true) == 1 && cnt(false, true) == 1) : (cnt(!back, true) == 1);
    }
    if ((r.pseudoType == std::to_underlying(CSSSelector::PseudoClass::NthChild) || r.pseudoType == std::to_underlying(CSSSelector::PseudoClass::NthLastChild) || r.pseudoType == std::to_underlying(CSSSelector::PseudoClass::NthOfType) || r.pseudoType == std::to_underlying(CSSSelector::PseudoClass::NthLastOfType)) && r.auxIndex != CSSSelectorRecord::NoIndex && (ofType || st.rarePayloadAt(r.auxIndex).sublistIndex == CSSSelectorRecord::NoIndex)) {
        auto p = st.rarePayloadAt(r.auxIndex);
        int64_t a = p.nthA, d = cnt(!back, false) - p.nthB;
        decided = 1;
        return !a ? !d : ((a > 0 ? d >= 0 : d <= 0) && !(d % a));
    }
    decided = 0;
    return false;
}
ALWAYS_INLINE int8_t elementMatchesCompoundOnly(const Element& el, const CSSSelectorListStorage& st, uint32_t startIndex, uint32_t& outEnd, uint32_t* outResume, bool allowStatefulPseudos, bool allowBooleanPositive, bool failOnUndecided) SWIFT_UNAVAILABLE_IN_SWIFT {
    const auto recs = st.records();
    bool allDecided = true, isHTML = el.isHTMLElement() && el.document().isHTMLDocument();
    uint32_t resume = startIndex;
    for (uint32_t i = startIndex; i < recs.size(); ++i) {
        outEnd = i;
        const auto& r = recs[i];
        if (r.match == std::to_underlying(CSSSelector::Match::PseudoElement))
            return undecidedWithResumeIndex(outResume, resume);
        if (r.match == std::to_underlying(CSSSelector::Match::Class) || r.match == std::to_underlying(CSSSelector::Match::Id) || r.match == std::to_underlying(CSSSelector::Match::Tag) || r.match == std::to_underlying(CSSSelector::Match::Set) || (r.match == std::to_underlying(CSSSelector::Match::List) && (r.flags & CSSSelectorRecord::FlagIsEquivalentToClass))) {
            if (r.match == std::to_underlying(CSSSelector::Match::List) ? (r.auxIndex == CSSSelectorRecord::NoIndex || !el.hasClassName(st.atomRefAt(r.auxIndex))) : (r.primaryIndex == CSSSelectorRecord::NoIndex || (r.match == std::to_underlying(CSSSelector::Match::Class) ? !el.hasClassName(st.atomRefAt(r.primaryIndex)) : (r.match == std::to_underlying(CSSSelector::Match::Id) ? (!el.hasID() || el.elementData()->idForStyleResolution() != st.atomRefAt(r.primaryIndex)) : (r.match == std::to_underlying(CSSSelector::Match::Tag) ? (st.qnameRefAt(r.primaryIndex) != anyQName() && (((isHTML ? st.qnameRefAt(r.primaryIndex).localNameLowercase() : st.qnameRefAt(r.primaryIndex).localName()) != starAtom() && (isHTML ? st.qnameRefAt(r.primaryIndex).localNameLowercase() : st.qnameRefAt(r.primaryIndex).localName()) != el.localName()) || (st.qnameRefAt(r.primaryIndex).namespaceURI() != starAtom() && st.qnameRefAt(r.primaryIndex).namespaceURI() != el.namespaceURI()))) : (!el.elementData() || !el.hasAttributes() || std::ranges::none_of(el.attributes(), [&](const auto& a) { return a.matches(st.qnameRefAt(r.primaryIndex).prefix(), isHTML ? st.qnameRefAt(r.primaryIndex).localNameLowercase() : st.qnameRefAt(r.primaryIndex).localName(), st.qnameRefAt(r.primaryIndex).namespaceURI()); }))))))) return int8_t { 0 };
        } else if ((r.match == std::to_underlying(CSSSelector::Match::Exact) || r.match == std::to_underlying(CSSSelector::Match::Begin) || r.match == std::to_underlying(CSSSelector::Match::End) || r.match == std::to_underlying(CSSSelector::Match::Contain) || r.match == std::to_underlying(CSSSelector::Match::Hyphen)) && r.primaryIndex != CSSSelectorRecord::NoIndex && r.auxIndex != CSSSelectorRecord::NoIndex) {
            const auto& qn = st.qnameRefAt(r.primaryIndex);
            const auto& val = st.atomRefAt(r.auxIndex);
            int8_t ciState = -1;
            if ((val.isEmpty() && r.match != std::to_underlying(CSSSelector::Match::Exact) && r.match != std::to_underlying(CSSSelector::Match::Hyphen)) || !el.elementData() || !el.hasAttributes() || std::ranges::none_of(el.attributes(), [&](const auto& a) {
                if (!a.matches(qn.prefix(), isHTML ? qn.localNameLowercase() : qn.localName(), qn.namespaceURI())) return false;
                if (r.match == std::to_underlying(CSSSelector::Match::Exact) && a.value() == val) return true;
                bool ci = ciState >= 0 ? (ciState != 0) : ((ciState = (r.attributeMatchType == std::to_underlying(CSSSelector::AttributeMatchType::CaseInsensitive) || (r.attributeMatchType != std::to_underlying(CSSSelector::AttributeMatchType::CaseSensitive) && isHTML && !HTMLDocument::isCaseSensitiveAttribute(qn))) ? 1 : 0) != 0);
                return r.match == std::to_underlying(CSSSelector::Match::Exact) ? (ci && equalIgnoringASCIICase(a.value(), val)) : (r.match == std::to_underlying(CSSSelector::Match::Begin) ? (ci ? a.value().startsWithIgnoringASCIICase(val) : a.value().startsWith(val)) : (r.match == std::to_underlying(CSSSelector::Match::End) ? (ci ? a.value().endsWithIgnoringASCIICase(val) : a.value().endsWith(val)) : (r.match == std::to_underlying(CSSSelector::Match::Contain) ? (ci ? a.value().containsIgnoringASCIICase(val) : a.value().contains(val)) : ((ci ? equalIgnoringASCIICase(a.value(), val) : a.value() == val) || (a.value().length() > val.length() && (ci ? a.value().startsWithIgnoringASCIICase(val) : a.value().startsWith(val)) && a.value()[val.length()] == '-')))));
            })) return int8_t { 0 };
        } else if (r.match == std::to_underlying(CSSSelector::Match::PseudoClass) && allowStatefulPseudos && r.pseudoType != std::to_underlying(CSSSelector::PseudoClass::Not) && r.pseudoType != std::to_underlying(CSSSelector::PseudoClass::Is) && r.pseudoType != std::to_underlying(CSSSelector::PseudoClass::Where)) {
            int8_t dec = 0;
            if (!matchesStructuralPseudoFast(el, st, r, dec) && (dec || (allDecided = false))) return int8_t { 0 };
        } else if (r.match == std::to_underlying(CSSSelector::Match::PseudoClass) && (r.pseudoType == std::to_underlying(CSSSelector::PseudoClass::Not) || r.pseudoType == std::to_underlying(CSSSelector::PseudoClass::Is) || r.pseudoType == std::to_underlying(CSSSelector::PseudoClass::Where)) && r.auxIndex != CSSSelectorRecord::NoIndex) {
            const auto* sub = st.sublistAt(st.rarePayloadAt(r.auxIndex).sublistIndex);
            bool isNot = r.pseudoType == std::to_underlying(CSSSelector::PseudoClass::Not), anyMatch = false, anyUnknown = !sub || sub->records().empty();
            for (uint32_t s = 0, n = sub ? sub->records().size() : 0; s < n && !anyMatch; ) {
                int8_t sr = elementMatchesRightmostCompoundFast(el, *sub, false, s, nullptr, 0, allowStatefulPseudos, true);
                anyMatch = sr == 1;
                anyUnknown |= sr < 0;
                while (s < n && !(sub->records()[s++].flags & CSSSelectorRecord::FlagIsFirstInComplex)) { }
            }
            if (isNot ? anyMatch : (!anyMatch && !anyUnknown)) return int8_t { 0 };
            if (isNot ? anyUnknown : (!anyMatch || (r.pseudoType == std::to_underlying(CSSSelector::PseudoClass::Is) && !allowBooleanPositive))) allDecided = false;
        } else allDecided = false;
        if (failOnUndecided && !allDecided) return int8_t { -1 };
        if ((r.flags & CSSSelectorRecord::FlagIsFirstInComplex) || r.relation != std::to_underlying(CSSSelector::Relation::Subselector)) break;
        if (allDecided) resume = i + 1;
    }
    if (outResume)
        *outResume = resume;
    return allDecided ? int8_t { 1 } : int8_t { -1 };
}
} // namespace detail

inline int8_t elementMatchesRightmostCompoundFast(const Element& el, const CSSSelectorListStorage& st, bool isQuirksMode, uint32_t startIndex, uint32_t* outResumeIndex, int32_t scopeOrdinal, bool allowStatefulPseudos, bool allowBooleanPositive, bool stopAtHasScope, bool allowMultiCompoundAccept) SWIFT_UNAVAILABLE_IN_SWIFT {
    const auto recs = st.records();
    if (isQuirksMode || startIndex >= recs.size())
        return detail::undecidedWithResumeIndex(outResumeIndex, startIndex);
    const auto& r0 = recs[startIndex];
    if (scopeOrdinal > 0) {
        if (scopeOrdinal == 127) {
            if (r0.match != std::to_underlying(CSSSelector::Match::PseudoClass) || r0.pseudoType != std::to_underlying(CSSSelector::PseudoClass::Host) || !(r0.flags & CSSSelectorRecord::FlagIsFirstInComplex)) return int8_t { -1 };
            const auto* sub = r0.auxIndex != CSSSelectorRecord::NoIndex ? st.sublistAt(st.rarePayloadAt(r0.auxIndex).sublistIndex) : nullptr;
            return r0.auxIndex == CSSSelectorRecord::NoIndex ? int8_t { 1 } : ((sub && !sub->records().empty() && std::ranges::count_if(sub->records(), [](const auto& sr) { return (sr.flags & CSSSelectorRecord::FlagIsFirstInComplex) != 0; }) == 1) ? elementMatchesRightmostCompoundFast(el, *sub, false, 0, nullptr, 0, allowStatefulPseudos, allowBooleanPositive) : int8_t { -1 });
        }
        const auto* sub = (scopeOrdinal < 127 && r0.match == std::to_underlying(CSSSelector::Match::PseudoElement) && r0.pseudoType == std::to_underlying(CSSSelector::PseudoElement::Slotted) && r0.relation == std::to_underlying(CSSSelector::Relation::ShadowSlotted) && startIndex + 1 < recs.size() && recs[startIndex + 1].match == std::to_underlying(CSSSelector::Match::Tag) && recs[startIndex + 1].primaryIndex != CSSSelectorRecord::NoIndex && st.qnameRefAt(recs[startIndex + 1].primaryIndex) == anyQName() && (recs[startIndex + 1].flags & CSSSelectorRecord::FlagIsFirstInComplex) && r0.auxIndex != CSSSelectorRecord::NoIndex) ? st.sublistAt(st.rarePayloadAt(r0.auxIndex).sublistIndex) : nullptr;
        return (sub && !sub->records().empty() && std::ranges::count_if(sub->records(), [](const auto& sr) { return (sr.flags & CSSSelectorRecord::FlagIsFirstInComplex) != 0; }) == 1) ? elementMatchesRightmostCompoundFast(el, *sub, false, 0, nullptr, 0, allowStatefulPseudos, allowBooleanPositive) : int8_t { -1 };
    }
    if (r0.match == std::to_underlying(CSSSelector::Match::PseudoElement) && r0.pseudoType == std::to_underlying(CSSSelector::PseudoElement::Part) && r0.relation == std::to_underlying(CSSSelector::Relation::ShadowPartDescendant) && r0.auxIndex != CSSSelectorRecord::NoIndex && r0.listCount > 0 && startIndex + 1 < recs.size()) {
        const Element* host = el.shadowHost();
        for (int32_t d = -1; host && scopeOrdinal < d; --d) host = host->shadowHost();
        return (!host || !elementMatchesPartNames(el, host, st, st.rarePayloadAt(r0.auxIndex).listOffset, r0.listCount)) ? int8_t { 0 } : elementMatchesRightmostCompoundFast(*host, st, false, startIndex + 1, nullptr, scopeOrdinal == 0 ? 127 : 0, allowStatefulPseudos, allowBooleanPositive);
    }
    if (scopeOrdinal != 0) return int8_t { -1 };
    uint32_t endIdx = startIndex, resume = startIndex;
    int8_t cr0 = detail::elementMatchesCompoundOnly(el, st, startIndex, endIdx, &resume, allowStatefulPseudos, allowBooleanPositive, false);
    if (cr0 <= 0)
        return !cr0 ? int8_t { 0 } : detail::undecidedWithResumeIndex(outResumeIndex, resume);
    if ((recs[endIdx].flags & CSSSelectorRecord::FlagIsFirstInComplex) || (stopAtHasScope && endIdx + 1 < recs.size() && recs[endIdx + 1].match == std::to_underlying(CSSSelector::Match::HasScope) && (recs[endIdx + 1].flags & CSSSelectorRecord::FlagIsFirstInComplex)))
        return allowMultiCompoundAccept ? int8_t { 1 } : detail::undecidedWithResumeIndex(outResumeIndex, resume);
    auto mapKind = [&](uint8_t rel) -> uint8_t { return rel == std::to_underlying(CSSSelector::Relation::Child) ? 1u : (rel == std::to_underlying(CSSSelector::Relation::DescendantSpace) ? 2u : ((allowStatefulPseudos && rel == std::to_underlying(CSSSelector::Relation::DirectAdjacent)) ? 3u : ((allowStatefulPseudos && rel == std::to_underlying(CSSSelector::Relation::IndirectAdjacent)) ? 4u : 0u))); };
    uint8_t kind = stopAtHasScope ? 0u : mapKind(recs[endIdx].relation), sp = 0;
    if (!kind || endIdx + 1 >= recs.size())
        return detail::undecidedWithResumeIndex(outResumeIndex, endIdx);
    std::array<std::pair<const Element*, uint64_t>, 8> stk;
    uint32_t compStart = endIdx + 1, compEnd = compStart;
    const Element* cand = kind <= 2 ? el.parentElement() : ElementTraversal::previousSibling(el);
    for (uint32_t guard = 0; guard < 512; ++guard) {
        while (!cand && sp > 0) {
            compStart = static_cast<uint32_t>(stk[--sp].second);
            kind = static_cast<uint8_t>(stk[sp].second >> 32);
            cand = kind == 2 ? stk[sp].first->parentElement() : ElementTraversal::previousSibling(*stk[sp].first);
        }
        if (!cand) return int8_t { 0 };
        int8_t cr = detail::elementMatchesCompoundOnly(*cand, st, compStart, compEnd, nullptr, allowStatefulPseudos, allowBooleanPositive, true);
        if (cr < 0)
            return detail::undecidedWithResumeIndex(outResumeIndex, endIdx);
        if (cr == 0) cand = kind == 2 ? cand->parentElement() : (kind == 4 ? ElementTraversal::previousSibling(*cand) : nullptr);
        else if (recs[compEnd].flags & CSSSelectorRecord::FlagIsFirstInComplex)
            return allowMultiCompoundAccept ? int8_t { 1 } : detail::undecidedWithResumeIndex(outResumeIndex, endIdx);
        else {
            uint8_t nextKind = compEnd + 1 < recs.size() ? mapKind(recs[compEnd].relation) : 0u;
            if (!nextKind || ((kind == 2 || kind == 4) && sp >= 8))
                return detail::undecidedWithResumeIndex(outResumeIndex, endIdx);
            if (kind == 2 || kind == 4) stk[sp++] = { cand, compStart | (static_cast<uint64_t>(kind) << 32) };
            compStart = compEnd + 1;
            kind = nextKind;
            cand = nextKind <= 2 ? cand->parentElement() : ElementTraversal::previousSibling(*cand);
        }
    }
    return detail::undecidedWithResumeIndex(outResumeIndex, endIdx);
}

ALWAYS_INLINE int8_t cursorMatchesRightmostCompoundFast(ElementCursor c, const CSSSelectorListStorage& st, bool isQuirksMode, uint32_t startIndex = 0) { const auto* p = c.targetElement(); return p ? elementMatchesRightmostCompoundFast(*p, st, isQuirksMode, startIndex) : 0; }
ALWAYS_INLINE int8_t cursorMatchesListRightmostFast(ElementCursor c, const CSSSelectorList& list, bool isQuirksMode, uint32_t startIndex, int32_t scopeOrdinal, bool allowStatefulPseudos) { const auto* p = c.targetElement(); return (p && list.storage()) ? elementMatchesRightmostCompoundFast(*p, *list.storage(), isQuirksMode, startIndex, nullptr, scopeOrdinal, allowStatefulPseudos, allowStatefulPseudos) : 0; }

} // namespace WebCore
