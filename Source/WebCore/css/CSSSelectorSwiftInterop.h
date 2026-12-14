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

#include <WebCore/CSSPropertyConsumerSwiftTypes.h>
#include <WebCore/CSSSelectorDOMAccessors.h>
#include <WebCore/CSSSelectorList.h>
#include <WebCore/ContainerQuery.h>
#include <WebCore/Element.h>
#include <WebCore/GenericMediaQueryTypes.h>
#include <WebCore/MediaQuery.h>
#include <span>
#include <type_traits>
#include <wtf/Assertions.h>
#include <wtf/Noncopyable.h>
#include <wtf/SwiftBridging.h>
#include <wtf/Vector.h>
#include <wtf/text/AtomString.h>
#include <wtf/text/StringBuilder.h>

namespace WebCore {

// FIXME: Move these declarations to Swift when Element, Document, and StyleResolver move to Swift.

using CSSSelectorUInt8Span = std::span<const uint8_t>;
using CSSSelectorMutableUInt8Span = std::span<uint8_t>;
using CSSSelectorUInt32Span = std::span<const uint32_t>;

bool cssSelectorMatchesTestPredicate(const Element&, uint8_t predicateId);
bool cssSelectorMatchesLangItem(const Element&, AtomString identifier, bool wasQuoted);

uint32_t elementSelectorQueryUInt32(const Element&, uint8_t kind, const AtomString& arg);
AtomString elementSelectorQueryAtom(const Element&, uint8_t kind, uint32_t index, const AtomString& arg);
AtomString cssSwiftActiveAtom(uint8_t kind, uint32_t index);
uint32_t cssSwiftFillActiveClassKeys(uint8_t kind, [[clang::noescape]] std::span<uint64_t> out);

// Non-relocatable empty base for stack facades passed inout from C++ entry points into @_expose(Cxx) Swift functions.
class SWIFT_NONSENDABLE CSSSelectorSwiftFacade {
public:
    WTF_MAKE_NONCOPYABLE(CSSSelectorSwiftFacade);
    [[noreturn]] CSSSelectorSwiftFacade(CSSSelectorSwiftFacade&&) { RELEASE_ASSERT_NOT_REACHED(); }
    ~CSSSelectorSwiftFacade() { }
protected: CSSSelectorSwiftFacade() = default;
};

struct SWIFT_NONSENDABLE SelectorCheckingFacade : CSSSelectorSwiftFacade {
    uint64_t checkOp(ElementCursor, ElementCursor, const CSSSelectorListStorage*, uint32_t arg, uint8_t op, const AtomString&);
    int8_t runHasArgumentFast(ElementCursor element, ElementCursor scopeRoot, const CSSSelectorListStorage& sublist, uint32_t subStart, uint32_t subEnd, uint64_t packedFlags);
    AtomString requestedPseudoName() const;
protected: SelectorCheckingFacade() = default;
};

struct CSSStringBuilderState;

struct SWIFT_NONSENDABLE CSSStringBuilderFacade : CSSSelectorSwiftFacade, CSSParserSwiftTokenReader<CSSStringBuilderState> {
    void appendOutput(uint64_t packed, const AtomString&);
    void appendASCII(uint64_t packed);
    void appendCompiledOp(const MQ::CompiledQueryOp&);
    WTF::String queryStep(uint64_t packedMeta, uint32_t totalCount, const AtomString& nameOrType);
    WTF::AtomString tokenRangeAtom(uint32_t start, uint32_t end, uint8_t mode) const;
protected: CSSStringBuilderFacade() = default;
};

struct SWIFT_NONSENDABLE CSSStringBuilderState final : CSSStringBuilderFacade {
    CSSStringBuilderState(StringBuilder* externalBuilder = nullptr, String inputText = { }, MQ::MediaQueryList* mqList = nullptr, CQ::ContainerQuery* cqList = nullptr, uint8_t mode = 0, std::span<const CSSParserToken> tokens = { })
        : tokens(tokens), builder(externalBuilder ? *externalBuilder : ownedBuilder), inputText(WTF::move(inputText)), mqList(mqList), cqList(cqList), mode(mode) { }
    const std::span<const CSSParserToken> tokens;
    StringBuilder ownedBuilder;
    StringBuilder& builder;
    Vector<MQ::CompiledQueryOp> pendingCompiledOps;
    String inputText;
    MQ::MediaQueryList* mqList { nullptr };
    CQ::ContainerQuery* cqList { nullptr };
    uint8_t mode { 0 };
    WTF_FORBID_HEAP_ALLOCATION;
};

namespace Style {

struct SWIFT_NONSENDABLE ElementRuleCollectorFacade : CSSSelectorSwiftFacade {
    const Element* targetElement(bool implicitScopeRoot = false);
    bool acquireRuleSetForVisit(ElementCursor scopeCursor, uint8_t kind, uint8_t sub, uint8_t bucketMode, uint64_t& outSlotAndMeta);
    uint64_t evalOrCheck(uint8_t op, const Element* scopeRoot, uint32_t arg0, uint32_t arg1, uint64_t arg2);
    uint64_t disabledWord(uint32_t wordIndex) const;
    uint64_t checkRuleFast(uint32_t styleRuleToken, uint32_t baseSelIdx, int8_t scopeOrdinal);
    void commitStep(uint8_t op, uint32_t ruleSetSlot, uint32_t arg0, uint32_t arg1, int32_t arg2);
    uint64_t collectorMatchOp(ElementCursor, ElementCursor, const CSSSelectorListStorage*, uint32_t arg, uint8_t op, const AtomString&);
    int8_t runHasArgumentFast(ElementCursor element, ElementCursor scopeRoot, const CSSSelectorListStorage& sublist, uint32_t subStart, uint32_t subEnd, uint64_t packedFlags);
protected: ElementRuleCollectorFacade() = default;
};

void styleInvalidationElementMutate(Element&, uint8_t op, uint32_t count);
Element* styleInvalidationSlotElementAt(const Element&, uint32_t index);
int8_t styleInvalidationTryJITOrHas(ElementCursor element, ElementCursor scopeRoot, const CSSSelectorListStorage& storage, uint32_t startIndex, uint32_t endIndex, uint8_t mode);

struct SWIFT_NONSENDABLE QueryEvaluationFacade : CSSSelectorSwiftFacade {
    double metricAt(uint8_t index);
    WTF::String stringAt(uint8_t index);
    uint64_t extraFlags(uint8_t mode = 0);
    uint8_t lookupCustomPropertyOrSubquery(uint8_t op, const AtomString& name, const AtomString& expr);
    uint8_t lookupCustomPropertyBytes(uint8_t op, [[clang::noescape]] CSSSelectorUInt8Span nameBytes, [[clang::noescape]] CSSSelectorUInt8Span exprBytes);
protected: QueryEvaluationFacade() = default;
};

} // namespace Style

template<typename Facade> constexpr bool isCSSSelectorSwiftFacade = std::is_empty_v<Facade> && !std::is_polymorphic_v<Facade> && !std::is_default_constructible_v<Facade> && !std::is_copy_constructible_v<Facade> && !std::is_copy_assignable_v<Facade> && !std::is_move_assignable_v<Facade> && std::is_move_constructible_v<Facade> && !std::is_trivially_destructible_v<Facade>;

} // namespace WebCore
