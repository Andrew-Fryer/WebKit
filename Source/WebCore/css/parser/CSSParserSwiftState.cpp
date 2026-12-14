/*
 * Copyright 2014-2017 The Chromium Authors. All rights reserved.
 * Copyright (C) 2016-2026 Apple Inc. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name of Google Inc. nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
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

#include "config.h"
#include "CSSParserSwiftParse.h"

#include "CSSParserIdioms.h"
#include "CSSSelectorInlines.h"
#include "CSSSelectorParser.h"
#include "CSSSubstitutionParser.h"
#include "CSSTokenizer.h"
#include "CommonAtomStrings.h"
#include "HTMLNames.h"
#include "SelectorPseudoTypeMap.h"
#include "UserAgentParts.h"
#include "WebCore-Swift.h"
#include <wtf/text/MakeString.h>
#include <wtf/text/StringBuilder.h>
#include <wtf/text/StringToIntegerConversion.h>

namespace WebCore {

static_assert(std::is_empty_v<CSSParserSwiftState>);
static_assert(!std::is_polymorphic_v<CSSParserSwiftState>);
static_assert(!std::is_default_constructible_v<CSSParserSwiftState>);
static_assert(!std::is_copy_constructible_v<CSSParserSwiftState>);
static_assert(!std::is_copy_assignable_v<CSSParserSwiftState>);
static_assert(!std::is_move_assignable_v<CSSParserSwiftState>);
static_assert(std::is_move_constructible_v<CSSParserSwiftState>);
static_assert(!std::is_trivially_destructible_v<CSSParserSwiftState>);
// cssParseWithSwift compares a request with each enumerator's value.
static_assert(std::to_underlying(CSSParserSwiftRequest::SyntaxType) == 15);

CSSParserSwiftState::CSSParserSwiftState(CSSParserSwiftState&&)
{
    RELEASE_ASSERT_NOT_REACHED();
}

CSSParserSwiftState::~CSSParserSwiftState() = default;

static CSSParserSwiftParse& parse(CSSParserSwiftState& state)
{
    return static_cast<CSSParserSwiftStateData&>(state).parse;
}

void CSSParserSwiftParse::runOnTokens(std::span<const CSSParserToken> tokens, CSSParserSwiftRequest request)
{
    // Token indices cross as uint32_t.
    RELEASE_ASSERT(tokens.size() < std::numeric_limits<uint32_t>::max());
    CSSParserSwiftStateData state { tokens, *this };
    cssParseWithSwift(state, std::to_underlying(request));
}

uint32_t CSSParserSwiftState::requestInputs()
{
    auto& inputs = parse(*this).inputs;
    uint32_t nestedContext = inputs.nestedContext ? 1 + std::to_underlying(*inputs.nestedContext) : 0;
    return std::to_underlying(inputs.allowedRules) | std::to_underlying(inputs.ruleType) << 8 | nestedContext << 16 | static_cast<uint32_t>(inputs.mode) << 24;
}

void CSSParserSwiftState::setResult(uint32_t value)
{
    parse(*this).result = value;
}

uint32_t CSSParserSwiftState::substitutionFlags()
{
    return cssParserSubstitutionFlags(parse(*this).context());
}

uint32_t CSSParserSwiftState::syntaxTextLength()
{
    return parse(*this).syntaxText.length();
}

uint16_t CSSParserSwiftState::syntaxTextCharacter(uint32_t offset)
{
    auto text = parse(*this).syntaxText;
    return offset < text.length() ? text[offset] : 0;
}

void CSSParserSwiftState::setSyntaxTextToTokens(uint32_t start, uint32_t end)
{
    auto& tokens = static_cast<CSSParserSwiftStateData&>(*this).tokens;
    RELEASE_ASSERT(start <= end && end <= tokens.size());
    auto& parse = WebCore::parse(*this);
    parse.serializedSyntax = CSSParserTokenRange { tokens.subspan(start, end - start) }.serialize();
    parse.syntaxText = parse.serializedSyntax;
}

AtomString CSSParserSwiftState::syntaxIdent(uint32_t start, uint32_t end)
{
    auto text = parse(*this).syntaxText;
    RELEASE_ASSERT(start <= end && end <= text.length());
    auto tokenizer = CSSTokenizer::tryCreate(text.substring(start, end - start));
    if (!tokenizer)
        return nullAtom();

    auto range = tokenizer->tokenRange();
    range.consumeWhitespace();
    if (range.peek().type() != IdentToken || !isValidCustomIdentifier(range.peek().id()))
        return nullAtom();

    auto value = range.consumeIncludingWhitespace().value();
    return range.atEnd() ? value.toAtomString() : nullAtom();
}

void CSSParserSwiftState::setSyntax(const CSSCustomPropertySyntax& syntax)
{
    // Swift can make an imported enum of any raw value.
    for (auto& component : syntax.definition)
        RELEASE_ASSERT(component.type <= CSSCustomPropertySyntax::Type::Unknown && component.multiplier <= CSSCustomPropertySyntax::Multiplier::CommaList);
    parse(*this).syntax = syntax;
}

std::optional<CSSSelector::PseudoElement> CSSSelector::parsePseudoElementName(StringView name, const CSSSelectorParserContext& context)
{
    if (name.isEmpty())
        return std::nullopt;

    auto type = findPseudoElementName(name);
    if (!type) {
        ASSERT_WITH_MESSAGE(!isUASheetBehavior(context.mode), "Unknown pseudo-element %s in user-agent stylesheet", makeUTF8CString(name.toString()));
        if (name.startsWithIgnoringASCIICase("-webkit-"_s))
            return PseudoElement::WebKitUnknown;
        return type;
    }

    if (!CSSSelector::isPseudoElementEnabled(*type, name, context))
        return std::nullopt;

    return *type;
}

// <an+b> token sequences have special serialization rules: https://www.w3.org/TR/css-syntax-3/#serializing-anb
static AtomString serializeANPlusB(const std::pair<int, int>& ab)
{
    if (!ab.first)
        return AtomString::number(ab.second);

    StringBuilder builder;

    if (ab.first == -1)
        builder.append('-');
    else if (ab.first != 1)
        builder.append(ab.first);
    builder.append('n');

    if (ab.second) {
        if (ab.second > 0)
            builder.append('+');
        builder.append(ab.second);
    }

    return builder.toAtomString();
}

static_assert(CSSParserSwiftNoPseudoElement > std::to_underlying(CSSSelector::PseudoElement::WebKitUnknown)); // the last

static CSSParserSwiftStateData& selectorParserData(CSSParserSwiftState& state) { return static_cast<CSSParserSwiftStateData&>(state); }
static CSSParserSwiftParse& selectorParserParse(CSSParserSwiftState& state) { return selectorParserData(state).parse; }

// The token at `index`, which must be one of the parse's.
static const CSSParserToken& selectorParserToken(CSSParserSwiftState& state, size_t index)
{
    auto tokens = selectorParserData(state).tokens;
    RELEASE_ASSERT(index < tokens.size());
    return tokens[index];
}

int64_t CSSParserSwiftState::parseIntegerInValue(size_t index, uint32_t offset)
{
    auto text = valueText(selectorParserToken(*this, index));
    RELEASE_ASSERT(offset <= text.length());
    auto parsed = parseInteger<int>(text.substring(offset));
    return parsed ? *parsed : std::numeric_limits<int64_t>::min();
}

bool CSSParserSwiftState::isHashTokenId(size_t index)
{
    return type(index) == HashToken && selectorParserToken(*this, index).getHashTokenType() == HashTokenId;
}

uint8_t CSSParserSwiftState::numericSign(size_t index)
{
    return type(index) == NumberToken ? selectorParserToken(*this, index).numericSign() : NoSign;
}

uint32_t CSSParserSwiftState::selectorContextFlags()
{
    auto& parse = selectorParserParse(*this);
    auto& context = parse.selectorContext;
    auto& styleSheet = parse.inputs.styleSheet;
    return std::to_underlying(context.mode) | (context.cssClassPrefixSelectorEnabled ? CSSParserSwiftSelectorContextClassPrefixSelectorEnabled : 0)
        | (!styleSheet || styleSheet->defaultNamespace() == starAtom() ? CSSParserSwiftSelectorContextDefaultNamespaceIsStar : 0);
}

uint16_t CSSParserSwiftState::pseudoClass(size_t index)
{
    auto found = findPseudoClassAndCompatibilityElementName(selectorParserToken(*this, index).value());
    if (found.pseudoClass)
        return CSSSelector::isPseudoClassEnabled(*found.pseudoClass, selectorParserParse(*this).selectorContext) ? CSSParserSwiftPseudoIsClass << 8 | std::to_underlying(*found.pseudoClass) : 0;
    if (found.compatibilityPseudoElement) {
        ASSERT(CSSSelector::isPseudoElementEnabled(*found.compatibilityPseudoElement, selectorParserToken(*this, index).value(), selectorParserParse(*this).selectorContext));
        return CSSParserSwiftPseudoIsCompatibilityElement << 8 | std::to_underlying(*found.compatibilityPseudoElement);
    }
    return 0;
}

uint16_t CSSParserSwiftState::pseudoElement(size_t index)
{
    auto found = CSSSelector::parsePseudoElementName(selectorParserToken(*this, index).value(), selectorParserParse(*this).selectorContext);
    return found ? 1 + std::to_underlying(*found) : 0;
}

// CSSSelectorParser's namespace resolution, with its style sheet and m_ignoreDefaultNamespace as the parse had them.
struct SelectorNamespaceResolver {
    const RefPtr<StyleSheetContents> m_styleSheet;
    bool m_ignoreDefaultNamespace { false };

    const AtomString& defaultNamespace() const
    {
        if (!m_styleSheet || m_ignoreDefaultNamespace)
            return starAtom();
        return m_styleSheet->defaultNamespace();
    }

    const AtomString& determineNamespace(const AtomString& prefix)
    {
        if (prefix.isNull())
            return defaultNamespace();
        if (prefix.isEmpty())
            return emptyAtom(); // No namespace. If an element/attribute has a namespace, we won't match it.
        if (prefix == starAtom())
            return starAtom(); // We'll match any namespace.
        if (!m_styleSheet)
            return nullAtom(); // Cannot resolve prefix to namespace without a stylesheet, syntax error.
        return m_styleSheet->namespaceURIFromPrefix(prefix);
    }
};

static SelectorNamespaceResolver namespaceResolver(CSSParserSwiftState& state, bool ignoreDefaultNamespace, bool withStyleSheet)
{
    return { withStyleSheet ? selectorParserParse(state).inputs.styleSheet : nullptr, ignoreDefaultNamespace };
}

static AtomString namespacePrefix(CSSParserSwiftState& state, CSSParserSwiftNamespace kind, uint32_t prefixToken)
{
    switch (kind) {
    case CSSParserSwiftNamespace::Default: return nullAtom();
    case CSSParserSwiftNamespace::NoNamespace: return emptyAtom();
    case CSSParserSwiftNamespace::Any: return starAtom();
    case CSSParserSwiftNamespace::Prefix: return selectorParserToken(state, prefixToken).value().toAtomString();
    }
    RELEASE_ASSERT_NOT_REACHED();
}

static CSSParserSwiftNamespace checkedNamespaceKind(uint8_t kind)
{
    RELEASE_ASSERT(kind <= std::to_underlying(CSSParserSwiftNamespace::Prefix));
    return static_cast<CSSParserSwiftNamespace>(kind);
}

uint8_t CSSParserSwiftState::namespaceStatus(uint8_t kind, uint32_t prefixToken, bool ignoreDefaultNamespace, bool withStyleSheet)
{
    auto prefix = namespacePrefix(*this, checkedNamespaceKind(kind), prefixToken);
    auto resolver = namespaceResolver(*this, ignoreDefaultNamespace, withStyleSheet);
    auto& namespaceURI = resolver.determineNamespace(prefix);
    auto& defaultURI = resolver.defaultNamespace();
    return (namespaceURI.isNull() ? 0 : CSSParserSwiftNamespaceResolves)
        | (namespaceURI == defaultURI ? CSSParserSwiftNamespaceIsDefault : 0)
        | (namespaceURI == starAtom() ? CSSParserSwiftNamespaceIsStar : 0)
        | (defaultURI == starAtom() ? CSSParserSwiftNamespaceDefaultIsStar : 0);
}

bool CSSParserSwiftState::isClassSelectorEquivalent(size_t nameToken, size_t valueToken)
{
    if (selectorParserToken(*this, nameToken).value() != HTMLNames::classAttr->localName())
        return false;
    auto value = selectorParserToken(*this, valueToken).value();
    return !value.isEmpty() && value.find(isASCIIWhitespace<char16_t>) == notFound;
}

void CSSParserSwiftState::setResultAtom(uint8_t slot, uint32_t token, CSSParserSwiftAtom kind)
{
    RELEASE_ASSERT(slot < 2);
    selectorParserParse(*this).resultAtoms[slot] = selectorAtom(kind, token, token, 0, 0);
}

AtomString CSSParserSwiftState::selectorAtom(CSSParserSwiftAtom kind, uint32_t token, uint32_t end, int32_t a, int32_t b)
{
    switch (kind) {
    case CSSParserSwiftAtom::None: return nullAtom();
    case CSSParserSwiftAtom::Value: return selectorParserToken(*this, token).value().toAtomString();
    case CSSParserSwiftAtom::ASCIILowercase: return selectorParserToken(*this, token).value().convertToASCIILowercaseAtom();
    case CSSParserSwiftAtom::Star: return starAtom();
    case CSSParserSwiftAtom::Empty: return emptyAtom();
    case CSSParserSwiftAtom::UserAgentPartLegacyAlias: return CSSSelector::nameForUserAgentPartLegacyAlias(selectorParserToken(*this, token).value());
    case CSSParserSwiftAtom::UserAgentPartCue: return UserAgentParts::cue();
    case CSSParserSwiftAtom::UniversalPseudoElementName: return universalPseudoElementNameAtom();
    case CSSParserSwiftAtom::SerializedRange: {
        // We store the complete range content for serialization.
        RELEASE_ASSERT(token <= end && end <= selectorParserData(*this).tokens.size());
        auto tokens = selectorParserData(*this).tokens.subspan(token, end - token);
        return AtomString { CSSParserTokenRange { tokens }.serialize() };
    }
    case CSSParserSwiftAtom::ANPlusB:
        return serializeANPlusB({ a, b });
    case CSSParserSwiftAtom::PickerSelectFunction: return AtomString { makeString("picker("_s, "select"_s, ')') };
    }
    RELEASE_ASSERT_NOT_REACHED();
}

// The type or attribute selector's QualifiedName, made from the parsed name and namespace prefix; nullQName() for no name.
QualifiedName CSSParserSwiftState::selectorQualifiedName(uint32_t nameToken, CSSParserSwiftAtom nameAtom, CSSParserSwiftNamespace namespaceKind, uint32_t prefixToken, bool ignoreDefaultNamespace, bool withStyleSheet, bool isAttribute)
{
    if (nameAtom == CSSParserSwiftAtom::None)
        return nullQName();
    RELEASE_ASSERT(nameAtom == CSSParserSwiftAtom::Value || nameAtom == CSSParserSwiftAtom::Star);
    auto name = selectorAtom(nameAtom, nameToken, nameToken, 0, 0);
    auto prefix = namespacePrefix(*this, checkedNamespaceKind(std::to_underlying(namespaceKind)), prefixToken);
    auto resolver = namespaceResolver(*this, ignoreDefaultNamespace, withStyleSheet);
    AtomString namespaceURI = resolver.determineNamespace(prefix);
    RELEASE_ASSERT(!namespaceURI.isNull()); // Swift fails the selector where it is null.
    if (isAttribute)
        return prefix.isNull() ? QualifiedName(nullAtom(), name, nullAtom()) : QualifiedName(prefix, name, namespaceURI);
    if (namespaceURI == resolver.defaultNamespace())
        prefix = nullAtom();
    return QualifiedName(prefix, name, namespaceURI);
}

void CSSParserSwiftState::setSelectorList(CSSSelectorListStorage& storage)
{
    // Every list the parser hands over has a complex selector.
    RELEASE_ASSERT(storage.recordCount());
    selectorParserParse(*this).selectorList = CSSSelectorList { Ref { storage } };
}

void CSSParserSwiftState::appendArenaSimpleSelector(CSSSelectorListStorage& storage, const CSSSelectorFields& fields, CSSParserSwiftAtom kind, uint32_t token, uint32_t end, int32_t a, int32_t b)
{
    storage.appendSimpleSelector(fields, kind == CSSParserSwiftAtom::None ? nullAtom() : AtomString { selectorAtom(kind, token, end, a, b) });
}

std::optional<CSSSelectorList> parseCSSSelectorList(CSSParserTokenRange range, const CSSSelectorParserContext& context, StyleSheetContents* styleSheet, CSSParserEnum::NestedContext nestedContext)
{
    CSSParserSwiftParse parse { context, { .styleSheet = styleSheet, .nestedContext = nestedContext } };
    parse.run(range, CSSParserSwiftRequest::SelectorList);
    return WTF::move(parse.selectorList);
}

std::optional<CSSSelectorList> CSSSelectorParser::parseSelectorList(const String& string, const CSSParserContext& context, StyleSheetContents* styleSheet, CSSParserEnum::NestedContext nestedContext)
{
    return parseCSSSelectorList(CSSTokenizer(string).tokenRange(), context, styleSheet, nestedContext);
}

std::optional<ParsedQualifiedName> consumeQualifiedName(CSSParserTokenRange& range)
{
    CSSParserSwiftParse parse { CSSSelectorParserContext { } };
    parse.run(range, CSSParserSwiftRequest::QualifiedName);
    // The tokens consumed in the low 31 bits, and whether there is a name in the top bit.
    auto consumed = parse.result & 0x7FFFFFFF;
    RELEASE_ASSERT(consumed <= range.size());
    range = range.span().subspan(consumed);
    if (!(parse.result & 0x80000000))
        return std::nullopt;
    return ParsedQualifiedName { parse.resultAtoms[1], parse.resultAtoms[0] };
}

std::optional<Style::PseudoElementIdentifier> CSSSelectorParser::parsePseudoElement(StringView input, const CSSSelectorParserContext& context)
{
    CSSParserSwiftParse parse { context };
    parse.run(CSSTokenizer { input }.tokenRange(), CSSParserSwiftRequest::PseudoElement);
    // 1 + the PseudoElementType in the low byte, 0 for none; bit 8 when result atom 0 is the name argument.
    if (!(parse.result & 0xFF))
        return std::nullopt;
    auto type = (parse.result & 0xFF) - 1;
    RELEASE_ASSERT(type <= std::to_underlying(PseudoElementType::HighestEnumValue));
    if (parse.result & 0x100)
        return Style::PseudoElementIdentifier { static_cast<PseudoElementType>(type), parse.resultAtoms[0] };
    return Style::PseudoElementIdentifier { static_cast<PseudoElementType>(type) };
}

} // namespace WebCore
