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

#include "config.h"

#include "Helpers/Test.h"
#include <WebCore/CSSCounterStyleDescriptors.h>
#include <WebCore/CSSCounterStyleRegistry.h>
#include <WebCore/CSSCounterStyleRule.h>
#include <WebCore/CSSGroupingRule.h>
#include <WebCore/CSSParser.h>
#include <WebCore/CSSParserContext.h>
#include <WebCore/CSSPropertyNames.h>
#include <WebCore/CSSRegisteredCounterStyle.h>
#include <WebCore/CSSRule.h>
#include <WebCore/CSSRuleList.h>
#include <WebCore/CSSSerializationContext.h>
#include <WebCore/CSSStyleDeclaration.h>
#include <WebCore/CSSStyleProperties.h>
#include <WebCore/CSSStyleRule.h>
#include <WebCore/CSSStyleSheet.h>
#include <WebCore/ExceptionOr.h>
#include <WebCore/MutableStyleProperties.h>
#include <WebCore/ProcessWarming.h>
#include <WebCore/StyleCounterStyle.h>
#include <WebCore/StyleProperties.h>
#include <WebCore/StyleRule.h>
#include <WebCore/StyleSheetContents.h>
#include <WebCore/WritingMode.h>
#include <array>
#include <cstdlib>
#include <limits>
#include <mutex>
#include <span>
#include <wtf/MonotonicTime.h>
#include <wtf/Vector.h>
#include <wtf/text/AtomString.h>
#include <wtf/text/MakeString.h>
#include <wtf/text/StringBuilder.h>
#include <wtf/text/StringView.h>
#include <wtf/text/WTFString.h>

// Benchmarks for the WebCore CSSOM layer:
// - ShorthandSerializer round-trips (box/border/radius, background/font, grid/flex/animation, mixed blocks)
// - StyleSheetContents / CSSStyleSheet rule churn (insertRule, deleteRule, addRule, nested rules, grouping rules)
// - Large stylesheet CSSOM wrapper materialization and cssText serialization across rule types + COW cloning
// - MutableStyleProperties / PropertySetCSSStyleProperties mutation churn and lookup hot paths
// - CSSCounterStyleRegistry / CSSRegisteredCounterStyle marker generation across all counter systems
//
// Each TEST calls production WebCore entry points, runs 1 pass by default checking the checksum of one pass's
// outputs, and with WEBKIT_RUN_BENCHMARKS=1 runs enough passes for >= 1 s and prints:
//   <Shape>: <ms> ms <n> MB/s checksum=<hex>
//
// Random generators make every draw in its own statement so inputs are independent of argument evaluation order.

namespace TestWebKitAPI {

using namespace WebCore;

namespace CSSOMBenchmark {

class Random {
public:
    explicit Random(uint64_t seed)
        : m_state(seed)
    {
    }

    unsigned below(unsigned bound)
    {
        m_state = m_state * 6364136223846793005ULL + 1442695040888963407ULL;
        return static_cast<unsigned>(m_state >> 33) % bound;
    }

    bool percent(unsigned chance) { return below(100) < chance; }

    template<typename T, size_t size>
    const T& pick(const T (&values)[size]) { return values[below(size)]; }

private:
    uint64_t m_state;
};

class Checksum {
public:
    void add(uint64_t value) { m_value = (m_value ^ value) * 0x100000001b3ULL; }

    void add(StringView string)
    {
        if (string.isNull()) {
            add(1ULL << 40);
            return;
        }
        add(string.length());
        for (auto character : string.codeUnits())
            add(character);
    }

    uint64_t value() const { return m_value; }

private:
    uint64_t m_value { 0xcbf29ce484222325ULL };
};

static bool runsBenchmarks()
{
    auto* value = getenv("WEBKIT_RUN_BENCHMARKS");
    return value && *value && StringView::fromLatin1(value) != "0"_s;
}

static void printResult(ASCIILiteral name, Seconds elapsed, double bytes, uint64_t checksum)
{
    SAFE_PRINTF("%s: %.1f ms %.1f MB/s checksum=%016llx\n", name, elapsed.milliseconds(), bytes / elapsed.microseconds(),
        static_cast<unsigned long long>(checksum));
}

static const CSSParserContext& setUp()
{
    ProcessWarming::initializeNames();
    return strictCSSParserContext();
}

static CSSParserContext userAgentContext()
{
    CSSParserContext context = setUp();
    context.mode = UASheetMode;
    return context;
}

// MARK: - Shorthand serialization shapes

struct ShorthandCase {
    String declaration;
    CSSPropertyID shorthand;
};

struct PreparedShorthandCase {
    Ref<MutableStyleProperties> properties;
    CSSPropertyID shorthand;
    size_t inputBytes;
};

static Vector<PreparedShorthandCase> prepareShorthandCases(const Vector<ShorthandCase>& cases, const CSSParserContext& context, size_t& totalBytes)
{
    Vector<PreparedShorthandCase> prepared;
    prepared.reserveInitialCapacity(cases.size());
    totalBytes = 0;
    for (auto& item : cases) {
        Ref properties = MutableStyleProperties::create();
        CSSParser::parseDeclarationList(properties, item.declaration, context);
        totalBytes += item.declaration.length();
        prepared.append({ WTF::move(properties), item.shorthand, item.declaration.length() });
    }
    return prepared;
}

static Vector<ShorthandCase> boxShorthandCases()
{
    static constexpr ASCIILiteral lengths[] = { "0px"_s, "4px"_s, "8px"_s, "12px"_s, "16px"_s, "1.5em"_s, "2rem"_s, "10%"_s, "auto"_s };
    static constexpr ASCIILiteral borderWidths[] = { "thin"_s, "medium"_s, "thick"_s, "1px"_s, "2px"_s, "3px"_s };
    static constexpr ASCIILiteral borderStyles[] = { "solid"_s, "dashed"_s, "dotted"_s, "double"_s, "groove"_s, "none"_s };
    static constexpr ASCIILiteral colors[] = { "rgb(10, 20, 30)"_s, "rgba(255, 0, 128, 0.5)"_s, "currentcolor"_s, "transparent"_s, "#336699"_s };
    static constexpr ASCIILiteral overflowValues[] = { "visible"_s, "hidden"_s, "clip"_s, "scroll"_s, "auto"_s };
    static constexpr ASCIILiteral alignValues[] = { "start"_s, "end"_s, "center"_s, "stretch"_s, "space-between"_s };

    Vector<ShorthandCase> cases;
    cases.reserveInitialCapacity(240);
    Random random(0x424f5853484f5254ULL);

    // 4-value box shorthands (1, 2, 3, and 4 distinct values to exercise collapsing).
    static constexpr std::array<std::pair<ASCIILiteral, CSSPropertyID>, 5> fourValueProps { {
        { "margin"_s, CSSPropertyID::Margin },
        { "padding"_s, CSSPropertyID::Padding },
        { "inset"_s, CSSPropertyID::Inset },
        { "scroll-margin"_s, CSSPropertyID::ScrollMargin },
        { "scroll-padding"_s, CSSPropertyID::ScrollPadding },
    } };
    for (auto& [propName, propID] : fourValueProps) {
        for (unsigned variant = 0; variant < 12; ++variant) {
            auto a = random.pick(lengths);
            auto b = random.pick(lengths);
            auto c = random.pick(lengths);
            auto d = random.pick(lengths);
            unsigned arity = (variant % 4) + 1;
            String decl;
            if (arity == 1)
                decl = makeString(propName, ": "_s, a);
            else if (arity == 2)
                decl = makeString(propName, ": "_s, a, ' ', b);
            else if (arity == 3)
                decl = makeString(propName, ": "_s, a, ' ', b, ' ', c);
            else
                decl = makeString(propName, ": "_s, a, ' ', b, ' ', c, ' ', d);
            cases.append({ WTF::move(decl), propID });
        }
    }

    // 2-value logical & pair shorthands.
    for (unsigned i = 0; i < 20; ++i) {
        auto a = random.pick(lengths);
        auto b = random.pick(lengths);
        auto ov1 = random.pick(overflowValues);
        auto ov2 = random.pick(overflowValues);
        auto al1 = random.pick(alignValues);
        auto al2 = random.pick(alignValues);
        cases.append({ makeString("margin-block: "_s, a, ' ', b), CSSPropertyID::MarginBlock });
        cases.append({ makeString("padding-inline: "_s, a, ' ', b), CSSPropertyID::PaddingInline });
        cases.append({ makeString("inset-block: "_s, a, ' ', b), CSSPropertyID::InsetBlock });
        cases.append({ makeString("gap: "_s, a, ' ', b), CSSPropertyID::Gap });
        cases.append({ makeString("overflow: "_s, ov1, ' ', ov2), CSSPropertyID::Overflow });
        cases.append({ makeString("place-content: "_s, al1, ' ', al2), CSSPropertyID::PlaceContent });
    }

    // Border (uniform, non-uniform side mismatch -> empty string, per-side, border-width/style/color).
    for (unsigned i = 0; i < 16; ++i) {
        auto w1 = random.pick(borderWidths);
        auto w2 = random.pick(borderWidths);
        auto s1 = random.pick(borderStyles);
        auto s2 = random.pick(borderStyles);
        auto c1 = random.pick(colors);
        auto c2 = random.pick(colors);
        cases.append({ makeString("border: "_s, w1, ' ', s1, ' ', c1), CSSPropertyID::Border });
        cases.append({ makeString("border: "_s, w1, ' ', s1, ' ', c1, "; border-left-width: "_s, w2), CSSPropertyID::Border });
        cases.append({ makeString("border-top: "_s, w1, ' ', s1, ' ', c1), CSSPropertyID::BorderTop });
        cases.append({ makeString("border-block: "_s, w1, ' ', s1, ' ', c1), CSSPropertyID::BorderBlock });
        cases.append({ makeString("border-width: "_s, w1, ' ', w2, ' ', w1, ' ', w2), CSSPropertyID::BorderWidth });
        cases.append({ makeString("border-style: "_s, s1, ' ', s2), CSSPropertyID::BorderStyle });
        cases.append({ makeString("border-color: "_s, c1, ' ', c2, ' ', c1), CSSPropertyID::BorderColor });
        cases.append({ makeString("outline: "_s, w1, ' ', s1, ' ', c1), CSSPropertyID::Outline });
    }

    // Border-radius (circular and elliptical), border-image, text-decoration, list-style, white-space, keywords, var().
    cases.append({ "border-radius: 4px"_s, CSSPropertyID::BorderRadius });
    cases.append({ "border-radius: 4px 8px"_s, CSSPropertyID::BorderRadius });
    cases.append({ "border-radius: 4px 8px 12px 16px"_s, CSSPropertyID::BorderRadius });
    cases.append({ "border-radius: 4px 8px / 12px 16px"_s, CSSPropertyID::BorderRadius });
    cases.append({ "border-radius: 10% 20% 30% 40% / 5px 10px 15px 20px"_s, CSSPropertyID::BorderRadius });
    cases.append({ "border-image: url(border.png) 27 / 35px / 10px round stretch"_s, CSSPropertyID::BorderImage });
    cases.append({ "border-image: linear-gradient(red, blue) 30 fill / 10px 20px repeat"_s, CSSPropertyID::BorderImage });
    cases.append({ "text-decoration: underline wavy red 2px"_s, CSSPropertyID::TextDecoration });
    cases.append({ "list-style: square inside none"_s, CSSPropertyID::ListStyle });
    cases.append({ "columns: 3 12em"_s, CSSPropertyID::Columns });
    cases.append({ "column-rule: 2px dashed #445566"_s, CSSPropertyID::ColumnRule });
    cases.append({ "white-space: pre-wrap"_s, CSSPropertyID::WhiteSpace });
    cases.append({ "transform-origin: 50% 25% 10px"_s, CSSPropertyID::TransformOrigin });
    cases.append({ "margin: inherit"_s, CSSPropertyID::Margin });
    cases.append({ "padding: initial"_s, CSSPropertyID::Padding });
    cases.append({ "border: unset"_s, CSSPropertyID::Border });
    cases.append({ "margin: var(--space)"_s, CSSPropertyID::Margin });
    cases.append({ "margin-top: 4px !important; margin-right: 4px; margin-bottom: 4px; margin-left: 4px"_s, CSSPropertyID::Margin });

    return cases;
}

static Vector<ShorthandCase> backgroundFontShorthandCases()
{
    Vector<ShorthandCase> cases;
    cases.reserveInitialCapacity(120);

    static constexpr ASCIILiteral bgDecls[] = {
        "background: #ffffff"_s,
        "background: none"_s,
        "background: url(a.png) no-repeat center / cover fixed padding-box content-box #112233"_s,
        "background: linear-gradient(45deg, red, blue) 10px 20px / 50% 50% repeat-x scroll"_s,
        "background: url(top.png) left top / 20px 20px no-repeat, url(mid.png) center / contain repeat-y, radial-gradient(circle, #fff, #000) border-box #222"_s,
        "background: url(1.png) 0 0, url(2.png) 100% 100% / 32px auto no-repeat local, url(3.png) center / cover fixed content-box rgba(0, 0, 0, 0.25)"_s,
        "background: repeating-linear-gradient(90deg, #eee 0 10px, #ddd 10px 20px) padding-box"_s,
        "background: transparent url(sprite.png) -16px -32px no-repeat"_s,
        "background: inherit"_s,
        "background: var(--bg)"_s,
    };
    for (unsigned rep = 0; rep < 4; ++rep) {
        for (auto decl : bgDecls)
            cases.append({ decl, CSSPropertyID::Background });
    }

    static constexpr ASCIILiteral bgPosDecls[] = {
        "background-position: 0% 0%"_s,
        "background-position: center"_s,
        "background-position: right 10px bottom 20px"_s,
        "background-position: 10px 20px, 50% 50%, right top"_s,
    };
    for (unsigned rep = 0; rep < 4; ++rep) {
        for (auto decl : bgPosDecls)
            cases.append({ decl, CSSPropertyID::BackgroundPosition });
    }

    static constexpr ASCIILiteral maskDecls[] = {
        "mask: url(mask.svg) center / contain no-repeat alpha"_s,
        "mask: linear-gradient(black, transparent) 0 0 / 100% 50% repeat-x, url(m2.png) center / cover no-repeat"_s,
        "mask-position: 10px 20px, center"_s,
    };
    for (unsigned rep = 0; rep < 4; ++rep) {
        cases.append({ maskDecls[0], CSSPropertyID::Mask });
        cases.append({ maskDecls[1], CSSPropertyID::Mask });
        cases.append({ maskDecls[2], CSSPropertyID::MaskPosition });
    }

    static constexpr ASCIILiteral fontDecls[] = {
        "font: 16px sans-serif"_s,
        "font: italic bold 14px/1.5 \"Helvetica Neue\", Arial, sans-serif"_s,
        "font: small-caps 600 condensed 1.25rem/2 Georgia, serif"_s,
        "font: oblique 12deg 300 expanded 12pt/18pt monospace"_s,
        "font: normal normal 400 normal 13px/normal system-ui"_s,
        "font: caption"_s,
        "font: menu"_s,
        "font: inherit"_s,
        "font: var(--body-font)"_s,
    };
    for (unsigned rep = 0; rep < 4; ++rep) {
        for (auto decl : fontDecls)
            cases.append({ decl, CSSPropertyID::Font });
    }

    cases.append({ "font-variant: small-caps oldstyle-nums slashed-zero"_s, CSSPropertyID::FontVariant });
    cases.append({ "font-variant: none"_s, CSSPropertyID::FontVariant });
    cases.append({ "font-synthesis: none"_s, CSSPropertyID::FontSynthesis });
    cases.append({ "font-synthesis: weight style"_s, CSSPropertyID::FontSynthesis });

    return cases;
}

static Vector<ShorthandCase> gridFlexAnimationShorthandCases()
{
    Vector<ShorthandCase> cases;
    cases.reserveInitialCapacity(120);

    static constexpr ASCIILiteral gridDecls[] = {
        "grid: none"_s,
        "grid: auto-flow / 1fr 2fr 1fr"_s,
        "grid: auto-flow dense 100px / repeat(3, minmax(80px, 1fr))"_s,
        "grid: \"header header\" 60px \"nav main\" 1fr \"footer footer\" auto / 200px 1fr"_s,
        "grid: [row1-start] \"a b\" 1fr [row1-end] / [col1] 100px [col2] auto"_s,
        "grid: 100px 1fr / auto-flow 50px"_s,
    };
    for (unsigned rep = 0; rep < 4; ++rep) {
        for (auto decl : gridDecls)
            cases.append({ decl, CSSPropertyID::Grid });
    }

    static constexpr ASCIILiteral gridTemplateDecls[] = {
        "grid-template: none"_s,
        "grid-template: 100px 1fr / 200px 1fr 200px"_s,
        "grid-template: \"a a\" 40px \"b c\" 1fr / 1fr 2fr"_s,
    };
    for (unsigned rep = 0; rep < 4; ++rep) {
        for (auto decl : gridTemplateDecls)
            cases.append({ decl, CSSPropertyID::GridTemplate });
    }

    cases.append({ "grid-area: 1 / 2 / 3 / 4"_s, CSSPropertyID::GridArea });
    cases.append({ "grid-area: header"_s, CSSPropertyID::GridArea });
    cases.append({ "grid-area: 2 / span 2"_s, CSSPropertyID::GridArea });
    cases.append({ "grid-column: 1 / -1"_s, CSSPropertyID::GridColumn });
    cases.append({ "grid-column: span 3 / 5"_s, CSSPropertyID::GridColumn });
    cases.append({ "grid-row: 2 / span 4"_s, CSSPropertyID::GridRow });

    static constexpr ASCIILiteral flexDecls[] = {
        "flex: 1"_s,
        "flex: auto"_s,
        "flex: none"_s,
        "flex: 0 1 auto"_s,
        "flex: 2 0 120px"_s,
        "flex: 1 1 50%"_s,
    };
    for (unsigned rep = 0; rep < 4; ++rep) {
        for (auto decl : flexDecls)
            cases.append({ decl, CSSPropertyID::Flex });
    }
    cases.append({ "flex-flow: row wrap"_s, CSSPropertyID::FlexFlow });
    cases.append({ "flex-flow: column-reverse nowrap"_s, CSSPropertyID::FlexFlow });

    static constexpr ASCIILiteral animDecls[] = {
        "animation: fade 300ms ease-in 0s 1 normal none running"_s,
        "animation: slide 1.2s cubic-bezier(0.4, 0, 0.2, 1) 100ms infinite alternate both paused"_s,
        "animation: a 1s linear, b 2s ease-out 0.5s 3 reverse forwards, c 400ms steps(4, end)"_s,
        "animation: none"_s,
    };
    for (unsigned rep = 0; rep < 4; ++rep) {
        for (auto decl : animDecls)
            cases.append({ decl, CSSPropertyID::Animation });
    }

    static constexpr ASCIILiteral transDecls[] = {
        "transition: opacity 200ms ease-out"_s,
        "transition: transform 0.3s cubic-bezier(0.2, 0.8, 0.2, 1) 50ms, opacity 150ms linear, background-color 250ms ease-in-out"_s,
        "transition: all 0.2s ease 0s"_s,
        "transition: none"_s,
    };
    for (unsigned rep = 0; rep < 4; ++rep) {
        for (auto decl : transDecls)
            cases.append({ decl, CSSPropertyID::Transition });
    }

    cases.append({ "container: sidebar / inline-size"_s, CSSPropertyID::Container });
    cases.append({ "page-break-before: always"_s, CSSPropertyID::PageBreakBefore });
    cases.append({ "page-break-inside: avoid"_s, CSSPropertyID::PageBreakInside });

    return cases;
}

static void runShorthandShape(ASCIILiteral name, const Vector<ShorthandCase>& cases, uint64_t expectedChecksum, unsigned passes)
{
    auto& context = setUp();
    size_t totalBytes = 0;
    auto prepared = prepareShorthandCases(cases, context, totalBytes);
    ASSERT_GT(totalBytes, 0u);

    Checksum checksum;
    size_t nonEmpty = 0;
    for (auto& item : prepared) {
        auto serialized = item.properties->getPropertyValue(item.shorthand);
        checksum.add(nameLiteral(item.shorthand));
        checksum.add(serialized);
        if (!serialized.isEmpty())
            ++nonEmpty;
    }
    EXPECT_GT(nonEmpty, 0u);
    auto digest = checksum.value();
    if (expectedChecksum)
        EXPECT_EQ(expectedChecksum, digest) << "checksum=" << std::hex << digest;
    if (!runsBenchmarks())
        return;

    size_t totalChars = 0;
    auto start = MonotonicTime::now();
    for (unsigned pass = 0; pass < passes; ++pass) {
        for (auto& item : prepared)
            totalChars += item.properties->getPropertyValue(item.shorthand).length();
    }
    auto elapsed = MonotonicTime::now() - start;
    EXPECT_GT(totalChars, 0u);
    printResult(name, elapsed, static_cast<double>(totalBytes) * passes, digest);
}

static Vector<String> mixedDeclarationBlocks()
{
    static constexpr ASCIILiteral blocks[] = {
        "display: flex; flex: 1 0 auto; flex-flow: row wrap; gap: 8px 16px; margin: 4px 8px 12px; padding: 10px 20px; border: 1px solid #cbd5e1; border-radius: 6px; background: linear-gradient(180deg, #fff, #f8fafc) padding-box #fff; font: 500 14px/1.4 system-ui, sans-serif; color: #0f172a; transition: background-color 150ms ease, border-color 150ms ease;"_s,
        "display: grid; grid: \"hdr hdr\" 56px \"nav main\" 1fr / 240px 1fr; place-items: center stretch; inset: 0px; overflow: hidden auto; outline: 2px solid rgba(59, 130, 246, 0.5); text-decoration: underline solid #2563eb; animation: fade 250ms ease-out forwards; --card-bg: #ffffff; --card-pad: 16px;"_s,
        "margin-top: 8px; margin-right: 16px; margin-bottom: 8px; margin-left: 16px; padding-block: 12px 12px; padding-inline: 16px 24px; border-top: 2px dashed red; border-right: 2px dashed red; border-bottom: 2px dashed red; border-left: 2px dashed red; border-radius: 8px 8px 4px 4px / 6px 6px 2px 2px; background: url(bg.png) center / cover no-repeat, #1e293b; font: italic 700 18px/1.3 Georgia, serif !important;"_s,
        "position: relative; inset-block: 4px 8px; inset-inline: 12px; scroll-margin: 16px; scroll-padding: 8px 12px; columns: 2 18rem; column-rule: 1px dotted #94a3b8; list-style: disc outside none; white-space: pre-wrap; transform-origin: 25% 75%; transition: transform 0.2s ease, opacity 0.2s linear; --accent: hsl(210 90% 50%);"_s,
    };
    Vector<String> result;
    result.reserveInitialCapacity(80);
    for (unsigned i = 0; i < 20; ++i) {
        for (auto block : blocks)
            result.append(block);
    }
    return result;
}

static void runShorthandSerializeMixed(ASCIILiteral name, uint64_t expectedChecksum, unsigned passes)
{
    auto& context = setUp();
    auto blocks = mixedDeclarationBlocks();
    Vector<Ref<MutableStyleProperties>> sets;
    sets.reserveInitialCapacity(blocks.size());
    size_t totalBytes = 0;
    for (auto& block : blocks) {
        Ref props = MutableStyleProperties::create();
        CSSParser::parseDeclarationList(props, block, context);
        totalBytes += block.length();
        sets.append(WTF::move(props));
    }
    ASSERT_GT(totalBytes, 0u);

    // One pass: serialize via CSSStyleDeclaration::cssText(), then round-trip parse and re-serialize.
    Checksum checksum;
    size_t roundTripBytes = 0;
    for (auto& props : sets) {
        CSSStyleDeclaration& decl = props->ensureCSSStyleProperties();
        auto text1 = decl.cssText();
        checksum.add(text1);
        Ref reparsed = MutableStyleProperties::create();
        CSSParser::parseDeclarationList(reparsed, text1, context);
        auto text2 = reparsed->ensureCSSStyleProperties().cssText();
        checksum.add(text2);
        EXPECT_FALSE(text2.isEmpty());
        roundTripBytes += text1.length();
    }
    EXPECT_GT(roundTripBytes, 0u);
    auto digest = checksum.value();
    if (expectedChecksum)
        EXPECT_EQ(expectedChecksum, digest) << "checksum=" << std::hex << digest;
    if (!runsBenchmarks())
        return;

    size_t totalChars = 0;
    auto start = MonotonicTime::now();
    for (unsigned pass = 0; pass < passes; ++pass) {
        for (auto& props : sets) {
            CSSStyleDeclaration& decl = props->ensureCSSStyleProperties();
            totalChars += decl.cssText().length();
        }
    }
    auto elapsed = MonotonicTime::now() - start;
    EXPECT_GT(totalChars, 0u);
    printResult(name, elapsed, static_cast<double>(totalBytes) * passes, digest);
}

// MARK: - StyleSheetContents / CSSStyleSheet shapes

static Vector<String> churnRulePool()
{
    static constexpr ASCIILiteral selectors[] = {
        ".card"_s, ".card > .header"_s, "#app .list li:nth-child(2n+1)"_s, "a[href^=\"https\"]:hover"_s,
        "section:has(> h2) .body"_s, ".grid-item:not(.hidden)"_s, "button:focus-visible"_s, ".nav .item::after"_s,
    };
    static constexpr ASCIILiteral bodies[] = {
        "margin: 8px 16px; padding: 12px; color: #111;"_s,
        "display: flex; flex: 1 0 auto; gap: 12px; background: #fff;"_s,
        "border: 1px solid #ddd; border-radius: 4px; transition: opacity 200ms ease;"_s,
        "font: 600 14px/1.5 sans-serif; text-decoration: none; --item-depth: 2;"_s,
    };

    Vector<String> pool;
    pool.reserveInitialCapacity(200);
    Random random(0x52554c4543485552ULL);
    for (unsigned i = 0; i < 160; ++i) {
        auto sel = random.pick(selectors);
        auto body = random.pick(bodies);
        pool.append(makeString(sel, '-', i, " { "_s, body, " }"_s));
    }
    // Grouping rules & nested rules.
    pool.append("@media (min-width: 768px) { .resp { display: grid; gap: 16px; } }"_s);
    pool.append("@supports (display: grid) { .sup { grid-template: auto / 1fr 1fr; } }"_s);
    pool.append("@layer components { .btn { padding: 6px 12px; border-radius: 4px; } }"_s);
    pool.append("@keyframes pulse { from { opacity: 1; } 50% { opacity: 0.4; } to { opacity: 1; } }"_s);
    // Error paths (invalid syntax, out-of-order @import/@namespace).
    pool.append("??? invalid rule {"_s);
    pool.append("@import url(\"late.css\");"_s);
    pool.append("@namespace svg url(\"http://www.w3.org/2000/svg\");"_s);
    return pool;
}

static size_t runOneSheetChurnPass(const Vector<String>& pool, const CSSParserContext& context, Checksum* checksum)
{
    Ref contents = StyleSheetContents::create(context);
    Ref sheet = CSSStyleSheet::create(WTF::move(contents), nullptr, true);
    size_t ops = 0;

    // Insert rules at end, beginning, and middle.
    for (unsigned i = 0; i < pool.size(); ++i) {
        unsigned count = sheet->cssRules()->length();
        unsigned index = (i % 5 == 0) ? 0 : (i % 5 == 1 ? count / 2 : count);
        auto result = sheet->insertRule(pool[i], index);
        if (checksum)
            checksum->add(result.hasException() ? 0 : result.returnValue() + 1);
        ++ops;
    }

    // Out-of-bounds insertRule error path.
    auto oob = sheet->insertRule(".oob { color: red; }"_s, sheet->cssRules()->length() + 5);
    if (checksum)
        checksum->add(oob.hasException() ? 1 : 2);

    // Mutate selectors and nested rules on materialized CSSOM wrappers.
    RefPtr rules = sheet->cssRules();
    unsigned ruleCount = rules->length();
    for (unsigned i = 0; i < ruleCount; i += 4) {
        RefPtr rule = rules->item(i);
        if (!rule)
            continue;
        if (auto* styleRule = dynamicDowncast<CSSStyleRule>(*rule)) {
            auto oldSel = styleRule->selectorText();
            styleRule->setSelectorText(makeString(oldSel, ".active"_s));
            auto nested = styleRule->insertRule("&:hover { opacity: 0.9; }"_s, 0);
            if (!nested.hasException())
                styleRule->deleteRule(0);
            if (checksum)
                checksum->add(rule->cssText());
            ++ops;
        } else if (auto* groupRule = dynamicDowncast<CSSGroupingRule>(*rule)) {
            auto added = groupRule->insertRule(".in-group { margin: 4px; }"_s, 0);
            if (checksum)
                checksum->add(rule->cssText());
            if (!added.hasException())
                groupRule->deleteRule(0);
            ++ops;
        }
    }

    // addRule legacy entry point.
    auto added = sheet->addRule(".added-legacy"_s, "color: blue; padding: 4px"_s, std::nullopt);
    if (checksum)
        checksum->add(added.hasException() ? 0 : 1);

    // Delete rules from front, middle, and back until empty.
    while (unsigned remaining = sheet->cssRules()->length()) {
        unsigned removeIndex = (remaining % 3 == 0) ? 0 : (remaining % 3 == 1 ? remaining / 2 : remaining - 1);
        auto del = sheet->deleteRule(removeIndex);
        if (checksum)
            checksum->add(del.hasException() ? 0 : 1);
        ++ops;
    }
    return ops;
}

static void runStyleSheetRuleChurn(ASCIILiteral name, uint64_t expectedChecksum, unsigned passes)
{
    auto& context = setUp();
    auto pool = churnRulePool();
    size_t totalBytes = 0;
    for (auto& rule : pool)
        totalBytes += rule.length();
    ASSERT_GT(totalBytes, 0u);

    Checksum checksum;
    size_t ops = runOneSheetChurnPass(pool, context, &checksum);
    EXPECT_GT(ops, 0u);
    auto digest = checksum.value();
    if (expectedChecksum)
        EXPECT_EQ(expectedChecksum, digest) << "checksum=" << std::hex << digest;
    if (!runsBenchmarks())
        return;

    size_t totalOps = 0;
    auto start = MonotonicTime::now();
    for (unsigned pass = 0; pass < passes; ++pass)
        totalOps += runOneSheetChurnPass(pool, context, nullptr);
    auto elapsed = MonotonicTime::now() - start;
    EXPECT_EQ(ops * passes, totalOps);
    printResult(name, elapsed, static_cast<double>(totalBytes) * passes, digest);
}

static String buildLargeStylesheet()
{
    StringBuilder builder;
    builder.reserveCapacity(180 * 1024);
    builder.append("@layer reset, base, components, utilities;\n"_s);
    builder.append("@namespace svg url(\"http://www.w3.org/2000/svg\");\n"_s);
    builder.append("@property --theme-hue { syntax: \"<number>\"; inherits: true; initial-value: 210; }\n"_s);
    builder.append("@counter-style circled-alpha { system: fixed; symbols: \"A\" \"B\" \"C\" \"D\"; suffix: \" \"; }\n"_s);
    builder.append("@page :first { margin: 2cm; }\n"_s);

    Random random(0x4c41524745534845ULL);
    static constexpr ASCIILiteral tags[] = { "div"_s, "section"_s, "article"_s, "header"_s, "nav"_s, "main"_s, "ul"_s, "li"_s, "button"_s, "span"_s };
    static constexpr ASCIILiteral mods[] = { "primary"_s, "secondary"_s, "compact"_s, "expanded"_s, "active"_s, "disabled"_s, "sticky"_s, "elevated"_s };

    for (unsigned i = 0; i < 650; ++i) {
        auto tag = random.pick(tags);
        auto mod = random.pick(mods);
        builder.append(tag, ".c"_s, i, '.', mod, " > .inner:not(.skip) { margin: "_s, (i % 4) * 4, "px "_s, ((i + 1) % 4) * 4,
            "px; padding: 8px 12px; border: 1px solid #cbd5e1; border-radius: 4px; background: #ffffff; font: 500 14px/1.4 sans-serif; --idx: "_s, i,
            "; &:hover { opacity: 0.85; border-color: #3b82f6; } }\n"_s);
        if (i % 25 == 0) {
            builder.append("@media screen and (min-width: "_s, 480 + (i % 4) * 240, "px) { .m"_s, i,
                " { display: grid; grid-template: auto / 1fr 2fr; gap: 12px; } }\n"_s);
        }
        if (i % 40 == 0) {
            builder.append("@supports (display: flex) { .s"_s, i, " { display: flex; flex: 1 1 auto; } }\n"_s);
            builder.append("@container sidebar (min-width: 300px) { .ct"_s, i, " { padding-inline: 16px; } }\n"_s);
        }
        if (i % 65 == 0) {
            builder.append("@layer components { .l"_s, i, " { outline: 2px solid transparent; transition: all 150ms ease; } }\n"_s);
            builder.append("@keyframes kf"_s, i, " { 0% { opacity: 0; transform: translateY(8px); } 100% { opacity: 1; transform: translateY(0); } }\n"_s);
            builder.append("@scope (.card-"_s, i, ") to (.nested) { p { margin-block: 0 8px; } }\n"_s);
            builder.append("@starting-style { .st"_s, i, " { opacity: 0; } }\n"_s);
        }
    }
    return builder.toString();
}

static size_t serializeSheetRules(CSSStyleSheet& sheet, Checksum* checksum)
{
    RefPtr rules = sheet.cssRules();
    unsigned count = rules->length();
    size_t chars = 0;
    for (unsigned i = 0; i < count; ++i) {
        RefPtr rule = rules->item(i);
        if (!rule)
            continue;
        auto text = rule->cssText();
        chars += text.length();
        if (checksum) {
            checksum->add(rule->typeForCSSOM());
            checksum->add(text);
        }
    }
    return chars;
}

static void runStyleSheetSerializeLarge(ASCIILiteral name, uint64_t expectedChecksum, unsigned passes)
{
    auto& context = setUp();
    auto source = buildLargeStylesheet();
    ASSERT_GT(source.length(), 50000u);

    Ref sharedContents = StyleSheetContents::create(context);
    sharedContents->parseString(source);
    Ref sheetA = CSSStyleSheet::create(sharedContents.copyRef(), nullptr, true);

    Checksum checksum;
    size_t chars = serializeSheetRules(sheetA, &checksum);

    // Exercise copy-on-write cloning on a cacheable StyleSheetContents (no @namespace or nesting).
    Ref cowContents = StyleSheetContents::create(context);
    cowContents->parseString(".cow-a { color: red; }\n.cow-b { margin: 4px 8px; }\n"_s);
    cowContents->setHasSyntacticallyValidCSSHeader(true);
    cowContents->checkLoaded();
    ASSERT_TRUE(cowContents->isCacheable());
    Ref cowSheetA = CSSStyleSheet::create(cowContents.copyRef(), nullptr, true);
    Ref cowSheetB = CSSStyleSheet::create(cowContents.copyRef(), nullptr, true);
    auto cowInsert = cowSheetB->insertRule(".cow-clone { color: green; }"_s, cowSheetB->cssRules()->length());
    EXPECT_FALSE(cowInsert.hasException());
    checksum.add(cowSheetA->cssRules()->length());
    checksum.add(cowSheetB->cssRules()->length());
    EXPECT_EQ(cowSheetA->cssRules()->length() + 1, cowSheetB->cssRules()->length());

    auto digest = checksum.value();
    if (expectedChecksum)
        EXPECT_EQ(expectedChecksum, digest) << "checksum=" << std::hex << digest;
    if (!runsBenchmarks())
        return;

    size_t totalChars = 0;
    auto start = MonotonicTime::now();
    for (unsigned pass = 0; pass < passes; ++pass) {
        // Fresh CSSStyleSheet wrapper per pass so lazy wrapper materialization + serialization are both measured.
        Ref wrapper = CSSStyleSheet::create(sharedContents.copyRef(), nullptr, true);
        totalChars += serializeSheetRules(wrapper, nullptr);
    }
    auto elapsed = MonotonicTime::now() - start;
    EXPECT_EQ(chars * passes, totalChars);
    printResult(name, elapsed, static_cast<double>(source.length()) * passes, digest);
}

// MARK: - MutableStyleProperties / PropertySetCSSStyleProperties shapes

struct PropertyMutation {
    enum class Kind : uint8_t { Set, Remove, SetCssText, Copy };
    Kind kind;
    String name;
    String value;
    String priority;
};

static Vector<PropertyMutation> propertyMutationScript()
{
    static constexpr ASCIILiteral longhandNames[] = {
        "color"_s, "background-color"_s, "margin-top"_s, "margin-right"_s, "margin-bottom"_s, "margin-left"_s,
        "padding-top"_s, "padding-bottom"_s, "font-size"_s, "line-height"_s, "opacity"_s, "z-index"_s,
        "display"_s, "position"_s, "width"_s, "height"_s, "border-top-width"_s, "border-top-style"_s,
    };
    static constexpr ASCIILiteral longhandValues[] = {
        "red"_s, "#336699"_s, "8px"_s, "16px"_s, "12px"_s, "4px"_s,
        "10px"_s, "20px"_s, "14px"_s, "1.5"_s, "0.85"_s, "10"_s,
        "flex"_s, "relative"_s, "100%"_s, "auto"_s, "2px"_s, "solid"_s,
    };
    static constexpr ASCIILiteral shorthandNames[] = { "margin"_s, "padding"_s, "border"_s, "flex"_s, "background"_s, "font"_s };
    static constexpr ASCIILiteral shorthandValues[] = {
        "4px 8px 12px 16px"_s, "10px 20px"_s, "1px solid #ccc"_s, "1 0 auto"_s, "#fff url(a.png) no-repeat"_s, "600 14px/1.4 sans-serif"_s,
    };
    static constexpr ASCIILiteral customNames[] = { "--a"_s, "--b"_s, "--theme-color"_s, "--spacing-md"_s };
    static constexpr ASCIILiteral customValues[] = { "12px"_s, "rgba(0, 0, 0, 0.5)"_s, "calc(100% - 2rem)"_s, "var(--a, 4px)"_s };

    Vector<PropertyMutation> script;
    script.reserveInitialCapacity(360);
    Random random(0x4d555441424c4550ULL);

    for (unsigned step = 0; step < 300; ++step) {
        unsigned r = random.below(100);
        if (r < 45) {
            unsigned idx = random.below(std::size(longhandNames));
            String prio = random.percent(20) ? "important"_s : ""_s;
            script.append({ PropertyMutation::Kind::Set, longhandNames[idx], longhandValues[idx], WTF::move(prio) });
        } else if (r < 65) {
            unsigned idx = random.below(std::size(shorthandNames));
            String prio = random.percent(15) ? "important"_s : ""_s;
            script.append({ PropertyMutation::Kind::Set, shorthandNames[idx], shorthandValues[idx], WTF::move(prio) });
        } else if (r < 78) {
            unsigned idx = random.below(std::size(customNames));
            unsigned vidx = random.below(std::size(customValues));
            script.append({ PropertyMutation::Kind::Set, customNames[idx], customValues[vidx], ""_s });
        } else if (r < 92) {
            unsigned kind = random.below(3);
            if (kind == 0)
                script.append({ PropertyMutation::Kind::Remove, random.pick(longhandNames), ""_s, ""_s });
            else if (kind == 1)
                script.append({ PropertyMutation::Kind::Remove, random.pick(shorthandNames), ""_s, ""_s });
            else
                script.append({ PropertyMutation::Kind::Remove, random.pick(customNames), ""_s, ""_s });
        } else if (r < 96) {
            // Invalid value + empty value (triggers remove) error/edge paths.
            script.append({ PropertyMutation::Kind::Set, "margin-top"_s, "not-a-valid-length"_s, ""_s });
            script.append({ PropertyMutation::Kind::Set, "color"_s, ""_s, ""_s });
        } else if (r < 98) {
            script.append({ PropertyMutation::Kind::SetCssText, ""_s, "margin: 4px 8px; padding: 6px; color: #222; --x: 1;"_s, ""_s });
        } else {
            script.append({ PropertyMutation::Kind::Copy, ""_s, ""_s, ""_s });
        }
    }
    return script;
}

static size_t runOnePropertyChurnPass(const Vector<PropertyMutation>& script, Checksum* checksum)
{
    Ref properties = MutableStyleProperties::create();
    CSSStyleProperties& styleProps = properties->ensureCSSStyleProperties();
    CSSStyleDeclaration& decl = styleProps;
    size_t work = 0;

    for (auto& op : script) {
        switch (op.kind) {
        case PropertyMutation::Kind::Set: {
            auto res = decl.setProperty(op.name, op.value, op.priority);
            work += !res.hasException();
            break;
        }
        case PropertyMutation::Kind::Remove: {
            auto res = decl.removeProperty(op.name);
            if (!res.hasException()) {
                auto removed = res.releaseReturnValue();
                work += removed.length() + 1;
                if (checksum)
                    checksum->add(removed);
            }
            break;
        }
        case PropertyMutation::Kind::SetCssText: {
            auto res = decl.setCssText(op.value);
            work += !res.hasException();
            break;
        }
        case PropertyMutation::Kind::Copy: {
            Ref copy = styleProps.copyProperties();
            auto text = copy->ensureCSSStyleProperties().cssText();
            work += text.length() + 1;
            if (checksum)
                checksum->add(text);
            break;
        }
        }
    }

    auto finalText = decl.cssText();
    work += finalText.length();
    if (checksum) {
        checksum->add(decl.length());
        checksum->add(finalText);
    }
    return work;
}

static void runMutablePropertiesChurn(ASCIILiteral name, uint64_t expectedChecksum, unsigned passes)
{
    setUp();
    auto script = propertyMutationScript();
    size_t totalBytes = 0;
    for (auto& op : script)
        totalBytes += op.name.length() + op.value.length() + op.priority.length();
    ASSERT_GT(totalBytes, 0u);

    Checksum checksum;
    size_t work = runOnePropertyChurnPass(script, &checksum);
    EXPECT_GT(work, 0u);
    auto digest = checksum.value();
    if (expectedChecksum)
        EXPECT_EQ(expectedChecksum, digest) << "checksum=" << std::hex << digest;
    if (!runsBenchmarks())
        return;

    size_t totalWork = 0;
    auto start = MonotonicTime::now();
    for (unsigned pass = 0; pass < passes; ++pass)
        totalWork += runOnePropertyChurnPass(script, nullptr);
    auto elapsed = MonotonicTime::now() - start;
    EXPECT_EQ(work * passes, totalWork);
    printResult(name, elapsed, static_cast<double>(totalBytes) * passes, digest);
}

static void runPropertySetLookup(ASCIILiteral name, uint64_t expectedChecksum, unsigned passes)
{
    auto& context = setUp();
    // Pool of small (<=4 inline), medium (~15), and large (~35) property sets.
    static constexpr ASCIILiteral setDecls[] = {
        "color: #111; margin-top: 8px; opacity: 0.9;"_s,
        "display: flex; flex: 1 0 auto; gap: 12px; margin: 4px 8px; padding: 8px 16px; border: 1px solid #ccc; --gap: 12px; --accent: blue !important;"_s,
        "display: grid; grid-template: 48px 1fr / 200px 1fr; margin: 10px 20px 30px 40px; padding: 6px 12px; border: 2px dashed #334155; border-radius: 8px; background: #fff url(x.png) no-repeat center; font: 600 15px/1.4 sans-serif; color: #0f172a; outline: 1px solid red; overflow: hidden auto; z-index: 5; position: relative; inset: 0; transition: opacity 200ms ease; --a: 1; --b: 2; --c: 3; --d: 4;"_s,
    };

    Vector<Ref<MutableStyleProperties>> sets;
    sets.reserveInitialCapacity(std::size(setDecls));
    for (auto text : setDecls) {
        Ref props = MutableStyleProperties::create();
        CSSParser::parseDeclarationList(props, text, context);
        sets.append(WTF::move(props));
    }

    static constexpr std::array<CSSPropertyID, 12> idQueries { {
        CSSPropertyID::Color,
        CSSPropertyID::MarginTop,
        CSSPropertyID::Margin,
        CSSPropertyID::Padding,
        CSSPropertyID::Border,
        CSSPropertyID::Background,
        CSSPropertyID::Font,
        CSSPropertyID::Display,
        CSSPropertyID::Opacity,
        CSSPropertyID::ZIndex,
        CSSPropertyID::Flex,
        CSSPropertyID::GridTemplate,
    } };
    static const std::array<String, 10> nameQueries { {
        "color"_s,
        "margin"_s,
        "margin-top"_s,
        "BACKGROUND-COLOR"_s,
        "--accent"_s,
        "--d"_s,
        "--missing"_s,
        "border-top-width"_s,
        "font"_s,
        "outline"_s,
    } };

    size_t queryBytes = 0;
    for (auto& s : nameQueries)
        queryBytes += s.length();
    for (auto id : idQueries)
        queryBytes += nameLiteral(id).length();
    size_t bytesPerPass = queryBytes * sets.size();

    Checksum checksum;
    size_t hits = 0;
    for (auto& props : sets) {
        CSSStyleDeclaration& decl = props->ensureCSSStyleProperties();
        for (auto id : idQueries) {
            auto val = props->getPropertyValue(id);
            checksum.add(val);
            if (!val.isEmpty())
                ++hits;
            checksum.add(!!props->getPropertyCSSValue(id));
        }
        for (auto& q : nameQueries) {
            auto val = decl.getPropertyValue(q);
            auto prio = decl.getPropertyPriority(q);
            auto sh = decl.getPropertyShorthand(q);
            bool imp = decl.isPropertyImplicit(q);
            checksum.add(val);
            checksum.add(prio);
            checksum.add(sh);
            checksum.add(imp);
            if (!val.isEmpty())
                ++hits;
        }
        unsigned len = decl.length();
        checksum.add(len);
        for (unsigned i = 0; i < len; ++i)
            checksum.add(decl.item(i));
    }
    EXPECT_GT(hits, 0u);
    auto digest = checksum.value();
    if (expectedChecksum)
        EXPECT_EQ(expectedChecksum, digest) << "checksum=" << std::hex << digest;
    if (!runsBenchmarks())
        return;

    size_t totalChars = 0;
    auto start = MonotonicTime::now();
    for (unsigned pass = 0; pass < passes; ++pass) {
        for (auto& props : sets) {
            CSSStyleDeclaration& decl = props->ensureCSSStyleProperties();
            for (auto id : idQueries)
                totalChars += props->getPropertyValue(id).length();
            for (auto& q : nameQueries) {
                totalChars += decl.getPropertyValue(q).length();
                totalChars += decl.getPropertyPriority(q).length();
            }
        }
    }
    auto elapsed = MonotonicTime::now() - start;
    EXPECT_GT(totalChars, 0u);
    printResult(name, elapsed, static_cast<double>(bytesPerPass) * passes, digest);
}

// MARK: - CSSRegisteredCounterStyle / CSSCounterStyleRegistry shapes

static void ensureUserAgentCounterStyles()
{
    static std::once_flag once;
    std::call_once(once, [] {
        static constexpr ASCIILiteral uaCounterStyles = R"CSS(
@counter-style decimal {
    system: numeric;
    symbols: '0' '1' '2' '3' '4' '5' '6' '7' '8' '9';
}
@counter-style cjk-decimal {
    system: numeric;
    range: 0 infinite;
    symbols: '\3007' '\4E00' '\4E8C' '\4E09' '\56DB' '\4E94' '\516D' '\4E03' '\516B' '\4E5D';
    suffix: '\3001';
}
@counter-style simp-chinese-informal {
    system: -internal-simplified-chinese-informal;
    range: -9999999999999999 9999999999999999;
    suffix: '\3001';
    negative: '\8D1F';
}
@counter-style japanese-formal {
    system: -internal-japanese-formal;
    range: -9999 9999;
    suffix: '\3001';
    negative: '\30DE\30A4\30CA\30B9';
}
@counter-style korean-hangul-formal {
    system: -internal-korean-hangul-formal;
    range: -9999 9999;
    suffix: ', ';
    negative: '\B9C8\C774\B108\C2A4 ';
}
@counter-style ethiopic-numeric {
    system: -internal-ethiopic-numeric;
    range: 1 infinite;
    suffix: '\002F\20';
}
@counter-style disclosure-open {
    system: -internal-disclosure-open;
    suffix: ' ';
    symbols: '\25BE';
}
@counter-style disclosure-closed {
    system: -internal-disclosure-closed;
    suffix: ' ';
    symbols: '\25B8';
}
)CSS"_s;
        Ref sheet = StyleSheetContents::create(userAgentContext());
        sheet->parseString(uaCounterStyles);
        for (auto& rule : sheet->childRules()) {
            if (RefPtr counterRule = dynamicDowncast<StyleRuleCounterStyle>(rule.get()))
                CSSCounterStyleRegistry::addUserAgentCounterStyle(counterRule->descriptors());
        }
        CSSCounterStyleRegistry::resolveUserAgentReferences();
    });
}

static CSSCounterStyleRegistry buildAuthorCounterStyleRegistry(ASCIILiteral cssText)
{
    ensureUserAgentCounterStyles();
    Ref sheet = StyleSheetContents::create(setUp());
    sheet->parseString(cssText);
    CSSCounterStyleRegistry registry;
    for (auto& rule : sheet->childRules()) {
        if (RefPtr counterRule = dynamicDowncast<StyleRuleCounterStyle>(rule.get()))
            registry.addCounterStyle(counterRule->descriptors());
    }
    registry.resolveReferencesIfNeeded();
    return registry;
}

static Vector<int> counterSampleValues()
{
    Vector<int> values;
    values.reserveInitialCapacity(260);
    values.append(std::numeric_limits<int>::min());
    values.append(-100000);
    values.append(-42);
    values.append(-1);
    values.append(0);
    for (int v = 1; v <= 200; ++v)
        values.append(v);
    for (int v : { 255, 256, 512, 999, 1000, 1492, 1999, 2026, 3888, 3999, 4000, 9999, 10000, 65535, 100000, 999999, std::numeric_limits<int>::max() })
        values.append(v);
    return values;
}

static void runCounterStyleNumericAlphabetic(ASCIILiteral name, uint64_t expectedChecksum, unsigned passes)
{
    static constexpr ASCIILiteral css = R"CSS(
@counter-style bench-decimal-pad {
    system: numeric;
    symbols: '0' '1' '2' '3' '4' '5' '6' '7' '8' '9';
    pad: 4 '0';
    negative: '(' ')';
}
@counter-style bench-binary {
    system: numeric;
    symbols: '0' '1';
    pad: 8 '0';
}
@counter-style bench-hex {
    system: numeric;
    symbols: '0' '1' '2' '3' '4' '5' '6' '7' '8' '9' 'A' 'B' 'C' 'D' 'E' 'F';
    prefix: '0x';
}
@counter-style bench-alpha {
    system: alphabetic;
    symbols: 'a' 'b' 'c' 'd' 'e' 'f' 'g' 'h' 'i' 'j' 'k' 'l' 'm' 'n' 'o' 'p' 'q' 'r' 's' 't' 'u' 'v' 'w' 'x' 'y' 'z';
}
@counter-style bench-tri-alpha {
    system: alphabetic;
    symbols: 'X' 'Y' 'Z';
    range: 1 5000;
    fallback: bench-hex;
}
@counter-style bench-cyclic {
    system: cyclic;
    symbols: '\2022' '\25E6' '\25AA' '\25AB';
}
@counter-style bench-fixed {
    system: fixed -3;
    symbols: 'A' 'B' 'C' 'D' 'E' 'F' 'G' 'H' 'I' 'J';
    fallback: bench-decimal-pad;
}
@counter-style bench-extends-chain {
    system: extends bench-alpha;
    prefix: '[';
    suffix: '] ';
}
@counter-style bench-cycle-a {
    system: extends bench-cycle-b;
}
@counter-style bench-cycle-b {
    system: extends bench-cycle-a;
}
)CSS"_s;

    auto registry = buildAuthorCounterStyleRegistry(css);
    static constexpr std::array<ASCIILiteral, 10> styleNames { {
        "bench-decimal-pad"_s,
        "bench-binary"_s,
        "bench-hex"_s,
        "bench-alpha"_s,
        "bench-tri-alpha"_s,
        "bench-cyclic"_s,
        "bench-fixed"_s,
        "bench-extends-chain"_s,
        "bench-cycle-a"_s,
        "bench-cycle-b"_s,
    } };

    Vector<Ref<CSSRegisteredCounterStyle>> styles;
    styles.reserveInitialCapacity(styleNames.size());
    for (auto styleName : styleNames)
        styles.append(registry.resolvedCounterStyle(WebCore::Style::CounterStyle { WebCore::Style::CustomIdent { AtomString { styleName } } }));

    auto values = counterSampleValues();
    constexpr WritingMode writingMode { StyleWritingMode::HorizontalTb, TextDirection::LTR, TextOrientation::Mixed };

    Checksum checksum;
    size_t bytesPerPass = 0;
    for (auto& style : styles) {
        for (int value : values) {
            auto text = style->text(value, writingMode);
            checksum.add(text);
            bytesPerPass += text.length();
        }
    }
    EXPECT_GT(bytesPerPass, 0u);
    auto digest = checksum.value();
    if (expectedChecksum)
        EXPECT_EQ(expectedChecksum, digest) << "checksum=" << std::hex << digest;
    if (!runsBenchmarks())
        return;

    size_t totalChars = 0;
    auto start = MonotonicTime::now();
    for (unsigned pass = 0; pass < passes; ++pass) {
        for (auto& style : styles) {
            for (int value : values)
                totalChars += style->text(value, writingMode).length();
        }
    }
    auto elapsed = MonotonicTime::now() - start;
    EXPECT_EQ(bytesPerPass * passes, totalChars);
    printResult(name, elapsed, static_cast<double>(bytesPerPass) * passes, digest);
}

static void runCounterStyleAdditiveSymbolicFallback(ASCIILiteral name, uint64_t expectedChecksum, unsigned passes)
{
    static constexpr ASCIILiteral css = R"CSS(
@counter-style bench-roman {
    system: additive;
    range: 1 3999;
    additive-symbols: 1000 M, 900 CM, 500 D, 400 CD, 100 C, 90 XC, 50 L, 40 XL, 10 X, 9 IX, 5 V, 4 IV, 1 I;
    fallback: bench-symbolic;
}
@counter-style bench-additive-zero {
    system: additive;
    range: 0 500;
    additive-symbols: 100 H, 50 L, 10 T, 5 V, 1 I, 0 Z;
    pad: 3 '0';
    fallback: decimal;
}
@counter-style bench-symbolic {
    system: symbolic;
    symbols: '*' '\2020' '\2021' '\00A7';
    range: 1 60;
    fallback: bench-fallback-a;
}
@counter-style bench-fallback-a {
    system: fixed 1;
    symbols: 'one' 'two';
    fallback: bench-fallback-b;
}
@counter-style bench-fallback-b {
    system: fixed 3;
    symbols: 'three' 'four';
    fallback: bench-fallback-a;
}
)CSS"_s;

    auto registry = buildAuthorCounterStyleRegistry(css);
    static constexpr std::array<ASCIILiteral, 11> styleNames { {
        "bench-roman"_s,
        "bench-additive-zero"_s,
        "bench-symbolic"_s,
        "bench-fallback-a"_s,
        "bench-fallback-b"_s,
        "simp-chinese-informal"_s,
        "japanese-formal"_s,
        "korean-hangul-formal"_s,
        "ethiopic-numeric"_s,
        "disclosure-open"_s,
        "disclosure-closed"_s,
    } };

    Vector<Ref<CSSRegisteredCounterStyle>> styles;
    styles.reserveInitialCapacity(styleNames.size());
    for (auto styleName : styleNames)
        styles.append(registry.resolvedCounterStyle(WebCore::Style::CounterStyle { WebCore::Style::CustomIdent { AtomString { styleName } } }));

    auto values = counterSampleValues();
    constexpr std::array<WritingMode, 3> writingModes { {
        WritingMode { StyleWritingMode::HorizontalTb, TextDirection::LTR, TextOrientation::Mixed },
        WritingMode { StyleWritingMode::HorizontalTb, TextDirection::RTL, TextOrientation::Mixed },
        WritingMode { StyleWritingMode::VerticalRl, TextDirection::LTR, TextOrientation::Mixed },
    } };

    Checksum checksum;
    size_t bytesPerPass = 0;
    for (unsigned s = 0; s < styles.size(); ++s) {
        auto writingMode = writingModes[s % writingModes.size()];
        for (int value : values) {
            auto text = styles[s]->text(value, writingMode);
            checksum.add(text);
            bytesPerPass += text.length();
        }
    }
    EXPECT_GT(bytesPerPass, 0u);
    auto digest = checksum.value();
    if (expectedChecksum)
        EXPECT_EQ(expectedChecksum, digest) << "checksum=" << std::hex << digest;
    if (!runsBenchmarks())
        return;

    size_t totalChars = 0;
    auto start = MonotonicTime::now();
    for (unsigned pass = 0; pass < passes; ++pass) {
        for (unsigned s = 0; s < styles.size(); ++s) {
            auto writingMode = writingModes[s % writingModes.size()];
            for (int value : values)
                totalChars += styles[s]->text(value, writingMode).length();
        }
    }
    auto elapsed = MonotonicTime::now() - start;
    EXPECT_EQ(bytesPerPass * passes, totalChars);
    printResult(name, elapsed, static_cast<double>(bytesPerPass) * passes, digest);
}

} // namespace CSSOMBenchmark

using namespace CSSOMBenchmark;

// Empty start-up test for process start-up subtraction.
TEST(CSSOMBench, StartUp) { }

TEST(CSSOMBench, ShorthandSerializeBox) { runShorthandShape("ShorthandSerializeBox"_s, boxShorthandCases(), 0xe3d958601b158951ULL, 10500); }
TEST(CSSOMBench, ShorthandSerializeBackgroundFont) { runShorthandShape("ShorthandSerializeBackgroundFont"_s, backgroundFontShorthandCases(), 0xa7303235d6489fb9ULL, 14000); }
TEST(CSSOMBench, ShorthandSerializeGridFlexAnimation) { runShorthandShape("ShorthandSerializeGridFlexAnimation"_s, gridFlexAnimationShorthandCases(), 0x0b3521e495a9e107ULL, 21000); }
TEST(CSSOMBench, ShorthandSerializeMixed) { runShorthandSerializeMixed("ShorthandSerializeMixed"_s, 0x6dc1f97b35b33965ULL, 2400); }
TEST(CSSOMBench, StyleSheetRuleChurn) { runStyleSheetRuleChurn("StyleSheetRuleChurn"_s, 0x9a06ccc52ea782dfULL, 2800); }
TEST(CSSOMBench, StyleSheetSerializeLarge) { runStyleSheetSerializeLarge("StyleSheetSerializeLarge"_s, 0x7b5441cbd89ddb9fULL, 210); }
TEST(CSSOMBench, MutablePropertiesChurn) { runMutablePropertiesChurn("MutablePropertiesChurn"_s, 0x27072dcd04d64bd1ULL, 5200); }
TEST(CSSOMBench, PropertySetLookup) { runPropertySetLookup("PropertySetLookup"_s, 0x0a3fc8b6efda4f24ULL, 85000); }
TEST(CSSOMBench, CounterStyleNumericAlphabetic) { runCounterStyleNumericAlphabetic("CounterStyleNumericAlphabetic"_s, 0x865d00c3a44d43f2ULL, 4000); }
TEST(CSSOMBench, CounterStyleAdditiveSymbolicFallback) { runCounterStyleAdditiveSymbolicFallback("CounterStyleAdditiveSymbolicFallback"_s, 0x6946bde96ff9a01aULL, 4800); }

} // namespace TestWebKitAPI
