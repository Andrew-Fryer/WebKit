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
#include "TestPageHarness.h"
#include <WebCore/CSSConditionRule.h>
#include <WebCore/CSSMediaRule.h>
#include <WebCore/CSSParserContext.h>
#include <WebCore/CSSPropertyNames.h>
#include <WebCore/CSSRuleList.h>
#include <WebCore/CSSSelector.h>
#include <WebCore/CSSSelectorInlines.h>
#include <WebCore/CSSSelectorList.h>
#include <WebCore/CSSSelectorParser.h>
#include <WebCore/CSSStyleDeclaration.h>
#include <WebCore/CSSStyleSheet.h>
#include <WebCore/ColorAppearance.h>
#include <WebCore/ContainerNode.h>
#include <WebCore/DOMTokenList.h>
#include <WebCore/Document.h>
#include <WebCore/DocumentView.h>
#include <WebCore/Element.h>
#include <WebCore/ElementInlines.h>
#include <WebCore/ExceptionOr.h>
#include <WebCore/FocusOptions.h>
#include <WebCore/IntRect.h>
#include <WebCore/LocalDOMWindow.h>
#include <WebCore/LocalFrame.h>
#include <WebCore/LocalFrameView.h>
#include <WebCore/MediaList.h>
#include <WebCore/NodeList.h>
#include <WebCore/Page.h>
#include <WebCore/ProcessWarming.h>
#include <WebCore/Settings.h>
#include <WebCore/ShadowRoot.h>
#include <WebCore/StyleRule.h>
#include <WebCore/StyleSheetContents.h>
#include <WebCore/StyleSheetList.h>
#include <WebCore/StyledElement.h>
#include <array>
#include <cstdlib>
#include <optional>
#include <wtf/MonotonicTime.h>
#include <wtf/Vector.h>
#include <wtf/text/MakeString.h>
#include <wtf/text/StringBuilder.h>
#include <wtf/text/StringView.h>
#include <wtf/text/WTFString.h>

// In-process benchmarks for CSS selector specificity and serialization, rule-set construction, selector matching,
// style invalidation, and media and container query evaluation. Each test runs one pass by default and checks a
// deterministic checksum of its outputs; with WEBKIT_RUN_BENCHMARKS=1 set, it runs a fixed number of timed passes
// and prints the elapsed time, throughput, and single-pass checksum.

namespace TestWebKitAPI {

using namespace WebCore;

namespace SelectorMatchBenchmark {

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

struct ByteChecksum {
    uint64_t value { 0xcbf29ce484222325ULL };

    void addByte(uint8_t byte)
    {
        value ^= byte;
        value *= 0x100000001b3ULL;
    }

    void add(uint64_t number)
    {
        for (unsigned shift = 0; shift < 64; shift += 8)
            addByte(static_cast<uint8_t>(number >> shift));
    }

    void add(StringView string)
    {
        add(string.length());
        if (string.is8Bit()) {
            for (Latin1Character character : string.span8())
                addByte(character);
            return;
        }
        for (char16_t character : string.span16()) {
            addByte(static_cast<uint8_t>(character));
            addByte(static_cast<uint8_t>(character >> 8));
        }
    }
};

static void addPropertyValue(ByteChecksum& checksum, CSSStyleDeclaration& style, ASCIILiteral property)
{
    checksum.add(style.getPropertyValue(property));
}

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

template<typename Setup, typename BytesFn, typename Pass>
static void runBenchmarkWithBytes(ASCIILiteral name, unsigned benchmarkPasses, std::optional<uint64_t> expectedChecksum, Setup&& setup, BytesFn&& getBytes, Pass&& runPass)
{
    setup();
    size_t bytes = getBytes();
    uint64_t firstPassChecksum = runPass(0);
    if (expectedChecksum)
        EXPECT_EQ(*expectedChecksum, firstPassChecksum) << name << " checksum=" << std::hex << firstPassChecksum;
    if (!runsBenchmarks())
        return;

    uint64_t sink = 0;
    auto start = MonotonicTime::now();
    for (unsigned pass = 0; pass < benchmarkPasses; ++pass)
        sink ^= runPass(pass);
    auto elapsed = MonotonicTime::now() - start;
    WTF::compilerFence();
    UNUSED_VARIABLE(sink);
    printResult(name, elapsed, static_cast<double>(bytes) * benchmarkPasses, firstPassChecksum);
}

// MARK: - BuildRuleSetNested.

static constexpr unsigned ruleCount = 2000;
static constexpr unsigned elementCount = 128;
static constexpr unsigned classCount = 32;
// More components than one rule's selector list may have (RuleData::maximumSelectorComponentCount, 8,192), so the
// parser splits the rule.
static constexpr unsigned longListComponents = 8200;

static void appendDeclarations(StringBuilder& builder, Random& random, unsigned& value)
{
    unsigned order = random.below(50);
    builder.append(" z-index: "_s, ++value % 997, "; order: "_s, order, "; "_s);
}

// Nested style rules (an explicit and an implicit &, a relative selector, & in a compound and after a combinator,
// declarations after a nested group rule), @scope with both bounds, inside a style rule and with & and :scope in its
// rules, :has() with each kind of combinator, inside :is() and in nested rules, and two lists longer than a rule may
// hold.
static String nestedSheet()
{
    Random random(4096);
    StringBuilder builder;
    unsigned value = 0;
    for (unsigned rule = 0; rule < ruleCount; ++rule) {
        unsigned kind = random.below(6);
        unsigned a = random.below(classCount);
        unsigned b = random.below(classCount / 2);
        switch (kind) {
        case 0:
            builder.append(".c"_s, a, " {"_s);
            appendDeclarations(builder, random, value);
            builder.append("& > .d"_s, b, " {"_s);
            appendDeclarations(builder, random, value);
            builder.append(".e & {"_s);
            appendDeclarations(builder, random, value);
            builder.append("} } &:hover, .f"_s, b, " & {"_s);
            appendDeclarations(builder, random, value);
            builder.append("} }\n"_s);
            break;
        case 1:
            builder.append(".p"_s, a, " .q"_s, b, " {"_s);
            appendDeclarations(builder, random, value);
            builder.append(".r {"_s);
            appendDeclarations(builder, random, value);
            builder.append("} @media (min-width: 1px) { & .e {"_s);
            appendDeclarations(builder, random, value);
            builder.append("}"_s);
            appendDeclarations(builder, random, value);
            builder.append("} + .z {"_s);
            appendDeclarations(builder, random, value);
            builder.append("} }\n"_s);
            break;
        case 2:
            builder.append("@scope (.s"_s, a, ") to (.t"_s, b, ") { .u {"_s);
            appendDeclarations(builder, random, value);
            builder.append("} & .v {"_s);
            appendDeclarations(builder, random, value);
            builder.append("} :scope > .t"_s, b, " .w {"_s);
            appendDeclarations(builder, random, value);
            builder.append("} }\n"_s);
            break;
        case 3:
            builder.append(".x"_s, a, " {"_s);
            appendDeclarations(builder, random, value);
            builder.append("@scope (& > .y"_s, b, ") to (.z) { .r {"_s);
            appendDeclarations(builder, random, value);
            builder.append("} & .e {"_s);
            appendDeclarations(builder, random, value);
            builder.append("} } }\n"_s);
            break;
        case 4: {
            unsigned form = random.below(3);
            if (!form)
                builder.append(".a"_s, a, ":has(> .b"_s, b, ") {"_s);
            else if (form == 1)
                builder.append(".x"_s, a, " :is(.y"_s, b, ":has(+ .z, ~ .f"_s, b, ")) {"_s);
            else
                builder.append("div.h"_s, a, ":not(.k"_s, b, ":has(.e .w)) > .q"_s, b, " {"_s);
            appendDeclarations(builder, random, value);
            builder.append("}\n"_s);
            break;
        }
        default:
            builder.append(".h"_s, a, " {"_s);
            appendDeclarations(builder, random, value);
            builder.append("&:has(.k"_s, b, ") {"_s);
            appendDeclarations(builder, random, value);
            builder.append("} :has(> &) .u {"_s);
            appendDeclarations(builder, random, value);
            builder.append("} }\n"_s);
            break;
        }
    }
    for (unsigned i = 0; i < longListComponents; ++i)
        builder.append(i ? ", .l"_s : ".l"_s, i);
    builder.append(" {"_s);
    appendDeclarations(builder, random, value);
    builder.append("}\n:is("_s);
    for (unsigned i = 0; i < longListComponents; ++i)
        builder.append(i ? ", .m"_s : ".m"_s, i);
    builder.append(") .w {"_s);
    appendDeclarations(builder, random, value);
    builder.append("}\n"_s);
    return builder.toString();
}

// Elements carrying the classes the sheet's selectors name, two levels deep, each with an id.
static String nestedDocument()
{
    StringBuilder html;
    html.append("<!DOCTYPE html><html><head><style id='sheet'></style></head><body>"_s);
    for (unsigned i = 0; i < elementCount; ++i) {
        unsigned a = i % classCount;
        unsigned b = i % (classCount / 2);
        html.append("<div id='e"_s, i, "' class='c"_s, a, " p"_s, a, " s"_s, a, " x"_s, a, " a"_s, a, " h"_s, a, " l"_s, i, " m"_s, i, "'>"_s);
        html.append("<div id='f"_s, i, "' class='d"_s, b, " q"_s, b, " t"_s, b, " y"_s, b, " b"_s, b, " k"_s, b, " f"_s, b, "'>"_s);
        html.append("<span id='g"_s, i, "' class='e r u v w'></span></div><span id='h"_s, i, "' class='z f"_s, b, "'></span></div>"_s);
    }
    html.append("</body></html>"_s);
    return html.toString();
}

struct RuleCounts {
    unsigned styleRules { 0 };
    unsigned nestedRules { 0 };
    unsigned splitRules { 0 };
    unsigned scopeRules { 0 };
    unsigned hasSelectors { 0 };
};

// A style rule's selectors as rule set building left them, then its nested style rules'.
static void addStyleRule(Checksum& checksum, const StyleRule& rule, RuleCounts& counts)
{
    ++counts.styleRules;
    counts.splitRules += rule.isSplitRule();
    auto text = rule.selectorList().selectorsText();
    counts.hasSelectors += text.contains(":has("_s);
    checksum.add(rule.selectorList().componentCount());
    checksum.add(text);
    auto* withNesting = dynamicDowncast<StyleRuleWithNesting>(rule);
    if (!withNesting)
        return;
    for (auto& nested : withNesting->nestedRules()) {
        checksum.add(static_cast<uint64_t>(nested->type()));
        if (auto* nestedStyleRule = dynamicDowncast<StyleRule>(nested)) {
            ++counts.nestedRules;
            addStyleRule(checksum, *nestedStyleRule, counts);
        }
    }
}

class NestedPage {
public:
    NestedPage()
        : m_page(TestPageHarness::create())
    {
        m_page.loadHTML(nestedDocument());
        m_style = m_page.getElementById("sheet"_s);
        m_toggled = m_page.getElementById("f0"_s);
        RELEASE_ASSERT(m_style && m_toggled);
    }

    // A different text each pass: an inline sheet's parsed contents are cached by text, and a cached sheet's nested
    // rules keep the selectors they were resolved to.
    void build(const String& sheet, unsigned pass)
    {
        auto setText = m_style->setTextContent(makeString(sheet, "/* "_s, pass, " */"_s));
        RELEASE_ASSERT(!setText.hasException());
        m_page.document().updateStyleIfNeeded();
        auto setClass = m_toggled->setAttribute(AtomString { "class"_s }, AtomString { pass % 2 ? "d1 q1 k2"_s : "d1 q1 k1"_s });
        RELEASE_ASSERT(!setClass.hasException());
        m_page.document().updateStyleIfNeeded();
    }

    uint64_t checksum(RuleCounts& counts)
    {
        Checksum checksum;
        Ref sheets = m_page.document().styleSheets();
        RefPtr styleSheet = sheets->item(0);
        RefPtr sheet = dynamicDowncast<CSSStyleSheet>(styleSheet);
        EXPECT_TRUE(!!sheet);
        if (!sheet)
            return 0;
        auto& rules = sheet->contents().childRules();
        checksum.add(rules.size());
        for (auto& rule : rules) {
            checksum.add(static_cast<uint64_t>(rule->type()));
            counts.scopeRules += rule->isScopeRule();
            if (auto* styleRule = dynamicDowncast<StyleRule>(rule))
                addStyleRule(checksum, *styleRule, counts);
        }
        RefPtr window = m_page.document().window();
        for (unsigned i = 0; i < elementCount; ++i) {
            for (auto prefix : { 'e', 'f', 'g', 'h' }) {
                RefPtr element = m_page.getElementById(makeString(prefix, i));
                checksum.add(!!element);
                if (!element)
                    continue;
                Ref style = window->getComputedStyle(*element, String { });
                checksum.add(style->getPropertyValue("z-index"_s));
                checksum.add(style->getPropertyValue("order"_s));
            }
        }
        return checksum.value();
    }

private:
    TestPageHarness m_page;
    RefPtr<Element> m_style;
    RefPtr<Element> m_toggled;
};

static void runBuildRuleSetNested(ASCIILiteral name, std::optional<uint64_t> expectedChecksum, unsigned passes)
{
    auto sheet = nestedSheet();
    NestedPage page;
    page.build(sheet, 0);
    RuleCounts counts;
    auto checksum = page.checksum(counts);
    EXPECT_GT(counts.nestedRules, 0u);
    EXPECT_GT(counts.scopeRules, 0u);
    EXPECT_GT(counts.hasSelectors, 0u);
    EXPECT_EQ(counts.splitRules, 2u);
    EXPECT_GT(counts.styleRules, ruleCount);
    if (expectedChecksum)
        EXPECT_EQ(*expectedChecksum, checksum) << "checksum=" << std::hex << checksum;
    if (!runsBenchmarks())
        return;

    auto start = MonotonicTime::now();
    for (unsigned pass = 1; pass <= passes; ++pass)
        page.build(sheet, pass);
    auto elapsed = MonotonicTime::now() - start;
    printResult(name, elapsed, static_cast<double>(sheet.length()) * passes, checksum);
}

// MARK: - SpecificityAndSelectorText.

struct SelectorCorpusFixture {
    Vector<CSSSelectorList> lists;
    size_t inputBytes { 0 };

    SelectorCorpusFixture()
    {
        ProcessWarming::initializeNames();
        CSSParserContext strict = strictCSSParserContext();
        CSSParserContext quirks = strictCSSParserContext();
        quirks.mode = HTMLQuirksMode;

        static constexpr std::array<ASCIILiteral, 32> patterns {
            ASCIILiteral { "div"_s },
            ASCIILiteral { "#hero.banner.active > .cta-btn:hover:focus-visible"_s },
            ASCIILiteral { "ul.nav-list > li.nav-item:nth-child(2n+1 of .visible:not(.disabled)) > a[href^=\"https://\" i]"_s },
            ASCIILiteral { ":is(header, main, footer) :where(.card, .panel, .tile):not(.hidden, [aria-hidden=\"true\"])"_s },
            ASCIILiteral { "article.post:has(> header .badge.featured, .media figure > img[loading=\"lazy\"]) .title"_s },
            ASCIILiteral { "section.grid > .cell:has(+ .cell.selected):has(~ .summary[data-state=\"ready\"])"_s },
            ASCIILiteral { ":not(:is(#legacy, .deprecated.v1, [data-old=\"1\" s])) > span.label::before"_s },
            ASCIILiteral { "form.checkout input:is(:checked, :indeterminate, :placeholder-shown):not(:disabled):not(:read-only)"_s },
            ASCIILiteral { "div.host-card::part(header title):hover"_s },
            ASCIILiteral { ":host(.compact.elevated) > ::slotted(button.primary[data-action])"_s },
            ASCIILiteral { "blockquote:lang(en-US, fr-CA, \"zh-Hant\"):dir(ltr) > p:first-of-type::first-line"_s },
            ASCIILiteral { "table.report > tbody > tr:nth-last-child(3n-1 of .row.highlight) > td[colspan=\"2\"]"_s },
            ASCIILiteral { "[data-ns|=\"token\"][title*=\"hello world\" i][ data-exact = \"CaseSensitive\" s ]"_s },
            ASCIILiteral { ".a.b.c.d.e.f > #id1#id2 .g.h + .i ~ .j:empty:only-child"_s },
            ASCIILiteral { ":where(#zero-spec .still-zero) + :is(#high-spec, .low-spec):has(> #inner-id.cls)"_s },
            ASCIILiteral { ".escaped\\:name.with\\[brackets\\]#id\\#hash > [data-key=\"quote\\\"val\"]"_s },
            ASCIILiteral { ":nth-child(odd), :nth-child(even), :nth-child(5), :nth-child(-n+4 of li.item)"_s },
            ASCIILiteral { "main :is(h1, h2, h3, h4):has(+ p.lead)::after"_s },
            ASCIILiteral { "dialog[open]:modal > .backdrop, [popover]:popover-open .close-btn"_s },
            ASCIILiteral { "details[open] > summary:first-child + .content:not(:empty)"_s },
            ASCIILiteral { "svg|rect.shape, *|g > .node"_s },
            ASCIILiteral { ":root[data-theme=\"dark\"] body .surface-1 .surface-2 .text-muted"_s },
            ASCIILiteral { ".card:has(> .header:has(.icon.alert)) .footer button.ack"_s },
            ASCIILiteral { ":is(.col-1, .col-2, .col-3, .col-4):is(.sm, .md, .lg):not(:where(.offset-0, .offset-1))"_s },
            ASCIILiteral { "a:any-link:not(:local-link), input:autofill, button:default"_s },
            ASCIILiteral { "ol > li:first-child:last-child, ul > li:only-of-type"_s },
            ASCIILiteral { "div:has(> .a > .b > .c) + div:has(~ .d .e[data-x])"_s },
            ASCIILiteral { "custom-widget:defined:state(expanded)::part(toggle)"_s },
            ASCIILiteral { "#app .sidebar > nav > ul > li > a.route-link.active[aria-current=\"page\"]"_s },
            ASCIILiteral { ":where(:is(#x, .y), .z) > :not(:where(#w, .v))"_s },
            ASCIILiteral { "tr:nth-of-type(4n+2) > td:nth-last-of-type(2n)"_s },
            ASCIILiteral { "div.quirks-probe#MixedCaseID .MixedClass[ALIGN=\"LEFT\"]"_s },
        };

        StringBuilder builder;
        lists.reserveInitialCapacity(patterns.size() * 8);
        for (unsigned round = 0; round < 8; ++round) {
            for (size_t i = 0; i < patterns.size(); ++i) {
                builder.clear();
                builder.append(patterns[i]);
                if (round > 0)
                    builder.append(", .r"_s, round, "-i"_s, i, ":is(.v"_s, (round + i) % 7, ", #s"_s, i % 5, ") > [data-r=\""_s, round, "\"]"_s);
                String text = builder.toString();
                inputBytes += text.sizeInBytes();
                const CSSParserContext& context = !((round + i) % 5) ? quirks : strict;
                if (auto parsed = CSSSelectorParser::parseSelectorList(text, context))
                    lists.append(WTF::move(*parsed));
            }
        }
    }

    uint64_t runPass(unsigned pass) const
    {
        ByteChecksum checksum;
        checksum.add(lists.size());
        uint64_t orderIndependentAccumulator = 0;
        size_t count = lists.size();
        for (size_t step = 0; step < count; ++step) {
            size_t index = (step + pass) % count;
            const CSSSelectorList& list = lists[index];
            ByteChecksum itemHash;
            itemHash.add(index);
            itemHash.add(list.componentCount());
            itemHash.add(list.selectorsText());
            unsigned complexCount = 0;
            for (const CSSSelector& complexSelector : list) {
                itemHash.add(complexSelector.computeSpecificity());
                itemHash.add(complexSelector.selectorText());
                ++complexCount;
            }
            itemHash.add(complexCount);
            orderIndependentAccumulator += itemHash.value;
        }
        checksum.add(orderIndependentAccumulator);
        return checksum.value;
    }
};

// MARK: - BuildRuleSetRealistic.

static String generateRealisticRuleSetSheet()
{
    StringBuilder css;
    css.append("@layer reset, base, components, utilities, overrides;\n"_s);
    css.append("@layer reset { *, *::before, *::after { box-sizing: border-box; z-index: 0; } }\n"_s);

    for (unsigned i = 0; i < 300; ++i) {
        unsigned mod8 = i % 8;
        css.append("@layer components {\n"_s);
        css.append("  #node-"_s, i, " { z-index: "_s, (i % 50) + 1, "; }\n"_s);
        css.append("  .card-"_s, i % 64, ".tone-"_s, mod8, " > .hdr { z-index: "_s, (i % 70) + 10, "; }\n"_s);
        css.append("  section[data-group=\""_s, i % 16, "\"] article.item:nth-child(2n+1) { z-index: "_s, (i % 90) + 20, "; }\n"_s);
        css.append("  .btn-"_s, i % 32, ":is(:hover, :focus, .active):not([disabled]) { z-index: "_s, (i % 40) + 30, "; }\n"_s);
        css.append("  .row-"_s, i % 48, " + .row-detail[data-open=\"1\"] ~ .row-footer { z-index: "_s, (i % 60) + 40, "; }\n"_s);
        css.append("  .panel-"_s, i % 32, ":has(> .badge.live, .status[data-ok=\"true\"]) .title::before { content: \"\"; z-index: "_s, (i % 80) + 50, "; }\n"_s);
        css.append("}\n"_s);
        if (!(i % 3)) {
            css.append("@media screen and (min-width: "_s, 320 + (i % 6) * 80, "px) {\n"_s);
            css.append("  @layer utilities { .u-col-"_s, i % 24, " { z-index: "_s, (i % 30) + 100, "; } }\n"_s);
            css.append("}\n"_s);
        }
        if (!(i % 4)) {
            css.append("@container box (min-width: "_s, 160 + (i % 5) * 60, "px) {\n"_s);
            css.append("  .cq-item-"_s, i % 16, " { z-index: "_s, (i % 25) + 200, "; }\n"_s);
            css.append("}\n"_s);
        }
        if (!(i % 5)) {
            css.append("@scope (.scope-root-"_s, i % 12, ") to (.scope-limit) {\n"_s);
            css.append("  .scoped-leaf[data-slot=\""_s, mod8, "\"] { z-index: "_s, (i % 35) + 300, "; }\n"_s);
            css.append("}\n"_s);
        }
    }
    return css.toString();
}

class RealisticRuleSetFixture {
public:
    RealisticRuleSetFixture()
        : m_page(TestPageHarness::create())
        , m_sheetText(generateRealisticRuleSetSheet())
    {
        StringBuilder html;
        html.append("<!DOCTYPE html><html><head>"_s);
        html.append("<style id=\"prefix\">.prefix-probe { z-index: 1; }</style>"_s);
        html.append("<style id=\"main\">"_s, m_sheetText, "</style>"_s);
        html.append("</head><body><main id=\"app\">"_s);
        for (unsigned i = 0; i < probeCount; ++i) {
            html.append("<section class=\"scope-root-"_s, i % 12, "\" data-group=\""_s, i % 16, "\">"_s);
            html.append("<div id=\"node-"_s, i, "\" class=\"card-"_s, i % 64, " tone-"_s, i % 8, " panel-"_s, i % 32, " u-col-"_s, i % 24, "\">"_s);
            html.append("<div class=\"hdr\"><span class=\"badge "_s, (i % 2 ? "live"_s : "idle"_s), "\"></span><span class=\"title scoped-leaf\" data-slot=\""_s, i % 8, "\"></span></div>"_s);
            html.append("<article id=\"art-"_s, i, "\" class=\"item btn-"_s, i % 32, (!(i % 3) ? " active"_s : ""_s), "\"></article>"_s);
            html.append("</div></section>"_s);
        }
        html.append("</main></body></html>"_s);

        m_page.loadHTML(html.toString());
        Ref document = m_page.document();
        m_prefixStyle = document->getElementById(AtomString { "prefix"_s });
        m_probes.reserveInitialCapacity(probeCount);
        for (unsigned i = 0; i < probeCount; ++i)
            m_probes.append(document->getElementById(AtomString { makeString("node-"_s, i) }));
    }

    size_t sheetBytes() const { return m_sheetText.sizeInBytes(); }

    uint64_t runPass(unsigned pass)
    {
        Ref document = m_page.document();
        Ref window = *document->window();

        // Toggle media on the first <style> element so Style::Scope rebuilds RuleSet and RuleFeatureSet
        // across the pre-parsed rules of #main without re-parsing #main's CSS text.
        m_prefixStyle->setAttribute(AtomString { "media"_s }, AtomString { "print"_s });
        document->updateStyleIfNeeded();
        m_prefixStyle->setAttribute(AtomString { "media"_s }, AtomString { "all"_s });
        document->updateStyleIfNeeded();
        UNUSED_PARAM(pass);

        ByteChecksum checksum;
        for (auto& probe : m_probes) {
            Ref style = window->getComputedStyle(*probe, String { });
            addPropertyValue(checksum, style, "z-index"_s);
        }
        return checksum.value;
    }

    static constexpr unsigned probeCount = 32;

private:
    TestPageHarness m_page;
    String m_sheetText;
    RefPtr<Element> m_prefixStyle;
    Vector<RefPtr<Element>> m_probes;
};

// MARK: - ResolveRealisticPage.

static String generateRealisticPageCSS()
{
    StringBuilder css;
    css.append(":root.theme-a { --base-z: 10; } :root.theme-b { --base-z: 10; }\n"_s);
    for (unsigned g = 0; g < 100; ++g) {
        css.append(".sec-"_s, g % 16, " .card-"_s, g % 32, " { z-index: "_s, (g % 40) + 1, "; }\n"_s);
        css.append("html.theme-a .sec-"_s, g % 16, " > .grid > .card-"_s, g % 32, "[data-tier=\""_s, g % 4, "\"] .title { z-index: "_s, (g % 60) + 50, "; }\n"_s);
        css.append("html.theme-b .sec-"_s, g % 16, " > .grid > .card-"_s, g % 32, "[data-tier=\""_s, g % 4, "\"] .title { z-index: "_s, (g % 60) + 50, "; }\n"_s);
        css.append(".nav-list > li.item-"_s, g % 12, " > a[href^=\"/p/\"]:not(.muted) { z-index: "_s, (g % 25) + 120, "; }\n"_s);
        css.append(".card-"_s, g % 32, ".featured > .meta > span.tag-"_s, g % 8, " { z-index: "_s, (g % 35) + 160, "; }\n"_s);
        css.append(".card-"_s, g % 32, " .actions > button.primary:not([disabled]) { z-index: "_s, (g % 20) + 200, "; }\n"_s);
        css.append("#item-"_s, g * 6, " { z-index: "_s, (g % 90) + 250, "; }\n"_s);
    }
    return css.toString();
}

class RealisticPageResolveFixture {
public:
    explicit RealisticPageResolveFixture(bool enableSelectorJIT)
        : m_page(TestPageHarness::create({ .configureSettings = [enableSelectorJIT](Settings& settings) {
#if ENABLE(CSS_SELECTOR_JIT)
            settings.setCSSSelectorJITCompilerEnabled(enableSelectorJIT);
#else
            UNUSED_PARAM(enableSelectorJIT);
            UNUSED_PARAM(settings);
#endif
        } }))
    {
        String css = generateRealisticPageCSS();
        StringBuilder html;
        html.append("<!DOCTYPE html><html id=\"root\" class=\"theme-a\"><head><style>"_s, css, "</style></head><body>"_s);
        html.append("<header><ul class=\"nav-list\">"_s);
        for (unsigned n = 0; n < 24; ++n)
            html.append("<li class=\"item-"_s, n % 12, "\"><a id=\"nav-"_s, n, "\" href=\"/p/"_s, n, "\" class=\""_s, (!(n % 4) ? "muted"_s : "link"_s), "\">N</a></li>"_s);
        html.append("</ul></header><main>"_s);

        unsigned idCounter = 0;
        for (unsigned s = 0; s < 16; ++s) {
            html.append("<section class=\"sec-"_s, s, "\"><div class=\"grid\">"_s);
            for (unsigned c = 0; c < 8; ++c) {
                unsigned idx = s * 8 + c;
                unsigned cardId = idCounter++;
                unsigned titleId = idCounter++;
                unsigned metaId = idCounter++;
                unsigned tagId = idCounter++;
                unsigned actionsId = idCounter++;
                unsigned buttonId = idCounter++;
                html.append("<article id=\"item-"_s, cardId, "\" class=\"card-"_s, idx % 32, (!(idx % 3) ? " featured"_s : ""_s), "\" data-tier=\""_s, idx % 4, "\">"_s);
                html.append("<h2 id=\"item-"_s, titleId, "\" class=\"title\">T</h2>"_s);
                html.append("<div id=\"item-"_s, metaId, "\" class=\"meta\"><span id=\"item-"_s, tagId, "\" class=\"tag-"_s, idx % 8, "\">M</span></div>"_s);
                html.append("<div id=\"item-"_s, actionsId, "\" class=\"actions\"><button id=\"item-"_s, buttonId, "\" class=\"primary\""_s, (!(idx % 5) ? " disabled"_s : ""_s), ">B</button></div>"_s);
                html.append("</article>"_s);
            }
            html.append("</div></section>"_s);
        }
        html.append("</main></body></html>"_s);

        String fullHTML = html.toString();
        m_totalBytes = fullHTML.sizeInBytes();
        m_page.loadHTML(fullHTML);

        Ref document = m_page.document();
        m_root = document->getElementById(AtomString { "root"_s });
        m_targets.reserveInitialCapacity(idCounter);
        for (unsigned i = 0; i < idCounter; ++i)
            m_targets.append(document->getElementById(AtomString { makeString("item-"_s, i) }));
    }

    size_t totalBytes() const { return m_totalBytes; }

    uint64_t runPass(unsigned pass)
    {
        Ref document = m_page.document();
        Ref window = *document->window();

        m_root->setAttribute(AtomString { "class"_s }, AtomString { (pass % 2) ? "theme-b"_s : "theme-a"_s });
        document->scheduleFullStyleRebuild();
        document->updateStyleIfNeeded();

        ByteChecksum checksum;
        for (auto& element : m_targets) {
            Ref style = window->getComputedStyle(*element, String { });
            addPropertyValue(checksum, style, "z-index"_s);
        }
        return checksum.value;
    }

private:
    TestPageHarness m_page;
    size_t m_totalBytes { 0 };
    RefPtr<Element> m_root;
    Vector<RefPtr<Element>> m_targets;
};

// MARK: - MatchComplexSelectors.

class ComplexSelectorMatchFixture {
public:
    ComplexSelectorMatchFixture()
        : m_page(TestPageHarness::create())
    {
        StringBuilder html;
        html.append("<!DOCTYPE html><html lang=\"en-US\" dir=\"ltr\"><head><style>"_s);
        html.append("@scope (.scope-card) to (.scope-donut) {\n"_s);
        html.append("  :scope { z-index: 5; }\n"_s);
        html.append("  .slot-body:has(> .chip.hot):not(.muted) { z-index: 42; }\n"_s);
        html.append("  .row:nth-child(2n+1 of .row.visible) { z-index: 77; }\n"_s);
        html.append("}\n"_s);
        html.append(".scope-card:has(+ .scope-card[data-ready=\"true\"]) > .hdr { z-index: 91; }\n"_s);
        html.append(":is(.scope-card, .panel):where([data-kind^=\"item-\" i]) .leaf:empty { z-index: 113; }\n"_s);
        html.append("</style></head><body><main id=\"board\">"_s);

        for (unsigned c = 0; c < 48; ++c) {
            html.append("<section id=\"card-"_s, c, "\" class=\"scope-card\" data-kind=\"Item-"_s, c % 6, "\" data-ready=\""_s, (!(c % 3) ? "true"_s : "false"_s), "\">"_s);
            html.append("<header id=\"hdr-"_s, c, "\" class=\"hdr\"></header>"_s);
            html.append("<div id=\"body-"_s, c, "\" class=\"slot-body"_s, (!(c % 5) ? " muted"_s : ""_s), "\">"_s);
            html.append("<span class=\"chip"_s, (!(c % 2) ? " hot"_s : ""_s), "\">x</span>"_s);
            for (unsigned r = 0; r < 4; ++r)
                html.append("<div id=\"row-"_s, c * 4 + r, "\" class=\"row"_s, (!((c + r) % 2) ? " visible"_s : ""_s), "\"><i class=\"leaf\">"_s, (r % 2 ? "t"_s : ""_s), "</i></div>"_s);
            html.append("<div class=\"scope-donut\"><div class=\"slot-body\"><span class=\"chip hot\">y</span><div class=\"row visible\"></div></div></div>"_s);
            html.append("</div></section>"_s);
        }
        html.append("</main></body></html>"_s);

        String fullHTML = html.toString();
        m_bytes = fullHTML.sizeInBytes();
        m_page.loadHTML(fullHTML);

        Ref document = m_page.document();
        for (unsigned c = 0; c < 48; ++c) {
            m_cards.append(document->getElementById(AtomString { makeString("card-"_s, c) }));
            m_bodies.append(document->getElementById(AtomString { makeString("body-"_s, c) }));
            m_rows.append(document->getElementById(AtomString { makeString("row-"_s, c * 4 + (c % 4)) }));
        }
    }

    size_t bytes() const { return m_bytes; }

    uint64_t runPass(unsigned pass)
    {
        static constexpr std::array<ASCIILiteral, 12> queries {
            ASCIILiteral { ".scope-card:has(> .slot-body > .chip.hot):not([data-ready=\"false\"])"_s },
            ASCIILiteral { ".slot-body > .row:nth-child(2n+1 of .row.visible)"_s },
            ASCIILiteral { ":is(section, article)[data-kind^=\"item-\" i]:has(+ section[data-ready=\"true\"])"_s },
            ASCIILiteral { ":lang(en) .scope-card:dir(ltr) .leaf:empty"_s },
            ASCIILiteral { ".scope-card > .slot-body:not(.muted):has(.row.visible > .leaf:empty)"_s },
            ASCIILiteral { ":where(#board) > section:nth-last-child(3n+1 of .scope-card[data-ready=\"true\"])"_s },
            ASCIILiteral { ".scope-donut .slot-body:has(> .chip.hot)"_s },
            ASCIILiteral { "section:has(.scope-donut .row.visible) > header.hdr"_s },
            ASCIILiteral { ".row.visible:has(+ .row:not(.visible))"_s },
            ASCIILiteral { ".row:not(:has(> .leaf:empty))"_s },
            ASCIILiteral { ":is(.hdr, .slot-body):is(:first-child, :nth-child(2))"_s },
            ASCIILiteral { "section[data-kind$=\"-2\" i] .row:nth-of-type(even)"_s },
        };

        Ref document = m_page.document();
        Ref window = *document->window();
        document->updateStyleIfNeeded();

        ByteChecksum checksum;
        uint64_t queryAcc = 0;
        for (size_t step = 0; step < queries.size(); ++step) {
            size_t qi = (step + pass) % queries.size();
            ByteChecksum qHash;
            qHash.add(qi);
            auto listOrException = document->querySelectorAll(queries[qi]);
            if (!listOrException.hasException()) {
                Ref list = listOrException.releaseReturnValue();
                qHash.add(list->length());
            }
            for (size_t i = 0; i < m_rows.size(); i += 3) {
                auto matchRes = m_rows[i]->matches(queries[qi]);
                qHash.add(!matchRes.hasException() && matchRes.releaseReturnValue());
                auto closestRes = m_rows[i]->closest(queries[0]);
                qHash.add(!closestRes.hasException() && !!closestRes.releaseReturnValue());
            }
            queryAcc += qHash.value;
        }
        checksum.add(queryAcc);

        for (size_t i = 0; i < m_bodies.size(); ++i) {
            Ref style = window->getComputedStyle(*m_bodies[i], String { });
            addPropertyValue(checksum, style, "z-index"_s);
            Ref cardStyle = window->getComputedStyle(*m_cards[i], String { });
            addPropertyValue(checksum, cardStyle, "z-index"_s);
        }
        return checksum.value;
    }

private:
    TestPageHarness m_page;
    size_t m_bytes { 0 };
    Vector<RefPtr<Element>> m_cards;
    Vector<RefPtr<Element>> m_bodies;
    Vector<RefPtr<Element>> m_rows;
};

// MARK: - MatchShadowDOM.

class ShadowDOMMatchFixture {
public:
    ShadowDOMMatchFixture()
        : m_page(TestPageHarness::create())
    {
        ASCIILiteral shadowCSS =
            ":host { display: block; z-index: 10; }\n"
            ":host(.featured) { z-index: 20; }\n"
            ":host([data-tone=\"accent\"]) .frame { z-index: 45; }\n"
            "::slotted(.slot-item.primary) { z-index: 71; }\n"
            "::slotted([slot=\"title\"]) { order: 3; }\n"
            "::slotted(.slot-copy) { z-index: 82; }\n"_s;

        ASCIILiteral innerShadowCSS =
            ":host { display: inline-block; }\n"
            "[part=\"badge\"] { z-index: 55; }\n"_s;

        StringBuilder html;
        html.append("<!DOCTYPE html><html><head><style>"_s);
        html.append(".host-shell::part(header) { z-index: 31; }\n"_s);
        html.append(".host-shell.featured::part(header) { z-index: 62; }\n"_s);
        html.append(".host-shell[data-tone=\"accent\"]::part(action) { z-index: 93; }\n"_s);
        html.append(".host-shell::part(forwarded-badge) { z-index: 124; }\n"_s);
        html.append("</style></head><body><div id=\"stage\">"_s);
        for (unsigned i = 0; i < hostCount; ++i) {
            html.append("<div id=\"host-"_s, i, "\" class=\"host-shell"_s, (!(i % 2) ? " featured"_s : ""_s), "\" data-tone=\""_s, (!(i % 3) ? "accent"_s : "neutral"_s), "\">"_s);
            html.append("<template shadowrootmode=\""_s, (!(i % 2) ? "open"_s : "closed"_s), "\"><style>"_s, shadowCSS, "</style>"_s);
            html.append("<div><div id=\"hdr\" class=\"frame\" part=\"header\"><slot name=\"title\"></slot></div>"_s);
            html.append("<div class=\"content\"><slot></slot><button id=\"act\" part=\"action\">Go</button>"_s);
            html.append("<div id=\"inner-host\" exportparts=\"badge: forwarded-badge\">"_s);
            html.append("<template shadowrootmode=\"open\"><style>"_s, innerShadowCSS, "</style><span id=\"bdg\" part=\"badge\"></span></template>"_s);
            html.append("</div></div></div></template>"_s);
            html.append("<span id=\"slot-title-"_s, i, "\" slot=\"title\" class=\"slot-item"_s, (!(i % 2) ? " primary"_s : ""_s), "\">Title</span>"_s);
            html.append("<em id=\"slot-body-"_s, i, "\" class=\"slot-copy\">Copy</em>"_s);
            html.append("</div>"_s);
        }
        html.append("</div></body></html>"_s);

        String fullHTML = html.toString();
        m_bytes = fullHTML.sizeInBytes();
        m_page.loadHTML(fullHTML);

        Ref document = m_page.document();
        for (unsigned i = 0; i < hostCount; ++i) {
            RefPtr host = document->getElementById(AtomString { makeString("host-"_s, i) });
            RELEASE_ASSERT(host);
            m_hosts.append(host);
            m_slottedTitles.append(document->getElementById(AtomString { makeString("slot-title-"_s, i) }));

            RefPtr shadowRoot = host->shadowRoot();
            RELEASE_ASSERT(shadowRoot);
            m_shadowRoots.append(shadowRoot);

            RefPtr hdr = shadowRoot->getElementById(AtomString { "hdr"_s });
            RefPtr act = shadowRoot->getElementById(AtomString { "act"_s });
            RefPtr innerHost = shadowRoot->getElementById(AtomString { "inner-host"_s });
            RELEASE_ASSERT(hdr && act && innerHost);
            m_partHeaders.append(hdr);
            m_partActions.append(act);

            RefPtr innerShadow = innerHost->shadowRoot();
            RELEASE_ASSERT(innerShadow);
            RefPtr badge = innerShadow->getElementById(AtomString { "bdg"_s });
            RELEASE_ASSERT(badge);
            m_exportedBadges.append(badge);
        }
    }

    size_t bytes() const { return m_bytes; }

    uint64_t runPass(unsigned pass)
    {
        Ref document = m_page.document();
        Ref window = *document->window();

        for (unsigned i = 0; i < hostCount; i += 4) {
            m_hosts[i]->classList().toggle(AtomString { "featured"_s }, std::nullopt);
            m_slottedTitles[i]->classList().toggle(AtomString { "primary"_s }, std::nullopt);
        }
        document->updateStyleIfNeeded();
        for (unsigned i = 0; i < hostCount; i += 4) {
            m_hosts[i]->classList().toggle(AtomString { "featured"_s }, std::nullopt);
            m_slottedTitles[i]->classList().toggle(AtomString { "primary"_s }, std::nullopt);
        }
        document->updateStyleIfNeeded();
        UNUSED_PARAM(pass);

        ByteChecksum checksum;
        for (unsigned i = 0; i < hostCount; ++i) {
            Ref hostStyle = window->getComputedStyle(*m_hosts[i], String { });
            addPropertyValue(checksum, hostStyle, "z-index"_s);
            Ref slotStyle = window->getComputedStyle(*m_slottedTitles[i], String { });
            addPropertyValue(checksum, slotStyle, "z-index"_s);
            Ref hdrStyle = window->getComputedStyle(*m_partHeaders[i], String { });
            addPropertyValue(checksum, hdrStyle, "z-index"_s);
            Ref actStyle = window->getComputedStyle(*m_partActions[i], String { });
            addPropertyValue(checksum, actStyle, "z-index"_s);
            Ref badgeStyle = window->getComputedStyle(*m_exportedBadges[i], String { });
            addPropertyValue(checksum, badgeStyle, "z-index"_s);

            auto qsa = m_shadowRoots[i]->querySelectorAll("[part]"_s);
            if (!qsa.hasException())
                checksum.add(qsa.releaseReturnValue()->length());
        }
        return checksum.value;
    }

    static constexpr unsigned hostCount = 48;

private:
    TestPageHarness m_page;
    size_t m_bytes { 0 };
    Vector<RefPtr<Element>> m_hosts;
    Vector<RefPtr<ShadowRoot>> m_shadowRoots;
    Vector<RefPtr<Element>> m_slottedTitles;
    Vector<RefPtr<Element>> m_partHeaders;
    Vector<RefPtr<Element>> m_partActions;
    Vector<RefPtr<Element>> m_exportedBadges;
};

// MARK: - InvalidateClassAndAttribute.

class InvalidateClassAttributeFixture {
public:
    InvalidateClassAttributeFixture()
        : m_page(TestPageHarness::create())
    {
        StringBuilder html;
        html.append("<!DOCTYPE html><html><head><style>"_s);
        for (unsigned g = 0; g < 64; ++g) {
            html.append(".branch-"_s, g % 16, ".expanded .leaf-"_s, g % 8, " { z-index: "_s, g + 10, "; }\n"_s);
            html.append("[data-mode=\"m"_s, g % 8, "\"] > .row + .row .cell { z-index: "_s, g + 100, "; }\n"_s);
            html.append("#focus-slot-"_s, g, ":focus ~ .focus-indicator { z-index: "_s, g + 200, "; }\n"_s);
            html.append(".tray-"_s, g % 16, ":empty { z-index: 333; }\n"_s);
            html.append(".list-"_s, g % 16, " > span:first-child { z-index: 411; }\n"_s);
            html.append(".list-"_s, g % 16, " > span:last-child { z-index: 422; }\n"_s);
        }
        html.append("</style></head><body><div id=\"tree\">"_s);

        for (unsigned b = 0; b < branchCount; ++b) {
            html.append("<section id=\"br-"_s, b, "\" class=\"branch-"_s, b % 16, "\" data-mode=\"m0\">"_s);
            html.append("<div class=\"row\"><span id=\"leaf-"_s, b, "\" class=\"leaf-"_s, b % 8, "\">L</span></div>"_s);
            html.append("<div class=\"row\"><span id=\"cell-"_s, b, "\" class=\"cell\">C</span></div>"_s);
            html.append("<button id=\"focus-slot-"_s, b, "\" tabindex=\"0\">F</button><i id=\"ind-"_s, b, "\" class=\"focus-indicator\"></i>"_s);
            html.append("<div id=\"tray-"_s, b, "\" class=\"tray-"_s, b % 16, "\"></div>"_s);
            html.append("<div id=\"list-"_s, b, "\" class=\"list-"_s, b % 16, "\"><span id=\"fc-"_s, b, "\">1</span><span id=\"lc-"_s, b, "\">2</span></div>"_s);
            html.append("</section>"_s);
        }
        html.append("</div></body></html>"_s);

        String fullHTML = html.toString();
        m_bytes = fullHTML.sizeInBytes();
        m_page.loadHTML(fullHTML);

        Ref document = m_page.document();
        for (unsigned b = 0; b < branchCount; ++b) {
            m_branches.append(document->getElementById(AtomString { makeString("br-"_s, b) }));
            m_leaves.append(document->getElementById(AtomString { makeString("leaf-"_s, b) }));
            m_cells.append(document->getElementById(AtomString { makeString("cell-"_s, b) }));
            m_focusButtons.append(document->getElementById(AtomString { makeString("focus-slot-"_s, b) }));
            m_indicators.append(document->getElementById(AtomString { makeString("ind-"_s, b) }));
            m_trays.append(document->getElementById(AtomString { makeString("tray-"_s, b) }));
            m_lists.append(document->getElementById(AtomString { makeString("list-"_s, b) }));
        }
        document->updateStyleIfNeeded();
    }

    size_t bytes() const { return m_bytes; }

    uint64_t runPass(unsigned pass)
    {
        Ref document = m_page.document();
        Ref window = *document->window();
        ByteChecksum checksum;
        UNUSED_PARAM(pass);

        for (unsigned b = 0; b < branchCount; b += 2)
            m_branches[b]->classList().toggle(AtomString { "expanded"_s }, true);
        document->updateStyleIfNeeded();
        for (unsigned b = 0; b < branchCount; b += 4) {
            Ref style = window->getComputedStyle(*m_leaves[b], String { });
            addPropertyValue(checksum, style, "z-index"_s);
        }

        for (unsigned b = 0; b < branchCount; b += 3)
            m_branches[b]->setAttribute(AtomString { "data-mode"_s }, AtomString { makeString('m', b % 8) });
        document->updateStyleIfNeeded();
        for (unsigned b = 0; b < branchCount; b += 4) {
            Ref style = window->getComputedStyle(*m_cells[b], String { });
            addPropertyValue(checksum, style, "z-index"_s);
        }

        document->setFocusedElement(m_focusButtons[0].get());
        m_focusButtons[1]->setAttribute(AtomString { "id"_s }, AtomString { "focus-slot-renamed"_s });
        document->updateStyleIfNeeded();
        {
            Ref indStyle = window->getComputedStyle(*m_indicators[0], String { });
            addPropertyValue(checksum, indStyle, "z-index"_s);
        }

        Ref transient = document->createElementForBindings(AtomString { "span"_s }).releaseReturnValue();
        m_trays[0]->appendChild(transient);
        Ref tail = document->createElementForBindings(AtomString { "span"_s }).releaseReturnValue();
        m_lists[0]->appendChild(tail);
        document->updateStyleIfNeeded();
        {
            Ref trayStyle = window->getComputedStyle(*m_trays[0], String { });
            addPropertyValue(checksum, trayStyle, "z-index"_s);
            Ref tailStyle = window->getComputedStyle(tail, String { });
            addPropertyValue(checksum, tailStyle, "z-index"_s);
        }

        transient->remove();
        tail->remove();
        m_focusButtons[1]->setAttribute(AtomString { "id"_s }, AtomString { "focus-slot-1"_s });
        document->setFocusedElement(nullptr);
        for (unsigned b = 0; b < branchCount; b += 3)
            m_branches[b]->setAttribute(AtomString { "data-mode"_s }, AtomString { "m0"_s });
        for (unsigned b = 0; b < branchCount; b += 2)
            m_branches[b]->classList().toggle(AtomString { "expanded"_s }, false);
        document->updateStyleIfNeeded();

        return checksum.value;
    }

    static constexpr unsigned branchCount = 64;

private:
    TestPageHarness m_page;
    size_t m_bytes { 0 };
    Vector<RefPtr<Element>> m_branches;
    Vector<RefPtr<Element>> m_leaves;
    Vector<RefPtr<Element>> m_cells;
    Vector<RefPtr<Element>> m_focusButtons;
    Vector<RefPtr<Element>> m_indicators;
    Vector<RefPtr<Element>> m_trays;
    Vector<RefPtr<Element>> m_lists;
};

// MARK: - InvalidateHas.

class InvalidateHasFixture {
public:
    InvalidateHasFixture()
        : m_page(TestPageHarness::create())
    {
        StringBuilder html;
        html.append("<!DOCTYPE html><html><head><style>"_s);
        html.append(".card:has(> .hdr .pill.on) { z-index: 21; }\n"_s);
        html.append(".card:has(.deep [data-flag=\"1\"]) > .summary { z-index: 42; }\n"_s);
        html.append(".card:has(+ .peer.ready) { order: 7; }\n"_s);
        html.append(".card:has(~ .sentinel.armed) .footer { z-index: 63; }\n"_s);
        html.append(".card:not(:has(.blocker)) .cta { z-index: 84; }\n"_s);
        html.append(".card:has(:is(.tag-a, .tag-b):not(.suppressed)) { opacity: 1; }\n"_s);
        html.append("</style></head><body><div id=\"feed\">"_s);

        for (unsigned i = 0; i < cardCount; ++i) {
            html.append("<article id=\"hc-"_s, i, "\" class=\"card\">"_s);
            html.append("<div class=\"hdr\"><span id=\"pill-"_s, i, "\" class=\"pill\">P</span></div>"_s);
            html.append("<div class=\"deep\"><div><b id=\"flag-"_s, i, "\" data-flag=\"0\">D</b><u class=\"tag-a suppressed\">T</u></div></div>"_s);
            html.append("<div id=\"sum-"_s, i, "\" class=\"summary\">S</div>"_s);
            html.append("<div id=\"ftr-"_s, i, "\" class=\"footer\"><button id=\"cta-"_s, i, "\" class=\"cta\">Go</button></div>"_s);
            html.append("</article>"_s);
            html.append("<aside id=\"peer-"_s, i, "\" class=\"peer\"></aside>"_s);
        }
        html.append("<div id=\"sentinel\" class=\"sentinel\"></div>"_s);
        html.append("</div></body></html>"_s);

        String fullHTML = html.toString();
        m_bytes = fullHTML.sizeInBytes();
        m_page.loadHTML(fullHTML);

        Ref document = m_page.document();
        m_sentinel = document->getElementById(AtomString { "sentinel"_s });
        for (unsigned i = 0; i < cardCount; ++i) {
            m_cards.append(document->getElementById(AtomString { makeString("hc-"_s, i) }));
            m_pills.append(document->getElementById(AtomString { makeString("pill-"_s, i) }));
            m_flags.append(document->getElementById(AtomString { makeString("flag-"_s, i) }));
            m_summaries.append(document->getElementById(AtomString { makeString("sum-"_s, i) }));
            m_footers.append(document->getElementById(AtomString { makeString("ftr-"_s, i) }));
            m_ctas.append(document->getElementById(AtomString { makeString("cta-"_s, i) }));
            m_peers.append(document->getElementById(AtomString { makeString("peer-"_s, i) }));
        }
        document->updateStyleIfNeeded();
    }

    size_t bytes() const { return m_bytes; }

    uint64_t runPass(unsigned pass)
    {
        Ref document = m_page.document();
        Ref window = *document->window();
        ByteChecksum checksum;
        UNUSED_PARAM(pass);

        for (unsigned i = 0; i < cardCount; i += 3) {
            m_pills[i]->classList().toggle(AtomString { "on"_s }, true);
            m_flags[i]->setAttribute(AtomString { "data-flag"_s }, AtomString { "1"_s });
        }
        document->updateStyleIfNeeded();
        for (unsigned i = 0; i < cardCount; i += 6) {
            Ref cardStyle = window->getComputedStyle(*m_cards[i], String { });
            addPropertyValue(checksum, cardStyle, "z-index"_s);
            Ref sumStyle = window->getComputedStyle(*m_summaries[i], String { });
            addPropertyValue(checksum, sumStyle, "z-index"_s);
        }

        for (unsigned i = 0; i < cardCount; i += 4)
            m_peers[i]->classList().toggle(AtomString { "ready"_s }, true);
        m_sentinel->classList().toggle(AtomString { "armed"_s }, true);
        Ref blocker = document->createElementForBindings(AtomString { "span"_s }).releaseReturnValue();
        blocker->setAttribute(AtomString { "class"_s }, AtomString { "blocker"_s });
        m_cards[0]->appendChild(blocker);
        document->updateStyleIfNeeded();

        for (unsigned i = 0; i < cardCount; i += 8) {
            Ref cardStyle = window->getComputedStyle(*m_cards[i], String { });
            addPropertyValue(checksum, cardStyle, "order"_s);
            Ref ftrStyle = window->getComputedStyle(*m_footers[i], String { });
            addPropertyValue(checksum, ftrStyle, "z-index"_s);
        }
        {
            Ref ctaStyle = window->getComputedStyle(*m_ctas[0], String { });
            addPropertyValue(checksum, ctaStyle, "z-index"_s);
        }

        blocker->remove();
        m_sentinel->classList().toggle(AtomString { "armed"_s }, false);
        for (unsigned i = 0; i < cardCount; i += 4)
            m_peers[i]->classList().toggle(AtomString { "ready"_s }, false);
        for (unsigned i = 0; i < cardCount; i += 3) {
            m_pills[i]->classList().toggle(AtomString { "on"_s }, false);
            m_flags[i]->setAttribute(AtomString { "data-flag"_s }, AtomString { "0"_s });
        }
        document->updateStyleIfNeeded();
        return checksum.value;
    }

    static constexpr unsigned cardCount = 64;

private:
    TestPageHarness m_page;
    size_t m_bytes { 0 };
    RefPtr<Element> m_sentinel;
    Vector<RefPtr<Element>> m_cards;
    Vector<RefPtr<Element>> m_pills;
    Vector<RefPtr<Element>> m_flags;
    Vector<RefPtr<Element>> m_summaries;
    Vector<RefPtr<Element>> m_footers;
    Vector<RefPtr<Element>> m_ctas;
    Vector<RefPtr<Element>> m_peers;
};

// MARK: - EvaluateMediaQueries.

class MediaQueryEvalFixture {
public:
    MediaQueryEvalFixture()
        : m_page(TestPageHarness::create())
    {
        StringBuilder html;
        html.append("<!DOCTYPE html><html><head><style id=\"mq-sheet\">"_s);
        for (unsigned i = 0; i < ruleGroups; ++i) {
            unsigned minW = 240 + i * 24;
            unsigned maxW = minW + 360;
            html.append("@media screen and (min-width: "_s, minW, "px) and (max-width: "_s, maxW, "px) { #mq-"_s, i, " { z-index: "_s, i + 10, "; } }\n"_s);
            html.append("@media ("_s, minW, "px <= width < "_s, maxW + 120, "px) and (orientation: landscape) { #mq-"_s, i, " { order: "_s, i + 1, "; } }\n"_s);
            html.append("@media screen and (prefers-color-scheme: dark) and (min-resolution: 2dppx) { #mq-"_s, i, " { z-index: "_s, i + 200, "; } }\n"_s);
            html.append("@media print, (not (min-height: 500px)) { #mq-"_s, i, " { order: "_s, i + 300, "; } }\n"_s);
            html.append("@media ((aspect-ratio >= 4 / 3) or (min-width: 1100px)) and (not print) { #mq-"_s, i, " { opacity: 1; } }\n"_s);
        }
        html.append("</style></head><body>"_s);
        for (unsigned i = 0; i < ruleGroups; ++i)
            html.append("<div id=\"mq-"_s, i, "\"></div>"_s);
        html.append("</body></html>"_s);

        String fullHTML = html.toString();
        m_bytes = fullHTML.sizeInBytes();
        m_page.loadHTML(fullHTML);

        Ref document = m_page.document();
        for (unsigned i = 0; i < ruleGroups; ++i)
            m_probes.append(document->getElementById(AtomString { makeString("mq-"_s, i) }));
    }

    size_t bytes() const { return m_bytes; }

    uint64_t runPass(unsigned pass)
    {
        struct ViewportState {
            int width;
            int height;
            float scale;
            UseDarkAppearance dark;
            ASCIILiteral mediaType;
        };
        static constexpr std::array<ViewportState, 5> states { {
            { 360, 740, 2.0f, UseDarkAppearance::No, "screen"_s },
            { 768, 480, 1.0f, UseDarkAppearance::Yes, "screen"_s },
            { 1280, 720, 2.0f, UseDarkAppearance::Yes, "screen"_s },
            { 900, 900, 1.0f, UseDarkAppearance::No, "print"_s },
            { 800, 600, 1.0f, UseDarkAppearance::No, "screen"_s },
        } };

        Ref document = m_page.document();
        Ref window = *document->window();
        RefPtr view = m_page.frame().view();
        ByteChecksum checksum;
        UNUSED_PARAM(pass);

        Ref sheets = document->styleSheets();
        if (RefPtr sheet = dynamicDowncast<CSSStyleSheet>(sheets->item(0))) {
            if (RefPtr rules = sheet->cssRules()) {
                unsigned len = rules->length();
                checksum.add(len);
                for (unsigned i = 0; i < len; i += 5) {
                    if (RefPtr item = rules->item(i)) {
                        if (auto* mediaRule = dynamicDowncast<CSSMediaRule>(*item)) {
                            checksum.add(static_cast<const CSSConditionRule&>(*mediaRule).conditionText());
                            checksum.add(mediaRule->media().mediaText());
                        }
                    }
                }
            }
        }

        for (const auto& state : states) {
            m_page.page().setDeviceScaleFactor(state.scale);
            m_page.page().setUseColorAppearance(state.dark, UseElevatedUserInterfaceLevel::No);
            view->setMediaType(AtomString { state.mediaType });
            view->setFrameRect(IntRect { 0, 0, state.width, state.height });
            document->updateStyleIfNeeded();

            for (unsigned i = 0; i < ruleGroups; i += 2) {
                Ref style = window->getComputedStyle(*m_probes[i], String { });
                addPropertyValue(checksum, style, "z-index"_s);
                addPropertyValue(checksum, style, "order"_s);
            }
        }
        return checksum.value;
    }

    static constexpr unsigned ruleGroups = 32;

private:
    TestPageHarness m_page;
    size_t m_bytes { 0 };
    Vector<RefPtr<Element>> m_probes;
};

// MARK: - EvaluateContainerQueries.

class ContainerQueryEvalFixture {
public:
    ContainerQueryEvalFixture()
        : m_page(TestPageHarness::create())
    {
        StringBuilder html;
        html.append("<!DOCTYPE html><html><head><style id=\"cq-sheet\">"_s);
        html.append(".cq-outer { container: card / size; display: block; width: 320px; height: 240px; --tone: warm; }\n"_s);
        html.append(".cq-inner { container: slotbox / inline-size; display: block; width: 50%; }\n"_s);
        for (unsigned i = 0; i < containerCount; ++i) {
            unsigned threshold = 160 + (i % 12) * 35;
            html.append("@container card (min-width: "_s, threshold, "px) and (max-height: 500px) { #cq-leaf-"_s, i, " { z-index: "_s, i + 10, "; } }\n"_s);
            html.append("@container slotbox ("_s, threshold / 2, "px <= inline-size <= 360px) { #cq-leaf-"_s, i, " { order: "_s, i + 50, "; } }\n"_s);
            html.append("@container card (orientation: landscape) and (aspect-ratio > 1 / 1) { #cq-leaf-"_s, i, " { z-index: "_s, i + 110, "; } }\n"_s);
            html.append("@container style(--tone: cool) { #cq-leaf-"_s, i, " { order: "_s, i + 210, "; } }\n"_s);
            html.append("@container (not (inline-size < 140px)) { #cq-leaf-"_s, i, " { width: 50cqw; } }\n"_s);
        }
        html.append("</style></head><body><div id=\"cq-grid\">"_s);
        for (unsigned i = 0; i < containerCount; ++i) {
            html.append("<div id=\"cq-outer-"_s, i, "\" class=\"cq-outer\">"_s);
            html.append("<div class=\"cq-inner\"><span id=\"cq-leaf-"_s, i, "\" style=\"display:block\"></span></div>"_s);
            html.append("</div>"_s);
        }
        html.append("</div></body></html>"_s);

        String fullHTML = html.toString();
        m_bytes = fullHTML.sizeInBytes();
        m_page.loadHTML(fullHTML);

        Ref document = m_page.document();
        for (unsigned i = 0; i < containerCount; ++i) {
            m_outers.append(downcast<StyledElement>(document->getElementById(AtomString { makeString("cq-outer-"_s, i) })));
            m_leaves.append(document->getElementById(AtomString { makeString("cq-leaf-"_s, i) }));
        }
        document->updateLayout();
    }

    size_t bytes() const { return m_bytes; }

    uint64_t runPass(unsigned pass)
    {
        struct ContainerState {
            ASCIILiteral width;
            ASCIILiteral height;
            ASCIILiteral tone;
        };
        static constexpr std::array<ContainerState, 4> states { {
            { "180px"_s, "260px"_s, "warm"_s },
            { "420px"_s, "220px"_s, "cool"_s },
            { "600px"_s, "360px"_s, "warm"_s },
            { "320px"_s, "240px"_s, "warm"_s },
        } };

        Ref document = m_page.document();
        Ref window = *document->window();
        ByteChecksum checksum;
        UNUSED_PARAM(pass);

        Ref sheets = document->styleSheets();
        if (RefPtr sheet = dynamicDowncast<CSSStyleSheet>(sheets->item(0))) {
            if (RefPtr rules = sheet->cssRules()) {
                unsigned len = rules->length();
                checksum.add(len);
                for (unsigned i = 2; i < len; i += 9) {
                    if (RefPtr item = rules->item(i)) {
                        if (auto* groupingRule = dynamicDowncast<CSSGroupingRule>(*item)) {
                            if (auto* condRule = dynamicDowncast<CSSConditionRule>(*groupingRule))
                                checksum.add(condRule->conditionText());
                        }
                    }
                }
            }
        }

        for (const auto& state : states) {
            for (unsigned i = 0; i < containerCount; ++i) {
                m_outers[i]->setInlineStyleProperty(CSSPropertyID::Width, String { state.width });
                m_outers[i]->setInlineStyleProperty(CSSPropertyID::Height, String { state.height });
                m_outers[i]->setAttribute(AtomString { "style"_s }, AtomString { makeString("width: "_s, state.width, "; height: "_s, state.height, "; --tone: "_s, state.tone, ';') });
            }
            document->updateLayout();

            for (unsigned i = 0; i < containerCount; i += 2) {
                Ref style = window->getComputedStyle(*m_leaves[i], String { });
                addPropertyValue(checksum, style, "z-index"_s);
                addPropertyValue(checksum, style, "order"_s);
                addPropertyValue(checksum, style, "width"_s);
            }
        }
        return checksum.value;
    }

    static constexpr unsigned containerCount = 32;

private:
    TestPageHarness m_page;
    size_t m_bytes { 0 };
    Vector<RefPtr<StyledElement>> m_outers;
    Vector<RefPtr<Element>> m_leaves;
};

// The pass counts make each full benchmark run take roughly a second. Each port records its own expected checksums
// as they are verified on that port.
static constexpr std::optional<uint64_t> platformChecksum(std::optional<uint64_t> cocoa, std::optional<uint64_t> windows, std::optional<uint64_t> gtk)
{
#if PLATFORM(COCOA)
    UNUSED_PARAM(windows);
    UNUSED_PARAM(gtk);
    return cocoa;
#elif OS(WINDOWS)
    UNUSED_PARAM(cocoa);
    UNUSED_PARAM(gtk);
    return windows;
#elif PLATFORM(GTK)
    UNUSED_PARAM(cocoa);
    UNUSED_PARAM(windows);
    return gtk;
#else
    UNUSED_PARAM(cocoa);
    UNUSED_PARAM(windows);
    UNUSED_PARAM(gtk);
    return std::nullopt;
#endif
}

} // namespace SelectorMatchBenchmark

using namespace SelectorMatchBenchmark;

#if PLATFORM(COCOA)
// Empty test used for process start-up overhead calibration on Cocoa.
TEST(SelectorMatchBench, StartUp)
{
}
#endif

TEST(SelectorMatchBench, BuildRuleSetNested)
{
    runBuildRuleSetNested("BuildRuleSetNested"_s, platformChecksum(0x3723969911b4b5afULL, 0x3723969911b4b5afULL, 0x3723969911b4b5afULL), 20);
}

TEST(SelectorMatchBench, SpecificityAndSelectorText)
{
    std::optional<SelectorCorpusFixture> fixture;
    runBenchmarkWithBytes("SpecificityAndSelectorText"_s, 1500, platformChecksum(std::nullopt, std::nullopt, 0x0b971e9c9bef684bULL), [&] {
        fixture.emplace();
    }, [&] {
        return fixture->inputBytes;
    }, [&](unsigned pass) {
        return fixture->runPass(pass);
    });
}

TEST(SelectorMatchBench, BuildRuleSetRealistic)
{
    std::optional<RealisticRuleSetFixture> fixture;
    runBenchmarkWithBytes("BuildRuleSetRealistic"_s, 200, platformChecksum(std::nullopt, std::nullopt, 0xc1d6d5bd5cf38358ULL), [&] {
        fixture.emplace();
    }, [&] {
        return fixture->sheetBytes() * 2;
    }, [&](unsigned pass) {
        return fixture->runPass(pass);
    });
}

TEST(SelectorMatchBench, ResolveRealisticPage)
{
    std::optional<RealisticPageResolveFixture> fixture;
    runBenchmarkWithBytes("ResolveRealisticPage"_s, 550, platformChecksum(std::nullopt, std::nullopt, 0xe14fb99fbbed3272ULL), [&] {
        fixture.emplace(true);
    }, [&] {
        return fixture->totalBytes();
    }, [&](unsigned pass) {
        return fixture->runPass(pass);
    });
}

TEST(SelectorMatchBench, ResolveRealisticPageNoJIT)
{
    std::optional<RealisticPageResolveFixture> fixture;
    runBenchmarkWithBytes("ResolveRealisticPageNoJIT"_s, 550, platformChecksum(std::nullopt, std::nullopt, 0xe14fb99fbbed3272ULL), [&] {
        fixture.emplace(false);
    }, [&] {
        return fixture->totalBytes();
    }, [&](unsigned pass) {
        return fixture->runPass(pass);
    });
}

TEST(SelectorMatchBench, MatchComplexSelectors)
{
    std::optional<ComplexSelectorMatchFixture> fixture;
    runBenchmarkWithBytes("MatchComplexSelectors"_s, 1800, platformChecksum(std::nullopt, std::nullopt, 0x88bde6a67e299fb1ULL), [&] {
        fixture.emplace();
    }, [&] {
        return fixture->bytes();
    }, [&](unsigned pass) {
        return fixture->runPass(pass);
    });
}

TEST(SelectorMatchBench, MatchShadowDOM)
{
    std::optional<ShadowDOMMatchFixture> fixture;
    runBenchmarkWithBytes("MatchShadowDOM"_s, 2000, platformChecksum(std::nullopt, std::nullopt, 0x094edc28a71f6f85ULL), [&] {
        fixture.emplace();
    }, [&] {
        return fixture->bytes();
    }, [&](unsigned pass) {
        return fixture->runPass(pass);
    });
}

TEST(SelectorMatchBench, InvalidateClassAndAttribute)
{
    std::optional<InvalidateClassAttributeFixture> fixture;
    runBenchmarkWithBytes("InvalidateClassAndAttribute"_s, 1200, platformChecksum(std::nullopt, std::nullopt, 0x0c0d50b653f89921ULL), [&] {
        fixture.emplace();
    }, [&] {
        return fixture->bytes();
    }, [&](unsigned pass) {
        return fixture->runPass(pass);
    });
}

TEST(SelectorMatchBench, InvalidateHas)
{
    std::optional<InvalidateHasFixture> fixture;
    runBenchmarkWithBytes("InvalidateHas"_s, 450, platformChecksum(std::nullopt, std::nullopt, 0xf319713235a37795ULL), [&] {
        fixture.emplace();
    }, [&] {
        return fixture->bytes();
    }, [&](unsigned pass) {
        return fixture->runPass(pass);
    });
}

TEST(SelectorMatchBench, EvaluateMediaQueries)
{
    std::optional<MediaQueryEvalFixture> fixture;
    runBenchmarkWithBytes("EvaluateMediaQueries"_s, 1000, platformChecksum(std::nullopt, std::nullopt, 0x1b112f95d1ad2189ULL), [&] {
        fixture.emplace();
    }, [&] {
        return fixture->bytes() * 5;
    }, [&](unsigned pass) {
        return fixture->runPass(pass);
    });
}

TEST(SelectorMatchBench, EvaluateContainerQueries)
{
    std::optional<ContainerQueryEvalFixture> fixture;
    runBenchmarkWithBytes("EvaluateContainerQueries"_s, 250, platformChecksum(std::nullopt, std::nullopt, 0x4f1fcce583d5f6a1ULL), [&] {
        fixture.emplace();
    }, [&] {
        return fixture->bytes() * 4;
    }, [&](unsigned pass) {
        return fixture->runPass(pass);
    });
}

} // namespace TestWebKitAPI
