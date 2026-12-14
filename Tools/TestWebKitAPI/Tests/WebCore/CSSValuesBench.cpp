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
#include <WebCore/CSSColorValue.h>
#include <WebCore/CSSParser.h>
#include <WebCore/CSSParserContext.h>
#include <WebCore/CSSParserFastPaths.h>
#include <WebCore/CSSPropertyNames.h>
#include <WebCore/CSSPropertyParserState.h>
#include <WebCore/CSSSerializationContext.h>
#include <WebCore/CSSStyleDeclaration.h>
#include <WebCore/CSSStyleProperties.h>
#include <WebCore/CSSUnits.h>
#include <WebCore/CSSValue.h>
#include <WebCore/Color.h>
#include <WebCore/Document.h>
#include <WebCore/Element.h>
#include <WebCore/LocalDOMWindow.h>
#include <WebCore/MutableStyleProperties.h>
#include <WebCore/ProcessWarming.h>
#include <WebCore/StyleProperties.h>
#include <WebCore/StylePropertiesInlines.h>
#include <WebCore/StyledElement.h>
#include <cstdio>
#include <cstdlib>
#include <iterator>
#include <span>
#include <wtf/MonotonicTime.h>
#include <wtf/Vector.h>
#include <wtf/text/ASCIILiteral.h>
#include <wtf/text/MakeString.h>
#include <wtf/text/StringBuilder.h>
#include <wtf/text/StringView.h>
#include <wtf/text/WTFString.h>

// Benchmarks the WebCore CSS value, unit, color, gradient, markup, value-pool, and computed-style conversion surface
// through production WebCore entry points (CSSParser::parseDeclarationList, CSSParserFastPaths::maybeParseValue,
// CSSValue::cssText, CSSStyleDeclaration::cssText, Document::updateStyleIfNeeded, and Window::getComputedStyle).
//
// Each test runs one deterministic pass by default and checks a 64-bit FNV-1a checksum of the pass's outputs. With
// WEBKIT_RUN_BENCHMARKS=1, it runs a fixed number of passes calibrated to ~1-2 s and prints:
//     <Shape>: <ms> ms <n> MB/s checksum=<digest>
//
// Every random draw is made in its own statement so inputs do not depend on argument evaluation order.

namespace TestWebKitAPI {

using namespace WebCore;

namespace CSSValuesBenchmark {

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

    void add(const Color& color)
    {
        if (!color.isValid()) {
            add(1ULL << 41);
            return;
        }
        auto srgba = color.toColorTypeLossy<SRGBA<uint8_t>>().resolved();
        add((static_cast<uint64_t>(srgba.red) << 24)
            | (static_cast<uint64_t>(srgba.green) << 16)
            | (static_cast<uint64_t>(srgba.blue) << 8)
            | static_cast<uint64_t>(srgba.alpha));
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

static String make16Bit(const String& string)
{
    Vector<char16_t> characters;
    characters.reserveInitialCapacity(string.length());
    for (unsigned i = 0; i < string.length(); ++i)
        characters.append(string[i]);
    return String(characters.span());
}

static void appendDigits(StringBuilder& builder, Random& random, unsigned count)
{
    for (unsigned i = 0; i < count; ++i)
        builder.append(static_cast<char>('0' + random.below(10)));
}

static void appendNumber(StringBuilder& builder, Random& random, unsigned maxInteger, unsigned maxFractionDigits, bool allowNegative = false)
{
    if (allowNegative && random.percent(25))
        builder.append('-');
    unsigned integer = random.below(maxInteger + 1);
    builder.append(integer);
    unsigned fractionDigits = random.below(maxFractionDigits + 1);
    if (fractionDigits) {
        builder.append('.');
        appendDigits(builder, random, fractionDigits);
    }
}

static void appendHexDigits(StringBuilder& builder, Random& random, unsigned count)
{
    static constexpr char digits[] = "0123456789abcdef";
    for (unsigned i = 0; i < count; ++i)
        builder.append(digits[random.below(16)]);
}

static void appendColorToken(StringBuilder& builder, Random& random)
{
    static constexpr ASCIILiteral namedColors[] = {
        "red"_s, "rebeccapurple"_s, "cornflowerblue"_s, "tomato"_s, "seagreen"_s,
        "gold"_s, "steelblue"_s, "crimson"_s, "indigo"_s, "transparent"_s, "currentcolor"_s,
    };
    unsigned kind = random.below(6);
    if (!kind) {
        builder.append('#');
        appendHexDigits(builder, random, 6);
    } else if (kind == 1) {
        builder.append(random.pick(namedColors));
    } else if (kind == 2) {
        unsigned r = random.below(256);
        unsigned g = random.below(256);
        unsigned b = random.below(256);
        unsigned a = random.below(101);
        builder.append("rgb("_s, r, ' ', g, ' ', b, " / "_s, a, "%)"_s);
    } else if (kind == 3) {
        unsigned h = random.below(360);
        unsigned s = random.below(101);
        unsigned l = random.below(101);
        builder.append("hsl("_s, h, "deg "_s, s, "% "_s, l, "%)"_s);
    } else if (kind == 4) {
        builder.append("oklch("_s);
        appendNumber(builder, random, 0, 2);
        builder.append(' ');
        appendNumber(builder, random, 0, 2);
        unsigned h = random.below(360);
        builder.append(' ', h, "deg)"_s);
    } else {
        builder.append("color(display-p3 "_s);
        appendNumber(builder, random, 0, 2);
        builder.append(' ');
        appendNumber(builder, random, 0, 2);
        builder.append(' ');
        appendNumber(builder, random, 0, 2);
        builder.append(')');
    }
}

static String elementIdentifier(unsigned index)
{
    return makeString('e', index);
}

static Vector<Ref<Element>> elementsOf(TestPageHarness& page, unsigned count)
{
    Vector<Ref<Element>> elements;
    elements.reserveInitialCapacity(count);
    for (unsigned i = 0; i < count; ++i) {
        RefPtr element = page.getElementById(elementIdentifier(i));
        if (!element)
            break;
        elements.append(element.releaseNonNull());
    }
    return elements;
}

static Vector<Ref<CSSStyleDeclaration>> computedStylesOf(TestPageHarness& page, const Vector<Ref<Element>>& elements)
{
    RefPtr window = page.document().window();
    Vector<Ref<CSSStyleDeclaration>> styles;
    styles.reserveInitialCapacity(elements.size());
    for (auto& element : elements)
        styles.append(window->getComputedStyle(element, String { }));
    return styles;
}

static void invalidateAllStyles(Document& document, unsigned pass)
{
    RefPtr root = dynamicDowncast<StyledElement>(document.documentElement());
    root->setInlineStyleProperty(CSSPropertyID::FontSize, pass % 2 ? 17 : 16, CSSUnitType::Px);
}

// MARK: - 1. UnitConversion (CSSPrimitiveValue & CSSUnits conversion across lengths, angles, times, calc)

static constexpr unsigned unitConversionElements = 512;
static constexpr ASCIILiteral unitConversionProperties[] = {
    "width"_s,
    "height"_s,
    "margin-left"_s,
    "padding-top"_s,
    "letter-spacing"_s,
    "text-indent"_s,
    "rotate"_s,
    "transition-duration"_s,
    "animation-delay"_s,
};

static void appendLengthUnitValue(StringBuilder& builder, Random& random)
{
    static constexpr ASCIILiteral absoluteUnits[] = { "px"_s, "cm"_s, "mm"_s, "Q"_s, "in"_s, "pt"_s, "pc"_s };
    static constexpr ASCIILiteral relativeUnits[] = { "em"_s, "rem"_s, "lh"_s, "rlh"_s, "vw"_s, "vh"_s, "vmin"_s, "vmax"_s };
    unsigned kind = random.below(10);
    if (kind < 4) {
        appendNumber(builder, random, 40, 2);
        builder.append(random.pick(absoluteUnits));
    } else if (kind < 7) {
        appendNumber(builder, random, 12, 2);
        builder.append(random.pick(relativeUnits));
    } else {
        builder.append("calc("_s);
        appendNumber(builder, random, 10, 2);
        builder.append(random.pick(absoluteUnits));
        builder.append(random.percent(50) ? " + "_s : " - "_s);
        appendNumber(builder, random, 6, 2);
        builder.append(random.pick(relativeUnits));
        builder.append(" + "_s);
        appendNumber(builder, random, 24, 1);
        builder.append("px)"_s);
    }
}

static void appendAngleUnitValue(StringBuilder& builder, Random& random)
{
    static constexpr ASCIILiteral angleUnits[] = { "deg"_s, "rad"_s, "grad"_s, "turn"_s };
    if (random.percent(65)) {
        appendNumber(builder, random, 360, 2, true);
        builder.append(random.pick(angleUnits));
    } else {
        builder.append("calc("_s);
        appendNumber(builder, random, 180, 1);
        builder.append(random.pick(angleUnits));
        builder.append(" + "_s);
        appendNumber(builder, random, 45, 2);
        builder.append(random.pick(angleUnits));
        builder.append(')');
    }
}

static void appendTimeUnitValue(StringBuilder& builder, Random& random)
{
    static constexpr ASCIILiteral timeUnits[] = { "s"_s, "ms"_s };
    if (random.percent(70)) {
        appendNumber(builder, random, 500, 2);
        builder.append(random.pick(timeUnits));
    } else {
        builder.append("calc("_s);
        appendNumber(builder, random, 3, 2);
        builder.append("s + "_s);
        appendNumber(builder, random, 750, 1);
        builder.append("ms)"_s);
    }
}

static String unitConversionDocument(size_t& valueBytes)
{
    Random random(101);
    StringBuilder html;
    html.append("<!DOCTYPE html><html style='font-size: 16px; line-height: 24px'><body>"_s);
    for (unsigned i = 0; i < unitConversionElements; ++i) {
        unsigned fontSize = 10 + random.below(23);
        unsigned lineHeight = 16 + random.below(25);
        html.append("<div id='"_s, elementIdentifier(i), "' style='font-size: "_s, fontSize, "px; line-height: "_s, lineHeight, "px; "_s);
        for (auto property : unitConversionProperties) {
            html.append(property, ": "_s);
            auto before = html.length();
            if (property == "rotate"_s)
                appendAngleUnitValue(html, random);
            else if (property == "transition-duration"_s || property == "animation-delay"_s)
                appendTimeUnitValue(html, random);
            else
                appendLengthUnitValue(html, random);
            valueBytes += html.length() - before;
            html.append("; "_s);
        }
        html.append("'></div>"_s);
    }
    html.append("</body></html>"_s);
    return html.toString();
}

static void runUnitConversion(ASCIILiteral name, uint64_t expectedChecksum, unsigned passes)
{
    auto page = TestPageHarness::create();
    size_t valueBytes = 0;
    page.loadHTML(unitConversionDocument(valueBytes));
    ASSERT_GT(valueBytes, 0u);
    auto elements = elementsOf(page, unitConversionElements);
    ASSERT_EQ(unitConversionElements, elements.size());
    auto styles = computedStylesOf(page, elements);

    Checksum checksum;
    unsigned nonEmptyValues = 0;
    for (auto& style : styles) {
        for (auto property : unitConversionProperties) {
            auto text = style->getPropertyValue(String { property });
            if (!text.isEmpty())
                ++nonEmptyValues;
            checksum.add(text);
        }
    }
    EXPECT_EQ(unitConversionElements * std::size(unitConversionProperties), nonEmptyValues);
    EXPECT_EQ(expectedChecksum, checksum.value()) << "checksum=" << std::hex << checksum.value();
    if (!runsBenchmarks())
        return;

    Ref document = page.document();
    size_t serializedBytes = 0;
    auto start = MonotonicTime::now();
    for (unsigned pass = 1; pass <= passes; ++pass) {
        invalidateAllStyles(document, pass);
        document->updateStyleIfNeeded();
        for (auto& style : styles) {
            for (auto property : unitConversionProperties)
                serializedBytes += style->getPropertyValue(String { property }).length();
        }
    }
    auto elapsed = MonotonicTime::now() - start;
    EXPECT_GT(serializedBytes, 0u);
    printResult(name, elapsed, static_cast<double>(valueBytes) * passes, checksum.value());
}

// MARK: - 2. SerializeValueLists (CSSValue::cssText on lists, pairs, functions, shapes, grid, filter, var)

static Vector<Ref<CSSValue>> valueListAndFunctionInputs(const CSSParserContext& context)
{
    Random random(202);
    static constexpr unsigned declarationCount = 1024;
    static constexpr ASCIILiteral filters[] = {
        "blur(4px) brightness(1.15) contrast(90%)"_s,
        "drop-shadow(2px 4px 6px rgba(0, 0, 0, 0.35)) grayscale(40%)"_s,
        "hue-rotate(120deg) invert(10%) opacity(85%) saturate(150%) sepia(25%)"_s,
        "blur(1.5px) contrast(120%) drop-shadow(-1px 2px 3px #336699)"_s,
    };
    static constexpr ASCIILiteral clipPaths[] = {
        "inset(10px 20px 30px 40px round 8px)"_s,
        "circle(45% at 50% 50%)"_s,
        "ellipse(40% 25% at 30% 70%)"_s,
        "polygon(0% 0%, 100% 0%, 85% 100%, 15% 100%)"_s,
        "xywh(10px 20px 80% 60% round 12px 4px)"_s,
        "rect(10px 90% 80% 10px round 6px)"_s,
        "path('M 0 0 L 100 0 L 100 100 Z')"_s,
    };
    static constexpr ASCIILiteral gridTemplates[] = {
        "repeat(4, minmax(120px, 1fr)) 200px"_s,
        "[header-start] 1fr [main-start] minmax(0, 65ch) [main-end] 1fr [header-end]"_s,
        "fit-content(300px) repeat(auto-fill, minmax(160px, 1fr))"_s,
        "subgrid [a] [b c] repeat(3, [line])"_s,
    };
    static constexpr ASCIILiteral backgrounds[] = {
        "top 10px left 20px, center, bottom 5% right 15%"_s,
        "0% 0%, 50% 50%, 100% 100%"_s,
        "left 12px bottom 8px, right top"_s,
    };
    static constexpr ASCIILiteral transitions[] = {
        "opacity 250ms ease-in-out 0s, transform 0.35s cubic-bezier(0.2, 0, 0, 1) 50ms, color 150ms linear"_s,
        "background-color 0.2s ease, box-shadow 300ms steps(4, end)"_s,
    };
    static constexpr ASCIILiteral customProps[] = {
        "var(--primary-color, rgb(30, 60, 90))"_s,
        "calc(var(--spacing, 8px) * 2 + 4px)"_s,
    };

    Vector<Ref<CSSValue>> values;
    values.reserveInitialCapacity(declarationCount * 3);
    for (unsigned i = 0; i < declarationCount; ++i) {
        StringBuilder block;
        unsigned family = i % 6;
        if (!family) {
            auto filterValue = random.pick(filters);
            auto clipPathValue = random.pick(clipPaths);
            block.append("filter: "_s, filterValue, "; clip-path: "_s, clipPathValue, ';');
        } else if (family == 1) {
            block.append("grid-template-columns: "_s, random.pick(gridTemplates), "; gap: "_s);
            appendNumber(block, random, 32, 1);
            block.append("px "_s);
            appendNumber(block, random, 24, 1);
            block.append("px;"_s);
        } else if (family == 2) {
            block.append("background-position: "_s, random.pick(backgrounds), "; background-size: cover, contain, "_s);
            appendNumber(block, random, 200, 0);
            block.append("px auto;"_s);
        } else if (family == 3) {
            block.append("transition: "_s, random.pick(transitions), ';');
        } else if (family == 4) {
            block.append("border-radius: "_s);
            appendNumber(block, random, 24, 1);
            block.append("px "_s);
            appendNumber(block, random, 24, 1);
            block.append("px / "_s);
            appendNumber(block, random, 16, 1);
            block.append("px; stroke-dasharray: 4px 2px 8px 3px;"_s);
        } else {
            block.append("color: "_s, random.pick(customProps), "; margin: "_s);
            appendNumber(block, random, 32, 1);
            block.append("px "_s);
            appendNumber(block, random, 16, 1);
            block.append("px "_s);
            appendNumber(block, random, 8, 1);
            block.append("px auto;"_s);
        }

        auto properties = MutableStyleProperties::create();
        CSSParser::parseDeclarationList(properties, block.toString(), context);
        unsigned count = properties->propertyCount();
        for (unsigned j = 0; j < count; ++j) {
            if (RefPtr value = properties->propertyAt(j).value())
                values.append(value.releaseNonNull());
        }
    }
    return values;
}

static void runSerializeValues(ASCIILiteral name, const Vector<Ref<CSSValue>>& values, uint64_t expectedChecksum, unsigned passes)
{
    ASSERT_GT(values.size(), 0u);
    auto& serialization = CSS::defaultSerializationContext();
    Checksum checksum;
    size_t onePassBytes = 0;
    for (auto& value : values) {
        auto text = value->cssText(serialization);
        onePassBytes += text.length();
        checksum.add(text);
    }
    ASSERT_GT(onePassBytes, 0u);
    EXPECT_EQ(expectedChecksum, checksum.value()) << "checksum=" << std::hex << checksum.value();
    if (!runsBenchmarks())
        return;

    size_t totalBytes = 0;
    auto start = MonotonicTime::now();
    for (unsigned pass = 0; pass < passes; ++pass) {
        for (auto& value : values)
            totalBytes += value->cssText(serialization).length();
    }
    auto elapsed = MonotonicTime::now() - start;
    EXPECT_EQ(onePassBytes * passes, totalBytes);
    printResult(name, elapsed, static_cast<double>(totalBytes), checksum.value());
}

// MARK: - 3. SerializeShadowsAndTransforms (CSSShadowValue & CSSTransformListValue)

static Vector<Ref<CSSValue>> shadowAndTransformInputs(const CSSParserContext& context)
{
    Random random(303);
    static constexpr unsigned declarationCount = 1024;
    Vector<Ref<CSSValue>> values;
    values.reserveInitialCapacity(declarationCount * 3);

    for (unsigned i = 0; i < declarationCount; ++i) {
        StringBuilder block;

        // Multi-layer box-shadow.
        block.append("box-shadow: "_s);
        unsigned shadowLayers = 1 + random.below(3);
        for (unsigned layer = 0; layer < shadowLayers; ++layer) {
            if (layer)
                block.append(", "_s);
            if (random.percent(30))
                block.append("inset "_s);
            appendNumber(block, random, 16, 1, true);
            block.append("px "_s);
            appendNumber(block, random, 16, 1, true);
            block.append("px "_s);
            appendNumber(block, random, 24, 1);
            block.append("px "_s);
            if (random.percent(60)) {
                appendNumber(block, random, 8, 1, true);
                block.append("px "_s);
            }
            appendColorToken(block, random);
        }

        // text-shadow.
        block.append("; text-shadow: "_s);
        appendNumber(block, random, 8, 1, true);
        block.append("px "_s);
        appendNumber(block, random, 8, 1, true);
        block.append("px "_s);
        appendNumber(block, random, 12, 1);
        block.append("px "_s);
        appendColorToken(block, random);

        // Multi-function transform list.
        block.append("; transform: "_s);
        unsigned fnCount = 2 + random.below(4);
        for (unsigned f = 0; f < fnCount; ++f) {
            if (f)
                block.append(' ');
            unsigned fn = random.below(9);
            if (!fn) {
                block.append("translate("_s);
                appendNumber(block, random, 100, 1, true);
                block.append("px, "_s);
                appendNumber(block, random, 50, 1, true);
                block.append("%)"_s);
            } else if (fn == 1) {
                block.append("translate3d("_s);
                appendNumber(block, random, 80, 1, true);
                block.append("px, "_s);
                appendNumber(block, random, 80, 1, true);
                block.append("px, "_s);
                appendNumber(block, random, 40, 1, true);
                block.append("px)"_s);
            } else if (fn == 2) {
                block.append("scale("_s);
                appendNumber(block, random, 2, 2);
                block.append(", "_s);
                appendNumber(block, random, 2, 2);
                block.append(')');
            } else if (fn == 3) {
                block.append("scale3d("_s);
                appendNumber(block, random, 2, 2);
                block.append(", "_s);
                appendNumber(block, random, 2, 2);
                block.append(", "_s);
                appendNumber(block, random, 2, 2);
                block.append(')');
            } else if (fn == 4) {
                block.append("rotate("_s);
                appendNumber(block, random, 360, 1, true);
                block.append("deg)"_s);
            } else if (fn == 5) {
                block.append("rotate3d(0, 1, 0, "_s);
                appendNumber(block, random, 180, 1, true);
                block.append("deg)"_s);
            } else if (fn == 6) {
                block.append("skew("_s);
                appendNumber(block, random, 30, 1, true);
                block.append("deg, "_s);
                appendNumber(block, random, 30, 1, true);
                block.append("deg)"_s);
            } else if (fn == 7) {
                block.append("perspective("_s);
                unsigned p = 200 + random.below(800);
                block.append(p, "px)"_s);
            } else {
                block.append("matrix(1, 0.1, -0.1, 1, "_s);
                appendNumber(block, random, 50, 1, true);
                block.append(", "_s);
                appendNumber(block, random, 50, 1, true);
                block.append(')');
            }
        }
        block.append(';');

        auto properties = MutableStyleProperties::create();
        CSSParser::parseDeclarationList(properties, block.toString(), context);
        unsigned count = properties->propertyCount();
        for (unsigned j = 0; j < count; ++j) {
            if (RefPtr value = properties->propertyAt(j).value())
                values.append(value.releaseNonNull());
        }
    }
    return values;
}

// MARK: - 4. ColorsAndColorMix (CSSColor & CSSColorMix parsing and serialization)

static Vector<String> colorAndColorMixInputs()
{
    Random random(404);
    static constexpr unsigned inputCount = 2048;
    static constexpr ASCIILiteral interpolationSpaces[] = {
        "in srgb"_s,
        "in srgb-linear"_s,
        "in lab"_s,
        "in oklab"_s,
        "in hsl shorter hue"_s,
        "in hsl longer hue"_s,
        "in hwb increasing hue"_s,
        "in lch decreasing hue"_s,
        "in oklch shorter hue"_s,
        "in oklch longer hue"_s,
        "in display-p3"_s,
    };
    static constexpr ASCIILiteral colorSpaces[] = {
        "srgb"_s, "srgb-linear"_s, "display-p3"_s, "a98-rgb"_s, "prophoto-rgb"_s, "rec2020"_s, "xyz-d50"_s, "xyz-d65"_s,
    };
    static constexpr ASCIILiteral invalidColors[] = {
        "color-mix(in unknown-space, red, blue)"_s,
        "color-mix(in srgb, red 120%, blue)"_s,
        "rgb(from rebeccapurple r g b / not-a-number)"_s,
        "oklch(0.5 0.2 180deg extra)"_s,
        "#12345"_s,
    };

    Vector<String> declarations;
    declarations.reserveInitialCapacity(inputCount);
    for (unsigned i = 0; i < inputCount; ++i) {
        StringBuilder decl;
        decl.append("color: "_s);
        unsigned kind = i % 10;
        if (kind < 3) {
            // color-mix() with optional percentages.
            decl.append("color-mix("_s, random.pick(interpolationSpaces), ", "_s);
            appendColorToken(decl, random);
            if (random.percent(70)) {
                unsigned p1 = 5 + random.below(90);
                decl.append(' ', p1, '%');
            }
            decl.append(", "_s);
            appendColorToken(decl, random);
            if (random.percent(40)) {
                unsigned p2 = 5 + random.below(90);
                decl.append(' ', p2, '%');
            }
            decl.append(')');
        } else if (kind == 3) {
            // Nested color-mix().
            decl.append("color-mix(in oklch, color-mix(in srgb, "_s);
            appendColorToken(decl, random);
            decl.append(" 40%, "_s);
            appendColorToken(decl, random);
            decl.append("), "_s);
            appendColorToken(decl, random);
            decl.append(" 30%)"_s);
        } else if (kind == 4 || kind == 5) {
            // Relative color syntax.
            unsigned relKind = random.below(3);
            if (!relKind) {
                decl.append("rgb(from "_s);
                appendColorToken(decl, random);
                decl.append(" calc(r * 0.8) g b / 75%)"_s);
            } else if (relKind == 1) {
                decl.append("hsl(from "_s);
                appendColorToken(decl, random);
                decl.append(" calc(h + 30) s calc(l * 0.9))"_s);
            } else {
                decl.append("oklch(from "_s);
                appendColorToken(decl, random);
                decl.append(" calc(l + 0.1) c h / alpha)"_s);
            }
        } else if (kind == 6) {
            // Modern color() spaces, lab/lch/oklab/oklch/hwb.
            unsigned modKind = random.below(3);
            if (!modKind) {
                decl.append("color("_s, random.pick(colorSpaces), ' ');
                appendNumber(decl, random, 0, 3);
                decl.append(' ');
                appendNumber(decl, random, 0, 3);
                decl.append(' ');
                appendNumber(decl, random, 0, 3);
                decl.append(')');
            } else if (modKind == 1) {
                decl.append("lab("_s);
                appendNumber(decl, random, 100, 1);
                decl.append("% "_s);
                appendNumber(decl, random, 80, 1, true);
                decl.append(' ');
                appendNumber(decl, random, 80, 1, true);
                decl.append(')');
            } else {
                unsigned h = random.below(360);
                unsigned w = random.below(60);
                unsigned b = random.below(60);
                decl.append("hwb("_s, h, "deg "_s, w, "% "_s, b, "%)"_s);
            }
        } else if (kind == 7) {
            // light-dark().
            decl.append("light-dark("_s);
            appendColorToken(decl, random);
            decl.append(", "_s);
            appendColorToken(decl, random);
            decl.append(')');
        } else if (kind == 8) {
            // Hex, named, rgb/hsl/oklch.
            appendColorToken(decl, random);
        } else {
            // Error path coverage (~10% invalid inputs).
            decl.append(random.pick(invalidColors));
        }
        decl.append(';');
        auto text = decl.toString();
        if (i % 4 == 3)
            text = make16Bit(text);
        declarations.append(WTF::move(text));
    }
    return declarations;
}

static void runColorsAndColorMix(ASCIILiteral name, uint64_t expectedChecksum, unsigned passes)
{
    auto& context = setUp();
    auto& serialization = CSS::defaultSerializationContext();
    auto inputs = colorAndColorMixInputs();
    size_t inputBytes = 0;
    for (auto& input : inputs)
        inputBytes += input.length();
    ASSERT_GT(inputBytes, 0u);

    Checksum checksum;
    unsigned parsedCount = 0;
    unsigned rejectedCount = 0;
    for (auto& input : inputs) {
        auto properties = MutableStyleProperties::create();
        CSSParser::parseDeclarationList(properties, input, context);
        if (RefPtr value = properties->getPropertyCSSValue(CSSPropertyID::Color)) {
            ++parsedCount;
            checksum.add(value->cssText(serialization));
            checksum.add(CSSColorValue::absoluteColor(*value));
        } else {
            ++rejectedCount;
            checksum.add(1ULL << 42);
        }
    }
    EXPECT_GT(parsedCount, 0u);
    EXPECT_GT(rejectedCount, 0u);
    EXPECT_EQ(expectedChecksum, checksum.value()) << "checksum=" << std::hex << checksum.value();
    if (!runsBenchmarks())
        return;

    size_t serializedBytes = 0;
    auto start = MonotonicTime::now();
    for (unsigned pass = 0; pass < passes; ++pass) {
        for (auto& input : inputs) {
            auto properties = MutableStyleProperties::create();
            CSSParser::parseDeclarationList(properties, input, context);
            if (RefPtr value = properties->getPropertyCSSValue(CSSPropertyID::Color))
                serializedBytes += value->cssText(serialization).length();
        }
    }
    auto elapsed = MonotonicTime::now() - start;
    EXPECT_GT(serializedBytes, 0u);
    printResult(name, elapsed, static_cast<double>(inputBytes) * passes, checksum.value());
}

// MARK: - 5. SerializeGradients (CSSGradient serialization across linear/radial/conic/repeating/prefixed)

static Vector<Ref<CSSValue>> gradientInputs(const CSSParserContext& context)
{
    Random random(505);
    static constexpr unsigned declarationCount = 1024;
    static constexpr ASCIILiteral directions[] = {
        "to top"_s, "to bottom right"_s, "to left"_s, "45deg"_s, "0.25turn"_s, "1.5rad"_s, "135deg"_s,
    };
    static constexpr ASCIILiteral interpolation[] = {
        ""_s, "in srgb"_s, "in oklch longer hue"_s, "in oklch shorter hue"_s, "in lab"_s, "in hsl"_s,
    };
    static constexpr ASCIILiteral radialShapes[] = {
        "circle closest-side at 25% 75%"_s,
        "ellipse farthest-corner at 50% 50%"_s,
        "circle 120px at left 20px top 10px"_s,
        "ellipse 60% 40% at center"_s,
    };

    auto appendColorStops = [&](StringBuilder& builder, unsigned count, ASCIILiteral unit) {
        for (unsigned s = 0; s < count; ++s) {
            if (s)
                builder.append(", "_s);
            appendColorToken(builder, random);
            unsigned pos = (s * 100) / (count > 1 ? count - 1 : 1);
            if (unit == "%"_s)
                builder.append(' ', pos, '%');
            else
                builder.append(' ', (pos * 360) / 100, "deg"_s);
            if (s == 1 && random.percent(35))
                builder.append(' ', pos + 5, unit);
        }
    };

    Vector<Ref<CSSValue>> values;
    values.reserveInitialCapacity(declarationCount);
    for (unsigned i = 0; i < declarationCount; ++i) {
        StringBuilder block;
        block.append("background-image: "_s);
        unsigned kind = i % 8;
        if (!kind || kind == 1) {
            block.append(!kind ? "linear-gradient("_s : "repeating-linear-gradient("_s);
            block.append(random.pick(directions));
            auto interp = random.pick(interpolation);
            if (!interp.isEmpty())
                block.append(' ', interp);
            block.append(", "_s);
            appendColorStops(block, 3 + random.below(3), "%"_s);
            block.append(')');
        } else if (kind == 2 || kind == 3) {
            block.append(kind == 2 ? "radial-gradient("_s : "repeating-radial-gradient("_s);
            block.append(random.pick(radialShapes));
            auto interp = random.pick(interpolation);
            if (!interp.isEmpty())
                block.append(' ', interp);
            block.append(", "_s);
            appendColorStops(block, 3 + random.below(3), "%"_s);
            block.append(')');
        } else if (kind == 4 || kind == 5) {
            block.append(kind == 4 ? "conic-gradient("_s : "repeating-conic-gradient("_s);
            unsigned startAngle = random.below(360);
            block.append("from "_s, startAngle, "deg at 50% 50%"_s);
            auto interp = random.pick(interpolation);
            if (!interp.isEmpty())
                block.append(' ', interp);
            block.append(", "_s);
            appendColorStops(block, 3 + random.below(3), "deg"_s);
            block.append(')');
        } else if (kind == 6) {
            // Prefixed legacy gradients.
            if (random.percent(50)) {
                block.append("-webkit-linear-gradient(left, "_s);
                appendColorStops(block, 3, "%"_s);
                block.append(')');
            } else {
                block.append("-webkit-gradient(linear, left top, right bottom, from("_s);
                appendColorToken(block, random);
                block.append("), color-stop(0.5, "_s);
                appendColorToken(block, random);
                block.append("), to("_s);
                appendColorToken(block, random);
                block.append("))"_s);
            }
        } else {
            // Multi-layer gradient list.
            block.append("linear-gradient(180deg, "_s);
            appendColorStops(block, 2, "%"_s);
            block.append("), radial-gradient(circle at 50% 0%, "_s);
            appendColorStops(block, 2, "%"_s);
            block.append(')');
        }
        block.append(';');

        auto properties = MutableStyleProperties::create();
        CSSParser::parseDeclarationList(properties, block.toString(), context);
        if (RefPtr value = properties->getPropertyCSSValue(CSSPropertyID::BackgroundImage))
            values.append(value.releaseNonNull());
    }
    return values;
}

// MARK: - 6. MarkupEscaping (CSSMarkup serializeString, serializeIdentifier, serializeFontFamily)

static void runMarkupEscaping(ASCIILiteral name, uint64_t expectedChecksum, unsigned passes)
{
    auto& context = setUp();
    auto& serialization = CSS::defaultSerializationContext();
    Random random(606);

    static constexpr ASCIILiteral contentStrings[] = {
        "plain ascii string without escapes"_s,
        "quoted \\\"text\\\" and \\\\backslash\\\\ path"_s,
        "line1\\00000a line2\\00000d tab\\000009 ctrl\\000001\\00001f\\00007f end"_s,
        "emoji and unicode: \\0000e9 \\003042 \\01f680"_s,
    };
    static constexpr ASCIILiteral customIdentifiers[] = {
        "plain-ident-name"_s,
        "\\30 leading-digit"_s,
        "-\\31 hyphen-digit"_s,
        "\\-"_s,
        "ident\\:with\\.special\\/chars\\!here"_s,
        "ctrl\\1\\1f\\7f ident"_s,
    };
    static constexpr ASCIILiteral fontFamilies[] = {
        "\"Helvetica Neue\", \"Times New Roman\", sans-serif"_s,
        "\"My \\\"Quoted\\\" Font\", \"123Numeric\", \"a\\00000a b\", monospace"_s,
        "Inter, system-ui, \"Noto Sans CJK JP\", serif"_s,
    };
    static constexpr ASCIILiteral urls[] = {
        "url(\"https://example.com/assets/image-1.png\")"_s,
        "url(\"https://example.com/a\\\"b\\\\c?q=1&x=2\")"_s,
        "url(\"data:image/svg+xml,<svg xmlns='http://www.w3.org/2000/svg'/>\")"_s,
    };
    static constexpr ASCIILiteral customPropertyNames[] = {
        "--plain-token"_s,
        "--\\31 numeric-start"_s,
        "--escaped\\:colon\\.dot\\/slash"_s,
        "--ctrl\\1\\7f name"_s,
    };

    Vector<Ref<CSSValue>> values;
    Vector<Ref<MutableStyleProperties>> customPropBlocks;
    static constexpr unsigned itemCount = 1024;
    values.reserveInitialCapacity(itemCount * 4);
    customPropBlocks.reserveInitialCapacity(itemCount / 4);

    for (unsigned i = 0; i < itemCount; ++i) {
        StringBuilder block;
        block.append("content: \""_s, random.pick(contentStrings), "\"; "_s);
        block.append("animation-name: "_s, random.pick(customIdentifiers), "; "_s);
        block.append("font-family: "_s, random.pick(fontFamilies), "; "_s);
        block.append("background-image: "_s, random.pick(urls), ';');
        auto decl = block.toString();
        if (i % 4 == 3)
            decl = make16Bit(decl);

        auto properties = MutableStyleProperties::create();
        CSSParser::parseDeclarationList(properties, decl, context);
        unsigned count = properties->propertyCount();
        for (unsigned j = 0; j < count; ++j) {
            if (RefPtr value = properties->propertyAt(j).value())
                values.append(value.releaseNonNull());
        }

        if (!(i % 4)) {
            StringBuilder customDecl;
            customDecl.append(random.pick(customPropertyNames), ": value-"_s, i, ';');
            auto customProps = MutableStyleProperties::create();
            CSSParser::parseDeclarationList(customProps, customDecl.toString(), context);
            customPropBlocks.append(WTF::move(customProps));
        }
    }

    ASSERT_GT(values.size(), 0u);
    ASSERT_GT(customPropBlocks.size(), 0u);

    Checksum checksum;
    size_t onePassBytes = 0;
    for (auto& value : values) {
        auto text = value->cssText(serialization);
        onePassBytes += text.length();
        checksum.add(text);
    }
    for (auto& props : customPropBlocks) {
        auto text = props->ensureCSSStyleProperties().cssText();
        onePassBytes += text.length();
        checksum.add(text);
    }
    ASSERT_GT(onePassBytes, 0u);
    EXPECT_EQ(expectedChecksum, checksum.value()) << "checksum=" << std::hex << checksum.value();
    if (!runsBenchmarks())
        return;

    size_t totalBytes = 0;
    auto start = MonotonicTime::now();
    for (unsigned pass = 0; pass < passes; ++pass) {
        for (auto& value : values)
            totalBytes += value->cssText(serialization).length();
        for (auto& props : customPropBlocks)
            totalBytes += props->ensureCSSStyleProperties().cssText().length();
    }
    auto elapsed = MonotonicTime::now() - start;
    EXPECT_EQ(onePassBytes * passes, totalBytes);
    printResult(name, elapsed, static_cast<double>(totalBytes), checksum.value());
}

// MARK: - 7. ValuePoolLookups (StaticCSSValuePool & CSSValuePool hits, misses, and cache eviction)

struct PoolFastPathInput {
    CSSPropertyID property;
    String value;
};

static Vector<PoolFastPathInput> valuePoolFastPathInputs()
{
    Random random(707);
    static constexpr unsigned inputCount = 4096;
    static constexpr ASCIILiteral keywords[] = {
        "inline"_s, "none"_s, "block"_s, "flex"_s, "grid"_s, "inline-block"_s, "inherit"_s, "initial"_s, "unset"_s,
    };
    static constexpr ASCIILiteral hotColors[] = {
        "transparent"_s, "white"_s, "black"_s, "#112233"_s, "#336699"_s, "#cc3300"_s, "#22aa55"_s, "#8844ff"_s,
    };

    Vector<PoolFastPathInput> inputs;
    inputs.reserveInitialCapacity(inputCount);
    for (unsigned i = 0; i < inputCount; ++i) {
        unsigned kind = i % 8;
        if (!kind || kind == 1) {
            // Static px pool hit (0..255).
            unsigned px = random.below(256);
            inputs.append({ CSSPropertyID::Width, makeString(px, "px"_s) });
        } else if (kind == 2) {
            // Static percentage pool hit (0..255) and occasional miss (>255).
            unsigned pct = random.percent(80) ? random.below(256) : 256 + random.below(400);
            inputs.append({ CSSPropertyID::Width, makeString(pct, '%') });
        } else if (kind == 3) {
            // Static number pool hit (0..255) and fractional miss.
            if (random.percent(75)) {
                unsigned n = random.below(2);
                inputs.append({ CSSPropertyID::Opacity, makeString(n) });
            } else {
                StringBuilder b;
                appendNumber(b, random, 0, 2);
                inputs.append({ CSSPropertyID::Opacity, b.toString() });
            }
        } else if (kind == 4) {
            // Static keyword pool hit.
            inputs.append({ CSSPropertyID::Display, String { random.pick(keywords) } });
        } else if (kind == 5) {
            // Hot static & cached color hits (transparent, white, black, small working set).
            inputs.append({ CSSPropertyID::Color, String { random.pick(hotColors) } });
        } else if (kind == 6) {
            // Dynamic color cache churn (>512 distinct colors to exercise eviction).
            StringBuilder hex;
            hex.append('#');
            appendHexDigits(hex, random, 6);
            inputs.append({ CSSPropertyID::BackgroundColor, hex.toString() });
        } else {
            // Uncached px (>255 or negative).
            unsigned px = 256 + random.below(1024);
            inputs.append({ CSSPropertyID::Height, makeString(px, "px"_s) });
        }
    }
    return inputs;
}

static Vector<String> valuePoolFontFamilyInputs()
{
    Random random(708);
    static constexpr unsigned inputCount = 512;
    static constexpr ASCIILiteral hotFamilies[] = {
        "\"Inter\""_s, "\"Helvetica Neue\""_s, "\"SF Pro\""_s, "\"Roboto\""_s, "\"Georgia\""_s, "\"Menlo\""_s,
    };

    Vector<String> declarations;
    declarations.reserveInitialCapacity(inputCount);
    for (unsigned i = 0; i < inputCount; ++i) {
        if (i % 3)
            declarations.append(makeString("font-family: "_s, random.pick(hotFamilies), ", sans-serif;"_s));
        else {
            // >128 distinct family names to exercise CSSValuePool::m_fontFamilyNameValueCache eviction.
            declarations.append(makeString("font-family: \"BenchFont-"_s, i, "\", sans-serif;"_s));
        }
    }
    return declarations;
}

static void runValuePoolLookups(ASCIILiteral name, uint64_t expectedChecksum, unsigned passes)
{
    auto& context = setUp();
    auto& serialization = CSS::defaultSerializationContext();
    CSS::PropertyParserState state { .context = context };

    auto fastInputs = valuePoolFastPathInputs();
    auto fontInputs = valuePoolFontFamilyInputs();
    size_t inputBytes = 0;
    for (auto& input : fastInputs)
        inputBytes += input.value.length();
    for (auto& decl : fontInputs)
        inputBytes += decl.length();
    ASSERT_GT(inputBytes, 0u);

    Checksum checksum;
    unsigned parsedOnce = 0;
    for (auto& input : fastInputs) {
        if (RefPtr value = CSSParserFastPaths::maybeParseValue(input.property, input.value, state)) {
            ++parsedOnce;
            checksum.add(value->cssText(serialization));
        }
    }
    for (auto& decl : fontInputs) {
        auto properties = MutableStyleProperties::create();
        CSSParser::parseDeclarationList(properties, decl, context);
        if (RefPtr value = properties->getPropertyCSSValue(CSSPropertyID::FontFamily)) {
            ++parsedOnce;
            checksum.add(value->cssText(serialization));
        }
    }
    EXPECT_EQ(fastInputs.size() + fontInputs.size(), parsedOnce);
    EXPECT_EQ(expectedChecksum, checksum.value()) << "checksum=" << std::hex << checksum.value();
    if (!runsBenchmarks())
        return;

    size_t parsedTotal = 0;
    auto start = MonotonicTime::now();
    for (unsigned pass = 0; pass < passes; ++pass) {
        for (auto& input : fastInputs) {
            if (CSSParserFastPaths::maybeParseValue(input.property, input.value, state))
                ++parsedTotal;
        }
        for (auto& decl : fontInputs) {
            auto properties = MutableStyleProperties::create();
            CSSParser::parseDeclarationList(properties, decl, context);
            if (properties->getPropertyCSSValue(CSSPropertyID::FontFamily))
                ++parsedTotal;
        }
    }
    auto elapsed = MonotonicTime::now() - start;
    EXPECT_EQ(static_cast<size_t>(parsedOnce) * passes, parsedTotal);
    printResult(name, elapsed, static_cast<double>(inputBytes) * passes, checksum.value());
}

// MARK: - 8. ComputedStyleConversions (style/computed/ value conversions and serialization)

static constexpr unsigned computedStyleElements = 256;
static constexpr ASCIILiteral computedStyleProperties[] = {
    "color"_s,
    "background-color"_s,
    "background-image"_s,
    "width"_s,
    "margin-left"_s,
    "padding-top"_s,
    "border-top-left-radius"_s,
    "box-shadow"_s,
    "text-shadow"_s,
    "transform"_s,
    "filter"_s,
    "clip-path"_s,
    "grid-template-columns"_s,
    "flex-basis"_s,
    "column-gap"_s,
    "fill"_s,
    "stroke-dasharray"_s,
    "opacity"_s,
};

static String computedStyleDocument(size_t& valueBytes)
{
    Random random(808);
    StringBuilder html;
    html.append("<!DOCTYPE html><html style='font-size: 16px; line-height: 24px; --accent: oklch(0.62 0.18 255deg); --pad: 1.5em'><body>"_s);
    for (unsigned i = 0; i < computedStyleElements; ++i) {
        unsigned fontSize = 12 + random.below(17);
        unsigned radius = 2 + random.below(18);
        unsigned angle = random.below(360);
        unsigned blur = 1 + random.below(10);
        unsigned spread = random.below(6);
        unsigned flexPct = 10 + random.below(80);
        unsigned opacityPct = 10 + random.below(89);
        unsigned widthPx = 10 + random.below(90);

        html.append("<div id='"_s, elementIdentifier(i), "' style='font-size: "_s, fontSize, "px; "_s);
        auto before = html.length();
        html.append("color: color-mix(in oklch, var(--accent) 70%, "_s);
        appendColorToken(html, random);
        html.append("); background-color: "_s);
        appendColorToken(html, random);
        html.append("; background-image: linear-gradient("_s, angle, "deg in oklch, "_s);
        appendColorToken(html, random);
        html.append(" 0%, "_s);
        appendColorToken(html, random);
        html.append(" 100%); width: calc(20em + "_s, widthPx, "px); "_s);
        html.append("margin-left: var(--pad); padding-top: 0.75rem; border-top-left-radius: "_s, radius, "px; "_s);
        html.append("box-shadow: 2px 4px "_s, blur, "px "_s, spread, "px rgba(0, 0, 0, 0.25); "_s);
        html.append("text-shadow: 1px 1px 2px #222222; "_s);
        html.append("transform: translate(10px, 2em) rotate("_s, angle, "deg) scale(1.05); "_s);
        html.append("filter: blur("_s, blur, "px) saturate(120%); "_s);
        html.append("clip-path: inset(4px 8px round "_s, radius, "px); "_s);
        html.append("grid-template-columns: repeat(3, minmax(80px, 1fr)); "_s);
        html.append("flex-basis: "_s, flexPct, "%; column-gap: 1.25em; "_s);
        html.append("fill: "_s);
        appendColorToken(html, random);
        html.append("; stroke-dasharray: 6px 3px 2px 3px; opacity: 0."_s, opacityPct, ';');
        valueBytes += html.length() - before;
        html.append("'></div>"_s);
    }
    html.append("</body></html>"_s);
    return html.toString();
}

static void runComputedStyleConversions(ASCIILiteral name, uint64_t expectedChecksum, unsigned passes)
{
    auto page = TestPageHarness::create();
    size_t valueBytes = 0;
    page.loadHTML(computedStyleDocument(valueBytes));
    ASSERT_GT(valueBytes, 0u);
    auto elements = elementsOf(page, computedStyleElements);
    ASSERT_EQ(computedStyleElements, elements.size());
    auto styles = computedStylesOf(page, elements);

    Checksum checksum;
    unsigned nonEmptyValues = 0;
    for (auto& style : styles) {
        for (auto property : computedStyleProperties) {
            auto text = style->getPropertyValue(String { property });
            if (!text.isEmpty())
                ++nonEmptyValues;
            checksum.add(text);
        }
    }
    EXPECT_EQ(computedStyleElements * std::size(computedStyleProperties), nonEmptyValues);
    EXPECT_EQ(expectedChecksum, checksum.value()) << "checksum=" << std::hex << checksum.value();
    if (!runsBenchmarks())
        return;

    Ref document = page.document();
    size_t serializedBytes = 0;
    auto start = MonotonicTime::now();
    for (unsigned pass = 1; pass <= passes; ++pass) {
        invalidateAllStyles(document, pass);
        document->updateStyleIfNeeded();
        for (auto& style : styles) {
            for (auto property : computedStyleProperties)
                serializedBytes += style->getPropertyValue(String { property }).length();
        }
    }
    auto elapsed = MonotonicTime::now() - start;
    EXPECT_GT(serializedBytes, 0u);
    printResult(name, elapsed, static_cast<double>(valueBytes) * passes, checksum.value());
}

} // namespace CSSValuesBenchmark

using namespace CSSValuesBenchmark;

// Empty test used to measure and subtract process start-up cost.
TEST(CSSValuesBench, StartUp) { }

// 64-bit FNV-1a checksums verified identical on GTK Release and Debug; pass counts calibrated to ~1.4 s each under
// WEBKIT_RUN_BENCHMARKS=1.
TEST(CSSValuesBench, PrimitiveUnitConversion) { runUnitConversion("PrimitiveUnitConversion"_s, 0x7187217cf286b69aULL, 120); }
TEST(CSSValuesBench, ValueCSSTextSerialization)
{
    auto& context = setUp();
    runSerializeValues("ValueCSSTextSerialization"_s, valueListAndFunctionInputs(context), 0x94c288a908ab6137ULL, 1300);
}
TEST(CSSValuesBench, SerializeShadowsAndTransforms)
{
    auto& context = setUp();
    runSerializeValues("SerializeShadowsAndTransforms"_s, shadowAndTransformInputs(context), 0x42ec7ce46d060251ULL, 475);
}
TEST(CSSValuesBench, ColorAndColorMix) { runColorsAndColorMix("ColorAndColorMix"_s, 0x885450fc6f9df3a0ULL, 210); }
TEST(CSSValuesBench, GradientSerialization)
{
    auto& context = setUp();
    runSerializeValues("GradientSerialization"_s, gradientInputs(context), 0xeb70b15016f770dcULL, 800);
}
TEST(CSSValuesBench, MarkupEscaping) { runMarkupEscaping("MarkupEscaping"_s, 0x4acdeac2a40913ccULL, 650); }
TEST(CSSValuesBench, ValuePoolLookup) { runValuePoolLookups("ValuePoolLookup"_s, 0x40eb96b617f56b86ULL, 2400); }
TEST(CSSValuesBench, ComputedStyleDiffAndClone) { runComputedStyleConversions("ComputedStyleDiffAndClone"_s, 0x94de6e62f2af4474ULL, 170); }

} // namespace TestWebKitAPI
