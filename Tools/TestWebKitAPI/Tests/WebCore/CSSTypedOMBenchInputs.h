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

#include <WebCore/ExceptionCode.h>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <wtf/Vector.h>
#include <wtf/text/ASCIILiteral.h>
#include <wtf/text/MakeString.h>
#include <wtf/text/StringView.h>
#include <wtf/text/WTFString.h>

namespace TestWebKitAPI::CSSTypedOMBenchData {

struct Random {
    uint64_t state;

    explicit constexpr Random(uint64_t seed)
        : state(seed ? seed : 0x9e3779b97f4a7c15ULL)
    {
    }

    constexpr uint64_t next()
    {
        uint64_t x = state;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        state = x;
        return x * 0x2545f4914f6cdd1dULL;
    }

    constexpr uint32_t bounded(uint32_t limit)
    {
        return static_cast<uint32_t>(next() % limit);
    }

    double uniform(double low, double high)
    {
        constexpr double inv53 = 1.0 / static_cast<double>(1ULL << 53);
        double unit = static_cast<double>(next() >> 11) * inv53;
        return low + (high - low) * unit;
    }
};

class Checksum {
public:
    void addByte(uint8_t byte)
    {
        m_hash ^= byte;
        m_hash *= 0x100000001b3ULL;
    }

    void addBool(bool flag)
    {
        addByte(flag ? 1 : 0);
    }

    void addU32(uint32_t value)
    {
        for (unsigned shift = 0; shift < 32; shift += 8)
            addByte(static_cast<uint8_t>((value >> shift) & 0xffU));
    }

    void addI32(int32_t value)
    {
        addU32(static_cast<uint32_t>(value));
    }

    void addU64(uint64_t value)
    {
        for (unsigned shift = 0; shift < 64; shift += 8)
            addByte(static_cast<uint8_t>((value >> shift) & 0xffULL));
    }

    void addDouble(double value)
    {
        // Canonicalize quiet/signaling NaN payloads while preserving -0.0 vs +0.0 bit-exactness.
        uint64_t bits = std::isnan(value) ? 0x7ff8000000000000ULL : std::bit_cast<uint64_t>(value);
        addU64(bits);
    }

    void addException(WebCore::ExceptionCode code)
    {
        addByte(0xe1);
        addU32(static_cast<uint32_t>(code));
    }

    void addString(WTF::StringView text)
    {
        addU32(text.length());
        if (text.is8Bit()) {
            for (Latin1Character ch : text.span8())
                addByte(static_cast<uint8_t>(ch));
            return;
        }
        for (char16_t ch : text.span16()) {
            addByte(static_cast<uint8_t>(ch & 0xffU));
            addByte(static_cast<uint8_t>((ch >> 8) & 0xffU));
        }
    }

    uint64_t value() const { return m_hash; }

private:
    uint64_t m_hash { 0xcbf29ce484222325ULL };
};

inline WTF::Vector<WTF::String> buildNumericParseInputs()
{
    static constexpr std::array<WTF::ASCIILiteral, 48> baseExpressions {
        // Canonical & relative dimensions, percentages, dimensionless numbers, scientific notation.
        "0"_s,
        "-0"_s,
        "42"_s,
        "-17.5"_s,
        "1.25e2px"_s,
        "-3.5e-1em"_s,
        "100%"_s,
        "-12.5%"_s,
        "16px"_s,
        "2.5rem"_s,
        "10vw"_s,
        "85dvh"_s,
        "24cqi"_s,
        "2.54cm"_s,
        "25.4mm"_s,
        "72pt"_s,
        "6pc"_s,
        "40q"_s,
        "1in"_s,
        "180deg"_s,
        "3.14159265rad"_s,
        "200grad"_s,
        "0.75turn"_s,
        "250ms"_s,
        "1.5s"_s,
        "440Hz"_s,
        "2.4kHz"_s,
        "2dppx"_s,
        "192dpi"_s,
        "75.59dpcm"_s,
        "3fr"_s,
        // Nested calc / min / max / clamp expressions exercising algebraic simplification.
        "calc(10px + 20px)"_s,
        "calc(100% - 24px)"_s,
        "calc((12px + 3em) * 2 - 4px)"_s,
        "calc(1in + 12pt + 10px)"_s,
        "calc(0.5turn + 45deg)"_s,
        "calc(2s - 500ms)"_s,
        "min(10px, 20px, 5px)"_s,
        "max(10%, 50%, 25%)"_s,
        "clamp(12px, 4vw + 8px, 32px)"_s,
        "calc(min(100px, 80px) + max(10px, 2em))"_s,
        // Error paths: empty, keywords, unknown units, trailing garbage, incompatible calc types.
        ""_s,
        "auto"_s,
        "initial"_s,
        "10unknown"_s,
        "16px 20px"_s,
        "calc(10px + 5s)"_s,
        "calc(10px * 2px)"_s,
    };

    static constexpr std::array<WTF::ASCIILiteral, 14> dynamicUnits {
        "px"_s, "em"_s, "rem"_s, "%"_s, "vw"_s, "cm"_s, "pt"_s,
        "deg"_s, "turn"_s, "ms"_s, "s"_s, "Hz"_s, "dppx"_s, "fr"_s,
    };

    WTF::Vector<WTF::String> inputs;
    inputs.reserveInitialCapacity(256);
    for (WTF::ASCIILiteral literal : baseExpressions)
        inputs.append(WTF::String::fromLatin1(literal.characters()));

    Random rng(0x54595045444f4d31ULL);
    while (inputs.size() < 256) {
        uint32_t kind = rng.bounded(6);
        int32_t a = static_cast<int32_t>(rng.bounded(400)) - 150;
        int32_t b = static_cast<int32_t>(rng.bounded(200)) - 50;
        int32_t scale = static_cast<int32_t>(rng.bounded(7)) + 1;
        WTF::ASCIILiteral u1 = dynamicUnits[rng.bounded(dynamicUnits.size())];
        WTF::ASCIILiteral u2 = dynamicUnits[rng.bounded(dynamicUnits.size())];
        switch (kind) {
        case 0:
            inputs.append(WTF::makeString(a, ".25"_s, u1));
            break;
        case 1:
            inputs.append(WTF::makeString("calc("_s, a, u1, " + "_s, b, u1, ')'));
            break;
        case 2:
            inputs.append(WTF::makeString("calc(("_s, a, "px + "_s, b, "%) * "_s, scale, ')'));
            break;
        case 3:
            inputs.append(WTF::makeString("clamp("_s, a, "px, "_s, b, "vw, "_s, a + 120, "px)"_s));
            break;
        case 4:
            inputs.append(WTF::makeString("min("_s, a, u1, ", "_s, b, u2, ')'));
            break;
        default:
            // Deliberate syntax / type error mix (~16% of generated items).
            inputs.append(WTF::makeString("calc("_s, a, "px + "_s, b, "deg)"_s));
            break;
        }
    }
    return inputs;
}

struct ConversionCase {
    WTF::ASCIILiteral expression;
    WTF::ASCIILiteral targetUnit;
    WTF::ASCIILiteral sumUnitA;
    WTF::ASCIILiteral sumUnitB;
};

inline std::span<const ConversionCase> conversionCases()
{
    static constexpr std::array<ConversionCase, 24> cases { {
        { "96px"_s, "in"_s, "in"_s, ""_s },
        { "2.54cm"_s, "px"_s, "px"_s, ""_s },
        { "72pt"_s, "pc"_s, "pc"_s, ""_s },
        { "25.4mm"_s, "q"_s, "cm"_s, ""_s },
        { "180deg"_s, "rad"_s, "turn"_s, ""_s },
        { "0.5turn"_s, "grad"_s, "deg"_s, ""_s },
        { "1.5s"_s, "ms"_s, "ms"_s, ""_s },
        { "2500ms"_s, "s"_s, "s"_s, ""_s },
        { "2.4kHz"_s, "Hz"_s, "Hz"_s, ""_s },
        { "192dpi"_s, "dppx"_s, "dpcm"_s, ""_s },
        { "42"_s, "number"_s, "number"_s, ""_s },
        { "75%"_s, "percent"_s, "percent"_s, ""_s },
        { "calc(1in + 24pt + 4px)"_s, "px"_s, "cm"_s, ""_s },
        { "calc((10px + 2em) * 3)"_s, "px"_s, "px"_s, "em"_s },
        { "calc(50% + 24px - 0.25in)"_s, "px"_s, "percent"_s, "px"_s },
        { "calc(0.25turn + 45deg)"_s, "deg"_s, "rad"_s, ""_s },
        { "calc(2s + 250ms)"_s, "ms"_s, "s"_s, ""_s },
        { "calc(10px + 3rem + 5vw)"_s, "px"_s, ""_s, ""_s },
        // Error paths: relative->canonical, cross-dimension, unknown target unit, partial sum target.
        { "2.5em"_s, "px"_s, "em"_s, ""_s },
        { "16px"_s, "deg"_s, "deg"_s, ""_s },
        { "16px"_s, "bogus"_s, "bogus"_s, ""_s },
        { "calc(10px + 2em)"_s, "px"_s, "px"_s, ""_s },
        { "3fr"_s, "fr"_s, "fr"_s, ""_s },
        { "3fr"_s, "px"_s, "px"_s, ""_s },
    } };
    return cases;
}

inline std::span<const WTF::ASCIILiteral> transformParseInputs()
{
    static constexpr std::array<WTF::ASCIILiteral, 20> inputs {
        "translate(12px, 24px)"_s,
        "translateX(50%)"_s,
        "translateY(-18px)"_s,
        "translateZ(40px)"_s,
        "translate3d(10px, 20px, 30px)"_s,
        "rotate(45deg)"_s,
        "rotateX(0.25turn)"_s,
        "rotateY(30deg)"_s,
        "rotateZ(-90deg)"_s,
        "rotate3d(1, 2, 3, 60deg)"_s,
        "scale(1.5, 0.75)"_s,
        "scale3d(2, 1.5, 0.5)"_s,
        "skew(15deg, -10deg)"_s,
        "skewX(20deg)"_s,
        "skewY(-12deg)"_s,
        "perspective(500px)"_s,
        "perspective(none)"_s,
        "matrix(1, 0.2, -0.2, 1, 10, 20)"_s,
        "matrix3d(1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 12, 24, 36, 1)"_s,
        "translate(10px, 20px) rotate(30deg) scale(1.25, 1.25) skewX(5deg)"_s,
    };
    return inputs;
}

inline std::span<const WTF::ASCIILiteral> unparsedParseInputs()
{
    static constexpr std::array<WTF::ASCIILiteral, 18> inputs {
        "16px"_s,
        "var(--primary-color)"_s,
        "var(--spacing, 12px)"_s,
        "1px solid var(--border-color, var(--fallback-border, black))"_s,
        "calc(var(--gap, 8px) * 2 + 4px)"_s,
        "linear-gradient(to right, var(--stop-a, #112233), var(--stop-b, #445566))"_s,
        "\"quoted token\" var(--label, 'fallback') 42px"_s,
        "/* comment */ var(--a) /* mid */ var(--b, var(--c, 0))"_s,
        "minmax(var(--min-col, 120px), var(--max-col, 1fr))"_s,
        "url(\"https://webkit.org/a.png\") var(--repeat, no-repeat)"_s,
        "env(safe-area-inset-top, var(--top-fallback, 0px))"_s,
        "[line-a] var(--track-a, 100px) [line-b] 2fr"_s,
        "var(--x, )"_s,
        "var(--outer, prefix var(--middle, inner var(--leaf, end)) suffix)"_s,
        // Edge & error inputs for custom-property tokenization.
        " "_s,
        ""_s,
        "var()"_s,
        "var(not-custom, 10px)"_s,
    };
    return inputs;
}

struct PropertyMapOperation {
    WTF::ASCIILiteral property;
    WTF::ASCIILiteral firstValue;
    WTF::ASCIILiteral secondValue;
    bool isListValued;
    bool expectValid;
};

inline std::span<const PropertyMapOperation> propertyMapOperations()
{
    static constexpr std::array<PropertyMapOperation, 20> ops { {
        { "width"_s, "120px"_s, "calc(50% + 16px)"_s, false, true },
        { "height"_s, "80px"_s, "auto"_s, false, true },
        { "margin-top"_s, "-12px"_s, "1.5em"_s, false, true },
        { "padding"_s, "8px 16px"_s, "4px 8px 12px 16px"_s, false, true },
        { "opacity"_s, "0.75"_s, "1"_s, false, true },
        { "z-index"_s, "5"_s, "-2"_s, false, true },
        { "transform"_s, "translate(10px, 20px) rotate(15deg)"_s, "scale(1.2, 1.2)"_s, false, true },
        { "transition-duration"_s, "150ms"_s, "300ms"_s, true, true },
        { "animation-duration"_s, "1s"_s, "250ms"_s, true, true },
        { "background-repeat"_s, "repeat-x"_s, "no-repeat"_s, true, true },
        { "display"_s, "flex"_s, "grid"_s, false, true },
        { "position"_s, "relative"_s, "absolute"_s, false, true },
        { "--theme-gap"_s, "12px"_s, "var(--base, 8px)"_s, false, true },
        { "--card-accent"_s, "rgb(20 40 80)"_s, "var(--brand, #336699)"_s, false, true },
        // Error paths: invalid property names, invalid syntax, non-list append, wrong type.
        { "not-a-css-property"_s, "10px"_s, "20px"_s, false, false },
        { "width"_s, "not-a-length"_s, ""_s, false, false },
        { "width"_s, ""_s, ""_s, false, false },
        { "opacity"_s, "45deg"_s, ""_s, false, false },
        { "transform"_s, "translate(10deg)"_s, ""_s, false, false },
        { "--empty-custom"_s, ""_s, ""_s, false, false },
    } };
    return ops;
}

} // namespace TestWebKitAPI::CSSTypedOMBenchData
