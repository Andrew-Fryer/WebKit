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

#include "CSSTypedOMBenchInputs.h"
#include "Helpers/Test.h"
#include "TestPageHarness.h"
#include <WebCore/CSSMathClamp.h>
#include <WebCore/CSSMathInvert.h>
#include <WebCore/CSSMathMax.h>
#include <WebCore/CSSMathMin.h>
#include <WebCore/CSSMathOperator.h>
#include <WebCore/CSSMathProduct.h>
#include <WebCore/CSSMathSum.h>
#include <WebCore/CSSMathValue.h>
#include <WebCore/CSSNumericArray.h>
#include <WebCore/CSSNumericBaseType.h>
#include <WebCore/CSSNumericType.h>
#include <WebCore/CSSNumericValue.h>
#include <WebCore/CSSOMKeywordValue.h>
#include <WebCore/CSSParserContext.h>
#include <WebCore/CSSPropertyNames.h>
#include <WebCore/CSSRuleList.h>
#include <WebCore/CSSSerializationContext.h>
#include <WebCore/CSSStyleRule.h>
#include <WebCore/CSSStyleSheet.h>
#include <WebCore/CSSStyleValue.h>
#include <WebCore/CSSUnitValue.h>
#include <WebCore/CSSUnits.h>
#include <WebCore/CSSValue.h>
#include <WebCore/Document.h>
#include <WebCore/Element.h>
#include <WebCore/ExceptionOr.h>
#include <WebCore/HTMLStyleElement.h>
#include <WebCore/StyledElement.h>
#include <WebCore/TransformationMatrix.h>
#include <cstdlib>
#include <wtf/FixedVector.h>
#include <wtf/MonotonicTime.h>
#include <wtf/Ref.h>
#include <wtf/RefPtr.h>
#include <wtf/StdLibExtras.h>
#include <wtf/text/AtomString.h>
#include <wtf/text/MakeString.h>
#include <wtf/text/StringBuilder.h>
#include <wtf/text/WTFString.h>

#if __has_include(<WebCore/CSSHSL.h>)
#include <WebCore/CSSHSL.h>
#include <WebCore/CSSHWB.h>
#include <WebCore/CSSLCH.h>
#include <WebCore/CSSLab.h>
#include <WebCore/CSSMathNegate.h>
#include <WebCore/CSSMatrixComponent.h>
#include <WebCore/CSSMatrixComponentOptions.h>
#include <WebCore/CSSNumericFactory.h>
#include <WebCore/CSSOKLCH.h>
#include <WebCore/CSSOKLab.h>
#include <WebCore/CSSOMColor.h>
#include <WebCore/CSSOMColorValue.h>
#include <WebCore/CSSOMVariableReferenceValue.h>
#include <WebCore/CSSPerspective.h>
#include <WebCore/CSSRGB.h>
#include <WebCore/CSSRotate.h>
#include <WebCore/CSSScale.h>
#include <WebCore/CSSSkew.h>
#include <WebCore/CSSSkewX.h>
#include <WebCore/CSSSkewY.h>
#include <WebCore/CSSTransformComponent.h>
#include <WebCore/CSSTransformValue.h>
#include <WebCore/CSSTranslate.h>
#include <WebCore/CSSUnparsedValue.h>
#include <WebCore/DOMMatrix.h>
#include <WebCore/DOMMatrixReadOnly.h>
#include <WebCore/StylePropertyMap.h>
#include <WebCore/StylePropertyMapReadOnly.h>
#else
#include "CSSHSL.h"
#include "CSSHWB.h"
#include "CSSLCH.h"
#include "CSSLab.h"
#include "CSSMathNegate.h"
#include "CSSMatrixComponent.h"
#include "CSSMatrixComponentOptions.h"
#include "CSSNumericFactory.h"
#include "CSSOKLCH.h"
#include "CSSOKLab.h"
#include "CSSOMColor.h"
#include "CSSOMColorValue.h"
#include "CSSOMVariableReferenceValue.h"
#include "CSSPerspective.h"
#include "CSSRGB.h"
#include "CSSRotate.h"
#include "CSSScale.h"
#include "CSSSkew.h"
#include "CSSSkewX.h"
#include "CSSSkewY.h"
#include "CSSTransformComponent.h"
#include "CSSTransformValue.h"
#include "CSSTranslate.h"
#include "CSSUnparsedValue.h"
#include "DOMMatrix.h"
#include "DOMMatrixReadOnly.h"
#include "StylePropertyMap.h"
#include "StylePropertyMapReadOnly.h"
#endif

namespace TestWebKitAPI {

namespace {

using CSSTypedOMBenchData::Checksum;

constexpr uint64_t expectedNumericParseChecksum = 0x5987bbd796b6ef02ULL;
constexpr uint64_t expectedMathSumProductSimplifyChecksum = 0x680e50083296fa59ULL;
constexpr uint64_t expectedUnitConversionToSumChecksum = 0x2098c0152c67ccf5ULL;
constexpr uint64_t expectedTransformComponentsAndMatrixChecksum = 0x9c6a32e812291187ULL;
constexpr uint64_t expectedColorValuesChecksum = 0x92f3aebf5b50ea6fULL;
constexpr uint64_t expectedUnparsedAndVariableValuesChecksum = 0x8d30e2dc4b162e15ULL;
constexpr uint64_t expectedStylePropertyMapRoundTripChecksum = 0x30f0bcb8122fb640ULL;
constexpr uint64_t expectedMixedRealisticWorkloadChecksum = 0x1dd3adad47067119ULL;

bool shouldRunBenchmarks()
{
    const char* env = std::getenv("WEBKIT_RUN_BENCHMARKS");
    if (!env)
        return false;
    WTF::StringView flag = WTF::StringView::fromLatin1(env);
    return !flag.isEmpty() && flag != "0"_s;
}

template<typename PassFn>
void runTypedOMShape(WTF::ASCIILiteral name, size_t passBytes, size_t benchmarkPasses, uint64_t expectedChecksum, PassFn&& passFn)
{
    uint64_t firstChecksum = passFn();
    EXPECT_EQ(expectedChecksum, firstChecksum) << name.characters() << " checksum=0x" << std::hex << firstChecksum;

    if (!shouldRunBenchmarks())
        return;

    uint64_t rollingChecksum = firstChecksum;
    WTF::MonotonicTime start = WTF::MonotonicTime::now();
    for (size_t i = 0; i < benchmarkPasses; ++i)
        rollingChecksum = passFn();
    double elapsedSeconds = (WTF::MonotonicTime::now() - start).value();

    EXPECT_EQ(firstChecksum, rollingChecksum);
    double totalMegabytes = (static_cast<double>(passBytes) * static_cast<double>(benchmarkPasses)) / (1024.0 * 1024.0);
    double megabytesPerSecond = elapsedSeconds > 0.0 ? totalMegabytes / elapsedSeconds : 0.0;
    double elapsedMilliseconds = elapsedSeconds * 1000.0;
    unsigned long long digest = static_cast<unsigned long long>(rollingChecksum);
    SAFE_PRINTF("%s: %.1f ms %.1f MB/s checksum=%016llx\n", name, elapsedMilliseconds, megabytesPerSecond, digest);
}

void hashNumericType(Checksum& checksum, const WebCore::CSSNumericType& type)
{
    auto hashOptionalExponent = [&](const std::optional<int>& exponent) {
        checksum.addBool(exponent.has_value());
        if (exponent)
            checksum.addI32(*exponent);
    };
    hashOptionalExponent(type.length);
    hashOptionalExponent(type.angle);
    hashOptionalExponent(type.time);
    hashOptionalExponent(type.frequency);
    hashOptionalExponent(type.resolution);
    hashOptionalExponent(type.flex);
    hashOptionalExponent(type.percent);
    checksum.addBool(static_cast<bool>(type.percentHint));
    if (type.percentHint)
        checksum.addU32(static_cast<uint32_t>(*type.percentHint));
}

TestPageHarness loadTestPage(WTF::ASCIILiteral html)
{
    auto harness = TestPageHarness::create();
    harness.loadHTML(WTF::String::fromLatin1(html.characters()));
    return harness;
}

using PropertyMapInputItem = WTF::Variant<WTF::Ref<WebCore::CSSStyleValue>, WTF::String>;

WTF::FixedVector<PropertyMapInputItem> makeSinglePropertyItem(WTF::String&& value)
{
    return WTF::FixedVector<PropertyMapInputItem> { PropertyMapInputItem { WTF::move(value) } };
}

WTF::FixedVector<PropertyMapInputItem> makeSinglePropertyItem(WTF::Ref<WebCore::CSSStyleValue>&& value)
{
    return WTF::FixedVector<PropertyMapInputItem> { PropertyMapInputItem { WTF::move(value) } };
}

void hashStyleValue(Checksum& checksum, WebCore::CSSStyleValue& value, std::optional<WebCore::CSSPropertyID> propertyID = std::nullopt)
{
    checksum.addU32(static_cast<uint32_t>(value.styleValueType()));
    WTF::String serialized = value.toString();
    checksum.addString(serialized);

    const auto& serializationContext = WebCore::CSS::defaultSerializationContext();
    WTF::RefPtr<WebCore::CSSValue> cssValue = propertyID
        ? value.toCSSValueWithProperty(*propertyID)
        : value.toCSSValue();
    checksum.addBool(static_cast<bool>(cssValue));
    if (cssValue)
        checksum.addString(cssValue->cssText(serializationContext));
}

void hashStyleValueOrUndefined(Checksum& checksum, const WebCore::StylePropertyMapReadOnly::CSSStyleValueOrUndefined& value)
{
    WTF::switchOn(value,
        [&](std::monostate) {
            checksum.addByte(0x00);
        },
        [&](const WTF::Ref<WebCore::CSSStyleValue>& styleValue) {
            hashStyleValue(checksum, styleValue.get());
        });
}

void hashNumericResult(Checksum& checksum, WebCore::ExceptionOr<WTF::Ref<WebCore::CSSNumericValue>>& result, std::optional<WebCore::CSSPropertyID> propertyID = std::nullopt)
{
    if (result.hasException()) {
        checksum.addException(result.exception().code());
        return;
    }
    WTF::Ref<WebCore::CSSNumericValue> numeric = result.releaseReturnValue();
    hashNumericType(checksum, numeric->type());
    hashStyleValue(checksum, numeric.get(), propertyID);
}

void hashMatrix(Checksum& checksum, const WebCore::DOMMatrixReadOnly& matrix)
{
    checksum.addBool(matrix.is2D());
    checksum.addBool(matrix.isIdentity());
    checksum.addDouble(matrix.m11());
    checksum.addDouble(matrix.m12());
    checksum.addDouble(matrix.m13());
    checksum.addDouble(matrix.m14());
    checksum.addDouble(matrix.m21());
    checksum.addDouble(matrix.m22());
    checksum.addDouble(matrix.m23());
    checksum.addDouble(matrix.m24());
    checksum.addDouble(matrix.m31());
    checksum.addDouble(matrix.m32());
    checksum.addDouble(matrix.m33());
    checksum.addDouble(matrix.m34());
    checksum.addDouble(matrix.m41());
    checksum.addDouble(matrix.m42());
    checksum.addDouble(matrix.m43());
    checksum.addDouble(matrix.m44());
}

template<typename VariantType>
void hashColorComponent(Checksum& checksum, VariantType&& component)
{
    WTF::switchOn(std::forward<VariantType>(component),
        [&](double number) {
            checksum.addByte(0x01);
            checksum.addDouble(number);
        },
        [&](const WTF::String& keyword) {
            checksum.addByte(0x02);
            checksum.addString(keyword);
        },
        [&](const WTF::Ref<WebCore::CSSNumericValue>& numeric) {
            checksum.addByte(0x03);
            hashNumericType(checksum, numeric->type());
            checksum.addString(numeric->toString());
        },
        [&](const WTF::Ref<WebCore::CSSOMKeywordValue>& keywordValue) {
            checksum.addByte(0x04);
            checksum.addString(keywordValue->toString());
        });
}

} // namespace

TEST(CSSTypedOMBench, StartUp)
{
}

TEST(CSSTypedOMBench, NumericParse)
{
    auto harness = loadTestPage("<!DOCTYPE html><div></div>"_s);
    WTF::Ref<WebCore::Document> document = harness.document();
    WTF::Vector<WTF::String> inputs = CSSTypedOMBenchData::buildNumericParseInputs();

    size_t passBytes = 0;
    for (const WTF::String& item : inputs)
        passBytes += item.sizeInBytes();

    runTypedOMShape("NumericParse"_s, passBytes, 1600, expectedNumericParseChecksum, [&] -> uint64_t {
        Checksum checksum;
        for (const WTF::String& expression : inputs) {
            WTF::String copy = expression;
            auto parsed = WebCore::CSSNumericValue::parse(document.get(), WTF::move(copy));
            hashNumericResult(checksum, parsed, WebCore::CSSPropertyID::Width);
        }
        return checksum.value();
    });
}

TEST(CSSTypedOMBench, MathSumProductSimplify)
{
    WebCore::strictCSSParserContext();

    constexpr size_t iterationsPerPass = 96;
    constexpr size_t passBytes = iterationsPerPass * 256;

    runTypedOMShape("MathSumProductSimplify"_s, passBytes, 820, expectedMathSumProductSimplifyChecksum, [&] -> uint64_t {
        Checksum checksum;
        CSSTypedOMBenchData::Random rng(0x4d41544853494d50ULL);

        for (size_t i = 0; i < iterationsPerPass; ++i) {
            double a = static_cast<double>(static_cast<int32_t>(rng.bounded(200)) - 80);
            double b = static_cast<double>(static_cast<int32_t>(rng.bounded(160)) - 40);
            double factor = static_cast<double>(rng.bounded(5) + 1);

            WTF::Ref<WebCore::CSSUnitValue> pxA = WebCore::CSSNumericFactory::px(a);
            WTF::Ref<WebCore::CSSUnitValue> pxB = WebCore::CSSNumericFactory::px(b);
            WTF::Ref<WebCore::CSSUnitValue> emVal = WebCore::CSSNumericFactory::em(1.5 + static_cast<double>(i % 4));
            WTF::Ref<WebCore::CSSUnitValue> pctVal = WebCore::CSSNumericFactory::percent(25.0 + static_cast<double>(i % 50));

            // Same-unit folding: pxA + pxB - 4px -> simplifies to a single CSSUnitValue.
            WTF::FixedVector<WebCore::CSSNumberish> addArgs {
                WebCore::CSSNumberish { WTF::Ref<WebCore::CSSNumericValue> { pxB } },
            };
            auto folded = pxA->add(WTF::move(addArgs));
            if (!folded.hasException()) {
                WTF::Ref<WebCore::CSSNumericValue> sumPx = folded.releaseReturnValue();
                WTF::FixedVector<WebCore::CSSNumberish> subArgs {
                    WebCore::CSSNumberish { WTF::Ref<WebCore::CSSNumericValue> { WebCore::CSSNumericFactory::px(4.0) } },
                };
                auto diffPx = sumPx->sub(WTF::move(subArgs));
                hashNumericResult(checksum, diffPx, WebCore::CSSPropertyID::Width);
            } else
                checksum.addException(folded.exception().code());

            // Nested CSSMathSum + CSSMathProduct + CSSMathNegate + CSSMathInvert construction & flattening.
            WTF::FixedVector<WebCore::CSSNumberish> innerSumItems {
                WebCore::CSSNumberish { WTF::Ref<WebCore::CSSNumericValue> { pxA } },
                WebCore::CSSNumberish { WTF::Ref<WebCore::CSSNumericValue> { emVal } },
                WebCore::CSSNumberish { WTF::Ref<WebCore::CSSNumericValue> { WebCore::CSSMathNegate::create(WebCore::CSSNumberish { WTF::Ref<WebCore::CSSNumericValue> { pctVal } }) } },
            };
            auto innerSum = WebCore::CSSMathSum::create(WTF::move(innerSumItems));
            if (innerSum.hasException()) {
                checksum.addException(innerSum.exception().code());
                continue;
            }
            WTF::Ref<WebCore::CSSMathSum> sumNode = innerSum.releaseReturnValue();
            hashNumericType(checksum, sumNode->type());
            hashStyleValue(checksum, sumNode.get(), WebCore::CSSPropertyID::MarginLeft);

            WTF::Ref<WebCore::CSSMathInvert> invFactor = WebCore::CSSMathInvert::create(WebCore::CSSNumberish { factor });
            WTF::FixedVector<WebCore::CSSNumberish> productItems {
                WebCore::CSSNumberish { WTF::Ref<WebCore::CSSNumericValue> { sumNode } },
                WebCore::CSSNumberish { factor + 1.0 },
                WebCore::CSSNumberish { WTF::Ref<WebCore::CSSNumericValue> { invFactor } },
            };
            auto productResult = WebCore::CSSMathProduct::create(WTF::move(productItems));
            if (!productResult.hasException()) {
                WTF::Ref<WebCore::CSSMathProduct> prodNode = productResult.releaseReturnValue();
                hashNumericType(checksum, prodNode->type());
                hashStyleValue(checksum, prodNode.get(), WebCore::CSSPropertyID::Width);

                WTF::FixedVector<WebCore::CSSNumberish> eqArgs {
                    WebCore::CSSNumberish { WTF::Ref<WebCore::CSSNumericValue> { prodNode } },
                };
                checksum.addBool(static_cast<WebCore::CSSNumericValue&>(prodNode.get()).equals(WTF::move(eqArgs)));
            } else
                checksum.addException(productResult.exception().code());

            // CSSMathMin / CSSMathMax / CSSMathClamp across same-unit and mixed-unit lengths.
            WTF::FixedVector<WebCore::CSSNumberish> minItems {
                WebCore::CSSNumberish { WTF::Ref<WebCore::CSSNumericValue> { pxA } },
                WebCore::CSSNumberish { WTF::Ref<WebCore::CSSNumericValue> { pxB } },
            };
            auto minResult = WebCore::CSSMathMin::create(WTF::move(minItems));
            if (!minResult.hasException()) {
                WTF::Ref<WebCore::CSSMathMin> minNode = minResult.releaseReturnValue();
                hashStyleValue(checksum, minNode.get(), WebCore::CSSPropertyID::Width);
            } else
                checksum.addException(minResult.exception().code());

            auto clampResult = WebCore::CSSMathClamp::create(
                WebCore::CSSNumberish { WTF::Ref<WebCore::CSSNumericValue> { WebCore::CSSNumericFactory::px(8.0) } },
                WebCore::CSSNumberish { WTF::Ref<WebCore::CSSNumericValue> { emVal } },
                WebCore::CSSNumberish { WTF::Ref<WebCore::CSSNumericValue> { WebCore::CSSNumericFactory::px(64.0) } });
            if (!clampResult.hasException()) {
                WTF::Ref<WebCore::CSSMathClamp> clampNode = clampResult.releaseReturnValue();
                hashStyleValue(checksum, clampNode.get(), WebCore::CSSPropertyID::FontSize);
            } else
                checksum.addException(clampResult.exception().code());

            // Error paths: division by zero (RangeError) and incompatible dimension addition (TypeError).
            if (!(i & 3U)) {
                WTF::FixedVector<WebCore::CSSNumberish> divZeroArgs { WebCore::CSSNumberish { 0.0 } };
                auto divZero = pxA->div(WTF::move(divZeroArgs));
                hashNumericResult(checksum, divZero);

                WTF::FixedVector<WebCore::CSSNumberish> mismatchArgs {
                    WebCore::CSSNumberish { WTF::Ref<WebCore::CSSNumericValue> { WebCore::CSSNumericFactory::deg(45.0) } },
                };
                auto badAdd = pxA->add(WTF::move(mismatchArgs));
                hashNumericResult(checksum, badAdd);
            }
        }
        return checksum.value();
    });
}

TEST(CSSTypedOMBench, UnitConversionToSum)
{
    auto harness = loadTestPage("<!DOCTYPE html><div></div>"_s);
    WTF::Ref<WebCore::Document> document = harness.document();
    std::span<const CSSTypedOMBenchData::ConversionCase> cases = CSSTypedOMBenchData::conversionCases();

    constexpr size_t roundsPerPass = 8;
    size_t singleRoundBytes = 0;
    for (const auto& entry : cases)
        singleRoundBytes += entry.expression.length() + entry.targetUnit.length() + entry.sumUnitA.length() + entry.sumUnitB.length();
    size_t passBytes = singleRoundBytes * roundsPerPass;

    runTypedOMShape("UnitConversionToSum"_s, passBytes, 1380, expectedUnitConversionToSumChecksum, [&] -> uint64_t {
        Checksum checksum;
        for (size_t round = 0; round < roundsPerPass; ++round) {
            for (const auto& entry : cases) {
                auto parsed = WebCore::CSSNumericValue::parse(document.get(), WTF::String::fromLatin1(entry.expression.characters()));
                if (parsed.hasException()) {
                    checksum.addException(parsed.exception().code());
                    continue;
                }
                WTF::Ref<WebCore::CSSNumericValue> numeric = parsed.releaseReturnValue();

                auto converted = numeric->to(WTF::String::fromLatin1(entry.targetUnit.characters()));
                if (converted.hasException())
                    checksum.addException(converted.exception().code());
                else {
                    WTF::Ref<WebCore::CSSUnitValue> unitValue = converted.releaseReturnValue();
                    hashNumericType(checksum, unitValue->type());
                    hashStyleValue(checksum, unitValue.get());
                }

                WTF::Vector<WTF::String> targetUnits;
                if (!entry.sumUnitA.isEmpty())
                    targetUnits.append(WTF::String::fromLatin1(entry.sumUnitA.characters()));
                if (!entry.sumUnitB.isEmpty())
                    targetUnits.append(WTF::String::fromLatin1(entry.sumUnitB.characters()));

                auto sumConverted = numeric->toSum(WTF::FixedVector<WTF::String> { WTF::move(targetUnits) });
                if (sumConverted.hasException())
                    checksum.addException(sumConverted.exception().code());
                else {
                    WTF::Ref<WebCore::CSSMathSum> mathSum = sumConverted.releaseReturnValue();
                    hashNumericType(checksum, mathSum->type());
                    hashStyleValue(checksum, mathSum.get());
                }
            }
        }
        return checksum.value();
    });
}

TEST(CSSTypedOMBench, TransformComponentsAndMatrix)
{
    auto harness = loadTestPage("<!DOCTYPE html><div></div>"_s);
    WTF::Ref<WebCore::Document> document = harness.document();
    std::span<const WTF::ASCIILiteral> parseInputs = CSSTypedOMBenchData::transformParseInputs();

    constexpr size_t roundsPerPass = 6;
    size_t passBytes = 0;
    for (WTF::ASCIILiteral item : parseInputs)
        passBytes += item.length();
    passBytes = (passBytes + 512) * roundsPerPass;

    runTypedOMShape("TransformComponentsAndMatrix"_s, passBytes, 1200, expectedTransformComponentsAndMatrixChecksum, [&] -> uint64_t {
        Checksum checksum;
        for (size_t round = 0; round < roundsPerPass; ++round) {
            // 1. Parse transform lists via CSSStyleValue::parse("transform", ...), inspect is2D(), serialize, and compute toMatrix().
            for (WTF::ASCIILiteral literal : parseInputs) {
                auto parsed = WebCore::CSSStyleValue::parse(document.get(), "transform"_s, WTF::String::fromLatin1(literal.characters()));
                if (parsed.hasException()) {
                    checksum.addException(parsed.exception().code());
                    continue;
                }
                WTF::Ref<WebCore::CSSStyleValue> styleValue = parsed.releaseReturnValue();
                hashStyleValue(checksum, styleValue.get(), WebCore::CSSPropertyID::Transform);
                if (auto* transformValue = dynamicDowncast<WebCore::CSSTransformValue>(styleValue)) {
                    checksum.addBool(transformValue->is2D());
                    auto matrixOrException = transformValue->toMatrix();
                    if (matrixOrException.hasException())
                        checksum.addException(matrixOrException.exception().code());
                    else {
                        WTF::Ref<WebCore::DOMMatrix> matrix = matrixOrException.releaseReturnValue();
                        hashMatrix(checksum, matrix.get());
                    }
                }
            }

            // 2. Programmatic construction across all 8 CSSTransformComponent types + mutation + error paths.
            double offset = static_cast<double>(round) * 2.5;
            auto translate2D = WebCore::CSSTranslate::create(
                WebCore::CSSNumericFactory::px(12.0 + offset),
                WebCore::CSSNumericFactory::px(-8.0 + offset),
                nullptr);
            auto rotate3D = WebCore::CSSRotate::create(
                WebCore::CSSNumberish { 0.0 },
                WebCore::CSSNumberish { 1.0 },
                WebCore::CSSNumberish { 0.0 },
                WebCore::CSSNumericFactory::deg(30.0 + offset));
            auto scale2D = WebCore::CSSScale::create(
                WebCore::CSSNumberish { 1.25 },
                WebCore::CSSNumberish { 0.75 },
                std::nullopt);
            auto skewXY = WebCore::CSSSkew::create(
                WebCore::CSSNumericFactory::deg(10.0),
                WebCore::CSSNumericFactory::deg(-5.0));
            auto skewXOnly = WebCore::CSSSkewX::create(WebCore::CSSNumericFactory::rad(0.25));
            auto skewYOnly = WebCore::CSSSkewY::create(WebCore::CSSNumericFactory::turn(0.125));
            auto perspectiveLen = WebCore::CSSPerspective::create(
                WebCore::CSSPerspectiveValue { WTF::Ref<WebCore::CSSNumericValue> { WebCore::CSSNumericFactory::px(600.0) } });
            WTF::Ref<WebCore::DOMMatrix> baseDomMatrix = WebCore::DOMMatrix::create(
                WebCore::TransformationMatrix { 1.0, 0.1, -0.1, 1.0, 4.0, 6.0 },
                WebCore::DOMMatrixReadOnly::Is2D::Yes);
            WTF::Ref<WebCore::CSSMatrixComponent> matrixComp = WebCore::CSSMatrixComponent::create(
                WTF::Ref<WebCore::DOMMatrixReadOnly> { baseDomMatrix },
                WebCore::CSSMatrixComponentOptions { true });

            WTF::Vector<WTF::Ref<WebCore::CSSTransformComponent>> components;
            if (!translate2D.hasException())
                components.append(translate2D.releaseReturnValue());
            if (!rotate3D.hasException())
                components.append(rotate3D.releaseReturnValue());
            if (!scale2D.hasException())
                components.append(scale2D.releaseReturnValue());
            if (!skewXY.hasException())
                components.append(skewXY.releaseReturnValue());
            if (!skewXOnly.hasException())
                components.append(skewXOnly.releaseReturnValue());
            if (!skewYOnly.hasException())
                components.append(skewYOnly.releaseReturnValue());
            if (!perspectiveLen.hasException())
                components.append(perspectiveLen.releaseReturnValue());
            components.append(WTF::move(matrixComp));

            auto combined = WebCore::CSSTransformValue::create(WTF::move(components));
            if (!combined.hasException()) {
                WTF::Ref<WebCore::CSSTransformValue> transformList = combined.releaseReturnValue();
                checksum.addBool(transformList->is2D());
                hashStyleValue(checksum, transformList.get(), WebCore::CSSPropertyID::Transform);
                auto combinedMatrix = transformList->toMatrix();
                if (combinedMatrix.hasException())
                    checksum.addException(combinedMatrix.exception().code());
                else
                    hashMatrix(checksum, combinedMatrix.releaseReturnValue().get());

                // Error path: out-of-range indexed replacement -> RangeError.
                auto badSet = transformList->setItem(99, WebCore::CSSMatrixComponent::create(WTF::Ref<WebCore::DOMMatrixReadOnly> { baseDomMatrix }));
                if (badSet.hasException())
                    checksum.addException(badSet.exception().code());
            }

            // Error paths: empty CSSTransformValue (TypeError) & relative length in toMatrix() (TypeError).
            auto emptyTransform = WebCore::CSSTransformValue::create(WTF::Vector<WTF::Ref<WebCore::CSSTransformComponent>> { });
            if (emptyTransform.hasException())
                checksum.addException(emptyTransform.exception().code());

            auto relTranslate = WebCore::CSSTranslate::create(
                WebCore::CSSNumericFactory::em(2.0),
                WebCore::CSSNumericFactory::px(4.0),
                nullptr);
            if (!relTranslate.hasException()) {
                WTF::Vector<WTF::Ref<WebCore::CSSTransformComponent>> relVec;
                relVec.append(relTranslate.releaseReturnValue());
                auto relTransform = WebCore::CSSTransformValue::create(WTF::move(relVec));
                if (!relTransform.hasException()) {
                    auto relMatrix = relTransform.releaseReturnValue()->toMatrix();
                    if (relMatrix.hasException())
                        checksum.addException(relMatrix.exception().code());
                }
            }
        }
        return checksum.value();
    });
}

TEST(CSSTypedOMBench, ColorValues)
{
    WebCore::strictCSSParserContext();

    constexpr size_t iterationsPerPass = 120;
    constexpr size_t passBytes = iterationsPerPass * 192;

    runTypedOMShape("ColorValues"_s, passBytes, 1180, expectedColorValuesChecksum, [&] -> uint64_t {
        Checksum checksum;
        for (size_t i = 0; i < iterationsPerPass; ++i) {
            double rVal = static_cast<double>((i * 17) % 256) / 255.0;
            double pctVal = static_cast<double>((i * 13) % 101);
            double degVal = static_cast<double>((i * 29) % 360);

            // CSSRGB with mixed numeric, percent, and "none" keyword channels + channel setter round-trip.
            auto rgbOrExc = WebCore::CSSRGB::create(
                WebCore::CSSColorRGBComp { rVal },
                WebCore::CSSColorRGBComp { WTF::Ref<WebCore::CSSNumericValue> { WebCore::CSSNumericFactory::percent(pctVal) } },
                WebCore::CSSColorRGBComp { "none"_s },
                WebCore::CSSColorPercent { 0.85 });
            if (rgbOrExc.hasException())
                checksum.addException(rgbOrExc.exception().code());
            else {
                WTF::Ref<WebCore::CSSRGB> rgb = rgbOrExc.releaseReturnValue();
                hashStyleValue(checksum, rgb.get());
                hashColorComponent(checksum, rgb->r());
                hashColorComponent(checksum, rgb->g());
                hashColorComponent(checksum, rgb->b());
                hashColorComponent(checksum, rgb->alpha());
                auto setRes = rgb->setB(WebCore::CSSColorRGBComp { 0.5 });
                checksum.addBool(!setRes.hasException());
                hashColorComponent(checksum, rgb->b());

                WTF::RefPtr<WebCore::CSSOMColorValue> converted = rgb->to(WebCore::CSSOMKeywordish { "srgb"_s });
                checksum.addBool(static_cast<bool>(converted));
                if (converted)
                    hashStyleValue(checksum, *converted);

                WTF::RefPtr<WebCore::CSSOMKeywordValue> space = rgb->colorSpace();
                checksum.addBool(static_cast<bool>(space));
                if (space)
                    hashStyleValue(checksum, *space);
            }

            // CSSHSL & CSSHWB.
            auto hslOrExc = WebCore::CSSHSL::create(
                WebCore::CSSColorAngle { WTF::Ref<WebCore::CSSNumericValue> { WebCore::CSSNumericFactory::deg(degVal) } },
                WebCore::CSSColorPercent { WTF::Ref<WebCore::CSSNumericValue> { WebCore::CSSNumericFactory::percent(pctVal) } },
                WebCore::CSSColorPercent { 0.5 },
                WebCore::CSSColorPercent { 1.0 });
            if (!hslOrExc.hasException()) {
                WTF::Ref<WebCore::CSSHSL> hsl = hslOrExc.releaseReturnValue();
                hashColorComponent(checksum, hsl->h());
                hashColorComponent(checksum, hsl->s());
                hashColorComponent(checksum, hsl->l());
            } else
                checksum.addException(hslOrExc.exception().code());

            auto hwbOrExc = WebCore::CSSHWB::create(
                WTF::Ref<WebCore::CSSNumericValue> { WebCore::CSSNumericFactory::deg(degVal) },
                WebCore::CSSNumberish { WTF::Ref<WebCore::CSSNumericValue> { WebCore::CSSNumericFactory::percent(20.0) } },
                WebCore::CSSNumberish { 0.3 },
                WebCore::CSSNumberish { 1.0 });
            if (!hwbOrExc.hasException()) {
                WTF::Ref<WebCore::CSSHWB> hwb = hwbOrExc.releaseReturnValue();
                checksum.addString(hwb->h().toString());
            } else
                checksum.addException(hwbOrExc.exception().code());

            // Perceptual color spaces: CSSLCH, CSSOKLCH, CSSLab, CSSOKLab, CSSOMColor.
            auto oklchOrExc = WebCore::CSSOKLCH::create(
                WebCore::CSSColorPercent { 0.7 },
                WebCore::CSSColorPercent { 0.15 },
                WebCore::CSSColorAngle { WTF::Ref<WebCore::CSSNumericValue> { WebCore::CSSNumericFactory::deg(degVal) } },
                WebCore::CSSColorPercent { "none"_s });
            if (!oklchOrExc.hasException()) {
                WTF::Ref<WebCore::CSSOKLCH> oklch = oklchOrExc.releaseReturnValue();
                hashColorComponent(checksum, oklch->l());
                hashColorComponent(checksum, oklch->c());
                hashColorComponent(checksum, oklch->h());
                hashColorComponent(checksum, oklch->alpha());
            } else
                checksum.addException(oklchOrExc.exception().code());

            auto labOrExc = WebCore::CSSLab::create(
                WebCore::CSSColorPercent { WTF::Ref<WebCore::CSSNumericValue> { WebCore::CSSNumericFactory::percent(pctVal) } },
                WebCore::CSSColorNumber { -24.5 },
                WebCore::CSSColorNumber { 38.25 },
                WebCore::CSSColorPercent { 1.0 });
            if (!labOrExc.hasException()) {
                WTF::Ref<WebCore::CSSLab> lab = labOrExc.releaseReturnValue();
                hashColorComponent(checksum, lab->a());
                hashColorComponent(checksum, lab->b());
            } else
                checksum.addException(labOrExc.exception().code());

            auto oklabOrExc = WebCore::CSSOKLab::create(
                WebCore::CSSColorPercent { 0.62 },
                WebCore::CSSColorNumber { 0.11 },
                WebCore::CSSColorNumber { -0.08 },
                WebCore::CSSColorPercent { 0.9 });
            if (!oklabOrExc.hasException()) {
                WTF::Ref<WebCore::CSSOKLab> oklab = oklabOrExc.releaseReturnValue();
                hashColorComponent(checksum, oklab->l());
            } else
                checksum.addException(oklabOrExc.exception().code());

            auto lchOrExc = WebCore::CSSLCH::create(
                WebCore::CSSColorPercent { 0.8 },
                WebCore::CSSColorPercent { 0.4 },
                WebCore::CSSColorAngle { "none"_s },
                WebCore::CSSColorPercent { 1.0 });
            if (!lchOrExc.hasException()) {
                WTF::Ref<WebCore::CSSLCH> lch = lchOrExc.releaseReturnValue();
                hashColorComponent(checksum, lch->h());
            } else
                checksum.addException(lchOrExc.exception().code());

            WTF::Vector<WebCore::CSSColorPercent> channels;
            channels.append(WebCore::CSSColorPercent { rVal });
            channels.append(WebCore::CSSColorPercent { 0.5 });
            channels.append(WebCore::CSSColorPercent { 0.25 });
            WTF::Ref<WebCore::CSSOMColor> genericColor = WebCore::CSSOMColor::create(
                WebCore::CSSOMKeywordish { "display-p3"_s },
                WTF::move(channels),
                WebCore::CSSNumberish { 1.0 });
            checksum.addU32(static_cast<uint32_t>(static_cast<const WebCore::CSSStyleValue&>(genericColor.get()).styleValueType()));

            // CSSOMColorValue::parse entry point + error paths (invalid unit types & non-"none" keywords).
            auto parsedColor = WebCore::CSSOMColorValue::parse("rgb(10 20 30 / 50%)"_s);
            checksum.addBool(parsedColor.has_value());
            if (parsedColor) {
                WTF::switchOn(*parsedColor,
                    [&](WTF::Ref<WebCore::CSSOMColorValue>& colorRef) {
                        hashStyleValue(checksum, colorRef.get());
                    },
                    [&](WTF::Ref<WebCore::CSSStyleValue>& styleRef) {
                        hashStyleValue(checksum, styleRef.get());
                    });
            }

            if (!(i & 3U)) {
                // Invalid angle unit (px) for hue -> SyntaxError, and invalid keyword ("auto") -> SyntaxError.
                auto badHue = WebCore::CSSHSL::create(
                    WebCore::CSSColorAngle { WTF::Ref<WebCore::CSSNumericValue> { WebCore::CSSNumericFactory::px(10.0) } },
                    WebCore::CSSColorPercent { 0.5 },
                    WebCore::CSSColorPercent { 0.5 },
                    WebCore::CSSColorPercent { 1.0 });
                if (badHue.hasException())
                    checksum.addException(badHue.exception().code());

                auto badKeyword = WebCore::CSSRGB::create(
                    WebCore::CSSColorRGBComp { "auto"_s },
                    WebCore::CSSColorRGBComp { 0.0 },
                    WebCore::CSSColorRGBComp { 0.0 },
                    WebCore::CSSColorPercent { 1.0 });
                if (badKeyword.hasException())
                    checksum.addException(badKeyword.exception().code());
            }
        }
        return checksum.value();
    });
}

TEST(CSSTypedOMBench, UnparsedAndVariableValues)
{
    auto harness = loadTestPage("<!DOCTYPE html><div></div>"_s);
    WTF::Ref<WebCore::Document> document = harness.document();
    std::span<const WTF::ASCIILiteral> inputs = CSSTypedOMBenchData::unparsedParseInputs();

    constexpr size_t roundsPerPass = 12;
    size_t singleBytes = 0;
    for (WTF::ASCIILiteral item : inputs)
        singleBytes += item.length();
    size_t passBytes = (singleBytes + 128) * roundsPerPass;

    runTypedOMShape("UnparsedAndVariableValues"_s, passBytes, 900, expectedUnparsedAndVariableValuesChecksum, [&] -> uint64_t {
        Checksum checksum;
        for (size_t round = 0; round < roundsPerPass; ++round) {
            for (WTF::ASCIILiteral literal : inputs) {
                auto parsed = WebCore::CSSStyleValue::parse(document.get(), "--custom-token-stream"_s, WTF::String::fromLatin1(literal.characters()));
                if (parsed.hasException()) {
                    checksum.addException(parsed.exception().code());
                    continue;
                }
                WTF::Ref<WebCore::CSSStyleValue> value = parsed.releaseReturnValue();
                hashStyleValue(checksum, value.get());
                if (auto* unparsed = dynamicDowncast<WebCore::CSSUnparsedValue>(value)) {
                    size_t segCount = unparsed->length();
                    checksum.addU32(static_cast<uint32_t>(segCount));
                    for (size_t idx = 0; idx < segCount; ++idx) {
                        auto seg = unparsed->item(idx);
                        checksum.addBool(seg.has_value());
                        if (seg) {
                            WTF::switchOn(*seg,
                                [&](const WTF::String& text) {
                                    checksum.addByte(0x10);
                                    checksum.addString(text);
                                },
                                [&](const WTF::Ref<WebCore::CSSOMVariableReferenceValue>& varRef) {
                                    checksum.addByte(0x20);
                                    checksum.addString(varRef->variable());
                                    checksum.addString(varRef->toString());
                                });
                        }
                    }
                }
            }

            // Direct construction, mutation, and error paths for CSSUnparsedValue, CSSOMVariableReferenceValue, and CSSOMKeywordValue.
            WTF::Vector<WebCore::CSSUnparsedSegment> fallbackSegments;
            fallbackSegments.append(WebCore::CSSUnparsedSegment { "12px"_s });
            WTF::Ref<WebCore::CSSUnparsedValue> fallback = WebCore::CSSUnparsedValue::create(WTF::move(fallbackSegments));

            auto varRefOrExc = WebCore::CSSOMVariableReferenceValue::create("--accent"_s, WTF::RefPtr<WebCore::CSSUnparsedValue> { fallback.ptr() });
            if (!varRefOrExc.hasException()) {
                WTF::Ref<WebCore::CSSOMVariableReferenceValue> varRef = varRefOrExc.releaseReturnValue();
                checksum.addString(varRef->toString());

                WTF::Vector<WebCore::CSSUnparsedSegment> outerSegments;
                outerSegments.append(WebCore::CSSUnparsedSegment { "1px solid "_s });
                outerSegments.append(WebCore::CSSUnparsedSegment { varRef });
                WTF::Ref<WebCore::CSSUnparsedValue> outer = WebCore::CSSUnparsedValue::create(WTF::move(outerSegments));
                hashStyleValue(checksum, outer.get());

                auto okReplace = outer->setItem(0, WebCore::CSSUnparsedSegment { "2px dashed "_s });
                checksum.addBool(!okReplace.hasException());
                hashStyleValue(checksum, outer.get());

                // Out-of-bounds setItem -> RangeError.
                auto badReplace = outer->setItem(10, WebCore::CSSUnparsedSegment { "x"_s });
                if (badReplace.hasException())
                    checksum.addException(badReplace.exception().code());

                // Invalid variable prefix -> TypeError.
                auto badVarSet = varRef->setVariable("missing-dashes"_s);
                if (badVarSet.hasException())
                    checksum.addException(badVarSet.exception().code());
            }

            auto badVarCreate = WebCore::CSSOMVariableReferenceValue::create("bad"_s, nullptr);
            if (badVarCreate.hasException())
                checksum.addException(badVarCreate.exception().code());

            auto keywordOk = WebCore::CSSOMKeywordValue::create("space-between"_s);
            if (!keywordOk.hasException())
                hashStyleValue(checksum, keywordOk.releaseReturnValue().get());

            auto keywordEmpty = WebCore::CSSOMKeywordValue::create(WTF::emptyString());
            if (keywordEmpty.hasException())
                checksum.addException(keywordEmpty.exception().code());
        }
        return checksum.value();
    });
}

TEST(CSSTypedOMBench, StylePropertyMapRoundTrip)
{
    auto harness = loadTestPage("<!DOCTYPE html><style id='sheet'>.card { width: 100px; --base: 8px; }</style><div id='target' class='card'></div>"_s);
    WTF::Ref<WebCore::Document> document = harness.document();

    WTF::RefPtr<WebCore::Element> styleElBase = document->getElementById(WTF::AtomString { "sheet"_s });
    WTF::RefPtr<WebCore::Element> targetElBase = document->getElementById(WTF::AtomString { "target"_s });
    ASSERT_TRUE(styleElBase);
    ASSERT_TRUE(targetElBase);

    auto* htmlStyle = dynamicDowncast<WebCore::HTMLStyleElement>(*styleElBase);
    auto* targetElement = dynamicDowncast<WebCore::StyledElement>(*targetElBase);
    ASSERT_TRUE(htmlStyle);
    ASSERT_TRUE(targetElement);
    ASSERT_TRUE(htmlStyle->sheet());
    WTF::RefPtr<WebCore::CSSRuleList> ruleList = htmlStyle->sheet()->cssRules();
    ASSERT_TRUE(ruleList && ruleList->length() >= 1);
    auto* styleRule = dynamicDowncast<WebCore::CSSStyleRule>(ruleList->item(0));
    ASSERT_TRUE(styleRule);

    WTF::Ref<WebCore::StylePropertyMap> inlineMap = targetElement->ensureAttributeStyleMap();
    WTF::Ref<WebCore::StylePropertyMap> declaredMap = styleRule->styleMap();
    WTF::Ref<WebCore::StylePropertyMapReadOnly> computedMap = targetElement->computedStyleMap();

    std::span<const CSSTypedOMBenchData::PropertyMapOperation> ops = CSSTypedOMBenchData::propertyMapOperations();
    size_t passBytes = 0;
    for (const auto& op : ops)
        passBytes += (op.property.length() + op.firstValue.length() + op.secondValue.length()) * 2;
    passBytes += 512;

    inlineMap->clear();
    declaredMap->clear();
    document->updateStyleIfNeeded();

    runTypedOMShape("StylePropertyMapRoundTrip"_s, passBytes, 2000, expectedStylePropertyMapRoundTripChecksum, [&] -> uint64_t {
        Checksum checksum;
        inlineMap->clear();
        declaredMap->clear();

        auto exerciseWritableMap = [&](WebCore::StylePropertyMap& propMap) {
            for (const auto& op : ops) {
                WTF::AtomString propAtom { op.property };
                auto setResult = propMap.set(document.get(), propAtom, makeSinglePropertyItem(WTF::String::fromLatin1(op.firstValue.characters())));
                if (setResult.hasException()) {
                    checksum.addException(setResult.exception().code());
                    continue;
                }

                auto hasResult = propMap.has(document.get(), propAtom);
                if (!hasResult.hasException())
                    checksum.addBool(hasResult.releaseReturnValue());

                auto getResult = propMap.get(document.get(), propAtom);
                if (getResult.hasException())
                    checksum.addException(getResult.exception().code());
                else
                    hashStyleValueOrUndefined(checksum, getResult.returnValue());

                // Exercise append() on both valid list-valued properties and non-list error paths.
                if (!op.secondValue.isEmpty()) {
                    auto appendResult = propMap.append(document.get(), propAtom, makeSinglePropertyItem(WTF::String::fromLatin1(op.secondValue.characters())));
                    if (appendResult.hasException())
                        checksum.addException(appendResult.exception().code());
                    else {
                        auto allResult = propMap.getAll(document.get(), propAtom);
                        if (!allResult.hasException()) {
                            auto allValues = allResult.releaseReturnValue();
                            checksum.addU32(static_cast<uint32_t>(allValues.size()));
                            for (const WTF::RefPtr<WebCore::CSSStyleValue>& item : allValues) {
                                if (item)
                                    checksum.addString(item->toString());
                            }
                        }
                    }
                }
            }

            // Typed CSSUnitValue out-of-range calc()-wrapping path (negative width) + mismatched associated property error path.
            auto negSet = propMap.set(document.get(), WTF::AtomString { "width"_s }, makeSinglePropertyItem(WTF::Ref<WebCore::CSSStyleValue> { WebCore::CSSNumericFactory::px(-20.0) }));
            checksum.addBool(!negSet.hasException());
            auto negGet = propMap.get(document.get(), WTF::AtomString { "width"_s });
            if (!negGet.hasException())
                hashStyleValueOrUndefined(checksum, negGet.returnValue());

            auto shorthandParsed = WebCore::CSSStyleValue::parse(document.get(), "border"_s, "1px solid red"_s);
            if (!shorthandParsed.hasException()) {
                auto mismatchSet = propMap.set(document.get(), WTF::AtomString { "margin"_s }, makeSinglePropertyItem(shorthandParsed.releaseReturnValue()));
                if (mismatchSet.hasException())
                    checksum.addException(mismatchSet.exception().code());
            }

            checksum.addU32(propMap.size());
            auto iterator = propMap.createIterator(document.ptr());
            while (auto entry = iterator.next()) {
                checksum.addString(entry->key);
                checksum.addU32(static_cast<uint32_t>(entry->value.size()));
            }
        };

        exerciseWritableMap(inlineMap.get());
        exerciseWritableMap(declaredMap.get());

        // Read computed style reification after inline + declared rule mutations.
        static constexpr std::array<WTF::ASCIILiteral, 6> computedQueries {
            "width"_s, "height"_s, "opacity"_s, "display"_s, "transform"_s, "--theme-gap"_s,
        };
        for (WTF::ASCIILiteral prop : computedQueries) {
            auto compVal = computedMap->get(document.get(), WTF::AtomString { prop });
            if (compVal.hasException())
                checksum.addException(compVal.exception().code());
            else
                hashStyleValueOrUndefined(checksum, compVal.returnValue());
        }

        // Remove & verify cleanup.
        auto remRes = inlineMap->remove(document.get(), WTF::AtomString { "opacity"_s });
        checksum.addBool(!remRes.hasException());
        auto hasAfterRemove = inlineMap->has(document.get(), WTF::AtomString { "opacity"_s });
        if (!hasAfterRemove.hasException())
            checksum.addBool(hasAfterRemove.releaseReturnValue());
        inlineMap->clear();
        declaredMap->clear();
        checksum.addU32(inlineMap->size());
        checksum.addU32(declaredMap->size());

        return checksum.value();
    });
}

TEST(CSSTypedOMBench, MixedRealisticWorkload)
{
    auto harness = loadTestPage("<!DOCTYPE html><style id='s'>.item { width: 200px; height: 60px; }</style><div id='item' class='item'></div>"_s);
    WTF::Ref<WebCore::Document> document = harness.document();
    WTF::RefPtr<WebCore::Element> itemBase = document->getElementById(WTF::AtomString { "item"_s });
    ASSERT_TRUE(itemBase);
    auto* itemElement = dynamicDowncast<WebCore::StyledElement>(*itemBase);
    ASSERT_TRUE(itemElement);

    WTF::Ref<WebCore::StylePropertyMap> inlineMap = itemElement->ensureAttributeStyleMap();
    WTF::Ref<WebCore::StylePropertyMapReadOnly> computedMap = itemElement->computedStyleMap();

    constexpr size_t framesPerPass = 32;
    constexpr size_t passBytes = framesPerPass * 384;

    runTypedOMShape("MixedRealisticWorkload"_s, passBytes, 200, expectedMixedRealisticWorkloadChecksum, [&] -> uint64_t {
        Checksum checksum;
        for (size_t frame = 0; frame < framesPerPass; ++frame) {
            double progress = static_cast<double>(frame) / static_cast<double>(framesPerPass);

            // 1. Parse responsive layout expression, add dynamic delta, and normalize via toSum().
            auto baseWidth = WebCore::CSSNumericValue::parse(document.get(), "calc(50% + 24px)"_s);
            if (!baseWidth.hasException()) {
                WTF::Ref<WebCore::CSSNumericValue> widthExpr = baseWidth.releaseReturnValue();
                WTF::FixedVector<WebCore::CSSNumberish> deltaArgs {
                    WebCore::CSSNumberish { WTF::Ref<WebCore::CSSNumericValue> { WebCore::CSSNumericFactory::px(progress * 40.0) } },
                };
                auto updatedWidth = widthExpr->add(WTF::move(deltaArgs));
                if (!updatedWidth.hasException()) {
                    WTF::Ref<WebCore::CSSNumericValue> sumWidth = updatedWidth.releaseReturnValue();
                    auto canonicalSum = sumWidth->toSum(WTF::FixedVector<WTF::String> { });
                    if (!canonicalSum.hasException()) {
                        WTF::Ref<WebCore::CSSMathSum> canonical = canonicalSum.releaseReturnValue();
                        (void)inlineMap->set(document.get(), WTF::AtomString { "width"_s }, makeSinglePropertyItem(WTF::Ref<WebCore::CSSStyleValue> { WTF::move(canonical) }));
                    }
                }
            }

            // 2. Build frame CSSTransformValue, evaluate 4x4 matrix, and commit to inline StylePropertyMap.
            auto tx = WebCore::CSSTranslate::create(
                WebCore::CSSNumericFactory::px(progress * 120.0),
                WebCore::CSSNumericFactory::px(progress * -16.0),
                nullptr);
            auto rot = WebCore::CSSRotate::create(WebCore::CSSNumericFactory::deg(progress * 90.0));
            auto sc = WebCore::CSSScale::create(
                WebCore::CSSNumberish { 1.0 + progress * 0.25 },
                WebCore::CSSNumberish { 1.0 + progress * 0.25 },
                std::nullopt);
            if (!tx.hasException() && !rot.hasException() && !sc.hasException()) {
                WTF::Vector<WTF::Ref<WebCore::CSSTransformComponent>> comps;
                comps.append(tx.releaseReturnValue());
                comps.append(rot.releaseReturnValue());
                comps.append(sc.releaseReturnValue());
                auto transformVal = WebCore::CSSTransformValue::create(WTF::move(comps));
                if (!transformVal.hasException()) {
                    WTF::Ref<WebCore::CSSTransformValue> tf = transformVal.releaseReturnValue();
                    auto mat = tf->toMatrix();
                    if (!mat.hasException())
                        hashMatrix(checksum, mat.releaseReturnValue().get());
                    (void)inlineMap->set(document.get(), WTF::AtomString { "transform"_s }, makeSinglePropertyItem(WTF::Ref<WebCore::CSSStyleValue> { WTF::move(tf) }));
                }
            }

            // 3. Parse custom property with var() fallback and read back inline + computed style values.
            WTF::String tokenExpr = WTF::makeString("calc(var(--step, 4px) * "_s, frame + 1, ')');
            auto customVal = WebCore::CSSStyleValue::parse(document.get(), "--frame-offset"_s, WTF::move(tokenExpr));
            if (!customVal.hasException())
                (void)inlineMap->set(document.get(), WTF::AtomString { "--frame-offset"_s }, makeSinglePropertyItem(customVal.releaseReturnValue()));

            auto inlineWidth = inlineMap->get(document.get(), WTF::AtomString { "width"_s });
            if (!inlineWidth.hasException())
                hashStyleValueOrUndefined(checksum, inlineWidth.returnValue());

            auto computedTransform = computedMap->get(document.get(), WTF::AtomString { "transform"_s });
            if (!computedTransform.hasException())
                hashStyleValueOrUndefined(checksum, computedTransform.returnValue());
        }
        inlineMap->clear();
        return checksum.value();
    });
}

} // namespace TestWebKitAPI
