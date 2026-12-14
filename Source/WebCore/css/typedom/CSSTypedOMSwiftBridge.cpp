/*
 * Copyright (C) 2019-2026 Apple Inc. All rights reserved.
 * Copyright (C) 2024-2026 Samuel Weinig <sam@webkit.org>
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
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY,
 * OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
 * THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "config.h"
#include "CSSTypedOMSwiftBridge.h"

#include "CSSCalcTree+ComputedStyleDependencies.h"
#include "CSSCalcTree+Parser.h"
#include "CSSCalcTree+Simplification.h"
#include "CSSCalcTree.h"
#include "CSSCalcValue.h"
#include "CSSMathClamp.h"
#include "CSSMathInvert.h"
#include "CSSMathMax.h"
#include "CSSMathMin.h"
#include "CSSMathNegate.h"
#include "CSSMathProduct.h"
#include "CSSMathSum.h"
#include "CSSNumericFactory.h"
#include "CSSParserContext.h"
#include "CSSParserFastPaths.h"
#include "CSSPrimitiveValue.h"
#include "CSSPropertyParserState.h"
#include "CSSTokenizer.h"
#include "ComputedStyleDependencies.h"
#include "WebCore-Swift.h"
#include <wtf/TZoneMallocInlines.h>
#include <wtf/text/MakeString.h>
#include <wtf/text/StringBuilder.h>

namespace WebCore {

WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSUnitValue);
WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSNumericValue);
WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSNumericArray);
WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSMathSum);
WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSMathProduct);
WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSMathNegate);
WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSMathInvert);
WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSMathMin);
WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSMathMax);
WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSMathClamp);

// FIXME: Remove CSSCalcSwiftNumericValueBuilder when CSSCalcSerialization.swift drops cssCalcReify.
bool CSSCalcSwiftNumericValueBuilder::pushUnitValue(double, uint16_t)
{
    RELEASE_ASSERT_NOT_REACHED();
}

bool CSSCalcSwiftNumericValueBuilder::pushOperation(uint8_t, uint32_t)
{
    RELEASE_ASSERT_NOT_REACHED();
}

static CSSTypedOMNumericList rectifyNumberishes(FixedVector<CSSNumberish>&& numberishes)
{
    return { WTF::map(WTF::move(numberishes), CSSNumericValue::rectifyNumberish) };
}

CSSTypedOMNumericType cssTypedOMNumericBridgeType(const CSSNumericValue& value)
{
    return { { value.type().length.value_or(INT32_MIN), value.type().angle.value_or(INT32_MIN), value.type().time.value_or(INT32_MIN), value.type().frequency.value_or(INT32_MIN), value.type().resolution.value_or(INT32_MIN), value.type().flex.value_or(INT32_MIN), value.type().percent.value_or(INT32_MIN) }, value.type().percentHint ? static_cast<uint8_t>(*value.type().percentHint) : uint8_t { 0xFF }, true };
}

static std::optional<CSSNumericType> fromBridgeType(CSSTypedOMNumericType raw)
{
    if (!raw.valid)
        return std::nullopt;
    CSSNumericType out;
    for (uint8_t i = 0; i < 7; ++i)
        out.valueForType(static_cast<CSSNumericBaseType>(i)) = std::span<const int32_t, 7> { raw.exponents }[i] != std::numeric_limits<int32_t>::min() ? CSSNumericType::BaseTypeStorage { std::span<const int32_t, 7> { raw.exponents }[i] } : CSSNumericType::BaseTypeStorage { };
    out.percentHint = raw.percentHint != 0xFF ? Markable<CSSNumericBaseType> { static_cast<CSSNumericBaseType>(raw.percentHint) } : Markable<CSSNumericBaseType> { };
    return out;
}

String cssTypedOMFormatNumber(double value, bool cssFormatted)
{
    return cssFormatted ? makeString(FormattedCSSNumber::create(value)) : makeString(value);
}

// MARK: - CSSUnitValue

CSSUnitValue::CSSUnitValue(double value, CSSUnitType unit)
    : CSSNumericValue(CSSNumericType::create(unit).value_or(CSSNumericType()))
    , m_value(value)
    , m_unit(unit)
{
}

CSSUnitType CSSUnitValue::parseUnit(const String& unit)
{
    return cssTypedOMUnitParseUnit(unit);
}

ExceptionOr<Ref<CSSUnitValue>> CSSUnitValue::create(double value, const String& unit)
{
    return cssTypedOMUnwrap<CSSUnitValue>(cssTypedOMUnitCreate(value, unit));
}

void CSSUnitValue::serialize(StringBuilder& builder, OptionSet<SerializationArguments>) const
{
    builder.append(FormattedCSSNumber::create(m_value), unitTypeString(m_unit));
}

ExceptionOr<Ref<CSSUnitValue>> CSSUnitValue::reifyValue(Document&, const CSSValue& cssValue)
{
    auto raw = is<CSSPrimitiveValue>(cssValue) ? downcast<CSSPrimitiveValue>(cssValue).raw() : std::nullopt;
    return cssTypedOMUnwrap<CSSUnitValue>(cssTypedOMUnitReifyValue(raw ? raw->value : 0.0, raw ? raw->unit : CSSUnitType::Unknown, raw.has_value()));
}

RefPtr<CSSValue> CSSUnitValue::toCSSValueWithProperty(CSSPropertyID propertyID) const
{
    auto plan = cssTypedOMUnitCSSValuePlan(propertyID, m_value, m_unit, CSSParserFastPaths::lengthValueRangeForPropertiesSupportingSimpleLengths(propertyID) == CSS::Nonnegative);
    if (plan == 0xFF)
        return toCSSValue();
    auto tree = toCalcTree(true);
    RELEASE_ASSERT(tree);
    return tree->type.matches(static_cast<CSS::Category>(plan & 0x7F)) ? RefPtr<CSSValue> { CSSPrimitiveValue::create(CSSCalc::Value::create(static_cast<CSS::Category>(plan & 0x7F), (plan & 0x80) ? CSS::Nonnegative : CSS::All, WTF::move(*tree))) } : nullptr;
}

// MARK: - CSSNumericValue

std::optional<CSSCalc::Tree> CSSNumericValue::toCalcTree(bool wrapInSum) const
{
    CSSCalc::TreeStorage storage;
    CSSCalc::SwiftOutputState output { storage };
    auto result = cssCalcConvertTypedOM(toCSSCalcRef().get(), output, wrapInSum);
    if (!result.ok)
        return std::nullopt;
    RELEASE_ASSERT(!storage.nodes.isEmpty());
    return CSSCalc::Tree { .storage = WTF::move(storage), .type = std::bit_cast<CSSCalc::Type>(result.typeBits), .stage = CSSCalc::Stage::Specified };
}

Ref<CSSNumericValue> CSSNumericValue::rectifyNumberish(CSSNumberish&& numberish)
{
    return WTF::switchOn(numberish,
        [](Ref<CSSNumericValue>& value) {
            return value;
        },
        [](double value) {
            return Ref<CSSNumericValue> { CSSNumericFactory::number(value) };
        }
    );
}

ExceptionOr<Ref<CSSNumericValue>> CSSNumericValue::reifyValue(Document& document, const CSSValue& cssValue)
{
    RefPtr primitiveValue = dynamicDowncast<CSSPrimitiveValue>(cssValue);
    if (!primitiveValue)
        return Exception { ExceptionCode::TypeError };
    return reifyValue(document, *primitiveValue);
}

ExceptionOr<Ref<CSSNumericValue>> CSSNumericValue::reifyValue(Document&, const CSSPrimitiveValue& primitiveValue)
{
    return WTF::switchOn(primitiveValue,
        [&](const CSSPrimitiveValue::Calc& calc) -> ExceptionOr<Ref<CSSNumericValue>> {
            return reifyMathExpression(calc);
        },
        [&](const CSSPrimitiveValue::Raw& raw) -> ExceptionOr<Ref<CSSNumericValue>> {
            return cssTypedOMUnwrap<CSSNumericValue>(cssTypedOMUnitReifyValue(raw.value, raw.unit, true));
        }
    );
}

ExceptionOr<Ref<CSSNumericValue>> CSSNumericValue::reifyMathExpression(const CSS::UnevaluatedCalcBase& calc)
{
    return CSSNumericValue::reifyMathExpression(calc.calcValue().tree());
}

ExceptionOr<Ref<CSSNumericValue>> CSSNumericValue::reifyMathExpression(const CSSCalc::Tree& tree)
{
    return cssTypedOMUnwrap<CSSNumericValue>(cssTypedOMReifyCalcTree(tree.storage.nodes.span()));
}

ExceptionOr<Ref<CSSNumericValue>> CSSNumericValue::parse(Document& document, String&& cssText)
{
    CSSTokenizer tokenizer(cssText);
    auto range = tokenizer.tokenRange();
    range.consumeWhitespace();
    if (range.atEnd())
        return Exception { ExceptionCode::SyntaxError, "Failed to parse CSS text"_s };
    auto componentValueStart = range;
    range.consumeComponentValue();
    auto componentValueEnd = range;
    range.consumeWhitespace();
    if (!range.atEnd())
        return Exception { ExceptionCode::SyntaxError, "Failed to parse CSS text"_s };
    auto componentValueRange = componentValueStart.rangeUntil(componentValueEnd);
    auto& token = componentValueRange.peek();
    if (token.type() != FunctionToken || (token.functionId() != CSSValueID::Calc && token.functionId() != CSSValueID::Min && token.functionId() != CSSValueID::Max && token.functionId() != CSSValueID::Clamp)) {
        if (auto parsed = cssTypedOMNumericParseToken(static_cast<uint8_t>(token.type()), (token.type() == DimensionToken || token.type() == NumberToken || token.type() == PercentageToken) ? token.numericValue() : 0.0, token.unitType(), static_cast<uint16_t>(token.functionId())); parsed.hasException || parsed.value)
            return cssTypedOMUnwrap<CSSNumericValue>(WTF::move(parsed));
    }
    // FIXME: The spec is unclear on what context to use when parsing in CSSNumericValue so for the time-being, we use `Category::LengthPercentage`, as it is the most permissive.
    // See https://github.com/w3c/csswg-drafts/issues/10753
    auto parserContext = CSSParserContext { document };
    auto parserState = CSS::PropertyParserState { .context = parserContext };
    auto tree = CSSCalc::parseAndSimplify(componentValueRange, parserState, { .category = CSS::Category::LengthPercentage, .range = CSS::All, .allowedSymbols = { }, .propertyOptions = { } }, { .category = CSS::Category::LengthPercentage, .range = CSS::All, .conversionData = std::nullopt, .symbolTable = { }, .allowZeroValueLengthRemovalFromSum = false });
    if (!tree)
        return Exception { ExceptionCode::SyntaxError, "Failed to parse CSS text"_s };
    return reifyMathExpression(*tree);
}

ExceptionOr<Ref<CSSNumericValue>> CSSNumericValue::add(FixedVector<CSSNumberish>&& values)
{
    return cssTypedOMUnwrap<CSSNumericValue>(cssTypedOMNumericApply(0, this, rectifyNumberishes(WTF::move(values))));
}

ExceptionOr<Ref<CSSNumericValue>> CSSNumericValue::sub(FixedVector<CSSNumberish>&& values)
{
    return cssTypedOMUnwrap<CSSNumericValue>(cssTypedOMNumericApply(1, this, rectifyNumberishes(WTF::move(values))));
}

ExceptionOr<Ref<CSSNumericValue>> CSSNumericValue::mul(FixedVector<CSSNumberish>&& values)
{
    return cssTypedOMUnwrap<CSSNumericValue>(cssTypedOMNumericApply(2, this, rectifyNumberishes(WTF::move(values))));
}

ExceptionOr<Ref<CSSNumericValue>> CSSNumericValue::div(FixedVector<CSSNumberish>&& values)
{
    return cssTypedOMUnwrap<CSSNumericValue>(cssTypedOMNumericApply(3, this, rectifyNumberishes(WTF::move(values))));
}

ExceptionOr<Ref<CSSNumericValue>> CSSNumericValue::min(FixedVector<CSSNumberish>&& numberishes)
{
    return cssTypedOMUnwrap<CSSNumericValue>(cssTypedOMNumericApply(4, this, rectifyNumberishes(WTF::move(numberishes))));
}

ExceptionOr<Ref<CSSNumericValue>> CSSNumericValue::max(FixedVector<CSSNumberish>&& numberishes)
{
    return cssTypedOMUnwrap<CSSNumericValue>(cssTypedOMNumericApply(5, this, rectifyNumberishes(WTF::move(numberishes))));
}

bool CSSNumericValue::equals(FixedVector<CSSNumberish>&& values)
{
    return cssTypedOMNumericEquals(this, rectifyNumberishes(WTF::move(values)));
}

ExceptionOr<Ref<CSSUnitValue>> CSSNumericValue::to(String&& unit)
{
    return to(CSSUnitValue::parseUnit(unit));
}

ExceptionOr<Ref<CSSUnitValue>> CSSNumericValue::to(CSSUnitType unit)
{
    return cssTypedOMUnwrap<CSSUnitValue>(cssTypedOMNumericToUnit(this, unit));
}

ExceptionOr<Ref<CSSMathSum>> CSSNumericValue::toSum(FixedVector<String>&& units)
{
    return cssTypedOMUnwrap<CSSMathSum>(cssTypedOMNumericToSum(this, CSSTypedOMStringList { Vector<String> { units.span() } }));
}

// MARK: - CSSNumericType

std::optional<CSSNumericType> CSSNumericType::create(CSSUnitType unit, int exponent)
{
    return fromBridgeType(cssTypedOMNumericTypeCreate(unit, exponent));
}

std::optional<CSSNumericType> CSSNumericType::addTypes(const Vector<Ref<CSSNumericValue>>& values)
{
    return fromBridgeType(cssTypedOMNumericTypeCombineList({ values }, false));
}

std::optional<CSSNumericType> CSSNumericType::multiplyTypes(const Vector<Ref<CSSNumericValue>>& values)
{
    return fromBridgeType(cssTypedOMNumericTypeCombineList({ values }, true));
}

auto CSSNumericType::valueForType(CSSNumericBaseType type) -> BaseTypeStorage&
{
    switch (type) {
    case CSSNumericBaseType::Length:
        return length;
    case CSSNumericBaseType::Angle:
        return angle;
    case CSSNumericBaseType::Time:
        return time;
    case CSSNumericBaseType::Frequency:
        return frequency;
    case CSSNumericBaseType::Resolution:
        return resolution;
    case CSSNumericBaseType::Flex:
        return flex;
    case CSSNumericBaseType::Percent:
        return percent;
    }
    ASSERT_NOT_REACHED();
}

// MARK: - CSSNumericArray & CSSMathValue

Ref<CSSNumericArray> CSSNumericArray::create(FixedVector<CSSNumberish>&& numberishes)
{
    return create(rectifyNumberishes(WTF::move(numberishes)).items);
}

Ref<CSSNumericArray> CSSNumericArray::create(Vector<Ref<CSSNumericValue>>&& values)
{
    return adoptRef(*new CSSNumericArray(WTF::move(values)));
}

CSSNumericArray::CSSNumericArray(Vector<Ref<CSSNumericValue>>&& values)
    : m_array(WTF::move(values))
{
}

const CSSNumericValue* CSSNumericArray::elementAt(size_t index) const
{
    return index < m_array.size() ? m_array[index].ptr() : nullptr;
}

RefPtr<CSSCalc::Value> CSSMathValue::toCSSCalcValue() const
{
    auto tree = toCalcTree(false);
    if (!tree)
        return nullptr;
    auto category = tree->type.calculationCategory();
    if (!category)
        return nullptr;
    ComputedStyleDependencies dependencies;
    CSSCalc::collectComputedStyleDependencies(*tree, dependencies);
    tree->requiresConversionData = !dependencies.isAbsolute();
    return CSSCalc::Value::create(*category, CSS::All, WTF::move(*tree));
}

RefPtr<CSSValue> CSSMathValue::toCSSValue() const
{
    auto calcValue = toCSSCalcValue();
    if (!calcValue)
        return nullptr;
    return CSSPrimitiveValue::create(CSS::UnevaluatedCalcBase { calcValue.releaseNonNull() });
}

void CSSMathValue::serialize(StringBuilder& builder, OptionSet<SerializationArguments> arguments) const
{
    builder.append(serializeMath(arguments.contains(SerializationArguments::Nested), arguments.contains(SerializationArguments::WithoutParentheses)));
}

// MARK: - CSSMath Subclasses

ExceptionOr<Ref<CSSMathSum>> CSSMathSum::create(FixedVector<CSSNumberish> numberishes)
{
    return create(rectifyNumberishes(WTF::move(numberishes)).items);
}

ExceptionOr<Ref<CSSMathSum>> CSSMathSum::create(Vector<Ref<CSSNumericValue>> values)
{
    if (values.isEmpty())
        return Exception { ExceptionCode::SyntaxError };
    auto type = CSSNumericType::addTypes(values);
    if (!type)
        return Exception { ExceptionCode::TypeError };
    return adoptRef(*new CSSMathSum(WTF::move(values), WTF::move(*type)));
}

CSSMathSum::CSSMathSum(Vector<Ref<CSSNumericValue>> values, CSSNumericType type)
    : CSSMathValue(WTF::move(type))
    , m_values(CSSNumericArray::create(WTF::move(values)))
{
}

ExceptionOr<Ref<CSSMathProduct>> CSSMathProduct::create(FixedVector<CSSNumberish> numberishes)
{
    return create(rectifyNumberishes(WTF::move(numberishes)).items);
}

ExceptionOr<Ref<CSSMathProduct>> CSSMathProduct::create(Vector<Ref<CSSNumericValue>> values)
{
    if (values.isEmpty())
        return Exception { ExceptionCode::SyntaxError };
    auto type = CSSNumericType::multiplyTypes(values);
    if (!type)
        return Exception { ExceptionCode::TypeError };
    return adoptRef(*new CSSMathProduct(WTF::move(values), WTF::move(*type)));
}

CSSMathProduct::CSSMathProduct(Vector<Ref<CSSNumericValue>> values, CSSNumericType type)
    : CSSMathValue(WTF::move(type))
    , m_values(CSSNumericArray::create(WTF::move(values)))
{
}

ExceptionOr<Ref<CSSMathMin>> CSSMathMin::create(FixedVector<CSSNumberish>&& numberishes)
{
    return create(rectifyNumberishes(WTF::move(numberishes)).items);
}

ExceptionOr<Ref<CSSMathMin>> CSSMathMin::create(Vector<Ref<CSSNumericValue>>&& values)
{
    if (values.isEmpty())
        return Exception { ExceptionCode::SyntaxError };
    auto type = CSSNumericType::addTypes(values);
    if (!type)
        return Exception { ExceptionCode::TypeError };
    return adoptRef(*new CSSMathMin(WTF::move(values), WTF::move(*type)));
}

CSSMathMin::CSSMathMin(Vector<Ref<CSSNumericValue>>&& values, CSSNumericType&& type)
    : CSSMathValue(WTF::move(type))
    , m_values(CSSNumericArray::create(WTF::move(values)))
{
}

const CSSNumericArray& CSSMathMin::values() const
{
    return m_values.get();
}

ExceptionOr<Ref<CSSMathMax>> CSSMathMax::create(FixedVector<CSSNumberish>&& numberishes)
{
    return create(rectifyNumberishes(WTF::move(numberishes)).items);
}

ExceptionOr<Ref<CSSMathMax>> CSSMathMax::create(Vector<Ref<CSSNumericValue>>&& values)
{
    if (values.isEmpty())
        return Exception { ExceptionCode::SyntaxError };
    auto type = CSSNumericType::addTypes(values);
    if (!type)
        return Exception { ExceptionCode::TypeError };
    return adoptRef(*new CSSMathMax(WTF::move(values), WTF::move(*type)));
}

CSSMathMax::CSSMathMax(Vector<Ref<CSSNumericValue>>&& values, CSSNumericType&& type)
    : CSSMathValue(WTF::move(type))
    , m_values(CSSNumericArray::create(WTF::move(values)))
{
}

const CSSNumericArray& CSSMathMax::values() const
{
    return m_values.get();
}

CSSMathNegate::CSSMathNegate(CSSNumberish&& numberish)
    : CSSMathValue(std::holds_alternative<Ref<CSSNumericValue>>(numberish) ? std::get<Ref<CSSNumericValue>>(numberish)->type() : CSSNumericType())
    , m_value(rectifyNumberish(WTF::move(numberish)))
{
}

Ref<CSSMathInvert> CSSMathInvert::create(CSSNumberish&& numberish)
{
    return adoptRef(*new CSSMathInvert(WTF::move(numberish)));
}

CSSMathInvert::CSSMathInvert(CSSNumberish&& numberish)
    : CSSMathValue(std::holds_alternative<Ref<CSSNumericValue>>(numberish) ? *fromBridgeType(cssTypedOMMathInvertType(std::get<Ref<CSSNumericValue>>(numberish).ptr())) : CSSNumericType())
    , m_value(rectifyNumberish(WTF::move(numberish)))
{
}

ExceptionOr<Ref<CSSMathClamp>> CSSMathClamp::create(CSSNumberish&& lower, CSSNumberish&& value, CSSNumberish&& upper)
{
    auto rectifiedLower = rectifyNumberish(WTF::move(lower));
    auto rectifiedValue = rectifyNumberish(WTF::move(value));
    auto rectifiedUpper = rectifyNumberish(WTF::move(upper));
    auto type = fromBridgeType(cssTypedOMMathClampType(rectifiedLower.ptr(), rectifiedValue.ptr(), rectifiedUpper.ptr()));
    if (!type)
        return Exception { ExceptionCode::TypeError };
    return adoptRef(*new CSSMathClamp(WTF::move(*type), WTF::move(rectifiedLower), WTF::move(rectifiedValue), WTF::move(rectifiedUpper)));
}

CSSMathClamp::CSSMathClamp(CSSNumericType&& type, Ref<CSSNumericValue>&& lower, Ref<CSSNumericValue>&& value, Ref<CSSNumericValue>&& upper)
    : CSSMathValue(WTF::move(type))
    , m_lower(WTF::move(lower))
    , m_value(WTF::move(value))
    , m_upper(WTF::move(upper))
{
}

CSSTypedOMResult cssTypedOMCreateMath(CSSStyleValueType kind, CSSTypedOMNumericList list)
{
    auto wrap = [](auto&& r) -> CSSTypedOMResult {
        return r.hasException() ? CSSTypedOMResult { nullptr, nullptr, nullptr, { }, { }, r.exception().message(), static_cast<uint8_t>(r.exception().code()), true } : CSSTypedOMResult { r.returnValue().copyRef(), r.returnValue().copyRef(), nullptr, { }, { }, { }, 0, false };
    };
    return kind == CSSStyleValueType::CSSMathSum ? wrap(CSSMathSum::create(WTF::move(list.items))) : kind == CSSStyleValueType::CSSMathProduct ? wrap(CSSMathProduct::create(WTF::move(list.items))) : kind == CSSStyleValueType::CSSMathMin ? wrap(CSSMathMin::create(WTF::move(list.items))) : kind == CSSStyleValueType::CSSMathMax ? wrap(CSSMathMax::create(WTF::move(list.items))) : kind == CSSStyleValueType::CSSMathClamp ? wrap(CSSMathClamp::create(WTF::move(list.items[0]), WTF::move(list.items[1]), WTF::move(list.items[2]))) : wrap(ExceptionOr<Ref<CSSNumericValue>> { kind == CSSStyleValueType::CSSMathNegate ? Ref<CSSNumericValue> { CSSMathNegate::create(WTF::move(list.items[0])) } : Ref<CSSNumericValue> { CSSMathInvert::create(WTF::move(list.items[0])) } });
}

} // namespace WebCore
