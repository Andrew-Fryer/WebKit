/*
 * Copyright (C) 2016-2021 Apple Inc. All rights reserved.
 * Copyright (C) 2026 Samuel Weinig <sam@webkit.org>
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
 * PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
 * OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "config.h"
#include "DeprecatedCSSOMPrimitiveValue.h"

#include "CSSPrimitiveNumericTypes+Serialization.h"
#include "CSSSerializationContext.h"
#include "CSSWideKeyword.h"
#include "DeprecatedCSSOMCounter.h"
#include "DeprecatedCSSOMPrimitiveValueData.h"
#include "DeprecatedCSSOMRGBColor.h"
#include "DeprecatedCSSOMRect.h"

#include "WebCore-Swift.h"

namespace WebCore {

Ref<DeprecatedCSSOMPrimitiveValue> DeprecatedCSSOMPrimitiveValue::create(Function<String(const CSS::SerializationContext&)>&& value, CSSStyleDeclaration& owner)
{
    return create(DeprecatedCSSOMPrimitiveValueData { WTF::move(value) }, owner);
}

Ref<DeprecatedCSSOMPrimitiveValue> DeprecatedCSSOMPrimitiveValue::create(const CSS::UnconstrainedPrimitiveNumericRaw& value, CSSStyleDeclaration& owner)
{
    return create(DeprecatedCSSOMPrimitiveValueData { value }, owner);
}

Ref<DeprecatedCSSOMPrimitiveValue> DeprecatedCSSOMPrimitiveValue::create(const CSS::UnevaluatedCalcBase& value, CSSStyleDeclaration& owner)
{
    return create(DeprecatedCSSOMPrimitiveValueData { value }, owner);
}

Ref<DeprecatedCSSOMPrimitiveValue> DeprecatedCSSOMPrimitiveValue::create(const CSS::ClipRect& value, CSSStyleDeclaration& owner)
{
    return create(DeprecatedCSSOMPrimitiveValueData { value }, owner);
}

Ref<DeprecatedCSSOMPrimitiveValue> DeprecatedCSSOMPrimitiveValue::create(const CSS::Color& value, CSSStyleDeclaration& owner)
{
    return create(DeprecatedCSSOMPrimitiveValueData { value }, owner);
}

Ref<DeprecatedCSSOMPrimitiveValue> DeprecatedCSSOMPrimitiveValue::create(const CSS::ContentCounterFunctionWrapper& value, CSSStyleDeclaration& owner)
{
    return create(DeprecatedCSSOMPrimitiveValueData { value.value }, owner);
}

Ref<DeprecatedCSSOMPrimitiveValue> DeprecatedCSSOMPrimitiveValue::create(const CSS::ContentCountersFunctionWrapper& value, CSSStyleDeclaration& owner)
{
    return create(DeprecatedCSSOMPrimitiveValueData { value.value }, owner);
}

Ref<DeprecatedCSSOMPrimitiveValue> DeprecatedCSSOMPrimitiveValue::create(const CSS::CustomIdent& value, CSSStyleDeclaration& owner)
{
    return create(DeprecatedCSSOMPrimitiveValueData { value }, owner);
}

Ref<DeprecatedCSSOMPrimitiveValue> DeprecatedCSSOMPrimitiveValue::create(const CSS::FontFamilyName& value, CSSStyleDeclaration& owner)
{
    return create(DeprecatedCSSOMPrimitiveValueData { value }, owner);
}

Ref<DeprecatedCSSOMPrimitiveValue> DeprecatedCSSOMPrimitiveValue::create(const CSS::Keyword& value, CSSStyleDeclaration& owner)
{
    return create(DeprecatedCSSOMPrimitiveValueData { value }, owner);
}

Ref<DeprecatedCSSOMPrimitiveValue> DeprecatedCSSOMPrimitiveValue::create(const CSS::String& value, CSSStyleDeclaration& owner)
{
    return create(DeprecatedCSSOMPrimitiveValueData { value }, owner);
}

Ref<DeprecatedCSSOMPrimitiveValue> DeprecatedCSSOMPrimitiveValue::create(const CSS::URL& value, CSSStyleDeclaration& owner)
{
    return create(DeprecatedCSSOMPrimitiveValueData { value }, owner);
}

Ref<DeprecatedCSSOMPrimitiveValue> DeprecatedCSSOMPrimitiveValue::create(DeprecatedCSSOMPrimitiveValueData&& data, CSSStyleDeclaration& owner)
{
    return adoptRef(*new DeprecatedCSSOMPrimitiveValue(WTF::move(data), owner));
}

DeprecatedCSSOMPrimitiveValue::DeprecatedCSSOMPrimitiveValue(DeprecatedCSSOMPrimitiveValueData&& data, CSSStyleDeclaration& owner)
    : DeprecatedCSSOMValue(owner)
    , m_data(makeUniqueRef<DeprecatedCSSOMPrimitiveValueData>(WTF::move(data)))
{
}

DeprecatedCSSOMPrimitiveValue::~DeprecatedCSSOMPrimitiveValue() = default;

String DeprecatedCSSOMPrimitiveValue::cssText() const
{
    return WTF::switchOn(m_data.get(),
        [](const DeprecatedCSSOMPrimitiveValueData::TypeErasedValue& value) -> String {
            return value(CSS::defaultSerializationContext());
        },
        [](const DeprecatedCSSOMPrimitiveValueData::NumericRaw& raw) -> String {
            return CSS::serializationForCSS(CSS::defaultSerializationContext(), CSS::SerializableNumber { raw.value, unitTypeString(raw.unit) });
        },
        [](const auto& value) -> String {
            return CSS::serializationForCSS(CSS::defaultSerializationContext(), value);
        }
    );
}

// Pin DeprecatedCSSOMValue::Type, DeprecatedCSSOMPrimitiveValue::UnitType, and variant alternative indices copied in DeprecatedCSSOMValuesSwift.swift.
using DeprecatedPrimitiveVariant = decltype(DeprecatedCSSOMPrimitiveValueData::value);
static_assert(!DeprecatedCSSOMValue::CSS_INHERIT && DeprecatedCSSOMValue::CSS_PRIMITIVE_VALUE == 1 && !DeprecatedCSSOMPrimitiveValue::CSS_UNKNOWN && DeprecatedCSSOMPrimitiveValue::CSS_NUMBER == 1 && DeprecatedCSSOMPrimitiveValue::CSS_PERCENTAGE == 2);
static_assert(DeprecatedCSSOMPrimitiveValue::CSS_EMS == 3 && DeprecatedCSSOMPrimitiveValue::CSS_EXS == 4 && DeprecatedCSSOMPrimitiveValue::CSS_PX == 5 && DeprecatedCSSOMPrimitiveValue::CSS_CM == 6 && DeprecatedCSSOMPrimitiveValue::CSS_MM == 7 && DeprecatedCSSOMPrimitiveValue::CSS_IN == 8);
static_assert(DeprecatedCSSOMPrimitiveValue::CSS_PT == 9 && DeprecatedCSSOMPrimitiveValue::CSS_PC == 10 && DeprecatedCSSOMPrimitiveValue::CSS_DEG == 11 && DeprecatedCSSOMPrimitiveValue::CSS_RAD == 12 && DeprecatedCSSOMPrimitiveValue::CSS_GRAD == 13 && DeprecatedCSSOMPrimitiveValue::CSS_MS == 14);
static_assert(DeprecatedCSSOMPrimitiveValue::CSS_S == 15 && DeprecatedCSSOMPrimitiveValue::CSS_HZ == 16 && DeprecatedCSSOMPrimitiveValue::CSS_KHZ == 17 && DeprecatedCSSOMPrimitiveValue::CSS_DIMENSION == 18 && DeprecatedCSSOMPrimitiveValue::CSS_STRING == 19 && DeprecatedCSSOMPrimitiveValue::CSS_URI == 20);
static_assert(DeprecatedCSSOMPrimitiveValue::CSS_IDENT == 21 && DeprecatedCSSOMPrimitiveValue::CSS_ATTR == 22 && DeprecatedCSSOMPrimitiveValue::CSS_COUNTER == 23 && DeprecatedCSSOMPrimitiveValue::CSS_RECT == 24 && DeprecatedCSSOMPrimitiveValue::CSS_RGBCOLOR == 25);
static_assert(WTF::VariantSizeV<DeprecatedPrimitiveVariant> == 12 && std::is_same_v<WTF::VariantAlternativeT<0, DeprecatedPrimitiveVariant>, DeprecatedCSSOMPrimitiveValueData::TypeErasedValue> && std::is_same_v<WTF::VariantAlternativeT<1, DeprecatedPrimitiveVariant>, DeprecatedCSSOMPrimitiveValueData::NumericRaw>);
static_assert(std::is_same_v<WTF::VariantAlternativeT<2, DeprecatedPrimitiveVariant>, DeprecatedCSSOMPrimitiveValueData::NumericCalc> && std::is_same_v<WTF::VariantAlternativeT<3, DeprecatedPrimitiveVariant>, CSS::CustomIdent> && std::is_same_v<WTF::VariantAlternativeT<4, DeprecatedPrimitiveVariant>, CSS::Keyword>);
static_assert(std::is_same_v<WTF::VariantAlternativeT<5, DeprecatedPrimitiveVariant>, CSS::String> && std::is_same_v<WTF::VariantAlternativeT<6, DeprecatedPrimitiveVariant>, CSS::FontFamilyName> && std::is_same_v<WTF::VariantAlternativeT<7, DeprecatedPrimitiveVariant>, CSS::URL>);
static_assert(std::is_same_v<WTF::VariantAlternativeT<8, DeprecatedPrimitiveVariant>, CSS::Color> && std::is_same_v<WTF::VariantAlternativeT<9, DeprecatedPrimitiveVariant>, CSS::ContentCounterFunction> && std::is_same_v<WTF::VariantAlternativeT<10, DeprecatedPrimitiveVariant>, CSS::ContentCountersFunction> && std::is_same_v<WTF::VariantAlternativeT<11, DeprecatedPrimitiveVariant>, CSS::ClipRect>);

// FIXME: Move variant unpacking to Swift when WTF::Variant is importable.
unsigned short DeprecatedCSSOMPrimitiveValue::cssValueType() const
{
    auto* keyword = std::get_if<CSS::Keyword>(&m_data->value);
    return deprecatedCSSOMPrimitiveCSSValueType(keyword ? keyword->value : CSSValueID::Invalid, keyword != nullptr);
}

unsigned short DeprecatedCSSOMPrimitiveValue::primitiveType() const
{
    CSSUnitType unit = CSSUnitType::Unknown;
    if (auto* raw = std::get_if<DeprecatedCSSOMPrimitiveValueData::NumericRaw>(&m_data->value))
        unit = raw->unit;
    else if (auto* calc = std::get_if<DeprecatedCSSOMPrimitiveValueData::NumericCalc>(&m_data->value))
        unit = calc->primitiveType();
    return deprecatedCSSOMPrimitiveType(static_cast<uint8_t>(m_data->value.index()), unit);
}

ExceptionOr<float> DeprecatedCSSOMPrimitiveValue::getFloatValue(unsigned short unitType) const
{
    double doubleValue = 0;
    CSSUnitType selfUnit = CSSUnitType::Unknown;
    bool hasSelfUnit = false;
    if (auto* raw = std::get_if<DeprecatedCSSOMPrimitiveValueData::NumericRaw>(&m_data->value)) {
        doubleValue = raw->value;
        selfUnit = raw->unit;
        hasSelfUnit = true;
    } else if (auto* calc = std::get_if<DeprecatedCSSOMPrimitiveValueData::NumericCalc>(&m_data->value))
        doubleValue = calc->evaluateDeprecated();
    else
        return Exception { ExceptionCode::InvalidAccessError };

    std::optional<double> converted = deprecatedCSSOMPrimitiveConvertFloatValue(doubleValue, selfUnit, hasSelfUnit, unitType);
    if (!converted)
        return Exception { ExceptionCode::InvalidAccessError };
    return clampTo<float>(*converted);
}

ExceptionOr<String> DeprecatedCSSOMPrimitiveValue::getStringValue() const
{
    return WTF::switchOn(m_data.get(),
        [](const CSS::CustomIdent& customIdent) -> ExceptionOr<String> {
            return String { customIdent.value };
        },
        [](const CSS::Keyword& keyword) -> ExceptionOr<String> {
            return String { nameStringForSerialization(keyword.value) };
        },
        [](const CSS::String& string) -> ExceptionOr<String> {
            return String { string.value };
        },
        [](const CSS::FontFamilyName& fontFamilyName) -> ExceptionOr<String> {
            return String { fontFamilyName.value };
        },
        [](const CSS::URL& url) -> ExceptionOr<String> {
            return String { url.specified };
        },
        [](const auto&) -> ExceptionOr<String> {
            return Exception { ExceptionCode::InvalidAccessError };
        }
    );
}

ExceptionOr<Ref<DeprecatedCSSOMCounter>> DeprecatedCSSOMPrimitiveValue::getCounterValue() const
{
    auto convertStyleToString = [](auto& style) -> String {
        return WTF::switchOn(style.identifier,
            [](const CSS::Keyword& predefinedKeyword) -> String {
                return nameLiteralForSerialization(predefinedKeyword.value);
            },
            [](const CSS::CustomIdent& customIdent) -> String {
                return customIdent.value.string();
            },
            [](const CSS::SymbolsFunction& symbolsFunction) -> String {
                return CSS::serializationForCSS(CSS::defaultSerializationContext(), symbolsFunction);
            }
        );
    };

    if (auto* contentCounter = std::get_if<CSS::ContentCounterFunction>(&m_data->value)) {
        return DeprecatedCSSOMCounter::create(
            contentCounter->parameters.identifier.value,
            emptyString(),
            convertStyleToString(contentCounter->parameters.style)
        );
    }
    if (auto* contentCounters = std::get_if<CSS::ContentCountersFunction>(&m_data->value)) {
        return DeprecatedCSSOMCounter::create(
            contentCounters->parameters.identifier.value,
            contentCounters->parameters.separator.value,
            convertStyleToString(contentCounters->parameters.style)
        );
    }
    return Exception { ExceptionCode::InvalidAccessError };
}

ExceptionOr<Ref<DeprecatedCSSOMRect>> DeprecatedCSSOMPrimitiveValue::getRectValue() const
{
    if (auto* clipRect = std::get_if<CSS::ClipRect>(&m_data->value))
        return DeprecatedCSSOMRect::create(*clipRect, m_owner);
    return Exception { ExceptionCode::InvalidAccessError };
}

ExceptionOr<Ref<DeprecatedCSSOMRGBColor>> DeprecatedCSSOMPrimitiveValue::getRGBColorValue() const
{
    if (auto* color = std::get_if<CSS::Color>(&m_data->value))
        return DeprecatedCSSOMRGBColor::create(color->absoluteColor(), m_owner);
    return Exception { ExceptionCode::InvalidAccessError };
}

bool DeprecatedCSSOMPrimitiveValue::isCSSWideKeyword() const
{
    if (auto* keyword = std::get_if<CSS::Keyword>(&m_data->value))
        return WebCore::isCSSWideKeyword(keyword->value);
    return false;
}

} // namespace WebCore
