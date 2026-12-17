/*
 * Copyright (C) 2019-2026 Apple Inc. All rights reserved.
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

#include "CSSFunctionValue.h"
#include "CSSHSL.h"
#include "CSSHWB.h"
#include "CSSLCH.h"
#include "CSSLab.h"
#include "CSSMatrixComponent.h"
#include "CSSOKLCH.h"
#include "CSSOKLab.h"
#include "CSSOMColor.h"
#include "CSSParserContext.h"
#include "CSSParserTokenRange.h"
#include "CSSPerspective.h"
#include "CSSPropertyParser.h"
#include "CSSRGB.h"
#include "CSSRotate.h"
#include "CSSScale.h"
#include "CSSSkew.h"
#include "CSSSkewX.h"
#include "CSSSkewY.h"
#include "CSSSubstitutionValue.h"
#include "CSSTokenizer.h"
#include "CSSTransformListValue.h"
#include "CSSTranslate.h"
#include "CSSTypedOMSwiftBridge.h"
#include "DOMMatrix.h"
#include "WebCore-Swift.h"
#include <wtf/TZoneMallocInlines.h>
#include <wtf/text/MakeString.h>
#include <wtf/text/StringBuilder.h>

namespace WebCore {

WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSTransformValue);
WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSTranslate);
WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSRotate);
WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSScale);
WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSSkew);
WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSSkewX);
WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSSkewY);
WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSPerspective);
WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSMatrixComponent);
WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSRGB);
WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSHSL);
WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSHWB);
WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSOMColor);
WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSLab);
WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSLCH);
WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSOKLab);
WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSOKLCH);
WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSUnparsedValue);
WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSOMVariableReferenceValue);

// MARK: - Transforms

CSSTransformValue::~CSSTransformValue() = default;
CSSPerspective::~CSSPerspective() = default;
CSSMatrixComponent::~CSSMatrixComponent() = default;

static ExceptionOr<void> setValidatedTransformNumeric(Ref<CSSNumericValue>& slot, Ref<CSSNumericValue>&& value, uint8_t kind)
{
    if (!cssTypedOMValidateTransformNumeric(value.ptr(), kind))
        return Exception { ExceptionCode::TypeError };
    slot = WTF::move(value);
    return { };
}

void CSSTransformComponent::serialize(StringBuilder& builder) const
{
    builder.append(toString());
}

ExceptionOr<Ref<DOMMatrix>> CSSTransformComponent::toMatrix()
{
    auto r = cssTypedOMTransformComponentToMatrix(this);
    return r.hasException ? ExceptionOr<Ref<DOMMatrix>> { Exception { ExceptionCode::TypeError, WTF::move(r.text) } } : ExceptionOr<Ref<DOMMatrix>> { DOMMatrix::create(WTF::move(r.matrix), r.flag ? DOMMatrixReadOnly::Is2D::Yes : DOMMatrixReadOnly::Is2D::No) };
}

ExceptionOr<Ref<CSSTransformValue>> CSSTransformValue::create(Ref<const CSSTransformListValue> list, Document& document)
{
    CSSTypedOMTransformList components;
    auto err = cssTypedOMUnwrap(cssTypedOMTransformValueCreateFromList({ Vector<Ref<CSSValue>> { list->copyValues() } }, &document, components));
    return err.hasException() ? ExceptionOr<Ref<CSSTransformValue>> { err.releaseException() } : CSSTransformValue::create(WTF::move(components.items));
}

ExceptionOr<Ref<CSSTransformValue>> CSSTransformValue::create(Vector<Ref<CSSTransformComponent>>&& transforms)
{
    if (transforms.isEmpty())
        return Exception { ExceptionCode::TypeError };
    return adoptRef(*new CSSTransformValue(WTF::move(transforms)));
}

RefPtr<CSSTransformComponent> CSSTransformValue::item(size_t index) const
{
    return index < m_components.size() ? RefPtr<CSSTransformComponent> { m_components[index].copyRef() } : nullptr;
}

CSSTransformValue::CSSTransformValue(Vector<Ref<CSSTransformComponent>>&& transforms)
    : m_components(WTF::move(transforms))
{
}

ExceptionOr<Ref<CSSTransformComponent>> CSSTransformValue::setItem(size_t index, Ref<CSSTransformComponent>&& value)
{
    if (index > m_components.size())
        return Exception { ExceptionCode::RangeError, makeString("Index "_s, index, " exceeds the range of CSSTransformValue."_s) };
    if (index == m_components.size())
        m_components.append(WTF::move(value));
    else
        m_components[index] = WTF::move(value);
    return Ref<CSSTransformComponent> { m_components[index] };
}

ExceptionOr<Ref<DOMMatrix>> CSSTransformValue::toMatrix()
{
    auto r = cssTypedOMTransformValueToMatrix(this);
    return r.hasException ? ExceptionOr<Ref<DOMMatrix>> { Exception { ExceptionCode::TypeError, WTF::move(r.text) } } : ExceptionOr<Ref<DOMMatrix>> { DOMMatrix::create(WTF::move(r.matrix), r.flag ? DOMMatrixReadOnly::Is2D::Yes : DOMMatrixReadOnly::Is2D::No) };
}

void CSSTransformValue::serialize(StringBuilder& builder, OptionSet<SerializationArguments>) const
{
    builder.append(serializeSwift());
}

ExceptionOr<Ref<CSSTranslate>> CSSTranslate::create(Ref<CSSNumericValue> x, Ref<CSSNumericValue> y, RefPtr<CSSNumericValue> z)
{
    return cssTypedOMUnwrap<CSSTranslate>(cssTypedOMTranslateCreate(x.ptr(), y.ptr(), z.get()));
}

ExceptionOr<Ref<CSSTranslate>> CSSTranslate::create(Ref<const CSSFunctionValue> cssFunctionValue, Document& document)
{
    return cssTypedOMUnwrap<CSSTranslate>(cssTypedOMTransformFromFunction(cssFunctionValue->name(), { Vector<Ref<CSSValue>> { cssFunctionValue->copyValues() } }, &document, CSSTransformType::Translate));
}

CSSTranslate::CSSTranslate(CSSTransformComponent::Is2D is2D, Ref<CSSNumericValue>&& x, Ref<CSSNumericValue>&& y, Ref<CSSNumericValue>&& z)
    : CSSTransformComponent(is2D)
    , m_x(WTF::move(x))
    , m_y(WTF::move(y))
    , m_z(WTF::move(z))
{
}

ExceptionOr<void> CSSTranslate::setZ(Ref<CSSNumericValue> z)
{
    return setValidatedTransformNumeric(m_z, WTF::move(z), 0);
}

ExceptionOr<Ref<CSSRotate>> CSSRotate::create(CSSNumberish x, CSSNumberish y, CSSNumberish z, Ref<CSSNumericValue> angle)
{
    return cssTypedOMUnwrap<CSSRotate>(cssTypedOMRotateCreate3D(CSSNumericValue::rectifyNumberish(WTF::move(x)).ptr(), CSSNumericValue::rectifyNumberish(WTF::move(y)).ptr(), CSSNumericValue::rectifyNumberish(WTF::move(z)).ptr(), angle.ptr()));
}

ExceptionOr<Ref<CSSRotate>> CSSRotate::create(Ref<CSSNumericValue> angle)
{
    return cssTypedOMUnwrap<CSSRotate>(cssTypedOMRotateCreate2D(angle.ptr()));
}

ExceptionOr<Ref<CSSRotate>> CSSRotate::create(Ref<const CSSFunctionValue> cssFunctionValue, Document& document)
{
    return cssTypedOMUnwrap<CSSRotate>(cssTypedOMTransformFromFunction(cssFunctionValue->name(), { Vector<Ref<CSSValue>> { cssFunctionValue->copyValues() } }, &document, CSSTransformType::Rotate));
}

CSSRotate::CSSRotate(CSSTransformComponent::Is2D is2D, Ref<CSSNumericValue>&& x, Ref<CSSNumericValue>&& y, Ref<CSSNumericValue>&& z, Ref<CSSNumericValue>&& angle)
    : CSSTransformComponent(is2D)
    , m_x(WTF::move(x))
    , m_y(WTF::move(y))
    , m_z(WTF::move(z))
    , m_angle(WTF::move(angle))
{
}

ExceptionOr<void> CSSRotate::setX(CSSNumberish x)
{
    return setValidatedTransformNumeric(m_x, CSSNumericValue::rectifyNumberish(WTF::move(x)), 2);
}

ExceptionOr<void> CSSRotate::setY(CSSNumberish y)
{
    return setValidatedTransformNumeric(m_y, CSSNumericValue::rectifyNumberish(WTF::move(y)), 2);
}

ExceptionOr<void> CSSRotate::setZ(CSSNumberish z)
{
    return setValidatedTransformNumeric(m_z, CSSNumericValue::rectifyNumberish(WTF::move(z)), 2);
}

ExceptionOr<void> CSSRotate::setAngle(Ref<CSSNumericValue> angle)
{
    return setValidatedTransformNumeric(m_angle, WTF::move(angle), 1);
}

ExceptionOr<Ref<CSSScale>> CSSScale::create(CSSNumberish x, CSSNumberish y, std::optional<CSSNumberish>&& z)
{
    return cssTypedOMUnwrap<CSSScale>(cssTypedOMScaleCreate(CSSNumericValue::rectifyNumberish(WTF::move(x)).ptr(), CSSNumericValue::rectifyNumberish(WTF::move(y)).ptr(), z ? CSSNumericValue::rectifyNumberish(WTF::move(*z)).ptr() : nullptr));
}

ExceptionOr<Ref<CSSScale>> CSSScale::create(Ref<const CSSFunctionValue> cssFunctionValue, Document& document)
{
    return cssTypedOMUnwrap<CSSScale>(cssTypedOMTransformFromFunction(cssFunctionValue->name(), { Vector<Ref<CSSValue>> { cssFunctionValue->copyValues() } }, &document, CSSTransformType::Scale));
}

CSSScale::CSSScale(CSSTransformComponent::Is2D is2D, Ref<CSSNumericValue>&& x, Ref<CSSNumericValue>&& y, Ref<CSSNumericValue>&& z)
    : CSSTransformComponent(is2D)
    , m_x(WTF::move(x))
    , m_y(WTF::move(y))
    , m_z(WTF::move(z))
{
}

void CSSScale::setX(CSSNumberish x)
{
    m_x = CSSNumericValue::rectifyNumberish(WTF::move(x));
}

void CSSScale::setY(CSSNumberish y)
{
    m_y = CSSNumericValue::rectifyNumberish(WTF::move(y));
}

void CSSScale::setZ(CSSNumberish z)
{
    m_z = CSSNumericValue::rectifyNumberish(WTF::move(z));
}

ExceptionOr<Ref<CSSSkew>> CSSSkew::create(Ref<CSSNumericValue> ax, Ref<CSSNumericValue> ay)
{
    return cssTypedOMUnwrap<CSSSkew>(cssTypedOMSkewCreate(ax.ptr(), ay.ptr()));
}

ExceptionOr<Ref<CSSSkew>> CSSSkew::create(Ref<const CSSFunctionValue> cssFunctionValue, Document& document)
{
    return cssTypedOMUnwrap<CSSSkew>(cssTypedOMTransformFromFunction(cssFunctionValue->name(), { Vector<Ref<CSSValue>> { cssFunctionValue->copyValues() } }, &document, CSSTransformType::Skew));
}

CSSSkew::CSSSkew(Ref<CSSNumericValue>&& ax, Ref<CSSNumericValue>&& ay)
    : CSSTransformComponent(Is2D::Yes)
    , m_ax(WTF::move(ax))
    , m_ay(WTF::move(ay))
{
}

ExceptionOr<void> CSSSkew::setAx(Ref<CSSNumericValue> ax)
{
    return setValidatedTransformNumeric(m_ax, WTF::move(ax), 1);
}

ExceptionOr<void> CSSSkew::setAy(Ref<CSSNumericValue> ay)
{
    return setValidatedTransformNumeric(m_ay, WTF::move(ay), 1);
}

ExceptionOr<Ref<CSSSkewX>> CSSSkewX::create(Ref<CSSNumericValue> ax)
{
    return cssTypedOMUnwrap<CSSSkewX>(cssTypedOMSkewXCreate(ax.ptr()));
}

ExceptionOr<Ref<CSSSkewX>> CSSSkewX::create(Ref<const CSSFunctionValue> cssFunctionValue, Document& document)
{
    return cssTypedOMUnwrap<CSSSkewX>(cssTypedOMTransformFromFunction(cssFunctionValue->name(), { Vector<Ref<CSSValue>> { cssFunctionValue->copyValues() } }, &document, CSSTransformType::SkewX));
}

CSSSkewX::CSSSkewX(Ref<CSSNumericValue>&& ax)
    : CSSTransformComponent(Is2D::Yes)
    , m_ax(WTF::move(ax))
{
}

ExceptionOr<void> CSSSkewX::setAx(Ref<CSSNumericValue> ax)
{
    return setValidatedTransformNumeric(m_ax, WTF::move(ax), 1);
}

ExceptionOr<Ref<CSSSkewY>> CSSSkewY::create(Ref<CSSNumericValue> ay)
{
    return cssTypedOMUnwrap<CSSSkewY>(cssTypedOMSkewYCreate(ay.ptr()));
}

ExceptionOr<Ref<CSSSkewY>> CSSSkewY::create(Ref<const CSSFunctionValue> cssFunctionValue, Document& document)
{
    return cssTypedOMUnwrap<CSSSkewY>(cssTypedOMTransformFromFunction(cssFunctionValue->name(), { Vector<Ref<CSSValue>> { cssFunctionValue->copyValues() } }, &document, CSSTransformType::SkewY));
}

CSSSkewY::CSSSkewY(Ref<CSSNumericValue>&& ay)
    : CSSTransformComponent(Is2D::Yes)
    , m_ay(WTF::move(ay))
{
}

ExceptionOr<void> CSSSkewY::setAy(Ref<CSSNumericValue> ay)
{
    return setValidatedTransformNumeric(m_ay, WTF::move(ay), 1);
}

static ExceptionOr<CSSPerspectiveValue> checkLength(CSSPerspectiveValue length)
{
    if (auto* value = std::get_if<Ref<CSSNumericValue>>(&length))
        return cssTypedOMValidateTransformNumeric(value->ptr(), 0) ? ExceptionOr<CSSPerspectiveValue> { WTF::move(*value) } : Exception { ExceptionCode::TypeError };
    auto keyword = std::holds_alternative<String>(length) ? CSSOMKeywordValue::rectifyKeywordish(WTF::move(std::get<String>(length))) : WTF::move(std::get<Ref<CSSOMKeywordValue>>(length));
    return cssTypedOMValidatePerspectiveKeyword(keyword->value()) ? ExceptionOr<CSSPerspectiveValue> { WTF::move(keyword) } : Exception { ExceptionCode::TypeError };
}

ExceptionOr<Ref<CSSPerspective>> CSSPerspective::create(CSSPerspectiveValue length)
{
    auto checkedLength = checkLength(WTF::move(length));
    if (checkedLength.hasException())
        return checkedLength.releaseException();
    return adoptRef(*new CSSPerspective(checkedLength.releaseReturnValue()));
}

ExceptionOr<Ref<CSSPerspective>> CSSPerspective::create(Ref<const CSSFunctionValue> cssFunctionValue, Document& document)
{
    return cssTypedOMUnwrap<CSSPerspective>(cssTypedOMTransformFromFunction(cssFunctionValue->name(), { Vector<Ref<CSSValue>> { cssFunctionValue->copyValues() } }, &document, CSSTransformType::Perspective));
}

CSSPerspective::CSSPerspective(CSSPerspectiveValue length)
    : CSSTransformComponent(Is2D::No)
    , m_length(WTF::move(length))
{
}

ExceptionOr<void> CSSPerspective::setLength(CSSPerspectiveValue length)
{
    auto checkedLength = checkLength(WTF::move(length));
    if (checkedLength.hasException())
        return checkedLength.releaseException();
    m_length = checkedLength.releaseReturnValue();
    return { };
}

Ref<CSSMatrixComponent> CSSMatrixComponent::create(Ref<DOMMatrixReadOnly>&& matrix, CSSMatrixComponentOptions&& options)
{
    auto is2D = options.is2D.value_or(matrix->is2D());
    return adoptRef(*new CSSMatrixComponent(WTF::move(matrix), is2D ? Is2D::Yes : Is2D::No));
}

ExceptionOr<Ref<CSSMatrixComponent>> CSSMatrixComponent::create(Ref<const CSSFunctionValue> cssFunctionValue, Document& document)
{
    return cssTypedOMUnwrap<CSSMatrixComponent>(cssTypedOMTransformFromFunction(cssFunctionValue->name(), { Vector<Ref<CSSValue>> { cssFunctionValue->copyValues() } }, &document, CSSTransformType::MatrixComponent));
}

CSSMatrixComponent::CSSMatrixComponent(Ref<DOMMatrixReadOnly>&& matrix, Is2D is2D)
    : CSSTransformComponent(is2D)
    , m_matrix(matrix->cloneAsDOMMatrix())
{
}

DOMMatrix& CSSMatrixComponent::matrix()
{
    return m_matrix.get();
}

void CSSMatrixComponent::setMatrix(Ref<DOMMatrix>&& matrix)
{
    m_matrix = WTF::move(matrix);
}

const CSSNumericValue* cssTypedOMTransformNumericAt(const CSSTransformComponent& c, uint8_t i)
{
    auto t = c.transformType();
    auto* pv = t == CSSTransformType::Perspective ? std::get_if<Ref<CSSNumericValue>>(&downcast<CSSPerspective>(c).length()) : nullptr;
    return t == CSSTransformType::Translate ? (!i ? &downcast<CSSTranslate>(c).x() : i == 1 ? &downcast<CSSTranslate>(c).y() : &downcast<CSSTranslate>(c).z()) : t == CSSTransformType::Rotate ? (!i ? downcast<CSSRotate>(c).m_x.ptr() : i == 1 ? downcast<CSSRotate>(c).m_y.ptr() : i == 2 ? downcast<CSSRotate>(c).m_z.ptr() : downcast<CSSRotate>(c).m_angle.ptr()) : t == CSSTransformType::Scale ? (!i ? downcast<CSSScale>(c).m_x.ptr() : i == 1 ? downcast<CSSScale>(c).m_y.ptr() : downcast<CSSScale>(c).m_z.ptr()) : t == CSSTransformType::Skew ? (!i ? &downcast<CSSSkew>(c).ax() : &downcast<CSSSkew>(c).ay()) : t == CSSTransformType::SkewX ? &downcast<CSSSkewX>(c).ax() : t == CSSTransformType::SkewY ? &downcast<CSSSkewY>(c).ay() : pv ? pv->ptr() : nullptr;
}

Ref<CSSTransformComponent> cssTypedOMMakeTransform(CSSTransformType kind, bool is2D, CSSTypedOMNumericList nums, CSSOMKeywordValue* kw, const TransformationMatrix& matrix, bool matrixIs2D)
{
    return kind == CSSTransformType::MatrixComponent ? Ref<CSSTransformComponent> { CSSMatrixComponent::create(DOMMatrixReadOnly::create(matrix, matrixIs2D ? DOMMatrixReadOnly::Is2D::Yes : DOMMatrixReadOnly::Is2D::No), { is2D }) } : kind == CSSTransformType::Translate ? Ref<CSSTransformComponent> { adoptRef(*new CSSTranslate(static_cast<CSSTransformComponent::Is2D>(is2D), WTF::move(nums.items[0]), WTF::move(nums.items[1]), WTF::move(nums.items[2]))) } : kind == CSSTransformType::Rotate ? Ref<CSSTransformComponent> { adoptRef(*new CSSRotate(static_cast<CSSTransformComponent::Is2D>(is2D), WTF::move(nums.items[0]), WTF::move(nums.items[1]), WTF::move(nums.items[2]), WTF::move(nums.items[3]))) } : kind == CSSTransformType::Scale ? Ref<CSSTransformComponent> { adoptRef(*new CSSScale(static_cast<CSSTransformComponent::Is2D>(is2D), WTF::move(nums.items[0]), WTF::move(nums.items[1]), WTF::move(nums.items[2]))) } : kind == CSSTransformType::Skew ? Ref<CSSTransformComponent> { adoptRef(*new CSSSkew(WTF::move(nums.items[0]), WTF::move(nums.items[1]))) } : kind == CSSTransformType::SkewX ? Ref<CSSTransformComponent> { adoptRef(*new CSSSkewX(WTF::move(nums.items[0]))) } : kind == CSSTransformType::SkewY ? Ref<CSSTransformComponent> { adoptRef(*new CSSSkewY(WTF::move(nums.items[0]))) } : kw ? Ref<CSSTransformComponent> { adoptRef(*new CSSPerspective(Ref<CSSOMKeywordValue> { *kw })) } : Ref<CSSTransformComponent> { adoptRef(*new CSSPerspective(WTF::move(nums.items[0]))) };
}

CSSTypedOMMatrixResult cssTypedOMReadTransformExtra(const CSSTransformComponent& component)
{
    if (RefPtr p = dynamicDowncast<CSSPerspective>(component))
        return { { }, std::holds_alternative<Ref<CSSOMKeywordValue>>(p->length()) ? std::get<Ref<CSSOMKeywordValue>>(p->length())->value() : std::holds_alternative<String>(p->length()) ? std::get<String>(p->length()) : emptyString(), std::holds_alternative<Ref<CSSOMKeywordValue>>(p->length()), false };
    RefPtr matrixComponent = dynamicDowncast<CSSMatrixComponent>(component);
    RELEASE_ASSERT(matrixComponent);
    return { matrixComponent->m_matrix->transformationMatrix(), { }, matrixComponent->m_matrix->is2D(), false };
}

CSSValueID cssTypedOMUnpackCSSValueVector(const CSSValue& value, CSSTypedOMCSSValueList& argsOut)
{
    argsOut.items = is<CSSValueContainingVector>(value) ? Vector<Ref<CSSValue>> { downcast<CSSValueContainingVector>(value).copyValues() } : Vector<Ref<CSSValue>> { };
    return is<CSSFunctionValue>(value) ? downcast<CSSFunctionValue>(value).name() : CSSValueID::Invalid;
}

CSSTypedOMCSSValueRef cssTypedOMMakeCSSValueList(CSSValueID name, const CSSTypedOMCSSValueList& args)
{
    return name == CSSValueID::Invalid ? Ref<CSSValue> { CSSTransformListValue::create(CSSValueListBuilder { args.items }) } : Ref<CSSValue> { CSSFunctionValue::create(name, CSSValueListBuilder { args.items }) };
}

// MARK: - Colors

CSSColorPercent CSSOMColorValue::channel(uint8_t i) const
{
    RELEASE_ASSERT(i < m_channels.size() && m_channels[i]);
    return is<CSSNumericValue>(m_channels[i]) ? CSSColorPercent { Ref { downcast<CSSNumericValue>(*m_channels[i]) } } : CSSColorPercent { Ref { downcast<CSSOMKeywordValue>(*m_channels[i]) } };
}

ExceptionOr<void> CSSOMColorValue::setChannel(uint8_t i, CSSColorPercent&& v)
{
    RELEASE_ASSERT(i < m_channels.size());
    auto res = std::holds_alternative<double>(v) ? cssTypedOMRectifyColorChannel(styleValueType(), i, 0, std::get<double>(v), nullptr, nullptr, { }) : std::holds_alternative<Ref<CSSNumericValue>>(v) ? cssTypedOMRectifyColorChannel(styleValueType(), i, 1, 0, std::get<Ref<CSSNumericValue>>(v).ptr(), nullptr, { }) : std::holds_alternative<String>(v) ? cssTypedOMRectifyColorChannel(styleValueType(), i, 2, 0, nullptr, nullptr, std::get<String>(v)) : cssTypedOMRectifyColorChannel(styleValueType(), i, 3, 0, nullptr, std::get<Ref<CSSOMKeywordValue>>(v).ptr(), std::get<Ref<CSSOMKeywordValue>>(v)->value());
    if (!res.value)
        return Exception { ExceptionCode::SyntaxError, WTF::move(res.exceptionMessage) };
    m_channels[i] = WTF::move(res.value);
    return { };
}

template<typename T> ExceptionOr<Ref<T>> CSSOMColorValue::createColor(CSSColorPercent&& c0, CSSColorPercent&& c1, CSSColorPercent&& c2, CSSColorPercent&& alpha)
{
    Ref color = adoptRef(*new T());
    ExceptionOr<void> r;
    if ((r = color->setChannel(0, WTF::move(c0))).hasException() || (r = color->setChannel(1, WTF::move(c1))).hasException() || (r = color->setChannel(2, WTF::move(c2))).hasException() || (r = color->setChannel(3, WTF::move(alpha))).hasException())
        return r.releaseException();
    return color;
}

CSSColorPercent CSSOMColorValue::alpha() const
{
    return channel(3);
}

ExceptionOr<void> CSSOMColorValue::setAlpha(CSSColorPercent&& alpha)
{
    return setChannel(3, WTF::move(alpha));
}

ExceptionOr<Ref<CSSRGB>> CSSRGB::create(CSSColorRGBComp&& red, CSSColorRGBComp&& green, CSSColorRGBComp&& blue, CSSColorPercent&& alpha)
{
    return createColor<CSSRGB>(WTF::move(red), WTF::move(green), WTF::move(blue), WTF::move(alpha));
}

CSSColorRGBComp CSSRGB::r() const
{
    return channel(0);
}

ExceptionOr<void> CSSRGB::setR(CSSColorRGBComp&& red)
{
    return setChannel(0, WTF::move(red));
}

CSSColorRGBComp CSSRGB::g() const
{
    return channel(1);
}

ExceptionOr<void> CSSRGB::setG(CSSColorRGBComp&& green)
{
    return setChannel(1, WTF::move(green));
}

CSSColorRGBComp CSSRGB::b() const
{
    return channel(2);
}

ExceptionOr<void> CSSRGB::setB(CSSColorRGBComp&& blue)
{
    return setChannel(2, WTF::move(blue));
}

ExceptionOr<Ref<CSSHSL>> CSSHSL::create(CSSColorAngle&& hue, CSSColorPercent&& saturation, CSSColorPercent&& lightness, CSSColorPercent&& alpha)
{
    return createColor<CSSHSL>(WTF::move(hue), WTF::move(saturation), WTF::move(lightness), WTF::move(alpha));
}

CSSColorAngle CSSHSL::h() const
{
    return channel(0);
}

ExceptionOr<void> CSSHSL::setH(CSSColorAngle&& hue)
{
    return setChannel(0, WTF::move(hue));
}

CSSColorPercent CSSHSL::s() const
{
    return channel(1);
}

ExceptionOr<void> CSSHSL::setS(CSSColorPercent&& saturation)
{
    return setChannel(1, WTF::move(saturation));
}

CSSColorPercent CSSHSL::l() const
{
    return channel(2);
}

ExceptionOr<void> CSSHSL::setL(CSSColorPercent&& lightness)
{
    return setChannel(2, WTF::move(lightness));
}

static CSSColorPercent toCSSColorPercent(const CSSNumberish& numberish)
{
    return std::holds_alternative<double>(numberish) ? CSSColorPercent { std::get<double>(numberish) } : CSSColorPercent { std::get<Ref<CSSNumericValue>>(numberish) };
}

ExceptionOr<Ref<CSSHWB>> CSSHWB::create(Ref<CSSNumericValue>&& hue, CSSNumberish&& whiteness, CSSNumberish&& blackness, CSSNumberish&& alpha)
{
    return createColor<CSSHWB>(WTF::move(hue), toCSSColorPercent(whiteness), toCSSColorPercent(blackness), toCSSColorPercent(alpha));
}

CSSNumericValue& CSSHWB::h() const
{
    return downcast<CSSNumericValue>(*m_channels[0]);
}

ExceptionOr<void> CSSHWB::setH(Ref<CSSNumericValue>&& hue)
{
    return setChannel(0, WTF::move(hue));
}

CSSNumberish CSSHWB::w() const
{
    return Ref<CSSNumericValue> { downcast<CSSNumericValue>(*m_channels[1]) };
}

ExceptionOr<void> CSSHWB::setW(CSSNumberish&& whiteness)
{
    return setChannel(1, toCSSColorPercent(whiteness));
}

CSSNumberish CSSHWB::b() const
{
    return Ref<CSSNumericValue> { downcast<CSSNumericValue>(*m_channels[2]) };
}

ExceptionOr<void> CSSHWB::setB(CSSNumberish&& blackness)
{
    return setChannel(2, toCSSColorPercent(blackness));
}

CSSNumberish CSSHWB::alpha() const
{
    return Ref<CSSNumericValue> { downcast<CSSNumericValue>(*m_channels[3]) };
}

ExceptionOr<void> CSSHWB::setAlpha(CSSNumberish&& alpha)
{
    return setChannel(3, toCSSColorPercent(alpha));
}

ExceptionOr<Ref<CSSLab>> CSSLab::create(CSSColorPercent&& lightness, CSSColorNumber&& a, CSSColorNumber&& b, CSSColorPercent&& alpha)
{
    return createColor<CSSLab>(WTF::move(lightness), WTF::move(a), WTF::move(b), WTF::move(alpha));
}

CSSColorPercent CSSLab::l() const
{
    return channel(0);
}

ExceptionOr<void> CSSLab::setL(CSSColorPercent&& lightness)
{
    return setChannel(0, WTF::move(lightness));
}

CSSColorNumber CSSLab::a() const
{
    return channel(1);
}

ExceptionOr<void> CSSLab::setA(CSSColorNumber&& a)
{
    return setChannel(1, WTF::move(a));
}

CSSColorNumber CSSLab::b() const
{
    return channel(2);
}

ExceptionOr<void> CSSLab::setB(CSSColorNumber&& b)
{
    return setChannel(2, WTF::move(b));
}

ExceptionOr<Ref<CSSLCH>> CSSLCH::create(CSSColorPercent&& lightness, CSSColorPercent&& chroma, CSSColorAngle&& hue, CSSColorPercent&& alpha)
{
    return createColor<CSSLCH>(WTF::move(lightness), WTF::move(chroma), WTF::move(hue), WTF::move(alpha));
}

CSSColorPercent CSSLCH::l() const
{
    return channel(0);
}

ExceptionOr<void> CSSLCH::setL(CSSColorPercent&& lightness)
{
    return setChannel(0, WTF::move(lightness));
}

CSSColorPercent CSSLCH::c() const
{
    return channel(1);
}

ExceptionOr<void> CSSLCH::setC(CSSColorPercent&& chroma)
{
    return setChannel(1, WTF::move(chroma));
}

CSSColorAngle CSSLCH::h() const
{
    return channel(2);
}

ExceptionOr<void> CSSLCH::setH(CSSColorAngle&& hue)
{
    return setChannel(2, WTF::move(hue));
}

ExceptionOr<Ref<CSSOKLab>> CSSOKLab::create(CSSColorPercent&& lightness, CSSColorNumber&& a, CSSColorNumber&& b, CSSColorPercent&& alpha)
{
    return createColor<CSSOKLab>(WTF::move(lightness), WTF::move(a), WTF::move(b), WTF::move(alpha));
}

CSSColorPercent CSSOKLab::l() const
{
    return channel(0);
}

ExceptionOr<void> CSSOKLab::setL(CSSColorPercent&& lightness)
{
    return setChannel(0, WTF::move(lightness));
}

CSSColorNumber CSSOKLab::a() const
{
    return channel(1);
}

ExceptionOr<void> CSSOKLab::setA(CSSColorNumber&& a)
{
    return setChannel(1, WTF::move(a));
}

CSSColorNumber CSSOKLab::b() const
{
    return channel(2);
}

ExceptionOr<void> CSSOKLab::setB(CSSColorNumber&& b)
{
    return setChannel(2, WTF::move(b));
}

ExceptionOr<Ref<CSSOKLCH>> CSSOKLCH::create(CSSColorPercent&& lightness, CSSColorPercent&& chroma, CSSColorAngle&& hue, CSSColorPercent&& alpha)
{
    return createColor<CSSOKLCH>(WTF::move(lightness), WTF::move(chroma), WTF::move(hue), WTF::move(alpha));
}

CSSColorPercent CSSOKLCH::l() const
{
    return channel(0);
}

ExceptionOr<void> CSSOKLCH::setL(CSSColorPercent&& lightness)
{
    return setChannel(0, WTF::move(lightness));
}

CSSColorPercent CSSOKLCH::c() const
{
    return channel(1);
}

ExceptionOr<void> CSSOKLCH::setC(CSSColorPercent&& chroma)
{
    return setChannel(1, WTF::move(chroma));
}

CSSColorAngle CSSOKLCH::h() const
{
    return channel(2);
}

ExceptionOr<void> CSSOKLCH::setH(CSSColorAngle&& hue)
{
    return setChannel(2, WTF::move(hue));
}

RefPtr<CSSValue> CSSOMColorValue::toCSSValue() const
{
    // FIXME: Implement.
    return nullptr;
}

RefPtr<CSSOMKeywordValue> CSSOMColorValue::colorSpace()
{
    // FIXME: Implement.
    return nullptr;
}

RefPtr<CSSOMColorValue> CSSOMColorValue::to(CSSOMKeywordish)
{
    // FIXME: Implement.
    return nullptr;
}

std::optional<Variant<Ref<CSSOMColorValue>, Ref<CSSStyleValue>>> CSSOMColorValue::parse(const String&)
{
    // FIXME: Implement.
    return std::nullopt;
}

std::optional<CSSOMKeywordish> CSSOMColor::colorSpace() const
{
    // FIXME: Implement.
    return std::nullopt;
}

void CSSOMColor::setColorSpace(std::optional<CSSOMKeywordish>)
{
    // FIXME: Implement.
}

CSSOMColor::CSSOMColor(CSSOMKeywordish, Vector<CSSColorPercent>, CSSNumberish alpha)
    : m_alpha(WTF::move(alpha))
{
}

// MARK: - CSSUnparsedValue & CSSOMVariableReferenceValue

Ref<CSSUnparsedValue> cssTypedOMUnparsedPush(CSSUnparsedValue* target, String text, CSSUnparsedValue* fallback, bool isVar)
{
    if (!target)
        return CSSUnparsedValue::create(Vector<CSSUnparsedSegment> { });
    target->m_segments.append(isVar ? CSSUnparsedSegment { CSSOMVariableReferenceValue::create(WTF::move(text), fallback).releaseReturnValue() } : CSSUnparsedSegment { WTF::move(text) });
    return *target;
}

const CSSOMVariableReferenceValue* cssTypedOMUnparsedSegmentAt(const CSSUnparsedValue* u, size_t i, String& out)
{
    if (!u || i >= u->m_segments.size())
        return nullptr;
    if (auto* v = std::get_if<Ref<CSSOMVariableReferenceValue>>(&u->m_segments[i]))
        return v->ptr();
    out = std::get<String>(u->m_segments[i]);
    return nullptr;
}

Ref<CSSUnparsedValue> CSSUnparsedValue::create(Vector<CSSUnparsedSegment>&& segments)
{
    return adoptRef(*new CSSUnparsedValue(WTF::move(segments)));
}

Ref<CSSUnparsedValue> CSSUnparsedValue::create(CSSParserTokenRange tokens)
{
    StringBuilder packedText;
    CSSTypedOMUInt64List meta;
    meta.items.reserveInitialCapacity(tokens.size());
    while (!tokens.atEnd()) {
        auto& t = tokens.consume();
        t.serialize(packedText);
        bool custom = t.type() == IdentToken && isCustomPropertyName(t.value());
        meta.items.append((static_cast<uint64_t>((t.type() == NonNewlineWhitespaceToken || t.type() == NewlineToken) ? 1 : (t.type() == FunctionToken && t.functionId() == CSSValueID::Var) ? 2 : (t.type() == FunctionToken || t.type() == LeftParenthesisToken) ? 3 : t.type() == RightParenthesisToken ? 4 : t.type() == CommaToken ? 5 : custom ? 6 : 0) << 32) | packedText.length());
        if (custom) {
            packedText.append(t.value());
            meta.items.append((static_cast<uint64_t>(t.value().is8Bit()) << 32) | packedText.length());
        }
    }
    return downcast<CSSUnparsedValue>(cssTypedOMUnparsedCreateFromTokens(packedText.toString(), WTF::move(meta)).releaseNonNull());
}

CSSUnparsedValue::CSSUnparsedValue(Vector<CSSUnparsedSegment>&& segments)
    : m_segments(WTF::move(segments))
{
}

CSSUnparsedValue::~CSSUnparsedValue() = default;

void CSSUnparsedValue::serialize(StringBuilder& builder, OptionSet<SerializationArguments>) const
{
    builder.append(serializeSwift());
}

std::optional<CSSUnparsedSegment> CSSUnparsedValue::item(size_t index)
{
    if (index >= m_segments.size())
        return std::nullopt;
    return CSSUnparsedSegment { m_segments[index] };
}

ExceptionOr<CSSUnparsedSegment> CSSUnparsedValue::setItem(size_t index, CSSUnparsedSegment&& val)
{
    if (index > m_segments.size())
        return Exception { ExceptionCode::RangeError, makeString("Index "_s, index, " exceeds index range for unparsed segments."_s) };
    if (index == m_segments.size())
        m_segments.append(WTF::move(val));
    else
        m_segments[index] = WTF::move(val);
    return CSSUnparsedSegment { m_segments[index] };
}

RefPtr<CSSValue> CSSUnparsedValue::toCSSValue() const
{
    auto serialization = toString();
    CSSTokenizer tokenizer(serialization);
    return CSSSubstitutionValue::create(tokenizer.tokenRange(), { }, strictCSSParserContext());
}

ExceptionOr<Ref<CSSOMVariableReferenceValue>> CSSOMVariableReferenceValue::create(String&& variable, RefPtr<CSSUnparsedValue>&& fallback)
{
    if (!variable.startsWith("--"_s))
        return Exception { ExceptionCode::TypeError, "Custom Variable Reference needs to have \"--\" prefix."_s };
    return adoptRef(*new CSSOMVariableReferenceValue(WTF::move(variable), WTF::move(fallback)));
}

ExceptionOr<void> CSSOMVariableReferenceValue::setVariable(String&& variable)
{
    if (!variable.startsWith("--"_s))
        return Exception { ExceptionCode::TypeError, "Custom Variable Reference needs to have \"--\" prefix."_s };
    m_variable = WTF::move(variable);
    return { };
}

void CSSOMVariableReferenceValue::serialize(StringBuilder& builder, OptionSet<SerializationArguments>) const
{
    builder.append(toString());
}

} // namespace WebCore
