/*
 * Copyright (C) 2021-2026 Apple Inc. All rights reserved.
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

#pragma once

#include <WebCore/CSSCalcSwiftTypes.h>
#include <WebCore/CSSNumericArray.h>
#include <WebCore/CSSOMColorValue.h>
#include <WebCore/CSSOMVariableReferenceValue.h>
#include <WebCore/CSSTransformComponent.h>
#include <WebCore/CSSTransformValue.h>
#include <WebCore/CSSUnitValue.h>
#include <WebCore/CSSUnparsedValue.h>
#include <WebCore/Document.h>
#include <WebCore/StylePropertyMap.h>
#include <WebCore/TransformationMatrix.h>

namespace WebCore {

// FIXME: Move CSSTypedOMResult and bridge helpers to Swift when WebKit's bindings generator emits Swift calls for ExceptionOr and Variant return types and WebCore value classes carry SWIFT_SHARED_REFERENCE.
using CSSTypedOMCSSValueRef = RefPtr<CSSValue>;
using CSSTypedOMNumericRef = RefPtr<CSSNumericValue>;
using CSSTypedOMStyleValueRef = RefPtr<CSSStyleValue>;
using CSSTypedOMTransformComponentRef = RefPtr<CSSTransformComponent>;
using CSSTypedOMUnitValueRef = RefPtr<CSSUnitValue>;

template<typename T, typename Arg = T> struct CSSTypedOMList {
    Vector<T> items;

    T at(size_t index) const
    {
        return items[index];
    }

    void append(Arg item)
    {
        items.append(std::forward<Arg>(item));
    }
};
using CSSTypedOMNumericList = CSSTypedOMList<Ref<CSSNumericValue>, CSSNumericValue&>;
using CSSTypedOMTransformList = CSSTypedOMList<Ref<CSSTransformComponent>, CSSTransformComponent&>;
using CSSTypedOMCSSValueList = CSSTypedOMList<Ref<CSSValue>, CSSValue&>;
using CSSTypedOMStringList = CSSTypedOMList<String>;
using CSSTypedOMUInt64List = CSSTypedOMList<uint64_t>;

struct CSSTypedOMMatrixResult {
    TransformationMatrix matrix;
    String text;
    bool flag { true };
    bool hasException { false };
};

struct CSSTypedOMResult {
    RefPtr<CSSStyleValue> value;
    RefPtr<CSSNumericValue> numeric;
    RefPtr<CSSTransformComponent> component;
    CSSTypedOMList<RefPtr<CSSStyleValue>> values;
    CSSTypedOMStringList texts;
    String exceptionMessage;
    uint8_t exceptionCode { 0 };
    bool hasException { false };
};

template<typename T = void> inline auto cssTypedOMUnwrap(CSSTypedOMResult&& r)
{
    using Out = std::conditional_t<std::is_void_v<T>, void, std::conditional_t<std::is_base_of_v<CSSStyleValue, T> || std::is_base_of_v<CSSTransformComponent, T>, Ref<T>, T>>;
    if (r.hasException)
        return ExceptionOr<Out> { Exception { static_cast<ExceptionCode>(r.exceptionCode), WTF::move(r.exceptionMessage) } };
    if constexpr (std::is_void_v<T>)
        return ExceptionOr<void> { };
    else if constexpr (std::is_base_of_v<CSSTransformComponent, T>)
        return ExceptionOr<Out> { downcast<T>(r.component.releaseNonNull()) };
    else if constexpr (std::is_same_v<T, CSSStyleValue>)
        return ExceptionOr<Out> { r.value.releaseNonNull() };
    else if constexpr (std::is_base_of_v<CSSStyleValue, T>)
        return ExceptionOr<Out> { downcast<T>(r.value.releaseNonNull()) };
    else if constexpr (std::is_same_v<T, StylePropertyMapReadOnly::CSSStyleValueOrUndefined>)
        return r.value ? ExceptionOr<Out> { r.value.releaseNonNull() } : ExceptionOr<Out> { std::monostate { } };
    else if constexpr (std::is_same_v<T, Vector<RefPtr<CSSStyleValue>>>)
        return ExceptionOr<Out> { WTF::move(r.values.items) };
    else
        return ExceptionOr<Out> { WTF::map(WTF::move(r.values.items), [](auto&& item) {
            return item.releaseNonNull();
        }) };
}

struct CSSTypedOMNumericType {
    int32_t exponents[7];
    uint8_t percentHint { 0xFF };
    bool valid { true };
};

CSSTypedOMNumericType cssTypedOMNumericBridgeType(const CSSNumericValue&);
CSSTypedOMResult cssTypedOMCreateMath(CSSStyleValueType, CSSTypedOMNumericList);
String cssTypedOMFormatNumber(double, bool cssFormatted = true);
Ref<CSSTransformComponent> cssTypedOMMakeTransform(CSSTransformType, bool, CSSTypedOMNumericList, CSSOMKeywordValue* = nullptr, const TransformationMatrix& = { }, bool = true);
const CSSNumericValue* cssTypedOMTransformNumericAt(const CSSTransformComponent&, uint8_t);
CSSTypedOMMatrixResult cssTypedOMReadTransformExtra(const CSSTransformComponent&);
CSSValueID cssTypedOMUnpackCSSValueVector(const CSSValue&, CSSTypedOMCSSValueList&);
CSSTypedOMCSSValueRef cssTypedOMMakeCSSValueList(CSSValueID, const CSSTypedOMCSSValueList&);
Ref<CSSUnparsedValue> cssTypedOMUnparsedPush(CSSUnparsedValue*, String, CSSUnparsedValue*, bool);
const CSSOMVariableReferenceValue* cssTypedOMUnparsedSegmentAt(const CSSUnparsedValue*, size_t, String&);
CSSTypedOMResult cssTypedOMReifyCSSValueLeaf(Document&, CSSValue&, CSSPropertyID, AtomString, bool unitOnly = false);
CSSTypedOMCSSValueRef cssTypedOMParseKnownCSSValue(Document&, CSSPropertyID, String, String&, bool&);
CSSTypedOMStyleValueRef cssTypedOMMakeTokenizedStyleValue(Document&, String, CSSPropertyID, bool);
CSSPropertyID cssTypedOMLookupProperty(String, CSSPropertyID, const Document&, bool, uint8_t&, AtomString&);
uint8_t cssTypedOMCommitCSSValues(StylePropertyMap&, Document&, CSSPropertyID, AtomString, const CSSTypedOMCSSValueList&, bool);

} // namespace WebCore
