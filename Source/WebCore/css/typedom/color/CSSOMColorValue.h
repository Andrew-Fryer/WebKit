/*
 * Copyright (C) 2022 Apple Inc. All rights reserved.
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

#pragma once

#include <WebCore/CSSNumericValue.h>
#include <WebCore/CSSOMKeywordValue.h>
#include <WebCore/CSSStyleValue.h>
#include <WebCore/ExceptionOr.h>
#include <array>

namespace WebCore {

class CSSOMKeywordValue;

using CSSOMKeywordish = Variant<String, Ref<CSSOMKeywordValue>>;
using CSSColorPercent = Variant<double, Ref<CSSNumericValue>, String, Ref<CSSOMKeywordValue>>;
using CSSColorNumber = Variant<double, Ref<CSSNumericValue>, String, Ref<CSSOMKeywordValue>>;
using CSSColorAngle = Variant<double, Ref<CSSNumericValue>, String, Ref<CSSOMKeywordValue>>;

class CSSOMColorValue : public CSSStyleValue {
public:
    NODELETE RefPtr<CSSOMKeywordValue> colorSpace();
    RefPtr<CSSOMColorValue> to(CSSOMKeywordish);
    NODELETE static std::optional<Variant<Ref<CSSOMColorValue>, Ref<CSSStyleValue>>> parse(const String&);

    RefPtr<CSSValue> toCSSValue() const final;

protected:
    CSSColorPercent alpha() const;
    ExceptionOr<void> setAlpha(CSSColorPercent&&);
    CSSColorPercent channel(uint8_t) const;
    ExceptionOr<void> setChannel(uint8_t, CSSColorPercent&&);

    template<typename T>
    static ExceptionOr<Ref<T>> createColor(CSSColorPercent&&, CSSColorPercent&&, CSSColorPercent&&, CSSColorPercent&&);

    std::array<RefPtr<CSSStyleValue>, 4> m_channels;
};

} // namespace WebCore

SPECIALIZE_TYPE_TRAITS_BEGIN(WebCore::CSSOMColorValue)
static bool isType(const WebCore::CSSStyleValue& styleValue) { return WebCore::isCSSColorValue(styleValue.styleValueType()); }
SPECIALIZE_TYPE_TRAITS_END()
