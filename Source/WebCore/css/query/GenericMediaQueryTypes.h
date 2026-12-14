/*
 * Copyright (C) 2022-2026 Apple Inc. All rights reserved.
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
 * PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
 * OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#pragma once

#include <WebCore/CSSValueKeywords.h>
#include <span>
#include <type_traits>
#include <wtf/Markable.h>
#include <wtf/OptionSet.h>
#include <wtf/RefPtr.h>
#include <wtf/SwiftBridging.h>
#include <wtf/Vector.h>
#include <wtf/text/AtomString.h>

namespace WebCore::CSS {
struct SerializationContext;
}

namespace WebCore::MQ {

struct CompiledQueryOp {
    uint8_t opcode { 0 }, cmpAndUnit { 0 };
    uint16_t aux { 0 };
    uint32_t reserved { 0 };
    double value { 0 };
};
static_assert(sizeof(CompiledQueryOp) == 16 && std::is_trivially_copyable_v<CompiledQueryOp>);
using CompiledQueryOpSpan = std::span<const CompiledQueryOp>;

struct SWIFT_NONSENDABLE Condition {
    mutable String serializedText;
    uint8_t parserFlags { 0 }, dynamicDependencies { 0 };
    uint16_t envMask { 0 };
    uint32_t compiledHint { 0 };
    Vector<CompiledQueryOp> compiledOps;

    bool isEmpty() const { return serializedText.isEmpty() && !compiledHint && compiledOps.isEmpty(); }
};

struct SWIFT_UNAVAILABLE_IN_SWIFT ConditionMarkableTraits {
    static bool isEmptyValue(const Condition& condition) { return condition.isEmpty(); }
    static Condition emptyValue() { return { }; }
};

enum class EvaluationResult : uint8_t { False, True, Unknown };

enum class MediaQueryDynamicDependency : uint8_t {
    Viewport = 1 << 0,
    Appearance = 1 << 1,
    Accessibility = 1 << 2,
};

} // namespace WebCore::MQ
