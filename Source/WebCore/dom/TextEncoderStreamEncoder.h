/*
 * Copyright (C) 2020 Apple Inc. All rights reserved.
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

#include <JavaScriptCore/Forward.h>
#include <optional>
#include <span>
#include <wtf/Ref.h>
#include <wtf/RefCounted.h>
#include <wtf/RefPtr.h>
#include <wtf/Vector.h>
#include <wtf/text/Latin1Character.h>
#include <wtf/text/WTFString.h>

namespace WebCore {

// FIXME: (rdar://170854276) Swift cannot spell a C++ class template instantiation, so these name the types of the encoder's entries.
using TextEncoderStreamCharacters8 = std::span<const Latin1Character>;
using TextEncoderStreamCharacters16 = std::span<const char16_t>;
using TextEncoderStreamLeadSurrogate = std::optional<char16_t>;

// FIXME: This struct carries the lead surrogate to Swift and back, in place of private @implementation members that read m_pendingLeadSurrogate.
struct TextEncoderStreamResult {
    Vector<uint8_t> bytes;
    TextEncoderStreamLeadSurrogate pendingLeadSurrogate;
};

class TextEncoderStreamEncoder : public RefCounted<TextEncoderStreamEncoder> {
public:
    static Ref<TextEncoderStreamEncoder> create() { return adoptRef(*new TextEncoderStreamEncoder); }

    WEBCORE_EXPORT RefPtr<Uint8Array> encode(const String&);
    WEBCORE_EXPORT RefPtr<Uint8Array> flush();

private:
    TextEncoderStreamEncoder() = default;

    std::optional<char16_t> m_pendingLeadSurrogate;
};

}
