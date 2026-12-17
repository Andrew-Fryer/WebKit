/*
 * Copyright (C) 2004-2017 Apple Inc. All rights reserved.
 * Copyright (C) 2006 Alexey Proskuryakov <ap@nypop.com>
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
#include "TextCodec.h"

#include "PALSwiftBoundaryTypes.h"
#include <limits>
#include <unicode/uchar.h>
#include <wtf/StdLibExtras.h>
#include <wtf/TZoneMallocInlines.h>
#include <wtf/text/StringBuffer.h>
#include <wtf/text/StringView.h>
#include <wtf/text/WTFString.h>
#include <wtf/unicode/CharacterNames.h>

#include <array>
#include <cstdio>

namespace PAL {

WTF_MAKE_TZONE_ALLOCATED_IMPL(TextCodec);

std::span<char> TextCodec::getUnencodableReplacement(char32_t codePoint, UnencodableHandling handling, UnencodableReplacementArray& replacement LIFETIME_BOUND)
{
    ASSERT(!(codePoint > UCHAR_MAX_VALUE));

    // The Encoding Standard doesn't have surrogate code points in the input, but that would require
    // scanning and potentially manipulating inputs ahead of time. Instead handle them at the last
    // possible point.
    if (U_IS_SURROGATE(codePoint))
        codePoint = replacementCharacter;

    switch (handling) {
    case UnencodableHandling::Entities: {
        int count = SAFE_SPRINTF(std::span { replacement }, "&#%u;", static_cast<unsigned>(codePoint));
        ASSERT(count >= 0);
        return std::span { replacement }.first(std::max<int>(0, count));
    }
    case UnencodableHandling::URLEncodedEntities: {
        int count = SAFE_SPRINTF(std::span { replacement }, "%%26%%23%u%%3B", static_cast<unsigned>(codePoint));
        ASSERT(count >= 0);
        return std::span { replacement }.first(std::max<int>(0, count));
    } }

    ASSERT_NOT_REACHED();
    replacement[0] = '\0';
    return std::span { replacement }.first(0);
}

// A UTF-8 decode whose capacity is too long for an inline string decodes into StringBuffers, up to UInt32.max
// characters; a result longer than String::MaxLength is null with an error, after the state is stored.
static NEVER_INLINE String decodeUTF8ToStringBuffers(TextCodecID codec, TextCodecDecoderState& state, std::span<const uint8_t> bytes NOESCAPE, size_t bufferSize, bool flush, bool stopOnError, bool& sawError)
{
    auto adoptDecodedCharacters = [&]<typename CharacterType>(StringBuffer<CharacterType>& buffer, const TextCodecDecodeResult& result) -> String {
        RELEASE_ASSERT_WITH_SECURITY_IMPLICATION(result.charactersWritten <= buffer.length());
        if (result.sawError)
            sawError = true;
        state = result.state;
        buffer.shrink(result.charactersWritten);
        if (buffer.length() > String::MaxLength) {
            sawError = true;
            return { };
        }
        return String::adopt(WTF::move(buffer));
    };

    StringBuffer<Latin1Character> buffer(bufferSize);
    auto result = pal::textCodecDecodeToLatin1(codec, state, bytes, byteCast<uint8_t>(buffer.span()), flush, stopOnError, sawError);
    if (!result.needsUpconvert)
        return adoptDecodedCharacters(buffer, result);

    RELEASE_ASSERT_WITH_SECURITY_IMPLICATION(result.charactersWritten <= bufferSize);
    RELEASE_ASSERT_WITH_SECURITY_IMPLICATION(result.bytesRead <= bytes.size());
    if (result.sawError)
        sawError = true;
    StringBuffer<char16_t> buffer16(bufferSize);
    StringImpl::copyCharacters(buffer16.span(), buffer.span().first(result.charactersWritten));
    result = pal::textCodecDecodeToUTF16(codec, result.state, bytes.subspan(result.bytesRead), buffer16.span(), result.charactersWritten, flush, stopOnError, sawError);
    return adoptDecodedCharacters(buffer16, result);
}

TextCodecDecodeCapacity textCodecDecodeCapacityForTesting(TextCodecID codec, const TextCodecDecoderState& state, size_t byteCount, bool flush)
{
    return pal::textCodecDecodeCapacity(codec, state, byteCount, flush);
}

String decodeWithState(TextCodecID codec, TextCodecDecoderState& state, std::span<const uint8_t> bytes NOESCAPE, bool flush, bool stopOnError, bool& sawError)
{
    auto limits = pal::textCodecDecodeCapacity(codec, state, bytes.size(), flush);
    if (limits.earlyError != TextCodecDecodeEarlyError::None) {
        sawError = true;
        return limits.earlyError == TextCodecDecodeEarlyError::NullString ? String() : emptyString();
    }
    size_t capacity = limits.capacity;
    size_t reservedCapacity = limits.reservedCapacity;
    RELEASE_ASSERT(capacity <= std::numeric_limits<unsigned>::max());
    if (!StringImpl::isValidLength<char16_t>(capacity) && codec.kind == TextCodecKind::UTF8) [[unlikely]]
        return decodeUTF8ToStringBuffers(codec, state, bytes, capacity, flush, stopOnError, sawError);

    // The string is allocated once at `capacity`, which crashes past String::MaxLength, and is shrunk to
    // the characters written.
    auto finishDecodedString = [&]<typename CharacterType>(Ref<StringImpl>&& string, std::span<CharacterType> characters, const TextCodecDecodeResult& result) -> String {
        RELEASE_ASSERT_WITH_SECURITY_IMPLICATION(result.charactersWritten <= characters.size());
        RELEASE_ASSERT(result.charactersWritten <= String::MaxLength);
        if (result.sawError)
            sawError = true;
        state = result.state;
        if (result.charactersWritten == characters.size())
            return String { WTF::move(string) };
        // Shrinks the string in place where the allocator can, as StringBuilder::toString does.
        CharacterType* shrunkCharacters;
        return String { StringImpl::reallocate(WTF::move(string), result.charactersWritten, shrunkCharacters) };
    };

    std::span<Latin1Character> characters;
    Ref string = StringImpl::createUninitialized(limits.writesOnlyReplacementCharacters ? 0 : capacity, characters);
    auto result = pal::textCodecDecodeToLatin1(codec, state, bytes, byteCast<uint8_t>(characters), flush, stopOnError, sawError);
    if (!result.needsUpconvert)
        return finishDecodedString(WTF::move(string), characters, result);

    RELEASE_ASSERT_WITH_SECURITY_IMPLICATION(result.charactersWritten <= characters.size());
    RELEASE_ASSERT_WITH_SECURITY_IMPLICATION(result.bytesRead <= bytes.size());
    if (result.sawError)
        sawError = true;
    // Crashes where a StringBuilder that reserved `reservedCapacity` 8-bit characters crashes on upconverting,
    // which is when min(2 * reservedCapacity, String::MaxLength) is not a valid length.
    RELEASE_ASSERT(StringImpl::isValidLength<char16_t>(std::min<size_t>(2 * reservedCapacity, String::MaxLength)));
    std::span<char16_t> characters16;
    Ref string16 = StringImpl::createUninitialized(capacity, characters16);
    StringImpl::copyCharacters(characters16, characters.first(result.charactersWritten));
    result = pal::textCodecDecodeToUTF16(codec, result.state, bytes.subspan(result.bytesRead), characters16, result.charactersWritten, flush, stopOnError, sawError);
    return finishDecodedString(WTF::move(string16), characters16, result);
}

Vector<uint8_t> encodeWithCodec(TextCodecID codec, StringView string, UnencodableHandling handling)
{
    // UTF-8 and the replacement codec encode as UTF-8.
    if (codec.kind == TextCodecKind::UTF8 || codec.kind == TextCodecKind::Replacement)
        return utf8Bytes(string);
    if (string.is8Bit())
        return pal::textCodecEncodeFromLatin1(codec, byteCast<uint8_t>(string.span8()), handling);
    return pal::textCodecEncodeFromUTF16(codec, string.span16(), handling);
}

} // namespace PAL
