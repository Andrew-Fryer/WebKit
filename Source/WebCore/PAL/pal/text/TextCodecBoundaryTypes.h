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

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <pal/ExportMacros.h>
#include <pal/text/TextCodecUTF8DecoderTypes.h>
#include <pal/text/UnencodableHandling.h>
#include <span>
#include <type_traits>
#include <wtf/text/ASCIILiteral.h>

// The values that cross between the C++ text codecs and their Swift decoders and encoders
// (TextCodecs.swift). Swift keeps nothing between calls: a codec's decoding state lives in its
// TextCodecDecoderState and goes in and out by value.
// A span that crosses is the caller's: its owner keeps it allocated at its length for the whole call, nothing else
// writes a source or reads or writes a destination during it, a source and a destination do not overlap, and its
// elements, bytes or code units, have no invalid bit patterns. It may be empty, with a null data pointer.
// FIXME: (rdar://186723514) An @_expose(Cxx) function cannot take a Span, so these values cross as std::span.

namespace PAL {

enum class TextCodecKind : uint8_t { Latin1, UserDefined, UTF16LE, UTF16BE, SingleByte, CJK, UTF8, Replacement, ICU }; // NOLINT.

enum class TextCodecSingleByteEncoding : uint8_t { ISO_8859_3, ISO_8859_6, ISO_8859_7, ISO_8859_8, Windows_874, Windows_1253, Windows_1255, Windows_1257, IBM866, KOI8U }; // NOLINT.

enum class TextCodecCJKEncoding : uint8_t { EUC_JP, ISO2022JP, Shift_JIS, EUC_KR, Big5, GBK, GB18030 }; // NOLINT.

enum class TextCodecISO2022JPDecoderState : uint8_t { ASCII, Roman, Katakana, LeadByte, TrailByte, EscapeStart, Escape }; // NOLINT.

// Which codec a call is for.
struct TextCodecID {
    TextCodecKind kind;
    // Read only when `kind` is SingleByte.
    TextCodecSingleByteEncoding singleByte;
    // Read only when `kind` is CJK.
    TextCodecCJKEncoding cjk;
};

// Bytes to decode, and Latin-1 characters to encode.
using TextCodecByteSpan = std::span<const uint8_t>;
using TextCodecUTF16Span = std::span<const char16_t>;

// The bytes of a Vector a codec makes and has Swift fill.
using TextCodecMutableByteSpan = std::span<uint8_t>;

// A codec's decoding state between calls. Each codec reads and writes only its own fields; a
// value-initialized state is every codec's initial one.
struct TextCodecDecoderState {
    // UTF-16.
    std::optional<uint8_t> leadByte;
    std::optional<char16_t> leadSurrogate;
    bool shouldStripByteOrderMark;
    // CJK.
    bool jis0212;
    TextCodecISO2022JPDecoderState iso2022JPDecoderState;
    TextCodecISO2022JPDecoderState iso2022JPDecoderOutputState;
    bool iso2022JPOutput;
    std::optional<uint8_t> iso2022JPSecondPrependedByte;
    uint8_t gb18030First;
    uint8_t gb18030Second;
    uint8_t gb18030Third;
    uint8_t lead;
    std::optional<uint8_t> prependedByte;
    // UTF-8: the bytes of a sequence cut off by the end of a chunk, or held after an error with stopOnError, and how many
    // (at most 4).
    std::array<uint8_t, 4> utf8HeldBytes;
    uint8_t utf8HeldByteCount;
    // Replacement: the one replacement character has been returned.
    bool sentEOF;
};
static_assert(std::is_trivially_copyable_v<TextCodecDecoderState>);

struct TextCodecDecodeResult {
    // The decoding state at the end of the call.
    TextCodecDecoderState state;
    // How many bytes of the byte sequence were consumed.
    size_t bytesRead;
    // How many characters the destination holds, including any characters it held before the call.
    size_t charactersWritten;
    bool sawError;
    // The 8-bit decoder stopped at a character that is not Latin-1; decoding continues with the
    // 16-bit decoder from `state` and `bytesRead`, even when no bytes remain.
    bool needsUpconvert;
};

// What the registry knows of an encoding name: its canonical name (a null ASCIILiteral when the name is unknown), the codec
// that decodes it, and the two flags TextEncoding keeps. `icuConverterName` is the name of the ICU converter of an encoding
// the ICU codec decodes, and null for the others.
struct TextEncodingLookup {
    ASCIILiteral canonicalName;
    TextCodecID codecID;
    bool isJapanese;
    bool backslashAsCurrencySymbol;
    ASCIILiteral icuConverterName;
};

// The registry's answer for an unknown name: a null canonical name and false flags.
inline constexpr TextEncodingLookup textEncodingNotFound { };

// The name of ICU's converter for the encoding `name`, or a null ASCIILiteral for an encoding ICU has none for, in which case
// it logs that the encoding is decoded as UTF-8. The registry gives an ICU-group encoding that has none the UTF-8 codec;
// newTextCodec asserts the lookup of any other has one.
ASCIILiteral resolveICUConverterName(ASCIILiteral);

// A codec's initial decoding state.
inline constexpr TextCodecDecoderState textCodecInitialDecoderState { };

// How decodeWithState allocates its result for one call. When `earlyError` is not None the call ends there, with a null or empty
// String, and decodeWithState sets its caller's `sawError`.
enum class TextCodecDecodeEarlyError : uint8_t { None, NullString, EmptyString }; // NOLINT.

struct TextCodecDecodeCapacity {
    size_t capacity;
    size_t reservedCapacity;
    bool writesOnlyReplacementCharacters;
    TextCodecDecodeEarlyError earlyError;
};

} // namespace PAL
