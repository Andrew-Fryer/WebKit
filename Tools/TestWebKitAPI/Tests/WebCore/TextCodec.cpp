/*
 * Copyright (C) 2017 Apple Inc. All rights reserved.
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

#include <algorithm>
#include <array>
#include <limits>
#include <memory>
#include <pal/text/TextCodec.h>
#include <pal/text/TextEncoding.h>
#include <pal/text/TextEncodingRegistry.h>
#include <string>
#include <unicode/ucnv.h>
#include <wtf/HashSet.h>
#include <wtf/text/StringBuilder.h>

namespace TestWebKitAPI {

// A codec held by value, as PAL's callers hold one: its ID and its decoding state.
// ICU-backed encodings are not decoded through here: decodeWithState does not decode for them.
class TestCodec {
public:
    explicit TestCodec(const PAL::TextEncoding& encoding)
        : m_id(PAL::textCodecID(encoding))
    {
    }
    TestCodec* operator->() { return this; }
    void stripByteOrderMark() { m_state.shouldStripByteOrderMark = true; }
    String decode(std::span<const uint8_t> bytes, bool flush, bool stopOnError, bool& sawError) { return PAL::decodeWithState(m_id, m_state, bytes, flush, stopOnError, sawError); }

private:
    PAL::TextCodecID m_id;
    PAL::TextCodecDecoderState m_state { };
};

// Expects hex bytes with optional spaces between them.
// Returns an empty vector if it encounters non-hex-digit characters.
static Vector<uint8_t> decodeHexTestBytes(const char* input)
{
    Vector<uint8_t> result;
    for (size_t i = 0; input[i]; ) {
        if (!isASCIIHexDigit(input[i]))
            return { };
        if (!isASCIIHexDigit(input[i + 1]))
            return { };
        result.append(toASCIIHexValue(input[i], input[i + 1]));
        i += 2;
        if (input[i] == ' ')
            ++i;
    }
    return result;
}

// The word "escape" here just means a format easy to read in test results.
// It doesn't have to be a format suitable for other users or even one
// that is completely unambiguous.
static const char* escapeNonASCIIPrintableCharacters(StringView string)
{
    static std::array<char, 100> resultBuffer;
    size_t i = 0;
    auto append = [&i] (char character) {
        if (i < resultBuffer.size())
            resultBuffer[i++] = character;
    };
    for (auto character : string.codePoints()) {
        if (isASCIIPrintable(character))
            append(character);
        else {
            append('{');
            // Leading zeros are left out, the zeros after the first digit are not.
            unsigned shift = 32 - 4;
            while (shift && !(character >> shift))
                shift -= 4;
            for (; shift; shift -= 4)
                append(lowerNibbleToASCIIHexDigit(character >> shift));
            append(lowerNibbleToASCIIHexDigit(character));
            append('}');
        }
    }
    if (i == sizeof(resultBuffer))
        return "";
    resultBuffer[i] = '\0';
    return resultBuffer.data();
}

static const char* testDecode(ASCIILiteral encodingName, std::initializer_list<const char*> inputs, bool stripByteOrderMark = false)
{
    StringBuilder resultBuilder;
    auto codec = TestCodec(PAL::TextEncoding { encodingName });
    if (stripByteOrderMark)
        codec->stripByteOrderMark();
    size_t size = inputs.size();
    for (size_t i = 0; i < size; ++i) {
        auto vector = decodeHexTestBytes(inputs.begin()[i]);
        bool last = i == size - 1;
        bool sawError = false;
        resultBuilder.append(unsafeSpan(escapeNonASCIIPrintableCharacters(codec->decode(vector.span(), last, false, sawError))));
        if (sawError)
            resultBuilder.append(" ERROR"_s);
    }
    return escapeNonASCIIPrintableCharacters(resultBuilder.toString());
}

TEST(TextCodec, UTF8)
{
    EXPECT_STREQ("", testDecode("UTF-8"_s, { "" }));

    EXPECT_STREQ("{0}", testDecode("UTF-8"_s, { "00" }));

    EXPECT_STREQ("a", testDecode("UTF-8"_s, { "61" }));
    EXPECT_STREQ("a", testDecode("UTF-8"_s, { "", "61" }));
    EXPECT_STREQ("a", testDecode("UTF-8"_s, { "61", "" }));
    EXPECT_STREQ("a", testDecode("UTF-8"_s, { "", "61", "" }));

    EXPECT_STREQ("{B6}", testDecode("UTF-8"_s, { "C2 B6" }));
    EXPECT_STREQ("{B6}", testDecode("UTF-8"_s, { "C2", "B6" }));
    EXPECT_STREQ("{B6}", testDecode("UTF-8"_s, { "", "C2", "", "B6", "" }));
    EXPECT_STREQ("x{B6}", testDecode("UTF-8"_s, { "78 C2 B6" }));
    EXPECT_STREQ("{B6}x", testDecode("UTF-8"_s, { "C2 B6 78" }));

    EXPECT_STREQ("{2603}", testDecode("UTF-8"_s, { "E2 98 83" }));
    EXPECT_STREQ("{2603}", testDecode("UTF-8"_s, { "E2", "98", "83" }));
    EXPECT_STREQ("{2603}", testDecode("UTF-8"_s, { "", "E2", "", "98", "83" }));
    EXPECT_STREQ("{2603}", testDecode("UTF-8"_s, { "E2 98", "83" }));
    EXPECT_STREQ("{2603}", testDecode("UTF-8"_s, { "", "E2 98", "", "83", "" }));
    EXPECT_STREQ("{2603}", testDecode("UTF-8"_s, { "E2", "9883" }));
    EXPECT_STREQ("{2603}", testDecode("UTF-8"_s, { "", "E2", "", "9883", "" }));
    EXPECT_STREQ("x{2603}", testDecode("UTF-8"_s, { "78 E2 98 83" }));
    EXPECT_STREQ("{2603}x", testDecode("UTF-8"_s, { "E2 98 83 78" }));

    EXPECT_STREQ("{1F4A9}", testDecode("UTF-8"_s, { "F0 9F 92 A9" }));
    EXPECT_STREQ("{1F4A9}", testDecode("UTF-8"_s, { "F0", "9F", "92", "A9" }));
    EXPECT_STREQ("{1F4A9}", testDecode("UTF-8"_s, { "", "F0", "", "9F", "", "92", "" , "A9", "" }));
    EXPECT_STREQ("{1F4A9}", testDecode("UTF-8"_s, { "F09F92", "A9" }));
    EXPECT_STREQ("x{1F4A9}", testDecode("UTF-8"_s, { "78 F0 9F 92 A9" }));
    EXPECT_STREQ("{1F4A9}x", testDecode("UTF-8"_s, { "F0 9F 92 A9 78" }));
}

TEST(TextCodec, UTF8InvalidSequences)
{
    EXPECT_STREQ("{FFFD}? ERROR", testDecode("UTF-8"_s, { "E0 A5 3F" }));
    EXPECT_STREQ("{FFFD}? ERROR", testDecode("UTF-8"_s, { "E0 A5", "3F" }));
    EXPECT_STREQ("{FFFD}? ERROR", testDecode("UTF-8"_s, { "E0", "A5 3F" }));
    EXPECT_STREQ("{FFFD}? ERROR", testDecode("UTF-8"_s, { "E0", "A5", "3F" }));
    EXPECT_STREQ("{FFFD}? ERROR", testDecode("UTF-8"_s, { "E0", "", "A5", "", "3F" }));
    EXPECT_STREQ("{FFFD}? ERROR", testDecode("UTF-8"_s, { "E0", "", "A5", "", "3F", "" }));
    EXPECT_STREQ("{FFFD}? ERROR", testDecode("UTF-8"_s, { "", "E0", "", "A5", "", "3F", "" }));

    EXPECT_STREQ("a{FFFD}? ERROR", testDecode("UTF-8"_s, { "61 E0 A5 3F" }));
    EXPECT_STREQ("a{FFFD}? ERROR", testDecode("UTF-8"_s, { "61 E0 A5", "3F" }));
    EXPECT_STREQ("a{FFFD}? ERROR", testDecode("UTF-8"_s, { "61 E0", "A5 3F" }));
    EXPECT_STREQ("a{FFFD}? ERROR", testDecode("UTF-8"_s, { "61 E0", "A5", "3F" }));

    EXPECT_STREQ("{B6}{FFFD}? ERROR", testDecode("UTF-8"_s, { "C2 B6 E0 A5 3F" }));
    EXPECT_STREQ("{B6}{FFFD}? ERROR", testDecode("UTF-8"_s, { "C2 B6 E0 A5", "3F" }));
    EXPECT_STREQ("{B6}{FFFD}? ERROR", testDecode("UTF-8"_s, { "C2 B6 E0", "A5 3F" }));
    EXPECT_STREQ("{B6}{FFFD}? ERROR", testDecode("UTF-8"_s, { "C2 B6 E0", "A5", "3F" }));

    EXPECT_STREQ("{FFFD} ERROR", testDecode("UTF-8"_s, { "C2" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("UTF-8"_s, { "E2" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("UTF-8"_s, { "E2 98" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("UTF-8"_s, { "F0" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("UTF-8"_s, { "F0 9F" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("UTF-8"_s, { "F0 9F 92" }));

    EXPECT_STREQ("{FFFD} ERROR", testDecode("UTF-8"_s, { "E2", "98" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("UTF-8"_s, { "F0", "9F" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("UTF-8"_s, { "F0 9F", "92" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("UTF-8"_s, { "F0", "9F92" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("UTF-8"_s, { "F0", "9F", "92" }));

    EXPECT_STREQ("{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "C0 80" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "E0 80 80" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "F0 80 80 80" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "F8 80 80 80 80" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "FC 80 80 80 80 80" }));

    EXPECT_STREQ("{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "C1 BF" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "E0 81 BF" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "F0 80 81 BF" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "F8 80 80 81 BF" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "FC 80 80 80 81 BF" }));

    EXPECT_STREQ("{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "E0 82 80" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "F0 80 82 80" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "F8 80 80 82 80" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "FC 80 80 80 82 80" }));

    EXPECT_STREQ("{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "E0 9F BF" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "F0 80 9F BF" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "F8 80 80 9F BF" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "FC 80 80 80 9F BF" }));

    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "F0 80 A0 80" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "F8 80 80 A0 80" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "FC 80 80 80 A0 80" }));

    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "F0 8F BF BF" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "F8 80 8F BF BF" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "FC 80 80 8F BF BF" }));

    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "F8 80 90 80 80" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "FC 80 80 90 80 80" }));

    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "F8 84 8F BF BF" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "FC 80 84 8F BF BF" }));

    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "F4 90 80 80" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "FB BF BF BF BF" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "FD BF BF BF BF BF" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "ED A0 80" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "ED BF BF" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "ED A0 BD ED B2 A9" }));

    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "F8 84 90 80 80" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "FC 80 84 90 80 80" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "F0 8D A0 80" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "F0 8D BF BF" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD}{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "F0 8D A0 BD F0 8D B2 A9" }));

    EXPECT_STREQ("{FFFD} ERROR", testDecode("UTF-8"_s, { "80" }));
    EXPECT_STREQ("{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "80 80" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "80 80 80" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "80 80 80 80" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "80 80 80 80 80" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "80 80 80 80 80 80" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "80 80 80 80 80 80 80" }));
    EXPECT_STREQ("{B6}{FFFD} ERROR", testDecode("UTF-8"_s, { "C2 B6 80" }));
    EXPECT_STREQ("{2603}{FFFD} ERROR", testDecode("UTF-8"_s, { "E2 98 83 80" }));
    EXPECT_STREQ("{1F4A9}{FFFD} ERROR", testDecode("UTF-8"_s, { "F0 9F 92 A9 80" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "FB BF BF BF BF 80" }));
    EXPECT_STREQ("{FFFD}{FFFD}{FFFD}{FFFD}{FFFD}{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "FD BF BF BF BF BF 80" }));

    EXPECT_STREQ("{FFFD} ERROR", testDecode("UTF-8"_s, { "FE" }));
    EXPECT_STREQ("{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "FE 80" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("UTF-8"_s, { "FF" }));
    EXPECT_STREQ("{FFFD}{FFFD} ERROR", testDecode("UTF-8"_s, { "FF 80" }));
}

TEST(TextCodec, UTF16)
{
    EXPECT_STREQ("", testDecode("UTF-16LE"_s, { "" }));
    EXPECT_STREQ("a", testDecode("UTF-16LE"_s, { "61 00" }));
    EXPECT_STREQ("a", testDecode("UTF-16LE"_s, { "", "61 00", "" }));

    // A held byte.
    EXPECT_STREQ("a", testDecode("UTF-16LE"_s, { "61", "00" }));
    EXPECT_STREQ("a", testDecode("UTF-16LE"_s, { "61", "", "00" }));
    EXPECT_STREQ("a", testDecode("UTF-16BE"_s, { "00", "61" }));

    // A held lead surrogate.
    EXPECT_STREQ("{1F600}", testDecode("UTF-16LE"_s, { "3D D8 00 DE" }));
    EXPECT_STREQ("{1F600}", testDecode("UTF-16LE"_s, { "3D D8", "00 DE" }));
    EXPECT_STREQ("{1F600}", testDecode("UTF-16LE"_s, { "3D D8", "", "00 DE" }));
    EXPECT_STREQ("{1F600}", testDecode("UTF-16LE"_s, { "3D", "D8 00", "DE" }));
    EXPECT_STREQ("{1F600}", testDecode("UTF-16BE"_s, { "D8 3D", "DE 00" }));
    EXPECT_STREQ("a{1F600}", testDecode("UTF-16LE"_s, { "61 00 3D D8", "00 DE" }));
    EXPECT_STREQ("{FFFD}a ERROR", testDecode("UTF-16LE"_s, { "3D D8", "61 00" }));
    EXPECT_STREQ("{FFFD}a{FFFD} ERROR", testDecode("UTF-16LE"_s, { "3D D8", "61 00 62" }));
    EXPECT_STREQ("{FFFD}{FFFD} ERROR", testDecode("UTF-16LE"_s, { "3D D8", "3D D8" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("UTF-16LE"_s, { "00 DC" }));

    // Flushing a held byte or lead surrogate, with 0- and 1-byte chunks.
    EXPECT_STREQ("{FFFD} ERROR", testDecode("UTF-16LE"_s, { "61" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("UTF-16LE"_s, { "61", "" }));
    EXPECT_STREQ("a{FFFD} ERROR", testDecode("UTF-16LE"_s, { "61 00 62" }));
    EXPECT_STREQ("a{FFFD} ERROR", testDecode("UTF-16LE"_s, { "61 00", "62" }));
    EXPECT_STREQ("a{FFFD} ERROR", testDecode("UTF-16BE"_s, { "00 61 00" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("UTF-16LE"_s, { "3D D8" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("UTF-16LE"_s, { "3D D8", "" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("UTF-16LE"_s, { "3D D8", "61" }));

    // The byte order mark is kept unless the codec is told to strip it, and only a leading one is stripped.
    EXPECT_STREQ("{FEFF}a", testDecode("UTF-16LE"_s, { "FF FE 61 00" }));
    EXPECT_STREQ("a", testDecode("UTF-16LE"_s, { "FF FE 61 00" }, true));
    EXPECT_STREQ("a", testDecode("UTF-16LE"_s, { "FF", "FE 61 00" }, true));
    EXPECT_STREQ("a", testDecode("UTF-16LE"_s, { "", "FF FE 61 00" }, true));
    EXPECT_STREQ("", testDecode("UTF-16LE"_s, { "FF FE" }, true));
    EXPECT_STREQ("{FEFF}", testDecode("UTF-16LE"_s, { "FF FE FF FE" }, true));
    EXPECT_STREQ("a{FEFF}", testDecode("UTF-16LE"_s, { "61 00 FF FE" }, true));
    EXPECT_STREQ("a", testDecode("UTF-16BE"_s, { "FE FF 00 61" }, true));
}

static Vector<uint8_t> testEncode(StringView string)
{
    auto bytes = PAL::TextEncoding { "UTF-8"_s }.encode(string, PAL::UnencodableHandling::Entities, PAL::NFCNormalize::No);
    EXPECT_EQ(bytes.capacity(), bytes.size()) << escapeNonASCIIPrintableCharacters(string);
    return bytes;
}

static Vector<uint8_t> testEncodeLatin1(std::initializer_list<Latin1Character> characters)
{
    return testEncode(std::span<const Latin1Character> { characters });
}

static Vector<uint8_t> testEncodeUTF16(std::initializer_list<char16_t> characters)
{
    return testEncode(std::span<const char16_t> { characters });
}

TEST(TextCodec, UTF8Encode)
{
    EXPECT_EQ(decodeHexTestBytes("61 62 63"), testEncode("abc"_s));
    EXPECT_EQ(decodeHexTestBytes("78 C2 B6 C3 BF"), testEncodeLatin1({ 'x', 0xB6, 0xFF }));

    EXPECT_EQ(decodeHexTestBytes("61 62 63"), testEncodeUTF16({ 'a', 'b', 'c' }));
    EXPECT_EQ(decodeHexTestBytes("C2 B6 E2 98 83 E4 B8 AD"), testEncodeUTF16({ 0xB6, 0x2603, 0x4E2D }));
    EXPECT_EQ(decodeHexTestBytes("78 F0 9F 92 A9"), testEncodeUTF16({ 'x', 0xD83D, 0xDCA9 }));

    EXPECT_EQ(decodeHexTestBytes("61 EF BF BD 62"), testEncodeUTF16({ 'a', 0xD800, 'b' }));
    EXPECT_EQ(decodeHexTestBytes("EF BF BD"), testEncodeUTF16({ 0xDC00 }));
    EXPECT_EQ(decodeHexTestBytes("E2 98 83 EF BF BD"), testEncodeUTF16({ 0x2603, 0xD83D }));
    EXPECT_EQ(decodeHexTestBytes("EF BF BD EF BF BD"), testEncodeUTF16({ 0xDCA9, 0xD83D }));
    EXPECT_EQ(decodeHexTestBytes("F0 9F 92 A9 EF BF BD"), testEncodeUTF16({ 0xD83D, 0xDCA9, 0xD800 }));
}

static String testEncodeUnencodable(ASCIILiteral encodingName, std::initializer_list<char16_t> characters, PAL::UnencodableHandling handling)
{
    auto bytes = PAL::TextEncoding { encodingName }.encode(std::span<const char16_t> { characters }, handling, PAL::NFCNormalize::No);
    return byteCast<Latin1Character>(bytes.span());
}

// The single-byte encoders write a lone surrogate as its own code point in an entity, and Latin-1 writes
// U+FFFD.
TEST(TextCodec, SingleByteEncodeLoneSurrogate)
{
    for (auto name : { "windows-1253"_s, "ISO-8859-3"_s }) {
        EXPECT_STREQ("a&#55296;b", testEncodeUnencodable(name, { 'a', 0xD800, 'b' }, PAL::UnencodableHandling::Entities).ascii().data());
        EXPECT_STREQ("a%26%2355296%3Bb", testEncodeUnencodable(name, { 'a', 0xD800, 'b' }, PAL::UnencodableHandling::URLEncodedEntities).ascii().data());
        EXPECT_STREQ("&#56320;", testEncodeUnencodable(name, { 0xDC00 }, PAL::UnencodableHandling::Entities).ascii().data());
        EXPECT_STREQ("%26%2356320%3B", testEncodeUnencodable(name, { 0xDC00 }, PAL::UnencodableHandling::URLEncodedEntities).ascii().data());
    }

    EXPECT_STREQ("a&#65533;b", testEncodeUnencodable("windows-1252"_s, { 'a', 0xD800, 'b' }, PAL::UnencodableHandling::Entities).ascii().data());
    EXPECT_STREQ("a%26%2365533%3Bb", testEncodeUnencodable("windows-1252"_s, { 'a', 0xD800, 'b' }, PAL::UnencodableHandling::URLEncodedEntities).ascii().data());
    EXPECT_STREQ("&#65533;", testEncodeUnencodable("windows-1252"_s, { 0xDC00 }, PAL::UnencodableHandling::Entities).ascii().data());
    EXPECT_STREQ("%26%2365533%3B", testEncodeUnencodable("windows-1252"_s, { 0xDC00 }, PAL::UnencodableHandling::URLEncodedEntities).ascii().data());
}

static String testDecodeWhole(ASCIILiteral encodingName, std::span<const uint8_t> bytes)
{
    auto codec = TestCodec(PAL::TextEncoding { encodingName });
    bool sawError = false;
    String decoded = codec->decode(bytes, true, false, sawError);
    EXPECT_FALSE(sawError);
    return decoded;
}

// windows-1252 input whose bytes that decode to themselves end on a 32-byte block, in the 8-bit
// decoder and, after a byte that is not Latin-1, in the 16-bit decoder.
TEST(TextCodec, Windows1252DecodeEndingOnBlock)
{
    for (size_t length : { 32u, 64u, 96u }) {
        Vector<uint8_t> bytes(FillWith { }, length - 1, 'q');
        bytes.append(0xA0);
        String decoded = testDecodeWhole("windows-1252"_s, bytes.span());
        EXPECT_TRUE(decoded.is8Bit());
        EXPECT_TRUE(decoded == String { byteCast<Latin1Character>(bytes.span()) }) << length;

        Vector<uint8_t> afterEuro { 0x80 };
        afterEuro.appendVector(bytes);
        StringBuilder expected;
        expected.append(static_cast<char16_t>(0x20AC));
        expected.append(byteCast<Latin1Character>(bytes.span()));
        decoded = testDecodeWhole("windows-1252"_s, afterEuro.span());
        EXPECT_FALSE(decoded.is8Bit());
        EXPECT_TRUE(decoded == expected.toString()) << length;
    }
}

static Vector<uint8_t> testEncodeBytes(ASCIILiteral encodingName, std::initializer_list<char16_t> characters)
{
    return PAL::TextEncoding { encodingName }.encode(std::span<const char16_t> { characters }, PAL::UnencodableHandling::Entities, PAL::NFCNormalize::No);
}

// A code point with several pointers in an index encodes as the first, the encoders' maps for EUC-JP, Shift_JIS, EUC-KR and
// gb18030 being built from the pointers in ascending order.
TEST(TextCodec, CJKEncodeFirstPointer)
{
    EXPECT_EQ(decodeHexTestBytes("A2 E2"), testEncodeBytes("EUC-JP"_s, { 0x2252 }));
    EXPECT_EQ(decodeHexTestBytes("A2 E8"), testEncodeBytes("EUC-JP"_s, { 0x2235 }));
    EXPECT_EQ(decodeHexTestBytes("A2 CC"), testEncodeBytes("EUC-JP"_s, { 0xFFE2 }));
    EXPECT_EQ(decodeHexTestBytes("AD E2"), testEncodeBytes("EUC-JP"_s, { 0x2116 }));
    EXPECT_EQ(decodeHexTestBytes("A1 A1"), testEncodeBytes("gb18030"_s, { 0x3000 }));
    EXPECT_EQ(decodeHexTestBytes("A1 A1"), testEncodeBytes("GBK"_s, { 0x3000 }));
}

// Shift_JIS leaves out the pointers 8272 to 8835 of the JIS X 0208 index, so a code point that has one there encodes as its
// other, where EUC-JP encodes it as the first.
TEST(TextCodec, ShiftJISEncodeExcludedPointers)
{
    EXPECT_EQ(decodeHexTestBytes("81 E0"), testEncodeBytes("Shift_JIS"_s, { 0x2252 }));
    EXPECT_EQ(decodeHexTestBytes("81 CA"), testEncodeBytes("Shift_JIS"_s, { 0xFFE2 }));
    EXPECT_EQ(decodeHexTestBytes("87 82"), testEncodeBytes("Shift_JIS"_s, { 0x2116 }));
    EXPECT_EQ(decodeHexTestBytes("FA 68"), testEncodeBytes("Shift_JIS"_s, { 0x4E28 }));
    EXPECT_EQ(decodeHexTestBytes("FA 5C"), testEncodeBytes("Shift_JIS"_s, { 0x7E8A }));
    EXPECT_EQ(decodeHexTestBytes("F9 AD"), testEncodeBytes("EUC-JP"_s, { 0x4E28 }));
    EXPECT_EQ(decodeHexTestBytes("F9 A1"), testEncodeBytes("EUC-JP"_s, { 0x7E8A }));
}

// Big5 encodes from pointer 5024, as the first pointer of a code point, but as the last for six of them; it has code points
// above U+FFFF.
TEST(TextCodec, Big5EncodePointers)
{
    EXPECT_EQ(decodeHexTestBytes("F9 F9"), testEncodeBytes("Big5"_s, { 0x2550 }));
    EXPECT_EQ(decodeHexTestBytes("F9 E9"), testEncodeBytes("Big5"_s, { 0x255E }));
    EXPECT_EQ(decodeHexTestBytes("F9 EB"), testEncodeBytes("Big5"_s, { 0x2561 }));
    EXPECT_EQ(decodeHexTestBytes("F9 EA"), testEncodeBytes("Big5"_s, { 0x256A }));
    EXPECT_EQ(decodeHexTestBytes("A4 51"), testEncodeBytes("Big5"_s, { 0x5341 }));
    EXPECT_EQ(decodeHexTestBytes("A4 CA"), testEncodeBytes("Big5"_s, { 0x5345 }));
    EXPECT_EQ(decodeHexTestBytes("A1 B2"), testEncodeBytes("Big5"_s, { 0x3003 }));
    EXPECT_EQ(decodeHexTestBytes("A2 CD"), testEncodeBytes("Big5"_s, { 0x5344 }));
    EXPECT_EQ(decodeHexTestBytes("A2 7E"), testEncodeBytes("Big5"_s, { 0x256D }));
    EXPECT_EQ(decodeHexTestBytes("C8 7A"), testEncodeBytes("Big5"_s, { 0xD840, 0xDCCC }));
    EXPECT_EQ(decodeHexTestBytes("FE FD"), testEncodeBytes("Big5"_s, { 0xD864, 0xDD0D }));
}

// EUC-JP and Shift_JIS decode and encode.

static Vector<uint8_t> testASCIIBytes(ASCIILiteral string)
{
    Vector<uint8_t> result;
    for (auto character : unsafeSpan(string.characters()))
        result.append(static_cast<uint8_t>(character));
    return result;
}

static Vector<uint8_t> testEncodeJapanese(ASCIILiteral encodingName, std::initializer_list<char16_t> characters, PAL::UnencodableHandling handling = PAL::UnencodableHandling::Entities)
{
    auto bytes = PAL::TextEncoding { encodingName }.encode(std::span<const char16_t> { characters }, handling, PAL::NFCNormalize::No);
    EXPECT_EQ(bytes.capacity(), bytes.size()) << encodingName.characters();
    return bytes;
}

TEST(TextCodec, EUCJPDecode)
{
    EXPECT_STREQ("abc", testDecode("EUC-JP"_s, { "61 62 63" }));
    EXPECT_STREQ("{3042}", testDecode("EUC-JP"_s, { "A4 A2" }));
    EXPECT_STREQ("a{4E9C}b", testDecode("EUC-JP"_s, { "61 B0 A1 62" }));
    EXPECT_STREQ("{3042}", testDecode("EUC-JP"_s, { "A4", "A2" }));
    // Half-width katakana after 0x8E.
    EXPECT_STREQ("{FF61}{FF9F}", testDecode("EUC-JP"_s, { "8E A1 8E DF" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("EUC-JP"_s, { "8E E0" }));
    // JIS X 0212 after 0x8F, JIS X 0208 without it, and the Latin-1 characters of JIS X 0208.
    EXPECT_STREQ("{4E02}", testDecode("EUC-JP"_s, { "8F B0 A1" }));
    EXPECT_STREQ("{4E9C}", testDecode("EUC-JP"_s, { "B0 A1" }));
    EXPECT_STREQ("a{B0}{F7}{3042}", testDecode("EUC-JP"_s, { "61 A1 EB A1 E0 A4 A2" }));
    // An error, and an ASCII byte after it that is parsed again.
    EXPECT_STREQ("{FFFD}A ERROR", testDecode("EUC-JP"_s, { "A4 41" }));
    EXPECT_STREQ("{FFFD}{FFFD} ERROR", testDecode("EUC-JP"_s, { "FF 80" }));
    EXPECT_STREQ("{FFFD}A ERROR", testDecode("EUC-JP"_s, { "8F 41" }));
    // A lead at the end of the input is an error when it flushes.
    EXPECT_STREQ("{FFFD} ERROR", testDecode("EUC-JP"_s, { "A4" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("EUC-JP"_s, { "8F" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("EUC-JP"_s, { "8F B0" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("EUC-JP"_s, { "8F B0", "" }));
    // The flush clears the JIS X 0212 flag with the lead.
    auto codec = TestCodec(PAL::TextEncoding { "EUC-JP"_s });
    bool sawError = false;
    auto first = decodeHexTestBytes("8F B0");
    EXPECT_STREQ("{FFFD}", escapeNonASCIIPrintableCharacters(codec->decode(first.span(), true, false, sawError)));
    EXPECT_TRUE(sawError);
    sawError = false;
    auto second = decodeHexTestBytes("B0 A1");
    EXPECT_STREQ("{4E9C}", escapeNonASCIIPrintableCharacters(codec->decode(second.span(), true, false, sawError)));
    EXPECT_FALSE(sawError);
}

TEST(TextCodec, ShiftJISDecode)
{
    EXPECT_STREQ("abc", testDecode("Shift_JIS"_s, { "61 62 63" }));
    // 0x80 is U+0080, and 0xA1 to 0xDF are half-width katakana.
    EXPECT_STREQ("a{80}b", testDecode("Shift_JIS"_s, { "61 80 62" }));
    EXPECT_STREQ("{FF61}{FF9F}", testDecode("Shift_JIS"_s, { "A1 DF" }));
    EXPECT_STREQ("{3000}{3042}{4E9C}", testDecode("Shift_JIS"_s, { "81 40 82 A0 88 9F" }));
    EXPECT_STREQ("{3042}", testDecode("Shift_JIS"_s, { "82", "A0" }));
    EXPECT_STREQ("a{B0}{F7}", testDecode("Shift_JIS"_s, { "61 81 8B 81 80" }));
    // The end-user-defined area, pointers 8836 to 10715, is U+E000 up, and pointers 8272 to 8835 decode.
    EXPECT_STREQ("{E000}{E757}", testDecode("Shift_JIS"_s, { "F0 40 F9 FC" }));
    EXPECT_STREQ("{7E8A}{2460}", testDecode("Shift_JIS"_s, { "ED 40 87 40" }));
    // Errors: a trail byte out of range, an ASCII byte that is parsed again, a byte that is no lead.
    EXPECT_STREQ("{FFFD}{7F} ERROR", testDecode("Shift_JIS"_s, { "81 7F" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("Shift_JIS"_s, { "81 FD" }));
    EXPECT_STREQ("{FFFD}{FFFD} ERROR", testDecode("Shift_JIS"_s, { "A0 FD" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("Shift_JIS"_s, { "81" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("Shift_JIS"_s, { "FC" }));
}

TEST(TextCodec, EUCJPEncode)
{
    EXPECT_EQ(testASCIIBytes("abc"_s), testEncodeJapanese("EUC-JP"_s, { 'a', 'b', 'c' }));
    EXPECT_EQ(decodeHexTestBytes("A4 A2 B0 A1"), testEncodeJapanese("EUC-JP"_s, { 0x3042, 0x4E9C }));
    // The yen sign and overline are ASCII, half-width katakana take 0x8E, and the minus sign is U+FF0D.
    EXPECT_EQ(decodeHexTestBytes("5C 7E"), testEncodeJapanese("EUC-JP"_s, { 0xA5, 0x203E }));
    EXPECT_EQ(decodeHexTestBytes("8E A1 8E DF"), testEncodeJapanese("EUC-JP"_s, { 0xFF61, 0xFF9F }));
    EXPECT_EQ(decodeHexTestBytes("A1 DD"), testEncodeJapanese("EUC-JP"_s, { 0x2212 }));
    EXPECT_EQ(decodeHexTestBytes("A1 DD"), testEncodeJapanese("EUC-JP"_s, { 0xFF0D }));
    // The first pointer of a code point, even in 8272 to 8835.
    EXPECT_EQ(decodeHexTestBytes("F9 A1"), testEncodeJapanese("EUC-JP"_s, { 0x7E8A }));
    EXPECT_EQ(decodeHexTestBytes("61 62 63 64 65 66 67 68 69 6A 6B 6C 6D 6E 6F 70 A4 A2"), testEncodeJapanese("EUC-JP"_s, { 'a', 'b', 'c', 'd', 'e', 'f', 'g', 'h', 'i', 'j', 'k', 'l', 'm', 'n', 'o', 'p', 0x3042 }));
    // Unencodable code points, a lone surrogate among them, and U+0080 (not encodable, unlike Shift_JIS).
    EXPECT_EQ(testASCIIBytes("a&#55296;b"_s), testEncodeJapanese("EUC-JP"_s, { 'a', 0xD800, 'b' }));
    EXPECT_EQ(testASCIIBytes("a%26%2355296%3Bb"_s), testEncodeJapanese("EUC-JP"_s, { 'a', 0xD800, 'b' }, PAL::UnencodableHandling::URLEncodedEntities));
    EXPECT_EQ(testASCIIBytes("&#56320;"_s), testEncodeJapanese("EUC-JP"_s, { 0xDC00 }));
    EXPECT_EQ(testASCIIBytes("&#128512;"_s), testEncodeJapanese("EUC-JP"_s, { 0xD83D, 0xDE00 }));
    EXPECT_EQ(testASCIIBytes("%26%23128512%3B"_s), testEncodeJapanese("EUC-JP"_s, { 0xD83D, 0xDE00 }, PAL::UnencodableHandling::URLEncodedEntities));
    EXPECT_EQ(testASCIIBytes("&#128;"_s), testEncodeJapanese("EUC-JP"_s, { 0x80 }));
}

TEST(TextCodec, ShiftJISEncode)
{
    EXPECT_EQ(testASCIIBytes("abc"_s), testEncodeJapanese("Shift_JIS"_s, { 'a', 'b', 'c' }));
    EXPECT_EQ(decodeHexTestBytes("82 A0 88 9F"), testEncodeJapanese("Shift_JIS"_s, { 0x3042, 0x4E9C }));
    // U+0080 is its own byte, the yen sign and overline are ASCII, half-width katakana are one byte, and
    // the minus sign is U+FF0D.
    EXPECT_EQ(decodeHexTestBytes("80"), testEncodeJapanese("Shift_JIS"_s, { 0x80 }));
    EXPECT_EQ(decodeHexTestBytes("5C 7E"), testEncodeJapanese("Shift_JIS"_s, { 0xA5, 0x203E }));
    EXPECT_EQ(decodeHexTestBytes("A1 DF"), testEncodeJapanese("Shift_JIS"_s, { 0xFF61, 0xFF9F }));
    EXPECT_EQ(decodeHexTestBytes("81 7C"), testEncodeJapanese("Shift_JIS"_s, { 0x2212 }));
    // A code point whose first pointer is in 8272 to 8835 takes its next one, and one with several takes the first.
    EXPECT_EQ(decodeHexTestBytes("FA 5C"), testEncodeJapanese("Shift_JIS"_s, { 0x7E8A }));
    EXPECT_EQ(decodeHexTestBytes("81 E6"), testEncodeJapanese("Shift_JIS"_s, { 0x2235 }));
    EXPECT_EQ(decodeHexTestBytes("81 8B 81 80"), testEncodeJapanese("Shift_JIS"_s, { 0xB0, 0xF7 }));
    EXPECT_EQ(testASCIIBytes("a&#55296;b"_s), testEncodeJapanese("Shift_JIS"_s, { 'a', 0xD800, 'b' }));
    EXPECT_EQ(testASCIIBytes("a%26%2355296%3Bb"_s), testEncodeJapanese("Shift_JIS"_s, { 'a', 0xD800, 'b' }, PAL::UnencodableHandling::URLEncodedEntities));
    EXPECT_EQ(testASCIIBytes("&#56320;"_s), testEncodeJapanese("Shift_JIS"_s, { 0xDC00 }));
    EXPECT_EQ(testASCIIBytes("&#128512;"_s), testEncodeJapanese("Shift_JIS"_s, { 0xD83D, 0xDE00 }));
    EXPECT_EQ(testASCIIBytes("%26%23128512%3B"_s), testEncodeJapanese("Shift_JIS"_s, { 0xD83D, 0xDE00 }, PAL::UnencodableHandling::URLEncodedEntities));
}

// Decodes the first input stopping on an error, then the second with a flush, and joins the two results with '|'.
static const char* testDecodeStoppingOnError(ASCIILiteral encodingName, const char* first, const char* second)
{
    StringBuilder resultBuilder;
    auto codec = TestCodec(PAL::TextEncoding { encodingName });
    auto firstBytes = decodeHexTestBytes(first);
    bool sawError = false;
    resultBuilder.append(codec->decode(firstBytes.span(), false, true, sawError));
    resultBuilder.append('|');
    auto secondBytes = decodeHexTestBytes(second);
    sawError = false;
    resultBuilder.append(codec->decode(secondBytes.span(), true, false, sawError));
    return escapeNonASCIIPrintableCharacters(resultBuilder.toString());
}

// An escape sequence chooses the state; two escape sequences with nothing decoded between them are an error, and an
// escape sequence that is not one gives back its bytes.
TEST(TextCodec, ISO2022JPDecode)
{
    EXPECT_STREQ("{4E9C}a", testDecode("ISO-2022-JP"_s, { "1B 24 42 30 21 1B 28 42 61" }));
    EXPECT_STREQ("{FFFD}a ERROR", testDecode("ISO-2022-JP"_s, { "1B 28 4A 1B 28 42 61" }));
    EXPECT_STREQ("{A5}{203E}a", testDecode("ISO-2022-JP"_s, { "1B 28 4A 5C 7E 61" }));
    EXPECT_STREQ("{FF61}{FF9F}", testDecode("ISO-2022-JP"_s, { "1B 28 49 21 5F" }));
    EXPECT_STREQ("{FFFD}a ERROR", testDecode("ISO-2022-JP"_s, { "1B 24 42 30 1B 28 42 61" }));
    EXPECT_STREQ("{FFFD}(Ab ERROR", testDecode("ISO-2022-JP"_s, { "1B 28 41 62" }));
    EXPECT_STREQ("{FFFD}a ERROR", testDecode("ISO-2022-JP"_s, { "1B 61" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("ISO-2022-JP"_s, { "0E" }));
    EXPECT_STREQ("{4E9C}", testDecode("ISO-2022-JP"_s, { "1B 24", "42 30 21" }));
    EXPECT_STREQ("aaaaaaaa{A5}aaaaaaaa", testDecode("ISO-2022-JP"_s, { "61 61 61 61 61 61 61 61 1B 28 4A 5C 61 61 61 61 61 61 61 61" }));
    EXPECT_STREQ("aaaaaaaa{FFFD}aaaaaaaa ERROR", testDecode("ISO-2022-JP"_s, { "61 61 61 61 61 61 61 61 0E 61 61 61 61 61 61 61 61" }));
    EXPECT_STREQ("aaaaaaaa{A5}aaaaaaaa", testDecode("ISO-2022-JP"_s, { "1B 28 4A 61 61 61 61 61 61 61 61 5C 61 61 61 61 61 61 61 61" }));
    EXPECT_STREQ("aaaaaaaaaaaaaaaaab", testDecode("ISO-2022-JP"_s, { "1B 28 42 61 61 61 61 61 61 61 61 61 61 61 61 61 61 61 61 61 1B 28 42 62" }));
}

// At the end, an unfinished character or escape sequence is an error, and the lead byte of an unfinished escape sequence is
// decoded again in the state before it.
TEST(TextCodec, ISO2022JPDecodeFlush)
{
    EXPECT_STREQ("{FFFD} ERROR", testDecode("ISO-2022-JP"_s, { "1B" }));
    EXPECT_STREQ("{FFFD}$ ERROR", testDecode("ISO-2022-JP"_s, { "1B 24" }));
    EXPECT_STREQ("{FFFD}{FFFD} ERROR", testDecode("ISO-2022-JP"_s, { "1B 24 42 1B 24" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("ISO-2022-JP"_s, { "1B 24 42 30" }));
    EXPECT_STREQ("{FFFD}|a", testDecodeStoppingOnError("ISO-2022-JP"_s, "1B 61", ""));
}

// Four pointers decode to two code points each, an ASCII byte after a lead byte is decoded again, and some pointers decode
// above U+FFFF.
TEST(TextCodec, Big5Decode)
{
    EXPECT_STREQ("{CA}{304}{CA}{30C}{EA}{304}{EA}{30C}", testDecode("Big5"_s, { "88 62 88 64 88 A3 88 A5" }));
    EXPECT_STREQ("{4E00}", testDecode("Big5"_s, { "A4 40" }));
    EXPECT_STREQ("{4E00}", testDecode("Big5"_s, { "A4", "40" }));
    EXPECT_STREQ("{FFFD}a ERROR", testDecode("Big5"_s, { "81 61" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("Big5"_s, { "81 FF" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("Big5"_s, { "A4" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("Big5"_s, { "80" }));
    EXPECT_STREQ("{FFFD}|", testDecodeStoppingOnError("Big5"_s, "81 61", ""));

    auto bytes = decodeHexTestBytes("C8 7A");
    bool sawError = false;
    auto decoded = TestCodec(PAL::TextEncoding { "Big5"_s })->decode(bytes.span(), true, false, sawError);
    EXPECT_FALSE(sawError);
    ASSERT_EQ(2u, decoded.length());
    EXPECT_EQ(0xD840, decoded[0]);
    EXPECT_EQ(0xDCCC, decoded[1]);
}

// The encoder writes an escape sequence before each change of character set and ends in ASCII; it writes the
// escape bytes 0E, 0F and 1B as unencodable U+FFFD, and returns to ASCII before an unencodable character only from JIS X 0208.
TEST(TextCodec, ISO2022JPEncode)
{
    auto entities = PAL::UnencodableHandling::Entities;
    auto urlEncodedEntities = PAL::UnencodableHandling::URLEncodedEntities;
    EXPECT_STREQ("a\x1B$B0!\x1B(Bb", makeUTF8CString(testEncodeUnencodable("ISO-2022-JP"_s, { 'a', 0x4E9C, 'b' }, entities)).legacyCStringPointer());
    EXPECT_STREQ("\x1B(J\\\x1B(B", makeUTF8CString(testEncodeUnencodable("ISO-2022-JP"_s, { 0xA5 }, entities)).legacyCStringPointer());
    EXPECT_STREQ("\x1B(J\\\x1B(B\\", makeUTF8CString(testEncodeUnencodable("ISO-2022-JP"_s, { 0xA5, '\\' }, entities)).legacyCStringPointer());
    EXPECT_STREQ("\x1B(J~\x1B(B", makeUTF8CString(testEncodeUnencodable("ISO-2022-JP"_s, { 0x203E }, entities)).legacyCStringPointer());
    EXPECT_STREQ("\x1B$B!#\x1B(B", makeUTF8CString(testEncodeUnencodable("ISO-2022-JP"_s, { 0xFF61 }, entities)).legacyCStringPointer());
    EXPECT_STREQ("\x1B$B!,\x1B(B", makeUTF8CString(testEncodeUnencodable("ISO-2022-JP"_s, { 0xFF9F }, entities)).legacyCStringPointer());
    EXPECT_STREQ("\x1B$B!]\x1B(B", makeUTF8CString(testEncodeUnencodable("ISO-2022-JP"_s, { 0x2212 }, entities)).legacyCStringPointer());
    EXPECT_STREQ("&#65533;", makeUTF8CString(testEncodeUnencodable("ISO-2022-JP"_s, { 0x0E }, entities)).legacyCStringPointer());
    EXPECT_STREQ("%26%2365533%3B", makeUTF8CString(testEncodeUnencodable("ISO-2022-JP"_s, { 0x0E }, urlEncodedEntities)).legacyCStringPointer());
    EXPECT_STREQ("\x1B$B0!\x1B(B&#65533;", makeUTF8CString(testEncodeUnencodable("ISO-2022-JP"_s, { 0x4E9C, 0x1B }, entities)).legacyCStringPointer());
    EXPECT_STREQ("\x1B$B0!\x1B(B&#256;", makeUTF8CString(testEncodeUnencodable("ISO-2022-JP"_s, { 0x4E9C, 0x0100 }, entities)).legacyCStringPointer());
    EXPECT_STREQ("\x1B(J\\&#256;\x1B(B", makeUTF8CString(testEncodeUnencodable("ISO-2022-JP"_s, { 0xA5, 0x0100 }, entities)).legacyCStringPointer());
    EXPECT_STREQ("&#55296;", makeUTF8CString(testEncodeUnencodable("ISO-2022-JP"_s, { 0xD800 }, entities)).legacyCStringPointer());
    EXPECT_STREQ("%26%2355296%3B", makeUTF8CString(testEncodeUnencodable("ISO-2022-JP"_s, { 0xD800 }, urlEncodedEntities)).legacyCStringPointer());
    EXPECT_STREQ("\x1B$B0!\x1B(B&#56320;", makeUTF8CString(testEncodeUnencodable("ISO-2022-JP"_s, { 0x4E9C, 0xDC00 }, entities)).legacyCStringPointer());
    EXPECT_STREQ("aaaaaaaa&#65533;bbbbbbbb", makeUTF8CString(testEncodeUnencodable("ISO-2022-JP"_s, { 'a', 'a', 'a', 'a', 'a', 'a', 'a', 'a', 0x1B, 'b', 'b', 'b', 'b', 'b', 'b', 'b', 'b' }, entities)).legacyCStringPointer());
}

// The encoder writes its bytes in chunks, so a run of escape sequences and URL encoded entities that is longer than
// one chunk, from each offset within the first 40 bytes, comes out whole.
TEST(TextCodec, ISO2022JPEncodeLongRunsOfEscapesAndEntities)
{
    for (unsigned leading = 0; leading < 40; ++leading) {
        Vector<char16_t> characters;
        StringBuilder expected;
        for (unsigned i = 0; i < leading; ++i) {
            characters.append('a');
            expected.append('a');
        }
        for (unsigned i = 0; i < 40; ++i) {
            characters.append(0x4E9C);
            characters.append(0xD83D);
            characters.append(0xDE00);
            expected.append("\x1B$B0!\x1B(B%26%23128512%3B"_s);
        }
        auto bytes = PAL::TextEncoding { "ISO-2022-JP"_s }.encode(characters.span(), PAL::UnencodableHandling::URLEncodedEntities, PAL::NFCNormalize::No);
        EXPECT_EQ(expected.toString(), String(byteCast<Latin1Character>(bytes.span()))) << "leading " << leading;
    }
}

// A code point whose only Big5 pointers are below 5024 is unencodable, as is a lone surrogate.
TEST(TextCodec, Big5EncodeUnencodable)
{
    EXPECT_EQ(decodeHexTestBytes("A4 40"), testEncodeBytes("Big5"_s, { 0x4E00 }));
    EXPECT_STREQ("&#202;", testEncodeUnencodable("Big5"_s, { 0xCA }, PAL::UnencodableHandling::Entities).ascii().data());
    EXPECT_STREQ("&#160359;", testEncodeUnencodable("Big5"_s, { 0xD85C, 0xDE67 }, PAL::UnencodableHandling::Entities).ascii().data());
    EXPECT_STREQ("&#55296;", testEncodeUnencodable("Big5"_s, { 0xD800 }, PAL::UnencodableHandling::Entities).ascii().data());
    EXPECT_STREQ("%26%2355296%3B", testEncodeUnencodable("Big5"_s, { 0xD800 }, PAL::UnencodableHandling::URLEncodedEntities).ascii().data());
}

// Decodes the input in one call that flushes and stops on an error, and expects the error.
static const char* testDecodeStoppingOnErrorWithFlush(ASCIILiteral encodingName, const char* input)
{
    auto codec = TestCodec(PAL::TextEncoding { encodingName });
    auto vector = decodeHexTestBytes(input);
    bool sawError = false;
    auto result = codec->decode(vector.span(), true, true, sawError);
    EXPECT_TRUE(sawError);
    return escapeNonASCIIPrintableCharacters(result);
}

TEST(TextCodec, GB18030Decode)
{
    EXPECT_STREQ("a{20AC}{3000}{3000}", testDecode("gb18030"_s, { "61 80 A1 A1 A3 A0" }));
    EXPECT_STREQ("a{20AC}{3000}", testDecode("GBK"_s, { "61 80 A1 A1" }));
    EXPECT_STREQ("{3000}", testDecode("gb18030"_s, { "A1", "A1" }));

    // Four-byte sequences, by the ranges.
    EXPECT_STREQ("{80}", testDecode("gb18030"_s, { "81 30 81 30" }));
    EXPECT_STREQ("{80}", testDecode("gb18030"_s, { "81", "30", "", "81", "30" }));
    EXPECT_STREQ("{80}", testDecode("GBK"_s, { "81 30", "81 30" }));
    EXPECT_STREQ("{FFFF}", testDecode("gb18030"_s, { "84 31 A4 39" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("gb18030"_s, { "84 31 A5 30" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("gb18030"_s, { "8F 39 FE 39" }));
    EXPECT_STREQ("{10000}", testDecode("gb18030"_s, { "90 30 81 30" }));
    EXPECT_STREQ("{10FFFF}", testDecode("gb18030"_s, { "E3 32 9A 35" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("gb18030"_s, { "E3 32 9A 36" }));
    EXPECT_STREQ("{E7C7}", testDecode("gb18030"_s, { "81 35 F4 37" }));

    // A sequence that fails after its second or third byte, whose held bytes are parsed again.
    EXPECT_STREQ("{FFFD}0{4E04} ERROR", testDecode("gb18030"_s, { "81 30 81 41" }));
    EXPECT_STREQ("{FFFD}0{4E04} ERROR", testDecode("gb18030"_s, { "81 30 81", "41" }));
    EXPECT_STREQ("{FFFD}0{FFFD}! ERROR", testDecode("gb18030"_s, { "81 30 81 21" }));
    EXPECT_STREQ("{FFFD}0! ERROR", testDecode("gb18030"_s, { "81 30 21" }));
    EXPECT_STREQ("{FFFD}0{3000} ERROR", testDecode("gb18030"_s, { "81 30", "A1 A1" }));
    EXPECT_STREQ("{FFFD}: ERROR", testDecode("gb18030"_s, { "81 3A" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("gb18030"_s, { "FF" }));

    // Held bytes at a flush give one U+FFFD.
    EXPECT_STREQ("{FFFD} ERROR", testDecode("gb18030"_s, { "81" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("gb18030"_s, { "81 30" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("gb18030"_s, { "81 30 81" }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("gb18030"_s, { "81 30 81", "" }));
    EXPECT_STREQ("a{FFFD} ERROR", testDecode("GBK"_s, { "61 81 30" }));

    // The errors of a re-parse do not stop the decoder; the next error does, dropping a byte given back.
    EXPECT_STREQ("{FFFD}0{4E04}{FFFD}", testDecodeStoppingOnErrorWithFlush("gb18030"_s, "81 30 81 41 FF 61"));
    EXPECT_STREQ("a{FFFD}", testDecodeStoppingOnErrorWithFlush("gb18030"_s, "61 FF 62"));
    EXPECT_STREQ("{FFFD}", testDecodeStoppingOnErrorWithFlush("gb18030"_s, "81 3A 62"));
    EXPECT_STREQ("{FFFD}", testDecodeStoppingOnErrorWithFlush("gb18030"_s, "84 31 A5 30 61"));
}

TEST(TextCodec, GB18030Encode)
{
    EXPECT_EQ(decodeHexTestBytes("61 A2 E3 A1 A1 81 40"), testEncodeBytes("gb18030"_s, { 'a', 0x20AC, 0x3000, 0x4E02 }));
    EXPECT_EQ(decodeHexTestBytes("61 80 A1 A1 81 40"), testEncodeBytes("GBK"_s, { 'a', 0x20AC, 0x3000, 0x4E02 }));
    std::array<Latin1Character, 2> latin1 { 0x80, 0xA4 };
    EXPECT_EQ(decodeHexTestBytes("81 30 81 30 A1 E8"), PAL::TextEncoding { "gb18030"_s }.encode(std::span<const Latin1Character> { latin1 }, PAL::UnencodableHandling::Entities, PAL::NFCNormalize::No));

    // The asymmetric code points take their two bytes from the low 16 bits of the code point.
    for (auto name : { "gb18030"_s, "GBK"_s }) {
        EXPECT_EQ(decodeHexTestBytes("A6 D9 FE 59"), testEncodeBytes(name, { 0xE78D, 0xE81E }));
        EXPECT_EQ(decodeHexTestBytes("A6 D9"), testEncodeBytes(name, { 0xD839, 0xDF8D }));
    }

    // Four-byte sequences, by the ranges, a lone surrogate among them.
    EXPECT_EQ(decodeHexTestBytes("81 30 81 30"), testEncodeBytes("gb18030"_s, { 0x80 }));
    EXPECT_EQ(decodeHexTestBytes("81 35 F4 37"), testEncodeBytes("gb18030"_s, { 0xE7C7 }));
    EXPECT_EQ(decodeHexTestBytes("83 36 C7 39"), testEncodeBytes("gb18030"_s, { 0xD800 }));
    EXPECT_EQ(decodeHexTestBytes("90 30 81 30"), testEncodeBytes("gb18030"_s, { 0xD800, 0xDC00 }));
    EXPECT_EQ(decodeHexTestBytes("94 36 DA 33"), testEncodeBytes("gb18030"_s, { 0xD839, 0xDDE5 }));
    EXPECT_EQ(decodeHexTestBytes("E3 32 9A 35"), testEncodeBytes("gb18030"_s, { 0xDBFF, 0xDFFF }));

    // U+E5E5 is unencodable, and GBK has no four-byte sequences.
    for (auto name : { "gb18030"_s, "GBK"_s }) {
        EXPECT_STREQ("a&#58853;b", testEncodeUnencodable(name, { 'a', 0xE5E5, 'b' }, PAL::UnencodableHandling::Entities).ascii().data());
        EXPECT_STREQ("%26%2358853%3B", testEncodeUnencodable(name, { 0xE5E5 }, PAL::UnencodableHandling::URLEncodedEntities).ascii().data());
    }
    EXPECT_STREQ("&#128;&#59335;&#55296;", testEncodeUnencodable("GBK"_s, { 0x80, 0xE7C7, 0xD800 }, PAL::UnencodableHandling::Entities).ascii().data());
    EXPECT_STREQ("&#124389;", testEncodeUnencodable("GBK"_s, { 0xD839, 0xDDE5 }, PAL::UnencodableHandling::Entities).ascii().data());
    EXPECT_STREQ("%26%231114111%3B", testEncodeUnencodable("GBK"_s, { 0xDBFF, 0xDFFF }, PAL::UnencodableHandling::URLEncodedEntities).ascii().data());
}

// The replacement codec decodes to one U+FFFD on its first call, then to the empty string, which is
// not null; each call reports an error.
TEST(TextCodec, ReplacementDecodeOverSeveralCalls)
{
    auto codec = TestCodec(PAL::TextEncoding { "replacement"_s });
    Vector<uint8_t> bytes { 'a', 'b', 'c' };
    for (unsigned call = 0; call < 4; ++call) {
        bool sawError = false;
        String decoded = codec->decode(bytes.span(), call == 3, false, sawError);
        EXPECT_TRUE(sawError) << call;
        EXPECT_FALSE(decoded.isNull()) << call;
        if (!call) {
            EXPECT_FALSE(decoded.is8Bit());
            EXPECT_EQ(1u, decoded.length());
            EXPECT_EQ(0xFFFDu, decoded[0]);
        } else
            EXPECT_TRUE(decoded.isEmpty()) << call;
    }
}

// windows-1252 gives each of 0x80-0x9F a character of its own, five of them the C1 control with the byte's value.
TEST(TextCodec, Windows1252C1Range)
{
    static constexpr std::array<char16_t, 32> characters {
        0x20AC, 0x0081, 0x201A, 0x0192, 0x201E, 0x2026, 0x2020, 0x2021, 0x02C6, 0x2030, 0x0160, 0x2039, 0x0152, 0x008D, 0x017D, 0x008F,
        0x0090, 0x2018, 0x2019, 0x201C, 0x201D, 0x2022, 0x2013, 0x2014, 0x02DC, 0x2122, 0x0161, 0x203A, 0x0153, 0x009D, 0x017E, 0x0178
    };
    for (size_t i = 0; i < characters.size(); ++i) {
        uint8_t byte = 0x80 + i;
        String decoded = testDecodeWhole("windows-1252"_s, std::span<const uint8_t> { &byte, 1 });
        ASSERT_EQ(1u, decoded.length()) << i;
        EXPECT_EQ(characters[i], decoded[0]) << i;
        Vector<uint8_t> encoded = PAL::TextEncoding { "windows-1252"_s }.encode(decoded, PAL::UnencodableHandling::Entities, PAL::NFCNormalize::No);
        ASSERT_EQ(1u, encoded.size()) << i;
        EXPECT_EQ(byte, encoded[0]) << i;
    }
}

// x-user-defined decodes 0x80-0xFF to U+F780-U+F7FF and encodes only those and ASCII.
TEST(TextCodec, UserDefinedDecodeAndEncode)
{
    Vector<uint8_t> bytes;
    for (unsigned byte = 0; byte < 256; ++byte)
        bytes.append(byte);
    String decoded = testDecodeWhole("x-user-defined"_s, bytes.span());
    ASSERT_EQ(256u, decoded.length());
    for (unsigned byte = 0; byte < 256; ++byte)
        EXPECT_EQ(byte < 0x80 ? byte : 0xF700 + byte, decoded[byte]) << byte;

    EXPECT_EQ(bytes, PAL::TextEncoding { "x-user-defined"_s }.encode(decoded, PAL::UnencodableHandling::Entities, PAL::NFCNormalize::No));
    EXPECT_EQ((Vector<uint8_t> { 'a', '&', '#', '1', '2', '8', ';' }), testEncodeBytes("x-user-defined"_s, { 'a', 0x80 }));
}

// The single-byte encodings encode the character of each byte they decode to as that byte or, where several bytes have it, an earlier one.
TEST(TextCodec, SingleByteDecodeAndEncodeBack)
{
    for (auto name : { "ISO-8859-3"_s, "ISO-8859-6"_s, "ISO-8859-7"_s, "ISO-8859-8"_s, "windows-874"_s, "windows-1253"_s, "windows-1255"_s, "windows-1257"_s, "IBM866"_s, "KOI8-U"_s }) {
        for (unsigned byte = 0x80; byte < 0x100; ++byte) {
            auto codec = TestCodec(PAL::TextEncoding { name });
            uint8_t value = byte;
            bool sawError = false;
            String decoded = codec->decode(std::span<const uint8_t> { &value, 1 }, true, false, sawError);
            if (sawError)
                continue;
            ASSERT_EQ(1u, decoded.length()) << name.characters() << " " << byte;
            Vector<uint8_t> encoded = PAL::TextEncoding { name }.encode(decoded, PAL::UnencodableHandling::Entities, PAL::NFCNormalize::No);
            ASSERT_EQ(1u, encoded.size()) << name.characters() << " " << byte;
            String again = testDecodeWhole(name, encoded.span());
            EXPECT_TRUE(again == decoded) << name.characters() << " " << byte;
        }
    }
}

TEST(TextCodec, UTF16Encode)
{
    static constexpr std::array<Latin1Character, 2> latin1 { 'a', 0xE9 };
    EXPECT_EQ((Vector<uint8_t> { 'a', 0, 0xE9, 0 }), PAL::TextEncoding { "UTF-16LE"_s }.encode(StringView { std::span<const Latin1Character> { latin1 } }, PAL::UnencodableHandling::Entities, PAL::NFCNormalize::No));
    EXPECT_EQ((Vector<uint8_t> { 0, 'a', 0, 0xE9 }), PAL::TextEncoding { "UTF-16BE"_s }.encode(StringView { std::span<const Latin1Character> { latin1 } }, PAL::UnencodableHandling::Entities, PAL::NFCNormalize::No));
    EXPECT_EQ((Vector<uint8_t> { 0xAC, 0x20, 0x00, 0xD8 }), testEncodeBytes("UTF-16LE"_s, { 0x20AC, 0xD800 }));
    EXPECT_EQ((Vector<uint8_t> { 0x20, 0xAC, 0xD8, 0x00 }), testEncodeBytes("UTF-16BE"_s, { 0x20AC, 0xD800 }));
}

TEST(TextCodec, EUCKRDecodeAndEncode)
{
    EXPECT_STREQ("{AC00}a", testDecode("EUC-KR"_s, { "b0a1 61" }));
    EXPECT_EQ((Vector<uint8_t> { 0xB0, 0xA1, 'a' }), testEncodeBytes("EUC-KR"_s, { 0xAC00, 'a' }));
    EXPECT_STREQ("{FFFD} ERROR", testDecode("EUC-KR"_s, { "ff" }));
}

// An ASCII run of 15, 16 or 17 units, then a character the encoding has, in 8-bit and 16-bit strings, at an even and an odd offset from the start of
// the buffer, encodes and decodes back to itself.
TEST(TextCodec, EncodeASCIIRunThenNonASCII)
{
    struct Encoding {
        ASCIILiteral name;
        char16_t wideCharacter;
    };
    static constexpr std::array encodings { Encoding { "windows-1253"_s, 0x03B1 }, Encoding { "EUC-JP"_s, 0x3042 }, Encoding { "Shift_JIS"_s, 0x3042 }, Encoding { "ISO-2022-JP"_s, 0x3042 }, Encoding { "EUC-KR"_s, 0xAC00 }, Encoding { "Big5"_s, 0x4E00 }, Encoding { "GBK"_s, 0x4E00 }, Encoding { "gb18030"_s, 0x4E00 } };
    for (auto [name, wideCharacter] : encodings) {
        for (size_t run : { 15u, 16u, 17u }) {
            for (bool wide : { false, true }) {
                // The first unit is skipped by the substring, so the encoder reads at an offset it cannot align.
                Vector<char16_t> units;
                units.append('z');
                for (size_t i = 0; i < run; ++i)
                    units.append(static_cast<char16_t>('a' + i % 26));
                units.append(wide ? wideCharacter : static_cast<char16_t>(0xA7));
                if (!wide) {
                    Vector<Latin1Character> latin1;
                    for (auto unit : units)
                        latin1.append(static_cast<Latin1Character>(unit));
                    StringView whole { latin1.span() };
                    ASSERT_TRUE(whole.is8Bit());
                    for (auto view : { whole, whole.substring(1) }) {
                        Vector<uint8_t> encoded = PAL::TextEncoding { name }.encode(view, PAL::UnencodableHandling::Entities, PAL::NFCNormalize::No);
                        EXPECT_TRUE(testDecodeWhole(name, encoded.span()) == view.toString()) << name.characters() << " " << run << " 8-bit";
                    }
                } else {
                    StringView whole { units.span() };
                    ASSERT_FALSE(whole.is8Bit());
                    for (auto view : { whole, whole.substring(1) }) {
                        Vector<uint8_t> encoded = PAL::TextEncoding { name }.encode(view, PAL::UnencodableHandling::Entities, PAL::NFCNormalize::No);
                        EXPECT_TRUE(testDecodeWhole(name, encoded.span()) == view.toString()) << name.characters() << " " << run << " 16-bit";
                    }
                }
            }
        }
    }
}

// Bytes that decode to themselves, 32 and more of them, read from an odd address.
TEST(TextCodec, Windows1252DecodeFromOddOffset)
{
    Vector<uint8_t> bytes { '!' };
    for (size_t i = 0; i < 70; ++i)
        bytes.append(static_cast<uint8_t>(i % 5 ? 'a' + i % 26 : 0xA0 + i));
    bytes.append(0x80);
    for (size_t i = 0; i < 40; ++i)
        bytes.append('q');
    String decoded = testDecodeWhole("windows-1252"_s, bytes.span().subspan(1));
    ASSERT_EQ(bytes.size() - 1, decoded.length());
    for (size_t i = 1; i < bytes.size(); ++i)
        EXPECT_EQ(bytes[i] == 0x80 ? 0x20AC : bytes[i], decoded[i - 1]) << i;
}

static void appendUTF8Character(Vector<uint8_t>& bytes, Vector<char16_t>& units, char32_t character)
{
    if (character < 0x80)
        bytes.append(static_cast<uint8_t>(character));
    else if (character < 0x800) {
        bytes.append(static_cast<uint8_t>(0xC0 | (character >> 6)));
        bytes.append(static_cast<uint8_t>(0x80 | (character & 0x3F)));
    } else if (character < 0x10000) {
        bytes.append(static_cast<uint8_t>(0xE0 | (character >> 12)));
        bytes.append(static_cast<uint8_t>(0x80 | ((character >> 6) & 0x3F)));
        bytes.append(static_cast<uint8_t>(0x80 | (character & 0x3F)));
    } else {
        bytes.append(static_cast<uint8_t>(0xF0 | (character >> 18)));
        bytes.append(static_cast<uint8_t>(0x80 | ((character >> 12) & 0x3F)));
        bytes.append(static_cast<uint8_t>(0x80 | ((character >> 6) & 0x3F)));
        bytes.append(static_cast<uint8_t>(0x80 | (character & 0x3F)));
    }
    if (character >= 0x10000) {
        units.append(static_cast<char16_t>((character >> 10) + 0xD7C0));
        units.append(static_cast<char16_t>((character & 0x3FF) | 0xDC00));
    } else
        units.append(static_cast<char16_t>(character));
}

// The decoder gives each run the room of the bytes it has not read, and the string has one unit for each byte.
// ASCII, then a character of each length, then each kind of run, in one chunk: every run must fit that room to the
// last byte. The input is also split inside the first multi-byte character, so that held bytes meet a run.
TEST(TextCodec, UTF8RunsAtTheCapacityEdge)
{
    enum class Run { TwoByte, ThreeByte, FourByte, Mixed, Replacement };
    for (Run run : { Run::TwoByte, Run::ThreeByte, Run::FourByte, Run::Mixed, Run::Replacement }) {
        for (char32_t first : { 0xE9u, 0x2603u, 0x1F4A9u }) {
            for (size_t asciiCount : { 0u, 1u, 2u, 7u, 15u, 16u, 17u, 40u }) {
                Vector<uint8_t> bytes;
                Vector<char16_t> expected;
                for (size_t i = 0; i < asciiCount; ++i)
                    appendUTF8Character(bytes, expected, static_cast<char32_t>('a' + i % 26));
                appendUTF8Character(bytes, expected, first);
                size_t firstEnd = bytes.size();
                bool expectError = run == Run::Replacement;
                for (size_t i = 0; i < 40; ++i) {
                    switch (run) {
                    case Run::TwoByte:
                        appendUTF8Character(bytes, expected, 0x416);
                        break;
                    case Run::ThreeByte:
                        appendUTF8Character(bytes, expected, 0x2603);
                        break;
                    case Run::FourByte:
                        appendUTF8Character(bytes, expected, 0x1F4A9);
                        break;
                    case Run::Mixed:
                        appendUTF8Character(bytes, expected, std::array<char32_t, 4> { 'x', 0x416, 0x2603, 0x1F4A9 }[i % 4]);
                        break;
                    case Run::Replacement:
                        bytes.append(0x80);
                        expected.append(0xFFFD);
                        break;
                    }
                }
                auto codec = TestCodec(PAL::TextEncoding { "UTF-8"_s });
                bool sawError = false;
                String decoded = codec->decode(bytes.span(), true, false, sawError);
                EXPECT_EQ(expectError, sawError) << static_cast<int>(run) << " " << static_cast<uint32_t>(first) << " " << asciiCount;
                EXPECT_TRUE(StringView { decoded } == StringView { expected.span() }) << static_cast<int>(run) << " " << static_cast<uint32_t>(first) << " " << asciiCount;
                for (size_t split = asciiCount + 1; split < firstEnd; ++split) {
                    auto splitCodec = TestCodec(PAL::TextEncoding { "UTF-8"_s });
                    bool sawSplitError = false;
                    StringBuilder builder;
                    builder.append(splitCodec->decode(bytes.span().first(split), false, false, sawSplitError));
                    builder.append(splitCodec->decode(bytes.span().subspan(split), true, false, sawSplitError));
                    EXPECT_EQ(expectError, sawSplitError) << static_cast<int>(run) << " " << static_cast<uint32_t>(first) << " " << asciiCount << " split " << split;
                    String splitDecoded = builder.toString();
                    EXPECT_TRUE(StringView { splitDecoded } == StringView { expected.span() }) << static_cast<int>(run) << " " << static_cast<uint32_t>(first) << " " << asciiCount << " split " << split;
                }
            }
        }
    }
}

// The ICU encodings of the registry, which ICU decodes and encodes.
static constexpr ASCIILiteral icuEncodingNames[] = { "ISO-8859-2"_s, "ISO-8859-4"_s, "ISO-8859-5"_s, "ISO-8859-10"_s, "ISO-8859-13"_s, "ISO-8859-14"_s, "ISO-8859-15"_s, "ISO-8859-16"_s, "KOI8-R"_s, "macintosh"_s, "windows-1250"_s, "windows-1251"_s, "windows-1254"_s, "windows-1256"_s, "windows-1258"_s, "x-mac-cyrillic"_s, "x-mac-greek"_s, "x-mac-centraleurroman"_s, "x-mac-turkish"_s, "EUC-TW"_s };

// The registry's ICU converter name of each ICU encoding is the name of the converter ICU opens for it. For the names with
// an IANA alias in ICU (ucnv_getCanonicalName) the expectation is that alias; the others (the x-mac-* encodings and EUC-TW)
// have none, so the expectation is the name of the converter ucnv_open opens, which only those names pin.
TEST(TextCodec, ICUConverterNamesAreTheConvertersOwn)
{
    for (auto name : icuEncodingNames) {
        UErrorCode error = U_ZERO_ERROR;
        std::string expected;
        if (auto* canonical = ucnv_getCanonicalName(name.characters(), "IANA", &error))
            expected = canonical;
        else {
            error = U_ZERO_ERROR;
            auto converter = std::unique_ptr<UConverter, decltype(&ucnv_close)> { ucnv_open(name.characters(), &error), ucnv_close };
            ASSERT_TRUE(U_SUCCESS(error) && converter) << name.characters();
            expected = ucnv_getName(converter.get(), &error);
        }
        auto resolved = PAL::TextEncoding { name }.lookup().icuConverterName;
        ASSERT_FALSE(resolved.isNull()) << name.characters();
        EXPECT_STREQ(expected.c_str(), resolved.characters()) << name.characters();
    }
    // A name that is no encoding of the registry has no ICU converter name.
    EXPECT_TRUE(PAL::TextEncoding { "no-such-encoding"_s }.lookup().icuConverterName.isNull());
}

// ICU encodes a backslash as itself in every ICU encoding of the registry: none has the currency-symbol flag.
TEST(TextCodec, ICUEncodeBackslash)
{
    for (auto name : icuEncodingNames) {
        PAL::TextEncoding encoding { name };
        EXPECT_FALSE(encoding.lookup().backslashAsCurrencySymbol) << name.characters();
        auto bytes = encoding.encode("a\\b"_s, PAL::UnencodableHandling::Entities);
        EXPECT_EQ((Vector<uint8_t> { 'a', 0x5C, 'b' }), bytes) << name.characters();
    }
}

// The rules for inputs too long to decode, read without allocating the input.
TEST(TextCodec, DecodeCapacityOfVeryLongInputs)
{
    PAL::TextCodecDecoderState state { };
    PAL::TextCodecID utf8 = PAL::textCodecID(PAL::TextEncoding { "UTF-8"_s });
    PAL::TextCodecID latin1 = PAL::textCodecID(PAL::TextEncoding { "windows-1252"_s });

    // Neither codec reserves capacity.
    EXPECT_EQ(0u, PAL::textCodecDecodeCapacityForTesting(utf8, state, 1u << 30, true).reservedCapacity);
    EXPECT_EQ(0u, PAL::textCodecDecodeCapacityForTesting(latin1, state, 1u << 30, true).reservedCapacity);

    // Above what an inline string holds, up to UInt32.max bytes, UTF-8 still decodes.
    auto large = PAL::textCodecDecodeCapacityForTesting(utf8, state, static_cast<size_t>(1) << 31, true);
    EXPECT_EQ(PAL::TextCodecDecodeEarlyError::None, large.earlyError);
    EXPECT_EQ(static_cast<size_t>(1) << 31, large.capacity);
    auto largest = PAL::textCodecDecodeCapacityForTesting(utf8, state, std::numeric_limits<uint32_t>::max(), true);
    EXPECT_EQ(PAL::TextCodecDecodeEarlyError::None, largest.earlyError);

    // Past UInt32.max bytes it is a null string with an error, a held byte counting.
    auto tooLarge = PAL::textCodecDecodeCapacityForTesting(utf8, state, static_cast<size_t>(std::numeric_limits<uint32_t>::max()) + 1, true);
    EXPECT_EQ(PAL::TextCodecDecodeEarlyError::NullString, tooLarge.earlyError);
    state.utf8HeldByteCount = 1;
    EXPECT_EQ(PAL::TextCodecDecodeEarlyError::NullString, PAL::textCodecDecodeCapacityForTesting(utf8, state, std::numeric_limits<uint32_t>::max(), true).earlyError);
}

// An encoding built from a name the registry does not know is invalid, and is neither EUC-KR nor visual order.
TEST(TextCodec, InvalidEncodingHasNoNameAndNoVisualOrdering)
{
    PAL::TextEncoding bogus { "bogus"_s };
    EXPECT_FALSE(bogus.isValid());
    EXPECT_TRUE(bogus.domName().isNull());
    EXPECT_FALSE(bogus.usesVisualOrdering());
}

// Every name the registry holds and what it resolves to: the base names, then the extended ones (`icu` is the group of
// ICU's table, decoded as UTF-8 when ICU has no converter for its name).
struct RegistryName {
    ASCIILiteral name;
    ASCIILiteral canonical;
    bool extended;
    bool icu;
};
static constexpr RegistryName registryNames[] = {
    { "windows-1252"_s, "windows-1252"_s, false, false },
    { "ansi_x3.4-1968"_s, "windows-1252"_s, false, false },
    { "ascii"_s, "windows-1252"_s, false, false },
    { "cp1252"_s, "windows-1252"_s, false, false },
    { "cp819"_s, "windows-1252"_s, false, false },
    { "csisolatin1"_s, "windows-1252"_s, false, false },
    { "ibm819"_s, "windows-1252"_s, false, false },
    { "iso-8859-1"_s, "windows-1252"_s, false, false },
    { "iso-ir-100"_s, "windows-1252"_s, false, false },
    { "iso8859-1"_s, "windows-1252"_s, false, false },
    { "iso88591"_s, "windows-1252"_s, false, false },
    { "iso_8859-1"_s, "windows-1252"_s, false, false },
    { "iso_8859-1:1987"_s, "windows-1252"_s, false, false },
    { "l1"_s, "windows-1252"_s, false, false },
    { "latin1"_s, "windows-1252"_s, false, false },
    { "us-ascii"_s, "windows-1252"_s, false, false },
    { "x-cp1252"_s, "windows-1252"_s, false, false },
    { "UTF-8"_s, "UTF-8"_s, false, false },
    { "utf8"_s, "UTF-8"_s, false, false },
    { "unicode-1-1-utf-8"_s, "UTF-8"_s, false, false },
    { "unicode11utf8"_s, "UTF-8"_s, false, false },
    { "unicode20utf8"_s, "UTF-8"_s, false, false },
    { "x-unicode20utf8"_s, "UTF-8"_s, false, false },
    { "UTF-16LE"_s, "UTF-16LE"_s, false, false },
    { "UTF-16BE"_s, "UTF-16BE"_s, false, false },
    { "ISO-10646-UCS-2"_s, "UTF-16LE"_s, false, false },
    { "UCS-2"_s, "UTF-16LE"_s, false, false },
    { "UTF-16"_s, "UTF-16LE"_s, false, false },
    { "Unicode"_s, "UTF-16LE"_s, false, false },
    { "csUnicode"_s, "UTF-16LE"_s, false, false },
    { "unicodeFEFF"_s, "UTF-16LE"_s, false, false },
    { "unicodeFFFE"_s, "UTF-16BE"_s, false, false },
    { "x-user-defined"_s, "x-user-defined"_s, false, false },
    { "replacement"_s, "replacement"_s, true, false },
    { "csiso2022kr"_s, "replacement"_s, true, false },
    { "hz-gb-2312"_s, "replacement"_s, true, false },
    { "iso-2022-cn"_s, "replacement"_s, true, false },
    { "iso-2022-cn-ext"_s, "replacement"_s, true, false },
    { "iso-2022-kr"_s, "replacement"_s, true, false },
    { "ISO-8859-2"_s, "ISO-8859-2"_s, true, true },
    { "csisolatin2"_s, "ISO-8859-2"_s, true, true },
    { "iso-ir-101"_s, "ISO-8859-2"_s, true, true },
    { "iso8859-2"_s, "ISO-8859-2"_s, true, true },
    { "iso88592"_s, "ISO-8859-2"_s, true, true },
    { "iso_8859-2"_s, "ISO-8859-2"_s, true, true },
    { "iso_8859-2:1987"_s, "ISO-8859-2"_s, true, true },
    { "l2"_s, "ISO-8859-2"_s, true, true },
    { "latin2"_s, "ISO-8859-2"_s, true, true },
    { "ISO-8859-4"_s, "ISO-8859-4"_s, true, true },
    { "csisolatin4"_s, "ISO-8859-4"_s, true, true },
    { "iso-ir-110"_s, "ISO-8859-4"_s, true, true },
    { "iso8859-4"_s, "ISO-8859-4"_s, true, true },
    { "iso88594"_s, "ISO-8859-4"_s, true, true },
    { "iso_8859-4"_s, "ISO-8859-4"_s, true, true },
    { "iso_8859-4:1988"_s, "ISO-8859-4"_s, true, true },
    { "l4"_s, "ISO-8859-4"_s, true, true },
    { "latin4"_s, "ISO-8859-4"_s, true, true },
    { "ISO-8859-5"_s, "ISO-8859-5"_s, true, true },
    { "csisolatincyrillic"_s, "ISO-8859-5"_s, true, true },
    { "cyrillic"_s, "ISO-8859-5"_s, true, true },
    { "iso-ir-144"_s, "ISO-8859-5"_s, true, true },
    { "iso8859-5"_s, "ISO-8859-5"_s, true, true },
    { "iso88595"_s, "ISO-8859-5"_s, true, true },
    { "iso_8859-5"_s, "ISO-8859-5"_s, true, true },
    { "iso_8859-5:1988"_s, "ISO-8859-5"_s, true, true },
    { "ISO-8859-10"_s, "ISO-8859-10"_s, true, true },
    { "csisolatin6"_s, "ISO-8859-10"_s, true, true },
    { "iso-ir-157"_s, "ISO-8859-10"_s, true, true },
    { "iso8859-10"_s, "ISO-8859-10"_s, true, true },
    { "iso885910"_s, "ISO-8859-10"_s, true, true },
    { "l6"_s, "ISO-8859-10"_s, true, true },
    { "latin6"_s, "ISO-8859-10"_s, true, true },
    { "iso8859101992"_s, "ISO-8859-10"_s, true, true },
    { "isoir157"_s, "ISO-8859-10"_s, true, true },
    { "ISO-8859-13"_s, "ISO-8859-13"_s, true, true },
    { "iso8859-13"_s, "ISO-8859-13"_s, true, true },
    { "iso885913"_s, "ISO-8859-13"_s, true, true },
    { "ISO-8859-14"_s, "ISO-8859-14"_s, true, true },
    { "iso8859-14"_s, "ISO-8859-14"_s, true, true },
    { "iso885914"_s, "ISO-8859-14"_s, true, true },
    { "isoceltic"_s, "ISO-8859-14"_s, true, true },
    { "iso8859141998"_s, "ISO-8859-14"_s, true, true },
    { "isoir199"_s, "ISO-8859-14"_s, true, true },
    { "latin8"_s, "ISO-8859-14"_s, true, true },
    { "l8"_s, "ISO-8859-14"_s, true, true },
    { "ISO-8859-15"_s, "ISO-8859-15"_s, true, true },
    { "csisolatin9"_s, "ISO-8859-15"_s, true, true },
    { "iso8859-15"_s, "ISO-8859-15"_s, true, true },
    { "iso885915"_s, "ISO-8859-15"_s, true, true },
    { "iso_8859-15"_s, "ISO-8859-15"_s, true, true },
    { "l9"_s, "ISO-8859-15"_s, true, true },
    { "ISO-8859-16"_s, "ISO-8859-16"_s, true, true },
    { "isoir226"_s, "ISO-8859-16"_s, true, true },
    { "iso8859162001"_s, "ISO-8859-16"_s, true, true },
    { "l10"_s, "ISO-8859-16"_s, true, true },
    { "latin10"_s, "ISO-8859-16"_s, true, true },
    { "KOI8-R"_s, "KOI8-R"_s, true, true },
    { "cskoi8r"_s, "KOI8-R"_s, true, true },
    { "koi"_s, "KOI8-R"_s, true, true },
    { "koi8"_s, "KOI8-R"_s, true, true },
    { "koi8_r"_s, "KOI8-R"_s, true, true },
    { "macintosh"_s, "macintosh"_s, true, true },
    { "csmacintosh"_s, "macintosh"_s, true, true },
    { "mac"_s, "macintosh"_s, true, true },
    { "x-mac-roman"_s, "macintosh"_s, true, true },
    { "macroman"_s, "macintosh"_s, true, true },
    { "x-macroman"_s, "macintosh"_s, true, true },
    { "windows-1250"_s, "windows-1250"_s, true, true },
    { "cp1250"_s, "windows-1250"_s, true, true },
    { "x-cp1250"_s, "windows-1250"_s, true, true },
    { "winlatin2"_s, "windows-1250"_s, true, true },
    { "windows-1251"_s, "windows-1251"_s, true, true },
    { "cp1251"_s, "windows-1251"_s, true, true },
    { "wincyrillic"_s, "windows-1251"_s, true, true },
    { "x-cp1251"_s, "windows-1251"_s, true, true },
    { "windows-1254"_s, "windows-1254"_s, true, true },
    { "winturkish"_s, "windows-1254"_s, true, true },
    { "cp1254"_s, "windows-1254"_s, true, true },
    { "csisolatin5"_s, "windows-1254"_s, true, true },
    { "iso-8859-9"_s, "windows-1254"_s, true, true },
    { "iso-ir-148"_s, "windows-1254"_s, true, true },
    { "iso8859-9"_s, "windows-1254"_s, true, true },
    { "iso88599"_s, "windows-1254"_s, true, true },
    { "iso_8859-9"_s, "windows-1254"_s, true, true },
    { "iso_8859-9:1989"_s, "windows-1254"_s, true, true },
    { "l5"_s, "windows-1254"_s, true, true },
    { "latin5"_s, "windows-1254"_s, true, true },
    { "x-cp1254"_s, "windows-1254"_s, true, true },
    { "windows-1256"_s, "windows-1256"_s, true, true },
    { "winarabic"_s, "windows-1256"_s, true, true },
    { "cp1256"_s, "windows-1256"_s, true, true },
    { "x-cp1256"_s, "windows-1256"_s, true, true },
    { "windows-1258"_s, "windows-1258"_s, true, true },
    { "winvietnamese"_s, "windows-1258"_s, true, true },
    { "cp1258"_s, "windows-1258"_s, true, true },
    { "x-cp1258"_s, "windows-1258"_s, true, true },
    { "x-mac-cyrillic"_s, "x-mac-cyrillic"_s, true, true },
    { "maccyrillic"_s, "x-mac-cyrillic"_s, true, true },
    { "x-mac-ukrainian"_s, "x-mac-cyrillic"_s, true, true },
    { "windows-10007"_s, "x-mac-cyrillic"_s, true, true },
    { "mac-cyrillic"_s, "x-mac-cyrillic"_s, true, true },
    { "maccy"_s, "x-mac-cyrillic"_s, true, true },
    { "x-MacCyrillic"_s, "x-mac-cyrillic"_s, true, true },
    { "x-MacUkraine"_s, "x-mac-cyrillic"_s, true, true },
    { "x-mac-greek"_s, "x-mac-greek"_s, true, true },
    { "windows-10006"_s, "x-mac-greek"_s, true, true },
    { "macgr"_s, "x-mac-greek"_s, true, true },
    { "x-MacGreek"_s, "x-mac-greek"_s, true, true },
    { "x-mac-centraleurroman"_s, "x-mac-centraleurroman"_s, true, true },
    { "windows-10029"_s, "x-mac-centraleurroman"_s, true, true },
    { "x-mac-ce"_s, "x-mac-centraleurroman"_s, true, true },
    { "macce"_s, "x-mac-centraleurroman"_s, true, true },
    { "maccentraleurope"_s, "x-mac-centraleurroman"_s, true, true },
    { "x-MacCentralEurope"_s, "x-mac-centraleurroman"_s, true, true },
    { "x-mac-turkish"_s, "x-mac-turkish"_s, true, true },
    { "windows-10081"_s, "x-mac-turkish"_s, true, true },
    { "mactr"_s, "x-mac-turkish"_s, true, true },
    { "x-MacTurkish"_s, "x-mac-turkish"_s, true, true },
    { "EUC-TW"_s, "EUC-TW"_s, true, true },
    { "Big5"_s, "Big5"_s, true, false },
    { "big5-hkscs"_s, "Big5"_s, true, false },
    { "cn-big5"_s, "Big5"_s, true, false },
    { "csbig5"_s, "Big5"_s, true, false },
    { "x-x-big5"_s, "Big5"_s, true, false },
    { "EUC-JP"_s, "EUC-JP"_s, true, false },
    { "cseucpkdfmtjapanese"_s, "EUC-JP"_s, true, false },
    { "x-euc-jp"_s, "EUC-JP"_s, true, false },
    { "Shift_JIS"_s, "Shift_JIS"_s, true, false },
    { "csshiftjis"_s, "Shift_JIS"_s, true, false },
    { "ms932"_s, "Shift_JIS"_s, true, false },
    { "ms_kanji"_s, "Shift_JIS"_s, true, false },
    { "shift-jis"_s, "Shift_JIS"_s, true, false },
    { "sjis"_s, "Shift_JIS"_s, true, false },
    { "windows-31j"_s, "Shift_JIS"_s, true, false },
    { "x-sjis"_s, "Shift_JIS"_s, true, false },
    { "EUC-KR"_s, "EUC-KR"_s, true, false },
    { "cseuckr"_s, "EUC-KR"_s, true, false },
    { "csksc56011987"_s, "EUC-KR"_s, true, false },
    { "iso-ir-149"_s, "EUC-KR"_s, true, false },
    { "korean"_s, "EUC-KR"_s, true, false },
    { "ks_c_5601-1987"_s, "EUC-KR"_s, true, false },
    { "ks_c_5601-1989"_s, "EUC-KR"_s, true, false },
    { "ksc5601"_s, "EUC-KR"_s, true, false },
    { "ksc_5601"_s, "EUC-KR"_s, true, false },
    { "windows-949"_s, "EUC-KR"_s, true, false },
    { "x-windows-949"_s, "EUC-KR"_s, true, false },
    { "x-uhc"_s, "EUC-KR"_s, true, false },
    { "ISO-2022-JP"_s, "ISO-2022-JP"_s, true, false },
    { "csiso2022jp"_s, "ISO-2022-JP"_s, true, false },
    { "GBK"_s, "GBK"_s, true, false },
    { "chinese"_s, "GBK"_s, true, false },
    { "csgb2312"_s, "GBK"_s, true, false },
    { "csiso58gb231280"_s, "GBK"_s, true, false },
    { "gb2312"_s, "GBK"_s, true, false },
    { "gb_2312"_s, "GBK"_s, true, false },
    { "gb_2312-80"_s, "GBK"_s, true, false },
    { "iso-ir-58"_s, "GBK"_s, true, false },
    { "x-gbk"_s, "GBK"_s, true, false },
    { "cn-gb"_s, "GBK"_s, true, false },
    { "csgb231280"_s, "GBK"_s, true, false },
    { "x-euc-cn"_s, "GBK"_s, true, false },
    { "euc-cn"_s, "GBK"_s, true, false },
    { "cp936"_s, "GBK"_s, true, false },
    { "ms936"_s, "GBK"_s, true, false },
    { "gb2312-1980"_s, "GBK"_s, true, false },
    { "windows-936"_s, "GBK"_s, true, false },
    { "windows-936-2000"_s, "GBK"_s, true, false },
    { "gb18030"_s, "gb18030"_s, true, false },
    { "ibm-1392"_s, "gb18030"_s, true, false },
    { "windows-54936"_s, "gb18030"_s, true, false },
    { "ISO-8859-3"_s, "ISO-8859-3"_s, true, false },
    { "csisolatin3"_s, "ISO-8859-3"_s, true, false },
    { "iso-ir-109"_s, "ISO-8859-3"_s, true, false },
    { "iso8859-3"_s, "ISO-8859-3"_s, true, false },
    { "iso88593"_s, "ISO-8859-3"_s, true, false },
    { "iso_8859-3"_s, "ISO-8859-3"_s, true, false },
    { "iso_8859-3:1988"_s, "ISO-8859-3"_s, true, false },
    { "l3"_s, "ISO-8859-3"_s, true, false },
    { "latin3"_s, "ISO-8859-3"_s, true, false },
    { "ISO-8859-6"_s, "ISO-8859-6"_s, true, false },
    { "arabic"_s, "ISO-8859-6"_s, true, false },
    { "asmo-708"_s, "ISO-8859-6"_s, true, false },
    { "csiso88596e"_s, "ISO-8859-6"_s, true, false },
    { "csiso88596i"_s, "ISO-8859-6"_s, true, false },
    { "csisolatinarabic"_s, "ISO-8859-6"_s, true, false },
    { "ecma-114"_s, "ISO-8859-6"_s, true, false },
    { "iso-8859-6-e"_s, "ISO-8859-6"_s, true, false },
    { "iso-8859-6-i"_s, "ISO-8859-6"_s, true, false },
    { "iso-ir-127"_s, "ISO-8859-6"_s, true, false },
    { "iso8859-6"_s, "ISO-8859-6"_s, true, false },
    { "iso88596"_s, "ISO-8859-6"_s, true, false },
    { "iso_8859-6"_s, "ISO-8859-6"_s, true, false },
    { "iso_8859-6:1987"_s, "ISO-8859-6"_s, true, false },
    { "ISO-8859-7"_s, "ISO-8859-7"_s, true, false },
    { "csisolatingreek"_s, "ISO-8859-7"_s, true, false },
    { "ecma-118"_s, "ISO-8859-7"_s, true, false },
    { "elot_928"_s, "ISO-8859-7"_s, true, false },
    { "greek"_s, "ISO-8859-7"_s, true, false },
    { "greek8"_s, "ISO-8859-7"_s, true, false },
    { "iso-ir-126"_s, "ISO-8859-7"_s, true, false },
    { "iso8859-7"_s, "ISO-8859-7"_s, true, false },
    { "iso88597"_s, "ISO-8859-7"_s, true, false },
    { "iso_8859-7"_s, "ISO-8859-7"_s, true, false },
    { "iso_8859-7:1987"_s, "ISO-8859-7"_s, true, false },
    { "sun_eu_greek"_s, "ISO-8859-7"_s, true, false },
    { "ISO-8859-8"_s, "ISO-8859-8"_s, true, false },
    { "csiso88598e"_s, "ISO-8859-8"_s, true, false },
    { "csisolatinhebrew"_s, "ISO-8859-8"_s, true, false },
    { "hebrew"_s, "ISO-8859-8"_s, true, false },
    { "iso-8859-8-e"_s, "ISO-8859-8"_s, true, false },
    { "iso-ir-138"_s, "ISO-8859-8"_s, true, false },
    { "iso8859-8"_s, "ISO-8859-8"_s, true, false },
    { "iso88598"_s, "ISO-8859-8"_s, true, false },
    { "iso_8859-8"_s, "ISO-8859-8"_s, true, false },
    { "iso_8859-8:1988"_s, "ISO-8859-8"_s, true, false },
    { "visual"_s, "ISO-8859-8"_s, true, false },
    { "ISO-8859-8-I"_s, "ISO-8859-8-I"_s, true, false },
    { "csiso88598i"_s, "ISO-8859-8-I"_s, true, false },
    { "logical"_s, "ISO-8859-8-I"_s, true, false },
    { "windows-874"_s, "windows-874"_s, true, false },
    { "dos-874"_s, "windows-874"_s, true, false },
    { "iso-8859-11"_s, "windows-874"_s, true, false },
    { "iso8859-11"_s, "windows-874"_s, true, false },
    { "iso885911"_s, "windows-874"_s, true, false },
    { "tis-620"_s, "windows-874"_s, true, false },
    { "windows-1253"_s, "windows-1253"_s, true, false },
    { "cp1253"_s, "windows-1253"_s, true, false },
    { "x-cp1253"_s, "windows-1253"_s, true, false },
    { "windows-1255"_s, "windows-1255"_s, true, false },
    { "cp1255"_s, "windows-1255"_s, true, false },
    { "x-cp1255"_s, "windows-1255"_s, true, false },
    { "windows-1257"_s, "windows-1257"_s, true, false },
    { "cp1257"_s, "windows-1257"_s, true, false },
    { "x-cp1257"_s, "windows-1257"_s, true, false },
    { "KOI8-U"_s, "KOI8-U"_s, true, false },
    { "koi8-ru"_s, "KOI8-U"_s, true, false },
    { "IBM866"_s, "IBM866"_s, true, false },
    { "866"_s, "IBM866"_s, true, false },
    { "cp866"_s, "IBM866"_s, true, false },
    { "csibm866"_s, "IBM866"_s, true, false },
};

// The Japanese encodings (14 names), and those that show a backslash as a currency symbol (5 names).
static constexpr ASCIILiteral japaneseNames[] = { "EUC-JP"_s, "ISO-2022-JP"_s, "ISO-2022-JP-1"_s, "ISO-2022-JP-2"_s, "ISO-2022-JP-3"_s, "JIS_C6226-1978"_s, "JIS_X0201"_s, "JIS_X0208-1983"_s, "JIS_X0208-1990"_s, "JIS_X0212-1990"_s, "Shift_JIS"_s, "Shift_JIS_X0213-2000"_s, "cp932"_s, "x-mac-japanese"_s };
static constexpr ASCIILiteral backslashNames[] = { "x-mac-japanese"_s, "ISO-2022-JP"_s, "EUC-JP"_s, "Shift_JIS"_s, "Shift_JIS_X0213-2000"_s };

template<size_t size> static bool containsIgnoringASCIICase(const ASCIILiteral (&names)[size], ASCIILiteral name)
{
    for (auto candidate : names) {
        if (equalIgnoringASCIICase(candidate, name))
            return true;
    }
    return false;
}

static String lowercased(ASCIILiteral name) { return String(name).convertToASCIILowercase(); }
static String uppercased(ASCIILiteral name) { return String(name).convertToASCIIUppercase(); }

// Every name resolves to its canonical name without regard to case, through the 8-bit and the
// 16-bit lookups. No name is repeated, none has a comma or is "8859_1" or is over 63 bytes, and the flags and codecs are
// those of the group.
TEST(TextCodec, TextEncodingRegistryNames)
{
    HashSet<String> seen;
    for (auto& entry : registryNames) {
        EXPECT_TRUE(seen.add(lowercased(entry.name)).isNewEntry) << entry.name.characters() << " is repeated";
        EXPECT_LE(entry.name.length(), 63u);
        EXPECT_FALSE(String(entry.name).contains(','));
        EXPECT_NE(entry.name, "8859_1"_s);

        for (auto& spelling : { String(entry.name), lowercased(entry.name), uppercased(entry.name) }) {
            PAL::TextEncoding encoding { spelling };
            EXPECT_TRUE(encoding.isValid()) << spelling.ascii().data();
            EXPECT_EQ(encoding.name(), entry.canonical) << spelling.ascii().data();
            // The 16-bit lookup.
            Vector<char16_t> wide;
            for (auto character : StringView(spelling).codeUnits())
                wide.append(character);
            PAL::TextEncoding wideEncoding { StringView(wide.span()) };
            EXPECT_EQ(wideEncoding.name(), entry.canonical) << spelling.ascii().data();
        }

        PAL::TextEncoding encoding { entry.name };
        auto kind = PAL::textCodecID(encoding).kind;
        if (!entry.icu)
            EXPECT_NE(kind, PAL::TextCodecKind::ICU) << entry.name.characters();
        else if (entry.canonical == "EUC-TW"_s) {
            // ICU finds EUC-TW only by opening it, and some ICU builds have no such converter: UTF-8 decodes it then.
            EXPECT_TRUE(kind == PAL::TextCodecKind::ICU || kind == PAL::TextCodecKind::UTF8) << entry.name.characters();
        } else {
            // Every other name of ICU's group is in its IANA table.
            EXPECT_EQ(kind, PAL::TextCodecKind::ICU) << entry.name.characters();
        }

        // The flags are those of the canonical name.
        bool japanese = containsIgnoringASCIICase(japaneseNames, entry.canonical);
        bool backslash = containsIgnoringASCIICase(backslashNames, entry.canonical);
        EXPECT_EQ(encoding.isJapanese(), japanese) << entry.name.characters();
        EXPECT_EQ(encoding.backslashAsCurrencySymbol() == 0x00A5, backslash) << entry.name.characters();
    }
}

// What the registry does not resolve: a name with a NUL, an empty, non-ASCII or over-long name, a comma-separated list,
// "8859_1", and the three encodings the extended names never keep.
TEST(TextCodec, TextEncodingRegistryUnresolvedNames)
{
    // A NUL inside a name is a character no name has, even after a name that resolves.
    constexpr std::array<Latin1Character, 7> utf8WithTail { 'u', 't', 'f', '-', '8', 0, 'x' };
    EXPECT_FALSE(PAL::TextEncoding { String(std::span<const Latin1Character> { utf8WithTail }) }.isValid());
    constexpr std::array<Latin1Character, 7> extendedWithNul { 'i', 'b', 'm', '8', '6', '6', 0 };
    EXPECT_FALSE(PAL::TextEncoding { String(std::span<const Latin1Character> { extendedWithNul }) }.isValid());

    EXPECT_FALSE(PAL::TextEncoding { ""_s }.isValid());
    EXPECT_FALSE(PAL::TextEncoding { String::fromUTF8("utf-8\xC3\xA9") }.isValid());
    EXPECT_FALSE(PAL::TextEncoding { "iso-8859-1,utf-8"_s }.isValid());
    EXPECT_FALSE(PAL::TextEncoding { "8859_1"_s }.isValid());
    EXPECT_FALSE(PAL::TextEncoding { "UTF-7"_s }.isValid());
    EXPECT_FALSE(PAL::TextEncoding { "BOCU-1"_s }.isValid());
    EXPECT_FALSE(PAL::TextEncoding { "SCSU"_s }.isValid());
    EXPECT_FALSE(PAL::TextEncoding { "utf-7"_s }.isValid());

    // A 64-character name is not a name.
    StringBuilder sixtyFour;
    for (unsigned i = 0; i < 64; ++i)
        sixtyFour.append('a');
    EXPECT_FALSE(PAL::TextEncoding { sixtyFour.toString() }.isValid());
}

// A name that is not a base name is found among the extended names, and a base name still is after that. The lookup that
// missed the base names records it: the visual-order test then answers from the extended names, as it did not before.
TEST(TextCodec, TextEncodingRegistryFindsExtendedNames)
{
    EXPECT_TRUE(PAL::TextEncoding { "latin1"_s }.isValid());
    PAL::TextEncoding ibm { "ibm866"_s };
    EXPECT_TRUE(ibm.isValid());
    EXPECT_EQ(PAL::TextEncoding { "UTF-8"_s }.name(), "UTF-8"_s);
    EXPECT_EQ(PAL::TextEncoding { "utf8"_s }.name(), "UTF-8"_s);

    // Only ISO-8859-8 is in visual order, and it is a name that is not a base name.
    EXPECT_TRUE(PAL::TextEncoding { "ISO-8859-8"_s }.usesVisualOrdering());
    EXPECT_TRUE(PAL::TextEncoding { "visual"_s }.usesVisualOrdering());
    EXPECT_FALSE(PAL::TextEncoding { "ISO-8859-8-I"_s }.usesVisualOrdering());
    EXPECT_FALSE(PAL::TextEncoding { "UTF-8"_s }.usesVisualOrdering());
}

// A 16-bit name of more than 63 characters is not looked up. No name is that long, so neither it nor a name of 62 or 63
// characters is a name, however it is spelled.
TEST(TextCodec, TextEncodingRegistryLongWideNames)
{
    for (unsigned length : { 62u, 63u, 64u, 65u }) {
        Vector<char16_t> letters(length, [](size_t) { return u'a'; });
        EXPECT_FALSE((PAL::TextEncoding { StringView(letters.span()) }.isValid())) << length;

        // A name followed by padding is not that name, even when the padding ends at the cap.
        Vector<char16_t> padded(length, [](size_t) {
            return u' ';
        });
        for (size_t i = 0; i < 5; ++i)
            padded[i] = "utf-8"_s.span8()[i];
        EXPECT_FALSE((PAL::TextEncoding { StringView(padded.span()) }.isValid())) << length;
    }
    // The name itself is found through the 16-bit lookup.
    Vector<char16_t> utf8(5, [](size_t) {
        return u'x';
    });
    for (size_t i = 0; i < 5; ++i)
        utf8[i] = "utf-8"_s.span8()[i];
    EXPECT_EQ(PAL::TextEncoding { StringView(utf8.span()) }.name(), "UTF-8"_s);
}

}
