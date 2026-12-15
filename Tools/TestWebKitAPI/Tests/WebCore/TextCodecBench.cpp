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

#include "config.h"

#include <JavaScriptCore/InitializeThreading.h>
#include <WebCore/BufferSource.h>
#include <WebCore/ExceptionOr.h>
#include <WebCore/ProcessWarming.h>
#include <WebCore/TextDecoder.h>
#include <WebCore/TextResourceDecoder.h>
#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <pal/text/TextEncoding.h>
#include <wtf/MonotonicTime.h>
#include <wtf/StdLibExtras.h>
#include <wtf/Vector.h>
#include <wtf/text/StringView.h>
#include <wtf/text/WTFString.h>

// Throughput of PAL's text codecs, one test per input shape. Every shape calls the production entry points only
// (PAL::TextEncoding's decode and encode, which make a codec for one call; WebCore::TextResourceDecoder's decode and
// flush, which hold a codec across chunks; and WebCore::TextDecoder's streaming decode, which strips the byte order
// mark as a codec asked to), on inputs generated here from fixed seeds and built without any codec, so one source
// measures whichever implementation the tree has. None of them names a codec class or PAL::newTextCodec, which the
// text-encoding pipeline's Swift port does not keep for the built-in encodings. The CJK encoders' inputs are the CJK decoders' output on the decoders' inputs, so they are text each
// encoding can represent.
//
// By default each test runs its pass once and checks the digest of every result (the code units, the width and the
// nullness of each decoded String, the decoder's sawError flag after each call, the bytes each encode returns) against
// the value recorded from the C++ codecs. A checksum of 0 is a placeholder, for a shape whose entry point changed from
// a codec held directly to a decoder: the first build prints its value and it is recorded then. The decoders' sawError
// flag is the one the TextResourceDecoder keeps, set by the first error and not cleared, so CJKDecodeErrors can no
// longer tell which chunk had the error. With WEBKIT_RUN_BENCHMARKS set it then runs the pass for a second or more and
// prints "<Shape>: <ms> ms <n> MB/s checksum=<digest>", the rate counting the bytes decoded or the code units
// encoded. Nothing asserts on time.
//
// CJKFirstUse measures the first CJK decode and encode of a process: the C++ builds its index tables from ICU on
// first use, and that cost is what the shape reports. TestWebKitAPI does not isolate tests from one another: every
// test selected by the filter runs in one process, in definition order. So CJKFirstUse is the first test in this
// file and builds its inputs without a codec, and it is first to touch the CJK codecs when it runs alone
// (tools/compare-arms.py runs one process per shape with --gtest_filter=TextCodecBench.CJKFirstUse, and its
// start-up process is subtracted) or when it runs with this suite (tools/wk-bench-arms.py's whole-suite process).
// After an earlier test of another suite has used a CJK codec, in a run of the whole of TestWebKitAPI, its time is
// a warm one; its digest is the same.

namespace TestWebKitAPI {

namespace TextCodecBenchmark {

static constexpr size_t decodeInputBytes = 1024 * 1024;
static constexpr size_t decodeChunkBytes = 16 * 1024;
static constexpr size_t smallChunkBytes = 7;
static constexpr size_t chunkedInputBytes = 128 * 1024;
static constexpr size_t encodeStringLength = 4096;
static constexpr size_t encodeInputUnits = 256 * 1024;
static constexpr size_t firstUseInputBytes = 8 * 1024;
static constexpr size_t firstUseInputUnits = 2048;

static uint64_t resultSink;

class Random {
public:
    explicit Random(uint64_t seed)
        : m_state(seed)
    {
    }

    unsigned below(unsigned bound)
    {
        m_state = m_state * 6364136223846793005ULL + 1442695040888963407ULL;
        return static_cast<unsigned>(m_state >> 33) % bound;
    }

    unsigned between(unsigned minimum, unsigned maximum) { return minimum + below(maximum - minimum + 1); }

    bool percent(unsigned chance) { return below(100) < chance; }

private:
    uint64_t m_state;
};

// The digest of one pass's results.
class Digest {
public:
    void add(uint64_t value) { m_value = (m_value ^ value) * 1099511628211ULL; }

    void addString(const WTF::String& string)
    {
        add(string.isNull());
        add(string.is8Bit());
        add(string.length());
        if (string.is8Bit()) {
            for (auto character : string.span8())
                add(static_cast<uint8_t>(character));
        } else {
            for (auto character : string.span16())
                add(character);
        }
    }

    void addBytes(std::span<const uint8_t> bytes)
    {
        add(bytes.size());
        for (auto byte : bytes)
            add(byte);
    }

    uint64_t value() const { return m_value; }

private:
    uint64_t m_value { 14695981039346656037ULL };
};

static bool benchmarksRequested()
{
    return getenv("WEBKIT_RUN_BENCHMARKS");
}

static void checkDigest(WTF::ASCIILiteral name, uint64_t expectedChecksum, const Digest& digest)
{
    EXPECT_EQ(expectedChecksum, digest.value());
    if (expectedChecksum != digest.value())
        SAFE_PRINTF("%s: checksum=%016llx (expected %016llx)\n", name, static_cast<unsigned long long>(digest.value()), static_cast<unsigned long long>(expectedChecksum));
}

// A pass takes a digest to fill, or null when only the time matters.
template<typename Pass>
static void measure(WTF::ASCIILiteral name, uint64_t expectedChecksum, size_t bytes, Pass&& pass)
{
    Digest digest;
    pass(&digest);
    checkDigest(name, expectedChecksum, digest);
    if (!benchmarksRequested())
        return;

    uint64_t passes = 0;
    auto start = WTF::MonotonicTime::now();
    WTF::Seconds elapsed;
    do {
        pass(nullptr);
        ++passes;
        elapsed = WTF::MonotonicTime::now() - start;
    } while (elapsed < 1_s);
    SAFE_PRINTF("%s: %.1f ms %.2f MB/s checksum=%016llx\n", name, elapsed.milliseconds(),
        static_cast<double>(bytes) * passes / elapsed.microseconds(), static_cast<unsigned long long>(digest.value()));
}

// The time of the first and only pass, which includes the codecs' first use.
template<typename Pass>
static void measureFirstUse(WTF::ASCIILiteral name, uint64_t expectedChecksum, size_t bytes, Pass&& pass)
{
    Digest digest;
    auto start = WTF::MonotonicTime::now();
    pass(&digest);
    auto elapsed = WTF::MonotonicTime::now() - start;
    checkDigest(name, expectedChecksum, digest);
    if (!benchmarksRequested())
        return;
    SAFE_PRINTF("%s: %.1f ms %.2f MB/s checksum=%016llx\n", name, elapsed.milliseconds(),
        static_cast<double>(bytes) / elapsed.microseconds(), static_cast<unsigned long long>(digest.value()));
}

static void appendASCIIRun(Random& random, WTF::Vector<uint8_t>& data, unsigned maximum)
{
    unsigned count = random.below(maximum + 1);
    for (unsigned i = 0; i < count; ++i) {
        unsigned choice = random.below(40);
        if (choice < 26)
            data.append(static_cast<uint8_t>('a' + choice));
        else if (choice < 36)
            data.append(static_cast<uint8_t>('0' + (choice - 26)));
        else if (choice < 38)
            data.append(' ');
        else
            data.append(choice == 38 ? ',' : '.');
    }
}

// Decoding

// ASCII text in lines of 72 characters.
static WTF::Vector<uint8_t> makeLatin1ASCII(size_t bytes)
{
    Random random(0x4c41544931415343ULL);
    WTF::Vector<uint8_t> data;
    data.reserveInitialCapacity(bytes);
    for (size_t i = 0; i < bytes; ++i) {
        if (i % 72 == 71)
            data.append('\n');
        else
            data.append(static_cast<uint8_t>(0x20 + random.below(0x5F)));
    }
    return data;
}

// French and German text: letters, spaces, accented letters (A0-FF) and windows-1252's punctuation (80-9F), some of
// which is above U+00FF once decoded.
static WTF::Vector<uint8_t> makeLatin1Western(size_t bytes)
{
    static constexpr std::array<uint8_t, 24> accents { 0xE9, 0xE8, 0xE0, 0xE7, 0xFC, 0xF6, 0xE4, 0xDF, 0xEA, 0xF4, 0xEE, 0xFB, 0xC9, 0xC0, 0xD6, 0xDC, 0xC4, 0xE2, 0xF9, 0xEF, 0xAB, 0xBB, 0xB0, 0xA0 };
    static constexpr std::array<uint8_t, 14> punctuation { 0x80, 0x85, 0x91, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x99, 0x8C, 0x9C, 0x9F, 0x8E };
    Random random(0x4c41544931574553ULL);
    WTF::Vector<uint8_t> data;
    data.reserveInitialCapacity(bytes);
    while (data.size() < bytes) {
        unsigned choice = random.below(100);
        if (choice < 3)
            data.append(punctuation[random.below(punctuation.size())]);
        else if (choice < 15)
            data.append(accents[random.below(accents.size())]);
        else if (choice < 30)
            data.append(' ');
        else
            data.append(static_cast<uint8_t>('a' + random.below(26)));
    }
    return data;
}

// Every byte value, half of them high.
static WTF::Vector<uint8_t> makeUserDefined(size_t bytes)
{
    Random random(0x5553455244454644ULL);
    WTF::Vector<uint8_t> data;
    data.reserveInitialCapacity(bytes);
    for (size_t i = 0; i < bytes; ++i)
        data.append(static_cast<uint8_t>(random.percent(50) ? 0x80 + random.below(0x80) : random.below(0x80)));
    return data;
}

// BMP text (ASCII, Latin-1, Greek and Cyrillic, CJK) with about one character in twenty a surrogate pair.
static WTF::Vector<char16_t> makeUTF16Units(size_t units, uint64_t seed)
{
    Random random(seed);
    WTF::Vector<char16_t> text;
    text.reserveInitialCapacity(units);
    while (text.size() < units) {
        unsigned choice = random.below(100);
        if (choice < 50)
            text.append(static_cast<char16_t>(0x20 + random.below(0x5F)));
        else if (choice < 60)
            text.append(static_cast<char16_t>(0xA0 + random.below(0x60)));
        else if (choice < 70)
            text.append(static_cast<char16_t>(0x391 + random.below(0xC0)));
        else if (choice < 95)
            text.append(static_cast<char16_t>(0x4E00 + random.below(0x5200)));
        else if (text.size() + 2 <= units) {
            char32_t codePoint = 0x1F600 + random.below(0x100);
            text.append(static_cast<char16_t>(0xD800 + ((codePoint - 0x10000) >> 10)));
            text.append(static_cast<char16_t>(0xDC00 + ((codePoint - 0x10000) & 0x3FF)));
        } else
            text.append('.');
    }
    return text;
}

static void appendUTF16Unit(WTF::Vector<uint8_t>& data, char16_t unit, bool bigEndian)
{
    if (bigEndian) {
        data.append(static_cast<uint8_t>(unit >> 8));
        data.append(static_cast<uint8_t>(unit));
    } else {
        data.append(static_cast<uint8_t>(unit));
        data.append(static_cast<uint8_t>(unit >> 8));
    }
}

static WTF::Vector<uint8_t> makeUTF16Bytes(size_t bytes, bool bigEndian)
{
    auto text = makeUTF16Units(bytes / 2, 0x5554463136ULL);
    WTF::Vector<uint8_t> data;
    data.reserveInitialCapacity(text.size() * 2);
    for (auto unit : text)
        appendUTF16Unit(data, unit, bigEndian);
    return data;
}

// Documents of documentBytes each, as a network response is: most start with a byte order mark (one in six with the
// other order's, which is U+FFFE to this codec), a third carry an unpaired trail surrogate and a lead surrogate before
// an ordinary unit, and one in eight is one byte short of a whole unit.
static WTF::Vector<WTF::Vector<uint8_t>> makeUTF16Documents(size_t count, size_t documentBytes, bool bigEndian)
{
    WTF::Vector<WTF::Vector<uint8_t>> documents;
    for (size_t i = 0; i < count; ++i) {
        auto text = makeUTF16Units(documentBytes / 2 - 1, 0x5554463142ULL + i);
        if (i % 3 == 1) {
            text[10] = 0xDC00;
            text[20] = 0xD800;
            text[21] = 'x';
        }
        WTF::Vector<uint8_t> document;
        document.reserveInitialCapacity(documentBytes);
        if (i % 4 != 3)
            appendUTF16Unit(document, i % 6 == 5 ? 0xFFFE : 0xFEFF, bigEndian);
        for (auto unit : text)
            appendUTF16Unit(document, unit, bigEndian);
        if (i % 8 == 7)
            document.removeLast();
        documents.append(WTF::move(document));
    }
    return documents;
}

// windows-1253: Greek letters (E1-F9), accented ones (DC-DF, FC-FE), spaces and ASCII punctuation.
static WTF::Vector<uint8_t> makeGreek(size_t bytes)
{
    static constexpr std::array<uint8_t, 7> accented { 0xDC, 0xDD, 0xDE, 0xDF, 0xFC, 0xFD, 0xFE };
    Random random(0x47524b31323533ULL);
    WTF::Vector<uint8_t> data;
    data.reserveInitialCapacity(bytes);
    while (data.size() < bytes) {
        unsigned choice = random.below(100);
        if (choice < 15)
            data.append(' ');
        else if (choice < 17)
            data.append(random.percent(50) ? ',' : '.');
        else if (choice < 27)
            data.append(accented[random.below(accented.size())]);
        else if (choice < 32)
            data.append(static_cast<uint8_t>('a' + random.below(26)));
        else
            data.append(static_cast<uint8_t>(0xE1 + random.below(0x19)));
    }
    return data;
}

// KOI8-U: Cyrillic letters (C0-FF), yo (A3, B3), the Ukrainian letters, spaces and ASCII punctuation.
static WTF::Vector<uint8_t> makeCyrillic(size_t bytes)
{
    static constexpr std::array<uint8_t, 6> ukrainian { 0xA4, 0xA6, 0xA7, 0xAD, 0xB4, 0xB6 };
    Random random(0x4b4f49385532ULL);
    WTF::Vector<uint8_t> data;
    data.reserveInitialCapacity(bytes);
    while (data.size() < bytes) {
        unsigned choice = random.below(100);
        if (choice < 14)
            data.append(' ');
        else if (choice < 16)
            data.append(random.percent(50) ? ',' : '.');
        else if (choice < 19)
            data.append(ukrainian[random.below(ukrainian.size())]);
        else if (choice < 21)
            data.append(random.percent(50) ? 0xA3 : 0xB3);
        else
            data.append(static_cast<uint8_t>(0xC0 + random.below(0x40)));
    }
    return data;
}

// Shift_JIS: kanji of JIS level 1 (lead 89-97), hiragana (82 9F-F1), katakana (83 40-96), half-width katakana
// (A1-DF), and ASCII runs.
static WTF::Vector<uint8_t> makeShiftJIS(size_t bytes)
{
    Random random(0x534a4953ULL);
    WTF::Vector<uint8_t> data;
    data.reserveInitialCapacity(bytes + 8);
    while (data.size() < bytes) {
        unsigned characters = random.between(1, 12);
        for (unsigned i = 0; i < characters; ++i) {
            unsigned choice = random.below(100);
            if (choice < 55) {
                data.append(static_cast<uint8_t>(random.between(0x89, 0x97)));
                unsigned trail = random.between(0x40, 0xFB);
                data.append(static_cast<uint8_t>(trail == 0x7F ? 0x80 : trail));
            } else if (choice < 75) {
                data.append(0x82);
                data.append(static_cast<uint8_t>(random.between(0x9F, 0xF1)));
            } else if (choice < 90) {
                data.append(0x83);
                unsigned trail = random.between(0x40, 0x96);
                data.append(static_cast<uint8_t>(trail == 0x7F ? 0x80 : trail));
            } else
                data.append(static_cast<uint8_t>(random.between(0xA1, 0xDF)));
        }
        appendASCIIRun(random, data, 7);
    }
    return data;
}

// EUC-JP: kanji (B0-CF, A1-FE), hiragana (A4), katakana (A5), half-width katakana (8E), a few JIS X 0212
// three-byte characters (8F), and ASCII runs.
static WTF::Vector<uint8_t> makeEUCJP(size_t bytes)
{
    Random random(0x4555434a50ULL);
    WTF::Vector<uint8_t> data;
    data.reserveInitialCapacity(bytes + 8);
    while (data.size() < bytes) {
        unsigned characters = random.between(1, 12);
        for (unsigned i = 0; i < characters; ++i) {
            unsigned choice = random.below(100);
            if (choice < 55) {
                data.append(static_cast<uint8_t>(random.between(0xB0, 0xCF)));
                data.append(static_cast<uint8_t>(random.between(0xA1, 0xFE)));
            } else if (choice < 72) {
                data.append(0xA4);
                data.append(static_cast<uint8_t>(random.between(0xA1, 0xF3)));
            } else if (choice < 87) {
                data.append(0xA5);
                data.append(static_cast<uint8_t>(random.between(0xA1, 0xF6)));
            } else if (choice < 97) {
                data.append(0x8E);
                data.append(static_cast<uint8_t>(random.between(0xA1, 0xDF)));
            } else {
                data.append(0x8F);
                data.append(static_cast<uint8_t>(random.between(0xB0, 0xCF)));
                data.append(static_cast<uint8_t>(random.between(0xA1, 0xFE)));
            }
        }
        appendASCIIRun(random, data, 7);
    }
    return data;
}

// ISO-2022-JP: lines of ASCII, with runs in the JIS X 0208 state (ESC $ B), now and then a run of half-width
// katakana (ESC ( I) or of JIS-Roman (ESC ( J), each ended by ESC ( B.
static WTF::Vector<uint8_t> makeISO2022JP(size_t bytes)
{
    Random random(0x49534f32303232ULL);
    WTF::Vector<uint8_t> data;
    data.reserveInitialCapacity(bytes + 16);
    auto appendEscape = [&](uint8_t first, uint8_t second) {
        data.append(0x1B);
        data.append(first);
        data.append(second);
    };
    while (data.size() < bytes) {
        appendASCIIRun(random, data, 10);
        unsigned choice = random.below(100);
        if (choice < 85) {
            appendEscape('$', 'B');
            unsigned characters = random.between(1, 16);
            for (unsigned i = 0; i < characters; ++i) {
                unsigned kind = random.below(100);
                if (kind < 60) {
                    data.append(static_cast<uint8_t>(random.between(0x30, 0x4F)));
                    data.append(static_cast<uint8_t>(random.between(0x21, 0x7E)));
                } else if (kind < 80) {
                    data.append(0x24);
                    data.append(static_cast<uint8_t>(random.between(0x21, 0x73)));
                } else {
                    data.append(0x25);
                    data.append(static_cast<uint8_t>(random.between(0x21, 0x76)));
                }
            }
        } else if (choice < 95) {
            appendEscape('(', 'I');
            unsigned characters = random.between(1, 8);
            for (unsigned i = 0; i < characters; ++i)
                data.append(static_cast<uint8_t>(random.between(0x21, 0x5F)));
        } else {
            appendEscape('(', 'J');
            appendASCIIRun(random, data, 6);
        }
        appendEscape('(', 'B');
    }
    return data;
}

// EUC-KR: Hangul syllables (B0-C8, A1-FE) with some hanja (CA-FD), and ASCII runs.
static WTF::Vector<uint8_t> makeEUCKR(size_t bytes)
{
    Random random(0x4555434b52ULL);
    WTF::Vector<uint8_t> data;
    data.reserveInitialCapacity(bytes + 8);
    while (data.size() < bytes) {
        unsigned characters = random.between(1, 12);
        for (unsigned i = 0; i < characters; ++i) {
            data.append(static_cast<uint8_t>(random.percent(92) ? random.between(0xB0, 0xC8) : random.between(0xCA, 0xFD)));
            data.append(static_cast<uint8_t>(random.between(0xA1, 0xFE)));
        }
        appendASCIIRun(random, data, 7);
    }
    return data;
}

// Big5: the frequently used hanzi (A4-C5; trail 40-7E, A1-FE), and now and then one of the four pairs that decode to
// two code points (8862, 8864, 88A3, 88A5), and ASCII runs.
static WTF::Vector<uint8_t> makeBig5(size_t bytes)
{
    static constexpr std::array<uint8_t, 4> doubleTrails { 0x62, 0x64, 0xA3, 0xA5 };
    Random random(0x42494735ULL);
    WTF::Vector<uint8_t> data;
    data.reserveInitialCapacity(bytes + 8);
    while (data.size() < bytes) {
        unsigned characters = random.between(1, 12);
        for (unsigned i = 0; i < characters; ++i) {
            if (random.percent(1)) {
                data.append(0x88);
                data.append(doubleTrails[random.below(doubleTrails.size())]);
                continue;
            }
            data.append(static_cast<uint8_t>(random.between(0xA4, 0xC5)));
            data.append(static_cast<uint8_t>(random.percent(40) ? random.between(0x40, 0x7E) : random.between(0xA1, 0xFE)));
        }
        appendASCIIRun(random, data, 7);
    }
    return data;
}

// GB18030 and GBK: hanzi (B0-D7, A1-FE) and ASCII runs; with fourByteChance percent, four-byte sequences (81-84 30-39 81-FE
// 30-39) and, a tenth as often, supplementary-plane ones (90-9F 30-39 81-FE 30-39); GBK has none of them, and 80
// (the euro sign) in their place.
static WTF::Vector<uint8_t> makeGB18030(size_t bytes, unsigned fourByteChance)
{
    Random random(0x4742313830333030ULL + fourByteChance);
    WTF::Vector<uint8_t> data;
    data.reserveInitialCapacity(bytes + 8);
    while (data.size() < bytes) {
        unsigned characters = random.between(1, 12);
        for (unsigned i = 0; i < characters; ++i) {
            unsigned choice = random.below(1000);
            if (!fourByteChance) {
                if (choice < 10) {
                    data.append(0x80);
                    continue;
                }
            } else if (choice < fourByteChance * 10) {
                bool supplementary = random.percent(10);
                data.append(static_cast<uint8_t>(supplementary ? random.between(0x90, 0x9F) : random.between(0x81, 0x84)));
                data.append(static_cast<uint8_t>(random.between(0x30, 0x39)));
                data.append(static_cast<uint8_t>(random.between(0x81, 0xFE)));
                data.append(static_cast<uint8_t>(random.between(0x30, 0x39)));
                continue;
            }
            data.append(static_cast<uint8_t>(random.between(0xB0, 0xD7)));
            data.append(static_cast<uint8_t>(random.between(0xA1, 0xFE)));
        }
        appendASCIIRun(random, data, 7);
    }
    return data;
}

// Bytes damaged in place: about permille in a thousand become a lead byte, an escape, a high byte or a random one
// (each decoder's error paths, and the byte it prepends back after an error), and the data ends in an escape
// sequence and a lead byte that are never completed (the error at flush).
static WTF::Vector<uint8_t> makeCorrupted(const WTF::Vector<uint8_t>& data, uint64_t seed, unsigned permille)
{
    static constexpr std::array<uint8_t, 12> specials { 0x80, 0xFF, 0xFE, 0x1B, 0x8E, 0x8F, 0x81, 0x7F, 0xA0, 0xC0, 0x30, 0xA1 };
    Random random(seed);
    WTF::Vector<uint8_t> result;
    result.reserveInitialCapacity(data.size() + 3);
    for (auto byte : data) {
        if (random.below(1000) < permille)
            byte = random.percent(50) ? specials[random.below(specials.size())] : static_cast<uint8_t>(random.below(256));
        result.append(byte);
    }
    result.append(0x1B);
    result.append(0x24);
    result.append(0x81);
    return result;
}

// Every byte value, as often as any other: the undefined bytes of every single-byte table among them.
static WTF::Vector<uint8_t> makeRandomBytes(size_t bytes, uint64_t seed)
{
    Random random(seed);
    WTF::Vector<uint8_t> data;
    data.reserveInitialCapacity(bytes);
    for (size_t i = 0; i < bytes; ++i)
        data.append(static_cast<uint8_t>(random.below(256)));
    return data;
}

// The documents are slices of one stream, so a slice can end inside a sequence.
static WTF::Vector<WTF::Vector<uint8_t>> makeDocuments(const WTF::Vector<uint8_t>& stream, size_t documentBytes)
{
    WTF::Vector<WTF::Vector<uint8_t>> documents;
    for (size_t offset = 0; offset < stream.size(); offset += documentBytes) {
        size_t count = std::min(documentBytes, stream.size() - offset);
        WTF::Vector<uint8_t> document;
        document.append(stream.span().subspan(offset, count));
        documents.append(WTF::move(document));
    }
    return documents;
}

struct DecodeOptions {
    size_t chunkBytes { decodeChunkBytes };
    bool stopOnError { false };
    bool stripByteOrderMark { false };
};

static void recordDecoded(Digest* digest, const WTF::String& result, bool sawError)
{
    if (digest) {
        digest->addString(result);
        digest->add(sawError);
    } else
        resultSink = resultSink * 1000003u + result.length();
}

static void recordDOMResult(Digest* digest, const WebCore::ExceptionOr<WTF::String>& result)
{
    if (result.hasException()) {
        if (digest)
            digest->add(1);
        else
            resultSink = resultSink * 1000003u + 1;
        return;
    }
    if (digest) {
        digest->add(0);
        digest->addString(result.returnValue());
    } else
        resultSink = resultSink * 1000003u + result.returnValue().length();
}

// A fresh TextDecoder (the DOM's, with ignoreBOM false: the codec is asked to strip a byte order mark), the data in
// stream-mode calls of chunkBytes, then a final call with no input.
static void decodeInChunksStrippingByteOrderMark(Digest* digest, WTF::ASCIILiteral encoding, std::span<const uint8_t> data, size_t chunkBytes)
{
    static bool initialized = [] {
        JSC::initialize();
        WebCore::ProcessWarming::initializeNames();
        return true;
    }();
    (void)initialized;
    auto decoder = WebCore::TextDecoder::create(encoding, { .fatal = false, .ignoreBOM = false }).releaseReturnValue();
    for (size_t offset = 0; offset < data.size(); offset += chunkBytes) {
        size_t count = std::min(chunkBytes, data.size() - offset);
        recordDOMResult(digest, decoder->decode(WebCore::BufferSource { data.subspan(offset, count) }, { .stream = true }));
    }
    recordDOMResult(digest, decoder->decode(std::nullopt, { }));
}

// A fresh TextResourceDecoder (XML, whose decoder stops at an error, for stopOnError; plain text otherwise), the data
// in chunks, then a flush.
static void decodeInChunks(Digest* digest, WTF::ASCIILiteral encoding, std::span<const uint8_t> data, const DecodeOptions& options)
{
    if (options.stripByteOrderMark) {
        decodeInChunksStrippingByteOrderMark(digest, encoding, data, options.chunkBytes);
        return;
    }
    auto decoder = WebCore::TextResourceDecoder::create(options.stopOnError ? WebCore::TextResourceDecoder::ContentType::XML : WebCore::TextResourceDecoder::ContentType::PlainText, PAL::TextEncoding { encoding });
    for (size_t offset = 0; offset < data.size(); offset += options.chunkBytes) {
        size_t count = std::min(options.chunkBytes, data.size() - offset);
        auto result = decoder->decode(data.subspan(offset, count));
        recordDecoded(digest, result, decoder->sawError());
    }
    auto result = decoder->flush();
    recordDecoded(digest, result, decoder->sawError());
}

// Each document in one call of TextEncoding::decode: a new codec, no byte order mark stripped, flushed.
static void decodeWhole(Digest* digest, WTF::ASCIILiteral encoding, const WTF::Vector<WTF::Vector<uint8_t>>& documents)
{
    PAL::TextEncoding textEncoding { encoding };
    for (auto& document : documents) {
        bool sawError = false;
        auto result = textEncoding.decode(document.span(), false, sawError);
        recordDecoded(digest, result, sawError);
    }
}

static void decodeDocuments(Digest* digest, WTF::ASCIILiteral encoding, const WTF::Vector<WTF::Vector<uint8_t>>& documents, const DecodeOptions& options)
{
    for (auto& document : documents)
        decodeInChunks(digest, encoding, document.span(), options);
}

static size_t totalBytes(const WTF::Vector<WTF::Vector<uint8_t>>& documents)
{
    size_t total = 0;
    for (auto& document : documents)
        total += document.size();
    return total;
}

static void measureDecode(WTF::ASCIILiteral name, uint64_t expectedChecksum, WTF::ASCIILiteral encoding, const WTF::Vector<uint8_t>& data, size_t chunkBytes = decodeChunkBytes)
{
    measure(name, expectedChecksum, data.size(), [&](Digest* digest) {
        decodeInChunks(digest, encoding, data.span(), DecodeOptions { .chunkBytes = chunkBytes });
    });
}

// Encoding

static void appendUnits(WTF::Vector<char16_t>& units, const WTF::String& string)
{
    WTF::StringView view { string };
    for (unsigned i = 0; i < view.length(); ++i)
        units.append(view[i]);
}

// What the codec decodes the bytes to, as code units: text the same encoding can encode back.
static WTF::Vector<char16_t> decodeToUnits(WTF::ASCIILiteral encoding, const WTF::Vector<uint8_t>& data)
{
    bool sawError = false;
    auto text = PAL::TextEncoding { encoding }.decode(data.span(), false, sawError);
    WTF::Vector<char16_t> units;
    units.reserveInitialCapacity(text.length());
    appendUnits(units, text);
    return units;
}

static WTF::Vector<WTF::String> makeStrings(const WTF::Vector<char16_t>& units, size_t length)
{
    WTF::Vector<WTF::String> strings;
    for (size_t offset = 0; offset + length <= units.size(); offset += length)
        strings.append(WTF::String { units.span().subspan(offset, length) });
    return strings;
}

static size_t totalLength(const WTF::Vector<WTF::String>& strings)
{
    size_t total = 0;
    for (auto& string : strings)
        total += string.length();
    return total;
}

static void encodeStrings(Digest* digest, WTF::ASCIILiteral encoding, const WTF::Vector<WTF::String>& strings, PAL::UnencodableHandling handling)
{
    PAL::TextEncoding textEncoding { encoding };
    for (auto& string : strings) {
        auto bytes = textEncoding.encode(string, handling, PAL::NFCNormalize::No);
        if (digest)
            digest->addBytes(bytes.span());
        else
            resultSink = resultSink * 1000003u + bytes.size();
    }
}

static void measureEncode(WTF::ASCIILiteral name, uint64_t expectedChecksum, WTF::ASCIILiteral encoding, const WTF::Vector<WTF::String>& strings, PAL::UnencodableHandling handling = PAL::UnencodableHandling::Entities)
{
    measure(name, expectedChecksum, totalLength(strings), [&](Digest* digest) {
        encodeStrings(digest, encoding, strings, handling);
    });
}

// Latin-1 text with a quarter of its characters in A0-FF, some of windows-1252's characters above U+00FF, and the
// rest ASCII; with unencodable characters (Cyrillic, ideographs, emoji pairs and lone surrogates) among them.
static WTF::Vector<char16_t> makeLatin1EncodeUnits(size_t units)
{
    static constexpr std::array<char16_t, 27> specials { 0x20AC, 0x201A, 0x0192, 0x201E, 0x2026, 0x2020, 0x2021, 0x02C6, 0x2030, 0x0160, 0x2039, 0x0152, 0x017D, 0x2018, 0x2019, 0x201C, 0x201D, 0x2022, 0x2013, 0x2014, 0x02DC, 0x2122, 0x0161, 0x203A, 0x0153, 0x017E, 0x0178 };
    Random random(0x4c3145494e43ULL);
    WTF::Vector<char16_t> text;
    text.reserveInitialCapacity(units);
    while (text.size() < units) {
        unsigned choice = random.below(1000);
        if (choice < 40)
            text.append(specials[random.below(specials.size())]);
        else if (choice < 55)
            text.append(static_cast<char16_t>(0x430 + random.below(0x20)));
        else if (choice < 60)
            text.append(static_cast<char16_t>(0x4E00 + random.below(0x5200)));
        else if (choice < 63) {
            if (text.size() + 2 <= units) {
                text.append(0xD83D);
                text.append(static_cast<char16_t>(0xDE00 + random.below(0x50)));
            }
        } else if (choice < 64)
            text.append(static_cast<char16_t>(0xD800 + random.below(0x800)));
        else if (choice < 250)
            text.append(static_cast<char16_t>(0xA0 + random.below(0x60)));
        else
            text.append(static_cast<char16_t>(0x20 + random.below(0x5F)));
    }
    return text;
}

// Greek (for windows-1253) or Cyrillic (for KOI8-U) text, with a letter of the other alphabet now and then, which
// neither encoding has.
static WTF::Vector<char16_t> makeSingleByteEncodeUnits(size_t units, bool greek)
{
    static constexpr std::array<char16_t, 7> accentedGreek { 0x3AC, 0x3AD, 0x3AE, 0x3AF, 0x3CC, 0x3CD, 0x3CE };
    static constexpr std::array<char16_t, 6> ukrainian { 0x454, 0x456, 0x457, 0x491, 0x451, 0x404 };
    Random random(greek ? 0x4752454b454e43ULL : 0x4359524c454e43ULL);
    WTF::Vector<char16_t> text;
    text.reserveInitialCapacity(units);
    while (text.size() < units) {
        unsigned choice = random.below(1000);
        if (choice < 15)
            text.append(static_cast<char16_t>(greek ? 0x430 + random.below(0x20) : 0x3B1 + random.below(0x19)));
        else if (choice < 160)
            text.append(' ');
        else if (choice < 190)
            text.append(static_cast<char16_t>(0x41 + random.below(26)));
        else if (choice < 290)
            text.append(greek ? accentedGreek[random.below(accentedGreek.size())] : ukrainian[random.below(ukrainian.size())]);
        else
            text.append(static_cast<char16_t>(greek ? 0x3B1 + random.below(0x19) : 0x430 + random.below(0x20)));
    }
    return text;
}

// Text a quarter of which no legacy encoding has: emoji pairs, Arabic, Hebrew, and lone surrogates, with ASCII,
// accented letters, Greek, Cyrillic and ideographs the rest.
static WTF::Vector<char16_t> makeUnencodableUnits(size_t units)
{
    Random random(0x554e454e434f4445ULL);
    WTF::Vector<char16_t> text;
    text.reserveInitialCapacity(units);
    while (text.size() < units) {
        unsigned choice = random.below(100);
        if (choice < 45)
            text.append(static_cast<char16_t>(0x20 + random.below(0x5F)));
        else if (choice < 55)
            text.append(static_cast<char16_t>(0xC0 + random.below(0x40)));
        else if (choice < 60)
            text.append(static_cast<char16_t>(0x3B1 + random.below(0x19)));
        else if (choice < 65)
            text.append(static_cast<char16_t>(0x430 + random.below(0x20)));
        else if (choice < 70)
            text.append(static_cast<char16_t>(0x4E00 + random.below(0x5200)));
        else if (choice < 80)
            text.append(static_cast<char16_t>(0x627 + random.below(0x20)));
        else if (choice < 85)
            text.append(static_cast<char16_t>(0x5D0 + random.below(0x1B)));
        else if (choice < 98) {
            if (text.size() + 2 <= units) {
                text.append(0xD83D);
                text.append(static_cast<char16_t>(0xDE00 + random.below(0x50)));
            }
        } else
            text.append(static_cast<char16_t>(random.percent(50) ? 0xD800 + random.below(0x400) : 0xDC00 + random.below(0x400)));
    }
    return text;
}

// 8-bit strings, as the DOM's strings usually are: ASCII only, or with every Latin-1 character from U+0080 up.
static WTF::Vector<WTF::String> makeStrings8(size_t units, uint64_t seed, bool latin1)
{
    Random random(seed);
    WTF::Vector<WTF::String> strings;
    for (size_t offset = 0; offset + encodeStringLength <= units; offset += encodeStringLength) {
        WTF::Vector<Latin1Character> characters;
        characters.reserveInitialCapacity(encodeStringLength);
        for (size_t i = 0; i < encodeStringLength; ++i) {
            if (latin1 && random.percent(30))
                characters.append(static_cast<Latin1Character>(0x80 + random.below(0x80)));
            else
                characters.append(static_cast<Latin1Character>(0x20 + random.below(0x5F)));
        }
        strings.append(WTF::String { characters.span() });
    }
    return strings;
}

// A fixed run of kana and ideographs every CJK encoding has, built without a codec.
static WTF::Vector<WTF::String> makeFirstUseStrings(size_t units)
{
    static constexpr char16_t sample[] = u"こんにちは、日本語の文字コード。中文や一二三 ";
    WTF::Vector<char16_t> text;
    text.reserveInitialCapacity(units);
    for (size_t i = 0; text.size() < units; ++i)
        text.append(sample[i % (std::size(sample) - 1)]);
    return makeStrings(text, units / 2);
}

} // namespace TextCodecBenchmark

// The first CJK use of the process: see the comment at the top of the file. It must stay the first test.
TEST(TextCodecBench, CJKFirstUse)
{
    using namespace TextCodecBenchmark;

    struct Input {
        WTF::ASCIILiteral encoding;
        WTF::Vector<uint8_t> bytes;
    };
    WTF::Vector<Input> decodeInputs;
    decodeInputs.append({ "Shift_JIS"_s, makeShiftJIS(firstUseInputBytes) });
    decodeInputs.append({ "EUC-JP"_s, makeEUCJP(firstUseInputBytes) });
    decodeInputs.append({ "EUC-KR"_s, makeEUCKR(firstUseInputBytes) });
    decodeInputs.append({ "Big5"_s, makeBig5(firstUseInputBytes) });
    decodeInputs.append({ "GB18030"_s, makeGB18030(firstUseInputBytes, 5) });
    auto strings = makeFirstUseStrings(firstUseInputUnits);
    static constexpr std::array<WTF::ASCIILiteral, 6> encodings { "Shift_JIS"_s, "EUC-JP"_s, "ISO-2022-JP"_s, "EUC-KR"_s, "Big5"_s, "GB18030"_s };

    size_t bytes = totalLength(strings) * encodings.size();
    for (auto& input : decodeInputs)
        bytes += input.bytes.size();
    measureFirstUse("CJKFirstUse"_s, 0xa6290ffaea4663cbULL, bytes, [&](Digest* digest) {
        for (auto& input : decodeInputs)
            decodeInChunks(digest, input.encoding, input.bytes.span(), DecodeOptions { .chunkBytes = decodeChunkBytes });
        for (auto encoding : encodings)
            encodeStrings(digest, encoding, strings, PAL::UnencodableHandling::Entities);
    });
}

TEST(TextCodecBench, Latin1DecodeASCII)
{
    using namespace TextCodecBenchmark;
    measureDecode("Latin1DecodeASCII"_s, 0xe144e37b9203ddb0ULL, "windows-1252"_s, makeLatin1ASCII(decodeInputBytes));
}

TEST(TextCodecBench, Latin1DecodeWestern)
{
    using namespace TextCodecBenchmark;
    measureDecode("Latin1DecodeWestern"_s, 0x50ddcd6aca019188ULL, "windows-1252"_s, makeLatin1Western(decodeInputBytes));
}

TEST(TextCodecBench, Latin1Encode16)
{
    using namespace TextCodecBenchmark;
    auto strings = makeStrings(makeLatin1EncodeUnits(encodeInputUnits), encodeStringLength);
    measureEncode("Latin1Encode16"_s, 0x3b5702b0737824a7ULL, "windows-1252"_s, strings);
}

TEST(TextCodecBench, UserDefinedDecode)
{
    using namespace TextCodecBenchmark;
    measureDecode("UserDefinedDecode"_s, 0xf6c0007ad59cae97ULL, "x-user-defined"_s, makeUserDefined(decodeInputBytes));
}

TEST(TextCodecBench, UTF16LEDecode)
{
    using namespace TextCodecBenchmark;
    measureDecode("UTF16LEDecode"_s, 0x3cdc9826a124e36dULL, "UTF-16LE"_s, makeUTF16Bytes(decodeInputBytes, false));
}

TEST(TextCodecBench, UTF16BEDecode)
{
    using namespace TextCodecBenchmark;
    measureDecode("UTF16BEDecode"_s, 0x3cdc9826a124e36dULL, "UTF-16BE"_s, makeUTF16Bytes(decodeInputBytes, true));
}

TEST(TextCodecBench, UTF16Encode)
{
    using namespace TextCodecBenchmark;
    auto strings = makeStrings(makeUTF16Units(encodeInputUnits, 0x5554463136454e43ULL), encodeStringLength);
    measureEncode("UTF16Encode"_s, 0x23b0d5f3e20320d3ULL, "UTF-16LE"_s, strings);
}

TEST(TextCodecBench, SingleByteDecodeGreek)
{
    using namespace TextCodecBenchmark;
    measureDecode("SingleByteDecodeGreek"_s, 0xf6af897019a9ce9dULL, "windows-1253"_s, makeGreek(decodeInputBytes));
}

TEST(TextCodecBench, SingleByteDecodeCyrillic)
{
    using namespace TextCodecBenchmark;
    measureDecode("SingleByteDecodeCyrillic"_s, 0x44da933af0c82190ULL, "KOI8-U"_s, makeCyrillic(decodeInputBytes));
}

TEST(TextCodecBench, SingleByteEncode)
{
    using namespace TextCodecBenchmark;
    auto greek = makeStrings(makeSingleByteEncodeUnits(encodeInputUnits / 2, true), encodeStringLength);
    auto cyrillic = makeStrings(makeSingleByteEncodeUnits(encodeInputUnits / 2, false), encodeStringLength);
    measure("SingleByteEncode"_s, 0xcddea721e51b3b64ULL, totalLength(greek) + totalLength(cyrillic), [&](Digest* digest) {
        encodeStrings(digest, "windows-1253"_s, greek, PAL::UnencodableHandling::Entities);
        encodeStrings(digest, "KOI8-U"_s, cyrillic, PAL::UnencodableHandling::Entities);
    });
}

TEST(TextCodecBench, ShiftJISDecode)
{
    using namespace TextCodecBenchmark;
    measureDecode("ShiftJISDecode"_s, 0x4f06b0c48c05cd48ULL, "Shift_JIS"_s, makeShiftJIS(decodeInputBytes));
}

TEST(TextCodecBench, EUCJPDecode)
{
    using namespace TextCodecBenchmark;
    measureDecode("EUCJPDecode"_s, 0x90846c4e2469074aULL, "EUC-JP"_s, makeEUCJP(decodeInputBytes));
}

TEST(TextCodecBench, ISO2022JPDecode)
{
    using namespace TextCodecBenchmark;
    measureDecode("ISO2022JPDecode"_s, 0xe219b17c5ee27138ULL, "ISO-2022-JP"_s, makeISO2022JP(decodeInputBytes));
}

TEST(TextCodecBench, EUCKRDecode)
{
    using namespace TextCodecBenchmark;
    measureDecode("EUCKRDecode"_s, 0xeec4ab611d6f9aaeULL, "EUC-KR"_s, makeEUCKR(decodeInputBytes));
}

TEST(TextCodecBench, Big5Decode)
{
    using namespace TextCodecBenchmark;
    measureDecode("Big5Decode"_s, 0xf5024f97ff5fb256ULL, "Big5"_s, makeBig5(decodeInputBytes));
}

TEST(TextCodecBench, GB18030Decode)
{
    using namespace TextCodecBenchmark;
    measureDecode("GB18030Decode"_s, 0x6711816e46ebd305ULL, "GB18030"_s, makeGB18030(decodeInputBytes, 15));
}

TEST(TextCodecBench, GBKDecode)
{
    using namespace TextCodecBenchmark;
    measureDecode("GBKDecode"_s, 0x6ec98d5529eea54fULL, "GBK"_s, makeGB18030(decodeInputBytes, 0));
}

TEST(TextCodecBench, ShiftJISEncode)
{
    using namespace TextCodecBenchmark;
    auto strings = makeStrings(decodeToUnits("Shift_JIS"_s, makeShiftJIS(decodeInputBytes / 2)), encodeStringLength);
    measureEncode("ShiftJISEncode"_s, 0x3c85bf4ef4e6955cULL, "Shift_JIS"_s, strings);
}

TEST(TextCodecBench, EUCKREncode)
{
    using namespace TextCodecBenchmark;
    auto strings = makeStrings(decodeToUnits("EUC-KR"_s, makeEUCKR(decodeInputBytes / 2)), encodeStringLength);
    measureEncode("EUCKREncode"_s, 0x44e969fa2c6fb6c5ULL, "EUC-KR"_s, strings);
}

TEST(TextCodecBench, Big5Encode)
{
    using namespace TextCodecBenchmark;
    auto strings = makeStrings(decodeToUnits("Big5"_s, makeBig5(decodeInputBytes / 2)), encodeStringLength);
    measureEncode("Big5Encode"_s, 0x535ea4683cced89cULL, "Big5"_s, strings);
}

TEST(TextCodecBench, GB18030Encode)
{
    using namespace TextCodecBenchmark;
    auto strings = makeStrings(decodeToUnits("GB18030"_s, makeGB18030(decodeInputBytes / 2, 15)), encodeStringLength);
    measureEncode("GB18030Encode"_s, 0x2ddfafb9dc08716aULL, "GB18030"_s, strings);
}

// Seven-byte chunks, so a lead byte, an escape sequence, a GB18030 four-byte sequence or a state is split across
// calls about every second chunk.
TEST(TextCodecBench, CJKDecodeChunked)
{
    using namespace TextCodecBenchmark;
    struct Input {
        WTF::ASCIILiteral encoding;
        WTF::Vector<uint8_t> bytes;
    };
    WTF::Vector<Input> inputs;
    inputs.append({ "Shift_JIS"_s, makeShiftJIS(chunkedInputBytes) });
    inputs.append({ "EUC-JP"_s, makeEUCJP(chunkedInputBytes) });
    inputs.append({ "ISO-2022-JP"_s, makeISO2022JP(chunkedInputBytes) });
    inputs.append({ "EUC-KR"_s, makeEUCKR(chunkedInputBytes) });
    inputs.append({ "Big5"_s, makeBig5(chunkedInputBytes) });
    inputs.append({ "GB18030"_s, makeGB18030(chunkedInputBytes, 15) });
    size_t bytes = 0;
    for (auto& input : inputs)
        bytes += input.bytes.size();
    measure("CJKDecodeChunked"_s, 0x8da3aed32e51dd39ULL, bytes, [&](Digest* digest) {
        for (auto& input : inputs)
            decodeInChunks(digest, input.encoding, input.bytes.span(), DecodeOptions { .chunkBytes = smallChunkBytes });
    });
}

// Text a quarter of which the encoding lacks, through each of seven single-byte and CJK encodings and both
// handlings: the entity and the URL-encoded entity forms.
TEST(TextCodecBench, UnencodableEntities)
{
    using namespace TextCodecBenchmark;
    static constexpr std::array<WTF::ASCIILiteral, 7> encodings { "windows-1252"_s, "windows-1253"_s, "KOI8-U"_s, "Shift_JIS"_s, "EUC-KR"_s, "Big5"_s, "GB18030"_s };
    auto strings = makeStrings(makeUnencodableUnits(encodeInputUnits / 4), encodeStringLength);
    measure("UnencodableEntities"_s, 0x299200337ceb08c0ULL, totalLength(strings) * encodings.size() * 2, [&](Digest* digest) {
        for (auto encoding : encodings) {
            encodeStrings(digest, encoding, strings, PAL::UnencodableHandling::Entities);
            encodeStrings(digest, encoding, strings, PAL::UnencodableHandling::URLEncodedEntities);
        }
    });
}

// Encodings the registry maps to the replacement codec, which decodes anything to one U+FFFD and an error.
static constexpr std::array<WTF::ASCIILiteral, 6> replacementEncodings { "replacement"_s, "hz-gb-2312"_s, "iso-2022-cn"_s, "iso-2022-cn-ext"_s, "iso-2022-kr"_s, "csiso2022kr"_s };

// Documents of 0 to 64 bytes, as a page in one of those encodings is read by the decoder that stands for it.
TEST(TextCodecBench, ReplacementDecode)
{
    using namespace TextCodecBenchmark;
    Random random(0x5245504c414345ULL);
    WTF::Vector<WTF::Vector<uint8_t>> documents;
    for (size_t i = 0; i < 3072; ++i) {
        WTF::Vector<uint8_t> document;
        unsigned length = random.below(65);
        for (unsigned j = 0; j < length; ++j)
            document.append(static_cast<uint8_t>(random.below(256)));
        documents.append(WTF::move(document));
    }
    measure("ReplacementDecode"_s, 0xe7f172917c1e502eULL, totalBytes(documents), [&](Digest* digest) {
        for (size_t i = 0; i < documents.size(); ++i)
            decodeInChunks(digest, replacementEncodings[i % replacementEncodings.size()], documents[i].span(), DecodeOptions { .chunkBytes = 16 });
    });
}

// The replacement codec encodes as UTF-8, whatever the handling, from 8-bit and from 16-bit strings.
TEST(TextCodecBench, ReplacementEncode)
{
    using namespace TextCodecBenchmark;
    auto strings16 = makeStrings(makeUnencodableUnits(encodeInputUnits / 2), encodeStringLength);
    auto strings8 = makeStrings8(encodeInputUnits / 2, 0x5245504c454e43ULL, true);
    measure("ReplacementEncode"_s, 0x0ca1484999696409ULL, totalLength(strings16) + totalLength(strings8), [&](Digest* digest) {
        for (auto encoding : replacementEncodings) {
            encodeStrings(digest, encoding, strings16, PAL::UnencodableHandling::Entities);
            encodeStrings(digest, encoding, strings8, PAL::UnencodableHandling::URLEncodedEntities);
        }
    });
}

// windows-1252's all-ASCII 8-bit strings, which the encoder copies, and its 8-bit strings with characters from
// U+0080 up, which it searches.
TEST(TextCodecBench, Latin1EncodeASCII8)
{
    using namespace TextCodecBenchmark;
    auto strings = makeStrings8(encodeInputUnits, 0x4c3145415343ULL, false);
    measureEncode("Latin1EncodeASCII8"_s, 0xf2ee834989735349ULL, "windows-1252"_s, strings);
}

TEST(TextCodecBench, Latin1Encode8)
{
    using namespace TextCodecBenchmark;
    auto strings = makeStrings8(encodeInputUnits, 0x4c3145384254ULL, true);
    measureEncode("Latin1Encode8"_s, 0x61c84994400d2b40ULL, "windows-1252"_s, strings);
}

// x-user-defined and UTF-16BE encode, from 16-bit strings with unencodable characters among them (x-user-defined
// has lone surrogates to replace) and from 8-bit strings.
TEST(TextCodecBench, UserDefinedEncode)
{
    using namespace TextCodecBenchmark;
    auto strings16 = makeStrings(makeLatin1EncodeUnits(encodeInputUnits / 2), encodeStringLength);
    auto strings8 = makeStrings8(encodeInputUnits / 2, 0x5553454445454e43ULL, true);
    measure("UserDefinedEncode"_s, 0xf113d6572074e94cULL, totalLength(strings16) + totalLength(strings8), [&](Digest* digest) {
        encodeStrings(digest, "x-user-defined"_s, strings16, PAL::UnencodableHandling::Entities);
        encodeStrings(digest, "x-user-defined"_s, strings8, PAL::UnencodableHandling::Entities);
    });
}

TEST(TextCodecBench, UTF16BEEncode)
{
    using namespace TextCodecBenchmark;
    auto strings16 = makeStrings(makeUTF16Units(encodeInputUnits / 2, 0x5554463136424544ULL), encodeStringLength);
    auto strings8 = makeStrings8(encodeInputUnits / 2, 0x5554463136424538ULL, true);
    measure("UTF16BEEncode"_s, 0x1d6034341baa81c9ULL, totalLength(strings16) + totalLength(strings8), [&](Digest* digest) {
        encodeStrings(digest, "UTF-16BE"_s, strings16, PAL::UnencodableHandling::Entities);
        encodeStrings(digest, "UTF-16BE"_s, strings8, PAL::UnencodableHandling::Entities);
    });
}

// UTF-16 documents decoded by a new codec each, with the byte order mark stripped (a TextDecoder in stream mode, in
// chunks that split units, 1023 bytes) and without it (TextEncoding::decode, the document whole, 4096 bytes).
TEST(TextCodecBench, UTF16BOMDecode)
{
    using namespace TextCodecBenchmark;
    auto littleEndian = makeUTF16Documents(128, 4096, false);
    auto bigEndian = makeUTF16Documents(128, 4096, true);
    measure("UTF16BOMDecode"_s, 0x5ee6ffe0a034cd85ULL, 2 * (totalBytes(littleEndian) + totalBytes(bigEndian)), [&](Digest* digest) {
        decodeDocuments(digest, "UTF-16LE"_s, littleEndian, DecodeOptions { .chunkBytes = 1023, .stripByteOrderMark = true });
        decodeWhole(digest, "UTF-16LE"_s, littleEndian);
        decodeDocuments(digest, "UTF-16BE"_s, bigEndian, DecodeOptions { .chunkBytes = 1023, .stripByteOrderMark = true });
        decodeWhole(digest, "UTF-16BE"_s, bigEndian);
    });
}

TEST(TextCodecBench, EUCJPEncode)
{
    using namespace TextCodecBenchmark;
    auto strings = makeStrings(decodeToUnits("EUC-JP"_s, makeEUCJP(decodeInputBytes / 2)), encodeStringLength);
    measureEncode("EUCJPEncode"_s, 0xf90beb5f0db57cedULL, "EUC-JP"_s, strings);
}

TEST(TextCodecBench, ISO2022JPEncode)
{
    using namespace TextCodecBenchmark;
    auto strings = makeStrings(decodeToUnits("ISO-2022-JP"_s, makeISO2022JP(decodeInputBytes / 2)), encodeStringLength);
    measureEncode("ISO2022JPEncode"_s, 0x502fa380af4252a9ULL, "ISO-2022-JP"_s, strings);
}

TEST(TextCodecBench, GBKEncode)
{
    using namespace TextCodecBenchmark;
    auto strings = makeStrings(decodeToUnits("GBK"_s, makeGB18030(decodeInputBytes / 2, 0)), encodeStringLength);
    measureEncode("GBKEncode"_s, 0x8e11bbe25144a337ULL, "GBK"_s, strings);
}

// Each CJK decoder on damaged input: stray lead bytes and trail bytes, escapes that are not ISO-2022-JP's, four-byte
// sequences out of range, and a sequence cut off at the end. The sawError flag the decoder reports is cumulative over the 16 KiB chunks.
TEST(TextCodecBench, CJKDecodeErrors)
{
    using namespace TextCodecBenchmark;
    struct Input {
        WTF::ASCIILiteral encoding;
        WTF::Vector<uint8_t> bytes;
    };
    WTF::Vector<Input> inputs;
    inputs.append({ "Shift_JIS"_s, makeCorrupted(makeShiftJIS(chunkedInputBytes * 2), 0x4552520001ULL, 20) });
    inputs.append({ "EUC-JP"_s, makeCorrupted(makeEUCJP(chunkedInputBytes * 2), 0x4552520002ULL, 20) });
    inputs.append({ "ISO-2022-JP"_s, makeCorrupted(makeISO2022JP(chunkedInputBytes * 2), 0x4552520003ULL, 10) });
    inputs.append({ "EUC-KR"_s, makeCorrupted(makeEUCKR(chunkedInputBytes * 2), 0x4552520004ULL, 20) });
    inputs.append({ "Big5"_s, makeCorrupted(makeBig5(chunkedInputBytes * 2), 0x4552520005ULL, 20) });
    inputs.append({ "GB18030"_s, makeCorrupted(makeGB18030(chunkedInputBytes * 2, 15), 0x4552520006ULL, 20) });
    inputs.append({ "GBK"_s, makeCorrupted(makeGB18030(chunkedInputBytes * 2, 0), 0x4552520007ULL, 20) });
    size_t bytes = 0;
    for (auto& input : inputs)
        bytes += input.bytes.size();
    measure("CJKDecodeErrors"_s, 0x7df7cb8f89e7528bULL, bytes, [&](Digest* digest) {
        for (auto& input : inputs)
            decodeInChunks(digest, input.encoding, input.bytes.span(), DecodeOptions { });
    });
}

// stopOnError: documents of 1024 bytes, cut from damaged streams, each decoded by a new codec that stops at its first
// error, in 400-byte chunks. The CJK decoders and the single-byte ones stop, windows-1252 (and UTF-16) ignore it.
TEST(TextCodecBench, StopOnError)
{
    using namespace TextCodecBenchmark;
    constexpr size_t streamBytes = 128 * 1024;
    constexpr size_t documentBytes = 1024;
    struct Input {
        WTF::ASCIILiteral encoding;
        WTF::Vector<WTF::Vector<uint8_t>> documents;
    };
    WTF::Vector<Input> inputs;
    inputs.append({ "Shift_JIS"_s, makeDocuments(makeCorrupted(makeShiftJIS(streamBytes), 0x53544f5001ULL, 3), documentBytes) });
    inputs.append({ "EUC-JP"_s, makeDocuments(makeCorrupted(makeEUCJP(streamBytes), 0x53544f5002ULL, 3), documentBytes) });
    inputs.append({ "ISO-2022-JP"_s, makeDocuments(makeCorrupted(makeISO2022JP(streamBytes), 0x53544f5003ULL, 3), documentBytes) });
    inputs.append({ "EUC-KR"_s, makeDocuments(makeCorrupted(makeEUCKR(streamBytes), 0x53544f5004ULL, 3), documentBytes) });
    inputs.append({ "Big5"_s, makeDocuments(makeCorrupted(makeBig5(streamBytes), 0x53544f5005ULL, 3), documentBytes) });
    inputs.append({ "GB18030"_s, makeDocuments(makeCorrupted(makeGB18030(streamBytes, 15), 0x53544f5006ULL, 3), documentBytes) });
    inputs.append({ "GBK"_s, makeDocuments(makeCorrupted(makeGB18030(streamBytes, 0), 0x53544f5007ULL, 3), documentBytes) });
    inputs.append({ "windows-1253"_s, makeDocuments(makeCorrupted(makeGreek(streamBytes), 0x53544f5008ULL, 3), documentBytes) });
    inputs.append({ "ISO-8859-3"_s, makeDocuments(makeRandomBytes(streamBytes, 0x53544f5009ULL), documentBytes) });
    inputs.append({ "windows-1252"_s, makeDocuments(makeCorrupted(makeLatin1Western(streamBytes), 0x53544f500aULL, 3), documentBytes) });
    size_t bytes = 0;
    for (auto& input : inputs)
        bytes += totalBytes(input.documents);
    measure("StopOnError"_s, 0x0297eb364e89742cULL, bytes, [&](Digest* digest) {
        for (auto& input : inputs)
            decodeDocuments(digest, input.encoding, input.documents, DecodeOptions { .chunkBytes = 400, .stopOnError = true });
    });
}

// All eleven single-byte tables, decoded from 64 KiB of every byte value (the undefined bytes of a table decode to
// U+FFFD and set sawError), then each table's own decoded text encoded back, U+FFFD included.
TEST(TextCodecBench, SingleByteAllTables)
{
    using namespace TextCodecBenchmark;
    static constexpr std::array<WTF::ASCIILiteral, 11> encodings { "ISO-8859-3"_s, "ISO-8859-6"_s, "ISO-8859-7"_s, "ISO-8859-8"_s, "ISO-8859-8-I"_s, "windows-874"_s, "windows-1253"_s, "windows-1255"_s, "windows-1257"_s, "KOI8-U"_s, "IBM866"_s };
    struct Table {
        WTF::ASCIILiteral encoding;
        WTF::Vector<uint8_t> bytes;
        WTF::Vector<WTF::String> strings;
    };
    WTF::Vector<Table> tables;
    uint64_t seed = 0x414c4c5441424cULL;
    for (auto encoding : encodings) {
        auto bytes = makeRandomBytes(64 * 1024, seed++);
        auto strings = makeStrings(decodeToUnits(encoding, bytes), encodeStringLength);
        tables.append(Table { encoding, WTF::move(bytes), WTF::move(strings) });
    }
    size_t bytes = 0;
    for (auto& table : tables)
        bytes += table.bytes.size() + totalLength(table.strings);
    measure("SingleByteAllTables"_s, 0x028a12f79bdd22c6ULL, bytes, [&](Digest* digest) {
        for (auto& table : tables) {
            decodeInChunks(digest, table.encoding, table.bytes.span(), DecodeOptions { });
            encodeStrings(digest, table.encoding, table.strings, PAL::UnencodableHandling::Entities);
        }
    });
}

} // namespace TestWebKitAPI
