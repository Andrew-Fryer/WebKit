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

#include "Helpers/Test.h"
#include <JavaScriptCore/InitializeThreading.h>
#include <JavaScriptCore/Uint8Array.h>
#include <WebCore/BufferSource.h>
#include <WebCore/ExceptionOr.h>
#include <WebCore/ProcessWarming.h>
#include <WebCore/TextDecoder.h>
#include <WebCore/TextEncoderStreamEncoder.h>
#include <WebCore/TextResourceDecoder.h>
#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <pal/text/TextEncoding.h>
#include <wtf/ASCIICType.h>
#include <wtf/MonotonicTime.h>
#include <wtf/StdLibExtras.h>
#include <wtf/Vector.h>
#include <wtf/text/ASCIILiteral.h>
#include <wtf/text/StringBuilder.h>
#include <wtf/text/StringView.h>
#include <wtf/text/WTFString.h>

// Throughput of WebCore's TextResourceDecoder, one test per input shape. Every shape calls the production entry points
// only (TextResourceDecoder::create and createUTF8, decode, flush, decodeAndFlush, textFromUTF8 and
// contentTypeForMIMEType, and TextEncoderStreamEncoder's create, encode and flush), on inputs generated here from fixed
// seeds. Each document is decoded by a new decoder, in
// chunks the shape names, as a network response is.
//
// By default each test runs its pass once and checks the digest of every result (the code units, the width and the
// nullness of each decoded String, the decoder's encoding name and sawError flag after each call, the bytes each
// encode returns with their nullness) against the recorded value. With WEBKIT_RUN_BENCHMARKS set
// it then runs the pass for about two seconds and prints "<Shape>: <ms> ms <n> MB/s checksum=<digest>", the rate
// counting the bytes decoded, the characters encoded, or the characters of the MIME types. Nothing asserts on time.

namespace TestWebKitAPI {

namespace TextResourceDecoderBenchmark {

using Bytes = WTF::Vector<uint8_t>;
using ContentType = WebCore::TextResourceDecoder::ContentType;

static constexpr size_t chunkBytes = 4096;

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

    void addName(WTF::ASCIILiteral name)
    {
        add(name.length());
        for (auto character : name.span())
            add(static_cast<uint8_t>(character));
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
    JSC::initialize();
    WebCore::ProcessWarming::initializeNames();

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
    } while (elapsed < 2_s);
    SAFE_PRINTF("%s: %.1f ms %.2f MB/s checksum=%016llx\n", name, elapsed.milliseconds(),
        static_cast<double>(bytes) * passes / elapsed.microseconds(), static_cast<unsigned long long>(digest.value()));
}

// Generated bytes

enum class TextKind : uint8_t { Utf8, Latin1 };

static void appendLiteral(Bytes& data, WTF::ASCIILiteral literal)
{
    for (auto character : literal.span())
        data.append(static_cast<uint8_t>(character));
}

static void appendNumber(Bytes& data, unsigned number)
{
    std::array<uint8_t, 10> digits;
    size_t count = 0;
    do {
        digits[count++] = static_cast<uint8_t>('0' + number % 10);
        number /= 10;
    } while (number);
    while (count)
        data.append(digits[--count]);
}

static void appendUTF8(Bytes& data, char32_t codePoint)
{
    if (codePoint < 0x80)
        data.append(static_cast<uint8_t>(codePoint));
    else if (codePoint < 0x800) {
        data.append(static_cast<uint8_t>(0xC0 | (codePoint >> 6)));
        data.append(static_cast<uint8_t>(0x80 | (codePoint & 0x3F)));
    } else if (codePoint < 0x10000) {
        data.append(static_cast<uint8_t>(0xE0 | (codePoint >> 12)));
        data.append(static_cast<uint8_t>(0x80 | ((codePoint >> 6) & 0x3F)));
        data.append(static_cast<uint8_t>(0x80 | (codePoint & 0x3F)));
    } else {
        data.append(static_cast<uint8_t>(0xF0 | (codePoint >> 18)));
        data.append(static_cast<uint8_t>(0x80 | ((codePoint >> 12) & 0x3F)));
        data.append(static_cast<uint8_t>(0x80 | ((codePoint >> 6) & 0x3F)));
        data.append(static_cast<uint8_t>(0x80 | (codePoint & 0x3F)));
    }
}

// About count bytes of text: lowercase words, and some characters above ASCII (Latin-1 and windows-1252's
// punctuation as single bytes; Latin-1, Greek, ideographs and emoji as UTF-8).
static void appendText(Random& random, Bytes& data, size_t count, TextKind kind)
{
    size_t end = data.size() + count;
    while (data.size() < end) {
        unsigned choice = random.below(100);
        if (choice < 78)
            data.append(static_cast<uint8_t>('a' + random.below(26)));
        else if (choice < 90)
            data.append(' ');
        else if (choice < 95) {
            if (kind == TextKind::Latin1)
                data.append(static_cast<uint8_t>(0xE0 + random.below(0x20)));
            else
                appendUTF8(data, 0xE0 + random.below(0x20));
        } else if (choice < 97) {
            if (kind == TextKind::Latin1)
                data.append(static_cast<uint8_t>(0x91 + random.below(8)));
            else
                appendUTF8(data, 0x3B1 + random.below(0x19));
        } else if (choice < 99) {
            if (kind == TextKind::Latin1)
                data.append(static_cast<uint8_t>(0xC0 + random.below(0x20)));
            else
                appendUTF8(data, 0x4E00 + random.below(0x5200));
        } else {
            if (kind == TextKind::Latin1)
                data.append('.');
            else
                appendUTF8(data, 0x1F600 + random.below(0x50));
        }
    }
}

static void appendASCIIText(Random& random, Bytes& data, size_t count)
{
    for (size_t i = 0; i < count; ++i)
        data.append(static_cast<uint8_t>(random.percent(15) ? ' ' : 'a' + random.below(26)));
}

static void appendBOM(Bytes& data)
{
    data.append(0xEF);
    data.append(0xBB);
    data.append(0xBF);
}

// <!DOCTYPE html><html><head> with link tags up to padding bytes, then the meta (or none), the title and the body of
// paragraphs.
static Bytes makeHTMLDocument(Random& random, size_t headPadding, WTF::ASCIILiteral meta, size_t bodyBytes, TextKind kind)
{
    Bytes data;
    appendLiteral(data, "<!DOCTYPE html>\n<html>\n<head>\n"_s);
    size_t paddingEnd = data.size() + headPadding;
    for (unsigned i = 0; data.size() < paddingEnd; ++i) {
        appendLiteral(data, "<link rel=\"stylesheet\" href=\"/static/style-"_s);
        appendNumber(data, i);
        appendLiteral(data, ".css\">\n"_s);
    }
    appendLiteral(data, meta);
    appendLiteral(data, "<title>Benchmark</title>\n</head>\n<body>\n"_s);
    size_t end = data.size() + bodyBytes;
    while (data.size() < end) {
        appendLiteral(data, "<p>"_s);
        appendText(random, data, random.between(20, 200), kind);
        appendLiteral(data, "</p>\n"_s);
    }
    appendLiteral(data, "</body>\n</html>\n"_s);
    return data;
}

static Bytes makeXMLDocument(Random& random, WTF::ASCIILiteral declaration, size_t bodyBytes, TextKind kind)
{
    Bytes data;
    appendLiteral(data, declaration);
    appendLiteral(data, "\n<feed>\n"_s);
    size_t end = data.size() + bodyBytes;
    for (unsigned i = 0; data.size() < end; ++i) {
        appendLiteral(data, "<entry id=\""_s);
        appendNumber(data, i);
        appendLiteral(data, "\"><title>"_s);
        appendText(random, data, random.between(10, 40), kind);
        appendLiteral(data, "</title><summary>"_s);
        appendText(random, data, random.between(40, 200), kind);
        appendLiteral(data, "</summary></entry>\n"_s);
    }
    appendLiteral(data, "</feed>\n"_s);
    return data;
}

static Bytes makeCSSDocument(Random& random, WTF::ASCIILiteral charsetRule, size_t bytes, TextKind kind)
{
    static constexpr std::array<uint8_t, 16> hexDigits { '0', '1', '2', '3', '4', '5', '6', '7', '8', '9', 'a', 'b', 'c', 'd', 'e', 'f' };
    Bytes data;
    appendLiteral(data, charsetRule);
    size_t end = data.size() + bytes;
    for (unsigned i = 0; data.size() < end; ++i) {
        appendLiteral(data, ".c"_s);
        appendNumber(data, i);
        appendLiteral(data, " > a:hover { color: #"_s);
        for (unsigned j = 0; j < 6; ++j)
            data.append(hexDigits[random.below(16)]);
        appendLiteral(data, "; margin: "_s);
        appendNumber(data, random.below(64));
        appendLiteral(data, "px; content: \""_s);
        appendText(random, data, random.between(4, 24), kind);
        appendLiteral(data, "\"; }\n"_s);
    }
    return data;
}

// The UTF-8 text as UTF-16 bytes, with the byte order mark or without.
static Bytes toUTF16(const Bytes& utf8, bool bigEndian, bool withBOM)
{
    Bytes data;
    data.reserveInitialCapacity(utf8.size() * 2 + 2);
    auto put = [&](char16_t unit) {
        if (bigEndian) {
            data.append(static_cast<uint8_t>(unit >> 8));
            data.append(static_cast<uint8_t>(unit & 0xFF));
        } else {
            data.append(static_cast<uint8_t>(unit & 0xFF));
            data.append(static_cast<uint8_t>(unit >> 8));
        }
    };
    if (withBOM)
        put(0xFEFF);
    size_t i = 0;
    while (i < utf8.size()) {
        uint8_t lead = utf8[i];
        char32_t codePoint;
        size_t length;
        if (lead < 0x80) {
            codePoint = lead;
            length = 1;
        } else if (lead < 0xE0) {
            codePoint = lead & 0x1F;
            length = 2;
        } else if (lead < 0xF0) {
            codePoint = lead & 0x0F;
            length = 3;
        } else {
            codePoint = lead & 0x07;
            length = 4;
        }
        for (size_t j = 1; j < length && i + j < utf8.size(); ++j)
            codePoint = (codePoint << 6) | (utf8[i + j] & 0x3F);
        i += length;
        if (codePoint >= 0x10000) {
            codePoint -= 0x10000;
            put(static_cast<char16_t>(0xD800 + (codePoint >> 10)));
            put(static_cast<char16_t>(0xDC00 + (codePoint & 0x3FF)));
        } else
            put(static_cast<char16_t>(codePoint));
    }
    return data;
}

static void appendASCIIRun(Random& random, Bytes& data, unsigned maximum)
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

// Shift_JIS: kanji of JIS level 1 (lead 89-97), hiragana (82 9F-F1), katakana (83 40-96), half-width katakana
// (A1-DF), and ASCII runs.
static Bytes makeShiftJIS(size_t bytes, uint64_t seed)
{
    Random random(seed);
    Bytes data;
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

// EUC-JP: kanji (B0-CF, A1-FE), hiragana (A4), katakana (A5), half-width katakana (8E), and ASCII runs.
static Bytes makeEUCJP(size_t bytes, uint64_t seed)
{
    Random random(seed);
    Bytes data;
    data.reserveInitialCapacity(bytes + 8);
    while (data.size() < bytes) {
        unsigned characters = random.between(1, 12);
        for (unsigned i = 0; i < characters; ++i) {
            unsigned choice = random.below(100);
            if (choice < 60) {
                data.append(static_cast<uint8_t>(random.between(0xB0, 0xCF)));
                data.append(static_cast<uint8_t>(random.between(0xA1, 0xFE)));
            } else if (choice < 77) {
                data.append(0xA4);
                data.append(static_cast<uint8_t>(random.between(0xA1, 0xF3)));
            } else if (choice < 92) {
                data.append(0xA5);
                data.append(static_cast<uint8_t>(random.between(0xA1, 0xF6)));
            } else {
                data.append(0x8E);
                data.append(static_cast<uint8_t>(random.between(0xA1, 0xDF)));
            }
        }
        appendASCIIRun(random, data, 7);
    }
    return data;
}

// ISO-2022-JP: lines of ASCII, with runs in the JIS X 0208 state (ESC $ B), each ended by ESC ( B.
static Bytes makeISO2022JP(size_t bytes, uint64_t seed)
{
    Random random(seed);
    Bytes data;
    data.reserveInitialCapacity(bytes + 16);
    auto appendEscape = [&](uint8_t first, uint8_t second) {
        data.append(0x1B);
        data.append(first);
        data.append(second);
    };
    while (data.size() < bytes) {
        appendASCIIRun(random, data, 10);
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
        appendEscape('(', 'B');
    }
    return data;
}

// Decoding

// The chunk sizes of a document: the nth call takes sizes[n], the last size repeating, or all of them in turn when
// cycle is set.
struct Chunking {
    std::span<const size_t> sizes;
    bool cycle { false };

    size_t at(size_t index) const
    {
        if (cycle)
            return sizes[index % sizes.size()];
        return sizes[std::min(index, sizes.size() - 1)];
    }
};

static constexpr std::array<size_t, 1> wholeChunks { chunkBytes };
static constexpr std::array<size_t, 2> singleByteFirstChunks { 1, chunkBytes };
static constexpr std::array<size_t, 2> fiveByteFirstChunks { 5, chunkBytes };
static constexpr std::array<size_t, 1> lateMetaChunks { 300 };
static constexpr std::array<size_t, 3> tinyChunks { 1, 2, 3 };
static constexpr std::array<size_t, 1> detectorChunks { 1000 };

struct Document {
    Bytes bytes;
    Chunking chunking;
};

static size_t totalBytes(const WTF::Vector<Document>& documents)
{
    size_t total = 0;
    for (auto& document : documents)
        total += document.bytes.size();
    return total;
}

static void record(Digest* digest, const WebCore::TextResourceDecoder& decoder, const WTF::String& result)
{
    if (digest) {
        digest->addString(result);
        digest->addName(decoder.encoding().name());
        digest->add(decoder.sawError());
    } else
        resultSink = resultSink * 1000003u + result.length();
}

// The data in chunks, then a flush, through one decoder.
static void decodeInChunks(Digest* digest, WebCore::TextResourceDecoder& decoder, std::span<const uint8_t> data, const Chunking& chunking)
{
    size_t offset = 0;
    for (size_t index = 0; offset < data.size(); ++index) {
        size_t count = std::min(chunking.at(index), data.size() - offset);
        record(digest, decoder, decoder.decode(data.subspan(offset, count)));
        offset += count;
    }
    record(digest, decoder, decoder.flush());
}

static WTF::Ref<WebCore::TextResourceDecoder> makeDecoder(ContentType contentType, WTF::ASCIILiteral defaultEncoding, bool usesEncodingDetector = false)
{
    return WebCore::TextResourceDecoder::create(contentType, PAL::TextEncoding { defaultEncoding }, usesEncodingDetector);
}

static void decodeDocuments(Digest* digest, const WTF::Vector<Document>& documents, ContentType contentType, WTF::ASCIILiteral defaultEncoding, bool usesEncodingDetector = false)
{
    for (auto& document : documents) {
        auto decoder = makeDecoder(contentType, defaultEncoding, usesEncodingDetector);
        decodeInChunks(digest, decoder, document.bytes.span(), document.chunking);
    }
}

template<typename Pass>
static void measureDocuments(WTF::ASCIILiteral name, uint64_t expectedChecksum, const WTF::Vector<Document>& documents, Pass&& pass)
{
    measure(name, expectedChecksum, totalBytes(documents), pass);
}

static Chunking whole()
{
    return Chunking { std::span<const size_t> { wholeChunks } };
}

} // namespace TextResourceDecoderBenchmark

// The first test of the file, so a run of this suite alone starts after nothing: it measures the process.
TEST(TextResourceDecoderBench, StartUp)
{
}

// HTML in UTF-8, the meta charset in the first 512 bytes (half of the documents with the http-equiv form), in 4 KB chunks.
TEST(TextResourceDecoderBench, HTMLUTF8MetaEarly)
{
    using namespace TextResourceDecoderBenchmark;
    Random random(0x48544d4c55544638ULL);
    WTF::Vector<Document> documents;
    for (size_t i = 0; i < 32; ++i) {
        auto meta = i % 2 ? "<meta http-equiv=\"Content-Type\" content=\"text/html; charset=UTF-8\">\n"_s : "<meta charset=\"utf-8\">\n"_s;
        documents.append(Document { makeHTMLDocument(random, 160, meta, 32 * 1024, TextKind::Utf8), whole() });
    }
    measureDocuments("HTMLUTF8MetaEarly"_s, 0x478a92b3daf3ff87ULL, documents, [&](Digest* digest) {
        decodeDocuments(digest, documents, ContentType::HTML, "windows-1252"_s);
    });
}

// HTML in Latin-1 whose meta follows 1,100 bytes of link tags, in 300-byte chunks: the head is buffered and the
// decoder's head check runs over each chunk until the meta arrives, and the text then decodes as windows-1252.
TEST(TextResourceDecoderBench, HTMLLatin1MetaLate)
{
    using namespace TextResourceDecoderBenchmark;
    Random random(0x48544d4c4c415445ULL);
    WTF::Vector<Document> documents;
    for (size_t i = 0; i < 64; ++i) {
        auto meta = i % 2 ? "<meta http-equiv=\"Content-Type\" content=\"text/html; charset=iso-8859-1\">\n"_s : "<meta charset=\"windows-1252\">\n"_s;
        documents.append(Document { makeHTMLDocument(random, 1100, meta, 16 * 1024, TextKind::Latin1), Chunking { std::span<const size_t> { lateMetaChunks } } });
    }
    measureDocuments("HTMLLatin1MetaLate"_s, 0xf15589a3554e6ddaULL, documents, [&](Digest* digest) {
        decodeDocuments(digest, documents, ContentType::HTML, "UTF-8"_s);
    });
}

// HTML with no declaration anywhere: the prescan runs through the head and 1,024 characters of the body, then gives up
// and the default encoding decodes.
TEST(TextResourceDecoderBench, HTMLNoDeclaration)
{
    using namespace TextResourceDecoderBenchmark;
    Random random(0x48544d4c4e4f4445ULL);
    WTF::Vector<Document> documents;
    for (size_t i = 0; i < 64; ++i)
        documents.append(Document { makeHTMLDocument(random, 300, ""_s, 16 * 1024, TextKind::Latin1), whole() });
    measureDocuments("HTMLNoDeclaration"_s, 0xbd96d5f4a859bd9eULL, documents, [&](Digest* digest) {
        decodeDocuments(digest, documents, ContentType::HTML, "windows-1252"_s);
    });
}

// A UTF-8 byte order mark before the HTML (and a meta that disagrees): every other document is cut so its first chunk
// is one byte, and the decoder buffers until it has seen three.
TEST(TextResourceDecoderBench, HTMLBOMUTF8)
{
    using namespace TextResourceDecoderBenchmark;
    Random random(0x48544d4c424f4d38ULL);
    WTF::Vector<Document> documents;
    for (size_t i = 0; i < 64; ++i) {
        Bytes bytes;
        appendBOM(bytes);
        bytes.appendVector(makeHTMLDocument(random, 300, "<meta charset=\"windows-1252\">\n"_s, 16 * 1024, TextKind::Utf8));
        documents.append(Document { WTF::move(bytes), i % 2 ? Chunking { std::span<const size_t> { singleByteFirstChunks } } : whole() });
    }
    measureDocuments("HTMLBOMUTF8"_s, 0xa7bd334b34bddb7dULL, documents, [&](Digest* digest) {
        decodeDocuments(digest, documents, ContentType::HTML, "windows-1252"_s);
    });
}

// A UTF-16LE byte order mark before the HTML (every fourth document big-endian, FE FF), in 4 KB chunks.
TEST(TextResourceDecoderBench, HTMLBOMUTF16LE)
{
    using namespace TextResourceDecoderBenchmark;
    Random random(0x48544d4c42304d31ULL);
    WTF::Vector<Document> documents;
    for (size_t i = 0; i < 32; ++i) {
        auto utf8 = makeHTMLDocument(random, 300, "<meta charset=\"windows-1252\">\n"_s, 16 * 1024, TextKind::Utf8);
        documents.append(Document { toUTF16(utf8, i % 4 == 3, true), whole() });
    }
    measureDocuments("HTMLBOMUTF16LE"_s, 0xd35229f8461f64e8ULL, documents, [&](Digest* digest) {
        decodeDocuments(digest, documents, ContentType::HTML, "windows-1252"_s);
    });
}

// XML with a declaration naming UTF-8, ISO-8859-1 or windows-1252, in 4 KB chunks, decoded as XML (an error stops).
TEST(TextResourceDecoderBench, XMLDeclaration)
{
    using namespace TextResourceDecoderBenchmark;
    Random random(0x584d4c4445434c31ULL);
    WTF::Vector<Document> documents;
    for (size_t i = 0; i < 48; ++i) {
        switch (i % 3) {
        case 0:
            documents.append(Document { makeXMLDocument(random, "<?xml version=\"1.0\" encoding=\"UTF-8\"?>"_s, 24 * 1024, TextKind::Utf8), whole() });
            break;
        case 1:
            documents.append(Document { makeXMLDocument(random, "<?xml version=\"1.0\" encoding=\"ISO-8859-1\"?>"_s, 24 * 1024, TextKind::Latin1), whole() });
            break;
        default:
            documents.append(Document { makeXMLDocument(random, "<?xml  version='1.0'  encoding='windows-1252' standalone='yes'?>"_s, 24 * 1024, TextKind::Latin1), whole() });
            break;
        }
    }
    measureDocuments("XMLDeclaration"_s, 0x36340a0a7a706fa2ULL, documents, [&](Digest* digest) {
        decodeDocuments(digest, documents, ContentType::XML, "UTF-8"_s);
    });
}

// XML in UTF-16 with no byte order mark, little- and big-endian in turn: the decoder takes the encoding from the
// bytes of "<?xml".
TEST(TextResourceDecoderBench, XMLUTF16NoBOM)
{
    using namespace TextResourceDecoderBenchmark;
    Random random(0x584d4c5554463136ULL);
    WTF::Vector<Document> documents;
    for (size_t i = 0; i < 32; ++i) {
        auto utf8 = makeXMLDocument(random, "<?xml version=\"1.0\"?>"_s, 16 * 1024, TextKind::Utf8);
        documents.append(Document { toUTF16(utf8, i % 2, false), whole() });
    }
    measureDocuments("XMLUTF16NoBOM"_s, 0x142d683c92a21b71ULL, documents, [&](Digest* digest) {
        decodeDocuments(digest, documents, ContentType::XML, "UTF-8"_s);
    });
}

// Style sheets that begin with @charset (windows-1252 and utf-8; one in eight names no encoding), a third cut so the
// first chunk is shorter than the 13 bytes the rule needs.
TEST(TextResourceDecoderBench, CSSCharset)
{
    using namespace TextResourceDecoderBenchmark;
    Random random(0x4353534348415253ULL);
    WTF::Vector<Document> documents;
    for (size_t i = 0; i < 32; ++i) {
        Chunking chunking = !(i % 3) ? Chunking { std::span<const size_t> { fiveByteFirstChunks } } : whole();
        if (i % 8 == 7)
            documents.append(Document { makeCSSDocument(random, "@charset \"no-such-encoding\";\n"_s, 16 * 1024, TextKind::Latin1), chunking });
        else if (i % 2)
            documents.append(Document { makeCSSDocument(random, "@charset \"utf-8\";\n"_s, 16 * 1024, TextKind::Utf8), chunking });
        else
            documents.append(Document { makeCSSDocument(random, "@charset \"windows-1252\";\n"_s, 16 * 1024, TextKind::Latin1), chunking });
    }
    measureDocuments("CSSCharset"_s, 0x3c5fc877aa43b5cbULL, documents, [&](Digest* digest) {
        decodeDocuments(digest, documents, ContentType::CSS, "windows-1252"_s);
    });
}

TEST(TextResourceDecoderBench, CSSNoCharset)
{
    using namespace TextResourceDecoderBenchmark;
    Random random(0x4353534e4f434853ULL);
    WTF::Vector<Document> documents;
    for (size_t i = 0; i < 32; ++i) {
        Chunking chunking = !(i % 3) ? Chunking { std::span<const size_t> { fiveByteFirstChunks } } : whole();
        documents.append(Document { makeCSSDocument(random, ""_s, 16 * 1024, TextKind::Latin1), chunking });
    }
    measureDocuments("CSSNoCharset"_s, 0x44e823187204d23aULL, documents, [&](Digest* digest) {
        decodeDocuments(digest, documents, ContentType::CSS, "windows-1252"_s);
    });
}

// Plain text in chunks of one, two and three bytes, in turn: windows-1252 and UTF-8 documents (a quarter of the
// latter with a byte order mark), the per-call cost of decode.
TEST(TextResourceDecoderBench, PlainTextSmallChunks)
{
    using namespace TextResourceDecoderBenchmark;
    Random random(0x504c41494e544558ULL);
    WTF::Vector<Document> latin1;
    WTF::Vector<Document> utf8;
    Chunking chunking { std::span<const size_t> { tinyChunks }, true };
    for (size_t i = 0; i < 16; ++i) {
        Bytes bytes;
        appendText(random, bytes, 8 * 1024, TextKind::Latin1);
        latin1.append(Document { WTF::move(bytes), chunking });
        Bytes utf8Bytes;
        if (!(i % 4))
            appendBOM(utf8Bytes);
        appendText(random, utf8Bytes, 8 * 1024, TextKind::Utf8);
        utf8.append(Document { WTF::move(utf8Bytes), chunking });
    }
    measure("PlainTextSmallChunks"_s, 0x5dd962b17d1d70e3ULL, totalBytes(latin1) + totalBytes(utf8), [&](Digest* digest) {
        decodeDocuments(digest, latin1, ContentType::PlainText, "windows-1252"_s);
        decodeDocuments(digest, utf8, ContentType::PlainText, "UTF-8"_s);
    });
}

namespace TextResourceDecoderBenchmark {

// Plain text in a Japanese encoding, decoded with the encoding detector on and a different Japanese encoding as the
// default, so the detector's guess changes the decoder's: odd documents begin with 600 bytes of ASCII, where the guess
// is still undecided and is made again on the next chunk.
static void measureJapaneseDetect(WTF::ASCIILiteral name, uint64_t expectedChecksum, WTF::ASCIILiteral defaultEncoding, uint64_t seed, Bytes (*make)(size_t, uint64_t))
{
    Random random(seed);
    WTF::Vector<Document> documents;
    for (size_t i = 0; i < 32; ++i) {
        Bytes bytes;
        if (i % 2)
            appendASCIIText(random, bytes, 600);
        bytes.appendVector(make(8 * 1024, seed + i));
        documents.append(Document { WTF::move(bytes), Chunking { std::span<const size_t> { detectorChunks } } });
    }
    measureDocuments(name, expectedChecksum, documents, [&](Digest* digest) {
        decodeDocuments(digest, documents, ContentType::PlainText, defaultEncoding, true);
    });
}

} // namespace TextResourceDecoderBenchmark

TEST(TextResourceDecoderBench, JapaneseDetectShiftJIS)
{
    using namespace TextResourceDecoderBenchmark;
    measureJapaneseDetect("JapaneseDetectShiftJIS"_s, 0x5c361b6c4e11ac51ULL, "EUC-JP"_s, 0x4a44534a49530000ULL, makeShiftJIS);
}

TEST(TextResourceDecoderBench, JapaneseDetectEUC)
{
    using namespace TextResourceDecoderBenchmark;
    measureJapaneseDetect("JapaneseDetectEUC"_s, 0xad0cb61d6fe4b8cdULL, "Shift_JIS"_s, 0x4a44455543000000ULL, makeEUCJP);
}

TEST(TextResourceDecoderBench, JapaneseDetectISO2022JP)
{
    using namespace TextResourceDecoderBenchmark;
    measureJapaneseDetect("JapaneseDetectISO2022JP"_s, 0x3c1ac1f3ca3d9332ULL, "Shift_JIS"_s, 0x4a44494f32303232ULL, makeISO2022JP);
}

// 4,096 decoders, each made, given 100 bytes and flushed by decodeAndFlush (and every fifth by createUTF8): the
// per-call overhead of the decoder, a stand-in for fetch's text() and JSON, push messages and the like.
TEST(TextResourceDecoderBench, DecodeAndFlushSmall)
{
    using namespace TextResourceDecoderBenchmark;
    Random random(0x4441464c55534800ULL);
    constexpr size_t count = 4096;
    constexpr size_t payloadBytes = 100;
    WTF::Vector<Bytes> payloads;
    for (size_t i = 0; i < count; ++i) {
        Bytes bytes;
        appendText(random, bytes, payloadBytes, i % 4 == 3 ? TextKind::Latin1 : TextKind::Utf8);
        bytes.shrink(payloadBytes);
        payloads.append(WTF::move(bytes));
    }
    measure("DecodeAndFlushSmall"_s, 0x0c181ef2ed27a498ULL, count * payloadBytes, [&](Digest* digest) {
        for (size_t i = 0; i < count; ++i) {
            WTF::Ref<WebCore::TextResourceDecoder> decoder = [&] -> WTF::Ref<WebCore::TextResourceDecoder> {
                switch (i % 5) {
                case 0:
                    return makeDecoder(ContentType::PlainText, "windows-1252"_s);
                case 1:
                    return makeDecoder(ContentType::HTML, "windows-1252"_s);
                case 2:
                    return WebCore::TextResourceDecoder::createUTF8();
                case 3:
                    return makeDecoder(ContentType::XML, "UTF-8"_s);
                default:
                    return makeDecoder(ContentType::CSS, "windows-1252"_s);
                }
            }();
            record(digest, decoder, decoder->decodeAndFlush(payloads[i].span()));
        }
    });
}

// textFromUTF8 over 8,192 payloads of 8 to 200 bytes: ASCII with some multi-byte characters, a byte order mark on
// every 32nd, an invalid byte in every 16th.
TEST(TextResourceDecoderBench, TextFromUTF8Small)
{
    using namespace TextResourceDecoderBenchmark;
    Random random(0x5446555446380000ULL);
    WTF::Vector<Bytes> payloads;
    size_t total = 0;
    for (size_t i = 0; i < 8192; ++i) {
        Bytes bytes;
        if (!(i % 32))
            appendBOM(bytes);
        appendText(random, bytes, random.between(8, 200), TextKind::Utf8);
        if (i % 16 == 5)
            bytes.append(i % 32 == 5 ? 0xFF : 0xC0);
        total += bytes.size();
        payloads.append(WTF::move(bytes));
    }
    measure("TextFromUTF8Small"_s, 0x8f64b066b33c625bULL, total, [&](Digest* digest) {
        for (auto& payload : payloads) {
            auto result = WebCore::TextResourceDecoder::textFromUTF8(payload.span());
            if (digest)
                digest->addString(result);
            else
                resultSink = resultSink * 1000003u + result.length();
        }
    });
}

// The decoder kind of each MIME type of a list that has the ones the function names and many it does not, 16,384 calls
// to a pass.
TEST(TextResourceDecoderBench, ContentTypeForMIMEType)
{
    using namespace TextResourceDecoderBenchmark;
    static constexpr std::array<WTF::ASCIILiteral, 32> names {
        "text/css"_s, "text/html"_s, "text/xml"_s, "text/xsl"_s, "text/plain"_s, "text/javascript"_s, "text/csv"_s,
        "text/vnd.wap.wml"_s, "text/x-vcard"_s, "application/xml"_s, "application/xhtml+xml"_s, "application/rss+xml"_s,
        "application/atom+xml"_s, "application/mathml+xml"_s, "application/vnd.example+xml"_s, "application/json"_s,
        "application/javascript"_s, "application/octet-stream"_s, "application/pdf"_s, "application/x-www-form-urlencoded"_s,
        "application/xml-dtd"_s, "image/svg+xml"_s, "image/png"_s, "image/jpeg"_s, "audio/mpeg"_s, "video/mp4"_s,
        "multipart/form-data"_s, "model/vnd.example+xml"_s, "font/woff2"_s, "x-unknown/x-unknown"_s, "xml"_s, "text/htm"_s
    };
    constexpr size_t calls = 16384;
    WTF::Vector<WTF::String> types;
    size_t characters = 0;
    for (auto name : names) {
        types.append(name);
        characters += name.length();
    }
    measure("ContentTypeForMIMEType"_s, 0x367647221da27b25ULL, characters * (calls / names.size()), [&](Digest* digest) {
        for (size_t i = 0; i < calls; ++i) {
            auto contentType = WebCore::TextResourceDecoder::contentTypeForMIMEType(types[i % types.size()]);
            if (digest)
                digest->add(static_cast<uint8_t>(contentType));
            else
                resultSink = resultSink * 1000003u + static_cast<uint8_t>(contentType);
        }
    });
}

namespace TextResourceDecoderBenchmark {

// BMP text (ASCII, Latin-1, ideographs) in which about one character in twenty is a surrogate pair, one in a hundred
// a lone lead and one in a hundred a lone trail.
static WTF::Vector<char16_t> makeUTF16Units(size_t units, uint64_t seed)
{
    Random random(seed);
    WTF::Vector<char16_t> text;
    text.reserveInitialCapacity(units);
    while (text.size() < units) {
        unsigned choice = random.below(100);
        if (choice < 60)
            text.append(static_cast<char16_t>(0x20 + random.below(0x5F)));
        else if (choice < 70)
            text.append(static_cast<char16_t>(0xA0 + random.below(0x60)));
        else if (choice < 93)
            text.append(static_cast<char16_t>(0x4E00 + random.below(0x5200)));
        else if (choice < 98) {
            if (text.size() + 2 <= units) {
                char32_t codePoint = 0x1F600 + random.below(0x100);
                text.append(static_cast<char16_t>(0xD800 + ((codePoint - 0x10000) >> 10)));
                text.append(static_cast<char16_t>(0xDC00 + ((codePoint - 0x10000) & 0x3FF)));
            }
        } else if (choice < 99)
            text.append(static_cast<char16_t>(0xD800 + random.below(0x400)));
        else
            text.append(static_cast<char16_t>(0xDC00 + random.below(0x400)));
    }
    return text;
}

} // namespace TextResourceDecoderBenchmark

// The DOM's TextEncoderStream: strings of 1 to 255 characters (in turn) encoded one after another by one encoder per
// stream, so a pair is split between chunks about every second chunk and a held lead surrogate is followed by a
// trail, by another lead, by a character or by the flush. Four streams of 16-bit strings and two of 8-bit ones.
TEST(TextResourceDecoderBench, TextEncoderStreamChunks)
{
    using namespace TextResourceDecoderBenchmark;
    static constexpr std::array<size_t, 8> lengths { 1, 2, 3, 5, 8, 13, 64, 255 };
    constexpr size_t streamUnits = 32 * 1024;
    WTF::Vector<WTF::Vector<WTF::String>> streams;
    size_t characters = 0;
    for (size_t i = 0; i < 4; ++i) {
        auto units = makeUTF16Units(streamUnits, 0x454e435354524d00ULL + i);
        WTF::Vector<WTF::String> chunks;
        size_t offset = 0;
        for (size_t n = i; offset < units.size(); ++n) {
            size_t count = std::min(lengths[n % lengths.size()], units.size() - offset);
            chunks.append(WTF::String { units.span().subspan(offset, count) });
            offset += count;
        }
        characters += units.size();
        streams.append(WTF::move(chunks));
    }
    Random random(0x454e43384249544cULL);
    for (size_t i = 0; i < 2; ++i) {
        WTF::Vector<Latin1Character> text;
        for (size_t j = 0; j < streamUnits; ++j)
            text.append(static_cast<Latin1Character>(random.percent(25) ? 0x80 + random.below(0x80) : 0x20 + random.below(0x5F)));
        WTF::Vector<WTF::String> chunks;
        size_t offset = 0;
        for (size_t n = i; offset < text.size(); ++n) {
            size_t count = std::min(lengths[n % lengths.size()], text.size() - offset);
            chunks.append(WTF::String { text.span().subspan(offset, count) });
            offset += count;
        }
        characters += text.size();
        streams.append(WTF::move(chunks));
    }
    measure("TextEncoderStreamChunks"_s, 0xa5b4286ce3d67660ULL, characters, [&](Digest* digest) {
        auto recordBytes = [&](const RefPtr<JSC::Uint8Array>& result) {
            if (digest) {
                digest->add(!!result);
                if (result)
                    digest->addBytes(result->span());
            } else
                resultSink = resultSink * 1000003u + (result ? result->byteLength() : 0);
        };
        for (auto& chunks : streams) {
            auto encoder = WebCore::TextEncoderStreamEncoder::create();
            for (auto& chunk : chunks)
                recordBytes(encoder->encode(chunk));
            recordBytes(encoder->flush());
        }
    });
}

namespace TextResourceDecoderBenchmark {

// The text-encoding pipeline below TextResourceDecoder, through PAL::TextEncoding's constructors, decode and encode,
// WebCore's TextDecoder, and the decoder's meta prescan. The corpora are generated from fixed seeds; the bytes a
// decode shape reads are what TextEncoding::encode returns for generated text, made once before the first pass.

static void recordEncoding(Digest* digest, const PAL::TextEncoding& encoding)
{
    if (digest) {
        digest->add(encoding.isValid());
        digest->addName(encoding.name());
        if (encoding.isValid())
            digest->addName(encoding.domName());
    } else
        resultSink = resultSink * 1000003u + (encoding.isValid() ? encoding.name().length() : 0);
}

static void recordDecoded(Digest* digest, const WTF::String& result, bool sawError)
{
    if (digest) {
        digest->addString(result);
        digest->add(sawError);
    } else
        resultSink = resultSink * 1000003u + result.length() + sawError;
}

static void recordBytes(Digest* digest, const Bytes& bytes)
{
    if (digest)
        digest->addBytes(bytes.span());
    else
        resultSink = resultSink * 1000003u + bytes.size();
}

static void recordDOMResult(Digest* digest, const WebCore::ExceptionOr<WTF::String>& result)
{
    if (result.hasException()) {
        if (digest) {
            digest->add(1);
            digest->add(static_cast<uint8_t>(result.exception().code()));
        } else
            resultSink = resultSink * 1000003u + 1;
        return;
    }
    if (digest) {
        digest->add(0);
        digest->addString(result.returnValue());
    } else
        resultSink = resultSink * 1000003u + result.returnValue().length();
}

// The names a lookup is given

static WTF::String caseVariant(WTF::ASCIILiteral name, bool allUpper)
{
    WTF::Vector<Latin1Character> characters;
    for (auto character : name.span()) {
        bool upper = allUpper || !(characters.size() % 2);
        characters.append(static_cast<Latin1Character>(upper ? WTF::toASCIIUpper(character) : WTF::toASCIILower(character)));
    }
    return WTF::String { characters.span() };
}

static constexpr auto labels = std::to_array<WTF::ASCIILiteral>({
    "utf-8"_s, "utf8"_s, "unicode-1-1-utf-8"_s, "utf-16le"_s, "utf-16"_s, "ucs-2"_s, "utf-16be"_s, "iso-8859-1"_s,
    "latin1"_s, "l1"_s, "ascii"_s, "us-ascii"_s, "windows-1252"_s, "cp1252"_s, "x-cp1252"_s, "iso-8859-2"_s, "latin2"_s,
    "iso-8859-7"_s, "greek"_s, "windows-1251"_s, "cp1251"_s, "koi8-r"_s, "koi8-u"_s, "cyrillic"_s, "iso-8859-15"_s,
    "windows-1250"_s, "windows-1253"_s, "windows-1254"_s, "windows-1255"_s, "windows-1256"_s, "windows-1257"_s,
    "windows-1258"_s, "macintosh"_s, "x-mac-roman"_s, "ibm866"_s, "shift_jis"_s, "sjis"_s, "ms_kanji"_s, "x-sjis"_s,
    "windows-31j"_s, "euc-jp"_s, "iso-2022-jp"_s, "csiso2022jp"_s, "euc-kr"_s, "ks_c_5601-1987"_s, "korean"_s, "big5"_s,
    "big5-hkscs"_s, "cn-big5"_s, "gbk"_s, "gb2312"_s, "chinese"_s, "gb18030"_s, "x-user-defined"_s, "replacement"_s,
    "iso-2022-kr"_s, "hz-gb-2312"_s, "iso-2022-cn"_s, "windows-874"_s, "tis-620"_s, "iso-8859-8-i"_s, "logical"_s,
    "visual"_s, "x-mac-cyrillic"_s, "iso-8859-3"_s, "iso-8859-4"_s, "iso-8859-5"_s, "iso-8859-6"_s, "iso-8859-8"_s
});

static constexpr auto canonicalNames = std::to_array<WTF::ASCIILiteral>({
    "UTF-8"_s, "UTF-16LE"_s, "UTF-16BE"_s, "windows-1252"_s, "ISO-8859-2"_s, "ISO-8859-7"_s, "ISO-8859-15"_s,
    "windows-1251"_s, "windows-1250"_s, "KOI8-R"_s, "KOI8-U"_s, "IBM866"_s, "macintosh"_s, "Shift_JIS"_s, "EUC-JP"_s,
    "ISO-2022-JP"_s, "EUC-KR"_s, "Big5"_s, "Big5-HKSCS"_s, "GBK"_s, "GB18030"_s, "x-user-defined"_s, "replacement"_s,
    "windows-874"_s, "x-mac-cyrillic"_s
});

// Names the web's table has none of: some ICU and Mac converter names a miss falls back to, invented names, empty and
// padded ones.
static constexpr auto missNames = std::to_array<WTF::ASCIILiteral>({
    "no-such-encoding"_s, "utf-9"_s, "windows-9999"_s, "iso-8859-99"_s, "x-unknown"_s, "ibm-437"_s, "ibm-850_P100-1995"_s,
    "ibm-1252_P100-2000"_s, "cp437"_s, "cp850"_s, "IBM037"_s, "ebcdic-cp-us"_s, "csIBM500"_s, "x-mac-turkish"_s,
    "x-mac-greek"_s, "macCyrillic"_s, "hp-roman8"_s, "x-iscii-de"_s, "scsu"_s, "bocu-1"_s, "utf-7"_s, "utf-32"_s,
    "UTF-32BE"_s, "UTF-32LE"_s, "x-UTF-16LE-BOM"_s, "ibm-5348_P100-1997"_s, "windows-936-2000"_s, "x-windows-949"_s,
    "MS936"_s, "ISO_8859-1:1987"_s, ""_s, "   "_s, "utf 8"_s, "utf-8 "_s, " utf-8"_s, "UTF-8\t"_s, "-"_s, "utf-"_s,
    "x-this-is-a-very-long-name-no-registry-has-and-it-goes-on-and-on-for-a-while-longer-than-the-rest"_s, "iso-8859-"_s
});

static size_t totalCharacters(const WTF::Vector<WTF::String>& names)
{
    size_t total = 0;
    for (auto& name : names)
        total += name.length();
    return total;
}

// Text in a repertoire

enum class Repertoire : uint8_t { Western, Greek, Cyrillic, Japanese, Korean, Chinese, UserDefined };

static WTF::Vector<char16_t> makeRepertoireUnits(size_t count, uint64_t seed, Repertoire repertoire)
{
    Random random(seed);
    WTF::Vector<char16_t> text;
    text.reserveInitialCapacity(count + 2);
    while (text.size() < count) {
        unsigned choice = random.below(1000);
        if (choice < 4) {
            char32_t codePoint = 0x1F600 + random.below(0x50);
            text.append(static_cast<char16_t>(0xD800 + ((codePoint - 0x10000) >> 10)));
            text.append(static_cast<char16_t>(0xDC00 + ((codePoint - 0x10000) & 0x3FF)));
        } else if (choice < 5)
            text.append(static_cast<char16_t>(0xD800 + random.below(0x800)));
        else if (choice < 10)
            text.append(static_cast<char16_t>(0x0600 + random.below(0x60)));
        else if (choice < 450 || (repertoire == Repertoire::UserDefined && choice < 600))
            text.append(static_cast<char16_t>(random.percent(18) ? ' ' : 0x21 + random.below(0x5E)));
        else {
            switch (repertoire) {
            case Repertoire::Western:
                text.append(static_cast<char16_t>(random.percent(15) ? 0x2013 + random.below(0x10) : 0xA0 + random.below(0x60)));
                break;
            case Repertoire::Greek:
                text.append(static_cast<char16_t>(0x391 + random.below(0x39)));
                break;
            case Repertoire::Cyrillic:
                text.append(static_cast<char16_t>(0x410 + random.below(0x40)));
                break;
            case Repertoire::Japanese:
                if (random.percent(30))
                    text.append(static_cast<char16_t>(0x3041 + random.below(0x56)));
                else if (random.percent(20))
                    text.append(static_cast<char16_t>(0x30A1 + random.below(0x56)));
                else
                    text.append(static_cast<char16_t>(0x4E00 + random.below(0x1000)));
                break;
            case Repertoire::Korean:
                text.append(static_cast<char16_t>(random.percent(90) ? 0xAC00 + random.below(0x2BA4) : 0x4E00 + random.below(0x800)));
                break;
            case Repertoire::Chinese:
                text.append(static_cast<char16_t>(0x4E00 + random.below(0x2000)));
                break;
            case Repertoire::UserDefined:
                text.append(static_cast<char16_t>(0xF780 + random.below(0x80)));
                break;
            }
        }
    }
    text.shrink(count);
    return text;
}

// A lone high surrogate the cut above leaves at the end is a legitimate edge, so it stays.
static Bytes encodeUnits(WTF::ASCIILiteral name, std::span<const char16_t> units, PAL::UnencodableHandling handling = PAL::UnencodableHandling::Entities)
{
    return PAL::TextEncoding { name }.encode(WTF::StringView { units }, handling);
}

struct EncodingCase {
    WTF::ASCIILiteral name;
    Repertoire repertoire;
    uint64_t seed;
};

static constexpr auto encodingCases = std::to_array<EncodingCase>({
    EncodingCase { "UTF-8"_s, Repertoire::Chinese, 0x5445555438000001ULL },
    EncodingCase { "windows-1252"_s, Repertoire::Western, 0x5445575354320002ULL },
    EncodingCase { "UTF-16LE"_s, Repertoire::Japanese, 0x544555314c450003ULL },
    EncodingCase { "UTF-16BE"_s, Repertoire::Korean, 0x544555314245004ULL },
    EncodingCase { "x-user-defined"_s, Repertoire::UserDefined, 0x5445555345520005ULL },
    EncodingCase { "windows-1251"_s, Repertoire::Cyrillic, 0x5445573132350006ULL },
    EncodingCase { "ISO-8859-7"_s, Repertoire::Greek, 0x5445475245450007ULL },
    EncodingCase { "Shift_JIS"_s, Repertoire::Japanese, 0x544553534a490008ULL },
    EncodingCase { "EUC-JP"_s, Repertoire::Japanese, 0x544545554a500009ULL },
    EncodingCase { "ISO-2022-JP"_s, Repertoire::Japanese, 0x54454932323230aULL },
    EncodingCase { "EUC-KR"_s, Repertoire::Korean, 0x54454555434b520bULL },
    EncodingCase { "Big5"_s, Repertoire::Chinese, 0x544542494735000cULL },
    EncodingCase { "GBK"_s, Repertoire::Chinese, 0x54454742480000dULL },
    EncodingCase { "GB18030"_s, Repertoire::Chinese, 0x5445474231383030ULL },
    EncodingCase { "replacement"_s, Repertoire::Western, 0x544552455000000fULL }
});

static constexpr size_t documentUnits = 16 * 1024;
static constexpr size_t documentsPerEncoding = 8;
static constexpr size_t stringUnits = 100;

static WTF::Vector<Bytes> makeEncodedDocuments(const EncodingCase& encodingCase)
{
    auto units = makeRepertoireUnits(documentUnits * documentsPerEncoding, encodingCase.seed, encodingCase.repertoire);
    WTF::Vector<Bytes> documents;
    for (size_t i = 0; i < documentsPerEncoding; ++i)
        documents.append(encodeUnits(encodingCase.name, units.span().subspan(i * documentUnits, documentUnits)));
    return documents;
}

static WTF::Vector<WTF::String> makeStrings(const EncodingCase& encodingCase)
{
    auto units = makeRepertoireUnits(documentUnits * documentsPerEncoding, encodingCase.seed ^ 0x5354524e47ULL, encodingCase.repertoire);
    WTF::Vector<WTF::String> strings;
    for (size_t offset = 0; offset + stringUnits <= units.size(); offset += stringUnits)
        strings.append(WTF::String { units.span().subspan(offset, stringUnits) });
    return strings;
}

static size_t totalSize(const WTF::Vector<Bytes>& documents)
{
    size_t total = 0;
    for (auto& document : documents)
        total += document.size();
    return total;
}

// One TextEncoding of the name per pass (as a caller with a name in hand has), decoding each document whole.
static void measureEncodingDecode(WTF::ASCIILiteral shape, uint64_t expectedChecksum, size_t caseIndex)
{
    auto& encodingCase = encodingCases[caseIndex];
    auto documents = makeEncodedDocuments(encodingCase);
    measure(shape, expectedChecksum, totalSize(documents), [&](Digest* digest) {
        PAL::TextEncoding encoding { encodingCase.name };
        for (auto& document : documents) {
            bool sawError = false;
            auto result = encoding.decode(document.span(), false, sawError);
            recordDecoded(digest, result, sawError);
        }
    });
}

// Strings of 100 characters encoded one call each, with the entities and the URL-escaped entities for what the
// encoding has no byte for, and without Unicode normalization on every third.
static void measureEncodingEncode(WTF::ASCIILiteral shape, uint64_t expectedChecksum, size_t caseIndex)
{
    auto& encodingCase = encodingCases[caseIndex];
    auto strings = makeStrings(encodingCase);
    size_t characters = 0;
    for (auto& string : strings)
        characters += string.length();
    measure(shape, expectedChecksum, characters, [&](Digest* digest) {
        PAL::TextEncoding encoding { encodingCase.name };
        for (size_t i = 0; i < strings.size(); ++i) {
            auto handling = i % 2 ? PAL::UnencodableHandling::URLEncodedEntities : PAL::UnencodableHandling::Entities;
            auto normalize = i % 3 == 2 ? PAL::NFCNormalize::No : PAL::NFCNormalize::Yes;
            recordBytes(digest, encoding.encode(strings[i], handling, normalize));
        }
    });
}

// Meta prescan documents: a head of varied tags (comments, scripts, other metas, links, attribute forms), then the
// charset declaration in one of its spellings, then a short body. A null meta writes none.
static Bytes makePrescanDocument(Random& random, unsigned headTags, WTF::ASCIILiteral charsetMeta, size_t bodyBytes)
{
    Bytes data;
    appendLiteral(data, "<!DOCTYPE html>\n<html lang=\"en\">\n<head>\n"_s);
    for (unsigned i = 0; i < headTags; ++i) {
        switch (random.below(8)) {
        case 0:
            appendLiteral(data, "<!-- generated head, entry "_s);
            appendNumber(data, i);
            appendLiteral(data, " -->\n"_s);
            break;
        case 1:
            appendLiteral(data, "<meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">\n"_s);
            break;
        case 2:
            appendLiteral(data, "<meta http-equiv=\"X-UA-Compatible\" content=\"IE=edge\">\n"_s);
            break;
        case 3:
            appendLiteral(data, "<meta name=description content='A page about "_s);
            appendASCIIText(random, data, random.between(10, 40));
            appendLiteral(data, "'>\n"_s);
            break;
        case 4:
            appendLiteral(data, "<script>var s = \"<meta charset=x>\"; window.x = "_s);
            appendNumber(data, i);
            appendLiteral(data, ";</script>\n"_s);
            break;
        case 5:
            appendLiteral(data, "<link rel=\"stylesheet\" href=\"/static/style-"_s);
            appendNumber(data, i);
            appendLiteral(data, ".css\">\n"_s);
            break;
        case 6:
            appendLiteral(data, "<meta property=\"og:title\" content=\"Example "_s);
            appendNumber(data, i);
            appendLiteral(data, "\" />\n"_s);
            break;
        default:
            appendLiteral(data, "<style>body { margin: 0 } /* "_s);
            appendASCIIText(random, data, random.between(5, 30));
            appendLiteral(data, " */</style>\n"_s);
            break;
        }
    }
    appendLiteral(data, charsetMeta);
    appendLiteral(data, "<title>Prescan</title>\n</head>\n<body>\n"_s);
    size_t end = data.size() + bodyBytes;
    while (data.size() < end) {
        appendLiteral(data, "<p>"_s);
        appendText(random, data, random.between(20, 120), TextKind::Latin1);
        appendLiteral(data, "</p>\n"_s);
    }
    appendLiteral(data, "</body>\n</html>\n"_s);
    return data;
}

// The strings a TextDecoder is given in the DOM tests: a UTF-8 and a Shift_JIS reading differ on it, and a BOM would.
static constexpr std::array<uint8_t, 8> decoderProbeBytes { 0x63, 0x61, 0x66, 0xC3, 0xA9, 0x82, 0xA0, 0x41 };

} // namespace TextResourceDecoderBenchmark

// TextEncoding's constructors

// The lowercase labels of the encoding standard and of WebKit's older aliases, 16,384 constructions from a String.
TEST(TextResourceDecoderBench, TextEncodingLookupLabels)
{
    using namespace TextResourceDecoderBenchmark;
    constexpr size_t calls = 16384;
    WTF::Vector<WTF::String> names;
    for (auto name : labels)
        names.append(name);
    measure("TextEncodingLookupLabels"_s, 0xfa07e8ec3d83a061ULL, totalCharacters(names) * (calls / names.size()), [&](Digest* digest) {
        for (size_t i = 0; i < calls; ++i)
            recordEncoding(digest, PAL::TextEncoding { names[i % names.size()] });
    });
}

// The same labels in capitals and in alternating case, from a StringView, as the parsers hold a name.
TEST(TextResourceDecoderBench, TextEncodingLookupCaseVariants)
{
    using namespace TextResourceDecoderBenchmark;
    constexpr size_t calls = 16384;
    WTF::Vector<WTF::String> names;
    for (auto name : labels) {
        names.append(caseVariant(name, true));
        names.append(caseVariant(name, false));
    }
    measure("TextEncodingLookupCaseVariants"_s, 0x0fd630489d8aa451ULL, totalCharacters(names) * (calls / names.size()), [&](Digest* digest) {
        for (size_t i = 0; i < calls; ++i)
            recordEncoding(digest, PAL::TextEncoding { WTF::StringView { names[i % names.size()] } });
    });
}

// The canonical names as literals, which the code's own constants and its decoders' defaults are.
TEST(TextResourceDecoderBench, TextEncodingLookupCanonical)
{
    using namespace TextResourceDecoderBenchmark;
    constexpr size_t calls = 16384;
    size_t characters = 0;
    for (auto name : canonicalNames)
        characters += name.length();
    measure("TextEncodingLookupCanonical"_s, 0x9566f58671d13ed5ULL, characters * (calls / canonicalNames.size()), [&](Digest* digest) {
        for (size_t i = 0; i < calls; ++i)
            recordEncoding(digest, PAL::TextEncoding { canonicalNames[i % canonicalNames.size()] });
    });
}

// Names that are not in the web's table: the lookup falls to the converter names of ICU and of the system, whose table
// is read at the first miss.
TEST(TextResourceDecoderBench, TextEncodingLookupMiss)
{
    using namespace TextResourceDecoderBenchmark;
    constexpr size_t calls = 16384;
    WTF::Vector<WTF::String> names;
    for (auto name : missNames)
        names.append(name);
    for (unsigned i = 0; i < 24; ++i) {
        WTF::StringBuilder builder;
        builder.append("x-bogus-"_s, i * 7919u, "-name"_s);
        names.append(builder.toString());
    }
    measure("TextEncodingLookupMiss"_s, 0x2e956842e0878025ULL, totalCharacters(names) * (calls / names.size()), [&](Digest* digest) {
        for (size_t i = 0; i < calls; ++i)
            recordEncoding(digest, PAL::TextEncoding { names[i % names.size()] });
    });
}

// TextEncoding::decode and encode, one pair of tests for each encoding

#define TEXT_ENCODING_BENCH(Shape, index, decodeChecksum, encodeChecksum) \
TEST(TextResourceDecoderBench, TextEncodingDecode##Shape) \
{ \
    using namespace TextResourceDecoderBenchmark; \
    measureEncodingDecode("TextEncodingDecode" #Shape ""_s, decodeChecksum, index); \
} \
TEST(TextResourceDecoderBench, TextEncodingEncode##Shape) \
{ \
    using namespace TextResourceDecoderBenchmark; \
    measureEncodingEncode("TextEncodingEncode" #Shape ""_s, encodeChecksum, index); \
}

TEXT_ENCODING_BENCH(UTF8, 0, 0xe8c24facb1048413ULL, 0x769d7a3f9b42d86bULL)
TEXT_ENCODING_BENCH(Windows1252, 1, 0xbb607a0498810da5ULL, 0x03fda9813667486cULL)
TEXT_ENCODING_BENCH(UTF16LE, 2, 0x245bdedbdf4b0181ULL, 0x6a1285c3fe771b0bULL)
TEXT_ENCODING_BENCH(UTF16BE, 3, 0xd86208e7cd79666cULL, 0x68f565d6664062c1ULL)
TEXT_ENCODING_BENCH(UserDefined, 4, 0x58713749da044b16ULL, 0xdb54b9a82e0b2a78ULL)
TEXT_ENCODING_BENCH(Windows1251, 5, 0x8dd621f1e0d29549ULL, 0xc4b1b07726b4a876ULL)
TEXT_ENCODING_BENCH(ISO88597, 6, 0x895782cbe4909ed3ULL, 0x1adb8148a74640cbULL)
TEXT_ENCODING_BENCH(ShiftJIS, 7, 0xcd6c3c8ef72965cfULL, 0x063bb839356bdb29ULL)
TEXT_ENCODING_BENCH(EUCJP, 8, 0xacf136e12e2694efULL, 0x73aee9b257a23845ULL)
TEXT_ENCODING_BENCH(ISO2022JP, 9, 0x2e684d4748530986ULL, 0xcc77a9107274468fULL)
TEXT_ENCODING_BENCH(EUCKR, 10, 0x3953a61bd6abe6c8ULL, 0x442b0a629279a2c1ULL)
TEXT_ENCODING_BENCH(Big5, 11, 0xd280ef275c3067afULL, 0x5c2cc8d9b0cc1159ULL)
TEXT_ENCODING_BENCH(GBK, 12, 0xb77cfdb6ea066ad3ULL, 0x304581142d56efd8ULL)
TEXT_ENCODING_BENCH(GB18030, 13, 0x5abf9318cd5ce9f2ULL, 0x5a8979307d7a1e9cULL)
TEXT_ENCODING_BENCH(Replacement, 14, 0x184fd332ceb4fa2dULL, 0xe49161df6b4a8e76ULL)

#undef TEXT_ENCODING_BENCH

// Byte order marks: UTF-8, UTF-16LE and UTF-16BE documents of 2,000 characters, each with its mark, then the same text
// under a mark of another encoding.
TEST(TextResourceDecoderBench, TextEncodingDecodeBOM)
{
    using namespace TextResourceDecoderBenchmark;
    struct Case {
        WTF::ASCIILiteral name;
        Bytes bytes;
    };
    WTF::Vector<Case> cases;
    auto units = makeRepertoireUnits(2000, 0x424f4d4445434f44ULL, Repertoire::Chinese);
    static constexpr std::array<uint8_t, 3> utf8Mark { 0xEF, 0xBB, 0xBF };
    static constexpr std::array<uint8_t, 2> littleMark { 0xFF, 0xFE };
    static constexpr std::array<uint8_t, 2> bigMark { 0xFE, 0xFF };
    auto withMark = [&](WTF::ASCIILiteral encoding, std::span<const uint8_t> mark) {
        Bytes bytes;
        bytes.append(mark);
        bytes.appendVector(encodeUnits(encoding, units.span()));
        return bytes;
    };
    cases.append(Case { "UTF-8"_s, withMark("UTF-8"_s, utf8Mark) });
    cases.append(Case { "UTF-16LE"_s, withMark("UTF-16LE"_s, littleMark) });
    cases.append(Case { "UTF-16BE"_s, withMark("UTF-16BE"_s, bigMark) });
    cases.append(Case { "UTF-16LE"_s, withMark("UTF-16BE"_s, bigMark) });
    cases.append(Case { "UTF-8"_s, withMark("UTF-16LE"_s, littleMark) });
    cases.append(Case { "windows-1252"_s, withMark("UTF-8"_s, utf8Mark) });
    size_t total = 0;
    for (auto& entry : cases)
        total += entry.bytes.size();
    measure("TextEncodingDecodeBOM"_s, 0xd1593cbee23e2df6ULL, total, [&](Digest* digest) {
        for (auto& entry : cases) {
            bool sawError = false;
            recordDecoded(digest, PAL::TextEncoding { entry.name }.decode(entry.bytes.span(), false, sawError), sawError);
        }
    });
}

// Corrupted documents: one byte in forty replaced and the last byte cut, decoded with and without stopOnError by
// turns, for the encodings whose decoders keep state across bytes.
TEST(TextResourceDecoderBench, TextEncodingDecodeErrors)
{
    using namespace TextResourceDecoderBenchmark;
    static constexpr std::array<size_t, 9> indexes { 0, 2, 3, 7, 8, 10, 11, 12, 13 };
    struct Case {
        WTF::ASCIILiteral name;
        Bytes bytes;
    };
    WTF::Vector<Case> cases;
    Random random(0x4352525054454e43ULL);
    size_t total = 0;
    for (auto index : indexes) {
        auto documents = makeEncodedDocuments(encodingCases[index]);
        for (size_t i = 0; i < 2; ++i) {
            auto bytes = documents[i];
            for (auto& byte : bytes.mutableSpan()) {
                if (!random.below(40))
                    byte = static_cast<uint8_t>(random.percent(80) ? 0x80 + random.below(0x80) : random.below(0x20));
            }
            bytes.shrink(bytes.size() - 1);
            total += bytes.size();
            cases.append(Case { encodingCases[index].name, WTF::move(bytes) });
        }
    }
    measure("TextEncodingDecodeErrors"_s, 0x429b4fd29a30c676ULL, total, [&](Digest* digest) {
        for (size_t i = 0; i < cases.size(); ++i) {
            bool sawError = false;
            auto result = PAL::TextEncoding { cases[i].name }.decode(cases[i].bytes.span(), i % 2, sawError);
            recordDecoded(digest, result, sawError);
        }
    });
}

// Payloads of about 50 characters, each decoded under a TextEncoding made from its name, over every encoding in turn:
// the per-call cost of a lookup, a codec and a decode, as form data, URL components and mail parts have.
TEST(TextResourceDecoderBench, TextEncodingDecodeSmall)
{
    using namespace TextResourceDecoderBenchmark;
    constexpr size_t perEncoding = 512;
    WTF::Vector<WTF::Vector<Bytes>> payloads;
    size_t total = 0;
    for (auto& encodingCase : encodingCases) {
        auto units = makeRepertoireUnits(perEncoding * 50, encodingCase.seed ^ 0x534d414c4cULL, encodingCase.repertoire);
        WTF::Vector<Bytes> list;
        for (size_t i = 0; i < perEncoding; ++i) {
            list.append(encodeUnits(encodingCase.name, units.span().subspan(i * 50, 50)));
            total += list.last().size();
        }
        payloads.append(WTF::move(list));
    }
    measure("TextEncodingDecodeSmall"_s, 0xe6c6617b4203cf00ULL, total, [&](Digest* digest) {
        for (size_t i = 0; i < perEncoding; ++i) {
            for (size_t c = 0; c < encodingCases.size(); ++c) {
                bool sawError = false;
                auto result = PAL::TextEncoding { encodingCases[c].name }.decode(payloads[c][i].span(), false, sawError);
                recordDecoded(digest, result, sawError);
            }
        }
    });
}

// Strings of 40 characters, each encoded under a TextEncoding made from its name, over every encoding in turn.
TEST(TextResourceDecoderBench, TextEncodingEncodeSmall)
{
    using namespace TextResourceDecoderBenchmark;
    constexpr size_t perEncoding = 512;
    WTF::Vector<WTF::Vector<WTF::String>> strings;
    size_t characters = 0;
    for (auto& encodingCase : encodingCases) {
        auto units = makeRepertoireUnits(perEncoding * 40, encodingCase.seed ^ 0x534d454e43ULL, encodingCase.repertoire);
        WTF::Vector<WTF::String> list;
        for (size_t i = 0; i < perEncoding; ++i)
            list.append(WTF::String { units.span().subspan(i * 40, 40) });
        characters += perEncoding * 40;
        strings.append(WTF::move(list));
    }
    measure("TextEncodingEncodeSmall"_s, 0x124dd4079c9636d7ULL, characters, [&](Digest* digest) {
        for (size_t i = 0; i < perEncoding; ++i) {
            for (size_t c = 0; c < encodingCases.size(); ++c) {
                auto handling = i % 2 ? PAL::UnencodableHandling::URLEncodedEntities : PAL::UnencodableHandling::Entities;
                recordBytes(digest, PAL::TextEncoding { encodingCases[c].name }.encode(strings[c][i], handling));
            }
        }
    });
}

// TextDecoder (the DOM's)

// create from labels with padding, capitals, aliases, a name the API refuses, an unknown one and one with a NUL, and one
// decode of eight fixed bytes by each decoder made: fatal on every third, ignoreBOM on every fifth.
TEST(TextResourceDecoderBench, TextDecoderCreate)
{
    using namespace TextResourceDecoderBenchmark;
    JSC::initialize();
    WebCore::ProcessWarming::initializeNames();
    constexpr size_t calls = 8192;
    WTF::Vector<WTF::String> names;
    for (auto name : labels) {
        names.append(name);
        names.append(caseVariant(name, true));
    }
    names.append(" utf-8 "_s);
    names.append("\tUTF-8\n"_s);
    names.append("  windows-1252"_s);
    names.append("bogus-label"_s);
    names.append(""_s);
    static constexpr std::array<char16_t, 6> withNull { 'u', 't', 'f', 0, '-', '8' };
    names.append(WTF::String { std::span<const char16_t> { withNull } });
    WebCore::BufferSource probe { std::span<const uint8_t> { decoderProbeBytes } };
    measure("TextDecoderCreate"_s, 0x2990de16ceb52b15ULL, totalCharacters(names) * (calls / names.size()), [&](Digest* digest) {
        for (size_t i = 0; i < calls; ++i) {
            auto created = WebCore::TextDecoder::create(names[i % names.size()], { .fatal = i % 3 == 0, .ignoreBOM = i % 5 == 0 });
            if (created.hasException()) {
                if (digest) {
                    digest->add(1);
                    digest->add(static_cast<uint8_t>(created.exception().code()));
                } else
                    resultSink = resultSink * 1000003u + 1;
                continue;
            }
            auto decoder = created.releaseReturnValue();
            recordDOMResult(digest, decoder->decode(probe, { }));
        }
    });
}

// Eight decoders (UTF-8, UTF-8 fatal, UTF-8 with ignoreBOM, UTF-16LE, windows-1252, Shift_JIS, EUC-KR, GBK), each decoding
// 256 payloads of about 100 bytes one call each, a quarter of the UTF-8 ones with a byte order mark: the codec is made
// at the first call and kept.
TEST(TextResourceDecoderBench, TextDecoderReuse)
{
    using namespace TextResourceDecoderBenchmark;
    JSC::initialize();
    WebCore::ProcessWarming::initializeNames();
    struct Config {
        WTF::ASCIILiteral label;
        WebCore::TextDecoder::Options options;
        size_t caseIndex;
    };
    static constexpr auto configs = std::to_array<Config>({
        Config { "utf-8"_s, { false, false }, 0 }, Config { "utf-8"_s, { true, false }, 0 }, Config { "UTF-8"_s, { false, true }, 0 },
        Config { "utf-16le"_s, { false, false }, 2 }, Config { "windows-1252"_s, { false, false }, 1 },
        Config { "shift_jis"_s, { false, false }, 7 }, Config { "euc-kr"_s, { true, false }, 10 }, Config { "gbk"_s, { false, true }, 12 }
    });
    constexpr size_t perConfig = 256;
    WTF::Vector<WTF::Vector<WebCore::BufferSource>> payloads;
    size_t total = 0;
    for (auto& config : configs) {
        auto& encodingCase = encodingCases[config.caseIndex];
        auto units = makeRepertoireUnits(perConfig * 60, encodingCase.seed ^ 0x5245555345ULL, encodingCase.repertoire);
        WTF::Vector<WebCore::BufferSource> list;
        for (size_t i = 0; i < perConfig; ++i) {
            Bytes bytes;
            if (config.caseIndex == 0 && !(i % 4))
                appendBOM(bytes);
            bytes.appendVector(encodeUnits(encodingCase.name, units.span().subspan(i * 60, 60)));
            total += bytes.size();
            list.append(WebCore::BufferSource { std::span<const uint8_t> { bytes.span() } });
        }
        payloads.append(WTF::move(list));
    }
    measure("TextDecoderReuse"_s, 0xc2b77bfed08c9587ULL, total, [&](Digest* digest) {
        for (size_t c = 0; c < configs.size(); ++c) {
            auto decoder = WebCore::TextDecoder::create(configs[c].label, configs[c].options).releaseReturnValue();
            for (auto& payload : payloads[c])
                recordDOMResult(digest, decoder->decode(payload, { }));
        }
    });
}

// A fatal UTF-8 decoder over payloads of which every third has an invalid byte: each error drops the decoder's codec,
// and the next call makes a new one.
TEST(TextResourceDecoderBench, TextDecoderFatalInvalid)
{
    using namespace TextResourceDecoderBenchmark;
    JSC::initialize();
    WebCore::ProcessWarming::initializeNames();
    Random random(0x4641544c44454300ULL);
    constexpr size_t count = 2048;
    WTF::Vector<WebCore::BufferSource> payloads;
    size_t total = 0;
    for (size_t i = 0; i < count; ++i) {
        Bytes bytes;
        appendText(random, bytes, 80, TextKind::Utf8);
        if (i % 3 == 1)
            bytes[random.below(bytes.size())] = i % 2 ? 0xFF : 0xC0;
        total += bytes.size();
        payloads.append(WebCore::BufferSource { std::span<const uint8_t> { bytes.span() } });
    }
    measure("TextDecoderFatalInvalid"_s, 0x57a4b77dd8c03f20ULL, total, [&](Digest* digest) {
        auto decoder = WebCore::TextDecoder::create("utf-8"_s, { .fatal = true, .ignoreBOM = false }).releaseReturnValue();
        for (auto& payload : payloads)
            recordDOMResult(digest, decoder->decode(payload, { }));
    });
}

// One decoder per document in stream mode, the document cut into pieces of 1, 2, 3, 5, 8 and 13 bytes in turn so
// multi-byte sequences span calls, then a final call with no input: UTF-8, UTF-16LE and Shift_JIS documents, and a UTF-8
// document with a byte order mark in a piece of its own.
TEST(TextResourceDecoderBench, TextDecoderStreamChunks)
{
    using namespace TextResourceDecoderBenchmark;
    JSC::initialize();
    WebCore::ProcessWarming::initializeNames();
    static constexpr std::array<size_t, 6> pieces { 1, 2, 3, 5, 8, 13 };
    struct Stream {
        WTF::ASCIILiteral label;
        WTF::Vector<WebCore::BufferSource> chunks;
    };
    WTF::Vector<Stream> streams;
    size_t total = 0;
    auto addStream = [&](WTF::ASCIILiteral label, const Bytes& bytes, size_t firstPiece) {
        Stream stream { label, { } };
        size_t offset = 0;
        for (size_t n = firstPiece; offset < bytes.size(); ++n) {
            size_t count = std::min(pieces[n % pieces.size()], bytes.size() - offset);
            stream.chunks.append(WebCore::BufferSource { std::span<const uint8_t> { bytes.span().subspan(offset, count) } });
            offset += count;
        }
        total += bytes.size();
        streams.append(WTF::move(stream));
    };
    Random random(0x5354524d44454300ULL);
    for (size_t i = 0; i < 2; ++i) {
        Bytes utf8;
        appendText(random, utf8, 8 * 1024, TextKind::Utf8);
        addStream("utf-8"_s, utf8, i);
        addStream("utf-16le"_s, toUTF16(utf8, false, false), i + 1);
    }
    addStream("shift_jis"_s, makeShiftJIS(8 * 1024, 0x5354524d53490000ULL), 2);
    Bytes marked;
    appendBOM(marked);
    appendText(random, marked, 8 * 1024, TextKind::Utf8);
    addStream("utf-8"_s, marked, 0);
    measure("TextDecoderStreamChunks"_s, 0xe2a3e1be7a1c715dULL, total, [&](Digest* digest) {
        for (auto& stream : streams) {
            auto decoder = WebCore::TextDecoder::create(stream.label, { }).releaseReturnValue();
            for (auto& chunk : stream.chunks)
                recordDOMResult(digest, decoder->decode(chunk, { .stream = true }));
            recordDOMResult(digest, decoder->decode(std::nullopt, { }));
        }
    });
}

// The decoder's meta prescan

// HTML in which the charset meta follows 6 to 18 head tags of mixed kinds (comments, a script with a meta in a string,
// other metas, links, a style), in one of eight spellings and encodings, 2 KB of body, in one 4 KB chunk.
TEST(TextResourceDecoderBench, MetaPrescanMixedHead)
{
    using namespace TextResourceDecoderBenchmark;
    static constexpr auto metas = std::to_array<WTF::ASCIILiteral>({
        "<meta charset=\"utf-8\">\n"_s, "<meta charset=iso-8859-1>\n"_s, "<meta http-equiv=\"Content-Type\" content=\"text/html; charset=shift_jis\">\n"_s,
        "<META CHARSET='EUC-KR'>\n"_s, "<meta http-equiv=content-type content=\"text/html;charset=windows-1251\"/>\n"_s,
        "<meta content=\"text/html; charset=gbk\" http-equiv=\"content-type\">\n"_s, "<meta charset=\"no-such-charset\">\n"_s,
        "<meta charset=\"UTF-16\">\n"_s
    });
    Random random(0x4d45544150524531ULL);
    WTF::Vector<Document> documents;
    for (size_t i = 0; i < 128; ++i)
        documents.append(Document { makePrescanDocument(random, random.between(6, 18), metas[i % metas.size()], 2048), whole() });
    measureDocuments("MetaPrescanMixedHead"_s, 0x3e4792bea12f97afULL, documents, [&](Digest* digest) {
        decodeDocuments(digest, documents, ContentType::HTML, "windows-1252"_s);
    });
}

// The same heads with no charset declaration: the prescan runs to the end of the head, or the limit of 1,024 bytes,
// and gives up.
TEST(TextResourceDecoderBench, MetaPrescanNoMeta)
{
    using namespace TextResourceDecoderBenchmark;
    Random random(0x4d45544150524532ULL);
    WTF::Vector<Document> documents;
    for (size_t i = 0; i < 128; ++i)
        documents.append(Document { makePrescanDocument(random, i % 2 ? 30 : 12, ""_s, 2048), whole() });
    measureDocuments("MetaPrescanNoMeta"_s, 0x3d59bd8b985cc567ULL, documents, [&](Digest* digest) {
        decodeDocuments(digest, documents, ContentType::HTML, "windows-1252"_s);
    });
}

// The mixed heads again, in pieces of 7, 13 and 29 bytes in turn, so every tag is split across calls and the prescan
// resumes from its tokenizer's state.
TEST(TextResourceDecoderBench, MetaPrescanSmallChunks)
{
    using namespace TextResourceDecoderBenchmark;
    static constexpr std::array<size_t, 3> pieces { 7, 13, 29 };
    static constexpr auto metas = std::to_array<WTF::ASCIILiteral>({
        "<meta charset=\"utf-8\">\n"_s, "<meta http-equiv=\"Content-Type\" content=\"text/html; charset=shift_jis\">\n"_s,
        "<meta charset=iso-8859-1>\n"_s, ""_s
    });
    Random random(0x4d45544150524533ULL);
    WTF::Vector<Document> documents;
    for (size_t i = 0; i < 32; ++i)
        documents.append(Document { makePrescanDocument(random, random.between(6, 18), metas[i % metas.size()], 1024), Chunking { std::span<const size_t> { pieces }, true } });
    measureDocuments("MetaPrescanSmallChunks"_s, 0x7fb783d1c3292e26ULL, documents, [&](Digest* digest) {
        decodeDocuments(digest, documents, ContentType::HTML, "windows-1252"_s);
    });
}

} // namespace TestWebKitAPI
