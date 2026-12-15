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
#include <WebCore/ProcessWarming.h>
#include <WebCore/TextEncoderStreamEncoder.h>
#include <WebCore/TextResourceDecoder.h>
#include <pal/text/TextEncoding.h>
#include <string>
#include <string_view>
#include <vector>
#include <wtf/StdLibExtras.h>
#include <wtf/text/ASCIILiteral.h>
#include <wtf/text/WTFString.h>

namespace TestWebKitAPI {

namespace {

using Decoder = WebCore::TextResourceDecoder;
using ContentType = Decoder::ContentType;
using EncodingSource = Decoder::EncodingSource;

void initialize()
{
    JSC::initialize();
    WebCore::ProcessWarming::initializeNames();
}

WTF::Ref<Decoder> makeDecoder(ContentType contentType, WTF::ASCIILiteral defaultEncoding = "windows-1252"_s, bool usesEncodingDetector = false)
{
    return Decoder::create(contentType, PAL::TextEncoding { defaultEncoding }, usesEncodingDetector);
}

std::span<const uint8_t> asBytes(std::string_view string)
{
    return WTF::byteCast<uint8_t>(std::span<const char> { string.data(), string.size() });
}

// Bytes written as hex pairs, "EF BB BF".
std::string hex(std::string_view pairs)
{
    std::string bytes;
    unsigned value = 0;
    bool haveHigh = false;
    for (char character : pairs) {
        if (character == ' ')
            continue;
        unsigned digit = character >= 'A' ? character - 'A' + 10 : character - '0';
        if (haveHigh) {
            bytes.push_back(static_cast<char>(value * 16 + digit));
            haveHigh = false;
        } else {
            value = digit;
            haveHigh = true;
        }
    }
    return bytes;
}

WTF::String decode(Decoder& decoder, std::string_view bytes)
{
    return decoder.decode(asBytes(bytes));
}

std::string nameOf(const PAL::TextEncoding& encoding)
{
    std::string name;
    for (auto character : encoding.name().span())
        name.push_back(static_cast<char>(character));
    return name;
}

std::string nameOf(const Decoder& decoder)
{
    return nameOf(decoder.encoding());
}

// The name the registry gives a label, for encodings whose canonical spelling is the platform's.
std::string canonicalName(WTF::ASCIILiteral label)
{
    return nameOf(PAL::TextEncoding { label });
}

std::u16string unitsOf(const WTF::String& string)
{
    std::u16string units;
    if (string.is8Bit()) {
        for (auto character : string.span8())
            units.push_back(static_cast<char16_t>(character));
    } else {
        for (auto character : string.span16())
            units.push_back(character);
    }
    return units;
}

std::u16string widen(std::string_view string)
{
    std::u16string units;
    for (char character : string)
        units.push_back(static_cast<char16_t>(static_cast<unsigned char>(character)));
    return units;
}

std::string describe(std::u16string_view units)
{
    static constexpr std::string_view digits = "0123456789ABCDEF";
    std::string text;
    for (char16_t unit : units) {
        text.push_back('{');
        for (int shift = 12; shift >= 0; shift -= 4)
            text.push_back(digits[(unit >> shift) & 0xF]);
        text.push_back('}');
    }
    return text;
}

// A non-null String with these code units.
void expectString(const WTF::String& actual, std::u16string_view expected, const char* what)
{
    if (actual.isNull()) {
        ADD_FAILURE() << what << ": got a null string, expected " << describe(expected);
        return;
    }
    auto actualUnits = unitsOf(actual);
    if (actualUnits != expected)
        ADD_FAILURE() << what << ": got " << describe(actualUnits) << ", expected " << describe(expected);
}

// The emptyString() decode returns while it buffers: never null.
void expectBuffered(const WTF::String& actual, const char* what)
{
    if (actual.isNull() || !actual.isEmpty())
        ADD_FAILURE() << what << ": expected the empty, non-null string, got " << (actual.isNull() ? "null" : describe(unitsOf(actual)).c_str());
}

// A codec's empty result, which may be null or empty.
void expectEmpty(const WTF::String& actual, const char* what)
{
    if (!actual.isEmpty())
        ADD_FAILURE() << what << ": expected an empty string, got " << describe(unitsOf(actual));
}

std::string withCharsetTag(std::string_view charset)
{
    return std::string { "<meta charset=\"" } + std::string { charset } + "\">";
}

// The stream encoder.

WTF::String stringOfUnits(std::initializer_list<char16_t> units)
{
    return WTF::String { std::span<const char16_t> { units.begin(), units.size() } };
}

WTF::String stringOfLatin1(std::initializer_list<uint8_t> characters)
{
    std::vector<Latin1Character> latin1;
    for (auto character : characters)
        latin1.push_back(static_cast<Latin1Character>(character));
    return WTF::String { std::span<const Latin1Character> { latin1.data(), latin1.size() } };
}

void expectBytes(const WTF::RefPtr<JSC::Uint8Array>& actual, std::initializer_list<uint8_t> expected, const char* what)
{
    if (!actual) {
        ADD_FAILURE() << what << ": got nullptr, expected " << expected.size() << " bytes";
        return;
    }
    std::vector<uint8_t> actualBytes;
    for (auto byte : actual->span())
        actualBytes.push_back(byte);
    EXPECT_EQ(std::vector<uint8_t>(expected), actualBytes) << what;
}

void expectNull(const WTF::RefPtr<JSC::Uint8Array>& actual, const char* what)
{
    EXPECT_FALSE(!!actual) << what << ": expected nullptr";
}

} // namespace

// BOM sniffing

TEST(TextResourceDecoder, BOMUTF8IsStrippedAndSetsUTF8)
{
    initialize();
    auto decoder = makeDecoder(ContentType::PlainText);
    EXPECT_EQ("windows-1252", nameOf(decoder.get()));
    expectString(decode(decoder, hex("EF BB BF") + "ab"), u"ab", "decode");
    EXPECT_EQ("UTF-8", nameOf(decoder.get()));
    expectEmpty(decoder->flush(), "flush");
}

TEST(TextResourceDecoder, BOMUTF16SetsTheEndianness)
{
    initialize();
    auto little = makeDecoder(ContentType::PlainText);
    expectString(decode(little, hex("FF FE 41 00 42 00")), u"AB", "little endian");
    EXPECT_EQ("UTF-16LE", nameOf(little.get()));

    auto big = makeDecoder(ContentType::PlainText);
    expectString(decode(big, hex("FE FF 00 41 00 42")), u"AB", "big endian");
    EXPECT_EQ("UTF-16BE", nameOf(big.get()));
}

TEST(TextResourceDecoder, BOMOverridesAUserChosenEncoding)
{
    initialize();
    auto decoder = makeDecoder(ContentType::PlainText);
    decoder->setEncoding(PAL::TextEncoding { "x-user-defined"_s }, EncodingSource::UserChosen);
    EXPECT_EQ("x-user-defined", nameOf(decoder.get()));
    expectString(decode(decoder, hex("EF BB BF") + "x"), u"x", "decode");
    EXPECT_EQ("UTF-8", nameOf(decoder.get()));
}

TEST(TextResourceDecoder, BOMSplitAcrossChunksBuffersUntilThreeBytesAreSeen)
{
    initialize();
    auto decoder = makeDecoder(ContentType::PlainText);
    expectBuffered(decode(decoder, hex("EF")), "chunk 1");
    EXPECT_EQ("windows-1252", nameOf(decoder.get()));
    expectBuffered(decode(decoder, hex("BB")), "chunk 2");
    EXPECT_EQ("windows-1252", nameOf(decoder.get()));
    expectEmpty(decode(decoder, hex("BF")), "chunk 3");
    EXPECT_EQ("UTF-8", nameOf(decoder.get()));
    expectString(decode(decoder, "a"), u"a", "chunk 4");

    auto second = makeDecoder(ContentType::PlainText);
    expectBuffered(decode(second, hex("EF")), "second, chunk 1");
    expectString(decode(second, hex("BB BF") + "x"), u"x", "second, chunk 2");
    EXPECT_EQ("UTF-8", nameOf(second.get()));
}

TEST(TextResourceDecoder, BOMUTF16SplitAcrossChunks)
{
    initialize();
    auto decoder = makeDecoder(ContentType::PlainText);
    expectBuffered(decode(decoder, hex("FF")), "chunk 1");
    expectEmpty(decode(decoder, hex("FE")), "chunk 2");
    EXPECT_EQ("UTF-16LE", nameOf(decoder.get()));
    expectString(decode(decoder, hex("41 00")), u"A", "chunk 3");

    auto second = makeDecoder(ContentType::PlainText);
    expectBuffered(decode(second, hex("FF")), "second, chunk 1");
    expectString(decode(second, hex("FE 41 00")), u"A", "second, chunk 2");
}

TEST(TextResourceDecoder, NoBOMDecodesOnceThreeBytesAreSeen)
{
    initialize();
    auto decoder = makeDecoder(ContentType::PlainText);
    expectBuffered(decode(decoder, "ab"), "chunk 1");
    expectString(decode(decoder, "c"), u"abc", "chunk 2");
    EXPECT_EQ("windows-1252", nameOf(decoder.get()));

    auto shortInput = makeDecoder(ContentType::PlainText);
    expectBuffered(decode(shortInput, "a"), "short, decode");
    expectString(shortInput->flush(), u"a", "short, flush");
}

TEST(TextResourceDecoder, BOMIsRead_OnlyAtTheStartOfTheStream)
{
    initialize();
    auto decoder = makeDecoder(ContentType::PlainText);
    expectString(decode(decoder, "hello"), u"hello", "first chunk");
    expectString(decode(decoder, hex("EF BB BF") + "x"), u"ï»¿x", "second chunk");
    EXPECT_EQ("windows-1252", nameOf(decoder.get()));
}

TEST(TextResourceDecoder, FlushResetsTheBOMCheckAndKeepsTheEncoding)
{
    initialize();
    auto decoder = makeDecoder(ContentType::PlainText);
    expectString(decode(decoder, "hello"), u"hello", "first decode");
    expectEmpty(decoder->flush(), "flush");
    expectString(decode(decoder, hex("EF BB BF") + "x"), u"x", "decode after flush");
    EXPECT_EQ("UTF-8", nameOf(decoder.get()));
    expectEmpty(decoder->flush(), "second flush");
    // The encoding stays UTF-8 after the flush: a lone 0xE9 is invalid there.
    expectBuffered(decode(decoder, hex("E9")), "decode of a lone byte");
    expectString(decoder->flush(), u"\uFFFD", "flush of the lone byte");
    EXPECT_EQ("UTF-8", nameOf(decoder.get()));
}

TEST(TextResourceDecoder, CreateUTF8DecodesAUTF16BOMAsUTF8Bytes)
{
    initialize();
    auto decoder = Decoder::createUTF8();
    EXPECT_EQ("UTF-8", nameOf(decoder.get()));
    // The UTF-16 checks are skipped, so FF FE 41 00 is two invalid bytes, A and U+0000.
    expectString(decoder->decode(asBytes(std::string_view { "\xFF\xFE" "A\0", 4 })), std::u16string_view { u"\uFFFD\uFFFDA\0", 4 }, "decode");
    EXPECT_EQ("UTF-8", nameOf(decoder.get()));
    EXPECT_TRUE(decoder->sawError());
}

TEST(TextResourceDecoder, CreateUTF8StripsAUTF8BOMAndIgnoresSetEncoding)
{
    initialize();
    auto decoder = Decoder::createUTF8();
    decoder->setEncoding(PAL::TextEncoding { "windows-1252"_s }, EncodingSource::UserChosen);
    EXPECT_EQ("UTF-8", nameOf(decoder.get()));
    decoder->setEncoding(PAL::TextEncoding { "UTF-16LE"_s }, EncodingSource::HTTPHeader);
    EXPECT_EQ("UTF-8", nameOf(decoder.get()));
    expectString(decode(decoder, hex("EF BB BF") + "a" + hex("C3 A9")), u"aé", "decode");
    EXPECT_FALSE(decoder->sawError());
}

// The CSS charset check

TEST(TextResourceDecoder, CSSCharsetRuleSetsTheEncoding)
{
    initialize();
    auto decoder = makeDecoder(ContentType::CSS);
    EXPECT_EQ("windows-1252", nameOf(decoder.get()));
    // The rule stays in the text.
    expectString(decode(decoder, std::string { "@charset \"utf-8\"; a{b:'" } + hex("C3 A9") + "'}"), u"@charset \"utf-8\"; a{b:'é'}", "decode");
    EXPECT_EQ("UTF-8", nameOf(decoder.get()));
}

TEST(TextResourceDecoder, CSSCharsetRuleSplitAcrossChunksWaitsForThirteenBytes)
{
    initialize();
    auto decoder = makeDecoder(ContentType::CSS);
    expectBuffered(decode(decoder, "@charset \""), "chunk 1");
    EXPECT_EQ("windows-1252", nameOf(decoder.get()));
    expectString(decode(decoder, "utf-8\";"), u"@charset \"utf-8\";", "chunk 2");
    EXPECT_EQ("UTF-8", nameOf(decoder.get()));
    expectString(decode(decoder, " a{}"), u" a{}", "chunk 3");
}

TEST(TextResourceDecoder, CSSCharsetThirteenBytesOrFewerAreHeldUntilFlush)
{
    initialize();
    auto decoder = makeDecoder(ContentType::CSS);
    expectBuffered(decode(decoder, "@charset \"x\";"), "decode of 13 bytes");
    expectString(decoder->flush(), u"@charset \"x\";", "flush");
    EXPECT_EQ("windows-1252", nameOf(decoder.get()));
}

TEST(TextResourceDecoder, CSSCharsetRuleNeedsTheSemicolonAndTheExactBytes)
{
    initialize();
    auto noSemicolon = makeDecoder(ContentType::CSS);
    expectString(decode(noSemicolon, "@charset \"utf-8\" a{}"), u"@charset \"utf-8\" a{}", "no semicolon");
    EXPECT_EQ("windows-1252", nameOf(noSemicolon.get()));

    auto upperCase = makeDecoder(ContentType::CSS);
    expectString(decode(upperCase, "@CHARSET \"utf-8\"; a{}"), u"@CHARSET \"utf-8\"; a{}", "upper case");
    EXPECT_EQ("windows-1252", nameOf(upperCase.get()));

    auto notAtTheStart = makeDecoder(ContentType::CSS);
    expectString(decode(notAtTheStart, " @charset \"utf-8\"; a{}"), u" @charset \"utf-8\"; a{}", "not at the start");
    EXPECT_EQ("windows-1252", nameOf(notAtTheStart.get()));

    auto invalidName = makeDecoder(ContentType::CSS);
    expectString(decode(invalidName, "@charset \"x\"; a{}"), u"@charset \"x\"; a{}", "invalid name");
    EXPECT_EQ("windows-1252", nameOf(invalidName.get()));

    auto plainText = makeDecoder(ContentType::PlainText);
    expectString(decode(plainText, "@charset \"utf-8\"; a{}"), u"@charset \"utf-8\"; a{}", "plain text");
    EXPECT_EQ("windows-1252", nameOf(plainText.get()));
}

TEST(TextResourceDecoder, CSSCharsetNamingUTF16GivesUTF8)
{
    initialize();
    auto little = makeDecoder(ContentType::CSS);
    expectString(decode(little, "@charset \"utf-16le\"; a{}"), u"@charset \"utf-16le\"; a{}", "utf-16le");
    EXPECT_EQ("UTF-8", nameOf(little.get()));

    auto big = makeDecoder(ContentType::CSS);
    expectString(decode(big, "@charset \"utf-16be\"; a{}"), u"@charset \"utf-16be\"; a{}", "utf-16be");
    EXPECT_EQ("UTF-8", nameOf(big.get()));
}

TEST(TextResourceDecoder, CSSCharsetIsSkippedForAnySourceButDefaultAndParentFrame)
{
    initialize();
    auto http = makeDecoder(ContentType::CSS);
    http->setEncoding(PAL::TextEncoding { "x-user-defined"_s }, EncodingSource::HTTPHeader);
    expectString(decode(http, "@charset \"utf-8\"; a"), u"@charset \"utf-8\"; a", "HTTP header");
    EXPECT_EQ("x-user-defined", nameOf(http.get()));

    auto parent = makeDecoder(ContentType::CSS);
    parent->setEncoding(PAL::TextEncoding { "x-user-defined"_s }, EncodingSource::ParentFrame);
    expectString(decode(parent, "@charset \"utf-8\"; a"), u"@charset \"utf-8\"; a", "parent frame");
    EXPECT_EQ("UTF-8", nameOf(parent.get()));
}

// The XML declaration check

TEST(TextResourceDecoder, XMLDeclarationSetsTheEncoding)
{
    initialize();
    auto decoder = makeDecoder(ContentType::XML);
    EXPECT_EQ("UTF-8", nameOf(decoder.get()));
    expectString(decode(decoder, std::string { "<?xml version=\"1.0\" encoding=\"windows-1252\"?><a>" } + hex("E9") + "</a>"), u"<?xml version=\"1.0\" encoding=\"windows-1252\"?><a>é</a>", "decode");
    EXPECT_EQ("windows-1252", nameOf(decoder.get()));
    EXPECT_FALSE(decoder->sawError());
}

TEST(TextResourceDecoder, XMLDeclarationEncodingIsFoundByTheFirstOccurrenceOfTheWord)
{
    initialize();
    // Single quotes, and spaces and control bytes (<= 0x20) around the equals sign.
    auto quoted = makeDecoder(ContentType::XML);
    decode(quoted, "<?xml version=\"1.0\" encoding\t=\n'windows-1252'?><a/>");
    EXPECT_EQ("windows-1252", nameOf(quoted.get()));

    auto control = makeDecoder(ContentType::XML);
    decode(control, std::string { "<?xml version=\"1.0\" encoding" } + hex("01") + "=" + hex("01") + "\"windows-1252\"?><a/>");
    EXPECT_EQ("windows-1252", nameOf(control.get()));

    // Any occurrence of the bytes counts, as the one in x-encoding.
    auto prefixed = makeDecoder(ContentType::XML);
    decode(prefixed, "<?xml version=\"1.0\" x-encoding=\"windows-1252\"?><a/>");
    EXPECT_EQ("windows-1252", nameOf(prefixed.get()));

    // Only the first occurrence is read, and it is not followed by an equals sign here.
    auto firstOnly = makeDecoder(ContentType::XML);
    decode(firstOnly, "<?xml version=\"encoding\" encoding=\"windows-1252\"?><a/>");
    EXPECT_EQ("UTF-8", nameOf(firstOnly.get()));

    auto noQuote = makeDecoder(ContentType::XML);
    decode(noQuote, "<?xml version=\"1.0\" encoding=windows-1252?><a/>");
    EXPECT_EQ("UTF-8", nameOf(noQuote.get()));

    auto invalid = makeDecoder(ContentType::XML);
    decode(invalid, "<?xml version=\"1.0\" encoding=\"no-such-encoding\"?><a/>");
    EXPECT_EQ("UTF-8", nameOf(invalid.get()));
}

TEST(TextResourceDecoder, XMLDeclarationNamingUTF16GivesUTF8)
{
    initialize();
    auto decoder = makeDecoder(ContentType::XML);
    expectString(decode(decoder, "<?xml version=\"1.0\" encoding=\"utf-16le\"?><a/>"), u"<?xml version=\"1.0\" encoding=\"utf-16le\"?><a/>", "decode");
    EXPECT_EQ("UTF-8", nameOf(decoder.get()));
}

TEST(TextResourceDecoder, XMLWithoutADeclarationDecodesAsUTF8)
{
    initialize();
    auto decoder = makeDecoder(ContentType::XML, "windows-1252"_s);
    expectString(decode(decoder, std::string { "<a>x" } + hex("C3 A9") + "</a>"), u"<a>xé</a>", "decode");
    EXPECT_EQ("UTF-8", nameOf(decoder.get()));

    auto shortInput = makeDecoder(ContentType::XML);
    expectBuffered(decode(shortInput, "<a>"), "short input, decode");
    expectString(shortInput->flush(), u"<a>", "short input, flush");
}

TEST(TextResourceDecoder, XMLUTF16WithoutABOMIsRecognisedFromTheFirstCharacters)
{
    initialize();
    auto little = makeDecoder(ContentType::XML);
    expectString(decode(little, std::string { "<\0?\0x\0m\0l\0", 10 }), u"<?xml", "little endian");
    EXPECT_EQ("UTF-16LE", nameOf(little.get()));
    expectString(decode(little, std::string { ">\0", 2 }), u">", "little endian, next chunk");

    auto big = makeDecoder(ContentType::XML);
    expectString(decode(big, std::string { "\0<\0?\0x\0m\0l", 10 }), u"<?xml", "big endian");
    EXPECT_EQ("UTF-16BE", nameOf(big.get()));
}

TEST(TextResourceDecoder, XMLDeclarationIsRescannedAndHeldUntilItsEnd)
{
    initialize();
    // An XML declaration without its '>' holds every chunk, with no bound, and each chunk rescans the buffer.
    auto decoder = makeDecoder(ContentType::XML);
    expectBuffered(decode(decoder, "<?xml version=\"1.0\""), "chunk 1");
    expectBuffered(decode(decoder, " encoding=\"windows-1252\"?"), "chunk 2");
    EXPECT_EQ("UTF-8", nameOf(decoder.get()));
    expectString(decode(decoder, "><a>"), u"<?xml version=\"1.0\" encoding=\"windows-1252\"?><a>", "chunk 3");
    EXPECT_EQ("windows-1252", nameOf(decoder.get()));

    auto longHold = makeDecoder(ContentType::XML);
    expectBuffered(decode(longHold, "<?xml "), "long hold, first chunk");
    constexpr size_t chunks = 4000;
    for (size_t i = 0; i < chunks; ++i) {
        auto result = decode(longHold, "a");
        if (!result.isEmpty()) {
            ADD_FAILURE() << "chunk " << i << " returned text";
            break;
        }
    }
    auto flushed = longHold->flush();
    EXPECT_EQ(chunks + 6, flushed.length());
    EXPECT_EQ("UTF-8", nameOf(longHold.get()));
}

TEST(TextResourceDecoder, XMLHeadCheckNeverEndsWhileTheSourceIsDefault)
{
    initialize();
    // With no declaration in the first chunk, the head check is not marked done, so a declaration in a later chunk
    // still changes the encoding in mid-stream.
    auto decoder = makeDecoder(ContentType::XML);
    expectString(decode(decoder, "<root>ab"), u"<root>ab", "chunk 1");
    EXPECT_EQ("UTF-8", nameOf(decoder.get()));
    expectString(decode(decoder, std::string { "<?xml version=\"1.0\" encoding=\"windows-1252\"?>" } + hex("E9")), u"<?xml version=\"1.0\" encoding=\"windows-1252\"?>é", "chunk 2");
    EXPECT_EQ("windows-1252", nameOf(decoder.get()));
    // The source is now the XML header: the check is done.
    expectString(decode(decoder, "x"), u"x", "chunk 3");
}

// Lenient XML decoding

TEST(TextResourceDecoder, LenientXMLIsIgnoredOnTheDirectPathInputA)
{
    initialize();
    // After a BOM the chunk is decoded without buffering, which stops on the first error for any XML content, lenient
    // or not: the text after the error is dropped.
    std::string input = hex("EF BB BF") + "<a>" + hex("FF") + "</a>";

    auto lenient = makeDecoder(ContentType::XML);
    lenient->useLenientXMLDecoding();
    expectString(lenient->decodeAndFlush(asBytes(input)), u"<a>", "lenient");
    EXPECT_TRUE(lenient->sawError());

    auto strict = makeDecoder(ContentType::XML);
    expectString(strict->decodeAndFlush(asBytes(input)), u"<a>", "strict");
    EXPECT_TRUE(strict->sawError());
}

TEST(TextResourceDecoder, LenientXMLIsIgnoredOnTheDirectPathInputB)
{
    initialize();
    // Chunk 1 is buffered with its declaration, so it decodes leniently; chunk 2, once the source is the XML header,
    // is decoded without buffering and stops on its first error.
    std::string first = std::string { "<?xml version=\"1.0\" encoding=\"UTF-8\"?><r>" } + hex("FF");
    std::string second = "<a>" + hex("FF") + "</a></r>";

    auto lenient = makeDecoder(ContentType::XML);
    lenient->useLenientXMLDecoding();
    expectString(decode(lenient, first), u"<?xml version=\"1.0\" encoding=\"UTF-8\"?><r>\uFFFD", "lenient, chunk 1");
    expectString(decode(lenient, second), u"<a>", "lenient, chunk 2");
    expectEmpty(lenient->flush(), "lenient, flush");
    EXPECT_TRUE(lenient->sawError());

    auto strict = makeDecoder(ContentType::XML);
    expectString(decode(strict, first), u"<?xml version=\"1.0\" encoding=\"UTF-8\"?><r>", "strict, chunk 1");
    expectString(decode(strict, second), u"<a>", "strict, chunk 2");
    expectEmpty(strict->flush(), "strict, flush");
}

TEST(TextResourceDecoder, LenientXMLAppliesToTheBufferedPath)
{
    initialize();
    // With no encoding in the declaration, both chunks are buffered and decode leniently.
    auto lenient = makeDecoder(ContentType::XML);
    lenient->useLenientXMLDecoding();
    expectString(decode(lenient, std::string { "<?xml version=\"1.0\"?><r>" } + hex("FF")), u"<?xml version=\"1.0\"?><r>\uFFFD", "chunk 1");
    expectString(decode(lenient, "<a>" + hex("FF") + "</a></r>"), u"<a>\uFFFD</a></r>", "chunk 2");
    EXPECT_TRUE(lenient->sawError());

    auto strict = makeDecoder(ContentType::XML);
    expectString(decode(strict, std::string { "<?xml version=\"1.0\"?><r>" } + hex("FF")), u"<?xml version=\"1.0\"?><r>", "strict, chunk 1");
}

// The meta prescan through the decoder

TEST(TextResourceDecoder, MetaCharsetSetsTheEncoding)
{
    initialize();
    auto decoder = makeDecoder(ContentType::HTML);
    std::string document = "<html><head>" + withCharsetTag("utf-8") + "</head><body>" + hex("C3 A9") + "</body>";
    expectString(decode(decoder, document), u"<html><head><meta charset=\"utf-8\"></head><body>é</body>", "decode");
    EXPECT_EQ("UTF-8", nameOf(decoder.get()));
}

TEST(TextResourceDecoder, MetaHTTPEquivContentTypeSetsTheEncoding)
{
    initialize();
    auto decoder = makeDecoder(ContentType::HTML, "UTF-8"_s);
    std::string document = "<head><meta http-equiv=\"Content-Type\" content=\"text/html; charset=iso-8859-1\"></head>" + hex("E9");
    expectString(decode(decoder, document), widen("<head><meta http-equiv=\"Content-Type\" content=\"text/html; charset=iso-8859-1\"></head>") + u"é", "decode");
    EXPECT_EQ("windows-1252", nameOf(decoder.get()));
}

TEST(TextResourceDecoder, MetaCharsetMapsUserDefinedAndUTF16ToByteBasedEncodings)
{
    initialize();
    auto userDefined = makeDecoder(ContentType::HTML, "UTF-8"_s);
    expectString(decode(userDefined, withCharsetTag("x-user-defined") + hex("E9")), widen(withCharsetTag("x-user-defined")) + u"é", "x-user-defined");
    EXPECT_EQ("windows-1252", nameOf(userDefined.get()));

    auto utf16 = makeDecoder(ContentType::HTML, "windows-1252"_s);
    decode(utf16, withCharsetTag("utf-16le") + "<p>");
    EXPECT_EQ("UTF-8", nameOf(utf16.get()));
}

TEST(TextResourceDecoder, MetaCharsetAcrossChunksIsFoundIncrementally)
{
    initialize();
    auto decoder = makeDecoder(ContentType::HTML);
    expectBuffered(decode(decoder, "<html><head>"), "chunk 1");
    expectBuffered(decode(decoder, "<meta charset="), "chunk 2");
    EXPECT_EQ("windows-1252", nameOf(decoder.get()));
    expectString(decode(decoder, std::string { "\"utf-8\">" } + hex("C3 A9") + "</head>"), u"<html><head><meta charset=\"utf-8\">é</head>", "chunk 3");
    EXPECT_EQ("UTF-8", nameOf(decoder.get()));
    expectString(decode(decoder, "<p>ok"), u"<p>ok", "chunk 4");
}

TEST(TextResourceDecoder, MetaCharsetFoundBeyondTheFirstKilobyteWhileInTheHead)
{
    initialize();
    std::string head = "<html><head>";
    for (int i = 0; i < 60; ++i)
        head += "<link rel=\"x\" href=\"a\">";
    std::string document = head + withCharsetTag("utf-8") + "</head>" + hex("C3 A9");
    ASSERT_GT(head.size(), 1024u);
    auto decoder = makeDecoder(ContentType::HTML);
    auto whole = decoder->decode(asBytes(document));
    expectString(whole, widen(head) + widen(withCharsetTag("utf-8")) + u"</head>é", "one chunk");
    EXPECT_EQ("UTF-8", nameOf(decoder.get()));

    auto chunked = makeDecoder(ContentType::HTML);
    std::u16string joined;
    for (size_t offset = 0; offset < document.size(); offset += 300)
        joined += unitsOf(decode(chunked, std::string_view { document }.substr(offset, 300)));
    joined += unitsOf(chunked->flush());
    EXPECT_TRUE(joined == widen(head) + widen(withCharsetTag("utf-8")) + u"</head>é") << describe(joined);
    EXPECT_EQ("UTF-8", nameOf(chunked.get()));
}

TEST(TextResourceDecoder, MetaCharsetIsGivenUpAfterAKilobyteOutsideTheHead)
{
    initialize();
    std::string text(1100, 'a');
    // A meta tag after the head's end and 1,100 characters is not read.
    auto late = makeDecoder(ContentType::HTML);
    std::string lateDocument = "<html><body>" + text + withCharsetTag("utf-8") + hex("C3 A9");
    expectString(decode(late, lateDocument), widen("<html><body>" + text + withCharsetTag("utf-8")) + u"Ã©", "late");
    EXPECT_EQ("windows-1252", nameOf(late.get()));

    // Before 1,024 characters it is read, in the body too.
    auto early = makeDecoder(ContentType::HTML);
    std::string earlyDocument = "<html><body>" + std::string(500, 'a') + withCharsetTag("utf-8") + hex("C3 A9");
    expectString(decode(early, earlyDocument), widen("<html><body>" + std::string(500, 'a') + withCharsetTag("utf-8")) + u"é", "early");
    EXPECT_EQ("UTF-8", nameOf(early.get()));

    // Any end tag outside the list ends the head, </head> included.
    auto afterHead = makeDecoder(ContentType::HTML);
    std::string afterHeadDocument = "<html><head></head>" + text + withCharsetTag("utf-8") + hex("C3 A9");
    expectString(decode(afterHead, afterHeadDocument), widen("<html><head></head>" + text + withCharsetTag("utf-8")) + u"Ã©", "after the head");
    EXPECT_EQ("windows-1252", nameOf(afterHead.get()));
}

TEST(TextResourceDecoder, MetaCharsetWithAnInvalidNameLeavesTheDefault)
{
    initialize();
    auto decoder = makeDecoder(ContentType::HTML);
    expectBuffered(decode(decoder, withCharsetTag("no-such-encoding") + "<p>x"), "decode");
    EXPECT_EQ("windows-1252", nameOf(decoder.get()));
    expectString(decoder->flush(), widen(withCharsetTag("no-such-encoding") + "<p>x"), "flush");
}

TEST(TextResourceDecoder, MetaPrescanSkipsTheBytesBufferedBeforeItsParserExists)
{
    initialize();
    // The prescan's parser is made when the buffer first holds 8 bytes, and sees only that chunk and the next
    // ones, so a meta tag split by a first chunk shorter than 8 bytes is never read.
    auto decoder = makeDecoder(ContentType::HTML);
    expectBuffered(decode(decoder, "<meta"), "chunk 1");
    expectBuffered(decode(decoder, std::string { " charset=\"utf-8\">" } + hex("C3 A9")), "chunk 2");
    EXPECT_EQ("windows-1252", nameOf(decoder.get()));
    expectString(decoder->flush(), u"<meta charset=\"utf-8\">Ã©", "flush");

    auto whole = makeDecoder(ContentType::HTML);
    expectString(decode(whole, std::string { "<meta charset=\"utf-8\">" } + hex("C3 A9")), u"<meta charset=\"utf-8\">é", "the same text in one chunk");
    EXPECT_EQ("UTF-8", nameOf(whole.get()));
}

TEST(TextResourceDecoder, MetaTagYieldsToTheBOMAndToAnHTTPHeader)
{
    initialize();
    auto bom = makeDecoder(ContentType::HTML);
    expectString(decode(bom, hex("EF BB BF") + withCharsetTag("windows-1252") + hex("C3 A9")), widen(withCharsetTag("windows-1252")) + u"é", "BOM");
    EXPECT_EQ("UTF-8", nameOf(bom.get()));

    auto http = makeDecoder(ContentType::HTML);
    http->setEncoding(PAL::TextEncoding { "UTF-8"_s }, EncodingSource::HTTPHeader);
    expectString(decode(http, withCharsetTag("windows-1252") + hex("C3 A9")), widen(withCharsetTag("windows-1252")) + u"é", "HTTP header");
    EXPECT_EQ("UTF-8", nameOf(http.get()));
}

TEST(TextResourceDecoder, HTMLContinuesToTheMetaTagAfterAnXMLDeclaration)
{
    initialize();
    auto decoder = makeDecoder(ContentType::HTML);
    std::string document = "<?xml version=\"1.0\" encoding=\"windows-1252\"?><html><head>" + withCharsetTag("utf-8") + "</head><body>" + hex("C3 A9");
    expectString(decode(decoder, document), widen("<?xml version=\"1.0\" encoding=\"windows-1252\"?><html><head>" + withCharsetTag("utf-8") + "</head><body>") + u"é", "decode");
    EXPECT_EQ("UTF-8", nameOf(decoder.get()));

    auto onlyDeclaration = makeDecoder(ContentType::HTML, "UTF-8"_s);
    expectBuffered(decode(onlyDeclaration, "<?xml version=\"1.0\" encoding=\"windows-1252\"?><html><head></head>"), "no meta");
    EXPECT_EQ("windows-1252", nameOf(onlyDeclaration.get()));
}

// The Japanese detector

TEST(TextResourceDecoder, JapaneseDetectorGuessesFromTheBytes)
{
    initialize();
    auto shiftJIS = makeDecoder(ContentType::PlainText, "EUC-JP"_s, true);
    expectString(decode(shiftJIS, hex("82 A0 82 A2")), u"あい", "Shift_JIS");
    EXPECT_EQ(canonicalName("Shift_JIS"_s), nameOf(shiftJIS.get()));

    auto euc = makeDecoder(ContentType::PlainText, "Shift_JIS"_s, true);
    expectString(decode(euc, hex("A4 A2 A4 A4 A4 A6")), u"あいう", "EUC-JP");
    EXPECT_EQ(canonicalName("EUC-JP"_s), nameOf(euc.get()));

    auto jis = makeDecoder(ContentType::PlainText, "Shift_JIS"_s, true);
    expectString(decode(jis, hex("1B 24 42 24 22 1B 28 42")), u"あ", "ISO-2022-JP");
    EXPECT_EQ(canonicalName("ISO-2022-JP"_s), nameOf(jis.get()));

    // ESC ( I sets JIS and skips the escape.
    auto kana = makeDecoder(ContentType::PlainText, "Shift_JIS"_s, true);
    decode(kana, hex("1B 28 49 41 42"));
    EXPECT_EQ(canonicalName("ISO-2022-JP"_s), nameOf(kana.get()));
}

TEST(TextResourceDecoder, JapaneseDetectorKeepsTheDefaultWhenTheBytesDoNotDecide)
{
    initialize();
    // ASCII ties at zero: the default stays.
    auto ascii = makeDecoder(ContentType::PlainText, "EUC-JP"_s, true);
    expectString(decode(ascii, "hello world"), u"hello world", "ASCII");
    EXPECT_EQ(canonicalName("EUC-JP"_s), nameOf(ascii.get()));

    // The guess is made again on each chunk until one decides, then never again.
    expectString(decode(ascii, hex("82 A0 82 A2")), u"あい", "Shift_JIS after ASCII");
    EXPECT_EQ(canonicalName("Shift_JIS"_s), nameOf(ascii.get()));
    decode(ascii, hex("A4 A2 A4 A4 A4 A6"));
    EXPECT_EQ(canonicalName("Shift_JIS"_s), nameOf(ascii.get()));

    // The detector off, or a source other than the default, skips it.
    auto off = makeDecoder(ContentType::PlainText, "EUC-JP"_s, false);
    decode(off, hex("82 A0 82 A2"));
    EXPECT_EQ(canonicalName("EUC-JP"_s), nameOf(off.get()));

    auto chosen = makeDecoder(ContentType::PlainText, "EUC-JP"_s, true);
    chosen->setEncoding(PAL::TextEncoding { "EUC-JP"_s }, EncodingSource::UserChosen);
    decode(chosen, hex("82 A0 82 A2"));
    EXPECT_EQ(canonicalName("EUC-JP"_s), nameOf(chosen.get()));
}

TEST(TextResourceDecoder, JapaneseDetectorFollowsAParentFrameHintOnly)
{
    initialize();
    auto parent = makeDecoder(ContentType::PlainText, "EUC-JP"_s, true);
    decode(parent, hex("82 A0 82 A2"));
    ASSERT_EQ(canonicalName("Shift_JIS"_s), nameOf(parent.get()));

    auto hinted = makeDecoder(ContentType::PlainText, "EUC-JP"_s, true);
    hinted->setHintEncoding(parent.ptr());
    hinted->setEncoding(parent->encoding(), EncodingSource::ParentFrame);
    decode(hinted, hex("A4 A2 A4 A4 A4 A6"));
    EXPECT_EQ(canonicalName("EUC-JP"_s), nameOf(hinted.get()));

    auto unhinted = makeDecoder(ContentType::PlainText, "EUC-JP"_s, true);
    unhinted->setEncoding(parent->encoding(), EncodingSource::ParentFrame);
    decode(unhinted, hex("A4 A2 A4 A4 A4 A6"));
    EXPECT_EQ(canonicalName("Shift_JIS"_s), nameOf(unhinted.get()));
}

// setEncoding

TEST(TextResourceDecoder, CreateChoosesTheDefaultEncoding)
{
    initialize();
    EXPECT_EQ("windows-1252", nameOf(makeDecoder(ContentType::PlainText, "windows-1252"_s).get()));
    EXPECT_EQ("UTF-8", nameOf(makeDecoder(ContentType::PlainText, "UTF-8"_s).get()));
    EXPECT_EQ("windows-1252", nameOf(Decoder::create(ContentType::PlainText).get()));
    EXPECT_EQ("windows-1252", nameOf(makeDecoder(ContentType::HTML, "no-such-encoding"_s).get()));
    EXPECT_EQ("UTF-8", nameOf(makeDecoder(ContentType::XML, "windows-1252"_s).get()));
    EXPECT_EQ(canonicalName("EUC-JP"_s), nameOf(makeDecoder(ContentType::CSS, "EUC-JP"_s).get()));
    EXPECT_FALSE(makeDecoder(ContentType::HTML).get().usesEncodingDetector());
    EXPECT_TRUE(makeDecoder(ContentType::HTML, "windows-1252"_s, true).get().usesEncodingDetector());
    EXPECT_EQ(ContentType::XML, makeDecoder(ContentType::XML).get().contentType());
}

TEST(TextResourceDecoder, SetEncodingIgnoresAnInvalidEncoding)
{
    initialize();
    auto decoder = makeDecoder(ContentType::PlainText, "UTF-8"_s);
    PAL::TextEncoding invalid { "no-such-encoding"_s };
    ASSERT_FALSE(invalid.isValid());
    decoder->setEncoding(invalid, EncodingSource::UserChosen);
    EXPECT_EQ("UTF-8", nameOf(decoder.get()));
    expectString(decode(decoder, "abc"), u"abc", "decode");
}

TEST(TextResourceDecoder, SetEncodingMapsByteBasedEquivalentsForMetaXMLAndCSSSources)
{
    initialize();
    struct Case {
        EncodingSource source;
        const char* expectedForUTF16;
    };
    static constexpr std::array cases {
        Case { EncodingSource::Default, "UTF-16LE" },
        Case { EncodingSource::AutoDetected, "UTF-16LE" },
        Case { EncodingSource::XMLHeader, "UTF-8" },
        Case { EncodingSource::MetaTag, "UTF-8" },
        Case { EncodingSource::CSSCharset, "UTF-8" },
        Case { EncodingSource::HTTPHeader, "UTF-16LE" },
        Case { EncodingSource::UserChosen, "UTF-16LE" },
        Case { EncodingSource::ParentFrame, "UTF-16LE" },
    };
    for (auto& testCase : cases) {
        auto decoder = makeDecoder(ContentType::PlainText);
        decoder->setEncoding(PAL::TextEncoding { "UTF-16LE"_s }, testCase.source);
        EXPECT_EQ(std::string { testCase.expectedForUTF16 }, nameOf(decoder.get())) << "source " << static_cast<int>(testCase.source);

        auto big = makeDecoder(ContentType::PlainText);
        big->setEncoding(PAL::TextEncoding { "UTF-16BE"_s }, testCase.source);
        EXPECT_EQ(std::string { testCase.expectedForUTF16 == std::string_view { "UTF-8" } ? "UTF-8" : "UTF-16BE" }, nameOf(big.get())) << "source " << static_cast<int>(testCase.source);
    }

    // x-user-defined becomes windows-1252 from a meta tag only.
    auto meta = makeDecoder(ContentType::PlainText, "UTF-8"_s);
    meta->setEncoding(PAL::TextEncoding { "x-user-defined"_s }, EncodingSource::MetaTag);
    EXPECT_EQ("windows-1252", nameOf(meta.get()));
    auto xml = makeDecoder(ContentType::PlainText, "UTF-8"_s);
    xml->setEncoding(PAL::TextEncoding { "x-user-defined"_s }, EncodingSource::XMLHeader);
    EXPECT_EQ("x-user-defined", nameOf(xml.get()));
    auto chosen = makeDecoder(ContentType::PlainText, "UTF-8"_s);
    chosen->setEncoding(PAL::TextEncoding { "x-user-defined"_s }, EncodingSource::UserChosen);
    EXPECT_EQ("x-user-defined", nameOf(chosen.get()));
}

TEST(TextResourceDecoder, SetEncodingDropsTheCodecSoTheNextChunkUsesTheNewEncoding)
{
    initialize();
    auto decoder = makeDecoder(ContentType::PlainText);
    expectString(decode(decoder, "abc" + hex("E9")), u"abcé", "first chunk");
    decoder->setEncoding(PAL::TextEncoding { "UTF-8"_s }, EncodingSource::UserChosen);
    expectString(decode(decoder, hex("C3 A9")), u"é", "second chunk");
    EXPECT_EQ("UTF-8", nameOf(decoder.get()));
}

TEST(TextResourceDecoder, EncodingForURLParsingGivesNullForUTF8AndNonByteBasedEncodings)
{
    initialize();
    auto latin1 = makeDecoder(ContentType::PlainText);
    auto pointer = latin1->encodingForURLParsing();
    ASSERT_NE(nullptr, pointer);
    EXPECT_EQ("windows-1252", nameOf(*pointer));

    EXPECT_EQ(nullptr, makeDecoder(ContentType::PlainText, "UTF-8"_s)->encodingForURLParsing());

    auto utf16 = makeDecoder(ContentType::PlainText);
    utf16->setEncoding(PAL::TextEncoding { "UTF-16LE"_s }, EncodingSource::UserChosen);
    EXPECT_EQ(nullptr, utf16->encodingForURLParsing());
}

// charsetWouldChangeEncoding

TEST(TextResourceDecoder, CharsetWouldChangeEncodingComparesTheContentTypesDefaultEncoding)
{
    initialize();
    auto latin1 = makeDecoder(ContentType::PlainText);
    EXPECT_FALSE(latin1->charsetWouldChangeEncoding("windows-1252"_s));
    EXPECT_FALSE(latin1->charsetWouldChangeEncoding("latin1"_s));
    EXPECT_TRUE(latin1->charsetWouldChangeEncoding("utf-8"_s));
    // An invalid charset is the Latin-1 default.
    EXPECT_FALSE(latin1->charsetWouldChangeEncoding("no-such-encoding"_s));

    auto utf8 = makeDecoder(ContentType::HTML, "UTF-8"_s);
    EXPECT_FALSE(utf8->charsetWouldChangeEncoding("UTF-8"_s));
    EXPECT_TRUE(utf8->charsetWouldChangeEncoding("windows-1252"_s));
    EXPECT_TRUE(utf8->charsetWouldChangeEncoding("no-such-encoding"_s));

    // For XML the charset is ignored: the default is UTF-8.
    auto xml = makeDecoder(ContentType::XML);
    EXPECT_FALSE(xml->charsetWouldChangeEncoding("windows-1252"_s));
    EXPECT_FALSE(xml->charsetWouldChangeEncoding("UTF-8"_s));
    xml->setEncoding(PAL::TextEncoding { "windows-1252"_s }, EncodingSource::UserChosen);
    EXPECT_TRUE(xml->charsetWouldChangeEncoding("windows-1252"_s));
    EXPECT_TRUE(xml->charsetWouldChangeEncoding("UTF-8"_s));

    // createUTF8 never changes.
    auto always = Decoder::createUTF8();
    EXPECT_FALSE(always->charsetWouldChangeEncoding("windows-1252"_s));
    EXPECT_FALSE(always->charsetWouldChangeEncoding("UTF-8"_s));
}

// contentTypeForMIMEType

TEST(TextResourceDecoder, ContentTypeForMIMEType)
{
    initialize();
    auto contentType = [](WTF::ASCIILiteral mimeType) {
        return Decoder::contentTypeForMIMEType(WTF::String { mimeType });
    };
    EXPECT_TRUE(ContentType::CSS == contentType("text/css"_s));
    EXPECT_TRUE(ContentType::HTML == contentType("text/html"_s));
    EXPECT_TRUE(ContentType::XML == contentType("text/xml"_s));
    EXPECT_TRUE(ContentType::XML == contentType("application/xml"_s));
    EXPECT_TRUE(ContentType::XML == contentType("application/xhtml+xml"_s));
    EXPECT_TRUE(ContentType::XML == contentType("image/svg+xml"_s));
    EXPECT_TRUE(ContentType::XML == contentType("application/x-foo+xml"_s));
    EXPECT_TRUE(ContentType::XML == contentType("text/xsl"_s));
    EXPECT_TRUE(ContentType::PlainText == contentType("text/plain"_s));
    EXPECT_TRUE(ContentType::PlainText == contentType("application/json"_s));
    EXPECT_TRUE(ContentType::PlainText == contentType("text/javascript"_s));
    EXPECT_TRUE(ContentType::PlainText == contentType("application/octet-stream"_s));
    EXPECT_TRUE(ContentType::PlainText == contentType("text/xml-external-parsed-entity"_s));
}

// decodeAndFlush and textFromUTF8

TEST(TextResourceDecoder, DecodeAndFlushJoinsTheDecodeAndTheFlush)
{
    initialize();
    auto decoder = makeDecoder(ContentType::PlainText);
    // Two bytes are held by the BOM check and come out of the flush.
    expectString(decoder->decodeAndFlush(asBytes("ab")), u"ab", "short input");
    expectString(decoder->decodeAndFlush(asBytes("hello" + hex("E9"))), u"helloé", "long input");
    expectString(decoder->decodeAndFlush(asBytes(hex("EF BB BF") + "z")), u"z", "BOM after a flush");
    EXPECT_EQ("UTF-8", nameOf(decoder.get()));
    // The encoding stays after the flush.
    expectString(decoder->decodeAndFlush(asBytes(hex("E9"))), u"\uFFFD", "kept encoding");
    EXPECT_TRUE(decoder->decodeAndFlush(asBytes("")).isEmpty());
    EXPECT_FALSE(decoder->decodeAndFlush(asBytes("")).isNull());
}

TEST(TextResourceDecoder, TextFromUTF8DecodesLikeCreateUTF8)
{
    initialize();
    expectString(Decoder::textFromUTF8(asBytes(hex("EF BB BF") + "hi")), u"hi", "BOM");
    expectString(Decoder::textFromUTF8(asBytes("caf" + hex("C3 A9"))), u"café", "two-byte sequence");
    expectString(Decoder::textFromUTF8(asBytes(hex("E2 82 AC"))), u"€", "three-byte sequence");
    expectString(Decoder::textFromUTF8(asBytes(hex("F0 9F 98 80"))), u"\U0001F600", "four-byte sequence");
    expectString(Decoder::textFromUTF8(asBytes(hex("FF") + "a")), u"\uFFFDa", "invalid byte");
    expectString(Decoder::textFromUTF8(asBytes(std::string_view { "\xFF\xFE" "A\0", 4 })), std::u16string_view { u"\uFFFD\uFFFDA\0", 4 }, "UTF-16 BOM bytes");
    EXPECT_TRUE(Decoder::textFromUTF8(asBytes("")).isEmpty());
}

// TextEncoderStreamEncoder

TEST(TextResourceDecoder, StreamEncoderEncodesEightBitAndSixteenBitStrings)
{
    initialize();
    auto encoder = WebCore::TextEncoderStreamEncoder::create();
    expectNull(encoder->encode(WTF::String { ""_s }), "empty string");
    expectNull(encoder->encode(WTF::String { }), "null string");
    expectBytes(encoder->encode("abc"_s), { 0x61, 0x62, 0x63 }, "ASCII");
    expectBytes(encoder->encode(stringOfLatin1({ 'a', 0xE9, 'z' })), { 0x61, 0xC3, 0xA9, 0x7A }, "8-bit with a Latin-1 character");
    expectBytes(encoder->encode(stringOfUnits({ 0x20AC, 'x' })), { 0xE2, 0x82, 0xAC, 0x78 }, "16-bit");
    expectBytes(encoder->encode(stringOfUnits({ 0xD83D, 0xDE00 })), { 0xF0, 0x9F, 0x98, 0x80 }, "a surrogate pair");
    expectNull(encoder->flush(), "flush with nothing pending");
}

TEST(TextResourceDecoder, StreamEncoderCarriesALeadSurrogateAcrossChunks)
{
    initialize();
    auto encoder = WebCore::TextEncoderStreamEncoder::create();
    expectBytes(encoder->encode(stringOfUnits({ 'a', 0xD83D })), { 0x61 }, "chunk 1, the lead is held");
    expectBytes(encoder->encode(stringOfUnits({ 0xDE00 })), { 0xF0, 0x9F, 0x98, 0x80 }, "chunk 2, the trail joins it");
    expectNull(encoder->flush(), "flush after the pair");

    auto alone = WebCore::TextEncoderStreamEncoder::create();
    expectNull(alone->encode(stringOfUnits({ 0xD83D })), "a lone lead writes nothing");
    expectNull(alone->encode(WTF::String { ""_s }), "an empty chunk keeps the lead");
    expectBytes(alone->encode(stringOfUnits({ 0xDE00 })), { 0xF0, 0x9F, 0x98, 0x80 }, "the trail after the empty chunk");
}

TEST(TextResourceDecoder, StreamEncoderWritesTheReplacementForLoneSurrogates)
{
    initialize();
    auto lead = WebCore::TextEncoderStreamEncoder::create();
    expectNull(lead->encode(stringOfUnits({ 0xD83D })), "held lead");
    expectBytes(lead->encode(stringOfLatin1({ 'b' })), { 0xEF, 0xBF, 0xBD, 0x62 }, "lead then a non-trail");

    auto trail = WebCore::TextEncoderStreamEncoder::create();
    expectBytes(trail->encode(stringOfUnits({ 0xDE00 })), { 0xEF, 0xBF, 0xBD }, "lone trail");
    expectBytes(trail->encode(stringOfUnits({ 'a', 0xDE00, 'b' })), { 0x61, 0xEF, 0xBF, 0xBD, 0x62 }, "trail between characters");

    auto twoLeads = WebCore::TextEncoderStreamEncoder::create();
    expectBytes(twoLeads->encode(stringOfUnits({ 0xD83D, 0xD83D })), { 0xEF, 0xBF, 0xBD }, "lead then lead");
    expectBytes(twoLeads->flush(), { 0xEF, 0xBF, 0xBD }, "flush of the second lead");

    auto pending = WebCore::TextEncoderStreamEncoder::create();
    expectBytes(pending->encode(stringOfUnits({ 'x', 0xD83D })), { 0x78 }, "text then a lead");
    expectBytes(pending->flush(), { 0xEF, 0xBF, 0xBD }, "flush with a lead pending");
    // Flush does not clear the pending lead.
    expectBytes(pending->flush(), { 0xEF, 0xBF, 0xBD }, "second flush");
}

} // namespace TestWebKitAPI
