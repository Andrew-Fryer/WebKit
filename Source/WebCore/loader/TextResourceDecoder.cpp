/*
    Copyright (C) 1999 Lars Knoll (knoll@mpi-hd.mpg.de)
    Copyright (C) 2003-2017 Apple Inc. All rights reserved.
    Copyright (C) 2005, 2006, 2007 Alexey Proskuryakov (ap@nypop.com)

    This library is free software; you can redistribute it and/or
    modify it under the terms of the GNU Library General Public
    License as published by the Free Software Foundation; either
    version 2 of the License, or (at your option) any later version.

    This library is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
    Library General Public License for more details.

    You should have received a copy of the GNU Library General Public License
    along with this library; see the file COPYING.LIB.  If not, write to
    the Free Software Foundation, Inc., 51 Franklin Street, Fifth Floor,
    Boston, MA 02110-1301, USA.
*/


#include "config.h"
#include "TextResourceDecoder.h"

#include "HTMLMetaCharsetParser.h"
#include "HTTPParsers.h"
#include "Logging.h"
#include "MIMETypeRegistry.h"
#include "WebCore-Swift.h"
#include <pal/text/TextCodec.h>
#include <pal/text/TextEncoding.h>
#include <pal/text/TextEncodingDetector.h>
#include <pal/text/TextEncodingRegistry.h>
#include <wtf/text/MakeString.h>

namespace WebCore {

TextResourceDecoder::ContentType TextResourceDecoder::contentTypeForMIMEType(const String& mimeType)
{
    ASSERT(mimeType == extractMIMETypeFromMediaType(mimeType));

    if (mimeType == "text/css"_s)
        return ContentType::CSS;
    if (mimeType == "text/html"_s)
        return ContentType::HTML;
    if (MIMETypeRegistry::isXMLMIMEType(mimeType) || mimeType == "text/xsl"_s)
        return ContentType::XML;
    return ContentType::PlainText;
}

PAL::TextEncoding TextResourceDecoder::defaultEncoding(ContentType contentType, const PAL::TextEncoding& specifiedDefaultEncoding)
{
    // Despite 8.5 "Text/xml with Omitted Charset" of RFC 3023, we assume UTF-8 instead of US-ASCII
    // for text/xml. This matches Firefox.
    if (contentType == ContentType::XML)
        return PAL::UTF8Encoding();
    if (!specifiedDefaultEncoding.isValid())
        return PAL::Latin1Encoding();
    return specifiedDefaultEncoding;
}

inline TextResourceDecoder::TextResourceDecoder(ContentType contentType, const PAL::TextEncoding& encoding, bool usesEncodingDetector)
    : m_contentType(contentType)
    , m_encoding(encoding)
    , m_usesEncodingDetector(usesEncodingDetector)
{
}

inline TextResourceDecoder::TextResourceDecoder()
    : m_contentType(ContentType::PlainText)
    , m_encoding(PAL::UTF8Encoding())
    , m_alwaysUseUTF8(true)
{
}

Ref<TextResourceDecoder> TextResourceDecoder::create(ContentType contentType, const PAL::TextEncoding& encoding, bool usesEncodingDetector)
{
    return adoptRef(*new TextResourceDecoder(contentType, defaultEncoding(contentType, encoding), usesEncodingDetector));
}

TextResourceDecoder::~TextResourceDecoder() = default;

Ref<TextResourceDecoder> TextResourceDecoder::createUTF8()
{
    return adoptRef(*new TextResourceDecoder);
}

String TextResourceDecoder::textFromUTF8(std::span<const uint8_t> data)
{
    return createUTF8()->decodeAndFlush(data);
}

bool TextResourceDecoder::checkForMetaCharset(std::span<const uint8_t> data NOESCAPE)
{
    if (!m_charsetParser)
        m_charsetParser = makeUnique<HTMLMetaCharsetParser>();
    if (!m_charsetParser->checkForMetaCharset(data))
        return false;

    setEncoding(m_charsetParser->encoding(), EncodingSource::MetaTag);
    m_charsetParser = nullptr;
    m_checkedForHeadCharset = true;
    return true;
}

// FIXME: Remove this forwarder when TextResourceDecoder's callers are Swift.
String TextResourceDecoder::decode(std::span<const uint8_t> data)
{
    return decodeTextResource(this, data);
}

PAL::TextEncoding TextResourceDecoder::detectEncoding(std::span<const uint8_t> data NOESCAPE) const
{
    PAL::TextEncoding detectedEncoding;
    if (!detectTextEncoding(data, m_parentFrameAutoDetectedEncoding, &detectedEncoding))
        return { };
    return detectedEncoding;
}

String TextResourceDecoder::decodeAndFlush(std::span<const uint8_t> data)
{
    auto decoded = decode(data);
    auto result = tryMakeString(decoded, flush());
    if (result.isNull())
        RELEASE_LOG_ERROR(TextDecoding, "TextResourceDecoder::decodeAndFlush() failed, size too large (%zu)", data.size());
    return result;
}

const PAL::TextEncoding* TextResourceDecoder::encodingForURLParsing()
{
    // For UTF-{7,16,32}, we want to use UTF-8 for the query part as
    // we do when submitting a form. A form with GET method
    // has its contents added to a URL as query params and it makes sense
    // to be consistent.
    auto& encoding = m_encoding.encodingForFormSubmissionOrURLParsing();
    if (encoding == PAL::UTF8Encoding())
        return nullptr;
    return &encoding;
}

}
