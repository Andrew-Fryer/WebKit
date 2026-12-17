/*
 * Copyright (C) 2010 Google Inc. All rights reserved.
 * Copyright (C) 2015-2017 Apple Inc. All rights reserved.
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
#include "HTMLMetaCharsetParser.h"

#include "HTMLNames.h"
#include <wtf/TZoneMallocInlines.h>

#include "HTMLMicrosyntaxesSwiftTypes.h"
#include "WebCore-Swift.h"

namespace WebCore {

WTF_MAKE_TZONE_ALLOCATED_IMPL(HTMLMetaCharsetParser);

using namespace HTMLNames;

PAL::TextEncoding HTMLMetaCharsetParser::encodingFromMetaAttributes(std::span<const std::pair<StringView, StringView>> attributes)
{
    HTMLMicrosyntaxMetaCharsetScan scan { };
    for (unsigned index = 0; index < attributes.size(); ++index) {
        auto& [name, value] = attributes[index];
        bool continues = name.is8Bit()
            ? (value.is8Bit() ? htmlMicrosyntaxScanMetaCharsetAttributeName8Value8(scan, index, name.span8(), value.span8()) : htmlMicrosyntaxScanMetaCharsetAttributeName8Value16(scan, index, name.span8(), value.span16()))
            : (value.is8Bit() ? htmlMicrosyntaxScanMetaCharsetAttributeName16Value8(scan, index, name.span16(), value.span8()) : htmlMicrosyntaxScanMetaCharsetAttributeName16Value16(scan, index, name.span16(), value.span16()));
        if (!continues)
            break;
    }
    if (!scan.hasEncoding)
        return PAL::TextEncoding();
    RELEASE_ASSERT(scan.attribute < attributes.size());
    return attributes[scan.attribute].second.substring(scan.start, scan.length);
}

bool HTMLMetaCharsetParser::checkForMetaCharset(std::span<const uint8_t> data)
{
    if (m_doneChecking)
        return true;

    ASSERT(!m_encoding.isValid());

    m_encoding = htmlMetaCharsetPrescan(m_tokenizer, m_input, data, m_inHeadSection, m_doneChecking);
    return m_doneChecking;
}

}
