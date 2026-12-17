/*
 * Copyright (C) 2006-2017 Apple Inc. All rights reserved.
 * Copyright (C) 2007-2009 Torch Mobile, Inc.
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
#include "TextEncodingRegistry.h"

#include "Logging.h"
#include "PALSwiftBoundaryTypes.h"
#include "TextCodecICU.h"
#include "TextEncoding.h"
#include <wtf/ASCIICType.h>
#include <wtf/StdLibExtras.h>
#include <wtf/text/CString.h>

namespace PAL {

// The name of the ICU converter for `name`, or null for an encoding ICU has none for. The name is a string of ICU's alias
// table, which lives as long as libicu is loaded, never the result of ucnv_getName.
static const char* icuConverterName(ASCIILiteral name)
{
    UErrorCode error = U_ZERO_ERROR;
    const char* canonicalConverterName = ucnv_getCanonicalName(name, "IANA", &error);
    if (!canonicalConverterName) {
        // A name ICU has no IANA alias for, such as EUC-TW: its first alias is the converter's name.
        // ucnv_getCanonicalName may have set an error for the name it did not find; ucnv_getAlias needs a clean one.
        error = U_ZERO_ERROR;
        canonicalConverterName = ucnv_getAlias(name, 0, &error);
        if (!U_SUCCESS(error))
            canonicalConverterName = nullptr;
    }
    return canonicalConverterName;
}

ASCIILiteral resolveICUConverterName(ASCIILiteral name)
{
    if (const char* canonicalConverterName = icuConverterName(name)) {
        // ucnv_getCanonicalName() and ucnv_getAlias() return a static string owned by libicu so the call to
        // ASCIILiteral::fromLiteralUnsafe() should be safe.
        return ASCIILiteral::fromLiteralUnsafe(canonicalConverterName);
    }
    RELEASE_LOG_ERROR(TextEncoding, "Can't find codec for valid encoding %" PUBLIC_LOG_STRING ". Will default to UTF-8.", name.characters());
    return { };
}

std::unique_ptr<TextCodec> newTextCodec(const TextEncoding& encoding)
{
    // The registry gives an encoding ICU has no converter for the UTF-8 codec (resolveICUConverterName), so every encoding
    // that comes here has one.
    ASSERT(encoding.isValid());
    // The converter name was resolved once, when the registry built the encoding's entry.
    auto lookup = encoding.lookup();
    RELEASE_ASSERT(!lookup.icuConverterName.isNull());
    return makeUnique<TextCodecICU>(lookup.icuConverterName, lookup.backslashAsCurrencySymbol);
}

TextCodecID textCodecID(const TextEncoding& encoding)
{
    ASSERT(encoding.isValid());
    return encoding.lookup().codecID;
}

String defaultTextEncodingNameForSystemLanguage()
{
#if PLATFORM(COCOA)
    String systemEncodingName = CFStringConvertEncodingToIANACharSetName(webDefaultCFStringEncoding());

    // CFStringConvertEncodingToIANACharSetName() returns cp949 for kTextEncodingDOSKorean AKA "extended EUC-KR" AKA windows-949.
    // ICU uses this name for a different encoding, so we need to change the name to a value that actually gives us windows-949.
    // In addition, this value must match what is used in Safari, see <rdar://problem/5579292>.
    // On some OS versions, the result is CP949 (uppercase).
    if (equalLettersIgnoringASCIICase(systemEncodingName, "cp949"_s))
        systemEncodingName = "ks_c_5601-1987"_s;

    // CFStringConvertEncodingToIANACharSetName() returns cp874 for kTextEncodingDOSThai, AKA windows-874.
    // Since "cp874" alias is not standard (https://encoding.spec.whatwg.org/#names-and-labels), map to
    // "dos-874" instead.
    if (equalLettersIgnoringASCIICase(systemEncodingName, "cp874"_s))
        systemEncodingName = "dos-874"_s;

    return systemEncodingName;
#else
    return "ISO-8859-1"_s;
#endif
}

} // namespace PAL
