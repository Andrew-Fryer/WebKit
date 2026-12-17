/*
 * Copyright (C) 2003 Lars Knoll (knoll@kde.org)
 * Copyright (C) 2005 Allan Sandfeld Jensen (kde@carewolf.com)
 * Copyright (C) 2004-2012, 2016, 2026 Apple Inc. All rights reserved.
 * Copyright (C) 2007 Nicholas Shanks <webkit@nickshanks.com>
 * Copyright (C) 2008 Eric Seidel <eric@webkit.org>
 * Copyright (C) 2009 Torch Mobile Inc. All rights reserved. (http://www.torchmobile.com/)
 * Copyright (C) 2012 Adobe Systems Incorporated. All rights reserved.
 * Copyright (C) 2012 Intel Corporation. All rights reserved.
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Library General Public
 * License as published by the Free Software Foundation; either
 * version 2 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Library General Public License for more details.
 *
 * You should have received a copy of the GNU Library General Public License
 * along with this library; see the file COPYING.LIB.  If not, write to
 * the Free Software Foundation, Inc., 51 Franklin Street, Fifth Floor,
 * Boston, MA 02110-1301, USA.
 */

#include "config.h"
#include "CSSMarkup.h"

#include "CSSPropertyParser.h"
#include "WebCore-Swift.h"
#include <cstdint>
#include <wtf/text/StringBuilder.h>

namespace WebCore {

// FIXME: Move StringView entry points to Swift when StringView imports directly without span dispatch.
void serializeIdentifier(StringBuilder& appendTo, StringView identifier, ShouldSkipStartChecks skipStartChecks)
{
    bool skip = skipStartChecks == ShouldSkipStartChecks::Yes;
    if (identifier.is8Bit()) {
        auto span = identifier.span8();
        if (!span.empty() && !appendTo.isEmpty() && appendTo.is8Bit()) {
            auto dest = appendTo.span8();
            auto srcStart = reinterpret_cast<uintptr_t>(span.data());
            auto srcEnd = srcStart + span.size();
            auto destStart = reinterpret_cast<uintptr_t>(dest.data());
            auto destEnd = destStart + dest.size();
            if (srcStart < destEnd && destStart < srcEnd) [[unlikely]] {
                auto ownedCopy = identifier.toString();
                cssomSerializeIdentifier8(appendTo, ownedCopy.span8(), skip);
                return;
            }
        }
        cssomSerializeIdentifier8(appendTo, span, skip);
        return;
    }
    appendTo.append(cssomSerializeIdentifier16(identifier.span16(), skip));
}

void serializeString(StringBuilder& appendTo, StringView string)
{
    appendTo.append(serializeString(string));
}

String serializeString(StringView string)
{
    return string.is8Bit() ? cssomSerializeString8(string.span8()) : cssomSerializeString16(string.span16());
}

void serializeURLTokenValue(StringBuilder& appendTo, StringView string)
{
    appendTo.append(string.is8Bit() ? cssomSerializeURLTokenValue8(string.span8()) : cssomSerializeURLTokenValue16(string.span16()));
}

static bool shouldQuoteFontFamily(StringView string)
{
    auto stringID = cssValueKeywordID(string);
    return string.is8Bit() ? cssomShouldQuoteFontFamily8(string.span8(), stringID) : cssomShouldQuoteFontFamily16(string.span16(), stringID);
}

void serializeFontFamily(StringBuilder& builder, StringView string)
{
    if (shouldQuoteFontFamily(string)) {
        serializeString(builder, string);
        return;
    }
    builder.append(string);
}

String serializeFontFamily(const String& string)
{
    if (shouldQuoteFontFamily(string))
        return serializeString(string);
    return string;
}

} // namespace WebCore
