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
#include "ISOBMFFPreParser.h"

#if ENABLE(MEDIA_SOURCE)

#include "SharedBuffer.h"

namespace WebCore {

WTF_MAKE_TZONE_ALLOCATED_IMPL(ISOBMFFPreParser);

ISOBMFFPreParser::ISOBMFFPreParser(ForwardDataCallback&& forwardCallback, TrackInfoCallback&& trackInfoCallback)
    : m_forwardDataCallback(WTF::move(forwardCallback))
    , m_trackInfoCallback(WTF::move(trackInfoCallback))
{
}

void ISOBMFFPreParser::reset()
{
    m_parserState = isoBMFFPreParserResetImpl(WTF::move(m_parserState));
}

std::expected<void, PlatformMediaError> ISOBMFFPreParser::appendData(
    Ref<const SharedBuffer>&& segment, AppendFlags callerFlags)
{
    if (segment->isEmpty())
        return { };

    // Take ownership of any leftover pending header bytes from the previous
    // call. They form a (≤15 byte) prefix of the conceptual data we walk; we
    // splice across them and the new segment without copying segment's bytes.
    auto pendingBytes = WTF::move(m_parserState.pendingHeaderBytes);
    auto pendingSize = pendingBytes.size();
    auto totalSize = pendingSize + segment->size();

    auto result = isoBMFFPreParserAppendDataImpl(WTF::move(m_parserState), { pendingBytes.span() }, { segment->span() }, static_cast<uint8_t>(callerFlags), !!m_trackInfoCallback);
    m_parserState = WTF::move(result.state);

    for (auto& event : result.events) {
        if (event.kind == ISOBMFFAppendEvent::Kind::TrackInfo) {
            if (m_trackInfoCallback)
                m_trackInfoCallback(ISOBMFFTrackInfoParser::parseMoovBody(event.moovBody.span()));
            continue;
        }

        // Forward the conceptual range [start, end). When it straddles the
        // pending/segment boundary, send two SharedBuffers — the pending side as
        // a fresh small buffer (≤15 bytes), the segment side as a zero-copy view.
        RELEASE_ASSERT(event.start < event.end && event.end <= totalSize);
        size_t start = event.start;
        size_t end = event.end;
        auto flags = static_cast<AppendFlags>(event.flags);
        if (start >= pendingSize) {
            m_forwardDataCallback(segment->getContiguousData(start - pendingSize, end - start), flags);
            continue;
        }
        if (end <= pendingSize) {
            m_forwardDataCallback(SharedBuffer::create(pendingBytes.span().subspan(start, end - start)), flags);
            continue;
        }
        auto pendingPart = pendingSize - start;
        m_forwardDataCallback(SharedBuffer::create(pendingBytes.span().subspan(start, pendingPart)), flags);
        m_forwardDataCallback(segment->getContiguousData(0, end - pendingSize), flags);
    }

    if (result.parsingError)
        return makeUnexpected(PlatformMediaError::ParsingError);
    return { };
}

} // namespace WebCore

#endif // ENABLE(MEDIA_SOURCE)
