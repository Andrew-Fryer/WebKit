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

#if ENABLE(MEDIA_SOURCE)

#include <WebCore/ISOBMFFTrackInfoParser.h>
#include <WebCore/MediaParsersCxxBridging.h>
#include <WebCore/PlatformMediaError.h>
#include <WebCore/SourceBufferParser.h>
#include <wtf/Function.h>
#include <wtf/Ref.h>
#include <wtf/RefCountable.h>
#include <wtf/TZoneMalloc.h>
#include <wtf/Vector.h>

namespace WebCore {

class SharedBuffer;

// FIXME: Move this state and the walk back into ISOBMFFPreParser's members when its callbacks take their arguments by value.
struct ISOBMFFPreParserState {
    enum class Phase : uint8_t {
        WaitingForSegment,
        ParsingInitSegment,
        ParsingMediaSegment,
    };
    Phase phase { Phase::WaitingForSegment };
    bool firstInitializationSegmentReceived { false };
    bool capturingMoovBody { false };
    uint64_t remainingBytesInCurrentBox { 0 };
    MediaParserByteVector pendingHeaderBytes;
    MediaParserByteVector moovBuffer;
};

// FIXME: (rdar://192229333) A Swift @implementation member cannot take a move-only C++ type or an rvalue reference; this goes when it can.
using ISOBMFFPreParserStateArgument = WTF::MoveOnlyArgument<ISOBMFFPreParserState>;

struct ISOBMFFAppendEvent {
    enum class Kind : uint8_t { Forward, TrackInfo };
    Kind kind { Kind::Forward };
    uint8_t flags { 0 };
    uint64_t start { 0 };
    uint64_t end { 0 };
    MediaParserByteVector moovBody;
};

struct ISOBMFFAppendResult {
    ISOBMFFPreParserState state;
    Vector<ISOBMFFAppendEvent> events;
    bool parsingError { false };
};

// Lightweight ISO-BMFF pre-parser implementing the MSE Segment Parser Loop
// state machine. Walks box headers to detect initialization
// and media segment boundaries without parsing box contents.
//
// We intentionally do not reuse ISOBox::peekBox here because it requires
// JSC::DataView, which routes through Gigacage — accessing non-Gigacaged
// memory (e.g. from SharedBuffer) causes EXC_BAD_ACCESS. See rdar://171573373.
class WEBCORE_EXPORT ISOBMFFPreParser {
    WTF_MAKE_TZONE_ALLOCATED_EXPORT(ISOBMFFPreParser, WEBCORE_EXPORT);
    WTF_MAKE_NONCOPYABLE(ISOBMFFPreParser);
public:
    using AppendFlags = SourceBufferParser::AppendFlags;
    using ForwardDataCallback = Function<void(Ref<const SharedBuffer>&&, AppendFlags)>;
    using TrackInfoCallback = Function<void(Vector<ISOBMFFTrackInfoParser::TrackEditInfo>&&)>;

    explicit ISOBMFFPreParser(ForwardDataCallback&&, TrackInfoCallback&& = { });

    std::expected<void, PlatformMediaError> appendData(Ref<const SharedBuffer>&&, AppendFlags = AppendFlags::None);

    // Resets the segment parser loop state. Does NOT clear
    // firstInitializationSegmentReceived per the MSE spec
    // (abort() resets the parser but remembers that init was received).
    void reset();

private:
    ForwardDataCallback m_forwardDataCallback;
    TrackInfoCallback m_trackInfoCallback;
    ISOBMFFPreParserState m_parserState;
};

ISOBMFFPreParserState isoBMFFPreParserResetImpl(ISOBMFFPreParserStateArgument);
ISOBMFFAppendResult isoBMFFPreParserAppendDataImpl(ISOBMFFPreParserStateArgument, MediaParserBytes pendingBytes, MediaParserBytes segment, uint8_t flags, bool hasTrackInfoCallback);

} // namespace WebCore

#endif // ENABLE(MEDIA_SOURCE)
