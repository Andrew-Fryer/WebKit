/*
 * Copyright (C) 2020 Apple Inc. All rights reserved.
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

#include <WebCore/ISOBMFFPreParser.h>
#include <WebCore/ISOBMFFTrackInfoParser.h>
#include <WebCore/Logging.h>
#include <WebCore/MediaSourceConfiguration.h>
#include <WebCore/SourceBufferParser.h>
#include <wtf/Box.h>
#include <wtf/HashMap.h>
#include <wtf/LoggerHelper.h>
#include <wtf/MediaTime.h>
#include <wtf/RefCountable.h>
#include <wtf/SwiftBridging.h>
#include <wtf/ThreadSafeWeakPtr.h>
#include <wtf/TypeCasts.h>
#include <wtf/Vector.h>
#include <wtf/WeakPtr.h>

OBJC_CLASS AVAsset;
OBJC_CLASS AVStreamDataParser;
OBJC_CLASS NSData;
OBJC_CLASS AVAssetTrack;
OBJC_PROTOCOL(WebAVStreamDataParserListening);

#ifdef __OBJC__
// FIXME: Move this to Swift when the Objective-C++ that holds the listener imports the Swift generated header.
@protocol WebAVStreamDataParserListening <NSObject>
- (void)invalidate;
@end
#endif

typedef struct opaqueCMSampleBuffer *CMSampleBufferRef;

namespace WebCore {

class ContentType;
class MediaSampleAVFObjC;

class SourceBufferParserAVFObjC final
    : public SourceBufferParser
    , private LoggerHelper {
public:
    static MediaPlayerEnums::SupportsType isContentTypeSupported(ContentType);

    SourceBufferParserAVFObjC(const ContentType&, const MediaSourceConfiguration&);
    virtual ~SourceBufferParserAVFObjC();

    Type type() const { return Type::AVFObjC; }
    // FIXME: (rdar://192229333) A Swift @implementation member cannot take a move-only C++ type or an rvalue reference; this goes when it can.
    using AppendBufferArgument = MoveOnlyArgument<Ref<const SharedBuffer>>;
    // FIXME: (rdar://170854276) Swift cannot spell a class template specialization; this alias goes when it can.
    using AppendResult = std::expected<void, PlatformMediaError>;
    AppendResult appendData(Ref<const SharedBuffer>&&, AppendFlags = AppendFlags::None) final;
    AppendResult appendDataBody(AppendBufferArgument, AppendFlags);
    void flushPendingMediaData() final;
    void resetParserState() final;
    void invalidate() final;
#if !RELEASE_LOG_DISABLED
    void setLogger(const Logger&, uint64_t identifier) final;
#endif

    // FIXME: (rdar://170854276) Swift cannot spell a class template specialization; this alias goes when it can.
    using SourceBufferParserAVFObjCWeakPtr = ThreadSafeWeakPtr<SourceBufferParserAVFObjC>;
    // FIXME: (rdar://N) Swift cannot construct a ThreadSafeWeakPtr from a foreign reference (its constructor fails to instantiate).
    SourceBufferParserAVFObjCWeakPtr weakThisForSwift() { return { *this }; }

    using TrackEditInfoVectorArgument = MoveOnlyArgument<Vector<ISOBMFFTrackInfoParser::TrackEditInfo>>;
    void setEmptyEditOffsetsFromInitSegment(TrackEditInfoVectorArgument);

    // For SourceBufferParserAVFObjC.swift: one expression each on the base class's callback members, the pre-parser,
    // the empty-edit map and the last error code, and the track information the Swift returns.
    static MediaPlayerEnums::SupportsType canDecodeStreamDataParserType(const ContentType&);
    static MediaTime initializationSegmentDuration(AVAsset*);
    static AppendResult parsingError() { return makeUnexpected(PlatformMediaError::ParsingError); }
    bool hasPreParser() const { return !!m_preParser; }
    void resetPreParser()
    {
        if (m_preParser)
            m_preParser->reset();
    }
    void callOnClientThread(Function<void()> function) { m_callOnClientThreadCallback(WTF::move(function)); }
    void clearEmptyEditOffsets() { m_emptyEditOffsetForTrackID.clear(); }
    void setEmptyEditOffset(uint64_t trackID, const MediaTime& offset) { m_emptyEditOffsetForTrackID.set(trackID, offset); }
    MediaTime emptyEditOffset(uint64_t trackID) const { return m_emptyEditOffsetForTrackID.getOptional(trackID).value_or(MediaTime()); }
    bool hasLastErrorCode() const { return !!m_lastErrorCode; }
    void setLastErrorCode(int code) { m_lastErrorCode = code; }
    static InitializationSegment::VideoTrackInformation makeVideoTrackInformation(AVAssetTrack*);
    static InitializationSegment::AudioTrackInformation makeAudioTrackInformation(AVAssetTrack*);
    static InitializationSegment::TextTrackInformation makeTextTrackInformation(AVAssetTrack*);
    static void setTextTrack(InitializationSegment::TextTrackInformation&, AVAssetTrack*);
    bool hasDidParseInitializationDataCallback() const { return !!m_didParseInitializationDataCallback; }
    void callDidParseInitializationDataCallback(InitializationSegment&& segment) { m_didParseInitializationDataCallback(WTF::move(segment)); }
    bool hasDidProvideMediaDataCallback() const { return !!m_didProvideMediaDataCallback; }
    void callDidProvideMediaDataCallback(Ref<MediaSampleAVFObjC>&&, uint64_t trackID, const String& mediaType);
    void callWillProvideContentKeyRequestInitializationDataCallback(uint64_t trackID) { m_willProvideContentKeyRequestInitializationDataForTrackIDCallback(trackID); }
    void callDidProvideContentKeyRequestInitializationDataCallback(NSData*, uint64_t trackID);
    void callDidProvideContentKeyRequestIdentifierCallback(NSData*, uint64_t trackID);

private:
    AVStreamDataParser* parserForSwift() const { return m_parser.get(); }
    AppendResult appendToPreParser(AppendBufferArgument segment, AppendFlags flags)
    {
        RELEASE_ASSERT(m_preParser);
        return m_preParser->appendData(segment.take(), flags);
    }
    void startListening();
    void stopListening();

#if !RELEASE_LOG_DISABLED
    const Logger* loggerPtr() const LIFETIME_BOUND { return m_logger.get(); }
    const Logger& logger() const final { ASSERT(m_logger); return *m_logger.get(); }
    bool hasLogger() const { return !!m_logger; }
    uint64_t logIdentifier() const final { return m_logIdentifier; }
    ASCIILiteral logClassName() const final { return "SourceBufferParserAVFObjC"_s; }
    WTFLogChannel& logChannel() const final;
#endif

    RetainPtr<AVStreamDataParser> m_parser;
    RetainPtr<WebAVStreamDataParserListening> m_listener;
    const MediaSourceConfiguration m_configuration;
    const std::unique_ptr<ISOBMFFPreParser> m_preParser;
    HashMap<uint64_t, MediaTime> m_emptyEditOffsetForTrackID;
    bool m_parserStateWasReset { false };
    std::optional<int> m_lastErrorCode;

#if !RELEASE_LOG_DISABLED
    RefPtr<const Logger> m_logger;
    uint64_t m_logIdentifier { 0 };
#endif
} DERIVED_CLASS_SWIFT_SHARED_REFERENCE(.ref, .deref) SWIFT_PRIVATE_FILEID("WebCore/SourceBufferParserAVFObjC.swift");
}

SPECIALIZE_TYPE_TRAITS_BEGIN(WebCore::SourceBufferParserAVFObjC)
    static bool isType(const WebCore::SourceBufferParser& parser) { return parser.type() == WebCore::SourceBufferParser::Type::AVFObjC; }
SPECIALIZE_TYPE_TRAITS_END()

#endif // ENABLE(MEDIA_SOURCE)
