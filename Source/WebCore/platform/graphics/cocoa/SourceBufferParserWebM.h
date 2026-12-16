/*
 * Copyright (C) 2020-2025 Apple Inc. All rights reserved.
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

#include <CoreAudio/CoreAudioTypes.h>
#include <WebCore/LibWebRTCMacros.h>
#include <WebCore/MediaSample.h>
#include <WebCore/MediaSamplesBlock.h>
#include <WebCore/SharedBuffer.h>
#include <WebCore/SourceBufferParser.h>
#include <pal/spi/cf/CoreMediaSPI.h>
#include <webm/callback.h>
#include <webm/common/vp9_header_parser.h>
#include <webm/status.h>
#include <wtf/CheckedPtr.h>
#include <wtf/Deque.h>
#include <wtf/EscapableByteSpan.h>
#include <wtf/LoggerHelper.h>
#include <wtf/MediaTime.h>
#include <wtf/RefCountable.h>
#include <wtf/SwiftBridging.h>
#include <wtf/TZoneMalloc.h>
#include <wtf/UniqueRef.h>
#include <wtf/Vector.h>

typedef const struct opaqueCMFormatDescription* CMFormatDescriptionRef;

namespace webm {
class WebmParser;
}

namespace WebCore {

class PacketDurationParser;
class TrackInfo;

// FIXME: (rdar://N) Swift cannot read webm::Element<T>::value(), a template's const reference result, without unsafe, so these copy it out.
inline uint64_t webMElementValue(const webm::Element<uint64_t>& element) { return element.value(); }
inline bool webMElementValue(const webm::Element<bool>& element) { return element.value(); }
inline double webMElementValue(const webm::Element<double>& element) { return element.value(); }
inline std::string webMElementValue(const webm::Element<std::string>& element) { return element.value(); }
inline webm::Audio webMElementValue(const webm::Element<webm::Audio>& element) { return element.value(); }
inline webm::Video webMElementValue(const webm::Element<webm::Video>& element) { return element.value(); }
// FIXME: Move these to Swift when WTF's String::fromUTF8 and String::fromLatin1 import with safe span parameters.
inline String webMStringFromUTF8(const std::string& string) { return String::fromUTF8(string); }
inline String webMStringFromFourCC(FourCC codecName) { return String::fromLatin1(codecName.string().data()); }

// FIXME: (rdar://N) Swift cannot implement a C++ member that takes a webm::Action& without @unsafe, so the callbacks return their action in this.
struct WebMCallbackResult {
    webm::Status status;
    webm::Action action;
};
template<typename> class ExceptionOr;

class SWIFT_SHARED_REFERENCE(.incrementCheckedPtrCount, .decrementCheckedPtrCount) SWIFT_RETURNED_AS_UNRETAINED_BY_DEFAULT SWIFT_PRIVATE_FILEID("WebCore/SourceBufferParserWebM.swift") WebMParser
    : public CanMakeThreadSafeCheckedPtr<WebMParser>
    , private webm::Callback
    , private LoggerHelper {
    WTF_MAKE_TZONE_ALLOCATED_EXPORT(WebMParser, WEBCORE_EXPORT);
    WTF_OVERRIDE_DELETE_FOR_CHECKED_PTR(WebMParser);
public:
    class Callback {
    public:
        virtual void parsedTrimmingData(uint64_t, MediaTime) { }
        virtual void parsedInitializationData(SourceBufferParser::InitializationSegment&&) = 0;
        virtual void parsedMediaData(MediaSamplesBlock&&) = 0;
        virtual bool canDecrypt() const { return false; }
        virtual void contentKeyRequestInitializationDataForTrackID(Ref<SharedBuffer>&&, uint64_t) { }
        virtual void formatDescriptionChangedForTrackID(Ref<TrackInfo>&&, uint64_t) { }
        virtual ~Callback() = default;
    };

    SWIFT_UNSAFE static UniqueRef<WebMParser> create(Callback& callback) { return makeUniqueRefWithoutFastMallocCheck<WebMParser>(callback); }
    WEBCORE_EXPORT ~WebMParser();

    class SegmentReader;

    WEBCORE_EXPORT void createByteRangeSamples();
    WEBCORE_EXPORT ExceptionOr<int> parse(Ref<const SharedBuffer>&&);
    // FIXME: (rdar://N) Swift cannot take an abstract C++ class (webm::Reader) as a parameter, so parse() stays C++ around this.
    int32_t parseSegment();
    WEBCORE_EXPORT void resetState();
    WEBCORE_EXPORT void reset();
    WEBCORE_EXPORT void invalidate();
    const webm::Status& status() const LIFETIME_BOUND { return m_status; }

    void provideMediaData(MediaSamplesBlock&&);

    WEBCORE_EXPORT void setLogger(const Logger&, uint64_t identifier);
    WTFLogChannel& logChannel() const final;

    enum class ErrorCode : int32_t {
        SourceBufferParserWebMErrorCodeStart = 2000,
        InvalidDocType,
        InvalidInitSegment,
        ReceivedEbmlInsideSegment,
        UnsupportedVideoCodec,
        UnsupportedAudioCodec,
        ContentEncrypted,
        VariableFrameDuration,
        ReaderFailed,
        ParserShutdown,
        NonMonotonicTimecode,
    };

    enum class State : uint8_t {
        None,
        ReadingEbml,
        ReadEbml,
        ReadingSegment,
        ReadingInfo,
        ReadInfo,
        ReadingTracks,
        ReadingTrack,
        ReadTrack,
        ReadingCluster,
    };

    enum class CodecType : uint8_t {
        Unsupported,
        VP8,
        VP9,
        H264,
        Vorbis,
        Opus,
        PCM,
        AV1,
    };

    using ConsumeFrameDataResult = Variant<MediaTime, webm::Status>;

    class SWIFT_SHARED_REFERENCE(.incrementCheckedPtrCount, .decrementCheckedPtrCount) SWIFT_RETURNED_AS_UNRETAINED_BY_DEFAULT SWIFT_PRIVATE_FILEID("WebCore/SourceBufferParserWebM.swift") TrackData : public CanMakeThreadSafeCheckedPtr<TrackData> {
        WTF_MAKE_TZONE_ALLOCATED(TrackData);
        WTF_OVERRIDE_DELETE_FOR_CHECKED_PTR(TrackData);
    public:
        SWIFT_UNSAFE static auto create(CodecType codecType, const webm::TrackEntry& trackEntry, WebMParser& parser) -> UniqueRef<TrackData>
        {
            return makeUniqueRefWithoutFastMallocCheck<TrackData>(codecType, trackEntry, TrackInfo::TrackType::Unknown, parser);
        }

        virtual ~TrackData() = default;

        CodecType codec() const { return m_codec; }
        webm::TrackEntry& track() LIFETIME_BOUND { return m_track; }
        TrackInfo::TrackType trackType() const { return m_trackType; }

        RefPtr<TrackInfo> formatDescription() const { return m_formatDescription.copyRef(); }
        void setFormatDescription(Ref<TrackInfo>&& description)
        {
            m_formatDescription = WTF::move(description);
            m_formatDescription->setTrackID(track().track_uid.value());
        }

        WebMParser& parser() const { return m_parser; }

        using ConsumeFrameDataResult = WebMParser::ConsumeFrameDataResult;
        virtual ConsumeFrameDataResult consumeFrameData(webm::Reader&, const webm::FrameMetadata&, uint64_t*, const MediaTime&, std::optional<bool>)
        {
            ASSERT_NOT_REACHED();
            return webm::Status(webm::Status::kInvalidElementId);
        }

        virtual void consumeAdditionalBlockData(const webm::BlockAdditions&) { }

        // Tracks the highest absolute timecode seen in the current cluster. Equal timecodes are
        // allowed: frames sharing a presentation time are to be decoded but not displayed.
        // Returns false if the timecode goes backwards.
        bool updateLastAbsoluteTimecode(const MediaTime& presentationTime)
        {
            if (m_lastAbsoluteTimecode && presentationTime < *m_lastAbsoluteTimecode)
                return false;
            m_lastAbsoluteTimecode = presentationTime;
            return true;
        }

        void resetLastAbsoluteTimecode() { m_lastAbsoluteTimecode.reset(); }

        // FIXME: (rdar://N) Swift cannot read a member of the track entry, which returns a reference, without unsafe.
        uint64_t trackUID() const { return m_track.track_uid.value(); }

        virtual void resetCompletedFramesState()
        {
            m_completeBlockBuffer = nullptr;
            m_processedMediaSamples = { };
            m_processedMediaSamples.setInfo(formatDescription());
        }

        void reset()
        {
            resetCompletedFramesState();
            m_completePacketSize = std::nullopt;
            m_partialBytesRead = 0;
            m_currentBlockBuffer.reset();
        }

        void drainPendingSamples()
        {
            if (!m_processedMediaSamples.size())
                return;
            m_parser.provideMediaData(WTF::move(m_processedMediaSamples));
            resetCompletedFramesState();
        }

    protected:
        template<typename T, class... Args> friend WTF::UniqueRef<T> WTF::makeUniqueRefWithoutFastMallocCheck(Args&&...);
        TrackData(CodecType codecType, const webm::TrackEntry& trackEntry, TrackInfo::TrackType trackType, WebMParser& parser)
            : m_codec { codecType }
            , m_track { webm::TrackEntry { trackEntry } }
            , m_trackType { trackType }
            , m_parser { parser }
        {
        }

        RefPtr<SharedBuffer> contiguousCompleteBlockBuffer(size_t offset, size_t length) const;
        webm::Status readFrameData(webm::Reader&, const webm::FrameMetadata&, uint64_t* bytesRemaining);
        WTFLogChannel& logChannel() const LIFETIME_BOUND { return m_parser.logChannel(); }
        MediaSamplesBlock m_processedMediaSamples;
        MediaSamplesBlock::MediaSampleDataType m_completeFrameData;
        RefPtr<TrackInfo> m_trackInfo;

    private:
        CodecType m_codec;
        webm::TrackEntry m_track;
        const TrackInfo::TrackType m_trackType;
        RefPtr<TrackInfo> m_formatDescription;
        SharedBufferBuilder m_currentBlockBuffer;
        RefPtr<FragmentedSharedBuffer> m_completeBlockBuffer;
        WebMParser& m_parser;
        std::optional<size_t> m_completePacketSize;
        // Size of the currently incomplete parsed packet.
        size_t m_partialBytesRead { 0 };
        std::optional<MediaTime> m_lastAbsoluteTimecode;
    };

    class VideoTrackData : public TrackData {
        WTF_MAKE_TZONE_ALLOCATED(VideoTrackData);
        WTF_OVERRIDE_DELETE_FOR_CHECKED_PTR(VideoTrackData);
    public:
        SWIFT_UNSAFE static auto create(CodecType codecType, const webm::TrackEntry& trackEntry, WebMParser& parser) -> UniqueRef<VideoTrackData>
        {
            return makeUniqueRefWithoutFastMallocCheck<VideoTrackData>(codecType, trackEntry, parser);
        }

        void flushPendingSamples();
        void discardPendingSamples();

    private:
        template<typename T, class... Args> friend WTF::UniqueRef<T> WTF::makeUniqueRefWithoutFastMallocCheck(Args&&...);
        VideoTrackData(CodecType codecType, const webm::TrackEntry& trackEntry, WebMParser& parser)
            : TrackData(codecType, trackEntry, TrackInfo::TrackType::Video, parser)
        {
        }

        ASCIILiteral logClassName() const { return "VideoTrackData"_s; }
        ConsumeFrameDataResult consumeFrameData(webm::Reader&, const webm::FrameMetadata&, uint64_t*, const MediaTime&, std::optional<bool>) final;
        void consumeAdditionalBlockData(const webm::BlockAdditions&) final;
        void resetCompletedFramesState() final;
        void processPendingMediaSamples(MediaTime);
        // FIXME: (rdar://N) Swift copies a stored C++ field to call a const member function on it, so Swift reads the first pending sample through this.
        std::optional<MediaTime> firstPendingPresentationTime() const { return m_pendingMediaSamples.isEmpty() ? std::nullopt : std::optional { m_pendingMediaSamples.first().presentationTime }; }
        WTF::Deque<MediaSamplesBlock::MediaSampleItem> m_pendingMediaSamples;
        std::optional<MediaTime> m_lastDuration;
        std::optional<MediaTime> m_lastPresentationTime;

#if ENABLE(VP9)
        vp9_parser::Vp9HeaderParser m_headerParser;
#endif
    } DERIVED_CLASS_SWIFT_SHARED_REFERENCE(.incrementCheckedPtrCount, .decrementCheckedPtrCount) SWIFT_PRIVATE_FILEID("WebCore/SourceBufferParserWebM.swift");

    class AudioTrackData : public TrackData {
        WTF_MAKE_TZONE_ALLOCATED(AudioTrackData);
        WTF_OVERRIDE_DELETE_FOR_CHECKED_PTR(AudioTrackData);
    public:
        SWIFT_UNSAFE static auto create(CodecType codecType, const webm::TrackEntry& trackEntry, WebMParser& parser) -> UniqueRef<AudioTrackData>
        {
            return makeUniqueRefWithoutFastMallocCheck<AudioTrackData>(codecType, trackEntry, parser);
        }

        ~AudioTrackData();

    private:
        template<typename T, class... Args> friend WTF::UniqueRef<T> WTF::makeUniqueRefWithoutFastMallocCheck(Args&&...);
        AudioTrackData(CodecType, const webm::TrackEntry&, WebMParser&);

        ConsumeFrameDataResult consumeFrameData(webm::Reader&, const webm::FrameMetadata&, uint64_t*, const MediaTime&, std::optional<bool>) final;
        void resetCompletedFramesState() final;
        ASCIILiteral logClassName() const { return "AudioTrackData"_s; }

        std::unique_ptr<PacketDurationParser> m_packetDurationParser;
#if !HAVE(AUDIOFORMATPROPERTY_VARIABLEPACKET_SUPPORTED)
        Seconds m_frameDuration { 0_s };
        uint8_t m_framesPerPacket { 0 };
#endif
        size_t mNumFramesInCompleteBlock { 0 };
        MediaTime m_lastPresentationEndTime { MediaTime::invalidTime() };
        MediaTime m_remainingTrimDuration;
        MediaTime m_presentationTimeShift;
    } DERIVED_CLASS_SWIFT_SHARED_REFERENCE(.incrementCheckedPtrCount, .decrementCheckedPtrCount) SWIFT_PRIVATE_FILEID("WebCore/SourceBufferParserWebM.swift");

    void formatDescriptionChangedForTrackData(TrackData&);

    void allowLimitedMatroska() { m_allowLimitedMatroska = true; }

private:
    template<typename T, class... Args> friend WTF::UniqueRef<T> WTF::makeUniqueRefWithoutFastMallocCheck(Args&&...);
    WEBCORE_EXPORT WebMParser(Callback&);

    NODELETE TrackData* trackDataForTrackNumber(uint64_t);
    void flushPendingVideoSamples();
    void discardPendingVideoSamples();

    // FIXME: Move these to Swift when this header defines the types it only declares.
    bool hasParser() const { return !!m_parser; }
    void dropParser();
    void deliverInitializationSegment()
    {
        if (!m_initializationSegment)
            return;
        m_callback.parsedInitializationData(WTF::move(*m_initializationSegment));
    }
    void dropInitializationSegment() { m_initializationSegment = nullptr; }
    bool canDecryptContent() const { return m_callback.canDecrypt(); }
    size_t keyIDCount() const { return m_keyIds.size(); }
    void clearKeyIDs() { m_keyIds.clear(); }
    void deliverKeyID(size_t index) { m_callback.contentKeyRequestInitializationDataForTrackID(WTF::move(m_keyIds[index].second), m_keyIds[index].first); }
    void setCurrentBlock(const webm::Block& block) { m_currentBlock = std::make_optional<BlockVariant>(webm::Block(block)); }
    void setCurrentBlock(const webm::SimpleBlock& block) { m_currentBlock = std::make_optional<BlockVariant>(webm::SimpleBlock(block)); }
    void clearCurrentBlock() { m_currentBlock.reset(); }
    // FIXME: Move these to Swift when StringView's Swift API is not SWIFT_UNSAFE.
    bool isSupportedVideoCodec(StringView name) { return isSupportedVideoCodecName(name.toString()); }
    bool isSupportedAudioCodec(StringView name) { return isSupportedAudioCodecName(name.toString()); }
    bool isSupportedVideoCodecName(String);
    bool isSupportedAudioCodecName(String);
    bool rewindReader(uint64_t position);
    void reclaimSegments();
    void provideFormatDescription(TrackData& trackData)
    {
        if (RefPtr formatDescription = trackData.formatDescription())
            m_callback.formatDescriptionChangedForTrackID(*formatDescription, trackData.trackUID());
    }
    // FIXME: (rdar://N) Swift cannot take an abstract C++ class (webm::Reader) as a parameter.
    webm::Status feedReader();
    // FIXME: Move these to Swift when this header declares SegmentReader, which the .cpp defines, and libwebm's parser.
    void resetSegmentReader();
    void parserDidSeek();

    // FIXME: (rdar://N) Swift cannot implement a C++ member that takes a const reference without @unsafe, so the webm::Callback overrides forward to these.
    WebMCallbackResult elementBegin(webm::ElementMetadata);
    webm::Status elementEnd(webm::ElementMetadata);
    WebMCallbackResult segmentBegin(webm::ElementMetadata);
    WebMCallbackResult blockBegin(webm::ElementMetadata, webm::Block);
    webm::Status blockEnd(webm::ElementMetadata, webm::Block);
    WebMCallbackResult simpleBlockBegin(webm::ElementMetadata, webm::SimpleBlock);
    webm::Status simpleBlockEnd(webm::ElementMetadata, webm::SimpleBlock);
    WebMCallbackResult blockGroupBegin(webm::ElementMetadata);

    // webm::Callback
    webm::Status OnElementBegin(const webm::ElementMetadata&, webm::Action*) final;
    webm::Status OnElementEnd(const webm::ElementMetadata&) final;
    webm::Status OnEbml(const webm::ElementMetadata&, const webm::Ebml&) final;
    webm::Status OnSegmentBegin(const webm::ElementMetadata&, webm::Action*) final;
    webm::Status OnInfo(const webm::ElementMetadata&, const webm::Info&) final;
    webm::Status OnClusterBegin(const webm::ElementMetadata&, const webm::Cluster&, webm::Action*) final;
    webm::Status OnTrackEntry(const webm::ElementMetadata&, const webm::TrackEntry&) final;
    webm::Status OnBlockBegin(const webm::ElementMetadata&, const webm::Block&, webm::Action*) final;
    webm::Status OnBlockEnd(const webm::ElementMetadata&, const webm::Block&) final;
    webm::Status OnSimpleBlockBegin(const webm::ElementMetadata&, const webm::SimpleBlock&, webm::Action*) final;
    webm::Status OnSimpleBlockEnd(const webm::ElementMetadata&, const webm::SimpleBlock&) final;
    webm::Status OnBlockGroupBegin(const webm::ElementMetadata& , webm::Action*);
    webm::Status OnBlockGroupEnd(const webm::ElementMetadata&, const webm::BlockGroup&);
    webm::Status OnFrame(const webm::FrameMetadata&, webm::Reader*, uint64_t* bytesRemaining) final;

    const Logger* loggerPtr() const LIFETIME_BOUND { return m_logger.get(); }
    bool hasLogger() const { return !!m_logger; }
    const Logger& logger() const final { ASSERT(m_logger); return *m_logger.get(); }
    uint64_t logIdentifier() const final { return m_logIdentifier; }
    ASCIILiteral logClassName() const final { return "WebMParser"_s; }

    std::unique_ptr<SourceBufferParser::InitializationSegment> m_initializationSegment;
    Vector<std::pair<uint64_t, Ref<SharedBuffer>>> m_keyIds;
    webm::Status m_status;
    std::unique_ptr<webm::WebmParser> m_parser;
    bool m_initializationSegmentEncountered { false };
    bool m_initializationSegmentProcessed { false };
    uint32_t m_timescale { 1000 };
    uint64_t m_currentTimecode { 0 };
    MediaTime m_currentDuration;

    State m_state { State::None };

    const UniqueRef<SegmentReader> m_reader;

    Vector<UniqueRef<TrackData>> m_tracks;
    using BlockVariant = Variant<webm::Block, webm::SimpleBlock>;
    std::optional<BlockVariant> m_currentBlock;
    std::optional<uint64_t> m_rewindToPosition;

    RefPtr<const Logger> m_logger;
    uint64_t m_logIdentifier { 0 };
    uint64_t m_nextChildIdentifier { 0 };
    Callback& m_callback;
    bool m_allowLimitedMatroska { false };
};

class SourceBufferParserWebM
    : public SourceBufferParser
    , public WebMParser::Callback
    , private LoggerHelper {
    WTF_MAKE_TZONE_ALLOCATED(SourceBufferParserWebM);
public:
    static MediaPlayerEnums::SupportsType isContentTypeSupported(ContentType, bool supportsLimitedMatroska = false);
    static std::span<const ASCIILiteral> supportedMIMETypes();
    WEBCORE_EXPORT static RefPtr<SourceBufferParserWebM> create();

    ~SourceBufferParserWebM();

    NODELETE static bool isAvailable();

    Type type() const { return Type::WebM; }
    // FIXME: (rdar://192229333) A Swift @implementation member cannot take a move-only C++ type or an rvalue reference; these go when it can.
    // FIXME: (rdar://N) swiftc crashes in SerializeSILPass on a signature that names a private nested C++ type, so these are public.
    using InitializationSegmentArgument = MoveOnlyArgument<SourceBufferParser::InitializationSegment>;
    using SharedBufferArgument = MoveOnlyArgument<Ref<SharedBuffer>>;
    using TrackInfoArgument = MoveOnlyArgument<Ref<TrackInfo>>;
    WEBCORE_EXPORT std::expected<void, PlatformMediaError> appendData(Ref<const SharedBuffer>&&, AppendFlags = AppendFlags::None) final;
    void flushPendingMediaData() final;
    void resetParserState() final { m_parser->resetState(); }
    void invalidate() final;

    using DidParseTrimmingDataCallback = Function<void(uint64_t trackID, const MediaTime& discardPadding)>;
    void setDidParseTrimmingDataCallback(DidParseTrimmingDataCallback&& callback)
    {
        m_didParseTrimmingDataCallback = WTF::move(callback);
    }

    void flushPendingAudioSamples();
    void setMinimumAudioSampleDuration(float);

    WEBCORE_EXPORT void setLogger(const Logger&, uint64_t identifier) final;

    void allowLimitedMatroska() { m_parser->allowLimitedMatroska(); };

private:
    SourceBufferParserWebM();
    // WebMParser::Callback
    void parsedInitializationData(SourceBufferParser::InitializationSegment&& segment) final { parsedInitializationDataBody(WTF::move(segment)); }
    void parsedMediaData(MediaSamplesBlock&&) final;
    bool canDecrypt() const final { return !!m_didProvideContentKeyRequestInitializationDataForTrackIDCallback; }
    void contentKeyRequestInitializationDataForTrackID(Ref<SharedBuffer>&& keyID, uint64_t trackID) final { contentKeyRequestInitializationDataForTrackIDBody(WTF::move(keyID), trackID); }
    void parsedTrimmingData(uint64_t, MediaTime) final;
    void formatDescriptionChangedForTrackID(Ref<TrackInfo>&& description, uint64_t trackID) final { formatDescriptionChangedForTrackIDBody(WTF::move(description), trackID); }

    void returnSamples(MediaSamplesBlock&&, CMFormatDescriptionRef);

    // FIXME: (rdar://192229333) A Swift @implementation member cannot take a move-only C++ type or an rvalue reference; these go when it can.
    void parsedInitializationDataBody(InitializationSegmentArgument);
    void contentKeyRequestInitializationDataForTrackIDBody(SharedBufferArgument, uint64_t);
    void formatDescriptionChangedForTrackIDBody(TrackInfoArgument, uint64_t);
    // FIXME: Move this to Swift when parseVPCodecParameters returns a type Swift imports.
    static bool isVPCodecSupported(const String&);
    // FIXME: (rdar://N) Swift cannot use the C++ base class's protected members from an extension of this class.
    void callOnClientThread(Function<void()>&& function) { m_callOnClientThreadCallback(WTF::move(function)); }
    void deliverInitializationSegment(InitializationSegmentArgument segment) { m_didParseInitializationDataCallback ? m_didParseInitializationDataCallback(segment.take()) : void(); }
    void deliverContentKeyRequestInitializationData(SharedBufferArgument keyID, uint64_t trackID) { m_didProvideContentKeyRequestInitializationDataForTrackIDCallback ? m_didProvideContentKeyRequestInitializationDataForTrackIDCallback(keyID.take(), trackID) : void(); }
    void deliverFormatDescription(TrackInfoArgument description, uint64_t trackID) { m_didUpdateFormatDescriptionForTrackIDCallback ? m_didUpdateFormatDescriptionForTrackIDCallback(description.take(), trackID) : void(); }

    const Logger* loggerPtr() const LIFETIME_BOUND { return m_logger.get(); }
    bool hasLogger() const { return !!m_logger; }
    const Logger& logger() const final { ASSERT(m_logger); return *m_logger.get(); }
    uint64_t logIdentifier() const final { return m_logIdentifier; }
    ASCIILiteral logClassName() const final { return "SourceBufferParserWebM"_s; }
    WTFLogChannel& logChannel() const final;

    DidParseTrimmingDataCallback m_didParseTrimmingDataCallback;
    UniqueRef<WebMParser> m_parser;
    RetainPtr<CMFormatDescriptionRef> m_audioFormatDescription;
    RefPtr<const TrackInfo> m_audioInfo;
    RetainPtr<CMFormatDescriptionRef> m_videoFormatDescription;
    RefPtr<const TrackInfo> m_videoInfo;
    MediaTime m_minimumAudioSampleDuration { 96000, 48000 };
    MediaSamplesBlock m_queuedAudioSamples;
    MediaTime m_queuedAudioDuration;
    bool m_audioDiscontinuity { true };
    RefPtr<const Logger> m_logger;
    uint64_t m_logIdentifier { 0 };
} DERIVED_CLASS_SWIFT_SHARED_REFERENCE(.ref, .deref) SWIFT_PRIVATE_FILEID("WebCore/SourceBufferParserWebM.swift");

}

SPECIALIZE_TYPE_TRAITS_BEGIN(WebCore::SourceBufferParserWebM)
    static bool isType(const WebCore::SourceBufferParser& parser) { return parser.type() == WebCore::SourceBufferParser::Type::WebM; }
SPECIALIZE_TYPE_TRAITS_END()

SPECIALIZE_TYPE_TRAITS_BEGIN(WebCore::WebMParser::VideoTrackData)
    static bool isType(const WebCore::WebMParser::TrackData& trackData) { return trackData.trackType() == WebCore::TrackInfo::TrackType::Video; }
SPECIALIZE_TYPE_TRAITS_END()

SPECIALIZE_TYPE_TRAITS_BEGIN(WebCore::WebMParser::AudioTrackData)
    static bool isType(const WebCore::WebMParser::TrackData& trackData) { return trackData.trackType() == WebCore::TrackInfo::TrackType::Audio; }
SPECIALIZE_TYPE_TRAITS_END()

#endif // ENABLE(MEDIA_SOURCE)
