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

#import "config.h"
#import "SourceBufferParserAVFObjC.h"

#if ENABLE(MEDIA_SOURCE)

#import "AVAssetMIMETypeCache.h"
#import "AVAssetTrackUtilities.h"
#import "AVStreamDataParserMIMETypeCache.h"
#import "AudioTrackPrivateMediaSourceAVFObjC.h"
#import "ContentType.h"
#import "FourCC.h"
#import "ISOBMFFPreParser.h"
#import "MediaDescription.h"
#import "MediaSample.h"
#import "MediaSampleAVFObjC.h"
#import "MediaSessionManagerCocoa.h"
#import "NotImplemented.h"
#import "SharedBuffer.h"
#import "SourceBufferPrivate.h"
#import "TextTrackPrivateMediaSourceAVFObjC.h"
#import "TimeRanges.h"
#import "VideoTrackPrivateMediaSourceAVFObjC.h"
#import <AVFoundation/AVAssetTrack.h>
#import <JavaScriptCore/TypedArrayInlines.h>
#import <objc/runtime.h>
#import <pal/avfoundation/MediaTimeAVFoundation.h>
#import <pal/spi/cocoa/AVFoundationSPI.h>
#import <pal/spi/cocoa/AVStreamDataParserSPI.h>
#import <wtf/BlockObjCExceptions.h>
#import <wtf/WeakObjCPtr.h>
#import <wtf/cf/TypeCastsCF.h>
#import <wtf/text/MakeString.h>

#import <pal/cf/CoreMediaSoftLink.h>
#import <pal/cocoa/AVFoundationSoftLink.h>

namespace WebCore {

#pragma mark -
#pragma mark MediaDescriptionAVFObjC

class MediaDescriptionAVFObjC final : public MediaDescription {
public:
    static Ref<MediaDescriptionAVFObjC> create(AVAssetTrack* track) { return adoptRef(*new MediaDescriptionAVFObjC(track)); }
    virtual ~MediaDescriptionAVFObjC() { }

    bool isVideo() const final { return m_isVideo; }
    bool isAudio() const final { return m_isAudio; }
    bool isText() const final { return m_isText; }

private:
    MediaDescriptionAVFObjC(AVAssetTrack* track)
        : MediaDescription(extractCodecName(track))
    {
        NSString* mediaType = [track mediaType];
        m_isVideo = [mediaType isEqualToString:AVMediaTypeVideo];
        m_isAudio = [mediaType isEqualToString:AVMediaTypeAudio];
        m_isText = [mediaType isEqualToString:AVMediaTypeText] || [mediaType isEqualToString:AVMediaTypeClosedCaption] || [mediaType isEqualToString:AVMediaTypeSubtitle];
    }

    String extractCodecName(AVAssetTrack* track)
    {
        NSArray* formatDescriptions = [track formatDescriptions];
        CMFormatDescriptionRef description = [formatDescriptions count] ? (__bridge CMFormatDescriptionRef)[formatDescriptions objectAtIndex:0] : 0;
        if (!description)
            return emptyString();
        FourCC originalCodec = PAL::softLink_CoreMedia_CMFormatDescriptionGetMediaSubType(description);
        CFStringRef originalFormatKey = PAL::canLoad_CoreMedia_kCMFormatDescriptionExtension_ProtectedContentOriginalFormat() ? PAL::kCMFormatDescriptionExtension_ProtectedContentOriginalFormat : CFSTR("CommonEncryptionOriginalFormat");
        if (RetainPtr originalFormat = dynamic_cf_cast<CFNumberRef>(PAL::CMFormatDescriptionGetExtension(description, originalFormatKey)))
            CFNumberGetValue(originalFormat, kCFNumberSInt32Type, &originalCodec.value);
        return String::fromLatin1(originalCodec.string().data());
    }
    bool m_isVideo { false };
    bool m_isAudio { false };
    bool m_isText { false };
};

#pragma mark -
#pragma mark SourceBufferParserAVFObjC

static std::unique_ptr<ISOBMFFPreParser> makePreParserIfNeeded(const ContentType& contentType, AVStreamDataParser* parser, SourceBufferParserAVFObjC& parserOwner)
{
    auto containerType = contentType.containerType();
    if (!equalLettersIgnoringASCIICase(containerType, "video/mp4"_s) && !equalLettersIgnoringASCIICase(containerType, "audio/mp4"_s))
        return nullptr;
    return makeUnique<ISOBMFFPreParser>(
        [parser = RetainPtr { parser }](Ref<const SharedBuffer>&& buffer, SourceBufferParser::AppendFlags flags) {
            RetainPtr nsData = buffer->createNSData();
            if (flags == SourceBufferParser::AppendFlags::Discontinuity)
                [parser appendStreamData:nsData.get() withFlags:AVStreamDataParserStreamDataDiscontinuity];
            else
                [parser appendStreamData:nsData.get()];
        },
        [weakParser = ThreadSafeWeakPtr { parserOwner }](auto&& edits) {
            if (RefPtr protectedParser = weakParser.get())
                protectedParser->setEmptyEditOffsetsFromInitSegment(WTF::move(edits));
        });
}

SourceBufferParserAVFObjC::SourceBufferParserAVFObjC(const ContentType& contentType, const MediaSourceConfiguration& configuration)
    : m_parser(adoptNS([PAL::allocAVStreamDataParserInstance() init]))
    , m_configuration(configuration)
    , m_preParser(makePreParserIfNeeded(contentType, m_parser.get(), *this))
{
    startListening();

#if USE(MEDIAPARSERD)
    if ([m_parser.get() respondsToSelector:@selector(setPreferSandboxedParsing:)])
        [m_parser.get() setPreferSandboxedParsing:NO];
#endif
}

SourceBufferParserAVFObjC::~SourceBufferParserAVFObjC()
{
    ALWAYS_LOG_IF_POSSIBLE(LOGIDENTIFIER);
    stopListening();
}

void SourceBufferParserAVFObjC::stopListening()
{
    if (RetainPtr listener = std::exchange(m_listener, nullptr))
        [listener.get() invalidate];
}

SourceBufferParserAVFObjC::AppendResult SourceBufferParserAVFObjC::appendData(Ref<const SharedBuffer>&& segment, AppendFlags appendFlags)
{
    return appendDataBody(WTF::move(segment), appendFlags);
}

// FIXME: Move this to Swift when WebKit loads the asset's duration and overallDurationHint asynchronously.
MediaTime SourceBufferParserAVFObjC::initializationSegmentDuration(AVAsset* asset)
{
    MediaTime duration;
    if ([asset respondsToSelector:@selector(overallDurationHint)])
        duration = PAL::toMediaTime([asset overallDurationHint]);

    if (duration.isInvalid() || duration == MediaTime::zeroTime())
        duration = PAL::toMediaTime([asset duration]);
    return duration;
}

MediaPlayerEnums::SupportsType SourceBufferParserAVFObjC::canDecodeStreamDataParserType(const ContentType& type)
{
    String extendedType = type.raw();
    String outputCodecs = type.parameter(ContentType::codecsParameter());
    if (!outputCodecs.isEmpty()) {
        outputCodecs = [PAL::getAVStreamDataParserClassSingleton() outputMIMECodecParameterForInputMIMECodecParameter:outputCodecs.createNSString().get()];
        extendedType = makeString(type.containerType(), "; codecs=\""_s, outputCodecs, "\""_s);
    }

    return AVStreamDataParserMIMETypeCache::singleton().canDecodeType(extendedType);
}

void SourceBufferParserAVFObjC::callDidProvideMediaDataCallback(Ref<MediaSampleAVFObjC>&& sample, uint64_t trackID, const String& mediaType)
{
    m_didProvideMediaDataCallback(WTF::move(sample), trackID, mediaType);
}

void SourceBufferParserAVFObjC::callDidProvideContentKeyRequestInitializationDataCallback(NSData* data, uint64_t trackID)
{
    m_didProvideContentKeyRequestInitializationDataForTrackIDCallback(SharedBuffer::create(data), trackID);
}

void SourceBufferParserAVFObjC::callDidProvideContentKeyRequestIdentifierCallback(NSData* data, uint64_t trackID)
{
    m_didProvideContentKeyRequestIdentifierForTrackIDCallback(SharedBuffer::create(data), trackID);
}

SourceBufferParserAVFObjC::InitializationSegment::VideoTrackInformation SourceBufferParserAVFObjC::makeVideoTrackInformation(AVAssetTrack* track)
{
    Ref trackPrivate = VideoTrackPrivateMediaSourceAVFObjC::create(track);
    return { MediaDescriptionAVFObjC::create(track), WTF::move(trackPrivate) };
}

SourceBufferParserAVFObjC::InitializationSegment::AudioTrackInformation SourceBufferParserAVFObjC::makeAudioTrackInformation(AVAssetTrack* track)
{
    Ref trackPrivate = AudioTrackPrivateMediaSourceAVFObjC::create(track);
    return { MediaDescriptionAVFObjC::create(track), WTF::move(trackPrivate) };
}

SourceBufferParserAVFObjC::InitializationSegment::TextTrackInformation SourceBufferParserAVFObjC::makeTextTrackInformation(AVAssetTrack* track)
{
    return { MediaDescriptionAVFObjC::create(track), nullptr };
}

void SourceBufferParserAVFObjC::setTextTrack(InitializationSegment::TextTrackInformation& info, AVAssetTrack* track)
{
    info.track = TextTrackPrivateMediaSourceAVFObjC::create(track, InbandTextTrackPrivate::CueFormat::WebVTT);
}

#if !RELEASE_LOG_DISABLED
// FIXME: Move this to Swift when the header declares setLogger without a !RELEASE_LOG_DISABLED condition.
void SourceBufferParserAVFObjC::setLogger(const Logger& newLogger, uint64_t newLogIdentifier)
{
    m_logger = newLogger;
    m_logIdentifier = newLogIdentifier;
    ALWAYS_LOG(LOGIDENTIFIER);
}
#endif

#if !RELEASE_LOG_DISABLED
WTFLogChannel& SourceBufferParserAVFObjC::logChannel() const
{
    return LogMedia;
}

#endif // !RELEASE_LOG_DISABLED

}

#endif // ENABLE(MEDIA_SOURCE)
