/*
 * Copyright (C) 2013-2025 Apple Inc. All rights reserved.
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

#import "config.h"
#import "SourceBufferPrivateAVFObjC.h"

#if ENABLE(MEDIA_SOURCE) && USE(AVFOUNDATION)

#import "AVAssetTrackUtilities.h"
#import "AudioTrackPrivateMediaSourceAVFObjC.h"
#import "AudioVideoRendererAVFObjC.h"
#import "CDMFairPlayStreaming.h"
#import "CDMInstanceFairPlayStreamingAVFObjC.h"
#import "CDMSessionAVContentKeySession.h"
#import "FourCC.h"
#import "InbandTextTrackPrivateAVFObjC.h"
#import "Logging.h"
#import "MediaDescription.h"
#import "MediaPlayerPrivateMediaSourceAVFObjC.h"
#import "MediaSample.h"
#import "MediaSampleAVFObjC.h"
#import "MediaSessionManagerCocoa.h"
#import "MediaSourcePrivateAVFObjC.h"
#import "SharedBuffer.h"
#import "SourceBufferParserAVFObjC.h"
#import "SourceBufferParserWebM.h"
#import "SourceBufferPrivateClient.h"
#import "TimeRanges.h"
#import "VideoTrackPrivateMediaSourceAVFObjC.h"
#import "WebSampleBufferVideoRendering.h"
#import <AVFoundation/AVAssetTrack.h>
#import <JavaScriptCore/TypedArrayInlines.h>
#import <QuartzCore/CALayer.h>
#import <objc/runtime.h>
#import <pal/avfoundation/MediaTimeAVFoundation.h>
#import <pal/spi/cocoa/AVFoundationSPI.h>
#import <wtf/BlockObjCExceptions.h>
#import <wtf/HashCountedSet.h>
#import <wtf/MainThread.h>
#import <wtf/NativePromise.h>
#import <wtf/SoftLinking.h>
#import <wtf/WeakPtr.h>
#import <wtf/WorkQueue.h>
#import <wtf/cocoa/Entitlements.h>
#import <wtf/darwin/DispatchExtras.h>
#import <wtf/text/CString.h>

#pragma mark - Soft Linking

#import <pal/cf/CoreMediaSoftLink.h>
#import <pal/cocoa/AVFoundationSoftLink.h>

namespace WebCore {

#pragma mark -
#pragma mark SourceBufferPrivateAVFObjC

Ref<SourceBufferPrivateAVFObjC> SourceBufferPrivateAVFObjC::create(MediaSourcePrivateAVFObjC& parent, const MediaSourceConfiguration& configuration, Ref<SourceBufferParser>&& parser, Ref<AudioVideoRenderer>&& renderer)
{
    return adoptRef(*new SourceBufferPrivateAVFObjC(parent, configuration, WTF::move(parser), WTF::move(renderer)));
}

SourceBufferPrivateAVFObjC::SourceBufferPrivateAVFObjC(MediaSourcePrivateAVFObjC& parent, const MediaSourceConfiguration& configuration, Ref<SourceBufferParser>&& parser, Ref<AudioVideoRenderer>&& renderer)
    : SourceBufferPrivate(parent, parent.queueSingleton())
    , m_parser(WTF::move(parser))
    , m_appendQueue(WorkQueue::create("SourceBufferPrivateAVFObjC data parser queue"_s))
    , m_configuration(configuration)
    , m_renderer(WTF::move(renderer))
#if !RELEASE_LOG_DISABLED
    , m_logger(parent.logger())
    , m_logIdentifier(parent.nextSourceBufferLogIdentifier())
#endif
{
    ALWAYS_LOG(LOGIDENTIFIER);

    configureParser(m_parser);
}

SourceBufferPrivateAVFObjC::~SourceBufferPrivateAVFObjC()
{
    ALWAYS_LOG(LOGIDENTIFIER);

    if (m_renderer) {
        ensureOnDispatcher([trackIdentifiers = std::exchange(m_trackIdentifiers, { }), renderer = WTF::move(m_renderer)] {
            for (auto& pair : trackIdentifiers)
                renderer->removeTrack(pair.second);
        });
    }

    callOnMainThread([weakMediaSource = m_mediaSource, videoTracks = std::exchange(m_videoTracks, { }), audioTracks = std::exchange(m_audioTracks, { }), textTracks = std::exchange(m_textTracks, { })] {
        RefPtr mediaSource = weakMediaSource.get();
        if (!mediaSource)
            return;
        RefPtr player = downcast<MediaPlayerPrivateMediaSourceAVFObjC>(mediaSource->player());
        if (!player)
            return;
        for (auto& pair : videoTracks) {
            RefPtr track = pair.second;
            track->setSelectedChangedCallback(nullptr);
            if (player)
                player->removeVideoTrack(*track);
        }

        for (auto& pair : audioTracks) {
            RefPtr track = pair.second;
            track->setEnabledChangedCallback(nullptr);
            if (player)
                player->removeAudioTrack(*track);
        }

        for (auto& pair : textTracks) {
            RefPtr track = pair.second;
            if (player)
                player->removeTextTrack(*track);
        }
    });

    abort();
}

// FIXME: (rdar://192229333) A Swift @implementation member cannot take a move-only C++ type or an rvalue reference; this goes when it can.
void SourceBufferPrivateAVFObjC::processInitializationSegment(std::optional<InitializationSegment>&& segment)
{
    processInitializationSegmentImpl(WTF::move(segment));
}

// FIXME: (rdar://192229333) A Swift @implementation member cannot take a move-only C++ type or an rvalue reference; this goes when it can.
void SourceBufferPrivateAVFObjC::updateTrackIds(Vector<std::pair<TrackID, TrackID>>&& trackIdPairs)
{
    updateTrackIdsImpl(WTF::move(trackIdPairs));
}

// FIXME: (rdar://192229333) A Swift @implementation member cannot take a move-only C++ type or an rvalue reference; this goes when it can.
void SourceBufferPrivateAVFObjC::processFormatDescriptionForTrackId(Ref<TrackInfo>&& formatDescription, TrackID trackId)
{
    processFormatDescriptionForTrackIdImpl(WTF::move(formatDescription), trackId);
}

void SourceBufferPrivateAVFObjC::didProvideContentKeyRequestInitializationDataForTrackID(Ref<SharedBuffer>&& initData, TrackID trackID)
{
    assertIsCurrent(m_dispatcher.get());

    RefPtr mediaSource = downcast<MediaSourcePrivateAVFObjC>(m_mediaSource.get());
    if (!mediaSource)
        return;

    m_protectedTrackID = trackID;
    maybeUpdateNeedsVideoLayer();

#if HAVE(AVCONTENTKEYSESSION) && ENABLE(LEGACY_ENCRYPTED_MEDIA)
    ALWAYS_LOG(LOGIDENTIFIER, "track = ", trackID);
    callOnMainThreadWithPlayer([initData](auto& player) {
        player.keyNeeded(initData);
    });
#endif

#if ENABLE(ENCRYPTED_MEDIA) && HAVE(AVCONTENTKEYSESSION)
    protect(renderer())->setInitData(initData)->whenSettled(m_dispatcher, [weakThis = ThreadSafeWeakPtr { *this }, initData = WTF::move(initData)](auto&& result) {
        RefPtr protectedThis = weakThis.get();
        if (!protectedThis)
            return;
        if (result) {
            protectedThis->setWaitingForKey(false);
            return;
        }
        switch (result.error()) {
        case PlatformMediaError::CDMInstanceKeyNeeded: {
            auto keyIDs = CDMPrivateFairPlayStreaming::extractKeyIDsSinf(initData);
            String initDataType = CDMPrivateFairPlayStreaming::sinfName();
#if HAVE(FAIRPLAYSTREAMING_MTPS_INITDATA)
            if (!keyIDs) {
                keyIDs = CDMPrivateFairPlayStreaming::extractKeyIDsMpts(initData);
                initDataType = CDMPrivateFairPlayStreaming::mptsName();
            }
#endif
            if (!keyIDs)
                return;
            protectedThis->callOnMainThreadWithPlayer([initDataType = initDataType.isolatedCopy(), initData](auto& player) {
                player.initializationDataEncountered(initDataType, initData->tryCreateArrayBuffer());
            });
            protectedThis->setWaitingForKey(true);
            return;
        }
        default:
            ASSERT_NOT_REACHED();
            return;
        }
    });
#endif
    UNUSED_PARAM(trackID);
}

Ref<MediaPromise> SourceBufferPrivateAVFObjC::appendInternal(Ref<SharedBuffer>&& data)
{
    ALWAYS_LOG(LOGIDENTIFIER, "data length = ", data->size());

    return invokeAsync(m_dispatcher, [data = WTF::move(data), weakThis = ThreadSafeWeakPtr { *this }]() mutable {
        RefPtr protectedThis = weakThis.get();
        if (!protectedThis)
            return MediaPromise::createAndReject(PlatformMediaError::SourceRemoved);
        assertIsCurrent(protectedThis->m_dispatcher.get());
        return invokeAsync(protectedThis->m_appendQueue, [data = WTF::move(data), parser = protectedThis->m_parser]() mutable {
            Ref ensureDestroyedSharedBuffer = WTF::move(data);
            return MediaPromise::createAndSettle(parser->appendData(WTF::move(ensureDestroyedSharedBuffer)));
        });
    })->whenSettled(m_dispatcher, [weakThis = ThreadSafeWeakPtr { *this }](auto&& result) {
        if (RefPtr protectedThis = weakThis.get())
            protectedThis->appendCompleted(!!result);
        return MediaPromise::createAndSettle(WTF::move(result));
    });
}

// FIXME: (rdar://192728798) A Swift @implementation member returning a 16-byte std::optional does not set its engaged flag; this goes when it does.
std::optional<AudioVideoRenderer::TrackIdentifier> SourceBufferPrivateAVFObjC::trackIdentifierFor(TrackID trackId) const
{
    assertIsCurrent(m_dispatcher.get());

    if (auto it = m_trackIdentifiers.find(trackId); it != m_trackIdentifiers.end())
        return it->second;
    return std::nullopt;
}

// FIXME: (rdar://N) Swift copies a stored C++ field to call a const member function on it; these two stay in C++ so that a sample does not copy the track maps.
bool SourceBufferPrivateAVFObjC::isTextTrack(TrackID trackID) const
{
    assertIsCurrent(m_dispatcher.get());
    return m_textTracks.contains(trackID);
}

bool SourceBufferPrivateAVFObjC::hasTrackIdentifierFor(TrackID trackID) const
{
    assertIsCurrent(m_dispatcher.get());
    return m_trackIdentifiers.contains(trackID);
}

void SourceBufferPrivateAVFObjC::notifyClientWhenReadyForMoreSamples(TrackID trackId)
{
    if (auto trackIdentifier = trackIdentifierFor(trackId)) {
        protect(renderer())->requestMediaDataWhenReady(*trackIdentifier)->whenSettled(m_dispatcher, [weakThis = ThreadSafeWeakPtr { *this }, trackId](auto&& result) {
            if (RefPtr protectedThis = weakThis.get(); protectedThis && result)
                protectedThis->didBecomeReadyForMoreSamples(trackId);
        });
    }
}

// FIXME: (rdar://N) Swift cannot use the C++ base class's protected members from an extension of this class, so this assertion stays in C++.
bool SourceBufferPrivateAVFObjC::canSwitchToType(ContentType contentType)
{
    ASSERT(isOnCreationThread());
    return canSwitchToTypeImpl(WTF::move(contentType));
}

// FIXME: (rdar://N) Swift cannot implement a C++ member that returns a foreign reference type without SWIFT_RETURNS_RETAINED.
AudioVideoRenderer& SourceBufferPrivateAVFObjC::renderer() const
{
    assertIsCurrent(m_dispatcher.get());
    return *m_renderer;
}

#if !RELEASE_LOG_DISABLED
WTFLogChannel& SourceBufferPrivateAVFObjC::logChannel() const
{
    return LogMediaSource;
}
#endif

void SourceBufferPrivateAVFObjC::enqueueSampleForSwift(TrackIdentifier trackIdentifier, Ref<MediaSampleAVFObjC> sample, std::optional<MediaTime> minimumUpcomingTime)
{
    protect(renderer())->enqueueSample(trackIdentifier, WTF::move(sample), minimumUpcomingTime);
}

RefPtr<MediaSourcePrivateAVFObjC> SourceBufferPrivateAVFObjC::avfMediaSourceForSwift() const
{
    RefPtr mediaSource = m_mediaSource;
    return downcast<MediaSourcePrivateAVFObjC>(mediaSource);
}

RefPtr<MediaPlayerPrivateMediaSourceAVFObjC> SourceBufferPrivateAVFObjC::player() const
{
    assertIsMainThread();
    if (RefPtr mediaSource = m_mediaSource.get())
        return downcast<MediaPlayerPrivateMediaSourceAVFObjC>(mediaSource->player());
    return nullptr;
}

bool SourceBufferPrivateAVFObjC::precheckHardwareSupportForSwift(SourceBufferPrivateClient::InitializationSegment segment)
{
    Vector<WebCore::ContentType> mediaContentTypesRequiringHardwareSupport;
    // FIXME: shouldCheckHardwareSupport to be called on main thread. Make precheckInitialisationSegment async?
    callOnMainThreadAndWait([&] {
        RefPtr player = this->player();
        if (!player || !player->shouldCheckHardwareSupport())
            return;
        mediaContentTypesRequiringHardwareSupport = player->mediaContentTypesRequiringHardwareSupport();
    });

    if (!mediaContentTypesRequiringHardwareSupport.isEmpty()) {
        for (auto& info : segment.videoTracks) {
            auto codec = FourCC::fromString(info.description->codec());
            if (!codec)
                continue;
            if (!codecsMeetHardwareDecodeRequirements({ { *codec } }, mediaContentTypesRequiringHardwareSupport))
                return false;
        }
    }
    return true;
}

void SourceBufferPrivateAVFObjC::configureParserDetailsForSwift(SourceBufferParser& parser)
{
#if ENABLE(MEDIA_RECORDER_WEBM)
    if (auto* webmParser = dynamicDowncast<SourceBufferParserWebM>(parser); webmParser && m_configuration.supportsLimitedMatroska)
        webmParser->allowLimitedMatroska();
#endif

#if !RELEASE_LOG_DISABLED
    parser.setLogger(m_logger.get(), m_logIdentifier);
#endif
}

SourceBufferParser::CallOnClientThreadCallback SourceBufferPrivateAVFObjC::callOnClientThreadCallbackForSwift() const
{
    return [dispatcher = m_dispatcher](auto&& function) {
        dispatcher->dispatch(WTF::move(function));
    };
}

void SourceBufferPrivateAVFObjC::setContentKeyRequestCallbacksForSwift(SourceBufferParser& parser)
{
    parser.setDidProvideContentKeyRequestInitializationDataForTrackIDCallback([weakThis = ThreadSafeWeakPtr { *this }, dispatcher = m_dispatcher](Ref<SharedBuffer>&& initData, TrackID trackID) {
        assertIsCurrent(dispatcher);
        if (auto protectedThis = weakThis.get())
            protectedThis->didProvideContentKeyRequestInitializationDataForTrackID(WTF::move(initData), trackID);
    });

    parser.setDidProvideContentKeyRequestIdentifierForTrackIDCallback([weakThis = ThreadSafeWeakPtr { *this }, dispatcher = m_dispatcher](Ref<SharedBuffer>&& initData, TrackID trackID) {
        assertIsCurrent(dispatcher);
        if (auto protectedThis = weakThis.get())
            protectedThis->didProvideContentKeyRequestInitializationDataForTrackID(WTF::move(initData), trackID);
    });
}

void SourceBufferPrivateAVFObjC::didReceiveSampleForSwift(Ref<MediaSampleAVFObjC> sample)
{
    didReceiveSample(WTF::move(sample));
}

void SourceBufferPrivateAVFObjC::processTextSampleForSwift(const MediaSample& sample)
{
    assertIsCurrent(m_dispatcher.get());
    auto result = m_textTracks.find(sample.trackID());
    if (result == m_textTracks.end())
        return;
    if (RefPtr textTrack = downcast<InbandTextTrackPrivateAVF>(result->second)) {
        PlatformSample platformSample = sample.platformSample();
        textTrack->processVTTSample(protect(platformSample.cmSampleBuffer()), sample.presentationTime());
    }
}

void SourceBufferPrivateAVFObjC::setFormatDescriptionForSwift(Ref<TrackInfo> formatDescription, TrackID trackId)
{
    assertIsCurrent(m_dispatcher.get());
    if (RefPtr videoDescription = dynamicDowncast<VideoInfo>(formatDescription)) {
        auto result = m_videoTracks.find(trackId);
        if (result != m_videoTracks.end())
            protect(result->second)->setFormatDescription(videoDescription.releaseNonNull());
        return;
    }

    if (RefPtr audioDescription = dynamicDowncast<AudioInfo>(formatDescription)) {
        auto result = m_audioTracks.find(trackId);
        if (result != m_audioTracks.end())
            protect(result->second)->setFormatDescription(audioDescription.releaseNonNull());
    }
}

Ref<MediaSampleAVFObjC> SourceBufferPrivateAVFObjC::downcastSampleForSwift(Ref<MediaSample> sample)
{
    ASSERT(is<MediaSampleAVFObjC>(sample));
    return downcast<MediaSampleAVFObjC>(WTF::move(sample));
}

} // namespace WebCore

#endif // ENABLE(MEDIA_SOURCE) && USE(AVFOUNDATION)
