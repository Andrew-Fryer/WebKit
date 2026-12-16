/*
 * Copyright (C) 2022-2025 Apple Inc. All rights reserved.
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
#import "MediaPlayerPrivateWebM.h"

#if ENABLE(COCOA_WEBM_PLAYER)

#import "AudioMediaStreamTrackRenderer.h"
#import "AudioTrackPrivateWebM.h"
#import "AudioVideoRendererAVFObjC.h"
#import "ContentTypeUtilities.h"
#import "FloatSize.h"
#import "GraphicsContext.h"
#import "GraphicsContextStateSaver.h"
#import "Logging.h"
#import "MediaPlaybackTarget.h"
#import "MediaPlayer.h"
#import "MediaSampleAVFObjC.h"
#import "MediaStrategy.h"
#import "NativeImage.h"
#import "NotImplemented.h"
#import "PixelBufferConformerCV.h"
#import "PlatformDynamicRangeLimitCocoa.h"
#import "PlatformMediaResourceLoader.h"
#import "PlatformStrategies.h"
#import "ResourceError.h"
#import "ResourceRequest.h"
#import "ResourceResponse.h"
#import "SampleMap.h"
#import "SecurityOrigin.h"
#import "SecurityOriginHash.h"
#import "ShareableBitmap.h"
#import "TrackBuffer.h"
#import "VP9UtilitiesCocoa.h"
#import "VideoFrameCV.h"
#import "VideoTrackPrivateWebM.h"
#import "WebMResourceClient.h"
#import <AVFoundation/AVFoundation.h>
#import <pal/spi/cocoa/QuartzCoreSPI.h>
#import <wtf/MachSendRightAnnotated.h>
#import <wtf/MainThread.h>
#import <wtf/NativePromise.h>
#import <wtf/SoftLinking.h>
#import <wtf/TZoneMallocInlines.h>
#import <wtf/WorkQueue.h>

#pragma mark - Soft Linking
#import "CoreVideoSoftLink.h"
#import "VideoToolboxSoftLink.h"
#import <pal/cf/CoreMediaSoftLink.h>
#import <pal/cocoa/AVFoundationSoftLink.h>

#pragma mark -

namespace WebCore {

using TrackType = TrackInfo::TrackType;

WTF_MAKE_TZONE_ALLOCATED_IMPL(MediaPlayerPrivateWebM);

static const MediaTime discontinuityTolerance = MediaTime(1, 1);

// FIXME: (rdar://N) Swift cannot take an abstract C++ class (LoggerHelper) as a parameter.
Ref<AudioVideoRenderer> MediaPlayerPrivateWebM::createRenderer(LoggerHelper& loggerHelper, HTMLMediaElementIdentifier mediaElementIdentifier, MediaPlayerIdentifier playerIdentifier)
{
    RELEASE_ASSERT(hasPlatformStrategies());
    RefPtr renderer = platformStrategies()->mediaStrategy()->createAudioVideoRenderer(&loggerHelper, mediaElementIdentifier, playerIdentifier);
    // Can't return nullptr on Cocoa.
    return renderer.releaseNonNull();
}

Ref<MediaPlayerPrivateWebM> MediaPlayerPrivateWebM::create(MediaPlayer& player)
{
    return adoptRef(*new MediaPlayerPrivateWebM(player));
}

MediaPlayerPrivateWebM::MediaPlayerPrivateWebM(MediaPlayer& player)
    : m_player(player)
    , m_parser(SourceBufferParserWebM::create().releaseNonNull())
    , m_appendQueue(WorkQueue::create("MediaPlayerPrivateWebM data parser queue"_s))
    , m_logger(player.mediaPlayerLogger())
    , m_logIdentifier(player.mediaPlayerLogIdentifier())
    , m_seekTimer(*this, &MediaPlayerPrivateWebM::seekInternal)
    , m_rendererSeekRequest(NativePromiseRequest::create())
    , m_stallRequest(NativePromiseRequest::create())
    , m_playerIdentifier(MediaPlayerIdentifier::generate())
    , m_renderer(createRenderer(*this, player.clientIdentifier(), m_playerIdentifier))
    , m_runningQueue(m_appendQueue.get())
{
    ALWAYS_LOG(LOGIDENTIFIER);
    m_parser->setLogger(m_logger, m_logIdentifier);
    m_parser->setCallOnClientThreadCallback([runningQueue = m_runningQueue](auto&& function) {
        if (runningQueue->isCurrent())
            function();
        else
            runningQueue->dispatch(WTF::move(function));
    });
    m_parser->setDidParseInitializationDataCallback([weakThis = ThreadSafeWeakPtr { *this }] (InitializationSegment&& segment) {
        if (RefPtr protectedThis = weakThis.get())
            protectedThis->didParseInitializationData(WTF::move(segment));
    });

    m_parser->setDidProvideMediaDataCallback([weakThis = ThreadSafeWeakPtr { *this }](Ref<MediaSampleAVFObjC>&& sample, TrackID trackId, const String&) {
        if (RefPtr protectedThis = weakThis.get())
            protectedThis->didProvideMediaDataForTrackId(WTF::move(sample), trackId);
    });

#if HAVE(SPATIAL_TRACKING_LABEL)
    m_defaultSpatialTrackingLabel = player.defaultSpatialTrackingLabel();
    m_spatialTrackingLabel = player.spatialTrackingLabel();
#endif
}

MediaPlayerPrivateWebM::~MediaPlayerPrivateWebM() WTF_IGNORES_THREAD_SAFETY_ANALYSIS
{
    ALWAYS_LOG(LOGIDENTIFIER);

    m_renderer->shutdown();

    // cancelPendingSeek() requires being on m_runningQueue because disconnecting a
    // NativePromiseRequest requires being on the queue the callback was registered on.
    // Move the seek request out and dispatch to that queue.
    m_runningQueue->dispatch([seekRequest = std::exchange(m_rendererSeekRequest, NativePromiseRequest::create()), stallRequest = std::exchange(m_stallRequest, NativePromiseRequest::create())]() mutable {
        if (seekRequest->hasCallback())
            seekRequest->disconnect();
        if (stallRequest->hasCallback())
            stallRequest->disconnect();
    });

    // clearTracks() and cancelLoad() access running-queue-guarded members on the main thread.
    // This is safe because the destructor runs only after the ref count reaches zero. Any
    // running-queue lambda that captures weakThis must successfully lock it to a strong Ref
    // before accessing those members; locking requires the ref count to be non-zero, which
    // is impossible at this point. Therefore no running-queue code can concurrently access
    // those members, and the static-analysis annotation is the only thing suppressed here.
    m_waitForTimeBufferedPromise.reset();

    clearTracks();

    cancelLoad();
}

static HashSet<String>& mimeTypeCache()
{
    static NeverDestroyed cache = HashSet<String>();
    if (cache->isEmpty())
        cache->addAll(SourceBufferParserWebM::supportedMIMETypes());
    return cache;
}

// FIXME: (rdar://N) Swift cannot implement a C++ member that takes a reference without @unsafe, so this stays C++.
void MediaPlayerPrivateWebM::getSupportedTypes(HashSet<String>& types)
{
    types = mimeTypeCache();
}

bool MediaPlayerPrivateWebM::mimeTypeInCache(const String& mimeType)
{
    return mimeTypeCache().contains(mimeType);
}

void MediaPlayerPrivateWebM::createWebMResourceClient(bool addRange)
{
    assertIsMainThread();
    RefPtr player { m_player };
    if (!player)
        return;

    ResourceRequest request(URL { m_assetURL });
    request.setAllowCookies(true);
    if (addRange)
        request.addHTTPHeaderField(HTTPHeaderName::Range, makeString("bytes="_s, m_contentReceived, '-', m_contentLength));

    m_resourceClient = WebMResourceClient::create(*this, player->mediaResourceLoader(), WTF::move(request));
}

void MediaPlayerPrivateWebM::emplaceTrackBuffer(TrackID trackId, RefPtr<MediaDescription> description)
{
    assertIsCurrent(runningQueue());
    auto trackBuffer = TrackBuffer::create(WTF::move(description), [](const MediaTime& fromTime, const MediaTime& toTime) {
        return (toTime - fromTime) <= discontinuityTolerance;
    });
    trackBuffer->setLogger(protect(logger()), logIdentifier());
    m_trackBufferMap.try_emplace(trackId, WTF::move(trackBuffer));
}

bool MediaPlayerPrivateWebM::hasSampleWithDecodeKey(TrackBuffer& trackBuffer, MediaTime decodeTime, MediaTime presentationTime)
{
    return trackBuffer.samples().decodeOrder().findSampleWithDecodeKey({ decodeTime, presentationTime }) != trackBuffer.samples().decodeOrder().end();
}

TrackBuffer* MediaPlayerPrivateWebM::trackBufferFor(TrackID trackId)
{
    assertIsCurrent(runningQueue());
    auto it = m_trackBufferMap.find(trackId);
    return it == m_trackBufferMap.end() ? nullptr : &it->second.get();
}

std::optional<uint32_t> MediaPlayerPrivateWebM::sampleMediaType(const Ref<MediaSample>& sample)
{
    RetainPtr formatDescription = PAL::CMSampleBufferGetFormatDescription(protect(sample->platformSample().cmSampleBuffer()));
    return formatDescription ? std::optional { PAL::CMFormatDescriptionGetMediaType(formatDescription.get()) } : std::nullopt;
}

// FIXME: (rdar://N) Swift cannot implement a C++ member that takes a const reference without @unsafe, so these forward to members that take none.
void MediaPlayerPrivateWebM::load(const URL& url, const LoadOptions& options)
{
    assertIsMainThread();
    loadWebM(URL { url }, options.supportsLimitedMatroska, options.videoRendererPreferences);
}

#if ENABLE(MEDIA_SOURCE)
void MediaPlayerPrivateWebM::load(const URL&, const LoadOptions&, MediaSourcePrivateClient&)
{
    assertIsMainThread();
    loadAsMediaSource();
}
#endif

void MediaPlayerPrivateWebM::responseReceived(PlatformMediaResource& resource, const ResourceResponse& response)
{
    ALWAYS_LOG(LOGIDENTIFIER);
    addSecurityOrigin(URL { response.url() });
    m_didPassCORSAccessCheck &= resource.didPassAccessControlCheck();
}

void MediaPlayerPrivateWebM::redirectReceived(PlatformMediaResource&, const ResourceResponse& response)
{
    ALWAYS_LOG(LOGIDENTIFIER);
    addSecurityOrigin(URL { response.url() });
}

void MediaPlayerPrivateWebM::loadFailed(const ResourceError& error)
{
    loadFailedImpl(error.errorCode());
}

void MediaPlayerPrivateWebM::dataReceived(const SharedBuffer& buffer)
{
    ALWAYS_LOG(LOGIDENTIFIER, "data length = ", buffer.size());

    ensureOnMainThread([protectedThis = Ref { *this }, size = buffer.size()] {
        assertIsMainThread();
        protectedThis->m_contentReceived += size;
    });

    ensureOnRunningQueue([protectedThis = Ref { *this }] {
        assertIsCurrent(protectedThis->runningQueue());
        protectedThis->setNetworkState(MediaPlayer::NetworkState::Loading);
        protectedThis->m_pendingAppends++;
    });

    invokeAsync(m_appendQueue, [buffer = Ref { buffer }, parser = m_parser]() mutable {
        return MediaPromise::createAndSettle(parser->appendData(WTF::move(buffer)));
    })->whenSettled(m_runningQueue, [weakThis = ThreadSafeWeakPtr { *this }](auto&& result) {
        if (RefPtr protectedThis = weakThis.get())
            protectedThis->appendCompleted(!!result);
    });
}

// FIXME: (rdar://N) A Swift @cxx member cannot return a CALayer ("cannot be represented in C++").
PlatformLayer* MediaPlayerPrivateWebM::platformLayer()
{
    return m_renderer->platformVideoLayer();
}

Ref<MediaTimePromise> MediaPlayerPrivateWebM::seekToTarget(const SeekTarget& target)
{
    assertIsMainThread();
    ALWAYS_LOG(LOGIDENTIFIER, "time = ", target.time, ", negativeThreshold = ", target.negativeThreshold, ", positiveThreshold = ", target.positiveThreshold);

    m_pendingSeek = target;
    m_hasPendingSeek = true;

    if (m_seekTimer.isActive())
        m_seekTimer.stop();
    m_seekTimer.startOneShot(0_s);

    m_seekPromise.emplace(PlatformMediaError::Cancelled);
    return *m_seekPromise;
}

void MediaPlayerPrivateWebM::seekInternal()
{
    assertIsMainThread();
    if (!m_pendingSeek)
        return;

    ALWAYS_LOG(LOGIDENTIFIER, m_pendingSeek->time);

    auto seekTarget = std::exchange(m_pendingSeek, { }).value();
    m_hasPendingSeek = false;

    ensureOnRunningQueue([weakThis = ThreadSafeWeakPtr { *this }, seekTarget] {
        RefPtr protectedThis = weakThis.get();
        if (!protectedThis)
            return;

        assertIsCurrent(protectedThis->runningQueue());
        auto seekTime = seekTarget.time;
        protectedThis->m_lastSeekTime = seekTime;
        protectedThis->cancelPendingSeek();
        protectedThis->m_seeking = true;
        protectedThis->m_renderer->stall();
        protectedThis->waitForTimeBuffered(seekTime)->whenSettled(protectedThis->m_runningQueue, [weakThis, seekTime](auto&& result) {
            RefPtr protectedThis = weakThis.get();
            if (!result || !protectedThis)
                return MediaTimePromise::createAndReject(PlatformMediaError::Cancelled); // seek cancelled.
            return protectedThis->m_renderer->prepareToSeek(seekTime);
        })->whenSettled(protectedThis->m_runningQueue, [weakThis, seekTime](auto&& result) {
            RefPtr protectedThis = weakThis.get();
            if (!result || !protectedThis)
                return;
            if (!result->isIndefinite()) {
                protectedThis->completeSeek(*result);
                return;
            }
            protectedThis->reenqueueMediaForTime(seekTime);
            protectedThis->m_renderer->finishSeek(seekTime)->whenSettled(protectedThis->m_runningQueue, [weakThis, seekTime](auto&& result) {
                RefPtr protectedThis = weakThis.get();
                if (!protectedThis)
                    return;
                protect(protectedThis->m_rendererSeekRequest)->complete();

                if (!result)
                    return;
                protectedThis->completeSeek(seekTime);
            })->track(protectedThis->m_rendererSeekRequest);
        });
    });
}

void MediaPlayerPrivateWebM::cancelPendingSeek()
{
    assertIsCurrent(runningQueue());
    if (m_rendererSeekRequest->hasCallback())
        protect(m_rendererSeekRequest)->disconnect();
    m_waitForTimeBufferedPromise.reset();
}

void MediaPlayerPrivateWebM::completeSeek(const MediaTime& seekedTime)
{
    assertIsCurrent(runningQueue());
    ALWAYS_LOG(LOGIDENTIFIER, "");

    m_seeking = false;

    // The time-reached action is one-shot; re-arm it so the next end of media is reported.
    durationReachedActionIfNeeded();

    monitorReadyState();

    ensureOnMainThread([weakThis = ThreadSafeWeakPtr { *this }, seekedTime] {
        RefPtr protectedThis = weakThis.get();
        if (!protectedThis)
            return;
        assertIsMainThread();
        if (auto seekPromise = std::exchange(protectedThis->m_seekPromise, std::nullopt))
            seekPromise->resolve(seekedTime);
    });
}

Ref<GenericPromise> MediaPlayerPrivateWebM::waitForTimeBuffered(const MediaTime& time)
{
    assertIsCurrent(runningQueue());
    ASSERT(!m_waitForTimeBufferedPromise);

    if (m_buffered.containWithEpsilon(time, timeFudgeFactor())) {
        ALWAYS_LOG(LOGIDENTIFIER, "buffered contains seektime, resolving");
        return GenericPromise::createAndResolve();
    }

    ensureOnMainThread([weakThis = ThreadSafeWeakPtr { *this }] {
        if (RefPtr protectedThis = weakThis.get())
            protectedThis->setReadyState(MediaPlayer::ReadyState::HaveMetadata);
    });

    ALWAYS_LOG(LOGIDENTIFIER, "buffered doesn't contain seektime waiting");
    m_waitForTimeBufferedPromise.emplace();
    return m_waitForTimeBufferedPromise->promise();
}

void MediaPlayerPrivateWebM::resolveWaitForTimeBufferedPromiseIfPossible()
{
    assertIsCurrent(runningQueue());
    if (!m_waitForTimeBufferedPromise || !m_buffered.containWithEpsilon(m_lastSeekTime, timeFudgeFactor()))
        return;
    ALWAYS_LOG(LOGIDENTIFIER, "can continue seeking data is now buffered");
    m_waitForTimeBufferedPromise->resolve();
    m_waitForTimeBufferedPromise.reset();
}

const PlatformTimeRanges& MediaPlayerPrivateWebM::buffered() const WTF_IGNORES_THREAD_SAFETY_ANALYSIS
{
    assertIsMainThread();
    return m_bufferedMainThread;
}

// FIXME: Move this to Swift when Swift imports GraphicsContext (it is not a member of the WebCore module in Swift).
void MediaPlayerPrivateWebM::paint(GraphicsContext& context, FloatRect rect)
{
    assertIsMainThread();
    paintCurrentFrameInContext(context, rect);
}

// FIXME: Move this to Swift when Swift imports GraphicsContext (it is not a member of the WebCore module in Swift).
void MediaPlayerPrivateWebM::paintCurrentFrameInContext(GraphicsContext& context, FloatRect outputRect)
{
    assertIsMainThread();
    m_renderer->paintCurrentVideoFrameInContext(context, outputRect);
}

Ref<MediaPlayer::BitmapImagePromise> MediaPlayerPrivateWebM::bitmapImageForCurrentTime()
{
    assertIsMainThread();
    return m_renderer->currentBitmapImage();
}

void MediaPlayerPrivateWebM::durationReachedActionIfNeeded()
{
    assertIsCurrent(runningQueue());

    if (!m_duration.isValid() || !m_duration.isFinite() || m_stallRequest->hasCallback())
        return;

    m_renderer->cancelTimeReachedAction();

    m_renderer->notifyTimeReachedAndStall(m_duration)->whenSettled(runningQueue(), [weakThis = ThreadSafeWeakPtr { *this }](MediaTimePromise::Result&& result) {
        RefPtr protectedThis = weakThis.get();
        if (!protectedThis)
            return;
        protect(protectedThis->m_stallRequest)->complete();
        if (!result)
            return;
        ensureOnMainThread([weakThis] {
            RefPtr protectedThis = weakThis.get();
            if (!protectedThis)
                return;
            if (protectedThis->currentTime() >= protectedThis->duration())
                protectedThis->m_renderer->pause();
            if (RefPtr player = protectedThis->m_player.get())
                player->timeChanged();
        });
    })->track(protect(m_stallRequest));
}

void MediaPlayerPrivateWebM::disconnectStallRequestIfNeeded()
{
    assertIsCurrent(runningQueue());
    if (m_stallRequest->hasCallback())
        protect(m_stallRequest)->disconnect();
}

// FIXME: (rdar://N) A Swift @cxx member cannot take a CALayer ("cannot be represented in C++").
void MediaPlayerPrivateWebM::setVideoFullscreenLayer(PlatformLayer *videoFullscreenLayer, WTF::Function<void()>&& completionHandler)
{
    assertIsMainThread();
    m_renderer->setVideoFullscreenLayer(videoFullscreenLayer, WTF::move(completionHandler));
}

// FIXME: (rdar://N) Swift cannot take an abstract C++ class (TextTrackRepresentation) as a parameter.
void MediaPlayerPrivateWebM::setTextTrackRepresentation(TextTrackRepresentation* representation)
{
    assertIsMainThread();
    m_renderer->setTextTrackRepresentation(representation);
}

// FIXME: Move this to Swift when WTF has a Swift spelling of MAKE_STATIC_STRING_IMPL.
String MediaPlayerPrivateWebM::engineDescription() const
{
    static NeverDestroyed<String> description(MAKE_STATIC_STRING_IMPL("Cocoa WebM Engine"));
    return description;
}

bool MediaPlayerPrivateWebM::enqueueNextSample(TrackBuffer& trackBuffer, TrackID trackId)
{
    RefPtr sample = trackBuffer.nextSample();
    if (!sample)
        return false;
    enqueueSample(sample.releaseNonNull(), trackId);
    return true;
}

void MediaPlayerPrivateWebM::notifyClientWhenReadyForMoreSamples(TrackID trackId)
{
    assertIsCurrent(runningQueue());
    if (m_requestReadyForMoreSamplesSetMap[trackId])
        return;
    m_requestReadyForMoreSamplesSetMap[trackId] = true;

    auto trackIdentifier = maybeTrackIdentifierFor(trackId);
    if (!trackIdentifier)
        return; // track hasn't been enabled yet.
    m_renderer->requestMediaDataWhenReady(*trackIdentifier)->whenSettled(m_runningQueue, [weakThis = ThreadSafeWeakPtr { *this }, trackId](auto&& result) {
        if (RefPtr protectedThis = weakThis.get(); protectedThis && result)
            protectedThis->didBecomeReadyForMoreSamples(trackId);
    });
}

WTFLogChannel& MediaPlayerPrivateWebM::logChannel() const
{
    return LogMedia;
}

class MediaPlayerFactoryWebM final : public MediaPlayerFactory {
    WTF_MAKE_TZONE_ALLOCATED_INLINE(MediaPlayerFactoryWebM);
    WTF_OVERRIDE_DELETE_FOR_CHECKED_PTR(MediaPlayerFactoryWebM);
private:
    MediaPlayerEnums::MediaEngineIdentifier identifier() const final { return MediaPlayerEnums::MediaEngineIdentifier::CocoaWebM; };

    Ref<MediaPlayerPrivateInterface> createMediaEnginePlayer(MediaPlayer& player) const final
    {
        return MediaPlayerPrivateWebM::create(player);
    }

    void getSupportedTypes(HashSet<String>& types) const final
    {
        return MediaPlayerPrivateWebM::getSupportedTypes(types);
    }

    MediaPlayer::SupportsType supportsTypeAndCodecs(const MediaEngineSupportParameters& parameters) const final
    {
        return MediaPlayerPrivateWebM::supportsType(parameters);
    }

    MediaPlayerScope supportedScope() const final
    {
        return hasPlatformStrategies() ? MediaPlayerScope::Playback : MediaPlayerScope::Supports;
    }
};

void MediaPlayerPrivateWebM::registerMediaEngine(MediaEngineRegistrar registrar)
{
    if (shouldRegisterMediaEngine())
        registrar(makeUnique<MediaPlayerFactoryWebM>());
}

// FIXME: Move these to Swift when WebKit builds this Swift for visionOS.
#if HAVE(SPATIAL_TRACKING_LABEL)
String MediaPlayerPrivateWebM::defaultSpatialTrackingLabel() const
{
    assertIsMainThread();
    return m_defaultSpatialTrackingLabel;
}

void MediaPlayerPrivateWebM::setDefaultSpatialTrackingLabel(const String& defaultSpatialTrackingLabel)
{
    assertIsMainThread();
    if (m_defaultSpatialTrackingLabel == defaultSpatialTrackingLabel)
        return;
    m_defaultSpatialTrackingLabel = defaultSpatialTrackingLabel;
    updateSpatialTrackingLabel();
}

String MediaPlayerPrivateWebM::spatialTrackingLabel() const
{
    assertIsMainThread();
    return m_spatialTrackingLabel;
}

void MediaPlayerPrivateWebM::setSpatialTrackingLabel(const String& spatialTrackingLabel)
{
    assertIsMainThread();
    if (m_spatialTrackingLabel == spatialTrackingLabel)
        return;
    m_spatialTrackingLabel = spatialTrackingLabel;
    updateSpatialTrackingLabel();
}

void MediaPlayerPrivateWebM::updateSpatialTrackingLabel()
{
    assertIsMainThread();
#if HAVE(SPATIAL_AUDIO_EXPERIENCE)
    RefPtr player = m_player.get();
    m_renderer->setSpatialTrackingInfo(player && player->prefersSpatialAudioExperience(), player ? player->soundStageSize() : MediaPlayer::SoundStageSize::Auto, player ? player->sceneIdentifier() : emptyString(), m_defaultSpatialTrackingLabel, m_spatialTrackingLabel);
#else
    m_renderer->setSpatialTrackingInfo(false, MediaPlayer::SoundStageSize::Auto, { }, m_defaultSpatialTrackingLabel, m_spatialTrackingLabel);
#endif
}
#endif

// FIXME: Move this to Swift when WebKit builds this Swift for visionOS.
#if ENABLE(LINEAR_MEDIA_PLAYER)
void MediaPlayerPrivateWebM::setVideoTarget(const PlatformVideoTarget& videoTarget)
{
    assertIsMainThread();
    ALWAYS_LOG(LOGIDENTIFIER, !!videoTarget);
    m_renderer->setVideoTarget(videoTarget);
}
#endif

// FIXME: Move these to Swift when WebKit builds this Swift for iOS.
#if PLATFORM(IOS_FAMILY)
void MediaPlayerPrivateWebM::sceneIdentifierDidChange()
{
    assertIsMainThread();
#if HAVE(SPATIAL_TRACKING_LABEL)
    updateSpatialTrackingLabel();
#endif
}

void MediaPlayerPrivateWebM::applicationWillResignActive()
{
    assertIsMainThread();
    ALWAYS_LOG(LOGIDENTIFIER);
    m_renderer->applicationWillResignActive();
    m_applicationIsActive = false;
}

void MediaPlayerPrivateWebM::applicationDidBecomeActive()
{
    assertIsMainThread();
    ALWAYS_LOG(LOGIDENTIFIER);
    m_applicationIsActive = true;
    ensureOnRunningQueue([weakThis = ThreadSafeWeakPtr { *this }] {
        if (RefPtr protectedThis = weakThis.get())
            protectedThis->flushVideoIfNeeded();
    });
}
#endif

Ref<MediaPlayer::HostingContextPromise> MediaPlayerPrivateWebM::requestHostingContext()
{
    assertIsMainThread();
    return m_renderer->requestHostingContext();
}

} // namespace WebCore

#endif // ENABLE(COCOA_WEBM_PLAYER)
