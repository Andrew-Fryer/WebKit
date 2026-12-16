/*
 * Copyright (C) 2013-2024 Apple Inc. All rights reserved.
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
#import "MediaPlayerPrivateMediaSourceAVFObjC.h"

#if ENABLE(MEDIA_SOURCE) && USE(AVFOUNDATION)

#import "AVAssetMIMETypeCache.h"
#import "CDMSessionAVContentKeySession.h"
#import "GraphicsContext.h"
#import "Logging.h"
#import "MediaPlayerIdentifier.h"
#import "MediaSourcePrivateAVFObjC.h"
#import "MediaSourcePrivateClient.h"
#import "MediaStrategy.h"
#import "PlatformStrategies.h"
#import "TextTrackRepresentation.h"
#import <AVFoundation/AVFoundation.h>
#import <QuartzCore/CALayer.h>
#import <wtf/MainThread.h>
#import <wtf/NativePromise.h>
#import <wtf/NeverDestroyed.h>
#import <wtf/TZoneMallocInlines.h>
#import <wtf/WeakPtr.h>

@interface AVSampleBufferDisplayLayer (Staging_100128644)
@property (assign, nonatomic) BOOL preventsAutomaticBackgroundingDuringVideoPlayback;
@end

namespace WebCore {

#pragma mark -
#pragma mark MediaPlayerPrivateMediaSourceAVFObjC

// FIXME: (rdar://N) Swift cannot take an abstract C++ class (LoggerHelper) as a parameter.
Ref<AudioVideoRenderer> MediaPlayerPrivateMediaSourceAVFObjC::createRenderer(LoggerHelper& loggerHelper, HTMLMediaElementIdentifier mediaElementIdentifier, MediaPlayerIdentifier playerIdentifier)
{
    RELEASE_ASSERT(hasPlatformStrategies());
    RefPtr renderer = platformStrategies()->mediaStrategy()->createAudioVideoRenderer(&loggerHelper, mediaElementIdentifier, playerIdentifier);
    // Can't be null on cocoa platform.
    return renderer.releaseNonNull();
}

MediaPlayerPrivateMediaSourceAVFObjC::MediaPlayerPrivateMediaSourceAVFObjC(MediaPlayer& player)
    : m_player(player)
    , m_seekTimer(*this, &MediaPlayerPrivateMediaSourceAVFObjC::seekInternal)
    , m_waitForTargetRequest(NativePromiseRequest::create())
    , m_rendererPrepareSeekRequest(NativePromiseRequest::create())
    , m_rendererFinishSeekRequest(NativePromiseRequest::create())
    , m_stallRequest(NativePromiseRequest::create())
    , m_networkState(MediaPlayer::NetworkState::Empty)
    , m_pageIsVisible { player.pageIsVisible() }
    , m_viewportVisibility { player.viewportVisibility() }
    , m_logger(player.mediaPlayerLogger())
    , m_logIdentifier(player.mediaPlayerLogIdentifier())
#if HAVE(SPATIAL_TRACKING_LABEL)
    , m_defaultSpatialTrackingLabel(player.defaultSpatialTrackingLabel())
    , m_spatialTrackingLabel(player.spatialTrackingLabel())
#endif
    , m_playerIdentifier(MediaPlayerIdentifier::generate())
    , m_renderer(createRenderer(*this, player.clientIdentifier(), m_playerIdentifier))
{
    ALWAYS_LOG(LOGIDENTIFIER);

#if PLATFORM(MAC)
    m_renderer->setScreenReserved(player.screenReserved());
#endif
}

MediaPlayerPrivateMediaSourceAVFObjC::~MediaPlayerPrivateMediaSourceAVFObjC()
{
    ALWAYS_LOG(LOGIDENTIFIER);

    // Prevent re-entrant callbacks during member destruction. Without this,
    // KVO notifications fired during m_mediaSourcePrivate's destruction can
    // call back into this partially-destroyed object via WeakPtr-guarded
    // callbacks (such as the error callback calling setNetworkState(),
    // which accesses the already-destroyed m_logger).
    weakPtrFactory().revokeAll();

    if (m_stallRequest->hasCallback())
        protect(m_stallRequest)->disconnect();

    cancelPendingSeek();
    m_seekTimer.stop();
    dispatchToRendererQueue([](auto& renderer) {
        renderer.shutdown();
    });
}

#pragma mark -
#pragma mark MediaPlayer Factory Methods

class MediaPlayerFactoryMediaSourceAVFObjC final : public MediaPlayerFactory {
    WTF_MAKE_TZONE_ALLOCATED_INLINE(MediaPlayerFactoryMediaSourceAVFObjC);
    WTF_OVERRIDE_DELETE_FOR_CHECKED_PTR(MediaPlayerFactoryMediaSourceAVFObjC);
private:
    MediaPlayerEnums::MediaEngineIdentifier identifier() const final { return MediaPlayerEnums::MediaEngineIdentifier::AVFoundationMSE; };

    Ref<MediaPlayerPrivateInterface> createMediaEnginePlayer(MediaPlayer& player) const final
    {
        return adoptRef(*new MediaPlayerPrivateMediaSourceAVFObjC(player));
    }

    void getSupportedTypes(HashSet<String>& types) const final
    {
        return MediaPlayerPrivateMediaSourceAVFObjC::getSupportedTypes(types);
    }

    MediaPlayer::SupportsType supportsTypeAndCodecs(const MediaEngineSupportParameters& parameters) const final
    {
        return MediaPlayerPrivateMediaSourceAVFObjC::supportsTypeAndCodecs(parameters);
    }

    // Only reached when registered locally; registerMediaEngine may instead install
    // a remote proxy for this engine.
    MediaPlayerScope supportedScope() const final
    {
        return hasPlatformStrategies() ? MediaPlayerScope::Playback : MediaPlayerScope::Supports;
    }
};

void MediaPlayerPrivateMediaSourceAVFObjC::registerMediaEngine(MediaEngineRegistrar registrar)
{
    if (!isAvailable())
        return;

    ASSERT(AVAssetMIMETypeCache::singleton().isAvailable());

    registrar(makeUnique<MediaPlayerFactoryMediaSourceAVFObjC>());
}

void MediaPlayerPrivateMediaSourceAVFObjC::getSupportedTypes(HashSet<String>& types)
{
    types.clear();
}

#pragma mark -
#pragma mark MediaPlayerPrivateInterface Overrides

PlatformLayer* MediaPlayerPrivateMediaSourceAVFObjC::platformLayer()
{
    return m_renderer->platformVideoLayer();
}

// FIXME: (rdar://192229333) A Swift @implementation member cannot take a move-only C++ type or an rvalue reference; this goes when it can.
bool MediaPlayerPrivateMediaSourceAVFObjC::setCurrentTimeDidChangeCallback(MediaPlayer::CurrentTimeDidChangeCallback&& callback)
{
    return setCurrentTimeDidChangeCallbackImpl(WTF::move(callback));
}

// FIXME: (rdar://N) Swift cannot implement a C++ member that takes a const reference without @unsafe, so these forward to members that take none.
void MediaPlayerPrivateMediaSourceAVFObjC::load(const String&)
{
    loadUnsupported();
}

void MediaPlayerPrivateMediaSourceAVFObjC::load(const URL&, const LoadOptions& options, MediaSourcePrivateClient& client)
{
    assertIsMainThread();
    m_loadOptions = options;
    loadMediaSource(options.videoRendererPreferences, client);
}

Ref<MediaTimePromise> MediaPlayerPrivateMediaSourceAVFObjC::seekToTarget(const SeekTarget& target)
{
    assertIsMainThread();
    ALWAYS_LOG(LOGIDENTIFIER, "time = ", target.time, ", negativeThreshold = ", target.negativeThreshold, ", positiveThreshold = ", target.positiveThreshold);

    m_pendingSeek = target;

    if (m_seekTimer.isActive())
        m_seekTimer.stop();
    m_seekTimer.startOneShot(0_s);

    m_seekPromise.emplace(PlatformMediaError::Cancelled);
    return *m_seekPromise;
}

void MediaPlayerPrivateMediaSourceAVFObjC::seekInternal()
{
    assertIsMainThread();
    if (!m_pendingSeek)
        return;

    RefPtr mediaSourcePrivate = m_mediaSourcePrivate;
    if (!mediaSourcePrivate)
        return;

    auto pendingSeek = std::exchange(m_pendingSeek, { }).value();
    m_lastSeekTime = pendingSeek.time;

    m_seeking = true;

    cancelPendingSeek();

    stall();

    ALWAYS_LOG(LOGIDENTIFIER);

    // Wait until the user agent has established whether or not the
    // media data for the new playback position is available, and, if it is, until it has decoded enough data
    // to play back that position" step of the seek algorithm:
    protect(m_mediaSourcePrivate)->waitForTarget(pendingSeek)->whenSettled(RunLoop::mainSingleton(), [weakThis = WeakPtr { *this }] (auto&& result) {
        assertIsMainThread();
        RefPtr protectedThis = weakThis.get();
        if (!protectedThis)
            return;
        protectedThis->m_waitForTargetRequest->complete();

        if (!result)
            return; // seek cancelled;
        protectedThis->continueSeek(*result);
    })->track(m_waitForTargetRequest);
}

void MediaPlayerPrivateMediaSourceAVFObjC::continueSeek(const MediaTime& seekTime)
{
    assertIsMainThread();
    ALWAYS_LOG(LOGIDENTIFIER, seekTime);

    m_lastSeekTime = seekTime;
    invokeAsync(MediaSourcePrivateAVFObjC::queueSingleton(), [renderer = m_renderer, seekTime] -> Ref<MediaTimePromise> {
        return renderer->prepareToSeek(seekTime);
    })->whenSettled(RunLoop::mainSingleton(), [weakThis = WeakPtr { *this }, seekTime] (auto&& result) {
        assertIsMainThread();
        RefPtr protectedThis = weakThis.get();
        if (!protectedThis)
            return;

        protectedThis->m_rendererPrepareSeekRequest->complete();

        if (!result)
            return;
        if (result->isIndefinite()) {
            protectedThis->setHasAvailableVideoFrame(false);
            protectedThis->reenqueueMediaForTimeAndFinishSeek(seekTime);
            return;
        }
        if (RefPtr mediaSourcePrivate = protectedThis->m_mediaSourcePrivate)
            mediaSourcePrivate->clearReenqueuePending();
        protectedThis->completeSeek(*result);
    })->track(m_rendererPrepareSeekRequest);
}

void MediaPlayerPrivateMediaSourceAVFObjC::reenqueueMediaForTimeAndFinishSeek(const MediaTime& seekTime)
{
    assertIsMainThread();
    ALWAYS_LOG(LOGIDENTIFIER, seekTime);

    // Refresh the renderer's stall cap before finishSeek, since finishSeek
    // may resume playback on the GPU side. The cap programmed for the
    // pre-seek playhead may be stale.
    resetStallForTime(seekTime);

    GenericPromise::all({
        protect(m_mediaSourcePrivate)->reenqueueMediaForTime(seekTime),
        invokeAsync(MediaSourcePrivateAVFObjC::queueSingleton(), [renderer = m_renderer, seekTime] -> Ref<GenericPromise> {
            return renderer->finishSeek(seekTime);
        })
    })->whenSettled(RunLoop::mainSingleton(), [weakThis = WeakPtr { *this }, seekTime](auto&& result) {
        assertIsMainThread();
        RefPtr protectedThis = weakThis.get();
        if (!protectedThis)
            return;

        protectedThis->m_rendererFinishSeekRequest->complete();

        if (!result)
            return; // cancelled.

        protectedThis->completeSeek(seekTime);
    })->track(m_rendererFinishSeekRequest);
}

void MediaPlayerPrivateMediaSourceAVFObjC::completeSeek(const MediaTime& seekedTime)
{
    assertIsMainThread();
    ALWAYS_LOG(LOGIDENTIFIER, "");

    m_lastSeekTime = seekedTime;

    // The renderer seek is done and its target frame is available.
    if (hasVideo())
        setHasAvailableVideoFrame(true);
    m_seeking = false;

    // Apply the playback state and deliver any pending readyState change before resolving the seek,
    // so that 'seeked' follows the resulting readyState events.
    updateStateFromReadyState();

    if (auto promise = std::exchange(m_seekPromise, std::nullopt))
        promise->resolve(m_lastSeekTime);
}

const PlatformTimeRanges& MediaPlayerPrivateMediaSourceAVFObjC::buffered() const
{
    return PlatformTimeRanges::emptyRanges();
}

void MediaPlayerPrivateMediaSourceAVFObjC::resetStallForTime(const MediaTime& time)
{
    assertIsMainThread();
    if (m_stallRequest->hasCallback())
        protect(m_stallRequest)->disconnect();
    m_renderer->cancelTimeReachedAction();

    auto logSiteIdentifier = LOGIDENTIFIER;
    UNUSED_PARAM(logSiteIdentifier);
    auto onStallReached = [weakThis = WeakPtr { *this }, logSiteIdentifier](MediaTimePromise::Result&& result) {
        assertIsMainThread();
        RefPtr protectedThis = weakThis.get();
        if (!protectedThis)
            return;

        if (protectedThis->m_stallRequest->hasCallback())
            protect(protectedThis->m_stallRequest)->complete();

        if (!result)
            return;

        // The Request was tracked, so reaching this point means the cap really fired and
        // hasn't been superseded by a newer resetStallForTime — bufferedChanged would have
        // disconnected the Request before reinstalling. No need to re-check hasFutureTime.
        MediaTime now = protectedThis->currentTime();
        ALWAYS_LOG_WITH_THIS(protectedThis, logSiteIdentifier, "boundary time observer called, now = ", now);

        if (protectedThis->seeking())
            return; // seek owns state transitions
        if (now >= protectedThis->duration())
            protectedThis->pause();
        protectedThis->timeChanged();
    };

    if (time >= duration()) {
        ALWAYS_LOG(LOGIDENTIFIER, "playhead ", time, " is at or past duration ", duration(), "; stalling");
        if (shouldBePlaying())
            stall();
        onStallReached(time);
        return;
    }

    if (!protect(m_mediaSourcePrivate)->hasFutureTime(time) && shouldBePlaying()) {
        ALWAYS_LOG(LOGIDENTIFIER, "Not having data to play at time: ", time, " stalling");
        stall();
    }

    auto stallAtTime = protect(m_mediaSourcePrivate)->nextStallTime(time);
    ALWAYS_LOG(LOGIDENTIFIER, "will stall playback at time: ", stallAtTime);
    m_renderer->notifyTimeReachedAndStall(stallAtTime)->whenSettled(RunLoop::mainSingleton(), WTF::move(onStallReached))->track(protect(m_stallRequest));
}

Ref<MediaPlayer::BitmapImagePromise> MediaPlayerPrivateMediaSourceAVFObjC::bitmapImageForCurrentTime()
{
    return m_renderer->currentBitmapImage();
}

void MediaPlayerPrivateMediaSourceAVFObjC::paint(GraphicsContext& context, FloatRect rect)
{
    paintCurrentFrameInContext(context, rect);
}

void MediaPlayerPrivateMediaSourceAVFObjC::paintCurrentFrameInContext(GraphicsContext& context, FloatRect outputRect)
{
    m_renderer->paintCurrentVideoFrameInContext(context, outputRect);
}

// FIXME: (rdar://170854276) Swift cannot spell a class template specialization; this goes when it can.
Ref<AudioVideoRenderer> MediaPlayerPrivateMediaSourceAVFObjC::audioVideoRenderer() const
{
    return m_renderer;
}

String MediaPlayerPrivateMediaSourceAVFObjC::engineDescription() const
{
    static NeverDestroyed<String> description(MAKE_STATIC_STRING_IMPL("AVFoundation MediaSource Engine"));
    return description;
}

#pragma mark -
#pragma mark Utility Methods

#if ENABLE(LEGACY_ENCRYPTED_MEDIA)
// FIXME: Move this to Swift when Swift imports CDMSessionAVContentKeySession.
RefPtr<CDMSessionAVContentKeySession> MediaPlayerPrivateMediaSourceAVFObjC::cdmSession() const
{
    assertIsMainThread();
    return m_session.get();
}

// FIXME: (rdar://N) Swift cannot take an abstract C++ class (LegacyCDMSession) as a parameter.
void MediaPlayerPrivateMediaSourceAVFObjC::setCDMSession(LegacyCDMSession* session)
{
    ALWAYS_LOG(LOGIDENTIFIER);

    m_renderer->setCDMSession(session);
}

#endif // ENABLE(LEGACY_ENCRYPTED_MEDIA)

const Vector<ContentType>& MediaPlayerPrivateMediaSourceAVFObjC::mediaContentTypesRequiringHardwareSupport() const
{
    return m_player.get()->mediaContentTypesRequiringHardwareSupport();
}

RetainPtr<PlatformLayer> MediaPlayerPrivateMediaSourceAVFObjC::createVideoFullscreenLayer()
{
    return adoptNS([[CALayer alloc] init]);
}

void MediaPlayerPrivateMediaSourceAVFObjC::setVideoFullscreenLayer(PlatformLayer *videoFullscreenLayer, WTF::Function<void()>&& completionHandler)
{
    m_renderer->setVideoFullscreenLayer(videoFullscreenLayer, WTF::move(completionHandler));
}

void MediaPlayerPrivateMediaSourceAVFObjC::setTextTrackRepresentation(TextTrackRepresentation* representation)
{
    m_renderer->setTextTrackRepresentation(representation);
}

WTFLogChannel& MediaPlayerPrivateMediaSourceAVFObjC::logChannel() const
{
    return LogMediaSource;
}

#if HAVE(SPATIAL_TRACKING_LABEL)
String MediaPlayerPrivateMediaSourceAVFObjC::defaultSpatialTrackingLabel() const
{
    assertIsMainThread();
    return m_defaultSpatialTrackingLabel;
}

void MediaPlayerPrivateMediaSourceAVFObjC::setDefaultSpatialTrackingLabel(const String& defaultSpatialTrackingLabel)
{
    assertIsMainThread();
    if (m_defaultSpatialTrackingLabel == defaultSpatialTrackingLabel)
        return;
    m_defaultSpatialTrackingLabel = defaultSpatialTrackingLabel;
    updateSpatialTrackingLabel();
}

String MediaPlayerPrivateMediaSourceAVFObjC::spatialTrackingLabel() const
{
    assertIsMainThread();
    return m_spatialTrackingLabel;
}

void MediaPlayerPrivateMediaSourceAVFObjC::setSpatialTrackingLabel(const String& spatialTrackingLabel)
{
    assertIsMainThread();
    if (m_spatialTrackingLabel == spatialTrackingLabel)
        return;
    m_spatialTrackingLabel = spatialTrackingLabel;
    updateSpatialTrackingLabel();
}

void MediaPlayerPrivateMediaSourceAVFObjC::updateSpatialTrackingLabel()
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

#if ENABLE(LINEAR_MEDIA_PLAYER)
void MediaPlayerPrivateMediaSourceAVFObjC::setVideoTarget(const PlatformVideoTarget& videoTarget)
{
    ALWAYS_LOG(LOGIDENTIFIER, !!videoTarget);
    m_renderer->setVideoTarget(videoTarget);
}
#endif

#if PLATFORM(IOS_FAMILY)
void MediaPlayerPrivateMediaSourceAVFObjC::sceneIdentifierDidChange()
{
#if HAVE(SPATIAL_TRACKING_LABEL)
    updateSpatialTrackingLabel();
#endif
}

void MediaPlayerPrivateMediaSourceAVFObjC::applicationWillResignActive()
{
    assertIsMainThread();
    ALWAYS_LOG(LOGIDENTIFIER);
    m_renderer->applicationWillResignActive();
    m_applicationIsActive = false;
}

void MediaPlayerPrivateMediaSourceAVFObjC::applicationDidBecomeActive()
{
    assertIsMainThread();
    ALWAYS_LOG(LOGIDENTIFIER);
    m_applicationIsActive = true;
    flushVideoIfNeeded();
}
#endif

Ref<MediaPlayer::HostingContextPromise> MediaPlayerPrivateMediaSourceAVFObjC::requestHostingContext()
{
    assertIsMainThread();
    return m_renderer->requestHostingContext();
}

} // namespace WebCore

#endif
