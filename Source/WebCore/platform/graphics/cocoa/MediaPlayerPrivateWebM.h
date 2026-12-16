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

#pragma once

#include <wtf/Platform.h>
#if ENABLE(COCOA_WEBM_PLAYER)

#include <WebCore/AudioTrackPrivateWebM.h>
#include <WebCore/AudioVideoRenderer.h>
#include <WebCore/HTMLMediaElementIdentifier.h>
#include <WebCore/MediaPlayerPrivate.h>
#include <WebCore/MediaStrategy.h>
#include <WebCore/PlatformLayer.h>
#include <WebCore/PlatformStrategies.h>
#include <WebCore/SourceBufferParserWebM.h>
#include <WebCore/TimeRanges.h>
#include <WebCore/TrackBuffer.h>
#include <WebCore/VideoFrame.h>
#include <WebCore/VideoFrameMetadata.h>
#include <WebCore/VideoTrackPrivateWebM.h>
#include <WebCore/WebMResourceClient.h>
#include <wtf/HashFunctions.h>
#include <wtf/LoggerHelper.h>
#include <wtf/MachSendRightAnnotated.h>
#include <wtf/NativePromise.h>
#include <wtf/RefCountable.h>
#include <wtf/StdUnorderedMap.h>
#include <wtf/TZoneMalloc.h>
#include <wtf/ThreadSafeWeakPtr.h>
#include <wtf/UniqueRef.h>
#include <wtf/Vector.h>

OBJC_PROTOCOL(WebSampleBufferVideoRendering);

typedef struct __CVBuffer* CVBufferRef;
typedef CVBufferRef CVImageBufferRef;
typedef CVImageBufferRef CVPixelBufferRef;

namespace WTF {
class WorkQueue;
}

namespace WebCore {

class AudioTrackPrivateWebM;
class FragmentedSharedBuffer;
class MediaDescription;
class MediaPlaybackTarget;
class MediaSample;
class MediaSampleAVFObjC;
class PixelBufferConformerCV;
class ResourceError;
class SecurityOrigin;
class SharedBuffer;
class TextTrackRepresentation;
class VideoFrame;
class VideoFrameCV;
class VideoTrackPrivateWebM;

// FIXME: (rdar://170854276) Swift cannot spell a class template specialization; these aliases go when it can.
using WebMPlayerOptionalVideoFrameMetadata = std::optional<VideoFrameMetadata>;
using WebMPlayerOptionalVideoPlaybackQualityMetrics = std::optional<VideoPlaybackQualityMetrics>;
using WebMPlayerRefPtrNativeImage = RefPtr<NativeImage>;
using WebMPlayerRefPtrVideoFrame = RefPtr<VideoFrame>;
using WebMPlayerRetainPtrLayer = RetainPtr<PlatformLayer>;
using WebMPlayerTrackIdentifier = TracksRendererManager::TrackIdentifier;
using WebMPlayerOptionalTrackIdentifier = std::optional<TracksRendererManager::TrackIdentifier>;
// FIXME: (rdar://192229333) A Swift @implementation member cannot take a move-only C++ type or an rvalue reference; these go when it can.
using WebMPlayerTaskArgument = WTF::MoveOnlyArgument<Function<void()>>;
using WebMPlayerTimeTaskArgument = WTF::MoveOnlyArgument<Function<void(const MediaTime&)>>;
using WebMPlayerSampleArgument = WTF::MoveOnlyArgument<Ref<MediaSample>>;
using WebMPlayerSampleAVFObjCArgument = WTF::MoveOnlyArgument<Ref<MediaSampleAVFObjC>>;
using WebMPlayerMediaDescriptionArgument = WTF::MoveOnlyArgument<RefPtr<MediaDescription>>;
using WebMPlayerInitializationSegmentArgument = WTF::MoveOnlyArgument<SourceBufferParserWebM::InitializationSegment>;
using WebMPlayerMachSendRightArgument = WTF::MoveOnlyArgument<WTF::MachSendRightAnnotated>;
#if ENABLE(WIRELESS_PLAYBACK_TARGET)
using WebMPlayerPlaybackTargetArgument = WTF::MoveOnlyArgument<Ref<MediaPlaybackTarget>>;
#endif
// FIXME: Move this to Swift when PlatformStrategies is reference counted.
inline CheckedRef<MediaStrategy> webMPlayerMediaStrategy() { return platformStrategies()->mediaStrategy(); }
// FIXME: (rdar://N) Swift cannot build a RetainPtr<CVPixelBufferRef> without an OpaquePointer.
inline RetainPtr<CVPixelBufferRef> webMPlayerRetainedPixelBuffer(const VideoFrame& frame) { return frame.pixelBuffer(); }

class MediaPlayerPrivateWebM
    : public MediaPlayerPrivateInterface
    , public WebMResourceClientParent
    , private LoggerHelper
    , public ThreadSafeRefCountedAndCanMakeThreadSafeWeakPtr<MediaPlayerPrivateWebM, WTF::DestructionThread::Main> {
    WTF_MAKE_TZONE_ALLOCATED(MediaPlayerPrivateWebM);
public:
    static Ref<MediaPlayerPrivateWebM> create(MediaPlayer&);
    ~MediaPlayerPrivateWebM();

    // FIXME: (rdar://N) swiftc crashes in SerializeSILPass on a signature that names a private nested C++ type, so this is public.
    enum class NeedsFlush: bool {
        No = 0,
        Yes
    };

    constexpr MediaPlayerType mediaPlayerType() const final { return MediaPlayerType::CocoaWebM; }

    static void registerMediaEngine(MediaEngineRegistrar);

    WTF_ABSTRACT_THREAD_SAFE_REF_COUNTED_AND_CAN_MAKE_WEAK_PTR_IMPL;

    // FIXME: (rdar://170854276) Swift cannot spell a class template specialization; this alias goes when it can.
    using MediaPlayerPrivateWebMWeakPtr = ThreadSafeWeakPtr<MediaPlayerPrivateWebM>;

private:
    explicit MediaPlayerPrivateWebM(MediaPlayer&);

    // FIXME: (rdar://N) Swift does not import a std::atomic member.
    MediaPlayer::Preload preloadAtomic() const { return m_preload.load(); }
    void setPreloadAtomic(MediaPlayer::Preload value) { m_preload.store(value); }
    MediaPlayer::Preload exchangePreloadAtomic(MediaPlayer::Preload value) { return m_preload.exchange(value); }
    MediaPlayer::NetworkState networkStateAtomic() const { return m_networkState.load(); }
    void setNetworkStateAtomic(MediaPlayer::NetworkState value) { m_networkState.store(value); }
    MediaPlayer::ReadyState readyStateAtomic() const { return m_readyState.load(); }
    void setReadyStateAtomic(MediaPlayer::ReadyState value) { m_readyState.store(value); }
#if PLATFORM(IOS_FAMILY)
    bool applicationIsActiveAtomic() const { return m_applicationIsActive.load(); }
    void setApplicationIsActiveAtomic(bool value) { m_applicationIsActive.store(value); }
#endif
    bool hasAudioAtomic() const { return m_hasAudio.load(); }
    void setHasAudioAtomic(bool value) { m_hasAudio.store(value); }
    bool hasVideoAtomic() const { return m_hasVideo.load(); }
    void setHasVideoAtomic(bool value) { m_hasVideo.store(value); }
    bool videoFrameHasAlphaAtomic() const { return m_videoFrameHasAlpha.load(); }
    void setVideoFrameHasAlphaAtomic(bool value) { m_videoFrameHasAlpha.store(value); }
    bool loadingProgressedAtomic() const { return m_loadingProgressed.load(); }
    void setLoadingProgressedAtomic(bool value) const { m_loadingProgressed.store(value); }
    bool exchangeLoadingProgressedAtomic(bool value) const { return m_loadingProgressed.exchange(value); }
    bool erroredAtomic() const { return m_errored.load(); }
    void setErroredAtomic(bool value) { m_errored.store(value); }
    bool processingInitializationSegmentAtomic() const { return m_processingInitializationSegment.load(); }
    void setProcessingInitializationSegmentAtomic(bool value) { m_processingInitializationSegment.store(value); }
    bool hasPendingSeekAtomic() const { return m_hasPendingSeek.load(); }
    void setHasPendingSeekAtomic(bool value) { m_hasPendingSeek.store(value); }
    bool seekingAtomic() const { return m_seeking.load(); }
    void setSeekingAtomic(bool value) { m_seeking.store(value); }

    // FIXME: (rdar://N) Swift cannot construct a ThreadSafeWeakPtr from a foreign reference (its constructor fails to instantiate).
    MediaPlayerPrivateWebMWeakPtr weakThisForSwift() { return { *this }; }

    void setPreload(MediaPlayer::Preload) final;
    void doPreload();
    void load(const URL&, const LoadOptions&) final;
    void loadWebM(URL, bool supportsLimitedMatroska, VideoRendererPreferences);
    NODELETE bool needsResourceClient() const;
    bool createResourceClientIfNeeded();

#if ENABLE(MEDIA_SOURCE)
    void load(const URL&, const LoadOptions&, MediaSourcePrivateClient&) final;
    void loadAsMediaSource();
#endif
#if ENABLE(MEDIA_STREAM)
    void load(MediaStreamPrivate&) final;
#endif
    
    // WebMResourceClientParent
    friend class WebMResourceClient;
    void responseReceived(PlatformMediaResource&, const ResourceResponse&) final;
    void redirectReceived(PlatformMediaResource&, const ResourceResponse&) final;
    void dataLengthReceived(size_t) final;
    void dataReceived(const SharedBuffer&) final;
    void loadFailed(const ResourceError&) final;
    // FIXME: (rdar://N) Swift cannot implement a C++ member that takes a const reference without @unsafe, so loadFailed forwards to this.
    void loadFailedImpl(int errorCode);
    void loadFinished() final;

    void cancelLoad() final;

    PlatformLayer* platformLayer() final;

    bool supportsPictureInPicture() const final { return true; }
    bool supportsFullscreen() const final { return true; }

    void prepareToPlay() final;
    void play() final;
    void pause() final;
    bool paused() const final;
    bool timeIsProgressing() const final;
    void playInternal(std::optional<MonotonicTime> = std::nullopt);

    bool supportsPlayAtHostTime() const final { return true; }
    bool supportsPauseAtHostTime() const final { return true; }
    bool playAtHostTime(MonotonicTime) final;
    bool pauseAtHostTime(MonotonicTime) final;

    FloatSize naturalSize() const final;

    bool performTaskAtTime(WebMPlayerTimeTaskArgument, MediaTime) final;
    void audioOutputDeviceChanged() final;

    bool hasVideo() const final { return m_hasVideo.load(std::memory_order_relaxed); }
    bool videoFrameHasAlpha() const final { return m_videoFrameHasAlpha.load(std::memory_order_relaxed); }
    bool hasAudio() const final { return m_hasAudio.load(std::memory_order_relaxed); }

    void setPageIsVisible(bool) final;

    MediaTime timeFudgeFactor() const { return { 1, 10 }; }
    MediaTime currentTime() const final;
    MediaTime duration() const final;
    MediaTime startTime() const final { return MediaTime::zeroTime(); }
    MediaTime initialTime() const final { return MediaTime::zeroTime(); }

    void setRateDouble(double) final;
    double rate() const final;
    double effectiveRate() const final;

    void setVolume(float) final;
    void setMuted(bool) final;

    MediaPlayer::NetworkState networkState() const final { return m_networkState; }
    MediaPlayer::ReadyState readyState() const final { return m_readyState; }

    MediaTime maxTimeSeekable() const final { return duration(); }
    MediaTime minTimeSeekable() const final { return startTime(); }
    const PlatformTimeRanges& buffered() const final;

    void setBufferedRanges(PlatformTimeRanges);
    void updateBufferedFromTrackBuffers(bool);
    void updateDurationFromTrackBuffers();

    void setLoadingProgresssed(bool);
    bool didLoadingProgress() const final;

    RefPtr<NativeImage> nativeImageForCurrentTime() final;
    bool updateLastVideoFrame();
    bool updateLastImage();
    void paint(GraphicsContext&, FloatRect) final;
    void paintCurrentFrameInContext(GraphicsContext&, FloatRect) final;
    RefPtr<VideoFrame> videoFrameForCurrentTime() final;
    ColorSpace colorSpace() final;
    Ref<BitmapImagePromise> bitmapImageForCurrentTime() final;

    void setNaturalSize(FloatSize);
    void effectiveRateChanged();
    void setHasAudio(bool);
    void setHasVideo(bool);
    void setHasAvailableVideoFrame(bool);
    bool hasAvailableVideoFrame() const final;
    void setDuration(MediaTime);
    void durationReachedActionIfNeeded();
    void disconnectStallRequestIfNeeded();
    void setNetworkState(MediaPlayer::NetworkState);
    void setReadyState(MediaPlayer::ReadyState);
    void characteristicsChanged();
    void errorOccurred();

    void setPreservesPitch(bool) final;
    void setPresentationSize(IntSize) final;
    bool supportsAcceleratedRendering() const final { return true; }
    void acceleratedRenderingStateChanged() final;

    RetainPtr<PlatformLayer> createVideoFullscreenLayer() final;
    void setVideoFullscreenLayer(PlatformLayer*, Function<void()>&& completionHandler) final;
    void setVideoFullscreenFrame(FloatRect) final;

    void setTextTrackRepresentation(TextTrackRepresentation*) final;
    void syncTextTrackBounds() final;
        
    String engineDescription() const final;
    MediaPlayer::MovieLoadType movieLoadType() const final { return MediaPlayer::MovieLoadType::Download; }

    bool didPassCORSAccessCheck() const final { return m_didPassCORSAccessCheck; }
    std::optional<bool> isCrossOrigin(const SecurityOrigin&) const final;

#if ENABLE(WIRELESS_PLAYBACK_TARGET)
    bool isCurrentPlaybackTargetWireless() const final;
    void setWirelessPlaybackTarget(WebMPlayerPlaybackTargetArgument) final;
    void setShouldPlayToPlaybackTarget(bool) final;
    bool wirelessVideoPlaybackDisabled() const final { return false; }
#endif

    std::optional<VideoPlaybackQualityMetrics> videoPlaybackQualityMetrics() final;

    void enqueueSample(WebMPlayerSampleArgument, TrackID);
    // FIXME: (rdar://N) Swift copies a C++ class it passes by value even when consumed, so Swift dequeues each sample through this rather than building a MoveOnlyArgument.
    bool enqueueNextSample(TrackBuffer&, TrackID);
    void reenqueSamples(TrackID, NeedsFlush = NeedsFlush::Yes);
    void reenqueueMediaForTime(MediaTime);
    void reenqueueMediaForTime(TrackBuffer&, TrackID, MediaTime, NeedsFlush = NeedsFlush::Yes);
    void notifyClientWhenReadyForMoreSamples(TrackID);

    bool isReadyForMoreSamples(TrackID);
    void didBecomeReadyForMoreSamples(TrackID);
    void appendCompleted(bool);
    void provideMediaData(TrackID);
    void provideMediaData(TrackBuffer&, TrackID);

    void trackDidChangeSelected(VideoTrackPrivate&, bool);
    void trackDidChangeEnabled(AudioTrackPrivate&, bool);

    using InitializationSegment = SourceBufferParserWebM::InitializationSegment;
    void didParseInitializationData(WebMPlayerInitializationSegmentArgument);
    void didProvideMediaDataForTrackId(WebMPlayerSampleAVFObjCArgument, TrackID);
    void didUpdateFormatDescriptionForTrackId(Ref<TrackInfo>&&, TrackID);

    void flushTrack(TrackID);
    void flushVideoIfNeeded();

    void addTrackBuffer(TrackID, WebMPlayerMediaDescriptionArgument);

    void clearTracks(); // Called from destructor (main thread) or running queue

    void startVideoFrameMetadataGathering() final;
    void stopVideoFrameMetadataGathering() final;
    std::optional<VideoFrameMetadata> videoFrameMetadata() final;
    void setResourceOwner(ProcessIdentity) final;

    void checkNewVideoFrameMetadata(MediaTime presentationTime, double displayTime);

    void setShouldDisableHDR(bool) final;
    void setPlatformDynamicRangeLimit(PlatformDynamicRangeLimit) final;
    void playerContentBoxRectChanged(LayoutRect) final;
    void setShouldMaintainAspectRatio(bool) final;
    bool m_shouldMaintainAspectRatio WTF_GUARDED_BY_CAPABILITY(mainThread) { true };

#if HAVE(SPATIAL_TRACKING_LABEL)
    String defaultSpatialTrackingLabel() const final;
    void setDefaultSpatialTrackingLabel(const String&) final;
    String spatialTrackingLabel() const final;
    void setSpatialTrackingLabel(const String&) final;
    void updateSpatialTrackingLabel();
#endif

#if ENABLE(LINEAR_MEDIA_PLAYER)
    void setVideoTarget(const PlatformVideoTarget&) final;
#endif

#if PLATFORM(IOS_FAMILY)
    void sceneIdentifierDidChange() final;
    void applicationWillResignActive() final;
    void applicationDidBecomeActive() final;
#endif

    void isInFullscreenOrPictureInPictureChanged(bool) final;

#if ENABLE(LINEAR_MEDIA_PLAYER)
    bool supportsLinearMediaPlayer() const final { return true; }
#endif

    using TrackIdentifier = TracksRendererManager::TrackIdentifier;
    NODELETE TrackIdentifier trackIdentifierFor(TrackID) const;
    NODELETE std::optional<TrackIdentifier> maybeTrackIdentifierFor(TrackID) const;

    void setLayerRequiresFlush();

    // Remote layer support
    WebCore::HostingContext hostingContext() const final;
    Ref<HostingContextPromise> requestHostingContext() final;
    void setVideoLayerSizeFenced(WebCore::FloatSize, WebMPlayerMachSendRightArgument) final;
    std::optional<MediaPlayerIdentifier> identifier() const final { return m_playerIdentifier; }

    const Logger& logger() const final { return m_logger.get(); }
    ASCIILiteral logClassName() const final { return "MediaPlayerPrivateWebM"_s; }
    uint64_t logIdentifier() const final { return m_logIdentifier; }
    WTFLogChannel& logChannel() const final;

    friend class MediaPlayerFactoryWebM;
    static bool isAvailable();
    // FIXME: (rdar://N) Swift cannot create the std::unique_ptr<MediaPlayerFactory> the registrar takes, so registerMediaEngine stays C++.
    static bool shouldRegisterMediaEngine();
    static void getSupportedTypes(HashSet<String>&);
    static MediaPlayer::SupportsType supportsType(MediaEngineSupportParameters);

    void maybeFinishLoading();
    void readyToProcessData();

    void monitorReadyState();

    static Ref<AudioVideoRenderer> createRenderer(LoggerHelper&, HTMLMediaElementIdentifier, MediaPlayerIdentifier);

    URL m_assetURL WTF_GUARDED_BY_CAPABILITY(mainThread);
    std::atomic<MediaPlayer::Preload> m_preload { MediaPlayer::Preload::Auto };
    ThreadSafeWeakPtr<MediaPlayer> m_player;
    RefPtr<VideoFrame> m_lastVideoFrame WTF_GUARDED_BY_CAPABILITY(mainThread);
    RefPtr<NativeImage> m_lastImage WTF_GUARDED_BY_CAPABILITY(mainThread);
    RefPtr<WebMResourceClient> m_resourceClient WTF_GUARDED_BY_CAPABILITY(mainThread);
    bool m_needsResourceClient WTF_GUARDED_BY_CAPABILITY(mainThread) { true };

    Vector<RefPtr<VideoTrackPrivateWebM>> m_videoTracks WTF_GUARDED_BY_CAPABILITY(runningQueue()); // or in destructor
    Vector<RefPtr<AudioTrackPrivateWebM>> m_audioTracks WTF_GUARDED_BY_CAPABILITY(runningQueue()); // or in destructor
    StdUnorderedMap<TrackID, TrackIdentifier> m_trackIdentifiers WTF_GUARDED_BY_CAPABILITY(runningQueue());
    StdUnorderedMap<TrackID, UniqueRef<TrackBuffer>> m_trackBufferMap WTF_GUARDED_BY_CAPABILITY(runningQueue());
    StdUnorderedMap<TrackID, bool> m_readyForMoreSamplesMap WTF_GUARDED_BY_CAPABILITY(runningQueue());
    StdUnorderedMap<TrackID, bool> m_requestReadyForMoreSamplesSetMap WTF_GUARDED_BY_CAPABILITY(runningQueue());
    PlatformTimeRanges m_buffered WTF_GUARDED_BY_CAPABILITY(runningQueue());
    PlatformTimeRanges m_bufferedMainThread WTF_GUARDED_BY_CAPABILITY(mainThread);

    const Ref<SourceBufferParserWebM> m_parser;
    const Ref<WTF::WorkQueue> m_appendQueue;

    std::atomic<MediaPlayer::NetworkState> m_networkState { MediaPlayer::NetworkState::Empty };
    std::atomic<MediaPlayer::ReadyState> m_readyState { MediaPlayer::ReadyState::HaveNothing };

#if ENABLE(WIRELESS_PLAYBACK_TARGET)
    RefPtr<MediaPlaybackTarget> m_playbackTarget WTF_GUARDED_BY_CAPABILITY(mainThread);
    bool m_shouldPlayToTarget WTF_GUARDED_BY_CAPABILITY(mainThread) { false };
#endif
    const Ref<const Logger> m_logger;
    const uint64_t m_logIdentifier;

    bool m_isGatheringVideoFrameMetadata WTF_GUARDED_BY_CAPABILITY(mainThread) { false };
    std::optional<VideoFrameMetadata> m_videoFrameMetadata WTF_GUARDED_BY_CAPABILITY(mainThread);
    uint64_t m_lastConvertedSampleCount WTF_GUARDED_BY_CAPABILITY(mainThread) { 0 };

    FloatSize m_naturalSize WTF_GUARDED_BY_CAPABILITY(mainThread);
    MediaTime m_duration WTF_GUARDED_BY_CAPABILITY(runningQueue()) { MediaTime::indefiniteTime() };
    MediaTime m_durationMainThread WTF_GUARDED_BY_CAPABILITY(mainThread) { MediaTime::indefiniteTime() };
    double m_rate WTF_GUARDED_BY_CAPABILITY(mainThread) { 1 };

    NODELETE bool isEnabledVideoTrackID(TrackID) const;
    std::optional<TrackID> m_enabledVideoTrackID WTF_GUARDED_BY_CAPABILITY(runningQueue());
    size_t m_contentLength WTF_GUARDED_BY_CAPABILITY(mainThread) { 0 };
    size_t m_contentReceived WTF_GUARDED_BY_CAPABILITY(mainThread) { 0 };
    uint32_t m_pendingAppends WTF_GUARDED_BY_CAPABILITY(runningQueue()) { 0 };
    bool m_layerRequiresFlush WTF_GUARDED_BY_CAPABILITY(runningQueue()) { false };
#if PLATFORM(IOS_FAMILY)
    std::atomic<bool> m_applicationIsActive { true };
#endif
    std::atomic<bool> m_hasAudio { false };
    std::atomic<bool> m_hasVideo { false };
    std::atomic<bool> m_videoFrameHasAlpha { false };
    bool m_hasAvailableVideoFrame WTF_GUARDED_BY_CAPABILITY(mainThread) { false };
    bool m_readyStateIsWaitingForAvailableFrame WTF_GUARDED_BY_CAPABILITY(mainThread) { true };
    bool m_visible WTF_GUARDED_BY_CAPABILITY(mainThread) { false };
    mutable std::atomic<bool> m_loadingProgressed { false };
    bool m_loadFinished WTF_GUARDED_BY_CAPABILITY(runningQueue()) { false };
    std::atomic<bool> m_errored { false };
    std::atomic<bool> m_processingInitializationSegment { false };

    void addSecurityOrigin(URL);
    HashSet<Ref<WebCore::SecurityOrigin>> m_origins;
    bool m_didPassCORSAccessCheck { true };

    // Seek logic support
    Ref<MediaTimePromise> seekToTarget(const SeekTarget&) final;
    NODELETE bool seeking() const;
    void seekInternal();
    void cancelPendingSeek(); // Called from destructor or running queue
    void completeSeek(const MediaTime&);
    Ref<GenericPromise> waitForTimeBuffered(const MediaTime&);
    void resolveWaitForTimeBufferedPromiseIfPossible();
    bool shouldBePlaying() const;

    // FIXME: Move this to Swift when mimeTypeCache() is declared in a header.
    static bool mimeTypeInCache(const String&);
    // FIXME: Move this to Swift when Swift imports PlatformMediaResourceLoader.
    void createWebMResourceClient(bool addRange);
    // FIXME: Move this to Swift when MediaSample has a safe accessor for its CMSampleBuffer.
    static std::optional<uint32_t> sampleMediaType(const Ref<MediaSample>&);
    // FIXME: (rdar://N) Swift cannot call a SampleMap member through TrackBuffer::samples(), which it imports as an UnsafePointer.
    static bool hasSampleWithDecodeKey(TrackBuffer&, MediaTime decodeTime, MediaTime presentationTime);
    // FIXME: (rdar://186106924) Swift imports a std::optional over a move-only type with no members; this goes when it does not.
    bool hasWaitForTimeBufferedPromise() const { assertIsCurrent(runningQueue()); return !!m_waitForTimeBufferedPromise; }
    // FIXME: (rdar://N) Swift cannot call count() on a std::unordered_map whose value is move-only without unsafe.
    bool hasTrackBuffer(TrackID trackId) const { assertIsCurrent(runningQueue()); return m_trackBufferMap.contains(trackId); }
    // FIXME: (rdar://N) Swift cannot subscript a std::unordered_map whose value is move-only, so these stay C++.
    TrackBuffer* trackBufferFor(TrackID);
    void emplaceTrackBuffer(TrackID, RefPtr<MediaDescription>);
    // FIXME: (rdar://N) Swift cannot downcast a foreign reference type, so this uses unsafeRefPtrDowncast.
    // These take only tracks that m_parser, this player's SourceBufferParserWebM, made; didParseInitializationData takes only its segment.
    SWIFT_UNSAFE static RefPtr<VideoTrackPrivateWebM> webMVideoTrack(const RefPtr<VideoTrackPrivate>& track) { return unsafeRefPtrDowncast<VideoTrackPrivateWebM>(track); }
    SWIFT_UNSAFE static RefPtr<AudioTrackPrivateWebM> webMAudioTrack(const RefPtr<AudioTrackPrivate>& track) { return unsafeRefPtrDowncast<AudioTrackPrivateWebM>(track); }
    // FIXME: (rdar://N) A Debug build fails to link two Swift files that subscript one std::unordered_map type (SourceBufferPrivateAVFObjC.swift subscripts these), so these stay C++.
    WebMPlayerOptionalTrackIdentifier findTrackIdentifier(TrackID trackId) const { assertIsCurrent(runningQueue()); auto it = m_trackIdentifiers.find(trackId); return it == m_trackIdentifiers.end() ? std::nullopt : WebMPlayerOptionalTrackIdentifier { it->second }; }
    void setTrackIdentifier(TrackID trackId, WebMPlayerTrackIdentifier identifier) { assertIsCurrent(runningQueue()); m_trackIdentifiers.emplace(trackId, identifier); }
    void eraseTrackIdentifier(TrackID trackId) { assertIsCurrent(runningQueue()); m_trackIdentifiers.erase(trackId); }
    void setReadyForMoreSamples(TrackID trackId, bool value) { assertIsCurrent(runningQueue()); m_readyForMoreSamplesMap[trackId] = value; }
    void eraseReadyForMoreSamples(TrackID trackId) { assertIsCurrent(runningQueue()); m_readyForMoreSamplesMap.erase(trackId); }
    void setRequestReadyForMoreSamples(TrackID trackId, bool value) { assertIsCurrent(runningQueue()); m_requestReadyForMoreSamplesSetMap[trackId] = value; }

    // WorkQueue on which the player is running.
    WorkQueue& runningQueue() const LIFETIME_BOUND { return m_runningQueue.get(); }
    void ensureOnRunningQueue(WebMPlayerTaskArgument);
    NODELETE MediaTime durationOnRunningQueue() const;

    Timer m_seekTimer WTF_GUARDED_BY_CAPABILITY(mainThread);
    MediaTime m_lastSeekTime WTF_GUARDED_BY_CAPABILITY(runningQueue());
    std::optional<SeekTarget> m_pendingSeek WTF_GUARDED_BY_CAPABILITY(mainThread);
    std::atomic<bool> m_hasPendingSeek { false };
    std::optional<GenericPromise::AutoRejectProducer> m_waitForTimeBufferedPromise WTF_GUARDED_BY_CAPABILITY(runningQueue());
    Ref<NativePromiseRequest> m_rendererSeekRequest;
    Ref<NativePromiseRequest> m_stallRequest;
    std::atomic<bool> m_seeking { false };
    std::optional<MediaTimePromise::AutoRejectProducer> m_seekPromise WTF_GUARDED_BY_CAPABILITY(mainThread);
#if HAVE(SPATIAL_TRACKING_LABEL)
    String m_defaultSpatialTrackingLabel WTF_GUARDED_BY_CAPABILITY(mainThread);
    String m_spatialTrackingLabel WTF_GUARDED_BY_CAPABILITY(mainThread);
#endif
    const MediaPlayerIdentifier m_playerIdentifier;
    const Ref<AudioVideoRenderer> m_renderer;
    const Ref<WorkQueue> m_runningQueue;
} DERIVED_CLASS_SWIFT_SHARED_REFERENCE(.ref, .deref) SWIFT_PRIVATE_FILEID("WebCore/MediaPlayerPrivateWebM.swift");

} // namespace WebCore

#endif // ENABLE(COCOA_WEBM_PLAYER)
