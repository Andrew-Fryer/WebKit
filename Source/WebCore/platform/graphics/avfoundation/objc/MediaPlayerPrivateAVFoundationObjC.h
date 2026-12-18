/*
 * Copyright (C) 2011-2026 Apple Inc. All rights reserved.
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

#pragma once

#if ENABLE(VIDEO) && USE(AVFOUNDATION)

#include <CoreMedia/CMTime.h>
#include <CoreVideo/CVPixelBuffer.h>
#include <WebCore/MediaPlayerPrivateAVFoundation.h>
#include <WebCore/SharedBuffer.h>
#include <WebCore/VideoFrameMetadata.h>
#include <wtf/Forward.h>
#include <wtf/MainThreadDispatcher.h>
#include <wtf/Observer.h>
#include <wtf/RobinHoodHashMap.h>
#include <wtf/WorkQueue.h>

OBJC_CLASS AVAssetTrack;
OBJC_CLASS AVAssetResourceLoadingRequest;
OBJC_CLASS AVContentKeySession;
OBJC_CLASS AVMediaSelectionGroup;
// FIXME: These two go with the text track members and addMetadataCue that take them, when Swift can downcast a text track, reach the base's protected m_textTracks, and move SerializedPlatformDataCueValue's RetainPtr (no radar: not yet filed).
OBJC_CLASS AVMediaSelectionOption;
OBJC_CLASS AVMetadataItem;
OBJC_CLASS AVOutputContext;
OBJC_CLASS AVPlayerItem;
OBJC_CLASS AVPlayerItemLegibleOutput;
OBJC_CLASS AVPlayerItemMetadataCollector;
OBJC_CLASS AVPlayerItemMetadataOutput;
OBJC_CLASS AVPlayerItemVideoOutput;
OBJC_CLASS AVPlayerLayer;
OBJC_CLASS AVURLAsset;
OBJC_CLASS NSArray;
OBJC_CLASS NSMutableDictionary;
OBJC_CLASS WebCoreAVFMovieObserver;

// FIXME: Goes with trackFormatIsPlayable, which takes it, when trackIsPlayable moves to Swift.
typedef const struct opaqueCMFormatDescription* CMFormatDescriptionRef;
typedef struct CGImage *CGImageRef;
typedef struct OpaqueFigVideoTarget *FigVideoTargetRef;
typedef NSString *AVMediaCharacteristic;
typedef double NSTimeInterval;

namespace WebCore {

// FIXME: Goes with setTextTrackModeFromSwift, which takes it, when Swift can reach the base's protected m_textTracks (no radar: not yet filed).
enum class InbandTextTrackPrivateMode : uint8_t;

class AudioSourceProviderAVFObjC;
class AudioTrackPrivateAVFObjC;
class CDMInstanceFairPlayStreamingAVFObjC;
class CDMSessionAVFoundationObjC;
class ImageRotationSessionVT;
class InbandChapterTrackPrivateAVFObjC;
class InbandMetadataTextTrackPrivateAVF;
class MediaPlaybackTarget;
class MediaPlayerAVFoundationHost;
class MediaSelectionGroupAVFObjC;
class PixelBufferConformerCV;
class QueuedVideoOutput;
class VideoLayerManagerObjC;
class VideoTrackPrivateAVFObjC;
class WebCoreAVFResourceLoader;

enum class MediaPlayerAVFoundationCachedAnswer : uint8_t { Unknown, No, Yes };

// MediaPlayerPrivateAVFoundation.swift implements the members this doesn't define.
class WEBCORE_EXPORT SWIFT_PRIVATE_FILEID("WebCore/MediaPlayerPrivateAVFoundation.swift") MediaPlayerPrivateAVFoundationObjC final : public MediaPlayerPrivateAVFoundation {
public:
    explicit MediaPlayerPrivateAVFoundationObjC(MediaPlayer&);
    virtual ~MediaPlayerPrivateAVFoundationObjC();

    static void registerMediaEngine(MediaEngineRegistrar);

    void metadataLoaded() final;

    void processCue(NSArray *, NSArray *, const MediaTime&);
    void flushCues();

    bool shouldWaitForLoadingOfResource(AVAssetResourceLoadingRequest *);
    void didCancelLoadingRequest(AVAssetResourceLoadingRequest *);
    void didStopLoadingRequest(AVAssetResourceLoadingRequest *);

#if ENABLE(LEGACY_ENCRYPTED_MEDIA)
    RetainPtr<AVAssetResourceLoadingRequest> takeRequestForKeyURI(const String&);
    void setShouldContinueAfterKeyNeeded(bool) final;
#endif

    void metadataGroupDidArrive(const RetainPtr<NSArray>&, const MediaTime&);
    void metadataDidArrive(const RetainPtr<NSArray>&, const MediaTime&);
    void firstFrameAvailableDidChange(bool);
    void trackEnabledDidChange(bool);

#if ENABLE(WIRELESS_PLAYBACK_TARGET)
    void playbackTargetIsWirelessDidChange();
#endif

    void outputObscuredDueToInsufficientExternalProtectionChanged(bool);

    MediaTime currentTime() const final;
    void outputMediaDataWillChange();
    // Implemented in Swift.
    void processChapterTracks();

    Ref<WebCoreAVFResourceLoader> ensureAVFResourceLoader(AVAssetResourceLoadingRequest *);

    bool isAudible() const { return m_isAudible; }
    void setHasAudioForTesting(bool);

private:
    friend class MediaPlayerAVFoundationHost;

    void durationDidChange(MediaTime);
    void loadedTimeRangesDidChange();

    // FIXME: Move processChapterTrackFromSwift to Swift when Swift can hand a lambda to m_chapterTracks's ensure (no radar: not yet filed).
    void processChapterTrackFromSwift(id);

    // FIXME: Remove these four when Swift can read a Vector member's size or one element without copying: size() copies the Vector, and [i] copies the element's Ref, a retain and release each (no radar: not yet filed).
    size_t audioTrackCountFromSwift() const;
    AudioTrackPrivateAVFObjC& audioTrackFromSwift(size_t) const;
    size_t videoTrackCountFromSwift() const;
    VideoTrackPrivateAVFObjC& videoTrackFromSwift(size_t) const;

#if ENABLE(ENCRYPTED_MEDIA)
    // FIXME: This goes when Swift can downcast a CDMInstance (no radar: not yet filed).
    RefPtr<CDMInstanceFairPlayStreamingAVFObjC> newFairPlayInstance(CDMInstance&) const;
    // FIXME: Move addContentKeyRecipientFromSwift to Swift when attemptToDecryptWithInstance no longer sends AVContentKeySession a nil asset, which AVContentKeySession.h declares nonnull.
    void addContentKeyRecipientFromSwift(AVContentKeySession *) const;

    // Implemented in Swift.
    void cdmInstanceAttached(CDMInstance&) final;
    void cdmInstanceDetached(CDMInstance&) final;
    void attemptToDecryptWithInstance(CDMInstance&) final;
    void setWaitingForKey(bool);
    bool waitingForKey() const final { return m_waitingForKey; }
#endif

    // engine support
    class Factory;
    static bool isAvailable();
    static HashSet<String> supportedTypes();
    // Implemented in Swift.
    static MediaPlayer::SupportsType supportsTypeAndCodecs(MediaEngineSupportParameters);
    static bool supportsKeySystem(String keySystem, String mimeType);
    // FIXME: Move these three to Swift when MediaPlayer's engine factory is ported to Swift, and take const references again then, as Swift cannot implement a const String& parameter without @unsafe (no radar: not yet filed).
    static SecurityOriginDataHashSet originsInMediaCache(String);
    static void clearMediaCache(String, WallTime modifiedSince);
    static void clearMediaCacheForOrigins(String, SecurityOriginDataHashSet);
    // FIXME: Move canDecodeMIMEType to Swift when Swift can name AVAssetMIMETypeCache (no radar: not yet filed).
    static MediaPlayer::SupportsType canDecodeMIMEType(const String&);
#if ENABLE(LEGACY_ENCRYPTED_MEDIA)
    // FIXME: Take a const String& again when @implementation can borrow a C++ value type (no radar: not yet filed).
    static bool keySystemIsSupported(String);
#endif

    void setBufferingPolicy(MediaPlayer::BufferingPolicy) final;

    void tracksChanged() final;

    void cancelLoad() final;

    void notifyTrackModeChanged() final;
    // Implemented in Swift.
    void synchronizeTextTrackState() final;
    // FIXME: These go when Swift can downcast to OutOfBandTextTrackPrivateAVF and reach the base's protected m_textTracks (no radar: not yet filed).
    size_t textTrackCountFromSwift() const;
    AVMediaSelectionOption* outOfBandOptionFromSwift(size_t) const;
    void setTextTrackModeFromSwift(size_t, InbandTextTrackPrivateMode);

    bool timeIsProgressing() const final { return effectiveRate(); }
    void platformPageIsVisibleChanged(bool) final;
    void platformViewportVisibilityChanged(ViewportVisibility) final;

    void platformPlay() final;
    void platformPause() final;
    bool platformPaused() const final;
    void setVolumeLocked(bool) final;
    void setVolume(float) final;
    // Implemented in Swift.
    void setMuted(bool) final;
    void paint(GraphicsContext&, FloatRect) final;
    void paintCurrentFrameInContext(GraphicsContext&, FloatRect) final;
    PlatformLayer* platformLayer() final;
#if ENABLE(VIDEO_PRESENTATION_MODE)
    RetainPtr<PlatformLayer> createVideoFullscreenLayer() final;
    void setVideoFullscreenLayer(PlatformLayer*, Function<void()>&& completionHandler) final;
    void updateVideoFullscreenInlineImage() final;
    void setVideoFullscreenFrame(FloatRect) final;
    void setVideoFullscreenGravity(MediaPlayer::VideoGravity) final;
    void setVideoFullscreenMode(MediaPlayer::VideoFullscreenMode) final;
    void videoFullscreenStandbyChanged() final;
#endif
    void applyAudioTimePitchAlgorithm();

#if PLATFORM(IOS_FAMILY)
    NSArray *timedMetadata() const final;
    void sceneIdentifierDidChange() final;
#endif

    bool supportsAcceleratedRendering() const final { return true; }
    MediaTime mediaTimeForTimeValue(const MediaTime&) const final;
    // FIXME: Take a const MediaTime& again when @implementation can borrow a C++ value type (no radar: not yet filed).
    MediaTime mediaTimeForTimeValueByValue(MediaTime) const;

    void createAVPlayer() final;
    void createAVPlayerItem() final;
    // FIXME: Goes when Swift can form the Function that ensureOnMainThread takes, and createVideoLayer moves with it (no radar: not yet filed).
    void createVideoLayerOnMainThread();
    void createAVPlayerLayer();
    // FIXME: Remove lastPixelBuffer when Swift can read a RetainPtr member without retaining it (no radar: not yet filed).
    static CVPixelBufferRef lastPixelBuffer(const MediaPlayerPrivateAVFoundationObjC&) CF_RETURNS_NOT_RETAINED;
    // FIXME: Move notifyNewVideoFrameMetadata to Swift when Swift can move a C++ std::optional member's value into a call without a RefPtr retain and release per frame (no radar: not yet filed).
    void notifyNewVideoFrameMetadata();
    // FIXME: Take a const URL& again when @implementation can borrow a C++ value type (no radar: not yet filed).
    void createAVAssetForURL(URL) final;
    // FIXME: Move to Swift's createAVAssetForURL when Swift can call the base's protected setNetworkState (no radar: not yet filed).
    void createAVAssetForURL(const URL&, NSMutableDictionary *);
#if PLATFORM(IOS_FAMILY)
    // FIXME: Move to Swift's createAVAssetForURL when Swift can hand a closure to MediaPlayer::getRawCookies (no radar: not yet filed).
    void createAVAssetForURLWithCookies(const URL&, NSMutableDictionary *);
#endif
    // FIXME: Move disconnectObserver to Swift when WebCoreAVFMovieObserver is declared in a header Swift imports.
    void disconnectObserver();
    // FIXME: Move createAVPlayerItemFromAsset to Swift when WebCore's media player members can be main-actor isolated, for AVPlayerItem's initializer.
    void createAVPlayerItemFromAsset();
#if ENABLE(WIRELESS_PLAYBACK_TARGET) && !PLATFORM(IOS_FAMILY)
    // FIXME: Move restorePlaybackTarget to Swift when Swift can call this class's final virtual setShouldPlayToPlaybackTarget on its immutable self (no radar: not yet filed).
    void restorePlaybackTarget();
#endif
    // FIXME: Move resumeVideoFrameMetadataGathering to Swift when Swift can call this class's final virtual startVideoFrameMetadataGathering on its immutable self (no radar: not yet filed).
    void resumeVideoFrameMetadataGathering();
#if PLATFORM(MAC)
    // FIXME: Move setAVPlayerScreenReserved to Swift when AVPlayerAdditions.mm is a header Swift imports.
    void setAVPlayerScreenReserved(bool);
#endif
#if ENABLE(LEGACY_ENCRYPTED_MEDIA) || ENABLE(ENCRYPTED_MEDIA)
    // FIXME: Move rememberKeyRequest to Swift when Swift can call the key request map's set, and fulfillRequestFromCachedKey when Swift can pass the cached key's span to toNSData without an unsafe read of the buffer's bytes (no radar: not yet filed).
    void rememberKeyRequest(const String& keyURI, AVAssetResourceLoadingRequest *);
#if ENABLE(LEGACY_ENCRYPTED_MEDIA)
    bool fulfillRequestFromCachedKey(const String& keyID, AVAssetResourceLoadingRequest *);
#endif
#endif
#if ENABLE(ENCRYPTED_MEDIA) && HAVE(AVCONTENTKEYSESSION)
    // FIXME: Move noteKeyIDForKeyURI to Swift when Swift can assign a RefPtr<SharedBuffer> member on its immutable self (no radar: not yet filed).
    void noteKeyIDForKeyURI(const String& keyURI);
#endif
    // FIXME: Move captionManualSelectionMode to Swift when MTEnableCaption2015Behavior has a soft-link accessor.
    static bool captionManualSelectionMode();
#if PLATFORM(IOS_FAMILY)
    // FIXME: Move setIOSFamilyAssetOptions to Swift when an iOS build checks this file's Swift.
    void setIOSFamilyAssetOptions(MediaPlayer*, NSMutableDictionary *);
#endif
    // FIXME: (rdar://193738426) Move setAllowedMediaTypes to Swift when MediaPlayer's const-reference accessors import as safe reads.
    static void setAllowedMediaTypes(MediaPlayer*, NSMutableDictionary *);
    // FIXME: Move attachResourceLoaderSession and createAVURLAsset to Swift when WebKit exposes WebCoreNSURLSession's initializer and PAL's soft-linked AVURLAsset to Swift.
    void attachResourceLoaderSession();
    void createAVURLAsset(NSURL *, NSMutableDictionary *);
    MediaPlayerPrivateAVFoundation::ItemStatus playerItemStatus() const final;
    MediaPlayerPrivateAVFoundation::AssetStatus assetStatus() const final;
    long assetErrorCode() const final;

    double seekableTimeRangesLastModifiedTime() const final;
    double liveUpdateInterval() const final;

    void checkPlayability();
    void setRateDouble(double) final;
    double rate() const final;
    double effectiveRate() const final;
    void setPreservesPitch(bool) final;
    void setPitchCorrectionAlgorithm(MediaPlayer::PitchCorrectionAlgorithm) final;
    // FIXME: Take a const SeekTarget& again when @implementation can borrow a C++ value type (no radar: not yet filed).
    void seekToTargetInternal(SeekTarget) final;
    unsigned long long totalBytes() const final;
    const PlatformTimeRanges& platformBufferedTimeRanges() const final;
    MediaTime platformMinTimeSeekable() const final;
    MediaTime platformMaxTimeSeekable() const final;
    MediaTime platformDuration() const final;
    MediaTime platformMaxTimeLoaded() const final;
    void beginLoadingMetadata() final;
    void sizeChanged() final;
    void resolvedURLChanged() final;

    bool isHLS() const final { return m_cachedAssetIsHLS == MediaPlayerAVFoundationCachedAnswer::Yes; }

    bool hasAvailableVideoFrame() const final;

    void createContextVideoRenderer() final;
    void destroyContextVideoRenderer() final;

    void createVideoLayer() final;
    void destroyVideoLayer() final;

    bool hasContextRenderer() const final;
    bool hasVideoInlineLayer() const final;


    enum class ShouldAnimate : bool { No, Yes };
    void updateVideoLayerGravity() final { updateVideoLayerGravity(ShouldAnimate::No); }
    void updateVideoLayerGravity(ShouldAnimate shouldAnimate) { updateVideoLayerGravity(shouldAnimate == ShouldAnimate::Yes); }
    // Implemented in Swift.
    void updateVideoLayerGravity(bool animated);

    // Implemented in Swift.
    void updateIsAudible() final;

    bool didPassCORSAccessCheck() const final;
    std::optional<bool> isCrossOrigin(const SecurityOrigin&) const final;

    MediaTime getStartDate() const final;

    void setTextTrackRepresentation(TextTrackRepresentation*) final;
    void syncTextTrackBounds() final;

    void setAVPlayerItem(AVPlayerItem *);

#if ENABLE(WEB_AUDIO) && USE(MEDIATOOLBOX)
    AudioSourceProvider* audioSourceProvider() final;
#endif

    using UpdateCompletion = CompletionHandler<void()>;
    void updateLastImage(NOESCAPE UpdateCompletion&&);

    void createVideoOutput();
    // FIXME: Remove once newer Swift compilers can import Observer<void()> again.
    void addCurrentImageChangedObserversFromSwift(QueuedVideoOutput&);
    void destroyVideoOutput();
    bool updateLastPixelBuffer();
    // FIXME: Rotate in Swift when ImageRotationSessionVT is declared in a header Swift imports.
    void rotateLastPixelBuffer();
    bool videoOutputHasAvailableFrame();
    void paintWithVideoOutput(GraphicsContext&, const FloatRect&);
    RefPtr<VideoFrame> videoFrameForCurrentTime() final;
    RefPtr<NativeImage> nativeImageForCurrentTime() final;
    ColorSpace colorSpace() final;

    enum class UpdateResult { Succeeded, Failed, TimedOut, ObjectDestroyed };
    UpdateResult waitForVideoOutputMediaDataWillChange();

#if ENABLE(LEGACY_ENCRYPTED_MEDIA)
    void keyAdded() final;
    RefPtr<LegacyCDMSession> createSession(const String& keySystem, LegacyCDMSessionClient&) final;
#endif

    String languageOfPrimaryAudioTrack() const final;

    // Implemented in Swift.
    void processMediaSelectionOptions();
    // FIXME: This goes when Swift can downcast a text track, hand a ModeChangedCallback to a track's create, and edit the base's protected m_textTracks (no radar: not yet filed).
    AVMediaSelectionOption* textTrackOptionFromSwift(InbandTextTrackPrivateAVF&) const;
    // FIXME: This goes when Swift can assign a ThreadSafeWeakPtr (m_currentTextTrack) (no radar: not yet filed).
    void storeCurrentTextTrackFromSwift(InbandTextTrackPrivateAVF*);
    // FIXME: (rdar://130765784) This goes when Swift can compare a C++ reference type's pointer with ===, which this does for the ThreadSafeWeakPtr's get().
    bool isCurrentTextTrackFromSwift(const InbandTextTrackPrivateAVF*) const;
    // FIXME: Move to Swift when Swift can call the base's protected textTrackAt (no radar: not yet filed).
    bool textTrackHasOptionFromSwift(size_t, AVMediaSelectionOption *) const;
    // FIXME: Move this call to Swift when Swift can call AVPlayer.closedCaptionDisplayEnabled, which is deprecated, without lowering the deprecation error (no radar: not yet filed).
    void setClosedCaptionDisplayEnabledFromSwift(bool) const;
    // FIXME: Move playableLegibleOptionsFromSwift to Swift when WebKit exposes AVMediaSelectionGroup's class to Swift through PAL's soft link.
    NSArray *playableLegibleOptionsFromSwift(AVMediaSelectionGroup *) const;
    // FIXME: These two go when Swift can hand a ModeChangedCallback to a track's create and edit the base's protected m_textTracks (no radar: not yet filed).
    void appendTextTrackFromSwift(AVMediaSelectionGroup *, AVMediaSelectionOption *);
    void removeTextTrackFromSwift(size_t);
    // FIXME: This goes when Swift sees the base's protected processNewAndRemovedTextTracks as protected, not private (no radar: not yet filed).
    void reportTextTracksFromSwift();
    bool hasLoadedMediaSelectionGroups();

#if ENABLE(DATACUE_VALUE)
    void processMetadataTrack();
    // FIXME: Move addMetadataCue to Swift when SerializedPlatformDataCueValue's RetainPtr no longer crosses ARC there.
    void addMetadataCue(InbandMetadataTextTrackPrivateAVF&, AVMetadataItem*, const MediaTime& start, const MediaTime& end);
#endif

    void setCurrentTextTrack(InbandTextTrackPrivateAVF*) final;
    ThreadSafeWeakPtr<InbandTextTrackPrivateAVF> currentTextTrack() const final { return m_currentTextTrack; }

#if ENABLE(WIRELESS_PLAYBACK_TARGET)
    bool hasVideo() const final;
    bool hasAudio() const final;
    bool isCurrentPlaybackTargetWireless() const final;
    String wirelessPlaybackTargetName() const final;
    MediaPlayerWirelessPlaybackTargetType wirelessPlaybackTargetType() const final { return static_cast<MediaPlayerWirelessPlaybackTargetType>(wirelessPlaybackTargetTypeValue()); }
    // Implemented in Swift: a MediaPlayerWirelessPlaybackTargetType.
    uint8_t wirelessPlaybackTargetTypeValue() const;
    bool wirelessVideoPlaybackDisabled() const final;
    // Implemented in Swift.
    void setWirelessVideoPlaybackDisabled(bool) final;
    OptionSet<MediaPlaybackTargetType> supportedPlaybackTargetTypes() const final;
    static OptionSet<MediaPlaybackTargetType> playbackTargetTypes();
    void updateDisableExternalPlayback();
    // FIXME: Goes when Swift can form the Function that ensureOnMainThread takes (no radar: not yet filed).
    void queuePlaybackTargetIsWirelessDidChange();
#if PLATFORM(IOS_FAMILY)
    // FIXME: Move externalDeviceDisplayName to Swift when an iOS build checks this file's Swift.
    String externalDeviceDisplayName() const;
#endif
#endif

#if ENABLE(WIRELESS_PLAYBACK_TARGET)
    void setWirelessPlaybackTarget(MoveOnlyArgument<Ref<MediaPlaybackTarget>>) final;
    void setShouldPlayToPlaybackTarget(bool) final;
#endif

    double maxFastForwardRate() const final;
    double minFastReverseRate() const final;

    Vector<String> preferredAudioCharacteristics() const;

    // Implemented in Swift.
    void setShouldDisableSleep(bool) final;
    void updateRotationSession();

    std::optional<VideoPlaybackQualityMetrics> videoPlaybackQualityMetrics() final;
    Ref<VideoPlaybackQualityMetricsPromise> asyncVideoPlaybackQualityMetrics() final;

#if !RELEASE_LOG_DISABLED
    ASCIILiteral logClassName() const final { return "MediaPlayerPrivateAVFoundationObjC"_s; }
#endif

    AVPlayer *objCAVFoundationAVPlayer() const final { return m_avPlayer.get(); }

    bool performTaskAtTime(MoveOnlyArgument<Function<void(const MediaTime&)>>, MediaTime) final;

    void setPreferredDynamicRangeMode(DynamicRangeMode) final;
    void setPlatformDynamicRangeLimit(PlatformDynamicRangeLimit) final;

    void audioOutputDeviceChanged() final;

    void currentTimeDidChange(const MediaTime&) const;
    bool setCurrentTimeDidChangeCallback(MediaPlayer::CurrentTimeDidChangeCallback&&) final;

    bool currentTimeIsBuffered() const;

    bool supportsPlayAtHostTime() const final { return true; }
    bool supportsPauseAtHostTime() const final { return true; }
    bool playAtHostTime(MonotonicTime) final;
    bool pauseAtHostTime(MonotonicTime) final;
    bool haveBeenAskedToPaint() const { return m_haveBeenAskedToPaint; }

    void startVideoFrameMetadataGathering() final;
    void stopVideoFrameMetadataGathering() final;
    std::optional<VideoFrameMetadata> videoFrameMetadata() final { return std::exchange(m_videoFrameMetadata, { }); }
    void setResourceOwner(ProcessIdentity resourceOwner) final { m_resourceOwner = WTF::move(resourceOwner); }

    void checkNewVideoFrameMetadata();

    // Implemented in Swift.
    void setShouldDisableHDR(bool) final;
    // Implemented in Swift: the settings createAVPlayer() gives a new AVPlayer and its layer.
    void configureAVPlayer(bool shouldDisableHDR, bool shouldDisableSleep);

    bool trackIsPlayable(AVAssetTrack*) const;
    // Implemented in Swift.
    // FIXME: Goes when trackIsPlayable moves to Swift.
    bool trackFormatIsPlayable(CMFormatDescriptionRef) const;
    // FIXME: (rdar://193738426) Move this to Swift when MediaPlayer's const-reference accessors import as safe reads.
    static bool codecIsAllowed(MediaPlayer&, uint32_t mediaType, uint32_t codec);
    // FIXME: Move canDecodeContentType to Swift when Swift can name AVAssetMIMETypeCache (no radar: not yet filed).
    static MediaPlayer::SupportsType canDecodeContentType(const ContentType&);
    // Implemented in Swift: the status of the asset's metadata keys, or Loaded once they have all loaded.
    MediaPlayerPrivateAVFoundation::AssetStatus assetKeysStatus() const;
    // Implemented in Swift: hands the asset, AVPlayer, AVPlayerItem and video layer to the Swift core once made.
    void attachAVObjectsToCore();
    // Implemented in Swift.
    void tracksDidChange();
    // Implemented in Swift: assetStatus() until the asset's caches below are all known, filling them; Loaded once they are.
    MediaPlayerPrivateAVFoundation::AssetStatus fillAssetStatusCaches() const;
    // FIXME: Take an NSArray * again when Swift can import an NSArray * parameter without a Swift array, which boxes each element (no radar: not yet filed).
    void setCurrentMetaData(id);

    void setVideoTarget(const PlatformVideoTarget&) final;

#if HAVE(SPATIAL_TRACKING_LABEL)
    String defaultSpatialTrackingLabel() const;
    void setDefaultSpatialTrackingLabel(const String&) final;

    String spatialTrackingLabel() const;
    void setSpatialTrackingLabel(const String&) final;

    void updateSpatialTrackingLabel();
#endif

    void isInFullscreenOrPictureInPictureChanged(bool) final;

#if ENABLE(LINEAR_MEDIA_PLAYER)
    bool supportsLinearMediaPlayer() const final { return true; }
#endif


    void forEachResourceLoader(NOESCAPE const Function<void(WebCoreAVFResourceLoader&)>&) const;
    void addResourceLoader(AVAssetResourceLoadingRequest *, Ref<WebCoreAVFResourceLoader>&&);
    RefPtr<WebCoreAVFResourceLoader> getResourceLoader(AVAssetResourceLoadingRequest *) const;
    RefPtr<WebCoreAVFResourceLoader> takeResourceLoader(AVAssetResourceLoadingRequest *);

    void updateLayerAttachment();
    NODELETE bool shouldAttachLayerToPlayer();
    bool hasVideoFullscreenLayer() const;

#if PLATFORM(MAC)
    void screenReservedChanged(bool) final;
#endif

    RetainPtr<AVURLAsset> m_avAsset;
    RetainPtr<AVPlayer> m_avPlayer;
    RetainPtr<AVPlayerItem> m_avPlayerItem;
    RetainPtr<AVPlayerLayer> m_videoLayer WTF_GUARDED_BY_CAPABILITY(mainThread);
    const UniqueRef<VideoLayerManagerObjC> m_videoLayerManager;
    MediaPlayer::VideoGravity m_videoFullscreenGravity { MediaPlayer::VideoGravity::ResizeAspect };
    const RetainPtr<WebCoreAVFMovieObserver> m_objcObserver;
    struct Core;
    std::unique_ptr<Core> m_core;
    // m_core's key in MediaPlayerAVFoundationCore.swift's table of cores, for MediaPlayerPrivateAVFoundation.swift.
    uint64_t m_coreKey { 0 };
    RetainPtr<id> m_timeObserver;
    mutable String m_languageOfPrimaryAudioTrack;
    bool m_videoFrameHasDrawn { false };
    bool m_haveCheckedPlayability { false };
    bool m_createAssetPending { false };

#if ENABLE(LINEAR_MEDIA_PLAYER)
    RetainPtr<FigVideoTargetRef> m_videoTarget;
#endif

#if ENABLE(WEB_AUDIO) && USE(MEDIATOOLBOX)
    RefPtr<AudioSourceProviderAVFObjC> m_provider;
#endif

    RefPtr<QueuedVideoOutput> m_videoOutput;
    RetainPtr<CVPixelBufferRef> m_lastPixelBuffer;
    RefPtr<NativeImage> m_lastImage;
    std::unique_ptr<ImageRotationSessionVT> m_imageRotationSession;
    const std::unique_ptr<PixelBufferConformerCV> m_pixelBufferConformer;

    friend class WebCoreAVFResourceLoader;
    mutable Lock m_resourceLoaderMapLock;
    HashMap<RetainPtr<AVAssetResourceLoadingRequest>, Ref<WebCoreAVFResourceLoader>> m_resourceLoaderMap WTF_GUARDED_BY_LOCK(m_resourceLoaderMapLock);
    using KeyURIToRequestMap = MemoryCompactRobinHoodHashMap<String, RetainPtr<AVAssetResourceLoadingRequest>>;
    KeyURIToRequestMap m_keyURIToRequestMap;

    RetainPtr<AVPlayerItemLegibleOutput> m_legibleOutput;

    Vector<Ref<AudioTrackPrivateAVFObjC>> m_audioTracks;
    Vector<Ref<VideoTrackPrivateAVFObjC>> m_videoTracks;
    const RefPtr<MediaSelectionGroupAVFObjC> m_audibleGroup;
    const RefPtr<MediaSelectionGroupAVFObjC> m_visualGroup;

    ThreadSafeWeakPtr<InbandTextTrackPrivateAVF> m_currentTextTrack;

#if ENABLE(DATACUE_VALUE)
    const RefPtr<InbandMetadataTextTrackPrivateAVF> m_metadataTrack;
#endif

    MemoryCompactRobinHoodHashMap<String, Ref<InbandChapterTrackPrivateAVFObjC>> m_chapterTracks;

#if ENABLE(WIRELESS_PLAYBACK_TARGET)
    RefPtr<MediaPlaybackTarget> m_playbackTarget;
#if PLATFORM(MAC)
    RetainPtr<AVOutputContext> m_outputContext;
#endif
#endif

#if ENABLE(LEGACY_ENCRYPTED_MEDIA)
    WeakPtr<CDMSessionAVFoundationObjC> m_session;
    bool m_shouldContinueAfterKeyNeeded { false };
#endif

#if ENABLE(ENCRYPTED_MEDIA)
    bool m_waitingForKey { false };
#endif

#if ENABLE(ENCRYPTED_MEDIA) && HAVE(AVCONTENTKEYSESSION)
    RefPtr<CDMInstanceFairPlayStreamingAVFObjC> m_cdmInstance;
#endif

    RetainPtr<AVPlayerItemMetadataCollector> m_metadataCollector;
    RetainPtr<AVPlayerItemMetadataOutput> m_metadataOutput;

    RetainPtr<NSArray> m_cachedTracks;
    RetainPtr<NSArray> m_currentMetaData;
    mutable MediaPlayer::CurrentTimeDidChangeCallback m_currentTimeDidChangeCallback;
    // MediaPlayerAVFoundationCore's cached item time, converted when it changes.
    mutable MediaTime m_cachedCurrentTime { -1, 1, 0 };
    RefPtr<SharedBuffer> m_keyID;
    double m_volume { 1 };
    mutable long long m_cachedTotalBytes { 0 };
    int m_runLoopNestingLevel { 0 };
    MediaPlayer::BufferingPolicy m_bufferingPolicy { MediaPlayer::BufferingPolicy::Default };
    bool m_cachedIsReadyForDisplay { false };
    bool m_haveBeenAskedToCreateLayer { false };
    mutable bool m_cachedAssetIsLoaded { false };
    mutable MediaPlayerAVFoundationCachedAnswer m_cachedAssetIsPlayable { MediaPlayerAVFoundationCachedAnswer::Unknown };
    mutable MediaPlayerAVFoundationCachedAnswer m_cachedTracksArePlayable { MediaPlayerAVFoundationCachedAnswer::Unknown };
    mutable MediaPlayerAVFoundationCachedAnswer m_cachedAssetIsHLS { MediaPlayerAVFoundationCachedAnswer::Unknown };
    bool m_volumeLocked { false };
    bool m_muted { false };
    bool m_preservesPitch { true };
    bool m_isInFullscreenOrPictureInPicture { false };
#if ENABLE(WIRELESS_PLAYBACK_TARGET)
    mutable bool m_allowsWirelessVideoPlayback { true };
    bool m_shouldPlayToPlaybackTarget { false };
#endif
    bool m_waitForVideoOutputMediaDataWillChangeTimedOut { false };
    bool m_haveBeenAskedToPaint { false };
    uint64_t m_sampleCount { 0 };
    RetainPtr<id> m_videoFrameMetadataGatheringObserver;
    bool m_isGatheringVideoFrameMetadata { false };
    bool m_isAudible { false };
    bool m_suppressesAudioRendering { false };
    bool m_isVideoPlayer { false };
    std::optional<VideoFrameMetadata> m_videoFrameMetadata;
    RefPtr<Observer<void()>> m_currentImageChangedObserver;
    RefPtr<Observer<void()>> m_waitForVideoOutputMediaDataWillChangeObserver;
    ProcessIdentity m_resourceOwner;
    PlatformTimeRanges m_buffered;
    TrackID m_currentTextTrackID { 0 };
    const Ref<PlatformMediaResourceLoader> m_mediaResourceLoader;
    const Ref<GuaranteedSerialFunctionDispatcher> m_targetDispatcher;
#if HAVE(SPATIAL_TRACKING_LABEL)
    String m_defaultSpatialTrackingLabel;
    String m_spatialTrackingLabel;
#endif
#if !RELEASE_LOG_DISABLED
    uint64_t m_childIdentifierSeed { 0 };
#endif
};

inline CVPixelBufferRef MediaPlayerPrivateAVFoundationObjC::lastPixelBuffer(const MediaPlayerPrivateAVFoundationObjC& player)
{
    return player.m_lastPixelBuffer.get();
}

// FIXME: Read the track's natural size and transform in Swift when it can read a deprecated AVAssetTrack property without lowering the deprecation error (no radar: not yet filed).
FloatSize transformedNaturalSize(AVAssetTrack *);

}

SPECIALIZE_TYPE_TRAITS_BEGIN(WebCore::MediaPlayerPrivateAVFoundationObjC)
static bool isType(const WebCore::MediaPlayerPrivateInterface& player) { return player.mediaPlayerType() == WebCore::MediaPlayerType::AVFObjC; }
SPECIALIZE_TYPE_TRAITS_END()

#endif
