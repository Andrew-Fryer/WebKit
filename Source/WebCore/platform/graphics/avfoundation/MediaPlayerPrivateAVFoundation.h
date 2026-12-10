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

#include <WebCore/FloatSize.h>
#include <WebCore/MediaPlayerAVFoundationHost.h>
#include <WebCore/MediaPlayerPrivate.h>
#include <WebCore/Timer.h>
#include <wtf/Deque.h>
#include <wtf/Function.h>
#include <wtf/Lock.h>
#include <wtf/LoggerHelper.h>
#include <wtf/NativePromise.h>
#include <wtf/RefCounted.h>
#include <wtf/SwiftBridging.h>
#include <wtf/ThreadSafeWeakPtr.h>

namespace WebCore {

class InbandMetadataTextTrackPrivateAVF;
class InbandTextTrackPrivateAVF;

// FIXME: Goes when Swift can spell a class template specialization (no radar: not yet filed).
using StringHashSet = HashSet<String>;
// FIXME: (rdar://170854276) Goes when Swift can spell a class template specialization.
using SecurityOriginDataHashSet = HashSet<SecurityOriginData>;

// FIXME: Goes when Swift can call MediaTime's operator< (no radar: not yet filed).
inline bool mediaTimeIsLessThan(MediaTime a, MediaTime b)
{
    return a < b;
}

// Use eager initialization for the WeakPtrFactory since we construct WeakPtrs on another thread.
// MediaPlayerPrivateAVFoundation.swift implements the members this doesn't define.
class SWIFT_PRIVATE_FILEID("WebCore/MediaPlayerPrivateAVFoundation.swift") MediaPlayerPrivateAVFoundation
    : public ThreadSafeRefCountedAndCanMakeThreadSafeWeakPtr<MediaPlayerPrivateAVFoundation, WTF::DestructionThread::Main>
    , public MediaPlayerPrivateInterface
#if !RELEASE_LOG_DISABLED
    , protected LoggerHelper
#endif
{
public:
    virtual ~MediaPlayerPrivateAVFoundation();

    constexpr MediaPlayerType mediaPlayerType() const final { return MediaPlayerType::AVFObjC; }

    SWIFT_UNSAFE void ref() const final { ThreadSafeRefCountedAndCanMakeThreadSafeWeakPtr::ref(); }
    SWIFT_UNSAFE void deref() const final { ThreadSafeRefCountedAndCanMakeThreadSafeWeakPtr::deref(); }

    virtual void metadataLoaded();
    virtual void playabilityKnown();
    virtual void rateChanged();
    virtual void seekableTimeRangesChanged();
    // FIXME: Take a const MediaTime& again when @implementation can borrow a C++ value type (no radar: not yet filed).
    virtual void timeChanged(MediaTime);
    virtual void seekCompleted(bool);
    virtual void didEnd(double);
    virtual void contentsNeedsDisplay() { }
    virtual void configureInbandTracks();
    virtual void setCurrentTextTrack(InbandTextTrackPrivateAVF*) { }
    virtual ThreadSafeWeakPtr<InbandTextTrackPrivateAVF> currentTextTrack() const = 0;

    void queueTaskOnEventLoop(Function<void()>&&);
    
#if ENABLE(LEGACY_ENCRYPTED_MEDIA)
    struct KeyURIKeyIDAndCertificate {
        bool succeeded { false };
        String keyURI;
        String keyID;
        RefPtr<Uint8Array> certificate;
    };
    static KeyURIKeyIDAndCertificate extractKeyURIKeyIDAndCertificateFromInitData(Uint8Array* initData);
#endif

#if !RELEASE_LOG_DISABLED
    const Logger& logger() const final { return m_logger.get(); }
    ASCIILiteral logClassName() const override { return "MediaPlayerPrivateAVFoundation"_s; }
    uint64_t logIdentifier() const final { return m_logIdentifier; }
    WTFLogChannel& logChannel() const final;
#endif

    enum class MediaRenderingMode : uint8_t {
        MediaRenderingNone,
        MediaRenderingToContext,
        MediaRenderingToLayer
    };

    // FIXME: Move MediaPlayerNotification back to protected when Swift can serialize an enum declared there (no radar: not yet filed).
    enum class MediaPlayerNotification : uint8_t {
        NetworkStateChanged,
        ReadyStateChanged,
        SizeChanged,
        CharacteristicChanged,
        FirstVideoFrameAvailable,
        RateChanged,
        BufferedTimeRangesChanged,
        SeekableTimeRangesChanged,
        TimeChanged,
    };

    enum ItemStatus : uint8_t {
        MediaPlayerAVPlayerItemStatusDoesNotExist,
        MediaPlayerAVPlayerItemStatusUnknown,
        MediaPlayerAVPlayerItemStatusFailed,
        MediaPlayerAVPlayerItemStatusReadyToPlay,
        MediaPlayerAVPlayerItemStatusPlaybackBufferEmpty,
        MediaPlayerAVPlayerItemStatusPlaybackBufferFull,
        MediaPlayerAVPlayerItemStatusPlaybackLikelyToKeepUp,
    };

    enum AssetStatus : uint8_t {
        MediaPlayerAVAssetStatusDoesNotExist,
        MediaPlayerAVAssetStatusUnknown,
        MediaPlayerAVAssetStatusLoading,
        MediaPlayerAVAssetStatusFailed,
        MediaPlayerAVAssetStatusCancelled,
        MediaPlayerAVAssetStatusNetworkError,
        MediaPlayerAVAssetStatusLoaded,
        MediaPlayerAVAssetStatusPlayable,
    };

    bool metaDataAvailable() const { return m_readyState >= MediaPlayer::ReadyState::HaveMetadata; }
    bool loadingMetadata() const { return m_loadingMetadata; }
    void updateStates();
    bool shouldMaintainAspectRatio() const { return m_shouldMaintainAspectRatio; }

    // For the Swift parts of the player, which log through the player's logger.
    // FIXME: Goes when Swift can call the logger's variadic members (no radar: not yet filed).
    bool willLogFromSwift(MediaPlayerAVFoundationLogLevel, bool tellsObserversOnce) const;
    void logFromSwift(MediaPlayerAVFoundationLogLevel, WTF::SpanUInt8 message NOESCAPE) const;

protected:
    explicit MediaPlayerPrivateAVFoundation(MediaPlayer&);

    // MediaPlayerPrivatePrivateInterface overrides.
    void load(const String& url) override;
    void load(const URL&, const LoadOptions&) override;
#if ENABLE(MEDIA_SOURCE)
    void load(const URL&, const LoadOptions&, MediaSourcePrivateClient&) override;
#endif
#if ENABLE(MEDIA_STREAM)
    void load(MediaStreamPrivate&) override { setNetworkState(MediaPlayer::NetworkState::FormatError); }
#endif
    void cancelLoad() override = 0;

    void prepareToPlay() override;

    void play() override;
    void pause() override;

    FloatSize naturalSize() const override;
    bool hasVideo() const override { return m_cachedHasVideo; }
    bool hasAudio() const override { return m_cachedHasAudio; }
    bool pageIsVisible() const { return m_pageIsVisible; }
    void setPageIsVisible(bool) final;
    ViewportVisibility viewportVisibility() const { return m_viewportVisibility; }
    void setViewportVisibility(ViewportVisibility) final;
    // FIXME: This goes when Swift stops taking a reference to the player around any C++ call it makes before it finishes with the player, so its cache test can move into the Swift fill, fillDuration (no radar: not yet filed).
    MediaTime duration() const override { return m_cachedDuration.isValid() ? m_cachedDuration : fillDuration(); }
    MediaTime fillDuration() const;
    MediaTime currentTime() const override = 0;
    Ref<MediaTimePromise> seekToTarget(const SeekTarget&) final;
    NODELETE bool seeking() const;
    bool paused() const override;
    void setVolume(float) override = 0;
    bool hasClosedCaptions() const override { return m_cachedHasCaptions; }
    MediaPlayer::NetworkState networkState() const override { return m_networkState; }
    MediaPlayer::ReadyState readyState() const override { return m_readyState; }
    MediaTime maxTimeSeekable() const override;
    MediaTime minTimeSeekable() const override;
    const PlatformTimeRanges& buffered() const override;
    bool didLoadingProgress() const override;
    void paint(GraphicsContext&, FloatRect) override = 0;
    ColorSpace colorSpace() override = 0;
    void paintCurrentFrameInContext(GraphicsContext&, FloatRect) override = 0;
    void setPreload(MediaPlayer::Preload) override;
    PlatformLayer* platformLayer() override { return 0; }
    bool supportsAcceleratedRendering() const override = 0;
    void acceleratedRenderingStateChanged() override;
    void setShouldMaintainAspectRatio(bool) override;
    bool canSaveMediaData() const override;

    MediaPlayerMovieLoadType movieLoadType() const override;
    void prepareForRendering() override;

    bool supportsPictureInPicture() const override { return true; }
    bool supportsFullscreen() const override;
    bool supportsScanning() const override { return true; }
    unsigned long long fileSize() const override { return totalBytes(); }

protected:
    // Required interfaces for concrete derived classes.
    // FIXME: Take a const URL& again when @implementation can borrow a C++ value type (no radar: not yet filed).
    virtual void createAVAssetForURL(URL) = 0;
    virtual void createAVPlayer() = 0;
    virtual void createAVPlayerItem() = 0;

    virtual ItemStatus playerItemStatus() const = 0;

    virtual AssetStatus assetStatus() const = 0;
    virtual long assetErrorCode() const = 0;

    virtual void platformPageIsVisibleChanged(bool) = 0;
    virtual void platformViewportVisibilityChanged(ViewportVisibility) = 0;
    virtual void platformPlay() = 0;
    virtual void platformPause() = 0;
    virtual bool platformPaused() const { return !rate(); }
    // FIXME: Take a const SeekTarget& again when @implementation can borrow a C++ value type (no radar: not yet filed).
    virtual void seekToTargetInternal(SeekTarget) = 0;
    unsigned long long totalBytes() const override = 0;
    virtual const PlatformTimeRanges& platformBufferedTimeRanges() const = 0;
    virtual MediaTime platformMaxTimeSeekable() const = 0;
    virtual MediaTime platformMinTimeSeekable() const = 0;
    virtual MediaTime platformMaxTimeLoaded() const = 0;
    virtual MediaTime platformDuration() const = 0;

    virtual void beginLoadingMetadata() = 0;
    virtual void sizeChanged() = 0;

    virtual void createContextVideoRenderer() = 0;
    virtual void destroyContextVideoRenderer() = 0;

    virtual void createVideoLayer() = 0;
    virtual void destroyVideoLayer() = 0;

    bool hasAvailableVideoFrame() const override = 0;

    virtual bool hasContextRenderer() const = 0;
    virtual bool hasVideoInlineLayer() const = 0;

    virtual void updateVideoLayerGravity() = 0;
    virtual void resolvedURLChanged() = 0;

    virtual void updateIsAudible() = 0;
    void tracksChanged() override = 0;
    void syncTextTrackBounds() override = 0;

    virtual bool isHLS() const { return false; }

    void setHasVideo(bool);
    void setHasAudio(bool);
    void setHasClosedCaptions(bool);
    void characteristicsChanged();
    void setDelayCharacteristicsChangedNotification(bool);
    void setIgnoreLoadStateChanges(bool delay) { m_ignoreLoadStateChanges = delay; }
    void setNaturalSize(FloatSize);
    bool isLiveStream() const { return duration().isPositiveInfinite(); }
    void setNetworkState(MediaPlayerNetworkState);
    void setReadyState(MediaPlayerReadyState);

    MediaRenderingMode currentRenderingMode() const;
    MediaRenderingMode preferredRenderingMode() const;
    // FIXME: Read the two modes in setUpVideoRendering when Swift no longer retains the player around each C++ call (no radar: not yet filed).
    ALWAYS_INLINE void setUpVideoRenderingWhenReady() { setUpVideoRenderingWhenReady(currentRenderingMode(), preferredRenderingMode()); }
    void setUpVideoRenderingWhenReady(MediaRenderingMode currentMode, MediaRenderingMode preferredMode);

    MediaTime maxTimeLoaded() const;
    NODELETE bool isReadyForVideoSetup() const;
    void setUpVideoRendering();
    void tearDownVideoRendering();
    virtual bool haveBeenAskedToPaint() const { return false; }

    NODELETE void invalidateCachedDuration();

    const String& assetURL() const LIFETIME_BOUND { return m_assetURL.string(); }

    RefPtr<MediaPlayer> player() const { return m_player.get(); }

    String engineDescription() const override { return "AVFoundation"_s; }
    long platformErrorCode() const override { return assetErrorCode(); }

    void trackModeChanged();
    virtual void synchronizeTextTrackState() { }
    // FIXME: Call this from Swift when a derived class's extension can reach the base class's protected members (no radar: not yet filed).
    void processNewAndRemovedTextTracks();
    void clearTextTracks();
    Vector<RefPtr<InbandTextTrackPrivateAVF>> m_textTracks;
    // FIXME: Read m_textTracks in Swift when a Vector of RefPtr imports as safe (no radar: not yet filed).
    size_t textTrackCount() const { return m_textTracks.size(); }
    // FIXME: These two go when a Vector of RefPtr imports as safe, as textTrackCount does (no radar: not yet filed).
    RefPtr<InbandTextTrackPrivateAVF> textTrackAt(size_t) const;
    void clearTextTrackList();

    void setResolvedURL(URL&&);
    const URL& resolvedURL() const LIFETIME_BOUND { return m_resolvedURL; }

    void setNeedsRenderingModeChanged();
    void renderingModeChanged();

    // What MediaPlayerPrivateAVFoundation.swift reaches of the media player, the seek promise, the text track and the
    // logger.
    void notifyMediaPlayer(MediaPlayerNotification) const;
    // Runs the seek that seekToTarget() saved while another was in flight, if there is one.
    bool runPendingSeek();
    bool hasLoadedBeyondCurrentTime() const;
    bool hasLoadedToDuration() const;

protected:
    ThreadSafeWeakPtr<MediaPlayer> m_player;

    Function<void()> m_pendingSeek;
    MediaTime m_lastSeekTime;


    MediaPlayer::NetworkState m_networkState;
    MediaPlayer::ReadyState m_readyState;

    URL m_assetURL;
    URL m_resolvedURL;
    RefPtr<SecurityOrigin> m_requestedOrigin;
    RefPtr<SecurityOrigin> m_resolvedOrigin;

    MediaPlayer::Preload m_preload;
    std::optional<MediaTimePromise::AutoRejectProducer> m_seekPromise;

#if !RELEASE_LOG_DISABLED
    const Ref<const Logger> m_logger;
    const uint64_t m_logIdentifier;
#endif

    FloatSize m_cachedNaturalSize;
    mutable MediaTime m_cachedMaxTimeLoaded;
    mutable MediaTime m_cachedMaxTimeSeekable;
    mutable MediaTime m_cachedMinTimeSeekable;
    mutable MediaTime m_cachedDuration;
    mutable MediaTime m_maxTimeLoadedAtLastDidLoadingProgress;
    int m_delayCharacteristicsChangedNotification;
    bool m_assetIsPlayable;
    bool m_pageIsVisible { false };
    bool m_loadingMetadata;
    bool m_isAllowedToRender;
    bool m_cachedHasAudio;
    bool m_cachedHasVideo;
    bool m_cachedHasCaptions;
    bool m_ignoreLoadStateChanges;
    bool m_haveReportedFirstVideoFrame;
    bool m_characteristicsChanged;
    bool m_shouldMaintainAspectRatio;
    bool m_seeking;
    bool m_needsRenderingModeChanged { false };
    ViewportVisibility m_viewportVisibility { ViewportVisibility::NotVisible };
    bool m_disableTeardownOnVisibilityChange { false };

private:
    // FIXME: Take a const SeekTarget& again when @implementation can borrow a C++ value type (no radar: not yet filed).
    void seekInternal(SeekTarget);
    void resolveSeekPromiseIfNeeded();
};

String convertEnumerationToString(MediaPlayerPrivateAVFoundation::MediaRenderingMode);

} // namespace WebCore

namespace WTF {

template<typename Type>
struct LogArgument;

}; // namespace WTF

#endif // ENABLE(VIDEO) && USE(AVFOUNDATION)
