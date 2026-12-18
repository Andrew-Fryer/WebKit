// Copyright (C) 2013-2024 Apple Inc. All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
// 1. Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright
//    notice, this list of conditions and the following disclaimer in the
//    documentation and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY APPLE INC. ``AS IS'' AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE INC. OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
// EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
// PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
// OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

// MEDIA_SOURCE is off on Mac Catalyst, watchOS and tvOS.
#if ENABLE_MEDIA_SOURCE

import CoreMedia
import WebCore_Private.Core.GraphicsContextSwiftBridge
import WebCore_Private.Core.MediaPlayerPrivateMediaSourceAVFObjC
import WebCore_Private.Core.MediaSourceSwiftTypes

extension WebCore.MediaPlayerPrivateMediaSourceAVFObjC {
    // The MediaPlayer, while it is alive.
    private var player: WebCore.MediaPlayer? {
        m_player.get().get()
    }

    fileprivate func installCurrentTimeObserver(_ callback: WebCore.MediaSourcePlayerCurrentTimeCallbackArgument) {
        let weakThis = MediaPlayerPrivateMediaSourceAVFObjCWeakPtr(self)
        // Safety: the box is taken once, here, and the std::function it held is owned by the tick closure from then on.
        let callback = unsafe callback.take()
        let tick = { (currentTime: WTF.MediaTime) in
            // Only the RemoteMediaPlayerProxy and RemoteAudioVideoRendererProxyManager set the callback, with an
            // AudioVideoRendererAVFObjC renderer, which runs on the main thread only.
            assert(WTF.isMainThread())
            if let protectedThis = weakThis.get() {
                // Safety: the std::function is owned by this closure, which the renderer keeps while it calls it.
                unsafe callback(protectedThis.clampTimeToSensicalValue(currentTime))
            }
        }
        m_renderer.get()
            .setTimeObserver(
                WTF.Seconds(0.1),
                consuming: .init(tick)
            )
    }

    fileprivate func log(_ level: WTFLogLevel, _ method: Swift.String) {
        mediaSourceLogLine(self.logger(), self.logChannel(), level, "MediaPlayerPrivateMediaSourceAVFObjC", self.logIdentifier(), method)
    }

    fileprivate func log(_ level: WTFLogLevel, _ method: Swift.String, _ message: @autoclosure () -> Swift.String) {
        mediaSourceLogLine(
            self.logger(),
            self.logChannel(),
            level,
            "MediaPlayerPrivateMediaSourceAVFObjC",
            self.logIdentifier(),
            method,
            message
        )
    }

    @cxx
    @implementation
    static func isAvailable() -> Bool {
        sampleBufferRenderingIsAvailable { NSClassFromString("AVStreamDataParser") != nil }
    }

    @cxx
    @implementation
    static func supportsTypeAndCodecs(_ parameters: WebCore.MediaEngineSupportParameters) -> WebCore.MediaPlayer.SupportsType {
        // This engine does not support non-media-source sources.
        if parameters.platformType != .MediaSource {
            return .IsNotSupported
        }

        #if ENABLE_WIRELESS_PLAYBACK_TARGET
        // This engine does not support wireless playback.
        if parameters.playbackTargetType != .None {
            return .IsNotSupported
        }
        #endif

        if !WebCore.contentTypeMeetsContainerAndCodecTypeRequirements(
            parameters.type,
            parameters.allowedMediaContainerTypes,
            parameters.allowedMediaCodecTypes
        ) {
            return .IsNotSupported
        }

        let supported = WebCore.SourceBufferParser.isContentTypeSupported(parameters.type)

        if supported != .IsSupported {
            return supported
        }

        if !WebCore.contentTypeMeetsHardwareDecodeRequirements(parameters.type, parameters.contentTypesRequiringHardwareSupport) {
            return .IsNotSupported
        }

        return .IsSupported
    }

    @cxx
    @implementation
    func loadUnsupported() {
        assert(WTF.isMainThread())
        m_networkState = .FormatError
        player?.networkStateChanged()
    }

    @cxx
    @implementation
    func loadMediaSource(_ preferences: WebCore.VideoRendererPreferences, _ client: WebCore.MediaSourcePrivateClient) {
        log(.Always, "load")
        let weakThis = MediaPlayerPrivateMediaSourceAVFObjCWeakPtr(self)
        let renderer = m_renderer.get()

        renderer.notifyWhenErrorOccurs(
            consuming: .init { _ in
                WTF.ensureOnMainThread(
                    consuming: .init {
                        if let protectedThis = weakThis.get() {
                            protectedThis.setNetworkState(.DecodeError)
                            protectedThis.setReadyState(.HaveNothing)
                        }
                    }
                )
            }
        )

        renderer.notifyFirstFrameAvailable(
            consuming: .init {
                WTF.ensureOnMainThread(
                    consuming: .init {
                        if let protectedThis = weakThis.get(), !protectedThis.seeking() {
                            protectedThis.setHasAvailableVideoFrame(true)
                        }
                    }
                )
            }
        )

        renderer.notifyWhenRequiresFlushToResume(
            consuming: .init {
                WTF.ensureOnMainThread(
                    consuming: .init {
                        if let protectedThis = weakThis.get() {
                            protectedThis.setLayerRequiresFlush()
                        }
                    }
                )
            }
        )

        renderer.notifyRenderingModeChanged(
            consuming: .init {
                WTF.ensureOnMainThread(
                    consuming: .init {
                        if let player = weakThis.get()?.player {
                            player.renderingModeChanged()
                        }
                    }
                )
            }
        )

        renderer.notifySizeChanged(
            consuming: .init { _, size in
                WTF.ensureOnMainThread(
                    consuming: .init {
                        if let protectedThis = weakThis.get() {
                            protectedThis.setNaturalSize(size)
                        }
                    }
                )
            }
        )

        renderer.notifyEffectiveRateChanged(
            consuming: .init { _ in
                WTF.ensureOnMainThread(
                    consuming: .init {
                        if let protectedThis = weakThis.get() {
                            protectedThis.effectiveRateChanged()
                        }
                    }
                )
            }
        )

        renderer.notifyVideoLayerSizeChanged(
            consuming: .init { _, size in
                WTF.ensureOnMainThread(
                    consuming: .init {
                        if let player = weakThis.get()?.player {
                            player.videoLayerSizeDidChange(size)
                        }
                    }
                )
            }
        )

        renderer.setPreferences(preferences)
        if let player {
            renderer.setPresentationSize(player.presentationSize())
            renderer.setVideoLayerSize(player.videoLayerSize())
            renderer.renderingCanBeAcceleratedChanged(player.renderingCanBeAccelerated())
            renderer.setVolume(Float(player.volume()))
            renderer.setMuted(player.muted())
            renderer.setPreservesPitchAndCorrectionAlgorithm(player.preservesPitch(), .init(player.pitchCorrectionAlgorithm()))
            #if HAVE_AUDIO_OUTPUT_DEVICE_UNIQUE_ID
            renderer.setOutputDeviceId(player.audioOutputDeviceIdOverride())
            #endif
            #if ENABLE_LINEAR_MEDIA_PLAYER
            let videoTarget = player.videoTarget()
            if videoTarget.get() != nil {
                renderer.setVideoTarget(videoTarget)
            }
            #endif
        }

        let existing = Self.mediaSourcePrivateAVFObjCForSwift(client)
        if let mediaSourcePrivate = existing.get() {
            setAsPlayerForSwift(mediaSourcePrivate)
            m_mediaSourcePrivate = existing
            client.reOpen()
        } else {
            m_mediaSourcePrivate = .init(WebCore.MediaSourcePrivateAVFObjC.create(self, client).ptr())
        }
    }

    @cxx
    @implementation
    func setResourceOwner(_ resourceOwner: WebCore.ProcessIdentity) {
        m_renderer.get().setResourceOwner(resourceOwner)
    }

    #if ENABLE_MEDIA_STREAM
    @cxx
    @implementation
    func load(_ _: WebCore.MediaStreamPrivate) {
        setNetworkState(.FormatError)
    }
    #endif

    @cxx
    @implementation
    func cancelLoad() {
    }

    @cxx
    @implementation
    func prepareToPlay() {
    }

    @cxx
    @implementation
    func play() {
        log(.Always, "play")
        let noHostTime = WebCore.MediaSourcePlayerOptionalMonotonicTimeArgument(consuming: .init())
        playInternal(noHostTime)
    }

    @cxx
    @implementation
    func playInternal(_ hostTime: WebCore.MediaSourcePlayerOptionalMonotonicTimeArgument) {
        assert(WTF.isMainThread())
        guard let mediaSourcePrivate = m_mediaSourcePrivate.get() else {
            return
        }

        if self.currentTime().isGreaterOrEqual(to: mediaSourcePrivate.duration()) {
            log(
                .Always,
                "playInternal",
                "bailing, current time: \(self.currentTime().logJSONString) greater than duration \(mediaSourcePrivate.duration().logJSONString)"
            )
            return
        }

        log(.Always, "playInternal")
        flushVideoIfNeeded()

        let hostTime = hostTime.take()
        dispatchToRendererQueue(
            .init(
                consuming: .init { renderer in
                    renderer.play(hostTime)
                }
            )
        )
    }

    @cxx
    @implementation
    func pause() {
        log(.Always, "pause")
        let noHostTime = WebCore.MediaSourcePlayerOptionalMonotonicTimeArgument(consuming: .init())
        pauseInternal(noHostTime)
    }

    @cxx
    @implementation
    func pauseInternal(_ hostTime: WebCore.MediaSourcePlayerOptionalMonotonicTimeArgument) {
        log(.Always, "pauseInternal")
        let hostTime = hostTime.take()
        dispatchToRendererQueue(
            .init(
                consuming: .init { renderer in
                    renderer.pause(hostTime)
                }
            )
        )
    }

    @cxx
    @implementation
    func paused() -> Bool {
        m_renderer.get().paused()
    }

    @cxx
    @implementation
    func setVolume(_ volume: Float) {
        log(.Always, "setVolume", "\(volume)")
        m_renderer.get().setVolume(volume)
    }

    @cxx
    @implementation
    func supportsScanning() -> Bool {
        true
    }

    @cxx
    @implementation
    func setMuted(_ muted: Bool) {
        log(.Always, "setMuted", "\(muted)")
        m_renderer.get().setMuted(muted)
    }

    @cxx
    @implementation
    func naturalSize() -> WebCore.FloatSize {
        m_naturalSize
    }

    @cxx
    @implementation
    func hasVideo() -> Bool {
        guard let mediaSourcePrivate = m_mediaSourcePrivate.get() else {
            return false
        }
        return mediaSourcePrivate.hasVideo()
    }

    @cxx
    @implementation
    func hasAudio() -> Bool {
        guard let mediaSourcePrivate = m_mediaSourcePrivate.get() else {
            return false
        }
        return mediaSourcePrivate.hasAudio()
    }

    @cxx
    @implementation
    func shouldTeardownOnVisibilityChange() -> Bool {
        assert(WTF.isMainThread())
        // Some clients continue to display the video layer they host after hiding their web view.
        // For those, neither the page's visibility nor the element's position in the viewport
        // indicate whether the video is on screen, and tearing the layer down would leave the
        // client displaying a black frame.
        return !m_loadOptions.disableTeardownOnVisibilityChange
    }

    @cxx
    @implementation
    func setPageIsVisible(_ visible: Bool) {
        assert(WTF.isMainThread())
        if m_pageIsVisible == visible {
            return
        }

        log(.Always, "setPageIsVisible", "\(visible)")
        m_pageIsVisible = visible
        updateRendererVisibility()
    }

    @cxx
    @implementation
    func setViewportVisibility(_ visibility: WebCore.MediaPlayerViewportVisibility) {
        assert(WTF.isMainThread())
        if m_viewportVisibility == visibility {
            return
        }

        log(.Always, "setViewportVisibility", makeSwiftString(WebCore.convertEnumerationToString(visibility)))
        m_viewportVisibility = visibility
        updateRendererVisibility()
    }

    @cxx
    @implementation
    func updateRendererVisibility() {
        assert(WTF.isMainThread())
        let visible = m_pageIsVisible && m_viewportVisibility != .NotVisible
        m_renderer.get().setIsVisible(visible)
        // 311380@main started letting the page's and the element's visibility release the video
        // renderer. Some clients keep displaying the video layer they host after hiding their web
        // view, so for those restore the previous behaviour where visibility had no such effect.
        if shouldTeardownOnVisibilityChange() {
            self.acceleratedRenderingStateChanged()
        }
    }

    @cxx
    @implementation
    func duration() -> WTF.MediaTime {
        assert(WTF.isMainThread())
        guard let mediaSourcePrivate = m_mediaSourcePrivate.get() else {
            return WTF.MediaTime.zero
        }
        return mediaSourcePrivate.duration()
    }

    @cxx
    @implementation
    func currentTime() -> WTF.MediaTime {
        m_renderer.get().currentTime()
    }

    @cxx
    @implementation
    func timeIsProgressing() -> Bool {
        m_renderer.get().timeIsProgressing()
    }

    @cxx
    @implementation
    func clampTimeToSensicalValue(_ time: WTF.MediaTime) -> WTF.MediaTime {
        assert(WTF.isMainThread())
        if m_lastSeekTime.isFinite() && time.isLess(than: m_lastSeekTime) {
            return m_lastSeekTime
        }

        if time.isLess(than: WTF.MediaTime.zero) {
            return WTF.MediaTime.zero
        }
        if self.duration().isLess(than: time) {
            return self.duration()
        }
        return time
    }

    @cxx
    @implementation
    func setCurrentTimeDidChangeCallbackImpl(_ callback: WebCore.MediaSourcePlayerCurrentTimeCallbackArgument) -> Bool {
        assert(WTF.isMainThread())
        installCurrentTimeObserver(callback)
        return true
    }

    @cxx
    @implementation
    func timeChanged() {
        assert(WTF.isMainThread())
        player?.timeChanged()
    }

    @cxx
    @implementation
    func stall() {
        assert(WTF.isMainThread())
        dispatchToRendererQueue(
            .init(
                consuming: .init { renderer in
                    renderer.stall()
                }
            )
        )
    }

    @cxx
    @implementation
    func playAtHostTime(_ time: WTF.MonotonicTime) -> Bool {
        log(.Always, "playAtHostTime")
        playInternal(.init(consuming: .init(time)))
        return true
    }

    @cxx
    @implementation
    func pauseAtHostTime(_ time: WTF.MonotonicTime) -> Bool {
        log(.Always, "pauseAtHostTime")
        pauseInternal(.init(consuming: .init(time)))
        return true
    }

    @cxx
    @implementation
    func startTime() -> WTF.MediaTime {
        WTF.MediaTime.zero
    }

    @cxx
    @implementation
    func initialTime() -> WTF.MediaTime {
        WTF.MediaTime.zero
    }

    @cxx
    @implementation
    func cancelPendingSeek() {
        assert(WTF.isMainThread())
        if m_waitForTargetRequest.get().hasCallback() {
            m_waitForTargetRequest.get().disconnect()
        }
        if m_rendererPrepareSeekRequest.get().hasCallback() {
            m_rendererPrepareSeekRequest.get().disconnect()
        }
        if m_rendererFinishSeekRequest.get().hasCallback() {
            m_rendererFinishSeekRequest.get().disconnect()
        }
    }

    @cxx
    @implementation
    func seeking() -> Bool {
        assert(WTF.isMainThread())
        return m_pendingSeek.has_value() || m_seeking
    }

    @cxx
    @implementation
    func setLoadingProgresssed(_ flag: Bool) {
        assert(WTF.isMainThread())
        m_loadingProgressed = flag
    }

    @cxx
    @implementation
    func setRateDouble(_ rate: Double) {
        assert(WTF.isMainThread())
        // AVSampleBufferRenderSynchronizer does not support negative rate yet.
        m_rate = rate < 0 ? 0 : rate
        let rate = m_rate
        dispatchToRendererQueue(
            .init(
                consuming: .init { renderer in
                    renderer.setRate(rate)
                }
            )
        )
    }

    @cxx
    @implementation
    func rate() -> Double {
        assert(WTF.isMainThread())
        return m_rate
    }

    @cxx
    @implementation
    func effectiveRate() -> Double {
        assert(WTF.isMainThread())
        return m_renderer.get().effectiveRate()
    }

    @cxx
    @implementation
    func setPreservesPitch(_ preservesPitch: Bool) {
        assert(WTF.isMainThread())
        log(.Always, "setPreservesPitch", "\(preservesPitch)")
        if let player {
            m_renderer.get().setPreservesPitchAndCorrectionAlgorithm(preservesPitch, .init(player.pitchCorrectionAlgorithm()))
        }
    }

    @cxx
    @implementation
    func networkState() -> WebCore.MediaPlayer.NetworkState {
        assert(WTF.isMainThread())
        return m_networkState
    }

    @cxx
    @implementation
    func readyState() -> WebCore.MediaPlayer.ReadyState {
        if let mediaSourcePrivate = m_mediaSourcePrivate.get() {
            return mediaSourcePrivate.mediaPlayerReadyState()
        }
        return m_readyState
    }

    @cxx
    @implementation
    func readyStateFromMediaSourceChanged() {
        assert(WTF.isMainThread())
        updateStateFromReadyState()
    }

    @cxx
    @implementation
    func maxTimeSeekable() -> WTF.MediaTime {
        self.duration()
    }

    @cxx
    @implementation
    func minTimeSeekable() -> WTF.MediaTime {
        self.startTime()
    }

    @cxx
    @implementation
    func bufferedChanged() {
        resetStallForTime(self.currentTime())
    }

    @cxx
    @implementation
    func setLayerRequiresFlush() {
        assert(WTF.isMainThread())
        log(.Always, "setLayerRequiresFlush")
        m_layerRequiresFlush = true
        #if WTF_PLATFORM_IOS_FAMILY
        if m_applicationIsActive || m_isInFullscreenOrPictureInPicture {
            flushVideoIfNeeded()
        }
        #else
        flushVideoIfNeeded()
        #endif
    }

    @cxx
    @implementation
    func flushVideoIfNeeded() {
        assert(WTF.isMainThread())
        log(.Always, "flushVideoIfNeeded", "layerRequiresFlush: \(m_layerRequiresFlush)")
        if !m_layerRequiresFlush {
            return
        }

        m_layerRequiresFlush = false

        // Rendering may have been interrupted while the page was in a non-visible
        // state, which would require a flush to resume decoding.
        if let mediaSourcePrivate = m_mediaSourcePrivate.get() {
            setHasAvailableVideoFrame(false)
            mediaSourcePrivate.flushAndReenqueueActiveVideoSourceBuffers()
        }
    }

    @cxx
    @implementation
    func didLoadingProgress() -> Bool {
        assert(WTF.isMainThread())
        let loadingProgressed = m_loadingProgressed
        m_loadingProgressed = false
        return loadingProgressed
    }

    @cxx
    @implementation
    func nativeImageForCurrentTime() -> WebCore.MediaSourcePlayerRefPtrResultNativeImage {
        assert(WTF.isMainThread())
        updateLastImage()
        return m_lastImage
    }

    @cxx
    @implementation
    func updateLastVideoFrame() -> Bool {
        assert(WTF.isMainThread())
        let videoFrame = m_renderer.get().currentVideoFrame()
        guard let frame = videoFrame.get() else {
            return false
        }

        log(
            .Info,
            "updateLastVideoFrame",
            "displayed pixelbuffer copied for time \(frame.presentationTime().logJSONString)"
        )
        m_lastVideoFrame = videoFrame
        return true
    }

    @cxx
    @implementation
    func updateLastImage() -> Bool {
        assert(WTF.isMainThread())
        if m_isGatheringVideoFrameMetadata {
            guard let metadata = Optional(fromCxx: m_videoFrameMetadata) else {
                return false
            }
            if metadata.presentedFrames == m_lastConvertedSampleCount {
                return false
            }
            m_lastConvertedSampleCount = UInt64(metadata.presentedFrames)
        }

        m_lastImage = m_renderer.get().currentNativeImage()
        return m_lastImage.get() != nil
    }

    @cxx
    @implementation
    func maybePurgeLastImage() {
        assert(WTF.isMainThread())
        // If we are in the middle of a rVFC operation, do not purge anything:
        if m_isGatheringVideoFrameMetadata {
            return
        }

        m_lastImage = .init()
        m_lastVideoFrame = .init()
    }

    @cxx
    @implementation
    func videoFrameForCurrentTime() -> WebCore.MediaSourcePlayerRefPtrResultVideoFrame {
        assert(WTF.isMainThread())
        if !m_isGatheringVideoFrameMetadata {
            updateLastVideoFrame()
        }
        return m_lastVideoFrame
    }

    @cxx
    @implementation
    func colorSpace() -> WebCore.ColorSpace {
        assert(WTF.isMainThread())
        updateLastImage()
        if let lastImage = m_lastImage.get() {
            return lastImage.colorSpace()
        }
        return WebCore.GraphicsContextSwiftBridge.sRGBColorSpace()
    }

    @cxx
    @implementation
    func hasAvailableVideoFrame() -> Bool {
        assert(WTF.isMainThread())
        return m_hasAvailableVideoFrame
    }

    @cxx
    @implementation
    func supportsAcceleratedRendering() -> Bool {
        true
    }

    @cxx
    @implementation
    func setPresentationSize(_ newSize: WebCore.IntSize) {
        m_renderer.get().setPresentationSize(newSize)
    }

    @cxx
    @implementation
    func dispatchToRendererQueue(_ task: WebCore.MediaSourcePlayerRendererTaskArgument) {
        let queue = WebCore.MediaSourcePrivateAVFObjC.queueSingleton()
        let renderer = m_renderer.get()
        if queue.isCurrent() {
            task.take()(renderer)
            return
        }
        queue.dispatch(
            consuming: .init {
                task.take()(renderer)
            }
        )
    }

    @cxx
    @implementation
    func acceleratedRenderingStateChanged() {
        assert(WTF.isMainThread())
        let player = self.player

        var canBeAccelerated = player?.renderingCanBeAccelerated() ?? false

        // Don't create a layer if the player is not visible:
        if shouldTeardownOnVisibilityChange() {
            canBeAccelerated = canBeAccelerated && m_pageIsVisible && m_viewportVisibility != .NotVisible
        }
        m_renderer.get().renderingCanBeAcceleratedChanged(canBeAccelerated)
    }

    @cxx
    @implementation
    func notifyActiveSourceBuffersChanged() {
        assert(WTF.isMainThread())
        player?.activeSourceBuffersChanged()
    }

    @cxx
    @implementation
    func movieLoadType() -> WebCore.MediaPlayer.MovieLoadType {
        .StoredStream
    }

    @cxx
    @implementation
    func languageOfPrimaryAudioTrack() -> WTF.String {
        // FIXME(125158): implement languageOfPrimaryAudioTrack()
        emptyWTFString()
    }

    @cxx
    @implementation
    func extraMemoryCost() -> Int {
        0
    }

    @cxx
    @implementation
    func videoPlaybackQualityMetrics() -> WebCore.MediaSourcePlayerOptionalVideoPlaybackQualityMetrics {
        m_renderer.get().videoPlaybackQualityMetrics()
    }

    @cxx
    @implementation
    func shouldBePlaying() -> Bool {
        assert(WTF.isMainThread())
        return !m_renderer.get().paused() && !seeking()
            && self.readyState().rawValue >= WebCore.MediaPlayer.ReadyState.HaveFutureData.rawValue
    }

    @cxx
    @implementation
    func setHasAvailableVideoFrame(_ flag: Bool) {
        assert(WTF.isMainThread())
        if m_hasAvailableVideoFrame == flag {
            return
        }

        log(.Always, "setHasAvailableVideoFrame", "\(flag)")
        m_hasAvailableVideoFrame = flag

        if !m_hasAvailableVideoFrame {
            return
        }

        let player = self.player
        player?.firstVideoFrameAvailable()

        if m_readyStateIsWaitingForAvailableFrame {
            m_readyStateIsWaitingForAvailableFrame = false
            player?.readyStateChanged()
        }
    }

    @cxx
    @implementation
    func durationChanged() {
        assert(WTF.isMainThread())
        guard let mediaSourcePrivate = m_mediaSourcePrivate.get() else {
            return
        }

        let newDuration = mediaSourcePrivate.duration()
        // Avoid emiting durationchanged in the case where the previous duration was unknown as that case is already handled
        // by the HTMLMediaElement.
        if !(m_duration == newDuration) && m_duration.isValid() {
            player?.durationChanged()
        }
        m_duration = newDuration
        resetStallForTime(self.currentTime())
    }

    @cxx
    @implementation
    func effectiveRateChanged() {
        assert(WTF.isMainThread())
        log(.Always, "effectiveRateChanged", "\(self.effectiveRate())")
        player?.rateChanged()
        notifyEndOfMediaIfNeeded()
    }

    @cxx
    @implementation
    func notifyEndOfMediaIfNeeded() {
        assert(WTF.isMainThread())
        // Observed: in some runs, playback drains at end of media (the renderer
        // stops producing frames) without the boundary observer programmed in
        // resetStallForTime() firing. The effective rate still transitions to 0
        // in that case, which gives us a reliable signal: if MediaSource has
        // transitioned to 'ended' and there is no future data past the current
        // time, route a timeChanged() through so HTMLMediaElement's
        // mediaPlayerTimeChanged schedules the 'ended' event.
        if self.effectiveRate() != 0 {
            return
        }
        guard let mediaSourcePrivate = m_mediaSourcePrivate.get(), mediaSourcePrivate.isEnded() else {
            return
        }
        if mediaSourcePrivate.hasFutureTime(self.currentTime()) {
            return
        }
        timeChanged()
    }

    @cxx
    @implementation
    func setNaturalSize(_ size: WebCore.FloatSize) {
        assert(WTF.isMainThread())
        if size == m_naturalSize {
            return
        }

        log(.Always, "setNaturalSize", size.logJSONString)

        m_naturalSize = size
        player?.sizeChanged()
    }

    #if ENABLE_LEGACY_ENCRYPTED_MEDIA
    @cxx
    @implementation
    func keyAdded() {
        m_renderer.get().attemptToDecrypt()
    }
    #endif

    #if ENABLE_LEGACY_ENCRYPTED_MEDIA || ENABLE_ENCRYPTED_MEDIA
    @cxx
    @implementation
    func keyNeeded(_ initData: borrowing WebCore.SharedBuffer) {
        player?.keyNeeded(initData)
    }
    #endif

    #if ENABLE_ENCRYPTED_MEDIA
    @cxx
    @implementation
    func cdmInstanceAttached(_ instance: WebCore.CDMInstance) {
        log(.Always, "cdmInstanceAttached")
        m_renderer.get().setCDMInstance(instance)
    }
    #endif

    #if ENABLE_ENCRYPTED_MEDIA
    @cxx
    @implementation
    func cdmInstanceDetached(_ _: WebCore.CDMInstance) {
        log(.Always, "cdmInstanceDetached")
        m_renderer.get().setCDMInstance(nil)
    }
    #endif

    #if ENABLE_ENCRYPTED_MEDIA
    @cxx
    @implementation
    func attemptToDecryptWithInstance(_ _: WebCore.CDMInstance) {
        log(.Always, "attemptToDecryptWithInstance")
        m_renderer.get().attemptToDecrypt()
    }
    #endif

    #if ENABLE_ENCRYPTED_MEDIA
    @cxx
    @implementation
    func waitingForKey() -> Bool {
        guard let mediaSourcePrivate = m_mediaSourcePrivate.get() else {
            return false
        }
        return mediaSourcePrivate.waitingForKey()
    }
    #endif

    #if ENABLE_ENCRYPTED_MEDIA
    @cxx
    @implementation
    func waitingForKeyChanged() {
        log(.Always, "waitingForKeyChanged")
        player?.waitingForKeyChanged()
    }
    #endif

    #if ENABLE_ENCRYPTED_MEDIA
    @cxx
    @implementation
    func initializationDataEncountered(_ initDataType: WTF.String, _ initData: WebCore.MediaSourcePlayerArrayBufferArgument) {
        log(.Always, "initializationDataEncountered", "\(makeSwiftString(initDataType))")
        player?.initializationDataEncountered(initDataType, consuming: initData.take())
    }
    #endif

    @cxx
    @implementation
    func needsVideoLayerChanged() {
        if let mediaSourcePrivate = m_mediaSourcePrivate.get() {
            m_renderer.get().setHasProtectedVideoContent(mediaSourcePrivate.needsVideoLayer())
        }
    }

    @cxx
    @implementation
    func setReadyState(_ readyState: WebCore.MediaPlayer.ReadyState) {
        assert(WTF.isMainThread())
        if m_readyState == readyState {
            return
        }

        if m_readyState.rawValue > WebCore.MediaPlayer.ReadyState.HaveCurrentData.rawValue
            && readyState.rawValue == WebCore.MediaPlayer.ReadyState.HaveCurrentData.rawValue
        {
            log(.Always, "setReadyState", "stall detected currentTime:\(self.currentTime().logJSONString)")
        }

        m_readyState = readyState
        updateStateFromReadyState()
    }

    @cxx
    @implementation
    func updateStateFromReadyState() {
        assert(WTF.isMainThread())
        // Seek owns the renderer rate from prepareToSeek through completeSeek.
        if !seeking() {
            if shouldBePlaying() {
                dispatchToRendererQueue(
                    .init(
                        consuming: .init { renderer in
                            let noHostTime = WebCore.OptionalMonotonicTime()
                            renderer.play(noHostTime)
                        }
                    )
                )
            } else {
                stall()
            }
        }

        if self.readyState().rawValue >= WebCore.MediaPlayer.ReadyState.HaveCurrentData.rawValue
            && self.hasVideo() && !m_hasAvailableVideoFrame
        {
            m_readyStateIsWaitingForAvailableFrame = true
            return
        }

        player?.readyStateChanged()
    }

    @cxx
    @implementation
    func setNetworkState(_ networkState: WebCore.MediaPlayer.NetworkState) {
        assert(WTF.isMainThread())
        if m_networkState == networkState {
            return
        }

        log(.Always, "setNetworkState", makeSwiftString(WebCore.convertEnumerationToString(networkState)))
        m_networkState = networkState
        player?.networkStateChanged()
    }

    @cxx
    @implementation
    func mediaSourceHasRetrievedAllData() {
        assert(WTF.isMainThread())
        setNetworkState(.Loaded)
        notifyEndOfMediaIfNeeded()
    }

    @cxx
    @implementation
    func addAudioTrack(_ audioTrack: WebCore.SamplesRendererTrackIdentifier) {
        assert(WTF.isMainThread())
        if m_audioTracksMap.contains(audioTrack) {
            return
        }
        _ = m_audioTracksMap.setValue(audioTrack, .init())

        player?.characteristicChanged()
    }

    @cxx
    @implementation
    func removeAudioTrack(_ audioTrack: WebCore.SamplesRendererTrackIdentifier) {
        assert(WTF.isMainThread())
        m_audioTracksMap.remove(audioTrack)
    }

    @cxx
    @implementation
    func removeAudioTrack(_ track: WebCore.AudioTrackPrivate) {
        assert(WTF.isMainThread())
        player?.removeAudioTrack(track)
    }

    @cxx
    @implementation
    func removeVideoTrack(_ track: WebCore.VideoTrackPrivate) {
        assert(WTF.isMainThread())
        player?.removeVideoTrack(track)
    }

    @cxx
    @implementation
    func removeTextTrack(_ track: WebCore.InbandTextTrackPrivate) {
        assert(WTF.isMainThread())
        player?.removeTextTrack(track)
    }

    @cxx
    @implementation
    func characteristicsFromMediaSourceChanged() {
        assert(WTF.isMainThread())
        player?.characteristicChanged()
    }

    @cxx
    @implementation
    func seekableRangesFromMediaSourceChanged() {
        assert(WTF.isMainThread())
        player?.seekableTimeRangesChanged()
    }

    @cxx
    @implementation
    func setVideoFullscreenFrame(_ frame: WebCore.FloatRect) {
        m_renderer.get().setVideoFullscreenFrame(frame)
    }

    @cxx
    @implementation
    func syncTextTrackBounds() {
        m_renderer.get().syncTextTrackBounds()
    }

    #if ENABLE_WIRELESS_PLAYBACK_TARGET
    @cxx
    @implementation
    func setWirelessPlaybackTarget(_ target: WebCore.MediaSourcePlayerPlaybackTargetArgument) {
        assert(WTF.isMainThread())
        log(.Always, "setWirelessPlaybackTarget")
        m_playbackTarget = .init(target.take().ptr())
    }
    #endif

    #if ENABLE_WIRELESS_PLAYBACK_TARGET
    @cxx
    @implementation
    func setShouldPlayToPlaybackTarget(_ shouldPlayToTarget: Bool) {
        assert(WTF.isMainThread())
        if shouldPlayToTarget == m_shouldPlayToTarget {
            return
        }

        log(.Always, "setShouldPlayToPlaybackTarget", "\(shouldPlayToTarget)")
        m_shouldPlayToTarget = shouldPlayToTarget

        player?.currentPlaybackTargetIsWirelessChanged(self.isCurrentPlaybackTargetWireless())
    }
    #endif

    #if ENABLE_WIRELESS_PLAYBACK_TARGET
    @cxx
    @implementation
    func isCurrentPlaybackTargetWireless() -> Bool {
        assert(WTF.isMainThread())
        guard let playbackTarget = m_playbackTarget.get() else {
            return false
        }

        let hasTarget = m_shouldPlayToTarget && playbackTarget.hasActiveRoute()
        log(.Info, "isCurrentPlaybackTargetWireless", "\(hasTarget)")
        return hasTarget
    }
    #endif

    @cxx
    @implementation
    func performTaskAtTime(_ task: WebCore.MediaSourcePlayerTimeTaskArgument, _ time: WTF.MediaTime) -> Bool {
        m_renderer.get()
            .performTaskAtTime(
                time,
                consuming: .init { time in
                    WTF.ensureOnMainThread(
                        consuming: .init {
                            task.take()(time)
                        }
                    )
                }
            )
        return true
    }

    @cxx
    @implementation
    func audioOutputDeviceChanged() {
        #if HAVE_AUDIO_OUTPUT_DEVICE_UNIQUE_ID
        guard let player else {
            return
        }
        m_renderer.get().setOutputDeviceId(player.audioOutputDeviceId())
        #endif
    }

    @cxx
    @implementation
    func startVideoFrameMetadataGathering() {
        assert(WTF.isMainThread())
        if m_isGatheringVideoFrameMetadata {
            return
        }

        m_isGatheringVideoFrameMetadata = true
        let weakThis = MediaPlayerPrivateMediaSourceAVFObjCWeakPtr(self)
        m_renderer.get()
            .notifyWhenHasAvailableVideoFrame(
                consuming: .init { presentationTime, displayTime in
                    WTF.ensureOnMainThread(
                        consuming: .init {
                            if let protectedThis = weakThis.get() {
                                protectedThis.checkNewVideoFrameMetadata(presentationTime, displayTime)
                            }
                        }
                    )
                }
            )
    }

    @cxx
    @implementation
    func checkNewVideoFrameMetadata(_ presentationTime: WTF.MediaTime, _ displayTime: Double) {
        assert(WTF.isMainThread())
        guard let player else {
            return
        }

        if !updateLastVideoFrame() {
            return
        }

        guard let lastVideoFrame = m_lastVideoFrame.get() else {
            preconditionFailure("checkNewVideoFrameMetadata: updateLastVideoFrame left no frame")
        }
        #if DEBUG
        if !(lastVideoFrame.presentationTime() == presentationTime) {
            let retrieved = lastVideoFrame.presentationTime().logJSONString
            let expected = presentationTime.logJSONString
            log(.Always, "checkNewVideoFrameMetadata", "notification of new frame delayed retrieved: \(retrieved) expected: \(expected)")
        }
        #endif
        var metadata = WebCore.VideoFrameMetadata()
        // Out-of-range values, undefined in C++, convert as on arm64.
        metadata.width = UInt32(arm64Truncating: m_naturalSize.width())
        metadata.height = UInt32(arm64Truncating: m_naturalSize.height())
        let metrics = Optional(fromCxx: m_renderer.get().videoPlaybackQualityMetrics())
        assert(metrics != nil)
        metadata.presentedFrames = metrics.map { UInt32($0.displayCompositedVideoFrames) } ?? 0
        metadata.presentationTime = displayTime
        metadata.expectedDisplayTime = displayTime
        metadata.mediaTime = lastVideoFrame.presentationTime().toDouble()

        m_videoFrameMetadata = .init(metadata)
        player.onNewVideoFrameMetadata(consuming: metadata, consuming: retainedPixelBufferForSwift(lastVideoFrame))
    }

    @cxx
    @implementation
    func stopVideoFrameMetadataGathering() {
        assert(WTF.isMainThread())
        m_isGatheringVideoFrameMetadata = false
        m_videoFrameMetadata = .init()
        m_renderer.get().notifyWhenHasAvailableVideoFrame(consuming: .init())
    }

    @cxx
    @implementation
    func videoFrameMetadata() -> WebCore.MediaSourcePlayerOptionalVideoFrameMetadata {
        assert(WTF.isMainThread())
        let metadata = m_videoFrameMetadata
        m_videoFrameMetadata = .init()
        return metadata
    }

    @cxx
    @implementation
    func setShouldDisableHDR(_ shouldDisable: Bool) {
        m_renderer.get().setShouldDisableHDR(shouldDisable)
    }

    @cxx
    @implementation
    func setPlatformDynamicRangeLimit(_ platformDynamicRangeLimit: WebCore.PlatformDynamicRangeLimit) {
        m_renderer.get().setPlatformDynamicRangeLimit(platformDynamicRangeLimit)
    }

    @cxx
    @implementation
    func playerContentBoxRectChanged(_ newRect: WebCore.LayoutRect) {
        m_renderer.get().contentBoxRectChanged(newRect)
    }

    @cxx
    @implementation
    func setShouldMaintainAspectRatio(_ shouldMaintainAspectRatio: Bool) {
        m_renderer.get().setShouldMaintainAspectRatio(shouldMaintainAspectRatio)
    }

    @cxx
    @implementation
    func supportsLimitedMatroska() -> Bool {
        assert(WTF.isMainThread())
        return m_loadOptions.supportsLimitedMatroska
    }

    @cxx
    @implementation
    func isInFullscreenOrPictureInPictureChanged(_ isInFullscreenOrPictureInPicture: Bool) {
        assert(WTF.isMainThread())
        m_isInFullscreenOrPictureInPicture = isInFullscreenOrPictureInPicture
        m_renderer.get().isInFullscreenOrPictureInPictureChanged(isInFullscreenOrPictureInPicture)
    }

    @cxx
    @implementation
    func hostingContext() -> WebCore.HostingContext {
        assert(WTF.isMainThread())
        return m_renderer.get().hostingContext()
    }

    @cxx
    @implementation
    func setVideoLayerSizeFenced(_ size: WebCore.FloatSize, _ sendRightAnnotated: WebCore.MediaSourcePlayerMachSendRightArgument) {
        m_renderer.get().setVideoLayerSizeFenced(size, sendRightAnnotated)
    }

    #if WTF_PLATFORM_MAC
    @cxx
    @implementation
    func screenReservedChanged(_ reserved: Bool) {
        m_renderer.get().setScreenReserved(reserved)
    }
    #endif

    @cxx
    @implementation
    func supportsProgressMonitoring() -> Bool {
        assert(WTF.isMainThread())
        return Optional(fromCxx: m_loadOptions.supportsProgressMonitoringOverride) ?? false
    }
}

#endif // ENABLE_MEDIA_SOURCE
