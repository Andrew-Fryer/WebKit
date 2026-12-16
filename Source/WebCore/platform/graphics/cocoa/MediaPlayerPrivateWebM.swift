// Copyright (C) 2022-2025 Apple Inc. All rights reserved.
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
// THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS''
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
// THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS
// BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
// THE POSSIBILITY OF SUCH DAMAGE.

#if ENABLE_COCOA_WEBM_PLAYER

import CoreMedia
import WebCore_Private.Core.AudioTrackPrivateWebM
import WebCore_Private.Core.GraphicsContextSwiftBridge
import WebCore_Private.Core.MediaPlayerPrivateWebM
import WebCore_Private.Core.MediaSourceSwiftTypes

private func fourCCString(_ code: UInt32) -> Swift.String {
    let bytes = [
        UInt8(truncatingIfNeeded: code >> 24), UInt8(truncatingIfNeeded: code >> 16),
        UInt8(truncatingIfNeeded: code >> 8), UInt8(truncatingIfNeeded: code),
    ]
    return Swift.String(decoding: bytes, as: Unicode.UTF8.self)
}

private func unexpectedMediaTypeMessage(_ expected: UInt32, _ got: UInt32) -> Swift.String {
    "Expected sample of type '\(fourCCString(expected))', got '\(fourCCString(got))'. Bailing."
}

extension WebCore.MediaPlayerPrivateWebM {
    fileprivate func log(_ level: WTFLogLevel, _ method: Swift.String) {
        mediaSourceLogLine(self.logger(), self.logChannel(), level, "MediaPlayerPrivateWebM", self.logIdentifier(), method)
    }

    fileprivate func log(_ level: WTFLogLevel, _ method: Swift.String, _ message: @autoclosure () -> Swift.String) {
        mediaSourceLogLine(self.logger(), self.logChannel(), level, "MediaPlayerPrivateWebM", self.logIdentifier(), method, message)
    }

    private static func excludesWebMContainerTypes(_ player: WebCore.MediaPlayer) -> Bool {
        // FIXME: Remove the second spelling when WebKit no longer builds its Swift with Swift 6.4.
        #if compiler(>=6.2) && hasFeature(ImportUnsafeCxxMethodsAsAlwaysUnsafe)
        // Safety: the list is copied out while the caller holds the player.
        let allowedMediaContainerTypes = unsafe player.allowedMediaContainerTypes().pointee
        #else
        // Safety: the list is copied out while the caller holds the player.
        let allowedMediaContainerTypes = unsafe player.__allowedMediaContainerTypesUnsafe().pointee
        #endif
        guard let allowedTypes = Optional(fromCxx: allowedMediaContainerTypes) else {
            return false
        }
        for containerType in allowedTypes
        where equalLettersIgnoringASCIICase(containerType, "video/webm") || equalLettersIgnoringASCIICase(containerType, "audio/webm") {
            return false
        }
        return true
    }

    // MARK: loading
    @cxx
    @implementation
    func setPreload(_ preload: WebCore.MediaPlayerEnums.Preload) {
        assert(WTF.isMainThread())
        log(.Always, "setPreload", "- \(preload.rawValue)")
        if preload == exchangePreloadAtomic(preload) {
            return
        }
        doPreload()
    }

    @cxx
    @implementation
    func doPreload() {
        assert(WTF.isMainThread())
        if m_assetURL.isEmpty() || networkStateAtomic().rawValue >= WebCore.MediaPlayerEnums.NetworkState.FormatError.rawValue {
            log(.Info, "doPreload", "- hasURL = \(m_assetURL.isEmpty() ? 1 : 0) networkState = \(networkStateAtomic().rawValue)")
            return
        }
        guard let player = m_player.get().get() else {
            return
        }
        let mimeType = player.contentMIMEType()
        if mimeType.isEmpty() || !Self.mimeTypeInCache(mimeType) {
            log(.Error, "doPreload", "mime type = \(makeSwiftString(mimeType)) not supported")
            setNetworkState(.FormatError)
            return
        }
        if preloadAtomic().rawValue >= WebCore.MediaPlayerEnums.Preload.MetaData.rawValue && needsResourceClient() {
            if !createResourceClientIfNeeded() {
                log(.Error, "doPreload", "could not create resource client")
                setNetworkState(.NetworkError)
                setReadyState(.HaveNothing)
            } else {
                setNetworkState(.Loading)
            }
        }
        if preloadAtomic().rawValue > WebCore.MediaPlayerEnums.Preload.MetaData.rawValue {
            let weakThis = weakThisForSwift()
            ensureOnRunningQueue(
                WebCore.WebMPlayerTaskArgument(
                    consuming: .init {
                        guard let protectedThis = weakThis.get().get() else {
                            return
                        }
                        for entry in protectedThis.m_readyForMoreSamplesMap {
                            protectedThis.notifyClientWhenReadyForMoreSamples(entry.first)
                        }
                    }
                )
            )
        }
    }

    @cxx
    @implementation
    func needsResourceClient() -> Bool {
        assert(WTF.isMainThread())
        return m_resourceClient.get() == nil && m_needsResourceClient
    }

    @cxx
    @implementation
    func loadWebM(_ url: WTF.URL, _ supportsLimitedMatroska: Bool, _ preferences: WebCore.VideoRendererPreferences) {
        log(.Always, "load")
        setReadyState(.HaveNothing)
        guard let player = m_player.get().get() else {
            return
        }
        if Self.excludesWebMContainerTypes(player) {
            log(.Error, "load", "WebM is not an allowed container type")
            setNetworkState(.FormatError)
            return
        }
        m_assetURL = url
        if supportsLimitedMatroska {
            m_parser.get().allowLimitedMatroska()
        }
        var rendererPreferences = preferences
        rendererPreferences.add(.init(.PrefersDecompressionSession))
        m_renderer.get().setPreferences(rendererPreferences)

        let weakThis = weakThisForSwift()
        m_renderer.get()
            .notifyWhenErrorOccurs(
                consuming: .init { error in
                    WTF.ensureOnMainThread(
                        consuming: .init {
                            guard let protectedThis = weakThis.get().get() else {
                                return
                            }
                            if let player = protectedThis.m_player.get().get(), error == .IPCError {
                                protectedThis.setErroredAtomic(true)
                                player.reloadAndResumePlaybackIfNeeded()
                                return
                            }
                            protectedThis.errorOccurred()
                        }
                    )
                }
            )
        m_renderer.get()
            .notifyFirstFrameAvailable(
                consuming: .init {
                    WTF.ensureOnMainThread(
                        consuming: .init {
                            if let protectedThis = weakThis.get().get() {
                                protectedThis.setHasAvailableVideoFrame(true)
                            }
                        }
                    )
                }
            )
        m_renderer.get()
            .notifyWhenRequiresFlushToResume(
                consuming: .init {
                    guard let protectedThis = weakThis.get().get() else {
                        return
                    }
                    protectedThis.ensureOnRunningQueue(
                        WebCore.WebMPlayerTaskArgument(
                            consuming: .init {
                                if let protectedThis = weakThis.get().get() {
                                    protectedThis.setLayerRequiresFlush()
                                }
                            }
                        )
                    )
                }
            )
        m_renderer.get()
            .notifyRenderingModeChanged(
                consuming: .init {
                    WTF.ensureOnMainThread(
                        consuming: .init {
                            if let player = weakThis.get().get()?.m_player.get().get() {
                                player.renderingModeChanged()
                            }
                        }
                    )
                }
            )
        m_renderer.get()
            .notifySizeChanged(
                consuming: .init { _, size in
                    WTF.ensureOnMainThread(
                        consuming: .init {
                            if let protectedThis = weakThis.get().get() {
                                protectedThis.setNaturalSize(size)
                            }
                        }
                    )
                }
            )
        m_renderer.get()
            .notifyEffectiveRateChanged(
                consuming: .init { _ in
                    WTF.ensureOnMainThread(
                        consuming: .init {
                            if let protectedThis = weakThis.get().get() {
                                protectedThis.effectiveRateChanged()
                            }
                        }
                    )
                }
            )
        m_renderer.get().setPreferences(.init(.PrefersDecompressionSession))
        m_renderer.get()
            .notifyVideoLayerSizeChanged(
                consuming: .init { _, size in
                    WTF.ensureOnMainThread(
                        consuming: .init {
                            if let player = weakThis.get().get()?.m_player.get().get() {
                                player.videoLayerSizeDidChange(size)
                            }
                        }
                    )
                }
            )
        m_renderer.get().setVolume(Float(player.volume()))
        m_renderer.get().setMuted(player.muted())
        m_renderer.get().setPreservesPitchAndCorrectionAlgorithm(player.preservesPitch(), .init(player.pitchCorrectionAlgorithm()))
        #if HAVE_AUDIO_OUTPUT_DEVICE_UNIQUE_ID
        m_renderer.get().setOutputDeviceId(player.audioOutputDeviceIdOverride())
        #endif
        #if ENABLE_LINEAR_MEDIA_PLAYER
        m_renderer.get().setVideoTarget(player.videoTarget())
        #endif
        m_renderer.get().setPresentationSize(player.presentationSize())
        m_renderer.get().renderingCanBeAcceleratedChanged(player.renderingCanBeAccelerated())
        doPreload()
    }

    @cxx
    @implementation
    func createResourceClientIfNeeded() -> Bool {
        assert(WTF.isMainThread())
        log(.Always, "createResourceClientIfNeeded")
        assert(needsResourceClient())
        guard m_player.get().get() != nil else {
            return false
        }
        if m_contentReceived != 0 {
            if m_contentLength == 0 {
                return false
            }
            if m_contentLength <= m_contentReceived {
                m_needsResourceClient = false
                return true
            }
        }
        createWebMResourceClient(m_contentReceived != 0)
        return m_resourceClient.get() != nil
    }

    #if ENABLE_MEDIA_SOURCE
    @cxx
    @implementation
    func loadAsMediaSource() {
        log(.Error, "load", "tried to load as mediasource")
        setNetworkState(.FormatError)
    }
    #endif

    #if ENABLE_MEDIA_STREAM
    @cxx
    @implementation
    func load(_ stream: WebCore.MediaStreamPrivate) {
        assert(WTF.isMainThread())
        log(.Error, "load", "tried to load as mediastream")
        setNetworkState(.FormatError)
    }
    #endif

    // MARK: WebMResourceClientParent
    @cxx
    @implementation
    func dataLengthReceived(_ length: Int) {
        WTF.ensureOnMainThread(
            consuming: .init {
                self.m_contentLength = length
            }
        )
    }

    @cxx
    @implementation
    func loadFailedImpl(_ errorCode: Int32) {
        log(.Error, "loadFailed", "resource failed to load with code \(errorCode)")
        WTF.ensureOnMainThread(
            consuming: .init {
                self.setNetworkState(.NetworkError)
            }
        )
    }

    @cxx
    @implementation
    func loadFinished() {
        log(.Always, "loadFinished")
        ensureOnRunningQueue(
            WebCore.WebMPlayerTaskArgument(
                consuming: .init {
                    self.m_loadFinished = true
                    self.maybeFinishLoading()
                }
            )
        )
    }

    @cxx
    @implementation
    func cancelLoad() {
        assert(WTF.isMainThread())
        if let resourceClient = m_resourceClient.get() {
            resourceClient.stop()
            m_resourceClient = .init()
        }
    }

    @cxx
    @implementation
    func addSecurityOrigin(_ url: WTF.URL) {
        m_origins.addVoid(WebCore.SecurityOrigin.create(url))
    }

    // MARK: playback
    @cxx
    @implementation
    func prepareToPlay() {
        assert(WTF.isMainThread())
        log(.Always, "prepareToPlay")
        self.setPreload(.Auto)
    }

    @cxx
    @implementation
    func play() {
        assert(WTF.isMainThread())
        log(.Always, "play")
        playInternal(.init())
    }

    @cxx
    @implementation
    func pause() {
        assert(WTF.isMainThread())
        log(.Always, "pause")
        m_renderer.get().pause(nil)
    }

    @cxx
    @implementation
    func paused() -> Bool {
        m_renderer.get().paused()
    }

    @cxx
    @implementation
    func currentTime() -> WTF.MediaTime {
        m_renderer.get().currentTime()
    }

    @cxx
    @implementation
    func duration() -> WTF.MediaTime {
        assert(WTF.isMainThread())
        return m_durationMainThread
    }

    @cxx
    @implementation
    func rate() -> Double {
        assert(WTF.isMainThread())
        return m_rate
    }

    @cxx
    @implementation
    func playAtHostTime(_ hostTime: WTF.MonotonicTime) -> Bool {
        assert(WTF.isMainThread())
        log(.Always, "playAtHostTime")
        playInternal(.init(hostTime))
        return true
    }

    @cxx
    @implementation
    func pauseAtHostTime(_ hostTime: WTF.MonotonicTime) -> Bool {
        assert(WTF.isMainThread())
        log(.Always, "pauseAtHostTime")
        m_renderer.get().pause(WebCore.OptionalMonotonicTime(hostTime))
        return true
    }

    @cxx
    @implementation
    func audioOutputDeviceChanged() {
        assert(WTF.isMainThread())
        #if HAVE_AUDIO_OUTPUT_DEVICE_UNIQUE_ID
        if let player = m_player.get().get() {
            m_renderer.get().setOutputDeviceId(player.audioOutputDeviceId())
        }
        #endif
    }

    @cxx
    @implementation
    func timeIsProgressing() -> Bool {
        m_renderer.get().timeIsProgressing()
    }

    @cxx
    @implementation
    func setPageIsVisible(_ visible: Bool) {
        assert(WTF.isMainThread())
        if m_visible == visible {
            return
        }
        log(.Always, "setPageIsVisible", "\(visible)")
        m_visible = visible
        m_renderer.get().setIsVisible(visible)
        #if HAVE_SPATIAL_TRACKING_LABEL
        updateSpatialTrackingLabel()
        #endif
    }

    @cxx
    @implementation
    func durationOnRunningQueue() -> WTF.MediaTime {
        assert(m_runningQueue.get().isCurrent())
        return m_duration
    }

    @cxx
    @implementation
    func naturalSize() -> WebCore.FloatSize {
        assert(WTF.isMainThread())
        return m_naturalSize
    }

    @cxx
    @implementation
    func hasAvailableVideoFrame() -> Bool {
        assert(WTF.isMainThread())
        return m_hasAvailableVideoFrame
    }

    @cxx
    @implementation
    func seeking() -> Bool {
        hasPendingSeekAtomic() || seekingAtomic()
    }

    @cxx
    @implementation
    func shouldBePlaying() -> Bool {
        !m_renderer.get().paused() && !seeking()
    }

    @cxx
    @implementation
    func setRateDouble(_ rate: Double) {
        assert(WTF.isMainThread())
        if rate == m_rate {
            return
        }
        m_rate = rate < 0 ? 0 : rate
        m_renderer.get().setRate(m_rate)
        m_player.get().get()?.rateChanged()
    }

    @cxx
    @implementation
    func effectiveRate() -> Double {
        m_renderer.get().effectiveRate()
    }

    @cxx
    @implementation
    func setVolume(_ volume: Float) {
        assert(WTF.isMainThread())
        m_renderer.get().setVolume(volume)
    }

    @cxx
    @implementation
    func setMuted(_ muted: Bool) {
        assert(WTF.isMainThread())
        m_renderer.get().setMuted(muted)
    }

    @cxx
    @implementation
    func playInternal(_ hostTime: WebCore.OptionalMonotonicTime) {
        assert(WTF.isMainThread())
        log(.Always, "playInternal")
        let weakThis = weakThisForSwift()
        ensureOnRunningQueue(
            WebCore.WebMPlayerTaskArgument(
                consuming: .init {
                    guard let protectedThis = weakThis.get().get() else {
                        return
                    }
                    protectedThis.flushVideoIfNeeded()
                    protectedThis.m_renderer.get().play(hostTime)
                    if !protectedThis.shouldBePlaying() {
                        return
                    }
                    if protectedThis.currentTime().isGreaterOrEqual(to: protectedThis.durationOnRunningQueue()) {
                        WTF.ensureOnMainThread(
                            consuming: .init {
                                if let protectedThis = weakThis.get().get() {
                                    protectedThis.seekToTarget(WebCore.SeekTarget.zero())
                                }
                            }
                        )
                    }
                }
            )
        )
    }

    @cxx
    @implementation
    func performTaskAtTime(_ task: WebCore.WebMPlayerTimeTaskArgument, _ time: WTF.MediaTime) -> Bool {
        assert(WTF.isMainThread())
        log(.Always, "performTaskAtTime", time.logJSONString)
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
    func ensureOnRunningQueue(_ function: WebCore.WebMPlayerTaskArgument) {
        if m_runningQueue.get().isCurrent() {
            function.take()()
        } else {
            m_runningQueue.get().dispatch(consuming: function.take())
        }
    }

    @cxx
    @implementation
    func setDuration(_ duration: WTF.MediaTime) {
        assert(m_runningQueue.get().isCurrent())
        if duration == m_duration {
            return
        }
        disconnectStallRequestIfNeeded()
        m_duration = duration
        durationReachedActionIfNeeded()
        let durationCopy = m_duration
        let weakThis = weakThisForSwift()
        WTF.ensureOnMainThread(
            consuming: .init {
                guard let protectedThis = weakThis.get().get() else {
                    return
                }
                protectedThis.m_durationMainThread = durationCopy
                protectedThis.m_player.get().get()?.durationChanged()
            }
        )
        if readyStateAtomic().rawValue < WebCore.MediaPlayerEnums.ReadyState.HaveMetadata.rawValue {
            return
        }
        monitorReadyState()
    }

    // MARK: buffered ranges and loading progress
    @cxx
    @implementation
    func setBufferedRanges(_ timeRanges: WebCore.PlatformTimeRanges) {
        assert(m_runningQueue.get().isCurrent())
        if m_buffered == timeRanges {
            return
        }
        m_buffered = timeRanges
        let bufferedCopy = m_buffered
        let weakThis = weakThisForSwift()
        WTF.ensureOnMainThread(
            consuming: .init {
                guard let protectedThis = weakThis.get().get() else {
                    return
                }
                protectedThis.m_bufferedMainThread = bufferedCopy
                if let player = protectedThis.m_player.get().get() {
                    player.bufferedTimeRangesChanged()
                    player.seekableTimeRangesChanged()
                }
            }
        )
        monitorReadyState()
    }

    @cxx
    @implementation
    func setLoadingProgresssed(_ loadingProgressed: Bool) {
        log(.Info, "setLoadingProgresssed", "\(loadingProgressed)")
        setLoadingProgressedAtomic(loadingProgressed)
    }

    @cxx
    @implementation
    func didLoadingProgress() -> Bool {
        assert(WTF.isMainThread())
        return exchangeLoadingProgressedAtomic(false)
    }

    // MARK: state setters
    @cxx
    @implementation
    func setNaturalSize(_ size: WebCore.FloatSize) {
        assert(WTF.isMainThread())
        let oldSize = m_naturalSize
        m_naturalSize = size
        if !(oldSize == m_naturalSize) {
            log(.Info, "setNaturalSize", "was \(oldSize.logJSONString), is \(size.logJSONString)")
            m_player.get().get()?.sizeChanged()
        }
    }

    @cxx
    @implementation
    func effectiveRateChanged() {
        assert(WTF.isMainThread())
        log(.Always, "effectiveRateChanged", "\(self.effectiveRate())")
        m_player.get().get()?.rateChanged()
    }

    @cxx
    @implementation
    func setHasAudio(_ hasAudio: Bool) {
        assert(m_runningQueue.get().isCurrent())
        if hasAudio == hasAudioAtomic() {
            return
        }
        setHasAudioAtomic(hasAudio)
        characteristicsChanged()
    }

    @cxx
    @implementation
    func setHasVideo(_ hasVideo: Bool) {
        assert(m_runningQueue.get().isCurrent())
        if hasVideo == hasVideoAtomic() {
            return
        }
        setHasVideoAtomic(hasVideo)
        characteristicsChanged()
    }

    @cxx
    @implementation
    func setHasAvailableVideoFrame(_ hasAvailableVideoFrame: Bool) {
        assert(WTF.isMainThread())
        if m_hasAvailableVideoFrame == hasAvailableVideoFrame {
            return
        }
        log(.Always, "setHasAvailableVideoFrame", "\(hasAvailableVideoFrame)")
        m_hasAvailableVideoFrame = hasAvailableVideoFrame
        if !m_hasAvailableVideoFrame {
            return
        }
        m_player.get().get()?.firstVideoFrameAvailable()
        if readyStateAtomic().rawValue <= WebCore.MediaPlayerEnums.ReadyState.HaveMetadata.rawValue {
            setReadyState(.HaveCurrentData)
            return
        }
        if !m_readyStateIsWaitingForAvailableFrame {
            return
        }
        m_readyStateIsWaitingForAvailableFrame = false
        m_player.get().get()?.readyStateChanged()
    }

    @cxx
    @implementation
    func setNetworkState(_ state: WebCore.MediaPlayerEnums.NetworkState) {
        if state == networkStateAtomic() {
            return
        }
        log(.Always, "setNetworkState", makeSwiftString(WebCore.convertEnumerationToString(state)))
        setNetworkStateAtomic(state)
        let weakThis = weakThisForSwift()
        WTF.ensureOnMainThread(
            consuming: .init {
                if let player = weakThis.get().get()?.m_player.get().get() {
                    player.networkStateChanged()
                }
            }
        )
    }

    @cxx
    @implementation
    func setReadyState(_ state: WebCore.MediaPlayerEnums.ReadyState) {
        assert(WTF.isMainThread())
        if state == readyStateAtomic() {
            return
        }
        setReadyStateAtomic(state)
        let waitingOnAvailableFrame =
            readyStateAtomic().rawValue >= WebCore.MediaPlayerEnums.ReadyState.HaveCurrentData.rawValue && hasVideoAtomic()
            && !m_hasAvailableVideoFrame
        let name = makeSwiftString(WebCore.convertEnumerationToString(state))
        log(.Always, "setReadyState", "\(name) waitingOnAvailableVideoFrame: \(waitingOnAvailableFrame)")
        m_readyStateIsWaitingForAvailableFrame = waitingOnAvailableFrame
        if waitingOnAvailableFrame {
            return
        }
        m_player.get().get()?.readyStateChanged()
    }

    @cxx
    @implementation
    func characteristicsChanged() {
        let weakThis = weakThisForSwift()
        WTF.ensureOnMainThread(
            consuming: .init {
                if let player = weakThis.get().get()?.m_player.get().get() {
                    player.characteristicChanged()
                }
            }
        )
    }

    @cxx
    @implementation
    func errorOccurred() {
        setErroredAtomic(true)
        setNetworkState(.DecodeError)
        let weakThis = weakThisForSwift()
        WTF.ensureOnMainThread(
            consuming: .init {
                if let protectedThis = weakThis.get().get() {
                    protectedThis.setReadyState(.HaveNothing)
                }
            }
        )
    }

    @cxx
    @implementation
    func setPreservesPitch(_ preservesPitch: Bool) {
        assert(WTF.isMainThread())
        log(.Always, "setPreservesPitch", "\(preservesPitch)")
        if let player = m_player.get().get() {
            m_renderer.get().setPreservesPitchAndCorrectionAlgorithm(preservesPitch, .init(player.pitchCorrectionAlgorithm()))
        }
    }

    @cxx
    @implementation
    func setPresentationSize(_ newSize: WebCore.IntSize) {
        assert(WTF.isMainThread())
        m_renderer.get().setPresentationSize(newSize)
    }

    @cxx
    @implementation
    func acceleratedRenderingStateChanged() {
        assert(WTF.isMainThread())
        m_renderer.get().renderingCanBeAcceleratedChanged(m_player.get().get()?.renderingCanBeAccelerated() ?? false)
    }

    @cxx
    @implementation
    func setVideoFullscreenFrame(_ frame: WebCore.FloatRect) {
        assert(WTF.isMainThread())
        m_renderer.get().setVideoFullscreenFrame(frame)
    }

    @cxx
    @implementation
    func syncTextTrackBounds() {
        assert(WTF.isMainThread())
        m_renderer.get().syncTextTrackBounds()
    }

    // MARK: samples and tracks
    @cxx
    @implementation
    func isReadyForMoreSamples(_ trackId: UInt64) -> Bool {
        assert(m_runningQueue.get().isCurrent())
        guard let trackIdentifier = Optional(fromCxx: findTrackIdentifier(trackId)) else {
            return false
        }
        return m_renderer.get().isReadyForMoreSamples(trackIdentifier)
    }

    @cxx
    @implementation
    func didBecomeReadyForMoreSamples(_ trackId: UInt64) {
        assert(m_runningQueue.get().isCurrent())
        log(.Info, "didBecomeReadyForMoreSamples", "\(trackId)")
        setRequestReadyForMoreSamples(trackId, false)
        provideMediaData(trackId)
    }

    @cxx
    @implementation
    func appendCompleted(_ success: Bool) {
        assert(m_runningQueue.get().isCurrent())
        assert(m_pendingAppends > 0)
        m_pendingAppends &-= 1
        log(.Info, "appendCompleted", "pending appends = \(m_pendingAppends) success = \(success)")
        setLoadingProgresssed(true)
        setErroredAtomic(erroredAtomic() || !success)
        if !erroredAtomic() {
            updateBufferedFromTrackBuffers(m_loadFinished && m_pendingAppends == 0)
        }
        resolveWaitForTimeBufferedPromiseIfPossible()
        maybeFinishLoading()
    }

    @cxx
    @implementation
    func maybeFinishLoading() {
        assert(m_runningQueue.get().isCurrent())
        if m_loadFinished && m_pendingAppends == 0 {
            if !hasVideoAtomic() && !hasAudioAtomic() {
                log(.Error, "maybeFinishLoading", "could not load audio or video tracks")
                setNetworkState(.FormatError)
                let weakThis = weakThisForSwift()
                WTF.ensureOnMainThread(
                    consuming: .init {
                        if let protectedThis = weakThis.get().get() {
                            protectedThis.setReadyState(.HaveNothing)
                        }
                    }
                )
                return
            }
            if erroredAtomic() {
                log(.Error, "maybeFinishLoading", "parsing error")
                setNetworkState(
                    readyStateAtomic().rawValue >= WebCore.MediaPlayerEnums.ReadyState.HaveMetadata.rawValue ? .DecodeError : .FormatError
                )
                return
            }
            setNetworkState(.Idle)
            updateDurationFromTrackBuffers()
        }
    }

    @cxx
    @implementation
    func trackDidChangeSelected(_ track: WebCore.VideoTrackPrivate, _ selected: Bool) {
        assert(m_runningQueue.get().isCurrent())
        let trackId = track.id()
        if !hasTrackBuffer(trackId) {
            return
        }
        log(.Always, "trackDidChangeSelected", "video trackID = \(trackId), selected = \(selected)")
        if selected {
            guard let trackIdentifier = Optional(fromCxx: m_renderer.get().addTrack(.Video)) else {
                log(.Error, "trackDidChangeSelected", "failed to add video track")
                errorOccurred()
                return
            }
            m_enabledVideoTrackID = .init(trackId)
            setReadyForMoreSamples(trackId, true)
            setTrackIdentifier(trackId, trackIdentifier)
            return
        }
        if !isEnabledVideoTrackID(trackId) {
            return
        }
        m_enabledVideoTrackID = .init()
        m_renderer.get().removeTrack(trackIdentifierFor(trackId))
        eraseTrackIdentifier(trackId)
        eraseReadyForMoreSamples(trackId)
    }

    @cxx
    @implementation
    func trackDidChangeEnabled(_ track: WebCore.AudioTrackPrivate, _ enabled: Bool) {
        assert(m_runningQueue.get().isCurrent())
        let trackId = track.id()
        if !hasTrackBuffer(trackId) {
            return
        }
        log(.Always, "trackDidChangeEnabled", "audio trackID = \(trackId), enabled = \(enabled)")
        if enabled {
            guard let trackIdentifier = Optional(fromCxx: m_renderer.get().addTrack(.Audio)) else {
                log(.Error, "trackDidChangeEnabled", "failed to add audio track")
                errorOccurred()
                return
            }
            setTrackIdentifier(trackId, trackIdentifier)
            if !erroredAtomic() {
                setReadyForMoreSamples(trackId, true)
                characteristicsChanged()
            }
            let weakThis = weakThisForSwift()
            m_renderer.get()
                .notifyTrackNeedsReenqueuing(
                    trackIdentifier,
                    consuming: .init { _, _ in
                        guard let protectedThis = weakThis.get().get() else {
                            return
                        }
                        protectedThis.ensureOnRunningQueue(
                            WebCore.WebMPlayerTaskArgument(
                                consuming: .init {
                                    if let protectedThis = weakThis.get().get() {
                                        protectedThis.reenqueSamples(trackId, .No)
                                    }
                                }
                            )
                        )
                    }
                )
            return
        }
        guard let trackIdentifier = Optional(fromCxx: maybeTrackIdentifierFor(trackId)) else {
            return
        }
        m_renderer.get().removeTrack(trackIdentifier)
        eraseTrackIdentifier(trackId)
        eraseReadyForMoreSamples(trackId)
    }

    @cxx
    @implementation
    func flushVideoIfNeeded() {
        assert(m_runningQueue.get().isCurrent())
        log(.Always, "flushVideoIfNeeded", "layerRequiresFlush: \(m_layerRequiresFlush)")
        if !m_layerRequiresFlush {
            return
        }
        m_layerRequiresFlush = false
        if let enabledVideoTrackID = Optional(fromCxx: m_enabledVideoTrackID) {
            reenqueSamples(enabledVideoTrackID, .Yes)
        }
    }

    @cxx
    @implementation
    func clearTracks() {
        let weakThis = weakThisForSwift()
        for videoTrack in m_videoTracks {
            guard let track = videoTrack.get() else {
                preconditionFailure("clearTracks: a null video track")
            }
            track.setSelectedChangedCallback(consuming: .init())
            WTF.ensureOnMainThread(
                consuming: .init {
                    if let player = weakThis.get().get()?.m_player.get().get() {
                        player.removeVideoTrack(track)
                    }
                }
            )
        }
        m_videoTracks.clear()
        setVideoFrameHasAlphaAtomic(false)
        for audioTrack in m_audioTracks {
            guard let track = audioTrack.get() else {
                preconditionFailure("clearTracks: a null audio track")
            }
            track.setEnabledChangedCallback(consuming: .init())
            WTF.ensureOnMainThread(
                consuming: .init {
                    if let player = weakThis.get().get()?.m_player.get().get() {
                        player.removeAudioTrack(track)
                    }
                }
            )
        }
        m_audioTracks.clear()
    }

    @cxx
    @implementation
    func isEnabledVideoTrackID(_ trackID: UInt64) -> Bool {
        assert(m_runningQueue.get().isCurrent())
        if let enabledVideoTrackID = Optional(fromCxx: m_enabledVideoTrackID) {
            return enabledVideoTrackID == trackID
        }
        return false
    }

    @cxx
    @implementation
    func setLayerRequiresFlush() {
        assert(m_runningQueue.get().isCurrent())
        log(.Always, "setLayerRequiresFlush")
        m_layerRequiresFlush = true
        #if WTF_PLATFORM_IOS_FAMILY
        if !m_applicationIsActive {
            return
        }
        #endif
        flushVideoIfNeeded()
    }

    // If we have data up to 3s ahead, we can assume that we can play without interruption.
    private static let haveEnoughDataThreshold = 3.0

    @cxx
    @implementation
    func monitorReadyState() {
        assert(m_runningQueue.get().isCurrent())
        if m_buffered.length() == 0 {
            return
        }
        let currentTime = self.currentTime()
        let aheadTime = WTF.MediaTime.minimum(
            durationOnRunningQueue(),
            currentTime + WTF.MediaTime.createWithDouble(Self.haveEnoughDataThreshold)
        )
        let neededBufferedRange = WebCore.PlatformTimeRanges(currentTime, WTF.MediaTime.maximum(currentTime, aheadTime))
        let newState: WebCore.MediaPlayerEnums.ReadyState =
            m_buffered.containWithEpsilon(neededBufferedRange, timeFudgeFactor()) ? .HaveEnoughData : .HaveFutureData
        let weakThis = weakThisForSwift()
        WTF.ensureOnMainThread(
            consuming: .init {
                if let protectedThis = weakThis.get().get() {
                    protectedThis.setReadyState(newState)
                }
            }
        )
    }

    // FIXME: (rdar://193738426) Swift imports a lifetimebound reference to a member only as an unsafe pointer, so these copy TrackBuffer's buffered() and highestPresentationTimestamp() out.
    private static func bufferedRanges(of trackBuffer: WebCore.TrackBuffer) -> WebCore.PlatformTimeRanges {
        // FIXME: Remove the second spelling when WebKit no longer builds its Swift with Swift 6.4.
        #if compiler(>=6.2) && hasFeature(ImportUnsafeCxxMethodsAsAlwaysUnsafe)
        // Safety: copied out while the caller holds the track buffer.
        unsafe trackBuffer.buffered().pointee
        #else
        // Safety: copied out while the caller holds the track buffer.
        unsafe trackBuffer.__bufferedUnsafe().pointee
        #endif
    }

    private static func highestPresentationTimestamp(of trackBuffer: WebCore.TrackBuffer) -> WTF.MediaTime {
        // FIXME: Remove the second spelling when WebKit no longer builds its Swift with Swift 6.4.
        #if compiler(>=6.2) && hasFeature(ImportUnsafeCxxMethodsAsAlwaysUnsafe)
        // Safety: copied out while the caller holds the track buffer.
        unsafe trackBuffer.highestPresentationTimestamp().pointee
        #else
        // Safety: copied out while the caller holds the track buffer.
        unsafe trackBuffer.__highestPresentationTimestampUnsafe().pointee
        #endif
    }

    @cxx
    @implementation
    func enqueueSample(_ sample: WebCore.WebMPlayerSampleArgument, _ trackId: UInt64) {
        assert(m_runningQueue.get().isCurrent())
        let sample = sample.take()
        log(.Debug, "enqueueSample", "track ID = \(trackId), sample = \(sample.get().logJSONString)")
        let mediaType = Optional(fromCxx: Self.sampleMediaType(sample))
        assert(mediaType != nil)
        guard let mediaType else {
            log(.Error, "enqueueSample", "Received sample with a null formatDescription. Bailing.")
            return
        }
        if isEnabledVideoTrackID(trackId) {
            // AVSampleBufferDisplayLayer will throw an un-documented exception if passed a sample
            // whose media type is not kCMMediaType_Video. This condition is exceptional; we should
            // never enqueue a non-video sample in a AVSampleBufferDisplayLayer.
            assert(mediaType == kCMMediaType_Video)
            if mediaType != kCMMediaType_Video {
                log(.Error, "enqueueSample", unexpectedMediaTypeMessage(kCMMediaType_Video, mediaType))
                return
            }
            m_renderer.get().enqueueSample(trackIdentifierFor(trackId), consuming: consume sample, nil)
            return
        }
        // AVSampleBufferAudioRenderer will throw an un-documented exception if passed a sample
        // whose media type is not kCMMediaType_Audio. This condition is exceptional; we should
        // never enqueue a non-video sample in a AVSampleBufferAudioRenderer.
        assert(mediaType == kCMMediaType_Audio)
        if mediaType != kCMMediaType_Audio {
            log(.Error, "enqueueSample", unexpectedMediaTypeMessage(kCMMediaType_Audio, mediaType))
            return
        }
        if readyStateAtomic().rawValue < WebCore.MediaPlayerEnums.ReadyState.HaveEnoughData.rawValue
            && Optional(fromCxx: m_enabledVideoTrackID) == nil
        {
            let weakThis = weakThisForSwift()
            WTF.ensureOnMainThread(
                consuming: .init {
                    if let protectedThis = weakThis.get().get() {
                        protectedThis.setReadyState(.HaveEnoughData)
                    }
                }
            )
        }
        m_renderer.get().enqueueSample(trackIdentifierFor(trackId), consuming: consume sample, nil)
    }

    @cxx
    @implementation
    func reenqueSamples(_ trackId: UInt64, _ needsFlush: WebCore.MediaPlayerPrivateWebM.NeedsFlush) {
        assert(m_runningQueue.get().isCurrent())
        guard let trackBuffer = trackBufferFor(trackId) else {
            return
        }
        trackBuffer.setNeedsReenqueueing(true)
        reenqueueMediaForTime(trackBuffer, trackId, self.currentTime(), needsFlush)
    }

    @cxx
    @implementation
    func reenqueueMediaForTime(_ time: WTF.MediaTime) {
        assert(m_runningQueue.get().isCurrent())
        for entry in m_trackBufferMap {
            reenqueueMediaForTime(entry.second.get(), entry.first, time, .Yes)
        }
    }

    @cxx
    @implementation
    func provideMediaData(_ trackId: UInt64) {
        assert(m_runningQueue.get().isCurrent())
        if let trackBuffer = trackBufferFor(trackId) {
            provideMediaData(trackBuffer, trackId)
        }
    }

    @cxx
    @implementation
    func provideMediaData(_ trackBuffer: WebCore.TrackBuffer, _ trackId: UInt64) {
        assert(m_runningQueue.get().isCurrent())
        if erroredAtomic() {
            return
        }

        if trackBuffer.needsReenqueueing() {
            return
        }
        if isEnabledVideoTrackID(trackId) && m_layerRequiresFlush {
            return
        }

        var enqueuedSamples = 0

        while true {
            if !isReadyForMoreSamples(trackId) {
                log(.Debug, "provideMediaData", "bailing early, track id \(trackId) is not ready for more data")
                notifyClientWhenReadyForMoreSamples(trackId)
                break
            }

            guard enqueueNextSample(trackBuffer, trackId) else {
                break
            }
            enqueuedSamples += 1
        }

        log(.Debug, "provideMediaData", "enqueued \(enqueuedSamples) samples, \(trackBuffer.remainingSamples()) remaining")
    }

    @cxx
    @implementation
    func reenqueueMediaForTime(
        _ trackBuffer: WebCore.TrackBuffer,
        _ trackId: UInt64,
        _ time: WTF.MediaTime,
        _ needsFlush: WebCore.MediaPlayerPrivateWebM.NeedsFlush
    ) {
        assert(m_runningQueue.get().isCurrent())

        guard let trackIdentifier = Optional(fromCxx: maybeTrackIdentifierFor(trackId)) else {
            return // Track not selected.
        }

        if needsFlush == .Yes {
            m_renderer.get().flushTrack(trackIdentifier)
        }

        if trackBuffer.reenqueueMediaForTime(time, m_loadFinished) {
            provideMediaData(trackBuffer, trackId)
        }
    }

    @cxx
    @implementation
    func updateBufferedFromTrackBuffers(_ ended: Bool) {
        assert(m_runningQueue.get().isCurrent())
        var highestEndTime = WTF.MediaTime.negativeInfinite
        for entry in m_trackBufferMap {
            let trackBuffer = entry.second.get()
            if trackBuffer.bufferedLength() == 0 {
                continue
            }
            highestEndTime = WTF.MediaTime.maximum(highestEndTime, trackBuffer.maximumBufferedTime())
        }
        // NOTE: Short circuit the following if none of the TrackBuffers have buffered ranges to avoid generating
        // a single range of {0, 0}.
        if highestEndTime.isNegativeInfinite() {
            setBufferedRanges(WebCore.PlatformTimeRanges())
            return
        }
        var intersectionRanges = WebCore.PlatformTimeRanges(WTF.MediaTime.zero, highestEndTime)
        for entry in m_trackBufferMap {
            let trackBuffer = entry.second.get()
            if trackBuffer.bufferedLength() == 0 {
                continue
            }
            var trackRanges = Self.bufferedRanges(of: trackBuffer)
            if ended {
                trackRanges.add(trackRanges.maximumBufferedTime(), highestEndTime, .None)
            }
            intersectionRanges.intersectWith(trackRanges)
        }
        setBufferedRanges(intersectionRanges)
    }

    @cxx
    @implementation
    func updateDurationFromTrackBuffers() {
        assert(m_runningQueue.get().isCurrent())
        assert(m_loadFinished)
        var highestEndTime = WTF.MediaTime.zero
        for entry in m_trackBufferMap {
            let trackBuffer = entry.second.get()
            let highestPresentationTimestamp = Self.highestPresentationTimestamp(of: trackBuffer)
            if !Bool(fromCxx: highestPresentationTimestamp) {
                continue
            }
            highestEndTime = WTF.MediaTime.maximum(highestEndTime, highestPresentationTimestamp)
        }
        setDuration(highestEndTime)
    }

    @cxx
    @implementation
    func didParseInitializationData(_ segment: WebCore.WebMPlayerInitializationSegmentArgument) {
        assert(m_runningQueue.get().isCurrent())
        let segment = segment.take()
        log(.Always, "didParseInitializationData")
        let weakThis = weakThisForSwift()
        if preloadAtomic() == .MetaData && !m_loadFinished {
            WTF.ensureOnMainThread(
                consuming: .init {
                    if let protectedThis = weakThis.get().get() {
                        protectedThis.cancelLoad()
                    }
                }
            )
        }
        clearTracks()
        for videoTrackInfo in segment.videoTracks {
            // Safety: segment comes only from m_parser, whose video tracks are all VideoTrackPrivateWebM (SourceBufferParserWebM.cpp:514);
            // a null track stays null and is skipped, as C++ tested it; unchecked as in C++: MediaPlayerPrivateWebM.mm:1520.
            guard let track = unsafe Self.webMVideoTrack(videoTrackInfo.track).get() else {
                continue
            }
            #if WTF_PLATFORM_IOS_FAMILY
            if shouldCheckHardwareSupport() {
                guard let description = videoTrackInfo.description.get() else {
                    preconditionFailure("a video track has no media description")
                }
                if description.codec() == "vp8" || (description.codec() == "vp9" && !vp9HardwareDecoderAvailable()) {
                    setErroredAtomic(true)
                    return
                }
            }
            #endif
            addTrackBuffer(track.id(), WebCore.WebMPlayerMediaDescriptionArgument(consuming: videoTrackInfo.description))
            let selectedChangedCallback: VideoTrackSelectedChangedBlock = { track, selected in
                guard let protectedThis = weakThis.get().get() else {
                    return
                }
                if !protectedThis.processingInitializationSegmentAtomic() {
                    protectedThis.ensureOnRunningQueue(
                        WebCore.WebMPlayerTaskArgument(
                            consuming: .init {
                                if let protectedThis = weakThis.get().get() {
                                    protectedThis.trackDidChangeSelected(track, selected)
                                }
                            }
                        )
                    )
                    return
                }
            }
            track.setSelectedChangedCallback(consuming: WebCore.videoTrackSelectedChangedCallback(selectedChangedCallback))
            if m_videoTracks.isEmpty() {
                let size = WebCore.FloatSize(Float(track.width()), Float(track.height()))
                WTF.ensureOnMainThread(
                    consuming: .init {
                        if let protectedThis = weakThis.get().get() {
                            protectedThis.setNaturalSize(size)
                        }
                    }
                )
                track.setSelected(true)
                setVideoFrameHasAlphaAtomic(track.hasAlpha())
            }
            m_videoTracks.append(consuming: .init(track))
            WTF.ensureOnMainThread(
                consuming: .init {
                    if let player = weakThis.get().get()?.m_player.get().get() {
                        player.addVideoTrack(track)
                    }
                }
            )
        }
        for audioTrackInfo in segment.audioTracks {
            // Safety: segment comes only from m_parser, whose audio tracks are all AudioTrackPrivateWebM (SourceBufferParserWebM.cpp:523);
            // a null track stays null and is skipped, as C++ tested it; unchecked as in C++: MediaPlayerPrivateWebM.mm:1566.
            guard let track = unsafe Self.webMAudioTrack(audioTrackInfo.track).get() else {
                continue
            }
            addTrackBuffer(track.id(), WebCore.WebMPlayerMediaDescriptionArgument(consuming: audioTrackInfo.description))
            let enabledChangedCallback: AudioTrackEnabledChangedBlock = { track, enabled in
                guard let protectedThis = weakThis.get().get() else {
                    return
                }
                if !protectedThis.processingInitializationSegmentAtomic() {
                    protectedThis.ensureOnRunningQueue(
                        WebCore.WebMPlayerTaskArgument(
                            consuming: .init {
                                if let protectedThis = weakThis.get().get() {
                                    protectedThis.trackDidChangeEnabled(track, enabled)
                                }
                            }
                        )
                    )
                    return
                }
            }
            track.setEnabledChangedCallback(consuming: WebCore.audioTrackEnabledChangedCallback(enabledChangedCallback))
            if m_audioTracks.isEmpty() {
                track.setEnabled(true)
            }
            m_audioTracks.append(consuming: .init(track))
            WTF.ensureOnMainThread(
                consuming: .init {
                    if let player = weakThis.get().get()?.m_player.get().get() {
                        player.addAudioTrack(track)
                    }
                }
            )
        }
        if segment.duration.isValid() {
            setDuration(segment.duration)
        }
        WTF.ensureOnMainThread(
            consuming: .init {
                if let protectedThis = weakThis.get().get() {
                    protectedThis.setReadyState(.HaveMetadata)
                }
            }
        )
    }

    @cxx
    @implementation
    func didProvideMediaDataForTrackId(_ sample: WebCore.WebMPlayerSampleAVFObjCArgument, _ trackId: UInt64) {
        assert(m_runningQueue.get().isCurrent())
        let sampleRef = sample.take()
        let sample = sampleRef.get()
        guard let trackBuffer = trackBufferFor(trackId) else {
            return
        }
        // WebM MediaRecorder may generate consecutive audio packets with identical (DTS, PTS).
        // We disambiguate with 1 micro second bumps.
        var presentationTime = sample.presentationTime()
        var decodeTime = sample.decodeTime()
        while Self.hasSampleWithDecodeKey(trackBuffer, decodeTime, presentationTime) {
            let bump = WTF.MediaTime(1, 1_000_000, UInt8(WTF.MediaTime.Valid))
            let bumpedPTS = sample.presentationTime() + bump
            let bumpedDTS = sample.decodeTime() + bump
            sample.setTimestamps(bumpedPTS, bumpedDTS)
            presentationTime = bumpedPTS
            decodeTime = bumpedDTS
        }
        trackBuffer.addSample(sample)
        // appendCompleted() fires only once per network buffer, so if the file is delivered in large
        // chunks (or a single chunk), the seek promise would not be checked until all samples in that
        // chunk are demuxed. Instead, check eagerly here: if this track's buffered range now covers
        // the seek time, recompute the full intersection and potentially resolve the promise early.
        if hasWaitForTimeBufferedPromise() && Self.bufferedRanges(of: trackBuffer).containWithEpsilon(m_lastSeekTime, timeFudgeFactor()) {
            updateBufferedFromTrackBuffers(false)
            resolveWaitForTimeBufferedPromiseIfPossible()
        }
        if preloadAtomic().rawValue <= WebCore.MediaPlayerEnums.Preload.MetaData.rawValue {
            setReadyForMoreSamples(trackId, true)
            return
        }
        if seeking() || m_layerRequiresFlush {
            return
        }
        notifyClientWhenReadyForMoreSamples(trackId)
    }

    @cxx
    @implementation
    func addTrackBuffer(_ trackId: UInt64, _ description: WebCore.WebMPlayerMediaDescriptionArgument) {
        assert(m_runningQueue.get().isCurrent())
        assert(!hasTrackBuffer(trackId))
        let description = description.take()
        guard let mediaDescription = description.get() else {
            preconditionFailure("addTrackBuffer called without a media description")
        }
        setHasAudio(hasAudioAtomic() || mediaDescription.isAudio())
        setHasVideo(hasVideoAtomic() || mediaDescription.isVideo())
        emplaceTrackBuffer(trackId, description)
        setRequestReadyForMoreSamples(trackId, false)
    }

    @cxx
    @implementation
    func trackIdentifierFor(_ trackID: UInt64) -> WebCore.WebMPlayerTrackIdentifier {
        assert(m_runningQueue.get().isCurrent())
        guard let trackIdentifier = Optional(fromCxx: findTrackIdentifier(trackID)) else {
            preconditionFailure("no renderer track for the track ID")
        }
        return trackIdentifier
    }

    @cxx
    @implementation
    func maybeTrackIdentifierFor(_ trackID: UInt64) -> WebCore.WebMPlayerOptionalTrackIdentifier {
        assert(m_runningQueue.get().isCurrent())
        return findTrackIdentifier(trackID)
    }

    // MARK: frames and layers
    @cxx
    @implementation
    func updateLastVideoFrame() -> Bool {
        assert(WTF.isMainThread())
        let currentVideoFrame = m_renderer.get().currentVideoFrame()
        guard let videoFrame = currentVideoFrame.get() else {
            return false
        }
        log(
            .Info,
            "updateLastVideoFrame",
            "displayed pixelbuffer copied for time \(videoFrame.presentationTime().logJSONString)"
        )
        m_lastVideoFrame = currentVideoFrame
        return true
    }

    @cxx
    @implementation
    func updateLastImage() -> Bool {
        assert(WTF.isMainThread())
        if m_isGatheringVideoFrameMetadata {
            let metrics = Optional(fromCxx: m_renderer.get().videoPlaybackQualityMetrics())
            let sampleCount = UInt64(metrics?.displayCompositedVideoFrames ?? 0)
            if sampleCount == m_lastConvertedSampleCount {
                return false
            }
            m_lastConvertedSampleCount = sampleCount
        }
        m_lastImage = m_renderer.get().currentNativeImage()
        return m_lastImage.get() != nil
    }

    @cxx
    @implementation
    func videoFrameMetadata() -> WebCore.WebMPlayerOptionalVideoFrameMetadata {
        assert(WTF.isMainThread())
        return exchange(&m_videoFrameMetadata, with: .init())
    }

    @cxx
    @implementation
    func videoPlaybackQualityMetrics() -> WebCore.WebMPlayerOptionalVideoPlaybackQualityMetrics {
        assert(WTF.isMainThread())
        return m_renderer.get().videoPlaybackQualityMetrics()
    }

    @cxx
    @implementation
    func nativeImageForCurrentTime() -> WebCore.WebMPlayerRefPtrNativeImage {
        assert(WTF.isMainThread())
        _ = updateLastImage()
        return m_lastImage
    }

    @cxx
    @implementation
    func videoFrameForCurrentTime() -> WebCore.WebMPlayerRefPtrVideoFrame {
        assert(WTF.isMainThread())
        if !m_isGatheringVideoFrameMetadata {
            _ = updateLastVideoFrame()
        }
        return m_lastVideoFrame
    }

    @cxx
    @implementation
    func colorSpace() -> WebCore.ColorSpace {
        assert(WTF.isMainThread())
        _ = updateLastImage()
        if let lastImage = m_lastImage.get() {
            return lastImage.colorSpace()
        }
        return WebCore.GraphicsContextSwiftBridge.sRGBColorSpace()
    }

    @cxx
    @implementation
    func createVideoFullscreenLayer() -> WebCore.WebMPlayerRetainPtrLayer {
        assert(WTF.isMainThread())
        return .init(CALayer())
    }

    @cxx
    @implementation
    func hostingContext() -> WebCore.HostingContext {
        assert(WTF.isMainThread())
        return m_renderer.get().hostingContext()
    }

    @cxx
    @implementation
    func setVideoLayerSizeFenced(_ size: WebCore.FloatSize, _ sendRightAnnotated: WebCore.WebMPlayerMachSendRightArgument) {
        assert(WTF.isMainThread())
        m_renderer.get().setVideoLayerSizeFenced(size, sendRightAnnotated)
    }

    @cxx
    @implementation
    func isCrossOrigin(_ origin: borrowing WebCore.SecurityOrigin) -> WebCore.OptionalBool {
        if m_origins.isEmpty() {
            return .init()
        }
        if m_didPassCORSAccessCheck {
            return .init(false)
        }
        for responseOrigin in m_origins where !origin.isSameOriginAs(responseOrigin.get()) {
            return .init(true)
        }
        return .init(false)
    }

    // MARK: video frame metadata
    @cxx
    @implementation
    func startVideoFrameMetadataGathering() {
        assert(WTF.isMainThread())
        m_isGatheringVideoFrameMetadata = true
        let weakThis = weakThisForSwift()
        m_renderer.get()
            .notifyWhenHasAvailableVideoFrame(
                consuming: .init { presentationTime, displayTime in
                    WTF.ensureOnMainThread(
                        consuming: .init {
                            if let protectedThis = weakThis.get().get() {
                                protectedThis.checkNewVideoFrameMetadata(presentationTime, displayTime)
                            }
                        }
                    )
                }
            )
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
    func checkNewVideoFrameMetadata(_ presentationTime: WTF.MediaTime, _ displayTime: Double) {
        assert(WTF.isMainThread())
        guard let player = m_player.get().get() else {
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
            log(.Always, "checkNewVideoFrameMetadata", "notification of new frame delayed retrieved:\(retrieved) expected:\(expected)")
        }
        #endif
        var metadata = WebCore.VideoFrameMetadata()
        // Out-of-range values, undefined in C++, convert as on arm64.
        metadata.width = UInt32(arm64Truncating: m_naturalSize.width())
        metadata.height = UInt32(arm64Truncating: m_naturalSize.height())
        let metrics = Optional(fromCxx: m_renderer.get().videoPlaybackQualityMetrics())
        metadata.presentedFrames = metrics?.displayCompositedVideoFrames ?? 0
        metadata.presentationTime = displayTime
        metadata.expectedDisplayTime = displayTime
        metadata.mediaTime = lastVideoFrame.presentationTime().toDouble()
        m_videoFrameMetadata = .init(metadata)
        player.onNewVideoFrameMetadata(consuming: metadata, consuming: WebCore.webMPlayerRetainedPixelBuffer(lastVideoFrame))
    }

    // MARK: renderer settings
    @cxx
    @implementation
    func setResourceOwner(_ resourceOwner: WebCore.ProcessIdentity) {
        assert(WTF.isMainThread())
        m_renderer.get().setResourceOwner(resourceOwner)
    }

    @cxx
    @implementation
    func isInFullscreenOrPictureInPictureChanged(_ isInFullscreenOrPictureInPicture: Bool) {
        assert(WTF.isMainThread())
        m_renderer.get().isInFullscreenOrPictureInPictureChanged(isInFullscreenOrPictureInPicture)
    }

    @cxx
    @implementation
    func setShouldDisableHDR(_ shouldDisable: Bool) {
        assert(WTF.isMainThread())
        m_renderer.get().setShouldDisableHDR(shouldDisable)
    }

    @cxx
    @implementation
    func setPlatformDynamicRangeLimit(_ platformDynamicRangeLimit: WebCore.PlatformDynamicRangeLimit) {
        assert(WTF.isMainThread())
        m_renderer.get().setPlatformDynamicRangeLimit(platformDynamicRangeLimit)
    }

    @cxx
    @implementation
    func playerContentBoxRectChanged(_ newRect: WebCore.LayoutRect) {
        assert(WTF.isMainThread())
        m_renderer.get().contentBoxRectChanged(newRect)
    }

    @cxx
    @implementation
    func setShouldMaintainAspectRatio(_ shouldMaintainAspectRatio: Bool) {
        assert(WTF.isMainThread())
        m_renderer.get().setShouldMaintainAspectRatio(shouldMaintainAspectRatio)
    }

    // MARK: wireless playback
    #if ENABLE_WIRELESS_PLAYBACK_TARGET
    @cxx
    @implementation
    func setWirelessPlaybackTarget(_ target: WebCore.WebMPlayerPlaybackTargetArgument) {
        assert(WTF.isMainThread())
        log(.Always, "setWirelessPlaybackTarget")
        m_playbackTarget = .init(target.take().get())
    }

    @cxx
    @implementation
    func setShouldPlayToPlaybackTarget(_ shouldPlayToTarget: Bool) {
        assert(WTF.isMainThread())
        if shouldPlayToTarget == m_shouldPlayToTarget {
            return
        }
        log(.Always, "setShouldPlayToPlaybackTarget", "\(shouldPlayToTarget)")
        m_shouldPlayToTarget = shouldPlayToTarget
        m_player.get().get()?.currentPlaybackTargetIsWirelessChanged(self.isCurrentPlaybackTargetWireless())
    }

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

    // MARK: engine registration
    @cxx
    @implementation
    static func isAvailable() -> Bool {
        WebCore.SourceBufferParserWebM.isAvailable() && sampleBufferRenderingIsAvailable()
    }

    @cxx
    @implementation
    static func shouldRegisterMediaEngine() -> Bool {
        if WebCore.hasPlatformStrategies() && !WebCore.webMPlayerMediaStrategy().get().enableWebMMediaPlayer() {
            return false
        }
        return isAvailable()
    }

    @cxx
    @implementation
    static func supportsType(_ parameters: WebCore.MediaEngineSupportParameters) -> WebCore.MediaPlayerEnums.SupportsType {
        if parameters.platformType != .FileOrHLS || parameters.requiresRemotePlayback {
            return .IsNotSupported
        }
        #if ENABLE_WIRELESS_PLAYBACK_TARGET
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
        return WebCore.SourceBufferParserWebM.isContentTypeSupported(
            parameters.type,
            parameters.supportsLimitedMatroska
        )
    }
}

#endif
