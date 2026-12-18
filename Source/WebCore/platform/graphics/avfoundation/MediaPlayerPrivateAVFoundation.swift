// Copyright (C) 2011-2026 Apple Inc. All rights reserved.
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

internal import AVFoundation
internal import CoreMedia
internal import QuartzCore
public import WebCore_Private.Core.AVAssetTrackUtilities
internal import WebCore_Private.Core.CDMInstanceFairPlayStreamingAVFObjC
internal import WebCore_Private.Core.ContentTypeUtilities
internal import WebCore_Private.Core.MediaParsersCxxBridging
internal import WebCore_Private.Core.MediaPlayer
internal import WebCore_Private.Core.PlatformTextTrack
internal import WebCore_Private.Core.SecurityOriginData
internal import WebCore_Private.Core.VideoFrameMetadata
internal import WebCore_Private.Core.WebCoreNSURLExtras
internal import pal.spi.cocoa.AVFoundationSPI
import WebCore_Private.Core.MediaPlayerPrivateAVFoundation
import WebCore_Private.Core.MediaPlayerPrivateAVFoundationObjC
import WebCore_Private.Core.WebCoreObjCExceptionCatching
internal import wtf.Core.FileSystem
internal import wtf.Core.text.WTFString

// MediaPlayerPrivateAVFoundation, MediaPlayerPrivateAVFoundationObjC and MediaPlayerAVFoundationHost share this file:
// the fileprivate FromSwift and Body wrappers over the two classes' protected and private members, which the derived
// class's and the host's extensions call, would need wider access if they were in separate files.

private typealias Player = WebCore.MediaPlayerPrivateAVFoundation
private typealias MovieObserverProtocols =
    AVPlayerItemLegibleOutputPushDelegate & AVPlayerItemMetadataCollectorPushDelegate & AVPlayerItemMetadataOutputPushDelegate

private var videoFullscreenModeStandard: UInt32 { UInt32(WebCore.MediaPlayerEnums.VideoFullscreenModeStandard) }
private var videoFullscreenModePictureInPicture: UInt32 { UInt32(WebCore.MediaPlayerEnums.VideoFullscreenModePictureInPicture) }

// Private rather than Comparable, so that no conformance of WebCore's C++ enums leaves this file.
private protocol OrderedByRawValue: RawRepresentable where RawValue: Comparable {}

extension OrderedByRawValue {
    static func < (a: Self, b: Self) -> Bool { a.rawValue < b.rawValue }
    static func <= (a: Self, b: Self) -> Bool { a.rawValue <= b.rawValue }
    static func > (a: Self, b: Self) -> Bool { a.rawValue > b.rawValue }
    static func >= (a: Self, b: Self) -> Bool { a.rawValue >= b.rawValue }
}

extension WebCore.MediaPlayerReadyState: OrderedByRawValue {}
extension WebCore.MediaPlayerPreload: OrderedByRawValue {}
extension WebCore.MediaPlayerPrivateAVFoundation.AssetStatus: OrderedByRawValue {}
extension WebCore.MediaPlayerPrivateAVFoundation.ItemStatus: OrderedByRawValue {}

private func makeWTFString(_ string: NSString?) -> WTF.String {
    string.map { WTF.String($0 as CFString) } ?? WTF.String()
}

// MARK: Logging

// A number as WTF's logging prints it, which differs from Swift's description of a Float or Double.
private func logNumber(_ value: Float) -> Swift.String {
    makeLogString(WTF.String.number(value))
}

private func logNumber(_ value: Double) -> Swift.String {
    makeLogString(WTF.String.number(value))
}


#if WTF_PLATFORM_IOS_FAMILY && !WTF_PLATFORM_WATCHOS
// -[AVPlayerLayer setPIPModeEnabled:], by key-value coding: with the internal SDK it is the setter of a private property,
// which Swift imports under another name, and AVFoundationSPI.h declares it as a method only for the public SDK.
private func setPIPModeEnabled(_ layer: AVPlayerLayer, _ enabled: Bool) {
    layer.setValue(enabled, forKey: "PIPModeEnabled")
}
#endif

// The player and its core's host, which both log through the player's logger. The method form is the player's own sites,
// which the C++ logged with macros; the host's gate is the one the C++ gave the host.
protocol MediaPlayerAVFoundationLogging {
    func willLog(_ level: WebCore.MediaPlayerAVFoundationLogLevel) -> Bool
    func willLogMethod(_ level: WebCore.MediaPlayerAVFoundationLogLevel) -> Bool
    func log(_ level: WebCore.MediaPlayerAVFoundationLogLevel, _ message: Span<UInt8>)
}

extension MediaPlayerAVFoundationLogging {
    func willLogMethod(_ level: WebCore.MediaPlayerAVFoundationLogLevel) -> Bool {
        willLog(level)
    }

    // One text, which the logger takes as one value.
    func log(_ level: WebCore.MediaPlayerAVFoundationLogLevel, _ text: @autoclosure () -> Swift.String) {
        guard willLog(level) else {
            return
        }
        let bytes = ContiguousArray(text().utf8)
        log(level, bytes.span)
    }

    // The log site's method, then each value the logger takes as a separate argument, each after a unit separator,
    // which logFromSwift splits at. It forwards at most 8 values.
    func log(
        _ level: WebCore.MediaPlayerAVFoundationLogLevel,
        method: Swift.String,
        _ arguments: @autoclosure () -> [Swift.String] = []
    ) {
        guard willLogMethod(level) else {
            return
        }
        let arguments = arguments()
        assert(arguments.count <= 8)
        var text = "\u{1F}" + method
        for argument in arguments {
            text += "\u{1F}" + argument
        }
        let bytes = ContiguousArray(text.utf8)
        log(level, bytes.span)
    }
}

extension WebCore.MediaPlayerPrivateAVFoundation: MediaPlayerAVFoundationLogging {
    func willLog(_ level: WebCore.MediaPlayerAVFoundationLogLevel) -> Bool {
        willLogFromSwift(level, false)
    }

    func willLogMethod(_ level: WebCore.MediaPlayerAVFoundationLogLevel) -> Bool {
        willLogFromSwift(level, true)
    }

    func log(_ level: WebCore.MediaPlayerAVFoundationLogLevel, _ message: Span<UInt8>) {
        logFromSwift(level, message)
    }
}

// MARK: MediaPlayerPrivateAVFoundation

extension WebCore.MediaPlayerPrivateAVFoundation {
    // MARK: Visibility and aspect ratio

    @cxx
    @implementation
    func setShouldMaintainAspectRatio(_ maintainAspectRatio: Bool) {
        if maintainAspectRatio == m_shouldMaintainAspectRatio {
            return
        }

        m_shouldMaintainAspectRatio = maintainAspectRatio
        updateVideoLayerGravity()
    }

    @cxx
    @implementation
    func setPageIsVisible(_ visible: Bool) {
        if m_pageIsVisible == visible {
            return
        }

        log(.Always, "MediaPlayerPrivateAVFoundation::setPageIsVisible \(visible)")

        m_pageIsVisible = visible
        if visible {
            setUpVideoRendering()
        }

        platformPageIsVisibleChanged(visible)
    }

    @cxx
    @implementation
    func setViewportVisibility(_ visibility: WebCore.MediaPlayerViewportVisibility) {
        if m_viewportVisibility == visibility {
            return
        }

        let name = makeLogString(WebCore.convertEnumerationToString(visibility))
        log(.Always, "MediaPlayerPrivateAVFoundation::setViewportVisibility \(name)")
        m_viewportVisibility = visibility
        platformViewportVisibilityChanged(visibility)
    }

    // MARK: Playback

    @cxx
    @implementation
    func playabilityKnown() {
        log(
            .Info,
            "MediaPlayerPrivateAVFoundation::playabilityKnown metadata loaded = \(assetStatus() > Player.MediaPlayerAVAssetStatusLoading)"
        )

        if m_assetIsPlayable {
            return
        }

        // Nothing more to do if we already have all of the item's metadata.
        if assetStatus() > Player.MediaPlayerAVAssetStatusLoading {
            return
        }

        // At this point we are supposed to load metadata. It is OK to ask the asset to load the same
        // information multiple times, because if it has already been loaded the completion handler
        // will just be called synchronously.
        m_loadingMetadata = true
        beginLoadingMetadata()
    }

    @cxx
    @implementation
    func play() {
        log(.Always, "MediaPlayerPrivateAVFoundation::play")
        platformPlay()
    }

    @cxx
    @implementation
    func pause() {
        log(.Always, "MediaPlayerPrivateAVFoundation::pause")
        platformPause()
    }

    @cxx
    @implementation
    func seekCompleted(_ finished: Bool) {
        log(.Always, "MediaPlayerPrivateAVFoundation::seekCompleted finished = \(finished)")

        m_seeking = false

        if runPendingSeek() {
            return
        }

        if !finished {
            return
        }

        endSeekingCurrentTextTrack()

        updateStates()

        resolveSeekPromiseIfNeeded()
    }

    @cxx
    @implementation
    func didEnd(_ now: Double) {
        // Hang onto the current time and use it as duration from now on since we are definitely at
        // the end of the movie. Do this because the initial duration is sometimes an estimate.
        // Never do this for a live stream: its duration is unbounded (positive infinity), and
        // demoting it to a finite value here would make endedPlayback() treat reaching the live
        // edge as the end of the media and fire a spurious 'ended' event.
        let isLiveStream = isLiveStream()
        log(
            .Always,
            "MediaPlayerPrivateAVFoundation::didEnd currentTime: \(logNumber(now)), seeking: \(m_seeking), isLiveStream: \(isLiveStream)"
        )
        if now > 0 && !m_seeking && !isLiveStream {
            log(.Always, "MediaPlayerPrivateAVFoundation::didEnd Updating cached duration to \(logNumber(now))")
            m_cachedDuration = WTF.MediaTime.createWithDouble(now)
        }

        updateStates()
        notifyMediaPlayer(.TimeChanged)
    }

    @cxx
    @implementation
    func rateChanged() {
        notifyMediaPlayer(.RateChanged)
    }

    // MARK: Times and ranges

    @cxx
    @implementation
    func invalidateCachedDuration() {
        m_cachedDuration = WTF.MediaTime.invalid
    }

    // FIXME: Move this into loadedTimeRangesDidChange when Swift can reach the base class's protected members from a derived class's extension (no radar: not yet filed).
    fileprivate func loadedTimeRangesChangedBody() {
        m_cachedMaxTimeLoaded = WTF.MediaTime.zero
        invalidateCachedDuration()
        notifyMediaPlayer(.BufferedTimeRangesChanged)
    }

    @cxx
    @implementation
    func seekableTimeRangesChanged() {
        m_cachedMaxTimeSeekable = WTF.MediaTime.zero
        m_cachedMinTimeSeekable = WTF.MediaTime.zero
        notifyMediaPlayer(.SeekableTimeRangesChanged)
    }

    // MARK: Characteristics and size

    @cxx
    @implementation
    func setNaturalSize(_ size: WebCore.FloatSize) {
        let oldWidth = m_cachedNaturalSize.width()
        let oldHeight = m_cachedNaturalSize.height()
        m_cachedNaturalSize = size
        if oldWidth != size.width() || oldHeight != size.height() {
            log(
                .Info,
                "MediaPlayerPrivateAVFoundation::setNaturalSize was \(logNumber(oldWidth)) x \(logNumber(oldHeight)), is "
                    + "\(logNumber(size.width())) x \(logNumber(size.height()))"
            )
            notifyMediaPlayer(.SizeChanged)
        }
    }

    @cxx
    @implementation
    func setHasVideo(_ hasVideo: Bool) {
        if m_cachedHasVideo == hasVideo {
            return
        }

        log(.Always, "MediaPlayerPrivateAVFoundation::setHasVideo \(hasVideo)")
        m_cachedHasVideo = hasVideo
        characteristicsChanged()
        updateIsAudible()
    }

    @cxx
    @implementation
    func setHasAudio(_ hasAudio: Bool) {
        if m_cachedHasAudio == hasAudio {
            return
        }

        log(.Always, "MediaPlayerPrivateAVFoundation::setHasAudio \(hasAudio)")
        m_cachedHasAudio = hasAudio
        characteristicsChanged()
        updateIsAudible()
    }

    @cxx
    @implementation
    func setHasClosedCaptions(_ hasClosedCaptions: Bool) {
        if m_cachedHasCaptions != hasClosedCaptions {
            m_cachedHasCaptions = hasClosedCaptions
            characteristicsChanged()
        }
    }

    @cxx
    @implementation
    func characteristicsChanged() {
        if m_delayCharacteristicsChangedNotification != 0 {
            m_characteristicsChanged = true
            return
        }

        m_characteristicsChanged = false
        notifyMediaPlayer(.CharacteristicChanged)
    }

    @cxx
    @implementation
    func setDelayCharacteristicsChangedNotification(_ delay: Bool) {
        if delay {
            m_delayCharacteristicsChangedNotification += 1
            return
        }

        assert(m_delayCharacteristicsChangedNotification > 0)
        m_delayCharacteristicsChangedNotification -= 1
        if m_delayCharacteristicsChangedNotification == 0 && m_characteristicsChanged {
            characteristicsChanged()
        }
    }

    @cxx
    @implementation
    func metadataLoaded() {
        metadataLoadedBody()
    }

    // FIXME: Call the base's metadataLoaded directly when Swift can call a base class member that its derived class overrides (no radar: not yet filed).
    fileprivate func metadataLoadedBody() {
        m_loadingMetadata = false
        resolvedURLChanged()
        tracksChanged()
    }

    // MARK: Network and ready states

    @cxx
    @implementation
    func setNetworkState(_ state: WebCore.MediaPlayerNetworkState) {
        if state == m_networkState {
            return
        }

        m_networkState = state
        notifyMediaPlayer(.NetworkStateChanged)
    }

    @cxx
    @implementation
    func setReadyState(_ state: WebCore.MediaPlayerReadyState) {
        if state == m_readyState {
            return
        }

        let oldState = m_readyState
        m_readyState = state
        resolveSeekPromiseIfNeeded()
        notifyMediaPlayer(.ReadyStateChanged)

        updateIsAudible()

        if oldState >= .HaveMetadata {
            return
        }

        // Many state methods in MediaPlayerPrivateAVFoundation will return defaults
        // if queried before reaching HaveMetadata. Re-fire their changed events after
        // the ready state moves beyond HaveMetadata so the correct values are reflected
        // upwards to clients.
        if !m_cachedNaturalSize.isEmpty() {
            notifyMediaPlayer(.SizeChanged)
        }
    }

    @cxx
    @implementation
    func updateStates() {
        if m_ignoreLoadStateChanges {
            return
        }

        // Script is disallowed until the update ends: withExtendedLifetime keeps Swift from ending the scope at its last use.
        let scriptDisallowedScope = WebCore.ScriptDisallowedScope.InMainThread()
        withExtendedLifetime(scriptDisallowedScope) {
            updateReadiness()
        }
    }

    private func updateReadiness() {
        var newNetworkState = m_networkState
        var newReadyState = m_readyState
        var firstVideoFrameBecomeAvailable = false

        if m_loadingMetadata {
            newNetworkState = .Loading
        } else {
            // -loadValuesAsynchronouslyForKeys:completionHandler: has invoked its handler; test status of keys and determine state.
            let assetStatus = self.assetStatus()
            let itemStatus = playerItemStatus()

            m_assetIsPlayable = assetStatus == Player.MediaPlayerAVAssetStatusPlayable
            if m_readyState < .HaveMetadata && assetStatus > Player.MediaPlayerAVAssetStatusLoading {
                if m_assetIsPlayable {
                    if assetStatus >= Player.MediaPlayerAVAssetStatusLoaded {
                        newReadyState = .HaveMetadata
                    }
                    if itemStatus <= Player.MediaPlayerAVPlayerItemStatusUnknown {
                        if assetStatus == Player.MediaPlayerAVAssetStatusFailed || m_preload > .MetaData || isLiveStream() {
                            // The asset is playable but doesn't support inspection prior to playback (eg. streaming files),
                            // or we are supposed to prepare for playback immediately, so create the player item now.
                            newNetworkState = .Loading
                            prepareToPlayBody()
                        } else {
                            newNetworkState = .Idle
                        }
                    }
                } else {
                    newNetworkState = assetStatus == Player.MediaPlayerAVAssetStatusNetworkError ? .NetworkError : .FormatError
                }
            }

            if !hasAvailableVideoFrame() {
                m_haveReportedFirstVideoFrame = false
            } else if !m_haveReportedFirstVideoFrame && m_cachedHasVideo {
                m_haveReportedFirstVideoFrame = true
                firstVideoFrameBecomeAvailable = true
            }

            if assetStatus >= Player.MediaPlayerAVAssetStatusLoaded && itemStatus > Player.MediaPlayerAVPlayerItemStatusUnknown {
                switch itemStatus {
                case Player.MediaPlayerAVPlayerItemStatusPlaybackLikelyToKeepUp, Player.MediaPlayerAVPlayerItemStatusPlaybackBufferFull:
                    // If the status becomes PlaybackBufferFull, loading stops and the status will not
                    // progress to LikelyToKeepUp. Set the readyState to HAVE_ENOUGH_DATA, on the
                    // presumption that if the playback buffer is full, playback will probably not stall.
                    newReadyState = .HaveEnoughData
                case Player.MediaPlayerAVPlayerItemStatusReadyToPlay:
                    if m_readyState != .HaveEnoughData && (!m_cachedHasVideo || m_haveReportedFirstVideoFrame) && hasLoadedBeyondCurrentTime() {
                        newReadyState = .HaveFutureData
                    }
                case Player.MediaPlayerAVPlayerItemStatusPlaybackBufferEmpty:
                    newReadyState = .HaveCurrentData
                default:
                    break
                }

                if itemStatus == Player.MediaPlayerAVPlayerItemStatusPlaybackBufferFull {
                    newNetworkState = .Idle
                } else if itemStatus == Player.MediaPlayerAVPlayerItemStatusFailed {
                    newNetworkState = .DecodeError
                } else if itemStatus >= Player.MediaPlayerAVPlayerItemStatusReadyToPlay {
                    newNetworkState = hasLoadedToDuration() ? .Loaded : .Loading
                }
            }
        }

        if firstVideoFrameBecomeAvailable {
            if m_readyState < .HaveCurrentData {
                newReadyState = .HaveCurrentData
            }
            notifyMediaPlayer(.FirstVideoFrameAvailable)
        }

        if m_networkState != newNetworkState {
            let entered = makeLogString(WebCore.convertEnumerationToString(m_networkState))
            let exiting = makeLogString(WebCore.convertEnumerationToString(newNetworkState))
            log(.Always, "MediaPlayerPrivateAVFoundation::updateStates entered with networkState \(entered), exiting with \(exiting)")
        }
        if m_readyState != newReadyState {
            let entered = makeLogString(WebCore.convertEnumerationToString(m_readyState))
            let exiting = makeLogString(WebCore.convertEnumerationToString(newReadyState))
            log(.Always, "MediaPlayerPrivateAVFoundation::updateStates entered with readyState \(entered), exiting with \(exiting)")
        }

        setNetworkState(newNetworkState)
        setReadyState(newReadyState)

        if isReadyForVideoSetup() && currentRenderingMode() != preferredRenderingMode() {
            setUpVideoRendering()
        }
    }
}

// MARK: Video rendering, loading and seeking

extension WebCore.MediaPlayerPrivateAVFoundation {
    @cxx
    @implementation
    func setUpVideoRendering() {
        if !readyForVideoSetup {
            return
        }

        setUpVideoRenderingWhenReady()
    }

    @cxx
    @implementation
    func setUpVideoRenderingWhenReady(
        _ currentMode: WebCore.MediaPlayerPrivateAVFoundation.MediaRenderingMode,
        _ preferredMode: WebCore.MediaPlayerPrivateAVFoundation.MediaRenderingMode
    ) {
        if currentMode == preferredMode && currentMode != .none {
            return
        }

        log(.Always, method: "setUpVideoRendering", ["\(preferredMode.rawValue)"])

        switch preferredMode {
        case .none:
            tearDownVideoRendering()
        case .toContext:
            destroyVideoLayer()
            createContextVideoRenderer()
        case .toLayer:
            destroyContextVideoRenderer()
            createVideoLayer()
        @unknown default:
            break
        }

        // If using a movie layer, inform the client so the compositing tree is updated.
        if currentMode == .toLayer || preferredMode == .toLayer {
            setNeedsRenderingModeChanged()
        }
    }

    @cxx
    @implementation
    func tearDownVideoRendering() {
        log(.Info, method: "tearDownVideoRendering")

        destroyContextVideoRenderer()

        if platformLayer() != nil {
            destroyVideoLayer()
        }
    }

    @cxx
    @implementation
    func renderingModeChanged() {
        assert(m_needsRenderingModeChanged)
        m_needsRenderingModeChanged = false
        player().get()?.renderingModeChanged()
    }

    /// The media's duration, or zero when it is invalid.
    @cxx
    @implementation
    public func fillDuration() -> WTF.MediaTime {
        let duration = platformDuration()
        if !duration || duration.isInvalid() {
            return WTF.MediaTime.zero
        }

        m_cachedDuration = duration

        return m_cachedDuration
    }

    @cxx
    @implementation
    func maxTimeLoaded() -> WTF.MediaTime {
        if !metaDataAvailable() {
            return WTF.MediaTime.zero
        }

        if !m_cachedMaxTimeLoaded {
            m_cachedMaxTimeLoaded = platformMaxTimeLoaded()
        }

        return m_cachedMaxTimeLoaded
    }

    @cxx
    @implementation
    func didLoadingProgress() -> Bool {
        if !duration() {
            return false
        }

        let currentMaxTimeLoaded = maxTimeLoaded()
        let didLoadingProgress = !(currentMaxTimeLoaded == m_maxTimeLoadedAtLastDidLoadingProgress)
        m_maxTimeLoadedAtLastDidLoadingProgress = currentMaxTimeLoaded

        return didLoadingProgress
    }

    @cxx
    @implementation
    func paused() -> Bool {
        if m_readyState < .HaveMetadata {
            return true
        }

        return platformPaused()
    }

    @cxx
    @implementation
    func seeking() -> Bool {
        if !metaDataAvailable() {
            return false
        }

        return m_seeking
    }

    @cxx
    @implementation
    func naturalSize() -> WebCore.FloatSize {
        if m_readyState < .HaveMetadata {
            return WebCore.FloatSize()
        }

        // In spite of the name of this method, return the natural size transformed by the
        // initial movie scale because the spec says intrinsic size is:
        //
        //    ... the dimensions of the resource in CSS pixels after taking into account the resource's
        //    dimensions, aspect ratio, clean aperture, resolution, and so forth, as defined for the
        //    format used by the resource

        return m_cachedNaturalSize
    }

    @cxx
    @implementation
    func isReadyForVideoSetup() -> Bool {
        readyForVideoSetup
    }

    fileprivate var readyForVideoSetup: Bool {
        @inline(always)
        get {
            // AVFoundation will not return true for firstVideoFrameAvailable until
            // an AVPlayerLayer has been added to the AVPlayerItem, so allow video setup
            // here if a video track to trigger allocation of a AVPlayerLayer.
            (m_isAllowedToRender || m_cachedHasVideo) && m_readyState >= .HaveMetadata && m_pageIsVisible
        }
    }

    @cxx
    @implementation
    func prepareForRendering() {
        if m_isAllowedToRender {
            return
        }
        m_isAllowedToRender = true

        setUpVideoRendering()

        if currentRenderingMode() == .toLayer || preferredRenderingMode() == .toLayer {
            setNeedsRenderingModeChanged()
        }
    }

    @cxx
    @implementation
    func acceleratedRenderingStateChanged() {
        // Set up or change the rendering path if necessary.
        setUpVideoRendering()
    }

    @cxx
    @implementation
    private func notifyMediaPlayer(_ notification: WebCore.MediaPlayerPrivateAVFoundation.MediaPlayerNotification) {
        // FIXME: Call through the RefPtr, so the one reference it holds is the only one taken, when Swift can call a member through a RefPtr (no radar: not yet filed).
        let protectedPlayer = player()
        guard let mediaPlayer = protectedPlayer.get() else {
            return
        }

        switch notification {
        case .NetworkStateChanged:
            mediaPlayer.networkStateChanged()
        case .ReadyStateChanged:
            mediaPlayer.readyStateChanged()
        case .SizeChanged:
            mediaPlayer.sizeChanged()
        case .CharacteristicChanged:
            mediaPlayer.characteristicChanged()
        case .FirstVideoFrameAvailable:
            mediaPlayer.firstVideoFrameAvailable()
        case .RateChanged:
            mediaPlayer.rateChanged()
        case .BufferedTimeRangesChanged:
            mediaPlayer.bufferedTimeRangesChanged()
        case .SeekableTimeRangesChanged:
            mediaPlayer.seekableTimeRangesChanged()
        case .TimeChanged:
            mediaPlayer.timeChanged()
        @unknown default:
            break
        }
    }

    @cxx
    @implementation
    func hasLoadedBeyondCurrentTime() -> Bool {
        let loaded = maxTimeLoaded()
        return WebCore.mediaTimeIsLessThan(currentTime(), loaded)
    }

    @cxx
    @implementation
    func hasLoadedToDuration() -> Bool {
        let loaded = maxTimeLoaded()
        let total = duration()
        return WebCore.mediaTimeIsLessThan(total, loaded) || loaded == total
    }

    @cxx
    @implementation
    func prepareToPlay() { prepareToPlayBody() }

    // FIXME: Call prepareToPlay directly when Swift can call an @implementation member from another extension (no radar: not yet filed).
    fileprivate func prepareToPlayBody() {
        log(.Always, method: "prepareToPlay")
        setPreloadBody(.Auto)
    }

    @cxx
    @implementation
    func seekInternal(_ target: WebCore.SeekTarget) {
        m_seeking = true

        if !metaDataAvailable() {
            return
        }

        var adjustedTarget = target
        let duration = self.duration()
        if WebCore.mediaTimeIsLessThan(duration, target.time) {
            adjustedTarget.time = duration
        }

        currentTextTrack().get().get()?.beginSeeking()

        log(.Always, method: "seekInternal", ["seeking to ", makeLogString(adjustedTarget.time.toJSONString())])

        m_lastSeekTime = adjustedTarget.time
        seekToTargetInternal(adjustedTarget)
    }

    @cxx
    @implementation
    func timeChanged(_ time: WTF.MediaTime) {
        log(.Info, method: "timeChanged", ["- ", makeLogString(time.toJSONString())])
    }

    @cxx
    @implementation
    func setPreload(_ preload: WebCore.MediaPlayerPreload) { setPreloadBody(preload) }

    // FIXME: Call setPreload directly when Swift can call an @implementation member from another extension (no radar: not yet filed).
    fileprivate func setPreloadBody(_ preload: WebCore.MediaPlayerPreload) {
        log(.Always, method: "setPreload", [" - ", "\(preload.rawValue)"])
        m_preload = preload
        if m_assetURL.isEmpty() {
            return
        }

        if m_preload >= .MetaData && assetStatus() == Player.MediaPlayerAVAssetStatusDoesNotExist {
            createAVAssetForURL(m_assetURL)
        }

        // Don't force creation of the player and player item unless we already know that the asset is playable. If we aren't
        // there yet, or if we already know it is not playable, creating them now won't help.
        if m_preload == .Auto && m_assetIsPlayable {
            createAVPlayerItem()
            createAVPlayer()
        }
    }

    fileprivate func endSeekingCurrentTextTrack() {
        currentTextTrack().get().get()?.endSeeking()
    }

    @cxx
    @implementation
    func canSaveMediaData() -> Bool {
        if m_resolvedURL.protocolIsFile() {
            return true
        }

        if !m_resolvedURL.protocolIsInHTTPFamily() {
            return false
        }

        if isLiveStream() {
            return false
        }

        return true
    }

    #if ENABLE_LEGACY_ENCRYPTED_MEDIA
    @cxx
    @implementation
    static func extractKeyURIKeyIDAndCertificateFromInitData(
        _ initData: JSC.Uint8Array?
    ) -> WebCore.MediaPlayerPrivateAVFoundation.KeyURIKeyIDAndCertificate {
        guard let initData else {
            return WebCore.MediaPlayerPrivateAVFoundation.KeyURIKeyIDAndCertificate()
        }
        return keyURIKeyIDAndCertificate(of: initData)
    }
    #endif
}

// MARK: Text tracks

extension WebCore.MediaPlayerPrivateAVFoundation {
    /// Enables the in-band text track that should be showing, and disables the others.
    @cxx
    @implementation
    public func configureInbandTracks() {
        configureInbandTracksFromSwift()
    }

    // FIXME: Call configureInbandTracks directly when Swift can call an @implementation member from another extension (no radar: not yet filed).
    fileprivate func configureInbandTracksFromSwift() {
        var trackToEnable: WebCore.InbandTextTrackPrivateAVF?

        synchronizeTextTrackState()

        // AVFoundation can only emit cues for one track at a time, so enable the first track that is showing, or the last that
        // is hidden if none are showing. Otherwise disable all tracks.
        for index in 0..<textTrackCount() {
            guard let track = textTrackAt(index).get() else {
                continue
            }
            if track.mode() == .Showing {
                trackToEnable = track
                break
            }
            if track.mode() == .Hidden {
                trackToEnable = track
            }
        }

        setCurrentTextTrack(trackToEnable)
    }

    // FIXME: Call the virtual configureInbandTracks, so a derived class's override runs, when Swift can call an @implementation member from another extension (no radar: not yet filed).
    @cxx
    @implementation
    func trackModeChanged() {
        configureInbandTracksFromSwift()
    }

    @cxx
    @implementation
    func clearTextTracks() {
        let player = player().get()
        for index in 0..<textTrackCount() {
            guard let track = textTrackAt(index).get() else {
                continue
            }
            player?.removeTextTrack(track)
            track.disconnect()
        }
        clearTextTrackList()
    }

    @cxx
    @implementation
    func processNewAndRemovedTextTracks() {
        let player = player().get()
        let trackCount = textTrackCount()
        var inBandCount: Int32 = 0
        for index in 0..<trackCount {
            guard let track = textTrackAt(index).get() else {
                continue
            }

            if track.textTrackCategory() == WebCore.InbandTextTrackPrivateAVF.OutOfBand {
                continue
            }

            track.setTextTrackIndex(inBandCount)
            // The count never exceeds textTrackCount(), so it cannot overflow; the wrapping add only avoids a trap check.
            inBandCount &+= 1
            if track.hasBeenReported() {
                continue
            }

            track.setHasBeenReported(true)
            player?.addTextTrack(track)
        }

        if trackCount != textTrackCount() {
            log(.Info, method: "processNewAndRemovedTextTracks", ["found ", "\(textTrackCount())", " text tracks"])
        }
    }
}

// MARK: The base class's members that the derived class's extensions reach

extension WebCore.MediaPlayerPrivateAVFoundation {
    // FIXME: Call these directly when Swift can call an @implementation member from another extension, and the base class's protected members from a derived class's extension (no radar: not yet filed).
    fileprivate func hasAudioFromSwift() -> Bool {
        hasAudio()
    }

    fileprivate func hasVideoFromSwift() -> Bool {
        hasVideo()
    }

    fileprivate func seekingFromSwift() -> Bool {
        seeking()
    }

    fileprivate func readyStateFromSwift() -> WebCore.MediaPlayerReadyState {
        readyState()
    }

    fileprivate func tearDownVideoRenderingFromSwift() {
        tearDownVideoRendering()
    }

    fileprivate func setIgnoreLoadStateChangesFromSwift(_ ignore: Bool) {
        setIgnoreLoadStateChanges(ignore)
    }

    fileprivate func clearTextTracksFromSwift() {
        clearTextTracks()
    }

    fileprivate func trackModeChangedFromSwift() {
        trackModeChanged()
    }

    fileprivate func setResolvedURLFromSwift(_ url: consuming WTF.URL) {
        setResolvedURL(consuming: url)
    }

    fileprivate func setHasAudioFromSwift(_ hasAudio: Bool) {
        setHasAudio(hasAudio)
    }

    fileprivate func setHasVideoFromSwift(_ hasVideo: Bool) {
        setHasVideo(hasVideo)
    }

    fileprivate func setHasClosedCaptionsFromSwift(_ hasClosedCaptions: Bool) {
        setHasClosedCaptions(hasClosedCaptions)
    }

    fileprivate func characteristicsChangedFromSwift() {
        characteristicsChanged()
    }

    fileprivate func setDelayCharacteristicsChangedNotificationFromSwift(_ delay: Bool) {
        setDelayCharacteristicsChangedNotification(delay)
    }

    fileprivate func mediaPlayerFromSwift() -> WebCore.MediaPlayer? {
        player().get()
    }

    fileprivate func setNeedsRenderingModeChangedFromSwift() {
        setNeedsRenderingModeChanged()
    }

    fileprivate func currentRenderingModeFromSwift() -> WebCore.MediaPlayerPrivateAVFoundation.MediaRenderingMode {
        currentRenderingMode()
    }

    fileprivate func currentTimeFromSwift() -> WTF.MediaTime {
        currentTime()
    }

    fileprivate func setNaturalSizeFromSwift(_ size: WebCore.FloatSize) {
        setNaturalSize(size)
    }

    fileprivate func cachedDurationFromSwift() -> WTF.MediaTime {
        m_cachedDuration
    }

    fileprivate func setCachedDurationFromSwift(_ duration: WTF.MediaTime) {
        m_cachedDuration = duration
    }

    fileprivate var shouldEnableInheritURIQueryComponent: Bool {
        guard let player = player().get() else {
            return false
        }
        // Safety: nil is the out-parameter's default and means the attribute's value is not written.
        return unsafe player.doesHaveAttribute(WTF.AtomString("x-itunes-inherit-uri-query-component"), nil)
    }

    fileprivate var cachedHasVideoFromSwift: Bool {
        m_cachedHasVideo
    }

    fileprivate var cachedHasAudioFromSwift: Bool {
        m_cachedHasAudio
    }

    fileprivate func tracksChangedFromSwift() {
        tracksChanged()
    }

    fileprivate var visibilityKeepsLayerAttachedFromSwift: Bool {
        @inline(always)
        get {
            if m_disableTeardownOnVisibilityChange {
                return true
            }
            return m_pageIsVisible && m_viewportVisibility != .NotVisible
        }
    }

    @cxx
    @implementation
    func supportsFullscreen() -> Bool {
        // FIXME: WebVideoFullscreenController assumes a QTKit/QuickTime media engine
        #if ENABLE_FULLSCREEN_API || (WTF_PLATFORM_IOS_FAMILY && HAVE_AVKIT)
        true
        #else
        false
        #endif
    }
}

// MARK: MediaPlayerPrivateAVFoundationObjC

// MARK: Asset and track status

// The asset's and its tracks' synchronous accessors, which AVFoundation deprecates in favour of asynchronous loading.
// They don't block: the asset's keys have loaded before these are read.
#if hasAttribute(diagnose)
@diagnose(DeprecatedDeclaration, as: ignored, reason: "the readiness state machine asks once the asset's keys have loaded")
#endif
private func keyStatus(of asset: AVAsset, forKey key: Swift.String) -> (status: AVKeyValueStatus, error: NSError?) {
    var error: NSError?
    // AVFoundation writes the error, if any, through the autoreleasing pointer to the local it is given.
    let status = unsafe asset.statusOfValue(forKey: key, error: &error)
    return (status, error)
}

#if hasAttribute(diagnose)
@diagnose(DeprecatedDeclaration, as: ignored, reason: "the readiness state machine asks once the asset's keys have loaded")
#endif
func hasLoaded(_ asset: AVAsset, forKey key: Swift.String) -> Bool {
    // A null error pointer: AVFoundation writes no error.
    unsafe asset.statusOfValue(forKey: key, error: nil) == .loaded
}

// A streaming track the item plays as one of the asset's media selection groups' options.
#if hasAttribute(diagnose)
@diagnose(DeprecatedDeclaration, as: ignored, reason: "the asset's media selection groups have loaded")
#endif
private func belongsToSelectionGroup(_ track: AVAssetTrack, of asset: AVAsset) -> Bool {
    for characteristic in [
        AVFoundationSoftLink.AVMediaCharacteristicAudible,
        AVFoundationSoftLink.AVMediaCharacteristicVisual,
        AVFoundationSoftLink.AVMediaCharacteristicLegible,
    ] {
        if track.hasMediaCharacteristic(characteristic), asset.mediaSelectionGroup(forMediaCharacteristic: characteristic) != nil {
            return true
        }
    }
    return false
}

#if hasAttribute(diagnose)
@diagnose(DeprecatedDeclaration, as: ignored, reason: "the readiness state machine asks once the asset's keys have loaded")
#endif
private func isEnabled(_ track: AVAssetTrack) -> Bool {
    track.isEnabled
}

#if hasAttribute(diagnose)
@diagnose(DeprecatedDeclaration, as: ignored, reason: "the readiness state machine asks once the asset's keys have loaded")
#endif
private func totalSampleDataLength(_ track: AVAssetTrack) -> Int64 {
    track.totalSampleDataLength
}

private func playerItemTracks(_ item: AVPlayerItem) -> NSArray {
    AVFoundationMember.tracks(of: item)?.tracks ?? NSArray()
}

private func assetTracks(_ asset: AVAsset) -> NSArray {
    AVFoundationMember.tracks(of: asset)?.tracks ?? NSArray()
}

private func assetTrack(of playerItemTrack: AVPlayerItemTrack) -> AVAssetTrack? {
    AVFoundationMember.assetTrack(of: playerItemTrack)?.assetTrack
}

private func firstEnabledTrack(
    item: AVPlayerItem?,
    asset: AVAsset?,
    characteristic: AVMediaCharacteristic
) -> AVAssetTrack? {
    let name = characteristic.rawValue as NSString
    if let item {
        for element in playerItemTracks(item) as [AnyObject] {
            guard let track = AVFoundationClass.cast(element, to: AVFoundationClass.AVPlayerItemTrack),
                track.isEnabled,
                let assetTrack = assetTrack(of: track)
            else {
                continue
            }
            if AVFoundationMember.hasMediaCharacteristic(of: assetTrack)?.hasMediaCharacteristic(name) == true {
                return assetTrack
            }
        }
    }
    guard let asset, hasLoaded(asset, forKey: "tracks") else {
        return nil
    }
    let tracks = AVFoundationMember.tracksWithMediaCharacteristic(of: asset)?.tracksWithMediaCharacteristic(name) ?? NSArray()
    for element in tracks as [AnyObject] {
        if let track = AVFoundationClass.cast(element, to: AVFoundationClass.AVAssetTrack), isEnabled(track) {
            return track
        }
    }
    return nil
}

// FIXME: Take an AVPlayerItem and an AVAsset when the generated header, which every WebCore file includes, declares them, as it does the AVAssetTrack result.
@_expose(Cxx)
func firstEnabledAudibleTrack(_ item: NSObject?, _ asset: NSObject?) -> AVAssetTrack? {
    firstEnabledTrack(
        item: AVFoundationClass.cast(item, to: AVFoundationClass.AVPlayerItem),
        asset: AVFoundationClass.cast(asset, to: AVFoundationClass.AVAsset),
        characteristic: AVFoundationSoftLink.AVMediaCharacteristicAudible
    )
}

@_expose(Cxx)
func firstEnabledVisibleTrack(_ item: NSObject?, _ asset: NSObject?) -> AVAssetTrack? {
    firstEnabledTrack(
        item: AVFoundationClass.cast(item, to: AVFoundationClass.AVPlayerItem),
        asset: AVFoundationClass.cast(asset, to: AVFoundationClass.AVAsset),
        characteristic: AVFoundationSoftLink.AVMediaCharacteristicVisual
    )
}

extension WebCore.MediaPlayerPrivateAVFoundationObjC {
    private var core: MediaPlayerAVFoundationCore {
        MediaPlayerAVFoundationCore.registered(m_coreKey)
    }

    private func mediaSelectionGroup(for characteristic: AVMediaCharacteristic) -> AVMediaSelectionGroup? {
        guard let asset = m_avAsset.get(), hasLoadedMediaSelectionGroups() else {
            return nil
        }
        return AVFoundationMember.mediaSelectionGroupForMediaCharacteristic(of: asset)?
            .mediaSelectionGroupForMediaCharacteristic(characteristic.rawValue as NSString)
    }

    @cxx
    @implementation
    func attachAVObjectsToCore() {
        let core = core
        core.attachAsset(m_avAsset.get())
        if let player = m_avPlayer.get() {
            core.attachPlayer(player)
        }
        if let item = m_avPlayerItem.get() {
            core.attachItem(item)
        }
        core.attachVideoLayer(m_videoLayer.get())
    }

    @cxx
    @implementation
    func updateVideoLayerGravity(_ animated: Bool) {
        assert(WTF.isMainThread())
        guard let layer = m_videoLayer.get() else {
            return
        }

        let gravity =
            if !hasVideoFullscreenLayer() {
                shouldMaintainAspectRatio()
                    ? AVFoundationSoftLink.AVLayerVideoGravityResizeAspect : AVFoundationSoftLink.AVLayerVideoGravityResize
            } else {
                switch m_videoFullscreenGravity {
                case .Resize: AVFoundationSoftLink.AVLayerVideoGravityResize
                case .ResizeAspect: AVFoundationSoftLink.AVLayerVideoGravityResizeAspect
                case .ResizeAspectFill: AVFoundationSoftLink.AVLayerVideoGravityResizeAspectFill
                @unknown default: AVFoundationSoftLink.AVLayerVideoGravityResizeAspectFill
                }
            }

        if layer.videoGravity == gravity {
            return
        }

        log(
            .Always,
            "MediaPlayerPrivateAVFoundationObjC::updateVideoLayerGravity Setting gravity to \"\(gravity.rawValue)\", animated: \(animated)"
        )

        CATransaction.begin()
        CATransaction.setDisableActions(!animated)
        layer.videoGravity = gravity
        CATransaction.commit()

        m_videoLayerManager.get().syncTextTrackBounds()
    }

    @cxx
    @implementation
    func updateLayerAttachment() {
        assert(WTF.isMainThread())
        guard let layer = m_videoLayer.get(), let player = m_avPlayer.get() else {
            return
        }
        layer.player = shouldAttachLayerToPlayer() ? player : nil
    }

    @cxx
    @implementation
    func tracksDidChange() {
        let core = core
        let tracks = core.reportedTracks.map { reported -> NSArray in
            let asset = m_avAsset.get()
            let assetTrackList = asset.map { assetTracks($0) } ?? NSArray()
            let groupsLoaded = hasLoadedMediaSelectionGroups()
            let kept = NSMutableArray()
            for element in reported as [AnyObject] {
                guard let playerItemTrack = AVFoundationClass.cast(element, to: AVFoundationClass.AVPlayerItemTrack) else {
                    continue
                }
                let assetTrack = assetTrack(of: playerItemTrack)
                if let assetTrack, assetTrackList.contains(assetTrack) {
                    kept.add(playerItemTrack)
                    continue
                }
                if !groupsLoaded {
                    continue
                }
                if let assetTrack, let asset, belongsToSelectionGroup(assetTrack, of: asset) {
                    continue
                }
                kept.add(playerItemTrack)
            }
            return kept
        }
        m_cachedTracks = .init(tracks as? [Any])
        core.observeEnabled(of: tracks)

        m_cachedTotalBytes = 0

        self.tracksChanged()
        updateStates()
    }

    @cxx
    @implementation
    func checkPlayability() {
        if m_haveCheckedPlayability {
            return
        }
        m_haveCheckedPlayability = true

        log(.Info, "MediaPlayerPrivateAVFoundationObjC::checkPlayability")
        if let asset = m_avAsset.get() {
            core.loadPlayability(asset)
        }
    }

    @cxx
    @implementation
    override func beginLoadingMetadata() {
        log(.Info, "MediaPlayerPrivateAVFoundationObjC::beginLoadingMetadata")
        core.loadMetadata()
    }

    @cxx
    @implementation
    func assetKeysStatus() -> WebCore.MediaPlayerPrivateAVFoundation.AssetStatus {
        guard let asset = m_avAsset.get() else {
            return Player.MediaPlayerAVAssetStatusLoading
        }
        var lastError: NSError?
        var status = Player.MediaPlayerAVAssetStatusLoaded
        keys: for key in assetMetadataKeys {
            let (keyStatus, error) = keyStatus(of: asset, forKey: key)
            if let error {
                log(.Error, "MediaPlayerPrivateAVFoundationObjC::assetStatus failed for \(key), error = \(error)")
                lastError = error
            }
            switch keyStatus {
            case .loaded:
                break
            case .failed:
                // At least one key could not be loaded.
                status = Player.MediaPlayerAVAssetStatusFailed
                break keys
            case .cancelled:
                // Loading of at least one key was cancelled.
                return Player.MediaPlayerAVAssetStatusCancelled
            default:
                // At least one key is not loaded yet.
                return Player.MediaPlayerAVAssetStatusLoading
            }
        }
        if status == Player.MediaPlayerAVAssetStatusFailed, let error = lastError,
            (error.domain == "AVFoundationErrorDomain" && error.code == AVError.Code.serverIncorrectlyConfigured.rawValue)
                || error.domain == NSURLErrorDomain
        {
            return Player.MediaPlayerAVAssetStatusNetworkError
        }
        return status
    }

    // @inline(never) keeps this cold path out of its caller.
    @cxx
    @implementation
    @inline(never)
    func fillAssetStatusCaches() -> WebCore.MediaPlayerPrivateAVFoundation.AssetStatus {
        guard let asset = m_avAsset.get() else {
            return Player.MediaPlayerAVAssetStatusDoesNotExist
        }

        if !m_cachedAssetIsLoaded {
            let status = assetKeysStatus()
            if status != Player.MediaPlayerAVAssetStatusLoaded {
                return status
            }
            m_cachedAssetIsLoaded = true
        }

        // m_loadingMetadata will be false until all tracks' properties have finished loading.
        // See: beginLoadingMetadata().
        if loadingMetadata() {
            return Player.MediaPlayerAVAssetStatusLoading
        }

        if m_cachedTracksArePlayable == .Unknown {
            let tracksArePlayable = allTracksArePlayable()
            if tracksArePlayable == .Unknown {
                return Player.MediaPlayerAVAssetStatusLoading
            }
            m_cachedTracksArePlayable = tracksArePlayable
        }

        if m_cachedAssetIsHLS == .Unknown {
            m_cachedAssetIsHLS = (AVFoundationMember.variants(of: asset)?.variants.count ?? 0) > 0 ? .Yes : .No
        }

        if m_cachedAssetIsPlayable == .Unknown {
            // KVC reads AVAsset.playable without its deprecation warning.
            let playable = (asset.value(forKey: "playable") as? NSNumber)?.boolValue ?? false
            m_cachedAssetIsPlayable = playable || containsDisabledTracks() ? .Yes : .No
        }

        return Player.MediaPlayerAVAssetStatusLoaded
    }

    // Unknown until the asset's tracks have loaded, when there is no player item yet.
    private func allTracksArePlayable() -> WebCore.MediaPlayerAVFoundationCachedAnswer {
        if let item = m_avPlayerItem.get() {
            for element in playerItemTracks(item) as [AnyObject] {
                guard let track = AVFoundationClass.cast(element, to: AVFoundationClass.AVPlayerItemTrack) else {
                    return .No
                }
                if !trackIsPlayable(assetTrack(of: track)) {
                    return .No
                }
            }
            return .Yes
        }

        guard let asset = m_avAsset.get(), hasLoaded(asset, forKey: "tracks") else {
            return .Unknown
        }

        for element in assetTracks(asset) as [AnyObject] {
            guard let track = AVFoundationClass.cast(element, to: AVFoundationClass.AVAssetTrack) else {
                return .No
            }
            if isEnabled(track) && !trackIsPlayable(track) {
                return .No
            }
        }
        return .Yes
    }

    private func containsDisabledTracks() -> Bool {
        if let item = m_avPlayerItem.get() {
            for element in playerItemTracks(item) as [AnyObject] {
                if let track = AVFoundationClass.cast(element, to: AVFoundationClass.AVPlayerItemTrack), !track.isEnabled {
                    return true
                }
            }
            return false
        }

        guard let asset = m_avAsset.get() else {
            return false
        }
        for element in assetTracks(asset) as [AnyObject] {
            if let track = AVFoundationClass.cast(element, to: AVFoundationClass.AVAssetTrack), !isEnabled(track) {
                return true
            }
        }
        return false
    }

    @cxx
    @implementation
    func hasLoadedMediaSelectionGroups() -> Bool {
        guard let asset = m_avAsset.get() else {
            return false
        }
        return hasLoaded(asset, forKey: "availableMediaCharacteristicsWithMediaSelectionOptions")
    }

    @cxx
    @implementation
    func getStartDate() -> WTF.MediaTime {
        guard let item = m_avPlayerItem.get() else {
            return WTF.MediaTime.invalid
        }

        // Date changes as the track's playback position changes. Must subtract currentTime (offset in seconds) from date offset to get date beginning
        // No live streams were made during the epoch (1970). AVFoundation returns 0 if the media file doesn't have a start date
        guard let date = item.currentDate()?.timeIntervalSince1970, date != 0 else {
            return WTF.MediaTime.invalid
        }

        let currentTime = CMTimeGetSeconds(item.currentTime())

        // Rounding due to second offset error when subtracting.
        return WTF.MediaTime.createWithDouble((date - currentTime).rounded())
    }

    @cxx
    @implementation
    override func totalBytes() -> UInt64 {
        if !metaDataAvailable() {
            return 0
        }

        if m_cachedTotalBytes != 0 {
            return UInt64(bitPattern: m_cachedTotalBytes)
        }

        if let tracks = m_cachedTracks.get() {
            for element in tracks {
                guard
                    let track = AVFoundationClass.cast(element as AnyObject, to: AVFoundationClass.AVPlayerItemTrack),
                    let assetTrack = assetTrack(of: track)
                else {
                    continue
                }
                m_cachedTotalBytes &+= totalSampleDataLength(assetTrack)
            }
        }

        return UInt64(bitPattern: m_cachedTotalBytes)
    }
}

// MARK: Controls

private var wirelessPlaybackTargetTypeNone: UInt8 { WebCore.MediaPlayerWirelessPlaybackTargetType.TargetTypeNone.rawValue }
private var wirelessPlaybackTargetTypeAirPlay: UInt8 { WebCore.MediaPlayerWirelessPlaybackTargetType.TargetTypeAirPlay.rawValue }
private var wirelessPlaybackTargetTypeTVOut: UInt8 { WebCore.MediaPlayerWirelessPlaybackTargetType.TargetTypeTVOut.rawValue }

// Sets a BOOL property that is SPI, and so not declared to WebCore's Swift (AVFoundationSPI.h, QuartzCoreSPI.h), if the
// object has its setter: key-value coding calls that setter unless the object also has a plain set<Key>:, which it
// would call first.
private func setPrivateBoolProperty(_ object: NSObject, forKey key: Swift.String, setter: Swift.String, to value: Bool) {
    let selector = NSSelectorFromString(setter)
    let plainSetter = NSSelectorFromString("set\(key.prefix(1).uppercased())\(key.dropFirst()):")
    guard object.responds(to: selector), plainSetter == selector || !object.responds(to: plainSetter) else {
        return
    }
    object.setValue(NSNumber(value: value), forKey: key)
}

private let toneMapToStandardDynamicRangeKey = "toneMapToStandardDynamicRange"
private let toneMapToStandardDynamicRangeSetter = "setToneMapToStandardDynamicRange:"

extension WebCore.MediaPlayerPrivateAVFoundationObjC {
    @cxx
    @implementation
    func configureAVPlayer(_ shouldDisableHDR: Bool, _ shouldDisableSleep: Bool) {
        guard let player = m_avPlayer.get() else {
            return
        }

        player.appliesMediaSelectionCriteriaAutomatically = false

        if let layer = m_videoLayer.get() {
            setPrivateBoolProperty(
                layer,
                forKey: toneMapToStandardDynamicRangeKey,
                setter: toneMapToStandardDynamicRangeSetter,
                to: shouldDisableHDR
            )
        }

        #if ENABLE_WIRELESS_PLAYBACK_TARGET
        player.allowsExternalPlayback = m_allowsWirelessVideoPlayback
        #endif

        #if WTF_PLATFORM_IOS_FAMILY && !WTF_PLATFORM_IOS_FAMILY_SIMULATOR && !WTF_PLATFORM_MACCATALYST
        setPrivateBoolProperty(
            player,
            forKey: "preventsSleepDuringVideoPlayback",
            setter: "_setPreventsSleepDuringVideoPlayback:",
            to: shouldDisableSleep
        )
        setPrivateBoolProperty(
            player,
            forKey: "preventsAutomaticBackgroundingDuringVideoPlayback",
            setter: "setPreventsAutomaticBackgroundingDuringVideoPlayback:",
            to: false
        )
        #endif

        player.volume = Float(m_volume)

        if m_muted {
            player.isMuted = true
        }

        applyAudibility(to: player)
    }

    @cxx
    @implementation
    func setMuted(_ muted: Bool) {
        if m_muted == muted {
            return
        }

        log(.Always, "MediaPlayerPrivateAVFoundationObjC::setMuted \(muted)")

        m_muted = muted
        updateAudibility()

        m_avPlayer.get()?.isMuted = muted
    }

    @cxx
    @implementation
    override func updateIsAudible() {
        updateAudibility()
    }

    // FIXME: Move this into updateIsAudible when Swift can call an @implementation member from another extension (no radar: not yet filed).
    private func updateAudibility() {
        // HLS can recreate its tracks while loading, briefly reporting that it
        // does not have audio. Suppressing audio rendering (or disconnecting from
        // system audio) in response perturbs AVFoundation's timebase, causing it
        // to seek into a still-unbuffered range. This leads to AVFoundation
        // restarting the loading process, recreating its tracks again and causing
        // a cycle. Break this cycle by waiting for HaveFutureData before
        // suppressing or disconnecting audio. This ensures that any timebase
        // perturbation in response to audio suppression occurs within a buffered
        // range.
        let hasAudio = hasAudioFromSwift()
        if !hasAudio && readyStateFromSwift() < .HaveFutureData {
            return
        }

        let isAudible = hasAudio && !m_muted && m_volume != 0
        let isAudibleChanged = m_isAudible != isAudible

        let suppressesAudioRendering = !isAudible && (!hasAudio || hasVideoFromSwift())
        let suppressesAudioRenderingChanged = m_suppressesAudioRendering != suppressesAudioRendering

        if !isAudibleChanged && !suppressesAudioRenderingChanged {
            return
        }

        // Only change the state of suppressesAudioRendering and
        // disconnectedFromSystemAudio when playback is paused, to
        // avoid the reconfiguring of video playback that AVFoundation
        // performs when these properties are changed. However,
        // ignore this check if becoming audible to ensure audio
        // rendering starts immediately. This method will be called
        // again by timeControlStatusDidChange().
        if suppressesAudioRendering && core.timeControlStatus() == AVPlayer.TimeControlStatus.playing.rawValue {
            return
        }

        log(
            .Always,
            "MediaPlayerPrivateAVFoundationObjC::updateIsAudible \(isAudible) suppressesAudioRendering = \(suppressesAudioRendering)"
        )
        m_isAudible = isAudible
        m_suppressesAudioRendering = suppressesAudioRendering

        guard let player = m_avPlayer.get() else {
            return
        }

        if m_isVideoPlayer && suppressesAudioRenderingChanged {
            setPrivateBoolProperty(
                player,
                forKey: "suppressesAudioRendering",
                setter: "_setSuppressesAudioRendering:",
                to: m_suppressesAudioRendering
            )
        }

        #if HAVE_AVPLAYER_DISCONNECTEDFROMSYSTEMAUDIO
        if isAudibleChanged {
            player.__setDisconnectedFromSystemAudio(!m_isAudible, completionHandler: nil)
        }
        #endif
    }

    private func applyAudibility(to player: AVPlayer) {
        if m_isVideoPlayer {
            setPrivateBoolProperty(
                player,
                forKey: "suppressesAudioRendering",
                setter: "_setSuppressesAudioRendering:",
                to: m_suppressesAudioRendering
            )
        }

        #if HAVE_AVPLAYER_DISCONNECTEDFROMSYSTEMAUDIO
        player.__setDisconnectedFromSystemAudio(!m_isAudible, completionHandler: nil)
        #endif
    }

    @cxx
    @implementation
    func setShouldDisableSleep(_ flag: Bool) {
        #if WTF_PLATFORM_IOS_FAMILY && !WTF_PLATFORM_IOS_FAMILY_SIMULATOR && !WTF_PLATFORM_MACCATALYST
        if let player = m_avPlayer.get() {
            setPrivateBoolProperty(
                player,
                forKey: "preventsSleepDuringVideoPlayback",
                setter: "_setPreventsSleepDuringVideoPlayback:",
                to: flag
            )
        }
        #endif
    }

    @cxx
    @implementation
    func setShouldDisableHDR(_ shouldDisable: Bool) {
        assert(WTF.isMainThread())

        guard let layer = m_videoLayer.get(), layer.responds(to: NSSelectorFromString(toneMapToStandardDynamicRangeSetter)) else {
            return
        }

        log(.Always, "MediaPlayerPrivateAVFoundationObjC::setShouldDisableHDR \(shouldDisable)")
        layer.setValue(NSNumber(value: shouldDisable), forKey: toneMapToStandardDynamicRangeKey)
    }

    #if ENABLE_WIRELESS_PLAYBACK_TARGET
    @cxx
    @implementation
    func setWirelessVideoPlaybackDisabled(_ disabled: Bool) {
        log(.Info, "MediaPlayerPrivateAVFoundationObjC::setWirelessVideoPlaybackDisabled \(disabled)")
        m_allowsWirelessVideoPlayback = !disabled
        m_avPlayer.get()?.allowsExternalPlayback = !disabled
    }

    @cxx
    @implementation
    func wirelessPlaybackTargetTypeValue() -> UInt8 {
        #if WTF_PLATFORM_IOS_FAMILY
        guard let player = m_avPlayer.get(), player.responds(to: NSSelectorFromString("externalPlaybackType")) else {
            return wirelessPlaybackTargetTypeNone
        }

        // AVPlayer's externalPlaybackType, an AVPlayerExternalPlaybackType (None, AirPlay, TVOut), is SPI.
        switch (player.value(forKey: "externalPlaybackType") as? NSNumber)?.intValue {
        case 1:
            return wirelessPlaybackTargetTypeAirPlay
        case 2:
            return wirelessPlaybackTargetTypeTVOut
        default:
            return wirelessPlaybackTargetTypeNone
        }
        #else
        guard m_avPlayer.get() != nil else {
            return wirelessPlaybackTargetTypeNone
        }
        return wirelessPlaybackTargetTypeAirPlay
        #endif
    }
    #endif
}

// MARK: Chapters, cues and metadata

// FIXME: Remove toMediaTime and call PAL::toMediaTime when WebKit makes PAL's MediaTimeAVFoundation.h importable from Swift.
// Built from the fields as PAL::toMediaTime() does: MediaTime's constructor makes a valid time without a scale infinite.
@inline(always)
func toMediaTime(_ time: CMTime) -> WTF.MediaTime {
    var flags: UInt8 = 0
    if time.flags.contains(.valid) {
        flags = UInt8(WTF.MediaTime.Valid)
        if time.flags.contains(.hasBeenRounded) {
            flags |= UInt8(WTF.MediaTime.HasBeenRounded)
        }
        if time.flags.contains(.positiveInfinity) {
            flags |= UInt8(WTF.MediaTime.PositiveInfinite)
        }
        if time.flags.contains(.negativeInfinity) {
            flags |= UInt8(WTF.MediaTime.NegativeInfinite)
        }
        if time.flags.contains(.indefinite) {
            flags |= UInt8(WTF.MediaTime.Indefinite)
        }
    }
    return WTF.MediaTime(time.value, UInt32(bitPattern: time.timescale), flags)
}

private func atLeastZero(_ time: WTF.MediaTime) -> WTF.MediaTime {
    WebCore.mediaTimeIsLessThan(time, WTF.MediaTime.zero) ? WTF.MediaTime.zero : time
}

extension WebCore.MediaPlayerPrivateAVFoundationObjC {
    @cxx
    @implementation
    func processChapterTracks() {
        assert(m_avAsset.get() != nil)
        guard let asset = m_avAsset.get() else {
            return
        }

        guard let locales = AVFoundationMember.availableChapterLocales(of: asset)?.availableChapterLocales else {
            return
        }

        for element in locales as [AnyObject] {
            guard let locale = element as? NSLocale else {
                continue
            }
            processChapterTrackFromSwift(locale)
        }
    }

    fileprivate func processCueBody(_ attributedStrings: NSArray?, _ nativeSamples: NSArray?, _ time: WTF.MediaTime) {
        assert(!WebCore.mediaTimeIsLessThan(time, WTF.MediaTime.zero))
        if let track = currentTextTrack().get().get() {
            track.processCue(attributedStrings as CFArray?, nativeSamples as CFArray?, time)
        } else {
            log(.Always, method: "processCue", ["no current text track"])
        }
    }

    fileprivate func selectLegibleOption(_ option: AVMediaSelectionOption?) {
        if let exception = WebCoreCatchingObjCException({
            if let group = mediaSelectionGroup(for: AVFoundationSoftLink.AVMediaCharacteristicLegible) {
                m_avPlayerItem.get()?.select(option, in: group)
            }
        }) {
            log(
                .Error,
                method: "setCurrentTextTrack",
                [
                    "exception thrown from -selectMediaOption:inMediaSelectionGroup: ", exception.name.rawValue, ", reason : ",
                    exception.reason ?? "",
                ]
            )
        }
    }

    @cxx
    @implementation
    override func setCurrentTextTrack(_ track: WebCore.InbandTextTrackPrivateAVF?) {
        if isCurrentTextTrackFromSwift(track) {
            return
        }

        log(.Always, method: "setCurrentTextTrack", ["selecting track with language ", track.map { makeLogString($0.language()) } ?? ""])

        guard let track else {
            storeCurrentTextTrackFromSwift(nil)
            selectLegibleOption(nil)
            setClosedCaptionDisplayEnabledFromSwift(false)
            return
        }

        storeCurrentTextTrackFromSwift(track)
        if track.textTrackCategory() == WebCore.InbandTextTrackPrivateAVF.LegacyClosedCaption {
            setClosedCaptionDisplayEnabledFromSwift(true)
        } else {
            selectLegibleOption(textTrackOptionFromSwift(track))
        }
    }

    fileprivate func deselectLegibleOption(in group: AVMediaSelectionGroup) {
        if let exception = WebCoreCatchingObjCException({ m_avPlayerItem.get()?.select(nil, in: group) }) {
            log(
                .Error,
                method: "processMediaSelectionOptions",
                [
                    "exception thrown from -selectMediaOption:inMediaSelectionGroup: ", exception.name.rawValue, ", reason : ",
                    exception.reason ?? "",
                ]
            )
        }
    }

    fileprivate func metadataGroupDidArriveBody(_ groups: NSArray?, _ currentTime: WTF.MediaTime) {
        guard let groups else {
            return
        }
        for element in groups {
            guard let group = AVFoundationClass.cast(element as AnyObject, to: AVFoundationClass.AVDateRangeMetadataGroup) else {
                continue
            }
            let groupStartDate = group.startDate.timeIntervalSince1970
            let groupEndDate = group.endDate?.timeIntervalSince1970 ?? 0
            let groupDuration = WTF.MediaTime.createWithDouble(groupEndDate - groupStartDate)

            // A manifest without a #EXT-X-PROGRAM-DATE-TIME won't have a start date, so if currentDate
            // is zero assume the metadata items start at the beginning of the stream.
            let currentDate = m_avPlayerItem.get()?.currentDate()?.timeIntervalSince1970 ?? 0
            let groupStartTime = currentDate != 0 ? groupStartDate - (currentDate - currentTime.toDouble()) : 0

            let groupCopy = NSMutableArray()
            let groupItems = AVFoundationMember.items(of: group)?.items ?? NSArray()
            for index in 0..<groupItems.count {
                guard let item = AVFoundationClass.cast(groupItems.object(at: index) as AnyObject, to: AVFoundationClass.AVMetadataItem),
                    let itemCopy = AVFoundationClass.cast(item.mutableCopy() as AnyObject, to: AVFoundationClass.AVMutableMetadataItem)
                else {
                    continue
                }
                if !itemCopy.time.flags.contains(.valid) {
                    itemCopy.time = CMTimeMakeWithSeconds(groupStartTime, preferredTimescale: Int32(WTF.MediaTime.DefaultTimeScale))
                }
                if !itemCopy.duration.flags.contains(.valid) {
                    itemCopy.duration = groupDuration.cmTime
                }
                groupCopy.add(itemCopy)
            }

            metadataDidArriveBody(groupCopy, currentTime)
        }
    }

    fileprivate func metadataDidArriveBody(_ metadata: NSArray?, _ mediaTime: WTF.MediaTime) {
        let items: NSArray? = (metadata as AnyObject?) is NSNull ? nil : metadata
        setCurrentMetaData(items)
        log(
            .Info,
            method: "metadataDidArrive",
            ["adding ", "\(items?.count ?? 0)", " at time ", makeLogString(mediaTime.toJSONString())]
        )

        #if ENABLE_DATACUE_VALUE
        if seekingFromSwift() {
            return
        }

        if m_metadataTrack.get() == nil {
            processMetadataTrack()
        }
        guard let metadataTrack = m_metadataTrack.get() else {
            preconditionFailure("processMetadataTrack makes the metadata track")
        }
        guard let items else {
            metadataTrack.updatePendingCueEndTimes(mediaTime)
            return
        }

        // Set the duration of all incomplete cues before adding new ones.
        var earliestStartTime = WTF.MediaTime.positiveInfinite
        struct Entry {
            let item: AVFoundation.AVMetadataItem
            let start: WTF.MediaTime
        }
        var entries: [Entry] = []
        entries.reserveCapacity(items.count)
        for index in 0..<items.count {
            guard let item = AVFoundationClass.cast(items.object(at: index) as AnyObject, to: AVFoundationClass.AVMetadataItem) else {
                continue
            }
            let time = item.time
            let start = atLeastZero(toMediaTime(time))
            if WebCore.mediaTimeIsLessThan(start, earliestStartTime) {
                earliestStartTime = start
            }
            entries.append(Entry(item: item, start: time.flags.contains(.valid) ? start : WTF.MediaTime()))
        }
        metadataTrack.updatePendingCueEndTimes(earliestStartTime)

        for entry in entries {
            let item = entry.item
            let start = entry.start
            let duration = item.duration
            let hasFiniteDuration = duration.flags.contains(.valid) && CMTimeGetSeconds(duration) > 0.001
            let end = hasFiniteDuration ? start + toMediaTime(duration) : WTF.MediaTime.positiveInfinite

            addMetadataCue(metadataTrack, item, start, end)
        }
        #endif
    }
}

// FIXME: Make this a member when a @cxx @implementation member can take an Objective-C object parameter (no radar: not yet filed).
@_expose(Cxx)
func processCue(
    _ player: WebCore.MediaPlayerPrivateAVFoundationObjC,
    _ attributedStrings: borrowing NSArray?,
    _ nativeSamples: borrowing NSArray?,
    _ time: WTF.MediaTime
) {
    player.processCueBody(copy attributedStrings, copy nativeSamples, time)
}

// FIXME: Make this a member when a @cxx @implementation member can take an Objective-C object parameter (no radar: not yet filed).
@_expose(Cxx)
func metadataDidArrive(_ player: WebCore.MediaPlayerPrivateAVFoundationObjC, _ metadata: borrowing NSArray?, _ time: WTF.MediaTime) {
    player.metadataDidArriveBody(copy metadata, time)
}

// FIXME: Make this a member when a @cxx @implementation member can take an Objective-C object parameter (no radar: not yet filed).
@_expose(Cxx)
func metadataGroupDidArrive(_ player: WebCore.MediaPlayerPrivateAVFoundationObjC, _ groups: borrowing NSArray?, _ time: WTF.MediaTime) {
    player.metadataGroupDidArriveBody(copy groups, time)
}

extension WebCore.MediaPlayerPrivateAVFoundationObjC {
    @cxx
    @implementation
    func trackEnabledDidChange(_ enabled: Bool) {
        self.tracksChanged()
        updateStates()
    }

    /// Resets the current text track's cue values.
    @cxx
    @implementation
    public func flushCues() {
        log(.Info, method: "flushCues")
        currentTextTrack().get().get()?.resetCueValues()
    }

    #if ENABLE_DATACUE_VALUE
    @cxx
    @implementation
    func processMetadataTrack() {
        if m_metadataTrack.get() != nil {
            return
        }

        let metadataTrack = WebCore.InbandMetadataTextTrackPrivateAVF.create(.Metadata, m_currentTextTrackID, .Data).ptr()
        m_currentTextTrackID += 1
        m_metadataTrack = .init(metadataTrack)
        metadataTrack.setInBandMetadataTrackDispatchType(WTF.String("com.apple.streaming"))
        mediaPlayerFromSwift()?.addTextTrack(metadataTrack)
    }
    #endif
}

// MARK: Asset creation

extension WebCore.MediaPlayerPrivateAVFoundationObjC {
    fileprivate func createAndAttachAsset(for url: WTF.URL, options: NSMutableDictionary) -> Bool {
        if !makeAsset(for: url, options: options, isRetry: false) {
            if !makeAsset(for: conformFragmentIdentifierForURL(url), options: options, isRetry: true) {
                return false
            }
        }

        core.attachLoaderDelegate(to: m_avAsset.get()?.resourceLoader)
        attachResourceLoaderSession()
        core.observeChapters(of: m_avAsset.get())

        m_haveCheckedPlayability = false

        attachAVObjectsToCore()
        checkPlayability()
        return true
    }

    private func makeAsset(for url: WTF.URL, options: NSMutableDictionary, isRetry: Bool) -> Bool {
        let assetURL = canonicalURL(url)
        if let exception = WebCoreCatchingObjCException({ createAVURLAsset(assetURL, options) }) {
            if isRetry {
                assertionFailure()
            }
            log(
                .Error,
                method: "createAVAssetForURL",
                [
                    "-[AVURLAssetInstance initWithURL:nsURL.get() options:] threw "
                        + (isRetry ? "a second exception, bailing: " : "an exception: "),
                    exception.name.rawValue, ", reason : ", exception.reason ?? "",
                ]
            )
            return false
        }
        return true
    }

    @cxx
    @implementation
    override func createAVAssetForURL(_ url: WTF.URL) {
        if m_avAsset.get() != nil || m_createAssetPending {
            return
        }

        m_createAssetPending = true
        let options = NSMutableDictionary()

        #if WTF_PLATFORM_IOS_FAMILY
        createAVAssetForURLWithCookies(url, options)
        #else
        createAVAssetForURL(url, options)
        #endif
    }

    @cxx
    @implementation
    override func sizeChanged() {
        if m_avAsset.get() == nil {
            return
        }

        updateRotationSession()
        let core = core
        setNaturalSizeFromSwift(WebCore.FloatSize(core.presentationWidth(), core.presentationHeight()))
    }

    @cxx
    @implementation
    func firstFrameAvailableDidChange(_ isReady: Bool) {
        log(.Always, method: "firstFrameAvailableDidChange", ["\(isReady)"])

        m_cachedIsReadyForDisplay = isReady
        if !hasVideoFromSwift() && isReady {
            self.tracksChanged()
        }
        updateStates()
    }

    @cxx
    @implementation
    override func assetErrorCode() -> Int {
        guard let asset = m_avAsset.get(), let error = keyStatus(of: asset, forKey: "playable").error else {
            return 0
        }

        return error.code
    }

    @cxx
    @implementation
    static func isAvailable() -> Bool {
        AVFoundationFrameworkIsAvailable && CoreMediaFrameworkIsAvailable
    }

    @cxx
    @implementation
    override func resolvedURLChanged() {
        // FIXME: Read AVAsset.resolvedURL directly when it is declared in a header that Swift imports, not only in MediaPlayerPrivateAVFoundationObjC.mm.
        if let url = m_avAsset.get()?.value(forKey: "resolvedURL") as? NSURL {
            setResolvedURLFromSwift(WTF.URL(url))
        } else {
            setResolvedURLFromSwift(WTF.URL())
        }
    }

    @cxx
    @implementation
    func didPassCORSAccessCheck() -> Bool {
        // FIXME: Read AVAssetResourceLoader.URLSession directly when AVFoundationSPI.h declares its SPI under modules.
        if let session = m_avAsset.get()?.resourceLoader.value(forKey: "URLSession") as? WebCoreNSURLSession {
            return session.didPassCORSAccessChecks
        }
        return false
    }
}

// FIXME: Move this forwarder to Swift when an @cxx @implementation member can take Objective-C typed parameters (no radar: not yet filed).
@_expose(Cxx)
func createAssetForURL(
    _ player: WebCore.MediaPlayerPrivateAVFoundationObjC,
    _ url: consuming WTF.URL,
    _ options: NSMutableDictionary
) -> Bool {
    player.createAVAsset(for: url, options: options)
}

// On some versions of macOS, Photos.framework has overriden utility methods from AVFoundation that cause
// a exception to be thrown when parsing fragment identifiers from a URL. Their implementation requires
// an even number of components when splitting the fragment identifier with separator characters ['&','='].
// Work around this broken implementation by pre-parsing the fragment and ensuring that it meets their
// criteria. Problematic strings from the TC0051.html test include "t=3&", and this problem generally is
// with subtrings between the '&' character not including an equal sign.
private func conformFragmentIdentifierForURL(_ url: WTF.URL) -> WTF.URL {
    #if !WTF_PLATFORM_MAC
    assertionFailure()
    return url
    #else
    let fragmentIdentifier: WTF.String = url.fragmentIdentifier().toString()
    var fragment: [UInt16] = []
    if fragmentIdentifier.is8Bit() {
        let characters: Span<WTF.Latin1Character> = fragmentIdentifier.span8()
        for index in characters.indices {
            fragment.append(UInt16(characters[index].value))
        }
    } else {
        let characters: Span<UInt16> = fragmentIdentifier.checkedSpan16()
        for index in characters.indices {
            fragment.append(characters[index])
        }
    }

    let ampersand = UInt16(UInt8(ascii: "&"))
    let equalsSign = UInt16(UInt8(ascii: "="))
    var replacement: [UInt16] = []
    var hasInvalidFragmentIdentifier = false
    for parameter in fragment.split(separator: ampersand, omittingEmptySubsequences: false) {
        if parameter.count(where: { $0 == equalsSign }) != 1 {
            hasInvalidFragmentIdentifier = true
            continue
        }
        if !replacement.isEmpty {
            replacement.append(ampersand)
        }
        replacement.append(contentsOf: parameter)
    }

    if !hasInvalidFragmentIdentifier {
        return url
    }

    var validURL = url
    if replacement.isEmpty {
        validURL.removeFragmentIdentifier()
    } else {
        let replacementFragmentIdentifier = WTF.makeStringFromUTF16Characters(replacement.span)
        // Safety: the view of replacementFragmentIdentifier doesn't outlive the call, which copies it.
        unsafe validURL.setFragmentIdentifier(WTF.StringView(replacementFragmentIdentifier))
    }
    return validURL
    #endif
}

private func ensureAssetCacheExists(_ path: WTF.String) -> AVFoundation.AVAssetCache? {
    if path.isEmpty() {
        return nil
    }

    let fileType = WTF.FileSystemImpl.fileTypeFollowingSymlinks(path).value
    if let fileType, fileType != .Directory {
        // Non-directory file already exists at the path location; bail.
        assertionFailure()
        return nil
    }

    if fileType == nil && !WTF.FileSystemImpl.makeAllDirectories(path) {
        // Could not create a directory at the specified location; bail.
        assertionFailure()
        return nil
    }

    return makeAssetCache(path)
}

extension WebCore.PlatformTextTrackData.TrackKind {
    fileprivate var mediaCharacteristics: [AVMediaCharacteristic] {
        // FIXME: Match these to correct types:
        switch self {
        case .Description:
            return [
                AVFoundationSoftLink.AVMediaCharacteristicTranscribesSpokenDialogForAccessibility,
                AVFoundationSoftLink.AVMediaCharacteristicDescribesMusicAndSoundForAccessibility,
            ]
        case .Forced:
            return [AVFoundationSoftLink.AVMediaCharacteristicContainsOnlyForcedSubtitles]
        default:
            return [AVFoundationSoftLink.AVMediaCharacteristicTranscribesSpokenDialogForAccessibility]
        }
    }
}

private func canonicalURL(_ url: borrowing WTF.URL) -> Foundation.URL? {
    if url.isEmpty() {
        return WTF.URL.emptyNSURL()
    }

    guard let nsURL: Foundation.URL = url.createNSURL().get() else {
        return nil
    }
    return WebCore.URLByCanonicalizingURL(nsURL)
}

extension WebCore.MediaPlayerPrivateAVFoundationObjC {
    fileprivate func createAVAsset(for url: WTF.URL, options: NSMutableDictionary) -> Bool {
        log(.Always, method: "createAVAssetForURL")

        guard let player = mediaPlayerFromSwift() else {
            return true
        }

        m_createAssetPending = false

        if m_avAsset.get() != nil {
            return true
        }

        let referenceRestrictions: AVAssetReferenceRestrictions = [.forbidRemoteReferenceToLocal, .forbidLocalReferenceToRemote]
        options[AVFoundationSoftLink.AVURLAssetReferenceRestrictionsKey] = NSNumber(value: referenceRestrictions.rawValue)

        if shouldEnableInheritURIQueryComponent {
            options[AVFoundationSoftLink.AVURLAssetInheritURIQueryComponentFromReferencingURIKey] = true
        }

        if let key = AVFoundationSoftLink.AVURLAssetUseClientURLLoadingExclusively {
            options[key] = true
        }
        #if WTF_PLATFORM_IOS_FAMILY
        setIOSFamilyAssetOptions(player, options)
        #endif
        options[AVFoundationSoftLink.AVAssetPrefersSandboxedParsingOptionKey] = true

        if player.inPrivateBrowsingMode(), let key = AVFoundationSoftLink.AVURLAssetDoNotLogURLsKey {
            options[key] = true
        }

        var type = player.contentMIMEType()

        if !type.isEmpty() && !player.contentMIMETypeWasInferredFromExtension() {
            // FIXME: Remove that check once AVFoundation allows it (rdar://163119790). This should also not be restricted to blobs.
            if type == WTF.String("application/ogg") {
                type = WTF.String("audio/ogg")
            }

            let codecs = player.contentTypeCodecs()
            if !codecs.isEmpty() {
                options[AVFoundationSoftLink.AVURLAssetOutOfBandMIMETypeKey] = NSString(
                    format: "%@; codecs=\"%@\"",
                    type.createNSString().get() ?? "",
                    codecs.createNSString().get() ?? ""
                )
            } else {
                options[AVFoundationSoftLink.AVURLAssetOutOfBandMIMETypeKey] = type.createNSString().get() ?? ""
            }
        }

        let outOfBandTrackSources = player.outOfBandTrackSources()
        if !outOfBandTrackSources.isEmpty() {
            var outOfBandTracks: [[Swift.String: Any]] = []
            for source in outOfBandTrackSources {
                let trackSource = source.get().data()
                let mediaCharacteristics =
                    WebCore.MediaPlayerPrivateAVFoundationObjC.captionManualSelectionMode()
                    ? [AVFoundationSoftLink.AVMediaCharacteristicIsAuxiliaryContent] : trackSource.m_kind.mediaCharacteristics
                outOfBandTracks.append([
                    AVFoundationSoftLink.AVOutOfBandAlternateTrackDisplayNameKey: trackSource.m_label.createNSString().get() ?? "",
                    AVFoundationSoftLink.AVOutOfBandAlternateTrackExtendedLanguageTagKey: trackSource.m_language.createNSString().get()
                        ?? "",
                    AVFoundationSoftLink.AVOutOfBandAlternateTrackIsDefaultKey: trackSource.m_isDefault,
                    AVFoundationSoftLink.AVOutOfBandAlternateTrackIdentifierKey: Swift.String(trackSource.m_uniqueId),
                    AVFoundationSoftLink.AVOutOfBandAlternateTrackSourceKey: trackSource.m_url.createNSString().get() ?? "",
                    AVFoundationSoftLink.AVOutOfBandAlternateTrackMediaCharactersticsKey: mediaCharacteristics,
                ])
            }

            options[AVFoundationSoftLink.AVURLAssetOutOfBandAlternateTracksKey] = outOfBandTracks
        }

        let usePersistentCache = player.shouldUsePersistentCache()
        options[AVFoundationSoftLink.AVURLAssetUsesNoPersistentCacheKey] = !usePersistentCache

        if usePersistentCache {
            if let assetCache = ensureAssetCacheExists(player.mediaCacheDirectory()) {
                options[AVFoundationSoftLink.AVURLAssetCacheKey] = assetCache
            } else {
                options[AVFoundationSoftLink.AVURLAssetUsesNoPersistentCacheKey] = false
            }
        }

        Self.setAllowedMediaTypes(player, options)

        return createAndAttachAsset(for: url, options: options)
    }
}

// MARK: Media cache

extension WebCore.MediaPlayerPrivateAVFoundationObjC {
    /// The origins that have entries in the media cache at the path.
    @cxx
    @implementation
    public static func originsInMediaCache(_ path: WTF.String) -> WebCore.SecurityOriginDataHashSet {
        var origins = WebCore.SecurityOriginDataHashSet()
        guard let assetCache = makeAssetCache(path) else {
            return origins
        }

        for case let key as NSString in assetCache.allKeys() ?? [] {
            if let origin = originOfMediaCacheKey(key) {
                addOrigin(origin, to: &origins)
            }
        }
        return origins
    }

    /// Removes the entries of the media cache at the path that were modified since the time.
    @cxx
    @implementation
    public static func clearMediaCache(_ path: WTF.String, _ modifiedSince: WTF.WallTime) {
        guard let assetCache = makeAssetCache(path) else {
            return
        }

        let modifiedSinceSeconds = modifiedSince.secondsSinceEpoch().value()
        for case let key as NSString in assetCache.allKeys() ?? [] {
            let keyString = key as Swift.String
            if toSystemClockSeconds(assetCache.lastModifiedDateOfEntry(forKey: keyString)) > modifiedSinceSeconds {
                assetCache.removeEntry(forKey: keyString)
            }
        }

        let fileManager = FileManager.default
        let url: Foundation.URL? = assetCache.url
        guard let baseURL = url else {
            return
        }

        if modifiedSinceSeconds <= 0 {
            try? fileManager.removeItem(at: baseURL)
            return
        }

        let propertyKeys: [URLResourceKey] = [.nameKey, .contentModificationDateKey, .isRegularFileKey]
        let propertyKeySet = Set(propertyKeys)
        guard
            let enumerator = fileManager.enumerator(
                at: baseURL,
                includingPropertiesForKeys: propertyKeys,
                options: .skipsSubdirectoryDescendants,
                errorHandler: nil
            )
        else {
            return
        }

        var urlsToDelete: [Foundation.URL] = []
        for case let fileURL as Foundation.URL in enumerator {
            guard let attributes = try? fileURL.resourceValues(forKeys: propertyKeySet),
                let name = attributes.name, (name as NSString).hasPrefix("CachedMedia-"),
                attributes.isRegularFile == true,
                !(toSystemClockSeconds(attributes.contentModificationDate) <= modifiedSinceSeconds)
            else {
                continue
            }
            urlsToDelete.append(fileURL)
        }

        for fileURL in urlsToDelete {
            try? fileManager.removeItem(at: fileURL)
        }
    }

    /// Removes the entries of the media cache at the path that belong to the origins.
    @cxx
    @implementation
    public static func clearMediaCacheForOrigins(_ path: WTF.String, _ origins: WebCore.SecurityOriginDataHashSet) {
        guard let assetCache = makeAssetCache(path) else {
            return
        }

        for case let key as NSString in assetCache.allKeys() ?? [] {
            if let origin = originOfMediaCacheKey(key), origins.contains(origin) {
                assetCache.removeEntry(forKey: key as Swift.String)
            }
        }
    }
}

private func makeAssetCache(_ path: borrowing WTF.String) -> AVFoundation.AVAssetCache? {
    if path.isEmpty() {
        return nil
    }
    let url = Foundation.URL(fileURLWithPath: makeLogString(path), isDirectory: true)
    return AVFoundationClass.AVAssetCache.init(url: url)
}

private func toSystemClockSeconds(_ date: Foundation.Date?) -> Double {
    assert(date != nil)
    return date?.timeIntervalSince1970 ?? 0
}

private func addOrigin(_ origin: WebCore.SecurityOriginData, to origins: inout WebCore.SecurityOriginDataHashSet) {
    // Safety: the AddResult's iterator is discarded at once.
    _ = unsafe origins.add(origin)
}

private func originOfMediaCacheKey(_ key: NSString) -> WebCore.SecurityOriginData? {
    // Safety: nil is the constructor's default text encoding.
    let keyAsURL = unsafe WTF.URL(makeWTFString(key), nil)
    guard keyAsURL.isValid() else {
        return nil
    }
    return WebCore.SecurityOriginData.fromURL(keyAsURL)
}

// MARK: Key system

extension WebCore.MediaPlayerPrivateAVFoundationObjC {
    /// Whether the key system supports the MIME type.
    @cxx
    @implementation
    public static func supportsKeySystem(_ keySystem: WTF.String, _ mimeType: WTF.String) -> Bool {
        #if ENABLE_LEGACY_ENCRYPTED_MEDIA
        if keySystem.isEmpty() {
            return false
        }

        if equalLettersIgnoringASCIICase(keySystem, "org.w3c.clearkey") && !mimeType.isEmpty()
            && !equalLettersIgnoringASCIICase(mimeType, "application/x-mpegurl")
        {
            return false
        }

        if !Self.keySystemIsSupported(keySystem) {
            return false
        }

        return mimeType.isEmpty() || Self.canDecodeMIMEType(mimeType) != .IsNotSupported
        #else
        return false
        #endif
    }

    #if ENABLE_LEGACY_ENCRYPTED_MEDIA
    /// Whether the key system is one that this engine supports.
    @cxx
    @implementation
    public static func keySystemIsSupported(_ keySystem: WTF.String) -> Bool {
        equalLettersIgnoringASCIICase(keySystem, "com.apple.fps")
            || equalsIgnoringASCIICase(keySystem, toLowercase: "com.apple.fps.1_0")
            || equalLettersIgnoringASCIICase(keySystem, "org.w3c.clearkey")
    }
    #endif
}

#if ENABLE_LEGACY_ENCRYPTED_MEDIA
// WTF::equalIgnoringASCIICase(string, literal) for a lowercase literal: the same length, and each code unit equal to the literal's
// once A-Z is lowercased, which is not the 0x20 bit set: _ (0x5F) stays itself.
private func equalsIgnoringASCIICase(_ string: borrowing WTF.String, toLowercase literal: Swift.String) -> Bool {
    let expected: Span<UInt8> = literal.utf8.span
    guard Int(string.length()) == expected.count else {
        return false
    }
    if string.is8Bit() {
        let characters: Span<WTF.Latin1Character> = string.span8()
        for index in expected.indices where asciiLowercased(UInt16(characters[index].value)) != UInt16(expected[index]) {
            return false
        }
    } else {
        let characters: Span<UInt16> = string.checkedSpan16()
        for index in expected.indices where asciiLowercased(characters[index]) != UInt16(expected[index]) {
            return false
        }
    }
    return true
}

private func asciiLowercased(_ unit: UInt16) -> UInt16 {
    (0x41...0x5A).contains(unit) ? unit | 0x20 : unit
}
#endif

// MARK: Video layer and video output

extension WebCore.MediaPlayerPrivateAVFoundationObjC {
    @cxx
    @implementation
    override func createContextVideoRenderer() {
        createVideoOutput()
    }

    @cxx
    @implementation
    override func destroyContextVideoRenderer() {
        destroyVideoOutput()
    }

    @cxx
    @implementation
    func createVideoLayerOnMainThread() {
        assert(WTF.isMainThread())
        if m_avPlayer.get() == nil || m_haveBeenAskedToCreateLayer {
            return
        }
        m_haveBeenAskedToCreateLayer = true

        if m_videoLayer.get() == nil {
            createAVPlayerLayer()
        }

        if m_videoOutput.get() == nil {
            createVideoOutput()
        }
    }

    @cxx
    @implementation
    func createAVPlayerLayer() {
        assert(WTF.isMainThread())
        if m_avPlayer.get() == nil {
            return
        }

        guard let player = mediaPlayerFromSwift() else {
            return
        }

        log(.Always, method: "createAVPlayerLayer")

        let layer = AVFoundationClass.AVPlayerLayer.init()
        m_videoLayer = .init(layer)

        layer.name = "MediaPlayerPrivate AVPlayerLayer"
        attachAVObjectsToCore()
        updateVideoLayerGravity()
        layer.contentsScale = CGFloat(player.playerContentsScale())
        #if HAVE_SUPPORT_HDR_DISPLAY_APIS
        WebCore.layerDynamicRangeLimitSetter(player.platformDynamicRangeLimit())(layer)
        #endif
        m_videoLayerManager.get().setVideoLayer(layer, WebCore.FloatSize(player.presentationSize()))

        #if WTF_PLATFORM_IOS_FAMILY && !WTF_PLATFORM_WATCHOS && !WTF_PLATFORM_APPLETV
        setPIPModeEnabled(layer, player.fullscreenMode() & videoFullscreenModePictureInPicture != 0)
        #endif

        updateLayerAttachment()

        #if HAVE_SPATIAL_TRACKING_LABEL
        updateSpatialTrackingLabel()
        #endif
        setNeedsRenderingModeChangedFromSwift()
    }

    @cxx
    @implementation
    override func destroyVideoLayer() {
        assert(WTF.isMainThread())
        guard let layer = m_videoLayer.get() else {
            return
        }

        log(.Always, method: "destroyVideoLayer")

        m_videoLayer = .init(nil)
        attachAVObjectsToCore()
        layer.player = nil
        m_videoLayerManager.get().didDestroyVideoLayer()

        m_haveBeenAskedToCreateLayer = false

        #if HAVE_SPATIAL_TRACKING_LABEL
        updateSpatialTrackingLabel()
        #endif
        setNeedsRenderingModeChangedFromSwift()
    }

    #if ENABLE_VIDEO_PRESENTATION_MODE
    @cxx
    @implementation
    func setVideoFullscreenGravity(_ gravity: WebCore.MediaPlayerVideoGravity) {
        m_videoFullscreenGravity = gravity
        let animated = true
        updateVideoLayerGravity(animated)
    }

    @cxx
    @implementation
    func setVideoFullscreenMode(_ mode: UInt32) {
        #if WTF_PLATFORM_IOS_FAMILY && !WTF_PLATFORM_WATCHOS
        assert(WTF.isMainThread())

        if let videoLayer = m_videoLayer.get() {
            setPIPModeEnabled(videoLayer, mode & videoFullscreenModePictureInPicture != 0)
        }
        updateDisableExternalPlaybackBody()
        #endif
    }

    @cxx
    @implementation
    func videoFullscreenStandbyChanged() {
        #if WTF_PLATFORM_IOS_FAMILY && !WTF_PLATFORM_WATCHOS
        updateDisableExternalPlaybackBody()
        #endif
    }
    #endif

    @cxx
    @implementation
    func hasVideoFullscreenLayer() -> Bool {
        #if ENABLE_VIDEO_PRESENTATION_MODE
        m_videoLayerManager.get().videoFullscreenLayer() != nil
        #else
        false
        #endif
    }

    @cxx
    @implementation
    override func platformPageIsVisibleChanged(_ visible: Bool) {
        #if HAVE_SPATIAL_TRACKING_LABEL
        updateSpatialTrackingLabel()
        #endif
        updateLayerAttachment()
    }

    @cxx
    @implementation
    override func platformViewportVisibilityChanged(_ visibility: WebCore.MediaPlayerViewportVisibility) {
        updateLayerAttachment()
    }
}

extension WebCore.MediaPlayerPrivateAVFoundationObjC {
    @cxx
    @implementation
    override func hasAvailableVideoFrame() -> Bool {
        if currentRenderingModeFromSwift() == .toLayer {
            return m_cachedIsReadyForDisplay
        }

        if let videoOutput = m_videoOutput.get(), Self.lastPixelBuffer(self) != nil || videoOutput.hasImageForTime(currentTimeFromSwift()) {
            return true
        }

        return m_videoFrameHasDrawn
    }

    @cxx
    @implementation
    func createVideoOutput() {
        log(.Info, method: "createVideoOutput")

        guard let item = m_avPlayerItem.get(), m_videoOutput.get() == nil else {
            return
        }

        m_videoOutput = WebCore.QueuedVideoOutput.create(item, m_avPlayer.get())
        assert(m_videoOutput.get() != nil)
        guard let videoOutput = m_videoOutput.get() else {
            log(.Error, method: "createVideoOutput", ["-[AVPlayerItemVideoOutput initWithPixelBufferAttributes:] failed!"])
            return
        }
        addCurrentImageChangedObserversFromSwift(videoOutput)

        setNeedsRenderingModeChangedFromSwift()
    }

    @cxx
    @implementation
    func destroyVideoOutput() {
        guard let videoOutput = m_videoOutput.get() else {
            return
        }

        log(.Info, method: "destroyVideoOutput")

        videoOutput.invalidate()
        m_videoOutput = .init()

        m_videoFrameMetadata = .init()

        setNeedsRenderingModeChangedFromSwift()
    }

    @cxx
    @implementation
    func videoOutputHasAvailableFrame() -> Bool {
        guard let item = m_avPlayerItem.get(), readyStateFromSwift() >= .HaveCurrentData else {
            return false
        }

        if m_lastImage.get() != nil {
            return true
        }

        createVideoOutput()
        guard let videoOutput = m_videoOutput.get() else {
            return false
        }
        return videoOutput.hasImageForTime(toMediaTime(item.currentTime()))
    }

    @cxx
    @implementation
    func outputMediaDataWillChange() {
        checkNewVideoFrameMetadata()
    }

    @cxx
    @implementation
    func checkNewVideoFrameMetadata() {
        if !m_isGatheringVideoFrameMetadata {
            return
        }

        if !updateLastPixelBuffer(), !m_videoFrameMetadata.has_value() {
            return
        }

        notifyNewVideoFrameMetadata()
    }

    @cxx
    @implementation
    func updateLastPixelBuffer() -> Bool {
        if m_avPlayerItem.get() == nil {
            return false
        }

        m_haveBeenAskedToPaint = true

        if m_videoOutput.get() == nil {
            createVideoOutput()
        }

        guard let videoOutput = m_videoOutput.get() else {
            return false
        }

        let currentTime = currentTimeFromSwift()

        if !videoOutput.hasImageForTime(currentTime) {
            return false
        }

        var entry = videoOutput.takeVideoFrameEntryForTime(currentTime)
        swap(&m_lastPixelBuffer, &entry.pixelBuffer)
        entry.pixelBuffer = .init()

        if m_isGatheringVideoFrameMetadata {
            let presentationTime = WTF.MonotonicTime.now().secondsSinceEpoch().seconds() - (currentTime - entry.displayTime).toDouble()
            let pixelBuffer = Self.lastPixelBuffer(self)
            m_sampleCount &+= 1
            var metadata = WebCore.VideoFrameMetadata()
            metadata.presentationTime = presentationTime
            metadata.expectedDisplayTime = presentationTime
            metadata.width = UInt32(truncatingIfNeeded: pixelBuffer.map(CVPixelBufferGetWidth) ?? 0)
            metadata.height = UInt32(truncatingIfNeeded: pixelBuffer.map(CVPixelBufferGetHeight) ?? 0)
            metadata.mediaTime = entry.displayTime.toDouble()
            metadata.presentedFrames = UInt32(truncatingIfNeeded: m_sampleCount)
            m_videoFrameMetadata = WebCore.OptionalVideoFrameMetadata(metadata)
        }

        rotateLastPixelBuffer()

        if Bool(fromCxx: m_resourceOwner), let pixelBuffer = Self.lastPixelBuffer(self), let surface = ioSurface(of: pixelBuffer) {
            WebCore.IOSurface.setOwnershipIdentity(surface, m_resourceOwner)
        }

        m_lastImage = .init()
        return true
    }

    @cxx
    @implementation
    func stopVideoFrameMetadataGathering() {
        m_isGatheringVideoFrameMetadata = false
        m_videoFrameMetadata = .init()

        if let observer = m_videoFrameMetadataGatheringObserver.get() {
            m_avPlayer.get()?.removeTimeObserver(observer)
            m_videoFrameMetadataGatheringObserver = .init(nil)
        }
    }
}

#if HAVE_AVPLAYER_VIDEORANGEOVERRIDE
private func videoRange(for mode: WebCore.DynamicRangeMode) -> NSString? {
    switch mode {
    case .None:
        return nil
    case .Standard:
        return AVFoundationSoftLink.AVVideoRangeSDR.map { $0 as NSString }
    case .HLG:
        return AVFoundationSoftLink.AVVideoRangeHLG.map { $0 as NSString }
    case .HDR10:
        return AVFoundationSoftLink.AVVideoRangeHDR10.map { $0 as NSString }
    case .DolbyVisionPQ:
        return AVFoundationSoftLink.AVVideoRangeDolbyVisionPQ.map { $0 as NSString }
    @unknown default:
        assertionFailure()
        return nil
    }
}
#endif

// MARK: Tracks

extension WebCore.MediaPlayerPrivateAVFoundationObjC {
    @cxx
    @implementation
    override func tracksChanged() {
        let primaryAudioTrackLanguage = m_languageOfPrimaryAudioTrack
        m_languageOfPrimaryAudioTrack = WTF.String()

        guard let asset = m_avAsset.get() else {
            return
        }

        setDelayCharacteristicsChangedNotificationFromSwift(true)

        var hasCaptions = false

        // This is called whenever the tracks collection changes so cache hasVideo and hasAudio since we are
        // asked about those fairly fequently.
        if m_avPlayerItem.get() == nil {
            // We don't have a player item yet, so check with the asset because some assets support inspection
            // prior to becoming ready to play.
            let firstEnabledVideoTrack = firstEnabledTrack(
                item: m_avPlayerItem.get(),
                asset: asset,
                characteristic: AVFoundationSoftLink.AVMediaCharacteristicVisual
            )
            setHasVideoFromSwift(firstEnabledVideoTrack != nil)
            setHasAudioFromSwift(
                firstEnabledTrack(
                    item: m_avPlayerItem.get(),
                    asset: asset,
                    characteristic: AVFoundationSoftLink.AVMediaCharacteristicAudible
                ) != nil
            )
            let size = firstEnabledVideoTrack.map { WebCore.transformedNaturalSize($0) } ?? WebCore.FloatSize()
            // For videos with rotation tag set, the transformation above might return a CGSize instance with negative width or height.
            // See https://bugs.webkit.org/show_bug.cgi?id=172648.
            let width = size.width() < 0 ? -size.width() : size.width()
            let height = size.height() < 0 ? -size.height() : size.height()
            core.presentationSizeDidChange(width, height)
        } else {
            let cachedTracks = summarizeCachedTracks(m_cachedTracks.get())
            var hasVideo = cachedTracks.hasEnabledVideo
            var hasAudio = cachedTracks.hasEnabledAudio

            updateAudioTracks(from: cachedTracks.audio)
            updateVideoTracks(from: cachedTracks.video)

            hasAudio = hasAudio || m_audibleGroup.get()?.selectedOption().get() != nil
            hasVideo = hasVideo || m_visualGroup.get()?.selectedOption().get() != nil

            // HLS streams will occasionally recreate all their tracks; during seek and after
            // buffering policy changes. "debounce" notifications which result in no enabled
            // audio tracks by also taking AVPlayerItem.hasEnabledAudio into account when determining
            // whethere there is any audio present.
            let core = core
            hasAudio = hasAudio || core.hasEnabledAudio()

            // Always says we have video if the AVPlayerLayer is ready for display to work around
            // an AVFoundation bug which causes it to sometimes claim a track is disabled even
            // when it is not. Also say we have video if AVPlayerItem's `hasEnabledVideo` is true,
            // as an AVAssetTrack will sometimes disappear briefly and reappear when `hasEnabledVideo`
            // doesn't change.
            setHasVideoFromSwift(hasVideo || m_cachedIsReadyForDisplay || core.hasEnabledVideo())

            setHasAudioFromSwift(hasAudio)
            #if ENABLE_DATACUE_VALUE
            if cachedTracks.hasEnabledMetadata {
                processMetadataTrack()
            }
            #endif
        }

        if let legibleGroup = mediaSelectionGroup(for: AVFoundationSoftLink.AVMediaCharacteristicLegible),
            m_cachedTracks.get() != nil
        {
            hasCaptions = (playableLegibleOptionsFromSwift(legibleGroup)?.count ?? 0) != 0
            if hasCaptions {
                processMediaSelectionOptions()
            }
        }

        setHasClosedCaptionsFromSwift(hasCaptions)

        log(
            .Always,
            method: "tracksChanged",
            ["has video = ", "\(hasVideoFromSwift())", ", has audio = ", "\(hasAudioFromSwift())", ", has captions = ", "\(hasCaptions)"]
        )

        self.sizeChanged()

        if !(primaryAudioTrackLanguage == languageOfPrimaryAudioTrack()) {
            characteristicsChangedFromSwift()
        }

        #if ENABLE_WEB_AUDIO && USE_MEDIATOOLBOX
        if let provider = m_provider.get() {
            provider.setAudioTrack(
                firstEnabledTrack(
                    item: m_avPlayerItem.get(),
                    asset: m_avAsset.get(),
                    characteristic: AVFoundationSoftLink.AVMediaCharacteristicAudible
                )
            )
        }
        #endif

        setDelayCharacteristicsChangedNotificationFromSwift(false)
    }
}

private enum AddedTrack {
    case playerItemTrack(AVPlayerItemTrack)
    case mediaSelectionOption(WebCore.MediaSelectionOptionAVFObjC)
}

private struct TrackChanges {
    // The indices of the old items that go, in increasing order.
    var removed: [Int]
    var added: [AddedTrack]

    var isEmpty: Bool {
        removed.isEmpty && added.isEmpty
    }
}

// The cached tracks of each media type, and whether each type has an enabled track.
private struct CachedTracksSummary {
    var audio: [AnyObject] = []
    var video: [AnyObject] = []
    var hasEnabledVideo = false
    var hasEnabledAudio = false
    var hasEnabledMetadata = false
}

// Reads each track's media type once.
private func summarizeCachedTracks(_ tracks: [Any]?) -> CachedTracksSummary {
    var summary = CachedTracksSummary()
    guard let tracks, !tracks.isEmpty else {
        return summary
    }

    let videoType = AVFoundationSoftLink.AVMediaTypeVideo
    let audioType = AVFoundationSoftLink.AVMediaTypeAudio
    let metadataType = AVFoundationSoftLink.AVMediaTypeMetadata
    for element in tracks {
        guard let track = AVFoundationClass.cast(element as AnyObject, to: AVFoundationClass.AVPlayerItemTrack),
            let mediaType = assetTrack(of: track)?.mediaType
        else {
            continue
        }
        if mediaType == videoType {
            summary.video.append(track)
            summary.hasEnabledVideo = summary.hasEnabledVideo || track.isEnabled
        } else if mediaType == audioType {
            summary.audio.append(track)
            summary.hasEnabledAudio = summary.hasEnabledAudio || track.isEnabled
        } else if mediaType == metadataType {
            summary.hasEnabledMetadata = summary.hasEnabledMetadata || track.isEnabled
        }
    }
    return summary
}

// The old items arrive by index, through oldTrack, so that no array of them is built.
private func trackChanges(
    from tracksOfType: [AnyObject],
    oldCount: Int,
    oldTrack: (Int) -> AVPlayerItemTrack?
) -> TrackChanges {
    let newTracks = NSSet(array: tracksOfType)
    let oldTrackSet = NSMutableSet(capacity: oldCount)

    // An old track that the new ones lack is removed. overlap counts the distinct old tracks still present: when it equals
    // the new tracks' count, none was added.
    var removed: [Int] = []
    var overlap = 0
    for index in 0..<oldCount {
        guard let track = oldTrack(index) else {
            continue
        }
        let knownCount = oldTrackSet.count
        oldTrackSet.add(track)
        if !newTracks.contains(track) {
            removed.append(index)
        } else if oldTrackSet.count != knownCount {
            overlap += 1
        }
    }

    // Find the added AVPlayerItemTracks, in the NSSet order of the new ones that the old ones lack:
    var added: [AddedTrack] = []
    if newTracks.count != overlap {
        // -[NSSet mutableCopy] returns an NSMutableSet.
        // swift-format-ignore: NeverForceUnwrap
        let addedTracks = newTracks.mutableCopy() as! NSMutableSet
        for track in oldTrackSet {
            addedTracks.remove(track)
        }
        for element in addedTracks {
            if let track = AVFoundationClass.cast(element as AnyObject, to: AVFoundationClass.AVPlayerItemTrack) {
                added.append(.playerItemTrack(track))
            }
        }
    }
    return TrackChanges(removed: removed, added: added)
}

// FIXME: (rdar://130765784) Key the options by ObjectIdentifier when Swift can take the identity of a foreign reference.
private func selectionKey(_ option: WebCore.MediaSelectionOptionAVFObjC) -> ObjectIdentifier? {
    option.avMediaSelectionOption().get().map { ObjectIdentifier($0) }
}

// Options are the same when they are the same object: the key narrows that to the few that share an AVMediaSelectionOption.
private struct SelectionOptionSet {
    private var first: [ObjectIdentifier?: WebCore.MediaSelectionOptionAVFObjC] = [:]
    // Options whose key collides with another's or is nil; the common case of unique keys never allocates this.
    private var others: [WebCore.MediaSelectionOptionAVFObjC] = []

    init(minimumCapacity: Int) {
        first.reserveCapacity(minimumCapacity)
    }

    func contains(_ key: ObjectIdentifier?, _ option: WebCore.MediaSelectionOptionAVFObjC) -> Bool {
        guard let held = first[key] else {
            return false
        }
        return WebCore.isSameMediaSelectionOption(held, option)
            || others.contains { WebCore.isSameMediaSelectionOption($0, option) }
    }

    @discardableResult
    mutating func insert(_ key: ObjectIdentifier?, _ option: WebCore.MediaSelectionOptionAVFObjC) -> Bool {
        guard let held = first[key] else {
            first[key] = option
            return true
        }
        if WebCore.isSameMediaSelectionOption(held, option) || others.contains(where: { WebCore.isSameMediaSelectionOption($0, option) }) {
            return false
        }
        others.append(option)
        return true
    }
}

// The old items arrive by index, through oldOption, so that no array of them is built.
private func optionChanges(
    in group: WebCore.MediaSelectionGroupAVFObjC,
    oldCount: Int,
    oldOption: (Int) -> WebCore.MediaSelectionOptionAVFObjC?
) -> TrackChanges {
    var oldOptionSet = SelectionOptionSet(minimumCapacity: oldCount)
    for index in 0..<oldCount {
        if let option = oldOption(index) {
            oldOptionSet.insert(selectionKey(option), option)
        }
    }

    // Find the added AVMediaSelectionOptions, in the options' order in the group:
    var newOptionSet = SelectionOptionSet(minimumCapacity: oldCount)
    var added: [AddedTrack] = []
    // Safe: options() ranges over the group's own m_options, which the walk does not change, and the caller holds the group.
    for unsafe element in unsafe group.options() {
        let option = element.ptr()
        guard let key = selectionKey(option) else {
            continue
        }
        if newOptionSet.insert(key, option) && !oldOptionSet.contains(key, option) {
            added.append(.mediaSelectionOption(option))
        }
    }

    // An old item without an option, or whose option the group no longer has, is removed:
    var removed: [Int] = []
    for index in 0..<oldCount {
        if let option = oldOption(index), newOptionSet.contains(selectionKey(option), option) {
            continue
        }
        removed.append(index)
    }
    return TrackChanges(removed: removed, added: added)
}

extension WebCore.MediaPlayerPrivateAVFoundationObjC {
    // Returns the count of audio tracks after the changes.
    // FIXME: Index the member through audioTrackFromSwift when Swift can move a Ref out of it that way; this indexes the
    // member itself, which copies each element's Ref, but only when the tracks change. This and applyVideoTrackChanges are not one
    // generic: Swift cannot name the two C++ Vector instantiations to conform them to a protocol (no radar: not yet filed).
    private func applyAudioTrackChanges(_ changes: TrackChanges, count: Int, player: WebCore.MediaPlayer) -> Int {
        if changes.isEmpty {
            return count
        }
        var replacementItems = type(of: m_audioTracks).init()
        var removedItems: [WebCore.AudioTrackPrivateAVFObjC] = []
        var nextRemoved = 0
        for index in 0..<count {
            if nextRemoved < changes.removed.count && changes.removed[nextRemoved] == index {
                nextRemoved += 1
                removedItems.append(m_audioTracks[index].ptr())
            } else {
                replacementItems.append(consuming: m_audioTracks[index])
            }
        }

        var addedItems: [WebCore.AudioTrackPrivateAVFObjC] = []
        for added in changes.added {
            let item =
                switch added {
                case .playerItemTrack(let track): WebCore.AudioTrackPrivateAVFObjC.create(track)
                case .mediaSelectionOption(let option): WebCore.AudioTrackPrivateAVFObjC.create(option)
                }
            addedItems.append(item.ptr())
            replacementItems.append(consuming: item)
        }
        m_audioTracks.swap(&replacementItems)

        for item in removedItems {
            player.removeAudioTrack(item)
        }
        for item in addedItems {
            player.addAudioTrack(item)
        }
        return audioTrackCountFromSwift()
    }

    // As applyAudioTrackChanges.
    // FIXME: Index the member through videoTrackFromSwift when Swift can move a Ref out of it that way; this indexes the
    // member itself, which copies each element's Ref, but only when the tracks change (no radar: not yet filed).
    private func applyVideoTrackChanges(_ changes: TrackChanges, count: Int, player: WebCore.MediaPlayer) -> Int {
        if changes.isEmpty {
            return count
        }
        var replacementItems = type(of: m_videoTracks).init()
        var removedItems: [WebCore.VideoTrackPrivateAVFObjC] = []
        var nextRemoved = 0
        for index in 0..<count {
            if nextRemoved < changes.removed.count && changes.removed[nextRemoved] == index {
                nextRemoved += 1
                removedItems.append(m_videoTracks[index].ptr())
            } else {
                replacementItems.append(consuming: m_videoTracks[index])
            }
        }

        var addedItems: [WebCore.VideoTrackPrivateAVFObjC] = []
        for added in changes.added {
            let item =
                switch added {
                case .playerItemTrack(let track): WebCore.VideoTrackPrivateAVFObjC.create(track)
                case .mediaSelectionOption(let option): WebCore.VideoTrackPrivateAVFObjC.create(option)
                }
            addedItems.append(item.ptr())
            replacementItems.append(consuming: item)
        }
        m_videoTracks.swap(&replacementItems)

        for item in removedItems {
            player.removeVideoTrack(item)
        }
        for item in addedItems {
            player.addVideoTrack(item)
        }
        return videoTrackCountFromSwift()
    }

    // The cached tracks of the audio type, when the caller has them: nil makes this read them.
    private func updateAudioTracks(from audioTracks: [AnyObject]?) {
        guard let player = mediaPlayerFromSwift() else {
            return
        }

        let count = audioTrackCountFromSwift()

        let characteristics = player.preferredAudioCharacteristics()
        if m_audibleGroup.get() == nil, let group = mediaSelectionGroup(for: AVFoundationSoftLink.AVMediaCharacteristicAudible) {
            m_audibleGroup = .init(
                WebCore.MediaSelectionGroupAVFObjC.create(m_avPlayerItem.get(), group, characteristics).ptr()
            )
        }

        let newCount: Int
        if let group = m_audibleGroup.get() {
            group.updateOptions(characteristics)
            let oldCount = audioTrackCountFromSwift()
            let changes = optionChanges(in: group, oldCount: oldCount) { audioTrackFromSwift($0).mediaSelectionOption() }
            newCount = applyAudioTrackChanges(changes, count: oldCount, player: player)
        } else {
            let changes = trackChanges(from: audioTracks ?? summarizeCachedTracks(m_cachedTracks.get()).audio, oldCount: count) {
                audioTrackFromSwift($0).playerItemTrack()
            }
            newCount = applyAudioTrackChanges(changes, count: count, player: player)
        }

        for index in 0..<newCount {
            audioTrackFromSwift(index).resetPropertiesFromTrack()
        }

        log(.Always, method: "updateAudioTracks", ["track count was ", "\(count)", ", is ", "\(newCount)"])
    }

    // The cached tracks of the video type, when the caller has them: nil makes this read them.
    private func updateVideoTracks(from videoTracks: [AnyObject]?) {
        guard let player = mediaPlayerFromSwift() else {
            return
        }

        let count = videoTrackCountFromSwift()

        var newCount = applyVideoTrackChanges(
            trackChanges(from: videoTracks ?? summarizeCachedTracks(m_cachedTracks.get()).video, oldCount: count) {
                videoTrackFromSwift($0).playerItemTrack()
            },
            count: count,
            player: player
        )

        if m_visualGroup.get() == nil, let group = mediaSelectionGroup(for: AVFoundationSoftLink.AVMediaCharacteristicVisual) {
            m_visualGroup = .init(WebCore.MediaSelectionGroupAVFObjC.create(m_avPlayerItem.get(), group, .init()).ptr())
        }

        if let group = m_visualGroup.get() {
            group.updateOptions(.init())
            let changes = optionChanges(in: group, oldCount: newCount) { videoTrackFromSwift($0).mediaSelectionOption() }
            newCount = applyVideoTrackChanges(changes, count: newCount, player: player)
        }

        for index in 0..<newCount {
            videoTrackFromSwift(index).resetPropertiesFromTrack()
        }

        // In case the video track content changed, we may be able to perform a readback again.
        if count != 0 {
            m_waitForVideoOutputMediaDataWillChangeTimedOut = false
        }

        log(.Always, method: "updateVideoTracks", ["track count was ", "\(count)", ", is ", "\(newCount)"])
    }
}

// MARK: Rate, volume and duration

// FIXME: Read AVAsset.duration directly when WebKit's Swift can silence its deprecation (no radar: not yet filed).
private func assetDuration(_ asset: AVAsset) -> CMTime {
    (asset.value(forKey: "duration") as? NSValue)?.timeValue ?? CMTime.invalid
}

// FIXME: Call MediaSessionManagerCocoa::audioTimePitchAlgorithmForMediaPlayerPitchCorrectionAlgorithm when it is declared in a header that Swift imports.
private func audioTimePitchAlgorithm(
    for algorithm: WebCore.MediaPlayerPitchCorrectionAlgorithm,
    preservesPitch: Bool,
    rate: Double
) -> AVAudioTimePitchAlgorithm {
    if !preservesPitch || rate == 0 || rate == 1 {
        return AVFoundationSoftLink.AVAudioTimePitchAlgorithmVarispeed
    }
    if algorithm == .BestForSpeech {
        return AVFoundationSoftLink.AVAudioTimePitchAlgorithmTimeDomain
    }
    return AVFoundationSoftLink.AVAudioTimePitchAlgorithmSpectral
}

extension WebCore.MediaPlayerPrivateAVFoundationObjC {
    @cxx
    @implementation
    func mediaTimeForTimeValueByValue(_ timeValue: WTF.MediaTime) -> WTF.MediaTime {
        if !metaDataAvailable() {
            return timeValue
        }

        // FIXME - impossible to implement until rdar://8721510 is fixed.
        return timeValue
    }

    @cxx
    @implementation
    override func platformPlay() {
        if !metaDataAvailable() {
            return
        }

        log(.Always, method: "platformPlay")

        core.play(false, 0)
    }

    @cxx
    @implementation
    override func platformPause() {
        if !metaDataAvailable() {
            return
        }

        log(.Always, method: "platformPause")

        core.pause(false, 0)
    }

    @cxx
    @implementation
    override func platformDuration() -> WTF.MediaTime {
        // Do not ask the asset for duration before it has been loaded or it will fetch the
        // answer synchronously.
        guard let asset = m_avAsset.get(), assetStatus() >= Player.MediaPlayerAVAssetStatusLoaded else {
            return WTF.MediaTime.invalid
        }

        // Check the AVItem if we have one and it has loaded duration, some assets never report duration.
        let duration: CMTime
        if let item = m_avPlayerItem.get(), playerItemStatusBody() >= Player.MediaPlayerAVPlayerItemStatusReadyToPlay {
            duration = item.duration
        } else {
            duration = assetDuration(asset)
        }

        if duration.isNumeric {
            return toMediaTime(duration)
        }

        if duration.isIndefinite {
            return WTF.MediaTime.positiveInfinite
        }

        log(.Info, method: "platformDuration", ["returning invalid time"])
        return WTF.MediaTime.invalid
    }

    @cxx
    @implementation
    override func seekToTargetInternal(_ target: WebCore.SeekTarget) {
        assert(target.time.isFinite())

        // setCurrentTime generates several event callbacks, update afterwards.
        m_metadataTrack.get()?.flushPartialCues()

        core.seek(target.time.cmTime, target.negativeThreshold.cmTime, target.positiveThreshold.cmTime)
    }

    @cxx
    @implementation
    func setVolumeLocked(_ volumeLocked: Bool) {
        if m_volumeLocked == volumeLocked {
            return
        }

        log(.Always, method: "setVolumeLocked", ["\(volumeLocked)"])

        m_volumeLocked = volumeLocked
    }

    @cxx
    @implementation
    override func setVolume(_ volume: Float) {
        if m_volumeLocked {
            return
        }

        if m_volume == Double(volume) {
            return
        }
        m_volume = Double(volume)

        log(.Always, method: "setVolume", [logNumber(volume)])

        updateAudibility()

        m_avPlayer.get()?.volume = volume

        #if ENABLE_WEB_AUDIO && USE_MEDIATOOLBOX
        m_provider.get()?.setVolume(Double(volume))
        #endif
    }

    @cxx
    @implementation
    func setRateDouble(_ rate: Double) {
        core.setRequestedRate(rate)
        #if ENABLE_WEB_AUDIO && USE_MEDIATOOLBOX
        m_provider.get()?.setPlaybackRate(rate)
        #endif
    }

    @cxx
    @implementation
    func applyAudioTimePitchAlgorithm() {
        guard let player = mediaPlayerFromSwift() else {
            return
        }
        updateAudioTimePitchAlgorithm(player.pitchCorrectionAlgorithm(), preservesPitch: player.preservesPitch())
    }

    private func updateAudioTimePitchAlgorithm(
        _ algorithm: WebCore.MediaPlayerPitchCorrectionAlgorithm,
        preservesPitch: Bool
    ) {
        m_avPlayerItem.get()?.audioTimePitchAlgorithm = audioTimePitchAlgorithm(
            for: algorithm,
            preservesPitch: preservesPitch,
            rate: core.requestedRateValue()
        )
    }

    @cxx
    @implementation
    func seekableTimeRangesLastModifiedTime() -> Double {
        #if WTF_PLATFORM_MAC || WTF_PLATFORM_IOS || WTF_PLATFORM_MACCATALYST || WTF_PLATFORM_VISION
        core.seekableTimeRangesLastModifiedTime()
        #else
        0
        #endif
    }

    @cxx
    @implementation
    func liveUpdateInterval() -> Double {
        #if WTF_PLATFORM_MAC || WTF_PLATFORM_IOS || WTF_PLATFORM_MACCATALYST || WTF_PLATFORM_VISION
        core.liveUpdateInterval()
        #else
        0
        #endif
    }

    @cxx
    @implementation
    func setPreservesPitch(_ preservesPitch: Bool) {
        if let player = mediaPlayerFromSwift() {
            updateAudioTimePitchAlgorithm(player.pitchCorrectionAlgorithm(), preservesPitch: preservesPitch)
        }
        #if ENABLE_WEB_AUDIO && USE_MEDIATOOLBOX
        m_provider.get()?.setPreservesPitch(preservesPitch)
        #endif
    }

    @cxx
    @implementation
    func setPitchCorrectionAlgorithm(_ algorithm: WebCore.MediaPlayerPitchCorrectionAlgorithm) {
        if let player = mediaPlayerFromSwift() {
            updateAudioTimePitchAlgorithm(algorithm, preservesPitch: player.preservesPitch())
        }
    }

    @cxx
    @implementation
    override func platformMaxTimeSeekable() -> WTF.MediaTime {
        if !core.hasSeekableRanges() {
            return duration()
        }
        return toMediaTime(core.maxTimeSeekable())
    }

    @cxx
    @implementation
    func durationDidChange(_ duration: WTF.MediaTime) {
        if cachedDurationFromSwift() == duration {
            return
        }

        log(.Info, method: "durationDidChange", [makeLogString(duration.toJSONString())])
        let cachedDurationWasValid = cachedDurationFromSwift().isValid()

        setCachedDurationFromSwift(duration)

        // Don't fire a durationChanged() callback if we are updating from an invalid
        // cachedDuration; this will lead to double "durationchanged" events fired from
        // the HTMLMediaElement.
        if !cachedDurationWasValid {
            return
        }

        mediaPlayerFromSwift()?.durationChanged()
    }

    @cxx
    @implementation
    func maxFastForwardRate() -> Double {
        core.canPlayFastForward() ? Double.infinity : 2.0
    }

    @cxx
    @implementation
    func minFastReverseRate() -> Double {
        core.canPlayFastReverse() ? -Double.infinity : 0.0
    }

    @cxx
    @implementation
    func audioOutputDeviceChanged() {
        #if HAVE_AUDIO_OUTPUT_DEVICE_UNIQUE_ID
        guard let player = mediaPlayerFromSwift(), let avPlayer = m_avPlayer.get() else {
            return
        }
        let deviceID = player.audioOutputDeviceId()
        if deviceID.isEmpty() || deviceID == WebCore.AudioMediaStreamTrackRenderer.defaultDeviceID() {
            avPlayer.audioOutputDeviceUniqueID = nil
        } else {
            avPlayer.audioOutputDeviceUniqueID = deviceID.createNSString().get()
        }
        #endif
    }
}

// MARK: Player and player item

extension WebCore.MediaPlayerPrivateAVFoundationObjC {
    @cxx
    @implementation
    override func cancelLoad() {
        log(.Always, method: "cancelLoad")
        tearDownVideoRenderingFromSwift()

        // Remove all KVO observers BEFORE disconnecting the observer object.
        core.detach()

        disconnectObserver()

        // Tell our observer to do nothing when our cancellation of pending loading calls its completion handler.
        setIgnoreLoadStateChangesFromSwift(true)
        if let asset = m_avAsset.get() {
            asset.cancelLoading()
            m_avAsset = .init(nil)
        }

        clearTextTracksFromSwift()

        if let output = m_legibleOutput.get() {
            m_avPlayerItem.get()?.remove(output)
            m_legibleOutput = .init(nil)
        }

        if m_metadataCollector.get() != nil {
            // FIXME - removeMediaDataCollector sometimes crashes, do not uncomment this until rdar://56617504 has been fixed.
            // m_avPlayerItem.get()?.removeMediaDataCollector(m_metadataCollector.get())
            m_metadataCollector = .init(nil)
        }

        if let output = m_metadataOutput.get() {
            m_avPlayerItem.get()?.remove(output)
            m_metadataOutput = .init(nil)
        }

        m_avPlayerItem = .init(nil)

        if let player = m_avPlayer.get() {
            if let observer = m_timeObserver.get() {
                player.removeTimeObserver(observer)
            }
            m_timeObserver = .init(nil)

            player.replaceCurrentItem(with: nil)
            #if !WTF_PLATFORM_IOS_FAMILY
            // FIXME: Set AVPlayer.outputContext directly when AVFoundationSPI.h declares its SPI under modules.
            player.setValue(nil, forKey: "outputContext")
            #endif

            if let observer = m_videoFrameMetadataGatheringObserver.get() {
                player.removeTimeObserver(observer)
                m_videoFrameMetadataGatheringObserver = .init(nil)
            }

            #if ENABLE_LINEAR_MEDIA_PLAYER
            if let target = m_videoTarget.get() {
                player.removeVideoTarget(target)
            }
            #endif

            m_avPlayer = .init(nil)
        }

        // Reset cached properties
        m_createAssetPending = false
        m_haveCheckedPlayability = false
        setCachedDurationFromSwift(WTF.MediaTime.zero)
        m_buffered.clear()

        m_cachedTracks = .init(nil)
        m_chapterTracks.clear()

        #if ENABLE_WEB_AUDIO && USE_MEDIATOOLBOX
        if let provider = m_provider.get() {
            provider.setPlayerItem(nil)
            provider.setAudioTrack(nil)
        }
        #endif

        setIgnoreLoadStateChangesFromSwift(false)
    }

    @cxx
    @implementation
    func notifyTrackModeChanged() {
        trackModeChangedFromSwift()
    }

    @cxx
    @implementation
    override func createAVPlayer() {
        assert(WTF.isMainThread())

        if m_avPlayer.get() != nil {
            return
        }

        guard let player = mediaPlayerFromSwift() else {
            return
        }

        log(.Always, method: "createAVPlayer")

        let avPlayer = AVFoundationClass.AVPlayer.init()
        m_avPlayer = .init(avPlayer)
        attachAVObjectsToCore()

        #if HAVE_AVPLAYER_VIDEORANGEOVERRIDE
        // FIXME: Set AVPlayer.videoRangeOverride directly when AVFoundationSPI.h declares its SPI under modules.
        avPlayer.setValue(videoRange(for: player.preferredDynamicRangeMode()), forKey: "videoRangeOverride")
        #endif

        #if ENABLE_WIRELESS_PLAYBACK_TARGET
        updateDisableExternalPlaybackBody()
        #endif

        configureAVPlayer(player.shouldDisableHDR(), player.shouldDisableSleep())

        #if ENABLE_WIRELESS_PLAYBACK_TARGET && !WTF_PLATFORM_IOS_FAMILY
        restorePlaybackTarget()
        #endif

        #if HAVE_SPATIAL_TRACKING_LABEL
        updateSpatialTrackingLabel()
        #endif

        if let item = m_avPlayerItem.get() {
            setAVPlayerItem(item)
        }

        #if HAVE_AUDIO_OUTPUT_DEVICE_UNIQUE_ID
        let audioOutputDeviceID = player.audioOutputDeviceIdOverride()
        if !audioOutputDeviceID.isNull() {
            if audioOutputDeviceID.isEmpty() || audioOutputDeviceID == WebCore.AudioMediaStreamTrackRenderer.defaultDeviceID() {
                avPlayer.audioOutputDeviceUniqueID = nil
            } else {
                avPlayer.audioOutputDeviceUniqueID = audioOutputDeviceID.createNSString().get()
            }
        }
        #endif

        #if ENABLE_LINEAR_MEDIA_PLAYER
        if let target = m_videoTarget.get() {
            log(.Info, method: "createAVPlayer", ["Setting videoTarget"])
            avPlayer.addVideoTarget(target)
        }
        #endif

        #if WTF_PLATFORM_MAC
        setAVPlayerScreenReserved(player.screenReserved())
        #endif

        resumeVideoFrameMetadataGathering()
    }

    private static let avPlayerOutputAdvanceInterval: TimeInterval = 2

    @cxx
    @implementation
    override func createAVPlayerItem() {
        if m_avPlayerItem.get() != nil {
            return
        }

        guard let player = mediaPlayerFromSwift() else {
            return
        }

        log(.Always, method: "createAVPlayerItem")

        // Create the player item so we can load media data.
        createAVPlayerItemFromAsset()

        attachAVObjectsToCore()

        applyAudioTimePitchAlgorithm()

        let item = m_avPlayerItem.get()

        #if HAVE_AVFOUNDATION_INTERSTITIAL_EVENTS
        if let item, item.responds(to: #selector(setter: AVPlayerItem.automaticallyHandlesInterstitialEvents)) {
            item.automaticallyHandlesInterstitialEvents = false
        }
        #endif

        if m_avPlayer.get() != nil {
            setAVPlayerItem(item)
        }

        let legibleOutput = AVFoundationClass.AVPlayerItemLegibleOutput.init(mediaSubtypesForNativeRepresentation: [
            NSNumber(value: kCMSubtitleFormatType_WebVTT)
        ])
        m_legibleOutput = .init(legibleOutput)
        legibleOutput.suppressesPlayerRendering = true

        // FIXME: Use WebCoreAVFMovieObserver itself, not this cast, when it is declared in a header that Swift imports.
        let observer = m_objcObserver.get() as? any MovieObserverProtocols
        legibleOutput.setDelegate(observer, queue: DispatchQueue.main)
        legibleOutput.advanceIntervalForDelegateInvocation = Self.avPlayerOutputAdvanceInterval
        legibleOutput.textStylingResolution = AVFoundationSoftLink.AVPlayerItemLegibleOutputTextStylingResolutionSourceAndRulesOnly
        item?.add(legibleOutput)

        #if ENABLE_WEB_AUDIO && USE_MEDIATOOLBOX
        if let provider = m_provider.get() {
            provider.setPlayerItem(item)
            provider.setAudioTrack(
                firstEnabledTrack(
                    item: m_avPlayerItem.get(),
                    asset: m_avAsset.get(),
                    characteristic: AVFoundationSoftLink.AVMediaCharacteristicAudible
                )
            )
            provider.setPreservesPitch(player.preservesPitch())
            provider.setVolume(player.volume())
        }
        #endif

        let metadataCollector = AVFoundationClass.AVPlayerItemMetadataCollector.init(identifiers: nil, classifyingLabels: nil)
        m_metadataCollector = .init(metadataCollector)
        metadataCollector.setDelegate(observer, queue: DispatchQueue.main)
        item?.add(metadataCollector)

        let metadataOutput = AVFoundationClass.AVPlayerItemMetadataOutput.init(identifiers: nil)
        m_metadataOutput = .init(metadataOutput)
        metadataOutput.setDelegate(observer, queue: DispatchQueue.main)
        metadataOutput.advanceIntervalForDelegateInvocation = Self.avPlayerOutputAdvanceInterval
        item?.add(metadataOutput)
    }

    @cxx
    @implementation
    override func playerItemStatus() -> WebCore.MediaPlayerPrivateAVFoundation.ItemStatus { playerItemStatusBody() }

    // FIXME: Call playerItemStatus directly when Swift can call an @implementation member from another extension (no radar: not yet filed).
    fileprivate func playerItemStatusBody() -> WebCore.MediaPlayerPrivateAVFoundation.ItemStatus {
        WebCore.MediaPlayerPrivateAVFoundation.ItemStatus(rawValue: core.itemStatus())
    }

    /// Sets whether the player reports audio, for tests.
    @cxx
    @implementation
    public func setHasAudioForTesting(_ hasAudio: Bool) {
        setHasAudioFromSwift(hasAudio)
    }

    @cxx
    @implementation
    func setPreferredDynamicRangeMode(_ mode: WebCore.DynamicRangeMode) {
        #if HAVE_AVPLAYER_VIDEORANGEOVERRIDE
        // FIXME: Set AVPlayer.videoRangeOverride directly when AVFoundationSPI.h declares its SPI under modules.
        m_avPlayer.get()?.setValue(videoRange(for: mode), forKey: "videoRangeOverride")
        #endif
    }

    @cxx
    @implementation
    func setPlatformDynamicRangeLimit(_ platformDynamicRangeLimit: WebCore.PlatformDynamicRangeLimit) {
        assert(WTF.isMainThread())

        #if HAVE_SUPPORT_HDR_DISPLAY_APIS
        WebCore.layerDynamicRangeLimitSetter(platformDynamicRangeLimit)(m_videoLayer.get())
        #endif
    }
}

// MARK: Encrypted media keys

#if ENABLE_LEGACY_ENCRYPTED_MEDIA
// FIXME: Make this private when fulfillRequestFromCachedKey moves to Swift.
@_expose(Cxx)
func fulfillKeyRequest(_ request: AVAssetResourceLoadingRequest, _ keyData: Foundation.NSData) {
    let keyLength = Int64(keyData.length)

    if let infoRequest = request.contentInformationRequest {
        infoRequest.contentLength = keyLength
        infoRequest.isByteRangeAccessSupported = true
    }

    if let dataRequest = request.dataRequest {
        let start = dataRequest.currentOffset
        // Wraps rather than trapping; the checks below then finish the request.
        let end = min(keyLength, dataRequest.currentOffset &+ Int64(dataRequest.requestedLength))

        if start < 0 || end < 0 || start >= keyLength {
            request.finishLoading(with: nil)
            return
        }

        assert(start <= Int64(Int32.max))
        assert(end <= Int64(Int32.max))
        dataRequest.respond(with: keyData.subdata(with: NSRange(location: Int(start), length: Int(max(end - start, 0)))))
    }

    request.finishLoading()
}
#endif

#if ENABLE_LEGACY_ENCRYPTED_MEDIA
// The first 4 + size bytes of output: size little-endian, then each code unit of keyURI little-endian, every byte written.
private func writeKeyURIInitData(_ keyURI: borrowing WTF.String, size: UInt32, to output: inout MutableSpan<UInt8>) {
    for index in 0..<4 {
        output[index] = UInt8(truncatingIfNeeded: size >> UInt32(8 * index))
    }
    if keyURI.is8Bit() {
        let characters: Span<WTF.Latin1Character> = keyURI.span8()
        for index in characters.indices {
            output[4 + 2 * index] = characters[index].value
            output[5 + 2 * index] = 0
        }
    } else {
        let characters: Span<UInt16> = keyURI.checkedSpan16()
        for index in characters.indices {
            output[4 + 2 * index] = UInt8(truncatingIfNeeded: characters[index])
            output[5 + 2 * index] = UInt8(truncatingIfNeeded: characters[index] >> 8)
        }
    }
}

// Appends string's UTF-8, with each unpaired surrogate as U+FFFD.
private func appendUTF8(of string: borrowing WTF.String, to vector: inout WebCore.MediaParserByteVector) {
    let bytes = utf8Bytes(of: string)
    // FIXME: (rdar://191125558) Drop this check when an empty Swift span passes to a std::span parameter.
    if !bytes.isEmpty {
        WebCore.appendBytes(&vector, bytes.span)
    }
}
#endif

#if ENABLE_LEGACY_ENCRYPTED_MEDIA || ENABLE_ENCRYPTED_MEDIA
// FIXME: Move this forwarder to Swift when an @cxx @implementation member can take Objective-C typed parameters (no radar: not yet filed).
@_expose(Cxx)
func handleLoadingRequest(
    _ player: WebCore.MediaPlayerPrivateAVFoundationObjC,
    _ request: AVAssetResourceLoadingRequest
) -> Bool {
    player.shouldWaitForLoading(of: request)
}

extension WebCore.MediaPlayerPrivateAVFoundationObjC {
    fileprivate func shouldWaitForLoading(of avRequest: AVAssetResourceLoadingRequest) -> Bool {
        guard let player = mediaPlayerFromSwift() else {
            return false
        }

        let scheme = avRequest.keyScheme

        if scheme == .skd {
            let keyURI = makeWTFString(avRequest.requestURLAbsoluteString)
            log(.Info, method: "shouldWaitForLoadingOfResource", ["received skd:// URI"])
            #if ENABLE_LEGACY_ENCRYPTED_MEDIA
            // Create an initData with the following layout:
            // [4 bytes: keyURI size], [keyURI size bytes: keyURI]
            let keyURILength = Int(keyURI.length())
            // The size field is 32 bits.
            let keyURISize = UInt32(truncatingIfNeeded: keyURILength &* 2)
            let initDataSize = 4 + Int(keyURISize)
            var initDataVector = WebCore.MediaParserByteVector()
            if initDataSize <= 256 {
                var initDataBytes = InlineArray<256, UInt8>(repeating: 0)
                var output = initDataBytes.mutableSpan
                writeKeyURIInitData(keyURI, size: keyURISize, to: &output)
                WebCore.appendBytes(&initDataVector, initDataBytes.span.extracting(first: initDataSize))
            } else {
                var initDataBytes = [UInt8](repeating: 0, count: initDataSize)
                var output = initDataBytes.mutableSpan
                writeKeyURIInitData(keyURI, size: keyURISize, to: &output)
                WebCore.appendBytes(&initDataVector, initDataBytes.span)
            }
            let initData = WebCore.SharedBuffer.create(consuming: initDataVector)
            player.keyNeeded(initData.ptr())
            #if ENABLE_ENCRYPTED_MEDIA
            if !m_shouldContinueAfterKeyNeeded {
                return true
            }
            #endif
            #endif

            #if ENABLE_ENCRYPTED_MEDIA && HAVE_AVCONTENTKEYSESSION
            if m_cdmInstance.get() != nil {
                avRequest.contentInformationRequest?.contentType = AVFoundationSoftLink.AVStreamingKeyDeliveryContentKeyType
                avRequest.finishLoading()
                return true
            }

            noteKeyIDForKeyURI(keyURI)
            #endif

            rememberKeyRequest(keyURI, avRequest)
            return true
        }

        #if ENABLE_LEGACY_ENCRYPTED_MEDIA
        if scheme == .clearKey {
            let keyID = makeWTFString(avRequest.requestURLResourceSpecifier)
            var keyIDVector = WebCore.MediaParserByteVector()
            appendUTF8(of: keyID, to: &keyIDVector)
            let initData = WebCore.SharedBuffer.create(consuming: keyIDVector)

            if fulfillRequestFromCachedKey(keyID, avRequest) {
                return false
            }

            player.keyNeeded(initData.ptr())

            if !m_shouldContinueAfterKeyNeeded {
                return false
            }

            rememberKeyRequest(keyID, avRequest)
            return true
        }
        #endif

        return false
    }
}
#endif

extension WebCore.MediaPlayerPrivateAVFoundationObjC {
    #if ENABLE_LEGACY_ENCRYPTED_MEDIA
    /// Sets whether loading continues after a key is needed.
    @cxx
    @implementation
    public func setShouldContinueAfterKeyNeeded(_ shouldContinue: Bool) {
        log(.Always, method: "setShouldContinueAfterKeyNeeded", ["\(shouldContinue)"])
        m_shouldContinueAfterKeyNeeded = shouldContinue
    }

    @cxx
    @implementation
    func keyAdded() {
        guard let player = mediaPlayerFromSwift() else {
            return
        }

        log(.Always, method: "keyAdded")
        // A copy of the map's keys, as the loop takes requests out of the map.
        var keyURIs: [WTF.String] = []
        for entry in m_keyURIToRequestMap {
            keyURIs.append(entry.key)
        }
        for keyURI in keyURIs {
            guard player.cachedKeyForKeyId(keyURI).get() != nil, let request = takeRequestForKeyURI(keyURI).get() else {
                continue
            }
            _ = fulfillRequestFromCachedKey(keyURI, request)
        }
    }
    #endif

    #if ENABLE_ENCRYPTED_MEDIA
    @cxx
    @implementation
    func setWaitingForKey(_ waitingForKey: Bool) {
        if m_waitingForKey == waitingForKey {
            return
        }

        m_waitingForKey = waitingForKey
        mediaPlayerFromSwift()?.waitingForKeyChanged()
    }
    #endif
}

// MARK: Wireless playback and buffering

private func name(of policy: WebCore.MediaPlayerBufferingPolicy) -> Swift.String {
    switch policy {
    case .Default:
        "Default"
    case .LimitReadAhead:
        "LimitReadAhead"
    case .MakeResourcesPurgeable:
        "MakeResourcesPurgeable"
    case .PurgeResources:
        "PurgeResources"
    @unknown default:
        "Unknown"
    }
}

extension WebCore.MediaPlayerPrivateAVFoundationObjC {
    #if ENABLE_WIRELESS_PLAYBACK_TARGET
    // AVPlayerItem.tracks is empty during AirPlay so if AirPlay is activated immediately
    // after the item is created, we don't know if it has audio or video and state reported
    // to the WebMediaSessionManager is incorrect. AirPlay can't actually be active if an item
    // doesn't have audio or video, so lie during AirPlay.
    @cxx
    @implementation
    override func hasVideo() -> Bool {
        let cached = cachedHasVideoFromSwift
        return isCurrentPlaybackTargetWireless() || cached
    }

    @cxx
    @implementation
    override func hasAudio() -> Bool {
        let cached = cachedHasAudioFromSwift
        return isCurrentPlaybackTargetWireless() || cached
    }

    @cxx
    @implementation
    func isCurrentPlaybackTargetWireless() -> Bool {
        let target = m_playbackTarget.get()
        #if !WTF_PLATFORM_IOS_FAMILY
        if target == nil {
            log(.Info, method: "isCurrentPlaybackTargetWireless", ["false"])
            return false
        }
        #endif
        let wireless: Bool
        if let target, target.targetType() != .AVOutputContext {
            wireless = m_shouldPlayToPlaybackTarget && target.hasActiveRoute()
        } else {
            wireless = m_avPlayer.get()?.isExternalPlaybackActive ?? false
        }
        log(.Info, method: "isCurrentPlaybackTargetWireless", ["\(wireless)"])
        return wireless
    }

    @cxx
    @implementation
    func wirelessPlaybackTargetName() -> WTF.String {
        guard m_avPlayer.get() != nil else {
            return WTF.String("")
        }
        let target = m_playbackTarget.get()
        #if WTF_PLATFORM_IOS_FAMILY
        guard let target, target.targetType() != .AVOutputContext else {
            return externalDeviceDisplayName()
        }
        #else
        guard let target else {
            return WTF.String()
        }
        #endif
        return target.deviceName()
    }

    @cxx
    @implementation
    func wirelessVideoPlaybackDisabled() -> Bool {
        guard let player = m_avPlayer.get() else {
            return !m_allowsWirelessVideoPlayback
        }
        m_allowsWirelessVideoPlayback = player.allowsExternalPlayback
        log(.Info, method: "wirelessVideoPlaybackDisabled", ["\(!m_allowsWirelessVideoPlayback)"])
        return !m_allowsWirelessVideoPlayback
    }

    @cxx
    @implementation
    func setShouldPlayToPlaybackTarget(_ shouldPlay: Bool) {
        // Where iOS has no wireless playback media player, m_playbackTarget is never set, so the target guard returns
        // and the flag is read nowhere.
        if m_shouldPlayToPlaybackTarget == shouldPlay {
            return
        }
        m_shouldPlayToPlaybackTarget = shouldPlay

        guard let target = m_playbackTarget.get() else {
            return
        }
        log(.Info, method: "setShouldPlayToPlaybackTarget", ["\(shouldPlay)"])

        #if !WTF_PLATFORM_IOS_FAMILY
        if target.targetType() == .AVOutputContext {
            let newContext = shouldPlay ? m_outputContext.get() : nil
            guard let player = m_avPlayer.get() else {
                return
            }
            // FIXME: Use AVPlayer.outputContext directly when AVFoundationSPI.h declares its SPI under modules.
            let currentContext = player.value(forKey: "outputContext") as? NSObject
            if (newContext == nil && currentContext == nil) || currentContext?.isEqual(newContext) == true {
                return
            }
            player.setValue(newContext, forKey: "outputContext")
            return
        }
        #endif

        assert(target.type() != .Serialized)

        queuePlaybackTargetIsWirelessDidChange()
    }

    @cxx
    @implementation
    func playbackTargetIsWirelessDidChange() {
        if let mediaPlayer = mediaPlayerFromSwift() {
            mediaPlayer.currentPlaybackTargetIsWirelessChanged(mediaPlayer.isCurrentPlaybackTargetWireless())
        }
    }

    // FIXME: Call updateDisableExternalPlayback directly when Swift can call an @implementation member from another extension (no radar: not yet filed).
    fileprivate func updateDisableExternalPlaybackBody() {
        #if WTF_PLATFORM_IOS_FAMILY && !WTF_PLATFORM_APPLETV
        guard let avPlayer = m_avPlayer.get(), let player = mediaPlayerFromSwift() else {
            return
        }
        avPlayer.usesExternalPlaybackWhileExternalScreenIsActive =
            player.fullscreenMode() == videoFullscreenModeStandard || player.isVideoFullscreenStandby()
        #endif
    }

    @cxx
    @implementation
    func updateDisableExternalPlayback() {
        updateDisableExternalPlaybackBody()
    }
    #endif

    @cxx
    @implementation
    func setBufferingPolicy(_ policy: WebCore.MediaPlayerBufferingPolicy) {
        log(.Always, method: "setBufferingPolicy", [name(of: policy)])

        if m_bufferingPolicy == policy {
            return
        }

        #if HAVE_AVPLAYER_RESOURCE_CONSERVATION_LEVEL
        let isMovingFromResourcesPurgeableBufferPolicy = m_bufferingPolicy == .MakeResourcesPurgeable
        #endif

        m_bufferingPolicy = policy

        guard let player = m_avPlayer.get() else {
            return
        }

        #if HAVE_AVPLAYER_RESOURCE_CONSERVATION_LEVEL
        // FIXME: Set resourceConservationLevelWhilePaused directly when AVFoundationSPI.h declares its SPI under modules.
        player.setValue(NSNumber(value: policy.rawValue), forKey: "resourceConservationLevelWhilePaused")

        // FIXME: Remove this workaround once rdar://123901202 is fixed.
        #if ENABLE_WEB_AUDIO && USE_MEDIATOOLBOX
        if isMovingFromResourcesPurgeableBufferPolicy {
            m_provider.get()?.recreateAudioMixIfNeeded()
        }
        #endif
        #else
        switch policy {
        case .Default:
            setAVPlayerItem(m_avPlayerItem.get())
        case .LimitReadAhead, .MakeResourcesPurgeable:
            setAVPlayerItem(nil)
        case .PurgeResources:
            setAVPlayerItem(nil)
            setAVPlayerItem(m_avPlayerItem.get())
        @unknown default:
            break
        }
        #endif

        updateStates()
    }
}

// MARK: Type support, text track state and CDM instances

extension WebCore.MediaPlayerPrivateAVFoundationObjC {
    /// Whether the engine can play the type and codecs, as the parameters give them.
    @cxx
    @implementation
    public static func supportsTypeAndCodecs(_ parameters: WebCore.MediaEngineSupportParameters) -> WebCore.MediaPlayer.SupportsType {
        if parameters.platformType != .FileOrHLS {
            return .IsNotSupported
        }
        #if ENABLE_WIRELESS_PLAYBACK_TARGET
        if parameters.playbackTargetType != .None && !Self.playbackTargetTypes().contains(parameters.playbackTargetType) {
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

        let supported = Self.canDecodeContentType(parameters.type)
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
    func trackFormatIsPlayable(_ description: CMFormatDescription!) -> Bool {
        guard let player = mediaPlayerFromSwift() else {
            return false
        }

        guard let description else {
            return false
        }

        let mediaType = CMFormatDescriptionGetMediaType(description)
        let codecType = CMFormatDescriptionGetMediaSubType(description)
        let label: Swift.String
        switch mediaType {
        case kCMMediaType_Video:
            label = "Video"
        case kCMMediaType_Audio:
            label = "Audio"
        case kCMMediaType_Text, kCMMediaType_ClosedCaption, kCMMediaType_Subtitle:
            label = "Text"
        case kCMMediaType_Muxed, kCMMediaType_TimeCode, kCMMediaType_Metadata:
            // No-op
            return true
        default:
            log(
                .Error,
                method: "trackIsPlayable",
                ["Track with unuexpected media type '", Self.fourCCName(mediaType), "' not contained in allowed codec list; ignoring"]
            )
            return true
        }

        if !Self.codecIsAllowed(player, mediaType, codecType) {
            log(
                .Error,
                method: "trackIsPlayable",
                ["\(label) track with codec type '", Self.fourCCName(codecType), "' not contained in allowed codec list; blocking"]
            )
            return false
        }
        return true
    }

    @cxx
    @implementation
    override func synchronizeTextTrackState() {
        guard let player = mediaPlayerFromSwift() else {
            return
        }

        let outOfBandTrackSources = player.outOfBandTrackSources()
        for index in 0..<textTrackCountFromSwift() {
            guard let currentOption = outOfBandOptionFromSwift(index) else {
                continue
            }
            // FIXME: Read AVMediaSelectionOption.outOfBandIdentifier directly when it is declared in a header that Swift imports, not only in MediaPlayerPrivateAVFoundationObjC.mm.
            let identifier = currentOption.value(forKey: "outOfBandIdentifier") as? Swift.String

            for sourceIndex in 0..<outOfBandTrackSources.size() {
                let source = outOfBandTrackSources[sourceIndex].get()
                if identifier != Swift.String(source.uniqueId()) {
                    continue
                }

                let mode: WebCore.InbandTextTrackPrivateMode =
                    switch source.mode() {
                    case .Disabled: .Disabled
                    case .Showing: .Showing
                    case .Hidden: .Hidden
                    @unknown default: .Hidden
                    }
                setTextTrackModeFromSwift(index, mode)
                break
            }
        }
    }

    @cxx
    @implementation
    func processMediaSelectionOptions() {
        guard let legibleGroup = mediaSelectionGroup(for: AVFoundationSoftLink.AVMediaCharacteristicLegible) else {
            log(.Always, method: "processMediaSelectionOptions", ["no mediaSelectionGroup"])
            return
        }

        // We enabled automatic media selection because we want alternate audio tracks to be enabled/disabled automatically,
        // but set the selected legible track to nil so text tracks will not be automatically configured.
        if textTrackCountFromSwift() == 0 {
            deselectLegibleOption(in: legibleGroup)
        }

        var removedTextTracks = Array(0..<textTrackCountFromSwift())
        let legibleOptions = playableLegibleOptionsFromSwift(legibleGroup) ?? []
        for element in legibleOptions {
            guard let option = AVFoundationClass.cast(element as AnyObject, to: AVFoundationClass.AVMediaSelectionOption) else {
                continue
            }
            if let position = removedTextTracks.lastIndex(where: { textTrackHasOptionFromSwift($0, option) }) {
                removedTextTracks.remove(at: position)
            } else {
                appendTextTrackFromSwift(legibleGroup, option)
            }
        }

        for (removedCount, index) in removedTextTracks.enumerated() {
            removeTextTrackFromSwift(index - removedCount)
        }
        reportTextTracksFromSwift()
    }

    #if ENABLE_ENCRYPTED_MEDIA
    @cxx
    @implementation
    func cdmInstanceDetached(_ instance: WebCore.CDMInstance) {
        #if HAVE_AVCONTENTKEYSESSION
        // Null for the attached instance and for a CDMInstance that is not FairPlay Streaming.
        assert(!Bool(fromCxx: newFairPlayInstance(instance)))
        m_cdmInstance = .init()
        #endif
    }

    @cxx
    @implementation
    func cdmInstanceAttached(_ instance: WebCore.CDMInstance) {
        #if HAVE_AVCONTENTKEYSESSION
        let fpsInstance = newFairPlayInstance(instance)
        guard Bool(fromCxx: fpsInstance) else {
            return
        }
        m_cdmInstance = fpsInstance
        #endif
    }

    @cxx
    @implementation
    func attemptToDecryptWithInstance(_ instance: WebCore.CDMInstance) {
        #if HAVE_AVCONTENTKEYSESSION
        guard let keyID = m_keyID.get(), let cdmInstance = m_cdmInstance.get() else {
            return
        }

        var keyIDs = WebCore.CDMKeyIDs()
        keyIDs.append(consuming: WebCore.CDMKeyID(keyID))
        if !cdmInstance.hasSessionForKeyIDs(keyIDs) {
            return
        }

        addContentKeyRecipientFromSwift(cdmInstance.contentKeySessionForKeyIDs(keyIDs).get())
        var keyURIToRequestMap = KeyURIToRequestMap()
        swap(&keyURIToRequestMap, &m_keyURIToRequestMap)
        for entry in keyURIToRequestMap {
            guard let request = entry.value.get() else {
                continue
            }
            request.contentInformationRequest?.contentType = AVFoundationSoftLink.AVStreamingKeyDeliveryContentKeyType
            request.finishLoading()
        }
        setWaitingForKey(false)
        #endif
    }
    #endif

    private static func fourCCName(_ value: UInt32) -> Swift.String {
        var name = Swift.String()
        for shift in stride(from: 24, through: 0, by: -8) {
            let byte = UInt8(truncatingIfNeeded: value >> UInt32(shift))
            if byte == 0 {
                break
            }
            name.unicodeScalars.append(Unicode.Scalar(byte))
        }
        return name
    }
}

// MARK: Loaded ranges, fullscreen and quality metrics

// The video performance metrics an AVPlayerLayer or a video renderer reports, each read by its key when asked for.
// FIXME: Read videoPerformanceMetrics and its counts directly when AVFoundationSPI.h declares its SPI under modules.
struct VideoPerformanceMetricsReader {
    private let metrics: NSObject?

    init(of object: NSObject?) {
        metrics = object?.value(forKey: "videoPerformanceMetrics") as? NSObject
    }

    var isAvailable: Bool { metrics != nil }
    var totalVideoFrames: UInt64 { count("totalNumberOfVideoFrames") }
    var droppedVideoFrames: UInt64 { count("numberOfDroppedVideoFrames") }
    var corruptedVideoFrames: UInt64 { count("numberOfCorruptedVideoFrames") }
    var displayCompositedVideoFrames: UInt64 { count("numberOfDisplayCompositedVideoFrames") }
    var totalFrameDelay: Double { (metrics?.value(forKey: "totalFrameDelay") as? NSNumber)?.doubleValue ?? 0 }

    private func count(_ key: Swift.String) -> UInt64 { (metrics?.value(forKey: key) as? NSNumber)?.uint64Value ?? 0 }
}

// Read on the background queue that asks for the layer's metrics: it touches no player state.
@_expose(Cxx)
func videoPlaybackQualityMetricsOfLayer(_ layerObject: NSObject?) -> WebCore.OptionalVideoPlaybackQualityMetrics {
    #if WTF_PLATFORM_WATCHOS
    return WebCore.OptionalVideoPlaybackQualityMetrics()
    #else
    guard let layer = AVFoundationClass.cast(layerObject, to: AVFoundationClass.AVPlayerLayer) else {
        return WebCore.OptionalVideoPlaybackQualityMetrics()
    }
    let metrics = VideoPerformanceMetricsReader(of: layer)
    guard metrics.isAvailable else {
        return WebCore.OptionalVideoPlaybackQualityMetrics()
    }
    var result = WebCore.VideoPlaybackQualityMetrics()
    result.totalVideoFrames = UInt32(truncatingIfNeeded: metrics.totalVideoFrames)
    result.droppedVideoFrames = UInt32(truncatingIfNeeded: metrics.droppedVideoFrames)
    result.corruptedVideoFrames = UInt32(truncatingIfNeeded: metrics.corruptedVideoFrames)
    result.totalFrameDelay = metrics.totalFrameDelay
    result.displayCompositedVideoFrames = UInt32(truncatingIfNeeded: metrics.displayCompositedVideoFrames)
    return WebCore.OptionalVideoPlaybackQualityMetrics(result)
    #endif
}

extension WebCore.MediaPlayerPrivateAVFoundationObjC {
    @cxx
    @implementation
    override func metadataLoaded() {
        metadataLoadedBody()
        processChapterTracks()
    }

    @cxx
    @implementation
    func loadedTimeRangesDidChange() {
        m_buffered.clear()
        let core = core
        for index in 0..<core.loadedRangeCount() {
            let range = core.loadedRange(index)
            m_buffered.add(toMediaTime(range.start), toMediaTime(range.end))
        }
        loadedTimeRangesChangedBody()
    }

    @cxx
    @implementation
    override func platformMaxTimeLoaded() -> WTF.MediaTime {
        if m_buffered.length() == 0 {
            return WTF.MediaTime.zero
        }
        return m_buffered.maximumBufferedTime()
    }

    @cxx
    @implementation
    override func syncTextTrackBounds() {
        m_videoLayerManager.get().syncTextTrackBounds()
    }

    @cxx
    @implementation
    func outputObscuredDueToInsufficientExternalProtectionChanged(_ newValue: Bool) {
        #if ENABLE_LEGACY_ENCRYPTED_MEDIA
        if newValue, let session = m_session.get() {
            let hdcpErrorCode = 0x4844_4350 // "HDCP" as a four-character code.
            session.playerDidReceiveError(NSError(domain: "com.apple.WebKit", code: hdcpErrorCode, userInfo: nil))
        }
        #endif

        #if ENABLE_ENCRYPTED_MEDIA && HAVE_AVCONTENTKEYSESSION
        if let cdmInstance = m_cdmInstance.get() {
            cdmInstance.outputObscuredDueToInsufficientExternalProtectionChanged(newValue)
        }
        #endif
    }

    @cxx
    @implementation
    func languageOfPrimaryAudioTrack() -> WTF.String {
        if !m_languageOfPrimaryAudioTrack.isNull() {
            return m_languageOfPrimaryAudioTrack
        }

        guard let item = m_avPlayerItem.get() else {
            return WTF.String("")
        }

        // If AVFoundation has an audible group, return the language of the currently selected audible option.
        let asset = m_avAsset.get()
        let audibleGroup = asset.flatMap { asset in
            let member = AVFoundationMember.mediaSelectionGroupForMediaCharacteristic(of: asset)
            return member?
                .mediaSelectionGroupForMediaCharacteristic(
                    AVFoundationSoftLink.AVMediaCharacteristicAudible.rawValue as NSString
                )
        }
        if let option = AVFoundationMember.selectedMediaOptionInMediaSelectionGroup(of: item)?
            .selectedMediaOptionInMediaSelectionGroup(audibleGroup)
        {
            let identifier = option.locale?.identifier
            m_languageOfPrimaryAudioTrack = identifier.map { WTF.String($0 as CFString) } ?? WTF.String()
            log(.Info, method: "languageOfPrimaryAudioTrack", ["language of selected audible option ", identifier ?? ""])
            return m_languageOfPrimaryAudioTrack
        }

        // AVFoundation synthesizes an audible group when there is only one ungrouped audio track if there is also a legible group (one or
        // more in-band text tracks). It doesn't know about out-of-band tracks, so if there is a single audio track return its language.
        let tracks = asset.flatMap {
            AVFoundationMember.tracksWithMediaType(of: $0)?.tracksWithMediaType(AVFoundationSoftLink.AVMediaTypeAudio.rawValue as NSString)
        }
        let audioTrackCount = tracks?.count ?? 0
        guard let tracks, audioTrackCount == 1 else {
            m_languageOfPrimaryAudioTrack = WTF.String("")
            log(.Info, method: "languageOfPrimaryAudioTrack", ["\(audioTrackCount)", " audio tracks, returning empty"])
            return m_languageOfPrimaryAudioTrack
        }

        let track = AVFoundationClass.cast(tracks.object(at: 0) as? NSObject, to: AVFoundationClass.AVAssetTrack)
        m_languageOfPrimaryAudioTrack = track.map { language(of: $0) } ?? emptyWTFString()
        log(
            .Info,
            method: "languageOfPrimaryAudioTrack",
            ["single audio track has language \"", makeLogString(m_languageOfPrimaryAudioTrack), "\""]
        )
        return m_languageOfPrimaryAudioTrack
    }

    @cxx
    @implementation
    func videoPlaybackQualityMetrics() -> WebCore.OptionalVideoPlaybackQualityMetrics {
        assert(WTF.isMainThread())
        return videoPlaybackQualityMetricsOfLayer(m_videoLayer.get())
    }

    @cxx
    @implementation
    func isInFullscreenOrPictureInPictureChanged(_ isInFullscreenOrPictureInPicture: Bool) {
        #if ENABLE_LINEAR_MEDIA_PLAYER
        assert(WTF.isMainThread())

        if m_isInFullscreenOrPictureInPicture == isInFullscreenOrPictureInPicture {
            return
        }

        m_isInFullscreenOrPictureInPicture = isInFullscreenOrPictureInPicture

        updateLayerAttachment()

        if isInFullscreenOrPictureInPicture {
            return
        }
        if let target = m_videoTarget.get() {
            m_videoTarget = .init(nil)
            log(.Info, method: "isInFullscreenOrPictureInPictureChanged", ["Clearing videoTarget"])
            m_avPlayer.get()?.removeVideoTarget(target)
        }
        #endif
    }

    @cxx
    @implementation
    func shouldAttachLayerToPlayer() -> Bool {
        #if ENABLE_LINEAR_MEDIA_PLAYER
        if m_isInFullscreenOrPictureInPicture && m_videoTarget.get() != nil {
            return false
        }
        #endif

        // 311380@main started detaching the video layer from the player when the page or the
        // element became non-visible. Some clients keep displaying the video layer they host
        // after hiding their web view, so for those keep the layer attached as it was before.
        return visibilityKeepsLayerAttachedFromSwift
    }

    #if WTF_PLATFORM_MAC
    @cxx
    @implementation
    func screenReservedChanged(_ reserved: Bool) {
        setAVPlayerScreenReserved(reserved)
    }
    #endif
}

// MARK: What the player's host forwards to

extension WebCore.MediaPlayerPrivateAVFoundationObjC {
    // FIXME: Call these directly from the host when Swift can call an @implementation member from another extension (no radar: not yet filed).
    fileprivate func tracksDidChangeFromSwift() {
        tracksDidChange()
    }

    fileprivate func setAssetFromSwift(_ asset: AVURLAsset?) {
        m_avAsset = .init(asset)
        attachAVObjectsToCore()
        processChapterTracks()
    }

    fileprivate func durationDidChangeFromSwift(_ duration: WTF.MediaTime) {
        durationDidChange(duration)
    }

    fileprivate func loadedTimeRangesDidChangeFromSwift() {
        loadedTimeRangesDidChange()
    }

    fileprivate func applyAudioTimePitchAlgorithmFromSwift() {
        applyAudioTimePitchAlgorithm()
    }

    fileprivate func currentTimeDidChangeFromSwift(_ time: WTF.MediaTime) {
        currentTimeDidChange(time)
    }
}

// MARK: MediaPlayerAVFoundationHost

extension WebCore.MediaPlayerAVFoundationHost: MediaPlayerAVFoundationLogging {
    func willLog(_ level: WebCore.MediaPlayerAVFoundationLogLevel) -> Bool {
        guard let player = m_player.get().get() else {
            return false
        }
        return player.willLogFromSwift(level, false)
    }

    func log(_ level: WebCore.MediaPlayerAVFoundationLogLevel, _ message: Span<UInt8>) {
        if let player = m_player.get().get() {
            player.logFromSwift(level, message)
        }
    }

    func playabilityLoaded() {
        if let player = m_player.get().get() {
            player.updateStates()
            player.playabilityKnown()
        }
    }

    func tracksDidChange() {
        m_player.get().get()?.tracksDidChangeFromSwift()
    }

    func trackEnabledDidChange(_ enabled: Bool) {
        m_player.get().get()?.trackEnabledDidChange(enabled)
    }

    func firstFrameAvailableDidChange(_ isReady: Bool) {
        m_player.get().get()?.firstFrameAvailableDidChange(isReady)
    }

    func setAsset(_ asset: AVURLAsset?) {
        m_player.get().get()?.setAssetFromSwift(asset)
    }

    #if ENABLE_WIRELESS_PLAYBACK_TARGET
    func playbackTargetIsWirelessDidChange() {
        m_player.get().get()?.playbackTargetIsWirelessDidChange()
    }
    #endif

    #if ENABLE_LEGACY_ENCRYPTED_MEDIA || ENABLE_ENCRYPTED_MEDIA
    func outputObscuredDueToInsufficientExternalProtectionChanged(_ obscured: Bool) {
        m_player.get().get()?.outputObscuredDueToInsufficientExternalProtectionChanged(obscured)
    }
    #endif

    func updateStates() {
        m_player.get().get()?.updateStates()
    }

    func tracksChanged() {
        m_player.get().get()?.tracksChangedFromSwift()
    }

    func sizeChanged() {
        m_player.get().get()?.sizeChanged()
    }

    func rateChanged() {
        m_player.get().get()?.rateChanged()
    }

    func durationDidChange(_ duration: CMTime) {
        m_player.get().get()?.durationDidChangeFromSwift(toMediaTime(duration))
    }

    func loadedTimeRangesDidChange() {
        m_player.get().get()?.loadedTimeRangesDidChangeFromSwift()
    }

    func seekableTimeRangesDidChange() {
        m_player.get().get()?.seekableTimeRangesChanged()
    }

    func seekCompleted(_ finished: Bool) {
        m_player.get().get()?.seekCompleted(finished)
    }

    func didEnd(_ currentTime: Double) {
        m_player.get().get()?.didEnd(currentTime)
    }

    func updateIsAudible() {
        m_player.get().get()?.updateIsAudible()
    }

    func applyAudioTimePitchAlgorithm() {
        m_player.get().get()?.applyAudioTimePitchAlgorithmFromSwift()
    }

    func currentTimeDidChange(_ time: CMTime) {
        m_player.get().get()?.currentTimeDidChangeFromSwift(toMediaTime(time))
    }

    func seeking() -> Bool {
        guard let player = m_player.get().get() else {
            return false
        }
        return player.seekingFromSwift()
    }

    func isCurrentPlaybackTargetWireless() -> Bool {
        #if ENABLE_WIRELESS_PLAYBACK_TARGET
        guard let player = m_player.get().get() else {
            return false
        }
        return player.isCurrentPlaybackTargetWireless()
        #else
        return false
        #endif
    }

    func playbackStateChanged() {
        m_player.get().get()?.mediaPlayerFromSwift()?.playbackStateChanged()
    }
}
