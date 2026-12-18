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

// The AVFoundation player's core: the AVPlayerItem's status, buffering, ranges, duration, size and enabled media as
// key-value observing reports them, the AVPlayer's rate and time control status, the requested rate and playing state,
// the current time and its extrapolation, seeking, the end of playback, and the video layer's readiness for display.
// MediaPlayerPrivateAVFoundationObjC.mm keeps the C++ player that implements MediaPlayerPrivateInterface, allocates the
// AVAsset and the AVPlayerItem (createAVURLAsset, createAVPlayerItemFromAsset) and hops the video layer's creation to
// the main thread. MediaPlayerPrivateAVFoundation.swift creates the AVPlayer and the AVPlayerLayer, sets up the AVAsset
// and the AVPlayerItem and handles the asset's loading, chapters, external playback, output obscuring and resource
// loader delegate; it reaches this through MediaPlayerAVFoundationCore's calls, and this reaches it through
// MediaPlayerAVFoundationHost.
//
// WebCore soft-links AVFoundation and CoreMedia: their symbols come from the generated accessors. No AVFoundation class
// is used where its class object would be needed.
//
// Threads: the main thread's, apart from what says otherwise.

internal import AVFoundation
internal import CoreMedia
internal import Synchronization
import WebCore_Private.Core.MediaPlayerAVFoundationHost
import WebCore_Private.Core.MediaPlayerPrivateAVFoundation

private typealias Player = WebCore.MediaPlayerPrivateAVFoundation

// Only differences of it are used. Not Foundation's Date: its resilient layout costs a metadata lookup per call.
private func wallClockNow() -> Double {
    CFAbsoluteTimeGetCurrent()
}

private func isValidAndNotEmpty(_ range: CMTimeRange) -> Bool {
    // CMTIMERANGE_IS_VALID and !CMTIMERANGE_IS_EMPTY.
    let start = range.start.flags
    let duration = range.duration.flags
    guard start.contains(.valid), duration.contains(.valid), range.duration.epoch == 0, range.duration.value >= 0 else {
        return false
    }
    return CMTimeCompare(range.duration, RendererTime.zero.time) != 0
}

private enum PlayerChange: Sendable {
    case willChangeLikelyToKeepUp
    case willChangeBufferEmpty
    case willChangeBufferFull
    case itemStatus(AVPlayerItem.Status)
    case likelyToKeepUp(Bool)
    case bufferEmpty(Bool)
    case bufferFull(Bool)
    case loadedTimeRanges([CMTimeRange])
    case seekableTimeRanges([CMTimeRange]?, Double, Double)
    case hasEnabledAudio(Bool)
    case hasEnabledVideo(Bool)
    case presentationSize(Float, Float)
    case duration(CMTime)
    case canPlayFastForward(Bool)
    case canPlayFastReverse(Bool)
    case rate(Double)
    case timeControlStatus(AVPlayer.TimeControlStatus)
    case didEnd(Double)
    case tracks(ObjectBox?)
    case trackEnabled(Bool)
    case readyForDisplay(Bool)
    #if ENABLE_WIRELESS_PLAYBACK_TARGET
    case playbackTargetIsWireless(Swift.String, Bool)
    #endif
    #if ENABLE_LEGACY_ENCRYPTED_MEDIA || ENABLE_ENCRYPTED_MEDIA
    case outputObscured(Bool)
    #endif
    case asset(AVURLAsset?)
    // A change that only logs, or does nothing.
    case logOnly(Swift.String)
    case none
}

private struct ObjectBox: @unchecked Sendable {
    let object: NSObject
}

// The live C++ players' cores, by their table keys, so that the C++ player's Swift members can reach theirs. Any thread.
private struct CoreTable {
    var lastKey: UInt64 = 0
    var cores: [UInt64: MediaPlayerAVFoundationCore] = [:]
}

private let coreTable = Mutex(CoreTable())

// What MediaPlayerPrivateAVFoundationObjC.mm calls.
@_expose(Cxx)
final class MediaPlayerAVFoundationCore: @unchecked Sendable {
    private let tableKey: UInt64
    private let host: WebCore.MediaPlayerAVFoundationHost
    private let listener: MediaPlayerItemListener
    private let loaderDelegate: any AVAssetResourceLoaderDelegate
    private var asset: AVAsset?
    private var player: AVPlayer?
    private var item: AVPlayerItem?
    private var periodicTimeObserver: AnyObject?
    @_expose(!Cxx)
    private(set) var reportedTracks: NSArray?
    // Held strongly, so that the observers are removed from the tracks they were added to.
    private var enabledObservedTracks: NSArray?
    private var isDetached = false
    private var observedVideoLayer: NSObject?

    private var changes: [UInt64: PlayerChange] = [:]
    private var lastChangeIdentifier: UInt64 = 0

    private var cachedItemStatus = AVPlayerItem.Status.unknown
    private var pendingStatusChanges = 0
    private var cachedLikelyToKeepUp = false
    private var cachedBufferEmpty = false
    private var cachedBufferFull = false
    private var cachedHasEnabledAudio = false
    private var cachedHasEnabledVideo = false
    private var cachedCanPlayFastForward = false
    private var cachedCanPlayFastReverse = false
    private var cachedPresentationSize: (width: Float, height: Float) = (0, 0)
    private var loadedRanges: [WebCore.MediaPlayerAVFoundationTimeRange] = []
    private var cachedSeekableRanges: [CMTimeRange]?
    private var cachedSeekableTimeRangesLastModifiedTime: Double?
    private var cachedLiveUpdateInterval: Double?

    private var cachedRate: Double = 0
    private var cachedTimeControlStatus = AVPlayer.TimeControlStatus.paused
    private var shouldObserveTimeControlStatus = false
    // The player whose time control status is observed, so that removing the observation can't throw.
    private var timeControlStatusObservedPlayer: AVPlayer?
    private var automaticallyWaitsToMinimizeStalling = false
    private var requestedPlaying = false
    private var requestedRate: Double = 1

    private var wallClockAtCachedCurrentTime: Double?
    private var timeControlStatusAtCachedCurrentTime = AVPlayer.TimeControlStatus.paused
    private var requestedRateAtCachedCurrentTime: Double = 0
    private var lastPeriodicObserverTime = RendererTime.zero

    @_expose(Cxx)
    init(_ host: WebCore.MediaPlayerAVFoundationHost) {
        tableKey = coreTable.withLock { table in
            table.lastKey += 1
            return table.lastKey
        }
        self.host = host
        loaderDelegate = makeLoaderDelegate(host)
        listener = MediaPlayerItemListener()
        listener.core = self
        coreTable.withLock { [tableKey] table in
            table.cores[tableKey] = self
        }
    }

    @_expose(Cxx)
    func registeredKey() -> UInt64 {
        tableKey
    }

    // The C++ player is being destroyed: its Swift members can't reach this from now on.
    @_expose(Cxx)
    func unregister() {
        _ = coreTable.withLock { [tableKey] table in
            table.cores.removeValue(forKey: tableKey)
        }
    }

    // The core of the live C++ player that holds this key.
    @_expose(!Cxx)
    static func registered(_ tableKey: UInt64) -> MediaPlayerAVFoundationCore {
        coreTable.withLock { table in
            table.cores[tableKey]!
        }
    }

    // MARK: The AVPlayer and AVPlayerItem

    // The asset, AVPlayer and AVPlayerItem that the C++ player has: the asset replaces the one before; the player and
    // the item are observed from now on.
    @_expose(!Cxx)
    func attachAsset(_ newAsset: AVAsset?) {
        asset = newAsset
    }

    @_expose(!Cxx)
    func observeChapters(of asset: AVAsset?) {
        listener.observeChapters(of: asset)
    }

    @_expose(!Cxx)
    func attachLoaderDelegate(to resourceLoader: AVAssetResourceLoader?) {
        setLoaderDelegate(loaderDelegate, of: resourceLoader)
    }

    @_expose(!Cxx)
    func attachPlayer(_ newPlayer: AVPlayer) {
        isDetached = false
        if let _ = player {
            return
        }
        player = newPlayer
        listener.observePlayer(newPlayer)
        automaticallyWaitsToMinimizeStalling = newPlayer.automaticallyWaitsToMinimizeStalling
        setShouldObserveTimeControlStatus(true)

        periodicTimeObserver =
            newPlayer.addPeriodicTimeObserver(forInterval: CMTime(value: 1, timescale: 10, flags: .valid, epoch: 0), queue: .main) {
                [weak self] time in
                guard let self else {
                    return
                }
                let mediaTime = RendererTime(time: time)
                if mediaTime == .zero && self.lastPeriodicObserverTime > .zero && !self.host.seeking() {
                    self.host.log(.Always, "MediaPlayerPrivateAVFoundationObjC::createAVPlayer PeriodicTimeObserver called with zero")
                }
                if mediaTime < .zero {
                    self.host.log(
                        .Always,
                        "MediaPlayerPrivateAVFoundationObjC::createAVPlayer PeriodicTimeObserver called with negative time \(mediaTime.logDescription)"
                    )
                }
                if mediaTime < self.lastPeriodicObserverTime {
                    self.host.log(
                        .Always,
                        "MediaPlayerPrivateAVFoundationObjC::createAVPlayer PeriodicTimeObserver went backwards, was \(self.lastPeriodicObserverTime.logDescription), is now \(mediaTime.logDescription)"
                    )
                }
                if !mediaTime.isFinite {
                    self.host.log(
                        .Always,
                        "MediaPlayerPrivateAVFoundationObjC::createAVPlayer PeriodicTimeObserver called with called with infinite time"
                    )
                }
                self.lastPeriodicObserverTime = mediaTime
                self.currentTimeDidChange(time)
            } as AnyObject
    }

    @_expose(!Cxx)
    func attachItem(_ newItem: AVPlayerItem) {
        isDetached = false
        if let _ = item {
            return
        }
        item = newItem
        listener.observeItem(newItem)
    }

    // The C++ player cancels loading: stop observing and forget what was observed.
    @_expose(Cxx)
    func detach() {
        listener.stopObservingChapters()
        if let item {
            listener.stopObservingItem(item)
        }
        if let player {
            listener.stopObservingPlayer(player)
            setShouldObserveTimeControlStatus(false)
            if let periodicTimeObserver {
                player.removeTimeObserver(periodicTimeObserver)
            }
        }
        periodicTimeObserver = nil
        item = nil
        player = nil
        asset = nil
        observeEnabled(of: nil)
        reportedTracks = nil
        isDetached = true

        pendingStatusChanges = 0
        cachedItemStatus = .unknown
        cachedSeekableRanges = nil
        cachedHasEnabledAudio = false
        cachedHasEnabledVideo = false
        cachedPresentationSize = (0, 0)
        loadedRanges = []
    }

    // MARK: The video layer

    // Observes the readiness of this AVPlayerLayer instead of the one before, or of none.
    @_expose(!Cxx)
    func attachVideoLayer(_ layer: NSObject?) {
        if layer === observedVideoLayer {
            return
        }
        if let observedVideoLayer {
            listener.stopObservingReadyForDisplay(observedVideoLayer)
        }
        observedVideoLayer = layer
        if let layer {
            listener.observeReadyForDisplay(layer)
        }
    }

    // MARK: Tracks

    @_expose(!Cxx)
    func observeEnabled(of tracks: NSArray?) {
        if let observed = enabledObservedTracks {
            for case let track as NSObject in observed {
                listener.stopObservingEnabled(track)
            }
        }
        enabledObservedTracks = tracks
        if let tracks {
            for case let track as NSObject in tracks {
                listener.observeEnabled(track)
            }
        }
    }

    // MARK: Loading the asset

    // Whether the asset is playable and its tracks, which the readiness state machine waits for.
    @_expose(!Cxx)
    func loadPlayability(_ asset: AVAsset) {
        let weakCore = WeakCore(self)
        loadValues(of: asset, assetPlayabilityKeys) {
            ensureOnWebCoreMainThread {
                weakCore.core?.host.playabilityLoaded()
            }
        }
    }

    // The asset's metadata keys, then each of its tracks' keys if its tracks loaded. The tracks are those of the asset
    // the core has when the asset's keys have loaded.
    @_expose(!Cxx)
    func loadMetadata() {
        guard let asset else {
            return
        }
        let group = DispatchGroup()
        group.enter()
        let groupBox = DispatchGroupBox(group: group)
        let weakCore = WeakCore(self)
        loadValues(of: asset, assetMetadataKeys) {
            WTF.callOnMainThreadWithBlock {
                if let asset = weakCore.core?.asset, hasLoaded(asset, forKey: "tracks") {
                    for element in AVFoundationMember.tracks(of: asset)?.tracks ?? NSArray() {
                        guard let track = AVFoundationClass.cast(element as AnyObject, to: AVFoundationClass.AVAssetTrack) else {
                            continue
                        }
                        groupBox.group.enter()
                        loadValues(of: track, assetTrackMetadataKeys) {
                            groupBox.group.leave()
                        }
                    }
                }
                groupBox.group.leave()
            }
        }
        group.notify(queue: .main) {
            WTF.callOnMainThreadWithBlock {
                weakCore.core?.host.metadataLoadingCompleted()
            }
        }
    }

    // MARK: Changes, in the order key-value observing reported them

    fileprivate func enqueue(_ change: PlayerChange) {
        // What reaches the main thread after the load was cancelled is dropped.
        if isDetached {
            return
        }
        lastChangeIdentifier += 1
        changes[lastChangeIdentifier] = change
        host.queueChange(lastChangeIdentifier)
    }

    // What reaches the main thread after the load was cancelled is dropped.
    fileprivate func queueChapterTracks() {
        if isDetached {
            return
        }
        host.queueChapterTracks()
    }

    // From the media player's event loop.
    @_expose(Cxx)
    func applyChange(_ identifier: UInt64) {
        guard let change = changes.removeValue(forKey: identifier) else {
            return
        }
        switch change {
        case .willChangeLikelyToKeepUp, .willChangeBufferEmpty, .willChangeBufferFull:
            pendingStatusChanges += 1
            logChange(change)
        case .itemStatus(let status):
            cachedItemStatus = status
            host.updateStates()
            logChange(change)
        case .likelyToKeepUp(let value):
            cachedLikelyToKeepUp = value
            settlePendingStatusChange()
            logChange(change)
        case .bufferEmpty(let value):
            cachedBufferEmpty = value
            settlePendingStatusChange()
            logChange(change)
        case .bufferFull(let value):
            cachedBufferFull = value
            settlePendingStatusChange()
            logChange(change)
        case .loadedTimeRanges(let ranges):
            loadedRanges = ranges.filter(isValidAndNotEmpty).map { WebCore.MediaPlayerAVFoundationTimeRange(start: $0.start, end: CMTimeRangeGetEnd($0)) }
            host.loadedTimeRangesDidChange()
            host.updateStates()
        case .seekableTimeRanges(let ranges, let lastModifiedTime, let liveUpdateInterval):
            cachedSeekableRanges = ranges
            cachedSeekableTimeRangesLastModifiedTime = lastModifiedTime
            cachedLiveUpdateInterval = liveUpdateInterval
            host.seekableTimeRangesDidChange()
            host.updateStates()
        case .hasEnabledAudio(let value):
            host.log(.Always, "MediaPlayerPrivateAVFoundationObjC::hasEnabledAudioDidChange \(value)")
            cachedHasEnabledAudio = value
            host.tracksChanged()
            host.updateStates()
            logChange(change)
        case .hasEnabledVideo(let value):
            host.log(.Always, "MediaPlayerPrivateAVFoundationObjC::hasEnabledVideoDidChange \(value)")
            cachedHasEnabledVideo = value
            host.tracksChanged()
            host.updateStates()
            logChange(change)
        case .presentationSize(let width, let height):
            cachedPresentationSize = (width, height)
            host.sizeChanged()
            host.updateStates()
            logChange(change)
        case .duration(let duration):
            host.durationDidChange(duration)
            logChange(change)
        case .canPlayFastForward(let value):
            cachedCanPlayFastForward = value
            logChange(change)
        case .canPlayFastReverse(let value):
            cachedCanPlayFastReverse = value
            logChange(change)
        case .rate(let rate):
            rateDidChange(rate)
            logChange(change)
        case .timeControlStatus(let status):
            timeControlStatusDidChange(status)
            logChange(change)
        case .tracks(let tracks):
            reportedTracks = tracks?.object as? NSArray
            host.tracksDidChange()
            logChange(change)
        case .trackEnabled(let enabled):
            host.trackEnabledDidChange(enabled)
            logChange(change)
        case .readyForDisplay(let ready):
            host.firstFrameAvailableDidChange(ready)
            logChange(change)
        #if ENABLE_WIRELESS_PLAYBACK_TARGET
        case .playbackTargetIsWireless:
            host.playbackTargetIsWirelessDidChange()
            logChange(change)
        #endif
        #if ENABLE_LEGACY_ENCRYPTED_MEDIA || ENABLE_ENCRYPTED_MEDIA
        case .outputObscured(let obscured):
            host.outputObscuredDueToInsufficientExternalProtectionChanged(obscured)
            logChange(change)
        #endif
        case .asset(let asset):
            host.setAsset(asset)
            logChange(change)
        case .didEnd(let currentTime):
            requestedPlaying = false
            timeControlStatusAtCachedCurrentTime = .paused
            wallClockAtCachedCurrentTime = nil
            host.didEnd(currentTime)
        case .logOnly:
            logChange(change)
        case .none:
            break
        }
    }

    private func logChange(_ change: PlayerChange) {
        guard host.willLog(.Debug) else {
            return
        }
        let description: Swift.String
        switch change {
        case .willChangeLikelyToKeepUp: description = "will change 'playbackLikelyToKeepUp'"
        case .willChangeBufferEmpty: description = "will change 'playbackBufferEmpty'"
        case .willChangeBufferFull: description = "will change 'playbackBufferFull'"
        case .itemStatus(let value): description = "did change 'status' to \(value.rawValue)"
        case .likelyToKeepUp(let value): description = "did change 'playbackLikelyToKeepUp' to \(value ? 1 : 0)"
        case .bufferEmpty(let value): description = "did change 'playbackBufferEmpty' to \(value ? 1 : 0)"
        case .bufferFull(let value): description = "did change 'playbackBufferFull' to \(value ? 1 : 0)"
        case .hasEnabledAudio(let value): description = "did change 'hasEnabledAudio' to \(value ? 1 : 0)"
        case .hasEnabledVideo(let value): description = "did change 'hasEnabledVideo' to \(value ? 1 : 0)"
        case .presentationSize(let width, let height): description = "did change 'presentationSize' to {\(width), \(height)}"
        case .duration(let value): description = "did change 'duration' to \(RendererTime(time: value).logDescription)"
        case .canPlayFastForward(let value): description = "did change 'canPlayFastForward' to \(value ? 1 : 0)"
        case .canPlayFastReverse(let value): description = "did change 'canPlayFastReverse' to \(value ? 1 : 0)"
        case .rate(let value): description = "did change 'rate' to \(value)"
        case .timeControlStatus(let value): description = "did change 'timeControlStatus' to \(value.rawValue)"
        case .logOnly("asset"):
            logObservedChange(["will", " change '", "asset", "'"])
            return
        case .logOnly(let keyPath): description = "will change '\(keyPath)'"
        case .tracks: description = "did change 'tracks'"
        case .trackEnabled(let value): description = "did change 'enabled' to \(value ? 1 : 0)"
        case .readyForDisplay(let value): description = "did change 'readyForDisplay' to \(value ? 1 : 0)"
        #if ENABLE_WIRELESS_PLAYBACK_TARGET
        case .playbackTargetIsWireless(let keyPath, let value):
            logObservedChange(["did change '", keyPath, "' to ", value ? "1" : "0"])
            return
        #endif
        #if ENABLE_LEGACY_ENCRYPTED_MEDIA || ENABLE_ENCRYPTED_MEDIA
        case .outputObscured(let value):
            logObservedChange(["did change '", "outputObscuredDueToInsufficientExternalProtection", "' to ", value ? "1" : "0"])
            return
        #endif
        case .asset:
            logObservedChange(["did", " change '", "asset", "'"])
            return
        case .loadedTimeRanges, .seekableTimeRanges, .didEnd, .none:
            return
        }
        host.log(.Debug, "MediaPlayerPrivateAVFoundation::observeValueForKeyPath \(description)")
    }

    private func logObservedChange(_ arguments: [Swift.String]) {
        host.log(.Debug, method: "MediaPlayerPrivateAVFoundation::observeValueForKeyPath", arguments)
    }

    private func settlePendingStatusChange() {
        assert(pendingStatusChanges > 0)
        pendingStatusChanges -= 1
        if pendingStatusChanges == 0 {
            host.updateStates()
        }
    }

    // MARK: Status

    // MediaPlayerPrivateAVFoundation::ItemStatus's value.
    @_expose(Cxx)
    func itemStatus() -> UInt8 {
        guard let _ = item else {
            return Player.MediaPlayerAVPlayerItemStatusDoesNotExist.rawValue
        }
        if cachedItemStatus == .unknown {
            return Player.MediaPlayerAVPlayerItemStatusUnknown.rawValue
        }
        if cachedItemStatus == .failed {
            return Player.MediaPlayerAVPlayerItemStatusFailed.rawValue
        }
        if cachedLikelyToKeepUp {
            return Player.MediaPlayerAVPlayerItemStatusPlaybackLikelyToKeepUp.rawValue
        }
        if cachedBufferFull {
            return Player.MediaPlayerAVPlayerItemStatusPlaybackBufferFull.rawValue
        }
        if cachedBufferEmpty {
            return Player.MediaPlayerAVPlayerItemStatusPlaybackBufferEmpty.rawValue
        }
        return Player.MediaPlayerAVPlayerItemStatusReadyToPlay.rawValue
    }

    @_expose(Cxx)
    func hasEnabledAudio() -> Bool {
        cachedHasEnabledAudio
    }

    @_expose(Cxx)
    func hasEnabledVideo() -> Bool {
        cachedHasEnabledVideo
    }

    @_expose(Cxx)
    func canPlayFastForward() -> Bool {
        cachedCanPlayFastForward
    }

    @_expose(Cxx)
    func canPlayFastReverse() -> Bool {
        cachedCanPlayFastReverse
    }

    // The asset's size, before there is an item.
    @_expose(Cxx)
    func presentationSizeDidChange(_ width: Float, _ height: Float) {
        cachedPresentationSize = (width, height)
        host.sizeChanged()
        host.updateStates()
    }

    @_expose(Cxx)
    func presentationWidth() -> Float {
        cachedPresentationSize.width
    }

    @_expose(Cxx)
    func presentationHeight() -> Float {
        cachedPresentationSize.height
    }

    // MARK: Ranges

    @_expose(Cxx)
    func loadedRangeCount() -> Int {
        loadedRanges.count
    }

    @_expose(Cxx)
    func loadedRange(_ index: Int) -> WebCore.MediaPlayerAVFoundationTimeRange {
        loadedRanges[index]
    }

    private func seekableRanges() -> [CMTimeRange] {
        // No Equatable comparison of CMTimeRange: its conformance is CoreMedia's overlay's.
        if case .none = cachedSeekableRanges, let item {
            cachedSeekableRanges = timeRanges(item.seekableTimeRanges as NSArray)
        }
        return cachedSeekableRanges ?? []
    }

    // Whether the C++ player's maximum seekable time is the duration instead.
    @_expose(Cxx)
    func hasSeekableRanges() -> Bool {
        !seekableRanges().isEmpty
    }

    @_expose(Cxx)
    func minTimeSeekable() -> CMTime {
        guard let ranges = cachedSeekableRanges, !ranges.isEmpty else {
            return RendererTime.zero.time
        }
        var minTimeSeekable = RendererTime.positiveInfinite
        var hasValidRange = false
        for range in ranges where isValidAndNotEmpty(range) {
            hasValidRange = true
            let start = RendererTime(time: range.start)
            if minTimeSeekable > start {
                minTimeSeekable = start
            }
        }
        return hasValidRange ? minTimeSeekable.time : RendererTime.zero.time
    }

    @_expose(Cxx)
    func maxTimeSeekable() -> CMTime {
        var maxTimeSeekable = RendererTime.zero
        for range in seekableRanges() where isValidAndNotEmpty(range) {
            let end = RendererTime(time: CMTimeRangeGetEnd(range))
            if maxTimeSeekable < end {
                maxTimeSeekable = end
            }
        }
        return maxTimeSeekable.time
    }

    @_expose(Cxx)
    func seekableTimeRangesLastModifiedTime() -> Double {
        if cachedSeekableTimeRangesLastModifiedTime == nil {
            var value: Double = 0
            if let item {
                value = doubleProperty(item, "seekableTimeRangesLastModifiedTime")
            }
            cachedSeekableTimeRangesLastModifiedTime = value
        }
        return cachedSeekableTimeRangesLastModifiedTime ?? 0
    }

    @_expose(Cxx)
    func liveUpdateInterval() -> Double {
        if cachedLiveUpdateInterval == nil {
            var value: Double = 0
            if let item {
                value = doubleProperty(item, "liveUpdateInterval")
            }
            cachedLiveUpdateInterval = value
        }
        return cachedLiveUpdateInterval ?? 0
    }

    // MARK: Rate

    @_expose(Cxx)
    func requestedRateValue() -> Double {
        requestedRate
    }

    @_expose(Cxx)
    func effectiveRate() -> Double {
        cachedTimeControlStatus == .waitingToPlayAtSpecifiedRate ? 0 : cachedRate
    }

    @_expose(Cxx)
    func timeControlStatus() -> Int {
        cachedTimeControlStatus.rawValue
    }

    @_expose(Cxx)
    func isPaused() -> Bool {
        cachedTimeControlStatus == .paused
    }

    @_expose(Cxx)
    func setRequestedRate(_ rate: Double) {
        requestedRate = rate
        if requestedPlaying {
            setPlayerRate(rate, nil)
        }
        wallClockAtCachedCurrentTime = nil
    }

    @_expose(Cxx)
    func play(_ hasHostTime: Bool, _ hostTime: UInt64) {
        requestedPlaying = true
        setPlayerRate(requestedRate, hasHostTime ? hostTime : nil)
    }

    @_expose(Cxx)
    func pause(_ hasHostTime: Bool, _ hostTime: UInt64) {
        requestedPlaying = false
        setPlayerRate(0, hasHostTime ? hostTime : nil)
    }

    private func setPlayerRate(_ rate: Double, _ hostTime: UInt64?) {
        host.applyAudioTimePitchAlgorithm()

        setShouldObserveTimeControlStatus(false)

        // -[AVPlayer setRate:time:atHostTime:] will throw if AVPlayer.automaticallyWaitsToMinimizeStalling
        // is set to YES. Disable when synchronized playback is indicated by the optional hostTime parameter
        // and enable otherwise.
        let shouldAutomaticallyWait = hostTime == nil
        if automaticallyWaitsToMinimizeStalling != shouldAutomaticallyWait {
            player?.automaticallyWaitsToMinimizeStalling = shouldAutomaticallyWait
            automaticallyWaitsToMinimizeStalling = shouldAutomaticallyWait
        }

        if let hostTime {
            let cmHostTime = CMClockMakeHostTimeFromSystemUnits(hostTime)
            host.log(
                .Info,
                "MediaPlayerPrivateAVFoundationObjC::setPlayerRate setting rate to \(rate) at host time \(CMTimeGetSeconds(cmHostTime))"
            )
            player?.setRate(Float(rate), time: RendererTime.invalid.time, atHostTime: cmHostTime)
        } else {
            player?.rate = Float(rate)
        }

        setShouldObserveTimeControlStatus(true)

        wallClockAtCachedCurrentTime = nil
    }

    private func setShouldObserveTimeControlStatus(_ shouldObserve: Bool) {
        if shouldObserve == shouldObserveTimeControlStatus {
            return
        }
        shouldObserveTimeControlStatus = shouldObserve
        if shouldObserve {
            guard let player else {
                return
            }
            if case .none = timeControlStatusObservedPlayer {
                listener.observeTimeControlStatus(player)
                timeControlStatusObservedPlayer = player
            }
            timeControlStatusDidChange(player.timeControlStatus)
        } else if let observedPlayer = timeControlStatusObservedPlayer {
            listener.stopObservingTimeControlStatus(observedPlayer)
            timeControlStatusObservedPlayer = nil
        }
    }

    private func rateDidChange(_ rate: Double) {
        if cachedRate == rate {
            return
        }
        cachedRate = rate
        host.updateStates()
        host.rateChanged()
    }

    private func timeControlStatusDidChange(_ timeControlStatus: AVPlayer.TimeControlStatus) {
        if cachedTimeControlStatus == timeControlStatus {
            return
        }

        host.log(
            .Always,
            "MediaPlayerPrivateAVFoundationObjC::timeControlStatusDidChange \(timeControlStatus.rawValue), observing = \(shouldObserveTimeControlStatus ? 1 : 0)"
        )

        if !shouldObserveTimeControlStatus {
            return
        }

        cachedTimeControlStatus = timeControlStatus
        host.rateChanged()
        host.updateIsAudible()
        wallClockAtCachedCurrentTime = nil

        if !host.isCurrentPlaybackTargetWireless() {
            return
        }

        let playerIsPlaying = cachedTimeControlStatus != .paused
        if playerIsPlaying != requestedPlaying {
            requestedPlaying = playerIsPlaying
            host.playbackStateChanged()
        }
    }

    // MARK: Time

    // After the C++ player checked that metadata is available and the item exists. The cached time itself reaches the
    // C++ player through currentTimeDidChange(), which converts it once.
    @_expose(Cxx)
    func currentTimeSample() -> WebCore.MediaPlayerAVFoundationTimeSample {
        guard let wallClockAtCachedCurrentTime else {
            return refreshCurrentTime()
        }
        guard timeControlStatusAtCachedCurrentTime == .playing else {
            return WebCore.MediaPlayerAVFoundationTimeSample(elapsed: 0, extrapolate: false)
        }
        return WebCore.MediaPlayerAVFoundationTimeSample(elapsed: (wallClockNow() - wallClockAtCachedCurrentTime) * requestedRateAtCachedCurrentTime, extrapolate: true)
    }

    @inline(never)
    private func refreshCurrentTime() -> WebCore.MediaPlayerAVFoundationTimeSample {
        if let item {
            currentTimeDidChange(item.currentTime())
        }
        guard timeControlStatusAtCachedCurrentTime == .playing, let wallClockAtCachedCurrentTime else {
            return WebCore.MediaPlayerAVFoundationTimeSample(elapsed: 0, extrapolate: false)
        }
        return WebCore.MediaPlayerAVFoundationTimeSample(elapsed: (wallClockNow() - wallClockAtCachedCurrentTime) * requestedRateAtCachedCurrentTime, extrapolate: true)
    }

    private func currentTimeDidChange(_ time: CMTime) {
        wallClockAtCachedCurrentTime = wallClockNow()
        timeControlStatusAtCachedCurrentTime = cachedTimeControlStatus
        requestedRateAtCachedCurrentTime = requestedRate
        host.currentTimeDidChange(time)
    }

    // MARK: Seeking

    @_expose(Cxx)
    func seek(_ time: CMTime, _ toleranceBefore: CMTime, _ toleranceAfter: CMTime) {
        // [AVPlayerItem seekToTime] will throw an exception if a tolerance is invalid or negative.
        var before = toleranceBefore
        var after = toleranceAfter
        if !before.flags.contains(.valid) || CMTimeCompare(before, RendererTime.zero.time) < 0 {
            before = RendererTime.positiveInfinite.time
        }
        if !after.flags.contains(.valid) || CMTimeCompare(after, RendererTime.zero.time) < 0 {
            after = RendererTime.positiveInfinite.time
        }

        setShouldObserveTimeControlStatus(false)
        item?.seek(to: time, toleranceBefore: before, toleranceAfter: after) { [weak self] finished in
            WTF.callOnMainThreadWithBlock { [weak self] in
                guard let self else {
                    return
                }
                self.setShouldObserveTimeControlStatus(true)
                self.host.seekCompleted(finished)
            }
        }
    }
}

private func timeRanges(_ array: NSArray?) -> [CMTimeRange] {
    guard let array else {
        return []
    }
    var ranges: [CMTimeRange] = []
    ranges.reserveCapacity(array.count)
    for value in array {
        if let value = value as? NSValue {
            ranges.append(value.timeRangeValue)
        }
    }
    return ranges
}

// AVPlayerItem's seekableTimeRangesLastModifiedTime and liveUpdateInterval, which are SPI.
private func doubleProperty(_ object: NSObject, _ key: Swift.String) -> Double {
    guard object.responds(to: NSSelectorFromString(key)) else {
        return 0
    }
    return (object.value(forKey: key) as? NSNumber)?.doubleValue ?? 0
}

private func boolValue(_ value: Any?) -> Bool {
    (value as? NSNumber)?.boolValue ?? false
}

private func intValue(_ value: Any?) -> Int {
    (value as? NSNumber)?.intValue ?? 0
}

private let itemKeyPaths = [
    "asset",
    "presentationSize",
    "status",
    "seekableTimeRanges",
    "loadedTimeRanges",
    "playbackLikelyToKeepUp",
    "playbackBufferFull",
    "playbackBufferEmpty",
    "duration",
    "hasEnabledAudio",
    "hasEnabledVideo",
    "canPlayFastForward",
    "canPlayFastReverse",
    "tracks",
]
private let rateKeyPath = "rate"
private let playerKeyPaths: [Swift.String] = {
    var keyPaths: [Swift.String] = []
    #if ENABLE_WIRELESS_PLAYBACK_TARGET
    keyPaths.append("externalPlaybackActive")
    keyPaths.append("allowsExternalPlayback")
    #endif
    #if ENABLE_LEGACY_ENCRYPTED_MEDIA || ENABLE_ENCRYPTED_MEDIA
    keyPaths.append("outputObscuredDueToInsufficientExternalProtection")
    #endif
    keyPaths.append(rateKeyPath)
    return keyPaths
}()
private let tracksKeyPath = "tracks"
private let enabledKeyPath = "enabled"
private let readyForDisplayKeyPath = "readyForDisplay"
private let timeControlStatusKeyPath = "timeControlStatus"

// Observes the AVPlayerItem's and AVPlayer's keys that the core caches, the item's end of playback and the video layer's
// readiness for display, and hands what they report to the core on the main thread.
// An Objective-C name with WebCore's "Web" prefix, not Swift's mangled one (check-for-inappropriate-objc-class-names).
@objc(WebMediaPlayerItemListener)
final class MediaPlayerItemListener: NSObject, @unchecked Sendable {
    fileprivate weak var core: MediaPlayerAVFoundationCore?
    private let backgroundQueue = DispatchQueue(label: "MediaPlayerAVFoundationCore Background Queue")

    func observeItem(_ item: NSObject) {
        NotificationCenter.default.addObserver(self, selector: #selector(didEnd(_:)), name: AVFoundationSoftLink.AVPlayerItemDidPlayToEndTimeNotification, object: item)
        for keyPath in itemKeyPaths {
            var options: NSKeyValueObservingOptions = [.new, .prior]
            if keyPath == "duration" {
                options.insert(.initial)
            }
            // Safety: the context is nil, and observeValue(forKeyPath:) reads none.
            unsafe item.addObserver(self, forKeyPath: keyPath, options: options, context: nil)
        }
    }

    func stopObservingItem(_ item: NSObject) {
        NotificationCenter.default.removeObserver(self, name: AVFoundationSoftLink.AVPlayerItemDidPlayToEndTimeNotification, object: item)
        for keyPath in itemKeyPaths {
            item.removeObserver(self, forKeyPath: keyPath)
        }
    }

    func observeChapters(of asset: AVAsset?) {
        NotificationCenter.default.addObserver(
            self,
            selector: #selector(chaptersDidChange(_:)),
            name: AVFoundationSoftLink.AVAssetChapterMetadataGroupsDidChangeNotification,
            object: asset
        )
    }

    func stopObservingChapters() {
        NotificationCenter.default.removeObserver(
            self,
            name: AVFoundationSoftLink.AVAssetChapterMetadataGroupsDidChangeNotification,
            object: nil
        )
    }

    func observeEnabled(_ track: NSObject) {
        // Safety: the context is nil, and observeValue(forKeyPath:) reads none.
        unsafe track.addObserver(self, forKeyPath: enabledKeyPath, options: [.new], context: nil)
    }

    func stopObservingEnabled(_ track: NSObject) {
        track.removeObserver(self, forKeyPath: enabledKeyPath)
    }

    func observeReadyForDisplay(_ layer: NSObject) {
        // Safety: the context is nil, and observeValue(forKeyPath:) reads none.
        unsafe layer.addObserver(self, forKeyPath: readyForDisplayKeyPath, options: [.new], context: nil)
    }

    func stopObservingReadyForDisplay(_ layer: NSObject) {
        layer.removeObserver(self, forKeyPath: readyForDisplayKeyPath)
    }

    // Safe: the context is nil, and nothing reads it.
    fileprivate func observePlayer(_ player: NSObject) {
        for keyPath in playerKeyPaths {
            // Safety: the context is nil, and observeValue(forKeyPath:) reads none.
            unsafe player.addObserver(self, forKeyPath: keyPath, options: [.new], context: nil)
        }
    }

    func stopObservingPlayer(_ player: NSObject) {
        for keyPath in playerKeyPaths {
            player.removeObserver(self, forKeyPath: keyPath)
        }
    }

    func observeTimeControlStatus(_ player: NSObject) {
        // Safety: the context is nil, and observeValue(forKeyPath:) reads none.
        unsafe player.addObserver(self, forKeyPath: timeControlStatusKeyPath, options: [.new], context: nil)
    }

    func stopObservingTimeControlStatus(_ player: NSObject) {
        player.removeObserver(self, forKeyPath: timeControlStatusKeyPath)
    }

    private func enqueue(_ change: PlayerChange) {
        ensureOnWebCoreMainThread { [weak self] in
            self?.core?.enqueue(change)
        }
    }

    @objc
    private func chaptersDidChange(_ notification: Notification) {
        ensureOnWebCoreMainThread { [weak self] in
            self?.core?.queueChapterTracks()
        }
    }

    @objc private func didEnd(_ notification: Notification) {
        var currentTime: Double = 0
        if let item = AVFoundationClass.cast(notification.object as AnyObject?, to: AVFoundationClass.AVPlayerItem) {
            currentTime = CMTimeGetSeconds(item.currentTime())
        }
        enqueue(.didEnd(currentTime))
    }

    override func observeValue(forKeyPath keyPath: Swift.String?, of object: Any?, change: [NSKeyValueChangeKey: Any]?, context: UnsafeMutableRawPointer?) {
        guard let keyPath else {
            return
        }
        let newValue = change?[.newKey]
        let willChange = boolValue(change?[.notificationIsPriorKey])

        if keyPath == rateKeyPath {
            enqueue(.rate((newValue as? NSNumber)?.doubleValue ?? 0))
            return
        }
        if keyPath == timeControlStatusKeyPath {
            enqueue(.timeControlStatus(AVPlayer.TimeControlStatus(rawValue: intValue(newValue)) ?? .paused))
            return
        }
        if keyPath == enabledKeyPath {
            enqueue(.trackEnabled(boolValue(newValue)))
            return
        }
        if keyPath == readyForDisplayKeyPath {
            enqueue(.readyForDisplay(boolValue(newValue)))
            return
        }

        if keyPath == "seekableTimeRanges" {
            // -liveUpdateInterval and -seekableTimeRangesLastModifiedTime are not KVO observable, but may also hang when queried.
            // Query their values here on a background thread, and pass to the main thread for caching.
            let ranges = (newValue as? NSArray).map { timeRanges($0) }
            if let object = object as? NSObject, let item = AVFoundationClass.cast(object, to: AVFoundationClass.AVPlayerItem) {
                let box = ObjectBox(object: item)
                backgroundQueue.async { [weak self] in
                    guard let item = AVFoundationClass.cast(box.object, to: AVFoundationClass.AVPlayerItem) else {
                        return
                    }
                    let lastModifiedTime = doubleProperty(item, "seekableTimeRangesLastModifiedTime")
                    let liveUpdateInterval = doubleProperty(item, "liveUpdateInterval")
                    self?.enqueue(.seekableTimeRanges(ranges, lastModifiedTime, liveUpdateInterval))
                }
            }
        }

        if willChange {
            switch keyPath {
            case "playbackLikelyToKeepUp": enqueue(.willChangeLikelyToKeepUp)
            case "playbackBufferEmpty": enqueue(.willChangeBufferEmpty)
            case "playbackBufferFull": enqueue(.willChangeBufferFull)
            case "loadedTimeRanges", "seekableTimeRanges": enqueue(.none)
            default: enqueue(.logOnly(keyPath))
            }
            return
        }

        switch keyPath {
        case "status":
            enqueue(.itemStatus(AVPlayerItem.Status(rawValue: intValue(newValue)) ?? .unknown))
        case "playbackLikelyToKeepUp":
            enqueue(.likelyToKeepUp(boolValue(newValue)))
        case "playbackBufferEmpty":
            enqueue(.bufferEmpty(boolValue(newValue)))
        case "playbackBufferFull":
            enqueue(.bufferFull(boolValue(newValue)))
        case "loadedTimeRanges":
            enqueue(.loadedTimeRanges(timeRanges(newValue as? NSArray)))
        case "hasEnabledAudio":
            enqueue(.hasEnabledAudio(boolValue(newValue)))
        case "hasEnabledVideo":
            enqueue(.hasEnabledVideo(boolValue(newValue)))
        case "presentationSize":
            // The item's size, which the change's NSValue holds; NSValue's size accessor is AppKit's.
            var size = CGSize.zero
            if let object = object as? NSObject, let item = AVFoundationClass.cast(object, to: AVFoundationClass.AVPlayerItem) {
                size = item.presentationSize
            }
            enqueue(.presentationSize(Float(size.width), Float(size.height)))
        case "duration":
            enqueue(.duration((newValue as? NSValue)?.timeValue ?? RendererTime.invalid.time))
        case "canPlayFastReverse":
            enqueue(.canPlayFastReverse(boolValue(newValue)))
        case "canPlayFastForward":
            enqueue(.canPlayFastForward(boolValue(newValue)))
        case "seekableTimeRanges":
            enqueue(.none)
        case tracksKeyPath:
            enqueue(.tracks((newValue as? NSArray).map { ObjectBox(object: $0) }))
        #if ENABLE_WIRELESS_PLAYBACK_TARGET
        case "externalPlaybackActive", "allowsExternalPlayback":
            enqueue(.playbackTargetIsWireless(keyPath, boolValue(newValue)))
        #endif
        #if ENABLE_LEGACY_ENCRYPTED_MEDIA || ENABLE_ENCRYPTED_MEDIA
        case "outputObscuredDueToInsufficientExternalProtection":
            enqueue(.outputObscured(boolValue(newValue)))
        #endif
        case "asset":
            enqueue(.asset(AVFoundationClass.cast(newValue as AnyObject?, to: AVFoundationClass.AVURLAsset)))
        default:
            break
        }
    }
}

let assetPlayabilityKeys = ["playable", "tracks"]
let assetMetadataKeys = [
    "duration",
    "naturalSize",
    "preferredTransform",
    "preferredVolume",
    "preferredRate",
    "playable",
    "resolvedURL",
    "tracks",
    "availableMediaCharacteristicsWithMediaSelectionOptions",
    "availableChapterLocales",
    "variants",
]
private let assetTrackMetadataKeys = ["totalSampleDataLength", "mediaType", "enabled", "preferredTransform", "naturalSize", "formatDescriptions"]

// WTF's ensureOnMainThread(): WebCore's main thread, which is the web thread in iOS WebKitLegacy.
func ensureOnWebCoreMainThread(_ body: @escaping @Sendable () -> Void) {
    if WTF.isMainThread() {
        body()
        return
    }
    WTF.callOnMainThreadWithBlock(body)
}

// A weak reference to the core that AVFoundation's completions carry to the main thread, so that only the main thread
// ever holds the core strongly.
private struct WeakCore: @unchecked Sendable {
    weak var core: MediaPlayerAVFoundationCore?

    init(_ core: MediaPlayerAVFoundationCore) {
        self.core = core
    }
}

private struct DispatchGroupBox: @unchecked Sendable {
    let group: DispatchGroup
}

// AVFoundation deprecates these callbacks in favour of async loading; the readiness state machine is callback driven.
#if hasAttribute(diagnose)
@diagnose(DeprecatedDeclaration, as: ignored, reason: "the readiness state machine is driven by these completions")
#endif
private func loadValues(of asset: AVAsset, _ keys: [Swift.String], _ completion: @escaping @Sendable () -> Void) {
    asset.loadValuesAsynchronously(forKeys: keys, completionHandler: completion)
}

#if hasAttribute(diagnose)
@diagnose(DeprecatedDeclaration, as: ignored, reason: "the readiness state machine is driven by these completions")
#endif
private func loadValues(of track: AVAssetTrack, _ keys: [Swift.String], _ completion: @escaping @Sendable () -> Void) {
    track.loadValuesAsynchronously(forKeys: keys, completionHandler: completion)
}
