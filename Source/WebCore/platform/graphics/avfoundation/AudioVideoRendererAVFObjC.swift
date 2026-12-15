// Copyright (C) 2025 Apple Inc. All rights reserved.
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

// The audio and video renderer's core: the tracks, the synchronizer's rate and time, seeking, stalling at a time, the
// time observers, readiness for more samples, which renderer the video goes to, the display layer, video renderer and
// audio renderers it makes and configures, and the video sample renderer (VideoMediaSampleRenderer.swift).
// AudioVideoRendererAVFObjC.mm keeps the C++ renderer that implements AudioVideoRenderer: the clients' callbacks and
// promises, the shared timebase, the synchronizer, the layer manager, content keys, and the decompression session,
// which this reaches through AudioVideoRendererHost. In the GPU process, the renderer receiver
// (RemoteAudioVideoRendererProxyManager.swift) is the core's client instead of the C++ renderer's callbacks and promises.
//
// WebCore soft-links AVFoundation and CoreMedia: their symbols come from the generated accessors. No AVFoundation class
// is used where its class object would be needed.
//
// Threads: the main thread's, apart from what says otherwise.

internal import AVFoundation
internal import CoreMedia
internal import QuartzCore
internal import Synchronization
public import WebCore_Private.Core.AudioVideoRendererAVFObjC
import WebCore_Private.Core.AudioVideoRendererHost
import WebCore_Private.Core.WebCoreObjCExceptionCatching
import os

// TrackInfoTrackType.
private enum TrackType: UInt8 {
    case unknown = 0
    case audio = 1
    case video = 2
    case text = 3
}

// PlatformMediaError; AudioVideoRendererAVFObjC.mm checks the values.
private enum PlatformMediaError: UInt8 {
    case decoderCreationError = 9
    case audioDecodingError = 13
    case videoDecodingError = 14
    case hardwareDecoderUnavailable = 19
}

private enum SeekState {
    case seeking
    case waitingForAvailableFrame
    case completed

    var name: Swift.String {
        switch self {
        case .seeking: "Seeking"
        case .waitingForAvailableFrame: "WaitingForAvailableFame"
        case .completed: "SeekCompleted"
        }
    }
}

private enum DisplayLayerState {
    case addedToSynchronizer
    case pendingRemovalFromSynchronizer
    case removedFromSynchronizer
}

private enum AcceleratedVideoMode {
    case layer
    case videoRenderer
}

private struct AudioTrack {
    var hasAudibleSample = false
    var readyToRequestAudioData = true
    var requestPending = false
    var renderer: AudioRendererHandle?
}

private struct PublishState {
    var stallCap: RendererTime?
    var publishedTimeFloor = RendererTime.zero
}

// WebCore::VideoRendererPreference.
private let prefersDecompressionSession: UInt8 = 1 << 0
private let useDecompressionSessionForProtectedContent: UInt8 = 1 << 2
private let requiresHardwareDecoder: UInt8 = 1 << 5

// QuartzCoreSPI.h's, which WebCore's Swift doesn't see.
private let toneMapToStandardDynamicRangeKey = "toneMapToStandardDynamicRange"
private let toneMapToStandardDynamicRangeSetter = "setToneMapToStandardDynamicRange:"

// Sets a BOOL property that not every SDK declares to Swift, if the object has its setter, set<Key>:, which key-value
// coding calls.
private func setBoolPropertyIfResponds(_ object: NSObject, _ key: Swift.String, _ value: Bool) {
    guard object.responds(to: NSSelectorFromString("set\(key.prefix(1).uppercased())\(key.dropFirst()):")) else {
        return
    }
    object.setValue(NSNumber(value: value), forKey: key)
}

private let couldNotFindVideoDecoderError = -12906 // kVTCouldNotFindVideoDecoderErr
private let videoDecoderNotAvailableNowError = -12913 // kVTVideoDecoderNotAvailableNowErr

private func isNumeric(_ time: CMTime) -> Bool {
    time.flags.contains(timeValid) && time.flags.intersection(timeSpecial).isEmpty
}

private func utf8(_ string: Swift.String) -> ContiguousArray<UInt8> {
    ContiguousArray(string.utf8)
}

// A WTF::MediaTime's value, time scale and flags: how the GPU process's renderer receiver gets and replies with times.
@_spi(WebKitGPU)
public struct AudioVideoRendererTime: Sendable, Equatable {
    public var value: Int64
    public var scale: UInt32
    public var flags: UInt8

    // MediaTime's flags.
    private static let valid: UInt8 = 1 << 0
    private static let hasBeenRounded: UInt8 = 1 << 1
    private static let positiveInfinite: UInt8 = 1 << 2
    private static let negativeInfinite: UInt8 = 1 << 3
    private static let indefinite: UInt8 = 1 << 4
    private static let doubleValue: UInt8 = 1 << 5

    public static let indefiniteTime = AudioVideoRendererTime(value: 0, scale: 1, flags: valid | indefinite)

    // As MediaTime(value, scale, flags), which makes a valid time without a scale infinite.
    public init(value: Int64, scale: UInt32, flags: UInt8) {
        if scale != 0 || flags & Self.valid == 0 {
            self.value = value
            self.scale = scale
            self.flags = flags
            return
        }
        self.value = value < 0 ? -1 : 0
        self.scale = 1
        self.flags = (value < 0 ? Self.negativeInfinite : Self.positiveInfinite) | Self.valid
    }

    // PAL::toMediaTime().
    init(_ time: CMTime) {
        func has(_ required: CMTimeFlags) -> Bool {
            time.flags.intersection(required) == required
        }
        var flags: UInt8 = 0
        if has(.valid) {
            flags |= Self.valid
        }
        if has([.valid, .hasBeenRounded]) {
            flags |= Self.hasBeenRounded
        }
        if has([.valid, .positiveInfinity]) {
            flags |= Self.positiveInfinite
        }
        if has([.valid, .negativeInfinity]) {
            flags |= Self.negativeInfinite
        }
        if has([.valid, .indefinite]) {
            flags |= Self.indefinite
        }
        self.init(value: time.value, scale: UInt32(bitPattern: time.timescale), flags: flags)
    }

    // PAL::toCMTime().
    var time: CMTime {
        var time: CMTime
        if flags & Self.doubleValue != 0 {
            time = CMTimeMakeWithSeconds(Double(bitPattern: UInt64(bitPattern: value)), preferredTimescale: Int32(truncatingIfNeeded: scale))
        } else {
            time = CMTimeMake(value: value, timescale: Int32(truncatingIfNeeded: scale))
        }
        if flags & Self.valid != 0 {
            time.flags.insert(.valid)
        } else {
            time.flags.remove(.valid)
        }
        if flags & Self.hasBeenRounded != 0 {
            time.flags.insert(.hasBeenRounded)
        }
        if flags & Self.positiveInfinite != 0 {
            time.flags.insert(.positiveInfinity)
        }
        if flags & Self.negativeInfinite != 0 {
            time.flags.insert(.negativeInfinity)
        }
        return time
    }
}

// What the renderer's client hears, on the main thread: the C++ renderer through AudioVideoRendererHost, unless the GPU
// process's renderer receiver set itself as the client (setClient(_:)).
protocol AudioVideoRendererEventSink: AnyObject, Sendable {
    func notifyError(_ error: UInt8)
    func firstFrameAvailable()
    func hasAvailableVideoFrame(_ presentationTime: CMTime, _ displayTime: Double)
    func requiresFlushToResume()
    func renderingModeChanged()
    func sizeChanged(_ time: CMTime, _ width: Float, _ height: Float)
    func effectiveRateChanged(_ rate: Double)
    func mediaDataRequestSettled(_ isVideo: Bool, _ trackId: UInt64, _ resolved: Bool)
    func seekSettled(_ resolved: Bool)
    func timeReached(_ boundary: CMTime)
    func performTask(_ now: CMTime)
    func timeObserverFired(_ time: CMTime)
    func audioRendererWasFlushed(_ trackId: UInt64, _ time: CMTime)
}

private final class HostEventSink: AudioVideoRendererEventSink, @unchecked Sendable {
    private let host: WebCore.AudioVideoRendererHost

    init(_ host: WebCore.AudioVideoRendererHost) {
        self.host = host
    }

    func notifyError(_ error: UInt8) { host.notifyError(error) }
    func firstFrameAvailable() { host.firstFrameAvailable() }
    func hasAvailableVideoFrame(_ presentationTime: CMTime, _ displayTime: Double) { host.hasAvailableVideoFrame(presentationTime, displayTime) }
    func requiresFlushToResume() { host.requiresFlushToResume() }
    func renderingModeChanged() { host.renderingModeChanged() }
    func sizeChanged(_ time: CMTime, _ width: Float, _ height: Float) { host.sizeChanged(time, width, height) }
    func effectiveRateChanged(_ rate: Double) { host.effectiveRateChanged(rate) }
    func mediaDataRequestSettled(_ isVideo: Bool, _ trackId: UInt64, _ resolved: Bool) { host.mediaDataRequestSettled(isVideo, trackId, resolved) }
    func seekSettled(_ resolved: Bool) { host.seekSettled(resolved) }
    func timeReached(_ boundary: CMTime) { host.timeReached(boundary) }
    func performTask(_ now: CMTime) { host.performTask(now) }
    func timeObserverFired(_ time: CMTime) { host.timeObserverFired(time) }
    func audioRendererWasFlushed(_ trackId: UInt64, _ time: CMTime) { host.audioRendererWasFlushed(trackId, time) }
}

// The GPU process's renderer receiver, as the renderer's client. Each call is on the main thread. The C++ renderer's own
// callbacks still hear when the first frame is available and when the rendering mode changes, which the layers and their
// hosting depend on.
@_spi(WebKitGPU)
public protocol AudioVideoRendererClient: AnyObject, Sendable {
    // A PlatformMediaError.
    func rendererErrorOccurred(_ error: UInt8)
    func rendererHasAvailableVideoFrame(_ presentationTime: AudioVideoRendererTime, _ displayTime: Double)
    func rendererRequiresFlushToResume()
    func rendererSizeChanged(_ time: AudioVideoRendererTime, width: Float, height: Float)
    func rendererEffectiveRateChanged(_ rate: Double)
    // After requestMediaDataWhenReady(_:) returned .later.
    func rendererMediaDataRequestSettled(trackId: UInt64, resolved: Bool)
    // After finishSeek(_:) returned true.
    func rendererSeekSettled(_ resolved: Bool)
    // After notifyTimeReachedAndStall(_:) returned false.
    func rendererTimeReached()
    // After performTaskAtTime(_:).
    func rendererPerformTask()
    // After setTimeObserver(interval:).
    func rendererTimeObserverFired()
    func rendererAudioRendererWasFlushed(trackId: UInt64, time: AudioVideoRendererTime)
}

private final class ClientEventSink: AudioVideoRendererEventSink, Sendable {
    private weak let client: (any AudioVideoRendererClient)?
    private let host: HostEventSink

    init(_ client: any AudioVideoRendererClient, host: HostEventSink) {
        self.client = client
        self.host = host
    }

    func notifyError(_ error: UInt8) { client?.rendererErrorOccurred(error) }
    func firstFrameAvailable() { host.firstFrameAvailable() }
    func hasAvailableVideoFrame(_ presentationTime: CMTime, _ displayTime: Double) { client?.rendererHasAvailableVideoFrame(AudioVideoRendererTime(presentationTime), displayTime) }
    func requiresFlushToResume() { client?.rendererRequiresFlushToResume() }
    func renderingModeChanged() { host.renderingModeChanged() }
    func sizeChanged(_ time: CMTime, _ width: Float, _ height: Float) { client?.rendererSizeChanged(AudioVideoRendererTime(time), width: width, height: height) }
    func effectiveRateChanged(_ rate: Double) { client?.rendererEffectiveRateChanged(rate) }
    func mediaDataRequestSettled(_ isVideo: Bool, _ trackId: UInt64, _ resolved: Bool) { client?.rendererMediaDataRequestSettled(trackId: trackId, resolved: resolved) }
    func seekSettled(_ resolved: Bool) { client?.rendererSeekSettled(resolved) }
    func timeReached(_ boundary: CMTime) { client?.rendererTimeReached() }
    func performTask(_ now: CMTime) { client?.rendererPerformTask() }
    func timeObserverFired(_ time: CMTime) { client?.rendererTimeObserverFired() }
    func audioRendererWasFlushed(_ trackId: UInt64, _ time: CMTime) { client?.rendererAudioRendererWasFlushed(trackId: trackId, time: AudioVideoRendererTime(time)) }
}

// VideoPlaybackQualityMetrics.
@_spi(WebKitGPU)
public struct AudioVideoRendererPlaybackQuality: Sendable {
    public var totalVideoFrames: UInt32
    public var droppedVideoFrames: UInt32
    public var corruptedVideoFrames: UInt32
    public var totalFrameDelay: Double
    public var displayCompositedVideoFrames: UInt32
}

private let performanceLog = Logger(subsystem: "com.apple.WebKit", category: "MediaPerformance")

// What the C++ FrameRateMonitor observed of the decoded frames: the rate over the last 2 s, once the frames span 1 s.
private struct FrameRateMonitor {
    private var timeStamps: [Double] = []
    private var observedFrameRate = 0.0

    mutating func update(_ frameTime: Double) -> Double {
        let lastFrameTime = timeStamps.last ?? frameTime
        let expected = 1 / observedFrameRate
        if observedFrameRate != 0, frameTime - lastFrameTime > 3 / observedFrameRate {
            let delay = lastFrameTime - frameTime
            performanceLog.error(
                "VideoMediaSampleRenderer Frame decoding allowance exceeded:\(delay, format: .fixed(precision: 6)) expected:\(expected, format: .fixed(precision: 6))"
            )
        }
        timeStamps.append(frameTime)
        timeStamps.removeAll { $0 <= frameTime - 2 }
        let queueDuration = timeStamps[timeStamps.count - 1] - timeStamps[0]
        if queueDuration > 1 {
            observedFrameRate = Double(timeStamps.count) / queueDuration
        }
        return observedFrameRate
    }
}

private struct WeakAudioVideoRendererCore {
    weak var core: AudioVideoRendererCore?
}

// The cores by token, which the C++ renderer that owns each hands out (AudioVideoRendererAVFObjC::swiftToken()).
private struct AudioVideoRendererTokens {
    var lastToken: UInt64 = 0
    var cores: [UInt64: WeakAudioVideoRendererCore] = [:]
}

private let audioVideoRendererTokens = Mutex(AudioVideoRendererTokens())

private struct VideoRendererPurgeTimer {
    var source: DispatchSource?
    var rendererIdentifier: UInt64 = 0
}

// Periodic dispatch timer that broadcasts ticks to the cores that publish to a shared timebase. A single dispatch source
// serves every registered core; the source is suspended whenever there is none, so an idle process pays no wakeups.
private final class PeriodicSharedTimer: Sendable {
    private struct State {
        var active = false
        var clients: [ObjectIdentifier: WeakAudioVideoRendererCore] = [:]
    }

    // Never deinitialised.
    static let shared = PeriodicSharedTimer(interval: .milliseconds(100), leeway: .milliseconds(10))

    private let source: any DispatchSourceTimer
    private let state = Mutex(State())

    private init(interval: DispatchTimeInterval, leeway: DispatchTimeInterval) {
        let queue = DispatchQueue(label: "WebCore PeriodicSharedTimer", autoreleaseFrequency: .workItem)
        source = DispatchSource.makeTimerSource(queue: queue)
        source.schedule(deadline: .now(), repeating: interval, leeway: leeway)
        source.setEventHandler { [weak self] in
            self?.fire()
        }
        // The source starts inactive; add() resumes it when the first core registers.
    }

    deinit {
        // Releasing the last reference to an inactive or suspended source is undefined, so resume it before cancelling.
        if !state.withLock({ $0.active }) {
            source.resume()
        }
        source.cancel()
    }

    // On the timer's queue. While it runs, each core is kept alive by the strong reference the copy holds.
    private func fire() {
        let cores = state.withLock { $0.clients.values.compactMap(\.core) }
        for core in cores {
            core.publishFromSharedTimer()
        }
    }

    func add(_ core: AudioVideoRendererCore) {
        state.withLock { state in
            state.clients[ObjectIdentifier(core)] = WeakAudioVideoRendererCore(core: core)
            if state.active {
                return
            }
            state.active = true
            source.resume()
        }
    }

    func remove(_ core: AudioVideoRendererCore) {
        state.withLock { state in
            state.clients.removeValue(forKey: ObjectIdentifier(core))
            if !state.clients.isEmpty || !state.active {
                return
            }
            state.active = false
            source.suspend()
        }
    }
}

// What AudioVideoRendererAVFObjC.mm calls, and what AudioVideoRendererMainActorCore lets the GPU process's renderer
// receiver call.
@_expose(Cxx)
final class AudioVideoRendererCore: @unchecked Sendable, VideoMediaSampleRendererClient, WebAVSampleBufferListenerClient {
    private let host: WebCore.AudioVideoRendererHost
    private let tokenValue: UInt64
    private var events: any AudioVideoRendererEventSink
    private let synchronizer: AVSampleBufferRenderSynchronizer
    private let configuration: WebCore.AudioVideoRendererConfiguration
    private var listener: WebAVSampleBufferListener?
    private let startupTime = ProcessInfo.processInfo.systemUptime

    // Any thread.
    private let publishState = Mutex<PublishState>(PublishState())
    // The video sample renderer, for the decompression session's and the purge timer's callbacks on its queue.
    private let videoRendererForQueue = Mutex<VideoMediaSampleRendererCore?>(nil)
    // The video sample renderer's purge timer on the synchronizer's timebase, and that renderer's identifier.
    private let videoRendererPurgeTimer = Mutex<VideoRendererPurgeTimer>(VideoRendererPurgeTimer())

    // Main.
    private var isShutdown = false
    private var isDestroyed = false
    private var trackTypes: [UInt64: TrackType] = [:]
    private var enabledVideoTrackId: UInt64?
    private var audioTracks: [UInt64: AudioTrack] = [:]
    private var videoRenderer: VideoMediaSampleRendererCore?
    private var lastVideoRendererIdentifier: UInt64 = 0
    private var displayLayer: DisplayLayerHandle?
    private var displayLayerState = DisplayLayerState.removedFromSynchronizer
    // AVSampleBufferVideoRenderers, held as NSObjects: typed, the arrays would need the class object, which WebCore
    // doesn't link.
    private var videoRendererForTarget: NSObject?
    // A video renderer for the target that the layer replaced, until the synchronizer lets it go.
    private var expiredVideoRendererPendingRemoval: NSObject?
    private var expiringVideoRenderers: [NSObject] = []
    private var shouldMaintainAspectRatio = true
    private var shouldDisableHDR = false
    private var hasVideoTarget = false
    private var isPlaying = false
    private var rate: Double = 1
    private var lastSetSyncRate: Float = 0
    private var lastSeekTime = RendererTime.zero
    private var seekState = SeekState.completed
    private var seekPending = false
    private var isSynchronizerSeeking = false
    private var hasAvailableVideoFrame = false
    private var allRenderersHaveAvailableSamples = false
    private var videoRequestTrackId: UInt64?
    private var videoDataRequestInFlight = false
    private var readyToRequestVideoData = true
    private var hasEverSubmittedVideoSample = false
    private var preferences: UInt8 = 0
    private var hasProtectedVideoContent = false
    private var renderingCanBeAccelerated = false
    private var isRenderingCompressedVideo = false
    private var keyframeNeeded = true
    private var cachedSize: (width: Float, height: Float)?
    private var sizeChangeObservers: [AnyObject] = []
    private var hasSizeChangedCallback = false
    private var hasAvailableVideoFrameCallback = false
    private var resourceOwner: TaskIdentityToken?
    private var lastPixelBuffer: CVBuffer?
    private var needsPlaceholderImage = false
    private var copiedPixelBufferTime = RendererTime.invalid
    private let frameRateMonitor = Mutex(FrameRateMonitor())
    private var timeJumpedObserver: AnyObject?
    private var currentTimeObserver: AnyObject?
    private var performTaskObserver: AnyObject?
    private var timeChangedObserver: AnyObject?
    private var startupGateObserver: AnyObject?
    private var videoFrameMetadataGatheringObserver: AnyObject?
    private var lastForwardedEffectiveRate: Double = 0
    private var registeredWithSharedTimer = false
    private var effectiveRateObserver: (any NSObjectProtocol)?
    private var videoRendererRateObserver: (any NSObjectProtocol)?
    // The audio renderers' settings, which each audio renderer gets when it's made.
    private var volume: Float = 1
    private var muted = false
    private var preservesPitch = true
    // A MediaPlayerPitchCorrectionAlgorithm.
    private var pitchCorrectionAlgorithm: UInt8?
    #if HAVE_AUDIO_OUTPUT_DEVICE_UNIQUE_ID
    // Nil while the device ID is null.
    private var audioOutputDevice: (id: Swift.String, isDefault: Bool)?
    #endif

    // The synchronizer is the C++ renderer's; it is borrowed. The renderer's constructor calls this, so it must not call the host.
    @_expose(Cxx)
    init(_ host: WebCore.AudioVideoRendererHost, _ synchronizer: borrowing NSObject?, _ configuration: WebCore.AudioVideoRendererConfiguration) {
        self.host = host
        events = HostEventSink(host)
        tokenValue = audioVideoRendererTokens.withLock { tokens in
            tokens.lastToken += 1
            return tokens.lastToken
        }
        guard let synchronizer = AVFoundationClass.cast(copy synchronizer, to: AVFoundationClass.AVSampleBufferRenderSynchronizer) else {
            preconditionFailure("AudioVideoRendererCore needs an AVSampleBufferRenderSynchronizer")
        }
        self.synchronizer = synchronizer
        self.configuration = configuration
        listener = WebAVSampleBufferListener(client: self)

        // addPeriodicTimeObserverForInterval: throws an exception if you pass a non-numeric CMTime, so just use
        // an arbitrarily large time value of once an hour:
        timeJumpedObserver = synchronizer.addPeriodicTimeObserver(forInterval: CMTime(value: 3600, timescale: 1, flags: .valid, epoch: 0), queue: .main) { [weak self] time in
            guard let self else {
                return
            }
            let clampedTime = isNumeric(time) ? self.clampTimeToLastSeekTime(RendererTime(time: time)) : RendererTime.zero
            self.log(.Always, "AudioVideoRendererAVFObjC::timeJumped synchronizer fired: time clamped = \(clampedTime.logDescription), seeking = \(self.isSynchronizerSeeking)")
            self.isSynchronizerSeeking = false
            self.maybeCompleteSeek()
        } as AnyObject
        let token = tokenValue
        let entry = WeakAudioVideoRendererCore(core: self)
        audioVideoRendererTokens.withLock { tokens in
            tokens.cores[token] = entry
        }
    }

    deinit {
        let token = tokenValue
        // The entry goes after the lock is released, so that nothing is released while it is held.
        _ = audioVideoRendererTokens.withLock { tokens in
            tokens.cores.removeValue(forKey: token)
        }
    }

    // MARK: Token and client

    @_expose(Cxx)
    func token() -> UInt64 {
        tokenValue
    }

    @_expose(!Cxx)
    static func renderer(forToken token: UInt64) -> AudioVideoRendererCore? {
        // The weak reference is loaded after the lock is released, so that the core can't go away while it is held.
        let entry = audioVideoRendererTokens.withLock { $0.cores[token] }
        return entry?.core
    }

    // From then on, the client hears what the C++ renderer's callbacks and promises did, apart from what
    // AudioVideoRendererClient says the C++ renderer still hears, and the video target's and the output protection's
    // changes, which only the C++ renderer acts on.
    @_expose(!Cxx)
    func setClient(_ client: any AudioVideoRendererClient) {
        assertOnMain()
        events = ClientEventSink(client, host: HostEventSink(host))
    }

    // The C++ renderer's videoPlaybackQualityMetrics(), if it has any.
    @_expose(!Cxx)
    func playbackQuality() -> AudioVideoRendererPlaybackQuality? {
        guard let videoRenderer else {
            return nil
        }
        let metrics = videoRenderer.metrics()
        if metrics.managesDecodedFrames && !metrics.decompressionSessionBlocked {
            return AudioVideoRendererPlaybackQuality(
                totalVideoFrames: metrics.totalVideoFrames,
                droppedVideoFrames: metrics.droppedVideoFrames,
                corruptedVideoFrames: metrics.corruptedVideoFrames,
                totalFrameDelay: metrics.totalFrameDelay,
                displayCompositedVideoFrames: metrics.presentedVideoFrames
            )
        }
        #if WTF_PLATFORM_WATCHOS
        return nil
        #else
        let rendererMetrics = VideoPerformanceMetricsReader(of: videoRenderer.mainRendererObject)
        return AudioVideoRendererPlaybackQuality(
            totalVideoFrames: UInt32(truncatingIfNeeded: rendererMetrics.totalVideoFrames),
            droppedVideoFrames: UInt32(truncatingIfNeeded: rendererMetrics.droppedVideoFrames &+ UInt64(metrics.droppedVideoFramesOffset)),
            corruptedVideoFrames: UInt32(truncatingIfNeeded: rendererMetrics.corruptedVideoFrames &+ UInt64(metrics.corruptedVideoFrames)),
            totalFrameDelay: rendererMetrics.totalFrameDelay,
            displayCompositedVideoFrames: videoRenderer.totalDisplayedFrames()
        )
        #endif
    }

    // An error the C++ renderer ran into, which the client hears as the core's own.
    @_expose(Cxx)
    func reportError(_ error: UInt8) {
        events.notifyError(error)
    }

    // MARK: Logging

    private func log(_ level: WebCore.AudioVideoRendererLogLevel, _ message: @autoclosure () -> Swift.String) {
        guard host.willLog(level) else {
            return
        }
        let bytes = utf8(message())
        host.log(level, bytes.span)
    }

    private func assertOnMain() {
#if DEBUG
        dispatchPrecondition(condition: .onQueue(.main))
#endif
    }

    private func notifyError(_ error: PlatformMediaError) {
        events.notifyError(error.rawValue)
    }

    // MARK: Lifetime

    // As the C++ renderer's destructor did; the C++ renderer then lets the core go.
    @_expose(Cxx)
    func destroy() {
        assertOnMain()
        isDestroyed = true
        if registeredWithSharedTimer {
            registeredWithSharedTimer = false
            PeriodicSharedTimer.shared.remove(self)
        }
        stopObservingEffectiveRate()
        cancelStartupGateObserver()
        cancelSeekingPromiseIfNeeded()
        cancelTimeReachedAction()
        cancelTimeObserver()
        cancelPerformTaskAtTimeObserverIfNeeded()
        if let observer = timeJumpedObserver {
            synchronizer.removeTimeObserver(observer)
            timeJumpedObserver = nil
        }
        if let observer = videoFrameMetadataGatheringObserver {
            synchronizer.removeTimeObserver(observer)
            videoFrameMetadataGatheringObserver = nil
        }
        destroyVideoTrack()
        stopObservingVideoRendererRate()
        destroyAudioRenderers()
        expiringVideoRenderers.removeAll()
        expiredVideoRendererPendingRemoval = nil
        listener?.invalidate()
        listener = nil
    }

    @_expose(Cxx)
    func shutdown() {
        assertOnMain()
        if isShutdown {
            return
        }
        isShutdown = true
        log(.Always, "AudioVideoRendererAVFObjC::shutdown")

        cancelSeekingPromiseIfNeeded()
        cancelTimeReachedAction()

        for (trackId, track) in audioTracks {
            guard let renderer = track.renderer else {
                continue
            }
            removeFromSynchronizerIfNeeded(.AudioRenderer, trackId)
            listener?.stopObservingAudioRenderer(renderer.object)
            renderer.queued.stopRequestingMediaData()
        }
        audioTracks.removeAll()

        destroyVideoTrack()
    }

    @_expose(!Cxx)
    func setPreferences(_ rawValue: UInt8) {
        preferences = rawValue
        videoRenderer?.setPreferences(rawValue)
    }

    @_expose(!Cxx)
    func setHasProtectedVideoContent(_ protectedContent: Bool) {
        log(.Always, "AudioVideoRendererAVFObjC::setHasProtectedVideoContent protectedContent: \(protectedContent)")
        if hasProtectedVideoContent != protectedContent {
            hasProtectedVideoContent = protectedContent
            updateDisplayLayerIfNeeded(nil)
        }
    }

    // MARK: Tracks

    @_expose(Cxx)
    func addTrack(_ trackId: UInt64, _ type: UInt8) -> Bool {
        let trackType = TrackType(rawValue: type) ?? .unknown
        trackTypes[trackId] = trackType
        log(.Always, "AudioVideoRendererAVFObjC::addTrack \(trackDescription(trackId))")

        switch trackType {
        case .video:
            cancelVideoDataRequest()
            resetVideoRequest()
            videoRenderer?.flush()
            enabledVideoTrackId = trackId
            updateDisplayLayerIfNeeded(nil)
        case .audio:
            addAudioRenderer(trackId)
        default:
            return false
        }
        return true
    }

    @_expose(Cxx)
    func removeTrack(_ trackId: UInt64) {
        log(.Always, "AudioVideoRendererAVFObjC::removeTrack \(trackDescription(trackId))")
        guard let type = trackTypes[trackId] else {
            return
        }
        switch type {
        case .video:
            if isEnabledVideoTrack(trackId) {
                destroyVideoTrack()
            }
        case .audio:
            removeAudioRenderer(trackId)
        default:
            break
        }
        trackTypes.removeValue(forKey: trackId)
    }

    @_expose(Cxx)
    func trackType(_ trackId: UInt64) -> UInt8 {
        trackTypes[trackId]?.rawValue ?? 0xFF
    }

    @_expose(Cxx)
    func isEnabledVideoTrack(_ trackId: UInt64) -> Bool {
        enabledVideoTrackId == trackId
    }

    private var hasSelectedVideo: Bool { enabledVideoTrackId != nil }

    // After the C++ renderer checked the sample's type and keys.
    @_expose(Cxx)
    func enqueueSample(_ trackId: UInt64, _ sampleBuffer: CMSampleBuffer, _ info: WebCore.AudioVideoRendererSampleInfo) {
        guard let type = trackTypes[trackId] else {
            return
        }
        switch type {
        case .video:
            if hasSizeChangedCallback && info.hasPresentationSize {
                let size = (width: info.presentationWidth, height: info.presentationHeight)
                if cachedSize.map({ $0.width != size.width || $0.height != size.height }) ?? true {
                    log(.Debug, "AudioVideoRendererAVFObjC::enqueueSample size changed to: \(size.width)x\(size.height)")
                    let hadSize = cachedSize != nil
                    cachedSize = size
                    if !hadSize {
                        events.sizeChanged(info.presentationTime, size.width, size.height)
                    } else {
                        sizeWillChangeAtTime(RendererTime(time: info.presentationTime), size)
                    }
                }
            }

            if keyframeNeeded && !info.isSync {
                log(.Always, "AudioVideoRendererAVFObjC::enqueueSample Keyframe needed: but frame not keyframe")
                assertionFailure()
                return
            }
            keyframeNeeded = false
            if let videoRenderer, isEnabledVideoTrack(trackId) {
                videoRenderer.enqueueSample(sampleBuffer, info)
                if !hasEverSubmittedVideoSample {
                    hasEverSubmittedVideoSample = true
                    isRenderingCompressedVideo = !isUsingDecompressionSession && !isReceivingDecodedSamples
                }
            }
        case .audio:
            if let renderer = audioTracks[trackId]?.renderer {
                renderer.queued.enqueue(sampleBuffer)
                if !allRenderersHaveAvailableSamples && !info.isNonDisplaying {
                    setHasAvailableAudioSample(trackId, true)
                }
            }
        default:
            break
        }
    }

    @_expose(!Cxx)
    func isReadyForMoreSamples(_ trackId: UInt64) -> Bool {
        guard let type = trackTypes[trackId] else {
            return false
        }
        switch type {
        case .video:
            return readyToRequestVideoData && isEnabledVideoTrack(trackId) && (videoRenderer?.isReadyForMoreMediaData() ?? false)
        case .audio:
            guard let track = audioTracks[trackId], let renderer = track.renderer else {
                return false
            }
            return track.readyToRequestAudioData && renderer.queued.isReadyForMoreMediaData
        default:
            return false
        }
    }

    // 0: ready now; 1: its client hears mediaDataRequestSettled() later; 2: no such renderer.
    @_expose(Cxx)
    func requestMediaDataWhenReady(_ trackId: UInt64) -> UInt8 {
        guard let type = trackTypes[trackId] else {
            return 2
        }
        log(.Debug, "AudioVideoRendererAVFObjC::requestMediaDataWhenReady trackId: \(trackDescription(trackId)) isEnabledVideoTrackId: \(isEnabledVideoTrack(trackId))")

        switch type {
        case .video:
            guard videoRenderer != nil else {
                return 2
            }
            cancelVideoDataRequest()
            resetVideoRequest()
            if isReadyForMoreSamples(trackId) {
                return 0
            }
            videoRequestTrackId = trackId
            if readyToRequestVideoData {
                requestVideoDataWhenReady()
            }
            return 1
        case .audio:
            guard audioTracks[trackId]?.renderer != nil else {
                return 2
            }
            if audioTracks[trackId]?.requestPending == true {
                audioTracks[trackId]?.requestPending = false
                events.mediaDataRequestSettled(false, trackId, false)
            }
            if isReadyForMoreSamples(trackId) {
                return 0
            }
            audioTracks[trackId]?.requestPending = true
            if audioTracks[trackId]?.readyToRequestAudioData == true {
                requestAudioDataWhenReady(trackId)
            }
            return 1
        default:
            return 2
        }
    }

    private func requestVideoDataWhenReady() {
        guard let videoRenderer else {
            return
        }
        videoDataRequestInFlight = true
        videoRenderer.requestMediaDataWhenReady()
    }

    private func resetVideoRequest() {
        guard let trackId = videoRequestTrackId else {
            return
        }
        videoRequestTrackId = nil
        events.mediaDataRequestSettled(true, trackId, false)
    }

    private func cancelVideoDataRequest() {
        videoDataRequestInFlight = false
        videoRenderer?.stopRequestingMediaData()
    }

    private func clearReadyToRequestVideoData() {
        readyToRequestVideoData = false
        cancelVideoDataRequest()
    }

    private func requestAudioDataWhenReady(_ trackId: UInt64) {
        guard let renderer = audioTracks[trackId]?.renderer else {
            return
        }
        let weakRenderer = WeakQueuedSampleBufferRenderer(renderer)
        renderer.queued.requestMediaDataWhenReady(on: .main) { [weak self] in
            weakRenderer.stopRequestingMediaData()
            guard let self, let track = self.audioTracks[trackId], track.renderer != nil else {
                return
            }
            if !track.readyToRequestAudioData {
                self.log(.Debug, "AudioVideoRendererAVFObjC::requestAudioDataWhenReady Not ready to request audio data, deferring")
                return
            }
            if track.requestPending {
                self.audioTracks[trackId]?.requestPending = false
                self.events.mediaDataRequestSettled(false, trackId, true)
            }
        }
    }

    private func setReadyToRequestVideoData() {
        readyToRequestVideoData = true
        guard let requestTrackId = videoRequestTrackId, !videoDataRequestInFlight, let trackId = enabledVideoTrackId else {
            return
        }
        if isReadyForMoreSamples(trackId) {
            videoRequestTrackId = nil
            _ = requestTrackId
            events.mediaDataRequestSettled(true, trackId, true)
        } else {
            requestVideoDataWhenReady()
        }
    }

    private func setReadyToRequestAudioData(_ trackId: UInt64) {
        guard audioTracks[trackId] != nil else {
            preconditionFailure("No audio track \(trackId)")
        }
        audioTracks[trackId]?.readyToRequestAudioData = true
        guard audioTracks[trackId]?.requestPending == true else {
            return
        }
        if isReadyForMoreSamples(trackId) {
            audioTracks[trackId]?.requestPending = false
            events.mediaDataRequestSettled(false, trackId, true)
        } else {
            requestAudioDataWhenReady(trackId)
        }
    }

    @_expose(!Cxx)
    func flush() {
        log(.Always, "AudioVideoRendererAVFObjC::flush")

        cancelSeekingPromiseIfNeeded()
        seekState = .completed
        isSynchronizerSeeking = false

        flushVideo()
        flushAudio()
    }

    @_expose(!Cxx)
    func flushTrack(_ trackId: UInt64) {
        log(.Always, "AudioVideoRendererAVFObjC::flushTrack \(trackDescription(trackId))")
        guard let type = trackTypes[trackId] else {
            return
        }
        switch type {
        case .video:
            if isEnabledVideoTrack(trackId) {
                flushVideo()
            }
        case .audio:
            flushAudioTrack(trackId)
        default:
            break
        }
    }

    @_expose(!Cxx)
    func applicationWillResignActive() {
        guard let videoRenderer, videoRenderer.isUsingDecompressionSession() else {
            return
        }
        if !paused() {
            log(.Always, "AudioVideoRendererAVFObjC::applicationWillResignActive Playing; not invalidating VideoMediaSampleRenderer Decompression Session")
            return
        }
        videoRenderer.invalidateDecompressionSession()
        log(.Always, "AudioVideoRendererAVFObjC::applicationWillResignActive Paused; invalidating VideoMediaSampleRenderer Decompression Session")
    }

    // MARK: Synchronizer

    @_expose(!Cxx)
    func play(_ hasHostTime: Bool, _ hostTime: UInt64) {
        log(.Always, "AudioVideoRendererAVFObjC::play m_rate: \(rate) seeking: \(seeking())")
        isPlaying = true
        if !seeking() {
            setSynchronizerRate(Float(rate), hasHostTime ? hostTime : nil)
        }
    }

    @_expose(!Cxx)
    func pause(_ hasHostTime: Bool, _ hostTime: UInt64) {
        log(.Always, "AudioVideoRendererAVFObjC::pause m_rate: \(rate)")
        isPlaying = false
        // Capture current time to prevent time going backwards after resume.
        // The AVSampleBufferRenderSynchronizer can briefly report earlier times
        // during playback resumption due to timing jitter.
        let pauseTime = RendererTime(time: CMTimebaseGetTime(synchronizer.timebase))
        if pauseTime.isFinite && pauseTime > lastSeekTime {
            setTimeFloor(pauseTime)
        }
        setSynchronizerRate(0, hasHostTime ? hostTime : nil)
    }

    @_expose(!Cxx)
    func paused() -> Bool {
        !isPlaying
    }

    @_expose(!Cxx)
    func timeIsProgressing() -> Bool {
        isPlaying && lastSetSyncRate != 0
    }

    @_expose(!Cxx)
    func currentTime() -> CMTime {
        assertOnMain()
        if seeking() {
            return lastSeekTime.time
        }
        let synchronizerTime = clampTimeToLastSeekTime(RendererTime(time: CMTimebaseGetTime(synchronizer.timebase)))
        if synchronizerTime < .zero {
            return RendererTime.zero.time
        }

        // Clamp to the stall cap. The synchronizer can overshoot the registered boundary during the
        // observer's dispatch latency; without the clamp the overshoot leaks into snapshots and the
        // observer's eventual setRate:0 time:cap visibly walks ct backward.
        return publishState.withLock { state in
            if let stallCap = state.stallCap, synchronizerTime > stallCap {
                return stallCap.time
            }
            return synchronizerTime.time
        }
    }

    // Whether the rate changed.
    @_expose(!Cxx)
    func setRate(_ newRate: Double) -> Bool {
        log(.Always, "AudioVideoRendererAVFObjC::setRate m_rate: \(newRate)")
        if rate == newRate {
            return false
        }
        rate = newRate
        applyAudioTimePitchAlgorithm()
        if shouldBePlaying() {
            synchronizer.rate = Float(rate)
            lastSetSyncRate = Float(rate)
        }
        return true
    }

    @_expose(!Cxx)
    func effectiveRate() -> Double {
        if startupGateObserver != nil {
            return 0
        }
        // currentTime() floors the reported time to m_lastSeekTime while the timebase is in pre-roll
        // (negative at startup, below the seek target right after a seek). While floored the published
        // time isn't advancing, so report 0 to keep the snapshot self-consistent — otherwise the reader
        // would extrapolate ahead of a frozen currentTime and the next honest snapshot would land below
        // its high-water-mark.
        let rawTime = RendererTime(time: CMTimebaseGetTime(synchronizer.timebase))
        if clampTimeToLastSeekTime(rawTime) != rawTime || rawTime < .zero {
            return 0
        }
        return CMTimebaseGetEffectiveRate(synchronizer.timebase)
    }

    private func updateSharedTimebase() {
        assertOnMain()
        if !configuration.hasSharedTimebase {
            return
        }
        publishSnapshot(RendererTime(time: currentTime()), effectiveRate())
    }

    // Any thread.
    private func publishSnapshot(_ time: RendererTime, _ playbackRate: Double) {
        if !configuration.hasSharedTimebase {
            return
        }
        publishState.withLock { state in
            var currentTime = time
            var rate = playbackRate
            // Floor: never publish below the high-water-mark. Catches AVF retroactive anchor changes
            // that lower CMTimebaseGetTime after rate changes, and is reset downward at seek sites.
            if state.publishedTimeFloor.isFinite && currentTime < state.publishedTimeFloor {
                currentTime = state.publishedTimeFloor
            }
            // Ceiling: stall cap from the boundary observer, masking the synchronizer's overshoot
            // during dispatch latency until the observer parks the timebase.
            if let stallCap = state.stallCap, currentTime > stallCap {
                currentTime = stallCap
                rate = 0
            }
            state.publishedTimeFloor = currentTime
            host.storeSharedTimebaseSnapshot(currentTime.time, rate)
        }
    }

    // On the shared timer's queue.
    fileprivate func publishFromSharedTimer() {
        assert(configuration.hasSharedTimebase)
        let timebase = synchronizer.timebase
        let rawTime = RendererTime.maximum(.zero, RendererTime(time: CMTimebaseGetTime(timebase)))
        publishSnapshot(rawTime, CMTimebaseGetEffectiveRate(timebase))
    }

    @_expose(!Cxx)
    func stall() {
        log(.Always, "AudioVideoRendererAVFObjC::stall playing: \(isPlaying) rate: \(rate)")
        setSynchronizerRate(0, nil)
    }

    // Whether the boundary is already behind, and the renderer stalled; otherwise its client hears timeReached().
    @_expose(Cxx)
    func notifyTimeReachedAndStall(_ boundary: CMTime, _ roundedBoundary: CMTime) -> Bool {
        let timeBoundary = RendererTime(time: boundary)
        let now = RendererTime(time: currentTime())
        if timeBoundary <= now {
            log(.Always, "AudioVideoRendererAVFObjC::notifyTimeReachedAndStall boundary \(timeBoundary.logDescription) is behind currentTime \(now.logDescription); stalling and resolving immediately")
            stall()
            return true
        }

        // Register the observer at a 1ms-aligned tick at-or-before the boundary so it fires reliably;
        // sample-unit values land between ticks and the observer never fires. The synchronizer is
        // still parked at, and the producer resolves with, the original boundary.
        publishState.withLock { $0.stallCap = timeBoundary }
        log(.Debug, "AudioVideoRendererAVFObjC::notifyTimeReachedAndStall \(timeBoundary.logDescription)")

        currentTimeObserver = synchronizer.addBoundaryTimeObserver(forTimes: [NSValue(time: roundedBoundary)], queue: .main) { [weak self] in
            guard let self else {
                return
            }
            self.log(.Always, "AudioVideoRendererAVFObjC::notifyTimeReachedAndStall boundary time observer called, now: \(RendererTime(time: self.currentTime()).logDescription)")

            // Experimentation shows that between the time the boundary time observer is called, the time have progressed by a few milliseconds. Re-adjust time. This seek doesn't require re-enqueuing/flushing.
            self.synchronizer.setRate(0, time: boundary)
            self.lastSetSyncRate = 0

            self.updateSharedTimebase()
            self.events.timeReached(boundary)
        } as AnyObject
        return false
    }

    @_expose(Cxx)
    func cancelTimeReachedAction() {
        publishState.withLock { $0.stallCap = nil }
        if let observer = currentTimeObserver {
            currentTimeObserver = nil
            synchronizer.removeTimeObserver(observer)
        }
    }

    // Then its client hears performTask().
    @_expose(Cxx)
    func performTaskAtTime(_ time: CMTime) {
        cancelPerformTaskAtTimeObserverIfNeeded()
        log(.Debug, "AudioVideoRendererAVFObjC::performTaskAtTime \(RendererTime(time: time).logDescription)")
        performTaskObserver = synchronizer.addBoundaryTimeObserver(forTimes: [NSValue(time: time)], queue: .main) { [weak self] in
            guard let self else {
                return
            }
            let now = self.currentTime()
            self.log(.Always, "AudioVideoRendererAVFObjC::performTaskAtTime boundary time observer called, now: \(RendererTime(time: now).logDescription)")
            self.updateSharedTimebase()
            self.events.performTask(now)
            self.cancelPerformTaskAtTimeObserverIfNeeded()
        } as AnyObject
    }

    private func cancelPerformTaskAtTimeObserverIfNeeded() {
        if let observer = performTaskObserver {
            performTaskObserver = nil
            synchronizer.removeTimeObserver(observer)
        }
    }

    @_expose(Cxx)
    func setTimeObserver(_ interval: CMTime, _ hasCallback: Bool) {
        cancelTimeObserver()
        if !hasCallback {
            return
        }
        timeChangedObserver = synchronizer.addPeriodicTimeObserver(forInterval: interval, queue: .main) { [weak self] time in
            guard let self else {
                return
            }
            let clampedTime = isNumeric(time) ? self.clampTimeToLastSeekTime(RendererTime(time: time)) : RendererTime.zero
            self.updateSharedTimebase()
            self.events.timeObserverFired(clampedTime.time)
        } as AnyObject
    }

    @_expose(Cxx)
    func cancelTimeObserver() {
        if let observer = timeChangedObserver {
            timeChangedObserver = nil
            synchronizer.removeTimeObserver(observer)
        }
    }

    // Whether the seek completed at once.
    @_expose(Cxx)
    func prepareToSeek(_ seekTime: CMTime) -> Bool {
        // Whether the synchronizer's time is more than 1ms away from the seek time, as MediaTime's toMicroseconds()
        // truncates.
        let difference = CMTimeConvertScale(CMTimeSubtract(synchronizer.currentTime(), seekTime), timescale: 1_000_000, method: .roundTowardZero)
        let isFarFromSynchronizerTime = difference.flags.contains(.valid) && (difference.flags.contains(.positiveInfinity) || difference.flags.contains(.negativeInfinity) || difference.value.magnitude > 1000)
        log(.Always, "AudioVideoRendererAVFObjC::prepareToSeek state: \(seekState.name)")

        cancelSeekingPromiseIfNeeded()
        seekState = .seeking

        let isSynchronizerSeeking = self.isSynchronizerSeeking || isFarFromSynchronizerTime

        if !isSynchronizerSeeking && allRenderersHaveAvailableSamples {
            // In cases where the destination seek time matches too closely the synchronizer's existing time
            // no time jumped notification will be issued. In this case, just notify the MediaPlayer that
            // the seek completed successfully.
            setTimeFloor(RendererTime(time: seekTime))
            seekState = .completed

            let shouldBePlaying = self.shouldBePlaying()
            log(.Always, "AudioVideoRendererAVFObjC::prepareToSeek Synchroniser doesn't require seeking seeking: \(RendererTime(time: seekTime).logDescription), shouldBePlaying: \(shouldBePlaying)")

            if shouldBePlaying {
                setSynchronizerRate(Float(rate), nil)
            } else {
                updateSharedTimebase()
            }
            return true
        }

        setHasAvailableVideoFrame(false)
        clearReadyToRequestVideoData()
        for trackId in audioTracks.keys {
            audioTracks[trackId]?.hasAudibleSample = false
            audioTracks[trackId]?.readyToRequestAudioData = false
        }
        host.removeBlockedSamples(.All, 0)

        setTimeFloor(RendererTime(time: seekTime))
        self.isSynchronizerSeeking = isSynchronizerSeeking
        synchronizer.setRate(0, time: seekTime)
        lastSetSyncRate = 0
        updateSharedTimebase()
        return false
    }

    // Whether the renderer is seeking; then its client hears seekSettled().
    @_expose(Cxx)
    func finishSeek(_ seekTime: CMTime) -> Bool {
        log(.Always, "AudioVideoRendererAVFObjC::finishSeek \(RendererTime(time: seekTime).logDescription) state: \(seekState.name) m_isSynchronizerSeeking: \(isSynchronizerSeeking) hasAvailableVideoFrame: \(videoRenderer != nil && allRenderersHaveAvailableSamples)")
        if seekState != .seeking {
            return false
        }
        seekPending = true
        maybeCompleteSeek()
        return true
    }

    // Observes the synchronizer's timebase, replacing the observer that an earlier call started.
    @_expose(Cxx)
    func observeEffectiveRate() {
        let timebase = synchronizer.timebase
        let name = Notification.Name(CoreMediaSoftLink.kCMTimebaseNotification_EffectiveRateChanged as Swift.String)
        let previous = effectiveRateObserver
        effectiveRateObserver = NotificationCenter.default.addObserver(forName: name, object: timebase, queue: nil) { [weak self] _ in
            self?.effectiveRateChanged(CMTimebaseGetEffectiveRate(timebase))
        }
        if let previous {
            NotificationCenter.default.removeObserver(previous)
        }
    }

    private func stopObservingEffectiveRate() {
        if let observer = effectiveRateObserver {
            NotificationCenter.default.removeObserver(observer)
            effectiveRateObserver = nil
        }
    }

    // On the thread that posts the timebase's notification.
    private func effectiveRateChanged(_ rate: Double) {
        // On rate->0, publish synchronously on the listener thread before the main-thread hop.
        // The main-thread updateSharedTimebase that handleEffectiveRateChanged would do is too
        // late: the reader keeps extrapolating off the prior (rate=1) snapshot in the interim.
        // Rate->non-zero is left to the main-thread path, which applies clampTimeToLastSeekTime
        // and the startup gate.
        if rate == 0 && configuration.hasSharedTimebase {
            let time = RendererTime.maximum(.zero, RendererTime(time: CMTimebaseGetTime(synchronizer.timebase)))
            publishSnapshot(time, 0)
        }
        DispatchQueue.main.async { [weak self] in
            self?.handleEffectiveRateChanged(rate)
        }
    }

    private func handleEffectiveRateChanged(_ rate: Double) {
        assertOnMain()

        // -> 0, or non-zero -> non-zero (already moving): forward immediately.
        // The 0 -> non-zero edge is the only one that lies, so it's gated below.
        if rate == 0 || lastForwardedEffectiveRate != 0 {
            cancelStartupGateObserver()
            lastForwardedEffectiveRate = rate
            updateSharedTimebase()
            events.effectiveRateChanged(rate)
            return
        }

        // 0 -> non-zero with a gate already pending: leave it.
        if startupGateObserver != nil {
            return
        }

        // 0 -> non-zero. Hold the rate change until the timebase is actually live — i.e. until the
        // synchronizer time is valid (>= 0 and not below the last seek target), matching effectiveRate()'s
        // guard. Releasing merely because the timebase value changed forwards while the time is still in
        // pre-roll, publishing a rate-0 (frozen) snapshot that nothing subsequently advances past.
        startupGateObserver = synchronizer.addPeriodicTimeObserver(forInterval: CMTime(value: 1, timescale: 100, flags: .valid, epoch: 0), queue: .main) { [weak self] _ in
            guard let self, self.startupGateObserver != nil else {
                return
            }
            let now = RendererTime(time: CMTimebaseGetTime(self.synchronizer.timebase))
            if now >= .zero && self.clampTimeToLastSeekTime(now) == now {
                self.releaseStartupGateAndForwardRate()
            }
        } as AnyObject
    }

    private func releaseStartupGateAndForwardRate() {
        assertOnMain()
        cancelStartupGateObserver()
        let liveRate = CMTimebaseGetEffectiveRate(synchronizer.timebase)
        lastForwardedEffectiveRate = liveRate
        // The gate just lifted: effectiveRate() now returns the live rate; publish before notifying.
        updateSharedTimebase()
        events.effectiveRateChanged(liveRate)
    }

    private func cancelStartupGateObserver() {
        if let observer = startupGateObserver {
            startupGateObserver = nil
            synchronizer.removeTimeObserver(observer)
        }
    }

    @_expose(!Cxx)
    func seeking() -> Bool {
        seekState != .completed
    }

    private func clampTimeToLastSeekTime(_ time: RendererTime) -> RendererTime {
        assertOnMain()
        if lastSeekTime.isFinite && time < lastSeekTime {
            return lastSeekTime
        }
        return time
    }

    private func setTimeFloor(_ time: RendererTime) {
        assertOnMain()
        lastSeekTime = time
        publishState.withLock { $0.publishedTimeFloor = time }
    }

    private func maybeCompleteSeek() {
        log(.Always, "AudioVideoRendererAVFObjC::maybeCompleteSeek state: \(seekState.name)")

        if seekState == .completed || !seekPending {
            return
        }

        if videoRenderer != nil && !allRenderersHaveAvailableSamples {
            log(.Always, "AudioVideoRendererAVFObjC::maybeCompleteSeek Waiting for all frames")
            seekState = .waitingForAvailableFrame
            return
        }
        if isSynchronizerSeeking {
            log(.Always, "AudioVideoRendererAVFObjC::maybeCompleteSeek Waiting on synchronizer to complete seeking")
            return
        }
        seekState = .completed
        if shouldBePlaying() {
            setSynchronizerRate(Float(rate), nil)
        } else {
            log(.Always, "AudioVideoRendererAVFObjC::maybeCompleteSeek Not resuming playback, shouldBePlaying:false")
            updateSharedTimebase()
        }

        if seekPending {
            seekPending = false
            events.seekSettled(true)
        }
        log(.Always, "AudioVideoRendererAVFObjC::maybeCompleteSeek seek completed")
    }

    private func cancelSeekingPromiseIfNeeded() {
        if seekPending {
            seekPending = false
            events.seekSettled(false)
        }
    }

    private func shouldBePlaying() -> Bool {
        isPlaying && !seeking() && allRenderersHaveAvailableSamples
    }

    private func setSynchronizerRate(_ newRate: Float, _ hostTime: UInt64?) {
        if let hostTime {
            let cmHostTime = CMClockMakeHostTimeFromSystemUnits(hostTime)
            log(.Always, "AudioVideoRendererAVFObjC::setSynchronizerRate setting rate to: \(rate) at host time: \(CMTimeGetSeconds(cmHostTime))")
            synchronizer.setRate(newRate, time: RendererTime.invalid.time, atHostTime: cmHostTime)
        } else {
            synchronizer.rate = newRate
        }
        lastSetSyncRate = newRate

        // If we are pausing the synchronizer, update the last image to ensure we have something
        // to display if and when the decoders are purged while in the background. And vice-versa,
        // purge our retained images and pixel buffers when playing the synchronizer, to release that
        // retained memory.
        if newRate == 0 {
            updateLastPixelBuffer()
        } else {
            lastPixelBuffer = nil
        }

        // Rate (and possibly time) just changed; publish so the reader extrapolates from a fresh anchor.
        updateSharedTimebase()

        if !configuration.hasSharedTimebase {
            return
        }
        if newRate != 0 && !registeredWithSharedTimer {
            registeredWithSharedTimer = true
            PeriodicSharedTimer.shared.add(self)
        } else if newRate == 0 && registeredWithSharedTimer {
            registeredWithSharedTimer = false
            PeriodicSharedTimer.shared.remove(self)
        }
    }

    // MARK: Availability

    private func setHasAvailableAudioSample(_ trackId: UInt64, _ flag: Bool) {
        if flag && allRenderersHaveAvailableSamples {
            return
        }
        guard let track = audioTracks[trackId], track.hasAudibleSample != flag else {
            return
        }
        log(.Always, "AudioVideoRendererAVFObjC::setHasAvailableAudioSample \(flag)")
        audioTracks[trackId]?.hasAudibleSample = flag
        updateAllRenderersHaveAvailableSamples()
    }

    private func updateAllRenderersHaveAvailableSamples() {
        var allHaveAvailableSamples = !(enabledVideoTrackId != nil && !hasAvailableVideoFrame)
        if allHaveAvailableSamples {
            for track in audioTracks.values where !track.hasAudibleSample {
                allHaveAvailableSamples = false
                break
            }
        }

        if allRenderersHaveAvailableSamples == allHaveAvailableSamples {
            return
        }

        log(.Debug, "AudioVideoRendererAVFObjC::updateAllRenderersHaveAvailableSamples \(allHaveAvailableSamples)")
        allRenderersHaveAvailableSamples = allHaveAvailableSamples

        if allHaveAvailableSamples {
            maybeCompleteSeek()
        }
        if shouldBePlaying() && lastSetSyncRate != Float(rate) {
            synchronizer.rate = Float(rate)
            lastSetSyncRate = Float(rate)
        } else if !shouldBePlaying() && lastSetSyncRate != 0 {
            stall()
        }
    }

    private func setHasAvailableVideoFrame(_ flag: Bool) {
        if hasAvailableVideoFrame == flag {
            return
        }
        hasAvailableVideoFrame = flag
        if flag {
            events.firstFrameAvailable()
            setNeedsPlaceholderImage(false)
        }
        updateAllRenderersHaveAvailableSamples()
    }

    // MARK: Audio renderers

    @_expose(!Cxx)
    func setVolume(_ newVolume: Float) {
        volume = newVolume
        for track in audioTracks.values {
            track.renderer?.renderer.volume = newVolume
        }
    }

    @_expose(!Cxx)
    func setMuted(_ newMuted: Bool) {
        muted = newMuted
        for track in audioTracks.values {
            track.renderer?.renderer.isMuted = newMuted
        }
    }

    // algorithm is a MediaPlayerPitchCorrectionAlgorithm, if hasAlgorithm.
    @_expose(!Cxx)
    func setPreservesPitchAndCorrectionAlgorithm(_ newPreservesPitch: Bool, _ hasAlgorithm: Bool, _ algorithm: UInt8) {
        preservesPitch = newPreservesPitch
        pitchCorrectionAlgorithm = hasAlgorithm ? algorithm : nil
        applyAudioTimePitchAlgorithm()
    }

    // MediaSessionManagerCocoa::audioTimePitchAlgorithmForMediaPlayerPitchCorrectionAlgorithm().
    private var audioTimePitchAlgorithm: AVAudioTimePitchAlgorithm {
        if !preservesPitch || rate == 0 || rate == 1 {
            return AVFoundationSoftLink.AVAudioTimePitchAlgorithmVarispeed
        }
        // BestForSpeech; BestAllAround, the default, and BestForMusic are spectral.
        if pitchCorrectionAlgorithm == 2 {
            return AVFoundationSoftLink.AVAudioTimePitchAlgorithmTimeDomain
        }
        return AVFoundationSoftLink.AVAudioTimePitchAlgorithmSpectral
    }

    private func applyAudioTimePitchAlgorithm() {
        let algorithm = audioTimePitchAlgorithm
        for track in audioTracks.values {
            track.renderer?.renderer.audioTimePitchAlgorithm = algorithm
        }
    }

    #if HAVE_AUDIO_OUTPUT_DEVICE_UNIQUE_ID
    // deviceID is nil for a null device ID, which leaves the audio renderers' devices as they are.
    @_expose(Cxx)
    func setOutputDeviceID(_ deviceID: NSString?, _ isDefault: Bool) {
        guard let deviceID else {
            audioOutputDevice = nil
            return
        }
        audioOutputDevice = (deviceID as Swift.String, isDefault)
        for track in audioTracks.values {
            if let renderer = track.renderer?.renderer {
                setOutputDevice(renderer)
            }
        }
    }

    private func setOutputDevice(_ renderer: AVSampleBufferAudioRenderer) {
        guard let audioOutputDevice else {
            return
        }
        guard audioOutputDevice.isDefault else {
            renderer.audioOutputDeviceUniqueID = audioOutputDevice.id
            return
        }
        // FIXME(rdar://155986053): Remove the @try/@catch when this exception is resolved.
        if let exception = WebCoreCatchingObjCException({ renderer.audioOutputDeviceUniqueID = nil }) {
            log(
                .Error,
                "AudioVideoRendererAVFObjC::setOutputDeviceIdOnRenderer -[AVSampleBufferAudioRenderer setAudioOutputDeviceUniqueID:] threw an exception: \(exception.name.rawValue), reason : \(exception.reason ?? "")"
            )
        }
    }
    #endif

    #if HAVE_SPATIAL_TRACKING_LABEL
    // For the C++ renderer's spatial tracking label.
    @_expose(Cxx)
    func audioRenderers() -> NSArray {
        audioTracks.values.compactMap { $0.renderer?.renderer } as NSArray
    }
    #endif

    private func addAudioRenderer(_ trackId: UInt64) {
        if audioTracks[trackId] != nil {
            return
        }
        audioTracks[trackId] = AudioTrack()
        updateAllRenderersHaveAvailableSamples()

        guard let renderer = AVFoundationClass.AVSampleBufferAudioRenderer?.init() else {
            log(.Error, "AudioVideoRendererAVFObjC::createRenderingObject -[AVSampleBufferAudioRenderer init] returned nil! bailing!")
            assertionFailure()
            notifyError(.audioDecodingError)
            return
        }

        #if HAVE_AUDIO_OUTPUT_DEVICE_UNIQUE_ID
        setOutputDevice(renderer)
        #endif

        let synchronizer = synchronizer
        if let exception = WebCoreCatchingObjCException({ WebCore.addRendererToSynchronizer(synchronizer, renderer) }) {
            log(
                .Error,
                "AudioVideoRendererAVFObjC::createRenderingObject -[AVSampleBufferRenderSynchronizer addRenderer:] threw an exception: \(exception.name.rawValue), reason : \(exception.reason ?? "")"
            )
            assertionFailure()
            notifyError(.audioDecodingError)
            return
        }

        renderer.isMuted = muted
        renderer.volume = volume
        renderer.audioTimePitchAlgorithm = audioTimePitchAlgorithm
        audioTracks[trackId]?.renderer = AudioRendererHandle(renderer: renderer)
        listener?.beginObservingAudioRenderer(renderer)
    }

    private func removeAudioRenderer(_ trackId: UInt64) {
        guard let renderer = audioTracks[trackId]?.renderer else {
            return
        }
        destroyAudioRenderer(trackId, renderer)
        audioTracks.removeValue(forKey: trackId)
        updateAllRenderersHaveAvailableSamples()
    }

    private func destroyAudioRenderer(_ trackId: UInt64, _ renderer: AudioRendererHandle) {
        removeFromSynchronizerIfNeeded(.AudioRenderer, trackId)
        listener?.stopObservingAudioRenderer(renderer.object)
        renderer.queued.flush()
        renderer.queued.stopRequestingMediaData()
    }

    private func destroyAudioRenderers() {
        for (trackId, track) in audioTracks {
            if let renderer = track.renderer {
                destroyAudioRenderer(trackId, renderer)
                audioTracks[trackId]?.renderer = nil
            }
        }
    }

    private func flushAudio() {
        for trackId in audioTracks.keys {
            audioTracks[trackId]?.hasAudibleSample = false
            setReadyToRequestAudioData(trackId)
        }
        updateAllRenderersHaveAvailableSamples()

        for track in audioTracks.values {
            track.renderer?.queued.flush()
        }
        host.removeBlockedSamples(.Audio, 0)
    }

    private func flushAudioTrack(_ trackId: UInt64) {
        log(.Always, "AudioVideoRendererAVFObjC::flushAudioTrack")
        guard let renderer = audioTracks[trackId]?.renderer else {
            return
        }
        setReadyToRequestAudioData(trackId)
        renderer.queued.flush()
        host.removeBlockedSamples(.Track, trackId)
        setHasAvailableAudioSample(trackId, false)
    }

    // MARK: Rendering objects

    // An AudioVideoRendererObject's, for the C++ renderer; trackId picks the audio renderer, or a non-zero one the
    // expired video renderer for the target.
    @_expose(Cxx)
    func renderingObject(_ object: UInt8, _ trackId: UInt64) -> NSObject? {
        switch object {
        case WebCore.AudioVideoRendererObject.DisplayLayer.rawValue:
            return displayLayer?.layer
        case WebCore.AudioVideoRendererObject.VideoRendererForTarget.rawValue:
            return trackId != 0 ? expiredVideoRendererPendingRemoval : videoRendererForTarget
        default:
            return audioTracks[trackId]?.renderer?.renderer
        }
    }

    private func renderingObject(_ object: WebCore.AudioVideoRendererObject, _ trackId: UInt64) -> NSObject? {
        renderingObject(object.rawValue, trackId)
    }

    private var videoGravity: AVLayerVideoGravity {
        shouldMaintainAspectRatio ? AVFoundationSoftLink.AVLayerVideoGravityResizeAspect : AVFoundationSoftLink.AVLayerVideoGravityResize
    }

    @_expose(!Cxx)
    func setShouldMaintainAspectRatio(_ newShouldMaintainAspectRatio: Bool) {
        if shouldMaintainAspectRatio == newShouldMaintainAspectRatio {
            return
        }
        shouldMaintainAspectRatio = newShouldMaintainAspectRatio
        guard let displayLayer else {
            return
        }
        let gravity = videoGravity
        CATransaction.begin()
        CATransaction.setAnimationDuration(0)
        CATransaction.setDisableActions(true)
        displayLayer.layer.setValue(gravity.rawValue, forKey: "videoGravity")
        CATransaction.commit()
    }

    @_expose(!Cxx)
    func setShouldDisableHDR(_ shouldDisable: Bool) {
        shouldDisableHDR = shouldDisable
        guard let displayLayer else {
            return
        }
        guard displayLayer.layer.responds(to: NSSelectorFromString(toneMapToStandardDynamicRangeSetter)) else {
            return
        }
        log(.Always, "AudioVideoRendererAVFObjC::setShouldDisableHDR \(shouldDisable)")
        displayLayer.layer.setValue(NSNumber(value: shouldDisable), forKey: toneMapToStandardDynamicRangeKey)
    }

    private func createDisplayLayer() -> Bool {
        let gravity = videoGravity
        let shouldDisableHDR = shouldDisableHDR
        guard let layer = AVFoundationClass.AVSampleBufferDisplayLayer?.init() else {
            log(.Error, "AudioVideoRendererAVFObjC::createRenderingObject -[AVSampleBufferDisplayLayer init] returned nil! bailing!")
            assertionFailure()
            notifyError(.videoDecodingError)
            return false
        }
        layer.name = "AudioVideoRendererAVFObjC AVSampleBufferDisplayLayer"
        layer.setValue(gravity.rawValue, forKey: "videoGravity")
        layer.setValue(NSNumber(value: false), forKey: "preventsDisplaySleepDuringVideoPlayback")
        setBoolPropertyIfResponds(layer, "preventsAutomaticBackgroundingDuringVideoPlayback", false)
        setBoolPropertyIfResponds(layer, toneMapToStandardDynamicRangeKey, shouldDisableHDR)
        displayLayer = DisplayLayerHandle(layer: layer)
        host.renderingObjectChanged(.DisplayLayer, layer, true)
        return true
    }

    private func createVideoRendererForTarget() -> Bool {
        #if ENABLE_LINEAR_MEDIA_PLAYER
        guard let renderer = AVFoundationClass.AVSampleBufferVideoRenderer?.init() else {
            log(.Error, "AudioVideoRendererAVFObjC::createRenderingObject -[VSampleBufferVideoRenderer init] returned nil! bailing!")
            assertionFailure()
            notifyError(.videoDecodingError)
            return false
        }
        videoRendererForTarget = renderer
        host.renderingObjectChanged(.VideoRendererForTarget, renderer, true)
        renderer.setValue(NSNumber(value: false), forKey: "preventsDisplaySleepDuringVideoPlayback")
        setBoolPropertyIfResponds(renderer, "preventsAutomaticBackgroundingDuringVideoPlayback", false)
        return true
        #else
        return false
        #endif
    }

    private func destroyVideoRendererForTarget() {
        if let renderer = videoRendererForTarget {
            host.renderingObjectChanged(.VideoRendererForTarget, renderer, false)
        }
        videoRendererForTarget = nil
    }

    private func expireVideoRendererForTarget() {
        if let renderer = videoRendererForTarget {
            expiringVideoRenderers.append(renderer)
        }
        expiredVideoRendererPendingRemoval = videoRendererForTarget
        videoRendererForTarget = nil
    }

    @_expose(!Cxx)
    func isInFullscreenOrPictureInPictureChanged(_ isInFullscreenOrPictureInPicture: Bool) {
        log(.Always, "AudioVideoRendererAVFObjC::isInFullscreenOrPictureInPictureChanged \(isInFullscreenOrPictureInPicture)")
        destroyExpiringVideoRenderers()
    }

    private func destroyExpiringVideoRenderers() {
        for renderer in expiringVideoRenderers {
            host.renderingObjectChanged(.VideoRendererForTarget, renderer, false)
        }
        expiringVideoRenderers.removeAll()
    }

    private func addToSynchronizer(_ object: WebCore.AudioVideoRendererObject) -> Bool {
        // Called once the object exists, so there is always a renderer here.
        guard let renderer = queuedSampleBufferRenderer(renderingObject(object, 0))?.object else {
            log(.Error, "AudioVideoRendererAVFObjC::addToSynchronizer no renderer")
            assertionFailure()
            notifyError(.decoderCreationError)
            return false
        }
        let synchronizer = synchronizer
        if let exception = WebCoreCatchingObjCException({ WebCore.addRendererToSynchronizer(synchronizer, renderer) }) {
            log(
                .Error,
                "AudioVideoRendererAVFObjC::addToSynchronizer -[AVSampleBufferRenderSynchronizer addRenderer:] threw an exception: \(exception.name.rawValue), reason : \(exception.reason ?? "")"
            )
            assertionFailure()
            notifyError(.decoderCreationError)
            return false
        }
        return true
    }

    private func removeFromSynchronizerIfNeeded(_ object: WebCore.AudioVideoRendererObject, _ trackId: UInt64) {
        let isDisplayLayer = object == .DisplayLayer
        if isDisplayLayer && displayLayerState == .removedFromSynchronizer {
            return
        }
        // The C++ renderer is gone by destroy(), so the host never removed the renderers from the synchronizer.
        if !isDestroyed, let renderer = queuedSampleBufferRenderer(renderingObject(object, trackId))?.object {
            WebCore.removeRendererFromSynchronizer(synchronizer, renderer, CMTimebaseGetTime(synchronizer.timebase))
        }
        if object == .VideoRendererForTarget && trackId != 0 {
            expiredVideoRendererPendingRemoval = nil
        }
        if isDisplayLayer {
            displayLayerState = .removedFromSynchronizer
        }
    }

    // MARK: Video renderer

    @_expose(!Cxx)
    func renderingCanBeAcceleratedChanged(_ isAccelerated: Bool) {
        log(.Always, "AudioVideoRendererAVFObjC::renderingCanBeAcceleratedChanged \(isAccelerated)")
        renderingCanBeAccelerated = isAccelerated
        updateDisplayLayerIfNeeded(nil)
    }

    // For contentBoxRectChanged() and setVideoLayerSize().
    @_expose(Cxx)
    func videoSizeChanged(_ isEmpty: Bool) {
        if layerOrVideoRendererObject() == nil && !isEmpty {
            updateDisplayLayerIfNeeded(nil)
        }
    }

    @_expose(Cxx)
    func setHasAvailableVideoFrameCallback(_ hasCallback: Bool) {
        hasAvailableVideoFrameCallback = hasCallback
        configureHasAvailableVideoFrameCallbackIfNeeded()
    }

    @_expose(Cxx)
    func setHasSizeChangedCallback(_ hasCallback: Bool) {
        hasSizeChangedCallback = hasCallback
    }

    @_expose(Cxx)
    func setResourceOwner(_ taskIdToken: mach_port_t) {
        resourceOwner = TaskIdentityToken(copying: taskIdToken)
    }

    @_expose(Cxx)
    func expectMinimumUpcomingPresentationTime(_ presentationTime: CMTime) {
        if enabledVideoTrackId == nil {
            return
        }
        videoRenderer?.expectMinimumUpcomingSampleBufferPresentationTime(presentationTime)
    }

    // Then the C++ renderer hears videoTargetSettled().
    @_expose(Cxx)
    func setHasVideoTarget(_ hasTarget: Bool) {
        hasVideoTarget = hasTarget
        updateDisplayLayerIfNeeded { [weak self] succeeded in
            self?.host.videoTargetSettled(succeeded)
        }
    }

    // The frame on display, with the time it has when it is a decoded one: the decoded queue's, or the renderer's.
    @_expose(Cxx)
    func copyDisplayedPixelBuffer() -> CVBuffer? {
        assertOnMain()
        copiedPixelBufferTime = .invalid
        guard let videoRenderer else {
            return nil
        }
        func copyFromRenderer() -> CVBuffer? {
            guard let object = videoRenderer.mainRendererObject, let buffer = WebCore.copyDisplayedPixelBuffer(object) else {
                return nil
            }
            if let resourceOwner {
                IOSurfaceCore.setOwnershipIdentity(ofImagesIn: nil, image: buffer, resourceOwner)
            }
            return buffer
        }

        let metrics = videoRenderer.metrics()
        if !metrics.managesDecodedFrames {
            return copyFromRenderer()
        }
        guard let sample = videoRenderer.copyDecodedSample(), let image = WebCore.imageBufferForSample(sample) else {
            return metrics.usingDecompressionSession ? nil : copyFromRenderer()
        }
        assert(CFGetTypeID(image) == CVPixelBufferGetTypeID())
        guard CFGetTypeID(image) == CVPixelBufferGetTypeID() else {
            return nil
        }
        copiedPixelBufferTime = RendererTime(time: videoRenderer.lastCopiedPresentationTime())
        return image
    }

    @_expose(Cxx)
    func displayedPixelBufferTime() -> CMTime {
        copiedPixelBufferTime.time
    }

    private func updateLastPixelBuffer() {
        guard let buffer = copyDisplayedPixelBuffer() else {
            return
        }
        log(.Debug, "updateLastPixelBuffer displayed pixelbuffer copied for time: \(copiedPixelBufferTime.time.seconds)")
        lastPixelBuffer = buffer
    }

    private func setNeedsPlaceholderImage(_ needsPlaceholder: Bool) {
        if needsPlaceholderImage == needsPlaceholder {
            return
        }
        needsPlaceholderImage = needsPlaceholder
        displayLayer?.layer.setValue(needsPlaceholder ? lastPixelBuffer : nil, forKey: "contents")
    }

    @_expose(Cxx)
    func videoMetrics() -> WebCore.AudioVideoRendererVideoMetrics {
        guard let videoRenderer else {
            return WebCore.AudioVideoRendererVideoMetrics(totalVideoFrames: 0, droppedVideoFrames: 0, corruptedVideoFrames: 0, presentedVideoFrames: 0, droppedVideoFramesOffset: 0, totalFrameDelay: 0, rendererObject: 0, hasVideoRenderer: false, hasRenderer: false, managesDecodedFrames: false, usingDecompressionSession: false, decompressionSessionBlocked: false)
        }
        return videoRenderer.metrics()
    }

    // The plain record of playbackQuality(): hasVideoRenderer means the renderer has metrics (not that it has a video
    // renderer, and it is false on watchOS's KVC branch too), and the other fields are unset and unread.
    @_expose(Cxx)
    func playbackQualityMetrics() -> WebCore.AudioVideoRendererVideoMetrics {
        var metrics = WebCore.AudioVideoRendererVideoMetrics()
        if let quality = playbackQuality() {
            metrics.hasVideoRenderer = true
            metrics.totalVideoFrames = quality.totalVideoFrames
            metrics.droppedVideoFrames = quality.droppedVideoFrames
            metrics.corruptedVideoFrames = quality.corruptedVideoFrames
            metrics.totalFrameDelay = quality.totalFrameDelay
            metrics.presentedVideoFrames = quality.displayCompositedVideoFrames
        }
        return metrics
    }

    @_expose(!Cxx)
    func totalDisplayedFrames() -> UInt32 {
        videoRenderer?.totalDisplayedFrames() ?? 0
    }

    // On the video renderer's queue, when the decompression session settles a decodeSample().
    @_expose(!Cxx)
    func decodeCompleted(_ rendererIdentifier: UInt64, _ flushId: Int32, _ succeeded: Bool, _ status: Int32, _ frames: NSArray?) {
        guard let videoRenderer = videoRendererForQueue.withLock({ $0 }), videoRenderer.identifier == rendererIdentifier else {
            return
        }
        videoRenderer.decodeCompleted(flushId, succeeded, status, frames)
    }

    // A decodeSample() for a renderer without a decompression session fails, later on the video renderer's queue.
    @_expose(!Cxx)
    func decodeFailedWithoutSession(_ rendererIdentifier: UInt64, _ flushId: Int32) {
        let queue: DispatchQueue = host.dispatchQueue()
        queue.async { [weak self] in
            self?.decodeCompleted(rendererIdentifier, flushId, false, noErr, nil)
        }
    }

    // On the video renderer's queue, when its purge timer fires or the effective rate becomes non-zero.
    private func purgeDecodedSampleQueue(_ rendererIdentifier: UInt64) {
        guard let videoRenderer = videoRendererForQueue.withLock({ $0 }), videoRenderer.identifier == rendererIdentifier else {
            return
        }
        videoRenderer.purgeDecodedSampleQueue()
    }

    // Adds the video sample renderer's purge timer to the synchronizer's timebase, and purges once on its queue whenever
    // the effective rate changes to non-zero.
    private func startVideoRendererTimebase(_ rendererIdentifier: UInt64) {
        let timebase = synchronizer.timebase
        let queue: DispatchQueue = host.dispatchQueue()
        // The timebase's accessor takes a dispatch_source_t.
        guard let source = DispatchSource.makeTimerSource(queue: queue) as? DispatchSource else {
            preconditionFailure("A timer source is a DispatchSource")
        }
        source.setEventHandler { [weak self] in
            self?.purgeDecodedSampleQueue(rendererIdentifier)
        }
        source.activate()
        _ = CMTimebaseAddTimerDispatchSource(timebase, timerSource: source)

        let name = Notification.Name(CoreMediaSoftLink.kCMTimebaseNotification_EffectiveRateChanged as Swift.String)
        let previous = videoRendererRateObserver
        videoRendererRateObserver = NotificationCenter.default.addObserver(forName: name, object: timebase, queue: nil) { [weak self] _ in
            let rate = CMTimebaseGetEffectiveRate(timebase)
            queue.async { [weak self] in
                if rate != 0 {
                    self?.purgeDecodedSampleQueue(rendererIdentifier)
                }
            }
        }
        if let previous {
            NotificationCenter.default.removeObserver(previous)
        }

        videoRendererPurgeTimer.withLock { timer in
            timer.source = source
            timer.rendererIdentifier = rendererIdentifier
        }
    }

    private var isUsingDecompressionSession: Bool { videoRenderer?.isUsingDecompressionSession() ?? false }
    private var isReceivingDecodedSamples: Bool { videoRenderer?.isReceivingDecodedSamples() ?? false }

    private var canUseDecompressionSession: Bool {
        if preferences & prefersDecompressionSession == 0 {
            return false
        }
        if preferences & useDecompressionSessionForProtectedContent != 0 {
            return true
        }
        return !hasProtectedVideoContent
    }

    private var willUseDecompressionSessionIfNeeded: Bool {
        if !canUseDecompressionSession {
            return false
        }
        return preferences & prefersDecompressionSession != 0 || hasAvailableVideoFrameCallback
    }

    private var acceleratedVideoMode: AcceleratedVideoMode { hasVideoTarget ? .videoRenderer : .layer }

    private func layerOrVideoRendererObject() -> WebCore.AudioVideoRendererObject? {
        switch acceleratedVideoMode {
        case .layer:
            return displayLayer != nil ? .DisplayLayer : nil
        case .videoRenderer:
            return videoRendererForTarget != nil ? .VideoRendererForTarget : nil
        }
    }

    private func mainRenderer(_ object: WebCore.AudioVideoRendererObject?) -> VideoMediaSampleMainRenderer? {
        guard let object,
            let renderingObject = self.renderingObject(object, 0),
            let renderer = queuedSampleBufferRenderer(renderingObject)
        else {
            return nil
        }
        return VideoMediaSampleMainRenderer(kind: object, renderer: renderer, videoRenderer: videoRendererHandle(renderingObject))
    }

    private func updateDisplayLayerIfNeeded(_ completion: (@Sendable (Bool) -> Void)?) {
        if enabledVideoTrackId == nil {
            completion?(true)
            return
        }

        if shouldEnsureLayerOrVideoRenderer {
            ensureLayerOrVideoRenderer(completion)
            return
        }

        // Using renderless video renderer.
        setVideoRenderer(nil, completion)
    }

    private var shouldEnsureLayerOrVideoRenderer: Bool {
        if !canUseDecompressionSession {
            return true
        }
        return renderingCanBeAccelerated
    }

    private func ensureLayerOrVideoRenderer(_ completion: (@Sendable (Bool) -> Void)?) {
        switch acceleratedVideoMode {
        case .layer:
            ensureLayer()
        case .videoRenderer:
            ensureVideoRenderer()
        }

        guard let object = layerOrVideoRendererObject(), let renderingObject = self.renderingObject(object, 0) else {
            notifyError(.decoderCreationError)
            completion?(false)
            return
        }

        let needsRenderingModeChanged = videoRenderer.map { $0.mainRendererObject !== renderingObject } ?? true

        log(.Always, "AudioVideoRendererAVFObjC::ensureLayerOrVideoRenderer \(acceleratedVideoMode == .layer ? "Layer" : "VideoRenderer"), renderer=true")

        setVideoRenderer(object, completion)

        if needsRenderingModeChanged {
            events.renderingModeChanged()
        }
    }

    private func ensureLayer() {
        if displayLayer != nil {
            if displayLayerState == .addedToSynchronizer {
                return
            }
            configureLayerOrVideoRenderer(.DisplayLayer)
            return
        }

        guard createDisplayLayer() else {
            return
        }
        configureLayerOrVideoRenderer(.DisplayLayer)
    }

    private func destroyLayer() {
        guard let layer = displayLayer?.layer else {
            return
        }

        log(.Always, "AudioVideoRendererAVFObjC::destroyLayer")

        removeFromSynchronizerIfNeeded(.DisplayLayer, 0)
        host.renderingObjectChanged(.DisplayLayer, layer, false)
        displayLayer = nil
    }

    private func ensureVideoRenderer() {
        destroyExpiringVideoRenderers()

        if videoRendererForTarget != nil {
            return
        }

        log(.Always, "AudioVideoRendererAVFObjC::ensureVideoRenderer")

        guard createVideoRendererForTarget() else {
            return
        }
        configureLayerOrVideoRenderer(.VideoRendererForTarget)
    }

    private func destroyVideoRenderer() {
        if videoRendererForTarget == nil {
            return
        }

        log(.Always, "AudioVideoRendererAVFObjC::destroyVideoRenderer")

        removeFromSynchronizerIfNeeded(.VideoRendererForTarget, 0)
        destroyVideoRendererForTarget()
    }

    private func setVideoRenderer(_ object: WebCore.AudioVideoRendererObject?, _ completion: (@Sendable (Bool) -> Void)?) {
        log(.Always, "AudioVideoRendererAVFObjC::setVideoRenderer !!renderer = \(object != nil)")

        if videoRenderer != nil {
            stageVideoRenderer(object, completion)
            return
        }

        if object == nil {
            destroyLayer()
            destroyVideoRenderer()
        }

        lastVideoRendererIdentifier += 1
        let newVideoRenderer = VideoMediaSampleRendererCore(host: host, configuration: configuration, identifier: lastVideoRendererIdentifier, client: self, mainRenderer: mainRenderer(object))
        videoRenderer = newVideoRenderer
        videoRendererForQueue.withLock { $0 = newVideoRenderer }

        newVideoRenderer.setPreferences(preferences)
        startVideoRendererTimebase(lastVideoRendererIdentifier)
        configureHasAvailableVideoFrameCallbackIfNeeded()
        newVideoRenderer.setResourceOwner(resourceOwner)

        completion?(true)
    }

    private func configureHasAvailableVideoFrameCallbackIfNeeded() {
        if let observer = videoFrameMetadataGatheringObserver {
            videoFrameMetadataGatheringObserver = nil
            synchronizer.removeTimeObserver(observer)
        }

        if !hasAvailableVideoFrameCallback {
            return
        }

        videoRenderer?.setNotifyWhenHasAvailableVideoFrame(true)
        if isUsingDecompressionSession {
            return
        }

        preferences |= prefersDecompressionSession
        videoRenderer?.setPreferences(preferences)

        if hasSelectedVideo {
            // Activating AvailableVideoFrame callback may force the use of decompression session.
            updateDisplayLayerIfNeeded(nil)
        }

        if willUseDecompressionSessionIfNeeded {
            return
        }

        let startupTime = startupTime
        videoFrameMetadataGatheringObserver = synchronizer.addPeriodicTimeObserver(forInterval: CMTime(value: 1, timescale: 60, flags: .valid, epoch: 0), queue: .main) { [weak self] currentTime in
            onMainThread { [weak self] in
                guard let self, self.hasAvailableVideoFrameCallback else {
                    return
                }
                self.events.hasAvailableVideoFrame(currentTime, ProcessInfo.processInfo.systemUptime - startupTime)
            }
        } as AnyObject
    }

    private func configureLayerOrVideoRenderer(_ object: WebCore.AudioVideoRendererObject) {
        host.updateSpatialTrackingLabel()

        let isDisplayLayer = object == .DisplayLayer
        if isDisplayLayer && displayLayerState == .addedToSynchronizer {
            return
        }

        guard addToSynchronizer(object) else {
            return
        }

        if isDisplayLayer {
            displayLayerState = .addedToSynchronizer
        }
    }

    private func stageVideoRenderer(_ object: WebCore.AudioVideoRendererObject?, _ completion: (@Sendable (Bool) -> Void)?) {
        guard let videoRenderer else {
            completion?(false)
            return
        }

        let newIsRenderingCompressedVideo = object != nil && !willUseDecompressionSessionIfNeeded && !isReceivingDecodedSamples && hasEverSubmittedVideoSample
        let renderingObject = object.flatMap { self.renderingObject($0, 0) }
        if renderingObject === videoRenderer.mainRendererObject {
            let configurationChanged = isRenderingCompressedVideo != newIsRenderingCompressedVideo
            isRenderingCompressedVideo = newIsRenderingCompressedVideo
            if configurationChanged && object != nil {
                notifyRequiresFlushToResume()
            }
            completion?(true)
            return
        }

        var objectToExpire: (object: WebCore.AudioVideoRendererObject, trackId: UInt64)?
        if object != nil {
            switch acceleratedVideoMode {
            case .layer:
                if videoRendererForTarget != nil {
                    expireVideoRendererForTarget()
                    // A non-zero trackId picks the expired renderer.
                    objectToExpire = (.VideoRendererForTarget, 1)
                }
            case .videoRenderer:
                // We only need to remove the AVSampleBufferDisplayLayer from the synchronizer.
                if displayLayer != nil {
                    objectToExpire = (.DisplayLayer, 0)
                }
                displayLayerState = .pendingRemovalFromSynchronizer
            }
        } else {
            destroyLayer()
            destroyVideoRenderer()
        }

        let flushRequired = isRenderingCompressedVideo != newIsRenderingCompressedVideo && hasEverSubmittedVideoSample
        isRenderingCompressedVideo = newIsRenderingCompressedVideo
        if flushRequired {
            clearReadyToRequestVideoData()
        } else {
            readyToRequestVideoData = true
        }
        log(.Always, "AudioVideoRendererAVFObjC::stageVideoRenderer renderer: \(object != nil) flushRequired: \(flushRequired)")

        let expiring = ObjectToExpire(value: objectToExpire)
        videoRenderer.changeRenderer(mainRenderer(object)) { [weak self] in
            guard let self else {
                completion?(false)
                return
            }
            if let objectToExpire = expiring.value {
                self.removeFromSynchronizerIfNeeded(objectToExpire.object, objectToExpire.trackId)
            }
            if flushRequired {
                self.notifyRequiresFlushToResume()
            } else if self.readyToRequestVideoData {
                self.setReadyToRequestVideoData()
            }
            completion?(true)
        }
    }

    private func destroyVideoTrack() {
        cancelVideoDataRequest()
        resetVideoRequest()
        if let videoRenderer {
            self.videoRenderer = nil
            videoRendererForQueue.withLock { $0 = nil }
            videoRenderer.invalidate()
        }
        destroyLayer()
        destroyVideoRenderer()
        enabledVideoTrackId = nil
    }

    private func notifyRequiresFlushToResume() {
        log(.Always, "AudioVideoRendererAVFObjC::notifyRequiresFlushToResume")
        clearReadyToRequestVideoData()
        setNeedsPlaceholderImage(true)
        events.requiresFlushToResume()
    }

    private func flushVideo() {
        log(.Always, "AudioVideoRendererAVFObjC::flushVideo")

        setHasAvailableVideoFrame(false)
        hasEverSubmittedVideoSample = false
        // Flush may immediately call requestMediaDataWhenReady, so set m_readyToRequestVideoData before flushing the renderer.
        setReadyToRequestVideoData()
        videoRenderer?.flush()
        host.removeBlockedSamples(.Video, 0)
        flushPendingSizeChanges()
        keyframeNeeded = true
    }

    private func sizeWillChangeAtTime(_ time: RendererTime, _ size: (width: Float, height: Float)) {
        if !hasSizeChangedCallback {
            return
        }

        let observer = synchronizer.addBoundaryTimeObserver(forTimes: [NSValue(time: time.time)], queue: .main) { [weak self] in
            guard let self else {
                return
            }
            assert(!self.sizeChangeObservers.isEmpty)
            if !self.sizeChangeObservers.isEmpty {
                let observer = self.sizeChangeObservers.removeFirst()
                self.synchronizer.removeTimeObserver(observer)
            }
            if self.hasSizeChangedCallback {
                self.events.sizeChanged(time.time, size.width, size.height)
            }
        } as AnyObject
        sizeChangeObservers.append(observer)

        let now = RendererTime(time: currentTime())
        if now >= time && hasSizeChangedCallback {
            events.sizeChanged(now.time, size.width, size.height)
        }
    }

    private func flushPendingSizeChanges() {
        cachedSize = nil
        while !sizeChangeObservers.isEmpty {
            synchronizer.removeTimeObserver(sizeChangeObservers.removeFirst())
        }
    }

    private func trackDescription(_ trackId: UInt64) -> Swift.String {
        let kind = switch trackTypes[trackId] {
        case .video: "video:"
        case .audio: "audio:"
        case .none: "NotFound:"
        default: "unknown:"
        }
        return "[\(kind)\(trackId)]"
    }

    // MARK: The GPU process's renderer receiver

    // Whether the boundary is already behind, and the renderer stalled; otherwise the client hears rendererTimeReached().
    @_expose(!Cxx)
    func notifyTimeReachedAndStall(_ boundary: AudioVideoRendererTime) -> Bool {
        let time = boundary.time
        return notifyTimeReachedAndStall(time, CMTimeConvertScale(time, timescale: 1000, method: .roundTowardNegativeInfinity))
    }

    // Then the client hears rendererPerformTask().
    @_expose(!Cxx)
    func performTaskAtTime(_ time: AudioVideoRendererTime) {
        performTaskAtTime(time.time)
    }

    // Whether the seek completed at once.
    @_expose(!Cxx)
    func prepareToSeek(_ seekTime: AudioVideoRendererTime) -> Bool {
        prepareToSeek(seekTime.time)
    }

    // Whether the renderer is seeking; then the client hears rendererSeekSettled(_:).
    @_expose(!Cxx)
    func finishSeek(_ seekTime: AudioVideoRendererTime) -> Bool {
        finishSeek(seekTime.time)
    }

    @_expose(!Cxx)
    func expectMinimumUpcomingPresentationTime(_ presentationTime: AudioVideoRendererTime) {
        expectMinimumUpcomingPresentationTime(presentationTime.time)
    }

    // Then the client hears rendererTimeObserverFired() every interval seconds, until it is set again.
    @_expose(!Cxx)
    func setTimeObserver(interval: Double, enabled: Bool) {
        setTimeObserver(CMTimeMakeWithSeconds(interval, preferredTimescale: 10_000_000), enabled)
    }

    // MARK: VideoMediaSampleRendererClient

    func videoRendererDisplayLayerObject() -> NSObject? {
        displayLayer?.layer
    }

    func videoRendererFrameRateUpdate() -> Double {
        frameRateMonitor.withLock { $0.update(ProcessInfo.processInfo.systemUptime) }
    }

    @_expose(!Cxx)
    func videoRendererFirstFrameAvailable(_ presentationTime: RendererTime, _ displayTime: Double) {
        setHasAvailableVideoFrame(true)
    }

    @_expose(!Cxx)
    func videoRendererHasAvailableVideoFrame(_ presentationTime: RendererTime, _ displayTime: Double) {
        if hasAvailableVideoFrameCallback {
            events.hasAvailableVideoFrame(presentationTime.time, displayTime)
        }
    }

    @_expose(!Cxx)
    func videoRendererErrorOccurred(code: Int, hdcpObscured: Bool?) {
        if let hdcpObscured {
            host.hdcpStatusChanged(hdcpObscured)
            return
        }
        let hardwareDecoderUnavailable = code == couldNotFindVideoDecoderError || code == videoDecoderNotAvailableNowError
        if hardwareDecoderUnavailable && preferences & requiresHardwareDecoder != 0 {
            notifyError(.hardwareDecoderUnavailable)
            return
        }
        notifyError(.videoDecodingError)
    }

    @_expose(!Cxx)
    func videoRendererRequiresFlushToResume() {
        notifyRequiresFlushToResume()
    }

    @_expose(!Cxx)
    func videoRendererReadyForMoreMediaData() {
        // As the C++ renderer heard its video renderer's promise settle: on a later turn of the main run loop.
        DispatchQueue.main.async { [weak self] in
            guard let self, self.videoDataRequestInFlight else {
                return
            }
            self.videoDataRequestInFlight = false
            guard let trackId = self.videoRequestTrackId else {
                return
            }
            self.videoRequestTrackId = nil
            self.events.mediaDataRequestSettled(true, trackId, true)
        }
    }

    // The renderer's queue or the main thread.
    @_expose(!Cxx)
    func videoRendererHasTimebase() -> Bool {
        videoRendererPurgeTimer.withLock { $0.source != nil }
    }

    @_expose(!Cxx)
    func videoRendererTimebaseTime() -> CMTime {
        CMTimebaseGetTime(synchronizer.timebase)
    }

    @_expose(!Cxx)
    func videoRendererTimebaseRate() -> Double {
        CMTimebaseGetRate(synchronizer.timebase)
    }

    @_expose(!Cxx)
    func setVideoRendererPurgeTimerFireTime(_ fireTime: CMTime) {
        guard let source = videoRendererPurgeTimer.withLock({ $0.source }) else {
            return
        }
        _ = CMTimebaseSetTimerDispatchSourceNextFireTime(synchronizer.timebase, timerSource: source, fireTime: fireTime, flags: 0)
    }

    // Main.
    @_expose(!Cxx)
    func stopVideoRendererTimebase(_ rendererIdentifier: UInt64) {
        let (matches, source) = videoRendererPurgeTimer.withLock { timer -> (Bool, DispatchSource?) in
            guard timer.rendererIdentifier == rendererIdentifier else {
                return (false, nil)
            }
            timer.rendererIdentifier = 0
            return (true, timer.source.take())
        }
        guard matches else {
            return
        }
        if let source {
            _ = CMTimebaseRemoveTimerDispatchSource(synchronizer.timebase, timerSource: source)
            source.cancel()
        }
        stopObservingVideoRendererRate()
    }

    private func stopObservingVideoRendererRate() {
        if let observer = videoRendererRateObserver {
            NotificationCenter.default.removeObserver(observer)
            videoRendererRateObserver = nil
        }
    }

    // MARK: WebAVSampleBufferListenerClient

    @_expose(!Cxx)
    func videoRendererDidReceiveError(_ renderer: NSObject, _ error: NSError?) {
    }

    @_expose(!Cxx)
    func videoRendererRequiresFlushToResumeDecodingChanged(_ renderer: NSObject, _ requiresFlush: Bool) {
    }

    @_expose(!Cxx)
    func videoRendererReadyForDisplayChanged(_ renderer: NSObject, _ isReadyForDisplay: Bool) {
    }

    @_expose(!Cxx)
    func outputObscuredDueToInsufficientExternalProtectionChanged(_ obscured: Bool) {
    }

    @_expose(!Cxx)
    func audioRendererDidReceiveError(_ renderer: NSObject, _ error: NSError?) {
        notifyError(.audioDecodingError)
    }

    @_expose(!Cxx)
    func audioRendererWasAutomaticallyFlushed(_ renderer: NSObject, _ flushTime: CMTime) {
        guard let trackId = audioTracks.first(where: { $0.value.renderer?.object === renderer })?.key else {
            log(.Error, "AudioVideoRendererAVFObjC::audioRendererWasAutomaticallyFlushed Couldn't find track attached to Audio Renderer.")
            return
        }
        events.audioRendererWasFlushed(trackId, flushTime)
    }
}

// The core, as the GPU process's renderer receiver reaches it: only on the main actor, where the core's state lives.
@_spi(WebKitGPU)
@MainActor
public struct AudioVideoRendererMainActorCore {
    private let core: AudioVideoRendererCore

    private init(_ core: AudioVideoRendererCore) {
        self.core = core
    }

    // The core of the C++ renderer whose AudioVideoRendererAVFObjC::swiftToken() the token is.
    public static func renderer(forToken token: UInt64) -> AudioVideoRendererMainActorCore? {
        AudioVideoRendererCore.renderer(forToken: token).map(AudioVideoRendererMainActorCore.init)
    }

    public func setClient(_ client: any AudioVideoRendererClient) { core.setClient(client) }
    public func setPreferences(_ rawValue: UInt8) { core.setPreferences(rawValue) }
    public func setHasProtectedVideoContent(_ protectedContent: Bool) { core.setHasProtectedVideoContent(protectedContent) }
    public func removeTrack(_ trackId: UInt64) { core.removeTrack(trackId) }
    public func isReadyForMoreSamples(_ trackId: UInt64) -> Bool { core.isReadyForMoreSamples(trackId) }
    // 0: ready now; 1: the client hears rendererMediaDataRequestSettled(trackId:resolved:) later; 2: no such renderer.
    public func requestMediaDataWhenReady(_ trackId: UInt64) -> UInt8 { core.requestMediaDataWhenReady(trackId) }
    public func flush() { core.flush() }
    public func flushTrack(_ trackId: UInt64) { core.flushTrack(trackId) }
    public func applicationWillResignActive() { core.applicationWillResignActive() }
    public func paused() -> Bool { core.paused() }
    public func stall() { core.stall() }
    public func setRate(_ rate: Double) { _ = core.setRate(rate) }
    public func setVolume(_ volume: Float) { core.setVolume(volume) }
    public func setMuted(_ muted: Bool) { core.setMuted(muted) }
    // algorithm is a MediaPlayerPitchCorrectionAlgorithm.
    public func setPreservesPitchAndCorrectionAlgorithm(_ preservesPitch: Bool, _ algorithm: UInt8?) {
        core.setPreservesPitchAndCorrectionAlgorithm(preservesPitch, algorithm != nil, algorithm ?? 0)
    }
    // Whether the boundary is already behind, and the renderer stalled; otherwise the client hears rendererTimeReached().
    public func notifyTimeReachedAndStall(_ boundary: AudioVideoRendererTime) -> Bool { core.notifyTimeReachedAndStall(boundary) }
    public func cancelTimeReachedAction() { core.cancelTimeReachedAction() }
    // Then the client hears rendererPerformTask().
    public func performTaskAtTime(_ time: AudioVideoRendererTime) { core.performTaskAtTime(time) }
    // Whether the seek completed at once.
    public func prepareToSeek(_ seekTime: AudioVideoRendererTime) -> Bool { core.prepareToSeek(seekTime) }
    // Whether the renderer is seeking; then the client hears rendererSeekSettled(_:).
    public func finishSeek(_ seekTime: AudioVideoRendererTime) -> Bool { core.finishSeek(seekTime) }
    public func renderingCanBeAcceleratedChanged(_ isAccelerated: Bool) { core.renderingCanBeAcceleratedChanged(isAccelerated) }
    public func setHasAvailableVideoFrameCallback(_ hasCallback: Bool) { core.setHasAvailableVideoFrameCallback(hasCallback) }
    public func expectMinimumUpcomingPresentationTime(_ presentationTime: AudioVideoRendererTime) { core.expectMinimumUpcomingPresentationTime(presentationTime) }
    // Then the client hears rendererTimeObserverFired() every interval seconds, until it is set again.
    public func setTimeObserver(interval: Double, enabled: Bool) { core.setTimeObserver(interval: interval, enabled: enabled) }
    /// The C++ renderer's videoPlaybackQualityMetrics(), if it has any.
    public func videoPlaybackQualityMetrics() -> AudioVideoRendererPlaybackQuality? { core.playbackQuality() }
}

// The C++ renderer's members that the core implements; each finds the core by the renderer's token.
extension WebCore.AudioVideoRendererAVFObjC {
    private var core: AudioVideoRendererCore {
        guard let core = AudioVideoRendererCore.renderer(forToken: swiftToken()) else {
            preconditionFailure("The C++ renderer's core is gone")
        }
        return core
    }

    @cxx
    @implementation
    func paused() -> Bool { core.paused() }
    @cxx
    @implementation
    func seeking() -> Bool { core.seeking() }
    @cxx
    @implementation
    func setVolume(_ volume: Float) {
        if m_isShutdown { return }
        core.setVolume(volume)
    }
    @cxx
    @implementation
    func setMuted(_ muted: Bool) {
        if m_isShutdown { return }
        core.setMuted(muted)
    }
    /// The member of the C++ class, which WebCore's callers outside this file reach.
    @cxx
    @implementation
    public func setPreferences(_ preferences: VideoRendererPreferenceSet) {
        if m_isShutdown { return }
        core.setPreferences(preferences.toRaw())
    }
    @cxx
    @implementation
    func setHasProtectedVideoContent(_ protectedContent: Bool) {
        if m_isShutdown { return }
        core.setHasProtectedVideoContent(protectedContent)
    }
    @cxx
    @implementation
    func isReadyForMoreSamples(_ trackId: TrackIdentifier) -> Bool {
        core.isReadyForMoreSamples(trackId.toUInt64())
    }
    @cxx
    @implementation
    func flush() {
        if m_isShutdown { return }
        core.flush()
    }
    @cxx
    @implementation
    func flushTrack(_ trackId: TrackIdentifier) {
        if m_isShutdown { return }
        core.flushTrack(trackId.toUInt64())
    }
    @cxx
    @implementation
    func applicationWillResignActive() {
        if m_isShutdown { return }
        core.applicationWillResignActive()
    }
    /// The member of the C++ class, which WebCore's callers outside this file reach.
    @cxx
    @implementation
    public func play(_ hostTime: OptionalMonotonicTime) {
        if m_isShutdown { return }
        let time = Optional(fromCxx: hostTime)
        core.play(time != nil, time?.toMachAbsoluteTime() ?? 0)
    }
    /// The member of the C++ class, which WebCore's callers outside this file reach.
    @cxx
    @implementation
    public func pause(_ hostTime: OptionalMonotonicTime) {
        if m_isShutdown { return }
        let time = Optional(fromCxx: hostTime)
        core.pause(time != nil, time?.toMachAbsoluteTime() ?? 0)
    }
    @cxx
    @implementation
    func timeIsProgressing() -> Bool { core.timeIsProgressing() }
    @cxx
    @implementation
    func setRate(_ rate: Double) {
        if m_isShutdown { return }
        _ = core.setRate(rate)
    }
    @cxx
    @implementation
    func effectiveRate() -> Double { core.effectiveRate() }
    @cxx
    @implementation
    func stall() {
        if m_isShutdown { return }
        core.stall()
    }
    @cxx
    @implementation
    func setPreservesPitchAndCorrectionAlgorithm(_ preservesPitch: Bool, _ algorithm: OptionalPitchCorrectionAlgorithm) {
        if m_isShutdown { return }
        let value = Optional(fromCxx: algorithm)
        core.setPreservesPitchAndCorrectionAlgorithm(preservesPitch, value != nil, value.map { UInt8($0.rawValue) } ?? 0)
    }
    /// The member of the C++ class, which WebCore's callers outside this file reach.
    @cxx
    @implementation
    public func setIsVisible(_ visible: Bool) {
        if m_isShutdown || m_visible == visible { return }
        m_visible = visible
        updateSpatialTrackingLabel()
    }
    /// The member of the C++ class, which WebCore's callers outside this file reach.
    @cxx
    @implementation
    public func setShouldMaintainAspectRatio(_ shouldMaintainAspectRatio: Bool) {
        if m_isShutdown { return }
        core.setShouldMaintainAspectRatio(shouldMaintainAspectRatio)
    }
    /// The member of the C++ class, which WebCore's callers outside this file reach.
    @cxx
    @implementation
    public func renderingCanBeAcceleratedChanged(_ isAccelerated: Bool) {
        if m_isShutdown { return }
        core.renderingCanBeAcceleratedChanged(isAccelerated)
    }
    @cxx
    @implementation
    func currentTime() -> WTF.MediaTime {
        if core.seeking() { return m_lastSeekTargetTime }
        let time = AudioVideoRendererTime(core.currentTime())
        return WTF.MediaTime(time.value, time.scale, time.flags)
    }

    /// The member of the C++ class, which WebCore's callers outside this file reach.
    @cxx
    @implementation
    public func isInFullscreenOrPictureInPictureChanged(_ isInFullscreenOrPictureInPicture: Bool) {
        #if ENABLE_LINEAR_MEDIA_PLAYER
        if m_isShutdown { return }
        core.isInFullscreenOrPictureInPictureChanged(isInFullscreenOrPictureInPicture)
        #endif
    }
    /// The member of the C++ class, which WebCore's callers outside this file reach.
    @cxx
    @implementation
    public func setShouldDisableHDR(_ shouldDisable: Bool) {
        if m_isShutdown { return }
        core.setShouldDisableHDR(shouldDisable)
    }
    /// On the video renderer's queue: the core hears decodeCompleted() there once the renderer's session settles the decode.
    @cxx
    @implementation
    func decodeSample(_ sample: CMSampleBuffer?, _ decodingFlags: UInt8, _ rendererIdentifier: UInt64, _ flushId: Int32) {
        let core = self.core
        guard let session = decompressionSessionFor(rendererIdentifier).get() else {
            core.decodeFailedWithoutSession(rendererIdentifier, flushId)
            return
        }
        session.decodeSample(sample, decodingFlags) { [weak core] frames, status in
            core?.decodeCompleted(rendererIdentifier, flushId, frames != nil, status, frames as NSArray?)
        }
    }
}

private struct ObjectToExpire: @unchecked Sendable {
    let value: (object: WebCore.AudioVideoRendererObject, trackId: UInt64)?
}
