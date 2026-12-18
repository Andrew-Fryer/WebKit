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

#if ENABLE_GPU_PROCESS && ENABLE_VIDEO && WTF_PLATFORM_COCOA

@_spi(WebKitGPU) internal import WebCore
import WebKit_Internal
import WebCore_Private

private typealias RendererMessages = WebKit.RemoteAudioVideoRendererProxyManager.AudioVideoRendererRemoteMessageReceiverMessages
// A NotifyTimeReachedAndStall's or a PrepareToSeek's reply.
typealias RemoteAudioVideoRendererTimeResult = Result<IPCTypes.MediaTime, IPCUnexpected<IPCTypes.PlatformMediaError>>

extension WebKit.RemoteAudioVideoRendererProxyManager.HostingContextResult: CxxExpected {}

// How often the renderer's time observer checks whether the video playback quality metrics are due, and how long
// before they are due they are sent.
private let metricsAdvanceUpdate = 0.25

extension IPCTypes.MediaTime {
    fileprivate init(_ time: AudioVideoRendererTime) {
        self.init(timeValue: time.value, timeScale: time.scale, timeFlags: time.flags)
    }

    fileprivate var rendererTime: AudioVideoRendererTime {
        AudioVideoRendererTime(value: timeValue, scale: timeScale, flags: timeFlags)
    }
}

// A renderer of the web process, whose Swift core it is the client of: what the C++ manager's callbacks and the C++
// renderer's promises kept, and the cadence of its video playback quality metrics.
@MainActor
private final class RemoteAudioVideoRenderer: AudioVideoRendererClient {
    let identifier: UInt64
    let core: AudioVideoRendererMainActorCore
    // The renderer, for what reaches its C++ part.
    let renderer: WebCore.AudioVideoRendererAVFObjC
    private weak var state: RemoteAudioVideoRendererProxyManagerState?

    // As the C++ renderer's own, after which it does nothing and refuses what it would have to settle later.
    var isShutdown = false
    // The pending NotifyTimeReachedAndStall's boundary and reply.
    private var pendingStall: (boundary: IPCTypes.MediaTime, reply: CheckedContinuation<RemoteAudioVideoRendererTimeResult, Never>)?
    // The pending FinishSeek's reply: whether the seek completed.
    private var pendingSeek: CheckedContinuation<Bool, Never>?
    // The time of the last PerformTaskAtTime, until its task runs.
    var taskTime: IPCTypes.MediaTime?
    var isGatheringVideoFrameMetadata = false
    var metricsUpdateInterval: Double = 0
    var nextMetricsUpdateTime: Double = 0

    // What the C++ manager kept of the renderer, but its layer hosting: the converter of each track's sample blocks, by
    // track identifier.
    var converters: [UInt64: WebCore.MediaSampleConverter] = [:]
    #if WTF_PLATFORM_IOS_FAMILY
    var canShowWhileLocked = false
    #endif

    init(identifier: UInt64, core: AudioVideoRendererMainActorCore, renderer: WebCore.AudioVideoRendererAVFObjC, state: RemoteAudioVideoRendererProxyManagerState) {
        self.identifier = identifier
        self.core = core
        self.renderer = renderer
        self.state = state
    }

    var rendererState: IPCTypes.RemoteAudioVideoRendererState {
        IPCTypes.RemoteAudioVideoRendererState(paused: core.paused())
    }

    // MARK: Replies

    func stall(at boundary: IPCTypes.MediaTime) async -> RemoteAudioVideoRendererTimeResult {
        cancelTimeReachedAction()
        // Pending before the core is asked, as the core may settle it at once.
        return await withCheckedContinuation { reply in
            pendingStall = (boundary, reply)
            if core.notifyTimeReachedAndStall(boundary.rendererTime) {
                pendingStall.take()?.reply.resume(returning: .success(boundary))
            }
        }
    }

    func cancelTimeReachedAction() {
        core.cancelTimeReachedAction()
        rejectPendingStall()
    }

    func rejectPendingStall() {
        pendingStall.take()?.reply.resume(returning: .failure(IPCUnexpected(.cancelled)))
    }

    // Whether the seek completed.
    func finishSeek(at seekTime: IPCTypes.MediaTime) async -> Bool {
        rejectPendingSeek()
        // Pending before the core is asked, as the core may complete the seek at once.
        return await withCheckedContinuation { reply in
            pendingSeek = reply
            if !core.finishSeek(seekTime.rendererTime) {
                rejectPendingSeek()
            }
        }
    }

    func rejectPendingSeek() {
        pendingSeek.take()?.resume(returning: false)
    }

    // MARK: Video playback quality metrics

    private var videoPlaybackQualityMetrics: IPCTypes.VideoPlaybackQualityMetrics? {
        core.videoPlaybackQualityMetrics().map {
            IPCTypes.VideoPlaybackQualityMetrics(
                totalVideoFrames: $0.totalVideoFrames,
                droppedVideoFrames: $0.droppedVideoFrames,
                corruptedVideoFrames: $0.corruptedVideoFrames,
                totalFrameDelay: $0.totalFrameDelay,
                displayCompositedVideoFrames: $0.displayCompositedVideoFrames
            )
        }
    }

    func updateCachedVideoMetrics() {
        nextMetricsUpdateTime = ProcessInfo.processInfo.systemUptime + metricsUpdateInterval
        guard let metrics = videoPlaybackQualityMetrics else {
            return
        }
        send { RendererMessages.updatePlaybackQualityMetrics(on: $0, to: identifier, metrics: metrics) }
    }

    private func maybeUpdateCachedVideoMetrics() {
        // While requestVideoFrameCallback gathers metadata, HasAvailableVideoFrame carries each frame's metrics, so
        // this cadence would only duplicate them.
        if isGatheringVideoFrameMetadata {
            return
        }
        if core.paused() || metricsUpdateInterval == 0 || ProcessInfo.processInfo.systemUptime < nextMetricsUpdateTime {
            return
        }
        updateCachedVideoMetrics()
    }

    // MARK: AudioVideoRendererClient

    private func send(_ body: (IPC.Connection) -> Void) {
        guard let connection = state?.connection else {
            return
        }
        body(connection)
    }

    nonisolated func rendererErrorOccurred(_ error: UInt8) {
        MainActor.assumeIsolated {
            guard let error = IPCTypes.PlatformMediaError(rawValue: error) else {
                return
            }
            send { RendererMessages.errorOccurred(on: $0, to: identifier, error: error) }
        }
    }

    nonisolated func rendererHasAvailableVideoFrame(_ presentationTime: AudioVideoRendererTime, _ displayTime: Double) {
        MainActor.assumeIsolated {
            // Per-frame consumers, like requestVideoFrameCallback, need the metrics of this exact frame.
            let metrics = videoPlaybackQualityMetrics
            send { RendererMessages.hasAvailableVideoFrame(on: $0, to: identifier, time: IPCTypes.MediaTime(presentationTime), clockTime: displayTime, state: rendererState, metrics: metrics) }
        }
    }

    nonisolated func rendererRequiresFlushToResume() {
        MainActor.assumeIsolated {
            send { RendererMessages.requiresFlushToResume(on: $0, to: identifier, state: rendererState) }
        }
    }

    nonisolated func rendererSizeChanged(_ time: AudioVideoRendererTime, width: Float, height: Float) {
        MainActor.assumeIsolated {
            send { RendererMessages.sizeChanged(on: $0, to: identifier, time: IPCTypes.MediaTime(time), size: IPCTypes.FloatSize(width: width, height: height), state: rendererState) }
        }
    }

    nonisolated func rendererEffectiveRateChanged(_ rate: Double) {
        MainActor.assumeIsolated {
            send { RendererMessages.effectiveRateChanged(on: $0, to: identifier, state: rendererState) }
        }
    }

    nonisolated func rendererMediaDataRequestSettled(trackId: UInt64, resolved: Bool) {
        MainActor.assumeIsolated {
            guard resolved, let track = IPCTypes.SamplesRendererTrackIdentifier(rawValue: trackId) else {
                return
            }
            send { RendererMessages.readyForMoreMediaData(on: $0, to: identifier, identifier: track) }
        }
    }

    nonisolated func rendererSeekSettled(_ resolved: Bool) {
        MainActor.assumeIsolated {
            pendingSeek.take()?.resume(returning: resolved)
        }
    }

    nonisolated func rendererTimeReached() {
        MainActor.assumeIsolated {
            guard let stall = pendingStall.take() else {
                return
            }
            stall.reply.resume(returning: .success(stall.boundary))
        }
    }

    nonisolated func rendererPerformTask() {
        MainActor.assumeIsolated {
            guard let time = taskTime.take() else {
                return
            }
            send { RendererMessages.taskTimeReached(on: $0, to: identifier, time: time, state: rendererState) }
        }
    }

    nonisolated func rendererTimeObserverFired() {
        MainActor.assumeIsolated {
            maybeUpdateCachedVideoMetrics()
        }
    }

    nonisolated func rendererAudioRendererWasFlushed(trackId: UInt64, time: AudioVideoRendererTime) {
        MainActor.assumeIsolated {
            guard let track = IPCTypes.SamplesRendererTrackIdentifier(rawValue: trackId) else {
                return
            }
            send { RendererMessages.trackNeedsReenqueuing(on: $0, to: identifier, identifier: track, time: IPCTypes.MediaTime(time), state: rendererState) }
        }
    }
}

// The Swift state of a RemoteAudioVideoRendererProxyManager (RemoteAudioVideoRendererProxyManager.h): its renderers by
// identifier, and the connection their notifications go on.
@MainActor
final class RemoteAudioVideoRendererProxyManagerState {
    let connection: IPC.Connection
    // The GPU connection, whose shared preferences the manager answers with, until removeAll() lets it go: the
    // connection holds the manager, which holds this.
    fileprivate var gpuConnection: WebKit.GPUConnectionToWebProcess?
    fileprivate var renderers: [UInt64: RemoteAudioVideoRenderer] = [:]

    fileprivate nonisolated init(connection: sending IPC.Connection) {
        self.connection = connection
    }

    // Each pending reply settles as the C++ renderer's promises did when it went away.
    fileprivate func removeAll() {
        gpuConnection = nil
        let renderers = renderers
        self.renderers.removeAll()
        for renderer in renderers.values {
            renderer.rejectPendingStall()
            renderer.rejectPendingSeek()
        }
    }
}

extension WebKit.RemoteAudioVideoRendererProxyManager {
    @cxx
    @implementation
    func createSwiftState(_ connection: sending IPC.Connection) -> UInt {
        // Safety: the C++ owner releases this +1 reference once, in destroySwiftState(), at destruction.
        UInt(bitPattern: unsafe Unmanaged.passRetained(RemoteAudioVideoRendererProxyManagerState(connection: connection)).toOpaque())
    }

    // Called once, right after createSwiftState(), on the main thread that creates the manager.
    @cxx
    @implementation
    @MainActor
    func setGPUConnection(_ gpuConnection: WebKit.GPUConnectionToWebProcess) {
        state.gpuConnection = gpuConnection
    }

    // The receiver's EnabledBy checks ask for these on the main thread, which dispatches the messages, so the claim that
    // this runs on the main actor is not checked.
    @cxx
    @implementation
    @MainActor
    func sharedPreferencesForWebProcess() -> WebKit.OptionalSharedPreferencesForWebProcess {
        guard let gpuConnection = state.gpuConnection else {
            return WebKit.OptionalSharedPreferencesForWebProcess()
        }
        return gpuConnection.sharedPreferencesForWebProcess()
    }

    @MainActor
    private func isVideoSoftwareDecodingInContentProcessEnabled() -> Bool {
        sharedPreferencesForWebProcess().value?.videoSoftwareDecodingInContentProcessEnabled == true
    }

    @cxx
    @implementation
    static func destroySwiftState(_ swiftState: UInt) {
        // Safety: swiftState is the address that createSwiftState() retained, and is taken back only here.
        let state = unsafe Unmanaged<RemoteAudioVideoRendererProxyManagerState>.fromOpaque(stateAddress(swiftState)).takeRetainedValue()
        MainActor.assumeIsolated {
            state.removeAll()
        }
    }

    private static func stateAddress(_ swiftState: UInt) -> UnsafeMutableRawPointer {
        // Safety: only converts the address, which the guard checks is non-zero.
        guard let address = unsafe UnsafeMutableRawPointer(bitPattern: swiftState) else {
            preconditionFailure("The manager has no Swift state")
        }
        // Safety: the address stays valid until destroySwiftState().
        return unsafe address
    }

    private var state: RemoteAudioVideoRendererProxyManagerState {
        let swiftState = swiftState()
        return withExtendedLifetime(self) {
            // Safety: m_swiftState is a retained RemoteAudioVideoRendererProxyManagerState from create() to the destructor,
            // and nothing else changes it; withExtendedLifetime(self) keeps self alive until the object is retained.
            unsafe Unmanaged<RemoteAudioVideoRendererProxyManagerState>.fromOpaque(Self.stateAddress(swiftState)).takeUnretainedValue()
        }
    }

    @cxx
    @implementation
    func clear() {
        let state = state
        MainActor.assumeIsolated {
            state.removeAll()
        }
    }

    // The C++ handlers' MESSAGE_CHECK of the identifier: the reason names the assertion the C++ checked.
    private static let rendererFound: StaticString = "Message check failed: iterator != m_renderers.end()"
    private static let rendererContained: StaticString = "Message check failed: m_renderers.contains(identifier)"

    @MainActor
    private func renderer(
        _ identifier: IPCTypes.RemoteAudioVideoRendererIdentifier,
        reason: StaticString = "No renderer for the identifier",
        function: StaticString = #function
    ) throws(InvalidMessage) -> RemoteAudioVideoRenderer {
        let renderer = state.renderers[identifier.rawValue]
        try messageCheck(reason, function: function) {
            renderer != nil
        }
        guard let renderer else {
            preconditionFailure("The message check let a missing renderer through")
        }
        return renderer
    }

    // The C++ handlers' ALWAYS_LOG(LOGIDENTIFIER, identifier.loggingString()).
    @MainActor
    private func log(_ function: StaticString, _ identifier: UInt64) {
        logAlways(WTF.String(function.description), WTF.String("\(identifier)"))
    }

    // MARK: Messages

    @MainActor
    func shutdown(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier) throws(InvalidMessage) {
        let renderer = try renderer(identifier)
        if renderer.isShutdown {
            return
        }
        renderer.rejectPendingStall()
        renderer.renderer.shutdown()
        renderer.isShutdown = true
    }

    @MainActor
    func destroy(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier) throws(InvalidMessage) {
        let renderer = try renderer(identifier)
        renderer.rejectPendingStall()
        // Logs the identifier's integer, shuts the renderer down, then removes the renderer context, which destroys its
        // layer hosting.
        logAlways(WTF.String("destroyRenderer"), identifier.rawValue)
        renderer.renderer.shutdown()
        removeRenderer(identifier.rawValue)
        renderer.isShutdown = true
        renderer.rejectPendingSeek()
        state.renderers.removeValue(forKey: identifier.rawValue)
    }

    @MainActor
    func setHasProtectedVideoContent(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier, isProtected: Bool) throws(InvalidMessage) {
        let renderer = try renderer(identifier)
        if !renderer.isShutdown {
            renderer.core.setHasProtectedVideoContent(isProtected)
        }
    }

    @MainActor
    func removeTrack(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier, trackIdentifier: IPCTypes.SamplesRendererTrackIdentifier) throws(InvalidMessage) {
        let renderer = try renderer(identifier)
        if !renderer.isShutdown {
            renderer.core.removeTrack(trackIdentifier.rawValue)
        }
    }

    @MainActor
    func requestMediaDataWhenReady(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier, trackIdentifier: IPCTypes.SamplesRendererTrackIdentifier) throws(InvalidMessage) {
        let renderer = try renderer(identifier)
        if renderer.isShutdown {
            return
        }
        // 0: ready now; 1: the renderer tells its client when it settles.
        if renderer.core.requestMediaDataWhenReady(trackIdentifier.rawValue) == 0 {
            RendererMessages.readyForMoreMediaData(on: state.connection, to: identifier.rawValue, identifier: trackIdentifier)
        }
    }

    @MainActor
    func notifyTimeReachedAndStall(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier, time: IPCTypes.MediaTime) async throws(InvalidMessage) -> RemoteAudioVideoRendererTimeResult {
        let renderer = try renderer(identifier)
        if renderer.isShutdown {
            return .failure(IPCUnexpected(.shutdown))
        }
        return await renderer.stall(at: time)
    }

    @MainActor
    func cancelTimeReachedAction(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier) throws(InvalidMessage) {
        try renderer(identifier).cancelTimeReachedAction()
    }

    @MainActor
    func performTaskAtTime(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier, time: IPCTypes.MediaTime) throws(InvalidMessage) {
        let renderer = try renderer(identifier)
        if renderer.isShutdown {
            return
        }
        renderer.taskTime = time
        renderer.core.performTaskAtTime(time.rendererTime)
    }

    @MainActor
    func flush(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier) throws(InvalidMessage) {
        let renderer = try renderer(identifier)
        if !renderer.isShutdown {
            renderer.core.flush()
        }
    }

    @MainActor
    func flushTrack(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier, trackIdentifier: IPCTypes.SamplesRendererTrackIdentifier) throws(InvalidMessage) -> Bool {
        let renderer = try renderer(identifier)
        if !renderer.isShutdown {
            renderer.core.flushTrack(trackIdentifier.rawValue)
        }
        return renderer.core.isReadyForMoreSamples(trackIdentifier.rawValue)
    }

    @MainActor
    func applicationWillResignActive(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier) throws(InvalidMessage) {
        let renderer = try renderer(identifier)
        if !renderer.isShutdown {
            renderer.core.applicationWillResignActive()
        }
    }

    @MainActor
    func stall(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier) throws(InvalidMessage) {
        let renderer = try renderer(identifier)
        if !renderer.isShutdown {
            renderer.core.stall()
        }
    }

    @MainActor
    func setRate(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier, rate: Double) throws(InvalidMessage) {
        let renderer = try renderer(identifier)
        if !renderer.isShutdown {
            renderer.core.setRate(rate)
        }
    }

    @MainActor
    func setVolume(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier, volume: Float) throws(InvalidMessage) {
        let renderer = try renderer(identifier)
        if !renderer.isShutdown {
            renderer.core.setVolume(volume)
        }
    }

    @MainActor
    func setMuted(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier, muted: Bool) throws(InvalidMessage) {
        let renderer = try renderer(identifier)
        if !renderer.isShutdown {
            renderer.core.setMuted(muted)
        }
    }

    @MainActor
    func setPreservesPitchAndCorrectionAlgorithm(
        connection: IPC.Connection,
        identifier: IPCTypes.RemoteAudioVideoRendererIdentifier,
        preservePitch: Bool,
        pitchAlgorithm: IPCTypes.MediaPlayerPitchCorrectionAlgorithm?
    ) throws(InvalidMessage) {
        let renderer = try renderer(identifier)
        if !renderer.isShutdown {
            renderer.core.setPreservesPitchAndCorrectionAlgorithm(preservePitch, pitchAlgorithm?.rawValue)
        }
    }

    @MainActor
    func prepareToSeek(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier, seekTime: IPCTypes.MediaTime) throws(InvalidMessage) -> RemoteAudioVideoRendererTimeResult {
        let renderer = try renderer(identifier)
        let result: RemoteAudioVideoRendererTimeResult
        if renderer.isShutdown {
            result = .failure(IPCUnexpected(.shutdown))
        } else if renderer.core.prepareToSeek(seekTime.rendererTime) {
            result = .success(seekTime)
        } else {
            result = .success(IPCTypes.MediaTime(AudioVideoRendererTime.indefiniteTime))
        }
        RendererMessages.stateUpdate(on: state.connection, to: identifier.rawValue, state: renderer.rendererState)
        return result
    }

    @MainActor
    func finishSeek(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier, seekTime: IPCTypes.MediaTime) async throws(InvalidMessage) -> Bool {
        let renderer = try renderer(identifier)
        let completed = renderer.isShutdown ? false : await renderer.finishSeek(at: seekTime)
        RendererMessages.stateUpdate(on: state.connection, to: identifier.rawValue, state: renderer.rendererState)
        return completed
    }

    @MainActor
    func renderingCanBeAcceleratedChanged(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier, accelerated: Bool) throws(InvalidMessage) {
        let renderer = try renderer(identifier)
        if !renderer.isShutdown {
            renderer.core.renderingCanBeAcceleratedChanged(accelerated)
        }
    }

    @MainActor
    func notifyWhenHasAvailableVideoFrame(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier, notify: Bool) throws(InvalidMessage) {
        let renderer = try renderer(identifier)
        renderer.isGatheringVideoFrameMetadata = notify
        if !renderer.isShutdown {
            renderer.core.setHasAvailableVideoFrameCallback(notify)
        }
    }

    @MainActor
    func expectMinimumUpcomingPresentationTime(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier, expected: IPCTypes.MediaTime) throws(InvalidMessage) {
        let renderer = try renderer(identifier)
        if !renderer.isShutdown {
            renderer.core.expectMinimumUpcomingPresentationTime(expected.rendererTime)
        }
    }

    // MARK: Messages that reach the renderer's C++ part

    @MainActor
    func setPreferences(
        connection: IPC.Connection,
        identifier: IPCTypes.RemoteAudioVideoRendererIdentifier,
        preferences: IPCTypes.VideoRendererPreference
    ) throws(InvalidMessage) {
        let renderer = try renderer(identifier)
        var preferences = preferences
        if isVideoSoftwareDecodingInContentProcessEnabled() {
            preferences.insert(.requiresHardwareDecoder)
        } else {
            preferences.remove(.requiresHardwareDecoder)
        }
        if !renderer.isShutdown {
            renderer.core.setPreferences(preferences.rawValue)
        }
        #if WTF_PLATFORM_IOS_FAMILY
        renderer.canShowWhileLocked = preferences.contains(.canShowWhileLocked)
        #endif
    }

    @MainActor
    func addTrack(
        connection: IPC.Connection,
        identifier: IPCTypes.RemoteAudioVideoRendererIdentifier,
        type: IPCTypes.TrackInfoTrackType
    ) throws(InvalidMessage) -> Result<IPCTypes.SamplesRendererTrackIdentifier, IPCUnexpected<IPCTypes.PlatformMediaError>> {
        let renderer = try renderer(identifier)
        // The core hears when an audio track needs re-enqueuing.
        guard let cxxType = WebCore.TrackInfoTrackType(rawValue: type.rawValue),
            let trackIdentifier = renderer.renderer.addTrack(cxxType).value,
            let track = IPCTypes.SamplesRendererTrackIdentifier(rawValue: trackIdentifier.toUInt64())
        else {
            return .failure(IPCUnexpected(.notSupportedError))
        }
        return .success(track)
    }

    @MainActor
    func setSpatialTrackingInfo(
        connection: IPC.Connection,
        identifier: IPCTypes.RemoteAudioVideoRendererIdentifier,
        prefersSpatialAudioExperience: Bool,
        soundStageSize: IPCTypes.MediaPlayerSoundStageSize,
        sceneIdentifier: String?,
        defaultLabel: String?,
        label: String?
    ) throws(InvalidMessage) {
        let renderer = try renderer(identifier)
        guard let cxxSoundStageSize = WebCore.MediaPlayerSoundStageSize(rawValue: soundStageSize.rawValue) else {
            return
        }
        renderer.renderer.setSpatialTrackingInfo(
            prefersSpatialAudioExperience,
            cxxSoundStageSize,
            IPCCoding.WTFString.cxxString(sceneIdentifier),
            IPCCoding.WTFString.cxxString(defaultLabel),
            IPCCoding.WTFString.cxxString(label)
        )
    }

    @MainActor
    func play(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier, hostTime: Double?) throws(InvalidMessage) {
        let renderer = try renderer(identifier)
        if let hostTime {
            renderer.renderer.playAtHostTime(hostTime)
        } else {
            renderer.renderer.play(nil)
        }
    }

    @MainActor
    func pause(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier, hostTime: Double?) throws(InvalidMessage) {
        let renderer = try renderer(identifier)
        if let hostTime {
            renderer.renderer.pauseAtHostTime(hostTime)
        } else {
            renderer.renderer.pause(nil)
        }
    }

    @MainActor
    func setScreenReserved(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier, reserved: Bool) throws(InvalidMessage) {
        try renderer(identifier).renderer.setScreenReserved(reserved)
    }

    #if HAVE_AUDIO_OUTPUT_DEVICE_UNIQUE_ID
    @MainActor
    func setOutputDeviceId(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier, deviceId: String?) throws(InvalidMessage) {
        try renderer(identifier).renderer.setOutputDeviceId(IPCCoding.WTFString.cxxString(deviceId))
    }
    #endif

    @MainActor
    func setIsVisible(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier, isVisible: Bool) throws(InvalidMessage) {
        try renderer(identifier).renderer.setIsVisible(isVisible)
    }

    @MainActor
    func setPresentationSize(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier, size: IPCTypes.IntSize) throws(InvalidMessage) {
        try renderer(identifier).renderer.setPresentationSize(WebCore.IntSize(size.width, size.height))
    }

    @MainActor
    func setShouldMaintainAspectRatio(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier, maintain: Bool) throws(InvalidMessage) {
        try renderer(identifier).renderer.setShouldMaintainAspectRatio(maintain)
    }

    @MainActor
    func setShouldDisableHDR(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier, disable: Bool) throws(InvalidMessage) {
        try renderer(identifier).renderer.setShouldDisableHDR(disable)
    }

    @MainActor
    func flushAndRemoveImage(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier) throws(InvalidMessage) {
        try renderer(identifier).renderer.flushAndRemoveImage()
    }

    #if ENABLE_VIDEO_PRESENTATION_MODE
    @MainActor
    func setVideoFullscreenFrame(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier, frame: IPCTypes.FloatRect) throws(InvalidMessage) {
        let rect = WebCore.FloatRect(frame.location.x, frame.location.y, frame.size.width, frame.size.height)
        try renderer(identifier).renderer.setVideoFullscreenFrame(rect)
    }

    @MainActor
    func isInFullscreenOrPictureInPictureChanged(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier, changed: Bool) throws(InvalidMessage) {
        try renderer(identifier).renderer.isInFullscreenOrPictureInPictureChanged(changed)
    }
    #endif

    @MainActor
    func contentBoxRectChanged(
        connection: IPC.Connection,
        identifier: IPCTypes.RemoteAudioVideoRendererIdentifier,
        boxRect: CxxDecodedArguments.RemoteAudioVideoRendererProxyManager.ContentBoxRectChangedBoxRect
    ) throws(InvalidMessage) {
        let renderer = try renderer(identifier)
        if let rect = boxRect.take().value {
            renderer.renderer.contentBoxRectChanged(rect)
        }
    }

    @MainActor
    func setPlatformDynamicRangeLimit(
        connection: IPC.Connection,
        identifier: IPCTypes.RemoteAudioVideoRendererIdentifier,
        limit: CxxDecodedArguments.RemoteAudioVideoRendererProxyManager.SetPlatformDynamicRangeLimitLimit
    ) throws(InvalidMessage) {
        let renderer = try renderer(identifier)
        if let limit = limit.take().value {
            renderer.renderer.setPlatformDynamicRangeLimit(limit)
        }
    }

    @MainActor
    func setResourceOwner(
        connection: IPC.Connection,
        identifier: IPCTypes.RemoteAudioVideoRendererIdentifier,
        resourceOwner: CxxDecodedArguments.RemoteAudioVideoRendererProxyManager.SetResourceOwnerResourceOwner
    ) throws(InvalidMessage) {
        let renderer = try renderer(identifier)
        if let resourceOwner = resourceOwner.take().value {
            renderer.renderer.setResourceOwner(resourceOwner)
        }
    }

    @MainActor
    func syncTextTrackBounds(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier) throws(InvalidMessage) {
        try renderer(identifier).renderer.syncTextTrackBounds()
    }

    #if ENABLE_ENCRYPTED_MEDIA
    @MainActor
    func attemptToDecrypt(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier) throws(InvalidMessage) {
        try renderer(identifier).renderer.attemptToDecrypt()
    }
    #endif

    @MainActor
    func setVideoPlaybackMetricsUpdateInterval(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioVideoRendererIdentifier, interval: Double) throws(InvalidMessage) {
        let renderer = try renderer(identifier)
        renderer.updateCachedVideoMetrics()
        renderer.metricsUpdateInterval = interval
        renderer.nextMetricsUpdateTime = ProcessInfo.processInfo.systemUptime + interval - metricsAdvanceUpdate
        // The metrics are the only reason for the time observer, so it runs only while they have an interval.
        if !renderer.isShutdown {
            renderer.core.setTimeObserver(interval: metricsAdvanceUpdate, enabled: interval > 0)
        }
    }

    // MARK: The renderer table's messages

    // An identifier that is already a renderer's marks the message invalid, then drops the reply.
    @MainActor
    func createManager(
        connection: IPC.Connection,
        identifier: IPCTypes.RemoteAudioVideoRendererIdentifier,
        mediaElementIdentifier: CxxDecodedArguments.RemoteAudioVideoRendererProxyManager.CreateManagerMediaElementIdentifier,
        playerIdentifier: CxxDecodedArguments.RemoteAudioVideoRendererProxyManager.CreateManagerPlayerIdentifier,
        reply: consuming RemoteAudioVideoRendererProxyManagerCreateManagerReply
    ) {
        let state = state
        guard state.renderers[identifier.rawValue] == nil else {
            markMessageInvalidWithoutTerminating("Message check failed: !m_renderers.contains(identifier)", on: connection)
            return
        }
        // Dispatch decoded both, so neither is missing.
        guard let mediaElementIdentifier = mediaElementIdentifier.take().value, let playerIdentifier = playerIdentifier.take().value else {
            return
        }
        // The reply is the timebase's handle, which C++ encodes, and is sent after the renderer's first state.
        reply.send { encoder in
            guard let cxxRenderer = createRenderer(encoder) else {
                return
            }
            guard let core = AudioVideoRendererMainActorCore.renderer(forToken: cxxRenderer.swiftToken()) else {
                preconditionFailure("The renderer has no Swift core")
            }
            registerNotifications(cxxRenderer, identifier.rawValue)
            #if ENABLE_LINEAR_MEDIA_PLAYER
            setVideoTarget(cxxRenderer, mediaElementIdentifier, playerIdentifier)
            #endif
            addRenderer(identifier.rawValue, cxxRenderer, mediaElementIdentifier, playerIdentifier)
            let renderer = RemoteAudioVideoRenderer(identifier: identifier.rawValue, core: core, renderer: cxxRenderer, state: state)
            core.setClient(renderer)
            state.renderers[identifier.rawValue] = renderer
            RendererMessages.stateUpdate(on: state.connection, to: identifier.rawValue, state: renderer.rendererState)
        }
    }

    @MainActor
    func newTrackInfoForTrack(
        connection: IPC.Connection,
        identifier: IPCTypes.RemoteAudioVideoRendererIdentifier,
        trackIdentifier: IPCTypes.SamplesRendererTrackIdentifier,
        info: CxxDecodedArguments.RemoteAudioVideoRendererProxyManager.NewTrackInfoForTrackInfo
    ) throws(InvalidMessage) {
        log("newTrackInfoForTrack", identifier.rawValue)
        let renderer = try renderer(identifier, reason: Self.rendererContained)
        renderer.converters[trackIdentifier.rawValue, default: WebCore.MediaSampleConverter()]
            .setTrackInfo(consuming: IPC.takeDecoded(info))
    }

    @MainActor
    func enqueueSample(
        connection: IPC.Connection,
        identifier: IPCTypes.RemoteAudioVideoRendererIdentifier,
        trackIdentifier: IPCTypes.SamplesRendererTrackIdentifier,
        block: CxxDecodedArguments.RemoteAudioVideoRendererProxyManager.EnqueueSampleBlock,
        upcomingMinimumTime: CxxDecodedArguments.RemoteAudioVideoRendererProxyManager.EnqueueSampleUpcomingMinimumTime
    ) throws(InvalidMessage) -> Bool {
        let renderer = try renderer(identifier, reason: Self.rendererFound)
        let track = trackIdentifier.rawValue
        // One access to the renderer's converters for the check and the enqueue. The converter's table entry is made
        // before the check, so it stays in the table when the check fails.
        func enqueue(_ converter: inout WebCore.MediaSampleConverter) throws(InvalidMessage) -> Bool {
            try messageCheck("Message check failed: !!converter.currentTrackInfo()") {
                Self.hasTrackInfo(converter)
            }
            return Self.enqueueSample(renderer.renderer, &converter, track, block, upcomingMinimumTime)
        }
        return try enqueue(&renderer.converters[track, default: WebCore.MediaSampleConverter()])
    }

    @MainActor
    func currentVideoFrame(
        connection: IPC.Connection,
        identifier: IPCTypes.RemoteAudioVideoRendererIdentifier,
        reference: CxxDecodedArguments.RemoteAudioVideoRendererProxyManager.CurrentVideoFrameReference
    ) throws(InvalidMessage) -> IPCTypes.RemoteVideoFrameProxyProperties? {
        let renderer = try renderer(identifier, reason: Self.rendererFound)
        guard let properties = takeCurrentVideoFrame(renderer.renderer, reference).value else {
            return nil
        }
        let time = properties.presentationTime
        return IPCTypes.RemoteVideoFrameProxyProperties(
            presentationTime: IPCTypes.MediaTime(timeValue: time.timeValue(), timeScale: time.timeScale(), timeFlags: time.timeFlags()),
            isMirrored: properties.isMirrored,
            rotation: IPCTypes.VideoFrameRotation(rawValue: properties.rotation.rawValue) ?? IPCTypes.VideoFrameRotation.none,
            size: IPCTypes.IntSize(width: properties.size.width(), height: properties.size.height()),
            pixelFormat: properties.pixelFormat,
            colorSpace: IPCTypes.PlatformVideoColorSpace(WebCore.platformVideoColorSpaceValues(properties.colorSpace)),
            shouldIgnoreAlpha: properties.shouldIgnoreAlpha
        )
    }

    // Without the renderer, the message is marked invalid, then the reply's deinit sends the default reply.
    @MainActor
    func currentBitmapImage(
        connection: IPC.Connection,
        identifier: IPCTypes.RemoteAudioVideoRendererIdentifier,
        reply: consuming RemoteAudioVideoRendererProxyManagerCurrentBitmapImageReply
    ) {
        guard let renderer = state.renderers[identifier.rawValue] else {
            markMessageInvalidWithoutTerminating(Self.rendererFound, on: connection)
            return
        }
        var pending = Optional(reply)
        Self.BitmapImagePromiseSettler.whenSettled(
            renderer.renderer.currentBitmapImage(),
            consuming: .init(isolation: nil) { result in
                if let reply = pending.take() {
                    reply.send { Self.encodeCurrentBitmapImageReply($0, result) }
                }
            }
        )
    }

    @MainActor
    func requestHostingContext(
        connection: IPC.Connection,
        identifier: IPCTypes.RemoteAudioVideoRendererIdentifier,
        reply: consuming RemoteAudioVideoRendererProxyManagerRequestHostingContextReply
    ) {
        log("requestHostingContext", identifier.rawValue)
        guard state.renderers[identifier.rawValue] != nil else {
            markMessageInvalidWithoutTerminating(Self.rendererContained, on: connection)
            return
        }
        var pending = Optional(reply)
        Self.HostingContextPromiseSettler.whenSettled(
            hostingContextRequest(identifier.rawValue),
            consuming: .init(isolation: nil) { result in
                if let reply = pending.take() {
                    // A rejected request replies with an empty hosting context.
                    let hostingContext = (try? result.value) ?? WebCore.HostingContext()
                    reply.send {
                        CxxEncodedReplies.RemoteAudioVideoRendererProxyManager
                            .encodeRequestHostingContextReply($0, hostingContext)
                    }
                }
            }
        )
    }

    @MainActor
    func setVideoLayerSize(
        connection: IPC.Connection,
        identifier: IPCTypes.RemoteAudioVideoRendererIdentifier,
        size: IPCTypes.FloatSize
    ) throws(InvalidMessage) {
        let cxxSize = WebCore.FloatSize(size.width, size.height)
        logAlwaysWithSizeLabel(WTF.String("setVideoLayerSize"), WTF.String("\(identifier.rawValue)"), cxxSize)
        _ = try renderer(identifier, reason: Self.rendererContained)
        setLayerSize(identifier.rawValue, cxxSize)
    }

    @MainActor
    func setVideoLayerSizeFenced(
        connection: IPC.Connection,
        identifier: IPCTypes.RemoteAudioVideoRendererIdentifier,
        size: IPCTypes.FloatSize,
        sendRightAnnotated: CxxDecodedArguments.RemoteAudioVideoRendererProxyManager.SetVideoLayerSizeFencedSendRightAnnotated
    ) throws(InvalidMessage) {
        let cxxSize = WebCore.FloatSize(size.width, size.height)
        // The identifier and the size are logged without a separator between them.
        logAlways(WTF.String("setVideoLayerSizeFenced"), WTF.String("\(identifier.rawValue)"), cxxSize)
        let renderer = try renderer(identifier, reason: Self.rendererContained)
        setVideoLayerSizeFenced(identifier.rawValue, renderer.renderer, cxxSize, sendRightAnnotated)
    }

    #if ENABLE_LEGACY_ENCRYPTED_MEDIA
    @MainActor
    func setLegacyCDMSession(
        connection: IPC.Connection,
        identifier: IPCTypes.RemoteAudioVideoRendererIdentifier,
        instanceId: CxxDecodedArguments.RemoteAudioVideoRendererProxyManager.SetLegacyCDMSessionInstanceId
    ) throws(InvalidMessage) {
        log("setLegacyCDMSession", identifier.rawValue)
        let renderer = try renderer(identifier, reason: Self.rendererFound)
        setLegacyCDMSession(renderer.renderer, instanceId)
    }
    #endif

    #if ENABLE_ENCRYPTED_MEDIA
    @MainActor
    func setCDMInstance(
        connection: IPC.Connection,
        identifier: IPCTypes.RemoteAudioVideoRendererIdentifier,
        instanceId: CxxDecodedArguments.RemoteAudioVideoRendererProxyManager.SetCDMInstanceInstanceId
    ) throws(InvalidMessage) {
        log("setCDMInstance", identifier.rawValue)
        let renderer = try renderer(identifier, reason: Self.rendererFound)
        setCDMInstance(renderer.renderer, instanceId)
    }

    // Without the renderer, the message is marked invalid, then the reply is dropped unsent.
    @MainActor
    func setInitData(
        connection: IPC.Connection,
        identifier: IPCTypes.RemoteAudioVideoRendererIdentifier,
        initData: CxxDecodedArguments.RemoteAudioVideoRendererProxyManager.SetInitDataInitData,
        reply: consuming RemoteAudioVideoRendererProxyManagerSetInitDataReply
    ) {
        log("setInitData", identifier.rawValue)
        guard let renderer = state.renderers[identifier.rawValue] else {
            markMessageInvalidWithoutTerminating(Self.rendererFound, on: connection)
            return
        }
        var pending = Optional(reply)
        Self.MediaPromiseSettler.whenSettled(
            renderer.renderer.setInitData(IPC.takeDecoded(initData)),
            consuming: .init(isolation: nil) { result in
                if let reply = pending.take() {
                    reply.send { CxxEncodedReplies.RemoteAudioVideoRendererProxyManager.encodeSetInitDataReply($0, result) }
                }
            }
        )
    }
    #endif

    // MARK: For C++

    // The two entry points below are called from the renderer's notification closures, which run on the main thread. The
    // main-actor claim of these functions is not checked, unlike clear() and destroySwiftState(), which assert it.
    @cxx
    @implementation
    @MainActor
    func firstFrameAvailable(_ identifier: UInt64) {
        let state = state
        guard let renderer = state.renderers[identifier] else {
            return
        }
        setLayerSizeIfPossible(identifier)
        RendererMessages.firstFrameAvailable(on: state.connection, to: identifier, state: renderer.rendererState)
    }

    @cxx
    @implementation
    @MainActor
    func rendereringModeChanged(_ identifier: UInt64) {
        let state = state
        guard let renderer = state.renderers[identifier] else {
            return
        }
        logAlways(WTF.String("rendereringModeChanged"), WTF.String("\(identifier)"))
        let rendererState = renderer.rendererState
        #if WTF_PLATFORM_IOS_FAMILY
        let canShowWhileLocked = renderer.canShowWhileLocked
        #else
        let canShowWhileLocked = false
        #endif
        sendLayerHostingContextIfNeeded(identifier, rendererState.paused, renderer.renderer, canShowWhileLocked)
        RendererMessages.renderingModeChanged(on: state.connection, to: identifier, state: rendererState)
    }
}

#endif // ENABLE_GPU_PROCESS && ENABLE_VIDEO && WTF_PLATFORM_COCOA
