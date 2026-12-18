// Copyright (C) 2019-2025 Apple Inc. All rights reserved.
// Copyright (C) 2021 Apple Inc. All rights reserved.
// Copyright (C) 2026 Apple Inc. All rights reserved.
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

#if ENABLE_GPU_PROCESS

#if USE_LIBWEBRTC && WTF_PLATFORM_COCOA
import Dispatch
#endif
import WebKit_Internal
import WebCore_Private
#if hasFeature(Embedded)
// Embedded Swift's MainActor is WebCore's.
internal import WebCore
#endif

// A receiver of a web process's messages that the connection's Swift state owns and routes the messages to while the
// connection is in the GPU process.
protocol GPUConnectionReceiver: AnyObject {
    // Whether the GPU process may exit under memory pressure as far as this receiver is concerned.
    @MainActor
    var allowsExitUnderMemoryPressure: Bool { get }
    // The connection has closed and its messages no longer reach this receiver.
    @MainActor
    func connectionDidClose()
}

// The Swift state of a web process's connection to the GPU process (GPUConnectionToWebProcess.h), which
// GPUConnectionToWebProcess::m_swiftState holds.
@MainActor
final class GPUConnectionState {
    let processIdentifier: UInt64
    let isLockdownModeEnabled: Bool
    // The Now Playing candidate states of the connection's pages, by page identifier, which the election reads.
    var nowPlayingCandidates: [UInt64: IPCTypes.NowPlayingCandidateState] = [:]
    // The web process's remote command listener, while it has one, which the NowPlayingManager's commands come from.
    private(set) var remoteCommandListener: RemoteCommandListener?
    #if WTF_PLATFORM_IOS_FAMILY
    // Whether the web process has MediaSessionHelper monitor wireless routes.
    private(set) var isMonitoringWirelessRoutes = false
    #endif
    #if ENABLE_MEDIA_STREAM
    // What the UI process allowed the web process to capture.
    private(set) var captureAccess = CaptureAccess()
    #if WTF_PLATFORM_COCOA
    // The state of the connection's capture receiver, while it has one.
    weak var captureManager: UserMediaCaptureManagerProxyState?
    #endif
    #endif

    // Declared before the receivers, so that their messages stop before the receivers go.
    private var registrations: [IPC.SwiftReceiverRegistration] = []
    // The receivers the state owns, from when the connection is added to the GPU process; their registrations route their
    // messages to them until the connection is removed from it.
    #if ENABLE_WEB_AUDIO && WTF_PLATFORM_COCOA
    private(set) var audioDestinationManager: RemoteAudioDestinationManager?
    #endif
    #if USE_AUDIO_SESSION
    private(set) var audioSessionProxy: RemoteAudioSessionProxy?
    #endif
    #if ENABLE_ROUTING_ARBITRATION && HAVE_AVAUDIO_ROUTING_ARBITER
    // The shared audio session's routing arbitration client, while the web process does its routing arbitration.
    var routingArbitration: WebCore.AudioSessionRoutingArbitrationCallbacks?
    #endif
    #if ENABLE_MEDIA_STREAM && WTF_PLATFORM_COCOA
    private(set) var audioMediaStreamTrackRendererInternalUnitManager: RemoteAudioMediaStreamTrackRendererInternalUnitManager?
    #if ENABLE_GPU_PROCESS_CORE_SWIFT
    // Tells the track renderer units about the audio session's interruptions.
    private var audioSessionObserver: WebCore.AudioSessionObserverCallbacks?
    #endif
    private(set) var userMediaCaptureManager: UserMediaCaptureManagerProxy?
    #endif
    #if ENABLE_GPU_PROCESS && ENABLE_ENCRYPTED_MEDIA && ENABLE_GPU_PROCESS_CDM_SWIFT
    private(set) var cdmFactory: RemoteCDMFactoryProxy?
    #endif
    #if ENABLE_LEGACY_ENCRYPTED_MEDIA
    private(set) var legacyCDMFactory: RemoteLegacyCDMFactoryProxy?
    #endif
    #if HAVE_AVASSETREADER
    private var imageDecoderAVFProxy: RemoteImageDecoderAVFProxy?
    #endif
    #if ENABLE_GPU_PROCESS_MEDIA_SWIFT
    private var mediaEngineConfigurationFactory: RemoteMediaEngineConfigurationFactoryProxy?
    #endif
    #if USE_LIBWEBRTC && WTF_PLATFORM_COCOA
    // From before the connection opens: the C++ connection registers its forwarder on the codecs queue.
    fileprivate var libWebRTCCodecsProxy: LibWebRTCCodecsProxy?
    #endif
    // The web process's audio hardware listeners, by identifier, until it releases them.
    var audioHardwareListeners: [UInt64: RemoteAudioHardwareListenerProxy] = [:]
    #if ENABLE_MEDIA_STREAM && WTF_PLATFORM_COCOA
    // From before the connection opens: the C++ connection registers its forwarders on the layers' queue.
    var sampleBufferDisplayLayerManager: RemoteSampleBufferDisplayLayerManager?
    #endif

    // The receivers with stream connections of their own, by identifier, from when they are added until they are released
    // or the connection closes; the state stops their messages then.
    fileprivate var renderingBackends: [UInt64: WebKit.RemoteRenderingBackend] = [:]
    #if ENABLE_WEBGL
    fileprivate var graphicsContextGLOwners: [UInt64: IPC.SwiftReceiverOwner] = [:]
    #endif
    #if ENABLE_GPU_PROCESS_WEBGPU_SWIFT
    fileprivate var gpuOwners: [UInt64: IPC.SwiftReceiverOwner] = [:]
    #endif

    #if ENABLE_GPU_PROCESS_CORE_SWIFT
    // The Now Playing info of the connection's pages, by page identifier.
    fileprivate var nowPlayingInfos: [UInt64: WebCore.NowPlayingInfo] = [:]
    #endif
    #if ENABLE_GPU_PROCESS_CORE_SWIFT && ENABLE_EXTENSION_CAPABILITIES
    // The media playback and display capture environments of the connection's pages, by page identifier, when not empty.
    fileprivate var mediaPlaybackEnvironments: [UInt64: WTF.String] = [:]
    fileprivate var displayCaptureEnvironments: [UInt64: WTF.String] = [:]
    #endif

    fileprivate nonisolated init(processIdentifier: UInt64, isLockdownModeEnabled: Bool) {
        self.processIdentifier = processIdentifier
        self.isLockdownModeEnabled = isLockdownModeEnabled
    }

    var receivers: [any GPUConnectionReceiver] {
        var receivers: [any GPUConnectionReceiver] = []
        #if ENABLE_WEB_AUDIO && WTF_PLATFORM_COCOA
        if let audioDestinationManager {
            receivers.append(audioDestinationManager)
        }
        #endif
        #if ENABLE_MEDIA_STREAM && WTF_PLATFORM_COCOA
        if let audioMediaStreamTrackRendererInternalUnitManager {
            receivers.append(audioMediaStreamTrackRendererInternalUnitManager)
        }
        if let userMediaCaptureManager {
            receivers.append(userMediaCaptureManager)
        }
        #endif
        #if USE_AUDIO_SESSION
        if let audioSessionProxy {
            receivers.append(audioSessionProxy)
        }
        #endif
        #if ENABLE_GPU_PROCESS && ENABLE_ENCRYPTED_MEDIA && ENABLE_GPU_PROCESS_CDM_SWIFT
        if let cdmFactory {
            receivers.append(cdmFactory)
        }
        #endif
        #if ENABLE_LEGACY_ENCRYPTED_MEDIA
        if let legacyCDMFactory {
            receivers.append(legacyCDMFactory)
        }
        #endif
        #if HAVE_AVASSETREADER
        if let imageDecoderAVFProxy {
            receivers.append(imageDecoderAVFProxy)
        }
        #endif
        #if ENABLE_GPU_PROCESS_MEDIA_SWIFT
        if let mediaEngineConfigurationFactory {
            receivers.append(mediaEngineConfigurationFactory)
        }
        #endif
        #if USE_LIBWEBRTC && WTF_PLATFORM_COCOA
        if let libWebRTCCodecsProxy {
            receivers.append(libWebRTCCodecsProxy)
        }
        #endif
        #if ENABLE_MEDIA_STREAM && WTF_PLATFORM_COCOA
        if let sampleBufferDisplayLayerManager {
            receivers.append(sampleBufferDisplayLayerManager)
        }
        #endif
        return receivers
    }

    fileprivate func createReceivers(for connection: WebKit.GPUConnectionToWebProcess) {
        #if ENABLE_WEB_AUDIO && WTF_PLATFORM_COCOA
        let audioDestinationManager = RemoteAudioDestinationManager(connection: connection, isLockdownModeEnabled: isLockdownModeEnabled)
        self.audioDestinationManager = audioDestinationManager
        register(IPC.registerSwiftReceiver(connection, audioDestinationManager.getMessageReceiver(), .RemoteAudioDestinationManager, 0))
        #endif
        #if ENABLE_MEDIA_STREAM && WTF_PLATFORM_COCOA
        let audioMediaStreamTrackRendererInternalUnitManager = RemoteAudioMediaStreamTrackRendererInternalUnitManager(
            connection: connection
        )
        self.audioMediaStreamTrackRendererInternalUnitManager = audioMediaStreamTrackRendererInternalUnitManager
        #if ENABLE_GPU_PROCESS_CORE_SWIFT
        let process = processIdentifier
        audioSessionObserver = WebCore.AudioSessionObserverCallbacks.create(
            consuming: WebCore.AudioSessionObserverCallbacks.Callback {
                MainActor.assumeIsolated {
                    let manager = webProcessConnections[process]?.state.audioMediaStreamTrackRendererInternalUnitManager
                    manager?.beginAudioSessionInterruption()
                }
            },
            consuming: WebCore.AudioSessionObserverCallbacks.EndInterruptionCallback { _ in
                MainActor.assumeIsolated {
                    let manager = webProcessConnections[process]?.state.audioMediaStreamTrackRendererInternalUnitManager
                    manager?.endAudioSessionInterruption()
                }
            },
            consuming: WebCore.AudioSessionObserverCallbacks.Callback {}
        )
        #endif
        register(
            IPC.registerSwiftReceiver(
                connection,
                audioMediaStreamTrackRendererInternalUnitManager.getMessageReceiver(),
                .RemoteAudioMediaStreamTrackRendererInternalUnitManager,
                0
            )
        )
        let userMediaCaptureManager = UserMediaCaptureManagerProxy(connection: connection, process: processIdentifier)
        self.userMediaCaptureManager = userMediaCaptureManager
        captureManager = userMediaCaptureManager.captureState
        register(IPC.registerSwiftReceiver(connection, userMediaCaptureManager.getMessageReceiver(), .UserMediaCaptureManagerProxy, 0))
        #endif
        #if USE_AUDIO_SESSION
        let audioSessionProxy = RemoteAudioSessionProxy(connection: connection, processIdentifier: processIdentifier)
        self.audioSessionProxy = audioSessionProxy
        register(IPC.registerSwiftReceiver(connection, audioSessionProxy.getMessageReceiver(), .RemoteAudioSessionProxy, 0))
        #endif
        #if ENABLE_GPU_PROCESS && ENABLE_ENCRYPTED_MEDIA && ENABLE_GPU_PROCESS_CDM_SWIFT
        let cdmFactory = RemoteCDMFactoryProxy(connection: connection)
        self.cdmFactory = cdmFactory
        register(IPC.registerSwiftReceiver(connection, cdmFactory.getMessageReceiver(), .RemoteCDMFactoryProxy, 0))
        #endif
        #if ENABLE_LEGACY_ENCRYPTED_MEDIA
        let legacyCDMFactory = RemoteLegacyCDMFactoryProxy(connection: connection)
        self.legacyCDMFactory = legacyCDMFactory
        register(IPC.registerSwiftReceiver(connection, legacyCDMFactory.getMessageReceiver(), .RemoteLegacyCDMFactoryProxy, 0))
        #endif
        #if HAVE_AVASSETREADER
        let imageDecoderAVFProxy = RemoteImageDecoderAVFProxy(connection: connection)
        self.imageDecoderAVFProxy = imageDecoderAVFProxy
        register(IPC.registerSwiftReceiver(connection, imageDecoderAVFProxy.getMessageReceiver(), .RemoteImageDecoderAVFProxy, 0))
        #endif
        #if ENABLE_GPU_PROCESS_MEDIA_SWIFT
        let mediaEngineConfigurationFactory = RemoteMediaEngineConfigurationFactoryProxy(connection: connection)
        self.mediaEngineConfigurationFactory = mediaEngineConfigurationFactory
        register(
            IPC.registerSwiftReceiver(
                connection,
                mediaEngineConfigurationFactory.getMessageReceiver(),
                .RemoteMediaEngineConfigurationFactoryProxy,
                0
            )
        )
        #endif
    }

    private func register(_ registration: IPC.SwiftReceiverRegistration?) {
        guard let registration else {
            preconditionFailure("The connection that adds its receivers has gone")
        }
        registrations.append(registration)
    }

    // The receivers' messages stop before they hear the connection has closed.
    fileprivate func connectionDidClose() {
        registrations.removeAll()
        for receiver in receivers {
            receiver.connectionDidClose()
        }
    }

    var allowsExitUnderMemoryPressure: Bool {
        receivers.allSatisfy { $0.allowsExitUnderMemoryPressure }
    }

    func createRemoteCommandListener(_ identifier: IPCTypes.RemoteRemoteCommandListenerIdentifier) {
        remoteCommandListener = RemoteCommandListener(identifier: identifier)
    }

    func releaseRemoteCommandListener(_ identifier: IPCTypes.RemoteRemoteCommandListenerIdentifier) {
        if remoteCommandListener?.identifier == identifier {
            remoteCommandListener = nil
        }
    }

    // Whether the connection has a listener, whose commands these become.
    func setSupportedRemoteCommands(_ commands: [IPCTypes.PlatformMediaSessionRemoteControlCommandType], supportsSeeking: Bool) -> Bool {
        guard remoteCommandListener != nil else {
            return false
        }
        remoteCommandListener?.commands = Set(commands)
        remoteCommandListener?.supportsSeeking = supportsSeeking
        return true
    }

    #if WTF_PLATFORM_IOS_FAMILY
    func setMonitorsWirelessRoutes(_ monitors: Bool) {
        guard monitors != isMonitoringWirelessRoutes else {
            return
        }
        isMonitoringWirelessRoutes = monitors
        WebKit.GPUConnectionToWebProcess.setMonitorsWirelessRoutes(monitors)
    }
    #endif

    #if ENABLE_MEDIA_STREAM
    func allowCapture(_ access: CaptureAccess, willUseEchoCancellation: Bool) {
        if willUseEchoCancellation {
            assert(access.audio)
            #if WTF_PLATFORM_MAC
            WebCore.CoreAudioCaptureUnit.defaultSingleton().prewarmAudioUnitCreation()
            #endif
        }
        captureAccess.formUnion(access)
    }
    #endif

    fileprivate func releaseRenderingBackend(_ identifier: UInt64) -> Bool {
        guard let renderingBackend = renderingBackends.removeValue(forKey: identifier) else {
            return false
        }
        renderingBackend.stopListeningForIPC()
        return true
    }

    // The WebGPU receivers keep rendering backends, so they go first. The rendering backends keep the connection, so this also
    // breaks that cycle.
    fileprivate func closeStreamReceivers() {
        #if ENABLE_GPU_PROCESS_WEBGPU_SWIFT
        let gpuOwners = self.gpuOwners
        self.gpuOwners.removeAll()
        for owner in gpuOwners.values {
            owner.stopListeningForIPC()
        }
        #endif
        let renderingBackends = self.renderingBackends
        self.renderingBackends.removeAll()
        for renderingBackend in renderingBackends.values {
            renderingBackend.stopListeningForIPC()
        }
        #if ENABLE_WEBGL
        let graphicsContextGLOwners = self.graphicsContextGLOwners
        self.graphicsContextGLOwners.removeAll()
        for owner in graphicsContextGLOwners.values {
            owner.stopListeningForIPC()
        }
        #endif
    }

    fileprivate func invalidateReceivers() {
        #if ENABLE_WEB_AUDIO && WTF_PLATFORM_COCOA
        audioDestinationManager?.invalidate()
        #endif
        #if ENABLE_MEDIA_STREAM && WTF_PLATFORM_COCOA
        audioMediaStreamTrackRendererInternalUnitManager?.invalidate()
        #endif
        #if WTF_PLATFORM_IOS_FAMILY
        setMonitorsWirelessRoutes(false)
        #endif
    }
}

// A web process's remote command listener: the commands it supports.
struct RemoteCommandListener {
    let identifier: IPCTypes.RemoteRemoteCommandListenerIdentifier
    var commands: Set<IPCTypes.PlatformMediaSessionRemoteControlCommandType> = []
    var supportsSeeking = false
}

extension WebKit.GPUConnectionToWebProcess {
    @cxx
    @implementation
    func createSwiftState(_ webProcessIdentifier: UInt64, _ isLockdownModeEnabled: Bool) -> UInt {
        let state = GPUConnectionState(processIdentifier: webProcessIdentifier, isLockdownModeEnabled: isLockdownModeEnabled)
        // Safety: the C++ owner releases this +1 reference once, in destroySwiftState(), at destruction.
        return UInt(bitPattern: unsafe Unmanaged.passRetained(state).toOpaque())
    }

    @cxx
    @implementation
    static func destroySwiftState(_ swiftState: UInt) {
        // Safety: swiftState is the address that createSwiftState() retained, and is taken back only here.
        let state = unsafe Unmanaged<GPUConnectionState>.fromOpaque(stateAddress(swiftState)).takeRetainedValue()
        MainActor.assumeIsolated {
            // The receivers stop rendering here, on the main thread.
            state.invalidateReceivers()
            state.closeStreamReceivers()
        }
    }

    private static func stateAddress(_ swiftState: UInt) -> UnsafeMutableRawPointer {
        // Safety: only converts the address, which the guard checks is non-zero.
        guard let address = unsafe UnsafeMutableRawPointer(bitPattern: swiftState) else {
            preconditionFailure("The connection has no Swift state")
        }
        // Safety: the address stays valid until destroySwiftState().
        return unsafe address
    }

    var state: GPUConnectionState {
        let swiftState = swiftState()
        return withExtendedLifetime(self) {
            // Safety: m_swiftState is a retained GPUConnectionState from the constructor to the destructor, and nothing else
            // changes it; withExtendedLifetime(self) keeps self alive until the object is retained.
            unsafe Unmanaged<GPUConnectionState>.fromOpaque(Self.stateAddress(swiftState)).takeUnretainedValue()
        }
    }

    #if USE_LIBWEBRTC && WTF_PLATFORM_COCOA
    @cxx
    @implementation
    @MainActor
    func swiftCreateLibWebRTCCodecsProxy(
        _ videoFrameObjectHeap: WebKit.RemoteVideoFrameObjectHeap,
        _ resourceOwner: WebCore.ProcessIdentity,
        _ hasResourceOwner: Bool,
        _ codecsQueue: UnsafeMutableRawPointer
    ) -> RefLibWebRTCCodecsProxyMessageForwarder {
        // Safety: the connection passes the dispatch queue of the GPU process's codecs WorkQueue, which keeps it for the
        // process's life, and this retains it.
        let queue = unsafe Unmanaged<DispatchQueue>.fromOpaque(codecsQueue).takeUnretainedValue()
        guard let codecsQueue = queue as? DispatchSerialQueue else {
            preconditionFailure("The codecs queue is not serial")
        }
        precondition(state.libWebRTCCodecsProxy == nil, "The connection has a codecs receiver")
        let proxy = LibWebRTCCodecsProxy(
            videoFrameObjectHeap: videoFrameObjectHeap.frames,
            resourceOwner: hasResourceOwner ? resourceOwner : nil,
            codecsQueue: codecsQueue
        )
        state.libWebRTCCodecsProxy = proxy
        return proxy.getMessageReceiver()
    }
    #endif
}

extension WebKit.GPUConnectionToWebProcess {
    @cxx
    @implementation
    @MainActor
    func swiftDidAddToGPUProcess() {
        webProcessConnections.add(self, process: state.processIdentifier)
        state.createReceivers(for: self)
        #if ENABLE_MEDIA_STREAM
        // FIXME: We should refactor code to go from WebProcess -> GPUProcess -> UIProcess when getUserMedia is called instead of going from WebProcess -> UIProcess directly.
        let pending = captureEnvironment.takePendingAccess(process: state.processIdentifier)
        state.allowCapture(pending.access, willUseEchoCancellation: pending.willUseEchoCancellation)
        #endif
    }

    @cxx
    @implementation
    @MainActor
    func swiftDidRemoveFromGPUProcess() {
        state.connectionDidClose()
        webProcessConnections.remove(self, process: state.processIdentifier)
        nowPlayingArbiter.recompute()
    }

    @cxx
    @implementation
    @MainActor
    func swiftRemoteCommandTargetSession() -> UInt64 {
        nowPlayingArbiter.remoteCommandTargetSession(in: state.processIdentifier) ?? 0
    }

    #if ENABLE_GPU_PROCESS && ENABLE_ENCRYPTED_MEDIA && ENABLE_GPU_PROCESS_CDM_SWIFT
    @cxx
    @implementation
    @MainActor
    func hasCDMInstance(_ identifier: UInt64) -> Bool {
        MainActor.preconditionIsolated()
        return state.cdmFactory?.hasInstance(identifier) ?? false
    }
    #endif

    @cxx
    @implementation
    @MainActor
    func swiftNowPlayingClientDidClose() {
        state.nowPlayingCandidates.removeAll()
        nowPlayingArbiter.clientDidClose(process: state.processIdentifier)
    }

    #if ENABLE_MEDIA_STREAM && WTF_PLATFORM_COCOA
    @cxx
    @implementation
    func resetAudioMediaStreamTrackRendererInternalUnit(_ identifier: UInt64) {
        WebKit.GPUConnectionToWebProcess.GPUProcessConnectionMessages.resetAudioMediaStreamTrackRendererInternalUnit(
            on: connection(),
            to: 0,
            identifier: IPCTypes.AudioMediaStreamTrackRendererInternalUnitIdentifier(generated: identifier)
        )
    }
    #endif

    #if ENABLE_WEB_AUDIO && WTF_PLATFORM_IOS_FAMILY
    @cxx
    @implementation
    @MainActor
    func swiftAudioDestinationSpatialTarget(_ destinationIdentifier: UInt64) -> WebKit.RemoteAudioDestinationSpatialTarget {
        MainActor.preconditionIsolated()
        var target = WebKit.RemoteAudioDestinationSpatialTarget()
        if let destination = state.audioDestinationManager?.spatialTarget(destinationIdentifier) {
            target.outputUnitIdentifier = destination.outputUnitIdentifier
            target.prefersSpatialAudioExperience = destination.prefersSpatialAudioExperience
        }
        return target
    }
    #endif

    // The candidate state and the Now Playing info of the page, or of all of the connection's pages, go.
    @MainActor
    func clearNowPlayingCandidates(page: UInt64?) {
        if let page {
            state.nowPlayingCandidates[page] = nil
        } else {
            state.nowPlayingCandidates.removeAll()
        }
        clearNowPlayingInfo(page == nil, page ?? 0)
        nowPlayingArbiter.recompute()
    }

    @MainActor
    func clearNowPlayingInfoForPage(connection: IPC.Connection, pageIdentifier: IPCTypes.PageIdentifier?) {
        clearNowPlayingCandidates(page: pageIdentifier?.rawValue)
    }

    @MainActor
    func setNowPlayingCandidateState(connection: IPC.Connection, candidate: IPCTypes.NowPlayingCandidateState) {
        guard let page = candidate.pageIdentifier else {
            return
        }
        state.nowPlayingCandidates[page.rawValue] = candidate
        nowPlayingArbiter.recompute()
    }

    @MainActor
    func isActiveNowPlayingSessionForTesting(connection: IPC.Connection, identifier: IPCTypes.MediaSessionIdentifier) -> Bool {
        nowPlayingArbiter.isActive(process: state.processIdentifier, session: identifier.rawValue)
    }

    @MainActor
    func createAudioHardwareListener(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioHardwareListenerIdentifier) {
        state.createAudioHardwareListener(identifier.rawValue, connection: connection)
    }

    @MainActor
    func releaseAudioHardwareListener(connection: IPC.Connection, identifier: IPCTypes.RemoteAudioHardwareListenerIdentifier) {
        state.releaseAudioHardwareListener(identifier.rawValue)
    }

    @MainActor
    func createRemoteCommandListener(connection: IPC.Connection, identifier: IPCTypes.RemoteRemoteCommandListenerIdentifier) {
        state.createRemoteCommandListener(identifier)
    }

    @MainActor
    func releaseRemoteCommandListener(connection: IPC.Connection, identifier: IPCTypes.RemoteRemoteCommandListenerIdentifier) {
        state.releaseRemoteCommandListener(identifier)
    }

    @MainActor
    func setSupportedRemoteCommands(
        connection: IPC.Connection,
        commands: [IPCTypes.PlatformMediaSessionRemoteControlCommandType],
        supportsSeeking: Bool
    ) {
        if state.setSupportedRemoteCommands(commands, supportsSeeking: supportsSeeking) {
            updateSupportedRemoteCommands()
        }
    }

    #if WTF_PLATFORM_IOS_FAMILY
    @MainActor
    func startMonitoringWirelessRoutes(connection: IPC.Connection) {
        state.setMonitorsWirelessRoutes(true)
    }

    @MainActor
    func stopMonitoringWirelessRoutes(connection: IPC.Connection) {
        state.setMonitorsWirelessRoutes(false)
    }
    #endif

    // Unlike the remote command target session, safe to ask from any process: it compares rather than assuming the
    // caller owns the target.
    @MainActor
    func isRemoteCommandTargetSessionForTesting(connection: IPC.Connection, identifier: IPCTypes.MediaSessionIdentifier) -> Bool {
        nowPlayingArbiter.isRemoteCommandTarget(process: state.processIdentifier, session: identifier.rawValue)
    }

    @MainActor
    func releaseRenderingBackend(connection: IPC.Connection, renderingBackendIdentifier: IPCTypes.RemoteRenderingBackendIdentifier) {
        let found = state.releaseRenderingBackend(renderingBackendIdentifier.rawValue)
        assert(found, "The rendering backend has not been added")
        process.tryExitIfUnusedAndUnderMemoryPressure()
    }

    #if ENABLE_WEBGL
    @MainActor
    func releaseGraphicsContextGL(connection: IPC.Connection, identifier: IPCTypes.RemoteGraphicsContextGLIdentifier) {
        releaseGraphicsContextGL(identifier.rawValue, on: connection)
    }
    #endif

    @MainActor
    func releaseGPU(connection: IPC.Connection, identifier: IPCTypes.RemoteGPUIdentifier) {
        #if ENABLE_GPU_PROCESS_WEBGPU_SWIFT
        let owner = state.gpuOwners.removeValue(forKey: identifier.rawValue)
        assert(owner != nil, "The GPU has not been added")
        owner?.stopListeningForIPC()
        if state.gpuOwners.isEmpty {
            process.tryExitIfUnusedAndUnderMemoryPressure()
        }
        #endif
    }

    @MainActor
    func configureLoggingChannel(
        connection: IPC.Connection,
        channelName: String?,
        state channelState: WTFLogChannelState,
        level: IPCTypes.WTFLogLevel
    ) {
        let name = channelName.map { WTF.String($0) } ?? WTF.String()
        let channelLevel: WTFLogLevel =
            switch level {
            case .always: .Always
            case .error: .Error
            case .warning: .Warning
            case .info: .Info
            case .debug: .Debug
            }
        for channel in [WebCore.getLogChannel(name), WebKit.getLogChannel(name)] {
            channel?.state = channelState
            channel?.level = channelLevel
        }
    }
}

extension WebKit.GPUConnectionToWebProcess {
    @cxx
    @implementation
    @MainActor
    func swiftHasRenderingBackend(_ identifier: UInt64) -> Bool {
        state.renderingBackends[identifier] != nil
    }

    #if WTF_PLATFORM_COCOA && ENABLE_VIDEO
    // Before the backend receives messages, which its renderers' video frames are read from the heap for.
    @cxx
    @implementation
    @MainActor
    func swiftAddRenderingBackend(
        _ identifier: UInt64,
        _ renderingBackend: WebKit.RemoteRenderingBackend,
        _ videoFrameHeap: WebKit.RemoteVideoFrameObjectHeap,
        _ webProcessIdentity: WebCore.ProcessIdentity,
        _ hasWebProcessIdentity: Bool
    ) {
        precondition(state.renderingBackends[identifier] == nil, "The rendering backend has been added")
        #if ENABLE_GPU_PROCESS_RENDERING_BACKEND_SWIFT
        let videoFrameSources = GPUVideoFrameSources(
            heap: videoFrameHeap.frames,
            webProcessIdentity: hasWebProcessIdentity ? webProcessIdentity : nil
        )
        renderingBackend.initializeSwiftState(videoFrameSources: videoFrameSources)
        #endif
        state.renderingBackends[identifier] = renderingBackend
    }
    #else
    // Before the backend receives messages.
    @cxx
    @implementation
    @MainActor
    func swiftAddRenderingBackend(_ identifier: UInt64, _ renderingBackend: WebKit.RemoteRenderingBackend) {
        precondition(state.renderingBackends[identifier] == nil, "The rendering backend has been added")
        #if ENABLE_GPU_PROCESS_RENDERING_BACKEND_SWIFT
        renderingBackend.initializeSwiftState(videoFrameSources: GPUVideoFrameSources())
        #endif
        state.renderingBackends[identifier] = renderingBackend
    }
    #endif

    @cxx
    @implementation
    @MainActor
    func swiftRenderingBackendCount() -> Int {
        state.renderingBackends.count
    }

    @cxx
    @implementation
    @MainActor
    func swiftCloseStreamReceivers() {
        state.closeStreamReceivers()
    }

    #if ENABLE_WEBGL

    @cxx
    @implementation
    @MainActor
    func swiftAddGraphicsContextGL(
        _ identifier: UInt64,
        _ renderingBackendIdentifier: UInt64,
        _ owner: IPC.SwiftReceiverOwner,
        _ attributes: WebCore.GraphicsContextGLAttributes
    ) {
        guard let renderingBackend = state.renderingBackends[renderingBackendIdentifier],
            state.graphicsContextGLOwners[identifier] == nil
        else {
            assertionFailure("The context has been added, or its rendering backend has not")
            owner.stopListeningForIPC()
            return
        }
        #if WTF_PLATFORM_COCOA
        WebKit.RemoteGraphicsContextGLClient.create(owner, self, renderingBackend, identifier, attributes)
        #else
        createGraphicsContextGLResources(attributes, identifier, renderingBackend, owner)
        #endif
        state.graphicsContextGLOwners[identifier] = owner
    }
    #endif

    #if ENABLE_GPU_PROCESS_WEBGPU_SWIFT
    #if WTF_PLATFORM_COCOA && ENABLE_VIDEO
    @cxx
    @implementation
    @MainActor
    func swiftAddGPU(
        _ identifier: UInt64,
        _ renderingBackendIdentifier: UInt64,
        _ owner: IPC.SwiftReceiverOwner,
        _ webProcessResourceOwner: WTF.MachSendRight,
        _ videoFrameHeap: WebKit.RemoteVideoFrameObjectHeap,
        _ webProcessIdentity: WebCore.ProcessIdentity,
        _ hasWebProcessIdentity: Bool
    ) {
        guard let renderingBackend = renderingBackendForGPU(identifier, renderingBackendIdentifier, owner) else {
            return
        }
        RemoteGPU.create(
            owner,
            renderingBackend,
            identifier,
            webProcessResourceOwner,
            videoFrameHeap.frames,
            hasWebProcessIdentity ? webProcessIdentity : nil,
            WebKit.makeGPUConnectionToWebProcessWeakRef(self)
        )
        state.gpuOwners[identifier] = owner
    }
    #else
    @cxx
    @implementation
    @MainActor
    func swiftAddGPU(
        _ identifier: UInt64,
        _ renderingBackendIdentifier: UInt64,
        _ owner: IPC.SwiftReceiverOwner,
        _ webProcessResourceOwner: WTF.MachSendRight
    ) {
        guard let renderingBackend = renderingBackendForGPU(identifier, renderingBackendIdentifier, owner) else {
            return
        }
        RemoteGPU.create(owner, renderingBackend, identifier, webProcessResourceOwner, WebKit.makeGPUConnectionToWebProcessWeakRef(self))
        state.gpuOwners[identifier] = owner
    }
    #endif

    // The rendering backend of a new WebGPU receiver, after its companions are made, or nil, with the owner stopped.
    @MainActor
    private func renderingBackendForGPU(
        _ identifier: UInt64,
        _ renderingBackendIdentifier: UInt64,
        _ owner: IPC.SwiftReceiverOwner
    ) -> WebKit.RemoteRenderingBackend? {
        guard let renderingBackend = state.renderingBackends[renderingBackendIdentifier], state.gpuOwners[identifier] == nil else {
            assertionFailure("The GPU has been added, or its rendering backend has not")
            owner.stopListeningForIPC()
            return nil
        }
        return renderingBackend
    }

    #endif
}

// What the connection's receivers make the readers of the video frames its web process shares with: the connection's video
// frame heap, and the web process's identity, if it has one, which the buffers read out of shared memory are attributed to.
struct GPUVideoFrameSources {
    #if WTF_PLATFORM_COCOA && ENABLE_VIDEO
    let heap: VideoFrameHeap
    let webProcessIdentity: WebCore.ProcessIdentity?

    func make() -> SharedVideoFrameSource {
        SharedVideoFrameSource(heap: heap, resourceOwner: webProcessIdentity)
    }
    #endif
}

#if ENABLE_GPU_PROCESS_CORE_SWIFT
extension GPUConnectionState {
    // Whether the messages to a receiver name that nothing is registered for are dropped rather than invalid.
    fileprivate static func routesUnregisteredReceiver(_ receiverName: IPC.ReceiverName) -> Bool {
        switch receiverName {
        #if ENABLE_GPU_PROCESS_CDM_SWIFT
        // The CDMs, instances and sessions that the Swift factories make register themselves; their messages after they
        // go are dropped.
        case .RemoteCDMProxy, .RemoteCDMInstanceProxy, .RemoteCDMInstanceSessionProxy:
            return true
        #endif
        #if ENABLE_LEGACY_ENCRYPTED_MEDIA
        case .RemoteLegacyCDMProxy, .RemoteLegacyCDMSessionProxy:
            return true
        #endif
        #if ENABLE_WEBGL
        // The messages that reach the connection for a context that has been released.
        case .RemoteGraphicsContextGL:
            return true
        #endif
        default:
            return false
        }
    }
}

extension WebKit.GPUConnectionToWebProcess {
    @MainActor
    private var process: WebKit.GPUProcess {
        gpuProcess()
    }

    // The cache if it exists. Reading it never creates it: sharedResourceCache() would.
    @MainActor
    private var existingSharedResourceCache: WebKit.RemoteSharedResourceCache? {
        // Safety: the connection holds its cache in a const RefPtr for its lifetime, and Swift retains the reference it returns.
        unsafe m_sharedResourceCache.get()
    }

    @cxx
    @implementation
    @MainActor
    func lowMemoryHandler(_ critical: WTF.Critical, _ synchronous: WTF.Synchronous) {
        existingSharedResourceCache?.lowMemoryHandler()
        #if ENABLE_VIDEO
        videoFrameObjectHeap().lowMemoryHandler()
        #endif
    }

    #if ENABLE_VIDEO && WTF_PLATFORM_COCOA
    @MainActor
    private var audioVideoRendererProxyManager: WebKit.RemoteAudioVideoRendererProxyManager? {
        // Safety: the connection holds its renderer proxy manager in a const RefPtr for its lifetime, and Swift retains
        // the reference it returns.
        unsafe m_remoteAudioVideoRendererProxyManager.get()
    }

    // The bounds of the media element's hosted video layer: its media player's, else its renderer's.
    @cxx
    @implementation
    @MainActor
    func swiftHostedVideoLayerBoundsForTesting(_ mediaElementIdentifier: WebCore.MediaPlayerClientIdentifier) -> WebKit.OptionalFloatRect {
        let bounds = self[.PlayerManager].hostedVideoLayerBoundsForTesting(mediaElementIdentifier)
        if bounds.value != nil {
            return bounds
        }
        if let rendererManager = audioVideoRendererProxyManager {
            return rendererManager.hostedVideoLayerBoundsForTesting(mediaElementIdentifier)
        }
        return WebKit.OptionalFloatRect()
    }
    #endif

    #if ENABLE_VIDEO
    // Whether a media engine of the GPU process supports the type.
    @cxx
    @implementation
    func swiftCanDecodeExtendedType(_ platformType: WebCore.PlatformMediaDecodingType, _ contentType: WebCore.ContentType) -> Bool {
        var parameters = WebCore.MediaEngineSupportParameters()
        parameters.platformType = platformType
        parameters.type = contentType
        var selection = WebCore.MediaPlayerEngineSelection()
        selection.scope = .init(.Supports)
        return WebCore.MediaPlayer.supportsType(parameters, selection) != .IsNotSupported
    }
    #endif

    @cxx
    @implementation
    @MainActor
    func swiftRoutesUnregisteredReceiver(_ receiverName: IPC.ReceiverName) -> Bool {
        GPUConnectionState.routesUnregisteredReceiver(receiverName)
    }

    // The children that are still C++ are routed by name here. The Swift receivers are routed by the receiver map, and
    // routesUnregisteredReceiver decides about the other names. The map-hit path takes no actor hop: only the miss, which
    // the connection takes on the main thread, asserts it.
    @cxx
    @implementation
    func dispatchMessage(_ connection: borrowing IPC.Connection, _ decoder: borrowing IPC.Decoder) -> Bool {
        let receiverName = decoder.messageReceiverName()
        switch receiverName {
        #if ENABLE_VIDEO
        case .RemoteMediaPlayerManagerProxy:
            self[.PlayerManager].didReceiveMessageFromWebProcess(connection, decoder)
            return true
        case .RemoteMediaPlayerProxy:
            self[.PlayerManager].didReceivePlayerMessage(connection, decoder)
            return true
        #endif
        #if ENABLE_VIDEO && WTF_PLATFORM_COCOA
        case .RemoteAudioVideoRendererProxyManager:
            self[.RendererManager].didReceiveMessage(connection, decoder)
            return true
        #endif
        case .RemoteSharedResourceCache:
            sharedResourceCache().get().didReceiveMessage(connection, decoder)
            return true
        #if ENABLE_IPC_TESTING_API
        case .IPCTester:
            m_ipcTester.get().didReceiveMessage(connection, decoder)
            return true
        #endif
        default:
            break
        }
        if dispatchThroughReceiverMap(connection, decoder) {
            return true
        }
        return MainActor.assumeIsolated {
            GPUConnectionState.routesUnregisteredReceiver(receiverName)
        }
    }

    // The GPU process doesn't exit under memory pressure on Cocoa.
    @cxx
    @implementation
    @MainActor
    func allowsExitUnderMemoryPressure() -> Bool {
        false
    }

    @cxx
    @implementation
    @MainActor
    func enableMediaPlaybackIfNecessary() {
        #if USE_AUDIO_SESSION
        guard WebCore.AudioSession.enableMediaPlayback() else {
            return
        }
        #endif
        #if ENABLE_ROUTING_ARBITRATION && HAVE_AVAUDIO_ROUTING_ARBITER
        swiftEnableRoutingArbitration()
        #endif
    }

    // The connection's client callback for a message the web process sent that failed to decode or was refused: it logs the
    // fault and terminates the web process.
    @cxx
    @implementation
    @MainActor
    func swiftDidReceiveInvalidMessage(_ messageName: IPC.MessageName) {
        let name = IPCCoding.WTFString.swiftString(WTF.String(IPC.description(messageName))) ?? ""
        let identifier = webProcessIdentifier().toUInt64()
        WebKit.LogChannel.IPC()
            .releaseLogFaultWithPayload(
                "Received an invalid message \(name) from WebContent process \(identifier), requesting for it to be terminated."
            ) {
                $0.error("Received an invalid message \(name) from WebContent process \(identifier), requesting for it to be terminated.")
            }
        terminateWebProcess(messageName)
    }

    // The capabilities the UI process gave this connection, else this process's own.
    @cxx
    @implementation
    static func swiftMediaCodecCapabilities(
        _ provided: WebKit.GPUConnectionToWebProcess.OptionalMediaCodecCapabilities
    )
        -> WebKit.GPUProcessMediaCodecCapabilities
    {
        if let provided = provided.value {
            return provided
        }
        var capabilities = WebKit.GPUProcessMediaCodecCapabilities()
        #if ENABLE_VP9
        capabilities.hasVP9HardwareDecoder = WebCore.vp9HardwareDecoderAvailableInProcess()
        #endif
        #if ENABLE_AV1
        capabilities.hasAV1HardwareDecoder = WebCore.av1HardwareDecoderAvailableInProcess()
        #endif
        #if WTF_PLATFORM_COCOA
        #if ENABLE_OPUS
        capabilities.hasOpusDecoder = WebCore.isOpusDecoderAvailable()
        #endif
        #if ENABLE_VORBIS
        capabilities.hasVorbisDecoder = WebCore.isVorbisDecoderAvailable()
        #endif
        #endif
        return capabilities
    }

    @cxx
    @implementation
    @MainActor
    func terminateWebProcess(_ invalidMessageName: IPC.MessageName) {
        process.terminateWebProcess(webProcessIdentifier(), invalidMessageName)
    }

    @cxx
    @implementation
    @MainActor
    func tryExitIfUnusedAndUnderMemoryPressure() {
        process.tryExitIfUnusedAndUnderMemoryPressure()
    }

    @cxx
    @implementation
    @MainActor
    func mediaCacheDirectory() -> WTF.String {
        gpuProcess().mediaCacheDirectory(sessionID())
    }

    #if ENABLE_LEGACY_ENCRYPTED_MEDIA || ENABLE_ENCRYPTED_MEDIA
    @cxx
    @implementation
    @MainActor
    func mediaKeysStorageDirectory() -> WTF.String {
        gpuProcess().mediaKeysStorageDirectory(sessionID())
    }
    #endif

    #if ENABLE_MEDIA_STREAM && WTF_PLATFORM_COCOA
    @MainActor
    func reapplyCaptureEnvironment(_ pageIdentifier: WebCore.PageIdentifier) {
        state.userMediaCaptureManager?.captureState.reapplyCaptureEnvironment(pageIdentifier.toUInt64())
    }

    static func isAudioSessionInterrupted() -> Bool {
        WebCore.AudioSession.singleton().isInterrupted()
    }
    #endif

    #if ENABLE_WEBGL
    @MainActor
    fileprivate func releaseGraphicsContextGL(_ identifier: UInt64, on connection: IPC.Connection) {
        do {
            try messageCheck { !isLockdownModeEnabled() }
        } catch {
            markMessageInvalid(error, on: connection)
            return
        }
        let owner: IPC.SwiftReceiverOwner? = state.graphicsContextGLOwners.removeValue(forKey: identifier)
        owner?.stopListeningForIPC()
        if state.graphicsContextGLOwners.isEmpty {
            process.tryExitIfUnusedAndUnderMemoryPressure()
        }
    }

    @cxx
    @implementation
    @MainActor
    func releaseGraphicsContextGLForTesting(_ identifier: WebKit.RemoteGraphicsContextGLIdentifier) {
        releaseGraphicsContextGL(identifier.toUInt64(), on: connection())
    }
    #endif

    #if ENABLE_WEBGL
    @cxx
    @implementation
    @MainActor
    func swiftShouldCreateGraphicsContextGL(
        _ identifier: UInt64,
        _ supportsDraftExtensions: Bool,
        _ renderingBackendIdentifier: UInt64
    ) -> Bool {
        do {
            try messageCheck { !isLockdownModeEnabled() }
            try messageCheck { !supportsDraftExtensions || sharedPreferencesForWebProcess().value?.webGLDraftExtensionsEnabled == true }
        } catch {
            markMessageInvalid(error, on: connection())
            return false
        }
        guard state.renderingBackends[renderingBackendIdentifier] != nil else {
            return false
        }
        guard state.graphicsContextGLOwners[identifier] == nil else {
            assertionFailure("The context has been added")
            return false
        }
        return true
    }
    #endif

    #if ENABLE_GPU_PROCESS_WEBGPU_SWIFT
    @cxx
    @implementation
    @MainActor
    func swiftShouldCreateGPU(_ identifier: UInt64, _ renderingBackendIdentifier: UInt64) -> Bool {
        do {
            try messageCheck { sharedPreferencesForWebProcess().value?.webGPUEnabled == true }
        } catch {
            markMessageInvalid(error, on: connection())
            return false
        }
        guard state.renderingBackends[renderingBackendIdentifier] != nil else {
            return false
        }
        guard state.gpuOwners[identifier] == nil else {
            assertionFailure("The GPU has been added")
            return false
        }
        return true
    }
    #endif

    // FIXME: using global identifiers (frameIdentifier) is not secure. Do not follow this pattern.
    @cxx
    @implementation
    @MainActor
    func abandonSnapshotFrame(_ snapshotIdentifier: WebKit.RemoteSnapshotIdentifier, _ frameIdentifier: WebCore.FrameIdentifier) {
        process.abandonSnapshotFrame(snapshotIdentifier, frameIdentifier)
    }

    @cxx
    @implementation
    @MainActor
    func failSnapshot(_ snapshotIdentifier: WebKit.RemoteSnapshotIdentifier) {
        process.failSnapshot(snapshotIdentifier)
    }

    @cxx
    @implementation
    @MainActor
    func releaseTransferredImageBuffer(_ identifier: WebCore.ImageBufferTransferIdentifier) {
        process.releaseTransferredImageBuffer(identifier)
    }

    #if ENABLE_MEDIA_STREAM && WTF_PLATFORM_COCOA
    @cxx
    @implementation
    @MainActor
    func startCapturingAudio() {
        let process = state.processIdentifier
        for (identifier, connection) in webProcessConnections.all {
            connection.state.audioMediaStreamTrackRendererInternalUnitManager?.setIsLastToCaptureAudio(identifier == process)
        }
    }
    #endif

    @cxx
    @implementation
    @MainActor
    func swiftSetNowPlayingInfo(_ nowPlayingInfo: WebCore.NowPlayingInfo, _ pageIdentifier: UInt64) {
        // The one copy: C++ lends the info, which the state keeps.
        var info = nowPlayingInfo
        // Content strips the artwork image from repeat pushes assuming the receiver cached it, so attach it here.
        if let previousInfo = state.nowPlayingInfos.removeValue(forKey: pageIdentifier) {
            Self.reuseNowPlayingArtworkImage(&info, previousInfo)
        }
        if nowPlayingArbiter.isActive(process: state.processIdentifier, page: pageIdentifier) {
            setIsNowPlayingManagerClient(true)
            setNowPlayingManagerInfo(info)
            updateSupportedRemoteCommands()
        }
        state.nowPlayingInfos[pageIdentifier] = consume info
    }

    @cxx
    @implementation
    @MainActor
    func updateSupportedRemoteCommands() {
        guard m_isNowPlayingManagerClient, let listener = state.remoteCommandListener else {
            return
        }
        setNowPlayingManagerRemoteCommands(listener.commands.reduce(0) { $0 | UInt32(1) << $1.rawValue }, listener.supportsSeeking)
    }

    @cxx
    @implementation
    @MainActor
    func clearNowPlayingInfo(_ forAllPages: Bool, _ pageIdentifier: UInt64) {
        if forAllPages {
            state.nowPlayingInfos.removeAll()
        } else {
            state.nowPlayingInfos[pageIdentifier] = nil
        }
    }

    @cxx
    @implementation
    @MainActor
    func becomeNowPlayingOwner(_ pageIdentifier: UInt64) {
        m_isNowPlayingManagerClient = true
        setIsNowPlayingManagerClient(true)
        if let index = state.nowPlayingInfos.index(forKey: pageIdentifier) {
            setNowPlayingManagerInfo(state.nowPlayingInfos.values[index])
        }
        updateSupportedRemoteCommands()
    }

    @cxx
    @implementation
    @MainActor
    func becomeRemoteCommandFallbackTarget() {
        m_isNowPlayingManagerClient = true
        setIsNowPlayingManagerClient(true)
        updateSupportedRemoteCommands()
    }

    @cxx
    @implementation
    @MainActor
    func resignNowPlayingManagerClient() {
        m_isNowPlayingManagerClient = false
        setIsNowPlayingManagerClient(false)
    }

    @cxx
    @implementation
    @MainActor
    func nowPlayingClientDidClose() {
        assert(m_isNowPlayingManagerClient)
        state.nowPlayingInfos.removeAll()
        // Resign here rather than leaving it to the election. This connection is still in the GPU process's connections
        // right now, but it is gone by the time the election from removeGPUConnectionToWebProcess runs, so a resign that
        // looks the connection up by process identifier would silently do nothing and leave a dead NowPlayingManager
        // client holding the system command listener.
        resignNowPlayingManagerClient()
        swiftNowPlayingClientDidClose()
    }

    @cxx
    @implementation
    @MainActor
    func updateSharedPreferencesForWebProcess(_ sharedPreferencesForWebProcess: WebKit.SharedPreferencesForWebProcess) {
        m_sharedPreferencesForWebProcess = sharedPreferencesForWebProcess
        #if USE_LIBWEBRTC && WTF_PLATFORM_COCOA
        if let libWebRTCCodecsProxy = m_libWebRTCCodecsProxy.get() {
            libWebRTCCodecsProxy.updateSharedPreferences(m_sharedPreferencesForWebProcess)
        }
        #endif
        #if WTF_PLATFORM_COCOA && ENABLE_MEDIA_STREAM
        if let sampleBufferDisplayLayers = m_sampleBufferDisplayLayers.get() {
            sampleBufferDisplayLayers.updateSharedPreferences(m_sharedPreferencesForWebProcess)
        }
        if let sampleBufferDisplayLayerManager = m_sampleBufferDisplayLayerManager.get() {
            sampleBufferDisplayLayerManager.updateSharedPreferences(m_sharedPreferencesForWebProcess)
        }
        #endif
        enableMediaPlaybackIfNecessary()
    }

    #if HAVE_AUDIT_TOKEN
    @cxx
    @implementation
    func presentingApplicationPID(_ pageIdentifier: WebCore.PageIdentifier) -> Int32 {
        if let auditToken = Optional(fromCxx: presentingApplicationAuditToken(pageIdentifier)) {
            return WTF.pidFromAuditToken(auditToken)
        }
        return 0
    }
    #endif

    @cxx
    @implementation
    @MainActor
    func didClose(_ connection: IPC.Connection) {
        MainActor.assertIsolated()
        if m_isNowPlayingManagerClient {
            nowPlayingClientDidClose()
        }
        #if ENABLE_ROUTING_ARBITRATION && HAVE_AVAUDIO_ROUTING_ARBITER
        swiftRoutingArbitrationProcessDidTerminate()
        #endif
        #if WTF_PLATFORM_COCOA && ENABLE_MEDIA_STREAM
        swiftCloseUserMediaCaptureManager()
        #endif
        #if ENABLE_VIDEO
        videoFrameObjectHeap().close()
        self[.PlayerManager].connectionToWebProcessClosed()
        #endif
        swiftCloseStreamReceivers()
        #if USE_GRAPHICS_LAYER_WC
        closeWCResources()
        #endif
        #if WTF_PLATFORM_COCOA && USE_LIBWEBRTC
        stopLibWebRTCCodecsProxy()
        #endif
        #if ENABLE_VIDEO && WTF_PLATFORM_COCOA
        if let rendererManager = audioVideoRendererProxyManager {
            rendererManager.connectionToWebProcessClosed()
        }
        #endif
        let gpuProcess = process
        gpuProcess.connectionToWebProcessClosed(connection)
        // May destroy |this|.
        gpuProcess.removeGPUConnectionToWebProcess(self)
    }

    #if WTF_PLATFORM_COCOA && USE_LIBWEBRTC
    @cxx
    @implementation
    func stopLibWebRTCCodecsProxy() {
        if !Bool(fromCxx: m_libWebRTCCodecsProxy) {
            return
        }
        m_libWebRTCCodecsProxy = WebKit.RefPtrLibWebRTCCodecsProxyMessageForwarder()
        connection().removeWorkQueueMessageReceiver(IPC.ReceiverName.LibWebRTCCodecsProxy, 0)
    }
    #endif

    #if ENABLE_MEDIA_STREAM
    @cxx
    @implementation
    @MainActor
    func updateCaptureOrigin(_ originData: WebCore.SecurityOriginData) {
        m_captureOrigin = originData.securityOrigin()
    }
    #endif

    #if ENABLE_EXTENSION_CAPABILITIES
    @cxx
    @implementation
    @MainActor
    func mediaPlaybackEnvironment(_ pageIdentifier: WebCore.PageIdentifier) -> WTF.String {
        state.mediaPlaybackEnvironments[pageIdentifier.toUInt64()] ?? WTF.String()
    }

    @cxx
    @implementation
    @MainActor
    func setMediaPlaybackEnvironment(_ pageIdentifier: WebCore.PageIdentifier, _ environment: WTF.String) {
        state.mediaPlaybackEnvironments[pageIdentifier.toUInt64()] = environment.isEmpty() ? nil : environment
    }

    @cxx
    @implementation
    @MainActor
    func displayCaptureEnvironment(_ pageIdentifier: WebCore.PageIdentifier) -> WTF.String {
        state.displayCaptureEnvironments[pageIdentifier.toUInt64()] ?? WTF.String()
    }

    @cxx
    @implementation
    @MainActor
    func setDisplayCaptureEnvironment(_ pageIdentifier: WebCore.PageIdentifier, _ environment: WTF.String) {
        state.displayCaptureEnvironments[pageIdentifier.toUInt64()] = environment.isEmpty() ? nil : environment
    }
    #endif
}
#endif // ENABLE_GPU_PROCESS_CORE_SWIFT

#if ENABLE_VIDEO
extension WebKit.GPUConnectionToWebProcess {
    // The connection's media player of the identifier, if it has one. On the main thread, which the players are on.
    func mediaPlayer(_ identifier: WebCore.MediaPlayerIdentifier) -> WebCore.MediaPlayer? {
        self[.PlayerManager].mediaPlayer(.init(identifier)).get()
    }
}
#endif

#endif // ENABLE_GPU_PROCESS
