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

// The members of GPUProcessConnection that are Swift. The class's SWIFT_PRIVATE_FILEID names this file, so its
// private fields are visible here and nowhere else in Swift.

#if ENABLE_GPU_PROCESS

import WebKit_Internal

@inline(never)
private func withProtectedSelf(_ protectedThis: consuming WebKit.GPUProcessConnection, _ body: () -> Void) {
    withExtendedLifetime(protectedThis) {
        body()
    }
}

extension WebKit.GPUProcessConnection {
    @cxx
    @implementation
    func dispatchMessage(_ connection: borrowing IPC.Connection, _ decoder: borrowing IPC.Decoder) -> Bool {
        let receiverName = decoder.messageReceiverName()
        switch receiverName {
        #if ENABLE_VIDEO
        case .MediaPlayerPrivateRemote:
            mediaPlayerManager().didReceivePlayerMessage(connection, decoder)
            return true
        #if WTF_PLATFORM_COCOA
        case .AudioVideoRendererRemoteMessageReceiver:
            WebKit.LogChannel.Media().releaseLog.error("The AudioVideoRendererRemoteMessageReceiver object has beed destroyed")
            return true
        #endif
        #endif
        #if WTF_PLATFORM_COCOA && ENABLE_MEDIA_STREAM
        case .UserMediaCaptureManager:
            userMediaCaptureManager().didReceiveMessageFromGPUProcess(connection, decoder)
            return true
        case .SampleBufferDisplayLayer:
            didReceiveSampleBufferDisplayLayerMessage(connection, decoder)
            return true
        #endif
        #if ENABLE_GPU_PROCESS_CDM_SWIFT
        case .RemoteCDMInstanceSession:
            cdmFactory().didReceiveSessionMessage(connection, decoder)
            return true
        #endif
        default:
            break
        }
        if dispatchThroughReceiverMap(connection, decoder) {
            return true
        }
        switch receiverName {
        #if USE_AUDIO_SESSION
        case .RemoteAudioSession:
            WebKit.LogChannel.Media().releaseLog.error("The RemoteAudioSession object has beed destroyed")
            return true
        #endif
        case .RemoteAudioHardwareListener:
            WebKit.LogChannel.Media().releaseLog.error("The RemoteAudioHardwareListener object has beed destroyed")
            return true
        case .RemoteRemoteCommandListener:
            WebKit.LogChannel.Media().releaseLog.error("The RemoteRemoteCommandListener object has beed destroyed")
            return true
        default:
            return false
        }
    }

    @cxx
    @implementation
    func didClose(_ connection: IPC.Connection) {
        closeConnection()
    }

    private func closeConnection() {
        withProtectedSelf(self) {
            WebKit.LogChannel.Process().releaseLog
                .error("\(self.logIdentifier().description, privacy: .public) - GPUProcessConnection::didClose")
            let webProcess = WebKit.WebProcess.singleton()
            assert(WTF.isMainRunLoop())
            if webProcess.existingGPUProcessConnection()?.identifier().toUInt64() != identifier().toUInt64() {
                return
            }
            invalidate()
            webProcess.gpuProcessConnectionClosed()
            notifyClientsOfClose()
        }
    }

    // The connection was closed from outside (the web process is shutting it down).
    @cxx
    @implementation
    func close() {
        closeConnection()
    }

    // Called on the connection's dispatcher, the main run loop, which Connection::invalidate requires.
    @cxx
    @implementation
    func invalidate() {
        unsafe self[.Stored].invalidate() // U5(main run loop): invalidate() runs on the main run loop, the connection's dispatcher
        m_hasInitialized = true
    }

    @cxx
    @implementation
    func didReceiveRemoteCommand(
        _ type: WebCore.PlatformMediaSessionRemoteControlCommandType,
        _ argument: WebCore.PlatformMediaSessionRemoteCommandArgument,
        _ targetSession: WebKit.OptionalMediaSessionIdentifier
    ) {
        #if ENABLE_VIDEO || ENABLE_WEB_AUDIO
        WebKit.WebProcess.singleton().didReceiveRemoteCommand(type, argument, targetSession)
        #endif
    }

    @cxx
    @implementation
    func didBecomeUnresponsive() {
        let webProcess = WebKit.WebProcess.singleton()
        // The call might have been posted asynchronously from another thread, to a connection already switched away.
        assert(WTF.isMainRunLoop())
        if webProcess.existingGPUProcessConnection()?.identifier().toUInt64() != identifier().toUInt64() {
            return
        }
        webProcess.gpuProcessConnectionDidBecomeUnresponsive()
    }

    #if HAVE_AUDIT_TOKEN
    @cxx
    @implementation
    func auditToken() -> WebKit.GPUProcessConnection.OptionalAuditToken {
        if !waitForDidInitialize() {
            return WebKit.GPUProcessConnection.OptionalAuditToken()
        }
        return m_auditToken
    }
    #endif

    @cxx
    @implementation
    func configureLoggingChannel(_ channelName: WTF.String, _ state: WTFLogChannelState, _ level: WTFLogLevel) {
        guard let ipcLevel = IPCTypes.WTFLogLevel(rawValue: level.rawValue) else {
            preconditionFailure("Every WTFLogLevel has an IPCTypes.WTFLogLevel")
        }
        WebKit.GPUConnectionToWebProcess.GPUConnectionToWebProcessMessages.configureLoggingChannel(
            on: self[.Stored],
            to: 0,
            channelName: IPCCoding.WTFString.swiftString(channelName),
            state: state,
            level: ipcLevel
        )
    }

    #if WTF_PLATFORM_COCOA && ENABLE_MEDIA_STREAM
    @cxx
    @implementation
    func resetAudioMediaStreamTrackRendererInternalUnit(_ identifier: WebKit.AudioMediaStreamTrackRendererInternalUnitIdentifier) {
        resetUnit(identifier)
    }

    // The manager is a C++ reference, which imports as a pointer. It is safe to call through: WebProcess::singleton() owns
    // the manager (a const unique_ptr) for the life of the process, and the call returns before anything else runs here.
    private func resetUnit(_ identifier: WebKit.AudioMediaStreamTrackRendererInternalUnitIdentifier) {
        #if compiler(>=6.2) && hasFeature(ImportUnsafeCxxMethodsAsAlwaysUnsafe)
        // owned by the process singleton
        unsafe WebKit.WebProcess.singleton().audioMediaStreamTrackRendererInternalUnitManager().pointee.reset(identifier)
        #else
        // owned by the process singleton
        unsafe WebKit.WebProcess.singleton().__audioMediaStreamTrackRendererInternalUnitManagerUnsafe().pointee.reset(identifier)
        #endif
    }
    #endif
}

#endif // ENABLE_GPU_PROCESS
