// Copyright (C) 2025-2026 Apple Inc. All rights reserved.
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

#if ENABLE_VIDEO || ENABLE_WEB_AUDIO

internal import Synchronization
internal import WebCore_Private
internal import WebKit_Internal

private struct AudioCapturePageKey: Hashable, Sendable {
    let pageID: UInt64
    let processID: UInt64
}

private let audioCaptureSourceCounts = Mutex<[AudioCapturePageKey: UInt64]>([:])

extension WebKit.RemoteMediaSessionManagerProxy {
    private func findAndUpdateSessionProxy(
        _ processIdentifier: WebCore.ProcessIdentifier,
        _ state: borrowing WebKit.RemoteMediaSessionState
    ) -> WebKit.RemoteMediaSessionProxy? {
        guard let session = lookupSessionProxy(processIdentifier, state.sessionIdentifier) else {
            return nil
        }

        session.updateState(state)
        return session
    }

    @cxx
    @implementation
    func addMediaSession(
        _ connection: IPC.Connection,
        _ state: WebKit.RemoteMediaSessionState
    ) {
        var state = state
        let process = WebKit.WebProcessProxy.fromConnection(connection).get()
        let processIdentifier = process.coreProcessIdentifier()
        let sessionIdentifier = state.sessionIdentifier

        let session: WebKit.RemoteMediaSessionProxy
        if let existing = lookupSessionProxy(processIdentifier, sessionIdentifier) {
            session = existing
            session.updateState(state)
        } else {
            let created = WebKit.RemoteMediaSessionProxy.create(&state, process).get()
            if updateSessionProxy(processIdentifier, sessionIdentifier, created) {
                session = created
            } else if let raced = lookupSessionProxy(processIdentifier, sessionIdentifier) {
                session = raced
                session.updateState(state)
            } else {
                session = created
            }
        }

        super.addSession(session)
        updateNowPlayingFallbackSession()
    }

    @cxx
    @implementation
    func removeMediaSession(
        _ connection: IPC.Connection,
        _ state: WebKit.RemoteMediaSessionState
    ) {
        let processIdentifier = WebKit.WebProcessProxy.fromConnection(connection).get().coreProcessIdentifier()
        if let session = findAndUpdateSessionProxy(processIdentifier, state) {
            removeSession(session)
        }

        _ = updateSessionProxy(processIdentifier, state.sessionIdentifier, nil)
        updateNowPlayingFallbackSession()
    }

    @cxx
    @implementation
    func webProcessWillShutDown(_ processIdentifier: WebCore.ProcessIdentifier) {
        let rawProcessID: UInt64 = numericCast(processIdentifier.toUInt64())
        var staleSessions: [WebKit.RemoteMediaSessionProxy] = []
        while let session = takeNextSessionProxyForProcess(processIdentifier).get() {
            staleSessions.append(session)
        }

        for session in staleSessions {
            removeSession(session)
        }
        updateNowPlayingFallbackSession()

        // Audio-capture-source counts (getUserMedia) are tracked per page outside sessionProxies, so drop
        // this process's entries too; otherwise countActiveAudioCaptureSources() stays inflated and the audio
        // session keeps a record category on behalf of a process that's gone. Re-derive state if anything changed.
        let removedAny = audioCaptureSourceCounts.withLock { counts -> Bool in
            let previousCount = counts.count
            counts = counts.filter { $0.key.processID != rawProcessID }
            return counts.count != previousCount
        }
        if removedAny {
            updateSessionState()
        }
    }

    @cxx
    @implementation
    func setCurrentMediaSession(
        _ connection: IPC.Connection,
        _ state: WebKit.RemoteMediaSessionState
    ) {
        let processIdentifier = WebKit.WebProcessProxy.fromConnection(connection).get().coreProcessIdentifier()
        if let session = findAndUpdateSessionProxy(processIdentifier, state) {
            setCurrentSession(session)
        }
    }

    private func refreshSessionStates(
        _ connection: IPC.Connection,
        _ sessions: borrowing WebKit.RemoteMediaSessionStateVector
    ) {
        let processIdentifier = WebKit.WebProcessProxy.fromConnection(connection).get().coreProcessIdentifier()
        for index in 0..<sessions.size() {
            let state = sessions[index]
            if let session = lookupSessionProxy(processIdentifier, state.sessionIdentifier) {
                session.updateState(state)
            }
        }
    }

    @cxx
    @implementation
    func updateMediaSessionStates(
        _ connection: IPC.Connection,
        _ pageIdentifier: WebCore.PageIdentifier,
        _ sessions: WebKit.RemoteMediaSessionStateVector,
        _ audioCaptureSourceCount: UInt64
    ) {
        refreshSessionStates(connection, sessions)

        let processIdentifier = WebKit.WebProcessProxy.fromConnection(connection).get().coreProcessIdentifier()
        let key = AudioCapturePageKey(
            pageID: numericCast(pageIdentifier.toUInt64()),
            processID: numericCast(processIdentifier.toUInt64())
        )
        audioCaptureSourceCounts.withLock { counts in
            if audioCaptureSourceCount == 0 {
                counts.removeValue(forKey: key)
            } else {
                counts[key] = audioCaptureSourceCount
            }
        }

        updateNowPlayingFallbackSession()
    }

    @cxx
    @implementation
    override func countActiveAudioCaptureSources() -> Int32 {
        // Unsigned sum wraps on overflow and narrows to a 32-bit signed integer.
        let total = audioCaptureSourceCounts.withLock { counts in
            counts.values.reduce(UInt64(0)) { partial, count in
                partial &+ count
            }
        }
        return Int32(truncatingIfNeeded: total)
    }

    @cxx
    @implementation
    func mediaSessionStateChanged(
        _ connection: IPC.Connection,
        _ state: WebKit.RemoteMediaSessionState
    ) {
        let processIdentifier = WebKit.WebProcessProxy.fromConnection(connection).get().coreProcessIdentifier()
        _ = findAndUpdateSessionProxy(processIdentifier, state)
        updateNowPlayingFallbackSession()
    }

    @cxx
    @implementation
    func addMediaSessionRestriction(
        _ type: WebCore.PlatformMediaSessionMediaType,
        _ restrictions: WebCore.MediaSessionRestrictions
    ) {
        super.addRestriction(type, restrictions)
    }

    @cxx
    @implementation
    func removeMediaSessionRestriction(
        _ type: WebCore.PlatformMediaSessionMediaType,
        _ restrictions: WebCore.MediaSessionRestrictions
    ) {
        super.removeRestriction(type, restrictions)
    }

    @cxx
    @implementation
    func resetMediaSessionRestrictions() {
        super.resetRestrictions()
    }

    @cxx
    @implementation
    func mediaSessionWillBeginPlayback(
        _ connection: IPC.Connection,
        _ state: WebKit.RemoteMediaSessionState
    ) {
        // The content process decided whether playback may begin; this runs the part that needs every
        // process's sessions: making this one current, and the concurrent playback restriction.
        let processIdentifier = WebKit.WebProcessProxy.fromConnection(connection).get().coreProcessIdentifier()
        if let session = findAndUpdateSessionProxy(processIdentifier, state) {
            invokeSessionWillBeginPlayback(session)
        }
    }

    @cxx
    @implementation
    func enforceConcurrentPlaybackRestriction(
        _ connection: IPC.Connection,
        _ state: WebKit.RemoteMediaSessionState
    ) {
        let processIdentifier = WebKit.WebProcessProxy.fromConnection(connection).get().coreProcessIdentifier()
        if let session = findAndUpdateSessionProxy(processIdentifier, state) {
            super.enforceConcurrentPlaybackRestriction(session)
        }
    }
}

#endif
