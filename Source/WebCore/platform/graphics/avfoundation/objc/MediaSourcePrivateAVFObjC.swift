// Copyright (C) 2013 Apple Inc. All rights reserved.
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
import WebCore_Private.Core.MediaSourcePrivateAVFObjC
import WebCore_Private.Core.MediaSourceSwiftTypes

// An entry of the source buffer lists, which hold no null.
private func nonNullSourceBuffer(_ sourceBuffer: WebCore.SourceBufferPrivate?) -> WebCore.SourceBufferPrivate {
    guard let sourceBuffer else {
        preconditionFailure("null source buffer")
    }
    return sourceBuffer
}

extension WebCore.MediaSourcePrivateAVFObjC {
    fileprivate func log(_ level: WTFLogLevel, _ method: Swift.String) {
        mediaSourceLogLine(self.logger(), self.logChannel(), level, "MediaSourcePrivateAVFObjC", self.logIdentifier(), method)
    }

    fileprivate func log(_ level: WTFLogLevel, _ method: Swift.String, _ message: @autoclosure () -> Swift.String) {
        mediaSourceLogLine(self.logger(), self.logChannel(), level, "MediaSourcePrivateAVFObjC", self.logIdentifier(), method, message)
    }

    @cxx
    @implementation
    override func willShutdown() {
        log(.Always, "willShutdown")

        guard let renderer = m_renderer.get().get() else {
            return
        }
        ensureOnDispatcherForSwift(
            .init(
                consuming:
                    .init {
                        renderer.shutdown()
                    }
            )
        )
    }

    @cxx
    @implementation
    override func removeSourceBuffer(_ sourceBuffer: WebCore.SourceBufferPrivate) {
        assert(dispatcherForSwift().isCurrent())
        if isSourceBufferWithSelectedVideoForSwift(sourceBuffer) {
            assignSourceBufferWithSelectedVideoForSwift(nil)
        }
        super.removeSourceBuffer(sourceBuffer)
    }

    @cxx
    @implementation
    override func notifyActiveSourceBuffersChanged() {
        callOnMainThreadWithPlayer(
            .init(
                consuming:
                    .init { player in
                        player.notifyActiveSourceBuffersChanged()
                    }
            )
        )
    }

    @cxx
    @implementation
    override func durationChanged(_ duration: WTF.MediaTime) {
        super.durationChanged(duration)
        callOnMainThreadWithPlayer(
            .init(
                consuming:
                    .init { player in
                        player.durationChanged()
                    }
            )
        )
    }

    @cxx
    @implementation
    func naturalSize() -> WebCore.FloatSize {
        assert(dispatcherForSwift().isCurrent())
        var result = WebCore.FloatSize()

        for sourceBuffer in activeSourceBuffersForSwift() {
            let buffer = nonNullSourceBuffer(sourceBuffer.get())
            result = result.expandedTo(Self.downcastSourceBufferForSwift(buffer).naturalSize())
        }

        return result
    }

    @cxx
    @implementation
    func hasSelectedVideoChanged(_ sourceBuffer: WebCore.SourceBufferPrivateAVFObjC) {
        assert(dispatcherForSwift().isCurrent())
        let hasSelectedVideo = sourceBuffer.hasSelectedVideo()
        let isSourceBufferWithSelectedVideo = isSourceBufferWithSelectedVideoForSwift(sourceBuffer)
        if isSourceBufferWithSelectedVideo && !hasSelectedVideo {
            setSourceBufferWithSelectedVideo(nil)
        } else if !isSourceBufferWithSelectedVideo && hasSelectedVideo {
            setSourceBufferWithSelectedVideo(sourceBuffer)
        }
    }

    @cxx
    @implementation
    func flushAndReenqueueActiveVideoSourceBuffers() {
        let weakThis = weakThisForSwift()
        ensureOnDispatcherForSwift(
            .init(
                consuming:
                    .init {
                        guard let protectedThis = weakThis.get().get() else {
                            return
                        }
                        assert(protectedThis.dispatcherForSwift().isCurrent())
                        for sourceBuffer in protectedThis.activeSourceBuffersForSwift() {
                            let buffer = nonNullSourceBuffer(sourceBuffer.get())
                            Self.downcastSourceBufferForSwift(buffer).flushAndReenqueueVideo()
                        }
                    }
            )
        )
    }

    #if ENABLE_ENCRYPTED_MEDIA
    @cxx
    @implementation
    func waitingForKey() -> Bool {
        for sourceBuffer in sourceBuffersForSwift() {
            let buffer = nonNullSourceBuffer(sourceBuffer.get())
            if buffer.waitingForKey() {
                return true
            }
        }
        return false
    }
    #endif

    @cxx
    @implementation
    func setSourceBufferWithSelectedVideo(_ sourceBuffer: WebCore.SourceBufferPrivateAVFObjC?) {
        assert(dispatcherForSwift().isCurrent())
        if let sourceBufferWithSelectedVideo = m_sourceBufferWithSelectedVideo.get().get() {
            sourceBufferWithSelectedVideo.setVideoRenderer(false)
        }

        assignSourceBufferWithSelectedVideoForSwift(sourceBuffer)

        if let sourceBuffer {
            sourceBuffer.setVideoRenderer(true)
        }
    }

    @cxx
    @implementation
    func failedToCreateRenderer(_ type: WebCore.MediaSourcePrivateClient.RendererType) {
        if let client = client().get() {
            client.failedToCreateRenderer(type)
        }
    }

    @cxx
    @implementation
    func needsVideoLayer() -> Bool {
        assert(WTF.isMainThread())
        for sourceBuffer in sourceBuffersForSwift() {
            let buffer = nonNullSourceBuffer(sourceBuffer.get())
            if Self.downcastSourceBufferForSwift(buffer).needsVideoLayer() {
                return true
            }
        }
        return false
    }

    @cxx
    @implementation
    func platformPlayer() -> WebCore.MediaSourcePlayerRefPtr {
        assert(WTF.isMainThread())
        return .init(m_player.get())
    }

    @cxx
    @implementation
    override func platformCurrentTime() -> WTF.MediaTime {
        m_renderer.get().get()?.currentTime() ?? WTF.MediaTime.zero
    }

    @cxx
    @implementation
    override func timeIsProgressing() -> Bool {
        m_renderer.get().get()?.timeIsProgressing() ?? false
    }

    @cxx
    @implementation
    func callOnMainThreadWithPlayer(_ callback: WebCore.MediaSourcePlayerTaskArgument) {
        let weakThis = weakThisForSwift()
        WTF.ensureOnMainThread(
            consuming:
                WTF.VoidFunction {
                    guard let protectedThis = weakThis.get().get() else {
                        return
                    }
                    if let player = protectedThis.platformPlayer().get() {
                        callback.take()(player)
                    }
                }
        )
    }
}

#endif // ENABLE_MEDIA_SOURCE
