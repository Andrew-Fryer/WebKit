// swift-format-ignore-file: AllPublicDeclarationsHaveDocumentation
// Copyright (C) 2021-2026 Apple Inc. All rights reserved.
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

#if ENABLE_GPU_PROCESS && ENABLE_GPU_PROCESS_WEBGPU_SWIFT

internal import CxxStdlib
internal import WebKit_Internal
internal import WebCore_Private
internal import WebGPU_Private
internal import wtf

extension WebKit.WebGPU.RemoteQueueProxy {
    @cxx
    @implementation
    public override func submit(_ commandBuffers: WebGPU.VectorRefCommandBuffer) {
        sendSubmit(commandBuffers)
    }

    #if WTF_PLATFORM_COCOA
    @cxx
    @implementation
    public override func copyExternalImageToTexture(
        _ source: WebGPU.ImageCopyExternalImage,
        _ destination: WebGPU.ImageCopyTextureTagged,
        _ copySize: WebGPU.Extent3D
    ) {
        // The Web Process cannot name an IOSurface or a pixel buffer to the GPU process. RemoteGPUProxy
        // sends the WebCore source instead, through the overload that takes it.
        fatalError()
    }
    #endif

    @cxx
    @implementation
    public func copyExternalImageToTexture(
        _ source: WebCore.WebGPUExternalImageSource,
        _ destination: WebCore.WebGPUImageCopyTextureTagged,
        _ copySize: WebGPU.Extent3D
    ) {
        #if WTF_PLATFORM_COCOA && ENABLE_VIDEO
        if source.videoSource.hasValue {
            copyExternalImageFromVideoFrameToTexture(source, destination, copySize)
            return
        }
        #endif

        // The GPU process resolves the source by identifier through its RemoteRenderingBackend, so make
        // sure every drawing command recorded against the source buffer has been submitted first.
        if let sourceImageBuffer = source.imageBuffer.get() {
            sourceImageBuffer.flushDrawingContext()
        }

        let convertedSource = Optional(fromCxx: WebKit.WebGPU.serialize(source))
        assert(convertedSource != nil)
        let convertedDestination = Optional(fromCxx: WebKit.WebGPU.serialize(destination))
        assert(convertedDestination != nil)
        guard let convertedSource, let convertedDestination else {
            return
        }

        // Sent synchronously, because the source is identified rather than referenced: releasing it, or
        // drawing into it again, travels on the RemoteRenderingBackend's stream, which is not ordered
        // against this one. Blocking until the GPU process has resolved the identifier and encoded the
        // copy is what keeps `source.imageBuffer` from being released, or overwritten, too early.
        _ = Messages.RemoteQueue.sendCopyExternalImageToTexture(
            streamClientConnection(),
            m_backing,
            convertedSource,
            convertedDestination,
            copySize
        )
    }

    #if WTF_PLATFORM_COCOA && ENABLE_VIDEO
    @cxx
    @implementation
    public func copyExternalImageFromVideoFrameToTexture(
        _ source: WebCore.WebGPUExternalImageSource,
        _ destination: WebCore.WebGPUImageCopyTextureTagged,
        _ copySize: WebGPU.Extent3D
    ) {
        let convertedSource = Optional(fromCxx: WebKit.WebGPU.serializeVideoSource(source))
        assert(convertedSource != nil)
        let convertedDestination = Optional(fromCxx: WebKit.WebGPU.serialize(destination))
        assert(convertedDestination != nil)
        guard let convertedSource, let convertedDestination else {
            return
        }

        // A frame with no media player behind it - every WebCodecs frame, and a media element whose
        // player has not been given an identifier - has to be shipped across itself, the same way
        // RemoteDeviceProxy ships one for an external texture.
        let sharedFrame = if convertedSource.mediaIdentifier.hasValue { convertedSource.sharedFrame } else { writeSharedVideoFrame(source) }
        if !convertedSource.mediaIdentifier.hasValue && !sharedFrame.hasValue {
            return
        }

        // Sent asynchronously, unlike the ImageBuffer copy above: the frame either travels with the
        // message or is named by a media player the GPU process resolves for itself, so there is no
        // identifier on another stream whose lifetime this call has to hold open.
        _ = Messages.RemoteQueue.sendCopyExternalImageFromVideoFrameToTexture(
            streamClientConnection(),
            m_backing,
            convertedSource.origin,
            convertedSource.flipY,
            convertedSource.mediaIdentifier,
            convertedSource.sourceSize,
            consume sharedFrame,
            convertedDestination,
            copySize
        )
    }
    #endif

    @cxx
    @implementation
    public func getNativeImage(_ videoFrame: WebCore.VideoFrame) -> WebCore.RefPtrNativeImage {
        var nativeImage: WebCore.NativeImage? = nil
        #if ENABLE_VIDEO && WTF_PLATFORM_COCOA && ENABLE_WEB_CODECS
        // swift-format-ignore: NeverForceUnwrap
        let videoFrameHeap = m_videoFrameObjectHeapProxy.get()!
        WTF.callOnMainRunLoopAndWait(
            consuming: .init({
                // FIXME: WebGPU uploads the native image as is, so the rotation has to be applied in GPU process. Apply the rotation when drawing instead.
                nativeImage = videoFrameHeap.getNativeImage(videoFrame, .Yes).get()
            })
        )
        #endif
        return WebCore.RefPtrNativeImage(nativeImage)
    }

    @cxx
    @implementation
    public override func setLabel(_ label: WTF.String) {
        _ = Messages.RemoteQueue.sendSetLabel(streamClientConnection(), m_backing, label)
    }

    @cxx
    @implementation
    public override func isValid() -> Bool {
        // The Web Process cannot know. RemoteGPU::isValid() answers it for tests.
        fatalError()
    }
}

#endif
