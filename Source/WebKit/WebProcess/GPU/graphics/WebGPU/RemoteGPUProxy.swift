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

extension WebKit.RemoteGPUProxy {
    @cxx
    @implementation
    public func didClose(_ connection: IPC.Connection) {
        assert(m_streamConnection.get() != nil)
        gpuProcessConnectionDidClose()
    }

    @cxx
    @implementation
    public func isCurrent() -> Bool {
        guard let dispatcher = m_dispatcher.get().get() else {
            return false
        }
        return dispatcher.isCurrent()
    }

    @cxx
    @implementation
    public func wasCreated(_ didSucceed: Bool) {
        assert(!m_didInitialize)
        m_didInitialize = true
        if !didSucceed {
            abandonGPUProcess()
        }
    }

    @cxx
    @implementation
    public func createPresentationContext(_ descriptor: WebCore.WebGPUPresentationContextDescriptor) -> WebGPU.RefPtrPresentationContext {
        // FIXME: Should we be consulting m_lost?
        guard let convertedDescriptor = WebKit.WebGPU.serialize(descriptor).value else {
            return WebGPU.RefPtrPresentationContext()
        }

        let identifier = WebKit.WebGPUPresentationContextIdentifier.generate()
        guard
            Messages.RemoteGPU.sendCreatePresentationContext(streamClientConnection(), m_backing, convertedDescriptor, identifier)
                == .NoError
        else {
            return WebGPU.RefPtrPresentationContext()
        }

        return WebGPU.RefPtrPresentationContext(
            WebKit.WebGPU.RemotePresentationContextProxy.create(self, identifier).get()
        )
    }

    @cxx
    @implementation
    public func createCompositorIntegration() -> WebCore.RefPtrWebGPUCompositorIntegration {
        // FIXME: Should we be consulting m_lost?
        let identifier = WebKit.WebGPUCompositorIntegrationIdentifier.generate()
        guard Messages.RemoteGPU.sendCreateCompositorIntegration(streamClientConnection(), m_backing, identifier) == .NoError else {
            return WebCore.RefPtrWebGPUCompositorIntegration()
        }

        return WebCore.RefPtrWebGPUCompositorIntegration(
            WebKit.WebGPU.RemoteCompositorIntegrationProxy.create(self, identifier).get()
        )
    }

    @cxx
    @implementation
    public func copyExternalImageToTexture(
        _ queue: WebGPU.Queue,
        _ source: WebCore.WebGPUExternalImageSource,
        _ destination: WebCore.WebGPUImageCopyTextureTagged,
        _ copySize: WebGPU.Extent3D
    ) {
        // Every WebGPU::Queue in the Web Process is a RemoteQueueProxy.
        WebKit.WebGPU.RemoteQueueProxy.from(queue).copyExternalImageToTexture(source, destination, copySize)
    }

    @cxx
    @implementation
    public func nativeImage(_ queue: WebGPU.Queue, _ videoFrame: WebCore.VideoFrame) -> WebCore.RefPtrNativeImage {
        WebKit.WebGPU.RemoteQueueProxy.from(queue).getNativeImage(videoFrame)
    }

    @cxx
    @implementation
    public func importExternalTexture(
        _ device: WebGPU.Device,
        _ descriptor: WebCore.WebGPUExternalTextureDescriptor
    ) -> WebGPU.RefPtrExternalTexture {
        // Every WebGPU::Device in the Web Process is a RemoteDeviceProxy.
        WebKit.WebGPU.RemoteDeviceProxy.from(device).importExternalTexture(descriptor)
    }

    #if WTF_PLATFORM_COCOA && ENABLE_VIDEO
    @cxx
    @implementation
    public func updateExternalTexture(
        _ device: WebGPU.Device,
        _ externalTexture: borrowing WebGPU.ExternalTexture,
        _ mediaPlayerIdentifier: WebCore.MediaPlayerIdentifier
    ) {
        WebKit.WebGPU.RemoteDeviceProxy.from(device).updateExternalTexture(externalTexture, mediaPlayerIdentifier)
    }
    #endif
}

#endif
