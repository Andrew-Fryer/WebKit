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

extension WebKit.WebGPU.RemoteDeviceProxy {
    @cxx
    @implementation
    public override func queue() -> WebGPU.RefQueue {
        WebGPU.RefQueue(m_queue.get())
    }

    @cxx
    @implementation
    public override func destroy() {
        // Destroying the device loses it.
        m_isLost = true
        _ = Messages.RemoteDevice.sendDestroy(streamClientConnection(), m_backing)
    }

    @cxx
    @implementation
    public override func createXRBinding() -> WebGPU.RefPtrXRBinding {
        let identifier = WebKit.WebGPUXRBindingIdentifier.generate()
        guard Messages.RemoteDevice.sendCreateXRBinding(streamClientConnection(), m_backing, identifier) == .NoError else {
            return WebGPU.RefPtrXRBinding()
        }

        return WebGPU.RefPtrXRBinding(
            WebKit.WebGPU.RemoteXRBindingProxy.create(self, identifier).get()
        )
    }

    #if WTF_PLATFORM_COCOA
    @cxx
    @implementation
    public override func importExternalTexture(_ descriptor: WebGPU.ExternalTextureDescriptor) -> WebGPU.RefPtrExternalTexture {
        // The Web Process cannot send a pixel buffer to the GPU process. RemoteGPUProxy sends the
        // WebCore source instead, through the overload that takes it.
        fatalError()
    }
    #endif

    #if WTF_PLATFORM_COCOA && ENABLE_VIDEO
    @cxx
    @implementation
    public func updateExternalTexture(
        _ externalTexture: borrowing WebGPU.ExternalTexture,
        _ mediaPlayerIdentifier: WebCore.MediaPlayerIdentifier
    ) {
        let convertedExternalTexture = WebKit.WebGPU.identifier(externalTexture)

        _ = Messages.RemoteDevice.sendUpdateExternalTexture(
            streamClientConnection(),
            m_backing,
            convertedExternalTexture,
            mediaPlayerIdentifier
        )
    }
    #endif

    @cxx
    @implementation
    public override func pushErrorScope(_ errorFilter: WebGPU.ErrorFilter) {
        _ = Messages.RemoteDevice.sendPushErrorScope(streamClientConnection(), m_backing, errorFilter)
    }

    @cxx
    @implementation
    public override func pauseAllErrorReporting(_ pause: Bool) {
        _ = Messages.RemoteDevice.sendPauseAllErrorReporting(streamClientConnection(), m_backing, pause)
    }

    @cxx
    @implementation
    public override func setLabel(_ label: WTF.String) {
        _ = Messages.RemoteDevice.sendSetLabel(streamClientConnection(), m_backing, label)
    }

    @cxx
    @implementation
    public override func isValid() -> Bool {
        // The Web Process cannot know. RemoteGPU::isValid() answers it for tests.
        fatalError()
    }
}

#endif
