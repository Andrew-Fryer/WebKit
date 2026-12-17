// Copyright (C) 2016-2020, 2026 Apple Inc. All rights reserved.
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

internal import WebCore_Private
internal import WebKit_Internal
internal import wtf

extension WebKit.RemoteWebInspectorUIProxy {
    @cxx
    @implementation
    func invalidate() {
        closeFrontendPageAndWindow()
    }

    @cxx
    @implementation
    func setDiagnosticLoggingAvailable(_ available: Bool) {
        sendRemoteFrontendMessage(available ? .SetDiagnosticLoggingAvailableTrue : .SetDiagnosticLoggingAvailableFalse)
    }

    @cxx
    @implementation
    func swiftFinishInitialize() {
        createFrontendPageAndWindow()
        sendRemoteInitializeAndLoad()
    }

    @cxx
    @implementation
    func closeFromBackend() {
        closeFrontendPageAndWindow()
    }

    @cxx
    @implementation
    func closeFromCrash() {
        // Behave as if the frontend just closed, so clients are informed the frontend is gone.
        frontendDidClose()
    }

    @cxx
    @implementation
    func show() {
        bringToFront()
    }

    @cxx
    @implementation
    func showConsole() {
        sendRemoteFrontendMessage(.ShowConsole)
    }

    @cxx
    @implementation
    func showResources() {
        sendRemoteFrontendMessage(.ShowResources)
    }

    @cxx
    @implementation
    func frontendLoaded() {
        notifyExtensionControllerFrontendLoaded()
    }

    @cxx
    @implementation
    func frontendDidClose() {
        let protectedSelf = self
        withExtendedLifetime(protectedSelf) {
            notifyClientCloseFromFrontend()
            closeFrontendPageAndWindow()
        }
    }

    @cxx
    @implementation
    func reopen() {
        assert(!m_backendCommandsURL.isEmpty())

        closeFrontendPageAndWindow()
        reopenWithStoredDebuggableInfo()
    }

    @cxx
    @implementation
    func resetState() {
        platformResetState()
    }

    @cxx
    @implementation
    func bringToFront() {
        platformBringToFront()
    }

    @cxx
    @implementation
    func setForcedAppearance(_ appearance: WebKit.RemoteWebInspectorUIProxy.InspectorAppearance) {
        platformSetForcedAppearance(appearance)
    }

    @cxx
    @implementation
    func startWindowDrag() {
        platformStartWindowDrag()
    }

    @cxx
    @implementation
    func setInspectorPageDeveloperExtrasEnabled(_ enabled: Bool) {
        setInspectorPageDeveloperExtrasEnabledOnPage(enabled)
    }

    @cxx
    @implementation
    func setPageAndTextZoomFactors(_ pageZoomFactor: Double, _ textZoomFactor: Double) {
        inspectorPage()?.setPageAndTextZoomFactors(pageZoomFactor, textZoomFactor)
    }

    @cxx
    @implementation
    func createFrontendPageAndWindow() {
        guard inspectorPage() == nil else {
            return
        }

        if createPlatformFrontendPageAndAssign() {
            registerFrontendMessageReceiver()
        }
    }

    @cxx
    @implementation
    func closeFrontendPageAndWindow() {
        guard inspectorPage() != nil else {
            return
        }

        unregisterFrontendMessageReceiver()
        platformCloseFrontendPageAndWindow()
    }
}
