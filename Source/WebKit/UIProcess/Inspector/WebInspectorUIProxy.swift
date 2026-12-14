// Copyright (C) 2010-2026 Apple Inc. All rights reserved.
// Portions Copyright (c) 2011 Motorola Mobility, Inc. All rights reserved.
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

extension WebKit.WebInspectorUIProxy {
    private func hasInspectedPage() -> Bool {
        inspectedPage() != nil
    }

    private func hasInspectorPage() -> Bool {
        inspectorPage() != nil
    }

    @cxx
    @implementation
    func inspectionLevel() -> UInt32 {
        WebKit.inspectorLevelForPage(inspectedPage())
    }

    @cxx
    @implementation
    func invalidate() {
        closeFrontendPageAndWindow()
        platformInvalidate()
        reset()
    }

    // MARK: - Public APIs

    @cxx
    @implementation
    func isFront() -> Bool {
        guard hasInspectedPage() else {
            return false
        }

        return platformIsFront()
    }

    @cxx
    @implementation
    func connect() {
        guard hasInspectedPage(), queryFlag(.DeveloperExtrasEnabled), !m_showMessageSent else {
            return
        }

        m_showMessageSent = true
        m_ignoreFirstBringToFront = true

        createFrontendPage()
        sendConnectMessages()
    }

    @cxx
    @implementation
    func show() {
        guard hasInspectedPage() else {
            return
        }

        if isConnected() {
            bringToFront()
            return
        }

        connect()

        // Don't ignore the first bringToFront so it opens the Inspector.
        m_ignoreFirstBringToFront = false
    }

    @cxx
    @implementation
    func hide() {
        guard hasInspectedPage() else {
            return
        }

        m_isVisible = false
        platformHide()
    }

    @cxx
    @implementation
    func close() {
        guard hasInspectedPage() else {
            return
        }

        sendBackendMessage(.Close)
        closeFrontendPageAndWindow()
    }

    @cxx
    @implementation
    func closeForCrash() {
        close()
        platformDidCloseForCrash()
    }

    @cxx
    @implementation
    func reopen() {
        guard hasInspectedPage() else {
            return
        }

        close()
        show()
    }

    @cxx
    @implementation
    func resetState() {
        assert(hasInspectedPage())
        assert(hasInspectorPage())
        guard hasInspectedPage(), hasInspectorPage() else {
            return
        }

        updatePreference(.DeleteAll)
        platformResetState()
    }

    @cxx
    @implementation
    func reset() {
        guard hasInspectedPage() else {
            return
        }

        unregisterBackendMessageReceiver()
        clearInspectedPage()
    }

    @cxx
    @implementation
    func updateForNewPageProcess(_ inspectedPage: WebKit.WebPageProxy) {
        assert(!hasInspectedPage())

        setInspectedPage(inspectedPage)
        registerBackendMessageReceiver(inspectedPage)

        if hasInspectorPage() {
            sendFrontendMessage(.UpdateConnection)
        }
    }

    @cxx
    @implementation
    func showConsole() {
        guard hasInspectedPage() else {
            return
        }

        show()
        sendBackendMessage(.ShowConsole)
    }

    @cxx
    @implementation
    func showResources() {
        guard hasInspectedPage() else {
            return
        }

        show()
        sendBackendMessage(.ShowResources)
    }

    @cxx
    @implementation
    func showMainResourceForFrame(_ frameID: WebCore.FrameIdentifier) {
        guard hasInspectedPage() else {
            return
        }

        show()

        // FIXME: move ShowMainResourceForFrame from WebInspectorBackend message interface to WebInspectorUI message interface.
        // This currently round-trips to the inspected page in order to convert frameID to a string identifier for the frontend.
        sendShowMainResourceForFrameIPC(frameID)
    }

    @cxx
    @implementation
    func attachBottom() {
        attach(.Bottom)
    }

    @cxx
    @implementation
    func attachRight() {
        attach(.Right)
    }

    @cxx
    @implementation
    func attachLeft() {
        attach(.Left)
    }

    private func sendAttachedSideFrontendMessage(_ side: WebKit.AttachmentSide) {
        switch side {
        case .Bottom:
            sendFrontendMessage(.AttachedBottom)
        case .Right:
            sendFrontendMessage(.AttachedRight)
        case .Left:
            sendFrontendMessage(.AttachedLeft)
        @unknown default:
            assertionFailure()
        }
    }

    @cxx
    @implementation
    func attach(_ side: WebKit.AttachmentSide) {
        assert(hasInspectorPage())
        guard hasInspectedPage(), hasInspectorPage(), m_isAttached || platformCanAttach(m_canAttach) else {
            return
        }

        m_isAttached = true
        m_attachmentSide = side

        updatePreference(.SetSide, UInt32(side.rawValue))
        if m_isVisible {
            updatePreference(.SetStartsAttachedTrue)
        }

        sendBackendMessage(.SetAttachedTrue)
        sendAttachedSideFrontendMessage(m_attachmentSide)

        platformAttach()
        dispatchDidChangeLocalInspectorAttachment()
    }

    @cxx
    @implementation
    func detach() {
        guard hasInspectedPage(), hasInspectorPage(), m_isAttached || !m_isVisible else {
            return
        }

        m_isAttached = false

        if m_isVisible {
            updatePreference(.SetStartsAttachedFalse)
        }

        sendBackendMessage(.SetAttachedFalse)
        sendFrontendMessage(.Detached)

        platformDetach()
        dispatchDidChangeLocalInspectorAttachment()
    }

    @cxx
    @implementation
    func setAttachedWindowHeight(_ height: UInt32) {
        assert(hasInspectorPage())
        guard hasInspectorPage() else {
            return
        }

        updatePreference(.SetAttachedHeight, height)
        platformSetAttachedWindowHeight(height)
    }

    @cxx
    @implementation
    func setAttachedWindowWidth(_ width: UInt32) {
        assert(hasInspectorPage())
        guard hasInspectorPage() else {
            return
        }

        updatePreference(.SetAttachedWidth, width)
        platformSetAttachedWindowWidth(width)
    }

    @cxx
    @implementation
    func startWindowDrag() {
        platformStartWindowDrag()
    }

    @cxx
    @implementation
    func togglePageProfiling() {
        guard hasInspectedPage() else {
            return
        }

        show()
        sendBackendMessage(m_isProfilingPage ? .StopPageProfiling : .StartPageProfiling)
    }

    @cxx
    @implementation
    func toggleElementSelection() {
        guard hasInspectedPage() else {
            return
        }

        if m_elementSelectionActive {
            m_ignoreElementSelectionChange = true
            sendBackendMessage(.StopElementSelection)
        } else {
            connect()
            sendBackendMessage(.StartElementSelection)
        }
    }

    @cxx
    @implementation
    static func swiftIsMainOrTestInspectorPage(_ urlProtocol: WTF.String, _ decodedURLPath: WTF.String) -> Bool {
        if urlMatchesCandidate(urlProtocol, decodedURLPath, inspectorPageURL()) {
            return true
        }

        // We might not have a Test URL in Production builds.
        let testPageURLString = inspectorTestPageURL()
        if testPageURLString.isNull() {
            return false
        }

        return urlMatchesCandidate(urlProtocol, decodedURLPath, testPageURLString)
    }

    // MARK: - Frontend Lifecycle

    @cxx
    @implementation
    func createFrontendPage() {
        guard !hasInspectorPage() else {
            return
        }

        guard createPlatformFrontendPageAndAssign() else {
            return
        }

        // Make sure the inspected page has a running WebProcess so we can inspect it.
        inspectedPage()?.launchInitialProcessIfNecessary()
        registerFrontendMessageReceiver()
    }

    @cxx
    @implementation
    func requestOpenLocalInspectorFrontend() {
        // Prevent a compromised malicious web page from opening Web Inspector at will.
        if !m_underTest && inspectionLevel() < 2 {
            return
        }

        openLocalInspectorFrontend()
    }

    @cxx
    @implementation
    func openLocalInspectorFrontend() {
        guard hasInspectedPage(), queryFlag(.DeveloperExtrasEnabled) else {
            return
        }

        if queryFlag(.HasLocalFrontend) {
            show()
            return
        }

        createFrontendPage()

        assert(hasInspectorPage())
        guard hasInspectorPage() else {
            return
        }

        sendEstablishConnection(inspectionLevel())

        assert(!m_isActiveFrontend)
        m_isActiveFrontend = true
        performControllerAction(.ConnectFrontend)

        if !m_underTest {
            // FIXME <https://webkit.org/b/283435>: Remove the webProcessCanAttach argument from platformCanAttach.
            // The value canAttach in the web process is no longer used or respected.
            let webProcessCanAttach = false
            m_canAttach = platformCanAttach(webProcessCanAttach)
            m_isAttached = shouldOpenAttached()
            m_attachmentSide = WebKit.AttachmentSide(rawValue: UInt8(truncatingIfNeeded: inspectorAttachmentSidePreference())) ?? .Bottom

            sendBackendMessage(m_isAttached ? .SetAttachedTrue : .SetAttachedFalse)
            if m_isAttached {
                sendAttachedSideFrontendMessage(m_attachmentSide)
            } else {
                sendFrontendMessage(.Detached)
            }

            sendFrontendMessage(m_canAttach ? .SetDockingUnavailableFalse : .SetDockingUnavailableTrue)
            dispatchDidChangeLocalInspectorAttachment()
        }

        // Notify clients when a local inspector attaches so that it may install delegates prior to the _WKInspector loading its frontend.
        notifyClientEvent(.WillOpen)

        // Bail out if the client closed the inspector from the delegate method.
        guard hasInspectorPage() else {
            return
        }

        loadInspectorPage(m_underTest)
    }

    @cxx
    @implementation
    func open() {
        guard !m_underTest, hasInspectorPage() else {
            return
        }

        m_isOpening = true
        defer {
            m_isOpening = false
        }

        m_isVisible = true
        sendFrontendMessage(.SetIsVisibleTrue)

        if m_isAttached && platformCanAttach(m_canAttach) {
            platformAttach()
        } else {
            m_isAttached = false
            platformCreateFrontendWindow()
        }

        platformBringToFront()
        dispatchDidChangeLocalInspectorAttachment()
    }

    @cxx
    @implementation
    func didClose() {
        closeFrontendPageAndWindow()
    }

    @cxx
    @implementation
    func closeFrontendPageAndWindow() {
        guard hasInspectorPage(), !m_closing else {
            return
        }

        // Guard against calls to close() made by the client while already closing.
        m_closing = true
        defer {
            m_closing = false
        }

        // Notify clients when a local inspector closes so it can clear _WKInspectorDelegate and perform other cleanup.
        notifyClientEvent(.WillClose)

        m_isVisible = false
        m_isProfilingPage = false
        m_showMessageSent = false
        m_ignoreFirstBringToFront = false

        unregisterFrontendMessageReceiver()

        if hasInspectedPage() && m_isActiveFrontend {
            performControllerAction(.DisconnectFrontend)
        }
        m_isActiveFrontend = false

        if m_isAttached {
            platformDetach()
        }

        finishExtensionControllerFrontendClose()

        // Null out m_inspectorPage after platformDetach(), so the views can be cleaned up correctly.
        clearInspectorPage()

        m_isAttached = false
        m_canAttach = false

        platformCloseFrontendPageAndWindow()
        dispatchDidChangeLocalInspectorAttachment()
    }

    // MARK: - IPC Message Handlers

    @cxx
    @implementation
    func frontendLoaded() {
        guard hasInspectedPage() else {
            return
        }

        notifyClientEvent(.FrontendLoaded)
        updateSiteIsolationDisablingAvailable()
    }

    @cxx
    @implementation
    func bringToFront() {
        // WebCore::InspectorFrontendClientLocal tells us to do this on load. We want to
        // ignore it once if we only wanted to connect. This allows the Inspector to later
        // request to be brought to the front when a breakpoint is hit or some other action.
        if m_ignoreFirstBringToFront {
            m_ignoreFirstBringToFront = false
            return
        }

        if m_isVisible {
            platformBringToFront()
        } else {
            open()
        }
    }

    @cxx
    @implementation
    func attachAvailabilityChanged(_ available: Bool) {
        let previousCanAttach = m_canAttach
        m_canAttach = m_isAttached || platformCanAttach(available)

        guard previousCanAttach != m_canAttach else {
            return
        }

        if hasInspectorPage() && !m_underTest {
            sendFrontendMessage(m_canAttach ? .SetDockingUnavailableFalse : .SetDockingUnavailableTrue)
        }

        platformAttachAvailabilityChanged(m_canAttach)
    }

    @cxx
    @implementation
    func setForcedAppearance(_ appearance: WebKit.WebInspectorUIProxy.InspectorAppearance) {
        platformSetForcedAppearance(appearance)
    }

    @cxx
    @implementation
    func requestDisableSiteIsolation() {
        // Ignore requests that the client didn't offer or that no longer apply, without treating them as invalid
        // messages: the frontend may have sent one before learning that the client or the preference changed.
        guard hasInspectedPage(), queryFlag(.SiteIsolationEnabled) else {
            return
        }

        notifyClientEvent(.RequestDisableSiteIsolation)
    }

    @cxx
    @implementation
    func setInspectorPageDeveloperExtrasEnabled(_ enabled: Bool) {
        updatePreference(enabled ? .SetInspectorPageDeveloperExtrasTrue : .SetInspectorPageDeveloperExtrasFalse)
    }

    @cxx
    @implementation
    func setPageAndTextZoomFactors(_ pageZoomFactor: Double, _ textZoomFactor: Double) {
        inspectorPage()?.setPageAndTextZoomFactors(pageZoomFactor, textZoomFactor)
    }

    @cxx
    @implementation
    func elementSelectionChanged(_ active: Bool) {
        m_elementSelectionActive = active

        if m_ignoreElementSelectionChange {
            m_ignoreElementSelectionChange = false
            if !m_isVisible {
                close()
            }
            return
        }

        if active {
            platformBringInspectedPageToFront()
        } else if isConnected() {
            bringToFront()
        }
    }

    @cxx
    @implementation
    func timelineRecordingChanged(_ active: Bool) {
        m_isProfilingPage = active
        performControllerAction(active ? .TimelineRecordingTrue : .TimelineRecordingFalse)
    }

    @cxx
    @implementation
    func showPaintRectsChanged(_ show: Bool) {
        // The main-frame process already drew its own paint rects; hand the toggle to the inspector
        // controller so its ProxyingPageAgent fans it out to the cross-origin subframe processes.
        performControllerAction(show ? .ShowPaintRectsTrue : .ShowPaintRectsFalse)
    }

    @cxx
    @implementation
    func swiftPageTargetEmulatedMediaChanged(_ processID: WebCore.ProcessIdentifier, _ media: WTF.String) {
        // Only a connected frontend sets emulated media on the page target. A relay that arrives without one would be
        // stored and sent to every process, including cross-site ones, when the next frontend connects.
        guard hasInspectedPage(), queryFlag(.HasFrontends) else {
            return
        }

        // The main-frame process sends this value, and it reaches other sites' processes, so a compromised renderer must
        // not choose it freely. Any media type other than the ones the Print Styles toggle and automation clients set is
        // relayed as a clear, so the other processes return to their real media; the main frame keeps the value it applied.
        // The frontend's own Page.setEmulatedMedia on the web-page target does not come from a renderer and is not filtered.
        let mediaString = media.description
        let relayedMedia = mediaString.isEmpty || mediaString == "screen" || mediaString == "print" ? media : WTF.String(fromUTF8: "")
        notifyControllerPageTargetEmulatedMediaChanged(relayedMedia, processID)
    }

    @cxx
    @implementation
    func updateSiteIsolationDisablingAvailable() {
        guard hasInspectorPage() else {
            return
        }

        sendSiteIsolationDisablingAvailableIPC(queryFlag(.ClientSupportsDisablingSiteIsolation))
    }

    @cxx
    @implementation
    func systemAppearanceDidChange() {
        guard hasInspectorPage() else {
            return
        }

        sendFrontendMessage(.SystemAppearanceDidChange)
    }

    @cxx
    @implementation
    func shouldOpenAttached() -> Bool {
        queryFlag(.StartsAttachedPreference) && canAttach()
    }

    @cxx
    @implementation
    func dispatchDidChangeLocalInspectorAttachment() {
        notifyClientEvent(.DidChangeLocalInspectorAttachment)
    }
}
