// Copyright (C) 2018-2026 Apple Inc. All rights reserved.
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

internal import WebCore_Private
internal import WebKit_Internal
internal import wtf

@_expose(Cxx)
final class WebPageInspectorControllerSwiftState {
    private let page: WebKit.WeakPtrWebPageProxy
    private var debuggerPauseCoordinator: DebuggerPauseCoordinatorSwiftState?
    private var didCreateLazyAgents = false
    private var isMainFrameNavigatingState = false
    private var isTimelineRecording = false

    @used
    init(_ page: WebKit.WebPageProxy) {
        self.page = WebKit.CxxInteropSupport.makeWeakPtr(page)
    }

    deinit {
        debuggerPauseCoordinator?.destroy()
    }

    @used
    func initController() {
        guard let page = page.get() else {
            return
        }

        let pageTargetID = WebKit.pageInspectorTargetToID(page.webPageIDInMainFrameProcess())
        _ = WebKit.WebPageInspectorControllerSupport.targetOp(page, 4, pageTargetID)
    }

    @used
    func pageClosed() {
        guard let page = page.get() else {
            return
        }

        debuggerPauseCoordinator?.destroy()
        debuggerPauseCoordinator = nil
        WebKit.WebPageInspectorControllerSupport.runAction(page, 6, false)
        disconnectAllFrontends()
        WebKit.WebPageInspectorControllerSupport.runAction(page, 4, false)
    }

    @used
    func createLazyAgents() {
        guard !didCreateLazyAgents, let page = page.get() else {
            return
        }

        didCreateLazyAgents = true
        WebKit.WebPageInspectorControllerSupport.runAction(
            page,
            0,
            WebKit.WebPageInspectorControllerSupport.query(page, 4) != 0
        )
    }

    @used
    func willConnectFrontend() -> Bool {
        createLazyAgents()
        guard let page = page.get() else {
            return false
        }

        return WebKit.WebPageInspectorControllerSupport.query(page, 1) == 0
    }

    @used
    func didConnectFrontend(_ connectingFirstFrontend: Bool) {
        guard let page = page.get() else {
            return
        }

        if connectingFirstFrontend {
            WebKit.WebPageInspectorControllerSupport.runAction(page, 1, false)
        }

        // FIXME: A frontend that connects while a debugger pause session is open does not learn about it until the session changes.
        page.didChangeInspectorFrontendCount(WebKit.WebPageInspectorControllerSupport.query(page, 2))

        if WebKit.WebPageInspectorControllerSupport.query(page, 0) != 0 {
            WebKit.WebPageInspectorControllerSupport.runAction(page, 5, false)
        }
    }

    @used
    func didDisconnectFrontend() {
        guard let page = page.get() else {
            return
        }

        let disconnectingLastFrontend = WebKit.WebPageInspectorControllerSupport.query(page, 1) == 0
        if disconnectingLastFrontend {
            WebKit.WebPageInspectorControllerSupport.runAction(page, 2, true)
        }

        page.didChangeInspectorFrontendCount(WebKit.WebPageInspectorControllerSupport.query(page, 2))
        if disconnectingLastFrontend {
            debuggerPauseCoordinator?.closeSession()
            WebKit.WebPageInspectorControllerSupport.runAction(page, 5, false)
        }
    }

    @used
    func disconnectAllFrontends() {
        // FIXME: Handle a local inspector client.
        guard let page = page.get(), WebKit.WebPageInspectorControllerSupport.query(page, 1) != 0 else {
            return
        }

        // Notify agents first, since they may need to use InspectorBackendClient.
        WebKit.WebPageInspectorControllerSupport.runAction(page, 2, false)

        // Disconnect any remaining remote frontends.
        WebKit.WebPageInspectorControllerSupport.runAction(page, 3, false)

        page.didChangeInspectorFrontendCount(WebKit.WebPageInspectorControllerSupport.query(page, 2))
        debuggerPauseCoordinator?.closeSession()
        WebKit.WebPageInspectorControllerSupport.runAction(page, 5, false)
    }

    @used
    func debuggerPauseSessionDidChange(
        _ sessionID: WebCore.DebuggerPauseSessionIdentifier,
        _ isPaused: Bool,
        _ stoppingTargetIDs: WebKit.WebPageInspectorControllerSupport.StringVector
    ) {
        guard let page = page.get() else {
            return
        }

        let sessionIDString = WTF.String(fromUTF8: Swift.String(sessionID.toUInt64()))
        WebKit.WebPageInspectorControllerSupport.notifyTargetAgentDebuggerPauseSessionChanged(
            page,
            sessionIDString,
            isPaused,
            stoppingTargetIDs
        )
    }

    @used
    func sendMessageToInspectorFrontend(_ targetID: WTF.String, _ message: WTF.String) {
        guard let page = page.get(), !targetID.isNull(), !targetID.isHashTableDeletedValue() else {
            return
        }

        if !WebKit.WebPageInspectorControllerSupport.targetOp(page, 0, targetID) {
            // FIXME <https://webkit.org/b/308182>: This assertion is currently relaxed under site isolation.
            // More fine-tuning is needed around reporting provisional frame targets' destruction.
            if shouldManageFrameTargets() {
                return
            }

            assertionFailure("Sending a message from an untracked target to the frontend.")
        }

        WebKit.WebPageInspectorControllerSupport.sendTargetMessageToFrontend(page, targetID, message)
    }

    @used
    func shouldPauseLoadingForPage(
        _ webPageID: WebCore.PageIdentifier,
        _ mainFrameID: WebCore.FrameIdentifier,
        _ processID: WebCore.ProcessIdentifier
    ) -> Bool {
        guard let page = page.get(), WebKit.WebPageInspectorControllerSupport.query(page, 1) != 0 else {
            return false
        }

        let targetID = targetIDForProvisionalPage(webPageID, mainFrameID, processID)
        return WebKit.WebPageInspectorControllerSupport.targetOp(page, 1, targetID)
    }

    @used
    func targetIDForProvisionalPage(
        _ webPageID: WebCore.PageIdentifier,
        _ mainFrameID: WebCore.FrameIdentifier,
        _ processID: WebCore.ProcessIdentifier
    ) -> WTF.String {
        if !shouldManageFrameTargets() {
            return WebKit.pageInspectorTargetToID(webPageID)
        }
        return WebKit.frameInspectorTargetToID(mainFrameID, processID)
    }

    @used
    func shouldPauseLoadingForFrame(
        _ frameID: WebCore.FrameIdentifier,
        _ processID: WebCore.ProcessIdentifier
    ) -> Bool {
        guard shouldManageFrameTargets(),
            let page = page.get(),
            WebKit.WebPageInspectorControllerSupport.query(page, 1) != 0
        else {
            return false
        }

        let targetID = WebKit.frameInspectorTargetToID(frameID, processID)
        return WebKit.WebPageInspectorControllerSupport.targetOp(page, 1, targetID)
    }

    @used
    func targetIDForProvisionalFrame(
        _ frameID: WebCore.FrameIdentifier,
        _ processID: WebCore.ProcessIdentifier
    ) -> WTF.String {
        assert(shouldManageFrameTargets())
        return WebKit.frameInspectorTargetToID(frameID, processID)
    }

    @used
    func didCreateProvisionalPage(
        _ provisionalPage: WebKit.ProvisionalPageProxy,
        _ mainFrameID: WebCore.FrameIdentifier,
        _ mainFrameProcess: WebKit.WebProcessProxy
    ) {
        guard let page = page.get() else {
            return
        }

        let targetID = WebKit.pageInspectorTargetToID(provisionalPage.webPageID())
        WebKit.WebPageInspectorControllerSupport.addProvisionalPageTarget(page, provisionalPage, targetID)

        if shouldManageFrameTargets() {
            WebKit.WebPageInspectorControllerSupport.addFrameTarget(page, mainFrameID, mainFrameProcess, true)
        }
    }

    @used
    func willDestroyProvisionalPage(
        _ webPageID: WebCore.PageIdentifier,
        _ mainFrameID: WebCore.FrameIdentifier,
        _ mainFrameProcessID: WebCore.ProcessIdentifier
    ) {
        guard let page = page.get() else {
            return
        }

        _ = WebKit.WebPageInspectorControllerSupport.targetOp(page, 5, WebKit.pageInspectorTargetToID(webPageID))

        if shouldManageFrameTargets() {
            _ = WebKit.WebPageInspectorControllerSupport.targetOp(
                page,
                5,
                WebKit.frameInspectorTargetToID(mainFrameID, mainFrameProcessID)
            )
        }
    }

    @used
    func didCommitProvisionalPage(
        _ hasOldMainFrameID: Bool,
        _ oldMainFrameID: WebCore.FrameIdentifier,
        _ oldProcessID: WebCore.ProcessIdentifier,
        _ oldWebPageID: WebCore.PageIdentifier,
        _ newWebPageID: WebCore.PageIdentifier,
        _ shouldNotifyWebProcess: Bool
    ) {
        guard let page = page.get() else {
            return
        }

        let oldPageTargetID = WebKit.pageInspectorTargetToID(oldWebPageID)
        let newPageTargetID = WebKit.pageInspectorTargetToID(newWebPageID)

        // Commit the provisional page target.
        let committedPageTarget = WebKit.WebPageInspectorControllerSupport.commitTarget(
            page,
            oldPageTargetID,
            newPageTargetID,
            false
        )
        assert(committedPageTarget)

        // Commit the provisional main frame target.
        let manageFrameTargets = shouldManageFrameTargets()
        var mainFrameTargetID = WTF.String()
        if manageFrameTargets, let mainFrame = page.mainFrame() {
            mainFrameTargetID = WebKit.frameInspectorTargetToID(
                mainFrame.frameID(),
                WebKit.WebPageInspectorControllerSupport.frameProcess(mainFrame).get().coreProcessIdentifier()
            )
            assert(hasOldMainFrameID)
            let oldMainFrameTargetID = WebKit.frameInspectorTargetToID(oldMainFrameID, oldProcessID)
            let committedMainFrameTarget = WebKit.WebPageInspectorControllerSupport.commitTarget(
                page,
                oldMainFrameTargetID,
                mainFrameTargetID,
                true
            )
            assert(committedMainFrameTarget)
        }

        // Update target list to only include targets belonging to the committed page.
        let allIDs = WebKit.WebPageInspectorControllerSupport.targetIDs(page, false, oldProcessID)
        var targetIDsToRemove: [WTF.String] = []
        targetIDsToRemove.reserveCapacity(allIDs.size())
        for index in 0..<allIDs.size() {
            let targetID = allIDs[index]
            if targetID == newPageTargetID {
                continue
            }
            if manageFrameTargets && targetID == mainFrameTargetID {
                continue
            }
            targetIDsToRemove.append(targetID)
        }

        let oldProcess = WebKit.WebProcessProxy.processForIdentifier(oldProcessID).get()
        let hasFrontends = WebKit.WebPageInspectorControllerSupport.query(page, 1) != 0

        for targetID in targetIDsToRemove {
            WebKit.WebPageInspectorControllerSupport.disconnectAndNotifyTargetDestroyed(
                page,
                targetID,
                hasFrontends,
                targetID == oldPageTargetID,
                oldProcess,
                oldWebPageID,
                shouldNotifyWebProcess
            )
        }

        for targetID in targetIDsToRemove {
            _ = WebKit.WebPageInspectorControllerSupport.targetOp(page, 7, targetID)
        }

        // Migrate per-process inspector instrumentation: the old process no
        // longer hosts the page, so unregister there to keep our message-receiver
        // count balanced, and register on the new process. Unlike a provisional
        // frame, a provisional page does not register its process when it is created.
        // FIXME <https://webkit.org/b/328737>: Register it then, so the main document's Network and Page messages are not dropped before commit.
        if let oldProcess {
            WebKit.WebPageInspectorControllerSupport.setProcessInstrumentation(
                page,
                oldProcess,
                oldWebPageID,
                false,
                shouldNotifyWebProcess
            )
        }
        if let mainFrame = page.mainFrame() {
            WebKit.WebPageInspectorControllerSupport.setProcessInstrumentation(
                page,
                WebKit.WebPageInspectorControllerSupport.frameProcess(mainFrame).get(),
                newWebPageID,
                true,
                false
            )
        }
    }

    @used
    func frameDidPauseForDebugger(_ process: WebKit.WebProcessProxy, _ frameID: WebCore.FrameIdentifier) {
        guard let page = page.get() else {
            return
        }

        if debuggerPauseCoordinator == nil {
            debuggerPauseCoordinator = DebuggerPauseCoordinatorSwiftState(page)
        }
        debuggerPauseCoordinator?.frameDidPause(process, frameID)
    }

    @used
    func frameDidContinueForDebugger(_ process: WebKit.WebProcessProxy, _ frameID: WebCore.FrameIdentifier) {
        debuggerPauseCoordinator?.frameDidContinue(process, frameID)
    }

    @used
    func browsingContextGroupPageWasAddedToProcess(
        _ process: WebKit.WebProcessProxy,
        _ pageID: WebCore.PageIdentifier
    ) {
        debuggerPauseCoordinator?.pageWasAdded(process, pageID)
    }

    @used
    func frameDidChangeProcess(
        _ frameID: WebCore.FrameIdentifier,
        _ newProcessID: WebCore.ProcessIdentifier
    ) {
        debuggerPauseCoordinator?.frameDidChangeProcess(frameID, newProcessID)
    }

    @used
    func mainFrameDidStartProvisionalLoad() {
        isMainFrameNavigatingState = true
        debuggerPauseCoordinator?.mainFrameDidStartProvisionalLoad()
    }

    @used
    func mainFrameDidCommitLoad() {
        isMainFrameNavigatingState = false
        debuggerPauseCoordinator?.closeSession()
    }

    @used
    func mainFrameProvisionalLoadDidEnd(_ isReplaced: Bool) {
        if isReplaced {
            return
        }

        isMainFrameNavigatingState = false
        debuggerPauseCoordinator?.openSessionIfFramesAreStopping()
    }

    @used
    func isMainFrameNavigating() -> Bool {
        isMainFrameNavigatingState
    }

    @used
    func processDidTerminate(_ process: WebKit.WebProcessProxy) {
        debuggerPauseCoordinator?.processDidTerminate(process)

        guard let page = page.get(), shouldManageFrameTargets() else {
            return
        }

        // A frame can outlive its process, but its target in that process can never answer again. Compare process
        // identifiers, because the process of a stale target may already be destroyed.
        // When a remote process exits, its paused provisional frame targets are already gone: the provisional frame is
        // canceled before this runs, and willDestroyProvisionalFrame resumes its target before removing it.
        // FIXME <https://webkit.org/b/331366>: When the main frame's process exits, frames are detached from the page
        // before their provisional frames are destroyed, so willDestroyProvisionalFrame never resumes their paused targets.
        let targetIDs = WebKit.WebPageInspectorControllerSupport.targetIDs(
            page,
            true,
            process.coreProcessIdentifier()
        )
        for index in 0..<targetIDs.size() {
            _ = WebKit.WebPageInspectorControllerSupport.targetOp(page, 5, targetIDs[index])
        }
    }

    @used
    func didCreateFrame(_ frame: WebKit.WebFrameProxy) {
        guard shouldManageFrameTargets(), let page = page.get() else {
            return
        }

        let process = WebKit.WebPageInspectorControllerSupport.frameProcess(frame).get()
        WebKit.WebPageInspectorControllerSupport.addFrameTarget(page, frame.frameID(), process, false)

        if let pageID = Optional(fromCxx: frame.webPageIDInCurrentProcess()) {
            WebKit.WebPageInspectorControllerSupport.setProcessInstrumentation(page, process, pageID, true, false)
        }
    }

    @used
    func willDestroyFrame(
        _ frameID: WebCore.FrameIdentifier,
        _ process: WebKit.WebProcessProxy,
        _ hasPageID: Bool,
        _ pageID: WebCore.PageIdentifier
    ) {
        debuggerPauseCoordinator?.frameWillBeDestroyed(frameID)

        guard let page = page.get(), shouldManageFrameTargets() else {
            return
        }

        if hasPageID {
            WebKit.WebPageInspectorControllerSupport.setProcessInstrumentation(page, process, pageID, false, true)
        }

        // A WebFrameProxy is destroyed only when the frame is genuinely removed (never on a
        // process swap, where it persists), so this is the authoritative point to report the
        // frame's removal to the frontend. See webkit.org/b/308896.
        WebKit.WebPageInspectorControllerSupport.notifyPageAgentFrame(
            page,
            0,
            frameID,
            process.coreProcessIdentifier()
        )

        let targetID = WebKit.frameInspectorTargetToID(frameID, process.coreProcessIdentifier())
        _ = WebKit.WebPageInspectorControllerSupport.targetOp(page, 5, targetID)
    }

    @used
    func didCreateProvisionalFrame(
        _ frameID: WebCore.FrameIdentifier,
        _ process: WebKit.WebProcessProxy
    ) {
        guard shouldManageFrameTargets(), let page = page.get() else {
            return
        }

        WebKit.WebPageInspectorControllerSupport.addFrameTarget(page, frameID, process, true)

        // Register instrumentation for the provisional frame's (possibly brand-new, cross-origin) process
        // *before* it commits, so the UIProcess agents have a message receiver ready when the child loads
        // its document and fires its initial frameNavigated. didCommitProvisionalFrame is too late: both
        // happen in the child's own process before then. See webkit.org/b/308896 and webkit.org/b/328708.
        let pageID = page.webPageIDInProcess(process)
        WebKit.WebPageInspectorControllerSupport.setProcessInstrumentation(page, process, pageID, true, false)
    }

    @used
    func willDestroyProvisionalFrame(
        _ frameID: WebCore.FrameIdentifier,
        _ process: WebKit.WebProcessProxy
    ) {
        guard shouldManageFrameTargets(), let page = page.get() else {
            return
        }

        let targetID = WebKit.frameInspectorTargetToID(frameID, process.coreProcessIdentifier())
        // The resume callback is required because it wraps a CompletionHandler from
        // prepareForProvisionalLoadInProcess. CompletionHandlers must be called before destruction.
        _ = WebKit.WebPageInspectorControllerSupport.targetOp(page, 2, targetID)
        _ = WebKit.WebPageInspectorControllerSupport.targetOp(page, 5, targetID)

        // Balance the enableInstrumentationForProcess() done in didCreateProvisionalFrame for a
        // provisional frame that is being discarded WITHOUT committing. (On commit, this destructor
        // early-returns because takeFrameProcess() already nulled m_frameProcess, and the registration
        // is instead carried forward by didCommitProvisionalFrame.) See webkit.org/b/308896.
        let pageID = page.webPageIDInProcess(process)
        WebKit.WebPageInspectorControllerSupport.setProcessInstrumentation(page, process, pageID, false, true)
        WebKit.WebPageInspectorControllerSupport.notifyPageAgentFrame(
            page,
            1,
            frameID,
            process.coreProcessIdentifier()
        )
    }

    @used
    func didCommitProvisionalFrame(
        _ frameID: WebCore.FrameIdentifier,
        _ oldProcessID: WebCore.ProcessIdentifier,
        _ hasOldPageID: Bool,
        _ oldPageID: WebCore.PageIdentifier,
        _ newProcessID: WebCore.ProcessIdentifier
    ) {
        guard shouldManageFrameTargets(), let page = page.get() else {
            return
        }

        let oldTargetID = WebKit.frameInspectorTargetToID(frameID, oldProcessID)
        let newTargetID = WebKit.frameInspectorTargetToID(frameID, newProcessID)

        // Under site isolation the frame's target may already be gone (for example a cross-site main-frame
        // commit wiped this page's frame targets before this late subframe commit arrived). Skip the target
        // notifications in that case, but still run the instrumentation migration below.
        _ = WebKit.WebPageInspectorControllerSupport.commitTarget(page, oldTargetID, newTargetID, false)

        // A same-process commit has oldTargetID == newTargetID; taking it would destroy what we just committed.
        if !(oldTargetID == newTargetID) {
            _ = WebKit.WebPageInspectorControllerSupport.targetOp(page, 6, oldTargetID)
        }

        // The new process was registered in didCreateProvisionalFrame, and that registration now belongs to the
        // committed frame. Re-registering here would double-count it, so only release the old process; the frame
        // no longer lives there. See webkit.org/b/308896 and webkit.org/b/328708.
        if let oldProcess = WebKit.WebProcessProxy.processForIdentifier(oldProcessID).get(),
            hasOldPageID
        {
            WebKit.WebPageInspectorControllerSupport.setProcessInstrumentation(
                page,
                oldProcess,
                oldPageID,
                false,
                true
            )
        }

        if oldProcessID.toUInt64() != newProcessID.toUInt64() {
            WebKit.WebPageInspectorControllerSupport.notifyPageAgentFrame(page, 2, frameID, oldProcessID)
        }
    }

    @used
    func shouldManageFrameTargets() -> Bool {
        guard let page = page.get() else {
            return false
        }

        return WebKit.WebPageInspectorControllerSupport.query(page, 4) != 0
    }

    @used
    func timelineRecordingChanged(_ active: Bool) {
        isTimelineRecording = active
        guard let page = page.get() else {
            return
        }

        // A screenshot that is still being taken belongs to a recording that has ended.
        WebKit.WebPageInspectorControllerSupport.runAction(page, 6, false)
    }

    @used
    func canStartTimelineScreenshot() -> Bool {
        guard let page = page.get() else {
            return false
        }

        // The page target asks only while it records, and waits for each screenshot before it asks for the next one.
        // Do not let a WebContent process start more.
        return WebKit.WebPageInspectorControllerSupport.query(page, 5) == 0
            && isTimelineRecording
            && WebKit.WebPageInspectorControllerSupport.query(page, 1) != 0
    }

    @used
    func sendTimelineScreenshotRecord(_ timestamp: Double, _ imageData: WTF.String) {
        // pageClosed() discards the target agent.
        guard let page = page.get(),
            WebKit.WebPageInspectorControllerSupport.query(page, 3) != 0,
            WebKit.WebPageInspectorControllerSupport.query(page, 1) != 0
        else {
            return
        }

        // The same record as the page target sends for its own screenshots (see TimelineRecordFactory::createScreenshotData()).
        let dataRef = WTF.JSONImpl.Object.create()
        let data = dataRef.get()
        data.setString(WTF.String("imageData"), imageData)

        let recordRef = WTF.JSONImpl.Object.create()
        let record = recordRef.get()
        record.setString(WTF.String("type"), WTF.String("Screenshot"))
        record.setDouble(WTF.String("startTime"), timestamp)
        WebKit.WebPageInspectorControllerSupport.setJSONObject(record, WTF.String("data"), data)

        let paramsRef = WTF.JSONImpl.Object.create()
        let params = paramsRef.get()
        WebKit.WebPageInspectorControllerSupport.setJSONObject(params, WTF.String("record"), record)

        let messageRef = WTF.JSONImpl.Object.create()
        let message = messageRef.get()
        message.setString(WTF.String("method"), WTF.String("Timeline.eventRecorded"))
        WebKit.WebPageInspectorControllerSupport.setJSONObject(message, WTF.String("params"), params)

        // Resolve the page target now: the main frame may have moved to another process since the page target asked.
        // Under Site Isolation all page and frame targets share one clock, so the time still fits.
        let targetID = WebKit.pageInspectorTargetToID(page.webPageIDInMainFrameProcess())
        sendMessageToInspectorFrontend(targetID, message.toJSONString())
    }

    // Unlike closing the inspector, this leaves the page target and other frame targets connected.
    @used
    func disconnectFrameTargetForTesting(_ frameID: WebCore.FrameIdentifier) {
        guard let page = page.get(),
            let frame = WebKit.WebFrameProxy.webFrame(.init(frameID))
        else {
            return
        }

        let targetID = WebKit.frameInspectorTargetToID(
            frame.frameID(),
            WebKit.WebPageInspectorControllerSupport.frameProcess(frame).get().coreProcessIdentifier()
        )
        _ = WebKit.WebPageInspectorControllerSupport.targetOp(page, 3, targetID)
    }
}
