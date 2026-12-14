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

private struct StoppingFrame: Hashable {
    let processID: WebCore.ProcessIdentifier
    let frameID: WebCore.FrameIdentifier

    static func == (lhs: Self, rhs: Self) -> Bool {
        lhs.processID.toUInt64() == rhs.processID.toUInt64()
            && lhs.frameID.toUInt64() == rhs.frameID.toUInt64()
    }

    func hash(into hasher: inout Swift.Hasher) {
        hasher.combine(processID.toUInt64())
        hasher.combine(frameID.toUInt64())
    }
}

private struct SuspendedPage {
    let process: WebKit.DebuggerPauseCoordinatorSupport.WeakPtrWebProcessProxy
    let processID: UInt64
    let pageID: WebCore.PageIdentifier
}

@available(*, unavailable)
extension SuspendedPage: Sendable {}

@_expose(Cxx)
final class DebuggerPauseCoordinatorSwiftState {
    private let page: WebKit.WeakPtrWebPageProxy
    private var sessionID: WebCore.DebuggerPauseSessionIdentifier?
    private var isDestroying = false
    // A frame can be stopping in two processes at once: its old document has not reported continuing yet when its new document pauses.
    private var stoppingFrames = Set<StoppingFrame>()
    private var suspendedPages: [SuspendedPage] = []

    @used
    init(_ page: WebKit.WebPageProxy) {
        self.page = WebKit.CxxInteropSupport.makeWeakPtr(page)
    }

    @used
    func destroy() {
        isDestroying = true
        closeSession()
    }

    @used
    func frameDidPause(_ process: WebKit.WebProcessProxy, _ frameID: WebCore.FrameIdentifier) {
        let isNewStoppingFrame =
            stoppingFrames.insert(
                StoppingFrame(processID: process.coreProcessIdentifier(), frameID: frameID)
            )
            .inserted
        if sessionID == nil {
            if let page = page.get(), !WebKit.DebuggerPauseCoordinatorSupport.isMainFrameNavigating(page) {
                openSession()
            }
        } else if isNewStoppingFrame {
            notifySessionChanged(isPaused: true)
        }
    }

    @used
    func frameDidContinue(_ process: WebKit.WebProcessProxy, _ frameID: WebCore.FrameIdentifier) {
        guard stoppingFrames.remove(StoppingFrame(processID: process.coreProcessIdentifier(), frameID: frameID)) != nil else {
            return
        }
        stoppingFramesDidShrink()
    }

    // A frame that leaves its process, or is removed, may never report that it continued: the process can lose the
    // page that would send the report, and stay alive.
    @used
    func frameDidChangeProcess(_ frameID: WebCore.FrameIdentifier, _ newProcessID: WebCore.ProcessIdentifier) {
        let targetFrameID = frameID.toUInt64()
        let nextProcessID = newProcessID.toUInt64()
        removeStoppingFrames {
            $0.frameID.toUInt64() == targetFrameID && $0.processID.toUInt64() != nextProcessID
        }
    }

    @used
    func frameWillBeDestroyed(_ frameID: WebCore.FrameIdentifier) {
        let targetFrameID = frameID.toUInt64()
        removeStoppingFrames { $0.frameID.toUInt64() == targetFrameID }
    }

    @used
    func processDidTerminate(_ process: WebKit.WebProcessProxy) {
        let terminatedProcessID = process.coreProcessIdentifier().toUInt64()
        suspendedPages.removeAll { $0.process.get() == nil || $0.processID == terminatedProcessID }

        // A process that dies while one of its frames is paused never reports that the frame continued.
        removeStoppingFrames { $0.processID.toUInt64() == terminatedProcessID }
    }

    @used
    func pageWasAdded(_ process: WebKit.WebProcessProxy, _ pageID: WebCore.PageIdentifier) {
        guard sessionID != nil else {
            return
        }
        suspendPage(process, pageID)
    }

    @used
    func mainFrameDidStartProvisionalLoad() {
        endSession()
    }

    @used
    func openSessionIfFramesAreStopping() {
        guard sessionID == nil, !stoppingFrames.isEmpty,
            let page = page.get(),
            !WebKit.DebuggerPauseCoordinatorSupport.isMainFrameNavigating(page)
        else {
            return
        }
        openSession()
    }

    @used
    func closeSession() {
        stoppingFrames.removeAll()
        endSession()
    }

    private func removeStoppingFrames(where predicate: (StoppingFrame) -> Bool) {
        let initialCount = stoppingFrames.count
        stoppingFrames = stoppingFrames.filter { !predicate($0) }
        if stoppingFrames.count == initialCount {
            return
        }
        stoppingFramesDidShrink()
    }

    private func stoppingFramesDidShrink() {
        guard sessionID != nil else {
            return
        }
        if stoppingFrames.isEmpty {
            closeSession()
        } else {
            notifySessionChanged(isPaused: true)
        }
    }

    private func openSession() {
        assert(sessionID == nil)
        guard let page = page.get() else {
            return
        }

        sessionID = WebCore.DebuggerPauseSessionIdentifier.generate()

        let targets = WebKit.DebuggerPauseCoordinatorSupport.collectBrowsingContextGroupPages(page)
        for index in 0..<targets.size() {
            let target = targets[index]
            if let process = target.process.get() {
                suspendPage(process, target.pageID)
            }
        }

        notifySessionChanged(isPaused: true)
    }

    private func notifySessionChanged(isPaused: Bool) {
        guard let sessionID, !isDestroying, let page = page.get() else {
            return
        }

        var stoppingTargetIDs = WebKit.DebuggerPauseCoordinatorSupport.StringVector()
        if isPaused {
            var targetIDs = stoppingFrames.map { entry in
                let targetID = WebKit.frameInspectorTargetToID(entry.frameID, entry.processID)
                return (text: targetID.description, value: targetID)
            }
            // WTF::codePointCompareLessThan: by UTF-16 code unit.
            targetIDs.sort { $0.text.utf16.lexicographicallyPrecedes($1.text.utf16) }
            for entry in targetIDs {
                stoppingTargetIDs.append(consuming: entry.value)
            }
        }

        // FIXME: openSession() holds every page of the browsing context group, but only this page's inspector hears about the session.
        WebKit.DebuggerPauseCoordinatorSupport.notifySessionDidChange(page, sessionID, isPaused, stoppingTargetIDs)
    }

    private func suspendPage(_ process: WebKit.WebProcessProxy, _ pageID: WebCore.PageIdentifier) {
        guard let sessionID else {
            return
        }

        // A provisional page can reuse a remote page's identifier and start from scratch, so always send but track once.
        WebKit.DebuggerPauseCoordinatorSupport.sendDebuggerSuspension(process, pageID, sessionID, true)

        let processID = process.coreProcessIdentifier().toUInt64()
        let targetPageID = pageID.toUInt64()
        let isTracked = suspendedPages.contains {
            $0.process.get() != nil && $0.processID == processID && $0.pageID.toUInt64() == targetPageID
        }
        if !isTracked {
            suspendedPages.append(
                SuspendedPage(
                    process: WebKit.DebuggerPauseCoordinatorSupport.makeWeakPtr(process),
                    processID: processID,
                    pageID: pageID
                )
            )
        }
    }

    private func endSession() {
        guard let sessionID else {
            return
        }

        notifySessionChanged(isPaused: false)
        self.sessionID = nil

        let pagesToResume = suspendedPages
        suspendedPages = []
        for entry in pagesToResume {
            if let process = entry.process.get() {
                WebKit.DebuggerPauseCoordinatorSupport.sendDebuggerSuspension(process, entry.pageID, sessionID, false)
            }
        }
    }
}
