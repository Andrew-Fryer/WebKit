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

internal import Synchronization
internal import WebCore_Private
internal import WebKit_Internal
internal import wtf

private struct PageProcessPageKey: Hashable, Sendable {
    let processID: UInt64
    let pageID: UInt64
}

private struct CachedFrameDocumentInfoValue: Sendable {
    let url: Swift.String
    let mimeType: Swift.String
    let securityOrigin: Swift.String
    let loaderID: Swift.String
}

private struct ProxyingPageAgentState: Sendable {
    var enabled = false
    var instrumentedProcessPageCounts: [PageProcessPageKey: UInt32] = [:]
    var showPaintRects = false
    var bootstrapScript = ""
    var settingOverrides: [Swift.String: Bool] = [:]
    var mainFrameProcessWithEmulatedMedia: UInt64?
    var cachedFrameDocumentInfo: [UInt64: CachedFrameDocumentInfoValue] = [:]
}

private struct ProxyingPageAgentStateTable: Sendable {
    var nextID: UInt64 = 1
    var states: [UInt64: ProxyingPageAgentState] = [:]
}

private let pageAgentStateTable = Mutex(ProxyingPageAgentStateTable())

// MARK: - Protocol ID Helpers

private func pageProtocolFrameID(frameID: UInt64, processID: UInt64) -> Swift.String {
    "frame-\(processID).\(frameID)"
}

private func pageProtocolFrameIDFromFrameOnly(_ frameID: UInt64) -> Swift.String {
    pageProtocolFrameID(frameID: frameID, processID: frameID >> 32)
}

private func pageProtocolRequestID(processID: UInt64, resourceID: UInt64) -> Swift.String {
    "request-\(processID).\(resourceID)"
}

private func parsePageTwoUInt64Segments(_ value: Swift.String, prefix: Swift.String) -> (UInt64, UInt64)? {
    guard value.hasPrefix(prefix) else {
        return nil
    }
    let rest = value.dropFirst(prefix.count)
    guard let dotIndex = rest.firstIndex(of: ".") else {
        return nil
    }
    let firstPart = rest[..<dotIndex]
    let secondPart = rest[rest.index(after: dotIndex)...]
    guard let first = UInt64(firstPart), let second = UInt64(secondPart) else {
        return nil
    }
    return (first, second)
}

// MARK: - C++ Exposed State and Protocol Functions

@_expose(Cxx)
@used
func createProxyingPageAgentState() -> UInt64 {
    pageAgentStateTable.withLock { table in
        let id = table.nextID
        table.nextID &+= 1
        table.states[id] = ProxyingPageAgentState()
        return id
    }
}

@_expose(Cxx)
@used
func destroyProxyingPageAgentState(
    _ stateID: UInt64
) -> Inspector.ProxyingPageAgent.SwiftProcessPageEntryVector {
    let entries: [PageProcessPageKey] = pageAgentStateTable.withLock { table in
        guard let state = table.states.removeValue(forKey: stateID) else {
            return []
        }
        return Array(state.instrumentedProcessPageCounts.keys)
    }
    var result = Inspector.ProxyingPageAgent.SwiftProcessPageEntryVector()
    for entry in entries {
        result.append(
            consuming: Inspector.ProxyingPageAgent.SwiftProcessPageEntry(
                processID: entry.processID,
                pageID: entry.pageID
            )
        )
    }
    return result
}

@_expose(Cxx)
@used
func proxyingPageAgentIsProcessPageInstrumented(
    _ stateID: UInt64,
    _ processID: UInt64,
    _ pageID: UInt64
) -> Bool {
    pageAgentStateTable.withLock { table in
        table.states[stateID]?
            .instrumentedProcessPageCounts[
                PageProcessPageKey(processID: processID, pageID: pageID)
            ] != nil
    }
}

@_expose(Cxx)
@used
func proxyingPageAgentProtocolFrameID(_ frameID: UInt64, _ processID: UInt64) -> WTF.String {
    WTF.String(fromUTF8: pageProtocolFrameID(frameID: frameID, processID: processID))
}

@_expose(Cxx)
@used
func proxyingPageAgentProtocolRequestID(_ processID: UInt64, _ resourceID: UInt64) -> WTF.String {
    WTF.String(fromUTF8: pageProtocolRequestID(processID: processID, resourceID: resourceID))
}

@_expose(Cxx)
@used
func proxyingPageAgentParseFrameID(
    _ frameID: consuming WTF.String
) -> Inspector.ProxyingPageAgent.SwiftParsedProcessObject {
    var result = Inspector.ProxyingPageAgent.SwiftParsedProcessObject()
    guard let (processID, rawFrameID) = parsePageTwoUInt64Segments(frameID.description, prefix: "frame-"),
        processID != 0 && processID != UInt64.max,
        rawFrameID != 0 && rawFrameID != UInt64.max
    else {
        result.errorString = WTF.String(fromUTF8: "Invalid frameId format")
        return result
    }
    result.valid = true
    result.processID = processID
    result.objectID = rawFrameID
    return result
}

@_expose(Cxx)
@used
func proxyingPageAgentParseRequestID(
    _ requestID: consuming WTF.String
) -> Inspector.ProxyingPageAgent.SwiftParsedProcessObject {
    var result = Inspector.ProxyingPageAgent.SwiftParsedProcessObject()
    guard let (processID, resourceID) = parsePageTwoUInt64Segments(requestID.description, prefix: "request-") else {
        result.errorString = WTF.String(fromUTF8: "Invalid requestId format")
        return result
    }
    result.valid = true
    result.processID = processID
    result.objectID = resourceID
    return result
}

@_expose(Cxx)
@used
func proxyingPageAgentResolveFrameDocumentInfo(
    _ stateID: UInt64,
    _ frameID: UInt64,
    _ fallbackURL: consuming WTF.String,
    _ fallbackMimeType: consuming WTF.String,
    _ fallbackSecurityOrigin: consuming WTF.String,
    _ gatheredLoaderID: consuming WTF.String
) -> Inspector.ProxyingPageAgent.SwiftResolvedFrameDocumentInfo {
    var url = fallbackURL.description
    var mimeType = fallbackMimeType.description
    var securityOrigin = fallbackSecurityOrigin.description
    var loaderID = ""

    let cached = pageAgentStateTable.withLock { table in
        table.states[stateID]?.cachedFrameDocumentInfo[frameID]
    }
    if let cached {
        url = cached.url
        securityOrigin = cached.securityOrigin
        if !cached.mimeType.isEmpty {
            mimeType = cached.mimeType
        }
        loaderID = cached.loaderID
    }
    if loaderID.isEmpty {
        loaderID = gatheredLoaderID.description
    }
    if mimeType.isEmpty {
        mimeType = "text/html"
    }

    return Inspector.ProxyingPageAgent.SwiftResolvedFrameDocumentInfo(
        url: WTF.String(fromUTF8: url),
        mimeType: WTF.String(fromUTF8: mimeType),
        securityOrigin: WTF.String(fromUTF8: securityOrigin),
        loaderId: WTF.String(fromUTF8: loaderID)
    )
}

// MARK: - ProxyingPageAgent @cxx @implementation

extension Inspector.ProxyingPageAgent {
    private func protocolFrameIDForFrame(_ frameID: WebCore.FrameIdentifier) -> WTF.String {
        let hostingProcessID = hostingProcessIDForFrame(frameID)
        let rawFrameID = frameID.toUInt64()
        let formatted =
            hostingProcessID != 0
            ? pageProtocolFrameID(frameID: rawFrameID, processID: hostingProcessID)
            : pageProtocolFrameIDFromFrameOnly(rawFrameID)
        return WTF.String(fromUTF8: formatted)
    }

    private func instrumentedEntries() -> [PageProcessPageKey] {
        let stateID = swiftStateID()
        return pageAgentStateTable.withLock { table in
            guard let state = table.states[stateID] else {
                return []
            }
            return Array(state.instrumentedProcessPageCounts.keys)
        }
    }

    private func applyEmulatedMedia(_ media: WTF.String, skippedProcessID: UInt64?) {
        // A same-value set changes nothing, so it is neither stored nor sent.
        if currentEmulatedMediaMatches(media) {
            return
        }

        // Store the override so a late-joining process inherits it at the shared join seam, then
        // broadcast it to every process already hosting a frame of the inspected page.
        setSyncStateEmulatedMedia(media)

        for entry in instrumentedEntries() {
            if let skippedProcessID, entry.processID == skippedProcessID {
                continue
            }
            if let process = pinnedProcess(entry.processID) {
                sendSyncStateToProcess(process, entry.pageID)
            }
        }
    }

    @cxx
    @implementation
    func isEnabled() -> Bool {
        pageAgentStateTable.withLock { table in
            table.states[swiftStateID()]?.enabled ?? false
        }
    }

    @cxx
    @implementation
    func frameDetached(_ frameID: WebCore.FrameIdentifier) {
        // Intentionally ignored under Site Isolation: this IPC also fires on cross-origin process swaps.
        // Genuine removals are reported via frameDestroyed(). See webkit.org/b/308896.
        _ = frameID
    }

    @cxx
    @implementation
    func frameDestroyed(_ frameID: WebCore.FrameIdentifier) {
        let stateID = swiftStateID()
        let enabled = pageAgentStateTable.withLock { table in
            guard var state = table.states[stateID], state.enabled else {
                return false
            }
            state.cachedFrameDocumentInfo.removeValue(forKey: frameID.toUInt64())
            table.states[stateID] = state
            return true
        }
        guard enabled else {
            return
        }

        sendFrameDetachedToFrontend(protocolFrameIDForFrame(frameID))
    }

    @cxx
    @implementation
    func frameSwappedOutOfProcess(
        _ frameID: WebCore.FrameIdentifier,
        _ oldProcessID: WebCore.ProcessIdentifier
    ) {
        guard isEnabled() else {
            return
        }

        let protocolID = pageProtocolFrameID(
            frameID: frameID.toUInt64(),
            processID: oldProcessID.toUInt64()
        )
        sendFrameDetachedToFrontend(WTF.String(fromUTF8: protocolID))
    }

    @cxx
    @implementation
    func provisionalFrameDiscarded(
        _ frameID: WebCore.FrameIdentifier,
        _ processID: WebCore.ProcessIdentifier
    ) {
        guard isEnabled() else {
            return
        }

        let protocolID = pageProtocolFrameID(
            frameID: frameID.toUInt64(),
            processID: processID.toUInt64()
        )
        sendFrameDetachedToFrontend(WTF.String(fromUTF8: protocolID))
    }

    @cxx
    @implementation
    func handleFrameNavigated(
        _ frameID: WebCore.FrameIdentifier,
        _ url: WTF.String,
        _ mimeType: WTF.String,
        _ securityOrigin: WTF.String,
        _ hasParentFrameID: Bool,
        _ parentFrameID: WebCore.FrameIdentifier,
        _ name: WTF.String,
        _ loaderID: WTF.String
    ) {
        let stateID = swiftStateID()
        let cached = CachedFrameDocumentInfoValue(
            url: url.description,
            mimeType: mimeType.description,
            securityOrigin: securityOrigin.description,
            loaderID: loaderID.description
        )
        pageAgentStateTable.withLock { table in
            guard var state = table.states[stateID] else {
                return
            }
            state.cachedFrameDocumentInfo[frameID.toUInt64()] = cached
            table.states[stateID] = state
        }

        let protocolID = protocolFrameIDForFrame(frameID)
        let parentProtocolID = hasParentFrameID ? protocolFrameIDForFrame(parentFrameID) : WTF.String()
        var effectiveName = name
        if effectiveName.isEmpty() {
            effectiveName = frameNameForFrame(frameID)
        }

        sendFrameNavigatedToFrontend(
            protocolID,
            loaderID,
            url,
            mimeType,
            securityOrigin,
            parentProtocolID,
            effectiveName
        )
    }

    @cxx
    @implementation
    func enableInstrumentationForProcess(_ webProcess: WebKit.WebProcessProxy, _ pageID: WebCore.PageIdentifier) {
        let key = PageProcessPageKey(
            processID: webProcess.coreProcessIdentifier().toUInt64(),
            pageID: pageID.toUInt64()
        )
        let stateID = swiftStateID()

        let (shouldRegister, showPaintRects, settingOverrides, bootstrapScript): (Bool, Bool, [(Swift.String, Bool)], Swift.String) =
            pageAgentStateTable.withLock { table in
                guard var state = table.states[stateID] else {
                    return (false, false, [], "")
                }
                let nextCount = (state.instrumentedProcessPageCounts[key] ?? 0) &+ 1
                state.instrumentedProcessPageCounts[key] = nextCount
                table.states[stateID] = state
                if nextCount > 1 {
                    return (false, false, [], "")
                }
                return (
                    true,
                    state.showPaintRects,
                    state.settingOverrides.map { ($0.key, $0.value) },
                    state.bootstrapScript
                )
            }

        guard shouldRegister else {
            return
        }

        let rawPageID = pageID.toUInt64()
        registerProcessAndEnableInstrumentation(webProcess, rawPageID)

        if showPaintRects {
            sendShowPaintRectsToProcess(webProcess, rawPageID, true)
        }

        for (setting, value) in settingOverrides {
            sendSettingOverrideToProcess(webProcess, rawPageID, WTF.String(fromUTF8: setting), true, value)
        }

        if !bootstrapScript.isEmpty {
            sendBootstrapScriptToProcess(webProcess, rawPageID, WTF.String(fromUTF8: bootstrapScript))
        }

        sendSyncStateToProcess(webProcess, rawPageID)
    }

    @cxx
    @implementation
    func disableInstrumentationForProcess(
        _ webProcess: WebKit.WebProcessProxy,
        _ pageID: WebCore.PageIdentifier,
        _ shouldNotifyWebProcess: WebKit.ShouldNotifyWebProcess
    ) {
        let processID = webProcess.coreProcessIdentifier().toUInt64()
        let rawPageID = pageID.toUInt64()
        let key = PageProcessPageKey(processID: processID, pageID: rawPageID)
        let stateID = swiftStateID()

        let (shouldUnregister, shouldUnpinProcess): (Bool, Bool) = pageAgentStateTable.withLock { table in
            guard var state = table.states[stateID], let currentCount = state.instrumentedProcessPageCounts[key] else {
                return (false, false)
            }
            if currentCount > 1 {
                state.instrumentedProcessPageCounts[key] = currentCount - 1
                table.states[stateID] = state
                return (false, false)
            }

            state.instrumentedProcessPageCounts.removeValue(forKey: key)
            let stillHasRegistrations = state.instrumentedProcessPageCounts.keys.contains { $0.processID == processID }
            table.states[stateID] = state
            return (true, !stillHasRegistrations)
        }

        guard shouldUnregister else {
            return
        }

        unregisterProcessAndDisableInstrumentation(webProcess, rawPageID, shouldNotifyWebProcess, shouldUnpinProcess)
    }

    @cxx
    @implementation
    func enableImpl() {
        guard isSiteIsolationEnabled() else {
            return
        }

        let stateID = swiftStateID()
        let didEnable = pageAgentStateTable.withLock { table in
            guard var state = table.states[stateID], !state.enabled else {
                return false
            }
            state.enabled = true
            table.states[stateID] = state
            return true
        }
        guard didEnable else {
            return
        }

        enableInstrumentationForAllFramesAndProcesses()
    }

    @cxx
    @implementation
    func disableImpl() {
        let stateID = swiftStateID()
        clearSyncState()

        let entriesToDisable: [PageProcessPageKey]? = pageAgentStateTable.withLock { table in
            guard var state = table.states[stateID] else {
                return nil
            }
            state.settingOverrides.removeAll()
            state.mainFrameProcessWithEmulatedMedia = nil
            guard state.enabled else {
                table.states[stateID] = state
                return nil
            }
            state.enabled = false
            state.cachedFrameDocumentInfo.removeAll()
            state.showPaintRects = false
            state.bootstrapScript = ""
            let entries = Array(state.instrumentedProcessPageCounts.keys)
            state.instrumentedProcessPageCounts.removeAll()
            table.states[stateID] = state
            return entries
        }

        guard let entriesToDisable else {
            return
        }

        for entry in entriesToDisable {
            if let process = pinnedProcess(entry.processID) {
                unregisterProcessAndDisableInstrumentation(process, entry.pageID, .Yes, false)
            }
        }
        clearPinnedProcesses()
    }

    @cxx
    @implementation
    func overrideSettingImpl(_ settingName: WTF.String, _ hasValue: Bool, _ value: Bool) {
        let stateID = swiftStateID()
        let nameText = settingName.description

        let entries: [PageProcessPageKey]? = pageAgentStateTable.withLock { table in
            guard var state = table.states[stateID] else {
                return nil
            }
            if hasValue {
                state.settingOverrides[nameText] = value
            } else {
                state.settingOverrides.removeValue(forKey: nameText)
            }
            table.states[stateID] = state
            guard state.enabled else {
                return nil
            }
            return Array(state.instrumentedProcessPageCounts.keys)
        }

        guard let entries else {
            return
        }

        for entry in entries {
            if let process = pinnedProcess(entry.processID) {
                sendSettingOverrideToProcess(process, entry.pageID, settingName, hasValue, value)
            }
        }
    }

    @cxx
    @implementation
    func setBootstrapScriptImpl(_ source: WTF.String) {
        let stateID = swiftStateID()
        let entries: [PageProcessPageKey]? = pageAgentStateTable.withLock { table in
            guard var state = table.states[stateID], state.enabled else {
                return nil
            }
            state.bootstrapScript = source.description
            table.states[stateID] = state
            return Array(state.instrumentedProcessPageCounts.keys)
        }

        guard let entries else {
            return
        }

        for entry in entries {
            if let process = pinnedProcess(entry.processID) {
                sendBootstrapScriptToProcess(process, entry.pageID, source)
            }
        }
    }

    @cxx
    @implementation
    func setShowPaintRectsImpl(_ show: Bool) {
        let stateID = swiftStateID()
        let entries: [PageProcessPageKey] = pageAgentStateTable.withLock { table in
            guard var state = table.states[stateID] else {
                return []
            }
            state.showPaintRects = show
            table.states[stateID] = state
            return Array(state.instrumentedProcessPageCounts.keys)
        }

        for entry in entries {
            if let process = pinnedProcess(entry.processID) {
                sendShowPaintRectsToProcess(process, entry.pageID, show)
            }
        }
    }

    @cxx
    @implementation
    func setEmulatedMediaImpl(_ media: WTF.String) -> WTF.String {
        guard isEnabled() else {
            return WTF.String(fromUTF8: "Page domain must be enabled")
        }

        applyEmulatedMedia(media, skippedProcessID: nil)

        // A main-frame process that relayed a page-target override can hold a media type this replica stored as a clear,
        // which a same-value set here would leave in place. Send it the stored overrides too.
        let stateID = swiftStateID()
        let trackedMainFrameProcess = pageAgentStateTable.withLock { table in
            table.states[stateID]?.mainFrameProcessWithEmulatedMedia
        }
        let mainFrameProcessID = currentMainFrameProcessID()
        if let trackedMainFrameProcess, mainFrameProcessID != 0, trackedMainFrameProcess == mainFrameProcessID {
            sendEmulationOverridesToMainFrameProcess()
        }

        return WTF.String()
    }

    @cxx
    @implementation
    func pageTargetEmulatedMediaChangedImpl(
        _ media: WTF.String,
        _ relayingProcess: WebCore.ProcessIdentifier
    ) {
        guard hasConnectedFrontends() else {
            return
        }

        let relayingProcessID = relayingProcess.toUInt64()
        let stateID = swiftStateID()
        pageAgentStateTable.withLock { table in
            guard var state = table.states[stateID] else {
                return
            }
            state.mainFrameProcessWithEmulatedMedia = relayingProcessID
            table.states[stateID] = state
        }

        applyEmulatedMedia(media, skippedProcessID: relayingProcessID)
    }
}
