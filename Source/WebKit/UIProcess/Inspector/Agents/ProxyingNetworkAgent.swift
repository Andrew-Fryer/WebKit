// Copyright (C) 2011 Google Inc. All rights reserved.
// Copyright (C) 2015-2026 Apple Inc. All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are
// met:
//
//     * Redistributions of source code must retain the above copyright
// notice, this list of conditions and the following disclaimer.
//     * Redistributions in binary form must reproduce the above
// copyright notice, this list of conditions and the following disclaimer
// in the documentation and/or other materials provided with the
// distribution.
//     * Neither the name of Google Inc. nor the names of its
// contributors may be used to endorse or promote products derived from
// this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
// "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
// LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
// A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
// OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
// SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
// LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
// DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
// THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

internal import Synchronization
internal import WebCore_Private
internal import WebKit_Internal
internal import wtf

private struct ProcessPageKey: Hashable, Sendable {
    let processID: UInt64
    let pageID: UInt64
}

private struct ScopedResourceIDValue: Equatable, Sendable {
    let processID: UInt64
    let objectID: UInt64
}

private struct HeaderPairValue: Sendable {
    let name: Swift.String
    let value: Swift.String
}

private struct InterceptPatternValue: Equatable, Sendable {
    let phase: Inspector.NetworkInterceptionPhase
    let url: Swift.String
    let caseSensitive: Bool
    let isRegex: Bool
}

private struct ProxyingNetworkAgentState: Sendable {
    var enabled = false
    var instrumentedProcessPageCounts: [ProcessPageKey: UInt32] = [:]
    var extraRequestHeaders: [HeaderPairValue] = []
    var resourceCachingDisabled = false
    var interceptionEnabled = false
    var interceptPatterns: [InterceptPatternValue] = []
    var pendingInterceptRequests: [Swift.String: ScopedResourceIDValue] = [:]
    var pendingInterceptResponses: [Swift.String: ScopedResourceIDValue] = [:]
}

private struct ProxyingNetworkAgentStateTable: Sendable {
    var nextID: UInt64 = 1
    var states: [UInt64: ProxyingNetworkAgentState] = [:]
}

private let networkAgentStateTable = Mutex(ProxyingNetworkAgentStateTable())

// MARK: - Protocol ID and Conversion Helpers

private func protocolRequestID(processID: UInt64, resourceID: UInt64) -> Swift.String {
    "request-\(processID).\(resourceID)"
}

private func protocolFrameID(frameID: UInt64, processID: UInt64) -> Swift.String {
    "frame-\(processID).\(frameID)"
}

private func protocolWebSocketRequestID(processID: UInt64, channelID: UInt64) -> Swift.String {
    "websocket-\(processID).\(channelID)"
}

private func parseTwoUInt64Segments(_ value: Swift.String, prefix: Swift.String) -> (UInt64, UInt64)? {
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

private func toInterceptionPhase(_ stage: Inspector.`Protocol`.Network.NetworkStage) -> Inspector.NetworkInterceptionPhase {
    switch stage {
    case .Request:
        return .BeforeRequestSent
    case .Response:
        return .ResponseStarted
    @unknown default:
        return .ResponseStarted
    }
}

private func toInterceptionErrorType(
    _ errorType: Inspector.`Protocol`.Network.ResourceErrorType
) -> Inspector.NetworkInterceptionErrorType {
    switch errorType {
    case .General:
        return .General
    case .AccessControl:
        return .AccessControl
    case .Cancellation:
        return .Cancellation
    case .Timeout:
        return .Timeout
    @unknown default:
        return .General
    }
}

private func missingPendingInterceptError(_ phase: Inspector.NetworkInterceptionPhase) -> Swift.String {
    phase == .BeforeRequestSent
        ? "Missing pending intercept request for given requestId"
        : "Missing pending intercept response for given requestId"
}

private func makeCxxHeaderPairs(_ pairs: [HeaderPairValue]) -> Inspector.ProxyingNetworkAgent.SwiftHeaderPairVector {
    var result = Inspector.ProxyingNetworkAgent.SwiftHeaderPairVector()
    for pair in pairs {
        result.append(
            consuming: Inspector.ProxyingNetworkAgent.SwiftHeaderPair(
                name: WTF.String(fromUTF8: pair.name),
                value: WTF.String(fromUTF8: pair.value)
            )
        )
    }
    return result
}

private func makeInterceptPattern(
    url: Swift.String,
    stage: Inspector.`Protocol`.Network.NetworkStage,
    hasCaseSensitive: Bool,
    caseSensitive: Bool,
    hasIsRegex: Bool,
    isRegex: Bool
) -> InterceptPatternValue {
    InterceptPatternValue(
        phase: toInterceptionPhase(stage),
        url: url,
        caseSensitive: hasCaseSensitive ? caseSensitive : true,
        isRegex: hasIsRegex ? isRegex : false
    )
}

private func resolveInterceptionSpec(
    stateID: UInt64,
    requestID: Swift.String,
    phase: Inspector.NetworkInterceptionPhase,
    action: Inspector.NetworkInterceptionAction,
    hasURL: Bool = false,
    url: Swift.String = "",
    method: Swift.String = "",
    hasHeaders: Bool = false,
    headers: Inspector.ProxyingNetworkAgent.SwiftHeaderPairVector = .init(),
    hasBody: Bool = false,
    bodyContent: Swift.String = "",
    bodyBase64Encoded: Bool = false,
    hasStatusCode: Bool = false,
    statusCode: Int32 = 0,
    reasonPhrase: Swift.String = "",
    mimeType: Swift.String = "",
    errorType: Inspector.NetworkInterceptionErrorType = .General
) -> Inspector.ProxyingNetworkAgent.SwiftInterceptionResolutionSpec {
    var spec = Inspector.ProxyingNetworkAgent.SwiftInterceptionResolutionSpec()

    // Like InspectorNetworkAgent, a paused response can only go on or be replaced, never failed.
    if phase == .ResponseStarted && action == .Fail {
        spec.errorString = WTF.String(fromUTF8: "Unable to fail an intercepted response")
        return spec
    }

    let resourceID: ScopedResourceIDValue? = networkAgentStateTable.withLock { table in
        guard var state = table.states[stateID] else {
            return nil
        }
        let removed: ScopedResourceIDValue?
        if phase == .BeforeRequestSent {
            removed = state.pendingInterceptRequests.removeValue(forKey: requestID)
        } else {
            removed = state.pendingInterceptResponses.removeValue(forKey: requestID)
        }
        table.states[stateID] = state
        return removed
    }

    guard let resourceID else {
        spec.errorString = WTF.String(fromUTF8: missingPendingInterceptError(phase))
        return spec
    }

    spec.valid = true
    spec.processID = resourceID.processID
    spec.objectID = resourceID.objectID
    spec.phase = phase
    spec.action = action
    spec.hasURL = hasURL
    spec.url = WTF.String(fromUTF8: url)
    spec.method = WTF.String(fromUTF8: method)
    spec.hasHeaders = hasHeaders
    spec.headers = headers
    spec.hasBody = hasBody
    spec.bodyContent = WTF.String(fromUTF8: bodyContent)
    spec.bodyBase64Encoded = bodyBase64Encoded
    spec.hasStatusCode = hasStatusCode
    spec.statusCode = statusCode
    spec.reasonPhrase = WTF.String(fromUTF8: reasonPhrase)
    spec.mimeType = WTF.String(fromUTF8: mimeType)
    spec.errorType = errorType
    return spec
}

// MARK: - C++ Exposed State and Protocol Functions

@_expose(Cxx)
@used
func createProxyingNetworkAgentState() -> UInt64 {
    networkAgentStateTable.withLock { table in
        let id = table.nextID
        table.nextID &+= 1
        table.states[id] = ProxyingNetworkAgentState()
        return id
    }
}

@_expose(Cxx)
@used
func destroyProxyingNetworkAgentState(
    _ stateID: UInt64
) -> Inspector.ProxyingNetworkAgent.SwiftProcessPageEntryVector {
    let entries: [ProcessPageKey] = networkAgentStateTable.withLock { table in
        guard let state = table.states.removeValue(forKey: stateID) else {
            return []
        }
        return Array(state.instrumentedProcessPageCounts.keys)
    }
    var result = Inspector.ProxyingNetworkAgent.SwiftProcessPageEntryVector()
    for entry in entries {
        result.append(
            consuming: Inspector.ProxyingNetworkAgent.SwiftProcessPageEntry(
                processID: entry.processID,
                pageID: entry.pageID
            )
        )
    }
    return result
}

@_expose(Cxx)
@used
func proxyingNetworkAgentIsProcessPageInstrumented(
    _ stateID: UInt64,
    _ processID: UInt64,
    _ pageID: UInt64
) -> Bool {
    networkAgentStateTable.withLock { table in
        table.states[stateID]?
            .instrumentedProcessPageCounts[
                ProcessPageKey(processID: processID, pageID: pageID)
            ] != nil
    }
}

@_expose(Cxx)
@used
func proxyingNetworkAgentToProtocolResourceType(
    _ type: Inspector.ResourceType
) -> Inspector.`Protocol`.Page.ResourceType {
    switch type {
    case .Document:
        return .Document
    case .StyleSheet:
        return .StyleSheet
    case .Image:
        return .Image
    case .Font:
        return .Font
    case .Script:
        return .Script
    case .XHR:
        return .XHR
    case .Fetch:
        return .Fetch
    case .Ping:
        return .Ping
    case .Beacon:
        return .Beacon
    case .WebSocket:
        return .WebSocket
    #if ENABLE_APPLICATION_MANIFEST
    case .ApplicationManifest:
        return .Other
    #endif
    case .EventSource:
        return .EventSource
    case .Other:
        return .Other
    @unknown default:
        return .Other
    }
}

@_expose(Cxx)
@used
func proxyingNetworkAgentToProtocolResponseSource(
    _ source: WebCore.ResourceResponseBase.Source
) -> Inspector.`Protocol`.Network.Response.Source {
    switch source {
    case .DOMCache, .LegacyApplicationCachePlaceholder, .Unknown:
        return .Unknown
    case .Network:
        return .Network
    case .MemoryCache, .MemoryCacheAfterValidation:
        return .MemoryCache
    case .DiskCache, .DiskCacheAfterValidation:
        return .DiskCache
    case .ServiceWorker:
        return .ServiceWorker
    case .InspectorOverride:
        return .InspectorOverride
    @unknown default:
        return .Unknown
    }
}

// Raw monotonic seconds, not seconds elapsed on an InspectorEnvironment stopwatch: timestamps here
// come from several WebContent processes and have to share an epoch to land on one waterfall. See
// ResourceUtilities::buildObjectForTiming.
@_expose(Cxx)
@used
func proxyingNetworkAgentMonotonicTimeToProtocolSeconds(_ time: WTF.MonotonicTime) -> Double {
    time.secondsSinceEpoch().value()
}

// An empty error string on a reply is the AsyncReplyError synthesized on connection loss (the
// target WebProcess is gone); report that explicitly instead of surfacing it to the frontend as a
// spurious success. A non-empty error is a genuine backend failure and is forwarded verbatim.
@_expose(Cxx)
@used
func proxyingNetworkAgentReplyFailureString(_ replyError: consuming WTF.String) -> WTF.String {
    if !replyError.isEmpty() {
        return replyError
    }
    return WTF.String(fromUTF8: "Target WebProcess for requestId is no longer available")
}

@_expose(Cxx)
@used
func proxyingNetworkAgentFrameReplyFailureString(_ replyError: consuming WTF.String) -> WTF.String {
    if !replyError.isEmpty() {
        return replyError
    }
    return WTF.String(fromUTF8: "Target WebProcess for frameId is no longer available")
}

@_expose(Cxx)
@used
func proxyingNetworkAgentParseRequestID(
    _ requestID: consuming WTF.String
) -> Inspector.ProxyingNetworkAgent.SwiftParsedProcessObject {
    var result = Inspector.ProxyingNetworkAgent.SwiftParsedProcessObject()
    guard let (processID, resourceID) = parseTwoUInt64Segments(requestID.description, prefix: "request-") else {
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
func proxyingNetworkAgentParseFrameID(
    _ frameID: consuming WTF.String
) -> Inspector.ProxyingNetworkAgent.SwiftParsedProcessObject {
    var result = Inspector.ProxyingNetworkAgent.SwiftParsedProcessObject()
    guard let (processID, rawFrameID) = parseTwoUInt64Segments(frameID.description, prefix: "frame-"),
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
func proxyingNetworkAgentParseWebSocketRequestID(
    _ requestID: consuming WTF.String
) -> Inspector.ProxyingNetworkAgent.SwiftParsedProcessObject {
    var result = Inspector.ProxyingNetworkAgent.SwiftParsedProcessObject()
    guard let (processID, channelID) = parseTwoUInt64Segments(requestID.description, prefix: "websocket-"),
        processID != 0 && processID != UInt64.max,
        channelID != 0
    else {
        result.errorString = WTF.String(fromUTF8: "Missing web socket for given requestId")
        return result
    }
    result.valid = true
    result.processID = processID
    result.objectID = channelID
    return result
}

@_expose(Cxx)
@used
func proxyingNetworkAgentProtocolRequestID(_ processID: UInt64, _ resourceID: UInt64) -> WTF.String {
    WTF.String(fromUTF8: protocolRequestID(processID: processID, resourceID: resourceID))
}

@_expose(Cxx)
@used
func proxyingNetworkAgentProtocolFrameID(_ frameID: UInt64, _ processID: UInt64) -> WTF.String {
    WTF.String(fromUTF8: protocolFrameID(frameID: frameID, processID: processID))
}

@_expose(Cxx)
@used
func proxyingNetworkAgentProtocolWebSocketRequestID(_ processID: UInt64, _ channelID: UInt64) -> WTF.String {
    WTF.String(fromUTF8: protocolWebSocketRequestID(processID: processID, channelID: channelID))
}

@_expose(Cxx)
@used
func proxyingNetworkAgentActiveInterceptPatterns(
    _ stateID: UInt64,
    _ siteIsolationEnabled: Bool
) -> Inspector.ProxyingNetworkAgent.SwiftInterceptPatternVector {
    let patterns: [InterceptPatternValue] = networkAgentStateTable.withLock { table in
        guard let state = table.states[stateID], state.interceptionEnabled && siteIsolationEnabled else {
            return []
        }
        return state.interceptPatterns
    }
    var result = Inspector.ProxyingNetworkAgent.SwiftInterceptPatternVector()
    for pattern in patterns {
        result.append(
            consuming: Inspector.ProxyingNetworkAgent.SwiftInterceptPattern(
                phase: pattern.phase,
                url: WTF.String(fromUTF8: pattern.url),
                caseSensitive: pattern.caseSensitive,
                isRegex: pattern.isRegex
            )
        )
    }
    return result
}

@_expose(Cxx)
@used
func proxyingNetworkAgentSetInterceptionEnabled(_ stateID: UInt64, _ enabled: Bool) -> Bool {
    networkAgentStateTable.withLock { table in
        guard var state = table.states[stateID] else {
            return false
        }
        if state.interceptionEnabled == enabled {
            return false
        }
        state.interceptionEnabled = enabled
        table.states[stateID] = state
        return true
    }
}

@_expose(Cxx)
@used
func proxyingNetworkAgentAddInterception(
    _ stateID: UInt64,
    _ url: consuming WTF.String,
    _ stage: Inspector.`Protocol`.Network.NetworkStage,
    _ hasCaseSensitive: Bool,
    _ caseSensitive: Bool,
    _ hasIsRegex: Bool,
    _ isRegex: Bool
) -> WTF.String {
    let pattern = makeInterceptPattern(
        url: url.description,
        stage: stage,
        hasCaseSensitive: hasCaseSensitive,
        caseSensitive: caseSensitive,
        hasIsRegex: hasIsRegex,
        isRegex: isRegex
    )
    let added = networkAgentStateTable.withLock { table in
        guard var state = table.states[stateID] else {
            return false
        }
        if state.interceptPatterns.contains(pattern) {
            return false
        }
        state.interceptPatterns.append(pattern)
        table.states[stateID] = state
        return true
    }
    return added
        ? WTF.String()
        : WTF.String(fromUTF8: "Intercept for given url, given isRegex, and given stage already exists")
}

@_expose(Cxx)
@used
func proxyingNetworkAgentRemoveInterception(
    _ stateID: UInt64,
    _ url: consuming WTF.String,
    _ stage: Inspector.`Protocol`.Network.NetworkStage,
    _ hasCaseSensitive: Bool,
    _ caseSensitive: Bool,
    _ hasIsRegex: Bool,
    _ isRegex: Bool
) -> WTF.String {
    let pattern = makeInterceptPattern(
        url: url.description,
        stage: stage,
        hasCaseSensitive: hasCaseSensitive,
        caseSensitive: caseSensitive,
        hasIsRegex: hasIsRegex,
        isRegex: isRegex
    )
    let removed = networkAgentStateTable.withLock { table in
        guard var state = table.states[stateID] else {
            return false
        }
        let previousCount = state.interceptPatterns.count
        state.interceptPatterns.removeAll { $0 == pattern }
        table.states[stateID] = state
        return state.interceptPatterns.count != previousCount
    }
    return removed
        ? WTF.String()
        : WTF.String(fromUTF8: "Missing intercept for given url, given isRegex, and given stage")
}

@_expose(Cxx)
@used
func proxyingNetworkAgentRecordInterceptedRequest(
    _ stateID: UInt64,
    _ processID: UInt64,
    _ objectID: UInt64
) -> WTF.String {
    let requestID = protocolRequestID(processID: processID, resourceID: objectID)
    let recorded = networkAgentStateTable.withLock { table in
        guard var state = table.states[stateID], state.enabled && state.interceptionEnabled else {
            return false
        }
        state.pendingInterceptRequests[requestID] = ScopedResourceIDValue(
            processID: processID,
            objectID: objectID
        )
        table.states[stateID] = state
        return true
    }
    return recorded ? WTF.String(fromUTF8: requestID) : WTF.String()
}

@_expose(Cxx)
@used
func proxyingNetworkAgentRecordInterceptedResponse(
    _ stateID: UInt64,
    _ processID: UInt64,
    _ objectID: UInt64
) -> WTF.String {
    let requestID = protocolRequestID(processID: processID, resourceID: objectID)
    let recorded = networkAgentStateTable.withLock { table in
        guard var state = table.states[stateID], state.enabled && state.interceptionEnabled else {
            return false
        }
        state.pendingInterceptResponses[requestID] = ScopedResourceIDValue(
            processID: processID,
            objectID: objectID
        )
        table.states[stateID] = state
        return true
    }
    return recorded ? WTF.String(fromUTF8: requestID) : WTF.String()
}

@_expose(Cxx)
@used
func proxyingNetworkAgentCheckPendingIntercept(
    _ stateID: UInt64,
    _ requestID: consuming WTF.String,
    _ phase: Inspector.NetworkInterceptionPhase
) -> WTF.String {
    let requestIDText = requestID.description
    let hasPending = networkAgentStateTable.withLock { table in
        guard let state = table.states[stateID] else {
            return false
        }
        return phase == .BeforeRequestSent
            ? state.pendingInterceptRequests[requestIDText] != nil
            : state.pendingInterceptResponses[requestIDText] != nil
    }
    return hasPending ? WTF.String() : WTF.String(fromUTF8: missingPendingInterceptError(phase))
}

@_expose(Cxx)
@used
func proxyingNetworkAgentSetExtraHTTPHeaders(
    _ stateID: UInt64,
    _ headers: Inspector.ProxyingNetworkAgent.SwiftHeaderPairVector
) {
    var pairs: [HeaderPairValue] = []
    pairs.reserveCapacity(headers.size())
    for index in 0..<headers.size() {
        let entry = headers[index]
        pairs.append(HeaderPairValue(name: entry.name.description, value: entry.value.description))
    }

    networkAgentStateTable.withLock { table in
        guard var state = table.states[stateID] else {
            return
        }
        state.extraRequestHeaders = pairs
        table.states[stateID] = state
    }
}

@_expose(Cxx)
@used
func proxyingNetworkAgentInterceptContinue(
    _ stateID: UInt64,
    _ requestID: consuming WTF.String,
    _ stage: Inspector.`Protocol`.Network.NetworkStage
) -> Inspector.ProxyingNetworkAgent.SwiftInterceptionResolutionSpec {
    resolveInterceptionSpec(
        stateID: stateID,
        requestID: requestID.description,
        phase: toInterceptionPhase(stage),
        action: .Continue
    )
}

@_expose(Cxx)
@used
func proxyingNetworkAgentInterceptWithRequest(
    _ stateID: UInt64,
    _ requestID: consuming WTF.String,
    _ url: consuming WTF.String,
    _ method: consuming WTF.String,
    _ hasHeaders: Bool,
    _ headers: Inspector.ProxyingNetworkAgent.SwiftHeaderPairVector,
    _ postData: consuming WTF.String
) -> Inspector.ProxyingNetworkAgent.SwiftInterceptionResolutionSpec {
    let requestIDText = requestID.description
    let hasPending = networkAgentStateTable.withLock { table in
        table.states[stateID]?.pendingInterceptRequests[requestIDText] != nil
    }
    if !hasPending {
        var spec = Inspector.ProxyingNetworkAgent.SwiftInterceptionResolutionSpec()
        spec.errorString = WTF.String(fromUTF8: missingPendingInterceptError(.BeforeRequestSent))
        return spec
    }

    return resolveInterceptionSpec(
        stateID: stateID,
        requestID: requestIDText,
        phase: .BeforeRequestSent,
        action: .Continue,
        hasURL: !url.isNull(),
        url: url.description,
        method: method.isNull() ? "" : method.description,
        hasHeaders: hasHeaders,
        headers: headers,
        hasBody: !postData.isNull(),
        bodyContent: postData.isNull() ? "" : postData.description,
        bodyBase64Encoded: true
    )
}

@_expose(Cxx)
@used
func proxyingNetworkAgentInterceptWithResponse(
    _ stateID: UInt64,
    _ requestID: consuming WTF.String,
    _ content: consuming WTF.String,
    _ base64Encoded: Bool,
    _ mimeType: consuming WTF.String,
    _ hasStatus: Bool,
    _ status: Int32,
    _ statusText: consuming WTF.String,
    _ hasHeaders: Bool,
    _ headers: Inspector.ProxyingNetworkAgent.SwiftHeaderPairVector
) -> Inspector.ProxyingNetworkAgent.SwiftInterceptionResolutionSpec {
    let requestIDText = requestID.description
    let hasPending = networkAgentStateTable.withLock { table in
        table.states[stateID]?.pendingInterceptResponses[requestIDText] != nil
    }
    if !hasPending {
        var spec = Inspector.ProxyingNetworkAgent.SwiftInterceptionResolutionSpec()
        spec.errorString = WTF.String(fromUTF8: missingPendingInterceptError(.ResponseStarted))
        return spec
    }

    return resolveInterceptionSpec(
        stateID: stateID,
        requestID: requestIDText,
        phase: .ResponseStarted,
        action: .Fulfill,
        hasHeaders: hasHeaders,
        headers: headers,
        hasBody: true,
        bodyContent: content.description,
        bodyBase64Encoded: base64Encoded,
        hasStatusCode: hasStatus,
        statusCode: status,
        reasonPhrase: statusText.isNull() ? "" : statusText.description,
        mimeType: mimeType.isNull() ? "" : mimeType.description
    )
}

@_expose(Cxx)
@used
func proxyingNetworkAgentInterceptRequestWithResponse(
    _ stateID: UInt64,
    _ requestID: consuming WTF.String,
    _ content: consuming WTF.String,
    _ base64Encoded: Bool,
    _ mimeType: consuming WTF.String,
    _ status: Int32,
    _ statusText: consuming WTF.String,
    _ headers: Inspector.ProxyingNetworkAgent.SwiftHeaderPairVector
) -> Inspector.ProxyingNetworkAgent.SwiftInterceptionResolutionSpec {
    let requestIDText = requestID.description
    let hasPending = networkAgentStateTable.withLock { table in
        table.states[stateID]?.pendingInterceptRequests[requestIDText] != nil
    }
    if !hasPending {
        var spec = Inspector.ProxyingNetworkAgent.SwiftInterceptionResolutionSpec()
        spec.errorString = WTF.String(fromUTF8: missingPendingInterceptError(.BeforeRequestSent))
        return spec
    }

    return resolveInterceptionSpec(
        stateID: stateID,
        requestID: requestIDText,
        phase: .BeforeRequestSent,
        action: .Fulfill,
        hasHeaders: true,
        headers: headers,
        hasBody: true,
        bodyContent: content.description,
        bodyBase64Encoded: base64Encoded,
        hasStatusCode: true,
        statusCode: status,
        reasonPhrase: statusText.description,
        mimeType: mimeType.description
    )
}

@_expose(Cxx)
@used
func proxyingNetworkAgentInterceptRequestWithError(
    _ stateID: UInt64,
    _ requestID: consuming WTF.String,
    _ errorType: Inspector.`Protocol`.Network.ResourceErrorType
) -> Inspector.ProxyingNetworkAgent.SwiftInterceptionResolutionSpec {
    resolveInterceptionSpec(
        stateID: stateID,
        requestID: requestID.description,
        phase: .BeforeRequestSent,
        action: .Fail,
        errorType: toInterceptionErrorType(errorType)
    )
}

// MARK: - ProxyingNetworkAgent @cxx @implementation

extension Inspector.ProxyingNetworkAgent {
    @cxx
    @implementation
    func isEnabled() -> Bool {
        networkAgentStateTable.withLock { table in
            table.states[swiftStateID()]?.enabled ?? false
        }
    }

    @cxx
    @implementation
    func enableInstrumentationForProcess(_ webProcess: WebKit.WebProcessProxy, _ pageID: WebCore.PageIdentifier) {
        let rawPageID = pageID.toUInt64()
        let key = ProcessPageKey(processID: webProcess.coreProcessIdentifier().toUInt64(), pageID: rawPageID)
        let stateID = swiftStateID()

        let (shouldRegister, extraHeaders, cachingDisabled): (Bool, [HeaderPairValue], Bool) =
            networkAgentStateTable.withLock { table in
                guard var state = table.states[stateID] else {
                    return (false, [], false)
                }
                let nextCount = (state.instrumentedProcessPageCounts[key] ?? 0) &+ 1
                state.instrumentedProcessPageCounts[key] = nextCount
                table.states[stateID] = state
                if nextCount > 1 {
                    return (false, [], false)
                }
                return (true, state.extraRequestHeaders, state.resourceCachingDisabled)
            }

        guard shouldRegister else {
            return
        }

        registerProcessAndEnableInstrumentation(webProcess, rawPageID)

        // Catch a newly-instrumented process up to the latched network overrides.
        if !extraHeaders.isEmpty {
            sendExtraHTTPHeadersToProcess(webProcess, rawPageID, makeCxxHeaderPairs(extraHeaders))
        }
        if cachingDisabled {
            sendResourceCachingDisabledToProcess(webProcess, rawPageID, true)
        }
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
        let key = ProcessPageKey(processID: processID, pageID: rawPageID)
        let stateID = swiftStateID()

        let (shouldUnregister, shouldUnpinProcess): (Bool, Bool) = networkAgentStateTable.withLock { table in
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
            if !stillHasRegistrations {
                // Its loads no longer report to us, so a paused one can't be resolved through this agent.
                state.pendingInterceptRequests = state.pendingInterceptRequests.filter { $0.value.processID != processID }
                state.pendingInterceptResponses = state.pendingInterceptResponses.filter {
                    $0.value.processID != processID
                }
            }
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
        // FIXME: <https://webkit.org/b/308890> Only needed under Site Isolation; without it,
        // InspectorNetworkAgent in the single WebContent process handles network events.
        guard isSiteIsolationEnabled() else {
            return
        }

        let stateID = swiftStateID()
        let didEnable = networkAgentStateTable.withLock { table in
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
    func continuePendingInterceptions() {
        let stateID = swiftStateID()
        let (pendingRequests, pendingResponses): ([ScopedResourceIDValue], [ScopedResourceIDValue]) =
            networkAgentStateTable.withLock { table in
                guard var state = table.states[stateID] else {
                    return ([], [])
                }
                let requests = Array(state.pendingInterceptRequests.values)
                let responses = Array(state.pendingInterceptResponses.values)
                state.pendingInterceptRequests.removeAll()
                state.pendingInterceptResponses.removeAll()
                table.states[stateID] = state
                return (requests, responses)
            }

        for resourceID in pendingRequests {
            resolveNetworkInterceptionOnPage(resourceID.processID, resourceID.objectID, .BeforeRequestSent)
        }
        for resourceID in pendingResponses {
            resolveNetworkInterceptionOnPage(resourceID.processID, resourceID.objectID, .ResponseStarted)
        }
    }

    @cxx
    @implementation
    func disableImpl() {
        // Web Inspector's interception patterns go away with the domain, and the loads it paused go on
        // unchanged. Other consumers keep theirs. Mirrors InspectorNetworkAgent::disable(). This comes
        // before the early return because the interception commands do not require Network.enable, so
        // patterns can be in place while the domain is not enabled.
        continuePendingInterceptions()

        let stateID = swiftStateID()
        networkAgentStateTable.withLock { table in
            guard var state = table.states[stateID] else {
                return
            }
            state.interceptionEnabled = false
            state.interceptPatterns.removeAll()
            table.states[stateID] = state
        }
        updateInterceptPatternsNow()

        let entriesToDisable: [ProcessPageKey]? = networkAgentStateTable.withLock { table in
            guard var state = table.states[stateID], state.enabled else {
                return nil
            }
            state.enabled = false
            let entries = Array(state.instrumentedProcessPageCounts.keys)
            state.instrumentedProcessPageCounts.removeAll()
            // Reset latched Network overrides. This agent outlives frontend disconnect/reconnect, so a
            // future frontend must not inherit stale state; the WebProcess side is undone by the
            // DisableNetworkInstrumentation messages below. Mirrors InspectorNetworkAgent::disable().
            state.extraRequestHeaders.removeAll()
            state.resourceCachingDisabled = false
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
        resetEmulatedConditions()
    }

    @cxx
    @implementation
    func setResourceCachingDisabledImpl(_ disabled: Bool) {
        let stateID = swiftStateID()
        networkAgentStateTable.withLock { table in
            guard var state = table.states[stateID] else {
                return
            }
            state.resourceCachingDisabled = disabled
            table.states[stateID] = state
        }

        broadcastResourceCachingDisabled(disabled)
    }

    @cxx
    @implementation
    func setEmulatedConditionsImpl(
        _ hasBandwidth: Bool,
        _ bandwidth: Int32,
        _ hasLatency: Bool,
        _ latency: Int32
    ) -> WTF.String {
        if hasBandwidth && bandwidth < 0 {
            return WTF.String(fromUTF8: "bandwidth cannot be negative")
        }
        if hasLatency && latency < 0 {
            return WTF.String(fromUTF8: "latency cannot be negative")
        }

        applyEmulatedConditions(
            hasBandwidth,
            hasBandwidth ? UInt64(bandwidth) : 0,
            hasLatency ? latency : 0
        )
        return WTF.String()
    }

    @cxx
    @implementation
    func dataReceived(
        _ resourceID: Inspector.ResourceID,
        _ dataLength: Int32,
        _ encodedDataLength: Int32,
        _ timestamp: Double
    ) {
        guard isEnabled() else {
            return
        }

        let requestID = protocolRequestID(
            processID: resourceID.processIdentifier().toUInt64(),
            resourceID: Inspector.ProxyingNetworkAgent.resourceIDObjectValue(resourceID)
        )
        sendDataReceivedToFrontend(WTF.String(fromUTF8: requestID), timestamp, dataLength, encodedDataLength)
    }

    @cxx
    @implementation
    func handleLoadingFailed(
        _ resourceID: Inspector.ResourceID,
        _ timestamp: Double,
        _ errorText: WTF.String,
        _ canceled: Bool
    ) {
        let stateID = swiftStateID()
        let requestID = protocolRequestID(
            processID: resourceID.processIdentifier().toUInt64(),
            resourceID: Inspector.ProxyingNetworkAgent.resourceIDObjectValue(resourceID)
        )

        let enabled = networkAgentStateTable.withLock { table in
            guard var state = table.states[stateID], state.enabled else {
                return false
            }
            // A paused load that fails (for example, its frame went away) has nothing left to resolve.
            state.pendingInterceptRequests.removeValue(forKey: requestID)
            state.pendingInterceptResponses.removeValue(forKey: requestID)
            table.states[stateID] = state
            return true
        }
        guard enabled else {
            return
        }

        sendLoadingFailedToFrontend(WTF.String(fromUTF8: requestID), timestamp, errorText, canceled)
    }
}
