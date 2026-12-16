// Copyright (C) 2012-2026 Apple Inc. All rights reserved.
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

import WebKit_Internal

// Swift receiver side of NetworkProcessProxy's messages (the receiver's SwiftImplementation). Each body does what the
// C++ handler it replaced did (NetworkProcessProxy.cpp at 1aaf47a0), in the same order, with the same reply on every
// path. Arguments the generator cannot map are IPC::CxxDecodedArgument<T> holders; IPC.takeDecoded(_:) takes each one's
// value once. A parameter C++ takes by rvalue reference is passed `consuming:`, a CompletionHandler is made from a
// closure or a continuation (`consuming: .init(continuation)`), and a handler the C++ passes on is held in a ~Copyable
// local. A reply the C++ completion handler sent later is awaited here, so the generated receiver sends the reply when
// the handler's completion handler would have run.

private func wtfString(_ string: String?) -> WTF.String {
    guard let string else {
        return WTF.String()
    }
    return WTF.String(string)
}

private func ipcPermissionState(_ state: WebCore.PermissionState) -> IPCTypes.PermissionState {
    switch state {
    case .Granted: .granted
    case .Denied: .denied
    case .Prompt: .prompt
    @unknown default: preconditionFailure("unreachable")
    }
}

private func ipcDomain(_ domain: WebCore.RegistrableDomain) -> IPCTypes.RegistrableDomain {
    IPCTypes.RegistrableDomain(string: IPCCoding.WTFString.swiftString(WebKit.ResourceLoadStatisticsStore.string(domain)))
}

// FIXME: (rdar://193769594) WebsiteDataStore::client() is a LIFETIME_BOUND accessor of a shared reference that returns a shared
// reference, which makes every Swift call unsafe.
private func client(of store: WebKit.WebsiteDataStore) -> WebKit.WebsiteDataStoreClient {
    // Safe because the caller holds the store, which owns the client, for the whole call; only the client, which Swift retains, escapes.
    unsafe store.client()
}

// What C++'s CallbackAggregator is: runs its completion when the last holder lets go, which a holder that was never
// called back does too.
private final class LastReleaseCompletion {
    private let continuation: CheckedContinuation<Void, Never>

    init(_ continuation: CheckedContinuation<Void, Never>) {
        self.continuation = continuation
    }

    deinit {
        continuation.resume()
    }
}

// What C++'s one lambda owned: the challenge is moved into whichever of the two callbacks runs, not copied into both.
private final class ChallengeHolder<Challenge> {
    private var challenge: Challenge?

    init(_ challenge: consuming Challenge) {
        self.challenge = Optional(consume challenge)
    }

    func take() -> Challenge? {
        challenge.take()
    }
}

@MainActor
extension WebKit.NetworkProcessProxy {
    func didReceiveAuthenticationChallenge(
        connection: IPC.Connection,
        sessionID: IPCTypes.SessionID,
        pageID: CxxDecodedArguments.NetworkProcessProxy.DidReceiveAuthenticationChallengePageID,
        topOrigin: CxxDecodedArguments.NetworkProcessProxy.DidReceiveAuthenticationChallengeTopOrigin,
        challenge: CxxDecodedArguments.NetworkProcessProxy.DidReceiveAuthenticationChallengeChallenge,
        negotiatedLegacyTLS: Bool,
        challengeID: CxxDecodedArguments.NetworkProcessProxy.DidReceiveAuthenticationChallengeChallengeID
    ) {
        let sessionID = PAL.SessionID(sessionID.toUInt64)
        let pageID = IPC.takeDecoded(pageID)
        let topOrigin = Optional(fromCxx: IPC.takeDecoded(topOrigin))
        let coreChallenge = IPC.takeDecoded(challenge)
        let challengeID = IPC.takeDecoded(challengeID)
        let authenticationChallenge = WebKit.createAuthenticationChallengeProxy(self, sessionID, consuming: coreChallenge, challengeID)

        if let page = WebKit.WebProcessProxy.webPage(pageID) {
            page.didReceiveAuthenticationChallengeProxy(consuming: authenticationChallenge, negotiatedLegacyTLS ? .Yes : .No)
            return
        }
        guard let topOrigin else {
            WebKit.rejectProtectionSpaceAndContinue(authenticationChallenge.ptr())
            return
        }
        let weakThis = WebKit.WeakPtrNetworkProcessProxy(self, .Yes)
        let challengeHolder = ChallengeHolder(authenticationChallenge)
        // C++'s one callback takes a WebPageProxy*, null when there is none, which Swift cannot test: the wrapper calls one of two.
        WebKit.withMostVisibleWebPage(
            sessionID,
            topOrigin,
            consuming: .init { page in
                guard let protectedThis = weakThis.get(), let authenticationChallenge = challengeHolder.take() else {
                    return
                }
                withExtendedLifetime(protectedThis) {
                    page.ptr().didReceiveAuthenticationChallengeProxy(consuming: authenticationChallenge, negotiatedLegacyTLS ? .Yes : .No)
                }
            },
            consuming: .init {
                guard let protectedThis = weakThis.get(), let authenticationChallenge = challengeHolder.take() else {
                    return
                }
                protectedThis.processAuthenticationChallenge(sessionID, consuming: authenticationChallenge)
            }
        )
    }

    func negotiatedLegacyTLS(
        connection: IPC.Connection,
        pageID: CxxDecodedArguments.NetworkProcessProxy.NegotiatedLegacyTLSPageID
    ) {
        if let page = WebKit.WebProcessProxy.webPage(IPC.takeDecoded(pageID)) {
            page.negotiatedLegacyTLS()
        }
    }

    func didNegotiateModernTLS(
        connection: IPC.Connection,
        pageID: CxxDecodedArguments.NetworkProcessProxy.DidNegotiateModernTLSPageID,
        url: CxxDecodedArguments.NetworkProcessProxy.DidNegotiateModernTLSUrl
    ) {
        let url = IPC.takeDecoded(url)
        if let page = WebKit.WebProcessProxy.webPage(IPC.takeDecoded(pageID)) {
            page.didNegotiateModernTLS(url)
        }
    }

    func didBlockLoadToKnownTracker(
        connection: IPC.Connection,
        pageID: CxxDecodedArguments.NetworkProcessProxy.DidBlockLoadToKnownTrackerPageID,
        url: CxxDecodedArguments.NetworkProcessProxy.DidBlockLoadToKnownTrackerUrl
    ) {
        let url = IPC.takeDecoded(url)
        if let page = WebKit.WebProcessProxy.webPage(IPC.takeDecoded(pageID)) {
            page.didBlockLoadToKnownTracker(url)
        }
    }

    func processHasUnresponseServiceWorker(
        connection: IPC.Connection,
        processIdentifier: CxxDecodedArguments.NetworkProcessProxy.ProcessHasUnresponseServiceWorkerProcessIdentifier
    ) {
        if let process = WebKit.WebProcessProxy.processForIdentifier(IPC.takeDecoded(processIdentifier)).get() {
            process.endServiceWorkerBackgroundProcessing()
            process.disableRemoteWorkers(WebKit.RemoteWorkerTypeOptionSet(.ServiceWorker))
        }
    }

    // FIXME: We do this null-check because by the time the decision to log is made, the page may be gone. We should refactor to avoid this,
    // but for now we simply drop the message in the rare case this happens.
    func logDiagnosticMessage(
        connection: IPC.Connection,
        pageID: CxxDecodedArguments.NetworkProcessProxy.LogDiagnosticMessagePageID,
        message: String?,
        description: String?,
        shouldSample: CxxDecodedArguments.NetworkProcessProxy.LogDiagnosticMessageShouldSample
    ) {
        let shouldSample = IPC.takeDecoded(shouldSample)
        if let page = WebKit.WebProcessProxy.webPage(IPC.takeDecoded(pageID)) {
            page.logDiagnosticMessage(wtfString(message), wtfString(description), shouldSample)
        }
    }

    func logDiagnosticMessageWithResult(
        connection: IPC.Connection,
        pageID: CxxDecodedArguments.NetworkProcessProxy.LogDiagnosticMessageWithResultPageID,
        message: String?,
        description: String?,
        result: UInt32,
        shouldSample: CxxDecodedArguments.NetworkProcessProxy.LogDiagnosticMessageWithResultShouldSample
    ) {
        let shouldSample = IPC.takeDecoded(shouldSample)
        if let page = WebKit.WebProcessProxy.webPage(IPC.takeDecoded(pageID)) {
            page.logDiagnosticMessageWithResult(wtfString(message), wtfString(description), result, shouldSample)
        }
    }

    func logDiagnosticMessageWithValue(
        connection: IPC.Connection,
        pageID: CxxDecodedArguments.NetworkProcessProxy.LogDiagnosticMessageWithValuePageID,
        message: String?,
        description: String?,
        value: Double,
        significantFigures: UInt32,
        shouldSample: CxxDecodedArguments.NetworkProcessProxy.LogDiagnosticMessageWithValueShouldSample
    ) {
        let shouldSample = IPC.takeDecoded(shouldSample)
        if let page = WebKit.WebProcessProxy.webPage(IPC.takeDecoded(pageID)) {
            page.logDiagnosticMessageWithValue(wtfString(message), wtfString(description), value, significantFigures, shouldSample)
        }
    }

    func logTestingEvent(
        connection: IPC.Connection,
        sessionID: IPCTypes.SessionID,
        event: String?
    ) {
        if let websiteDataStore = websiteDataStoreFromSessionID(PAL.SessionID(sessionID.toUInt64)) {
            websiteDataStore.logTestingEvent(wtfString(event))
        }
    }

    func requestStorageAccessConfirm(
        connection: IPC.Connection,
        pageID: CxxDecodedArguments.NetworkProcessProxy.RequestStorageAccessConfirmPageID,
        frameID: CxxDecodedArguments.NetworkProcessProxy.RequestStorageAccessConfirmFrameID,
        subFrameDomain: CxxDecodedArguments.NetworkProcessProxy.RequestStorageAccessConfirmSubFrameDomain,
        topFrameDomain: CxxDecodedArguments.NetworkProcessProxy.RequestStorageAccessConfirmTopFrameDomain,
        organizationStorageAccessPromptQuirk: CxxDecodedArguments.NetworkProcessProxy
            .RequestStorageAccessConfirmOrganizationStorageAccessPromptQuirk
    ) async -> Bool {
        let frameID = IPC.takeDecoded(frameID)
        let subFrameDomain = IPC.takeDecoded(subFrameDomain)
        let topFrameDomain = IPC.takeDecoded(topFrameDomain)
        let quirk = IPC.takeDecoded(organizationStorageAccessPromptQuirk)
        guard let page = WebKit.WebProcessProxy.webPage(IPC.takeDecoded(pageID)) else {
            return false
        }
        return await withCheckedContinuation { continuation in
            page.requestStorageAccessConfirm(subFrameDomain, topFrameDomain, frameID, consuming: quirk, consuming: .init(continuation))
        }
    }

    func deleteWebsiteDataInUIProcessForRegistrableDomains(
        connection: IPC.Connection,
        sessionID: IPCTypes.SessionID,
        dataTypes: CxxDecodedArguments.NetworkProcessProxy.DeleteWebsiteDataInUIProcessForRegistrableDomainsDataTypes,
        fetchOptions: CxxDecodedArguments.NetworkProcessProxy.DeleteWebsiteDataInUIProcessForRegistrableDomainsFetchOptions,
        domains: CxxDecodedArguments.NetworkProcessProxy.DeleteWebsiteDataInUIProcessForRegistrableDomainsDomains
    ) async -> IPCTypes.HashSetInWireOrder<IPCTypes.RegistrableDomain> {
        let dataTypes = IPC.takeDecoded(dataTypes)
        let fetchOptions = IPC.takeDecoded(fetchOptions)
        let domains = IPC.takeDecoded(domains)
        guard let websiteDataStore = websiteDataStoreFromSessionID(PAL.SessionID(sessionID.toUInt64)),
            !dataTypes.isEmpty(), !domains.isEmpty()
        else {
            return .init([])
        }
        // The fetch and the removal of what it found, in one C++ call (the store's two-argument handler cannot cross).
        let inWireOrder: [IPCTypes.RegistrableDomain] = await withCheckedContinuation { continuation in
            WebKit.fetchAndRemoveDataForRegistrableDomains(
                websiteDataStore,
                dataTypes,
                fetchOptions,
                consuming: domains,
                consuming: .init { domains in
                    // The reply is the C++ set the fetch produced, in its iteration order, as C++ encoded it.
                    var elements: [IPCTypes.RegistrableDomain] = []
                    for domain in domains {
                        elements.append(ipcDomain(domain))
                    }
                    continuation.resume(returning: elements)
                }
            )
        }
        return .init(elementsInWireOrder: inWireOrder)
    }

    func didCommitCrossSiteLoadWithDataTransferFromPrevalentResource(
        connection: IPC.Connection,
        pageID: CxxDecodedArguments.NetworkProcessProxy.DidCommitCrossSiteLoadWithDataTransferFromPrevalentResourcePageID
    ) {
        let pageID = IPC.takeDecoded(pageID)
        guard canSendMessage() else {
            return
        }
        if let page = WebKit.WebProcessProxy.webPage(pageID) {
            page.didCommitCrossSiteLoadWithDataTransferFromPrevalentResource()
        }
    }

    func setDomainsWithUserInteraction(
        connection: IPC.Connection,
        domains: CxxDecodedArguments.NetworkProcessProxy.SetDomainsWithUserInteractionDomains
    ) {
        let domains = IPC.takeDecoded(domains)
        let processPools = WebKit.WebProcessPool.allProcessPools()
        for processPool in processPools {
            processPool.ptr().setDomainsWithUserInteraction(consuming: domains)
        }
    }

    func didGrantPageLevelStorageAccess(
        connection: IPC.Connection,
        pageID: CxxDecodedArguments.NetworkProcessProxy.DidGrantPageLevelStorageAccessPageID,
        topFrameDomain: CxxDecodedArguments.NetworkProcessProxy.DidGrantPageLevelStorageAccessTopFrameDomain,
        subFrameDomain: CxxDecodedArguments.NetworkProcessProxy.DidGrantPageLevelStorageAccessSubFrameDomain
    ) {
        let topFrameDomain = IPC.takeDecoded(topFrameDomain)
        let subFrameDomain = IPC.takeDecoded(subFrameDomain)
        if let page = WebKit.WebPageProxy.fromIdentifier(WebKit.OptionalWebPageProxyIdentifier(IPC.takeDecoded(pageID))) {
            page.addDomainWithPageLevelStorageAccess(topFrameDomain, subFrameDomain)
        }
    }

    func setDomainsWithCrossPageStorageAccess(
        connection: IPC.Connection,
        domains: CxxDecodedArguments.NetworkProcessProxy.SetDomainsWithCrossPageStorageAccessDomains
    ) async {
        let domains = IPC.takeDecoded(domains)
        // The reply goes when every process pool has called back, as the C++ CallbackAggregator completed it.
        await withCheckedContinuation { continuation in
            let callbackAggregator = LastReleaseCompletion(continuation)
            let processPools = WebKit.WebProcessPool.allProcessPools()
            for processPool in processPools {
                processPool.ptr()
                    .setDomainsWithCrossPageStorageAccess(
                        consuming: domains,
                        consuming: .init { withExtendedLifetime(callbackAggregator) {} }
                    )
            }
        }
    }

    func terminateWebProcess(
        connection: IPC.Connection,
        webProcessIdentifier: CxxDecodedArguments.NetworkProcessProxy.TerminateWebProcessWebProcessIdentifier,
        invalidMessageName: CxxDecodedArguments.NetworkProcessProxy.TerminateWebProcessInvalidMessageName
    ) {
        let invalidMessageName = IPC.takeDecoded(invalidMessageName)
        if let process = WebKit.WebProcessProxy.processForIdentifier(IPC.takeDecoded(webProcessIdentifier)).get() {
            process.requestTermination(.RequestedByNetworkProcess, WebKit.OptionalMessageName(invalidMessageName))
        }
    }

    func startServiceWorkerBackgroundProcessing(
        connection: IPC.Connection,
        serviceWorkerProcessIdentifier: CxxDecodedArguments.NetworkProcessProxy
            .StartServiceWorkerBackgroundProcessingServiceWorkerProcessIdentifier
    ) {
        if let process = WebKit.WebProcessProxy.processForIdentifier(IPC.takeDecoded(serviceWorkerProcessIdentifier)).get() {
            process.startServiceWorkerBackgroundProcessing()
        }
    }

    func endServiceWorkerBackgroundProcessing(
        connection: IPC.Connection,
        serviceWorkerProcessIdentifier: CxxDecodedArguments.NetworkProcessProxy
            .EndServiceWorkerBackgroundProcessingServiceWorkerProcessIdentifier
    ) {
        if let process = WebKit.WebProcessProxy.processForIdentifier(IPC.takeDecoded(serviceWorkerProcessIdentifier)).get() {
            process.endServiceWorkerBackgroundProcessing()
        }
    }

    func requestBackgroundFetchPermission(
        connection: IPC.Connection,
        sessionID: IPCTypes.SessionID,
        origin: WebCore.ClientOrigin
    ) async -> Bool {
        WebKit.LogChannel.ServiceWorker().releaseLog
            .log(
                "\(String(WebKit.addressForLog(self)), privacy: .public) - NetworkProcessProxy::requestBackgroundFetchPermission"
            )
        guard let store = websiteDataStoreFromSessionID(PAL.SessionID(sessionID.toUInt64)) else {
            return false
        }
        return await withCheckedContinuation { continuation in
            client(of: store).requestBackgroundFetchPermission(origin.topOrigin, origin.clientOrigin, consuming: .init(continuation))
        }
    }

    func notifyBackgroundFetchChange(
        connection: IPC.Connection,
        sessionID: IPCTypes.SessionID,
        backgroundFetchIdentifier: String?,
        change: CxxDecodedArguments.NetworkProcessProxy.NotifyBackgroundFetchChangeChange
    ) {
        let change = IPC.takeDecoded(change)
        if let store = websiteDataStoreFromSessionID(PAL.SessionID(sessionID.toUInt64)) {
            client(of: store).notifyBackgroundFetchChange(wtfString(backgroundFetchIdentifier), change)
        }
    }

    func establishRemoteWorkerContextConnectionToNetworkProcess(
        connection: IPC.Connection,
        workerType: CxxDecodedArguments.NetworkProcessProxy.EstablishRemoteWorkerContextConnectionToNetworkProcessWorkerType,
        site: CxxDecodedArguments.NetworkProcessProxy.EstablishRemoteWorkerContextConnectionToNetworkProcessSite,
        requestingProcessIdentifier: CxxDecodedArguments.NetworkProcessProxy
            .EstablishRemoteWorkerContextConnectionToNetworkProcessRequestingProcessIdentifier,
        serviceWorkerPageIdentifier: CxxDecodedArguments.NetworkProcessProxy
            .EstablishRemoteWorkerContextConnectionToNetworkProcessServiceWorkerPageIdentifier,
        sessionID: IPCTypes.SessionID,
        workerCrossOriginEmbedderPolicy: CxxDecodedArguments.NetworkProcessProxy
            .EstablishRemoteWorkerContextConnectionToNetworkProcessWorkerCrossOriginEmbedderPolicy
    ) async -> IPCTypes.ProcessIdentifier? {
        let workerType = IPC.takeDecoded(workerType)
        let site = IPC.takeDecoded(site)
        let requestingProcessIdentifier = IPC.takeDecoded(requestingProcessIdentifier)
        let serviceWorkerPageIdentifier = IPC.takeDecoded(serviceWorkerPageIdentifier)
        let workerCrossOriginEmbedderPolicy = IPC.takeDecoded(workerCrossOriginEmbedderPolicy)
        let sessionID = PAL.SessionID(sessionID.toUInt64)
        let process: UInt64 = await withCheckedContinuation { continuation in
            WebKit.WebProcessPool.establishRemoteWorkerContextConnectionToNetworkProcess(
                workerType,
                consuming: site,
                requestingProcessIdentifier,
                serviceWorkerPageIdentifier,
                sessionID,
                workerCrossOriginEmbedderPolicy,
                consuming: .init { processIdentifier in continuation.resume(returning: processIdentifier.toUInt64()) }
            )
        }
        return IPCTypes.ProcessIdentifier(rawValue: process)
    }

    func remoteWorkerContextConnectionNoLongerNeeded(
        connection: IPC.Connection,
        workerType: CxxDecodedArguments.NetworkProcessProxy.RemoteWorkerContextConnectionNoLongerNeededWorkerType,
        identifier: CxxDecodedArguments.NetworkProcessProxy.RemoteWorkerContextConnectionNoLongerNeededIdentifier
    ) {
        let workerType = IPC.takeDecoded(workerType)
        if let process = WebKit.WebProcessProxy.processForIdentifier(IPC.takeDecoded(identifier)).get() {
            process.disableRemoteWorkers(WebKit.RemoteWorkerTypeOptionSet(workerType))
        }
    }

    func registerRemoteWorkerClientProcess(
        connection: IPC.Connection,
        workerType: CxxDecodedArguments.NetworkProcessProxy.RegisterRemoteWorkerClientProcessWorkerType,
        clientProcessIdentifier: CxxDecodedArguments.NetworkProcessProxy.RegisterRemoteWorkerClientProcessClientProcessIdentifier,
        remoteWorkerProcessIdentifier: CxxDecodedArguments.NetworkProcessProxy
            .RegisterRemoteWorkerClientProcessRemoteWorkerProcessIdentifier
    ) {
        let workerType = IPC.takeDecoded(workerType)
        let clientProcessIdentifier = IPC.takeDecoded(clientProcessIdentifier)
        let remoteWorkerProcessIdentifier = IPC.takeDecoded(remoteWorkerProcessIdentifier)
        let kind = workerType == .ServiceWorker ? "service" : "shared"
        WebKit.LogChannel.Worker().releaseLog
            .log(
                "NetworkProcessProxy::registerRemoteWorkerClientProcess: workerType=\(kind, privacy: .public), clientProcessIdentifier=\(clientProcessIdentifier.toUInt64()), remoteWorkerProcessIdentifier=\(remoteWorkerProcessIdentifier.toUInt64())"
            )
        let clientWebProcess = WebKit.WebProcessProxy.processForIdentifier(clientProcessIdentifier).get()
        let remoteWorkerProcess = WebKit.WebProcessProxy.processForIdentifier(remoteWorkerProcessIdentifier).get()
        guard let clientWebProcess, let remoteWorkerProcess else {
            WebKit.LogChannel.Worker().releaseLog
                .error(
                    "NetworkProcessProxy::registerRemoteWorkerClientProcess: Could not look up one of the processes (clientWebProcess=\(String(WebKit.addressForLog(clientWebProcess)), privacy: .public), remoteWorkerProcess=\(String(WebKit.addressForLog(remoteWorkerProcess)), privacy: .public))"
                )
            return
        }
        remoteWorkerProcess.registerRemoteWorkerClientProcess(workerType, clientWebProcess)
    }

    func unregisterRemoteWorkerClientProcess(
        connection: IPC.Connection,
        workerType: CxxDecodedArguments.NetworkProcessProxy.UnregisterRemoteWorkerClientProcessWorkerType,
        clientProcessIdentifier: CxxDecodedArguments.NetworkProcessProxy.UnregisterRemoteWorkerClientProcessClientProcessIdentifier,
        remoteWorkerProcessIdentifier: CxxDecodedArguments.NetworkProcessProxy
            .UnregisterRemoteWorkerClientProcessRemoteWorkerProcessIdentifier
    ) {
        let workerType = IPC.takeDecoded(workerType)
        let clientProcessIdentifier = IPC.takeDecoded(clientProcessIdentifier)
        let remoteWorkerProcessIdentifier = IPC.takeDecoded(remoteWorkerProcessIdentifier)
        let kind = workerType == .ServiceWorker ? "service" : "shared"
        WebKit.LogChannel.Worker().releaseLog
            .log(
                "NetworkProcessProxy::unregisterRemoteWorkerClientProcess: workerType=\(kind, privacy: .public), clientProcessIdentifier=\(clientProcessIdentifier.toUInt64()), remoteWorkerProcessIdentifier=\(remoteWorkerProcessIdentifier.toUInt64())"
            )
        let clientWebProcess = WebKit.WebProcessProxy.processForIdentifier(clientProcessIdentifier).get()
        let remoteWorkerProcess = WebKit.WebProcessProxy.processForIdentifier(remoteWorkerProcessIdentifier).get()
        guard let clientWebProcess, let remoteWorkerProcess else {
            WebKit.LogChannel.Worker().releaseLog
                .error(
                    "NetworkProcessProxy::unregisterRemoteWorkerClientProcess: Could not look up one of the processes (clientWebProcess=\(String(WebKit.addressForLog(clientWebProcess)), privacy: .public), remoteWorkerProcess=\(String(WebKit.addressForLog(remoteWorkerProcess)), privacy: .public))"
                )
            return
        }
        remoteWorkerProcess.unregisterRemoteWorkerClientProcess(workerType, clientWebProcess)
    }

    func increaseQuota(
        connection: IPC.Connection,
        sessionID: IPCTypes.SessionID,
        origin: WebCore.ClientOrigin,
        identifier: CxxDecodedArguments.NetworkProcessProxy.IncreaseQuotaIdentifier,
        quota: UInt64,
        currentSize: UInt64,
        spaceRequested: UInt64
    ) {
        let sessionID = PAL.SessionID(sessionID.toUInt64)
        let identifier = IPC.takeDecoded(identifier)
        let weakThis = WebKit.WeakPtrNetworkProcessProxy(self, .Yes)
        requestStorageSpace(
            sessionID,
            origin,
            quota,
            currentSize,
            spaceRequested,
            consuming: .init(isolation: nil) { result in
                if let protectedThis = weakThis.get() {
                    WebKit.sendDidIncreaseQuota(protectedThis, sessionID, origin, identifier, result)
                }
            }
        )
    }

    func resourceLoadDidSendRequest(
        connection: IPC.Connection,
        pageIdentifier: CxxDecodedArguments.NetworkProcessProxy.ResourceLoadDidSendRequestPageIdentifier,
        resourceLoadInfo: CxxDecodedArguments.NetworkProcessProxy.ResourceLoadDidSendRequestResourceLoadInfo,
        request: CxxDecodedArguments.NetworkProcessProxy.ResourceLoadDidSendRequestRequest,
        httpBody: CxxDecodedArguments.NetworkProcessProxy.ResourceLoadDidSendRequestHttpBody
    ) {
        let loadInfo = IPC.takeDecoded(resourceLoadInfo)
        var request = IPC.takeDecoded(request)
        let httpBody = Optional(fromCxx: IPC.takeDecoded(httpBody))
        guard let page = WebKit.WebProcessProxy.webPage(IPC.takeDecoded(pageIdentifier)) else {
            return
        }
        if var httpBody {
            request.setHTTPBody(consuming: httpBody.takeData())
        }
        page.resourceLoadDidSendRequest(consuming: loadInfo, consuming: request)
    }

    func resourceLoadDidPerformHTTPRedirection(
        connection: IPC.Connection,
        pageIdentifier: CxxDecodedArguments.NetworkProcessProxy.ResourceLoadDidPerformHTTPRedirectionPageIdentifier,
        resourceLoadInfo: CxxDecodedArguments.NetworkProcessProxy.ResourceLoadDidPerformHTTPRedirectionResourceLoadInfo,
        resourceResponse: CxxDecodedArguments.NetworkProcessProxy.ResourceLoadDidPerformHTTPRedirectionResourceResponse,
        request: CxxDecodedArguments.NetworkProcessProxy.ResourceLoadDidPerformHTTPRedirectionRequest
    ) {
        let loadInfo = IPC.takeDecoded(resourceLoadInfo)
        let response = IPC.takeDecoded(resourceResponse)
        let request = IPC.takeDecoded(request)
        guard let page = WebKit.WebProcessProxy.webPage(IPC.takeDecoded(pageIdentifier)) else {
            return
        }
        page.resourceLoadDidPerformHTTPRedirection(consuming: loadInfo, consuming: response, consuming: request)
    }

    func resourceLoadDidReceiveChallenge(
        connection: IPC.Connection,
        pageIdentifier: CxxDecodedArguments.NetworkProcessProxy.ResourceLoadDidReceiveChallengePageIdentifier,
        resourceLoadInfo: CxxDecodedArguments.NetworkProcessProxy.ResourceLoadDidReceiveChallengeResourceLoadInfo,
        challenge: CxxDecodedArguments.NetworkProcessProxy.ResourceLoadDidReceiveChallengeChallenge
    ) {
        let loadInfo = IPC.takeDecoded(resourceLoadInfo)
        let challenge = IPC.takeDecoded(challenge)
        guard let page = WebKit.WebProcessProxy.webPage(IPC.takeDecoded(pageIdentifier)) else {
            return
        }
        page.resourceLoadDidReceiveChallenge(consuming: loadInfo, consuming: challenge)
    }

    func resourceLoadDidReceiveResponse(
        connection: IPC.Connection,
        pageIdentifier: CxxDecodedArguments.NetworkProcessProxy.ResourceLoadDidReceiveResponsePageIdentifier,
        resourceLoadInfo: CxxDecodedArguments.NetworkProcessProxy.ResourceLoadDidReceiveResponseResourceLoadInfo,
        response: CxxDecodedArguments.NetworkProcessProxy.ResourceLoadDidReceiveResponseResponse
    ) {
        let loadInfo = IPC.takeDecoded(resourceLoadInfo)
        let response = IPC.takeDecoded(response)
        guard let page = WebKit.WebProcessProxy.webPage(IPC.takeDecoded(pageIdentifier)) else {
            return
        }
        page.resourceLoadDidReceiveResponse(consuming: loadInfo, consuming: response)
    }

    func resourceLoadDidCompleteWithError(
        connection: IPC.Connection,
        pageIdentifier: CxxDecodedArguments.NetworkProcessProxy.ResourceLoadDidCompleteWithErrorPageIdentifier,
        resourceLoadInfo: CxxDecodedArguments.NetworkProcessProxy.ResourceLoadDidCompleteWithErrorResourceLoadInfo,
        response: CxxDecodedArguments.NetworkProcessProxy.ResourceLoadDidCompleteWithErrorResponse,
        error: CxxDecodedArguments.NetworkProcessProxy.ResourceLoadDidCompleteWithErrorError
    ) {
        let loadInfo = IPC.takeDecoded(resourceLoadInfo)
        let response = IPC.takeDecoded(response)
        let error = IPC.takeDecoded(error)
        guard let page = WebKit.WebProcessProxy.webPage(IPC.takeDecoded(pageIdentifier)) else {
            return
        }
        page.resourceLoadDidCompleteWithError(consuming: loadInfo, consuming: response, consuming: error)
    }

    func didAllowPrivateTokenUsageByThirdPartyForTesting(
        connection: IPC.Connection,
        sessionID: IPCTypes.SessionID,
        wasAllowed: Bool,
        resourceURL: CxxDecodedArguments.NetworkProcessProxy.DidAllowPrivateTokenUsageByThirdPartyForTestingResourceURL
    ) {
        let resourceURL = IPC.takeDecoded(resourceURL)
        if let store = websiteDataStoreFromSessionID(PAL.SessionID(sessionID.toUInt64)) {
            store.didAllowPrivateTokenUsageByThirdPartyForTesting(wasAllowed, consuming: resourceURL)
        }
    }

    func requestLocalNetworkAccessPermission(
        connection: IPC.Connection,
        sessionID: IPCTypes.SessionID,
        pageID: CxxDecodedArguments.NetworkProcessProxy.RequestLocalNetworkAccessPermissionPageID,
        origin: WebCore.ClientOrigin,
        addressSpace: CxxDecodedArguments.NetworkProcessProxy.RequestLocalNetworkAccessPermissionAddressSpace
    ) async -> IPCTypes.PermissionState {
        let pageID = IPC.takeDecoded(pageID)
        let addressSpace = IPC.takeDecoded(addressSpace)
        guard let store = websiteDataStoreFromSessionID(PAL.SessionID(sessionID.toUInt64)) else {
            return .denied
        }
        // The store's Swift member asks the client holder.
        return await withCheckedContinuation { continuation in
            store.requestLocalNetworkAccessPermission(
                pageID,
                consuming: origin,
                addressSpace,
                consuming: .init { state in continuation.resume(returning: ipcPermissionState(state)) }
            )
        }
    }

    func queryLocalNetworkAccessPermission(
        connection: IPC.Connection,
        sessionID: IPCTypes.SessionID,
        pageID: CxxDecodedArguments.NetworkProcessProxy.QueryLocalNetworkAccessPermissionPageID,
        origin: WebCore.ClientOrigin,
        addressSpace: CxxDecodedArguments.NetworkProcessProxy.QueryLocalNetworkAccessPermissionAddressSpace
    ) async -> IPCTypes.PermissionState? {
        let pageID = IPC.takeDecoded(pageID)
        let addressSpace = IPC.takeDecoded(addressSpace)
        guard let store = websiteDataStoreFromSessionID(PAL.SessionID(sessionID.toUInt64)) else {
            return .prompt
        }
        return await withCheckedContinuation { continuation in
            store.queryLocalNetworkAccessPermission(
                pageID,
                origin,
                addressSpace,
                consuming: .init { state in continuation.resume(returning: Optional(fromCxx: state).map(ipcPermissionState)) }
            )
        }
    }

    func considerProcessSwapForNavigationResponse(
        connection: IPC.Connection,
        pageIdentifier: CxxDecodedArguments.NetworkProcessProxy.ConsiderProcessSwapForNavigationResponsePageIdentifier,
        navigationID: CxxDecodedArguments.NetworkProcessProxy.ConsiderProcessSwapForNavigationResponseNavigationID,
        browsingContextGroupSwitchDecision: CxxDecodedArguments.NetworkProcessProxy
            .ConsiderProcessSwapForNavigationResponseBrowsingContextGroupSwitchDecision,
        reason: CxxDecodedArguments.NetworkProcessProxy.ConsiderProcessSwapForNavigationResponseReason,
        response: CxxDecodedArguments.NetworkProcessProxy.ConsiderProcessSwapForNavigationResponseResponse,
        loadingWebProcess: CxxDecodedArguments.NetworkProcessProxy.ConsiderProcessSwapForNavigationResponseLoadingWebProcess,
        existingNetworkResourceLoadIdentifierToResume: CxxDecodedArguments.NetworkProcessProxy
            .ConsiderProcessSwapForNavigationResponseExistingNetworkResourceLoadIdentifierToResume,
        originalNavigationStartTime: CxxDecodedArguments.NetworkProcessProxy
            .ConsiderProcessSwapForNavigationResponseOriginalNavigationStartTime,
        reply: consuming NetworkProcessProxyConsiderProcessSwapForNavigationResponseReply
    ) {
        let pageID = IPC.takeDecoded(pageIdentifier)
        let navigationID = IPC.takeDecoded(navigationID)
        let decision = IPC.takeDecoded(browsingContextGroupSwitchDecision)
        let reason = IPC.takeDecoded(reason)
        let response = IPC.takeDecoded(response)
        let loadingWebProcess = IPC.takeDecoded(loadingWebProcess)
        let existingLoad = IPC.takeDecoded(existingNetworkResourceLoadIdentifierToResume)
        let startTime = IPC.takeDecoded(originalNavigationStartTime)
        let navigationRaw = navigationID.objectValue().toUInt64()
        WebKit.LogChannel.ProcessSwapping().releaseLog
            .log(
                "\(String(WebKit.addressForLog(self)), privacy: .public) - NetworkProcessProxy::considerProcessSwapForNavigationResponse: pageID=\(pageID.toUInt64()), navigationID=\(navigationRaw), reason=\(reason.rawValue), browsingContextGroupSwitchDecision=\(decision.rawValue), existingNetworkResourceLoadIdentifierToResume=\(existingLoad.toUInt64())"
            )

        guard let page = WebKit.WebProcessProxy.webPage(pageID) else {
            reply.send(encodedBy: { WebKit.encodeNavigationResponseCancelLoad($0) })
            return
        }

        // The page's completion handler sends the reply, once, whenever it runs; a ~Copyable reply cannot be captured.
        let pending = PendingProcessSwapReply(reply)
        var completionHandler = WebKit.adaptNavigationResponseProcessSwapHandler(
            consuming: .init { result in
                pending.take()?
                    .send(
                        encodedBy: {
                            CxxEncodedReplies.NetworkProcessProxy.encodeConsiderProcessSwapForNavigationResponseReply(
                                $0,
                                result
                            )
                        })
            }
        )
        if let pageForTesting = page.pageForTesting() {
            completionHandler = pageForTesting.holdNavigationResponseProcessSwapReply(consuming: completionHandler)
        }

        switch reason {
        case .EnhancedSecurity:
            page.triggerProcessSwapForEnhancedSecurity(
                navigationID,
                WebCore.Site(response.url),
                loadingWebProcess,
                existingLoad,
                startTime,
                consuming: completionHandler
            )
        case .COOP:
            page.triggerBrowsingContextGroupSwitchForNavigation(
                navigationID,
                decision,
                response,
                loadingWebProcess,
                existingLoad,
                startTime,
                consuming: completionHandler
            )
        case .DocumentIsolationPolicy:
            page.triggerProcessSwapForDocumentIsolationPolicy(
                navigationID,
                response,
                loadingWebProcess,
                existingLoad,
                startTime,
                consuming: completionHandler
            )
        @unknown default:
            preconditionFailure("unreachable")
        }
    }

    #if ENABLE_APPLE_PAY_REMOTE_UI
    func getPaymentCoordinatorEmbeddingUserAgent(
        connection: IPC.Connection,
        webPageProxyIdentifier: CxxDecodedArguments.NetworkProcessProxy.GetPaymentCoordinatorEmbeddingUserAgentWebPageProxyIdentifier
    ) -> WTF.String? {
        guard let page = WebKit.WebProcessProxy.webPage(IPC.takeDecoded(webPageProxyIdentifier)) else {
            return WebKit.WebPageProxy.standardUserAgent()
        }
        return page.userAgent()
    }
    #endif

    func openWindowFromServiceWorker(
        connection: IPC.Connection,
        sessionID: IPCTypes.SessionID,
        urlString: String?,
        serviceWorkerOrigin: CxxDecodedArguments.NetworkProcessProxy.OpenWindowFromServiceWorkerServiceWorkerOrigin
    ) async -> IPCTypes.PageIdentifier? {
        let serviceWorkerOrigin = IPC.takeDecoded(serviceWorkerOrigin)
        guard let store = websiteDataStoreFromSessionID(PAL.SessionID(sessionID.toUInt64)) else {
            return nil
        }
        return await withCheckedContinuation { continuation in
            store.openWindowFromServiceWorker(
                wtfString(urlString),
                serviceWorkerOrigin,
                consuming: .init { pageID in
                    continuation.resume(returning: Optional(fromCxx: pageID).flatMap { IPCTypes.PageIdentifier(rawValue: $0.toUInt64()) })
                }
            )
        }
    }

    func navigateServiceWorkerClient(
        connection: IPC.Connection,
        frameIdentifier: CxxDecodedArguments.NetworkProcessProxy.NavigateServiceWorkerClientFrameIdentifier,
        documentIdentifier: CxxDecodedArguments.NetworkProcessProxy.NavigateServiceWorkerClientDocumentIdentifier,
        url: CxxDecodedArguments.NetworkProcessProxy.NavigateServiceWorkerClientUrl
    ) async -> (IPCTypes.PageIdentifier?, IPCTypes.FrameIdentifier?) {
        let frameIdentifier = IPC.takeDecoded(frameIdentifier)
        let documentIdentifier = IPC.takeDecoded(documentIdentifier)
        let url = IPC.takeDecoded(url)
        guard WebKit.WebProcessProxy.processForIdentifier(documentIdentifier.processIdentifier()).get() != nil,
            let frame = WebKit.WebFrameProxy.webFrame(WebKit.OptionalFrameIdentifier(frameIdentifier))
        else {
            return (nil, nil)
        }
        // The page and frame the frame's navigation reports, as raw values (0 is std::nullopt).
        let ids: (UInt64, UInt64) = await withCheckedContinuation { continuation in
            WebKit.navigateServiceWorkerClient(
                frame,
                documentIdentifier,
                url,
                consuming: .init { ids in
                    continuation.resume(
                        returning: (Optional(fromCxx: ids.first)?.toUInt64() ?? 0, Optional(fromCxx: ids.second)?.toUInt64() ?? 0)
                    )
                }
            )
        }
        return (IPCTypes.PageIdentifier(rawValue: ids.0), IPCTypes.FrameIdentifier(rawValue: ids.1))
    }

    func reportConsoleMessage(
        connection: IPC.Connection,
        sessionID: IPCTypes.SessionID,
        scriptURL: CxxDecodedArguments.NetworkProcessProxy.ReportConsoleMessageScriptURL,
        serviceWorkerOrigin: CxxDecodedArguments.NetworkProcessProxy.ReportConsoleMessageServiceWorkerOrigin,
        messageSource: CxxDecodedArguments.NetworkProcessProxy.ReportConsoleMessageMessageSource,
        messageLevel: CxxDecodedArguments.NetworkProcessProxy.ReportConsoleMessageMessageLevel,
        message: String?,
        requestIdentifier: UInt64
    ) {
        let scriptURL = IPC.takeDecoded(scriptURL)
        let serviceWorkerOrigin = IPC.takeDecoded(serviceWorkerOrigin)
        let messageSource = IPC.takeDecoded(messageSource)
        let messageLevel = IPC.takeDecoded(messageLevel)
        if let store = websiteDataStoreFromSessionID(PAL.SessionID(sessionID.toUInt64)) {
            store.reportServiceWorkerConsoleMessage(
                scriptURL,
                serviceWorkerOrigin,
                messageSource,
                messageLevel,
                wtfString(message),
                UInt(requestIdentifier)
            )
        }
    }

    func cookiesDidChange(
        connection: IPC.Connection,
        sessionID: IPCTypes.SessionID
    ) {
        if let websiteDataStore = websiteDataStoreFromSessionID(PAL.SessionID(sessionID.toUInt64)) {
            WebKit.cookiesDidChange(websiteDataStore)
        }
    }

    func deleteWebsiteDataInWebProcessesForOrigin(
        connection: IPC.Connection,
        websiteDataTypes: CxxDecodedArguments.NetworkProcessProxy.DeleteWebsiteDataInWebProcessesForOriginWebsiteDataTypes,
        origin: WebCore.ClientOrigin,
        sessionID: IPCTypes.SessionID,
        webPageProxyID: CxxDecodedArguments.NetworkProcessProxy.DeleteWebsiteDataInWebProcessesForOriginWebPageProxyID
    ) async {
        let dataTypes = IPC.takeDecoded(websiteDataTypes)
        let webPageProxyID = IPC.takeDecoded(webPageProxyID)
        let address = String(WebKit.addressForLog(self))
        WebKit.LogChannel.Process().releaseLog
            .log(
                "\(address, privacy: .public) - NetworkProcessProxy::deleteWebsiteDataInWebProcessesForOrigin - webPageProxyID=\(webPageProxyID.toUInt64()) - BEGIN"
            )
        // The reply goes when the aggregator's last reference goes: after every web process has replied to
        // DeleteWebsiteDataForOrigin, or at once if there is no store (the aggregator is released on that return too).
        await withCheckedContinuation { continuation in
            let callbackAggregator = LastReleaseCompletion(continuation)
            guard let websiteDataStore = websiteDataStoreFromSessionID(PAL.SessionID(sessionID.toUInt64)) else {
                return
            }
            let page = WebKit.WebProcessProxy.webPage(webPageProxyID)
            let storeProcesses = WebKit.storeProcesses(websiteDataStore)
            for process in storeProcesses where process.ptr().canSendMessage() && !process.ptr().isDummyProcessProxy() {
                WebKit.sendDeleteWebsiteDataForOrigin(
                    process.ptr(),
                    dataTypes,
                    origin,
                    consuming: .init { withExtendedLifetime(callbackAggregator) {} }
                )
            }
            if let page {
                let remoteProcesses = WebKit.remoteProcesses(page)
                for remoteProcess in remoteProcesses {
                    let isStoreProcess = WebKit.containsProcess(storeProcesses, remoteProcess.ptr())
                    if remoteProcess.ptr().canSendMessage() && !isStoreProcess {
                        WebKit.sendDeleteWebsiteDataForOrigin(
                            remoteProcess.ptr(),
                            dataTypes,
                            origin,
                            consuming: .init { withExtendedLifetime(callbackAggregator) {} }
                        )
                    }
                }
            }
            if dataTypes.contains(.MemoryCache) && origin.topOrigin == origin.clientOrigin {
                WebKit.discardViewSnapshotsForOrigin(origin.topOrigin)
                // Since this navigation requested that we clear existing navigation snapshots, we shouldn't
                // create a snapshot for this navigation either if it is same-origin.
                if let page, WebKit.pageIsAtOrigin(page, origin.topOrigin) {
                    page.suppressNextAutomaticNavigationSnapshot()
                }
            }
        }
        WebKit.LogChannel.Process().releaseLog
            .log(
                "\(address, privacy: .public) - NetworkProcessProxy::deleteWebsiteDataInWebProcessesForOrigin - webPageProxyID=\(webPageProxyID.toUInt64()) - END"
            )
    }

    func reloadExecutionContextsForOrigin(
        connection: IPC.Connection,
        origin: WebCore.ClientOrigin,
        sessionID: IPCTypes.SessionID,
        triggeringFrame: CxxDecodedArguments.NetworkProcessProxy.ReloadExecutionContextsForOriginTriggeringFrame
    ) async {
        let triggeringFrame = IPC.takeDecoded(triggeringFrame)
        let address = String(WebKit.addressForLog(self))
        WebKit.LogChannel.Process().releaseLog
            .log("\(address, privacy: .public) - NetworkProcessProxy::reloadExecutionContextsForOrigin BEGIN")
        await withCheckedContinuation { continuation in
            let callbackAggregator = LastReleaseCompletion(continuation)
            guard let websiteDataStore = websiteDataStoreFromSessionID(PAL.SessionID(sessionID.toUInt64)) else {
                return
            }
            var processesToSend = WebKit.ProcessProxyRefHashSet()
            let storeProcesses = WebKit.storeProcesses(websiteDataStore)
            for process in storeProcesses {
                if !process.ptr().canSendMessage() || process.ptr().isDummyProcessProxy() {
                    continue
                }
                WebKit.addProcess(&processesToSend, consuming: process)
                let pages = process.ptr().pages()
                for page in pages {
                    let remoteProcesses = WebKit.remoteProcesses(page.ptr())
                    for remoteProcess in remoteProcesses
                    where remoteProcess.ptr().canSendMessage() && !remoteProcess.ptr().isDummyProcessProxy() {
                        WebKit.addProcess(&processesToSend, consuming: remoteProcess)
                    }
                }
            }
            for process in processesToSend {
                WebKit.sendReloadExecutionContextsForOrigin(
                    process.ptr(),
                    origin,
                    triggeringFrame,
                    consuming: .init { withExtendedLifetime(callbackAggregator) {} }
                )
            }
        }
        WebKit.LogChannel.Process().releaseLog
            .log("\(address, privacy: .public) - NetworkProcessProxy::reloadExecutionContextsForOrigin END")
    }

    func didPerformEvictionForDomains(
        connection: IPC.Connection,
        sessionID: IPCTypes.SessionID,
        domains: CxxDecodedArguments.NetworkProcessProxy.DidPerformEvictionForDomainsDomains
    ) {
        let domains = IPC.takeDecoded(domains)
        if let store = websiteDataStoreFromSessionID(PAL.SessionID(sessionID.toUInt64)) {
            client(of: store).didEvictDataForDomains(domains)
        }
    }

    #if ENABLE_NETWORK_ISSUE_REPORTING
    func reportNetworkIssue(
        connection: IPC.Connection,
        webPageProxyIdentifier: CxxDecodedArguments.NetworkProcessProxy.ReportNetworkIssueWebPageProxyIdentifier,
        requestURL: CxxDecodedArguments.NetworkProcessProxy.ReportNetworkIssueRequestURL
    ) {
        let requestURL = IPC.takeDecoded(requestURL)
        if let page = WebKit.WebProcessProxy.webPage(IPC.takeDecoded(webPageProxyIdentifier)) {
            page.reportNetworkIssue(requestURL)
        }
    }
    #endif

    func receivedQualifiedServerTrust(
        connection: IPC.Connection,
        webPageProxyIdentifier: CxxDecodedArguments.NetworkProcessProxy.ReceivedQualifiedServerTrustWebPageProxyIdentifier,
        serverTrust: CxxDecodedArguments.NetworkProcessProxy.ReceivedQualifiedServerTrustServerTrust,
        qualifiedServerTrust: CxxDecodedArguments.NetworkProcessProxy.ReceivedQualifiedServerTrustQualifiedServerTrust
    ) {
        let serverTrust = IPC.takeDecoded(serverTrust)
        let qualifiedServerTrust = IPC.takeDecoded(qualifiedServerTrust)
        if let page = WebKit.WebPageProxy.fromIdentifier(WebKit.OptionalWebPageProxyIdentifier(IPC.takeDecoded(webPageProxyIdentifier))) {
            page.receivedQualifiedServerTrust(consuming: serverTrust, consuming: qualifiedServerTrust)
        }
    }

    func handOverTransferredImageBuffers(
        connection: IPC.Connection,
        transferIdentifiers: CxxDecodedArguments.NetworkProcessProxy.HandOverTransferredImageBuffersTransferIdentifiers,
        destinationProcess: CxxDecodedArguments.NetworkProcessProxy.HandOverTransferredImageBuffersDestinationProcess
    ) {
        let transferIdentifiers = IPC.takeDecoded(transferIdentifiers)
        WebKit.handOverTransferredImageBuffers(consuming: transferIdentifiers, IPC.takeDecoded(destinationProcess))
    }
}

// The reply of considerProcessSwapForNavigationResponse, kept for the page's completion handler, which sends it once.
private final class PendingProcessSwapReply {
    private var reply: NetworkProcessProxyConsiderProcessSwapForNavigationResponseReply?

    init(_ reply: consuming NetworkProcessProxyConsiderProcessSwapForNavigationResponseReply) {
        self.reply = consume reply
    }

    func take() -> NetworkProcessProxyConsiderProcessSwapForNavigationResponseReply? {
        reply.take()
    }
}
