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
import wtf

// The Cocoa observer; the other ports keep their C++ body (NetworkProcessProxy.cpp).
#if ENABLE_CONTENT_EXTENSIONS && WTF_PLATFORM_COCOA

#if ENABLE_ADVANCED_PRIVACY_PROTECTIONS
// Made on first use; lives for the process.
@MainActor
private let trackingPreventionContentRuleListObserver = WebKit.TrackingPreventionContentRuleListController.singleton()
    .observeUpdates(
        consuming: .init {
            WebKit.NetworkProcessProxy.loadTrackingPreventionContentRuleList()
        }
    )
#endif

@MainActor
extension WebKit.NetworkProcessProxy {
    @cxx
    @implementation
    static func platformObserveTrackingPreventionContentRuleListUpdates() {
        #if ENABLE_ADVANCED_PRIVACY_PROTECTIONS
        _ = trackingPreventionContentRuleListObserver
        #endif
    }
}

#endif

// The quota reply is completed once, by whichever callback ends the request.
private final class QuotaReply {
    private var completionHandler: WebKit.QuotaRequestCompletionHandler?

    init(_ completionHandler: consuming WebKit.QuotaRequestCompletionHandler) {
        self.completionHandler = Optional(consume completionHandler)
    }

    func complete(_ quota: UInt64?) {
        guard var completionHandler = completionHandler.take() else {
            return
        }
        completionHandler(quota.map { WebKit.makeOptionalUInt64($0) } ?? WebKit.OptionalUInt64())
    }
}

// FIXME: (rdar://193738426) core() and listener() return references the importer reads as unsafe; each is read in a private helper.
private func isServerTrustEvaluation(_ challenge: borrowing WebKit.RefAuthenticationChallengeProxy) -> Bool {
    // Safe: `challenge` holds the challenge, which holds its protection space, for the whole read.
    // FIXME: Remove the #else branch when WebKit no longer builds its Swift with Swift 6.3.
    #if compiler(>=6.2) && hasFeature(ImportUnsafeCxxMethodsAsAlwaysUnsafe)
    unsafe challenge.ptr().core().pointee.protectionSpace().pointee.authenticationScheme() == .ServerTrustEvaluationRequested
    #else
    unsafe challenge.ptr().__coreUnsafe().pointee.__protectionSpaceUnsafe().pointee.authenticationScheme()
        == .ServerTrustEvaluationRequested
    #endif
}

private func completeWithDefaultHandling(_ challenge: borrowing WebKit.RefAuthenticationChallengeProxy) {
    // Safe: `challenge` holds its listener for the whole call.
    unsafe challenge.ptr().listener().completeChallenge(.PerformDefaultHandling, WebCore.Credential())
}

// FIXME: (rdar://193769594) WebsiteDataStore::client() is a LIFETIME_BOUND accessor of a shared reference that returns a shared
// reference, which makes every Swift call unsafe.
private func client(of store: WebKit.WebsiteDataStore) -> WebKit.WebsiteDataStoreClient {
    // Safe because the caller holds the store, which owns the client, for the whole call; only the client, which Swift retains, escapes.
    unsafe store.client()
}

@MainActor
extension WebKit.NetworkProcessProxy {
    func processAuthenticationChallenge(
        _ sessionID: PAL.SessionID,
        consuming authenticationChallenge: consuming WebKit.RefAuthenticationChallengeProxy
    ) {
        guard let store = websiteDataStoreFromSessionID(sessionID), isServerTrustEvaluation(authenticationChallenge) else {
            completeWithDefaultHandling(authenticationChallenge)
            return
        }
        client(of: store).didReceiveAuthenticationChallenge(consuming: authenticationChallenge)
    }
}

// The store client's handler is completed from the app's delegate block and the page's from the UI delegate's decision, either
// on any thread. This runs without an isolation, and so does the handler the caller passes (isolation: nil), so none asserts one.
extension WebKit.NetworkProcessProxy {
    nonisolated func requestStorageSpace(
        _ sessionID: PAL.SessionID,
        _ origin: WebCore.ClientOrigin,
        _ currentQuota: UInt64,
        _ currentSize: UInt64,
        _ spaceRequired: UInt64,
        consuming completionHandler: consuming WebKit.QuotaRequestCompletionHandler
    ) {
        WebKit.LogChannel.Storage().releaseLog
            .log("\(String(WebKit.addressForLog(self)), privacy: .public) - NetworkProcessProxy::requestStorageSpace")
        let reply = QuotaReply(completionHandler)
        guard let store = websiteDataStoreFromSessionID(sessionID) else {
            reply.complete(nil)
            return
        }
        let storeClient = client(of: store)
        storeClient.requestStorageSpace(
            origin.topOrigin,
            origin.clientOrigin,
            currentQuota,
            currentSize,
            spaceRequired,
            consuming: .init(isolation: nil) { quota in
                if let quota = Optional(fromCxx: quota) {
                    reply.complete(UInt64(quota))
                    return
                }
                guard origin.topOrigin == origin.clientOrigin else {
                    reply.complete(nil)
                    return
                }
                WebKit.withMostVisibleWebPage(
                    sessionID,
                    origin.topOrigin,
                    consuming: .init { page in
                        let page = page.ptr()
                        WebKit.LogChannel.Storage().releaseLog
                            .log("NetworkProcessProxy::requestStorageSpace trying to get a visible page: 1")
                        // The host is ASCII after URL parsing, so the UTF-8 round trip of description loses nothing.
                        let name = WTF.String(WTF.FileSystemImpl.encodeForFileName(origin.topOrigin[.Host]).description + " content")
                        page.requestStorageSpace(
                            page.mainFrame().frameID(),
                            origin.topOrigin.databaseIdentifier(),
                            name,
                            name,
                            currentQuota,
                            currentSize,
                            currentSize,
                            spaceRequired,
                            consuming: .init { quota in
                                reply.complete(UInt64(quota))
                            }
                        )
                    },
                    consuming: .init {
                        WebKit.LogChannel.Storage().releaseLog
                            .log("NetworkProcessProxy::requestStorageSpace trying to get a visible page: 0")
                        reply.complete(nil)
                    }
                )
            }
        )
    }
}

#if compiler(>=6.4) && !canImport(Darwin)
extension WebKit.MostVisibleWebPageHandler: CxxConsumingCompletionHandler {
    typealias Argument = WebKit.RefWebPageProxy
}

extension WebKit.RegistrableDomainHashSetCompletionHandler: CxxConsumingCompletionHandler {
    typealias Argument = WebKit.RegistrableDomainHashSet
}

extension WebKit.ProcessIdentifierCompletionHandler: CxxCompletionHandler {
    typealias Argument = WebCore.ProcessIdentifier
}

extension WebKit.QuotaRequestCompletionHandler: CxxCompletionHandler {
    typealias Argument = WebKit.OptionalUInt64
}

extension WebKit.PermissionStateCompletionHandler: CxxCompletionHandler {
    typealias Argument = WebCore.PermissionState
}

extension WebKit.OptionalPermissionStateCompletionHandler: CxxCompletionHandler {
    typealias Argument = WebKit.OptionalPermissionState
}

extension WebKit.NavigationResponseProcessSwapHandler: CxxCompletionHandler {
    typealias Argument = WebKit.NavigationResponseProcessSwapResult
}

extension WebKit.OptionalPageIdentifierCompletionHandler: CxxCompletionHandler {
    typealias Argument = WebKit.OptionalPageIdentifier
}

extension WebKit.NavigateServiceWorkerClientCompletionHandler: CxxCompletionHandler {
    typealias Argument = WebKit.NavigateServiceWorkerClientResult
}

extension WebKit.UInt64CompletionHandler: CxxCompletionHandler {
    typealias Argument = CUnsignedLong
}
#endif
