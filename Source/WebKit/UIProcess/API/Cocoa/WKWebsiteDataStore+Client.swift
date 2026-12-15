// Copyright (C) 2014-2019 Apple Inc. All rights reserved.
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

import Foundation
import WebKit_Internal
import wtf

// The bodies of the C++ WebsiteDataStoreClientCocoa's members (WebsiteDataStoreClientCocoa.h), which message the delegate
// through the client's WKWebsiteDataStoreClientHolder: the overrides without an rvalue-reference argument (a completion
// handler or a Ref) are defined here, and each of the others is one call to a private member defined here.
//
// As in the holder, every member is nonisolated and runs on its C++ caller's thread.

extension WebKit.WebsiteDataStoreClientCocoa {
    // FIXME: Remove this when Swift reads a class that a C++ header forward-declares as the same type as its definition.
    private var delegateHolder: WKWebsiteDataStoreClientHolder? {
        m_holder.get() as AnyObject? as? WKWebsiteDataStoreClientHolder
    }

    @cxx
    @implementation
    override func didExceedMemoryFootprintThreshold(
        _ footprint: Int,
        _ domain: WTF.String,
        _ pageCount: UInt32,
        _ processLifetime: WTF.Seconds,
        _ inForeground: Bool,
        _ wasPrivateRelayed: WebCore.WasPrivateRelayed,
        _ canSuspend: CanSuspend
    ) {
        delegateHolder?
            .didExceedMemoryFootprintThreshold(
                domain: stringKeepingUnpairedSurrogates(domain),
                footprint: footprint,
                pageCount: Int(pageCount),
                processLifetime: processLifetime.seconds(),
                inForeground: inForeground,
                wasPrivateRelayed: wasPrivateRelayed == .Yes,
                canSuspend: canSuspend == .Yes
            )
    }

    @cxx
    @implementation
    override func reportServiceWorkerConsoleMessage(
        _ url: WTF.URL,
        _ origin: WebCore.SecurityOriginData,
        _ source: JSC.MessageSource,
        _ level: JSC.MessageLevel,
        _ message: WTF.String,
        _ requestIdentifier: UInt
    ) {
        delegateHolder?.reportServiceWorkerConsoleMessage(stringKeepingUnpairedSurrogates(message))
    }

    @cxx
    @implementation
    override func notifyBackgroundFetchChange(_ identifier: WTF.String, _ change: WebKit.BackgroundFetchChange) {
        let wkChange: WKBackgroundFetchChange =
            switch change {
            case .Addition: .addition
            case .Removal: .removal
            case .Update: .update
            @unknown default: .update
            }
        delegateHolder?.notifyBackgroundFetchChange(identifier: stringKeepingUnpairedSurrogates(identifier), change: wkChange)
    }

    @cxx
    @implementation
    override func didEvictDataForDomains(_ domains: WebKit.RegistrableDomainVector) {
        // FIXME: Map the domains when WTF::Vector imports as a Swift collection (it has no CxxRandomAccessCollection conformance).
        var names: [String] = []
        for index in 0..<domains.size() {
            names.append(stringKeepingUnpairedSurrogates(WebKit.WebsiteDataStoreClientCocoa.domainString(domains[index])))
        }
        delegateHolder?.didEvictDataForDomains(names)
    }

    @cxx
    @implementation
    override func navigationToNotificationActionURL(_ url: WTF.URL) {
        delegateHolder?.navigateToNotificationActionURL(url.createNSURL().get() as Foundation.URL?)
    }

    @cxx
    @implementation
    override func didAllowPrivateTokenUsageByThirdPartyForTesting(_ wasAllowed: Bool, _ resourceURL: WTF.URL) {
        delegateHolder?
            .didAllowPrivateTokenUsageByThirdPartyForTesting(wasAllowed, resourceURL: resourceURL.createNSURL().get() as Foundation.URL?)
    }

    @cxx
    @implementation
    override func hasGetDisplayedNotifications() -> Bool {
        delegateHolder?.hasGetDisplayedNotifications ?? false
    }

    @cxx
    @implementation
    override func workerUpdatedAppBadge(_ origin: WebCore.SecurityOriginData, _ badge: WebKit.OptionalUInt64) {
        delegateHolder?
            .workerUpdatedAppBadge(
                origin: wrapperOf(API.SecurityOrigin.create(origin).get()),
                badge: badge.value.map { NSNumber(value: $0) }
            )
    }

    @cxx
    @implementation
    func storageSpaceRequested(
        _ topOrigin: WTF.URL,
        _ frameOrigin: WTF.URL,
        _ quota: UInt64,
        _ currentSize: UInt64,
        _ spaceRequired: UInt64,
        _ completionHandler: StorageSpaceHandlerArgument
    ) {
        let reply = StorageSpaceReply(completionHandler.take())
        guard let clientHolder = delegateHolder else {
            reply.complete(nil)
            return
        }
        clientHolder.requestStorageSpace(
            topOrigin: topOrigin.createNSURL().get() as Foundation.URL?,
            frameOrigin: frameOrigin.createNSURL().get() as Foundation.URL?,
            quota: Int(truncatingIfNeeded: quota),
            currentSize: Int(truncatingIfNeeded: currentSize),
            spaceRequired: Int(truncatingIfNeeded: spaceRequired),
            duplicateCallRaises: duplicateCallRaises()
        ) { quota, answered in
            reply.complete(answered ? quota : nil)
        }
    }

    @cxx
    @implementation
    func backgroundFetchPermissionRequested(
        _ topOrigin: WTF.URL,
        _ frameOrigin: WTF.URL,
        _ completionHandler: BoolHandlerArgument
    ) {
        let reply = BackgroundFetchPermissionReply(completionHandler.take())
        guard let clientHolder = delegateHolder else {
            reply.complete(false)
            return
        }
        clientHolder.requestBackgroundFetchPermission(
            topOrigin: topOrigin.createNSURL().get() as Foundation.URL?,
            frameOrigin: frameOrigin.createNSURL().get() as Foundation.URL?,
            duplicateCallRaises: duplicateCallRaises()
        ) { isGranted in
            reply.complete(isGranted)
        }
    }

    @cxx
    @implementation
    override func notificationPermissions() -> NotificationPermissionMap {
        var result = NotificationPermissionMap()
        guard let permissions = delegateHolder?.notificationPermissions() else {
            return result
        }
        for (key, value) in permissions {
            let originString = Self.originStringForURLString(WTF.String(key as NSString?))
            if originString.isEmpty() {
                WebKit.LogChannel.Push().releaseLog
                    .log(
                        "[WKWebsiteDataStoreDelegate notificationPermissionsForWebsiteDataStore:] returned a URL string that could not be parsed into a security origin. Skipping."
                    )
                continue
            }
            Self.setNotificationPermission(&result, originString, value.boolValue)
        }
        return result
    }

    @cxx
    @implementation
    override func showNotification(_ data: WebCore.NotificationData) -> Bool {
        // FIXME: Remove this when Swift reads a class that a C++ header forward-declares as the same type as its definition.
        guard let notification = WebKit.createNotificationData(data).get() as AnyObject? as? _WKNotificationData else {
            return false
        }
        return delegateHolder?.showNotification(notification) ?? false
    }

    @cxx
    @implementation
    func authenticationChallengeReceived(
        _ challenge: WebKit.AuthenticationChallengeProxy,
        _ completionBox: AuthenticationChallengeHandlerBox
    ) {
        let completionHandler: @Sendable (WebKit.AuthenticationChallengeDisposition, URLCredential?) -> Void = { disposition, credential in
            let coreCredential = WebCore.Credential(credential)
            unsafe completionBox(disposition, coreCredential) // U5(the delegate's thread): the delegate's block runs there
        }
        guard let clientHolder = delegateHolder, let nsChallenge = challenge.wrapper() as? URLAuthenticationChallenge,
            clientHolder.didReceiveAuthenticationChallenge(
                nsChallenge,
                duplicateCallRaises: duplicateCallRaises(),
                { disposition, credential in
                    completionHandler(authenticationChallengeDisposition(disposition), credential)
                }
            )
        else {
            completionHandler(.PerformDefaultHandling, nil)
            return
        }
    }

    @cxx
    @implementation
    func masterKeyRequested(_ completionBox: MasterKeyHandlerBox) {
        let completionHandler: @Sendable (Data?) -> Void = { result in
            let key = result.map { OptionalMasterKey(WTF.makeVector($0 as NSData)) } ?? OptionalMasterKey()
            unsafe completionBox(key) // U5(the delegate's thread): the delegate's block runs there
        }
        guard let clientHolder = delegateHolder,
            clientHolder.webCryptoMasterKey(duplicateCallRaises: duplicateCallRaises(), completionHandler)
        else {
            completionHandler(nil)
            return
        }
    }

    @cxx
    @implementation
    func displayedNotificationsRequested(
        _ origin: WebCore.SecurityOriginData,
        _ completionBox: NotificationDataVectorHandlerBox
    ) {
        let completionHandler: @Sendable ([[AnyHashable: Any]]) -> Void = { notifications in
            var notificationDatas = NotificationDataVector()
            for notificationDictionary in notifications {
                guard let notification = Optional(fromCxx: WebCore.NotificationData.fromDictionary(notificationDictionary)) else {
                    fatalError("getDisplayedNotificationsForWorkerOrigin: Invalid notification dictionary passed back to WebKit")
                }
                notificationDatas.append(consuming: notification)
            }
            unsafe completionBox(notificationDatas) // U5(the delegate's thread): the delegate's block runs there
        }
        guard let clientHolder = delegateHolder,
            clientHolder.getDisplayedNotifications(origin: wrapperOf(API.SecurityOrigin.create(origin).get()), completionHandler)
        else {
            completionHandler([])
            return
        }
    }

    @cxx
    @implementation
    func openWindowRequested(
        _ url: WTF.URL,
        _ origin: WebCore.SecurityOriginData,
        _ completionBox: WebPageProxyHandlerBox
    ) {
        let completionHandler: @Sendable (WKWebView?) -> Void = { newWebView in
            // The page is main-thread state, and the callback that receives it reads it at once, so both run on the main
            // thread: a reply there is handled inline, and one from another thread is moved to it first.
            let reply: @MainActor @Sendable () -> Void = {
                unsafe completionBox(newWebView?._protectedPage().get()) // U5(main thread): the reply is run only there
            }
            guard Thread.isMainThread else {
                DispatchQueue.main.async { MainActor.assumeIsolated(reply) }
                return
            }
            MainActor.assumeIsolated(reply)
        }
        guard let clientHolder = delegateHolder,
            clientHolder.openWindow(
                url.createNSURL().get() as Foundation.URL?,
                fromServiceWorkerOrigin: wrapperOf(API.SecurityOrigin.create(origin).get()),
                duplicateCallRaises: duplicateCallRaises(),
                completionHandler
            )
        else {
            completionHandler(nil)
            return
        }
    }
}

// As CompletionHandlerCallChecker: a block called more than once raises only for clients linked on or after the behavior.
private nonisolated func duplicateCallRaises() -> Bool {
    WTF.linkedOnOrAfterSDKWithBehavior(WTF.SDKAlignedBehavior.ExceptionsForDuplicateCompletionHandlerCalls)
}

// FIXME: Call WebKit::toAuthenticationChallengeDisposition (AuthenticationChallengeDispositionCocoa.mm) when Swift can.
// The delegate's block raises for any other disposition before it calls this.
private nonisolated func authenticationChallengeDisposition(
    _ disposition: URLSession.AuthChallengeDisposition
) -> WebKit.AuthenticationChallengeDisposition {
    switch disposition {
    case .useCredential: .UseCredential
    case .performDefaultHandling: .PerformDefaultHandling
    case .cancelAuthenticationChallenge: .Cancel
    case .rejectProtectionSpace: .RejectProtectionSpaceAndContinue
    @unknown default: preconditionFailure("Invalid NSURLSessionAuthChallengeDisposition (\(disposition.rawValue))")
    }
}

// A wrapper of another class is a bug that stops the process, as checked_objc_cast does.
private nonisolated func wrapperOf(_ origin: API.SecurityOrigin) -> WKSecurityOrigin {
    guard let wrapper = origin.wrapper() as? WKSecurityOrigin else {
        preconditionFailure("The security origin's wrapper is not a WKSecurityOrigin")
    }
    return wrapper
}

// The handler is completed once, from the delegate's block on the thread the delegate calls it, or here when there is no holder.
private final class StorageSpaceReply {
    private var completionHandler: WebKit.WebsiteDataStoreClientCocoa.StorageSpaceHandler?

    init(_ completionHandler: consuming WebKit.WebsiteDataStoreClientCocoa.StorageSpaceHandler) {
        self.completionHandler = Optional(consume completionHandler)
    }

    func complete(_ quota: UInt64?) {
        guard var completionHandler = completionHandler.take() else {
            return
        }
        completionHandler(quota.map { WebKit.OptionalUInt64($0) } ?? WebKit.OptionalUInt64())
    }
}

private final class BackgroundFetchPermissionReply {
    private var completionHandler: WTF.BoolCompletionHandler?

    init(_ completionHandler: consuming WTF.BoolCompletionHandler) {
        self.completionHandler = Optional(consume completionHandler)
    }

    func complete(_ isGranted: Bool) {
        guard var completionHandler = completionHandler.take() else {
            return
        }
        completionHandler(isGranted)
    }
}
