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
import WebKit_Private._WKWebsiteDataStoreDelegate

// The delegate side of the C++ WebsiteDataStoreClientCocoa (WebsiteDataStoreClientCocoa.h): the client stays C++ (Swift cannot
// subclass a C++ class), and the Swift of each of its overrides messages the delegate here.
// FIXME: Move WebsiteDataStoreClientCocoa to Swift when Swift can subclass a C++ class.
//
// Every member is nonisolated and answers on the thread its C++ caller runs on, the main run loop.

@objc(WKWebsiteDataStoreClientHolder)
final class WKWebsiteDataStoreClientHolder: NSObject {
    private weak var dataStore: WKWebsiteDataStore?
    private weak var delegate: (any _WKWebsiteDataStoreDelegate)?
    private let delegateMethods: DelegateMethods

    // The delegate methods the delegate implements, read once when the delegate is set.
    private nonisolated struct DelegateMethods: OptionSet {
        let rawValue: UInt16

        static let workerUpdatedAppBadge = Self(rawValue: 1 << 0)
        static let notificationPermissions = Self(rawValue: 1 << 1)
        static let notifyBackgroundFetchChange = Self(rawValue: 1 << 2)
        static let requestBackgroundFetchPermission = Self(rawValue: 1 << 3)
        static let requestStorageSpace = Self(rawValue: 1 << 4)
        static let didExceedMemoryFootprintThreshold = Self(rawValue: 1 << 5)
        static let didEvictDataForDomains = Self(rawValue: 1 << 6)
        static let navigateToNotificationActionURL = Self(rawValue: 1 << 7)
        static let didAllowPrivateTokenUsageByThirdPartyForTesting = Self(rawValue: 1 << 8)
        static let showNotification = Self(rawValue: 1 << 9)
        static let didReceiveAuthenticationChallenge = Self(rawValue: 1 << 10)
        static let openWindow = Self(rawValue: 1 << 11)
        static let webCryptoMasterKey = Self(rawValue: 1 << 12)
        static let getDisplayedNotifications = Self(rawValue: 1 << 13)
    }

    nonisolated var hasGetDisplayedNotifications: Bool {
        delegateMethods.contains(.getDisplayedNotifications)
    }

    @objc(initWithDataStore:delegate:)
    nonisolated init(dataStore: WKWebsiteDataStore, delegate: (any _WKWebsiteDataStoreDelegate)?) {
        let candidates: [(DelegateMethods, Selector)] = [
            (.workerUpdatedAppBadge, #selector((any _WKWebsiteDataStoreDelegate).websiteDataStore(_:workerOrigin:updatedAppBadge:))),
            (.notificationPermissions, #selector((any _WKWebsiteDataStoreDelegate).notificationPermissions(for:))),
            (.notifyBackgroundFetchChange, #selector((any _WKWebsiteDataStoreDelegate).notifyBackgroundFetchChange(_:change:))),
            (.didEvictDataForDomains, #selector((any _WKWebsiteDataStoreDelegate).didEvictData(forDomains:))),
            (
                .navigateToNotificationActionURL,
                #selector((any _WKWebsiteDataStoreDelegate).websiteDataStore(_:navigateToNotificationActionURL:))
            ),
            (
                .getDisplayedNotifications,
                #selector((any _WKWebsiteDataStoreDelegate).websiteDataStore(_:getDisplayedNotificationsForWorkerOrigin:completionHandler:))
            ),
            (
                .didAllowPrivateTokenUsageByThirdPartyForTesting,
                #selector(
                    (any _WKWebsiteDataStoreDelegate).websiteDataStore(_:didAllowPrivateTokenUsageByThirdPartyForTesting:forResourceURL:)
                )
            ),
            (
                .didExceedMemoryFootprintThreshold,
                #selector(
                    (any _WKWebsiteDataStoreDelegate).websiteDataStore(
                        _:
                        domain:
                        didExceedMemoryFootprintThreshold:
                        withPageCount:
                        processLifetime:
                        inForeground:
                        wasPrivateRelayed:
                        canSuspend:
                    )
                )
            ),
            (
                .requestStorageSpace,
                #selector(
                    (any _WKWebsiteDataStoreDelegate).requestStorageSpace(_:frameOrigin:quota:currentSize:spaceRequired:decisionHandler:)
                )
            ),
            (
                .requestBackgroundFetchPermission,
                #selector((any _WKWebsiteDataStoreDelegate).requestBackgroundFetchPermission(_:frameOrigin:decisionHandler:))
            ),
            (.showNotification, #selector((any _WKWebsiteDataStoreDelegate).websiteDataStore(_:showNotification:))),
            (.didReceiveAuthenticationChallenge, #selector((any _WKWebsiteDataStoreDelegate).didReceive(_:completionHandler:))),
            (
                .openWindow,
                #selector((any _WKWebsiteDataStoreDelegate).websiteDataStore(_:openWindow:fromServiceWorkerOrigin:completionHandler:))
            ),
            (.webCryptoMasterKey, #selector((any _WKWebsiteDataStoreDelegate).webCryptoMasterKey(_:))),
        ]

        self.dataStore = dataStore
        self.delegate = delegate
        if let delegate {
            delegateMethods = DelegateMethods(candidates.lazy.filter { delegate.responds(to: $0.1) }.map(\.0))
        } else {
            delegateMethods = []
        }
    }

    // Each of the four members below returns false when the delegate is not asked; the caller then completes the handler
    // with its default answer.
    nonisolated func didReceiveAuthenticationChallenge(
        _ challenge: URLAuthenticationChallenge,
        duplicateCallRaises: Bool,
        _ completionHandler: @escaping @Sendable (URLSession.AuthChallengeDisposition, URLCredential?) -> Void
    ) -> Bool {
        guard delegateMethods.contains(.didReceiveAuthenticationChallenge), let delegate else {
            return false
        }
        WKWebsiteDataStore._delegate(
            delegate,
            didReceive: challenge,
            duplicateCallRaises: duplicateCallRaises,
            completionHandler: completionHandler
        )
        return true
    }

    nonisolated func webCryptoMasterKey(duplicateCallRaises: Bool, _ completionHandler: @escaping @Sendable (Data?) -> Void) -> Bool {
        guard delegateMethods.contains(.webCryptoMasterKey), let delegate else {
            return false
        }
        WKWebsiteDataStore._delegate(
            delegate,
            webCryptoMasterKeyWithDuplicateCallRaises: duplicateCallRaises,
            completionHandler: completionHandler
        )
        return true
    }

    nonisolated func getDisplayedNotifications(
        origin: WKSecurityOrigin,
        _ completionHandler: @escaping @Sendable ([[AnyHashable: Any]]) -> Void
    ) -> Bool {
        guard delegateMethods.contains(.getDisplayedNotifications), let delegate, let dataStore else {
            return false
        }
        delegate.websiteDataStore?(dataStore, getDisplayedNotificationsForWorkerOrigin: origin) { notifications in
            completionHandler(notifications ?? [])
        }
        return true
    }

    nonisolated func openWindow(
        _ url: URL?,
        fromServiceWorkerOrigin serviceWorkerOrigin: WKSecurityOrigin,
        duplicateCallRaises: Bool,
        _ completionHandler: @escaping @Sendable (WKWebView?) -> Void
    ) -> Bool {
        guard delegateMethods.contains(.openWindow), let delegate, let dataStore else {
            return false
        }
        dataStore._delegate(
            delegate,
            openWindow: url,
            fromServiceWorkerOrigin: serviceWorkerOrigin,
            duplicateCallRaises: duplicateCallRaises,
            completionHandler: completionHandler
        )
        return true
    }

    // Returns false when the delegate is not asked.
    nonisolated func showNotification(_ notification: _WKNotificationData) -> Bool {
        guard delegateMethods.contains(.showNotification), let delegate, let dataStore else {
            return false
        }
        delegate.websiteDataStore?(dataStore, showNotification: notification)
        return true
    }

    nonisolated func reportServiceWorkerConsoleMessage(_ message: String) {
        guard let delegate else { return }
        delegate.websiteDataStore?(dataStore, reportServiceWorkerConsoleMessage: message)
    }

    nonisolated func didEvictDataForDomains(_ domains: [String]) {
        guard delegateMethods.contains(.didEvictDataForDomains), let delegate else { return }
        delegate.didEvictData?(forDomains: domains)
    }

    nonisolated func navigateToNotificationActionURL(_ url: URL?) {
        guard delegateMethods.contains(.navigateToNotificationActionURL), let delegate, let dataStore else { return }
        delegate.websiteDataStore?(dataStore, navigateToNotificationActionURL: url)
    }

    nonisolated func didAllowPrivateTokenUsageByThirdPartyForTesting(_ wasAllowed: Bool, resourceURL: URL?) {
        guard delegateMethods.contains(.didAllowPrivateTokenUsageByThirdPartyForTesting), let delegate else { return }
        delegate.websiteDataStore?(dataStore, didAllowPrivateTokenUsageByThirdPartyForTesting: wasAllowed, forResourceURL: resourceURL)
    }

    nonisolated func didExceedMemoryFootprintThreshold(
        domain: String,
        footprint: Int,
        pageCount: Int,
        processLifetime: TimeInterval,
        inForeground: Bool,
        wasPrivateRelayed: Bool,
        canSuspend: Bool
    ) {
        guard delegateMethods.contains(.didExceedMemoryFootprintThreshold), let delegate else { return }
        delegate.websiteDataStore?(
            dataStore,
            domain: domain,
            didExceedMemoryFootprintThreshold: footprint,
            withPageCount: pageCount,
            processLifetime: processLifetime,
            inForeground: inForeground,
            wasPrivateRelayed: wasPrivateRelayed,
            canSuspend: canSuspend
        )
    }

    @objc(workerUpdatedAppBadge:badge:)
    nonisolated func workerUpdatedAppBadge(origin: WKSecurityOrigin, badge: NSNumber?) {
        guard delegateMethods.contains(.workerUpdatedAppBadge), let delegate, let dataStore else { return }
        delegate.websiteDataStore?(dataStore, workerOrigin: origin, updatedAppBadge: badge)
    }

    // Answers the permission map keyed by origin string; the C++ turns it into a HashMap.
    @objc(notificationPermissions)
    nonisolated func notificationPermissions() -> [String: NSNumber]? {
        guard delegateMethods.contains(.notificationPermissions), let delegate, let dataStore else { return nil }
        return delegate.notificationPermissions?(for: dataStore)
    }

    @objc(notifyBackgroundFetchChange:change:)
    nonisolated func notifyBackgroundFetchChange(identifier: String, change: WKBackgroundFetchChange) {
        guard delegateMethods.contains(.notifyBackgroundFetchChange), let delegate else { return }
        delegate.notifyBackgroundFetchChange?(identifier, change: change)
    }

    @objc(requestBackgroundFetchPermission:frameOrigin:duplicateCallRaises:completionHandler:)
    nonisolated func requestBackgroundFetchPermission(
        topOrigin: URL?,
        frameOrigin: URL?,
        duplicateCallRaises: Bool,
        completionHandler: @escaping (Bool) -> Void
    ) {
        guard delegateMethods.contains(.requestBackgroundFetchPermission), let delegate else {
            completionHandler(false)
            return
        }
        WKWebsiteDataStore._delegate(
            delegate,
            requestBackgroundFetchPermission: topOrigin,
            frameOrigin: frameOrigin,
            duplicateCallRaises: duplicateCallRaises,
            completionHandler: completionHandler
        )
    }

    @objc(requestStorageSpace:frameOrigin:quota:currentSize:spaceRequired:duplicateCallRaises:completionHandler:)
    nonisolated func requestStorageSpace(
        topOrigin: URL?,
        frameOrigin: URL?,
        quota: Int,
        currentSize: Int,
        spaceRequired: Int,
        duplicateCallRaises: Bool,
        completionHandler: @escaping (UInt64, Bool) -> Void
    ) {
        // The second argument tells the C++ whether the delegate answered: it completes with no quota when it did not.
        guard delegateMethods.contains(.requestStorageSpace), let delegate else {
            completionHandler(0, false)
            return
        }
        WKWebsiteDataStore._delegate(
            delegate,
            requestStorageSpace: topOrigin,
            frameOrigin: frameOrigin,
            quota: quota,
            currentSize: currentSize,
            spaceRequired: spaceRequired,
            duplicateCallRaises: duplicateCallRaises,
            completionHandler: completionHandler
        )
    }
}
