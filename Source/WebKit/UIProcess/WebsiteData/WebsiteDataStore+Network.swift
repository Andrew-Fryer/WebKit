// Copyright (C) 2014-2026 Apple Inc. All rights reserved.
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

import Synchronization
import WebKit_Internal
import wtf

// The network-process members of WebsiteDataStore.cpp that moved to Swift.
//
// Every entry below is nonisolated and holds no main-actor state.

// The flag the next network process launch reads (the C++ it replaces was a file-static bool). A `let` of a Sendable
// `Mutex` is nonisolated, so the global is not @MainActor and needs no `nonisolated(unsafe)`; its callers all run on the
// main run loop and never contend.
private let nextNetworkProcessLaunchShouldFailForTesting = Mutex<Bool>(false)

/// Whether any page of the store is inspectable.
///
/// This is the lambda of `updateServiceWorkerInspectability`. The page list is a snapshot bound before the loop, and the
/// loop adds and removes no page.
@_expose(Cxx)
@used
func anyPageInspectable(_ store: WebKit.WebsiteDataStore) -> Bool {
    #if ENABLE_REMOTE_INSPECTOR
    let pages = store.pagesForSwift()
    for page in pages where page.ptr().inspectable() {
        return true
    }
    #endif
    return false
}

extension WebKit.WebsiteDataStore {
    @cxx
    @implementation
    func sendNetworkProcessWillSuspendImminentlyForTesting() {
        networkProcessForSwift().ptr().sendProcessWillSuspendImminentlyForTesting()
    }

    @cxx
    @implementation
    func sendNetworkProcessDidResume() {
        networkProcessForSwift().ptr().sendProcessDidResume(WebKit.AuxiliaryProcessProxy.ForegroundActivity)
    }

    @cxx
    @implementation
    func setPrivateClickMeasurementDebugMode(_ enabled: Bool) {
        networkProcessForSwift().ptr().setPrivateClickMeasurementDebugMode(sessionID(), enabled)
    }

    @cxx
    @implementation
    func setPrivateClickMeasurementPrivateRelayEnforcement(_ enabled: Bool) {
        networkProcessForSwift().ptr().setPrivateClickMeasurementPrivateRelayEnforcement(sessionID(), enabled)
    }

    @cxx
    @implementation
    func setCacheModelSynchronouslyForTesting(_ cacheModel: WebKit.CacheModel) {
        let processPools = WebKit.WebProcessPool.allProcessPools()
        for processPool in processPools {
            processPool.ptr().setCacheModelSynchronouslyForTesting(cacheModel)
        }
    }

    @cxx
    @implementation
    func hasActivePages() -> Bool {
        let processPools = WebKit.WebProcessPool.allProcessPools()
        for processPool in processPools where processPool.ptr().hasPagesUsingWebsiteDataStore(self) {
            return true
        }
        return false
    }

    // The service worker notification manager is main run loop state; these run on it, as the C++ did.
    @cxx
    @implementation
    func cancelServiceWorkerNotification(_ notificationID: WTF.UUID) {
        WebKit.WebNotificationManagerProxy.serviceWorkerManagerSingleton().cancel(nil, notificationID)
    }

    @cxx
    @implementation
    func clearServiceWorkerNotification(_ notificationID: WTF.UUID) {
        var notifications = WebKit.WebsiteDataUUIDVector()
        notifications.append(consuming: notificationID)
        WebKit.WebNotificationManagerProxy.serviceWorkerManagerSingleton().clearNotifications(nil, notifications)
    }

    @cxx
    @implementation
    func didDestroyServiceWorkerNotification(_ notificationID: WTF.UUID) {
        WebKit.WebNotificationManagerProxy.serviceWorkerManagerSingleton().didDestroyNotification(nil, notificationID)
    }

    @cxx
    @implementation
    static func makeNextNetworkProcessLaunchFailForTesting() {
        nextNetworkProcessLaunchShouldFailForTesting.withLock { $0 = true }
    }

    @cxx
    @implementation
    static func shouldMakeNextNetworkProcessLaunchFailForTesting() -> Bool {
        nextNetworkProcessLaunchShouldFailForTesting.withLock { flag in
            let result = flag
            flag = false
            return result
        }
    }
}
