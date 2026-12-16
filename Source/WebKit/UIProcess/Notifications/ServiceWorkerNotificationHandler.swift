// Copyright (C) 2022, 2026 Apple Inc. All rights reserved.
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
internal import pal
internal import wtf

private let serviceWorkerNotificationToSessionMap = Mutex<[NotificationUUIDKey: UInt64]>([:])

private func dataStoreForServiceWorkerNotificationID(_ notificationID: WTF.UUID) -> WebKit.WebsiteDataStore? {
    let rawSessionID = serviceWorkerNotificationToSessionMap.withLock { map in
        map[NotificationUUIDKey(notificationID)]
    }
    guard let rawSessionID else {
        return nil
    }
    return WebKit.WebsiteDataStore.existingDataStoreForSessionID(PAL.SessionID(numericCast(rawSessionID)))
}

func serviceWorkerHandlesNotification(_ notificationID: WTF.UUID) -> Bool {
    serviceWorkerNotificationToSessionMap.withLock { map in
        map[NotificationUUIDKey(notificationID)] != nil
    }
}

extension WebKit.ServiceWorkerNotificationHandler {
    @cxx
    @implementation
    func handlesNotification(_ value: WTF.UUID) -> Bool {
        serviceWorkerHandlesNotification(value)
    }

    @cxx
    @implementation
    func handleShowNotification(
        _ connection: IPC.Connection?,
        _ data: WebCore.NotificationData
    ) {
        WebKit.LogChannel.Push().releaseLog.log("ServiceWorkerNotificationHandler showNotification called")

        guard let connection else {
            return
        }
        let sessionID = data.sourceSession
        guard let dataStore = WebKit.WebsiteDataStore.existingDataStoreForSessionID(sessionID) else {
            return
        }

        serviceWorkerNotificationToSessionMap.withLock { map in
            let key = NotificationUUIDKey(data.notificationID)
            if map[key] == nil {
                map[key] = numericCast(sessionID.toUInt64())
            }
        }
        _ = dataStore.showPersistentNotification(connection, data)
    }

    @cxx
    @implementation
    func handleClearNotifications(_ notificationIDs: WebKit.NotificationUUIDVector) {
        serviceWorkerClearNotificationsImpl(notificationIDs)
    }
}

func serviceWorkerClearNotificationsImpl(_ notificationIDs: borrowing WebKit.NotificationUUIDVector) {
    let count = notificationIDs.size()
    for index in 0..<count {
        let notificationID = notificationIDs[index]
        if let dataStore = dataStoreForServiceWorkerNotificationID(notificationID) {
            dataStore.clearServiceWorkerNotification(notificationID)
        }
    }
}

@_expose(Cxx)
@used
func serviceWorkerNotificationCancel(_ notificationID: WTF.UUID) {
    if let dataStore = dataStoreForServiceWorkerNotificationID(notificationID) {
        dataStore.cancelServiceWorkerNotification(notificationID)
    }
}

@_expose(Cxx)
@used
func serviceWorkerNotificationDidDestroy(_ notificationID: WTF.UUID) {
    if let dataStore = dataStoreForServiceWorkerNotificationID(notificationID) {
        dataStore.didDestroyServiceWorkerNotification(notificationID)
    }
}
