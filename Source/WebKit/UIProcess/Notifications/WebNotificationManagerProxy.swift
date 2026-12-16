// Copyright (C) 2011-2026 Apple Inc. All rights reserved.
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

internal import WebCore_Private
internal import WebKit_Internal
internal import pal
internal import wtf

extension WebKit.WebNotificationManagerProxy {
    @cxx
    @implementation
    func cancel(_ page: WebKit.WebPageProxy?, _ pageNotificationID: WTF.UUID) {
        if let notification = lookupNotification(pageNotificationID) {
            notifyProvider(true, notification)
            didDestroyNotification(page, pageNotificationID)
        }
    }

    @cxx
    @implementation
    func didDestroyNotification(_ page: WebKit.WebPageProxy?, _ pageNotificationID: WTF.UUID) {
        if let notification = lookupNotification(pageNotificationID) {
            eraseTrackedNotification(pageNotificationID, notification.notificationIdentifier(), true)
            notifyProvider(false, notification)
        }
    }

    @cxx
    @implementation
    func clearNotifications(_ webPage: WebKit.WebPageProxy?) {
        assert(webPage != nil)
        let emptyIDs = WebKit.NotificationUUIDVector()
        handleClearNotifications(webPage, emptyIDs)
    }

    @cxx
    @implementation
    func providerDidShowNotification(_ globalNotificationID: WebKit.WebNotificationIdentifier) {
        let uuid = lookupUUIDForGlobalID(globalNotificationID)
        guard uuid.isValid() else {
            return
        }

        guard let notification = lookupNotification(uuid) else {
            assertionFailure()
            return
        }

        Self.sendNotificationEvent(notification, .Show)
    }

    @cxx
    @implementation
    func providerDidClickNotification(_ globalNotificationID: WebKit.WebNotificationIdentifier) {
        let uuid = lookupUUIDForGlobalID(globalNotificationID)
        guard uuid.isValid() else {
            return
        }

        providerDidClickNotification(uuid)
    }

    @cxx
    @implementation
    func providerDidClickNotification(_ coreNotificationID: WTF.UUID) {
        guard let notification = lookupNotification(coreNotificationID) else {
            return
        }

        if notification.isPersistentNotification() {
            let sessionID = notification.sessionID()
            if let dataStore = WebKit.WebsiteDataStore.existingDataStoreForSessionID(sessionID) {
                Self.sendPersistentNotificationEvent(dataStore, notification, false)
            } else {
                let rawSessionID: UInt64 = numericCast(sessionID.toUInt64())
                WebKit.LogChannel.Notifications().releaseLog
                    .error(
                        "WebsiteDataStore not found from sessionID \(rawSessionID), dropping notification click"
                    )
            }
            return
        }

        Self.sendNotificationEvent(notification, .Click)
    }

    @cxx
    @implementation
    func providerDidCloseNotifications(_ globalNotificationIDs: API.Array?) {
        guard let globalNotificationIDs else {
            preconditionFailure("Expected non-null globalNotificationIDs")
        }

        let count = globalNotificationIDs.size()
        guard count > 0 else {
            return
        }

        var closedNotifications: [WebKit.WebNotification] = []
        for index in 0..<count {
            // The passed array might have uint64_t identifiers or UUID data identifiers.
            // Handle both.
            let resolvedUUID = resolveCloseNotificationID(globalNotificationIDs, index)
            guard resolvedUUID.isValid() else {
                continue
            }

            guard let notification = lookupNotification(resolvedUUID) else {
                continue
            }

            let globalID = notification.notificationIdentifier()
            if notification.isPersistentNotification() {
                eraseTrackedNotification(resolvedUUID, globalID, false)
                let sessionID = notification.sessionID()
                if let dataStore = WebKit.WebsiteDataStore.existingDataStoreForSessionID(sessionID) {
                    Self.sendPersistentNotificationEvent(dataStore, notification, true)
                } else {
                    let rawSessionID: UInt64 = numericCast(sessionID.toUInt64())
                    WebKit.LogChannel.Notifications().releaseLog
                        .error(
                            "WebsiteDataStore not found from sessionID \(rawSessionID), dropping notification close"
                        )
                }
                continue
            }

            eraseTrackedNotification(resolvedUUID, globalID, true)
            closedNotifications.append(notification)
        }

        for notification in closedNotifications {
            Self.sendNotificationEvent(notification, .Close)
        }
    }

    @cxx
    @implementation
    func handleClearNotifications(
        _ webPage: WebKit.WebPageProxy?,
        _ pageNotificationIDs: WebKit.NotificationUUIDVector
    ) {
        var globalNotificationIDs = WebKit.WebNotificationIdentifierVector()

        // We always check page identity.
        // If the set of notification IDs is non-empty, we also check that.
        let targetPageID: UInt64 = webPage.map { numericCast($0.identifier().toUInt64()) } ?? 0
        let checkNotificationIDs = !pageNotificationIDs.isEmpty()
        var requestedIDs: Set<NotificationUUIDKey> = []
        if checkNotificationIDs {
            let count = pageNotificationIDs.size()
            requestedIDs.reserveCapacity(count)
            for index in 0..<count {
                requestedIDs.insert(NotificationUUIDKey(pageNotificationIDs[index]))
            }
        }

        let uuids = notificationUUIDs()
        var toRemove: [(WTF.UUID, WebKit.WebNotificationIdentifier)] = []
        for index in 0..<uuids.size() {
            let uuid = uuids[index]
            if checkNotificationIDs && !requestedIDs.contains(NotificationUUIDKey(uuid)) {
                continue
            }
            guard let notification = lookupNotification(uuid) else {
                continue
            }
            let notificationPageID: UInt64 = Optional(fromCxx: notification.pageIdentifier()).map { numericCast($0.toUInt64()) } ?? 0
            if targetPageID != notificationPageID {
                continue
            }

            let globalID = notification.notificationIdentifier()
            globalNotificationIDs.append(consuming: globalID)
            toRemove.append((uuid, globalID))
        }

        for (uuid, globalID) in toRemove {
            eraseTrackedNotification(uuid, globalID, true)
        }

        providerClearNotifications(globalNotificationIDs)
    }

    @cxx
    @implementation
    func handleGetNotifications(
        _ urlString: WTF.String,
        _ tag: WTF.String,
        _ sessionID: PAL.SessionID
    ) -> WebKit.NotificationDataVector {
        let filterByTag = !tag.isEmpty()
        let targetSessionID = sessionID.toUInt64()

        let uuids = notificationUUIDs()
        var notifications: [WebKit.WebNotification] = []
        for index in 0..<uuids.size() {
            guard let notification = lookupNotification(uuids[index]) else {
                continue
            }
            if !(notification.serviceWorkerRegistrationURLString() == urlString) {
                continue
            }
            if notification.sessionID().toUInt64() != targetSessionID {
                continue
            }
            if filterByTag && !(notification.notificationTag == tag) {
                continue
            }
            notifications.append(notification)
        }

        // Let's sort as per https://notifications.spec.whatwg.org/#dom-serviceworkerregistration-getnotifications.
        notifications.sort(by: { lhs, rhs in
            let lhsTime = lhs.notificationCreationTime.secondsSinceEpoch().value()
            let rhsTime = rhs.notificationCreationTime.secondsSinceEpoch().value()
            if lhsTime < rhsTime {
                return true
            }
            if lhsTime == rhsTime {
                return lhs.notificationIdentifier().toUInt64() < rhs.notificationIdentifier().toUInt64()
            }
            return false
        })

        var result = WebKit.NotificationDataVector()
        for notification in notifications {
            result.append(consuming: notification.notificationDataCopy)
        }
        return result
    }
}
