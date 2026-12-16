// Copyright (C) 2021, 2026 Apple Inc. All rights reserved.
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
internal import wtf

extension WebKit.WebNotificationManagerMessageHandler {
    @cxx
    @implementation
    func pageWasNotifiedOfNotificationPermission() {
        if let page = pagePtr() {
            page.pageWillLikelyUseNotifications()
        }
    }

    fileprivate func handleCancel(_ notificationID: WTF.UUID) {
        if serviceWorkerHandlesNotification(notificationID) {
            serviceWorkerNotificationCancel(notificationID)
            return
        }
        if let page = pagePtr() {
            page.cancelNotification(notificationID)
        }
    }

    @cxx
    @implementation
    func handleClear(_ notificationIDs: WebKit.NotificationUUIDVector) {
        var persistentNotifications = WebKit.NotificationUUIDVector()
        var pageNotifications = WebKit.NotificationUUIDVector()
        let count = notificationIDs.size()
        for index in 0..<count {
            let notificationID = notificationIDs[index]
            if serviceWorkerHandlesNotification(notificationID) {
                persistentNotifications.append(consuming: notificationID)
            } else {
                pageNotifications.append(consuming: notificationID)
            }
        }
        if !persistentNotifications.isEmpty() {
            serviceWorkerClearNotificationsImpl(persistentNotifications)
        }
        if !pageNotifications.isEmpty(), let page = pagePtr() {
            page.clearNotifications(pageNotifications)
        }
    }

    fileprivate func handleDidDestroy(_ notificationID: WTF.UUID) {
        if serviceWorkerHandlesNotification(notificationID) {
            serviceWorkerNotificationDidDestroy(notificationID)
            return
        }
        if let page = pagePtr() {
            page.didDestroyNotification(notificationID)
        }
    }
}

@_expose(Cxx)
@used
func webNotificationMessageHandlerCancel(
    _ handler: WebKit.WebNotificationManagerMessageHandler,
    _ notificationID: WTF.UUID
) {
    handler.handleCancel(notificationID)
}

@_expose(Cxx)
@used
func webNotificationMessageHandlerDidDestroy(
    _ handler: WebKit.WebNotificationManagerMessageHandler,
    _ notificationID: WTF.UUID
) {
    handler.handleDidDestroy(notificationID)
}
