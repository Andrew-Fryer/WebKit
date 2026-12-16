/*
 * Copyright (C) 2011, 2013 Apple Inc. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS''
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
 * THE POSSIBILITY OF SUCH DAMAGE.
 */

#pragma once

#include "APIObject.h"
#include "WebContextSupplement.h"
#include "WebNotification.h"
#include "WebNotificationIdentifier.h"
#include "WebPageProxyIdentifier.h"
#include <WebCore/NotificationClient.h>
#include <WebCore/NotificationData.h>
#include <pal/SessionID.h>
#include <wtf/HashMap.h>
#include <wtf/UUID.h>
#include <wtf/text/StringHash.h>

namespace WebCore {
class NotificationResources;
}

namespace API {
class Array;
class NotificationProvider;
class SecurityOrigin;
}

namespace WebKit {

class WebNotification;
class WebPageProxy;
class WebProcessPool;
class WebsiteDataStore;

using NotificationDataVector = Vector<WebCore::NotificationData>;

class SWIFT_PRIVATE_FILEID("WebKit/WebNotificationManagerProxy.swift") WebNotificationManagerProxy : public API::ObjectImpl<API::Object::Type::NotificationManager>, public WebContextSupplement {
public:
    static ASCIILiteral supplementName();

    static Ref<WebNotificationManagerProxy> create(WebProcessPool*);

    static WebNotificationManagerProxy& serviceWorkerManagerSingleton();

    virtual ~WebNotificationManagerProxy();

    void setProvider(std::unique_ptr<API::NotificationProvider>&&);
    HashMap<String, bool> notificationPermissions();

    void show(WebPageProxy*, IPC::Connection&, const WebCore::NotificationData&, RefPtr<WebCore::NotificationResources>&&);
    bool showPersistent(const WebsiteDataStore&, IPC::Connection*, const WebCore::NotificationData&, RefPtr<WebCore::NotificationResources>&&);
    void cancel(WebPageProxy*, WTF::UUID pageNotificationID);
    void clearNotifications(WebPageProxy*);
    void clearNotifications(WebPageProxy*, const Vector<WTF::UUID>& pageNotificationIDs);
    void didDestroyNotification(WebPageProxy*, WTF::UUID pageNotificationID);

    void getNotifications(const URL&, const String&, PAL::SessionID, CompletionHandler<void(Vector<WebCore::NotificationData>&&)>&&);

    void providerDidShowNotification(WebNotificationIdentifier);
    void providerDidClickNotification(WebNotificationIdentifier);
    void providerDidClickNotification(WTF::UUID notificationID);
    void providerDidCloseNotifications(API::Array* notificationIDs);
    void providerDidUpdateNotificationPolicy(const API::SecurityOrigin*, bool allowed);
    void providerDidRemoveNotificationPolicies(API::Array* origins);

    // WebContextSupplement.
    SWIFT_UNSAFE void ref() const final
    {
        API::ObjectImpl<API::Object::Type::NotificationManager>::ref();
    }
    SWIFT_UNSAFE void deref() const final
    {
        API::ObjectImpl<API::Object::Type::NotificationManager>::deref();
    }

private:
    explicit WebNotificationManagerProxy(WebProcessPool*);

    // WebContextSupplement
    void processPoolDestroyed() override;

    bool showImpl(WebPageProxy*, Ref<WebNotification>&&, RefPtr<WebCore::NotificationResources>&&);

    enum class NotificationEventKind : uint8_t {
        Show,
        Click,
        Close
    };

    static void sendNotificationEvent(WebNotification&, NotificationEventKind);
    static void sendPersistentNotificationEvent(WebsiteDataStore&, WebNotification&, bool isClose);
    void notifyProvider(bool isCancel, WebNotification&);
    void providerClearNotifications(const WebNotificationIdentifierVector&);
    WTF::UUID resolveCloseNotificationID(API::Array&, size_t) const;
    void handleClearNotifications(WebPageProxy*, NotificationUUIDVector);
    NotificationDataVector handleGetNotifications(String, String, PAL::SessionID);

    WebNotification* lookupNotification(const WTF::UUID&) const;
    WTF::UUID lookupUUIDForGlobalID(WebNotificationIdentifier) const;
    void eraseTrackedNotification(const WTF::UUID&, WebNotificationIdentifier, bool removeGlobal);
    NotificationUUIDVector notificationUUIDs() const;

    std::unique_ptr<API::NotificationProvider> m_provider;

    HashMap<WebNotificationIdentifier, WTF::UUID> m_globalNotificationMap;
    HashMap<WTF::UUID, Ref<WebNotification>> m_notifications;
};

} // namespace WebKit

SPECIALIZE_TYPE_TRAITS_BEGIN(WebKit::WebNotificationManagerProxy)
static bool isType(const API::Object& object) { return object.type() == API::Object::Type::NotificationManager; }
SPECIALIZE_TYPE_TRAITS_END()
