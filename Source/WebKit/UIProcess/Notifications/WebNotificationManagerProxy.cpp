/*
 * Copyright (C) 2011-2025 Apple Inc. All rights reserved.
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

#include "config.h"
#include "WebNotificationManagerProxy.h"

#include "APIArray.h"
#include "APIData.h"
#include "APINotificationProvider.h"
#include "APINumber.h"
#include "APISecurityOrigin.h"
#include "Logging.h"
#include "WebNotification.h"
#include "WebNotificationManagerMessages.h"
#include "WebPageProxy.h"
#include "WebProcessPool.h"
#include "WebProcessProxy.h"
#include "WebsiteDataStore.h"
#include <WebCore/NotificationData.h>
#include <WebCore/SecurityOriginData.h>
#include <wtf/Borrow.h>
#include <wtf/NeverDestroyed.h>
#include <wtf/Ref.h>
#include <wtf/text/TextStream.h>

namespace WebKit {
using namespace WebCore;

ASCIILiteral WebNotificationManagerProxy::supplementName()
{
    return "WebNotificationManagerProxy"_s;
}

Ref<WebNotificationManagerProxy> WebNotificationManagerProxy::create(WebProcessPool* processPool)
{
    return adoptRef(*new WebNotificationManagerProxy(processPool));
}

WebNotificationManagerProxy& WebNotificationManagerProxy::serviceWorkerManagerSingleton()
{
    RELEASE_ASSERT(isMainRunLoop());
    static NeverDestroyed<Ref<WebNotificationManagerProxy>> sharedManager = adoptRef(*new WebNotificationManagerProxy(nullptr));
    return sharedManager->get();
}

WebNotificationManagerProxy::WebNotificationManagerProxy(WebProcessPool* processPool)
    : WebContextSupplement(processPool)
    , m_provider(makeUnique<API::NotificationProvider>())
{
}

WebNotificationManagerProxy::~WebNotificationManagerProxy() = default;

void WebNotificationManagerProxy::setProvider(std::unique_ptr<API::NotificationProvider>&& provider)
{
    if (!provider) {
        m_provider = makeUnique<API::NotificationProvider>();
        return;
    }

    m_provider = WTF::move(provider);
    m_provider->addNotificationManager(*this);
}

// WebContextSupplement

void WebNotificationManagerProxy::processPoolDestroyed()
{
    m_provider->removeNotificationManager(*this);
}

HashMap<String, bool> WebNotificationManagerProxy::notificationPermissions()
{
    return m_provider->notificationPermissions();
}

NODELETE static std::optional<WebPageProxyIdentifier> identifierForPagePointer(WebPageProxy* webPage)
{
    return webPage ? std::optional { webPage->identifier() } : std::nullopt;
}

WTF::UUID WebNotificationManagerProxy::resolveCloseNotificationID(API::Array& globalNotificationIDs, size_t index) const
{
    if (RefPtr intValue = globalNotificationIDs.at<API::UInt64>(index))
        return lookupUUIDForGlobalID(WebNotificationIdentifier { intValue->value() });
    if (RefPtr dataValue = globalNotificationIDs.at<API::Data>(index))
        return WTF::UUID::tryCreate(dataValue->span()).value_or(WTF::UUID { WTF::HashTableDeletedValue });
    return WTF::UUID { WTF::HashTableDeletedValue };
}

void WebNotificationManagerProxy::notifyProvider(bool isCancel, WebNotification& notification)
{
    if (isCancel)
        m_provider->cancel(notification);
    else
        m_provider->didDestroyNotification(notification);
}

void WebNotificationManagerProxy::providerClearNotifications(const WebNotificationIdentifierVector& ids)
{
    m_provider->clearNotifications(ids);
}

void WebNotificationManagerProxy::sendNotificationEvent(WebNotification& notification, NotificationEventKind kind)
{
    auto connection = notification.sourceConnection();
    if (!connection)
        return;
    switch (kind) {
    case NotificationEventKind::Show:
        connection->send(Messages::WebNotificationManager::DidShowNotification(notification.coreNotificationID()), 0);
        break;
    case NotificationEventKind::Click:
        connection->send(Messages::WebNotificationManager::DidClickNotification(notification.coreNotificationID()), 0);
        break;
    case NotificationEventKind::Close:
        connection->send(Messages::WebNotificationManager::DidCloseNotifications(Vector<WTF::UUID> { notification.coreNotificationID() }), 0);
        break;
    }
}

void WebNotificationManagerProxy::sendPersistentNotificationEvent(WebsiteDataStore& dataStore, WebNotification& notification, bool isClose)
{
    protect(dataStore.networkProcess())->processNotificationEvent(notification.data(), isClose ? NotificationEventType::Close : NotificationEventType::Click, [](bool) { });
}

static void setPushesAndNotificationsEnabledForOrigin(const WebCore::SecurityOriginData& origin, bool enabled)
{
    WebsiteDataStore::forEachWebsiteDataStore([&origin, enabled](WebsiteDataStore& dataStore) {
        if (dataStore.isPersistent())
            protect(dataStore.networkProcess())->setPushAndNotificationsEnabledForOrigin(dataStore.sessionID(), origin, enabled, []() { });
    });
}

static void removePushSubscriptionsForOrigins(const Vector<WebCore::SecurityOriginData>& origins)
{
    WebsiteDataStore::forEachWebsiteDataStore([&origins](WebsiteDataStore& dataStore) {
        if (dataStore.isPersistent()) {
            for (auto& origin : borrow(origins))
                protect(dataStore.networkProcess())->removePushSubscriptionsForOrigin(dataStore.sessionID(), origin, [originString = origin.toString()](auto&&) { });
        }
    });
}

static Vector<WebCore::SecurityOriginData> apiArrayToSecurityOrigins(API::Array* origins)
{
    if (!origins)
        return { };

    return Vector<WebCore::SecurityOriginData>(origins->size(), [origins](size_t i) {
        return origins->at<API::SecurityOrigin>(i)->securityOrigin();
    });
}

static Vector<String> apiArrayToSecurityOriginStrings(API::Array* origins)
{
    if (!origins)
        return { };

    return Vector<String>(origins->size(), [origins](size_t i) {
        return origins->at<API::SecurityOrigin>(i)->securityOrigin().toString();
    });
}

void WebNotificationManagerProxy::providerDidUpdateNotificationPolicy(const API::SecurityOrigin* origin, bool enabled)
{
    RELEASE_LOG(Notifications, "Provider did update notification policy for origin %" SENSITIVE_LOG_STRING " to %d", makeUTF8CString(origin->securityOrigin().toString()), enabled);

    auto originString = origin->securityOrigin().toString();
    if (originString.isEmpty())
        return;

    if (this == &serviceWorkerManagerSingleton()) {
        setPushesAndNotificationsEnabledForOrigin(origin->securityOrigin(), enabled);
        WebProcessPool::sendToAllRemoteWorkerProcesses(Messages::WebNotificationManager::DidUpdateNotificationDecision(originString, enabled));
        return;
    }

    if (RefPtr processPool = this->processPool())
        processPool->sendToAllProcesses(Messages::WebNotificationManager::DidUpdateNotificationDecision(originString, enabled));
}

void WebNotificationManagerProxy::providerDidRemoveNotificationPolicies(API::Array* origins)
{
    size_t size = origins->size();
    if (!size)
        return;

    if (this == &serviceWorkerManagerSingleton()) {
        removePushSubscriptionsForOrigins(apiArrayToSecurityOrigins(origins));
        WebProcessPool::sendToAllRemoteWorkerProcesses(Messages::WebNotificationManager::DidRemoveNotificationDecisions(apiArrayToSecurityOriginStrings(origins)));
        return;
    }

    if (RefPtr processPool = this->processPool())
        processPool->sendToAllProcesses(Messages::WebNotificationManager::DidRemoveNotificationDecisions(apiArrayToSecurityOriginStrings(origins)));
}

void WebNotificationManagerProxy::show(WebPageProxy* webPage, IPC::Connection& connection, const WebCore::NotificationData& notificationData, RefPtr<WebCore::NotificationResources>&& notificationResources)
{
    LOG_WITH_STREAM(Notifications, stream << "WebPageProxy ("_s << webPage << ") asking to show notification ("_s << notificationData.notificationID.toString() << ")"_s);

    auto notification = WebNotification::createNonPersistent(notificationData, identifierForPagePointer(webPage), connection);
    showImpl(webPage, WTF::move(notification), WTF::move(notificationResources));
}

bool WebNotificationManagerProxy::showPersistent(const WebsiteDataStore& dataStore, IPC::Connection* connection, const WebCore::NotificationData& notificationData, RefPtr<WebCore::NotificationResources>&& notificationResources)
{
    LOG_WITH_STREAM(Notifications, stream << "WebsiteDataStore ("_s << &dataStore << ") asking to show notification ("_s << notificationData.notificationID.toString() << ")"_s);

    auto notification = WebNotification::createPersistent(notificationData, dataStore.configuration().identifier(), connection);
    return showImpl(nullptr, WTF::move(notification), WTF::move(notificationResources));
}

bool WebNotificationManagerProxy::showImpl(WebPageProxy* webPage, Ref<WebNotification>&& notification, RefPtr<WebCore::NotificationResources>&& notificationResources)
{
    m_globalNotificationMap.set(notification->identifier(), notification->coreNotificationID());
    m_notifications.set(notification->coreNotificationID(), notification);
    return m_provider->show(webPage, notification.get(), WTF::move(notificationResources));
}

void WebNotificationManagerProxy::clearNotifications(WebPageProxy* webPage, const Vector<WTF::UUID>& pageNotificationIDs)
{
    handleClearNotifications(webPage, pageNotificationIDs);
}

WebNotification* WebNotificationManagerProxy::lookupNotification(const WTF::UUID& uuid) const
{
    return m_notifications.get(uuid);
}

WTF::UUID WebNotificationManagerProxy::lookupUUIDForGlobalID(WebNotificationIdentifier globalID) const
{
    auto it = m_globalNotificationMap.find(globalID);
    return it == m_globalNotificationMap.end() ? WTF::UUID { WTF::HashTableDeletedValue } : it->value;
}

void WebNotificationManagerProxy::eraseTrackedNotification(const WTF::UUID& uuid, WebNotificationIdentifier globalID, bool removeGlobal)
{
    m_notifications.remove(uuid);
    if (removeGlobal)
        m_globalNotificationMap.remove(globalID);
}

NotificationUUIDVector WebNotificationManagerProxy::notificationUUIDs() const
{
    return copyToVector(m_notifications.keys());
}

void WebNotificationManagerProxy::getNotifications(const URL& url, const String& tag, PAL::SessionID sessionID, CompletionHandler<void(Vector<NotificationData>&&)>&& callback)
{
    callback(handleGetNotifications(url.string(), tag, sessionID));
}

} // namespace WebKit
