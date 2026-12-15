/*
 * Copyright (C) 2014-2019 Apple Inc. All rights reserved.
 * Copyright (C) 2026 Apple Inc. All rights reserved.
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
#include "WebsiteDataStoreClientCocoa.h"

#include "AuthenticationDecisionListener.h"
#include "WebPageProxy.h"
#include <WebCore/ResourceResponseBase.h>
#include <wtf/Seconds.h>
#include <wtf/TZoneMallocInlines.h>

namespace WebKit {

WTF_MAKE_TZONE_ALLOCATED_IMPL(WebsiteDataStoreClientCocoa);

WebsiteDataStoreClientCocoa::WebsiteDataStoreClientCocoa(WKWebsiteDataStoreClientHolder *holder)
    : m_holder(holder)
{
}

WebsiteDataStoreClientCocoa::~WebsiteDataStoreClientCocoa() = default;

void WebsiteDataStoreClientCocoa::requestStorageSpace(const WebCore::SecurityOriginData& topOrigin, const WebCore::SecurityOriginData& frameOrigin, uint64_t quota, uint64_t currentSize, uint64_t spaceRequired, CompletionHandler<void(std::optional<uint64_t>)>&& completionHandler)
{
    storageSpaceRequested(URL { topOrigin.toString() }, URL { frameOrigin.toString() }, quota, currentSize, spaceRequired, WTF::move(completionHandler));
}

void WebsiteDataStoreClientCocoa::requestBackgroundFetchPermission(const WebCore::SecurityOriginData& topOrigin, const WebCore::SecurityOriginData& frameOrigin, CompletionHandler<void(bool)>&& completionHandler)
{
    backgroundFetchPermissionRequested(URL { topOrigin.toString() }, URL { frameOrigin.toString() }, WTF::move(completionHandler));
}

void WebsiteDataStoreClientCocoa::didReceiveAuthenticationChallenge(Ref<AuthenticationChallengeProxy>&& challenge)
{
    Ref proxy = challenge;
    authenticationChallengeReceived(proxy.get(), AuthenticationChallengeHandlerBox::create(CompletionHandler<void(AuthenticationChallengeDisposition, WebCore::Credential)> { [challenge = WTF::move(challenge)](AuthenticationChallengeDisposition disposition, WebCore::Credential credential) {
        challenge->listener().completeChallenge(disposition, credential);
    }, CompletionHandlerCallThread::AnyThread }).get());
}

void WebsiteDataStoreClientCocoa::webCryptoMasterKey(CompletionHandler<void(std::optional<Vector<uint8_t>>&&)>&& completionHandler)
{
    masterKeyRequested(MasterKeyHandlerBox::create([completionHandler = WTF::move(completionHandler)](OptionalMasterKey key) mutable {
        completionHandler(WTF::move(key));
    }).get());
}

void WebsiteDataStoreClientCocoa::getDisplayedNotifications(const WebCore::SecurityOriginData& origin, CompletionHandler<void(Vector<WebCore::NotificationData>&&)>&& completionHandler)
{
    displayedNotificationsRequested(origin, NotificationDataVectorHandlerBox::create([completionHandler = WTF::move(completionHandler)](NotificationDataVector notifications) mutable {
        completionHandler(WTF::move(notifications));
    }).get());
}

void WebsiteDataStoreClientCocoa::openWindowFromServiceWorker(const String& url, const WebCore::SecurityOriginData& serviceWorkerOrigin, CompletionHandler<void(WebPageProxy*)>&& callback)
{
    openWindowRequested(URL { url }, serviceWorkerOrigin, WebPageProxyHandlerBox::create(WTF::move(callback)).get());
}

} // namespace WebKit
