/*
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
#include "InspectorStorageAgent.h"

#include "WebInspectorBackendMessages.h"
#include "WebKit-Swift.h"
#include "WebsiteDataStore.h"
#include <JavaScriptCore/InspectorProtocolObjects.h>
#include <WebCore/SecurityOriginData.h>
#include <wtf/StdLibExtras.h>
#include <wtf/TZoneMallocInlines.h>
#include <wtf/URL.h>

namespace WebKit {

using namespace Inspector;
using Cookie = Inspector::Protocol::Storage::Cookie;
using PartitionKey = Inspector::Protocol::Storage::PartitionKey;

Ref<InspectorStorageAgentCallback> InspectorStorageAgentCallback::create(CallbackVariant&& callback)
{
    return adoptRef(*new InspectorStorageAgentCallback(WTF::move(callback)));
}

InspectorStorageAgentCallback::InspectorStorageAgentCallback(CallbackVariant&& callback)
    : m_callback(WTF::move(callback))
{
}

void InspectorStorageAgentCallback::sendSuccess(JSON::Array* cookies, JSON::Object& partitionKey)
{
    auto key = PartitionKey::create().release();
    if (auto sourceOrigin = partitionKey.getString("sourceOrigin"_s); !sourceOrigin.isEmpty())
        key->setSourceOrigin(sourceOrigin);
    WTF::switchOn(m_callback, [&](Ref<Inspector::StorageBackendDispatcherHandler::GetCookiesCallback>& target) {
        if (cookies)
            target->sendSuccess(Inspector::Protocol::BindingTraits<JSON::ArrayOf<Cookie>>::runtimeCast(Ref { *cookies }), WTF::move(key));
    }, [&](auto& target) {
        target->sendSuccess(WTF::move(key));
    });
}

void InspectorStorageAgentCallback::sendFailure(const String& error)
{
    WTF::switchOn(m_callback, [&](auto& target) {
        target->sendFailure(error);
    });
}

namespace InspectorStorageAgentSupport {

// FIXME: Move to Swift when API::HTTPCookieStore and WebFrameProxy traversal are directly accessible from Swift.
RefPtr<API::HTTPCookieStore> cookieStoreForPage(WebPageProxy& page)
{
    return &protect(page.websiteDataStore())->cookieStore();
}

Ref<WebProcessProxy> frameProcess(WebFrameProxy& frame)
{
    return frame.process();
}

String frameRegistrableDomain(WebFrameProxy& frame)
{
    WebCore::RegistrableDomain site { frame.url() };
    return site.isEmpty() ? String { } : site.string().convertToASCIILowercase();
}

String registrableDomainForHost(const String& host)
{
    WebCore::RegistrableDomain site { WebCore::SecurityOriginData { "https"_s, host, std::nullopt } };
    return site.string().convertToASCIILowercase();
}

RefPtr<WebFrameProxy> nextFrame(WebFrameProxy& frame)
{
    return frame.traverseNext().frame;
}

String pageSourceOrigin(WebPageProxy& page)
{
    URL pageURL { page.currentURL() };
    if (!pageURL.isValid())
        return { };
    return WebCore::SecurityOriginData::fromURL(pageURL).toString();
}

// FIXME: Move to Swift when WebInspectorBackend.messages.in generates Swift async-reply senders.
void sendGetFrameCookies(WebPageProxy& page, WebProcessProxy& process, FrameIDVector&& frameIDs, CookiesCompletionHandler&& completionHandler)
{
    process.sendWithAsyncReply(Messages::WebInspectorBackend::GetFrameCookies { WTF::move(frameIDs) }, WTF::move(completionHandler), page.webPageIDInProcess(process));
}

} // namespace InspectorStorageAgentSupport

WTF_MAKE_TZONE_ALLOCATED_IMPL(InspectorStorageAgent);

InspectorStorageAgent::InspectorStorageAgent(WebPageAgentContext& context)
    : InspectorAgentBase("Storage"_s, context)
    , m_backendDispatcher(Inspector::StorageBackendDispatcher::create(protect(context.backendDispatcher), this))
    , m_inspectedPage(context.inspectedPage)
{
}

InspectorStorageAgent::~InspectorStorageAgent() = default;

void InspectorStorageAgent::didCreateFrontendAndBackend()
{
}

void InspectorStorageAgent::willDestroyFrontendAndBackend(Inspector::DisconnectReason)
{
}

Inspector::Protocol::ErrorStringOr<void> InspectorStorageAgent::enable()
{
    return { };
}

Inspector::Protocol::ErrorStringOr<void> InspectorStorageAgent::disable()
{
    return { };
}

// FIXME: Move InspectorStorageAgent handlers to Swift when Swift can implement C++ virtual overrides.
void InspectorStorageAgent::getCookies(RefPtr<JSON::Object>&& filter, RefPtr<JSON::Object>&& partition, Ref<GetCookiesCallback>&& callback)
{
    WebKit::inspectorStorageAgentGetCookies(protect(m_inspectedPage).ptr(), filter.get(), partition.get(), InspectorStorageAgentCallback::create(WTF::move(callback)).ptr());
}

void InspectorStorageAgent::setCookie(Ref<JSON::Object>&& cookie, RefPtr<JSON::Object>&& partition, Ref<SetCookieCallback>&& callback)
{
    WebKit::inspectorStorageAgentSetCookie(protect(m_inspectedPage).ptr(), cookie.ptr(), partition.get(), InspectorStorageAgentCallback::create(WTF::move(callback)).ptr());
}

void InspectorStorageAgent::deleteCookies(RefPtr<JSON::Object>&& filter, RefPtr<JSON::Object>&& partition, Ref<DeleteCookiesCallback>&& callback)
{
    WebKit::inspectorStorageAgentDeleteCookies(protect(m_inspectedPage).ptr(), filter.get(), partition.get(), InspectorStorageAgentCallback::create(WTF::move(callback)).ptr());
}

} // namespace WebKit
