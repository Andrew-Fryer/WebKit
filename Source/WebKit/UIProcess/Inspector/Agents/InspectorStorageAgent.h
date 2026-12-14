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

#pragma once

#include "APIHTTPCookieStore.h"
#include "WebFrameProxy.h"
#include "WebPageInspectorAgentBase.h"
#include "WebPageProxy.h"
#include "WebProcessProxy.h"
#include <JavaScriptCore/InspectorBackendDispatchers.h>
#include <WebCore/Cookie.h>
#include <WebCore/FrameIdentifier.h>
#include <wtf/CheckedPtr.h>
#include <wtf/CompletionHandler.h>
#include <wtf/Forward.h>
#include <wtf/JSONValues.h>
#include <wtf/RefPtr.h>
#include <wtf/SwiftBridging.h>
#include <wtf/TZoneMalloc.h>
#include <wtf/Variant.h>
#include <wtf/Vector.h>
#include <wtf/WeakRef.h>
#include <wtf/text/WTFString.h>

namespace WebKit {

class InspectorStorageAgentCallback final : public RefCounted<InspectorStorageAgentCallback> {
public:
    using CallbackVariant = Variant<Ref<Inspector::StorageBackendDispatcherHandler::GetCookiesCallback>, Ref<Inspector::StorageBackendDispatcherHandler::SetCookieCallback>, Ref<Inspector::StorageBackendDispatcherHandler::DeleteCookiesCallback>>;
    static Ref<InspectorStorageAgentCallback> create(CallbackVariant&&);
    void sendSuccess(JSON::Array*, JSON::Object& partitionKey);
    void sendFailure(const String& error);

private:
    explicit InspectorStorageAgentCallback(CallbackVariant&&);
    CallbackVariant m_callback;
};

namespace InspectorStorageAgentSupport {

using CookieVector = Vector<WebCore::Cookie>;
using FrameIDVector = Vector<WebCore::FrameIdentifier>;
using CookiesCompletionHandler = CompletionHandler<void(Vector<WebCore::Cookie>&&)>;
using RefPtrJSONObject = RefPtr<JSON::Object>;

// FIXME: Remove when Swift can upcast Ref<JSON::Object> to Ref<JSON::ObjectBase>&& and wrap RefPtr<JSON::Object> directly.
inline void appendJSONObject(JSON::Array& array, JSON::Object& object)
{
    array.pushObject(Ref<JSON::ObjectBase>(object));
}

inline RefPtrJSONObject makeRefPtrJSONObject(JSON::Object& object)
{
    return &object;
}

RefPtr<API::HTTPCookieStore> cookieStoreForPage(WebPageProxy&);
Ref<WebProcessProxy> frameProcess(WebFrameProxy&);
String frameRegistrableDomain(WebFrameProxy&);
String registrableDomainForHost(const String&);
RefPtr<WebFrameProxy> nextFrame(WebFrameProxy&);
String pageSourceOrigin(WebPageProxy&);
void sendGetFrameCookies(WebPageProxy&, WebProcessProxy&, FrameIDVector&&, CookiesCompletionHandler&&);

} // namespace InspectorStorageAgentSupport

class InspectorStorageAgent final : public InspectorAgentBase, public Inspector::StorageBackendDispatcherHandler, public CanMakeCheckedPtr<InspectorStorageAgent> {
    WTF_MAKE_NONCOPYABLE(InspectorStorageAgent);
    WTF_MAKE_TZONE_ALLOCATED(InspectorStorageAgent);
    WTF_OVERRIDE_DELETE_FOR_CHECKED_PTR(InspectorStorageAgent);
public:
    OVERRIDE_ABSTRACT_CAN_MAKE_CHECKEDPTR(CanMakeCheckedPtr);

    SWIFT_UNSAFE explicit InspectorStorageAgent(WebPageAgentContext&);
    ~InspectorStorageAgent();

    // InspectorAgentBase
    void didCreateFrontendAndBackend();
    void willDestroyFrontendAndBackend(Inspector::DisconnectReason);

    // StorageBackendDispatcherHandler
    Inspector::Protocol::ErrorStringOr<void> enable();
    Inspector::Protocol::ErrorStringOr<void> disable();
    void getCookies(RefPtr<JSON::Object>&& filter, RefPtr<JSON::Object>&& partition, Ref<GetCookiesCallback>&&);
    void setCookie(Ref<JSON::Object>&& cookie, RefPtr<JSON::Object>&& partition, Ref<SetCookieCallback>&&);
    void deleteCookies(RefPtr<JSON::Object>&& filter, RefPtr<JSON::Object>&& partition, Ref<DeleteCookiesCallback>&&);

private:
    const Ref<Inspector::StorageBackendDispatcher> m_backendDispatcher;
    WeakRef<WebPageProxy> m_inspectedPage;
};

static_assert(!std::is_trivially_destructible_v<InspectorStorageAgent>);

} // namespace WebKit
