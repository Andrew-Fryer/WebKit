/*
 * Copyright (C) 2025 Apple Inc. All rights reserved.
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
#include "BidiStorageAgent.h"

#if ENABLE(WEBDRIVER_BIDI)

#include "BidiBrowserAgent.h"
#include "Logging.h"
#include "WebAutomationSession.h"
#include "WebDriverBidiProcessor.h"
#include "WebDriverBidiProtocolObjects.h"
#include "WebKit-Swift.h"
#include "WebPageProxy.h"
#include "WebsiteDataStore.h"
#include <WebCore/Cookie.h>
#include <wtf/Borrow.h>
#include <wtf/Deque.h>
#include <wtf/TZoneMallocInlines.h>
#include <wtf/URL.h>

namespace WebKit {

using namespace Inspector;
using BytesValue = Inspector::Protocol::BidiStorage::BytesValue;
using BytesValueType = Inspector::Protocol::BidiStorage::BytesValueType;
using PartitionKey = Inspector::Protocol::BidiStorage::PartitionKey;
using ProtocolCookie = Inspector::Protocol::BidiStorage::Cookie;

WTF_MAKE_TZONE_ALLOCATED_IMPL(BidiStorageAgent);

BidiStorageAgent::BidiStorageAgent(WebAutomationSession& session, BackendDispatcher& backendDispatcher)
    : m_session(session)
    , m_storageDomainDispatcher(BidiStorageBackendDispatcher::create(backendDispatcher, this))
{
}

BidiStorageAgent::~BidiStorageAgent() = default;

Ref<ProtocolCookie> BidiStorageAgent::serializeCookie(const WebCore::Cookie& cookie)
{
    auto fields = bidiStorageSerializeCookieFields(cookie);
    auto value = BytesValue::create()
        .setType(BytesValueType::String)
        .setValue(cookie.value)
        .release();

    auto result = ProtocolCookie::create()
        .setName(cookie.name)
        .setValue(WTF::move(value))
        .setDomain(fields.domain)
        .setPath(cookie.path)
        .setSize(fields.size)
        .setHttpOnly(cookie.httpOnly)
        .setSecure(cookie.secure)
        .setSameSite(fields.sameSite)
        .release();

    if (fields.expiry)
        result->setExpiry(*fields.expiry);

    return result;
}

Inspector::Protocol::ErrorStringOr<BidiCookieFilter> BidiCookieFilter::fromProtocol(const RefPtr<JSON::Object>& protocolFilter)
{
    auto result = bidiCookieFilterFromProtocol(protocolFilter.get());
    if (!result.error.isEmpty())
        return makeUnexpected(WTF::move(result.error));
    return WTF::move(result.filter);
}

bool BidiCookieFilter::matches(const WebCore::Cookie& cookie) const
{
    return bidiCookieFilterMatches(*this, cookie);
}

Ref<API::HTTPCookieStore> BidiStoragePartition::cookieStore() const
{
    return protect(dataStore.get())->cookieStore();
}

bool BidiStoragePartition::containsCookie(const WebCore::Cookie& cookie) const
{
    return bidiStoragePartitionContainsCookie(sourceOriginHost, cookie);
}

namespace BidiStorageAgentSupport {

bool resolvePartitionStore(WebAutomationSession& session, bool isContext, const String& identifier, ResolvedPartition& outPartition)
{
    if (isContext) {
        auto handles = session.extractBrowsingContextHandles(identifier);
        RefPtr page = handles ? session.webPageProxyForHandle(handles->first) : nullptr;
        if (!page)
            return false;
        outPartition.dataStore = page->websiteDataStore();
        outPartition.userContext = session.bidiProcessor().browserAgent().userContextForPage(*page);
        return true;
    }
    outPartition.dataStore = session.bidiProcessor().browserAgent().dataStoreForUserContext(identifier);
    return !!outPartition.dataStore;
}

bool parseSourceOrigin(const String& sourceOrigin, String& outHost, String& outSerializedOrigin)
{
    URL sourceOriginURL { sourceOrigin };
    if (!sourceOriginURL.isValid() || sourceOriginURL.host().isEmpty())
        return false;
    outHost = sourceOriginURL.host().toString();
    outSerializedOrigin = sourceOriginURL.protocolHostAndPort();
    return true;
}

} // namespace BidiStorageAgentSupport

Inspector::Protocol::ErrorStringOr<BidiStoragePartition> BidiStorageAgent::resolveStoragePartition(const RefPtr<JSON::Object>& partitionSpec)
{
    RefPtr session = m_session;
    auto resolved = bidiStorageResolvePartition(partitionSpec.get(), session.get());
    if (!resolved.error.isEmpty())
        return makeUnexpected(WTF::move(resolved.error));

    auto partitionKey = PartitionKey::create().release();
    if (!resolved.sourceOrigin.isNull())
        partitionKey->setSourceOrigin(resolved.sourceOrigin);
    partitionKey->setUserContext(resolved.userContext);
    return BidiStoragePartition { resolved.dataStore.releaseNonNull(), WTF::move(partitionKey), WTF::move(resolved.sourceOriginHost) };
}

void BidiStorageAgent::getCookies(RefPtr<JSON::Object>&& optionalFilter, RefPtr<JSON::Object>&& optionalPartition, Inspector::CommandCallbackOf<Ref<JSON::ArrayOf<ProtocolCookie>>, Ref<PartitionKey>>&& callback)
{
    auto filter = BidiCookieFilter::fromProtocol(optionalFilter);
    if (!filter) {
        callback(makeUnexpected(filter.error()));
        return;
    }

    auto partition = resolveStoragePartition(optionalPartition);
    if (!partition) {
        callback(makeUnexpected(partition.error()));
        return;
    }

    Ref cookieStore = partition->cookieStore();
    cookieStore->cookies([callback = WTF::move(callback), filter = WTF::move(*filter), partition = WTF::move(*partition)](Vector<WebCore::Cookie>&& storedCookies) mutable {
        auto cookies = JSON::ArrayOf<ProtocolCookie>::create();
        for (const auto& cookie : borrow(storedCookies)) {
            if (partition.containsCookie(cookie) && filter.matches(cookie))
                cookies->addItem(serializeCookie(cookie));
        }
        callback({ { WTF::move(cookies), WTF::move(partition.partitionKey) } });
    });
}

void BidiStorageAgent::setCookie(Ref<JSON::Object>&& cookie, RefPtr<JSON::Object>&& optionalPartition, Inspector::CommandCallback<Ref<PartitionKey>>&& callback)
{
    auto partition = resolveStoragePartition(optionalPartition);
    if (!partition) {
        callback(makeUnexpected(partition.error()));
        return;
    }

    auto parsed = bidiStorageParseSetCookie(cookie.ptr());
    if (!parsed.error.isEmpty()) {
        callback(makeUnexpected(WTF::move(parsed.error)));
        return;
    }

    Vector<WebCore::Cookie> cookiesToSet;
    cookiesToSet.append(WTF::move(parsed.cookie));

    Ref cookieStore = partition->cookieStore();
    cookieStore->setCookies(WTF::move(cookiesToSet), [callback = WTF::move(callback), partitionKey = WTF::move(partition->partitionKey)] mutable {
        callback({ WTF::move(partitionKey) });
    });
}

static void deleteCookiesSequentially(RefPtr<API::HTTPCookieStore> store, Deque<WebCore::Cookie> cookies, Ref<PartitionKey> partitionKey, Inspector::CommandCallback<Ref<PartitionKey>> callback)
{
    if (cookies.isEmpty()) {
        callback({ partitionKey });
        return;
    }
    WebCore::Cookie cookie = cookies.takeFirst();
    store->deleteCookie(cookie, [store, cookies = WTF::move(cookies), partitionKey = WTF::move(partitionKey), callback = WTF::move(callback)] mutable {
        deleteCookiesSequentially(store, WTF::move(cookies), partitionKey, WTF::move(callback));
    });
}

void BidiStorageAgent::deleteCookies(RefPtr<JSON::Object>&& optionalFilter, RefPtr<JSON::Object>&& optionalPartition, Inspector::CommandCallback<Ref<PartitionKey>>&& callback)
{
    auto filter = BidiCookieFilter::fromProtocol(optionalFilter);
    if (!filter) {
        callback(makeUnexpected(filter.error()));
        return;
    }

    auto partition = resolveStoragePartition(optionalPartition);
    if (!partition) {
        callback(makeUnexpected(partition.error()));
        return;
    }

    Ref cookieStore = partition->cookieStore();
    cookieStore->cookies([callback = WTF::move(callback), filter = WTF::move(*filter), partition = WTF::move(*partition), cookieStore](Vector<WebCore::Cookie>&& fetchedCookies) mutable {
        Deque<WebCore::Cookie> toDelete;
        for (auto& cookie : borrow(fetchedCookies)) {
            if (partition.containsCookie(cookie) && filter.matches(cookie))
                toDelete.append(cookie);
        }

        if (toDelete.isEmpty()) {
            callback({ WTF::move(partition.partitionKey) });
            return;
        }

        LOG(Automation, "deleteCookies: %zu cookies matched; deleting one-by-one.", toDelete.size());
        deleteCookiesSequentially(WTF::move(cookieStore), WTF::move(toDelete), WTF::move(partition.partitionKey), WTF::move(callback));
    });
}

} // namespace WebKit

#endif // ENABLE(WEBDRIVER_BIDI)
