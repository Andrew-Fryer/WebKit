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
#include "AuthenticationChallengeProxy.h"
#include "AuthenticationManager.h"
#include "BrowsingContextGroup.h"
#include "FormDataReference.h"
#include "NetworkProcessMessages.h"
#include "NetworkProcessProxyMessages.h"
#include "PageLoadState.h"
#include "RemotePageProxy.h"
#include "RemoteWorkerType.h"
#include "ResourceLoadInfo.h"
#include "SwiftCoding.h"
#include "WebFrameProxy.h"
#include "WebPageProxy.h"
#include "WebPageProxyTesting.h"
#include "WebProcessMessages.h"
#include "WebProcessProxy.h"
#include "WebsiteDataStore.h"
#include "WebsiteDataStoreClient.h"
#include <string>
#include <wtf/StdLibExtras.h>

#if PLATFORM(COCOA)
#include "WebPrivacyHelpers.h"
#endif

namespace WebKit {
using WeakPtrNetworkProcessProxy = WeakPtr<NetworkProcessProxy>;
using ProcessProxyRefHashSet = HashSet<Ref<WebProcessProxy>>;
// FIXME: Move adaptNavigationResponseProcessSwapHandler to Swift when WTF::CompletionHandler's Swift bridge accepts a trivially destructible rvalue-reference argument.
inline CompletionHandler<void(NavigationResponseProcessSwapResult&&)> adaptNavigationResponseProcessSwapHandler(CompletionHandler<void(NavigationResponseProcessSwapResult)>&& handler)
{
    return [handler = WTF::move(handler)](NavigationResponseProcessSwapResult&& result) mutable {
        handler(WTF::move(result));
    };
}
using RemoteWorkerTypeOptionSet = OptionSet<RemoteWorkerType>;
using OptionalWebPageProxyIdentifier = std::optional<WebPageProxyIdentifier>;
using OptionalMessageName = std::optional<IPC::MessageName>;
using OptionalFrameIdentifier = std::optional<WebCore::FrameIdentifier>;
using RefWebPageProxy = Ref<WebPageProxy>;
using MostVisibleWebPageHandler = CompletionHandler<void(RefWebPageProxy&&)>;
using RegistrableDomainHashSet = HashSet<WebCore::RegistrableDomain>;
using RegistrableDomainHashSetCompletionHandler = CompletionHandler<void(RegistrableDomainHashSet&&)>;
using ProcessIdentifierCompletionHandler = CompletionHandler<void(WebCore::ProcessIdentifier)>;
using PermissionStateCompletionHandler = CompletionHandler<void(WebCore::PermissionState)>;
using OptionalPermissionState = std::optional<WebCore::PermissionState>;
using OptionalPermissionStateCompletionHandler = CompletionHandler<void(OptionalPermissionState)>;
using NavigationResponseProcessSwapHandler = CompletionHandler<void(NavigationResponseProcessSwapResult)>;
using OptionalPageIdentifier = std::optional<WebCore::PageIdentifier>;
using OptionalPageIdentifierCompletionHandler = CompletionHandler<void(OptionalPageIdentifier)>;
using NavigateServiceWorkerClientResult = std::pair<std::optional<WebCore::PageIdentifier>, std::optional<WebCore::FrameIdentifier>>;
using NavigateServiceWorkerClientCompletionHandler = CompletionHandler<void(NavigateServiceWorkerClientResult)>;
using UInt64CompletionHandler = CompletionHandler<void(uint64_t)>;
inline std::optional<uint64_t> makeOptionalUInt64(uint64_t value) { return value; }

// What Swift's handlers (NetworkProcessProxy+Messages.swift) call for what it cannot: a pointer's address as RELEASE_LOG's %p prints it, and
// the sends, encoders and callbacks whose C++ parameters Swift cannot build.
template<typename T> std::string formatAddress(const T* pointer)
{
    char buffer[24];
    SAFE_SPRINTF(std::span { buffer }, "%p", static_cast<const void*>(pointer));
    return buffer;
}
inline std::string addressForLog(const NetworkProcessProxy* pointer) { return formatAddress(pointer); }
inline std::string addressForLog(const WebProcessProxy* pointer) { return formatAddress(pointer); }
inline std::string addressForLog(const AuxiliaryProcessProxy* pointer) { return formatAddress(pointer); }
#ifdef __OBJC__
inline std::string addressForLog(xpc_object_t object) { return formatAddress((__bridge const void*)object); }
#endif
inline bool containsProcess(const Vector<Ref<WebProcessProxy>>& processes, const WebProcessProxy& process)
{
    return processes.containsIf([&](auto& candidate) {
        return candidate.ptr() == &process;
    });
}
inline void rejectProtectionSpaceAndContinue(AuthenticationChallengeProxy& challenge) { challenge.listener().completeChallenge(AuthenticationChallengeDisposition::RejectProtectionSpaceAndContinue); }
Ref<AuthenticationChallengeProxy> createAuthenticationChallengeProxy(NetworkProcessProxy&, PAL::SessionID, WebCore::AuthenticationChallenge&&, AuthenticationChallengeIdentifier);
void discardViewSnapshotsForOrigin(const WebCore::SecurityOriginData&);
inline void addProcess(ProcessProxyRefHashSet& processes, Ref<WebProcessProxy>&& process) { processes.add(WTF::move(process)); }
void handOverTransferredImageBuffers(Vector<WebCore::ImageBufferTransferIdentifier>&&, WebCore::ProcessIdentifier);

inline void encodeNavigationResponseCancelLoad(IPC::SwiftReplyEncoder& encoder)
{
    encoder.encodeWithArgumentCoder(NavigationResponseProcessSwapResult { NavigationResponseWithoutProcessSwap::CancelLoad });
}

inline void navigateServiceWorkerClient(WebFrameProxy& frame, WebCore::ScriptExecutionContextIdentifier document, const URL& url, CompletionHandler<void(std::pair<std::optional<WebCore::PageIdentifier>, std::optional<WebCore::FrameIdentifier>>)>&& completionHandler)
{
    frame.navigateServiceWorkerClient(document, url, [completionHandler = WTF::move(completionHandler)](auto page, auto frame) mutable {
        completionHandler({ page, frame });
    });
}

inline Vector<Ref<WebProcessProxy>> remoteProcesses(const WebPageProxy& page)
{
    Vector<Ref<WebProcessProxy>> processes;
    protect(page.browsingContextGroup())->forEachRemotePage(page, [&](auto& remotePage) { processes.append(remotePage.process()); });
    return processes;
}

inline void withMostVisibleWebPage(PAL::SessionID sessionID, const WebCore::SecurityOriginData& topOrigin, CompletionHandler<void(RefWebPageProxy&&)>&& found, CompletionHandler<void()>&& notFound)
{
    WebPageProxy::forMostVisibleWebPageIfAny(sessionID, topOrigin, [found = WTF::move(found), notFound = WTF::move(notFound)](WebPageProxy* page) mutable {
        if (page)
            found(*page);
        else
            notFound();
    });
}

inline void fetchAndRemoveDataForRegistrableDomains(WebsiteDataStore& store, OptionSet<WebsiteDataType> dataTypes, OptionSet<WebsiteDataFetchOption> fetchOptions, Vector<WebCore::RegistrableDomain>&& domains, CompletionHandler<void(HashSet<WebCore::RegistrableDomain>&&)>&& completionHandler)
{
    store.fetchDataForRegistrableDomains(dataTypes, fetchOptions, WTF::move(domains), [dataTypes, store = Ref { store }, completionHandler = WTF::move(completionHandler)](Vector<WebsiteDataRecord>&& matchingDataRecords, HashSet<WebCore::RegistrableDomain>&& domainsWithMatchingDataRecords) mutable {
        store->removeData(dataTypes, WTF::move(matchingDataRecords), [domainsWithMatchingDataRecords = WTF::move(domainsWithMatchingDataRecords), completionHandler = WTF::move(completionHandler)] mutable {
            completionHandler(WTF::move(domainsWithMatchingDataRecords));
        });
    });
}

// FIXME: Remove this when Swift can make a CompletionHandler whose argument is a const reference.
inline void originDirectoryForTesting(WebsiteDataStore& store, WebCore::ClientOrigin&& origin, OptionSet<WebsiteDataType> type, CompletionHandler<void(String)>&& completionHandler)
{
    store.originDirectoryForTesting(WTF::move(origin), type, [completionHandler = WTF::move(completionHandler)](const String& directory) mutable {
        completionHandler(String { directory });
    });
}

inline void cookiesDidChange(WebsiteDataStore& store)
{
    store.cookieStore().cookiesDidChange();
}

inline bool pageIsAtOrigin(const WebPageProxy& page, const WebCore::SecurityOriginData& origin)
{
    return WebCore::SecurityOriginData::fromURL(page.pageLoadState().url()) == origin;
}

inline Vector<Ref<WebProcessProxy>> storeProcesses(const WebsiteDataStore& store)
{
    return WTF::map(store.processes(), [](auto& process) {
        return Ref { process };
    });
}

inline void sendDeleteWebsiteDataForOrigin(WebProcessProxy& process, OptionSet<WebsiteDataType> dataTypes, const WebCore::ClientOrigin& origin, CompletionHandler<void()>&& completionHandler)
{
    process.sendWithAsyncReply(Messages::WebProcess::DeleteWebsiteDataForOrigin(dataTypes, origin), WTF::move(completionHandler));
}

inline void sendReloadExecutionContextsForOrigin(WebProcessProxy& process, const WebCore::ClientOrigin& origin, std::optional<WebCore::FrameIdentifier> triggeringFrame, CompletionHandler<void()>&& completionHandler)
{
    process.sendWithAsyncReply(Messages::WebProcess::ReloadExecutionContextsForOrigin(origin, triggeringFrame), WTF::move(completionHandler));
}

inline void sendDidIncreaseQuota(NetworkProcessProxy& process, PAL::SessionID sessionID, const WebCore::ClientOrigin& origin, QuotaIncreaseRequestIdentifier identifier, std::optional<uint64_t> result)
{
    process.send(Messages::NetworkProcess::DidIncreaseQuota(sessionID, origin, identifier, result), 0);
}

} // namespace WebKit
