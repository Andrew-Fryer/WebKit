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

#include <WebCore/RegistrableDomain.h>
#include <WebCore/Site.h>
#include <wtf/CompletionHandler.h>
#include <wtf/Function.h>
#include <wtf/HashMap.h>
#include <wtf/HashSet.h>
#include <wtf/OptionSet.h>
#include <wtf/TZoneMalloc.h>
#include <wtf/ThreadSafeWeakPtr.h>
#include <wtf/WallTime.h>

namespace WebKit {

class IsolatedSiteState;

// What the Swift state calls back into: the fetch (finds the store by its token and runs its fetcher; false when no store
// has the token or its fetcher is gone, which the state treats as an answer without data).
bool isolatedSiteStoreFetchUserInteractions(uint64_t token);

// The logic and the database are IsolatedSiteState's, in Swift. This class keeps the fetcher, whose answer it flattens
// for Swift (isolatedSiteStoreFetchUserInteractions); the high-value fraud target check, whose singleton() Swift imports
// only as an unsafe pointer; and the reference counting its callers use, since Swift cannot derive from the C++ base.
class IsolatedSiteStore final : public ThreadSafeRefCountedAndCanMakeThreadSafeWeakPtr<IsolatedSiteStore, WTF::DestructionThread::MainRunLoop> {
    WTF_MAKE_TZONE_ALLOCATED(IsolatedSiteStore);
public:
    enum class Signal : uint8_t {
        Autofill = 1 << 0,
        FirstPartyVisit = 1 << 1,
        FirstPartyUserGesture = 1 << 2,
        HighValueFraudTarget = 1 << 3,
    };

    using UserInteractionDomainFetcher = Function<void(CompletionHandler<void(std::optional<HashMap<WebCore::RegistrableDomain, WallTime>>&&)>&&)>;
    static Ref<IsolatedSiteStore> create(const String& databaseDirectoryPath, UserInteractionDomainFetcher&&, bool highValueFraudTargetDomainsEnabled, HashSet<WebCore::RegistrableDomain>&& additionalSitesForTesting);
    ~IsolatedSiteStore();

    void addSite(const WebCore::Site&, Signal);
    OptionSet<Signal> reasonsFor(const WebCore::Site&) const;
    bool containsDomain(const WebCore::RegistrableDomain&) const;
    void allDomains(CompletionHandler<void(Vector<WebCore::RegistrableDomain>&&)>&&);
    void removeAllSites(CompletionHandler<void()>&&);
    void removeSitesUpdatedSince(WallTime, CompletionHandler<void()>&&);
    void removeSites(Vector<WebCore::RegistrableDomain>&&, CompletionHandler<void()>&&);

    // Aggregated across every page using the owning WebsiteDataStore; see
    // WebsiteDataStore::updateIsolatedSiteStoreSettings().
    void setHighValueFraudTargetDomainsEnabled(bool);

    bool isReady() const;
    void whenReady(CompletionHandler<void()>&&);

    void setMaximumSiteCountForTesting(uint32_t);

private:
    IsolatedSiteStore(const String& databaseDirectoryPath, UserInteractionDomainFetcher&&, bool highValueFraudTargetDomainsEnabled, HashSet<WebCore::RegistrableDomain>&&);

    friend bool isolatedSiteStoreFetchUserInteractions(uint64_t);

    bool isHighValueFraudTargetDomain(const WebCore::RegistrableDomain&) const;

    // The reference keeps the store alive until the answer, as the C++ lambdas waiting for the load did.
    template<typename... Arguments> CompletionHandler<void(Arguments...)> keepingAlive(CompletionHandler<void(Arguments...)>&& handler)
    {
        return [protectedThis = Ref { *this }, handler = WTF::move(handler)](Arguments... arguments) mutable {
            handler(WTF::move(arguments)...);
        };
    }

    UserInteractionDomainFetcher m_userInteractionDomainFetcher;
    bool m_highValueFraudTargetDomainsEnabled { false };
    std::unique_ptr<IsolatedSiteState> m_state;
};

} // namespace WebKit
