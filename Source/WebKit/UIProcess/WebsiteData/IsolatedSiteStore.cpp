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
#include "IsolatedSiteStore.h"

#include "WebKit-Swift.h"
#include <wtf/MainThread.h>
#include <wtf/NeverDestroyed.h>
#include <wtf/TZoneMallocInlines.h>

#if PLATFORM(COCOA)
#include "WebPrivacyHelpers.h"
#endif

namespace WebKit {

WTF_MAKE_TZONE_ALLOCATED_IMPL(IsolatedSiteStore);

// The stores by token, for the Swift state's fetch. Main thread only.
static HashMap<uint64_t, ThreadSafeWeakPtr<IsolatedSiteStore>>& storesByToken()
{
    static NeverDestroyed<HashMap<uint64_t, ThreadSafeWeakPtr<IsolatedSiteStore>>> stores;
    return stores;
}

Ref<IsolatedSiteStore> IsolatedSiteStore::create(const String& databaseDirectoryPath, UserInteractionDomainFetcher&& userInteractionDomainFetcher, bool highValueFraudTargetDomainsEnabled, HashSet<WebCore::RegistrableDomain>&& additionalSitesForTesting)
{
    return adoptRef(*new IsolatedSiteStore(databaseDirectoryPath, WTF::move(userInteractionDomainFetcher), highValueFraudTargetDomainsEnabled, WTF::move(additionalSitesForTesting)));
}

IsolatedSiteStore::IsolatedSiteStore(const String& databaseDirectoryPath, UserInteractionDomainFetcher&& userInteractionDomainFetcher, bool highValueFraudTargetDomainsEnabled, HashSet<WebCore::RegistrableDomain>&& additionalSitesForTesting)
    : m_userInteractionDomainFetcher(WTF::move(userInteractionDomainFetcher))
    , m_highValueFraudTargetDomainsEnabled(highValueFraudTargetDomainsEnabled)
    , m_state(makeUniqueWithoutFastMallocCheck<IsolatedSiteState>(IsolatedSiteState::init(databaseDirectoryPath, !!m_userInteractionDomainFetcher, copyToVector(additionalSitesForTesting))))
{
    storesByToken().add(m_state->token(), ThreadSafeWeakPtr { *this });
}

IsolatedSiteStore::~IsolatedSiteStore()
{
    storesByToken().remove(m_state->token());
}

// A removal's reference keeps the store alive until the state has run it, as the C++ lambda waiting for the load did
// (whenLoaded in IsolatedSiteStore.cpp at 81805fda): not until the answer, which a task queued behind the last release
// does not need the store for. The state calls the box when it has run the removal, and the reference goes with it.
static Ref<VoidHandlerBox> holdUntilRun(Ref<IsolatedSiteStore>&& store)
{
    return VoidHandlerBox::create([store = WTF::move(store)] { });
}

bool isolatedSiteStoreFetchUserInteractions(uint64_t token)
{
    RefPtr store = storesByToken().get(token);
    if (!store || !store->m_userInteractionDomainFetcher)
        return false;

    std::exchange(store->m_userInteractionDomainFetcher, { })([store = store.releaseNonNull()](std::optional<HashMap<WebCore::RegistrableDomain, WallTime>>&& domains) {
        // The map is flattened here, in its iteration order, as the Swift state's imported HashMap read back empty.
        Vector<WebCore::RegistrableDomain> names;
        Vector<double> seconds;
        if (domains) {
            for (auto& [domain, time] : *domains) {
                names.append(domain);
                seconds.append(time.secondsSinceEpoch().value());
            }
        }
        store->m_state->didFetchUserInteractionDomains(!!domains, WTF::move(names), WTF::move(seconds));
    });
    return true;
}

void IsolatedSiteStore::addSite(const WebCore::Site& site, Signal signal)
{
    m_state->addSite(site.domain().string(), static_cast<uint8_t>(signal));
}

OptionSet<IsolatedSiteStore::Signal> IsolatedSiteStore::reasonsFor(const WebCore::Site& site) const
{
    return OptionSet<Signal>::fromRaw(m_state->reasonsFor(site.domain().string(), isHighValueFraudTargetDomain(site.domain())));
}

bool IsolatedSiteStore::containsDomain(const WebCore::RegistrableDomain& domain) const
{
    return m_state->containsDomain(domain.string()) || isHighValueFraudTargetDomain(domain);
}

void IsolatedSiteStore::allDomains(CompletionHandler<void(Vector<WebCore::RegistrableDomain>&&)>&& completionHandler)
{
    m_state->allDomains(RegistrableDomainVectorHandlerBox::create(keepingAlive(WTF::move(completionHandler))).ptr());
}

void IsolatedSiteStore::removeAllSites(CompletionHandler<void()>&& completionHandler)
{
    // The import is skipped for good: a fetch not yet started never starts, and the state records the import as done.
    m_userInteractionDomainFetcher = nullptr;
    m_state->removeAllSites(VoidHandlerBox::create(WTF::move(completionHandler)).ptr(), holdUntilRun(Ref { *this }).ptr());
}

void IsolatedSiteStore::removeSitesUpdatedSince(WallTime modifiedSince, CompletionHandler<void()>&& completionHandler)
{
    m_state->removeSitesUpdatedSince(modifiedSince.secondsSinceEpoch().value(), VoidHandlerBox::create(WTF::move(completionHandler)).ptr(), holdUntilRun(Ref { *this }).ptr());
}

void IsolatedSiteStore::removeSites(Vector<WebCore::RegistrableDomain>&& domains, CompletionHandler<void()>&& completionHandler)
{
    m_state->removeSites(WTF::move(domains), VoidHandlerBox::create(WTF::move(completionHandler)).ptr(), holdUntilRun(Ref { *this }).ptr());
}

bool IsolatedSiteStore::isReady() const
{
    return m_state->isReady();
}

void IsolatedSiteStore::whenReady(CompletionHandler<void()>&& completionHandler)
{
    m_state->whenReady(VoidHandlerBox::create(WTF::move(completionHandler)).ptr());
}

void IsolatedSiteStore::setMaximumSiteCountForTesting(uint32_t maximumSiteCount)
{
    m_state->setMaximumSiteCountForTesting(maximumSiteCount);
}

bool IsolatedSiteStore::isHighValueFraudTargetDomain([[maybe_unused]] const WebCore::RegistrableDomain& domain) const
{
    if (!m_highValueFraudTargetDomainsEnabled)
        return false;

#if ENABLE(ADVANCED_PRIVACY_PROTECTIONS)
    return HighValueFraudTargetDomainsController::singleton().contains(domain);
#else
    return false;
#endif
}

void IsolatedSiteStore::setHighValueFraudTargetDomainsEnabled(bool enabled)
{
    ASSERT(isMainRunLoop());

    m_highValueFraudTargetDomainsEnabled = enabled;
}

} // namespace WebKit
