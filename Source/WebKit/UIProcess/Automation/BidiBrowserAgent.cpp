/*
 * Copyright (C) 2025 Microsoft Corporation. All rights reserved.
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
#include "BidiBrowserAgent.h"

#if ENABLE(WEBDRIVER_BIDI)

#include "AutomationProtocolObjects.h"
#include "BidiBrowsingContextAgent.h"
#include "BidiUserContext.h"
#include "WebAutomationSession.h"
#include "WebAutomationSessionMacros.h"
#include "WebDriverBidiProtocolObjects.h"
#include "WebKit-Swift.h"
#include "WebPageProxy.h"
#include "WebsiteDataStore.h"
#include <pal/SessionID.h>
#include <wtf/TZoneMallocInlines.h>

namespace WebKit {

using namespace Inspector;
using UserContextInfo = Inspector::Protocol::BidiBrowser::UserContextInfo;

WTF_MAKE_TZONE_ALLOCATED_IMPL(BidiBrowserAgent);

BidiBrowserAgent::BidiBrowserAgent(WebAutomationSession& session, BackendDispatcher& backendDispatcher)
    : m_session(session)
    , m_browserDomainDispatcher(BidiBrowserBackendDispatcher::create(backendDispatcher, this))
    , m_swiftState(makeUniqueWithoutFastMallocCheck<BidiBrowserAgentSwiftState>(BidiBrowserAgentSwiftState::init()))
{
}

BidiBrowserAgent::~BidiBrowserAgent() = default;

void BidiBrowserAgent::didCreatePage(WebPageProxy& page)
{
    auto action = m_swiftState->didCreatePage(page.sessionID().toUInt64(), page.isControlledByAutomation(), static_cast<bool>(m_defaultUserContextDataStore));
    if (action.shouldRememberDefaultDataStore())
        m_defaultUserContextDataStore = &page.websiteDataStore();
    if (action.shouldClosePage())
        page.askClientToClose();
}

void BidiBrowserAgent::willClosePage(const WebPageProxy& page)
{
    auto result = m_swiftState->willClosePage(page.sessionID().toUInt64());
    if (!result.completed())
        return;

    if (auto callback = m_pendingDeletionCallbacks.take(result.callbackID()))
        callback({ });
    m_userContextsPendingDeletion.remove(result.completedUserContextID());
}

bool BidiBrowserAgent::isValidUserContext(const String& userContextID) const
{
    return m_swiftState->isValidUserContext(userContextID);
}

String BidiBrowserAgent::userContextForPage(const WebPageProxy& page) const
{
    return m_swiftState->userContextForSessionID(page.sessionID().toUInt64());
}

RefPtr<WebsiteDataStore> BidiBrowserAgent::dataStoreForUserContext(const String& userContextID)
{
    if (!m_swiftState->isDefaultUserContext(userContextID)) {
        auto it = m_userContexts.find(userContextID);
        return it != m_userContexts.end() ? RefPtr<WebsiteDataStore>(&it->value->dataStore()) : nullptr;
    }

    if (m_defaultUserContextDataStore)
        return m_defaultUserContextDataStore;

    RefPtr session = m_session;
    if (!session)
        return nullptr;

    auto candidatePages = BidiBrowsingContextAgent::automationControlledPages(*session);
    auto pageIndex = m_swiftState->findDefaultDataStorePageIndex(candidatePages);
    if (pageIndex < 0)
        return nullptr;

    m_defaultUserContextDataStore = &candidatePages[pageIndex]->websiteDataStore();
    return m_defaultUserContextDataStore;
}

// MARK: Inspector::BidiBrowserDispatcherHandler methods.

CommandResult<void> BidiBrowserAgent::close()
{
    RefPtr session = m_session.get();
    SYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!session, InternalError);

    session->terminate();
    return { };
}

CommandResult<String> BidiBrowserAgent::createUserContext()
{
    String error;
    auto userContext = platformCreateUserContext(error);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS_IF(!userContext, InternalError, error);

    ASSERT(!userContext->dataStore().isPersistent());

    String userContextID = m_swiftState->registerCreatedUserContext(userContext->dataStore().sessionID().toUInt64());
    m_userContexts.set(userContextID, WTF::move(userContext));
    return userContextID;
}

CommandResult<Ref<JSON::ArrayOf<UserContextInfo>>> BidiBrowserAgent::getUserContexts()
{
    auto userContexts = JSON::ArrayOf<UserContextInfo>::create();
    for (const auto& userContextID : m_swiftState->allUserContextIDs()) {
        userContexts->addItem(UserContextInfo::create()
            .setUserContext(userContextID)
            .release());
    }
    return userContexts;
}

void BidiBrowserAgent::removeUserContext(const String& userContextID, CommandCallback<void>&& callback)
{
    auto it = m_userContexts.find(userContextID);
    uint64_t pageCount = it != m_userContexts.end() ? static_cast<uint64_t>(it->value->allPages().size()) : 0;

    auto plan = m_swiftState->beginRemoveUserContext(userContextID, pageCount);
    if (auto error = plan.error(); !error.isEmpty()) {
        callback(makeUnexpected(WTF::move(error)));
        return;
    }

    auto userContext = m_userContexts.take(it);
    if (plan.completeImmediately()) {
        callback({ });
        return;
    }

    m_userContextsPendingDeletion.set(userContextID, WTF::move(userContext));
    m_pendingDeletionCallbacks.set(plan.callbackID(), WTF::move(callback));
}

#if !USE(GLIB)
std::unique_ptr<BidiUserContext> BidiBrowserAgent::platformCreateUserContext(String& error)
{
    error = "User context creation is not implemented for this platform yet."_s;
    return nullptr;
}
#endif

} // namespace WebKit

#endif // ENABLE(WEBDRIVER_BIDI)
