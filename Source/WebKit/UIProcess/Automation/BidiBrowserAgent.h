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

#pragma once

#if ENABLE(WEBDRIVER_BIDI)

#include "WebDriverBidiBackendDispatchers.h"
#include "WebPageProxy.h"
#include <JavaScriptCore/InspectorBackendDispatcher.h>
#include <memory>
#include <wtf/Forward.h>
#include <wtf/HashMap.h>
#include <wtf/Noncopyable.h>
#include <wtf/RefPtr.h>
#include <wtf/SwiftBridging.h>
#include <wtf/TZoneMalloc.h>
#include <wtf/Vector.h>
#include <wtf/WeakPtr.h>

#if PLATFORM(GTK)
#include <wtf/glib/GRefPtr.h>
typedef struct _WebKitWebContext WebKitWebContext;
#endif

namespace WebKit {

class BidiBrowserAgentSwiftState;
class BidiUserContext;
class WebAutomationSession;
class WebProcessPool;
class WebsiteDataStore;

namespace BidiBrowserAgentSupport {
using StringVector = Vector<String>;
} // namespace BidiBrowserAgentSupport

class BidiBrowserAgent final : public Inspector::BidiBrowserBackendDispatcherHandler {
    WTF_MAKE_TZONE_ALLOCATED(BidiBrowserAgent);
    WTF_MAKE_NONCOPYABLE(BidiBrowserAgent);
public:
    using StringVector = BidiBrowserAgentSupport::StringVector;

    SWIFT_UNSAFE BidiBrowserAgent(WebAutomationSession&, Inspector::BackendDispatcher&);
    ~BidiBrowserAgent() override;

    void didCreatePage(WebPageProxy&);
    void willClosePage(const WebPageProxy&);

    bool isValidUserContext(const String& userContextID) const;
    String userContextForPage(const WebPageProxy&) const;
    RefPtr<WebsiteDataStore> dataStoreForUserContext(const String& userContextID);

private:
    // Inspector::BidiBrowserBackendDispatcherHandler methods.
    Inspector::CommandResult<void> close() override;
    Inspector::CommandResult<String> createUserContext() override;
    Inspector::CommandResult<Ref<JSON::ArrayOf<Inspector::Protocol::BidiBrowser::UserContextInfo>>> getUserContexts() override;
    void removeUserContext(const String& userContext, Inspector::CommandCallback<void>&&) override;

    std::unique_ptr<BidiUserContext> platformCreateUserContext(String& error);

    WeakPtr<WebAutomationSession> m_session;
    const Ref<Inspector::BidiBrowserBackendDispatcher> m_browserDomainDispatcher;
    const std::unique_ptr<BidiBrowserAgentSwiftState> m_swiftState;
    HashMap<String, std::unique_ptr<BidiUserContext>> m_userContexts;
    HashMap<String, std::unique_ptr<BidiUserContext>> m_userContextsPendingDeletion;
    HashMap<uint64_t, Inspector::CommandCallback<void>> m_pendingDeletionCallbacks;
    RefPtr<WebsiteDataStore> m_defaultUserContextDataStore;
};

static_assert(!std::is_trivially_destructible_v<BidiBrowserAgent>);

} // namespace WebKit

#endif // ENABLE(WEBDRIVER_BIDI)
