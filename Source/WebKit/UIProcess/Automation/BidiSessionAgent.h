/*
 * Copyright (C) 2025 Igalia S.L. All rights reserved.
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

#include "AutomationProtocolObjects.h"
#include "WebDriverBidiBackendDispatchers.h"
#include <JavaScriptCore/InspectorBackendDispatcher.h>
#include <memory>
#include <wtf/Forward.h>
#include <wtf/HashSet.h>
#include <wtf/Noncopyable.h>
#include <wtf/SwiftBridging.h>
#include <wtf/TZoneMalloc.h>
#include <wtf/Vector.h>
#include <wtf/WeakPtr.h>

namespace WebKit {

class BidiSessionAgentSwiftState;
class WebAutomationSession;

namespace BidiSessionAgentSupport {

using StringVector = Vector<String>;

bool extractPageHandle(WebAutomationSession&, const String& browsingContext, String& pageHandle, String& errorProtocolString);
void emitEventsForActiveRealms(WebAutomationSession&, const StringVector& browsingContextIDs);

} // namespace BidiSessionAgentSupport

class BidiSessionAgent final : public Inspector::BidiSessionBackendDispatcherHandler {
    WTF_MAKE_TZONE_ALLOCATED(BidiSessionAgent);
    WTF_MAKE_NONCOPYABLE(BidiSessionAgent);
public:
    SWIFT_UNSAFE BidiSessionAgent(WebAutomationSession&, Inspector::BackendDispatcher&);
    ~BidiSessionAgent() override;

    void subscribe(Ref<JSON::Array>&& events, RefPtr<JSON::Array>&& contexts, RefPtr<JSON::Array>&& userContexts, Inspector::CommandCallback<Inspector::Protocol::BidiSession::SubscriptionID>&&) override;
    void unsubscribe(RefPtr<JSON::Array>&& subscriptions, RefPtr<JSON::Array>&& events, Inspector::CommandCallback<void>&&) override;

    bool eventIsEnabled(const String& eventName, const HashSet<String>& browsingContexts);

private:
    WeakPtr<WebAutomationSession> m_session;
    const Ref<Inspector::BidiSessionBackendDispatcher> m_sessionDomainDispatcher;
    const std::unique_ptr<BidiSessionAgentSwiftState> m_swiftState;
};

static_assert(!std::is_trivially_destructible_v<BidiSessionAgent>);

} // namespace WebKit

#endif // ENABLE(WEBDRIVER_BIDI)
