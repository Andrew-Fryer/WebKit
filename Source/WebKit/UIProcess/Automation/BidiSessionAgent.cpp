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

#include "config.h"
#include "BidiSessionAgent.h"

#include <wtf/text/TextStream.h>

#if ENABLE(WEBDRIVER_BIDI)

#include "BidiScriptAgent.h"
#include "Logging.h"
#include "WebAutomationSession.h"
#include "WebDriverBidiProcessor.h"
#include "WebKit-Swift.h"
#include <wtf/HashSet.h>
#include <wtf/TZoneMallocInlines.h>

namespace WebKit {

using namespace Inspector;

WTF_MAKE_TZONE_ALLOCATED_IMPL(BidiSessionAgent);

BidiSessionAgent::BidiSessionAgent(WebAutomationSession& session, BackendDispatcher& backendDispatcher)
    : m_session(session)
    , m_sessionDomainDispatcher(BidiSessionBackendDispatcher::create(backendDispatcher, this))
    , m_swiftState(makeUniqueWithoutFastMallocCheck<BidiSessionAgentSwiftState>(BidiSessionAgentSwiftState::init()))
{
}

BidiSessionAgent::~BidiSessionAgent() = default;

namespace BidiSessionAgentSupport {

bool extractPageHandle(WebAutomationSession& session, const String& browsingContext, String& pageHandle, String& errorProtocolString)
{
    auto pageAndFrameHandles = session.extractBrowsingContextHandles(browsingContext);
    if (!pageAndFrameHandles) {
        errorProtocolString = pageAndFrameHandles.error().toProtocolString();
        return false;
    }
    pageHandle = pageAndFrameHandles->first;
    return true;
}

void emitEventsForActiveRealms(WebAutomationSession& session, const StringVector& browsingContextIDs)
{
    HashSet<String> contextSet;
    for (const auto& id : browsingContextIDs)
        contextSet.add(id);
    session.bidiProcessor().scriptAgent().emitEventsForActiveRealms(contextSet);
}

} // namespace BidiSessionAgentSupport

void BidiSessionAgent::subscribe(Ref<JSON::Array>&& events, RefPtr<JSON::Array>&& contexts, RefPtr<JSON::Array>&& userContexts, Inspector::CommandCallback<Inspector::Protocol::BidiSession::SubscriptionID>&& callback)
{
    RefPtr session = m_session;
    String subscriptionID;
    auto error = m_swiftState->subscribe(events.ptr(), contexts.get(), userContexts.get(), session.get(), subscriptionID);
    if (!error.isEmpty()) {
        callback(makeUnexpected(WTF::move(error)));
        return;
    }

    LOG_WITH_STREAM(Automation, stream << "BidiSessionAgent::subscribe: adding subscriptionID="_s << subscriptionID << ", events="_s << events->toJSONString());
    callback({ WTF::move(subscriptionID) });
}

void BidiSessionAgent::unsubscribe(RefPtr<JSON::Array>&& subscriptions, RefPtr<JSON::Array>&& events, Inspector::CommandCallback<void>&& callback)
{
IGNORE_GCC_WARNINGS_BEGIN("format-overflow")
    LOG_WITH_STREAM(Automation, stream << "BidiSessionAgent::unsubscribe: subscriptions="_s << (subscriptions ? subscriptions->toJSONString() : "null"_s) << ", events="_s << (events ? events->toJSONString() : "null"_s));
IGNORE_GCC_WARNINGS_END

    auto error = m_swiftState->unsubscribe(subscriptions.get(), events.get());
    if (!error.isEmpty()) {
        callback(makeUnexpected(WTF::move(error)));
        return;
    }

    callback({ });
}

bool BidiSessionAgent::eventIsEnabled(const String& eventName, const HashSet<String>& browsingContexts)
{
    auto matchKind = m_swiftState->subscriptionMatchKindForEvent(eventName);
    if (matchKind != 2)
        return matchKind == 1;
    return m_swiftState->eventIsEnabled(eventName, copyToVector(browsingContexts));
}

} // namespace WebKit

#endif // ENABLE(WEBDRIVER_BIDI)
