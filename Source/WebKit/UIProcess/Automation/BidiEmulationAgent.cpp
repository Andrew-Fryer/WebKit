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
#include "BidiEmulationAgent.h"

#if ENABLE(WEBDRIVER_BIDI)

#include "BidiBrowserAgent.h"
#include "WebAutomationSession.h"
#include "WebDriverBidiProcessor.h"
#include "WebKit-Swift.h"
#include "WebPageProxy.h"
#include <wtf/TZoneMallocInlines.h>

namespace WebKit {

using namespace Inspector;
using namespace WebCore;

WTF_MAKE_TZONE_ALLOCATED_IMPL(BidiEmulationAgent);

BidiEmulationAgent::BidiEmulationAgent(WebAutomationSession& session, BackendDispatcher& backendDispatcher)
    : m_session(session)
    , m_emulationDomainDispatcher(BidiEmulationBackendDispatcher::create(backendDispatcher, this))
    , m_swiftState(makeUniqueWithoutFastMallocCheck<BidiEmulationAgentSwiftState>(BidiEmulationAgentSwiftState::init()))
{
}

BidiEmulationAgent::~BidiEmulationAgent() = default;

namespace BidiEmulationAgentSupport {

String userContextForPage(WebAutomationSession& session, WebPageProxy& page)
{
    return session.bidiProcessor().browserAgent().userContextForPage(page);
}

void applyScrollbarStyleOverride(WebPageProxy& page, bool hasOverride, ScrollbarStyle style)
{
    page.setScrollbarStyleOverride(hasOverride ? std::optional<ScrollbarStyle>(style) : std::nullopt);
}

} // namespace BidiEmulationAgentSupport

void BidiEmulationAgent::didCreatePage(WebPageProxy& page)
{
    RefPtr session = m_session;
    m_swiftState->didCreatePage(&page, session.get());
}

CommandResult<void> BidiEmulationAgent::setScrollbarTypeOverride(Ref<JSON::Value>&& scrollbarTypeValue, RefPtr<JSON::Array>&& optionalContexts, RefPtr<JSON::Array>&& optionalUserContexts)
{
    RefPtr session = m_session;
    auto error = m_swiftState->setScrollbarTypeOverride(scrollbarTypeValue.ptr(), optionalContexts.get(), optionalUserContexts.get(), session.get());
    if (!error.isEmpty())
        return makeUnexpected(WTF::move(error));
    return { };
}

} // namespace WebKit

#endif // ENABLE(WEBDRIVER_BIDI)
