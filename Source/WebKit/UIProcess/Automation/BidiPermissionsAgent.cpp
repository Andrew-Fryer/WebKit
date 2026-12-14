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
#include "BidiPermissionsAgent.h"

#if ENABLE(WEBDRIVER_BIDI)

#include "AutomationProtocolObjects.h"
#include "PageLoadState.h"
#include "WebAutomationSession.h"
#include "WebAutomationSessionMacros.h"
#include "WebDriverBidiProtocolObjects.h"
#include "WebKit-Swift.h"
#include "WebPageProxy.h"
#include <WebCore/RegistrableDomain.h>
#include <wtf/CallbackAggregator.h>

namespace WebKit {

using namespace Inspector;
using namespace WebCore;

WTF_MAKE_TZONE_ALLOCATED_IMPL(BidiPermissionsAgent);

BidiPermissionsAgent::BidiPermissionsAgent(WebAutomationSession& session, BackendDispatcher& backendDispatcher)
    : m_session(session)
{
}

BidiPermissionsAgent::~BidiPermissionsAgent() = default;

namespace BidiPermissionsAgentSupport {

String registrableDomainForURLString(const String& urlString)
{
    return RegistrableDomain { URL { urlString } }.string();
}

String registrableDomainForPage(WebPageProxy& page)
{
    return RegistrableDomain { page.pageLoadState().origin() }.string();
}

} // namespace BidiPermissionsAgentSupport

void BidiPermissionsAgent::setPermission(Ref<JSON::Object>&& descriptor, const String& origin, Inspector::Protocol::BidiPermissions::PermissionState state, const String& optionalUserContext, CommandCallback<void>&& callback)
{
    RefPtr session = m_session.get();
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!session, InternalError);

    auto plan = bidiPermissionsPlanStorageAccess(descriptor.ptr(), origin, state, session.get());
    if (auto error = plan.error(); !error.isEmpty()) {
        callback(makeUnexpected(WTF::move(error)));
        return;
    }

    Ref callbackAggregator = CallbackAggregator::create([callback = WTF::move(callback)] {
        callback({ });
    });

    bool granted = plan.granted();
    auto topFrameDomain = plan.topFrameDomain();
    auto embeddedDomain = plan.embeddedDomain();
    for (RefPtr page : plan.matchingPages()) {
        Ref store = page->websiteDataStore();
        if (!granted)
            store->clearResourceLoadStatisticsInWebProcesses([callbackAggregator] { });
        store->setStorageAccessPermissionForTesting(granted, page->identifier(), topFrameDomain, embeddedDomain, [callbackAggregator] { });
    }
}

} // namespace WebKit

#endif // ENABLE(WEBDRIVER_BIDI)
