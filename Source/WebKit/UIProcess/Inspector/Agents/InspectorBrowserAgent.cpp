/*
 * Copyright (C) 2020 Apple Inc. All rights reserved.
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
#include "InspectorBrowserAgent.h"

#include "APIUIClient.h"
#include "WebInspectorUIProxy.h"
#include "WebKit-Swift.h"
#include "WebPageInspectorController.h"
#include "WebPageProxy.h"
#include "WebsiteDataStore.h"
#include <JavaScriptCore/InspectorProtocolObjects.h>
#include <wtf/HashMap.h>
#include <wtf/HashSet.h>
#include <wtf/RefPtr.h>
#include <wtf/TZoneMallocInlines.h>
#include <wtf/text/WTFString.h>

namespace WebKit {

using namespace Inspector;

WTF_MAKE_TZONE_ALLOCATED_IMPL(InspectorBrowserAgent);

InspectorBrowserAgent::InspectorBrowserAgent(WebPageAgentContext& context)
    : InspectorAgentBase("Browser"_s, context)
    , m_frontendDispatcher(makeUniqueRef<Inspector::BrowserFrontendDispatcher>(context.frontendRouter.get()))
    , m_backendDispatcher(Inspector::BrowserBackendDispatcher::create(protect(context.backendDispatcher), this))
    , m_inspectedPage(context.inspectedPage)
{
}

InspectorBrowserAgent::~InspectorBrowserAgent() = default;

bool InspectorBrowserAgent::enabled() const
{
    return m_inspectedPage->inspectorController().enabledBrowserAgent() == this;
}

void InspectorBrowserAgent::didCreateFrontendAndBackend()
{
}

void InspectorBrowserAgent::willDestroyFrontendAndBackend(Inspector::DisconnectReason)
{
    std::ignore = disable();
}

// FIXME: Move InspectorBrowserAgent handlers to Swift when Swift can implement C++ virtual overrides.
Inspector::Protocol::ErrorStringOr<void> InspectorBrowserAgent::enable()
{
    if (auto error = WebKit::inspectorBrowserAgentEnable(enabled()); !error.isEmpty())
        return makeUnexpected(WTF::move(error));

    m_inspectedPage->inspectorController().setEnabledBrowserAgent(this);

    return { };
}

Inspector::Protocol::ErrorStringOr<void> InspectorBrowserAgent::disable()
{
    if (auto error = WebKit::inspectorBrowserAgentDisable(enabled()); !error.isEmpty())
        return makeUnexpected(WTF::move(error));

    m_inspectedPage->inspectorController().setEnabledBrowserAgent(nullptr);

    return { };
}

void InspectorBrowserAgent::extensionsEnabled(HashMap<String, String>&& extensionIDToName)
{
    ASSERT(enabled());

    InspectorBrowserAgentSupport::ExtensionEntries entries;
    entries.reserveInitialCapacity(extensionIDToName.size());
    for (auto& [id, name] : extensionIDToName)
        entries.append({ id, name });

    auto payload = WebKit::inspectorBrowserAgentBuildExtensionsEnabledPayload(WTF::move(entries));
    m_frontendDispatcher->extensionsEnabled(Inspector::Protocol::BindingTraits<JSON::ArrayOf<Inspector::Protocol::Browser::Extension>>::runtimeCast(payload.releaseNonNull()));
}

void InspectorBrowserAgent::extensionsDisabled(HashSet<String>&& extensionIDs)
{
    ASSERT(enabled());

    InspectorBrowserAgentSupport::ExtensionIDs ids;
    ids.reserveInitialCapacity(extensionIDs.size());
    for (auto& extensionID : extensionIDs)
        ids.append(extensionID);

    auto payload = WebKit::inspectorBrowserAgentBuildExtensionsDisabledPayload(WTF::move(ids));
    m_frontendDispatcher->extensionsDisabled(Inspector::Protocol::BindingTraits<JSON::ArrayOf<String>>::runtimeCast(payload.releaseNonNull()));
}

} // namespace WebKit
