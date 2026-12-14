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
 * THIS SOFTWARE IS PROVIDED BY APPLE INC. ``AS IS'' AND ANY
 * EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE INC. OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
 * PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
 * OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "config.h"
#include "PageInspectorTargetProxy.h"

#include "InspectorTargetProxy.h"
#include "MessageSenderInlines.h"
#include "ProvisionalPageProxy.h"
#include "WebKit-Swift.h"
#include "WebPageMessages.h"
#include "WebPageProxy.h"
#include "WebProcessProxy.h"
#include <JavaScriptCore/InspectorTarget.h>
#include <memory>
#include <wtf/TZoneMallocInlines.h>

namespace WebKit {

namespace PageInspectorTargetProxySupport {

// FIXME: Move to Swift when ProvisionalPageProxy::process() returns a Swift-importable pointer.
WebProcessProxy* provisionalPageProcess(ProvisionalPageProxy& provisionalPage)
{
    return &provisionalPage.process();
}

// FIXME: Move to Swift when WebPage.messages.in generates Swift senders.
void sendConnectInspector(WebProcessProxy& process, WebCore::PageIdentifier pageID, Inspector::FrontendChannel::ConnectionType connectionType)
{
    protect(process)->send(Messages::WebPage::ConnectInspector(connectionType), pageID);
}

void sendDisconnectInspector(WebProcessProxy& process, WebCore::PageIdentifier pageID)
{
    protect(process)->send(Messages::WebPage::DisconnectInspector(), pageID);
}

void sendMessageToTargetBackend(WebProcessProxy& process, WebCore::PageIdentifier pageID, const String& message)
{
    protect(process)->send(Messages::WebPage::SendMessageToTargetBackend(message), pageID);
}

} // namespace PageInspectorTargetProxySupport

WTF_MAKE_TZONE_ALLOCATED_IMPL(PageInspectorTargetProxy);

std::unique_ptr<PageInspectorTargetProxy> PageInspectorTargetProxy::create(WebPageProxy& page, const String& targetId, Inspector::InspectorTargetType type)
{
    return makeUnique<PageInspectorTargetProxy>(page, targetId, type);
}

std::unique_ptr<PageInspectorTargetProxy> PageInspectorTargetProxy::create(ProvisionalPageProxy& provisionalPage, const String& targetId, Inspector::InspectorTargetType type)
{
    RefPtr page = provisionalPage.page();
    if (!page)
        return nullptr;

    std::unique_ptr target = PageInspectorTargetProxy::create(*page, targetId, type);
    target->m_provisionalPage = provisionalPage;
    return target;
}

PageInspectorTargetProxy::PageInspectorTargetProxy(WebPageProxy& page, const String& targetId, Inspector::InspectorTargetType type)
    : InspectorTargetProxy(targetId, type)
    , m_page(page)
{
}

PageInspectorTargetProxy::~PageInspectorTargetProxy() = default;

// FIXME: Move PageInspectorTargetProxy overrides to Swift when Swift can implement C++ virtual overrides.
void PageInspectorTargetProxy::connect(Inspector::FrontendChannel::ConnectionType connectionType)
{
    WebKit::pageInspectorTargetConnect(Ref { m_page }.ptr(), RefPtr { m_provisionalPage }.get(), connectionType);
}

void PageInspectorTargetProxy::disconnect()
{
    if (isPaused())
        resume();
    WebKit::pageInspectorTargetDisconnect(Ref { m_page }.ptr(), RefPtr { m_provisionalPage }.get());
}

void PageInspectorTargetProxy::sendMessageToTargetBackend(const String& message)
{
    WebKit::pageInspectorTargetSendMessage(Ref { m_page }.ptr(), RefPtr { m_provisionalPage }.get(), message);
}

void PageInspectorTargetProxy::didCommitProvisionalTarget()
{
    m_provisionalPage = nullptr;
}

bool PageInspectorTargetProxy::isProvisional() const
{
    return WebKit::pageInspectorTargetIsProvisional(RefPtr { m_provisionalPage }.get());
}

String PageInspectorTargetProxy::processIdentifier() const
{
    return WebKit::pageInspectorTargetProcessIdentifier(Ref { m_page }.ptr(), RefPtr { m_provisionalPage }.get());
}

} // namespace WebKit
