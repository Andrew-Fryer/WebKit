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
#include "FrameInspectorTargetProxy.h"

#include "InspectorTargetProxy.h"
#include "MessageSenderInlines.h"
#include "WebFrameMessages.h"
#include "WebKit-Swift.h"
#include "WebProcessProxy.h"
#include <JavaScriptCore/InspectorTarget.h>
#include <memory>
#include <wtf/TZoneMallocInlines.h>

namespace WebKit {

namespace FrameInspectorTargetProxySupport {

// FIXME: Move to Swift when WebFrame.messages.in generates Swift senders.
void sendConnectInspector(WebProcessProxy& process, WebCore::FrameIdentifier frameID, Inspector::FrontendChannel::ConnectionType connectionType)
{
    protect(process)->send(Messages::WebFrame::ConnectInspector(connectionType), frameID);
}

void sendDisconnectInspector(WebProcessProxy& process, WebCore::FrameIdentifier frameID)
{
    protect(process)->send(Messages::WebFrame::DisconnectInspector(), frameID);
}

void sendMessageToInspectorTarget(WebProcessProxy& process, WebCore::FrameIdentifier frameID, const String& message)
{
    protect(process)->send(Messages::WebFrame::SendMessageToInspectorTarget(message), frameID);
}

} // namespace FrameInspectorTargetProxySupport

WTF_MAKE_TZONE_ALLOCATED_IMPL(FrameInspectorTargetProxy);

FrameInspectorTargetProxy::FrameInspectorTargetProxy(WebCore::FrameIdentifier frameID, WebProcessProxy& process, bool isProvisional)
    : InspectorTargetProxy(WebKit::frameInspectorTargetID(frameID, &process), Inspector::InspectorTargetType::Frame)
    , m_targetProcess(process)
    , m_frameID(frameID)
    , m_processID(process.coreProcessIdentifier())
    , m_isProvisional(isProvisional)
{
}

FrameInspectorTargetProxy::~FrameInspectorTargetProxy() = default;

// FIXME: Move FrameInspectorTargetProxy overrides to Swift when Swift can implement C++ virtual overrides.
void FrameInspectorTargetProxy::connect(Inspector::FrontendChannel::ConnectionType connectionType)
{
    WebKit::frameInspectorTargetConnect(Ref { m_targetProcess }.ptr(), m_frameID, connectionType);
}

void FrameInspectorTargetProxy::disconnect()
{
    if (isPaused())
        resume();
    WebKit::frameInspectorTargetDisconnect(Ref { m_targetProcess }.ptr(), m_frameID);
}

void FrameInspectorTargetProxy::sendMessageToTargetBackend(const String& message)
{
    WebKit::frameInspectorTargetSendMessage(Ref { m_targetProcess }.ptr(), m_frameID, message);
}

void FrameInspectorTargetProxy::didCommitProvisionalTarget()
{
    m_isProvisional = WebKit::frameInspectorTargetProvisionalAfterCommit();
}

bool FrameInspectorTargetProxy::isProvisional() const
{
    return m_isProvisional;
}

String FrameInspectorTargetProxy::processIdentifier() const
{
    return WebKit::frameInspectorTargetProcessIdentifier(m_processID);
}

} // namespace WebKit
