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
#include "WebDriverBidiProcessor.h"

#include <wtf/text/TextStream.h>

#if ENABLE(WEBDRIVER_BIDI)

#include "BidiBrowserAgent.h"
#include "BidiBrowsingContextAgent.h"
#include "BidiDigitalCredentialsAgent.h"
#include "BidiEmulationAgent.h"
#include "BidiInputAgent.h"
#include "BidiPermissionsAgent.h"
#include "BidiScriptAgent.h"
#include "BidiSessionAgent.h"
#include "BidiStorageAgent.h"
#include "Logging.h"
#include "WebAutomationSession.h"
#include "WebKit-Swift.h"
#include <JavaScriptCore/InspectorBackendDispatcher.h>
#include <JavaScriptCore/InspectorFrontendRouter.h>
#include <wtf/TZoneMallocInlines.h>

namespace WebKit {

using namespace Inspector;

namespace WebDriverBidiStrings {

String protocolString(uint8_t index)
{
    switch (index) {
    case 0:
        return MAKE_STATIC_STRING_IMPL("type");
    case 1:
        return MAKE_STATIC_STRING_IMPL("error");
    case 2:
        return MAKE_STATIC_STRING_IMPL("id");
    case 3:
        return MAKE_STATIC_STRING_IMPL("code");
    case 4:
        return MAKE_STATIC_STRING_IMPL("message");
    case 5:
        return MAKE_STATIC_STRING_IMPL("success");
    case 6:
        return MAKE_STATIC_STRING_IMPL("event");
    default:
        return emptyString();
    }
}

} // namespace WebDriverBidiStrings

WTF_MAKE_TZONE_ALLOCATED_IMPL(WebDriverBidiProcessor);

WebDriverBidiProcessor::WebDriverBidiProcessor(WebAutomationSession& session)
    : m_session(session)
    , m_frontendRouter(FrontendRouter::create())
    , m_backendDispatcher(BackendDispatcher::create(m_frontendRouter.copyRef()))
    , m_browserAgent(makeUniqueRef<BidiBrowserAgent>(session, m_backendDispatcher))
    , m_browsingContextAgent(BidiBrowsingContextAgent::create(session, m_backendDispatcher))
    , m_digitalCredentialsAgent(makeUniqueRef<BidiDigitalCredentialsAgent>(session, m_backendDispatcher))
    , m_emulationAgent(makeUniqueRef<BidiEmulationAgent>(session, m_backendDispatcher))
    , m_inputAgent(makeUniqueRef<BidiInputAgent>(session, m_backendDispatcher))
    , m_permissionsAgent(makeUniqueRef<BidiPermissionsAgent>(session, m_backendDispatcher))
    , m_scriptAgent(makeUniqueRef<BidiScriptAgent>(session, m_backendDispatcher))
    , m_sessionAgent(makeUniqueRef<BidiSessionAgent>(session, m_backendDispatcher))
    , m_storageAgent(makeUniqueRef<BidiStorageAgent>(session, m_backendDispatcher))
    , m_browsingContextDomainNotifier(makeUniqueRef<BidiBrowsingContextFrontendDispatcher>(m_frontendRouter))
    , m_inputDomainNotifier(makeUniqueRef<BidiInputFrontendDispatcher>(m_frontendRouter))
    , m_logDomainNotifier(makeUniqueRef<BidiLogFrontendDispatcher>(m_frontendRouter))
    , m_scriptDomainNotifier(makeUniqueRef<BidiScriptFrontendDispatcher>(m_frontendRouter))
{
    m_frontendRouter->connectFrontend(*this);
}

WebDriverBidiProcessor::~WebDriverBidiProcessor()
{
    m_frontendRouter->disconnectFrontend(*this);
}

void WebDriverBidiProcessor::processBidiMessage(const String& message)
{
    RefPtr session = m_session;
    if (!session) {
        LOG(Automation, "processBidiMessage of length %d not delivered, session is gone!", message.length());
        return;
    }

    LOG_WITH_STREAM(Automation, stream << "[s:"_s << session->sessionIdentifier() << "] processBidiMessage of length "_s << message.length());
    LOG_WITH_STREAM(Automation, stream << message);

    m_backendDispatcher->dispatch(message);
}

std::optional<double> WebDriverBidiProcessor::integerValue(const JSON::Value& value, double minimum, double maximum)
{
    auto number = value.asDouble();
    double result = 0;
    if (!bidiProcessorIntegerValue(value.type(), number.has_value(), number.value_or(0), minimum, maximum, result))
        return std::nullopt;
    return result;
}

std::optional<WebDriverBidiProcessor::RemoteReference> WebDriverBidiProcessor::parseRemoteReference(const JSON::Object& object)
{
    auto remoteReference = bidiProcessorParseRemoteReference(object.getValue("sharedId"_s).get(), object.getValue("handle"_s).get());
    if (remoteReference.sharedId.isNull() && remoteReference.handle.isNull())
        return std::nullopt;
    return remoteReference;
}

Inspector::CommandResult<void> WebDriverBidiProcessor::validateSerializationOptions(const JSON::Object& serializationOptions)
{
    auto errorMessage = bidiProcessorValidateSerializationOptions(
        serializationOptions.getValue("maxDomDepth"_s).get(),
        serializationOptions.getValue("maxObjectDepth"_s).get(),
        serializationOptions.getValue("includeShadowTree"_s).get());
    if (!errorMessage.isEmpty())
        return makeUnexpected(WTF::move(errorMessage));
    return { };
}

void WebDriverBidiProcessor::sendBidiMessage(const String& message)
{
    RefPtr session = m_session;
    if (!session) {
        LOG(Automation, "sendBidiMessage of length %d not delivered, session is gone!", message.length());
        return;
    }

    LOG_WITH_STREAM(Automation, stream << "[s:"_s << session->sessionIdentifier() << "] sendBidiMessage of length "_s << message.length());
    LOG_WITH_STREAM(Automation, stream << message);

    auto rewrittenMessage = bidiProcessorRewriteOutgoingMessage(message);
    if (!rewrittenMessage.isEmpty())
        session->sendBidiMessage(rewrittenMessage);
}

bool WebDriverBidiProcessor::eventIsEnabled(const String& eventName, const HashSet<String>& contexts)
{
    return m_sessionAgent->eventIsEnabled(eventName, contexts);
}

void WebDriverBidiProcessor::emitEventIfEnabled(const String& eventName, const HashSet<String>& browsingContexts, NOESCAPE const Function<void()>& callback)
{
    if (m_sessionAgent->eventIsEnabled(eventName, browsingContexts)) [[unlikely]]
        callback();
}

// MARK: Inspector::FrontendChannel methods.

void WebDriverBidiProcessor::sendMessageToFrontend(const String& message)
{
    sendBidiMessage(message);
}

} // namespace WebKit

#endif // ENABLE(WEBDRIVER_BIDI)
