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
#include "BidiInputAgent.h"

#if ENABLE(WEBDRIVER_BIDI)

#include "WebAutomationSession.h"
#include "WebAutomationSessionMacros.h"
#include "WebDriverBidiProcessor.h"
#include "WebKit-Swift.h"
#include "WebPageProxy.h"
#include <wtf/TZoneMallocInlines.h>
#include <wtf/text/TextBreakIterator.h>

namespace WebKit {

using namespace Inspector;

WTF_MAKE_TZONE_ALLOCATED_IMPL(BidiInputAgent);

BidiInputAgent::BidiInputAgent(WebAutomationSession& session, BackendDispatcher& backendDispatcher)
    : m_session(session)
    , m_inputDomainDispatcher(BidiInputBackendDispatcher::create(backendDispatcher, this))
    , m_swiftState(makeUniqueWithoutFastMallocCheck<BidiInputAgentSwiftState>(BidiInputAgentSwiftState::init()))
{
}

BidiInputAgent::~BidiInputAgent() = default;

uint64_t BidiInputAgent::storeCallback(CommandCallback<void>&& callback)
{
    uint64_t callbackID = m_nextCallbackID++;
    m_pendingCallbacks.set(callbackID, WTF::move(callback));
    return callbackID;
}

void BidiInputAgent::completeCallback(uint64_t callbackID, const String& errorProtocolString)
{
    auto callback = m_pendingCallbacks.take(callbackID);
    if (!callback)
        return;

    if (!errorProtocolString.isEmpty())
        callback(makeUnexpected(errorProtocolString));
    else
        callback({ });
}

namespace BidiInputAgentSupport {

WeakSessionPtr makeWeakSession(WebAutomationSession& session)
{
    return session;
}

bool extractBrowsingContextHandles(WebAutomationSession& session, const String& context, String& pageHandle, String& frameHandle, String& errorProtocolString)
{
    auto handles = session.extractBrowsingContextHandles(context);
    if (!handles) {
        errorProtocolString = handles.error().toProtocolString();
        return false;
    }
    pageHandle = handles->first;
    frameHandle = handles->second;
    return true;
}

bool nodeHandleForSharedReference(WebAutomationSession& session, JSON::Object& element, String& nodeHandle, String& errorProtocolString)
{
    auto result = session.nodeHandleForSharedReference(element);
    if (!result) {
        errorProtocolString = result.error().toProtocolString();
        return false;
    }
    nodeHandle = WTF::move(*result);
    return true;
}

void setFilesForBidi(WebAutomationSession& session, const String& pageHandle, const String& frameHandle, const String& nodeHandle, const StringVector& paths, AutomationCompletionHandler&& completionHandler)
{
    Vector<String> copiedPaths = paths;
    session.setFilesForBidi(pageHandle, frameHandle, nodeHandle, WTF::move(copiedPaths), WTF::move(completionHandler));
}

unsigned numGraphemeClusters(const String& string)
{
    return WTF::numGraphemeClusters(string);
}

void completeCallbackForSession(WebAutomationSession& session, uint64_t callbackID, const String& errorProtocolString)
{
    session.bidiProcessor().inputAgent().completeCallback(callbackID, errorProtocolString);
}

#if ENABLE(WEBDRIVER_ACTIONS_API)
RefPtr<SimulatedInputSource> createSimulatedInputSource(SimulatedInputSourceType type)
{
    Ref simulatedSource = SimulatedInputSource::create(type);
    if (type == SimulatedInputSourceType::Mouse || type == SimulatedInputSourceType::Pen || type == SimulatedInputSourceType::Touch)
        simulatedSource->state.location = std::nullopt;
    return simulatedSource;
}

bool isPageOpen(WebAutomationSession& session, const String& pageHandle)
{
    RefPtr page = session.webPageProxyForHandle(pageHandle);
    return page && !page->isClosed();
}

std::optional<MouseButton> activePressedMouseButton(const SimulatedInputSource& source)
{
    const auto& state = source.state;
    return (state.pressedMouseButton && state.mouseInteraction != MouseInteraction::Up) ? state.pressedMouseButton : std::nullopt;
}

void runBidiInteractionSequence(WebAutomationSession& session, const String& pageHandle, const String& frameHandle, const SwiftKeyFrameVector& swiftKeyFrames, const SwiftSourceEntryVector& swiftSources, AutomationCompletionHandler&& completionHandler)
{
    RefPtr page = session.webPageProxyForHandle(pageHandle);
    bool frameNotFound = false;
    auto frameID = (page && !page->isClosed()) ? session.webFrameIDForHandle(frameHandle, frameNotFound) : std::nullopt;
    if (!page || page->isClosed() || frameNotFound) {
        completionHandler(AUTOMATION_COMMAND_ERROR_WITH_NAME(FrameNotFound));
        return;
    }

    Vector<SimulatedInputKeyFrame> keyFrames;
    keyFrames.reserveInitialCapacity(swiftKeyFrames.size());
    for (const auto& swiftKeyFrame : swiftKeyFrames) {
        Vector<SimulatedInputKeyFrame::StateEntry> entries;
        entries.reserveInitialCapacity(swiftKeyFrame.entries.size());
        for (const auto& entry : swiftKeyFrame.entries) {
            if (!entry.inputSource)
                continue;
            const auto& s = entry.state;
            SimulatedInputSourceState state { { }, { }, s.pressedMouseButton, s.mouseInteraction, s.origin, s.nodeHandle, s.location, s.scrollDelta, s.duration };
            for (const auto& charKey : s.pressedCharKeys)
                state.pressedCharKeys.add(charKey);
            for (const auto& vk : s.pressedVirtualKeys)
                state.pressedVirtualKeys.add(vk.normalizedKey, vk.rawKey);
            entries.append({ *entry.inputSource, WTF::move(state) });
        }
        keyFrames.append(SimulatedInputKeyFrame { WTF::move(entries), swiftKeyFrame.isResetKeyFrame ? SimulatedInputKeyFrame::IsResetKeyFrame::Yes : SimulatedInputKeyFrame::IsResetKeyFrame::No });
    }

    HashMap<String, Ref<SimulatedInputSource>> inputSources;
    for (const auto& entry : swiftSources) {
        if (entry.inputSource)
            inputSources.set(entry.id, Ref { *entry.inputSource });
    }

    session.runBidiInteractionSequence(*page, frameID, WTF::move(keyFrames), inputSources, WTF::move(completionHandler));
}
#endif

} // namespace BidiInputAgentSupport

// FIXME: Move BidiInputAgent virtual overrides to Swift when Swift can implement C++ virtual methods.
void BidiInputAgent::willClosePage(const String& pageHandle)
{
    RefPtr session = m_session;
    m_swiftState->willClosePage(session.get(), pageHandle);
}

void BidiInputAgent::performActions(const String& context, Ref<JSON::Array>&& actions, CommandCallback<void>&& callback)
{
    RefPtr session = m_session;
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!session, InternalError);

    uint64_t callbackID = storeCallback(WTF::move(callback));
    m_swiftState->performActions(session.get(), context, actions.ptr(), callbackID);
}

void BidiInputAgent::releaseActions(const String& context, CommandCallback<void>&& callback)
{
    RefPtr session = m_session;
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!session, InternalError);

    uint64_t callbackID = storeCallback(WTF::move(callback));
    m_swiftState->releaseActions(session.get(), context, callbackID);
}

void BidiInputAgent::setFiles(const String& context, Ref<JSON::Object>&& element, Ref<JSON::Array>&& files, CommandCallback<void>&& callback)
{
    RefPtr session = m_session;
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!session, InternalError);

    uint64_t callbackID = storeCallback(WTF::move(callback));
    m_swiftState->setFiles(session.get(), context, element.ptr(), files.ptr(), callbackID);
}

} // namespace WebKit

#endif // ENABLE(WEBDRIVER_BIDI)
