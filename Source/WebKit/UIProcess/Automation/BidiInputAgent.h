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

#pragma once

#if ENABLE(WEBDRIVER_BIDI)

#if ENABLE(WEBDRIVER_ACTIONS_API)
#include "SimulatedInputDispatcher.h"
#endif
#include "WebDriverBidiBackendDispatchers.h"
#include <memory>
#include <wtf/CompletionHandler.h>
#include <wtf/HashMap.h>
#include <wtf/JSONValues.h>
#include <wtf/Noncopyable.h>
#include <wtf/Ref.h>
#include <wtf/SwiftBridging.h>
#include <wtf/TZoneMalloc.h>
#include <wtf/Vector.h>
#include <wtf/WeakPtr.h>
#include <wtf/text/WTFString.h>

namespace WebKit {

class BidiInputAgentSwiftState;
class WebAutomationSession;

namespace BidiInputAgentSupport {

using StringVector = Vector<String>;
using WeakSessionPtr = WeakPtr<WebAutomationSession>;

#if ENABLE(WEBDRIVER_ACTIONS_API)
using InputSourceRefPtr = RefPtr<SimulatedInputSource>;

struct SwiftKeyFrameEntry {
    RefPtr<SimulatedInputSource> inputSource;
    SwiftSimulatedInputSourceState state;
};

struct SwiftKeyFrame {
    Vector<SwiftKeyFrameEntry> entries;
    bool isResetKeyFrame { false };
};

struct SwiftSourceEntry {
    String id;
    RefPtr<SimulatedInputSource> inputSource;
};

using SwiftKeyFrameVector = Vector<SwiftKeyFrame>;
using SwiftSourceEntryVector = Vector<SwiftSourceEntry>;
#endif

WeakSessionPtr makeWeakSession(WebAutomationSession&);
bool extractBrowsingContextHandles(WebAutomationSession&, const String& context, String& pageHandle, String& frameHandle, String& errorProtocolString);
bool nodeHandleForSharedReference(WebAutomationSession&, JSON::Object& element, String& nodeHandle, String& errorProtocolString);
void setFilesForBidi(WebAutomationSession&, const String& pageHandle, const String& frameHandle, const String& nodeHandle, const StringVector& paths, AutomationCompletionHandler&&);
unsigned numGraphemeClusters(const String&);
void completeCallbackForSession(WebAutomationSession&, uint64_t callbackID, const String& errorProtocolString);
#if ENABLE(WEBDRIVER_ACTIONS_API)
RefPtr<SimulatedInputSource> createSimulatedInputSource(SimulatedInputSourceType);
bool isPageOpen(WebAutomationSession&, const String& pageHandle);
std::optional<MouseButton> activePressedMouseButton(const SimulatedInputSource&);
void runBidiInteractionSequence(WebAutomationSession&, const String& pageHandle, const String& frameHandle, const SwiftKeyFrameVector&, const SwiftSourceEntryVector&, AutomationCompletionHandler&&);
#endif

} // namespace BidiInputAgentSupport

class BidiInputAgent final : public Inspector::BidiInputBackendDispatcherHandler {
    WTF_MAKE_TZONE_ALLOCATED(BidiInputAgent);
    WTF_MAKE_NONCOPYABLE(BidiInputAgent);
public:
    SWIFT_UNSAFE BidiInputAgent(WebAutomationSession&, Inspector::BackendDispatcher&);
    ~BidiInputAgent() override;

    void performActions(const String& context, Ref<JSON::Array>&& actions, Inspector::CommandCallback<void>&&) override;
    void releaseActions(const String& context, Inspector::CommandCallback<void>&&) override;
    void setFiles(const String& context, Ref<JSON::Object>&& element, Ref<JSON::Array>&& files, Inspector::CommandCallback<void>&&) override;

    void willClosePage(const String& pageHandle);
    void completeCallback(uint64_t callbackID, const String& errorProtocolString);

private:
    uint64_t storeCallback(Inspector::CommandCallback<void>&&);

    WeakPtr<WebAutomationSession> m_session;
    const Ref<Inspector::BidiInputBackendDispatcher> m_inputDomainDispatcher;
    const std::unique_ptr<BidiInputAgentSwiftState> m_swiftState;
    HashMap<uint64_t, Inspector::CommandCallback<void>> m_pendingCallbacks;
    uint64_t m_nextCallbackID { 1 };
};

static_assert(!std::is_trivially_destructible_v<BidiInputAgent>);

} // namespace WebKit

#endif // ENABLE(WEBDRIVER_BIDI)
