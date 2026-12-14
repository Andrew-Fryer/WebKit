/*
 * Copyright (C) 2018-2026 Apple Inc. All rights reserved.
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

#pragma once

#include "FrameInspectorTarget.h"
#include "InspectorTargetProxy.h"
#include "PageInspectorTarget.h"
#include "ProvisionalPageProxy.h"
#include "UIProcess/WebFrameProxy.h"
#include "WebProcessProxy.h"
#include <JavaScriptCore/InspectorAgentRegistry.h>
#include <JavaScriptCore/InspectorTargetAgent.h>
#include <WebCore/DebuggerPauseSessionIdentifier.h>
#include <WebCore/EmulationOverrides.h>
#include <WebCore/FrameIdentifier.h>
#include <WebCore/PageIdentifier.h>
#include <WebCore/ProcessIdentifier.h>
#include <memory>
#include <wtf/CheckedRef.h>
#include <wtf/CompletionHandler.h>
#include <wtf/Forward.h>
#include <wtf/JSONValues.h>
#include <wtf/Noncopyable.h>
#include <wtf/SwiftBridging.h>
#include <wtf/TZoneMalloc.h>
#include <wtf/Vector.h>
#include <wtf/text/WTFString.h>

namespace Inspector {
class BackendDispatcher;
class FrontendChannel;
class FrontendRouter;
class ProxyingNetworkAgent;
class ProxyingPageAgent;
}

namespace WebKit {

class BrowsingContextGroup;
class InspectorBrowserAgent;
class ProvisionalPageProxy;
class WebPageInspectorControllerSwiftState;
enum class ProvisionalLoadIsReplaced : bool;
enum class ShouldNotifyWebProcess : bool;
struct WebPageAgentContext;

struct WebPageInspectorControllerSupport {
    using StringVector = Vector<String>;

    // FIXME: Remove when Swift can upcast Ref<JSON::Object> to Ref<JSON::ObjectBase>&&.
    static inline void setJSONObject(JSON::Object& parent, const String& key, JSON::Object& child)
    {
        parent.setObject(key, Ref<JSON::ObjectBase>(child));
    }

    static unsigned query(WebPageProxy&, uint8_t kind);
    static void runAction(WebPageProxy&, uint8_t kind, bool flag);
    static bool targetOp(WebPageProxy&, uint8_t kind, const String& targetID);
    static void notifyTargetAgentDebuggerPauseSessionChanged(WebPageProxy&, const String& sessionID, bool isPaused, const StringVector& stoppingTargetIDs);
    static void sendTargetMessageToFrontend(WebPageProxy&, const String& targetID, const String& message);
    static void addProvisionalPageTarget(WebPageProxy&, ProvisionalPageProxy&, const String& targetID);
    static Ref<WebProcessProxy> frameProcess(WebFrameProxy&);
    static void addFrameTarget(WebPageProxy&, WebCore::FrameIdentifier, WebProcessProxy&, bool isProvisional);
    static bool commitTarget(WebPageProxy&, const String& oldTargetID, const String& newTargetID, bool requireProvisional);
    static StringVector targetIDs(WebPageProxy&, bool filterByProcess, WebCore::ProcessIdentifier);
    static void disconnectAndNotifyTargetDestroyed(WebPageProxy&, const String& targetID, bool hasFrontends, bool isOldPageTarget, WebProcessProxy* oldProcess, WebCore::PageIdentifier oldWebPageID, bool shouldNotifyWebProcess);
    static void setProcessInstrumentation(WebPageProxy&, WebProcessProxy&, WebCore::PageIdentifier, bool enable, bool shouldNotifyWebProcess);
    static void notifyPageAgentFrame(WebPageProxy&, uint8_t kind, WebCore::FrameIdentifier, WebCore::ProcessIdentifier);
};

class WebPageInspectorController {
    WTF_MAKE_TZONE_ALLOCATED(WebPageInspectorController);
    WTF_MAKE_NONCOPYABLE(WebPageInspectorController);
    friend struct WebPageInspectorControllerSupport;
public:
    WebPageInspectorController(WebPageProxy&);
    ~WebPageInspectorController();

    void init();
    void pageClosed();

    bool hasLocalFrontend() const;
    bool hasFrontends() const;

    void frameDidPauseForDebugger(WebProcessProxy&, WebCore::FrameIdentifier);
    void frameDidContinueForDebugger(WebProcessProxy&, WebCore::FrameIdentifier);
    static void pageWasAddedToProcess(BrowsingContextGroup&, WebProcessProxy&, WebCore::PageIdentifier);
    void frameDidChangeProcess(WebCore::FrameIdentifier, WebCore::ProcessIdentifier newProcessID);
    void mainFrameDidStartProvisionalLoad();
    void mainFrameDidCommitLoad();
    void mainFrameProvisionalLoadDidEnd(ProvisionalLoadIsReplaced);
    bool isMainFrameNavigating() const;
    void processDidTerminate(WebProcessProxy&);

    SWIFT_UNSAFE void connectFrontend(Inspector::FrontendChannel&, bool isAutomaticInspection = false, bool immediatelyPause = false);
    SWIFT_UNSAFE void disconnectFrontend(Inspector::FrontendChannel&);
    void disconnectAllFrontends();

    void dispatchMessageFromFrontend(const String& message);

#if ENABLE(REMOTE_INSPECTOR)
    void setIndicating(bool);
#endif

    void sendMessageToInspectorFrontend(const String& targetId, const String& message);

    bool shouldPauseLoadingForPage(const ProvisionalPageProxy&) const;
    void setContinueLoadingCallbackForPage(const ProvisionalPageProxy&, WTF::Function<void()>&&);
    bool shouldPauseLoadingForFrame(const ProvisionalFrameProxy&) const;
    void setContinueLoadingCallbackForFrame(const ProvisionalFrameProxy&, WTF::Function<void()>&&);

    void didCreateProvisionalPage(ProvisionalPageProxy&, WebCore::FrameIdentifier mainFrameID, WebProcessProxy& mainFrameProcess);
    void willDestroyProvisionalPage(const ProvisionalPageProxy&, WebCore::FrameIdentifier mainFrameID, WebCore::ProcessIdentifier mainFrameProcessID);
    void didCommitProvisionalPage(std::optional<WebCore::FrameIdentifier> oldMainFrameID, WebCore::ProcessIdentifier oldProcessID, WebCore::PageIdentifier oldWebPageID, WebCore::PageIdentifier newWebPageID, ShouldNotifyWebProcess);
    void didCreateFrame(WebFrameProxy&);
    void willDestroyFrame(const WebFrameProxy&);
    void didCreateProvisionalFrame(ProvisionalFrameProxy&);
    void willDestroyProvisionalFrame(const ProvisionalFrameProxy&);
    void didCommitProvisionalFrame(WebFrameProxy&, WebCore::ProcessIdentifier oldProcessID, std::optional<WebCore::PageIdentifier> oldPageID, WebCore::ProcessIdentifier newProcessID);

    NODELETE InspectorBrowserAgent* enabledBrowserAgent() const;
    void setEnabledBrowserAgent(InspectorBrowserAgent*);

    void browserExtensionsEnabled(HashMap<String, String>&&);
    void browserExtensionsDisabled(HashSet<String>&&);

    bool isNetworkInstrumentationEnabled() const;
    bool isPageInstrumentationEnabled() const;
    Inspector::EmulationOverrides emulationOverrides() const;

    void setShowPaintRects(bool);
    void pageTargetEmulatedMediaChanged(const String&, WebCore::ProcessIdentifier relayingProcess);

    void timelineRecordingChanged(bool active);
    void takeTimelineScreenshot(const WebCore::IntRect&, double timestamp, CompletionHandler<void()>&&);

    void disconnectFrameTargetForTesting(WebCore::FrameIdentifier);

    void debuggerPauseSessionDidChange(WebCore::DebuggerPauseSessionIdentifier, bool isPaused, const Vector<String>& stoppingTargetIDs);

private:
    void browsingContextGroupPageWasAddedToProcess(WebProcessProxy&, WebCore::PageIdentifier);

    NODELETE WebPageAgentContext webPageAgentContext();

    void addTarget(std::unique_ptr<InspectorTargetProxy>&&);
    void removeTarget(const String& targetId);

    void finishTimelineScreenshot();
    void sendTimelineScreenshotRecord(double timestamp, const String& imageData);

    const Ref<Inspector::FrontendRouter> m_frontendRouter;
    const Ref<Inspector::BackendDispatcher> m_backendDispatcher;
    Inspector::AgentRegistry m_agents;

    WeakRef<WebPageProxy> m_inspectedPage;

    CheckedPtr<Inspector::InspectorTargetAgent> m_targetAgent;
    HashMap<String, std::unique_ptr<InspectorTargetProxy>> m_targets;

    CheckedPtr<InspectorBrowserAgent> m_enabledBrowserAgent;
    const RefPtr<Inspector::ProxyingNetworkAgent> m_networkAgent;
    const RefPtr<Inspector::ProxyingPageAgent> m_pageAgent;

#if PLATFORM(COCOA)
    uint64_t m_timelineScreenshotID { 0 };
#endif
    CompletionHandler<void()> m_timelineScreenshotCompletionHandler;
    const std::unique_ptr<WebPageInspectorControllerSwiftState> m_swiftState;
};

static_assert(!std::is_trivially_destructible_v<WebPageInspectorController>);

} // namespace WebKit
