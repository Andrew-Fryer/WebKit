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

#include "InspectorBackendSyncState.h"
#include "MessageReceiver.h"
#include "Untrusted.h"
#include "WebPageInspectorAgentBase.h"
#include <JavaScriptCore/InspectorBackendDispatchers.h>
#include <JavaScriptCore/InspectorFrontendDispatchers.h>
#include <WebCore/FrameIdentifier.h>
#include <WebCore/InspectorResourceUtilities.h>
#include <WebCore/PageIdentifier.h>
#include <WebCore/ProcessIdentifier.h>
#include <WebCore/SecurityOriginData.h>
#include <wtf/CheckedPtr.h>
#include <wtf/HashMap.h>
#include <wtf/RefCounted.h>
#include <wtf/SwiftBridging.h>
#include <wtf/TZoneMalloc.h>
#include <wtf/URL.h>
#include <wtf/text/WTFString.h>

namespace WebKit {
class WebFrameProxy;
class WebProcessProxy;
}

namespace Inspector {

class ProxyingPageAgent final : public RefCounted<ProxyingPageAgent>, public WebKit::InspectorAgentBase, public PageBackendDispatcherHandler, public IPC::MessageReceiver, public CanMakeCheckedPtr<ProxyingPageAgent> {
    WTF_MAKE_NONCOPYABLE(ProxyingPageAgent);
    WTF_MAKE_TZONE_ALLOCATED(ProxyingPageAgent);
    WTF_OVERRIDE_DELETE_FOR_CHECKED_PTR(ProxyingPageAgent);
public:
    OVERRIDE_ABSTRACT_CAN_MAKE_CHECKEDPTR(CanMakeCheckedPtr);

    SWIFT_UNSAFE static Ref<ProxyingPageAgent> create(WebKit::WebPageAgentContext& context)
    {
        return adoptRef(*new ProxyingPageAgent(context));
    }
    ~ProxyingPageAgent();

    // RefCounted
    SWIFT_UNSAFE void ref() const final
    {
        RefCounted::ref();
    }
    SWIFT_UNSAFE void deref() const final
    {
        RefCounted::deref();
    }

    // InspectorAgentBase
    void didCreateFrontendAndBackend() override;
    void willDestroyFrontendAndBackend(DisconnectReason) override;

    bool isEnabled() const;
    const Inspector::EmulationOverrides& emulationOverrides() const { return m_syncState.overrides(); }
    // Page-target writers: a page-target Page.setEmulatedMedia, relayed from the main-frame process, which already
    // applied it, so it is sent to every other instrumented process. Web Inspector sets emulated media with this agent's
    // own setEmulatedMedia() once there are frame targets (and replays the Print Styles toggle then), so only other
    // page-target clients use this path.
    void pageTargetEmulatedMediaChanged(const String&, WebCore::ProcessIdentifier relayingProcess);
    void enableInstrumentationForProcess(WebKit::WebProcessProxy&, WebCore::PageIdentifier);
    void disableInstrumentationForProcess(WebKit::WebProcessProxy&, WebCore::PageIdentifier, WebKit::ShouldNotifyWebProcess = WebKit::ShouldNotifyWebProcess::Yes);

    // Authoritative "frame is genuinely gone" signal, reported from the WebFrameProxy destruction
    // path. Unlike the WebContent-process frameDetached IPC (which also fires on a process swap),
    // a WebFrameProxy is destroyed only when the frame is truly removed. See webkit.org/b/308896.
    void frameDestroyed(WebCore::FrameIdentifier);

    // Retires the protocol ID the frame had in the process it left (the hosting process is part of the ID).
    void frameSwappedOutOfProcess(WebCore::FrameIdentifier, WebCore::ProcessIdentifier oldProcessID);

    // The document request of a discarded provisional load may have made the frontend create a frame under the protocol ID
    // the frame has in that process, and nothing will commit under it now. Sent only while the Page agent is enabled, like any Page event.
    void provisionalFrameDiscarded(WebCore::FrameIdentifier, WebCore::ProcessIdentifier);

    struct SwiftProcessPageEntry {
        uint64_t processID { 0 };
        uint64_t pageID { 0 };
    };
    using SwiftProcessPageEntryVector = Vector<SwiftProcessPageEntry>;

    struct SwiftParsedProcessObject {
        bool valid { false };
        uint64_t processID { 0 };
        uint64_t objectID { 0 };
        String errorString;
    };

    struct SwiftResolvedFrameDocumentInfo {
        String url;
        String mimeType;
        String securityOrigin;
        String loaderId;
    };

    // Thin C++ IPC and frontend adapters called by ProxyingPageAgent.swift.
    uint64_t swiftStateID() const
    {
        return m_swiftStateID;
    }
    bool isSiteIsolationEnabled() const;
    bool hasConnectedFrontends() const;
    uint64_t currentMainFrameProcessID() const;
    uint64_t hostingProcessIDForFrame(WebCore::FrameIdentifier) const;
    String frameNameForFrame(WebCore::FrameIdentifier) const;
    WebKit::WebProcessProxy* pinnedProcess(uint64_t processID) const;
    void clearPinnedProcesses();
    void registerProcessAndEnableInstrumentation(WebKit::WebProcessProxy&, uint64_t pageID);
    void sendShowPaintRectsToProcess(WebKit::WebProcessProxy&, uint64_t pageID, bool);
    void sendSettingOverrideToProcess(WebKit::WebProcessProxy&, uint64_t pageID, const String&, bool hasValue, bool value);
    void sendBootstrapScriptToProcess(WebKit::WebProcessProxy&, uint64_t pageID, const String&);
    void sendSyncStateToProcess(WebKit::WebProcessProxy&, uint64_t pageID);
    void unregisterProcessAndDisableInstrumentation(WebKit::WebProcessProxy&, uint64_t pageID, WebKit::ShouldNotifyWebProcess, bool shouldUnpinProcess);
    void enableInstrumentationForAllFramesAndProcesses();
    void sendEmulationOverridesToMainFrameProcess();
    void clearSyncState();
    bool currentEmulatedMediaMatches(const String&) const;
    void setSyncStateEmulatedMedia(const String&);
    void sendFrameNavigatedToFrontend(const String& id, const String& loaderId, const String& url, const String& mimeType, const String& securityOrigin, const String& parentId, const String& name);
    void sendFrameDetachedToFrontend(const String& frameId);

    // Non-virtual methods implemented via @cxx @implementation in ProxyingPageAgent.swift.
    void enableImpl();
    void disableImpl();
    void domContentEventFired(double timestamp);
    void loadEventFired(double timestamp);
    void frameDetached(WebCore::FrameIdentifier);
    void overrideSettingImpl(String settingName, bool hasValue, bool value);
    void setBootstrapScriptImpl(String source);
    void setShowPaintRectsImpl(bool);
    String setEmulatedMediaImpl(String);
    void pageTargetEmulatedMediaChangedImpl(String media, WebCore::ProcessIdentifier relayingProcess);
    void handleFrameNavigated(WebCore::FrameIdentifier, String url, String mimeType, String securityOrigin, bool hasParentFrameID, WebCore::FrameIdentifier parentFrameID, String name, String loaderId);

    // PageBackendDispatcherHandler
    CommandResult<void> enable() final;
    CommandResult<void> disable() final;
    CommandResult<void> reload(std::optional<bool>&& ignoreCache, std::optional<bool>&& revalidateAllResources) final;
    CommandResult<void> overrideUserAgent(const String&) final;
    CommandResult<void> overrideSetting(Protocol::Page::Setting, std::optional<bool>&& value) final;
    CommandResult<void> overrideUserPreference(Protocol::Page::UserPreferenceName, std::optional<Protocol::Page::UserPreferenceValue>&&) final;
    CommandResult<Ref<JSON::ArrayOf<Protocol::Page::Cookie>>> getCookies() final;
    CommandResult<void> setCookie(Ref<JSON::Object>&&, std::optional<bool>&& shouldPartition) final;
    CommandResult<void> deleteCookie(const String& cookieName, const String& url) final;
    void getResourceTree(Ref<GetResourceTreeCallback>&&) final;
    void getResourceContent(const Protocol::Network::FrameId&, const String& url, Ref<GetResourceContentCallback>&&) final;
    CommandResult<void> setBootstrapScript(const String& source) final;
    void searchInResource(const Protocol::Network::FrameId&, const String& url, const String& query, std::optional<bool>&& caseSensitive, std::optional<bool>&& isRegex, const Protocol::Network::RequestId&, Ref<SearchInResourceCallback>&&) final;
    void searchInResources(const String&, std::optional<bool>&& caseSensitive, std::optional<bool>&& isRegex, Ref<SearchInResourcesCallback>&&) final;
#if !PLATFORM(IOS_FAMILY)
    CommandResult<void> setShowRulers(bool) final;
#endif
    CommandResult<void> setShowPaintRects(bool) final;
    CommandResult<void> setEmulatedMedia(const String&) final;
    void snapshotNode(Protocol::DOM::NodeId, const String& targetId, Ref<SnapshotNodeCallback>&&) final;
    void snapshotRect(int x, int y, int width, int height, Protocol::Page::CoordinateSystem, Ref<SnapshotRectCallback>&&) final;
#if ENABLE(WEB_ARCHIVE) && USE(CF)
    void archive(Ref<ArchiveCallback>&&) final;
#endif
#if !PLATFORM(COCOA)
    CommandResult<void> setScreenSizeOverride(std::optional<int>&& width, std::optional<int>&& height) final;
#endif

private:
    explicit ProxyingPageAgent(WebKit::WebPageAgentContext&);

    // IPC::MessageReceiver
    void didReceiveMessage(IPC::Connection&, IPC::Decoder&) override;

    // IPC message handlers from WebProcess PageAgentProxy
    void frameNavigated(IPC::Connection&, WebCore::FrameIdentifier, const URL&, const String& mimeType, IPC::Untrusted<WebCore::SecurityOriginData>&&, std::optional<WebCore::FrameIdentifier> parentFrameID, const String& name, const String& loaderId);

    Ref<Protocol::Page::FrameResourceTree> buildFrameTree(const WebKit::WebFrameProxy&, const String* parentProtocolId, const HashMap<WebCore::FrameIdentifier, FrameResourceData>& resourcesByFrame) const;

    const UniqueRef<PageFrontendDispatcher> m_frontendDispatcher;
    const Ref<PageBackendDispatcher> m_backendDispatcher;
    WeakRef<WebKit::WebPageProxy> m_inspectedPage;
    uint64_t m_swiftStateID { 0 };

    // The page's emulation overrides: sent to every instrumented process, and to each process that registers later.
    InspectorBackendSyncState m_syncState;

    // Pin each instrumented WebProcessProxy alive while we hold an IPC message
    // receiver registration on it. Without this, the process can be destructed
    // before ~ProxyingPageAgent runs, leaving the receiver registered against a
    // map that has already gone away. The receiver's m_messageReceiverMapCount
    // then stays nonzero and ~MessageReceiver fires its debug ASSERT.
    HashMap<WebCore::ProcessIdentifier, Ref<WebKit::WebProcessProxy>> m_pinnedInstrumentedProcesses;
} DERIVED_CLASS_SWIFT_SHARED_REFERENCE(.ref, .deref);

} // namespace Inspector
