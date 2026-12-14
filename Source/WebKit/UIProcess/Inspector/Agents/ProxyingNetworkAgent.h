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

#include "MessageReceiver.h"
#include "WebPageInspectorAgentBase.h"
#include <JavaScriptCore/InspectorBackendDispatchers.h>
#include <JavaScriptCore/InspectorFrontendDispatchers.h>
#include <WebCore/FrameIdentifier.h>
#include <WebCore/HTTPHeaderMap.h>
#include <WebCore/InspectorResourceType.h>
#include <WebCore/InspectorResourceUtilities.h>
#include <WebCore/NetworkInterception.h>
#include <WebCore/PageIdentifier.h>
#include <WebCore/ProcessIdentifier.h>
#include <WebCore/ResourceLoaderIdentifier.h>
#include <WebCore/ResourceRequest.h>
#include <WebCore/ResourceResponse.h>
#include <optional>
#include <wtf/CheckedPtr.h>
#include <wtf/CompletionHandler.h>
#include <wtf/Forward.h>
#include <wtf/HashMap.h>
#include <wtf/JSONValues.h>
#include <wtf/MonotonicTime.h>
#include <wtf/RefCounted.h>
#include <wtf/SwiftBridging.h>
#include <wtf/TZoneMalloc.h>
#include <wtf/text/StringHash.h>

namespace WebCore {
class NetworkLoadMetrics;
}

namespace WebKit {
class WebProcessProxy;
}

namespace Inspector {

using ResourceID = WebCore::ScopedResourceLoaderIdentifier;
using FrameID = WebCore::FrameIdentifier;

class ProxyingNetworkAgent final : public RefCounted<ProxyingNetworkAgent>, public WebKit::InspectorAgentBase, public NetworkBackendDispatcherHandler, public IPC::MessageReceiver, public CanMakeCheckedPtr<ProxyingNetworkAgent> {
    WTF_MAKE_TZONE_ALLOCATED(ProxyingNetworkAgent);
    WTF_OVERRIDE_DELETE_FOR_CHECKED_PTR(ProxyingNetworkAgent);
    WTF_MAKE_NONCOPYABLE(ProxyingNetworkAgent);
public:
    OVERRIDE_ABSTRACT_CAN_MAKE_CHECKEDPTR(CanMakeCheckedPtr);

    SWIFT_UNSAFE static Ref<ProxyingNetworkAgent> create(WebKit::WebPageAgentContext& context)
    {
        return adoptRef(*new ProxyingNetworkAgent(context));
    }
    ~ProxyingNetworkAgent() override;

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
    void didCreateFrontendAndBackend() final;
    void willDestroyFrontendAndBackend(DisconnectReason) final;

    bool isEnabled() const;
    void enableInstrumentationForProcess(WebKit::WebProcessProxy&, WebCore::PageIdentifier);
    void disableInstrumentationForProcess(WebKit::WebProcessProxy&, WebCore::PageIdentifier, WebKit::ShouldNotifyWebProcess = WebKit::ShouldNotifyWebProcess::Yes);

    struct SwiftProcessPageEntry {
        uint64_t processID { 0 };
        uint64_t pageID { 0 };
    };
    using SwiftProcessPageEntryVector = Vector<SwiftProcessPageEntry>;

    struct SwiftHeaderPair {
        String name;
        String value;
    };
    using SwiftHeaderPairVector = Vector<SwiftHeaderPair>;

    struct SwiftInterceptPattern {
        NetworkInterceptionPhase phase { NetworkInterceptionPhase::ResponseStarted };
        String url;
        bool caseSensitive { true };
        bool isRegex { false };
    };
    using SwiftInterceptPatternVector = Vector<SwiftInterceptPattern>;

    struct SwiftParsedProcessObject {
        bool valid { false };
        uint64_t processID { 0 };
        uint64_t objectID { 0 };
        String errorString;
    };

    struct SwiftInterceptionResolutionSpec {
        bool valid { false };
        String errorString;
        uint64_t processID { 0 };
        uint64_t objectID { 0 };
        NetworkInterceptionPhase phase { NetworkInterceptionPhase::BeforeRequestSent };
        NetworkInterceptionAction action { NetworkInterceptionAction::Continue };
        bool hasURL { false };
        String url;
        String method;
        bool hasHeaders { false };
        SwiftHeaderPairVector headers;
        bool hasBody { false };
        String bodyContent;
        bool bodyBase64Encoded { false };
        bool hasStatusCode { false };
        int statusCode { 0 };
        String reasonPhrase;
        String mimeType;
        NetworkInterceptionErrorType errorType { NetworkInterceptionErrorType::General };
    };

    // Thin C++ IPC and frontend adapters called by ProxyingNetworkAgent.swift.
    uint64_t swiftStateID() const
    {
        return m_swiftStateID;
    }
    bool isSiteIsolationEnabled() const;
    WebKit::WebProcessProxy* pinnedProcess(uint64_t processID) const;
    void clearPinnedProcesses();
    void registerProcessAndEnableInstrumentation(WebKit::WebProcessProxy&, uint64_t pageID);
    void sendExtraHTTPHeadersToProcess(WebKit::WebProcessProxy&, uint64_t pageID, const SwiftHeaderPairVector&);
    void sendResourceCachingDisabledToProcess(WebKit::WebProcessProxy&, uint64_t pageID, bool);
    void unregisterProcessAndDisableInstrumentation(WebKit::WebProcessProxy&, uint64_t pageID, WebKit::ShouldNotifyWebProcess, bool shouldUnpinProcess);
    void enableInstrumentationForAllFramesAndProcesses();
    void broadcastExtraHTTPHeaders(const SwiftHeaderPairVector&);
    void broadcastResourceCachingDisabled(bool);
    void resetEmulatedConditions();
    void applyEmulatedConditions(bool hasBandwidth, uint64_t bandwidthBytesPerSecond, int latencyMilliseconds);
    void resolveNetworkInterceptionOnPage(uint64_t processID, uint64_t objectID, NetworkInterceptionPhase);
    void updateInterceptPatternsNow();
    static uint64_t resourceIDObjectValue(const ResourceID& id)
    {
        return id.object().toUInt64();
    }
    void sendDataReceivedToFrontend(const String& requestId, double timestamp, int dataLength, int encodedDataLength);
    void sendLoadingFailedToFrontend(const String& requestId, double timestamp, const String& errorText, bool canceled);

    // Non-virtual methods implemented via @cxx @implementation in ProxyingNetworkAgent.swift.
    void enableImpl();
    void disableImpl();
    void continuePendingInterceptions();
    void setResourceCachingDisabledImpl(bool);
    void handleLoadingFailed(ResourceID, double timestamp, String errorText, bool canceled);
    void dataReceived(ResourceID, int dataLength, int encodedDataLength, double timestamp);
    String setEmulatedConditionsImpl(bool hasBandwidth, int bandwidth, bool hasLatency, int latency);

    // NetworkBackendDispatcherHandler
    CommandResult<void> enable() final;
    CommandResult<void> disable() final;
    CommandResult<void> setExtraHTTPHeaders(Ref<JSON::Object>&&) final;
    void getResponseBody(const Protocol::Network::RequestId&, Ref<GetResponseBodyCallback>&&) final;
    CommandResult<void> setResourceCachingDisabled(bool) final;
    CommandResult<void> setClearResourceDataOnNavigate(bool) final;
    void loadResource(const Protocol::Network::FrameId&, const String& url, Ref<LoadResourceCallback>&&) final;
    void getSerializedCertificate(const Protocol::Network::RequestId&, Ref<GetSerializedCertificateCallback>&&) final;
    void resolveWebSocket(const Protocol::Network::RequestId&, const String& objectGroup, Ref<ResolveWebSocketCallback>&&) final;
    void setInterceptionEnabled(bool, Ref<SetInterceptionEnabledCallback>&&) final;
    void addInterception(const String& url, Protocol::Network::NetworkStage, std::optional<bool>&& caseSensitive, std::optional<bool>&& isRegex, Ref<AddInterceptionCallback>&&) final;
    void removeInterception(const String& url, Protocol::Network::NetworkStage, std::optional<bool>&& caseSensitive, std::optional<bool>&& isRegex, Ref<RemoveInterceptionCallback>&&) final;
    CommandResult<void> interceptContinue(const Protocol::Network::RequestId&, Protocol::Network::NetworkStage) final;
    CommandResult<void> interceptWithRequest(const Protocol::Network::RequestId&, const String& url, const String& method, RefPtr<JSON::Object>&& headers, const String& postData) final;
    CommandResult<void> interceptWithResponse(const Protocol::Network::RequestId&, const String& content, bool base64Encoded, const String& mimeType, std::optional<int>&& status, const String& statusText, RefPtr<JSON::Object>&& headers) final;
    CommandResult<void> interceptRequestWithResponse(const Protocol::Network::RequestId&, const String& content, bool base64Encoded, const String& mimeType, int status, const String& statusText, Ref<JSON::Object>&& headers) final;
    CommandResult<void> interceptRequestWithError(const Protocol::Network::RequestId&, Protocol::Network::ResourceErrorType) final;
#if ENABLE(INSPECTOR_NETWORK_THROTTLING)
    CommandResult<void> setEmulatedConditions(std::optional<int>&& bandwidth, std::optional<int>&& latency) final;
#endif

private:
    explicit ProxyingNetworkAgent(WebKit::WebPageAgentContext&);

    // IPC::MessageReceiver
    void didReceiveMessage(IPC::Connection&, IPC::Decoder&) override;

    // IPC message handlers from WebProcess FrameNetworkAgentProxy
    void requestWillBeSent(ResourceID, FrameID, const String& loaderId, const String& targetID, const String& documentURL, const WebCore::ResourceRequest&, const RequestExtras&, std::optional<WebCore::ResourceResponse>&&, ResourceType, double timestamp, double walltime, InitiatorData&&);
    void responseReceived(ResourceID, FrameID, const String& loaderId, const WebCore::ResourceResponse&, ResourceType, double timestamp, std::optional<MonotonicTime> resourceLoadStartTime);
    void loadingFinished(ResourceID, double timestamp, const String& sourceMapURL, WebCore::NetworkLoadMetrics&&);
    void loadingFailed(IPC::Connection&, ResourceID, double timestamp, const String& errorText, bool canceled);
    void requestServedFromMemoryCache(ResourceID, FrameID, const String& loaderId, const String& documentURL, const URL&, const WebCore::ResourceResponse&, ResourceType, const String& sourceMapURL, uint64_t bodySize, double timestamp, InitiatorData&&);
    void requestIntercepted(IPC::Connection&, ResourceID, const WebCore::ResourceRequest&);
    void responseIntercepted(IPC::Connection&, ResourceID, const WebCore::ResourceResponse&);

    void updateInterceptPatterns(CompletionHandler<void()>&& = [] { });
    CommandResult<void> applyInterceptionResolution(const SwiftInterceptionResolutionSpec&);

    void webSocketCreated(IPC::Connection&, WebCore::ProcessIdentifier, uint64_t channelID, FrameID, const String& loaderId, const String& requestURL);
    void webSocketWillSendHandshakeRequest(IPC::Connection&, WebCore::ProcessIdentifier, uint64_t channelID, double timestamp, double walltime, const WebCore::HTTPHeaderMap&);
    void webSocketHandshakeResponseReceived(IPC::Connection&, WebCore::ProcessIdentifier, uint64_t channelID, double timestamp, int statusCode, const String& statusText, const WebCore::HTTPHeaderMap&);
    void webSocketFrameReceived(IPC::Connection&, WebCore::ProcessIdentifier, uint64_t channelID, double timestamp, int opcode, bool mask, const String& payloadData, uint64_t payloadLength);
    void webSocketFrameSent(IPC::Connection&, WebCore::ProcessIdentifier, uint64_t channelID, double timestamp, int opcode, bool mask, const String& payloadData, uint64_t payloadLength);
    void webSocketFrameError(IPC::Connection&, WebCore::ProcessIdentifier, uint64_t channelID, double timestamp, const String& errorMessage);
    void webSocketClosed(IPC::Connection&, WebCore::ProcessIdentifier, uint64_t channelID, double timestamp);

    const UniqueRef<NetworkFrontendDispatcher> m_frontendDispatcher;
    const Ref<NetworkBackendDispatcher> m_backendDispatcher;
    WeakRef<WebKit::WebPageProxy> m_inspectedPage;
    uint64_t m_swiftStateID { 0 };

    // Pin each instrumented WebProcessProxy alive while we hold an IPC message
    // receiver registration on it. Without this, the process can be destructed
    // before ~ProxyingNetworkAgent runs, leaving the receiver registered against
    // a map that has already gone away. The receiver's m_messageReceiverMapCount
    // then stays nonzero and ~MessageReceiver fires its debug ASSERT.
    HashMap<WebCore::ProcessIdentifier, Ref<WebKit::WebProcessProxy>> m_pinnedInstrumentedProcesses;
} DERIVED_CLASS_SWIFT_SHARED_REFERENCE(.ref, .deref);

} // namespace Inspector
