/*
 * Copyright (C) 2011 Google Inc. All rights reserved.
 * Copyright (C) 2015-2026 Apple Inc. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 *     * Redistributions of source code must retain the above copyright
 * notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above
 * copyright notice, this list of conditions and the following disclaimer
 * in the documentation and/or other materials provided with the
 * distribution.
 *     * Neither the name of Google Inc. nor the names of its
 * contributors may be used to endorse or promote products derived from
 * this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 * A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 * OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "config.h"
#include "ProxyingNetworkAgent.h"

#include "HandleMessage.h"
#include "ProvisionalFrameProxy.h"
#include "ProxyingNetworkAgentMessages.h"
#include "WebFrameProxy.h"
#include "WebInspectorBackendMessages.h"
#include "WebKit-Swift.h"
#include "WebPageProxy.h"
#include "WebProcessProxy.h"
#include "WebsiteDataStore.h"
#include <JavaScriptCore/InspectorProtocolObjects.h>
#include <WebCore/HTTPHeaderMap.h>
#include <WebCore/InspectorResourceUtilities.h>
#include <WebCore/NetworkInterception.h>
#include <WebCore/NetworkLoadMetrics.h>
#include <WebCore/ProcessQualified.h>
#include <optional>
#include <tuple>
#include <utility>
#include <wtf/MonotonicTime.h>
#include <wtf/StdLibExtras.h>
#include <wtf/URL.h>
#include <wtf/text/Base64.h>

namespace Inspector {

using namespace WebCore;
using WebKit::ShouldNotifyWebProcess;

WTF_MAKE_TZONE_ALLOCATED_IMPL(ProxyingNetworkAgent);

static HTTPHeaderMap toHTTPHeaderMap(const ProxyingNetworkAgent::SwiftHeaderPairVector& pairs)
{
    HTTPHeaderMap headerMap;
    for (auto& pair : pairs)
        headerMap.set(pair.name, pair.value);
    return headerMap;
}

static ProxyingNetworkAgent::SwiftHeaderPairVector extractHeaderPairs(const JSON::Object& headers)
{
    ProxyingNetworkAgent::SwiftHeaderPairVector pairs;
    for (auto& [name, value] : headers) {
        if (auto headerValue = protect(value)->asString(); !!headerValue)
            pairs.append({ name, headerValue });
    }
    return pairs;
}

static std::optional<Vector<uint8_t>> decodeContent(const String& content, bool base64Encoded)
{
    if (base64Encoded)
        return base64Decode(content);
    auto utf8 = makeUTF8CString(content);
    return Vector<uint8_t> { byteCast<uint8_t>(utf8.span()) };
}

static RefPtr<Protocol::Network::Response> buildObjectForResourceResponse(const ResourceResponse& response, std::optional<MonotonicTime> resourceLoadStartTime)
{
    if (response.isNull())
        return nullptr;

    auto responseObject = Protocol::Network::Response::create()
        .setUrl(response.url().string())
        .setStatus(response.httpStatusCode())
        .setStatusText(response.httpStatusText())
        .setHeaders(ResourceUtilities::buildObjectForHeaders(response.httpHeaderFields()))
        .setMimeType(response.mimeType())
        .setSource(WebKit::proxyingNetworkAgentToProtocolResponseSource(response.source()))
        .release();

    if (resourceLoadStartTime) {
        auto* metrics = response.deprecatedNetworkLoadMetricsOrNull();
        responseObject->setTiming(ResourceUtilities::buildObjectForTiming(metrics ? *metrics : NetworkLoadMetrics::emptyMetrics(), *resourceLoadStartTime, WebKit::proxyingNetworkAgentMonotonicTimeToProtocolSeconds));
    }

    if (auto& certificateInfo = response.certificateInfo())
        responseObject->setSecurity(ResourceUtilities::buildObjectForSecurity(*certificateInfo));

    return responseObject;
}

static Ref<Protocol::Network::WebSocketFrame> buildObjectForWebSocketFrame(int opcode, bool mask, const String& payloadData, uint64_t payloadLength)
{
    return Protocol::Network::WebSocketFrame::create()
        .setOpcode(opcode)
        .setMask(mask)
        .setPayloadData(payloadData)
        .setPayloadLength(payloadLength)
        .release();
}

static std::pair<RefPtr<WebKit::WebProcessProxy>, std::optional<PageIdentifier>> findNetworkTargetProcessAndPage(WebKit::WebPageProxy& inspectedPage, ProcessIdentifier processIdentifier)
{
    RefPtr<WebKit::WebProcessProxy> targetProcess;
    std::optional<PageIdentifier> targetPageID;
    inspectedPage.forEachWebContentProcess([&](auto& webProcess, auto pageID) {
        if (webProcess.coreProcessIdentifier() == processIdentifier) {
            targetProcess = &webProcess;
            targetPageID = pageID;
        }
    });
    return { WTF::move(targetProcess), targetPageID };
}

ProxyingNetworkAgent::ProxyingNetworkAgent(WebKit::WebPageAgentContext& context)
    : InspectorAgentBase("Network"_s, context)
    , m_frontendDispatcher(makeUniqueRef<NetworkFrontendDispatcher>(context.frontendRouter))
    , m_backendDispatcher(NetworkBackendDispatcher::create(protect(context.backendDispatcher), this))
    , m_inspectedPage(context.inspectedPage)
    , m_swiftStateID(WebKit::createProxyingNetworkAgentState())
{
}

ProxyingNetworkAgent::~ProxyingNetworkAgent()
{
    for (auto& entry : WebKit::destroyProxyingNetworkAgentState(m_swiftStateID)) {
        if (RefPtr process = pinnedProcess(entry.processID))
            unregisterProcessAndDisableInstrumentation(*process, entry.pageID, ShouldNotifyWebProcess::No, false);
    }
    m_pinnedInstrumentedProcesses.clear();
}

// FIXME: Move IPC/frontend adapters to Swift when Swift can construct IPC::Messages and UniqueRef<FrontendDispatcher> directly.
WebKit::WebProcessProxy* ProxyingNetworkAgent::pinnedProcess(uint64_t processID) const
{
    auto it = m_pinnedInstrumentedProcesses.find(ObjectIdentifier<ProcessIdentifierType>(processID));
    ASSERT(it != m_pinnedInstrumentedProcesses.end());
    return it != m_pinnedInstrumentedProcesses.end() ? it->value.ptr() : nullptr;
}

void ProxyingNetworkAgent::clearPinnedProcesses()
{
    m_pinnedInstrumentedProcesses.clear();
}

bool ProxyingNetworkAgent::isSiteIsolationEnabled() const
{
    return protect(protect(m_inspectedPage)->preferences())->siteIsolationEnabled();
}

void ProxyingNetworkAgent::registerProcessAndEnableInstrumentation(WebKit::WebProcessProxy& webProcess, uint64_t rawPageID)
{
    auto pageID = ObjectIdentifier<PageIdentifierType>(rawPageID);
    m_pinnedInstrumentedProcesses.ensure(webProcess.coreProcessIdentifier(), [&] {
        return Ref { webProcess };
    });
    webProcess.addMessageReceiver(Messages::ProxyingNetworkAgent::messageReceiverName(), pageID, *this);
    webProcess.send(Messages::WebInspectorBackend::EnableNetworkInstrumentation { }, pageID);
}

void ProxyingNetworkAgent::sendExtraHTTPHeadersToProcess(WebKit::WebProcessProxy& webProcess, uint64_t rawPageID, const SwiftHeaderPairVector& pairs)
{
    webProcess.send(Messages::WebInspectorBackend::SetExtraHTTPHeaders { toHTTPHeaderMap(pairs) }, ObjectIdentifier<PageIdentifierType>(rawPageID));
}

void ProxyingNetworkAgent::sendResourceCachingDisabledToProcess(WebKit::WebProcessProxy& webProcess, uint64_t rawPageID, bool disabled)
{
    webProcess.send(Messages::WebInspectorBackend::SetResourceCachingDisabled { disabled }, ObjectIdentifier<PageIdentifierType>(rawPageID));
}

void ProxyingNetworkAgent::unregisterProcessAndDisableInstrumentation(WebKit::WebProcessProxy& webProcess, uint64_t rawPageID, ShouldNotifyWebProcess shouldNotifyWebProcess, bool shouldUnpinProcess)
{
    auto pageID = ObjectIdentifier<PageIdentifierType>(rawPageID);
    if (shouldNotifyWebProcess == ShouldNotifyWebProcess::Yes)
        webProcess.send(Messages::WebInspectorBackend::DisableNetworkInstrumentation { }, pageID);
    webProcess.removeMessageReceiver(Messages::ProxyingNetworkAgent::messageReceiverName(), pageID);
    if (shouldUnpinProcess)
        m_pinnedInstrumentedProcesses.remove(webProcess.coreProcessIdentifier());
}

void ProxyingNetworkAgent::enableInstrumentationForAllFramesAndProcesses()
{
    Ref inspectedPage = m_inspectedPage;
    for (RefPtr frame = inspectedPage->mainFrame(); frame; frame = frame->traverseNext().frame) {
        if (auto pageID = frame->webPageIDInCurrentProcess()) {
            Ref process = frame->process();
            enableInstrumentationForProcess(process, *pageID);
        }
        if (RefPtr provisionalFrame = frame->provisionalFrame()) {
            Ref process = provisionalFrame->process();
            enableInstrumentationForProcess(process, inspectedPage->webPageIDInProcess(process));
        }
    }

    inspectedPage->forEachWebContentProcess([&](auto& webProcess, auto pageID) {
        if (WebKit::proxyingNetworkAgentIsProcessPageInstrumented(m_swiftStateID, webProcess.coreProcessIdentifier().toUInt64(), pageID.toUInt64()))
            return;
        Ref protectedWebProcess { webProcess };
        enableInstrumentationForProcess(protectedWebProcess, pageID);
    });
}

void ProxyingNetworkAgent::broadcastExtraHTTPHeaders(const SwiftHeaderPairVector& pairs)
{
    auto headerMap = toHTTPHeaderMap(pairs);
    protect(m_inspectedPage)->forEachWebContentProcess([&](auto& webProcess, auto pageID) {
        webProcess.send(Messages::WebInspectorBackend::SetExtraHTTPHeaders { headerMap }, pageID);
    });
}

void ProxyingNetworkAgent::broadcastResourceCachingDisabled(bool disabled)
{
    protect(m_inspectedPage)->forEachWebContentProcess([&](auto& webProcess, auto pageID) {
        webProcess.send(Messages::WebInspectorBackend::SetResourceCachingDisabled { disabled }, pageID);
    });
}

void ProxyingNetworkAgent::resetEmulatedConditions()
{
#if ENABLE(INSPECTOR_NETWORK_THROTTLING)
    protect(protect(m_inspectedPage)->websiteDataStore())->setEmulatedConditions(std::nullopt, 0_s);
#endif
}

void ProxyingNetworkAgent::applyEmulatedConditions(bool hasBandwidth, uint64_t bandwidthBytesPerSecond, int latencyMilliseconds)
{
#if ENABLE(INSPECTOR_NETWORK_THROTTLING)
    std::optional<uint64_t> bandwidth = hasBandwidth ? std::optional<uint64_t>(bandwidthBytesPerSecond) : std::nullopt;
    protect(protect(m_inspectedPage)->websiteDataStore())->setEmulatedConditions(bandwidth, Seconds::fromMilliseconds(latencyMilliseconds));
#else
    UNUSED_PARAM(hasBandwidth);
    UNUSED_PARAM(bandwidthBytesPerSecond);
    UNUSED_PARAM(latencyMilliseconds);
#endif
}

void ProxyingNetworkAgent::resolveNetworkInterceptionOnPage(uint64_t processID, uint64_t objectID, NetworkInterceptionPhase phase)
{
    ResourceID resourceID { WebCore::ResourceLoaderIdentifier(objectID), ObjectIdentifier<ProcessIdentifierType>(processID) };
    protect(m_inspectedPage)->resolveNetworkInterception(resourceID, NetworkInterceptOwner::Inspector, phase, { });
}

void ProxyingNetworkAgent::updateInterceptPatternsNow()
{
    updateInterceptPatterns();
}

void ProxyingNetworkAgent::sendDataReceivedToFrontend(const String& requestId, double timestamp, int dataLength, int encodedDataLength)
{
    m_frontendDispatcher->dataReceived(requestId, timestamp, dataLength, encodedDataLength);
}

void ProxyingNetworkAgent::sendLoadingFailedToFrontend(const String& requestId, double timestamp, const String& errorText, bool canceled)
{
    m_frontendDispatcher->loadingFailed(requestId, timestamp, errorText, canceled);
}

// FIXME: Move virtual overrides to Swift when Swift can implement C++ virtual methods.
void ProxyingNetworkAgent::didCreateFrontendAndBackend()
{
    std::ignore = enable();
}

void ProxyingNetworkAgent::willDestroyFrontendAndBackend(DisconnectReason)
{
    std::ignore = disable();
}

CommandResult<void> ProxyingNetworkAgent::enable()
{
    enableImpl();
    return { };
}

CommandResult<void> ProxyingNetworkAgent::disable()
{
    disableImpl();
    return { };
}

CommandResult<void> ProxyingNetworkAgent::setExtraHTTPHeaders(Ref<JSON::Object>&& headers)
{
    auto pairs = extractHeaderPairs(headers.get());
    WebKit::proxyingNetworkAgentSetExtraHTTPHeaders(m_swiftStateID, pairs);
    broadcastExtraHTTPHeaders(pairs);
    return { };
}

void ProxyingNetworkAgent::getResponseBody(const Protocol::Network::RequestId& requestId, Ref<GetResponseBodyCallback>&& callback)
{
    auto parsed = WebKit::proxyingNetworkAgentParseRequestID(requestId);
    if (!parsed.valid) {
        callback->sendFailure(parsed.errorString);
        return;
    }

    auto [targetProcess, targetPageID] = findNetworkTargetProcessAndPage(protect(m_inspectedPage), ObjectIdentifier<ProcessIdentifierType>(parsed.processID));
    if (!targetProcess || !targetPageID) {
        callback->sendFailure("WebProcess not found for requestId"_s);
        return;
    }

    targetProcess->sendWithAsyncReply(
        Messages::WebInspectorBackend::GetResponseBody { WebCore::ResourceLoaderIdentifier(parsed.objectID) },
        [callback = WTF::move(callback)](std::expected<std::pair<String, bool>, String>&& result) mutable {
            if (result) {
                auto& [content, base64Encoded] = result.value();
                callback->sendSuccess(content, base64Encoded);
            } else
                callback->sendFailure(WebKit::proxyingNetworkAgentReplyFailureString(result.error()));
        },
        *targetPageID);
}

void ProxyingNetworkAgent::getSerializedCertificate(const Protocol::Network::RequestId& requestId, Ref<GetSerializedCertificateCallback>&& callback)
{
    auto parsed = WebKit::proxyingNetworkAgentParseRequestID(requestId);
    if (!parsed.valid) {
        callback->sendFailure(parsed.errorString);
        return;
    }

    auto [targetProcess, targetPageID] = findNetworkTargetProcessAndPage(protect(m_inspectedPage), ObjectIdentifier<ProcessIdentifierType>(parsed.processID));
    if (!targetProcess || !targetPageID) {
        callback->sendFailure("WebProcess not found for requestId"_s);
        return;
    }

    targetProcess->sendWithAsyncReply(
        Messages::WebInspectorBackend::GetSerializedCertificate { WebCore::ResourceLoaderIdentifier(parsed.objectID) },
        [callback = WTF::move(callback)](std::expected<String, String>&& result) mutable {
            if (result)
                callback->sendSuccess(result.value());
            else
                callback->sendFailure(WebKit::proxyingNetworkAgentReplyFailureString(result.error()));
        },
        *targetPageID);
}

CommandResult<void> ProxyingNetworkAgent::setResourceCachingDisabled(bool disabled)
{
    setResourceCachingDisabledImpl(disabled);
    return { };
}

CommandResult<void> ProxyingNetworkAgent::setClearResourceDataOnNavigate(bool)
{
    // FIXME: Forward to all WebContent processes.
    return { };
}

void ProxyingNetworkAgent::loadResource(const Protocol::Network::FrameId& frameId, const String& url, Ref<LoadResourceCallback>&& callback)
{
    auto parsed = WebKit::proxyingNetworkAgentParseFrameID(frameId);
    if (!parsed.valid) {
        callback->sendFailure(parsed.errorString);
        return;
    }

    auto [targetProcess, targetPageID] = findNetworkTargetProcessAndPage(protect(m_inspectedPage), ObjectIdentifier<ProcessIdentifierType>(parsed.processID));
    if (!targetProcess || !targetPageID) {
        callback->sendFailure("WebProcess not found for frameId"_s);
        return;
    }

    targetProcess->sendWithAsyncReply(
        Messages::WebInspectorBackend::LoadResource { FrameIdentifier(parsed.objectID), url },
        [callback = WTF::move(callback)](std::expected<std::tuple<String, String, int>, String>&& result) mutable {
            if (result) {
                auto& [content, mimeType, status] = result.value();
                callback->sendSuccess(content, mimeType, status);
            } else
                callback->sendFailure(WebKit::proxyingNetworkAgentFrameReplyFailureString(result.error()));
        },
        *targetPageID);
}

void ProxyingNetworkAgent::resolveWebSocket(const Protocol::Network::RequestId& requestId, const String& objectGroup, Ref<ResolveWebSocketCallback>&& callback)
{
    auto parsed = WebKit::proxyingNetworkAgentParseWebSocketRequestID(requestId);
    if (!parsed.valid) {
        callback->sendFailure(parsed.errorString);
        return;
    }

    auto [targetProcess, targetPageID] = findNetworkTargetProcessAndPage(protect(m_inspectedPage), ObjectIdentifier<ProcessIdentifierType>(parsed.processID));
    if (!targetProcess || !targetPageID) {
        callback->sendFailure("WebProcess not found for requestId"_s);
        return;
    }

    targetProcess->sendWithAsyncReply(
        Messages::WebInspectorBackend::ResolveWebSocket { parsed.objectID, objectGroup },
        [callback = WTF::move(callback)](std::expected<String, String>&& result) mutable {
            if (!result) {
                callback->sendFailure(WebKit::proxyingNetworkAgentReplyFailureString(result.error()));
                return;
            }

            RefPtr value = JSON::Value::parseJSON(result.value());
            if (!value || !value->asObject()) {
                callback->sendFailure("Internal error: unable to cast WebSocket"_s);
                return;
            }

            callback->sendSuccess(Protocol::BindingTraits<Protocol::Runtime::RemoteObject>::runtimeCast(value.releaseNonNull()));
        },
        *targetPageID);
}

void ProxyingNetworkAgent::updateInterceptPatterns(CompletionHandler<void()>&& completionHandler)
{
    Ref inspectedPage = m_inspectedPage;
    auto swiftPatterns = WebKit::proxyingNetworkAgentActiveInterceptPatterns(m_swiftStateID, isSiteIsolationEnabled());
    Vector<InterceptPattern> patterns;
    patterns.reserveInitialCapacity(swiftPatterns.size());
    for (auto& pattern : swiftPatterns) {
        patterns.append(InterceptPattern {
            NetworkInterceptOwner::Inspector,
            pattern.phase,
            InspectorURLPattern { pattern.url, pattern.caseSensitive, pattern.isRegex },
        });
    }
    inspectedPage->setNetworkInterceptPatterns(NetworkInterceptOwner::Inspector, WTF::move(patterns), WTF::move(completionHandler));
}

void ProxyingNetworkAgent::setInterceptionEnabled(bool enabled, Ref<SetInterceptionEnabledCallback>&& callback)
{
    if (!WebKit::proxyingNetworkAgentSetInterceptionEnabled(m_swiftStateID, enabled)) {
        callback->sendSuccess();
        return;
    }

    updateInterceptPatterns([callback = WTF::move(callback)] {
        callback->sendSuccess();
    });

    if (!enabled)
        continuePendingInterceptions();
}

void ProxyingNetworkAgent::addInterception(const String& url, Protocol::Network::NetworkStage stage, std::optional<bool>&& caseSensitive, std::optional<bool>&& isRegex, Ref<AddInterceptionCallback>&& callback)
{
    if (auto error = WebKit::proxyingNetworkAgentAddInterception(m_swiftStateID, url, stage, caseSensitive.has_value(), caseSensitive.value_or(true), isRegex.has_value(), isRegex.value_or(false)); !error.isEmpty()) {
        callback->sendFailure(error);
        return;
    }

    updateInterceptPatterns([callback = WTF::move(callback)] {
        callback->sendSuccess();
    });
}

void ProxyingNetworkAgent::removeInterception(const String& url, Protocol::Network::NetworkStage stage, std::optional<bool>&& caseSensitive, std::optional<bool>&& isRegex, Ref<RemoveInterceptionCallback>&& callback)
{
    if (auto error = WebKit::proxyingNetworkAgentRemoveInterception(m_swiftStateID, url, stage, caseSensitive.has_value(), caseSensitive.value_or(true), isRegex.has_value(), isRegex.value_or(false)); !error.isEmpty()) {
        callback->sendFailure(error);
        return;
    }

    updateInterceptPatterns([callback = WTF::move(callback)] {
        callback->sendSuccess();
    });
}

CommandResult<void> ProxyingNetworkAgent::applyInterceptionResolution(const SwiftInterceptionResolutionSpec& spec)
{
    if (!spec.valid)
        return makeUnexpected(spec.errorString);

    NetworkInterceptionResolution resolution;
    resolution.action = spec.action;
    if (spec.hasURL)
        resolution.url = URL({ }, spec.url);
    if (!spec.method.isEmpty())
        resolution.method = spec.method;
    if (spec.hasHeaders) {
        Vector<std::pair<String, String>> pairs;
        pairs.reserveInitialCapacity(spec.headers.size());
        for (auto& pair : spec.headers)
            pairs.append({ pair.name, pair.value });
        resolution.headers = WTF::move(pairs);
    }
    if (spec.hasBody) {
        auto body = decodeContent(spec.bodyContent, spec.bodyBase64Encoded);
        if (!body)
            return makeUnexpected("Unable to decode given content"_s);
        resolution.body = SharedBuffer::create(WTF::move(*body));
    }
    if (spec.hasStatusCode)
        resolution.statusCode = spec.statusCode;
    if (!spec.reasonPhrase.isEmpty())
        resolution.reasonPhrase = spec.reasonPhrase;
    if (!spec.mimeType.isEmpty())
        resolution.mimeType = spec.mimeType;
    resolution.errorType = spec.errorType;

    ResourceID resourceID { WebCore::ResourceLoaderIdentifier(spec.objectID), ObjectIdentifier<ProcessIdentifierType>(spec.processID) };
    protect(m_inspectedPage)->resolveNetworkInterception(resourceID, NetworkInterceptOwner::Inspector, spec.phase, WTF::move(resolution));
    return { };
}

CommandResult<void> ProxyingNetworkAgent::interceptContinue(const Protocol::Network::RequestId& requestId, Protocol::Network::NetworkStage networkStage)
{
    return applyInterceptionResolution(WebKit::proxyingNetworkAgentInterceptContinue(m_swiftStateID, requestId, networkStage));
}

CommandResult<void> ProxyingNetworkAgent::interceptWithRequest(const Protocol::Network::RequestId& requestId, const String& url, const String& method, RefPtr<JSON::Object>&& headers, const String& postData)
{
    if (auto error = WebKit::proxyingNetworkAgentCheckPendingIntercept(m_swiftStateID, requestId, NetworkInterceptionPhase::BeforeRequestSent); !error.isEmpty())
        return makeUnexpected(error);
    if (!!postData && !base64Decode(postData))
        return makeUnexpected("Unable to decode given postData"_s);

    SwiftHeaderPairVector headerPairs = headers ? extractHeaderPairs(*headers) : SwiftHeaderPairVector { };
    return applyInterceptionResolution(WebKit::proxyingNetworkAgentInterceptWithRequest(m_swiftStateID, requestId, url, method, !!headers, headerPairs, postData));
}

CommandResult<void> ProxyingNetworkAgent::interceptWithResponse(const Protocol::Network::RequestId& requestId, const String& content, bool base64Encoded, const String& mimeType, std::optional<int>&& status, const String& statusText, RefPtr<JSON::Object>&& headers)
{
    if (auto error = WebKit::proxyingNetworkAgentCheckPendingIntercept(m_swiftStateID, requestId, NetworkInterceptionPhase::ResponseStarted); !error.isEmpty())
        return makeUnexpected(error);
    if (!decodeContent(content, base64Encoded))
        return makeUnexpected("Unable to decode given content"_s);

    SwiftHeaderPairVector headerPairs = headers ? extractHeaderPairs(*headers) : SwiftHeaderPairVector { };
    return applyInterceptionResolution(WebKit::proxyingNetworkAgentInterceptWithResponse(m_swiftStateID, requestId, content, base64Encoded, mimeType, status.has_value(), status.value_or(0), statusText, !!headers, headerPairs));
}

CommandResult<void> ProxyingNetworkAgent::interceptRequestWithResponse(const Protocol::Network::RequestId& requestId, const String& content, bool base64Encoded, const String& mimeType, int status, const String& statusText, Ref<JSON::Object>&& headers)
{
    if (auto error = WebKit::proxyingNetworkAgentCheckPendingIntercept(m_swiftStateID, requestId, NetworkInterceptionPhase::BeforeRequestSent); !error.isEmpty())
        return makeUnexpected(error);
    if (!decodeContent(content, base64Encoded))
        return makeUnexpected("Unable to decode given content"_s);

    return applyInterceptionResolution(WebKit::proxyingNetworkAgentInterceptRequestWithResponse(m_swiftStateID, requestId, content, base64Encoded, mimeType, status, statusText, extractHeaderPairs(headers.get())));
}

CommandResult<void> ProxyingNetworkAgent::interceptRequestWithError(const Protocol::Network::RequestId& requestId, Protocol::Network::ResourceErrorType errorType)
{
    return applyInterceptionResolution(WebKit::proxyingNetworkAgentInterceptRequestWithError(m_swiftStateID, requestId, errorType));
}

#if ENABLE(INSPECTOR_NETWORK_THROTTLING)
CommandResult<void> ProxyingNetworkAgent::setEmulatedConditions(std::optional<int>&& bandwidth, std::optional<int>&& latency)
{
    if (auto error = setEmulatedConditionsImpl(bandwidth.has_value(), bandwidth.value_or(0), latency.has_value(), latency.value_or(0)); !error.isEmpty())
        return makeUnexpected(error);
    return { };
}
#endif

// IPC message handlers from WebProcess FrameNetworkAgentProxy.

void ProxyingNetworkAgent::requestWillBeSent(ResourceID resourceID, FrameID frameID, const String& loaderId, const String& targetID, const String& documentURL, const ResourceRequest& request, const RequestExtras& requestExtras, std::optional<ResourceResponse>&& redirectResponse, ResourceType resourceType, double timestamp, double walltime, InitiatorData&& initiator)
{
    if (!isEnabled())
        return;

    auto requestId = WebKit::proxyingNetworkAgentProtocolRequestID(resourceID.processIdentifier().toUInt64(), resourceID.object().toUInt64());
    auto frameIdString = WebKit::proxyingNetworkAgentProtocolFrameID(frameID.toUInt64(), resourceID.processIdentifier().toUInt64());
    auto requestObject = ResourceUtilities::buildObjectForResourceRequest(request, requestExtras);
    auto initiatorObject = ResourceUtilities::buildInitiatorObject(initiator);
    RefPtr<Protocol::Network::Response> redirectResponseObject = redirectResponse ? buildObjectForResourceResponse(*redirectResponse, std::nullopt) : nullptr;

    m_frontendDispatcher->requestWillBeSent(requestId, frameIdString, loaderId, documentURL, WTF::move(requestObject), timestamp, walltime, WTF::move(initiatorObject), WTF::move(redirectResponseObject), WebKit::proxyingNetworkAgentToProtocolResourceType(resourceType), targetID);
}

void ProxyingNetworkAgent::responseReceived(ResourceID resourceID, FrameID frameID, const String& loaderId, const ResourceResponse& response, ResourceType resourceType, double timestamp, std::optional<MonotonicTime> resourceLoadStartTime)
{
    if (!isEnabled())
        return;

    auto requestId = WebKit::proxyingNetworkAgentProtocolRequestID(resourceID.processIdentifier().toUInt64(), resourceID.object().toUInt64());
    auto frameIdString = WebKit::proxyingNetworkAgentProtocolFrameID(frameID.toUInt64(), resourceID.processIdentifier().toUInt64());
    if (auto responseObject = buildObjectForResourceResponse(response, resourceLoadStartTime))
        m_frontendDispatcher->responseReceived(requestId, frameIdString, loaderId, timestamp, WebKit::proxyingNetworkAgentToProtocolResourceType(resourceType), responseObject.releaseNonNull());
}

void ProxyingNetworkAgent::loadingFinished(ResourceID resourceID, double timestamp, const String& sourceMapURL, NetworkLoadMetrics&& metrics)
{
    if (!isEnabled())
        return;

    auto requestId = WebKit::proxyingNetworkAgentProtocolRequestID(resourceID.processIdentifier().toUInt64(), resourceID.object().toUInt64());
    m_frontendDispatcher->loadingFinished(requestId, timestamp, sourceMapURL, ResourceUtilities::buildObjectForMetrics(metrics));
}

void ProxyingNetworkAgent::loadingFailed(IPC::Connection& connection, ResourceID resourceID, double timestamp, const String& errorText, bool canceled)
{
    MESSAGE_CHECK_BASE(resourceID.processIdentifier() == WebKit::WebProcessProxy::fromConnection(connection)->coreProcessIdentifier(), connection);
    handleLoadingFailed(resourceID, timestamp, errorText, canceled);
}

void ProxyingNetworkAgent::requestServedFromMemoryCache(ResourceID resourceID, FrameID frameID, const String& loaderId, const String& documentURL, const URL& url, const ResourceResponse& response, ResourceType resourceType, const String& sourceMapURL, uint64_t bodySize, double timestamp, InitiatorData&& initiator)
{
    if (!isEnabled())
        return;

    auto requestId = WebKit::proxyingNetworkAgentProtocolRequestID(resourceID.processIdentifier().toUInt64(), resourceID.object().toUInt64());
    auto frameIdString = WebKit::proxyingNetworkAgentProtocolFrameID(frameID.toUInt64(), resourceID.processIdentifier().toUInt64());
    auto cachedResourceObject = Protocol::Network::CachedResource::create()
        .setUrl(url.string())
        .setType(WebKit::proxyingNetworkAgentToProtocolResourceType(resourceType))
        .setBodySize(bodySize)
        .release();

    if (auto responseObject = buildObjectForResourceResponse(response, std::nullopt))
        cachedResourceObject->setResponse(responseObject.releaseNonNull());
    if (!sourceMapURL.isEmpty())
        cachedResourceObject->setSourceMapURL(sourceMapURL);

    m_frontendDispatcher->requestServedFromMemoryCache(requestId, frameIdString, loaderId, documentURL, timestamp, ResourceUtilities::buildInitiatorObject(initiator), WTF::move(cachedResourceObject));
}

void ProxyingNetworkAgent::webSocketCreated(IPC::Connection& connection, ProcessIdentifier processID, uint64_t channelID, FrameID frameID, const String& loaderId, const String& requestURL)
{
    MESSAGE_CHECK_BASE(processID == WebKit::WebProcessProxy::fromConnection(connection)->coreProcessIdentifier(), connection);
    if (!isEnabled())
        return;

    m_frontendDispatcher->webSocketCreated(WebKit::proxyingNetworkAgentProtocolWebSocketRequestID(processID.toUInt64(), channelID), requestURL, WebKit::proxyingNetworkAgentProtocolFrameID(frameID.toUInt64(), processID.toUInt64()), loaderId);
}

void ProxyingNetworkAgent::webSocketWillSendHandshakeRequest(IPC::Connection& connection, ProcessIdentifier processID, uint64_t channelID, double timestamp, double walltime, const HTTPHeaderMap& headers)
{
    MESSAGE_CHECK_BASE(processID == WebKit::WebProcessProxy::fromConnection(connection)->coreProcessIdentifier(), connection);
    if (!isEnabled())
        return;

    auto requestObject = Protocol::Network::WebSocketRequest::create()
        .setHeaders(ResourceUtilities::buildObjectForHeaders(headers))
        .release();
    m_frontendDispatcher->webSocketWillSendHandshakeRequest(WebKit::proxyingNetworkAgentProtocolWebSocketRequestID(processID.toUInt64(), channelID), timestamp, walltime, WTF::move(requestObject));
}

void ProxyingNetworkAgent::webSocketHandshakeResponseReceived(IPC::Connection& connection, ProcessIdentifier processID, uint64_t channelID, double timestamp, int statusCode, const String& statusText, const HTTPHeaderMap& headers)
{
    MESSAGE_CHECK_BASE(processID == WebKit::WebProcessProxy::fromConnection(connection)->coreProcessIdentifier(), connection);
    if (!isEnabled())
        return;

    auto responseObject = Protocol::Network::WebSocketResponse::create()
        .setStatus(statusCode)
        .setStatusText(statusText)
        .setHeaders(ResourceUtilities::buildObjectForHeaders(headers))
        .release();
    m_frontendDispatcher->webSocketHandshakeResponseReceived(WebKit::proxyingNetworkAgentProtocolWebSocketRequestID(processID.toUInt64(), channelID), timestamp, WTF::move(responseObject));
}

void ProxyingNetworkAgent::webSocketFrameReceived(IPC::Connection& connection, ProcessIdentifier processID, uint64_t channelID, double timestamp, int opcode, bool mask, const String& payloadData, uint64_t payloadLength)
{
    MESSAGE_CHECK_BASE(processID == WebKit::WebProcessProxy::fromConnection(connection)->coreProcessIdentifier(), connection);
    if (!isEnabled())
        return;

    m_frontendDispatcher->webSocketFrameReceived(WebKit::proxyingNetworkAgentProtocolWebSocketRequestID(processID.toUInt64(), channelID), timestamp, buildObjectForWebSocketFrame(opcode, mask, payloadData, payloadLength));
}

void ProxyingNetworkAgent::webSocketFrameSent(IPC::Connection& connection, ProcessIdentifier processID, uint64_t channelID, double timestamp, int opcode, bool mask, const String& payloadData, uint64_t payloadLength)
{
    MESSAGE_CHECK_BASE(processID == WebKit::WebProcessProxy::fromConnection(connection)->coreProcessIdentifier(), connection);
    if (!isEnabled())
        return;

    m_frontendDispatcher->webSocketFrameSent(WebKit::proxyingNetworkAgentProtocolWebSocketRequestID(processID.toUInt64(), channelID), timestamp, buildObjectForWebSocketFrame(opcode, mask, payloadData, payloadLength));
}

void ProxyingNetworkAgent::webSocketFrameError(IPC::Connection& connection, ProcessIdentifier processID, uint64_t channelID, double timestamp, const String& errorMessage)
{
    MESSAGE_CHECK_BASE(processID == WebKit::WebProcessProxy::fromConnection(connection)->coreProcessIdentifier(), connection);
    if (!isEnabled())
        return;

    m_frontendDispatcher->webSocketFrameError(WebKit::proxyingNetworkAgentProtocolWebSocketRequestID(processID.toUInt64(), channelID), timestamp, errorMessage);
}

void ProxyingNetworkAgent::webSocketClosed(IPC::Connection& connection, ProcessIdentifier processID, uint64_t channelID, double timestamp)
{
    MESSAGE_CHECK_BASE(processID == WebKit::WebProcessProxy::fromConnection(connection)->coreProcessIdentifier(), connection);
    if (!isEnabled())
        return;

    m_frontendDispatcher->webSocketClosed(WebKit::proxyingNetworkAgentProtocolWebSocketRequestID(processID.toUInt64(), channelID), timestamp);
}

void ProxyingNetworkAgent::requestIntercepted(IPC::Connection& connection, ResourceID resourceID, const ResourceRequest& request)
{
    MESSAGE_CHECK_BASE(resourceID.processIdentifier() == WebKit::WebProcessProxy::fromConnection(connection)->coreProcessIdentifier(), connection);

    auto requestId = WebKit::proxyingNetworkAgentRecordInterceptedRequest(m_swiftStateID, resourceID.processIdentifier().toUInt64(), resourceID.object().toUInt64());
    if (requestId.isEmpty()) {
        protect(m_inspectedPage)->resolveNetworkInterception(resourceID, NetworkInterceptOwner::Inspector, NetworkInterceptionPhase::BeforeRequestSent, { });
        return;
    }

    m_frontendDispatcher->requestIntercepted(requestId, ResourceUtilities::buildObjectForResourceRequest(request, { }));
}

void ProxyingNetworkAgent::responseIntercepted(IPC::Connection& connection, ResourceID resourceID, const ResourceResponse& response)
{
    MESSAGE_CHECK_BASE(resourceID.processIdentifier() == WebKit::WebProcessProxy::fromConnection(connection)->coreProcessIdentifier(), connection);

    auto responseObject = buildObjectForResourceResponse(response, std::nullopt);
    if (!responseObject) {
        protect(m_inspectedPage)->resolveNetworkInterception(resourceID, NetworkInterceptOwner::Inspector, NetworkInterceptionPhase::ResponseStarted, { });
        return;
    }

    auto requestId = WebKit::proxyingNetworkAgentRecordInterceptedResponse(m_swiftStateID, resourceID.processIdentifier().toUInt64(), resourceID.object().toUInt64());
    if (requestId.isEmpty()) {
        protect(m_inspectedPage)->resolveNetworkInterception(resourceID, NetworkInterceptOwner::Inspector, NetworkInterceptionPhase::ResponseStarted, { });
        return;
    }

    m_frontendDispatcher->responseIntercepted(requestId, responseObject.releaseNonNull());
}

} // namespace Inspector
