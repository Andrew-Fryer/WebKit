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
#include "ProxyingPageAgent.h"

#include "APIData.h"
#include "FrameInspectorTarget.h"
#include "GPUProcessProxy.h"
#include "HandleMessage.h"
#include "ImageOptions.h"
#include "ProvisionalFrameProxy.h"
#include "ProxyingPageAgentMessages.h"
#include "RemoteSnapshotIdentifier.h"
#include "ValidationProcedures.h"
#include "WebFrameProxy.h"
#include "WebInspectorBackendMessages.h"
#include "WebKit-Swift.h"
#include "WebPageInspectorController.h"
#include "WebPageProxy.h"
#include "WebProcessProxy.h"
#include <JavaScriptCore/InspectorProtocolObjects.h>
#include <WebCore/ImageUtilities.h>
#include <WebCore/SecurityOriginData.h>
#include <WebCore/ShareableBitmap.h>
#include <wtf/Borrow.h>
#include <wtf/Box.h>
#include <wtf/CallbackAggregator.h>
#include <wtf/Function.h>
#include <wtf/JSONValues.h>
#include <wtf/TZoneMallocInlines.h>
#include <wtf/text/Base64.h>

#define EXTRACT_WITH_MESSAGE_CHECK(name, untrusted, ...) \
    EXTRACT_WITH_MESSAGE_CHECK_BASE(connection, name, untrusted, (void)0, __VA_ARGS__)

namespace Inspector {

using namespace WebKit;
using namespace WebCore;

WTF_MAKE_TZONE_ALLOCATED_IMPL(ProxyingPageAgent);

struct ProcessFrames {
    RefPtr<WebProcessProxy> process;
    Vector<FrameIdentifier> frameIDs;
};

static HashMap<ProcessIdentifier, ProcessFrames> collectFramesByProcess(const WebFrameProxy& mainFrame)
{
    HashMap<ProcessIdentifier, ProcessFrames> framesByProcess;
    Function<void(const WebFrameProxy&)> collectFrame = [&](const WebFrameProxy& frame) {
        Ref process = frame.process();
        if (frame.webPageIDInCurrentProcess()) {
            auto& entry = framesByProcess.ensure(process->coreProcessIdentifier(), [&] {
                return ProcessFrames { process.ptr(), { } };
            }).iterator->value;
            entry.frameIDs.append(frame.frameID());
        }
        for (auto& child : frame.childFrames())
            collectFrame(child.get());
    };
    collectFrame(mainFrame);
    return framesByProcess;
}

static std::pair<RefPtr<WebProcessProxy>, std::optional<PageIdentifier>> findProcessAndPage(WebPageProxy& inspectedPage, ProcessIdentifier processIdentifier)
{
    RefPtr<WebProcessProxy> targetProcess;
    std::optional<PageIdentifier> targetPageID;
    inspectedPage.forEachWebContentProcess([&](auto& webProcess, auto pageID) {
        if (webProcess.coreProcessIdentifier() == processIdentifier) {
            targetProcess = &webProcess;
            targetPageID = pageID;
        }
    });
    return { WTF::move(targetProcess), targetPageID };
}

ProxyingPageAgent::ProxyingPageAgent(WebPageAgentContext& context)
    : InspectorAgentBase("Page"_s, context)
    , m_frontendDispatcher(makeUniqueRef<PageFrontendDispatcher>(context.frontendRouter))
    , m_backendDispatcher(PageBackendDispatcher::create(protect(context.backendDispatcher), this))
    , m_inspectedPage(context.inspectedPage)
    , m_swiftStateID(WebKit::createProxyingPageAgentState())
{
}

ProxyingPageAgent::~ProxyingPageAgent()
{
    for (auto& entry : WebKit::destroyProxyingPageAgentState(m_swiftStateID)) {
        if (RefPtr process = pinnedProcess(entry.processID))
            unregisterProcessAndDisableInstrumentation(*process, entry.pageID, ShouldNotifyWebProcess::No, false);
    }
    m_pinnedInstrumentedProcesses.clear();
}

// FIXME: Move IPC/frontend adapters to Swift when Swift can construct IPC::Messages and UniqueRef<FrontendDispatcher> directly.
WebKit::WebProcessProxy* ProxyingPageAgent::pinnedProcess(uint64_t processID) const
{
    auto it = m_pinnedInstrumentedProcesses.find(ObjectIdentifier<ProcessIdentifierType>(processID));
    ASSERT(it != m_pinnedInstrumentedProcesses.end());
    return it != m_pinnedInstrumentedProcesses.end() ? it->value.ptr() : nullptr;
}

void ProxyingPageAgent::clearPinnedProcesses()
{
    m_pinnedInstrumentedProcesses.clear();
}

bool ProxyingPageAgent::isSiteIsolationEnabled() const
{
    return protect(protect(m_inspectedPage.get())->preferences())->siteIsolationEnabled();
}

bool ProxyingPageAgent::hasConnectedFrontends() const
{
    return protect(m_inspectedPage)->inspectorController().hasFrontends();
}

uint64_t ProxyingPageAgent::currentMainFrameProcessID() const
{
    RefPtr mainFrame = protect(m_inspectedPage)->mainFrame();
    if (!mainFrame)
        return 0;
    return protect(mainFrame->process())->coreProcessIdentifier().toUInt64();
}

uint64_t ProxyingPageAgent::hostingProcessIDForFrame(FrameIdentifier frameID) const
{
    if (RefPtr frame = WebFrameProxy::webFrame(frameID))
        return frame->process().coreProcessIdentifier().toUInt64();
    return 0;
}

String ProxyingPageAgent::frameNameForFrame(FrameIdentifier frameID) const
{
    if (RefPtr frame = WebFrameProxy::webFrame(frameID))
        return frame->frameName();
    return { };
}

void ProxyingPageAgent::registerProcessAndEnableInstrumentation(WebProcessProxy& webProcess, uint64_t rawPageID)
{
    auto pageID = ObjectIdentifier<PageIdentifierType>(rawPageID);
    m_pinnedInstrumentedProcesses.ensure(webProcess.coreProcessIdentifier(), [&] {
        return Ref { webProcess };
    });
    webProcess.addMessageReceiver(Messages::ProxyingPageAgent::messageReceiverName(), pageID, *this);
    webProcess.send(Messages::WebInspectorBackend::EnablePageInstrumentation { }, pageID);
}

void ProxyingPageAgent::sendShowPaintRectsToProcess(WebProcessProxy& webProcess, uint64_t rawPageID, bool show)
{
    webProcess.send(Messages::WebInspectorBackend::SetShowPaintRects { show }, ObjectIdentifier<PageIdentifierType>(rawPageID));
}

void ProxyingPageAgent::sendSettingOverrideToProcess(WebProcessProxy& webProcess, uint64_t rawPageID, const String& setting, bool hasValue, bool value)
{
    webProcess.send(Messages::WebInspectorBackend::SetSettingOverride { setting, hasValue ? std::optional<bool>(value) : std::nullopt }, ObjectIdentifier<PageIdentifierType>(rawPageID));
}

void ProxyingPageAgent::sendBootstrapScriptToProcess(WebProcessProxy& webProcess, uint64_t rawPageID, const String& script)
{
    webProcess.send(Messages::WebInspectorBackend::SetBootstrapScript { script }, ObjectIdentifier<PageIdentifierType>(rawPageID));
}

void ProxyingPageAgent::sendSyncStateToProcess(WebProcessProxy& webProcess, uint64_t rawPageID)
{
    m_syncState.sendTo(webProcess, ObjectIdentifier<PageIdentifierType>(rawPageID));
}

void ProxyingPageAgent::unregisterProcessAndDisableInstrumentation(WebProcessProxy& webProcess, uint64_t rawPageID, ShouldNotifyWebProcess shouldNotifyWebProcess, bool shouldUnpinProcess)
{
    auto pageID = ObjectIdentifier<PageIdentifierType>(rawPageID);
    if (shouldNotifyWebProcess == ShouldNotifyWebProcess::Yes)
        webProcess.send(Messages::WebInspectorBackend::DisablePageInstrumentation { }, pageID);
    webProcess.removeMessageReceiver(Messages::ProxyingPageAgent::messageReceiverName(), pageID);
    if (shouldUnpinProcess)
        m_pinnedInstrumentedProcesses.remove(webProcess.coreProcessIdentifier());
}

void ProxyingPageAgent::enableInstrumentationForAllFramesAndProcesses()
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
        if (WebKit::proxyingPageAgentIsProcessPageInstrumented(m_swiftStateID, webProcess.coreProcessIdentifier().toUInt64(), pageID.toUInt64()))
            return;
        Ref protectedWebProcess { webProcess };
        enableInstrumentationForProcess(protectedWebProcess, pageID);
    });
}

void ProxyingPageAgent::sendEmulationOverridesToMainFrameProcess()
{
    RefPtr mainFrame = protect(m_inspectedPage)->mainFrame();
    if (!mainFrame)
        return;
    auto pageID = mainFrame->webPageIDInCurrentProcess();
    if (!pageID)
        return;
    Ref process = mainFrame->process();
    m_syncState.sendTo(process, *pageID);
}

void ProxyingPageAgent::clearSyncState()
{
    m_syncState.clear();
}

bool ProxyingPageAgent::currentEmulatedMediaMatches(const String& media) const
{
    const auto& current = m_syncState.overrides().emulatedMedia;
    return media.isEmpty() ? !current : current == media;
}

void ProxyingPageAgent::setSyncStateEmulatedMedia(const String& media)
{
    m_syncState.setEmulatedMedia(media);
}

void ProxyingPageAgent::sendFrameNavigatedToFrontend(const String& id, const String& loaderId, const String& url, const String& mimeType, const String& securityOrigin, const String& parentId, const String& name)
{
    auto frameObject = Protocol::Page::Frame::create()
        .setId(id)
        .setLoaderId(loaderId)
        .setUrl(url)
        .setMimeType(mimeType)
        .setSecurityOrigin(securityOrigin)
        .release();

    if (!parentId.isEmpty())
        frameObject->setParentId(parentId);
    if (!name.isEmpty())
        frameObject->setName(name);

    m_frontendDispatcher->frameNavigated(WTF::move(frameObject));
}

void ProxyingPageAgent::domContentEventFired(double timestamp)
{
    m_frontendDispatcher->domContentEventFired(timestamp);
}

void ProxyingPageAgent::loadEventFired(double timestamp)
{
    m_frontendDispatcher->loadEventFired(timestamp);
}

void ProxyingPageAgent::sendFrameDetachedToFrontend(const String& frameId)
{
    m_frontendDispatcher->frameDetached(frameId);
}

void ProxyingPageAgent::pageTargetEmulatedMediaChanged(const String& media, ProcessIdentifier relayingProcess)
{
    pageTargetEmulatedMediaChangedImpl(media, relayingProcess);
}

void ProxyingPageAgent::frameNavigated(IPC::Connection& connection, FrameIdentifier frameID, const URL& url, const String& mimeType, IPC::Untrusted<SecurityOriginData>&& untrustedSecurityOrigin, std::optional<FrameIdentifier> parentFrameID, const String& name, const String& loaderId)
{
    EXTRACT_WITH_MESSAGE_CHECK(securityOrigin, untrustedSecurityOrigin, ProcessSpeaksForDomain { connection });
    handleFrameNavigated(frameID, url.string(), mimeType, securityOrigin.toString(), parentFrameID.has_value(), parentFrameID.value_or(frameID), name, loaderId);
}

// FIXME: Move virtual overrides to Swift when Swift can implement C++ virtual methods.
void ProxyingPageAgent::didCreateFrontendAndBackend()
{
    std::ignore = enable();
}

void ProxyingPageAgent::willDestroyFrontendAndBackend(DisconnectReason)
{
    std::ignore = disable();
}

CommandResult<void> ProxyingPageAgent::enable()
{
    enableImpl();
    return { };
}

CommandResult<void> ProxyingPageAgent::disable()
{
    disableImpl();
    return { };
}

Ref<Protocol::Page::FrameResourceTree> ProxyingPageAgent::buildFrameTree(const WebFrameProxy& frame, const String* parentProtocolId, const HashMap<FrameIdentifier, FrameResourceData>& resourcesByFrame) const
{
    auto protocolId = WebKit::proxyingPageAgentProtocolFrameID(frame.frameID().toUInt64(), frame.process().coreProcessIdentifier().toUInt64());

    auto resources = JSON::ArrayOf<Protocol::Page::FrameResource>::create();
    String gatheredLoaderId;
    if (auto it = resourcesByFrame.find(frame.frameID()); it != resourcesByFrame.end()) {
        gatheredLoaderId = it->value.loaderId;
        for (auto& resource : borrow(it->value.resources))
            resources->addItem(ResourceUtilities::buildResourceObject(resource));
    }

    auto info = WebKit::proxyingPageAgentResolveFrameDocumentInfo(m_swiftStateID, frame.frameID().toUInt64(), frame.url().string(), frame.mimeType(), frame.documentSecurityOriginData().toString(), gatheredLoaderId);
    auto frameObject = Protocol::Page::Frame::create()
        .setId(protocolId)
        .setLoaderId(info.loaderId)
        .setUrl(info.url)
        .setMimeType(info.mimeType)
        .setSecurityOrigin(info.securityOrigin)
        .release();

    if (parentProtocolId)
        frameObject->setParentId(*parentProtocolId);
    if (auto name = frame.frameName(); !name.isEmpty())
        frameObject->setName(name);

    auto result = Protocol::Page::FrameResourceTree::create()
        .setFrame(WTF::move(frameObject))
        .setResources(WTF::move(resources))
        .release();

    if (!frame.childFrames().isEmpty()) {
        auto childrenArray = JSON::ArrayOf<Protocol::Page::FrameResourceTree>::create();
        for (auto& child : frame.childFrames())
            childrenArray->addItem(buildFrameTree(child, &protocolId, resourcesByFrame));
        result->setChildFrames(WTF::move(childrenArray));
    }

    return result;
}

void ProxyingPageAgent::getResourceTree(Ref<GetResourceTreeCallback>&& callback)
{
    if (!isEnabled()) {
        callback->sendFailure("Not supported without Site Isolation"_s);
        return;
    }

    Ref inspectedPage = m_inspectedPage.get();
    RefPtr mainFrame = inspectedPage->mainFrame();
    if (!mainFrame) {
        callback->sendFailure("Missing main frame"_s);
        return;
    }

    auto framesByProcess = collectFramesByProcess(*mainFrame);
    auto resourcesByFrame = Box<HashMap<FrameIdentifier, FrameResourceData>>::create();
    Ref aggregator = CallbackAggregator::create([protectedThis = Ref { *this }, callback, resourcesByFrame]() mutable {
        Ref inspectedPage = protectedThis->m_inspectedPage.get();
        RefPtr mainFrame = inspectedPage->mainFrame();
        if (!mainFrame) {
            callback->sendFailure("Missing main frame"_s);
            return;
        }
        callback->sendSuccess(protectedThis->buildFrameTree(*mainFrame, nullptr, *resourcesByFrame));
    });

    for (auto& entry : framesByProcess.values()) {
        Ref process = *entry.process;
        process->sendWithAsyncReply(Messages::WebInspectorBackend::GetFrameResourceData { WTF::move(entry.frameIDs) }, [resourcesByFrame, aggregator](Vector<std::pair<FrameIdentifier, FrameResourceData>>&& items) {
            for (auto& item : borrow(items))
                resourcesByFrame->set(item.first, WTF::move(item.second));
        }, inspectedPage->webPageIDInProcess(process));
    }
}

// FIXME: <https://webkit.org/b/308898> Forward emulation overrides to all WebContent processes.
CommandResult<void> ProxyingPageAgent::reload(std::optional<bool>&&, std::optional<bool>&&)
{
    return { };
}

CommandResult<void> ProxyingPageAgent::overrideUserAgent(const String&)
{
    return { };
}

CommandResult<void> ProxyingPageAgent::overrideSetting(Protocol::Page::Setting setting, std::optional<bool>&& value)
{
    overrideSettingImpl(Protocol::Helpers::getEnumConstantValue(setting), value.has_value(), value.value_or(false));
    return { };
}

CommandResult<void> ProxyingPageAgent::overrideUserPreference(Protocol::Page::UserPreferenceName, std::optional<Protocol::Page::UserPreferenceValue>&&)
{
    return { };
}

CommandResult<Ref<JSON::ArrayOf<Protocol::Page::Cookie>>> ProxyingPageAgent::getCookies()
{
    return makeUnexpected("Page.getCookies is not supported for this target; use Storage.getCookies"_s);
}

CommandResult<void> ProxyingPageAgent::setCookie(Ref<JSON::Object>&&, std::optional<bool>&&)
{
    return makeUnexpected("Page.setCookie is not supported for this target; use Storage.setCookie"_s);
}

CommandResult<void> ProxyingPageAgent::deleteCookie(const String&, const String&)
{
    return makeUnexpected("Page.deleteCookie is not supported for this target; use Storage.deleteCookies"_s);
}

void ProxyingPageAgent::getResourceContent(const Protocol::Network::FrameId& frameId, const String& url, Ref<GetResourceContentCallback>&& callback)
{
    if (!isEnabled()) {
        callback->sendFailure("Not supported without Site Isolation"_s);
        return;
    }

    auto parsed = WebKit::proxyingPageAgentParseFrameID(frameId);
    if (!parsed.valid) {
        callback->sendFailure(parsed.errorString);
        return;
    }

    auto [targetProcess, targetPageID] = findProcessAndPage(m_inspectedPage.get(), ObjectIdentifier<ProcessIdentifierType>(parsed.processID));
    if (!targetProcess || !targetPageID) {
        callback->sendFailure("WebProcess not found for frameId"_s);
        return;
    }

    targetProcess->sendWithAsyncReply(
        Messages::WebInspectorBackend::GetFrameResourceContent { FrameIdentifier(parsed.objectID), url },
        [callback = WTF::move(callback)](String content, bool base64Encoded, String errorString) mutable {
            if (!errorString.isEmpty())
                callback->sendFailure(errorString);
            else
                callback->sendSuccess(content, base64Encoded);
        },
        *targetPageID);
}

CommandResult<void> ProxyingPageAgent::setBootstrapScript(const String& source)
{
    setBootstrapScriptImpl(source);
    return { };
}

void ProxyingPageAgent::searchInResource(const Protocol::Network::FrameId& frameId, const String& url, const String& query, std::optional<bool>&& caseSensitive, std::optional<bool>&& isRegex, const Protocol::Network::RequestId& requestId, Ref<SearchInResourceCallback>&& callback)
{
    if (!isEnabled()) {
        callback->sendFailure("Not supported without Site Isolation"_s);
        return;
    }

    bool sensitive = caseSensitive && *caseSensitive;
    bool regex = isRegex && *isRegex;

    auto convertMatchesAndForward = [callback = callback.copyRef()](Vector<Inspector::SearchMatch>&& matches, String errorString) mutable {
        if (!errorString.isEmpty()) {
            callback->sendFailure(errorString);
            return;
        }
        auto array = JSON::ArrayOf<Protocol::GenericTypes::SearchMatch>::create();
        for (auto& match : borrow(matches)) {
            array->addItem(Protocol::GenericTypes::SearchMatch::create()
                .setLineNumber(match.lineNumber)
                .setLineContent(match.lineContent)
                .release());
        }
        callback->sendSuccess(WTF::move(array));
    };

    Ref inspectedPage = m_inspectedPage.get();

    if (!requestId.isEmpty()) {
        auto parsed = WebKit::proxyingPageAgentParseRequestID(requestId);
        if (!parsed.valid) {
            callback->sendFailure(parsed.errorString);
            return;
        }
        auto [targetProcess, targetPageID] = findProcessAndPage(inspectedPage, ObjectIdentifier<ProcessIdentifierType>(parsed.processID));
        if (!targetProcess || !targetPageID) {
            callback->sendFailure("WebProcess not found for requestId"_s);
            return;
        }
        targetProcess->sendWithAsyncReply(Messages::WebInspectorBackend::SearchInRequest { WebCore::ResourceLoaderIdentifier(parsed.objectID), query, sensitive, regex }, WTF::move(convertMatchesAndForward), *targetPageID);
        return;
    }

    auto parsedFrame = WebKit::proxyingPageAgentParseFrameID(frameId);
    if (!parsedFrame.valid) {
        callback->sendFailure(parsedFrame.errorString);
        return;
    }
    auto [targetProcess, targetPageID] = findProcessAndPage(inspectedPage, ObjectIdentifier<ProcessIdentifierType>(parsedFrame.processID));
    if (!targetProcess || !targetPageID) {
        callback->sendFailure("WebProcess not found for frameId"_s);
        return;
    }
    targetProcess->sendWithAsyncReply(Messages::WebInspectorBackend::SearchInFrameResource { FrameIdentifier(parsedFrame.objectID), url, query, sensitive, regex }, WTF::move(convertMatchesAndForward), *targetPageID);
}

void ProxyingPageAgent::searchInResources(const String& text, std::optional<bool>&& caseSensitive, std::optional<bool>&& isRegex, Ref<SearchInResourcesCallback>&& callback)
{
    if (!isEnabled()) {
        callback->sendFailure("Not supported without Site Isolation"_s);
        return;
    }

    Ref inspectedPage = m_inspectedPage.get();
    RefPtr mainFrame = inspectedPage->mainFrame();
    if (!mainFrame) {
        callback->sendFailure("Missing main frame"_s);
        return;
    }

    bool sensitive = caseSensitive && *caseSensitive;
    bool regex = isRegex && *isRegex;

    auto framesByProcess = collectFramesByProcess(*mainFrame);
    auto resultsByProcess = Box<HashMap<ProcessIdentifier, Vector<Inspector::SearchResult>>>::create();
    Ref aggregator = CallbackAggregator::create([callback, resultsByProcess]() mutable {
        auto array = JSON::ArrayOf<Protocol::Page::SearchResult>::create();
        for (auto& [processID, results] : *resultsByProcess) {
            for (auto& r : borrow(results)) {
                if (!r.frameID)
                    continue;
                auto item = Protocol::Page::SearchResult::create()
                    .setUrl(r.url)
                    .setFrameId(WebKit::proxyingPageAgentProtocolFrameID(r.frameID->toUInt64(), processID.toUInt64()))
                    .setMatchesCount(r.matchesCount)
                    .release();
                if (r.resourceID)
                    item->setRequestId(WebKit::proxyingPageAgentProtocolRequestID(processID.toUInt64(), r.resourceID->toUInt64()));
                array->addItem(WTF::move(item));
            }
        }
        callback->sendSuccess(WTF::move(array));
    });

    for (auto& entry : framesByProcess.values()) {
        Ref process = *entry.process;
        auto processID = process->coreProcessIdentifier();
        process->sendWithAsyncReply(
            Messages::WebInspectorBackend::SearchInFramesAndRequests { WTF::move(entry.frameIDs), text, sensitive, regex },
            [resultsByProcess, aggregator, processID](Vector<Inspector::SearchResult>&& results) {
                resultsByProcess->set(processID, WTF::move(results));
            },
            inspectedPage->webPageIDInProcess(process));
    }
}

#if !PLATFORM(IOS_FAMILY)
CommandResult<void> ProxyingPageAgent::setShowRulers(bool)
{
    return { };
}
#endif

CommandResult<void> ProxyingPageAgent::setShowPaintRects(bool show)
{
    setShowPaintRectsImpl(show);
    return { };
}

CommandResult<void> ProxyingPageAgent::setEmulatedMedia(const String& media)
{
    if (auto error = setEmulatedMediaImpl(media); !error.isEmpty())
        return makeUnexpected(error);
    return { };
}

#if PLATFORM(COCOA)
static RefPtr<WebFrameProxy> frameForFrameTarget(WebFrameProxy& mainFrame, const String& targetId)
{
    for (RefPtr frame = &mainFrame; frame; frame = frame->traverseNext(&mainFrame)) {
        if (FrameInspectorTarget::toTargetID(frame->frameID(), frame->process().coreProcessIdentifier()) == targetId)
            return frame;
    }
    return nullptr;
}
#endif

void ProxyingPageAgent::snapshotNode(Protocol::DOM::NodeId nodeId, const String& targetId, Ref<SnapshotNodeCallback>&& callback)
{
#if PLATFORM(COCOA)
    Ref inspectedPage = m_inspectedPage;
    RefPtr mainFrame = inspectedPage->mainFrame();
    if (!mainFrame) {
        callback->sendFailure("Missing main frame"_s);
        return;
    }

    std::optional<FrameIdentifier> targetFrameID;
    RefPtr rootFrame = mainFrame;
    if (!targetId.isEmpty()) {
        rootFrame = frameForFrameTarget(*mainFrame, targetId);
        if (!rootFrame) {
            callback->sendFailure("Missing frame target for given targetId"_s);
            return;
        }
        targetFrameID = rootFrame->frameID();
    }

    Ref process = rootFrame->process();
    auto pageID = inspectedPage->webPageIDInProcess(process);

#if ENABLE(GPU_PROCESS)
    if (inspectedPage->shouldUseRemoteSnapshotting(rootFrame.get())) {
        struct RemoteSnapshotResult {
            String dataURL;
            String errorString;
        };
        auto result = Box<RemoteSnapshotResult>::create();
        Ref aggregator = CallbackAggregator::create([callback = WTF::move(callback), result] {
            if (!result->dataURL.isEmpty()) {
                callback->sendSuccess(result->dataURL);
                return;
            }
            callback->sendFailure(result->errorString.isEmpty() ? "Could not capture snapshot"_s : result->errorString);
        });

        auto snapshotIdentifier = generateRemoteSnapshotIdentifier();
        Ref gpuProcess = GPUProcessProxy::getOrCreate();
        gpuProcess->sinkCompletedSnapshotToBitmap(snapshotIdentifier, rootFrame->frameID(), [result, aggregator](std::optional<ShareableBitmap::Handle>&& handle) {
            if (!handle)
                return;
            if (RefPtr bitmap = ShareableBitmap::create(WTF::move(*handle), SharedMemory::Protection::ReadOnly)) {
                if (RetainPtr image = bitmap->createPlatformImage(DontCopyBackingStore))
                    result->dataURL = encodeDataURL(image.get(), "image/png"_s);
            }
        });
        process->sendWithAsyncReply(Messages::WebInspectorBackend::SnapshotNodeToRemoteSnapshot { targetFrameID, nodeId, snapshotIdentifier }, [result, aggregator, releaseSnapshotIfRootFails = gpuProcess->releaseSnapshotIfRootFails(snapshotIdentifier)](std::expected<void, String>&& rootResult) mutable {
            if (!rootResult)
                result->errorString = rootResult.error();
            releaseSnapshotIfRootFails(rootResult.has_value());
        }, pageID);
        return;
    }
#endif

    process->sendWithAsyncReply(Messages::WebInspectorBackend::SnapshotNode { targetFrameID, nodeId }, [callback = WTF::move(callback)](std::expected<String, String>&& result) {
        if (!result) {
            callback->sendFailure(result.error().isEmpty() ? "Could not capture snapshot"_s : result.error());
            return;
        }
        callback->sendSuccess(WTF::move(*result));
    }, pageID);
#else
    UNUSED_PARAM(nodeId);
    UNUSED_PARAM(targetId);
    callback->sendFailure("Not yet implemented under Site Isolation"_s);
#endif
}

void ProxyingPageAgent::snapshotRect(int x, int y, int width, int height, Protocol::Page::CoordinateSystem coordinateSystem, Ref<SnapshotRectCallback>&& callback)
{
#if PLATFORM(COCOA)
    SnapshotOptions options;
    if (coordinateSystem == Protocol::Page::CoordinateSystem::Viewport)
        options.add(SnapshotOption::InViewCoordinates);

    protect(m_inspectedPage.get())->takeSnapshot({ x, y, width, height }, { }, options, [callback = WTF::move(callback)](CGImageRef image) {
        if (!image) {
            callback->sendFailure("Could not capture snapshot"_s);
            return;
        }
        callback->sendSuccess(encodeDataURL(image, "image/png"_s));
    });
#else
    UNUSED_PARAM(x);
    UNUSED_PARAM(y);
    UNUSED_PARAM(width);
    UNUSED_PARAM(height);
    UNUSED_PARAM(coordinateSystem);
    callback->sendFailure("Not yet implemented under Site Isolation"_s);
#endif
}

#if ENABLE(WEB_ARCHIVE) && USE(CF)
void ProxyingPageAgent::archive(Ref<ArchiveCallback>&& callback)
{
    protect(m_inspectedPage.get())->getWebArchiveData([callback = WTF::move(callback)](API::Data* data) {
        if (!data) {
            callback->sendFailure("Could not create web archive"_s);
            return;
        }
        callback->sendSuccess(base64EncodeToString(data->span()));
    });
}
#endif

#if !PLATFORM(COCOA)
CommandResult<void> ProxyingPageAgent::setScreenSizeOverride(std::optional<int>&&, std::optional<int>&&)
{
    return { };
}
#endif

} // namespace Inspector

#undef EXTRACT_WITH_MESSAGE_CHECK
