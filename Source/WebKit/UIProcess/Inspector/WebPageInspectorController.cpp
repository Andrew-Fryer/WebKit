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

#include "config.h"
#include "WebPageInspectorController.h"

#include "APIUIClient.h"
#include "BrowsingContextGroup.h"
#include "FrameInspectorTargetProxy.h"
#include "ImageOptions.h"
#include "InspectorBrowserAgent.h"
#include "InspectorStorageAgent.h"
#include "PageInspectorTargetProxy.h"
#include "ProvisionalFrameProxy.h"
#include "ProvisionalPageProxy.h"
#include "ProxyingNetworkAgent.h"
#include "ProxyingPageAgent.h"
#include "WebFrameProxy.h"
#include "WebKit-Swift.h"
#include "WebPageInspectorAgentBase.h"
#include "WebPageMessages.h"
#include "WebPageProxy.h"
#include "WebProcessProxy.h"
#include "WebsiteDataStore.h"
#include <JavaScriptCore/InspectorAgentBase.h>
#include <JavaScriptCore/InspectorBackendDispatcher.h>
#include <JavaScriptCore/InspectorBackendDispatchers.h>
#include <JavaScriptCore/InspectorFrontendRouter.h>
#include <JavaScriptCore/InspectorProtocolObjects.h>
#include <JavaScriptCore/InspectorTargetAgent.h>
#include <WebCore/ImageUtilities.h>
#include <wtf/Assertions.h>
#include <wtf/CheckedPtr.h>
#include <wtf/HashMap.h>
#include <wtf/RefPtr.h>
#include <wtf/RunLoop.h>
#include <wtf/TZoneMallocInlines.h>
#include <wtf/TypeCasts.h>
#include <wtf/Vector.h>

namespace WebKit {

using namespace Inspector;

// FIXME: Move WebPageInspectorControllerSupport helpers to Swift when @cxx @implementation supports C++ value types and unique_ptr target maps.
unsigned WebPageInspectorControllerSupport::query(WebPageProxy& page, uint8_t kind)
{
    auto& controller = page.inspectorController();
    switch (kind) {
    case 0: return controller.m_frontendRouter->hasLocalFrontend();
    case 1: return controller.m_frontendRouter->hasFrontends();
    case 2: return controller.m_frontendRouter->frontendCount();
    case 3: return static_cast<bool>(controller.m_targetAgent);
    case 4: return protect(page.preferences())->siteIsolationEnabled();
    default: return static_cast<bool>(controller.m_timelineScreenshotCompletionHandler);
    }
}

void WebPageInspectorControllerSupport::runAction(WebPageProxy& page, uint8_t kind, bool flag)
{
    auto& controller = page.inspectorController();
    if (!kind) {
        auto webPageContext = controller.webPageAgentContext();
        controller.m_agents.append(makeUniqueRef<InspectorBrowserAgent>(webPageContext));
        controller.m_agents.append(makeUniqueRef<InspectorStorageAgent>(webPageContext));
        if (flag) {
            lazyInitialize(controller.m_networkAgent, Inspector::ProxyingNetworkAgent::create(webPageContext));
            lazyInitialize(controller.m_pageAgent, Inspector::ProxyingPageAgent::create(webPageContext));
        }
        return;
    }
    if (kind == 1) {
        controller.m_agents.didCreateFrontendAndBackend();
        if (controller.m_networkAgent)
            controller.m_networkAgent->didCreateFrontendAndBackend();
        if (controller.m_pageAgent)
            controller.m_pageAgent->didCreateFrontendAndBackend();
        return;
    }
    if (kind == 2) {
        auto reason = flag ? DisconnectReason::InspectorDestroyed : DisconnectReason::InspectedTargetDestroyed;
        controller.m_agents.willDestroyFrontendAndBackend(reason);
        if (controller.m_networkAgent)
            controller.m_networkAgent->willDestroyFrontendAndBackend(reason);
        if (controller.m_pageAgent)
            controller.m_pageAgent->willDestroyFrontendAndBackend(reason);
        return;
    }
    if (kind == 3)
        return controller.m_frontendRouter->disconnectAllFrontends();
    if (kind == 4)
        return controller.m_agents.discardValues();
    if (kind == 5) {
#if ENABLE(REMOTE_INSPECTOR)
        page.remoteInspectorInformationDidChange();
#endif
        return;
    }
    controller.finishTimelineScreenshot();
}

bool WebPageInspectorControllerSupport::targetOp(WebPageProxy& page, uint8_t kind, const String& targetID)
{
    auto& controller = page.inspectorController();
    auto& targets = controller.m_targets;
    if (!kind)
        return std::remove_reference_t<decltype(targets)>::isValidKey(targetID) && targets.contains(targetID);
    if (kind == 1) {
        CheckedPtr target = targets.get(targetID);
        ASSERT(target);
        return target->isPaused();
    }
    if (kind == 2) {
        if (CheckedPtr target = targets.get(targetID); target && target->isPaused())
            target->resume();
    } else if (kind == 3) {
        if (CheckedPtr target = targets.get(targetID))
            target->disconnect();
    } else if (kind == 4)
        controller.addTarget(PageInspectorTargetProxy::create(page, targetID, Inspector::InspectorTargetType::Page));
    else if (kind == 5)
        controller.removeTarget(targetID);
    else if (kind == 6) {
        if (auto oldTarget = targets.take(targetID))
            protect(controller.m_targetAgent)->targetDestroyed(protect(*oldTarget));
    } else
        targets.remove(targetID);
    return false;
}

void WebPageInspectorControllerSupport::notifyTargetAgentDebuggerPauseSessionChanged(WebPageProxy& page, const String& sessionID, bool isPaused, const StringVector& stoppingTargetIDs)
{
    if (CheckedPtr targetAgent = page.inspectorController().m_targetAgent)
        targetAgent->debuggerPauseSessionChanged(sessionID, isPaused, stoppingTargetIDs);
}

void WebPageInspectorControllerSupport::sendTargetMessageToFrontend(WebPageProxy& page, const String& targetID, const String& message)
{
    protect(page.inspectorController().m_targetAgent)->sendMessageFromTargetToFrontend(targetID, message);
}

void WebPageInspectorControllerSupport::addProvisionalPageTarget(WebPageProxy& page, ProvisionalPageProxy& provisionalPage, const String& targetID)
{
    page.inspectorController().addTarget(PageInspectorTargetProxy::create(provisionalPage, targetID, Inspector::InspectorTargetType::Page));
}

Ref<WebProcessProxy> WebPageInspectorControllerSupport::frameProcess(WebFrameProxy& frame)
{
    return frame.process();
}

void WebPageInspectorControllerSupport::addFrameTarget(WebPageProxy& page, WebCore::FrameIdentifier frameID, WebProcessProxy& process, bool isProvisional)
{
    page.inspectorController().addTarget(makeUnique<FrameInspectorTargetProxy>(frameID, process, isProvisional));
}

bool WebPageInspectorControllerSupport::commitTarget(WebPageProxy& page, const String& oldTargetID, const String& newTargetID, bool requireProvisional)
{
    auto& controller = page.inspectorController();
    CheckedPtr target = controller.m_targets.get(newTargetID);
    if (!target)
        return false;
    if (requireProvisional)
        ASSERT(target->isProvisional());
    target->didCommitProvisionalTarget();
    protect(controller.m_targetAgent)->didCommitProvisionalTarget(oldTargetID, newTargetID);
    return true;
}

WebPageInspectorControllerSupport::StringVector WebPageInspectorControllerSupport::targetIDs(WebPageProxy& page, bool filterByProcess, WebCore::ProcessIdentifier processID)
{
    StringVector result;
    for (auto& [targetID, target] : page.inspectorController().m_targets) {
        if (!filterByProcess) {
            result.append(targetID);
            continue;
        }
        if (CheckedPtr frameTarget = dynamicDowncast<FrameInspectorTargetProxy>(*target); frameTarget && frameTarget->processID() == processID)
            result.append(targetID);
    }
    return result;
}

void WebPageInspectorControllerSupport::disconnectAndNotifyTargetDestroyed(WebPageProxy& page, const String& targetID, bool hasFrontends, bool isOldPageTarget, WebProcessProxy* oldProcess, WebCore::PageIdentifier oldWebPageID, bool shouldNotifyWebProcess)
{
    auto& controller = page.inspectorController();
    CheckedPtr target = controller.m_targets.get(targetID);
    if (!target)
        return;
    if (hasFrontends) {
        if (isOldPageTarget) {
            if (oldProcess && shouldNotifyWebProcess)
                oldProcess->send(Messages::WebPage::DisconnectInspector(), oldWebPageID);
        } else
            target->disconnect();
    }
    protect(controller.m_targetAgent)->targetDestroyed(*target);
}

void WebPageInspectorControllerSupport::setProcessInstrumentation(WebPageProxy& page, WebProcessProxy& process, WebCore::PageIdentifier pageID, bool enable, bool shouldNotifyWebProcess)
{
    auto& controller = page.inspectorController();
    auto notify = shouldNotifyWebProcess ? ShouldNotifyWebProcess::Yes : ShouldNotifyWebProcess::No;
    if (auto& agent = controller.m_networkAgent; agent && agent->isEnabled())
        enable ? agent->enableInstrumentationForProcess(process, pageID) : agent->disableInstrumentationForProcess(process, pageID, notify);
    if (auto& agent = controller.m_pageAgent; agent && agent->isEnabled())
        enable ? agent->enableInstrumentationForProcess(process, pageID) : agent->disableInstrumentationForProcess(process, pageID, notify);
}

void WebPageInspectorControllerSupport::notifyPageAgentFrame(WebPageProxy& page, uint8_t kind, WebCore::FrameIdentifier frameID, WebCore::ProcessIdentifier processID)
{
    auto& pageAgent = page.inspectorController().m_pageAgent;
    if (!pageAgent || !pageAgent->isEnabled())
        return;
    if (!kind)
        return pageAgent->frameDestroyed(frameID);
    kind == 1 ? pageAgent->provisionalFrameDiscarded(frameID, processID) : pageAgent->frameSwappedOutOfProcess(frameID, processID);
}

WTF_MAKE_TZONE_ALLOCATED_IMPL(WebPageInspectorController);

// FIXME: Move WebPageInspectorController methods to Swift when @cxx @implementation supports C++ value types.
WebPageInspectorController::WebPageInspectorController(WebPageProxy& inspectedPage)
    : m_frontendRouter(FrontendRouter::create())
    , m_backendDispatcher(BackendDispatcher::create(m_frontendRouter.copyRef()))
    , m_inspectedPage(inspectedPage)
    , m_swiftState(WTF::makeUniqueWithoutFastMallocCheck<WebPageInspectorControllerSwiftState>(WebPageInspectorControllerSwiftState::init(&inspectedPage)))
{
    auto targetAgent = makeUniqueRef<InspectorTargetAgent>(m_frontendRouter, m_backendDispatcher);
    m_targetAgent = targetAgent.ptr();
    m_agents.append(WTF::move(targetAgent));
}

WebPageInspectorController::~WebPageInspectorController()
{
    finishTimelineScreenshot();
}

void WebPageInspectorController::init()
{
    m_swiftState->initController();
}

void WebPageInspectorController::pageClosed()
{
    m_swiftState->pageClosed();
}

bool WebPageInspectorController::hasLocalFrontend() const
{
    return m_frontendRouter->hasLocalFrontend();
}

bool WebPageInspectorController::hasFrontends() const
{
    return m_frontendRouter->hasFrontends();
}

void WebPageInspectorController::disconnectAllFrontends()
{
    m_swiftState->disconnectAllFrontends();
}

void WebPageInspectorController::dispatchMessageFromFrontend(const String& message)
{
    m_backendDispatcher->dispatch(message);
}

void WebPageInspectorController::sendMessageToInspectorFrontend(const String& targetId, const String& message)
{
    m_swiftState->sendMessageToInspectorFrontend(targetId, message);
}

void WebPageInspectorController::frameDidPauseForDebugger(WebProcessProxy& process, WebCore::FrameIdentifier frameID)
{
    m_swiftState->frameDidPauseForDebugger(&process, frameID);
}

void WebPageInspectorController::frameDidContinueForDebugger(WebProcessProxy& process, WebCore::FrameIdentifier frameID)
{
    m_swiftState->frameDidContinueForDebugger(&process, frameID);
}

void WebPageInspectorController::browsingContextGroupPageWasAddedToProcess(WebProcessProxy& process, WebCore::PageIdentifier pageID)
{
    m_swiftState->browsingContextGroupPageWasAddedToProcess(&process, pageID);
}

void WebPageInspectorController::frameDidChangeProcess(WebCore::FrameIdentifier frameID, WebCore::ProcessIdentifier newProcessID)
{
    m_swiftState->frameDidChangeProcess(frameID, newProcessID);
}

void WebPageInspectorController::mainFrameDidStartProvisionalLoad()
{
    m_swiftState->mainFrameDidStartProvisionalLoad();
}

void WebPageInspectorController::mainFrameDidCommitLoad()
{
    m_swiftState->mainFrameDidCommitLoad();
}

void WebPageInspectorController::mainFrameProvisionalLoadDidEnd(ProvisionalLoadIsReplaced isReplaced)
{
    m_swiftState->mainFrameProvisionalLoadDidEnd(isReplaced == ProvisionalLoadIsReplaced::Yes);
}

bool WebPageInspectorController::isMainFrameNavigating() const
{
    return m_swiftState->isMainFrameNavigating();
}

void WebPageInspectorController::processDidTerminate(WebProcessProxy& process)
{
    m_swiftState->processDidTerminate(&process);
}

void WebPageInspectorController::didCreateFrame(WebFrameProxy& frame)
{
    m_swiftState->didCreateFrame(&frame);
}

void WebPageInspectorController::timelineRecordingChanged(bool active)
{
    m_swiftState->timelineRecordingChanged(active);
}

void WebPageInspectorController::sendTimelineScreenshotRecord(double timestamp, const String& imageData)
{
    m_swiftState->sendTimelineScreenshotRecord(timestamp, imageData);
}

void WebPageInspectorController::disconnectFrameTargetForTesting(WebCore::FrameIdentifier frameID)
{
    m_swiftState->disconnectFrameTargetForTesting(frameID);
}

void WebPageInspectorController::connectFrontend(Inspector::FrontendChannel& frontendChannel, bool, bool)
{
    bool connectingFirstFrontend = m_swiftState->willConnectFrontend();
    m_frontendRouter->connectFrontend(frontendChannel);
    m_swiftState->didConnectFrontend(connectingFirstFrontend);
}

void WebPageInspectorController::disconnectFrontend(FrontendChannel& frontendChannel)
{
    m_frontendRouter->disconnectFrontend(frontendChannel);
    m_swiftState->didDisconnectFrontend();
}

#if ENABLE(REMOTE_INSPECTOR)
void WebPageInspectorController::setIndicating(bool indicating)
{
    Ref inspectedPage = m_inspectedPage.get();
#if !PLATFORM(IOS_FAMILY)
    inspectedPage->setIndicating(indicating);
#else
    if (indicating)
        inspectedPage->showInspectorIndication();
    else
        inspectedPage->hideInspectorIndication();
#endif
}
#endif

void WebPageInspectorController::debuggerPauseSessionDidChange(WebCore::DebuggerPauseSessionIdentifier sessionID, bool isPaused, const Vector<String>& stoppingTargetIDs)
{
    m_swiftState->debuggerPauseSessionDidChange(sessionID, isPaused, stoppingTargetIDs);
}

bool WebPageInspectorController::shouldPauseLoadingForPage(const ProvisionalPageProxy& provisionalPage) const
{
    return m_swiftState->shouldPauseLoadingForPage(provisionalPage.webPageID(), protect(provisionalPage.mainFrame())->frameID(), provisionalPage.process().coreProcessIdentifier());
}

void WebPageInspectorController::setContinueLoadingCallbackForPage(const ProvisionalPageProxy& provisionalPage, WTF::Function<void()>&& callback)
{
    auto targetID = m_swiftState->targetIDForProvisionalPage(provisionalPage.webPageID(), protect(provisionalPage.mainFrame())->frameID(), provisionalPage.process().coreProcessIdentifier());
    CheckedPtr target = m_targets.get(targetID);
    ASSERT(target);
    target->setResumeCallback(WTF::move(callback));
}

bool WebPageInspectorController::shouldPauseLoadingForFrame(const ProvisionalFrameProxy& provisionalFrame) const
{
    return m_swiftState->shouldPauseLoadingForFrame(provisionalFrame.frame().frameID(), provisionalFrame.process().coreProcessIdentifier());
}

void WebPageInspectorController::setContinueLoadingCallbackForFrame(const ProvisionalFrameProxy& provisionalFrame, WTF::Function<void()>&& callback)
{
    auto targetID = m_swiftState->targetIDForProvisionalFrame(provisionalFrame.frame().frameID(), provisionalFrame.process().coreProcessIdentifier());
    CheckedPtr target = m_targets.get(targetID);
    ASSERT(target);
    target->setResumeCallback(WTF::move(callback));
}

void WebPageInspectorController::didCreateProvisionalPage(ProvisionalPageProxy& provisionalPage, WebCore::FrameIdentifier mainFrameID, WebProcessProxy& mainFrameProcess)
{
    m_swiftState->didCreateProvisionalPage(&provisionalPage, mainFrameID, &mainFrameProcess);
}

void WebPageInspectorController::willDestroyProvisionalPage(const ProvisionalPageProxy& provisionalPage, WebCore::FrameIdentifier mainFrameID, WebCore::ProcessIdentifier mainFrameProcessID)
{
    m_swiftState->willDestroyProvisionalPage(provisionalPage.webPageID(), mainFrameID, mainFrameProcessID);
}

void WebPageInspectorController::didCommitProvisionalPage(std::optional<WebCore::FrameIdentifier> oldMainFrameID, WebCore::ProcessIdentifier oldProcessID, WebCore::PageIdentifier oldWebPageID, WebCore::PageIdentifier newWebPageID, ShouldNotifyWebProcess shouldNotifyWebProcess)
{
    m_swiftState->didCommitProvisionalPage(oldMainFrameID.has_value(), oldMainFrameID.value_or(HashTraits<WebCore::FrameIdentifier>::emptyValue()), oldProcessID, oldWebPageID, newWebPageID, shouldNotifyWebProcess == ShouldNotifyWebProcess::Yes);
}

void WebPageInspectorController::pageWasAddedToProcess(BrowsingContextGroup& group, WebProcessProxy& process, WebCore::PageIdentifier pageID)
{
    group.forEachPage([&](WebPageProxy& page) {
        page.inspectorController().browsingContextGroupPageWasAddedToProcess(process, pageID);
    });
}

void WebPageInspectorController::willDestroyFrame(const WebFrameProxy& frame)
{
    auto pageID = frame.webPageIDInCurrentProcess();
    m_swiftState->willDestroyFrame(frame.frameID(), protect(frame.process()).ptr(), pageID.has_value(), pageID.value_or(HashTraits<WebCore::PageIdentifier>::emptyValue()));
}

void WebPageInspectorController::didCreateProvisionalFrame(ProvisionalFrameProxy& provisionalFrame)
{
    m_swiftState->didCreateProvisionalFrame(protect(provisionalFrame.frame())->frameID(), protect(provisionalFrame.process()).ptr());
}

void WebPageInspectorController::willDestroyProvisionalFrame(const ProvisionalFrameProxy& provisionalFrame)
{
    m_swiftState->willDestroyProvisionalFrame(protect(provisionalFrame.frame())->frameID(), protect(provisionalFrame.process()).ptr());
}

void WebPageInspectorController::didCommitProvisionalFrame(WebFrameProxy& frame, WebCore::ProcessIdentifier oldProcessID, std::optional<WebCore::PageIdentifier> oldPageID, WebCore::ProcessIdentifier newProcessID)
{
    m_swiftState->didCommitProvisionalFrame(frame.frameID(), oldProcessID, oldPageID.has_value(), oldPageID.value_or(HashTraits<WebCore::PageIdentifier>::emptyValue()), newProcessID);
}

InspectorBrowserAgent* WebPageInspectorController::enabledBrowserAgent() const
{
    return m_enabledBrowserAgent.get();
}

bool WebPageInspectorController::isNetworkInstrumentationEnabled() const
{
    return m_networkAgent && m_networkAgent->isEnabled();
}

bool WebPageInspectorController::isPageInstrumentationEnabled() const
{
    return m_pageAgent && m_pageAgent->isEnabled();
}

Inspector::EmulationOverrides WebPageInspectorController::emulationOverrides() const
{
    return m_pageAgent ? m_pageAgent->emulationOverrides() : Inspector::EmulationOverrides { };
}

WebPageAgentContext WebPageInspectorController::webPageAgentContext()
{
    return { m_frontendRouter, m_backendDispatcher, m_inspectedPage };
}

void WebPageInspectorController::addTarget(std::unique_ptr<InspectorTargetProxy>&& target)
{
    protect(m_targetAgent)->targetCreated(*target);
    m_targets.set(target->identifier(), WTF::move(target));
}

void WebPageInspectorController::removeTarget(const String& targetId)
{
    auto it = m_targets.find(targetId);
    if (it == m_targets.end())
        return;
    protect(m_targetAgent)->targetDestroyed(CheckedRef { *it->value });
    m_targets.remove(it);
}

void WebPageInspectorController::setShowPaintRects(bool show)
{
    if (m_pageAgent)
        std::ignore = m_pageAgent->setShowPaintRects(show);
}

void WebPageInspectorController::takeTimelineScreenshot(const WebCore::IntRect& requestedRect, double timestamp, CompletionHandler<void()>&& completionHandler)
{
    if (!m_swiftState->canStartTimelineScreenshot()) {
        completionHandler();
        return;
    }

#if PLATFORM(COCOA)
    Ref inspectedPage = m_inspectedPage;
    double contentScale = inspectedPage->pageScaleFactor() * inspectedPage->viewScaleFactor();
    contentScale = contentScale > 0 ? std::clamp(contentScale, 0.1, 1.0) : 1;
    auto rect = requestedRect;
    rect.setSize(rect.size().shrunkTo(expandedIntSize(WebCore::FloatSize { inspectedPage->viewSize() }.scaled(1 / contentScale))));

    m_timelineScreenshotCompletionHandler = WTF::move(completionHandler);
    auto screenshotID = ++m_timelineScreenshotID;

    RunLoop::mainSingleton().dispatchAfter(3_s, [weakPage = WeakPtr { inspectedPage }, screenshotID] {
        if (RefPtr page = weakPage; page && page->inspectorController().m_timelineScreenshotID == screenshotID)
            page->inspectorController().finishTimelineScreenshot();
    });

    inspectedPage->takeSnapshot(rect, { }, { }, [weakPage = WeakPtr { inspectedPage }, screenshotID, timestamp](CGImageRef image) {
        RefPtr page = weakPage;
        if (!page)
            return;
        auto& controller = page->inspectorController();
        if (controller.m_timelineScreenshotID != screenshotID || !controller.m_timelineScreenshotCompletionHandler)
            return;
        if (image)
            controller.sendTimelineScreenshotRecord(timestamp, WebCore::encodeDataURL(image, "image/png"_s));
        controller.finishTimelineScreenshot();
    });
#else
    ASSERT_NOT_REACHED();
    UNUSED_PARAM(requestedRect);
    UNUSED_PARAM(timestamp);
    completionHandler();
#endif
}

void WebPageInspectorController::finishTimelineScreenshot()
{
    if (auto completionHandler = std::exchange(m_timelineScreenshotCompletionHandler, { }))
        completionHandler();
}

void WebPageInspectorController::pageTargetEmulatedMediaChanged(const String& media, WebCore::ProcessIdentifier relayingProcess)
{
    if (m_pageAgent)
        m_pageAgent->pageTargetEmulatedMediaChanged(media, relayingProcess);
}

void WebPageInspectorController::setEnabledBrowserAgent(InspectorBrowserAgent* agent)
{
    if (m_enabledBrowserAgent == agent)
        return;
    m_enabledBrowserAgent = agent;
    Ref inspectedPage = m_inspectedPage.get();
    if (m_enabledBrowserAgent)
        inspectedPage->uiClient().didEnableInspectorBrowserDomain(inspectedPage);
    else
        inspectedPage->uiClient().didDisableInspectorBrowserDomain(inspectedPage);
}

void WebPageInspectorController::browserExtensionsEnabled(HashMap<String, String>&& extensionIDToName)
{
    if (CheckedPtr enabledBrowserAgent = m_enabledBrowserAgent)
        enabledBrowserAgent->extensionsEnabled(WTF::move(extensionIDToName));
}

void WebPageInspectorController::browserExtensionsDisabled(HashSet<String>&& extensionIDs)
{
    if (CheckedPtr enabledBrowserAgent = m_enabledBrowserAgent)
        enabledBrowserAgent->extensionsDisabled(WTF::move(extensionIDs));
}

} // namespace WebKit
