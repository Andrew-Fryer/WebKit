/*
 * Copyright (C) 2025 Apple Inc. All rights reserved.
 * Copyright (C) 2025 Microsoft Corporation. All rights reserved.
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
#include "BidiBrowsingContextAgent.h"

#if ENABLE(WEBDRIVER_BIDI)

#include "AutomationProtocolObjects.h"
#include "FrameTreeNodeData.h"
#include "WebAutomationSession.h"
#include "WebAutomationSessionMacros.h"
#include "WebDriverBidiProtocolObjects.h"
#include "WebFrameProxy.h"
#include "WebKit-Swift.h"
#include "WebPageProxy.h"
#include "WebProcessPool.h"
#include <wtf/Borrow.h>
#include <wtf/URL.h>

namespace WebKit {

using namespace Inspector;
using BrowsingContext = Inspector::Protocol::BidiBrowsingContext::BrowsingContext;
using PageLoadStrategy = Inspector::Protocol::Automation::PageLoadStrategy;

// https://www.w3.org/TR/webdriver/#dfn-session-page-load-timeout
static constexpr Seconds defaultPageLoadTimeout = 300_s;

WTF_MAKE_TZONE_ALLOCATED_IMPL(BidiBrowsingContextAgent);

Ref<BidiBrowsingContextAgent> BidiBrowsingContextAgent::create(WebAutomationSession& session, BackendDispatcher& backendDispatcher)
{
    return adoptRef(*new BidiBrowsingContextAgent(session, backendDispatcher));
}

BidiBrowsingContextAgent::BidiBrowsingContextAgent(WebAutomationSession& session, BackendDispatcher& backendDispatcher)
    : m_session(session)
    , m_browsingContextDomainDispatcher(BidiBrowsingContextBackendDispatcher::create(backendDispatcher, this))
{
}

BidiBrowsingContextAgent::~BidiBrowsingContextAgent() = default;

bool BidiBrowsingContextAgent::extractBrowsingContextHandles(WebAutomationSession& session, const String& browsingContext, String& pageHandle, String& frameHandle, String& errorProtocolString)
{
    auto handles = session.extractBrowsingContextHandles(browsingContext);
    if (!handles) {
        errorProtocolString = handles.error().toProtocolString();
        return false;
    }

    pageHandle = handles.value().first;
    frameHandle = handles.value().second;
    return true;
}

BidiBrowsingContextAgent::PageRefPtrVector BidiBrowsingContextAgent::automationControlledPages(WebAutomationSession& session)
{
    PageRefPtrVector pages;
    RefPtr processPool = session.processPool();
    if (!processPool)
        return pages;

    for (Ref process : borrow(processPool->processes()).get()) {
        for (Ref page : process->mainPages()) {
            if (page->isControlledByAutomation())
                pages.append(WTF::move(page));
        }
    }
    return pages;
}

void BidiBrowsingContextAgent::activate(const BrowsingContext& browsingContext, CommandCallback<void>&& callback)
{
    RefPtr session = m_session.get();
    if (auto error = bidiBrowsingContextValidateActivate(session.get(), browsingContext); !error.isEmpty()) {
        callback(makeUnexpected(WTF::move(error)));
        return;
    }

    session->switchToBrowsingContext(browsingContext, emptyString(), [callback = WTF::move(callback)](CommandResult<void>&& result) {
        if (!result) {
            callback(makeUnexpected(result.error()));
            return;
        }
        callback({ });
    });
}

void BidiBrowsingContextAgent::captureScreenshot(const BrowsingContext& browsingContext, const String& optionalOrigin, RefPtr<JSON::Object>&& optionalFormat, RefPtr<JSON::Object>&& optionalClip, RefPtr<JSON::Object>&& optionalImageSize, CommandCallback<String>&& callback)
{
    RefPtr session = m_session.get();
    auto plan = bidiBrowsingContextValidateCaptureScreenshot(session.get(), browsingContext, optionalOrigin, optionalFormat.get(), optionalClip.get(), optionalImageSize.get());
    if (auto error = plan.error(); !error.isEmpty()) {
        callback(makeUnexpected(WTF::move(error)));
        return;
    }

    session->takeScreenshot(plan.pageHandle(), plan.frameHandle(), emptyString(), std::nullopt, std::nullopt, WTF::move(callback));
}

void BidiBrowsingContextAgent::close(const BrowsingContext& browsingContext, std::optional<bool>&& optionalPromptUnload, CommandCallback<void>&& callback)
{
    RefPtr session = m_session.get();
    auto plan = bidiBrowsingContextValidateClose(session.get(), browsingContext);
    if (auto error = plan.error(); !error.isEmpty()) {
        callback(makeUnexpected(WTF::move(error)));
        return;
    }

    session->closeBrowsingContext(plan.pageHandle(), WTF::move(callback));
}

void BidiBrowsingContextAgent::create(Inspector::Protocol::BidiBrowsingContext::CreateType createType, const BrowsingContext& optionalReferenceContext, std::optional<bool>&& optionalBackground, const String& optionalUserContext, CommandCallback<BrowsingContext>&& callback)
{
    RefPtr session = m_session.get();
    auto plan = bidiBrowsingContextValidateCreate(session.get(), createType, optionalUserContext);
    if (auto error = plan.error(); !error.isEmpty()) {
        callback(makeUnexpected(WTF::move(error)));
        return;
    }

    session->createBrowsingContext(plan.presentation(), [callback = WTF::move(callback)](CommandResultOf<BrowsingContext, Inspector::Protocol::Automation::BrowsingContextPresentation>&& result) {
        if (!result) {
            callback(makeUnexpected(result.error()));
            return;
        }
        auto [resultContext, resultPresentation] = WTF::move(result.value());
        callback(WTF::move(resultContext));
    });
}

Inspector::Protocol::BidiBrowsingContext::BrowsingContext BidiBrowsingContextAgent::getBrowsingContextID(const WebCore::FrameIdentifier& frameID) const
{
    RefPtr session = m_session.get();
    if (!session)
        return { };

    if (RefPtr frame = WebFrameProxy::webFrame(frameID); frame && frame->isMainFrame()) {
        if (RefPtr page = frame->page())
            return session->handleForWebPageProxy(*page);
        return WTF::emptyString();
    }
    return session->handleForWebFrameID(frameID);
}

Ref<Inspector::Protocol::BidiBrowsingContext::Info> BidiBrowsingContextAgent::getNavigableInfo(const WebKit::FrameTreeNodeData& tree, std::optional<uint64_t> maxDepth, IncludeParentID includeParentID)
{
    auto info = Inspector::Protocol::BidiBrowsingContext::Info::create()
        .setContext(getBrowsingContextID(tree.info.frameID))
        .setUrl(tree.info.request.url().string())
        .setClientWindow("placeholder_window"_s)
        .setUserContext("default"_s)
        .setChildrenIsNull()
        .setOriginalOpenerIsNull()
        .release();

    if (includeParentID == IncludeParentID::Yes) {
        RefPtr frame = WebFrameProxy::webFrame(tree.info.frameID);
        if (RefPtr parent = frame ? frame->parentFrame() : nullptr)
            info->setParent(getBrowsingContextID(parent->frameID()));
        else
            info->setParentIsNull();
    }

    if (maxDepth && !*maxDepth) {
        info->setChildrenIsNull();
        return info;
    }

    auto childrenInfo = JSON::ArrayOf<Inspector::Protocol::BidiBrowsingContext::Info>::create();
    auto newDepth = maxDepth ? std::optional<uint64_t>(*maxDepth - 1) : std::nullopt;
    for (auto& child : borrow(tree.children))
        childrenInfo->addItem(getNavigableInfo(child, newDepth, IncludeParentID::No));

    info->setChildren(WTF::move(childrenInfo));
    return info;
}

static const FrameTreeNodeData* findFrameTreeNode(const FrameTreeNodeData& tree, WebCore::FrameIdentifier frameID)
{
    if (tree.info.frameID == frameID)
        return &tree;
    for (const auto& child : tree.children) {
        if (const auto* node = findFrameTreeNode(child, frameID))
            return node;
    }
    return nullptr;
}

void BidiBrowsingContextAgent::getNextTree(Vector<Ref<WebPageProxy>>&& pagesToProcess, Ref<JSON::ArrayOf<Inspector::Protocol::BidiBrowsingContext::Info>> resultsObject, std::optional<uint64_t> maxDepth, CommandCallback<Ref<JSON::ArrayOf<Inspector::Protocol::BidiBrowsingContext::Info>>>&& callback)
{
    if (pagesToProcess.isEmpty()) {
        callback(WTF::move(resultsObject));
        return;
    }

    Ref webPageProxy = pagesToProcess.takeLast();
    webPageProxy->getAllFrames([weakThis = WeakPtr { *this }, pagesToProcess = WTF::move(pagesToProcess), resultsObject = WTF::move(resultsObject), callback = WTF::move(callback), maxDepth, protectedPage = Ref { webPageProxy }](std::optional<WebKit::FrameTreeNodeData>&& tree) mutable {
        RefPtr protectedThis = weakThis.get();
        if (!protectedThis)
            return;
        if (tree)
            resultsObject->addItem(protectedThis->getNavigableInfo(*tree, maxDepth, IncludeParentID::Yes));
        protectedThis->getNextTree(WTF::move(pagesToProcess), WTF::move(resultsObject), maxDepth, WTF::move(callback));
    });
}

void BidiBrowsingContextAgent::getTree(const BrowsingContext& optionalRoot, std::optional<double>&& optionalMaxDepth, CommandCallback<Ref<JSON::ArrayOf<Inspector::Protocol::BidiBrowsingContext::Info>>>&& callback)
{
    RefPtr session = m_session.get();
    auto plan = bidiBrowsingContextValidateGetTree(session.get(), optionalRoot, optionalMaxDepth.has_value(), optionalMaxDepth.value_or(0));
    if (auto error = plan.error(); !error.isEmpty()) {
        callback(makeUnexpected(WTF::move(error)));
        return;
    }

    std::optional<uint64_t> maxDepth = plan.hasMaxDepth() ? std::optional<uint64_t>(plan.maxDepth()) : std::nullopt;
    if (plan.isChildRoot()) {
        RefPtr page = session->webPageProxyForHandle(plan.childPageHandle());
        bool frameNotFound = false;
        auto childFrameID = session->webFrameIDForHandle(plan.childFrameHandle(), frameNotFound);
        ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page || frameNotFound || !childFrameID, FrameNotFound);
        page->getAllFrames([weakThis = WeakPtr { *this }, childFrameID = *childFrameID, maxDepth, callback = WTF::move(callback)](std::optional<FrameTreeNodeData>&& tree) mutable {
            RefPtr protectedThis = weakThis;
            if (!protectedThis)
                return;
            const auto* node = tree ? findFrameTreeNode(*tree, childFrameID) : nullptr;
            ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!node, FrameNotFound);

            auto resultsObject = JSON::ArrayOf<Inspector::Protocol::BidiBrowsingContext::Info>::create();
            resultsObject->addItem(protectedThis->getNavigableInfo(*node, maxDepth, IncludeParentID::Yes));
            callback(WTF::move(resultsObject));
        });
        return;
    }

    auto pagesToProcessRaw = plan.pagesToProcess();
    if (pagesToProcessRaw.isEmpty()) {
        callback({ { JSON::ArrayOf<Inspector::Protocol::BidiBrowsingContext::Info>::create() } });
        return;
    }

    Vector<Ref<WebPageProxy>> pagesToProcess;
    pagesToProcess.reserveInitialCapacity(pagesToProcessRaw.size());
    for (auto& page : pagesToProcessRaw)
        pagesToProcess.append(page.releaseNonNull());

    auto resultsObject = JSON::ArrayOf<Inspector::Protocol::BidiBrowsingContext::Info>::create();
    getNextTree(WTF::move(pagesToProcess), WTF::move(resultsObject), WTF::move(maxDepth), WTF::move(callback));
}

void BidiBrowsingContextAgent::handleUserPrompt(const BrowsingContext& browsingContext, std::optional<bool>&& optionalShouldAccept, const String& optionalUserText, CommandCallback<void>&& callback)
{
    RefPtr session = m_session.get();
    auto plan = bidiBrowsingContextValidateHandleUserPrompt(session.get(), browsingContext, optionalShouldAccept.has_value(), optionalShouldAccept.value_or(true), optionalUserText);
    if (auto error = plan.error(); !error.isEmpty()) {
        callback(makeUnexpected(WTF::move(error)));
        return;
    }

    auto pageHandle = plan.pageHandle();
    if (!plan.shouldAccept()) {
        callback(session->dismissCurrentJavaScriptDialog(pageHandle));
        return;
    }

    std::ignore = session->setUserInputForCurrentJavaScriptPrompt(pageHandle, plan.promptText());
    callback(session->acceptCurrentJavaScriptDialog(pageHandle));
}

void BidiBrowsingContextAgent::locateNodes(const BrowsingContext& browsingContext, Ref<JSON::Object>&& locator, std::optional<double>&& optionalMaxNodeCount, RefPtr<JSON::Object>&& optionalSerializationOptions, RefPtr<JSON::Array>&& optionalStartNodes, CommandCallback<Ref<JSON::ArrayOf<Inspector::Protocol::BidiScript::RemoteValue>>>&& callback)
{
    RefPtr session = m_session.get();
    auto plan = bidiBrowsingContextValidateLocateNodes(session.get(), browsingContext, locator.ptr(), optionalMaxNodeCount.has_value(), optionalMaxNodeCount.value_or(0), optionalSerializationOptions.get(), optionalStartNodes.get());
    if (auto error = plan.error(); !error.isEmpty()) {
        callback(makeUnexpected(WTF::move(error)));
        return;
    }

    std::optional<WebCore::FrameIdentifier> containerFrameID;
    if (auto childFrameHandle = plan.childFrameHandleForContextLocator(); !childFrameHandle.isEmpty()) {
        bool childFrameNotFound = false;
        auto childFrameID = session->webFrameIDForHandle(childFrameHandle, childFrameNotFound);
        ASSERT(!childFrameNotFound);
        RefPtr childFrame = childFrameID ? WebFrameProxy::webFrame(*childFrameID) : nullptr;
        RefPtr parentFrame = childFrame ? childFrame->parentFrame() : nullptr;

        bool isChildOfBrowsingContext = false;
        if (parentFrame && plan.frameHandle().isEmpty()) {
            RefPtr page = session->webPageProxyForHandle(plan.topLevelContextHandle());
            isChildOfBrowsingContext = page && parentFrame->isMainFrame() && parentFrame->page() == page.get();
        } else if (parentFrame) {
            bool frameNotFound = false;
            auto frameID = session->webFrameIDForHandle(plan.frameHandle(), frameNotFound);
            isChildOfBrowsingContext = frameID && parentFrame->frameID() == *frameID;
        }
        ASYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS_IF(!isChildOfBrowsingContext, InvalidParameter, "context locator context must be a child of the browsing context"_s);
        containerFrameID = childFrameID;
    }

    session->locateNodesForBidi(
        plan.topLevelContextHandle(),
        plan.frameHandle(),
        plan.locatorJSON(),
        plan.hasStartNodes() ? std::optional<Vector<String>>(plan.startNodeIdentifiers()) : std::nullopt,
        plan.hasMaxNodeCount() ? std::optional<uint64_t>(plan.maxNodeCount()) : std::nullopt,
        plan.hasMaxObjectDepth() ? std::optional<double>(plan.maxObjectDepth()) : std::nullopt,
        plan.hasMaxDomDepth() ? std::optional<double>(plan.maxDomDepth()) : std::nullopt,
        plan.includeShadowTree(),
        containerFrameID,
        [callback = WTF::move(callback)](Inspector::CommandResult<String>&& result) mutable {
            if (!result) {
                callback(makeUnexpected(result.error()));
                return;
            }

            auto parsed = bidiBrowsingContextParseLocateNodesResult(result.value());
            if (auto parseError = parsed.error(); !parseError.isEmpty()) {
                callback(makeUnexpected(WTF::move(parseError)));
                return;
            }

            using RemoteValue = Inspector::Protocol::BidiScript::RemoteValue;
            using RemoteValueType = Inspector::Protocol::BidiScript::RemoteValueType;
            auto nodes = JSON::ArrayOf<RemoteValue>::create();
            for (intptr_t index = 0; index < parsed.count(); ++index) {
                auto node = RemoteValue::create().setType(RemoteValueType::Node).release();
                if (auto sharedID = parsed.sharedID(index); !sharedID.isNull())
                    node->setSharedId(sharedID);
                if (RefPtr value = parsed.value(index))
                    node->setValue(value.releaseNonNull());
                nodes->addItem(WTF::move(node));
            }
            callback(WTF::move(nodes));
        });
}

void BidiBrowsingContextAgent::navigate(const BrowsingContext& browsingContext, const String& url, const String& optionalWait, CommandCallbackOf<String, Inspector::Protocol::BidiBrowsingContext::NavigationID>&& callback)
{
    RefPtr session = m_session.get();
    auto plan = bidiBrowsingContextValidateNavigate(session.get(), browsingContext, url, optionalWait);
    if (auto error = plan.error(); !error.isEmpty()) {
        callback(makeUnexpected(WTF::move(error)));
        return;
    }

    RefPtr webPageProxy = session->webPageProxyForHandle(plan.pageHandle());
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!webPageProxy, FrameNotFound);

    URL baseURL { webPageProxy->currentURL() };
    if (!plan.frameHandle().isEmpty()) {
        bool frameNotFound = false;
        auto frameID = session->webFrameIDForHandle(plan.frameHandle(), frameNotFound);
        RefPtr frame = frameID && !frameNotFound ? WebFrameProxy::webFrame(*frameID) : nullptr;
        ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!frame, FrameNotFound);
        baseURL = frame->url();
    }

    URL urlRecord { baseURL, url };
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!urlRecord.isValid(), InvalidParameter);

    session->navigateBrowsingContextForBidi(plan.pageHandle(), plan.frameHandle(), urlRecord.string(), plan.pageLoadStrategy(), defaultPageLoadTimeout, WTF::move(callback));
}

void BidiBrowsingContextAgent::reload(const BrowsingContext& browsingContext, std::optional<bool>&& optionalIgnoreCache, const String& optionalWait, CommandCallbackOf<String, Inspector::Protocol::BidiBrowsingContext::NavigationID>&& callback)
{
    RefPtr session = m_session.get();
    auto plan = bidiBrowsingContextValidateReload(session.get(), browsingContext, optionalWait);
    if (auto error = plan.error(); !error.isEmpty()) {
        callback(makeUnexpected(WTF::move(error)));
        return;
    }

    auto ignoreCache = optionalIgnoreCache.value_or(false) ? WebAutomationSession::IgnoreCache::Yes : WebAutomationSession::IgnoreCache::No;
    session->reloadBrowsingContextForBidi(plan.pageHandle(), plan.frameHandle(), ignoreCache, plan.pageLoadStrategy(), defaultPageLoadTimeout, WTF::move(callback));
}

void BidiBrowsingContextAgent::traverseHistory(const BrowsingContext& browsingContext, double delta, CommandCallback<void>&& callback)
{
    RefPtr session = m_session.get();
    auto plan = bidiBrowsingContextValidateTraverseHistory(session.get(), browsingContext, delta);
    if (auto error = plan.error(); !error.isEmpty()) {
        callback(makeUnexpected(WTF::move(error)));
        return;
    }

    session->traverseHistoryInBrowsingContext(plan.pageHandle(), plan.delta(), WTF::move(callback));
}

void BidiBrowsingContextAgent::setViewport(const BrowsingContext& optionalContext, RefPtr<JSON::Object>&& optionalViewport, std::optional<double>&& optionalDevicePixelRatio, RefPtr<JSON::Array>&& optionalUserContexts, CommandCallback<void>&& callback)
{
    RefPtr session = m_session.get();
    auto plan = bidiBrowsingContextValidateSetViewport(session.get(), optionalContext, optionalViewport.get(), optionalDevicePixelRatio.has_value(), optionalDevicePixelRatio.value_or(0), optionalUserContexts.get());
    if (auto error = plan.error(); !error.isEmpty()) {
        callback(makeUnexpected(WTF::move(error)));
        return;
    }

    RefPtr page = session->webPageProxyForHandle(optionalContext);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, FrameNotFound);
    session->setViewportForPage(*page, plan.hasViewport() ? std::optional<int>(plan.viewportWidth()) : std::nullopt, plan.hasViewport() ? std::optional<int>(plan.viewportHeight()) : std::nullopt, optionalDevicePixelRatio, WTF::move(callback));
}

} // namespace WebKit

#endif // ENABLE(WEBDRIVER_BIDI)
