/*
 * Copyright (C) 2016-2025 Apple Inc. All rights reserved.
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
#include "WebAutomationSession.h"

#include "APIArray.h"
#include "APIAutomationSessionClient.h"
#include "APIHTTPCookieStore.h"
#include "APINavigation.h"
#include "APIOpenPanelParameters.h"
#include "APIString.h"
#include "AutomationProtocolObjects.h"
#include "CoordinateSystem.h"
#include "ImageOptions.h"
#include "InspectorPassthroughChannel.h"
#include "Logging.h"
#include "NetworkProcessMessages.h"
#include "NetworkProcessProxy.h"
#include "PageLoadState.h"
#include "SameDocumentNavigationType.h"
#include "SandboxExtension.h"
#include "WebAutomationSessionMacros.h"
#include "WebAutomationSessionMessages.h"
#include "WebAutomationSessionProxyMessages.h"
#include "WebBackForwardList.h"
#include "WebDriverBidiFrontendDispatchers.h"
#include "WebFrameProxy.h"
#include "WebFullScreenManagerProxy.h"
#include "WebInspectorUIProxy.h"
#include "WebNavigationState.h"
#include "WebOpenPanelResultListenerProxy.h"
#include "WebPageInspectorController.h"
#include "WebPageMessages.h"
#include "WebPageProxy.h"
#include "WebPreferences.h"
#include "WebProcessPool.h"
#include "WebProcessProxy.h"
#include "WebsiteDataStore.h"
#include <JavaScriptCore/ConsoleTypes.h>
#include <JavaScriptCore/InspectorBackendDispatcher.h>
#include <JavaScriptCore/InspectorFrontendRouter.h>
#include <JavaScriptCore/MathCommon.h>
#include <WebCore/FrameLoaderTypes.h>
#include <WebCore/MIMETypeRegistry.h>
#include <WebCore/NetworkInterception.h>
#include <WebCore/PointerEventTypeNames.h>
#include <algorithm>
#include <cmath>
#include <wtf/Borrow.h>
#include <wtf/CallbackAggregator.h>
#include <wtf/FileSystem.h>
#include <wtf/HashMap.h>
#include <wtf/MainThread.h>
#include <wtf/URL.h>
#include <wtf/UUID.h>
#include <wtf/text/MakeString.h>

#if ENABLE(WEBDRIVER_KEYBOARD_GRAPHEME_CLUSTERS)
#include <wtf/text/TextBreakIterator.h>
#endif

#if ENABLE(WEB_AUTHN) && PLATFORM(COCOA)
#include "VirtualAuthenticatorManager.h"
#include <WebCore/AuthenticatorTransport.h>
#endif

#if ENABLE(WEBDRIVER_BIDI)
#include "BidiBrowserAgent.h"
#include "BidiEmulationAgent.h"
#include "BidiEventNames.h"
#include "BidiInputAgent.h"
#include "BidiScriptAgent.h"
#include "IdentifierTypes.h"
#include "WebDriverBidiProcessor.h"
#endif

#if ENABLE(WK_WEB_EXTENSIONS_IN_WEBDRIVER)
#include "WebExtensionContext.h"
#endif

// FIXME: https://bugs.webkit.org/show_bug.cgi?id=306415
#include "WebKit-Swift.h"

namespace WebKit {

using namespace Inspector;
using namespace WebCore;

String AutomationCommandError::toProtocolString()
{
    return WebKit::swiftAutomationCommandErrorToProtocolString(type, message.has_value(), message.value_or(String()));
}
    
// §8. Sessions
// https://www.w3.org/TR/webdriver/#dfn-session-page-load-timeout
static const Seconds defaultPageLoadTimeout = 300_s;

static Seconds pageLoadTimeoutFromProtocol(std::optional<double> optionalPageLoadTimeout)
{
    double seconds = WebKit::swiftPageLoadTimeoutSeconds(optionalPageLoadTimeout.has_value(), optionalPageLoadTimeout.value_or(0));
    return std::isinf(seconds) ? Seconds::infinity() : Seconds(seconds);
}

// How long Close Window waits for the client to close the page before completing anyway.
static constexpr Seconds closeBrowsingContextTimeout = 5_s;
// https://www.w3.org/TR/webdriver/#dfn-page-loading-strategy
static const Inspector::Protocol::Automation::PageLoadStrategy defaultPageLoadStrategy = Inspector::Protocol::Automation::PageLoadStrategy::Normal;

#if ENABLE(REMOTE_INSPECTOR)
auto WebAutomationSession::Debuggable::create(WebAutomationSession& session) -> Ref<Debuggable>
{
    return adoptRef(*new Debuggable(session));
}

WebAutomationSession::Debuggable::Debuggable(WebAutomationSession& session)
    : m_session(&session)
{
}

void WebAutomationSession::Debuggable::sessionDestroyed()
{
    m_session = nullptr;
}

String WebAutomationSession::Debuggable::name() const
{
    String name;
    callOnMainRunLoopAndWait([this, protectedThis = Ref { *this }, &name] {
        if (RefPtr session = m_session.get())
            name = session->name().isolatedCopy();
    });
    return name;
}

void WebAutomationSession::Debuggable::dispatchMessageFromRemote(String&& message)
{
    callOnMainRunLoopAndWait([this, protectedThis = Ref { *this }, message = WTF::move(message).isolatedCopy()]() mutable {
        if (RefPtr session = m_session.get())
            session->dispatchMessageFromRemote(WTF::move(message));
    });
}

void WebAutomationSession::Debuggable::connect(Inspector::FrontendChannel& channel, bool isAutomaticConnection, bool immediatelyPause)
{
    callOnMainRunLoopAndWait([this, protectedThis = Ref { *this }, &channel, isAutomaticConnection, immediatelyPause] {
        if (RefPtr session = m_session.get())
            session->connect(channel, isAutomaticConnection, immediatelyPause);
    });
}

void WebAutomationSession::Debuggable::disconnect(Inspector::FrontendChannel& channel)
{
    callOnMainRunLoopAndWait([this, protectedThis = Ref { *this }, &channel] {
        if (RefPtr session = m_session.get())
            session->disconnect(channel);
    });
}
#endif // ENABLE(REMOTE_INSPECTOR)

WebAutomationSession::WebAutomationSession(bool siteIsolationEnabled)
    : m_swiftStateID(WebKit::createWebAutomationSessionState())
    , m_client(makeUnique<API::AutomationSessionClient>())
    , m_siteIsolationEnabled(siteIsolationEnabled)
    , m_frontendRouter(FrontendRouter::create())
    , m_backendDispatcher(BackendDispatcher::create(m_frontendRouter.copyRef()))
    , m_domainDispatcher(AutomationBackendDispatcher::create(m_backendDispatcher, this))
    , m_domainNotifier(makeUniqueRef<AutomationFrontendDispatcher>(m_frontendRouter))
#if ENABLE(WEBDRIVER_BIDI)
    , m_bidiProcessor(makeUniqueRef<WebDriverBidiProcessor>(*this))
#endif
    , m_loadTimer(RunLoop::mainSingleton(), "WebAutomationSession::LoadTimer"_s, this, &WebAutomationSession::loadTimerFired)
#if ENABLE(REMOTE_INSPECTOR)
    , m_debuggable(Debuggable::create(*this))
#endif
{
#if ENABLE(WEBDRIVER_MOUSE_INTERACTIONS)
    m_mouseButtonsCurrentlyDown.reserveInitialCapacity(5);
#endif
}

WebAutomationSession::~WebAutomationSession()
{
#if ENABLE(REMOTE_INSPECTOR)
    disconnectAllInspectorPassthroughChannels();
#endif
    ASSERT(!m_client);
    ASSERT(!m_processPool);
    if (m_processPool)
        setProcessPool(nullptr);
    WebKit::destroyWebAutomationSessionState(m_swiftStateID);
#if ENABLE(REMOTE_INSPECTOR)
    m_debuggable->sessionDestroyed();
#endif
}

void WebAutomationSession::stopLoadTimer()
{
    m_loadTimer.stop();
}

void WebAutomationSession::startLoadTimerOneShot(double seconds)
{
    m_loadTimer.startOneShot(Seconds(seconds));
}

uint64_t WebAutomationSession::storeVoidCallback(Inspector::CommandCallback<void>&& callback)
{
    uint64_t id = m_nextCallbackID++;
    m_voidCallbacks.set(id, WTF::move(callback));
    return id;
}

uint64_t WebAutomationSession::storeStringCallback(Inspector::CommandCallback<String>&& callback)
{
    uint64_t id = m_nextCallbackID++;
    m_stringCallbacks.set(id, WTF::move(callback));
    return id;
}

void WebAutomationSession::completeVoidCallback(uint64_t callbackID, String error)
{
    auto callback = m_voidCallbacks.take(callbackID);
    if (!callback)
        return;
    if (!error.isEmpty()) {
        callback(makeUnexpected(WTF::move(error)));
        return;
    }
    callback({ });
}

void WebAutomationSession::completeStringCallback(uint64_t callbackID, String value, String error)
{
    auto callback = m_stringCallbacks.take(callbackID);
    if (!callback)
        return;
    if (!error.isEmpty()) {
        callback(makeUnexpected(WTF::move(error)));
        return;
    }
    callback(WTF::move(value));
}

#if ENABLE(WEBDRIVER_BIDI)
void WebAutomationSession::notifyRealmsDestroyedForProcess(WebCore::ProcessIdentifier processIdentifier)
{
    m_bidiProcessor->scriptAgent().notifyRealmsDestroyedForProcess(processIdentifier);
}
#endif

bool WebAutomationSession::isShowingJavaScriptDialogForPageID(uint64_t pageID)
{
    if (!m_client)
        return false;
    RefPtr page = WebProcessProxy::webPage(ObjectIdentifier<WebPageProxyIdentifierType>(pageID));
    return page && m_client->isShowingJavaScriptDialogOnPage(*this, *page);
}

bool WebAutomationSession::isShowingJavaScriptDialogForFrameID(uint64_t processID, uint64_t objectID)
{
    if (!m_client)
        return false;
    FrameIdentifier frameID { objectID };
    RefPtr frame = WebFrameProxy::webFrame(frameID);
    RefPtr page = frame ? frame->page() : nullptr;
    return page && m_client->isShowingJavaScriptDialogOnPage(*this, *page);
}

bool WebAutomationSession::frameExists(uint64_t processID, uint64_t objectID) const
{
    FrameIdentifier frameID { objectID };
    return !!WebFrameProxy::webFrame(frameID);
}

#if ENABLE(WEBDRIVER_MOUSE_INTERACTIONS)
void WebAutomationSession::syncLastPosition(bool hasPosition, int x, int y)
{
    if (hasPosition)
        m_lastPosition = WebCore::IntPoint(x, y);
    else
        m_lastPosition.reset();
}

void WebAutomationSession::syncMouseButtonDown(MouseButton button, bool isDown)
{
    m_mouseButtonsCurrentlyDown.set(button, isDown);
}
#endif

String WebAutomationSession::createUppercaseUUIDString()
{
    return createVersion4UUIDString().convertToASCIIUppercase();
}

double WebAutomationSession::currentMonotonicSeconds()
{
    return MonotonicTime::now().secondsSinceEpoch().seconds();
}

bool WebAutomationSession::hostIsIPAddress(const String& host)
{
    return URL::hostIsIPAddress(host);
}

bool WebAutomationSession::fileExistsAtPath(String path)
{
    return FileSystem::fileExists(path);
}

String WebAutomationSession::mimeTypeForFileExtension(String extension)
{
    return WebCore::MIMETypeRegistry::mimeTypeForExtension(extension);
}

#if ENABLE(WEBDRIVER_KEYBOARD_GRAPHEME_CLUSTERS)
bool WebAutomationSession::numGraphemeClustersIsOne(String text)
{
    return WTF::numGraphemeClusters(text) == 1;
}
#endif

void WebAutomationSession::setClient(std::unique_ptr<API::AutomationSessionClient>&& client)
{
    m_client = WTF::move(client);
}

void WebAutomationSession::setProcessPool(WebKit::WebProcessPool* processPool)
{
    if (RefPtr pool = m_processPool.get())
        pool->removeMessageReceiver(Messages::WebAutomationSession::messageReceiverName());

    m_processPool = processPool;

    if (RefPtr pool = m_processPool.get())
        pool->addMessageReceiver(Messages::WebAutomationSession::messageReceiverName(), *this);
}

WebProcessPool* WebAutomationSession::processPool() const
{
    return m_processPool.get();
}

// NOTE: this class could be split at some point to support local and remote automation sessions.
// For now, it only works with a remote automation driver over a RemoteInspector connection.

#if ENABLE(REMOTE_INSPECTOR)

void WebAutomationSession::dispatchMessageFromRemote(String&& message)
{
    m_backendDispatcher->dispatch(WTF::move(message));
}

void WebAutomationSession::connect(Inspector::FrontendChannel& channel, bool isAutomaticConnection, bool immediatelyPause)
{
    UNUSED_PARAM(isAutomaticConnection);
    UNUSED_PARAM(immediatelyPause);

    m_remoteChannel = &channel;
    m_frontendRouter->connectFrontend(channel);

    m_debuggable->setIsPaired(true);
}

void WebAutomationSession::disconnect(Inspector::FrontendChannel& channel)
{
    ASSERT(&channel == m_remoteChannel);
    terminate();
}

void WebAutomationSession::init()
{
    m_debuggable->init();
}

bool WebAutomationSession::isPaired() const
{
    return m_debuggable->isPaired();
}

bool WebAutomationSession::isPendingTermination() const
{
    return m_debuggable->isPendingTermination();
}

#endif // ENABLE(REMOTE_INSPECTOR)

#if ENABLE(REMOTE_INSPECTOR)
CommandResult<void> WebAutomationSession::sendInspectorMessage(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle, const String& message)
{
    assertIsMainRunLoop();

    SYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!m_client || !m_client->shouldEnableInspectorTesting(*this), NotImplemented);

    RefPtr page = webPageProxyForHandle(browsingContextHandle);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    // The WebPageInspectorController survives provisional page swaps
    // (didCommitProvisionalPage swaps the PageTarget, not the controller),
    // so connect-once-per-controller is stable across cross-site navigation.
    auto& inspectorController = page->inspectorController();
    auto pageID = page->identifier();

    auto addResult = m_inspectorPassthroughChannels.ensure(pageID, [&] {
        return makeUnique<InspectorPassthroughChannel>(*this, browsingContextHandle);
    });
    if (addResult.isNewEntry)
        inspectorController.connectFrontend(*addResult.iterator->value);

    inspectorController.dispatchMessageFromFrontend(message);
    return { };
}

void WebAutomationSession::sendInspectorMessageToClient(const String& browsingContextHandle, const String& message)
{
    m_domainNotifier->receiveInspectorMessage(browsingContextHandle, message);
}
#endif // ENABLE(REMOTE_INSPECTOR)

void WebAutomationSession::finishTerminate()
{
    clearNetworkInterceptionForAllPages();

#if ENABLE(REMOTE_INSPECTOR)
    if (Inspector::FrontendChannel* channel = m_remoteChannel) {
        m_remoteChannel = nullptr;
        m_frontendRouter->disconnectFrontend(*channel);
    }

    m_debuggable->setIsPaired(false);

    disconnectAllInspectorPassthroughChannels();
#endif

    if (m_client)
        m_client->didDisconnectFromRemote(*this);
}

#if ENABLE(REMOTE_INSPECTOR)
void WebAutomationSession::disconnectInspectorPassthroughChannel(WebPageProxyIdentifier pageID)
{
    auto entry = m_inspectorPassthroughChannels.take(pageID);
    if (!entry)
        return;
    if (RefPtr page = WebProcessProxy::webPage(pageID))
        page->inspectorController().disconnectFrontend(*entry);
}

void WebAutomationSession::disconnectAllInspectorPassthroughChannels()
{
    auto channels = std::exchange(m_inspectorPassthroughChannels, { });
    for (auto& [pageID, channel] : channels) {
        if (RefPtr page = WebProcessProxy::webPage(pageID))
            page->inspectorController().disconnectFrontend(*channel);
    }
}
#endif // ENABLE(REMOTE_INSPECTOR)

RefPtr<WebPageProxy> WebAutomationSession::webPageProxyForHandle(const String& handle)
{
    uint64_t pageID = WebKit::swiftPageIDForHandle(m_swiftStateID, handle);
    if (!pageID)
        return nullptr;
    return WebProcessProxy::webPage(ObjectIdentifier<WebPageProxyIdentifierType>(pageID));
}

String WebAutomationSession::handleForWebPageProxy(const WebPageProxy& webPageProxy)
{
    return WebKit::swiftHandleForPageID(m_swiftStateID, webPageProxy.identifier().toUInt64());
}

std::optional<FrameIdentifier> WebAutomationSession::webFrameIDForHandle(const String& handle, bool& frameNotFound)
{
    if (handle.isEmpty())
        return std::nullopt;

    auto lookup = WebKit::swiftFrameIDForHandle(m_swiftStateID, handle);
    if (!lookup.getFound()) {
        frameNotFound = true;
        return std::nullopt;
    }

    FrameIdentifier frameID { lookup.getObjectID() };
    RefPtr frame = WebFrameProxy::webFrame(frameID);
    if (!frame || !isInFrameTreeOfItsPage(*frame)) {
        frameNotFound = true;
        return std::nullopt;
    }

    return frameID;
}

bool WebAutomationSession::isInFrameTreeOfItsPage(const WebFrameProxy& frame)
{
    RefPtr page = frame.page();
    if (!page)
        return false;

    RefPtr ancestor = &frame;
    while (RefPtr parent = ancestor->parentFrame())
        ancestor = WTF::move(parent);
    return ancestor == page->mainFrame();
}

String WebAutomationSession::handleForWebFrameID(std::optional<FrameIdentifier> frameID)
{
    if (!frameID)
        return emptyString();

    if (auto* frame = WebFrameProxy::webFrame(*frameID); frame && frame->isMainFrame())
        return emptyString();

    return WebKit::swiftHandleForFrameID(m_swiftStateID, 0, frameID->toUInt64());
}

String WebAutomationSession::effectiveHandleForWebFrameProxy(const WebFrameProxy& webFrameProxy)
{
    if (webFrameProxy.isMainFrame()) {
        if (RefPtr page = webFrameProxy.page())
            return handleForWebPageProxy(*page);
    }

    return handleForWebFrameID(webFrameProxy.frameID());
}

// WebDriver allows running commands in a browsing context which has not done any loads yet, and
// which is therefore displaying the initial empty document. FrameLoader::init() creates that
// document with an empty URL, so PageLoadState::activeURL() is empty for it. WebDriver clients
// need to see "about:blank" instead, which is also what Document::urlForBindings() reports to
// script for the same state.
static const URL& activeOrInitialURL(WebPageProxy& page)
{
    auto& activeURL = page.pageLoadState().activeURL();
    return activeURL.isEmpty() ? aboutBlankURL() : activeURL;
}

Ref<Inspector::Protocol::Automation::BrowsingContext> WebAutomationSession::buildBrowsingContextForPage(WebPageProxy& page, WebCore::FloatRect windowFrame)
{
    auto originObject = Inspector::Protocol::Automation::Point::create()
        .setX(windowFrame.x())
        .setY(windowFrame.y())
        .release();

    auto sizeObject = Inspector::Protocol::Automation::Size::create()
        .setWidth(windowFrame.width())
        .setHeight(windowFrame.height())
        .release();

    bool isActive = page.isViewVisible() && page.isViewFocused() && page.isViewWindowActive();
    String handle = handleForWebPageProxy(page);

    return Inspector::Protocol::Automation::BrowsingContext::create()
        .setHandle(handle)
        .setActive(isActive)
        .setUrl(activeOrInitialURL(page).string())
        .setWindowOrigin(WTF::move(originObject))
        .setWindowSize(WTF::move(sizeObject))
        .release();
}

std::expected<PageAndFrameHandle, AutomationCommandError> WebAutomationSession::extractBrowsingContextHandles(const String& handle)
{
    if (handle.isEmpty())
        return makeUnexpected(AUTOMATION_COMMAND_ERROR_WITH_NAME_AND_MESSAGE(InvalidParameter, "Browsing context handles cannot be empty"_s));

    if (WebKit::swiftPageIDForHandle(m_swiftStateID, handle))
        return { { handle, emptyString() } };

    bool notFound = false;
    auto frameID = webFrameIDForHandle(handle, notFound);
    if (!notFound && frameID) {
        if (RefPtr frame = WebFrameProxy::webFrame(frameID)) {
            // Main frames are expected to be handled by "page-" handles
            ASSERT(!frame->isMainFrame());
            if (RefPtr page = frame->page()) {
                auto topLevelHandle = handleForWebPageProxy(*page);
                if (!topLevelHandle.isEmpty())
                    return { { topLevelHandle, handle } };
            }
        }
    }

    // WebDriver-BiDi's "get a navigable" algorithm uses just FrameNotFound for both top level and child contexts
    // https://w3c.github.io/webdriver-bidi/#get-a-navigable
    return makeUnexpected(AUTOMATION_COMMAND_ERROR_WITH_NAME(FrameNotFound));
}

#if ENABLE(WEBDRIVER_BIDI)
bool WebAutomationSession::isValidUserContext(const String& userContextID) const
{
    return m_bidiProcessor->browserAgent().isValidUserContext(userContextID);
}

std::expected<String, AutomationCommandError> WebAutomationSession::nodeHandleForSharedReference(JSON::Object& sharedReference) const
{
    auto result = WebKit::swiftNodeHandleForSharedReference(&sharedReference);
    if (result.isInvalid())
        return makeUnexpected(AUTOMATION_COMMAND_ERROR_WITH_NAME_AND_MESSAGE(InvalidParameter, result.getValue()));
    return result.getValue();
}
#endif

// Platform-independent Commands.

void WebAutomationSession::getNextContext(Vector<Ref<WebPageProxy>>&& pages, Ref<JSON::ArrayOf<Inspector::Protocol::Automation::BrowsingContext>> contexts, CommandCallback<Ref<JSON::ArrayOf<Inspector::Protocol::Automation::BrowsingContext>>>&& callback)
{
    if (pages.isEmpty()) {
        callback(WTF::move(contexts));
        return;
    }
    auto page = pages.takeLast();
    Ref webPageProxy = page.get();
    webPageProxy->getWindowFrameWithCallback([this, protectedThis = Ref { *this }, callback = WTF::move(callback), pages = WTF::move(pages), contexts = WTF::move(contexts), page = WTF::move(page)](WebCore::FloatRect windowFrame) mutable {
        contexts->addItem(protectedThis->buildBrowsingContextForPage(page.get(), windowFrame));
        getNextContext(WTF::move(pages), WTF::move(contexts), WTF::move(callback));
    });
}

void WebAutomationSession::getBrowsingContexts(CommandCallback<Ref<JSON::ArrayOf<Inspector::Protocol::Automation::BrowsingContext>>>&& callback)
{
    Ref processPool = *m_processPool;
    Vector<Ref<WebPageProxy>> pages;
    for (Ref process : borrow(processPool->processes())) {
        for (Ref page : process->mainPages()) {
            if (!page->isControlledByAutomation())
                continue;
            pages.append(WTF::move(page));
        }
    }

    getNextContext(WTF::move(pages), JSON::ArrayOf<Inspector::Protocol::Automation::BrowsingContext>::create(), WTF::move(callback));
}

void WebAutomationSession::getBrowsingContext(const Inspector::Protocol::Automation::BrowsingContextHandle& handle, CommandCallback<Ref<Inspector::Protocol::Automation::BrowsingContext>>&& callback)
{
    auto page = webPageProxyForHandle(handle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    page->getWindowFrameWithCallback([protectedThis = Ref { *this }, page = protect(*page), callback = WTF::move(callback)](WebCore::FloatRect windowFrame) mutable {
        callback(protectedThis->buildBrowsingContextForPage(page.get(), windowFrame));
    });
}

NODELETE static Inspector::Protocol::Automation::BrowsingContextPresentation toProtocol(API::AutomationSessionClient::BrowsingContextPresentation value)
{
    switch (value) {
    case API::AutomationSessionClient::BrowsingContextPresentation::Tab:
        return Inspector::Protocol::Automation::BrowsingContextPresentation::Tab;
    case API::AutomationSessionClient::BrowsingContextPresentation::Window:
        return Inspector::Protocol::Automation::BrowsingContextPresentation::Window;
    }

    RELEASE_ASSERT_NOT_REACHED();
}

void WebAutomationSession::createBrowsingContext(std::optional<Inspector::Protocol::Automation::BrowsingContextPresentation>&& presentationHint, CommandCallbackOf<String, Inspector::Protocol::Automation::BrowsingContextPresentation>&& callback)
{
    ASSERT(m_client);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS_IF(!m_client, InternalError, "The remote session could not request a new browsing context."_s);

    uint16_t options = 0;

    if (presentationHint == Inspector::Protocol::Automation::BrowsingContextPresentation::Tab)
        options |= API::AutomationSessionBrowsingContextOptionsPreferNewTab;

    m_client->requestNewPageWithOptions(*this, static_cast<API::AutomationSessionBrowsingContextOptions>(options), [protectedThis = Ref { *this }, callback = WTF::move(callback)](WebPageProxy* page) mutable {
        ASYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS_IF(!page, InternalError, "The remote session failed to create a new browsing context."_s);

        RefPtr protectedPage = page;

        if (protectedThis->siteIsolationEnabled()) {
            Ref preferences = protectedPage->preferences();
            preferences->setSiteIsolationEnabled(true);
        }

        // WebDriver allows running commands in a browsing context which has not done any loads yet. Force WebProcess to be created so it can receive messages.
        protectedPage->launchInitialProcessIfNecessary();

#if ENABLE(WEBDRIVER_BIDI)
        Ref process = protectedPage->legacyMainFrameProcess();
        process->send(Messages::WebAutomationSessionProxy::EnsureRealmForInitialEmptyDocument(protectedPage->webPageIDInMainFrameProcess()), 0);
#endif
        callback({ { protectedThis->handleForWebPageProxy(*protectedPage), toProtocol(protectedThis->m_client->currentPresentationOfPage(protectedThis.get(), *protectedPage)) } });
    });
}

void WebAutomationSession::closeBrowsingContext(const Inspector::Protocol::Automation::BrowsingContextHandle& handle, CommandCallback<void>&& callback)
{
    auto page = webPageProxyForHandle(handle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    // The client closes the page, and some clients do that later than the next run loop iteration
    // (GTK MiniBrowser destroys the view's window, which GTK disposes of later). The reply to the
    // WebDriver Close Window command lists the remaining windows, so the command completes from
    // willClosePage(), once the page has really gone.
    // A close that is already pending for the page (BiDi can send two, and a Classic and a BiDi close can overlap)
    // gets the same reply; the client is not asked again, since it may be partway through closing the page.
    auto pageID = page->identifier();
    uint64_t callbackID = storeVoidCallback(WTF::move(callback));
    if (!WebKit::swiftAddPendingCloseCallback(m_swiftStateID, pageID.toUInt64(), callbackID))
        return;

    page->askClientToClose();

    // A client that closes the page synchronously (e.g. MiniBrowser on Mac) has already completed the command.
    if (!WebKit::swiftHasPendingCloseCallbacks(m_swiftStateID, pageID.toUInt64()))
        return;

    // Closing is a request to the client, which may hide the view instead or do nothing at all. A command that is
    // still pending after a bounded wait completes as it did before, rather than hanging the session.
    RunLoop::mainSingleton().dispatchAfter(closeBrowsingContextTimeout, [weakThis = WeakPtr { *this }, pageID] {
        RefPtr protectedThis = weakThis;
        if (!protectedThis)
            return;
        if (!WebKit::swiftHasPendingCloseCallbacks(protectedThis->m_swiftStateID, pageID.toUInt64()))
            return;
        RELEASE_LOG(Automation, "[s:%s] closeBrowsingContext completed after %.0f s although the client did not close page %" PRIu64, makeUTF8CString(protectedThis->sessionIdentifier()), closeBrowsingContextTimeout.seconds(), pageID.toUInt64());
        WebKit::swiftCompletePendingCloseCallbacks(protectedThis.get(), pageID.toUInt64());
    });
}

CommandResult<void> WebAutomationSession::deleteSession()
{
#if ENABLE(REMOTE_INSPECTOR)
    SYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!isPaired(), InternalError);
#endif

    terminate();
    return { };
}

void WebAutomationSession::resolveBrowsingContext(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle, const Inspector::Protocol::Automation::FrameHandle& frameHandle, CommandCallback<void>&& callback)
{
    auto page = webPageProxyForHandle(browsingContextHandle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    bool frameNotFound = false;
    auto frameID = webFrameIDForHandle(frameHandle, frameNotFound);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(frameNotFound, FrameNotFound);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(frameID && !WebFrameProxy::webFrame(frameID.value()), FrameNotFound);

    callback({ });
}

void WebAutomationSession::switchToBrowsingContext(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle, const Inspector::Protocol::Automation::FrameHandle& frameHandle, CommandCallback<void>&& callback)
{
    auto page = webPageProxyForHandle(browsingContextHandle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    bool frameNotFound = false;
    auto frameID = webFrameIDForHandle(frameHandle, frameNotFound);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(frameNotFound, WindowNotFound);

    m_client->requestSwitchToPage(*this, *page, [this, protectedThis = Ref { *this }, frameID, page = protect(*page), callback = WTF::move(callback)]() mutable {
        page->setFocus(true);

        if (!frameID) {
            callback({ });
            return;
        }

        ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!WebFrameProxy::webFrame(frameID.value()), WindowNotFound);

        if (m_client->isShowingJavaScriptDialogOnPage(*this, page)) {
            callback({ });
            return;
        }

        page->sendWithAsyncReplyToProcessContainingFrameWithoutDestinationIdentifier(frameID, Messages::WebAutomationSessionProxy::FocusFrame(page->webPageIDInProcessForFrame(frameID), frameID.value()), WTF::CompletionHandler<void(Inspector::CommandResult<void>&&)> { [callback = WTF::move(callback)] (auto result) mutable {
            callback(WTF::move(result));
        } });
    });
}

void WebAutomationSession::setWindowFrameOfBrowsingContext(const Inspector::Protocol::Automation::BrowsingContextHandle& handle, RefPtr<JSON::Object>&& origin, RefPtr<JSON::Object>&& size, CommandCallback<void>&& callback)
{
    auto parsed = WebKit::swiftParseWindowFrameParams(origin.get(), size.get());
    if (!parsed.getError().isEmpty())
        return callback(makeUnexpected(parsed.getError()));

    std::optional<double> x = parsed.hasOrigin() ? std::optional { parsed.getX() } : std::nullopt;
    std::optional<double> y = parsed.hasOrigin() ? std::optional { parsed.getY() } : std::nullopt;
    std::optional<double> width = parsed.hasSize() ? std::optional { parsed.getWidth() } : std::nullopt;
    std::optional<double> height = parsed.hasSize() ? std::optional { parsed.getHeight() } : std::nullopt;

    auto page = webPageProxyForHandle(handle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    exitFullscreenWindowForPage(*page, [this, protectedThis = Ref { *this }, callback = WTF::move(callback), page = protect(page), width, height, x, y]() mutable {
        auto& webPage = *page;
        this->restoreWindowForPage(webPage, [callback = WTF::move(callback), page = protect(page), width, height, x, y]() mutable {
            auto& webPage = *page;
            webPage.getWindowFrameWithCallback([callback = WTF::move(callback), page = protect(page), width, height, x, y](WebCore::FloatRect originalFrame) mutable {
                WebCore::FloatRect newFrame = WebCore::FloatRect(WebCore::FloatPoint(x.value_or(originalFrame.location().x()), y.value_or(originalFrame.location().y())), WebCore::FloatSize(width.value_or(originalFrame.size().width()), height.value_or(originalFrame.size().height())));
                if (newFrame != originalFrame)
                    page->setWindowFrame(newFrame);

                callback({ });
            });
        });
    });
}

void WebAutomationSession::setPageZoomFactorOfBrowsingContext(const Inspector::Protocol::Automation::BrowsingContextHandle& handle, double zoomFactor, CommandCallback<void>&& callback)
{
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS_IF(!std::isfinite(zoomFactor) || zoomFactor <= 0, InvalidParameter, "The 'zoomFactor' parameter must be a positive number."_s);

    auto page = webPageProxyForHandle(handle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    page->setPageZoomFactor(zoomFactor);
    callback({ });
}

void WebAutomationSession::waitForNavigationToComplete(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle, const Inspector::Protocol::Automation::FrameHandle& optionalFrameHandle, std::optional<Inspector::Protocol::Automation::PageLoadStrategy>&& optionalPageLoadStrategy, std::optional<double>&& optionalPageLoadTimeout, CommandCallback<void>&& callback)
{
    auto page = webPageProxyForHandle(browsingContextHandle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    auto pageLoadStrategy = optionalPageLoadStrategy.value_or(defaultPageLoadStrategy);
    auto pageLoadTimeout = pageLoadTimeoutFromProtocol(optionalPageLoadTimeout);

    // If page is loading and there's an active JavaScript dialog is probably because the
    // dialog was started in an onload handler, so in case of normal page load strategy the
    // load will not finish until the dialog is dismissed. Instead of waiting for the timeout,
    // we return without waiting since we know it will timeout for sure. We want to check
    // arguments first, though.
    bool shouldTimeoutDueToUnexpectedAlert = pageLoadStrategy == Inspector::Protocol::Automation::PageLoadStrategy::Normal
        && page->pageLoadState().isLoading() && m_client->isShowingJavaScriptDialogOnPage(*this, *page);

    if (!optionalFrameHandle.isEmpty()) {
        bool frameNotFound = false;
        auto frameID = webFrameIDForHandle(optionalFrameHandle, frameNotFound);
        ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(frameNotFound, WindowNotFound);

        RefPtr frame = WebFrameProxy::webFrame(frameID.value());
        ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!frame, WindowNotFound);

        if (!shouldTimeoutDueToUnexpectedAlert) {
            waitForNavigationToCompleteOnFrame(*frame, pageLoadStrategy, pageLoadTimeout, WTF::move(callback));
            return;
        }
    } else {
        if (!shouldTimeoutDueToUnexpectedAlert) {
            waitForNavigationToCompleteOnPage(*page, pageLoadStrategy, pageLoadTimeout, WTF::move(callback));
            return;
        }
    }

    // §9 Navigation.
    // 7. If the previous step completed by the session page load timeout being reached and the browser does not
    // have an active user prompt, return error with error code timeout.
    // 8. Return success with data null.
    // https://w3c.github.io/webdriver/webdriver-spec.html#dfn-wait-for-navigation-to-complete
    callback({ });
}

void WebAutomationSession::waitForNavigationToCompleteOnPage(WebPageProxy& page, Inspector::Protocol::Automation::PageLoadStrategy loadStrategy, Seconds timeout, Inspector::CommandCallback<void>&& callback, RefPtr<API::Navigation>&& navigation, SameDocumentNavigation sameDocumentNavigation)
{
    Ref pageLoadState = page.pageLoadState();

    if (loadStrategy == Inspector::Protocol::Automation::PageLoadStrategy::None || (!pageLoadState->isLoading() && !pageLoadState->hasUncommittedLoad())) {
        callback({ });
        return;
    }

    startLoadTimer(timeout);
    uint64_t callbackID = storeVoidCallback(WTF::move(callback));
    bool hasNav = !!navigation;
    uint64_t navProcessID = hasNav ? navigation->navigationID().processIdentifier().toUInt64() : 0;
    uint64_t navObjectID = hasNav ? navigation->navigationID().object().toUInt64() : 0;
    uint64_t navSeq = hasNav ? navigation->sequenceNumber() : 0;
    bool isEager = loadStrategy == Inspector::Protocol::Automation::PageLoadStrategy::Eager;
    WebKit::swiftAddPendingPageNavigationCallback(m_swiftStateID, page.identifier().toUInt64(), isEager, callbackID, hasNav, navProcessID, navObjectID, navSeq, sameDocumentNavigation == SameDocumentNavigation::Yes);
}

void WebAutomationSession::waitForNavigationToCompleteOnFrame(WebFrameProxy& frame, Inspector::Protocol::Automation::PageLoadStrategy loadStrategy, Seconds timeout, Inspector::CommandCallback<void>&& callback, LoadStarted loadStarted)
{
    bool isLoading = loadStarted == LoadStarted::Yes || frame.frameLoadState().state() != FrameLoadState::State::Finished;
    if (loadStrategy == Inspector::Protocol::Automation::PageLoadStrategy::None || !isLoading) {
        callback({ });
        return;
    }

    startLoadTimer(timeout);
    uint64_t callbackID = storeVoidCallback(WTF::move(callback));
    bool isEager = loadStrategy == Inspector::Protocol::Automation::PageLoadStrategy::Eager;
    WebKit::swiftAddPendingFrameNavigationCallback(m_swiftStateID, 0, frame.frameID().toUInt64(), isEager, callbackID);
}

void WebAutomationSession::maximizeWindowOfBrowsingContext(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle, CommandCallback<void>&& callback)
{
    auto page = webPageProxyForHandle(browsingContextHandle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    exitFullscreenWindowForPage(*page, [this, protectedThis = Ref { *this }, callback = WTF::move(callback), page = protect(page)]() mutable {
        auto& webPage = *page;
        restoreWindowForPage(webPage, [this, protectedThis, callback = WTF::move(callback), page = protect(page)]() mutable {
            maximizeWindowForPage(*page, [callback = WTF::move(callback)]() {
                callback({ });
            });
        });
    });
}

void WebAutomationSession::hideWindowOfBrowsingContext(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle, CommandCallback<void>&& callback)
{
    auto page = webPageProxyForHandle(browsingContextHandle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);
    
    exitFullscreenWindowForPage(*page, [protectedThis = Ref { *this }, callback = WTF::move(callback), page = protect(page)]() mutable {
        protectedThis->hideWindowForPage(*page, [callback = WTF::move(callback)]() mutable {
            callback({ });
        });
    });
}

void WebAutomationSession::exitFullscreenWindowForPage(WebPageProxy& page, WTF::CompletionHandler<void()>&& completionHandler)
{
#if ENABLE(FULLSCREEN_API)
    ASSERT(!m_windowStateTransitionCallback);
    RefPtr fullScreenManager = page.fullScreenManager();
    if (!fullScreenManager || !fullScreenManager->isFullScreen()) {
        completionHandler();
        return;
    }
    
    m_windowStateTransitionCallback = WTF::Function<void(WindowTransitionedToState)> { [this, protectedThis = Ref { *this }, completionHandler = WTF::move(completionHandler)](WindowTransitionedToState state) mutable {
        // If fullscreen exited and we didn't request that, just ignore it.
        if (state != WindowTransitionedToState::Unfullscreen)
            return;

        // Keep this callback in scope so completionHandler does not get destroyed before we call it.
        auto protectedCallback = WTF::move(m_windowStateTransitionCallback);
        completionHandler();
    } };
    
    fullScreenManager->requestExitFullScreen();
#else
    completionHandler();
#endif
}

void WebAutomationSession::restoreWindowForPage(WebPageProxy& page, WTF::CompletionHandler<void()>&& completionHandler)
{
    m_client->requestRestoreWindowOfPage(*this, page, WTF::move(completionHandler));
}

void WebAutomationSession::maximizeWindowForPage(WebPageProxy& page, WTF::CompletionHandler<void()>&& completionHandler)
{
    m_client->requestMaximizeWindowOfPage(*this, page, WTF::move(completionHandler));
}

void WebAutomationSession::hideWindowForPage(WebPageProxy& page, WTF::CompletionHandler<void()>&& completionHandler)
{
    m_client->requestHideWindowOfPage(*this, page, WTF::move(completionHandler));
}

#if ENABLE(WEBDRIVER_BIDI)
NODELETE static Inspector::Protocol::BidiBrowsingContext::UserPromptType toProtocolUserPromptType(API::AutomationSessionClient::JavaScriptDialogType dialogType)
{
    switch (dialogType) {
    case API::AutomationSessionClient::JavaScriptDialogType::Alert:
        return Inspector::Protocol::BidiBrowsingContext::UserPromptType::Alert;
    case API::AutomationSessionClient::JavaScriptDialogType::Confirm:
        return Inspector::Protocol::BidiBrowsingContext::UserPromptType::Confirm;
    case API::AutomationSessionClient::JavaScriptDialogType::Prompt:
        return Inspector::Protocol::BidiBrowsingContext::UserPromptType::Prompt;
    case API::AutomationSessionClient::JavaScriptDialogType::BeforeUnloadConfirm:
        return Inspector::Protocol::BidiBrowsingContext::UserPromptType::Beforeunload;
    }

    RELEASE_ASSERT_NOT_REACHED();
    return Inspector::Protocol::BidiBrowsingContext::UserPromptType::Alert;
}
#endif

void WebAutomationSession::willShowJavaScriptDialog(WebPageProxy& page, const String& message, std::optional<String>&& defaultText)
{
    // Wait until the next run loop iteration to give time for the client to show the dialog,
    // then check if the dialog is still present. If the page is loading, the dialog will block
    // the load in case of normal strategy, so we want to dispatch all pending navigation callbacks.
    // If the dialog was shown during a script execution, we want to finish the evaluateJavaScriptFunction
    // operation with an unexpected alert open error.
    RunLoop::mainSingleton().dispatch([this, protectedThis = Ref { *this }, page = protect(page), message, defaultText] {
        if (!page->hasRunningProcess() || !m_client || !m_client->isShowingJavaScriptDialogOnPage(*this, page))
            return;

#if ENABLE(WEBDRIVER_BIDI)
        std::optional<API::AutomationSessionClient::JavaScriptDialogType> apiDialogType = m_client->typeOfCurrentJavaScriptDialogOnPage(*this, page);
        auto userPromptType = toProtocolUserPromptType(apiDialogType.value_or(API::AutomationSessionClient::JavaScriptDialogType::Prompt));

        // FIXME: propagate the 'userPromptHandler' from session capabilities. <https://webkit.org/b/291666>
        auto userPromptHandlerType = Inspector::Protocol::BidiSession::UserPromptHandlerType::Accept;
        m_bidiProcessor->emitEventIfEnabled(BidiEventNames::BrowsingContext::UserPromptOpened, { handleForWebPageProxy(page) }, [&] {
            m_bidiProcessor->browsingContextDomainNotifier().userPromptOpened(handleForWebPageProxy(page), userPromptType, userPromptHandlerType, message, m_client->defaultTextOfCurrentJavaScriptDialogOnPage(*this, page).value_or(defaultText.value_or(emptyString())));
        });
#endif

        WebKit::swiftDrainForJavaScriptDialog(this, page->pageLoadState().isLoading());
    });
}
    
void WebAutomationSession::didEnterFullScreenForPage(const WebPageProxy&)
{
    if (m_windowStateTransitionCallback)
        m_windowStateTransitionCallback(WindowTransitionedToState::Fullscreen);
}

void WebAutomationSession::didExitFullScreenForPage(const WebPageProxy&)
{
    if (m_windowStateTransitionCallback)
        m_windowStateTransitionCallback(WindowTransitionedToState::Unfullscreen);
}

void WebAutomationSession::navigateBrowsingContext(const Inspector::Protocol::Automation::BrowsingContextHandle& handle, const String& url, std::optional<Inspector::Protocol::Automation::PageLoadStrategy>&& optionalPageLoadStrategy, std::optional<double>&& optionalPageLoadTimeout, CommandCallback<void>&& callback)
{
    auto page = webPageProxyForHandle(handle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    auto pageLoadStrategy = optionalPageLoadStrategy.value_or(defaultPageLoadStrategy);
    auto pageLoadTimeout = pageLoadTimeoutFromProtocol(optionalPageLoadTimeout);

    // A fragment navigation stays in the current document, and WebCore reports it with that document's
    // navigation rather than the new one, so only navigations to another document are awaited. WebCore tells
    // the two apart by the committed document's URL, not by the URL of a load that is still in flight.
    URL targetURL { url };
    Ref pageLoadState = page->pageLoadState();
    bool isFragmentNavigation = targetURL.hasFragmentIdentifier() && equalIgnoringFragmentIdentifier(targetURL, pageLoadState->url());

    RefPtr navigation = page->loadRequest(WTF::move(targetURL));
    if (isFragmentNavigation)
        navigation = nullptr;
    waitForNavigationToCompleteOnPage(*page, pageLoadStrategy, pageLoadTimeout, WTF::move(callback), WTF::move(navigation), isFragmentNavigation ? SameDocumentNavigation::Yes : SameDocumentNavigation::No);
}

// A traversal between entries of the same document (fragments, pushState) is reported with that document's
// navigation rather than the new one, like a fragment navigation, so it is awaited as one.
void WebAutomationSession::waitForHistoryTraversalToComplete(WebPageProxy& page, Inspector::Protocol::Automation::PageLoadStrategy loadStrategy, Seconds timeout, Inspector::CommandCallback<void>&& callback, RefPtr<API::Navigation>&& navigation)
{
    RefPtr fromItem = navigation ? navigation->fromItem() : nullptr;
    RefPtr targetItem = navigation ? navigation->targetItem() : nullptr;
    bool isSameDocumentNavigation = fromItem && targetItem && fromItem->mainFrameState().documentSequenceNumber == targetItem->mainFrameState().documentSequenceNumber;
    if (isSameDocumentNavigation)
        navigation = nullptr;
    waitForNavigationToCompleteOnPage(page, loadStrategy, timeout, WTF::move(callback), WTF::move(navigation), isSameDocumentNavigation ? SameDocumentNavigation::Yes : SameDocumentNavigation::No);
}

void WebAutomationSession::goBackInBrowsingContext(const Inspector::Protocol::Automation::BrowsingContextHandle& handle, std::optional<Inspector::Protocol::Automation::PageLoadStrategy>&& optionalPageLoadStrategy, std::optional<double>&& optionalPageLoadTimeout, CommandCallback<void>&& callback)
{
    auto page = webPageProxyForHandle(handle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    auto pageLoadStrategy = optionalPageLoadStrategy.value_or(defaultPageLoadStrategy);
    auto pageLoadTimeout = pageLoadTimeoutFromProtocol(optionalPageLoadTimeout);

    waitForHistoryTraversalToComplete(*page, pageLoadStrategy, pageLoadTimeout, WTF::move(callback), page->goBack());
}

void WebAutomationSession::goForwardInBrowsingContext(const Inspector::Protocol::Automation::BrowsingContextHandle& handle, std::optional<Inspector::Protocol::Automation::PageLoadStrategy>&& optionalPageLoadStrategy, std::optional<double>&& optionalPageLoadTimeout, CommandCallback<void>&& callback)
{
    auto page = webPageProxyForHandle(handle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    auto pageLoadStrategy = optionalPageLoadStrategy.value_or(defaultPageLoadStrategy);
    auto pageLoadTimeout = pageLoadTimeoutFromProtocol(optionalPageLoadTimeout);

    waitForHistoryTraversalToComplete(*page, pageLoadStrategy, pageLoadTimeout, WTF::move(callback), page->goForward());
}

// The classic waits fail with WindowNotFound or FrameNotFound when the page or frame goes away before they end.
static bool isNavigableClosedError(const String& error)
{
    return WebKit::swiftIsNavigableClosedError(error);
}

void WebAutomationSession::traverseHistoryInBrowsingContext(const Inspector::Protocol::Automation::BrowsingContextHandle& handle, int delta, CommandCallback<void>&& callback)
{
    // https://w3c.github.io/webdriver-bidi/#command-browsingContext-traverseHistory
    auto page = webPageProxyForHandle(handle);
    // https://w3c.github.io/webdriver-bidi/#get-a-navigable: a context that names no navigable is "no such frame".
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, FrameNotFound);

    if (!delta) {
        callback({ });
        return;
    }

    // The spec traverses the session history by the delta as it is; entries that script added without a user gesture
    // are not skipped, as history.go() does not skip them, so there is no entry only when the delta is out of range.
    RefPtr targetItem = page->backForwardListWrapper().itemAtDeltaFromCurrentIndex(delta, AllowSkippingBackForwardItems::No);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!targetItem, NoSuchHistoryEntry);

    // The specification returns success as soon as the traversal has started; WebKit also waits for it to finish.
    // If the page or frame goes away during that wait, the traversal has still started, so the command succeeds.
    auto completion = [callback = WTF::move(callback)](Inspector::CommandResult<void>&& result) mutable {
        if (!result && isNavigableClosedError(result.error())) {
            callback({ });
            return;
        }
        callback(WTF::move(result));
    };
    waitForHistoryTraversalToComplete(*page, defaultPageLoadStrategy, defaultPageLoadTimeout, WTF::move(completion), page->goToBackForwardItem(*targetItem));
}

void WebAutomationSession::reloadBrowsingContext(const Inspector::Protocol::Automation::BrowsingContextHandle& handle, std::optional<Inspector::Protocol::Automation::PageLoadStrategy>&& optionalPageLoadStrategy, std::optional<double>&& optionalPageLoadTimeout, CommandCallback<void>&& callback)
{
    auto page = webPageProxyForHandle(handle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    auto pageLoadStrategy = optionalPageLoadStrategy.value_or(defaultPageLoadStrategy);
    auto pageLoadTimeout = pageLoadTimeoutFromProtocol(optionalPageLoadTimeout);

    waitForNavigationToCompleteOnPage(*page, pageLoadStrategy, pageLoadTimeout, WTF::move(callback), page->reload({ }));
}

#if ENABLE(WEBDRIVER_BIDI)
static String navigationIDToProtocolString(std::optional<WebCore::NavigationIdentifier>);

RefPtr<WebFrameProxy> WebAutomationSession::frameForBidiHandles(const Inspector::Protocol::Automation::BrowsingContextHandle& pageHandle, const Inspector::Protocol::Automation::FrameHandle& frameHandle)
{
    RefPtr page = webPageProxyForHandle(pageHandle);
    if (!page)
        return nullptr;

    if (frameHandle.isEmpty())
        return page->mainFrame();

    bool frameNotFound = false;
    if (auto frameID = webFrameIDForHandle(frameHandle, frameNotFound); frameID && !frameNotFound)
        return WebFrameProxy::webFrame(*frameID);
    return nullptr;
}

void WebAutomationSession::awaitNavigationForBidi(WebPageProxy& page, WebFrameProxy& frame, uint64_t pendingNavigationID, RefPtr<API::Navigation>&& awaitedNavigation, SameDocumentNavigation sameDocumentNavigation, const String& requestedURL, Inspector::Protocol::Automation::PageLoadStrategy pageLoadStrategy, Seconds pageLoadTimeout, Inspector::CommandCallbackOf<String, String>&& callback)
{
    auto completion = [this, protectedThis = Ref { *this }, pendingNavigationID, requestedURL, callback = WTF::move(callback)](Inspector::CommandResult<void>&& result) mutable {
        auto finished = WebKit::swiftFinishBidiPendingNavigation(m_swiftStateID, pendingNavigationID);

        if (!result) {
            auto& error = result.error();
            if (isNavigableClosedError(error))
                ASYNC_FAIL_WITH_PREDEFINED_ERROR(InternalError);
            callback(makeUnexpected(WTF::move(error)));
            return;
        }

        ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(finished.getFailed(), InternalError);

        std::optional<WebCore::NavigationIdentifier> navID;
        if (finished.hasNavigationID())
            navID = WebCore::NavigationIdentifier { ObjectIdentifier<WebCore::NavigationIdentifierType>(finished.getNavObjectID()), ObjectIdentifier<WebCore::ProcessIdentifierType>(finished.getNavProcessID()) };

        callback({ { requestedURL, navigationIDToProtocolString(navID) } });
    };

    if (pageLoadStrategy == Inspector::Protocol::Automation::PageLoadStrategy::None) {
        uint64_t commitCallbackID = storeVoidCallback(WTF::move(completion));
        if (!WebKit::swiftSetBidiPendingCommitCallback(m_swiftStateID, pendingNavigationID, commitCallbackID)) {
            completeVoidCallback(commitCallbackID, String());
            return;
        }
        startLoadTimer(pageLoadTimeout);
    } else if (frame.isMainFrame())
        waitForNavigationToCompleteOnPage(page, pageLoadStrategy, pageLoadTimeout, WTF::move(completion), WTF::move(awaitedNavigation), sameDocumentNavigation);
    else
        waitForNavigationToCompleteOnFrame(frame, pageLoadStrategy, pageLoadTimeout, WTF::move(completion), LoadStarted::Yes);
}

void WebAutomationSession::navigateBrowsingContextForBidi(const Inspector::Protocol::Automation::BrowsingContextHandle& pageHandle, const Inspector::Protocol::Automation::FrameHandle& frameHandle, const String& url, Inspector::Protocol::Automation::PageLoadStrategy pageLoadStrategy, Seconds pageLoadTimeout, Inspector::CommandCallbackOf<String, String>&& callback)
{
    RefPtr frame = frameForBidiHandles(pageHandle, frameHandle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!frame, FrameNotFound);
    RefPtr page = frame->page();
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, FrameNotFound);

    URL targetURL { url };

    RefPtr<API::Navigation> awaitedNavigation;
    std::optional<WebCore::NavigationIdentifier> navigationID;
    URL committedURL = frame->url();
    if (frame->isMainFrame()) {
        Ref pageLoadState = page->pageLoadState();
        committedURL = URL { pageLoadState->url() };
    }
    bool isFragmentNavigation = targetURL.hasFragmentIdentifier() && equalIgnoringFragmentIdentifier(targetURL, committedURL);
    if (frame->isMainFrame()) {
        if (RefPtr navigation = page->loadRequest(WTF::move(targetURL))) {
            navigationID = navigation->navigationID();
            if (!isFragmentNavigation)
                awaitedNavigation = WTF::move(navigation);
        }
    } else
        frame->loadURL(targetURL);

    uint64_t pendingID = WebKit::swiftCreateBidiPendingNavigation(m_swiftStateID, frame->isMainFrame(), frame->isMainFrame() ? page->identifier().toUInt64() : 0, 0, frame->frameID().toUInt64(), navigationID.has_value(), navigationID ? navigationID->processIdentifier().toUInt64() : 0, navigationID ? navigationID->object().toUInt64() : 0, isFragmentNavigation, url, 0);

    awaitNavigationForBidi(*page, *frame, pendingID, WTF::move(awaitedNavigation), isFragmentNavigation ? SameDocumentNavigation::Yes : SameDocumentNavigation::No, url, pageLoadStrategy, pageLoadTimeout, WTF::move(callback));
}

void WebAutomationSession::reloadBrowsingContextForBidi(const Inspector::Protocol::Automation::BrowsingContextHandle& pageHandle, const Inspector::Protocol::Automation::FrameHandle& frameHandle, IgnoreCache ignoreCache, Inspector::Protocol::Automation::PageLoadStrategy pageLoadStrategy, Seconds pageLoadTimeout, Inspector::CommandCallbackOf<String, String>&& callback)
{
    RefPtr frame = frameForBidiHandles(pageHandle, frameHandle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!frame, FrameNotFound);
    RefPtr page = frame->page();
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, FrameNotFound);

    URL committedURL = frame->url();
    bool isInitialEmptyDocument = committedURL.isEmpty();
    String requestedURL = isInitialEmptyDocument ? aboutBlankURL().string() : committedURL.string();

    OptionSet<WebCore::ReloadOption> options;
    if (ignoreCache == IgnoreCache::Yes)
        options.add(WebCore::ReloadOption::FromOrigin);

    RefPtr<API::Navigation> awaitedNavigation;
    std::optional<WebCore::NavigationIdentifier> navigationID;
    if (frame->isMainFrame()) {
        RefPtr navigation = isInitialEmptyDocument ? page->loadRequest(URL { aboutBlankURL() }) : page->reload(options);
        if (navigation) {
            navigationID = navigation->navigationID();
            awaitedNavigation = WTF::move(navigation);
        }
    } else if (isInitialEmptyDocument)
        frame->loadURL(aboutBlankURL());
    else {
        Ref process = page->processContainingFrame(frame->frameID());
        process->send(Messages::WebAutomationSessionProxy::ReloadFrame(frame->frameID(), options), 0);
    }

    uint64_t pendingID = WebKit::swiftCreateBidiPendingNavigation(m_swiftStateID, frame->isMainFrame(), frame->isMainFrame() ? page->identifier().toUInt64() : 0, 0, frame->frameID().toUInt64(), navigationID.has_value(), navigationID ? navigationID->processIdentifier().toUInt64() : 0, navigationID ? navigationID->object().toUInt64() : 0, false, requestedURL, 0);

    awaitNavigationForBidi(*page, *frame, pendingID, WTF::move(awaitedNavigation), SameDocumentNavigation::No, requestedURL, pageLoadStrategy, pageLoadTimeout, WTF::move(callback));
}
#endif

void WebAutomationSession::navigationOccurredForFrame(const WebFrameProxy& frame, API::Navigation* finishedNavigation, NavigationNotification notification)
{
    bool isSameDocument = notification == NavigationNotification::SameDocumentNavigation;
    if (frame.isMainFrame()) {
        Ref page = *protect(frame.page());
        if (notification == NavigationNotification::LoadEnded)
            forgetDestroyedFrames();

        uint64_t pageID = page->identifier().toUInt64();
        uint64_t navProcID = finishedNavigation ? finishedNavigation->navigationID().processIdentifier().toUInt64() : 0;
        uint64_t navObjID = finishedNavigation ? finishedNavigation->navigationID().object().toUInt64() : 0;
        uint64_t navSeq = finishedNavigation ? finishedNavigation->sequenceNumber() : 0;
        WebKit::swiftCompletePendingPageNavigation(this, pageID, false, !!finishedNavigation, navProcID, navObjID, navSeq, true, isSameDocument);
        WebKit::swiftCompletePendingPageNavigation(this, pageID, true, !!finishedNavigation, navProcID, navObjID, navSeq, false, isSameDocument);
        m_domainNotifier->browsingContextCleared(handleForWebPageProxy(page));
    } else {
        uint64_t objID = frame.frameID().toUInt64();
        WebKit::swiftCompletePendingFrameNavigation(this, 0, objID, true);
        WebKit::swiftCompletePendingFrameNavigation(this, 0, objID, false);
    }
}

void WebAutomationSession::navigationDestroyed(const WebPageProxy& page, const API::Navigation& navigation)
{
    WebKit::swiftMarkNavigationDestroyed(this, page.identifier().toUInt64(), navigation.navigationID().processIdentifier().toUInt64(), navigation.navigationID().object().toUInt64());
}

#if ENABLE(WEBDRIVER_BIDI)
static String navigationIDToProtocolString(std::optional<WebCore::NavigationIdentifier> navigationID)
{
    if (!navigationID)
        return nullString();

    auto uuid = WTF::UUID::tryCreate(navigationID->processIdentifier().toUInt64(), navigationID->object().toUInt64());
    if (!uuid)
        return nullString();
    return uuid->toString();
}

// Protocol timestamps are integral milliseconds since the epoch (js-uint in the spec).
static double bidiTimestampNow()
{
    return std::trunc(WallTime::now().secondsSinceEpoch().milliseconds());
}
#endif

#if ENABLE(WEBDRIVER_BIDI)
// The browsing context a frame's events belong to, for matching subscriptions made with `contexts`: the frame's
// top-level context, because session.subscribe records the top-level context of each context it is given.
// The handle is only looked up, never created: a context the client has not been given a handle for cannot have been
// subscribed to.
HashSet<String> WebAutomationSession::bidiSubscriptionScopeForFrame(const WebFrameProxy& frame) const
{
    HashSet<String> scope;
    if (RefPtr page = frame.page()) {
        if (auto pageHandle = WebKit::swiftExistingHandleForPageID(m_swiftStateID, page->identifier().toUInt64()); !pageHandle.isEmpty())
            scope.add(pageHandle);
    }
    return scope;
}
#endif

void WebAutomationSession::documentLoadedForFrame(const WebFrameProxy& frame, std::optional<WebCore::NavigationIdentifier> navigationID, WallTime timestamp)
{
#if ENABLE(WEBDRIVER_BIDI)
    m_bidiProcessor->emitEventIfEnabled(BidiEventNames::BrowsingContext::DomContentLoaded, bidiSubscriptionScopeForFrame(frame), [&] {
        m_bidiProcessor->browsingContextDomainNotifier().domContentLoaded(effectiveHandleForWebFrameProxy(frame), navigationIDToProtocolString(navigationID), std::trunc(timestamp.secondsSinceEpoch().milliseconds()), frame.url().string());
    });
#endif

    if (frame.isMainFrame()) {
        Ref page = *protect(frame.page());
        RefPtr finishedNavigation = navigationID ? protect(page->navigationState())->navigation(*navigationID) : nullptr;
        WebKit::swiftCompletePendingPageNavigation(this, page->identifier().toUInt64(), true, !!finishedNavigation, finishedNavigation ? finishedNavigation->navigationID().processIdentifier().toUInt64() : 0, finishedNavigation ? finishedNavigation->navigationID().object().toUInt64() : 0, finishedNavigation ? finishedNavigation->sequenceNumber() : 0, true, false);
#if ENABLE(WEBDRIVER_MOUSE_INTERACTIONS)
        resetMouseState();
#endif
    } else
        WebKit::swiftCompletePendingFrameNavigation(this, 0, frame.frameID().toUInt64(), true);
}

void WebAutomationSession::loadCompletedForFrame(const WebFrameProxy& frame, std::optional<WebCore::NavigationIdentifier> navigationID, WallTime timestamp)
{
#if ENABLE(WEBDRIVER_BIDI)
    m_bidiProcessor->emitEventIfEnabled(BidiEventNames::BrowsingContext::Load, bidiSubscriptionScopeForFrame(frame), [&] {
        m_bidiProcessor->browsingContextDomainNotifier().load(effectiveHandleForWebFrameProxy(frame), navigationIDToProtocolString(navigationID), std::trunc(timestamp.secondsSinceEpoch().milliseconds()), frame.url().string());
    });
#endif
}

void WebAutomationSession::inspectorFrontendLoaded(const WebPageProxy& page)
{
    if (auto callback = m_pendingInspectorCallbacksPerPage.take(page.identifier()))
        callback({ });
}

void WebAutomationSession::mouseEventsFlushedForPage(const WebPageProxy& page)
{
#if ENABLE(WEBDRIVER_MOUSE_INTERACTIONS)
    if (uint64_t id = WebKit::swiftTakePendingFlushCallback(m_swiftStateID, 0, page.identifier().toUInt64()))
        completeVoidCallback(id, String());
#else
    UNUSED_PARAM(page);
#endif
}

void WebAutomationSession::keyboardEventsFlushedForPage(const WebPageProxy& page)
{
#if ENABLE(WEBDRIVER_KEYBOARD_INTERACTIONS)
    if (uint64_t id = WebKit::swiftTakePendingFlushCallback(m_swiftStateID, 1, page.identifier().toUInt64()))
        completeVoidCallback(id, String());
#else
    UNUSED_PARAM(page);
#endif
}

void WebAutomationSession::wheelEventsFlushedForPage(const WebPageProxy& page)
{
#if ENABLE(WEBDRIVER_WHEEL_INTERACTIONS)
    if (uint64_t id = WebKit::swiftTakePendingFlushCallback(m_swiftStateID, 2, page.identifier().toUInt64()))
        completeVoidCallback(id, String());
#else
    UNUSED_PARAM(page);
#endif
}

#if ENABLE(WEBDRIVER_BIDI)
void WebAutomationSession::didCreatePage(WebPageProxy& page)
{
    m_bidiProcessor->browserAgent().didCreatePage(page);
    m_bidiProcessor->emulationAgent().didCreatePage(page);
    emitContextCreatedEvent(page);
}

void WebAutomationSession::navigationStartedForFrame(const WebFrameProxy& frame, std::optional<WebCore::NavigationIdentifier> navigationID)
{
    RefPtr page = frame.page();
    WebKit::swiftRecordNavigationIDForPendingBidiNavigation(m_swiftStateID, frame.isMainFrame(), !!page, page ? page->identifier().toUInt64() : 0, 0, frame.frameID().toUInt64(), navigationID.has_value(), navigationID ? navigationID->processIdentifier().toUInt64() : 0, navigationID ? navigationID->object().toUInt64() : 0);

    m_bidiProcessor->emitEventIfEnabled(BidiEventNames::BrowsingContext::NavigationStarted, bidiSubscriptionScopeForFrame(frame), [&] {
        m_bidiProcessor->browsingContextDomainNotifier().navigationStarted(effectiveHandleForWebFrameProxy(frame), navigationIDToProtocolString(navigationID), bidiTimestampNow(), frame.url().string());
    });
}

void WebAutomationSession::navigationCommittedForFrame(const WebFrameProxy& frame, std::optional<WebCore::NavigationIdentifier> navigationID)
{
    auto frameHandle = effectiveHandleForWebFrameProxy(frame);
    m_bidiProcessor->emitEventIfEnabled(BidiEventNames::BrowsingContext::NavigationCommitted, bidiSubscriptionScopeForFrame(frame), [&] {
        m_bidiProcessor->browsingContextDomainNotifier().navigationCommitted(frameHandle, navigationIDToProtocolString(navigationID), bidiTimestampNow(), frame.url().string());
    });

    RefPtr page = frame.page();
    if (page)
        m_bidiProcessor->scriptAgent().executePreloadScriptsForContext(handleForWebPageProxy(*page), frame.isMainFrame() ? emptyString() : frameHandle);

    WebKit::swiftCompleteBidiCommitWaitsForCommitted(this, frame.isMainFrame(), !!page, page ? page->identifier().toUInt64() : 0, 0, frame.frameID().toUInt64(), navigationID.has_value(), navigationID ? navigationID->processIdentifier().toUInt64() : 0, navigationID ? navigationID->object().toUInt64() : 0);
}

void WebAutomationSession::navigationFailedForFrame(const WebFrameProxy& frame, std::optional<WebCore::NavigationIdentifier> navigationID)
{
    m_bidiProcessor->emitEventIfEnabled(BidiEventNames::BrowsingContext::NavigationFailed, bidiSubscriptionScopeForFrame(frame), [&] {
        m_bidiProcessor->browsingContextDomainNotifier().navigationFailed(effectiveHandleForWebFrameProxy(frame), navigationIDToProtocolString(navigationID), bidiTimestampNow(), frame.url().string());
    });

    RefPtr page = frame.page();
    WebKit::swiftMarkBidiNavigationFailed(this, frame.isMainFrame(), !!page, page ? page->identifier().toUInt64() : 0, 0, frame.frameID().toUInt64(), navigationID.has_value(), navigationID ? navigationID->processIdentifier().toUInt64() : 0, navigationID ? navigationID->object().toUInt64() : 0);
}

void WebAutomationSession::navigationAbortedForFrame(const WebFrameProxy& frame, std::optional<WebCore::NavigationIdentifier> navigationID)
{
    m_bidiProcessor->emitEventIfEnabled(BidiEventNames::BrowsingContext::NavigationAborted, bidiSubscriptionScopeForFrame(frame), [&] {
        m_bidiProcessor->browsingContextDomainNotifier().navigationAborted(effectiveHandleForWebFrameProxy(frame), navigationIDToProtocolString(navigationID), bidiTimestampNow(), frame.url().string());
    });

    if (navigationID) {
        RefPtr page = frame.page();
        WebKit::swiftCompleteBidiCommitWaitsForNavID(this, frame.isMainFrame(), !!page, page ? page->identifier().toUInt64() : 0, 0, frame.frameID().toUInt64(), navigationID->processIdentifier().toUInt64(), navigationID->object().toUInt64());
    }
}

void WebAutomationSession::fragmentNavigatedForFrame(const WebFrameProxy& frame, std::optional<WebCore::NavigationIdentifier> navigationID)
{
    RefPtr page = frame.page();
    WebKit::swiftRecordNavigationIDForPendingBidiNavigation(m_swiftStateID, frame.isMainFrame(), !!page, page ? page->identifier().toUInt64() : 0, 0, frame.frameID().toUInt64(), navigationID.has_value(), navigationID ? navigationID->processIdentifier().toUInt64() : 0, navigationID ? navigationID->object().toUInt64() : 0);

    m_bidiProcessor->emitEventIfEnabled(BidiEventNames::BrowsingContext::FragmentNavigated, bidiSubscriptionScopeForFrame(frame), [&] {
        m_bidiProcessor->browsingContextDomainNotifier().fragmentNavigated(effectiveHandleForWebFrameProxy(frame), navigationIDToProtocolString(navigationID), bidiTimestampNow(), frame.url().string());
    });

    if (navigationID)
        WebKit::swiftCompleteBidiCommitWaitsForNavID(this, frame.isMainFrame(), !!page, page ? page->identifier().toUInt64() : 0, 0, frame.frameID().toUInt64(), navigationID->processIdentifier().toUInt64(), navigationID->object().toUInt64());
}

void WebAutomationSession::historyUpdatedForFrame(const WebFrameProxy& frame)
{
    m_bidiProcessor->emitEventIfEnabled(BidiEventNames::BrowsingContext::HistoryUpdated, bidiSubscriptionScopeForFrame(frame), [&] {
        m_bidiProcessor->browsingContextDomainNotifier().historyUpdated(effectiveHandleForWebFrameProxy(frame), bidiTimestampNow(), frame.url().string());
    });
}

bool WebAutomationSession::sameDocumentNavigationOccurredForFrame(const WebFrameProxy& frame, SameDocumentNavigationType navigationType, std::optional<WebCore::NavigationIdentifier> navigationID, const URL& previousURL)
{
    bool reported = true;
    switch (navigationType) {
    case SameDocumentNavigationType::AnchorNavigation: {
        auto reportedNavigationID = navigationID;
        RefPtr page = frame.page();
        auto found = WebKit::swiftFindPendingFragmentNavigationID(m_swiftStateID, frame.isMainFrame(), !!page, page ? page->identifier().toUInt64() : 0, 0, frame.frameID().toUInt64());
        if (found.getFound())
            reportedNavigationID = WebCore::NavigationIdentifier { ObjectIdentifier<WebCore::NavigationIdentifierType>(found.getObjectID()), ObjectIdentifier<WebCore::ProcessIdentifierType>(found.getProcessID()) };
        fragmentNavigatedForFrame(frame, reportedNavigationID);
        break;
    }
    case SameDocumentNavigationType::SessionStatePush:
    case SameDocumentNavigationType::SessionStateReplace:
        historyUpdatedForFrame(frame);
        break;
    case SameDocumentNavigationType::SessionStatePop: {
        const URL& url = frame.url();
        bool isFragmentNavigation = equalIgnoringFragmentIdentifier(url, previousURL) && !equalRespectingNullity(url.fragmentIdentifier(), previousURL.fragmentIdentifier());
        if (isFragmentNavigation)
            reported = false;
        else
            historyUpdatedForFrame(frame);
        break;
    }
    }

    if (reported) {
        RefPtr page = frame.page();
        WebKit::swiftCompleteBidiFragmentCommitWaits(this, frame.isMainFrame(), !!page, page ? page->identifier().toUInt64() : 0, 0, frame.frameID().toUInt64());
    }
    return reported;
}

void WebAutomationSession::emitContextCreatedEvent(const WebPageProxy& page)
{
    if (RefPtr mutablePage = WebProcessProxy::webPage(page.identifier())) {
        mutablePage->getAllFrames([this, protectedThis = Ref { *this }, pageID = page.identifier()](std::optional<FrameTreeNodeData>&& tree) {
            RefPtr page = WebProcessProxy::webPage(pageID);
            if (!page)
                return;

            if (tree)
                recursivelyEmitContextCreatedEvent(*tree, std::nullopt);
        });
    }
}

static std::pair<String, String> getClientWindowAndUserContext(const WebPageProxy& page)
{
    String clientWindow = makeString(page.identifier().toUInt64());
    String userContext = "default"_s;
    // FIXME: https://bugs.webkit.org/show_bug.cgi?id=281941 - Add support for reporting user context
    return { clientWindow, userContext };
}

WebPageProxy* WebAutomationSession::getOpenerPage(const WebPageProxy& page)
{
    if (auto openerFrameID = page.openerFrameIdentifier()) {
        if (RefPtr openerFrame = WebFrameProxy::webFrame(*openerFrameID))
            return openerFrame->page();
    }
    return nullptr;
}

void WebAutomationSession::didCreateFrame(const WebFrameProxy& frame)
{
    effectiveHandleForWebFrameProxy(frame);
#if ENABLE(WEBDRIVER_BIDI)
    contextCreatedForFrame(frame);
#endif
}

void WebAutomationSession::willDestroyFrame(const WebFrameProxy& frame)
{
#if ENABLE(WEBDRIVER_BIDI)
    contextDestroyedForFrame(frame);
#endif
}

void WebAutomationSession::contextCreatedForFrame(const WebFrameProxy& frame)
{
    auto frameHandle = effectiveHandleForWebFrameProxy(frame);
    auto url = frame.url().string();
    String parentHandle = "null"_s;
    if (RefPtr parentFrame = frame.parentFrame())
        parentHandle = effectiveHandleForWebFrameProxy(*parentFrame);

    // FIXME: https://bugs.webkit.org/show_bug.cgi?id=281941 - Add support for reporting clientWindow for frames
    String clientWindow = "unknown-window"_s;
    String userContext = "default"_s;

    if (RefPtr page = frame.page()) {
        auto [windowId, contextId] = getClientWindowAndUserContext(*page);
        clientWindow = windowId;
        userContext = contextId;
    }

    m_bidiProcessor->emitEventIfEnabled(BidiEventNames::BrowsingContext::ContextCreated, bidiSubscriptionScopeForFrame(frame), [&] {
        m_bidiProcessor->browsingContextDomainNotifier().contextCreated(frameHandle, url, "null"_s, parentHandle, JSON::ArrayOf<Inspector::Protocol::BidiBrowsingContext::Info>::create(), clientWindow, userContext);
    });
}

void WebAutomationSession::recursivelyEmitContextCreatedEvent(const FrameTreeNodeData& tree, std::optional<String>&& parentContext)
{
    RefPtr frame = WebFrameProxy::webFrame(tree.info.frameID);
    if (!frame)
        return;

    RefPtr page = frame->page();
    if (!page)
        return;

    String contextHandle;
    String originalOpenerHandle = "null"_s;

    if (frame->isMainFrame()) {
        contextHandle = handleForWebPageProxy(*page);
        if (RefPtr openerPage = this->getOpenerPage(*page))
            originalOpenerHandle = handleForWebPageProxy(*openerPage);
    } else
        contextHandle = handleForWebFrameID(tree.info.frameID);

    String url = tree.info.request.url().string();
    auto [clientWindow, userContext] = getClientWindowAndUserContext(*page);
    auto children = JSON::ArrayOf<Inspector::Protocol::BidiBrowsingContext::Info>::create();
    // FIXME: Use JSON null instead of string "null" when Inspector::Protocol supports RefPtr<String> or std::optional<String>
    String parentContextHandle = parentContext.value_or("null"_s);

    m_bidiProcessor->emitEventIfEnabled(BidiEventNames::BrowsingContext::ContextCreated, bidiSubscriptionScopeForFrame(*frame), [&] {
        m_bidiProcessor->browsingContextDomainNotifier().contextCreated(contextHandle, url, originalOpenerHandle, parentContextHandle, WTF::move(children), clientWindow, userContext);
    });

    for (const auto& child : borrow(tree.children))
        recursivelyEmitContextCreatedEvent(child, contextHandle);
}

void WebAutomationSession::contextDestroyedForPage(const WebPageProxy& page)
{
    auto contextHandle = handleForWebPageProxy(page);
    auto url = page.currentURL();

    String parentContext = "null"_s;
    if (RefPtr mainFrame = page.mainFrame()) {
        if (RefPtr parentFrame = mainFrame->parentFrame())
            parentContext = effectiveHandleForWebFrameProxy(*parentFrame);
    }

    String originalOpenerHandle = "null"_s;
    if (RefPtr openerPage = this->getOpenerPage(page))
        originalOpenerHandle = handleForWebPageProxy(*openerPage);

    auto [clientWindow, userContext] = getClientWindowAndUserContext(page);

    // Ensure the active realm is destroyed even if the WebProcess terminates first.
    m_bidiProcessor->scriptAgent().removeDedicatedWorkerRealmsForBrowsingContext(contextHandle);
    if (auto realmID = m_bidiProcessor->scriptAgent().realmIdentifierForBrowsingContext(contextHandle))
        m_bidiProcessor->scriptAgent().notifyRealmDestroyedFromBrowsingContext(*realmID, contextHandle);

    m_bidiProcessor->emitEventIfEnabled(BidiEventNames::BrowsingContext::ContextDestroyed, { handleForWebPageProxy(page) }, [&] {
        m_bidiProcessor->browsingContextDomainNotifier().contextDestroyed(contextHandle, url, originalOpenerHandle, parentContext, JSON::ArrayOf<Inspector::Protocol::BidiBrowsingContext::Info>::create(), clientWindow, userContext);
    });

    WebKit::swiftRemovePageHandle(m_swiftStateID, page.identifier().toUInt64(), contextHandle);
}

void WebAutomationSession::contextDestroyedForFrame(const WebFrameProxy& frame)
{
    auto contextHandle = effectiveHandleForWebFrameProxy(frame);
    auto url = frame.url().string();
    String parentHandle = "null"_s;
    if (RefPtr parentFrame = frame.parentFrame())
        parentHandle = effectiveHandleForWebFrameProxy(*parentFrame);

    String clientWindow = "unknown-window"_s;
    String userContext = "default"_s;

    if (RefPtr page = frame.page()) {
        auto [windowId, contextId] = getClientWindowAndUserContext(*page);
        clientWindow = windowId;
        userContext = contextId;
    }

    m_bidiProcessor->emitEventIfEnabled(BidiEventNames::BrowsingContext::ContextDestroyed, bidiSubscriptionScopeForFrame(frame), [&] {
        m_bidiProcessor->browsingContextDomainNotifier().contextDestroyed(contextHandle, url, "null"_s, parentHandle, JSON::ArrayOf<Inspector::Protocol::BidiBrowsingContext::Info>::create(), clientWindow, userContext);
    });

    // Note: Frame handle cleanup is done by didDestroyFrame(), so we don't duplicate that here
}

void WebAutomationSession::setViewportForPage(WebPageProxy& page, std::optional<int> width, std::optional<int> height, std::optional<double> devicePixelRatio, CommandCallback<void>&& callback)
{
    auto setDevicePixelRatioAndComplete = [protectedPage = Ref { page }, devicePixelRatio, callback = WTF::move(callback)]() mutable {
        if (devicePixelRatio) {
            protectedPage->setCustomDeviceScaleFactor(*devicePixelRatio, [callback = WTF::move(callback)]() mutable {
                callback({ });
            });
            return;
        }
        callback({ });
    };

    if (width && height) {
        page.getWindowFrameWithCallback([protectedPage = Ref { page }, width, height, setDevicePixelRatioAndComplete = WTF::move(setDevicePixelRatioAndComplete)](WebCore::FloatRect originalFrame) mutable {
            WebCore::FloatRect newFrame = WebCore::FloatRect(originalFrame.location(), WebCore::FloatSize(*width, *height));
            if (newFrame != originalFrame)
                protectedPage->setWindowFrame(newFrame);
            setDevicePixelRatioAndComplete();
        });
    } else
        setDevicePixelRatioAndComplete();
}

#endif

void WebAutomationSession::clearNetworkInterceptionForAllPages()
{
    // The intercepts of a session end with it. Other consumers, such as Web Inspector, keep theirs.
    RefPtr processPool = m_processPool;
    if (!processPool)
        return;

    for (Ref process : borrow(processPool->processes()).get()) {
        for (Ref page : process->pages()) {
            if (page->isControlledByAutomation())
                page->setNetworkInterceptPatterns(Inspector::NetworkInterceptOwner::Automation, { }, [] { });
        }
    }
}

void WebAutomationSession::willClosePage(const WebPageProxy& page)
{
#if ENABLE(REMOTE_INSPECTOR)
    disconnectInspectorPassthroughChannel(page.identifier());
#endif

    String handle = handleForWebPageProxy(page);
    m_domainNotifier->browsingContextCleared(handle);

    auto pendingFrameKeys = WebKit::swiftDrainAllPendingNavigationFrameKeys(m_swiftStateID);
    auto ownedFrameKeys = WebKit::swiftCreateUInt64List();
    for (swift::Int i = 0; i + 1 < pendingFrameKeys.getCount(); i += 2) {
        FrameIdentifier frameID { pendingFrameKeys.valueAt(i + 1) };
        RefPtr frame = WebFrameProxy::webFrame(frameID);
        if (!frame || frame->page() == &page) {
            ownedFrameKeys.append(pendingFrameKeys.valueAt(i));
            ownedFrameKeys.append(pendingFrameKeys.valueAt(i + 1));
        }
    }

    WebKit::swiftDrainPageCloseNavigationCallbacks(this, page.identifier().toUInt64(), WTF::move(ownedFrameKeys));

#if ENABLE(WEBDRIVER_BIDI)
    contextDestroyedForPage(page);
    m_bidiProcessor->inputAgent().willClosePage(handle);
#endif

    auto trackedFrameKeys = WebKit::swiftAllTrackedFrameKeys(m_swiftStateID);
    for (swift::Int i = 0; i + 1 < trackedFrameKeys.getCount(); i += 2) {
        FrameIdentifier frameID { trackedFrameKeys.valueAt(i + 1) };
        RefPtr frame = WebFrameProxy::webFrame(frameID);
        if (!frame || frame->page() == &page)
            didDestroyFrame(frameID);
    }

    // After the context is reported destroyed, so that browsingContext.close replies after its contextDestroyed event.
    WebKit::swiftCompletePendingCloseCallbacks(this, page.identifier().toUInt64());

    // Cancel pending interactions on this page. By providing an error, this will cause subsequent
    // actions to be aborted and the SimulatedInputDispatcher::run() call will unwind and fail.
    auto windowNotFound = STRING_FOR_PREDEFINED_ERROR_NAME(WindowNotFound);
#if ENABLE(WEBDRIVER_MOUSE_INTERACTIONS)
    if (uint64_t id = WebKit::swiftTakePendingFlushCallback(m_swiftStateID, 0, page.identifier().toUInt64()))
        completeVoidCallback(id, windowNotFound);
#endif
#if ENABLE(WEBDRIVER_KEYBOARD_INTERACTIONS)
    if (uint64_t id = WebKit::swiftTakePendingFlushCallback(m_swiftStateID, 1, page.identifier().toUInt64()))
        completeVoidCallback(id, windowNotFound);
#endif
#if ENABLE(WEBDRIVER_WHEEL_INTERACTIONS)
    if (uint64_t id = WebKit::swiftTakePendingFlushCallback(m_swiftStateID, 2, page.identifier().toUInt64()))
        completeVoidCallback(id, windowNotFound);
#endif

#if ENABLE(WEBDRIVER_ACTIONS_API)
    // Then tell the input dispatcher to cancel so timers are stopped, and let it go out of scope.
    if (auto inputDispatcher = m_inputDispatchersByPage.take(page.identifier()))
        inputDispatcher->cancel(AUTOMATION_COMMAND_ERROR_WITH_NAME(WindowNotFound));
#endif

#if ENABLE(WEBDRIVER_BIDI)
    m_bidiProcessor->browserAgent().willClosePage(page);
#endif
}

void WebAutomationSession::handleRunOpenPanel(const WebPageProxy& page, const WebFrameProxy&, const API::OpenPanelParameters& parameters, WebOpenPanelResultListenerProxy& resultListener)
{
    String browsingContextHandle = handleForWebPageProxy(page);

    StringVector allowedMIMETypes;
    auto acceptMIMETypes = parameters.acceptMIMETypes();
    for (RefPtr type : acceptMIMETypes->elementsOfType<API::String>())
        allowedMIMETypes.append(type->string());

    StringVector allowedFileExtensions;
    auto acceptFileExtensions = parameters.acceptFileExtensions();
    for (RefPtr type : acceptFileExtensions->elementsOfType<API::String>())
        allowedFileExtensions.append(type->string());

    auto selection = WebKit::swiftEvaluateOpenPanelSelection(m_swiftStateID, parameters.allowMultipleFiles(), WTF::move(allowedMIMETypes), WTF::move(allowedFileExtensions));
    if (selection.getShouldCancel()) {
        resultListener.cancel();
        m_domainNotifier->fileChooserDismissed(browsingContextHandle, true, { });
        return;
    }

    Ref<JSON::ArrayOf<String>> selectedFiles = JSON::ArrayOf<String>::create();
    Vector<String> selectedPaths;
    selectedPaths.reserveInitialCapacity(selection.getFileCount());
    for (swift::Int i = 0; i < selection.getFileCount(); ++i) {
        String filename = selection.fileAt(i);
        selectedFiles->addItem(filename);
        selectedPaths.append(WTF::move(filename));
    }

    resultListener.chooseFiles(selectedPaths);

    m_domainNotifier->fileChooserDismissed(browsingContextHandle, false, WTF::move(selectedFiles));
}

void WebAutomationSession::evaluateJavaScriptFunction(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle, const Inspector::Protocol::Automation::FrameHandle& frameHandle, const String& function, Ref<JSON::Array>&& arguments, std::optional<bool>&& expectsImplicitCallbackArgument, std::optional<bool>&& forceUserGesture, std::optional<double>&& callbackTimeout, Inspector::CommandCallback<String>&& callback)
{
    evaluateJavaScriptFunction(browsingContextHandle, frameHandle, function, WTF::move(arguments), WTF::move(expectsImplicitCallbackArgument), WTF::move(forceUserGesture), WTF::move(callbackTimeout), UserPromptEndsEvaluation::Yes, WTF::move(callback));
}

void WebAutomationSession::evaluateJavaScriptFunctionForBidi(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle, const Inspector::Protocol::Automation::FrameHandle& frameHandle, const String& function, Ref<JSON::Array>&& arguments, std::optional<bool>&& forceUserGesture, Inspector::CommandCallback<String>&& callback)
{
    evaluateJavaScriptFunction(browsingContextHandle, frameHandle, function, WTF::move(arguments), false, WTF::move(forceUserGesture), std::nullopt, UserPromptEndsEvaluation::No, WTF::move(callback));
}

void WebAutomationSession::evaluateJavaScriptFunction(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle, const Inspector::Protocol::Automation::FrameHandle& frameHandle, const String& function, Ref<JSON::Array>&& arguments, std::optional<bool>&& expectsImplicitCallbackArgument, std::optional<bool>&& forceUserGesture, std::optional<double>&& callbackTimeout, UserPromptEndsEvaluation userPromptEndsEvaluation, Inspector::CommandCallback<String>&& callback)
{
    auto page = webPageProxyForHandle(browsingContextHandle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    bool frameNotFound = false;
    auto frameID = webFrameIDForHandle(frameHandle, frameNotFound);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(frameNotFound, WindowNotFound);

    auto argumentsVector = WTF::map(arguments.get(), [](auto& argument) {
        return argument->asString();
    });

    int32_t bucket = userPromptEndsEvaluation == UserPromptEndsEvaluation::Yes ? 0 : 1;
    uint64_t callbackID = storeStringCallback(WTF::move(callback));
    WebKit::swiftRegisterEvaluateCallback(m_swiftStateID, bucket, callbackID);

    page->sendWithAsyncReplyToProcessContainingFrameWithoutDestinationIdentifier(frameID, Messages::WebAutomationSessionProxy::EvaluateJavaScriptFunction(page->webPageIDInProcessForFrame(frameID), frameID, function, argumentsVector, expectsImplicitCallbackArgument.value_or(false), forceUserGesture.value_or(false), WTF::move(callbackTimeout)), CompletionHandler<void(String&&, String&&)> { [protectedThis = Ref { *this }, callbackID, bucket](String&& result, String&& errorType) {
        if (!WebKit::swiftTakeEvaluateCallback(protectedThis->m_swiftStateID, bucket, callbackID))
            return;

        if (!errorType.isEmpty()) {
            protectedThis->completeStringCallback(callbackID, String(), STRING_FOR_PREDEFINED_ERROR_MESSAGE_AND_DETAILS(errorType, result));
            return;
        }

        protectedThis->completeStringCallback(callbackID, WTF::move(result), String());
    } });
}

void WebAutomationSession::resolveChildFrameHandle(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle, const Inspector::Protocol::Automation::FrameHandle& frameHandle, std::optional<int>&& optionalOrdinal, const String& optionalName, const Inspector::Protocol::Automation::NodeHandle& optionalNodeHandle, CommandCallback<String>&& callback)
{
    bool hasNoChildFrameSpecifier = !optionalOrdinal && !optionalName && !optionalNodeHandle;
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS_IF(hasNoChildFrameSpecifier, MissingParameter, "Command must specify a child frame by ordinal, name, or element handle."_s);

    auto page = webPageProxyForHandle(browsingContextHandle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    bool frameNotFound = false;
    auto frameID = webFrameIDForHandle(frameHandle, frameNotFound);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(frameNotFound, WindowNotFound);

    WTF::CompletionHandler<void(std::optional<String>&&, std::optional<FrameIdentifier>&&)> completionHandler = [this, protectedThis = Ref { *this }, callback = WTF::move(callback)](std::optional<String>&& optionalError, std::optional<FrameIdentifier>&& frameID) mutable {
        ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF_SET(optionalError);

        callback(handleForWebFrameID(frameID));
    };

    if (!!optionalNodeHandle) {
        page->sendWithAsyncReplyToProcessContainingFrameWithoutDestinationIdentifier(frameID, Messages::WebAutomationSessionProxy::ResolveChildFrameWithNodeHandle(page->webPageIDInProcessForFrame(frameID), frameID, optionalNodeHandle), WTF::move(completionHandler));
        return;
    }

    if (!!optionalName) {
        page->sendWithAsyncReplyToProcessContainingFrameWithoutDestinationIdentifier(frameID, Messages::WebAutomationSessionProxy::ResolveChildFrameWithName(page->webPageIDInProcessForFrame(frameID), frameID, optionalName), WTF::move(completionHandler));
        return;
    }

    if (optionalOrdinal) {
        page->sendWithAsyncReplyToProcessContainingFrameWithoutDestinationIdentifier(frameID, Messages::WebAutomationSessionProxy::ResolveChildFrameWithOrdinal(page->webPageIDInProcessForFrame(frameID), frameID, *optionalOrdinal), WTF::move(completionHandler));
        return;
    }

    ASSERT_NOT_REACHED();
}

void WebAutomationSession::resolveParentFrameHandle(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle, const Inspector::Protocol::Automation::FrameHandle& frameHandle, CommandCallback<String>&& callback)
{
    auto page = webPageProxyForHandle(browsingContextHandle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    bool frameNotFound = false;
    auto frameID = webFrameIDForHandle(frameHandle, frameNotFound);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(frameNotFound, WindowNotFound);

    WTF::CompletionHandler<void(std::optional<String>&&, std::optional<FrameIdentifier>&&)> completionHandler = [this, protectedThis = Ref { *this }, callback = WTF::move(callback)](std::optional<String>&& optionalError, std::optional<FrameIdentifier>&& frameID) mutable {
        ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF_SET(optionalError);

        callback(handleForWebFrameID(frameID));
    };

    page->sendWithAsyncReplyToProcessContainingFrameWithoutDestinationIdentifier(frameID, Messages::WebAutomationSessionProxy::ResolveParentFrame(page->webPageIDInProcessForFrame(frameID), frameID), WTF::move(completionHandler));
}

NODELETE static std::optional<CoordinateSystem> protocolStringToCoordinateSystem(Inspector::Protocol::Automation::CoordinateSystem coordinateSystem)
{
    switch (coordinateSystem) {
    case Inspector::Protocol::Automation::CoordinateSystem::Page:
        return CoordinateSystem::Page;

    case Inspector::Protocol::Automation::CoordinateSystem::Viewport:
    case Inspector::Protocol::Automation::CoordinateSystem::LayoutViewport:
        return CoordinateSystem::LayoutViewport;
    }

    ASSERT_NOT_REACHED();
    return std::nullopt;
}

// For an element in an out-of-process iframe, WebAutomationSessionProxy::computeElementLayout()
// reaches main frame coordinates using ancestor frame geometry that other processes sync to it
// during their rendering updates. A scroll or layout in an ancestor that hasn't been through a
// rendering update yet would be missed, and the reported point would not match what the main
// frame's process hit tests when the click is dispatched. Force a presentation update in every
// process first. Each one broadcasts its geometry before acknowledging the update, so the frame's
// process receives it ahead of ComputeElementLayout.
static void sendComputeElementLayout(WebPageProxy& page, std::optional<WebCore::FrameIdentifier> frameID, const Inspector::Protocol::Automation::NodeHandle& nodeHandle, bool scrollIntoViewIfNeeded, CoordinateSystem coordinateSystem, NodeHandleKind nodeHandleKind, WTF::CompletionHandler<void(std::optional<String>&&, WebCore::FloatRect&&, std::optional<WebCore::IntPoint>&&, bool)>&& completionHandler)
{
    auto send = [page = protect(page), frameID, nodeHandle, scrollIntoViewIfNeeded, coordinateSystem, nodeHandleKind, completionHandler = WTF::move(completionHandler)] mutable {
        page->sendWithAsyncReplyToProcessContainingFrameWithoutDestinationIdentifier(frameID, Messages::WebAutomationSessionProxy::ComputeElementLayout(page->webPageIDInProcessForFrame(frameID), frameID, nodeHandle, scrollIntoViewIfNeeded, coordinateSystem, nodeHandleKind == NodeHandleKind::SharedReference), WTF::move(completionHandler));
    };

    RefPtr frame = WebFrameProxy::webFrame(frameID);
    if (!frame || frame->rootFrame()->isMainFrame())
        return send();

    page.callAfterNextPresentationUpdate(WTF::move(send));
}

void WebAutomationSession::computeElementLayout(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle, const Inspector::Protocol::Automation::FrameHandle& frameHandle, const Inspector::Protocol::Automation::NodeHandle& nodeHandle, std::optional<bool>&& optionalScrollIntoViewIfNeeded, Inspector::Protocol::Automation::CoordinateSystem coordinateSystemValue, CommandCallbackOf<Ref<Inspector::Protocol::Automation::Rect>, RefPtr<Inspector::Protocol::Automation::Point>, bool>&& callback)
{
    auto page = webPageProxyForHandle(browsingContextHandle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    bool frameNotFound = false;
    auto frameID = webFrameIDForHandle(frameHandle, frameNotFound);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(frameNotFound, WindowNotFound);

    std::optional<CoordinateSystem> coordinateSystem = protocolStringToCoordinateSystem(coordinateSystemValue);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS_IF(!coordinateSystem, InvalidParameter, "The parameter 'coordinateSystem' is invalid."_s);

    WTF::CompletionHandler<void(std::optional<String>&&, WebCore::FloatRect&&, std::optional<WebCore::IntPoint>&&, bool)> completionHandler = [callback = WTF::move(callback)](std::optional<String> optionalError, WebCore::FloatRect rect, std::optional<WebCore::IntPoint> inViewCenterPoint, bool isObscured) mutable {
        ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF_SET(optionalError);

        auto originObject = Inspector::Protocol::Automation::Point::create()
            .setX(rect.x())
            .setY(rect.y())
            .release();

        auto sizeObject = Inspector::Protocol::Automation::Size::create()
            .setWidth(rect.width())
            .setHeight(rect.height())
            .release();

        auto rectObject = Inspector::Protocol::Automation::Rect::create()
            .setOrigin(WTF::move(originObject))
            .setSize(WTF::move(sizeObject))
            .release();

        if (!inViewCenterPoint) {
            callback({ { WTF::move(rectObject), nullptr, isObscured } });
            return;
        }

        auto inViewCenterPointObject = Inspector::Protocol::Automation::Point::create()
            .setX(inViewCenterPoint.value().x())
            .setY(inViewCenterPoint.value().y())
            .release();

        callback({ { WTF::move(rectObject), WTF::move(inViewCenterPointObject), isObscured } });
    };

    bool scrollIntoViewIfNeeded = optionalScrollIntoViewIfNeeded && *optionalScrollIntoViewIfNeeded;
    sendComputeElementLayout(*page, frameID, nodeHandle, scrollIntoViewIfNeeded, *coordinateSystem, NodeHandleKind::WebElementReference, WTF::move(completionHandler));
}

void WebAutomationSession::getComputedRole(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle, const Inspector::Protocol::Automation::FrameHandle& frameHandle, const Inspector::Protocol::Automation::NodeHandle& nodeHandle, CommandCallback<String>&& callback)
{
    auto page = webPageProxyForHandle(browsingContextHandle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    bool frameNotFound = false;
    auto frameID = webFrameIDForHandle(frameHandle, frameNotFound);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(frameNotFound, WindowNotFound);

    WTF::CompletionHandler<void(std::optional<String>&&, std::optional<String>&&)> completionHandler = [callback = WTF::move(callback)](std::optional<String>&& optionalError, std::optional<String>&& role) mutable {
        ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF_SET(optionalError);

        callback(*role);
    };

    page->sendWithAsyncReplyToProcessContainingFrameWithoutDestinationIdentifier(frameID, Messages::WebAutomationSessionProxy::GetComputedRole(page->webPageIDInProcessForFrame(frameID), frameID, nodeHandle), WTF::move(completionHandler));
}

void WebAutomationSession::consumeUserActivation(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle, const Inspector::Protocol::Automation::FrameHandle& frameHandle, CommandCallback<bool>&& callback)
{
    auto page = webPageProxyForHandle(browsingContextHandle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    bool frameNotFound = false;
    auto frameID = webFrameIDForHandle(frameHandle, frameNotFound);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(frameNotFound, WindowNotFound);

    WTF::CompletionHandler<void(std::optional<String>&&, bool)> completionHandler = [callback = WTF::move(callback)](std::optional<String>&& optionalError, bool didConsume) mutable {
        ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF_SET(optionalError);

        callback(didConsume);
    };

    page->sendWithAsyncReplyToProcessContainingFrameWithoutDestinationIdentifier(frameID, Messages::WebAutomationSessionProxy::ConsumeUserActivation { page->webPageIDInProcessForFrame(frameID), frameID }, WTF::move(completionHandler));
}

void WebAutomationSession::getComputedLabel(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle, const Inspector::Protocol::Automation::FrameHandle& frameHandle, const Inspector::Protocol::Automation::NodeHandle& nodeHandle, CommandCallback<String>&& callback)
{
    auto page = webPageProxyForHandle(browsingContextHandle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    bool frameNotFound = false;
    auto frameID = webFrameIDForHandle(frameHandle, frameNotFound);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(frameNotFound, WindowNotFound);

    WTF::CompletionHandler<void(std::optional<String>&&, std::optional<String>&&)> completionHandler = [callback = WTF::move(callback)](std::optional<String>&& optionalError, std::optional<String>&& label) mutable {
        ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF_SET(optionalError);

        callback(*label);
    };

    page->sendWithAsyncReplyToProcessContainingFrameWithoutDestinationIdentifier(frameID, Messages::WebAutomationSessionProxy::GetComputedLabel(page->webPageIDInProcessForFrame(frameID), frameID, nodeHandle), WTF::move(completionHandler));
}

void WebAutomationSession::selectOptionElement(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle, const Inspector::Protocol::Automation::FrameHandle& frameHandle, const Inspector::Protocol::Automation::NodeHandle& nodeHandle, CommandCallback<void>&& callback)
{
    auto page = webPageProxyForHandle(browsingContextHandle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    bool frameNotFound = false;
    auto frameID = webFrameIDForHandle(frameHandle, frameNotFound);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(frameNotFound, WindowNotFound);

    WTF::CompletionHandler<void(std::optional<String>&&)> completionHandler = [callback = WTF::move(callback)](std::optional<String>&& optionalError) mutable {
        ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF_SET(optionalError);

        callback({ });
    };

    page->sendWithAsyncReplyToProcessContainingFrameWithoutDestinationIdentifier(frameID, Messages::WebAutomationSessionProxy::SelectOptionElement(page->webPageIDInProcessForFrame(frameID), frameID, nodeHandle), WTF::move(completionHandler));
}

CommandResult<bool> WebAutomationSession::isShowingJavaScriptDialog(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle)
{
    ASSERT(m_client);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!m_client, InternalError);

    auto page = webPageProxyForHandle(browsingContextHandle);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    return m_client->isShowingJavaScriptDialogOnPage(*this, *page);
}

CommandResult<Inspector::Protocol::Automation::JavaScriptDialogType> WebAutomationSession::typeOfCurrentJavaScriptDialog(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle)
{
    ASSERT(m_client);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!m_client, InternalError);

    auto page = webPageProxyForHandle(browsingContextHandle);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    bool isShowingJavaScriptDialog = m_client->isShowingJavaScriptDialogOnPage(*this, *page);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!isShowingJavaScriptDialog, NoJavaScriptDialog);

    auto apiDialogType = m_client->typeOfCurrentJavaScriptDialogOnPage(*this, *page);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!apiDialogType, InternalError);

    switch (*apiDialogType) {
    case API::AutomationSessionClient::JavaScriptDialogType::Alert:
        return Inspector::Protocol::Automation::JavaScriptDialogType::Alert;
    case API::AutomationSessionClient::JavaScriptDialogType::Confirm:
        return Inspector::Protocol::Automation::JavaScriptDialogType::Confirm;
    case API::AutomationSessionClient::JavaScriptDialogType::Prompt:
        return Inspector::Protocol::Automation::JavaScriptDialogType::Prompt;
    case API::AutomationSessionClient::JavaScriptDialogType::BeforeUnloadConfirm:
        return Inspector::Protocol::Automation::JavaScriptDialogType::Beforeunload;
    }

    RELEASE_ASSERT_NOT_REACHED();
    return Inspector::Protocol::Automation::JavaScriptDialogType::Alert;
}

CommandResult<void> WebAutomationSession::dismissCurrentJavaScriptDialog(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle)
{
    ASSERT(m_client);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!m_client, InternalError);

    auto page = webPageProxyForHandle(browsingContextHandle);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    bool isShowingJavaScriptDialog = m_client->isShowingJavaScriptDialogOnPage(*this, *page);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!isShowingJavaScriptDialog, NoJavaScriptDialog);

#if ENABLE(WEBDRIVER_BIDI)
    auto apiDialogType = m_client->typeOfCurrentJavaScriptDialogOnPage(*this, *page);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!apiDialogType, InternalError);

    m_bidiProcessor->emitEventIfEnabled(BidiEventNames::BrowsingContext::UserPromptClosed, { handleForWebPageProxy(*page) }, [&] {
        m_bidiProcessor->browsingContextDomainNotifier().userPromptClosed(handleForWebPageProxy(*page), toProtocolUserPromptType(apiDialogType.value()), false, m_client->userInputOfCurrentJavaScriptDialogOnPage(*this, *page).value_or(emptyString()));
    });
#endif
    m_client->dismissCurrentJavaScriptDialogOnPage(*this, *page);

    return { };
}

CommandResult<void> WebAutomationSession::acceptCurrentJavaScriptDialog(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle)
{
    ASSERT(m_client);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!m_client, InternalError);

    auto page = webPageProxyForHandle(browsingContextHandle);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    bool isShowingJavaScriptDialog = m_client->isShowingJavaScriptDialogOnPage(*this, *page);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!isShowingJavaScriptDialog, NoJavaScriptDialog);

#if ENABLE(WEBDRIVER_BIDI)
    auto apiDialogType = m_client->typeOfCurrentJavaScriptDialogOnPage(*this, *page);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!apiDialogType, InternalError);

    m_bidiProcessor->emitEventIfEnabled(BidiEventNames::BrowsingContext::UserPromptClosed, { handleForWebPageProxy(*page) }, [&] {
        m_bidiProcessor->browsingContextDomainNotifier().userPromptClosed(handleForWebPageProxy(*page), toProtocolUserPromptType(apiDialogType.value()), true, m_client->userInputOfCurrentJavaScriptDialogOnPage(*this, *page).value_or(emptyString()));
    });
#endif

    m_client->acceptCurrentJavaScriptDialogOnPage(*this, *page);

    return { };
}

CommandResult<String> WebAutomationSession::messageOfCurrentJavaScriptDialog(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle)
{
    ASSERT(m_client);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!m_client, InternalError);

    auto page = webPageProxyForHandle(browsingContextHandle);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    bool isShowingJavaScriptDialog = m_client->isShowingJavaScriptDialogOnPage(*this, *page);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!isShowingJavaScriptDialog, NoJavaScriptDialog);

    return m_client->messageOfCurrentJavaScriptDialogOnPage(*this, *page).value_or(emptyString());
}

CommandResult<void> WebAutomationSession::setUserInputForCurrentJavaScriptPrompt(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle, const String& promptValue)
{
    ASSERT(m_client);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!m_client, InternalError);

    auto page = webPageProxyForHandle(browsingContextHandle);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    bool isShowingJavaScriptDialog = m_client->isShowingJavaScriptDialogOnPage(*this, *page);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!isShowingJavaScriptDialog, NoJavaScriptDialog);

    // §18.4 Send Alert Text.
    // https://w3c.github.io/webdriver/webdriver-spec.html#send-alert-text
    // 3. Run the substeps of the first matching current user prompt:
    auto scriptDialogType = m_client->typeOfCurrentJavaScriptDialogOnPage(*this, *page);
    ASSERT(scriptDialogType);
    switch (scriptDialogType.value()) {
    case API::AutomationSessionClient::JavaScriptDialogType::Alert:
    case API::AutomationSessionClient::JavaScriptDialogType::Confirm:
        // Return error with error code element not interactable.
        SYNC_FAIL_WITH_PREDEFINED_ERROR(ElementNotInteractable);
    case API::AutomationSessionClient::JavaScriptDialogType::Prompt:
        // Do nothing.
        break;
    case API::AutomationSessionClient::JavaScriptDialogType::BeforeUnloadConfirm:
        // Return error with error code unsupported operation.
        SYNC_FAIL_WITH_PREDEFINED_ERROR(NotImplemented);
    }

    m_client->setUserInputForCurrentJavaScriptPromptOnPage(*this, *page, promptValue);

    return { };
}

CommandResult<void> WebAutomationSession::setFilesToSelectForFileUpload(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle, Ref<JSON::Array>&& filenames, RefPtr<JSON::Array>&& fileContents)
{
    Vector<String> newFileList(ReserveCapacityTag { }, filenames->length());

    bool mismatchedFileLengthsDetected = fileContents && fileContents->length() != filenames->length();
    SYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS_IF(mismatchedFileLengthsDetected, InternalError, "The parameters 'filenames' and 'fileContents' must have equal length."_s);

    for (size_t i = 0; i < filenames->length(); ++i) {
        auto filename = filenames->get(i)->asString();
        SYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS_IF(!filename, InternalError, "The parameter 'filenames' contains a non-string value."_s);

        if (!fileContents) {
            newFileList.append(filename);
            continue;
        }

        auto fileData = fileContents->get(i)->asString();
        SYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS_IF(!fileData, InternalError, "The parameter 'fileContents' contains a non-string value."_s);

        std::optional<String> localFilePath = platformGenerateLocalFilePathForRemoteFile(filename, fileData);
        SYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS_IF(!localFilePath, InternalError, "The remote file could not be saved to a local temporary directory."_s);

        newFileList.append(localFilePath.value());
    }

    WebKit::swiftSetFilesToSelectForFileUpload(m_swiftStateID, WTF::move(newFileList));

    return { };
}

static void grantFilesToProcess(WebPageProxy& page, WebProcessProxy& process, const Vector<String>& paths, ASCIILiteral logLabel, CompletionHandler<void()>&& completionHandler)
{
    for (auto& path : borrow(paths))
        process.addPreviouslyApprovedFileURL(URL::fileURLWithFileSystemPath(path));
#if ENABLE(SANDBOX_EXTENSIONS)
    auto sandboxExtensionHandles = SandboxExtension::createReadOnlyHandlesForFiles(logLabel, paths);
    process.send(Messages::WebPage::ExtendSandboxForFilesFromOpenPanel(WTF::move(sandboxExtensionHandles)), page.webPageIDInProcess(process));
#else
    UNUSED_PARAM(logLabel);
#endif
    protect(protect(page.websiteDataStore())->networkProcess())->sendWithAsyncReply(Messages::NetworkProcess::AllowFilesAccessFromWebProcess(process.coreProcessIdentifier(), paths), WTF::move(completionHandler));
}

void WebAutomationSession::setFilesForInputFileUpload(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle, const Inspector::Protocol::Automation::FrameHandle& frameHandle, const Inspector::Protocol::Automation::NodeHandle& nodeHandle, Ref<JSON::Array>&& filenames, CommandCallback<void>&& callback)
{
    auto page = webPageProxyForHandle(browsingContextHandle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    bool frameNotFound = false;
    auto frameID = webFrameIDForHandle(frameHandle, frameNotFound);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(frameNotFound, WindowNotFound);
    Vector<String> newFileList(ReserveCapacityTag { }, filenames->length());
    for (size_t i = 0; i < filenames->length(); ++i) {
        auto filename = filenames->get(i)->asString();
        ASYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS_IF(!filename, InternalError, "The parameter 'filenames' contains a non-string value."_s);
        ASYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS_IF(!FileSystem::fileExists(filename), InvalidParameter, "The parameter 'filenames' contains a file that doesn't exist."_s);

        newFileList.append(FileSystem::realPath(filename));
    }

    Ref process = page->processContainingFrame(frameID);
    auto pageID = page->webPageIDInProcess(process);
    auto setFiles = [process, pageID, frameID, nodeHandle, fileList = newFileList, callback = WTF::move(callback)] mutable {
        CompletionHandler<void(std::optional<String>&&)> completionHandler = [callback = WTF::move(callback)](std::optional<String>&& optionalError) mutable {
            ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF_SET(optionalError);

            callback({ });
        };

        process->sendWithAsyncReply(Messages::WebAutomationSessionProxy::SetFilesForInputFileUpload(pageID, frameID, nodeHandle, WTF::move(fileList)), WTF::move(completionHandler));
    };
    grantFilesToProcess(*page, process, newFileList, "WebAutomationSession::setFilesForInputFileUpload"_s, WTF::move(setFiles));
}

#if ENABLE(WEBDRIVER_BIDI)
void WebAutomationSession::setFilesForBidi(const String& pageHandle, const String& frameHandle, const String& nodeHandle, Vector<String>&& paths, AutomationCompletionHandler&& callback)
{
    RefPtr page = webPageProxyForHandle(pageHandle);
    if (!page) {
        callback(AUTOMATION_COMMAND_ERROR_WITH_NAME(FrameNotFound));
        return;
    }

    bool frameNotFound = false;
    auto frameID = webFrameIDForHandle(frameHandle, frameNotFound);
    if (frameNotFound) {
        callback(AUTOMATION_COMMAND_ERROR_WITH_NAME(FrameNotFound));
        return;
    }

    Ref process = page->processContainingFrame(frameID);
    auto pageID = page->webPageIDInProcess(process);
    uint64_t fileCount = paths.size();
    process->sendWithAsyncReply(Messages::WebAutomationSessionProxy::ValidateFileInputForBidi(pageID, frameID, nodeHandle, fileCount), [weakPage = WeakPtr { *page }, process, pageID, frameID, nodeHandle, paths = WTF::move(paths), callback = WTF::move(callback)](std::expected<void, String>&& result) mutable {
        if (!result) {
            callback(AUTOMATION_COMMAND_ERROR_WITH_MESSAGE(result.error()));
            return;
        }

        // https://w3c.github.io/webdriver-bidi/#command-input-setFiles
        Vector<String> resolvedPaths(ReserveCapacityTag { }, paths.size());
        for (auto& path : borrow(paths)) {
            if (!FileSystem::fileExists(path)) {
                callback(AUTOMATION_COMMAND_ERROR_WITH_NAME_AND_MESSAGE(NotImplemented, "'files' contains a file that doesn't exist"_s));
                return;
            }
            resolvedPaths.append(FileSystem::realPath(path));
        }

        RefPtr page = weakPage;
        if (!page || page->isClosed()) {
            callback(AUTOMATION_COMMAND_ERROR_WITH_NAME(FrameNotFound));
            return;
        }

        auto setFiles = [process, pageID, frameID, nodeHandle, paths = resolvedPaths, callback = WTF::move(callback)] mutable {
            CompletionHandler<void(std::expected<void, String>&&)> completionHandler = [callback = WTF::move(callback)](std::expected<void, String>&& result) mutable {
                if (!result) {
                    callback(AUTOMATION_COMMAND_ERROR_WITH_MESSAGE(result.error()));
                    return;
                }

                callback(std::nullopt);
            };

            process->sendWithAsyncReply(Messages::WebAutomationSessionProxy::SetFilesForBidi(pageID, frameID, nodeHandle, WTF::move(paths)), WTF::move(completionHandler));
        };
        grantFilesToProcess(*page, process, resolvedPaths, "WebAutomationSession::setFilesForBidi"_s, WTF::move(setFiles));
    });
}
#endif

NODELETE static inline Inspector::Protocol::Automation::CookieSameSitePolicy toProtocolSameSitePolicy(WebCore::Cookie::SameSitePolicy policy)
{
    switch (policy) {
    case WebCore::Cookie::SameSitePolicy::None:
        return Inspector::Protocol::Automation::CookieSameSitePolicy::None;
    case WebCore::Cookie::SameSitePolicy::Lax:
        return Inspector::Protocol::Automation::CookieSameSitePolicy::Lax;
    case WebCore::Cookie::SameSitePolicy::Strict:
        return Inspector::Protocol::Automation::CookieSameSitePolicy::Strict;
    }
    RELEASE_ASSERT_NOT_REACHED();
}

NODELETE static inline WebCore::Cookie::SameSitePolicy toWebCoreSameSitePolicy(Inspector::Protocol::Automation::CookieSameSitePolicy policy)
{
    switch (policy) {
    case Inspector::Protocol::Automation::CookieSameSitePolicy::None:
        return WebCore::Cookie::SameSitePolicy::None;
    case Inspector::Protocol::Automation::CookieSameSitePolicy::Lax:
        return WebCore::Cookie::SameSitePolicy::Lax;
    case Inspector::Protocol::Automation::CookieSameSitePolicy::Strict:
        return WebCore::Cookie::SameSitePolicy::Strict;
    }
    RELEASE_ASSERT_NOT_REACHED();
}

static Ref<Inspector::Protocol::Automation::Cookie> buildObjectForCookie(const WebCore::Cookie& cookie)
{
    return Inspector::Protocol::Automation::Cookie::create()
        .setName(cookie.name)
        .setValue(cookie.value)
        .setDomain(cookie.domain)
        .setPath(cookie.path)
        .setExpires(cookie.expires ? *cookie.expires / 1000 : 0)
        .setSize((cookie.name.length() + cookie.value.length()))
        .setHttpOnly(cookie.httpOnly)
        .setSecure(cookie.secure)
        .setSession(cookie.session)
        .setSameSite(toProtocolSameSitePolicy(cookie.sameSite))
        .release();
}

static Ref<JSON::ArrayOf<Inspector::Protocol::Automation::Cookie>> buildArrayForCookies(Vector<WebCore::Cookie>& cookiesList)
{
    auto cookies = JSON::ArrayOf<Inspector::Protocol::Automation::Cookie>::create();

    for (const auto& cookie : borrow(cookiesList))
        cookies->addItem(buildObjectForCookie(cookie));

    return cookies;
}

void WebAutomationSession::getAllCookies(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle, CommandCallback<Ref<JSON::ArrayOf<Inspector::Protocol::Automation::Cookie>>>&& callback)
{
    auto page = webPageProxyForHandle(browsingContextHandle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    WTF::CompletionHandler<void(std::optional<String>, Vector<WebCore::Cookie>)> completionHandler = [callback = WTF::move(callback)](std::optional<String> optionalError, Vector<WebCore::Cookie> cookies) mutable {
        ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF_SET(optionalError);

        callback(buildArrayForCookies(cookies));
    };

    protect(page->legacyMainFrameProcess())->sendWithAsyncReply(Messages::WebAutomationSessionProxy::GetCookiesForFrame(page->webPageIDInMainFrameProcess(), std::nullopt), WTF::move(completionHandler));
}

void WebAutomationSession::deleteSingleCookie(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle, const String& cookieName, CommandCallback<void>&& callback)
{
    auto page = webPageProxyForHandle(browsingContextHandle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    WTF::CompletionHandler<void(std::optional<String>)> completionHandler = [callback = WTF::move(callback)](std::optional<String> optionalError) mutable {
        ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF_SET(optionalError);

        callback({ });
    };

    protect(page->legacyMainFrameProcess())->sendWithAsyncReply(Messages::WebAutomationSessionProxy::DeleteCookie(page->webPageIDInMainFrameProcess(), std::nullopt, cookieName), WTF::move(completionHandler));
}

void WebAutomationSession::addSingleCookie(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle, Ref<JSON::Object>&& cookieObject, CommandCallback<void>&& callback)
{
    auto page = webPageProxyForHandle(browsingContextHandle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    auto& activeURL = activeOrInitialURL(*page);
    auto parsed = WebKit::swiftParseAddSingleCookie(cookieObject.ptr(), activeURL.host().toString());
    if (!parsed.getError().isEmpty())
        return callback(makeUnexpected(parsed.getError()));

    WebCore::Cookie cookie;
    cookie.name = parsed.getName();
    cookie.value = parsed.getValue();
    cookie.domain = parsed.getDomain();
    cookie.path = parsed.getPath();
    cookie.expires = parsed.getExpires();
    cookie.secure = parsed.getSecure();
    cookie.session = parsed.getSession();
    cookie.httpOnly = parsed.getHttpOnly();
    cookie.sameSite = toWebCoreSameSitePolicy(parsed.getSameSite());

    Ref cookieStore = protect(page->websiteDataStore())->cookieStore();
    cookieStore->setCookies({ cookie }, [callback = WTF::move(callback)]() {
        callback({ });
    });
}

void WebAutomationSession::deleteAllCookies(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle, CommandCallback<void>&& callback)
{
    RefPtr page = webPageProxyForHandle(browsingContextHandle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    auto& activeURL = activeOrInitialURL(*page);

    String host = activeURL.host().toString();
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(host.isNull(), WindowNotFound);

    Ref cookieStore = protect(page->websiteDataStore())->cookieStore();
    cookieStore->deleteCookiesForHostnames({ host, WebKit::swiftDomainByAddingDotPrefixIfNeeded(host) }, [callback = WTF::move(callback)] {
        callback({ });
    });
}

CommandResult<Ref<JSON::ArrayOf<Inspector::Protocol::Automation::SessionPermissionData>>> WebAutomationSession::getSessionPermissions()
{
    auto permissionsObjectArray = JSON::ArrayOf<Inspector::Protocol::Automation::SessionPermissionData>::create();
    auto getUserMediaPermissionObject = Inspector::Protocol::Automation::SessionPermissionData::create()
        .setPermission(Inspector::Protocol::Automation::SessionPermission::GetUserMedia)
        .setValue(WebKit::swiftShouldAllowGetUserMedia(m_swiftStateID))
        .release();

    permissionsObjectArray->addItem(WTF::move(getUserMediaPermissionObject));
    return permissionsObjectArray;
}

CommandResult<void> WebAutomationSession::setSessionPermissions(Ref<JSON::Array>&& permissions)
{
    String error = WebKit::swiftSetSessionPermissions(m_swiftStateID, permissions.ptr());
    if (!error.isEmpty())
        return makeUnexpected(WTF::move(error));
    return { };
}

#if ENABLE(WEB_AUTHN) && PLATFORM(COCOA)
NODELETE static WebCore::AuthenticatorTransport toAuthenticatorTransport(Inspector::Protocol::Automation::AuthenticatorTransport transport)
{
    switch (transport) {
    case Inspector::Protocol::Automation::AuthenticatorTransport::Usb:
        return WebCore::AuthenticatorTransport::Usb;
    case Inspector::Protocol::Automation::AuthenticatorTransport::Nfc:
        return WebCore::AuthenticatorTransport::Nfc;
    case Inspector::Protocol::Automation::AuthenticatorTransport::Ble:
        return WebCore::AuthenticatorTransport::Ble;
    case Inspector::Protocol::Automation::AuthenticatorTransport::Internal:
        return WebCore::AuthenticatorTransport::Internal;
    default:
        ASSERT_NOT_REACHED();
        return WebCore::AuthenticatorTransport::Internal;
    }
}
#endif // ENABLE(WEB_AUTHN) && PLATFORM(COCOA)

CommandResult<String /* authenticatorId */> WebAutomationSession::addVirtualAuthenticator(const String& browsingContextHandle, Ref<JSON::Object>&& authenticator)
{
#if ENABLE(WEB_AUTHN) && PLATFORM(COCOA)
    auto protocol = authenticator->getString("protocol"_s);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS_IF(!protocol, InvalidParameter, "The parameter 'protocol' is missing or invalid."_s);

    auto transport = authenticator->getString("transport"_s);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS_IF(!transport, InvalidParameter, "The parameter 'transport' is missing or invalid."_s);
    auto parsedTransport = Inspector::Protocol::AutomationHelpers::parseEnumValueFromString<Inspector::Protocol::Automation::AuthenticatorTransport>(transport);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS_IF(!parsedTransport, InvalidParameter, "The parameter 'transport' has an unknown value."_s);

    auto hasResidentKey = authenticator->getBoolean("hasResidentKey"_s);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS_IF(!hasResidentKey, InvalidParameter, "The parameter 'hasResidentKey' is missing or invalid."_s);

    auto hasUserVerification = authenticator->getBoolean("hasUserVerification"_s);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS_IF(!hasUserVerification, InvalidParameter, "The parameter 'hasUserVerification' is missing or invalid."_s);

    auto isUserConsenting = authenticator->getBoolean("isUserConsenting"_s);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS_IF(!isUserConsenting, InvalidParameter, "The parameter 'isUserConsenting' is missing or invalid."_s);

    auto isUserVerified = authenticator->getBoolean("isUserVerified"_s);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS_IF(!isUserVerified, InvalidParameter, "The parameter 'isUserVerified' is missing or invalid."_s);

    auto page = webPageProxyForHandle(browsingContextHandle);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    return protect(protect(page->websiteDataStore())->virtualAuthenticatorManager())->createAuthenticator({
        .protocol = protocol,
        .transport = toAuthenticatorTransport(parsedTransport.value()),
        .hasResidentKey = *hasResidentKey,
        .hasUserVerification = *hasUserVerification,
        .isUserConsenting = *isUserConsenting,
        .isUserVerified = *isUserVerified,
    });
#else
    SYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS(NotImplemented, "This method is not yet implemented."_s);
#endif // ENABLE(WEB_AUTHN) && PLATFORM(COCOA)
}

CommandResult<void> WebAutomationSession::removeVirtualAuthenticator(const String& browsingContextHandle, const String& authenticatorId)
{
#if ENABLE(WEB_AUTHN) && PLATFORM(COCOA)
    auto page = webPageProxyForHandle(browsingContextHandle);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    bool success = protect(protect(page->websiteDataStore())->virtualAuthenticatorManager())->removeAuthenticator(authenticatorId);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS_IF(!success, InvalidParameter, "No such authenticator exists."_s);

    return { };
#else
    SYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS(NotImplemented, "This method is not yet implemented."_s);
#endif // ENABLE(WEB_AUTHN) && PLATFORM(COCOA)
}

CommandResult<void> WebAutomationSession::addVirtualAuthenticatorCredential(const String& browsingContextHandle, const String& authenticatorId, Ref<JSON::Object>&& credential)
{
    SYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS(NotImplemented, "This method is not yet implemented."_s);
}

CommandResult<Ref<JSON::ArrayOf<Inspector::Protocol::Automation::VirtualAuthenticatorCredential>> /* credentials */> WebAutomationSession::getVirtualAuthenticatorCredentials(const String& browsingContextHandle, const String& authenticatorId)
{
    SYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS(NotImplemented, "This method is not yet implemented."_s);
}

CommandResult<void> WebAutomationSession::removeVirtualAuthenticatorCredential(const String& browsingContextHandle, const String& authenticatorId, const String& credentialId)
{
    SYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS(NotImplemented, "This method is not yet implemented."_s);
}

CommandResult<void> WebAutomationSession::removeAllVirtualAuthenticatorCredentials(const String& browsingContextHandle, const String& authenticatorId)
{
    SYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS(NotImplemented, "This method is not yet implemented."_s);
}

CommandResult<void> WebAutomationSession::setVirtualAuthenticatorUserVerified(const String& browsingContextHandle, const String& authenticatorId, bool isUserVerified)
{
    SYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS(NotImplemented, "This method is not yet implemented."_s);
}

#if ENABLE(WK_WEB_EXTENSIONS_IN_WEBDRIVER)
void WebAutomationSession::loadWebExtension(const Inspector::Protocol::Automation::WebExtensionResourceOptions resourceHint, const String& resource, CommandCallback<String>&& callback)
{
    ASSERT(m_client);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS_IF(!m_client, InternalError, "The remote session could not load the web extension."_s);

    uint16_t options = 0;
    if (resourceHint == Inspector::Protocol::Automation::WebExtensionResourceOptions::Path)
        options |= API::AutomationSessionWebExtensionResourceOptionsPath;
    else if (resourceHint == Inspector::Protocol::Automation::WebExtensionResourceOptions::ArchivePath)
        options |= API::AutomationSessionWebExtensionResourceOptionsArchivePath;
    else
        options |= API::AutomationSessionWebExtensionResourceOptionsBase64;

    m_client->loadWebExtensionWithOptions(*this, static_cast<API::AutomationSessionWebExtensionResourceOptions>(options), resource, [protectedThis = Ref { *this }, callback = WTF::move(callback)](const String& extensionId) {
        ASYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS_IF(!extensionId, UnableToLoadExtension, "Failed to load web extension."_s);

        callback(extensionId);
    });
}

void WebAutomationSession::unloadWebExtension(const String& identifier, CommandCallback<void>&& callback)
{
    ASSERT(m_client);
    if (!m_client)
        ASYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS(InternalError, "The remote session could not unload the web extension."_s);

    m_client->unloadWebExtension(*this, identifier, [protectedThis = Ref { *this }, callback = WTF::move(callback)](const bool success) {
        ASYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS_IF(!success, NoSuchExtension, "Failed to unload web extension because it could not be found."_s);

        callback({ });
    });
}

NODELETE static std::optional<Inspector::Protocol::Automation::WebExtensionPageType> webExtensionPageType(WebExtensionContext::WebViewPurpose purpose)
{
    switch (purpose) {
    case WebExtensionContext::WebViewPurpose::Background:
        return Inspector::Protocol::Automation::WebExtensionPageType::Background;
    case WebExtensionContext::WebViewPurpose::Popup:
        return Inspector::Protocol::Automation::WebExtensionPageType::Popup;
    case WebExtensionContext::WebViewPurpose::Sidebar:
        return Inspector::Protocol::Automation::WebExtensionPageType::Sidebar;
    case WebExtensionContext::WebViewPurpose::Tab:
        return Inspector::Protocol::Automation::WebExtensionPageType::Tab;
#if ENABLE(WK_WEB_EXTENSIONS_OFFSCREEN)
    case WebExtensionContext::WebViewPurpose::Offscreen:
        return Inspector::Protocol::Automation::WebExtensionPageType::Offscreen;
#endif
    case WebExtensionContext::WebViewPurpose::Any:
    case WebExtensionContext::WebViewPurpose::Inspector:
        return std::nullopt;
    }

    RELEASE_ASSERT_NOT_REACHED();
}

void WebAutomationSession::getWebExtensionPages(const String& identifier, CommandCallbackOf<String, Ref<JSON::ArrayOf<Inspector::Protocol::Automation::WebExtensionPage>>>&& callback)
{
    ASSERT(m_client);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS_IF(!m_client, InternalError, "The remote session could not look up the web extension."_s);

    RefPtr extensionContext = m_client->webExtensionContextForIdentifier(*this, identifier);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS_IF(!extensionContext || !extensionContext->isLoaded(), NoSuchExtension, "No loaded web extension has this identifier."_s);

    bool backgroundIsServiceWorker = protect(extensionContext->extension())->backgroundContentIsServiceWorker();
    auto replyWithPages = [protectedThis = Ref { *this }, extensionContext, backgroundIsServiceWorker, callback = WTF::move(callback)] mutable {
        auto pages = JSON::ArrayOf<Inspector::Protocol::Automation::WebExtensionPage>::create();

        extensionContext->enumerateExtensionPages([&](WebPageProxy& page, bool&) {
            auto purpose = extensionContext->purposeOfExtensionPage(page.identifier());
            if (!purpose || (*purpose == WebExtensionContext::WebViewPurpose::Background && backgroundIsServiceWorker))
                return;

            auto type = webExtensionPageType(*purpose);
            if (!type)
                return;

            pages->addItem(Inspector::Protocol::Automation::WebExtensionPage::create()
                .setHandle(protectedThis->handleForWebPageProxy(page))
                .setType(*type)
                .setUrl(activeOrInitialURL(page).string())
                .release());
        });

        callback({ { extensionContext->baseURL().string(), WTF::move(pages) } });
    };

    if (backgroundIsServiceWorker) {
        replyWithPages();
        return;
    }

    extensionContext->wakeUpBackgroundContentIfNecessary(WTF::move(replyWithPages));
}
#endif

CommandResult<void> WebAutomationSession::generateTestReport(const String& browsingContextHandle, const String& message, const String& group)
{
    auto page = webPageProxyForHandle(browsingContextHandle);
    SYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    page->generateTestReport(message, group);

    return { };
}

void WebAutomationSession::setStorageAccessPermissionState(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle, const Inspector::Protocol::Automation::FrameHandle& frameHandle, Inspector::Protocol::Automation::PermissionState state, CommandCallback<void>&& callback)
{
    auto page = webPageProxyForHandle(browsingContextHandle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    bool frameNotFound = false;
    auto frameID = webFrameIDForHandle(frameHandle, frameNotFound);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(frameNotFound, WindowNotFound);

    RefPtr frame = frameID ? WebFrameProxy::webFrame(*frameID) : page->mainFrame();
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!frame, WindowNotFound);

    Ref callbackAggregator = CallbackAggregator::create([callback = WTF::move(callback)] {
        callback({ });
    });

    Ref store = page->websiteDataStore();
    bool granted = state == Inspector::Protocol::Automation::PermissionState::Granted;
    if (!granted)
        store->clearResourceLoadStatisticsInWebProcesses([callbackAggregator] { });
    store->setStorageAccessPermissionForTesting(granted, page->identifier(), page->currentURL(), frame->url().string(), [callbackAggregator] { });
}

void WebAutomationSession::setStorageAccessPolicy(const String& browsingContextHandle, bool blocked, CommandCallback<void>&& callback)
{
    auto page = webPageProxyForHandle(browsingContextHandle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    Ref callbackAggregator = CallbackAggregator::create([callback = WTF::move(callback)] {
        callback({ });
    });

    Ref store = page->websiteDataStore();
    if (blocked)
        store->clearStorageAccessForTesting([callbackAggregator] { });
    store->setResourceLoadStatisticsShouldBlockThirdPartyCookiesForTesting(blocked, WebCore::ThirdPartyCookieBlockingMode::All, [callbackAggregator] { });
}

#if ENABLE(WEBDRIVER_BIDI)
CommandResult<void> WebAutomationSession::processBidiMessage(const String& message)
{
    m_bidiProcessor->processBidiMessage(message);

    return { };
}

CommandResult<void> WebAutomationSession::emitActiveBidiScriptRealmCreatedEvents()
{
    m_bidiProcessor->scriptAgent().emitEventsForActiveRealms();
    return { };
}

void WebAutomationSession::sendBidiMessage(const String& message)
{
    m_domainNotifier->bidiMessageSent(message);
}
#endif // ENABLE(WEBDRIVER_BIDI)

void WebAutomationSession::performApplicationCommand(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle, const String& commandName, const String& arguments, Inspector::CommandCallback<String>&& callback)
{
    auto page = webPageProxyForHandle(browsingContextHandle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    ASYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS_IF(!m_client, InternalError, "The remote session could not perform the application command."_s);

    m_client->performApplicationCommand(*this, *page, commandName, arguments, [protectedThis = Ref { *this }, callback = WTF::move(callback)](const String& result) mutable {
        callback(result);
    });
}

bool WebAutomationSession::shouldAllowGetUserMediaForPage(const WebPageProxy&) const
{
    return WebKit::swiftShouldAllowGetUserMedia(m_swiftStateID);
}

#if ENABLE(WEBDRIVER_ACTIONS_API)
SimulatedInputDispatcher& WebAutomationSession::inputDispatcherForPage(WebPageProxy& page) LIFETIME_BOUND
{
    return m_inputDispatchersByPage.ensure(page.identifier(), [&] {
        return SimulatedInputDispatcher::create(page, *this);
    }).iterator->value;
}

void WebAutomationSession::runInteractionSequence(WebPageProxy& page, std::optional<FrameIdentifier> frameID, Vector<SimulatedInputKeyFrame>&& keyFrames, const HashMap<String, Ref<SimulatedInputSource>>& inputSources, SimulatedInputRunOptions options, AutomationCompletionHandler&& completionHandler)
{
    Ref inputDispatcher = inputDispatcherForPage(page);
    if (inputDispatcher->isActive()) {
        ASSERT_NOT_REACHED();
        completionHandler(AUTOMATION_COMMAND_ERROR_WITH_NAME_AND_MESSAGE(InternalError, "A previous interaction is still underway."_s));
        return;
    }

    // Delegate the rest of §17.4 Dispatching Actions to the dispatcher.
    inputDispatcher->run(frameID, WTF::move(keyFrames), inputSources, options, WTF::move(completionHandler));
}

#if ENABLE(WEBDRIVER_BIDI)
void WebAutomationSession::runBidiInteractionSequence(WebPageProxy& page, std::optional<FrameIdentifier> frameID, Vector<SimulatedInputKeyFrame>&& keyFrames, const HashMap<String, Ref<SimulatedInputSource>>& inputSources, AutomationCompletionHandler&& completionHandler)
{
    WTF::CompletionHandler<void(std::optional<String>&&, std::optional<WebCore::FloatRect>&&)> didGetFrameViewportHandler = [protectedThis = Ref { *this }, weakPage = WeakPtr { page }, frameID, keyFrames = WTF::move(keyFrames), inputSources = HashMap<String, Ref<SimulatedInputSource>> { inputSources }, completionHandler = WTF::move(completionHandler)](std::optional<String>&& optionalError, std::optional<WebCore::FloatRect>&& viewport) mutable {
        // https://w3c.github.io/webdriver-bidi/#get-a-navigable
        RefPtr page = weakPage;
        if (optionalError || !viewport || !page || page->isClosed()) {
            completionHandler(AUTOMATION_COMMAND_ERROR_WITH_NAME(FrameNotFound));
            return;
        }

        Ref inputDispatcher = protectedThis->inputDispatcherForPage(*page);
        if (inputDispatcher->isActive()) {
            completionHandler(AUTOMATION_COMMAND_ERROR_WITH_NAME_AND_MESSAGE(InternalError, "Another interaction sequence is already running on this page."_s));
            return;
        }

        // FIXME: Refresh the viewport when an earlier action in the sequence scrolls or re-lays out the page. <https://webkit.org/b/329451>
        protectedThis->runInteractionSequence(*page, frameID, WTF::move(keyFrames), inputSources, SimulatedInputRunOptions { .viewport = SimulatedInputViewport { viewport->location(), viewport->size() }, .interpolatePointerMoves = true, .elementOriginHandleKind = NodeHandleKind::SharedReference, .scrollDeltasArePerAction = true, .interpolateScrolls = true }, WTF::move(completionHandler));
    };

    auto send = [page = protect(page), frameID, didGetFrameViewportHandler = WTF::move(didGetFrameViewportHandler)] mutable {
        page->sendWithAsyncReplyToProcessContainingFrameWithoutDestinationIdentifier(frameID, Messages::WebAutomationSessionProxy::FrameViewportInLayoutViewport(page->webPageIDInProcessForFrame(frameID), frameID), WTF::move(didGetFrameViewportHandler));
    };

    RefPtr frame = WebFrameProxy::webFrame(frameID);
    if (!frame || frame->rootFrame()->isMainFrame())
        return send();

    // FIXME: Get the frame's viewport without waiting for a presentation update, which can be postponed. <https://webkit.org/b/329452>
    page.callAfterNextPresentationUpdate(WTF::move(send));
}
#endif // ENABLE(WEBDRIVER_BIDI)

// MARK: SimulatedInputDispatcher::Client API
void WebAutomationSession::viewportInViewCenterPointOfElement(WebPageProxy& page, std::optional<FrameIdentifier> frameID, const Inspector::Protocol::Automation::NodeHandle& nodeHandle, NodeHandleKind nodeHandleKind, Function<void(std::optional<WebCore::IntPoint>, std::optional<AutomationCommandError>)>&& completionHandler)
{
    WTF::CompletionHandler<void(std::optional<String>&&, WebCore::FloatRect&&, std::optional<WebCore::IntPoint>&&, bool)> didComputeElementLayoutHandler = [completionHandler = WTF::move(completionHandler)](std::optional<String>&& optionalError, WebCore::FloatRect&&, std::optional<WebCore::IntPoint>&& inViewCenterPoint, bool) mutable {
        if (optionalError) {
            completionHandler(std::nullopt, AUTOMATION_COMMAND_ERROR_WITH_MESSAGE(*optionalError));
            return;
        }

        if (!inViewCenterPoint) {
            completionHandler(std::nullopt, AUTOMATION_COMMAND_ERROR_WITH_NAME(TargetOutOfBounds));
            return;
        }

        // This is the point synthesized pointer events are dispatched at, so it must be in main
        // frame viewport coordinates. The web process already reports it in that space, even for an
        // element inside an out-of-process iframe.
        completionHandler(inViewCenterPoint, std::nullopt);
    };

    sendComputeElementLayout(page, frameID, nodeHandle, false, CoordinateSystem::LayoutViewport, nodeHandleKind, WTF::move(didComputeElementLayoutHandler));
}

#if ENABLE(WEBDRIVER_MOUSE_INTERACTIONS)
void WebAutomationSession::updateClickCount(MouseButton button, const WebCore::IntPoint& position, Seconds maxTime, int maxDistance)
{
    m_clickCount = WebKit::swiftUpdateClickCount(m_swiftStateID, button == MouseButton::Left, position.x(), position.y(), maxTime.seconds(), maxDistance);
}

void WebAutomationSession::updateLastPosition(const WebCore::IntPoint& position, int maxDistance)
{
    WebKit::swiftUpdateLastPosition(m_swiftStateID, position.x(), position.y(), maxDistance);
    m_lastPosition = position;
}

void WebAutomationSession::simulateMouseInteraction(WebPageProxy& page, MouseInteraction interaction, MouseButton mouseButton, const WebCore::IntPoint& locationInViewport, const String& pointerType, CompletionHandler<void(std::optional<AutomationCommandError>)>&& completionHandler)
{
    page.getWindowFrameWithCallback([this, protectedThis = Ref { *this }, completionHandler = WTF::move(completionHandler), page = protect(page), interaction, mouseButton, locationInViewport, pointerType](WebCore::FloatRect windowFrame) mutable {
        auto clippedX = std::min(std::max(0.0f, (float)locationInViewport.x()), windowFrame.size().width());
        auto clippedY = std::min(std::max(0.0f, (float)locationInViewport.y()), windowFrame.size().height());
        if (clippedX != locationInViewport.x() || clippedY != locationInViewport.y()) {
            completionHandler(AUTOMATION_COMMAND_ERROR_WITH_NAME(TargetOutOfBounds));
            return;
        }

        auto mouseEventsFlushedCallback = [completionHandler = WTF::move(completionHandler)](CommandResult<void> result) mutable {
            if (result) {
                completionHandler(std::nullopt);
                return;
            }

            completionHandler(AutomationCommandError(VALIDATED_ERROR_MESSAGE(result.error())));
        };

        uint64_t newCallbackID = storeVoidCallback(WTF::move(mouseEventsFlushedCallback));
        if (uint64_t previousID = WebKit::swiftReplacePendingFlushCallback(m_swiftStateID, 0, page->identifier().toUInt64(), newCallbackID))
            completeVoidCallback(previousID, STRING_FOR_PREDEFINED_ERROR_NAME(Timeout));

        platformSimulateMouseInteraction(page, interaction, mouseButton, locationInViewport, platformWebModifiersFromRaw(page, m_currentModifiers), pointerType);

        if (!page->isProcessingMouseEvents()) {
            if (uint64_t cancelID = WebKit::swiftTakePendingFlushCallback(m_swiftStateID, 0, page->identifier().toUInt64()))
                completeVoidCallback(cancelID, String());
        }
    });
}
#endif // ENABLE(WEBDRIVER_MOUSE_INTERACTIONS)

#if ENABLE(WEBDRIVER_TOUCH_INTERACTIONS)
void WebAutomationSession::simulateTouchInteraction(WebPageProxy& page, TouchInteraction interaction, const WebCore::IntPoint& locationInViewport, std::optional<Seconds> duration, CompletionHandler<void(std::optional<AutomationCommandError>)>&& completionHandler)
{
#if PLATFORM(IOS_FAMILY)
    WebCore::FloatRect visualViewportBounds = WebCore::FloatRect({ }, page.unobscuredContentRect().size());
    if (!visualViewportBounds.contains(locationInViewport)) {
        completionHandler(AUTOMATION_COMMAND_ERROR_WITH_NAME(TargetOutOfBounds));
        return;
    }
#endif

    WebKit::swiftSetSimulatingTouchInteraction(m_swiftStateID, true);
    platformSimulateTouchInteraction(page, interaction, locationInViewport, duration, [this, protectedThis = Ref { *this }, completionHandler = WTF::move(completionHandler)](std::optional<AutomationCommandError> error) mutable {
        WebKit::swiftSetSimulatingTouchInteraction(m_swiftStateID, false);
        completionHandler(error);
    });
}
#endif // ENABLE(WEBDRIVER_TOUCH_INTERACTIONS)

#if ENABLE(WEBDRIVER_KEYBOARD_INTERACTIONS)
void WebAutomationSession::simulateKeyboardInteraction(WebPageProxy& page, KeyboardInteraction interaction, Variant<VirtualKey, CharKey>&& key, CompletionHandler<void(std::optional<AutomationCommandError>)>&& completionHandler)
{
    auto keyboardEventsFlushedCallback = [completionHandler = WTF::move(completionHandler)](CommandResult<void>&& result) mutable {
        if (result) {
            completionHandler(std::nullopt);
            return;
        }

        completionHandler(AutomationCommandError(VALIDATED_ERROR_MESSAGE(result.error())));
    };

    uint64_t newCallbackID = storeVoidCallback(WTF::move(keyboardEventsFlushedCallback));
    if (uint64_t previousID = WebKit::swiftReplacePendingFlushCallback(m_swiftStateID, 1, page.identifier().toUInt64(), newCallbackID))
        completeVoidCallback(previousID, STRING_FOR_PREDEFINED_ERROR_NAME(Timeout));

    platformSimulateKeyboardInteraction(page, interaction, WTF::move(key));

    if (!page.isProcessingKeyboardEvents()) {
        if (uint64_t cancelID = WebKit::swiftTakePendingFlushCallback(m_swiftStateID, 1, page.identifier().toUInt64()))
            completeVoidCallback(cancelID, String());
    }
}
#endif // ENABLE(WEBDRIVER_KEYBOARD_INTERACTIONS)

#if ENABLE(WEBDRIVER_WHEEL_INTERACTIONS)
void WebAutomationSession::simulateWheelInteraction(WebPageProxy& page, const WebCore::IntPoint& locationInViewport, const WebCore::IntSize& delta, AutomationCompletionHandler&& completionHandler)
{
#if PLATFORM(MAC)
    if (page.isViewVisible()) {
        page.callAfterNextPresentationUpdate([this, protectedThis = Ref { *this }, weakPage = WeakPtr { page }, locationInViewport, delta, completionHandler = WTF::move(completionHandler)] mutable {
            RefPtr page = weakPage;
            if (!page || page->isClosed()) {
                completionHandler(AUTOMATION_COMMAND_ERROR_WITH_NAME(WindowNotFound));
                return;
            }
            dispatchWheelInteraction(*page, locationInViewport, delta, WTF::move(completionHandler));
        });
        return;
    }
#endif

    dispatchWheelInteraction(page, locationInViewport, delta, WTF::move(completionHandler));
}

void WebAutomationSession::dispatchWheelInteraction(WebPageProxy& page, const WebCore::IntPoint& locationInViewport, const WebCore::IntSize& delta, AutomationCompletionHandler&& completionHandler)
{
    page.getWindowFrameWithCallback([this, protectedThis = Ref { *this }, completionHandler = WTF::move(completionHandler), page = protect(page), locationInViewport, delta](WebCore::FloatRect windowFrame) mutable {
        auto clippedX = std::min(std::max(0.0f, static_cast<float>(locationInViewport.x())), windowFrame.size().width());
        auto clippedY = std::min(std::max(0.0f, static_cast<float>(locationInViewport.y())), windowFrame.size().height());
        if (clippedX != locationInViewport.x() || clippedY != locationInViewport.y()) {
            completionHandler(AUTOMATION_COMMAND_ERROR_WITH_NAME(TargetOutOfBounds));
            return;
        }

        auto wheelEventsFlushedCallback = [completionHandler = WTF::move(completionHandler)](CommandResult<void>&& result) mutable {
            if (result) {
                completionHandler(std::nullopt);
                return;
            }

            completionHandler(AutomationCommandError(VALIDATED_ERROR_MESSAGE(result.error())));
        };

        uint64_t newCallbackID = storeVoidCallback(WTF::move(wheelEventsFlushedCallback));
        if (uint64_t previousID = WebKit::swiftReplacePendingFlushCallback(m_swiftStateID, 2, page->identifier().toUInt64(), newCallbackID))
            completeVoidCallback(previousID, STRING_FOR_PREDEFINED_ERROR_NAME(Timeout));

        platformSimulateWheelInteraction(page, locationInViewport, { std::max(delta.width(), -std::numeric_limits<int>::max()), std::max(delta.height(), -std::numeric_limits<int>::max()) });

        if (!page->isProcessingWheelEvents()) {
            if (uint64_t cancelID = WebKit::swiftTakePendingFlushCallback(m_swiftStateID, 2, page->identifier().toUInt64()))
                completeVoidCallback(cancelID, String());
        }
    });
}
#endif
#endif // ENABLE(WEBDRIVER_ACTIONS_API)

static String normalizedBidiScriptEvaluationError(const String& errorType, const String& errorDetails)
{
    return WebKit::swiftNormalizedBidiScriptEvaluationError(errorType, errorDetails);
}

void WebAutomationSession::evaluateBidiScript(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle, const Inspector::Protocol::Automation::FrameHandle& frameHandle, const String& expression, bool awaitPromise, std::optional<double> maxObjectDepth, std::optional<double> maxDomDepth, const String& includeShadowTree, std::optional<double>&& callbackTimeout, CommandCallback<String>&& callback)
{
    auto page = webPageProxyForHandle(browsingContextHandle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS_IF(!page, FrameNotFound, "The browsing context is no longer available."_s);
    bool frameNotFound = false;
    auto frameID = webFrameIDForHandle(frameHandle, frameNotFound);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS_IF(frameNotFound, FrameNotFound, "The browsing context is no longer available."_s);

    uint64_t callbackID = storeStringCallback(WTF::move(callback));
    WebKit::swiftRegisterEvaluateCallback(m_swiftStateID, 1, callbackID);

    page->sendWithAsyncReplyToProcessContainingFrameWithoutDestinationIdentifier(frameID, Messages::WebAutomationSessionProxy::EvaluateBidiScript(page->webPageIDInProcessForFrame(frameID), frameID, expression, awaitPromise, maxObjectDepth, maxDomDepth, includeShadowTree, WTF::move(callbackTimeout)), CompletionHandler<void(String&&, String&&)> { [protectedThis = Ref { *this }, callbackID](String&& result, String&& errorType) {
        if (!WebKit::swiftTakeEvaluateCallback(protectedThis->m_swiftStateID, 1, callbackID))
            return;

        if (!errorType.isEmpty()) {
            protectedThis->completeStringCallback(callbackID, String(), normalizedBidiScriptEvaluationError(errorType, result));
            return;
        }

        protectedThis->completeStringCallback(callbackID, WTF::move(result), String());
    } });
}

void WebAutomationSession::locateNodesForBidi(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle, const Inspector::Protocol::Automation::FrameHandle& frameHandle, const String& locator, std::optional<Vector<String>>&& startNodeIdentifiers, std::optional<uint64_t> maxNodeCount, std::optional<double> maxObjectDepth, std::optional<double> maxDomDepth, const String& includeShadowTree, std::optional<WebCore::FrameIdentifier> containerFrameID, CommandCallback<String>&& callback)
{
    RefPtr page = webPageProxyForHandle(browsingContextHandle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS_IF(!page, FrameNotFound, "The browsing context is no longer available."_s);
    bool frameNotFound = false;
    auto frameID = webFrameIDForHandle(frameHandle, frameNotFound);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_AND_DETAILS_IF(frameNotFound, FrameNotFound, "The browsing context is no longer available."_s);

    page->sendWithAsyncReplyToProcessContainingFrameWithoutDestinationIdentifier(frameID, Messages::WebAutomationSessionProxy::LocateNodesForBidi(page->webPageIDInProcessForFrame(frameID), frameID, locator, WTF::move(startNodeIdentifiers), maxNodeCount, maxObjectDepth, maxDomDepth, includeShadowTree, containerFrameID), CompletionHandler<void(String&&, String&&)> { [callback = WTF::move(callback)](String&& result, String&& errorType) mutable {
        if (!errorType.isEmpty()) {
            callback(makeUnexpected(normalizedBidiScriptEvaluationError(errorType, result)));
            return;
        }

        callback(WTF::move(result));
    } });
}

#if ENABLE(WEBDRIVER_BIDI)
void WebAutomationSession::getBidiRealmInfo(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle, const Inspector::Protocol::Automation::FrameHandle& frameHandle, CompletionHandler<void(std::optional<RealmIdentifier>&&)>&& completionHandler)
{
    RefPtr page = webPageProxyForHandle(browsingContextHandle);
    if (!page)
        return completionHandler(std::nullopt);

    bool frameNotFound = false;
    auto frameID = webFrameIDForHandle(frameHandle, frameNotFound);
    if (frameNotFound)
        return completionHandler(std::nullopt);

    page->sendWithAsyncReplyToProcessContainingFrameWithoutDestinationIdentifier(frameID, Messages::WebAutomationSessionProxy::GetBidiRealmInfo(page->webPageIDInProcessForFrame(frameID), frameID), WTF::move(completionHandler));
}
#endif

#if ENABLE(WEBDRIVER_BIDI)
void WebAutomationSession::evaluateBidiCallFunction(const Inspector::Protocol::Automation::BrowsingContextHandle& browsingContextHandle, const Inspector::Protocol::Automation::FrameHandle& frameHandle, std::optional<RealmIdentifier> expectedRealmIdentifier, const String& functionDeclaration, Ref<JSON::Array>&& arguments, RefPtr<JSON::Object>&& thisValue, bool awaitPromise, std::optional<double> maxObjectDepth, std::optional<double> maxDomDepth, const String& includeShadowTree, bool userActivation, std::optional<double>&& callbackTimeout, CommandCallbackOf<String, RealmIdentifier>&& callback)
{
    auto page = webPageProxyForHandle(browsingContextHandle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);
    bool frameNotFound = false;
    auto frameID = webFrameIDForHandle(frameHandle, frameNotFound);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(frameNotFound, FrameNotFound);

    auto argumentsVector = WTF::map(arguments.get(), [](auto& argument) {
        return argument->toJSONString();
    });
    auto thisString = thisValue ? std::optional { thisValue->toJSONString() } : std::nullopt;

    page->sendWithAsyncReplyToProcessContainingFrameWithoutDestinationIdentifier(frameID, Messages::WebAutomationSessionProxy::EvaluateBidiCallFunction(page->webPageIDInProcessForFrame(frameID), frameID, expectedRealmIdentifier, functionDeclaration, argumentsVector, thisString, awaitPromise, maxObjectDepth, maxDomDepth, includeShadowTree, userActivation, WTF::move(callbackTimeout)), CompletionHandler<void(String&&, std::optional<RealmIdentifier>&&, String&&)> { [callback = WTF::move(callback)](String&& result, std::optional<RealmIdentifier>&& realmIdentifier, String&& errorType) mutable {
        if (!errorType.isEmpty())
            return callback(makeUnexpected(WTF::move(errorType)));
        if (!realmIdentifier)
            return callback(makeUnexpected(STRING_FOR_PREDEFINED_ERROR_NAME(InternalError)));
        callback({ { WTF::move(result), WTF::move(*realmIdentifier) } });
    } });
}
#endif

void WebAutomationSession::performMouseInteraction(const Inspector::Protocol::Automation::BrowsingContextHandle& handle, Ref<JSON::Object>&& requestedPosition, Inspector::Protocol::Automation::MouseButton mouseButton, Inspector::Protocol::Automation::MouseInteraction mouseInteraction, Ref<JSON::Array>&& keyModifierStrings, CommandCallback<Ref<Inspector::Protocol::Automation::Point>>&& callback)
{
#if !ENABLE(WEBDRIVER_MOUSE_INTERACTIONS)
    ASYNC_FAIL_WITH_PREDEFINED_ERROR(NotImplemented);
#else
    auto page = webPageProxyForHandle(handle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    auto parsed = WebKit::swiftParseMouseInteractionParams(requestedPosition.ptr(), keyModifierStrings.ptr());
    if (!parsed.getError().isEmpty())
        return callback(makeUnexpected(parsed.getError()));

    float floatX = parsed.getX();
    float floatY = parsed.getY();
    auto keyModifiers = OptionSet<WebEventModifier>::fromRaw(parsed.getModifiers());

    page->getWindowFrameWithCallback([this, protectedThis = Ref { *this }, callback = WTF::move(callback), page = protect(*page), floatX, floatY, mouseInteraction, mouseButton, keyModifiers](WebCore::FloatRect windowFrame) mutable {
        auto clamped = WebKit::swiftClampMouseCoordinates(floatX, floatY, windowFrame.size().width(), windowFrame.size().height());
        float clampedFloatX = clamped.getClampedFloatX();
        float clampedFloatY = clamped.getClampedFloatY();
        WebCore::IntPoint locationInViewport = WebCore::IntPoint(clamped.getIntX(), clamped.getIntY());

        auto mouseEventsFlushedCallback = [protectedThis = WTF::move(protectedThis), callback = WTF::move(callback), page, clampedFloatX, clampedFloatY](CommandResult<void> result) {
            if (!result) {
                callback(makeUnexpected(result.error()));
                return;
            }
            auto obscuredContentInsets = page->obscuredContentInsets();
            callback(Inspector::Protocol::Automation::Point::create()
                .setX(clampedFloatX - obscuredContentInsets.left())
                .setY(clampedFloatY - obscuredContentInsets.top())
                .release());
        };

        uint64_t newCallbackID = storeVoidCallback(WTF::move(mouseEventsFlushedCallback));
        if (uint64_t previousID = WebKit::swiftReplacePendingFlushCallback(m_swiftStateID, 0, page->identifier().toUInt64(), newCallbackID))
            completeVoidCallback(previousID, STRING_FOR_PREDEFINED_ERROR_NAME(Timeout));

        platformSimulateMouseInteraction(page, mouseInteraction, mouseButton, locationInViewport, keyModifiers, WebCore::mousePointerEventType());

        if (!page->isProcessingMouseEvents()) {
            if (uint64_t cancelID = WebKit::swiftTakePendingFlushCallback(m_swiftStateID, 0, page->identifier().toUInt64()))
                completeVoidCallback(cancelID, String());
        }
    });
#endif // ENABLE(WEBDRIVER_MOUSE_INTERACTIONS)
}

void WebAutomationSession::performKeyboardInteractions(const Inspector::Protocol::Automation::BrowsingContextHandle& handle, Ref<JSON::Array>&& interactions, CommandCallback<void>&& callback)
{
#if !ENABLE(WEBDRIVER_KEYBOARD_INTERACTIONS)
    ASYNC_FAIL_WITH_PREDEFINED_ERROR(NotImplemented);
#else
    auto page = webPageProxyForHandle(handle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    auto parsed = WebKit::swiftParseKeyboardInteractions(interactions.ptr());
    if (!parsed.getError().isEmpty())
        return callback(makeUnexpected(parsed.getError()));

    auto keyboardEventsFlushedCallback = [protectedThis = Ref { *this }, callback = WTF::move(callback), page = protect(*page)](Inspector::CommandResult<void> result) {
        if (!result) {
            callback(makeUnexpected(result.error()));
            return;
        }

        callback({ });
    };

    uint64_t newCallbackID = storeVoidCallback(WTF::move(keyboardEventsFlushedCallback));
    if (uint64_t previousID = WebKit::swiftReplacePendingFlushCallback(m_swiftStateID, 1, page->identifier().toUInt64(), newCallbackID))
        completeVoidCallback(previousID, STRING_FOR_PREDEFINED_ERROR_NAME(Timeout));

    for (swift::Int i = 0; i < parsed.getActionCount(); ++i) {
        auto action = parsed.actionAt(i);
        if (action.isVirtualKey())
            platformSimulateKeyboardInteraction(*page, action.getType(), action.getVirtualKey());
        else
            platformSimulateKeySequence(*page, action.getText());
    }
#endif // ENABLE(WEBDRIVER_KEYBOARD_INTERACTIONS)
}

void WebAutomationSession::performInteractionSequence(const Inspector::Protocol::Automation::BrowsingContextHandle& handle, const Inspector::Protocol::Automation::FrameHandle& frameHandle, Ref<JSON::Array>&& inputSources, Ref<JSON::Array>&& steps, CommandCallback<void>&& callback)
{
    // This command implements WebKit support for §17.5 Perform Actions.

#if !ENABLE(WEBDRIVER_ACTIONS_API)
    ASYNC_FAIL_WITH_PREDEFINED_ERROR(NotImplemented);
#else
    auto page = webPageProxyForHandle(handle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    bool frameNotFound = false;
    auto frameID = webFrameIDForHandle(frameHandle, frameNotFound);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(frameNotFound, WindowNotFound);

    StringVector existingSourceIDs;
    for (const auto& key : m_inputSources.keys())
        existingSourceIDs.append(key);

    auto parsed = WebKit::swiftParseInteractionSequence(inputSources.ptr(), steps.ptr(), WTF::move(existingSourceIDs));
    if (!parsed.getError().isEmpty())
        return callback(makeUnexpected(parsed.getError()));

    for (swift::Int i = 0; i < parsed.getSourceCount(); ++i) {
        auto source = parsed.sourceAt(i);
        m_inputSources.ensure(source.getSourceId(), [sourceType = source.getType()] {
            return SimulatedInputSource::create(sourceType);
        });
    }

    Vector<SimulatedInputKeyFrame> keyFrames;
    keyFrames.reserveInitialCapacity(parsed.getStepCount());
    for (swift::Int stepIndex = 0; stepIndex < parsed.getStepCount(); ++stepIndex) {
        auto step = parsed.stepAt(stepIndex);
        Vector<SimulatedInputKeyFrame::StateEntry> entries;
        entries.reserveInitialCapacity(step.getStateCount());
        for (swift::Int stateIndex = 0; stateIndex < step.getStateCount(); ++stateIndex) {
            auto parsedState = step.stateAt(stateIndex);
            Ref inputSource = *m_inputSources.get(parsedState.getSourceId());
            SimulatedInputSourceState sourceState { };

            for (swift::Int j = 0; j < parsedState.getPressedCharKeyCount(); ++j) {
                auto charKeyString = parsedState.pressedCharKeyAt(j);
#if ENABLE(WEBDRIVER_KEYBOARD_GRAPHEME_CLUSTERS)
                sourceState.pressedCharKeys.add(charKeyString);
#else
                if (auto charKey = pressedCharKey(charKeyString))
                    sourceState.pressedCharKeys.add(*charKey);
#endif
            }

            if (parsedState.getPressedVirtualKeyCount() > 0) {
                VirtualKeyMap pressedVirtualKeys;
                for (swift::Int j = 0; j < parsedState.getPressedVirtualKeyCount(); ++j) {
                    auto virtualKey = parsedState.pressedVirtualKeyAt(j);
                    pressedVirtualKeys.add(normalizedVirtualKey(virtualKey), virtualKey);
                }
                sourceState.pressedVirtualKeys = pressedVirtualKeys;
            }

            if (parsedState.hasPressedButton())
                sourceState.pressedMouseButton = parsedState.getPressedButton();
            if (parsedState.hasMouseInteraction())
                sourceState.mouseInteraction = parsedState.getMouseInteraction();
            if (parsedState.hasOrigin())
                sourceState.origin = parsedState.getOrigin();
            if (!parsedState.getNodeHandle().isNull())
                sourceState.nodeHandle = parsedState.getNodeHandle();
            if (parsedState.hasLocation())
                sourceState.location = WebCore::IntPoint(parsedState.getLocationX(), parsedState.getLocationY());
            if (parsedState.hasScrollDelta())
                sourceState.scrollDelta = WebCore::IntSize(parsedState.getScrollDeltaWidth(), parsedState.getScrollDeltaHeight());
            if (parsedState.hasDuration())
                sourceState.duration = Seconds::fromMilliseconds(parsedState.getDurationMilliseconds());

            entries.append(std::pair<SimulatedInputSource&, SimulatedInputSourceState> { inputSource, sourceState });
        }
        keyFrames.append(SimulatedInputKeyFrame(WTF::move(entries)));
    }

    runInteractionSequence(*page, frameID, WTF::move(keyFrames), m_inputSources, SimulatedInputRunOptions { }, [protectedThis = Ref { *this }, callback = WTF::move(callback)](std::optional<AutomationCommandError> error) {
        if (error)
            callback(makeUnexpected(error.value().toProtocolString()));
        else
            callback({ });
    });
#endif // ENABLE(WEBDRIVER_ACTIONS_API)
}

void WebAutomationSession::cancelInteractionSequence(const Inspector::Protocol::Automation::BrowsingContextHandle& handle, const Inspector::Protocol::Automation::FrameHandle& frameHandle, CommandCallback<void>&& callback)
{
    // This command implements WebKit support for §17.6 Release Actions.

#if !ENABLE(WEBDRIVER_ACTIONS_API)
    ASYNC_FAIL_WITH_PREDEFINED_ERROR(NotImplemented);
#else
    auto page = webPageProxyForHandle(handle);
    if (!page) {
        // Input state is per session and outlives the page, so reset it even though there is nowhere
        // to dispatch release events to. Otherwise every later interaction in the session sees keys
        // that are still held down. Modifier state has to be reset along with it: it only changes
        // when a release is dispatched, so it would otherwise stay set with nothing left to clear it.
        m_inputSources.clear();
#if ENABLE(WEBDRIVER_KEYBOARD_INTERACTIONS)
        m_currentModifiers = 0;
#endif
        ASYNC_FAIL_WITH_PREDEFINED_ERROR(WindowNotFound);
    }

    bool frameNotFound = false;
    auto frameID = webFrameIDForHandle(frameHandle, frameNotFound);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(frameNotFound, WindowNotFound);

    Vector<SimulatedInputKeyFrame> keyFrames({ SimulatedInputKeyFrame::keyFrameToResetInputSources(m_inputSources) });
    Ref inputDispatcher = inputDispatcherForPage(*page);
    inputDispatcher->cancel(AUTOMATION_COMMAND_ERROR_WITH_NAME(InternalError));
    
    inputDispatcher->run(frameID, WTF::move(keyFrames), m_inputSources, SimulatedInputRunOptions { }, [this, protectedThis = Ref { *this }, callback = WTF::move(callback)](std::optional<AutomationCommandError> error) {
        if (error)
            callback(makeUnexpected(error.value().toProtocolString()));
        else
            callback({ });
        m_inputSources.clear();
    });
#endif // ENABLE(WEBDRIVER_ACTIONS_API)
}

void WebAutomationSession::takeScreenshot(const Inspector::Protocol::Automation::BrowsingContextHandle& handle, const Inspector::Protocol::Automation::FrameHandle& frameHandle, const Inspector::Protocol::Automation::NodeHandle& nodeHandle, std::optional<bool>&& optionalScrollIntoViewIfNeeded, std::optional<bool>&& optionalClipToViewport, CommandCallback<String>&& callback)
{
    auto page = webPageProxyForHandle(handle);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!page, WindowNotFound);

    bool frameNotFound = false;
    auto frameID = webFrameIDForHandle(frameHandle, frameNotFound);
    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(frameNotFound, WindowNotFound);
    bool scrollIntoViewIfNeeded = optionalScrollIntoViewIfNeeded && *optionalScrollIntoViewIfNeeded;
    bool clipToViewport = optionalClipToViewport && *optionalClipToViewport;

#if PLATFORM(COCOA) || (!PLATFORM(GTK) && !PLATFORM(WPE))
    auto ipcCompletionHandler = [] (CommandCallback<String>&& callback) mutable {
        return CompletionHandler<void(std::optional<ShareableBitmap::Handle>&&, String&&)> { [callback = WTF::move(callback)] (std::optional<ShareableBitmap::Handle>&& imageDataHandle, String&& errorType) mutable {
            if (!errorType.isEmpty())
                return callback(makeUnexpected(STRING_FOR_PREDEFINED_ERROR_MESSAGE(errorType)));

            ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!imageDataHandle, InternalError);
            std::optional<String> base64EncodedData = platformGetBase64EncodedPNGData(WTF::move(*imageDataHandle));
            ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!base64EncodedData, InternalError);

            callback(base64EncodedData.value());
        } };
    };
#endif
#if PLATFORM(COCOA)
    // We can only get viewport-bounded snapshots from the UIProcess (the on-screen window capture is physically clipped
    // to the visible viewport), so fall back to taking the snapshot in the WebProcess whenever we need pixels outside the
    // viewport: either a specific element (which may be scrolled out of view) or a non-clipped whole-page snapshot, which
    // must expand to the full document contentsSize() rather than just the viewport. See <webkit.org/b/317220>.
    if (!nodeHandle.isEmpty() || !clipToViewport) {
        // With Site Isolation, a WebProcess can only paint the frames that it hosts. Get the rect from it, and let
        // WebPageProxy::takeSnapshot() paint it, which has the frames hosted by other processes drawn too.
        if (protect(page->preferences())->siteIsolationEnabled()) {
            CompletionHandler<void(std::optional<String>&&, WebCore::IntRect&&)> completionHandler = [page = protect(*page), callback = WTF::move(callback)](std::optional<String>&& optionalError, WebCore::IntRect&& rect) mutable {
                ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF_SET(optionalError);

                page->takeSnapshot(rect, { }, SnapshotOption::Shareable, [callback = WTF::move(callback)](CGImageRef image) mutable {
                    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!image, ScreenshotError);

                    std::optional<String> base64EncodedData = platformGetBase64EncodedPNGData(image);
                    ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!base64EncodedData, InternalError);

                    callback(base64EncodedData.value());
                });
            };
            page->sendWithAsyncReplyToProcessContainingFrameWithoutDestinationIdentifier(frameID, Messages::WebAutomationSessionProxy::DocumentRectForScreenshot(page->webPageIDInProcessForFrame(frameID), frameID, nodeHandle, scrollIntoViewIfNeeded, clipToViewport), WTF::move(completionHandler));
            return;
        }

        return page->sendWithAsyncReplyToProcessContainingFrameWithoutDestinationIdentifier(frameID, Messages::WebAutomationSessionProxy::TakeScreenshot(page->webPageIDInProcessForFrame(frameID), frameID, nodeHandle, scrollIntoViewIfNeeded, clipToViewport), ipcCompletionHandler(WTF::move(callback)));
    }
#endif
#if PLATFORM(GTK) || PLATFORM(COCOA) || PLATFORM(WPE)
    Function<void(WebPageProxy&, std::optional<WebCore::IntRect>&&, CommandCallback<String>&&)> takeViewSnapshot = [](WebPageProxy& page, std::optional<WebCore::IntRect>&& rect, CommandCallback<String>&& callback) {
        page.callAfterNextPresentationUpdate([page = protect(page), rect = WTF::move(rect), callback = WTF::move(callback)] () mutable {
            auto snapshotView = [page, rect = WTF::move(rect), callback = WTF::move(callback)] mutable {
                RefPtr snapshot = page->takeViewSnapshot(WTF::move(rect), ForceSoftwareCapturingViewportSnapshot::Yes);
                ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!snapshot, InternalError);

                std::optional<String> base64EncodedData = platformGetBase64EncodedPNGData(*snapshot);
                ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF(!base64EncodedData, InternalError);

                callback(base64EncodedData.value());
            };
#if PLATFORM(MAC)
            // The view snapshot is a window server capture, and the layer changes this presentation update waited for haven't reached the window server yet.
            platformCallAfterWindowServerDrawsView(page, WTF::move(snapshotView));
#else
            snapshotView();
#endif
        });
    };

    if (nodeHandle.isEmpty()) {
        takeViewSnapshot(*page, std::nullopt, WTF::move(callback));
        return;
    }

    CompletionHandler<void(std::optional<String>&&, WebCore::IntRect&&)> completionHandler = [page = protect(*page), callback = WTF::move(callback), takeViewSnapshot = WTF::move(takeViewSnapshot)](std::optional<String>&& optionalError, WebCore::IntRect&& rect) mutable {
        ASYNC_FAIL_WITH_PREDEFINED_ERROR_IF_SET(optionalError);

        takeViewSnapshot(page.get(), WTF::move(rect), WTF::move(callback));
    };

    page->sendWithAsyncReplyToProcessContainingFrameWithoutDestinationIdentifier(frameID, Messages::WebAutomationSessionProxy::SnapshotRectForScreenshot(page->webPageIDInProcessForFrame(frameID), frameID, nodeHandle, scrollIntoViewIfNeeded, clipToViewport), WTF::move(completionHandler));
#else
    page->sendWithAsyncReplyToProcessContainingFrameWithoutDestinationIdentifier(frameID, Messages::WebAutomationSessionProxy::TakeScreenshot(page->webPageIDInProcessForFrame(frameID), frameID, nodeHandle, scrollIntoViewIfNeeded, clipToViewport), ipcCompletionHandler(WTF::move(callback)));
#endif
}

// A reference this session never issued must report "no such element", so the record
// cannot be probabilistic and cannot be dropped wholesale. It can be bounded: a client
// holding a handle older than this many issued since, in the same frame, is beyond what
// any real automation script does, and the cost of being wrong is the pre-fix error
// rather than a crash. Roughly 1 MB per frame at this size.
void WebAutomationSession::addKnownNodeReference(WebCore::FrameIdentifier frameID, const String& nodeHandle)
{
    WebKit::swiftAddKnownNodeReference(m_swiftStateID, 0, frameID.toUInt64(), nodeHandle);
}

void WebAutomationSession::isKnownNodeReference(WebCore::FrameIdentifier frameID, const String& nodeHandle, CompletionHandler<void(bool)>&& completionHandler)
{
    completionHandler(WebKit::swiftIsKnownNodeReference(m_swiftStateID, 0, frameID.toUInt64(), nodeHandle));
}

#if ENABLE(WEBDRIVER_BIDI)
// Every web process in the process pool reports realms and console messages, including the ones of pages that the
// automation client doesn't control, such as pages that the browser's user opened. Only report frames of pages that
// the session controls, and only from the process that hosts the frame or is loading a new document into it. A
// message from another process is dropped rather than treated as a violation, because a frame can move to another
// process while the old one's messages are on their way.
static RefPtr<WebFrameProxy> frameControlledBySession(const WebAutomationSession& session, IPC::Connection& connection, WebCore::FrameIdentifier frameID)
{
    RefPtr frame = WebFrameProxy::webFrame(frameID);
    if (!frame)
        return nullptr;

    Ref process = WebProcessProxy::fromConnection(connection);
    if (&frame->process() != process.ptr() && &frame->provisionalLoadProcess() != process.ptr())
        return nullptr;

    RefPtr page = frame->page();
    if (!page || page->activeAutomationSession().get() != &session)
        return nullptr;

    return frame;
}
#endif

void WebAutomationSession::logEntryAdded(IPC::Connection& connection, WebCore::FrameIdentifier frameID, const JSC::MessageSource& messageSource, const JSC::MessageLevel& messageLevel, const String& messageText, const JSC::MessageType& messageType, const WallTime& timestamp)
{
#if ENABLE(WEBDRIVER_BIDI)
    RefPtr frame = frameControlledBySession(*this, connection, frameID);
    if (!frame)
        return;

    m_bidiProcessor->emitEventIfEnabled(BidiEventNames::Log::EntryAdded, bidiSubscriptionScopeForFrame(*frame), [&] {
        // FIXME Support getting source information
        // https://bugs.webkit.org/show_bug.cgi?id=282978
        String sourceString;

        auto level = WebKit::swiftLogEntryLevel(static_cast<int32_t>(messageType), static_cast<int32_t>(messageLevel));
        auto method = WebKit::swiftLogEntryMethodName(static_cast<int32_t>(messageType), static_cast<int32_t>(messageLevel));
        auto type = WebKit::swiftLogEntryType(messageSource == JSC::MessageSource::JS);
        auto milliseconds = timestamp.secondsSinceEpoch().milliseconds();

        // FIXME Get browsing context handle and source info
        // https://bugs.webkit.org/show_bug.cgi?id=282981
        m_bidiProcessor->logDomainNotifier().entryAdded(level, sourceString, messageText, milliseconds, type, method);
    });
#else
    UNUSED_PARAM(connection);
    UNUSED_PARAM(frameID);
    UNUSED_PARAM(messageSource);
    UNUSED_PARAM(messageLevel);
    UNUSED_PARAM(messageText);
    UNUSED_PARAM(messageType);
    UNUSED_PARAM(timestamp);
#endif
}

#if ENABLE(WEBDRIVER_BIDI)
void WebAutomationSession::scriptRealmCreated(IPC::Connection& connection, WebCore::FrameIdentifier frameID, RealmIdentifier realmIdentifier, IPC::Untrusted<WebCore::SecurityOriginData>&& untrustedOrigin)
{
    Ref process = WebProcessProxy::fromConnection(connection);
    MESSAGE_CHECK_BASE(realmIdentifier.processIdentifier() == process->coreProcessIdentifier(), connection);

    RefPtr frame = frameControlledBySession(*this, connection, frameID);
    if (!frame)
        return;

    auto browsingContext = effectiveHandleForWebFrameProxy(*frame);
    if (browsingContext.isEmpty())
        return;

    RefPtr page = frame->page();
    if (!page)
        return;

    auto& scriptAgent = m_bidiProcessor->scriptAgent();
    MESSAGE_CHECK_BASE(!scriptAgent.activeRealms().contains(realmIdentifier), connection);

    // Not security sensitive because it labels a realm for the automation client which already has full control of the browser.
    auto origin = WTF::move(untrustedOrigin).unsafeExtractWithoutValidation(IPC::UnvalidatedReason::NotSecuritySensitive);
    scriptAgent.notifyRealmCreatedFromBrowsingContext(realmIdentifier, frameID, browsingContext, handleForWebPageProxy(*page), origin);
}

void WebAutomationSession::scriptRealmDestroyed(IPC::Connection& connection, WebCore::FrameIdentifier frameID, RealmIdentifier realmIdentifier)
{
    Ref process = WebProcessProxy::fromConnection(connection);
    MESSAGE_CHECK_BASE(realmIdentifier.processIdentifier() == process->coreProcessIdentifier(), connection);

    // Look up the realm in m_activeRealms to get its browsing context.
    // This avoids a race where the IPC message arrives after WebFrameProxy is destroyed
    // (common for iframe removal and cross-process navigations).
    auto& scriptAgent = m_bidiProcessor->scriptAgent();
    auto it = scriptAgent.activeRealms().find(realmIdentifier);
    if (it == scriptAgent.activeRealms().end())
        return; // Realm not found or already destroyed.

    MESSAGE_CHECK_BASE(it->value.type == Inspector::Protocol::BidiScript::RealmType::Window, connection);
    MESSAGE_CHECK_BASE(it->value.context.has_value(), connection);
    MESSAGE_CHECK_BASE(it->value.frameIdentifier == frameID, connection);
    scriptAgent.notifyRealmDestroyedFromBrowsingContext(realmIdentifier, *it->value.context);
}

void WebAutomationSession::scriptDedicatedWorkerRealmCreated(IPC::Connection& connection, const String& workerIdentifier, WebCore::FrameIdentifier ownerFrameIdentifier, RealmIdentifier realmIdentifier, RealmIdentifier ownerRealmIdentifier, IPC::Untrusted<WebCore::SecurityOriginData>&& untrustedOrigin)
{
    Ref process = WebProcessProxy::fromConnection(connection);
    MESSAGE_CHECK_BASE(realmIdentifier.processIdentifier() == process->coreProcessIdentifier(), connection);
    MESSAGE_CHECK_BASE(ownerRealmIdentifier.processIdentifier() == process->coreProcessIdentifier(), connection);
    MESSAGE_CHECK_BASE(realmIdentifier != ownerRealmIdentifier, connection);

    RefPtr ownerFrame = frameControlledBySession(*this, connection, ownerFrameIdentifier);
    if (!ownerFrame)
        return;

    if (!ownerFrame->isMainFrame())
        return;

    RefPtr page = ownerFrame->page();
    if (!page)
        return;

    String ownerBrowsingContext = WebKit::swiftExistingHandleForPageID(m_swiftStateID, page->identifier().toUInt64());
    if (ownerBrowsingContext.isEmpty())
        return;

    auto& scriptAgent = m_bidiProcessor->scriptAgent();
    auto ownerRealmIterator = scriptAgent.activeRealms().find(ownerRealmIdentifier);
    if (ownerRealmIterator == scriptAgent.activeRealms().end())
        return;

    MESSAGE_CHECK_BASE(ownerRealmIterator->value.type == Inspector::Protocol::BidiScript::RealmType::Window, connection);
    MESSAGE_CHECK_BASE(ownerRealmIterator->value.frameIdentifier == ownerFrameIdentifier, connection);
    MESSAGE_CHECK_BASE(ownerRealmIterator->value.context.has_value(), connection);
    MESSAGE_CHECK_BASE(*ownerRealmIterator->value.context == ownerBrowsingContext, connection);

    if (auto existingWorkerMatches = scriptAgent.dedicatedWorkerRealmMatches(realmIdentifier, workerIdentifier, ownerFrameIdentifier, ownerRealmIdentifier))
        MESSAGE_CHECK_BASE(*existingWorkerMatches, connection);
    else
        MESSAGE_CHECK_BASE(!scriptAgent.activeRealms().contains(realmIdentifier), connection);

    // Not security sensitive because it labels a realm for the automation client which already has full control of the browser.
    auto origin = WTF::move(untrustedOrigin).unsafeExtractWithoutValidation(IPC::UnvalidatedReason::NotSecuritySensitive);
    scriptAgent.notifyRealmCreatedFromWorker(workerIdentifier, ownerFrameIdentifier, realmIdentifier, ownerRealmIdentifier, ownerBrowsingContext, origin);
}

void WebAutomationSession::scriptDedicatedWorkerRealmDestroyed(IPC::Connection& connection, const String& workerIdentifier, WebCore::FrameIdentifier ownerFrameIdentifier, RealmIdentifier realmIdentifier, RealmIdentifier ownerRealmIdentifier)
{
    Ref process = WebProcessProxy::fromConnection(connection);
    MESSAGE_CHECK_BASE(realmIdentifier.processIdentifier() == process->coreProcessIdentifier(), connection);
    MESSAGE_CHECK_BASE(ownerRealmIdentifier.processIdentifier() == process->coreProcessIdentifier(), connection);
    MESSAGE_CHECK_BASE(realmIdentifier != ownerRealmIdentifier, connection);

    auto& scriptAgent = m_bidiProcessor->scriptAgent();
    auto existingWorkerMatches = scriptAgent.dedicatedWorkerRealmMatches(realmIdentifier, workerIdentifier, ownerFrameIdentifier, ownerRealmIdentifier);
    if (!existingWorkerMatches)
        return;

    MESSAGE_CHECK_BASE(*existingWorkerMatches, connection);
    scriptAgent.notifyRealmDestroyedFromWorker(workerIdentifier, ownerFrameIdentifier, realmIdentifier, ownerRealmIdentifier);
}
#endif

#if !PLATFORM(COCOA) && !USE(CAIRO) && !USE(SKIA)
std::optional<String> WebAutomationSession::platformGetBase64EncodedPNGData(ShareableBitmap::Handle&&)
{
    return std::nullopt;
}

std::optional<String> WebAutomationSession::platformGetBase64EncodedPNGData(const ViewSnapshot&)
{
    return std::nullopt;
}
#endif // !PLATFORM(COCOA) && !USE(CAIRO) && !USE(SKIA)

#if !PLATFORM(COCOA)
std::optional<String> WebAutomationSession::platformGenerateLocalFilePathForRemoteFile(const String&, const String&)
{
    return std::nullopt;
}
#endif // !PLATFORM(COCOA)

} // namespace WebKit
