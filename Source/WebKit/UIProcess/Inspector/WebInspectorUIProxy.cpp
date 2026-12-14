/*
 * Copyright (C) 2010-2025 Apple Inc. All rights reserved.
 * Portions Copyright (c) 2011 Motorola Mobility, Inc. All rights reserved.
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
#include "WebInspectorUIProxy.h"

#include "APIInspectorClient.h"
#include "APINavigation.h"
#include "APIPageConfiguration.h"
#include "APIProcessPoolConfiguration.h"
#include "APIUIClient.h"
#include "InspectorBrowserAgent.h"
#include "MessageSenderInlines.h"
#include "PageClient.h"
#include "WebAutomationSession.h"
#include "WebFrameProxy.h"
#include "WebInspectorBackendMessages.h"
#include "WebInspectorBackendProxyMessages.h"
#include "WebInspectorInterruptDispatcherMessages.h"
#include "WebInspectorUIExtensionControllerProxy.h"
#include "WebInspectorUIMessages.h"
#include "WebInspectorUIProxyMessages.h"
#include "WebPageGroup.h"
#include "WebPageInspectorController.h"
#include "WebPageProxy.h"
#include "WebPreferences.h"
#include "WebProcessPool.h"
#include "WebProcessProxy.h"
#include <WebCore/CertificateInfo.h>
#include <WebCore/MockRealtimeMediaSourceCenter.h>
#include <WebCore/NotImplemented.h>
#include <pal/text/TextEncoding.h>
#include <wtf/SetForScope.h>

#if ENABLE(INSPECTOR_EXTENSIONS)
#include "WebExtensionController.h"
#endif

#if PLATFORM(GTK)
#include "WebInspectorUIProxyClient.h"
#endif

namespace WebKit {
using namespace WebCore;

const unsigned WebInspectorUIProxy::minimumWindowWidth = 500;
const unsigned WebInspectorUIProxy::minimumWindowHeight = 400;

const unsigned WebInspectorUIProxy::initialWindowWidth = 1000;
const unsigned WebInspectorUIProxy::initialWindowHeight = 650;

WebInspectorUIProxy::WebInspectorUIProxy(WebPageProxy& inspectedPage)
    : m_backend(WebInspectorBackendProxy::create(*this))
    , m_inspectedPage(inspectedPage)
    , m_inspectorClient(makeUnique<API::InspectorClient>())
    , m_inspectedPageIdentifier(inspectedPage.identifier())
#if PLATFORM(MAC)
    , m_closeFrontendAfterInactivityTimer(RunLoop::mainSingleton(), "WebInspectorUIProxy::CloseFrontendAfterInactivityTimer"_s, this, &WebInspectorUIProxy::closeFrontendAfterInactivityTimerFired)
#endif
{
    protect(inspectedPage.legacyMainFrameProcess())->addMessageReceiver(Messages::WebInspectorBackendProxy::messageReceiverName(), m_inspectedPage->webPageIDInMainFrameProcess(), m_backend.get());
}

WebInspectorUIProxy::~WebInspectorUIProxy() = default;

void WebInspectorUIProxy::setInspectorClient(std::unique_ptr<API::InspectorClient>&& inspectorClient)
{
    m_inspectorClient = WTF::move(inspectorClient);
    updateSiteIsolationDisablingAvailable();
}

WebPreferences& WebInspectorUIProxy::inspectorPagePreferences() const
{
    RELEASE_ASSERT(m_inspectorPage);
    return inspectorPage()->pageGroup().preferences();
}

void WebInspectorUIProxy::sendMessageToFrontend(const String& message)
{
    if (RefPtr inspectorPage = m_inspectorPage)
        protect(inspectorPage->legacyMainFrameProcess())->send(Messages::WebInspectorUI::SendMessageToFrontend(message), inspectorPage->webPageIDInMainFrameProcess());
}

// FIXME: (rdar://192229333) Implement in Swift when @cxx @implementation supports move-only rvalue references.
void WebInspectorUIProxy::setFrontendConnection(IPC::Connection::Handle&& connectionIdentifier)
{
    RefPtr inspectedPage = m_inspectedPage;
    if (!inspectedPage)
        return;

    protect(inspectedPage->legacyMainFrameProcess())->send(Messages::WebInspectorBackend::SetFrontendConnection(WTF::move(connectionIdentifier)), inspectedPage->webPageIDInMainFrameProcess());
}

void WebInspectorUIProxy::setSheetRect(const FloatRect& rect)
{
    platformSetSheetRect(rect);
}

bool WebInspectorUIProxy::isMainOrTestInspectorPage(const URL& url)
{
    return swiftIsMainOrTestInspectorPage(url.protocol().toString(), PAL::decodeURLEscapeSequences(url.path()));
}

void WebInspectorUIProxy::sendMessageToBackend(const String& message)
{
    if (RefPtr inspectedPage = m_inspectedPage)
        inspectedPage->inspectorController().dispatchMessageFromFrontend(message);
}

void WebInspectorUIProxy::openURLExternally(const String& url)
{
    if (m_inspectorClient)
        m_inspectorClient->openURLExternally(*this, url);
}

void WebInspectorUIProxy::revealFileExternally(const String& path)
{
    platformRevealFileExternally(path);
}

void WebInspectorUIProxy::inspectedURLChanged(const String& urlString)
{
    platformInspectedURLChanged(urlString);
}

void WebInspectorUIProxy::showCertificate(const CertificateInfo& certificateInfo)
{
    platformShowCertificate(certificateInfo);
}

// FIXME: (rdar://192229333) Implement in Swift when @cxx @implementation supports rvalue references and move-only CompletionHandler&&.
void WebInspectorUIProxy::takeTimelineScreenshot(const WebCore::IntRect& rect, double timestamp, CompletionHandler<void()>&& completionHandler)
{
    RefPtr inspectedPage = m_inspectedPage;
    if (!inspectedPage) {
        completionHandler();
        return;
    }

    inspectedPage->inspectorController().takeTimelineScreenshot(rect, timestamp, WTF::move(completionHandler));
}

void WebInspectorUIProxy::pageTargetEmulatedMediaChanged(IPC::Connection& connection, const String& media)
{
    Ref relayingProcess = WebProcessProxy::fromConnection(connection);
    swiftPageTargetEmulatedMediaChanged(relayingProcess->coreProcessIdentifier(), media);
}

void WebInspectorUIProxy::save(Vector<InspectorFrontendClient::SaveData>&& saveDatas, bool forceSaveAs)
{
    if (!queryFlag(BoolQuery::DeveloperExtrasEnabled))
        return;

    ASSERT(!saveDatas.isEmpty());
    if (saveDatas.isEmpty())
        return;

    ASSERT(!saveDatas[0].url.isEmpty());
    if (saveDatas[0].url.isEmpty())
        return;

    platformSave(WTF::move(saveDatas), forceSaveAs);
}

void WebInspectorUIProxy::load(const String& path, CompletionHandler<void(const String&)>&& completionHandler)
{
    if (!queryFlag(BoolQuery::DeveloperExtrasEnabled))
        return;

    ASSERT(!path.isEmpty());
    if (path.isEmpty())
        return;

    platformLoad(path, WTF::move(completionHandler));
}

void WebInspectorUIProxy::pickColorFromScreen(CompletionHandler<void(const std::optional<WebCore::Color>&)>&& completionHandler)
{
    if (!queryFlag(BoolQuery::DeveloperExtrasEnabled)) {
        completionHandler({ });
        return;
    }

    platformPickColorFromScreen(WTF::move(completionHandler));
}

void WebInspectorUIProxy::evaluateInFrontendForTesting(const String& expression)
{
    if (RefPtr inspectorPage = m_inspectorPage)
        protect(inspectorPage->legacyMainFrameProcess())->send(Messages::WebInspectorUI::EvaluateInFrontendForTesting(expression), inspectorPage->webPageIDInMainFrameProcess());
}

// FIXME: Move IPC, preferences, and client adapters to Swift when WebProcessProxy, WebPreferences, and API::InspectorClient are exposed to Swift.
bool WebInspectorUIProxy::createPlatformFrontendPageAndAssign()
{
    RefPtr inspectorPage = platformCreateFrontendPage();
    m_inspectorPage = inspectorPage.get();
    ASSERT(inspectorPage);
    return !!inspectorPage;
}

void WebInspectorUIProxy::sendBackendMessage(BackendMessage message)
{
    RefPtr inspectedPage = m_inspectedPage;
    if (!inspectedPage)
        return;

    Ref process = inspectedPage->legacyMainFrameProcess();
    auto pageID = inspectedPage->webPageIDInMainFrameProcess();
    switch (message) {
    case BackendMessage::Close:
        process->send(Messages::WebInspectorBackend::Close(), pageID);
        return;
    case BackendMessage::ShowConsole:
        process->send(Messages::WebInspectorBackend::ShowConsole(), pageID);
        return;
    case BackendMessage::ShowResources:
        process->send(Messages::WebInspectorBackend::ShowResources(), pageID);
        return;
    case BackendMessage::StartPageProfiling:
        process->send(Messages::WebInspectorBackend::StartPageProfiling(), pageID);
        return;
    case BackendMessage::StopPageProfiling:
        process->send(Messages::WebInspectorBackend::StopPageProfiling(), pageID);
        return;
    case BackendMessage::StartElementSelection:
        process->send(Messages::WebInspectorBackend::StartElementSelection(), pageID);
        return;
    case BackendMessage::StopElementSelection:
        process->send(Messages::WebInspectorBackend::StopElementSelection(), pageID);
        return;
    case BackendMessage::SetAttachedTrue:
        process->send(Messages::WebInspectorBackend::SetAttached(true), pageID);
        return;
    case BackendMessage::SetAttachedFalse:
        process->send(Messages::WebInspectorBackend::SetAttached(false), pageID);
        return;
    }
}

void WebInspectorUIProxy::sendFrontendMessage(FrontendMessage message)
{
    RefPtr inspectorPage = m_inspectorPage;
    if (!inspectorPage)
        return;

    Ref process = inspectorPage->legacyMainFrameProcess();
    auto pageID = inspectorPage->webPageIDInMainFrameProcess();
    switch (message) {
    case FrontendMessage::UpdateConnection:
        process->send(Messages::WebInspectorUI::UpdateConnection(), pageID);
        return;
    case FrontendMessage::AttachedBottom:
        process->send(Messages::WebInspectorUI::AttachedBottom(), pageID);
        return;
    case FrontendMessage::AttachedRight:
        process->send(Messages::WebInspectorUI::AttachedRight(), pageID);
        return;
    case FrontendMessage::AttachedLeft:
        process->send(Messages::WebInspectorUI::AttachedLeft(), pageID);
        return;
    case FrontendMessage::Detached:
        process->send(Messages::WebInspectorUI::Detached(), pageID);
        return;
    case FrontendMessage::SetIsVisibleTrue:
        process->send(Messages::WebInspectorUI::SetIsVisible(true), pageID);
        return;
    case FrontendMessage::SetIsVisibleFalse:
        process->send(Messages::WebInspectorUI::SetIsVisible(false), pageID);
        return;
    case FrontendMessage::SetDockingUnavailableTrue:
        process->send(Messages::WebInspectorUI::SetDockingUnavailable(true), pageID);
        return;
    case FrontendMessage::SetDockingUnavailableFalse:
        process->send(Messages::WebInspectorUI::SetDockingUnavailable(false), pageID);
        return;
    case FrontendMessage::SystemAppearanceDidChange:
        process->send(Messages::WebInspectorUI::SystemAppearanceDidChange(), pageID);
        return;
    }
}

void WebInspectorUIProxy::sendConnectMessages()
{
    RefPtr inspectedPage = m_inspectedPage;
    if (!inspectedPage)
        return;

    Ref legacyMainFrameProcess = inspectedPage->legacyMainFrameProcess();
    legacyMainFrameProcess->send(Messages::WebInspectorInterruptDispatcher::NotifyNeedDebuggerBreak(), 0);
    legacyMainFrameProcess->sendWithAsyncReply(
        Messages::WebInspectorBackend::Show(),
        [this, protectedThis = Ref { *this }](bool success) {
            if (success)
                openLocalInspectorFrontend();
        },
        inspectedPage->webPageIDInMainFrameProcess());
}

void WebInspectorUIProxy::sendEstablishConnection(unsigned level)
{
    if (RefPtr inspectorPage = m_inspectorPage)
        protect(inspectorPage->legacyMainFrameProcess())->send(Messages::WebInspectorUI::EstablishConnection(m_inspectedPageIdentifier, infoForLocalDebuggable(), m_underTest, level), inspectorPage->webPageIDInMainFrameProcess());
}

void WebInspectorUIProxy::sendShowMainResourceForFrameIPC(WebCore::FrameIdentifier frameID)
{
    if (RefPtr inspectedPage = m_inspectedPage)
        inspectedPage->sendToProcessContainingFrame(frameID, Messages::WebInspectorBackend::ShowMainResourceForFrame(frameID));
}

void WebInspectorUIProxy::setDiagnosticLoggingAvailable(bool available)
{
#if ENABLE(INSPECTOR_TELEMETRY)
    if (RefPtr inspectorPage = m_inspectorPage)
        protect(inspectorPage->legacyMainFrameProcess())->send(Messages::WebInspectorUI::SetDiagnosticLoggingAvailable(available), inspectorPage->webPageIDInMainFrameProcess());
#else
    UNUSED_PARAM(available);
#endif
}

void WebInspectorUIProxy::sendSiteIsolationDisablingAvailableIPC(bool available)
{
    if (RefPtr inspectorPage = m_inspectorPage)
        protect(inspectorPage->legacyMainFrameProcess())->send(Messages::WebInspectorUI::SetSiteIsolationDisablingAvailable(available), inspectorPage->webPageIDInMainFrameProcess());
}

void WebInspectorUIProxy::registerBackendMessageReceiver(WebPageProxy& inspectedPage)
{
    protect(inspectedPage.legacyMainFrameProcess())->addMessageReceiver(Messages::WebInspectorBackendProxy::messageReceiverName(), inspectedPage.webPageIDInMainFrameProcess(), m_backend.get());
}

void WebInspectorUIProxy::unregisterBackendMessageReceiver()
{
    if (RefPtr inspectedPage = m_inspectedPage)
        protect(inspectedPage->legacyMainFrameProcess())->removeMessageReceiver(Messages::WebInspectorBackendProxy::messageReceiverName(), inspectedPage->webPageIDInMainFrameProcess());
}

void WebInspectorUIProxy::registerFrontendMessageReceiver()
{
    RefPtr inspectorPage = m_inspectorPage;
    if (!inspectorPage)
        return;

    trackInspectorPage(*inspectorPage, protect(inspectedPage()).get());
    protect(inspectorPage->legacyMainFrameProcess())->addMessageReceiver(Messages::WebInspectorUIProxy::messageReceiverName(), m_inspectedPageIdentifier, *this);

#if ENABLE(INSPECTOR_EXTENSIONS)
    m_extensionController = WebInspectorUIExtensionControllerProxy::create(*inspectorPage);
#endif
}

void WebInspectorUIProxy::unregisterFrontendMessageReceiver()
{
    RefPtr inspectorPage = m_inspectorPage.get();
    if (!inspectorPage)
        return;

    untrackInspectorPage(*inspectorPage);
    Ref inspectorPageProcess = inspectorPage->legacyMainFrameProcess();
    inspectorPageProcess->send(Messages::WebInspectorUI::SetIsVisible(false), inspectorPage->webPageIDInMainFrameProcess());
    inspectorPageProcess->removeMessageReceiver(Messages::WebInspectorUIProxy::messageReceiverName(), m_inspectedPageIdentifier);
}

void WebInspectorUIProxy::finishExtensionControllerFrontendClose()
{
#if ENABLE(INSPECTOR_EXTENSIONS)
    // This extension controller may be kept alive by the IPC dispatcher beyond the point
    // when m_inspectorPage is cleared below. Notify the controller so it can clean up before then.
    if (RefPtr controller = extensionController())
        controller->inspectorFrontendWillClose();
    m_extensionController = nullptr;
#endif
}

void WebInspectorUIProxy::effectiveAppearanceDidChange(WebCore::InspectorFrontendClient::Appearance appearance)
{
#if ENABLE(INSPECTOR_EXTENSIONS)
    if (!m_extensionController)
        return;

    ASSERT(appearance == WebCore::InspectorFrontendClient::Appearance::Dark || appearance == WebCore::InspectorFrontendClient::Appearance::Light);
    auto extensionAppearance = appearance == WebCore::InspectorFrontendClient::Appearance::Dark ? Inspector::ExtensionAppearance::Dark : Inspector::ExtensionAppearance::Light;
    protect(extensionController())->effectiveAppearanceDidChange(extensionAppearance);
#else
    UNUSED_PARAM(appearance);
#endif
}

bool WebInspectorUIProxy::queryFlag(BoolQuery query) const
{
    RefPtr inspectedPage = m_inspectedPage;
    switch (query) {
    case BoolQuery::DeveloperExtrasEnabled:
        return inspectedPage && protect(inspectedPage->preferences())->developerExtrasEnabled();
    case BoolQuery::SiteIsolationEnabled:
        return inspectedPage && protect(inspectedPage->preferences())->siteIsolationEnabled();
    case BoolQuery::StartsAttachedPreference:
        return protect(inspectorPagePreferences())->inspectorStartsAttached();
    case BoolQuery::HasLocalFrontend:
        return inspectedPage && inspectedPage->inspectorController().hasLocalFrontend();
    case BoolQuery::HasFrontends:
        return inspectedPage && inspectedPage->inspectorController().hasFrontends();
    case BoolQuery::ClientSupportsDisablingSiteIsolation:
        return m_inspectorClient && m_inspectorClient->supportsDisablingSiteIsolation();
    }
    return false;
}

uint32_t WebInspectorUIProxy::inspectorAttachmentSidePreference() const
{
    return protect(inspectorPagePreferences())->inspectorAttachmentSide();
}

void WebInspectorUIProxy::updatePreference(PreferenceAction action, uint32_t value)
{
    switch (action) {
    case PreferenceAction::DeleteAll: {
        Ref preferences = inspectorPagePreferences();
        preferences->deleteInspectorAttachedHeight();
        preferences->deleteInspectorAttachedWidth();
        preferences->deleteInspectorAttachmentSide();
        preferences->deleteInspectorStartsAttached();
        preferences->deleteInspectorWindowFrame();
        return;
    }
    case PreferenceAction::SetStartsAttachedTrue:
    case PreferenceAction::SetStartsAttachedFalse:
        protect(inspectorPagePreferences())->setInspectorStartsAttached(action == PreferenceAction::SetStartsAttachedTrue);
        return;
    case PreferenceAction::SetSide:
        protect(inspectorPagePreferences())->setInspectorAttachmentSide(value);
        return;
    case PreferenceAction::SetAttachedHeight:
        protect(inspectorPagePreferences())->setInspectorAttachedHeight(value);
        return;
    case PreferenceAction::SetAttachedWidth:
        protect(inspectorPagePreferences())->setInspectorAttachedWidth(value);
        return;
    case PreferenceAction::SetInspectorPageDeveloperExtrasTrue:
    case PreferenceAction::SetInspectorPageDeveloperExtrasFalse:
        if (RefPtr inspectorPage = m_inspectorPage)
            protect(inspectorPage->preferences())->setDeveloperExtrasEnabled(action == PreferenceAction::SetInspectorPageDeveloperExtrasTrue);
        return;
    }
}

void WebInspectorUIProxy::performControllerAction(ControllerAction action)
{
    RefPtr inspectedPage = m_inspectedPage;
    if (!inspectedPage)
        return;

    switch (action) {
    case ControllerAction::ConnectFrontend:
        inspectedPage->inspectorController().connectFrontend(*this);
        return;
    case ControllerAction::DisconnectFrontend:
        inspectedPage->inspectorController().disconnectFrontend(*this);
        return;
    case ControllerAction::TimelineRecordingTrue:
    case ControllerAction::TimelineRecordingFalse:
        inspectedPage->inspectorController().timelineRecordingChanged(action == ControllerAction::TimelineRecordingTrue);
        return;
    case ControllerAction::ShowPaintRectsTrue:
    case ControllerAction::ShowPaintRectsFalse:
        inspectedPage->inspectorController().setShowPaintRects(action == ControllerAction::ShowPaintRectsTrue);
        return;
    }
}

void WebInspectorUIProxy::notifyClientEvent(ClientEvent event)
{
    RefPtr inspectedPage = m_inspectedPage;
    switch (event) {
    case ClientEvent::WillOpen:
        if (!inspectedPage)
            return;
#if ENABLE(INSPECTOR_EXTENSIONS)
        if (RefPtr webExtensionController = inspectedPage->webExtensionController())
            webExtensionController->inspectorWillOpen(*this, *inspectedPage);
#endif
        inspectedPage->uiClient().didAttachLocalInspector(*inspectedPage, *this);
        return;
    case ClientEvent::WillClose:
        if (!inspectedPage)
            return;
#if ENABLE(INSPECTOR_EXTENSIONS)
        if (RefPtr webExtensionController = inspectedPage->webExtensionController())
            webExtensionController->inspectorWillClose(*this, *inspectedPage);
#endif
        inspectedPage->uiClient().willCloseLocalInspector(*inspectedPage, *this);
        return;
    case ClientEvent::FrontendLoaded:
        if (!inspectedPage)
            return;
        if (RefPtr automationSession = inspectedPage->configuration().processPool().automationSession())
            automationSession->inspectorFrontendLoaded(*inspectedPage);
#if ENABLE(INSPECTOR_EXTENSIONS)
        if (RefPtr extensionController = m_extensionController)
            extensionController->inspectorFrontendLoaded();
#endif
        if (m_inspectorClient)
            m_inspectorClient->frontendLoaded(*this);
        return;
    case ClientEvent::RequestDisableSiteIsolation:
        if (m_inspectorClient && m_inspectorClient->supportsDisablingSiteIsolation())
            m_inspectorClient->requestDisableSiteIsolation(*this);
        return;
    case ClientEvent::DidChangeLocalInspectorAttachment:
        if (inspectedPage) {
            if (RefPtr pageClient = inspectedPage->pageClient())
                pageClient->didChangeLocalInspectorAttachment();
        }
        return;
    }
}

void WebInspectorUIProxy::notifyControllerPageTargetEmulatedMediaChanged(String media, WebCore::ProcessIdentifier processID)
{
    if (RefPtr inspectedPage = m_inspectedPage.get())
        inspectedPage->inspectorController().pageTargetEmulatedMediaChanged(media, processID);
}

void WebInspectorUIProxy::setDeveloperPreferenceOverride(WebCore::InspectorBackendClient::DeveloperPreference developerPreference, OptionalBool overrideValue)
{
    RefPtr inspectedPage = m_inspectedPage;
    if (!inspectedPage)
        return;

    switch (developerPreference) {
    case InspectorBackendClient::DeveloperPreference::PrivateClickMeasurementDebugModeEnabled:
        protect(inspectedPage->websiteDataStore())->setPrivateClickMeasurementDebugMode(overrideValue && overrideValue.value());
        return;
    case InspectorBackendClient::DeveloperPreference::ITPDebugModeEnabled:
        protect(inspectedPage->websiteDataStore())->setResourceLoadStatisticsDebugMode(overrideValue && overrideValue.value());
        return;
    case InspectorBackendClient::DeveloperPreference::MockCaptureDevicesEnabled:
#if ENABLE(MEDIA_STREAM)
        inspectedPage->setMockCaptureDevicesEnabledOverride(overrideValue);
#endif
        return;
    case InspectorBackendClient::DeveloperPreference::NeedsSiteSpecificQuirks:
        protect(inspectedPage->preferences())->setNeedsSiteSpecificQuirksInspectorOverride(overrideValue);
        return;
    }
    ASSERT_NOT_REACHED();
}

#if ENABLE(INSPECTOR_NETWORK_THROTTLING)
void WebInspectorUIProxy::setEmulatedConditions(OptionalUInt64 bandwidthBytesPerSecond, Seconds latency)
{
    if (RefPtr inspectedPage = m_inspectedPage.get())
        protect(inspectedPage->websiteDataStore())->setEmulatedConditions(bandwidthBytesPerSecond, latency);
}
#endif

void WebInspectorUIProxy::loadInspectorPage(bool underTest)
{
    if (RefPtr inspectorPage = m_inspectorPage)
        inspectorPage->loadRequest(URL { underTest ? WebInspectorUIProxy::inspectorTestPageURL() : WebInspectorUIProxy::inspectorPageURL() });
}

bool WebInspectorUIProxy::urlMatchesCandidate(String urlProtocol, String decodedURLPath, String candidateURLString)
{
    URL candidateURL { candidateURLString };
    return urlProtocol == candidateURL.protocol() && decodedURLPath == PAL::decodeURLEscapeSequences(candidateURL.path());
}

// Unsupported configurations can use the stubs provided here.

#if !PLATFORM(MAC) && !PLATFORM(GTK) && !PLATFORM(WIN) && !ENABLE(WPE_PLATFORM)

RefPtr<WebPageProxy> WebInspectorUIProxy::platformCreateFrontendPage()
{
    notImplemented();
    return nullptr;
}

void WebInspectorUIProxy::platformCreateFrontendWindow()
{
    notImplemented();
}

void WebInspectorUIProxy::platformCloseFrontendPageAndWindow()
{
    notImplemented();
}

void WebInspectorUIProxy::platformDidCloseForCrash()
{
    notImplemented();
}

void WebInspectorUIProxy::platformInvalidate()
{
    notImplemented();
}

void WebInspectorUIProxy::platformResetState()
{
    notImplemented();
}

void WebInspectorUIProxy::platformBringToFront()
{
    notImplemented();
}

void WebInspectorUIProxy::platformBringInspectedPageToFront()
{
    notImplemented();
}

void WebInspectorUIProxy::platformHide()
{
    notImplemented();
}

bool WebInspectorUIProxy::platformIsFront()
{
    notImplemented();
    return false;
}

void WebInspectorUIProxy::platformSetForcedAppearance(InspectorFrontendClient::Appearance)
{
    notImplemented();
}

void WebInspectorUIProxy::platformRevealFileExternally(const String&)
{
    notImplemented();
}

void WebInspectorUIProxy::platformInspectedURLChanged(const String&)
{
    notImplemented();
}

void WebInspectorUIProxy::platformShowCertificate(const CertificateInfo&)
{
    notImplemented();
}

void WebInspectorUIProxy::platformSave(Vector<WebCore::InspectorFrontendClient::SaveData>&&, bool /* forceSaveAs */)
{
    notImplemented();
}

void WebInspectorUIProxy::platformLoad(const String& path, CompletionHandler<void(const String&)>&& completionHandler)
{
    notImplemented();
    completionHandler(nullString());
}

void WebInspectorUIProxy::platformPickColorFromScreen(CompletionHandler<void(const std::optional<WebCore::Color>&)>&& completionHandler)
{
    notImplemented();
    completionHandler({ });
}

void WebInspectorUIProxy::platformAttach()
{
    notImplemented();
}

void WebInspectorUIProxy::platformDetach()
{
    notImplemented();
}

void WebInspectorUIProxy::platformSetAttachedWindowHeight(unsigned)
{
    notImplemented();
}

void WebInspectorUIProxy::platformSetSheetRect(const FloatRect&)
{
    notImplemented();
}

void WebInspectorUIProxy::platformStartWindowDrag()
{
    notImplemented();
}

String WebInspectorUIProxy::inspectorPageURL()
{
    notImplemented();
    return String();
}

String WebInspectorUIProxy::inspectorTestPageURL()
{
    notImplemented();
    return String();
}

DebuggableInfoData WebInspectorUIProxy::infoForLocalDebuggable()
{
    notImplemented();
    return DebuggableInfoData::empty();
}

void WebInspectorUIProxy::platformSetAttachedWindowWidth(unsigned)
{
    notImplemented();
}

void WebInspectorUIProxy::platformAttachAvailabilityChanged(bool)
{
    notImplemented();
}

#endif // !PLATFORM(MAC) && !PLATFORM(GTK) && !PLATFORM(WIN)

} // namespace WebKit
