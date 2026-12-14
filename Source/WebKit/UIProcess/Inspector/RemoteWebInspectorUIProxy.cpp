/*
 * Copyright (C) 2016-2020 Apple Inc. All rights reserved.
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
#include "RemoteWebInspectorUIProxy.h"

#include "APIDebuggableInfo.h"
#include "APINavigation.h"
#include "MessageSenderInlines.h"
#include "RemoteWebInspectorUIMessages.h"
#include "RemoteWebInspectorUIProxyMessages.h"
#include "WebInspectorUIProxy.h"
#include "WebPageGroup.h"
#include "WebPageProxy.h"
#include <WebCore/CertificateInfo.h>
#include <WebCore/NotImplemented.h>
#include <wtf/TZoneMallocInlines.h>

#if ENABLE(INSPECTOR_EXTENSIONS)
#include "WebInspectorUIExtensionControllerProxy.h"
#endif

namespace WebKit {
using namespace WebCore;

WTF_MAKE_TZONE_ALLOCATED_IMPL(RemoteWebInspectorUIProxyClient);
WTF_MAKE_TZONE_ALLOCATED_IMPL(RemoteWebInspectorUIProxy);

RemoteWebInspectorUIProxy::RemoteWebInspectorUIProxy()
    : m_debuggableInfo(API::DebuggableInfo::create(DebuggableInfoData::empty()))
{
}

RemoteWebInspectorUIProxy::~RemoteWebInspectorUIProxy()
{
    ASSERT(!m_inspectorPage);
    if (m_inspectorPage) {
        unregisterFrontendMessageReceiver();
        platformCloseFrontendPageAndWindow();
    }
}

WebPageProxy* RemoteWebInspectorUIProxy::inspectorPage() const
{
    return m_inspectorPage.get();
}

void RemoteWebInspectorUIProxy::initialize(Ref<API::DebuggableInfo>&& debuggableInfo, const String& backendCommandsURL)
{
    m_debuggableInfo = WTF::move(debuggableInfo);
    m_backendCommandsURL = backendCommandsURL;
    swiftFinishInitialize();
}

void RemoteWebInspectorUIProxy::sendMessageToFrontend(const String& message)
{
    if (RefPtr page = m_inspectorPage.get())
        protect(page->legacyMainFrameProcess())->send(Messages::RemoteWebInspectorUI::SendMessageToFrontend(message), page->webPageIDInMainFrameProcess());
}

// FIXME: (rdar://192229333) Implement in Swift when @cxx @implementation supports rvalue references.
void RemoteWebInspectorUIProxy::save(Vector<InspectorFrontendClient::SaveData>&& saveDatas, bool forceSaveAs)
{
    platformSave(WTF::move(saveDatas), forceSaveAs);
}

// FIXME: (rdar://192229333) Implement in Swift when @cxx @implementation supports rvalue references and move-only CompletionHandler&&.
void RemoteWebInspectorUIProxy::load(const String& path, CompletionHandler<void(const String&)>&& completionHandler)
{
    platformLoad(path, WTF::move(completionHandler));
}

// FIXME: (rdar://192229333) Implement in Swift when @cxx @implementation supports rvalue references and move-only CompletionHandler&&.
void RemoteWebInspectorUIProxy::pickColorFromScreen(CompletionHandler<void(const std::optional<WebCore::Color>&)>&& completionHandler)
{
    platformPickColorFromScreen(WTF::move(completionHandler));
}

void RemoteWebInspectorUIProxy::setSheetRect(const FloatRect& rect)
{
    platformSetSheetRect(rect);
}

void RemoteWebInspectorUIProxy::openURLExternally(const String& url)
{
    platformOpenURLExternally(url);
}

void RemoteWebInspectorUIProxy::revealFileExternally(const String& path)
{
    platformRevealFileExternally(path);
}

void RemoteWebInspectorUIProxy::showCertificate(const CertificateInfo& certificateInfo)
{
    platformShowCertificate(certificateInfo);
}

void RemoteWebInspectorUIProxy::sendMessageToBackend(const String& message)
{
    if (CheckedPtr client = m_client)
        client->sendMessageToBackend(message);
}

// FIXME: Move IPC and WebProcessProxy/client helpers to Swift when WebKit IPC senders and client types are exposed to Swift.
void RemoteWebInspectorUIProxy::sendRemoteFrontendMessage(RemoteFrontendMessage message)
{
    RefPtr page = m_inspectorPage;
    if (!page)
        return;

    switch (message) {
    case RemoteFrontendMessage::ShowConsole:
        protect(page->legacyMainFrameProcess())->send(Messages::RemoteWebInspectorUI::ShowConsole { }, page->webPageIDInMainFrameProcess());
        return;
    case RemoteFrontendMessage::ShowResources:
        protect(page->legacyMainFrameProcess())->send(Messages::RemoteWebInspectorUI::ShowResources { }, page->webPageIDInMainFrameProcess());
        return;
    case RemoteFrontendMessage::SetDiagnosticLoggingAvailableTrue:
    case RemoteFrontendMessage::SetDiagnosticLoggingAvailableFalse:
#if ENABLE(INSPECTOR_TELEMETRY)
        protect(page->legacyMainFrameProcess())->send(Messages::RemoteWebInspectorUI::SetDiagnosticLoggingAvailable(message == RemoteFrontendMessage::SetDiagnosticLoggingAvailableTrue), page->webPageIDInMainFrameProcess());
#endif
        return;
    }
}

void RemoteWebInspectorUIProxy::sendRemoteInitializeAndLoad()
{
    RefPtr inspectorPage = m_inspectorPage.get();
    if (!inspectorPage)
        return;

    protect(inspectorPage->legacyMainFrameProcess())->send(Messages::RemoteWebInspectorUI::Initialize(m_debuggableInfo->debuggableInfoData(), m_backendCommandsURL), inspectorPage->webPageIDInMainFrameProcess());
    inspectorPage->loadRequest(URL { WebInspectorUIProxy::inspectorPageURL() });
}

bool RemoteWebInspectorUIProxy::createPlatformFrontendPageAndAssign()
{
    m_inspectorPage = platformCreateFrontendPageAndWindow();
    return !!m_inspectorPage;
}

void RemoteWebInspectorUIProxy::registerFrontendMessageReceiver()
{
    RefPtr inspectorPage = m_inspectorPage.get();
    if (!inspectorPage)
        return;

    trackInspectorPage(*inspectorPage, nullptr);
    protect(inspectorPage->legacyMainFrameProcess())->addMessageReceiver(Messages::RemoteWebInspectorUIProxy::messageReceiverName(), inspectorPage->webPageIDInMainFrameProcess(), *this);

#if ENABLE(INSPECTOR_EXTENSIONS)
    m_extensionController = WebInspectorUIExtensionControllerProxy::create(*inspectorPage);
#endif
}

void RemoteWebInspectorUIProxy::unregisterFrontendMessageReceiver()
{
    RefPtr inspectorPage = m_inspectorPage.get();
    if (!inspectorPage)
        return;

    protect(inspectorPage->legacyMainFrameProcess())->removeMessageReceiver(Messages::RemoteWebInspectorUIProxy::messageReceiverName(), inspectorPage->webPageIDInMainFrameProcess());
    untrackInspectorPage(*inspectorPage);

#if ENABLE(INSPECTOR_EXTENSIONS)
    // This extension controller may be kept alive by the IPC dispatcher beyond the point
    // when m_inspectorPage is cleared below. Notify the controller so it can clean up before then.
    if (RefPtr controller = extensionController())
        controller->inspectorFrontendWillClose();
    m_extensionController = nullptr;
#endif

    m_inspectorPage = nullptr;
}

void RemoteWebInspectorUIProxy::notifyExtensionControllerFrontendLoaded()
{
#if ENABLE(INSPECTOR_EXTENSIONS)
    if (RefPtr controller = extensionController())
        controller->inspectorFrontendLoaded();
#endif
}

void RemoteWebInspectorUIProxy::notifyClientCloseFromFrontend()
{
    if (CheckedPtr client = m_client)
        client->closeFromFrontend();
}

void RemoteWebInspectorUIProxy::reopenWithStoredDebuggableInfo()
{
    initialize(m_debuggableInfo.copyRef(), m_backendCommandsURL);
}

void RemoteWebInspectorUIProxy::setInspectorPageDeveloperExtrasEnabledOnPage(bool enabled)
{
    if (RefPtr inspectorPage = m_inspectorPage)
        protect(inspectorPage->preferences())->setDeveloperExtrasEnabled(enabled);
}

#if !ENABLE(REMOTE_INSPECTOR) || (!PLATFORM(MAC) && !PLATFORM(GTK) && !PLATFORM(WIN))
WebPageProxy* RemoteWebInspectorUIProxy::platformCreateFrontendPageAndWindow()
{
    notImplemented();
    return nullptr;
}

void RemoteWebInspectorUIProxy::platformResetState() { }
void RemoteWebInspectorUIProxy::platformBringToFront() { }
void RemoteWebInspectorUIProxy::platformSave(Vector<WebCore::InspectorFrontendClient::SaveData>&&, bool /* forceSaveAs */) { }
void RemoteWebInspectorUIProxy::platformLoad(const String&, CompletionHandler<void(const String&)>&& completionHandler) { completionHandler(nullString()); }
void RemoteWebInspectorUIProxy::platformPickColorFromScreen(CompletionHandler<void(const std::optional<WebCore::Color>&)>&& completionHandler) { completionHandler({ }); }
void RemoteWebInspectorUIProxy::platformSetSheetRect(const FloatRect&) { }
void RemoteWebInspectorUIProxy::platformSetForcedAppearance(InspectorFrontendClient::Appearance) { }
void RemoteWebInspectorUIProxy::platformStartWindowDrag() { }
void RemoteWebInspectorUIProxy::platformOpenURLExternally(const String&) { }
void RemoteWebInspectorUIProxy::platformRevealFileExternally(const String&) { }
void RemoteWebInspectorUIProxy::platformShowCertificate(const CertificateInfo&) { }
void RemoteWebInspectorUIProxy::platformCloseFrontendPageAndWindow() { }
#endif // !ENABLE(REMOTE_INSPECTOR) || (!PLATFORM(MAC) && !PLATFORM(GTK) && !PLATFORM(WIN))

} // namespace WebKit
