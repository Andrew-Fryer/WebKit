/*
 * Copyright (C) 2020 Apple Inc. All rights reserved.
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

#import "config.h"
#import "NetworkProcessProxy.h"

#import "LaunchServicesDatabaseXPCConstants.h"
#import "NetworkProcessMessages.h"
#import "PageClient.h"
#import "ProcessThrottler.h"
#import "WKUIDelegatePrivate.h"
#import "WKWebViewInternal.h"
#import "WebPageProxy.h"
#import "WebProcessPool.h"
#import "WebProcessProxy.h"
#import "WebsiteDataStore.h"
#import "XPCEndpoint.h"
#import <wtf/Borrow.h>
#import <wtf/EnumTraits.h>
#import <wtf/RuntimeApplicationChecks.h>
#import <wtf/darwin/XPCExtras.h>

#if ENABLE(CONTENT_EXTENSIONS)
#import "WKContentRuleListInternal.h"
#import "WebCompiledContentRuleList.h"
#endif

#if ENABLE(ADVANCED_PRIVACY_PROTECTIONS)
#import "WebPrivacyHelpers.h"
#endif

#if PLATFORM(IOS_FAMILY)
#import <UIKit/UIKit.h>
#import <wtf/BlockPtr.h>
#import <wtf/WeakPtr.h>
#endif

#if ENABLE(APPLE_PAY_REMOTE_UI_USES_SCENE)
#import "APIUIClient.h"
#endif

namespace WebKit {

using namespace WebCore;

RefPtr<XPCEventHandler> NetworkProcessProxy::xpcEventHandler() const
{
    return adoptRef(new NetworkProcessProxy::XPCEventHandler(*this));
}

bool NetworkProcessProxy::XPCEventHandler::handleXPCEvent(xpc_object_t event)
{
    RefPtr networkProcess = m_networkProcess.get();
    if (!networkProcess)
        return false;

    if (!event || xpc_get_type(event) == XPC_TYPE_ERROR)
        return false;

    auto messageName = xpcDictionaryGetString(event, XPCEndpoint::xpcMessageNameKey);
    if (messageName.isEmpty())
        return false;

    if (messageName == LaunchServicesDatabaseXPCConstants::xpcLaunchServicesDatabaseXPCEndpointMessageName) {
        networkProcess->m_endpointMessage = event;
        for (auto& processPool : WebProcessPool::allProcessPools()) {
            for (Ref process : borrow(processPool->processes()).get())
                networkProcess->sendXPCEndpointToProcess(process);
        }
#if ENABLE(GPU_PROCESS)
        if (RefPtr gpuProcess = GPUProcessProxy::singletonIfCreated())
            networkProcess->sendXPCEndpointToProcess(*gpuProcess);
#endif
    }

    return true;
}

NetworkProcessProxy::XPCEventHandler::XPCEventHandler(const NetworkProcessProxy& networkProcess)
    : m_networkProcess(networkProcess)
{
}

#if PLATFORM(IOS_FAMILY)

void NetworkProcessProxy::addBackgroundStateObservers()
{
    lazyInitialize(m_backgroundObserver, retainPtr([[NSNotificationCenter defaultCenter] addObserverForName:UIApplicationDidEnterBackgroundNotification object:[UIApplication sharedApplication] queue:nil usingBlock:makeBlockPtr([weakThis = WeakPtr { *this }](NSNotification *) {
        if (RefPtr protectedThis = weakThis)
            protectedThis->applicationDidEnterBackground();
    }).get()]));
    lazyInitialize(m_foregroundObserver, retainPtr([[NSNotificationCenter defaultCenter] addObserverForName:UIApplicationWillEnterForegroundNotification object:[UIApplication sharedApplication] queue:nil usingBlock:makeBlockPtr([weakThis = WeakPtr { *this }](NSNotification *) {
        if (RefPtr protectedThis = weakThis)
            protectedThis->applicationWillEnterForeground();
    }).get()]));
}

void NetworkProcessProxy::removeBackgroundStateObservers()
{
    [[NSNotificationCenter defaultCenter] removeObserver:m_backgroundObserver.get()];
    [[NSNotificationCenter defaultCenter] removeObserver:m_foregroundObserver.get()];
}

void NetworkProcessProxy::setBackupExclusionPeriodForTesting(PAL::SessionID sessionID, Seconds period, CompletionHandler<void()>&& completionHandler)
{
    sendWithAsyncReply(Messages::NetworkProcess::SetBackupExclusionPeriodForTesting(sessionID, period), WTF::move(completionHandler));
}

#endif

#if ENABLE(APPLE_PAY_REMOTE_UI_USES_SCENE)
void NetworkProcessProxy::getWindowSceneAndBundleIdentifierForPaymentPresentation(WebPageProxyIdentifier webPageProxyIdentifier, CompletionHandler<void(const String&, const String&)>&& completionHandler)
{
    auto sceneIdentifier = nullString();
    auto bundleIdentifier = applicationBundleIdentifier();
    auto page = WebProcessProxy::webPage(webPageProxyIdentifier);
    if (!page || !page->pageClient()) {
        completionHandler(sceneIdentifier, bundleIdentifier);
        return;
    }

    sceneIdentifier = page->pageClient()->sceneID();
    RetainPtr<WKWebView> webView = page->cocoaView();
    id webViewUIDelegate = [webView UIDelegate];
    if ([webViewUIDelegate respondsToSelector:@selector(_hostSceneIdentifierForWebView:)])
        sceneIdentifier = [webViewUIDelegate _hostSceneIdentifierForWebView:webView.get()];
    if ([webViewUIDelegate respondsToSelector:@selector(_hostSceneBundleIdentifierForWebView:)])
        bundleIdentifier = [webViewUIDelegate _hostSceneBundleIdentifierForWebView:webView.get()];

    completionHandler(sceneIdentifier, bundleIdentifier);
}

void NetworkProcessProxy::notifyWillPresentPaymentUI(WebPageProxyIdentifier webPageProxyIdentifier)
{
    RefPtr page = WebProcessProxy::webPage(webPageProxyIdentifier);
    if (!page || !page->pageClient())
        return;

    page->uiClient().willPresentModalUI(*page);
}
#endif

#if ENABLE(APPLE_PAY_REMOTE_UI)
#endif

#if ENABLE(CONTENT_EXTENSIONS)

void NetworkProcessProxy::platformLoadTrackingPreventionContentRuleList(CompletionHandler<void(RefPtr<WebCompiledContentRuleList>)>&& completionHandler)
{
#if ENABLE(ADVANCED_PRIVACY_PROTECTIONS)
    RELEASE_LOG(ResourceLoadStatistics, "NetworkProcessProxy::platformLoadTrackingPreventionContentRuleList request to load rule list.");

    TrackingPreventionContentRuleListController::singleton().prepare([completionHandler = WTF::move(completionHandler)](WKContentRuleList *list) mutable {
        completionHandler(createCompiledContentRuleList(list));
    });
#else
    completionHandler(nullptr);
#endif
}

#endif // ENABLE(CONTENT_EXTENSIONS)

// FIXME: Move these three to Swift when NetworkProcessProxy::defaultNetworkProcess() and throttler() import without unsafe.
bool NetworkProcessProxy::defaultNetworkProcessExists()
{
    return !!defaultNetworkProcess();
}

bool NetworkProcessProxy::existsForDataStore(WebsiteDataStore& store)
{
    return !!store.networkProcessIfExists();
}

void NetworkProcessProxy::forceTaskSuspendForTesting(WebsiteDataStore& store)
{
    if (RefPtr networkProcess = store.networkProcessIfExists())
        protect(networkProcess->throttler())->invalidateAllActivitiesAndDropAssertion();
}

}
