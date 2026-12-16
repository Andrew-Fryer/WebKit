/*
 * Copyright (C) 2010-2025 Apple Inc. All rights reserved.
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
#include "DownloadProxy.h"

#include "APIData.h"
#include "APIDownloadClient.h"
#include "APIFrameInfo.h"
#include "AuthenticationChallengeProxy.h"
#include "DownloadProxyMap.h"
#include "FrameInfoData.h"
#include "NetworkProcessMessages.h"
#include "NetworkProcessProxy.h"
#include "ProcessAssertion.h"
#include "WebKit-Swift.h"
#include "WebPageProxy.h"
#include "WebProcessMessages.h"
#include "WebProtectionSpace.h"
#include <wtf/Borrow.h>
#include <wtf/FileSystem.h>
#include <wtf/text/CString.h>
#include <wtf/text/WTFString.h>

#if PLATFORM(MAC)
#include <pal/spi/mac/QuarantineSPI.h>
#endif

#if HAVE(SEC_KEY_PROXY)
#include "SecKeyProxyStore.h"
#endif

namespace WebKit {
using namespace WebCore;

DownloadProxy::DownloadProxy(DownloadProxyMap& downloadProxyMap, WebsiteDataStore& dataStore, API::DownloadClient& client, const ResourceRequest& resourceRequest, const std::optional<FrameInfoData>& frameInfoData, WebPageProxy* originatingPage)
    : m_downloadProxyMap(downloadProxyMap)
    , m_dataStore(&dataStore)
    , m_client(client)
    , m_downloadID(DownloadID::generate())
    , m_request(resourceRequest)
    , m_originatingPage(originatingPage)
    , m_frameInfo(frameInfoData ? API::FrameInfo::create(FrameInfoData { *frameInfoData }) : API::FrameInfo::create(legacyEmptyFrameInfo(ResourceRequest { URL { aboutBlankURL() } })))
#if HAVE(MODERN_DOWNLOADPROGRESS)
    , m_assertion(ProcessAssertion::create(getCurrentProcessID(), "WebKit DownloadProxy DecideDestination"_s, ProcessAssertionType::FinishTaskInterruptable))
#endif
{
}

DownloadProxy::~DownloadProxy()
{
    if (m_didStartCallback)
        m_didStartCallback(nullptr);
}

static RefPtr<API::Data> createData(std::span<const uint8_t> data)
{
    if (data.empty())
        return nullptr;
    return API::Data::create(data);
}

bool DownloadProxy::clearDataStore()
{
    return !!std::exchange(m_dataStore, nullptr);
}

void DownloadProxy::recordDidStart()
{
    const auto& url = m_request.url();
    if (m_redirectChain.isEmpty() || m_redirectChain.last() != url)
        m_redirectChain.append(url);
    if (m_didStartCallback)
        m_didStartCallback(this);
}

void DownloadProxy::didFail(const WebCore::ResourceError& error, std::span<const uint8_t> resumeData)
{
    if (m_downloadIsCancelled)
        return;

    RefPtr legacyResumeData = createData(resumeData);
    m_legacyResumeData = legacyResumeData;
    protect(client())->didFail(*this, error, legacyResumeData.get());

    // This can cause the DownloadProxy object to be deleted.
    finishInDownloadProxyMap();
}

WebPageProxy* DownloadProxy::originatingPage() const
{
    return m_originatingPage.get();
}

void DownloadProxy::finishInDownloadProxyMap()
{
    if (RefPtr downloadProxyMap = m_downloadProxyMap)
        downloadProxyMap->downloadFinished(*this);
}

void DownloadProxy::cancel(CompletionHandler<void(API::Data*)>&& completionHandler)
{
    m_downloadIsCancelled = true;
    if (m_dataStore) {
        protect(protect(m_dataStore)->networkProcess())->sendWithAsyncReply(Messages::NetworkProcess::CancelDownload(m_downloadID), [weakThis = WeakPtr { *this }, completionHandler = WTF::move(completionHandler)](std::span<const uint8_t> resumeData) mutable {
            RefPtr protectedThis = weakThis;
            if (!protectedThis)
                return completionHandler(nullptr);
            RefPtr legacyResumeData = createData(resumeData);
            protectedThis->m_legacyResumeData = legacyResumeData;
            completionHandler(legacyResumeData);
            if (RefPtr downloadProxyMap = protectedThis->m_downloadProxyMap)
                downloadProxyMap->downloadFinished(*protectedThis);
        });
    } else
        completionHandler(nullptr);
}

void DownloadProxy::didReceiveAuthenticationChallenge(AuthenticationChallenge&& authenticationChallenge, AuthenticationChallengeIdentifier challengeID)
{
    RefPtr dataStore = m_dataStore;
    if (!dataStore)
        return;

    auto authenticationChallengeProxy = AuthenticationChallengeProxy::create(WTF::move(authenticationChallenge), challengeID, dataStore->networkProcess().connection(), nullptr);
    protect(client())->didReceiveAuthenticationChallenge(*this, authenticationChallengeProxy.get());
}

void DownloadProxy::willSendRequest(ResourceRequest&& proposedRequest, const ResourceResponse& redirectResponse, CompletionHandler<void(ResourceRequest&&)>&& completionHandler)
{
    protect(client())->willSendRequest(*this, WTF::move(proposedRequest), redirectResponse, [this, protectedThis = Ref { *this }, completionHandler = WTF::move(completionHandler)](ResourceRequest&& newRequest) mutable {
        m_redirectChain.append(newRequest.url());
        completionHandler(WTF::move(newRequest));
    });
}

void DownloadProxy::decideDestinationWithSuggestedFilename(const WebCore::ResourceResponse& response, String&& suggestedFilename, DecideDestinationCallback&& completionHandler)
{
    auto sanitizedFilename = WebKit::downloadProxyResolveSuggestedFilename(this, response.isAttachmentWithFilename(), response.suggestedFilename(), response.mimeType(), response.expectedContentLength(), WTF::move(suggestedFilename));

    protect(client())->decideDestinationWithSuggestedFilename(*this, response, sanitizedFilename, [this, protectedThis = Ref { *this }, completionHandler = WTF::move(completionHandler)](AllowOverwrite allowOverwrite, String destination) mutable {
        SandboxExtension::Handle sandboxExtensionHandle;
        if (!destination.isNull()) {
            if (auto handle = SandboxExtension::createHandle(destination, SandboxExtension::Type::ReadWrite))
                sandboxExtensionHandle = WTF::move(*handle);
        }

        setDestinationFilename(destination);

        protect(client())->decidePlaceholderPolicy(*this, [completionHandler = WTF::move(completionHandler), destination = WTF::move(destination), sandboxExtensionHandle = WTF::move(sandboxExtensionHandle), allowOverwrite](WebKit::UseDownloadPlaceholder usePlaceholder, const URL& url) mutable {

            SandboxExtension::Handle placeHolderSandboxExtensionHandle;
            Vector<uint8_t> bookmarkData;
            Vector<uint8_t> activityTokenData;
#if HAVE(MODERN_DOWNLOADPROGRESS)
            bookmarkData = bookmarkDataForURL(url);
            activityTokenData = activityAccessToken();
#else
            if (auto handle = SandboxExtension::createHandle(url.fileSystemPath(), SandboxExtension::Type::ReadWrite))
                placeHolderSandboxExtensionHandle = WTF::move(*handle);
#endif
            completionHandler(destination, WTF::move(sandboxExtensionHandle), allowOverwrite, usePlaceholder, url, WTF::move(placeHolderSandboxExtensionHandle), borrow(bookmarkData)->span(), borrow(activityTokenData)->span());
        });
    });
}

#if PLATFORM(MAC)
void DownloadProxy::updateQuarantinePropertiesIfPossible()
{
    auto fileURL = URL::fileURLWithFileSystemPath(m_destinationFilename);
    auto path = makeUTF8CString(fileURL.fileSystemPath());

    auto file = std::unique_ptr<_qtn_file, QuarantineFileDeleter>(qtn_file_alloc());
    if (!file)
        return;

    auto error = qtn_file_init_with_path(file.get(), path.legacyCStringPointer());
    if (error)
        return;

    uint32_t flags = qtn_file_get_flags(file.get());
    ASSERT_WITH_MESSAGE(flags & QTN_FLAG_HARD, "Downloaded files written by the sandboxed network process should have QTN_FLAG_HARD");
    flags &= ~QTN_FLAG_HARD;
    error = qtn_file_set_flags(file.get(), flags);
    if (error)
        return;

    qtn_file_apply_to_path(file.get(), path.legacyCStringPointer());
}
#endif

void DownloadProxy::setClient(Ref<API::DownloadClient>&& client)
{
    m_client = WTF::move(client);
}

} // namespace WebKit
