// Copyright (C) 2010-2026 Apple Inc. All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
// 1. Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright
//    notice, this list of conditions and the following disclaimer in the
//    documentation and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS''
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
// THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS
// BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
// THE POSSIBILITY OF SUCH DAMAGE.

internal import WebCore_Private
internal import WebKit_Internal
internal import wtf

// https://html.spec.whatwg.org/#getting-the-suggested-filename
private enum FilenameSource: UInt8 {
    case contentDisposition // Content-Disposition header with filename
    case downloadAttribute // <a download="name.ext">
    case urlDerived // Derived from the response URL
    case userAgent // UA fallback
}

extension WebKit.DownloadProxy {
    @cxx
    @implementation
    func invalidate() {
        let hadDataStore = clearDataStore()
        assert(hadDataStore)
    }

    @cxx
    @implementation
    func processDidClose() {
        m_client.get().processDidCrash(self)
    }

    @cxx
    @implementation
    func didReceiveData(
        _ bytesWritten: UInt64,
        _ totalBytesWritten: UInt64,
        _ totalBytesExpectedToWrite: UInt64
    ) {
        m_client.get().didReceiveData(self, bytesWritten, totalBytesWritten, totalBytesExpectedToWrite)
    }

    @cxx
    @implementation
    func didCreateDestination(_ path: WTF.String) {
        m_client.get().didCreateDestination(self, path)
    }

    @cxx
    @implementation
    func didFinish() {
        #if WTF_PLATFORM_MAC
        updateQuarantinePropertiesIfPossible()
        #endif

        m_client.get().didFinish(self)
        if m_downloadIsCancelled {
            return
        }

        // This can cause the DownloadProxy object to be deleted.
        finishInDownloadProxyMap()
    }

    @cxx
    @implementation
    func didStart(_ request: WebCore.ResourceRequest, _ suggestedFilename: WTF.String) {
        m_request = request
        m_suggestedFilename = suggestedFilename

        recordDidStart()
        m_client.get().legacyDidStart(self)
    }

    fileprivate func resolveSuggestedFilename(
        isAttachmentWithFilename: Bool,
        responseSuggestedFilename: WTF.String,
        mimeType: WTF.String,
        expectedContentLength: Int64,
        initialSuggestedFilename: WTF.String
    ) -> WTF.String {
        if expectedContentLength == 0 {
            WebKit.LogChannel.Network().releaseLog
                .info(
                    "DownloadProxy::decideDestinationWithSuggestedFilename expectedContentLength is null"
                )
        }

        // As per https://html.spec.whatwg.org/#getting-the-suggested-filename, the filename from the
        // Content-Disposition header should override the suggested filename from the download attribute.
        var suggestedFilename = initialSuggestedFilename
        var filenameSource = FilenameSource.urlDerived
        if isAttachmentWithFilename {
            suggestedFilename = responseSuggestedFilename
            filenameSource = .contentDisposition
        } else if !m_suggestedFilename.isEmpty() {
            suggestedFilename = m_suggestedFilename
            filenameSource = .downloadAttribute
        } else if suggestedFilename.isEmpty() {
            suggestedFilename = responseSuggestedFilename
        }

        // Correct the file extension to match the Content-Type for URL-derived filenames (rdar://147183354),
        // or append an extension if the filename doesn't have one.
        if filenameSource == .urlDerived {
            suggestedFilename = WebCore.MIMETypeRegistry.correctExtensionForMIMEType(suggestedFilename, mimeType)
        } else {
            suggestedFilename = WebCore.MIMETypeRegistry.appendFileExtensionIfNecessary(suggestedFilename, mimeType)
        }

        return WebCore.ResourceResponseBase.sanitizeSuggestedFilename(suggestedFilename)
    }
}

@_expose(Cxx)
@used
func downloadProxyResolveSuggestedFilename(
    _ downloadProxy: WebKit.DownloadProxy,
    _ isAttachmentWithFilename: Bool,
    _ responseSuggestedFilename: consuming WTF.String,
    _ mimeType: consuming WTF.String,
    _ expectedContentLength: Int64,
    _ initialSuggestedFilename: consuming WTF.String
) -> WTF.String {
    downloadProxy.resolveSuggestedFilename(
        isAttachmentWithFilename: isAttachmentWithFilename,
        responseSuggestedFilename: responseSuggestedFilename,
        mimeType: mimeType,
        expectedContentLength: expectedContentLength,
        initialSuggestedFilename: initialSuggestedFilename
    )
}
