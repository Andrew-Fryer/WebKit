// Copyright (C) 2012, 2026 Apple Inc. All rights reserved.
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

internal import WebKit_Internal
internal import wtf

extension WebKit.DownloadProxyMap {
    #if !WTF_PLATFORM_COCOA
    @cxx
    @implementation
    func platformCreate() {
    }

    @cxx
    @implementation
    func platformDestroy() {
    }
    #endif

    @cxx
    @implementation
    func downloadFinished(_ downloadProxy: WebKit.DownloadProxy) {
        let downloadID = downloadProxy.downloadID()
        let rawDownloadID: UInt64 = numericCast(downloadID.toUInt64())

        WebKit.LogChannel.Loading().releaseLog
            .log(
                "Removing download \(rawDownloadID) from UIProcess DownloadProxyMap"
            )

        setMessageReceiver(downloadID, nil)
        downloadProxy.invalidate()

        let nowEmpty = updateDownload(downloadID, nil) == 0

        if nowEmpty && m_shouldTakeAssertion {
            let hadAssertion = setDownloadAssertion(false)
            assert(hadAssertion)
            WebKit.LogChannel.ProcessSuspension().releaseLog
                .log(
                    "UIProcess released 'WebKit downloads' assertion for UIProcess"
                )
        }
    }

    @cxx
    @implementation
    func invalidate() {
        // Invalidate all outstanding downloads.
        for download in copyDownloads() {
            let downloadProxy = download.ptr()
            downloadProxy.processDidClose()
            downloadProxy.invalidate()
            setMessageReceiver(downloadProxy.downloadID(), nil)
        }

        clearDownloads()

        _ = setDownloadAssertion(false)
        WebKit.LogChannel.ProcessSuspension().releaseLog
            .log(
                "UIProcess DownloadProxyMap invalidated - Released 'WebKit downloads' assertion for UIProcess"
            )
    }

    @cxx
    @implementation
    func registerDownload(_ downloadProxy: WebKit.DownloadProxy) {
        let downloadID = downloadProxy.downloadID()
        let rawDownloadID: UInt64 = numericCast(downloadID.toUInt64())
        let count = updateDownload(downloadID, downloadProxy)

        WebKit.LogChannel.Loading().releaseLog
            .log(
                "Adding download \(rawDownloadID) to UIProcess DownloadProxyMap"
            )

        if count == 1 && m_shouldTakeAssertion {
            let hadAssertion = setDownloadAssertion(true)
            assert(!hadAssertion)
            WebKit.LogChannel.ProcessSuspension().releaseLog
                .log(
                    "UIProcess took 'WebKit downloads' assertion for UIProcess"
                )
        }

        setMessageReceiver(downloadID, downloadProxy)
    }
}
