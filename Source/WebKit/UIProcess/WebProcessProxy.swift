// Copyright (C) 2026 Apple Inc. All rights reserved.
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

// The members of WebProcessProxy that are Swift. The class's SWIFT_PRIVATE_FILEID names this file, so its private members
// are visible here and nowhere else in Swift.

import WebKit_Internal
#if WTF_PLATFORM_COCOA
import Foundation
#endif

@inline(never)
private func withProtectedSelf(_ protectedThis: consuming WebKit.WebProcessProxy, _ body: () -> Void) {
    withExtendedLifetime(protectedThis) {
        body()
    }
}

extension WebKit.WebProcessProxy {
    @cxx
    @implementation
    func didClose(_ connection: IPC.Connection) {
        withProtectedSelf(self) {
            #if WTF_PLATFORM_COCOA
            logError("didClose: (web process \(connection.remoteProcessID()) crash)")
            #else
            logError("didClose (web process crash)")
            #endif

            processDidTerminateOrFailedToLaunch(terminationReason())
        }
    }

    @cxx
    @implementation
    func requestTermination(
        _ reason: WebKit.ProcessTerminationReason,
        _ invalidMessageName: IPC.OptionalMessageName
    ) {
        if state() == .Terminated {
            return
        }

        withProtectedSelf(self) {
            logError("requestTermination: reason=\(WTF.String(WebKit.processTerminationReasonToString(reason)).description)")

            super.terminate(invalidMessageName)

            processDidTerminateOrFailedToLaunch(reason)
        }
    }

    @cxx
    @implementation
    override func didBecomeResponsive() {
        let log = WebKit.LogChannel.Process().releaseLog
        let pid = processID()
        log.log("\(self.logIdentifier().description, privacy: .public) - [PID=\(pid)] WebProcessProxy::didBecomeResponsive:")
        m_isResponsive = .Maybe

        for page in pages() {
            page.ptr().processDidBecomeResponsive(self)
        }
    }

    @cxx
    @implementation
    override func willChangeIsResponsive() {
        for page in pages() {
            page.ptr().willChangeProcessIsResponsive()
        }
    }

    @cxx
    @implementation
    override func didChangeIsResponsive() {
        for page in pages() {
            page.ptr().didChangeProcessIsResponsive()
        }
    }

    /// WEBPROCESSPROXY_RELEASE_LOG_ERROR's line: the proxy's address and PID, then the message.
    private func logError(_ message: Swift.String) {
        let log = WebKit.LogChannel.Process().releaseLog
        let pid = processID()
        log.error("\(self.logIdentifier().description, privacy: .public) - [PID=\(pid)] WebProcessProxy::\(message, privacy: .public)")
    }
}
