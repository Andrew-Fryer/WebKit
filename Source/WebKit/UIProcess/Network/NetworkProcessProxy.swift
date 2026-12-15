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

// The members of NetworkProcessProxy that are Swift. The class's SWIFT_PRIVATE_FILEID names this file, so its private
// members are visible here and nowhere else in Swift.

import WebKit_Internal
#if WTF_PLATFORM_COCOA
import Foundation
#endif

extension WebKit.NetworkProcessProxy {
    @cxx
    @implementation
    override func terminate(_ invalidMessageName: IPC.OptionalMessageName) {
        super.terminate(invalidMessageName)
        if hasConnection() {
            unsafe connection().invalidate() // U5(dispatcher): terminate() runs on the main thread, the connection's dispatcher
        }
    }

    @cxx
    @implementation
    func requestTermination() {
        self.terminate(.init())
        networkProcessDidTerminate(.RequestedByClient)
    }

    @cxx
    @implementation
    func synthesizeAppIsBackground(_ background: Bool) {
        if background {
            applicationDidEnterBackground()
        } else {
            applicationWillEnterForeground()
        }
    }

    @cxx
    @implementation
    override func didBecomeUnresponsive() {
        let log = WebKit.LogChannel.Process().releaseLog
        let pid = processID()
        log.error(
            "NetworkProcessProxy::didBecomeUnresponsive: NetworkProcess with PID \(pid) became unresponsive, terminating it"
        )

        self.terminate(.init())
        networkProcessDidTerminate(.Unresponsive)
    }

    @cxx
    @implementation
    func didClose(_ connection: IPC.Connection) {
        let log = WebKit.LogChannel.Process().releaseLog
        #if WTF_PLATFORM_COCOA
        let pid = connection.remoteProcessID()
        log.error("\(self.logIdentifier().description, privacy: .public) - NetworkProcessProxy::didClose (Network Process \(pid) crash)")
        #else
        log.error("\(self.logIdentifier().description, privacy: .public) - NetworkProcessProxy::didClose (Network Process crash)")
        #endif

        // This will cause us to be deleted.
        networkProcessDidTerminate(.Crash)
    }
}
