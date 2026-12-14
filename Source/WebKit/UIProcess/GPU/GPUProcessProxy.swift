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

// The members of GPUProcessProxy that are Swift. The class's SWIFT_PRIVATE_FILEID names this file, so its private members
// are visible here and nowhere else in Swift.

#if ENABLE_GPU_PROCESS

import WebKit_Internal
#if WTF_PLATFORM_COCOA
import Foundation
#endif

extension WebKit.GPUProcessProxy {
    @cxx
    @implementation
    override func connectionWillOpen(_ connection: IPC.Connection) {
        let log = WebKit.LogChannel.Process().releaseLog
        log.log("\(self.logIdentifier().description, privacy: .public) - GPUProcessProxy::connectionWillOpen:")
    }

    @cxx
    @implementation
    func processIsReadyToExit() {
        let log = WebKit.LogChannel.Process().releaseLog
        log.log("\(self.logIdentifier().description, privacy: .public) - GPUProcessProxy::processIsReadyToExit:")
        terminate(.init())
        gpuProcessExited(.IdleExit) // May cause |this| to get deleted.
    }

    @cxx
    @implementation
    func terminateForTesting() {
        processIsReadyToExit()
    }

    @cxx
    @implementation
    func didClose(_ connection: IPC.Connection) {
        let log = WebKit.LogChannel.Process().releaseLog
        log.error("\(self.logIdentifier().description, privacy: .public) - GPUProcessProxy::didClose:")
        gpuProcessExited(.Crash) // May cause |this| to get deleted.
    }

    @cxx
    @implementation
    override func didBecomeUnresponsive() {
        let log = WebKit.LogChannel.Process().releaseLog
        let pid = processID()
        log.error(
            "\(self.logIdentifier().description, privacy: .public) - GPUProcessProxy::didBecomeUnresponsive: GPUProcess with PID \(pid) became unresponsive, terminating it"
        )
        terminate(.init())
        gpuProcessExited(.Unresponsive)
    }
}

#endif // ENABLE_GPU_PROCESS
