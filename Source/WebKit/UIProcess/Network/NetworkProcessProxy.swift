// Copyright (C) 2012-2026 Apple Inc. All rights reserved.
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

import WebCore_Private
import WebKit_Internal
import pal
#if WTF_PLATFORM_COCOA
import Foundation
#endif

extension WebKit.NetworkProcessProxy {
    @cxx
    @implementation
    override func connectionWillOpen(_ connection: IPC.Connection) {
        #if ENABLE_SEC_ITEM_SHIM
        WebKit.SecItemShimProxy.singleton().initializeConnection(connection)
        #endif
    }

    @cxx
    @implementation
    override func processWillShutDown(_ connection: IPC.Connection) {
        assert(hasConnection(connection))
    }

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
        log.error(
            "\(self.logIdentifier().description, privacy: .public) - NetworkProcessProxy::didClose (Network Process \(pid) crash)"
        )
        #else
        log.error(
            "\(self.logIdentifier().description, privacy: .public) - NetworkProcessProxy::didClose (Network Process crash)"
        )
        #endif

        // This will cause us to be deleted.
        networkProcessDidTerminate(.Crash)
    }

    @cxx
    @implementation
    func updateProcessAssertion() {
        if Self.anyProcessPoolHasForegroundWebProcesses() {
            if !WebKit.ProcessThrottler.isValidForegroundActivity(m_activityFromWebProcesses.get()) {
                setActivityFromWebProcesses(true)
            }
            return
        }
        if Self.anyProcessPoolHasBackgroundWebProcesses() {
            if !WebKit.ProcessThrottler.isValidBackgroundActivity(m_activityFromWebProcesses.get()) {
                setActivityFromWebProcesses(false)
            }
            return
        }
        // Hold the previous activity across clearing m_activityFromWebProcesses to avoid
        // re-entering this function during its destructor before the field is cleared.
        let previousActivity = m_activityFromWebProcesses
        m_activityFromWebProcesses = .init()
        withExtendedLifetime(previousActivity) {}
    }

    #if ENABLE_CONTENT_EXTENSIONS && !WTF_PLATFORM_COCOA
    @cxx
    @implementation
    static func platformObserveTrackingPreventionContentRuleListUpdates() {
    }
    #endif

    #if USE_SOUP
    @cxx
    @implementation
    func didExceedMemoryLimit() {
        self.terminate(.init())
        networkProcessDidTerminate(.ExceededMemoryLimit)
    }
    #endif

    #if USE_RUNNINGBOARD
    @cxx
    @implementation
    func wakeUpWebProcessForIPC(_ processIdentifier: WebCore.ProcessIdentifier) {
        let webProcess = WebKit.WebProcessProxy.processForIdentifier(processIdentifier).get()
        let log = WebKit.LogChannel.Process().releaseLog
        let rawID: UInt64 = numericCast(processIdentifier.toUInt64())
        let processLogID = webProcess?.logIdentifier().description ?? "0x0"
        log.log(
            "\(self.logIdentifier().description, privacy: .public) - NetworkProcessProxy::wakeUpWebProcessForIPC processIdentifier=\(rawID), webProcess=\(processLogID, privacy: .public)"
        )
        if let webProcess {
            webProcess.wakeUpTemporarilyForIPC()
        }
    }
    #endif
}
