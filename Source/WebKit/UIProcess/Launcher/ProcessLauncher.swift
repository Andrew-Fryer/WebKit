// Copyright (C) 2010-2025 Apple Inc. All rights reserved.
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

import WebKit_Internal
#if WTF_PLATFORM_COCOA
import Foundation
#endif
#if canImport(Glibc)
internal import Glibc
#endif

extension WebKit.ProcessLauncher {
    @cxx
    @implementation
    func invalidate() {
        clearClient()
        platformInvalidate()
    }

    private func clearClient() {
        // Safety: stores null in the launcher's own CheckedPtr, and reads no client.
        unsafe m_client = .init()
    }

    @cxx
    @implementation
    func platformDestroy() {
        #if USE_EXTENSIONKIT
        m_process.value?.invalidate()
        #endif
    }

    #if WTF_PLATFORM_COCOA
    @cxx
    @implementation
    func terminateProcess(_ reason: WTF.String) {
        #if USE_EXTENSIONKIT
        if let process = m_process.value {
            if reason.isEmpty() {
                process.invalidate()
            } else {
                process.invalidate(reason)
            }
        }
        #endif

        terminateXPCConnection()

        m_processID = 0
    }

    @cxx
    @implementation
    func platformInvalidate() {
        #if USE_EXTENSIONKIT
        releaseLaunchGrant()
        m_process.value?.invalidate()
        #endif

        terminateXPCConnection()
    }

    @cxx
    @implementation
    func terminateXPCConnection() {
        guard let connection = retainedXPCConnection() else {
            return
        }

        xpc_connection_cancel(connection)
        #if !USE_EXTENSIONKIT
        terminateForInvalidation(connection)
        #endif
        clearXPCConnection()
    }

    private func clearXPCConnection() {
        // Safety: stores null in the launcher's own OSObjectPtr, releasing its last reference.
        unsafe m_xpcConnection = .init()
    }

    #if !USE_EXTENSIONKIT
    private func terminateForInvalidation(_ connection: xpc_connection_t) {
        // Safety: terminateWithReason reads the literal reason only during the call, and the caller holds the connection.
        unsafe WebKit.terminateWithReason(connection, .Invalidation, "ProcessLauncher::platformInvalidate", .init())
    }
    #endif
    #elseif USE_GLIB
    @cxx
    @implementation
    func terminateProcess(_ reason: WTF.String) {
        if m_isLaunching {
            invalidate()
            return
        }

        if m_processID == 0 {
            return
        }

        #if os(Android) || (USE_LIBWPE && !ENABLE_BUBBLEWRAP_SANDBOX) || ENABLE_LLVM_PROFILE_GENERATION
        platformTerminateProcess()
        #elseif canImport(Glibc)
        kill(m_processID, SIGKILL)
        #endif

        m_processID = 0
    }

    @cxx
    @implementation
    func platformInvalidate() {
    }
    #endif
}
