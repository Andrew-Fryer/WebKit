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

// The members of NetworkProcessConnection that are Swift. The class's SWIFT_PRIVATE_FILEID names this file, so its
// private fields are visible here and nowhere else in Swift.

import WebKit_Internal

@inline(never)
private func withProtectedSelf(_ protectedThis: consuming WebKit.NetworkProcessConnection, _ body: () -> Void) {
    withExtendedLifetime(protectedThis) {
        body()
    }
}

extension WebKit.NetworkProcessConnection {
    @cxx
    @implementation
    func cookiesEnabled() -> Bool {
        m_cookieAcceptPolicy != WebCore.HTTPCookieAcceptPolicy.Never
    }

    @cxx
    @implementation
    func cookieAcceptPolicyChanged(_ newPolicy: WebCore.HTTPCookieAcceptPolicy) {
        if m_cookieAcceptPolicy == newPolicy {
            return
        }
        m_cookieAcceptPolicy = newPolicy
        WebKit.WebProcess.singleton().cookieJar().clearCache()
    }

    @cxx
    @implementation
    func updateCachedCookiesEnabled() {
        WebKit.WebProcess.singleton().updateCachedCookiesEnabled()
    }

    #if HAVE_COOKIE_CHANGE_LISTENER_API
    @cxx
    @implementation
    func allCookiesDeleted() {
        WebKit.WebProcess.singleton().cookieJar().allCookiesDeleted()
    }
    #endif

    @cxx
    @implementation
    func messagesAvailableForPort(_ messagePortIdentifier: WebCore.MessagePortIdentifier) {
        WebKit.WebProcess.singleton().messagesAvailableForPort(messagePortIdentifier)
    }

    @cxx
    @implementation
    func storageAccessPermissionChanged(_ topFrameDomain: WebCore.RegistrableDomain, _ subFrameDomain: WebCore.RegistrableDomain) {
        WebCore.PermissionController.singleton().storageAccessPermissionChanged(topFrameDomain, subFrameDomain)
    }

    @cxx
    @implementation
    func didClose(_ connection: IPC.Connection) {
        // The NetworkProcess probably crashed.
        withProtectedSelf(self) {
            WebKit.WebProcess.singleton().networkProcessConnectionClosed(self)
            if let idbConnection = m_webIDBConnection.get() {
                m_webIDBConnection = .init()
                idbConnection.connectionToServerLost()
            }
            if let swConnection = m_swConnection.get() {
                m_swConnection = .init()
                swConnection.connectionToServerLost()
            }
        }
    }
}
