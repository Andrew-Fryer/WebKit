// Copyright (C) 2012-2026 Apple Inc. All rights reserved.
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
import XPC
import wtf

extension WebKit.NetworkProcessProxy {
    @cxx
    @implementation
    func sendXPCEndpointToProcess(_ process: WebKit.AuxiliaryProcessProxy) -> Bool {
        WebKit.LogChannel.Process().releaseLog
            .log(
                "\(String(WebKit.addressForLog(self)), privacy: .public) - NetworkProcessProxy::sendXPCEndpointToProcess(\(String(WebKit.addressForLog(process)), privacy: .public)) state = \(process.state().rawValue) has connection = \(process.hasConnection()) XPC endpoint message = \(String(WebKit.addressForLog(self.xpcEndpointMessage())), privacy: .public)"
            )

        if process.state() != .Running {
            return false
        }
        if !process.hasConnection() {
            return false
        }
        guard let message = xpcEndpointMessage() else {
            return false
        }
        // The C++ RELEASE_ASSERTs that the connection has an XPC connection.
        guard let xpcConnection = process.connection().retainedXPCConnection() else {
            preconditionFailure("the process's connection has no XPC connection")
        }
        xpc_connection_send_message(xpcConnection, message)
        return true
    }
}
