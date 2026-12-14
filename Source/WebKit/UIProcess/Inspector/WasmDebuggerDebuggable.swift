// Copyright (C) 2025, 2026 Apple Inc. All rights reserved.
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
// THIS SOFTWARE IS PROVIDED BY APPLE INC. ``AS IS'' AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE INC. OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
// EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
// PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
// OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

#if ENABLE_WEBASSEMBLY_DEBUGGER && ENABLE_REMOTE_INSPECTOR

internal import WebKit_Internal
internal import wtf

@_expose(Cxx)
@used
func wasmDebuggerDebuggableWebContentProcessPID(_ process: WebKit.WebProcessProxy?) -> Int32 {
    guard let process else {
        return 0
    }

    // WasmDebuggerDebuggable is created in wasmDebugServerReady(), which is an IPC handler
    // called by the WebContent process after startRWI() succeeds. Since the message came from
    // the process itself, it is guaranteed to be running and processID() must be non-zero.
    let pid = process.processID()
    precondition(pid != 0)
    return pid
}

@_expose(Cxx)
@used
func wasmDebuggerDebuggableName(_ process: WebKit.WebProcessProxy?) -> WTF.String {
    guard let process else {
        return WTF.String(fromUTF8: "WebAssembly Debugger")
    }

    // When process exists, PID must be valid (see webContentProcessPID() and lifetime_proof.md)
    let pid = process.processID()
    precondition(pid != 0)
    return WTF.String(fromUTF8: "WebAssembly Debugger (WebContent PID \(pid))")
}

@_expose(Cxx)
@used
func wasmDebuggerDebuggableURL(_ process: WebKit.WebProcessProxy?) -> WTF.String {
    guard let process else {
        return wasmDebuggerDebuggableName(nil)
    }

    // Collect unique hostnames across all pages hosted by this process.
    // A single WebContent process may host multiple tabs (e.g. earth.google.com and github.com),
    // so joining all unique hostnames gives a more informative entry in `lldb platform process list`.
    // Hostnames are used instead of full URLs because LLDB passes the name field through
    // llvm::sys::path::filename() (equivalent to basename()), which would mangle full URLs.
    let hosts = WebKit.WasmDebuggerDebuggableSupport.collectPageHosts(process)
    var seenHosts = Set<String>()
    var uniqueHosts: [String] = []
    for index in 0..<hosts.size() {
        let host = hosts[index].description
        if host.isEmpty || !seenHosts.insert(host).inserted {
            continue
        }
        uniqueHosts.append(host)
    }

    if !uniqueHosts.isEmpty {
        return WTF.String(fromUTF8: uniqueHosts.joined(separator: ", "))
    }

    return wasmDebuggerDebuggableName(process)
}

@_expose(Cxx)
@used
func wasmDebuggerDebuggableHasLocalDebugger() -> Bool {
    false
}

@_expose(Cxx)
@used
func wasmDebuggerDebuggableConnect(
    _ process: WebKit.WebProcessProxy?,
    _ isAutomaticConnection: Bool,
    _ immediatelyPause: Bool
) {
    guard let process else {
        return
    }

    // Send IPC message to WebContent process to connect WebAssembly target
    process.connectWasmDebuggerTarget(isAutomaticConnection, immediatelyPause)
}

@_expose(Cxx)
@used
func wasmDebuggerDebuggableDisconnect(_ process: WebKit.WebProcessProxy?) {
    guard let process else {
        return
    }

    // Send IPC message to WebContent process to disconnect WebAssembly target
    process.disconnectWasmDebuggerTarget()
}

@_expose(Cxx)
@used
func wasmDebuggerDebuggableDispatchMessageFromRemote(
    _ process: WebKit.WebProcessProxy?,
    _ message: consuming WTF.String
) {
    guard let process else {
        return
    }

    // Forward message to WebContent process via IPC
    process.dispatchWasmDebuggerMessage(message)
}

@_expose(Cxx)
@used
func wasmDebuggerDebuggableSetIndicating(_ process: WebKit.WebProcessProxy?, _ indicating: Bool) {
    guard let process else {
        return
    }

    // Send IPC message to WebContent process to set indicating state
    process.setWasmDebuggerTargetIndicating(indicating)
}

#endif
