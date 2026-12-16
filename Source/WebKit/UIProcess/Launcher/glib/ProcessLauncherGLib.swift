// Copyright (C) 2010, 2026 Apple Inc. All rights reserved.
// Portions Copyright (c) 2010 Motorola Mobility, Inc. All rights reserved.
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
// THIS SOFTWARE IS PROVIDED BY MOTOROLA INC. AND ITS CONTRIBUTORS ``AS IS''
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
// THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL MOTOROLA INC. OR ITS CONTRIBUTORS
// BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
// THE POSSIBILITY OF SUCH DAMAGE.

internal import WebKit_Internal
internal import wtf

func makeLauncherStringVector(_ strings: [Swift.String]) -> WebKit.LauncherStringVector {
    var result = WebKit.LauncherStringVector()
    result.reserveInitialCapacity(strings.count)
    for string in strings {
        result.append(consuming: WTF.String(fromUTF8: string))
    }
    return result
}

@_expose(Cxx)
final class ProcessLauncherGLibPlan {
    private let commandArgs: [Swift.String]
    private let executableIndex: Int
    private let mode: WebKit.ProcessLaunchMode
    private let monitorSocket: Bool
    private let sysprofFD: Int32

    fileprivate init(
        commandArgs: [Swift.String],
        executableIndex: Int,
        mode: WebKit.ProcessLaunchMode,
        monitorSocket: Bool,
        sysprofFD: Int32
    ) {
        self.commandArgs = commandArgs
        self.executableIndex = executableIndex
        self.mode = mode
        self.monitorSocket = monitorSocket
        self.sysprofFD = sysprofFD
    }

    @used
    func args() -> WebKit.LauncherStringVector {
        makeLauncherStringVector(commandArgs)
    }

    @used
    func executableArgIndex() -> Int {
        executableIndex
    }

    @used
    func launchMode() -> WebKit.ProcessLaunchMode {
        mode
    }

    @used
    func shouldMonitorSocket() -> Bool {
        monitorSocket
    }

    @used
    func sysprofControlFD() -> Int32 {
        sysprofFD
    }
}

private func isASCIIWhitespace(_ byte: UInt8) -> Bool {
    byte == 0x20 || (byte >= 0x09 && byte <= 0x0D)
}

private func trimASCIIWhitespace(_ text: Swift.String) -> Swift.String {
    let bytes = Array(text.utf8)
    var start = 0
    while start < bytes.count && isASCIIWhitespace(bytes[start]) {
        start += 1
    }
    var end = bytes.count
    while end > start && isASCIIWhitespace(bytes[end - 1]) {
        end -= 1
    }
    return Swift.String(decoding: bytes[start..<end], as: UTF8.self)
}

private func parseAsciiIntegerBase0(_ text: Swift.String) -> Int64 {
    let bytes = Array(text.utf8)
    var index = 0

    while index < bytes.count && isASCIIWhitespace(bytes[index]) {
        index += 1
    }

    var isNegative = false
    if index < bytes.count {
        if bytes[index] == 0x2D {
            isNegative = true
            index += 1
        } else if bytes[index] == 0x2B {
            index += 1
        }
    }

    var radix: UInt64 = 10
    if index < bytes.count && bytes[index] == 0x30 {
        if index + 1 < bytes.count && (bytes[index + 1] == 0x78 || bytes[index + 1] == 0x58) {
            radix = 16
            index += 2
        } else {
            radix = 8
            index += 1
        }
    }

    let maxMagnitude: UInt64 = isNegative ? (UInt64(Int64.max) &+ 1) : UInt64(Int64.max)
    var magnitude: UInt64 = 0
    var overflowed = false

    while index < bytes.count {
        let byte = bytes[index]
        let digit: UInt64
        if byte >= 0x30 && byte <= 0x39 {
            digit = UInt64(byte - 0x30)
        } else if byte >= 0x61 && byte <= 0x66 {
            digit = UInt64(byte - 0x61 + 10)
        } else if byte >= 0x41 && byte <= 0x46 {
            digit = UInt64(byte - 0x41 + 10)
        } else {
            break
        }

        if digit >= radix {
            break
        }

        if !overflowed {
            let (multiplied, mulOverflow) = magnitude.multipliedReportingOverflow(by: radix)
            let (added, addOverflow) = multiplied.addingReportingOverflow(digit)
            if mulOverflow || addOverflow || added > maxMagnitude {
                overflowed = true
            } else {
                magnitude = added
            }
        }
        index += 1
    }

    if overflowed {
        return isNegative ? Int64.min : Int64.max
    }
    if isNegative {
        return magnitude == maxMagnitude ? Int64.min : -Int64(magnitude)
    }
    return Int64(magnitude)
}

@_expose(Cxx)
@used
func processLauncherGLibConnectionOptions(_ useLibWPEProvider: Bool) -> Int32 {
    let setCloexecOnClient: Int32 = 1 << 0
    let setCloexecOnServer: Int32 = 1 << 1

    if useLibWPEProvider {
        // When using the WPE process launcher API, we cannot use CLOEXEC for the client socket because
        // we need to leak it to the child process.
        return setCloexecOnServer
    }

    // We use CLOEXEC for the client socket here even though we need to leak it to the child,
    // because we don't want it leaking to xdg-dbus-proxy. If the IPC socket is unexpectedly open in
    // an extra subprocess, WebKit won't notice when its child process crashes. We can ensure it
    // gets leaked into only the correct subprocess by using g_subprocess_launcher_take_fd() later.
    return setCloexecOnClient | setCloexecOnServer
}

@_expose(Cxx)
@used
func processLauncherGLibBuildLaunchPlan(
    _ launchOptions: borrowing WebKit.ProcessLaunchOptions,
    _ clientSocketFD: Int32,
    _ shouldConfigureJSCForTesting: Bool
) -> ProcessLauncherGLibPlan {
    var commandArgs: [Swift.String] = []
    #if ENABLE_DEVELOPER_MODE
    // If there's a prefix command, put it before the rest of the args.
    if !launchOptions.processCmdPrefix.isNull() {
        for part in launchOptions.processCmdPrefix.description.split(separator: " ", omittingEmptySubsequences: true) {
            commandArgs.append(Swift.String(part))
        }
    }
    #endif

    let executableIndex = commandArgs.count
    commandArgs.append(Swift.String(launchOptions.processIdentifier.toUInt64()))
    commandArgs.append(Swift.String(clientSocketFD))

    #if ENABLE_DEVELOPER_MODE
    if launchOptions.processType == .Web && shouldConfigureJSCForTesting {
        commandArgs.append("--configure-jsc-for-testing")
    }
    #endif

    var mode: WebKit.ProcessLaunchMode = .Direct
    var monitorSocket = false
    #if os(Linux)
    let sandboxEnabled = launchOptions.extraInitializationDataValue(WTF.String(fromUTF8: "enable-sandbox")).description == "true"
    if sandboxEnabled && WTF.isInsideFlatpak() && WebKit.isFlatpakSpawnUsable() {
        mode = .Flatpak
    } else {
        #if ENABLE_BUBBLEWRAP_SANDBOX
        // You cannot use bubblewrap within Flatpak or some containers so lets ensure it never happens.
        // Snap can allow it but has its own limitations that require workarounds.
        if sandboxEnabled && WTF.shouldUseBubblewrap() {
            mode = .Bubblewrap
        }
        #endif
    }

    monitorSocket = WTF.isInsideFlatpak() || (sandboxEnabled && WTF.shouldUseBubblewrap())
    #endif

    var sysprofFD: Int32 = -1
    #if USE_SYSPROF_CAPTURE
    let sysprofControlFDEnv = WebKit.launcherGetEnv(WTF.String(fromUTF8: "SYSPROF_CONTROL_FD"))
    if !sysprofControlFDEnv.isNull() {
        let trimmed = trimASCIIWhitespace(sysprofControlFDEnv.description)
        if let parsed = Int32(trimmed) {
            sysprofFD = parsed
        }
    }
    #endif

    return ProcessLauncherGLibPlan(
        commandArgs: commandArgs,
        executableIndex: executableIndex,
        mode: mode,
        monitorSocket: monitorSocket,
        sysprofFD: sysprofFD
    )
}

@_expose(Cxx)
@used
func processLauncherGLibParseProcessID(_ processIDString: consuming WTF.String) -> Int32 {
    let pid = Int32(truncatingIfNeeded: parseAsciiIntegerBase0(processIDString.description))
    precondition(pid != 0)
    return pid
}
