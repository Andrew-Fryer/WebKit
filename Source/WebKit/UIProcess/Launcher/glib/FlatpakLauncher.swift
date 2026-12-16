// Copyright (C) 2020, 2026 Igalia S.L.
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

#if os(Linux)

#if canImport(Glibc)
internal import Glibc
#endif
internal import Synchronization
internal import WebKit_Internal
internal import wtf

// See org.freedesktop.portal.Flatpak.xml in the flatpak sources.
private struct FlatpakSpawnFlags: OptionSet {
    let rawValue: UInt32

    static let sandbox = FlatpakSpawnFlags(rawValue: 1 << 2)
    static let noNetwork = FlatpakSpawnFlags(rawValue: 1 << 3)
    static let watchBus = FlatpakSpawnFlags(rawValue: 1 << 4)
    static let exposePids = FlatpakSpawnFlags(rawValue: 1 << 5)
}

private struct FlatpakSpawnSandboxFlags: OptionSet {
    let rawValue: UInt32

    static let shareDisplay = FlatpakSpawnSandboxFlags(rawValue: 1 << 0)
    static let shareSound = FlatpakSpawnSandboxFlags(rawValue: 1 << 1)
    static let shareGPU = FlatpakSpawnSandboxFlags(rawValue: 1 << 2)
    static let allowDBus = FlatpakSpawnSandboxFlags(rawValue: 1 << 3)
    static let allowA11y = FlatpakSpawnSandboxFlags(rawValue: 1 << 4)
}

private let appPathPrefix: [UInt8] = [0x2F, 0x61, 0x70, 0x70] // "/app"
private let usrPathPrefix: [UInt8] = [0x2F, 0x75, 0x73, 0x72] // "/usr"

private struct FlatpakLauncherState {
    var cachedFlatpakSpawnUsable: Bool?
    // Spawned processes by their pid in the portal's namespace, which SpawnExited reports.
    var spawnedProcesses: [UInt32: UInt64] = [:]
}

private let flatpakLauncherState = Mutex(FlatpakLauncherState())

private func hasBytePrefix(_ bytes: Span<UInt8>, _ prefix: [UInt8]) -> Bool {
    if bytes.count < prefix.count {
        return false
    }
    for index in 0..<prefix.count where bytes[index] != prefix[index] {
        return false
    }
    return true
}

@_expose(Cxx)
final class FlatpakSpawnExitAction {
    private let warnKind: Int8
    private let identifierValue: UInt64
    private let codeValue: Int32
    private let coreDumpedValue: Bool

    fileprivate init(
        warnKind: Int8,
        identifier: UInt64,
        code: Int32,
        coreDumped: Bool
    ) {
        self.warnKind = warnKind
        self.identifierValue = identifier
        self.codeValue = code
        self.coreDumpedValue = coreDumped
    }

    @used
    func warningKind() -> Int8 {
        warnKind
    }

    @used
    func processIdentifier() -> UInt64 {
        identifierValue
    }

    @used
    func code() -> Int32 {
        codeValue
    }

    @used
    func coreDumped() -> Bool {
        coreDumpedValue
    }
}

@_expose(Cxx)
@used
func flatpakIsSpawnUsable() -> Int32 {
    assert(WTF.isInsideFlatpak())
    if let cached = flatpakLauncherState.withLock({ $0.cachedFlatpakSpawnUsable }) {
        return cached ? 1 : 0
    }

    // Version 3 (flatpak 1.6.0) added sandbox flags, exposing paths by fd and exposing pids.
    // We need the latter to get the pid of the child from its IPC socket.
    let usable = WTF.checkFlatpakPortalVersion(3) && WTF.flatpakPortalSupportsExposePids()
    flatpakLauncherState.withLock { $0.cachedFlatpakSpawnUsable = usable }
    return usable ? 1 : -1
}

/// Checks whether `path` can be exposed in a Flatpak sub-sandbox.
///
/// `path` is an immutable caller-owned filesystem byte span valid for the duration of this call;
/// `UInt8` has no invalid bit patterns. FIXME: rdar://186723514
@_expose(Cxx)
@used
func flatpakCanPossiblyExposePath(_ path: WebKit.FlatpakPathSpan) -> Bool {
    // Safety: path is an immutable caller-owned byte span valid for the duration of this call;
    // UInt8 has no invalid bit patterns.
    let bytes = unsafe Span<UInt8>(_unsafeCxxSpan: path)
    // The child process's /app and /usr will both be identical to the parent process's.
    return !hasBytePrefix(bytes, appPathPrefix) && !hasBytePrefix(bytes, usrPathPrefix)
}

/// Computes the byte offset of the subpath within `realPath` relative to `homeRealPath`, or `-1`.
///
/// Both spans are immutable caller-owned filesystem byte spans valid for the duration of this call;
/// `UInt8` has no invalid bit patterns. FIXME: rdar://186723514
@_expose(Cxx)
@used
func flatpakHomeVarSubpathOffset(
    _ realPath: WebKit.FlatpakPathSpan,
    _ homeRealPath: WebKit.FlatpakPathSpan
) -> Int64 {
    // Safety: realPath and homeRealPath are immutable caller-owned byte spans valid for the duration
    // of this call; UInt8 has no invalid bit patterns.
    let realBytes = unsafe Span<UInt8>(_unsafeCxxSpan: realPath)
    let homeBytes = unsafe Span<UInt8>(_unsafeCxxSpan: homeRealPath)
    guard realBytes.count >= homeBytes.count else {
        return -1
    }
    for index in 0..<homeBytes.count where realBytes[index] != homeBytes[index] {
        return -1
    }
    if realBytes.count > homeBytes.count && realBytes[homeBytes.count] != 0x2F {
        return -1
    }
    return Int64(homeBytes.count)
}

@_expose(Cxx)
@used
func flatpakRegisterSpawnedProcess(_ pid: UInt32, _ processIdentifier: UInt64) {
    flatpakLauncherState.withLock { $0.spawnedProcesses[pid] = processIdentifier }
}

@_expose(Cxx)
@used
func flatpakHandleSpawnExited(_ pid: UInt32, _ waitStatus: UInt32) -> FlatpakSpawnExitAction {
    guard let identifier = flatpakLauncherState.withLock({ $0.spawnedProcesses.removeValue(forKey: pid) }) else {
        return FlatpakSpawnExitAction(warnKind: 0, identifier: 0, code: 0, coreDumped: false)
    }

    let termSig = Int32(waitStatus & 0x7F)
    if termSig == 0 {
        let status = Int32((waitStatus & 0xFF00) >> 8)
        if status != 0 {
            return FlatpakSpawnExitAction(warnKind: 1, identifier: identifier, code: status, coreDumped: false)
        }
        WebKit.LogChannel.Process().releaseLog.log("Sandboxed process \(identifier) exited")
        return FlatpakSpawnExitAction(warnKind: 0, identifier: identifier, code: 0, coreDumped: false)
    }

    let signaledCheck = Int8(bitPattern: UInt8((termSig + 1) & 0xFF)) >> 1
    if signaledCheck > 0 {
        // These are how ProcessLauncher terminates its children.
        #if canImport(Glibc)
        let isExpectedTermination = termSig == SIGKILL || termSig == SIGTERM
        #else
        let isExpectedTermination = termSig == 9 || termSig == 15
        #endif
        if isExpectedTermination {
            WebKit.LogChannel.Process().releaseLog.log("Sandboxed process \(identifier) was terminated by signal \(termSig)")
            return FlatpakSpawnExitAction(warnKind: 0, identifier: identifier, code: 0, coreDumped: false)
        }
        let coreDumped = (waitStatus & 0x80) != 0
        return FlatpakSpawnExitAction(warnKind: 2, identifier: identifier, code: termSig, coreDumped: coreDumped)
    }

    return FlatpakSpawnExitAction(warnKind: 0, identifier: identifier, code: 0, coreDumped: false)
}

@_expose(Cxx)
@used
func flatpakComputeFlags(_ isWebProcess: Bool) -> UInt64 {
    var flags: FlatpakSpawnFlags = [.watchBus, .exposePids]
    if isWebProcess {
        flags.insert([.sandbox, .noNetwork])
    }
    // Note that allowing D-Bus only allows portals and $appid.Sandbox.* access.
    let sandboxFlags: FlatpakSpawnSandboxFlags = [
        .shareGPU,
        .shareDisplay,
        .shareSound,
        .allowA11y,
        .allowDBus,
    ]
    return UInt64(flags.rawValue) | (UInt64(sandboxFlags.rawValue) << 32)
}

#endif
