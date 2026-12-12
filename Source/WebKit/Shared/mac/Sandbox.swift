// Copyright (C) 2012-2023 Apple Inc. All rights reserved.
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

#if WTF_PLATFORM_MAC || WTF_PLATFORM_MACCATALYST
import Darwin
import Foundation
import WebKit_Internal
import os
import wtf.Core.SafeStrerror

// The file is layed out on disk like:
// byte 0
// CachedSandboxHeader <- sizeof(CachedSandboxHeader) bytes
// SandboxHeader <- CachedSandboxHeader::headerSize bytes
// [SandboxBuiltin] optional. Present if CachedSandboxHeader::builtinSize is not UINT_MAX. If present, builtinSize bytes
// (not including null termination).
// SandboxData <- CachedSandboxHeader::dataSize bytes
// byte N
//
// The offsets of CachedSandboxHeader's fields, whose builtinSize is UINT_MAX if there is no builtin.
private enum CachedSandboxHeader {
    static let versionNumber = 0
    static let libsandboxVersion = 4
    static let headerSize = 8
    static let builtinSize = 12
    static let dataSize = 16
    static let sandboxBuildID = 20
    static let buildIDSize = 37
    static let osVersion = 57
    static let osVersionSize = 32
    static let size = 92
    static let currentVersionNumber: UInt32 = 1
}

private let genericLog = Logger(subsystem: "com.apple.WebKit", category: "Generic")

// Logs as WTFLogAlways() does: `toGenericLog` logs the text with its format to the WebKit subsystem's generic log when
// WTF forwards standard error there, and the text always goes to standard error.
//
// FIXME: Share one helper and Logger with MachMessage.swift's logToStandardError(_:toGenericLog:). WebKit's Swift cannot
// import the WebKitPlatform module, which needs WebKit_Platform_IPC; no radar tracks that yet.
private func logAlways(_ line: String, toGenericLog: () -> Void) {
    if IPC.forwardsStandardErrorToOSLog() {
        toGenericLog()
    }
    try? FileHandle.standardError.write(contentsOf: Data(line.utf8))
}

extension Array where Element == UInt8 {
    fileprivate mutating func append(_ bytes: Span<UInt8>) {
        for i in bytes.indices {
            append(bytes[i])
        }
    }
}

extension String {
    fileprivate init(_ characters: WTF.UTF8CString) {
        let bytes: Span<UInt8> = characters.span()
        var units: [UInt8] = []
        units.reserveCapacity(bytes.count)
        units.append(bytes)
        self.init(decoding: units, as: Unicode.UTF8.self)
    }
}

// The directory of the process's compiled sandbox cache, under the data vault's parent.
@_expose(Cxx)
func sandboxDirectory(_ processType: WTF.AuxiliaryProcessType, _ parentDirectory: consuming WTF.String) -> WTF.String {
    let suffix: String
    switch processType {
    case .WebContent:
        suffix = "/com.apple.WebKit.WebContent.Sandbox"
    case .Network:
        suffix = "/com.apple.WebKit.Networking.Sandbox"
    case .Plugin:
        logAlways("sandboxDirectory: Unexpected Plugin process initialization.\n") {
            genericLog.log("sandboxDirectory: Unexpected Plugin process initialization.\n")
        }
        fatalError()
    #if ENABLE_GPU_PROCESS
    case .GPU:
        suffix = "/com.apple.WebKit.GPU.Sandbox"
    #endif
    default:
        suffix = ""
    }

    #if USE_APPLE_INTERNAL_SDK
    let openSourceSuffix = ""
    #else
    // Add .OpenSource suffix so that open source builds don't try to access a data vault used by system Safari.
    let openSourceSuffix = ".OpenSource"
    #endif

    let prefix = "/.nofollow"
    let tail = suffix + openSourceSuffix
    guard parentDirectory.is8Bit() else {
        return WTF.String(utf16Units: Array(prefix.utf16) + parentDirectory.utf16Units + Array(tail.utf16))
    }
    var directory = Array(prefix.utf8)
    directory.reserveCapacity(prefix.utf8.count + Int(parentDirectory.length()) + tail.utf8.count)
    let characters: Span<WTF.Latin1Character> = parentDirectory.span8()
    for index in characters.indices {
        directory.append(characters[index].value)
    }
    directory.append(contentsOf: tail.utf8)
    return WTF.makeStringFromLatin1Characters(directory.span)
}

private func isDirectory(_ path: WTF.String) -> Bool {
    Optional(fromCxx: WTF.FileSystemImpl.fileTypeFollowingSymlinks(path)) == .Directory
}

// These strings must match the last segment of the "com.apple.rootless.storage.<this part must match>" entry in each
// process's restricted entitlements file (ex. Configurations/Networking-OSX-restricted.entitlements).
private func processStorageClass(_ type: WTF.AuxiliaryProcessType) -> String {
    switch type {
    case .WebContent:
        return "WebKitWebContentSandbox"
    case .Network:
        return "WebKitNetworkingSandbox"
    case .Plugin:
        return "WebKitPluginSandbox"
    #if ENABLE_GPU_PROCESS
    case .GPU:
        return "WebKitGPUSandbox"
    #endif
    default:
        fatalError()
    }
}

private func isNull(_ path: WTF.UTF8CString) -> Bool {
    // Safety: the view lives for the call, over `path`, which the caller keeps alive.
    unsafe WTF.UTF8CStringView(path).isNull()
}

#if USE_APPLE_INTERNAL_SDK
private func makeDataVault(_ path: WTF.UTF8CString, _ storageClass: String) -> Bool {
    repeat {
        // Safety: the view lives for the call, over `path`, which the caller keeps alive; the storage class is a NUL-terminated string for the call.
        if unsafe WTF.rootlessMkdirDatavault(WTF.UTF8CStringView(path), 0o700, storageClass) == 0 {
            return true
        }
    } while errno == EAGAIN
    return false
}
#endif

private func isDataVault(_ path: WTF.UTF8CString, _ storageClass: String) -> Bool {
    // Safety: the view lives for the call, over `path`, which the caller keeps alive; the storage class is a NUL-terminated string for the call.
    unsafe WTF.rootlessCheckDatavaultFlag(WTF.UTF8CStringView(path), storageClass) == 0
}

/// Whether the sandbox cache directory is the process's data vault; false if its path has no file system representation.
///
/// Safety: `directoryPath` is the `const String&` member of the caller's `SandboxInfo`, bound to the stack local
/// `directoryPath` of `applySandbox` (AuxiliaryProcessMac.mm, reached through `tryApplyCachedSandbox`); nothing else
/// writes it before this returns. The only C++ that reads it is `FileSystem::fileSystemRepresentation`
/// (FileSystemCF.cpp, a `const String&` read through `createCFString`). The `UTF8CStringView(const UTF8CString&)`
/// constructor (UTF8CStringView.h), `UTF8CStringView::isNull` and `rootlessCheckDatavaultFlag` (DarwinExtras.h) take
/// only the converted UTF-8 path. None holds a back-pointer to the owner, runs a callback or script, or hands the
/// string to another thread.
@_expose(Cxx)
func isSandboxCacheDirectoryDataVault(_ directoryPath: WTF.String, _ processType: WTF.AuxiliaryProcessType) -> Bool {
    let path = WTF.FileSystemImpl.fileSystemRepresentation(directoryPath)
    if isNull(path) {
        return false
    }
    return isDataVault(path, processStorageClass(processType))
}

// Makes the sandbox cache directory and its parent; false if it cannot.
@_expose(Cxx)
func ensureSandboxCacheDirectory(
    _ parentDirectoryPath: consuming WTF.String,
    _ directoryPath: consuming WTF.String,
    _ processType: WTF.AuxiliaryProcessType
) -> Bool {
    if !isDirectory(parentDirectoryPath) {
        _ = WTF.FileSystemImpl.makeAllDirectories(parentDirectoryPath)
        if !isDirectory(parentDirectoryPath) {
            let name = String(WTF.FileSystemImpl.currentExecutableName())
            logAlways("\(name): Could not create sandbox directory\n") {
                genericLog.log("\(name): Could not create sandbox directory\n")
            }
            return false
        }
    }

    #if USE_APPLE_INTERNAL_SDK
    let storageClass = processStorageClass(processType)
    let path = WTF.FileSystemImpl.fileSystemRepresentation(directoryPath)
    if isNull(path) {
        return false
    }

    if makeDataVault(path, storageClass) {
        return true
    }

    let code = errno
    guard code == EEXIST else {
        let name = String(WTF.FileSystemImpl.currentExecutableName())
        let reason = String(WTF.safeStrerror(code))
        logAlways("\(name): Sandbox directory couldn't be created: \(reason)\n") {
            genericLog.log("\(name): Sandbox directory couldn't be created: \(reason)\n")
        }
        return false
    }

    // The directory already exists. First we'll check if it is a data vault. If it is then
    // we are the ones who created it and we can continue. If it is not a datavault then we'll just
    // delete it and try to make a new one.
    if isDataVault(path, storageClass) {
        return true
    }

    if Optional(fromCxx: WTF.FileSystemImpl.fileType(directoryPath)) == .Directory {
        if !WTF.FileSystemImpl.deleteNonEmptyDirectory(directoryPath) {
            return false
        }
    } else if !WTF.FileSystemImpl.deleteFile(directoryPath) {
        return false
    }

    if !makeDataVault(path, storageClass) {
        return false
    }
    #else
    if !isDirectory(directoryPath) {
        // If making it fails, we may have raced with someone else making it. That's ok.
        if WTF.FileSystemImpl.makeAllDirectories(directoryPath) {
            assert(isDirectory(directoryPath))
        } else if !isDirectory(directoryPath) {
            // Bailing because we don't have a sandbox directory.
            return false
        }
    }
    #endif

    return true
}

private func readField(_ bytes: Span<UInt8>, _ offset: Int) -> UInt32 {
    UInt32(bytes[offset]) | UInt32(bytes[offset + 1]) << 8 | UInt32(bytes[offset + 2]) << 16 | UInt32(bytes[offset + 3]) << 24
}

private func store(_ value: UInt32, at offset: Int, in file: inout [UInt8]) {
    for i in 0..<4 {
        file[offset + i] = UInt8(truncatingIfNeeded: value >> (8 * UInt32(i)))
    }
}

private func store(_ bytes: Span<UInt8>, at offset: Int, in file: inout [UInt8]) {
    for i in bytes.indices {
        file[offset + i] = bytes[i]
    }
}

private func libsandboxVersion() -> UInt32 {
    // Safety: a string literal is a valid C string for the call.
    let version = unsafe NSVersionOfRunTimeLibrary("sandbox")
    precondition(version > 0)
    return UInt32(version)
}

private func equalBytes(_ a: Span<UInt8>, _ b: Span<UInt8>) -> Bool {
    guard a.count == b.count else {
        return false
    }
    for i in 0..<a.count where a[i] != b[i] {
        return false
    }
    return true
}

// Whether the cached OS version, the bytes up to the first NUL within its 32, is osVersion's Latin-1 text.
private func equalsOSVersion(_ cached: Span<UInt8>, _ osVersion: [UInt16]) -> Bool {
    var length = 0
    while length < cached.count && cached[length] != 0 {
        length += 1
    }
    guard length == osVersion.count else {
        return false
    }
    for i in 0..<length where UInt16(cached[i]) != osVersion[i] {
        return false
    }
    return true
}

/// The builtin and data parts of a cache file's bytes, or std::nullopt if the cache is not current for this process.
///
/// FIXME: Take the bytes as Spans when Swift can receive a std::span safely (rdar://186723514).
///
/// Safety: `osVersion` is the temporary `String` made from `systemMarketingVersionSingleton()`'s `NSString *` in
/// the argument list of the call in `tryApplyCachedSandbox` (AuxiliaryProcessMac.mm); the caller owns it until the
/// call returns and holds no other reference to it. The only C++ the body calls on it are `String::length`, `is8Bit`,
/// `span8` and `checkedSpan16` (through `utf16Units`, Source/WebKit/UIProcess/StdlibExtras.swift), which read it. The
/// other C++ it calls takes no string: `NSVersionOfRunTimeLibrary` (through `libsandboxVersion`), the trivial default
/// constructor of `CachedSandboxProfileLocation` (AuxiliaryProcess.h) and the
/// `OptionalCachedSandboxProfileLocation` initializers; the rest of the body is Swift over copied units. None has a
/// back-pointer to the owner, runs a callback or script, or hands the string to another thread.
@_expose(Cxx)
func validateCachedSandbox(
    _ contents: WTF.SpanUInt8,
    _ header: WTF.SpanUInt8,
    _ buildID: WTF.SpanUInt8,
    _ osVersion: WTF.String
) -> WebKit.OptionalCachedSandboxProfileLocation {
    // This data may be corrupted if the sandbox file was cached on a different platform with different endianness
    let layout = CachedSandboxHeader.self
    // Safety: the C++ caller owns the three spans and keeps them, at their lengths and unwritten, until this returns.
    let bytes = unsafe Span<UInt8>(_unsafeCxxSpan: contents)
    if bytes.count < layout.size {
        return WebKit.OptionalCachedSandboxProfileLocation()
    }
    // Safety: the C++ caller owns the spans and keeps them, at their lengths and unwritten, until this returns.
    let expectedHeader = unsafe Span<UInt8>(_unsafeCxxSpan: header)
    // Safety: see above.
    let expectedBuildID = unsafe Span<UInt8>(_unsafeCxxSpan: buildID)

    let libsandbox = libsandboxVersion()
    let osVersionUnits = osVersion.utf16Units

    guard readField(bytes, layout.versionNumber) == layout.currentVersionNumber,
        readField(bytes, layout.libsandboxVersion) == libsandbox,
        equalBytes(bytes.extracting(layout.sandboxBuildID..<layout.sandboxBuildID + layout.buildIDSize), expectedBuildID),
        equalsOSVersion(bytes.extracting(layout.osVersion..<layout.osVersion + layout.osVersionSize), osVersionUnits)
    else {
        return WebKit.OptionalCachedSandboxProfileLocation()
    }

    let headerSize = Int(readField(bytes, layout.headerSize))
    let builtinSizeField = readField(bytes, layout.builtinSize)
    let dataSize = Int(readField(bytes, layout.dataSize))
    let haveBuiltin = builtinSizeField != UInt32.max
    let builtinSize = haveBuiltin ? Int(builtinSizeField) : 0

    // The slices trap, as the C++'s subspans do, when the header's sizes exceed the file.
    let sandboxHeader = bytes.extracting(layout.size...)
    let sandboxBuiltin = sandboxHeader.extracting(headerSize...)
    let sandboxData = haveBuiltin ? sandboxBuiltin.extracting(builtinSize...) : sandboxBuiltin

    guard bytes.count == layout.size + headerSize + builtinSize + dataSize,
        headerSize == expectedHeader.count,
        equalBytes(sandboxHeader.extracting(0..<expectedHeader.count), expectedHeader)
    else {
        return WebKit.OptionalCachedSandboxProfileLocation()
    }
    _ = sandboxData

    var location = WebKit.CachedSandboxProfileLocation()
    location.builtinOffset = layout.size + headerSize
    location.builtinSize = builtinSize
    location.dataOffset = location.builtinOffset + location.builtinSize
    location.dataSize = dataSize
    location.haveBuiltin = haveBuiltin
    return WebKit.OptionalCachedSandboxProfileLocation(location)
}

/// Writes a compiled sandbox profile's cache file to `filePath`; false if it cannot.
///
/// FIXME: Take the bytes as Spans when Swift can receive a std::span safely (rdar://186723514).
///
/// Safety: `filePath` is the `const String&` member of the caller's `SandboxInfo`, bound to the stack local
/// `filePath` of `applySandbox` (AuxiliaryProcessMac.mm, reached through `compileAndCacheSandboxProfile`); `osVersion`
/// is the temporary `String` made from `systemMarketingVersionSingleton()` in the argument list of the call in
/// `compileAndCacheSandboxProfile`. Neither is written while this runs. The body calls `utf16Units` and `description`
/// (`String::length`, `is8Bit`, `span8`, `checkedSpan16`, `utf8`, which read the string), and passes `filePath` itself
/// only to `FileSystem::moveFile` (FileSystem.cpp, a `const String&` read), which calls `FileSystem::isAncestor`; that
/// reads its arguments through `lexicallyNormal` and `StringView::utf8`. `makeStringFromUTF16Characters` takes copied
/// units, and `fileSystemOverwriteEntireFile` and `deleteFile` take the new temporary path, a separate `String`.
/// `NSVersionOfRunTimeLibrary` (through `libsandboxVersion`) and `getpid` take neither string. None has a back-pointer
/// to the owner, runs a callback or script, or hands either string to another thread.
@_expose(Cxx)
func writeCachedSandbox(
    _ filePath: WTF.String,
    _ header: WTF.SpanUInt8,
    _ buildID: WTF.SpanUInt8,
    _ osVersion: WTF.String,
    _ haveBuiltin: Bool,
    _ builtin: WTF.SpanUInt8,
    _ data: WTF.SpanUInt8
) -> Bool {
    let layout = CachedSandboxHeader.self
    // Safety: the C++ caller owns the four spans and keeps them, at their lengths and unwritten, until this returns.
    let headerBytes = unsafe Span<UInt8>(_unsafeCxxSpan: header)
    // Safety: see above.
    let buildIDBytes = unsafe Span<UInt8>(_unsafeCxxSpan: buildID)
    // Safety: see above.
    let builtinBytes = unsafe Span<UInt8>(_unsafeCxxSpan: builtin)
    // Safety: see above.
    let dataBytes = unsafe Span<UInt8>(_unsafeCxxSpan: data)

    let libsandbox = libsandboxVersion()
    let osVersionBytes = Array(osVersion.description.utf8) + [0]

    let headerSize = UInt32(headerBytes.count)
    let builtinSize = haveBuiltin ? UInt32(builtinBytes.count) : UInt32.max
    let dataSize = UInt32(dataBytes.count)
    precondition(buildIDBytes.count <= layout.buildIDSize)
    precondition(osVersionBytes.count <= layout.osVersionSize)

    let expectedFileSize = layout.size + Int(headerSize) + (haveBuiltin ? Int(builtinSize) : 0) + Int(dataSize)
    var file = [UInt8](repeating: 0, count: layout.size)
    file.reserveCapacity(expectedFileSize)
    store(layout.currentVersionNumber, at: layout.versionNumber, in: &file)
    store(libsandbox, at: layout.libsandboxVersion, in: &file)
    store(headerSize, at: layout.headerSize, in: &file)
    store(builtinSize, at: layout.builtinSize, in: &file)
    store(dataSize, at: layout.dataSize, in: &file)
    store(buildIDBytes, at: layout.sandboxBuildID, in: &file)
    store(osVersionBytes.span, at: layout.osVersion, in: &file)
    file.append(headerBytes)
    if haveBuiltin {
        file.append(builtinBytes)
    }
    file.append(dataBytes)

    // To avoid locking, write the sandbox data to a temporary path including the current process' PID
    // then rename it to the final cache path.
    let temporaryPath = WTF.String(utf16Units: filePath.utf16Units + Array("-\(getpid())".utf16))
    if WebKit.fileSystemOverwriteEntireFile(temporaryPath, file.span).value != UInt64(file.count) {
        _ = WTF.FileSystemImpl.deleteFile(temporaryPath)
        return false
    }
    if !WTF.FileSystemImpl.moveFile(temporaryPath, filePath) {
        _ = WTF.FileSystemImpl.deleteFile(temporaryPath)
        return false
    }
    return true
}
#endif
