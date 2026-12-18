// Copyright (C) 2022 Igalia S.L.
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
// THIS SOFTWARE IS PROVIDED BY APPLE COMPUTER, INC. ``AS IS'' AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE COMPUTER, INC. OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
// EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
// PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
// OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

#if ENABLE_REMOTE_INSPECTOR

internal import WebKit_Internal
internal import wtf

private let localhostASCII: [UInt8] = [0x6C, 0x6F, 0x63, 0x61, 0x6C, 0x68, 0x6F, 0x73, 0x74]

private struct TargetKey: Hashable {
    let connectionID: UInt64
    let targetID: UInt64
}

private func isASCIIWhitespace(_ byte: UInt8) -> Bool {
    byte == 0x20 || (byte >= 0x09 && byte <= 0x0D)
}

private func isASCIIDigit(_ byte: UInt8) -> Bool {
    byte >= 0x30 && byte <= 0x39
}

private func isLocalhost(_ host: WTF.String) -> Bool {
    guard host.length() == UInt32(localhostASCII.count) else {
        return false
    }

    if host.is8Bit() {
        let chars: Span<WTF.Latin1Character> = host.span8()
        for index in 0..<localhostASCII.count {
            let byte = chars[index].value
            let lower = (byte >= 0x41 && byte <= 0x5A) ? (byte + 32) : byte
            if lower != localhostASCII[index] {
                return false
            }
        }
        return true
    }

    let chars: Span<UInt16> = host.checkedSpan16()
    for index in 0..<localhostASCII.count {
        let unit = chars[index]
        let lower = (unit >= 0x41 && unit <= 0x5A) ? (unit + 32) : unit
        if lower != UInt16(localhostASCII[index]) {
            return false
        }
    }
    return true
}

private func appendDecimal(_ value: UInt32, to output: inout [UInt8]) {
    if value < 10 {
        output.append(0x30 + UInt8(value))
        return
    }

    var digits: InlineArray<10, UInt8> = .init(repeating: 0)
    var count = 0
    var remaining = value
    while remaining > 0 {
        digits[count] = 0x30 + UInt8(remaining % 10)
        remaining /= 10
        count += 1
    }

    var index = count
    while index > 0 {
        index -= 1
        output.append(digits[index])
    }
}

private func parseDoubleToUInt64(_ bytes: ArraySlice<UInt8>) -> UInt64 {
    var start = bytes.startIndex
    var end = bytes.endIndex
    while start < end && isASCIIWhitespace(bytes[start]) {
        start = bytes.index(after: start)
    }
    guard start < end else {
        return 0
    }

    // Fast path for non-negative decimal integers up to 15 digits (exact in IEEE 754 Double).
    let trimmedCount = bytes.distance(from: start, to: end)
    if trimmedCount <= 15 {
        var value: UInt64 = 0
        var allDigits = true
        var cursor = start
        while cursor < end {
            let byte = bytes[cursor]
            guard isASCIIDigit(byte) else {
                allDigits = false
                break
            }
            value = value * 10 + UInt64(byte - 0x30)
            cursor = bytes.index(after: cursor)
        }
        if allDigits {
            return value
        }
    }

    // Scan leading numeric prefix matching WTF::String::toDouble() behavior,
    // clamping out-of-range, negative, or non-finite values to 0.
    var cursor = start
    if bytes[cursor] == 0x2B || bytes[cursor] == 0x2D {
        cursor = bytes.index(after: cursor)
    }

    var hasDigits = false
    while cursor < end && isASCIIDigit(bytes[cursor]) {
        hasDigits = true
        cursor = bytes.index(after: cursor)
    }

    if cursor < end && bytes[cursor] == 0x2E {
        cursor = bytes.index(after: cursor)
        while cursor < end && isASCIIDigit(bytes[cursor]) {
            hasDigits = true
            cursor = bytes.index(after: cursor)
        }
    }

    guard hasDigits else {
        return 0
    }

    if cursor < end && (bytes[cursor] == 0x65 || bytes[cursor] == 0x45) {
        let exponentStart = cursor
        cursor = bytes.index(after: cursor)
        if cursor < end && (bytes[cursor] == 0x2B || bytes[cursor] == 0x2D) {
            cursor = bytes.index(after: cursor)
        }
        var hasExponentDigits = false
        while cursor < end && isASCIIDigit(bytes[cursor]) {
            hasExponentDigits = true
            cursor = bytes.index(after: cursor)
        }
        if !hasExponentDigits {
            cursor = exponentStart
        }
    }

    end = cursor
    let text = Swift.String(decoding: bytes[start..<end], as: Unicode.UTF8.self)
    guard let parsed = Double(text), parsed.isFinite, parsed >= 0, parsed < Double(UInt64.max) else {
        return 0
    }
    return UInt64(parsed)
}

@_expose(Cxx)
@used
func remoteInspectorIsTrustedRequest(
    _ host: consuming WTF.String,
    _ hasOrigin: Bool,
    _ originURL: consuming WTF.URL,
    _ requestURL: consuming WTF.URL
) -> Bool {
    // Requiring an IP or localhost Host prevents DNS rebinding.
    if host.isNull() {
        return false
    }
    if !WebKit.WebAutomationSession.hostIsIPAddress(host) && !isLocalhost(host) {
        return false
    }
    if !hasOrigin {
        return true
    }
    return WTF.protocolHostAndPortAreEqual(originURL, requestURL)
}

@_expose(Cxx)
@used
func remoteInspectorFormatServerAddress(_ host: consuming WTF.String, _ port: UInt32, _ isIPv6: Bool) -> WTF.String {
    var output: [UInt8] = []
    output.reserveCapacity(Int(host.length()) + 14)

    if isIPv6 {
        output.append(0x5B)
    }

    var isASCII = true
    if host.is8Bit() {
        let chars: Span<WTF.Latin1Character> = host.span8()
        for index in chars.indices {
            let value = chars[index].value
            if value < 0x80 {
                output.append(value)
            } else {
                isASCII = false
                output.append(0xC0 | (value >> 6))
                output.append(0x80 | (value & 0x3F))
            }
        }
    } else if !host.isEmpty() {
        isASCII = false
        output.append(contentsOf: host.description.utf8)
    }

    if isIPv6 {
        output.append(0x5D)
    }
    output.append(0x3A)
    appendDecimal(port, to: &output)

    if isASCII {
        return WTF.String(WTF.latin1CharactersOfBytes(output.span))
    }
    let decoded = Swift.String(decoding: output, as: Unicode.UTF8.self)
    return WTF.String(utf16Units: Array(decoded.utf16))
}

@_expose(Cxx)
@used
func remoteInspectorIsRootRequest(_ path: consuming WTF.String) -> Bool {
    guard path.length() == 1 else {
        return false
    }

    if path.is8Bit() {
        let chars: Span<WTF.Latin1Character> = path.span8()
        return chars[0].value == 0x2F
    }
    let chars: Span<UInt16> = path.checkedSpan16()
    return chars[0] == 0x2F
}

@_expose(Cxx)
final class RemoteInspectorHTTPServerSwiftState {
    private var targetToSocketHandle: [TargetKey: UInt64] = [:]
    private var socketHandleToTarget: [UInt64: TargetKey] = [:]
    private var nextSocketHandle: UInt64 = 0

    @used
    init() {}

    @used
    func parseAndRegisterWebSocket(
        _ path: WTF.String,
        _ outSocketHandle: inout UInt64,
        _ outConnectionID: inout UInt64,
        _ outTargetID: inout UInt64,
        _ outTargetType: inout WTF.String
    ) -> Bool {
        guard !path.isEmpty() else {
            return false
        }

        if path.is8Bit() {
            return parseAndRegisterWebSocket8Bit(
                path,
                &outSocketHandle,
                &outConnectionID,
                &outTargetID,
                &outTargetType
            )
        }

        let segments = path.description.split(separator: "/", omittingEmptySubsequences: true)
        guard segments.count == 4 else {
            return false
        }

        let connectionID = parseDoubleToUInt64(Array(segments[1].utf8)[...])
        let targetID = parseDoubleToUInt64(Array(segments[2].utf8)[...])
        let targetType = WTF.String(fromUTF8: Swift.String(segments[3]))
        register(
            connectionID: connectionID,
            targetID: targetID,
            targetType: targetType,
            outSocketHandle: &outSocketHandle,
            outConnectionID: &outConnectionID,
            outTargetID: &outTargetID,
            outTargetType: &outTargetType
        )
        return true
    }

    @used
    func socketHandleForTarget(_ connectionID: UInt64, _ targetID: UInt64) -> UInt64 {
        if targetToSocketHandle.isEmpty {
            return 0
        }
        return targetToSocketHandle[TargetKey(connectionID: connectionID, targetID: targetID)] ?? 0
    }

    @used
    func targetForSocketHandle(
        _ socketHandle: UInt64,
        _ outConnectionID: inout UInt64,
        _ outTargetID: inout UInt64
    ) -> Bool {
        guard let key = socketHandleToTarget[socketHandle] else {
            return false
        }
        outConnectionID = key.connectionID
        outTargetID = key.targetID
        return true
    }

    @used
    func unregisterSocketHandle(
        _ socketHandle: UInt64,
        _ outConnectionID: inout UInt64,
        _ outTargetID: inout UInt64
    ) -> Bool {
        guard let key = socketHandleToTarget.removeValue(forKey: socketHandle) else {
            return false
        }
        outConnectionID = key.connectionID
        outTargetID = key.targetID
        guard key.connectionID != 0 && key.targetID != 0 else {
            return false
        }
        if targetToSocketHandle[key] == socketHandle {
            targetToSocketHandle.removeValue(forKey: key)
        }
        return true
    }

    private func parseAndRegisterWebSocket8Bit(
        _ path: WTF.String,
        _ outSocketHandle: inout UInt64,
        _ outConnectionID: inout UInt64,
        _ outTargetID: inout UInt64,
        _ outTargetType: inout WTF.String
    ) -> Bool {
        let chars: Span<WTF.Latin1Character> = path.span8()
        let count = chars.count

        var segmentStarts: InlineArray<4, Int> = .init(repeating: 0)
        var segmentEnds: InlineArray<4, Int> = .init(repeating: 0)
        var segmentCount = 0
        var index = 0

        while index < count {
            while index < count && chars[index].value == 0x2F {
                index += 1
            }
            if index >= count {
                break
            }
            let start = index
            while index < count && chars[index].value != 0x2F {
                index += 1
            }
            if segmentCount == 4 {
                return false
            }
            segmentStarts[segmentCount] = start
            segmentEnds[segmentCount] = index
            segmentCount += 1
        }

        guard segmentCount == 4 else {
            return false
        }

        let connectionID = parseDoubleToUInt64FromSpan(chars, start: segmentStarts[1], end: segmentEnds[1])
        let targetID = parseDoubleToUInt64FromSpan(chars, start: segmentStarts[2], end: segmentEnds[2])
        let targetType = WTF.String(chars.extracting(segmentStarts[3]..<segmentEnds[3]))

        register(
            connectionID: connectionID,
            targetID: targetID,
            targetType: targetType,
            outSocketHandle: &outSocketHandle,
            outConnectionID: &outConnectionID,
            outTargetID: &outTargetID,
            outTargetType: &outTargetType
        )
        return true
    }

    private func parseDoubleToUInt64FromSpan(_ chars: Span<WTF.Latin1Character>, start: Int, end: Int) -> UInt64 {
        var cursor = start
        while cursor < end && isASCIIWhitespace(chars[cursor].value) {
            cursor += 1
        }
        guard cursor < end else {
            return 0
        }

        let trimmedCount = end - cursor
        if trimmedCount <= 15 {
            var value: UInt64 = 0
            var allDigits = true
            var index = cursor
            while index < end {
                let byte = chars[index].value
                guard isASCIIDigit(byte) else {
                    allDigits = false
                    break
                }
                value = value * 10 + UInt64(byte - 0x30)
                index += 1
            }
            if allDigits {
                return value
            }
        }

        var bytes: [UInt8] = []
        bytes.reserveCapacity(trimmedCount)
        for index in cursor..<end {
            bytes.append(chars[index].value)
        }
        return parseDoubleToUInt64(bytes[...])
    }

    private func register(
        connectionID: UInt64,
        targetID: UInt64,
        targetType: WTF.String,
        outSocketHandle: inout UInt64,
        outConnectionID: inout UInt64,
        outTargetID: inout UInt64,
        outTargetType: inout WTF.String
    ) {
        nextSocketHandle += 1
        let socketHandle = nextSocketHandle
        let key = TargetKey(connectionID: connectionID, targetID: targetID)
        targetToSocketHandle[key] = socketHandle
        socketHandleToTarget[socketHandle] = key

        outSocketHandle = socketHandle
        outConnectionID = connectionID
        outTargetID = targetID
        outTargetType = targetType
    }
}

#endif
