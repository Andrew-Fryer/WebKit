// Copyright (C) 2019-2026 Apple Inc. All rights reserved.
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
// BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY,
// OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
// THE POSSIBILITY OF SUCH DAMAGE.

internal import WebCore_Private.Core.CSSTypedOMSwiftBridge
internal import WebCore_Private.Core.ExceptionCode
internal import wtf

// Swift operators import every visible C++ operator of the same name; these modules define reference types that some of
// them name.
#if canImport(JavaScriptCore_Private)
internal import JavaScriptCore_Private.Cxx.DOMJITCallDOMGetterSnippet
internal import JavaScriptCore_Private.Cxx.Snippet
internal import JavaScriptCore_Private.Cxx.WasmCalleeGroup
internal import JavaScriptCore_Private.Cxx.WasmInstanceAnchor
internal import JavaScriptCore_Private.Cxx.WasmModule
internal import JavaScriptCore_Private.Cxx.WasmModuleDebugInfo
#endif

// MARK: - CodeUnitBuffer

struct CodeUnitBuffer {
    @inline(always)
    private static var inlineCapacity: Int { 128 }
    private var inlineBytes = InlineArray<128, UInt8>(repeating: 0)
    private var inlineCount = 0
    private var bytes: [UInt8] = []
    private var units: [UInt16] = []
    private var is16Bit = false
    private var usingOverflow = false

    @inline(always)
    mutating func reserveCapacity(_ count: Int) {
        if !is16Bit && !usingOverflow && count <= Self.inlineCapacity {
            return
        }
        reserveCapacitySlow(count)
    }

    @inline(never)
    private mutating func reserveCapacitySlow(_ count: Int) {
        if is16Bit {
            units.reserveCapacity(count)
        } else if usingOverflow {
            bytes.reserveCapacity(count)
        } else if count > Self.inlineCapacity {
            spillToHeap(additional: count - inlineCount)
        }
    }

    @inline(never)
    private mutating func spillToHeap(additional: Int) {
        usingOverflow = true
        let needed = inlineCount + additional
        bytes.reserveCapacity(max(needed, Self.inlineCapacity * 2))
        let s = inlineBytes.span
        for i in 0..<inlineCount {
            bytes.append(s[i])
        }
        inlineCount = 0
    }

    @inline(always)
    mutating func appendASCII(_ byte: UInt8) {
        if !is16Bit && !usingOverflow && inlineCount < Self.inlineCapacity {
            var ms = inlineBytes.mutableSpan
            ms[inlineCount] = byte
            inlineCount += 1
            return
        }
        appendByteSlow(byte)
    }

    @inline(never)
    private mutating func appendByteSlow(_ byte: UInt8) {
        if !is16Bit && !usingOverflow {
            spillToHeap(additional: 1)
        }
        if is16Bit {
            units.append(UInt16(byte))
        } else {
            bytes.append(byte)
        }
    }

    @inline(always)
    mutating func appendASCII(_ b0: UInt8, _ b1: UInt8) {
        if !is16Bit && !usingOverflow && inlineCount + 2 <= Self.inlineCapacity {
            var ms = inlineBytes.mutableSpan
            let base = inlineCount
            ms[base] = b0
            ms[base + 1] = b1
            inlineCount = base + 2
            return
        }
        appendBytesSlow(b0, b1)
    }

    @inline(never)
    private mutating func appendBytesSlow(_ b0: UInt8, _ b1: UInt8) {
        appendByteSlow(b0)
        appendByteSlow(b1)
    }

    @inline(always)
    mutating func appendASCII(_ b0: UInt8, _ b1: UInt8, _ b2: UInt8) {
        if !is16Bit && !usingOverflow && inlineCount + 3 <= Self.inlineCapacity {
            var ms = inlineBytes.mutableSpan
            let base = inlineCount
            ms[base] = b0
            ms[base + 1] = b1
            ms[base + 2] = b2
            inlineCount = base + 3
            return
        }
        appendBytesSlow(b0, b1, b2)
    }

    @inline(never)
    private mutating func appendBytesSlow(_ b0: UInt8, _ b1: UInt8, _ b2: UInt8) {
        appendByteSlow(b0)
        appendByteSlow(b1)
        appendByteSlow(b2)
    }

    @inline(always)
    mutating func appendASCII(_ b0: UInt8, _ b1: UInt8, _ b2: UInt8, _ b3: UInt8) {
        if !is16Bit && !usingOverflow && inlineCount + 4 <= Self.inlineCapacity {
            var ms = inlineBytes.mutableSpan
            let base = inlineCount
            ms[base] = b0
            ms[base + 1] = b1
            ms[base + 2] = b2
            ms[base + 3] = b3
            inlineCount = base + 4
            return
        }
        appendBytesSlow(b0, b1, b2, b3)
    }

    @inline(never)
    private mutating func appendBytesSlow(_ b0: UInt8, _ b1: UInt8, _ b2: UInt8, _ b3: UInt8) {
        appendByteSlow(b0)
        appendByteSlow(b1)
        appendByteSlow(b2)
        appendByteSlow(b3)
    }

    @inline(always)
    mutating func appendASCII(_ b0: UInt8, _ b1: UInt8, _ b2: UInt8, _ b3: UInt8, _ b4: UInt8) {
        if !is16Bit && !usingOverflow && inlineCount + 5 <= Self.inlineCapacity {
            var ms = inlineBytes.mutableSpan
            let base = inlineCount
            ms[base] = b0
            ms[base + 1] = b1
            ms[base + 2] = b2
            ms[base + 3] = b3
            ms[base + 4] = b4
            inlineCount = base + 5
            return
        }
        appendBytesSlow(b0, b1, b2, b3, b4)
    }

    @inline(never)
    private mutating func appendBytesSlow(
        _ b0: UInt8,
        _ b1: UInt8,
        _ b2: UInt8,
        _ b3: UInt8,
        _ b4: UInt8
    ) {
        appendByteSlow(b0)
        appendByteSlow(b1)
        appendByteSlow(b2)
        appendByteSlow(b3)
        appendByteSlow(b4)
    }

    @inline(always)
    mutating func appendPackedASCII(_ packed: UInt64) {
        let count = Int(packed & 0xFF)
        if count == 0 {
            return
        }
        if !is16Bit && !usingOverflow && inlineCount + count <= Self.inlineCapacity {
            var ms = inlineBytes.mutableSpan
            let base = inlineCount
            var value = packed >> 8
            for index in 0..<count {
                ms[base + index] = UInt8(truncatingIfNeeded: value)
                value >>= 8
            }
            inlineCount = base + count
            return
        }
        appendPackedASCIISlow(packed)
    }

    @inline(never)
    private mutating func appendPackedASCIISlow(_ packed: UInt64) {
        let count = Int(packed & 0xFF)
        var value = packed >> 8
        for _ in 0..<count {
            appendByteSlow(UInt8(truncatingIfNeeded: value))
            value >>= 8
        }
    }

    @inline(always)
    mutating func appendASCII(_ literal: Swift.String) {
        let span = literal.utf8Span.span
        let count = span.count
        if count == 0 {
            return
        }
        if !is16Bit && !usingOverflow && inlineCount + count <= Self.inlineCapacity {
            var ms = inlineBytes.mutableSpan
            let base = inlineCount
            for index in 0..<count {
                ms[base + index] = span[index]
            }
            inlineCount = base + count
            return
        }
        appendASCIISlow(literal)
    }

    @inline(never)
    private mutating func appendASCIISlow(_ literal: Swift.String) {
        let span = literal.utf8Span.span
        let count = span.count
        if !is16Bit && !usingOverflow {
            spillToHeap(additional: count)
        }
        if is16Bit {
            let needed = units.count + count
            if needed > units.capacity {
                units.reserveCapacity(max(needed, max(32, units.capacity * 2)))
            }
            for index in 0..<count {
                units.append(UInt16(span[index]))
            }
        } else {
            let needed = bytes.count + count
            if needed > bytes.capacity {
                bytes.reserveCapacity(max(needed, max(32, bytes.capacity * 2)))
            }
            for index in 0..<count {
                bytes.append(span[index])
            }
        }
    }

    @inline(always)
    mutating func appendCodeUnit(_ unit: UInt16) {
        if !is16Bit && unit <= 0xFF {
            appendASCII(UInt8(unit))
            return
        }
        appendCodeUnit16Slow(unit)
    }

    @inline(never)
    private mutating func appendCodeUnit16Slow(_ unit: UInt16) {
        promoteTo16Bit()
        units.append(unit)
    }

    @inline(always)
    mutating func appendWTFString(_ string: borrowing WTF.String) {
        let length = Int(string.length())
        if length == 0 {
            return
        }
        appendWTFStringSlice(string, from: 0, count: length)
    }

    @inline(always)
    mutating func appendWTFStringSlice(_ string: borrowing WTF.String, from startOffset: Int, count: Int) {
        if count <= 0 {
            return
        }
        if string.is8Bit() && !is16Bit && !usingOverflow && inlineCount + count <= Self.inlineCapacity {
            let span: Span<UInt8> = WTF.bytesOfLatin1Characters(string.span8())
            var ms = inlineBytes.mutableSpan
            let base = inlineCount
            for index in 0..<count {
                ms[base + index] = span[startOffset + index]
            }
            inlineCount = base + count
            return
        }
        appendWTFStringSliceSlow(string, from: startOffset, count: count)
    }

    @inline(never)
    private mutating func appendWTFStringSliceSlow(
        _ string: borrowing WTF.String,
        from startOffset: Int,
        count: Int
    ) {
        if string.is8Bit() {
            let span: Span<UInt8> = WTF.bytesOfLatin1Characters(string.span8())
            if !is16Bit && !usingOverflow {
                spillToHeap(additional: count)
            }
            if is16Bit {
                let needed = units.count + count
                if needed > units.capacity {
                    units.reserveCapacity(max(needed, max(32, units.capacity * 2)))
                }
                for index in 0..<count {
                    units.append(UInt16(span[startOffset + index]))
                }
            } else {
                let needed = bytes.count + count
                if needed > bytes.capacity {
                    bytes.reserveCapacity(max(needed, max(32, bytes.capacity * 2)))
                }
                for index in 0..<count {
                    bytes.append(span[startOffset + index])
                }
            }
            return
        }
        promoteTo16Bit()
        let span: Span<UInt16> = string.checkedSpan16()
        let needed = units.count + count
        if needed > units.capacity {
            units.reserveCapacity(max(needed, max(32, units.capacity * 2)))
        }
        for index in 0..<count {
            units.append(span[startOffset + index])
        }
    }

    @inline(never)
    mutating func appendFormattedNumber(_ value: Double, cssFormatted: Bool = true) {
        if value.isFinite && (value != 0.0 || value.sign == .plus) && value > -1_000_000.0 && value < 1_000_000.0 {
            let intVal = Int64(value)
            if Double(intVal) == value {
                if !is16Bit && !usingOverflow && inlineCount + 12 <= Self.inlineCapacity {
                    var ms = inlineBytes.mutableSpan
                    var pos = inlineCount
                    var magnitude: UInt32
                    if intVal < 0 {
                        ms[pos] = 0x2D
                        pos += 1
                        magnitude = UInt32(-intVal)
                    } else {
                        magnitude = UInt32(intVal)
                    }
                    if magnitude < 10 {
                        ms[pos] = 0x30 &+ UInt8(truncatingIfNeeded: magnitude)
                        inlineCount = pos + 1
                        return
                    }
                    if magnitude < 100 {
                        ms[pos] = 0x30 &+ UInt8(truncatingIfNeeded: magnitude / 10)
                        ms[pos + 1] = 0x30 &+ UInt8(truncatingIfNeeded: magnitude % 10)
                        inlineCount = pos + 2
                        return
                    }
                    let start = pos
                    while magnitude > 0 {
                        ms[pos] = 0x30 &+ UInt8(truncatingIfNeeded: magnitude % 10)
                        magnitude /= 10
                        pos += 1
                    }
                    inlineCount = pos
                    var lo = start
                    var hi = pos - 1
                    while lo < hi {
                        let tmp = ms[lo]
                        ms[lo] = ms[hi]
                        ms[hi] = tmp
                        lo += 1
                        hi -= 1
                    }
                    return
                }
                appendFormattedIntSlow(intVal)
                return
            }
        }
        appendWTFString(WebCore.cssTypedOMFormatNumber(value, cssFormatted))
    }

    @inline(never)
    private mutating func appendFormattedIntSlow(_ intVal: Int64) {
        var magnitude: UInt32
        if intVal < 0 {
            appendASCII(0x2D)
            magnitude = UInt32(-intVal)
        } else {
            magnitude = UInt32(intVal)
        }
        if magnitude < 10 {
            appendASCII(0x30 &+ UInt8(truncatingIfNeeded: magnitude))
            return
        }
        var packed: UInt64 = 0
        var count = 0
        while magnitude > 0 {
            packed = (packed << 8) | UInt64(0x30 &+ UInt8(truncatingIfNeeded: magnitude % 10))
            magnitude /= 10
            count += 1
        }
        for _ in 0..<count {
            appendASCII(UInt8(truncatingIfNeeded: packed))
            packed >>= 8
        }
    }

    @inline(never)
    private mutating func promoteTo16Bit() {
        if is16Bit {
            return
        }
        is16Bit = true
        if usingOverflow {
            units.reserveCapacity(bytes.count + 16)
            for byte in bytes {
                units.append(UInt16(byte))
            }
            bytes.removeAll(keepingCapacity: false)
        } else {
            units.reserveCapacity(inlineCount + 16)
            let s = inlineBytes.span
            for i in 0..<inlineCount {
                units.append(UInt16(s[i]))
            }
            inlineCount = 0
        }
    }

    @inline(always)
    var isEmpty: Bool {
        if is16Bit {
            return units.isEmpty
        }
        return usingOverflow ? bytes.isEmpty : (inlineCount == 0)
    }

    @inline(always)
    mutating func takeWTFString() -> WTF.String {
        if !is16Bit && !usingOverflow {
            let count = inlineCount
            inlineCount = 0
            return count == 0
                ? WTF.String()
                : WTF.makeStringFromLatin1Characters(inlineBytes.span.extracting(0..<count))
        }
        return takeWTFStringSlow()
    }

    @inline(never)
    private mutating func takeWTFStringSlow() -> WTF.String {
        let result = makeWTFStringSlow()
        inlineCount = 0
        if usingOverflow {
            bytes.removeAll(keepingCapacity: true)
            usingOverflow = false
        }
        if is16Bit {
            units.removeAll(keepingCapacity: true)
            is16Bit = false
        }
        return result
    }

    @inline(always)
    func makeWTFString() -> WTF.String {
        if !is16Bit && !usingOverflow {
            return inlineCount == 0
                ? WTF.String()
                : WTF.makeStringFromLatin1Characters(inlineBytes.span.extracting(0..<inlineCount))
        }
        return makeWTFStringSlow()
    }

    @inline(never)
    private func makeWTFStringSlow() -> WTF.String {
        if is16Bit {
            return units.isEmpty ? WTF.String() : WTF.makeStringFromUTF16Characters(units.span)
        }
        return bytes.isEmpty ? WTF.String() : WTF.makeStringFromLatin1Characters(bytes.span)
    }
}

// MARK: - String Helpers

func makeASCIIWTFString(_ literal: Swift.String) -> WTF.String {
    WTF.makeStringFromLatin1Characters(literal.utf8Span.span)
}

func isCustomPropertyNameString(_ string: borrowing WTF.String) -> Bool {
    if string.length() <= 2 {
        return false
    }
    if string.is8Bit() {
        let bytes: Span<UInt8> = WTF.bytesOfLatin1Characters(string.span8())
        return bytes[0] == 0x2D && bytes[1] == 0x2D
    }
    let units: Span<UInt16> = string.checkedSpan16()
    return units[0] == 0x2D && units[1] == 0x2D
}

func stringContainsVarCall(_ string: borrowing WTF.String) -> Bool {
    let length = Int(string.length())
    if length < 4 {
        return false
    }
    if string.is8Bit() {
        let bytes: Span<UInt8> = WTF.bytesOfLatin1Characters(string.span8())
        for index in 0..<(length - 3)
        where bytes[index] == 0x76 && bytes[index + 1] == 0x61
            && bytes[index + 2] == 0x72 && bytes[index + 3] == 0x28
        {
            return true
        }
        return false
    }
    let units: Span<UInt16> = string.checkedSpan16()
    for index in 0..<(length - 3)
    where units[index] == 0x76 && units[index + 1] == 0x61 && units[index + 2] == 0x72
        && units[index + 3] == 0x28
    {
        return true
    }
    return false
}

func asciiLowercasedWTFString(_ string: WTF.String) -> WTF.String {
    if string.isEmpty() {
        return WTF.String()
    }
    if string.is8Bit() {
        let bytes: Span<UInt8> = WTF.bytesOfLatin1Characters(string.span8())
        var hasUppercase = false
        for index in 0..<bytes.count {
            let byte = bytes[index]
            if byte >= 0x41 && byte <= 0x5A {
                hasUppercase = true
                break
            }
        }
        if !hasUppercase {
            return string
        }
        var out: [UInt8] = []
        out.reserveCapacity(bytes.count)
        for index in 0..<bytes.count {
            let byte = bytes[index]
            out.append((byte >= 0x41 && byte <= 0x5A) ? (byte | 0x20) : byte)
        }
        return WTF.makeStringFromLatin1Characters(out.span)
    }
    let units: Span<UInt16> = string.checkedSpan16()
    var hasUppercase = false
    for index in 0..<units.count {
        let unit = units[index]
        if unit >= 0x41 && unit <= 0x5A {
            hasUppercase = true
            break
        }
    }
    if !hasUppercase {
        return string
    }
    var out: [UInt16] = []
    out.reserveCapacity(units.count)
    for index in 0..<units.count {
        let unit = units[index]
        out.append((unit >= 0x41 && unit <= 0x5A) ? (unit | 0x20) : unit)
    }
    return WTF.makeStringFromUTF16Characters(out.span)
}

private func appendWTFStringToUnits(_ string: borrowing WTF.String, into units: inout [UInt16]) {
    if string.isEmpty() {
        return
    }
    if string.is8Bit() {
        let bytes: Span<UInt8> = WTF.bytesOfLatin1Characters(string.span8())
        units.reserveCapacity(units.count + bytes.count)
        for index in 0..<bytes.count {
            units.append(UInt16(bytes[index]))
        }
        return
    }
    let span: Span<UInt16> = string.checkedSpan16()
    units.reserveCapacity(units.count + span.count)
    for index in 0..<span.count {
        units.append(span[index])
    }
}

func concatASCIIAndWTF(_ prefix: Swift.String, _ value: borrowing WTF.String) -> WTF.String {
    var buffer = CodeUnitBuffer()
    buffer.appendASCII(prefix)
    buffer.appendWTFString(value)
    return buffer.makeWTFString()
}

func concatWTFAndASCII(_ value: borrowing WTF.String, _ suffix: Swift.String) -> WTF.String {
    var buffer = CodeUnitBuffer()
    buffer.appendWTFString(value)
    buffer.appendASCII(suffix)
    return buffer.makeWTFString()
}

private func codePointCompareLessThan(
    _ lhs: WTF.String,
    _ rhs: WTF.String
)
    -> Bool
{
    let lhsLen = Int(lhs.length())
    let rhsLen = Int(rhs.length())
    let minLen = lhsLen < rhsLen ? lhsLen : rhsLen
    if lhs.is8Bit() && rhs.is8Bit() {
        let a: Span<UInt8> = WTF.bytesOfLatin1Characters(lhs.span8())
        let b: Span<UInt8> = WTF.bytesOfLatin1Characters(rhs.span8())
        for index in 0..<minLen where a[index] != b[index] {
            return a[index] < b[index]
        }
        return lhsLen < rhsLen
    }
    var aUnits: [UInt16] = []
    var bUnits: [UInt16] = []
    aUnits.reserveCapacity(lhsLen)
    bUnits.reserveCapacity(rhsLen)
    appendWTFStringToUnits(lhs, into: &aUnits)
    appendWTFStringToUnits(rhs, into: &bUnits)
    for index in 0..<minLen where aUnits[index] != bUnits[index] {
        return aUnits[index] < bUnits[index]
    }
    return lhsLen < rhsLen
}

func codePointEqual(_ lhs: WTF.String, _ rhs: WTF.String) -> Bool {
    if lhs.length() != rhs.length() {
        return false
    }
    return !codePointCompareLessThan(lhs, rhs) && !codePointCompareLessThan(rhs, lhs)
}

func atomStringToWTFString(_ atom: WTF.AtomString) -> WTF.String {
    var copy = atom
    return copy.releaseString()
}

// MARK: - Result Helpers

func failTypedOMResult(
    _ code: WebCore.ExceptionCode,
    _ message: WTF.String = WTF.String()
)
    -> WebCore.CSSTypedOMResult
{
    var result = WebCore.CSSTypedOMResult()
    result.exceptionCode = code.rawValue
    result.exceptionMessage = message
    result.hasException = true
    return result
}

func failTypedOMResult(
    _ code: WebCore.ExceptionCode,
    _ message: Swift.String
)
    -> WebCore.CSSTypedOMResult
{
    failTypedOMResult(code, makeASCIIWTFString(message))
}

func failMatrixResult(_ message: Swift.String) -> WebCore.CSSTypedOMMatrixResult {
    var result = WebCore.CSSTypedOMMatrixResult()
    result.text = makeASCIIWTFString(message)
    result.hasException = true
    return result
}
