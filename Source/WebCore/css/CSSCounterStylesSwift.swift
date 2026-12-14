// Copyright (C) 2021 Tyler Wilcock <twilco.o@protonmail.com>.
// Copyright (C) 2022-2026 Apple Inc. All rights reserved.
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

// FIXME: Remove these imports once Swift C++ operator lookup no longer requires modules referenced by unrelated WebCore headers.
#if canImport(JavaScriptCore_Private) // Not a module outside Apple platforms, where the headers are textual.
internal import JavaScriptCore_Private.Cxx.Snippet
internal import JavaScriptCore_Private.Cxx.DOMJITCallDOMGetterSnippet
internal import JavaScriptCore_Private.Cxx.WasmInstanceAnchor
internal import JavaScriptCore_Private.Cxx.WasmCalleeGroup
internal import JavaScriptCore_Private.Cxx.WasmModule
internal import JavaScriptCore_Private.Cxx.WasmModuleDebugInfo
#endif
internal import wtf.Core.Stopwatch

internal import WebCore_Private.Core.CSSOMSwiftInterop

// MARK: - String Builder

private struct CounterStyleStringBuilder: ~Copyable {
    private static var inlineCapacity: Int { 128 }
    private static var inlineUTF16Capacity: Int { 64 }

    private var inlineBytes = InlineArray<128, UInt8>(repeating: 0)
    private var inlineUTF16 = InlineArray<64, UInt16>(repeating: 0)
    private var bytes: [UInt8] = []
    private var utf16: [UInt16] = []
    private var length = 0
    private var is8Bit = true

    init() { }

    mutating func append(asciiByte byte: UInt8) {
        if is8Bit {
            let end = length + 1
            if bytes.isEmpty && end <= CounterStyleStringBuilder.inlineCapacity {
                inlineBytes[length] = byte
            } else {
                ensureBytesCapacity(end)
                bytes[length] = byte
            }
            length = end
            return
        }
        let end = length + 1
        if utf16.isEmpty && end <= CounterStyleStringBuilder.inlineUTF16Capacity {
            inlineUTF16[length] = UInt16(byte)
        } else {
            ensureUTF16Capacity(end)
            utf16[length] = UInt16(byte)
        }
        length = end
    }

    mutating func append(ascii literal: Swift.String) {
        let span = literal.utf8.span
        if span.isEmpty {
            return
        }
        if is8Bit {
            let end = length + span.count
            // end = length + span.count already bounds-checked; avoids overflow trap in inner loop.
            if bytes.isEmpty && end <= CounterStyleStringBuilder.inlineCapacity {
                for index in 0..<span.count {
                    inlineBytes[length &+ index] = span[index]
                }
            } else {
                ensureBytesCapacity(end)
                for index in 0..<span.count {
                    bytes[length &+ index] = span[index]
                }
            }
            length = end
            return
        }
        let end = length + span.count
        // end = length + span.count already bounds-checked; avoids overflow trap in inner loop.
        if utf16.isEmpty && end <= CounterStyleStringBuilder.inlineUTF16Capacity {
            for index in 0..<span.count {
                inlineUTF16[length &+ index] = UInt16(span[index])
            }
        } else {
            ensureUTF16Capacity(end)
            for index in 0..<span.count {
                utf16[length &+ index] = UInt16(span[index])
            }
        }
        length = end
    }

    mutating func append(_ string: borrowing WTF.String) {
        if string.isEmpty() {
            return
        }
        if string.is8Bit() {
            let span: Span<WTF.Latin1Character> = string.span8()
            if is8Bit {
                let end = length + span.count
                // end = length + span.count already bounds-checked; avoids overflow trap in inner loop.
                if bytes.isEmpty && end <= CounterStyleStringBuilder.inlineCapacity {
                    for index in 0..<span.count {
                        inlineBytes[length &+ index] = span[index].value
                    }
                } else {
                    ensureBytesCapacity(end)
                    for index in 0..<span.count {
                        bytes[length &+ index] = span[index].value
                    }
                }
                length = end
                return
            }
            let end = length + span.count
            // end = length + span.count already bounds-checked; avoids overflow trap in inner loop.
            if utf16.isEmpty && end <= CounterStyleStringBuilder.inlineUTF16Capacity {
                for index in 0..<span.count {
                    inlineUTF16[length &+ index] = UInt16(span[index].value)
                }
            } else {
                ensureUTF16Capacity(end)
                for index in 0..<span.count {
                    utf16[length &+ index] = UInt16(span[index].value)
                }
            }
            length = end
            return
        }
        if is8Bit {
            widenToUTF16()
        }
        let span: Span<UInt16> = string.checkedSpan16()
        let end = length + span.count
        // end = length + span.count already bounds-checked; avoids overflow trap in inner loop.
        if utf16.isEmpty && end <= CounterStyleStringBuilder.inlineUTF16Capacity {
            for index in 0..<span.count {
                inlineUTF16[length &+ index] = span[index]
            }
        } else {
            ensureUTF16Capacity(end)
            for index in 0..<span.count {
                utf16[length &+ index] = span[index]
            }
        }
        length = end
    }

    mutating func append(int32 value: Int32) {
        if value < 0 {
            append(asciiByte: 0x2D)
            append(uint32: value.magnitude)
        } else {
            append(uint32: UInt32(bitPattern: value))
        }
    }

    mutating func append(uint32 value: UInt32) {
        var digits = InlineArray<10, UInt8>(repeating: 0)
        var count = 0
        var remaining = value
        repeat {
            // remaining % 10 is in 0...9; avoids overflow trap in inner digit loop.
            digits[count] = UInt8(0x30 &+ (remaining % 10))
            count += 1
            remaining /= 10
        } while remaining > 0
        var index = count
        while index > 0 {
            index -= 1
            append(asciiByte: digits[index])
        }
    }

    func toString() -> WTF.String {
        if length == 0 {
            return cssomEmptyWTFString()
        }
        if !is8Bit {
            if utf16.isEmpty {
                return WTF.String(inlineUTF16.span.extracting(0..<length))
            }
            return WTF.String(utf16.span.extracting(0..<length))
        }
        if bytes.isEmpty {
            return WTF.String(WTF.latin1CharactersOfBytes(inlineBytes.span.extracting(0..<length)))
        }
        return WTF.String(WTF.latin1CharactersOfBytes(bytes.span.extracting(0..<length)))
    }

    private mutating func ensureBytesCapacity(_ required: Int) {
        if bytes.isEmpty {
            bytes = Array(repeating: 0, count: Swift.max(required, CounterStyleStringBuilder.inlineCapacity * 2))
            for index in 0..<length {
                bytes[index] = inlineBytes[index]
            }
            return
        }
        if bytes.count < required {
            let newCount = Swift.max(required, bytes.count * 2)
            bytes.append(contentsOf: repeatElement(0, count: newCount - bytes.count))
        }
    }

    private mutating func ensureUTF16Capacity(_ required: Int) {
        if utf16.isEmpty {
            utf16 = Array(repeating: 0, count: Swift.max(required, CounterStyleStringBuilder.inlineUTF16Capacity * 2))
            for index in 0..<length {
                utf16[index] = inlineUTF16[index]
            }
            return
        }
        if utf16.count < required {
            let newCount = Swift.max(required, utf16.count * 2)
            utf16.append(contentsOf: repeatElement(0, count: newCount - utf16.count))
        }
    }

    @inline(never)
    private mutating func widenToUTF16() {
        if length <= CounterStyleStringBuilder.inlineUTF16Capacity {
            if bytes.isEmpty {
                for index in 0..<length {
                    inlineUTF16[index] = UInt16(inlineBytes[index])
                }
            } else {
                for index in 0..<length {
                    inlineUTF16[index] = UInt16(bytes[index])
                }
            }
        } else {
            utf16 = Array(repeating: 0, count: length + 16)
            if bytes.isEmpty {
                for index in 0..<length {
                    utf16[index] = UInt16(inlineBytes[index])
                }
            } else {
                for index in 0..<length {
                    utf16[index] = UInt16(bytes[index])
                }
            }
        }
        is8Bit = false
    }
}

private func makeASCIIString(_ literal: Swift.String) -> WTF.String {
    var builder = CounterStyleStringBuilder()
    builder.append(ascii: literal)
    return builder.toString()
}

private func makeSingleUTF16String(_ codeUnit: UInt16) -> WTF.String {
    let buffer = InlineArray<1, UInt16>(repeating: codeUnit)
    return WTF.String(buffer.span)
}

private func stringValue(_ atom: WTF.AtomString) -> WTF.String {
    var copy = atom
    return copy.releaseString()
}

private func absoluteValueAsUnsigned(_ value: Int32) -> UInt32 {
    value.magnitude
}

// MARK: - CJK & Ethiopic Tables

private enum CJKFormality {
    case informal
    case formal
}

private enum CJKLanguage {
    case chinese
    case japanese
    case korean
}

private struct CJKCharacters {
    let digits: InlineArray<10, UInt16>
    let digitMarkers: InlineArray<3, UInt16>
    // A group marker is one or two characters, padded with a null, because the simplified Chinese
    // fourth group marker is spelled with two.
    let groupMarkerFirst: InlineArray<3, UInt16>
    let groupMarkerSecond: InlineArray<3, UInt16>
}

// https://drafts.csswg.org/css-counter-styles/#extended-range-optional
private func formatCounterForSystemCJK(
    _ initialNumber: UInt32,
    _ characters: CJKCharacters,
    _ language: CJKLanguage,
    _ formality: CJKFormality
) -> WTF.String {
    let noCharacter: UInt8 = 0
    let digit0: UInt8 = 1
    let digit1: UInt8 = 2
    let secondDigitMarker: UInt8 = 11
    let thirdDigitMarker: UInt8 = 12
    let fourthDigitMarker: UInt8 = 13
    let secondGroupMarker: UInt8 = 14
    let groupSeparator: UInt8 = 17

    if initialNumber == 0 {
        return makeSingleUTF16String(characters.digits[0])
    }

    // Slots hold, in output order, the thousands, hundreds and tens digits each followed by its
    // marker, then the ones digit, the group marker, and the separator the Korean styles need.
    let groupLength = 9
    let groupCount = 4
    let bufferLength = 36
    var buffer = InlineArray<36, UInt8>(repeating: noCharacter)

    var number = initialNumber
    var hasLessSignificantGroup = false
    for groupIndex in 0..<groupCount {
        let groupValue = number % 10000
        number /= 10000

        // Process the least-significant group first, but put it in the buffer last.
        let base = (groupCount - 1 - groupIndex) * groupLength

        if groupValue != 0 {
            if groupIndex != 0 {
                buffer[base + 7] = secondGroupMarker - 1 + UInt8(groupIndex)
            }
            if language == .korean && hasLessSignificantGroup {
                buffer[base + 8] = groupSeparator
            }
            hasLessSignificantGroup = true
        }

        // Put in the four digits and digit markers for any non-zero digits.
        buffer[base + 6] = digit0 + UInt8(groupValue % 10)
        if number != 0 || groupValue > 9 {
            let digitValue = (groupValue / 10) % 10
            buffer[base + 4] = digit0 + UInt8(digitValue)
            if digitValue != 0 {
                buffer[base + 5] = secondDigitMarker
            }
        }
        if number != 0 || groupValue > 99 {
            let digitValue = (groupValue / 100) % 10
            buffer[base + 2] = digit0 + UInt8(digitValue)
            if digitValue != 0 {
                buffer[base + 3] = thirdDigitMarker
            }
        }
        if number != 0 || groupValue > 999 {
            let digitValue = groupValue / 1000
            buffer[base + 0] = digit0 + UInt8(digitValue)
            if digitValue != 0 {
                buffer[base + 1] = fourthDigitMarker
            }
        }

        if formality == .informal {
            if language == .chinese {
                // Remove the tens digit, but leave the marker.
                if groupValue >= 10 && groupValue <= 19 {
                    buffer[base + 4] = noCharacter
                }
            } else {
                var digitSlot = 0
                while digitSlot <= 4 {
                    if buffer[base + digitSlot] == digit1 && buffer[base + digitSlot + 1] != noCharacter {
                        buffer[base + digitSlot] = noCharacter
                    }
                    digitSlot += 2
                }
                if language == .korean && groupIndex == 1 && groupValue == 1 {
                    buffer[base + 6] = noCharacter
                }
            }
        }

        if language == .chinese {
            if groupValue != 0 {
                var slot = 7
                while slot > 0 {
                    slot -= 1
                    if buffer[base + slot] == noCharacter {
                        continue
                    }
                    if buffer[base + slot] != digit0 {
                        break
                    }
                    buffer[base + slot] = noCharacter
                }
            }
        } else {
            var digitSlot = 0
            while digitSlot <= 6 {
                if buffer[base + digitSlot] == digit0 {
                    buffer[base + digitSlot] = noCharacter
                }
                digitSlot += 2
            }
        }

        if number == 0 {
            break
        }
    }

    // Compact the buffer, omitting consecutive runs of digit0 and trailing digit0.
    var abstractCharacters = InlineArray<36, UInt8>(repeating: noCharacter)
    var abstractCharacterCount = 0
    var lastKept = noCharacter
    for index in 0..<bufferLength {
        let abstractCharacter = buffer[index]
        if abstractCharacter == noCharacter {
            continue
        }
        if language == .chinese && abstractCharacter == digit0 && lastKept == digit0 {
            continue
        }
        abstractCharacters[abstractCharacterCount] = abstractCharacter
        abstractCharacterCount += 1
        lastKept = abstractCharacter
    }
    if language == .chinese && abstractCharacterCount > 0 && abstractCharacters[abstractCharacterCount - 1] == digit0 {
        abstractCharacterCount -= 1
    }

    // Two characters per abstract character is enough.
    // A group marker can be one or two and others are always one.
    var result = InlineArray<72, UInt16>(repeating: 0)
    var length = 0
    for index in 0..<abstractCharacterCount {
        let abstractCharacter = abstractCharacters[index]
        if abstractCharacter == groupSeparator {
            result[length] = 0x0020
            length += 1
        } else if abstractCharacter >= secondGroupMarker {
            let markerIndex = Int(abstractCharacter - secondGroupMarker)
            result[length] = characters.groupMarkerFirst[markerIndex]
            length += 1
            let second = characters.groupMarkerSecond[markerIndex]
            if second != 0 {
                result[length] = second
                length += 1
            }
        } else if abstractCharacter >= secondDigitMarker {
            result[length] = characters.digitMarkers[Int(abstractCharacter - secondDigitMarker)]
            length += 1
        } else {
            result[length] = characters.digits[Int(abstractCharacter - digit0)]
            length += 1
        }
    }
    if length == 0 {
        return cssomEmptyWTFString()
    }
    return WTF.String(result.span.extracting(0..<length))
}

private let simplifiedChineseInformalTable = CJKCharacters(
    digits: [0x96F6, 0x4E00, 0x4E8C, 0x4E09, 0x56DB, 0x4E94, 0x516D, 0x4E03, 0x516B, 0x4E5D],
    digitMarkers: [0x5341, 0x767E, 0x5343],
    groupMarkerFirst: [0x4E07, 0x4EBF, 0x4E07],
    groupMarkerSecond: [0, 0, 0x4EBF]
)

private let simplifiedChineseFormalTable = CJKCharacters(
    digits: [0x96F6, 0x58F9, 0x8D30, 0x53C1, 0x8086, 0x4F0D, 0x9646, 0x67D2, 0x634C, 0x7396],
    digitMarkers: [0x62FE, 0x4F70, 0x4EDF],
    groupMarkerFirst: [0x4E07, 0x4EBF, 0x4E07],
    groupMarkerSecond: [0, 0, 0x4EBF]
)

private let traditionalChineseInformalTable = CJKCharacters(
    digits: [0x96F6, 0x4E00, 0x4E8C, 0x4E09, 0x56DB, 0x4E94, 0x516D, 0x4E03, 0x516B, 0x4E5D],
    digitMarkers: [0x5341, 0x767E, 0x5343],
    groupMarkerFirst: [0x842C, 0x5104, 0x5146],
    groupMarkerSecond: [0, 0, 0]
)

private let traditionalChineseFormalTable = CJKCharacters(
    digits: [0x96F6, 0x58F9, 0x8CB3, 0x53C3, 0x8086, 0x4F0D, 0x9678, 0x67D2, 0x634C, 0x7396],
    digitMarkers: [0x62FE, 0x4F70, 0x4EDF],
    groupMarkerFirst: [0x842C, 0x5104, 0x5146],
    groupMarkerSecond: [0, 0, 0]
)

private let japaneseInformalTable = CJKCharacters(
    digits: [0x3007, 0x4E00, 0x4E8C, 0x4E09, 0x56DB, 0x4E94, 0x516D, 0x4E03, 0x516B, 0x4E5D],
    digitMarkers: [0x5341, 0x767E, 0x5343],
    groupMarkerFirst: [0x4E07, 0x5104, 0x5146],
    groupMarkerSecond: [0, 0, 0]
)

private let japaneseFormalTable = CJKCharacters(
    digits: [0x96F6, 0x58F1, 0x5F10, 0x53C2, 0x56DB, 0x4F0D, 0x516D, 0x4E03, 0x516B, 0x4E5D],
    digitMarkers: [0x62FE, 0x767E, 0x9621],
    groupMarkerFirst: [0x842C, 0x5104, 0x5146],
    groupMarkerSecond: [0, 0, 0]
)

private let koreanHangulFormalTable = CJKCharacters(
    digits: [0xC601, 0xC77C, 0xC774, 0xC0BC, 0xC0AC, 0xC624, 0xC721, 0xCE60, 0xD314, 0xAD6C],
    digitMarkers: [0xC2ED, 0xBC31, 0xCC9C],
    groupMarkerFirst: [0xB9CC, 0xC5B5, 0xC870],
    groupMarkerSecond: [0, 0, 0]
)

private let koreanHanjaInformalTable = CJKCharacters(
    digits: [0x96F6, 0x4E00, 0x4E8C, 0x4E09, 0x56DB, 0x4E94, 0x516D, 0x4E03, 0x516B, 0x4E5D],
    digitMarkers: [0x5341, 0x767E, 0x5343],
    groupMarkerFirst: [0x842C, 0x5104, 0x5146],
    groupMarkerSecond: [0, 0, 0]
)

private let koreanHanjaFormalTable = CJKCharacters(
    digits: [0x96F6, 0x58F9, 0x8CB3, 0x53C3, 0x56DB, 0x4E94, 0x516D, 0x4E03, 0x516B, 0x4E5D],
    digitMarkers: [0x62FE, 0x767E, 0x4EDF],
    groupMarkerFirst: [0x842C, 0x5104, 0x5146],
    groupMarkerSecond: [0, 0, 0]
)

// MARK: - CSSRegisteredCounterStyle

extension WebCore.CSSRegisteredCounterStyle {
    @cxx
    @implementation
    public static func counterForSystemDisclosureClosed(_ writingMode: WebCore.WritingMode) -> WTF.String {
        if writingMode.isVerticalTypographic() {
            return makeSingleUTF16String(writingMode.isInlineTopToBottom() ? 0x25BC : 0x25B2)
        }
        return makeSingleUTF16String(writingMode.isBidiLTR() ? 0x25B6 : 0x25C0)
    }

    @cxx
    @implementation
    public static func counterForSystemDisclosureOpen(_ writingMode: WebCore.WritingMode) -> WTF.String {
        switch writingMode.blockDirection() {
        case .TopToBottom:
            return makeSingleUTF16String(0x25BC)
        case .BottomToTop:
            return makeSingleUTF16String(0x25B2)
        case .LeftToRight:
            return makeSingleUTF16String(0x25B6)
        case .RightToLeft:
            return makeSingleUTF16String(0x25C0)
        @unknown default:
            return WTF.String()
        }
    }

    @cxx
    @implementation
    public static func counterForSystemSimplifiedChineseInformal(_ value: UInt32) -> WTF.String {
        formatCounterForSystemCJK(value, simplifiedChineseInformalTable, .chinese, .informal)
    }

    @cxx
    @implementation
    public static func counterForSystemSimplifiedChineseFormal(_ value: UInt32) -> WTF.String {
        formatCounterForSystemCJK(value, simplifiedChineseFormalTable, .chinese, .formal)
    }

    @cxx
    @implementation
    public static func counterForSystemTraditionalChineseInformal(_ value: UInt32) -> WTF.String {
        formatCounterForSystemCJK(value, traditionalChineseInformalTable, .chinese, .informal)
    }

    @cxx
    @implementation
    public static func counterForSystemTraditionalChineseFormal(_ value: UInt32) -> WTF.String {
        formatCounterForSystemCJK(value, traditionalChineseFormalTable, .chinese, .formal)
    }

    @cxx
    @implementation
    public static func counterForSystemJapaneseInformal(_ value: UInt32) -> WTF.String {
        formatCounterForSystemCJK(value, japaneseInformalTable, .japanese, .informal)
    }

    @cxx
    @implementation
    public static func counterForSystemJapaneseFormal(_ value: UInt32) -> WTF.String {
        formatCounterForSystemCJK(value, japaneseFormalTable, .japanese, .formal)
    }

    @cxx
    @implementation
    public static func counterForSystemKoreanHangulFormal(_ value: UInt32) -> WTF.String {
        formatCounterForSystemCJK(value, koreanHangulFormalTable, .korean, .formal)
    }

    @cxx
    @implementation
    public static func counterForSystemKoreanHanjaInformal(_ value: UInt32) -> WTF.String {
        formatCounterForSystemCJK(value, koreanHanjaInformalTable, .korean, .informal)
    }

    @cxx
    @implementation
    public static func counterForSystemKoreanHanjaFormal(_ value: UInt32) -> WTF.String {
        formatCounterForSystemCJK(value, koreanHanjaFormalTable, .korean, .formal)
    }

    @cxx
    @implementation
    public static func counterForSystemEthiopicNumeric(_ initialValue: UInt32) -> WTF.String {
        if initialValue == 1 {
            return makeSingleUTF16String(0x1369)
        }

        // Split the number into groups of two digits, starting with the least significant decimal digit.
        var groups = InlineArray<5, UInt8>(repeating: 0)
        var remaining = initialValue
        for index in 0..<5 {
            groups[index] = UInt8(remaining % 100)
            remaining /= 100
        }

        var buffer = InlineArray<15, UInt16>(repeating: 0)
        var length = 0
        var isMostSignificantGroup = true
        var index = 4
        while index >= 0 {
            let groupValue = groups[index]
            let isOddIndex = (index & 1) != 0
            // If the group has the value zero, or if the group is the most significant one and has the value 1,
            // or if the group has an odd index (as given in the previous step) and has the value 1,
            // then remove the digits (but leave the group, so it still has a separator appended below).
            if !(groupValue == 1 && (isMostSignificantGroup || isOddIndex)) {
                let tens = groupValue / 10
                if tens != 0 {
                    buffer[length] = 0x1371 + UInt16(tens)
                    length += 1
                }
                let ones = groupValue % 10
                if ones != 0 {
                    buffer[length] = 0x1368 + UInt16(ones)
                    length += 1
                }
            }
            if groupValue != 0 && isOddIndex {
                buffer[length] = 0x137B
                length += 1
            }
            if (groupValue != 0 || !isMostSignificantGroup) && !isOddIndex && index != 0 {
                buffer[length] = 0x137C
                length += 1
            }
            if groupValue != 0 {
                isMostSignificantGroup = false
            }
            index -= 1
        }

        if length == 0 {
            return cssomEmptyWTFString()
        }
        return WTF.String(buffer.span.extracting(0..<length))
    }

    @cxx
    @implementation
    public func text(_ value: Int32, _ writingMode: WebCore.WritingMode) -> WTF.String {
        if !self.isInRange(value) {
            return self.fallbackText(value, writingMode)
        }

        var result = self.initialRepresentation(value, writingMode)
        if result.isNull() {
            return self.fallbackText(value, writingMode)
        }
        if !self.applyPadSymbols(&result, value) {
            return self.fallbackText(value, writingMode)
        }
        if self.shouldApplyNegativeSymbols(value) {
            self.applyNegativeSymbols(&result)
        }
        return result
    }

    fileprivate var descriptorName: WTF.AtomString { m_descriptors.m_name }
    fileprivate var descriptorFallbackName: WTF.AtomString { m_descriptors.m_fallbackName }

    // https://www.w3.org/TR/css-counter-styles-3/#cyclic-system
    private func counterForSystemCyclic(_ value: Int32) -> WTF.String {
        let amountOfSymbols = WebCore.cssomCounterStyleMetric(self, 1, 0)
        if amountOfSymbols == 0 {
            return WTF.String()
        }
        // Signed modulo in 64 bits: value - 1 can't overflow, and negative values wrap to the right symbol for any amountOfSymbols.
        let symbolCount = Int64(amountOfSymbols)
        let symbolIndex = UInt32(((Int64(value) - 1) % symbolCount + symbolCount) % symbolCount)
        return WebCore.cssomCounterStyleText(self, 0, symbolIndex)
    }

    // https://www.w3.org/TR/css-counter-styles-3/#fixed-system
    private func counterForSystemFixed(_ value: Int32) -> WTF.String {
        let firstSymbolValue = self.firstSymbolValueForFixedSystem()
        if value < firstSymbolValue {
            return WTF.String()
        }
        // value >= firstSymbolValue; wraps to the full unsigned difference without signed overflow.
        let valueOffset = UInt32(bitPattern: value &- firstSymbolValue)
        if valueOffset >= WebCore.cssomCounterStyleMetric(self, 1, 0) {
            return WTF.String()
        }
        return WebCore.cssomCounterStyleText(self, 0, valueOffset)
    }

    // https://www.w3.org/TR/css-counter-styles-3/#symbolic-system
    private func counterForSystemSymbolic(_ value: UInt32) -> WTF.String {
        let amountOfSymbols = WebCore.cssomCounterStyleMetric(self, 1, 0)
        if amountOfSymbols == 0 || value < 1 {
            return WTF.String()
        }
        let symbolIndex = (value - 1) % amountOfSymbols
        let frequency = UInt32((Float(value) / Float(amountOfSymbols)).rounded(.up))
        let symbolText = WebCore.cssomCounterStyleText(self, 0, symbolIndex)
        if symbolText.isEmpty() {
            return cssomEmptyWTFString()
        }
        var builder = CounterStyleStringBuilder()
        var iteration: UInt32 = 0
        while iteration < frequency {
            builder.append(symbolText)
            iteration += 1
        }
        return builder.toString()
    }

    // https://www.w3.org/TR/css-counter-styles-3/#alphabetic-system
    private func counterForSystemAlphabetic(_ initialValue: UInt32) -> WTF.String {
        let amountOfSymbols = WebCore.cssomCounterStyleMetric(self, 1, 0)
        if amountOfSymbols < 2 || initialValue < 1 {
            return WTF.String()
        }
        var reversed = InlineArray<32, UInt32>(repeating: 0)
        var digitCount = 0
        var remaining = initialValue
        while remaining != 0 {
            remaining -= 1
            reversed[digitCount] = remaining % amountOfSymbols
            digitCount += 1
            remaining /= amountOfSymbols
        }
        var builder = CounterStyleStringBuilder()
        var index = digitCount
        while index > 0 {
            index -= 1
            builder.append(WebCore.cssomCounterStyleText(self, 0, reversed[index]))
        }
        return builder.toString()
    }

    // https://www.w3.org/TR/css-counter-styles-3/#numeric-system
    private func counterForSystemNumeric(_ initialValue: UInt32) -> WTF.String {
        let amountOfSymbols = WebCore.cssomCounterStyleMetric(self, 1, 0)
        if amountOfSymbols < 2 {
            return WTF.String()
        }
        if initialValue == 0 {
            return WebCore.cssomCounterStyleText(self, 0, 0)
        }
        var reversed = InlineArray<32, UInt32>(repeating: 0)
        var digitCount = 0
        var remaining = initialValue
        while remaining != 0 {
            reversed[digitCount] = remaining % amountOfSymbols
            digitCount += 1
            remaining /= amountOfSymbols
        }
        var builder = CounterStyleStringBuilder()
        var index = digitCount
        while index > 0 {
            index -= 1
            builder.append(WebCore.cssomCounterStyleText(self, 0, reversed[index]))
        }
        return builder.toString()
    }

    // https://www.w3.org/TR/css-counter-styles-3/#additive-system
    private func counterForSystemAdditive(_ initialValue: UInt32) -> WTF.String {
        let count = WebCore.cssomCounterStyleMetric(self, 2, 0)
        if initialValue == 0 {
            var index: UInt32 = 0
            while index < count {
                if WebCore.cssomCounterStyleMetric(self, 4, index) == 0 {
                    return WebCore.cssomCounterStyleText(self, 1, index)
                }
                index += 1
            }
            return WTF.String()
        }

        var builder = CounterStyleStringBuilder()
        var remaining = initialValue
        var index: UInt32 = 0
        while index < count {
            let weight = WebCore.cssomCounterStyleMetric(self, 4, index)
            if weight == 0 || weight > remaining {
                index += 1
                continue
            }
            let repetitions = remaining / weight
            let symbolText = WebCore.cssomCounterStyleText(self, 1, index)
            if !symbolText.isEmpty() {
                var rep: UInt32 = 0
                while rep < repetitions {
                    builder.append(symbolText)
                    rep += 1
                }
            }
            remaining -= weight * repetitions
            if remaining == 0 {
                return builder.toString()
            }
            index += 1
        }
        return WTF.String()
    }

    // Initial text representation for the counter, before applying pad and/or negative symbols. Suffix and Prefix are also not considered as described by https://www.w3.org/TR/css-counter-styles-3/#counter-styles.
    private func initialRepresentation(_ value: Int32, _ writingMode: WebCore.WritingMode) -> WTF.String {
        let absoluteValue = absoluteValueAsUnsigned(value)
        switch self.system() {
        case .Cyclic:
            return self.counterForSystemCyclic(value)
        case .Numeric:
            return self.counterForSystemNumeric(absoluteValue)
        case .Alphabetic:
            return self.counterForSystemAlphabetic(absoluteValue)
        case .Symbolic:
            return self.counterForSystemSymbolic(absoluteValue)
        case .Additive:
            return self.counterForSystemAdditive(absoluteValue)
        case .Fixed:
            return self.counterForSystemFixed(value)
        case .DisclosureClosed:
            return WebCore.CSSRegisteredCounterStyle.counterForSystemDisclosureClosed(writingMode)
        case .DisclosureOpen:
            return WebCore.CSSRegisteredCounterStyle.counterForSystemDisclosureOpen(writingMode)
        case .SimplifiedChineseInformal:
            return WebCore.CSSRegisteredCounterStyle.counterForSystemSimplifiedChineseInformal(absoluteValue)
        case .SimplifiedChineseFormal:
            return WebCore.CSSRegisteredCounterStyle.counterForSystemSimplifiedChineseFormal(absoluteValue)
        case .TraditionalChineseInformal:
            return WebCore.CSSRegisteredCounterStyle.counterForSystemTraditionalChineseInformal(absoluteValue)
        case .TraditionalChineseFormal:
            return WebCore.CSSRegisteredCounterStyle.counterForSystemTraditionalChineseFormal(absoluteValue)
        case .JapaneseInformal:
            return WebCore.CSSRegisteredCounterStyle.counterForSystemJapaneseInformal(absoluteValue)
        case .JapaneseFormal:
            return WebCore.CSSRegisteredCounterStyle.counterForSystemJapaneseFormal(absoluteValue)
        case .KoreanHangulFormal:
            return WebCore.CSSRegisteredCounterStyle.counterForSystemKoreanHangulFormal(absoluteValue)
        case .KoreanHanjaInformal:
            return WebCore.CSSRegisteredCounterStyle.counterForSystemKoreanHanjaInformal(absoluteValue)
        case .KoreanHanjaFormal:
            return WebCore.CSSRegisteredCounterStyle.counterForSystemKoreanHanjaFormal(absoluteValue)
        case .EthiopicNumeric:
            return WebCore.CSSRegisteredCounterStyle.counterForSystemEthiopicNumeric(UInt32(bitPattern: value))
        case .Extends:
            // CounterStyle with extends system should have been promoted to another system at this point.
            assert(false)
            return WTF.String()
        @unknown default:
            return WTF.String()
        }
    }

    // https://www.w3.org/TR/css-counter-styles-3/#counter-style-fallback
    private func fallbackText(_ value: Int32, _ writingMode: WebCore.WritingMode) -> WTF.String {
        if self.m_isFallingBack {
            self.m_isFallingBack = false
            return WebCore.cssomDecimalCounter(self).get().text(value, writingMode)
        }
        guard let fallbackStyle = self.fallbackReference().get() else {
            return WebCore.cssomDecimalCounter(self).get().text(value, writingMode)
        }
        self.m_isFallingBack = true
        let fallbackResult = fallbackStyle.text(value, writingMode)
        self.m_isFallingBack = false
        return fallbackResult
    }

    // https://www.w3.org/TR/css-counter-styles-3/#counter-style-negative
    private func shouldApplyNegativeSymbols(_ value: Int32) -> Bool {
        if value >= 0 {
            return false
        }
        switch self.system() {
        case .Symbolic, .Numeric, .Alphabetic, .Additive,
             .SimplifiedChineseInformal, .SimplifiedChineseFormal,
             .TraditionalChineseInformal, .TraditionalChineseFormal,
             .JapaneseInformal, .JapaneseFormal,
             .KoreanHangulFormal, .KoreanHanjaInformal, .KoreanHanjaFormal:
            return true
        case .Cyclic, .Fixed, .DisclosureClosed, .DisclosureOpen, .EthiopicNumeric, .Extends:
            return false
        @unknown default:
            return false
        }
    }

    private func applyNegativeSymbols(_ text: inout WTF.String) {
        let prefixText = WebCore.cssomCounterStyleText(self, 3, 0)
        let suffixText = WebCore.cssomCounterStyleText(self, 4, 0)
        var builder = CounterStyleStringBuilder()
        builder.append(prefixText)
        builder.append(text)
        if !suffixText.isEmpty() {
            builder.append(suffixText)
        }
        text = builder.toString()
    }

    private func applyPadSymbols(_ text: inout WTF.String, _ value: Int32) -> Bool {
        // We limit the max UTF-16 padding length to 150 to match Firefox. This complies with CSS
        // Counter Styles Level 3, which requires us to support counter representations of at least 60
        // code points before using the fallback representation.
        let maxPadLength: UInt32 = 150

        let padMinimumLength = WebCore.cssomCounterStyleMetric(self, 3, 0)
        if padMinimumLength == 0 {
            return true
        }

        // Unsigned subtraction wraps on purpose when text already meets or exceeds padMinimumLength.
        var numberOfSymbolsToAdd = Int32(bitPattern: padMinimumLength &- WebCore.cssomNumGraphemeClusters(text))
        if self.shouldApplyNegativeSymbols(value) {
            // Matches C++ unsigned/signed arithmetic without trapping on extreme cluster counts.
            let negativeClusters = WebCore.cssomNumGraphemeClusters(WebCore.cssomCounterStyleText(self, 3, 0))
                &+ WebCore.cssomNumGraphemeClusters(WebCore.cssomCounterStyleText(self, 4, 0))
            numberOfSymbolsToAdd &-= Int32(bitPattern: negativeClusters)
        }

        if numberOfSymbolsToAdd <= 0 {
            return true
        }

        let padSymbolText = WebCore.cssomCounterStyleText(self, 2, 0)
        let product = UInt32(bitPattern: numberOfSymbolsToAdd).multipliedReportingOverflow(by: padSymbolText.length())
        if product.overflow || product.partialValue > maxPadLength {
            return false
        }

        var builder = CounterStyleStringBuilder()
        var iteration: Int32 = 0
        while iteration < numberOfSymbolsToAdd {
            builder.append(padSymbolText)
            iteration += 1
        }
        builder.append(text)
        text = builder.toString()
        return true
    }

    // https://www.w3.org/TR/css-counter-styles-3/#counter-style-range
    private func isInRange(_ value: Int32) -> Bool {
        let rangeCount = WebCore.cssomCounterStyleMetric(self, 0, 0)
        if rangeCount == 0 {
            switch self.system() {
            case .Cyclic, .Numeric, .Fixed, .DisclosureClosed, .DisclosureOpen,
                 .SimplifiedChineseInformal, .SimplifiedChineseFormal,
                 .TraditionalChineseInformal, .TraditionalChineseFormal,
                 .JapaneseInformal, .JapaneseFormal,
                 .KoreanHangulFormal, .KoreanHanjaInformal, .KoreanHanjaFormal:
                return true
            case .Alphabetic, .Symbolic, .EthiopicNumeric:
                return value >= 1
            case .Additive:
                return value >= 0
            case .Extends:
                return true
            @unknown default:
                return true
            }
        }

        var index: UInt32 = 0
        while index < rangeCount {
            let range = WebCore.cssomCounterStyleRangeAt(self, index)
            if value >= range.low && value <= range.high {
                return true
            }
            index += 1
        }
        return false
    }

    // The counter's system value is promoted to the value of the counter we are extending.
    fileprivate func setFallbackReference(_ fallback: WebCore.CSSRegisteredCounterStyle) {
        self.setFallbackReferenceRaw(fallback, false)
    }

    fileprivate func extendAndResolve(_ extended: WebCore.CSSRegisteredCounterStyle) {
        self.m_descriptors.m_isExtendedResolved = true
        if self.isSameAs(extended) {
            return
        }
        self.setSystem(extended.system())
        self.setFirstSymbolValueForFixedSystem(extended.firstSymbolValueForFixedSystem())
        let explicitMask = self.m_descriptors.m_explicitlySetDescriptors.toRaw()
        let missingMask = UInt16(0x03FE) & ~explicitMask
        if (missingMask & (1 << 1)) != 0 {
            self.setNegative(extended.m_descriptors.m_negativeSymbols)
        }
        if (missingMask & (1 << 2)) != 0 {
            self.setPrefix(extended.m_descriptors.m_prefix)
        }
        if (missingMask & (1 << 3)) != 0 {
            self.setSuffix(extended.m_descriptors.m_suffix)
        }
        if (missingMask & (1 << 5)) != 0 {
            self.setPad(extended.m_descriptors.m_pad)
        }
        if (missingMask & (1 << 6)) != 0 {
            self.setFallbackName(extended.m_descriptors.m_fallbackName)
            self.setFallbackReferenceRaw(extended, true)
        }
        if (missingMask & (1 << 9)) != 0 {
            self.setSpeakAs(extended.m_descriptors.m_speakAs)
        }
        if (missingMask & (1 << 4)) != 0 {
            self.setRanges(extended.m_descriptors.m_ranges)
        }
        if (missingMask & (1 << 7)) != 0 {
            self.setSymbols(extended.m_descriptors.m_symbols)
        }
        if (missingMask & (1 << 8)) != 0 {
            self.setAdditiveSymbols(extended.m_descriptors.m_additiveSymbols)
        }
    }
}

private func extendAndResolveCounterStyle(
    _ target: WebCore.CSSRegisteredCounterStyle,
    _ extended: WebCore.CSSRegisteredCounterStyle
) {
    target.extendAndResolve(extended)
}

// MARK: - CSSCounterStyleDescriptors

extension WebCore.CSSCounterStyleDescriptors {
    @cxx
    @implementation
    public static func areSymbolsValidForSystem(
        _ system: WebCore.CSSCounterStyleDescriptors.System,
        _ symbolsCount: Int,
        _ additiveSymbolsCount: Int
    ) -> Bool {
        switch system {
        case .Cyclic, .Fixed, .Symbolic:
            return symbolsCount != 0
        case .Alphabetic, .Numeric:
            return symbolsCount >= 2
        case .Additive:
            return additiveSymbolsCount != 0
        case .SimplifiedChineseInformal, .SimplifiedChineseFormal,
             .TraditionalChineseInformal, .TraditionalChineseFormal,
             .JapaneseInformal, .JapaneseFormal,
             .KoreanHangulFormal, .KoreanHanjaInformal, .KoreanHanjaFormal,
             .EthiopicNumeric, .Extends:
            return symbolsCount == 0 && additiveSymbolsCount == 0
        case .DisclosureClosed, .DisclosureOpen:
            return true
        @unknown default:
            return false
        }
    }
}

private func counterStyleSystemFromCSSValue(_ value: WebCore.CSSValue?) -> WebCore.CSSCounterStyleDescriptors.System {
    guard let systemValue = value else {
        return .Symbolic
    }
    var systemKeyword = WebCore.valueID(systemValue)
    if systemKeyword == .Invalid && systemValue.isPair() {
        // This value must be `fixed` or `extends`, both of which can or must have an additional component.
        systemKeyword = WebCore.valueID(systemValue.first())
    }
    switch systemKeyword {
    case .Cyclic: return .Cyclic
    case .Fixed: return .Fixed
    case .Symbolic: return .Symbolic
    case .Alphabetic: return .Alphabetic
    case .Numeric: return .Numeric
    case .Additive: return .Additive
    case .InternalDisclosureClosed: return .DisclosureClosed
    case .InternalDisclosureOpen: return .DisclosureOpen
    case .InternalSimplifiedChineseInformal: return .SimplifiedChineseInformal
    case .InternalSimplifiedChineseFormal: return .SimplifiedChineseFormal
    case .InternalTraditionalChineseInformal: return .TraditionalChineseInformal
    case .InternalTraditionalChineseFormal: return .TraditionalChineseFormal
    case .InternalJapaneseInformal: return .JapaneseInformal
    case .InternalJapaneseFormal: return .JapaneseFormal
    case .InternalKoreanHangulFormal: return .KoreanHangulFormal
    case .InternalKoreanHanjaInformal: return .KoreanHanjaInformal
    case .InternalKoreanHanjaFormal: return .KoreanHanjaFormal
    case .InternalEthiopicNumeric: return .EthiopicNumeric
    case .Extends: return .Extends
    default: return .Symbolic
    }
}

private func extractSymbol(_ value: WebCore.CSSValue) -> WebCore.CSSCounterStyleDescriptors.Symbol {
    let ident = WebCore.cssomCSSValueCustomIdent(value)
    if !ident.isNull() {
        return WebCore.CSSCounterStyleDescriptors.Symbol(isCustomIdent: true, text: stringValue(ident))
    }
    let stringValue = WebCore.cssomCSSValueString(value)
    if !stringValue.isNull() {
        return WebCore.CSSCounterStyleDescriptors.Symbol(isCustomIdent: false, text: stringValue)
    }
    return WebCore.CSSCounterStyleDescriptors.Symbol()
}

private func extractSystemData(
    _ systemValue: WebCore.CSSValue?,
    _ system: WebCore.CSSCounterStyleDescriptors.System
) -> (WTF.AtomString, Int32) {
    var extendsName = WTF.AtomString(makeASCIIString("decimal"))
    var firstSymbolValue: Int32 = 1
    guard let value = systemValue, value.isPair() else {
        return (extendsName, firstSymbolValue)
    }
    // This value must be `fixed` or `extends`, both of which can or must have an additional component.
    let secondValue = value.second()
    if system == .Extends {
        let keywordID = WebCore.valueID(secondValue)
        if keywordID != .Invalid {
            extendsName = WebCore.cssomKeywordNameAtom(secondValue, keywordID)
        } else {
            extendsName = WebCore.cssomCSSValueCustomIdent(secondValue)
        }
    } else if system == .Fixed {
        // If no value is provided after `fixed`, the first symbol value is implicitly 1 (https://www.w3.org/TR/css-counter-styles-3/#first-symbol-value).
        let integerValue = WebCore.cssomCSSValueInteger(secondValue, false)
        if integerValue != Int64.min {
            firstSymbolValue = Int32(integerValue)
        } else {
            firstSymbolValue = 1
        }
    }
    return (extendsName, firstSymbolValue)
}

private func extractNegativeSymbols(_ value: WebCore.CSSValue) -> WebCore.CSSCounterStyleDescriptors.NegativeSymbols {
    var result = WebCore.CSSCounterStyleDescriptors.NegativeSymbols()
    if WebCore.cssomCSSValueListCount(value) >= 2 {
        result.m_prefix = extractSymbol(WebCore.cssomCSSValueListItemAt(value, 0).get())
        result.m_suffix = extractSymbol(WebCore.cssomCSSValueListItemAt(value, 1).get())
    } else {
        result.m_prefix = extractSymbol(value)
    }
    return result
}

private func extractPad(_ value: WebCore.CSSValue) -> WebCore.CSSCounterStyleDescriptors.Pad {
    let rawLength = WebCore.cssomCSSValueInteger(WebCore.cssomCSSValueListItemAt(value, 0).get(), false)
    let padLength: UInt32 = rawLength > 0 ? UInt32(rawLength) : 0
    return WebCore.CSSCounterStyleDescriptors.Pad(
        m_padMinimumLength: padLength,
        m_padSymbol: extractSymbol(WebCore.cssomCSSValueListItemAt(value, 1).get())
    )
}

private func extractFallbackName(_ value: WebCore.CSSValue) -> WTF.AtomString {
    let ident = WebCore.cssomCSSValueCustomIdent(value)
    if !ident.isNull() {
        return ident
    }
    let keywordID = WebCore.valueID(value)
    if keywordID != .Invalid {
        return WebCore.cssomKeywordNameAtom(value, keywordID)
    }
    return WTF.AtomString()
}

private func appendRangesFromCSSValue(_ value: WebCore.CSSValue, into descriptors: inout WebCore.CSSCounterStyleDescriptors) {
    let rawCount = WebCore.cssomCSSValueListCount(value)
    if rawCount <= 0 {
        return
    }
    let count = UInt32(rawCount)
    var index: UInt32 = 0
    while index < count {
        let rangeValue = WebCore.cssomCSSValueListItemAt(value, index).get()
        if !rangeValue.isPair() {
            WebCore.cssomDescriptorClearVector(&descriptors, 0)
            return
        }
        var convertedLow = Int32.min
        var convertedHigh = Int32.max
        let resolvedLow = WebCore.cssomCSSValueInteger(rangeValue.first(), false)
        if resolvedLow != Int64.min {
            convertedLow = Int32(resolvedLow)
        }
        let resolvedHigh = WebCore.cssomCSSValueInteger(rangeValue.second(), false)
        if resolvedHigh != Int64.min {
            convertedHigh = Int32(resolvedHigh)
        }
        WebCore.cssomDescriptorAppendRange(&descriptors, convertedLow, convertedHigh)
        index += 1
    }
}

private func appendSymbolsFromCSSValue(_ value: WebCore.CSSValue, into descriptors: inout WebCore.CSSCounterStyleDescriptors) {
    let rawCount = WebCore.cssomCSSValueListCount(value)
    if rawCount <= 0 {
        return
    }
    let count = UInt32(rawCount)
    var index: UInt32 = 0
    while index < count {
        let symbol = extractSymbol(WebCore.cssomCSSValueListItemAt(value, index).get())
        if !symbol.text.isNull() {
            WebCore.cssomDescriptorAppendSymbol(&descriptors, symbol.isCustomIdent, symbol.text, -1)
        }
        index += 1
    }
}

private func appendAdditiveSymbolsFromCSSValue(_ value: WebCore.CSSValue, into descriptors: inout WebCore.CSSCounterStyleDescriptors) {
    let rawCount = WebCore.cssomCSSValueListCount(value)
    if rawCount <= 0 {
        return
    }
    let count = UInt32(rawCount)
    var index: UInt32 = 0
    while index < count {
        let pair = WebCore.cssomCSSValueListItemAt(value, index).get()
        let rawWeight = WebCore.cssomCSSValueInteger(pair.first(), true)
        let weight: UInt32 = rawWeight >= 0 ? UInt32(rawWeight) : 0
        let symbol = extractSymbol(pair.second())
        WebCore.cssomDescriptorAppendSymbol(&descriptors, symbol.isCustomIdent, symbol.text, Int64(weight))
        index += 1
    }
}

private func addExplicitMask(_ descriptors: inout WebCore.CSSCounterStyleDescriptors, _ raw: UInt16) {
    descriptors.m_explicitlySetDescriptors = .fromRaw(descriptors.m_explicitlySetDescriptors.toRaw() | raw)
}

private func rangesEqual(
    _ lhs: borrowing WebCore.CSSCounterStyleDescriptors,
    _ rhs: borrowing WebCore.CSSCounterStyleDescriptors
) -> Bool {
    let count = WebCore.cssomDescriptorCount(lhs, 0)
    if count != WebCore.cssomDescriptorCount(rhs, 0) {
        return false
    }
    var index: UInt32 = 0
    while index < count {
        let a = WebCore.cssomDescriptorRangeAt(lhs, index)
        let b = WebCore.cssomDescriptorRangeAt(rhs, index)
        if a.low != b.low || a.high != b.high {
            return false
        }
        index += 1
    }
    return true
}

private func symbolsEqual(
    _ lhs: borrowing WebCore.CSSCounterStyleDescriptors,
    _ rhs: borrowing WebCore.CSSCounterStyleDescriptors
) -> Bool {
    let count = WebCore.cssomDescriptorCount(lhs, 1)
    if count != WebCore.cssomDescriptorCount(rhs, 1) {
        return false
    }
    var index: UInt32 = 0
    while index < count {
        if !(WebCore.cssomDescriptorSymbolAt(lhs, index) == WebCore.cssomDescriptorSymbolAt(rhs, index)) {
            return false
        }
        index += 1
    }
    return true
}

private func additiveSymbolsEqual(
    _ lhs: borrowing WebCore.CSSCounterStyleDescriptors,
    _ rhs: borrowing WebCore.CSSCounterStyleDescriptors
) -> Bool {
    let count = WebCore.cssomDescriptorCount(lhs, 2)
    if count != WebCore.cssomDescriptorCount(rhs, 2) {
        return false
    }
    var index: UInt32 = 0
    while index < count {
        let a = WebCore.cssomDescriptorAdditiveAt(lhs, index)
        let b = WebCore.cssomDescriptorAdditiveAt(rhs, index)
        if a.weight != b.weight || !(a.symbol == b.symbol) {
            return false
        }
        index += 1
    }
    return true
}

/// Populates `out` from `name` + `properties` (when `properties != nil`, called from
/// `CSSCounterStyleDescriptors::create`), or applies a single parsed descriptor (`propertyID`,
/// `name` / `value`) onto `out` (when `properties == nil`, called inside
/// `CSSCounterStyleRule::setDescriptor` while `CSSStyleSheet::RuleMutationScope` is live).
/// `out` never escapes; Swift reads `properties`/`value` and mutates `out` synchronously.
@_expose(Cxx)
public func cssomPopulateCounterStyleDescriptors(
    _ propertyID: WebCore.CSSPropertyID,
    _ name: consuming WTF.AtomString,
    _ properties: WebCore.StyleProperties?,
    _ value: WebCore.CSSValue?,
    _ out: inout WebCore.CSSCounterStyleDescriptors
) {
    if let properties {
        out.m_name = name
        var explicitMask: UInt16 = 0

        let systemValue = properties.getPropertyCSSValue(.System).get()
        if systemValue != nil {
            explicitMask |= 1 << 0
        }
        let system = counterStyleSystemFromCSSValue(systemValue)
        out.m_system = system
        let (extendsName, firstSymbolValue) = extractSystemData(systemValue, system)
        out.m_extendsName = extendsName
        out.m_fixedSystemFirstSymbolValue = firstSymbolValue

        if let negativeValue = properties.getPropertyCSSValue(.Negative).get() {
            explicitMask |= 1 << 1
            out.m_negativeSymbols = extractNegativeSymbols(negativeValue)
        }
        if let prefixValue = properties.getPropertyCSSValue(.Prefix).get() {
            explicitMask |= 1 << 2
            out.m_prefix = extractSymbol(prefixValue)
        }
        if let suffixValue = properties.getPropertyCSSValue(.Suffix).get() {
            explicitMask |= 1 << 3
            out.m_suffix = extractSymbol(suffixValue)
        } else {
            // https://www.w3.org/TR/css-counter-styles-3/#counter-style-suffix
            // ("." full stop followed by a space)
            out.m_suffix = WebCore.CSSCounterStyleDescriptors.Symbol(isCustomIdent: false, text: makeASCIIString(". "))
        }
        if let rangeValue = properties.getPropertyCSSValue(.Range).get() {
            explicitMask |= 1 << 4
            appendRangesFromCSSValue(rangeValue, into: &out)
        }
        if let padValue = properties.getPropertyCSSValue(.Pad).get() {
            explicitMask |= 1 << 5
            out.m_pad = extractPad(padValue)
        }
        if let fallbackValue = properties.getPropertyCSSValue(.Fallback).get() {
            explicitMask |= 1 << 6
            out.m_fallbackName = extractFallbackName(fallbackValue)
        } else {
            out.m_fallbackName = WTF.AtomString(makeASCIIString("decimal"))
        }
        if let symbolsValue = properties.getPropertyCSSValue(.Symbols).get() {
            explicitMask |= 1 << 7
            appendSymbolsFromCSSValue(symbolsValue, into: &out)
        }
        if let additiveValue = properties.getPropertyCSSValue(.AdditiveSymbols).get() {
            explicitMask |= 1 << 8
            appendAdditiveSymbolsFromCSSValue(additiveValue, into: &out)
        }
        if properties.getPropertyCSSValue(.SpeakAs).get() != nil {
            explicitMask |= 1 << 9
        }
        out.m_speakAs = .Auto
        addExplicitMask(&out, explicitMask)
        return
    }

    if propertyID == .Invalid {
        if !name.isNull() && !(out.m_name == name) {
            out.m_name = name
        }
        return
    }

    guard let parsedValue = value else {
        return
    }

    switch propertyID {
    case .System:
        // If the attribute being set is `system`, and the new value would change the algorithm used,
        // do nothing and abort these steps. (It's okay to change an aspect of the algorithm, like
        // the first symbol value of a `fixed` system.)
        // https://www.w3.org/TR/css-counter-styles-3/#the-csscounterstylerule-interface
        let system = counterStyleSystemFromCSSValue(parsedValue)
        let (extendsName, firstSymbolValue) = extractSystemData(parsedValue, system)
        if !(out.m_extendsName == extendsName) || out.m_fixedSystemFirstSymbolValue != firstSymbolValue {
            out.m_extendsName = extendsName
            out.m_fixedSystemFirstSymbolValue = firstSymbolValue
        }
    case .Negative:
        let negative = extractNegativeSymbols(parsedValue)
        if !(out.m_negativeSymbols == negative) {
            out.m_negativeSymbols = negative
            addExplicitMask(&out, 1 << 1)
        }
    case .Prefix:
        let prefix = extractSymbol(parsedValue)
        if !(out.m_prefix == prefix) {
            out.m_prefix = prefix
            addExplicitMask(&out, 1 << 2)
        }
    case .Suffix:
        let suffix = extractSymbol(parsedValue)
        if !(out.m_suffix == suffix) {
            out.m_suffix = suffix
            addExplicitMask(&out, 1 << 3)
        }
    case .Range:
        var staged = WebCore.CSSCounterStyleDescriptors()
        appendRangesFromCSSValue(parsedValue, into: &staged)
        if !rangesEqual(out, staged) {
            WebCore.cssomDescriptorClearVector(&out, 0)
            appendRangesFromCSSValue(parsedValue, into: &out)
            addExplicitMask(&out, 1 << 4)
        }
    case .Pad:
        let pad = extractPad(parsedValue)
        if !(out.m_pad == pad) {
            out.m_pad = pad
            addExplicitMask(&out, 1 << 5)
        }
    case .Fallback:
        let fallback = extractFallbackName(parsedValue)
        if !(out.m_fallbackName == fallback) {
            out.m_fallbackName = fallback
            addExplicitMask(&out, 1 << 6)
        }
    case .Symbols:
        var staged = WebCore.CSSCounterStyleDescriptors()
        appendSymbolsFromCSSValue(parsedValue, into: &staged)
        let newCount = WebCore.cssomDescriptorCount(staged, 1)
        if !symbolsEqual(out, staged)
            && WebCore.CSSCounterStyleDescriptors.areSymbolsValidForSystem(
                out.m_system,
                Int(newCount),
                Int(WebCore.cssomDescriptorCount(out, 2))
            ) {
            WebCore.cssomDescriptorClearVector(&out, 1)
            appendSymbolsFromCSSValue(parsedValue, into: &out)
            addExplicitMask(&out, 1 << 7)
        }
    case .AdditiveSymbols:
        var staged = WebCore.CSSCounterStyleDescriptors()
        appendAdditiveSymbolsFromCSSValue(parsedValue, into: &staged)
        let newCount = WebCore.cssomDescriptorCount(staged, 2)
        if !additiveSymbolsEqual(out, staged)
            && WebCore.CSSCounterStyleDescriptors.areSymbolsValidForSystem(
                out.m_system,
                Int(WebCore.cssomDescriptorCount(out, 1)),
                Int(newCount)
            ) {
            WebCore.cssomDescriptorClearVector(&out, 2)
            appendAdditiveSymbolsFromCSSValue(parsedValue, into: &out)
            addExplicitMask(&out, 1 << 8)
        }
    default:
        return
    }
}

private func serializeSymbolText(_ isCustomIdent: Bool, _ text: borrowing WTF.String) -> WTF.String {
    isCustomIdent ? cssomSwiftSerializeIdentifier(text) : cssomSwiftSerializeString(text)
}

private func serializeCounterStylePad(_ minimumLength: UInt32, _ isCustomIdent: Bool, _ text: borrowing WTF.String) -> WTF.String {
    var builder = CounterStyleStringBuilder()
    builder.append(uint32: minimumLength)
    builder.append(asciiByte: 0x20)
    builder.append(serializeSymbolText(isCustomIdent, text))
    return builder.toString()
}

private func serializeExtendsName(_ extendsName: borrowing WTF.AtomString) -> WTF.String {
    var builder = CounterStyleStringBuilder()
    builder.append(ascii: "extends ")
    builder.append(cssomSwiftSerializeIdentifier(stringValue(extendsName)))
    return builder.toString()
}

private func counterStyleDescriptorQuery(
    _ descriptors: borrowing WebCore.CSSCounterStyleDescriptors,
    _ kind: UInt8
) -> WTF.String {
    let explicitMask = descriptors.m_explicitlySetDescriptors.toRaw()
    switch kind {
    case 0: // system
        if (explicitMask & (1 << 0)) == 0 {
            return cssomEmptyWTFString()
        }
        if descriptors.m_isExtendedResolved {
            return serializeExtendsName(descriptors.m_extendsName)
        }
        switch descriptors.m_system {
        case .Cyclic: return makeASCIIString("cyclic")
        case .Numeric: return makeASCIIString("numeric")
        case .Alphabetic: return makeASCIIString("alphabetic")
        case .Symbolic: return makeASCIIString("symbolic")
        case .Additive: return makeASCIIString("additive")
        case .Fixed:
            var builder = CounterStyleStringBuilder()
            builder.append(ascii: "fixed ")
            builder.append(int32: descriptors.m_fixedSystemFirstSymbolValue)
            return builder.toString()
        case .Extends:
            return serializeExtendsName(descriptors.m_extendsName)
        // Internal values should not be exposed.
        case .SimplifiedChineseInformal, .SimplifiedChineseFormal,
             .TraditionalChineseInformal, .TraditionalChineseFormal,
             .JapaneseInformal, .JapaneseFormal,
             .KoreanHangulFormal, .KoreanHanjaInformal, .KoreanHanjaFormal,
             .EthiopicNumeric, .DisclosureClosed, .DisclosureOpen:
            return cssomEmptyWTFString()
        @unknown default:
            return cssomEmptyWTFString()
        }

    case 1: // negative
        if (explicitMask & (1 << 1)) == 0 {
            return cssomEmptyWTFString()
        }
        var builder = CounterStyleStringBuilder()
        builder.append(serializeSymbolText(descriptors.m_negativeSymbols.m_prefix.isCustomIdent, descriptors.m_negativeSymbols.m_prefix.text))
        builder.append(asciiByte: 0x20)
        builder.append(serializeSymbolText(descriptors.m_negativeSymbols.m_suffix.isCustomIdent, descriptors.m_negativeSymbols.m_suffix.text))
        return builder.toString()

    case 2: // prefix
        if (explicitMask & (1 << 2)) == 0 {
            return cssomEmptyWTFString()
        }
        return serializeSymbolText(descriptors.m_prefix.isCustomIdent, descriptors.m_prefix.text)

    case 3: // suffix
        if (explicitMask & (1 << 3)) == 0 {
            return cssomEmptyWTFString()
        }
        return serializeSymbolText(descriptors.m_suffix.isCustomIdent, descriptors.m_suffix.text)

    case 4: // range
        if (explicitMask & (1 << 4)) == 0 {
            return cssomEmptyWTFString()
        }
        let count = WebCore.cssomDescriptorCount(descriptors, 0)
        if count == 0 {
            return makeASCIIString("auto")
        }
        var builder = CounterStyleStringBuilder()
        var index: UInt32 = 0
        while index < count {
            if index != 0 {
                builder.append(ascii: ", ")
            }
            let range = WebCore.cssomDescriptorRangeAt(descriptors, index)
            if range.low == Int32.min {
                builder.append(ascii: "infinite")
            } else {
                builder.append(int32: range.low)
            }
            builder.append(asciiByte: 0x20)
            if range.high == Int32.max {
                builder.append(ascii: "infinite")
            } else {
                builder.append(int32: range.high)
            }
            index += 1
        }
        return builder.toString()

    case 5: // pad
        if (explicitMask & (1 << 5)) == 0 {
            return cssomEmptyWTFString()
        }
        return serializeCounterStylePad(
            descriptors.m_pad.m_padMinimumLength,
            descriptors.m_pad.m_padSymbol.isCustomIdent,
            descriptors.m_pad.m_padSymbol.text
        )

    case 6: // fallback
        if (explicitMask & (1 << 6)) == 0 {
            return cssomEmptyWTFString()
        }
        return cssomSwiftSerializeIdentifier(stringValue(descriptors.m_fallbackName))

    case 7: // symbols
        if (explicitMask & (1 << 7)) == 0 {
            return cssomEmptyWTFString()
        }
        let count = WebCore.cssomDescriptorCount(descriptors, 1)
        var builder = CounterStyleStringBuilder()
        var index: UInt32 = 0
        while index < count {
            if index != 0 {
                builder.append(asciiByte: 0x20)
            }
            let symbol = WebCore.cssomDescriptorSymbolAt(descriptors, index)
            builder.append(serializeSymbolText(symbol.isCustomIdent, symbol.text))
            index += 1
        }
        return builder.toString()

    case 8: // additiveSymbols
        if (explicitMask & (1 << 8)) == 0 {
            return cssomEmptyWTFString()
        }
        let count = WebCore.cssomDescriptorCount(descriptors, 2)
        var builder = CounterStyleStringBuilder()
        var index: UInt32 = 0
        while index < count {
            if index != 0 {
                builder.append(ascii: ", ")
            }
            let entry = WebCore.cssomDescriptorAdditiveAt(descriptors, index)
            builder.append(uint32: entry.weight)
            builder.append(asciiByte: 0x20)
            builder.append(serializeSymbolText(entry.symbol.isCustomIdent, entry.symbol.text))
            index += 1
        }
        return builder.toString()

    default:
        return WTF.String()
    }
}

extension WebCore.StyleRuleCounterStyle {
    @cxx
    @implementation
    public func system() -> WTF.String {
        counterStyleDescriptorQuery(self.m_descriptors, 0)
    }

    @cxx
    @implementation
    public func negative() -> WTF.String {
        counterStyleDescriptorQuery(self.m_descriptors, 1)
    }

    @cxx
    @implementation
    public func prefix() -> WTF.String {
        counterStyleDescriptorQuery(self.m_descriptors, 2)
    }

    @cxx
    @implementation
    public func suffix() -> WTF.String {
        counterStyleDescriptorQuery(self.m_descriptors, 3)
    }

    @cxx
    @implementation
    public func range() -> WTF.String {
        counterStyleDescriptorQuery(self.m_descriptors, 4)
    }

    @cxx
    @implementation
    public func pad() -> WTF.String {
        counterStyleDescriptorQuery(self.m_descriptors, 5)
    }

    @cxx
    @implementation
    public func fallback() -> WTF.String {
        counterStyleDescriptorQuery(self.m_descriptors, 6)
    }

    @cxx
    @implementation
    public func symbols() -> WTF.String {
        counterStyleDescriptorQuery(self.m_descriptors, 7)
    }

    @cxx
    @implementation
    public func additiveSymbols() -> WTF.String {
        counterStyleDescriptorQuery(self.m_descriptors, 8)
    }
}

// MARK: - CSSCounterStyleRegistry

private func lookupCounterStyle(
    _ registry: borrowing WebCore.CSSCounterStyleRegistry,
    _ name: borrowing WTF.AtomString,
    _ searchAuthorMap: Bool
) -> WebCore.CSSRegisteredCounterStyle {
    if name.isEmpty() {
        return WebCore.cssomDecimalCounterForRegistry(registry).get()
    }
    if searchAuthorMap {
        if let authorCounter = WebCore.cssomRegistryFindCounterStyle(registry, name, false).get() {
            return authorCounter
        }
    }
    if let userAgentCounter = WebCore.cssomRegistryFindCounterStyle(registry, name, true).get() {
        return userAgentCounter
    }
    return WebCore.cssomDecimalCounterForRegistry(registry).get()
}

private func resolveExtendsChain(
    _ registry: borrowing WebCore.CSSCounterStyleRegistry,
    _ counter: WebCore.CSSRegisteredCounterStyle,
    _ countersInChain: inout [WebCore.CSSRegisteredCounterStyle],
    _ searchAuthorMap: Bool
) {
    if !(counter.isExtendsSystem() && counter.isExtendsUnresolved()) {
        return
    }
    if let cycleStart = countersInChain.firstIndex(where: { $0.isSameAs(counter) }) {
        // Chain of references forms a cycle. Only the counter styles that are part of the cycle
        // (from the first occurrence of `counter` onwards) are treated as extending decimal
        // (https://www.w3.org/TR/css-counter-styles-3/#extends-system). Counter styles that merely
        // point into the cycle keep extending their referenced counter.
        let decimal = WebCore.cssomDecimalCounterForRegistry(registry).get()
        for index in cycleStart..<countersInChain.count {
            extendAndResolveCounterStyle(countersInChain[index], decimal)
        }
        return
    }
    countersInChain.append(counter)

    let extendedCounter = lookupCounterStyle(registry, counter.extendsName(), searchAuthorMap)
    if extendedCounter.isExtendsSystem() && extendedCounter.isExtendsUnresolved() {
        resolveExtendsChain(registry, extendedCounter, &countersInChain, searchAuthorMap)
    }

    // Calling resolveExtendsChain for extendedCounter might have already resolved this counter
    // style if a cycle was formed. If it is still unresolved, resolve it here.
    if counter.isExtendsUnresolved() {
        extendAndResolveCounterStyle(counter, extendedCounter)
    }
}

private func isEqualToASCII(_ string: borrowing WTF.String, _ literal: Swift.String) -> Bool {
    let expected = literal.utf8.span
    if Int(string.length()) != expected.count {
        return false
    }
    if string.is8Bit() {
        let actual: Span<WTF.Latin1Character> = string.span8()
        for index in 0..<expected.count {
            if actual[index].value != expected[index] {
                return false
            }
        }
        return true
    }
    let actual: Span<UInt16> = string.checkedSpan16()
    for index in 0..<expected.count {
        if actual[index] != UInt16(expected[index]) {
            return false
        }
    }
    return true
}

/// Resolves fallback and extends references (including cycle detection -> decimal) on `registry`.
/// `registry` is `*this` of `CSSCounterStyleRegistry::resolveReferencesIfNeeded()` (or a stack-local
/// instance in `resolveUserAgentReferences()`), non-copyable and non-sendable, accessed synchronously
/// with no reentrant callbacks.
@_expose(Cxx)
public func cssomResolveCounterStyleReferences(
    _ registry: inout WebCore.CSSCounterStyleRegistry,
    _ isUserAgent: Bool
) {
    let list = WebCore.cssomRegistryCounterStyles(registry, isUserAgent)
    let searchAuthorMap = !isUserAgent
    let count = list.count()
    var index: UInt32 = 0
    while index < count {
        let counter = list.at(index).get()
        index += 1
        if isUserAgent && isEqualToASCII(stringValue(counter.descriptorName), "decimal") {
            // decimal counter has no fallback or extended references because it is the last resource for both cases.
            continue
        }
        if counter.isFallbackUnresolved() {
            let fallback = lookupCounterStyle(registry, counter.descriptorFallbackName, searchAuthorMap)
            counter.setFallbackReference(fallback)
        }
        if counter.isExtendsSystem() && counter.isExtendsUnresolved() {
            var chain: [WebCore.CSSRegisteredCounterStyle] = []
            resolveExtendsChain(registry, counter, &chain, searchAuthorMap)
        }
    }
}

// MARK: - CSSCounterStyleRule

private func appendRuleDescriptor(_ builder: inout CounterStyleStringBuilder, _ prefix: Swift.String, _ value: borrowing WTF.String) {
    if value.isEmpty() {
        return
    }
    builder.append(ascii: prefix)
    builder.append(value)
    builder.append(asciiByte: 0x3B)
}

extension WebCore.CSSCounterStyleRule {
    @cxx
    @implementation
    public override func cssText() -> WTF.String {
        var builder = CounterStyleStringBuilder()
        builder.append(ascii: "@counter-style ")
        builder.append(cssomSwiftSerializeIdentifier(self.name()))
        builder.append(ascii: " {")
        appendRuleDescriptor(&builder, " system: ", self.system())
        appendRuleDescriptor(&builder, " symbols: ", self.symbols())
        appendRuleDescriptor(&builder, " additive-symbols: ", self.additiveSymbols())
        appendRuleDescriptor(&builder, " negative: ", self.negative())
        appendRuleDescriptor(&builder, " prefix: ", self.prefix())
        appendRuleDescriptor(&builder, " suffix: ", self.suffix())
        appendRuleDescriptor(&builder, " pad: ", self.pad())
        appendRuleDescriptor(&builder, " range: ", self.range())
        appendRuleDescriptor(&builder, " fallback: ", self.fallback())
        builder.append(ascii: " }")
        return builder.toString()
    }
}
