// Copyright (C) 2004-2020 Apple Inc. All rights reserved.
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

private import Cxx
private import CxxStdlib
internal import pal.Core.text.TextCodecBoundaryTypes

// MARK: - Decoding

/// The UTF-16 decoder's state between calls, and its one step.
///
/// https://encoding.spec.whatwg.org/#shared-utf-16-decoder
private struct TextCodecUTF16Decoder {
    private static let byteOrderMark: UInt16 = 0xFEFF
    private static let replacementCharacter: UInt16 = 0xFFFD

    let isLittleEndian: Bool
    var leadByte: UInt8?
    var leadSurrogate: UInt16?
    var shouldStripByteOrderMark: Bool
    var sawError = false

    init(isLittleEndian: Bool, state: PAL.TextCodecDecoderState) {
        self.isLittleEndian = isLittleEndian
        leadByte = Optional(fromCxx: state.leadByte)
        leadSurrogate = Optional(fromCxx: state.leadSurrogate)
        shouldStripByteOrderMark = state.shouldStripByteOrderMark
    }

    /// `state` with this decoder's fields in place of its own.
    func state(replacingFieldsOf state: PAL.TextCodecDecoderState) -> PAL.TextCodecDecoderState {
        var result = state
        result.leadByte = .init(optional: leadByte)
        result.leadSurrogate = .init(optional: leadSurrogate)
        result.shouldStripByteOrderMark = shouldStripByteOrderMark
        return result
    }

    private static func isLeadSurrogate(_ codeUnit: UInt16) -> Bool {
        codeUnit & 0xFC00 == 0xD800
    }

    private static func isTrailSurrogate(_ codeUnit: UInt16) -> Bool {
        codeUnit & 0xFC00 == 0xDC00
    }

    /// Decodes one code unit into `characters`, or changes nothing and returns false when `Unit` is 8
    /// bits wide and a character it would write is not Latin-1.
    @inline(always)
    private mutating func process<Unit: TextCodecCharacterUnit>(_ codeUnit: UInt16, into characters: inout TextCodecWriter<Unit>) -> Bool {
        if shouldStripByteOrderMark && codeUnit == Self.byteOrderMark {
            shouldStripByteOrderMark = false
            return true
        }
        let needsWideCharacters = leadSurrogate != nil || (codeUnit > 0xFF && !Self.isLeadSurrogate(codeUnit))
        if needsWideCharacters && Unit.bitWidth == 8 {
            return false
        }
        shouldStripByteOrderMark = false
        if let lead = leadSurrogate {
            leadSurrogate = nil
            if Self.isTrailSurrogate(codeUnit) {
                characters.append(Unit(truncatingIfNeeded: lead))
                characters.append(Unit(truncatingIfNeeded: codeUnit))
                return true
            }
            sawError = true
            characters.append(Unit(truncatingIfNeeded: Self.replacementCharacter))
        }
        if Self.isLeadSurrogate(codeUnit) {
            leadSurrogate = codeUnit
            return true
        }
        if Self.isTrailSurrogate(codeUnit) {
            sawError = true
            characters.append(Unit(truncatingIfNeeded: Self.replacementCharacter))
            return true
        }
        characters.append(Unit(truncatingIfNeeded: codeUnit))
        return true
    }

    @inline(always)
    private mutating func process<Unit: TextCodecCharacterUnit>(
        _ first: UInt8,
        _ second: UInt8,
        into characters: inout TextCodecWriter<Unit>
    ) -> Bool {
        let codeUnit =
            isLittleEndian
            ? UInt16(first) | UInt16(second) << 8
            : UInt16(first) << 8 | UInt16(second)
        return process(codeUnit, into: &characters)
    }

    /// Decodes `bytes`, and the end of the input when `flush`.
    ///
    /// Returns how many bytes it read, which is fewer than `bytes.count` only when it stopped at a
    /// character that is not Latin-1: the state is then as it was before that code unit.
    mutating func decode<Unit: TextCodecCharacterUnit>(
        _ bytes: Span<UInt8>,
        into characters: inout TextCodecWriter<Unit>,
        flush: Bool
    ) -> (bytesRead: Int, needsUpconvert: Bool) {
        var index = 0
        if !bytes.isEmpty {
            if let leadByte {
                guard process(leadByte, bytes[0], into: &characters) else {
                    return (0, true)
                }
                self.leadByte = nil
                index = 1
            }
            let lengthMinusOne = bytes.count - 1
            while index < lengthMinusOne {
                guard process(bytes[index], bytes[index &+ 1], into: &characters) else {
                    return (index, true)
                }
                index &+= 2
            }
            if index == lengthMinusOne {
                leadByte = bytes[index]
                index &+= 1
            }
        }

        if flush {
            if leadByte != nil || leadSurrogate != nil {
                if Unit.bitWidth == 8 {
                    return (index, true)
                }
                leadByte = nil
                leadSurrogate = nil
                sawError = true
                characters.append(Unit(truncatingIfNeeded: Self.replacementCharacter))
            }
            shouldStripByteOrderMark = false
        }
        return (index, false)
    }
}

/// Decodes `bytes` as UTF-16, little or big endian, continuing from `state`.
func textCodecDecodeUTF16<Unit: TextCodecCharacterUnit>(
    isLittleEndian: Bool,
    _ state: PAL.TextCodecDecoderState,
    _ bytes: Span<UInt8>,
    _ characters: inout TextCodecWriter<Unit>,
    flush: Bool
) -> TextCodecDecodeOutcome {
    var decoder = TextCodecUTF16Decoder(isLittleEndian: isLittleEndian, state: state)
    let (bytesRead, needsUpconvert) = decoder.decode(bytes, into: &characters, flush: flush)
    return TextCodecDecodeOutcome(
        state: decoder.state(replacingFieldsOf: state),
        bytesRead: bytesRead,
        sawError: decoder.sawError,
        needsUpconvert: needsUpconvert
    )
}

// MARK: - Encoding

/// Writes each code unit as two bytes, lone surrogates included, and each 8-bit character with a zero
/// high byte.
private struct TextCodecUTF16Encoder<Unit: TextCodecCharacterUnit>: TextCodecEncoder, ~Escapable {
    let characters: Span<Unit>
    let isLittleEndian: Bool

    @_lifetime(copy characters)
    init(_ characters: Span<Unit>, isLittleEndian: Bool) {
        self.characters = characters
        self.isLittleEndian = isLittleEndian
    }

    func encode<Sink: TextCodecByteSink & ~Copyable & ~Escapable>(into sink: inout Sink) {
        if isLittleEndian {
            for index in characters.indices {
                let character = UInt16(truncatingIfNeeded: characters[index])
                sink.append(UInt8(truncatingIfNeeded: character))
                sink.append(UInt8(truncatingIfNeeded: character >> 8))
            }
        } else {
            for index in characters.indices {
                let character = UInt16(truncatingIfNeeded: characters[index])
                sink.append(UInt8(truncatingIfNeeded: character >> 8))
                sink.append(UInt8(truncatingIfNeeded: character))
            }
        }
    }
}

/// Encodes `characters` as UTF-16, little or big endian, into bytes `maker` makes: two bytes each.
func textCodecEncodeUTF16<Unit: TextCodecCharacterUnit, Maker: TextCodecBytesMaker>(
    isLittleEndian: Bool,
    _ characters: Span<Unit>,
    _ maker: Maker
) -> Maker.Bytes {
    maker.bytes(count: characters.count * 2, TextCodecUTF16Encoder(characters, isLittleEndian: isLittleEndian))
}
