// Copyright (C) 2020 Apple Inc. All rights reserved.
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
internal import pal.Core.text.UnencodableHandling

// The decoder and encoder loops behind TextCodecCJK, for the seven encodings of
// https://encoding.spec.whatwg.org/#legacy-multi-byte-chinese-(simplified)-encodings and the sections
// after it. Each encoding's file gives its byte parser and its code point encoder; this file runs them.

// MARK: - Decoding

/// The character of `pointer` in `index`, or nil for a pointer beyond the index or one with no character,
/// which holds 0.
@inline(always)
func cjkIndexEntry<Entry: FixedWidthInteger>(_ index: [Entry], _ pointer: Int) -> Entry? {
    guard index.indices.contains(pointer) else {
        return nil
    }
    let entry = index[pointer]
    return entry == 0 ? nil : entry
}

/// Where a CJK byte parser writes the characters of a step.
protocol CJKDecodeOutput: ~Copyable, ~Escapable {
    mutating func append(codeUnit: UInt16)
}

extension CJKDecodeOutput where Self: ~Copyable, Self: ~Escapable {
    /// Appends `codePoint`, a surrogate pair above U+FFFF, as StringBuilder::append(char32_t) does.
    @inline(always)
    mutating func append(codePoint: UInt32) {
        assert(codePoint <= 0x10FFFF)
        if codePoint <= 0xFFFF {
            append(codeUnit: UInt16(truncatingIfNeeded: codePoint))
            return
        }
        append(codeUnit: UInt16(truncatingIfNeeded: 0xD7C0 &+ (codePoint &>> 10)))
        append(codeUnit: UInt16(truncatingIfNeeded: 0xDC00 | (codePoint & 0x3FF)))
    }

    /// Appends U+FFFD for an error, which `sawError` records.
    @inline(always)
    mutating func appendReplacementCharacter(sawError: inout Bool) {
        sawError = true
        append(codeUnit: 0xFFFD)
    }
}

// The 16-bit pass writes each step's characters as they are parsed.
extension TextCodecWriter: CJKDecodeOutput where Unit == UInt16 {
    @inline(always)
    mutating func append(codeUnit: UInt16) {
        append(codeUnit)
    }
}

/// The characters of one step of the 8-bit pass, held until the step ends: up to eight Latin-1
/// characters, or the knowledge that the step wrote one that is not Latin-1, or more than eight.
private struct CJKLatin1Step: CJKDecodeOutput {
    private var units: UInt64 = 0
    private var count = 0
    private(set) var fits = true

    @inline(always)
    mutating func append(codeUnit: UInt16) {
        guard codeUnit <= 0xFF, count < 8 else {
            fits = false
            return
        }
        units |= UInt64(codeUnit) &<< UInt64(count &* 8)
        count &+= 1
    }

    @inline(always)
    func write(into characters: inout TextCodecWriter<UInt8>) {
        var index = 0
        while index < count {
            characters.append(UInt8(truncatingIfNeeded: units &>> UInt64(index &* 8)))
            index &+= 1
        }
    }
}

extension PAL.TextCodecDecoderState {
    /// The byte a parse gave back, for the caller to parse next.
    ///
    /// Setting nil clears it.
    var prepended: UInt8? {
        @inline(always)
        get { Optional(fromCxx: prependedByte) }
        @inline(always)
        set { prependedByte = .init(optional: newValue) }
    }

    /// The second byte an ISO-2022-JP parse gave back, parsed after `prepended`.
    var secondPrepended: UInt8? {
        @inline(always)
        get { Optional(fromCxx: iso2022JPSecondPrependedByte) }
        @inline(always)
        set { iso2022JPSecondPrependedByte = .init(optional: newValue) }
    }

    /// `prepended`, which it clears.
    @inline(always)
    mutating func takePrepended() -> UInt8? {
        defer { prepended = nil }
        return prepended
    }

    /// `secondPrepended`, which it clears.
    @inline(always)
    mutating func takeSecondPrepended() -> UInt8? {
        defer { secondPrepended = nil }
        return secondPrepended
    }
}

/// What a byte parse did: it wrote what the byte decodes to, or the byte is an error, for which the caller writes
/// U+FFFD.
enum CJKParseResult {
    case decoded
    case error
}

/// One CJK encoding's decoder: its byte parser, which `CJKDecoder` runs.
///
/// The defaults are for an encoding that keeps its first byte in `state.lead`.
protocol CJKByteParser {
    /// Whether a parse can give back a second byte, in `state.secondPrepended`.
    static var hasSecondPrependedByte: Bool { get }

    /// Parses `byte` from `state`, writing what it decodes into `output`. A parse that gives a byte back holds it in
    /// `state.prepended`, for the caller to parse next. An error a parse writes U+FFFD for itself
    /// goes through `output.appendReplacementCharacter(sawError:)`.
    static func parse<Output: CJKDecodeOutput & ~Copyable & ~Escapable>(
        _ byte: UInt8,
        _ state: inout PAL.TextCodecDecoderState,
        into output: inout Output,
        sawError: inout Bool
    ) -> CJKParseResult

    /// Parses `byte` as itself, leaving `state` as its parse would, if it decodes from `state` to itself and
    /// nothing else. Returns whether it did.
    static func parseIfDecodesAsItself(_ byte: UInt8, _ state: inout PAL.TextCodecDecoderState) -> Bool

    /// Parses the 16 bytes of `block` as themselves, leaving `state` as their parses would, if they decode
    /// from `state` to themselves and nothing else. Returns whether it did.
    static func parseIfDecodesAsItself(_ block: SIMD16<UInt8>, _ state: inout PAL.TextCodecDecoderState) -> Bool

    /// What a stopOnError return clears, after the error of a byte, or of a byte a parse gave back.
    static func stop(_ state: inout PAL.TextCodecDecoderState, afterPrependedByte: Bool)

    /// The end of a call: with `flush`, what the decoder writes and resets after the last byte. `stopped`
    /// is whether the call ended on a stopOnError return.
    static func finish<Output: CJKDecodeOutput & ~Copyable & ~Escapable>(
        _ state: inout PAL.TextCodecDecoderState,
        into output: inout Output,
        sawError: inout Bool,
        flush: Bool,
        stopOnError: Bool,
        stopped: Bool
    )
}

extension CJKByteParser {
    static var hasSecondPrependedByte: Bool { false }

    @inline(always)
    static func parseIfDecodesAsItself(_ byte: UInt8, _ state: inout PAL.TextCodecDecoderState) -> Bool {
        byte < 0x80 && state.lead == 0
    }

    @inline(always)
    static func parseIfDecodesAsItself(_ block: SIMD16<UInt8>, _ state: inout PAL.TextCodecDecoderState) -> Bool {
        state.lead == 0 && block.isASCII
    }

    @inline(always)
    static func stop(_ state: inout PAL.TextCodecDecoderState, afterPrependedByte: Bool) {
        state.lead = 0
        if !afterPrependedByte {
            state.prepended = nil
        }
    }

    @inline(always)
    static func finish<Output: CJKDecodeOutput & ~Copyable & ~Escapable>(
        _ state: inout PAL.TextCodecDecoderState,
        into output: inout Output,
        sawError: inout Bool,
        flush: Bool,
        stopOnError: Bool,
        stopped: Bool
    ) {
        if flush && !stopped && state.lead != 0 {
            state.lead = 0
            output.appendReplacementCharacter(sawError: &sawError)
        }
    }
}

/// Runs a CJK encoding's byte parser over a call's bytes: each byte, then the bytes its parse gave
/// back, with U+FFFD for each error.
///
/// The 16-bit pass writes as it parses. The 8-bit pass decodes in steps of one byte and the bytes its
/// parse gives back, and writes a step only if all its characters are Latin-1; otherwise it returns the
/// state before the step, for the 16-bit pass to continue from. Both ignore the caller's sawError.
enum CJKDecoder<Parser: CJKByteParser> {
    /// Parses the bytes the last parse gave back, and returns whether the call stops on an error.
    @inline(always)
    private static func parsePrependedBytes<Output: CJKDecodeOutput & ~Copyable & ~Escapable>(
        _ state: inout PAL.TextCodecDecoderState,
        into output: inout Output,
        sawError: inout Bool,
        stopOnError: Bool
    ) -> Bool {
        if let byte = state.takePrepended() {
            if Parser.parse(byte, &state, into: &output, sawError: &sawError) == .error {
                output.appendReplacementCharacter(sawError: &sawError)
                if stopOnError {
                    Parser.stop(&state, afterPrependedByte: true)
                    return true
                }
            }
        }
        if Parser.hasSecondPrependedByte, let byte = state.takeSecondPrepended() {
            if Parser.parse(byte, &state, into: &output, sawError: &sawError) == .error {
                output.appendReplacementCharacter(sawError: &sawError)
                if stopOnError {
                    Parser.stop(&state, afterPrependedByte: true)
                    return true
                }
            }
        }
        return false
    }

    /// Decodes `bytes` into Latin-1 characters in `characters` while every step's characters are
    /// Latin-1.
    static func decode(
        _ state: PAL.TextCodecDecoderState,
        _ bytes: Span<UInt8>,
        into characters: inout TextCodecWriter<UInt8>,
        flush: Bool,
        stopOnError: Bool
    ) -> TextCodecDecodeOutcome {
        var state = state
        var index = 0
        let blocks = bytes.bytes

        // The bytes the last call gave back are a step of their own, before the first byte.
        do {
            let before = state
            var step = CJKLatin1Step()
            var sawError = false
            _ = parsePrependedBytes(&state, into: &step, sawError: &sawError, stopOnError: stopOnError)
            guard step.fits else {
                return TextCodecDecodeOutcome(state: before, bytesRead: 0, sawError: false, needsUpconvert: true)
            }
            assert(!sawError)
            step.write(into: &characters)
        }

        while index < bytes.count {
            let byte = bytes[index]
            if Parser.parseIfDecodesAsItself(byte, &state) {
                characters.append(byte)
                index &+= 1
                while bytes.count &- index >= 16 {
                    let block = blocks.load(fromByteOffset: index, as: SIMD16<UInt8>.self)
                    guard Parser.parseIfDecodesAsItself(block, &state) else {
                        break
                    }
                    characters.append(block)
                    index &+= 16
                }
                continue
            }

            let before = state
            var step = CJKLatin1Step()
            var sawError = false
            if Parser.parse(byte, &state, into: &step, sawError: &sawError) == .error {
                step.appendReplacementCharacter(sawError: &sawError)
            }
            _ = parsePrependedBytes(&state, into: &step, sawError: &sawError, stopOnError: stopOnError)
            guard step.fits else {
                return TextCodecDecodeOutcome(state: before, bytesRead: index, sawError: false, needsUpconvert: true)
            }
            assert(!sawError)
            step.write(into: &characters)
            index &+= 1
        }

        let before = state
        var step = CJKLatin1Step()
        var sawError = false
        Parser.finish(&state, into: &step, sawError: &sawError, flush: flush, stopOnError: stopOnError, stopped: false)
        guard step.fits else {
            return TextCodecDecodeOutcome(state: before, bytesRead: index, sawError: false, needsUpconvert: true)
        }
        assert(!sawError)
        step.write(into: &characters)
        return TextCodecDecodeOutcome(state: state, bytesRead: index, sawError: false, needsUpconvert: false)
    }

    /// Decodes `bytes` into `characters`, after the characters they already hold.
    ///
    /// The decode writes through a run over the units left, whose count the optimizer keeps in a register, and
    /// `characters` counts the run's units once, when it ends.
    static func decode(
        _ state: PAL.TextCodecDecoderState,
        _ bytes: Span<UInt8>,
        into characters: inout TextCodecWriter<UInt16>,
        flush: Bool,
        stopOnError: Bool
    ) -> TextCodecDecodeOutcome {
        characters.appendRun(length: characters.capacity &- characters.count) { run in
            decodeRun(state, bytes, into: &run, flush: flush, stopOnError: stopOnError)
        }
    }

    /// The body of `decode`, over the run `characters` writes through.
    @inline(always)
    private static func decodeRun(
        _ state: PAL.TextCodecDecoderState,
        _ bytes: Span<UInt8>,
        into characters: inout TextCodecWriter<UInt16>,
        flush: Bool,
        stopOnError: Bool
    ) -> TextCodecDecodeOutcome {
        var state = state
        var index = 0
        var sawError = false
        var stopped = false
        let blocks = bytes.bytes

        parse: do {
            if parsePrependedBytes(&state, into: &characters, sawError: &sawError, stopOnError: stopOnError) {
                stopped = true
                break parse
            }
            while index < bytes.count {
                let byte = bytes[index]
                index &+= 1
                if Parser.parseIfDecodesAsItself(byte, &state) {
                    characters.append(UInt16(byte))
                    while bytes.count &- index >= 16 {
                        let block = blocks.load(fromByteOffset: index, as: SIMD16<UInt8>.self)
                        guard Parser.parseIfDecodesAsItself(block, &state) else {
                            break
                        }
                        characters.append(block)
                        index &+= 16
                    }
                    // The bytes before the one that stops the 16-byte steps (or the last 15) decode as themselves one at a
                    // time here: a decoder with escape states (SO, SI, ESC) also ends its 16-byte steps at those bytes.
                    while index < bytes.count {
                        let next = bytes[index]
                        guard Parser.parseIfDecodesAsItself(next, &state) else {
                            break
                        }
                        characters.append(UInt16(next))
                        index &+= 1
                    }
                    continue
                }

                if Parser.parse(byte, &state, into: &characters, sawError: &sawError) == .error {
                    characters.appendReplacementCharacter(sawError: &sawError)
                    if stopOnError {
                        Parser.stop(&state, afterPrependedByte: false)
                        stopped = true
                        break parse
                    }
                }
                if parsePrependedBytes(&state, into: &characters, sawError: &sawError, stopOnError: stopOnError) {
                    stopped = true
                    break parse
                }
            }
        }

        Parser.finish(&state, into: &characters, sawError: &sawError, flush: flush, stopOnError: stopOnError, stopped: stopped)
        return TextCodecDecodeOutcome(state: state, bytesRead: index, sawError: sawError, needsUpconvert: false)
    }
}

/// Decodes `bytes` into `characters` for the CJK encoding `encoding`, as `CJKDecoder` does.
func textCodecDecodeCJK<Unit: TextCodecCharacterUnit>(
    _ encoding: PAL.TextCodecCJKEncoding,
    _ state: PAL.TextCodecDecoderState,
    _ bytes: Span<UInt8>,
    into characters: inout TextCodecWriter<Unit>,
    flush: Bool,
    stopOnError: Bool
) -> TextCodecDecodeOutcome {
    switch encoding {
    case .EUC_JP:
        Unit.decodeCJK(EUCJPDecoder.self, state, bytes, into: &characters, flush: flush, stopOnError: stopOnError)
    case .ISO2022JP:
        Unit.decodeCJK(ISO2022JPDecoder.self, state, bytes, into: &characters, flush: flush, stopOnError: stopOnError)
    case .Shift_JIS:
        Unit.decodeCJK(ShiftJISDecoder.self, state, bytes, into: &characters, flush: flush, stopOnError: stopOnError)
    case .EUC_KR:
        Unit.decodeCJK(EUCKRDecoder.self, state, bytes, into: &characters, flush: flush, stopOnError: stopOnError)
    case .Big5:
        Unit.decodeCJK(Big5Decoder.self, state, bytes, into: &characters, flush: flush, stopOnError: stopOnError)
    case .GBK, .GB18030:
        Unit.decodeCJK(GB18030Decoder.self, state, bytes, into: &characters, flush: flush, stopOnError: stopOnError)
    default:
        // Swift imports TextCodecCJKEncoding as an open enumeration.
        preconditionFailure("not a CJK encoding")
    }
}

// MARK: - Encoding

/// One CJK encoding's encoder, which `CJKEncoder` runs over a string's code points.
protocol CJKCodePointEncoder {
    /// Writes the bytes of `codePoint`, a lone surrogate among them, and a code point the encoding
    /// cannot encode through `sink.appendUnencodableEntity`.
    mutating func encode<Sink: TextCodecByteSink & ~Copyable & ~Escapable>(
        _ codePoint: UInt32,
        into sink: inout Sink,
        _ handling: PAL.UnencodableHandling
    )

    /// Whether 16 ASCII characters `block` encode as their own bytes, leaving the encoder as it is.
    func encodesAsItself(_ block: SIMD16<UInt8>) -> Bool

    /// Writes what the encoding writes after the last code point.
    mutating func finish<Sink: TextCodecByteSink & ~Copyable & ~Escapable>(into sink: inout Sink)
}

extension CJKCodePointEncoder {
    @inline(always)
    func encodesAsItself(_ block: SIMD16<UInt8>) -> Bool {
        true
    }

    @inline(always)
    mutating func finish<Sink: TextCodecByteSink & ~Copyable & ~Escapable>(into sink: inout Sink) {
    }
}

/// Some bytes of a CJK encoder's pass.
private struct CJKEncodedChunk {
    static let capacity = 256

    var bytes = InlineArray<256, UInt8>(repeating: 0)
    var count = 0
}

/// The bytes of a CJK encoder's pass, which its maker then copies into the bytes it returns.
///
/// It writes into a chunk and sets the chunk aside when it may not have room for the next code point, so a
/// byte costs a bounds check, and the array's uniqueness test and capacity check come once for each chunk.
private struct CJKEncodedBuffer: TextCodecByteSink {
    /// More than the most bytes an encoder writes for one code point: the 3 bytes of an ISO-2022-JP escape
    /// sequence and then an entity for a URL, `%26%23`, 7 digits and `%3B`, are 19.
    private static let mostBytesPerCodePoint = 32

    private var current = CJKEncodedChunk()
    private var full: [CJKEncodedChunk] = []
    private var fullCount = 0

    init(reservingCapacity capacity: Int) {
        full.reserveCapacity(capacity / (CJKEncodedChunk.capacity - Self.mostBytesPerCodePoint) &+ 2)
    }

    /// The chunks of the pass, and the number of bytes in them.
    consuming func finished() -> (chunks: [CJKEncodedChunk], count: Int) {
        full.append(current)
        return (full, fullCount &+ current.count)
    }

    /// Makes room in the current chunk for one code point.
    @inline(always)
    mutating func makeRoomForCodePoint() {
        if current.count > CJKEncodedChunk.capacity &- Self.mostBytesPerCodePoint {
            setCurrentAside()
        }
    }

    @inline(never)
    private mutating func setCurrentAside() {
        full.append(current)
        fullCount &+= current.count
        current.count = 0
    }

    @inline(always)
    mutating func append(_ byte: UInt8) {
        current.bytes[current.count] = byte
        current.count &+= 1
    }

    @inline(always)
    mutating func append(_ block: SIMD16<UInt8>) {
        var span = current.bytes.mutableSpan
        var bytes = span.mutableBytes
        bytes.storeBytes(of: block, toByteOffset: current.count, as: SIMD16<UInt8>.self)
        current.count &+= 16
    }
}

/// Writes the bytes of a CJK encoder's pass into a sink, 16 at a time.
private struct CJKEncodedCopy: TextCodecEncoder {
    let chunks: [CJKEncodedChunk]

    func encode<Sink: TextCodecByteSink & ~Copyable & ~Escapable>(into sink: inout Sink) {
        for chunk in chunks {
            let span = chunk.bytes.span
            let blocks = span.bytes
            var index = 0
            while chunk.count &- index >= 16 {
                sink.append(blocks.load(fromByteOffset: index, as: SIMD16<UInt8>.self))
                index &+= 16
            }
            while index < chunk.count {
                sink.append(span[index])
                index &+= 1
            }
        }
    }
}

/// Runs a CJK encoding's encoder over a string's code points: a lone surrogate is a code point of its
/// own.
///
/// It encodes in one pass into an array, which it then copies into a Vector of its size.
enum CJKEncoder<Encoder: CJKCodePointEncoder> {
    static func encode<Unit: TextCodecCharacterUnit, Maker: TextCodecBytesMaker>(
        _ encoder: Encoder,
        _ characters: Span<Unit>,
        _ handling: PAL.UnencodableHandling,
        _ maker: Maker
    ) -> Maker.Bytes {
        var encoder = encoder
        var buffer = CJKEncodedBuffer(reservingCapacity: characters.count)
        var index = 0
        while index < characters.count {
            if characters.count &- index >= 16, let block = Unit.asciiBlock(characters, at: index), encoder.encodesAsItself(block) {
                buffer.makeRoomForCodePoint()
                buffer.append(block)
                index &+= 16
                continue
            }

            let codePoint = textCodecCodePoint(in: characters, at: &index)
            buffer.makeRoomForCodePoint()
            encoder.encode(codePoint, into: &buffer, handling)
        }
        buffer.makeRoomForCodePoint()
        encoder.finish(into: &buffer)
        let (chunks, count) = buffer.finished()
        return maker.bytes(count: count, CJKEncodedCopy(chunks: chunks))
    }
}

/// Encodes `characters` for the CJK encoding `encoding`, as `CJKEncoder` does.
func textCodecEncodeCJK<Unit: TextCodecCharacterUnit, Maker: TextCodecBytesMaker>(
    _ encoding: PAL.TextCodecCJKEncoding,
    _ characters: Span<Unit>,
    _ handling: PAL.UnencodableHandling,
    _ maker: Maker
) -> Maker.Bytes {
    switch encoding {
    case .EUC_JP:
        CJKEncoder.encode(EUCJPEncoder(), characters, handling, maker)
    case .ISO2022JP:
        CJKEncoder.encode(ISO2022JPEncoder(), characters, handling, maker)
    case .Shift_JIS:
        CJKEncoder.encode(ShiftJISEncoder(), characters, handling, maker)
    case .EUC_KR:
        CJKEncoder.encode(EUCKREncoder(), characters, handling, maker)
    case .Big5:
        CJKEncoder.encode(Big5Encoder(), characters, handling, maker)
    case .GBK:
        CJKEncoder.encode(GBKEncoder(), characters, handling, maker)
    case .GB18030:
        CJKEncoder.encode(GB18030Encoder(), characters, handling, maker)
    default:
        // Swift imports TextCodecCJKEncoding as an open enumeration.
        preconditionFailure("not a CJK encoding")
    }
}

extension UInt8 {
    static func decodeCJK<Parser: CJKByteParser>(
        _ parser: Parser.Type,
        _ state: PAL.TextCodecDecoderState,
        _ bytes: Span<UInt8>,
        into characters: inout TextCodecWriter<Self>,
        flush: Bool,
        stopOnError: Bool
    ) -> TextCodecDecodeOutcome {
        CJKDecoder<Parser>.decode(state, bytes, into: &characters, flush: flush, stopOnError: stopOnError)
    }
}

extension UInt16 {
    static func decodeCJK<Parser: CJKByteParser>(
        _ parser: Parser.Type,
        _ state: PAL.TextCodecDecoderState,
        _ bytes: Span<UInt8>,
        into characters: inout TextCodecWriter<Self>,
        flush: Bool,
        stopOnError: Bool
    ) -> TextCodecDecodeOutcome {
        CJKDecoder<Parser>.decode(state, bytes, into: &characters, flush: flush, stopOnError: stopOnError)
    }
}
