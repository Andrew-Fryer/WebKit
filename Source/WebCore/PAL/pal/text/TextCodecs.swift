// Copyright (C) 2004-2017 Apple Inc. All rights reserved.
// Copyright (C) 2006 Alexey Proskuryakov <ap@nypop.com>
// Copyright (C) 2011 Apple Inc. All rights reserved.
// Copyright (C) 2011 Nokia Corporation and/or its subsidiary(-ies).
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

// The safe Span overloads Swift synthesizes for WTF::Vector's span accessors call Cxx's
// MutableSpan(_unsafeCxxSpan:). Xcode builds don't find it unless this file imports Cxx.
private import Cxx
private import CxxStdlib
public import pal.Core.text.TextCodecBoundaryTypes
public import pal.Core.text.TextCodecUTF8DecoderTypes
public import pal.Core.text.UnencodableHandling

// The decoders and encoders behind the C++ text codecs other than UTF-8 and ICU. Each entry point
// decodes one byte sequence, continuing from the codec's decoding state, or encodes one string, for
// the codec its TextCodecID names; the UTF-16 codec's entry points fill the Vector it makes.

extension CxxOptional {
    /// A C++ optional holding `value`, or an empty one when `value` is nil.
    init(optional value: Wrapped?) {
        if let value {
            self.init(value)
        } else {
            self.init()
        }
    }
}

// MARK: - Writing

/// Writes code units, front to back, into storage it does not own. Its appends are its only writes, each stores at
/// `count` and counts no more units than it stored, and nothing reads the storage through it, so its first `count` units
/// are exactly the ones it holds from before and the ones appended.
struct TextCodecWriter<Unit: BitwiseCopyable>: ~Copyable, ~Escapable {
    private var units: MutableSpan<Unit>
    private(set) var count: Int

    /// A writer into `units`, whose first `count` units are already written: a decode destination, or
    /// a Vector the UTF-16 codec makes.
    ///
    /// Only this file makes one: the entry points, and `appendRun` over the unwritten units. So a
    /// decoder receives its writer and never makes one over storage it did not initialize.
    @_lifetime(copy units)
    fileprivate init(_ units: consuming MutableSpan<Unit>, count: Int = 0) {
        precondition(count >= 0 && count <= units.count)
        self.units = units
        self.count = count
    }

    /// How many units the storage holds, written or not.
    var capacity: Int { units.count }

    @inline(always)
    mutating func append(_ unit: Unit) {
        units[count] = unit
        count &+= 1
    }

    /// Calls `body` with a writer of the next `length` units, which starts empty, and holds after
    /// them the units it appended: a loop of at most `length` appends checks the capacity once,
    /// here, and can use the run's count as its index.
    @inline(always)
    mutating func appendRun<Result>(
        length: Int,
        _ body: (inout TextCodecWriter<Unit>) -> Result
    ) -> Result {
        let result: Result
        let appended: Int
        do {
            // A wrapped sum is below `count`, so the range traps on it; unchecked, it lets the
            // optimizer see that the run holds `length` units.
            var run = TextCodecWriter(units._mutatingExtracting(count..<(count &+ length)))
            result = body(&run)
            appended = run.count
        }
        count &+= appended
        return result
    }
}

// Stores `block` whole after the units written, and counts its first `appended` units.
//
// For a decoder that stores a block of characters before it knows how many of them are valid: the count comes from
// the store, which traps unless the whole block fits, and `appended` traps unless it is at most the block's units.
// So the first `count` units are always written, and no decoder reads them back or claims more than it stored. The
// units of `block` after the counted ones are overwritten by the next append, or lie past the end of what the
// writer holds.
//
// One overload for each type of block the decoders store, in an extension for each unit type: the byte store counts as
// unsafe for a generic unit or a generic block. A block of several vectors is stored by one store each, after one check
// that all of them fit.
extension TextCodecWriter where Unit == UInt8 {
    @inline(always)
    mutating func append(_ block: UInt64, count appended: Int) {
        precondition(appended >= 0 && appended <= 8)
        precondition(count &+ 8 <= units.count)
        var bytes = units.mutableBytes
        bytes.storeBytes(of: block, toByteOffset: count, as: UInt64.self)
        count &+= appended
    }

    @inline(always)
    mutating func append(_ block: SIMD8<UInt8>, count appended: Int) {
        precondition(appended >= 0 && appended <= 8)
        precondition(count &+ 8 <= units.count)
        var bytes = units.mutableBytes
        bytes.storeBytes(of: block, toByteOffset: count, as: SIMD8<UInt8>.self)
        count &+= appended
    }

    @inline(always)
    mutating func append(_ block: (UInt64, UInt64), count appended: Int) {
        precondition(appended >= 0 && appended <= 16)
        precondition(count &+ 16 <= units.count)
        var bytes = units.mutableBytes
        bytes.storeBytes(of: block.0, toByteOffset: count, as: UInt64.self)
        bytes.storeBytes(of: block.1, toByteOffset: count &+ 8, as: UInt64.self)
        count &+= appended
    }

    @inline(always)
    mutating func append(_ block: (SIMD16<UInt8>, SIMD16<UInt8>), count appended: Int) {
        precondition(appended >= 0 && appended <= 32)
        precondition(count &+ 32 <= units.count)
        var bytes = units.mutableBytes
        bytes.storeBytes(of: block.0, toByteOffset: count, as: SIMD16<UInt8>.self)
        bytes.storeBytes(of: block.1, toByteOffset: count &+ 16, as: SIMD16<UInt8>.self)
        count &+= appended
    }

    @inline(always)
    mutating func append(_ block: (SIMD16<UInt8>, SIMD16<UInt8>, SIMD16<UInt8>, SIMD16<UInt8>), count appended: Int) {
        precondition(appended >= 0 && appended <= 64)
        precondition(count &+ 64 <= units.count)
        var bytes = units.mutableBytes
        bytes.storeBytes(of: block.0, toByteOffset: count, as: SIMD16<UInt8>.self)
        bytes.storeBytes(of: block.1, toByteOffset: count &+ 16, as: SIMD16<UInt8>.self)
        bytes.storeBytes(of: block.2, toByteOffset: count &+ 32, as: SIMD16<UInt8>.self)
        bytes.storeBytes(of: block.3, toByteOffset: count &+ 48, as: SIMD16<UInt8>.self)
        count &+= appended
    }
}

extension TextCodecWriter where Unit == UInt16 {
    @inline(always)
    mutating func append(_ block: (UInt16, UInt16), count appended: Int) {
        precondition(appended >= 0 && appended <= 2)
        precondition(count >= 0 && count <= units.count &- 2)
        var bytes = units.mutableBytes
        bytes.storeBytes(of: block.0, toByteOffset: count &* 2, as: UInt16.self)
        bytes.storeBytes(of: block.1, toByteOffset: count &* 2 &+ 2, as: UInt16.self)
        count &+= appended
    }

    @inline(always)
    mutating func append(_ block: SIMD4<UInt16>, count appended: Int) {
        precondition(appended >= 0 && appended <= 4)
        precondition(count >= 0 && count <= units.count &- 4)
        var bytes = units.mutableBytes
        bytes.storeBytes(of: block, toByteOffset: count &* 2, as: SIMD4<UInt16>.self)
        count &+= appended
    }

    @inline(always)
    mutating func append(_ block: SIMD8<UInt16>, count appended: Int) {
        precondition(appended >= 0 && appended <= 8)
        precondition(count >= 0 && count <= units.count &- 8)
        var bytes = units.mutableBytes
        bytes.storeBytes(of: block, toByteOffset: count &* 2, as: SIMD8<UInt16>.self)
        count &+= appended
    }

    @inline(always)
    mutating func append(_ block: (SIMD8<UInt16>, SIMD8<UInt16>), count appended: Int) {
        precondition(appended >= 0 && appended <= 16)
        precondition(count >= 0 && count <= units.count &- 16)
        var bytes = units.mutableBytes
        bytes.storeBytes(of: block.0, toByteOffset: count &* 2, as: SIMD8<UInt16>.self)
        bytes.storeBytes(of: block.1, toByteOffset: count &* 2 &+ 16, as: SIMD8<UInt16>.self)
        count &+= appended
    }

    @inline(always)
    mutating func append(_ block: (SIMD8<UInt16>, SIMD8<UInt16>, SIMD8<UInt16>, SIMD8<UInt16>), count appended: Int) {
        precondition(appended >= 0 && appended <= 32)
        precondition(count >= 0 && count <= units.count &- 32)
        var bytes = units.mutableBytes
        bytes.storeBytes(of: block.0, toByteOffset: count &* 2, as: SIMD8<UInt16>.self)
        bytes.storeBytes(of: block.1, toByteOffset: count &* 2 &+ 16, as: SIMD8<UInt16>.self)
        bytes.storeBytes(of: block.2, toByteOffset: count &* 2 &+ 32, as: SIMD8<UInt16>.self)
        bytes.storeBytes(of: block.3, toByteOffset: count &* 2 &+ 48, as: SIMD8<UInt16>.self)
        count &+= appended
    }
}

extension TextCodecWriter {
    /// Takes back the last `removed` units written: they are no longer counted.
    @inline(always)
    mutating func removeLast(_ removed: Int) {
        precondition(removed >= 0 && removed <= count)
        count &-= removed
    }
}

extension TextCodecWriter where Unit == UInt8 {
    /// A writer into all of `vector`, which it holds until it ends.
    ///
    /// It may end before it fills `vector`: the maker of the Vector checks that. Only `textCodecVector` makes one.
    @_lifetime(&vector)
    fileprivate init(_ vector: inout WTF.VectorUInt8) {
        units = vector.mutableSpan()
        count = 0
    }
}

extension TextCodecWriter where Unit: TextCodecCharacterUnit {
    /// Appends 16 Latin-1 characters, widened for 16-bit units.
    @inline(always)
    mutating func append(_ block: SIMD16<UInt8>) {
        Unit.store(block, into: &units, at: count)
        count &+= 16
    }

    /// Appends 32 Latin-1 characters, widened for 16-bit units.
    @inline(always)
    mutating func append(_ block: SIMD32<UInt8>) {
        Unit.store(block, into: &units, at: count)
        count &+= 32
    }
}

// MARK: - Character units

/// The units of the characters a decoder writes and an encoder reads: bytes and UTF-16 code units.
protocol TextCodecCharacterUnit: FixedWidthInteger, UnsignedInteger, BitwiseCopyable {
    /// The 16 units at `index`, as bytes, if they are all ASCII.
    static func asciiBlock(_ characters: Span<Self>, at index: Int) -> SIMD16<UInt8>?
    /// Stores 16 Latin-1 characters at unit `count` of `units`, widened to the unit.
    static func store(_ block: SIMD16<UInt8>, into units: inout MutableSpan<Self>, at count: Int)
    /// Stores 32 Latin-1 characters at unit `count` of `units`, widened to the unit.
    static func store(_ block: SIMD32<UInt8>, into units: inout MutableSpan<Self>, at count: Int)
    /// The bytes `maker` makes of `characters` if all are ASCII, which encode as themselves.
    static func asciiBytes<Maker: TextCodecBytesMaker>(_ characters: Span<Self>, _ maker: Maker) -> Maker.Bytes?
    /// Encodes `characters` as windows-1252.
    static func encodeLatin1<Maker: TextCodecBytesMaker>(
        _ characters: Span<Self>,
        _ handling: PAL.UnencodableHandling,
        _ maker: Maker
    ) -> Maker.Bytes
    /// Decodes `bytes` into `characters` as UTF-8.
    static func decodeUTF8(
        _ state: PAL.TextCodecDecoderState,
        _ bytes: Span<UInt8>,
        into characters: inout TextCodecWriter<Self>,
        flush: Bool,
        stopOnError: Bool
    ) -> TextCodecDecodeOutcome
    /// Decodes `bytes` into `characters` as the CJK encoding whose byte parser is `parser`.
    static func decodeCJK<Parser: CJKByteParser>(
        _ parser: Parser.Type,
        _ state: PAL.TextCodecDecoderState,
        _ bytes: Span<UInt8>,
        into characters: inout TextCodecWriter<Self>,
        flush: Bool,
        stopOnError: Bool
    ) -> TextCodecDecodeOutcome
}

extension UInt8: TextCodecCharacterUnit {
    static func decodeUTF8(
        _ state: PAL.TextCodecDecoderState,
        _ bytes: Span<UInt8>,
        into characters: inout TextCodecWriter<Self>,
        flush: Bool,
        stopOnError: Bool
    ) -> TextCodecDecodeOutcome {
        decodeUTF8ToLatin1(state, bytes, &characters, flush, stopOnError)
    }

    static func asciiBytes<Maker: TextCodecBytesMaker>(_ characters: Span<Self>, _ maker: Maker) -> Maker.Bytes? {
        textCodecIsASCII(characters) ? maker.bytes(count: characters.count, TextCodecASCIIBytes(characters)) : nil
    }

    @inline(always)
    static func store(_ block: SIMD16<UInt8>, into units: inout MutableSpan<Self>, at count: Int) {
        var bytes = units.mutableBytes
        bytes.storeBytes(of: block, toByteOffset: count, as: SIMD16<UInt8>.self)
    }

    @inline(always)
    static func store(_ block: SIMD32<UInt8>, into units: inout MutableSpan<Self>, at count: Int) {
        var bytes = units.mutableBytes
        bytes.storeBytes(of: block, toByteOffset: count, as: SIMD32<UInt8>.self)
    }

    @inline(always)
    static func asciiBlock(_ characters: Span<Self>, at index: Int) -> SIMD16<UInt8>? {
        let block = characters.bytes.load(fromByteOffset: index, as: SIMD16<UInt8>.self)
        return block.isASCII ? block : nil
    }
}

extension UInt16: TextCodecCharacterUnit {
    static func decodeUTF8(
        _ state: PAL.TextCodecDecoderState,
        _ bytes: Span<UInt8>,
        into characters: inout TextCodecWriter<Self>,
        flush: Bool,
        stopOnError: Bool
    ) -> TextCodecDecodeOutcome {
        decodeUTF8ToUTF16(state, bytes, &characters, flush, stopOnError)
    }

    static func asciiBytes<Maker: TextCodecBytesMaker>(_ characters: Span<Self>, _ maker: Maker) -> Maker.Bytes? {
        textCodecIsASCII(characters) ? maker.bytes(count: characters.count, TextCodecASCIICodeUnits(characters)) : nil
    }

    /// Returns the 16 Latin-1 characters of `block`, widened.
    @inline(always)
    private static func widened(_ block: SIMD16<UInt8>) -> SIMD16<UInt16> {
        // Two 8-lane widenings, which the compiler inlines as vector widenings; a 16-lane one is a call.
        SIMD16<UInt16>(
            lowHalf: SIMD8<UInt16>(truncatingIfNeeded: block.lowHalf),
            highHalf: SIMD8<UInt16>(truncatingIfNeeded: block.highHalf)
        )
    }

    @inline(always)
    static func store(_ block: SIMD16<UInt8>, into units: inout MutableSpan<Self>, at count: Int) {
        var bytes = units.mutableBytes
        bytes.storeBytes(of: widened(block), toByteOffset: count &* 2, as: SIMD16<UInt16>.self)
    }

    @inline(always)
    static func store(_ block: SIMD32<UInt8>, into units: inout MutableSpan<Self>, at count: Int) {
        let low = widened(block.lowHalf)
        let high = widened(block.highHalf)
        var bytes = units.mutableBytes
        bytes.storeBytes(of: SIMD32<UInt16>(lowHalf: low, highHalf: high), toByteOffset: count &* 2, as: SIMD32<UInt16>.self)
    }

    @inline(always)
    static func asciiBlock(_ characters: Span<Self>, at index: Int) -> SIMD16<UInt8>? {
        let block = characters.bytes.load(fromByteOffset: index &* 2, as: SIMD16<UInt16>.self)
        return block.max() < 0x80 ? SIMD16<UInt8>(truncatingIfNeeded: block) : nil
    }
}

/// Returns the code point that starts at `characters[index]` and moves `index` past it: a lead
/// surrogate followed by a trail surrogate is one code point, and a lone surrogate is a code point of
/// its own.
@inline(always)
func textCodecCodePoint<Unit: TextCodecCharacterUnit>(in characters: Span<Unit>, at index: inout Int) -> UInt32 {
    var codePoint = UInt32(truncatingIfNeeded: characters[index])
    index &+= 1
    if (0xD800..<0xDC00).contains(codePoint), index < characters.count {
        let trail = UInt32(truncatingIfNeeded: characters[index])
        if (0xDC00..<0xE000).contains(trail) {
            codePoint = 0x10000 &+ ((codePoint &- 0xD800) &<< 10) &+ (trail &- 0xDC00)
            index &+= 1
        }
    }
    return codePoint
}

// MARK: - Encoding

/// Where an encoder writes its bytes: a Vector's writer or a counter.
protocol TextCodecByteSink: ~Copyable, ~Escapable {
    mutating func append(_ byte: UInt8)
    mutating func append(_ block: SIMD16<UInt8>)
}

extension TextCodecWriter: TextCodecByteSink where Unit == UInt8 {}

/// Counts the bytes an encoder writes, and keeps none.
struct TextCodecByteCounter: TextCodecByteSink {
    private(set) var count = 0

    @inline(always)
    mutating func append(_ byte: UInt8) {
        // Cannot overflow: an encoder that counts writes at most 16 bytes per input unit, and the input is in memory.
        count &+= 1
    }

    @inline(always)
    mutating func append(_ block: SIMD16<UInt8>) {
        count &+= 16
    }
}

extension TextCodecByteSink where Self: ~Copyable, Self: ~Escapable {
    /// Appends what stands for `codePoint` in an encoding that cannot encode it, as
    /// TextCodec::getUnencodableReplacement writes it: `&#<decimal>;`, or `%26%23<decimal>%3B` in a URL,
    /// with a surrogate code point written as U+FFFD.
    mutating func appendUnencodableReplacement(_ codePoint: UInt32, _ handling: PAL.UnencodableHandling) {
        assert(codePoint <= 0x10FFFF)

        // The Encoding Standard doesn't have surrogate code points in the input, but that would require
        // scanning and potentially manipulating inputs ahead of time. Instead handle them at the last
        // possible point.
        let value: UInt32 = (0xD800...0xDFFF).contains(codePoint) ? 0xFFFD : codePoint
        appendUnencodableEntity(value, handling)
    }

    /// Appends `&#<decimal>;`, or `%26%23<decimal>%3B` in a URL, for `codePoint` as it is, a surrogate
    /// included.
    mutating func appendUnencodableEntity(_ codePoint: UInt32, _ handling: PAL.UnencodableHandling) {
        assert(codePoint <= 0x10FFFF)
        let value = codePoint

        let isURL = handling == .URLEncodedEntities
        for byte in (isURL ? "%26%23" : "&#").utf8 {
            append(byte)
        }
        var divisor: UInt32 = 1
        while divisor <= value / 10 {
            divisor *= 10
        }
        repeat {
            append(UInt8(truncatingIfNeeded: value / divisor % 10) + UInt8(ascii: "0"))
            divisor /= 10
        } while divisor != 0
        for byte in (isURL ? "%3B" : ";").utf8 {
            append(byte)
        }
    }
}

/// An encoder: it writes the same bytes into any sink, so the bytes can be counted before they are
/// written.
protocol TextCodecEncoder: ~Escapable {
    func encode<Sink: TextCodecByteSink & ~Copyable & ~Escapable>(into sink: inout Sink)
}

/// An encoder that writes one byte for each of its `count` units, front to back, while it can.
protocol TextCodecOneToOneEncoder: TextCodecEncoder, ~Escapable {
    /// How many units it encodes.
    var count: Int { get }

    /// Writes one byte for each unit into `sink` and returns true, or returns false at the first
    /// unit that is not one byte.
    func encodeOneToOne<Sink: TextCodecByteSink & ~Copyable & ~Escapable>(into sink: inout Sink) -> Bool
}

/// What an encoder makes the bytes it returns with: the entry points pass `TextCodecVectorMaker`,
/// whose bytes only `textCodecVector` makes, so an encoder cannot return a Vector it did not fill.
protocol TextCodecBytesMaker {
    associatedtype Bytes: ~Copyable

    /// The `count` bytes `encoder` writes; it traps unless `encoder` writes exactly `count` bytes.
    func bytes<Encoder: TextCodecEncoder & ~Escapable>(count: Int, _ encoder: borrowing Encoder) -> Bytes

    /// The bytes `encoder` writes, counted first.
    func bytes<Encoder: TextCodecEncoder & ~Escapable>(countingFirst encoder: borrowing Encoder) -> Bytes

    /// The bytes `encoder` writes, in one pass if it writes one byte for each unit, and otherwise
    /// counted first.
    func bytes<Encoder: TextCodecOneToOneEncoder & ~Escapable>(oneToOneOrCountingFirst encoder: borrowing Encoder) -> Bytes
}

/// A Vector that `textCodecVector` made and had its encoder fill: only it makes one.
private struct TextCodecFilledVector: ~Copyable {
    private var vector: WTF.VectorUInt8

    fileprivate init(filled vector: consuming WTF.VectorUInt8) {
        self.vector = vector
    }

    /// The filled Vector.
    consuming func take() -> WTF.VectorUInt8 {
        vector
    }
}

/// Makes the bytes the entry points return, each in `textCodecVector`.
private struct TextCodecVectorMaker: TextCodecBytesMaker {
    @inline(always)
    func bytes<Encoder: TextCodecEncoder & ~Escapable>(count: Int, _ encoder: borrowing Encoder) -> TextCodecFilledVector {
        textCodecVector(count: count, encoder)
    }

    @inline(always)
    func bytes<Encoder: TextCodecEncoder & ~Escapable>(countingFirst encoder: borrowing Encoder) -> TextCodecFilledVector {
        var counter = TextCodecByteCounter()
        encoder.encode(into: &counter)
        return textCodecVector(count: counter.count, encoder)
    }

    @inline(always)
    func bytes<Encoder: TextCodecOneToOneEncoder & ~Escapable>(
        oneToOneOrCountingFirst encoder: borrowing Encoder
    ) -> TextCodecFilledVector {
        textCodecVector(oneToOneOrCountingFirst: encoder)
    }
}

/// Makes a Vector of `count` bytes and has `encoder` fill it, trapping unless it writes exactly
/// `count` bytes. `Vector(size_t)` leaves its bytes uninitialized, so a Vector is made only in
/// `textCodecVector`.
private func textCodecVector<Encoder: TextCodecEncoder & ~Escapable>(count: Int, _ encoder: borrowing Encoder) -> TextCodecFilledVector {
    precondition(count >= 0)
    var vector = WTF.VectorUInt8(count)
    do {
        var writer = TextCodecWriter(&vector)
        encoder.encode(into: &writer)
        precondition(writer.count == writer.capacity, "a Vector was not filled")
    }
    return TextCodecFilledVector(filled: vector)
}

/// Makes a Vector of `encoder.count` bytes and has `encoder` fill it in one pass.
///
/// It keeps that Vector if `encoder` reports that it wrote every unit and wrote every byte of it.
/// Otherwise it drops it unread, and makes one of the size `encoder` writes, counting its bytes first.
private func textCodecVector<Encoder: TextCodecOneToOneEncoder & ~Escapable>(
    oneToOneOrCountingFirst encoder: borrowing Encoder
) -> TextCodecFilledVector {
    let count = encoder.count
    precondition(count >= 0)
    var vector = WTF.VectorUInt8(count)
    let filled: Bool
    do {
        var writer = TextCodecWriter(&vector)
        let wroteEveryUnit = encoder.encodeOneToOne(into: &writer)
        let wroteEveryByte = writer.count == writer.capacity
        filled = wroteEveryUnit && wroteEveryByte
    }
    if filled {
        return TextCodecFilledVector(filled: vector)
    }
    _ = consume vector
    var counter = TextCodecByteCounter()
    encoder.encode(into: &counter)
    return textCodecVector(count: counter.count, encoder)
}

// MARK: - Entry points

/// What a decoder reports at the end of a call.
///
/// It holds no count: the writer the decoder wrote through holds that.
struct TextCodecDecodeOutcome {
    var state: PAL.TextCodecDecoderState
    var bytesRead: Int
    var sawError: Bool
    var needsUpconvert: Bool
}

/// The result an entry point returns, with the count of the writer `characters`.
///
/// No decoder can report a character it did not write. A `PAL.TextCodecDecodeResult` is built only
/// here.
private func textCodecDecodeResult<Unit>(
    _ step: TextCodecDecodeOutcome,
    _ characters: borrowing TextCodecWriter<Unit>
) -> PAL.TextCodecDecodeResult {
    PAL.TextCodecDecodeResult(
        state: step.state,
        bytesRead: step.bytesRead,
        charactersWritten: characters.count,
        sawError: step.sawError,
        needsUpconvert: step.needsUpconvert
    )
}

/// Decodes `bytes` into `characters` for the codec `codec` names, starting from `state`.
@inline(always)
private func textCodecDecode<Unit: TextCodecCharacterUnit>(
    _ codec: PAL.TextCodecID,
    _ state: PAL.TextCodecDecoderState,
    _ bytes: Span<UInt8>,
    _ characters: inout TextCodecWriter<Unit>,
    flush: Bool,
    stopOnError: Bool,
    sawErrorIn: Bool
) -> TextCodecDecodeOutcome {
    switch codec.kind {
    case .UserDefined:
        return textCodecDecodeUserDefined(state, bytes, &characters)
    case .UTF16LE, .UTF16BE:
        return textCodecDecodeUTF16(isLittleEndian: codec.kind == .UTF16LE, state, bytes, &characters, flush: flush)
    case .Latin1:
        return Latin1Decoder.decode(state, bytes, into: &characters)
    case .SingleByte:
        return SingleByteDecoder.decode(codec.singleByte, state, bytes, into: &characters, stopOnError: stopOnError, sawErrorIn: sawErrorIn)
    case .CJK:
        return textCodecDecodeCJK(codec.cjk, state, bytes, into: &characters, flush: flush, stopOnError: stopOnError)
    case .Replacement:
        // One U+FFFD the first time, nothing after, and an error every time. U+FFFD is not Latin-1, so the 8-bit decoder
        // hands it to the 16-bit one.
        var sentEOF = state.sentEOF
        if !sentEOF && Unit.bitWidth == 8 {
            return TextCodecDecodeOutcome(state: state, bytesRead: 0, sawError: true, needsUpconvert: true)
        }
        let character = textCodecReplacementStep(&sentEOF)
        if character != 0 {
            characters.append(Unit(truncatingIfNeeded: character))
        }
        var next = state
        next.sentEOF = sentEOF
        return TextCodecDecodeOutcome(state: next, bytesRead: 0, sawError: true, needsUpconvert: false)
    case .UTF8:
        return Unit.decodeUTF8(state, bytes, into: &characters, flush: flush, stopOnError: stopOnError)
    case .ICU:
        // ICU's codec decodes through TextCodec::decode, never here.
        preconditionFailure("not a codec that decodes here")
    @unknown default:
        // Swift imports TextCodecKind as an enumeration that may have other values.
        preconditionFailure("not a codec kind")
    }
}

/// How `decodeWithState` (TextCodec.cpp) allocates its string for one call for the codec `codec` names, starting from
/// `state`, over `byteCount` bytes: the capacity, the capacity a StringBuilder would have reserved, whether the codec
/// writes only replacement characters, and the error that ends the call before it allocates, if any.
///
/// Every codec's rule for an input too long for a string is here.
@_expose(Cxx)
public func textCodecDecodeCapacity(
    _ codec: PAL.TextCodecID,
    _ state: PAL.TextCodecDecoderState,
    _ byteCount: Int,
    _ flush: Bool
) -> PAL.TextCodecDecodeCapacity {
    let maxLength = Int(Int32.max)
    var result = PAL.TextCodecDecodeCapacity(
        capacity: byteCount,
        reservedCapacity: byteCount,
        writesOnlyReplacementCharacters: false,
        earlyError: .None
    )
    switch codec.kind {
    case .Latin1:
        result.reservedCapacity = 0
        if byteCount > Int(UInt32.max) {
            result.earlyError = .EmptyString
        }
    case .SingleByte, .UserDefined:
        break
    case .CJK:
        precondition(byteCount <= maxLength)
        result.capacity = min(byteCount + 8, maxLength)
    case .UTF16LE, .UTF16BE:
        precondition(byteCount / 2 <= maxLength)
        let heldByteCount = byteCount + (Optional(fromCxx: state.leadByte) != nil ? 1 : 0)
        let codeUnits = heldByteCount / 2
        var capacity: Int
        if codeUnits != 0 {
            capacity = codeUnits + (Optional(fromCxx: state.leadSurrogate) != nil ? 1 : 0) + (flush && heldByteCount % 2 != 0 ? 1 : 0)
        } else {
            capacity = flush && (heldByteCount != 0 || Optional(fromCxx: state.leadSurrogate) != nil) ? 1 : 0
        }
        result.capacity = min(capacity, maxLength)
        result.writesOnlyReplacementCharacters = codeUnits == 0
        result.reservedCapacity = byteCount / 2
    case .UTF8:
        let bufferSize = Int(state.utf8HeldByteCount) + byteCount
        result.capacity = bufferSize
        // Each byte, held ones included, may become a character; a buffer too long for an inline string is decoded
        // by decodeWithState into StringBuffers, up to UInt32.max.
        result.reservedCapacity = 0
        if bufferSize > Int(UInt32.max) {
            result.earlyError = .NullString
        }
    case .Replacement:
        result.capacity = state.sentEOF ? 0 : 1
        result.reservedCapacity = 0
        result.writesOnlyReplacementCharacters = true
        if state.sentEOF {
            result.earlyError = .EmptyString
        }
    case .ICU:
        preconditionFailure("not a codec that decodes here")
    @unknown default:
        preconditionFailure("not a codec kind")
    }
    return result
}

/// Decodes `source` into Latin-1 characters in `destination`, for the codec `codec` names, starting
/// from `state`.
///
/// It stops where a character is not Latin-1, and the result's `needsUpconvert` and `state` then say
/// where the 16-bit decoder continues. `sawErrorIn` is whether the caller has already seen an error.
///
/// `source` and `destination`, the 8-bit string of `decodeWithState` (TextCodec.cpp), cross as
/// TextCodecBoundaryTypes.h says.
/// FIXME: Take `Span` and `MutableSpan` parameters once a `std::span` can be received safely
/// (rdar://186723514).
@_expose(Cxx)
public func textCodecDecodeToLatin1(
    _ codec: PAL.TextCodecID,
    _ state: PAL.TextCodecDecoderState,
    _ source: PAL.TextCodecByteSpan,
    _ destination: PAL.Latin1CharacterSpan,
    _ flush: Bool,
    _ stopOnError: Bool,
    _ sawErrorIn: Bool
) -> PAL.TextCodecDecodeResult {
    let bytes = unsafe Span<UInt8>(_unsafeCxxSpan: source)
    var characters = TextCodecWriter(unsafe MutableSpan<UInt8>(_unsafeCxxSpan: destination))
    let step = textCodecDecode(codec, state, bytes, &characters, flush: flush, stopOnError: stopOnError, sawErrorIn: sawErrorIn)
    return textCodecDecodeResult(step, characters)
}

/// Decodes `source` into UTF-16 code units in `destination`, after the `charactersWritten`
/// characters it already holds, for the codec `codec` names, starting from `state`.
///
/// `sawErrorIn` is whether the caller has already seen an error.
///
/// `source` is the rest of the bytes and `destination` the 16-bit string of `decodeWithState`
/// (TextCodec.cpp), whose first `charactersWritten` code units are written; they cross as
/// TextCodecBoundaryTypes.h says.
/// FIXME: Take `Span` and `MutableSpan` parameters once a `std::span` can be received safely
/// (rdar://186723514).
@_expose(Cxx)
public func textCodecDecodeToUTF16(
    _ codec: PAL.TextCodecID,
    _ state: PAL.TextCodecDecoderState,
    _ source: PAL.TextCodecByteSpan,
    _ destination: PAL.UTF16CharacterSpan,
    _ charactersWritten: Int,
    _ flush: Bool,
    _ stopOnError: Bool,
    _ sawErrorIn: Bool
) -> PAL.TextCodecDecodeResult {
    let bytes = unsafe Span<UInt8>(_unsafeCxxSpan: source)
    var characters = TextCodecWriter(unsafe MutableSpan<UInt16>(_unsafeCxxSpan: destination), count: charactersWritten)
    let step = textCodecDecode(codec, state, bytes, &characters, flush: flush, stopOnError: stopOnError, sawErrorIn: sawErrorIn)
    return textCodecDecodeResult(step, characters)
}

/// Encodes the Latin-1 characters `characters` for the codec `codec` names.
///
/// `characters` are the 8-bit characters of the `StringView` the codec's `encode` was given.
/// FIXME: Take a `Span` parameter once a `std::span` can be received safely (rdar://186723514).
@_expose(Cxx)
public func textCodecEncodeFromLatin1(
    _ codec: PAL.TextCodecID,
    _ characters: PAL.TextCodecByteSpan,
    _ handling: PAL.UnencodableHandling
) -> WTF.VectorUInt8 {
    let units = unsafe Span<UInt8>(_unsafeCxxSpan: characters)
    return textCodecEncode(codec, units, handling, TextCodecVectorMaker()).take()
}

/// Encodes the UTF-16 code units `characters` for the codec `codec` names.
///
/// `characters` are the 16-bit characters of the `StringView` the codec's `encode` was given.
/// FIXME: Take a `Span` parameter once a `std::span` can be received safely (rdar://186723514).
@_expose(Cxx)
public func textCodecEncodeFromUTF16(
    _ codec: PAL.TextCodecID,
    _ characters: PAL.TextCodecUTF16Span,
    _ handling: PAL.UnencodableHandling
) -> WTF.VectorUInt8 {
    let units = unsafe Span<UInt16>(_unsafeCxxSpan: characters)
    return textCodecEncode(codec, units, handling, TextCodecVectorMaker()).take()
}

/// Encodes `characters` for the codec `codec` names, into bytes `maker` makes.
@inline(always)
private func textCodecEncode<Unit: TextCodecCharacterUnit, Maker: TextCodecBytesMaker>(
    _ codec: PAL.TextCodecID,
    _ characters: Span<Unit>,
    _ handling: PAL.UnencodableHandling,
    _ maker: Maker
) -> Maker.Bytes {
    switch codec.kind {
    case .UserDefined:
        return textCodecEncodeUserDefined(characters, handling, maker)
    case .UTF16LE, .UTF16BE:
        return textCodecEncodeUTF16(isLittleEndian: codec.kind == .UTF16LE, characters, maker)
    case .UTF8, .Replacement, .ICU:
        // encodeWithCodec (TextCodec.cpp) encodes UTF-8 and the replacement codec as UTF-8 itself, and ICU's codec encodes
        // through TextCodec::encode.
        preconditionFailure("not a codec that encodes here")
    case .Latin1:
        return Unit.encodeLatin1(characters, handling, maker)
    case .SingleByte:
        return SingleByteEncoder.encode(codec.singleByte, characters, handling, maker)
    case .CJK:
        return textCodecEncodeCJK(codec.cjk, characters, handling, maker)
    @unknown default:
        // Swift imports TextCodecKind as an enumeration that may have other values.
        preconditionFailure("not a codec kind")
    }
}
