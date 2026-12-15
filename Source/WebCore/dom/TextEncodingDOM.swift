// Copyright (C) 2016-2026 Apple Inc. All rights reserved.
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
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
// OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

// Swift for TextEncoderStreamEncoder's encoding loop and for members of TextDecoder and TextDecoderStreamDecoder. Each
// is small, so they share a file.

// The safe Span overloads Swift synthesizes for WTF::Vector's span accessors call Cxx's
// MutableSpan(_unsafeCxxSpan:). Xcode builds do not find it unless this file imports Cxx.
private import Cxx
internal import WebCore_Private.Core.TextDecoder
internal import WebCore_Private.Core.TextDecoderStreamDecoder
internal import WebCore_Private.Core.TextEncoderStreamEncoder
// Defines the types the operators in WebCore's headers use.
#if canImport(JavaScriptCore_Private) // Not a module outside Apple platforms, where the headers are textual.
internal import JavaScriptCore_Private.Cxx.Snippet
internal import JavaScriptCore_Private.Cxx.DOMJITCallDOMGetterSnippet
internal import JavaScriptCore_Private.Cxx.WasmInstanceAnchor
internal import JavaScriptCore_Private.Cxx.WasmCalleeGroup
internal import JavaScriptCore_Private.Cxx.WasmModule
internal import JavaScriptCore_Private.Cxx.WasmModuleDebugInfo
#endif

// MARK: - TextEncoderStreamEncoder

// FIXME: Take a Span once a std::span can cross safely (rdar://186723514).
@_expose(Cxx)
func encodeTextEncoderStream8(
    _ characters: WebCore.TextEncoderStreamCharacters8,
    _ pendingLeadSurrogate: WebCore.TextEncoderStreamLeadSurrogate
) -> WebCore.TextEncoderStreamResult {
    // Safety: the characters belong to the caller's String, which stays alive and unchanged for the call.
    let units = unsafe Span<WTF.Latin1Character>(_unsafeCxxSpan: characters)
    return encodeTextEncoderStream(units, pendingLeadSurrogate)
}

// FIXME: Take a Span once a std::span can cross safely (rdar://186723514).
@_expose(Cxx)
func encodeTextEncoderStream16(
    _ characters: WebCore.TextEncoderStreamCharacters16,
    _ pendingLeadSurrogate: WebCore.TextEncoderStreamLeadSurrogate
) -> WebCore.TextEncoderStreamResult {
    // Safety: the characters belong to the caller's String, which stays alive and unchanged for the call.
    let units = unsafe Span<UInt16>(_unsafeCxxSpan: characters)
    return encodeTextEncoderStream(units, pendingLeadSurrogate)
}

@inline(always)
private func encodeTextEncoderStream<Unit: TextEncoderStreamCodeUnit>(
    _ characters: Span<Unit>,
    _ pendingLeadSurrogate: WebCore.TextEncoderStreamLeadSurrogate
) -> WebCore.TextEncoderStreamResult {
    let leadSurrogate = Optional(fromCxx: pendingLeadSurrogate)
    var result = WebCore.TextEncoderStreamResult()
    // Each character, and a lead surrogate a previous chunk left, needs at most 3 bytes.
    // grow() leaves the new bytes uninitialized; shrink() drops those the writer did not fill.
    result.bytes.grow(3 * (characters.count + 1))
    let newLeadSurrogate: UInt16?
    let writtenCount: Int
    do {
        var writer = TextEncoderStreamWriter(&result.bytes)
        newLeadSurrogate = encodeUTF8(characters, leadSurrogate, &writer)
        writtenCount = writer.writtenCount
    }
    result.bytes.shrink(writtenCount)
    result.pendingLeadSurrogate = newLeadSurrogate.map { WebCore.TextEncoderStreamLeadSurrogate($0) } ?? .init()
    return result
}

@inline(always)
private func encodeUTF8<Unit: TextEncoderStreamCodeUnit>(
    _ characters: Span<Unit>,
    _ pendingLeadSurrogate: UInt16?,
    _ writer: inout TextEncoderStreamWriter
) -> UInt16? {
    var pendingLeadSurrogate = pendingLeadSurrogate
    for index in characters.indices {
        // https://encoding.spec.whatwg.org/#convert-code-unit-to-scalar-value
        let token = characters[index].textEncoderStreamCodeUnit
        if let leadSurrogate = pendingLeadSurrogate {
            pendingLeadSurrogate = nil
            if token & 0xFC00 == 0xDC00 {
                // Cannot overflow: a lead surrogate is at least 0xD800 and a trail surrogate at least 0xDC00.
                let codePoint = 0x10000 + (UInt32(leadSurrogate &- 0xD800) << 10) + UInt32(token &- 0xDC00)
                writer.appendUTF8(codePoint)
                continue
            }
            writer.appendUTF8(0xFFFD)
        }
        if token & 0xFC00 == 0xD800 {
            pendingLeadSurrogate = token
            continue
        }
        if token & 0xFC00 == 0xDC00 {
            writer.appendUTF8(0xFFFD)
            continue
        }
        writer.appendUTF8(UInt32(token))
    }
    return pendingLeadSurrogate
}

private protocol TextEncoderStreamCodeUnit {
    var textEncoderStreamCodeUnit: UInt16 { get }
}

extension UInt16: TextEncoderStreamCodeUnit {
    @inline(always)
    fileprivate var textEncoderStreamCodeUnit: UInt16 { self }
}

extension WTF.Latin1Character: TextEncoderStreamCodeUnit {
    @inline(always)
    fileprivate var textEncoderStreamCodeUnit: UInt16 { UInt16(value) }
}

/// Writes into a Vector the caller sized for the most the encoder can write.
private struct TextEncoderStreamWriter: ~Copyable, ~Escapable {
    private var bytes: MutableSpan<UInt8>
    private(set) var writtenCount = 0

    @_lifetime(&vector)
    init(_ vector: inout WTF.VectorUInt8) {
        bytes = vector.mutableSpan()
    }

    @inline(always)
    mutating func append(_ byte: UInt8) {
        bytes[writtenCount] = byte
        // Cannot overflow: the subscript above trapped unless `writtenCount` was below the Vector's size.
        writtenCount &+= 1
    }

    @inline(always)
    mutating func appendUTF8(_ codePoint: UInt32) {
        if codePoint < 0x80 {
            append(UInt8(truncatingIfNeeded: codePoint))
        } else if codePoint < 0x800 {
            append(UInt8(truncatingIfNeeded: codePoint >> 6) | 0xC0)
            append(UInt8(truncatingIfNeeded: codePoint) & 0x3F | 0x80)
        } else if codePoint < 0x10000 {
            append(UInt8(truncatingIfNeeded: codePoint >> 12) | 0xE0)
            append(UInt8(truncatingIfNeeded: codePoint >> 6) & 0x3F | 0x80)
            append(UInt8(truncatingIfNeeded: codePoint) & 0x3F | 0x80)
        } else {
            append(UInt8(truncatingIfNeeded: codePoint >> 18) | 0xF0)
            append(UInt8(truncatingIfNeeded: codePoint >> 12) & 0x3F | 0x80)
            append(UInt8(truncatingIfNeeded: codePoint >> 6) & 0x3F | 0x80)
            append(UInt8(truncatingIfNeeded: codePoint) & 0x3F | 0x80)
        }
    }
}

// MARK: - TextDecoder

extension WebCore.TextDecoder {
    /// The canonical name of the decoder's encoding, in lowercase.
    @cxx
    @implementation
    public func encoding() -> WTF.String {
        WTF.String(m_textEncoding.name()).convertToASCIILowercase()
    }
}

extension WebCore.TextDecoderStreamDecoder {
    /// Decodes `value` as a chunk of a stream.
    @cxx
    @implementation
    public func decode(_ value: WebCore.BufferSource) -> WebCore.TextDecoderStringResult {
        m_textDecoder.get()
            .decode(
                WebCore.TextDecoderOptionalBuffer(value),
                WebCore.TextDecoder.DecodeOptions(stream: true)
            )
    }

    /// Decodes what the decoder still holds, at the end of the stream.
    @cxx
    @implementation
    public func flush() -> WebCore.TextDecoderStringResult {
        m_textDecoder.get()
            .decode(
                WebCore.TextDecoderOptionalBuffer(),
                WebCore.TextDecoder.DecodeOptions(stream: false)
            )
    }
}
