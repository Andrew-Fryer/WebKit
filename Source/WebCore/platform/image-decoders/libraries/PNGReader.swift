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

import CPNGReader

/// A PNG stream being read by libpng's progressive reader, through WebCore's calls in ImageCodecPNG.c
/// (`WKPNGReader`).
///
/// `process` is given the bytes received so far, which start with the bytes every earlier call was given; libpng
/// reads them only during the call (CLAIMS.md, P1). The handler `process` is given is called for each event, and
/// libpng's errors never pass through it (P2). A call that fails leaves the reader failed.
@safe
public final class PNGReader {
    /// What libpng reports while it reads.
    public enum Event {
        /// The info callback: the header chunks before the first IDAT have been read.
        case header
        /// The row callback, for image row `index`: the handler's span is the transformed row, empty for a row
        /// this pass leaves unchanged.
        case row(index: Int)
        /// An acTL, fcTL or fdAT chunk: the handler's span is its data.
        case chunk(type: UInt32)
    }

    /// What the handler answers to an event.
    public enum Reply {
        case proceed
        /// png_process_data_pause: stop, keeping the position after what has been read.
        case pause
        /// png_error: decoding failed.
        case fail
    }

    /// How a call to `process` ended.
    public enum Result {
        /// Every byte so far has been read.
        case needMoreData
        case paused
        /// IEND has been read.
        case complete
        case failed
    }

    /// The tRNS chunk: the palette's alpha values, or the transparent color.
    public struct Transparency {
        /// The alpha of each palette entry, for a palette image.
        public var alpha: [UInt8]
        /// The transparent color's red, for an RGB image.
        public var red: UInt16
        /// The transparent color's green, for an RGB image.
        public var green: UInt16
        /// The transparent color's blue, for an RGB image.
        public var blue: UInt16
        /// The transparent gray, for a gray image.
        public var gray: UInt16
    }

    private let reader: OpaquePointer
    private let sink = EventSink()

    /// The image's reader, or (`isFrameStream`) an APNG frame's; nil when libpng cannot make one.
    public init?(isFrameStream: Bool) {
        guard let reader = unsafe wkPNGReaderCreate(isFrameStream) else {
            return nil
        }
        unsafe self.reader = reader
    }

    deinit {
        unsafe wkPNGReaderDestroy(reader)
    }

    /// `png_process_data` of the bytes of `data` not given before, calling `handler` for each event.
    public func process(_ data: Span<UInt8>, _ handler: (Event, Span<UInt8>) -> Reply) -> Result {
        let reader = unsafe self.reader
        let sink = self.sink
        precondition(sink.handler == nil, "PNGReader.process nested")
        let context = unsafe Unmanaged.passUnretained(sink).toOpaque()
        let result = withoutActuallyEscaping(handler) { handler in
            sink.handler = handler
            defer { sink.handler = nil }
            return data.withUnsafeBufferPointer { bytes in
                unsafe wkPNGReaderProcess(
                    reader,
                    bytes.baseAddress,
                    bytes.count,
                    { context, event, index, bytes, length, chunkType in
                        unsafe EventSink.deliver(context, event, index, bytes, length, chunkType)
                    },
                    context
                )
            }
        }
        switch result {
        case .needMoreData:
            return .needMoreData
        case .paused:
            return .paused
        case .complete:
            return .complete
        case .failed:
            return .failed
        }
    }

    /// During the header event: the gamma `png_set_gamma_fixed` is called with once the handler returns.
    public func setGamma(screen: Int, file: Int) {
        unsafe wkPNGReaderSetGamma(reader, Int32(clamping: screen), Int32(clamping: file))
    }

    /// The IHDR width, once libpng has read the IHDR; 0 before.
    public var width: Int { Int(unsafe wkPNGReaderWidth(reader)) }
    /// The IHDR height.
    public var height: Int { Int(unsafe wkPNGReaderHeight(reader)) }
    /// The IHDR bit depth.
    public var bitDepth: Int { Int(unsafe wkPNGReaderBitDepth(reader)) }
    /// The IHDR color type.
    public var colorType: Int { Int(unsafe wkPNGReaderColorType(reader)) }
    /// Whether the image is Adam7 interlaced.
    public var interlaced: Bool { unsafe wkPNGReaderInterlaced(reader) }
    /// The bytes a pixel of the transformed rows has: 4 with alpha or tRNS, else 3.
    public var outputChannels: Int { Int(unsafe wkPNGReaderOutputChannels(reader)) }
    /// The interlace pass of the row being reported.
    public var pass: Int { Int(unsafe wkPNGReaderPass(reader)) }

    /// The PLTE entries, as R, G, B.
    public var palette: [UInt8] {
        let reader = unsafe self.reader
        var palette = [UInt8](repeating: 0, count: 3 * 256)
        let count = palette.withUnsafeMutableBufferPointer { buffer in
            guard let base = buffer.baseAddress else {
                return 0
            }
            return unsafe wkPNGReaderPalette(reader, base, buffer.count)
        }
        palette.removeLast(palette.count - 3 * min(count, 256))
        return palette
    }

    /// The tRNS chunk, if there is one.
    public var transparency: Transparency? {
        let reader = unsafe self.reader
        var alpha = [UInt8](repeating: 0, count: 256)
        var count = 0
        var red: UInt16 = 0
        var green: UInt16 = 0
        var blue: UInt16 = 0
        var gray: UInt16 = 0
        let valid = alpha.withUnsafeMutableBufferPointer { buffer in
            guard let base = buffer.baseAddress else {
                return false
            }
            return unsafe wkPNGReaderTransparency(reader, base, buffer.count, &count, &red, &green, &blue, &gray)
        }
        guard valid else {
            return nil
        }
        alpha.removeLast(alpha.count - min(count, 256))
        return Transparency(alpha: alpha, red: red, green: green, blue: blue, gray: gray)
    }

    /// `png_get_gAMA_fixed`.
    public var gamma: Int? {
        var gamma: Int32 = 0
        guard unsafe wkPNGReaderGamma(reader, &gamma) else {
            return nil
        }
        return Int(gamma)
    }

    /// The profile `png_get_iCCP` gives.
    public var iccProfile: [UInt8]? {
        let reader = unsafe self.reader
        let length = unsafe wkPNGReaderICCProfileLength(reader)
        guard length > 0 else {
            return nil
        }
        var profile = [UInt8](repeating: 0, count: length)
        let copied = profile.withUnsafeMutableBufferPointer { buffer in
            guard let base = buffer.baseAddress else {
                return 0
            }
            return unsafe wkPNGReaderICCProfile(reader, base, buffer.count)
        }
        return copied == length ? profile : nil
    }
}

/// The event callback's context: a heap object the reader owns for its whole life, holding the handler only while
/// `process` runs.
private final class EventSink {
    var handler: ((PNGReader.Event, Span<UInt8>) -> PNGReader.Reply)?

    static func deliver(
        _ context: UnsafeMutableRawPointer?,
        _ event: WKPNGEvent,
        _ index: UInt32,
        _ bytes: UnsafePointer<UInt8>?,
        _ length: Int,
        _ chunkType: UInt32
    ) -> WKPNGReply {
        guard let context = unsafe context else {
            fatalError("PNG event with no context")
        }
        let sink = unsafe Unmanaged<EventSink>.fromOpaque(context).takeUnretainedValue()
        guard let handler = sink.handler else {
            fatalError("PNG event outside process")
        }
        let swiftEvent: PNGReader.Event
        switch event {
        case .header:
            swiftEvent = .header
        case .row:
            swiftEvent = .row(index: Int(index))
        case .chunk:
            swiftEvent = .chunk(type: chunkType)
        }
        // libpng's row and chunk buffers hold `length` bytes for the length of the callback (P1).
        precondition(length >= 0)
        let buffer = unsafe UnsafeBufferPointer(start: bytes, count: unsafe bytes == nil ? 0 : length)
        let span = unsafe Span(_unsafeElements: buffer)
        let reply = handler(swiftEvent, span)
        switch reply {
        case .proceed:
            return .proceed
        case .pause:
            return .pause
        case .fail:
            return .fail
        }
    }
}
