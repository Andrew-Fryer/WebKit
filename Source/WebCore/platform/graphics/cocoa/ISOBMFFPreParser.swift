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

#if ENABLE_MEDIA_SOURCE

private import Cxx
import WebCore_Private.Core.ISOBMFFPreParser
import WebCore_Private.Core.MediaParsersCxxBridging

// The box types as FourCC reads them: the four characters, first character most significant.
private let ftypBox: UInt32 = 0x6674_7970
private let moovBox: UInt32 = 0x6D6F_6F76
private let stypBox: UInt32 = 0x7374_7970
private let moofBox: UInt32 = 0x6D6F_6F66

// Sanity cap for buffered moov-body capture. Past this we abandon capture for the current init segment; ingestion
// proceeds normally.
private let maxMoovBodyCaptureBytes: UInt64 = 8 * 1024 * 1024

private let discontinuityFlags = WebCore.SourceBufferParser.AppendFlags.Discontinuity.rawValue

private struct BoxHeader {
    var type: UInt32
    var size: UInt64
    var headerSize: UInt8 // 8 or 16
}

/// The box header of a box's size field, type and, where the size field is 1, its 64-bit size; nil for a size of 0 (a
/// box that runs to the end of the file) or one smaller than its header.
private func boxHeader(sizeField: UInt32, type: UInt32, extendedSize: UInt64) -> BoxHeader? {
    var header = BoxHeader(type: type, size: UInt64(sizeField), headerSize: 8)
    if sizeField == 1 {
        header.size = extendedSize
        header.headerSize = 16
    } else if sizeField == 0 {
        return nil
    }
    if header.size < UInt64(header.headerSize) {
        return nil
    }
    return header
}

/// ISOBMFFPreParser::isInitSegmentStartBox().
private func isInitSegmentStartBox(_ type: UInt32) -> Bool {
    type == ftypBox
}

/// ISOBMFFPreParser::isMediaSegmentStartBox().
private func isMediaSegmentStartBox(_ type: UInt32) -> Bool {
    type == stypBox || type == moofBox
}

extension WebCore {
    /// ISOBMFFPreParser::reset(): the loop state back to waiting for a segment, keeping firstInitializationSegmentReceived.
    @cxx
    @implementation
    public static func isoBMFFPreParserResetImpl(_ state: WebCore.ISOBMFFPreParserStateArgument) -> WebCore.ISOBMFFPreParserState {
        var state = state.take()
        state.phase = .WaitingForSegment
        state.pendingHeaderBytes = WebCore.MediaParserByteVector()
        state.remainingBytesInCurrentBox = 0
        state.moovBuffer = WebCore.MediaParserByteVector()
        state.capturingMoovBody = false
        return state
    }
}

// The byte at a conceptual offset of the pending bytes followed by the segment.
private func byte(_ pending: Span<UInt8>, _ segment: Span<UInt8>, at index: Int) -> UInt8 {
    index < pending.count ? pending[index] : segment[index - pending.count]
}

private func bigEndianValue(_ pending: Span<UInt8>, _ segment: Span<UInt8>, at offset: Int, count: Int) -> UInt64 {
    var value: UInt64 = 0
    for index in offset..<(offset + count) {
        value = value << 8 | UInt64(byte(pending, segment, at: index))
    }
    return value
}

extension WebCore.MediaParserByteVector {
    // Here and in WebMAudioUtilitiesCocoa.swift. An empty Span may have no base address, which Cxx's std::span
    // conversion traps on.
    mutating func appendParserBytes(contentsOf bytes: Span<UInt8>) {
        guard !bytes.isEmpty else {
            return
        }
        WebCore.appendBytes(&self, bytes)
    }

    /// Appends the conceptual range [start, end) of the pending bytes followed by the segment, splicing across the boundary.
    fileprivate mutating func append(_ pending: Span<UInt8>, followedBy segment: Span<UInt8>, from start: Int, to end: Int) {
        guard start < end else {
            return
        }
        if start >= pending.count {
            appendParserBytes(contentsOf: segment.extracting((start - pending.count)..<(end - pending.count)))
        } else if end <= pending.count {
            appendParserBytes(contentsOf: pending.extracting(start..<end))
        } else {
            appendParserBytes(contentsOf: pending.extracting(start..<pending.count))
            appendParserBytes(contentsOf: segment.extracting(0..<(end - pending.count)))
        }
    }
}

private func forwardEvent(start: Int, end: Int, flags: UInt8) -> WebCore.ISOBMFFAppendEvent {
    assert(start < end)
    var event = WebCore.ISOBMFFAppendEvent()
    event.kind = .Forward
    event.flags = flags
    event.start = UInt64(start)
    event.end = UInt64(end)
    return event
}

extension WebCore.ISOBMFFPreParserState {
    // Whether the walk forwards the bytes it passes: not while it waits for the first initialization segment.
    fileprivate var shouldForward: Bool {
        phase != .WaitingForSegment || firstInitializationSegmentReceived
    }
}

// The walk of one append over state, which holds the loop state from the last append.
private func walk(
    _ state: inout WebCore.ISOBMFFPreParserState,
    _ pending: Span<UInt8>,
    _ segment: Span<UInt8>,
    _ callerFlags: UInt8,
    _ hasTrackInfoCallback: Bool
) -> WebCore.ISOBMFFAppendResult {
    var result = WebCore.ISOBMFFAppendResult()
    let pendingSize = pending.count
    let totalSize = pendingSize + segment.count

    var nextChunkFlags = callerFlags
    var offset = 0
    var forwardStart = 0

    while offset < totalSize {
        if state.remainingBytesInCurrentBox > 0 {
            let toConsume = min(UInt64(totalSize - offset), state.remainingBytesInCurrentBox)
            if state.capturingMoovBody {
                if UInt64(state.moovBuffer.size()) + toConsume > maxMoovBodyCaptureBytes {
                    state.moovBuffer = WebCore.MediaParserByteVector()
                    state.capturingMoovBody = false
                } else {
                    state.moovBuffer.append(pending, followedBy: segment, from: offset, to: offset + Int(toConsume))
                }
            }
            state.remainingBytesInCurrentBox -= toConsume
            offset += Int(toConsume)
            if state.capturingMoovBody && state.remainingBytesInCurrentBox == 0 {
                if hasTrackInfoCallback {
                    var event = WebCore.ISOBMFFAppendEvent()
                    event.kind = .TrackInfo
                    swap(&event.moovBody, &state.moovBuffer)
                    result.events.append(consuming: event)
                }
                state.moovBuffer = WebCore.MediaParserByteVector()
                state.capturingMoovBody = false
            }
            continue
        }

        let available = totalSize - offset

        // Fewer bytes than a box header: forward what precedes it, and keep it for the next append.
        let sizeField =
            available < 4
            ? 0 : UInt32(truncatingIfNeeded: bigEndianValue(pending, segment, at: offset, count: 4))
        if available < 8 || (sizeField == 1 && available < 16) {
            if state.shouldForward && offset > forwardStart {
                result.events.append(consuming: forwardEvent(start: forwardStart, end: offset, flags: nextChunkFlags))
            }
            assert(totalSize - offset < 16)
            state.pendingHeaderBytes.append(pending, followedBy: segment, from: offset, to: totalSize)
            return result
        }

        let type = UInt32(truncatingIfNeeded: bigEndianValue(pending, segment, at: offset + 4, count: 4))
        var extendedSize: UInt64 = 0
        if sizeField == 1 {
            extendedSize = bigEndianValue(pending, segment, at: offset + 8, count: 8)
        }
        guard let header = boxHeader(sizeField: sizeField, type: type, extendedSize: extendedSize) else {
            result.parsingError = true
            return result
        }

        let boxBodySize = header.size - UInt64(header.headerSize)

        switch state.phase {
        case .WaitingForSegment:
            if isInitSegmentStartBox(type) {
                if state.firstInitializationSegmentReceived {
                    if offset > forwardStart {
                        result.events.append(consuming: forwardEvent(start: forwardStart, end: offset, flags: nextChunkFlags))
                    }
                    nextChunkFlags = discontinuityFlags
                }
                forwardStart = offset
                state.phase = .ParsingInitSegment
                state.moovBuffer = WebCore.MediaParserByteVector()
                state.capturingMoovBody = false
            } else if isMediaSegmentStartBox(type) {
                if !state.firstInitializationSegmentReceived {
                    result.parsingError = true
                    return result
                }
                state.phase = .ParsingMediaSegment
            }
        case .ParsingInitSegment:
            if type == moovBox {
                state.firstInitializationSegmentReceived = true
                state.phase = .WaitingForSegment
                if hasTrackInfoCallback && boxBodySize > 0 {
                    state.capturingMoovBody = true
                    state.moovBuffer = WebCore.MediaParserByteVector()
                    state.moovBuffer.reserveCapacity(Int(min(boxBodySize, maxMoovBodyCaptureBytes)))
                }
            } else if isMediaSegmentStartBox(type) {
                result.parsingError = true
                return result
            }
        case .ParsingMediaSegment:
            if isInitSegmentStartBox(type) {
                // An init segment ends the media segment, and its box is read again.
                state.phase = .WaitingForSegment
                continue
            }
        @unknown default:
            break
        }

        state.remainingBytesInCurrentBox = boxBodySize
        offset += Int(header.headerSize)
    }

    if state.shouldForward && forwardStart < totalSize {
        result.events.append(consuming: forwardEvent(start: forwardStart, end: totalSize, flags: nextChunkFlags))
    }
    return result
}

extension WebCore {
    /// ISOBMFFPreParser::appendData()'s walk over the pending header bytes of the last append followed by the segment: the
    /// forwards and the moov bodies it asks for in order, the loop state after it, and whether the data is not a valid
    /// segment.
    @cxx
    @implementation
    public static func isoBMFFPreParserAppendDataImpl(
        _ state: WebCore.ISOBMFFPreParserStateArgument,
        _ pendingBytes: WebCore.MediaParserBytes,
        _ segment: WebCore.MediaParserBytes,
        _ flags: UInt8,
        _ hasTrackInfoCallback: Bool
    ) -> WebCore.ISOBMFFAppendResult {
        var state = state.take()
        var result = walk(&state, pendingBytes.span(), segment.span(), flags, hasTrackInfoCallback)
        result.state = consume state
        return result
    }
}

#endif // ENABLE_MEDIA_SOURCE
