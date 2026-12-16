// Copyright (C) 2020-2026 Apple Inc. All rights reserved.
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

#if ENABLE_WEBCORE_SWIFT

private import CoreAudioTypes
private import Cxx
import WebCore_Private.Core.CMParsingTypes
import WebCore_Private.Core.MediaParsersCxxBridging

// The parsing and arithmetic of CMUtilities.mm, whose CoreMedia, CoreVideo and AudioToolbox calls stay in C++.

// MARK: Extension atom keys

// A SampleDescriptionExtensionAtoms key is a FourCC when it has four characters; each gives its low 8 bits.
@_expose(Cxx)
func extensionAtomFourCCImpl(_ key: WebCore.ExtensionAtomKey) -> WebCore.FourCCResult {
    var result = WebCore.FourCCResult()
    guard key.length == 4 else {
        return result
    }
    let characters = key.characters
    for character in [characters.0, characters.1, characters.2, characters.3] {
        result.value = result.value << 8 | UInt32(character & 0xFF)
    }
    result.valid = true
    return result
}

// A key has to be four printable ASCII characters.
@_expose(Cxx)
func isExtensionAtomFourCCImpl(_ fourCC: UInt32) -> Bool {
    for shift in stride(from: 24, through: 0, by: -8) {
        let character = UInt8(truncatingIfNeeded: fourCC >> UInt32(shift))
        guard character >= 0x20 && character <= 0x7E else {
            return false
        }
    }
    return true
}

// MARK: Video geometry

// Truncated toward zero. Fails for a value that isn't finite or doesn't fit in an Int32.
@_expose(Cxx)
func videoDimensionsImpl(_ width: Float, _ height: Float) -> WebCore.VideoDimensionsResult {
    var result = WebCore.VideoDimensionsResult()
    guard let width = int32TruncatingTowardZero(width), let height = int32TruncatingTowardZero(height) else {
        return result
    }
    result.dimensions = WebCore.VideoDimensions32(width: width, height: height)
    result.valid = true
    return result
}

private func int32TruncatingTowardZero(_ value: Float) -> Int32? {
    // Both bounds are exactly representable; no Float lies strictly between -2^31 - 1 and -2^31.
    guard value >= -2_147_483_648 && value < 2_147_483_648 else {
        return nil
    }
    return Int32(value)
}

// displayWidth * height : displayHeight * width, each product rounded like std::llround, in lowest terms. None when a
// size is empty, the sizes are equal, or a product doesn't round to a positive Int64.
@_expose(Cxx)
func pixelAspectRatioImpl(
    _ width: Float,
    _ height: Float,
    _ displayWidth: Float,
    _ displayHeight: Float
) -> WebCore.PixelAspectRatioResult {
    var result = WebCore.PixelAspectRatioResult()
    // FloatSize::isEmpty() and operator!=: a NaN dimension is neither empty nor equal.
    let isEmpty = width <= 0 || height <= 0
    let isDisplayEmpty = displayWidth <= 0 || displayHeight <= 0
    let isSame = width == displayWidth && height == displayHeight
    guard !isEmpty && !isDisplayEmpty && !isSame else {
        return result
    }
    // The products are computed in Float.
    guard let horizontal = roundedToInt64(displayWidth * height), let vertical = roundedToInt64(displayHeight * width),
        horizontal > 0 && vertical > 0
    else {
        return result
    }
    let divisor = greatestCommonDivisor(horizontal, vertical)
    result.spacings = WebCore.PixelAspectRatioSpacings(horizontal: horizontal / divisor, vertical: vertical / divisor)
    result.valid = true
    return result
}

private func roundedToInt64(_ value: Float) -> Int64? {
    guard value.isFinite else {
        return nil
    }
    return Int64(exactly: value.rounded(.toNearestOrAwayFromZero))
}

private func greatestCommonDivisor(_ first: Int64, _ second: Int64) -> Int64 {
    var a = first
    var b = second
    while b != 0 {
        (a, b) = (b, a % b)
    }
    return a
}

// MARK: Vorbis packet durations

// ilog(modeCount - 1) bits. A stream has at least one mode.
@_expose(Cxx)
func vorbisModeMaskImpl(_ modeCount: UInt32) -> WebCore.VorbisModeMaskResult {
    var result = WebCore.VorbisModeMaskResult()
    guard modeCount > 0 else {
        return result
    }
    let bitCount = UInt32.bitWidth - (modeCount - 1).leadingZeroBitCount
    result.modeMask = bitCount == UInt32.bitWidth ? .max : (1 << UInt32(bitCount)) - 1
    result.valid = true
    return result
}

@_expose(Cxx)
func vorbisPacketFramesImpl(
    _ packet: borrowing WebCore.MediaParserBytes,
    _ mode: WebCore.VorbisModeParameters,
    _ lastBlockSize: UInt32
) -> WebCore.VorbisPacketFrames {
    var result = WebCore.VorbisPacketFrames()
    result.lastBlockSize = lastBlockSize
    result.frames = UInt64(vorbisPacketFrames(packet.span(), mode, &result.lastBlockSize))
    return result
}

// MARK: Packet durations

// The build's HAVE(AUDIOFORMATPROPERTY_VARIABLEPACKET_SUPPORTED), here and in WebMAudioUtilitiesCocoa.swift, and its
// ENABLE(OPUS) and ENABLE(VORBIS).
#if HAVE_AUDIOFORMATPROPERTY_VARIABLEPACKET_SUPPORTED
let audioVariablePacketSupported = true
#else
let audioVariablePacketSupported = false
#endif

#if ENABLE_OPUS
private let opusEnabled = true
#else
private let opusEnabled = false
#endif

#if ENABLE_VORBIS
private let vorbisEnabled = true
#else
private let vorbisEnabled = false
#endif

// PacketDurationParser::framesInPacket()'s body: the packet's frame count, and the Vorbis block size it leaves.
@_expose(Cxx)
func packetDurationParserFramesInPacketImpl(
    _ packet: borrowing WebCore.MediaParserBytes,
    _ state: WebCore.PacketDurationParserState
) -> WebCore.VorbisPacketFrames {
    var result = WebCore.VorbisPacketFrames()
    result.lastBlockSize = state.lastVorbisBlockSize
    result.frames = UInt64(state.constantFramesPerPacket)
    // A build without variable packet support, and a format with a constant packet size, have no packet to read.
    guard audioVariablePacketSupported, state.constantFramesPerPacket == 0 else {
        return result
    }
    let bytes: Span<UInt8> = packet.span()
    guard !bytes.isEmpty else {
        return result
    }

    if opusEnabled && state.audioFormatID == kAudioFormatOpus {
        guard let toc = parseOpusTOC(bytes) else {
            result.frames = 0
            return result
        }
        // Out-of-range values, undefined in C++, convert as on arm64.
        result.frames = UInt64(arm64Truncating: Double(toc.framesPerPacket) * (toc.frameDurationSeconds * Double(state.sampleRate)))
    } else if vorbisEnabled && state.audioFormatID == audioFormatVorbis {
        // Only a valid parser has mode info.
        guard state.hasVorbisMode else {
            result.frames = 0
            return result
        }
        result.frames = UInt64(vorbisPacketFrames(bytes, state.vorbisMode, &result.lastBlockSize))
    }
    return result
}

// PacketDurationParser::reset()'s body: the Vorbis block size the next packet starts from.
@_expose(Cxx)
func packetDurationParserResetImpl(_ state: WebCore.PacketDurationParserState) -> UInt32 {
    if vorbisEnabled && state.audioFormatID == audioFormatVorbis {
        return 0
    }
    return state.lastVorbisBlockSize
}

private func vorbisPacketFrames(_ bytes: Span<UInt8>, _ mode: WebCore.VorbisModeParameters, _ lastBlockSize: inout UInt32) -> Int {
    // The following calculation corresponds to the duration of the "finished audiodata"
    // produced by the decoder from the current packet in its position within
    // the stream, as documented by Xiph in the Vorbis I specification.
    // It also corresponds to the delta in granule position of the packet within
    // the same sequence of packets in an Ogg file, with the possible exception of
    // the ultimate packet, which may be assigned a smaller delta for the purpose
    // of trimming.
    guard !bytes.isEmpty else {
        return 0
    }
    let leadingByte = bytes[0]
    if leadingByte & 0b1 != 0 {
        return 0 // Not an audio packet.
    }
    let modeIndex = UInt32(leadingByte >> 1) & mode.modeMask
    guard modeIndex < mode.modeCount else {
        return 0 // Invalid mode.
    }
    // mModeFlags only has bits for the first 64 modes; any later mode is a short block.
    let isLongBlock = modeIndex < 64 && (mode.modeFlags >> UInt64(modeIndex)) & 1 != 0
    let blockSize = isLongBlock ? mode.longBlockSize : mode.shortBlockSize
    // The first vorbis packet decoded doesn't output audible content, and should be undetermined.
    // However as content could be fed in any order, we must assume that previous content could be available at some stage.
    let frames = (blockSize &+ lastBlockSize) / 4
    lastBlockSize = blockSize
    return Int(frames)
}

// MARK: Audio sample rates

// Truncated toward zero; 0 for a value that doesn't truncate to a UInt32, such as NaN.
@_expose(Cxx)
func audioSampleRateImpl(_ sampleRate: Double) -> UInt32 {
    guard sampleRate > -1 && sampleRate < 4_294_967_296 else {
        return 0
    }
    return UInt32(sampleRate)
}

#endif // ENABLE_WEBCORE_SWIFT
