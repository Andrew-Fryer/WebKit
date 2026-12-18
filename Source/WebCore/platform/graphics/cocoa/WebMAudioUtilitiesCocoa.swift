// Copyright (C) 2020 Apple Inc. All rights reserved.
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

internal import AudioToolbox
internal import Foundation
private import Cxx
internal import os
internal import Synchronization
import WebCore_Private.Core.CMParsingTypes
import WebCore_Private.Core.CMUtilities
import WebCore_Private.Core.MediaParsersCxxBridging
import WebCore_Private.Core.WebMAudioUtilitiesCocoa

// The Opus and Vorbis helpers of WebMAudioUtilitiesCocoa.mm. The AudioInfo objects and the cookie's SharedBuffer stay in
// the C++ forwarders.

private let mediaLog = Logger(subsystem: "com.apple.WebKit", category: "Media")

// The values of libwebrtc's opus_defines.h, which the cookie holds; WebMAudioUtilitiesCocoa.mm asserts each.
private let opusApplicationAudio: UInt32 = 2049
private let opusBandwidthNarrowband: Int32 = 1101
private let opusBandwidthMediumband: Int32 = 1102
private let opusBandwidthWideband: Int32 = 1103
private let opusBandwidthSuperwideband: Int32 = 1104
private let opusBandwidthFullband: Int32 = 1105

// MARK: Byte vectors

extension WebCore.MediaParserByteVector {
    fileprivate mutating func appendParserBytes(contentsOf bytes: [UInt8]) {
        appendParserBytes(contentsOf: bytes.span)
    }
}

#if !ENABLE_MEDIA_SOURCE
extension WebCore.MediaParserByteVector {
    // ISOBMFFPreParser.swift defines this where MEDIA_SOURCE is on; Mac Catalyst doesn't have it. An empty Span may have
    // no base address, which Cxx's std::span conversion traps on.
    fileprivate mutating func appendParserBytes(contentsOf bytes: Span<UInt8>) {
        guard !bytes.isEmpty else {
            return
        }
        WebCore.appendBytes(&self, bytes)
    }
}
#endif

// The bytes of a 16-bit or 32-bit value in the host's byte order, which is little endian on every Cocoa platform.
private func hostBytes(_ value: UInt16) -> [UInt8] {
    [UInt8(truncatingIfNeeded: value), UInt8(truncatingIfNeeded: value >> 8)]
}

private func hostBytes(_ value: UInt32) -> [UInt8] {
    [
        UInt8(truncatingIfNeeded: value), UInt8(truncatingIfNeeded: value >> 8), UInt8(truncatingIfNeeded: value >> 16),
        UInt8(truncatingIfNeeded: value >> 24),
    ]
}

private func bigEndianBytes(_ value: UInt32) -> [UInt8] {
    [
        UInt8(truncatingIfNeeded: value >> 24), UInt8(truncatingIfNeeded: value >> 16), UInt8(truncatingIfNeeded: value >> 8),
        UInt8(truncatingIfNeeded: value),
    ]
}

// MARK: Decoder availability

#if ENABLE_OPUS
// Whether a decoder is known to exist when it isn't registered (setHasOpusDecoder()).
private let hasOpusDecoder = Mutex<Bool?>(nil)

// Registered once, by the first call.
private let opusDecoderRegistered = WebCore.registerAudioDecoderFactory(.Opus)
#endif

#if ENABLE_VORBIS
// Whether a decoder is known to exist when it isn't registered (setHasVorbisDecoder()).
private let hasVorbisDecoder = Mutex<Bool?>(nil)

// Registered once, by the first call.
private let vorbisDecoderRegistered = WebCore.registerAudioDecoderFactory(.Vorbis)
#endif

extension WebCore {
    #if ENABLE_OPUS
    /// A decoder known to exist although the component isn't registered.
    @cxx
    @implementation
    public static func setHasOpusDecoder(_ hasDecoder: Bool) {
        hasOpusDecoder.withLock { $0 = hasDecoder }
    }
    #endif

    #if ENABLE_VORBIS
    /// A decoder known to exist although the component isn't registered.
    @cxx
    @implementation
    public static func setHasVorbisDecoder(_ hasDecoder: Bool) {
        hasVorbisDecoder.withLock { $0 = hasDecoder }
    }
    #endif

    /// Whether an Opus decoder is registered, or known to exist.
    @cxx
    @implementation
    public static func isOpusDecoderAvailable() -> Bool {
        #if ENABLE_OPUS
        registerOpusDecoderIfNeeded() || hasOpusDecoder.withLock { $0 ?? false }
        #else
        false
        #endif
    }

    /// Whether the Opus decoder is registered, after registering it on the first call.
    @cxx
    @implementation
    public static func registerOpusDecoderIfNeeded() -> Bool {
        #if ENABLE_OPUS
        opusDecoderRegistered
        #else
        false
        #endif
    }

    /// Whether a Vorbis decoder is registered, or known to exist.
    @cxx
    @implementation
    public static func isVorbisDecoderAvailable() -> Bool {
        #if ENABLE_VORBIS
        registerVorbisDecoderIfNeeded() || hasVorbisDecoder.withLock { $0 ?? false }
        #else
        false
        #endif
    }

    /// Whether the Vorbis decoder is registered, after registering it on the first call.
    @cxx
    @implementation
    public static func registerVorbisDecoderIfNeeded() -> Bool {
        #if ENABLE_VORBIS
        vorbisDecoderRegistered
        #else
        false
        #endif
    }
}

// MARK: Opus

// Refer to https://tools.ietf.org/html/rfc6716#section-3:
// Section 3.1. The TOC Byte
// Table 2: TOC Byte Configuration Parameters
// Column 4: Frame Sizes, in milliseconds.
private let opusFrameSizesInMilliseconds: [Double] = [
    10, 20, 40, 60,
    10, 20, 40, 60,
    10, 20, 40, 60,
    10, 20,
    10, 20,
    2.5, 5, 10, 20,
    2.5, 5, 10, 20,
    2.5, 5, 10, 20,
    2.5, 5, 10, 20,
]

private func opusConfigToFrameDurationSeconds(_ config: UInt8) -> Double {
    guard Int(config) < opusFrameSizesInMilliseconds.count else {
        assertionFailure()
        return 20 / 1000 // The most common Opus frame duration.
    }
    return opusFrameSizesInMilliseconds[Int(config)] / 1000
}

// Column 3: Bandwidth.
private func opusConfigToBandwidth(_ config: UInt8) -> Int32 {
    switch config {
    case 0...3: return opusBandwidthNarrowband
    case 4...7: return opusBandwidthMediumband
    case 8...11: return opusBandwidthWideband
    case 12...13: return opusBandwidthSuperwideband
    case 14...15: return opusBandwidthFullband
    case 16...19: return opusBandwidthNarrowband
    case 20...23: return opusBandwidthWideband
    case 24...27: return opusBandwidthSuperwideband
    case 28...31: return opusBandwidthFullband
    default:
        assertionFailure()
        return 0
    }
}

// What an Opus packet's TOC byte, and a code 3 packet's frame count byte, give.
struct OpusTOC {
    var frameDurationSeconds: Double
    var bandwidth: Int32
    var framesPerPacket: UInt8 = 0
    var isVBR = false
    var hasPadding = false
}

// https://tools.ietf.org/html/rfc6716
// 3.1. The TOC Byte
//
//    A well-formed Opus packet MUST contain at least one byte [R1]. This
//    byte forms a table-of-contents (TOC) header that signals which of the
//    various modes and configurations a given packet uses. It is composed
//    of a configuration number, "config", a stereo flag, "s", and a frame
//    count code, "c", arranged as illustrated in Figure 1.
//
//        0 1 2 3 4 5 6 7
//       +-+-+-+-+-+-+-+-+
//       | config  |s| c |
//       +-+-+-+-+-+-+-+-+
func parseOpusTOC(_ frameData: Span<UInt8>) -> OpusTOC? {
    guard frameData.count >= 1 else {
        return nil
    }

    let tocByte = frameData[0]
    let config = (tocByte & 0b1111_1000) >> 3
    var toc = OpusTOC(frameDurationSeconds: opusConfigToFrameDurationSeconds(config), bandwidth: opusConfigToBandwidth(config))

    switch tocByte & 0b0000_0011 {
    case 0:
        toc.framesPerPacket = 1
    case 1, 2:
        toc.framesPerPacket = 2
    default:
        // 3.2.5. Code 3: A Signaled Number of Frames in the Packet
        //
        //    Code 3 packets MUST have at least 2 bytes [R6,R7]. The TOC byte is followed by a byte encoding the number
        //    of frames in the packet in bits 2 to 7 (marked "M"), with bit 1 indicating whether or not Opus padding is
        //    inserted (marked "p"), and bit 0 indicating VBR (marked "v").
        //
        //        0 1 2 3 4 5 6 7
        //       +-+-+-+-+-+-+-+-+
        //       |v|p|     M     |
        //       +-+-+-+-+-+-+-+-+
        guard frameData.count >= 2 else {
            return nil
        }
        let frameCountByte = frameData[1]
        toc.isVBR = (frameCountByte & 0b1000_0000) >> 7 == 1
        toc.hasPadding = (frameCountByte & 0b0100_0000) >> 6 == 1
        toc.framesPerPacket = frameCountByte & 0b0011_1111
    }
    return toc
}

// https://tools.ietf.org/html/rfc7845
// 5.1. Identification Header: "OpusHead", the version, the channel count, the pre-skip (16 bits, little endian), the
// input sample rate (32 bits, little endian), the output gain (16 bits, little endian) and the channel mapping family,
// and then an optional channel mapping table.
private let opusHeaderSize = WebCore.kOpusHeaderSize
private let opusHeadSignature: [UInt8] = Array("OpusHead".utf8)

extension WebCore {
    /// parseOpusPrivateData(): the cookie from an Opus identification header and, when there is one, a frame's TOC.
    @cxx
    @implementation
    public static func parseOpusPrivateDataImpl(
        _ privateData: WebCore.MediaParserBytes,
        _ frameData: WebCore.MediaParserBytes
    ) -> WebCore.OpusCookieParseResult {
        var result = WebCore.OpusCookieParseResult()
        let header: Span<UInt8> = privateData.span()
        guard header.count >= opusHeaderSize else {
            return result
        }
        for index in 0..<opusHeadSignature.count where header[index] != opusHeadSignature[index] {
            return result
        }

        var cookie = WebCore.OpusCookieContents()
        cookie.version = header[8]
        cookie.channelCount = header[9]
        cookie.preSkip = UInt16(header[10]) | UInt16(header[11]) << 8
        cookie.sampleRate = UInt32(header[12]) | UInt32(header[13]) << 8 | UInt32(header[14]) << 16 | UInt32(header[15]) << 24
        cookie.outputGain = Int16(bitPattern: UInt16(header[16]) | UInt16(header[17]) << 8)
        cookie.mappingFamily = header[18]

        let frame: Span<UInt8> = frameData.span()
        if !frame.isEmpty {
            guard let toc = parseOpusTOC(frame) else {
                return result
            }
            cookie.frameDuration = WTF.Seconds(toc.frameDurationSeconds)
            cookie.bandwidth = toc.bandwidth
            cookie.framesPerPacket = toc.framesPerPacket
            cookie.isVBR = toc.isVBR
            cookie.hasPadding = toc.hasPadding
        }
        result.cookie = cookie
        result.valid = true
        return result
    }

    /// cookieFromOpusCookieContents()'s computed form, for a build without AUDIOFORMATPROPERTY_VARIABLEPACKET_SUPPORTED: Core
    /// Audio's Opus header, seven big-endian 32-bit words.
    @cxx
    @implementation
    public static func cookieFromOpusCookieContentsImpl(_ cookie: WebCore.OpusCookieContents) -> WebCore.MediaParserByteVector {
        let samplesPerPacket = Double(cookie.framesPerPacket) * (cookie.frameDuration.seconds() * Double(cookie.sampleRate))
        let words: [UInt32] = [
            opusApplicationAudio,
            cookie.sampleRate,
            // Out-of-range values, undefined in C++, convert as on arm64.
            UInt32(arm64Truncating: samplesPerPacket),
            UInt32(bitPattern: cookie.bandwidth),
            UInt32(cookie.channelCount),
            1, // Use in-band FEC.
            0, // The final range of the encoder.
        ]
        var magicCookie = WebCore.MediaParserByteVector()
        for word in words {
            magicCookie.appendParserBytes(contentsOf: bigEndianBytes(word))
        }
        return magicCookie
    }

    /// createOpusPrivateData(): an Opus identification header for a stream of at most two channels.
    @cxx
    @implementation
    public static func createOpusPrivateDataImpl(
        _ sampleRate: Double,
        _ channelCount: UInt32,
        _ preSkip: UInt16
    ) -> WebCore.MediaParserByteVector {
        var bytes = opusHeadSignature
        bytes.reserveCapacity(opusHeaderSize)
        bytes.append(1) // The Opus version.
        bytes.append(UInt8(truncatingIfNeeded: channelCount))
        bytes.append(contentsOf: hostBytes(preSkip))
        // Out-of-range values, undefined in C++, convert as on arm64.
        bytes.append(contentsOf: hostBytes(UInt32(arm64Truncating: sampleRate))) // The original input sample rate in Hz.
        bytes.append(contentsOf: hostBytes(UInt16(0))) // The output gain in dB.
        bytes.append(0) // The channel mapping family.
        var magicCookie = WebCore.MediaParserByteVector()
        magicCookie.appendParserBytes(contentsOf: bytes)
        return magicCookie
    }
}

// MARK: Vorbis

extension WebCore {
    /// The Core Audio magic cookie of a Matroska Vorbis CodecPrivate, empty when it's too small.
    @cxx
    @implementation
    public static func cookieFromVorbisCodecPrivateImpl(_ codecPrivateData: WebCore.MediaParserBytes) -> WebCore.MediaParserByteVector {
        // https://tools.ietf.org/html/draft-ietf-cellar-codec-03
        // 6.4.15. A_VORBIS
        // Codec ID: A_VORBIS
        // Codec Name: Vorbis
        // Initialization: The "Private Data" contains the first three Vorbis packet in order. The lengths of the
        // packets precedes them. The actual layout is:
        // - Byte 1: number of distinct packets '"#p"' minus one inside the CodecPrivate block.This MUST be '2'
        //   for current (as of 2016-07-08) Vorbis headers.
        // - Bytes 2..n: lengths of the first '"#p"' packets, coded in Xiph-style lacing. The length of the last
        //   packet is the length of the CodecPrivate block minus the lengths coded in these bytes minus one.
        // - Bytes n+1..: The Vorbis identification header, followed by the Vorbis comment header followed by the
        //   codec setup header.
        var cookieData = WebCore.MediaParserByteVector()
        let data: Span<UInt8> = codecPrivateData.span()
        let vorbisMinimumCookieSize = 3
        let dataCount = data.count
        guard dataCount >= vorbisMinimumCookieSize else {
            mediaLog.error("cookieFromVorbisCodecPrivate: codec private data too small (\(dataCount))")
            return cookieData
        }

        if audioVariablePacketSupported {
            cookieData.appendParserBytes(contentsOf: [2])
            cookieData.appendParserBytes(contentsOf: data.extracting(droppingFirst: 1))
            return cookieData
        }

        // Despite the "This MUST be '2'" comment in the IETF document, packet count is not always equal to
        // 2 in real-word files, so ignore that field.
        let idHeaderSize = Int(data[1])
        let commentHeaderSize = Int(data[2])
        let headers = data.extracting(droppingFirst: 3)
        let calculatedHeaderSize = idHeaderSize + commentHeaderSize
        let headersCount = headers.count
        guard calculatedHeaderSize <= headersCount else {
            mediaLog.error(
                "cookieFromVorbisCodecPrivate: codec private data too small (\(headersCount)) for header sizes (\(calculatedHeaderSize))"
            )
            return cookieData
        }

        let idHeader = headers.extracting(0..<idHeaderSize)
        let commentHeader = headers.extracting(idHeaderSize..<calculatedHeaderSize)
        let codecSetupHeader = headers.extracting(droppingFirst: calculatedHeaderSize)

        cookieData.appendParserBytes(contentsOf: hostBytes(UInt16(idHeaderSize)))
        cookieData.appendParserBytes(contentsOf: idHeader)
        cookieData.appendParserBytes(contentsOf: hostBytes(UInt16(commentHeaderSize)))
        cookieData.appendParserBytes(contentsOf: commentHeader)
        cookieData.appendParserBytes(contentsOf: hostBytes(UInt16(truncatingIfNeeded: codecSetupHeader.count)))
        cookieData.appendParserBytes(contentsOf: codecSetupHeader)
        return cookieData
    }
}

// MARK: AudioInfo

extension WebCore {
    /// createAudioInfoForFormat()'s AudioToolbox half: the first playable format for a codec's magic cookie.
    @cxx
    @implementation
    public static func audioFormatForCookieImpl(
        _ formatID: UInt32,
        _ magicCookie: WebCore.MediaParserBytes
    ) -> WebCore.AudioFormatForCookieResult {
        var result = WebCore.AudioFormatForCookieResult()
        guard let item = firstPlayableFormat(formatID, magicCookie.span()) else {
            return result
        }
        mediaLog.debug(
            "createAudioFormatDescriptionForFormat for layout \(makeLogString(WebCore.channelLayoutDescription(item.mChannelLayoutTag)))"
        )
        let description = item.mASBD
        // Out-of-range values, undefined in C++, convert as on arm64.
        result.rate = UInt32(arm64Truncating: description.mSampleRate)
        result.channels = description.mChannelsPerFrame
        result.framesPerPacket = description.mFramesPerPacket
        result.valid = true
        return result
    }
}

// The AudioToolbox calls read the cookie through a pointer in formatInfo, a local, which points into cookieData, held
// until the last call returns; each call's other pointers are locals or the list's array, held for the call.
private func firstPlayableFormat(_ formatID: UInt32, _ cookie: Span<UInt8>) -> AudioFormatListItem? {
    // The cookie's one copy, which the calls read in place.
    let cookieData = Data(copying: cookie.bytes) as NSData
    var formatInfo = unsafe AudioFormatInfo()
    unsafe formatInfo.mASBD.mFormatID = formatID
    unsafe formatInfo.mMagicCookieSize = UInt32(truncatingIfNeeded: cookieData.length)
    // The cookie's bytes, which cookieData owns until the end of this function.
    unsafe formatInfo.mMagicCookie = cookieData.bytes
    defer { withExtendedLifetime(cookieData) {} }
    // The size is sizeof(formatInfo), the type's stride.
    let specifierSize = unsafe UInt32(MemoryLayout<AudioFormatInfo>.stride)

    var formatListSize: UInt32 = 0
    // The callee reads formatInfo, a local whose cookie pointer is valid for the call, and writes the size to the local out-parameter.
    var error = unsafe AudioFormatGetPropertyInfo(kAudioFormatProperty_FormatList, specifierSize, &formatInfo, &formatListSize)
    guard error == noErr else {
        mediaLog.error(
            "createAudioFormatDescriptionForFormat::kAudioFormatProperty_FormatList failed with error \(error) (\(errorCharacters(error)))"
        )
        return nil
    }
    let listCount = Int(formatListSize) / MemoryLayout<AudioFormatListItem>.stride
    var formatList = [AudioFormatListItem](repeating: AudioFormatListItem(), count: listCount)
    // The callee reads formatInfo as above, and writes at most formatListSize bytes to the list, which has room for them, and the size to the local out-parameter.
    error = unsafe AudioFormatGetProperty(kAudioFormatProperty_FormatList, specifierSize, &formatInfo, &formatListSize, &formatList)
    guard error == noErr else {
        mediaLog.error(
            "createAudioFormatDescriptionForFormat::kAudioFormatProperty_FormatList failed with error \(error) (\(errorCharacters(error)))"
        )
        return nil
    }
    var itemIndex: UInt32 = 0
    var indexSize = UInt32(MemoryLayout<UInt32>.size)
    // The callee reads formatListSize bytes of the list, and writes one index to the local out-parameter.
    error = unsafe AudioFormatGetProperty(
        kAudioFormatProperty_FirstPlayableFormatFromList,
        formatListSize,
        formatList,
        &indexSize,
        &itemIndex
    )
    guard error == noErr else {
        mediaLog.error(
            "createAudioFormatDescriptionForFormat::kAudioFormatProperty_FirstPlayableFormatFromList failed with error \(error) (\(errorCharacters(error)))"
        )
        return nil
    }
    // An index past the list traps, as Vector's subscript does.
    return formatList[Int(itemIndex)]
}

// What %.4s prints of an OSStatus's address: its bytes in memory order, up to the first zero.
private func errorCharacters(_ error: OSStatus) -> Swift.String {
    let bytes = [0, 8, 16, 24].map { UInt8(truncatingIfNeeded: UInt32(bitPattern: error) >> UInt32($0)) }
    return Swift.String(decoding: bytes.prefix { $0 != 0 }, as: Unicode.UTF8.self)
}

#endif // ENABLE_WEBCORE_SWIFT
