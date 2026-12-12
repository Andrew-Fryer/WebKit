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
// PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
// OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

// AVAssetMIMETypeCache's extended type query and its multichannel Opus query.

import WebCore_Private.Core.AVAssetMIMETypeCacheSwift

#if ENABLE_VIDEO && USE_AVFOUNDATION

internal import AVFoundation
internal import pal.spi.cocoa.AVFoundationSPI
internal import WebCore_Private.Core.ContentType
internal import wtf.Core.StdLibExtras

#if ENABLE_OPUS

internal import AudioToolbox
internal import pal.spi.cocoa.AudioToolboxSPI
internal import WebCore_Private.Core.WebMAudioUtilitiesCocoa

// AvailableDecodeChannelLayoutTags is an array of AudioChannelLayoutTag objects
// The array is the one the system fills for the Opus decoder's available channel layout tags. The calls are safe:
// each is given a live local of the size it states, and the array's size comes from the first call.
private func opusDecodeChannelLayoutTags() -> [AudioChannelLayoutTag] {
    var asbd = AudioStreamBasicDescription()
    asbd.mFormatID = kAudioFormatOpus
    let specifierSize = UInt32(MemoryLayout<AudioStreamBasicDescription>.size)

    var propertySize: UInt32 = 0
    // Safety: asbd and propertySize are live locals of the sizes the call is given, and it writes only propertySize.
    var error = unsafe AudioFormatGetPropertyInfo(
        kAudioFormatProperty_AvailableDecodeChannelLayoutTags,
        specifierSize,
        &asbd,
        &propertySize
    )
    if error != noErr || propertySize < UInt32(MemoryLayout<AudioChannelLayoutTag>.size) {
        return []
    }

    var tags = [AudioChannelLayoutTag](repeating: 0, count: Int(propertySize) / MemoryLayout<AudioChannelLayoutTag>.size)
    propertySize = UInt32(tags.count * MemoryLayout<AudioChannelLayoutTag>.size)
    // Safety: tags has propertySize bytes, as set above, and asbd and propertySize are live locals.
    error = unsafe AudioFormatGetProperty(
        kAudioFormatProperty_AvailableDecodeChannelLayoutTags,
        specifierSize,
        &asbd,
        &propertySize,
        &tags
    )
    return error == noErr ? tags : []
}

private func isMultichannelOpusDecodeAvailable() -> Bool {
    var maximumDecodeChannelCount: UInt32 = 0
    for tag in opusDecodeChannelLayoutTags() {
        let layoutIndicator = tag & 0xFFFF_0000
        if layoutIndicator == kAudioChannelLayoutTag_Unknown || layoutIndicator == kAudioChannelLayoutTag_DiscreteInOrder {
            continue
        }
        maximumDecodeChannelCount = max(maximumDecodeChannelCount, tag & 0xFFFF)
    }
    return maximumDecodeChannelCount > 2
}

// Computed once, on first use.
private let isMultichannelOpusAvailable: Bool = WebCore.isOpusDecoderAvailable() && isMultichannelOpusDecodeAvailable()

#endif

// Whether `string` has the code units of `literal`, as a String is compared with an ASCIILiteral.
private func hasCodeUnits(_ string: borrowing WTF.String, _ literal: Swift.String) -> Bool {
    let units = literal.utf8.span
    if string.is8Bit() {
        // FIXME: Call HTTPHeaderCodeUnits.equal when a Span<Latin1Character> can be read as a Span<UInt8> safely (no radar: not yet filed).
        let characters: Span<WTF.Latin1Character> = string.span8()
        guard characters.count == units.count else {
            return false
        }
        for index in units.indices where characters[index].value != units[index] {
            return false
        }
        return true
    }
    return HTTPHeaderCodeUnits.equal(string.checkedSpan16(), units)
}

extension WebCore.ContentType {
    fileprivate var isMP4: Bool {
        let containerType: WTF.String = containerType()
        return hasCodeUnits(containerType, "video/mp4") || hasCodeUnits(containerType, "audio/mp4")
    }

    fileprivate func hasCodec(_ codec: Swift.String) -> Bool {
        let codecs = codecs()
        for index in 0..<codecs.size() {
            let element: WTF.String = codecs[index]
            if hasCodeUnits(element, codec) {
                return true
            }
        }
        return false
    }
}

private func replacingFlacWithFLaC(_ raw: borrowing WTF.String) -> WTF.String {
    let flacUnits = ContiguousArray("flac".utf16)
    let fLaCUnits = ContiguousArray("fLaC".utf16)
    let flac = WTF.String(flacUnits.span)
    let fLaC = WTF.String(fLaCUnits.span)
    // Safety: the views don't outlive the call, during which raw, flac and fLaC are alive and unchanged.
    return unsafe WTF.makeStringByReplacingAll(raw, WTF.StringView(flac), WTF.StringView(fLaC))
}

@inline(always)
private func lettersFolded<C: FixedWidthInteger & UnsignedInteger>(_ character: C) -> UInt16 {
    let unit = UInt16(truncatingIfNeeded: character)
    return unit >= 0x41 && unit <= 0x5A ? unit | 0x20 : unit
}

// Whether `spelling` sorts before `characters` folded, as lessThanASCIICaseFolding(literal, string) decides.
private func spellingPrecedesLettersIgnoringASCIICase<C: FixedWidthInteger & UnsignedInteger>(
    _ spelling: Span<UInt8>,
    _ characters: Span<C>
) -> Bool {
    for index in 0..<min(spelling.count, characters.count) {
        let folded = lettersFolded(characters[index])
        if UInt16(spelling[index]) != folded {
            return UInt16(spelling[index]) < folded
        }
    }
    return spelling.count < characters.count
}

// The spellings the checks compare against, one after another, and where each ends: the five unsupported-type spellings
// first (the prefixes video/, audio/ and application/, then video/h264 and video/x-flv), then the sorted static container
// types. One table, so one swift_once guards a call.
private enum SpellingIndex {
    static let videoPrefix = 0
    static let audioPrefix = 1
    static let applicationPrefix = 2
    static let videoH264 = 3
    static let videoFlv = 4
    static let firstStaticType = 5
}

private struct ContainerTypes {
    let characters: [UInt8]
    let ends: [Int]

    init() {
        let types: [Swift.String] = [
            "video/",
            "audio/",
            "application/",
            "video/h264",
            "video/x-flv",
            "application/vnd.apple.mpegurl",
            "application/x-mpegurl",
            "audio/3gpp",
            "audio/aac",
            "audio/aacp",
            "audio/aiff",
            "audio/basic",
            "audio/mp3",
            "audio/mp4",
            "audio/mpeg",
            "audio/mpeg3",
            "audio/mpegurl",
            "audio/mpg",
            "audio/vnd.wave",
            "audio/wav",
            "audio/wave",
            "audio/x-aac",
            "audio/x-aiff",
            "audio/x-m4a",
            "audio/x-mpegurl",
            "audio/x-wav",
            "video/3gpp",
            "video/3gpp2",
            "video/mp4",
            "video/mpeg",
            "video/mpeg2",
            "video/mpg",
            "video/quicktime",
            "video/x-m4v",
            "video/x-mpeg",
            "video/x-mpg",
        ]
        var characters: [UInt8] = []
        var ends: [Int] = []
        for type in types {
            characters.append(contentsOf: type.utf8)
            ends.append(characters.count)
        }
        self.characters = characters
        self.ends = ends
    }
}

private let containerTypes = ContainerTypes()

private func containerTypeRange(_ ends: [Int], _ index: Int) -> Range<Int> {
    (index == 0 ? 0 : ends[index - 1])..<ends[index]
}

private func isUnsupportedContainerType<C: FixedWidthInteger & UnsignedInteger>(_ characters: Span<C>) -> Bool {
    if characters.isEmpty {
        return false
    }

    let table = containerTypes.characters
    let types = table.span
    let ends = containerTypes.ends

    // AVFoundation will return non-video MIME types which it claims to support, but which we
    // do not support in the <video> element. Reject all non video/, audio/, and application/ types.
    let startsWithVideo = HTTPHeaderCodeUnits.startsWithLettersIgnoringASCIICase(
        characters,
        types.extracting(containerTypeRange(ends, SpellingIndex.videoPrefix))
    )
    let startsWithAudio = HTTPHeaderCodeUnits.startsWithLettersIgnoringASCIICase(
        characters,
        types.extracting(containerTypeRange(ends, SpellingIndex.audioPrefix))
    )
    let startsWithApplication = HTTPHeaderCodeUnits.startsWithLettersIgnoringASCIICase(
        characters,
        types.extracting(containerTypeRange(ends, SpellingIndex.applicationPrefix))
    )
    if !startsWithVideo && !startsWithAudio && !startsWithApplication {
        return true
    }

    // Reject types we know AVFoundation does not support that sites commonly ask about.
    let videoH264 = types.extracting(containerTypeRange(ends, SpellingIndex.videoH264))
    let videoFlv = types.extracting(containerTypeRange(ends, SpellingIndex.videoFlv))
    return HTTPHeaderCodeUnits.equalLettersIgnoringASCIICase(characters, videoH264)
        || HTTPHeaderCodeUnits.equalLettersIgnoringASCIICase(characters, videoFlv)
}

// A binary search of the sorted types, then an equality check.
private func isStaticContainerType<C: FixedWidthInteger & UnsignedInteger>(_ characters: Span<C>) -> Bool {
    let table = containerTypes.characters
    let types = table.span
    let ends = containerTypes.ends
    var low = SpellingIndex.firstStaticType
    var high = ends.count
    while low < high {
        let middle = (low + high) / 2
        if spellingPrecedesLettersIgnoringASCIICase(types.extracting(containerTypeRange(ends, middle)), characters) {
            low = middle + 1
        } else {
            high = middle
        }
    }
    return low < ends.count
        && HTTPHeaderCodeUnits.equalLettersIgnoringASCIICase(characters, types.extracting(containerTypeRange(ends, low)))
}

// The characters are the caller's String's, which it keeps allocated and unchanged for the call; nothing this function calls
// writes them, and every Latin-1 code unit is a valid value.
// FIXME: (rdar://186723514) Take the characters as a Span when Swift can receive a std::span safely.
@_expose(Cxx)
func avAssetMIMETypeCacheIsUnsupportedContainerType8(_ type: AVAssetMIMETypeLatin1Span) -> Bool {
    // Safety: the caller keeps the characters allocated and unwritten for the call, as the comments above state.
    isUnsupportedContainerType(unsafe Span<UInt8>(_unsafeCxxSpan: WTF.bytesOfLatin1Characters(type)))
}

// The same for 16-bit characters: every char16_t value is a valid value.
// FIXME: (rdar://186723514) Take the characters as a Span when Swift can receive a std::span safely.
@_expose(Cxx)
func avAssetMIMETypeCacheIsUnsupportedContainerType16(_ type: AVAssetMIMETypeUTF16Span) -> Bool {
    // Safety: the caller keeps the characters allocated and unwritten for the call, as the comments above state.
    isUnsupportedContainerType(unsafe Span<UInt16>(_unsafeCxxSpan: type))
}

// The 8-bit view holds its characters for the call, as above.
// FIXME: (rdar://186723514) Take the characters as a Span when Swift can receive a std::span safely.
@_expose(Cxx)
func avAssetMIMETypeCacheIsStaticContainerType8(_ type: AVAssetMIMETypeLatin1Span) -> Bool {
    // Safety: the caller keeps the characters allocated and unwritten for the call, as the comments above state.
    isStaticContainerType(unsafe Span<UInt8>(_unsafeCxxSpan: WTF.bytesOfLatin1Characters(type)))
}

// The same for 16-bit characters: every char16_t value is a valid value.
// FIXME: (rdar://186723514) Take the characters as a Span when Swift can receive a std::span safely.
@_expose(Cxx)
func avAssetMIMETypeCacheIsStaticContainerType16(_ type: AVAssetMIMETypeUTF16Span) -> Bool {
    // Safety: the caller keeps the characters allocated and unwritten for the call, as the comments above state.
    isStaticContainerType(unsafe Span<UInt16>(_unsafeCxxSpan: type))
}

@cxx
@implementation
func avAssetMIMETypeCacheCanDecodeExtendedType(_ raw: WTF.String) -> Bool {
    let type = WebCore.ContentType(raw)
    let isMP4Type = type.isMP4
    #if ENABLE_OPUS
    // Disclaim support for 'opus' if multi-channel decode is not available.
    if isMP4Type && type.hasCodec("opus") && !isMultichannelOpusAvailable {
        return false
    }
    #endif

    // Some platforms will disclaim support for 'flac', and only support the MP4RA registered `fLaC`
    // codec string for flac, so convert the former to the latter before querying.
    let queried: WTF.String = isMP4Type && type.hasCodec("flac") ? replacingFlacWithFLaC(raw) : raw

    guard let string: Swift.String = queried.createNSString().get() else {
        return false
    }
    if let key = AVFoundationSoftLink.AVURLAssetExtendedMIMETypePlayabilityTreatPlaylistMIMETypesAsISOBMFFMediaDataContainersKey {
        // The internal SDK's option key is an NS_TYPED_ENUM, the public SDK's a String.
        #if USE_APPLE_INTERNAL_SDK
        return AVFoundationClass.AVURLAsset.isPlayableExtendedMIMEType(string, options: [.init(rawValue: key): true])
        #else
        return AVFoundationClass.AVURLAsset.isPlayableExtendedMIMEType(string, options: [key: true])
        #endif
    }
    return AVFoundationClass.AVURLAsset.isPlayableExtendedMIMEType(string)
}

#endif
