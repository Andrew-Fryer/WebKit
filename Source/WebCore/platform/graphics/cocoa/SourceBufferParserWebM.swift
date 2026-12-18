// Copyright (C) 2020-2024 Apple Inc. All rights reserved.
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

// MEDIA_SOURCE is off on Mac Catalyst, watchOS and tvOS.
#if ENABLE_MEDIA_SOURCE

import CoreMedia
import CxxStdlib
import WebCore_Private.Core.AV1UtilitiesCocoa
import WebCore_Private.Core.AudioTrackPrivateWebM
import WebCore_Private.Core.MediaSourceSwiftTypes
import WebCore_Private.Core.SourceBufferParserWebM
import WebCore_Private.Core.VP9UtilitiesCocoa
import WebCore_Private.Core.WebMAudioUtilitiesCocoa

// libwebm's status codes (webm/status.h), the ones a body returns or compares.
private let statusOK: Int32 = webm.Status.kOkCompleted.rawValue
private let statusWouldBlock: Int32 = webm.Status.kWouldBlock.rawValue
private let statusEndOfFile: Int32 = webm.Status.kEndOfFile.rawValue
private let statusNotEnoughMemory: Int32 = webm.Status.kNotEnoughMemory.rawValue

extension webm.TrackEntry {
    // What the audio and video WebM tracks read alike: the ID, label, language, index and default enabled state.
    var webMTrackID: WebCore.TrackID {
        if track_uid.is_present() {
            return WebCore.webMElementValue(track_uid)
        }
        if track_number.is_present() {
            return WebCore.webMElementValue(track_number)
        }
        assertionFailure()
        return 0
    }

    var webMTrackName: WTF.String {
        name.is_present() ? WebCore.webMStringFromUTF8(WebCore.webMElementValue(name)) : emptyWTFString()
    }

    var webMTrackLanguage: WTF.String {
        language.is_present() ? WebCore.webMStringFromUTF8(WebCore.webMElementValue(language)) : emptyWTFString()
    }

    var webMTrackIndex: Int32 {
        if track_number.is_present() {
            return Int32(truncatingIfNeeded: WebCore.webMElementValue(track_number))
        }
        return 0
    }

    var webMTrackDefaultEnabled: WebCore.OptionalBool {
        if is_enabled.is_present() {
            return .init(WebCore.webMElementValue(is_enabled))
        }
        return .init()
    }
}

private func webmStatus(_ code: Int32) -> webm.Status {
    webm.Status(code)
}

private func webmStatus(_ code: WebCore.WebMParser.ErrorCode) -> webm.Status {
    webm.Status(code.rawValue)
}

private func startsWith(_ string: Swift.String, _ prefix: Swift.String) -> Bool {
    string.utf8.starts(with: prefix.utf8)
}

// equalLettersIgnoringASCIICase: `lowercase` is already lowercase. Each byte is folded as WTF's toASCIILowerUnchecked
// folds it, with 0x20 set whatever the byte, as it is compared, with no copy.
private func equalLettersIgnoringASCIICase(_ string: Swift.String, _ lowercase: Swift.String) -> Bool {
    string.utf8.elementsEqual(lowercase.utf8) { ($0 | 0x20) == $1 }
}

extension WebCore.WebMParser {
    fileprivate func log(_ level: WTFLogLevel, _ method: Swift.String) {
        guard self.hasLogger() else {
            return
        }
        mediaSourceLogLine(self.logger(), self.logChannel(), level, "WebMParser", self.logIdentifier(), method)
    }

    fileprivate func log(_ level: WTFLogLevel, _ method: Swift.String, _ message: @autoclosure () -> Swift.String) {
        guard self.hasLogger() else {
            return
        }
        mediaSourceLogLine(self.logger(), self.logChannel(), level, "WebMParser", self.logIdentifier(), method, message)
    }

    // The codec names the track entries and the MIME codecs parameter use are ASCII; the match is case sensitive.
    @cxx
    @implementation
    func isSupportedVideoCodecName(_ name: WTF.String) -> Bool {
        let name = makeSwiftString(name)
        var supported = name == "V_VP8" || name == "V_VP9"
        #if ENABLE_AV1
        supported = supported || name == "V_AV1"
        #endif
        return supported || (name == "V_MPEG4/ISO/AVC" && self.m_allowLimitedMatroska)
    }

    @cxx
    @implementation
    func isSupportedAudioCodecName(_ name: WTF.String) -> Bool {
        let name = makeSwiftString(name)
        return name == "A_VORBIS" || name == "A_OPUS" || (name == "A_PCM/FLOAT/IEEE" && self.m_allowLimitedMatroska)
    }

    @cxx
    @implementation
    func parseSegment() -> Int32 {
        while true {
            self.m_status = self.feedReader()
            if self.m_status.ok() || self.m_status.code == statusEndOfFile || self.m_status.code == statusWouldBlock {
                self.reclaimSegments()

                // We always keep one sample queued in order to calculate the video sample's time, return it now.
                self.flushPendingVideoSamples()
                return 0
            }

            if self.m_status.code != WebCore.WebMParser.ErrorCode.ReceivedEbmlInsideSegment.rawValue {
                break
            }

            // The WebM Byte Stream Format <https://w3c.github.io/media-source/webm-byte-stream-format.html>
            // states that an "Initialization Segment" starts with an Ebml Element followed by a Segment Element,
            // and that a "Media Segment" is a single Cluster Element. However, since Cluster Elements are contained
            // within a Segment Element, this means that a new Ebml Element can be appended at any time while the
            // parser is still parsing children of a Segment Element. In this scenario, "rewind" the reader to the
            // position of the incoming Ebml Element, and reset the parser, which will cause the Ebml element to be
            // parsed as a top-level element, rather than as a child of the Segment.
            guard let position = Optional(fromCxx: self.m_rewindToPosition), self.rewindReader(position) else {
                self.log(.Error, "parse", "failed to rewind reader")
                break
            }
            self.m_rewindToPosition = .init()

            self.log(.Always, "parse", "received Ebml element while parsing Segment element. Rewound reader and reset parser, retrying")
            self.parserDidSeek()
            self.m_state = .None
        }

        // The append is rejected: drop the samples queued by the partially parsed media segment.
        self.discardPendingVideoSamples()

        return self.m_status.code
    }

    /// Returns the parser to the start of a segment, dropping the partial initialization segment and the current block.
    @cxx
    @implementation
    public func resetState() {
        self.log(.Info, "resetState")
        if self.hasParser() {
            self.parserDidSeek()
        }
        self.resetSegmentReader()
        self.m_state = self.m_initializationSegmentProcessed ? .ReadingSegment : .None
        self.dropInitializationSegment()
        self.m_initializationSegmentEncountered = false
        self.clearCurrentBlock()
        for index in 0..<self.m_tracks.size() {
            self.m_tracks[index].get().reset()
        }
    }

    /// Discards the data the reader holds and makes the parser seek.
    @cxx
    @implementation
    public func reset() {
        self.log(.Info, "reset")
        self.resetSegmentReader()
        self.parserDidSeek()
    }

    /// Sets the logger and the identifier of the log lines.
    @cxx
    @implementation
    public func setLogger(_ newLogger: borrowing WTF.Logger, _ newLogIdentifier: UInt64) {
        self.m_logger = .init(newLogger)
        self.m_logIdentifier = newLogIdentifier
        self.log(.Always, "setLogger")
    }

    /// Drops the parser, the tracks, the initialization segment and the current block.
    @cxx
    @implementation
    public func invalidate() {
        self.log(.Info, "invalidate")
        self.dropParser()
        self.m_tracks.clear()
        self.dropInitializationSegment()
        self.clearCurrentBlock()
    }

    @cxx
    @implementation
    func formatDescriptionChangedForTrackData(_ trackData: WebCore.WebMParser.TrackData) {
        if trackData.formatDescription().get() != nil {
            self.provideFormatDescription(trackData)
        }
    }

    // The webm::Callback overrides' bodies.

    @cxx
    @implementation
    func elementBegin(_ metadata: webm.ElementMetadata) -> WebCore.WebMCallbackResult {
        if self.m_state == .ReadingSegment && metadata.id == .ebml {
            self.m_rewindToPosition = .init(metadata.position)
            return WebCore.WebMCallbackResult(status: webmStatus(.ReceivedEbmlInsideSegment), action: .read)
        }

        if (self.m_state == .None && metadata.id != .ebml && metadata.id != .segment)
            || (self.m_state == .ReadingSegment && metadata.id != .info && metadata.id != .tracks && metadata.id != .cluster)
        {
            return WebCore.WebMCallbackResult(status: webmStatus(statusOK), action: .skip)
        }

        if metadata.id == .ebml {
            self.m_state = .ReadingEbml
        } else if metadata.id == .segment {
            self.m_state = .ReadingSegment
        } else if metadata.id == .info {
            self.m_state = .ReadingInfo
        } else if metadata.id == .tracks {
            self.m_state = .ReadingTracks
        } else if metadata.id == .trackEntry {
            self.m_state = .ReadingTrack
        } else if metadata.id == .cluster {
            self.m_state = .ReadingCluster
        }

        // Apply some sanity check; libwebm::StringParser will read the content into a std::string and ByteParser into a std::vector
        var maxElementSizeAllowed: UInt64? = nil
        switch metadata.id {
        case .chapterStringUid, .chapString, .chapLanguage, .chapCountry, .docType, .title, .muxingApp, .writingApp,
            .tagName, .tagLanguage, .tagString, .targetType, .name, .language, .codecId, .codecName:
            maxElementSizeAllowed = 1 * 1024 * 1024 // 1MiB
        case .blockAdditional, .contentEncKeyId, .projectionPrivate, .tagBinary:
            maxElementSizeAllowed = 16 * 1024 * 1024 // 16MiB
        default:
            break
        }
        if let maxElementSizeAllowed, metadata.size >= maxElementSizeAllowed {
            return WebCore.WebMCallbackResult(status: webmStatus(statusNotEnoughMemory), action: .read)
        }

        return WebCore.WebMCallbackResult(status: webmStatus(statusOK), action: .read)
    }

    @cxx
    @implementation
    func elementEnd(_ metadata: webm.ElementMetadata) -> webm.Status {
        if metadata.id == .ebml || metadata.id == .segment {
            self.m_state = .None
        } else if metadata.id == .info || metadata.id == .tracks || metadata.id == .cluster {
            self.m_state = .ReadingSegment
        } else if metadata.id == .trackEntry {
            self.m_state = .ReadingTracks
        }

        if metadata.id == .tracks {
            if self.keyIDCount() > 0 && !self.canDecryptContent() {
                self.log(.Error, "OnElementEnd", "Encountered encrypted content without an key request callback")
                return webmStatus(.ContentEncrypted)
            }

            if self.m_initializationSegmentEncountered {
                self.deliverInitializationSegment()
            }
            self.m_initializationSegmentEncountered = false
            self.dropInitializationSegment()
            self.m_initializationSegmentProcessed = true

            for index in 0..<self.keyIDCount() {
                self.deliverKeyID(index)
            }
            self.clearKeyIDs()
        }

        return webmStatus(statusOK)
    }

    @cxx
    @implementation
    func segmentBegin(_ metadata: webm.ElementMetadata) -> WebCore.WebMCallbackResult {
        if !self.m_initializationSegmentEncountered {
            self.log(.Error, "OnSegmentBegin", "Encountered Segment before Embl")
            return WebCore.WebMCallbackResult(status: webmStatus(.InvalidInitSegment), action: .read)
        }
        return WebCore.WebMCallbackResult(status: webmStatus(statusOK), action: .read)
    }

    @cxx
    @implementation
    func blockBegin(_ metadata: webm.ElementMetadata, _ block: webm.Block) -> WebCore.WebMCallbackResult {
        self.setCurrentBlock(block)
        self.m_currentDuration = .zero
        return WebCore.WebMCallbackResult(status: webmStatus(statusOK), action: .read)
    }

    @cxx
    @implementation
    func blockEnd(_ metadata: webm.ElementMetadata, _ block: webm.Block) -> webm.Status {
        self.clearCurrentBlock()
        self.m_currentDuration = .zero
        return webmStatus(statusOK)
    }

    @cxx
    @implementation
    func simpleBlockBegin(_ metadata: webm.ElementMetadata, _ block: webm.SimpleBlock) -> WebCore.WebMCallbackResult {
        self.setCurrentBlock(block)
        self.m_currentDuration = .zero
        return WebCore.WebMCallbackResult(status: webmStatus(statusOK), action: .read)
    }

    @cxx
    @implementation
    func simpleBlockEnd(_ metadata: webm.ElementMetadata, _ block: webm.SimpleBlock) -> webm.Status {
        self.clearCurrentBlock()
        self.m_currentDuration = .zero
        return webmStatus(statusOK)
    }

    @cxx
    @implementation
    func blockGroupBegin(_ metadata: webm.ElementMetadata) -> WebCore.WebMCallbackResult {
        // Flush any pending samples, so that the only pending samples after BlockGroup ends
        // are those from this block group.
        self.flushPendingVideoSamples()

        return WebCore.WebMCallbackResult(status: webmStatus(statusOK), action: .read)
    }
}

private let nanosecondsPerSecond: UInt64 = 1_000_000_000

extension WebCore.WebMParser.VideoTrackData {
    // The track's default duration in nanoseconds, if present. track() returns a reference, which Swift imports only as a pointer.
    private func defaultDurationNanoseconds() -> UInt64? {
        // FIXME: Remove the second spelling when WebKit no longer builds its Swift with Swift 6.4.
        #if compiler(>=6.2) && hasFeature(ImportUnsafeCxxMethodsAsAlwaysUnsafe)
        // Safety: the element is copied out while this track data holds its track entry.
        let element = unsafe self.track().pointee.default_duration
        #else
        // Safety: the element is copied out while this track data holds its track entry.
        let element = unsafe self.__trackUnsafe().pointee.default_duration
        #endif
        if !element.is_present() {
            return nil
        }
        return WebCore.webMElementValue(element)
    }

    @cxx
    @implementation
    func flushPendingSamples() {
        // We haven't been able to calculate the duration of the last sample as none will follow.
        // We set its duration to the track's default duration, or if not known the time of the last sample processed.
        guard let firstPresentationTime = Optional(fromCxx: self.firstPendingPresentationTime()) else { return }

        let presentationTime = Optional(fromCxx: self.m_lastPresentationTime) ?? firstPresentationTime
        var duration = WTF.MediaTime()
        if let defaultDuration = self.defaultDurationNanoseconds() {
            // The product and quotient are uint64_t, which wraps on overflow, and the quotient converts to MediaTime's
            // int64_t by truncation.
            let scale = presentationTime.timeScale()
            let value = (defaultDuration &* UInt64(scale)) / nanosecondsPerSecond
            duration = WTF.MediaTime(Int64(truncatingIfNeeded: value), scale, UInt8(WTF.MediaTime.Valid))
        } else if let lastDuration = Optional(fromCxx: self.m_lastDuration) {
            duration = lastDuration
        }
        self.processPendingMediaSamples(presentationTime + duration)
        self.m_lastPresentationTime = .init()
    }

    @cxx
    @implementation
    func discardPendingSamples() {
        // The media segment those samples belong to was rejected; they must not be emitted, and the
        // duration of the next segment's first sample must not be derived from them.
        self.m_pendingMediaSamples.clear()
        self.m_lastDuration = .init()
        self.m_lastPresentationTime = .init()
    }
}
extension WebCore.SourceBufferParserWebM {
    fileprivate func log(_ level: WTFLogLevel, _ method: Swift.String) {
        guard self.hasLogger() else {
            return
        }
        mediaSourceLogLine(self.logger(), self.logChannel(), level, "SourceBufferParserWebM", self.logIdentifier(), method)
    }

    fileprivate func log(_ level: WTFLogLevel, _ method: Swift.String, _ message: @autoclosure () -> Swift.String) {
        guard self.hasLogger() else {
            return
        }
        mediaSourceLogLine(self.logger(), self.logChannel(), level, "SourceBufferParserWebM", self.logIdentifier(), method, message)
    }

    @cxx
    @implementation
    override func flushPendingMediaData() {
    }

    @cxx
    @implementation
    override func invalidate() {
        self.log(.Info, "invalidate")
        self.m_parser.get().invalidate()
    }

    @cxx
    @implementation
    override func setMinimumAudioSampleDuration(_ duration: Float) {
        self.log(.Info, "setMinimumAudioSampleDuration", makeSwiftString(WTF.String.number(duration)))
        self.m_minimumAudioSampleDuration = WTF.MediaTime.createWithFloat(duration)
    }

    @cxx
    @implementation
    public override func setLogger(_ newLogger: borrowing WTF.Logger, _ newLogIdentifier: UInt64) {
        self.m_logger = .init(newLogger)
        self.m_logIdentifier = newLogIdentifier
        self.log(.Always, "setLogger")

        self.m_parser.get().setLogger(newLogger, newLogIdentifier)
    }

    @cxx
    @implementation
    static func isContentTypeSupported(
        _ type: WebCore.ContentType,
        _ supportsLimitedMatroska: Bool
    ) -> WebCore.MediaPlayerEnums.SupportsType {
        #if ENABLE_VP9 || ENABLE_VORBIS || ENABLE_OPUS
        if !WebCore.SourceBufferParserWebM.isAvailable() {
            return .IsNotSupported
        }

        let containerType = makeSwiftString(type.containerType())
        let isAudioContainerType = equalLettersIgnoringASCIICase(containerType, "audio/webm")
        let isVideoContainerType = equalLettersIgnoringASCIICase(containerType, "video/webm")
        if !isAudioContainerType && !isVideoContainerType {
            return .IsNotSupported
        }

        var isAnyAudioCodecAvailable = false
        #if ENABLE_VORBIS
        if WebCore.isVorbisDecoderAvailable() {
            isAnyAudioCodecAvailable = true
        }
        #endif
        #if ENABLE_OPUS
        if WebCore.isOpusDecoderAvailable() {
            isAnyAudioCodecAvailable = true
        }
        #endif

        if isAudioContainerType && !isAnyAudioCodecAvailable {
            return .IsNotSupported
        }

        var isAnyCodecAvailable = isAnyAudioCodecAvailable
        #if ENABLE_VP9
        if WebCore.isVP9DecoderAvailable() {
            isAnyCodecAvailable = true
        }
        if WebCore.isVP8DecoderAvailable() {
            isAnyCodecAvailable = true
        }
        #endif

        if !isAnyCodecAvailable {
            return .IsNotSupported
        }

        let codecs = type.codecs()
        if codecs.isEmpty() {
            return .MayBeSupported
        }

        for index in 0..<codecs.size() {
            let codecString: WTF.String = codecs[index]
            let codec = makeSwiftString(codecString)
            #if ENABLE_VP9
            let isVP9 = startsWith(codec, "vp09") || codec == "vp9" || codec == "vp9.0"
            let isVP8 = startsWith(codec, "vp08") || codec == "vp8" || codec == "vp8.0"
            if isVP9 || isVP8 {
                if isVP9 && !WebCore.isVP9DecoderAvailable() {
                    return .IsNotSupported
                }
                if isVP8 && !WebCore.isVP8DecoderAvailable() {
                    return .IsNotSupported
                }

                if !WebCore.SourceBufferParserWebM.isVPCodecSupported(codecString) {
                    return .IsNotSupported
                }

                continue
            }
            #endif

            #if ENABLE_VORBIS
            if codec == "vorbis" {
                if !WebCore.isVorbisDecoderAvailable() {
                    return .IsNotSupported
                }

                continue
            }
            #endif

            #if ENABLE_OPUS
            if codec == "opus" {
                if !WebCore.isOpusDecoderAvailable() {
                    return .IsNotSupported
                }

                continue
            }
            #endif

            #if ENABLE_AV1
            if startsWith(codec, "av01.") && WebCore.av1HardwareDecoderAvailable() {
                continue
            }
            #endif

            if supportsLimitedMatroska && (startsWith(codec, "avc1.") || codec == "pcm") {
                continue
            }

            return .IsNotSupported
        }

        return .IsSupported
        #else
        return .IsNotSupported
        #endif
    }

    // The WebMParser::Callback overrides' bodies.

    @cxx
    @implementation
    func parsedInitializationDataBody(_ initializationSegment: WebCore.SourceBufferParserWebM.InitializationSegmentArgument) {
        self.callOnClientThread(consuming: .init { self.deliverInitializationSegment(initializationSegment) })
    }

    @cxx
    @implementation
    func parsedTrimmingData(_ trackID: UInt64, _ padding: WTF.MediaTime) {
        self.callOnClientThread(
            consuming: .init {
                if Bool(fromCxx: self.m_didParseTrimmingDataCallback) {
                    self.m_didParseTrimmingDataCallback(trackID, padding)
                }
            }
        )
    }

    @cxx
    @implementation
    func contentKeyRequestInitializationDataForTrackIDBody(_ keyID: WebCore.SourceBufferParserWebM.SharedBufferArgument, _ trackID: UInt64)
    {
        self.callOnClientThread(consuming: .init { self.deliverContentKeyRequestInitializationData(keyID, trackID) })
    }

    @cxx
    @implementation
    func formatDescriptionChangedForTrackIDBody(_ formatDescription: WebCore.SourceBufferParserWebM.TrackInfoArgument, _ trackID: UInt64) {
        self.callOnClientThread(consuming: .init { self.deliverFormatDescription(formatDescription, trackID) })
    }
}

#endif // ENABLE_MEDIA_SOURCE
