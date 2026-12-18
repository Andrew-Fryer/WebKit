// Copyright (C) 2020-2025 Apple Inc. All rights reserved.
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

internal import AVFoundation
import CoreMedia
import Foundation
internal import WebCore_Private.Core.MediaPlayerPrivateAVFoundation
import WebCore_Private.Core.SourceBufferParserAVFObjC
internal import pal.spi.cocoa.AVFoundationSPI

// setLogger stays C++: it exists only under !RELEASE_LOG_DISABLED. The bodies reach the pre-parser, the empty-edit map
// and the callback members through the C++ members SourceBufferParserAVFObjC.h declares for them.
//
// The AVStreamDataParser's delegate is the @objc class below. Its six targets take AVAsset, NSError,
// CMSampleBuffer, NSString, NSData and AVContentKeySpecifier values, which an @cxx member cannot take, so each is a
// Swift-only method in an extension of the foreign parser type. The parser holds no reference to
// the delegate: startListening() makes it and hands it to the parser's C++ member, and stopListening()
// invalidates it and lets it go, so no Swift runs on the parser at refcount 0.

// The codec of a text track's description, copied out.
private func codecName(of info: WebCore.SourceBufferPrivateClient.InitializationSegment.TextTrackInformation) -> WTF.String {
    // makeTextTrackInformation always gives info a description, which info holds for the read; the codec is copied out.
    guard let description = info.description.get() else {
        return WTF.String()
    }
    let codec = unsafe description.codec()
    return codec.toString()
}

extension WebCore.SourceBufferParserAVFObjC {
    fileprivate func log(_ level: WTFLogLevel, _ method: Swift.String) {
        guard self.hasLogger() else {
            return
        }
        mediaSourceLogLine(self.logger(), self.logChannel(), level, "SourceBufferParserAVFObjC", self.logIdentifier(), method)
    }

    fileprivate func log(_ level: WTFLogLevel, _ method: Swift.String, _ message: @autoclosure () -> Swift.String) {
        guard self.hasLogger() else {
            return
        }
        mediaSourceLogLine(self.logger(), self.logChannel(), level, "SourceBufferParserAVFObjC", self.logIdentifier(), method, message)
    }

    @cxx
    @implementation
    static func isContentTypeSupported(_ type: WebCore.ContentType) -> WebCore.MediaPlayerEnums.SupportsType {
        // The class method that maps the codecs is an SPI that Swift cannot import, so C++ builds the extended type.
        WebCore.SourceBufferParserAVFObjC.canDecodeStreamDataParserType(type)
    }

    @cxx
    @implementation
    func appendDataBody(
        _ segment: WebCore.SourceBufferParserAVFObjC.AppendBufferArgument,
        _ appendFlags: WebCore.SourceBufferParser.AppendFlags
    ) -> WebCore.SourceBufferParserAVFObjC.AppendResult {
        log(.Info, "appendData")
        var flags = WebCore.SourceBufferParser.AppendFlags.None
        if m_parserStateWasReset {
            flags = .Discontinuity
            m_parserStateWasReset = false
        }
        if hasPreParser() {
            let result = appendToPreParser(segment, flags)
            if !result.has_value() {
                return result
            }
        } else if let parser = parserForSwift() {
            let data = segment.take().ptr().createNSData().get() as Data
            if flags == .Discontinuity {
                parser.appendStreamData(data, with: .discontinuity)
            } else {
                parser.appendStreamData(data)
            }
        }
        if hasLastErrorCode() {
            return WebCore.SourceBufferParserAVFObjC.parsingError()
        }
        return WebCore.SourceBufferParserAVFObjC.AppendResult()
    }

    @cxx
    @implementation
    override func flushPendingMediaData() {
        log(.Info, "flushPendingMediaData")
        parserForSwift()?.providePendingMediaData()
    }

    @cxx
    @implementation
    override func resetParserState() {
        log(.Info, "resetParserState")
        m_parserStateWasReset = true
        clearEmptyEditOffsets()
        resetPreParser()
    }

    @cxx
    @implementation
    override func invalidate() {
        log(.Info, "invalidate")
        stopListening()
        m_parser = .init()
    }

    @cxx
    @implementation
    func setEmptyEditOffsetsFromInitSegment(_ edits: WebCore.SourceBufferParserAVFObjC.TrackEditInfoVectorArgument) {
        let edits = edits.take()
        clearEmptyEditOffsets()
        for index in 0..<edits.size() {
            let edit = edits[index]
            if !edit.emptyEditOffset.isValid() || !WTF.MediaTime.zero.isLess(than: edit.emptyEditOffset) {
                continue
            }
            log(
                .Always,
                "setEmptyEditOffsetsFromInitSegment",
                "applying empty-edit shift, trackID = \(edit.trackID), offset = \(edit.emptyEditOffset.logJSONString)"
            )
            setEmptyEditOffset(edit.trackID, edit.emptyEditOffset)
        }
    }
}

extension WebCore.SourceBufferParserAVFObjC {
    @cxx
    @implementation
    func startListening() {
        m_listener = .init(WebAVStreamDataParserWithKeySpecifierListener(parser: parserForSwift(), parent: weakThisForSwift()))
    }

    // The delegate's targets (Swift-only). Each is called by the listener for the parser it was made for.
    func didParseStreamDataAsAsset(_ asset: AVAsset) {
        log(.Info, "didParseStreamDataAsAsset", "\(asset)")
        callOnClientThread(
            .init { [self] in
                provideInitializationSegment(asset)
            }
        )
    }

    // Runs on the client thread.
    private func provideInitializationSegment(_ asset: AVAsset) {
        guard hasDidParseInitializationDataCallback() else {
            return
        }
        var segment = WebCore.SourceBufferPrivateClient.InitializationSegment()
        segment.duration = WebCore.SourceBufferParserAVFObjC.initializationSegmentDuration(asset)
        // The soft-linked AVFoundation's deprecated tracks and AVAssetTrack class go through AVFoundationMember and AVFoundationClass.
        for element in (AVFoundationMember.tracks(of: asset)?.tracks ?? NSArray()) as [AnyObject] {
            guard let track = AVFoundationClass.cast(element, to: AVFoundationClass.AVAssetTrack) else {
                continue
            }
            if track.mediaType == AVFoundationSoftLink.AVMediaTypeVideo {
                segment.videoTracks.append(consuming: WebCore.SourceBufferParserAVFObjC.makeVideoTrackInformation(track))
            } else if track.mediaType == AVFoundationSoftLink.AVMediaTypeAudio {
                segment.audioTracks.append(consuming: WebCore.SourceBufferParserAVFObjC.makeAudioTrackInformation(track))
            } else if track.mediaType == AVFoundationSoftLink.AVMediaTypeText && m_configuration.textTracksEnabled {
                var info = WebCore.SourceBufferParserAVFObjC.makeTextTrackInformation(track)
                let codec = codecName(of: info)
                if !(codec == WTF.String("wvtt")) {
                    log(.Always, "provideInitializationSegment", "Ignoring text track of type \(codec.createNSString().get() ?? "")")
                    break
                }
                WebCore.SourceBufferParserAVFObjC.setTextTrack(&info, track)
                segment.textTracks.append(consuming: info)
            } else {
                log(.Always, "provideInitializationSegment", "Ignoring track of type \(track.mediaType.rawValue)")
            }
        }
        callDidParseInitializationDataCallback(consuming: segment)
    }

    func didFailToParseStreamDataWithError(_ error: NSError) {
        log(.Error, "didFailToParseStreamDataWithError", "\(error)")
        setLastErrorCode(Int32(truncatingIfNeeded: error.code))
    }

    // The media type is converted once, here, and every sample the callback receives shares it.
    func didProvideMediaDataForTrackID(_ trackID: UInt64, _ sampleBuffer: CMSampleBuffer, _ nsMediaType: NSString, _ flags: UInt) {
        log(.Info, "didProvideMediaDataForTrackID", "trackID = \(trackID), mediaType = \(nsMediaType)")
        let mediaType = WTF.String(nsMediaType as CFString)
        let offset = emptyEditOffset(trackID)
        callOnClientThread(
            .init { [self] in
                guard hasDidProvideMediaDataCallback() else {
                    return
                }
                let mediaSample = WebCore.MediaSampleAVFObjC.create(sampleBuffer, trackID)
                if offset.isValid() && WTF.MediaTime.zero.isLess(than: offset) {
                    mediaSample.ptr().offsetTimestampsBy(offset)
                }
                if mediaSample.ptr().isHomogeneous() {
                    callDidProvideMediaDataCallback(consuming: mediaSample, trackID, mediaType)
                    return
                }
                let samples = mediaSample.ptr().divideIntoHomogeneousSamples()
                for index in 0..<samples.size() {
                    callDidProvideMediaDataCallback(consuming: samples[index], trackID, mediaType)
                }
            }
        )
    }

    func willProvideContentKeyRequestInitializationDataForTrackID(_ trackID: UInt64) {
        log(.Info, "willProvideContentKeyRequestInitializationDataForTrackID", "trackID = \(trackID)")
        callOnClientThread(
            .init { [self] in
                callWillProvideContentKeyRequestInitializationDataCallback(trackID)
            }
        )
    }

    func didProvideContentKeyRequestInitializationDataForTrackID(_ initData: Data, _ trackID: UInt64) {
        log(.Info, "didProvideContentKeyRequestInitializationDataForTrackID", "trackID = \(trackID)")
        callOnClientThread(
            .init { [self] in
                callDidProvideContentKeyRequestInitializationDataCallback(initData, trackID)
            }
        )
    }

    func didProvideContentKeyRequestSpecifierForTrackID(_ initData: Data?, _ trackID: UInt64) {
        log(.Info, "didProvideContentKeyRequestSpecifierForTrackID", "trackID = \(trackID)")
        callOnClientThread(
            .init { [self] in
                callDidProvideContentKeyRequestIdentifierCallback(initData, trackID)
            }
        )
    }
}

@objc(WebAVStreamDataParserListener)
private class WebAVStreamDataParserListener: NSObject, AVStreamDataParserOutputHandling, WebAVStreamDataParserListeningProtocol {
    fileprivate let parent: WebCore.SourceBufferParserAVFObjC.SourceBufferParserAVFObjCWeakPtr
    fileprivate weak var parser: AVStreamDataParser?

    fileprivate init(parser: AVStreamDataParser, parent: WebCore.SourceBufferParserAVFObjC.SourceBufferParserAVFObjCWeakPtr) {
        self.parent = parent
        self.parser = parser
        super.init()
        parser.setDelegate(self)
    }

    deinit {
        parser?.setDelegate(nil)
    }

    @objc
    nonisolated func invalidate() {
        parser?.setDelegate(nil)
        parser = nil
    }

    @objc(streamDataParser:didParseStreamDataAsAsset:)
    nonisolated func streamDataParser(
        _ streamDataParser: AVStreamDataParser,
        didParseStreamDataAs asset: AVAsset
    ) {
        assert(streamDataParser === parser)
        guard let strongParent = parent.get().get() else {
            return
        }
        strongParent.didParseStreamDataAsAsset(asset)
    }

    @objc(streamDataParser:didParseStreamDataAsAsset:withDiscontinuity:)
    nonisolated func streamDataParser(
        _ streamDataParser: AVStreamDataParser,
        didParseStreamDataAs asset: AVAsset,
        withDiscontinuity discontinuity: Bool
    ) {
        assert(streamDataParser === parser)
        guard let strongParent = parent.get().get() else {
            return
        }
        strongParent.didParseStreamDataAsAsset(asset)
    }

    @objc(streamDataParser:didFailToParseStreamDataWithError:)
    nonisolated func streamDataParser(
        _ streamDataParser: AVStreamDataParser,
        didFailToParseStreamDataWithError error: any Error
    ) {
        assert(streamDataParser === parser)
        guard let strongParent = parent.get().get() else {
            return
        }
        strongParent.didFailToParseStreamDataWithError(error as NSError)
    }

    @objc(streamDataParser:didProvideMediaData:forTrackID:mediaType:flags:)
    nonisolated func streamDataParser(
        _ streamDataParser: AVStreamDataParser,
        didProvideMediaData sample: CMSampleBuffer,
        forTrackID trackID: CMPersistentTrackID,
        mediaType nsMediaType: AVMediaType,
        flags: AVStreamDataParserOutputMediaDataFlags
    ) {
        assert(streamDataParser === parser)
        guard let strongParent = parent.get().get() else {
            return
        }
        strongParent.didProvideMediaDataForTrackID(
            UInt64(truncatingIfNeeded: trackID),
            sample,
            nsMediaType.rawValue as NSString,
            flags.rawValue
        )
    }

    // The internal SDK's AVStreamDataParser.h makes these NS_SWIFT_UNAVAILABLE (deprecated since macOS 10.11), so Swift
    // can't implement them there. The parser uses the key specifier callback of the listener WebKit makes
    // (WebAVStreamDataParserWithKeySpecifierListener) instead.
    // FIXME: Implement these in Objective-C if a parser still calls them.
    #if !USE_APPLE_INTERNAL_SDK
    @objc(streamDataParserWillProvideContentKeyRequestInitializationData:forTrackID:)
    nonisolated func streamDataParserWillProvideContentKeyRequestInitializationData(
        _ streamDataParser: AVStreamDataParser,
        forTrackID trackID: CMPersistentTrackID
    ) {
        assert(streamDataParser === parser)
        guard let strongParent = parent.get().get() else {
            return
        }
        strongParent.willProvideContentKeyRequestInitializationDataForTrackID(UInt64(truncatingIfNeeded: trackID))
    }

    @objc(streamDataParser:didProvideContentKeyRequestInitializationData:forTrackID:)
    nonisolated func streamDataParser(
        _ streamDataParser: AVStreamDataParser,
        didProvideContentKeyRequestInitializationData initData: Data,
        forTrackID trackID: CMPersistentTrackID
    ) {
        assert(streamDataParser === parser)
        guard let strongParent = parent.get().get() else {
            return
        }
        strongParent.didProvideContentKeyRequestInitializationDataForTrackID(initData, UInt64(truncatingIfNeeded: trackID))
    }
    #endif // !USE_APPLE_INTERNAL_SDK
}

@objc(WebAVStreamDataParserWithKeySpecifierListener)
private final class WebAVStreamDataParserWithKeySpecifierListener: WebAVStreamDataParserListener {
    @objc(streamDataParser:didProvideContentKeySpecifier:forTrackID:)
    nonisolated func streamDataParser(
        _ streamDataParser: AVStreamDataParser,
        didProvideContentKeySpecifier keySpecifier: AVContentKeySpecifier,
        forTrackID trackID: CMPersistentTrackID
    ) {
        assert(streamDataParser === parser)
        // A specifier without initialization data still reaches the callback, with an empty buffer.
        guard keySpecifier.responds(to: #selector(getter: AVContentKeySpecifier.initializationData)),
            let strongParent = parent.get().get()
        else {
            return
        }
        strongParent.didProvideContentKeyRequestSpecifierForTrackID(keySpecifier.initializationData, UInt64(truncatingIfNeeded: trackID))
    }
}

#endif // ENABLE_MEDIA_SOURCE
