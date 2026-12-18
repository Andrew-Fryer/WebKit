// Copyright (C) 2013-2025 Apple Inc. All rights reserved.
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

// MEDIA_SOURCE is off on Mac Catalyst, watchOS and tvOS.
#if ENABLE_MEDIA_SOURCE

import CoreMedia
import WebCore_Private.Core.MediaPlayerPrivateMediaSourceAVFObjC
import WebCore_Private.Core.MediaSourceSwiftTypes
import WebCore_Private.Core.SourceBufferPrivateAVFObjC

// The track callbacks' closure types, here and in MediaPlayerPrivateWebM.swift. Each becomes the block that
// `videoTrackSelectedChangedCallback` or `audioTrackEnabledChangedCallback` (MediaSourceSwiftTypes.h) wraps in the
// track's `WTF::Function`, which passes the track as the reference the block's C type declares.
typealias VideoTrackSelectedChangedBlock = (WebCore.VideoTrackPrivate, Bool) -> Void
typealias AudioTrackEnabledChangedBlock = (WebCore.AudioTrackPrivate, Bool) -> Void

extension WebCore.SourceBufferPrivateAVFObjC {
    fileprivate func log(_ level: WTFLogLevel, _ method: Swift.String) {
        guard willLogFromSwift(level) else {
            return
        }
        logFromSwift(level, method.utf8.span)
    }

    fileprivate func log(_ level: WTFLogLevel, _ method: Swift.String, _ message: @autoclosure () -> Swift.String) {
        guard willLogFromSwift(level) else {
            return
        }
        let messageBytes = ContiguousArray(message().utf8)
        logFromSwift(level, method.utf8.span, messageBytes.span)
    }

    private static func nonNullTrack<Track>(_ track: Track?) -> Track {
        guard let track else {
            preconditionFailure("SourceBufferPrivateAVFObjC: null track")
        }
        return track
    }

    private func setTrackChangeCallbacks(
        _ segment: borrowing WebCore.SourceBufferPrivateClient.InitializationSegment,
        _ initialized: Bool
    ) {
        for videoTrackInfo in segment.videoTracks {
            let infoTrack = Self.nonNullTrack(videoTrackInfo.track.get())
            // The callback runs on the track's thread.
            let weakThis = weakThisForSwift()
            let callback: VideoTrackSelectedChangedBlock = { track, selected in
                guard let protectedThis = weakThis.get().get() else {
                    return
                }
                let trackId = track.id()
                protectedThis.ensureWeakOnDispatcher(
                    .init(
                        consuming:
                            .init { buffer in
                                assert(buffer.dispatcherForSwift().isCurrent())

                                if initialized {
                                    buffer.videoTrackDidChangeSelected(trackId, selected)
                                    return
                                }
                                let weakBuffer = buffer.weakThisForSwift()
                                buffer.m_pendingTrackChangeTasks.append(
                                    consuming: .init {
                                        if let protectedThis = weakBuffer.get().get() {
                                            protectedThis.videoTrackDidChangeSelected(trackId, selected)
                                        }
                                    }
                                )
                            }
                    )
                )
            }
            infoTrack.setSelectedChangedCallback(consuming: WebCore.videoTrackSelectedChangedCallback(callback))
        }

        for audioTrackInfo in segment.audioTracks {
            let infoTrack = Self.nonNullTrack(audioTrackInfo.track.get())
            // The callback runs on the track's thread.
            let weakThis = weakThisForSwift()
            let callback: AudioTrackEnabledChangedBlock = { track, enabled in
                guard let protectedThis = weakThis.get().get() else {
                    return
                }
                let trackId = track.id()
                protectedThis.ensureWeakOnDispatcher(
                    .init(
                        consuming:
                            .init { buffer in
                                if initialized {
                                    buffer.audioTrackDidChangeEnabled(trackId, enabled)
                                    return
                                }

                                assert(buffer.dispatcherForSwift().isCurrent())

                                let weakBuffer = buffer.weakThisForSwift()
                                buffer.m_pendingTrackChangeTasks.append(
                                    consuming: .init {
                                        if let protectedThis = weakBuffer.get().get() {
                                            protectedThis.audioTrackDidChangeEnabled(trackId, enabled)
                                        }
                                    }
                                )
                            }
                    )
                )
            }
            infoTrack.setEnabledChangedCallback(consuming: WebCore.audioTrackEnabledChangedCallback(callback))
        }

        // When a text track mode changes we should continue to parse and add cues to HTMLMediaElement, it will ensure
        // that only the correct cues are made visible.
    }

    @cxx
    @implementation
    func setAudioVideoRenderer(_ renderer: WebCore.AudioVideoRenderer) {
        log(.Always, "setAudioVideoRenderer")

        assert(dispatcherForSwift().isCurrent())

        assert(m_isDetached)
        m_renderer = .init(renderer)
    }

    @cxx
    @implementation
    override func detach() {
        log(.Always, "detach")

        ensureOnDispatcherForSwift(
            .init(
                consuming:
                    .init { [self] in
                        assert(dispatcherForSwift().isCurrent())
                        flush()
                        destroyRendererTracks()
                        m_renderer = .init()
                        m_isDetached = true
                    }
            )
        )
    }

    @cxx
    @implementation
    override func precheckInitializationSegment(_ segment: WebCore.SourceBufferPrivateClient.InitializationSegment) -> Bool {
        assert(dispatcherForSwift().isCurrent())
        log(.Always, "precheckInitializationSegment")

        if !precheckHardwareSupportForSwift(segment) {
            return false
        }

        for index in 0..<Int(segment.videoTracks.size()) {
            let videoTrackInfo = segment.videoTracks[index]
            let infoTrack = Self.nonNullTrack(videoTrackInfo.track.get())
            let trackId = infoTrack.id()
            if m_videoTracks.count(trackId) == 0 {
                m_videoTracks[trackId] = videoTrackInfo.track
            }
        }

        for index in 0..<Int(segment.audioTracks.size()) {
            let audioTrackInfo = segment.audioTracks[index]
            let infoTrack = Self.nonNullTrack(audioTrackInfo.track.get())
            let trackId = infoTrack.id()
            if m_audioTracks.count(trackId) == 0 {
                m_audioTracks[trackId] = audioTrackInfo.track
            }
        }

        for index in 0..<Int(segment.textTracks.size()) {
            let textTrackInfo = segment.textTracks[index]
            let infoTrack = Self.nonNullTrack(textTrackInfo.track.get())
            let trackId = infoTrack.id()
            if !isTextTrack(trackId) {
                m_textTracks[trackId] = textTrackInfo.track
            }
        }

        setTrackChangeCallbacks(segment, false)

        return true
    }

    @cxx
    @implementation
    func processInitializationSegmentImpl(_ segment: WebCore.SourceBufferPrivateInitializationSegmentArgument) {
        assert(dispatcherForSwift().isCurrent())
        log(.Always, "processInitializationSegment", "isDetached: \(m_isDetached)")

        guard let segment = Optional(fromCxx: segment.take()) else {
            log(.Error, "processInitializationSegment", "failed to process initialization segment")
            m_pendingTrackChangeTasks.clear()
            return
        }

        if m_isDetached {
            assert(m_pendingTrackChangeTasks.isEmpty())
            for videoTrackInfo in segment.videoTracks {
                let infoTrack = Self.nonNullTrack(videoTrackInfo.track.get())
                let trackId = infoTrack.id()
                if Optional(fromCxx: m_enabledVideoTrackID) == trackId {
                    m_enabledVideoTrackID.reset()
                    videoTrackDidChangeSelected(trackId, true)
                }
            }

            for audioTrackInfo in segment.audioTracks {
                let infoTrack = Self.nonNullTrack(audioTrackInfo.track.get())
                let trackId = infoTrack.id()
                if m_trackSelectedValues[trackId] == true {
                    audioTrackDidChangeEnabled(trackId, true)
                }
            }

            m_isDetached = false
        } else {
            var tasks = type(of: m_pendingTrackChangeTasks).init()
            swap(&tasks, &m_pendingTrackChangeTasks)
            for task in tasks {
                task()
            }

            setTrackChangeCallbacks(segment, true)
        }

        log(.Always, "processInitializationSegment", "initialization segment was processed")
    }

    @cxx
    @implementation
    override func isMediaSampleAllowed(_ sample: borrowing WebCore.MediaSample) -> Bool {
        assert(dispatcherForSwift().isCurrent())
        let trackID = sample.trackID()
        if isTextTrack(trackID) {
            processTextSampleForSwift(sample)
            return false
        }

        return Optional(fromCxx: trackIdentifierFor(trackID)) != nil
    }

    @cxx
    @implementation
    func updateTrackIdsImpl(_ trackIdPairs: WebCore.SourceBufferPrivateTrackIdPairsArgument) {
        // Called from SourceBuffer's thread.
        let trackIdPairs = trackIdPairs.take()
        ensureWeakOnDispatcher(
            .init(
                consuming:
                    .init { buffer in
                        assert(buffer.dispatcherForSwift().isCurrent())
                        for trackIdPair in trackIdPairs {
                            let oldId = trackIdPair.first
                            let newId = trackIdPair.second
                            assert(oldId != newId)
                            if Optional(fromCxx: buffer.m_enabledVideoTrackID) == oldId {
                                buffer.m_enabledVideoTrackID = .init(newId)
                            }
                            if Optional(fromCxx: buffer.m_protectedTrackID) == oldId {
                                buffer.m_protectedTrackID = .init(newId)
                            }
                            if !buffer.hasTrackIdentifierFor(oldId) {
                                continue
                            }
                            // The node moves to the new key; if the new key is taken, the old node is dropped.
                            let trackIdentifier = buffer.m_trackIdentifiers[oldId]
                            buffer.m_trackIdentifiers.erase(oldId)
                            if !buffer.hasTrackIdentifierFor(newId) {
                                buffer.m_trackIdentifiers[newId] = trackIdentifier
                            }
                        }
                        buffer.maybeUpdateNeedsVideoLayer()
                        buffer.updateTrackIdsInBase(trackIdPairs)
                    }
            )
        )
    }

    @cxx
    @implementation
    func processFormatDescriptionForTrackIdImpl(
        _ formatDescription: WebCore.SourceBufferPrivateTrackInfoArgument,
        _ trackId: WebCore.TrackID
    ) {
        assert(dispatcherForSwift().isCurrent())
        setFormatDescriptionForSwift(formatDescription.take(), trackId)
    }

    #if (ENABLE_ENCRYPTED_MEDIA && HAVE_AVCONTENTKEYSESSION) || ENABLE_LEGACY_ENCRYPTED_MEDIA
    @cxx
    @implementation
    func setWaitingForKey(_ waitingForKey: Bool) {
        if exchangeWaitingForKeyForSwift(waitingForKey) == waitingForKey {
            return
        }

        callOnMainThreadWithPlayer(
            .init(
                consuming:
                    .init { player in
                        player.waitingForKeyChanged()
                    }
            )
        )
    }
    #endif

    @cxx
    @implementation
    func needsVideoLayer() -> Bool {
        // When video content is protected and keys are assigned through the renderers, decoding content through
        // decompression sessions will fail. In this scenario, ask the player to create a layer instead.
        needsVideoLayerForSwift()
    }

    @cxx
    @implementation
    func maybeUpdateNeedsVideoLayer() {
        assert(dispatcherForSwift().isCurrent())
        let protectedTrackID = Optional(fromCxx: m_protectedTrackID)
        let needsVideoLayer = if let id = protectedTrackID { isEnabledVideoTrackID(id) } else { false }
        if exchangeNeedsVideoLayerForSwift(needsVideoLayer) != needsVideoLayer {
            callOnMainThreadWithPlayer(
                .init(
                    consuming:
                        .init { player in
                            player.needsVideoLayerChanged()
                        }
                )
            )
        }
    }

    @cxx
    @implementation
    func appendCompleted(_ success: Bool) {
        log(.Always, "appendCompleted")

        if !success {
            return
        }
        callOnMainThreadWithPlayer(
            .init(
                consuming:
                    .init { player in
                        player.setLoadingProgresssed(true)
                    }
            )
        )
    }

    @cxx
    @implementation
    override func resetParserStateInternal() {
        log(.Always, "resetParserStateInternal")

        ensureWeakOnDispatcher(
            .init(
                consuming:
                    .init { buffer in
                        assert(buffer.dispatcherForSwift().isCurrent())
                        let parser = buffer.m_parser.get()
                        buffer.m_appendQueue.get()
                            .dispatch(
                                consuming: .init {
                                    parser.resetParserState()
                                }
                            )
                    }
            )
        )
    }

    @cxx
    @implementation
    func destroyRendererTracks() {
        assert(dispatcherForSwift().isCurrent())
        log(.Always, "destroyRendererTracks")

        for pair in m_trackIdentifiers {
            renderer().removeTrack(pair.second)
        }
        m_trackIdentifiers.clear()
    }

    @cxx
    @implementation
    override func removedFromMediaSource() {
        log(.Always, "removedFromMediaSource")

        ensureOnDispatcherForSwift(
            .init(
                consuming:
                    .init {
                        self.destroyRendererTracks()
                        super.removedFromMediaSource()
                    }
            )
        )
    }

    @cxx
    @implementation
    func hasSelectedVideo() -> Bool {
        assert(dispatcherForSwift().isCurrent())
        return Optional(fromCxx: m_enabledVideoTrackID) != nil
    }

    @cxx
    @implementation
    func videoTrackDidChangeSelected(_ trackId: WebCore.TrackID, _ selected: Bool) {
        assert(dispatcherForSwift().isCurrent())

        log(.Always, "videoTrackDidChangeSelected", "video trackID: \(trackId), selected: \(selected)")

        if selected {
            if Optional(fromCxx: m_enabledVideoTrackID) == trackId {
                return
            }
            guard let trackIdentifier = Optional(fromCxx: renderer().addTrack(.Video)) else {
                log(.Error, "videoTrackDidChangeSelected", "failed to add video track")
                if let mediaSource = avfMediaSourceForSwift().get() {
                    mediaSource.failedToCreateRenderer(.Video)
                }
                return
            }
            if let enabledVideoTrackID = Optional(fromCxx: m_enabledVideoTrackID) {
                removeTrackID(enabledVideoTrackID)
            }
            m_enabledVideoTrackID = .init(trackId)
            // emplace: an identifier the track already has stays.
            if !hasTrackIdentifierFor(trackId) {
                m_trackIdentifiers[trackId] = trackIdentifier
            }
        }

        if !selected, isEnabledVideoTrackID(trackId), let enabledID = Optional(fromCxx: m_enabledVideoTrackID) {
            removeTrackID(enabledID)
            m_enabledVideoTrackID.reset()
        }

        maybeUpdateNeedsVideoLayer()
        if let mediaSource = avfMediaSourceForSwift().get() {
            mediaSource.hasSelectedVideoChanged(self)
        }
    }

    @cxx
    @implementation
    func audioTrackDidChangeEnabled(_ trackId: WebCore.TrackID, _ enabled: Bool) {
        assert(dispatcherForSwift().isCurrent())

        m_trackSelectedValues[trackId] = enabled

        log(.Always, "audioTrackDidChangeEnabled", "audio trackID: \(trackId), enabled: \(enabled)")

        if !enabled {
            removeTrackID(trackId)
            return
        }

        if Optional(fromCxx: trackIdentifierFor(trackId)) != nil {
            return
        }
        guard let trackIdentifier = Optional(fromCxx: renderer().addTrack(.Audio)) else {
            log(.Error, "audioTrackDidChangeEnabled", "failed to add audio track")
            if let mediaSource = avfMediaSourceForSwift().get() {
                mediaSource.failedToCreateRenderer(.Audio)
            }
            return
        }
        m_trackIdentifiers[trackId] = trackIdentifier
        // The renderer calls it on its own thread.
        let weakThis = weakThisForSwift()
        renderer()
            .notifyTrackNeedsReenqueuing(
                trackIdentifier,
                consuming: .init { _, _ in
                    guard let protectedThis = weakThis.get().get() else {
                        return
                    }
                    protectedThis.ensureWeakOnDispatcher(
                        .init(
                            consuming:
                                .init { buffer in
                                    buffer.reenqueSamplesForSwift(trackId)
                                }
                        )
                    )
                }
            )

        callOnMainThreadWithPlayer(
            .init(
                consuming:
                    .init { player in
                        player.addAudioTrack(trackIdentifier)
                    }
            )
        )
    }

    @cxx
    @implementation
    func setVideoRenderer(_ videoEnabled: Bool) {
        assert(dispatcherForSwift().isCurrent())

        let wasSelectedForVideo = m_isSelectedForVideo
        m_isSelectedForVideo = videoEnabled
        if wasSelectedForVideo == videoEnabled {
            return
        }

        if videoEnabled, let enabledVideoTrackID = Optional(fromCxx: m_enabledVideoTrackID) {
            reenqueSamplesForSwift(enabledVideoTrackID)
            return
        }
    }

    @cxx
    @implementation
    func flush() {
        assert(dispatcherForSwift().isCurrent())

        for pair in m_trackIdentifiers {
            renderer().flushTrack(pair.second)
        }
    }

    @cxx
    @implementation
    override func flush(_ trackId: WebCore.TrackID) {
        assert(dispatcherForSwift().isCurrent())
        log(.Debug, "flush", "\(trackId)")

        if let trackIdentifier = Optional(fromCxx: trackIdentifierFor(trackId)) {
            renderer().flushTrack(trackIdentifier)
        }
    }

    @cxx
    @implementation
    func flushAndReenqueueVideo() {
        assert(dispatcherForSwift().isCurrent())
        log(.Debug, "flushAndReenqueueVideo")

        guard m_isSelectedForVideo, let enabledVideoTrackID = Optional(fromCxx: m_enabledVideoTrackID) else {
            return
        }
        reenqueSamplesForSwift(enabledVideoTrackID)
    }

    @cxx
    @implementation
    func removeTrackID(_ trackID: WebCore.TrackID) {
        assert(dispatcherForSwift().isCurrent())

        if let trackIdentifier = Optional(fromCxx: trackIdentifierFor(trackID)) {
            renderer().removeTrack(trackIdentifier)
            m_trackIdentifiers.erase(trackID)

            if m_audioTracks.count(trackID) == 0 {
                return
            }
            callOnMainThreadWithPlayer(
                .init(
                    consuming:
                        .init { player in
                            player.removeAudioTrack(trackIdentifier)
                        }
                )
            )
        }
    }

    @cxx
    @implementation
    func canEnqueueSample(_ trackID: WebCore.TrackID, _ sample: borrowing WebCore.MediaSampleAVFObjC) -> Bool {
        assert(dispatcherForSwift().isCurrent())
        if isEnabledVideoTrackID(trackID) && !m_isSelectedForVideo {
            return false
        }

        return true
    }

    @cxx
    @implementation
    override func enqueueSample(_ sample: WebCore.SourceBufferPrivateSampleArgument, _ trackId: WebCore.TrackID) {
        let sample = sample.take()
        if Optional(fromCxx: trackIdentifierFor(trackId)) == nil {
            return
        }

        let sampleAVFObjC = Self.downcastSampleForSwift(sample)
        log(.Debug, "enqueueSample", "track ID = \(trackId), sample = \(sample.get().logJSONString)")

        let formatDescription = Self.formatDescription(of: sampleAVFObjC.get())
        assert(formatDescription != nil)
        guard let formatDescription else {
            log(.Error, "enqueueSample", "Received sample with a null formatDescription. Bailing.")
            return
        }
        let mediaType = CMFormatDescriptionGetMediaType(formatDescription)

        if let trackIdentifier = Optional(fromCxx: trackIdentifierFor(trackId)) {
            enqueueSampleForSwift(
                trackIdentifier,
                sampleAVFObjC,
                mediaType == kCMMediaType_Video ? .init(minimumUpcomingPresentationTimeForTrackID(trackId)) : .init()
            )
        }
    }

    // The sample keeps its CMSampleBufferRef alive for the call, so reading it without a retain is safe.
    private static func formatDescription(of sample: WebCore.MediaSampleAVFObjC) -> CMFormatDescription? {
        guard let buffer = unsafe sample.sampleBuffer() else {
            return nil
        }
        return unsafe CMSampleBufferGetFormatDescription(buffer.takeUnretainedValue())
    }

    @cxx
    @implementation
    override func isReadyForMoreSamples(_ trackId: WebCore.TrackID) -> Bool {
        if let trackIdentifier = Optional(fromCxx: trackIdentifierFor(trackId)) {
            return renderer().isReadyForMoreSamples(trackIdentifier)
        }

        return false
    }

    @cxx
    @implementation
    func naturalSize() -> WebCore.FloatSize {
        assert(dispatcherForSwift().isCurrent())
        return Optional(fromCxx: m_cachedSize) ?? WebCore.FloatSize()
    }

    @cxx
    @implementation
    func didBecomeReadyForMoreSamples(_ trackId: WebCore.TrackID) {
        log(.Info, "didBecomeReadyForMoreSamples", "\(trackId)")

        provideMediaDataForSwift(trackId)
    }

    @cxx
    @implementation
    override func canSetMinimumUpcomingPresentationTime(_ trackId: WebCore.TrackID) -> Bool {
        isEnabledVideoTrackID(trackId)
    }

    @cxx
    @implementation
    override func setMinimumUpcomingPresentationTime(_ trackId: WebCore.TrackID, _ presentationTime: WTF.MediaTime) {
        assert(self.canSetMinimumUpcomingPresentationTime(trackId))
        if Optional(fromCxx: trackIdentifierFor(trackId)) != nil {
            renderer().expectMinimumUpcomingPresentationTime(presentationTime)
        }
    }

    @cxx
    @implementation
    func canSwitchToTypeImpl(_ contentType: WebCore.ContentType) -> Bool {
        log(.Always, "canSwitchToType", contentType.logJSONString)

        var parameters = WebCore.MediaEngineSupportParameters()
        parameters.platformType = .MediaSource
        parameters.type = contentType
        if WebCore.MediaPlayerPrivateMediaSourceAVFObjC.supportsTypeAndCodecs(parameters) == .IsNotSupported {
            return false
        }
        guard let parser = WebCore.SourceBufferParser.create(contentType, m_configuration).get() else {
            return false
        }
        ensureWeakOnDispatcher(
            .init(
                consuming:
                    .init { buffer in
                        assert(buffer.dispatcherForSwift().isCurrent())
                        buffer.configureParser(parser)
                        buffer.setParserForSwift(parser)
                    }
            )
        )
        return true
    }

    @cxx
    @implementation
    func configureParser(_ parser: WebCore.SourceBufferParser) {
        let dispatcher = dispatcherForSwift()
        parser.setCallOnClientThreadCallback(.init(consuming: callOnClientThreadCallbackForSwift()))

        let weakThis = weakThisForSwift()
        parser.setDidParseInitializationDataCallback(
            consuming: .init { segment in
                assert(dispatcher.isCurrent())
                if let protectedThis = weakThis.get().get() {
                    protectedThis.didReceiveInitializationSegmentForSwift(segment)
                }
            }
        )

        parser.setDidProvideMediaDataCallback(
            consuming: .init { sample, _, _ in
                assert(dispatcher.isCurrent())
                if let protectedThis = weakThis.get().get() {
                    protectedThis.didReceiveSampleForSwift(sample)
                }
            }
        )

        parser.setDidUpdateFormatDescriptionForTrackIDCallback(
            consuming: .init { formatDescription, trackId in
                assert(dispatcher.isCurrent())
                if let protectedThis = weakThis.get().get() {
                    protectedThis.didUpdateFormatDescriptionForTrackIdForSwift(formatDescription, trackId)
                }
            }
        )

        // The two content-key callbacks stay C++.
        setContentKeyRequestCallbacksForSwift(parser)

        configureParserDetailsForSwift(parser)
    }

    @cxx
    @implementation
    func isEnabledVideoTrackID(_ trackID: WebCore.TrackID) -> Bool {
        assert(dispatcherForSwift().isCurrent())
        return Optional(fromCxx: m_enabledVideoTrackID) == trackID
    }

    @cxx
    @implementation
    func ensureWeakOnDispatcher(_ function: WebCore.SourceBufferPrivateBufferTaskArgument) {
        let weakThis = weakThisForSwift()
        ensureOnDispatcherForSwift(
            .init(
                consuming:
                    .init {
                        if let protectedThis = weakThis.get().get() {
                            function.take()(protectedThis)
                        }
                    }
            )
        )
    }

    @cxx
    @implementation
    func callOnMainThreadWithPlayer(_ callback: WebCore.MediaSourcePlayerTaskArgument) {
        let weakThis = weakThisForSwift()
        WTF.ensureOnMainThread(
            consuming:
                WTF.VoidFunction {
                    guard let protectedThis = weakThis.get().get() else {
                        return
                    }
                    if let player = protectedThis.player().get() {
                        callback.take()(player)
                    }
                }
        )
    }
}

// A content type in a log message: its JSON, as its LogArgument writes it.
extension WebCore.ContentType {
    fileprivate var logJSONString: Swift.String {
        makeSwiftString(toJSONString())
    }
}

#endif // ENABLE_MEDIA_SOURCE
