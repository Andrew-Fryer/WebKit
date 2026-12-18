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

// MEDIA_SOURCE is off on Mac Catalyst, watchOS and tvOS.
#if ENABLE_MEDIA_SOURCE

import WebCore_Private.Core.SourceBufferPrivate
import WebCore_Private.Core.TrackBuffer

// The eviction algorithm's time chunks, in milliseconds.
private let evictionAlgorithmInitialTimeChunk: UInt32 = 30000
private let evictionAlgorithmTimeChunkLowThreshold: UInt32 = 3000

extension WTF.MediaTime {
    fileprivate init(milliseconds: UInt32) {
        self.init(Int64(milliseconds), 1000, UInt8(WTF.MediaTime.Valid))
    }
}

extension WebCore.SourceBufferPrivate {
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
        let message = message()
        logFromSwift(level, method.utf8.span, message.utf8.span)
    }

    // Every Swift walk of m_trackBufferMap goes through these. The closure captures self strongly, so the
    // SourceBufferPrivate, and the map the walker reads, outlive the walk. forEachTrackBufferWithID stops when `body`
    // returns false.
    fileprivate func forEachTrackBufferWithID(_ body: @escaping (_ trackID: UInt64, _ trackBuffer: WebCore.TrackBuffer) -> Bool) {
        iterateTrackBuffersWithID(
            .init { [self] trackID, trackBuffer in
                withExtendedLifetime(self) {
                    body(trackID, trackBuffer)
                }
            }
        )
    }

    fileprivate func forEachTrackBuffer(_ body: @escaping (_ trackBuffer: WebCore.TrackBuffer) -> Void) {
        forEachTrackBufferWithID { _, trackBuffer in
            body(trackBuffer)
            return true
        }
    }

    // Calls `body` with the track buffer of `trackID`, if the map has one, through withTrackBuffer, holding self as
    // forEachTrackBufferWithID does.
    fileprivate func forTrackBuffer(_ trackID: UInt64, _ body: @escaping (_ trackBuffer: WebCore.TrackBuffer) -> Void) {
        _ = withTrackBuffer(
            trackID,
            .init { [self] trackBuffer in
                withExtendedLifetime(self) {
                    body(trackBuffer)
                }
            }
        )
    }

    @cxx
    @implementation
    func removedFromMediaSource() {
        log(.Always, "removedFromMediaSource")

        ensureOnDispatcher(
            .init(
                consuming:
                    WTF.VoidFunction { [self] in
                        // The SourceBufferClient holds a strong reference to SourceBufferPrivate at this stage
                        // and can be safely removed from the MediaSourcePrivate which also holds a strong reference.
                        let mediaSource = exchange(&m_mediaSource, with: .init())
                        if let mediaSource = mediaSource.get().get() {
                            mediaSource.removeSourceBuffer(self)
                        }
                    }
            )
        )
    }

    @cxx
    @implementation
    func currentTime() -> WTF.MediaTime {
        if let mediaSource = m_mediaSource.get().get() {
            return mediaSource.currentTime()
        }
        return .init()
    }

    /// Sets the append mode on the dispatcher.
    @cxx
    @implementation
    public func setMode(_ mode: WebCore.SourceBufferAppendMode) {
        ensureWeakOnDispatcher(
            .init(
                consuming:
                    .init { buffer in
                        assert(buffer.m_dispatcher.get().isCurrent())
                        buffer.m_appendMode = mode
                    }
            )
        )
    }

    @cxx
    @implementation
    func startChangingType() {
        // Can be called on SourceBuffer's thread.

        ensureWeakOnDispatcher(
            .init(
                consuming:
                    .init { buffer in
                        assert(buffer.m_dispatcher.get().isCurrent())
                        buffer.m_pendingInitializationSegmentForChangeType = true
                    }
            )
        )
    }

    @cxx
    @implementation
    func hasReceivedFirstInitializationSegment() -> Bool {
        assert(m_dispatcher.get().isCurrent())

        return m_receivedFirstInitializationSegment
    }

    @cxx
    @implementation
    func isReenqueuePending() -> Bool {
        if let mediaSource = m_mediaSource.get().get() {
            return mediaSource.isReenqueuePending()
        }
        return false
    }

    @cxx
    @implementation
    func updateMinimumUpcomingPresentationTime(_ trackBuffer: WebCore.TrackBuffer, _ trackID: UInt64) {
        assert(m_dispatcher.get().isCurrent())

        if !canSetMinimumUpcomingPresentationTime(trackID) {
            return
        }

        let minimumTime = trackBuffer.minimumEnqueuedPresentationTime()
        if Bool(fromCxx: minimumTime) {
            setMinimumUpcomingPresentationTime(trackID, minimumTime)
        }
    }

    @cxx
    @implementation
    func trySignalAllSamplesInTrackEnqueued(_ trackBuffer: WebCore.TrackBuffer, _ trackID: UInt64) {
        assert(m_dispatcher.get().isCurrent())

        if m_isMediaSourceEnded && trackBuffer.remainingSamples() == 0 {
            log(.Debug, "trySignalAllSamplesInTrackEnqueued", "All samples in track \"\(trackID)\" enqueued.")
            allSamplesInTrackEnqueued(trackID)
        }
    }

    @cxx
    @implementation
    func provideMediaData(_ trackBuffer: WebCore.TrackBuffer, _ trackID: UInt64) {
        if trackBuffer.needsReenqueueing() || isReenqueuePending() {
            return
        }
        // Held to the end of the function.
        guard let client = client().get() else {
            return // detached.
        }
        defer {
            withExtendedLifetime(client) {}
        }

        var enqueuedSamples = 0

        while true {
            if !isReadyForMoreSamples(trackID) {
                log(.Debug, "provideMediaData", "bailing early, track id \(trackID) is not ready for more data")
                notifyClientWhenReadyForMoreSamples(trackID)
                break
            }

            guard enqueueNextSample(trackBuffer, trackID) else {
                break
            }
            enqueuedSamples += 1
        }

        updateMinimumUpcomingPresentationTime(trackBuffer, trackID)

        log(.Debug, "provideMediaData", "enqueued \(enqueuedSamples) samples, \(trackBuffer.remainingSamples()) remaining")

        trySignalAllSamplesInTrackEnqueued(trackBuffer, trackID)
    }

    @cxx
    @implementation
    func provideMediaData(_ trackID: UInt64) {
        assert(m_dispatcher.get().isCurrent())

        forTrackBuffer(trackID) { [self] trackBuffer in
            provideMediaData(trackBuffer, trackID)
        }
    }

    @cxx
    @implementation
    func reenqueSamples(_ trackID: UInt64, _ needsFlush: WebCore.SourceBufferPrivate.NeedsFlush) {
        assert(m_dispatcher.get().isCurrent())

        // Held to the end of the function.
        guard let client = client().get() else {
            return
        }
        defer {
            withExtendedLifetime(client) {}
        }

        forTrackBuffer(trackID) { [self] trackBuffer in
            trackBuffer.setNeedsReenqueueing(true)
            reenqueueMediaForTime(trackBuffer, trackID, currentTime(), needsFlush)
        }
    }

    @cxx
    @implementation
    func reenqueueMediaForTime(_ time: WTF.MediaTime) {
        assert(m_dispatcher.get().isCurrent())

        forEachTrackBufferWithID { [self] trackID, trackBuffer in
            trackBuffer.setNeedsReenqueueing(true)
            reenqueueMediaForTime(trackBuffer, trackID, time, .Yes)
            return true
        }

        computeEvictionData(.Default)
    }

    @cxx
    @implementation
    func reenqueueMediaForTime(
        _ trackBuffer: WebCore.TrackBuffer,
        _ trackID: UInt64,
        _ time: WTF.MediaTime,
        _ needsFlush: WebCore.SourceBufferPrivate.NeedsFlush
    ) {
        assert(m_dispatcher.get().isCurrent())

        if needsFlush == .Yes {
            flush(trackID)
        }
        var isEnded = false
        if let mediaSource = m_mediaSource.get().get() {
            isEnded = mediaSource.isEnded()
        }
        if trackBuffer.reenqueueMediaForTime(time, isEnded) {
            provideMediaData(trackBuffer, trackID)
        }
    }

    // Issue flushTrack IPCs now (still on m_dispatcher) for any track whose
    // renderer holds samples about to be re-enqueued. Done at the end of an
    // append (or removal) operation so the flush IPC reaches the renderer
    // queue before any play()/setRate() that the main thread may dispatch
    // in response to the resulting bufferedChanged/readyState notifications.
    @cxx
    @implementation
    func flushTracksThatNeedReenqueueing() {
        assert(m_dispatcher.get().isCurrent())

        forEachTrackBufferWithID { [self] trackID, trackBuffer in
            if trackBuffer.needsReenqueueing() {
                flush(trackID)
            }
            return true
        }
    }

    @cxx
    @implementation
    func isAudioBufferedAt(_ time: WTF.MediaTime, _ excluded: WebCore.OptionalTrackID) -> Bool {
        assert(m_dispatcher.get().isCurrent())

        let excludedTrackID = Optional(fromCxx: excluded)
        var isBuffered = false
        forEachTrackBufferWithID { trackID, trackBuffer in
            if trackID == excludedTrackID || !trackBuffer.isAudio() {
                return true
            }
            if trackBuffer.bufferedContains(time) {
                isBuffered = true
                return false
            }
            return true
        }
        return isBuffered
    }

    @cxx
    @implementation
    func audioBufferedRanges() -> WebCore.PlatformTimeRanges {
        assert(m_dispatcher.get().isCurrent())

        var ranges = WebCore.PlatformTimeRanges()
        forEachTrackBuffer { trackBuffer in
            if trackBuffer.isAudio() {
                trackBuffer.unionWithBuffered(&ranges)
            }
        }
        return ranges
    }

    @cxx
    @implementation
    func resetTimestampOffsetInTrackBuffers() {
        // Can be called on SourceBuffer's thread.
        ensureWeakOnDispatcher(
            .init(
                consuming:
                    .init { buffer in
                        buffer.forEachTrackBuffer { trackBuffer in
                            trackBuffer.resetTimestampOffset()
                        }
                    }
            )
        )
    }

    /// The seek time for `target`: the time of the sample, across the track buffers, farthest from the target time
    /// within the target's thresholds.
    @cxx
    @implementation
    public func computeSeekTime(_ target: WebCore.SeekTarget) -> WTF.MediaTime {
        assert(m_dispatcher.get().isCurrent())

        var seekTime = target.time

        if Bool(fromCxx: target.negativeThreshold) || Bool(fromCxx: target.positiveThreshold) {
            forEachTrackBuffer { trackBuffer in
                // Find the sample which contains the target time.
                let trackSeekTime = trackBuffer.findSeekTimeForTargetTime(target.time, target.negativeThreshold, target.positiveThreshold)

                if trackSeekTime.isValid() && WTF.abs(target.time - seekTime).isLess(than: WTF.abs(target.time - trackSeekTime)) {
                    seekTime = trackSeekTime
                }
            }
        }
        // When converting from a double-precision float to a MediaTime, a certain amount of precision is lost. If that
        // results in a round-trip between `float in -> MediaTime -> float out` where in != out, we will wait forever for
        // the time jump observer to fire.
        if seekTime.hasDoubleValue() {
            seekTime = .createWithDouble(seekTime.toDouble(), WTF.MediaTime.DefaultTimeScale)
        }

        return seekTime
    }

    @cxx
    @implementation
    func findPreviousSyncSamplePresentationTime(_ time: WTF.MediaTime) -> WTF.MediaTime {
        var previousSyncSamplePresentationTime = time
        forEachTrackBuffer { trackBuffer in
            guard let samplePresentationTime = trackBuffer.syncSamplePresentationTime(priorTo: time) else {
                return
            }
            if samplePresentationTime.isLess(than: time) {
                previousSyncSamplePresentationTime = samplePresentationTime
            }
        }
        return previousSyncSamplePresentationTime
    }

    @cxx
    @implementation
    func removeCodedFramesInternal(_ start: WTF.MediaTime, _ end: WTF.MediaTime, _ currentTime: WTF.MediaTime) {
        assert(m_dispatcher.get().isCurrent())

        assert(start.isLess(than: end))
        if start.isGreaterOrEqual(to: end) {
            return
        }

        // 3.5.9 Coded Frame Removal Algorithm
        // https://w3c.github.io/media-source/#sourcebuffer-coded-frame-removal

        // 1. Let start be the starting presentation timestamp for the removal range.
        // 2. Let end be the end presentation timestamp for the removal range.
        // 3. For each track buffer in this source buffer, run the following steps:

        var removedSize: UInt64 = 0
        forEachTrackBuffer { trackBuffer in
            removedSize &+= UInt64(bitPattern: trackBuffer.removeCodedFrames(start, end, currentTime))
            // 3.4 If this object is in activeSourceBuffers, the current playback position is greater than or equal to
            // start and less than the remove end timestamp, and HTMLMediaElement.readyState is greater than
            // HAVE_METADATA, then set the HTMLMediaElement.readyState attribute to HAVE_METADATA and stall playback.
            // This step will be performed in SourceBuffer::sourceBufferPrivateBufferedChanged
        }

        subtractContentSize(removedSize)
        assert(contentSize() == totalTrackBufferSizeInBytes())

        flushTracksThatNeedReenqueueing()
        reenqueueMediaIfNeeded(currentTime)

        // 4. If buffer full flag equals true and this object is ready to accept more bytes, then set the buffer full flag to false.
        // No-op

        updateHighestPresentationTimestamp()
    }

    // The walks of computeEvictionData, which takes m_lock around storing their result and notifies the client.
    @cxx
    @implementation
    func trackBufferEvictionData() -> WebCore.SourceBufferEvictionData {
        assert(m_dispatcher.get().isCurrent())

        var evictionData = WebCore.SourceBufferEvictionData()
        evictionData.contentSize = totalTrackBufferSizeInBytes()
        evictionData.evictableSize = evictableSize()
        evictionData.maximumBufferSize = UInt64(UInt(bitPattern: maximumBufferSize()))
        evictionData.numMediaSamples = numMediaSamples()
        return evictionData
    }

    fileprivate func evictableSize() -> Int64 {
        guard let mediaSource = m_mediaSource.get().get() else {
            return 0
        }
        // Held to the end of the function.
        defer {
            withExtendedLifetime(mediaSource) {}
        }
        var evictableSize: UInt64 = 0
        let currentTime = mediaSource.currentTime()

        // We can evict everything from the beginning of the buffer to a maximum of timeChunk (3s) before currentTime (or the previous sync sample whichever comes first).
        let timeChunk = WTF.MediaTime(milliseconds: evictionAlgorithmTimeChunkLowThreshold)

        let rangeStartBeforeCurrentTime = minimumBufferedTime()
        let rangeEndBeforeCurrentTime = WTF.MediaTime.minimum(currentTime - timeChunk, findPreviousSyncSamplePresentationTime(currentTime))

        if rangeStartBeforeCurrentTime.isLess(than: rangeEndBeforeCurrentTime) {
            forEachTrackBuffer { trackBuffer in
                evictableSize &+= UInt64(
                    bitPattern: trackBuffer.codedFramesIntervalSize(rangeStartBeforeCurrentTime, rangeEndBeforeCurrentTime)
                )
            }
        }

        var buffered = WebCore.PlatformTimeRanges(currentTime, .positiveInfinite)
        forEachTrackBuffer { trackBuffer in
            trackBuffer.intersectWithBuffered(&buffered)
        }

        if buffered.length() == 0 {
            return Int64(bitPattern: evictableSize)
        }

        // Playback bridges gaps within the media source gap policy, so only
        // data located after the current playable segment is evictable. That
        // segment ends at the next real stall (nextStallTime evaluated against
        // this SourceBuffer's ranges).
        // When currentTime is not buffered here there is no playable segment,
        // so keep currentTime + timeChunk of look-ahead.
        let currentTimeBuffered = buffered.contain(currentTime)
        let rangeStartAfterCurrentTime = currentTimeBuffered ? mediaSource.nextStallTime(currentTime, buffered) : currentTime + timeChunk
        let rangeEndAfterCurrentTime = buffered.maximumBufferedTime()
        assert(rangeEndAfterCurrentTime.isValid())

        if rangeStartAfterCurrentTime.isGreaterOrEqual(to: rangeEndAfterCurrentTime) {
            return Int64(bitPattern: evictableSize)
        }

        forEachTrackBuffer { trackBuffer in
            evictableSize &+= UInt64(bitPattern: trackBuffer.codedFramesIntervalSize(rangeStartAfterCurrentTime, rangeEndAfterCurrentTime))
        }
        return Int64(bitPattern: evictableSize)
    }

    fileprivate func numMediaSamples() -> UInt64 {
        let evictionThreshold = platformEvictionThreshold()
        if evictionThreshold == 0 {
            return 0
        }
        var currentSize = 0
        forEachTrackBuffer { trackBuffer in
            currentSize &+= trackBuffer.sampleCount()
        }
        return UInt64(UInt(bitPattern: currentSize))
    }

    @cxx
    @implementation
    func totalTrackBufferSizeInBytes() -> UInt64 {
        var totalSizeInBytes: UInt64 = 0
        forEachTrackBuffer { trackBuffer in
            totalSizeInBytes &+= UInt64(UInt(bitPattern: trackBuffer.sampleSizeInBytes()))
        }

        return totalSizeInBytes
    }

    @cxx
    @implementation
    func minimumBufferedTime() -> WTF.MediaTime {
        assert(m_dispatcher.get().isCurrent())

        var minimumTime = WTF.MediaTime.positiveInfinite
        forEachTrackBuffer { trackBuffer in
            minimumTime = WTF.MediaTime.minimum(minimumTime, trackBuffer.minimumBufferedTime())
        }
        return minimumTime
    }

    @cxx
    @implementation
    func maximumBufferedTime() -> WTF.MediaTime {
        assert(m_dispatcher.get().isCurrent())

        var maximumTime = WTF.MediaTime.negativeInfinite
        forEachTrackBuffer { trackBuffer in
            maximumTime = WTF.MediaTime.maximum(maximumTime, trackBuffer.maximumBufferedTime())
        }
        return maximumTime
    }

    @cxx
    @implementation
    func evictFrames(_ newDataSize: UInt64, _ currentTime: WTF.MediaTime) -> Bool {
        assert(m_dispatcher.get().isCurrent())

        var isBufferFull = true

        // FIXME: All this is nice but we should take into account negative playback rate and begin from after current time
        // and be more conservative with before current time.

        var timeChunkAsMilliseconds = evictionAlgorithmInitialTimeChunk
        repeat {
            let timeChunk = WTF.MediaTime(milliseconds: timeChunkAsMilliseconds)
            let maximumRangeEnd = WTF.MediaTime.minimum(currentTime - timeChunk, findPreviousSyncSamplePresentationTime(currentTime))

            repeat {
                let rangeStartBeforeCurrentTime = minimumBufferedTime()
                if !rangeStartBeforeCurrentTime.isValid() {
                    assertionFailure()
                    break
                }
                let rangeEndBeforeCurrentTime = WTF.MediaTime.minimum(rangeStartBeforeCurrentTime + timeChunk, maximumRangeEnd)

                if rangeStartBeforeCurrentTime.isGreaterOrEqual(to: rangeEndBeforeCurrentTime) {
                    break
                }

                // 4. For each range in removal ranges, run the coded frame removal algorithm with start and
                // end equal to the removal range start and end timestamp respectively.
                removeCodedFramesInternal(rangeStartBeforeCurrentTime, rangeEndBeforeCurrentTime, currentTime)
                if minimumBufferedTime() == rangeStartBeforeCurrentTime {
                    break // Nothing evicted.
                }

                isBufferFull = isBufferFullFor(newDataSize)
            } while isBufferFull

            timeChunkAsMilliseconds /= 2
        } while isBufferFull && timeChunkAsMilliseconds >= evictionAlgorithmTimeChunkLowThreshold

        if !isBufferFull {
            return false
        }

        // Held to the end of the function.
        let mediaSource = m_mediaSource.get().get()
        defer {
            withExtendedLifetime(mediaSource) {}
        }

        timeChunkAsMilliseconds = evictionAlgorithmInitialTimeChunk
        repeat {
            let timeChunk = WTF.MediaTime(milliseconds: timeChunkAsMilliseconds)

            repeat {
                var buffered = WebCore.PlatformTimeRanges(currentTime, .positiveInfinite)
                forEachTrackBuffer { trackBuffer in
                    trackBuffer.intersectWithBuffered(&buffered)
                }

                // Playback bridges gaps within the media source gap policy, so only
                // data located after the current playable segment is evictable. That
                // segment ends at the next real stall (nextStallTime evaluated against
                // this SourceBuffer's ranges).
                // When currentTime is not buffered here there is no playable segment,
                // so keep currentTime + timeChunk of look-ahead.
                let minimumRangeStartAfterCurrentTime: WTF.MediaTime
                if let mediaSource, buffered.contain(currentTime) {
                    minimumRangeStartAfterCurrentTime = mediaSource.nextStallTime(currentTime, buffered)
                } else {
                    minimumRangeStartAfterCurrentTime = currentTime + timeChunk
                }

                let rangeEndAfterCurrentTime = buffered.maximumBufferedTime()
                if buffered.length() == 0 {
                    break
                }

                if !rangeEndAfterCurrentTime.isValid() {
                    assertionFailure()
                    break
                }
                let rangeStartAfterCurrentTime = WTF.MediaTime.maximum(
                    minimumRangeStartAfterCurrentTime,
                    rangeEndAfterCurrentTime - timeChunk
                )

                if rangeStartAfterCurrentTime.isGreaterOrEqual(to: rangeEndAfterCurrentTime) {
                    break
                }

                // 4. For each range in removal ranges, run the coded frame removal algorithm with start and
                // end equal to the removal range start and end timestamp respectively.
                removeCodedFramesInternal(rangeStartAfterCurrentTime, rangeEndAfterCurrentTime, currentTime)
                if maximumBufferedTime() == rangeEndAfterCurrentTime {
                    break // Nothing evicted.
                }

                isBufferFull = isBufferFullFor(newDataSize)
            } while isBufferFull

            timeChunkAsMilliseconds /= 2
        } while isBufferFull && timeChunkAsMilliseconds >= evictionAlgorithmTimeChunkLowThreshold

        return isBufferFull
    }

    /// Runs the coded frame eviction algorithm for `newDataSize` more bytes; true when the buffer stays full.
    @cxx
    @implementation
    public func evictCodedFrames(_ newDataSize: UInt64, _ currentTime: WTF.MediaTime) -> Bool {
        // 3.5.13 Coded Frame Eviction Algorithm
        // http://www.w3.org/TR/media-source/#sourcebuffer-coded-frame-eviction

        // Held to the end of the function.
        guard let client = client().get() else {
            return true
        }
        defer {
            withExtendedLifetime(client) {}
        }

        if canAppend(newDataSize) {
            if !isBufferFullFor(newDataSize) {
                return false
            }
            // The buffer is full, but we will be able to evict the content prior appending.
            ensureWeakOnDispatcher(
                .init(
                    consuming:
                        .init { buffer in
                            _ = buffer.evictCodedFramesInternal(newDataSize, currentTime)
                        }
                )
            )
            return false
        }

        var returnValue = false
        ensureOnDispatcherSync(
            consuming:
                WTF.VoidFunction { [self] in
                    assert(m_dispatcher.get().isCurrent())
                    returnValue = evictCodedFramesInternal(newDataSize, currentTime)
                }
        )
        return returnValue
    }

    @cxx
    @implementation
    func evictCodedFramesInternal(_ newDataSize: UInt64, _ currentTime: WTF.MediaTime) -> Bool {
        // If the algorithm here is modified, computeEvictionData() must be updated accordingly.

        // This algorithm is run to free up space in this source buffer when new data is appended.
        // 1. Let new data equal the data that is about to be appended to this SourceBuffer.
        // 2. If the buffer full flag equals false, then abort these steps.
        var isBufferFull = isBufferFullFor(newDataSize) || hasTooManySamples()
        if !isBufferFull {
            return false
        }

        // 3. Let removal ranges equal a list of presentation time ranges that can be evicted from
        // the presentation to make room for the new data.

        // NOTE: begin by removing data from the beginning of the buffered ranges, timeChunk seconds at
        // a time, up to timeChunk seconds before currentTime.

        let initialBufferedSize = evictionData().contentSize
        log(
            .Debug,
            "evictCodedFramesInternal",
            "currentTime = \(currentTime.logJSONString), require \(initialBufferedSize &+ newDataSize) bytes, "
                + "maximum buffer size is \(maximumBufferSize())"
        )

        isBufferFull = evictFrames(newDataSize, currentTime)

        computeEvictionData(.Default)

        if !isBufferFull {
            log(.Debug, "evictCodedFramesInternal", "evicted \(initialBufferedSize &- evictionData().contentSize)")
            return false
        }

        log(.Error, "evictCodedFramesInternal", "FAILED to free enough after evicting \(initialBufferedSize &- evictionData().contentSize)")
        return true
    }

    /// True when `requiredSize` more bytes would reach the maximum buffer size.
    @cxx
    @implementation
    public func isBufferFullFor(_ requiredSize: UInt64) -> Bool {
        let (totalRequired, overflowed) = contentSize().addingReportingOverflow(requiredSize)
        if overflowed {
            return true
        }

        return totalRequired >= UInt64(UInt(bitPattern: maximumBufferSize()))
    }

    /// Queues a sample the parser produced for coded frame processing.
    @cxx
    @implementation
    public func didReceiveSample(_ sample: WebCore.MediaSampleRef) {
        assert(m_dispatcher.get().isCurrent())
        log(.Debug, "didReceiveSample", sample.get().logJSONString)

        appendPendingSample(consuming: sample)
    }

    /// Sets whether the source buffer is active, and tells the media source.
    @cxx
    @implementation
    public func setActive(_ isActive: Bool) {
        ensureWeakOnDispatcher(
            .init(
                consuming:
                    .init { buffer in
                        assert(buffer.m_dispatcher.get().isCurrent())
                        buffer.log(.Always, "setActive", "\(isActive)")
                        buffer.m_isActive = isActive
                        if let mediaSource = buffer.m_mediaSource.get().get() {
                            mediaSource.sourceBufferPrivateDidChangeActiveState(buffer, isActive)
                        }
                    }
            )
        )
    }

    /// Runs `function` on the dispatcher: now when called on it, else later.
    @cxx
    @implementation
    public func ensureOnDispatcher(_ function: WebCore.VoidFunctionArgument) {
        let dispatcher = m_dispatcher.get()
        if dispatcher.isCurrent() {
            function.take()()
            return
        }
        dispatcher.dispatch(consuming: function.take())
    }

    @cxx
    @implementation
    func ensureWeakOnDispatcher(_ function: WebCore.SourceBufferFunctionArgument) {
        let weakThis = weakSourceBufferPrivateForSwift()
        ensureOnDispatcher(
            .init(
                consuming:
                    WTF.VoidFunction {
                        if let protectedThis = weakThis.get().get() {
                            function.take()(protectedThis)
                        }
                    }
            )
        )
    }
}

#endif // ENABLE_MEDIA_SOURCE
