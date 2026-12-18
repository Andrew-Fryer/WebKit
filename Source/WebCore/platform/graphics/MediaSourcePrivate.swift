// Copyright (C) 2023-2026 Apple Inc. All rights reserved.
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

import WebCore_Private.Core.MediaSourcePrivate

extension WebCore.MediaSourcePrivate {
    /// Whether enough data is buffered past the current time to advance playback.
    @cxx
    @implementation
    public func hasFutureTime() -> Bool {
        if readyState() == .Closed {
            return false
        }
        let threshold = timeIsProgressing() ? WTF.MediaTime.zero : WebCore.MediaSourcePrivate.futureDataThreshold()
        return hasFutureTime(currentTime(), threshold)
    }

    /// Whether enough data is buffered past `currentTime` to advance it by the future data threshold.
    @cxx
    @implementation
    public func hasFutureTime(_ currentTime: WTF.MediaTime) -> Bool {
        hasFutureTime(currentTime, WebCore.MediaSourcePrivate.futureDataThreshold())
    }

    /// Whether the buffered range at `currentTime` reaches the duration or more than `threshold` past it.
    @cxx
    @implementation
    public func hasFutureTime(_ currentTime: WTF.MediaTime, _ threshold: WTF.MediaTime) -> Bool {
        if currentTime.isGreaterOrEqual(to: duration()) {
            return false
        }

        let ranges = buffered()
        let nearest = ranges.nearest(currentTime)
        let noExcludedTrack = WebCore.OptionalTrackID()
        if gapToleranceAtTime(currentTime, noExcludedTrack).isLess(than: WTF.abs(nearest - currentTime)) {
            return false
        }

        let found = ranges.find(nearest)
        // WTF.notFound, size_t's maximum, which Swift's Int holds as -1.
        if UInt(bitPattern: found) == UInt.max {
            return false
        }

        let localEnd = WebCore.timeRangesEndForSwift(ranges, UInt32(truncatingIfNeeded: found))

        if localEnd == duration() {
            return true
        }

        // https://html.spec.whatwg.org/multipage/media.html#dom-media-have_future_data
        // "Data for the immediate current playback position is available, as well as enough data
        // for the user agent to advance the current playback position in the direction of playback
        // at least a little without immediately reverting to the HAVE_METADATA state."
        // So we check if currentTime could progress further from its current value by at least one
        // video frame if paused, or if currentTime could go still progress.
        return threshold.isLess(than: localEnd - currentTime)
    }

    /// Whether `time` is within the gap tolerance of a buffered range.
    @cxx
    @implementation
    public func hasBufferedTime(_ time: WTF.MediaTime) -> Bool {
        if readyState() == .Closed {
            return false
        }

        if time.isInvalid() {
            return false
        }

        if duration().isLess(than: time) {
            return false
        }

        let ranges = buffered()
        if ranges.length() == 0 {
            return false
        }

        let noExcludedTrack = WebCore.OptionalTrackID()
        return WTF.abs(ranges.nearest(time) - time).isLessOrEqual(to: gapToleranceAtTime(time, noExcludedTrack))
    }

    /// Whether the current time is buffered or within the start gap allowance.
    @cxx
    @implementation
    public func hasCurrentTime() -> Bool {
        let time = currentTime()
        if hasBufferedTime(time) {
            return true
        }
        // Per MSE 2 §presentation-start-time: the user agent may treat a current
        // playback position at or after time 0 and before the first buffered
        // range as covered, provided the first range starts within a small
        // window after presentation start. Affects readyState only;
        // HTMLMediaElement.buffered reported to JS is unchanged.
        return readyState() != .Closed && isWithinStartGapAllowance(time)
    }

    /// Whether the pending seek target time is buffered.
    @cxx
    @implementation
    public func canCompleteWaitForTarget() -> Bool {
        assert(m_dispatcher.get().isCurrent())
        guard let targetTime = Optional(fromCxx: pendingSeekTargetTime()) else {
            return false
        }
        return hasBufferedTime(targetTime)
    }

    /// The media element's buffered ranges: the intersection of the active source buffers' ranges.
    @cxx
    @implementation
    public static func computeBufferedRanges(
        _ activeRanges: WebCore.PlatformTimeRangesVector,
        _ ended: Bool
    ) -> WebCore.PlatformTimeRanges {
        // 10.2 HTMLMediaElement Extensions - HTMLMediaElement's buffered
        // https://w3c.github.io/media-source/#htmlmediaelement-extensions-buffered

        // 1. If activeSourceBuffers.length equals 0 then return an empty TimeRanges
        //    object and abort these steps.
        if activeRanges.isEmpty() {
            return .init()
        }

        // 2. Let active ranges be the ranges returned by buffered for each
        //    SourceBuffer object in activeSourceBuffers.
        // 3. Let highest end time be the largest range end time in the active ranges.
        // FIXME: Borrow each ranges in place of the copy when WTF::Vector's span() imports as a safe Span.
        var highestEndTime = WTF.MediaTime.zero
        for index in 0..<activeRanges.size() {
            let ranges = activeRanges[index]
            if ranges.length() == 0 {
                continue
            }
            highestEndTime = .maximum(highestEndTime, ranges.maximumBufferedTime())
        }

        // Return an empty range if all ranges are empty.
        if !Bool(fromCxx: highestEndTime) {
            return .init()
        }

        // 4. Let intersection ranges equal a TimeRange object containing a single
        //    range from 0 to highest end time.
        var buffered = WebCore.PlatformTimeRanges(.zero, highestEndTime)

        // 5. For each SourceBuffer object in activeSourceBuffers run the following
        //    steps:
        for index in 0..<activeRanges.size() {
            let sourceRanges = activeRanges[index]
            // 5.1 Let source ranges equal the ranges returned by the buffered
            //     attribute on the current SourceBuffer.
            // 5.2 If readyState is "ended", then set the end time on the last
            //     range in source ranges to highest end time.
            // 5.3 Let new intersection ranges equal the intersection between
            //     the intersection ranges and the source ranges.
            // 5.4 Replace the ranges in intersection ranges with the new
            //     intersection ranges.
            if ended && sourceRanges.length() != 0 {
                var adjusted = sourceRanges
                adjusted.add(adjusted.maximumBufferedTime(), highestEndTime, .None)
                buffered.intersectWith(adjusted)
            } else {
                buffered.intersectWith(sourceRanges)
            }
        }

        return buffered
    }

    /// The media element's seekable ranges, from the duration, the buffered ranges and the live seekable range.
    @cxx
    @implementation
    public func seekable() -> WebCore.PlatformTimeRanges {
        let state = seekableState()
        let duration = state.duration
        var buffered = state.buffered
        let liveSeekable = state.liveSeekable

        // 6. HTMLMediaElement Extensions, seekable
        // W3C Editor's Draft 16 September 2016
        // https://rawgit.com/w3c/media-source/45627646344eea0170dd1cbc5a3d508ca751abb8/media-source-respec.html#htmlmediaelement-extensions

        // ↳ If duration equals NaN:
        // Return an empty TimeRanges object.
        if duration.isInvalid() {
            return .init()
        }

        // ↳ If duration equals positive Infinity:
        if duration.isPositiveInfinite() {
            // If live seekable range is not empty:
            if liveSeekable.length() != 0 {
                // Let union ranges be the union of live seekable range and the HTMLMediaElement.buffered attribute.
                buffered.unionWith(liveSeekable)
                // Return a single range with a start time equal to the earliest start time in union ranges
                // and an end time equal to the highest end time in union ranges and abort these steps.
                buffered.add(buffered.start(0), buffered.maximumBufferedTime(), .None)
                return buffered
            }

            // If the HTMLMediaElement.buffered attribute returns an empty TimeRanges object, then return
            // an empty TimeRanges object and abort these steps.
            if buffered.length() == 0 {
                return .init()
            }

            // Return a single range with a start time of 0 and an end time equal to the highest end time
            // reported by the HTMLMediaElement.buffered attribute.
            return .init(.zero, buffered.maximumBufferedTime())
        }

        // ↳ Otherwise:
        // Return a single range with a start time of 0 and an end time equal to duration.
        return .init(.zero, duration)
    }

    /// Runs `function` at once on the dispatcher, or dispatches it there from another thread.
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

    /// The pending seek target time, or the player's current time when no seek is pending.
    @cxx
    @implementation
    public func currentTime() -> WTF.MediaTime {
        if let time = Optional(fromCxx: pendingSeekTargetTime()) {
            return time
        }
        return platformCurrentTime()
    }

    /// Called when the media source closes; there is nothing to release.
    @cxx
    @implementation
    public func shutdown() {
    }

    /// The time at which playback from `currentTime` runs out of buffered data.
    @cxx
    @implementation
    public func nextStallTime(_ currentTime: WTF.MediaTime) -> WTF.MediaTime {
        nextStallTime(currentTime, buffered())
    }

    /// The largest gap between buffered ranges that playback at `time` treats as buffered.
    @cxx
    @implementation
    public func gapToleranceAtTime(_ time: WTF.MediaTime, _ excluded: WebCore.OptionalTrackID) -> WTF.MediaTime {
        // Start-of-stream allowance: gap is before the first buffered range and
        // close to presentation start time.
        if isWithinStartGapAllowance(time) {
            return WebCore.MediaSourcePrivate.startGapAllowance()
        }

        // Mid-stream: widen to audioCoveredGapTolerance() when an audio track
        // bridges the gap, otherwise midStreamGapTolerance().
        //
        // When called with an `excluded` track the caller is on the dispatcher
        // (TrackBuffer's IsCoveredByOtherTracks lambda runs from
        // SourceBufferPrivate methods that assert dispatcher); walk
        // m_activeSourceBuffers directly.
        if let excludedTrackID = Optional(fromCxx: excluded) {
            assert(m_dispatcher.get().isCurrent())
            for activeSourceBuffer in m_activeSourceBuffers {
                if let sourceBuffer = activeSourceBuffer.get(), sourceBuffer.isAudioBufferedAt(time, .init(excludedTrackID)) {
                    return WebCore.MediaSourcePrivate.audioCoveredGapTolerance()
                }
            }
            return WebCore.MediaSourcePrivate.midStreamGapTolerance()
        }

        // Other callers read the cached audio union.
        return audioBufferedContains(time)
            ? WebCore.MediaSourcePrivate.audioCoveredGapTolerance() : WebCore.MediaSourcePrivate.midStreamGapTolerance()
    }

    /// Whether `time` is before a first buffered range that starts within the start gap allowance.
    @cxx
    @implementation
    public func isWithinStartGapAllowance(_ time: WTF.MediaTime) -> Bool {
        // MSE 2 §presentation-start-time:
        // "For the purposes of determining if HTMLMediaElement's buffered contains
        // a TimeRanges that includes the current playback position, implementations
        // MAY choose to allow a current playback position at or after presentation
        // start time and before the first TimeRanges to play the first TimeRanges
        // if that TimeRanges starts within a reasonably short time, like 1 second,
        // after presentation start time. This allowance accommodates the reality
        // that muxed streams commonly do not begin all tracks precisely at
        // presentation start time. Implementations MUST report the actual buffered
        // range, regardless of this allowance."
        let startGapAllowance = WebCore.MediaSourcePrivate.startGapAllowance()
        if time.isLess(than: .zero) || time.isGreaterOrEqual(to: startGapAllowance) {
            return false
        }
        let ranges = buffered()
        if ranges.length() == 0 {
            return false
        }
        return ranges.start(0).isLessOrEqual(to: startGapAllowance) && time.isLess(than: ranges.start(0))
    }
}

#endif // ENABLE_MEDIA_SOURCE
