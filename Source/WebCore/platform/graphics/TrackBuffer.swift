// Copyright (C) 2022 Apple Inc. All rights reserved.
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

import WebCore_Private.Core.TrackBuffer

extension WebCore.TrackBuffer {
    @cxx
    @implementation
    func isAcceptableEnqueueGap(_ fromTime: WTF.MediaTime, _ toTime: WTF.MediaTime) -> Bool {
        if (toTime - fromTime).isLessOrEqual(to: WebCore.PlatformTimeRanges.timeFudgeFactor()) {
            return true
        }
        return Bool(fromCxx: m_isAcceptableEnqueueGap) && m_isAcceptableEnqueueGap(fromTime, toTime)
    }

    @cxx
    @implementation
    func maximumBufferedTime() -> WTF.MediaTime {
        if bufferedLength() == 0 {
            return .zero
        }
        return bufferedEnd()
    }

    @cxx
    @implementation
    func addBufferedRange(_ start: WTF.MediaTime, _ end: WTF.MediaTime, _ addTimeRangeOption: WebCore.AddTimeRangeOption) {
        m_buffered.add(start, end, addTimeRangeOption)
    }

    @cxx
    @implementation
    func reenqueueMediaForTime(_ time: WTF.MediaTime, _ isEnded: Bool) -> Bool {
        clearDecodeQueue()
        m_lastEnqueueDecodeEnd = time
        m_enqueueDiscontinuityBoundary = time + WebCore.PlatformTimeRanges.timeFudgeFactor()

        m_needsReenqueueing = false

        if sampleCount() == 0 {
            return false
        }

        // Find the sample which contains the current presentation time.
        var currentSample = sampleContainingPresentationTime(time).get()

        // Find the next sample, so long as its presentation start time is within
        // the gap-skipping policy from the seek target.
        if currentSample == nil, let nextSample = sampleStartingOnOrAfterPresentationTime(time).get(),
            isAcceptableEnqueueGap(time, nextSample.presentationTime())
        {
            currentSample = nextSample
        }

        // Find the last sample, so long as the track is ended, and the presentation time is after the last sample.
        if currentSample == nil && isEnded, let lastSample = lastSampleInPresentationOrder().get(),
            time.isGreaterOrEqual(to: lastSample.presentationEndTime())
        {
            currentSample = lastSample
        }

        guard let currentSample else {
            return false
        }

        return fillDecodeQueueFromSyncSamplePriorTo(currentSample, time)
    }

    @cxx
    @implementation
    func clipErasedRanges(_ erasedRanges: WebCore.PlatformTimeRanges) -> WebCore.PlatformTimeRanges {
        // Walk each disjoint erased range and consult its retained neighbour on
        // each side. The neighbour can be in one of four states, handled
        // symmetrically at both boundaries:
        //   - no neighbour: extend erasedRanges out to 0 or +inf so the
        //     surrounding unbuffered area is erased too.
        //   - gap (neighbour doesn't reach the erased range): pad the gap so
        //     artificial padding added during append() is removed here as well.
        //   - contiguous: nothing to do.
        //   - overlap (neighbour's range reaches inside the erased range):
        //     clip the erased range so m_buffered isn't stripped of coverage
        //     that a retained sample still holds (e.g. WebM sub-ms overlaps
        //     allowed by contiguousFrameTolerance).
        var clippedErasedRanges = WebCore.PlatformTimeRanges()
        var additionalErasedRanges = WebCore.PlatformTimeRanges()
        for index in 0..<erasedRanges.length() {
            var erasedStart = erasedRanges.start(index)
            var erasedEnd = WebCore.timeRangesEndForSwift(erasedRanges, index)

            if let previousSample = sampleBeforePresentationTime(erasedStart).get() {
                let previousEnd = previousSample.presentationTime() + previousSample.duration()
                if previousEnd.isLess(than: erasedStart) {
                    additionalErasedRanges.add(previousEnd, erasedStart, .None)
                } else if erasedStart.isLess(than: previousEnd) {
                    erasedStart = .minimum(previousEnd, erasedEnd)
                }
            } else {
                additionalErasedRanges.add(.zero, erasedStart, .None)
            }

            if let nextSample = sampleStartingAfterPresentationTime(erasedStart).get() {
                let nextStart = nextSample.presentationTime()
                if erasedEnd.isLess(than: nextStart) {
                    additionalErasedRanges.add(erasedEnd, nextStart, .None)
                } else if nextStart.isLess(than: erasedEnd) {
                    erasedEnd = .maximum(nextStart, erasedStart)
                }
            } else {
                additionalErasedRanges.add(erasedEnd, .positiveInfinite, .None)
            }

            if erasedStart.isLess(than: erasedEnd) {
                clippedErasedRanges.add(erasedStart, erasedEnd, .EliminateSmallGaps)
            }
        }
        if additionalErasedRanges.length() != 0 {
            clippedErasedRanges.unionWith(additionalErasedRanges)
        }
        return clippedErasedRanges
    }

    @cxx
    @implementation
    func resetTimestampOffset() {
        m_lastFrameTimescale = 0
        m_roundedTimestampOffset = .invalid
    }

    @cxx
    @implementation
    func reset() {
        m_lastDecodeTimestamp = .invalid
        m_greatestFrameDuration = .invalid
        m_lastFrameDuration = .invalid
        m_highestPresentationTimestamp = .invalid
        m_needRandomAccessFlag = true
    }

    @cxx
    @implementation
    func clearSamples() {
        m_samples.clear()
        clearDecodeQueue()
        m_buffered = WebCore.PlatformTimeRanges()
    }

    @cxx
    @implementation
    func clearDecodeQueue() {
        m_decodeQueue.clear()
        m_hasOutOfOrderFrames = false
        m_minimumEnqueuedPresentationTime = .invalid
        m_highestEnqueuedPresentationTime = .invalid
        m_lastEnqueuedDecodeKey = .init(first: .invalid, second: .invalid)
        // Reset the running reorder observation but keep m_maxObservedReorderDepth —
        // the codec-declared / previously-seen reorder depth remains valid across a
        // decode-queue flush (same stream, same codec config).
        m_maxPresentationTimeSeenInDecodeOrder = .invalid
        m_samplesSinceMaxPresentationTime = 0
    }

    @cxx
    @implementation
    func setRoundedTimestampOffset(_ time: WTF.MediaTime, _ timeScale: UInt32, _ roundingMargin: WTF.MediaTime) {
        m_roundedTimestampOffset = WebCore.TrackBuffer.roundTowardsTimeScaleWithRoundingMargin(time, timeScale, roundingMargin)
    }
}

extension WebCore.TrackBuffer {
    // The presentation time of the last sync sample in decode order at or before `time`, nil when there is none. The
    // sample's own presentation time is its key in the decode order map.
    func syncSamplePresentationTime(priorTo time: WTF.MediaTime) -> WTF.MediaTime? {
        guard let sample = syncSamplePriorToPresentationTime(time).get() else {
            return nil
        }
        return sample.presentationTime()
    }
}

#endif // ENABLE_MEDIA_SOURCE
