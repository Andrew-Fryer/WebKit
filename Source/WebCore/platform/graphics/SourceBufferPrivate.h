/*
 * Copyright (C) 2013 Google Inc. All rights reserved.
 * Copyright (C) 2013-2020 Apple Inc. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are
 * met:
 *
 *     * Redistributions of source code must retain the above copyright
 * notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above
 * copyright notice, this list of conditions and the following disclaimer
 * in the documentation and/or other materials provided with the
 * distribution.
 *     * Neither the name of Google Inc. nor the names of its
 * contributors may be used to endorse or promote products derived from
 * this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 * A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 * OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#pragma once

#if ENABLE(MEDIA_SOURCE)

#include <WebCore/InbandTextTrackPrivate.h>
#include <WebCore/MediaDescription.h>
#include <WebCore/MediaPlayer.h>
#include <WebCore/MediaSample.h>
#include <WebCore/MediaSourceSwiftTypes.h>
#include <WebCore/PlatformTimeRanges.h>
#include <WebCore/SampleMap.h>
#include <WebCore/SourceBufferPrivateClient.h>
#include <WebCore/TimeRanges.h>
#include <optional>
#include <wtf/Deque.h>
#include <wtf/EscapableByteSpan.h>
#include <wtf/Forward.h>
#include <wtf/Logger.h>
#include <wtf/LoggerHelper.h>
#include <wtf/NativePromise.h>
#include <wtf/Ref.h>
#include <wtf/RefCountable.h>
#include <wtf/StdUnorderedMap.h>
#include <wtf/SwiftBridging.h>
#include <wtf/ThreadSafeWeakPtr.h>
#include <wtf/UniqueRef.h>
#include <wtf/WeakPtr.h>
#include <wtf/WorkQueue.h>

namespace WebCore {

class MediaSourcePrivate;
class SharedBuffer;
class TrackBuffer;
class TrackInfo;
class TimeRanges;

#if ENABLE(ENCRYPTED_MEDIA)
class CDMInstance;
#endif
#if ENABLE(LEGACY_ENCRYPTED_MEDIA)
class LegacyCDMSession;
#endif

enum class SourceBufferAppendMode : uint8_t {
    Segments,
    Sequence
};

class SourceBufferPrivate
    : public ThreadSafeRefCountedAndCanMakeThreadSafeWeakPtr<SourceBufferPrivate>
#if !RELEASE_LOG_DISABLED
    , public LoggerHelper
#endif
{
public:
    WEBCORE_EXPORT explicit SourceBufferPrivate(MediaSourcePrivate&);
    WEBCORE_EXPORT virtual ~SourceBufferPrivate();

    virtual constexpr MediaPlatformType platformType() const = 0;

    WEBCORE_EXPORT void setActive(bool);

    WEBCORE_EXPORT Ref<MediaPromise> append(Ref<SharedBuffer>&&);

    NODELETE WEBCORE_EXPORT void abort();
    // Overrides must call the base class.
    virtual void resetParserState();
    virtual void removedFromMediaSource();

    virtual bool canSwitchToType(ContentType) { return false; }

    WEBCORE_EXPORT void setMediaSourceEnded(bool);
    WEBCORE_EXPORT void setMode(SourceBufferAppendMode);
    void reenqueueMediaIfNeeded(const MediaTime& currentMediaTime);
    SWIFT_UNSAFE WEBCORE_EXPORT void addTrackBuffer(TrackID, RefPtr<MediaDescription>&&);
    void resetTrackBuffers();
    void clearTrackBuffers(bool shouldReportToClient = false);
    void setAllTrackBuffersNeedRandomAccess();
    void setGroupStartTimestamp(MediaTime);
    void setGroupStartTimestampToEndTimestamp();
    void setShouldGenerateTimestamps(bool);
    WEBCORE_EXPORT Ref<MediaPromise> removeCodedFrames(const MediaTime& start, const MediaTime& end, const MediaTime& currentMediaTime);
    WEBCORE_EXPORT bool evictCodedFrames(uint64_t newDataSize, MediaTime currentTime);
    void asyncEvictCodedFrames(uint64_t newDataSize, const MediaTime& currentTime);
    WEBCORE_EXPORT virtual size_t platformEvictionThreshold() const;
    NODELETE WEBCORE_EXPORT uint64_t contentSize() const;
    void resetTimestampOffsetInTrackBuffers();
    virtual void startChangingType();
    NODELETE WEBCORE_EXPORT void setTimestampOffset(const MediaTime&);
    NODELETE WEBCORE_EXPORT MediaTime timestampOffset() const;
    NODELETE WEBCORE_EXPORT void setAppendWindowStart(const MediaTime&);
    NODELETE WEBCORE_EXPORT void setAppendWindowEnd(const MediaTime&);
    NODELETE WEBCORE_EXPORT std::pair<MediaTime, MediaTime> appendWindow() const;

    WEBCORE_EXPORT MediaTime computeSeekTime(SeekTarget);
    void reenqueueMediaForTime(MediaTime);
    WEBCORE_EXPORT virtual void updateTrackIds(Vector<std::pair<TrackID, TrackID>>&& trackIdPairs);

    NODELETE WEBCORE_EXPORT void setClient(SourceBufferPrivateClient&);

    NODELETE WEBCORE_EXPORT void setMediaSourceDuration(const MediaTime&);

    NODELETE WEBCORE_EXPORT bool isBufferFullFor(uint64_t requiredSize) const;
    NODELETE WEBCORE_EXPORT bool canAppend(uint64_t requiredSize) const;
    NODELETE WEBCORE_EXPORT SourceBufferEvictionData evictionData() const;
    WEBCORE_EXPORT Vector<PlatformTimeRanges> trackBuffersRanges() const;

    // Implements the SourceBuffer.buffered getter algorithm:
    // https://w3c.github.io/media-source/#dom-sourcebuffer-buffered
    // Used by SourceBuffer::updateBuffered() and MediaSourcePrivate when it
    // needs each active SourceBuffer's aggregate so the per-SourceBuffer
    // buffered TimeRanges is computed by a single routine.
    WEBCORE_EXPORT static PlatformTimeRanges computeBufferedRanges(const Vector<PlatformTimeRanges>& trackBufferedRanges, bool mediaSourceEnded);

    // Methods used by MediaSourcePrivate
    NODELETE bool hasReceivedFirstInitializationSegment() const;

    // Returns true if this SourceBuffer has an audio track whose buffered
    // ranges include `time`. If `excluded` is set, the track with that ID is
    // skipped (used so an audio TrackBuffer doesn't claim self-coverage when
    // querying the unified gap policy).
    bool isAudioBufferedAt(MediaTime, std::optional<TrackID> excluded) const;

    // Union of all audio TrackBuffers' buffered ranges in this
    // SourceBuffer. Caller must be on the dispatcher; the result is a
    // copy that's safe to merge into MediaSourcePrivate's lock-protected
    // audio-buffered cache.
    PlatformTimeRanges audioBufferedRanges() const;

    virtual size_t platformMaximumBufferSize() const { return 0; }
    Ref<GenericPromise> setMaximumBufferSize(size_t);

    // Methods for ManagedSourceBuffer
    void memoryPressure(const MediaTime& currentTime);

    // Methods for Detachable MediaSource
    virtual void detach() { }
    void attach();

    // Test Utility methods
    using SamplesPromise = NativePromise<Vector<String>, PlatformMediaError>;
    Ref<SamplesPromise> bufferedSamplesForTrackId(TrackID);
    WEBCORE_EXPORT virtual Ref<SamplesPromise> enqueuedSamplesForTrackID(TrackID);
    WEBCORE_EXPORT MediaTime minimumUpcomingPresentationTimeForTrackID(TrackID);
    virtual void setMaximumQueueDepthForTrackID(TrackID, uint64_t) { }

#if !RELEASE_LOG_DISABLED
    virtual const Logger& sourceBufferLogger() const = 0;
    virtual uint64_t sourceBufferLogIdentifier() = 0;
#endif

#if ENABLE(ENCRYPTED_MEDIA)
    virtual bool waitingForKey() const { return false; }
#endif

    // FIXME: (rdar://N) Swift does not import Logger's log members, which are variadic templates.
    bool willLogFromSwift(WTFLogLevel) const;
    void logFromSwift(WTFLogLevel, WTF::SpanUInt8 method NOESCAPE) const;
    void logFromSwift(WTFLogLevel, WTF::SpanUInt8 method NOESCAPE, WTF::SpanUInt8 message NOESCAPE) const;

    // FIXME: (rdar://N) swiftc crashes in SerializeSILPass on a signature that names a protected nested C++ type, so this is public.
    enum class NeedsFlush: bool {
        No = 0,
        Yes
    };

protected:
    WEBCORE_EXPORT explicit SourceBufferPrivate(MediaSourcePrivate&, WorkQueue&);
    MediaTime currentTime() const;
    NODELETE MediaTime mediaSourceDuration() const;

    WEBCORE_EXPORT void ensureOnDispatcher(VoidFunctionArgument) const;
    WEBCORE_EXPORT void ensureOnDispatcherSync(NOESCAPE Function<void()>&&);

    using InitializationSegment = SourceBufferPrivateClient::InitializationSegment;
    WEBCORE_EXPORT void didReceiveInitializationSegment(InitializationSegment&&);
    WEBCORE_EXPORT void didUpdateFormatDescriptionForTrackId(Ref<TrackInfo>&&, uint64_t);
    WEBCORE_EXPORT void didReceiveSample(MediaSampleRef);

    virtual Ref<MediaPromise> appendInternal(Ref<SharedBuffer>&&) = 0;
    virtual void resetParserStateInternal() = 0;
    virtual void flush(TrackID) { }
    virtual void enqueueSample(MoveOnlyArgument<Ref<MediaSample>>, TrackID) { }
    virtual void allSamplesInTrackEnqueued(TrackID) { }
    virtual bool isReadyForMoreSamples(TrackID) { return false; }
    virtual void notifyClientWhenReadyForMoreSamples(TrackID) { }

    virtual bool canSetMinimumUpcomingPresentationTime(TrackID) const { return false; }
    virtual void setMinimumUpcomingPresentationTime(TrackID, MediaTime) { }

    void reenqueSamples(TrackID, NeedsFlush = NeedsFlush::Yes);

    virtual bool precheckInitializationSegment(InitializationSegment) { return true; }
    virtual void processInitializationSegment(std::optional<InitializationSegment>&&) { }
    virtual void processFormatDescriptionForTrackId(Ref<TrackInfo>&&, uint64_t) { }

    void provideMediaData(TrackID);

    virtual bool isMediaSampleAllowed(const MediaSample&) const { return true; }

    // Must be called once all samples have been processed.
    WEBCORE_EXPORT void appendCompleted(bool parsingSucceeded, Function<void()>&& = [] { });

    NODELETE WEBCORE_EXPORT RefPtr<SourceBufferPrivateClient> client() const;

    ThreadSafeWeakPtr<MediaSourcePrivate> m_mediaSource { nullptr };
    const Ref<WorkQueue> m_dispatcher; // SerialFunctionDispatcher the SourceBufferPrivate/MediaSourcePrivate

    SourceBufferEvictionData m_evictionData WTF_GUARDED_BY_LOCK(m_lock);

    mutable Lock m_lock;
    MediaTime m_timestampOffset WTF_GUARDED_BY_LOCK(m_lock);
    std::atomic<size_t> m_maximumBufferSize { 0 };

#if ASSERT_ENABLED
    bool isOnCreationThread() const;
#endif

private:
    MediaTime minimumBufferedTime() const;
    MediaTime maximumBufferedTime() const;
    Ref<MediaPromise> updateBuffered();
    void updateHighestPresentationTimestamp();
    void updateMinimumUpcomingPresentationTime(TrackBuffer&, TrackID);
    void reenqueueMediaForTime(TrackBuffer&, TrackID, MediaTime, NeedsFlush = NeedsFlush::Yes);
    bool validateInitializationSegment(const InitializationSegment&);
    void provideMediaData(TrackBuffer&, TrackID);
    void setBufferedDirty(bool);
    void trySignalAllSamplesInTrackEnqueued(TrackBuffer&, TrackID);
    void appendPendingSample(Ref<MediaSample>&&);
    MediaTime findPreviousSyncSamplePresentationTime(MediaTime);
    bool evictCodedFramesInternal(uint64_t newDataSize, MediaTime currentTime);
    void removeCodedFramesInternal(MediaTime start, MediaTime end, MediaTime currentMediaTime);
    bool evictFrames(uint64_t newDataSize, MediaTime currentTime);
    bool hasTooManySamples() const;
    uint64_t totalTrackBufferSizeInBytes() const;
    void iterateTrackBuffers(NOESCAPE const Function<void(TrackBuffer&)>&);
    // FIXME: (rdar://N) Swift cannot subscript a std::unordered_map whose value is move-only, so the Swift walks of m_trackBufferMap go through these.
    void iterateTrackBuffersWithID(NOESCAPE const Function<bool(TrackID, TrackBuffer&)>&) const;
    bool withTrackBuffer(TrackID, NOESCAPE const Function<void(TrackBuffer&)>&) const;
    // FIXME: (rdar://192229417) Thread-safety annotations do not reach Swift, so Swift writes m_evictionData through this.
    void subtractContentSize(uint64_t removedSize) { Locker locker { m_lock }; ASSERT(m_evictionData.contentSize >= removedSize); m_evictionData.contentSize -= removedSize; }
    // FIXME: (rdar://N) Swift does not import a std::atomic member.
    size_t maximumBufferSize() const { return m_maximumBufferSize; }
    // FIXME: (rdar://N) Swift cannot construct a ThreadSafeWeakPtr from self (its constructor fails to instantiate).
    ThreadSafeWeakPtr<SourceBufferPrivate> weakSourceBufferPrivateForSwift() { return { *this }; }
    bool isReenqueuePending() const;
    // FIXME: (rdar://N) Swift copies a C++ class it passes by value even when consumed, so Swift dequeues each sample through this rather than building a MoveOnlyArgument.
    bool enqueueNextSample(TrackBuffer&, TrackID);

    void flushTracksThatNeedReenqueueing();

    using OperationPromise = NativePromise<void, PlatformMediaError, WTF::PromiseOption::Default | WTF::PromiseOption::NonExclusive>;

    void ensureWeakOnDispatcher(SourceBufferFunctionArgument);
    NODELETE MediaPromise& currentAppendProcessing() const;

    bool m_hasAudio WTF_GUARDED_BY_CAPABILITY(m_dispatcher.get()) { false };
    bool m_hasVideo WTF_GUARDED_BY_CAPABILITY(m_dispatcher.get()) { false };
    bool m_isActive WTF_GUARDED_BY_CAPABILITY(m_dispatcher.get()) { false };

    ThreadSafeWeakPtr<SourceBufferPrivateClient> m_client;

    StdUnorderedMap<TrackID, UniqueRef<TrackBuffer>> m_trackBufferMap WTF_GUARDED_BY_CAPABILITY(m_dispatcher.get());
    SourceBufferAppendMode m_appendMode  WTF_GUARDED_BY_CAPABILITY(m_dispatcher.get()) { SourceBufferAppendMode::Segments };

    Ref<OperationPromise> m_currentSourceBufferOperation { OperationPromise::createAndResolve() }; // Accessed on SourceBuffer's thread.

    bool m_shouldGenerateTimestamps WTF_GUARDED_BY_CAPABILITY(m_dispatcher.get()) { false };
    bool m_receivedFirstInitializationSegment WTF_GUARDED_BY_CAPABILITY(m_dispatcher.get()) { false };
    bool m_pendingInitializationSegmentForChangeType WTF_GUARDED_BY_CAPABILITY(m_dispatcher.get()) { false };
    std::atomic<size_t> m_abortCount { 0 };

    void processPendingMediaSamples();
    bool processMediaSample(SourceBufferPrivateClient&, Ref<MediaSample>&&, bool isPresentationTail);

public:
    // FIXME: (rdar://N) swiftc crashes in SerializeSILPass on a signature that names a private nested C++ type, so this is public.
    enum class ComputeEvictionDataRule {
        Default,
        ForceNotification
    };
private:
    void computeEvictionData(ComputeEvictionDataRule = ComputeEvictionDataRule::Default);
    // FIXME: (rdar://192229417) Thread-safety annotations do not reach Swift, so computeEvictionData stores this under m_lock.
    SourceBufferEvictionData trackBufferEvictionData();

    using SamplesVector = Vector<Ref<MediaSample>>;

    // In sequence mode with multiple tracks, finds the sample carrying the
    // smallest presentation timestamp across tracks, using a bounded per-track
    // look-ahead. Its index in the batch selects which sample step 1.3 of coded
    // frame processing fires on. Returns { 0, 0 } when no reordering is needed.
    struct PrioritySample {
        TrackID trackID { 0 };
        size_t index { 0 };
    };
    PrioritySample findPrioritySample(const SamplesVector&) const;

    // Runs coded frame processing over a settled append batch: fetches the
    // client, orders the batch around the priority sample, and feeds each
    // sample to processMediaSample.
    using PresentationTailMap = StdUnorderedMap<TrackID, Ref<MediaSample>>;
    Ref<MediaPromise> processNewMediaSamples(SamplesVector&&, PresentationTailMap&&);

    SamplesVector m_pendingSamples WTF_GUARDED_BY_CAPABILITY(m_dispatcher.get());
    // Per video track, the pending sample with the highest presentationEndTime. Maintained
    // incrementally in didReceiveSample and drained in lockstep with m_pendingSamples so
    // processPendingMediaSamples does not need to rescan the batch. Each entry holds a
    // reference to a sample that is also in m_pendingSamples.
    PresentationTailMap m_presentationTailPerTrack WTF_GUARDED_BY_CAPABILITY(m_dispatcher.get());
    Ref<MediaPromise> m_currentAppendProcessing WTF_GUARDED_BY_CAPABILITY(m_dispatcher.get()) { MediaPromise::createAndResolve() };

    MediaTime m_appendWindowStart WTF_GUARDED_BY_LOCK(m_lock) { MediaTime::zeroTime() };
    MediaTime m_appendWindowEnd WTF_GUARDED_BY_LOCK(m_lock) { MediaTime::positiveInfiniteTime() };
    MediaTime m_highestPresentationTimestamp WTF_GUARDED_BY_CAPABILITY(m_dispatcher.get());
    MediaTime m_mediaSourceDuration WTF_GUARDED_BY_LOCK(m_lock) { MediaTime::invalidTime() };

    MediaTime m_groupStartTimestamp WTF_GUARDED_BY_CAPABILITY(m_dispatcher.get()) { MediaTime::invalidTime() };
    MediaTime m_groupEndTimestamp WTF_GUARDED_BY_CAPABILITY(m_dispatcher.get()) { MediaTime::zeroTime() };

    bool m_isMediaSourceEnded WTF_GUARDED_BY_CAPABILITY(m_dispatcher.get()) { false };
    std::optional<InitializationSegment> m_lastInitializationSegment WTF_GUARDED_BY_CAPABILITY(m_dispatcher.get());

#if ASSERT_ENABLED
    const uint32_t m_creationThreadId { 0 };
#endif
} DERIVED_CLASS_SWIFT_SHARED_REFERENCE(.ref, .deref) SWIFT_PRIVATE_FILEID("WebCore/SourceBufferPrivate.swift");

} // namespace WebCore

#endif
