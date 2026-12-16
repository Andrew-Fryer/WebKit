/*
 * Copyright (C) 2026 Apple Inc. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS''
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
 * THE POSSIBILITY OF SUCH DAMAGE.
 */

#import "config.h"

#if ENABLE(MEDIA_SOURCE) && PLATFORM(COCOA)

#import "Helpers/PlatformUtilities.h"
#import "Helpers/cocoa/TestNSBundleExtras.h"
#import <WebCore/ContentType.h>
#import <WebCore/ISOBMFFPreParser.h>
#import <WebCore/MediaDescription.h>
#import <WebCore/MediaPromiseTypes.h>
#import <WebCore/MediaSample.h>
#import <WebCore/MediaSampleAVFObjC.h>
#import <WebCore/MediaSourceConfiguration.h>
#import <WebCore/MediaSourcePrivate.h>
#import <WebCore/MediaSourcePrivateClient.h>
#import <WebCore/PlatformTimeRanges.h>
#import <WebCore/SampleMap.h>
#import <WebCore/SharedBuffer.h>
#import <WebCore/SourceBufferParser.h>
#import <WebCore/SourceBufferPrivate.h>
#import <WebCore/SourceBufferPrivateClient.h>
#import <mach/mach.h>
#import <malloc/malloc.h>
#import <wtf/Logger.h>
#import <wtf/MonotonicTime.h>
#import <wtf/RunLoop.h>
#import <wtf/StdLibExtras.h>
#import <wtf/WorkQueue.h>
#import <wtf/text/ASCIILiteral.h>

// The shared bench for the media source stack. It drives production entry points only:
//   WebMAppendParse, MP4AppendParse   SourceBufferParser::create and appendData (the MP4 path through ISOBMFFPreParser)
//   SampleMapLookups                  SampleMap find and iterate calls
//   SampleDivide                      MediaSample::divide
//   CodedFrameRemoval                 SourceBufferPrivate::removeCodedFrames to TrackBuffer::removeSamples
//   ProvideMediaDataReenqueue         MediaSourcePrivate::reenqueueMediaForTime to SourceBufferPrivate::reenqueueMediaForTime
//                                     and provideMediaData
// The last two drive a MediaSourcePrivate and a SourceBufferPrivate subclass of the test's own, whose track buffers the
// test creates through SourceBufferPrivate::addTrackBuffer, as SourceBuffer does from an initialization segment. The
// shapes that run through a web process (WebM player load) are not here.
// Each shape folds what it produced into a checksum and compares it with an expected value below. An expected checksum
// of 0 means none is set for this configuration; the shape then prints its checksum without checking it.

namespace TestWebKitAPI {

using namespace WebCore;

struct Digest {
    void add(uint64_t value) { state = (state ^ value) * 0x100000001b3ull; state ^= state >> 29; }
    void add(const MediaTime& time) { add(static_cast<uint64_t>(time.timeValue())); add(static_cast<uint64_t>(time.timeScale())); }
    uint64_t state { 0xcbf29ce484222325ull };
};

// A sample's sizeInBytes is 8 larger in the Debug build (cause not traced), so the digests differ by configuration. The
// coded frame removal and re-enqueue digests, whose samples are the test's own, differ by configuration too (cause not
// traced). Builds of the same configuration produce the same digests.
#if ASSERT_ENABLED
static constexpr uint64_t expectedWebMAppend = 0x76694695d9b04cedull;
static constexpr uint64_t expectedMP4Append = 0x2a1125ac3a726c05ull;
static constexpr uint64_t expectedSampleMapLookups = 0xe99a1f0d0eaa00a8ull;
static constexpr uint64_t expectedSampleDivide = 0xc0230593f8bffec9ull;
static constexpr uint64_t expectedCodedFrameRemoval = 0xdf42c483f63cf265ull;
static constexpr uint64_t expectedProvideMediaDataReenqueue = 0x88a10dfc06537bcfull;
#else
static constexpr uint64_t expectedWebMAppend = 0xd53fffbcf0604e79ull;
static constexpr uint64_t expectedMP4Append = 0x30b07cb6c50e3cb4ull;
static constexpr uint64_t expectedSampleMapLookups = 0xd1447bf878d9adb0ull;
static constexpr uint64_t expectedSampleDivide = 0xe0e6c5072e7f1622ull;
static constexpr uint64_t expectedCodedFrameRemoval = 0xc8630b06f8c37f1eull;
static constexpr uint64_t expectedProvideMediaDataReenqueue = 0xdf739b84b5d4cb5aull;
#endif

// The work of one timed pass, fixed so that every pass produces the same checksum; the repeat and round counts are
// sized so that a pass takes long enough to time.
static constexpr unsigned timedPasses = 10;
static constexpr unsigned webmRepeats = 4;
static constexpr unsigned mp4Repeats = 100;
static constexpr unsigned divideRounds = 4;
static constexpr unsigned lookupRounds = 200;
static constexpr unsigned samplesPerTrack = 1000;
static constexpr size_t chunkSize = 64 * 1024;
static constexpr unsigned removalSamples = 10000;
static constexpr unsigned removalRepeats = 4;
static constexpr unsigned reenqueueSamplesPerTrack = 1000;
static constexpr unsigned reenqueueRounds = 1600;

// time * numerator / denominator, exactly.
static MediaTime fraction(const MediaTime& time, int64_t numerator, int32_t denominator)
{
    return MediaTime(time.timeValue() * numerator, time.timeScale() * denominator);
}

static const char* lastParseFailure = "";

// The task's phys_footprint (private dirty memory, stack and compressed pages; clean image pages are not in it), or its
// lifetime peak.
static int64_t physFootprint(bool peak)
{
    task_vm_info_data_t info { };
    mach_msg_type_number_t count = TASK_VM_INFO_COUNT;
    if (task_info(mach_task_self(), TASK_VM_INFO, reinterpret_cast<task_info_t>(&info), &count) != KERN_SUCCESS)
        return 0;
    return peak ? info.ledger_phys_footprint_peak : info.phys_footprint;
}

template<typename Pass>
static void runShape(ASCIILiteral name, uint64_t expected, size_t bytesPerPass, Pass&& pass)
{
    uint64_t checksum = pass();
    if (!checksum) {
        // A pass returns 0 only when a parse failed. Fail here and print no timing line, so no run reports "checksum=0".
        ADD_FAILURE() << name.characters() << ": parse failed: " << lastParseFailure;
        return;
    }
    if (expected)
        EXPECT_EQ(checksum, expected) << "Expected parse ok for " << name.characters() << ": " << lastParseFailure;
    else {
        EXPECT_NE(checksum, 0u) << name.characters();
        SAFE_PRINTF("%s: checksum=%016llx (not yet recorded)\n", name, static_cast<unsigned long long>(checksum));
    }
    // Memory: the footprint after the warm pass above (setup and one call of the shape's path), the lifetime peak
    // after three more passes, and the footprint after them with the allocator's free pages released. Run one shape per
    // process (--gtest_filter=MediaSourcePlayerBench.<Shape>), since the peak is a lifetime maximum.
    malloc_zone_pressure_relief(nullptr, 0);
    int64_t baseline = physFootprint(false);
    for (unsigned i = 0; i < 3; ++i) {
        uint64_t again = pass();
        EXPECT_EQ(again, checksum) << name.characters();
    }
    int64_t peak = physFootprint(true);
    malloc_zone_pressure_relief(nullptr, 0);
    int64_t retained = physFootprint(false);
    SAFE_PRINTF("Footprint %s: baseline=%lld peak_added=%lld retained_added=%lld bytes\n", name, static_cast<long long>(baseline), static_cast<long long>(peak - baseline), static_cast<long long>(retained - baseline));

    if (!getenv("WEBKIT_RUN_BENCHMARKS"))
        return;
    auto start = MonotonicTime::now();
    for (unsigned i = 0; i < timedPasses; ++i) {
        uint64_t again = pass();
        EXPECT_EQ(again, checksum) << name.characters();
    }
    Seconds elapsed = MonotonicTime::now() - start;
    // Six decimals of MB/s, so that a slow shape does not print as 0.0.
    SAFE_PRINTF("%s: %.1f ms %.6f MB/s checksum=%016llx\n", name, elapsed.milliseconds(), bytesPerPass * timedPasses / elapsed.seconds() / 1e6, static_cast<unsigned long long>(checksum));
}

template<typename Promise>
static void settle(Ref<Promise>&& promise)
{
    bool done = false;
    promise->whenSettled(WorkQueue::mainSingleton(), [&done](auto&&) {
        done = true;
    });
    Util::run(&done);
}

static RefPtr<SharedBuffer> resourceBuffer(NSString *name, NSString *extension)
{
    RetainPtr url = [NSBundle.test_resourcesBundle URLForResource:name withExtension:extension];
    if (!url)
        return nullptr;
    RetainPtr data = [NSData dataWithContentsOfURL:url.get()];
    if (!data)
        return nullptr;
    return SharedBuffer::create(data.get());
}

using InitializationSegment = SourceBufferPrivateClient::InitializationSegment;

// What a parser produced from one file: the initialization segment and the samples, in append order.
struct ParsedMedia {
    InitializationSegment init;
    bool hasInit { false };
    Vector<Ref<MediaSample>> samples;
    Digest digest;
    size_t divisable { 0 };
};

enum class ParseMode { Whole, Chunked, PreParsed };

// Appends the file to a fresh parser for contentType. The WebM parser calls back synchronously through the client-thread
// callback, so a sentinel posted after the append runs after every callback. The MP4 parser calls back from its own queue,
// so its wait spins the run loop until expectedSamples have arrived, or, when the count is not known yet, until the
// sample count stops changing.
static std::shared_ptr<ParsedMedia> parseMedia(const String& contentType, SharedBuffer& buffer, ParseMode mode, size_t expectedSamples = 0)
{
    auto result = std::make_shared<ParsedMedia>();
    RefPtr parser = SourceBufferParser::create(ContentType { contentType }, MediaSourceConfiguration { });
    if (!parser) {
        lastParseFailure = "no parser: the VP8 decoder and the WebM parser come from libwebrtc.dylib, loaded weakly from @loader_path/../../../libwebrtc.dylib of WebCore, so it must be at that path";
        return nullptr;
    }
    parser->setCallOnClientThreadCallback([](auto&& function) {
        RunLoop::mainSingleton().dispatch(WTF::move(function));
    });
    parser->setDidParseInitializationDataCallback([result](InitializationSegment&& segment) {
        result->init = WTF::move(segment);
        result->hasInit = true;
    });
    parser->setDidProvideMediaDataCallback([result](Ref<MediaSampleAVFObjC>&& sample, uint64_t trackID, const String&) {
        result->digest.add(trackID);
        result->digest.add(sample->presentationTime());
        result->digest.add(sample->decodeTime());
        result->digest.add(sample->duration());
        result->digest.add(sample->sizeInBytes());
        result->digest.add(static_cast<uint64_t>(sample->flags()));
        if (sample->isDivisable())
            ++result->divisable;
        result->samples.append(WTF::move(sample));
    });

    bool ok = true;
    if (mode == ParseMode::PreParsed) {
        ISOBMFFPreParser preParser([&](Ref<const SharedBuffer>&& data, ISOBMFFPreParser::AppendFlags flags) {
            if (!parser->appendData(WTF::move(data), flags))
                ok = false;
        });
        if (!preParser.appendData(Ref<const SharedBuffer> { buffer }))
            ok = false;
    } else if (mode == ParseMode::Whole)
        ok = !!parser->appendData(Ref<const SharedBuffer> { buffer });
    else {
        auto bytes = buffer.span();
        for (size_t offset = 0; offset < bytes.size() && ok; offset += chunkSize) {
            Ref chunk = SharedBuffer::create(bytes.subspan(offset, std::min(chunkSize, bytes.size() - offset)));
            ok = !!parser->appendData(Ref<const SharedBuffer> { chunk });
        }
    }
    if (!ok) {
        lastParseFailure = "append failed";
        return nullptr;
    }
    parser->flushPendingMediaData();

    if (parser->type() == SourceBufferParser::Type::WebM) {
        bool done = false;
        RunLoop::mainSingleton().dispatch([&done] {
            done = true;
        });
        Util::run(&done);
    } else if (expectedSamples) {
        // The timed shapes know the count: the parse is done when the last sample has arrived, polled every 100 us so
        // that no fixed wait lies inside the timed region. The digest holds the sample count and every sample's fields,
        // so a pass that ended before a sample arrived has another checksum. A parse that never delivers all of them
        // gives up after 10 s.
        auto deadline = MonotonicTime::now() + 10_s;
        while (result->samples.size() < expectedSamples && MonotonicTime::now() < deadline)
            Util::runFor(100_us);
    } else {
        size_t last = 0;
        for (unsigned stable = 0; stable < 4;) {
            Util::runFor(5_ms);
            stable = result->samples.size() == last ? stable + 1 : 0;
            last = result->samples.size();
        }
    }
    parser->invalidate();
    result->digest.add(result->samples.size());
    result->digest.add(result->hasInit);
    return result;
}

static const String webmType = "video/webm; codecs=\"vp8\""_s;
static const String mp4Type = "video/mp4"_s;

// Copies of the parsed samples laid end to end, copies times over. A sample's timestamps are changed in place by the
// code that consumes it, so every pass builds new ones.
static Vector<Ref<MediaSample>> freshSamples(const ParsedMedia& media, unsigned copies)
{
    Vector<Ref<MediaSample>> result;
    if (media.samples.isEmpty())
        return result;
    MediaTime span = media.samples.last()->presentationEndTime() - media.samples.first()->presentationTime();
    result.reserveInitialCapacity(media.samples.size() * copies);
    for (unsigned copy = 0; copy < copies; ++copy) {
        for (auto& sample : media.samples) {
            Ref fresh = sample->createCopyWithAdjustedStartTime(MediaTime::zeroTime());
            if (copy)
                fresh->offsetTimestampsBy(span * static_cast<int32_t>(copy));
            result.append(WTF::move(fresh));
        }
    }
    return result;
}

static unsigned copiesFor(const ParsedMedia& media)
{
    return std::max<unsigned>(1, (samplesPerTrack + media.samples.size() - 1) / std::max<size_t>(1, media.samples.size()));
}

static MediaTime endOf(const Vector<Ref<MediaSample>>& samples)
{
    MediaTime end = MediaTime::zeroTime();
    for (auto& sample : samples)
        end = std::max(end, sample->presentationEndTime());
    return end;
}

// A media source and a source buffer for the shapes that need track buffers. WebCore's mock source needs a mock player,
// which it does not export, so these follow the mock's flow: the source buffer's appendInternal delivers an
// initialization segment and the samples it was given, and its renderer takes every sample at once.

static constexpr TrackID benchVideoTrack = 1;
static constexpr TrackID benchAudioTrack = 2;
static constexpr unsigned benchSamplesPerSecond = 25;
static constexpr size_t benchSampleSize = 64;

class MSEBenchSample final : public MediaSample {
public:
    static Ref<MSEBenchSample> create(TrackID trackID, MediaTime time, MediaTime duration, SampleFlags flags) { return adoptRef(*new MSEBenchSample(trackID, time, duration, flags)); }

private:
    MSEBenchSample(TrackID trackID, MediaTime time, MediaTime duration, SampleFlags flags)
        : m_trackID(trackID)
        , m_presentationTime(time)
        , m_decodeTime(time)
        , m_duration(duration)
        , m_flags(flags)
    {
    }

    MediaTime presentationTime() const final { return m_presentationTime; }
    MediaTime decodeTime() const final { return m_decodeTime; }
    MediaTime duration() const final { return m_duration; }
    TrackID trackID() const final { return m_trackID; }
    size_t sizeInBytes() const final { return benchSampleSize; }
    FloatSize presentationSize() const final { return { }; }
    void offsetTimestampsBy(MediaTime offset) final
    {
        m_presentationTime += offset;
        m_decodeTime += offset;
    }
    void setTimestamps(MediaTime presentationTime, MediaTime decodeTime) final
    {
        m_presentationTime = presentationTime;
        m_decodeTime = decodeTime;
    }
    Ref<MediaSample> createNonDisplayingCopy() const final
    {
        Ref copy = create(m_trackID, m_presentationTime, m_duration, static_cast<SampleFlags>(m_flags | IsNonDisplaying));
        copy->m_decodeTime = m_decodeTime;
        return copy;
    }
    Ref<MediaSample> createCopyWithAdjustedStartTime(MediaTime offset) const final
    {
        MediaTime clamped = std::max(MediaTime::zeroTime(), std::min(offset, m_duration));
        Ref copy = create(m_trackID, m_presentationTime + clamped, m_duration - clamped, m_flags);
        copy->m_decodeTime = m_decodeTime + clamped;
        return copy;
    }
    SampleFlags flags() const final { return m_flags; }
    PlatformSample platformSample() const final { return PlatformSample { static_cast<const MockSampleBox*>(nullptr) }; }
    Type type() const final { return Type::None; }

    TrackID m_trackID;
    MediaTime m_presentationTime;
    MediaTime m_decodeTime;
    MediaTime m_duration;
    SampleFlags m_flags;
};

class MSEBenchDescription final : public MediaDescription {
public:
    static Ref<MSEBenchDescription> create(bool isVideo) { return adoptRef(*new MSEBenchDescription(isVideo)); }

private:
    explicit MSEBenchDescription(bool isVideo)
        : MediaDescription(String { isVideo ? "mock-video"_s : "mock-audio"_s })
        , m_isVideo(isVideo)
    {
    }

    bool isVideo() const final { return m_isVideo; }
    bool isAudio() const final { return !m_isVideo; }
    bool isText() const final { return false; }

    bool m_isVideo;
};

// perTrack samples on the video track, 40 ms each, a sync sample every second, and, with the audio track, as many on
// it, every one a sync sample, interleaved in decode order.
static Vector<Ref<MediaSample>> generatedSamples(unsigned perTrack, bool withAudio)
{
    Vector<Ref<MediaSample>> samples;
    samples.reserveInitialCapacity(perTrack * (withAudio ? 2 : 1));
    MediaTime duration(1000 / benchSamplesPerSecond, 1000);
    for (unsigned i = 0; i < perTrack; ++i) {
        MediaTime time(static_cast<int64_t>(i) * duration.timeValue(), duration.timeScale());
        samples.append(MSEBenchSample::create(benchVideoTrack, time, duration, (i % benchSamplesPerSecond) ? MediaSample::None : MediaSample::IsSync));
        if (withAudio)
            samples.append(MSEBenchSample::create(benchAudioTrack, time, duration, MediaSample::IsSync));
    }
    return samples;
}

// Resolves every request, and digests the buffered ranges and eviction data the source buffer reports.
class MSEBenchBufferClient final : public SourceBufferPrivateClient {
public:
    static Ref<MSEBenchBufferClient> create() { return adoptRef(*new MSEBenchBufferClient); }

    Digest digest;
    size_t droppedSamples { 0 };

private:
    Ref<MediaPromise> sourceBufferPrivateDidReceiveInitializationSegment(InitializationSegment&&) final { return MediaPromise::createAndResolve(); }
    Ref<MediaPromise> sourceBufferPrivateBufferedChanged(const Vector<PlatformTimeRanges>& ranges) final
    {
        for (auto& trackRanges : ranges) {
            digest.add(trackRanges.length());
            if (trackRanges.length()) {
                digest.add(trackRanges.start(0));
                digest.add(trackRanges.maximumBufferedTime());
            }
        }
        return MediaPromise::createAndResolve();
    }
    Ref<MediaPromise> sourceBufferPrivateDurationChanged(const MediaTime& duration) final
    {
        digest.add(duration);
        return MediaPromise::createAndResolve();
    }
    void sourceBufferPrivateHighestPresentationTimestampChanged(const MediaTime& time) final { digest.add(time); }
    void sourceBufferPrivateDidDropSample() final { ++droppedSamples; }
    void sourceBufferPrivateEvictionDataChanged(const SourceBufferEvictionData& data) final
    {
        digest.add(data.contentSize);
        digest.add(data.numMediaSamples);
    }
    Ref<MediaPromise> sourceBufferPrivateDidAttach(InitializationSegment&&) final { return MediaPromise::createAndResolve(); }
};

class MSEBenchMediaClient final : public MediaSourcePrivateClient {
public:
    static Ref<MSEBenchMediaClient> create() { return adoptRef(*new MSEBenchMediaClient); }
    void release() { m_private = nullptr; }

private:
    void setPrivateAndOpen(Ref<MediaSourcePrivate>&& source) final { m_private = WTF::move(source); }
    void reOpen() final { }
    RefPtr<MediaSourcePrivate> mediaSourcePrivate() const final { return m_private; }
    void monitorSourceBuffers() final { }
#if !RELEASE_LOG_DISABLED
    void setLogIdentifier(uint64_t) final { }
#endif
    void failedToCreateRenderer(RendererType) final { }

    RefPtr<MediaSourcePrivate> m_private;
};

class MSEBenchSource final : public MediaSourcePrivate {
public:
    static Ref<MSEBenchSource> create(MediaSourcePrivateClient& client)
    {
        Ref source = adoptRef(*new MSEBenchSource(client));
        client.setPrivateAndOpen(source.copyRef());
        return source;
    }

    AddStatus addSourceBuffer(const ContentType&, const MediaSourceConfiguration&, RefPtr<SourceBufferPrivate>&) final;

private:
    explicit MSEBenchSource(MediaSourcePrivateClient& client)
        : MediaSourcePrivate(client)
    {
    }

    RefPtr<MediaPlayerPrivateInterface> player() const final { return nullptr; }
    void setPlayer(MediaPlayerPrivateInterface*) final { }
    constexpr MediaPlatformType platformType() const final { return MediaPlatformType::Mock; }
    void notifyActiveSourceBuffersChanged() final { }
    MediaTime platformCurrentTime() const final { return MediaTime::zeroTime(); }
};

class MSEBenchSourceBuffer final : public SourceBufferPrivate {
public:
    static Ref<MSEBenchSourceBuffer> create(MediaSourcePrivate& source) { return adoptRef(*new MSEBenchSourceBuffer(source)); }

    // The next append delivers these, after the initialization segment if it is the first.
    void queueSamples(Vector<Ref<MediaSample>>&& samples) { m_queuedSamples = WTF::move(samples); }

    // What the renderer took: the enqueued samples go into enqueueDigest while it is set.
    Digest* enqueueDigest { nullptr };
    uint64_t enqueuedSamples { 0 };

private:
    explicit MSEBenchSourceBuffer(MediaSourcePrivate& source)
        : SourceBufferPrivate(source)
#if !RELEASE_LOG_DISABLED
        , m_logger(Logger::create(this))
#endif
    {
    }

    constexpr MediaPlatformType platformType() const final { return MediaPlatformType::Mock; }

    Ref<MediaPromise> appendInternal(Ref<SharedBuffer>&&) final
    {
        if (!m_deliveredInitializationSegment) {
            m_deliveredInitializationSegment = true;
            didReceiveInitializationSegment(InitializationSegment { });
        }
        auto samples = std::exchange(m_queuedSamples, { });
        for (auto& sample : samples)
            didReceiveSample(WTF::move(sample));
        return MediaPromise::createAndResolve();
    }

    // SourceBufferPrivate's resetParserState, removedFromMediaSource and startChangingType are not exported, so these do
    // not call them; the shapes never abort, detach or change type.
    void resetParserStateInternal() final { }
    void resetParserState() final { }
    void removedFromMediaSource() final { }
    void startChangingType() final { }

    void flush(TrackID trackID) final
    {
        if (enqueueDigest)
            enqueueDigest->add(trackID);
    }
    void enqueueSample(MoveOnlyArgument<Ref<MediaSample>> argument, TrackID trackID) final
    {
        Ref<MediaSample> sample = argument.take();
        ++enqueuedSamples;
        if (!enqueueDigest)
            return;
        enqueueDigest->add(trackID);
        enqueueDigest->add(sample->presentationTime());
        enqueueDigest->add(static_cast<uint64_t>(sample->flags()));
    }
    void allSamplesInTrackEnqueued(TrackID) final { }
    bool isReadyForMoreSamples(TrackID) final { return true; }
    void notifyClientWhenReadyForMoreSamples(TrackID) final { }

#if !RELEASE_LOG_DISABLED
    const Logger& logger() const final { return m_logger.get(); }
    ASCIILiteral logClassName() const final { return "MSEBenchSourceBuffer"_s; }
    uint64_t logIdentifier() const final { return 1; }
    WTFLogChannel& logChannel() const final
    {
        static WTFLogChannel channel { };
        return channel;
    }
    const Logger& sourceBufferLogger() const final { return m_logger.get(); }
    uint64_t sourceBufferLogIdentifier() final { return 1; }
#endif

    Vector<Ref<MediaSample>> m_queuedSamples;
    bool m_deliveredInitializationSegment { false };
#if !RELEASE_LOG_DISABLED
    const Ref<const Logger> m_logger;
#endif
};

MediaSourcePrivate::AddStatus MSEBenchSource::addSourceBuffer(const ContentType&, const MediaSourceConfiguration&, RefPtr<SourceBufferPrivate>& sourceBuffer)
{
    {
        Locker locker { m_lock };
        m_sourceBuffers.append(MSEBenchSourceBuffer::create(*this));
        sourceBuffer = m_sourceBuffers.last();
    }
    sourceBuffer->setMediaSourceDuration(duration());
    return AddStatus::Ok;
}

// A source with one source buffer, whose client is the bench's.
struct MSEBenchEnvironment {
    MSEBenchEnvironment()
    {
        RefPtr<SourceBufferPrivate> sourceBuffer;
        source->addSourceBuffer(ContentType { "video/mock; codecs=\"mock\""_s }, MediaSourceConfiguration { }, sourceBuffer);
        buffer = static_cast<MSEBenchSourceBuffer*>(sourceBuffer.get());
        buffer->setClient(client.get());
    }
    ~MSEBenchEnvironment()
    {
        source->shutdown();
        mediaClient->release();
    }

    void addTrack(TrackID trackID, bool isVideo) { buffer->addTrackBuffer(trackID, RefPtr<MediaDescription> { MSEBenchDescription::create(isVideo) }); }

    // Appends the queued samples and waits until the source buffer has processed them.
    void append(Vector<Ref<MediaSample>>&& samples)
    {
        buffer->queueSamples(WTF::move(samples));
        // An empty append returns before appendInternal, so the append carries one byte, which appendInternal ignores.
        settle(buffer->append(SharedBuffer::create(Vector<uint8_t> { 0 })));
    }

    const Ref<MSEBenchMediaClient> mediaClient { MSEBenchMediaClient::create() };
    const Ref<MSEBenchSource> source { MSEBenchSource::create(mediaClient.get()) };
    const Ref<MSEBenchBufferClient> client { MSEBenchBufferClient::create() };
    RefPtr<MSEBenchSourceBuffer> buffer;
};

TEST(MediaSourcePlayerBench, StartUp)
{
}

// Path: the libwebm-based WebM parser (initialization segment, clusters, SimpleBlocks, sample creation), the whole file at
// once and in 64 KB chunks.
TEST(MediaSourcePlayerBench, WebMAppendParse)
{
    auto buffer = resourceBuffer(@"test-mse", @"webm");
    ASSERT_TRUE(buffer);
    runShape("WebMAppendParse"_s, expectedWebMAppend, buffer->size() * 2 * webmRepeats, [&] {
        Digest digest;
        for (unsigned i = 0; i < webmRepeats; ++i) {
            auto whole = parseMedia(webmType, *buffer, ParseMode::Whole);
            auto chunked = parseMedia(webmType, *buffer, ParseMode::Chunked);
            if (!whole || !chunked)
                return static_cast<uint64_t>(0);
            digest.add(whole->digest.state);
            digest.add(chunked->digest.state);
        }
        return digest.state;
    });
}

// Path: ISOBMFFPreParser and the AVStreamDataParser parser for video/mp4 (initialization segment, sample extraction,
// division of multi-sample buffers).
TEST(MediaSourcePlayerBench, MP4AppendParse)
{
    auto buffer = resourceBuffer(@"test-mse", @"mp4");
    ASSERT_TRUE(buffer);
    auto first = parseMedia(mp4Type, *buffer, ParseMode::PreParsed);
    ASSERT_TRUE(first);
    EXPECT_GT(first->samples.size(), 0u);
    SAFE_PRINTF("MP4AppendParse: %zu samples, %zu divisable\n", first->samples.size(), first->divisable);
    size_t sampleCount = first->samples.size();
    runShape("MP4AppendParse"_s, expectedMP4Append, buffer->size() * mp4Repeats, [&] {
        Digest digest;
        for (unsigned i = 0; i < mp4Repeats; ++i) {
            auto media = parseMedia(mp4Type, *buffer, ParseMode::PreParsed, sampleCount);
            if (!media)
                return static_cast<uint64_t>(0);
            digest.add(media->digest.state);
        }
        return digest.state;
    });
}

// Path: SampleMap presentation-order and decode-order find and iterate calls.
TEST(MediaSourcePlayerBench, SampleMapLookups)
{
    auto buffer = resourceBuffer(@"test-mse", @"webm");
    ASSERT_TRUE(buffer);
    auto media = parseMedia(webmType, *buffer, ParseMode::Whole);
    ASSERT_TRUE(media);
    ASSERT_FALSE(media->samples.isEmpty());
    auto samples = freshSamples(*media, copiesFor(*media) * 10);
    SampleMap map;
    for (auto& sample : samples)
        map.addSample(sample.copyRef());
    MediaTime end = endOf(samples);
    runShape("SampleMapLookups"_s, expectedSampleMapLookups, samples.size() * lookupRounds, [&] {
        Digest digest;
        for (unsigned round = 0; round < lookupRounds; ++round) {
            MediaTime time = fraction(end, round, lookupRounds);
            auto containing = map.presentationOrder().findSampleContainingPresentationTime(time);
            digest.add(containing != map.presentationOrder().end());
            auto after = map.presentationOrder().findSampleStartingOnOrAfterPresentationTime(time);
            if (after != map.presentationOrder().end())
                digest.add(after->second->presentationTime());
            auto sync = map.decodeOrder().findSyncSamplePriorToPresentationTime(time);
            if (sync != map.decodeOrder().rend()) {
                digest.add(sync->second->decodeTime());
                auto it = map.decodeOrder().findSampleWithDecodeKey(sync->first);
                for (unsigned n = 0; n < 16 && it != map.decodeOrder().end(); ++n, ++it)
                    digest.add(it->second->sizeInBytes());
            }
            auto range = map.presentationOrder().findSamplesBetweenPresentationTimes(time, time + MediaTime(1, 1));
            digest.add(static_cast<uint64_t>(std::distance(range.first, range.second)));
        }
        digest.add(map.size());
        return digest.state;
    });
}

// Path: MediaSample::divide at points inside and at the ends of the multi-sample buffers the MP4 parser provides.
TEST(MediaSourcePlayerBench, SampleDivide)
{
    auto buffer = resourceBuffer(@"test-mse", @"mp4");
    ASSERT_TRUE(buffer);
    auto media = parseMedia(mp4Type, *buffer, ParseMode::PreParsed);
    ASSERT_TRUE(media);
    Vector<Ref<MediaSample>> divisable;
    for (auto& sample : media->samples) {
        if (sample->isDivisable())
            divisable.append(sample.copyRef());
    }
    size_t divisableBytes = 0;
    for (auto& sample : divisable)
        divisableBytes += sample->sizeInBytes();
    SAFE_PRINTF("SampleDivide: %zu divisable of %zu samples\n", divisable.size(), media->samples.size());
    runShape("SampleDivide"_s, expectedSampleDivide, divisableBytes * 2 * divideRounds, [&] {
        Digest digest;
        digest.add(divisable.size());
        for (unsigned round = 0; round < divideRounds; ++round) {
            for (auto& sample : divisable) {
                MediaTime middle = sample->presentationTime() + fraction(sample->duration(), 1, 2);
                auto [first, second] = sample->divide(middle, MediaSample::UseEndTime::DoNotUse);
                digest.add(!!first);
                digest.add(!!second);
                if (first)
                    digest.add(first->duration());
                if (second)
                    digest.add(second->presentationTime());
                auto [before, after] = sample->divide(sample->presentationEndTime() - fraction(sample->duration(), 1, 4), MediaSample::UseEndTime::Use);
                digest.add(!!before);
                digest.add(!!after);
                if (before)
                    digest.add(before->sizeInBytes());
            }
        }
        return digest.state;
    });
}

// Path: SourceBufferPrivate::removeCodedFrames through TrackBuffer::removeCodedFrames and removeSamples, with the buffered
// ranges and eviction data recomputed and reported after each removal. Each repeat buffers 10,000 generated samples on one
// track (400 s), then removes them in 1-second ranges: every other second first, so the early removals split one buffered
// range into many, then the seconds between.
TEST(MediaSourcePlayerBench, CodedFrameRemoval)
{
    static constexpr unsigned seconds = removalSamples / benchSamplesPerSecond;
    runShape("CodedFrameRemoval"_s, expectedCodedFrameRemoval, removalSamples * benchSampleSize * removalRepeats, [&] {
        Digest digest;
        for (unsigned repeat = 0; repeat < removalRepeats; ++repeat) {
            MSEBenchEnvironment environment;
            environment.addTrack(benchVideoTrack, true);
            environment.append(generatedSamples(removalSamples, false));
            uint64_t buffered = environment.buffer->contentSize();
            if (buffered != removalSamples * benchSampleSize || environment.client->droppedSamples) {
                lastParseFailure = "the append did not buffer every generated sample";
                return static_cast<uint64_t>(0);
            }
            digest.add(buffered);
            for (unsigned parity = 0; parity < 2; ++parity) {
                for (unsigned second = parity; second < seconds; second += 2) {
                    settle(environment.buffer->removeCodedFrames(MediaTime(second, 1), MediaTime(second + 1, 1), MediaTime::zeroTime()));
                    digest.add(environment.buffer->contentSize());
                }
            }
            digest.add(environment.client->digest.state);
        }
        return digest.state;
    });
}

// Path: MediaSourcePrivate::reenqueueMediaForTime, then for each track of the active source buffer, the flush,
// TrackBuffer::reenqueueMediaForTime (the sync sample before the time, non-displaying copies up to it, the decode queue
// to the end) and provideMediaData into a renderer that is always ready. 2,000 generated samples on two tracks (40 s),
// reenqueued at reenqueueRounds times spread over them.
TEST(MediaSourcePlayerBench, ProvideMediaDataReenqueue)
{
    MSEBenchEnvironment environment;
    environment.addTrack(benchVideoTrack, true);
    environment.addTrack(benchAudioTrack, false);
    environment.buffer->setActive(true);
    environment.append(generatedSamples(reenqueueSamplesPerTrack, true));
    ASSERT_EQ(environment.buffer->contentSize(), 2 * reenqueueSamplesPerTrack * benchSampleSize);
    ASSERT_EQ(environment.client->droppedSamples, 0u);
    MediaTime end(reenqueueSamplesPerTrack * 1000 / benchSamplesPerSecond, 1000);
    // About half of each track is enqueued per call.
    runShape("ProvideMediaDataReenqueue"_s, expectedProvideMediaDataReenqueue, reenqueueRounds * reenqueueSamplesPerTrack * benchSampleSize, [&] {
        Digest digest;
        uint64_t enqueuedBefore = environment.buffer->enqueuedSamples;
        environment.buffer->enqueueDigest = &digest;
        for (unsigned round = 0; round < reenqueueRounds; ++round)
            settle(environment.source->reenqueueMediaForTime(fraction(end, round, reenqueueRounds)));
        environment.buffer->enqueueDigest = nullptr;
        uint64_t enqueued = environment.buffer->enqueuedSamples - enqueuedBefore;
        if (!enqueued) {
            lastParseFailure = "the reenqueues enqueued no samples";
            return static_cast<uint64_t>(0);
        }
        digest.add(enqueued);
        return digest.state;
    });
}

} // namespace TestWebKitAPI

#endif
