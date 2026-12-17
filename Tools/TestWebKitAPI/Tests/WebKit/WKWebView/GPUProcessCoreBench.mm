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

#if ENABLE(GPU_PROCESS) && PLATFORM(COCOA)

#import "Helpers/PlatformUtilities.h"
#import "Helpers/Test.h"
#import "Helpers/cocoa/ProcessTerminationTestUtilities.h"
#import "Helpers/cocoa/TestNavigationDelegate.h"
#import "Helpers/cocoa/TestWKWebView.h"
#import <WebKit/WKPreferencesPrivate.h>
#import <WebKit/WKProcessPoolPrivate.h>
#import <WebKit/WKWebViewConfigurationPrivate.h>
#import <WebKit/WKWebViewPrivate.h>
#import <WebKit/WKWebsiteDataStorePrivate.h>
#import <WebKit/_WKFeature.h>
#import <cstdio>
#import <cstdlib>
#import <signal.h>
#import <wtf/HexNumber.h>
#import <wtf/MonotonicTime.h>
#import <wtf/NeverDestroyed.h>
#import <wtf/RetainPtr.h>
#import <wtf/StdLibExtras.h>
#import <wtf/text/MakeString.h>
#import <wtf/text/StringToIntegerConversion.h>

// The GPU process's core shapes, through WebKit's API and the web platform alone, so that they build and run in
// Release (the IPC testing API, which Tools/TestWebKitAPI/Tests/WebKit/WKPage/GPUProcessBench.cpp uses, is compiled out
// of it). Each TEST runs one pass and compares the digest of what the pass observed with the value recorded below; with
// WEBKIT_RUN_BENCHMARKS=1 it repeats for at least a second and prints
//     <Shape>: <ms> ms <n> MB/s checksum=<digest>
// where n is the bytes the pass moves per second, or, for the one-off shapes, the pass's pixel readback per second:
// the rate of the operation, whose ratio between two arms is what counts.
//
//  * GPUProcessLaunch: the first canvas drawing in a web view whose process is up, with no GPU process running: the GPU
//    process's launch (its initialization), its connection to the web process and the first rendering backend.
//  * ConnectionSetup: the same first drawing in a second web process (its own data store, in the same pool) when the
//    GPU process is already running: GPUConnectionToWebProcess's creation, its registrations and its initialization, and
//    the first rendering backend. A pass ends by releasing the web view, which closes the connection.
//  * MessageSync: synchronous messages through the connection's dispatch to a receiver: HTMLMediaElement.canPlayType
//    of a type string the web process has not asked about, which it asks the GPU process about with
//    RemoteMediaPlayerManagerProxy::SupportsTypeAndCodecs (a cache in the web process answers a repeated one).
//  * MessageAsync: asynchronous messages through the same dispatch: a media element's player created and deleted
//    (RemoteMediaPlayerManagerProxy::CreateMediaPlayer and DeleteMediaPlayer, neither with a reply).
//  * MediaSourceEnqueue: the per-sample path: a MediaSource's source buffer appended with test-mse.mp4's video track and
//    played, so that the web process's remote renderer sends its samples to RemoteAudioVideoRendererProxyManager
//    (EnqueueSample).
//
// The messages these shapes send are real ones, with the work of their receivers (the media engine's answer, the
// player's creation) in the time. The messages of GPUConnectionToWebProcess that do nothing, and so measure the
// dispatch alone, need the IPC testing API: GPUProcessBench.cpp has them for Debug builds.

namespace TestWebKitAPI {

namespace GPUProcessCoreBench {

// The digest of what one pass observed, recorded from the C++ (ISLAND_BASE) build. EXPECT_EQ prints the digest it
// computed as checksum=<hex>.
struct RecordedChecksums {
    uint64_t gpuProcessLaunch;
    uint64_t connectionSetup;
    uint64_t messageSync;
    uint64_t messageAsync;
    uint64_t mediaSourceEnqueue;
};
static constexpr RecordedChecksums recordedChecksums { 0x4e376172037242b0ull, 0x187ba005a4809ec0ull, 0x72eca7b7d1584c91ull, 0x84b352fd0b0bae96ull, 0xd51e3c0fbddf2df7ull };

static constexpr unsigned syncMessageCount = 200;
static constexpr unsigned asyncMessageCount = 20;
static constexpr double canvasReadbackBytes = 64 * 64 * 4;
static constexpr double mediaSourceBytes = 79877; // the size of test-mse.mp4 without its audio track's boxes

struct PassResult {
    double milliseconds { 0 };
    double bytes { 0 };
    uint64_t digest { 0 };
};

static bool runsBenchmarks()
{
    auto* value = getenv("WEBKIT_RUN_BENCHMARKS");
    return value && *value && std::string(value) != "0";
}

// FNV-1a over the bytes of what a pass observed.
class Digest {
public:
    void add(NSString *string)
    {
        for (const char* byte = string.UTF8String; byte && *byte; ++byte)
            m_value = (m_value ^ static_cast<uint8_t>(*byte)) * 0x100000001b3ull;
        m_value = (m_value ^ 0x3b) * 0x100000001b3ull;
    }
    uint64_t value() const { return m_value; }

private:
    uint64_t m_value { 0xcbf29ce484222325ull };
};

static void enableFeature(WKWebViewConfiguration *configuration, NSString *key)
{
    for (_WKFeature *feature in [WKPreferences _features]) {
        if ([feature.key isEqualToString:key])
            [configuration.preferences _setEnabled:YES forFeature:feature];
    }
}

static RetainPtr<WKWebViewConfiguration> makeConfiguration(WKProcessPool *pool)
{
    RetainPtr configuration = adoptNS([[WKWebViewConfiguration alloc] init]);
    [configuration setProcessPool:pool];
    [configuration setWebsiteDataStore:[WKWebsiteDataStore nonPersistentDataStore]];
    enableFeature(configuration.get(), @"UseGPUProcessForCanvasRenderingEnabled");
    enableFeature(configuration.get(), @"UseGPUProcessForMediaEnabled");
    return configuration;
}

static RetainPtr<TestWKWebView> makeWebView(WKWebViewConfiguration *configuration, NSString *html)
{
    RetainPtr webView = adoptNS([[TestWKWebView alloc] initWithFrame:NSMakeRect(0, 0, 400, 300) configuration:configuration]);
    [webView synchronouslyLoadHTMLString:html];
    return webView;
}

static NSString * const blankPage = @"<!DOCTYPE html><meta charset=utf-8><body><p>GPU process bench</p></body>";

// A 64 x 64 canvas drawn into and read back: the page's first message to the GPU process opens its connection.
static NSString * const firstDrawScript = @"const canvas = document.createElement('canvas'); canvas.width = canvas.height = 64;"
    "document.body.appendChild(canvas); const context = canvas.getContext('2d');"
    "context.fillStyle = 'rgb(200, 100, 50)'; context.fillRect(0, 0, 64, 64);"
    "const pixels = context.getImageData(0, 0, 64, 64).data; return Array.from(pixels.slice(0, 16)).join(',') + ':' + pixels.length;";

static NSString *callScript(TestWKWebView *webView, NSString *script)
{
    NSError *error = nil;
    id result = [webView objectByCallingAsyncFunction:script withArguments:@{ } error:&error];
    EXPECT_NULL(error);
    if (error)
        SAFE_PRINTF("script failed: %s\n", makeUTF8CString(String { (NSString *)(error.userInfo[@"WKJavaScriptExceptionMessage"] ?: error.localizedDescription) }));
    return [result isKindOfClass:NSString.class] ? (NSString *)result : @"";
}

static bool waitForExit(pid_t pid)
{
    for (unsigned i = 0; i < 2000 && processStillRunning(pid); ++i)
        Util::runFor(5_ms);
    return !processStillRunning(pid);
}

// Ends the GPU process a previous pass left running (it outlives its pool for a while), outside any timing.
static void terminateRunningGPUProcess(WKProcessPool *pool)
{
    pid_t gpuProcess = [pool _gpuProcessIdentifier];
    if (!gpuProcess)
        return;
    kill(gpuProcess, SIGKILL);
    EXPECT_TRUE(waitForExit(gpuProcess));
}

static PassResult runLaunchPass()
{
    RetainPtr pool = adoptNS([[WKProcessPool alloc] init]);
    RetainPtr configuration = makeConfiguration(pool.get());
    RetainPtr webView = makeWebView(configuration.get(), blankPage);
    terminateRunningGPUProcess(pool.get());
    EXPECT_EQ([pool _gpuProcessIdentifier], 0);

    MonotonicTime start = MonotonicTime::now();
    RetainPtr<NSString> drawn = callScript(webView.get(), firstDrawScript);
    PassResult result;
    result.milliseconds = (MonotonicTime::now() - start).milliseconds();
    result.bytes = canvasReadbackBytes;
    EXPECT_NE([pool _gpuProcessIdentifier], 0);

    Digest digest;
    digest.add(@"GPUProcessLaunch");
    digest.add(drawn.get());
    digest.add([pool _gpuProcessIdentifier] ? @"launched" : @"not launched");
    result.digest = digest.value();
    return result;
}

// The pool and the first web view of the connection-setup shape: the first view keeps the GPU process running.
class ConnectionSetupFixture {
public:
    ConnectionSetupFixture()
        : m_pool(adoptNS([[WKProcessPool alloc] init]))
        , m_configuration(makeConfiguration(m_pool.get()))
        , m_firstView(makeWebView(m_configuration.get(), blankPage))
    {
        EXPECT_TRUE(callScript(m_firstView.get(), firstDrawScript).length);
    }

    WKProcessPool *pool() const { return m_pool.get(); }

private:
    RetainPtr<WKProcessPool> m_pool;
    RetainPtr<WKWebViewConfiguration> m_configuration;
    RetainPtr<TestWKWebView> m_firstView;
};

static PassResult runConnectionSetupPass(ConnectionSetupFixture& fixture)
{
    // Its own data store, so its own web process, which the blank page starts before the timing.
    RetainPtr configuration = makeConfiguration(fixture.pool());
    RetainPtr webView = makeWebView(configuration.get(), blankPage);
    pid_t gpuProcessBefore = [fixture.pool() _gpuProcessIdentifier];

    MonotonicTime start = MonotonicTime::now();
    RetainPtr<NSString> drawn = callScript(webView.get(), firstDrawScript);
    PassResult result;
    result.milliseconds = (MonotonicTime::now() - start).milliseconds();
    result.bytes = canvasReadbackBytes;
    EXPECT_NE(gpuProcessBefore, 0);
    EXPECT_EQ(gpuProcessBefore, [fixture.pool() _gpuProcessIdentifier]);

    Digest digest;
    digest.add(@"ConnectionSetup");
    digest.add(drawn.get());
    result.digest = digest.value();
    webView = nullptr;
    return result;
}

// Type strings no earlier call has used, so that none is answered from the web process's cache.
static unsigned nextTypeIndex = 0;

static PassResult runMessageSyncPass(TestWKWebView *webView, unsigned pass)
{
    NSError *error = nil;
    MonotonicTime start = MonotonicTime::now();
    id answers = [webView objectByCallingAsyncFunction:@"const video = document.createElement('video'); const answers = [];"
        "for (let i = first; i < first + count; ++i)"
        "    answers.push(video.canPlayType('video/mp4; codecs=\"avc1.64' + i.toString(16).padStart(4, '0') + '\"').length);"
        "return answers.join(',');"
        withArguments:@{ @"first": @(nextTypeIndex), @"count": @(syncMessageCount) } error:&error];
    PassResult result;
    result.milliseconds = (MonotonicTime::now() - start).milliseconds();
    result.bytes = syncMessageCount * 64.0;
    EXPECT_NULL(error);
    // The blank page draws nothing, so a GPU process the pool reports is one the media messages launched.
    EXPECT_NE([webView.configuration.processPool _gpuProcessIdentifier], 0);
    nextTypeIndex += syncMessageCount;

    Digest digest;
    digest.add(@"MessageSync");
    // The answers of the first pass only: a later pass asks about other strings, which the engine answers alike.
    if (!pass)
        digest.add([answers isKindOfClass:NSString.class] ? (NSString *)answers : @"");
    result.digest = digest.value();
    return result;
}

static PassResult runMessageAsyncPass(TestWKWebView *webView, unsigned pass)
{
    NSError *error = nil;
    MonotonicTime start = MonotonicTime::now();
    // A media element given a source creates its player on the next turn of the event loop; clearing the source
    // deletes it. The last call is a synchronous one, which the GPU process answers after the messages before it.
    id answer = [webView objectByCallingAsyncFunction:@"const video = document.createElement('video'); video.preload = 'metadata'; let created = 0;"
        "for (let i = 0; i < count; ++i) {"
        "    video.src = 'data:video/mp4;base64,AAAA' + i; video.load();"
        "    await new Promise(resolve => setTimeout(resolve, 0)); ++created;"
        "    video.removeAttribute('src'); video.load();"
        "}"
        "return created + ':' + video.canPlayType('audio/mp4; codecs=\"mp4a.40.2\"').length;"
        withArguments:@{ @"count": @(asyncMessageCount) } error:&error];
    PassResult result;
    result.milliseconds = (MonotonicTime::now() - start).milliseconds();
    result.bytes = asyncMessageCount * 128.0;
    EXPECT_NULL(error);
    EXPECT_NE([webView.configuration.processPool _gpuProcessIdentifier], 0);

    Digest digest;
    digest.add(@"MessageAsync");
    digest.add([answer isKindOfClass:NSString.class] ? (NSString *)answer : @"");
    (void)pass;
    result.digest = digest.value();
    return result;
}

// What the last media source pass saw, named in a digest mismatch's message.
static String& lastObservation()
{
    static NeverDestroyed<String> observation;
    return observation.get();
}

// test-mse.mp4 without its audio track (track 2): its trak, its trex and its traf in each moof go, the video run's data
// offset (from its moof's start) drops by the bytes taken out of that moof, and the sidx goes. The samples stay where
// they are in each mdat. A host with no audio output device fails the audio renderer
// (AVSampleBufferAudioRenderer status Failed), which the media element reports as MEDIA_ERR_DECODE: without the audio
// track the GPU process creates no audio renderer, and every video sample still goes through EnqueueSample.
static NSString * const videoOnlyScript = @"function videoOnly(data) {"
    "    const bytes = new Uint8Array(data); const view = new DataView(data);"
    "    const type = at => String.fromCharCode(...bytes.subarray(at + 4, at + 8));"
    "    const children = (start, end) => { const list = []; for (let at = start; at < end; at += view.getUint32(at)) list.push(at); return list; };"
    "    const child = (at, name) => children(at + 8, at + view.getUint32(at)).find(inner => type(inner) === name);"
    "    const trackID = at => {"
    "        if (type(at) === 'trex') return view.getUint32(at + 12);"
    "        if (type(at) === 'traf') return view.getUint32(child(at, 'tfhd') + 12);"
    "        if (type(at) === 'trak') { const header = child(at, 'tkhd'); return view.getUint32(header + (bytes[header + 8] ? 28 : 20)); }"
    "        return 0;"
    "    };"
    "    const kept = at => type(at) !== 'sidx' && trackID(at) !== 2;"
    "    const rebuild = (at, shift) => {"
    "        const size = view.getUint32(at);"
    "        const box = bytes.slice(at, at + size);"
    "        if (type(at) === 'trun' && (bytes[at + 11] & 1))"
    "            new DataView(box.buffer).setInt32(16, view.getInt32(at + 16) - shift);"
    "        if (!['moov', 'mvex', 'moof', 'traf'].includes(type(at)))"
    "            return box;"
    "        const inner = children(at + 8, at + size);"
    "        const removed = inner.filter(at => !kept(at)).reduce((sum, at) => sum + view.getUint32(at), 0);"
    "        const parts = inner.filter(kept).map(at => rebuild(at, type(at) === 'traf' ? shift + removed : shift));"
    "        const out = new Uint8Array(8 + parts.reduce((sum, part) => sum + part.length, 0));"
    "        out.set(bytes.subarray(at, at + 8)); new DataView(out.buffer).setUint32(0, out.length);"
    "        let offset = 8; for (const part of parts) { out.set(part, offset); offset += part.length; }"
    "        return out;"
    "    };"
    "    const parts = children(0, bytes.length).filter(kept).map(at => rebuild(at, 0));"
    "    const out = new Uint8Array(parts.reduce((sum, part) => sum + part.length, 0));"
    "    let offset = 0; for (const part of parts) { out.set(part, offset); offset += part.length; }"
    "    return out;"
    "}";

static PassResult runMediaSourceEnqueuePass()
{
    RetainPtr pool = adoptNS([[WKProcessPool alloc] init]);
    RetainPtr configuration = makeConfiguration(pool.get());
    [configuration setMediaTypesRequiringUserActionForPlayback:WKAudiovisualMediaTypeNone];
    [[configuration preferences] _setMediaSourceEnabled:YES];
    [[configuration preferences] _setAllowFileAccessFromFileURLs:YES];
    RetainPtr webView = adoptNS([[TestWKWebView alloc] initWithFrame:NSMakeRect(0, 0, 640, 480) configuration:configuration.get()]);
    [webView synchronouslyLoadTestPageNamed:@"mse-seekable-ranges"];
    NSError *error = nil;
    // The file is read and rewritten outside the timing; the pass times the append, the enqueue and the play.
    id length = [webView objectByCallingAsyncFunction:[videoOnlyScript stringByAppendingString:@"window.videoOnlyData = videoOnly(await fetchMedia()); return videoOnlyData.length;"] withArguments:@{ } error:&error];
    EXPECT_NULL(error);
    EXPECT_TRUE([length isKindOfClass:NSNumber.class] && [(NSNumber *)length unsignedIntValue] == mediaSourceBytes);

    error = nil;
    MonotonicTime start = MonotonicTime::now();
    id played = [webView objectByCallingAsyncFunction:@"const video = document.getElementsByTagName('video')[0];"
        "const failed = new Promise(resolve => video.addEventListener('error', () => resolve('error'), { once: true }));"
        "const play = async () => {"
        "    source = new MediaSource(); video.src = URL.createObjectURL(source);"
        "    await new Promise(resolve => source.addEventListener('sourceopen', resolve, { once: true }));"
        "    const sourceBuffer = source.addSourceBuffer('video/mp4;codecs=\"avc1.4D4001\"'); sourceBuffer.appendBuffer(videoOnlyData);"
        "    await new Promise(resolve => sourceBuffer.addEventListener('updateend', resolve, { once: true }));"
        "    await video.play(); return true;"
        "};"
        "const played = await Promise.race([play(), failed, new Promise(resolve => setTimeout(() => resolve('timeout'), 10000))]);"
        "return played + ':' + video.videoWidth + 'x' + video.videoHeight + (played === true ? '' : ':' + [source.readyState, video.readyState, video.networkState, video.paused, video.error ? video.error.code : 'noerror'].join(','));"
        withArguments:@{ } error:&error];
    PassResult result;
    result.milliseconds = (MonotonicTime::now() - start).milliseconds();
    result.bytes = mediaSourceBytes;
    EXPECT_NULL(error);
    EXPECT_NE([pool _gpuProcessIdentifier], 0);
    if (error)
        SAFE_PRINTF("script failed: %s\n", makeUTF8CString(String { (NSString *)(error.userInfo[@"WKJavaScriptExceptionMessage"] ?: error.localizedDescription) }));

    Digest digest;
    digest.add(@"MediaSourceEnqueue");
    digest.add([played isKindOfClass:NSString.class] ? (NSString *)played : @"");
    lastObservation() = String { [played isKindOfClass:NSString.class] ? (NSString *)played : @"(none)" };
    result.digest = digest.value();
    return result;
}

static String hexString(uint64_t value)
{
    return makeString(WTF::hex(value, 16, WTF::Lowercase));
}

template<typename Pass>
static void runShape(ASCIILiteral name, uint64_t expectedDigest, bool laterPassesMatch, Pass&& pass)
{
    PassResult first = pass(0);
    EXPECT_EQ(first.digest, expectedDigest) << "checksum=" << hexString(first.digest) << " observed=" << lastObservation();

    double milliseconds = first.milliseconds;
    double bytes = first.bytes;
    if (runsBenchmarks()) {
        milliseconds = 0;
        bytes = 0;
        unsigned passes = 0;
        do {
            auto result = pass(passes + 1);
            if (laterPassesMatch)
                EXPECT_EQ(result.digest, first.digest) << "observed=" << lastObservation();
            milliseconds += result.milliseconds;
            bytes += result.bytes;
            ++passes;
        } while (milliseconds < 1000);
    }
    SAFE_PRINTF("%s: %.1f ms %.3f MB/s checksum=%s\n", name, milliseconds, milliseconds ? bytes / (milliseconds * 1000) : 0.0, makeUTF8CString(hexString(first.digest)));
    fflush(stdout);
}

} // namespace GPUProcessCoreBench

using namespace GPUProcessCoreBench;

TEST(GPUProcessBench, GPUProcessLaunch)
{
    runShape("GPUProcessLaunch"_s, recordedChecksums.gpuProcessLaunch, true, [](unsigned) {
        return runLaunchPass();
    });
}

TEST(GPUProcessBench, ConnectionSetup)
{
    ConnectionSetupFixture fixture;
    runShape("ConnectionSetup"_s, recordedChecksums.connectionSetup, true, [&](unsigned) {
        return runConnectionSetupPass(fixture);
    });
}

TEST(GPUProcessBench, MessageSync)
{
    RetainPtr pool = adoptNS([[WKProcessPool alloc] init]);
    RetainPtr configuration = makeConfiguration(pool.get());
    RetainPtr webView = makeWebView(configuration.get(), blankPage);
    runShape("MessageSync"_s, recordedChecksums.messageSync, false, [&](unsigned pass) {
        return runMessageSyncPass(webView.get(), pass);
    });
}

TEST(GPUProcessBench, MessageAsync)
{
    RetainPtr pool = adoptNS([[WKProcessPool alloc] init]);
    RetainPtr configuration = makeConfiguration(pool.get());
    RetainPtr webView = makeWebView(configuration.get(), blankPage);
    runShape("MessageAsync"_s, recordedChecksums.messageAsync, true, [&](unsigned pass) {
        return runMessageAsyncPass(webView.get(), pass);
    });
}

TEST(GPUProcessBench, MediaSourceEnqueue)
{
    runShape("MediaSourceEnqueue"_s, recordedChecksums.mediaSourceEnqueue, true, [](unsigned) {
        return runMediaSourceEnqueuePass();
    });
}

} // namespace TestWebKitAPI

#endif // ENABLE(GPU_PROCESS) && PLATFORM(COCOA)
