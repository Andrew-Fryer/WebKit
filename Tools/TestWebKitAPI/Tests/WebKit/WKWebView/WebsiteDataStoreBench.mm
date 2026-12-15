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

#import "Helpers/PlatformUtilities.h"
#import "Helpers/Test.h"
#import "Helpers/cocoa/HTTPServer.h"
#import "Helpers/cocoa/TestNavigationDelegate.h"
#import "Helpers/cocoa/TestWKWebView.h"
#import <WebKit/WKWebViewPrivate.h>
#import <WebKit/WKWebsiteDataRecordPrivate.h>
#import <WebKit/WKWebsiteDataStorePrivate.h>
#import <WebKit/_WKWebsiteDataSize.h>
#import <WebKit/_WKWebsiteDataStoreConfiguration.h>
#import <cstdio>
#import <cstdlib>
#import <wtf/MonotonicTime.h>
#import <wtf/RetainPtr.h>
#import <wtf/StdLibExtras.h>
#import <wtf/text/MakeString.h>
#import <wtf/text/WTFString.h>

// Measures the UI process's website data store through its public entry points: fetching and removing data records
// (which build and aggregate WebsiteDataRecords from the network process's answers), copying the store's configuration,
// and the isolated site store's eviction as pages visit sites. The records come from cookies for synthetic hosts set
// through the cookie store, and the visits from a local HTTPS proxy, so the inputs are the same on every run.
// Each test runs one pass and prints its checksum; with WEBKIT_RUN_BENCHMARKS=1 it repeats the pass for about a second
// (at least once) and prints the time of the calls under test (setup, such as setting the cookies, is outside it).

namespace TestWebKitAPI {

namespace WebsiteDataStoreBench {

constexpr unsigned originCount = 1000;
constexpr unsigned aggregatedDomainCount = 100;
constexpr unsigned configurationCopyCount = 20000;
constexpr unsigned isolatedSiteLimit = 20;
constexpr unsigned isolatedSiteVisits = 40;

// Each shape's checksum, recorded from the C++ implementation by its first run (the test prints it).
constexpr uint64_t fetchChecksum = 0x678f137e508af801;
constexpr uint64_t removeChecksum = 0x003b7807ae2707d5;
constexpr uint64_t configurationChecksum = 0xefeec4530b4ae65f;
constexpr uint64_t evictionChecksum = 0xaf63c94c8601cc43;
constexpr uint64_t aggregationChecksum = 0x7a53c52c84561da5;

static bool runsBenchmarks()
{
    auto* value = getenv("WEBKIT_RUN_BENCHMARKS");
    return value && *value && std::string(value) != "0";
}

class Checksum {
public:
    void add(uint64_t value) { m_value = (m_value ^ value) * 0x100000001b3ULL; }

    void add(NSString *string)
    {
        for (NSUInteger i = 0; i < string.length; ++i)
            add([string characterAtIndex:i]);
        add(string.length);
    }

    uint64_t value() const { return m_value; }

private:
    uint64_t m_value { 0xcbf29ce484222325ULL };
};

static const char* const suffixes[] = { "com", "org", "co.uk", "net", "github.io", "com.au", "de", "io" };

static NSString *domainName(unsigned index)
{
    return [NSString stringWithFormat:@"site%u.%s", index, suffixes[index % std::size(suffixes)]];
}

// `domains` registrable domains, with the hosts spread over them, so that records merge hosts of one domain.
static RetainPtr<NSArray<NSString *>> hostNames(unsigned count, unsigned domains)
{
    RetainPtr result = adoptNS([[NSMutableArray alloc] initWithCapacity:count]);
    for (unsigned i = 0; i < count; ++i) {
        unsigned domain = i % domains;
        if (domains == count)
            [result addObject:domainName(domain)];
        else
            [result addObject:[NSString stringWithFormat:@"h%u.%@", i / domains, domainName(domain)]];
    }
    return result;
}

static void setCookies(WKWebsiteDataStore *dataStore, NSArray<NSString *> *hosts)
{
    __block unsigned remaining = hosts.count;
    __block bool done = false;
    for (NSString *host in hosts) {
        NSDictionary *properties = @{
            NSHTTPCookieDomain: host,
            NSHTTPCookiePath: @"/",
            NSHTTPCookieName: @"bench",
            NSHTTPCookieValue: @"value",
            NSHTTPCookieSecure: @"TRUE",
            NSHTTPCookieExpires: [NSDate dateWithTimeIntervalSinceNow:3600],
        };
        [dataStore.httpCookieStore setCookie:[NSHTTPCookie cookieWithProperties:properties] completionHandler:^{
            if (!--remaining)
                done = true;
        }];
    }
    if (hosts.count)
        Util::run(&done);
}

static RetainPtr<NSArray<WKWebsiteDataRecord *>> fetchRecords(WKWebsiteDataStore *dataStore, _WKWebsiteDataStoreFetchOptions options)
{
    __block RetainPtr<NSArray<WKWebsiteDataRecord *>> result;
    __block bool done = false;
    [dataStore _fetchDataRecordsOfTypes:[WKWebsiteDataStore allWebsiteDataTypes] withOptions:options completionHandler:^(NSArray<WKWebsiteDataRecord *> *records) {
        result = records;
        done = true;
    }];
    Util::run(&done);
    return result;
}

static void addRecordsToChecksum(Checksum& checksum, NSArray<WKWebsiteDataRecord *> *records)
{
    NSArray *sorted = [records sortedArrayUsingComparator:^NSComparisonResult(WKWebsiteDataRecord *a, WKWebsiteDataRecord *b) {
        return [a.displayName compare:b.displayName];
    }];
    checksum.add(sorted.count);
    for (WKWebsiteDataRecord *record in sorted) {
        checksum.add(record.displayName);
        for (NSString *type in [record.dataTypes.allObjects sortedArrayUsingSelector:@selector(compare:)])
            checksum.add(type);
        _WKWebsiteDataSize *size = record._dataSize;
        checksum.add(size ? size.totalSize + 1 : 0);
    }
}

static RetainPtr<WKWebsiteDataStore> createStore()
{
    return adoptNS([[WKWebsiteDataStore alloc] _initWithConfiguration:adoptNS([[_WKWebsiteDataStoreConfiguration alloc] initNonPersistentConfiguration]).get()]);
}

struct Result {
    double milliseconds { 0 };
    unsigned passes { 0 };
    double bytes { 0 };
    uint64_t checksum { 0 };
};

// Runs `pass` (which returns one pass's checksum and the time of the calls under test, in its out parameter) once, then,
// under WEBKIT_RUN_BENCHMARKS, until a second has passed.
template<typename Pass>
static void run(ASCIILiteral name, uint64_t expectedChecksum, double bytesPerPass, Pass&& pass)
{
    Result result;
    MonotonicTime start = MonotonicTime::now();
    do {
        Seconds elapsed;
        uint64_t checksum = pass(elapsed);
        if (!result.passes)
            result.checksum = checksum;
        else
            EXPECT_EQ(result.checksum, checksum);
        result.milliseconds += elapsed.milliseconds();
        result.bytes += bytesPerPass;
        ++result.passes;
    } while (runsBenchmarks() && MonotonicTime::now() - start < 1_s);

    SAFE_PRINTF("%s: %.1f ms %.1f MB/s checksum=%016llx\n", name, result.milliseconds, result.bytes / (result.milliseconds * 1000), static_cast<unsigned long long>(result.checksum));
    EXPECT_EQ(expectedChecksum, result.checksum);
}

static double byteCount(NSArray<NSString *> *hosts)
{
    double bytes = 0;
    for (NSString *host in hosts)
        bytes += host.length;
    return bytes;
}

} // namespace WebsiteDataStoreBench

using namespace WebsiteDataStoreBench;

TEST(WebsiteDataStoreBench, StartUp) { }

// Fetch of the records for 1,000 origins (one registrable domain each) across all data types.
TEST(WebsiteDataStoreBench, FetchRecords1000Origins)
{
    auto hosts = hostNames(originCount, originCount);
    auto dataStore = createStore();
    setCookies(dataStore.get(), hosts.get());
    run("FetchRecords1000Origins"_s, fetchChecksum, byteCount(hosts.get()), [&](Seconds& elapsed) {
        MonotonicTime start = MonotonicTime::now();
        auto records = fetchRecords(dataStore.get(), 0);
        elapsed = MonotonicTime::now() - start;
        Checksum checksum;
        addRecordsToChecksum(checksum, records.get());
        return checksum.value();
    });
}

// Removal of the data of 1,000 origins by their records, across all data types; each pass sets the cookies again.
TEST(WebsiteDataStoreBench, RemoveByRecords1000Origins)
{
    auto hosts = hostNames(originCount, originCount);
    auto dataStore = createStore();
    run("RemoveByRecords1000Origins"_s, removeChecksum, byteCount(hosts.get()), [&](Seconds& elapsed) {
        setCookies(dataStore.get(), hosts.get());
        auto records = fetchRecords(dataStore.get(), 0);

        __block bool done = false;
        MonotonicTime start = MonotonicTime::now();
        [dataStore removeDataOfTypes:[WKWebsiteDataStore allWebsiteDataTypes] forDataRecords:records.get() completionHandler:^{
            done = true;
        }];
        Util::run(&done);
        elapsed = MonotonicTime::now() - start;

        Checksum checksum;
        checksum.add(records.get().count);
        checksum.add(fetchRecords(dataStore.get(), 0).get().count);
        return checksum.value();
    });
}

// Copy of a store's configuration, set up with every kind of member (strings, URLs, numbers, flags, the directories).
TEST(WebsiteDataStoreBench, ConfigurationCopy)
{
    RetainPtr directory = [NSURL fileURLWithPath:[NSTemporaryDirectory() stringByAppendingPathComponent:[NSUUID UUID].UUIDString] isDirectory:YES];
    RetainPtr configuration = adoptNS([[_WKWebsiteDataStoreConfiguration alloc] initWithDirectory:directory.get()]);
    [configuration setSourceApplicationBundleIdentifier:@"com.apple.WebKit.Bench"];
    [configuration setSourceApplicationSecondaryIdentifier:@"secondary"];
    [configuration setHTTPProxy:[NSURL URLWithString:@"http://127.0.0.1:8080/"]];
    [configuration setHTTPSProxy:[NSURL URLWithString:@"https://127.0.0.1:8443/"]];
    [configuration setPerOriginStorageQuota:123456];
    [configuration setOriginQuotaRatio:@0.25];
    [configuration setTotalQuotaRatio:@0.5];
    [configuration setStandardVolumeCapacity:@1000000000];
    [configuration setVolumeCapacityOverride:@2000000000];
    [configuration setBoundInterfaceIdentifier:@"en0"];
    [configuration setAllowsCellularAccess:NO];
    [configuration setLegacyTLSEnabled:YES];
    [configuration setTestSpeedMultiplier:3];
    [configuration setProxyConfiguration:@{ @"HTTPProxy": @"127.0.0.1", @"HTTPPort": @8080 }];
    [configuration setDataConnectionServiceType:@"background"];
    [configuration setMockPushSubscriptionOriginsForTesting:@[ @"https://a.example", @"https://b.example" ]];
    [configuration setNetworkCacheDirectory:[directory URLByAppendingPathComponent:@"cache"]];
    [configuration setMediaCacheDirectory:[directory URLByAppendingPathComponent:@"media"]];
    [configuration setGeneralStorageDirectory:[directory URLByAppendingPathComponent:@"general"]];
    [configuration setWebPushPartitionString:@"partition"];
    [configuration setPCMMachServiceName:@"org.webkit.pcm"];
    RetainPtr dataStore = adoptNS([[WKWebsiteDataStore alloc] _initWithConfiguration:configuration.get()]);

    run("ConfigurationCopy"_s, configurationChecksum, 0, [&](Seconds& elapsed) {
        Checksum checksum;
        MonotonicTime start = MonotonicTime::now();
        RetainPtr<_WKWebsiteDataStoreConfiguration> copy;
        for (unsigned i = 0; i < configurationCopyCount; ++i)
            copy = dataStore.get()._configuration;
        elapsed = MonotonicTime::now() - start;

        checksum.add(copy.get().persistent);
        checksum.add(copy.get().sourceApplicationBundleIdentifier);
        checksum.add(copy.get().httpProxy.absoluteString);
        checksum.add(copy.get().httpsProxy.absoluteString);
        checksum.add(copy.get().perOriginStorageQuota);
        checksum.add(copy.get().originQuotaRatio.unsignedLongLongValue + copy.get().totalQuotaRatio.unsignedLongLongValue * 3);
        checksum.add(copy.get().standardVolumeCapacity.unsignedLongLongValue);
        checksum.add(copy.get().boundInterfaceIdentifier);
        checksum.add(copy.get().allowsCellularAccess);
        checksum.add(copy.get().legacyTLSEnabled);
        checksum.add(copy.get().testSpeedMultiplier);
        checksum.add(copy.get().mockPushSubscriptionOriginsForTesting.count);
        checksum.add(copy.get().networkCacheDirectory.lastPathComponent);
        checksum.add(copy.get().generalStorageDirectory.lastPathComponent);
        checksum.add(copy.get().webPushPartitionString);
        return checksum.value();
    });
}

// The isolated site store over a full table: a limit of 20 sites, and 40 top-level visits of distinct sites, so that
// each visit past the 20th evicts one. The pass's checksum covers how many of the sites are in the store afterwards
// (which sites survive among equals is random).
TEST(WebsiteDataStoreBench, IsolatedSiteEviction)
{
    HTTPServer server({ { "/"_s, { "<body>site</body>"_s } } }, HTTPServer::Protocol::HttpsProxy);
    RetainPtr navigationDelegate = adoptNS([TestNavigationDelegate new]);
    [navigationDelegate allowAnyTLSCertificate];
    RetainPtr webView = adoptNS([[TestWKWebView alloc] initWithFrame:NSMakeRect(0, 0, 400, 300) configuration:server.httpsProxyConfiguration()]);
    [webView setNavigationDelegate:navigationDelegate.get()];
    WKWebsiteDataStore *dataStore = [webView configuration].websiteDataStore;
    [dataStore _setMaximumIsolatedSiteCountForTesting:isolatedSiteLimit];

    unsigned pass = 0;
    run("IsolatedSiteEviction"_s, evictionChecksum, 0, [&](Seconds& elapsed) {
        NSMutableArray<NSURL *> *urls = [NSMutableArray array];
        for (unsigned i = 0; i < isolatedSiteVisits; ++i)
            [urls addObject:[NSURL URLWithString:[NSString stringWithFormat:@"https://pass%upage%u.example/", pass, i]]];
        ++pass;

        MonotonicTime start = MonotonicTime::now();
        for (NSURL *url in urls) {
            [webView loadRequest:[NSURLRequest requestWithURL:url]];
            [navigationDelegate waitForDidFinishNavigation];
        }
        [webView objectByEvaluatingJavaScript:@"true"];
        elapsed = MonotonicTime::now() - start;

        unsigned present = 0;
        for (NSURL *url in urls) {
            if ([dataStore _isolatedSiteSignalsForTesting:url])
                ++present;
        }
        Checksum checksum;
        checksum.add(present);
        return checksum.value();
    });
}

// Aggregation of 1,000 hosts into the records of 100 registrable domains (display names, merged hosts), with the sizes
// computed.
TEST(WebsiteDataStoreBench, RecordAggregation)
{
    auto hosts = hostNames(originCount, aggregatedDomainCount);
    auto dataStore = createStore();
    setCookies(dataStore.get(), hosts.get());
    run("RecordAggregation"_s, aggregationChecksum, byteCount(hosts.get()), [&](Seconds& elapsed) {
        MonotonicTime start = MonotonicTime::now();
        auto records = fetchRecords(dataStore.get(), _WKWebsiteDataStoreFetchOptionComputeSizes);
        elapsed = MonotonicTime::now() - start;
        Checksum checksum;
        addRecordsToChecksum(checksum, records.get());
        return checksum.value();
    });
}

} // namespace TestWebKitAPI
