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

#include "config.h"

#if WK_HAVE_C_SPI

#include "Helpers/PlatformUtilities.h"
#include "Helpers/PlatformWebView.h"
#include <cstdio>
#include <cstdlib>
#include <wtf/MonotonicTime.h>
#include <wtf/text/MakeString.h>
#include <wtf/text/StringToIntegerConversion.h>
#include <wtf/text/WTFString.h>

// Times IndexedDB's client through a page in a WKPage, one test per workload, and checks each workload's checksum
// (an FNV-1a digest of every result, key, error and event the page observes) against recorded checksums.
// With WEBKIT_RUN_BENCHMARKS=1 a test repeats its workload for at least a second and three passes, and prints
//     <Workload>: <ms> ms <n> MB/s checksum=<digest>
// where <ms> is the timed total over the passes and <n> the megabytes of keys and values its requests carried.

namespace TestWebKitAPI {

namespace IDBClientBench {

// Expected checksums.
namespace ExpectedChecksum {
constexpr uint32_t objectStorePut = 0x8c7ca59d;
constexpr uint32_t objectStoreGet = 0x614b3519;
constexpr uint32_t objectStoreCursor = 0x9014d315;
constexpr uint32_t objectStoreCursorContinue = 0xb704da25;
constexpr uint32_t indexGet = 0x6945b6cb;
constexpr uint32_t indexCursorContinue = 0x604a0081;
constexpr uint32_t objectStoreCount = 0x589c3f05;
constexpr uint32_t manySmallTransactions = 0x606e40cb;
constexpr uint32_t openUpgradeClose = 0x51156bb6;
constexpr uint32_t keyCompareDeep = 0x777d4805;
constexpr uint32_t errorPath = 0x3fdc3c75;
}

// The page. runWorkload(name) runs one pass of a workload and returns "<ms> <bytes> <digest>" as a string.
static constexpr ASCIILiteral pageScript = R"JS(
const itemCount = 5000;

let digest = 0x811c9dc5;
function mix(value)
{
    digest = Math.imul(digest ^ (value & 0xffffffff), 0x01000193) >>> 0;
}
function mixString(string)
{
    mix(string.length);
    for (let i = 0; i < string.length; ++i)
        mix(string.charCodeAt(i));
}
function mixValue(value)
{
    if (typeof value == "number")
        mix(value);
    else if (typeof value == "string")
        mixString(value);
    else if (value === undefined)
        mix(0x75);
    else if (value === null)
        mix(0x6e);
    else if (Array.isArray(value)) {
        mix(value.length);
        for (const element of value)
            mixValue(element);
    } else {
        for (const name of Object.keys(value).sort()) {
            mixString(name);
            mixValue(value[name]);
        }
    }
}
function fail(message)
{
    throw new Error(message);
}
function padded(i, width)
{
    return ("0000000000" + i).slice(-width);
}

function deleteDatabase(name)
{
    return new Promise((resolve, reject) => {
        const request = indexedDB.deleteDatabase(name);
        request.onsuccess = () => resolve();
        request.onerror = () => reject(request.error);
        // A blocked event may fire while the previous pass's closed connection is still being torn down; the delete then
        // completes once it is, so wait for onsuccess.
    });
}

// Opens the database at a version, runs setup(db, transaction) in its upgrade, and resolves with the connection.
function openDatabase(name, version, setup)
{
    return new Promise((resolve, reject) => {
        const request = indexedDB.open(name, version);
        request.onupgradeneeded = event => setup(request.result, request.transaction);
        request.onsuccess = () => resolve(request.result);
        request.onerror = () => reject(request.error);
    });
}

function filled(name, setup)
{
    return deleteDatabase(name).then(() => openDatabase(name, 1, setup));
}

// Pipelined requests: issues count requests with issue(i) -> request, hands each result to check(i, result),
// and resolves when the last has answered.
function pipeline(count, issue, check)
{
    return new Promise((resolve, reject) => {
        let answered = 0;
        for (let i = 0; i < count; ++i) {
            const request = issue(i);
            request.onsuccess = () => {
                check(i, request.result);
                if (++answered == count)
                    resolve();
            };
            request.onerror = () => reject(request.error);
        }
    });
}

function transactionDone(transaction)
{
    return new Promise((resolve, reject) => {
        transaction.oncomplete = () => resolve();
        transaction.onabort = () => reject(transaction.error || new Error("aborted"));
    });
}

function value(i)
{
    return "value_" + padded(i, 7) + "_abcdefghijklmnopqrstuvwxyz";
}
function stringKey(i)
{
    return "foo_key_" + padded(i, 7);
}

const workloads = {
    async ObjectStorePut() {
        const db = await filled("ObjectStorePut", db => db.createObjectStore("store"));
        const start = performance.now();
        const transaction = db.transaction("store", "readwrite");
        const store = transaction.objectStore("store");
        const done = transactionDone(transaction);
        await pipeline(itemCount, i => store.put({ id: i, text: value(i), list: [i, i + 1] }, i), (i, key) => {
            if (key !== i)
                fail("put " + i + " gave " + key);
            mix(key);
        });
        await done;
        const ms = performance.now() - start;
        db.close();
        return { ms, bytes: itemCount * 48 };
    },

    async ObjectStoreGet() {
        const db = await filled("ObjectStoreGet", (db, transaction) => {
            const store = db.createObjectStore("store");
            for (let i = 0; i < itemCount; ++i)
                store.put(value(i), i);
        });
        const start = performance.now();
        const store = db.transaction("store").objectStore("store");
        await pipeline(itemCount, i => store.get(i), (i, result) => {
            if (result !== value(i))
                fail("get " + i + " gave " + result);
            mixString(result);
        });
        const ms = performance.now() - start;
        db.close();
        return { ms, bytes: itemCount * 40 };
    },

    async ObjectStoreCursor() {
        const db = await filled("ObjectStoreCursor", (db, transaction) => {
            const store = db.createObjectStore("store");
            for (let i = 0; i < itemCount; ++i)
                store.put("bar_" + value(i), stringKey(i));
        });
        const start = performance.now();
        let seen = 0;
        await new Promise((resolve, reject) => {
            const request = db.transaction("store").objectStore("store").openCursor();
            request.onsuccess = () => {
                const cursor = request.result;
                if (!cursor)
                    return resolve();
                if (cursor.key !== stringKey(seen) || cursor.value !== "bar_" + value(seen))
                    fail("cursor " + seen + " at " + cursor.key);
                mixString(cursor.key);
                mixString(cursor.value);
                ++seen;
                cursor.continue();
            };
            request.onerror = () => reject(request.error);
        });
        const ms = performance.now() - start;
        if (seen != itemCount)
            fail("cursor saw " + seen);
        db.close();
        return { ms, bytes: itemCount * 80 };
    },

    async ObjectStoreCursorContinue() {
        const db = await filled("ObjectStoreCursorContinue", (db, transaction) => {
            const store = db.createObjectStore("store");
            for (let i = 0; i < itemCount; ++i)
                store.put("value" + i, i);
        });
        const start = performance.now();
        let seen = 0;
        // Every key, then every other key by continue(key), which skips the records between.
        await new Promise((resolve, reject) => {
            const request = db.transaction("store").objectStore("store").openCursor();
            request.onsuccess = () => {
                const cursor = request.result;
                if (!cursor)
                    return resolve();
                if (cursor.key !== seen)
                    fail("continue " + seen + " at " + cursor.key);
                mix(cursor.key);
                ++seen;
                cursor.continue();
            };
            request.onerror = () => reject(request.error);
        });
        let skipped = 0;
        await new Promise((resolve, reject) => {
            const request = db.transaction("store").objectStore("store").openKeyCursor();
            request.onsuccess = () => {
                const cursor = request.result;
                if (!cursor)
                    return resolve();
                mix(cursor.key);
                ++skipped;
                cursor.continue(cursor.key + 2);
            };
            request.onerror = () => reject(request.error);
        });
        const ms = performance.now() - start;
        if (seen != itemCount || skipped != itemCount / 2)
            fail("continue saw " + seen + " and " + skipped);
        db.close();
        return { ms, bytes: (itemCount + skipped) * 8 };
    },

    async IndexGet() {
        const db = await filled("IndexGet", (db, transaction) => {
            const store = db.createObjectStore("store");
            store.createIndex("index", "indexKey");
            for (let i = 0; i < itemCount; ++i)
                store.put({ test: "yo", indexKey: "index" + i }, i);
        });
        const start = performance.now();
        const index = db.transaction("store").objectStore("store").index("index");
        await pipeline(itemCount, i => index.get("index" + i), (i, result) => {
            if (result.test !== "yo" || result.indexKey !== "index" + i)
                fail("index get " + i);
            mixValue(result);
        });
        const ms = performance.now() - start;
        db.close();
        return { ms, bytes: itemCount * 24 };
    },

    async IndexCursorContinue() {
        const db = await filled("IndexCursorContinue", (db, transaction) => {
            const store = db.createObjectStore("store");
            store.createIndex("index", "indexKey");
            for (let i = 0; i < itemCount; ++i)
                store.put({ value: "value", indexKey: "index" + padded(i, 7) }, i);
        });
        const start = performance.now();
        let seen = 0;
        await new Promise((resolve, reject) => {
            const request = db.transaction("store").objectStore("store").index("index").openCursor();
            request.onsuccess = () => {
                const cursor = request.result;
                if (!cursor)
                    return resolve();
                if (cursor.key !== "index" + padded(seen, 7) || cursor.primaryKey !== seen)
                    fail("index cursor " + seen + " at " + cursor.key);
                mixString(cursor.key);
                mix(cursor.primaryKey);
                mixValue(cursor.value);
                ++seen;
                cursor.continue();
            };
            request.onerror = () => reject(request.error);
        });
        const ms = performance.now() - start;
        if (seen != itemCount)
            fail("index cursor saw " + seen);
        db.close();
        return { ms, bytes: itemCount * 32 };
    },

    async ObjectStoreCount() {
        const db = await filled("ObjectStoreCount", (db, transaction) => {
            const store = db.createObjectStore("store");
            for (let i = 0; i < itemCount; ++i)
                store.put("value" + i, i);
        });
        const requests = 400;
        const start = performance.now();
        const store = db.transaction("store").objectStore("store");
        await pipeline(requests, i => i % 4 ? store.count(IDBKeyRange.bound(i, i + 100)) : store.count(), (i, result) => {
            const expected = i % 4 ? Math.min(i + 100, itemCount - 1) - i + 1 : itemCount;
            if (result !== expected)
                fail("count " + i + " gave " + result);
            mix(result);
        });
        const ms = performance.now() - start;
        db.close();
        return { ms, bytes: requests };
    },

    async ManySmallTransactions() {
        const db = await filled("ManySmallTransactions", db => db.createObjectStore("store"));
        const transactions = 500;
        const start = performance.now();
        for (let i = 0; i < transactions; ++i) {
            const transaction = db.transaction("store", i % 5 ? "readwrite" : "readonly");
            const store = transaction.objectStore("store");
            const done = transactionDone(transaction);
            if (i % 5)
                store.put(i, "key" + i);
            else
                store.get("key" + (i - 1)).onsuccess = event => mixValue(event.target.result);
            await done;
            mix(i);
        }
        const ms = performance.now() - start;
        db.close();
        return { ms, bytes: transactions * 8 };
    },

    async OpenUpgradeClose() {
        const name = "OpenUpgradeClose";
        await deleteDatabase(name);
        const versions = 60;
        const start = performance.now();
        for (let version = 1; version <= versions; ++version) {
            const db = await openDatabase(name, version, (db, transaction) => {
                mix(db.version);
                const store = db.createObjectStore("store" + version, { keyPath: "id" });
                store.createIndex("byName", "name");
                store.put({ id: version, name: "name" + version });
                if (version > 3)
                    db.deleteObjectStore("store" + (version - 3));
            });
            mix(db.version);
            for (const storeName of Array.from(db.objectStoreNames))
                mixString(storeName);
            db.close();
        }
        const ms = performance.now() - start;
        await deleteDatabase(name);
        return { ms, bytes: versions * 16 };
    },

    async KeyCompareDeep() {
        const depth = 40;
        const keys = [];
        for (let i = 0; i < 8; ++i) {
            let key = [i, "leaf", new Date(1e12 + i), new Uint8Array([i, 2, 3]).buffer];
            for (let level = 0; level < depth; ++level)
                key = [level, key, "pad"];
            keys.push(key);
        }
        const comparisons = 2000;
        const start = performance.now();
        for (let i = 0; i < comparisons; ++i)
            mix(indexedDB.cmp(keys[i % 8], keys[(i * 3) % 8]));
        const ms = performance.now() - start;
        return { ms, bytes: comparisons };
    },

    async ErrorPath() {
        const db = await filled("ErrorPath", (db, transaction) => {
            db.createObjectStore("store");
            db.createObjectStore("keyed", { keyPath: "id" });
            transaction.objectStore("store").put("existing", 1);
        });
        const attempts = 2000;
        const start = performance.now();
        const transaction = db.transaction(["store", "keyed"], "readwrite");
        const store = transaction.objectStore("store");
        const keyed = transaction.objectStore("keyed");
        const done = transactionDone(transaction);
        for (let i = 0; i < attempts; ++i) {
            try {
                switch (i % 4) {
                case 0: store.put("value", { invalid: i }); break;
                case 1: store.get(undefined); break;
                case 2: keyed.put({ id: i }, i); break;
                case 3: store.put("value"); break;
                }
                fail("no exception for " + i);
            } catch (error) {
                mixString(error.name);
            }
        }
        // Requests that fail with an error event the page handles, so the transaction goes on.
        await new Promise(resolve => {
            let answered = 0;
            for (let i = 0; i < attempts / 4; ++i) {
                const request = store.add("again", 1);
                request.onsuccess = () => fail("add of an existing key succeeded");
                request.onerror = event => {
                    mixString(request.error.name);
                    event.preventDefault();
                    if (++answered == attempts / 4)
                        resolve();
                };
            }
        });
        transaction.commit();
        await done;
        const ms = performance.now() - start;
        db.close();
        return { ms, bytes: attempts };
    },
};

async function runWorkload(name)
{
    digest = 0x811c9dc5;
    const result = await workloads[name]();
    return result.ms.toFixed(3) + " " + result.bytes + " " + digest.toString(16);
}
)JS"_s;

struct Result {
    double milliseconds { 0 };
    uint64_t bytes { 0 };
    uint32_t checksum { 0 };
    bool valid { false };
};

class Page {
public:
    Page()
        : m_context(adoptWK(WKContextCreateWithConfiguration(nullptr)))
        , m_webView(makeUnique<PlatformWebView>(m_context.get()))
    {
        WKPageNavigationClientV0 client;
        zeroBytes(client);
        client.base.version = 0;
        client.base.clientInfo = this;
        client.didFinishNavigation = didFinishNavigation;
        WKPageSetPageNavigationClient(m_webView->page(), &client.base);

        // A base URL with a real origin gives the page an IndexedDB; the page is loaded from memory.
        auto html = makeString("<!DOCTYPE html><script>"_s, pageScript, "</script>"_s);
        WKPageLoadHTMLString(m_webView->page(), Util::toWK(html).get(), adoptWK(WKURLCreateWithUTF8CString("http://localhost/")).get());
        Util::run(&m_loaded);
    }

    Result run(ASCIILiteral workload)
    {
        m_finished = false;
        m_output = { };
        auto script = Util::toWK(makeString("return await runWorkload(\""_s, workload, "\");"_s));
        auto arguments = adoptWK(WKDictionaryCreate(nullptr, nullptr, 0));
        WKPageCallAsyncJavaScript(m_webView->page(), script.get(), arguments.get(), nullptr, this, didRun);
        Util::run(&m_finished);
        return m_output;
    }

private:
    static void didFinishNavigation(WKPageRef, WKNavigationRef, WKTypeRef, const void* clientInfo)
    {
        static_cast<Page*>(const_cast<void*>(clientInfo))->m_loaded = true;
    }

    static void didRun(WKTypeRef value, WKErrorRef error, void* context)
    {
        auto& page = *static_cast<Page*>(context);
        page.m_finished = true;
        if (error || !value || WKGetTypeID(value) != WKStringGetTypeID()) {
            ADD_FAILURE() << "the page failed";
            return;
        }
        // "<ms> <bytes> <digest in hex>"
        auto fields = String::fromUTF8(Util::toSTD(static_cast<WKStringRef>(value)).c_str()).split(' ');
        if (fields.size() != 3)
            return;
        page.m_output.milliseconds = fields[0].toDouble();
        page.m_output.bytes = parseInteger<uint64_t>(fields[1]).value_or(0);
        page.m_output.checksum = parseInteger<uint32_t>(fields[2], 16).value_or(0);
        page.m_output.valid = true;
    }

    WKRetainPtr<WKContextRef> m_context;
    std::unique_ptr<PlatformWebView> m_webView;
    bool m_loaded { false };
    bool m_finished { false };
    Result m_output;
};

static bool runsBenchmarks()
{
    auto* value = getenv("WEBKIT_RUN_BENCHMARKS");
    return value && *value && std::string(value) != "0";
}

static void runWorkload(ASCIILiteral workload, uint32_t expectedChecksum)
{
    Page page;

    auto first = page.run(workload);
    ASSERT_TRUE(first.valid) << workload.characters();
    EXPECT_EQ(expectedChecksum, first.checksum) << workload.characters() << ": checksum=" << std::hex << first.checksum;
    if (!runsBenchmarks())
        return;

    double totalMilliseconds = first.milliseconds;
    uint64_t totalBytes = first.bytes;
    MonotonicTime start = MonotonicTime::now();
    unsigned passes = 1;
    while (passes < 3 || (MonotonicTime::now() - start).seconds() < 1) {
        auto result = page.run(workload);
        ASSERT_TRUE(result.valid) << workload.characters();
        EXPECT_EQ(first.checksum, result.checksum) << workload.characters() << ": pass " << passes;
        totalMilliseconds += result.milliseconds;
        totalBytes += result.bytes;
        ++passes;
    }
    SAFE_PRINTF("%s: %.3f ms %.3f MB/s checksum=%08x\n", workload, totalMilliseconds, totalBytes / 1e6 / (totalMilliseconds / 1000), first.checksum);
}

} // namespace IDBClientBench

TEST(IDBClientBench, ObjectStorePut) { IDBClientBench::runWorkload("ObjectStorePut"_s, IDBClientBench::ExpectedChecksum::objectStorePut); }
TEST(IDBClientBench, ObjectStoreGet) { IDBClientBench::runWorkload("ObjectStoreGet"_s, IDBClientBench::ExpectedChecksum::objectStoreGet); }
TEST(IDBClientBench, ObjectStoreCursor) { IDBClientBench::runWorkload("ObjectStoreCursor"_s, IDBClientBench::ExpectedChecksum::objectStoreCursor); }
TEST(IDBClientBench, ObjectStoreCursorContinue) { IDBClientBench::runWorkload("ObjectStoreCursorContinue"_s, IDBClientBench::ExpectedChecksum::objectStoreCursorContinue); }
TEST(IDBClientBench, IndexGet) { IDBClientBench::runWorkload("IndexGet"_s, IDBClientBench::ExpectedChecksum::indexGet); }
TEST(IDBClientBench, IndexCursorContinue) { IDBClientBench::runWorkload("IndexCursorContinue"_s, IDBClientBench::ExpectedChecksum::indexCursorContinue); }
TEST(IDBClientBench, ObjectStoreCount) { IDBClientBench::runWorkload("ObjectStoreCount"_s, IDBClientBench::ExpectedChecksum::objectStoreCount); }
TEST(IDBClientBench, ManySmallTransactions) { IDBClientBench::runWorkload("ManySmallTransactions"_s, IDBClientBench::ExpectedChecksum::manySmallTransactions); }
TEST(IDBClientBench, OpenUpgradeClose) { IDBClientBench::runWorkload("OpenUpgradeClose"_s, IDBClientBench::ExpectedChecksum::openUpgradeClose); }
TEST(IDBClientBench, KeyCompareDeep) { IDBClientBench::runWorkload("KeyCompareDeep"_s, IDBClientBench::ExpectedChecksum::keyCompareDeep); }
TEST(IDBClientBench, ErrorPath) { IDBClientBench::runWorkload("ErrorPath"_s, IDBClientBench::ExpectedChecksum::errorPath); }

} // namespace TestWebKitAPI

#endif // WK_HAVE_C_SPI
