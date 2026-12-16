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

#include "Helpers/Test.h"
#include <WebCore/MIMETypeRegistry.h>
#include <WebCore/PageIdentifier.h>
#include <WebCore/PlatformMediaSessionManager.h>
#include <WebCore/ResourceResponseBase.h>
#include <WebKit/WKArray.h>
#include <WebKit/WKContext.h>
#include <WebKit/WKContextDownloadClient.h>
#include <WebKit/WKContextPrivate.h>
#include <WebKit/WKMutableArray.h>
#include <WebKit/WKNotificationManager.h>
#include <WebKit/WKNotificationProvider.h>
#include <WebKit/WKNumber.h>
#include <WebKit/WKPreferencesRef.h>
#include <WebKit/WKPreferencesRefPrivate.h>
#include <WebKit/WKRetainPtr.h>
#include <WebKit/WKSecurityOriginRef.h>
#include <WebKit/WKString.h>
#include <WebKit/WKUserContentControllerRef.h>
#include <WebKit/WKUserScriptRef.h>
#include <WebKit/WKWebsiteDataStoreConfigurationRef.h>
#include <WebKit/WKWebsiteDataStoreRef.h>
#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <span>
#include <string_view>
#include <wtf/HashMap.h>
#include <wtf/HashSet.h>
#include <wtf/MonotonicTime.h>
#include <wtf/StdLibExtras.h>
#include <wtf/URL.h>
#include <wtf/Vector.h>
#include <wtf/text/ASCIILiteral.h>
#include <wtf/text/MakeString.h>
#include <wtf/text/StringBuilder.h>
#include <wtf/text/StringHash.h>
#include <wtf/text/StringView.h>
#include <wtf/text/WTFString.h>

#if ENABLE(GAMEPAD)
#include <WebCore/GamepadProvider.h>
#endif

#if PLATFORM(GTK)
#include <gio/gio.h>
#include <glib.h>
#include <webkit/webkit.h>
#include <wtf/glib/GLibExtras.h>
#include <wtf/glib/GRefPtr.h>
#endif

// In-tree speed and checksum benchmark for UIProcess launcher and host service
// controllers. Each TEST runs one deterministic pass by default and checks its
// FNV-1a checksum against the recorded value (0 means unpinned until the first
// baseline run). With WEBKIT_RUN_BENCHMARKS=1, each shape repeats for at least
// 1.0 s and prints:
//     <Shape>: <ms> ms <n> MB/s checksum=<hex>

namespace TestWebKitAPI {

namespace UIProcessServicesBench {

// Recorded per-shape FNV-1a checksums on GTK Linux (x86_64 Release).
static constexpr uint64_t expectedBubblewrapSandboxArgsChecksum = 0x713765bae759a9baull;
static constexpr uint64_t expectedDownloadFilenameAndProxyMapChecksum = 0x618b4c6110df442full;
static constexpr uint64_t expectedUserContentControllerLifecycleChecksum = 0xf9934ce4ee9976acull;
static constexpr uint64_t expectedNotificationManagerAndServiceChecksum = 0x7b11ec7102096758ull;
static constexpr uint64_t expectedMediaSessionManagerRoutingChecksum = 0x9ec4ae9e026b7999ull;
static constexpr uint64_t expectedGamepadProviderSnapshotChecksum = 0x8ba3ff8c7771012eull;
static constexpr uint64_t expectedNetworkProcessProxyDispatchChecksum = 0x7c2ddbc0418536b4ull;

struct BenchResult {
    uint64_t checksum;
    uint64_t bytes;
};

class Digest {
public:
    void add(uint64_t value)
    {
        m_hash ^= value;
        m_hash *= 0x100000001b3ull;
        m_hash ^= m_hash >> 29;
    }

    void addBytes(std::span<const uint8_t> bytes)
    {
        add(static_cast<uint64_t>(bytes.size()));
        for (; bytes.size() >= 8; bytes = bytes.subspan(8)) {
            uint64_t word = 0;
            memcpySpan(asMutableByteSpan(word), bytes.first(8));
            m_hash ^= word;
            m_hash *= 0x100000001b3ull;
            m_hash ^= m_hash >> 29;
        }
        for (auto byte : bytes) {
            m_hash ^= byte;
            m_hash *= 0x100000001b3ull;
        }
    }

    void addString(const WTF::String& string)
    {
        add(static_cast<uint64_t>(string.length()));
        if (string.isEmpty())
            return;
        if (string.is8Bit()) {
            addBytes(byteCast<uint8_t>(string.span8()));
            return;
        }
        for (auto codeUnit : string.span16())
            add(static_cast<uint64_t>(codeUnit));
    }

    void addCString(const char* cstr)
    {
        if (!cstr) {
            add(0xdeadbeefull);
            return;
        }
        addBytes(byteCast<uint8_t>(std::span<const char> { cstr, strlen(cstr) }));
    }

    uint64_t value() const { return m_hash; }

private:
    uint64_t m_hash { 0xcbf29ce484222325ull };
};

// 1. BubblewrapSandboxArgs
static BenchResult runBubblewrapSandboxArgs(unsigned iterations)
{
    Digest digest;
    uint64_t bytes = 0;

#if PLATFORM(GTK)
    GRefPtr<WebKitWebContext> webContext = adoptGRef(webkit_web_context_new());

    static constexpr std::array<const char*, 6> existingSandboxPaths {
        "/tmp",
        "/var/tmp",
        "/etc/fonts",
        "/usr/share/fonts",
        "/usr/share",
        "/var/cache",
    };

    static constexpr std::array<const char*, 12> sandboxPaths {
        "/tmp/wk-bench-ro-0",
        "/tmp/wk-bench-rw-1",
        "/var/cache/fontconfig",
        "/usr/share/fonts",
        "/etc/fonts",
        "/app/share/data",
        "/app2/custom",
        "/usr/local/share",
        "/run/user/1000/pulse",
        "/home/bench/.config/gtk-4.0",
        "/var/tmp/wk-cache",
        "/opt/webkit-ext",
    };

    static constexpr std::array<WTF::ASCIILiteral, 6> dbusAddresses {
        "unix:path=/run/user/1000/bus,guid=0123456789abcdef"_s,
        "unix:path=/tmp/dbus-session/socket"_s,
        "unix:abstract=/tmp/dbus-abstract"_s,
        "tcp:host=127.0.0.1,port=4242"_s,
        "unix:path=/var/run/dbus/system_bus_socket,guid=fedcba"_s,
        ""_s,
    };

    static constexpr std::array<WTF::ASCIILiteral, 6> displayStrings {
        ":0"_s,
        ":10.0"_s,
        ":"_s,
        "remote:0.0"_s,
        ":invalid"_s,
        ""_s,
    };

    static constexpr std::array<int, 7> seccompErrnos {
        -EDOM, -EFAULT, -ECANCELED, -ENOMEM, -EPERM, -EACCES, -EINVAL,
    };

    for (unsigned i = 0; i < iterations; ++i) {
        const char* existingPath = existingSandboxPaths[i % existingSandboxPaths.size()];
        const char* path = sandboxPaths[i % sandboxPaths.size()];
        gboolean readOnly = (i & 1) ? TRUE : FALSE;
        webkit_web_context_add_path_to_sandbox(webContext.get(), existingPath, readOnly);
        digest.addCString(existingPath);
        digest.add(static_cast<uint64_t>(readOnly));
        bytes += strlen(existingPath) + 8;

        // Exercise GLib GFile parent extraction for DBus socket directories.
        auto addr = dbusAddresses[i % dbusAddresses.size()];
        WTF::StringView sv(addr);
        if (sv.startsWith("unix:"_s)) {
            auto pos = sv.find("path="_s);
            if (pos != WTF::notFound) {
                pos += 5;
                auto end = sv.find(',', pos);
                auto sockPath = end == WTF::notFound ? sv.substring(pos) : sv.substring(pos, end - pos);
                auto utf8 = WTF::makeUTF8CString(sockPath);
                GRefPtr<GFile> file = gFileNewForPath(utf8);
                GRefPtr<GFile> parent = adoptGRef(g_file_get_parent(file.get()));
                digest.addCString(parent ? g_file_peek_path(parent.get()) : nullptr);
            } else
                digest.add(0);
        } else
            digest.add(0);
        bytes += addr.length();

        // X11 display local-socket check.
        auto display = displayStrings[i % displayStrings.size()];
        bool localX11 = display.length() >= 2 && display[0] == ':' && isASCIIDigit(display[1]);
        digest.add(localX11 ? 1 : 0);
        bytes += display.length();

        // Flatpak path prefix check (/app, /usr).
        WTF::StringView pathView(std::span<const char> { path, strlen(path) });
        bool canExpose = !pathView.startsWith("/app"_s) && !pathView.startsWith("/usr"_s);
        digest.add(canExpose ? 1 : 0);

        // Seccomp errno string lookup.
        int negErr = seccompErrnos[i % seccompErrnos.size()];
        const char* errMsg = g_strerror(-negErr);
        digest.addCString(errMsg);
        bytes += errMsg ? strlen(errMsg) : 0;
    }
#else
    for (unsigned i = 0; i < iterations; ++i) {
        digest.add(i);
        bytes += 8;
    }
#endif

    return { digest.value(), bytes };
}

// 2. DownloadFilenameAndProxyMap
static BenchResult runDownloadFilenameAndProxyMap(unsigned iterations)
{
    Digest digest;
    uint64_t bytes = 0;

    WKRetainPtr<WKContextRef> context = adoptWK(WKContextCreate());
    WKContextDownloadClientV1 client { };
    client.base.version = 1;
    WKContextSetDownloadClient(context.get(), &client.base);

    struct DownloadCase {
        WTF::ASCIILiteral suggested;
        WTF::ASCIILiteral mimeType;
        WTF::ASCIILiteral url;
    };

    static constexpr std::array<DownloadCase, 8> cases { {
        { "report.pdf"_s, "application/pdf"_s, "https://example.org/files/report.pdf"_s },
        { "archive"_s, "application/zip"_s, "https://example.org/dl/archive"_s },
        { "../../etc/passwd"_s, "text/plain"_s, "https://example.org/bad/path"_s },
        { "photo.jpeg"_s, "image/png"_s, "https://example.org/img/photo.jpeg"_s },
        { ""_s, "text/html"_s, "https://example.org/docs/index.html"_s },
        { "script.js"_s, "application/javascript"_s, "https://cdn.example.org/app.js"_s },
        { "data:file?name=1"_s, "application/json"_s, "https://api.example.org/v1/export"_s },
        { "video.mp4"_s, "video/mp4"_s, "https://media.example.org/clip.mp4"_s },
    } };

    for (unsigned i = 0; i < iterations; ++i) {
        const auto& c = cases[i % cases.size()];
        WTF::String suggested(c.suggested);
        WTF::String mime(c.mimeType);

        WTF::String sanitized = WebCore::ResourceResponseBase::sanitizeSuggestedFilename(suggested);
        digest.addString(sanitized);
        bytes += sanitized.length() + mime.length();

        auto preferredExt = WebCore::MIMETypeRegistry::preferredExtensionForMIMEType(mime);
        digest.addString(preferredExt);
        bytes += preferredExt.length();

        auto extensions = WebCore::MIMETypeRegistry::extensionsForMIMEType(mime);
        digest.add(static_cast<uint64_t>(extensions.size()));
        for (const auto& ext : extensions) {
            digest.addString(ext);
            bytes += ext.length();
        }

        if (!preferredExt.isEmpty()) {
            auto roundTripMime = WebCore::MIMETypeRegistry::mimeTypeForExtension(preferredExt);
            digest.addString(roundTripMime);
            bytes += roundTripMime.length();
        }

        // Redirect chain deduplication matching DownloadProxy::didStart / willSendRequest.
        WTF::Vector<WTF::URL> redirectChain;
        unsigned chainLen = 1 + (i % 6);
        for (unsigned r = 0; r < chainLen; ++r) {
            WTF::URL hop(makeString("https://example.org/r/"_s, (r == 2 && (i & 1)) ? 1u : r));
            if (redirectChain.isEmpty() || redirectChain.last() != hop)
                redirectChain.append(WTF::move(hop));
        }
        digest.add(static_cast<uint64_t>(redirectChain.size()));
        bytes += redirectChain.size() * 32;
    }

    WKContextSetDownloadClient(context.get(), nullptr);
    return { digest.value(), bytes };
}

// 3. UserContentControllerLifecycle
static void noopScriptMessageHandler(WKScriptMessageRef, WKCompletionListenerRef, const void*)
{
}

static BenchResult runUserContentControllerLifecycle(unsigned iterations)
{
    Digest digest;
    uint64_t bytes = 0;

    static constexpr std::array<const char*, 4> scriptSources {
        "window.__wkBench = 1; document.documentElement.dataset.bench = 'a';",
        "window.__wkBench = 2; console.debug('bench-repeated-source');",
        "window.__wkBench = 3; (() => { return 42; })();",
        "window.__wkBench = 4; document.title = document.title;",
    };

#if PLATFORM(GTK)
    static constexpr std::array<const char*, 4> worldNames {
        "world-alpha",
        "world-beta",
        "world-gamma",
        "world-delta",
    };
#endif

    for (unsigned i = 0; i < iterations; ++i) {
        // C API path exercising WebUserContentControllerProxy and WebScriptMessageHandler.
        WKRetainPtr<WKUserContentControllerRef> controller = adoptWK(WKUserContentControllerCreate());
        for (unsigned s = 0; s < 8; ++s) {
            const char* src = scriptSources[(i + s) % scriptSources.size()];
            WKRetainPtr<WKStringRef> wkSrc = adoptWK(WKStringCreateWithUTF8CString(src));
            WKRetainPtr<WKUserScriptRef> script = adoptWK(WKUserScriptCreateWithSource(wkSrc.get(), (s & 1) ? kWKInjectAtDocumentEnd : kWKInjectAtDocumentStart, static_cast<bool>(s & 2)));
            WKUserContentControllerAddUserScript(controller.get(), script.get());
            bytes += strlen(src);
        }

        WKRetainPtr<WKArrayRef> copiedScripts = adoptWK(WKUserContentControllerCopyUserScripts(controller.get()));
        digest.add(static_cast<uint64_t>(WKArrayGetSize(copiedScripts.get())));

        for (unsigned h = 0; h < 4; ++h) {
            auto handlerName = WTF::makeUTF8CString(makeString("handler_"_s, h, '_', i % 4));
            WKRetainPtr<WKStringRef> wkName = adoptWK(WKStringCreateWithUTF8CString(handlerName.legacyCStringPointer()));
            WKUserContentControllerAddScriptMessageHandler(controller.get(), wkName.get(), noopScriptMessageHandler, nullptr);
            bytes += handlerName.length();
        }

        WKUserContentControllerRemoveAllUserScripts(controller.get());
        WKUserContentControllerRemoveAllUserMessageHandlers(controller.get());

        WKRetainPtr<WKArrayRef> emptyScripts = adoptWK(WKUserContentControllerCopyUserScripts(controller.get()));
        digest.add(static_cast<uint64_t>(WKArrayGetSize(emptyScripts.get())));

#if PLATFORM(GTK)
        // GTK GLib API path exercising stylesheets, named ContentWorlds, and per-item removal.
        GRefPtr<WebKitUserContentManager> manager = adoptGRef(webkit_user_content_manager_new());
        WTF::Vector<WebKitUserScript*> gtkScripts;
        WTF::Vector<WebKitUserStyleSheet*> gtkSheets;
        for (unsigned w = 0; w < worldNames.size(); ++w) {
            const char* src = scriptSources[(i + w) % scriptSources.size()];
            auto* script = webkit_user_script_new_for_world(src, WEBKIT_USER_CONTENT_INJECT_ALL_FRAMES, WEBKIT_USER_SCRIPT_INJECT_AT_DOCUMENT_START, worldNames[w], nullptr, nullptr);
            webkit_user_content_manager_add_script(manager.get(), script);
            gtkScripts.append(script);

            const char* css = "body { margin: 0; padding: 0; }";
            auto* sheet = webkit_user_style_sheet_new_for_world(css, WEBKIT_USER_CONTENT_INJECT_ALL_FRAMES, WEBKIT_USER_STYLE_LEVEL_USER, worldNames[w], nullptr, nullptr);
            webkit_user_content_manager_add_style_sheet(manager.get(), sheet);
            gtkSheets.append(sheet);
            bytes += strlen(src) + strlen(css);

            gboolean registered = webkit_user_content_manager_register_script_message_handler(manager.get(), worldNames[w], worldNames[w]);
            gboolean dupRegistered = webkit_user_content_manager_register_script_message_handler(manager.get(), worldNames[w], worldNames[w]);
            digest.add(registered ? 1 : 0);
            digest.add(dupRegistered ? 1 : 0);
        }

        for (auto* script : gtkScripts) {
            webkit_user_content_manager_remove_script(manager.get(), script);
            webkit_user_script_unref(script);
        }
        for (auto* sheet : gtkSheets) {
            webkit_user_content_manager_remove_style_sheet(manager.get(), sheet);
            webkit_user_style_sheet_unref(sheet);
        }
        for (const char* world : worldNames)
            webkit_user_content_manager_unregister_script_message_handler(manager.get(), world, world);
        webkit_user_content_manager_remove_all_scripts(manager.get());
        webkit_user_content_manager_remove_all_style_sheets(manager.get());
#endif
    }

    return { digest.value(), bytes };
}

// 4. NotificationManagerAndService
struct NotificationProviderCounter {
    unsigned addCount { 0 };
    unsigned removeCount { 0 };
};

static void onAddNotificationManager(WKNotificationManagerRef, const void* clientInfo)
{
    if (auto* counter = const_cast<NotificationProviderCounter*>(static_cast<const NotificationProviderCounter*>(clientInfo)))
        ++counter->addCount;
}

static void onRemoveNotificationManager(WKNotificationManagerRef, const void* clientInfo)
{
    if (auto* counter = const_cast<NotificationProviderCounter*>(static_cast<const NotificationProviderCounter*>(clientInfo)))
        ++counter->removeCount;
}

static BenchResult runNotificationManagerAndService(unsigned iterations)
{
    Digest digest;
    uint64_t bytes = 0;

    WKRetainPtr<WKContextRef> context = adoptWK(WKContextCreate());
    WKNotificationManagerRef manager = WKContextGetNotificationManager(context.get());
    WKNotificationManagerRef swManager = WKNotificationManagerGetSharedServiceWorkerNotificationManager();

    NotificationProviderCounter counter;
    WKNotificationProviderV0 provider { };
    provider.base.version = 0;
    provider.base.clientInfo = &counter;
    provider.addNotificationManager = onAddNotificationManager;
    provider.removeNotificationManager = onRemoveNotificationManager;
    WKNotificationManagerSetProvider(manager, &provider.base);

    static constexpr std::array<const char*, 4> origins {
        "https://alpha.example.org",
        "https://beta.example.org",
        "https://gamma.example.org",
        "https://delta.example.org",
    };

    for (unsigned i = 0; i < iterations; ++i) {
        uint64_t notifID = static_cast<uint64_t>(i + 1);
        WKNotificationManagerProviderDidShowNotification(manager, notifID);
        WKNotificationManagerProviderDidClickNotification(manager, notifID);

        WKRetainPtr<WKMutableArrayRef> closeIDs = adoptWK(WKMutableArrayCreateWithCapacity(2));
        WKRetainPtr<WKUInt64Ref> wkID = adoptWK(WKUInt64Create(notifID));
        WKArrayAppendItem(closeIDs.get(), wkID.get());
        WKNotificationManagerProviderDidCloseNotifications(manager, closeIDs.get());

        const char* originStr = origins[i % origins.size()];
        WKRetainPtr<WKStringRef> wkOriginStr = adoptWK(WKStringCreateWithUTF8CString(originStr));
        WKRetainPtr<WKSecurityOriginRef> origin = adoptWK(WKSecurityOriginCreateFromString(wkOriginStr.get()));
        WKNotificationManagerProviderDidUpdateNotificationPolicy(manager, origin.get(), static_cast<bool>(i & 1));

        if ((i % 4) == 3) {
            WKRetainPtr<WKMutableArrayRef> removeOrigins = adoptWK(WKMutableArrayCreateWithCapacity(1));
            WKArrayAppendItem(removeOrigins.get(), origin.get());
            WKNotificationManagerProviderDidRemoveNotificationPolicies(manager, removeOrigins.get());
        }

        // Also touch the shared ServiceWorker notification manager.
        WKNotificationManagerProviderDidShowNotification(swManager, notifID);
        bytes += strlen(originStr) + 32;

#if PLATFORM(GTK)
        // Exercise GLib GVariant capability iteration as performed by NotificationService::processCapabilities.
        static const char* const capsList[] = { "body", "body-markup", "actions", "icon-static", "persistence", nullptr };
        GRefPtr<GVariant> capsVariant = adoptGRef(g_variant_ref_sink(g_variant_new_strv(capsList, -1)));
        uint32_t capMask = 0;
        GVariantIter iter;
        g_variant_iter_init(&iter, capsVariant.get());
        const char* cap = nullptr;
        while (g_variant_iter_loop(&iter, "&s", &cap)) {
            WTF::StringView capView(std::span<const char> { cap, strlen(cap) });
            if (capView == "body"_s)
                capMask |= 1u << 0;
            else if (capView == "body-markup"_s)
                capMask |= 1u << 1;
            else if (capView == "actions"_s)
                capMask |= 1u << 2;
            else if (capView == "icon-static"_s)
                capMask |= 1u << 3;
            else if (capView == "persistence"_s)
                capMask |= 1u << 4;
            bytes += capView.length();
        }
        digest.add(capMask);
#endif
    }

    WKNotificationManagerSetProvider(manager, nullptr);
    digest.add(counter.addCount);
    digest.add(counter.removeCount);
    return { digest.value(), bytes };
}

// 5. MediaSessionManagerRouting
class BenchMediaSessionManager final : public WebCore::PlatformMediaSessionManager {
public:
    static Ref<BenchMediaSessionManager> create(WebCore::PageIdentifier pageID)
    {
        return adoptRef(*new BenchMediaSessionManager(pageID));
    }

private:
    explicit BenchMediaSessionManager(WebCore::PageIdentifier pageID)
        : WebCore::PlatformMediaSessionManager(pageID)
    {
    }
};

static BenchResult runMediaSessionManagerRouting(unsigned iterations)
{
    Digest digest;
    uint64_t bytes = 0;

    auto pageID = WebCore::PageIdentifier::generate();
    RefPtr<WebCore::PlatformMediaSessionManager> manager = BenchMediaSessionManager::create(pageID);
    digest.add(manager ? 1 : 0);

    static constexpr std::array<WebCore::PlatformMediaSessionMediaType, 4> mediaTypes {
        WebCore::PlatformMediaSessionMediaType::Video,
        WebCore::PlatformMediaSessionMediaType::Audio,
        WebCore::PlatformMediaSessionMediaType::VideoAudio,
        WebCore::PlatformMediaSessionMediaType::WebAudio,
    };

    if (manager) {
        for (unsigned i = 0; i < iterations; ++i) {
            auto type = mediaTypes[i % mediaTypes.size()];
            using Restriction = WebCore::MediaSessionRestriction;
            manager->addRestriction(type, Restriction::ConcurrentPlaybackNotPermitted);
            manager->addRestriction(type, Restriction::BackgroundProcessPlaybackRestricted);
            auto current = manager->restrictions(type);
            digest.add(static_cast<uint64_t>(current.toRaw()));

            manager->removeRestriction(type, Restriction::BackgroundProcessPlaybackRestricted);
            auto afterRemove = manager->restrictions(type);
            digest.add(static_cast<uint64_t>(afterRemove.toRaw()));

            manager->setShouldDeactivateAudioSession(static_cast<bool>(i & 1));
            manager->setWillIgnoreSystemInterruptions(static_cast<bool>(i & 2));
            digest.add(manager->shouldDeactivateAudioSession() ? 1 : 0);
            digest.add(manager->willIgnoreSystemInterruptions() ? 1 : 0);
            digest.add(manager->canProduceAudio() ? 1 : 0);

            unsigned visited = 0;
            manager->forEachMatchingSession([](const WebCore::PlatformMediaSessionInterface&) {
                return true;
            }, [&](WebCore::PlatformMediaSessionInterface&) {
                ++visited;
            });
            digest.add(visited);

            if ((i % 16) == 15)
                manager->resetRestrictions();
            bytes += 64;
        }
    }

    return { digest.value(), bytes };
}

// 6. GamepadProviderSnapshot
static BenchResult runGamepadProviderSnapshot(unsigned iterations)
{
    Digest digest;
    uint64_t bytes = 0;

    WKRetainPtr<WKContextRef> context = adoptWK(WKContextCreate());
    WKRetainPtr<WKPreferencesRef> prefs = adoptWK(WKPreferencesCreate());
    WKPreferencesSetGamepadsEnabled(prefs.get(), true);
    digest.add(WKPreferencesGetGamepadsEnabled(prefs.get()) ? 1 : 0);

#if ENABLE(GAMEPAD)
    auto& provider = WebCore::GamepadProvider::singleton();
#endif

    // Maintain deterministic sparse gamepad slot table and snapshot bit patterns.
    std::array<std::array<double, 8>, 16> axes { };
    std::array<std::array<double, 16>, 16> buttons { };
    std::array<bool, 16> connected { };

    for (unsigned i = 0; i < iterations; ++i) {
        if (!(i % 64)) {
            WKContextClearMockGamepadsForTesting(context.get());
#if ENABLE(GAMEPAD)
            digest.add(static_cast<uint64_t>(provider.platformGamepads().size()));
#endif
        }

        unsigned slot = i % 16;
        if (!(i % 17))
            connected[slot] = !connected[slot];
        else
            connected[slot] = true;

        if (connected[slot]) {
            for (unsigned a = 0; a < 8; ++a)
                axes[slot][a] = static_cast<double>(static_cast<int>((i + a * 7) % 201) - 100) / 100.0;
            for (unsigned b = 0; b < 16; ++b)
                buttons[slot][b] = !((i + b) & 3) ? 1.0 : 0.0;
        }

        // Snapshot all connected slots.
        for (unsigned s = 0; s < 16; ++s) {
            digest.add(connected[s] ? 1 : 0);
            if (!connected[s])
                continue;
            for (double v : axes[s]) {
                uint64_t bits = 0;
                memcpySpan(asMutableByteSpan(bits), asByteSpan(v));
                digest.add(bits);
            }
            for (double v : buttons[s]) {
                uint64_t bits = 0;
                memcpySpan(asMutableByteSpan(bits), asByteSpan(v));
                digest.add(bits);
            }
            bytes += (8 + 16) * sizeof(double);
        }
    }

    return { digest.value(), bytes };
}

// 7. NetworkProcessProxyDispatch
static BenchResult runNetworkProcessProxyDispatch(unsigned iterations)
{
    Digest digest;
    uint64_t bytes = 0;

    WKRetainPtr<WKWebsiteDataStoreRef> ephemeralStore = adoptWK(WKWebsiteDataStoreCreateNonPersistentDataStore());
    WKRetainPtr<WKWebsiteDataStoreConfigurationRef> baseConfig = adoptWK(WKWebsiteDataStoreConfigurationCreate());
    WKRetainPtr<WKWebsiteDataStoreRef> configuredStore = adoptWK(WKWebsiteDataStoreCreateWithConfiguration(baseConfig.get()));

    for (unsigned i = 0; i < iterations; ++i) {
        WKRetainPtr<WKWebsiteDataStoreConfigurationRef> config = adoptWK(WKWebsiteDataStoreConfigurationCreate());
        auto cachePath = WTF::makeUTF8CString(makeString("/tmp/wk-bench-cache-"_s, i % 8));
        auto storagePath = WTF::makeUTF8CString(makeString("/tmp/wk-bench-storage-"_s, i % 8));
        WKRetainPtr<WKStringRef> wkCachePath = adoptWK(WKStringCreateWithUTF8CString(cachePath.legacyCStringPointer()));
        WKRetainPtr<WKStringRef> wkStoragePath = adoptWK(WKStringCreateWithUTF8CString(storagePath.legacyCStringPointer()));
        WKWebsiteDataStoreConfigurationSetNetworkCacheDirectory(config.get(), wkCachePath.get());
        WKWebsiteDataStoreConfigurationSetCacheStorageDirectory(config.get(), wkStoragePath.get());
        WKWebsiteDataStoreConfigurationSetLocalStorageDirectory(config.get(), wkStoragePath.get());
        WKWebsiteDataStoreConfigurationSetPerOriginStorageQuota(config.get(), 1024ull * 1024ull * (1 + (i % 16)));
        WKWebsiteDataStoreConfigurationSetTestingSessionEnabled(config.get(), static_cast<bool>(i & 1));
        WKWebsiteDataStoreConfigurationSetStaleWhileRevalidateEnabled(config.get(), static_cast<bool>(i & 2));
        WKWebsiteDataStoreConfigurationSetNetworkCacheSpeculativeValidationEnabled(config.get(), static_cast<bool>(i & 4));

        WKRetainPtr<WKStringRef> readBack = adoptWK(WKWebsiteDataStoreConfigurationCopyNetworkCacheDirectory(config.get()));
        WKRetainPtr<WKStringRef> cacheReadBack = adoptWK(WKWebsiteDataStoreConfigurationCopyCacheStorageDirectory(config.get()));
        WKRetainPtr<WKStringRef> localReadBack = adoptWK(WKWebsiteDataStoreConfigurationCopyLocalStorageDirectory(config.get()));
        digest.add(static_cast<uint64_t>(WKStringGetLength(readBack.get())));
        digest.add(static_cast<uint64_t>(WKStringGetLength(cacheReadBack.get())));
        digest.add(static_cast<uint64_t>(WKStringGetLength(localReadBack.get())));
        bytes += cachePath.length() + storagePath.length() + 64;

        WKWebsiteDataStoreRef store = (i & 1) ? ephemeralStore.get() : configuredStore.get();
        auto cookieStore = WKWebsiteDataStoreGetHTTPCookieStore(store);
        digest.add(cookieStore ? 1 : 0);
        bytes += 48;
    }

    return { digest.value(), bytes };
}

static bool runsBenchmarks()
{
    auto* value = getenv("WEBKIT_RUN_BENCHMARKS");
    return value && *value && std::string_view { value } != "0";
}

template<typename Pass>
static void runShape(WTF::ASCIILiteral name, uint64_t expectedChecksum, Pass&& pass)
{
    BenchResult first = pass();
    if (expectedChecksum)
        EXPECT_EQ(first.checksum, expectedChecksum);
    else {
        EXPECT_NE(first.checksum, 0ull);
        SAFE_PRINTF("%s: checksum=%016llx\n", name, static_cast<unsigned long long>(first.checksum));
        fflush(stdout);
    }

    if (!runsBenchmarks())
        return;

    uint64_t totalBytes = 0;
    auto start = WTF::MonotonicTime::now();
    double elapsed = 0.0;
    do {
        BenchResult result = pass();
        EXPECT_EQ(result.checksum, first.checksum);
        totalBytes += result.bytes;
        elapsed = (WTF::MonotonicTime::now() - start).seconds();
    } while (elapsed < 1.0);

    double megabytesPerSecond = elapsed > 0.0 ? (static_cast<double>(totalBytes) / 1e6 / elapsed) : 0.0;
    SAFE_PRINTF("%s: %.1f ms %.2f MB/s checksum=%016llx\n", name, elapsed * 1000.0, megabytesPerSecond, static_cast<unsigned long long>(first.checksum));
    fflush(stdout);
}

TEST(UIProcessServicesBench, BubblewrapSandboxArgs)
{
    runShape("BubblewrapSandboxArgs"_s, expectedBubblewrapSandboxArgsChecksum, [] {
        return runBubblewrapSandboxArgs(256);
    });
}

TEST(UIProcessServicesBench, DownloadFilenameAndProxyMap)
{
    runShape("DownloadFilenameAndProxyMap"_s, expectedDownloadFilenameAndProxyMapChecksum, [] {
        return runDownloadFilenameAndProxyMap(512);
    });
}

TEST(UIProcessServicesBench, UserContentControllerLifecycle)
{
    runShape("UserContentControllerLifecycle"_s, expectedUserContentControllerLifecycleChecksum, [] {
        return runUserContentControllerLifecycle(128);
    });
}

TEST(UIProcessServicesBench, NotificationManagerAndService)
{
    runShape("NotificationManagerAndService"_s, expectedNotificationManagerAndServiceChecksum, [] {
        return runNotificationManagerAndService(256);
    });
}

TEST(UIProcessServicesBench, MediaSessionManagerRouting)
{
    runShape("MediaSessionManagerRouting"_s, expectedMediaSessionManagerRoutingChecksum, [] {
        return runMediaSessionManagerRouting(512);
    });
}

TEST(UIProcessServicesBench, GamepadProviderSnapshot)
{
    runShape("GamepadProviderSnapshot"_s, expectedGamepadProviderSnapshotChecksum, [] {
        return runGamepadProviderSnapshot(512);
    });
}

TEST(UIProcessServicesBench, NetworkProcessProxyDispatch)
{
    runShape("NetworkProcessProxyDispatch"_s, expectedNetworkProcessProxyDispatchChecksum, [] {
        return runNetworkProcessProxyDispatch(256);
    });
}

} // namespace UIProcessServicesBench

} // namespace TestWebKitAPI
