/*
 * Copyright (C) 2022 Igalia S.L.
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
 * THIS SOFTWARE IS PROVIDED BY APPLE COMPUTER, INC. ``AS IS'' AND ANY
 * EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE COMPUTER, INC. OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
 * PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
 * OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "config.h"
#include "NotificationService.h"

#include "WebKit-Swift.h"
#include "WebNotification.h"
#include <WebCore/NativeImage.h>
#include <WebCore/NotificationResources.h>
#include <gio/gio.h>
#include <glib/gi18n-lib.h>
#include <mutex>
#include <unistd.h>
#include <wtf/FastMalloc.h>
#include <wtf/NeverDestroyed.h>
#include <wtf/RunLoop.h>
#include <wtf/SafeStrerror.h>
#include <wtf/Seconds.h>
#include <wtf/StdLibExtras.h>
#include <wtf/TZoneMallocInlines.h>
#include <wtf/UUID.h>
#include <wtf/glib/Application.h>
#include <wtf/glib/GLibExtras.h>
#include <wtf/glib/GUniquePtr.h>
#include <wtf/glib/RunLoopSourcePriority.h>
#include <wtf/glib/Sandbox.h>
#include <wtf/posix/POSIXExtras.h>
#include <wtf/text/CString.h>
#include <wtf/text/MakeString.h>

WTF_IGNORE_WARNINGS_IN_THIRD_PARTY_CODE_BEGIN
#include <skia/core/SkPixmap.h>
#include <skia/core/SkStream.h>
#include <skia/encode/SkPngEncoder.h>
WTF_IGNORE_WARNINGS_IN_THIRD_PARTY_CODE_END

#if PLATFORM(GTK)
#include "GtkVersioning.h"
#endif

#if HAVE(GDESKTOPAPPINFO)
#include <gio/gdesktopappinfo.h>
#endif

namespace WebKit {
class IconCache;
}

namespace WTF {
template<typename T> struct IsDeprecatedTimerSmartPointerException;
template<> struct IsDeprecatedTimerSmartPointerException<WebKit::IconCache> : std::true_type { };
}

namespace WebKit {

static const Seconds s_dbusCallTimeout = 20_ms;

// Alias to avoid conflicting with write() below.
ssize_t (*writeToFD)(int, const void*, size_t) = write;

// Simple stream that writes to an fd.
class FileDescriptorWriteStream : public SkWStream {
public:
    explicit FileDescriptorWriteStream(int fd)
        : m_fd(fd, UnixFileDescriptor::Adopt)
    {
    };

    bool write(const void* buffer, size_t size) final
    {
        ssize_t written = writeToFD(m_fd.value(), buffer, size);
        if (written < 0)
            return false;

        if (static_cast<size_t>(written) != size)
            return false;

        m_bytesWritten += written;
        return true;
    };

    void flush() final
    {
        fsync(m_fd.value());
    };

    size_t bytesWritten() const final
    {
        return m_bytesWritten;
    };

private:
    UnixFileDescriptor m_fd;
    size_t m_bytesWritten { 0 };
};

class IconCache {
    WTF_MAKE_TZONE_ALLOCATED_INLINE(IconCache);
public:
    IconCache()
        : m_timer(RunLoop::mainSingleton(), "IconCache::Timer"_s, this, &IconCache::timerFired)
    {
        m_timer.setPriority(RunLoopSourcePriority::ReleaseUnusedResourcesTimer);
    }

    ~IconCache()
    {
        removeUnusedIcons(true);
    }

    UTF8CString iconPath(const String& iconURL, const RefPtr<WebCore::NativeImage>& icon)
    {
        if (!icon)
            return { };

        auto writeIconToTemporaryFile = [](const RefPtr<WebCore::NativeImage>& icon) -> UTF8CString {
            const auto& surface = icon->platformImage();
            if (!surface)
                return { };

            int fd;
            GUniqueOutPtr<char> filename;
            GUniqueOutPtr<GError> error;
            if ((fd = g_file_open_tmp(nullptr, &filename.outPtr(), &error.outPtr())) == -1) {
                g_warning("Failed to create temporary file for notification icon: %s", error->message);
                return { };
            }

            auto stream = FileDescriptorWriteStream(fd); // Transfers fd ownership.
            SkPixmap pixmap;
            if (!surface->peekPixels(&pixmap) || !SkPngEncoder::Encode(&stream, pixmap, { })) {
                g_warning("Failed to encode notification icon to PNG");
                return { };
            }

            return UTF8CString::unsafeFromUTF8(filename.get());
        };

        auto cachedPath = WebKit::notificationServiceLookupCachedIconPath(iconURL);
        if (!cachedPath.isEmpty())
            return UTF8CString::fromUTF8(byteCast<char>(cachedPath.span()));

        auto path = writeIconToTemporaryFile(icon);
        if (!path.isNull())
            WebKit::notificationServiceStoreCachedIconPath(iconURL, Vector<uint8_t>(byteCast<uint8_t>(path.span())));
        return path;
    }

    GBytes* iconBytes(const String& iconURL, const RefPtr<WebCore::NativeImage>& icon)
    {
        if (!icon)
            return nullptr;
        UNUSED_PARAM(iconURL);
        return nullptr;
    }

    void startCleanupTimer()
    {
        m_timer.startOneShot(5_min);
    }

    void removeUnusedIcons(bool force)
    {
        for (const auto& pathBytes : WebKit::notificationServiceTakeUnusedIconPaths(force)) {
            auto path = UTF8CString::fromUTF8(byteCast<char>(pathBytes.span()));
            if (!path.isNull() && posixUnlink(path) == -1)
                SAFE_WTFLOGALWAYS("Failed to remove cached notification icon %s: %s", path, safeStrerror(errno));
        }
    }

    void timerFired()
    {
        removeUnusedIcons(false);
    }

private:
    RunLoop::Timer m_timer;
};

static IconCache& iconCache()
{
    static std::unique_ptr<IconCache> cache = makeUnique<IconCache>();
    return *cache;
}

WTF_MAKE_TZONE_ALLOCATED_IMPL(NotificationService);

NotificationService& NotificationService::singleton()
{
    static NeverDestroyed<NotificationService> service;
    return service;
}

NotificationService::NotificationService()
{
    const char* busName = shouldUsePortal() ? "org.freedesktop.portal.Desktop" : "org.freedesktop.Notifications";
    const char* objectPath = shouldUsePortal() ? "/org/freedesktop/portal/desktop" : "/org/freedesktop/Notifications";
    const char* interfaceName = shouldUsePortal() ? "org.freedesktop.portal.Notification" : "org.freedesktop.Notifications";
    GUniqueOutPtr<GError> error;
    m_proxy = g_dbus_proxy_new_for_bus_sync(G_BUS_TYPE_SESSION, G_DBUS_PROXY_FLAGS_DO_NOT_LOAD_PROPERTIES, nullptr, busName, objectPath, interfaceName, nullptr, &error.outPtr());
    if (!m_proxy) {
        g_warning("Failed to connect to notification service at %s: %s", busName, error->message);
        return;
    }

    if (!shouldUsePortal()) {
        GRefPtr<GVariant> capabilities = adoptGRef(g_dbus_proxy_call_sync(m_proxy.get(), "GetCapabilities", nullptr, G_DBUS_CALL_FLAGS_NONE, s_dbusCallTimeout.millisecondsAs<int>(), nullptr, &error.outPtr()));
        if (!capabilities) {
            g_warning("Failed to get capabilities from notification server: %s", error->message);
            m_proxy = nullptr;
            return;
        }

        processCapabilities(capabilities.get());
    }

    g_signal_connect(m_proxy.get(), "g-signal", G_CALLBACK(handleSignal), this);
}

void NotificationService::processCapabilities(GVariant* variant)
{
    GUniqueOutPtr<GVariantIter> iter;
    g_variant_get(variant, "(as)", &iter.outPtr());
    const char* capability;
    while (g_variant_iter_loop(iter.get(), "&s", &capability))
        WebKit::notificationServiceAddCapability(String::fromUTF8(capability));
}

static const char* applicationIcon()
{
    static std::optional<UTF8CString> appIcon;
#if HAVE(GDESKTOPAPPINFO)
    if (!appIcon) {
        appIcon = []() -> UTF8CString {
            const auto& applicationID = WTF::applicationID();

#if PLATFORM(GTK)
            if (auto* iconTheme = gtk_icon_theme_get_for_display(gdk_display_get_default())) {
                if (gtk_icon_theme_has_icon(iconTheme, applicationID.legacyCStringPointer()))
                    return applicationID;
            }
#endif

            auto desktopFileID = makeUTF8CString(makeString(applicationID.span(), ".desktop"_s));
            GRefPtr<GDesktopAppInfo> appInfo = adoptGRef(g_desktop_app_info_new(desktopFileID.legacyCStringPointer()));
            if (!appInfo)
                return { };

            auto* icon = g_app_info_get_icon(G_APP_INFO(appInfo.get()));
            if (!icon)
                return { };

            if (G_IS_FILE_ICON(icon)) {
                GUniquePtr<char> uri(g_file_get_uri(g_file_icon_get_file(G_FILE_ICON(icon))));
                return UTF8CString::unsafeFromUTF8(uri.get());
            }

            if (G_IS_THEMED_ICON(icon)) {
                const char* const* iconNames = g_themed_icon_get_names(G_THEMED_ICON(icon));
                return UTF8CString::unsafeFromUTF8(iconNames[0]);
            }

            return { };
        }();
    }
#endif // HAVE(GDESKTOPAPPINFO)

    return appIcon->legacyCStringPointer();
}

bool NotificationService::showNotification(const WebNotification& notification, const RefPtr<WebCore::NotificationResources>& resources)
{
    if (!m_proxy)
        return false;

    bool usePortal = shouldUsePortal();
    auto plan = WebKit::notificationServicePrepareShow(notification.identifier().toUInt64(), notification.tag(), notification.iconURL(), notification.isPersistentNotification(), usePortal);

    if (usePortal) {
        GVariantBuilder builder;
        g_variant_builder_init(&builder, G_VARIANT_TYPE_VARDICT);

        g_variant_builder_add(&builder, "{sv}", "title", gVariantNewString(makeUTF8CString(notification.title())));
        g_variant_builder_add(&builder, "{sv}", "body", gVariantNewString(makeUTF8CString(notification.body())));
        g_variant_builder_add(&builder, "{sv}", "default-action", g_variant_new_string("default"));
        if (resources) {
            if (auto* bytes = iconCache().iconBytes(notification.iconURL(), resources->icon())) {
                GRefPtr<GIcon> icon = adoptGRef(g_bytes_icon_new(bytes));
                g_variant_builder_add(&builder, "{sv}", "icon", g_icon_serialize(icon.get()));
            }
        }
        g_dbus_proxy_call(m_proxy.get(), "AddNotification", gVariantNew("(s@a{sv})", makeUTF8CString(plan.portalID), g_variant_builder_end(&builder)),
            G_DBUS_CALL_FLAGS_NONE, -1, nullptr, [](GObject* source, GAsyncResult* result, gpointer) {
                GUniqueOutPtr<GError> error;
                GRefPtr<GVariant> variant = adoptGRef(g_dbus_proxy_call_finish(G_DBUS_PROXY(source), result, &error.outPtr()));
                if (error)
                    g_warning("Failed to call org.freedesktop.portal.Notification.AddNotification: %s", error->message);
            }, nullptr);
    } else {
        GVariantBuilder actionsBuilder;
        g_variant_builder_init(&actionsBuilder, G_VARIANT_TYPE("as"));

        if (plan.flags & (1 << 0)) {
            g_variant_builder_add(&actionsBuilder, "s", "default");
            // TRANSLATORS: the default action for a desktop notification created by a website.
            g_variant_builder_add(&actionsBuilder, "s", _("Acknowledge"));
        }

        GVariantBuilder hintsBuilder;
        g_variant_builder_init(&hintsBuilder, G_VARIANT_TYPE("a{sv}"));
        g_variant_builder_add(&hintsBuilder, "{sv}", "desktop-entry", gVariantNewString(WTF::applicationID()));
        if (plan.flags & (1 << 1))
            g_variant_builder_add(&hintsBuilder, "{sv}", "resident", g_variant_new_boolean(TRUE));
        if (resources && (plan.flags & (1 << 2))) {
            if (auto path = iconCache().iconPath(notification.iconURL(), resources->icon()); !path.isNull())
                g_variant_builder_add(&hintsBuilder, "{sv}", "image-path", gVariantNewString(path));
        }

        auto* value = static_cast<GValue*>(fastZeroedMalloc(sizeof(GValue)));
        g_value_init(value, G_TYPE_UINT64);
        g_value_set_uint64(value, notification.identifier().toUInt64());

        UTF8CString body;
        if (plan.flags & (1 << 3))
            body = makeUTF8CString(notification.body());

        const char* appIcon = applicationIcon();

        g_dbus_proxy_call(m_proxy.get(), "Notify", gVariantNew(
            "(susssasa{sv}i)",
            g_get_application_name(), plan.replaceID, appIcon ? appIcon : "",
            makeUTF8CString(notification.title()), body,
            &actionsBuilder, &hintsBuilder, -1
            ), G_DBUS_CALL_FLAGS_NONE, -1, nullptr, [](GObject* source, GAsyncResult* result, gpointer userData) {
                GUniqueOutPtr<GError> error;
                GRefPtr<GVariant> notificationID = adoptGRef(g_dbus_proxy_call_finish(G_DBUS_PROXY(source), result, &error.outPtr()));
                if (!notificationID)
                    g_warning("Failed to show notification: %s", error->message);

                guint32 id;
                g_variant_get(notificationID.get(), "(u)", &id);

                auto* value = static_cast<GValue*>(userData);
                WebKit::notificationServiceSetNotificationID(g_value_get_uint64(value), id);
                g_value_unset(value);
                fastFree(value);
            }, value);
    }
    return true;
}

void NotificationService::cancelNotification(WebNotificationIdentifier webNotificationID)
{
    if (!m_proxy)
        return;

    if (shouldUsePortal()) {
        auto portalID = WebKit::notificationServicePortalID(webNotificationID.toUInt64());
        if (portalID.isEmpty())
            return;

        g_dbus_proxy_call(m_proxy.get(), "RemoveNotification", gVariantNew("(s)", makeUTF8CString(portalID)), G_DBUS_CALL_FLAGS_NONE, -1, nullptr,
            [](GObject* source, GAsyncResult* result, gpointer) {
                GUniqueOutPtr<GError> error;
                GRefPtr<GVariant> variant = adoptGRef(g_dbus_proxy_call_finish(G_DBUS_PROXY(source), result, &error.outPtr()));
                if (error)
                    g_warning("Failed to call org.freedesktop.portal.Notification.RemoveNotification: %s", error->message);
            }, nullptr);
    } else {
        auto dbusID = WebKit::notificationServiceDBusID(webNotificationID.toUInt64());
        if (!dbusID)
            return;

        g_dbus_proxy_call(m_proxy.get(), "CloseNotification", g_variant_new("(u)", dbusID), G_DBUS_CALL_FLAGS_NONE, -1, nullptr,
            [](GObject* source, GAsyncResult* result, gpointer) {
                GUniqueOutPtr<GError> error;
                GRefPtr<GVariant> variant = adoptGRef(g_dbus_proxy_call_finish(G_DBUS_PROXY(source), result, &error.outPtr()));
                if (error)
                    g_warning("Failed to call org.freedesktop.Notifications.CloseNotification: %s", error->message);
            }, nullptr);
    }
}

void NotificationService::handleSignal(GDBusProxy* proxy, char*, char* signal, GVariant* parameters, NotificationService* service)
{
    if (!g_strcmp0(signal, "NotificationClosed")) {
        guint32 id, reason;
        g_variant_get(parameters, "(uu)", &id, &reason);
        if (auto rawID = WebKit::notificationServiceFindByID(id))
            service->didCloseNotification(WebNotificationIdentifier { rawID });
    } else if (!g_strcmp0(signal, "ActionInvoked")) {
        if (!g_strcmp0(g_dbus_proxy_get_interface_name(proxy), "org.freedesktop.portal.Notification")) {
            const char* id;
            const char* action;
            g_variant_get(parameters, "(&s&s@av)", &id, &action, nullptr);
            if (!g_strcmp0(action, "default")) {
                if (auto rawID = WebKit::notificationServiceFindByPortalID(String::fromUTF8(id))) {
                    service->didClickNotification(WebNotificationIdentifier { rawID });
                    service->didCloseNotification(WebNotificationIdentifier { rawID });
                }
            }
        } else {
            guint32 id;
            const char* action;
            g_variant_get(parameters, "(u&s)", &id, &action);
            if (!g_strcmp0(action, "default")) {
                if (auto rawID = WebKit::notificationServiceFindByID(id))
                    service->didClickNotification(WebNotificationIdentifier { rawID });
            }
        }
    }
}

void NotificationService::didClickNotification(std::optional<WebNotificationIdentifier> notificationID)
{
    if (!notificationID)
        return;

    for (auto* observer : m_observers)
        observer->didClickNotification(*notificationID);
}

void NotificationService::didCloseNotification(std::optional<WebNotificationIdentifier> notificationID)
{
    if (!notificationID)
        return;

    for (auto* observer : m_observers)
        observer->didCloseNotification(*notificationID);

    if (WebKit::notificationServiceDidClose(notificationID->toUInt64()))
        iconCache().startCleanupTimer();
}

void NotificationService::addObserver(Observer& observer)
{
    m_observers.add(&observer);
}

void NotificationService::removeObserver(Observer& observer)
{
    m_observers.remove(&observer);
}

} // namespace WebKit
