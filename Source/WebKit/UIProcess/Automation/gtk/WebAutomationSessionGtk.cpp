/*
 * Copyright (C) 2017 Igalia S.L.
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
#include "WebAutomationSession.h"

#include "GtkUtilities.h"
#include "GtkVersioning.h"
#include "ViewSnapshotStore.h"
#include "WebAutomationSessionMacros.h"
#include "WebKit-Swift.h"
#include "WebKitWebViewBaseInternal.h"
#include "WebKitWebViewBasePrivate.h"
#include "WebPageProxy.h"
#include <WebCore/Scrollbar.h>
#include <wtf/StdLibExtras.h>
#include <wtf/glib/GSpanExtras.h>

namespace WebKit {
using namespace WebCore;

#if ENABLE(WEBDRIVER_MOUSE_INTERACTIONS)
// FIXME: Move GTK widget and GObject calls to Swift when GLib/GTK C interop is available.
void WebAutomationSession::platformSimulateMouseInteraction(WebPageProxy& page, MouseInteraction interaction, MouseButton button, const WebCore::IntPoint& locationInView, OptionSet<WebEventModifier> keyModifiers, const String& pointerType)
{
    unsigned gdkButton = WebKit::gtkMouseButtonForAutomationButton(button);
    auto modifier = stateModifierForGdkButton(gdkButton);
    unsigned state = WebKit::gtkModifiersToEventState(keyModifiers.toRaw(), GDK_CONTROL_MASK, GDK_SHIFT_MASK, GDK_META_MASK, GDK_LOCK_MASK) | m_currentModifiers;
    auto* viewWidget = WEBKIT_WEB_VIEW_BASE(page.viewWidget());

    if (interaction == MouseInteraction::Down) {
        int doubleClickTime = 0;
        int doubleClickDistance = 0;
        g_object_get(gtk_widget_get_settings(page.viewWidget()), "gtk-double-click-time", &doubleClickTime, "gtk-double-click-distance", &doubleClickDistance, nullptr);
        updateClickCount(button, locationInView, Seconds::fromMilliseconds(doubleClickTime), doubleClickDistance);
    }

    auto plan = WebKit::gtkPlanMouseInteraction(interaction, gdkButton, modifier, m_currentModifiers, m_clickCount);
    m_currentModifiers = plan.updatedModifiers();
    for (uint32_t i = 0; i < plan.eventCount(); ++i)
        webkitWebViewBaseSynthesizeMouseEvent(viewWidget, static_cast<MouseEventType>(plan.eventType(i)), plan.eventButton(i), plan.eventButtons(i), locationInView.x(), locationInView.y(), state, plan.eventClickCount(i), pointerType);
}

OptionSet<WebEventModifier> WebAutomationSession::platformWebModifiersFromRaw(WebPageProxy&, unsigned modifiers)
{
    return OptionSet<WebEventModifier>::fromRaw(WebKit::gtkWebModifiersFromRaw(modifiers, GDK_CONTROL_MASK, GDK_SHIFT_MASK, GDK_META_MASK, GDK_LOCK_MASK));
}
#endif // ENABLE(WEBDRIVER_MOUSE_INTERACTIONS)

#if ENABLE(WEBDRIVER_KEYBOARD_INTERACTIONS)
// FIXME: Move GTK key synthesis calls to Swift when GLib/GTK C interop is available.
void WebAutomationSession::platformSimulateKeyboardInteraction(WebPageProxy& page, KeyboardInteraction interaction, Variant<VirtualKey, CharKey>&& key)
{
    unsigned keyCode = WTF::switchOn(key,
        [](VirtualKey virtualKey) {
            return WebKit::gtkKeyCodeForVirtualKey(virtualKey);
        },
        [](CharKey charKey) {
            return static_cast<unsigned>(gdk_unicode_to_keyval(charKey));
        }
    );
    uint32_t currentModifiers = m_currentModifiers;
    auto type = static_cast<KeyEventType>(WebKit::gtkPlanKeyboardInteraction(interaction, keyCode, currentModifiers, GDK_SHIFT_MASK, GDK_CONTROL_MASK, GDK_MOD1_MASK, GDK_META_MASK));
    m_currentModifiers = currentModifiers;

    webkitWebViewBaseSynthesizeKeyEvent(WEBKIT_WEB_VIEW_BASE(page.viewWidget()), type, keyCode, m_currentModifiers, ShouldTranslateKeyboardState::Yes);
}

void WebAutomationSession::platformSimulateKeySequence(WebPageProxy& page, const String& keySequence)
{
    auto* viewWidget = WEBKIT_WEB_VIEW_BASE(page.viewWidget());
    for (auto codePoint : StringView(keySequence).codePoints())
        webkitWebViewBaseSynthesizeKeyEvent(viewWidget, KeyEventType::Insert, gdk_unicode_to_keyval(codePoint), m_currentModifiers, ShouldTranslateKeyboardState::Yes);
}
#endif // ENABLE(WEBDRIVER_KEYBOARD_INTERACTIONS)

#if ENABLE(WEBDRIVER_WHEEL_INTERACTIONS)
void WebAutomationSession::platformSimulateWheelInteraction(WebPageProxy& page, const WebCore::IntPoint& locationInViewport, const WebCore::IntSize& delta)
{
    float deltaX = 0;
    float deltaY = 0;
    WebKit::gtkWheelScrollDelta(delta.width(), delta.height(), static_cast<float>(Scrollbar::pixelsPerLineStep()), deltaX, deltaY);
    webkitWebViewBaseSynthesizeWheelEvent(WEBKIT_WEB_VIEW_BASE(page.viewWidget()), deltaX, deltaY, locationInViewport.x(), locationInViewport.y(), WheelEventPhase::NoPhase, WheelEventPhase::NoPhase, false);
}
#endif // ENABLE(WEBDRIVER_WHEEL_INTERACTIONS)

#if USE(GTK4)
static std::optional<String> base64EncodedPNGData(GdkTexture* texture)
{
    if (!texture)
        return std::nullopt;

    GRefPtr<GBytes> pngBytes = adoptGRef(gdk_texture_save_to_png_bytes(texture));
    return WebKit::gtkEncodePNGBytesToBase64(String(byteCast<Latin1Character>(span(pngBytes))));
}
#else
static std::optional<String> base64EncodedPNGData(cairo_surface_t* surface)
{
    if (!surface)
        return std::nullopt;

    Vector<uint8_t> pngData;
    cairo_surface_write_to_png_stream(surface, [](void* userData, const unsigned char* data, unsigned length) -> cairo_status_t {
        auto* pngData = static_cast<Vector<uint8_t>*>(userData);
        pngData->append(unsafeMakeSpan<const uint8_t>(data, length));
        return CAIRO_STATUS_SUCCESS;
    }, &pngData);

    if (pngData.isEmpty())
        return std::nullopt;

    return WebKit::gtkEncodePNGBytesToBase64(String(byteCast<Latin1Character>(pngData.span())));
}
#endif // USE(GTK4)

std::optional<String> WebAutomationSession::platformGetBase64EncodedPNGData(const ViewSnapshot& snapshot)
{
#if USE(GTK4)
    return base64EncodedPNGData(snapshot.texture());
#else
    return base64EncodedPNGData(snapshot.surface());
#endif
}

} // namespace WebKit
