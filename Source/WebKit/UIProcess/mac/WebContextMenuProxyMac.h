/*
 * Copyright (C) 2010-2020 Apple Inc. All rights reserved.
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

#pragma once

#include <wtf/Platform.h>

#if PLATFORM(MAC)

#include "MenuUtilities.h"
#include "WebContextMenuItem.h"
#include "WebContextMenuItemData.h"
#include "WebContextMenuProxy.h"
#include "WebViewImpl.h"
#include <wtf/RetainPtr.h>
#include <wtf/SwiftBridging.h>
#include <wtf/WeakObjCPtr.h>

OBJC_CLASS NSAttributedString;
OBJC_CLASS NSData;
OBJC_CLASS NSItemProvider;
OBJC_CLASS NSMenu;
OBJC_CLASS NSMenuItem;
OBJC_CLASS NSView;
OBJC_CLASS WKCaptionStyleMenuController;
OBJC_CLASS WKMenuDelegate;

namespace WebKit {

class WebContextMenuItemData;

// FIXME: (rdar://170854276) Swift cannot spell a C++ class template instantiation.
using ContextMenuImageCompletionHandler = CompletionHandler<void(CGImageRef)>;
using ContextMenuStringCompletionHandler = CompletionHandler<void(NSString *)>;
using WebContextMenuItemDataVector = Vector<WebContextMenuItemData>;

class SWIFT_PRIVATE_FILEID("WebKit/WebContextMenuProxyMac.swift") WebContextMenuProxyMac final : public WebContextMenuProxy {
public:
    static auto create(NSView *webView, WebPageProxy& page, FrameInfoData&& frameInfo, ContextMenuContextData&& context, const UserData& userData)
    {
        return adoptRef(*new WebContextMenuProxyMac(webView, page, WTF::move(frameInfo), WTF::move(context), userData));
    }
    ~WebContextMenuProxyMac();

#if ENABLE(SERVICE_CONTROLS)
    void removeBackgroundFromControlledImage();
#endif

#if ENABLE(IMAGE_ANALYSIS)
    RetainPtr<CGImageRef> imageForCopySubject() const final { return m_copySubjectResult; }
#endif

    // FIXME: Remove these when Swift can call a C++ base class's member by its qualified name and read the base's protected fields.
    void usePlatformContextMenuItems(WebContextMenuItemDataVector);
    void showPlatformContextMenu();
    void showBaseContextMenu() { WebContextMenuProxy::show(); }
    void useNoContextMenuItems() { WebContextMenuProxy::useContextMenuItems({ }); }
    static Vector<WebContextMenuItemData> submenuItems(const WebContextMenuItemData& item) { return item.submenu(); }
    static String itemTitle(const WebContextMenuItemData& item) { return item.title(); }
    ContextMenuContextData contextData() const { return m_context; }
    FrameInfoData frameInfoData() const { return m_frameInfo; }
    WebHitTestResultData hitTestData() const { return m_context.webHitTestResultData().value(); }
    WebCore::IntPoint menuLocation() const { return m_context.menuLocation(); }
    void setContextQRCodePayloadString(const String& string) { m_context.setQRCodePayloadString(string); }
    void useMenuFromProposedMenu(NSMenu *, WebPageProxy&);
    WKMenuDelegate *menuDelegate();
#if ENABLE(VIDEO)
    WKCaptionStyleMenuController *captionStyleMenuController();
    RetainPtr<WKCaptionStyleMenuController> existingCaptionStyleMenuController() const { return m_captionStyleMenuController; }
#endif
#if ENABLE(CONTEXT_MENU_QR_CODE_DETECTION)
    enum class QRCodeSource : uint8_t { Image, NodeSnapshot, ViewportSnapshot };
    bool hasQRCodeSource(QRCodeSource source) const { return !!qrCodeBitmap(source); }
    void requestQRCodePayload(QRCodeSource, ContextMenuStringCompletionHandler&&);
#endif
#if ENABLE(IMAGE_ANALYSIS)
    void requestVisualSearchResults(WTF::CompletionHandler<void(bool)>&&);
    void requestCopySubject(WTF::CompletionHandler<void(bool)>&&);
#endif
#if ENABLE(SERVICE_CONTROLS)
    enum class ShareMenuItemType : uint8_t { Placeholder, Popover };
    RetainPtr<NSMenuItem> createShareMenuItem(ShareMenuItemType);
    void appendRemoveBackgroundItemToControlledImageMenuIfNeeded();
    // FIXME: (rdar://193738426) A LIFETIME_BOUND accessor that returns a reference imports into Swift as an unsafe pointer.
    Vector<String> selectedTelephoneNumbers() const { return m_context.selectedTelephoneNumbers(); }
    RetainPtr<NSAttributedString> controlledSelection() const;
    RetainPtr<NSData> controlledImageTIFFRepresentation() const;
    static void refreshExistingServices();
    // FIXME: Move this to Swift when Swift can suppress a deprecation warning at one call.
    static RetainPtr<NSItemProvider> itemProviderWithData(NSData *, NSString *typeIdentifier);
#endif

private:
    WebContextMenuProxyMac(NSView *, WebPageProxy&, FrameInfoData&&, ContextMenuContextData&&, const UserData&);

    void show() override;
    void cancelTracking() override;
    void showContextMenuWithItems(Vector<Ref<WebContextMenuItem>>&&) override;
    void useContextMenuItems(Vector<Ref<WebContextMenuItem>>&&) override;

#if ENABLE(SERVICE_CONTROLS)
    void showServicesMenu();
#endif

    NSMenu *platformMenu() const override;
    RetainPtr<NSArray> platformData() const override;

#if ENABLE(CONTEXT_MENU_QR_CODE_DETECTION)
    RefPtr<WebCore::ShareableBitmap> qrCodeBitmap(QRCodeSource) const;
#endif

    RetainPtr<NSMenu> m_menu;
    // FIXME: Remove SWIFT_UNAVAILABLE_IN_SWIFT from these const fields when Swift does not make a const field writable in the file SWIFT_PRIVATE_FILEID names.
    SWIFT_UNAVAILABLE_IN_SWIFT const RetainPtr<WKMenuDelegate> m_menuDelegate;
    WeakObjCPtr<NSView> m_webView;
#if ENABLE(IMAGE_ANALYSIS)
    RetainPtr<CGImageRef> m_copySubjectResult;
#endif
#if ENABLE(VIDEO)
    SWIFT_UNAVAILABLE_IN_SWIFT const RetainPtr<WKCaptionStyleMenuController> m_captionStyleMenuController;
#endif
} DERIVED_CLASS_SWIFT_SHARED_REFERENCE(refWebContextMenuProxyMac, derefWebContextMenuProxyMac) NS_SWIFT_UI_ACTOR NS_SWIFT_SUPPRESS_SENDABLE;

using WeakPtrWebContextMenuProxyMac = WeakPtr<WebContextMenuProxyMac>;

} // namespace WebKit

namespace WebKit::CxxInteropSupport {

// FIXME: Remove this once Swift 6.4 is no longer supported. Swift code built with it uses this, since it doesn't find WeakPtr's constructors here.
inline WeakPtrWebContextMenuProxyMac makeWeakPtr(WebContextMenuProxyMac& menuProxy)
{
    return menuProxy;
}

} // namespace WebKit::CxxInteropSupport

#if !ENABLE(SWIFT_BASE_CLASS_ANNOTATIONS)
inline void refWebContextMenuProxyMac(WebKit::WebContextMenuProxyMac* WTF_NONNULL obj)
{
    obj->ref();
}

inline void derefWebContextMenuProxyMac(WebKit::WebContextMenuProxyMac* WTF_NONNULL obj)
{
    obj->deref();
}
#endif

#endif // PLATFORM(MAC)
