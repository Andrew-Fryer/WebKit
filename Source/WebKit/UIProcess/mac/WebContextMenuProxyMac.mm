/*
 * Copyright (C) 2010-2025 Apple Inc. All rights reserved.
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
#import "WebContextMenuProxyMac.h"

#if PLATFORM(MAC)

#import "APIAttachment.h"
#import "APIContextMenuClient.h"
#import "CocoaImage.h"
#import "EditorState.h"
#import "ImageAnalysisUtilities.h"
#import "MenuUtilities.h"
#import "PageClientImplMac.h"
#import "PlatformWritingToolsUtilities.h"
#import "ServicesController.h"
#import "WKContextMenuTargets.h"
#import "WKMenuItemIdentifiersPrivate.h"
#import "WKSharingServicePickerDelegate.h"
#import "WebContextMenuItem.h"
#import "WebContextMenuItemData.h"
#import "WebEvent.h"
#import "WebPageProxy.h"
#import "WebPreferences.h"
#import "_WKCaptionStyleMenuController.h"
#import <UniformTypeIdentifiers/UniformTypeIdentifiers.h>
#import <WebCore/GraphicsContext.h>
#import <WebCore/IntRect.h>
#import <WebCore/LocalizedStrings.h>
#import <WebCore/ShareableBitmap.h>
#import <pal/spi/cocoa/WritingToolsSPI.h>
#import <pal/spi/mac/NSMenuSPI.h>
#import <pal/spi/mac/NSSharingServicePickerSPI.h>
#import <pal/spi/mac/NSWindowSPI.h>
#import <wtf/BlockPtr.h>
#import <wtf/Borrow.h>
#import <wtf/RetainPtr.h>
#import <wtf/cocoa/SpanCocoa.h>

#if ENABLE(WK_WEB_EXTENSIONS)
#import "WebExtensionController.h"
#endif

@implementation WKSelectionHandlerWrapper
- (id)initWithSelectionHandler:(WTF::Function<void ()>&&)selectionHandler
{
    self = [super init];
    if (!self)
        return nil;
    
    _selectionHandler = WTF::move(selectionHandler);
    return self;
}

- (void)executeSelectionHandler
{
    if (_selectionHandler)
        _selectionHandler();
}
@end

namespace WebKit {
using namespace WebCore;

WebContextMenuProxyMac::WebContextMenuProxyMac(NSView *webView, WebPageProxy& page, FrameInfoData&& frameInfo, ContextMenuContextData&& context, const UserData& userData)
    : WebContextMenuProxy(page, WTF::move(frameInfo), WTF::move(context), userData)
    , m_webView(webView)
{
}

WebContextMenuProxyMac::~WebContextMenuProxyMac()
{
    [m_menu cancelTracking];
}

#if ENABLE(SERVICE_CONTROLS)
RetainPtr<NSData> WebContextMenuProxyMac::controlledImageTIFFRepresentation() const
{
    RefPtr image = m_context.controlledImage();
    if (!image)
        return nil;
    RetainPtr cgImage = image->createPlatformImage(DontCopyBackingStore);
    if (!cgImage)
        return nil;
    RetainPtr nsImage = adoptNS([[NSImage alloc] initWithCGImage:cgImage.get() size:image->size()]);
    return [nsImage TIFFRepresentation];
}

RetainPtr<NSAttributedString> WebContextMenuProxyMac::controlledSelection() const
{
    return m_context.controlledSelection().nsAttributedString();
}

void WebContextMenuProxyMac::refreshExistingServices()
{
    ServicesController::singleton().refreshExistingServices();
}

RetainPtr<NSItemProvider> WebContextMenuProxyMac::itemProviderWithData(NSData *data, NSString *typeIdentifier)
{
    // FIXME: Adopt -[NSItemProvider initWithObject:] or -registerDataRepresentationForTypeIdentifier:.
    ALLOW_DEPRECATED_DECLARATIONS_BEGIN
    return adoptNS([[NSItemProvider alloc] initWithItem:data typeIdentifier:typeIdentifier]);
    ALLOW_DEPRECATED_DECLARATIONS_END
}

void WebContextMenuProxyMac::appendRemoveBackgroundItemToControlledImageMenuIfNeeded()
{
#if ENABLE(IMAGE_ANALYSIS)
    RefPtr page = this->page();
    if (!page || !protect(page->preferences())->removeBackgroundEnabled())
        return;

    auto context = m_context.controlledImageElementContext();
    if (!context)
        return;

    page->shouldAllowRemoveBackground(*context, [protectedThis = Ref { *this }, weakMenu = WeakObjCPtr<NSMenu> { m_menu.get() }](bool shouldAllow) mutable {
        if (!shouldAllow)
            return;

        RefPtr imageBitmap = protectedThis->m_context.controlledImage();
        if (!imageBitmap)
            return;

        RetainPtr image = imageBitmap->createPlatformImage(DontCopyBackingStore);
        if (!image)
            return;

        requestBackgroundRemoval(image.get(), [protectedThis = WTF::move(protectedThis), weakMenu = WTF::move(weakMenu)](CGImageRef result) {
            if (!result)
                return;

            auto strongMenu = weakMenu.get();
            if (!strongMenu)
                return;

            auto removeBackgroundItem = adoptNS([[NSMenuItem alloc] initWithTitle:contextMenuItemTitleRemoveBackground().createNSString().get() action:@selector(removeBackground) keyEquivalent:@""]);
            [removeBackgroundItem setImage:[NSImage imageWithSystemSymbolName:@"person.fill.viewfinder" accessibilityDescription:contextMenuItemTitleRemoveBackground().createNSString().get()]];
            [removeBackgroundItem setTarget:WKSharingServicePickerDelegate.sharedSharingServicePickerDelegate];
            [removeBackgroundItem setAction:@selector(removeBackground)];
            [removeBackgroundItem setIndentationLevel:[strongMenu itemArray].lastObject.indentationLevel];
            [strongMenu addItem:removeBackgroundItem.get()];

            protectedThis->m_copySubjectResult = result;
        });
    });
#endif // ENABLE(IMAGE_ANALYSIS)
}

void WebContextMenuProxyMac::removeBackgroundFromControlledImage()
{
#if ENABLE(IMAGE_ANALYSIS)
    RefPtr page = this->page();
    if (!page)
        return;

    auto elementContext = m_context.controlledImageElementContext();
    if (!elementContext)
        return;

    auto [data, type] = imageDataForRemoveBackground(m_copySubjectResult.get(), m_context.controlledImageMIMEType().createCFString().get());
    if (!data)
        return;

    page->replaceImageForRemoveBackground(*elementContext, { String(type.get()) }, span(data.get()));
#endif // ENABLE(IMAGE_ANALYSIS)
}

RetainPtr<NSMenuItem> WebContextMenuProxyMac::createShareMenuItem(ShareMenuItemType type)
{
    ASSERT(m_context.webHitTestResultData());
    auto hitTestData = m_context.webHitTestResultData().value();

    auto items = adoptNS([[NSMutableArray alloc] init]);

    if (!hitTestData.absoluteLinkURL.isEmpty()) {
        auto absoluteLinkURL = URL({ }, hitTestData.absoluteLinkURL);
        if (!absoluteLinkURL.isEmpty()) {
            if (RetainPtr url = absoluteLinkURL.createNSURL())
                [items addObject:url.get()];
        }
    }

    if (hitTestData.isDownloadableMedia && !hitTestData.absoluteMediaURL.isEmpty()) {
        auto downloadableMediaURL = URL({ }, hitTestData.absoluteMediaURL);
        if (!downloadableMediaURL.isEmpty()) {
            if (RetainPtr url = downloadableMediaURL.createNSURL())
                [items addObject:url.get()];
        }
    }

    bool usePlaceholder = type == ShareMenuItemType::Placeholder;
    if (hitTestData.imageSharedMemory) {
        if (usePlaceholder)
            [items addObject:adoptNS([[NSImage alloc] init]).get()];
        else if (RetainPtr image = createCocoaImageRestrictedToSupportedTypes(protect(*hitTestData.imageSharedMemory)->toNSData().get())) {
            RetainPtr title = hitTestData.imageText.createNSString();
            if (![title length])
                title = WEB_UI_NSSTRING(@"Image", "Fallback title for images in the share sheet");

            auto activityItem = adoptNS([[NSPreviewRepresentingActivityItem alloc] initWithItem:image.get() title:title.get() image:image.get() icon:nil]);
            [items addObject:activityItem.get()];
        }
    }

    if (!m_context.selectedText().isEmpty())
        [items addObject:m_context.selectedText().createNSString().get()];

    if (![items count])
        return nil;

    RetainPtr sharingServicePicker = adoptNS([[NSSharingServicePicker alloc] initWithItems:items.get()]);
    RetainPtr shareMenuItem = [sharingServicePicker standardShareMenuItemRelativeToRect:hitTestData.elementBoundingBox ofView:m_webView.get().get() preferredEdge:NSMinYEdge];

    if (!shareMenuItem)
        return nil;

    if (usePlaceholder) {
        RetainPtr placeholder = adoptNS([[NSMenuItem alloc] initWithTitle:retainPtr([shareMenuItem title]).get() action:@selector(performShare:) keyEquivalent:@""]);
        [placeholder setTarget:[WKMenuTarget sharedMenuTarget]];
#if ENABLE(CONTEXT_MENU_IMAGES_ON_MAC)
        [placeholder _setActionImage:[shareMenuItem _actionImage]];
#endif
        shareMenuItem = WTF::move(placeholder);
    } else
        [shareMenuItem setRepresentedObject:sharingServicePicker.get()];

    [shareMenuItem setIdentifier:_WKMenuItemIdentifierShareMenu];
    return shareMenuItem;
}
#endif

void WebContextMenuProxyMac::showContextMenuWithItems(Vector<Ref<WebContextMenuItem>>&& items)
{
#if ENABLE(SERVICE_CONTROLS)
    if (m_context.isServicesMenu()) {
        ASSERT(items.isEmpty());
        showServicesMenu();
        return;
    }
#endif

    RefPtr page = this->page();
    if (page->contextMenuClient().canShowContextMenu()) {
        page->contextMenuClient().showContextMenu(*page, m_context.menuLocation(), items);
        return;
    }

    ASSERT(items.isEmpty());
    if (!m_menu)
        return;

#if HAVE(APPKIT_GESTURES_SUPPORT)
    if (m_context.inputSource() == WebEventInputSource::Touch) {
        auto webView = m_webView.get();
        NSPoint locationInWindowCoordinates = [webView convertPoint:m_context.menuLocation() toView:nil];
        NSPoint locationInScreenCoordinates = [[webView window] convertPointToScreen:locationInWindowCoordinates];
        RetainPtr screenRelativeContext = [_NSViewMenuContext menuContextWithLocation:locationInScreenCoordinates source:_NSViewMenuRequestSourceTouch];
        [NSMenu _popUpContextMenu:m_menu.get() withContext:screenRelativeContext.get() forView:webView.get() completionBlock:nil];
        return;
    }
#else
    if (m_context.inputSource() == WebEventInputSource::Touch)
        RELEASE_ASSERT_NOT_REACHED();
#endif

    showPlatformContextMenu();
}

void WebContextMenuProxyMac::useContextMenuItems(Vector<Ref<WebContextMenuItem>>&& items)
{
    if (items.isEmpty() || !page() || page()->contextMenuClient().canShowContextMenu()) {
        WebContextMenuProxy::useContextMenuItems(WTF::move(items));
        return;
    }

    usePlatformContextMenuItems(WTF::map(items, [](auto& item) {
        return item->data();
    }));
}

#if ENABLE(CONTEXT_MENU_QR_CODE_DETECTION)
RefPtr<WebCore::ShareableBitmap> WebContextMenuProxyMac::qrCodeBitmap(QRCodeSource source) const
{
    switch (source) {
    case QRCodeSource::Image: return m_context.webHitTestResultData()->imageBitmap;
    case QRCodeSource::NodeSnapshot: return m_context.potentialQRCodeNodeSnapshotImage();
    case QRCodeSource::ViewportSnapshot: return m_context.potentialQRCodeViewportSnapshotImage();
    }
    RELEASE_ASSERT_NOT_REACHED();
}

void WebContextMenuProxyMac::requestQRCodePayload(QRCodeSource source, ContextMenuStringCompletionHandler&& completionHandler)
{
    RefPtr bitmap = qrCodeBitmap(source);
    if (!bitmap)
        return completionHandler(nil);

    RetainPtr image = bitmap->createPlatformImage(DontCopyBackingStore);
    requestPayloadForQRCode(image.get(), WTF::move(completionHandler));
}
#endif

#if ENABLE(IMAGE_ANALYSIS)
void WebContextMenuProxyMac::requestVisualSearchResults(WTF::CompletionHandler<void(bool)>&& completionHandler)
{
    RefPtr page = this->page();
    auto hitTestData = m_context.webHitTestResultData().value();
    if (!page || !hitTestData.imageBitmap)
        return completionHandler(false);

    page->computeHasVisualSearchResults(URL { hitTestData.absoluteImageURL }, *hitTestData.imageBitmap, WTF::move(completionHandler));
}

void WebContextMenuProxyMac::requestCopySubject(WTF::CompletionHandler<void(bool)>&& completionHandler)
{
    RefPtr bitmap = m_context.webHitTestResultData()->imageBitmap;
    if (!bitmap)
        return completionHandler(false);

    RetainPtr image = bitmap->createPlatformImage();
    if (!image)
        return completionHandler(false);

    m_copySubjectResult = nullptr;
    requestBackgroundRemoval(image.get(), [weakPage = WeakPtr { page() }, protectedThis = Ref { *this }, completionHandler = WTF::move(completionHandler)](auto result) mutable {
        if (!result || !weakPage)
            return completionHandler(false);

        protectedThis->m_copySubjectResult = result;
        completionHandler(true);
    });
}
#endif

void WebContextMenuProxyMac::useMenuFromProposedMenu(NSMenu *menu, WebPageProxy& page)
{
    auto menuFromProposedMenu = [this, protectedThis = Ref { *this }](RetainPtr<NSMenu>&& menu) {
        m_menu = WTF::move(menu);
        [m_menu setDelegate:RetainPtr { menuDelegate() }.get()];

        WebContextMenuProxy::useContextMenuItems({ });
    };
    ASSERT(m_context.webHitTestResultData());
    page.contextMenuClient().menuFromProposedMenu(page, menu, m_context, protect(m_userData.object()).get(), WTF::move(menuFromProposedMenu));
}

NSMenu *WebContextMenuProxyMac::platformMenu() const
{
    return m_menu.get();
}

static RetainPtr<NSDictionary> contentsOfContextMenuItem(NSMenuItem *item)
{
    RetainPtr result = adoptNS([[NSMutableDictionary alloc] init]);

    if (item.title.length)
        result.get()[@"title"] = item.title;

    if (item.isSeparatorItem)
        result.get()[@"separator"] = @YES;
    else if (!item.enabled)
        result.get()[@"enabled"] = @NO;

    if (NSInteger indentationLevel = item.indentationLevel)
        result.get()[@"indentationLevel"] = [NSNumber numberWithInteger:indentationLevel];

    if (item.state == NSControlStateValueOn)
        result.get()[@"checked"] = @YES;

    if (RetainPtr<NSArray<NSMenuItem *>> submenuItems = item.submenu.itemArray) {
        RetainPtr children = adoptNS([[NSMutableArray alloc] initWithCapacity:[submenuItems count]]);
        for (NSMenuItem *submenuItem : submenuItems.get())
            [children addObject:contentsOfContextMenuItem(submenuItem).get()];
        result.get()[@"children"] = children.get();
    }

    return result;
}

RetainPtr<NSArray> WebContextMenuProxyMac::platformData() const
{
    RetainPtr result = adoptNS([[NSMutableArray alloc] init]);

    if (RetainPtr<NSArray<NSMenuItem *>> submenuItems = [m_menu itemArray]) {
        RetainPtr children = adoptNS([[NSMutableArray alloc] initWithCapacity:[submenuItems count]]);
        for (NSMenuItem *submenuItem : submenuItems.get())
            [children addObject:contentsOfContextMenuItem(submenuItem).get()];
        [result addObject:@{ @"children": children.get() }];
    }

    return result;
}

WKCaptionStyleMenuController *WebContextMenuProxyMac::captionStyleMenuController()
{
    if (!m_captionStyleMenuController) {
        lazyInitialize(m_captionStyleMenuController, retainPtr([WKCaptionStyleMenuController menuController]));
        [m_captionStyleMenuController setDelegate:RetainPtr { menuDelegate() }.get()];
    }
    return m_captionStyleMenuController.get();
}

WKMenuDelegate *WebContextMenuProxyMac::menuDelegate()
{
    if (!m_menuDelegate)
        lazyInitialize(m_menuDelegate, adoptNS([[WKMenuDelegate alloc] initWithMenuProxy:*this]));
    return m_menuDelegate.get();
}

} // namespace WebKit

#endif // PLATFORM(MAC)
