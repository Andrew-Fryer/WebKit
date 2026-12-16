/*
 * Copyright (C) 2014-2023 Apple Inc. All rights reserved.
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
#import "WKWebViewMac.h"
#import "WKWebViewMacCategories.h"

// FIXME: https://bugs.webkit.org/show_bug.cgi?id=306415
#include "WebKit-Swift.h"

#if PLATFORM(MAC)

#import "AppKitSPI.h"
#import "CompletionHandlerCallChecker.h"
#import "PDFPluginIdentifier.h"
#import "WKAPICast.h"
#import "WKAppKitGestureController.h"
#import "WKClickHighlightController.h"
#import "WKIntelligenceTextEffectCoordinator.h"
#import "WKTextFinderClient.h"
#import "WKWebViewConfigurationPrivate.h"
#import "WebBackForwardList.h"
#import "WebFrameProxy.h"
#import "WebPageProxy.h"
#import "WebPreferences.h"
#import "WebProcessProxy.h"
#import "WebViewImpl.h"
#import "_WKFrameHandleInternal.h"
#import "_WKHitTestResultInternal.h"
#import "_WKWarningView.h"
#import <WebCore/CGWindowUtilities.h>
#import <WebCore/CornerRadii.h>
#import <WebCore/FloatPoint.h>
#import <WebCore/FrameIdentifier.h>
#import <WebCore/LegacyNSPasteboardTypes.h>
#import <WebKit/WKUIDelegatePrivate.h>
#import <pal/spi/mac/NSTextFinderSPI.h>
#import <pal/spi/mac/NSTextInputContextSPI.h>
#import <pal/spi/mac/NSViewSPI.h>
#import <wtf/StdLibExtras.h>
#import <wtf/cocoa/RuntimeApplicationChecksCocoa.h>
#import <wtf/cocoa/TypeCastsCocoa.h>

NODELETE static WebCore::FloatBoxExtent coreBoxExtentsFromEdgeInsets(NSEdgeInsets insets)
{
    return {
        static_cast<float>(insets.top),
        static_cast<float>(insets.right),
        static_cast<float>(insets.bottom),
        static_cast<float>(insets.left)
    };
}

// FIXME: Move these to Swift when Swift can write through an NSRangePointer without `unsafe` and an `@objc @implementation` extension adds its category's protocols to the class's run-time metadata.
@implementation WKWebView (WKImplementationMacTextInput)

- (NSAttributedString *)attributedSubstringForProposedRange:(NSRange)nsRange actualRange:(NSRangePointer)actualRange
{
    return _impl->attributedSubstringForProposedRange(nsRange, actualRange);
}

- (NSRect)firstRectForCharacterRange:(NSRange)theRange actualRange:(NSRangePointer)actualRange
{
    return _impl->firstRectForCharacterRange(theRange, actualRange);
}

@end

// FIXME: Move these to Swift when an `@objc @implementation` extension can implement part of a category.
@implementation WKWebView (WKPrivateMacCxx)

- (WKPageRef)_pageRefForTransitionToWKWebView
{
    return toAPI(_page.get());
}

// FIXME: Move this to Swift when an Objective-C exception can unwind through a Swift frame.
- (void)_setObscuredContentInsets:(NSEdgeInsets)insets immediate:(BOOL)immediate
{
    if (insets.top < 0 || insets.left < 0 || insets.bottom < 0 || insets.right < 0) {
        [NSException raise:NSInvalidArgumentException format:@"Obscured insets cannot be negative: {%f, %f, %f, %f}", insets.top, insets.left, insets.bottom, insets.right];
        return;
    }

#if ENABLE(CONTENT_INSET_BACKGROUND_FILL)
    _impl->setClientImplicitlyRequestedTopScrollPocket();
#endif

    _impl->setObscuredContentInsets(coreBoxExtentsFromEdgeInsets(insets));

    if (immediate)
        _impl->flushPendingObscuredContentInsetChanges();
}

// FIXME: Move this to Swift when an Objective-C exception can unwind through a Swift frame.
- (NSPrintOperation *)_printOperationWithPrintInfo:(NSPrintInfo *)printInfo
{
    return [self printOperationWithPrintInfo:printInfo];
}

@end

// FIXME: Move these to Swift when an Objective-C exception can unwind through a Swift frame.
@implementation WKWebView (WKIBActions)

- (BOOL)validateUserInterfaceItem:(id<NSValidatedUserInterfaceItem>)item
{
    SEL action = item.action;

    if (action == @selector(goBack:))
        return !!_page->backForwardList().backItem();

    if (action == @selector(goForward:))
        return !!_page->backForwardList().forwardItem();

    if (action == @selector(stopLoading:)) {
        // FIXME: Return no if we're stopped.
        return YES;
    }

    if (action == @selector(reload:) || action == @selector(reloadFromOrigin:)) {
        // FIXME: Return no if we're loading.
        return YES;
    }

    return _impl->validateUserInterfaceItem(static_cast<NSObject<NSValidatedUserInterfaceItem> *>(item));
}

- (IBAction)goBack:(id)sender
{
    [self goBack];
}

- (IBAction)goForward:(id)sender
{
    [self goForward];
}

- (IBAction)reload:(id)sender
{
    [self reload];
}

- (IBAction)reloadFromOrigin:(id)sender
{
    [self reloadFromOrigin];
}

- (IBAction)stopLoading:(id)sender
{
    _page->stopLoading();
}

@end

@interface WKWebView (WKImplementationMacCxx)
@end

#if ENABLE(SCROLL_POCKET_IN_FULLSCREEN)
// FIXME: Remove this when this file sees the Swift declaration of the selector.
@interface WKWebView (WKImplementationMacSwiftSelectors)
- (void)setFullScreenTitlebarOverlayHeight:(CGFloat)fullScreenTitlebarOverlayHeight;
@end
#endif

// FIXME: Move these to Swift when an `@objc @implementation` extension can implement part of a category.
@implementation WKWebView (WKImplementationMacCxx)

- (void)_setSemanticContext:(NSViewSemanticContext)semanticContext
{
    auto wasUsingFormSemanticContext = _impl && _impl->useFormSemanticContext();

    [super _setSemanticContext:semanticContext];

    if (!_impl)
        return;

    if (wasUsingFormSemanticContext != _impl->useFormSemanticContext())
        _impl->semanticContextDidChange();
}

- (void)setUserInterfaceLayoutDirection:(NSUserInterfaceLayoutDirection)userInterfaceLayoutDirection
{
    [super setUserInterfaceLayoutDirection:userInterfaceLayoutDirection];
    if (_impl)
        _impl->setUserInterfaceLayoutDirection(userInterfaceLayoutDirection);
}

// FIXME: Move these to Swift when Swift can override a method AppKit calls on any thread without making it `nonisolated`.
- (NSSize)intrinsicContentSize
{
    return NSSizeFromCGSize(_impl->intrinsicContentSize());
}

- (void)drawRect:(NSRect)rect
{
    _impl->drawRect(NSRectToCGRect(rect));
}

- (BOOL)isOpaque
{
    return _impl->isOpaque();
}

- (void)updateLayer
{
    _impl->updateLayer();
}

#if ENABLE(DRAG_SUPPORT)
ALLOW_DEPRECATED_IMPLEMENTATIONS_BEGIN
- (void)draggedImage:(NSImage *)image endedAt:(NSPoint)endPoint operation:(NSDragOperation)operation
ALLOW_DEPRECATED_IMPLEMENTATIONS_END
{
    _impl->draggedImage(image, NSPointToCGPoint(endPoint), operation);
}

- (NSView *)_hitTest:(NSPoint *)point dragTypes:(NSSet *)types
{
    return _impl->hitTestForDragTypes(NSPointToCGPoint(*point), types);
}
#endif // ENABLE(DRAG_SUPPORT)

#if HAVE(NSVIEW_CORNER_CONFIGURATION)

ALLOW_NEW_API_WITHOUT_GUARDS_BEGIN
- (NSViewCornerConfiguration *)_cornerConfiguration
{
    if (self.enclosingScrollView)
        return [super _cornerConfiguration];

    // Newer SDKs type this parameter as NSViewCornerRadius, but it must receive an _NSCornerRadius.
    SUPPRESS_MEMORY_UNSAFE_CAST return [NSViewCornerConfiguration configurationWithRadius:(id)_NSCornerRadius.containerConcentricRadius];
}
ALLOW_NEW_API_WITHOUT_GUARDS_END

#endif

- (NSTrackingRectTag)addTrackingRect:(NSRect)rect owner:(id)owner userData:(void *)data assumeInside:(BOOL)assumeInside
{
    return _impl->addTrackingRect(NSRectToCGRect(rect), owner, data, assumeInside);
}

- (NSTrackingRectTag)_addTrackingRect:(NSRect)rect owner:(id)owner userData:(void *)data assumeInside:(BOOL)assumeInside useTrackingNum:(int)tag
{
    return _impl->addTrackingRectWithTrackingNum(NSRectToCGRect(rect), owner, data, assumeInside, tag);
}

- (void)_addTrackingRects:(NSRect *)rawRects owner:(id)owner userDataList:(void **)userDataList assumeInsideList:(BOOL *)assumeInsideList trackingNums:(NSTrackingRectTag *)trackingNums count:(int)count
{
    auto nsRects = unsafeMakeSpan(rawRects, count);
    auto cgRects = WTF::map(nsRects, [](auto& nsRect) {
        return NSRectToCGRect(nsRect);
    });
    _impl->addTrackingRectsWithTrackingNums(cgRects, owner, userDataList, assumeInsideList, trackingNums);
}

- (void)_removeTrackingRects:(NSTrackingRectTag *)tags count:(int)count
{
    if (!_impl)
        return;
    _impl->removeTrackingRects(unsafeMakeSpan(tags, count));
}

ALLOW_DEPRECATED_IMPLEMENTATIONS_BEGIN
- (void)renewGState
ALLOW_DEPRECATED_IMPLEMENTATIONS_END
{
#if ENABLE(SCREEN_TIME)
    [self _updateScreenTimeViewGeometry];
#endif

    if (_impl)
        _impl->renewGState();
    [super renewGState];
}

ALLOW_DEPRECATED_IMPLEMENTATIONS_BEGIN
- (NSArray<NSString *> *)accessibilityParameterizedAttributeNames
ALLOW_DEPRECATED_IMPLEMENTATIONS_END
{
    RetainPtr<NSArray<NSString *>> names = [super accessibilityParameterizedAttributeNames];
    return [names arrayByAddingObject:@"AXConvertRelativeFrame"];
}

- (void)shareSheetDidDismiss:(WKShareSheet *)shareSheet
{
    _impl->shareSheetDidDismiss(shareSheet);
}

- (id)accessibilityFocusedUIElement
{
    return _impl->accessibilityFocusedUIElement().autorelease();
}

ALLOW_DEPRECATED_IMPLEMENTATIONS_BEGIN
- (BOOL)accessibilityIsIgnored
ALLOW_DEPRECATED_IMPLEMENTATIONS_END
{
    return _impl->accessibilityIsIgnored();
}

- (id)accessibilityHitTest:(NSPoint)point
{
    return _impl->accessibilityHitTest(NSPointToCGPoint(point)).autorelease();
}

ALLOW_DEPRECATED_IMPLEMENTATIONS_BEGIN
- (id)accessibilityAttributeValue:(NSString *)attribute
ALLOW_DEPRECATED_IMPLEMENTATIONS_END
{
    return _impl->accessibilityAttributeValue(attribute).autorelease();
}

ALLOW_DEPRECATED_IMPLEMENTATIONS_BEGIN
- (id)accessibilityAttributeValue:(NSString *)attribute forParameter:(id)parameter
ALLOW_DEPRECATED_IMPLEMENTATIONS_END
{
    return _impl->accessibilityAttributeValue(attribute, parameter).autorelease();
}

ALLOW_DEPRECATED_IMPLEMENTATIONS_BEGIN
- (NSArray *)namesOfPromisedFilesDroppedAtDestination:(NSURL *)dropDestination
ALLOW_DEPRECATED_IMPLEMENTATIONS_END
{
    return _impl->namesOfPromisedFilesDroppedAtDestination(dropDestination).autorelease();
}

- (void)findMatchesForString:(NSString *)targetString relativeToMatch:(id<NSTextFinderAsynchronousDocumentFindMatch>)relativeMatch findOptions:(NSTextFinderAsynchronousDocumentFindOptions)findOptions maxResults:(NSUInteger)maxResults resultCollector:(void (^)(NSArray *matches, BOOL didWrap))resultCollector
{
    [protect([self _ensureTextFinderClient]) findMatchesForString:targetString relativeToMatch:relativeMatch findOptions:findOptions maxResults:maxResults resultCollector:resultCollector];
}

- (void)replaceMatches:(NSArray *)matches withString:(NSString *)replacementString inSelectionOnly:(BOOL)selectionOnly resultCollector:(void (^)(NSUInteger replacementCount))resultCollector
{
    [protect([self _ensureTextFinderClient]) replaceMatches:matches withString:replacementString inSelectionOnly:selectionOnly resultCollector:resultCollector];
}

- (void)scrollFindMatchToVisible:(id<NSTextFinderAsynchronousDocumentFindMatch>)match
{
    [protect([self _ensureTextFinderClient]) scrollFindMatchToVisible:match];
}

- (void)getSelectedText:(void (^)(NSString *selectedTextString))completionHandler
{
    [protect([self _ensureTextFinderClient]) getSelectedText:completionHandler];
}

- (void)selectFindMatch:(id<NSTextFinderAsynchronousDocumentFindMatch>)findMatch completionHandler:(void (^)(void))completionHandler
{
    [protect([self _ensureTextFinderClient]) selectFindMatch:findMatch completionHandler:completionHandler];
}

- (BOOL)respondsToSelector:(SEL)selector
{
#if ENABLE(SCROLL_POCKET_IN_FULLSCREEN)
    if (selector == @selector(setFullScreenTitlebarOverlayHeight:)) {
        // The top scroll pocket is suppressed while in element fullscreen, so we must not claim to
        // draw our own pocket behind the titlebar; otherwise AppKit removes its titlebar backdrop
        // and the revealed titlebar becomes translucent.
        if (_impl && _impl->isInElementFullScreenWindow())
            return NO;
        return [self _scrollPocketInFullscreenEnabled];
    }
#endif
    return [super respondsToSelector:selector];
}

ALLOW_DEPRECATED_IMPLEMENTATIONS_BEGIN
- (NSString *)view:(NSView *)view stringForToolTip:(NSToolTipTag)tag point:(NSPoint)point userData:(void *)data
ALLOW_DEPRECATED_IMPLEMENTATIONS_END
{
    return _impl->stringForToolTip(tag);
}

@end

#if ENABLE(TWO_PHASE_CLICKS)

// FIXME: Move these to Swift when Swift can implement a method with a C++ type in its selector.
@implementation WKWebView (TwoPhaseClicksCxx)

- (void)_didNotHandleTapAsClick:(const WebCore::IntPoint&)point
{
    if (RetainPtr gestureController = _impl->appKitGestureController())
        [gestureController didNotHandleTapAsClickAtPoint:point];
}

- (void)_didGetTapHighlightGeometries:(WebKit::TapIdentifier)requestID color:(const WebCore::Color&)color quads:(const Vector<WebCore::FloatQuad>&)highlightedQuads cornerRadii:(WebCore::CornerRadii&&)cornerRadii nodeHasBuiltInClickHandling:(BOOL)nodeHasBuiltInClickHandling
{
    RetainPtr gestureController = _impl->appKitGestureController();
    if (!gestureController)
        return;

    RELEASE_LOG(ViewGestures, "[pageProxyID=%llu] %s: Received tap highlight for request %llu, nodeHasBuiltInClickHandling=%d", _page->logIdentifier(), __PRETTY_FUNCTION__, requestID.toUInt64(), nodeHasBuiltInClickHandling);

    [protect([gestureController clickHighlightController]) didReceiveHighlightForRequest:requestID color:color quads:highlightedQuads cornerRadii:WTF::move(cornerRadii) nodeHasBuiltInClickHandling:nodeHasBuiltInClickHandling];
}

- (void)_disableDoubleTapGesturesDuringTapIfNecessary:(WebKit::TapIdentifier)requestID
{
    if (RetainPtr gestureController = _impl->appKitGestureController())
        [gestureController disableDoubleTapGesturesDuringTapIfNecessaryForRequest:requestID.toUInt64()];
}

- (void)_handleSmartMagnificationInformationForPotentialTap:(WebKit::TapIdentifier)requestID renderRect:(const WebCore::FloatRect&)renderRect fitEntireRect:(BOOL)fitEntireRect viewportMinimumScale:(double)viewportMinimumScale viewportMaximumScale:(double)viewportMaximumScale nodeIsRootLevel:(BOOL)nodeIsRootLevel nodeIsPluginElement:(BOOL)nodeIsPluginElement
{
}

@end

#endif // ENABLE(TWO_PHASE_CLICKS)

// FIXME: Move these to Swift when WKWebView's instance variables are declared in Swift and Swift can implement a method with a C++ type in its selector.
@implementation WKWebView (WKInternalMacCxx)

- (id)_web_superAccessibilityAttributeValue:(NSString *)attribute
{
ALLOW_DEPRECATED_DECLARATIONS_BEGIN
    return [super accessibilityAttributeValue:attribute];
ALLOW_DEPRECATED_DECLARATIONS_END
}

#pragma mark - QLPreviewPanelController

// FIXME: Move these to Swift when Swift can find the forward-declared QLPreviewPanel and importing the QuickLook SPI keeps QuickLookUI soft linked.
- (BOOL)acceptsPreviewPanelControl:(QLPreviewPanel *)panel
{
    return _impl->acceptsPreviewPanelControl(panel);
}

- (void)beginPreviewPanelControl:(QLPreviewPanel *)panel
{
    _impl->beginPreviewPanelControl(panel);
}

- (void)endPreviewPanelControl:(QLPreviewPanel *)panel
{
    _impl->endPreviewPanelControl(panel);
}

#if ENABLE(DRAG_SUPPORT)
#if ENABLE(DRAG_SOURCE_CUSTOMIZATION)
- (void)_web_draggingItemsForDraggingItem:(NSDraggingItem *)draggingItem atLocation:(NSPoint)viewLocation completionHandler:(void (^)(NSArray<NSDraggingItem *> *draggingItems))completionHandler
{
    RetainPtr uiDelegate = static_cast<id<WKUIDelegatePrivate>>([self UIDelegate]);
    if (![uiDelegate respondsToSelector:@selector(_webView:draggingItemsForDraggingItem:atLocation:completionHandler:)]) {
        completionHandler(nil);
        return;
    }
    [uiDelegate _webView:self draggingItemsForDraggingItem:draggingItem atLocation:viewLocation completionHandler:makeBlockPtr([completionHandler = makeBlockPtr(completionHandler), checker = WebKit::CompletionHandlerCallChecker::create(uiDelegate, @selector(_webView:draggingItemsForDraggingItem:atLocation:completionHandler:))](NSArray<NSDraggingItem *> *draggingItems) {
        if (checker->completionHandlerHasBeenCalled())
            return;
        checker->didCallCompletionHandler();
        completionHandler(draggingItems);
    }).get()];
}
#endif
#endif

- (id)_web_immediateActionAnimationControllerForHitTestResultInternal:(API::HitTestResult*)hitTestResult withType:(uint32_t)type userData:(API::Object*)userData
{
    RetainPtr data = userData ? static_cast<id<NSSecureCoding>>(userData->wrapper()) : nil;
    return [self _immediateActionAnimationControllerForHitTestResult:protect(wrapper(*hitTestResult)).get() withType:(_WKImmediateActionType)type userData:data.get()];
}

- (void)_web_didChangeContentSize:(NSSize)newSize
{
    _lastContentSize = newSize;
}

- (BOOL)_web_hasActiveIntelligenceTextEffects
{
#if ENABLE(WRITING_TOOLS)
    return [_intelligenceTextEffectCoordinator hasActiveEffects];
#else
    return NO;
#endif
}

- (void)_web_suppressContentRelativeChildViews
{
#if ENABLE(WRITING_TOOLS)
    [_intelligenceTextEffectCoordinator hideEffectsWithCompletionHandler:^{ }];
#endif
}

- (void)_web_restoreContentRelativeChildViews
{
#if ENABLE(WRITING_TOOLS)
    [_intelligenceTextEffectCoordinator showEffectsWithCompletionHandler:^{ }];
#endif
}

- (WKTextFinderClient *)_ensureTextFinderClient
{
    if (!_textFinderClient)
        _textFinderClient = adoptNS([[WKTextFinderClient alloc] initWithWebView:self usePlatformFindUI:_usePlatformFindUI]);
    return _textFinderClient.get();
}

- (void)_clearTextFinderClient
{
    if (_textFinderClient)
        [self _hideFindUI];
    _textFinderClient = nil;
}

#if HAVE(NSWINDOW_SNAPSHOT_READINESS_HANDLER)

- (BOOL)_hasWindowSnapshotReadinessHandler
{
    return !!_windowSnapshotReadinessHandler;
}

- (void)_setWindowSnapshotReadinessHandler:(void (^)(void))handler
{
    _windowSnapshotReadinessHandler = makeBlockPtr(handler);
}

#endif

- (void)_recalculateViewportSizesForCurrentViewportInsets
{
    [self _recalculateViewportSizesWithMinimumViewportInset:_minimumViewportInset maximumViewportInset:_maximumViewportInset throwOnInvalidInput:NO];
}

#if ENABLE(MULTI_REPRESENTATION_HEIC)

- (BOOL)_multiRepresentationHEICInsertionEnabledForSwift
{
    return [_configuration _multiRepresentationHEICInsertionEnabled];
}

#endif

#if ENABLE(CONTENT_INSET_BACKGROUND_FILL)

- (BOOL)_preferSolidColorHardPocketRequestedByClient
{
    return _preferSolidColorHardPocketReasons.contains(WebKit::PreferSolidColorHardPocketReason::RequestedByClient);
}

#endif

- (BOOL)_storedUsePlatformFindUI
{
    return _usePlatformFindUI;
}

- (void)_setStoredUsePlatformFindUI:(BOOL)usePlatformFindUI
{
    _usePlatformFindUI = usePlatformFindUI;
}

- (NSColor *)_storedOverrideTopScrollEdgeEffectColor
{
    return _overrideTopScrollEdgeEffectColor.get();
}

- (void)_setStoredOverrideTopScrollEdgeEffectColor:(NSColor *)color
{
    _overrideTopScrollEdgeEffectColor = adoptNS(color.copy);
}

@end

WebKit::WebFrameProxy* webFrameProxyForFrameHandle(_WKFrameHandle *frameHandle)
{
    return RefPtr { WebKit::WebFrameProxy::webFrame(frameHandle->_frameHandle->frameID()) }.leakRef();
}

@implementation WKWebView (WKWindowSnapshot)
- (NSImage *)_windowSnapshotInRect:(CGRect)rect withOptions:(CGWindowImageOption)options
{
    RetainPtr snapshot = WebCore::cgWindowListCreateImage(rect, kCGWindowListOptionIncludingWindow, (CGSWindowID)[[self window] windowNumber], options);
    if (!snapshot)
        return nil;

    SUPPRESS_RETAINPTR_CTOR_ADOPT return [[NSImage alloc] initWithCGImage:snapshot.get() size:NSZeroSize];
}
@end

#endif // PLATFORM(MAC)
