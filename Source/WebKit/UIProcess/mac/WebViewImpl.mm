/*
 * Copyright (C) 2015-2026 Apple Inc. All rights reserved.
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
#import "WebViewImpl.h"
#import "WebViewImplHelperClasses.h"

// FIXME: https://bugs.webkit.org/show_bug.cgi?id=306415
#include "WebKit-Swift.h"

#if PLATFORM(MAC)

#import "APIAttachment.h"
#import "APILegacyContextHistoryClient.h"
#import "APINavigation.h"
#import "APIPageConfiguration.h"
#import "AppKitSPI.h"
#import "CoreTextHelpers.h"
#import "FrameProcess.h"
#import "FullscreenClient.h"
#import "InsertTextOptions.h"
#import "Logging.h"
#import "NativeWebGestureEvent.h"
#import "NativeWebKeyboardEvent.h"
#import "NativeWebMouseEvent.h"
#import "NativeWebWheelEvent.h"
#import "NetworkProcessMessages.h"
#import "PDFAccessibilityDisplayModeState.h"
#import "PDFPluginIdentifier.h"
#import "PageClient.h"
#import "PageClientImplMac.h"
#import "PasteboardTypes.h"
#import "PickerDismissalReason.h"
#import "PlatformFontInfo.h"
#import "PlatformWritingToolsUtilities.h"
#import "PlaybackSessionManagerProxy.h"
#import "RemoteLayerTreeDrawingAreaProxyMac.h"
#import "RemoteObjectRegistry.h"
#import "RemoteObjectRegistryMessages.h"
#import "RemoteScrollingCoordinatorProxy.h"
#import "TextChecker.h"
#import "TextCheckerState.h"
#import "TransientZoomState.h"
#import "UIGamepadProvider.h"
#import "UndoOrRedo.h"
#import "ViewGestureController.h"
#import "WKAlternatePDFHUDView.h"
#import "WKAppKitGestureController.h"
#import "WKAppKitGestureControllerCxxSupport.h"
#import "WKDefaultPDFHUDView.h"
#if ENABLE(DOCUMENT_PIP)
#import "WKDocumentPictureInPictureWindowController.h"
#endif
#import "WKEditCommand.h"
#import "WKErrorInternal.h"
#import "WKFullScreenWindowController.h"
#import "WKImmediateActionController.h"
#import "WKNSURLExtras.h"
#import "WKPrintingView.h"
#import "WKQuickLookPreviewController.h"
#import "WKRevealItemPresenter.h"
#import "WKTextAnimationManagerMac.h"
#import "WKTextEffectManager.h"
#import "WKTextPlaceholder.h"
#import "WKTextSelectionController.h"
#import "WKViewLayoutStrategy.h"
#import "WKWebViewConfigurationInternal.h"
#import "WKWebViewInternal.h"
#import "WKWebViewMac.h"
#import "WKWebViewPrivateForTestingMac.h"
#import "WebBackForwardList.h"
#import <WebCore/ColorSpace.h>
#import "WebEditCommandProxy.h"
#import "WebEventFactory.h"
#import "WebFrameProxy.h"
#import "WebInspectorUIProxy.h"
#import "WebPageMessages.h"
#import "WebPageProxy.h"
#import "WebProcessPool.h"
#import "WebProcessProxy.h"
#import "_WKCaptionStyleMenuController.h"
#import "_WKDragActionsInternal.h"
#import "_WKRemoteObjectRegistryInternal.h"
#import "_WKThumbnailViewInternal.h"
#import "_WKWarningView.h"
#import "_WKWebViewTextInputNotifications.h"
#import <Carbon/Carbon.h>
#import <UniformTypeIdentifiers/UniformTypeIdentifiers.h>
#import <WebCore/AXObjectTypes.h>
#import <WebCore/ActivityState.h>
#import <WebCore/AttributedString.h>
#import <WebCore/BitmapImage.h>
#import <WebCore/CGWindowUtilities.h>
#import <WebCore/CaretRectComputation.h>
#import <WebCore/CharacterRange.h>
#import <WebCore/ColorMac.h>
#import <WebCore/ColorSerialization.h>
#import <WebCore/CompositionHighlight.h>
#import <WebCore/DataDetectorElementInfo.h>
#import <WebCore/DiagnosticLoggingClient.h>
#import <WebCore/DictionaryLookup.h>
#import <WebCore/DigitalCredentialsRequestData.h>
#import <WebCore/DragData.h>
#import <WebCore/DragItem.h>
#import <WebCore/Editor.h>
#import <WebCore/FixedContainerEdges.h>
#import <WebCore/FloatRect.h>
#import <WebCore/FontAttributeChanges.h>
#import <WebCore/FontAttributes.h>
#import <WebCore/FrameIdentifier.h>
#import <WebCore/ImageAdapter.h>
#import <WebCore/LegacyNSPasteboardTypes.h>
#import <WebCore/LoaderNSURLExtras.h>
#import <WebCore/LocalizedStrings.h>
#import <WebCore/NodeHTMLConverter.h>
#import <WebCore/NowPlayingInfo.h>
#import <WebCore/Pasteboard.h>
#import <WebCore/PlatformDynamicRangeLimitCocoa.h>
#import <WebCore/PlatformEventFactoryMac.h>
#import <WebCore/PlatformPlaybackSessionInterface.h>
#import <WebCore/PlatformScreen.h>
#import <WebCore/PlaybackSessionInterfaceMac.h>
#import <WebCore/PromisedAttachmentInfo.h>
#import <WebCore/ReferrerPolicy.h>
#import <WebCore/ResolvedCaptionDisplaySettingsOptions.h>
#import <WebCore/SelectionType.h>
#import <WebCore/ShareableBitmap.h>
#import <WebCore/Site.h>
#import <WebCore/TextAlternativeWithRange.h>
#import <WebCore/TextRecognitionResult.h>
#import <WebCore/TextUndoInsertionMarkupMac.h>
#import <WebCore/TranslationContextMenuInfo.h>
#import <WebCore/WebActionDisablingCALayerDelegate.h>
#import <WebCore/WebCoreCALayerExtras.h>
#import <WebCore/WebCoreFullScreenPlaceholderView.h>
#import <WebCore/WebCoreFullScreenWindow.h>
#import <WebCore/WebCoreNSFontManagerExtras.h>
#import <WebCore/WebPlaybackControlsManager.h>
#import <WebCore/WebTextIndicatorLayer.h>
#import <WebKit/WKShareSheet.h>
#import <WebKit/WKWebViewPrivate.h>
#import <WebKit/WebBackForwardList.h>
#import <pal/HysteresisActivity.h>
#import <pal/spi/cg/CoreGraphicsSPI.h>
#import <pal/spi/cocoa/AVKitSPI.h>
#import <pal/spi/cocoa/NSAccessibilitySPI.h>
#import <pal/spi/cocoa/NSTouchBarSPI.h>
#import <pal/spi/cocoa/VisionKitCoreSPI.h>
#import <pal/spi/cocoa/WritingToolsSPI.h>
#import <pal/spi/cocoa/WritingToolsUISPI.h>
#import <pal/spi/mac/LookupSPI.h>
#import <pal/spi/mac/NSAppearanceSPI.h>
#import <pal/spi/mac/NSApplicationSPI.h>
#import <pal/spi/mac/NSImmediateActionGestureRecognizerSPI.h>
#import <pal/spi/mac/NSMenuSPI.h>
#import <pal/spi/mac/NSPasteboardSPI.h>
#import <pal/spi/mac/NSScrollerImpSPI.h>
#import <pal/spi/mac/NSSpellCheckerSPI.h>
#import <pal/spi/mac/NSTextFinderSPI.h>
#import <pal/spi/mac/NSTextInputContextSPI.h>
#import <pal/spi/mac/NSViewSPI.h>
#import <pal/spi/mac/NSWindowSPI.h>
#import <ranges>
#import <sys/stat.h>
#import <wtf/BlockObjCExceptions.h>
#import <wtf/Borrow.h>
#import <wtf/FileSystem.h>
#import <wtf/NeverDestroyed.h>
#import <wtf/ProcessPrivilege.h>
#import <wtf/SetForScope.h>
#import <wtf/SoftLinking.h>
#import <wtf/StringPrintStream.h>
#import <wtf/TZoneMallocInlines.h>
#import <wtf/cf/TypeCastsCF.h>
#import <wtf/cocoa/RuntimeApplicationChecksCocoa.h>
#import <wtf/cocoa/TypeCastsCocoa.h>
#import <wtf/cocoa/VectorCocoa.h>
#import <wtf/darwin/DispatchExtras.h>
#import <wtf/text/MakeString.h>
#import <wtf/text/TextStream.h>

#if ENABLE(WEB_AUTHN)
#import <WebKit/WKDigitalCredentialsPicker.h>
#endif

#if ENABLE(MEDIA_SESSION_COORDINATOR)
#include "MediaSessionCoordinatorProxyPrivate.h"
#endif

#if ENABLE(AX_CUSTOM_COLOR_MODE)
#import <WebKitAdditions/AXCustomColorModePreferencesController.h>
#endif

#import "AppKitSoftLink.h"
#import <pal/cocoa/RevealSoftLink.h>
#import <pal/cocoa/ScreenTimeSoftLink.h>
#import <pal/cocoa/TranslationUIServicesSoftLink.h>
#import <pal/cocoa/VisionKitCoreSoftLink.h>
#import <pal/cocoa/WritingToolsUISoftLink.h>
#import <pal/mac/DataDetectorsSoftLink.h>

#if HAVE(TOUCH_BAR) && ENABLE(WEB_PLAYBACK_CONTROLS_MANAGER)
SOFT_LINK_FRAMEWORK(AVKit)
SOFT_LINK_CLASS(AVKit, AVTouchBarPlaybackControlsProvider)
SOFT_LINK_CLASS(AVKit, AVTouchBarScrubber)

static NSString * const WKMediaExitFullScreenItem = @"WKMediaExitFullScreenItem";
#endif // HAVE(TOUCH_BAR) && ENABLE(WEB_PLAYBACK_CONTROLS_MANAGER)

@interface NSApplication ()
- (BOOL)isSpeaking;
- (void)speakString:(NSString *)string;
- (void)stopSpeaking:(id)sender;
@end

#if HAVE(TOUCH_BAR) && ENABLE(WEB_PLAYBACK_CONTROLS_MANAGER)
// FIXME: Remove this once -setCanShowMediaSelectionButton: is declared in an SDK used by Apple's buildbot.
@interface AVTouchBarScrubber ()
- (void)setCanShowMediaSelectionButton:(BOOL)canShowMediaSelectionButton;
@end
#endif

namespace WebKit {

RetainPtr<NSResponder> WebViewImplResponderChainLinks::nextResponder(NSResponder *responder)
{
    return [responder nextResponder];
}

} // namespace WebKit

@implementation WKPromisedAttachmentContext

- (instancetype)initWithIdentifier:(NSString *)identifier fileName:(NSString *)fileName
{
    if (!(self = [super init]))
        return nil;

    _fileName = fileName;
    _attachmentIdentifier = identifier;
    return self;
}

- (NSString *)fileName
{
    return _fileName.get();
}

- (NSString *)attachmentIdentifier
{
    return _attachmentIdentifier.get();
}

@end

#if HAVE(TOUCH_BAR)

@interface WKTextTouchBarItemControllerBase (WKTextTouchBarItemActions)
- (void)_wkChangeTextStyle:(id)sender;
- (void)_wkChangeTextAlignment:(id)sender;
- (void)_wkChangeColor:(id)sender;
@end

@implementation WKTextTouchBarItemControllerBase {
    RetainPtr<NSViewController> _textListTouchBarViewController;
}

- (NSTouchBarItem *)itemForIdentifier:(NSString *)identifier
{
    RetainPtr item = [super itemForIdentifier:identifier];
    BOOL isTextFormatItem = [identifier isEqualToString:NSTouchBarItemIdentifierTextFormat];

    if (isTextFormatItem || [identifier isEqualToString:NSTouchBarItemIdentifierTextStyle])
        self.textStyle.action = @selector(_wkChangeTextStyle:);

    if (isTextFormatItem || [identifier isEqualToString:NSTouchBarItemIdentifierTextAlignment])
        self.textAlignments.action = @selector(_wkChangeTextAlignment:);

    RetainPtr<NSColorPickerTouchBarItem> colorPickerItem;
    if ([identifier isEqualToString:NSTouchBarItemIdentifierTextColorPicker])
        colorPickerItem = dynamic_objc_cast<NSColorPickerTouchBarItem>(item.get());
    if (isTextFormatItem)
        colorPickerItem = self.colorPickerItem;
    if (colorPickerItem) {
        colorPickerItem.get().target = self;
        colorPickerItem.get().action = @selector(_wkChangeColor:);
        colorPickerItem.get().showsAlpha = NO;
        colorPickerItem.get().allowedColorSpaces = @[ [NSColorSpace sRGBColorSpace] ];
    }

    return item.autorelease();
}

- (NSViewController *)textListViewController
{
    if (!_textListTouchBarViewController)
        _textListTouchBarViewController = [self makeTextListTouchBarViewController];
    return _textListTouchBarViewController.get();
}

- (NSViewController *)makeTextListTouchBarViewController
{
    return nil;
}

@end

#endif // HAVE(TOUCH_BAR)


#if ENABLE(IMAGE_ANALYSIS)

@interface WKImageAnalysisOverlayViewDelegate : NSObject<VKCImageAnalysisOverlayViewDelegate>
- (instancetype)initWithWebViewImpl:(WebKit::WebViewImpl&)impl;
@end

@implementation WKImageAnalysisOverlayViewDelegate {
    WeakPtr<WebKit::WebViewImpl> _impl;
    WeakObjCPtr<VKCImageAnalysisOverlayView> _overlayView;
    WeakObjCPtr<NSResponder> _lastOverlayResponderView;
}

static void* imageOverlayObservationContext = &imageOverlayObservationContext;

- (instancetype)initWithWebViewImpl:(WebKit::WebViewImpl&)impl
{
    if (!(self = [super init]))
        return nil;

    _impl = impl;
    _overlayView = RetainPtr { impl.imageAnalysisOverlayView() }.get();
    [_overlayView.get() addObserver:self forKeyPath:@"hasActiveTextSelection" options:NSKeyValueObservingOptionOld | NSKeyValueObservingOptionNew context:imageOverlayObservationContext];
    return self;
}

- (void)dealloc
{
    [_overlayView.get() removeObserver:self forKeyPath:@"hasActiveTextSelection"];
    [super dealloc];
}

- (void)observeValueForKeyPath:(NSString *)keyPath ofObject:(id)object change:(NSDictionary *)change context:(void *)context
{
    if (context != imageOverlayObservationContext)
        return;

    BOOL oldHasActiveTextSelection = [change[NSKeyValueChangeOldKey] boolValue];
    BOOL newHasActiveTextSelection = [change[NSKeyValueChangeNewKey] boolValue];
    RetainPtr webView = _impl ? CheckedPtr { _impl }->view() : nil;
    RetainPtr<NSResponder> currentResponder = webView.get().window.firstResponder;
    if (oldHasActiveTextSelection && !newHasActiveTextSelection) {
        if (self.firstResponderIsInsideImageOverlay) {
            _lastOverlayResponderView = currentResponder.get();
            [retainPtr(webView.get().window) makeFirstResponder:webView.get()];
        }
    } else if (!oldHasActiveTextSelection && newHasActiveTextSelection) {
        if (RetainPtr lastOverlayResponderView = _lastOverlayResponderView.get(); lastOverlayResponderView && currentResponder.get() != lastOverlayResponderView.get())
            [retainPtr(webView.get().window) makeFirstResponder:lastOverlayResponderView.get()];
    }
}

- (BOOL)firstResponderIsInsideImageOverlay
{
    if (!_impl)
        return NO;

    for (RetainPtr view = dynamic_objc_cast<NSView>(protect(CheckedPtr { _impl }->view()).get().window.firstResponder); view; view = view.get().superview) {
        if (view == _overlayView.get())
            return YES;
    }
    return NO;
}

#pragma mark - VKCImageAnalysisOverlayViewDelegate

- (BOOL)imageAnalysisOverlay:(VKCImageAnalysisOverlayView *)overlayView shouldHandleKeyDownEvent:(NSEvent *)event
{
    return ![event.charactersIgnoringModifiers isEqualToString:@"\e"];
}

- (CGRect)contentsRectForImageAnalysisOverlayView:(VKCImageAnalysisOverlayView *)overlayView
{
    if (!_impl)
        return CGRectMake(0, 0, 1, 1);

    auto unitInteractionRect = _impl->imageAnalysisInteractionBounds();
    WebCore::FloatRect unobscuredRect = protect(CheckedPtr { _impl }->view()).get().bounds;
    unitInteractionRect.moveBy(-unobscuredRect.location());
    unitInteractionRect.scale(1 / unobscuredRect.size());
    return unitInteractionRect;
}

@end

#endif // ENABLE(IMAGE_ANALYSIS)

namespace WebKit {

using namespace WebCore;

// FIXME: Remove this when NSTextFinder's asynchronous find options have the same Swift names in every SDK WebKit builds with.
static_assert(NSTextFinderAsynchronousDocumentFindOptionsBackwards == 1 << 0 && NSTextFinderAsynchronousDocumentFindOptionsWrap == 1 << 1 && NSTextFinderAsynchronousDocumentFindOptionsCaseInsensitive == 1 << 2 && NSTextFinderAsynchronousDocumentFindOptionsStartsWith == 1 << 3);

static NSTrackingAreaOptions trackingAreaOptions()
{
    // Legacy style scrollbars have design details that rely on tracking the mouse all the time.
    NSTrackingAreaOptions options = NSTrackingMouseMoved | NSTrackingMouseEnteredAndExited | NSTrackingInVisibleRect | NSTrackingCursorUpdate;
    if (_NSRecommendedScrollerStyle() == NSScrollerStyleLegacy)
        options |= NSTrackingActiveAlways;
    else
        options |= NSTrackingActiveInKeyWindow;
    return options;
}

NODELETE static NSTrackingAreaOptions flagsChangedEventMonitorTrackingAreaOptions()
{
    return NSTrackingInVisibleRect | NSTrackingActiveInActiveApp | NSTrackingMouseEnteredAndExited;
}

WTF_MAKE_TZONE_ALLOCATED_IMPL(WebViewImpl);

static constexpr auto viewStateHysteresis = 500_ms;

WebViewImpl::WebViewImpl(WKWebView *view, WebProcessPool& processPool, Ref<API::PageConfiguration>&& configuration)
    : m_view(view)
    , m_pageClient(makeUniqueRefWithoutRefCountedCheck<PageClientImpl>(view, view))
    , m_page(processPool.createWebPage(m_pageClient, WTF::move(configuration)))
    , m_needsViewFrameInWindowCoordinates(false)
    , m_intrinsicContentSize(CGSizeMake(NSViewNoIntrinsicMetric, NSViewNoIntrinsicMetric))
    , m_layoutStrategy(adoptNS([[WKViewLayoutStrategy alloc] initWithWebView:view mode:kWKLayoutModeViewSize]))
    , m_undoTarget(adoptNS([[WKEditorUndoTarget alloc] init]))
    , m_windowVisibilityObserver(adoptNS([[WKWindowVisibilityObserver alloc] initWithWebView:view]))
    , m_accessibilitySettingsObserver(adoptNS([[WKAccessibilitySettingsObserver alloc] initWithWebView:view]))
    , m_contentRelativeViewsHysteresis(makeUniqueRef<PAL::HysteresisActivity>([weakThis = WeakPtr { *this }](auto state) {
        if (CheckedPtr checkedThis = weakThis)
            checkedThis->contentRelativeViewsHysteresisTimerFired(state);
    }, viewStateHysteresis))
    , m_mouseTrackingObserver { adoptNS([[WKMouseTrackingObserver alloc] initWithWebView:view]) }
    , m_primaryTrackingArea(adoptNS([[NSTrackingArea alloc] initWithRect:view.frame options:trackingAreaOptions() owner:m_mouseTrackingObserver.get() userInfo:nil]))
    , m_flagsChangedEventMonitorTrackingArea(adoptNS([[NSTrackingArea alloc] initWithRect:view.frame options:flagsChangedEventMonitorTrackingAreaOptions() owner:m_mouseTrackingObserver.get() userInfo:nil]))
{
    downcast<PageClientImpl>(m_pageClient.get()).setImpl(*this);

    ASSERT(hasProcessPrivilege(ProcessPrivilege::CanCommunicateWithWindowServer));
    [NSApp registerServicesMenuSendTypes:PasteboardTypes::forSelectionSingleton() returnTypes:PasteboardTypes::forEditingSingleton()];

    // Occlusion notifications are not always sent in the base system, and stale occlusion state can result in various misbehaviors.
    if (isInBaseSystem())
        setWindowOcclusionDetectionEnabled(false);

    [view addTrackingArea:m_primaryTrackingArea.get()];
    [view addTrackingArea:m_flagsChangedEventMonitorTrackingArea.get()];

    for (NSView *subview in view.subviews) {
        if (RetainPtr layerHostingView = dynamic_objc_cast<WKFlippedView>(subview)) {
            // A layer hosting view may have already been created and added to the view hierarchy
            // in the process of initializing the WKWebView from an NSCoder.
            lazyInitialize(m_layerHostingView, retainPtr(layerHostingView.get()));
            [layerHostingView setFrame:[m_view.get() bounds]];
            break;
        }
    }

    if (!m_layerHostingView) {
        // Create an NSView that will host our layer tree.
        lazyInitialize(m_layerHostingView, adoptNS([[WKFlippedView alloc] initWithFrame:[m_view.get() bounds]]));
        [view addSubview:m_layerHostingView.get() positioned:NSWindowBelow relativeTo:nil];
    }

    [m_layerHostingView setClipsToBounds:YES];

    // Create a root layer that will back the NSView.
    RetainPtr<CALayer> layer = adoptNS([[CALayer alloc] init]);
    [layer setDelegate:[WebActionDisablingCALayerDelegate shared]];
#ifndef NDEBUG
    [layer setName:@"Hosting root layer"];
#endif

    [m_layerHostingView setLayer:layer.get()];
    [m_layerHostingView setWantsLayer:YES];

    m_page->setIntrinsicDeviceScaleFactor(intrinsicDeviceScaleFactor());

    if (Class gestureClass = NSClassFromString(@"NSImmediateActionGestureRecognizer")) {
        lazyInitialize(m_immediateActionGestureRecognizer, adoptNS([(NSImmediateActionGestureRecognizer *)[gestureClass alloc] init]));
        lazyInitialize(m_immediateActionController, adoptNS([[WKImmediateActionController alloc] initWithPage:m_page.get() view:view viewImpl:*this recognizer:m_immediateActionGestureRecognizer.get()]));
        [m_immediateActionGestureRecognizer setDelegate:m_immediateActionController.get()];
        [m_immediateActionGestureRecognizer setDelaysPrimaryMouseButtonEvents:NO];
    }

    m_page->setAddsVisitedLinks(processPool.historyClient().addsVisitedLinks());

    auto& pageConfiguration = m_page->configuration();
    m_page->initializeWebPage(pageConfiguration.openedSite(), pageConfiguration.initialSandboxFlags(), pageConfiguration.initialReferrerPolicy());

    // This will ensure that DisplayID is set. This default is important so that offscreen webviews
    // can schedule presentation updates.
    windowDidChangeScreen();

    registerDraggedTypes();

    view.wantsLayer = YES;

    // Explicitly set the layer contents placement so AppKit will make sure that our layer has masksToBounds set to YES.
    view.layerContentsPlacement = NSViewLayerContentsPlacementTopLeft;

#if ENABLE(FULLSCREEN_API)
    m_page->setFullscreenClient(makeUnique<WebKit::FullscreenClient>(view));
#endif

    m_lastScrollViewFrame = scrollViewFrame();

#if HAVE(REDESIGNED_TEXT_CURSOR) && PLATFORM(MAC)
    lazyInitialize(m_textInputNotifications, retainPtr([_WKWebViewTextInputNotifications subscribedNotificationsForView:m_view.get().get()]));
#endif

    lazyInitialize(m_pageScrollingHysteresis, makeUnique<PAL::HysteresisActivity>([weakThis = WeakPtr { *this }](auto state) {
        if (CheckedPtr checkedImpl = weakThis.get())
            checkedImpl->pageScrollingHysteresisFired(state);
    }, viewStateHysteresis));

#if HAVE(APPKIT_GESTURES_SUPPORT)
    lazyInitialize(m_appKitGestureController, adoptNS([[WKAppKitGestureController alloc] initWithView:view]));
    lazyInitialize(m_textSelectionController, adoptNS([[WKTextSelectionController alloc] initWithView:view]));
#endif

    WebProcessPool::statistics().wkViewCount++;
}

WebViewImpl::~WebViewImpl()
{
    if (m_remoteObjectRegistry) {
        [m_remoteObjectRegistry _invalidate];
        m_remoteObjectRegistry = nil;
    }

    ASSERT(!m_inSecureInputState);
    ASSERT(!m_thumbnailView);

    [m_layoutStrategy invalidate];

    [m_immediateActionController willDestroyView:m_view.get().get()];

#if HAVE(TOUCH_BAR)
    if (m_touchBarStateStorage)
        didDestroyTouchBars(m_touchBarStateStorage);
#if ENABLE(WEB_PLAYBACK_CONTROLS_MANAGER)
    [m_mediaTouchBarProvider setPlaybackControlsController:nil];
    [m_mediaPlaybackControlsView setPlaybackControlsController:nil];
#endif
#endif

    [m_windowVisibilityObserver stopObserving];
    m_targetWindowForMovePreparation = nil;

    if (RetainPtr remoteAccessibilityChild = std::exchange(m_remoteAccessibilityChild, nil)) {
        if (pid_t pid = [remoteAccessibilityChild processIdentifier]) {
            [NSAccessibilityRemoteUIElement unregisterRemoteUIProcessIdentifier:pid];
            m_registeredRemoteAccessibilityPids.remove(pid);
        }
    }
    m_remoteAccessibilityChildToken = nil;

#if ENABLE(DOCUMENT_PIP)
    closeDocumentPictureInPictureWindowController();
#endif

    weakPtrFactory().revokeAll();

    m_page->close();

    WebProcessPool::statistics().wkViewCount--;

}

NSWindow *WebViewImpl::window()
{
    return [m_view.get() window];
}

NSView *WebViewImpl::contentViewSuperviewForSwift() const
{
    return retainPtr([[[m_view.get() window] contentView] superview]).autorelease();
}

void WebViewImpl::handleProcessSwapOrExit()
{
    dismissContentRelativeChildWindowsWithAnimation(true);
    m_page->closeSharedPreviewPanelIfNecessary();

    notifyInputContextAboutDiscardedComposition();

    if (std::exchange(m_lastEditorStateWasEditableOrRanged, false))
        [protect(inputContextForSelectionUpdates()) textInputClientDidUpdateSelection];

    updateRemoteAccessibilityRegistration(false);

    hideDOMPasteMenuWithResult(WebCore::DOMPasteAccessResponse::DeniedForGesture);

    [m_view.get() _updateFixedContainerEdges:FixedContainerEdges { }];

#if ENABLE(WRITING_TOOLS)
    [m_view.get() _clearWritingToolsPreservedNodes];
#endif

#if HAVE(APPKIT_GESTURES_SUPPORT)
    [m_appKitGestureController reset];
#endif

    m_contentRelativeViewsNeedToBeRepositioned = false;
    m_cursorOverlapsSelection = false;
}

void WebViewImpl::didRelaunchProcess()
{
    if (RefPtr gestureController = m_gestureController)
        gestureController->connectToProcess();

    accessibilityRegisterUIProcessTokens();
    windowDidChangeScreen(); // Make sure DisplayID is set.

#if HAVE(APPKIT_GESTURES_SUPPORT)
    // FIXME: Should we delay initialization till the end of the auxiliary process launch lifecycle?

    // Ensure we pick up any preference changes between web view initialization and web process launch.
    if (RetainPtr appKitGestureController = m_appKitGestureController)
        [appKitGestureController preferencesDidChange];
#endif
}

void WebViewImpl::scrollingCoordinatorWasCreated()
{
#if HAVE(NSREFRESHCONTROLLER)
    if (RefPtr scrollingCoordinator = m_page->scrollingCoordinatorProxy()) {
        scrollingCoordinator->setHasRefreshController(!!m_refreshController);
        scrollingCoordinator->setRefreshControllerSnappingThreshold(refreshControllerSnappingThreshold());
    }
#endif
}

void WebViewImpl::setDrawsBackground(bool drawsBackground)
{
    std::optional<WebCore::Color> backgroundColor;
    if (!drawsBackground)
        backgroundColor = WebCore::Color(WebCore::Color::transparentBlack);
    m_page->setBackgroundColor(backgroundColor);

    // Make sure updateLayer gets called on the web view.
    [m_view.get() setNeedsDisplay:YES];
}

bool WebViewImpl::drawsBackground() const
{
    auto& backgroundColor = m_page->backgroundColor();
    return !backgroundColor || backgroundColor.value().isVisible();
}

void WebViewImpl::setBackgroundColor(NSColor *backgroundColor)
{
    m_backgroundColor = backgroundColor;

    // Make sure updateLayer gets called on the web view.
    [m_view.get() setNeedsDisplay:YES];
}

NSColor *WebViewImpl::backgroundColor() const
{
    if (!m_backgroundColor)
#if ENABLE(DARK_MODE_CSS)
        return [NSColor controlBackgroundColor];
#else
        return [NSColor whiteColor];
#endif
    return m_backgroundColor.get();
}

bool WebViewImpl::isOpaque() const
{
    return drawsBackground();
}

void WebViewImpl::setShouldSuppressFirstResponderChanges(bool shouldSuppress)
{
    m_pageClient->setShouldSuppressFirstResponderChanges(shouldSuppress);
}

bool WebViewImpl::becomeFirstResponder()
{
    ASSERT(hasProcessPrivilege(ProcessPrivilege::CanCommunicateWithWindowServer));
    // If we just became first responder again, there is no need to do anything,
    // since resignFirstResponder has correctly detected this situation.
    if (m_willBecomeFirstResponderAgain) {
        m_willBecomeFirstResponderAgain = false;
        return true;
    }

    NSSelectionDirection direction = [[m_view.get() window] keyViewSelectionDirection];

    m_inBecomeFirstResponder = true;

    updateSecureInputState();
    m_page->activityStateDidChange(WebCore::ActivityState::IsFocused);
    // Restore the selection in the editable region if resigning first responder cleared selection.
    m_page->restoreSelectionInFocusedEditableElement();

    m_inBecomeFirstResponder = false;

#if HAVE(TOUCH_BAR)
    updateTouchBar();
#endif

    if (direction != NSDirectSelection) {
        RetainPtr event = [NSApp currentEvent];
        RetainPtr<NSEvent> keyboardEvent;
        if ([event type] == NSEventTypeKeyDown || [event type] == NSEventTypeKeyUp)
            keyboardEvent = event;
        m_page->setInitialFocus(direction == NSSelectingNext, !!keyboardEvent, NativeWebKeyboardEvent::create(keyboardEvent.get(), false, false, { }), [] { });
    }
    return true;
}

bool WebViewImpl::resignFirstResponder()
{
    // Predict the case where we are losing first responder status only to
    // gain it back again. We want resignFirstResponder to do nothing in that case.
    // FIXME: This is a safer cpp false-positive.
    SUPPRESS_RETAINPTR_CTOR_ADOPT RetainPtr<id> nextResponder = [protect(window()) _newFirstResponderAfterResigning];

    // FIXME: This will probably need to change once WKWebView doesn't contain a WKView.
    if ([nextResponder isKindOfClass:[WKWebView class]] && [m_view.get() superview] == nextResponder.get()) {
        m_willBecomeFirstResponderAgain = true;
        return true;
    }

    m_willBecomeFirstResponderAgain = false;
    m_inResignFirstResponder = true;

    m_page->confirmCompositionAsync();

    notifyInputContextAboutDiscardedComposition();

    resetSecureInputState();

    auto shouldClearSelection = [&] {
        if (m_page->maintainsInactiveSelection())
            return false;

        RetainPtr<NSWindow> nextResponderWindow = dynamic_objc_cast<NSView>(nextResponder.get()).window;
        return !dynamic_objc_cast<NSPanel>(nextResponderWindow.get());
    }();

    if (shouldClearSelection)
        m_page->clearSelection();

    m_page->activityStateDidChange(WebCore::ActivityState::IsFocused);

    m_inResignFirstResponder = false;

    return true;
}

void WebViewImpl::showWarningView(const BrowsingWarning& warning, CompletionHandler<void(Variant<ContinueUnsafeLoad, URL>&&)>&& completionHandler)
{
    if (!m_view)
        return completionHandler(ContinueUnsafeLoad::Yes);

    if (m_warningView)
        [std::exchange(m_warningView, nullptr) removeFromSuperview];

    WebCore::DiagnosticLoggingClient::ValueDictionary showedWarningDictionary;
    showedWarningDictionary.set("source"_s, "service"_s);

    m_page->logDiagnosticMessageWithValueDictionary("SafeBrowsing.ShowedWarning"_s, "Safari"_s, showedWarningDictionary, WebCore::ShouldSample::No);

    auto navigationID = m_page->safeBrowsingWarningShownForNavigation();
    m_warningView = adoptNS([[_WKWarningView alloc] initWithFrame:[m_view.get() bounds] browsingWarning:warning completionHandler:[weakThis = WeakPtr { *this }, navigationID, completionHandler = WTF::move(completionHandler)]<typename Result> (Result&& result) mutable {
        if (!weakThis || weakThis->m_page->safeBrowsingWarningShownForNavigation() != navigationID) {
            completionHandler(std::forward<Result>(result));
            return;
        }
        bool forMainFrameNavigation = [weakThis->m_warningView forMainFrameNavigation];
        completionHandler(WTF::move(result));
        if (!weakThis)
            return;
        bool navigatesFrame = WTF::switchOn(result,
            [] (ContinueUnsafeLoad continueUnsafeLoad) { return continueUnsafeLoad == ContinueUnsafeLoad::Yes; },
            [] (const URL&) { return true; }
        );

        WebCore::DiagnosticLoggingClient::ValueDictionary dictionary;
        dictionary.set("source"_s, "service"_s);
        if (navigatesFrame && forMainFrameNavigation) {
            // The safe browsing warning will be hidden once the next page is shown.
            bool continuingUnsafeLoad = WTF::switchOn(result,
                [] (ContinueUnsafeLoad continueUnsafeLoad) { return continueUnsafeLoad == ContinueUnsafeLoad::Yes; },
                [] (const URL&) { return false; }
            );

            if (continuingUnsafeLoad)
                dictionary.set("action"_s, "visit website"_s);
            else
                dictionary.set("action"_s, "redirect to url"_s);

            weakThis->m_page->logDiagnosticMessageWithValueDictionary("SafeBrowsing.PerformedAction"_s, "Safari"_s, dictionary, WebCore::ShouldSample::No);
            return;
        }

        dictionary.set("action"_s, "go back"_s);
        weakThis->m_page->logDiagnosticMessageWithValueDictionary("SafeBrowsing.PerformedAction"_s, "Safari"_s, dictionary, WebCore::ShouldSample::No);

        if (!navigatesFrame && weakThis->m_warningView && !forMainFrameNavigation) {
            weakThis->m_page->goBack();
            return;
        }
        [std::exchange(weakThis->m_warningView, nullptr) removeFromSuperview];
    }]);
    [m_view.get() addSubview:m_warningView.get()];
}

void WebViewImpl::clearWarningView()
{
    [std::exchange(m_warningView, nullptr) removeFromSuperview];
}

void WebViewImpl::clearWarningViewIfForMainFrameNavigation()
{
    if ([m_warningView forMainFrameNavigation])
        clearWarningView();
}

RetainPtr<id> WebViewImpl::accessibilityWarningViewForSwift() const
{
    return RetainPtr<id> { m_warningView };
}

RetainPtr<NSView> WebViewImpl::pdfHUDViewForSwift(PDFPluginIdentifier identifier) const
{
    return _pdfHUDViews.get(identifier);
}

RetainPtr<NSView> WebViewImpl::takePDFHUDViewForSwift(PDFPluginIdentifier identifier)
{
    return _pdfHUDViews.take(identifier);
}

void WebViewImpl::addPDFHUDViewForSwift(PDFPluginIdentifier identifier, WKDefaultPDFHUDView *hud)
{
    _pdfHUDViews.add(identifier, RetainPtr<NSView<WKPDFHUDView>> { hud });
}

void WebViewImpl::addPDFHUDViewForSwift(PDFPluginIdentifier identifier, WKAlternatePDFHUDView *hud)
{
    _pdfHUDViews.add(identifier, RetainPtr<NSView<WKPDFHUDView>> { hud });
}

bool WebViewImpl::isPointInScrollbar(CGPoint locationInView)
{
    RefPtr scrollingCoordinatorProxy = m_page->scrollingCoordinatorProxy();
    if (!scrollingCoordinatorProxy)
        return false;

    return scrollingCoordinatorProxy->isPointInScrollbar(locationInView);
}

bool WebViewImpl::isViewVisible(NSView *view)
{
    return m_pageClient->isViewVisible(view, [view window]);
}

void WebViewImpl::setFrameSize(CGSize)
{
    [m_layoutStrategy didChangeFrameSize];
    [m_warningView setFrame:[m_view.get() bounds]];

#if HAVE(NSREFRESHCONTROLLER)
    updateRefreshControllerFrame();
#endif
#if ENABLE(HORIZONTAL_BANNER_VIEW_OVERLAYS)
    updateWebContentDistancesFromEdges();
#endif

#if HAVE(WINDOW_CAPTURE)
    m_page->updateTabCaptureWindowSize();
#endif
}

void WebViewImpl::dispatchOnMainRunLoopForSwift(void (^block)(void))
{
    RunLoop::mainSingleton().dispatch([weakThis = WeakPtr { *this }, block = makeBlockPtr(block)] {
        if (!weakThis)
            return;
        block();
    });
}

void WebViewImpl::dispatchOnMainRunLoopUnconditionallyForSwift(void (^block)(void))
{
    RunLoop::mainSingleton().dispatch([block = makeBlockPtr(block)] {
        block();
    });
}

void WebViewImplCandidatesHop::dispatchOnMainRunLoopWithCandidatesForSwift(NSInteger sequenceNumber, NSArray<NSTextCheckingResult *> *candidates, void (^block)(NSInteger, NSArray<NSTextCheckingResult *> *))
{
    RunLoop::mainSingleton().dispatch([sequenceNumber, candidates = retainPtr(candidates), block = makeBlockPtr(block)] {
        block(sequenceNumber, candidates.get());
    });
}

bool WebViewImpl::hasMainFrameForSwift() const
{
    return !!m_page->mainFrame();
}

bool WebViewImpl::mainFrameContainsPluginDocumentForSwift() const
{
    RefPtr frame = m_page->mainFrame();
    return frame && frame->containsPluginDocument();
}

CGSize WebViewImpl::fixedLayoutSize() const
{
    return m_page->fixedLayoutSize();
}

Ref<WebKit::DrawingAreaProxy> WebViewImpl::createDrawingAreaProxy(WebProcessProxy& webProcessProxy)
{
    return RemoteLayerTreeDrawingAreaProxyMac::create(m_page, webProcessProxy);
}

void WebViewImpl::setDrawingAreaSize(CGSize size)
{
    RefPtr drawingArea = m_page->drawingArea();
    if (!drawingArea)
        return;

    drawingArea->setSize(WebCore::IntSize(size), WebCore::IntSize(m_scrollOffsetAdjustment));
    m_scrollOffsetAdjustment = CGSizeZero;
}

void WebViewImpl::updateLayer()
{
    [m_view.get() layer].backgroundColor = RetainPtr { drawsBackground() ? RetainPtr { backgroundColor() }.get().CGColor : CGColorGetConstantColor(kCGColorClear) }.get();
}

void WebViewImpl::drawRect(CGRect rect)
{
    LOG(Printing, "drawRect: x:%g, y:%g, width:%g, height:%g", rect.origin.x, rect.origin.y, rect.size.width, rect.size.height);
    m_page->endPrinting();
}

RetainPtr<NSPrintOperation> WebViewImpl::printOperationWithPrintInfo(NSPrintInfo *printInfo, WebFrameProxy& frame)
{
    LOG_WITH_STREAM(Printing, stream << "Creating an NSPrintOperation for frame '"_s << frame.url().string() << "'"_s);

    // FIXME: If the frame cannot be printed (e.g. if it contains an encrypted PDF that disallows
    // printing), this function should return nil.
    RetainPtr<WKPrintingView> printingView = adoptNS([[WKPrintingView alloc] initWithFrameProxy:frame view:m_view.get().get()]);
    // NSPrintOperation takes ownership of the view.
    RetainPtr<NSPrintOperation> printOperation = [NSPrintOperation printOperationWithView:printingView.get() printInfo:printInfo];
    [printOperation setCanSpawnSeparateThread:YES];
    [printOperation setJobTitle:frame.title().createNSString().get()];
    printingView->_printOperation = printOperation.get();
    return printOperation;
}

void WebViewImpl::windowDidBecomeKey(NSWindow *keyWindow)
{
    if (keyWindow == window() || keyWindow == [protect(window()) attachedSheet]) {
#if ENABLE(GAMEPAD)
        UIGamepadProvider::singleton().viewBecameActive(m_page.get());
#endif
        updateSecureInputState();
        m_page->activityStateDidChange(WebCore::ActivityState::WindowIsActive);
    }
}

void WebViewImpl::windowDidResignKey(NSWindow *formerKeyWindow)
{
    if (formerKeyWindow == window() || formerKeyWindow == [protect(window()) attachedSheet]) {
#if ENABLE(GAMEPAD)
        UIGamepadProvider::singleton().viewBecameInactive(m_page.get());
#endif
        updateSecureInputState();
        m_page->activityStateDidChange(WebCore::ActivityState::WindowIsActive);
    }
}

void WebViewImpl::windowDidChangeOcclusionState()
{
    RELEASE_LOG(ActivityState, "WebViewImpl %p (page %llu) windowDidChangeOcclusionState", this, m_page->identifier().toUInt64());
    m_page->activityStateDidChange(WebCore::ActivityState::IsVisible);
}

void WebViewImpl::screenDidChangeColorSpace()
{
    protect(m_page->configuration().processPool())->screenPropertiesChanged();
}

void WebViewImpl::viewWillMoveToWindowImpl(NSWindow *window)
{
    RetainPtr currentWindow = WebViewImpl::window();
    if (window == currentWindow.get())
        return;

    flushPendingMouseEvents();
    clearAllEditCommands();

    if (!m_isPreparingToUnparentView)
        [m_windowVisibilityObserver startObserving:window];

    if (m_isRegisteredScrollViewSeparatorTrackingAdapter) {
        [currentWindow unregisterScrollViewSeparatorTrackingAdapter:(NSObject<NSScrollViewSeparatorTrackingAdapter> *)m_view.get().get()];
        m_isRegisteredScrollViewSeparatorTrackingAdapter = false;
    }

    m_windowIsEnteringOrExitingFullScreen = false;
}

void WebViewImpl::viewWillMoveToWindow(NSWindow *window)
{
    // If we're in the middle of preparing to move to a window, we should only be moved to that window.
    ASSERT_IMPLIES(m_targetWindowForMovePreparation, m_targetWindowForMovePreparation == window);
    viewWillMoveToWindowImpl(window);
    m_targetWindowForMovePreparation = nil;
    m_isPreparingToUnparentView = false;
}

void WebViewImpl::viewDidChangeBackingProperties()
{
    RetainPtr<NSColorSpace> colorSpace = protect(window()).get().colorSpace;
    if ([colorSpace isEqualTo:m_colorSpace.get()])
        return;

    m_colorSpace = nullptr;
    if (RefPtr drawingArea = m_page->drawingArea())
        drawingArea->colorSpaceDidChange();
}

void WebViewImpl::pageDidScroll(const IntPoint& scrollOffset)
{
    if (scrollOffset == m_lastPageScrollOffset)
        return;

    bool pageIsScrolledToTopDidChange = (scrollOffset.y() <= 0) != pageIsScrolledToTop();
    if (pageIsScrolledToTopDidChange)
        [protect(view()) willChangeValueForKey:@"hasScrolledContentsUnderTitlebar"];

    m_lastPageScrollOffset = scrollOffset;
    m_pageScrollingHysteresis->impulse();

    updateCursorOverlapsSelectionAndNotifyIfNeeded();

#if HAVE(APPKIT_GESTURES_SUPPORT)
    // While a selection-drag is autoscrolling, keep extending the selection toward the
    // last drag point as the content scrolls underneath it.
    [m_textSelectionController reextendSelectionForAutoscrollIfNeeded];

    [m_appKitGestureController cancelClickHighlight];
#endif

#if ENABLE(HORIZONTAL_BANNER_VIEW_OVERLAYS)
    updateWebContentDistancesFromEdges();
#endif

    if (pageIsScrolledToTopDidChange) {
#if ENABLE(CONTENT_INSET_BACKGROUND_FILL)
        updateScrollPocketVisibilityWhenScrolledToTopAndNonEditable();
        updatePrefersSolidColorHardPocket();
#endif
#if HAVE(LIQUID_GLASS_ADJUSTMENTS)
        updateAllowsSeparatorForScrollPocket();
#endif
        [protect(view()) didChangeValueForKey:@"hasScrolledContentsUnderTitlebar"];
    }
}

NSRect WebViewImpl::scrollViewFrame()
{
    auto insets = obscuredContentInsets();
    FloatRect boundsAdjustedByHorizontalInsets = [m_view.get() bounds];
    boundsAdjustedByHorizontalInsets.shiftXEdgeBy(insets.left());
    boundsAdjustedByHorizontalInsets.shiftMaxXEdgeBy(-insets.right());
    return [m_view.get() convertRect:boundsAdjustedByHorizontalInsets toView:nil];
}

RetainPtr<NSView> WebViewImpl::hitTest(CGPoint point)
{
    RetainPtr hitView = [m_view.get() _web_superHitTest:NSPointFromCGPoint(point)];
    if (hitView && hitView == m_layerHostingView)
        hitView = m_view.get();

    return hitView;
}

WebCore::ColorSpace WebViewImpl::colorSpace()
{
    if (!m_colorSpace) {
        m_colorSpace = [&] () -> NSColorSpace * {
            if (m_targetWindowForMovePreparation)
                return [m_targetWindowForMovePreparation colorSpace];

            if (RetainPtr window = [m_view.get() window])
                return [window colorSpace];

            return nil;
        }();

        if (!m_colorSpace)
            m_colorSpace = [NSScreen mainScreen].colorSpace;

        if (!m_colorSpace)
            m_colorSpace = [NSColorSpace sRGBColorSpace];
    }

    ASSERT(m_colorSpace);
    return WebCore::ColorSpace { [m_colorSpace CGColorSpace] };
}

void WebViewImpl::setUnderlayColor(NSColor *underlayColor)
{
    m_page->setUnderlayColor(WebCore::colorFromCocoaColor(underlayColor));
}

void WebViewImpl::prepareForMoveToWindow(NSWindow *targetWindow, WTF::Function<void()>&& completionHandler)
{
    m_shouldDeferViewInWindowChanges = true;
    viewWillMoveToWindowImpl(targetWindow);
    m_isPreparingToUnparentView = !targetWindow;
    m_targetWindowForMovePreparation = targetWindow;
    viewDidMoveToWindow();

    m_shouldDeferViewInWindowChanges = false;

    WeakPtr weakThis { *this };
    m_page->installActivityStateChangeCompletionHandler(WTF::move(completionHandler));

    flushPendingObscuredContentInsetChanges();
    m_page->activityStateDidChange(WebCore::ActivityState::IsInWindow, WebPageProxy::ActivityStateChangeDispatchMode::Immediate);
    m_viewInWindowChangeWasDeferred = false;
}

void WebViewImpl::setFontForWebView(NSFont *font, id sender)
{
    RetainPtr fontManager = [NSFontManager sharedFontManager];
    NSFontTraitMask fontTraits = [fontManager traitsOfFont:font];

    WebCore::FontChanges changes;
    changes.setFontFamily(font.familyName);
    changes.setFontName(font.fontName);
    changes.setFontSize(font.pointSize);
    changes.setBold(fontTraits & NSBoldFontMask);
    changes.setItalic(fontTraits & NSItalicFontMask);

    if (RetainPtr textStyleAttribute = dynamic_objc_cast<NSString>([protect(font.fontDescriptor) objectForKey:(__bridge NSString *)kCTFontDescriptorTextStyleAttribute]))
        changes.setFontFamily(textStyleAttribute.get());

    m_page->changeFont(WTF::move(changes));
}


#if ENABLE(FULLSCREEN_API)
WKFullScreenWindowController *WebViewImpl::fullScreenWindowController()
{
    if (!m_fullScreenWindowController)
        m_fullScreenWindowController = adoptNS([[WKFullScreenWindowController alloc] initWithWindow:RetainPtr { fullScreenWindow() }.get() webView:m_view.get().get() page:m_page.get()]);

    return m_fullScreenWindowController.get();
}
#endif

#if ENABLE(DOCUMENT_PIP)
void WebViewImpl::createDocumentPictureInPicturePage(Ref<API::PageConfiguration>&& configuration, CompletionHandler<void(RefPtr<WebPageProxy>&&)>&& completionHandler)
{
    // https://wicg.github.io/document-picture-in-picture/#one-pip-window
    closeDocumentPictureInPictureWindowController();

    RetainPtr view = m_view.get();
    if (!view)
        return completionHandler(nullptr);

    auto& windowFeatures = configuration->windowFeatures();
    RetainPtr<NSValue> requestedContentSize;
    if (windowFeatures && windowFeatures->width && windowFeatures->height)
        requestedContentSize = [NSValue valueWithSize:NSMakeSize(*windowFeatures->width, *windowFeatures->height)];

    // https://wicg.github.io/document-picture-in-picture/#origin-visibility
    RetainPtr<NSString> title;
    if (auto& openerInfo = configuration->openerInfo())
        title = openerInfo->securityOrigin.toString().createNSString();

    RetainPtr controller = adoptNS([[WKDocumentPictureInPictureWindowController alloc] initWithOpenerWebView:view.get() configuration:protect(wrapper(configuration.get())).get() requestedContentSize:requestedContentSize.get() title:title.get()]);
    RefPtr page = [[controller webView] _protectedPage];
    if (!page)
        return completionHandler(nullptr);

    m_documentPictureInPictureWindowController = WTF::move(controller);
    completionHandler(WTF::move(page));
}

void WebViewImpl::closeDocumentPictureInPictureWindowController()
{
    if (RetainPtr controller = std::exchange(m_documentPictureInPictureWindowController, nil))
        [controller close];
}
#endif

NSView *WebViewImpl::fullScreenPlaceholderView()
{
#if ENABLE(FULLSCREEN_API)
    if (m_fullScreenWindowController && [m_fullScreenWindowController isFullScreen])
        return [m_fullScreenWindowController webViewPlaceholder];
#endif
    return nil;
}

NSWindow *WebViewImpl::fullScreenWindow()
{
#if ENABLE(FULLSCREEN_API)
    return adoptNS([[WebCoreFullScreenWindow alloc] initWithContentRect:[[NSScreen mainScreen] frame] styleMask:(NSWindowStyleMaskTitled | NSWindowStyleMaskUnifiedTitleAndToolbar | NSWindowStyleMaskFullSizeContentView | NSWindowStyleMaskResizable | NSWindowStyleMaskClosable) backing:NSBackingStoreBuffered defer:NO]).autorelease();
#else
    return nil;
#endif
}

void WebViewImpl::registerEditCommand(Ref<WebEditCommandProxy>&& command, UndoOrRedo undoOrRedo)
{
    auto actionName = command->label();
    auto commandObjC = adoptNS([[WKEditCommand alloc] initWithWebEditCommandProxy:WTF::move(command)]);

    RetainPtr undoManager = [m_view.get() undoManager];
    [undoManager registerUndoWithTarget:m_undoTarget.get() selector:((undoOrRedo == UndoOrRedo::Undo) ? @selector(undoEditing:) : @selector(redoEditing:)) object:commandObjC.get()];
    if (!actionName.isEmpty())
        [undoManager setActionName:actionName.createNSString().get()];
}

bool WebViewImpl::isApplicationSpeaking() const
{
    return [NSApp isSpeaking];
}

bool WebViewImpl::isEditorCommandSupportedFromMenuOrKeyBinding(String commandName) const
{
    return WebCore::Editor::commandIsSupportedFromMenuOrKeyBinding(commandName);
}

void WebViewImpl::validateCommandForSwift(String commandName)
{
    m_page->validateCommand(commandName, [weakThis = WeakPtr { *this }, commandName](bool isEnabled, int32_t state) {
        if (CheckedPtr checkedThis = weakThis)
            checkedThis->setUserInterfaceItemState(commandName.createNSString(), isEnabled, state);
    });
}

#if ENABLE(WRITING_TOOLS) && HAVE(NSRESPONDER_WRITING_TOOLS_SUPPORT)
bool WebViewImpl::shouldEnableWritingToolsForItemTag(NSInteger tag) const
{
    return m_page->shouldEnableWritingToolsRequestedTool(convertToWebRequestedTool((WTRequestedTool)tag));
}
#endif

void WebViewImpl::showShareSheet(WebCore::ShareDataWithParsedURL&& data, WTF::CompletionHandler<void(bool)>&& completionHandler, WKWebView *view)
{
    if (_shareSheet)
        [_shareSheet dismissIfNeededWithReason:WebKit::PickerDismissalReason::ResetState];

    ASSERT([view respondsToSelector:@selector(shareSheetDidDismiss:)]);
    _shareSheet = adoptNS([[WKShareSheet alloc] initWithView:view]);
    [_shareSheet setDelegate:view];

    [_shareSheet presentWithParameters:data inRect:std::nullopt completionHandler:WTF::move(completionHandler)];
}

#if ENABLE(WEB_AUTHN)
void WebViewImpl::showDigitalCredentialsChooser(const WebCore::DigitalCredentialsRequestData& requestData, CompletionHandler<void(std::expected<WebCore::DigitalCredentialsResponseData, WebCore::ExceptionData>&&)>&& completionHandler, WKWebView* webView)
{
    if (!_digitalCredentialsPicker)
        _digitalCredentialsPicker = adoptNS([[WKDigitalCredentialsPicker alloc] initWithView:webView page:m_page.ptr()]);

    [_digitalCredentialsPicker presentWithRequestData:requestData completionHandler:WTF::move(completionHandler)];
}

void WebViewImpl::dismissDigitalCredentialsChooser(CompletionHandler<void(bool)>&& completionHandler, WKWebView* webView)
{
    if (!_digitalCredentialsPicker) {
        LOG(DigitalCredentials, "Digital credentials chooser is not being presented.");
        completionHandler(false);
        return;
    }

    [_digitalCredentialsPicker dismissWithCompletionHandler:WTF::move(completionHandler)];
}
#endif

void WebViewImpl::updateFontManagerIfNeeded()
{
    BOOL fontPanelIsVisible = NSFontPanel.sharedFontPanelExists && NSFontPanel.sharedFontPanel.visible;
    if (!fontPanelIsVisible && !(m_page->isEditable() && m_page->editorState().isContentRichlyEditable))
        return;

    m_page->requestFontAttributesAtSelectionStart([] (auto& attributes) {
        if (!attributes.font)
            return;

        RetainPtr nsFont = (__bridge NSFont *)attributes.font->ctFont();
        if (!nsFont)
            return;

        [NSFontManager.sharedFontManager setSelectedFont:nsFont.get() isMultiple:attributes.hasMultipleFonts];
        [NSFontManager.sharedFontManager setSelectedAttributes:attributes.createDictionary().get() isMultiple:attributes.hasMultipleFonts];
    });
}

void WebViewImpl::typingAttributesWithCompletionHandler(void(^completion)(NSDictionary<NSString *, id> *))
{
    m_page->requestFontAttributesAtSelectionStart([completion = makeBlockPtr(completion)] (const WebCore::FontAttributes& attributes) {
        auto attributesAsDictionary = attributes.createDictionary();
        completion(attributesAsDictionary.get());
    });
}

void WebViewImpl::startSpeaking()
{
    ASSERT(hasProcessPrivilege(ProcessPrivilege::CanCommunicateWithWindowServer));
    m_page->getSelectionOrContentsAsString([](const String& string) {
        if (!string)
            return;

        [NSApp speakString:string.createNSString().get()];
    });
}

void WebViewImpl::stopSpeaking(id sender)
{
    ASSERT(hasProcessPrivilege(ProcessPrivilege::CanCommunicateWithWindowServer));
    [NSApp stopSpeaking:sender];
}

void WebViewImpl::changeSpelling(id sender)
{
    RetainPtr word = [[sender selectedCell] stringValue];

    m_page->changeSpellingToWord(word.get());
}

#if ENABLE(AX_CUSTOM_COLOR_MODE)
void WebViewImpl::updateAXCustomColorModeControlsVisibility()
{
    if (!m_page->preferences().showAXCustomColorModeControls()) {
        if (RetainPtr controlsController = m_axCustomColorModeControlsController)
            [controlsController remove];
        return;
    }

    if (!m_axCustomColorModeControlsController)
        lazyInitialize(m_axCustomColorModeControlsController, adoptNS([[WKAXCustomColorModePreferencesController alloc] initWithPreferences:m_page->preferences()]));

    [m_axCustomColorModeControlsController attachToView:m_view.getAutoreleased() topInset:obscuredContentInsets().top()];
}
#endif

CALayer* WebViewImpl::textIndicatorInstallationLayer()
{
    return [m_layerHostingView layer];
}

NSObject *WebViewImpl::immediateActionAnimationControllerForHitTestResult(API::HitTestResult* hitTestResult, uint32_t type, API::Object* userData)
{
    return [m_view.get() _web_immediateActionAnimationControllerForHitTestResultInternal:hitTestResult withType:type userData:userData];
}

bool WebViewImpl::legacyMainFrameProcessIsSuspendedForSwift() const
{
    return m_page->legacyMainFrameProcess().throttler().isSuspended();
}

CGRect WebViewImpl::rootViewToScreenForSwift(CGRect rect)
{
    return m_pageClient->rootViewToScreen(WebCore::IntRect(rect));
}

void WebViewImpl::initializeAccessibilityIfNecessaryForSwift()
{
#if ENABLE(INITIALIZE_ACCESSIBILITY_ON_DEMAND)
    Ref processPool = m_page->configuration().processPool();
    processPool->initializeAccessibilityIfNecessary();
#endif
}

void WebViewImpl::registerUIProcessAccessibilityTokensForSwift(RetainPtrNSData elementToken, RetainPtrNSData windowToken)
{
    m_page->registerUIProcessAccessibilityTokens({ makeVector(elementToken.get()) }, { makeVector(windowToken.get()) });
}

// Any non-zero value will do, but using something recognizable might help us debug some day.
#define TRACKING_RECT_TAG 0xBADFACE
static_assert(TRACKING_RECT_TAG == 0xBADFACE, "WebViewImpl+Mouse.swift's trackingRectTag has this value");

NSTrackingRectTag WebViewImpl::addTrackingRect(CGRect, id owner, void* userData, bool assumeInside)
{
    ASSERT(!m_trackingRectOwner);
    m_trackingRectOwner = owner;
    m_trackingRectUserData = userData;
    return TRACKING_RECT_TAG;
}

NSTrackingRectTag WebViewImpl::addTrackingRectWithTrackingNum(CGRect, id owner, void* userData, bool assumeInside, int tag)
{
    ASSERT(tag == 0 || tag == TRACKING_RECT_TAG);
    ASSERT(!m_trackingRectOwner);
    m_trackingRectOwner = owner;
    m_trackingRectUserData = userData;
    return TRACKING_RECT_TAG;
}

void WebViewImpl::addTrackingRectsWithTrackingNums(Vector<CGRect> cgRects, id owner, void** userDataList, bool assumeInside, NSTrackingRectTag *trackingNums)
{
    ASSERT_UNUSED(cgRects, cgRects.size() == 1);
    ASSERT(trackingNums[0] == 0 || trackingNums[0] == TRACKING_RECT_TAG);
    ASSERT(!m_trackingRectOwner);
    m_trackingRectOwner = owner;
    m_trackingRectUserData = userDataList[0];
    trackingNums[0] = TRACKING_RECT_TAG;
}

void WebViewImpl::removeTrackingRects(std::span<NSTrackingRectTag> tags)
{
    for (auto& tag : tags) {
        if (tag == 0)
            continue;
        ASSERT(tag == TRACKING_RECT_TAG);
        m_trackingRectOwner = nil;
    }
}

RetainPtr<NSGestureRecognizer> WebViewImpl::immediateActionGestureRecognizer() const
{
    return m_immediateActionGestureRecognizer;
}

RetainPtr<NSEvent> WebViewImpl::toolTipEnterExitEvent(NSEventType type)
{
    // Nothing matters except window, trackingNumber, and userData.
    return [NSEvent enterExitEventWithType:type
        location:NSZeroPoint
        modifierFlags:0
        timestamp:0
        windowNumber:protect(window()).get().windowNumber
        context:nil
        eventNumber:0
        trackingNumber:TRACKING_RECT_TAG
        userData:m_trackingRectUserData];
}

NSString *WebViewImpl::stringForToolTip(NSToolTipTag tag)
{
    return m_page->toolTip().createNSString().autorelease();
}

void WebViewImpl::toolTipChanged(const String& oldToolTip, const String& newToolTip)
{
    if (!oldToolTip.isNull())
        sendToolTipMouseExited();

    if (!newToolTip.isEmpty()) {
        // See radar 3500217 for why we remove all tooltips rather than just the single one we created.
        [m_view.get() removeAllToolTips];
        NSRect wideOpenRect = NSMakeRect(-100000, -100000, 200000, 200000);
        m_lastToolTipTag = [m_view.get() addToolTipRect:wideOpenRect owner:m_view.get().get() userData:NULL];
        sendToolTipMouseEntered();
    }
}

void WebViewImpl::setAcceleratedCompositingRootLayer(CALayer *rootLayer)
{
    [rootLayer web_disableAllActions];

    m_rootLayer = rootLayer;
    rootLayer.hidden = NO;

    if (m_thumbnailView && updateThumbnailViewLayer())
        return;

    RetainPtr<NSView> captureView;
#if ENABLE(CONTENT_INSET_BACKGROUND_FILL)
    captureView = [m_topScrollPocket captureView];
#endif
    webViewImplInstallRootLayer(protect(view()).get(), captureView.get());

#if ENABLE(CONTENT_INSET_BACKGROUND_FILL)
    updateScrollPocket();
#endif
}

void WebViewImpl::setThumbnailView(_WKThumbnailView *thumbnailView)
{
    ASSERT(!m_thumbnailView || !thumbnailView);

    m_thumbnailView = thumbnailView;

    if (thumbnailView)
        updateThumbnailViewLayer();
    else {
        setAcceleratedCompositingRootLayer(m_rootLayer.get());
        m_page->activityStateDidChange(WebCore::allActivityStates());
    }
}

void WebViewImpl::reparentLayerTreeInThumbnailView()
{
    [m_thumbnailView.get() _setThumbnailLayer: m_rootLayer.get()];
}

bool WebViewImpl::updateThumbnailViewLayer()
{
    RetainPtr thumbnailView = m_thumbnailView.get();
    ASSERT(thumbnailView);

    if ([thumbnailView _waitingForSnapshot] && window()) {
        reparentLayerTreeInThumbnailView();
        return true;
    }

    return false;
}

_WKRemoteObjectRegistry *WebViewImpl::remoteObjectRegistry()
{
    if (!m_remoteObjectRegistry)
        m_remoteObjectRegistry = adoptNS([[_WKRemoteObjectRegistry alloc] _initWithWebPageProxy:m_page.get()]);

    return m_remoteObjectRegistry.get();
}

#if ENABLE(DRAG_SUPPORT)
static void performDragWithLegacyFiles(WebPageProxy& page, Box<Vector<String>>&& fileNames, Box<WebCore::DragData>&& dragData, const String& pasteboardName)
{
    RefPtr networkProcess = page.websiteDataStore().networkProcessIfExists();
    if (!networkProcess)
        return;
    networkProcess->sendWithAsyncReply(Messages::NetworkProcess::AllowFilesAccessFromWebProcess(page.legacyMainFrameProcess().coreProcessIdentifier(), *fileNames), [page = protect(page), fileNames, dragData, pasteboardName]() mutable {
        if (!page->hasRunningProcess()) {
            if (RefPtr pageClient = page->pageClient())
                pageClient->didPerformDragOperation(false);
            return;
        }

        SandboxExtension::Handle sandboxExtensionHandle;
        Vector<SandboxExtension::Handle> sandboxExtensionForUpload;

        page->createSandboxExtensionsIfNeeded(*fileNames, sandboxExtensionHandle, sandboxExtensionForUpload);
        dragData->setFileNames(*fileNames);
        page->performDragOperation(*dragData, pasteboardName, WTF::move(sandboxExtensionHandle), WTF::move(sandboxExtensionForUpload));
    });
}

static bool handleLegacyFilesPromisePasteboard(id<NSDraggingInfo> draggingInfo, Box<WebCore::DragData>&& dragData, WebPageProxy& page, RetainPtr<WKWebView> view)
{
    // FIXME: legacyFilesPromisePasteboardTypeSingleton() contains UTIs, not path names. Also, it's not
    // guaranteed that the count of UTIs equals the count of files, since some clients only write
    // unique UTIs.
    RetainPtr files = dynamic_objc_cast<NSArray>([protect(draggingInfo.draggingPasteboard) propertyListForType:WebCore::legacyFilesPromisePasteboardTypeSingleton()]);
    if (!files)
        return false;

    RetainPtr dropDestinationPath = FileSystem::createTemporaryDirectory(@"WebKitDropDestination");
    if (!dropDestinationPath)
        return false;

    size_t fileCount = files.get().count;
    auto fileNames = Box<Vector<String>>::create();
    RetainPtr dropDestination = [NSURL fileURLWithPath:dropDestinationPath.get() isDirectory:YES];
    String pasteboardName = draggingInfo.draggingPasteboard.name;
    [draggingInfo enumerateDraggingItemsWithOptions:0 forView:view.get() classes:@[NSFilePromiseReceiver.class] searchOptions:@{ } usingBlock:makeBlockPtr([
        pasteboardName,
        dropDestination,
        fileNames,
        fileCount,
        dragData,
        protectedPage = protect(page)
    ](NSDraggingItem *draggingItem, NSInteger idx, BOOL *stop) {
        RetainPtr queue = adoptNS([NSOperationQueue new]);
        BlockPtr readerBlock = makeBlockPtr([protectedPage, fileNames, fileCount, dragData, pasteboardName = pasteboardName.isolatedCopy()](NSURL *fileURL, NSError *errorOrNil) mutable {
            if (errorOrNil)
                return;

            RunLoop::mainSingleton().dispatch([protectedPage, path = protect(fileURL.path), fileNames, fileCount, dragData, pasteboardName] mutable {
                fileNames->append(path.get());
                if (fileNames->size() != fileCount)
                    return;
                performDragWithLegacyFiles(protectedPage, WTF::move(fileNames), WTF::move(dragData), pasteboardName);
            });
        });
        [protect(draggingItem.item) receivePromisedFilesAtDestination:dropDestination.get() options:@{ } operationQueue:queue.get() reader:readerBlock.get()];
    }).get()];

    return true;
}

static bool handleLegacyFilesPasteboard(id<NSDraggingInfo> draggingInfo, Box<WebCore::DragData>&& dragData, WebPageProxy& page)
{
    RetainPtr files = dynamic_objc_cast<NSArray>([retainPtr(draggingInfo.draggingPasteboard) propertyListForType:WebCore::legacyFilenamesPasteboardTypeSingleton()]);
    if (!files)
        return false;

    String pasteboardName = draggingInfo.draggingPasteboard.name;

    RetainPtr originalFileURLs = adoptNS([[NSMutableArray alloc] initWithCapacity:[files count]]);
    for (NSString *file in files.get())
        [originalFileURLs addObject:adoptNS([[NSURL alloc] initFileURLWithPath:file]).get()];

    auto task = makeBlockPtr([protectedPage = protect(page), originalFileURLs, dragData, pasteboardName = pasteboardName.isolatedCopy()] mutable {
        ASSERT(!RunLoop::isMain());

        RetainPtr coordinator = adoptNS([[NSFileCoordinator alloc] initWithFilePresenter:nil]);

        NSError *prepareError = nil;
        [coordinator prepareForReadingItemsAtURLs:originalFileURLs.get() options:0 writingItemsAtURLs:@[] options:0 error:&prepareError byAccessor:[coordinator, originalFileURLs, protectedPage = WTF::move(protectedPage), dragData, pasteboardName](void (^completionHandler)(void)) mutable {
            auto fileNames = Box<Vector<String>>::create();

            for (NSURL *originalFileURL in originalFileURLs.get()) {
                NSError *error = nil;
                [coordinator coordinateReadingItemAtURL:originalFileURL options:NSFileCoordinatorReadingWithoutChanges error:&error byAccessor:[fileNames](NSURL *newURL) {
                    fileNames->append(newURL.path);
                }];

                RELEASE_LOG_ERROR_IF(error, DragAndDrop, "Failed to coordinate reading file: %@.", error.localizedDescription);
            }

            RunLoop::mainSingleton().dispatch([protectedPage = WTF::move(protectedPage), fileNames, dragData, pasteboardName, completionHandler = makeBlockPtr(completionHandler)] mutable {
                performDragWithLegacyFiles(protectedPage, WTF::move(fileNames), WTF::move(dragData), pasteboardName);
                completionHandler();
            });
        }];

        RELEASE_LOG_ERROR_IF(prepareError, DragAndDrop, "Failed to prepare for reading files with error: %@.", prepareError.localizedDescription);
    });

    dispatch_async(globalDispatchQueueSingleton(DISPATCH_QUEUE_PRIORITY_DEFAULT, 0), task.get());
    return true;
}

NSView *WebViewImpl::hitTestForDragTypes(CGPoint point, NSSet *types)
{
    // This code is needed to support drag and drop when the drag types cannot be matched.
    // This is the case for elements that do not place content
    // in the drag pasteboard automatically when the drag start (i.e. dragging a DIV element).
    if ([retainPtr([m_view.get() superview]) mouse:NSPointFromCGPoint(point) inRect:[m_view.get() frame]])
        return m_view.getAutoreleased();
    return nil;
}

#endif // ENABLE(DRAG_SUPPORT)

void WebViewImpl::startDrag(const WebCore::DragItem& item, ShareableBitmap::Handle&& dragImageHandle, const std::optional<WebCore::FrameIdentifier>& frameID)
{
    auto dragImageAsBitmap = ShareableBitmap::create(WTF::move(dragImageHandle));
    if (!dragImageAsBitmap) {
        cancelDrag();
        return;
    }

    RetainPtr dragCGImage = dragImageAsBitmap->createPlatformImage(DontCopyBackingStore);
    auto dragNSImage = adoptNS([[NSImage alloc] initWithCGImage:dragCGImage.get() size:dragImageAsBitmap->size()]);

    WebCore::FloatSize size { [dragNSImage size] };
    size.scale(1.0 / m_page->deviceScaleFactor());
    [dragNSImage setSize:size];

    // The call below could release the view.
    auto protector = m_view.get();

    BEGIN_BLOCK_OBJC_EXCEPTIONS

    // clientDragLocation is the bottom-left of the image, but setDraggingFrame: expects a top-left origin.
    auto clientDragLocation = item.dragLocationInWindowCoordinates;
    auto draggingFrame = NSMakeRect(clientDragLocation.x(), clientDragLocation.y() - size.height(), size.width(), size.height());

    bool isImageDrag = m_promisedImageDragData.has_value();
    bool canUseFilePromiseForImageDrag = isImageDrag && !m_promisedImageDragData->imageUTI.isEmpty();

    RetainPtr pasteboard = [NSPasteboard pasteboardWithName:NSPasteboardNameDrag];

#if HAVE(APPKIT_GESTURES_SUPPORT)
    RetainPtr gestureController = appKitGestureController();
    [gestureController didReceiveDragStart];
    bool missingDragInitiator = !m_lastMouseDownEvent && ![gestureController activeDragGestureRecognizer];
#else
    bool missingDragInitiator = !m_lastMouseDownEvent;
#endif
    if (missingDragInitiator) {
        cancelDrag();
        return;
    }

    auto startDraggingSessionWithItems = makeBlockPtr([weakThis = WeakPtr { *this }, promisedAttachmentInfo = item.promisedAttachmentInfo, dragNSImage, draggingFrame, isImageDrag, canUseFilePromiseForImageDrag, pasteboard, lastMouseDownEvent = m_lastMouseDownEvent, frameID](NSArray<NSDraggingItem *> *adjustedItems) {
        BEGIN_BLOCK_OBJC_EXCEPTIONS

        CheckedPtr protectedThis = weakThis.get();
        if (!protectedThis)
            return;
        RefPtr page = protectedThis->page();
        RetainPtr view = protectedThis->view();
        if (!page || !view) {
            protectedThis->cancelDrag();
            return;
        }

        bool delegateSubstituted = adjustedItems.count;
        RetainPtr<NSArray<NSDraggingItem *>> draggingItems;

        // beginDraggingSessionWithItems: clears the pasteboard and populates it with UTI-typed data
        // from NSPasteboardItems. We restore the legacy-typed pasteboard data afterwards so that WP
        // read paths (which expect legacy types) can find this data in the original order.
        RetainPtr<NSArray<NSString *>> savedLegacyPasteboardTypes;
        RetainPtr<NSMutableDictionary<NSString *, NSData *>> savedLegacyPasteboardData;

        if (delegateSubstituted) {
            // The delegate supplied its own items and owns the pasteboard, so WebKit's promised-image
            // data (if any) is unused for this drag. Clear it so it cannot leak into a later drag.
            protectedThis->clearPromisedImageDragData();
            draggingItems = adjustedItems;
        } else if (promisedAttachmentInfo) {
            RefPtr attachment = page->attachmentForIdentifier(promisedAttachmentInfo.attachmentIdentifier);
            if (!attachment) {
                protectedThis->cancelDrag();
                return;
            }
            RetainPtr utiType = attachment->utiType().createNSString();
            if (![utiType length]) {
                protectedThis->cancelDrag();
                return;
            }
            RetainPtr fileName = attachment->fileName().createNSString();
            RetainPtr provider = adoptNS([[NSFilePromiseProvider alloc] initWithFileType:utiType.get() delegate:(id<NSFilePromiseProviderDelegate>)view.get()]);
            RetainPtr context = adoptNS([[WKPromisedAttachmentContext alloc] initWithIdentifier:promisedAttachmentInfo.attachmentIdentifier.createNSString().get() fileName:fileName.get()]);
            [provider setUserInfo:context.get()];
            RetainPtr defaultDraggingItem = adoptNS([[NSDraggingItem alloc] initWithPasteboardWriter:provider.get()]);
            [defaultDraggingItem setDraggingFrame:draggingFrame contents:dragNSImage];
            draggingItems = @[ defaultDraggingItem.get() ];
        } else if (canUseFilePromiseForImageDrag) {
            RetainPtr imageUTI = protectedThis->m_promisedImageDragData->imageUTI.createNSString();
            RetainPtr provider = adoptNS([[NSFilePromiseProvider alloc] initWithFileType:imageUTI.get() delegate:(id<NSFilePromiseProviderDelegate>)view.get()]);
            RetainPtr defaultDraggingItem = adoptNS([[NSDraggingItem alloc] initWithPasteboardWriter:provider.get()]);
            [defaultDraggingItem setDraggingFrame:draggingFrame contents:dragNSImage];
            draggingItems = @[ defaultDraggingItem.get() ];
        } else {
            protectedThis->clearPromisedImageDragData();

            // NSPasteboardItem here is a placeholder to satisfy the NSDraggingItem initializer.
            // The real data lives in the saved legacy state and is restored once the drag session starts.
            savedLegacyPasteboardTypes = adoptNS([[pasteboard types] copy]);
            savedLegacyPasteboardData = adoptNS([[NSMutableDictionary alloc] init]);
            for (NSString *type in [pasteboard types]) {
                if (RetainPtr data = [pasteboard dataForType:type])
                    [savedLegacyPasteboardData setObject:data.get() forKey:type];
            }
            RetainPtr pasteboardItem = adoptNS([[NSPasteboardItem alloc] init]);
            [pasteboardItem setData:[NSData data] forType:UTTypeData.identifier];
            RetainPtr defaultDraggingItem = adoptNS([[NSDraggingItem alloc] initWithPasteboardWriter:pasteboardItem.get()]);
            [defaultDraggingItem setDraggingFrame:draggingFrame contents:dragNSImage];
            draggingItems = @[ defaultDraggingItem.get() ];
        }

#if HAVE(APPKIT_GESTURES_SUPPORT)
        RetainPtr gestureController = protectedThis->appKitGestureController();
        if (RetainPtr gesture = [gestureController activeDragGestureRecognizer]) {
            RetainPtr session = [view beginDraggingSessionWithItems:draggingItems.get() gesture:gesture source:static_cast<id<NSDraggingSource>>(view.get())];
            [gestureController setGestureDraggingSession:session.get()];
            if (!session) {
                protectedThis->cancelDrag();
                return;
            }
        } else
#endif
        {
            [view beginDraggingSessionWithItems:draggingItems.get() event:lastMouseDownEvent source:static_cast<id<NSDraggingSource>>(view.get())];
        }

        if (delegateSubstituted) {
            // The delegate's writers own the pasteboard; skip WebKit's own data population.
            page->didStartDrag(frameID);
        } else if (promisedAttachmentInfo) {
            for (auto& [type, data] : borrow(promisedAttachmentInfo.additionalTypesAndData)) {
                RetainPtr nsData = protect(*data)->createNSData();
                [pasteboard setData:nsData.get() forType:type.createNSString().get()];
            }
            // FIXME: should we plumb the frameID for promised blobs?
            page->didStartDrag();
        } else if (isImageDrag) {
            protectedThis->writePromisedImageDragDataToPasteboard(pasteboard.get());
            if (page->sessionID().isEphemeral())
                [pasteboard _setExpirationDate:[NSDate dateWithTimeIntervalSinceNow:pasteboardExpirationDelay.seconds()]];
            page->didStartDrag(frameID);
        } else {
            if (savedLegacyPasteboardTypes && [savedLegacyPasteboardTypes count]) {
                [pasteboard clearContents];
                [pasteboard addTypes:savedLegacyPasteboardTypes.get() owner:nil];
                for (NSString *type in savedLegacyPasteboardTypes.get()) {
                    if (RetainPtr data = [savedLegacyPasteboardData objectForKey:type])
                        [pasteboard setData:data.get() forType:type];
                }
                if (page->sessionID().isEphemeral())
                    [pasteboard _setExpirationDate:[NSDate dateWithTimeIntervalSinceNow:pasteboardExpirationDelay.seconds()]];
            }
            [pasteboard setString:@"" forType:PasteboardTypes::WebDummyPboardType];
            page->didStartDrag(frameID);
        }

        END_BLOCK_OBJC_EXCEPTIONS
    });

#if ENABLE(DRAG_SOURCE_CUSTOMIZATION)
    if (RetainPtr view = this->view()) {
        RetainPtr placeholderWriter = adoptNS([[NSPasteboardItem alloc] init]);
        [placeholderWriter setData:[NSData data] forType:UTTypeData.identifier];
        RetainPtr contextDraggingItem = adoptNS([[NSDraggingItem alloc] initWithPasteboardWriter:placeholderWriter]);
        [contextDraggingItem setDraggingFrame:draggingFrame contents:dragNSImage];
        [view _web_draggingItemsForDraggingItem:contextDraggingItem atLocation:item.eventPositionInMainFrameViewCoordinates completionHandler:startDraggingSessionWithItems.get()];
    } else
#endif
        startDraggingSessionWithItems(nil);

    END_BLOCK_OBJC_EXCEPTIONS
}

static bool matchesExtensionOrEquivalent(const String& filename, const String& extension)
{
    return filename.endsWithIgnoringASCIICase(makeString('.', extension))
        || (equalLettersIgnoringASCIICase(extension, "jpeg"_s) && filename.endsWithIgnoringASCIICase(".jpg"_s));
}

void WebViewImpl::setPromisedDataForImage(Ref<WebCore::BitmapImage>&& image, const String& filename, const String& extension, const String& title, const String& url, const String& visibleURL, RefPtr<WebCore::FragmentedSharedBuffer>&& archiveBuffer, const String&, const String& originIdentifier)
{
    String filenameWithExtension = filename;
    if (!matchesExtensionOrEquivalent(filename, extension))
        filenameWithExtension = makeString(filename, '.', extension);

    String uti = image->uti();

    m_promisedImageDragData = {
        .image = WTF::move(image),
        .filename = WTF::move(filenameWithExtension),
        .extension = extension,
        .title = title,
        .url = url,
        .visibleURL = visibleURL,
        .imageUTI = WTF::move(uti),
        .archiveBuffer = WTF::move(archiveBuffer),
        .originIdentifier = originIdentifier,
    };
}

WebCore::DragData WebViewImpl::makeDragDataForSwift(RetainPtr<NSObject> draggingInfo, WebCore::IntPoint client, WebCore::IntPoint global, NSDragOperation sourceOperationMask, uint8_t applicationFlagBits, bool hasDestinationAction, NSUInteger destinationAction, RetainPtr<NSArray> promisedFileMIMETypes) const
{
    auto destinationActionMask = hasDestinationAction ? coreDragDestinationActionMask(static_cast<WKDragDestinationAction>(destinationAction)) : WebCore::anyDragDestinationAction();
    WebCore::DragData dragData((id<NSDraggingInfo>)draggingInfo.get(), client, global, coreDragOperationMask(sourceOperationMask), OptionSet<WebCore::DragApplicationFlags>::fromRaw(applicationFlagBits), destinationActionMask, m_page->webPageIDInMainFrameProcess());
    if (hasDestinationAction)
        dragData.setPromisedFileMIMETypes(makeVector<String>(promisedFileMIMETypes.get()));
    return dragData;
}

WebCore::IntPoint WebViewImpl::globalPointForSwift(CGPoint point, RetainPtr<NSWindow> window) const
{
    return WebCore::IntPoint(WebCore::globalPoint(point, window.get()));
}

void WebViewImpl::dragEndedForSwift(WebCore::IntPoint client, WebCore::IntPoint global, NSDragOperation operation)
{
    m_page->dragEnded(client, global, coreDragOperationMask(operation));
}

bool WebViewImpl::handleLegacyFilesPromisePasteboardForSwift(RetainPtr<NSObject> draggingInfo, WebCore::DragData dragData)
{
    return handleLegacyFilesPromisePasteboard((id<NSDraggingInfo>)draggingInfo.get(), Box<WebCore::DragData>::create(WTF::move(dragData)), page(), m_view.get());
}

bool WebViewImpl::handleLegacyFilesPasteboardForSwift(RetainPtr<NSObject> draggingInfo, WebCore::DragData dragData)
{
    return handleLegacyFilesPasteboard((id<NSDraggingInfo>)draggingInfo.get(), Box<WebCore::DragData>::create(WTF::move(dragData)), page());
}

void WebViewImpl::performDragOperationWithoutFiles(WebCore::DragData dragData, String pasteboardName)
{
    SandboxExtension::Handle sandboxExtensionHandle;
    Vector<SandboxExtension::Handle> sandboxExtensionForUpload;
    m_page->performDragOperation(dragData, pasteboardName, WTF::move(sandboxExtensionHandle), WTF::move(sandboxExtensionForUpload));
}

RetainPtr<NSArray> WebViewImpl::promiseReceiverFileTypesForSwift(RetainPtr<NSObject> draggingInfo) const
{
    RetainPtr fileTypes = adoptNS([[NSMutableArray alloc] init]);
    [(id<NSDraggingInfo>)draggingInfo.get() enumerateDraggingItemsWithOptions:0 forView:m_view.get().get() classes:@[NSFilePromiseReceiver.class] searchOptions:@{ } usingBlock:^(NSDraggingItem *item, NSInteger, BOOL *) {
        RetainPtr receiver = dynamic_objc_cast<NSFilePromiseReceiver>(item.item);
        if (!receiver)
            return;
        for (NSString *typeIdentifier in [receiver fileTypes])
            [fileTypes addObject:typeIdentifier];
    }];
    return fileTypes;
}

bool WebViewImpl::promisedImageHasDataForSwift() const
{
    return m_promisedImageDragData && m_promisedImageDragData->image->data();
}

RetainPtr<NSData> WebViewImpl::promisedImageDataForSwift() const
{
    if (!m_promisedImageDragData)
        return nullptr;
    if (RefPtr data = m_promisedImageDragData->image->data())
        return data->makeContiguous()->createNSData();
    return nullptr;
}

String WebViewImpl::promisedImageUTIForSwift() const
{
    return m_promisedImageDragData ? m_promisedImageDragData->image->uti() : String();
}

RetainPtr<NSData> WebViewImpl::promisedImageArchiveDataForSwift() const
{
    if (!m_promisedImageDragData)
        return nullptr;
    if (RefPtr archiveBuffer = m_promisedImageDragData->archiveBuffer)
        return archiveBuffer->makeContiguous()->createNSData();
    return nullptr;
}

void WebViewImpl::setPasteboardExpirationForSwift(RetainPtr<NSPasteboard> pasteboard)
{
    [pasteboard _setExpirationDate:[NSDate dateWithTimeIntervalSinceNow:pasteboardExpirationDelay.seconds()]];
}

bool WebViewImpl::writeAttachmentFileWrapperToURL(String attachmentIdentifier, RetainPtr<NSURL> fileURL, void(^completionHandler)(NSError *))
{
    RefPtr attachment = m_page->attachmentForIdentifier(attachmentIdentifier);
    if (!attachment)
        return false;
    attachment->doWithFileWrapper([fileURL = WTF::move(fileURL), completionHandler = makeBlockPtr(completionHandler)](NSFileWrapper *fileWrapper) {
        NSError *attachmentWritingError = nil;
        if ([fileWrapper writeToURL:fileURL.get() options:0 originalContentsURL:nil error:&attachmentWritingError])
            completionHandler.get()(nil);
        else
            completionHandler.get()(attachmentWritingError);
    });
    return true;
}

RetainPtr<NSData> WebViewImpl::promisedImageTIFFDataForSwift() const
{
    if (!m_promisedImageDragData)
        return nullptr;
    Ref promisedImage = m_promisedImageDragData->image;
    if (RetainPtr tiffData = promisedImage->adapter().tiffRepresentation(WebCore::ImageDrawDescriptor { WebCore::ConcreteObjectSize::fixed(promisedImage->size()) }))
        return (__bridge NSData *)tiffData.get();
    return nullptr;
}

void WebViewImpl::writePromisedImageOriginForSwift(RetainPtr<NSPasteboard> pasteboard)
{
    if (!m_promisedImageDragData || m_promisedImageDragData->originIdentifier.isEmpty())
        return;
    WebCore::PasteboardCustomData customData;
    customData.setOrigin(m_promisedImageDragData->originIdentifier);
    [pasteboard setData:customData.createSharedBuffer()->createNSData().get() forType:@(WebCore::PasteboardCustomData::cocoaType().characters())];
}

bool WebViewImpl::pasteboardCustomDataOriginMatches(RetainPtr<NSPasteboard> pasteboard, String origin)
{
    RetainPtr data = [pasteboard dataForType:RetainPtr { @(WebCore::PasteboardCustomData::cocoaType().characters()) }.get()];
    auto buffer = WebCore::SharedBuffer::create(data.get());
    return WebCore::PasteboardCustomData::fromSharedBuffer(buffer.get()).origin() == origin;
}

void WebViewImpl::setDOMPasteState(RetainPtr<NSMenu> menu, RetainPtr<NSObject> menuDelegate, DOMPasteAccessReply reply, WebCore::FrameIdentifier frameID)
{
    m_domPasteState = DOMPasteState { WTF::move(menu), WTF::move(menuDelegate), reply.take(), frameID };
}

void WebViewImpl::hideDOMPasteMenuWithResult(WebCore::DOMPasteAccessResponse response)
{
    if (!m_domPasteState)
        return;

    auto [menu, menuDelegate, requestHandler, requestFrame] = *std::exchange(m_domPasteState, std::nullopt);

    ASSERT(requestHandler);
    if (requestHandler)
        requestHandler(response);

    [menu removeAllItems];
    [menu update];
    [menu cancelTracking];
}

void WebViewImpl::grantAccessToCurrentPasteboardDataThenReply(String pasteboardName, WebCore::FrameIdentifier frameID, DOMPasteAccessReply reply)
{
    m_page->grantAccessToCurrentPasteboardData(pasteboardName, [completion = reply.take()] mutable {
        completion(WebCore::DOMPasteAccessResponse::GrantedForGesture);
    }, frameID);
}

void WebViewImpl::grantAccessToCurrentPasteboardDataForState(String pasteboardName)
{
    m_page->grantAccessToCurrentPasteboardData(pasteboardName, [] { }, m_domPasteState.transform([](const auto& state) {
        return state.requestFrame;
    }));
}

static RetainPtr<CGImageRef> takeWindowSnapshot(CGSWindowID windowID, bool captureAtNominalResolution, ForceSoftwareCapturingViewportSnapshot forceSoftwareCapturing)
{
    // FIXME <https://webkit.org/b/277572>: CGSHWCaptureWindowList is currently bugged where
    // the kCGSCaptureIgnoreGlobalClipShape option has no effect and the resulting screenshot
    // still contains the window's rounded corners. There are WPT tests relying on comparing
    // WebDriver's screenshots that cannot tolerate this inconsistency, especially due to
    // CGSHWCaptureWindowList not always succeeding. So for WebDriver only, we bypass that bug
    // and always use deprecated CGWindowListCreateImage instead.

    if (forceSoftwareCapturing == ForceSoftwareCapturingViewportSnapshot::No) {
        CGSWindowCaptureOptions options = kCGSCaptureIgnoreGlobalClipShape;
        if (captureAtNominalResolution)
            options |= kCGSWindowCaptureNominalResolution;
        RetainPtr<CFArrayRef> windowSnapshotImages = adoptCF(CGSHWCaptureWindowList(CGSMainConnectionID(), &windowID, 1, options));

        if (windowSnapshotImages && CFArrayGetCount(windowSnapshotImages.get()))
            return checked_cf_cast<CGImageRef>(CFArrayGetValueAtIndex(windowSnapshotImages.get(), 0));
    }

    // Fall back to the non-hardware capture path if we didn't get a snapshot
    // (which usually happens if the window is fully off-screen).
    CGWindowImageOption imageOptions = kCGWindowImageBoundsIgnoreFraming | kCGWindowImageShouldBeOpaque;
    if (captureAtNominalResolution)
        imageOptions |= kCGWindowImageNominalResolution;
    return WebCore::cgWindowListCreateImage(CGRectNull, kCGWindowListOptionIncludingWindow, windowID, imageOptions);
}

RefPtr<ViewSnapshot> WebViewImpl::takeViewSnapshot()
{
    return takeViewSnapshot(ForceSoftwareCapturingViewportSnapshot::No);
}

RefPtr<ViewSnapshot> WebViewImpl::takeViewSnapshot(ForceSoftwareCapturingViewportSnapshot forceSoftwareCapturing)
{
    RetainPtr window = WebViewImpl::window();

    CGSWindowID windowID = (CGSWindowID)window.get().windowNumber;
    if (!windowID || !window.get().isVisible)
        return nullptr;

    RetainPtr<CGImageRef> windowSnapshotImage = takeWindowSnapshot(windowID, false, forceSoftwareCapturing);
    if (!windowSnapshotImage)
        return nullptr;

    // Work around <rdar://problem/17084993>; re-request the snapshot at kCGWindowImageNominalResolution if it was captured at the wrong scale.
    CGFloat desiredSnapshotWidth = window.get().frame.size.width * window.get().screen.backingScaleFactor;
    if (CGImageGetWidth(windowSnapshotImage.get()) != desiredSnapshotWidth)
        windowSnapshotImage = takeWindowSnapshot(windowID, true, forceSoftwareCapturing);

    if (!windowSnapshotImage)
        return nullptr;

    NSRect windowCaptureRect;
    WebCore::FloatRect boundsForCustomSwipeViews = protect(ensureGestureController())->windowRelativeBoundsForCustomSwipeViews();
    if (!boundsForCustomSwipeViews.isEmpty())
        windowCaptureRect = boundsForCustomSwipeViews;
    else {
        RetainPtr view = m_view.get();
        FloatRect unobscuredBounds = [view bounds];
        unobscuredBounds.contract(m_page->obscuredContentInsets());
        windowCaptureRect = [view convertRect:unobscuredBounds toView:nil];
    }

    NSRect windowCaptureScreenRect = [window convertRectToScreen:windowCaptureRect];
    CGRect windowScreenRect;
    CGSGetScreenRectForWindow(CGSMainConnectionID(), (CGSWindowID)[window windowNumber], &windowScreenRect);

    NSRect croppedImageRect = windowCaptureRect;
    croppedImageRect.origin.y = windowScreenRect.size.height - windowCaptureScreenRect.size.height - NSMinY(windowCaptureRect);

    auto croppedSnapshotImage = adoptCF(CGImageCreateWithImageInRect(windowSnapshotImage.get(), NSRectToCGRect([window convertRectToBacking:croppedImageRect])));

    auto surface = WebCore::IOSurface::createFromImage(nullptr, croppedSnapshotImage.get());
    if (!surface)
        return nullptr;

    return ViewSnapshot::create(WTF::move(surface));
}

void WebViewImpl::saveBackForwardSnapshotForCurrentItem()
{
    if (RefPtr item = m_page->backForwardList().currentItem())
        m_page->recordNavigationSnapshot(*item);
}

void WebViewImpl::insertTextPlaceholderWithSize(CGSize size, void(^completionHandler)(NSTextPlaceholder *placeholder))
{
    m_page->insertTextPlaceholder(WebCore::IntSize { size }, [completionHandler = makeBlockPtr(completionHandler)](const std::optional<WebCore::ElementContext>& placeholder) {
        if (!placeholder) {
            completionHandler(nil);
            return;
        }
        completionHandler(adoptNS([[WKTextPlaceholder alloc] initWithElementContext:*placeholder]).get());
    });
}

void WebViewImpl::removeTextPlaceholder(NSTextPlaceholder *placeholder, bool willInsertText, void(^completionHandler)())
{
    // FIXME: Implement support for willInsertText. See <https://bugs.webkit.org/show_bug.cgi?id=208747>.
    if (RetainPtr wkTextPlaceholder = dynamic_objc_cast<WKTextPlaceholder>(placeholder))
        m_page->removeTextPlaceholder([wkTextPlaceholder elementContext], makeBlockPtr(completionHandler));
    else
        completionHandler();
}

#if ENABLE(WRITING_TOOLS)

WebCore::WritingTools::Behavior WebViewImpl::configurationWritingToolsBehaviorForSwift() const
{
    return m_page->configuration().writingToolsBehavior();
}

void WebViewImpl::showWritingToolsForSwift(WTRequestedTool tool, NSRect selectionRect, NSView *view)
{
ALLOW_DEPRECATED_DECLARATIONS_BEGIN
    [[PAL::getWTWritingToolsClassSingleton() sharedInstance] showTool:tool forSelectionRect:selectionRect ofView:view forDelegate:(NSObject<WTWritingToolsDelegate> *)view];
ALLOW_DEPRECATED_DECLARATIONS_END
}

void WebViewImpl::scheduleShowWritingToolsAffordanceForSwift(NSRect selectionRect, NSView *view)
{
    [[PAL::getWTWritingToolsClassSingleton() sharedInstance] scheduleShowAffordanceForSelectionRect:selectionRect ofView:view forDelegate:(NSObject<WTWritingToolsDelegate> *)view];
}

bool WebViewImpl::writingToolsViewControllerIsAvailableForSwift()
{
    return [PAL::getWTWritingToolsViewControllerClassSingleton() isAvailable];
}

#if HAVE(APPKIT_SIRI_AFFORDANCE)
bool WebViewImpl::writingToolsViewControllerIsEnhancedSiriAvailableForSwift()
{
    return [PAL::getWTWritingToolsViewControllerClassSingleton() isEnhancedSiriAvailable];
}
#endif

void WebViewImpl::addTextAnimationForAnimationID(WTF::UUID uuid, const WebCore::TextAnimationData& data)
{
    if (!protect(m_page->preferences())->textAnimationsEnabled())
        return;

    if (!m_textAnimationTypeManager)
        lazyInitialize(m_textAnimationTypeManager, adoptNS([[WKTextAnimationManager alloc] initWithWebView:protect(view()).get()]));

    RetainPtr<NSUUID> unanimatedRangeID;
    if (data.unanimatedRangeUUID)
        unanimatedRangeID = data.unanimatedRangeUUID->createNSUUID();
    [m_textAnimationTypeManager addTextAnimationForAnimationID:uuid.createNSUUID().get() style:data.style runMode:data.runMode unanimatedRangeID:unanimatedRangeID.get()];
}

#if ENABLE(WRITING_TOOLS_TEXT_EFFECTS)
void WebViewImpl::addTextEffectForID(NSUUID *uuid, const WebCore::TextEffectData& data)
{
    if (!protect(m_page->preferences())->textEffectsEnabled())
        return;

    if (!m_textEffectManager)
        lazyInitialize(m_textEffectManager, adoptNS([[WKTextEffectManager alloc] initWithWebView:view()]));

    [m_textEffectManager addTextEffectForID:uuid withData:data];
}

void WebViewImpl::removeTextEffectForID(NSUUID *uuid)
{
    if (!protect(m_page->preferences())->textEffectsEnabled())
        return;

    [m_textEffectManager removeTextEffectForID:uuid];
}
#endif // ENABLE(WRITING_TOOLS_TEXT_EFFECTS)

#endif // ENABLE(WRITING_TOOLS)

ViewGestureController& WebViewImpl::ensureGestureController() LIFETIME_BOUND
{
    if (!m_gestureController)
        m_gestureController = ViewGestureController::create(m_page);
    return *m_gestureController;
}

RetainPtr<NSArray> WebViewImpl::pdfHUDViews() const
{
    return createNSArray(_pdfHUDViews.values(), [](auto& hud) {
        return hud.get();
    });
}

bool WebViewImpl::editorStateHasPostLayoutData() const
{
    return m_page->editorState().hasPostLayoutData();
}

bool WebViewImpl::editorStateSelectionIsRange() const
{
    return m_page->editorState().selectionType == WebCore::SelectionType::Range;
}

bool WebViewImpl::editorStateIsEditableOrRanged() const
{
    return m_page->editorState().isEditableOrRanged();
}

bool WebViewImpl::editorStateHasComposition() const
{
    return m_page->editorState().hasComposition;
}

bool WebViewImpl::editorStateCanEnableWritingSuggestions() const
{
    auto& editorState = m_page->editorState();
    return editorState.hasPostLayoutData() && editorState.postLayoutData->canEnableWritingSuggestions;
}

WebCore::IntRect WebViewImpl::editorStateSelectionBoundingRect() const
{
    auto& editorState = m_page->editorState();
    return editorState.hasPostLayoutData() ? editorState.postLayoutData->selectionBoundingRect : WebCore::IntRect { };
}

bool WebViewImpl::editorStateSelectionIsTransparentOrFullyClipped() const
{
    auto& editorState = m_page->editorState();
    return editorState.hasPostLayoutData() && editorState.postLayoutData->selectionIsTransparentOrFullyClipped;
}

bool WebViewImpl::editorStateIsContentEditable() const
{
    return m_page->editorState().isContentEditable;
}

void WebViewImpl::updateContentRelativeViewsHysteresisForSwift(ContentRelativeChildViewsSuppressionType type)
{
    switch (type) {
    case ContentRelativeChildViewsSuppressionType::Remove:
        return m_contentRelativeViewsHysteresis->start();

    case ContentRelativeChildViewsSuppressionType::Restore:
        return m_contentRelativeViewsHysteresis->stop();

    case ContentRelativeChildViewsSuppressionType::TemporarilyRemove:
        return m_contentRelativeViewsHysteresis->impulse();
    }
}

bool WebViewImpl::viewHasWindowForSwift() const
{
    return !![m_view.get() window];
}

bool WebViewImpl::viewWindowIsKeyForSwift() const
{
    return [m_view.get() window].isKeyWindow;
}

#if ENABLE(IMAGE_ANALYSIS)
bool WebViewImpl::hasQuickLookPreviewControllerForSwift() const
{
    return !!m_page->quickLookPreviewController();
}
#endif

WebCore::FloatBoxExtent WebViewImpl::pageObscuredContentInsetsForSwift() const
{
    return m_page->obscuredContentInsets();
}

void WebViewImpl::requestDataDetectorsBubbleClosureForSwift()
{
    if (PAL::isDataDetectorsFrameworkAvailable())
        [[PAL::getDDActionsManagerClassSingleton() sharedManager] requestBubbleClosureUnanchorOnFailure:YES];
}

void WebViewImpl::dismissCorrectionPanelIgnoredForSwift()
{
    m_pageClient->dismissCorrectionPanel(WebCore::ReasonForDismissingAlternativeText::Ignored);
}

bool WebViewImpl::editorStateIsInPasswordField() const
{
    return m_page->editorState().isInPasswordField;
}

bool WebViewImpl::editorStateInputMethodUsesCorrectKeyEventOrder() const
{
    return m_page->editorState().inputMethodUsesCorrectKeyEventOrder;
}

bool WebViewImpl::editorStateInputMethodMustUseCompositionEvents() const
{
    return m_page->editorState().inputMethodMustUseCompositionEvents;
}

void WebViewImpl::handleKeyboardEventForSwift(RetainPtr<NSEvent> event, bool handledByInputMethod, bool replacesSoftSpace, const Vector<WebCore::KeypressCommand>& commands)
{
    m_page->handleKeyboardEvent(NativeWebKeyboardEvent::create(event.get(), handledByInputMethod, replacesSoftSpace, commands));
}

void WebViewImpl::autoreleaseEventForSwift(RetainPtr<NSEvent> event)
{
    event.autorelease();
}

void WebViewImpl::handleEventByInputMethodForSwift(NSTextInputContext *context, NSEvent *event, void (^completionHandler)(BOOL handled))
{
    [context handleEventByInputMethod:event completionHandler:completionHandler];
}

void WebViewImpl::setCustomSwipeViews(NSArray *customSwipeViews)
{
    if (!customSwipeViews.count && !m_gestureController)
        return;

    Vector<RetainPtr<NSView>> views(ReserveCapacityTag { }, customSwipeViews.count);
    for (NSView *view in customSwipeViews)
        views.append(view);

    protect(ensureGestureController())->setCustomSwipeViews(views);
}

FloatRect WebViewImpl::windowRelativeBoundsForCustomSwipeViews() const
{
    if (!m_gestureController)
        return { };

    return protect(gestureController())->windowRelativeBoundsForCustomSwipeViews();
}

FloatBoxExtent WebViewImpl::customSwipeViewsObscuredContentInsets() const
{
    if (!m_gestureController)
        return { };

    return m_gestureController->customSwipeViewsObscuredContentInsets();
}

void WebViewImpl::setDidMoveSwipeSnapshotCallback(BlockPtr<void (CGRect)>&& callback)
{
    if (!m_allowsBackForwardNavigationGestures)
        return;

    protect(ensureGestureController())->setDidMoveSwipeSnapshotCallback(WTF::move(callback));
}

#if ENABLE(MAC_GESTURE_EVENTS)

void WebViewImpl::gestureEventWasNotHandledByWebCore(const NativeWebGestureEvent& event)
{
    if (RetainPtr nativeEvent = event.nativeEvent()) {
        [m_view.get() _web_gestureEventWasNotHandledByWebCore:nativeEvent];
        return;
    }

#if HAVE(APPKIT_GESTURES_SUPPORT)
    if (event.type() == WebEventType::GestureChange && event.kind() == NativeWebGestureEvent::Kind::Magnification && event.gestureScale())
        [appKitGestureController() transformGestureWasNotHandledByContent];
#endif

    if (event.kind() != NativeWebGestureEvent::Kind::Magnification || !event.allowsNativeZoom())
        return;

    auto eventPhase = WebEventFactory::toNativeEventPhase(event.phase());
    auto locationInWindow = [m_view.get() convertPoint:event.positionInRootView() toView:nil];

    [m_view.get() _web_magnificationGestureEventWasNotHandledByWebCoreWithPhase:eventPhase magnification:event.gestureScale() locationInWindow:locationInWindow];
}

#endif

// FIXME: Move this to Swift when the attribute enumeration's block reaches Swift without an unsafe pointer.
bool WebViewImpl::hasTextCompletionAttribute(NSAttributedString * _Nullable string)
{
#if HAVE(INLINE_PREDICTIONS)
    __block bool hasTextCompletion = false;
    [string enumerateAttribute:NSTextCompletionAttributeName inRange:NSMakeRange(0, string.length) options:0 usingBlock:^(id value, NSRange, BOOL *stop) {
        if ([value respondsToSelector:@selector(boolValue)] && [value boolValue]) {
            hasTextCompletion = true;
            *stop = YES;
        }
    }];
    return hasTextCompletion;
#else
    UNUSED_PARAM(string);
    return false;
#endif
}

void WebViewImpl::getSelectedRangeAsyncForSwift(CompletionHandler<void(TextInputRanges)>&& completionHandler)
{
    m_page->getSelectedRangeAsync([completionHandler = WTF::move(completionHandler)](const EditingRange& selectedRange, const EditingRange& compositionRange) mutable {
        completionHandler(TextInputRanges { selectedRange, compositionRange });
    });
}

void WebViewImpl::getMarkedRangeAsyncForSwift(CompletionHandler<void(NSRange)>&& completionHandler)
{
    m_page->getMarkedRangeAsync([completionHandler = WTF::move(completionHandler)](const EditingRange& markedRange) mutable {
        completionHandler(markedRange);
    });
}

void WebViewImpl::attributedSubstringForCharacterRangeAsyncForSwift(NSRange range, CompletionHandler<void(TextInputSubstring)>&& completionHandler)
{
    m_page->attributedSubstringForCharacterRangeAsync(range, [completionHandler = WTF::move(completionHandler)](const WebCore::AttributedString& string, const EditingRange& actualRange) mutable {
        completionHandler(TextInputSubstring { string.nsAttributedString(), actualRange });
    });
}

void WebViewImpl::firstRectForCharacterRangeAsyncForSwift(NSRange range, CompletionHandler<void(TextInputRect)>&& completionHandler)
{
    m_page->firstRectForCharacterRangeAsync(range, [completionHandler = WTF::move(completionHandler)](const WebCore::IntRect& rect, const EditingRange& actualRange) mutable {
        completionHandler(TextInputRect { rect, actualRange });
    });
}

void WebViewImpl::insertTextAsyncForSwift(const String& eventText, NSRange replacementRange, NSAttributedString * _Nullable source, bool replacesSoftSpace)
{
    Vector<WebCore::TextAlternativeWithRange> dictationAlternatives;
    InsertTextOptions options;
    if (source) {
        WebCore::collectDictationTextAlternatives(source, dictationAlternatives);
        options.registerUndoGroup = WebCore::shouldRegisterInsertionUndoGroup(source);
    }

    if (!dictationAlternatives.isEmpty()) {
        m_page->insertDictatedTextAsync(eventText, replacementRange, dictationAlternatives, WTF::move(options));
        return;
    }

    options.editingRangeIsRelativeTo = replacesSoftSpace ? EditingRangeIsRelativeTo::Paragraph : EditingRangeIsRelativeTo::EditableRoot;
    options.suppressSelectionUpdate = replacesSoftSpace;
    m_page->insertTextAsync(eventText, replacementRange, WTF::move(options));
}

void WebViewImpl::storeInsertTextCommandForSwift(const String& text, NSRange replacementRange)
{
    WebCore::KeypressCommand command("insertText:"_s, text, { }, { }, { }, EditingRange { replacementRange }.toCharacterRange());
    appendToFirstCollectedKeypressCommands(command);
    m_page->registerKeypressCommandName(command.commandName);
}

NSTextInputContext *WebViewImpl::inputContext()
{
    // Disable text input machinery when in non-editable content. An invisible inline input area affects performance, and can prevent Expose from working.
    if (!m_page->editorState().isContentEditable)
        return nil;

    return [protect(m_view) _web_superInputContext];
}

NSTextInputContext *WebViewImpl::inputContextForSelectionUpdates()
{
#if ENABLE(WRITING_TOOLS)
    if (!shouldSendSelectionUpdatesForWritingToolsAffordance())
        return inputContext();
#endif

    if (!m_page->editorState().isEditableOrRanged() && !m_lastEditorStateWasEditableOrRanged)
        return nil;

    return [protect(m_view) _web_superInputContext];
}

bool WebViewImpl::hasInputContextForSelectionUpdates()
{
    return !!inputContextForSelectionUpdates();
}

#if HAVE(REDESIGNED_TEXT_CURSOR)
static BOOL shouldUseHighlightsForMarkedText(NSAttributedString *string)
{
    __block BOOL result = NO;

    [string enumerateAttributesInRange:NSMakeRange(0, string.length) options:0 usingBlock:^(NSDictionary<NSAttributedStringKey, id> *attributes, NSRange, BOOL *stop) {
        BOOL hasUnderlineStyle = !![attributes objectForKey:NSUnderlineStyleAttributeName];
        BOOL hasUnderlineColor = !![attributes objectForKey:NSUnderlineColorAttributeName];

        BOOL hasBackgroundColor = !![attributes objectForKey:NSBackgroundColorAttributeName];
        BOOL hasForegroundColor = !![attributes objectForKey:NSForegroundColorAttributeName];

        // Marked text may be represented either as an underline or a highlight; this mode is dictated
        // by the attributes it has, and therefore having both types of attributes is not allowed.
        ASSERT(!((hasUnderlineStyle || hasUnderlineColor) && (hasBackgroundColor || hasForegroundColor)));

        if (hasUnderlineStyle || hasUnderlineColor) {
            result = NO;
            *stop = YES;
        } else if (hasBackgroundColor || hasForegroundColor) {
            result = YES;
            *stop = YES;
        }
    }];

    return result;
}

static Vector<WebCore::CompositionHighlight> compositionHighlights(NSAttributedString *string)
{
    if (!string.length)
        return { };

    const Vector highlights = [&] {
        Vector<WebCore::CompositionHighlight> highlights;
        [string enumerateAttributesInRange:NSMakeRange(0, string.length) options:0 usingBlock:[&highlights](NSDictionary<NSAttributedStringKey, id> *attributes, NSRange range, BOOL *) {
            std::optional<WebCore::Color> backgroundHighlightColor;
            if (RetainPtr backgroundColor = dynamic_objc_cast<WebCore::CocoaColor>(attributes[NSBackgroundColorAttributeName]))
                backgroundHighlightColor = WebCore::colorFromCocoaColor(backgroundColor.get());

            std::optional<WebCore::Color> foregroundHighlightColor;
            if (RetainPtr foregroundColor = dynamic_objc_cast<WebCore::CocoaColor>(attributes[NSForegroundColorAttributeName]))
                foregroundHighlightColor = WebCore::colorFromCocoaColor(foregroundColor.get());

            highlights.append({ static_cast<unsigned>(range.location), static_cast<unsigned>(NSMaxRange(range)), backgroundHighlightColor, foregroundHighlightColor });
        }];

        std::ranges::sort(highlights);

        return highlights;
    }();

    Vector<WebCore::CompositionHighlight> mergedHighlights(ReserveCapacityTag { }, highlights.size());
    for (auto& highlight : highlights) {
        if (mergedHighlights.isEmpty() || mergedHighlights.last().backgroundColor != highlight.backgroundColor || mergedHighlights.last().foregroundColor != highlight.foregroundColor)
            mergedHighlights.append(highlight);
        else
            mergedHighlights.last().endOffset = highlight.endOffset;
    }

    mergedHighlights.shrinkToFit();
    return mergedHighlights;
}
#endif

static Vector<WebCore::CompositionUnderline> compositionUnderlines(NSAttributedString *string)
{
    if (!string.length)
        return { };

    Vector<WebCore::CompositionUnderline> mergedUnderlines;

#if HAVE(INLINE_PREDICTIONS) || HAVE(REDESIGNED_TEXT_CURSOR)
    const Vector underlines = [&] {
        Vector<WebCore::CompositionUnderline> underlines;
        [string enumerateAttributesInRange:NSMakeRange(0, string.length) options:0 usingBlock:[&underlines](NSDictionary<NSAttributedStringKey, id> *attributes, NSRange range, BOOL *) {
            RetainPtr style = dynamic_objc_cast<NSNumber>([attributes objectForKey:NSUnderlineStyleAttributeName]);
            if (!style)
                return;

            RetainPtr underlineColor = dynamic_objc_cast<NSColor>(attributes[NSUnderlineColorAttributeName]);
            bool isClear = [underlineColor isEqual:NSColor.clearColor];

            if (!isClear)
                underlines.append({ static_cast<unsigned>(range.location), static_cast<unsigned>(NSMaxRange(range)), WebCore::CompositionUnderlineColor::GivenColor, WebCore::Color::black, style.get().intValue > 1 });
        }];

        std::ranges::sort(underlines);

        return underlines;
    }();

    if (!underlines.isEmpty())
        mergedUnderlines.append({ underlines.first().startOffset, underlines.last().endOffset, WebCore::CompositionUnderlineColor::GivenColor, WebCore::Color::black, false });

    for (auto& underline : underlines) {
        if (underline.thick)
            mergedUnderlines.append(underline);
    }

    if (mergedUnderlines.size())
        return mergedUnderlines;
#endif

    int length = string.string.length;

    for (int i = 0; i < length;) {
        NSRange range;
        RetainPtr<NSDictionary> attrs = [string attributesAtIndex:i longestEffectiveRange:&range inRange:NSMakeRange(i, length - i)];

        if (RetainPtr style = dynamic_objc_cast<NSNumber>([attrs objectForKey:NSUnderlineStyleAttributeName])) {
            WebCore::Color color = WebCore::Color::black;
            WebCore::CompositionUnderlineColor compositionUnderlineColor = WebCore::CompositionUnderlineColor::TextColor;
            if (RetainPtr colorAttribute = dynamic_objc_cast<NSColor>([attrs objectForKey:NSUnderlineColorAttributeName])) {
                color = WebCore::colorFromCocoaColor(colorAttribute.get());
                compositionUnderlineColor = WebCore::CompositionUnderlineColor::GivenColor;
            }
            mergedUnderlines.append(WebCore::CompositionUnderline(range.location, NSMaxRange(range), compositionUnderlineColor, color, style.get().intValue > 1));
        }

        i = range.location + range.length;
    }

    return mergedUnderlines;
}

static void compositionDataForSwift(NSAttributedString * _Nullable source, const String& text, Vector<WebCore::CompositionUnderline>& underlines, Vector<WebCore::CompositionHighlight>& highlights)
{
    if (!source) {
        underlines.append(WebCore::CompositionUnderline(0, text.length(), WebCore::CompositionUnderlineColor::TextColor, WebCore::Color::black, false));
        return;
    }

#if HAVE(REDESIGNED_TEXT_CURSOR)
    if (shouldUseHighlightsForMarkedText(source)) {
        highlights = compositionHighlights(source);
        return;
    }
#endif
    underlines = compositionUnderlines(source);
}

void WebViewImpl::setCompositionAsyncForSwift(const String& text, NSAttributedString * _Nullable source, NSRange selectedRange, NSRange replacementRange)
{
    Vector<WebCore::CompositionUnderline> underlines;
    Vector<WebCore::CompositionHighlight> highlights;
    compositionDataForSwift(source, text, underlines, highlights);
    m_page->setCompositionAsync(text, WTF::move(underlines), WTF::move(highlights), { }, selectedRange, replacementRange);
}

void WebViewImpl::storeSetMarkedTextCommandForSwift(const String& text, NSAttributedString * _Nullable source, NSRange selectedRange, NSRange replacementRange)
{
    Vector<WebCore::CompositionUnderline> underlines;
    Vector<WebCore::CompositionHighlight> highlights;
    compositionDataForSwift(source, text, underlines, highlights);
    WebCore::KeypressCommand command("setMarkedText:"_s, text, WTF::move(underlines), WTF::move(highlights), EditingRange { selectedRange }.toCharacterRange(), EditingRange { replacementRange }.toCharacterRange());
    appendToFirstCollectedKeypressCommands(command);
    setStagedMarkedRange(selectedRange);
    m_page->registerKeypressCommandName(command.commandName);
}

// Synchronous NSTextInputClient is still implemented to catch spurious sync calls. Remove when that is no longer needed.

NSAttributedString *WebViewImpl::attributedSubstringForProposedRange(NSRange nsRange, NSRangePointer actualRange)
{
    ASSERT_NOT_REACHED();
    return nil;
}

NSRect WebViewImpl::firstRectForCharacterRange(NSRange range, NSRangePointer actualRange)
{
    ASSERT_NOT_REACHED();
    return NSZeroRect;
}

bool WebViewImpl::resolvePendingMouseEventState(uint64_t identifier, MouseEventState state)
{
    auto pendingEventItr = m_pendingMouseEvents.findIf([identifier](auto& event) {
        return event.identifier == identifier;
    });
    if (pendingEventItr == m_pendingMouseEvents.end() || pendingEventItr->state != MouseEventState::Pending)
        return false;
    pendingEventItr->state = state;
    return true;
}

void WebViewImpl::markPendingMouseEventsUnhandled()
{
    for (auto& pendingEvent : m_pendingMouseEvents) {
        if (pendingEvent.state == MouseEventState::Pending)
            pendingEvent.state = MouseEventState::Unhandled;
    }
}

void WebViewImpl::createFlagsChangedEventMonitor()
{
    if (m_flagsChangedEventMonitor)
        return;

    WeakPtr weakThis { *this };
    m_flagsChangedEventMonitor = [NSEvent addLocalMonitorForEventsMatchingMask:NSEventMaskFlagsChanged handler:[weakThis] (NSEvent *flagsChangedEvent) {
        if (CheckedPtr checkedThis = weakThis)
            checkedThis->scheduleMouseDidMoveOverElementForModifierFlagsChange(flagsChangedEvent);
        return flagsChangedEvent;
    }];
}

void WebViewImpl::removeFlagsChangedEventMonitor()
{
    if (!m_flagsChangedEventMonitor)
        return;

    [NSEvent removeMonitor:m_flagsChangedEventMonitor.get()];
    m_flagsChangedEventMonitor = nil;
}

bool WebViewImpl::hasFlagsChangedEventMonitor()
{
    return !!m_flagsChangedEventMonitor;
}

NODELETE static _WKRectEdge toWKRectEdge(WebCore::RectEdges<bool> edges)
{
    _WKRectEdge result = _WKRectEdgeNone;

    if (edges.left())
        result |= _WKRectEdgeLeft;

    if (edges.right())
        result |= _WKRectEdgeRight;

    if (edges.top())
        result |= _WKRectEdgeTop;

    if (edges.bottom())
        result |= _WKRectEdgeBottom;

    return result;
}

NODELETE static WebCore::RectEdges<bool> toRectEdges(_WKRectEdge edges)
{
    return {
        static_cast<bool>(edges & _WKRectEdgeTop),
        static_cast<bool>(edges & _WKRectEdgeRight),
        static_cast<bool>(edges & _WKRectEdgeBottom),
        static_cast<bool>(edges & _WKRectEdgeLeft),
    };
}

_WKRectEdge WebViewImpl::pinnedState()
{
    return toWKRectEdge(m_page->pinnedState());
}

_WKRectEdge WebViewImpl::rubberBandingEnabled()
{
    return toWKRectEdge(m_page->rubberBandableEdges());
}

void WebViewImpl::setRubberBandingEnabled(_WKRectEdge state)
{
    m_page->setRubberBandableEdges(toRectEdges(state));
}

#if HAVE(TOUCH_BAR)

bool WebViewImpl::requiresUserActionForEditingControlsManager() const
{
    return m_page->configuration().requiresUserActionForEditingControlsManager();
}

#if ENABLE(WEB_PLAYBACK_CONTROLS_MANAGER) && ENABLE(FULLSCREEN_API)
static const CGFloat exitFullScreenButtonWidth = 64;
#endif

WebViewImpl::TouchBarEditorState WebViewImpl::touchBarEditorState(IncludeTypingAttributes includeTypingAttributes) const
{
    auto& editorState = m_page->editorState();
    TouchBarEditorState result;
    result.isContentEditable = editorState.isContentEditable;
    result.isContentRichlyEditable = editorState.isContentRichlyEditable;
    result.isInPasswordField = editorState.isInPasswordField;
    result.isRangeSelection = editorState.selectionType == WebCore::SelectionType::Range;
    result.hasPostLayoutData = editorState.hasPostLayoutData();
    result.isHandlingAcceptedCandidate = m_isHandlingAcceptedCandidate;
    if (includeTypingAttributes == IncludeTypingAttributes::Yes && result.isContentRichlyEditable && result.hasPostLayoutData) {
        auto& postLayoutData = *editorState.postLayoutData;
        result.isBold = postLayoutData.typingAttributes.contains(TypingAttribute::Bold);
        result.isItalic = postLayoutData.typingAttributes.contains(TypingAttribute::Italics);
        result.isUnderlined = postLayoutData.typingAttributes.contains(TypingAttribute::Underline);
        result.enclosingListType = static_cast<ListType>(postLayoutData.enclosingListType);
        result.textAlignment = static_cast<TextAlignment>(postLayoutData.textAlignment);
        result.textColor = cocoaColor(postLayoutData.textColor);
    }
    return result;
}

// FIXME: Move these to Swift when Swift can reach AVKit's soft-linked classes without `unsafe`.
RetainPtr<NSTouchBar> WebViewImpl::mediaTouchBarForUpdate()
{
#if ENABLE(WEB_PLAYBACK_CONTROLS_MANAGER)
    if (m_page->hasActiveVideoForControlsManager()) {
        updateMediaTouchBar();
        // If useMediaPlaybackControlsView() is true, then we are relying on the API client to display a popover version
        // of the media timeline in their own function bar. If it is false, then we will display the media timeline in our
        // function bar.
        if (!useMediaPlaybackControlsView())
            return [(id)m_mediaTouchBarProvider.get() touchBar];
    } else if ([m_mediaTouchBarProvider playbackControlsController]) {
        if (m_clientWantsMediaPlaybackControlsView) {
            if (m_view.getAutoreleased() == protect(window()).get().firstResponder)
                [m_view.get() _web_didRemoveMediaControlsManager];
        }
        [m_mediaTouchBarProvider setPlaybackControlsController:nil];
        [m_mediaPlaybackControlsView setPlaybackControlsController:nil];
    }
#endif
    return nil;
}

#if ENABLE(WEB_PLAYBACK_CONTROLS_MANAGER)
AVTouchBarScrubber *WebViewImpl::mediaPlaybackControlsView() const
{
    if (m_page->hasActiveVideoForControlsManager())
        return m_mediaPlaybackControlsView.get();
    return nil;
}
#endif

bool WebViewImpl::useMediaPlaybackControlsView() const
{
#if ENABLE(FULLSCREEN_API)
    if (hasFullScreenWindowController())
        return ![m_fullScreenWindowController isFullScreen];
#endif
    return m_clientWantsMediaPlaybackControlsView;
}

bool WebViewImpl::isContentRichlyEditableField() const
{
    return m_page->editorState().isContentRichlyEditable;
}

#if ENABLE(WEB_PLAYBACK_CONTROLS_MANAGER)

PlatformPlaybackSessionInterface* WebViewImpl::playbackSessionInterface() const
{
    if (RefPtr manager = m_page->playbackSessionManager())
        return manager->controlsManagerInterface();

    return nullptr;
}

void WebViewImpl::updateMediaPlaybackControlsManager()
{
    if (!m_page->hasActiveVideoForControlsManager())
        return;

    if (!m_playbackControlsManager) {
        lazyInitialize(m_playbackControlsManager, adoptNS([[WebPlaybackControlsManager alloc] init]));
        [m_playbackControlsManager setAllowsPictureInPicturePlayback:protect(m_page->preferences())->allowsPictureInPictureMediaPlayback()];
        [m_playbackControlsManager setCanTogglePictureInPicture:NO];
    }

    if (RefPtr interface = playbackSessionInterface()) {
        [m_playbackControlsManager setPlaybackSessionInterfaceMac:interface.get()];
        interface->updatePlaybackControlsManagerCanTogglePictureInPicture();
    }
}

#endif // ENABLE(WEB_PLAYBACK_CONTROLS_MANAGER)

void WebViewImpl::nowPlayingMediaTitleAndArtist(void(^completionHandler)(NSString *, NSString *))
{
#if ENABLE(WEB_PLAYBACK_CONTROLS_MANAGER)
    if (!m_page->hasActiveVideoForControlsManager()) {
        completionHandler(nil, nil);
        return;
    }

    m_page->requestActiveNowPlayingSessionInfo([completionHandler = makeBlockPtr(completionHandler)] (bool registeredAsNowPlayingApplication, WebCore::NowPlayingInfo&& nowPlayingInfo) {
        completionHandler(nowPlayingInfo.metadata.title.createNSString().get(), nowPlayingInfo.metadata.artist.createNSString().get());
    });
#else
    completionHandler(nil, nil);
#endif
}

void WebViewImpl::updateMediaTouchBar()
{
#if ENABLE(WEB_PLAYBACK_CONTROLS_MANAGER) && ENABLE(VIDEO_PRESENTATION_MODE)
    if (!m_mediaTouchBarProvider) {
        lazyInitialize(m_mediaTouchBarProvider, adoptNS([allocAVTouchBarPlaybackControlsProviderInstance() init]));
    }

    if (!m_mediaPlaybackControlsView) {
        lazyInitialize(m_mediaPlaybackControlsView, adoptNS([allocAVTouchBarScrubberInstance() init]));
        // FIXME: Remove this once setCanShowMediaSelectionButton: is declared in an SDK used by Apple's buildbot.
        if ([m_mediaPlaybackControlsView respondsToSelector:@selector(setCanShowMediaSelectionButton:)])
            [m_mediaPlaybackControlsView setCanShowMediaSelectionButton:YES];
    }

    updateMediaPlaybackControlsManager();

    [m_mediaTouchBarProvider setPlaybackControlsController:m_playbackControlsManager.get()];
    [m_mediaPlaybackControlsView setPlaybackControlsController:m_playbackControlsManager.get()];

    if (!useMediaPlaybackControlsView()) {
#if ENABLE(FULLSCREEN_API)
        // If we can't have a media popover function bar item, it might be because we are in full screen.
        // If so, customize the escape key.
        RetainPtr touchBar = [(id)m_mediaTouchBarProvider.get() touchBar];
        if (hasFullScreenWindowController() && [m_fullScreenWindowController isFullScreen]) {
            if (!m_exitFullScreenButton) {
                lazyInitialize(m_exitFullScreenButton, adoptNS([[NSCustomTouchBarItem alloc] initWithIdentifier:WKMediaExitFullScreenItem]));

                RetainPtr image = [NSImage imageNamed:NSImageNameTouchBarExitFullScreenTemplate];
                [image setTemplate:YES];

                RetainPtr exitFullScreenButton = [NSButton buttonWithTitle:image ? @"" : @"Exit" image:image.get() target:m_fullScreenWindowController.get() action:@selector(requestExitFullScreen)];
                [exitFullScreenButton setAccessibilityTitle:WebCore::exitFullScreenButtonAccessibilityTitle().createNSString().get()];

                [[retainPtr(exitFullScreenButton.get().widthAnchor) constraintLessThanOrEqualToConstant:exitFullScreenButtonWidth] setActive:YES];
                [m_exitFullScreenButton setView:exitFullScreenButton.get()];
            }
            touchBar.get().escapeKeyReplacementItem = m_exitFullScreenButton.get();
        } else
            touchBar.get().escapeKeyReplacementItem = nil;
#endif
        // The rest of the work to update the media function bar only applies to the popover version, so return early.
        return;
    }

    if (m_playbackControlsManager && m_view.getAutoreleased() == protect(window()).get().firstResponder)
        [m_view.get() _web_didAddMediaControlsManager:m_mediaPlaybackControlsView.get()];
#endif
}

#else // !HAVE(TOUCH_BAR)

void WebViewImpl::forceRequestCandidatesForTesting()
{
}

bool WebViewImpl::shouldRequestCandidates() const
{
    return false;
}

#endif // HAVE(TOUCH_BAR)

#if ENABLE(MEDIA_SESSION_COORDINATOR)
void WebViewImpl::setMediaSessionCoordinatorForTesting(MediaSessionCoordinatorProxyPrivate* coordinator)
{
    m_coordinatorForTesting = coordinator;
}
#endif

#if HAVE(TRANSLATION_UI_SERVICES) && ENABLE(CONTEXT_MENUS)

bool WebViewImpl::canHandleContextMenuTranslation() const
{
    return PAL::isTranslationUIServicesFrameworkAvailable() && [PAL::getLTUITranslationViewControllerClassSingleton() isAvailable];
}

void WebViewImpl::handleContextMenuTranslation(const WebCore::TranslationContextMenuInfo& info)
{
    if (!canHandleContextMenuTranslation()) {
        ASSERT_NOT_REACHED();
        return;
    }

    auto view = m_view.get();
    auto translationViewController = adoptNS([PAL::allocLTUITranslationViewControllerInstance() init]);
    [translationViewController setText:adoptNS([[NSAttributedString alloc] initWithString:info.text.createNSString().get()]).get()];
    if (info.mode == WebCore::TranslationContextMenuMode::Editable) {
        [translationViewController setIsSourceEditable:YES];
        [translationViewController setReplacementHandler:[weakThis = WeakPtr { *this }](NSAttributedString *string) {
            if (CheckedPtr checkedThis = weakThis.get())
                checkedThis->insertPlainText(retainPtr(string.string));
        }];
    }

    auto sourceMetadata = adoptNS([PAL::allocLTUISourceMetaInstance() init]);
    [sourceMetadata setOrigin:info.source == WebCore::TranslationContextMenuSource::Image ? LTUISourceMetaOriginImage : LTUISourceMetaOriginUnspecified];
    [translationViewController setSourceMeta:sourceMetadata.get()];

    if (NSEqualSizes([translationViewController preferredContentSize], NSZeroSize))
        [translationViewController setPreferredContentSize:NSMakeSize(400, 400)];

    auto popover = adoptNS([[NSPopover alloc] init]);
    [popover setBehavior:NSPopoverBehaviorTransient];
    [popover setAppearance:[view effectiveAppearance]];
    [popover setAnimates:YES];
    [popover setContentViewController:translationViewController.get()];
    [popover setContentSize:[translationViewController preferredContentSize]];

    NSRectEdge preferredEdge;
    auto aim = info.locationInRootView.x();
    auto highlight = info.selectionBoundsInRootView.center().x();
    if (aim == highlight)
        preferredEdge = [view userInterfaceLayoutDirection] == NSUserInterfaceLayoutDirectionRightToLeft ? NSRectEdgeMinX : NSRectEdgeMaxX;
    else
        preferredEdge = aim > highlight ? NSRectEdgeMaxX : NSRectEdgeMinX;

    m_lastContextMenuTranslationPopover = popover.get();
    [popover showRelativeToRect:info.selectionBoundsInRootView ofView:view.get() preferredEdge:preferredEdge];
}

#endif // HAVE(TRANSLATION_UI_SERVICES) && ENABLE(CONTEXT_MENUS)

#if ENABLE(DATA_DETECTION)

void WebViewImpl::handleClickForDataDetectionResult(const WebCore::DataDetectorElementInfo& info, const WebCore::IntPoint& clickLocation)
{
#if ENABLE(REVEAL)
    m_revealItemPresenter = adoptNS([[WKRevealItemPresenter alloc] initWithWebView:protect(view()) item:adoptNS([PAL::allocRVItemInstance() initWithDDResult:info.result.get()]).get() frame:info.elementBounds menuLocation:clickLocation]);
    [m_revealItemPresenter setShouldUseDefaultHighlight:NO];
    [protect(m_revealItemPresenter) showContextMenu];
#else
    UNUSED_PARAM(info);
    UNUSED_PARAM(clickLocation);
#endif
}

#endif // ENABLE(DATA_DETECTION)

#if ENABLE(IMAGE_ANALYSIS)

VKCImageAnalyzer* WebViewImpl::ensureImageAnalyzer()
{
    if (!m_imageAnalyzer) {
        lazyInitialize(m_imageAnalyzerQueue, WorkQueue::create("WebKit image analyzer queue"_s));
        lazyInitialize(m_imageAnalyzer, createImageAnalyzer());
        [m_imageAnalyzer setCallbackQueue:protect(m_imageAnalyzerQueue->dispatchQueue()).get()];
    }
    return m_imageAnalyzer.get();
}

RetainPtr<VKCImageAnalyzer> WebViewImpl::ensureImageAnalyzerForSwift()
{
    return ensureImageAnalyzer();
}

static RetainPtr<VKCImageAnalyzerRequest> createImageAnalyzerRequest(CGImageRef image, const URL& imageURL, const URL& pageURL, VKAnalysisTypes types)
{
    auto request = createImageAnalyzerRequest(image, types);
    [request setImageURL:imageURL.createNSURL().get()];
    [request setPageURL:pageURL.createNSURL().get()];
    return request;
}

void WebViewImpl::requestTextRecognition(const URL& imageURL, ShareableBitmap::Handle&& imageData, const String& sourceLanguageIdentifier, const String& targetLanguageIdentifier, CompletionHandler<void(WebCore::TextRecognitionResult&&)>&& completion)
{
    if (!isLiveTextAvailableAndEnabled()) {
        completion({ });
        return;
    }

    auto imageBitmap = ShareableBitmap::create(WTF::move(imageData));
    if (!imageBitmap) {
        completion({ });
        return;
    }

    RetainPtr cgImage = imageBitmap->createPlatformImage(DontCopyBackingStore);

    if (!targetLanguageIdentifier.isEmpty())
        return requestVisualTranslation(protect(ensureImageAnalyzer()).get(), imageURL.createNSURL().get(), sourceLanguageIdentifier, targetLanguageIdentifier, cgImage.get(), WTF::move(completion));

    auto request = createImageAnalyzerRequest(cgImage.get(), imageURL, [NSURL _web_URLWithWTFString:m_page->currentURL()], VKAnalysisTypeText);
    auto startTime = MonotonicTime::now();
    processImageAnalyzerRequest(request.get(), [completion = WTF::move(completion), startTime](RetainPtr<VKCImageAnalysis>&& analysis, NSError *) mutable {
        auto result = makeTextRecognitionResult(analysis.get());
        RELEASE_LOG(ImageAnalysis, "Image analysis completed in %.0f ms (found text? %d)", (MonotonicTime::now() - startTime).milliseconds(), !result.isEmpty());
        completion(WTF::move(result));
    });
}

void WebViewImpl::computeHasVisualSearchResults(const URL& imageURL, ShareableBitmap& imageBitmap, CompletionHandler<void(bool)>&& completion)
{
    if (!isLiveTextAvailableAndEnabled()) {
        completion(false);
        return;
    }

    RetainPtr cgImage = imageBitmap.createPlatformImage(DontCopyBackingStore);
    auto request = createImageAnalyzerRequest(cgImage.get(), imageURL, [NSURL _web_URLWithWTFString:m_page->currentURL()], VKAnalysisTypeVisualSearch);
    auto startTime = MonotonicTime::now();
    [protect(ensureImageAnalyzer()) processRequest:request.get() progressHandler:nil completionHandler:makeBlockPtr([completion = WTF::move(completion), startTime] (VKCImageAnalysis *analysis, NSError *) mutable {
        BOOL result = [analysis hasResultsForAnalysisTypes:VKAnalysisTypeVisualSearch];
        RetainPtr loop = CFRunLoopGetMain();
        CFRunLoopPerformBlock(loop.get(), RetainPtr { bridge_cast(NSEventTrackingRunLoopMode) }.get(), makeBlockPtr([completion = WTF::move(completion), result, startTime] () mutable {
            RELEASE_LOG(ImageAnalysis, "Image analysis completed in %.0f ms (found visual search results? %d)", (MonotonicTime::now() - startTime).milliseconds(), result);
            completion(result);
        }).get());
        CFRunLoopWakeUp(loop.get());
    }).get()];
}

#endif // ENABLE(IMAGE_ANALYSIS)

void WebViewImpl::beginTextRecognitionForVideoInElementFullscreen(ShareableBitmap::Handle&& bitmapHandle, WebCore::FloatRect bounds)
{
#if ENABLE(IMAGE_ANALYSIS)
    auto imageBitmap = ShareableBitmap::create(WTF::move(bitmapHandle));
    if (!imageBitmap)
        return;

    RetainPtr image = imageBitmap->createPlatformImage(DontCopyBackingStore);
    if (!image)
        return;

    auto request = WebKit::createImageAnalyzerRequest(image.get(), VKAnalysisTypeText);
    m_currentImageAnalysisRequestID = processImageAnalyzerRequest(request.get(), [weakThis = WeakPtr { *this }, bounds](RetainPtr<VKCImageAnalysis>&& result, NSError *error) {
        CheckedPtr checkedThis = weakThis.get();
        if (!checkedThis || !checkedThis->m_currentImageAnalysisRequestID)
            return;

        checkedThis->m_currentImageAnalysisRequestID = 0;
        if (error || !result)
            return;

        checkedThis->m_imageAnalysisInteractionBounds = bounds;
        checkedThis->installImageAnalysisOverlayView(WTF::move(result));
    });
#else
    UNUSED_PARAM(bitmapHandle);
    UNUSED_PARAM(bounds);
#endif
}

#if ENABLE(IMAGE_ANALYSIS)

void (^WebViewImpl::makeImageAnalyzerRequestCompletionBlockForSwift(ImageAnalyzerRequestReply reply))(VKCImageAnalysis *, NSError *)
{
    auto block = makeBlockPtr([completion = reply.take()](VKCImageAnalysis *result, NSError *error) mutable {
        callOnMainRunLoop([completion = WTF::move(completion), result = RetainPtr { result }, error = RetainPtr { error }] mutable {
            completion(WTF::move(result), error.get());
        });
    });
    return [[block.get() retain] autorelease];
}

RetainPtr<VKCImageAnalysisOverlayView> WebViewImpl::makeImageAnalysisOverlayViewForSwift(CGRect frame)
{
    return adoptNS([PAL::allocVKCImageAnalysisOverlayViewInstance() initWithFrame:frame]);
}

void WebViewImpl::setUpImageAnalysisOverlayViewDelegateForSwift()
{
    m_imageAnalysisOverlayViewDelegate = adoptNS([[WKImageAnalysisOverlayViewDelegate alloc] initWithWebViewImpl:*this]);
    [m_imageAnalysisOverlayView setDelegate:m_imageAnalysisOverlayViewDelegate.get()];
}

void WebViewImpl::performOrDeferImageAnalysisOverlayViewHierarchyTask(void (^task)(void))
{
    if (m_lastMouseDownEvent)
        m_imageAnalysisOverlayViewHierarchyDeferredTask = [task = makeBlockPtr(task)] {
            task();
        };
    else
        task();
}

void WebViewImpl::fulfillDeferredImageAnalysisOverlayViewHierarchyTask()
{
    if (auto&& task = std::exchange(m_imageAnalysisOverlayViewHierarchyDeferredTask, nullptr))
        task();
}

#endif // ENABLE(IMAGE_ANALYSIS)

#if ENABLE(HORIZONTAL_BANNER_VIEW_OVERLAYS)

RetainPtr<NSHashTable<NSView *>> WebViewImpl::ensureViewsAboveScrollPocketForSwift()
{
    if (!m_viewsAboveScrollPocket)
        lazyInitialize(m_viewsAboveScrollPocket, retainPtr([NSHashTable<NSView *> weakObjectsHashTable]));
    return m_viewsAboveScrollPocket;
}

#endif // ENABLE(CONTENT_INSET_BACKGROUND_FILL)

#if ENABLE(VIDEO)
void WebViewImpl::showCaptionDisplaySettings(WebCore::HTMLMediaElementIdentifier, const WebCore::ResolvedCaptionDisplaySettingsOptions& options, CompletionHandler<void(std::expected<void, WebCore::ExceptionData>&&)>&& completionHandler)
{
    RetainPtr controller = [WKCaptionStyleMenuController menuController];
    NSMenu *menu = [controller captionStyleMenu];
    auto menuSize = FloatSize { [menu size] };

    auto menuLocationFromOptions = [&] () -> NSPoint {
        if (!options.anchorBounds)
            return NSMakePoint(0, 0);

        // Default to presenting the menu so that the bottom-center point is centered in the anchorBounds
        if (!options.xPositionArea && !options.yPositionArea) {
            FloatPoint centerPoint = options.anchorBounds->center();
            centerPoint.move(-menuSize.width() / 2, -menuSize.height());
            return centerPoint;
        }

        auto calculateXLocation = [] (auto& anchorBounds, auto& xPositionArea, const FloatSize& menuSize) {
            using XPositionArea = WebCore::ResolvedCaptionDisplaySettingsOptions::XPositionArea;
            if (!xPositionArea || *xPositionArea == XPositionArea::Center)
                return anchorBounds.center().x() - menuSize.width() / 2;
            if (*xPositionArea == XPositionArea::Left)
                return anchorBounds.x() - menuSize.width();
            return anchorBounds.maxX();
        };

        auto calculateYLocation = [] (auto& anchorBounds, auto& yPositionArea, const FloatSize& menuSize) {
            using YPositionArea = WebCore::ResolvedCaptionDisplaySettingsOptions::YPositionArea;
            if (!yPositionArea || *yPositionArea == YPositionArea::Center)
                return anchorBounds.center().y() - menuSize.height() / 2;
            if (*yPositionArea == YPositionArea::Top)
                return anchorBounds.y() - menuSize.height();
            return anchorBounds.maxY();
        };

        return NSMakePoint(calculateXLocation(*options.anchorBounds, options.xPositionArea, menuSize), calculateYLocation(*options.anchorBounds, options.yPositionArea, menuSize));

    };
    auto menuLocation = menuLocationFromOptions();
    [menu popUpMenuPositioningItem:nil atLocation:menuLocation inView:m_view.get().get()];
    completionHandler({ });
}
#endif

#if HAVE(APPKIT_GESTURES_SUPPORT)
void WebViewImpl::setTextSelectionDragGesture(NSGestureRecognizer *gesture, void (^completionHandler)(NSDraggingSession *))
{
    webViewImplSetTextSelectionDragGesture(m_appKitGestureController.get(), gesture, completionHandler);
}

// FIXME: Move this to Swift when Swift imports InteractionInformationAtPosition.
void WebViewImpl::positionInformationDidChange(const InteractionInformationAtPosition& info)
{
    [protect([m_appKitGestureController cxxSupport]) positionInformationDidChange:info];
}

void WebViewImpl::installClickHighlightView(NSView *highlightView)
{
    webViewImplInstallClickHighlightView(protect(view()).get(), highlightView, m_layerHostingView.get());
}
#endif // HAVE(APPKIT_GESTURES_SUPPORT)

NSWindow *WebViewImpl::targetWindowForMovePreparationForSwift() const
{
    return m_targetWindowForMovePreparation.get();
}

// Defined here, under manual reference counting, rather than inline in the header: the Swift module compiles a header
// body under ARC, and the code it made for this message send released the window once more than it retained it.
float WebViewImpl::targetWindowBackingScaleFactorForSwift() const
{
    return [m_targetWindowForMovePreparation backingScaleFactor];
}

String WebViewImpl::logIdentifierForSwift() const
{
    return toString(RawPointer(this));
}

void WebViewImpl::askInputContextAboutMouseEventForSwift(RetainPtr<NSTextInputContext> context, uint64_t identifier, RetainPtr<NSEvent> event)
{
    WeakPtr weakThis { *this };
    [context handleEvent:event.get() completionHandler:[weakThis, identifier](BOOL handled) {
        if (CheckedPtr checkedThis = weakThis)
            checkedThis->resolvePendingMouseEvent(identifier, handled ? MouseEventState::Handled : MouseEventState::Unhandled);
    }];
}

void WebViewImpl::dismissCampoControllerIfVisibleForSwift()
{
#if HAVE(APPKIT_SIRI_AFFORDANCE)
    if (RetainPtr controller = [NSCampoLightweightUIController sharedInstance]; [controller isVisible])
        [controller dismiss];
#endif
}

bool WebViewImpl::urlIsBlockedByScreenTimeForSwift()
{
#if ENABLE(SCREEN_TIME)
    if (RetainPtr view = m_view.get(); view && [view->_screenTimeWebpageController URLIsBlocked])
        return true;
#endif
    return false;
}

#if HAVE(NSREFRESHCONTROLLER)
void WebViewImpl::notifyScrollingCoordinatorOfRefreshControllerForSwift(bool hasRefreshController, float snappingThreshold)
{
    if (RefPtr scrollingCoordinator = m_page->scrollingCoordinatorProxy()) {
        scrollingCoordinator->setHasRefreshController(hasRefreshController);
        scrollingCoordinator->setRefreshControllerSnappingThreshold(snappingThreshold);
    }
}

void WebViewImpl::notifyScrollingCoordinatorOfTopScrollStretchForSwift(float stretch)
{
    if (RefPtr scrollingCoordinator = m_page->scrollingCoordinatorProxy())
        scrollingCoordinator->setTopScrollStretchForRefreshController(stretch);
}

void WebViewImpl::notifyScrollingCoordinatorOfSnappingThresholdForSwift(float threshold)
{
    if (RefPtr scrollingCoordinator = m_page->scrollingCoordinatorProxy())
        scrollingCoordinator->setRefreshControllerSnappingThreshold(threshold);
}
#endif

} // namespace WebKit


#endif // PLATFORM(MAC)
