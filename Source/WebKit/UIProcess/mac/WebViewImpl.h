/*
 * Copyright (C) 2015-2025 Apple Inc. All rights reserved.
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

#include "AppKitSPI.h"
#include "DrawingAreaInfo.h"
#include "EditorState.h"
#include "FocusedElementInformation.h"
#include "ImageAnalysisUtilities.h"
#include "PDFAccessibilityDisplayModeState.h"
#include "PDFPluginIdentifier.h"
#include "TransientZoomState.h"
#include "WKLayoutMode.h"
#include "WebMouseEvent.h"
#include <WebCore/BitmapImage.h>
#include <WebCore/CornerRadii.h>
#include <WebCore/DOMPasteAccess.h>
#include <WebCore/DigitalCredentialsRequestData.h>
#include <WebCore/DragData.h>
#include <WebCore/FocusDirection.h>
#include <WebCore/HTMLMediaElementIdentifier.h>
#include <WebCore/Image.h>
#include <WebCore/IntPoint.h>
#include <WebCore/IntRect.h>
#include <WebCore/IntRectHash.h>
#include <WebCore/KeypressCommand.h>
#include <WebCore/PlatformPlaybackSessionInterface.h>
#include <WebCore/ScrollTypes.h>
#include <WebCore/ShareableBitmap.h>
#include <WebCore/TextAnimationTypes.h>
#include <WebCore/TextIndicator.h>
#include <WebCore/UserInterfaceLayoutDirection.h>
#include <WebKit/WKDragDestinationAction.h>
#include <WebKit/_WKOverlayScrollbarStyle.h>
#include <WebKit/_WKRectEdge.h>
#include <pal/spi/cocoa/AVKitSPI.h>
#include <pal/spi/cocoa/NSTouchBarSPI.h>
#include <pal/spi/cocoa/WritingToolsSPI.h>
#include <pal/spi/mac/NSSpellCheckerSPI.h>
#include <wtf/BlockPtr.h>
#include <wtf/CheckedPtr.h>
#include <wtf/CompletionHandler.h>
#include <wtf/Deque.h>
#include <wtf/RetainPtr.h>
#include <wtf/TZoneMalloc.h>
#include <wtf/WeakObjCPtr.h>
#include <wtf/WeakPtr.h>
#include <wtf/WorkQueue.h>
#include <wtf/cocoa/VectorCocoa.h>
#include <wtf/text/WTFString.h>

// Not every SDK defines NS_SWIFT_SUPPRESS_SENDABLE, which keeps WebViewImpl, PageClientImpl and WebContextMenuProxyMac,
// main-actor types in Swift, from being Sendable: their reference and checked-pointer counts are not atomic.
#ifndef NS_SWIFT_SUPPRESS_SENDABLE
#define NS_SWIFT_SUPPRESS_SENDABLE
#endif

OBJC_CLASS CAShapeLayer;
OBJC_CLASS NSAccessibilityRemoteUIElement;
OBJC_CLASS NSImmediateActionGestureRecognizer;
OBJC_CLASS NSPanGestureRecognizer;
OBJC_CLASS NSMenu;
OBJC_CLASS NSPopover;
OBJC_CLASS NSScrollPocket;
OBJC_CLASS NSTextInputContext;
OBJC_CLASS NSTextPlaceholder;
OBJC_CLASS NSView;
OBJC_CLASS QLPreviewPanel;
OBJC_CLASS WebTextIndicatorLayer;
OBJC_CLASS WKAccessibilitySettingsObserver;
OBJC_CLASS WKImageAnalysisOverlayViewDelegate;
OBJC_CLASS WKAXCustomColorModePreferencesController;
#if ENABLE(DOCUMENT_PIP)
OBJC_CLASS WKDocumentPictureInPictureWindowController;
#endif
OBJC_CLASS WKEditorUndoTarget;
OBJC_CLASS WKFullScreenWindowController;
OBJC_CLASS WKImmediateActionController;
OBJC_CLASS WKMouseTrackingObserver;
OBJC_CLASS WKAppKitGestureController;
OBJC_CLASS WKRevealItemPresenter;
OBJC_CLASS _WKWarningView;
OBJC_CLASS WKShareSheet;
OBJC_CLASS WKTextAnimationManager;
OBJC_CLASS WKTextSelectionController;
OBJC_CLASS WKViewLayoutStrategy;
OBJC_CLASS WKWebView;
OBJC_CLASS WKWindowVisibilityObserver;
OBJC_CLASS WKTextEffectManager;
OBJC_CLASS _WKRemoteObjectRegistry;
OBJC_CLASS _WKThumbnailView;

#if HAVE(TOUCH_BAR)
OBJC_CLASS NSCandidateListTouchBarItem;
OBJC_CLASS NSColor;
OBJC_CLASS NSCustomTouchBarItem;
OBJC_CLASS NSTouchBar;
OBJC_CLASS NSTouchBarItem;
OBJC_CLASS NSPopoverTouchBarItem;
OBJC_CLASS WebPlaybackControlsManager;
#endif // HAVE(TOUCH_BAR)

#if HAVE(TOUCH_BAR) && defined(__OBJC__)
// FIXME: Move this to Swift when a main-actor Swift class can override NSTextTouchBarItemController's methods, which are not main-actor.
@interface WKTextTouchBarItemControllerBase : NSTextTouchBarItemController
- (nullable NSViewController *)makeTextListTouchBarViewController NS_SWIFT_UI_ACTOR;
@end
#endif

#if ENABLE(WEB_AUTHN)
OBJC_CLASS WKDigitalCredentialsPicker;
#endif

OBJC_PROTOCOL(WKPDFHUDView);
OBJC_CLASS WKAlternatePDFHUDView;
OBJC_CLASS WKDefaultPDFHUDView;

OBJC_CLASS VKCImageAnalysis;
OBJC_CLASS VKCImageAnalysisOverlayView;

#if HAVE(REDESIGNED_TEXT_CURSOR) && PLATFORM(MAC)
#import "_WKWebViewTextInputNotifications.h"
#endif

namespace API {
class HitTestResult;
class Object;
class PageConfiguration;
}

namespace PAL {
class HysteresisActivity;
enum class HysteresisState : bool;
}

namespace WebCore {
class BitmapImage;
class ColorSpace;
class IntPoint;
struct DataDetectorElementInfo;
struct ExceptionData;
struct ShareDataWithParsedURL;
struct TextAnimationData;
struct TextEffectData;
struct TextRecognitionResult;

#if HAVE(TRANSLATION_UI_SERVICES) && ENABLE(CONTEXT_MENUS)
struct TranslationContextMenuInfo;
#endif

template<typename> class ExceptionOr;

namespace WritingTools {
enum class Behavior : uint8_t;
enum class ReplacementBehavior : uint8_t;
enum class RequestedTool : uint16_t;
}

struct FrameIdentifierType;
using FrameIdentifier = ObjectIdentifier<FrameIdentifierType>;

} // namespace WebCore

namespace WebCore {
struct DragItem;
struct ResolvedCaptionDisplaySettingsOptions;

#if ENABLE(WEB_AUTHN)
struct DigitalCredentialsRequestData;
struct DigitalCredentialsResponseData;
#endif

struct FrameIdentifierType;
using FrameIdentifier = ObjectIdentifier<FrameIdentifierType>;
}

namespace WebKit {

class PageClient;
class PageClientImpl;
class DrawingAreaProxy;
class MediaSessionCoordinatorProxyPrivate;
#if ENABLE(MAC_GESTURE_EVENTS)
class NativeWebGestureEvent;
#endif
class BrowsingWarning;
class ViewGestureController;
class ViewSnapshot;
class WebBackForwardListItem;
class WebEditCommandProxy;
class WebFrameProxy;
class WebPageProxy;
class WebProcessPool;
class WebProcessProxy;

struct InteractionInformationAtPosition;
struct WebHitTestResultData;

struct TextInputRanges {
    NSRange editingRange;
    NSRange compositionRange;
};

struct TextInputSubstring {
    RetainPtr<NSAttributedString> string;
    NSRange actualRange;
};

struct TextInputRect {
    NSRect rectInView;
    NSRange actualRange;
};

enum class ContinueUnsafeLoad : bool;
enum class ForceSoftwareCapturingViewportSnapshot : bool;
enum class PDFAccessibilityDisplayModeState : uint8_t;
enum class UndoOrRedo : bool;
enum class WebEventPhase : uint8_t;

#if HAVE(NSREFRESHCONTROLLER)
enum class RefreshControllerEligibility : bool { Ineligible, Eligible };
#endif

// FIXME: (rdar://170854276) Swift cannot spell a C++ class template instantiation.
using OptionalScrollbarOverlayStyle = std::optional<WebCore::ScrollbarOverlayStyle>;
using RetainPtrCALayer = RetainPtr<CALayer>;
using RetainPtrId = RetainPtr<id>;
using RetainPtrNSArray = RetainPtr<NSArray>;
using RetainPtrNSAccessibilityRemoteUIElement = RetainPtr<NSAccessibilityRemoteUIElement>;
using RetainPtrNSArrayOfNSNumber = RetainPtr<NSArray<NSNumber *>>;
using RetainPtrNSColor = RetainPtr<NSColor>;
using RetainPtrNSData = RetainPtr<NSData>;
using RetainPtrNSEvent = RetainPtr<NSEvent>;
using RetainPtrNSImage = RetainPtr<NSImage>;
using RetainPtrNSMenu = RetainPtr<NSMenu>;
using RetainPtrNSObject = RetainPtr<NSObject>;
using RetainPtrNSPasteboard = RetainPtr<NSPasteboard>;
using RetainPtrNSWindow = RetainPtr<NSWindow>;
using OptionalFrameIdentifier = std::optional<WebCore::FrameIdentifier>;
using RetainPtrNSSet = RetainPtr<NSSet>;
#if HAVE(TOUCH_BAR)
using RetainPtrNSTouchBar = RetainPtr<NSTouchBar>;
#endif
using RetainPtrNSString = RetainPtr<NSString>;
using RetainPtrNSTextCheckingResult = RetainPtr<NSTextCheckingResult>;
// FIXME: Swift mangles RetainPtr<id<…>> under ARC differently from WKWebViewMac.mm, which is built without ARC.
using RetainPtrValidatedUserInterfaceItem = RetainPtr<NSObject<NSValidatedUserInterfaceItem>>;
using RetainPtrNSURL = RetainPtr<NSURL>;
using RetainPtrNSView = RetainPtr<NSView>;
using RetainPtrQLPreviewPanel = RetainPtr<QLPreviewPanel>;
using RetainPtrWKDocumentPictureInPictureWindowController = RetainPtr<WKDocumentPictureInPictureWindowController>;
using RetainPtrWKShareSheet = RetainPtr<WKShareSheet>;
using RetainPtrWKWebView = RetainPtr<WKWebView>;
#if ENABLE(CONTENT_INSET_BACKGROUND_FILL)
using RetainPtrNSHashTableOfNSView = RetainPtr<NSHashTable<NSView *>>;
#endif
#if ENABLE(HORIZONTAL_BANNER_VIEW_OVERLAYS)
using OptionalTransientZoomState = std::optional<TransientZoomState>;
#endif
using RetainPtrNSTextInputContext = RetainPtr<NSTextInputContext>;
#if HAVE(NSREFRESHCONTROLLER)
using RetainPtrNSRefreshController = RetainPtr<NSRefreshController>;
#endif
#if ENABLE(IMAGE_ANALYSIS)
using RetainPtrVKCImageAnalyzerRequest = RetainPtr<VKCImageAnalyzerRequest>;
using RetainPtrVKCImageAnalyzer = RetainPtr<VKCImageAnalyzer>;
using RetainPtrVKCImageAnalysis = RetainPtr<VKCImageAnalysis>;
using RetainPtrVKCImageAnalysisOverlayView = RetainPtr<VKCImageAnalysisOverlayView>;
using ImageAnalyzerRequestCompletionHandler = CompletionHandler<void(RetainPtr<VKCImageAnalysis>&&, NSError *)>;
using ImageAnalyzerRequestReply = WTF::MoveOnlyArgument<ImageAnalyzerRequestCompletionHandler>;
#endif
using DOMPasteAccessCompletionHandler = WTF::CompletionHandler<void(WebCore::DOMPasteAccessResponse)>;
using DOMPasteAccessReply = WTF::MoveOnlyArgument<DOMPasteAccessCompletionHandler>;
using KeypressCommandVector = Vector<WebCore::KeypressCommand>;

// FIXME: Move this to Swift when NSTextCheckingResult is `Sendable`; NSSpellChecker calls its candidates handler on any thread.
class SWIFT_PRIVATE_FILEID("WebKit/WebViewImpl+TextInput.swift") WebViewImplCandidatesHop {
private:
    static void dispatchOnMainRunLoopWithCandidatesForSwift(NSInteger sequenceNumber, NSArray<NSTextCheckingResult *> * _Nonnull candidates, NS_SWIFT_UI_ACTOR void (^ _Nonnull)(NSInteger sequenceNumber, NSArray<NSTextCheckingResult *> * _Nonnull candidates)) NS_SWIFT_NONISOLATED;
};

class SWIFT_PRIVATE_FILEID("WebKit/WebViewImpl.swift") WebViewImpl final : public CanMakeWeakPtr<WebViewImpl>, public CanMakeCheckedPtr<WebViewImpl> {
    WTF_MAKE_NONCOPYABLE(WebViewImpl);
    WTF_MAKE_TZONE_ALLOCATED(WebViewImpl);
    WTF_OVERRIDE_DELETE_FOR_CHECKED_PTR(WebViewImpl);
public:
    // FIXME: Swift does not honor SWIFT_UNSAFE on a constructor.
#ifndef __swift__
    WebViewImpl(WKWebView *, WebProcessPool&, Ref<API::PageConfiguration>&&);
#endif

    ~WebViewImpl();

    NSWindow *window();
    NSInteger windowNumber();

    WebPageProxy& page() LIFETIME_BOUND { return m_page.get(); }

    WKWebView *view() const CF_SWIFT_UNAVAILABLE("returns a +0 object; Swift uses protectedWebView") { return m_view.getAutoreleased(); }

    void processWillSwap();
    void processDidExit();
    void pageClosed();
    void didRelaunchProcess();
    NODELETE void scrollingCoordinatorWasCreated();
    void handleProcessSwapOrExit();
    void clearPendingMouseEvents();

    void setDrawsBackground(bool);
    NODELETE bool drawsBackground() const;
    void setBackgroundColor(NSColor *);
    NSColor *backgroundColor() const;
    NODELETE bool isOpaque() const;

    void setShouldSuppressFirstResponderChanges(bool);
    bool becomeFirstResponder();
    bool resignFirstResponder();
    bool isFocused() const;

    void viewWillStartLiveResize();
    void viewDidEndLiveResize();

    void createPDFHUD(PDFPluginIdentifier, WebCore::FrameIdentifier, WebCore::IntRect);
    void updatePDFHUDLocation(PDFPluginIdentifier, WebCore::IntRect);
    void updatePDFHUDAccessibilityDisplayMode(PDFPluginIdentifier, PDFAccessibilityDisplayModeState);
    void removePDFHUD(PDFPluginIdentifier);
    void removeAllPDFHUDs();
    void showPDFHUD(PDFPluginIdentifier);
    RetainPtr<NSSet> pdfHUDs();
    bool isPointOnPDFHUD(WebCore::FloatPoint locationInView);
    RetainPtr<NSView> hitTestPDFHUD(WebCore::FloatPoint locationInView);
    bool isPointInScrollbar(CGPoint locationInView);

    bool isViewVisible(NSView *);

    void renewGState();
    void setFrameSize(CGSize);
    void setFrameAndScrollBy(CGRect, CGSize);
    void updateWindowAndViewFrames();

    void setFixedLayoutSize(CGSize);
    CGSize fixedLayoutSize() const;
    NSRect convertFromViewToScreen(NSRect rectInView) const;
    bool supportsArbitraryLayoutModes() const;

    Ref<DrawingAreaProxy> createDrawingAreaProxy(WebProcessProxy&);
    NODELETE bool isUsingUISideCompositing() const;
    void setDrawingAreaSize(CGSize);
    void updateLayer();
    NS_SWIFT_NONISOLATED static bool wantsUpdateLayer() { return true; }

    void drawRect(CGRect);
    bool canChangeFrameLayout(WebFrameProxy&);
    RetainPtr<NSPrintOperation> printOperationWithPrintInfo(NSPrintInfo *, WebFrameProxy&);

    void setAutomaticallyAdjustsContentInsets(bool);
    NODELETE bool automaticallyAdjustsContentInsets() const;
    void updateContentInsetsIfAutomatic();
    void setObscuredContentInsets(WebCore::FloatBoxExtent);
    NODELETE WebCore::FloatBoxExtent obscuredContentInsets() const;
    void flushPendingObscuredContentInsetChanges();

    void prepareContentInRect(CGRect);
    void updateViewExposedRect();
    void setClipsToVisibleRect(bool);
    bool clipsToVisibleRect() const { return m_clipsToVisibleRect; }

    void setMinimumSizeForAutoLayout(CGSize);
    CGSize minimumSizeForAutoLayout() const;
    void setSizeToContentAutoSizeMaximumSize(CGSize);
    CGSize sizeToContentAutoSizeMaximumSize() const;
    void setShouldExpandToViewHeightForAutoLayout(bool);
    NODELETE bool shouldExpandToViewHeightForAutoLayout() const;
    void setIntrinsicContentSize(CGSize);
    NODELETE CGSize intrinsicContentSize() const;

    void setViewScale(CGFloat);
    NODELETE CGFloat viewScale() const;

    void showWarningView(const BrowsingWarning&, CompletionHandler<void(Variant<ContinueUnsafeLoad, URL>&&)>&&);
    void clearWarningView();
    void clearWarningViewIfForMainFrameNavigation();

    WKLayoutMode layoutMode() const;
    void setLayoutMode(WKLayoutMode);
    void updateSupportsArbitraryLayoutModes();

    void windowDidOrderOffScreen();
    void windowDidOrderOnScreen();
    void windowDidBecomeKey(NSWindow *);
    void windowDidResignKey(NSWindow *);
    void windowDidMiniaturize();
    void windowDidDeminiaturize();
    void windowDidMove();
    void windowDidResize();
    void windowWillBeginSheet();
    void windowDidChangeBackingProperties(CGFloat oldBackingScaleFactor);
    float intrinsicDeviceScaleFactor() const;
    void windowDidChangeScreen();
    void windowDidChangeOcclusionState();
    void windowWillClose();
    NODELETE void windowWillEnterOrExitFullScreen();
    void windowDidEnterOrExitFullScreen(bool windowIsInFullScreen);
    void screenDidChangeColorSpace();
    void applicationShouldSuppressHDR(bool);
    bool mightBeginScrollWhileInactive();

    void accessibilitySettingsDidChange();

    // -[NSView mouseDownCanMoveWindow] returns YES when the NSView is transparent,
    // but we don't want a drag in the NSView to move the window, even if it's transparent.
    NS_SWIFT_NONISOLATED static bool mouseDownCanMoveWindow() { return false; }

    void viewWillMoveToWindow(NSWindow *);
    void viewDidMoveToWindow();
    void viewDidChangeBackingProperties();
    void viewDidHide();
    void viewDidUnhide();
    void activeSpaceDidChange();

    void pageDidScroll(const WebCore::IntPoint&);

    NSRect scrollViewFrame();
    NODELETE bool hasScrolledContentsUnderTitlebar();
    void updateTitlebarAdjacencyState();

#if ENABLE(SCROLL_POCKET_IN_FULLSCREEN)
    void setFullScreenTitlebarOverlayHeight(CGFloat);
    NODELETE CGFloat fullScreenTitlebarOverlayHeight() const { return m_fullScreenTitlebarOverlayHeight; }
    bool isInElementFullScreenWindow() const;
#endif

    RetainPtr<NSView> hitTest(CGPoint);

    WebCore::ColorSpace colorSpace();

    void setUnderlayColor(NSColor *);
    RetainPtr<NSColor> underlayColor() const;
    RetainPtr<NSColor> pageExtendedBackgroundColor() const;
    
    NODELETE _WKRectEdge pinnedState();
    NODELETE _WKRectEdge rubberBandingEnabled();
    NODELETE void setRubberBandingEnabled(_WKRectEdge);

    NODELETE bool alwaysBounceVertical();
    NODELETE void setAlwaysBounceVertical(bool);
    NODELETE bool alwaysBounceHorizontal();
    NODELETE void setAlwaysBounceHorizontal(bool);

    void setOverlayScrollbarStyle(std::optional<WebCore::ScrollbarOverlayStyle> scrollbarStyle);
    NODELETE std::optional<WebCore::ScrollbarOverlayStyle> overlayScrollbarStyle() const;

    void beginDeferringViewInWindowChanges();
    // FIXME: Merge these two?
    void endDeferringViewInWindowChanges();
    void endDeferringViewInWindowChangesSync();
    bool isDeferringViewInWindowChanges() const { return m_shouldDeferViewInWindowChanges; }

    void setWindowOcclusionDetectionEnabled(bool enabled) { m_windowOcclusionDetectionEnabled = enabled; }
    bool windowOcclusionDetectionEnabled() const { return m_windowOcclusionDetectionEnabled; }

    void prepareForMoveToWindow(NSWindow *targetWindow, WTF::Function<void()>&& completionHandler);
    NSWindow *targetWindowForMovePreparation() const LIFETIME_BOUND { return m_targetWindowForMovePreparation.get(); }

    void setFontForWebView(NSFont *, id);

    void updateSecureInputState();
    void resetSecureInputState();
    bool inSecureInputState() const { return m_inSecureInputState; }
    void notifyInputContextAboutDiscardedComposition();
    
    void handleAcceptedAlternativeText(String);
    NSInteger spellCheckerDocumentTag();

    NSEvent *lastPressureEvent() LIFETIME_BOUND { return m_lastPressureEvent.get(); }

#if ENABLE(FULLSCREEN_API)
    NODELETE bool hasFullScreenWindowController() const;
    WKFullScreenWindowController *fullScreenWindowController();
    void closeFullScreenWindowController();
#endif
    NSView *fullScreenPlaceholderView();
    NSWindow *fullScreenWindow();

#if ENABLE(DOCUMENT_PIP)
    // Document Picture-in-Picture, for the opener's web view.
    void createDocumentPictureInPicturePage(Ref<API::PageConfiguration>&&, CompletionHandler<void(RefPtr<WebPageProxy>&&)>&&);
    void closeDocumentPictureInPictureWindowController();
    void documentPictureInPictureWindowControllerDidClose(RetainPtrWKDocumentPictureInPictureWindowController);

    // Document Picture-in-Picture, for the picture-in-picture window's web view.
    WKDocumentPictureInPictureWindowController *hostingDocumentPictureInPictureWindowController() const CF_SWIFT_UNAVAILABLE("returns a +0 object") { return m_hostingDocumentPictureInPictureWindowController.getAutoreleased(); }
    void setHostingDocumentPictureInPictureWindowController(WKDocumentPictureInPictureWindowController *controller) { m_hostingDocumentPictureInPictureWindowController = controller; }
#endif

    NODELETE bool isEditable() const;
    bool executeSavedCommandBySelector(SEL);
    void executeEditCommandForSelector(SEL, String argument = String());
    void registerEditCommand(Ref<WebEditCommandProxy>&&, UndoOrRedo);
    void clearAllEditCommands();

    void didBecomeEditable();
    void updateFontManagerIfNeeded();
    void startSpeaking();
    void stopSpeaking(id);
    void changeSpelling(id);
    void typingAttributesWithCompletionHandler(void(^ _Nonnull)(NSDictionary<NSString *, id> * _Nullable));
    bool validateUserInterfaceItem(RetainPtrValidatedUserInterfaceItem);

    bool isApplicationSpeaking() const;
    bool isEditorCommandSupportedFromMenuOrKeyBinding(String commandName) const;
    // FIXME: (rdar://170854276) Swift cannot spell a C++ class template instantiation.
    void validateCommandForSwift(String commandName);
#if ENABLE(WRITING_TOOLS) && HAVE(NSRESPONDER_WRITING_TOOLS_SUPPORT)
    bool shouldEnableWritingToolsForItemTag(NSInteger tag) const;
#endif
    bool editableElementIsFocused() const;

    enum class ContentRelativeChildViewsSuppressionType : uint8_t { Remove, Restore, TemporarilyRemove };
    void suppressContentRelativeChildViews(ContentRelativeChildViewsSuppressionType);
    bool hasContentRelativeChildViews() const;
    void pageScrollingHysteresisFired(PAL::HysteresisState);
    void contentRelativeViewsHysteresisTimerFired(PAL::HysteresisState);
    NSTextCheckingTypes getTextCheckingTypes() const;

    void setContinuousSpellCheckingEnabled(bool);
    void setGrammarCheckingEnabled(bool);
    void convertToTraditionalChinese();
    void convertToSimplifiedChinese();

    void requestCandidatesForSelectionIfNeeded();

#if ENABLE(AX_CUSTOM_COLOR_MODE)
    void updateAXCustomColorModeControlsVisibility();
#endif

    void teardownTextIndicatorLayer();
    void startTextIndicatorFadeOut();
    CALayer *textIndicatorInstallationLayer();
    void dismissContentRelativeChildWindowsWithAnimation(bool);

    void prepareForDictionaryLookup();
    void setAllowsLinkPreview(bool);
    bool allowsLinkPreview() const { return m_allowsLinkPreview; }
    NSObject *immediateActionAnimationControllerForHitTestResult(API::HitTestResult* _Nonnull, uint32_t type, API::Object* _Nullable userData);
    void prepareForImmediateActionAnimation();
    void cancelImmediateActionAnimation();
    void completeImmediateActionAnimation();
    void didChangeContentSize(CGSize);
    void videoControlsManagerDidChange();

    void setIgnoresNonWheelEvents(bool);
    bool ignoresNonWheelEvents() const { return m_ignoresNonWheelEvents; }
    bool ignoresAllEvents() const { return m_ignoresAllEvents; }
    bool ignoresMouseDraggedEvents() const { return m_ignoresMouseDraggedEvents; }

    void setAccessibilityWebProcessToken(RetainPtrNSData, pid_t);
    void accessibilityRegisterUIProcessTokens();
    void updateRemoteAccessibilityRegistration(bool registerProcess);
    RetainPtrId accessibilityFocusedUIElement();
    bool accessibilityIsIgnored() const { return false; }
    RetainPtrId accessibilityHitTest(CGPoint);
    void enableAccessibilityIfNecessary(RetainPtrNSString attribute = nullptr);
    // FIXME: Swift mangles RetainPtr<id> under ARC differently from WKWebViewMac.mm, which is built without ARC.
    RetainPtrId accessibilityAttributeValue(RetainPtrNSString, RetainPtrNSObject parameter = nullptr);
    RetainPtrNSAccessibilityRemoteUIElement remoteAccessibilityChildIfNotSuspended();

    // Accessibility info for debugging
    NSUInteger accessibilityRemoteChildTokenHash();
    NSUInteger accessibilityUIProcessLocalTokenHash();
    RetainPtrNSArrayOfNSNumber registeredRemoteAccessibilityPids();
    RetainPtrNSData remoteAccessibilityChildToken();
    bool hasRemoteAccessibilityChild();

    NSTrackingRectTag addTrackingRect(CGRect, id owner, void* userData, bool assumeInside);
    NSTrackingRectTag addTrackingRectWithTrackingNum(CGRect, id owner, void* userData, bool assumeInside, int tag);
    void addTrackingRectsWithTrackingNums(Vector<CGRect>, id owner, void** userDataList, bool assumeInside, NSTrackingRectTag *trackingNums);
    void removeTrackingRects(std::span<NSTrackingRectTag>);
    NSString *stringForToolTip(NSToolTipTag tag);
    void toolTipChanged(const String& oldToolTip, const String& newToolTip);

    void setAcceleratedCompositingRootLayer(CALayer *);
    CALayer *acceleratedCompositingRootLayer() const LIFETIME_BOUND { return m_rootLayer.get(); }

    void setThumbnailView(_WKThumbnailView *);
    RetainPtr<_WKThumbnailView> thumbnailView() const { return m_thumbnailView.get(); }

    void setHeaderBannerLayer(RetainPtrCALayer);
    CALayer *headerBannerLayer() const LIFETIME_BOUND CF_SWIFT_UNAVAILABLE("returns a +0 object; Swift uses headerBannerLayerObject") { return m_headerBannerLayer.get(); }
    void setFooterBannerLayer(RetainPtrCALayer);
    CALayer *footerBannerLayer() const LIFETIME_BOUND CF_SWIFT_UNAVAILABLE("returns a +0 object; Swift uses footerBannerLayerObject") { return m_footerBannerLayer.get(); }

    void setInspectorAttachmentView(RetainPtrNSView);
    RetainPtr<NSView> inspectorAttachmentView();
    
    void showShareSheet(WebCore::ShareDataWithParsedURL&&, WTF::CompletionHandler<void(bool)>&&, WKWebView * _Nullable);
    void shareSheetDidDismiss(RetainPtrWKShareSheet);

#if ENABLE(WEB_AUTHN)
    void showDigitalCredentialsChooser(const WebCore::DigitalCredentialsRequestData&, WTF::CompletionHandler<void(std::expected<WebCore::DigitalCredentialsResponseData, WebCore::ExceptionData>&&)>&&, WKWebView * _Nullable);
    void dismissDigitalCredentialsChooser(WTF::CompletionHandler<void(bool)>&&, WKWebView * _Nullable);
#endif

    _WKRemoteObjectRegistry *remoteObjectRegistry();

#if ENABLE(DRAG_SUPPORT)
    void draggedImage(RetainPtrNSImage, CGPoint endPoint, NSDragOperation);
    NSView *hitTestForDragTypes(CGPoint, NSSet *types);
    void registerDraggedTypes();
    void cancelDrag();
#endif

    void startDrag(const WebCore::DragItem&, WebCore::ShareableBitmap::Handle&& image, const std::optional<WebCore::FrameIdentifier>& = std::nullopt);
    void setPromisedDataForImage(Ref<WebCore::BitmapImage>&&, const String& filename, const String& extension, const String& title, const String& url, const String& visibleURL, RefPtr<WebCore::FragmentedSharedBuffer>&& archiveBuffer, const String& pasteboardName, const String& pasteboardOrigin);
    void writePromisedImageDragDataToPasteboard(RetainPtrNSPasteboard);
    RetainPtrNSArray namesOfPromisedFilesDroppedAtDestination(RetainPtrNSURL);

    RefPtr<ViewSnapshot> takeViewSnapshot();
    RefPtr<ViewSnapshot> takeViewSnapshot(ForceSoftwareCapturingViewportSnapshot);
    void saveBackForwardSnapshotForCurrentItem();
    void saveBackForwardSnapshotForItem(WebBackForwardListItem&);

    void insertTextPlaceholderWithSize(CGSize, void(^ _Nonnull completionHandler)(NSTextPlaceholder * _Nullable));
    void removeTextPlaceholder(NSTextPlaceholder * _Nullable, bool willInsertText, void(^ _Nonnull completionHandler)());

    _WKWarningView *warningView() LIFETIME_BOUND CF_SWIFT_UNAVAILABLE("returns a +0 object; Swift uses accessibilityWarningViewForSwift") { return m_warningView.get(); }
    // FIXME: Remove this when Swift can call a LIFETIME_BOUND accessor that returns an Objective-C object without `unsafe`.
    bool hasWarningView() const { return !!m_warningView; }

    ViewGestureController* gestureController() const LIFETIME_BOUND_EXCEPT_IN_SWIFT { return m_gestureController.get(); }
    ViewGestureController& ensureGestureController() LIFETIME_BOUND_EXCEPT_IN_SWIFT;
#if HAVE(APPKIT_GESTURES_SUPPORT)
    WKAppKitGestureController *appKitGestureController() const LIFETIME_BOUND CF_SWIFT_UNAVAILABLE("returns a +0 object; Swift uses protectedAppKitGestureController") { return m_appKitGestureController.get(); }
    RetainPtr<WKAppKitGestureController> protectedAppKitGestureController() const { return m_appKitGestureController; }
    void setTextSelectionDragGesture(NSGestureRecognizer *, void (^ _Nonnull completionHandler)(NSDraggingSession * _Nullable));
    void invalidateCachedPositionInformation();
    void positionInformationDidChange(const InteractionInformationAtPosition&);
    void installClickHighlightView(NSView *);
#endif
    NODELETE void setAllowsBackForwardNavigationGestures(bool);
    bool allowsBackForwardNavigationGestures() const { return m_allowsBackForwardNavigationGestures; }
    NODELETE void setAllowsMagnification(bool);
    bool allowsMagnification() const { return m_allowsMagnification; }

    void setMagnification(double, CGPoint centerPoint);
    void setMagnification(double);
    double magnification() const;
    void setCustomSwipeViews(NSArray *);
    WebCore::FloatRect windowRelativeBoundsForCustomSwipeViews() const;
    NODELETE WebCore::FloatBoxExtent customSwipeViewsObscuredContentInsets() const;
    void setCustomSwipeViewsObscuredContentInsets(WebCore::FloatBoxExtent);
    void setDidMoveSwipeSnapshotCallback(BlockPtr<void (CGRect)>&&);
    // FIXME: (rdar://170854276) Swift cannot spell a C++ class template instantiation.
    void setDidMoveSwipeSnapshotCallbackForSwift(void (^callback)(CGRect)) { setDidMoveSwipeSnapshotCallback(callback); }

    RetainPtrNSEvent setLastMouseDownEvent(RetainPtrNSEvent);

#if ENABLE(MAC_GESTURE_EVENTS)
    void gestureEventWasNotHandledByWebCore(const NativeWebGestureEvent&);
#endif

    void didRestoreScrollPosition();
    void applyNativeMagnification(float magnification, WebEventPhase, WebCore::FloatPoint originInViewCoordinates, WebEventInputSource = WebEventInputSource::Default);
    
    void scrollToRect(WebCore::FloatRect, WebCore::FloatPoint);

    void doneWithKeyEvent(RetainPtrNSEvent, bool eventWasHandled);
    void insertPlainText(RetainPtrNSString);
    NSTextInputContext *inputContext();
    NSTextInputContext *inputContextForSelectionUpdates();
    NODELETE NSAttributedString *attributedSubstringForProposedRange(NSRange, NSRangePointer actualRange);
    NODELETE NSRect firstRectForCharacterRange(NSRange, NSRangePointer actualRange);

    // Override this so that AppKit will send us arrow keys as key down events so we can
    // support them via the key bindings mechanism.
    static bool wantsKeyDownForEvent(NSEvent *) { return true; }

    bool isContentRichlyEditable() const;

    void createFlagsChangedEventMonitor();
    void removeFlagsChangedEventMonitor();
    NODELETE bool hasFlagsChangedEventMonitor();

    void mouseMoved(RetainPtrNSEvent, WebEventInputSource = WebEventInputSource::Default);
    void mouseEntered(RetainPtrNSEvent);
    void mouseExited(RetainPtrNSEvent);

    void forceRequestCandidatesForTesting();
    bool shouldRequestCandidates() const;

#if ENABLE(IMAGE_ANALYSIS)
    void requestTextRecognition(const URL& imageURL, WebCore::ShareableBitmap::Handle&& imageData, const String& sourceLanguageIdentifier, const String& targetLanguageIdentifier, CompletionHandler<void(WebCore::TextRecognitionResult&&)>&&);
    void computeHasVisualSearchResults(const URL& imageURL, WebCore::ShareableBitmap& imageBitmap, CompletionHandler<void(bool)>&&);
    int32_t processImageAnalyzerRequest(VKCImageAnalyzerRequest * _Nonnull request, ImageAnalyzerRequestCompletionHandler&& completion) { return processImageAnalyzerRequest(RetainPtr { request }, ImageAnalyzerRequestReply { WTF::move(completion) }); }
    int32_t processImageAnalyzerRequest(RetainPtrVKCImageAnalyzerRequest, ImageAnalyzerRequestReply);

    WebCore::FloatRect imageAnalysisInteractionBounds() const { return m_imageAnalysisInteractionBounds; }
    VKCImageAnalysisOverlayView *imageAnalysisOverlayView() const LIFETIME_BOUND { return m_imageAnalysisOverlayView.get(); }
#endif // ENABLE(IMAGE_ANALYSIS)

    bool imageAnalysisOverlayViewHasCursorAtPoint(NSPoint locationInView) const;

    bool acceptsPreviewPanelControl(RetainPtrQLPreviewPanel);
    void beginPreviewPanelControl(RetainPtrQLPreviewPanel);
    void endPreviewPanelControl(RetainPtrQLPreviewPanel);

    bool windowIsFrontWindowUnderMouse(RetainPtrNSEvent);

    NODELETE bool requiresUserActionForEditingControlsManager() const;

    WebCore::UserInterfaceLayoutDirection userInterfaceLayoutDirection();
    void setUserInterfaceLayoutDirection(NSUserInterfaceLayoutDirection);

    void handleAcceptedCandidate(RetainPtrNSTextCheckingResult);

#if HAVE(TOUCH_BAR)
    RetainPtrNSTouchBar makeTouchBar();
    void updateTouchBar();
    static void didDestroyTouchBars(RetainPtrNSObject touchBarStateStorage);

    // FIXME: (rdar://193738426) A LIFETIME_BOUND accessor that returns a reference imports into Swift as an unsafe pointer.
    struct TouchBarEditorState {
        bool isContentEditable { false };
        bool isContentRichlyEditable { false };
        bool isInPasswordField { false };
        bool isRangeSelection { false };
        bool hasPostLayoutData { false };
        bool isHandlingAcceptedCandidate { false };
        bool isBold { false };
        bool isItalic { false };
        bool isUnderlined { false };
        ListType enclosingListType { ListType::None };
        TextAlignment textAlignment { TextAlignment::Natural };
        RetainPtr<NSColor> textColor;
    };
    enum class IncludeTypingAttributes : bool { No, Yes };
    TouchBarEditorState touchBarEditorState(IncludeTypingAttributes) const;
    RetainPtrNSTouchBar mediaTouchBarForUpdate();
    RetainPtrNSObject touchBarStateStorage() const { return m_touchBarStateStorage; }
    void setTouchBarStateStorage(NSObject *state) { m_touchBarStateStorage = state; }
#if ENABLE(WEB_PLAYBACK_CONTROLS_MANAGER)
    WebCore::PlatformPlaybackSessionInterface* playbackSessionInterface() const;
    bool isPictureInPictureActive();
    void togglePictureInPicture();
    bool isInWindowFullscreenActive() const;
    void enterInWindowFullscreen();
    void exitInWindowFullscreen();
    void updateMediaPlaybackControlsManager();
    RetainPtr<WebPlaybackControlsManager> playbackControlsManagerForSwift() const { return m_playbackControlsManager; }

    AVTouchBarScrubber *mediaPlaybackControlsView() const;
#endif
    void nowPlayingMediaTitleAndArtist(void(^ _Nonnull completionHandler)(NSString * _Nullable, NSString * _Nullable));

    bool canTogglePictureInPicture();
#endif // HAVE(TOUCH_BAR)

    bool beginBackSwipeForTesting();
    bool completeBackSwipeForTesting();
    bool didCallEndSwipeGestureForTesting() const;

    bool useFormSemanticContext() const;
    void semanticContextDidChange();

    void effectiveAppearanceDidChange();
    bool effectiveAppearanceIsDark();
    NODELETE bool effectiveUserInterfaceLevelIsElevated();

    void takeFocus(WebCore::FocusDirection);
    void clearPromisedImageDragData() { m_promisedImageDragData.reset(); }

    void requestDOMPasteAccess(WebCore::DOMPasteAccessCategory, WebCore::DOMPasteRequiresInteraction, WebCore::FrameIdentifier, WebCore::IntRect, String originIdentifier, DOMPasteAccessReply);
    NSMenu *domPasteMenu() const LIFETIME_BOUND { return m_domPasteState ? m_domPasteState->menu.get() : nullptr; }
    void hideDOMPasteMenuWithResult(WebCore::DOMPasteAccessResponse);

    // FIXME: (rdar://170854276) Swift cannot spell a C++ class template instantiation.
    bool hasDOMPasteState() const { return !!m_domPasteState; }
    void setDOMPasteState(RetainPtrNSMenu, RetainPtrNSObject menuDelegate, DOMPasteAccessReply, WebCore::FrameIdentifier);
    void grantAccessToCurrentPasteboardDataThenReply(String pasteboardName, WebCore::FrameIdentifier, DOMPasteAccessReply);
    void grantAccessToCurrentPasteboardDataForState(String pasteboardName);
    bool pasteboardCustomDataOriginMatches(RetainPtrNSPasteboard, String origin);

#if HAVE(TRANSLATION_UI_SERVICES) && ENABLE(CONTEXT_MENUS)
    bool canHandleContextMenuTranslation() const;
    void handleContextMenuTranslation(const WebCore::TranslationContextMenuInfo&);
#endif

#if ENABLE(WRITING_TOOLS) && ENABLE(CONTEXT_MENUS)
    bool canHandleContextMenuWritingTools() const;
#endif

#if ENABLE(MEDIA_SESSION_COORDINATOR)
    MediaSessionCoordinatorProxyPrivate* mediaSessionCoordinatorForTesting() LIFETIME_BOUND { return m_coordinatorForTesting.get(); }
    void setMediaSessionCoordinatorForTesting(MediaSessionCoordinatorProxyPrivate*);
#endif

#if ENABLE(DATA_DETECTION)
    void handleClickForDataDetectionResult(const WebCore::DataDetectorElementInfo&, const WebCore::IntPoint&);
#endif

    void beginTextRecognitionForVideoInElementFullscreen(WebCore::ShareableBitmap::Handle&&, WebCore::FloatRect);
    void cancelTextRecognitionForVideoInElementFullscreen();

#if HAVE(INLINE_PREDICTIONS)
    void setInlinePredictionsEnabled(bool enabled) { m_inlinePredictionsEnabled = enabled; }
    bool inlinePredictionsEnabled() const { return m_inlinePredictionsEnabled; }
#endif

#if ENABLE(WRITING_TOOLS)
    void showWritingTools(WTRequestedTool = WTRequestedToolIndex);
    bool shouldAllowWritingToolsAffordance() const;
    bool shouldSendSelectionUpdatesForWritingToolsAffordance() const;
    WebCore::WritingTools::Behavior configurationWritingToolsBehaviorForSwift() const;
    static WTRequestedTool requestedToolFromTag(NSInteger tag) { return static_cast<WTRequestedTool>(tag); }
    static WebCore::WritingTools::RequestedTool webRequestedToolFromTag(NSInteger tag) { return static_cast<WebCore::WritingTools::RequestedTool>(tag); }
    // FIXME: Move these to Swift when Swift accepts PAL's mutable soft-link class getters.
    static void showWritingToolsForSwift(WTRequestedTool, NSRect selectionRect, NSView *);
    static void scheduleShowWritingToolsAffordanceForSwift(NSRect selectionRect, NSView *);
    static bool writingToolsViewControllerIsAvailableForSwift();
#if HAVE(APPKIT_SIRI_AFFORDANCE)
    static bool writingToolsViewControllerIsEnhancedSiriAvailableForSwift();
#endif

    void addTextAnimationForAnimationID(WTF::UUID, const WebCore::TextAnimationData&);
    void removeTextAnimationForAnimationID(WTF::UUID);

    void hideTextAnimationView();

#if ENABLE(WRITING_TOOLS_TEXT_EFFECTS)
    void addTextEffectForID(NSUUID *, const WebCore::TextEffectData&);
    void removeTextEffectForID(NSUUID *);
#endif
#endif

#if HAVE(INLINE_PREDICTIONS)
    bool allowsInlinePredictions() const;
#endif

#if ENABLE(CONTENT_INSET_BACKGROUND_FILL)
    void updateScrollPocket();
    NSScrollPocket *topScrollPocket() const LIFETIME_BOUND CF_SWIFT_UNAVAILABLE("returns a +0 object; Swift uses topScrollPocketObject") { return m_topScrollPocket.get(); }
    void registerViewAboveScrollPocket(RetainPtrNSView);
    void unregisterViewAboveScrollPocket(RetainPtrNSView);
    void updateScrollPocketVisibilityWhenScrolledToTopAndNonEditable();
    void updateTopScrollPocketCaptureColor();
    void updateTopScrollPocketStyle();
    void updatePrefersSolidColorHardPocket();
    void setClientImplicitlyRequestedTopScrollPocket();
#endif

#if HAVE(LIQUID_GLASS_ADJUSTMENTS)
    void updateAllowsSeparatorForScrollPocket();
#endif

#if ENABLE(HORIZONTAL_BANNER_VIEW_OVERLAYS)
    CGFloat webContentDistanceFromLeftEdge() const { return m_webContentDistanceFromLeftEdge; }
    CGFloat webContentDistanceFromRightEdge() const { return m_webContentDistanceFromRightEdge; }
    void didUpdateTransientZoomStateForScrollPocket(std::optional<TransientZoomState>);
    void updateWebContentDistancesFromEdges();
#endif

#if HAVE(NSREFRESHCONTROLLER)
    void setRefreshController(RetainPtrNSRefreshController);
    NSRefreshController *refreshController() const LIFETIME_BOUND { return m_refreshController.get(); }

    CGFloat topScrollStretchForRefreshController() const;
    CGFloat refreshControllerSnappingThreshold() const;
    bool refreshControllerIsTracking() const { return m_refreshControllerIsTracking; }
    void clearRefreshControllerTracking() { m_refreshControllerIsTracking = false; }
    void updateRefreshControllerForPanGesture(NSGestureRecognizerState, RefreshControllerEligibility);
    void updateRefreshControllerFrame();
    void topScrollStretchDidChange(CGFloat topScrollStretch);
#endif

#if ENABLE(VIDEO)
    void showCaptionDisplaySettings(WebCore::HTMLMediaElementIdentifier, const WebCore::ResolvedCaptionDisplaySettingsOptions&, CompletionHandler<void(std::expected<void, WebCore::ExceptionData>&&)>&&);
#endif

#if HAVE(APPKIT_GESTURES_SUPPORT)
    void setUpGestureController();
    void addTextSelectionManager();
    void beginSuppressingSingleClickGestureForTextSelection();
    void endSuppressingSingleClickGestureForTextSelection();
#endif

    // FIXME: (rdar://191370661) Swift over-releases an Objective-C object an inline C++ function returns under thin LTO.
    // FIXME: (rdar://193738426) A LIFETIME_BOUND accessor that returns a reference imports into Swift as an unsafe pointer.
    WebPageProxy* pageForSwift() const SWIFT_RETURNS_UNRETAINED { return m_page.ptr(); }
    RetainPtrNSObject keyStateStorage() const { return m_keyStateStorage; }
    void setKeyStateStorage(NSObject *keyState) { m_keyStateStorage = keyState; }

    enum class MouseEventState : uint8_t { Pending, Handled, Unhandled };
    struct PendingMouseEvent {
        uint64_t identifier { 0 };
        RetainPtr<NSEvent> event;
        WebEventInputSource inputSource { WebEventInputSource::Default };
        WebCore::PlatformMouseEvent::CanInitiateDrag canInitiateDrag { WebCore::PlatformMouseEvent::CanInitiateDrag::Yes };
        MouseEventState state { MouseEventState::Pending };
    };
    bool hasPendingMouseEvents() const { return !m_pendingMouseEvents.isEmpty(); }
    void appendPendingMouseEvent(uint64_t identifier, NSEvent *event, WebEventInputSource inputSource, WebCore::PlatformMouseEvent::CanInitiateDrag canInitiateDrag) { m_pendingMouseEvents.append({ identifier, event, inputSource, canInitiateDrag, MouseEventState::Pending }); }
    MouseEventState firstPendingMouseEventState() const { return m_pendingMouseEvents.isEmpty() ? MouseEventState::Pending : m_pendingMouseEvents.first().state; }
    PendingMouseEvent takeFirstPendingMouseEvent() { return m_pendingMouseEvents.takeFirst(); }
    bool resolvePendingMouseEventState(uint64_t identifier, MouseEventState);
    void markPendingMouseEventsUnhandled();

    RetainPtrNSArray pdfHUDViews() const;
    bool hasPDFHUDViews() const { return !_pdfHUDViews.isEmpty(); }
    bool isFlagsChangedEventMonitorTrackingArea(NSTrackingArea *trackingArea) const { return trackingArea == m_flagsChangedEventMonitorTrackingArea.get(); }
    RetainPtrNSView layerHostingView() const { return m_layerHostingView; }
#if ENABLE(CONTENT_INSET_BACKGROUND_FILL)
    RetainPtrNSHashTableOfNSView viewsAboveScrollPocketForSwift() const { return m_viewsAboveScrollPocket; }
    RetainPtrNSHashTableOfNSView ensureViewsAboveScrollPocketForSwift();
#endif
    void clearTrackingRectOwnerForSwift() { m_trackingRectOwner = nil; }
    void dispatchOnMainRunLoopForSwift(void (^)(void));
    static void dispatchOnMainRunLoopUnconditionallyForSwift(void (^ _Nonnull)(void));
    bool hasMainFrameForSwift() const;
    bool mainFrameContainsPluginDocumentForSwift() const;
    bool hasTargetWindowForMovePreparationForSwift() const { return !!m_targetWindowForMovePreparation; }
    NSWindow *targetWindowForMovePreparationForSwift() const;
    float targetWindowBackingScaleFactorForSwift() const;
    RetainPtr<WKMouseTrackingObserver> mouseTrackingObserver() const { return m_mouseTrackingObserver; }
    RetainPtrId trackingRectOwner() const { return m_trackingRectOwner.get(); }
    RetainPtrNSEvent toolTipEnterExitEvent(NSEventType);

    RetainPtr<WKEditorUndoTarget> undoTarget() const { return m_undoTarget; }

    bool editorStateHasPostLayoutData() const;
    bool editorStateSelectionIsRange() const;
    bool editorStateIsEditableOrRanged() const;
    bool editorStateHasComposition() const;
    bool editorStateCanEnableWritingSuggestions() const;
    WebCore::IntRect editorStateSelectionBoundingRect() const;
    bool editorStateSelectionIsTransparentOrFullyClipped() const;
    bool editorStateIsContentEditable() const;
    // FIXME: (rdar://193738426) A LIFETIME_BOUND accessor that returns a reference imports into Swift as an unsafe pointer.
    WebCore::FloatBoxExtent pageObscuredContentInsetsForSwift() const;
    bool viewHasWindowForSwift() const;
    bool viewWindowIsKeyForSwift() const;
#if ENABLE(IMAGE_ANALYSIS)
    bool hasQuickLookPreviewControllerForSwift() const;
#endif
    RetainPtr<WKImmediateActionController> immediateActionControllerForSwift() const { return m_immediateActionController; }
    void updateContentRelativeViewsHysteresisForSwift(ContentRelativeChildViewsSuppressionType);
#if ENABLE(WRITING_TOOLS)
    RetainPtr<WKTextAnimationManager> textAnimationTypeManagerForSwift() const { return m_textAnimationTypeManager; }
#endif
    void requestDataDetectorsBubbleClosureForSwift();
    // FIXME: Move this to Swift when Swift can reach WebPageProxy::dismissCorrectionPanel, which is private, and m_pageClient, which is private.
    void dismissCorrectionPanelIgnoredForSwift();
    RetainPtr<WKWindowVisibilityObserver> windowVisibilityObserver() const { return m_windowVisibilityObserver; }
#if HAVE(TRANSLATION_UI_SERVICES) && ENABLE(CONTEXT_MENUS)
    // FIXME: Move these to Swift when Swift imports WeakObjCPtr as safe.
    RetainPtr<NSPopover> lastContextMenuTranslationPopover() const { return m_lastContextMenuTranslationPopover.get(); }
    void setLastContextMenuTranslationPopover(NSPopover *popover) { m_lastContextMenuTranslationPopover = popover; }
#endif
#if HAVE(APPKIT_GESTURES_SUPPORT)
    RetainPtr<WKTextSelectionController> textSelectionController() const { return m_textSelectionController; }
#endif

    // FIXME: Move handleKeyboardEventForSwift to Swift when a module map lists NativeWebKeyboardEvent.h.
    bool editorStateIsInPasswordField() const;
    bool editorStateInputMethodUsesCorrectKeyEventOrder() const;
    bool editorStateInputMethodMustUseCompositionEvents() const;
    void handleKeyboardEventForSwift(RetainPtrNSEvent, bool handledByInputMethod, bool replacesSoftSpace, const KeypressCommandVector&);
    static void autoreleaseEventForSwift(RetainPtrNSEvent);
    // FIXME: Move this to Swift when Swift imports an Objective-C completion handler AppKit calls on the main thread as main-actor, not `@Sendable`.
    static void handleEventByInputMethodForSwift(NSTextInputContext *, NSEvent *, NS_SWIFT_UI_ACTOR void (^)(BOOL handled));

    void appendToFirstCollectedKeypressCommands(WebCore::KeypressCommand);
    void setStagedMarkedRange(NSRange);
    void setSoftSpaceRange(NSRange);

    bool inputMethodUsesCorrectKeyEventOrder();

    // FIXME: Remove these when a CompletionHandler made from a Swift closure can take a const reference argument.
    void getSelectedRangeAsyncForSwift(CompletionHandler<void(TextInputRanges)>&&);
    static bool hasTextCompletionAttribute(NSAttributedString * _Nullable);
    bool lastStringForCandidateRequestEquals(const String& string) const { return m_lastStringForCandidateRequest == string; }
    void getMarkedRangeAsyncForSwift(CompletionHandler<void(NSRange)>&&);
    void attributedSubstringForCharacterRangeAsyncForSwift(NSRange, CompletionHandler<void(TextInputSubstring)>&&);
    void firstRectForCharacterRangeAsyncForSwift(NSRange, CompletionHandler<void(TextInputRect)>&&);
    // FIXME: (rdar://170854276) Swift cannot spell a C++ class template instantiation.
    void insertTextAsyncForSwift(const String&, NSRange replacementRange, NSAttributedString * _Nullable source, bool replacesSoftSpace);
    void storeInsertTextCommandForSwift(const String&, NSRange replacementRange);
    void setCompositionAsyncForSwift(const String&, NSAttributedString * _Nullable source, NSRange selectedRange, NSRange replacementRange);
    void storeSetMarkedTextCommandForSwift(const String&, NSAttributedString * _Nullable source, NSRange selectedRange, NSRange replacementRange);

    // FIXME: Remove these when `SWIFT_PRIVATE_FILEID` can give more than one file a class's private fields.
    bool hasImmediateActionGestureRecognizer() const { return !!m_immediateActionGestureRecognizer; }
    RetainPtr<NSGestureRecognizer> immediateActionGestureRecognizer() const;
    // FIXME: (rdar://191370661) Swift over-releases an Objective-C object an inline C++ function returns under thin LTO.
    bool hasInputContextForSelectionUpdates();
    void resolvePendingMouseEvent(uint64_t identifier, MouseEventState);
    void dispatchReadyMouseEvents();
    RetainPtrWKWebView protectedWebViewForSwift() const { return m_view.get(); }
    // FIXME: (rdar://191370661) Swift over-releases an Objective-C object an inline C++ function returns under thin LTO.
    NSView * _Nullable contentViewSuperviewForSwift() const;
    RetainPtr<CALayer> rootLayerForSwift() const { return m_rootLayer; }
    bool isContentRichlyEditableField() const;
    // FIXME: (rdar://130765784) Swift's ObjectIdentifier does not take a foreign reference type.
    String logIdentifierForSwift() const;
    // FIXME: Move this to Swift when Swift imports an Objective-C completion handler AppKit calls on the main thread as main-actor, not `@Sendable`.
    void askInputContextAboutMouseEventForSwift(RetainPtrNSTextInputContext, uint64_t identifier, RetainPtrNSEvent);
    bool urlIsBlockedByScreenTimeForSwift();
    void dismissCampoControllerIfVisibleForSwift();
#if ENABLE(IMAGE_ANALYSIS)
    void fulfillDeferredImageAnalysisOverlayViewHierarchyTask();
#endif
#if HAVE(NSREFRESHCONTROLLER)
    void notifyScrollingCoordinatorOfRefreshControllerForSwift(bool hasRefreshController, float snappingThreshold);
    void notifyScrollingCoordinatorOfTopScrollStretchForSwift(float);
    void notifyScrollingCoordinatorOfSnappingThresholdForSwift(float);
#endif

    // FIXME: Remove these when `SWIFT_PRIVATE_FILEID` can give more than one file a class's private fields.
    // FIXME: (rdar://191370661) Swift over-releases an Objective-C object an inline C++ function returns under thin LTO.
    RetainPtrNSView pdfHUDViewForSwift(PDFPluginIdentifier) const;
    RetainPtrNSView takePDFHUDViewForSwift(PDFPluginIdentifier);
    void clearPDFHUDViewsForSwift() { _pdfHUDViews.clear(); }
    // FIXME: Swift does not see the forward-declared WKPDFHUDView protocol.
    void addPDFHUDViewForSwift(PDFPluginIdentifier, WKDefaultPDFHUDView * _Nonnull);
    void addPDFHUDViewForSwift(PDFPluginIdentifier, WKAlternatePDFHUDView * _Nonnull);
    void addRegisteredRemoteAccessibilityPidForSwift(pid_t pid) { m_registeredRemoteAccessibilityPids.add(pid); }
    void removeRegisteredRemoteAccessibilityPidForSwift(pid_t pid) { m_registeredRemoteAccessibilityPids.remove(pid); }
    void registerUIProcessAccessibilityTokensForSwift(RetainPtrNSData elementToken, RetainPtrNSData windowToken);
    bool legacyMainFrameProcessIsSuspendedForSwift() const;
    void initializeAccessibilityIfNecessaryForSwift();
    // FIXME: (rdar://191370661) Swift over-releases an Objective-C object an inline C++ function returns under thin LTO.
    RetainPtrId accessibilityWarningViewForSwift() const;
    // FIXME: Move this to Swift when Swift can reach m_pageClient, which is private.
    CGRect rootViewToScreenForSwift(CGRect);
#if ENABLE(IMAGE_ANALYSIS)
    // FIXME: (rdar://191370661) Swift over-releases an Objective-C object an inline C++ function returns under thin LTO.
    RetainPtrVKCImageAnalyzer ensureImageAnalyzerForSwift();
    RetainPtrVKCImageAnalyzer imageAnalyzerForSwift() const { return m_imageAnalyzer; }
    void clearImageAnalysisOverlayViewDelegateForSwift() { m_imageAnalysisOverlayViewDelegate = nil; }
    // FIXME: Move this to Swift when a Swift closure VisionKit calls on its own queue does not fail the main-actor executor check.
    static void (^ _Nonnull makeImageAnalyzerRequestCompletionBlockForSwift(ImageAnalyzerRequestReply))(VKCImageAnalysis * _Nullable, NSError * _Nullable);
    static RetainPtrVKCImageAnalysisOverlayView makeImageAnalysisOverlayViewForSwift(CGRect frame);
    void setUpImageAnalysisOverlayViewDelegateForSwift();
    void installImageAnalysisOverlayView(RetainPtrVKCImageAnalysis);
    void uninstallImageAnalysisOverlayView();
    void performOrDeferImageAnalysisOverlayViewHierarchyTask(NS_SWIFT_UI_ACTOR void (^ _Nonnull)(void));
#endif

    // FIXME: Remove these when `SWIFT_PRIVATE_FILEID` can give more than one file a class's private fields.
    NSInteger initialNumberOfValidItemsForDrop() const { return m_initialNumberOfValidItemsForDrop; }
    void setInitialNumberOfValidItemsForDrop(NSInteger count) { m_initialNumberOfValidItemsForDrop = count; }

    // FIXME: (rdar://170854276) Swift cannot spell a C++ class template instantiation.
    bool handleLegacyFilesPromisePasteboardForSwift(RetainPtrNSObject draggingInfo, WebCore::DragData);
    bool handleLegacyFilesPasteboardForSwift(RetainPtrNSObject draggingInfo, WebCore::DragData);
    RetainPtrNSArray promiseReceiverFileTypesForSwift(RetainPtrNSObject draggingInfo) const;
    bool promisedImageHasDataForSwift() const;
    RetainPtrNSData promisedImageDataForSwift() const;
    String promisedImageUTIForSwift() const;
    RetainPtrNSData promisedImageArchiveDataForSwift() const;
    void setPasteboardExpirationForSwift(RetainPtrNSPasteboard);
    WebCore::DragData makeDragDataForSwift(RetainPtrNSObject draggingInfo, WebCore::IntPoint client, WebCore::IntPoint global, NSDragOperation sourceOperationMask, uint8_t applicationFlagBits, bool hasDestinationAction, NSUInteger destinationAction, RetainPtrNSArray promisedFileMIMETypes) const;
    WebCore::IntPoint globalPointForSwift(CGPoint, RetainPtrNSWindow) const;
    void dragEndedForSwift(WebCore::IntPoint client, WebCore::IntPoint global, NSDragOperation);
    void performDragOperationWithoutFiles(WebCore::DragData, String pasteboardName);
    bool writeAttachmentFileWrapperToURL(String attachmentIdentifier, RetainPtrNSURL, void(^ _Nonnull completionHandler)(NSError * _Nullable));
    RetainPtrNSData promisedImageTIFFDataForSwift() const;
    void writePromisedImageOriginForSwift(RetainPtrNSPasteboard);

    struct PromisedImageDragData {
        Ref<WebCore::BitmapImage> image;
        String filename;
        String extension;
        String title;
        String url;
        String visibleURL;
        String imageUTI;
        RefPtr<WebCore::FragmentedSharedBuffer> archiveBuffer;
        String originIdentifier;
    };

private:
    // FIXME: Remove SWIFT_UNSAFE from the const fields when Swift does not make a const field writable in the file SWIFT_PRIVATE_FILEID names.
#if HAVE(TOUCH_BAR)
    void updateMediaTouchBar();

    bool useMediaPlaybackControlsView() const;

    bool pageIsScrolledToTop() const { return m_lastPageScrollOffset.y() <= 0; }

    void updateCursorOverlapsSelectionAndNotifyIfNeeded();

    bool m_clientWantsMediaPlaybackControlsView { false };
    // FIXME: Declare this with its Swift class when WebKit's C++ can name a Swift class.
    RetainPtr<NSObject> m_touchBarStateStorage;
    SWIFT_UNSAFE const RetainPtr<WebPlaybackControlsManager> m_playbackControlsManager;
    SWIFT_UNSAFE const RetainPtr<NSCustomTouchBarItem> m_exitFullScreenButton;

#if ENABLE(WEB_PLAYBACK_CONTROLS_MANAGER)
    SWIFT_UNSAFE const RetainPtr<AVTouchBarPlaybackControlsProvider> m_mediaTouchBarProvider;
    SWIFT_UNSAFE const RetainPtr<AVTouchBarScrubber> m_mediaPlaybackControlsView;
#endif // ENABLE(WEB_PLAYBACK_CONTROLS_MANAGER)
#endif // HAVE(TOUCH_BAR)


    void sendToolTipMouseExited();
    void sendToolTipMouseEntered();

    void reparentLayerTreeInThumbnailView();
    // Returns true if the thumbnail view consumed the layer.
    bool updateThumbnailViewLayer();

    void setUserInterfaceItemState(RetainPtrNSString commandName, bool enabled, int state);

    void flushPendingMouseEvents();

    void scheduleMouseDidMoveOverElementForModifierFlagsChange(RetainPtrNSEvent);

    void flushPendingMouseEventCallbacks();

    void viewWillMoveToWindowImpl(NSWindow *);

#if ENABLE(IMAGE_ANALYSIS)
    VKCImageAnalyzer* ensureImageAnalyzer();
#endif

    WeakObjCPtr<WKWebView> m_view;
    SWIFT_UNSAFE const UniqueRef<PageClient> m_pageClient;
    SWIFT_UNSAFE const Ref<WebPageProxy> m_page;

    bool m_willBecomeFirstResponderAgain { false };
    bool m_inBecomeFirstResponder { false };
    bool m_inResignFirstResponder { false };
    bool m_isExecutingSavedCommandBySelector { false };

    CGRect m_contentPreparationRect { { 0, 0 }, { 0, 0 } };
    bool m_useContentPreparationRectForVisibleRect { false };
    bool m_clipsToVisibleRect { false };
    bool m_needsViewFrameInWindowCoordinates;
    bool m_didScheduleWindowAndViewFrameUpdate { false };
    // Whether this view has pushed its frames since accessibility was turned on.
    bool m_didUpdateFramesForAccessibility { false };
    bool m_windowOcclusionDetectionEnabled { true };
    bool m_windowIsEnteringOrExitingFullScreen { false };

    CGSize m_scrollOffsetAdjustment { 0, 0 };

    CGSize m_intrinsicContentSize { 0, 0 };

    RetainPtr<WKViewLayoutStrategy> m_layoutStrategy;
    WKLayoutMode m_lastRequestedLayoutMode { kWKLayoutModeViewSize };
    CGFloat m_lastRequestedViewScale { 1 };
    CGSize m_lastRequestedFixedLayoutSize { 0, 0 };

    bool m_inSecureInputState { false };
    SWIFT_UNSAFE const RetainPtr<WKEditorUndoTarget> m_undoTarget;

#if ENABLE(FULLSCREEN_API)
    RetainPtr<WKFullScreenWindowController> m_fullScreenWindowController;
#endif

#if ENABLE(DOCUMENT_PIP)
    RetainPtr<WKDocumentPictureInPictureWindowController> m_documentPictureInPictureWindowController;
    WeakObjCPtr<WKDocumentPictureInPictureWindowController> m_hostingDocumentPictureInPictureWindowController;
#endif

    HashMap<WebKit::PDFPluginIdentifier, RetainPtr<NSView<WKPDFHUDView>>> _pdfHUDViews;

    RetainPtr<WKShareSheet> _shareSheet;

#if ENABLE(WEB_AUTHN)
    RetainPtr<WKDigitalCredentialsPicker> _digitalCredentialsPicker;
#endif

    SWIFT_UNSAFE const RetainPtr<WKWindowVisibilityObserver> m_windowVisibilityObserver;
    SWIFT_UNSAFE const RetainPtr<WKAccessibilitySettingsObserver> m_accessibilitySettingsObserver;

    bool m_shouldDeferViewInWindowChanges { false };
    bool m_viewInWindowChangeWasDeferred { false };
    bool m_isPreparingToUnparentView { false };
    RetainPtr<NSWindow> m_targetWindowForMovePreparation;

    RetainPtr<id> m_flagsChangedEventMonitor;

    SWIFT_UNSAFE const UniqueRef<PAL::HysteresisActivity> m_contentRelativeViewsHysteresis;
    SWIFT_UNSAFE const std::unique_ptr<PAL::HysteresisActivity> m_pageScrollingHysteresis;
    bool m_contentRelativeViewsNeedToBeRepositioned { false };
    bool m_cursorOverlapsSelection { false };

    RetainPtr<NSColorSpace> m_colorSpace;

    RetainPtr<NSColor> m_backgroundColor;

    RetainPtr<NSEvent> m_lastMouseDownEvent;
    RetainPtr<NSEvent> m_lastPressureEvent;

    bool m_ignoresNonWheelEvents { false };
    bool m_ignoresMouseMoveEvents { false };
    bool m_ignoresAllEvents { false };
    bool m_ignoresMouseDraggedEvents { false };

    SWIFT_UNSAFE const RetainPtr<WKImmediateActionController> m_immediateActionController;
    SWIFT_UNSAFE const RetainPtr<NSImmediateActionGestureRecognizer> m_immediateActionGestureRecognizer;

    bool m_allowsLinkPreview { true };

    SWIFT_UNSAFE const RetainPtr<WKMouseTrackingObserver> m_mouseTrackingObserver;
    RetainPtr<NSTrackingArea> m_primaryTrackingArea;
    SWIFT_UNSAFE const RetainPtr<NSTrackingArea> m_flagsChangedEventMonitorTrackingArea;

    NSToolTipTag m_lastToolTipTag { 0 };
    WeakObjCPtr<id> m_trackingRectOwner;
    void* m_trackingRectUserData { nullptr };

    RetainPtr<CALayer> m_rootLayer;
    SWIFT_UNSAFE const RetainPtr<NSView> m_layerHostingView;

    RetainPtr<CALayer> m_headerBannerLayer;
    RetainPtr<CALayer> m_footerBannerLayer;

    WeakObjCPtr<_WKThumbnailView> m_thumbnailView;

    RetainPtr<_WKRemoteObjectRegistry> m_remoteObjectRegistry;

    RefPtr<ViewGestureController> m_gestureController;
    bool m_allowsBackForwardNavigationGestures { false };
    bool m_allowsMagnification { false };

    RetainPtr<NSAccessibilityRemoteUIElement> m_remoteAccessibilityChild;
    RetainPtr<NSData> m_remoteAccessibilityChildToken;
    RetainPtr<NSData> m_remoteAccessibilityTokenGeneratedByUIProcess;
    HashSet<pid_t> m_registeredRemoteAccessibilityPids;

    std::optional<PromisedImageDragData> m_promisedImageDragData;

    CGFloat m_totalHeightOfBanners { 0 };

    RetainPtr<NSView> m_inspectorAttachmentView;

    // We keep here the event when resending it to
    // the application to distinguish the case of a new event from one
    // that has been already sent to WebCore.
    RetainPtr<NSEvent> m_keyDownEventBeingResent;

    Deque<PendingMouseEvent> m_pendingMouseEvents;
    uint64_t m_lastPendingMouseEventIdentifier { 0 };

    String m_lastStringForCandidateRequest;
    NSInteger m_lastCandidateRequestSequenceNumber;
    bool m_isHandlingAcceptedCandidate { false };
    InputType m_focusedElementInputType { InputType::None };
    RetainPtr<_WKWarningView> m_warningView;
    
#if ENABLE(DRAG_SUPPORT)
    NSInteger m_initialNumberOfValidItemsForDrop { 0 };
#endif

#if ENABLE(WRITING_TOOLS)
    SWIFT_UNSAFE const RetainPtr<WKTextAnimationManager> m_textAnimationTypeManager;
#if ENABLE(WRITING_TOOLS_TEXT_EFFECTS)
    SWIFT_UNSAFE const RetainPtr<WKTextEffectManager> m_textEffectManager;
#endif
#endif

    WebCore::IntPoint m_lastPageScrollOffset;
    bool m_isRegisteredScrollViewSeparatorTrackingAdapter { false };
    NSRect m_lastScrollViewFrame { NSZeroRect };

    CGFloat m_fullScreenTitlebarOverlayHeight { 0 };

    struct DOMPasteState {
        RetainPtr<NSMenu> menu;
        RetainPtr<NSObject> menuDelegate;
        CompletionHandler<void(WebCore::DOMPasteAccessResponse)> requestHandler;
        WebCore::FrameIdentifier requestFrame;
    };
    std::optional<DOMPasteState> m_domPasteState;

#if ENABLE(MEDIA_SESSION_COORDINATOR)
    RefPtr<MediaSessionCoordinatorProxyPrivate> m_coordinatorForTesting;
#endif

#if ENABLE(REVEAL)
    RetainPtr<WKRevealItemPresenter> m_revealItemPresenter;
#endif

#if ENABLE(IMAGE_ANALYSIS)
    SWIFT_UNSAFE const RefPtr<WorkQueue> m_imageAnalyzerQueue;
    SWIFT_UNSAFE const RetainPtr<VKCImageAnalyzer> m_imageAnalyzer;
#endif

#if ENABLE(IMAGE_ANALYSIS)
    RetainPtr<VKCImageAnalysisOverlayView> m_imageAnalysisOverlayView;
    RetainPtr<WKImageAnalysisOverlayViewDelegate> m_imageAnalysisOverlayViewDelegate;
    uint32_t m_currentImageAnalysisRequestID { 0 };
    WebCore::FloatRect m_imageAnalysisInteractionBounds;
    std::function<void()> m_imageAnalysisOverlayViewHierarchyDeferredTask;
#endif

#if HAVE(TRANSLATION_UI_SERVICES) && ENABLE(CONTEXT_MENUS)
    WeakObjCPtr<NSPopover> m_lastContextMenuTranslationPopover;
#endif

#if HAVE(REDESIGNED_TEXT_CURSOR)
    const RetainPtr<_WKWebViewTextInputNotifications> m_textInputNotifications;
#endif

#if ENABLE(CONTENT_INSET_BACKGROUND_FILL)
    RetainPtr<NSScrollPocket> m_topScrollPocket;
    SWIFT_UNSAFE const RetainPtr<NSHashTable<NSView *>> m_viewsAboveScrollPocket;
    bool m_clientImplicitlyRequestedTopScrollPocket { false };
#endif

#if ENABLE(HORIZONTAL_BANNER_VIEW_OVERLAYS)
    CGFloat m_webContentDistanceFromLeftEdge { 0 };
    CGFloat m_webContentDistanceFromRightEdge { 0 };
    CGSize m_lastPageContentsSize { 0, 0 };
    std::optional<TransientZoomState> m_transientZoomStateForScrollPocket;
    std::optional<WebCore::IntPoint> m_scrollOffsetBeforeTransientZoom;
    std::optional<double> m_pageScaleBeforeTransientZoom;
#endif

#if HAVE(NSREFRESHCONTROLLER)
    RetainPtr<NSRefreshController> m_refreshController;
    RetainPtr<CAShapeLayer> m_refreshControllerMask;
    CGFloat m_topScrollStretchForRefreshController { 0 };
    bool m_canShowRefreshController { false };
    bool m_refreshControllerIsTracking { false };
    bool m_suppressRefreshControllerUpdates { false };
    CGFloat m_cachedTopScrollStretch { 0 };
#endif

#if HAVE(INLINE_PREDICTIONS)
    bool m_inlinePredictionsEnabled { false };
#endif

    bool m_lastEditorStateWasEditableOrRanged { false };

    // FIXME: Declare this with its Swift class when WebKit's C++ can name a Swift class.
    RetainPtr<NSObject> m_keyStateStorage;

    bool m_usesAutomaticContentInsetBackgroundFill { false };
#if HAVE(NSVIEW_CORNER_CONFIGURATION)
    WebCore::CornerRadii m_lastViewCornerRadii { };
#endif

    // FIXME: Perhaps merge these types at some point?
#if HAVE(APPKIT_GESTURES_SUPPORT)
    SWIFT_UNSAFE const RetainPtr<WKAppKitGestureController> m_appKitGestureController;
    SWIFT_UNSAFE const RetainPtr<WKTextSelectionController> m_textSelectionController;
#endif

#if ENABLE(AX_CUSTOM_COLOR_MODE)
    SWIFT_UNSAFE const RetainPtr<WKAXCustomColorModePreferencesController> m_axCustomColorModeControlsController;
#endif
} SWIFT_SHARED_REFERENCE(incrementCheckedPtrCountOnWebViewImpl, decrementCheckedPtrCountOnWebViewImpl) SWIFT_RETURNED_AS_UNRETAINED_BY_DEFAULT NS_SWIFT_UI_ACTOR NS_SWIFT_SUPPRESS_SENDABLE;

using WeakPtrWebViewImpl = WeakPtr<WebViewImpl>;

} // namespace WebKit

namespace WebKit::CxxInteropSupport {

// FIXME: Remove this once Swift 6.4 is no longer supported. Swift code built with it uses this, since it doesn't find WeakPtr's constructors here.
inline WeakPtrWebViewImpl makeWeakPtr(WebViewImpl& impl)
{
    return impl;
}

} // namespace WebKit::CxxInteropSupport

// FIXME: (rdar://173210238) Use `SWIFT_SHARED_REFERENCE(.incrementCheckedPtrCount, .decrementCheckedPtrCount)` when possible.

SWIFT_UNSAFE inline void incrementCheckedPtrCountOnWebViewImpl(WebKit::WebViewImpl* obj)
{
    obj->incrementCheckedPtrCount();
}

SWIFT_UNSAFE inline void decrementCheckedPtrCountOnWebViewImpl(WebKit::WebViewImpl* obj)
{
    obj->decrementCheckedPtrCount();
}

#endif // PLATFORM(MAC)
