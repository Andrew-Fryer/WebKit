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
#import "PageClientImplMac.h"

#if PLATFORM(MAC)

#import "APIHitTestResult.h"
#import "APIPageConfiguration.h"
#import "AppKitSPI.h"
#import "DrawingAreaProxy.h"
#import "FocusedElementInformation.h"
#import "Logging.h"
#import "NativeWebGestureEvent.h"
#import "NativeWebKeyboardEvent.h"
#import "NativeWebMouseEvent.h"
#import "NativeWebWheelEvent.h"
#import "NavigationState.h"
#import "PlatformWritingToolsUtilities.h"
#import "RemoteLayerTreeCommitBundle.h"
#import "RemoteLayerTreeNode.h"
#import "RemoteScrollingCoordinatorProxy.h"
#import "TextExtractionFilter.h"
#import "TransientZoomState.h"
#import "UndoOrRedo.h"
#import "ViewGestureController.h"
#import "ViewSnapshotStore.h"
#import "WKAPICast.h"
#import "WKAppKitGestureController.h"
#if ENABLE(DOCUMENT_PIP)
#import "WKDocumentPictureInPictureWindowController.h"
#endif
#import "WKFullScreenWindowController.h"
#import "WKStringCF.h"
#import "WKViewInternal.h"
#import "WKWebViewInternal.h"
#import "WKWebViewPrivateForTesting.h"
#import "WebColorPickerMac.h"
#import "WebContextMenuProxyMac.h"
#import <WebCore/ColorSpace.h>
#import "WebDataListSuggestionsDropdownMac.h"
#import "WebDateTimePickerMac.h"
#import "WebEditCommandProxy.h"
#import "WebKit-Swift.h"
#import "WebPageProxy.h"
#import "WebPopupMenuProxyMac.h"
#import "WebPreferences.h"
#import "WebViewImpl.h"
#import "WindowServerConnection.h"
#import "_WKDownloadInternal.h"
#import "_WKHitTestResultInternal.h"
#import "_WKThumbnailView.h"
#import <WebCore/AlternativeTextUIController.h>
#import <WebCore/BitmapImage.h>
#import <WebCore/ColorMac.h>
#import <WebCore/Cursor.h>
#import <WebCore/DictionaryLookup.h>
#import <WebCore/DragItem.h>
#import <WebCore/FloatRect.h>
#import <WebCore/GraphicsContext.h>
#import <WebCore/Image.h>
#import <WebCore/KeyboardEvent.h>
#import <WebCore/NotImplemented.h>
#import <WebCore/PlatformScreen.h>
#import <WebCore/PromisedAttachmentInfo.h>
#import <WebCore/SharedBuffer.h>
#import <WebCore/TextIndicator.h>
#import <WebCore/TextUndoInsertionMarkupMac.h>
#import <WebCore/ValidationBubble.h>
#import <WebCore/WebCoreCALayerExtras.h>
#import <pal/spi/cocoa/WritingToolsSPI.h>
#import <pal/spi/mac/NSApplicationSPI.h>
#import <wtf/ProcessPrivilege.h>
#import <wtf/RetainPtr.h>
#import <wtf/cocoa/SpanCocoa.h>
#import <wtf/cocoa/TypeCastsCocoa.h>
#import <wtf/text/CString.h>
#import <wtf/text/WTFString.h>

#if ENABLE(WIRELESS_PLAYBACK_TARGET)
#import <WebCore/WebMediaSessionManager.h>
#endif

#if ENABLE(WEB_AUTHN)
#import <WebCore/DigitalCredentialsRequestData.h>
#import <WebCore/DigitalCredentialsResponseData.h>
#import <WebCore/ExceptionData.h>
#endif

#import <pal/cocoa/WritingToolsUISoftLink.h>

namespace WebKit {

using namespace WebCore;

WTF_MAKE_TZONE_ALLOCATED_IMPL(PageClientImpl);

PageClientImpl::PageClientImpl(NSView *view, WKWebView *webView)
    : PageClientImplCocoa(webView)
    , m_view(view)
{
}

PageClientImpl::~PageClientImpl() = default;

void PageClientImpl::setImpl(WebViewImpl& impl)
{
    m_impl = impl;
}

Ref<DrawingAreaProxy> PageClientImpl::createDrawingAreaProxy(WebProcessProxy& webProcessProxy)
{
    return protect(m_impl)->createDrawingAreaProxy(webProcessProxy);
}

void PageClientImpl::setViewNeedsDisplay(const WebCore::Region&)
{
    ASSERT_NOT_REACHED();
}

void PageClientImpl::requestScroll(const FloatPoint& scrollPosition, const IntPoint& scrollOrigin, ScrollIsAnimated, InterruptScrollAnimation)
{
}

NSView *PageClientImpl::activeView() const
{
    if (CheckedPtr impl = m_impl.get()) {
        if (RetainPtr thumbnailView = impl->thumbnailView())
            return thumbnailView.autorelease();
    }
    return m_view.getAutoreleased();
}

NSWindow *PageClientImpl::activeWindow() const
{
    if (CheckedPtr impl = m_impl.get()) {
        if (RetainPtr thumbnailView = impl->thumbnailView())
            return [thumbnailView window];
        if (RetainPtr window = impl->targetWindowForMovePreparation())
            return window.autorelease();
    }
    return [m_view.get() window];
}

#if ENABLE(DOCUMENT_PIP)
WKDocumentPictureInPictureWindowController *PageClientImpl::hostingPiPForSwift() const
{
    if (!m_impl)
        return nil;
    return m_impl->hostingDocumentPictureInPictureWindowController();
}
#endif

CALayer *PageClientImpl::rootLayerForSwift() const
{
    if (!m_impl)
        return nil;
    return m_impl->acceleratedCompositingRootLayer();
}

bool PageClientImpl::windowServerStoppedForSwift() const
{
    // The window server's window modification notifications are a form of occlusion detection, so they
    // should be ignored when the client has disabled it.
    return m_impl && m_impl->windowOcclusionDetectionEnabled() && WindowServerConnection::singleton().applicationWindowModificationsHaveStopped();
}

NSView *PageClientImpl::hitViewAtWindowPointForSwift(NSWindow *window, NSPoint point) const
{
    RetainPtr contentView = [window contentView];
    return [contentView hitTest:[[contentView superview] convertPoint:point fromView:nil]];
}

WKWebView *PageClientImpl::webViewForSwift() const
{
    return webView().autorelease();
}

bool PageClientImpl::isViewVisible(NSView *view, NSWindow *viewWindow) const
{
    auto windowIsOccluded = [&]()->bool {
        return m_impl && m_impl->windowOcclusionDetectionEnabled() && (viewWindow.occlusionState & NSWindowOcclusionStateVisible) != NSWindowOcclusionStateVisible;
    };

    RELEASE_LOG(ActivityState, "PageClientImpl %p isViewVisible(): viewWindow %p, window visible %d, view hidden %d, window occluded %d", this, viewWindow, viewWindow.isVisible, view.isHiddenOrHasHiddenAncestor, windowIsOccluded());

    if (!viewWindow)
        return false;

    if (view.isHiddenOrHasHiddenAncestor)
        return false;

    if (!m_impl || !m_impl->page().configuration().backgroundTextExtractionEnabled()) {
        if (!viewWindow.isVisible)
            return false;

        if (windowIsOccluded())
            return false;
    }

    return true;
}

void PageClientImpl::pageClosed()
{
    if (CheckedPtr impl = m_impl.get())
        impl->pageClosed();
    PageClientImplCocoa::pageClosed();
}

#if ENABLE(DOCUMENT_PIP)
void PageClientImpl::createDocumentPictureInPicturePage(Ref<API::PageConfiguration>&& configuration, CompletionHandler<void(RefPtr<WebPageProxy>&&)>&& completionHandler)
{
    protect(m_impl)->createDocumentPictureInPicturePage(WTF::move(configuration), WTF::move(completionHandler));
}

void PageClientImpl::setDocumentPictureInPictureWindowFrame(const WebCore::FloatRect& windowFrame)
{
    [protect(protect(m_impl)->hostingDocumentPictureInPictureWindowController()) setWindowFrame:windowFrame];
}
#endif

void PageClientImpl::toolTipChanged(const String& oldToolTip, const String& newToolTip)
{
    protect(m_impl)->toolTipChanged(oldToolTip, newToolTip);
}

void PageClientImpl::didCommitLoadForMainFrame(const String&, bool)
{
    resetForCommittedMainFrameLoad();

#if ENABLE(SYSTEM_TEXT_EXTRACTION)
    if (protect(m_impl)->page().preferences().systemTextExtractionEnabled())
        [webView() _addTextExtractionAnnotation];
#endif
}

void PageClientImpl::didFinishLoadingDataForCustomContentProvider(const String& suggestedFilename, std::span<const uint8_t> dataReference)
{
}

void PageClientImpl::didChangeContentSize(const WebCore::IntSize& newSize)
{
    protect(m_impl)->didChangeContentSize(newSize);
}

void PageClientImpl::setCursor(const WebCore::Cursor& cursor)
{
    ASSERT(hasProcessPrivilege(ProcessPrivilege::CanCommunicateWithWindowServer));
    setPlatformCursor(cursor.platformCursor(), cursor.type() == WebCore::Cursor::Type::None);
}

void PageClientImpl::registerEditCommand(Ref<WebEditCommandProxy>&& command, UndoOrRedo undoOrRedo)
{
    protect(m_impl)->registerEditCommand(WTF::move(command), undoOrRedo);
}

void PageClientImpl::registerInsertionUndoGrouping()
{
    registerInsertionUndoGroupingWithUndoManager(retainPtr([m_view.get() undoManager]).get());
}

void PageClientImpl::createPDFHUD(PDFPluginIdentifier identifier, WebCore::FrameIdentifier frameID, const WebCore::IntRect& rect)
{
    protect(m_impl)->createPDFHUD(identifier, frameID, rect);
}

void PageClientImpl::updatePDFHUDLocation(PDFPluginIdentifier identifier, const WebCore::IntRect& rect)
{
    protect(m_impl)->updatePDFHUDLocation(identifier, rect);
}

void PageClientImpl::startDrag(const WebCore::DragItem& item, ShareableBitmap::Handle&& image, const std::optional<WebCore::NodeIdentifier>& nodeID, const std::optional<WebCore::FrameIdentifier>& frameID)
{
    UNUSED_PARAM(nodeID);
    protect(m_impl)->startDrag(item, WTF::move(image), frameID);
}

void PageClientImpl::setPromisedDataForImage(const String& pasteboardName, Ref<FragmentedSharedBuffer>&& imageBuffer, const String& filename, const String& extension, const String& title, const String& url, const String& visibleURL, RefPtr<FragmentedSharedBuffer>&& archiveBuffer, const String& originIdentifier)
{
    Ref image = BitmapImage::create();
    image->setData(WTF::move(imageBuffer), true);
    protect(m_impl)->setPromisedDataForImage(WTF::move(image), filename, extension, title, url, visibleURL, WTF::move(archiveBuffer), pasteboardName, originIdentifier);
}

FloatRect PageClientImpl::convertToDeviceSpace(const FloatRect& rect)
{
    return toDeviceSpace(rect, retainPtr([m_view.get() window]).get());
}

FloatRect PageClientImpl::convertToUserSpace(const FloatRect& rect)
{
    return toUserSpace(rect, retainPtr([m_view.get() window]).get());
}

void PageClientImpl::drawPageBorderForPrinting(WebCore::FloatSize&& size)
{
    [webView() drawPageBorderWithSize:size];
}
    
IntPoint PageClientImpl::screenToRootView(const IntPoint& point)
{
    RetainPtr view = m_view.get();
    NSPoint windowCoord = [retainPtr([view window]) convertPointFromScreen:point];
    return IntPoint([view convertPoint:windowCoord fromView:nil]);
}

IntPoint PageClientImpl::rootViewToScreen(const IntPoint& point)
{
    RetainPtr view = m_view.get();
    return IntPoint([retainPtr([view window]) convertPointToScreen:[view convertPoint:point toView:nil]]);
}

IntRect PageClientImpl::rootViewToScreen(const IntRect& rect)
{
    return convertRootViewRectToScreen(rect);
}

IntRect PageClientImpl::rootViewToWindow(const WebCore::IntRect& rect)
{
    NSRect tempRect = rect;
    tempRect = [m_view.get() convertRect:tempRect toView:nil];
    return enclosingIntRect(tempRect);
}

std::optional<FloatRect> PageClientImpl::windowFrameInDeviceSpace() const
{
    auto result = activeWindowFrame();
    if (!result.engaged)
        return std::nullopt;
    return result.rect;
}

IntPoint PageClientImpl::accessibilityScreenToRootView(const IntPoint& point)
{
    return screenToRootView(point);
}

IntRect PageClientImpl::rootViewToAccessibilityScreen(const IntRect& rect)
{
    return rootViewToScreen(rect);
}

void PageClientImpl::doneWithKeyEvent(const NativeWebKeyboardEvent& event, bool eventWasHandled)
{
    protect(m_impl)->doneWithKeyEvent(RetainPtr { event.nativeEvent() }, eventWasHandled);
}

#if ENABLE(IMAGE_ANALYSIS)

void PageClientImpl::requestTextRecognition(const URL& imageURL, ShareableBitmap::Handle&& imageData, const String& sourceLanguageIdentifier, const String& targetLanguageIdentifier, CompletionHandler<void(TextRecognitionResult&&)>&& completion)
{
    protect(m_impl)->requestTextRecognition(imageURL, WTF::move(imageData), sourceLanguageIdentifier, targetLanguageIdentifier, WTF::move(completion));
}

void PageClientImpl::computeHasVisualSearchResults(const URL& imageURL, ShareableBitmap& imageBitmap, CompletionHandler<void(bool)>&& completion)
{
    protect(m_impl)->computeHasVisualSearchResults(imageURL, imageBitmap, WTF::move(completion));
}

#endif

RefPtr<WebPopupMenuProxy> PageClientImpl::createPopupMenuProxy(WebPageProxy& page)
{
    return WebPopupMenuProxyMac::create(m_view.get().get(), protect(page.popupMenuClient()));
}

#if ENABLE(CONTEXT_MENUS)

Ref<WebContextMenuProxy> PageClientImpl::createContextMenuProxy(WebPageProxy& page, FrameInfoData&& frameInfo, ContextMenuContextData&& context, const UserData& userData)
{
    return WebContextMenuProxyMac::create(m_view.get().get(), page, WTF::move(frameInfo), WTF::move(context), userData);
}

#endif // ENABLE(CONTEXT_MENUS)

RefPtr<WebColorPicker> PageClientImpl::createColorPicker(WebPageProxy& page, const WebCore::Color& initialColor, ColorControlSupportsAlpha supportsAlpha, Vector<WebCore::Color>&& suggestions, std::optional<WebCore::FrameIdentifier> frameID)
{
    return WebColorPickerMac::create(protect(page.colorPickerClient()).ptr(), initialColor, supportsAlpha, WTF::move(suggestions), m_view.get().get(), frameID);
}

RefPtr<WebDataListSuggestionsDropdown> PageClientImpl::createDataListSuggestionsDropdown(WebPageProxy& page)
{
    return WebDataListSuggestionsDropdownMac::create(page, m_view.get().get());
}

RefPtr<WebDateTimePicker> PageClientImpl::createDateTimePicker(WebPageProxy& page)
{
    return WebDateTimePickerMac::create(page, m_view.get().get());
}

Ref<ValidationBubble> PageClientImpl::createValidationBubble(String&& message, const ValidationBubble::Settings& settings)
{
    return ValidationBubble::create(m_view.get().get(), WTF::move(message), settings);
}

void PageClientImpl::showBrowsingWarning(const BrowsingWarning& warning, CompletionHandler<void(Variant<WebKit::ContinueUnsafeLoad, URL>&&)>&& completionHandler)
{
    if (CheckedPtr impl = m_impl)
        return impl->showWarningView(warning, WTF::move(completionHandler));
    completionHandler(ContinueUnsafeLoad::Yes);
}

CALayer* PageClientImpl::textIndicatorInstallationLayer()
{
    return protect(m_impl)->textIndicatorInstallationLayer();
}

void PageClientImpl::accessibilityWebProcessTokenReceived(std::span<const uint8_t> data, pid_t pid)
{
    protect(m_impl)->setAccessibilityWebProcessToken(toNSData(data).get(), pid);
}
    
void PageClientImpl::setRemoteLayerTreeRootNode(RemoteLayerTreeNode* rootNode)
{
    protect(m_impl)->setAcceleratedCompositingRootLayer(rootNode ? protect(rootNode->layer()).get() : nil);
}

CALayer *PageClientImpl::acceleratedCompositingRootLayer() const
{
    return m_impl->acceleratedCompositingRootLayer();
}

CALayer *PageClientImpl::headerBannerLayer() const
{
    return m_impl->headerBannerLayer();
}

CALayer *PageClientImpl::footerBannerLayer() const
{
    return m_impl->footerBannerLayer();
}

RefPtr<ViewSnapshot> PageClientImpl::takeViewSnapshot(std::optional<WebCore::IntRect>&&)
{
    return protect(m_impl)->takeViewSnapshot();
}

RefPtr<ViewSnapshot> PageClientImpl::takeViewSnapshot(std::optional<WebCore::IntRect>&&, ForceSoftwareCapturingViewportSnapshot forceSoftwareCapturing)
{
    return protect(m_impl)->takeViewSnapshot(forceSoftwareCapturing);
}

bool PageClientImpl::showShareSheet(ShareDataWithParsedURL&& shareData, WTF::CompletionHandler<void(bool)>&& completionHandler)
{
    protect(m_impl)->showShareSheet(WTF::move(shareData), WTF::move(completionHandler), webView().get());
    return true;
}

#if ENABLE(WEB_AUTHN)
void PageClientImpl::showDigitalCredentialsChooser(const WebCore::DigitalCredentialsRequestData& requestData, WTF::CompletionHandler<void(std::expected<WebCore::DigitalCredentialsResponseData, WebCore::ExceptionData>&&)>&& completionHandler)
{
    protect(m_impl)->showDigitalCredentialsChooser(requestData, WTF::move(completionHandler), webView().get());
}

void PageClientImpl::dismissDigitalCredentialsChooser(WTF::CompletionHandler<void(bool)>&& completionHandler)
{
    protect(m_impl)->dismissDigitalCredentialsChooser(WTF::move(completionHandler), webView().get());
}
#endif

void PageClientImpl::wheelEventWasNotHandledByWebCore(const NativeWebWheelEvent& event)
{
    if (RefPtr gestureController = m_impl->gestureController())
        gestureController->wheelEventWasNotHandledByWebCore(event);
}

#if ENABLE(MAC_GESTURE_EVENTS)
void PageClientImpl::gestureEventWasNotHandledByWebCore(const NativeWebGestureEvent& event)
{
    m_impl->gestureEventWasNotHandledByWebCore(event);
}
#endif

void PageClientImpl::didPerformDictionaryLookup(const DictionaryPopupInfo& dictionaryPopupInfo)
{
    protect(m_impl)->prepareForDictionaryLookup();
}

void PageClientImpl::showCorrectionPanel(AlternativeTextType type, const FloatRect& boundingBoxOfReplacedString, const String& replacedString, const String& replacementString, const Vector<String>& alternativeReplacementStrings)
{
#if USE(AUTOCORRECTION_PANEL)
    if (!isActiveViewVisible() || !isViewInWindow())
        return;
    m_correctionPanel.show(m_view.get().get(), *protect(m_impl), type, boundingBoxOfReplacedString, replacedString, replacementString, alternativeReplacementStrings);
#endif
}

void PageClientImpl::dismissCorrectionPanel(ReasonForDismissingAlternativeText reason)
{
#if USE(AUTOCORRECTION_PANEL)
    m_correctionPanel.dismiss(reason);
#endif
}

String PageClientImpl::dismissCorrectionPanelSoon(WebCore::ReasonForDismissingAlternativeText reason)
{
#if USE(AUTOCORRECTION_PANEL)
    return m_correctionPanel.dismiss(reason);
#else
    return String();
#endif
}

NODELETE static inline NSCorrectionResponse toCorrectionResponse(AutocorrectionResponse response)
{
    switch (response) {
    case WebCore::AutocorrectionResponse::Reverted:
        return NSCorrectionResponseReverted;
    case WebCore::AutocorrectionResponse::Edited:
        return NSCorrectionResponseEdited;
    case WebCore::AutocorrectionResponse::Accepted:
        return NSCorrectionResponseAccepted;
    }

    ASSERT_NOT_REACHED();
    return NSCorrectionResponseAccepted;
}

void PageClientImpl::recordAutocorrectionResponse(AutocorrectionResponse response, const String& replacedString, const String& replacementString)
{
    CheckedRef impl = *m_impl;
    CorrectionPanel::recordAutocorrectionResponse(impl.get(), impl->spellCheckerDocumentTag(), toCorrectionResponse(response), replacedString, replacementString);
}

void PageClientImpl::intrinsicContentSizeDidChange(const IntSize& intrinsicContentSize)
{
    protect(m_impl)->setIntrinsicContentSize(intrinsicContentSize);
}

bool PageClientImpl::executeSavedCommandBySelector(const String& selectorString)
{
    return protect(m_impl)->executeSavedCommandBySelector(NSSelectorFromString(selectorString.createNSString().get()));
}

void PageClientImpl::showDictationAlternativeUI(const WebCore::FloatRect& boundingBoxOfDictatedText, WebCore::DictationContext dictationContext)
{
    showDictationAlternatives(boundingBoxOfDictatedText, dictationContext);
}

void PageClientImpl::showAlternativesForSwift(WebCore::FloatRect boundingBoxOfDictatedText, WebCore::DictationContext dictationContext)
{
    m_alternativeTextUIController->showAlternatives(m_view.get().get(), boundingBoxOfDictatedText, dictationContext, ^(NSString *acceptedAlternative) {
        protect(m_impl)->handleAcceptedAlternativeText(acceptedAlternative);
    });
}

#if ENABLE(UI_SIDE_COMPOSITING)

PageClientDocumentRectInfo PageClientImpl::documentRectInfo() const
{
    // In unscaled content coordinates. iOS uses the WKContentView's bounds, whose size follows the content size;
    // macOS has no such view, so the content size comes from the scrolling tree.
    if (!m_impl)
        return { { }, 0, false };

    RefPtr scrollingCoordinatorProxy = m_impl->page().scrollingCoordinatorProxy();
    if (!scrollingCoordinatorProxy)
        return { { }, 0, false };

    return { scrollingCoordinatorProxy->totalContentsSize(), scrollingCoordinatorProxy->mainFrameScaleFactor(), true };
}

#endif // ENABLE(UI_SIDE_COMPOSITING)

#if ENABLE(FULLSCREEN_API)

WebFullScreenManagerProxyClient& PageClientImpl::fullScreenManagerProxyClient()
{
    if (m_fullscreenClientForTesting)
        return *m_fullscreenClientForTesting;
    return *this;
}

// WebFullScreenManagerProxyClient

void PageClientImpl::enterFullScreen(FloatSize, CompletionHandler<void(bool)>&& completionHandler)
{
    CheckedRef impl = *m_impl;
    if (RetainPtr fullScreenWindowController = impl->fullScreenWindowController())
        [fullScreenWindowController enterFullScreen:WTF::move(completionHandler)];
    else
        return completionHandler(false);
}

void PageClientImpl::exitFullScreen(CompletionHandler<void()>&& completionHandler)
{
    CheckedRef impl = *m_impl;
    if (RetainPtr fullScreenWindowController = impl->fullScreenWindowController())
        [fullScreenWindowController exitFullScreen:WTF::move(completionHandler)];
    else
        return completionHandler();
}

void PageClientImpl::beganEnterFullScreen(const IntRect& initialFrame, const IntRect& finalFrame, CompletionHandler<void(bool)>&& completionHandler)
{
    CheckedRef impl = *m_impl;
    if (RetainPtr fullScreenWindowController = impl->fullScreenWindowController())
        [fullScreenWindowController beganEnterFullScreenWithInitialFrame:initialFrame finalFrame:finalFrame completionHandler:WTF::move(completionHandler)];
    else
        completionHandler(false);

    impl->updateSupportsArbitraryLayoutModes();
}

void PageClientImpl::beganExitFullScreen(const IntRect& initialFrame, const IntRect& finalFrame, CompletionHandler<void()>&& completionHandler)
{
    CheckedRef impl = *m_impl;
    if (RetainPtr fullScreenWindowController = impl->fullScreenWindowController()) {
        [fullScreenWindowController beganExitFullScreenWithInitialFrame:initialFrame finalFrame:finalFrame completionHandler:WTF::move(completionHandler)];
        impl->updateSupportsArbitraryLayoutModes();
    } else
        return completionHandler();
}

#endif // ENABLE(FULLSCREEN_API)

void PageClientImpl::navigationGestureDidBegin()
{
    protect(m_impl)->dismissContentRelativeChildWindowsWithAnimation(true);

    if (auto webView = this->webView()) {
        if (RefPtr navigationState = NavigationState::fromWebPage(*webView->_page))
            navigationState->navigationGestureDidBegin();
    }
}

void PageClientImpl::navigationGestureWillEnd(bool willNavigate, WebBackForwardListItem& item)
{
    if (auto webView = this->webView()) {
        if (RefPtr navigationState = NavigationState::fromWebPage(*webView->_page))
            navigationState->navigationGestureWillEnd(willNavigate, item);
    }
}

void PageClientImpl::navigationGestureDidEnd(bool willNavigate, WebBackForwardListItem& item)
{
    if (auto webView = this->webView()) {
        if (RefPtr navigationState = NavigationState::fromWebPage(*webView->_page))
            navigationState->navigationGestureDidEnd(willNavigate, item);
    }
}

void PageClientImpl::willRecordNavigationSnapshot(WebBackForwardListItem& item)
{
    if (auto webView = this->webView()) {
        if (RefPtr navigationState = NavigationState::fromWebPage(*webView->_page))
            navigationState->willRecordNavigationSnapshot(item);
    }
}

void PageClientImpl::didRemoveNavigationGestureSnapshot()
{
    if (auto webView = this->webView()) {
        if (RefPtr navigationState = NavigationState::fromWebPage(*webView->_page))
            navigationState->navigationGestureSnapshotWasRemoved();
    }
}

void PageClientImpl::handleControlledElementIDResponse(const String& identifier)
{
    [webView() _handleControlledElementIDResponse:identifier.createNSString().get()];
}

void PageClientImpl::didChangeBackgroundColor()
{
    notImplemented();
}

CGRect PageClientImpl::boundsOfLayerInLayerBackedWindowCoordinates(CALayer *layer) const
{
    RetainPtr<CALayer> windowContentLayer = static_cast<NSView *>([m_view.get() window].contentView).layer;
    ASSERT(windowContentLayer);

    return [windowContentLayer convertRect:layer.bounds fromLayer:layer];
}

NSObject *PageClientImpl::immediateActionAnimationControllerForHitTestResult(RefPtr<API::HitTestResult> hitTestResult, uint64_t type, RefPtr<API::Object> userData)
{
    return protect(m_impl)->immediateActionAnimationControllerForHitTestResult(hitTestResult.get(), type, userData.get());
}

void PageClientImpl::videoControlsManagerDidChange()
{
    PageClientImplCocoa::videoControlsManagerDidChange();
    protect(m_impl)->videoControlsManagerDidChange();
}

void PageClientImpl::showPlatformContextMenu(NSMenu *menu, IntPoint location)
{
    [menu popUpMenuPositioningItem:nil atLocation:location inView:m_view.get().get()];
}

#if ENABLE(WIRELESS_PLAYBACK_TARGET)
WebCore::WebMediaSessionManager& PageClientImpl::mediaSessionManager()
{
    return WebMediaSessionManager::singleton();
}
#endif

void PageClientImpl::refView()
{
    if (RetainPtr view = m_view.get())
        CFRetain((__bridge CFTypeRef)view.get());
}

void PageClientImpl::derefView()
{
    if (RetainPtr view = m_view.get())
        CFRelease((__bridge CFTypeRef)view.get());
}

RetainPtr<NSView> PageClientImpl::inspectorAttachmentView()
{
    return protect(m_impl)->inspectorAttachmentView();
}

void PageClientImpl::pageDidScroll(const WebCore::IntPoint& scrollOffset)
{
    protect(m_impl)->pageDidScroll(scrollOffset);
}

#if ENABLE(HORIZONTAL_BANNER_VIEW_OVERLAYS)
void PageClientImpl::didUpdateTransientZoomStateForScrollPocket(std::optional<TransientZoomState> state)
{
    protect(m_impl)->didUpdateTransientZoomStateForScrollPocket(state);
}
#endif

void PageClientImpl::requestScrollToRect(const WebCore::FloatRect& targetRect, const WebCore::FloatPoint& origin)
{
    // FIXME: Add additional logic to avoid Note Pip.
    protect(m_impl)->scrollToRect(targetRect, origin);
}

bool PageClientImpl::windowIsFrontWindowUnderMouse(const NativeWebMouseEvent& event)
{
    return protect(m_impl)->windowIsFrontWindowUnderMouse(RetainPtr { event.nativeEvent() });
}

std::optional<float> PageClientImpl::computeAutomaticTopObscuredInset()
{
    auto result = automaticTopObscuredInset();
    if (!result.engaged)
        return std::nullopt;
    return result.inset;
}

void PageClientImpl::requestDOMPasteAccess(WebCore::DOMPasteAccessCategory pasteAccessCategory, WebCore::DOMPasteRequiresInteraction requiresInteraction, WebCore::FrameIdentifier frameID, const WebCore::IntRect& elementRect, const String& originIdentifier, CompletionHandler<void(WebCore::DOMPasteAccessResponse)>&& completion)
{
    protect(m_impl)->requestDOMPasteAccess(pasteAccessCategory, requiresInteraction, frameID, elementRect, originIdentifier, WTF::move(completion));
}

#if HAVE(TRANSLATION_UI_SERVICES) && ENABLE(CONTEXT_MENUS)

void PageClientImpl::handleContextMenuTranslation(const TranslationContextMenuInfo& info)
{
    protect(m_impl)->handleContextMenuTranslation(info);
}

#endif // HAVE(TRANSLATION_UI_SERVICES) && ENABLE(CONTEXT_MENUS)

#if ENABLE(DATA_DETECTION)

void PageClientImpl::handleClickForDataDetectionResult(const DataDetectorElementInfo& info, const IntPoint& clickLocation)
{
    protect(m_impl)->handleClickForDataDetectionResult(info, clickLocation);
}

#endif

void PageClientImpl::beginTextRecognitionForVideoInElementFullscreen(ShareableBitmap::Handle&& bitmapHandle, FloatRect bounds)
{
    protect(m_impl)->beginTextRecognitionForVideoInElementFullscreen(WTF::move(bitmapHandle), bounds);
}

void PageClientImpl::showCaptionDisplaySettings(WebCore::HTMLMediaElementIdentifier identifier, const WebCore::ResolvedCaptionDisplaySettingsOptions& options, CompletionHandler<void(std::expected<void, WebCore::ExceptionData>&&)>&& completionHandler)
{
    protect(m_impl)->showCaptionDisplaySettings(identifier, options, WTF::move(completionHandler));
}

void PageClientImpl::positionInformationDidChange(const InteractionInformationAtPosition& info, std::optional<WebCore::FrameIdentifier>)
{
    CheckedPtr impl = m_impl.get();
    if (!impl)
        return;

#if HAVE(APPKIT_GESTURES_SUPPORT)
    impl->positionInformationDidChange(info);
#endif
}

} // namespace WebKit

#endif // PLATFORM(MAC)
