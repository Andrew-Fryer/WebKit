// Copyright (C) 2015-2026 Apple Inc. All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
// 1. Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright
//    notice, this list of conditions and the following disclaimer in the
//    documentation and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS''
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
// THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS
// BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
// THE POSSIBILITY OF SUCH DAMAGE.

// swift-format-ignore-file: AllPublicDeclarationsHaveDocumentation, NoLeadingUnderscores, AlwaysUseLowerCamelCase

#if WTF_PLATFORM_MAC

import AppKit
import WebKit_Internal
internal import WebCore
import wtf

extension WebKit.WebViewImpl {
    #if ENABLE_CONTENT_INSET_BACKGROUND_FILL
    private static let canSetPrefersSolidColorHardPocket = NSScrollPocket.instancesRespond(
        to: NSSelectorFromString("setPrefersSolidColorHardPocket:")
    )
    #endif

    private static func toUserInterfaceLayoutDirection(
        _ direction: NSUserInterfaceLayoutDirection
    ) -> WebCore.UserInterfaceLayoutDirection {
        switch direction {
        case .leftToRight:
            return .LTR
        case .rightToLeft:
            return .RTL
        @unknown default:
            assertionFailure("An unknown user interface layout direction")
            return .LTR
        }
    }

    // MARK: - Frame and window geometry

    @cxx
    @implementation
    func renewGState() {
        suppressContentRelativeChildViews(.TemporarilyRemove)

        // Update the view frame.
        if window() != nil {
            updateWindowAndViewFrames()
        }

        updateContentInsetsIfAutomatic()
    }

    @cxx
    @implementation
    func setFrameAndScrollBy(_ frame: CGRect, _ scrollDelta: CGSize) {
        if scrollDelta != .zero {
            scrollOffsetAdjustment = scrollDelta
        }

        protectedWebView?.frame = frame
    }

    @cxx
    @implementation
    func updateWindowAndViewFrames() {
        if clipsToVisibleRect() {
            updateViewExposedRect()
        }

        let scrollViewFrame = scrollViewFrame()
        if lastScrollViewFrame != scrollViewFrame {
            lastScrollViewFrame = scrollViewFrame
            protectedWebView?.didChangeValue(forKey: "scrollViewFrame")
        }

        updateTitlebarAdjacencyState()

        if didScheduleWindowAndViewFrameUpdate {
            return
        }

        didScheduleWindowAndViewFrameUpdate = true

        dispatchOnMainRunLoopForSwift { [weak webView = protectedWebView] in
            guard let impl = webView?._impl() else {
                return
            }
            impl.didScheduleWindowAndViewFrameUpdate = false

            let view = impl.protectedWebView
            var viewFrameInWindowCoordinates = NSRect.zero
            var accessibilityPosition = NSPoint.zero

            if impl.needsViewFrameInWindowCoordinates, let view {
                viewFrameInWindowCoordinates = view.convert(view.frame, to: nil)
            }

            if !WebCore.isAccessibilityModeOff(WebKit.WebProcessProxy.accessibilityModeForWebContent()),
                let view,
                let position = (view as AnyObject).legacyAttributeValue(.position) as? NSValue
            {
                accessibilityPosition = position.pointValue
            }

            let page = impl.protectedPage
            page.windowAndViewFramesChanged(WebCore.FloatRect(viewFrameInWindowCoordinates), WebCore.FloatPoint(accessibilityPosition))

            #if ENABLE_ACCESSIBILITY_LOCAL_FRAME
            // The view's on-screen position may have just changed for reasons that don't perturb
            // layout or scroll offsets -- a window move, or an ancestor NSScrollView/NSClipView
            // repositioning this view (renewGState) -- so nothing else would otherwise trigger a
            // refresh of the AXFrameGeometry used to compute screen-space AXFrame values (see
            // AccessibilityObject::convertFrameToSpace). Do it explicitly here, since every geometry
            // change that matters for accessibility funnels through this deferred dispatch.
            page.updateAccessibilityFrameGeometry()
            #endif
        }
    }

    @cxx
    @implementation
    func supportsArbitraryLayoutModes() -> Bool {
        #if ENABLE_FULLSCREEN_API
        if fullScreenWindowControllerValue?.isFullScreen() ?? false {
            return false
        }
        #endif

        if !hasMainFrameForSwift() {
            return true
        }

        // If we have a plugin document in the main frame, avoid using custom WKLayoutModes
        // and fall back to the defaults, because there's a good chance that it won't work (e.g. with PDFPlugin).
        return !mainFrameContainsPluginDocumentForSwift()
    }

    @cxx
    @implementation
    func intrinsicDeviceScaleFactor() -> Float {
        if hasTargetWindowForMovePreparationForSwift() {
            return targetWindowBackingScaleFactorForSwift()
        }
        if let window = window() {
            return Float(window.backingScaleFactor)
        }
        return Float(NSScreen.main?.backingScaleFactor ?? 0)
    }

    @cxx
    @implementation
    func setFixedLayoutSize(_ fixedLayoutSize: CGSize) {
        lastRequestedFixedLayoutSize = fixedLayoutSize

        if supportsArbitraryLayoutModes() {
            protectedPage.setFixedLayoutSize(WebCore.expandedIntSize(WebCore.FloatSize(fixedLayoutSize)))
        }
    }

    @cxx
    @implementation
    func isUsingUISideCompositing() -> Bool {
        true
    }

    @cxx
    @implementation
    func canChangeFrameLayout(_ frame: WebKit.WebFrameProxy) -> Bool {
        // PDF documents are already paginated, so we can't change them to add headers and footers.
        !frame.isDisplayingPDFDocument()
    }

    // MARK: - Content insets

    @cxx
    @implementation
    func setAutomaticallyAdjustsContentInsets(_ automaticallyAdjustsContentInsets: Bool) {
        protectedPage.setAutomaticallyAdjustsContentInsets(automaticallyAdjustsContentInsets)
    }

    @cxx
    @implementation
    func automaticallyAdjustsContentInsets() -> Bool {
        protectedPage.automaticallyAdjustsContentInsets()
    }

    @cxx
    @implementation
    func updateContentInsetsIfAutomatic() {
        protectedPage.updateContentInsetsIfAutomatic()
    }

    @cxx
    @implementation
    func obscuredContentInsets() -> WebCore.FloatBoxExtent {
        protectedPage.pendingOrActualObscuredContentInsets()
    }

    @cxx
    @implementation
    func setObscuredContentInsets(_ insets: WebCore.FloatBoxExtent) {
        protectedPage.setObscuredContentInsetsAsync(insets)

        #if HAVE_NSREFRESHCONTROLLER
        updateRefreshControllerFrame()
        #endif

        #if ENABLE_HORIZONTAL_BANNER_VIEW_OVERLAYS
        updateWebContentDistancesFromEdges()
        #endif
    }

    @cxx
    @implementation
    func flushPendingObscuredContentInsetChanges() {
        protectedPage.dispatchSetObscuredContentInsets()
    }

    // MARK: - Exposed rect and auto layout

    @cxx
    @implementation
    func prepareContentInRect(_ rect: CGRect) {
        contentPreparationRect = rect
        useContentPreparationRectForVisibleRect = true

        updateViewExposedRect()
    }

    @cxx
    @implementation
    func updateViewExposedRect() {
        var exposedRect = protectedWebView?.visibleRect ?? .zero

        if useContentPreparationRectForVisibleRect {
            exposedRect = exposedRect.union(contentPreparationRect)
        }

        protectedPage.setViewExposedRect(clipsToVisibleRect() ? .init(WebCore.FloatRect(exposedRect)) : .init())
    }

    @cxx
    @implementation
    func setClipsToVisibleRect(_ clipsToVisibleRect: Bool) {
        setClipsToVisibleRectValue(clipsToVisibleRect)
        updateViewExposedRect()
    }

    @cxx
    @implementation
    func setMinimumSizeForAutoLayout(_ minimumSizeForAutoLayout: CGSize) {
        let expandsToFit = minimumSizeForAutoLayout.width > 0

        let page = protectedPage
        page.setMinimumSizeForAutoLayout(WebCore.IntSize(minimumSizeForAutoLayout))
        page.setMainFrameIsScrollable(!expandsToFit)

        setClipsToVisibleRect(expandsToFit)
    }

    @cxx
    @implementation
    func minimumSizeForAutoLayout() -> CGSize {
        let size = protectedPage.minimumSizeForAutoLayout()
        return CGSize(width: CGFloat(size.width()), height: CGFloat(size.height()))
    }

    @cxx
    @implementation
    func setSizeToContentAutoSizeMaximumSize(_ sizeToContentAutoSizeMaximumSize: CGSize) {
        let expandsToFit = sizeToContentAutoSizeMaximumSize.width > 0 && sizeToContentAutoSizeMaximumSize.height > 0

        protectedPage.setSizeToContentAutoSizeMaximumSize(WebCore.IntSize(sizeToContentAutoSizeMaximumSize))

        setClipsToVisibleRect(expandsToFit)
    }

    @cxx
    @implementation
    func sizeToContentAutoSizeMaximumSize() -> CGSize {
        let size = protectedPage.sizeToContentAutoSizeMaximumSize()
        return CGSize(width: CGFloat(size.width()), height: CGFloat(size.height()))
    }

    @cxx
    @implementation
    func setShouldExpandToViewHeightForAutoLayout(_ shouldExpandToViewHeightForAutoLayout: Bool) {
        protectedPage.setAutoSizingShouldExpandToViewHeight(shouldExpandToViewHeightForAutoLayout)
    }

    @cxx
    @implementation
    func shouldExpandToViewHeightForAutoLayout() -> Bool {
        protectedPage.autoSizingShouldExpandToViewHeight()
    }

    @cxx
    @implementation
    func setIntrinsicContentSize(_ intrinsicContentSize: CGSize) {
        // If the intrinsic content size is less than the minimum layout width, the content flowed to fit,
        // so we can report that that dimension is flexible. If not, we need to report our intrinsic width
        // so that autolayout will know to provide space for us.

        // FIXME: what to do here?
        var intrinsicContentSizeAcknowledgingFlexibleWidth = intrinsicContentSize
        if intrinsicContentSize.width < CGFloat(protectedPage.minimumSizeForAutoLayout().width()) {
            intrinsicContentSizeAcknowledgingFlexibleWidth.width = NSView.noIntrinsicMetric
        }

        storedIntrinsicContentSize = intrinsicContentSizeAcknowledgingFlexibleWidth
        protectedWebView?.invalidateIntrinsicContentSize()
    }

    @cxx
    @implementation
    func intrinsicContentSize() -> CGSize {
        storedIntrinsicContentSize
    }

    // MARK: - View scale and layout modes

    @cxx
    @implementation
    func setViewScale(_ viewScale: CGFloat) {
        lastRequestedViewScale = viewScale

        if !supportsArbitraryLayoutModes() && viewScale != 1 {
            return
        }

        protectedPage.scaleView(viewScale)
        layoutStrategy?.didChangeViewScale()
    }

    @cxx
    @implementation
    func viewScale() -> CGFloat {
        CGFloat(protectedPage.viewScaleFactor())
    }

    @cxx
    @implementation
    func convertFromViewToScreen(_ rectInView: NSRect) -> NSRect {
        guard let view = protectedWebView, let window = window() else {
            return .zero
        }

        let rectInWindow = view.convert(rectInView, to: nil)
        return window.convertToScreen(rectInWindow)
    }

    @cxx
    @implementation
    func layoutMode() -> WKLayoutMode {
        layoutStrategy?.layoutMode ?? WKLayoutMode(0)
    }

    @cxx
    @implementation
    func setLayoutMode(_ layoutMode: WKLayoutMode) {
        lastRequestedLayoutMode = layoutMode

        if !supportsArbitraryLayoutModes() && layoutMode != WKLayoutMode(kWKLayoutModeViewSize) {
            return
        }

        if layoutMode == self.layoutMode() {
            return
        }

        guard let view = protectedWebView else {
            return
        }

        layoutStrategy?.willChangeLayoutStrategy()
        layoutStrategy = WKViewLayoutStrategy.make(webView: view, mode: layoutMode)
    }

    @cxx
    @implementation
    func updateSupportsArbitraryLayoutModes() {
        if !supportsArbitraryLayoutModes() {
            let oldRequestedLayoutMode = lastRequestedLayoutMode
            let oldRequestedViewScale = lastRequestedViewScale
            let oldRequestedFixedLayoutSize = lastRequestedFixedLayoutSize
            setViewScale(1)
            setLayoutMode(WKLayoutMode(kWKLayoutModeViewSize))
            setFixedLayoutSize(.zero)

            // The 'last requested' parameters will have been overwritten by setting them above, but we don't
            // want this to count as a request (only changes from the client count), so reset them.
            lastRequestedLayoutMode = oldRequestedLayoutMode
            lastRequestedViewScale = oldRequestedViewScale
            lastRequestedFixedLayoutSize = oldRequestedFixedLayoutSize
        } else if lastRequestedLayoutMode != layoutMode() {
            setViewScale(lastRequestedViewScale)
            setLayoutMode(lastRequestedLayoutMode)
            setFixedLayoutSize(lastRequestedFixedLayoutSize)
        }
    }

    // MARK: - Layers and views

    private static func bannerHeight(of layer: CALayer?) -> Int32 {
        let height = layer?.frame.size.height ?? 0
        if height.isNaN {
            return 0
        }
        return Int32(min(max(height, CGFloat(Int32.min)), CGFloat(Int32.max)))
    }

    @cxx
    @implementation
    func setHeaderBannerLayer(_ layerPtr: WebKit.RetainPtrCALayer) {
        let layer = layerPtr.get()
        headerBannerLayerObject?.removeFromSuperlayer()

        headerBannerLayerObject = layer

        // If WebPage has not been created yet, WebPageCreationParameters.headerBannerHeight
        // will be used to adjust the page content size.
        let page = protectedPage
        if page.hasRunningProcess() {
            let headerBannerHeight = Self.bannerHeight(of: layer)
            page.setHeaderBannerHeight(headerBannerHeight)
        }
    }

    @cxx
    @implementation
    func setFooterBannerLayer(_ layerPtr: WebKit.RetainPtrCALayer) {
        let layer = layerPtr.get()
        footerBannerLayerObject?.removeFromSuperlayer()

        footerBannerLayerObject = layer

        // If WebPage has not been created yet, WebPageCreationParameters.footerBannerHeight
        // will be used to adjust the page content size.
        let page = protectedPage
        if page.hasRunningProcess() {
            let footerBannerHeight = Self.bannerHeight(of: layer)
            page.setFooterBannerHeight(footerBannerHeight)
        }
    }

    @cxx
    @implementation
    func setInspectorAttachmentView(_ newViewPtr: WebKit.RetainPtrNSView) {
        let newView = newViewPtr.get()
        let oldView = inspectorAttachmentViewObject
        if oldView === newView {
            return
        }

        inspectorAttachmentViewObject = newView

        if let inspector = protectedPage.inspector(), let view = protectedWebView {
            inspector.attachmentViewDidChange(oldView ?? view, newView ?? view)
        }
    }

    @cxx
    @implementation
    func inspectorAttachmentView() -> WebKit.RetainPtrNSView {
        if let attachmentView = inspectorAttachmentViewObject {
            return WebKit.RetainPtrNSView(attachmentView)
        }
        return WebKit.RetainPtrNSView(protectedWebView)
    }

    // MARK: - Back-forward snapshots

    @cxx
    @implementation
    func saveBackForwardSnapshotForItem(_ item: WebKit.WebBackForwardListItem) {
        protectedPage.recordNavigationSnapshot(item)
    }

    // MARK: - Magnification

    @cxx
    @implementation
    func setAllowsMagnification(_ allowsMagnification: Bool) {
        allowsMagnificationValue = allowsMagnification
    }

    @cxx
    @implementation
    func setMagnification(_ magnification: Double, _ centerPoint: CGPoint) {
        dismissContentRelativeChildWindowsWithAnimation(false)
        suppressContentRelativeChildViews(.TemporarilyRemove)

        protectedPage.scalePageInViewCoordinates(magnification, WebCore.roundedIntPoint(WebCore.FloatPoint(centerPoint)))
    }

    @cxx
    @implementation
    func setMagnification(_ magnification: Double) {
        dismissContentRelativeChildWindowsWithAnimation(false)
        suppressContentRelativeChildViews(.TemporarilyRemove)

        let bounds = protectedWebView?.bounds ?? .zero
        let viewCenter = WebCore.FloatPoint(Float(bounds.midX), Float(bounds.midY))
        protectedPage.scalePageInViewCoordinates(magnification, WebCore.roundedIntPoint(viewCenter))
    }

    @cxx
    @implementation
    func magnification() -> Double {
        if let gestureController = protectedGestureController {
            return gestureController.magnification()
        }
        return protectedPage.pageScaleFactor()
    }

    @cxx
    @implementation
    func applyNativeMagnification(
        _ magnification: Float,
        _ phase: WebKit.WebEventPhase,
        _ originInViewCoordinates: WebCore.FloatPoint,
        _ inputSource: WebKit.WebEventInputSource
    ) {
        #if ENABLE_MAC_GESTURE_EVENTS
        if allowsMagnificationValue, let gestureController = protectedGestureController {
            gestureController.handleMagnificationGesture(Double(magnification), phase, originInViewCoordinates, inputSource)
        }
        #endif
    }

    @cxx
    @implementation
    func didRestoreScrollPosition() {
        protectedGestureController?.didRestoreScrollPosition()
    }

    // MARK: - Rubber banding and bounce

    @cxx
    @implementation
    func alwaysBounceVertical() -> Bool {
        protectedPage.alwaysBounceVertical()
    }

    @cxx
    @implementation
    func setAlwaysBounceVertical(_ value: Bool) {
        protectedPage.setAlwaysBounceVertical(value)
    }

    @cxx
    @implementation
    func alwaysBounceHorizontal() -> Bool {
        protectedPage.alwaysBounceHorizontal()
    }

    @cxx
    @implementation
    func setAlwaysBounceHorizontal(_ value: Bool) {
        protectedPage.setAlwaysBounceHorizontal(value)
    }

    // MARK: - Appearance and layout direction

    @cxx
    @implementation
    func userInterfaceLayoutDirection() -> WebCore.UserInterfaceLayoutDirection {
        Self.toUserInterfaceLayoutDirection(protectedWebView?.userInterfaceLayoutDirection ?? .leftToRight)
    }

    @cxx
    @implementation
    func setUserInterfaceLayoutDirection(_ direction: NSUserInterfaceLayoutDirection) {
        protectedPage.setUserInterfaceLayoutDirection(Self.toUserInterfaceLayoutDirection(direction))
    }

    @cxx
    @implementation
    func effectiveAppearanceDidChange() {
        protectedPage.effectiveAppearanceDidChange()

        #if ENABLE_CONTENT_INSET_BACKGROUND_FILL
        updateTopScrollPocketCaptureColor()
        #endif
    }

    @cxx
    @implementation
    func effectiveAppearanceIsDark() -> Bool {
        protectedWebView?.effectiveAppearance.bestMatch(from: [.aqua, .darkAqua]) == .darkAqua
    }

    @cxx
    @implementation
    func effectiveUserInterfaceLevelIsElevated() -> Bool {
        false
    }

    @cxx
    @implementation
    func useFormSemanticContext() -> Bool {
        protectedWebView?._semanticContext == .form
    }

    @cxx
    @implementation
    func semanticContextDidChange() {
        protectedPage.semanticContextDidChange()
    }

    // MARK: - Underlay and extended background colors

    @cxx
    @implementation
    func underlayColor() -> WebKit.RetainPtrNSColor {
        WebCore.cocoaColorOrNil(protectedPage.underlayColor())
    }

    @cxx
    @implementation
    func pageExtendedBackgroundColor() -> WebKit.RetainPtrNSColor {
        WebCore.cocoaColorOrNil(protectedPage.pageExtendedBackgroundColor())
    }

    // MARK: - Scroll pockets

    #if ENABLE_HORIZONTAL_BANNER_VIEW_OVERLAYS
    @cxx
    @implementation
    func didUpdateTransientZoomStateForScrollPocket(_ newState: WebKit.OptionalTransientZoomState) {
        let wasTransient = transientZoomStateForScrollPocket != nil
        let newTransientState = Optional(fromCxx: newState)
        let isTransient = newTransientState != nil

        if isTransient && !wasTransient {
            scrollOffsetBeforeTransientZoom = lastPageScrollOffset()
            pageScaleBeforeTransientZoom = protectedPage.pageScaleFactor()
        } else if !isTransient && wasTransient {
            scrollOffsetBeforeTransientZoom = nil
            pageScaleBeforeTransientZoom = nil
        }

        transientZoomStateForScrollPocket = newTransientState
        updateWebContentDistancesFromEdges()
    }

    @cxx
    @implementation
    func updateWebContentDistancesFromEdges() {
        guard let view = protectedWebView else {
            return
        }

        if !view._shouldAdjustColorExtensionsForHorizontalBannerViewOverlays() {
            return
        }

        let leftInset = CGFloat(obscuredContentInsets().valueAt(.Left))
        let viewWidth = view.bounds.size.width
        var contentsWidth = lastPageContentsSize.width
        var effectiveScrollOffsetX = CGFloat(scrollOffsetBeforeTransientZoom?.x() ?? lastPageScrollOffset().x())

        let page = protectedPage
        // These distances are in view coordinates, but with delegated scaling the web process reports the contents
        // size and scroll offset unscaled, since Frame::frameScaleFactor() is 1 there. Otherwise the page scale is
        // already baked into both.
        if page.delegatesScalingToUIProcess() {
            // The scale those values were reported at. That's the committed one except mid-gesture, where the block
            // below carries the geometry the rest of the way.
            let baselineScale = pageScaleBeforeTransientZoom ?? page.pageScaleFactor()
            contentsWidth = (contentsWidth * baselineScale).rounded(.towardZero)
            effectiveScrollOffsetX = (effectiveScrollOffsetX * baselineScale).rounded(.towardZero)
        }

        var leftDistance = leftInset - effectiveScrollOffsetX
        var rightDistance = viewWidth - leftInset - contentsWidth + effectiveScrollOffsetX

        if let transientState = transientZoomStateForScrollPocket, let baselineScale = pageScaleBeforeTransientZoom {
            if baselineScale > 0 {
                let relativeScale = CGFloat(transientState.scale) / baselineScale
                let leftPivot = CGFloat(transientState.originInVisibleRect.x()) + leftInset
                let rightPivot = viewWidth - leftPivot
                leftDistance = leftPivot + (leftDistance - leftPivot) * relativeScale
                rightDistance = rightPivot + (rightDistance - rightPivot) * relativeScale
            }
        }

        if webContentDistanceFromLeftEdge() == leftDistance && webContentDistanceFromRightEdge() == rightDistance {
            return
        }

        setWebContentDistances(leftDistance, rightDistance)
        #if ENABLE_CONTENT_INSET_BACKGROUND_FILL
        updateScrollPocket()
        view._updateFixedColorExtensionViewFrames()
        #endif
    }
    #endif

    #if ENABLE_CONTENT_INSET_BACKGROUND_FILL
    @cxx
    @implementation
    func setClientImplicitlyRequestedTopScrollPocket() {
        if clientImplicitlyRequestedTopScrollPocket {
            return
        }

        clientImplicitlyRequestedTopScrollPocket = true
        updateScrollPocket()
    }

    @cxx
    @implementation
    func updatePrefersSolidColorHardPocket() {
        if !Self.canSetPrefersSolidColorHardPocket {
            return
        }

        guard let view = protectedWebView else {
            return
        }

        let prefersSolidColorHardPocketDueToScrollLocation = { () -> Bool in
            #if HAVE_LIQUID_GLASS_ADJUSTMENTS
            if WTF.linkedOnOrAfterSDKWithBehavior(.CheckPageLocationDuringHardPocketEligibilityCheck) {
                return pageIsScrolledToTopValue()
            }

            if WTF.linkedOnOrAfterSDKWithBehavior(.IgnorePageLocationDuringHardPocketEligibilityCheck) {
                return false
            }
            #endif
            return pageIsScrolledToTopValue()
        }()

        let prefers =
            view._hasVisibleColorExtensionView(WebCore.BoxSide.Top) || prefersSolidColorHardPocketDueToScrollLocation
            || view._hasReasonsToPreferSolidColorHardPocket()
        topScrollPocketObject?.prefersSolidColorHardPocket = prefers
    }

    #if HAVE_LIQUID_GLASS_ADJUSTMENTS
    @cxx
    @implementation
    func updateAllowsSeparatorForScrollPocket() {
        if !WTF.linkedOnOrAfterSDKWithBehavior(.HideScrollPocketSeparatorAtTopOfPage) {
            return
        }

        guard let view = protectedWebView else {
            return
        }

        let allows = !view._hasVisibleColorExtensionView(WebCore.BoxSide.Top) && !(lastPageScrollOffset().y() <= 0)
        topScrollPocketObject?.allowsSeparator = allows
    }
    #endif

    @cxx
    @implementation
    func updateScrollPocket() {
        if windowIsEnteringOrExitingFullScreen {
            return
        }

        let page = protectedPage
        guard let view = protectedWebView else {
            removeTopScrollPocket(nil)
            return
        }
        let topContentInset = CGFloat(obscuredContentInsets().valueAt(.Top))
        let additionalHeight = CGFloat(page.overflowHeightForTopScrollEdgeEffect())
        let needsTopViewForFullScreenTitlebar =
            view._scrollPocketInFullscreenEnabled() && fullScreenTitlebarOverlayHeight() > 0 && view.enclosingScrollView == nil

        let needsTopView =
            page.preferences().contentInsetBackgroundFillEnabled() && !view._hasReasonsToHideTopScrollPocket()
            && (clientImplicitlyRequestedTopScrollPocket || automaticallyAdjustsContentInsets())
            && (topContentInset > 0 || additionalHeight > 0 || needsTopViewForFullScreenTitlebar)

        if !needsTopView {
            removeTopScrollPocket(view)
            return
        }

        let viewsAboveHolder = viewsAboveScrollPocketForSwift()
        let viewsAbove = viewsAboveHolder.get()
        var captureView: NSView
        var scrollPocket: NSScrollPocket
        if let existing = topScrollPocketObject {
            scrollPocket = existing
            captureView = existing.captureView
        } else {
            view.willChangeValue(forKey: Self.topScrollPocketKey)
            scrollPocket = NSScrollPocket()
            topScrollPocketObject = scrollPocket
            view.didChangeValue(forKey: Self.topScrollPocketKey)
            updateTopScrollPocketStyle()
            scrollPocket.edge = .top
            scrollPocket.layout()
            captureView = scrollPocket.captureView
            layerHostingView().get()?.addSubview(captureView, positioned: .below, relativeTo: nil)
            captureView.layer?.zPosition = CGFloat(-Float.greatestFiniteMagnitude)
            view.addSubview(scrollPocket)
            if let viewsAbove {
                for pocketContainer in viewsAbove.allObjects {
                    scrollPocket.addElementContainer(pocketContainer)
                }
            }
            updateScrollPocketVisibilityWhenScrolledToTopAndNonEditable()
            updatePrefersSolidColorHardPocket()
            #if HAVE_LIQUID_GLASS_ADJUSTMENTS
            updateAllowsSeparatorForScrollPocket()
            #endif
        }

        var bounds = view.bounds
        let attachedInspectorViewPtr = view._horizontallyAttachedInspectorWebView
        if let attachedInspectorView = attachedInspectorViewPtr.get() {
            bounds = bounds.union(attachedInspectorView.convert(attachedInspectorView.bounds, to: view))
        }

        var topInsetFrame = NSRect(
            x: bounds.minX,
            y: bounds.minY - additionalHeight,
            width: bounds.width,
            height: additionalHeight + min(topContentInset, bounds.height)
        )

        #if ENABLE_HORIZONTAL_BANNER_VIEW_OVERLAYS
        if view._shouldAdjustColorExtensionsForHorizontalBannerViewOverlays() {
            let insets = obscuredContentInsets()
            let distanceFromLeftEdge = min(max(webContentDistanceFromLeftEdge(), 0), CGFloat(insets.valueAt(.Left)))
            let distanceFromRightEdge = min(max(webContentDistanceFromRightEdge(), 0), CGFloat(insets.valueAt(.Right)))
            topInsetFrame.origin.x += distanceFromLeftEdge
            topInsetFrame.size.width -= distanceFromLeftEdge + distanceFromRightEdge
        }
        #endif

        if view._usesAutomaticContentInsetBackgroundFill, let viewsAbove {
            for pocketContainer in viewsAbove.allObjects {
                topInsetFrame = topInsetFrame.union(view.convert(pocketContainer.bounds, from: pocketContainer))
            }
        }

        #if ENABLE_SCROLL_POCKET_IN_FULLSCREEN
        if let screen = window()?.screen, needsTopViewForFullScreenTitlebar {
            let pocketInScreen = convertFromViewToScreen(topInsetFrame)
            let revealedBottom = screen.frame.maxY - fullScreenTitlebarOverlayHeight()
            let pocketBottom = pocketInScreen.minY
            if revealedBottom < pocketBottom && fullScreenTitlebarOverlayHeight() > 0 {
                topInsetFrame.size.height += pocketBottom - revealedBottom
            }
        }
        #endif

        topInsetFrame = scrollPocket.frame(forAlignmentRect: topInsetFrame)

        if scrollPocket.frame != topInsetFrame {
            scrollPocket.frame = topInsetFrame
            captureView.frame = topInsetFrame
        }

        updateTopScrollPocketCaptureColor()
    }

    private static let topScrollPocketKey = "_topScrollPocket"

    private func removeTopScrollPocket(_ view: NSView?) {
        guard let scrollPocket = topScrollPocketObject else {
            return
        }
        view?.willChangeValue(forKey: Self.topScrollPocketKey)
        topScrollPocketObject = nil
        view?.didChangeValue(forKey: Self.topScrollPocketKey)
        scrollPocket.captureView.removeFromSuperview()
        scrollPocket.removeFromSuperview()
    }

    @cxx
    @implementation
    func updateTopScrollPocketStyle() {
        guard let scrollPocket = topScrollPocketObject else {
            return
        }
        let usesAutomaticFill = protectedWebView?._usesAutomaticContentInsetBackgroundFill ?? false
        scrollPocket.style = usesAutomaticFill ? .automatic : .hard
    }

    @cxx
    @implementation
    func registerViewAboveScrollPocket(_ containerViewPtr: WebKit.RetainPtrNSView) {
        let containerView = containerViewPtr.get()
        guard let containerView else {
            assertionFailure("A nil container view")
            return
        }

        let viewsAboveHolder = viewsAboveScrollPocketForSwift()
        if viewsAboveHolder.get()?.contains(containerView) ?? false {
            return
        }

        ensureViewsAboveScrollPocketForSwift().get()?.add(containerView)
        topScrollPocketObject?.addElementContainer(containerView)
    }

    @cxx
    @implementation
    func unregisterViewAboveScrollPocket(_ containerViewPtr: WebKit.RetainPtrNSView) {
        let containerView = containerViewPtr.get()
        guard let containerView else {
            assertionFailure("A nil container view")
            return
        }

        let viewsAboveHolder = viewsAboveScrollPocketForSwift()
        guard let viewsAbove = viewsAboveHolder.get(), viewsAbove.contains(containerView) else {
            return
        }

        viewsAbove.remove(containerView)
        topScrollPocketObject?.removeElementContainer(containerView)
    }
    #endif

    #if HAVE_NSREFRESHCONTROLLER
    @cxx
    @implementation
    func topScrollStretchDidChange(_ topScrollStretch: CGFloat) {
        if cachedTopScrollStretch == topScrollStretch {
            return
        }

        cachedTopScrollStretch = topScrollStretch

        if suppressRefreshControllerUpdates && topScrollStretch == 0 {
            suppressRefreshControllerUpdates = false
        }

        if refreshControllerObject != nil {
            updateRefreshControllerFrame()
        }
    }
    #endif
}

#endif // WTF_PLATFORM_MAC
