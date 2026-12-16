// Copyright (C) 2014-2023 Apple Inc. All rights reserved.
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
import WebCore_Private

extension WKWebView {
    fileprivate var impl: WebKit.WebViewImpl {
        guard let impl = WebKit.implForWebView(self) else {
            preconditionFailure("The web view has no WebViewImpl")
        }
        return impl
    }
    fileprivate var page: WebKit.WebPageProxy {
        guard let page = WebKit.implForWebView(self)?.pageForSwift() else {
            preconditionFailure("The web view has no page")
        }
        return page
    }

    #if ENABLE_CONTENT_INSET_BACKGROUND_FILL
    fileprivate var topScrollPocketOrNil: NSScrollPocket? {
        impl.topScrollPocketObject
    }
    #endif

    fileprivate var bannerHeaderLayer: CALayer? {
        impl.headerBannerLayerObject
    }

    fileprivate var bannerFooterLayer: CALayer? {
        impl.footerBannerLayerObject
    }

    fileprivate var warningViewAsNSView: NSView? {
        // FIXME: Remove this cast when a header Swift imports declares _WKWarningView's interface, not only its class name.
        let warningView = impl.accessibilityWarningViewForSwift()
        return warningView.get() as AnyObject? as? NSView
    }

    fileprivate static func clampToInt32(_ value: CGFloat) -> Int32 {
        if value.isNaN {
            return 0
        }
        return Int32(max(CGFloat(Int32.min), min(CGFloat(Int32.max), value)))
    }

    fileprivate static func toAPIScrollbarStyle(_ coreScrollbarStyle: WebKit.OptionalScrollbarOverlayStyle) -> _WKOverlayScrollbarStyle {
        guard let style = Swift.Optional(fromCxx: coreScrollbarStyle) else {
            return .automatic
        }

        switch style {
        case .Dark:
            return .dark
        case .Light:
            return .light
        case .Default:
            return .default
        @unknown default:
            assertionFailure()
            return .automatic
        }
    }

    fileprivate static func toCoreScrollbarStyle(_ scrollbarStyle: _WKOverlayScrollbarStyle) -> WebKit.OptionalScrollbarOverlayStyle {
        switch scrollbarStyle {
        case .dark:
            return WebKit.OptionalScrollbarOverlayStyle(.Dark)
        case .light:
            return WebKit.OptionalScrollbarOverlayStyle(.Light)
        case .default:
            return WebKit.OptionalScrollbarOverlayStyle(.Default)
        case .automatic:
            return WebKit.OptionalScrollbarOverlayStyle()
        @unknown default:
            return WebKit.OptionalScrollbarOverlayStyle()
        }
    }

    fileprivate static func coreBoxExtentsFromEdgeInsets(_ insets: NSEdgeInsets) -> WebCore.FloatBoxExtent {
        WebCore.FloatBoxExtent(Float(insets.top), Float(insets.right), Float(insets.bottom), Float(insets.left))
    }
}

@objc(WKPrivateMac)
@implementation
extension WKWebView {
    var _overrideTopScrollEdgeEffectColor: NSColor? {
        get { _storedOverrideTopScrollEdgeEffectColor() }
        @objc(_setOverrideTopScrollEdgeEffectColor:)
        set {
            #if ENABLE_CONTENT_INSET_BACKGROUND_FILL
            impl.setClientImplicitlyRequestedTopScrollPocket()
            #endif

            let current = _storedOverrideTopScrollEdgeEffectColor()
            if current === newValue || (current?.isEqual(newValue) ?? false) {
                return
            }

            _setStoredOverrideTopScrollEdgeEffectColor(newValue)

            #if ENABLE_CONTENT_INSET_BACKGROUND_FILL
            _doAfterAdjustingColorForTopContentInset(
                fromUIDelegate: WTF.VoidFunction(sendable: { [self] in
                    MainActor.assumeIsolated {
                        _updateTopScrollPocketCaptureColor()
                    }
                })
            )
            #endif
        }
    }

    var _hasActiveVideoForControlsManager: Bool {
        guard let page = WebKit.implForWebView(self)?.pageForSwift() else {
            return false
        }
        return page.hasActiveVideoForControlsManager()
    }

    var _ignoresNonWheelEvents: Bool {
        get { impl.ignoresNonWheelEvents() }
        @objc(_setIgnoresNonWheelEvents:)
        set {
            WebKit.LogChannel.MouseHandling().releaseLog
                .log(
                    "[pageProxyID=\(self.page.identifier().toUInt64())] [WKWebView _setIgnoresNonWheelEvents:\(newValue ? 1 : 0)]"
                )
            impl.setIgnoresNonWheelEvents(newValue)
        }
    }

    var _ignoresMouseMoveEvents: Bool {
        get { impl.ignoresMouseMoveEvents }
        @objc(_setIgnoresMouseMoveEvents:)
        set { impl.ignoresMouseMoveEvents = newValue }
    }

    var _safeBrowsingWarning: NSView? {
        warningViewAsNSView
    }

    var _pinnedState: _WKRectEdge {
        impl.pinnedState()
    }

    var _rubberBandingEnabled: _WKRectEdge {
        get { impl.rubberBandingEnabled() }
        @objc(_setRubberBandingEnabled:)
        set { impl.setRubberBandingEnabled(newValue) }
    }

    var _backgroundColor: NSColor? {
        get { impl.backgroundColor() }
        @objc(_setBackgroundColor:)
        set { impl.setBackgroundColor(newValue) }
    }

    var _underlayColor: NSColor? {
        get {
            let color = impl.underlayColor()
            return color.get()
        }
        @objc(_setUnderlayColor:)
        set { impl.setUnderlayColor(newValue) }
    }

    var _totalHeightOfBanners: CGFloat {
        get { impl.totalHeightOfBanners }
        @objc(_setTotalHeightOfBanners:)
        set { impl.totalHeightOfBanners = newValue }
    }

    var _drawsBackground: Bool {
        get { impl.drawsBackground() }
        @objc(_setDrawsBackground:)
        set { impl.setDrawsBackground(newValue) }
    }

    var _topContentInset: CGFloat {
        get { CGFloat(impl.obscuredContentInsets().valueAt(.Top)) }
        @objc(_setTopContentInset:)
        set { _setTopContentInset(newValue, immediate: false) }
    }

    func _setTopContentInset(_ inset: CGFloat, immediate: Bool) {
        var insets = impl.obscuredContentInsets()
        insets.setTop(Float(inset))
        impl.setObscuredContentInsets(insets)
        if immediate {
            impl.flushPendingObscuredContentInsetChanges()
        }
    }

    var _obscuredContentInsets: NSEdgeInsets {
        let insets = impl.obscuredContentInsets()
        return NSEdgeInsets(
            top: CGFloat(insets.valueAt(.Top)),
            left: CGFloat(insets.valueAt(.Left)),
            bottom: CGFloat(insets.valueAt(.Bottom)),
            right: CGFloat(insets.valueAt(.Right))
        )
    }

    var _overflowHeightForTopScrollEdgeEffect: CGFloat {
        get { CGFloat(page.overflowHeightForTopScrollEdgeEffect()) }
        @objc(_setOverflowHeightForTopScrollEdgeEffect:)
        set {
            #if ENABLE_CONTENT_INSET_BACKGROUND_FILL
            impl.setClientImplicitlyRequestedTopScrollPocket()
            #endif

            if CGFloat(page.overflowHeightForTopScrollEdgeEffect()) == newValue {
                return
            }

            page.setOverflowHeightForTopScrollEdgeEffect(newValue)

            #if ENABLE_CONTENT_INSET_BACKGROUND_FILL
            impl.updateScrollPocket()
            #endif

            let horizontallyAttachedInspectorWebView = _horizontallyAttachedInspectorWebView
            if let attachedInspectorWebView = horizontallyAttachedInspectorWebView.get() {
                attachedInspectorWebView._overflowHeightForTopScrollEdgeEffect = newValue
            }
        }
    }

    #if ENABLE_CONTENT_INSET_BACKGROUND_FILL
    var _topScrollPocket: NSScrollPocket? {
        topScrollPocketOrNil
    }

    var _prefersSolidColorHardScrollPocket: Bool {
        get { _preferSolidColorHardPocketRequestedByClient() }
        @objc(_setPrefersSolidColorHardScrollPocket:)
        set {
            if newValue {
                _addReason(toPreferSolidColorHardPocket: .RequestedByClient)
            } else {
                _removeReason(toPreferSolidColorHardPocket: .RequestedByClient)
            }
        }
    }
    #endif

    var _usesAutomaticContentInsetBackgroundFill: Bool {
        get {
            guard let impl = WebKit.implForWebView(self) else {
                return false
            }
            return impl.usesAutomaticContentInsetBackgroundFill
        }
        @objc(_setUsesAutomaticContentInsetBackgroundFill:)
        set {
            #if ENABLE_CONTENT_INSET_BACKGROUND_FILL
            impl.setClientImplicitlyRequestedTopScrollPocket()
            #endif

            if impl.usesAutomaticContentInsetBackgroundFill == newValue {
                return
            }

            impl.usesAutomaticContentInsetBackgroundFill = newValue

            #if ENABLE_CONTENT_INSET_BACKGROUND_FILL
            impl.updateTopScrollPocketStyle()
            impl.updateScrollPocketVisibilityWhenScrolledToTopAndNonEditable()
            impl.updateTopScrollPocketCaptureColor()
            #endif
        }
    }

    var _automaticallyAdjustsContentInsets: Bool {
        get { impl.automaticallyAdjustsContentInsets() }
        @objc(_setAutomaticallyAdjustsContentInsets:)
        set { impl.setAutomaticallyAdjustsContentInsets(newValue) }
    }

    var _windowOcclusionDetectionEnabled: Bool {
        get { impl.windowOcclusionDetectionEnabled() }
        @objc(_setWindowOcclusionDetectionEnabled:)
        set { impl.setWindowOcclusionDetectionEnabled(newValue) }
    }

    var _spellCheckerDocumentTag: Int {
        Int(impl.spellCheckerDocumentTag())
    }

    var _shouldExpandContentToViewHeightForAutoLayout: Bool {
        get { impl.shouldExpandToViewHeightForAutoLayout() }
        @objc(_setShouldExpandContentToViewHeightForAutoLayout:)
        set { impl.setShouldExpandToViewHeightForAutoLayout(newValue) }
    }

    var _minimumLayoutWidth: CGFloat {
        get { CGFloat(page.minimumSizeForAutoLayout().width()) }
        @objc(_setMinimumLayoutWidth:)
        set {
            let expandsToFit = newValue > 0

            page.setMinimumSizeForAutoLayout(WebCore.IntSize(Self.clampToInt32(newValue), 0))
            page.setMainFrameIsScrollable(!expandsToFit)

            impl.setClipsToVisibleRect(expandsToFit)
        }
    }

    var _sizeToContentAutoSizeMaximumSize: CGSize {
        get {
            let size = page.sizeToContentAutoSizeMaximumSize()
            return CGSize(width: CGFloat(size.width()), height: CGFloat(size.height()))
        }
        @objc(_setSizeToContentAutoSizeMaximumSize:)
        set {
            let expandsToFit = newValue.width > 0 && newValue.height > 0

            page.setSizeToContentAutoSizeMaximumSize(WebCore.IntSize(Self.clampToInt32(newValue.width), Self.clampToInt32(newValue.height)))

            impl.setClipsToVisibleRect(expandsToFit)
        }
    }

    var _clipsToVisibleRect: Bool {
        get { impl.clipsToVisibleRect() }
        @objc(_setClipsToVisibleRect:)
        set { impl.setClipsToVisibleRect(newValue) }
    }

    var _alwaysShowsHorizontalScroller: Bool {
        get { page.alwaysShowsHorizontalScroller() }
        @objc(_setAlwaysShowsHorizontalScroller:)
        set { page.setAlwaysShowsHorizontalScroller(newValue) }
    }

    var _alwaysShowsVerticalScroller: Bool {
        get { page.alwaysShowsVerticalScroller() }
        @objc(_setAlwaysShowsVerticalScroller:)
        set { page.setAlwaysShowsVerticalScroller(newValue) }
    }

    var _overlayScrollbarStyle: _WKOverlayScrollbarStyle {
        get { Self.toAPIScrollbarStyle(impl.overlayScrollbarStyle()) }
        @objc(_setOverlayScrollbarStyle:)
        set { impl.setOverlayScrollbarStyle(Self.toCoreScrollbarStyle(newValue)) }
    }

    var _inspectorAttachmentView: NSView? {
        get {
            let view = impl.inspectorAttachmentView()
            return view.get()
        }
        @objc(_setInspectorAttachmentView:)
        set { impl.setInspectorAttachmentView(WebKit.RetainPtrNSView(newValue)) }
    }

    var _headerBannerLayer: CALayer? {
        get { bannerHeaderLayer }
        @objc(_setHeaderBannerLayer:)
        set {
            newValue?.contentsScale = CGFloat(page.pageScaleFactor())
            impl.setHeaderBannerLayer(WebKit.RetainPtrCALayer(newValue))
        }
    }

    var _footerBannerLayer: CALayer? {
        get { bannerFooterLayer }
        @objc(_setFooterBannerLayer:)
        set {
            newValue?.contentsScale = CGFloat(page.pageScaleFactor())
            impl.setFooterBannerLayer(WebKit.RetainPtrCALayer(newValue))
        }
    }

    var _thumbnailView: _WKThumbnailView? {
        get {
            let thumbnailView = WebKit.implForWebView(self)?.thumbnailView()
            return thumbnailView?.get()
        }
        @objc(_setThumbnailView:)
        set { impl.setThumbnailView(newValue) }
    }

    var _ignoresAllEvents: Bool {
        get { impl.ignoresAllEvents() }
        @objc(_setIgnoresAllEvents:)
        set {
            WebKit.LogChannel.MouseHandling().releaseLog
                .log(
                    "[pageProxyID=\(self.page.identifier().toUInt64())] [WKWebView _setIgnoresAllEvents:\(newValue ? 1 : 0)]"
                )
            impl.setIgnoresAllEvents(newValue)
        }
    }

    var _usePlatformFindUI: Bool {
        get { _storedUsePlatformFindUI() }
        @objc(_setUsePlatformFindUI:)
        set {
            _setStoredUsePlatformFindUI(newValue)
            _clearTextFinderClient()
        }
    }

    func _setShouldSuppressFirstResponderChanges(_ shouldSuppress: Bool) {
        impl.setShouldSuppressFirstResponderChanges(shouldSuppress)
    }

    func _canChangeFrameLayout(_ frameHandle: _WKFrameHandle?) -> Bool {
        guard let frameHandle else {
            preconditionFailure("The frame handle is nil")
        }
        guard let webFrameProxy = webFrameProxyForFrameHandle(frameHandle) else {
            return false
        }
        return impl.canChangeFrameLayout(webFrameProxy)
    }

    @objc(_tryToSwipeWithEvent:ignoringPinnedState:)
    func _tryToSwipe(with event: NSEvent?, ignoringPinnedState: Bool) -> Bool {
        impl.tryToSwipeWithEvent(event, ignoringPinnedState)
    }

    func _dismissContentRelativeChildWindows() {
        impl.dismissContentRelativeChildWindowsFromViewOnly()
    }

    func _setFrame(_ rect: NSRect, andScrollBy offset: NSSize) {
        impl.setFrameAndScrollBy(rect, offset)
    }

    func _gestureEventWasNotHandled(byWebCore event: NSEvent?) {
        impl.gestureEventWasNotHandledByWebCoreFromViewOnly(event)
    }

    @objc(_magnificationGestureEventWasNotHandledByWebCoreWithPhase:magnification:locationInWindow:)
    func _magnificationGestureEventWasNotHandledByWebCore(with phase: NSEvent.Phase, magnification: CGFloat, locationInWindow: NSPoint) {
        impl.magnificationGestureEventWasNotHandledByWebCoreFromViewOnly(phase, magnification, locationInWindow)
    }

    var minimumMagnification: CGFloat {
        CGFloat(page.minPageZoomFactor())
    }

    func _disableFrameSizeUpdates() {
        // Frame size updates are no longer deferred. This remains for clients that still call it.
    }

    func _enableFrameSizeUpdates() {
        // Frame size updates are no longer deferred. This remains for clients that still call it.
    }

    func _beginDeferringViewInWindowChanges() {
        impl.beginDeferringViewInWindowChanges()
    }

    func _endDeferringViewInWindowChanges() {
        impl.endDeferringViewInWindowChanges()
    }

    func _endDeferringViewInWindowChangesSync() {
        impl.endDeferringViewInWindowChangesSync()
    }

    func _setCustomSwipeViews(_ customSwipeViews: [Any]?) {
        impl.setCustomSwipeViews(customSwipeViews)
    }

    func _setCustomSwipeViewsTopContentInset(_ topContentInset: Float) {
        var insets = impl.customSwipeViewsObscuredContentInsets()
        insets.setTop(topContentInset)
        impl.setCustomSwipeViewsObscuredContentInsets(insets)
    }

    func _setCustomSwipeViewsObscuredContentInsets(_ insets: NSEdgeInsets) {
        impl.setCustomSwipeViewsObscuredContentInsets(Self.coreBoxExtentsFromEdgeInsets(insets))
    }

    func _setDidMoveSwipeSnapshotCallback(_ callback: ((CGRect) -> Void)?) {
        impl.setDidMoveSwipeSnapshotCallbackForSwift(callback)
    }

    func _fullScreenPlaceholderView() -> NSView? {
        impl.fullScreenPlaceholderView()
    }

    func _fullScreenWindow() -> NSWindow? {
        impl.fullScreenWindow()
    }

    @objc(_immediateActionAnimationControllerForHitTestResult:withType:userData:)
    func _immediateActionAnimationController(
        for hitTestResult: _WKHitTestResult?,
        with type: _WKImmediateActionType,
        userData: (any NSSecureCoding)?
    ) -> Any? {
        nil
    }

    @objc(_printOperationWithPrintInfo:forFrame:)
    func _printOperation(with printInfo: NSPrintInfo?, forFrame frameHandle: _WKFrameHandle?) -> NSPrintOperation? {
        guard let frameHandle else {
            preconditionFailure("The frame handle is nil")
        }
        guard let webFrameProxy = webFrameProxyForFrameHandle(frameHandle) else {
            return nil
        }
        let printOperation = impl.printOperationWithPrintInfo(printInfo, webFrameProxy)
        return printOperation.get()
    }

    var _wantsMediaPlaybackControlsView: Bool {
        get {
            #if HAVE_TOUCH_BAR
            return impl.clientWantsMediaPlaybackControlsView
            #else
            return false
            #endif
        }
        @objc(_setWantsMediaPlaybackControlsView:)
        set {
            #if HAVE_TOUCH_BAR
            impl.clientWantsMediaPlaybackControlsView = newValue
            #endif
        }
    }

    var _mediaPlaybackControlsView: Any? {
        #if HAVE_TOUCH_BAR
        return impl.clientWantsMediaPlaybackControlsView ? impl.mediaPlaybackControlsView() as NSView? : nil
        #else
        return nil
        #endif
    }

    func _addMediaPlaybackControlsView(_ mediaPlaybackControlsView: Any?) {
        // This method is for subclasses to override.
    }

    func _removeMediaPlaybackControlsView() {
        // This method is for subclasses to override.
    }

    @objc(_prepareForMoveToWindow:completionHandler:)
    func _prepareForMove(to targetWindow: NSWindow?, completionHandler: (@Sendable () -> Void)?) {
        impl.prepareForMoveToWindow(
            targetWindow,
            consuming: WTF.VoidFunction {
                guard let completionHandler else {
                    preconditionFailure("The completion handler is nil")
                }
                completionHandler()
            }
        )
    }

    func _simulateMouseMove(_ event: NSEvent?) {
        impl.mouseMoved(WebKit.RetainPtrNSEvent(event), .Default)
    }

    func _simulateMouseEnter(_ event: NSEvent?) {
        impl.mouseEntered(WebKit.RetainPtrNSEvent(event))
    }

    func _simulateMouseExit(_ event: NSEvent?) {
        impl.mouseExited(WebKit.RetainPtrNSEvent(event))
    }

    func _setFont(_ font: NSFont?, sender: Any?) {
        impl.setFontForWebView(font, sender)
    }

    func _showWritingTools() {
        #if ENABLE_WRITING_TOOLS
        impl.showWritingTools()
        #endif
    }

    func _isSmartListsEnabled() -> Bool {
        impl.isSmartListsEnabled()
    }

    func _setSmartListsEnabled(_ flag: Bool) {
        impl.setSmartListsEnabled(flag)
    }

    func _toggleSmartLists(_ sender: Any?) {
        impl.toggleSmartLists()
    }

    func _storePrivateClickMeasurement(withSourceID sourceID: UInt8, destinationURL: URL?, reportEndpoint: URL?) {
        let measurement = WebCore.PrivateClickMeasurement(
            WebCore.PrivateClickMeasurement.SourceID(sourceID),
            WebCore.PCM.SourceSite(WTF.URL(reportEndpoint as NSURL?)),
            WebCore.PCM.AttributionDestinationSite(WTF.URL(destinationURL as NSURL?)),
            WTF.applicationBundleIdentifier(),
            WTF.WallTime.now(),
            .No
        )
        page.setPrivateClickMeasurementImmediately(consuming: measurement)
    }

    func _storeSimulatedPrivateClickMeasurementConversion(
        withPriority priority: UInt8,
        triggerData: UInt8,
        sourceURL: URL?,
        destinationURL: URL?
    ) {
        page.simulatePrivateClickMeasurementConversion(
            Int32(priority),
            Int32(triggerData),
            WTF.URL(sourceURL as NSURL?),
            WTF.URL(destinationURL as NSURL?)
        )
    }
}

#endif // WTF_PLATFORM_MAC
