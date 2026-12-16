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

// FIXME: Remove this when AppKit gives Swift a typed way to send these messages. The NSColorPanel
// sender's `color` has no static type, and `accessibilityAttributeValue:` and
// `accessibilitySetOverrideValue:forAttribute:` are deprecated, so they are sent through `AnyObject`.
@objc
protocol LegacyObjCMessages {
    @objc(color)
    func senderColor() -> Any?

    @objc(accessibilityAttributeValue:)
    func legacyAttributeValue(_ attribute: NSAccessibility.Attribute) -> Any?

    @objc(accessibilitySetOverrideValue:forAttribute:)
    func legacySetOverrideValue(_ value: Any?, forAttribute attribute: NSAccessibility.Attribute) -> Bool
}

// FIXME: Remove the field accessors in this file when `SWIFT_PRIVATE_FILEID` can give more than one file a class's private fields.

final class WebViewImplKeyState: NSObject {
    // The queues and the holding tank change only through the methods below, which move the array out of its property,
    // change it and move it back. No access to either property then spans a call, so each is checked statically rather
    // than at run time on every key event.
    private(set) var collectedKeypressCommands: [[WebCore.KeypressCommand]] = []

    var stagedMarkedRange: NSRange?

    var isTextInsertionReplacingSoftSpace = false
    var softSpaceRange = NSRange(location: NSNotFound, length: 0)

    private var interpretKeyEventHoldingTank: [HeldInterpretKeyEvent] = []

    /// A held key event interpretation.
    ///
    /// Wrapping the closure keeps it in its own calling convention in the holding tank, so holding and releasing one
    /// makes no conversion thunk.
    private struct HeldInterpretKeyEvent {
        let interpret: (WebKit.WebViewImpl) -> Void
    }

    var validationMap: [String: [any NSValidatedUserInterfaceItem]] = [:]

    /// Adds an empty queue of keypress commands at the front.
    func pushCollectedKeypressCommandsAtFront() {
        var queues: [[WebCore.KeypressCommand]] = []
        swap(&queues, &collectedKeypressCommands)
        queues.insert([], at: 0)
        swap(&queues, &collectedKeypressCommands)
    }

    /// Adds an empty queue of keypress commands at the back.
    func pushCollectedKeypressCommandsAtBack() {
        var queues: [[WebCore.KeypressCommand]] = []
        swap(&queues, &collectedKeypressCommands)
        queues.append([])
        swap(&queues, &collectedKeypressCommands)
    }

    /// Removes and returns the front queue of keypress commands, which must exist.
    func takeFirstCollectedKeypressCommands() -> [WebCore.KeypressCommand] {
        var queues: [[WebCore.KeypressCommand]] = []
        swap(&queues, &collectedKeypressCommands)
        let commands = queues.removeFirst()
        swap(&queues, &collectedKeypressCommands)
        return commands
    }

    /// Appends `command` to the front queue of keypress commands, which must exist.
    func appendToFirstCollectedKeypressCommands(_ command: WebCore.KeypressCommand) {
        var queues: [[WebCore.KeypressCommand]] = []
        swap(&queues, &collectedKeypressCommands)
        queues[0].append(command)
        swap(&queues, &collectedKeypressCommands)
    }

    /// Holds a key event's interpretation until an earlier key down's input method completion releases it.
    func holdInterpretKeyEvent(_ interpret: @escaping (WebKit.WebViewImpl) -> Void) {
        var tank: [HeldInterpretKeyEvent] = []
        swap(&tank, &interpretKeyEventHoldingTank)
        tank.append(HeldInterpretKeyEvent(interpret: interpret))
        swap(&tank, &interpretKeyEventHoldingTank)
    }

    /// Removes and returns the earliest held key event interpretation, or nil when none is held.
    func takeFirstHeldInterpretKeyEvent() -> ((WebKit.WebViewImpl) -> Void)? {
        if interpretKeyEventHoldingTank.isEmpty {
            return nil
        }
        var tank: [HeldInterpretKeyEvent] = []
        swap(&tank, &interpretKeyEventHoldingTank)
        let entry = tank.removeFirst()
        swap(&tank, &interpretKeyEventHoldingTank)
        return entry.interpret
    }
}

extension WebKit.WebViewImpl {
    // MARK: - The page

    var protectedPage: WebKit.WebPageProxy {
        guard let page = pageForSwift() else {
            preconditionFailure("WebViewImpl's page is a Ref, set in its constructor")
        }
        return page
    }

    var protectedWebView: WKWebView? {
        let webView = protectedWebViewForSwift()
        return webView.get()
    }

    // MARK: - Candidates

    func setLastStringForCandidateRequest(_ string: WTF.String) {
        m_lastStringForCandidateRequest = string
    }

    var lastCandidateRequestSequenceNumber: Int {
        get { m_lastCandidateRequestSequenceNumber }
        set { m_lastCandidateRequestSequenceNumber = newValue }
    }

    var isHandlingAcceptedCandidate: Bool {
        get { m_isHandlingAcceptedCandidate }
        set { m_isHandlingAcceptedCandidate = newValue }
    }

    // MARK: - Key-event state

    var keyState: WebViewImplKeyState {
        if let state = keyStateStorage().get() as? WebViewImplKeyState {
            return state
        }
        let state = WebViewImplKeyState()
        setKeyStateStorage(state)
        return state
    }

    // MARK: - Menus and share sheet

    var isExecutingSavedCommandBySelector: Bool {
        get { m_isExecutingSavedCommandBySelector }
        set { m_isExecutingSavedCommandBySelector = newValue }
    }

    var shareSheet: WKShareSheet? {
        get { _shareSheet.get() }
        set { _shareSheet = .init(newValue) }
    }

    // MARK: - Remote accessibility and image analysis

    var remoteAccessibilityChild: NSAccessibilityRemoteUIElement? {
        get { m_remoteAccessibilityChild.get() }
        set { m_remoteAccessibilityChild = .init(newValue) }
    }

    var remoteAccessibilityChildTokenData: Data? {
        get { m_remoteAccessibilityChildToken.get() }
        set { m_remoteAccessibilityChildToken = .init(newValue) }
    }

    var remoteAccessibilityTokenGeneratedByUIProcess: Data? {
        get { m_remoteAccessibilityTokenGeneratedByUIProcess.get() }
        set { m_remoteAccessibilityTokenGeneratedByUIProcess = .init(newValue) }
    }

    var didUpdateFramesForAccessibility: Bool {
        get { m_didUpdateFramesForAccessibility }
        set { m_didUpdateFramesForAccessibility = newValue }
    }

    var registeredRemoteAccessibilityPIDs: [pid_t] {
        Array(m_registeredRemoteAccessibilityPids)
    }

    #if ENABLE_IMAGE_ANALYSIS
    var imageAnalysisOverlayViewObject: VKCImageAnalysisOverlayView? {
        get { m_imageAnalysisOverlayView.get() }
        set { m_imageAnalysisOverlayView = .init(newValue) }
    }

    var currentImageAnalysisRequestID: UInt32 {
        get { m_currentImageAnalysisRequestID }
        set { m_currentImageAnalysisRequestID = newValue }
    }

    var imageAnalysisInteractionBoundsStorage: WebCore.FloatRect {
        get { m_imageAnalysisInteractionBounds }
        set { m_imageAnalysisInteractionBounds = newValue }
    }
    #endif

    // MARK: - Mouse events and tracking areas

    var primaryTrackingArea: NSTrackingArea? {
        get { m_primaryTrackingArea.get() }
        set { m_primaryTrackingArea = .init(newValue) }
    }

    #if HAVE_NSREFRESHCONTROLLER
    var refreshControllerMask: CAShapeLayer? {
        get { m_refreshControllerMask.get() }
        set { m_refreshControllerMask = .init(newValue) }
    }
    #endif

    #if ENABLE_REVEAL
    var revealItemPresenter: WKRevealItemPresenter? {
        get { m_revealItemPresenter.get() }
        set { m_revealItemPresenter = .init(newValue) }
    }
    #endif

    var lastPressureEventValue: NSEvent? {
        get { m_lastPressureEvent.get() }
        set { m_lastPressureEvent = .init(newValue) }
    }

    var lastMouseDownEvent: NSEvent? {
        get { m_lastMouseDownEvent.get() }
        set {
            assert(
                newValue == nil || newValue?.type == .leftMouseDown || newValue?.type == .rightMouseDown
                    || newValue?.type == .otherMouseDown
            )
            m_lastMouseDownEvent = .init(newValue)
        }
    }

    var cursorOverlapsSelection: Bool {
        get { m_cursorOverlapsSelection }
        set { m_cursorOverlapsSelection = newValue }
    }

    var keyDownEventBeingResent: NSEvent? {
        get { m_keyDownEventBeingResent.get() }
        set { m_keyDownEventBeingResent = .init(newValue) }
    }

    var isInSecureInputState: Bool {
        get { m_inSecureInputState }
        set { m_inSecureInputState = newValue }
    }

    var ignoresMouseMoveEvents: Bool {
        get { m_ignoresMouseMoveEvents }
        set { m_ignoresMouseMoveEvents = newValue }
    }

    var totalHeightOfBanners: CGFloat {
        get { m_totalHeightOfBanners }
        set { m_totalHeightOfBanners = newValue }
    }

    #if HAVE_TOUCH_BAR
    var clientWantsMediaPlaybackControlsView: Bool {
        get { m_clientWantsMediaPlaybackControlsView }
        set { m_clientWantsMediaPlaybackControlsView = newValue }
    }
    #endif

    func storeIgnoresNonWheelEvents(_ value: Bool) {
        m_ignoresNonWheelEvents = value
    }

    func storeIgnoresMouseDraggedEvents(_ value: Bool) {
        m_ignoresMouseDraggedEvents = value
    }

    var lastToolTipTag: NSView.ToolTipTag {
        get { m_lastToolTipTag }
        set { m_lastToolTipTag = newValue }
    }

    func storeAllowsBackForwardNavigationGestures(_ value: Bool) {
        m_allowsBackForwardNavigationGestures = value
    }

    func nextPendingMouseEventIdentifier() -> UInt64 {
        m_lastPendingMouseEventIdentifier += 1
        return m_lastPendingMouseEventIdentifier
    }

    func removeAllPendingMouseEvents() {
        m_pendingMouseEvents.clear()
    }

    @cxx
    @implementation
    func isContentRichlyEditable() -> Bool {
        isContentRichlyEditableField()
    }

    #if HAVE_APPKIT_GESTURES_SUPPORT && HAVE_NSREFRESHCONTROLLER
    @cxx
    @implementation
    func updateRefreshControllerForPanGesture(_ state: NSGestureRecognizer.State, _ eligibility: WebKit.RefreshControllerEligibility) {
        if m_refreshController.get() == nil {
            return
        }

        if eligibility == .Ineligible {
            m_refreshControllerIsTracking = false
            m_canShowRefreshController = false
            m_suppressRefreshControllerUpdates = true
            return
        }

        // Track whether this scroll gesture began at the top of the page. Only allow refresh control activation for
        // gestures that started at top.
        if state == .began {
            m_canShowRefreshController = pageIsScrolledToTopValue()
            m_suppressRefreshControllerUpdates = false
        }

        // Prevent momentum scrolls from triggering the refresh control. Only an active, ongoing scroll should trigger
        // the control.
        switch state {
        case .began, .changed:
            m_refreshControllerIsTracking = true
        case .cancelled, .ended, .failed:
            m_refreshControllerIsTracking = false
        case .possible:
            break
        @unknown default:
            break
        }
    }
    #endif

    func pageIsScrolledToTopValue() -> Bool {
        m_lastPageScrollOffset.y() <= 0
    }

    #if HAVE_NSREFRESHCONTROLLER
    var refreshControllerObject: NSRefreshController? {
        get { m_refreshController.get() }
        set { m_refreshController = .init(newValue) }
    }

    func storeTopScrollStretchForRefreshController(_ value: CGFloat) {
        m_topScrollStretchForRefreshController = value
    }

    var cachedTopScrollStretch: CGFloat {
        get { m_cachedTopScrollStretch }
        set { m_cachedTopScrollStretch = newValue }
    }

    var canShowRefreshController: Bool {
        get { m_canShowRefreshController }
        set { m_canShowRefreshController = newValue }
    }

    var suppressRefreshControllerUpdates: Bool {
        get { m_suppressRefreshControllerUpdates }
        set { m_suppressRefreshControllerUpdates = newValue }
    }

    func storeRefreshControllerIsTracking(_ value: Bool) {
        m_refreshControllerIsTracking = value
    }
    #endif

    // MARK: - Drag and drop

    var promisedImageDragData: WebKit.WebViewImpl.PromisedImageDragData? {
        Optional(fromCxx: m_promisedImageDragData)
    }

    // MARK: - Navigation gestures

    var protectedGestureController: WebKit.ViewGestureController? {
        m_gestureController.get()
    }

    var ensuredGestureController: WebKit.ViewGestureController {
        ensureGestureController()
    }

    func clearGestureController() {
        m_gestureController = .init()
    }

    // MARK: - Editing state

    var needsViewFrameInWindowCoordinates: Bool {
        get { m_needsViewFrameInWindowCoordinates }
        set { m_needsViewFrameInWindowCoordinates = newValue }
    }

    var contentRelativeViewsNeedToBeRepositioned: Bool {
        get { m_contentRelativeViewsNeedToBeRepositioned }
        set { m_contentRelativeViewsNeedToBeRepositioned = newValue }
    }

    var lastEditorStateWasEditableOrRanged: Bool {
        get { m_lastEditorStateWasEditableOrRanged }
        set { m_lastEditorStateWasEditableOrRanged = newValue }
    }

    #if HAVE_REDESIGNED_TEXT_CURSOR
    func textInputNotifications() -> _WKWebViewTextInputNotifications? {
        m_textInputNotifications.get()
    }
    #endif

    func storeAllowsLinkPreview(_ value: Bool) {
        m_allowsLinkPreview = value
    }

    func storeIgnoresAllEvents(_ value: Bool) {
        m_ignoresAllEvents = value
    }

    var focusedElementInputType: WebKit.InputType {
        get { m_focusedElementInputType }
        set { m_focusedElementInputType = newValue }
    }

    #if ENABLE_HORIZONTAL_BANNER_VIEW_OVERLAYS
    var lastPageContentsSize: CGSize {
        get { m_lastPageContentsSize }
        set { m_lastPageContentsSize = newValue }
    }
    #endif

    // MARK: - WKWebView state

    var usesAutomaticContentInsetBackgroundFill: Bool {
        get { m_usesAutomaticContentInsetBackgroundFill }
        set { m_usesAutomaticContentInsetBackgroundFill = newValue }
    }

    #if HAVE_NSVIEW_CORNER_CONFIGURATION
    var lastViewCornerRadii: WebCore.CornerRadii {
        get { m_lastViewCornerRadii }
        set { m_lastViewCornerRadii = newValue }
    }
    #endif

    // MARK: - Layout, layers and scroll pockets

    var layoutStrategy: WKViewLayoutStrategy? {
        get { m_layoutStrategy.get() }
        set { m_layoutStrategy = .init(newValue) }
    }

    var scrollOffsetAdjustment: CGSize {
        get { m_scrollOffsetAdjustment }
        set { m_scrollOffsetAdjustment = newValue }
    }

    var lastScrollViewFrame: NSRect {
        get { m_lastScrollViewFrame }
        set { m_lastScrollViewFrame = newValue }
    }

    var didScheduleWindowAndViewFrameUpdate: Bool {
        get { m_didScheduleWindowAndViewFrameUpdate }
        set { m_didScheduleWindowAndViewFrameUpdate = newValue }
    }

    var windowIsEnteringOrExitingFullScreen: Bool {
        get { m_windowIsEnteringOrExitingFullScreen }
        set { m_windowIsEnteringOrExitingFullScreen = newValue }
    }

    var isRegisteredScrollViewSeparatorTrackingAdapter: Bool {
        get { m_isRegisteredScrollViewSeparatorTrackingAdapter }
        set { m_isRegisteredScrollViewSeparatorTrackingAdapter = newValue }
    }

    #if ENABLE_SCROLL_POCKET_IN_FULLSCREEN
    func storeFullScreenTitlebarOverlayHeight(_ value: CGFloat) {
        m_fullScreenTitlebarOverlayHeight = value
    }
    #endif

    #if ENABLE_FULLSCREEN_API
    var fullScreenWindowControllerValue: WKFullScreenWindowController? {
        get { m_fullScreenWindowController.get() }
        set { m_fullScreenWindowController = .init(newValue) }
    }
    #endif

    #if ENABLE_DOCUMENT_PIP
    var documentPictureInPictureWindowController: WKDocumentPictureInPictureWindowController? {
        get { m_documentPictureInPictureWindowController.get() }
        set { m_documentPictureInPictureWindowController = .init(newValue) }
    }
    #endif

    var lastRequestedLayoutMode: WKLayoutMode {
        get { m_lastRequestedLayoutMode }
        set { m_lastRequestedLayoutMode = newValue }
    }

    var lastRequestedViewScale: CGFloat {
        get { m_lastRequestedViewScale }
        set { m_lastRequestedViewScale = newValue }
    }

    var lastRequestedFixedLayoutSize: CGSize {
        get { m_lastRequestedFixedLayoutSize }
        set { m_lastRequestedFixedLayoutSize = newValue }
    }

    var contentPreparationRect: CGRect {
        get { m_contentPreparationRect }
        set { m_contentPreparationRect = newValue }
    }

    var useContentPreparationRectForVisibleRect: Bool {
        get { m_useContentPreparationRectForVisibleRect }
        set { m_useContentPreparationRectForVisibleRect = newValue }
    }

    func setClipsToVisibleRectValue(_ value: Bool) {
        m_clipsToVisibleRect = value
    }

    var storedIntrinsicContentSize: CGSize {
        get { m_intrinsicContentSize }
        set { m_intrinsicContentSize = newValue }
    }

    var allowsMagnificationValue: Bool {
        get { m_allowsMagnification }
        set { m_allowsMagnification = newValue }
    }

    func lastPageScrollOffset() -> WebCore.IntPoint {
        m_lastPageScrollOffset
    }

    var headerBannerLayerObject: CALayer? {
        get { m_headerBannerLayer.get() }
        set { m_headerBannerLayer = .init(newValue) }
    }

    var footerBannerLayerObject: CALayer? {
        get { m_footerBannerLayer.get() }
        set { m_footerBannerLayer = .init(newValue) }
    }

    var inspectorAttachmentViewObject: NSView? {
        get { m_inspectorAttachmentView.get() }
        set { m_inspectorAttachmentView = .init(newValue) }
    }

    #if ENABLE_CONTENT_INSET_BACKGROUND_FILL
    var topScrollPocketObject: NSScrollPocket? {
        get { m_topScrollPocket.get() }
        set { m_topScrollPocket = .init(newValue) }
    }

    var clientImplicitlyRequestedTopScrollPocket: Bool {
        get { m_clientImplicitlyRequestedTopScrollPocket }
        set { m_clientImplicitlyRequestedTopScrollPocket = newValue }
    }
    #endif

    #if ENABLE_HORIZONTAL_BANNER_VIEW_OVERLAYS
    func setWebContentDistances(_ left: CGFloat, _ right: CGFloat) {
        m_webContentDistanceFromLeftEdge = left
        m_webContentDistanceFromRightEdge = right
    }

    var transientZoomStateForScrollPocket: WebKit.TransientZoomState? {
        get { Optional(fromCxx: m_transientZoomStateForScrollPocket) }
        set {
            if let newValue {
                m_transientZoomStateForScrollPocket = .init(newValue)
            } else {
                m_transientZoomStateForScrollPocket = .init()
            }
        }
    }

    var scrollOffsetBeforeTransientZoom: WebCore.IntPoint? {
        get { Optional(fromCxx: m_scrollOffsetBeforeTransientZoom) }
        set {
            if let newValue {
                m_scrollOffsetBeforeTransientZoom = .init(newValue)
            } else {
                m_scrollOffsetBeforeTransientZoom = .init()
            }
        }
    }

    var pageScaleBeforeTransientZoom: Double? {
        get { Optional(fromCxx: m_pageScaleBeforeTransientZoom) }
        set {
            if let newValue {
                m_pageScaleBeforeTransientZoom = .init(newValue)
            } else {
                m_pageScaleBeforeTransientZoom = .init()
            }
        }
    }
    #endif

    // MARK: - Window and focus

    func storeShouldDeferViewInWindowChanges(_ value: Bool) {
        m_shouldDeferViewInWindowChanges = value
    }

    var viewInWindowChangeWasDeferred: Bool {
        get { m_viewInWindowChangeWasDeferred }
        set { m_viewInWindowChangeWasDeferred = newValue }
    }

    func inBecomeFirstResponderValue() -> Bool {
        m_inBecomeFirstResponder
    }

    func inResignFirstResponderValue() -> Bool {
        m_inResignFirstResponder
    }
}

// Reflection would read main-actor state from any thread: the state is reached only through the main-actor keyState,
// since WebViewImplKeyState itself carries no actor annotation.
extension WebViewImplKeyState: CustomReflectable {
    nonisolated var customMirror: Mirror { Mirror(self, children: [:]) }
}

@_expose(Cxx)
@used
nonisolated func webViewImplInstallRootLayer(_ view: WKWebView?, _ captureView: NSView?) {
    MainActor.assumeIsolated {
        guard let impl = view?._impl() else {
            return
        }
        CATransaction.begin()
        CATransaction.setDisableActions(true)

        let sublayers = [captureView?.layer, impl.rootLayerForSwift().get()].compactMap { $0 }
        impl.layerHostingView().get()?.layer?.sublayers = sublayers

        CATransaction.commit()
    }
}

#endif // WTF_PLATFORM_MAC
