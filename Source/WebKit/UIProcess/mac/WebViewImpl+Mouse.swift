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
    private static func eventTypeNameForLog(_ type: NSEvent.EventType?) -> String {
        guard let type else { return "Other" }
        return switch type {
        case .leftMouseDown: "NSEventTypeLeftMouseDown"
        case .leftMouseUp: "NSEventTypeLeftMouseUp"
        case .rightMouseDown: "NSEventTypeRightMouseDown"
        case .rightMouseUp: "NSEventTypeRightMouseUp"
        case .mouseMoved: "NSEventTypeMouseMoved"
        case .leftMouseDragged: "NSEventTypeLeftMouseDragged"
        case .rightMouseDragged: "NSEventTypeRightMouseDragged"
        case .mouseEntered: "NSEventTypeMouseEntered"
        case .mouseExited: "NSEventTypeMouseExited"
        case .keyDown: "NSEventTypeKeyDown"
        case .keyUp: "NSEventTypeKeyUp"
        case .scrollWheel: "NSEventTypeScrollWheel"
        case .otherMouseDown: "NSEventTypeOtherMouseDown"
        case .otherMouseUp: "NSEventTypeOtherMouseUp"
        case .otherMouseDragged: "NSEventTypeOtherMouseDragged"
        default: "Other"
        }
    }

    // MARK: - First responder

    func acceptsFirstResponder() -> Bool {
        true
    }

    // MARK: - First mouse

    func acceptsFirstMouse(_ event: NSEvent?) -> Bool {
        if !mightBeginDragWhileInactive() && !mightBeginScrollWhileInactive() {
            return false
        }

        // There's a chance that responding to this event will run a nested event loop, and fetching a new event might
        // release the old one. Retaining and then autoreleasing the current event prevents that from causing a
        // problem inside WebKit or AppKit code.
        WebKit.WebViewImpl.autoreleaseEventForSwift(WebKit.RetainPtrNSEvent(event))

        guard let view = protectedWebView, view.hitTest(event?.locationInWindow ?? .zero) != nil else {
            return false
        }

        let previousEvent = exchange(&lastMouseDownEvent, with: event)
        defer { lastMouseDownEvent = previousEvent }
        let mouseEvent = WebKit.WebMouseEvent.create(
            consuming:
                WebKit.WebEventFactory.createWebMouseEvent(event, lastPressureEventValue, view, .Default, .Yes)
        )
        return protectedPage.acceptsFirstMouse(Int32(truncatingIfNeeded: event?.eventNumber ?? 0), consuming: mouseEvent)
    }

    func shouldDelayWindowOrderingForEvent(_ event: NSEvent) -> Bool {
        if !mightBeginDragWhileInactive() {
            return false
        }

        // There's a chance that responding to this event will run a nested event loop, and fetching a new event might
        // release the old one. Retaining and then autoreleasing the current event prevents that from causing a
        // problem inside WebKit or AppKit code.
        WebKit.WebViewImpl.autoreleaseEventForSwift(WebKit.RetainPtrNSEvent(event))

        guard let view = protectedWebView, view.hitTest(event.locationInWindow) != nil else {
            return false
        }

        let page = protectedPage
        if !page.legacyMainFrameProcess().isResponsive() {
            return false
        }

        if editorStateHasPostLayoutData() {
            let locationInView = view.convert(event.locationInWindow, from: nil)
            if !page.selectionBoundingRectInRootViewCoordinates()
                .contains(
                    WebCore.FloatPoint(WebCore.roundedIntPoint(WebCore.FloatPoint(locationInView)))
                )
            {
                return false
            }
        }

        let previousEvent = exchange(&lastMouseDownEvent, with: event)
        defer { lastMouseDownEvent = previousEvent }
        let mouseEvent = WebKit.WebMouseEvent.create(
            consuming:
                WebKit.WebEventFactory.createWebMouseEvent(event, lastPressureEventValue, view, .Default, .Yes)
        )
        return page.shouldDelayWindowOrderingForEvent(consuming: mouseEvent)
    }

    func windowResizeMouseLocationIsInVisibleScrollerThumb(_ point: CGPoint) -> Bool {
        guard let view = protectedWebView else {
            return false
        }
        let localPoint = view.convert(NSPoint(x: point.x, y: point.y), from: nil)
        let thumbRect = protectedPage.visibleScrollerThumbRect()
        return NSMouseInRect(localPoint, NSRect(thumbRect), view.isFlipped)
    }

    // MARK: - Modifier-flag changes

    @cxx
    @implementation
    func scheduleMouseDidMoveOverElementForModifierFlagsChange(_ event: WebKit.RetainPtrNSEvent) {
        guard let flagsChangedEvent = event.get(), let view = protectedWebView else {
            return
        }
        guard
            let fakeEvent = NSEvent.mouseEvent(
                with: .mouseMoved,
                location: flagsChangedEvent.window?.mouseLocationOutsideOfEventStream ?? .zero,
                modifierFlags: flagsChangedEvent.modifierFlags,
                timestamp: flagsChangedEvent.timestamp,
                windowNumber: flagsChangedEvent.windowNumber,
                context: nil,
                eventNumber: 0,
                clickCount: 0,
                pressure: 0
            )
        else {
            return
        }
        let webEvent = WebKit.NativeWebMouseEvent.create(fakeEvent, lastPressureEventValue, view, .Default, .Yes)
        protectedPage.dispatchMouseDidMoveOverElementForModifierFlagsChange(consuming: webEvent)
    }

    // MARK: - Immediate actions

    @cxx
    @implementation
    func prepareForImmediateActionAnimation() {
        protectedWebView?._web_prepareForImmediateActionAnimation()
    }

    @cxx
    @implementation
    func cancelImmediateActionAnimation() {
        protectedWebView?._web_cancelImmediateActionAnimation()
    }

    @cxx
    @implementation
    func completeImmediateActionAnimation() {
        protectedWebView?._web_completeImmediateActionAnimation()
    }

    // MARK: - Pressure, quick look, ignoring events

    func pressureChangeWithEvent(_ event: NSEvent) {
        if event === lastPressureEventValue {
            return
        }

        if ignoresNonWheelEvents() {
            return
        }

        if event.phase != .changed && event.phase != .began && event.phase != .ended {
            return
        }

        guard let view = protectedWebView else {
            return
        }
        let webEvent = WebKit.NativeWebMouseEvent.create(event, lastPressureEventValue, view, .Default, .Yes)
        protectedPage.handleMouseEvent(consuming: webEvent)

        lastPressureEventValue = event
    }

    @cxx
    @implementation
    func updateCursorOverlapsSelectionAndNotifyIfNeeded() {
        guard hasInputContextForSelectionUpdates() else {
            return
        }

        var overlaps = false
        if let view = protectedWebView, let window = window() {
            let locationInView = view.convert(window.mouseLocationOutsideOfEventStream, from: nil)
            overlaps = protectedPage.selectionBoundingRectInRootViewCoordinates()
                .contains(
                    WebCore.FloatPoint(locationInView)
                )
        }

        if exchange(&cursorOverlapsSelection, with: overlaps) == overlaps {
            return
        }

        if overlaps {
            return
        }

        dismissCampoControllerIfVisibleForSwift()
    }

    func quickLookWithEvent(_ event: NSEvent) {
        if ignoresNonWheelEvents() {
            return
        }

        guard let view = protectedWebView else {
            return
        }
        if hasImmediateActionGestureRecognizer() {
            view._web_superQuickLook(with: event)
            return
        }

        let locationInViewCoordinates = view.convert(event.locationInWindow, from: nil)
        protectedPage.performDictionaryLookupAtLocation(WebCore.FloatPoint(locationInViewCoordinates))
    }

    @cxx
    @implementation
    func setIgnoresNonWheelEvents(_ ignoresNonWheelEvents: Bool) {
        WebKit.LogChannel.MouseHandling().releaseLog
            .log(
                "[pageProxyID=\(self.protectedPage.identifier().toUInt64())] WebViewImpl::setIgnoresNonWheelEvents:\(ignoresNonWheelEvents ? 1 : 0)"
            )

        if self.ignoresNonWheelEvents() == ignoresNonWheelEvents {
            return
        }

        storeIgnoresNonWheelEvents(ignoresNonWheelEvents)
        protectedPage.setShouldDispatchFakeMouseMoveEvents(!ignoresNonWheelEvents)

        guard let view = protectedWebView else {
            return
        }
        let immediateActionRecognizerPtr = immediateActionGestureRecognizer()
        let immediateActionRecognizer = immediateActionRecognizerPtr.get()
        if ignoresNonWheelEvents {
            if let immediateActionRecognizer {
                view.removeGestureRecognizer(immediateActionRecognizer)
            }
        } else if let immediateActionRecognizer {
            if allowsLinkPreview() {
                view.addGestureRecognizer(immediateActionRecognizer)
            }
        }
    }

    func setIgnoresMouseDraggedEvents(_ ignoresMouseDraggedEvents: Bool) {
        storeIgnoresMouseDraggedEvents(ignoresMouseDraggedEvents)
    }

    // MARK: - Tracking areas

    func updatePrimaryTrackingAreaOptions(_ options: NSTrackingArea.Options) {
        guard let view = protectedWebView else {
            return
        }
        let trackingArea = NSTrackingArea(
            rect: view.frame,
            options: options,
            owner: mouseTrackingObserver().get(),
            userInfo: nil
        )
        if let previous = primaryTrackingArea {
            view.removeTrackingArea(previous)
        }
        primaryTrackingArea = trackingArea
        view.addTrackingArea(trackingArea)
    }

    // MARK: - Tool tips

    // WebViewImpl.mm's TRACKING_RECT_TAG.
    private static let trackingRectTag: NSView.TrackingRectTag = 0xBADFACE

    func removeTrackingRect(_ tag: NSView.TrackingRectTag) {
        if tag == 0 {
            return
        }

        if tag == Self.trackingRectTag {
            clearTrackingRectOwnerForSwift()
            return
        }

        if tag == lastToolTipTag {
            protectedWebView?._web_superRemoveTrackingRect(tag)
            lastToolTipTag = 0
            return
        }

        // If any other tracking rect is being removed, we don't know how it was created
        // and it's possible there's a leak involved (see 3500217)
        assertionFailure()
    }

    func toolTipOwnerForSendingMouseEvents() -> Any? {
        if let owner = trackingRectOwner().get() {
            return owner
        }

        guard let view = protectedWebView else {
            return nil
        }
        let managerClass: AnyClass? = NSClassFromString("NSToolTipManager")
        for trackingArea in view.trackingAreas {
            if let owner = trackingArea.owner, type(of: owner) == managerClass {
                return owner
            }
        }
        return nil
    }

    @cxx
    @implementation
    func sendToolTipMouseExited() {
        if let owner = toolTipOwnerForSendingMouseEvents(), let event = toolTipEnterExitEvent(.mouseExited).get() {
            (owner as AnyObject).mouseExited?(with: event)
        }
    }

    @cxx
    @implementation
    func sendToolTipMouseEntered() {
        if let owner = toolTipOwnerForSendingMouseEvents(), let event = toolTipEnterExitEvent(.mouseEntered).get() {
            (owner as AnyObject).mouseEntered?(with: event)
        }
    }

    // MARK: - Navigation gestures

    @cxx
    @implementation
    func setAllowsBackForwardNavigationGestures(_ allowsBackForwardNavigationGestures: Bool) {
        storeAllowsBackForwardNavigationGestures(allowsBackForwardNavigationGestures)
        let page = protectedPage
        page.setShouldRecordNavigationSnapshots(allowsBackForwardNavigationGestures)
        page.setShouldUseImplicitRubberBandControl(allowsBackForwardNavigationGestures)
    }

    func tryToSwipeWithEvent(_ event: NSEvent?, _ ignoringPinnedState: Bool) -> Bool {
        if !allowsBackForwardNavigationGestures() {
            return false
        }

        let gestureController = ensuredGestureController

        let wasIgnoringPinnedState = gestureController.shouldIgnorePinnedState()
        gestureController.setShouldIgnorePinnedState(ignoringPinnedState)

        let webEvent = WebKit.NativeWebWheelEvent.create(event, protectedWebView)
        let handledEvent = gestureController.handleScrollWheelEvent(webEvent.get())

        gestureController.setShouldIgnorePinnedState(wasIgnoringPinnedState)

        return handledEvent
    }

    @cxx
    @implementation
    func setCustomSwipeViewsObscuredContentInsets(_ insets: WebCore.FloatBoxExtent) {
        ensuredGestureController.setCustomSwipeViewsObscuredContentInsets(consuming: insets)
    }

    // MARK: - Back swipe for testing

    @cxx
    @implementation
    func beginBackSwipeForTesting() -> Bool {
        if !allowsBackForwardNavigationGestures() {
            return false
        }

        return ensuredGestureController.beginSimulatedSwipeInDirectionForTesting(.Back)
    }

    @cxx
    @implementation
    func completeBackSwipeForTesting() -> Bool {
        protectedGestureController?.completeSimulatedSwipeInDirectionForTesting(.Back) ?? false
    }

    @cxx
    @implementation
    func didCallEndSwipeGestureForTesting() -> Bool {
        protectedGestureController?.didCallEndSwipeGesture() ?? false
    }

    // MARK: - Wheel, swipe, magnification

    func scrollWheel(_ event: NSEvent) {
        let page = protectedPage
        if ignoresAllEvents() {
            WebKit.LogChannel.MouseHandling().releaseLog
                .log("[pageProxyID=\(page.identifier().toUInt64())] WebViewImpl::scrollWheel: ignored event")
            return
        }

        if event.phase == .began {
            dismissContentRelativeChildWindowsWithAnimation(false)
        }

        #if HAVE_APPKIT_GESTURES_SUPPORT
        let gestureController = protectedAppKitGestureController()
        gestureController.get()?.interruptMomentumForScrollWheelEvent()
        #endif

        #if HAVE_NSREFRESHCONTROLLER
        updateRefreshControllerForWheelEvent(event)
        #endif

        let webEvent = WebKit.NativeWebWheelEvent.create(event, protectedWebView)

        if allowsBackForwardNavigationGestures() && ensuredGestureController.handleScrollWheelEvent(webEvent.get()) {
            WebKit.LogChannel.MouseHandling().releaseLog
                .log(
                    "[pageProxyID=\(page.identifier().toUInt64())] WebViewImpl::scrollWheel: Gesture controller handled wheel event"
                )
            return
        }

        page.handleNativeWheelEvent(consuming: webEvent)
    }

    func swipeWithEvent(_ event: NSEvent) {
        if ignoresNonWheelEvents() {
            return
        }

        guard let view = protectedWebView else {
            return
        }
        if !allowsBackForwardNavigationGestures() {
            view._web_superSwipe(with: event)
            return
        }

        if event.deltaX > 0.0 {
            _ = protectedPage.goBack()
        } else if event.deltaX < 0.0 {
            _ = protectedPage.goForward()
        } else {
            view._web_superSwipe(with: event)
        }
    }

    func magnifyWithEvent(_ event: NSEvent) {
        guard let view = protectedWebView else {
            return
        }
        if !allowsMagnification() {
            #if ENABLE_MAC_GESTURE_EVENTS
            if let webEvent = WebKit.NativeWebGestureEvent.create(event, view).get() {
                protectedPage.handleGestureEvent(consuming: webEvent)
            }
            #endif
            view._web_superMagnify(with: event)
            return
        }

        dismissContentRelativeChildWindowsWithAnimation(false)

        let gestureController = ensuredGestureController

        let magnification = event.magnification
        let phase = WebKit.WebEventFactory.phaseForEvent(event)
        #if ENABLE_MAC_GESTURE_EVENTS
        if gestureController.hasActiveMagnificationGesture() {
            gestureController.handleMagnificationGesture(
                magnification,
                phase,
                WebCore.FloatPoint(view.convert(event.locationInWindow, from: nil))
            )
            return
        }

        if let webEvent = WebKit.NativeWebGestureEvent.create(event, view).get() {
            protectedPage.handleGestureEvent(consuming: webEvent)
        }
        #else
        gestureController.handleMagnificationGesture(
            magnification,
            phase,
            WebCore.FloatPoint(view.convert(event.locationInWindow, from: nil))
        )
        #endif
    }

    func smartMagnifyWithEvent(_ event: NSEvent) {
        guard let view = protectedWebView else {
            return
        }
        if !allowsMagnification() {
            view._web_superSmartMagnify(with: event)
            return
        }

        dismissContentRelativeChildWindowsWithAnimation(false)

        ensuredGestureController
            .handleSmartMagnificationGesture(
                WebCore.FloatPoint(view.convert(event.locationInWindow, from: nil))
            )
    }

    @cxx
    @implementation
    func setLastMouseDownEvent(_ event: WebKit.RetainPtrNSEvent) -> WebKit.RetainPtrNSEvent {
        WebKit.RetainPtrNSEvent(exchange(&lastMouseDownEvent, with: event.get()))
    }

    #if ENABLE_MAC_GESTURE_EVENTS
    func rotateWithEvent(_ event: NSEvent) {
        guard let view = protectedWebView else {
            return
        }
        if let webEvent = WebKit.NativeWebGestureEvent.create(event, view).get() {
            protectedPage.handleGestureEvent(consuming: webEvent)
        }
    }
    #endif

    func gestureEventWasNotHandledByWebCoreFromViewOnly(_ event: NSEvent?) {
        guard let event, event.type == .magnify, let view = protectedWebView else {
            return
        }

        applyNativeMagnification(
            Float(event.magnification),
            WebKit.WebEventFactory.phaseForEvent(event),
            WebCore.FloatPoint(view.convert(event.locationInWindow, from: nil)),
            .Default
        )
    }

    func magnificationGestureEventWasNotHandledByWebCoreFromViewOnly(
        _ phase: NSEvent.Phase,
        _ magnification: CGFloat,
        _ locationInWindow: NSPoint
    ) {
        guard let view = protectedWebView else {
            return
        }
        applyNativeMagnification(
            Float(magnification),
            WebKit.WebEventFactory.phaseForNativeEventPhase(phase),
            WebCore.FloatPoint(view.convert(locationInWindow, from: nil)),
            .Touch
        )
    }

    // MARK: - Mouse events: the pending queue

    func nativeMouseEventHandler(
        _ event: NSEvent,
        _ inputSource: WebKit.WebEventInputSource,
        _ canInitiateDrag: WebCore.PlatformMouseEvent.CanInitiateDrag = .Yes
    ) {
        let page = protectedPage
        if ignoresNonWheelEvents() {
            WebKit.LogChannel.MouseHandling().releaseLog
                .log("[pageProxyID=\(page.identifier().toUInt64())] WebViewImpl::nativeMouseEventHandler: ignored event")
            return
        }

        let view = protectedWebView
        let context = view?.inputContext
        if context == nil && !hasPendingMouseEvents() {
            let webEvent = WebKit.NativeWebMouseEvent.create(event, lastPressureEventValue, view, inputSource, canInitiateDrag)
            page.handleMouseEvent(consuming: webEvent)
            return
        }

        let identifier = nextPendingMouseEventIdentifier()
        appendPendingMouseEvent(identifier, event, inputSource, canInitiateDrag)

        guard let context else {
            resolvePendingMouseEvent(identifier, .Unhandled)
            return
        }

        askInputContextAboutMouseEventForSwift(
            WebKit.RetainPtrNSTextInputContext(context),
            identifier,
            WebKit.RetainPtrNSEvent(event)
        )
    }

    @cxx
    @implementation
    func resolvePendingMouseEvent(_ identifier: UInt64, _ state: WebKit.WebViewImpl.MouseEventState) {
        if resolvePendingMouseEventState(identifier, state) {
            dispatchReadyMouseEvents()
        }
    }

    @cxx
    @implementation
    func dispatchReadyMouseEvents() {
        let page = protectedPage
        while hasPendingMouseEvents() && firstPendingMouseEventState() != .Pending {
            let readyEvent = takeFirstPendingMouseEvent()
            if readyEvent.state == .Handled {
                let textInputLog = WebKit.LogChannel.TextInput().debugLog
                textInputLog.log(
                    "Event \(Self.eventTypeNameForLog(readyEvent.event.get()?.type), privacy: .public) was handled by text input context"
                )
                continue
            }
            let webEvent = WebKit.NativeWebMouseEvent.create(
                readyEvent.event.get(),
                lastPressureEventValue,
                protectedWebView,
                readyEvent.inputSource,
                readyEvent.canInitiateDrag
            )
            page.handleMouseEvent(consuming: webEvent)
        }
    }

    @cxx
    @implementation
    func flushPendingMouseEvents() {
        markPendingMouseEventsUnhandled()
        dispatchReadyMouseEvents()
    }

    @cxx
    @implementation
    func clearPendingMouseEvents() {
        removeAllPendingMouseEvents()
    }

    func nativeMouseEventHandlerInternal(
        _ event: NSEvent,
        _ inputSource: WebKit.WebEventInputSource,
        _ canInitiateDrag: WebCore.PlatformMouseEvent.CanInitiateDrag = .Yes
    ) {
        if hasWarningView() {
            return
        }
        #if ENABLE_SCREEN_TIME
        if urlIsBlockedByScreenTimeForSwift() {
            return
        }
        #endif

        nativeMouseEventHandler(event, inputSource, canInitiateDrag)
    }

    // MARK: - Mouse events: the AppKit entry points

    @cxx
    @implementation
    func mouseEntered(_ event: WebKit.RetainPtrNSEvent) {
        let event = event.get()
        if ignoresMouseMoveEvents {
            return
        }

        if isFlagsChangedEventMonitorTrackingArea(event?.trackingArea) {
            createFlagsChangedEventMonitor()
            return
        }

        guard let event else {
            return
        }
        nativeMouseEventHandler(event, .Default)
    }

    @cxx
    @implementation
    func mouseExited(_ event: WebKit.RetainPtrNSEvent) {
        let event = event.get()
        if ignoresMouseMoveEvents {
            return
        }

        if isFlagsChangedEventMonitorTrackingArea(event?.trackingArea) {
            removeFlagsChangedEventMonitor()
            return
        }

        guard let event else {
            return
        }

        nativeMouseEventHandler(event, .Default)
    }

    func otherMouseDown(_ event: NSEvent) {
        nativeMouseEventHandler(event, .Default)
    }

    func otherMouseDragged(_ event: NSEvent) {
        nativeMouseEventHandler(event, .Default)
    }

    func otherMouseUp(_ event: NSEvent) {
        nativeMouseEventHandler(event, .Default)
    }

    func rightMouseDown(_ event: NSEvent) {
        nativeMouseEventHandler(event, .Default)
    }

    func rightMouseDragged(_ event: NSEvent) {
        nativeMouseEventHandler(event, .Default)
    }

    func rightMouseUp(_ event: NSEvent) {
        nativeMouseEventHandler(event, .Default)
    }

    func mouseMovedInternal(_ event: NSEvent, _ inputSource: WebKit.WebEventInputSource) {
        nativeMouseEventHandlerInternal(event, inputSource)
    }

    func mouseDownInternal(
        _ event: NSEvent,
        _ inputSource: WebKit.WebEventInputSource,
        _ canInitiateDrag: WebCore.PlatformMouseEvent.CanInitiateDrag = .Yes
    ) {
        nativeMouseEventHandlerInternal(event, inputSource, canInitiateDrag)
    }

    func mouseUpInternal(
        _ event: NSEvent,
        _ inputSource: WebKit.WebEventInputSource,
        _ canInitiateDrag: WebCore.PlatformMouseEvent.CanInitiateDrag = .Yes
    ) {
        nativeMouseEventHandlerInternal(event, inputSource, canInitiateDrag)
    }

    func mouseDraggedInternal(
        _ event: NSEvent,
        _ inputSource: WebKit.WebEventInputSource,
        _ canInitiateDrag: WebCore.PlatformMouseEvent.CanInitiateDrag = .Yes
    ) {
        nativeMouseEventHandlerInternal(event, inputSource, canInitiateDrag)
    }

    @cxx
    @implementation
    func mouseMoved(_ event: WebKit.RetainPtrNSEvent, _ inputSource: WebKit.WebEventInputSource) {
        let event = event.get()
        if ignoresNonWheelEvents() || ignoresMouseMoveEvents {
            return
        }

        guard let event, let view = protectedWebView else {
            return
        }
        // The guard keeps the no-HUD mouseMoved path free of the NSArray pdfHUDViews() builds.
        if hasPDFHUDViews() {
            for hud in pdfHUDViews().get() as? [NSView] ?? [] {
                hud.mouseMoved(with: event)
            }
        }

        let locationInView = WebCore.FloatPoint(view.convert(event.locationInWindow, from: nil))
        if isPointOnPDFHUD(locationInView) {
            return
        }

        // When a view is first responder, it gets mouse moved events even when the mouse is outside its visible rect.
        if view === window()?.firstResponder
            && !NSPointInRect(NSPoint(x: Double(locationInView.x()), y: Double(locationInView.y())), view.visibleRect)
        {
            return
        }

        mouseMovedInternal(event, inputSource)
    }

    func mouseDown(
        _ event: NSEvent,
        _ inputSource: WebKit.WebEventInputSource,
        _ canInitiateDrag: WebCore.PlatformMouseEvent.CanInitiateDrag = .Yes
    ) {
        if ignoresNonWheelEvents() {
            return
        }

        lastMouseDownEvent = event
        setIgnoresMouseDraggedEvents(false)

        mouseDownInternal(event, inputSource, canInitiateDrag)
    }

    func mouseUp(
        _ event: NSEvent,
        _ inputSource: WebKit.WebEventInputSource,
        _ canInitiateDrag: WebCore.PlatformMouseEvent.CanInitiateDrag = .Yes
    ) {
        if ignoresNonWheelEvents() {
            return
        }

        lastMouseDownEvent = nil

        #if ENABLE_IMAGE_ANALYSIS
        fulfillDeferredImageAnalysisOverlayViewHierarchyTask()
        #endif

        mouseUpInternal(event, inputSource, canInitiateDrag)
    }

    func mouseDragged(
        _ event: NSEvent,
        _ inputSource: WebKit.WebEventInputSource,
        _ canInitiateDrag: WebCore.PlatformMouseEvent.CanInitiateDrag = .Yes
    ) {
        if ignoresNonWheelEvents() {
            return
        }
        if ignoresMouseDraggedEvents() {
            return
        }

        mouseDraggedInternal(event, inputSource, canInitiateDrag)
    }

    @cxx
    @implementation
    func windowIsFrontWindowUnderMouse(_ event: WebKit.RetainPtrNSEvent) -> Bool {
        guard let event = event.get(), let window = window() else {
            return false
        }
        let eventScreenPosition = window.convertToScreen(
            NSRect(x: event.locationInWindow.x, y: event.locationInWindow.y, width: 0, height: 0)
        )
        let eventWindowNumber = NSWindow.windowNumber(at: eventScreenPosition.origin, belowWindowWithWindowNumber: 0)

        return window.windowNumber != eventWindowNumber
    }

    // MARK: - Refresh controller

    #if HAVE_NSREFRESHCONTROLLER

    @cxx
    @implementation
    func setRefreshController(_ newController: WebKit.RetainPtrNSRefreshController) {
        let refreshController = newController.get()
        let old = refreshControllerObject
        if old === refreshController {
            return
        }

        guard let view = protectedWebView else {
            return
        }
        if let old {
            old.refreshControl.removeFromSuperview()
            storeTopScrollStretchForRefreshController(0)
            clearRefreshControllerTracking()
            refreshControllerMask = nil
            suppressRefreshControllerUpdates = false
        }

        refreshControllerObject = refreshController

        if let refreshController {
            view.addSubview(refreshController.refreshControl, positioned: .above, relativeTo: nil)

            // Ensure the refresh control's layer is above the web content layers
            refreshController.refreshControl.wantsLayer = true
            refreshController.refreshControl.layer?.zPosition = 1
            refreshController.refreshControl.layer?.masksToBounds = true

            // Create a mask layer to clip the refresh control to its visible height
            let mask = CAShapeLayer()
            refreshControllerMask = mask
            refreshController.refreshControl.layer?.mask = mask

            updateRefreshControllerFrame()
            #if ENABLE_MANAGED_REFRESHCONTROL_APPEARANCE
            view._updateRefreshControlAppearance()
            #endif
        }

        let hasController = refreshController != nil
        notifyScrollingCoordinatorOfRefreshControllerForSwift(hasController, Float(refreshControllerSnappingThreshold()))

        protectedPage.setHasRefreshController(hasController)
    }

    func applyRefreshControllerHeight(_ height: CGFloat, _ animated: Bool) {
        storeTopScrollStretchForRefreshController(height)

        if height == 0 && cachedTopScrollStretch > 0 {
            suppressRefreshControllerUpdates = true
        }

        notifyScrollingCoordinatorOfTopScrollStretchForSwift(Float(height))
    }

    @cxx
    @implementation
    func topScrollStretchForRefreshController() -> CGFloat {
        if refreshControllerObject == nil || !canShowRefreshController {
            return 0
        }

        return cachedTopScrollStretch
    }

    @cxx
    @implementation
    func refreshControllerSnappingThreshold() -> CGFloat {
        guard let refreshController = refreshControllerObject else {
            return 0
        }

        return refreshController.refreshControl.refreshControlDynamicDampeningThreshold
    }

    @cxx
    @implementation
    func updateRefreshControllerFrame() {
        guard let refreshController = refreshControllerObject, let view = protectedWebView else {
            return
        }

        let viewBounds = view.bounds
        let refreshHeight = refreshController.refreshControl.frame.size.height

        let insets = obscuredContentInsets()
        let topInset = CGFloat(insets.valueAt(.Top))
        let leftInset = CGFloat(insets.valueAt(.Left))
        let rightInset = CGFloat(insets.valueAt(.Right))

        let width = viewBounds.size.width - leftInset - rightInset

        let refreshFrame = NSRect(x: leftInset, y: topInset, width: width, height: refreshHeight)
        refreshController.refreshControl.frame = refreshFrame

        if let mask = refreshControllerMask {
            let visibleHeight = topScrollStretchForRefreshController()
            let maskRect = CGRect(
                x: leftInset,
                y: refreshFrame.size.height - visibleHeight,
                width: width,
                height: visibleHeight
            )
            let path = CGMutablePath()
            path.addRect(maskRect)
            mask.path = path
        }

        if !suppressRefreshControllerUpdates {
            refreshController.refreshControl.update()
        }

        notifyScrollingCoordinatorOfSnappingThresholdForSwift(Float(refreshControllerSnappingThreshold()))
    }

    func updateRefreshControllerForWheelEvent(_ event: NSEvent) {
        if refreshControllerObject == nil {
            return
        }

        // Track whether this scroll gesture began at the top of the page.
        // Only allow refresh control activation for gestures that started at top.
        if event.phase == .began {
            canShowRefreshController = pageIsScrolledToTopValue()
            suppressRefreshControllerUpdates = false
        }

        // Prevent momentum scrolls from triggering the refresh control. Only an active,
        // ongoing scroll should trigger the control.
        func shouldTrackEventForRefreshControl(_ event: NSEvent, wasTracking: Bool) -> Bool {
            if event.momentumPhase != [] {
                return false
            }

            switch event.phase {
            case .began, .changed, [], .stationary:
                return true
            case .cancelled, .ended:
                return false
            case .mayBegin:
                return wasTracking
            default:
                return false
            }
        }
        storeRefreshControllerIsTracking(
            shouldTrackEventForRefreshControl(event, wasTracking: refreshControllerIsTracking())
        )
    }

    #endif // HAVE_NSREFRESHCONTROLLER
}

#endif // WTF_PLATFORM_MAC
