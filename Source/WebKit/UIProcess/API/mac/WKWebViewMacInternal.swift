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
import CxxStdlib
import WebKit_Internal
import WebKit_Private
import WebCore_Private
internal import WebCore
import wtf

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

    #if ENABLE_TWO_PHASE_CLICKS
    fileprivate var gestureController: WKAppKitGestureController? {
        let controller = impl.protectedAppKitGestureController()
        return controller.get()
    }
    #endif

    fileprivate var delegateObject: AnyObject? {
        uiDelegate
    }
}

@objc(WKInternalMac)
@implementation
extension WKWebView {
    func _web_superInputContext() -> NSTextInputContext? {
        super.inputContext
    }

    @objc(_web_superQuickLookWithEvent:)
    func _web_superQuickLook(with event: NSEvent) {
        super.quickLook(with: event)
    }

    func _web_superRemoveTrackingRect(_ tag: NSView.TrackingRectTag) {
        super.removeTrackingRect(tag)
    }

    @objc(_web_superSwipeWithEvent:)
    func _web_superSwipe(with event: NSEvent) {
        super.swipe(with: event)
    }

    @objc(_web_superMagnifyWithEvent:)
    func _web_superMagnify(with event: NSEvent) {
        super.magnify(with: event)
    }

    @objc(_web_superSmartMagnifyWithEvent:)
    func _web_superSmartMagnify(with event: NSEvent) {
        super.smartMagnify(with: event)
    }

    @objc(_web_superDoCommandBySelector:)
    func _web_superDoCommand(by selector: Selector) {
        super.doCommand(by: selector)
    }

    func _web_superPerformKeyEquivalent(_ event: NSEvent) -> Bool {
        super.performKeyEquivalent(with: event)
    }

    func _web_superKeyDown(_ event: NSEvent) {
        super.keyDown(with: event)
    }

    func _web_superHitTest(_ point: NSPoint) -> NSView? {
        super.hitTest(point)
    }

    func _web_prepareForImmediateActionAnimation() {
        if delegateObject?._prepareForImmediateActionAnimation?(for: self) == nil {
            _prepareForImmediateActionAnimation()
        }
    }

    func _web_cancelImmediateActionAnimation() {
        if delegateObject?._cancelImmediateActionAnimation?(for: self) == nil {
            _cancelImmediateActionAnimation()
        }
    }

    func _web_completeImmediateActionAnimation() {
        if delegateObject?._completeImmediateActionAnimation?(for: self) == nil {
            _completeImmediateActionAnimation()
        }
    }

    #if HAVE_TOUCH_BAR
    func _web_didAddMediaControlsManager(_ controlsManager: Any?) {
        _addMediaPlaybackControlsView(controlsManager)
    }

    func _web_didRemoveMediaControlsManager() {
        _removeMediaPlaybackControlsView()
    }
    #endif

    #if ENABLE_DRAG_SUPPORT
    @objc(_web_dragDestinationActionForDraggingInfo:)
    func _web_dragDestinationAction(for draggingInfo: any NSDraggingInfo) -> WKDragDestinationAction {
        if let action = delegateObject?._webView?(self, dragDestinationActionMaskForDraggingInfo: draggingInfo) {
            return action
        }

        if !WTF.linkedOnOrAfterSDKWithBehavior(WTF.SDKAlignedBehavior.DropToNavigateDisallowedByDefault) {
            return .any
        }

        return WKDragDestinationAction.any.subtracting(.load)
    }

    func _web_didPerformDragOperation(_ handled: Bool) {
        delegateObject?._webView?(self, didPerformDragOperation: handled)
    }

    #if ENABLE_DRAG_SOURCE_CUSTOMIZATION
    @objc(_web_dragSourceOperationMaskForDraggingContext:defaultMask:)
    func _web_dragSourceOperationMask(for context: NSDraggingContext, defaultMask: NSDragOperation) -> NSDragOperation {
        delegateObject?._webView?(self, sourceOperationMaskFor: context, defaultOperationMask: defaultMask) ?? defaultMask
    }

    @objc(_web_draggingSession:willBeginAtPoint:)
    func _web_draggingSession(_ session: NSDraggingSession, willBeginAt point: NSPoint) {
        delegateObject?._webView?(self, draggingSession: session, willBeginAt: point)
    }

    @objc(_web_draggingSession:endedAtPoint:operation:)
    func _web_draggingSession(_ session: NSDraggingSession, endedAt point: NSPoint, operation: NSDragOperation) {
        delegateObject?._webView?(self, draggingSession: session, endedAt: point, operation: operation)
    }
    #endif
    #endif // ENABLE_DRAG_SUPPORT

    func _web_dismissContentRelativeChildWindows() {
        impl.dismissContentRelativeChildWindowsFromViewOnly()
    }

    @objc(_web_dismissContentRelativeChildWindowsWithAnimation:)
    func _web_dismissContentRelativeChildWindows(withAnimation: Bool) {
        page.clearTextIndicatorWithAnimation(withAnimation ? .FadeOut : .None)
        impl.dismissContentRelativeChildWindowsWithAnimationFromViewOnly(withAnimation)
    }

    func _web_editorStateDidChange() {
        _didChangeEditorState()
    }

    func _web_gestureEventWasNotHandled(byWebCore event: NSEvent) {
        _gestureEventWasNotHandled(byWebCore: event)
    }

    @objc(_web_magnificationGestureEventWasNotHandledByWebCoreWithPhase:magnification:locationInWindow:)
    func _web_magnificationGestureEventWasNotHandledByWebCore(with phase: NSEvent.Phase, magnification: CGFloat, locationInWindow: NSPoint)
    {
        _magnificationGestureEventWasNotHandledByWebCore(with: phase, magnification: magnification, locationInWindow: locationInWindow)
    }

    func _takeFindStringFromSelectionInternal(_ sender: Any?) {
        takeFindStringFromSelection(sender)
    }

    public override func insertText(_ insertString: Any) {
        impl.insertText(insertString)
    }

    func _resetSecureInputState() {
        if let impl = WebKit.implForWebView(self) {
            impl.resetSecureInputState()
        }
    }

    func providesWritingToolsContextMenu() -> Bool {
        true
    }
}

#if ENABLE_TWO_PHASE_CLICKS
@objc(TwoPhaseClicks)
@implementation
extension WKWebView {
    func _didHandleTapAsHover() {
        gestureController?.didHandleTapAsHover()
    }

    func _didCompleteSyntheticClick() {
        gestureController?.didCompleteSyntheticClick()
    }

    func _commitPotentialTapFailed() {
        gestureController?.commitPotentialTapFailed()
    }

    func _isPotentialTapInProgress() -> Bool {
        gestureController?.isPotentialTapInProgress ?? false
    }
}
#endif

#endif // WTF_PLATFORM_MAC
