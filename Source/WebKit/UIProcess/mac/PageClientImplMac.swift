// Copyright (C) 2010-2025 Apple Inc. All rights reserved.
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
private import pal.spi.mac.NSApplicationSPI

// FIXME: Remove these when converting a non-`Sendable` C++ reference to `any Sendable` is an error, not a warning.
// swift-format-ignore: AvoidRetroactiveConformances
@available(*, unavailable)
extension WebKit.PageClientImpl: @retroactive Sendable {}

// swift-format-ignore: AvoidRetroactiveConformances
@available(*, unavailable)
extension WebKit.ViewGestureController: @retroactive Sendable {}

// swift-format-ignore: AvoidRetroactiveConformances
@available(*, unavailable)
extension WebKit.WebPageProxy: @retroactive Sendable {}

extension WebKit.PageClientImpl {
    fileprivate var impl: WebKit.WebViewImpl {
        guard let impl = m_impl.get() else {
            preconditionFailure("The page client has no WebViewImpl")
        }
        return impl
    }

    private var view: NSView? {
        unsafe m_view.get().get() // Safety: a retained copy, or nil once the view is gone
    }

    private func windowOf(_ view: NSView?) -> NSWindow? {
        unsafe view?.window // Safety: copied out and retained at once
    }
}

private let usesCustomAppAccentColor: Bool = {
    let bundle = Bundle.main
    let info = bundle.infoDictionary
    if let name = info?["NSAccentColorName"] as? String, !name.isEmpty, NSColor(named: name, bundle: bundle) != nil {
        return true
    }
    if let name = info?["NSAppAccentColorName"] as? String, !name.isEmpty, NSColor(named: name, bundle: bundle) != nil {
        return true
    }
    return false
}()

extension WebKit.PageClientImpl {
    @cxx
    @implementation
    func viewScrollPosition() -> WebCore.FloatPoint {
        WebCore.FloatPoint()
    }

    @cxx
    @implementation
    func viewSize() -> WebCore.IntSize {
        guard let view else {
            return WebCore.IntSize()
        }
        return WebCore.IntSize(view.bounds.size)
    }

    @cxx
    @implementation
    func isViewWindowActive() -> Bool {
        viewWindowIsActive()
    }

    // isViewWindowActive() and setPlatformCursor() share this check.
    fileprivate func viewWindowIsActive() -> Bool {
        assert(WTF.hasProcessPrivilege(.CanCommunicateWithWindowServer))
        let activeViewWindow = activeWindow()
        return activeViewWindow?.isKeyWindow == true || (activeViewWindow != nil && NSApp.keyWindow === activeViewWindow)
    }

    @cxx
    @implementation
    func isViewFocused() -> Bool {
        // FIXME: This is called from the WebPageProxy constructor before we have a WebViewImpl.
        guard let impl = m_impl.get() else {
            return false
        }
        return impl.isFocused()
    }

    @cxx
    @implementation
    func isActiveViewVisible() -> Bool {
        isViewVisible(activeView(), activeWindow())
    }

    @cxx
    @implementation
    func isMainViewVisible() -> Bool {
        let mainView = view
        return isViewVisible(mainView, windowOf(mainView))
    }

    @cxx
    @implementation
    func isViewVisibleOrOccluded() -> Bool {
        activeWindow()?.isVisible == true
    }

    @cxx
    @implementation
    func isViewInWindow() -> Bool {
        activeWindow() != nil
    }

    @cxx
    @implementation
    func viewWillMoveToAnotherWindow() {
        impl.clearAllEditCommands()
    }

    @cxx
    @implementation
    func colorSpace() -> WebCore.ColorSpace {
        impl.colorSpace()
    }

    @cxx
    @implementation
    func makeFirstResponder() {
        if m_shouldSuppressFirstResponderChanges {
            return
        }
        if let view {
            windowOf(view)?.makeFirstResponder(view)
        }
    }

    @cxx
    @implementation
    func assistiveTechnologyMakeFirstResponder() {
        if let view {
            windowOf(view)?.makeFirstResponder(view)
        }
    }

    @cxx
    @implementation
    func userInterfaceLayoutDirection() -> WebCore.UserInterfaceLayoutDirection {
        guard let view else {
            return .LTR
        }
        return view.userInterfaceLayoutDirection == .leftToRight ? .LTR : .RTL
    }

    @cxx
    @implementation
    func effectiveAppearanceIsDark() -> Bool {
        impl.effectiveAppearanceIsDark()
    }

    @cxx
    @implementation
    func effectiveUserInterfaceLevelIsElevated() -> Bool {
        impl.effectiveUserInterfaceLevelIsElevated()
    }

    @cxx
    @implementation
    func useFormSemanticContext() -> Bool {
        impl.useFormSemanticContext()
    }

    @cxx
    @implementation
    func processDidExit() {
        let impl = impl
        impl.processDidExit()
        impl.setAcceleratedCompositingRootLayer(nil)
    }

    @cxx
    @implementation
    func scrollingCoordinatorWasCreated() {
        impl.scrollingCoordinatorWasCreated()
    }

    @cxx
    @implementation
    func didRelaunchProcess() {
        impl.didRelaunchProcess()
    }

    @cxx
    @implementation
    func preferencesDidChange() {
        impl.preferencesDidChange()
    }

    @cxx
    @implementation
    func setCursorHiddenUntilMouseMoves(_ hiddenUntilMouseMoves: Bool) {
        NSCursor.setHiddenUntilMouseMoves(hiddenUntilMouseMoves)
    }

    @cxx
    @implementation
    func clearAllEditCommands() {
        impl.clearAllEditCommands()
    }

    @cxx
    @implementation
    func updateSecureInputState() {
        impl.updateSecureInputState()
    }

    @cxx
    @implementation
    func resetSecureInputState() {
        impl.resetSecureInputState()
    }

    @cxx
    @implementation
    func notifyInputContextAboutDiscardedComposition() {
        impl.notifyInputContextAboutDiscardedComposition()
    }

    @cxx
    @implementation
    func selectionDidChange() {
        impl.selectionDidChange()
    }

    @cxx
    @implementation
    func setFocusedElementInputType(_ inputType: WebKit.InputType) {
        impl.setFocusedElementInputType(inputType)
    }

    @cxx
    @implementation
    func clearBrowsingWarning() {
        impl.clearWarningView()
    }

    @cxx
    @implementation
    func clearBrowsingWarningIfForMainFrameNavigation() {
        impl.clearWarningViewIfForMainFrameNavigation()
    }

    @cxx
    @implementation
    func recommendedScrollbarStyleDidChange(_ newStyle: WebCore.ScrollbarStyle) {
        // Now re-create a tracking area with the appropriate options given the new scrollbar style
        var options: NSTrackingArea.Options = [.mouseMoved, .mouseEnteredAndExited, .inVisibleRect, .cursorUpdate]
        if newStyle == .AlwaysVisible {
            options.insert(.activeAlways)
        } else {
            options.insert(.activeInKeyWindow)
        }
        impl.updatePrimaryTrackingAreaOptions(options)
    }

    @cxx
    @implementation
    func scrollingNodeScrollViewDidScroll(_ nodeID: WebCore.ScrollingNodeID) {
        impl.suppressContentRelativeChildViews(.TemporarilyRemove)
    }

    @cxx
    @implementation
    func willBeginViewGesture() {
        impl.suppressContentRelativeChildViews(.Remove)
    }

    @cxx
    @implementation
    func didEndViewGesture() {
        impl.suppressContentRelativeChildViews(.Restore)
    }

    @cxx
    @implementation
    func startWindowDrag() {
        impl.startWindowDrag()
    }

    @cxx
    @implementation
    func didRestoreScrollPosition() {
        impl.didRestoreScrollPosition()
    }

    @cxx
    @implementation
    func takeFocus(_ direction: WebCore.FocusDirection) {
        impl.takeFocus(direction)
    }

    @cxx
    @implementation
    func performSwitchHapticFeedback() {
        NSHapticFeedbackManager.defaultPerformer.perform(.levelChange, performanceTime: .default)
    }

    @cxx
    @implementation
    func didChangeLocalInspectorAttachment() {
        #if ENABLE_CONTENT_INSET_BACKGROUND_FILL
        impl.updateScrollPocket()
        #endif
    }

    @cxx
    @implementation
    func navigationGestureDidEnd() {}

    @cxx
    @implementation
    func showDictationAlternatives(_ box: WebCore.FloatRect, _ context: WebCore.DictationContext) {
        guard isViewVisible(activeView(), activeWindow()), activeWindow() != nil else {
            return
        }
        showAlternativesForSwift(box, context)
    }

    #if ENABLE_WRITING_TOOLS && ENABLE_CONTEXT_MENUS
    @cxx
    @implementation
    func handleContextMenuWritingTools(_ tool: WebCore.WritingTools.RequestedTool, _ selectionRect: WebCore.IntRect) {
        let requestedTool = WebKit.WebViewImpl.requestedToolFromTag(Int(tool.rawValue))
        guard let view else {
            return
        }
        WebKit.WebViewImpl.showWritingToolsForSwift(requestedTool, NSRect(selectionRect), view)
    }
    #endif

    @cxx
    @implementation
    func removePDFHUD(_ identifier: WebKit.PDFPluginIdentifier) {
        impl.removePDFHUD(identifier)
    }

    @cxx
    @implementation
    func removeAllPDFHUDs() {
        impl.removeAllPDFHUDs()
    }

    @cxx
    @implementation
    func showPDFHUD(_ identifier: WebKit.PDFPluginIdentifier) {
        impl.showPDFHUD(identifier)
    }

    @cxx
    @implementation
    func cancelTextRecognitionForVideoInElementFullscreen() {
        impl.cancelTextRecognitionForVideoInElementFullscreen()
    }

    @cxx
    @implementation
    func closeFullScreenManager() {
        impl.closeFullScreenWindowController()
    }

    @cxx
    @implementation
    func pinnedStateWillChange() {
        webViewForSwift()?.willChangeValue(forKey: "_pinnedState")
    }

    @cxx
    @implementation
    func pinnedStateDidChange() {
        webViewForSwift()?.didChangeValue(forKey: "_pinnedState")
    }

    #if HAVE_NSREFRESHCONTROLLER
    @cxx
    @implementation
    func topScrollStretchDidChange(_ topScrollStretch: CGFloat) {
        webViewForSwift()?._topScrollStretchDidChange(topScrollStretch)
    }
    #endif

    #if HAVE_TRANSLATION_UI_SERVICES && ENABLE_CONTEXT_MENUS
    @cxx
    @implementation
    func canHandleContextMenuTranslation() -> Bool {
        impl.canHandleContextMenuTranslation()
    }
    #endif

    #if ENABLE_WRITING_TOOLS && ENABLE_CONTEXT_MENUS
    @cxx
    @implementation
    func canHandleContextMenuWritingTools() -> Bool {
        impl.canHandleContextMenuWritingTools()
    }
    #endif

    #if ENABLE_DRAG_SUPPORT
    @cxx
    @implementation
    func didPerformDragOperation(_ handled: Bool) {
        impl.didPerformDragOperation(handled)
    }
    #endif

    #if ENABLE_HORIZONTAL_BANNER_VIEW_OVERLAYS
    @cxx
    @implementation
    func pageScaleFactorDidChange() {
        // With delegated scaling the contents size and scroll offset the color extensions are placed from come in
        // unscaled, so a new committed scale moves them even though neither of those values changed.
        impl.updateWebContentDistancesFromEdges()
    }
    #endif

    #if ENABLE_UI_SIDE_COMPOSITING
    @cxx
    @implementation
    func minimumZoomScale() -> Double {
        // macOS has no meta viewport, so this is the gesture controller's minimum magnification.
        m_impl.get()?.protectedPage.minPageZoomFactor() ?? 1
    }
    #endif

    #if HAVE_APP_ACCENT_COLORS
    @cxx
    @implementation
    func appUsesCustomAccentColor() -> Bool {
        usesCustomAppAccentColor
    }
    #endif

    @cxx
    @implementation
    func hasBrowsingWarning() -> Bool {
        guard let webViewImpl = m_impl.get() else {
            return false
        }
        return webViewImpl.hasWarningView()
    }

    @cxx
    @implementation
    func didStartProvisionalLoadForMainFrame() {
        impl.protectedGestureController?.didStartProvisionalLoadForMainFrame()
    }

    @cxx
    @implementation
    func didFirstVisuallyNonEmptyLayoutForMainFrame() {
        impl.protectedGestureController?.didFirstVisuallyNonEmptyLayoutForMainFrame()
    }

    @cxx
    @implementation
    func didSameDocumentNavigationForMainFrame(_ type: WebKit.SameDocumentNavigationType) {
        impl.protectedGestureController?.didSameDocumentNavigationForMainFrame(type)
    }

    @cxx
    @implementation
    func canUndoRedo(_ undoOrRedo: WebKit.UndoOrRedo) -> Bool {
        let undoManager = view?.undoManager
        return undoOrRedo == .Undo ? undoManager?.canUndo == true : undoManager?.canRedo == true
    }

    @cxx
    @implementation
    func executeUndoRedo(_ undoOrRedo: WebKit.UndoOrRedo) {
        let undoManager = view?.undoManager
        if undoOrRedo == .Undo {
            undoManager?.undo()
        } else {
            undoManager?.redo()
        }
    }

    #if ENABLE_CONTEXT_MENUS
    @cxx
    @implementation
    func didShowContextMenu() {
        webViewForSwift()?._didShowContextMenu()
    }

    @cxx
    @implementation
    func didDismissContextMenu() {
        webViewForSwift()?._didDismissContextMenu()
    }
    #endif

    #if HAVE_APP_ACCENT_COLORS
    @cxx
    @implementation
    func accentColor() -> WebCore.Color {
        WebCore.colorFromCocoaColor(NSApp._effectiveAccentColor)
    }
    #endif

    #if ENABLE_WRITING_TOOLS
    @cxx
    @implementation
    func showWritingToolsAffordance() {
        impl.showWritingTools(.index)
    }
    #endif

    @cxx
    @implementation
    func isVisuallyIdle() -> Bool {
        windowServerStoppedForSwift() || !isViewVisible(activeView(), activeWindow())
    }

    @cxx
    @implementation
    func processWillSwap() {
        impl.processWillSwap()
        #if ENABLE_TEXT_EXTRACTION_FILTER
        webViewForSwift()?._clearTextExtractionFilterCache()
        #endif
    }

    #if ENABLE_DOCUMENT_PIP
    @cxx
    @implementation
    func showDocumentPictureInPictureWindow() {
        hostingPiPForSwift()?.show()
    }

    @cxx
    @implementation
    func closeDocumentPictureInPictureWindow() {
        hostingPiPForSwift()?.close()
    }

    @cxx
    @implementation
    func focusDocumentPictureInPictureWindow() {
        hostingPiPForSwift()?.focus()
    }
    #endif

    #if ENABLE_AX_PDF_SUPPORT
    @cxx
    @implementation
    func updatePDFHUDAccessibilityDisplayMode(_ identifier: WebKit.PDFPluginIdentifier, _ state: WebKit.PDFAccessibilityDisplayModeState) {
        impl.updatePDFHUDAccessibilityDisplayMode(identifier, state)
    }
    #endif

    #if ENABLE_FULLSCREEN_API
    @cxx
    @implementation
    func isFullScreen() -> Bool {
        guard let controller = impl.fullScreenWindowControllerValue else {
            return false
        }
        return controller.isFullScreen()
    }

    @cxx
    @implementation
    func convertMainFrameCoordinatesInFullscreenPlaceholderViewToScreen(
        _ page: WebKit.WebPageProxy,
        _ rect: WebCore.IntRect
    ) -> WebCore.IntRect {
        if let controller = impl.fullScreenWindowControllerValue,
            let screenCoordinates = Optional(fromCxx: controller.convertMainFrameCoordinatesInFullscreenPlaceholderView(toScreen: rect))
        {
            return screenCoordinates
        }
        return page.syncRootViewToScreen(rect)
    }
    #endif

    @cxx
    @implementation
    func didFinishNavigation(_ navigation: API.Navigation?) {
        impl.protectedGestureController?.didFinishNavigation(navigation)
        postLoadCompleteNotification()
    }

    @cxx
    @implementation
    func didFailNavigation(_ navigation: API.Navigation?) {
        impl.protectedGestureController?.didFailNavigation(navigation)
        postLoadCompleteNotification()
    }

    private func postLoadCompleteNotification() {
        guard let view, let ancestor = NSAccessibility.unignoredAncestor(of: view) else {
            return
        }
        NSAccessibility.post(element: ancestor, notification: NSAccessibility.Notification(rawValue: "AXLoadComplete"))
    }

    @cxx
    @implementation
    func makeViewBlank(_ makeBlank: Bool) {
        rootLayerForSwift()?.opacity = makeBlank ? 0 : 1
    }

    @cxx
    @implementation
    func everMagnifiedDuringCurrentGesture() -> Bool {
        #if HAVE_APPKIT_GESTURES_SUPPORT
        guard let gestureController = m_impl.get()?.protectedAppKitGestureController().get() else {
            return false
        }
        return gestureController.everMagnifiedDuringCurrentGesture
        #else
        false
        #endif
    }

    @cxx
    @implementation
    func resetForCommittedMainFrameLoad() {
        let impl = impl
        impl.updateSupportsArbitraryLayoutModes()
        impl.dismissContentRelativeChildWindowsWithAnimation(true)
        impl.clearPromisedImageDragData()
        impl.pageDidScroll(WebCore.IntPoint())
        #if HAVE_APPKIT_GESTURES_SUPPORT
        impl.invalidateCachedPositionInformation()
        #endif
        #if ENABLE_WRITING_TOOLS
        impl.hideTextAnimationView()
        #endif
        #if ENABLE_TEXT_EXTRACTION_FILTER
        webViewForSwift()?._clearTextExtractionFilterCache()
        #endif
        #if ENABLE_WRITING_TOOLS
        webViewForSwift()?._clearWritingToolsPreservedNodes()
        #endif
    }

    @cxx
    @implementation
    func convertRootViewRectToScreen(_ rect: WebCore.IntRect) -> WebCore.IntRect {
        guard let view else {
            return WebCore.IntRect()
        }
        let converted = view.convert(NSRect(rect), to: nil)
        let origin = windowOf(view)?.convertPoint(toScreen: converted.origin) ?? .zero
        return WebCore.enclosingIntRect(WebCore.FloatRect(NSRect(origin: origin, size: converted.size)))
    }

    @cxx
    @implementation
    func activeWindowFrame() -> WebKit.PageClientRectResult {
        guard let frame = activeWindow()?.frame else {
            return WebKit.PageClientRectResult(rect: WebCore.FloatRect(), engaged: false)
        }
        return WebKit.PageClientRectResult(
            rect: WebCore.FloatRect(frame),
            engaged: true
        )
    }

    @cxx
    @implementation
    func automaticTopObscuredInset() -> WebKit.PageClientInsetResult {
        if let view, let window = windowOf(view), window.styleMask.contains(.fullSizeContentView), !window.titlebarAppearsTransparent,
            view.enclosingScrollView == nil
        {
            window.updateConstraintsIfNeeded()
            let contentLayoutRectInWebViewCoordinates = view.convert(window.contentLayoutRect, from: nil)
            return WebKit.PageClientInsetResult(inset: Float(max(contentLayoutRectInWebViewCoordinates.origin.y, 0)), engaged: true)
        }
        return WebKit.PageClientInsetResult(inset: 0, engaged: false)
    }

    #if ENABLE_UI_SIDE_COMPOSITING
    @cxx
    @implementation
    func documentRect() -> WebCore.FloatRect {
        let info = documentRectInfo()
        guard info.engaged else {
            return WebCore.FloatRect()
        }
        // The tree's contents size is scaled by the main frame scale, and callers like computeLayoutViewportRect()
        // intersect this against rects in content coordinates, so undo it.
        var size = info.totalContentsSize
        if info.mainFrameScaleFactor > 0 {
            size.scale(1 / info.mainFrameScaleFactor)
        }
        return WebCore.FloatRect(WebCore.FloatPoint(), size)
    }
    #endif

    @cxx
    @implementation
    func setPlatformCursor(_ cursor: WebKit.RetainPtrNSCursor, _ isNone: Bool) {
        // The Web process may have asked to change the cursor when the view was in an active window, but
        // if it is no longer in a window or the window is not active, then the cursor should not change.
        if !viewWindowIsActive() {
            return
        }
        if NSApp._cursorRectCursor() != nil {
            return
        }

        // The web process sends the cursor on every mouse move, and it is usually the one already showing.
        // Check that first, since the checks below ask the window server which window is under the mouse.
        let platformCursor = cursor.get()
        if NSCursor.current === platformCursor {
            return
        }

        guard let view, let window = windowOf(view) else {
            return
        }

        let mouseLocationInScreen = NSEvent.mouseLocation
        if window.windowNumber != NSWindow.windowNumber(at: mouseLocationInScreen, belowWindowWithWindowNumber: 0) {
            return
        }

        // The web process may have decided this cursor before the mouse moved off the web view onto
        // a sibling view in the same window. Without this guard, the late-arriving IPC would
        // override the sibling's cursor.
        let mouseLocationInWindow = window.convertPoint(fromScreen: mouseLocationInScreen)
        guard let hitView = hitViewAtWindowPointForSwift(window, mouseLocationInWindow), hitView.isDescendant(of: view) else {
            return
        }

        if impl.imageAnalysisOverlayViewHasCursorAtPoint(view.convert(mouseLocationInScreen, from: nil)) {
            return
        }

        platformCursor?.set()

        if isNone && (NSCursor.self as AnyObject).responds(to: #selector(NSCursor.hideUntilChanged)) {
            NSCursor.hideUntilChanged()
        }
    }
}

#endif // WTF_PLATFORM_MAC
