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
private import pal.spi.mac.NSSpellCheckerSPI
private import pal.spi.mac.NSTextInputContextSPI
import wtf

extension WebKit.WebViewImpl {
    private static let selectionPasteboardTypes = pasteboardTypes(WebKit.PasteboardTypes.forSelectionSingleton()).map(\.rawValue)

    // MARK: - Editing state

    @cxx
    @implementation
    func isEditable() -> Bool {
        protectedPage.isEditable()
    }

    private var nextResponderOfWebView: NSResponder? {
        unsafe protectedWebView?.nextResponder // Safety: copied out and retained at once
    }

    func validRequestorForSendAndReturnTypes(_ sendType: String?, _ returnType: String?) -> Any? {
        var isValidSendType = sendType == nil

        if let sendType {
            let editorState = protectedPage.editorState
            if editorState.selectionType != .None {
                if editorState.isInPlugin {
                    isValidSendType = sendType == Self.legacyStringPasteboardType.rawValue
                } else {
                    isValidSendType = Self.selectionPasteboardTypes.contains(sendType)
                }
            }
        }

        var isValidReturnType = false
        if returnType == nil {
            isValidReturnType = true
        } else if let returnType, Self.editingPasteboardTypes.contains(where: { $0.rawValue == returnType }),
            editorStateIsContentEditable()
        {
            // We can insert strings in any editable context.  We can insert other types, like images, only in rich edit contexts.
            isValidReturnType = isContentRichlyEditable() || returnType == Self.legacyStringPasteboardType.rawValue
        }

        if isValidSendType && isValidReturnType {
            return protectedWebView
        }
        let next = nextResponderOfWebView
        return next?
            .validRequestor(
                forSendType: sendType.map(NSPasteboard.PasteboardType.init(rawValue:)),
                returnType: returnType.map(NSPasteboard.PasteboardType.init(rawValue:))
            )
    }

    func centerSelectionInVisibleArea() {
        protectedPage.centerSelectionInVisibleArea()
    }

    @cxx
    @implementation
    func didBecomeEditable() {
        windowVisibilityObserver().get()?.enableObservingFontPanel()

        WebKit.WebViewImpl.dispatchOnMainRunLoopUnconditionallyForSwift {
            NSSpellChecker.shared._preflightChosenSpellServer()
        }
    }

    // MARK: - Selection

    func selectionDidChange() {
        updateFontManagerIfNeeded()
        if !isHandlingAcceptedCandidate {
            setSoftSpaceRange(NSRange(location: NSNotFound, length: 0))
        }
        #if HAVE_TOUCH_BAR
        updateTouchBar()
        if editorStateHasPostLayoutData() {
            requestCandidatesForSelectionIfNeeded()
        }
        #endif

        #if ENABLE_WRITING_TOOLS
        var alreadyNotifiedClient = false
        #endif

        if editorStateHasPostLayoutData() {
            #if HAVE_REDESIGNED_TEXT_CURSOR
            updateCursorAccessoryPlacement()
            #endif
            #if ENABLE_WRITING_TOOLS
            if shouldSendSelectionUpdatesForWritingToolsAffordance() {
                alreadyNotifiedClient = true
                inputContextForSelectionUpdates()?.textInputClientDidUpdateSelection()
            }
            #endif
        }

        #if HAVE_APPKIT_GESTURES_SUPPORT
        textSelectionController().get()?.selectionDidChange()
        #endif

        let view = protectedWebView

        #if ENABLE_WRITING_TOOLS
        let wantsCompleteWritingTools = isEditable() || configurationWritingToolsBehaviorForSwift() == .Complete
        if wantsCompleteWritingTools && !alreadyNotifiedClient {
            let rect = editorStateSelectionIsRange() ? editorStateSelectionBoundingRect() : WebCore.IntRect()
            let selectionRect = NSRect(rect)

            // The affordance will only show up if the selected range consists of >= 50 characters.
            Self.scheduleShowWritingToolsAffordanceForSwift(selectionRect, view)
        }
        #endif

        if let window = window(), window.firstResponder === view {
            if let inspectorBar = window.inspectorBar(), inspectorBar.isVisible {
                inspectorBar._update()
            }
        }

        view?._web_editorStateDidChange()

        lastEditorStateWasEditableOrRanged = editorStateIsEditableOrRanged()
    }

    #if HAVE_REDESIGNED_TEXT_CURSOR
    private func updateCursorAccessoryPlacement() {
        if !editorStateHasPostLayoutData() {
            return
        }

        guard let context = protectedWebView?._web_superInputContext() else {
            return
        }

        if textInputNotifications()?.caretType() == .Dictation {
            // The dictation cursor accessory should always be visible no matter what, since it is
            // the only prominent way a user can tell if dictation is active.
            context.showsCursorAccessories = true
            return
        }

        // Otherwise, the cursor accessory should be hidden if it will not show up in the correct position.
        context.showsCursorAccessories = !editorStateSelectionIsTransparentOrFullyClipped()
    }
    #endif

    // MARK: - Fonts

    func unionRectInVisibleSelectedRangeInScreen() -> NSRect {
        if protectedWebView == nil {
            return .zero
        }

        if protectedPage.editorState.selectionType == .None {
            return .zero
        }

        let page = protectedPage
        var selectionRect = page.selectionBoundingRectInRootViewCoordinates()
        if selectionRect.isEmpty() {
            return .zero
        }

        if !editorStateSelectionIsRange() && editorStateIsContentEditable() {
            selectionRect.setWidth(0)
        }

        return convertFromViewToScreen(NSRect(selectionRect))
    }

    func documentVisibleRectInScreen() -> NSRect {
        guard let view = protectedWebView else {
            return .zero
        }

        var visibleRect = WebCore.FloatRect(view.bounds)
        visibleRect.contract(pageObscuredContentInsetsForSwift())
        return convertFromViewToScreen(NSRect(visibleRect))
    }

    func changeFontColorFromSender(_ sender: Any?) {
        guard let object = sender as? NSObject, object.responds(to: Selector(("color"))),
            let color = (object as AnyObject).senderColor() as? NSColor
        else {
            return
        }

        if !editorStateIsContentEditable() || protectedPage.editorState.selectionType == .None {
            return
        }

        var changes = WebCore.FontAttributeChanges()
        changes.setForegroundColor(WebCore.colorFromCocoaColor(color))
        protectedPage.changeFontAttributes(consuming: changes)
    }

    func changeFontAttributesFromSender(_ sender: Any?) {
        if !editorStateIsContentEditable() || protectedPage.editorState.selectionType == .None {
            return
        }

        // A formatting style can carry a block intent, as in -[NSTextView changeAttributes:]. Its other attributes then
        // describe how the block looks, which the page's style sheet decides, so they are not applied inline.
        let page = protectedPage
        if WebCore.presentationIntentHTMLInterchangeEnabled(), let converter = sender as? NSObject,
            converter.responds(to: Selector(("convertAttributes:")))
        {
            let convertedAttributes = (converter as AnyObject).convertAttributes([:] as [String: Any])
            let intent = convertedAttributes[NSAttributedString.Key.presentationIntentAttributeName.rawValue] as? __NSPresentationIntent
            if let blockIntent = Optional(fromCxx: WebCore.BlockPresentationIntent.fromPresentationIntent(intent)) {
                page.applyBlockPresentationIntent(blockIntent)
                return
            }
        }

        page.changeFontAttributes(consuming: WebCore.computedFontAttributeChanges(NSFontManager.shared, sender))
    }

    func changeFontFromFontManager() {
        if !editorStateIsContentEditable() || protectedPage.editorState.selectionType == .None {
            return
        }

        protectedPage.changeFont(consuming: WebCore.computedFontChanges(NSFontManager.shared))
    }

    // MARK: - Services

    func showGuessPanel(_ sender: Any?) {
        let spellingPanel = NSSpellChecker.shared.spellingPanel
        if spellingPanel.isVisible {
            spellingPanel.orderOut(sender)
            return
        }

        protectedPage.advanceToNextMisspelling(true)
        spellingPanel.orderFront(sender)
    }

    // MARK: - Text checking

    func textCheckerStateContains(_ state: WebKit.TextCheckerState) -> Bool {
        WebKit.TextChecker.state().contains(state)
    }

    private func setTextCheckerState(_ state: WebKit.TextCheckerState, _ enabled: Bool, _ setEnabled: (Bool) -> Void) {
        if textCheckerStateContains(state) == enabled {
            return
        }

        setEnabled(enabled)
        WebKit.WebProcessPool.notifyProcessPoolsTextCheckerStateChanged()
    }

    private func toggleTextCheckerState(_ state: WebKit.TextCheckerState, _ setEnabled: (Bool) -> Void) {
        setTextCheckerState(state, !textCheckerStateContains(state), setEnabled)
    }

    @cxx
    @implementation
    func setContinuousSpellCheckingEnabled(_ enabled: Bool) {
        setTextCheckerState(.ContinuousSpellCheckingEnabled, enabled) { WebKit.TextChecker.setContinuousSpellCheckingEnabled($0) }
    }

    func toggleContinuousSpellChecking() {
        toggleTextCheckerState(.ContinuousSpellCheckingEnabled) { WebKit.TextChecker.setContinuousSpellCheckingEnabled($0) }
    }

    func isGrammarCheckingEnabled() -> Bool {
        textCheckerStateContains(.GrammarCheckingEnabled)
    }

    @cxx
    @implementation
    func setGrammarCheckingEnabled(_ flag: Bool) {
        setTextCheckerState(.GrammarCheckingEnabled, flag) { WebKit.TextChecker.setGrammarCheckingEnabled($0) }
    }

    func toggleGrammarChecking() {
        toggleTextCheckerState(.GrammarCheckingEnabled) { WebKit.TextChecker.setGrammarCheckingEnabled($0) }
    }

    func toggleAutomaticSpellingCorrection() {
        toggleTextCheckerState(.AutomaticSpellingCorrectionEnabled) { WebKit.TextChecker.setAutomaticSpellingCorrectionEnabled($0) }
    }

    func isAutomaticQuoteSubstitutionEnabled() -> Bool {
        textCheckerStateContains(.AutomaticQuoteSubstitutionEnabled)
    }

    func setAutomaticQuoteSubstitutionEnabled(_ flag: Bool) {
        setTextCheckerState(.AutomaticQuoteSubstitutionEnabled, flag) { WebKit.TextChecker.setAutomaticQuoteSubstitutionEnabled($0) }
    }

    func toggleAutomaticQuoteSubstitution() {
        toggleTextCheckerState(.AutomaticQuoteSubstitutionEnabled) { WebKit.TextChecker.setAutomaticQuoteSubstitutionEnabled($0) }
    }

    func isAutomaticDashSubstitutionEnabled() -> Bool {
        textCheckerStateContains(.AutomaticDashSubstitutionEnabled)
    }

    func setAutomaticDashSubstitutionEnabled(_ flag: Bool) {
        setTextCheckerState(.AutomaticDashSubstitutionEnabled, flag) { WebKit.TextChecker.setAutomaticDashSubstitutionEnabled($0) }
    }

    func toggleAutomaticDashSubstitution() {
        toggleTextCheckerState(.AutomaticDashSubstitutionEnabled) { WebKit.TextChecker.setAutomaticDashSubstitutionEnabled($0) }
    }

    func isAutomaticLinkDetectionEnabled() -> Bool {
        textCheckerStateContains(.AutomaticLinkDetectionEnabled)
    }

    func setAutomaticLinkDetectionEnabled(_ flag: Bool) {
        setTextCheckerState(.AutomaticLinkDetectionEnabled, flag) { WebKit.TextChecker.setAutomaticLinkDetectionEnabled($0) }
    }

    func toggleAutomaticLinkDetection() {
        toggleTextCheckerState(.AutomaticLinkDetectionEnabled) { WebKit.TextChecker.setAutomaticLinkDetectionEnabled($0) }
    }

    func isAutomaticTextReplacementEnabled() -> Bool {
        textCheckerStateContains(.AutomaticTextReplacementEnabled)
    }

    func setAutomaticTextReplacementEnabled(_ flag: Bool) {
        setTextCheckerState(.AutomaticTextReplacementEnabled, flag) { WebKit.TextChecker.setAutomaticTextReplacementEnabled($0) }
    }

    func toggleAutomaticTextReplacement() {
        toggleTextCheckerState(.AutomaticTextReplacementEnabled) { WebKit.TextChecker.setAutomaticTextReplacementEnabled($0) }
    }

    func isSmartListsEnabled() -> Bool {
        if !protectedPage.preferences().smartListsAvailable() {
            return false
        }

        return textCheckerStateContains(.SmartListsEnabled)
    }

    func setSmartListsEnabled(_ flag: Bool) {
        if !protectedPage.preferences().smartListsAvailable() {
            return
        }

        setTextCheckerState(.SmartListsEnabled, flag) { WebKit.TextChecker.setSmartListsEnabled($0) }
    }

    func toggleSmartLists() {
        if !protectedPage.preferences().smartListsAvailable() {
            return
        }

        toggleTextCheckerState(.SmartListsEnabled) { WebKit.TextChecker.setSmartListsEnabled($0) }
    }

    func uppercaseWord() {
        protectedPage.uppercaseWord()
    }

    func lowercaseWord() {
        protectedPage.lowercaseWord()
    }

    func capitalizeWord() {
        protectedPage.capitalizeWord()
    }

    @cxx
    @implementation
    func getTextCheckingTypes() -> UInt64 {
        var types: NSTextCheckingTypes = NSTextCheckingTypes(
            NSTextCheckingResult.CheckingType.spelling.rawValue | NSTextCheckingResult.CheckingType.replacement.rawValue
                | NSTextCheckingResult.CheckingType.correction.rawValue
        )
        #if HAVE_INLINE_PREDICTIONS
        if allowsInlinePredictions() {
            types |= NSTextCheckingTypes(NSTextCheckingTypeAppKitTemporary.nsTextCheckingTypeSingleCompletion.rawValue)

            #if HAVE_NS_TEXT_CHECKING_TYPE_MATH_COMPLETION
            types |= NSTextCheckingTypes(NSTextCheckingTypeAppKitTemporary.nsTextCheckingTypeMathCompletion.rawValue)
            #endif
        }
        #endif

        return types
    }

    // MARK: - Preferences

    private func updateNeedsViewFrameInWindowCoordinatesIfNeeded() {
        let needsViewFrameInWindowCoordinates = false

        if needsViewFrameInWindowCoordinates == self.needsViewFrameInWindowCoordinates {
            return
        }

        self.needsViewFrameInWindowCoordinates = needsViewFrameInWindowCoordinates
        if viewHasWindowForSwift() {
            updateWindowAndViewFrames()
        }
    }

    func preferencesDidChange() {
        updateNeedsViewFrameInWindowCoordinatesIfNeeded()

        #if HAVE_APPKIT_GESTURES_SUPPORT
        let gestureController = protectedAppKitGestureController()
        gestureController.get()?.preferencesDidChange()
        #endif

        #if ENABLE_AX_CUSTOM_COLOR_MODE
        updateAXCustomColorModeControlsVisibility()
        #endif
    }

    // MARK: - Content-relative child views

    @cxx
    @implementation
    func dismissContentRelativeChildWindowsWithAnimation(_ animate: Bool) {
        protectedWebView?._web_dismissContentRelativeChildWindows(withAnimation: animate)
    }

    func dismissContentRelativeChildWindowsWithAnimationFromViewOnly(_ animate: Bool) {
        // Calling _clearTextIndicatorWithAnimation here will win out over the animated clear in dismissContentRelativeChildWindowsFromViewOnly.
        // We can't invert these because clients can override (and have overridden) _dismissContentRelativeChildWindows, so it needs to be called.
        // For this same reason, this can't be moved to WebViewImpl without care.
        protectedWebView?._web_dismissContentRelativeChildWindows()
    }

    func dismissContentRelativeChildWindowsFromViewOnly() {
        let immediateActionController = immediateActionControllerForSwift().get()
        let hasActiveImmediateAction = immediateActionController?.hasActiveImmediateAction() ?? false

        // FIXME: We don't know which panel we are dismissing, it may not even be in the current page (see <rdar://problem/13875766>).
        if viewWindowIsKeyForSwift() || hasActiveImmediateAction {
            WebCore.DictionaryLookup.hidePopup()
            requestDataDetectorsBubbleClosureForSwift()
        }

        protectedPage.clearTextIndicatorWithAnimation(.FadeOut)

        immediateActionController?.dismissContentRelativeChildWindows()

        dismissCorrectionPanelIgnoredForSwift()

        #if HAVE_TRANSLATION_UI_SERVICES && ENABLE_CONTEXT_MENUS
        let popover = lastContextMenuTranslationPopover().get()
        setLastContextMenuTranslationPopover(nil)
        popover?.close()
        #endif

        #if HAVE_APPKIT_GESTURES_SUPPORT
        let gestureController = protectedAppKitGestureController()
        gestureController.get()?.cancelClickHighlight()
        #endif
    }

    @cxx
    @implementation
    func hasContentRelativeChildViews() -> Bool {
        #if ENABLE_WRITING_TOOLS
        return protectedWebView?._web_hasActiveIntelligenceTextEffects() ?? false
            || textAnimationTypeManagerForSwift().get()?.hasActiveTextAnimationType() ?? false
        #else
        return false
        #endif
    }

    @cxx
    @implementation
    func suppressContentRelativeChildViews(_ type: WebKit.WebViewImpl.ContentRelativeChildViewsSuppressionType) {
        if !hasContentRelativeChildViews() && inputContextForSelectionUpdates() == nil {
            return
        }

        updateContentRelativeViewsHysteresisForSwift(type)
    }

    @cxx
    @implementation
    func contentRelativeViewsHysteresisTimerFired(_ state: PAL.HysteresisState) {
        let started = state == .Started
        if hasContentRelativeChildViews() {
            if started {
                suppressContentRelativeChildViewsNow()
            } else {
                restoreContentRelativeChildViews()
            }
        }

        if contentRelativeViewsNeedToBeRepositioned != started {
            contentRelativeViewsNeedToBeRepositioned = started
            if !started {
                inputContextForSelectionUpdates()?.textInputClientDidUpdateSelection()
            }
        }
    }

    @cxx
    @implementation
    func pageScrollingHysteresisFired(_ state: PAL.HysteresisState) {
        guard let context = inputContext() else {
            return
        }

        switch state {
        case .Started:
            context.textInputClientWillStartScrollingOrZooming()
        case .Stopped:
            context.textInputClientDidEndScrollingOrZooming()
        @unknown default:
            break
        }
    }

    private func suppressContentRelativeChildViewsNow() {
        #if ENABLE_WRITING_TOOLS
        protectedWebView?._web_suppressContentRelativeChildViews()
        textAnimationTypeManagerForSwift().get()?.suppressTextAnimationType()
        #endif
    }

    private func restoreContentRelativeChildViews() {
        #if ENABLE_WRITING_TOOLS
        protectedWebView?._web_restoreContentRelativeChildViews()
        textAnimationTypeManagerForSwift().get()?.restoreTextAnimationType()
        #endif
    }

    static func hideWordDefinitionWindow() {
        WebCore.DictionaryLookup.hidePopup()
    }

    @cxx
    @implementation
    func setAllowsLinkPreview(_ allowsLinkPreview: Bool) {
        if self.allowsLinkPreview() == allowsLinkPreview {
            return
        }

        storeAllowsLinkPreview(allowsLinkPreview)

        let view = protectedWebView
        let recognizerPtr = immediateActionGestureRecognizer()
        let recognizer = recognizerPtr.get()
        if !allowsLinkPreview {
            if let recognizer {
                view?.removeGestureRecognizer(recognizer)
            }
        } else if let recognizer {
            view?.addGestureRecognizer(recognizer)
        }
    }

    @cxx
    @implementation
    func didChangeContentSize(_ newSize: CGSize) {
        #if ENABLE_HORIZONTAL_BANNER_VIEW_OVERLAYS
        if lastPageContentsSize != newSize {
            lastPageContentsSize = newSize
            updateWebContentDistancesFromEdges()
        }
        #endif
        protectedWebView?._web_didChangeContentSize(NSSize(width: newSize.width, height: newSize.height))
    }

    func setIgnoresAllEvents(_ ignoresAllEvents: Bool) {
        WebKit.LogChannel.MouseHandling().releaseLog
            .log(
                "[pageProxyID=\(self.protectedPage.identifier().toUInt64())] WebViewImpl::setIgnoresAllEvents:\(ignoresAllEvents ? 1 : 0)"
            )
        storeIgnoresAllEvents(ignoresAllEvents)
        setIgnoresNonWheelEvents(ignoresAllEvents)
    }

    // MARK: - Content editing

    func insertMultiRepresentationHEIC(_ data: Data, _ altText: String) {
        #if ENABLE_MULTI_REPRESENTATION_HEIC
        protectedPage.insertMultiRepresentationHEIC(data, altText)
        #endif
    }

    func setFocusedElementInputType(_ inputType: WebKit.InputType) {
        focusedElementInputType = inputType

        #if HAVE_TOUCH_BAR
        // If the editable elements have blurred, then we might need to get rid of the editing function bar.
        if !editableElementIsFocused() {
            updateTouchBar()
        }
        #endif
    }

    @cxx
    @implementation
    func editableElementIsFocused() -> Bool {
        switch focusedElementInputType {
        case .None, .Select:
            return false
        case .ContentEditable, .Text, .Password, .TextArea, .Search, .Email, .URL, .Phone, .Number, .NumberPad, .Date,
            .DateTimeLocal, .Month, .Week, .Time, .Drawing, .Color:
            return true
        @unknown default:
            return false
        }
    }

    // MARK: - Quick Look, Reveal and the text selection

    @cxx
    @implementation
    func acceptsPreviewPanelControl(_ panel: WebKit.RetainPtrQLPreviewPanel) -> Bool {
        #if ENABLE_IMAGE_ANALYSIS
        return hasQuickLookPreviewControllerForSwift()
        #else
        return false
        #endif
    }

    @cxx
    @implementation
    func beginPreviewPanelControl(_ panel: WebKit.RetainPtrQLPreviewPanel) {
        protectedPage.beginPreviewPanelControl(panel.get())
    }

    @cxx
    @implementation
    func endPreviewPanelControl(_ panel: WebKit.RetainPtrQLPreviewPanel) {
        protectedPage.endPreviewPanelControl(panel.get())
    }

    #if ENABLE_REVEAL
    func didFinishPresentation(_ presenter: WKRevealItemPresenter) {
        if presenter === revealItemPresenter {
            revealItemPresenter = nil
        }
    }
    #endif

    #if HAVE_APPKIT_GESTURES_SUPPORT
    @cxx
    @implementation
    func setUpGestureController() {
        protectedAppKitGestureController().get()?.setUp()
    }

    @cxx
    @implementation
    func beginSuppressingSingleClickGestureForTextSelection() {
        protectedAppKitGestureController().get()?.beginSuppressingSingleClickGestureForTextSelection()
    }

    @cxx
    @implementation
    func endSuppressingSingleClickGestureForTextSelection() {
        protectedAppKitGestureController().get()?.endSuppressingSingleClickGestureForTextSelection()
    }

    @cxx
    @implementation
    func addTextSelectionManager() {
        textSelectionController().get()?.addTextSelectionManager()
    }

    func isTextSelectedAtPoint(_ point: NSPoint) -> Bool {
        textSelectionController().get()?.isTextSelected(atPoint: point) ?? false
    }
    #endif
}

#if HAVE_APPKIT_GESTURES_SUPPORT
@_expose(Cxx)
@used
nonisolated func webViewImplSetTextSelectionDragGesture(
    _ controller: WKAppKitGestureController?,
    _ gesture: NSGestureRecognizer?,
    _ completionHandler: @escaping @MainActor @Sendable (NSDraggingSession?) -> Void
) {
    MainActor.assumeIsolated {
        controller?.setTextSelectionDragGesture(gesture, completionHandler: completionHandler)
    }
}

@_expose(Cxx)
@used
nonisolated func webViewImplInstallClickHighlightView(
    _ view: NSView?,
    _ highlightView: NSView?,
    _ layerHostingView: NSView?
) {
    MainActor.assumeIsolated {
        if let highlightView {
            view?.addSubview(highlightView, positioned: .above, relativeTo: layerHostingView)
        }
    }
}
#endif

#endif // WTF_PLATFORM_MAC
