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
private import WebCore_Private
internal import WebCore
import wtf
private import pal.spi.mac.NSViewSPI
private import pal.spi.mac.NSTextFinderSPI

// FIXME: Move WKWebView's `_impl` and `_page` instance variables to Swift when WKWebView's stored properties are declared in Swift.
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

    private var owningWindow: NSWindow? {
        unsafe window // Safety: copied out and retained at once
    }

    private func obscuredTopInset(_ page: WebKit.WebPageProxy) -> Float {
        #if compiler(>=6.2) && hasFeature(ImportUnsafeCxxMethodsAsAlwaysUnsafe)
        unsafe page.obscuredContentInsets().pointee.top().pointee // Safety: copied out while the caller holds the page
        #else
        unsafe page.__obscuredContentInsetsUnsafe().pointee.__topUnsafe().pointee // Safety: copied out while the caller holds the page
        #endif
    }

    fileprivate func executeEditCommand(_ command: Selector) {
        impl.executeEditCommandForSelector(command, WTF.String())
    }
}

// FIXME: Remove this when converting a non-`Sendable` C++ reference to `any Sendable` is an error, not a warning.
// swift-format-ignore: AvoidRetroactiveConformances
@available(*, unavailable)
extension WebKit.WebViewImpl: @retroactive Sendable {}

@MainActor
private var hasLoggedSetDrawsTransparentBackgroundDeprecation = false

@objc(WKImplementationMac)
@implementation
extension WKWebView {
    // MARK: - NSView overrides

    public override var acceptsFirstResponder: Bool {
        impl.acceptsFirstResponder()
    }

    public override func becomeFirstResponder() -> Bool {
        impl.becomeFirstResponder()
    }

    public override func resignFirstResponder() -> Bool {
        impl.resignFirstResponder()
    }

    public override func viewWillStartLiveResize() {
        impl.viewWillStartLiveResize()
    }

    public override func viewDidEndLiveResize() {
        impl.viewDidEndLiveResize()
    }

    nonisolated public override var isFlipped: Bool {
        true
    }

    public override func prepareContent(in rect: NSRect) {
        impl.prepareContentInRect(rect)
    }

    @objc(_holdWindowResizeSnapshotIfNeeded)
    func _holdWindowResizeSnapshotIfNeeded() -> Bool {
        #if HAVE_NSWINDOW_SNAPSHOT_READINESS_HANDLER
        if _hasWindowSnapshotReadinessHandler() {
            return false
        }

        guard let window = owningWindow else {
            return false
        }

        guard let page = WebKit.implForWebView(self)?.pageForSwift() else {
            return false
        }

        if !page.legacyMainFrameProcess().isResponsive() {
            return false
        }

        if page.isSuspended() {
            return false
        }

        if isHidden {
            return false
        }

        let handler = window._holdResizeSnapshot(withReason: "full screen")
        _setWindowSnapshotReadinessHandler(handler)
        if handler == nil {
            return false
        }

        let selfAddress = String(UInt(bitPattern: ObjectIdentifier(self)), radix: 16)
        WebKit.LogChannel.ViewState().releaseLog
            .log(
                "0x\(selfAddress, privacy: .public) - [pageProxyID=\(page.identifier().toUInt64()), webPageID=\(page.webPageIDInMainFrameProcess().toUInt64()), PID=\(page.legacyMainFrameProcessID())] Began holding window resize snapshot for window full screen"
            )
        return true
        #else
        return false
        #endif
    }

    @objc(_doWindowSnapshotReadinessUpdate)
    func _doWindowSnapshotReadinessUpdate() {
        #if HAVE_NSWINDOW_SNAPSHOT_READINESS_HANDLER
        perform(#selector(_invalidateWindowSnapshotReadinessHandler), with: nil, afterDelay: 1)
        _do(afterNextPresentationUpdate: { [weak self] in
            guard let self else {
                return
            }

            NSObject.cancelPreviousPerformRequests(
                withTarget: self,
                selector: #selector(_invalidateWindowSnapshotReadinessHandler),
                object: nil
            )
            _invalidateWindowSnapshotReadinessHandler()
        })
        #endif // HAVE(NSWINDOW_SNAPSHOT_READINESS_HANDLER)
    }

    public override func setFrameSize(_ size: NSSize) {
        let didCreateWindowSnapshotReadinessHandler = _holdWindowResizeSnapshotIfNeeded()

        super.setFrameSize(size)
        if let impl = WebKit.implForWebView(self) {
            impl.setFrameSize(size)
        }

        _recalculateViewportSizesForCurrentViewportInsets()

        if didCreateWindowSnapshotReadinessHandler {
            _doWindowSnapshotReadinessUpdate()
        }
    }

    #if HAVE_APPKIT_GESTURES_SUPPORT
    public override func _gestureRecognizersViewConfigForMouseEmulation() -> _NSMouseEmulationGestureConfig {
        0
    }

    public override func _hitTestToBlockWindowResizing(
        forResizeDirection direction: NSWindow.FrameResizePosition,
        context: NSHitTestContext
    ) -> NSView? {
        if context.source == .touch, let impl = WebKit.implForWebView(self), impl.isPointInScrollbar(convert(context.point, from: nil)) {
            return self
        }

        return super._hitTestToBlockWindowResizing(forResizeDirection: direction, context: context)
    }
    #endif // HAVE(APPKIT_GESTURES_SUPPORT)

    // MARK: - macOS IBAction/NSResponder

    @objc
    func alignCenter(_ sender: Any?) { executeEditCommand(#selector(alignCenter(_:))) }
    @objc
    func alignJustified(_ sender: Any?) { executeEditCommand(#selector(alignJustified(_:))) }
    @objc
    func alignLeft(_ sender: Any?) { executeEditCommand(#selector(alignLeft(_:))) }
    @objc
    func alignRight(_ sender: Any?) { executeEditCommand(#selector(alignRight(_:))) }
    @objc(copy:)
    final func copy(_ sender: Any?) { executeEditCommand(#selector(copy(_:))) }
    @objc
    func copyFont(_ sender: Any?) { executeEditCommand(#selector(copyFont(_:))) }
    @objc(cut:)
    final func cut(_ sender: Any?) { executeEditCommand(#selector(cut(_:))) }
    @objc(delete:)
    final func delete(_ sender: Any?) { executeEditCommand(#selector(delete(_:))) }
    public override func deleteBackward(_ sender: Any?) { executeEditCommand(#selector(deleteBackward(_:))) }
    public override func deleteBackwardByDecomposingPreviousCharacter(_ sender: Any?) {
        executeEditCommand(#selector(deleteBackwardByDecomposingPreviousCharacter(_:)))
    }
    public override func deleteForward(_ sender: Any?) { executeEditCommand(#selector(deleteForward(_:))) }
    public override func deleteToBeginningOfLine(_ sender: Any?) { executeEditCommand(#selector(deleteToBeginningOfLine(_:))) }
    public override func deleteToBeginningOfParagraph(_ sender: Any?) {
        executeEditCommand(#selector(deleteToBeginningOfParagraph(_:)))
    }
    public override func deleteToEndOfLine(_ sender: Any?) { executeEditCommand(#selector(deleteToEndOfLine(_:))) }
    public override func deleteToEndOfParagraph(_ sender: Any?) { executeEditCommand(#selector(deleteToEndOfParagraph(_:))) }
    public override func deleteToMark(_ sender: Any?) { executeEditCommand(#selector(deleteToMark(_:))) }
    public override func deleteWordBackward(_ sender: Any?) { executeEditCommand(#selector(deleteWordBackward(_:))) }
    public override func deleteWordForward(_ sender: Any?) { executeEditCommand(#selector(deleteWordForward(_:))) }
    @objc(ignoreSpelling:)
    final func ignoreSpelling(_ sender: Any?) { executeEditCommand(#selector(ignoreSpelling(_:))) }
    public override func indent(_ sender: Any?) { executeEditCommand(#selector(indent(_:))) }
    public override func insertBacktab(_ sender: Any?) { executeEditCommand(#selector(insertBacktab(_:))) }
    public override func insertLineBreak(_ sender: Any?) { executeEditCommand(#selector(insertLineBreak(_:))) }
    public override func insertNewline(_ sender: Any?) { executeEditCommand(#selector(insertNewline(_:))) }
    public override func insertNewlineIgnoringFieldEditor(_ sender: Any?) {
        executeEditCommand(#selector(insertNewlineIgnoringFieldEditor(_:)))
    }
    public override func insertParagraphSeparator(_ sender: Any?) { executeEditCommand(#selector(insertParagraphSeparator(_:))) }
    public override func insertTab(_ sender: Any?) { executeEditCommand(#selector(insertTab(_:))) }
    public override func insertTabIgnoringFieldEditor(_ sender: Any?) {
        executeEditCommand(#selector(insertTabIgnoringFieldEditor(_:)))
    }
    public override func makeTextWritingDirectionLeftToRight(_ sender: Any?) {
        executeEditCommand(#selector(makeTextWritingDirectionLeftToRight(_:)))
    }
    public override func makeTextWritingDirectionNatural(_ sender: Any?) {
        executeEditCommand(#selector(makeTextWritingDirectionNatural(_:)))
    }
    public override func makeTextWritingDirectionRightToLeft(_ sender: Any?) {
        executeEditCommand(#selector(makeTextWritingDirectionRightToLeft(_:)))
    }
    public override func moveBackward(_ sender: Any?) { executeEditCommand(#selector(moveBackward(_:))) }
    public override func moveBackwardAndModifySelection(_ sender: Any?) {
        executeEditCommand(#selector(moveBackwardAndModifySelection(_:)))
    }
    public override func moveDown(_ sender: Any?) { executeEditCommand(#selector(moveDown(_:))) }
    public override func moveDownAndModifySelection(_ sender: Any?) {
        executeEditCommand(#selector(moveDownAndModifySelection(_:)))
    }
    public override func moveForward(_ sender: Any?) { executeEditCommand(#selector(moveForward(_:))) }
    public override func moveForwardAndModifySelection(_ sender: Any?) {
        executeEditCommand(#selector(moveForwardAndModifySelection(_:)))
    }
    public override func moveLeft(_ sender: Any?) { executeEditCommand(#selector(moveLeft(_:))) }
    public override func moveLeftAndModifySelection(_ sender: Any?) {
        executeEditCommand(#selector(moveLeftAndModifySelection(_:)))
    }
    public override func moveParagraphBackwardAndModifySelection(_ sender: Any?) {
        executeEditCommand(#selector(moveParagraphBackwardAndModifySelection(_:)))
    }
    public override func moveParagraphForwardAndModifySelection(_ sender: Any?) {
        executeEditCommand(#selector(moveParagraphForwardAndModifySelection(_:)))
    }
    public override func moveRight(_ sender: Any?) { executeEditCommand(#selector(moveRight(_:))) }
    public override func moveRightAndModifySelection(_ sender: Any?) {
        executeEditCommand(#selector(moveRightAndModifySelection(_:)))
    }
    public override func moveToBeginningOfDocument(_ sender: Any?) { executeEditCommand(#selector(moveToBeginningOfDocument(_:))) }
    public override func moveToBeginningOfDocumentAndModifySelection(_ sender: Any?) {
        executeEditCommand(#selector(moveToBeginningOfDocumentAndModifySelection(_:)))
    }
    public override func moveToBeginningOfLine(_ sender: Any?) { executeEditCommand(#selector(moveToBeginningOfLine(_:))) }
    public override func moveToBeginningOfLineAndModifySelection(_ sender: Any?) {
        executeEditCommand(#selector(moveToBeginningOfLineAndModifySelection(_:)))
    }
    public override func moveToBeginningOfParagraph(_ sender: Any?) {
        executeEditCommand(#selector(moveToBeginningOfParagraph(_:)))
    }
    public override func moveToBeginningOfParagraphAndModifySelection(_ sender: Any?) {
        executeEditCommand(#selector(moveToBeginningOfParagraphAndModifySelection(_:)))
    }
    @objc(moveToBeginningOfSentence:)
    final func moveToBeginningOfSentence(_ sender: Any?) {
        executeEditCommand(#selector(moveToBeginningOfSentence(_:)))
    }
    @objc(moveToBeginningOfSentenceAndModifySelection:)
    final func moveToBeginningOfSentenceAndModifySelection(_ sender: Any?) {
        executeEditCommand(#selector(moveToBeginningOfSentenceAndModifySelection(_:)))
    }
    public override func moveToEndOfDocument(_ sender: Any?) { executeEditCommand(#selector(moveToEndOfDocument(_:))) }
    public override func moveToEndOfDocumentAndModifySelection(_ sender: Any?) {
        executeEditCommand(#selector(moveToEndOfDocumentAndModifySelection(_:)))
    }
    public override func moveToEndOfLine(_ sender: Any?) { executeEditCommand(#selector(moveToEndOfLine(_:))) }
    public override func moveToEndOfLineAndModifySelection(_ sender: Any?) {
        executeEditCommand(#selector(moveToEndOfLineAndModifySelection(_:)))
    }
    public override func moveToEndOfParagraph(_ sender: Any?) { executeEditCommand(#selector(moveToEndOfParagraph(_:))) }
    public override func moveToEndOfParagraphAndModifySelection(_ sender: Any?) {
        executeEditCommand(#selector(moveToEndOfParagraphAndModifySelection(_:)))
    }
    @objc(moveToEndOfSentence:)
    final func moveToEndOfSentence(_ sender: Any?) { executeEditCommand(#selector(moveToEndOfSentence(_:))) }
    @objc(moveToEndOfSentenceAndModifySelection:)
    final func moveToEndOfSentenceAndModifySelection(_ sender: Any?) {
        executeEditCommand(#selector(moveToEndOfSentenceAndModifySelection(_:)))
    }
    public override func moveToLeftEndOfLine(_ sender: Any?) { executeEditCommand(#selector(moveToLeftEndOfLine(_:))) }
    public override func moveToLeftEndOfLineAndModifySelection(_ sender: Any?) {
        executeEditCommand(#selector(moveToLeftEndOfLineAndModifySelection(_:)))
    }
    public override func moveToRightEndOfLine(_ sender: Any?) { executeEditCommand(#selector(moveToRightEndOfLine(_:))) }
    public override func moveToRightEndOfLineAndModifySelection(_ sender: Any?) {
        executeEditCommand(#selector(moveToRightEndOfLineAndModifySelection(_:)))
    }
    public override func moveUp(_ sender: Any?) { executeEditCommand(#selector(moveUp(_:))) }
    public override func moveUpAndModifySelection(_ sender: Any?) { executeEditCommand(#selector(moveUpAndModifySelection(_:))) }
    public override func moveWordBackward(_ sender: Any?) { executeEditCommand(#selector(moveWordBackward(_:))) }
    public override func moveWordBackwardAndModifySelection(_ sender: Any?) {
        executeEditCommand(#selector(moveWordBackwardAndModifySelection(_:)))
    }
    public override func moveWordForward(_ sender: Any?) { executeEditCommand(#selector(moveWordForward(_:))) }
    public override func moveWordForwardAndModifySelection(_ sender: Any?) {
        executeEditCommand(#selector(moveWordForwardAndModifySelection(_:)))
    }
    public override func moveWordLeft(_ sender: Any?) { executeEditCommand(#selector(moveWordLeft(_:))) }
    public override func moveWordLeftAndModifySelection(_ sender: Any?) {
        executeEditCommand(#selector(moveWordLeftAndModifySelection(_:)))
    }
    public override func moveWordRight(_ sender: Any?) { executeEditCommand(#selector(moveWordRight(_:))) }
    public override func moveWordRightAndModifySelection(_ sender: Any?) {
        executeEditCommand(#selector(moveWordRightAndModifySelection(_:)))
    }
    @objc(outdent:)
    final func outdent(_ sender: Any?) { executeEditCommand(#selector(outdent(_:))) }
    public override func pageDown(_ sender: Any?) { executeEditCommand(#selector(pageDown(_:))) }
    public override func pageDownAndModifySelection(_ sender: Any?) {
        executeEditCommand(#selector(pageDownAndModifySelection(_:)))
    }
    public override func pageUp(_ sender: Any?) { executeEditCommand(#selector(pageUp(_:))) }
    public override func pageUpAndModifySelection(_ sender: Any?) { executeEditCommand(#selector(pageUpAndModifySelection(_:))) }
    @objc
    func paste(_ sender: Any?) { executeEditCommand(#selector(paste(_:))) }
    @objc(pasteAsPlainText:)
    final func pasteAsPlainText(_ sender: Any?) { executeEditCommand(#selector(pasteAsPlainText(_:))) }
    public override func scrollPageDown(_ sender: Any?) { executeEditCommand(#selector(scrollPageDown(_:))) }
    public override func scrollPageUp(_ sender: Any?) { executeEditCommand(#selector(scrollPageUp(_:))) }
    @objc
    func pasteFont(_ sender: Any?) { executeEditCommand(#selector(pasteFont(_:))) }
    public override func scrollLineDown(_ sender: Any?) { executeEditCommand(#selector(scrollLineDown(_:))) }
    public override func scrollLineUp(_ sender: Any?) { executeEditCommand(#selector(scrollLineUp(_:))) }
    public override func scrollToBeginningOfDocument(_ sender: Any?) {
        executeEditCommand(#selector(scrollToBeginningOfDocument(_:)))
    }
    public override func scrollToEndOfDocument(_ sender: Any?) { executeEditCommand(#selector(scrollToEndOfDocument(_:))) }
    public override func selectAll(_ sender: Any?) { executeEditCommand(#selector(selectAll(_:))) }
    public override func selectLine(_ sender: Any?) { executeEditCommand(#selector(selectLine(_:))) }
    public override func selectParagraph(_ sender: Any?) { executeEditCommand(#selector(selectParagraph(_:))) }
    @objc(selectSentence:)
    final func selectSentence(_ sender: Any?) { executeEditCommand(#selector(selectSentence(_:))) }
    public override func selectToMark(_ sender: Any?) { executeEditCommand(#selector(selectToMark(_:))) }
    public override func selectWord(_ sender: Any?) { executeEditCommand(#selector(selectWord(_:))) }
    public override func setMark(_ sender: Any?) { executeEditCommand(#selector(setMark(_:))) }
    @objc(subscript:)
    final func `subscript`(_ sender: Any?) { executeEditCommand(#selector(`subscript`(_:))) }
    @objc
    func superscript(_ sender: Any?) { executeEditCommand(#selector(superscript(_:))) }
    public override func swapWithMark(_ sender: Any?) { executeEditCommand(#selector(swapWithMark(_:))) }
    @objc
    func takeFindStringFromSelection(_ sender: Any?) {
        executeEditCommand(#selector(takeFindStringFromSelection(_:)))
    }
    public override func transpose(_ sender: Any?) { executeEditCommand(#selector(transpose(_:))) }
    @objc(underline:)
    final func underline(_ sender: Any?) { executeEditCommand(#selector(underline(_:))) }
    @objc
    func unscript(_ sender: Any?) { executeEditCommand(#selector(unscript(_:))) }
    public override func yank(_ sender: Any?) { executeEditCommand(#selector(yank(_:))) }
    @objc(yankAndSelect:)
    final func yankAndSelect(_ sender: Any?) { executeEditCommand(#selector(yankAndSelect(_:))) }

    public override func centerSelectionInVisibleArea(_ sender: Any?) {
        impl.centerSelectionInVisibleArea()
    }

    public override func validRequestor(
        forSendType sendType: NSPasteboard.PasteboardType?,
        returnType: NSPasteboard.PasteboardType?
    )
        -> Any?
    {
        impl.validRequestorForSendAndReturnTypes(sendType?.rawValue, returnType?.rawValue)
    }

    @objc(startSpeaking:)
    final func startSpeaking(_ sender: Any?) {
        impl.startSpeaking()
    }

    @objc(stopSpeaking:)
    final func stopSpeaking(_ sender: Any?) {
        impl.stopSpeaking(sender)
    }

    @objc(showGuessPanel:)
    final func showGuessPanel(_ sender: Any?) {
        impl.showGuessPanel(sender)
    }

    @objc
    func checkSpelling(_ sender: Any?) {
        impl.checkSpelling()
    }

    @objc
    func changeSpelling(_ sender: Any?) {
        impl.changeSpelling(sender)
    }

    @objc
    func toggleContinuousSpellChecking(_ sender: Any?) {
        impl.toggleContinuousSpellChecking()
    }

    @objc
    func isGrammarCheckingEnabled() -> Bool {
        impl.isGrammarCheckingEnabled()
    }

    @objc
    func setGrammarCheckingEnabled(_ flag: Bool) {
        impl.setGrammarCheckingEnabled(flag)
    }

    @objc(toggleGrammarChecking:)
    final func toggleGrammarChecking(_ sender: Any?) {
        impl.toggleGrammarChecking()
    }

    @objc
    func toggleAutomaticSpellingCorrection(_ sender: Any?) {
        impl.toggleAutomaticSpellingCorrection()
    }

    @objc(orderFrontSubstitutionsPanel:)
    final func orderFrontSubstitutionsPanel(_ sender: Any?) {
        impl.orderFrontSubstitutionsPanel(sender)
    }

    @objc
    func toggleSmartInsertDelete(_ sender: Any?) {
        impl.toggleSmartInsertDelete()
    }

    @objc
    func isAutomaticQuoteSubstitutionEnabled() -> Bool {
        impl.isAutomaticQuoteSubstitutionEnabled()
    }

    @objc
    func setAutomaticQuoteSubstitutionEnabled(_ flag: Bool) {
        impl.setAutomaticQuoteSubstitutionEnabled(flag)
    }

    @objc(toggleAutomaticQuoteSubstitution:)
    final func toggleAutomaticQuoteSubstitution(_ sender: Any?) {
        impl.toggleAutomaticQuoteSubstitution()
    }

    @objc(isAutomaticDashSubstitutionEnabled)
    final func isAutomaticDashSubstitutionEnabled() -> Bool {
        impl.isAutomaticDashSubstitutionEnabled()
    }

    @objc(setAutomaticDashSubstitutionEnabled:)
    final func setAutomaticDashSubstitutionEnabled(_ flag: Bool) {
        impl.setAutomaticDashSubstitutionEnabled(flag)
    }

    @objc(toggleAutomaticDashSubstitution:)
    final func toggleAutomaticDashSubstitution(_ sender: Any?) {
        impl.toggleAutomaticDashSubstitution()
    }

    @objc(isAutomaticLinkDetectionEnabled)
    final func isAutomaticLinkDetectionEnabled() -> Bool {
        impl.isAutomaticLinkDetectionEnabled()
    }

    @objc(setAutomaticLinkDetectionEnabled:)
    final func setAutomaticLinkDetectionEnabled(_ flag: Bool) {
        impl.setAutomaticLinkDetectionEnabled(flag)
    }

    @objc(toggleAutomaticLinkDetection:)
    final func toggleAutomaticLinkDetection(_ sender: Any?) {
        impl.toggleAutomaticLinkDetection()
    }

    @objc(isAutomaticTextReplacementEnabled)
    final func isAutomaticTextReplacementEnabled() -> Bool {
        impl.isAutomaticTextReplacementEnabled()
    }

    @objc(setAutomaticTextReplacementEnabled:)
    final func setAutomaticTextReplacementEnabled(_ flag: Bool) {
        impl.setAutomaticTextReplacementEnabled(flag)
    }

    @objc(toggleAutomaticTextReplacement:)
    final func toggleAutomaticTextReplacement(_ sender: Any?) {
        impl.toggleAutomaticTextReplacement()
    }

    public override func uppercaseWord(_ sender: Any?) {
        impl.uppercaseWord()
    }

    public override func lowercaseWord(_ sender: Any?) {
        impl.lowercaseWord()
    }

    public override func capitalizeWord(_ sender: Any?) {
        impl.capitalizeWord()
    }

    @objc(_wantsKeyDownForEvent:)
    final func _wantsKeyDown(for event: NSEvent) -> Bool {
        WebKit.WebViewImpl.wantsKeyDownForEvent(event)
    }

    public override func scrollWheel(with event: NSEvent) {
        impl.scrollWheel(event)
    }

    public override func swipe(with event: NSEvent) {
        impl.swipeWithEvent(event)
    }

    public override func mouseDown(with event: NSEvent) {
        impl.mouseDown(event, .Default)
    }

    public override func mouseUp(with event: NSEvent) {
        impl.mouseUp(event, .Default)
    }

    public override func mouseDragged(with event: NSEvent) {
        impl.mouseDragged(event, .Default)
    }

    public override func otherMouseDown(with event: NSEvent) {
        impl.otherMouseDown(event)
    }

    public override func otherMouseDragged(with event: NSEvent) {
        impl.otherMouseDragged(event)
    }

    public override func otherMouseUp(with event: NSEvent) {
        impl.otherMouseUp(event)
    }

    public override func rightMouseDown(with event: NSEvent) {
        impl.rightMouseDown(event)
    }

    public override func rightMouseDragged(with event: NSEvent) {
        impl.rightMouseDragged(event)
    }

    public override func rightMouseUp(with event: NSEvent) {
        impl.rightMouseUp(event)
    }

    public override func pressureChange(with event: NSEvent) {
        impl.pressureChangeWithEvent(event)
    }

    public override func acceptsFirstMouse(for event: NSEvent?) -> Bool {
        impl.acceptsFirstMouse(event)
    }

    public override func shouldDelayWindowOrdering(for event: NSEvent) -> Bool {
        impl.shouldDelayWindowOrderingForEvent(event)
    }

    public override func doCommand(by selector: Selector) {
        impl.doCommandBySelector(selector)
    }

    public override var inputContext: NSTextInputContext? {
        guard let impl = WebKit.implForWebView(self) else {
            return nil
        }
        return impl.inputContext()
    }

    public override func performKeyEquivalent(with event: NSEvent) -> Bool {
        impl.performKeyEquivalent(event)
    }

    public override func keyUp(with theEvent: NSEvent) {
        impl.keyUp(theEvent)
    }

    public override func keyDown(with theEvent: NSEvent) {
        impl.keyDown(theEvent)
    }

    public override func flagsChanged(with theEvent: NSEvent) {
        impl.flagsChanged(theEvent)
    }

    func insertText(_ string: Any, replacementRange: NSRange) {
        impl.insertText(string, replacementRange)
    }

    func setMarkedText(_ string: Any, selectedRange newSelectedRange: NSRange, replacementRange: NSRange) {
        impl.setMarkedText(string, newSelectedRange, replacementRange)
    }

    func unmarkText() {
        impl.unmarkText()
    }

    func selectedRange() -> NSRange {
        impl.selectedRange()
    }

    func hasMarkedText() -> Bool {
        impl.hasMarkedText()
    }

    func markedRange() -> NSRange {
        impl.markedRange()
    }

    @objc(characterIndexForPoint:)
    func characterIndex(for thePoint: NSPoint) -> UInt {
        impl.characterIndexForPoint(thePoint)
    }

    func validAttributesForMarkedText() -> [NSAttributedString.Key] {
        impl.validAttributesForMarkedTextSingleton()
    }

    @objc(insertTextPlaceholderWithSize:completionHandler:)
    func insertTextPlaceholder(with size: CGSize, completionHandler: @escaping @Sendable (NSTextPlaceholder?) -> Void) {
        impl.insertTextPlaceholderWithSize(size, completionHandler)
    }

    @objc(removeTextPlaceholder:willInsertText:completionHandler:)
    func remove(
        _ placeholder: NSTextPlaceholder?,
        willInsertText: Bool,
        completionHandler: @escaping @Sendable () -> Void
    ) {
        impl.removeTextPlaceholder(placeholder, willInsertText, completionHandler)
    }

    @objc(typingAttributesWithCompletionHandler:)
    func typingAttributes(completionHandler completion: @escaping @Sendable ([Swift.String: Any]?) -> Void) {
        impl.typingAttributesWithCompletionHandler(completion)
    }

    @objc(selectedRangeWithCompletionHandler:)
    func selectedRange(completionHandler completionHandlerPtr: @escaping @Sendable (NSRange) -> Void) {
        impl.selectedRangeWithCompletionHandler(completionHandlerPtr)
    }

    @objc(markedRangeWithCompletionHandler:)
    func markedRange(completionHandler completionHandlerPtr: @escaping @Sendable (NSRange) -> Void) {
        impl.markedRangeWithCompletionHandler(completionHandlerPtr)
    }

    @objc(hasMarkedTextWithCompletionHandler:)
    func hasMarkedText(completionHandler completionHandlerPtr: @escaping @Sendable (Bool) -> Void) {
        impl.hasMarkedTextWithCompletionHandler(completionHandlerPtr)
    }

    @objc(isMarkedTextRequiredForCompositionWithCompletionHandler:)
    func isMarkedTextRequiredForComposition(completionHandler completionHandlerPtr: @escaping @Sendable (Bool) -> Void) {
        impl.isMarkedTextRequiredForCompositionWithCompletionHandler(completionHandlerPtr)
    }

    @objc(attributedSubstringForProposedRange:completionHandler:)
    func attributedSubstring(
        forProposedRange nsRange: NSRange,
        completionHandler completionHandlerPtr: @escaping @Sendable (NSAttributedString?, NSRange) -> Void
    ) {
        impl.attributedSubstringForProposedRange(nsRange, completionHandlerPtr)
    }

    // FIXME: actually return valid information.
    // rdar://130702677
    @objc(unionRectForCharacterRange:completionHandler:)
    func unionRect(forCharacterRange range: NSRange, completionHandler: @escaping @Sendable (NSRect) -> Void) {
        completionHandler(.zero)
    }

    @objc(firstRectForCharacterRange:completionHandler:)
    func firstRect(
        forCharacterRange theRange: NSRange,
        completionHandler completionHandlerPtr: @escaping @Sendable (NSRect, NSRange) -> Void
    ) {
        impl.firstRectForCharacterRange(theRange, completionHandlerPtr)
    }

    @objc(characterIndexForPoint:completionHandler:)
    func characterIndex(for thePoint: NSPoint, completionHandler completionHandlerPtr: @escaping @Sendable (Int) -> Void) {
        impl.characterIndexForPoint(thePoint) { completionHandlerPtr(Int(bitPattern: $0)) }
    }

    var unionRectInVisibleSelectedRange: NSRect {
        impl.unionRectInVisibleSelectedRangeInScreen()
    }

    var documentVisibleRect: NSRect {
        impl.documentVisibleRectInScreen()
    }

    public override func showContextMenuForSelection(_ sender: Any?) {
        page.handleContextMenuKeyEvent()
    }

    #if ENABLE_WRITING_TOOLS

    public override func showWritingTools(_ sender: Any?) {
        let tag =
            sender.map { object in
                guard let tag = (object as AnyObject).tag as Int? else {
                    preconditionFailure("The sender does not answer -tag")
                }
                return tag
            } ?? 0
        impl.showWritingTools(tag == -1 ? .index : WebKit.WebViewImpl.requestedToolFromTag(tag))
    }

    @objc
    func allowsWritingToolsAffordance() -> Bool {
        impl.shouldAllowWritingToolsAffordance()
    }

    #endif // ENABLE(WRITING_TOOLS)

    #if ENABLE_DRAG_SUPPORT
    @discardableResult
    public override func draggingEntered(_ draggingInfo: any NSDraggingInfo) -> NSDragOperation {
        impl.draggingEntered(draggingInfo)
    }

    @discardableResult
    public override func draggingUpdated(_ draggingInfo: any NSDraggingInfo) -> NSDragOperation {
        impl.draggingUpdated(draggingInfo)
    }

    public override func draggingExited(_ draggingInfo: (any NSDraggingInfo)?) {
        impl.draggingExited(draggingInfo)
    }

    public override func prepareForDragOperation(_ draggingInfo: any NSDraggingInfo) -> Bool {
        impl.prepareForDragOperation(draggingInfo)
    }

    public override func performDragOperation(_ draggingInfo: any NSDraggingInfo) -> Bool {
        impl.performDragOperation(draggingInfo)
    }
    #endif // ENABLE(DRAG_SUPPORT)

    // FIXME: This is no longer actually called. Should it instead be replaced by `-[NSView _hitTestToBlockWindowResizing:forResizeDirection:]`? Or removed entirely?
    // This was originally added to resolve <rdar://9211232>.
    @objc(_windowResizeMouseLocationIsInVisibleScrollerThumb:)
    final func _windowResizeMouseLocationIs(inVisibleScrollerThumb point: NSPoint) -> Bool {
        // FIXME: Consider using the new `isPointInScrollbar` path, which works for both axes,
        // and leverages UI-side scrolling instead of cached web content information.
        impl.windowResizeMouseLocationIsInVisibleScrollerThumb(point)
    }

    public override func viewWillMove(toWindow window: NSWindow?) {
        impl.viewWillMoveToWindow(window)
    }

    public override func viewDidMoveToWindow() {
        impl.viewDidMoveToWindow()
    }

    nonisolated public override var mouseDownCanMoveWindow: Bool {
        WebKit.WebViewImpl.mouseDownCanMoveWindow()
    }

    public override func viewDidHide() {
        impl.viewDidHide()
    }

    public override func viewDidUnhide() {
        impl.viewDidUnhide()
    }

    public override func viewDidChangeBackingProperties() {
        impl.viewDidChangeBackingProperties()
    }

    #if HAVE_NSVIEW_CORNER_CONFIGURATION

    public override func _viewDidChangeEffectiveCornerRadii() {
        guard let impl = WebKit.implForWebView(self) else {
            return
        }

        var newRadii = WebCore.CornerRadii()
        if let radii = _effectiveCornerRadii {
            newRadii = WebCore.CornerRadii(
                Float(radii.topLeft),
                Float(radii.topRight),
                Float(radii.bottomLeft),
                Float(radii.bottomRight)
            )
        }

        if impl.lastViewCornerRadii == newRadii {
            return
        }

        impl.lastViewCornerRadii = newRadii
        page.setScrollbarAvoidanceCornerRadii(consuming: newRadii)
    }
    #endif

    @objc(_activeSpaceDidChange:)
    final func _activeSpaceDidChange(_ notification: Notification) {
        impl.activeSpaceDidChange()
    }

    public override func hitTest(_ point: NSPoint) -> NSView? {
        guard let impl = WebKit.implForWebView(self) else {
            return super.hitTest(point)
        }
        let hitView = impl.hitTest(point)
        return hitView.get()
    }

    public override func quickLook(with event: NSEvent) {
        impl.quickLookWithEvent(event)
    }

    public override func removeTrackingRect(_ tag: NSView.TrackingRectTag) {
        guard let impl = WebKit.implForWebView(self) else {
            return
        }
        impl.removeTrackingRect(tag)
    }

    nonisolated public override var wantsUpdateLayer: Bool {
        WebKit.WebViewImpl.wantsUpdateLayer()
    }

    public override func smartMagnify(with event: NSEvent) {
        impl.smartMagnifyWithEvent(event)
    }

    public override func magnify(with event: NSEvent) {
        impl.magnifyWithEvent(event)
    }

    #if ENABLE_MAC_GESTURE_EVENTS
    public override func rotate(with event: NSEvent) {
        impl.rotateWithEvent(event)
    }
    #endif // ENABLE(MAC_GESTURE_EVENTS)

    public override func documentContainerView() -> NSView {
        self
    }

    #if ENABLE_DRAG_SUPPORT

    func filePromiseProvider(_ filePromiseProvider: NSFilePromiseProvider, fileNameForType fileType: Swift.String) -> Swift.String {
        guard let fileName = impl.fileNameForFilePromiseProvider(filePromiseProvider, fileType) else {
            preconditionFailure("The promised file has no name")
        }
        return fileName
    }

    @objc(filePromiseProvider:writePromiseToURL:completionHandler:)
    func filePromiseProvider(
        _ filePromiseProvider: NSFilePromiseProvider,
        writePromiseTo url: Foundation.URL,
        completionHandler: @escaping @Sendable ((any Error)?) -> Void
    ) {
        impl.writeToURLForFilePromiseProvider(filePromiseProvider, url, completionHandler)
    }

    @objc(draggingSession:sourceOperationMaskForDraggingContext:)
    func draggingSession(_ session: NSDraggingSession, sourceOperationMaskFor context: NSDraggingContext) -> NSDragOperation {
        impl.dragSourceOperationMask(session, context)
    }

    @objc(draggingSession:willBeginAtPoint:)
    func draggingSession(_ session: NSDraggingSession, willBeginAt screenPoint: NSPoint) {
        impl.draggingSessionWillBegin(session, screenPoint)
    }

    @objc(draggingSession:endedAtPoint:operation:)
    func draggingSession(_ session: NSDraggingSession, endedAt screenPoint: NSPoint, operation: NSDragOperation) {
        impl.draggingSessionEnded(session, screenPoint, operation)
    }

    #endif // ENABLE(DRAG_SUPPORT)

    @objc(_prepareForImmediateActionAnimation)
    func _prepareForImmediateActionAnimation() {}

    @objc(_cancelImmediateActionAnimation)
    func _cancelImmediateActionAnimation() {}

    @objc(_completeImmediateActionAnimation)
    func _completeImmediateActionAnimation() {}

    @objc(_setDrawsTransparentBackground:)
    final func _setDrawsTransparentBackground(_ drawsTransparentBackground: Bool) {
        if !hasLoggedSetDrawsTransparentBackgroundDeprecation {
            // See bug 155550 for details.
            NSLog("-[WKWebView _setDrawsTransparentBackground:] is deprecated and should not be used.")
            hasLoggedSetDrawsTransparentBackgroundDeprecation = true
        }
        _drawsBackground = !drawsTransparentBackground
    }

    // MARK: - Touch Bar

    #if HAVE_TOUCH_BAR

    @available(macOS 10.12.2, *)
    public override func makeTouchBar() -> NSTouchBar? {
        let touchBar = impl.makeTouchBar()
        return touchBar.get()
    }

    @available(macOS 10.12.2, *)
    public override var candidateListTouchBarItem: NSCandidateListTouchBarItem<AnyObject>? {
        impl.candidateListTouchBarItem()
    }

    @objc(_interactWithMediaControlsForTesting)
    func _interactWithMediaControlsForTesting() {
        _wantsMediaPlaybackControlsView = true
        _ = makeTouchBar()
    }

    #endif // HAVE(TOUCH_BAR)

    // MARK: - NSScrollViewSeparatorTrackingAdapter

    var scrollViewFrame: NSRect {
        guard let impl = WebKit.implForWebView(self) else {
            return .zero
        }
        return impl.scrollViewFrame()
    }

    var hasScrolledContentsUnderTitlebar: Bool {
        guard let impl = WebKit.implForWebView(self) else {
            return false
        }
        return impl.hasScrolledContentsUnderTitlebar()
    }

    @objc(_scrollToTopForTitlebarTap)
    func _scrollToTopForTitlebarTap() {
        _scroll(to: .top, animated: true)
    }

    // MARK: - NSAdaptiveImageGlyph

    #if ENABLE_MULTI_REPRESENTATION_HEIC

    var supportsAdaptiveImageGlyph: Bool {
        if _isEditable() || _multiRepresentationHEICInsertionEnabledForSwift() {
            return impl.isContentRichlyEditable()
        }

        return false
    }

    func insertAdaptiveImageGlyph(_ adaptiveImageGlyph: NSAdaptiveImageGlyph, replacementRange: NSRange) {
        impl.insertMultiRepresentationHEIC(adaptiveImageGlyph.imageContent, adaptiveImageGlyph.contentDescription)
    }

    #endif

    public override func viewDidChangeEffectiveAppearance() {
        // This can be called during [super initWithCoder:] and [super initWithFrame:].
        // That is before _impl is ready to be used, so check. <rdar://problem/39611236>
        guard let impl = WebKit.implForWebView(self) else {
            return
        }

        impl.effectiveAppearanceDidChange()

        #if ENABLE_HORIZONTAL_BANNER_VIEW_OVERLAYS
        _updateAppearanceForSystemBackgroundColorExtensionViews()
        #endif
    }
}

@objc
extension WKWebView {
    @objc(writeSelectionToPasteboard:types:)
    func writeSelection(to pasteboard: NSPasteboard, types: [NSPasteboard.PasteboardType]) -> Bool {
        impl.writeSelectionToPasteboard(pasteboard, types)
    }

    @objc(readSelectionFromPasteboard:)
    func readSelection(from pasteboard: NSPasteboard) -> Bool {
        impl.readSelectionFromPasteboard(pasteboard)
    }

    @objc(pasteboardChangedOwner:)
    func pasteboardChangedOwner(_ pasteboard: NSPasteboard) {
        impl.pasteboardChangedOwner(pasteboard)
    }

    @objc(pasteboard:provideDataForType:)
    func pasteboard(_ pasteboard: NSPasteboard?, provideDataForType type: Swift.String) {
        impl.provideDataForPasteboard(pasteboard, type)
    }

    @objc(conversationIdentifier)
    func conversationIdentifier() -> Int {
        Int(bitPattern: ObjectIdentifier(self))
    }

    #if ENABLE_SCROLL_POCKET_IN_FULLSCREEN

    @objc(fullScreenTitlebarOverlayHeight)
    func fullScreenTitlebarOverlayHeight() -> CGFloat {
        if !_scrollPocketInFullscreenEnabled() {
            return 0
        }

        guard let impl = WebKit.implForWebView(self) else {
            return 0
        }

        return impl.fullScreenTitlebarOverlayHeight()
    }

    @objc(setFullScreenTitlebarOverlayHeight:)
    func setFullScreenTitlebarOverlayHeight(_ fullScreenTitlebarOverlayHeight: CGFloat) {
        if !_scrollPocketInFullscreenEnabled() {
            return
        }

        guard let impl = WebKit.implForWebView(self) else {
            return
        }

        impl.setFullScreenTitlebarOverlayHeight(fullScreenTitlebarOverlayHeight)
    }

    #endif

    #if ENABLE_CONTENT_INSET_BACKGROUND_FILL

    @objc(scrollViewDrawsMagicPocket)
    func scrollViewDrawsMagicPocket() -> Bool {
        guard let page = WebKit.implForWebView(self)?.pageForSwift() else {
            return false
        }

        if !page.preferences().contentInsetBackgroundFillEnabled() {
            return false
        }

        return obscuredTopInset(page) > 0 || page.overflowHeightForTopScrollEdgeEffect() > 0
    }

    @objc(registerPocketContainer:onEdge:)
    func registerPocketContainer(_ container: NSView, onEdge edge: NSScrollPocketEdge) {
        if edge == .top {
            impl.registerViewAboveScrollPocket(WebKit.RetainPtrNSView(container))
        }
    }

    @objc(unregisterPocketContainer:onEdge:)
    func unregisterPocketContainer(_ container: NSView, onEdge edge: NSScrollPocketEdge) {
        if edge == .top {
            impl.unregisterViewAboveScrollPocket(WebKit.RetainPtrNSView(container))
        }
    }

    #endif

    @objc(changeFont:)
    func changeFont(_ sender: Any?) {
        impl.changeFontFromFontManager()
    }

    @objc(changeColor:)
    func changeColor(_ sender: Any?) {
        impl.changeFontColorFromSender(sender)
    }

    @objc(changeAttributes:)
    func changeAttributes(_ sender: Any?) {
        impl.changeFontAttributesFromSender(sender)
    }
}

#endif // WTF_PLATFORM_MAC
