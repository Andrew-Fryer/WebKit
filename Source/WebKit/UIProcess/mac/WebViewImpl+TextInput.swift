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
private import WebKit_Private.WKWebViewPrivateForTestingMac

extension WebKit.WebViewImpl {
    // MARK: - Marked text

    // NSText also supports the following attributes, but it's
    // hard to tell which are really required for text input to
    // work well; I have not seen any input method make use of them yet.
    //     NSFontAttributeName, NSForegroundColorAttributeName,
    //     NSBackgroundColorAttributeName, NSLanguageAttributeName.
    private static let validAttributesForMarkedText: [NSAttributedString.Key] = [
        .underlineStyle,
        .underlineColor,
        .markedClauseSegment,
        .textAlternatives,
        NSAttributedString.Key(NSTextInsertionUndoableAttributeName),
        .backgroundColor,
        .foregroundColor,
    ]

    func validAttributesForMarkedTextSingleton() -> [NSAttributedString.Key] {
        WebKit.LogChannel.TextInput().debugLog.log("validAttributesForMarkedText -> (...)")
        return Self.validAttributesForMarkedText
    }

    func unmarkText() {
        WebKit.LogChannel.TextInput().debugLog.log("unmarkText")
        protectedPage.confirmCompositionAsync()
    }

    @cxx
    @implementation
    func notifyInputContextAboutDiscardedComposition() {
        // <rdar://problem/9359055>: -discardMarkedText can only be called for active contexts.
        // FIXME: We fail to ever notify the input context if something (e.g. a navigation) happens while the window is
        // not key. This is not a problem when the window is key, because we discard marked text on resigning first
        // responder.
        let view = protectedWebView
        let window = window()
        if !(window?.isKeyWindow ?? false) || view !== window?.firstResponder {
            return
        }

        WebKit.LogChannel.TextInput().debugLog.log("-> discardMarkedText")

        // Inform the input method that we won't have an inline input area despite having been asked to.
        view?._web_superInputContext()?.discardMarkedText()
    }

    // MARK: - Asynchronous NSTextInputClient

    func selectedRangeWithCompletionHandler(_ completionHandler: @escaping @Sendable (NSRange) -> Void) {
        selectedRangeAsync(completionHandler)
    }

    private func selectedRangeAsync(_ completionHandler: @escaping (NSRange) -> Void) {
        WebKit.LogChannel.TextInput().debugLog.log("selectedRange")

        // When the IME calls insertText: during its handleEventByInputMethod: callback and then polls selectedRange to
        // verify, the queued insertText: hasn't reached the web process yet, so the cursor appears not to have advanced.
        // Modeless input methods (Vietnamese Simple Telex, Korean Hangul) interpret that stale cursor as "my insertion
        // didn't stick" and fall back to setMarkedText: for the rest of the session. Surface the cumulative insertText:
        // advance from the queue so the IME observes the cursor it expects, while leaving the actual execution (and
        // 310826's event ordering) untouched. Only applies when every queued command is insertText:; if setMarkedText:
        // is in the mix, the IME is already in composition mode and the unstaged selectedRange is the right answer.
        let state = keyState
        var stagedInsertLength: UInt = 0
        if let commands = state.collectedKeypressCommands.first, !commands.isEmpty, commands.allSatisfy(Self.isInsertTextCommand) {
            for command in commands {
                // A modeless commit like Vietnamese Simple Telex's "vi" arrives as
                // insertText:"vi" replacementRange:(0,1) — net cursor advance is
                // text.length() - replacementRange.length, not text.length() alone.
                // Without this, the second keystroke over-reports the cursor by the
                // replaced length, the IM caches the inflated position, and the next
                // keystroke's setMarkedText: addresses past the document end (kicks
                // the IM out of modeless mode).
                var delta = UInt(command.text.length())
                if command.replacementRange.location != notFoundLocation {
                    delta -= UInt(min(command.replacementRange.length, UInt64(delta)))
                }
                stagedInsertLength &+= delta
            }
        }

        let stagedSelectedRange = state.stagedMarkedRange
        getSelectedRangeAsyncForSwift(
            consuming: .init { ranges in
                let editingRange = ranges.editingRange
                let compositionRange = ranges.compositionRange
                if let stagedSelectedRange, compositionRange.location != NSNotFound {
                    completionHandler(
                        NSRange(
                            location: compositionRange.location &+ stagedSelectedRange.location,
                            length: stagedSelectedRange.length
                        )
                    )
                    return
                }

                var result = editingRange
                if stagedInsertLength != 0 && result.location != NSNotFound {
                    result.location = Int(bitPattern: UInt(bitPattern: result.location) &+ stagedInsertLength)
                    result.length = 0
                }
                if result.location == NSNotFound {
                    WebKit.LogChannel.TextInput().debugLog.log("    -> selectedRange returned (NSNotFound, \(result.length))")
                } else {
                    WebKit.LogChannel.TextInput().debugLog.log("    -> selectedRange returned (\(result.location), \(result.length))")
                }
                completionHandler(result)
            }
        )
    }

    func markedRangeWithCompletionHandler(_ completionHandler: @escaping @Sendable (NSRange) -> Void) {
        WebKit.LogChannel.TextInput().debugLog.log("markedRange")
        getMarkedRangeAsyncForSwift(
            consuming: .init(isolation: nil) { @Sendable result in
                if result.location == NSNotFound {
                    WebKit.LogChannel.TextInput().debugLog.log("    -> markedRange returned (NSNotFound, \(result.length))")
                } else {
                    WebKit.LogChannel.TextInput().debugLog.log("    -> markedRange returned (\(result.location), \(result.length))")
                }
                completionHandler(result)
            }
        )
    }

    func attributedSubstringForProposedRange(
        _ proposedRange: NSRange,
        _ completionHandler: @escaping @Sendable (NSAttributedString?, NSRange) -> Void
    ) {
        WebKit.LogChannel.TextInput().debugLog.log("attributedSubstringFromRange:(\(proposedRange.location), \(proposedRange.length))")

        // The IME polls attributedSubstring during its handleEventByInputMethod: callback to verify
        // a just-issued insertText: took effect. The queued command hasn't reached the web process
        // yet, so we apply it locally to the IPC response. Same gate as selectedRange staging: only
        // when every queued command is insertText: (modeless commit); if setMarkedText: is in the
        // mix the IME is composing and the unstaged response is correct.
        var queuedInsertions: [QueuedInsertion] = []
        if let commands = keyState.collectedKeypressCommands.first, !commands.isEmpty, commands.allSatisfy(Self.isInsertTextCommand) {
            queuedInsertions = commands.map {
                QueuedInsertion(
                    text: $0.text.description,
                    replacementLocation: $0.replacementRange.location,
                    replacementLength: $0.replacementRange.length
                )
            }
        }

        attributedSubstringForCharacterRangeAsyncForSwift(
            proposedRange,
            consuming: .init(isolation: nil) { @Sendable [queuedInsertions] substring in
                let attributedString = substring.string.get()
                let actualRange = substring.actualRange
                if queuedInsertions.isEmpty {
                    WebKit.LogChannel.TextInput().debugLog
                        .log("    -> attributedSubstringFromRange returned \(attributedString, privacy: .public)")
                    completionHandler(attributedString, actualRange)
                    return
                }

                let origin = actualRange.location == NSNotFound ? 0 : UInt(bitPattern: actualRange.location)
                let stagedString = (attributedString?.mutableCopy() as? NSMutableAttributedString) ?? NSMutableAttributedString()
                for insertion in queuedInsertions {
                    let stagedLength = UInt(stagedString.length)
                    var location: UInt
                    var length: UInt
                    if insertion.replacementLocation != notFoundLocation {
                        if insertion.replacementLocation < UInt64(origin) {
                            continue
                        }
                        location = UInt(insertion.replacementLocation) - origin
                        length = UInt(insertion.replacementLength)
                    } else {
                        location = stagedLength
                        length = 0
                    }
                    if location > stagedLength {
                        continue
                    }
                    length = min(length, stagedLength - location)
                    stagedString.replaceCharacters(in: NSRange(location: Int(location), length: Int(length)), with: insertion.text)
                }
                WebKit.LogChannel.TextInput().debugLog
                    .log("    -> attributedSubstringFromRange (staged) returned \(stagedString, privacy: .public)")
                completionHandler(stagedString, NSRange(location: Int(bitPattern: origin), length: stagedString.length))
            }
        )
    }

    func firstRectForCharacterRange(
        _ range: NSRange,
        _ completionHandler: @escaping @Sendable (NSRect, NSRange) -> Void
    ) {
        WebKit.LogChannel.TextInput().debugLog.log("firstRectForCharacterRange:(\(range.location), \(range.length))")

        // Just to match NSTextView's behavior. Regression tests cannot detect this; to reproduce, use a test application
        // from http://bugs.webkit.org/show_bug.cgi?id=4682 (type something; try ranges (1, -1) and (2, -1).
        var range = range
        let end = range.location &+ range.length
        if UInt(bitPattern: end) < UInt(bitPattern: range.location) && end != 0 {
            range.length = 0
        }

        if range.location == NSNotFound {
            WebKit.LogChannel.TextInput().debugLog.log("    -> NSZeroRect")
            completionHandler(.zero, range)
            return
        }

        firstRectForCharacterRangeAsyncForSwift(
            range,
            consuming: .init { [weak view = protectedWebView] result in
                guard let view, let impl = view._impl() else {
                    WebKit.LogChannel.TextInput().debugLog.log("    ...firstRectForCharacterRange failed (WebViewImpl was destroyed).")
                    completionHandler(.zero, NSRange(location: NSNotFound, length: 0))
                    return
                }
                var resultRect = NSRect.zero
                if let window = impl.window() {
                    resultRect = window.convertToScreen(view.convert(result.rectInView, to: nil))
                }
                let origin = resultRect.origin
                let size = resultRect.size
                WebKit.LogChannel.TextInput().debugLog
                    .log("    -> firstRectForCharacterRange returned (\(origin.x), \(origin.y), \(size.width), \(size.height))")
                completionHandler(resultRect, result.actualRange)
            }
        )
    }

    func characterIndexForPoint(_ point: NSPoint, _ completionHandler: @escaping @Sendable (UInt) -> Void) {
        WebKit.LogChannel.TextInput().debugLog.log("characterIndexForPoint:(\(point.x), \(point.y))")

        var point = point
        if let window = window() {
            point = window.convertPoint(fromScreen: point)
        }
        point = protectedWebView?.convert(point, from: nil) ?? point // the point is relative to the main frame

        protectedPage.characterIndexForPointAsync(
            WebCore.IntPoint(point),
            consuming: .init(isolation: nil) { @Sendable result in
                let index = result == UInt64.max ? UInt(NSNotFound) : UInt(result)
                WebKit.LogChannel.TextInput().debugLog.log("    -> characterIndexForPoint returned \(index)")
                completionHandler(index)
            }
        )
    }

    func hasMarkedTextWithCompletionHandler(_ completionHandler: @escaping @Sendable (Bool) -> Void) {
        WebKit.LogChannel.TextInput().debugLog.log("hasMarkedText")
        protectedPage.hasMarkedText(
            consuming: .init(isolation: nil) { @Sendable result in
                completionHandler(result)
                WebKit.LogChannel.TextInput().debugLog.log("    -> hasMarkedText returned \(result)")
            }
        )
    }

    func isMarkedTextRequiredForCompositionWithCompletionHandler(_ completionHandler: @escaping @Sendable (Bool) -> Void) {
        WebKit.LogChannel.TextInput().debugLog.log("isMarkedTextRequiredForComposition")
        protectedPage.isMarkedTextRequiredForComposition(
            consuming: .init(isolation: nil) { @Sendable result in
                completionHandler(result)
                WebKit.LogChannel.TextInput().debugLog.log("    -> isMarkedTextRequiredForComposition returned \(result)")
            }
        )
    }

    // MARK: - Synchronous NSTextInputClient

    func selectedRange() -> NSRange {
        // FIXME: (rdar://123703512) Re-add the `assertionFailure` when possible.
        NSRange(location: NSNotFound, length: 0)
    }

    func hasMarkedText() -> Bool {
        assertionFailure()
        return false
    }

    func markedRange() -> NSRange {
        assertionFailure()
        return NSRange(location: NSNotFound, length: 0)
    }

    func characterIndexForPoint(_ point: NSPoint) -> UInt {
        assertionFailure()
        return 0
    }

    // MARK: - Spelling and substitutions

    func checkSpelling() {
        protectedPage.advanceToNextMisspelling(false)
    }

    func orderFrontSubstitutionsPanel(_ sender: Any?) {
        let substitutionsPanel = NSSpellChecker.shared.substitutionsPanel
        if substitutionsPanel.isVisible {
            substitutionsPanel.orderOut(sender)
            return
        }
        substitutionsPanel.orderFront(sender)
    }

    func toggleSmartInsertDelete() {
        let page = protectedPage
        page.setSmartInsertDeleteEnabled(!page.isSmartInsertDeleteEnabled())
    }

    // MARK: - Key state

    @cxx
    @implementation
    func appendToFirstCollectedKeypressCommands(_ command: WebCore.KeypressCommand) {
        let state = keyState
        precondition(!state.collectedKeypressCommands.isEmpty)
        state.appendToFirstCollectedKeypressCommands(command)
    }

    @cxx
    @implementation
    func setStagedMarkedRange(_ range: NSRange) {
        keyState.stagedMarkedRange = range
    }

    @cxx
    @implementation
    func setSoftSpaceRange(_ range: NSRange) {
        keyState.softSpaceRange = range
    }

    // MARK: - Alternative text

    @cxx
    @implementation
    func handleAcceptedAlternativeText(_ acceptedAlternative: WTF.String) {
        protectedPage.handleAlternativeTextUIResult(acceptedAlternative)
    }

    @cxx
    @implementation
    func spellCheckerDocumentTag() -> Int {
        Int(protectedPage.spellDocumentTag())
    }

    // MARK: - Inserting and marking text

    @cxx
    @implementation
    func insertPlainText(_ string: WebKit.RetainPtrNSString) {
        if let string = string.get() {
            insertText(string)
        }
    }

    func insertText(_ string: Any) {
        // Unlike an NSTextInputClient variant with replacementRange, this NSResponder method is called when there is no
        // input context, so text input processing isn't performed. We are not going to actually insert any text in that
        // case, but saving an insertText command ensures that a keypress event is dispatched as appropriate.
        insertText(string, NSRange(location: NSNotFound, length: 0))
    }

    func insertText(_ string: Any, _ replacementRange: NSRange) {
        let attributedString = string as? NSAttributedString
        guard let text = attributedString?.string ?? string as? String else {
            preconditionFailure("insertText takes an NSString or an NSAttributedString")
        }
        var replacementRange = replacementRange

        if replacementRange.location != NSNotFound {
            WebKit.LogChannel.TextInput().debugLog
                .log(
                    "insertText:\"\(text, privacy: .public)\" replacementRange:(\(replacementRange.location), \(replacementRange.length))"
                )
        } else {
            WebKit.LogChannel.TextInput().debugLog.log("insertText:\"\(text, privacy: .public)\"")
        }

        let state = keyState
        state.isTextInsertionReplacingSoftSpace = false
        let currentSoftSpaceRange = state.softSpaceRange
        if currentSoftSpaceRange.location != NSNotFound
            && (replacementRange.location == NSMaxRange(currentSoftSpaceRange) || replacementRange.location == NSNotFound)
            && replacementRange.length == 0
            && NSSpellChecker.shared.deletesAutospace(before: text, language: nil)
        {
            replacementRange = currentSoftSpaceRange
            state.isTextInsertionReplacingSoftSpace = true
        }
        state.softSpaceRange = NSRange(location: NSNotFound, length: 0)

        // insertText can be called for several reasons:
        // - If it's from normal key event processing (including key bindings), we save the action to perform it later.
        // - If it's from an input method, then we should insert the text now.
        // - If it's sent outside of keyboard event processing (e.g. from Character Viewer, or when confirming an inline
        //   input area with a mouse), then we also execute it immediately, as there will be no other chance.
        if !state.collectedKeypressCommands.isEmpty && !state.isTextInsertionReplacingSoftSpace {
            // Modeless input methods (Vietnamese Simple Telex, Korean Hangul) call insertText: with a
            // replacementRange during their handleEventByInputMethod: callback to commit a previously
            // inserted character into a longer sequence (e.g. replace 'v' with 'vi'). Queue it with
            // the replacement range preserved so executeKeypressCommandsInternal can replay it during
            // the keydown default handler, after keydown has fired but before composition/input —
            // matching the event ordering 297270@main set up for plain insertText:.
            storeInsertTextCommandForSwift(WTF.String(text), replacementRange)
            WebKit.LogChannel.TextInput().debugLog.log("...stored")
            return
        }

        let backTab = String(Character(Unicode.Scalar(UInt8(NSBackTabCharacter))))
        let tab = String(Character(Unicode.Scalar(UInt8(NSTabCharacter))))
        let eventText = text.replacing(backTab, with: tab)
        insertTextAsyncForSwift(WTF.String(eventText), replacementRange, attributedString, state.isTextInsertionReplacingSoftSpace)
    }

    func setMarkedText(_ string: Any, _ selectedRange: NSRange, _ replacementRange: NSRange) {
        let attributedString = string as? NSAttributedString
        guard let text = attributedString?.string ?? string as? String else {
            preconditionFailure("setMarkedText takes an NSString or an NSAttributedString")
        }

        WebKit.LogChannel.TextInput().debugLog
            .log(
                "setMarkedText:\"\(text, privacy: .public)\" selectedRange:(\(selectedRange.location), \(selectedRange.length)) replacementRange:(\(replacementRange.location), \(replacementRange.length))"
            )

        #if HAVE_INLINE_PREDICTIONS
        if let attributedString {
            let hasTextCompletion = WebKit.WebViewImpl.hasTextCompletionAttribute(attributedString)

            if hasTextCompletion || isHandlingAcceptedCandidate {
                isHandlingAcceptedCandidate = hasTextCompletion
                protectedPage.setWritingSuggestion(WTF.String(text), WebKit.EditingRange(selectedRange))
                return
            }
        }
        #endif

        if isInSecureInputState {
            // In password fields, we only allow ASCII dead keys, and don't allow inline input, matching
            // NSSecureTextInputField. Allowing ASCII dead keys is necessary to enable full Roman input when using a
            // Vietnamese keyboard.
            assert(!editorStateHasComposition())
            notifyInputContextAboutDiscardedComposition()
            // FIXME: We should store the command to handle it after DOM event processing, as it's regular keyboard
            // input now, not a composition.
            if text.utf16.count == 1, let first = text.utf16.first, first < 0x80 {
                insertTextAsyncForSwift(WTF.String(text), replacementRange, nil, false)
            } else {
                NSSound.beep()
            }
            return
        }

        if inputMethodUsesCorrectKeyEventOrder() && !keyState.collectedKeypressCommands.isEmpty {
            storeSetMarkedTextCommandForSwift(WTF.String(text), attributedString, selectedRange, replacementRange)
            WebKit.LogChannel.TextInput().debugLog.log("...stored")
            return
        }

        setCompositionAsyncForSwift(WTF.String(text), attributedString, selectedRange, replacementRange)
    }

    // MARK: - Candidates

    // FIXME: It's pretty lame that we have to depend on the most recent EditorState having post layout data,
    // and that we just bail if it is missing.
    private struct CandidateRequest {
        let selectedRange: NSRange
        let paragraphContext: String
        let stringForRequest: WTF.String
        let offsetSelectionRect: NSRect
    }

    private func candidateRequest() -> CandidateRequest? {
        guard let postLayoutData = Optional(fromCxx: protectedPage.editorState.postLayoutData) else {
            return nil
        }
        let rect = postLayoutData.selectionBoundingRect
        return CandidateRequest(
            selectedRange: NSRange(
                location: Int(truncatingIfNeeded: postLayoutData.candidateRequestStartPosition),
                length: Int(truncatingIfNeeded: postLayoutData.selectedTextLength)
            ),
            paragraphContext: postLayoutData.paragraphContextForCandidateRequest.description,
            stringForRequest: postLayoutData.stringForCandidateRequest,
            offsetSelectionRect: NSRect(
                x: Double(rect.x()),
                y: Double(rect.y()) + Double(rect.height()),
                width: Double(rect.width()),
                height: Double(rect.height())
            )
        )
    }

    #if HAVE_INLINE_PREDICTIONS
    @cxx
    @implementation
    func allowsInlinePredictions() -> Bool {
        if editorStateHasPostLayoutData() && editorStateCanEnableWritingSuggestions() {
            return NSSpellChecker.isAutomaticInlineCompletionEnabled
        }
        return editorStateIsContentEditable() && inlinePredictionsEnabled() && NSSpellChecker.isAutomaticInlineCompletionEnabled
    }
    #endif

    #if HAVE_TOUCH_BAR
    @cxx
    @implementation
    func shouldRequestCandidates() -> Bool {
        if editorStateIsInPasswordField() {
            return false
        }

        if candidateListTouchBarItem()?.isCandidateListVisible ?? false {
            return true
        }

        #if HAVE_INLINE_PREDICTIONS
        if allowsInlinePredictions() {
            return true
        }
        #endif

        return false
    }
    #endif

    @cxx
    @implementation
    func requestCandidatesForSelectionIfNeeded() {
        if !shouldRequestCandidates() {
            return
        }

        guard let request = candidateRequest() else {
            return
        }

        setLastStringForCandidateRequest(request.stringForRequest)

        let checkingTypes = getTextCheckingTypes()

        guard let view = protectedWebView else {
            return
        }
        lastCandidateRequestSequenceNumber = NSSpellChecker.shared.requestCandidates(
            forSelectedRange: request.selectedRange,
            in: request.paragraphContext,
            types: checkingTypes,
            options: nil,
            inSpellDocumentWithTag: spellCheckerDocumentTag(),
            completionHandler: WebKit.WebViewImplCandidatesHop.candidatesHandler(for: view)
        )
    }

    fileprivate func handleRequestedCandidates(_ sequenceNumber: Int, _ candidates: [NSTextCheckingResult]) {
        if !shouldRequestCandidates() {
            return
        }

        if lastCandidateRequestSequenceNumber != sequenceNumber {
            return
        }

        guard let request = candidateRequest() else {
            return
        }

        if !lastStringForCandidateRequestEquals(request.stringForRequest) {
            return
        }

        #if HAVE_TOUCH_BAR || HAVE_INLINE_PREDICTIONS
        candidateListTouchBarItem()?
            .setCandidates(
                candidates,
                forSelectedRange: request.selectedRange,
                in: request.paragraphContext,
                rect: request.offsetSelectionRect,
                view: protectedWebView,
                completionHandler: nil
            )

        #if HAVE_INLINE_PREDICTIONS
        if allowsInlinePredictions() {
            showInlinePredictionsForCandidates(candidates)
        }
        #endif
        #endif
    }

    private static func coreTextCheckingType(_ type: NSTextCheckingResult.CheckingType) -> WebCore.TextCheckingType {
        switch type {
        case .correction:
            return .Correction
        case .replacement:
            return .Replacement
        case .spelling:
            return .Spelling
        default:
            return .None
        }
    }

    private static func textCheckingResult(_ nsResult: NSTextCheckingResult) -> WebCore.TextCheckingResult {
        var result = WebCore.TextCheckingResult()
        result.type = .init(coreTextCheckingType(nsResult.resultType))
        result.range = WebCore.CharacterRange(nsResult.range)
        result.replacement = nsResult.replacementString.map { WTF.String($0) } ?? WTF.String()
        return result
    }

    @cxx
    @implementation
    func handleAcceptedCandidate(_ candidate: WebKit.RetainPtrNSTextCheckingResult) {
        guard let acceptedCandidate = candidate.get() else {
            return
        }
        guard let request = candidateRequest() else {
            return
        }

        if !lastStringForCandidateRequestEquals(request.stringForRequest) {
            return
        }

        isHandlingAcceptedCandidate = true
        let range = acceptedCandidate.range
        if let replacement = acceptedCandidate.replacementString, !replacement.isEmpty {
            let replacedRange = NSRange(location: range.location, length: (replacement as NSString).length)
            let softSpaceRange = NSRange(location: replacedRange.location &+ replacedRange.length &- 1, length: 1)
            if replacement.hasSuffix(" ") {
                setSoftSpaceRange(softSpaceRange)
            }
        }

        let page = protectedPage
        page.handleAcceptedCandidate(Self.textCheckingResult(acceptedCandidate))
        guard let view = protectedWebView else {
            return
        }
        page.callAfterNextPresentationUpdate(
            consuming: .init { [weak view] in
                MainActor.assumeIsolated {
                    guard let impl = view?._impl() else {
                        return
                    }
                    impl.isHandlingAcceptedCandidate = false
                    view?._didHandleAcceptedCandidate()
                }
            }
        )
    }

    // MARK: - Inline predictions

    #if HAVE_INLINE_PREDICTIONS
    private func showInlinePredictionsForCandidates(_ candidates: [NSTextCheckingResult]) {
        guard let request = candidateRequest() else {
            return
        }

        if !lastStringForCandidateRequestEquals(request.stringForRequest) {
            return
        }

        guard let candidate = NSSpellChecker.shared.completionCandidate(fromCandidates: candidates) else {
            return
        }

        let relativeSelectedRange = request.selectedRange
        guard let view = protectedWebView else {
            return
        }
        selectedRangeAsync { [weak view] absoluteSelectedRange in
            MainActor.assumeIsolated {
                view?._impl()?.showInlinePredictionsForCandidate(candidate, absoluteSelectedRange, relativeSelectedRange)
            }
        }
    }

    private func showInlinePredictionsForCandidate(
        _ candidate: NSTextCheckingResult,
        _ absoluteSelectedRange: NSRange,
        _ oldRelativeSelectedRange: NSRange
    ) {
        guard let request = candidateRequest() else {
            return
        }

        if !lastStringForCandidateRequestEquals(request.stringForRequest) {
            return
        }

        let relativeSelectedRange = request.selectedRange
        if UInt(bitPattern: absoluteSelectedRange.location) < UInt(bitPattern: relativeSelectedRange.location)
            || absoluteSelectedRange.length != relativeSelectedRange.length
        {
            return
        }

        // Make sure the selected range didn’t change while we were making an asynchronous call to get it.
        if oldRelativeSelectedRange != relativeSelectedRange {
            return
        }

        let offset = absoluteSelectedRange.location &- relativeSelectedRange.location
        let adjustedCandidate = candidate.adjustingRanges(offset: offset)

        let spellChecker = NSSpellChecker.shared
        if !spellChecker.responds(
            to: Selector(("showCompletionForCandidate:selectedRange:offset:inString:rect:view:completionHandler:"))
        ) {
            return
        }

        guard let view = protectedWebView else {
            return
        }
        spellChecker.showCompletion(
            forCandidate: adjustedCandidate,
            selectedRange: absoluteSelectedRange,
            offset: offset,
            in: request.paragraphContext,
            rect: request.offsetSelectionRect,
            view: view
        ) { [weak view] resultDictionary in
            guard let absoluteSoftSpaceRange = (resultDictionary?[NSTextCheckingSoftSpaceRangeKey as String] as? NSValue)?.rangeValue else {
                return
            }

            MainActor.assumeIsolated {
                guard let impl = view?._impl() else {
                    return
                }

                impl.selectedRangeAsync { [weak view] absoluteSelectedRange in
                    MainActor.assumeIsolated {
                        guard let impl = view?._impl(), let request = impl.candidateRequest() else {
                            return
                        }

                        let relativeSelectedRange = request.selectedRange

                        if absoluteSoftSpaceRange.location &+ absoluteSoftSpaceRange.length != absoluteSelectedRange.location {
                            return
                        }

                        let offset = absoluteSelectedRange.location &- relativeSelectedRange.location
                        impl.setSoftSpaceRange(
                            NSRange(location: absoluteSoftSpaceRange.location &- offset, length: absoluteSoftSpaceRange.length)
                        )
                    }
                }
            }
        }
    }
    #endif
}

private struct QueuedInsertion: Sendable {
    let text: String
    let replacementLocation: UInt64
    let replacementLength: UInt64
}

private let notFoundLocation = WebKit.EditingRange().location

extension WebKit.WebViewImplCandidatesHop {
    fileprivate static func candidatesHandler(for view: WKWebView) -> @Sendable (Int, [NSTextCheckingResult]) -> Void {
        { [weak view] sequenceNumber, candidates in
            WebKit.WebViewImplCandidatesHop.dispatchOnMainRunLoopWithCandidatesForSwift(sequenceNumber, candidates) {
                [weak view] sequenceNumber, candidates in
                view?._impl()?.handleRequestedCandidates(sequenceNumber, candidates)
            }
        }
    }
}

#endif // WTF_PLATFORM_MAC
