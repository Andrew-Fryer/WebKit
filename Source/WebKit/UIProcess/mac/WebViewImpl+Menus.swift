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

private let selectorExceptionMap: [Selector: String] = [
    NSSelectorFromString("insertNewlineIgnoringFieldEditor:"): "InsertNewline",
    NSSelectorFromString("insertParagraphSeparator:"): "InsertNewline",
    NSSelectorFromString("insertTabIgnoringFieldEditor:"): "InsertTab",
    NSSelectorFromString("pageDown:"): "MovePageDown",
    NSSelectorFromString("pageDownAndModifySelection:"): "MovePageDownAndModifySelection",
    NSSelectorFromString("pageUp:"): "MovePageUp",
    NSSelectorFromString("pageUpAndModifySelection:"): "MovePageUpAndModifySelection",
    NSSelectorFromString("scrollPageDown:"): "ScrollPageForward",
    NSSelectorFromString("scrollPageUp:"): "ScrollPageBackward",
    NSSelectorFromString("_pasteAsQuotation:"): "PasteAsQuotation",
]

private func commandNameForSelector(_ selector: Selector?) -> String? {
    guard let selector else {
        return nil
    }
    // Check the exception map first.
    if let name = selectorExceptionMap[selector] {
        return name
    }

    // Remove the trailing colon.
    // No need to capitalize the command name since Editor command names are
    // not case sensitive.
    let selectorName = NSStringFromSelector(selector)
    guard selectorName.utf8.count >= 2, selectorName.utf8.last == UInt8(ascii: ":") else {
        return nil
    }
    return String(selectorName.dropLast())
}

private let stopSpeakingSelector = NSSelectorFromString("stopSpeaking:")

extension WebKit.WebViewImplResponderChainLinks {
    fileprivate static func withSink(_ sink: NSResponder, appendedTo chain: NSResponder, _ body: () -> Void) {
        weak let lastResponderInChain = append(sink, to: chain)
        defer {
            remove(sink, after: lastResponderInChain)
        }
        body()
    }

    private static func append(_ sink: NSResponder, to chain: NSResponder) -> NSResponder {
        var current = chain
        while let next = nextResponder(current).get() {
            current = next
        }
        setNextResponder(current, sink)
        return current
    }

    private static func remove(_ sink: NSResponder, after lastResponderInChain: NSResponder?) {
        // This assumes that the responder chain was either unmodified since
        // append(_:to:) was called, or was modified in such a way
        // that lastResponderInChain is still in the chain, and sink was not
        // moved earlier in the chain than lastResponderInChain.
        var responderBeforeSink = lastResponderInChain
        var next = responderBeforeSink.flatMap { nextResponder($0).get() }
        while let candidate = next, candidate !== sink {
            responderBeforeSink = candidate
            next = nextResponder(candidate).get()
        }

        guard next === sink, let responderBeforeSink else {
            return
        }
        setNextResponder(responderBeforeSink, nextResponder(sink).get())
    }
}

private final class ResponderChainSink: NSResponder {
    private var didReceiveUnhandledCommand = false

    static func runWithSink(appendedTo chain: NSResponder, _ body: () -> Void) -> Bool {
        let sink = ResponderChainSink()
        WebKit.WebViewImplResponderChainLinks.withSink(sink, appendedTo: chain, body)
        return !sink.didReceiveUnhandledCommand
    }

    private override init() {
        super.init()
    }

    required init?(coder: NSCoder) {
        fatalError("ResponderChainSink is not decoded")
    }

    override func noResponder(for selector: Selector) {
        didReceiveUnhandledCommand = true
    }

    override func doCommand(by selector: Selector) {
        didReceiveUnhandledCommand = true
    }

    override func tryToPerform(_ action: Selector, with object: Any?) -> Bool {
        didReceiveUnhandledCommand = true
        return true
    }
}

extension WebKit.WebViewImpl {
    // MARK: - Edit commands

    @cxx
    @implementation
    func executeEditCommandForSelector(_ selector: Selector?, _ argument: WTF.String) {
        if selector == #selector(NSText.copy(_:)) && !isExecutingSavedCommandBySelector {
            protectedPage.executeUserInitiatedCopyCommand()
            return
        }
        protectedPage.executeEditCommand(WTF.String(commandNameForSelector(selector) ?? ""), argument)
    }

    @cxx
    @implementation
    func executeSavedCommandBySelector(_ selector: Selector?) -> Bool {
        WebKit.LogChannel.TextInput().debugLog
            .log("Executing previously saved command \(selector.map { NSStringFromSelector($0) } ?? "<null selector>", privacy: .public)")
        let wasExecuting = exchange(&isExecutingSavedCommandBySelector, with: true)
        defer { isExecutingSavedCommandBySelector = wasExecuting }
        guard let view = protectedWebView else {
            return true
        }
        // The sink does two things: 1) Tells us if the responder went unhandled, and
        // 2) prevents any NSBeep; we don't ever want to beep here.
        return ResponderChainSink.runWithSink(appendedTo: view) {
            if let selector {
                view._web_superDoCommand(by: selector)
            }
        }
    }

    // MARK: - Validation

    @cxx
    @implementation
    func validateUserInterfaceItem(_ itemReference: WebKit.RetainPtrValidatedUserInterfaceItem) -> Bool {
        assert(WTF.hasProcessPrivilege(.CanCommunicateWithWindowServer))
        guard let item = itemReference.get(), let action = item.action else {
            return true
        }
        let page = protectedPage

        if action == #selector(NSText.showGuessPanel(_:)) {
            if let menuItem = item as? NSMenuItem {
                menuItem.title = WebCore.contextMenuItemTagShowSpellingPanel(!NSSpellChecker.shared.spellingPanel.isVisible)
                    .createNSString().get()
            }
            return editorStateIsContentEditable()
        }

        if action == #selector(NSText.checkSpelling(_:)) || action == #selector(NSTextView.changeSpelling(_:)) {
            return editorStateIsContentEditable()
        }

        if action == #selector(NSTextView.toggleContinuousSpellChecking(_:)) {
            let enabled = WebKit.TextChecker.isContinuousSpellCheckingAllowed()
            let checked = enabled && textCheckerStateContains(.ContinuousSpellCheckingEnabled)
            (item as? NSMenuItem)?.state = checked ? .on : .off
            return enabled
        }

        if action == #selector(NSTextView.toggleGrammarChecking(_:)) {
            let checked = textCheckerStateContains(.GrammarCheckingEnabled)
            (item as? NSMenuItem)?.state = checked ? .on : .off
            return true
        }

        if action == #selector(NSTextView.toggleAutomaticSpellingCorrection(_:)) {
            let enable = page.editorState.canEnableAutomaticSpellingCorrection
            (item as? NSMenuItem)?.state = textCheckerStateContains(.AutomaticSpellingCorrectionEnabled) && enable ? .on : .off
            return enable
        }

        if action == #selector(NSTextView.orderFrontSubstitutionsPanel(_:)) {
            if let menuItem = item as? NSMenuItem {
                menuItem.title = WebCore.contextMenuItemTagShowSubstitutions(!NSSpellChecker.shared.substitutionsPanel.isVisible)
                    .createNSString().get()
            }
            return editorStateIsContentEditable()
        }

        if action == #selector(NSTextView.toggleSmartInsertDelete(_:)) {
            let checked = page.isSmartInsertDeleteEnabled()
            (item as? NSMenuItem)?.state = checked ? .on : .off
            return editorStateIsContentEditable()
        }

        if action == #selector(NSTextView.toggleAutomaticQuoteSubstitution(_:)) {
            let checked = textCheckerStateContains(.AutomaticQuoteSubstitutionEnabled)
            (item as? NSMenuItem)?.state = checked ? .on : .off
            return editorStateIsContentEditable()
        }

        if action == #selector(NSTextView.toggleAutomaticDashSubstitution(_:)) {
            let checked = textCheckerStateContains(.AutomaticDashSubstitutionEnabled)
            (item as? NSMenuItem)?.state = checked ? .on : .off
            return editorStateIsContentEditable()
        }

        if action == #selector(NSTextView.toggleAutomaticLinkDetection(_:)) {
            let checked = textCheckerStateContains(.AutomaticLinkDetectionEnabled)
            (item as? NSMenuItem)?.state = checked ? .on : .off
            return editorStateIsContentEditable()
        }

        if action == #selector(NSTextView.toggleAutomaticTextReplacement(_:)) {
            let checked = textCheckerStateContains(.AutomaticTextReplacementEnabled)
            (item as? NSMenuItem)?.state = checked ? .on : .off
            return editorStateIsContentEditable()
        }

        if action == #selector(NSResponder.uppercaseWord(_:)) || action == #selector(NSResponder.lowercaseWord(_:))
            || action == #selector(NSResponder.capitalizeWord(_:))
        {
            return editorStateSelectionIsRange() && editorStateIsContentEditable()
        }

        if action == stopSpeakingSelector {
            return isApplicationSpeaking()
        }

        // The centerSelectionInVisibleArea: selector is enabled if there's a selection range or if there's an insertion point in an editable area.
        if action == #selector(NSResponder.centerSelectionInVisibleArea(_:)) {
            return editorStateSelectionIsRange()
                || (editorStateIsContentEditable() && page.editorState.selectionType == .Caret)
        }

        #if ENABLE_WRITING_TOOLS && HAVE_NSRESPONDER_WRITING_TOOLS_SUPPORT
        if action == #selector(NSResponder.showWritingTools(_:)) {
            return shouldEnableWritingToolsForItemTag(item.tag)
        }
        #endif

        // Next, handle editor commands. Start by returning true for anything that is not an editor command.
        // Returning true is the default thing to do in an AppKit validate method for any selector that is not recognized.
        guard let commandName = commandNameForSelector(action),
            isEditorCommandSupportedFromMenuOrKeyBinding(WTF.String(commandName))
        else {
            return true
        }

        // Add this item to the vector of items for a given command that are awaiting validation.
        let state = keyState
        let isNewEntry = state.validationMap[commandName] == nil
        state.validationMap[commandName, default: []].append(item)
        if isNewEntry {
            // If we are not already awaiting validation for this command, start the asynchronous validation process.
            // FIXME: Theoretically, there is a race here; when we get the answer it might be old, from a previous time
            // we asked for the same command; there is no guarantee the answer is still valid.
            validateCommandForSwift(WTF.String(commandName))
        }

        // Treat as enabled until we get the result back from the web process and _setUserInterfaceItemState is called.
        // FIXME <rdar://problem/8803459>: This means disabled items will flash enabled at first for a moment.
        // But returning NO here would be worse; that would make keyboard commands such as command-C fail.
        return true
    }

    @cxx
    @implementation
    func setUserInterfaceItemState(_ commandName: WebKit.RetainPtrNSString, _ enabled: Bool, _ state: Int32) {
        let state_ = keyState
        guard let items = state_.validationMap.removeValue(forKey: commandName.get().map { $0 as String } ?? "") else {
            return
        }
        for item in items {
            let protectedMenuItem = item as? NSMenuItem
            let protectedToolbarItem = item as? NSToolbarItem
            protectedMenuItem?.state = NSControl.StateValue(rawValue: Int(state))
            protectedMenuItem?.isEnabled = enabled
            protectedToolbarItem?.isEnabled = enabled
            // FIXME <rdar://problem/8803392>: If the item is neither a menu nor toolbar item, it will be left enabled.
        }
    }

    // MARK: - Dictionary lookup and position information

    @cxx
    @implementation
    func prepareForDictionaryLookup() {
        windowVisibilityObserver().get()?.startObservingLookupDismissalIfNeeded()
    }

    #if HAVE_APPKIT_GESTURES_SUPPORT
    @cxx
    @implementation
    func invalidateCachedPositionInformation() {
        let gestureController = protectedAppKitGestureController()
        gestureController.get()?.didCommitLoadForMainFrame()
    }
    #endif

    // MARK: - Share sheet

    @cxx
    @implementation
    func shareSheetDidDismiss(_ shareSheetReference: WebKit.RetainPtrWKShareSheet) {
        assert(self.shareSheet === shareSheetReference.get())

        self.shareSheet?.delegate = nil
        self.shareSheet = nil
    }
}

// Reflection would read main-actor state from any thread.
extension ResponderChainSink: CustomReflectable {
    nonisolated var customMirror: Mirror { Mirror(self, children: [:]) }
}

#endif // WTF_PLATFORM_MAC
