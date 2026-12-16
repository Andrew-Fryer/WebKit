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
import Carbon.HIToolbox
import WebKit_Internal
internal import WebCore
private import pal.spi.mac.NSApplicationSPI
private import pal.spi.mac.NSMenuSPI
private import pal.spi.mac.NSTextInputContextSPI
import wtf

extension WebKit.WebViewImpl {
    private static func keypressCommandVector(_ commands: [WebCore.KeypressCommand]) -> WebKit.KeypressCommandVector {
        var vector = WebKit.KeypressCommandVector()
        for command in commands {
            vector.append(consuming: command)
        }
        return vector
    }

    nonisolated static func isInsertTextCommand(_ command: WebCore.KeypressCommand) -> Bool {
        command.commandName.equalsASCII("insertText:")
    }

    private static func eventKeyCodeIsZeroOrNumLockOrFn(_ event: NSEvent) -> Bool {
        let keyCode = event.keyCode
        return keyCode == 0 || keyCode == 10 || keyCode == 63
    }

    // MARK: - Key events

    func performKeyEquivalent(_ event: NSEvent) -> Bool {
        if ignoresNonWheelEvents() {
            return false
        }

        // There's a chance that responding to this event will run a nested event loop, and fetching a new event might
        // release the old one. Retaining and then autoreleasing the current event prevents that from causing a
        // problem inside WebKit or AppKit code.
        WebKit.WebViewImpl.autoreleaseEventForSwift(WebKit.RetainPtrNSEvent(event))

        let view = protectedWebView

        // We get Esc key here after processing either Esc or Cmd+period. The former starts as a keyDown, and the latter
        // starts as a key equivalent, but both get transformed to a cancelOperation: command, executing which passes an
        // Esc key event to -performKeyEquivalent:. Don't interpret this event again, avoiding re-entrancy and infinite
        // loops.
        if event.charactersIgnoringModifiers == "\u{1B}" && event.modifierFlags.intersection(.deviceIndependentFlagsMask).isEmpty {
            return view?._web_superPerformKeyEquivalent(event) ?? false
        }

        if keyDownEventBeingResent != nil {
            // WebCore has already seen the event, no need for custom processing. Note that we can get multiple events
            // for each event being re-sent. For example, for Cmd+'=' AppKit first performs the original key
            // equivalent, and if that isn't handled, it dispatches a synthetic Cmd+'+'.
            return view?._web_superPerformKeyEquivalent(event) ?? false
        }

        // Pass key combos through WebCore if there is a key binding available for this event. This lets webpages have
        // a crack at intercepting key-modified keypresses.
        // FIXME: Why is the firstResponder check needed?
        if view === window()?.firstResponder {
            let weakThis = WebKit.CxxInteropSupport.makeWeakPtr(self)
            interpretKeyEvent(event) { handledByInputMethod, commands in
                if let impl = weakThis.get() {
                    impl.handleKeyboardEventForSwift(
                        WebKit.RetainPtrNSEvent(event),
                        handledByInputMethod,
                        false,
                        WebKit.WebViewImpl.keypressCommandVector(commands)
                    )
                }
            }
            return true
        }

        return view?._web_superPerformKeyEquivalent(event) ?? false
    }

    private func interpretAndHandleKeyEvent(_ event: NSEvent, readsSoftSpace: Bool) {
        let weakThis = WebKit.CxxInteropSupport.makeWeakPtr(self)
        interpretKeyEvent(event) { handledByInputMethod, commands in
            guard let impl = weakThis.get() else {
                return
            }
            impl.handleKeyboardEventForSwift(
                WebKit.RetainPtrNSEvent(event),
                handledByInputMethod,
                readsSoftSpace && impl.keyState.isTextInsertionReplacingSoftSpace,
                WebKit.WebViewImpl.keypressCommandVector(commands)
            )
        }
    }

    func keyUp(_ event: NSEvent) {
        if ignoresNonWheelEvents() {
            return
        }

        WebKit.LogChannel.TextInput().debugLog.log("keyUp:\(event, privacy: .public)")

        keyState.isTextInsertionReplacingSoftSpace = false
        interpretAndHandleKeyEvent(event, readsSoftSpace: true)
    }

    func keyDown(_ event: NSEvent) {
        if ignoresNonWheelEvents() {
            return
        }

        let eventBeingResent = keyDownEventBeingResent
        WebKit.LogChannel.TextInput().debugLog
            .log("keyDown:\(event, privacy: .public)\(eventBeingResent === event ? " (re-sent)" : "", privacy: .public)")

        // We could be receiving a key down from AppKit if we have re-sent an event that maps to an action that is
        // currently unavailable (for example a copy when there is no range selection). If this is the case we should
        // ignore the key down.
        if eventBeingResent === event {
            protectedWebView?._web_superKeyDown(event)
            return
        }

        keyState.isTextInsertionReplacingSoftSpace = false
        interpretAndHandleKeyEvent(event, readsSoftSpace: true)
    }

    func flagsChanged(_ event: NSEvent) {
        if ignoresNonWheelEvents() {
            return
        }

        WebKit.LogChannel.TextInput().debugLog.log("flagsChanged:\(event, privacy: .public)")

        // Don't make an event from the num lock and function keys.
        if Self.eventKeyCodeIsZeroOrNumLockOrFn(event) {
            return
        }

        interpretAndHandleKeyEvent(event, readsSoftSpace: false)
    }

    @cxx
    @implementation
    func doneWithKeyEvent(_ event: WebKit.RetainPtrNSEvent, _ eventWasHandled: Bool) {
        assert(WTF.hasProcessPrivilege(.CanCommunicateWithWindowServer))

        guard let event = event.get(), event.type == .keyDown else {
            return
        }

        if eventWasHandled {
            NSCursor.setHiddenUntilMouseMoves(true)
            return
        }

        withExtendedLifetime(protectedWebView) {
            assert(keyDownEventBeingResent == nil)
            keyDownEventBeingResent = event
            NSApp._setCurrentEvent(event)
            NSApp.sendEvent(event)

            keyDownEventBeingResent = nil
        }
    }

    // MARK: - Interpreting key events

    func collectKeyboardLayoutCommandsForEvent(_ event: NSEvent) -> [WebCore.KeypressCommand] {
        if event.type != .keyDown {
            return []
        }
        return collectKeyboardLayoutCommands(forKeyDown: event, keyState)
    }

    private func collectKeyboardLayoutCommands(forKeyDown event: NSEvent, _ state: WebViewImplKeyState) -> [WebCore.KeypressCommand] {
        // Push a fresh queue at the FRONT of the deque so the synchronous interpretKeyEvents
        // call below routes our doCommandBySelector:/insertText: callbacks into our queue,
        // even if other (IM-driven) keys are also in flight at the back.
        state.pushCollectedKeypressCommandsAtFront()

        if let context = inputContext() {
            context.handleEvent(byKeyboardLayout: event)
        } else {
            protectedWebView?.interpretKeyEvents([event])
        }

        var commands = state.takeFirstCollectedKeypressCommands()

        let menu = NSApp.mainMenu
        if event.modifierFlags.contains(.function), let menu,
            menu.responds(to: #selector(NSMenu._containsItem(matching:includingDisabledItems:))),
            menu._containsItem(matching: event, includingDisabledItems: true)
        {
            commands.removeAll(where: Self.isInsertTextCommand)
        }

        return commands
    }

    func interpretKeyEvent(_ event: NSEvent, _ completionHandler: @escaping (Bool, [WebCore.KeypressCommand]) -> Void) {
        guard let inputContext = inputContext() else {
            completionHandler(false, collectKeyboardLayoutCommandsForEvent(event))
            return
        }

        if inputMethodUsesCorrectKeyEventOrder() {
            // Keydowns flow through to the IM directly. Each gets its own queue at the BACK
            // of the deque; the IM serializes its handleEventByInputMethod: processing on its
            // main thread, so its setMarkedText:/insertText:/doCommandBySelector: callbacks
            // arrive in dispatch order — the front of the deque is always the queue for the
            // keydown the IM is currently processing. Concurrent keydowns reach the IM's XPC
            // queue immediately, which avoids starving TCIM's runloop and triggering the
            // Zhuyin Traditional stall in Mail (rdar://177042301).
            //
            // Keyups instead wait in interpretKeyEventHoldingTank until the in-flight
            // keydown's IM completion has fired (and dispatched its keyboard event IPC).
            // Each keydown completion releases one keyup from the tank front, preserving
            // the strict keydown→keyup→keydown→keyup IPC ordering to the web process; the
            // released keyup dispatches handleEventByInputMethod: directly (bypassing the
            // tank-check) so it doesn't re-tank when other keydowns are still in flight.
            let state = keyState
            if event.type == .keyDown {
                state.pushCollectedKeypressCommandsAtBack()
            } else if !state.collectedKeypressCommands.isEmpty {
                state.holdInterpretKeyEvent { impl in
                    let weakThis = WebKit.CxxInteropSupport.makeWeakPtr(impl)
                    WebKit.LogChannel.TextInput().debugLog.log("-> handleEventByInputMethod:\(event, privacy: .public) (released keyup)")
                    guard let context = impl.inputContext() else {
                        return
                    }
                    WebKit.WebViewImpl.handleEventByInputMethodForSwift(context, event) { handled in
                        if weakThis.get() == nil {
                            completionHandler(false, [])
                            return
                        }
                        // Released keyups don't take from the deque or produce commands; they
                        // just need their keyboard-event IPC dispatched.
                        completionHandler(handled, [])
                    }
                }
                return
            }
        }

        WebKit.LogChannel.TextInput().debugLog.log("-> handleEventByInputMethod:\(event, privacy: .public)")
        let weakThis = WebKit.CxxInteropSupport.makeWeakPtr(self)
        WebKit.WebViewImpl.handleEventByInputMethodForSwift(inputContext, event) { inputMethodDidHandleEvent in
            guard let impl = weakThis.get() else {
                completionHandler(false, [])
                return
            }

            let state = impl.keyState
            let isKeyDown = event.type == .keyDown
            var commands: [WebCore.KeypressCommand] = []
            if impl.inputMethodUsesCorrectKeyEventOrder() && isKeyDown {
                assert(!state.collectedKeypressCommands.isEmpty)
                commands = state.takeFirstCollectedKeypressCommands()
                state.stagedMarkedRange = nil
            }

            var hasInsertText = false
            var hasOnlyInsertText = !commands.isEmpty
            var insertTextLengthFromInputMethod = 0
            for command in commands {
                if WebKit.WebViewImpl.isInsertTextCommand(command) {
                    hasInsertText = true
                    insertTextLengthFromInputMethod += Int(command.text.length())
                } else {
                    hasOnlyInsertText = false
                }
            }

            // The Hindi InScript IM (and other Indic IMs) sometimes commit a marked-text composition via insertText:
            // with only a prefix of the keystroke's characters and rely on the keyboard-layout pass to provide the
            // suffix. Concretely, after the virama is marked via setMarkedText:"्", pressing the next consonant
            // ('/' → "य") fires an IM insertText:"्" that commits the marked virama, while the NSEvent's characters
            // string is "्य" — the trailing 'य' must come from collectKeyboardLayoutCommandsForEvent.
            // -[NSEvent characters] is only valid for key-typed events and raises on FlagsChanged (e.g. caps lock), so
            // gate on hasInsertText since that's a precondition anyway.
            var inputMethodCommittedPartialInsertText = false
            if hasInsertText {
                let eventCharactersLength = event.characters?.utf16.count ?? 0
                inputMethodCommittedPartialInsertText = insertTextLengthFromInputMethod < eventCharactersLength
            }

            // If the input method only produced insertText: commands (no setMarkedText:, no other commands) AND there
            // is no existing composition, this is a modeless insertion — e.g. Simple Telex or Korean Hangul typing a
            // character that commits inline. Route it through the keypress flow (handled=NO) so the keydown reports
            // the real keyCode, a keypress fires, and executeKeypressCommandsInternal runs the insertText: during the
            // Char phase with underlyingEvent=keypress. Composition activity (setMarkedText:), and insertText: that
            // commits an existing composition (e.g. Japanese Enter on a marked candidate), keep handled=YES so the
            // keydown reports keyCode 229 and google.com's keyCode==13 listener doesn't treat it as a real Enter.
            var handled = inputMethodDidHandleEvent
            if handled && hasOnlyInsertText && !impl.editorStateHasComposition() {
                handled = false
            }

            // Hindi InScript suffix case: the IM committed only a prefix of the event's characters via insertText:
            // (e.g. insertText:"्" for an event whose chars="्य"). We need the keyboard-layout pass to insert the
            // suffix character ('य'), and that suffix insertText: must execute during the Char (keypress) phase —
            // otherwise Editor::insertText runs with underlyingEvent=keydown and trips the assertion in
            // EventHandler::handleTextInputEvent. Force handled=NO so the suffix flows through the keypress path
            // naturally.
            if handled && inputMethodCommittedPartialInsertText {
                handled = false
            }

            WebKit.LogChannel.TextInput().debugLog.log("... handleEventByInputMethod\(handled ? "" : " not", privacy: .public) handled")
            if handled {
                completionHandler(true, commands)
                // Release the next held keyup (if any) so it follows this keydown's IPC, preserving sequential
                // keydown→keyup ordering to the web process.
                if isKeyDown, let entry = state.takeFirstHeldInterpretKeyEvent() {
                    entry(impl)
                }
                return
            }

            let additionalCommands = isKeyDown ? impl.collectKeyboardLayoutCommands(forKeyDown: event, state) : []
            // Append the layout pass unless the input method consumed the key with a complete "insertText:".
            //   - Input method returned YES (composing key like Korean 'm' or Vietnamese 'i', forced to NO for modeless
            //     routing): inputMethodDidHandleEvent=YES, hasOnlyInsertText=true. The input method produced the key's
            //     output; don't duplicate it with the layout pass.
            //   - Input method returned NO (commit/delimiter key like Korean or Vietnamese space):
            //     inputMethodDidHandleEvent=NO. The input method committed the composition as a side effect but did
            //     not consume the key itself. The layout pass must still handle the key character (e.g. insert the
            //     space).
            //   - Hindi InScript partial-prefix: inputMethodCommittedPartialInsertText=true always append.
            if !hasInsertText || inputMethodCommittedPartialInsertText || (!inputMethodDidHandleEvent && hasOnlyInsertText) {
                if commands.isEmpty {
                    commands = additionalCommands
                } else {
                    commands.append(contentsOf: additionalCommands)
                }
            }
            completionHandler(false, commands)
            if isKeyDown, let entry = state.takeFirstHeldInterpretKeyEvent() {
                entry(impl)
            }
        }
    }

    @cxx
    @implementation
    func inputMethodUsesCorrectKeyEventOrder() -> Bool {
        if !editorStateInputMethodUsesCorrectKeyEventOrder() {
            return false
        }

        if !hasMainFrameForSwift() {
            return false
        }

        if editorStateInputMethodMustUseCompositionEvents() {
            let selectedInputSource = inputContext()?.selectedKeyboardInputSource
            if selectedInputSource == "com.apple.inputmethod.VietnameseIM.VietnameseSimpleTelex"
                || selectedInputSource == "com.apple.inputmethod.Korean.2SetKorean"
            {
                return false
            }
        }
        return true
    }

    // MARK: - Commands

    func doCommandBySelector(_ selector: Selector) {
        WebKit.LogChannel.TextInput().debugLog.log("doCommandBySelector:\"\(NSStringFromSelector(selector), privacy: .public)\"")

        let state = keyState
        if !state.collectedKeypressCommands.isEmpty {
            let command = WebCore.KeypressCommand(WTF.String(NSStringFromSelector(selector) as NSString))
            state.appendToFirstCollectedKeypressCommands(command)
            WebKit.LogChannel.TextInput().debugLog.log("...stored")
            protectedPage.registerKeypressCommandName(command.commandName)
        } else {
            // FIXME: Send the command to Editor synchronously and only send it along the responder chain if it's a
            // selector that does not correspond to an editing command.
            protectedWebView?._web_superDoCommand(by: selector)
        }
    }

    @cxx
    @implementation
    func clearAllEditCommands() {
        let undoTarget = undoTarget()
        if let target = undoTarget.get() {
            protectedWebView?.undoManager?.removeAllActions(withTarget: target)
        }
    }

    // MARK: - Secure event input

    @cxx
    @implementation
    func updateSecureInputState() {
        if !(window()?.isKeyWindow ?? false) || !isFocused() {
            if isInSecureInputState {
                DisableSecureEventInput()
                isInSecureInputState = false
            }
            return
        }
        // WKView has a single input context for all editable areas (except for plug-ins).
        let context = protectedWebView?._web_superInputContext()
        let isInPasswordField = editorStateIsInPasswordField()

        if isInPasswordField {
            if !isInSecureInputState {
                EnableSecureEventInput()
            }
            context?.allowedInputSourceLocales = [NSAllRomanInputSourcesLocaleIdentifier]
            WebKit.LogChannel.TextInput().debugLog.log("-> setAllowedInputSourceLocales:romanInputSources")
        } else {
            if isInSecureInputState {
                DisableSecureEventInput()
            }
            context?.allowedInputSourceLocales = nil
            WebKit.LogChannel.TextInput().debugLog.log("-> setAllowedInputSourceLocales:nil")
        }
        isInSecureInputState = isInPasswordField
    }

    @cxx
    @implementation
    func resetSecureInputState() {
        if isInSecureInputState {
            DisableSecureEventInput()
            isInSecureInputState = false
        }
    }
}

#endif // WTF_PLATFORM_MAC
