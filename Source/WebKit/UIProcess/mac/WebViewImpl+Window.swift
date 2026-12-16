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
private import pal.spi.mac.NSScrollerImpSPI
import wtf

extension WebKit.WebViewImpl {
    private static let isVisibleState = WebCore.ActivityState.IsVisible.rawValue
    private static let windowIsActiveState = WebCore.ActivityState.WindowIsActive.rawValue
    private static let isInWindowState = WebCore.ActivityState.IsInWindow.rawValue

    private static func objectLogPointer(_ object: AnyObject?) -> String {
        "0x" + String(object.map { UInt(bitPattern: ObjectIdentifier($0)) } ?? 0, radix: 16)
    }

    private func logPointer() -> String {
        logIdentifierForSwift().description
    }

    // MARK: - The process

    @cxx
    @implementation
    func processWillSwap() {
        handleProcessSwapOrExit()
        protectedGestureController?.disconnectFromProcess()
    }

    @cxx
    @implementation
    func processDidExit() {
        clearPendingMouseEvents()
        handleProcessSwapOrExit()
        clearGestureController()
    }

    @cxx
    @implementation
    func pageClosed() {
        updateRemoteAccessibilityRegistration(false)

        #if ENABLE_DOCUMENT_PIP
        // https://wicg.github.io/document-picture-in-picture/#close-on-destroy
        closeDocumentPictureInPictureWindowController()
        #endif
    }

    // MARK: - The window

    @cxx
    @implementation
    func windowNumber() -> Int {
        window()?.windowNumber ?? 0
    }

    @cxx
    @implementation
    func windowDidOrderOffScreen() {
        let page = protectedPage
        WebKit.LogChannel.ActivityState().debugLog
            .log("WebViewImpl \(self.logPointer(), privacy: .public) (page \(page.identifier().toUInt64())) windowDidOrderOffScreen")
        page.activityStateDidChange(.fromRaw(Self.isVisibleState | Self.windowIsActiveState), .Deferrable, .Asynchronous)
    }

    @cxx
    @implementation
    func windowDidOrderOnScreen() {
        let page = protectedPage
        WebKit.LogChannel.ActivityState().debugLog
            .log("WebViewImpl \(self.logPointer(), privacy: .public) (page \(page.identifier().toUInt64())) windowDidOrderOnScreen")
        page.activityStateDidChange(.fromRaw(Self.isVisibleState | Self.windowIsActiveState), .Deferrable, .Asynchronous)
    }

    @cxx
    @implementation
    func windowDidMiniaturize() {
        protectedPage.activityStateDidChange(.fromRaw(Self.isVisibleState), .Deferrable, .Asynchronous)
    }

    @cxx
    @implementation
    func windowDidDeminiaturize() {
        protectedPage.activityStateDidChange(.fromRaw(Self.isVisibleState), .Deferrable, .Asynchronous)
    }

    @cxx
    @implementation
    func windowDidMove() {
        updateWindowAndViewFrames()
    }

    @cxx
    @implementation
    func windowDidResize() {
        updateWindowAndViewFrames()
    }

    @cxx
    @implementation
    func windowWillBeginSheet() {
        #if ENABLE_POINTER_LOCK
        protectedPage.resetPointerLockState()
        #endif
    }

    @cxx
    @implementation
    func windowDidChangeBackingProperties(_ oldBackingScaleFactor: CGFloat) {
        let newBackingScaleFactor = CGFloat(intrinsicDeviceScaleFactor())
        if oldBackingScaleFactor == newBackingScaleFactor {
            return
        }

        protectedPage.setIntrinsicDeviceScaleFactor(Float(newBackingScaleFactor))
    }

    @cxx
    @implementation
    func windowDidChangeScreen() {
        let window = targetWindowForMovePreparationForSwift() ?? self.window()
        let displayID = WebCore.displayID(window?.screen)
        protectedPage.windowScreenDidChange(displayID)
    }

    @cxx
    @implementation
    func windowWillClose() {
        resetSecureInputState()
    }

    @cxx
    @implementation
    func applicationShouldSuppressHDR(_ suppress: Bool) {
        protectedPage.setShouldSuppressHDR(suppress)
    }

    @cxx
    @implementation
    func mightBeginScrollWhileInactive() -> Bool {
        // Legacy style scrollbars have design details that rely on tracking the mouse all the time.
        _NSRecommendedScrollerStyle() == .legacy
    }

    // MARK: - Moving to a window

    @cxx
    @implementation
    func viewDidMoveToWindow() {
        let window = targetWindowForMovePreparationForSwift() ?? self.window()

        WebKit.LogChannel.ActivityState().debugLog
            .log(
                "WebViewImpl \(self.logPointer(), privacy: .public) viewDidMoveToWindow \(Self.objectLogPointer(window), privacy: .public)"
            )

        let page = protectedPage
        if window != nil {
            windowDidChangeScreen()

            var activityStateChanges = Self.windowIsActiveState | Self.isVisibleState
            if isDeferringViewInWindowChanges() {
                viewInWindowChangeWasDeferred = true
            } else {
                activityStateChanges |= Self.isInWindowState
            }
            page.activityStateDidChange(.fromRaw(activityStateChanges), .Deferrable, .Asynchronous)

            updateWindowAndViewFrames()

            accessibilityRegisterUIProcessTokens()

            #if ENABLE_AX_CUSTOM_COLOR_MODE
            // The preference may already be set at launch (before the web process is running, so
            // preferencesDidChange won't have fired), so evaluate visibility now that we're in a window.
            updateAXCustomColorModeControlsVisibility()
            #endif

            if hasImmediateActionGestureRecognizer() {
                let recognizerPointer = immediateActionGestureRecognizer()
                if let recognizer = recognizerPointer.get(), let webView = protectedWebView,
                    !webView.gestureRecognizers.contains(recognizer), !ignoresNonWheelEvents(), allowsLinkPreview()
                {
                    webView.addGestureRecognizer(recognizer)
                }
            }
        } else {
            var activityStateChanges = Self.windowIsActiveState | Self.isVisibleState
            if isDeferringViewInWindowChanges() {
                viewInWindowChangeWasDeferred = true
            } else {
                activityStateChanges |= Self.isInWindowState
            }
            page.activityStateDidChange(.fromRaw(activityStateChanges), .Deferrable, .Asynchronous)

            dismissContentRelativeChildWindowsWithAnimation(false)
            page.closeSharedPreviewPanelIfNecessary()

            updateWindowAndViewFrames()

            if hasImmediateActionGestureRecognizer() {
                // Work around <rdar://problem/22646404> by explicitly cancelling the animation.
                cancelImmediateActionAnimation()
                let recognizerPointer = immediateActionGestureRecognizer()
                if let recognizer = recognizerPointer.get() {
                    protectedWebView?.removeGestureRecognizer(recognizer)
                }
            }

            removeFlagsChangedEventMonitor()
        }

        page.setIntrinsicDeviceScaleFactor(intrinsicDeviceScaleFactor())
        page.webViewDidMoveToWindow()

        #if ENABLE_SCROLL_POCKET_IN_FULLSCREEN
        let isInNativeFullScreen = window?.styleMask.contains(.fullScreen) ?? false
        page.setWindowIsInNativeFullScreen(isInNativeFullScreen ? .Yes : .No)
        #endif
    }

    @cxx
    @implementation
    func viewDidHide() {
        let page = protectedPage
        WebKit.LogChannel.ActivityState().debugLog
            .log("WebViewImpl \(self.logPointer(), privacy: .public) (page \(page.identifier().toUInt64())) viewDidHide")
        page.activityStateDidChange(.fromRaw(Self.isVisibleState), .Deferrable, .Asynchronous)
        updateTitlebarAdjacencyState()
    }

    @cxx
    @implementation
    func viewDidUnhide() {
        let page = protectedPage
        WebKit.LogChannel.ActivityState().debugLog
            .log("WebViewImpl \(self.logPointer(), privacy: .public) (page \(page.identifier().toUInt64())) viewDidUnhide")
        page.activityStateDidChange(.fromRaw(Self.isVisibleState), .Deferrable, .Asynchronous)
        updateTitlebarAdjacencyState()
    }

    @cxx
    @implementation
    func activeSpaceDidChange() {
        let page = protectedPage
        WebKit.LogChannel.ActivityState().debugLog
            .log("WebViewImpl \(self.logPointer(), privacy: .public) (page \(page.identifier().toUInt64())) activeSpaceDidChange")
        page.activityStateDidChange(.fromRaw(Self.isVisibleState), .Deferrable, .Asynchronous)
    }

    @cxx
    @implementation
    func beginDeferringViewInWindowChanges() {
        if isDeferringViewInWindowChanges() {
            NSLog("beginDeferringViewInWindowChanges was called while already deferring view-in-window changes!")
            return
        }

        storeShouldDeferViewInWindowChanges(true)
    }

    @cxx
    @implementation
    func endDeferringViewInWindowChanges() {
        if !isDeferringViewInWindowChanges() {
            NSLog("endDeferringViewInWindowChanges was called without beginDeferringViewInWindowChanges!")
            return
        }

        storeShouldDeferViewInWindowChanges(false)

        if viewInWindowChangeWasDeferred {
            flushPendingObscuredContentInsetChanges()
            let page = protectedPage
            page.activityStateDidChange(.fromRaw(Self.isInWindowState), .Deferrable, .Asynchronous)
            viewInWindowChangeWasDeferred = false
            page.webViewDidMoveToWindow()
        }
    }

    @cxx
    @implementation
    func endDeferringViewInWindowChangesSync() {
        if !isDeferringViewInWindowChanges() {
            NSLog("endDeferringViewInWindowChangesSync was called without beginDeferringViewInWindowChanges!")
            return
        }

        storeShouldDeferViewInWindowChanges(false)

        if viewInWindowChangeWasDeferred {
            flushPendingObscuredContentInsetChanges()
            let page = protectedPage
            page.activityStateDidChange(.fromRaw(Self.isInWindowState), .Deferrable, .Asynchronous)
            viewInWindowChangeWasDeferred = false
            page.webViewDidMoveToWindow()
        }
    }

    // MARK: - Live resize

    @cxx
    @implementation
    func viewWillStartLiveResize() {
        protectedPage.viewWillStartLiveResize()
    }

    @cxx
    @implementation
    func viewDidEndLiveResize() {
        protectedPage.viewWillEndLiveResize()
    }

    // MARK: - Focus

    @cxx
    @implementation
    func takeFocus(_ direction: WebCore.FocusDirection) {
        guard let webView = protectedWebView, let window = self.window() else {
            return
        }

        if direction == .Forward {
            // Since we're trying to move focus out of m_webView, and because
            // m_webView may contain subviews within it, we ask it for the next key
            // view of the last view in its key view loop. This makes m_webView
            // behave as if it had no subviews, which is the behavior we want.
            if let lastView = webView._findLastViewInKeyViewLoop() {
                window.selectKeyView(following: lastView)
            }
        } else {
            window.selectKeyView(preceding: webView)
        }
    }

    @cxx
    @implementation
    func isFocused() -> Bool {
        if inBecomeFirstResponderValue() {
            return true
        }
        if inResignFirstResponderValue() {
            return false
        }
        return window()?.firstResponder === protectedWebView
    }
}

#endif // WTF_PLATFORM_MAC
