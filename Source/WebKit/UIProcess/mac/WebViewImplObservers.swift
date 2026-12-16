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
private import pal.spi.mac.NSWindowSPI

// MARK: - WKFlippedView

@objc
@implementation
extension WKFlippedView {
    override init(frame frameRect: NSRect) {
        super.init(frame: frameRect)
        commonInitialize()
    }

    required init?(coder: NSCoder) {
        super.init(coder: coder)
        commonInitialize()
    }

    @nonobjc
    private final func commonInitialize() {
        autoresizingMask = [.width, .height]
    }

    nonisolated override var isFlipped: Bool {
        true
    }
}

// MARK: - WKAccessibilitySettingsObserver

@objc
@implementation
extension WKAccessibilitySettingsObserver {
    @nonobjc
    private weak var webView: WKWebView?

    init(webView: WKWebView) {
        self.webView = webView
        super.init()

        NSWorkspace.shared.notificationCenter.addObserver(
            self,
            selector: #selector(settingsDidChange(_:)),
            name: NSWorkspace.accessibilityDisplayOptionsDidChangeNotification,
            object: nil
        )
    }

    isolated deinit {
        NSWorkspace.shared.notificationCenter.removeObserver(
            self,
            name: NSWorkspace.accessibilityDisplayOptionsDidChangeNotification,
            object: nil
        )
    }

    @objc(_settingsDidChange:)
    private func settingsDidChange(_ notification: NSNotification) {
        webView?._impl()?.accessibilitySettingsDidChange()
    }
}

// MARK: - WKWindowVisibilityObserver

@objc
@implementation
extension WKWindowVisibilityObserver {
    @nonobjc
    private weak var webView: WKWebView?

    @nonobjc
    private weak var window: NSWindow?

    @nonobjc
    private var didRegisterForLookupPopoverCloseNotifications = false

    @nonobjc
    private var shouldObserveFontPanel = false

    @nonobjc
    private var fontPanelVisibilityObservation: NSKeyValueObservation?

    @nonobjc
    private var contentLayoutRectObservation: NSKeyValueObservation?

    @nonobjc
    private var titlebarAppearsTransparentObservation: NSKeyValueObservation?

    init(webView: WKWebView) {
        precondition(WTF.isMainRunLoop())
        self.webView = webView
        super.init()

        NSWorkspace.shared.notificationCenter.addObserver(
            self,
            selector: #selector(activeSpaceDidChange(_:)),
            name: NSWorkspace.activeSpaceDidChangeNotification,
            object: nil
        )
    }

    isolated deinit {
        stopObserving()

        NotificationCenter.default.removeObserver(self)
        NSWorkspace.shared.notificationCenter.removeObserver(self)
    }

    func startObserving(_ window: NSWindow?) {
        precondition(WTF.isMainRunLoop())

        if self.window === window {
            return
        }

        stopObserving()

        self.window = window
        guard let window else {
            return
        }

        let center = NotificationCenter.default

        // An NSView derived object such as WKView cannot observe these notifications, because NSView itself observes them.
        center.addObserver(
            self,
            selector: #selector(windowDidOrderOffScreen(_:)),
            name: .NSWindowDidOrderOffScreen,
            object: window
        )
        center.addObserver(self, selector: #selector(windowDidOrderOnScreen(_:)), name: .NSWindowDidOrderOnScreen, object: window)

        center.addObserver(self, selector: #selector(windowDidBecomeKey(_:)), name: NSWindow.didBecomeKeyNotification, object: nil)
        center.addObserver(self, selector: #selector(windowDidResignKey(_:)), name: NSWindow.didResignKeyNotification, object: nil)
        center.addObserver(self, selector: #selector(windowDidMiniaturize(_:)), name: NSWindow.didMiniaturizeNotification, object: window)
        center.addObserver(
            self,
            selector: #selector(windowDidDeminiaturize(_:)),
            name: NSWindow.didDeminiaturizeNotification,
            object: window
        )
        center.addObserver(self, selector: #selector(windowDidMove(_:)), name: NSWindow.didMoveNotification, object: window)
        center.addObserver(self, selector: #selector(windowDidResize(_:)), name: NSWindow.didResizeNotification, object: window)
        center.addObserver(self, selector: #selector(windowWillBeginSheet(_:)), name: NSWindow.willBeginSheetNotification, object: window)
        center.addObserver(
            self,
            selector: #selector(windowDidChangeBackingProperties(_:)),
            name: NSWindow.didChangeBackingPropertiesNotification,
            object: window
        )
        center.addObserver(self, selector: #selector(windowDidChangeScreen(_:)), name: NSWindow.didChangeScreenNotification, object: window)
        center.addObserver(
            self,
            selector: #selector(windowDidChangeOcclusionState(_:)),
            name: NSWindow.didChangeOcclusionStateNotification,
            object: window
        )
        center.addObserver(self, selector: #selector(windowWillClose(_:)), name: NSWindow.willCloseNotification, object: window)
        center.addObserver(
            self,
            selector: #selector(windowWillEnterOrExitFullScreen(_:)),
            name: NSWindow.willEnterFullScreenNotification,
            object: window
        )
        center.addObserver(
            self,
            selector: #selector(windowDidEnterFullScreen(_:)),
            name: NSWindow.didEnterFullScreenNotification,
            object: window
        )
        center.addObserver(
            self,
            selector: #selector(windowWillEnterOrExitFullScreen(_:)),
            name: NSWindow.willExitFullScreenNotification,
            object: window
        )
        center.addObserver(
            self,
            selector: #selector(windowDidExitFullScreen(_:)),
            name: NSWindow.didExitFullScreenNotification,
            object: window
        )

        center.addObserver(
            self,
            selector: #selector(screenDidChangeColorSpace(_:)),
            name: NSScreen.colorSpaceDidChangeNotification,
            object: nil
        )
        #if HAVE_SUPPORT_HDR_DISPLAY_APIS
        center.addObserver(
            self,
            selector: #selector(applicationShouldBeginSuppressingHDR(_:)),
            name: .NSApplicationShouldBeginSuppressingHighDynamicRangeContent,
            object: NSApp
        )
        center.addObserver(
            self,
            selector: #selector(applicationShouldEndSuppressingHDR(_:)),
            name: .NSApplicationShouldEndSuppressingHighDynamicRangeContent,
            object: NSApp
        )
        #endif

        if shouldObserveFontPanel {
            assert(fontPanelVisibilityObservation == nil)
            startObservingFontPanel()
        }

        contentLayoutRectObservation = window.observe(\.contentLayoutRect, options: [.initial]) { [weak webView] _, _ in
            MainActor.assumeIsolated {
                guard let webView else {
                    return
                }
                WebKit.implForWebView(webView)?.updateContentInsetsIfAutomatic()
            }
        }
        titlebarAppearsTransparentObservation = window.observe(\.titlebarAppearsTransparent, options: [.initial]) { [weak webView] _, _ in
            MainActor.assumeIsolated {
                guard let webView else {
                    return
                }
                WebKit.implForWebView(webView)?.updateContentInsetsIfAutomatic()
            }
        }
    }

    func stopObserving() {
        precondition(WTF.isMainRunLoop())

        if let fontPanelVisibilityObservation {
            assert(shouldObserveFontPanel)
            fontPanelVisibilityObservation.invalidate()
            self.fontPanelVisibilityObservation = nil
        }

        let window = self.window
        self.window = nil
        guard let window else {
            return
        }

        let center = NotificationCenter.default

        center.removeObserver(self, name: .NSWindowDidOrderOffScreen, object: window)
        center.removeObserver(self, name: .NSWindowDidOrderOnScreen, object: window)

        center.removeObserver(self, name: NSWindow.didBecomeKeyNotification, object: nil)
        center.removeObserver(self, name: NSWindow.didResignKeyNotification, object: nil)
        center.removeObserver(self, name: NSWindow.didMiniaturizeNotification, object: window)
        center.removeObserver(self, name: NSWindow.didDeminiaturizeNotification, object: window)
        center.removeObserver(self, name: NSWindow.didMoveNotification, object: window)
        center.removeObserver(self, name: NSWindow.didResizeNotification, object: window)
        center.removeObserver(self, name: NSWindow.willBeginSheetNotification, object: window)
        center.removeObserver(self, name: NSWindow.didChangeBackingPropertiesNotification, object: window)
        center.removeObserver(self, name: NSWindow.didChangeScreenNotification, object: window)
        center.removeObserver(self, name: NSWindow.didChangeOcclusionStateNotification, object: window)
        center.removeObserver(self, name: NSWindow.willCloseNotification, object: window)
        center.removeObserver(self, name: NSWindow.willEnterFullScreenNotification, object: window)
        center.removeObserver(self, name: NSWindow.didEnterFullScreenNotification, object: window)
        center.removeObserver(self, name: NSWindow.willExitFullScreenNotification, object: window)
        center.removeObserver(self, name: NSWindow.didExitFullScreenNotification, object: window)

        center.removeObserver(self, name: NSScreen.colorSpaceDidChangeNotification, object: nil)

        guard let contentLayoutRectObservation else {
            return
        }

        contentLayoutRectObservation.invalidate()
        self.contentLayoutRectObservation = nil
        titlebarAppearsTransparentObservation?.invalidate()
        titlebarAppearsTransparentObservation = nil
    }

    func enableObservingFontPanel() {
        precondition(WTF.isMainRunLoop())
        shouldObserveFontPanel = true
        startObservingFontPanel()
    }

    func startObservingFontPanel() {
        assert(shouldObserveFontPanel)
        if fontPanelVisibilityObservation != nil {
            return
        }

        fontPanelVisibilityObservation = NSFontPanel.shared.observe(\.isVisible, options: []) { [weak webView] _, _ in
            MainActor.assumeIsolated {
                guard let webView else {
                    return
                }
                WebKit.implForWebView(webView)?.updateFontManagerIfNeeded()
            }
        }
    }

    func startObservingLookupDismissalIfNeeded() {
        precondition(WTF.isMainRunLoop())
        if didRegisterForLookupPopoverCloseNotifications {
            return
        }

        didRegisterForLookupPopoverCloseNotifications = true
        #if !ENABLE_REVEAL
        if PAL.canLoad_Lookup_LUNotificationPopoverWillClose() {
            NotificationCenter.default.addObserver(
                self,
                selector: #selector(dictionaryLookupPopoverWillClose(_:)),
                name: PAL.get_Lookup_LUNotificationPopoverWillCloseSingleton(),
                object: nil
            )
        }
        #endif
    }

    // MARK: Notifications

    @objc(_windowDidOrderOnScreen:)
    private func windowDidOrderOnScreen(_ notification: NSNotification) {
        webView?._impl()?.windowDidOrderOnScreen()
    }

    @objc(_windowDidOrderOffScreen:)
    private func windowDidOrderOffScreen(_ notification: NSNotification) {
        webView?._impl()?.windowDidOrderOffScreen()
    }

    @objc(_windowDidBecomeKey:)
    private func windowDidBecomeKey(_ notification: NSNotification) {
        if let impl = webView?._impl() {
            impl.windowDidBecomeKey(Self.window(of: notification))
        }
    }

    @objc(_windowDidResignKey:)
    private func windowDidResignKey(_ notification: NSNotification) {
        if let impl = webView?._impl() {
            impl.windowDidResignKey(Self.window(of: notification))
        }
    }

    @nonobjc
    private static func window(of notification: NSNotification) -> NSWindow? {
        guard let object = notification.object else {
            return nil
        }
        guard let window = object as? NSWindow else {
            fatalError("A key-window notification's object is not an NSWindow")
        }
        return window
    }

    @objc(_windowDidMiniaturize:)
    private func windowDidMiniaturize(_ notification: NSNotification) {
        webView?._impl()?.windowDidMiniaturize()
    }

    @objc(_windowDidDeminiaturize:)
    private func windowDidDeminiaturize(_ notification: NSNotification) {
        webView?._impl()?.windowDidDeminiaturize()
    }

    @objc(_windowDidMove:)
    private func windowDidMove(_ notification: NSNotification) {
        webView?._impl()?.windowDidMove()
    }

    @objc(_windowDidResize:)
    private func windowDidResize(_ notification: NSNotification) {
        webView?._impl()?.windowDidResize()
    }

    @objc(_windowWillBeginSheet:)
    private func windowWillBeginSheet(_ notification: NSNotification) {
        webView?._impl()?.windowWillBeginSheet()
    }

    @objc(_windowDidChangeBackingProperties:)
    private func windowDidChangeBackingProperties(_ notification: NSNotification) {
        if let impl = webView?._impl() {
            let oldBackingScaleFactor = (notification.userInfo?[NSWindow.oldScaleFactorUserInfoKey] as? NSNumber)?.doubleValue ?? 0
            impl.windowDidChangeBackingProperties(CGFloat(oldBackingScaleFactor))
        }
    }

    @objc(_windowDidChangeScreen:)
    private func windowDidChangeScreen(_ notification: NSNotification) {
        webView?._impl()?.windowDidChangeScreen()
    }

    @objc(_windowDidChangeOcclusionState:)
    private func windowDidChangeOcclusionState(_ notification: NSNotification) {
        webView?._impl()?.windowDidChangeOcclusionState()
    }

    @objc(_windowWillClose:)
    private func windowWillClose(_ notification: NSNotification) {
        webView?._impl()?.windowWillClose()
    }

    @objc(_screenDidChangeColorSpace:)
    private func screenDidChangeColorSpace(_ notification: NSNotification) {
        webView?._impl()?.screenDidChangeColorSpace()
    }

    #if HAVE_SUPPORT_HDR_DISPLAY_APIS
    @objc(_applicationShouldBeginSuppressingHDR:)
    private func applicationShouldBeginSuppressingHDR(_ notification: NSNotification) {
        webView?._impl()?.applicationShouldSuppressHDR(true)
    }

    @objc(_applicationShouldEndSuppressingHDR:)
    private func applicationShouldEndSuppressingHDR(_ notification: NSNotification) {
        webView?._impl()?.applicationShouldSuppressHDR(false)
    }
    #endif

    #if !ENABLE_REVEAL
    @objc(_dictionaryLookupPopoverWillClose:)
    private func dictionaryLookupPopoverWillClose(_ notification: NSNotification) {
        webView?._impl()?.clearTextIndicatorWithAnimation(.None)
    }
    #endif

    @objc(_windowDidEnterFullScreen:)
    private func windowDidEnterFullScreen(_ notification: NSNotification) {
        webView?._impl()?.windowDidEnterOrExitFullScreen(true)
    }

    @objc(_windowDidExitFullScreen:)
    private func windowDidExitFullScreen(_ notification: NSNotification) {
        webView?._impl()?.windowDidEnterOrExitFullScreen(false)
    }

    @objc(_windowWillEnterOrExitFullScreen:)
    private func windowWillEnterOrExitFullScreen(_ notification: NSNotification) {
        webView?._impl()?.windowWillEnterOrExitFullScreen()
    }

    @objc(_activeSpaceDidChange:)
    private func activeSpaceDidChange(_ notification: NSNotification) {
        webView?._impl()?.activeSpaceDidChange()
    }
}

// Reflection would read main-actor state from any thread.
extension WKAccessibilitySettingsObserver: CustomReflectable {
    nonisolated var customMirror: Mirror { Mirror(self, children: [:]) }
}

// Reflection would read main-actor state from any thread.
extension WKWindowVisibilityObserver: CustomReflectable {
    nonisolated var customMirror: Mirror { Mirror(self, children: [:]) }
}

// MARK: - WKMouseTrackingObserver

@objc
@implementation
extension WKMouseTrackingObserver {
    @nonobjc
    private weak var webView: WKWebView?

    @nonobjc
    private var viewIsTopmostAtLastMouseLocation = false

    init(webView: WKWebView) {
        self.webView = webView
        super.init()
    }

    @nonobjc
    private final func updateViewIsTopmostAtMouseLocation(_ event: NSEvent) -> Bool {
        guard let webView, let impl = webView._impl() else {
            return false
        }

        let point = impl.contentViewSuperviewForSwift()?.convert(event.locationInWindow, from: nil) ?? .zero
        let hitView = impl.window()?.contentView?.hitTest(point)
        viewIsTopmostAtLastMouseLocation = hitView?.isDescendant(of: webView) ?? false
        return viewIsTopmostAtLastMouseLocation
    }

    @objc(mouseMoved:)
    private func mouseMoved(_ event: NSEvent) {
        if let impl = webView?._impl(), updateViewIsTopmostAtMouseLocation(event) {
            impl.mouseMoved(WebKit.RetainPtrNSEvent(event), .Default)
        }
    }

    @objc(mouseEntered:)
    private func mouseEntered(_ event: NSEvent) {
        if let impl = webView?._impl(), updateViewIsTopmostAtMouseLocation(event) {
            impl.mouseEntered(WebKit.RetainPtrNSEvent(event))
        }
    }

    @objc(mouseExited:)
    private func mouseExited(_ event: NSEvent) {
        if let impl = webView?._impl(), viewIsTopmostAtLastMouseLocation {
            impl.mouseExited(WebKit.RetainPtrNSEvent(event))
        }
    }
}

// Reflection would read main-actor state from any thread.
extension WKMouseTrackingObserver: CustomReflectable {
    nonisolated var customMirror: Mirror { Mirror(self, children: [:]) }
}

#endif // WTF_PLATFORM_MAC
