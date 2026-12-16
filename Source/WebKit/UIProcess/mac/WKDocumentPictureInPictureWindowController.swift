// Copyright (C) 2026 Apple Inc. All rights reserved.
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

// swift-format-ignore-file: AllPublicDeclarationsHaveDocumentation, NoLeadingUnderscores

#if ENABLE_DOCUMENT_PIP

import AppKit
import WebKit_Internal

// The user agent controls the size and placement of document picture-in-picture windows
// to prevent sites from covering the screen or spoofing other UI.
// https://wicg.github.io/document-picture-in-picture/#maximum-size
private let defaultContentWidth: CGFloat = 480
private let defaultContentHeight: CGFloat = 270
private let minimumContentWidth: CGFloat = 240
private let minimumContentHeight: CGFloat = 135
private let maximumScreenFraction: CGFloat = 0.5
private let screenEdgeInset: CGFloat = 20
private let cornerSnapAnimationDuration: TimeInterval = 0.2
private let dragEndPollingInterval: TimeInterval = 1.0 / 60

@objc
@implementation
extension WKDocumentPictureInPictureWindowController {
    let webView: WKWebView

    let window: NSPanel

    @nonobjc
    private weak var openerWebView: WKWebView?

    @nonobjc
    private let maximumContentSize: NSSize

    @nonobjc
    private var isClosing = false

    @nonobjc
    private var openerAppearanceObservation: NSKeyValueObservation?

    @nonobjc
    private var dragEndTimer: Timer?

    init(openerWebView: WKWebView, configuration: WKWebViewConfiguration, requestedContentSize: NSValue?, title: String?) {
        let visibleFrame = (openerWebView._impl()?.window()?.screen ?? NSScreen.main)?.visibleFrame ?? .zero
        let maximumContentSize = NSSize(
            width: max(minimumContentWidth, (NSWidth(visibleFrame) * maximumScreenFraction).rounded(.down)),
            height: max(minimumContentHeight, (NSHeight(visibleFrame) * maximumScreenFraction).rounded(.down))
        )

        let contentSize = Self.clampedContentSize(
            requestedContentSize?.sizeValue ?? NSSize(width: defaultContentWidth, height: defaultContentHeight),
            maximum: maximumContentSize
        )

        let webView = WKWebView(
            frame: NSRect(x: 0, y: 0, width: contentSize.width, height: contentSize.height),
            configuration: configuration
        )
        webView.autoresizingMask = [.width, .height]

        // https://wicg.github.io/document-picture-in-picture/#positioning
        // The initial position is chosen by the user agent: the bottom trailing corner of the opener's screen.
        // FIXME: Add support for "remembering" the last used corner of the screen
        let contentRect = NSRect(
            x: NSMaxX(visibleFrame) - contentSize.width - screenEdgeInset,
            y: NSMinY(visibleFrame) + screenEdgeInset,
            width: contentSize.width,
            height: contentSize.height
        )
        // Use a non-activating HUD panel so that interacting with the picture-in-picture window does not
        // activate the application or bring the opener's window forward, and so that the title bar is compact.
        let window = NSPanel(
            contentRect: contentRect,
            styleMask: [.titled, .closable, .resizable, .nonactivatingPanel, .utilityWindow, .hudWindow],
            backing: .buffered,
            defer: false
        )

        self.webView = webView
        self.window = window
        self.openerWebView = openerWebView
        self.maximumContentSize = maximumContentSize
        super.init()

        webView._impl()?.setHostingDocumentPictureInPictureWindowController(self)

        // Share the opener's delegates so that alerts, downloads, and similar requests from the
        // picture-in-picture window are handled by the client like those from the opener.
        // FIXME: Add UIDelegate methods for creating the WKWebView for DocumentPiP.
        webView.uiDelegate = openerWebView.uiDelegate
        webView.navigationDelegate = openerWebView.navigationDelegate

        // The HUD panel forces a dark appearance on its contents. Have the web view follow the opener's
        // appearance instead, so that moving content into the picture-in-picture window does not change
        // its color scheme.
        webView.appearance = openerWebView.effectiveAppearance
        openerAppearanceObservation = openerWebView.observe(\.effectiveAppearance) { [weak webView] openerWebView, _ in
            MainActor.assumeIsolated {
                webView?.appearance = openerWebView.effectiveAppearance
            }
        }

        window.isReleasedWhenClosed = false
        window.isRestorable = false
        window.delegate = self
        window.title = title ?? ""
        window.tabbingMode = .disallowed
        window.hidesOnDeactivate = false

        // Float above other windows, follow the user across Spaces, and appear over full screen apps,
        // but never enter full screen.
        window.isFloatingPanel = true
        window.collectionBehavior = [.canJoinAllSpaces, .fullScreenAuxiliary, .fullScreenNone, .fullScreenDisallowsTiling]

        // Only offer the close button; the window cannot be minimized, and it is resized by dragging its edges.
        window.standardWindowButton(.miniaturizeButton)?.isHidden = true
        window.standardWindowButton(.zoomButton)?.isHidden = true

        window.contentMinSize = NSSize(width: minimumContentWidth, height: minimumContentHeight)
        window.contentMaxSize = maximumContentSize
        window.contentView = webView
    }

    isolated deinit {
        dragEndTimer?.invalidate()
        openerAppearanceObservation?.invalidate()
        window.delegate = nil
    }

    // MARK: Corner snapping

    @nonobjc
    private static func clampedContentSize(_ size: NSSize, maximum: NSSize) -> NSSize {
        NSSize(
            width: min(max(size.width, minimumContentWidth), maximum.width),
            height: min(max(size.height, minimumContentHeight), maximum.height)
        )
    }

    @nonobjc
    private final func frameSnappedToNearestCorner(_ frame: NSRect) -> NSRect {
        let visibleFrame = (window.screen ?? NSScreen.main)?.visibleFrame ?? .zero
        let center = NSPoint(x: NSMidX(frame), y: NSMidY(frame))

        var frame = frame
        frame.origin.x =
            center.x < NSMidX(visibleFrame)
            ? NSMinX(visibleFrame) + screenEdgeInset : NSMaxX(visibleFrame) - NSWidth(frame) - screenEdgeInset
        frame.origin.y =
            center.y < NSMidY(visibleFrame)
            ? NSMinY(visibleFrame) + screenEdgeInset : NSMaxY(visibleFrame) - NSHeight(frame) - screenEdgeInset
        return frame
    }

    @nonobjc
    private final func snapToNearestCorner() {
        // Like video picture-in-picture, holding Command while moving the window places it freely.
        if isClosing || NSEvent.modifierFlags.contains(.command) {
            return
        }

        let snappedFrame = frameSnappedToNearestCorner(window.frame)
        if NSEqualRects(snappedFrame, window.frame) {
            return
        }

        let window = window
        NSAnimationContext.runAnimationGroup { context in
            context.duration = cornerSnapAnimationDuration
            window.animator().setFrame(snappedFrame, display: true)
        }
    }

    @nonobjc
    private final func waitForDragToEnd() {
        // The window server moves the window without delivering the mouse-up to the application,
        // so poll for the mouse button being released to detect the end of the drag.
        dragEndTimer?.invalidate()
        dragEndTimer = Timer.scheduledTimer(
            timeInterval: dragEndPollingInterval,
            target: DragEndTimerTarget(controller: self),
            selector: #selector(DragEndTimerTarget.timerFired(_:)),
            userInfo: nil,
            repeats: true
        )
    }

    @nonobjc
    fileprivate final func dragEndTimerFired() {
        if NSEvent.pressedMouseButtons & 1 != 0 {
            return
        }
        dragEndTimer?.invalidate()
        dragEndTimer = nil
        snapToNearestCorner()
    }

    func show() {
        if isClosing {
            return
        }
        window.makeKeyAndOrderFront(nil)
    }

    func focus() {
        show()
    }

    func close() {
        if isClosing {
            return
        }
        window.close()
    }

    func setWindowFrame(_ windowFrame: NSRect) {
        if isClosing {
            return
        }

        // https://wicg.github.io/document-picture-in-picture/#moving-the-pip-window
        // Only the size of the window may be changed by the page. Keep a window that is snapped to a
        // corner anchored to that corner; otherwise keep its top-left corner fixed.
        let currentFrame = window.frame
        let isSnappedToCorner = NSEqualRects(currentFrame, frameSnappedToNearestCorner(currentFrame))
        var contentRect = window.contentRect(forFrameRect: NSRect(x: 0, y: 0, width: NSWidth(windowFrame), height: NSHeight(windowFrame)))
        contentRect.size = Self.clampedContentSize(contentRect.size, maximum: maximumContentSize)
        var newFrame = window.frameRect(forContentRect: contentRect)
        newFrame.origin = NSPoint(x: NSMinX(currentFrame), y: NSMaxY(currentFrame) - NSHeight(newFrame))
        if isSnappedToCorner {
            let visibleFrame = window.screen?.visibleFrame ?? .zero
            newFrame.origin.x =
                NSMidX(currentFrame) < NSMidX(visibleFrame) ? NSMinX(currentFrame) : NSMaxX(currentFrame) - NSWidth(newFrame)
            newFrame.origin.y =
                NSMidY(currentFrame) < NSMidY(visibleFrame) ? NSMinY(currentFrame) : NSMaxY(currentFrame) - NSHeight(newFrame)
        }
        window.setFrame(newFrame, display: true, animate: false)
    }

    // MARK: NSWindowDelegate

    @objc(windowWillMove:)
    func windowWillMove(_ notification: Notification) {
        waitForDragToEnd()
    }

    @objc(windowDidEndLiveResize:)
    func windowDidEndLiveResize(_ notification: Notification) {
        snapToNearestCorner()
    }

    @objc(windowWillClose:)
    func windowWillClose(_ notification: Notification) {
        if isClosing {
            return
        }
        isClosing = true

        dragEndTimer?.invalidate()
        dragEndTimer = nil

        withExtendedLifetime(self) {
            openerAppearanceObservation?.invalidate()
            openerAppearanceObservation = nil
            webView._close()

            if let openerWebView, let openerImpl = openerWebView._impl() {
                openerImpl.documentPictureInPictureWindowControllerDidClose(.init(self))
            }
        }
    }
}

@MainActor
private final class DragEndTimerTarget: NSObject {
    private weak var controller: WKDocumentPictureInPictureWindowController?

    init(controller: WKDocumentPictureInPictureWindowController) {
        self.controller = controller
    }

    @objc
    func timerFired(_ timer: Timer) {
        guard let controller else {
            timer.invalidate()
            return
        }
        controller.dragEndTimerFired()
    }
}

// Reflection would read main-actor state from any thread.
extension WKDocumentPictureInPictureWindowController: CustomReflectable {
    nonisolated var customMirror: Mirror { Mirror(self, children: [:]) }
}

#endif // ENABLE_DOCUMENT_PIP
