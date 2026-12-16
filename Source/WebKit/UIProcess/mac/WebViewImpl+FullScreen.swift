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
internal import pal.spi.mac.NSAppearanceSPI

extension WebKit.WebViewImpl {
    // MARK: - Window full screen

    @cxx
    @implementation
    func windowWillEnterOrExitFullScreen() {
        windowIsEnteringOrExitingFullScreen = true
    }

    @cxx
    @implementation
    func windowDidEnterOrExitFullScreen(_ windowIsInFullScreen: Bool) {
        windowIsEnteringOrExitingFullScreen = false

        #if ENABLE_SCROLL_POCKET_IN_FULLSCREEN
        protectedPage.setWindowIsInNativeFullScreen(windowIsInFullScreen ? .Yes : .No)
        #endif

        #if ENABLE_CONTENT_INSET_BACKGROUND_FILL
        updateScrollPocket()
        #endif
    }

    // MARK: - Titlebar

    @cxx
    @implementation
    func hasScrolledContentsUnderTitlebar() -> Bool {
        isRegisteredScrollViewSeparatorTrackingAdapter && !pageIsScrolledToTopValue()
    }

    #if ENABLE_SCROLL_POCKET_IN_FULLSCREEN
    @cxx
    @implementation
    func setFullScreenTitlebarOverlayHeight(_ height: CGFloat) {
        if !(protectedWebView?._scrollPocketInFullscreenEnabled() ?? false) {
            return
        }

        if fullScreenTitlebarOverlayHeight() == height {
            return
        }

        let wasRevealed = fullScreenTitlebarOverlayHeight() > 0
        storeFullScreenTitlebarOverlayHeight(height)
        let isRevealed = fullScreenTitlebarOverlayHeight() > 0
        if wasRevealed != isRevealed {
            protectedPage.setFullScreenTitlebarOverlayIsRevealed(isRevealed)
        }

        updateScrollPocket()
    }

    @cxx
    @implementation
    func isInElementFullScreenWindow() -> Bool {
        #if ENABLE_FULLSCREEN_API
        guard let controller = fullScreenWindowControllerValue else {
            return false
        }
        guard let window = window() else {
            return false
        }
        return window === controller.window
        #else
        false
        #endif
    }
    #endif

    @cxx
    @implementation
    func updateTitlebarAdjacencyState() {
        let window = window()
        guard let view = protectedWebView else {
            isRegisteredScrollViewSeparatorTrackingAdapter = false
            return
        }
        let visible = !view.isHiddenOrHasHiddenAncestor
        let topOfWindowContentLayoutRectInSelf = NSMinY(view.convert(window?.contentLayoutRect ?? .zero, from: nil))
        let topOfWindowContentLayoutRectAdjacent = NSMinY(view.bounds) <= topOfWindowContentLayoutRectInSelf

        let shouldRegister = topOfWindowContentLayoutRectAdjacent && visible && view.effectiveAppearance._usesMetricsAppearance()
        let isRegistered = isRegisteredScrollViewSeparatorTrackingAdapter

        if shouldRegister, !isRegistered {
            isRegisteredScrollViewSeparatorTrackingAdapter = window?.register(view) ?? false
        } else if !shouldRegister, isRegistered {
            window?.unregisterScrollViewSeparatorTrackingAdapter(view)
            isRegisteredScrollViewSeparatorTrackingAdapter = false
        }
    }

    // MARK: - Element full-screen window controller

    #if ENABLE_FULLSCREEN_API
    @cxx
    @implementation
    func hasFullScreenWindowController() -> Bool {
        fullScreenWindowControllerValue != nil
    }

    @cxx
    @implementation
    func closeFullScreenWindowController() {
        guard let controller = fullScreenWindowControllerValue else {
            return
        }

        controller.close()
        fullScreenWindowControllerValue = nil
    }
    #endif

    #if ENABLE_DOCUMENT_PIP
    // MARK: - Document Picture-in-Picture

    @cxx
    @implementation
    func closeDocumentPictureInPictureWindowController() {
        if let controller = documentPictureInPictureWindowController {
            documentPictureInPictureWindowController = nil
            controller.close()
        }
    }

    @cxx
    @implementation
    func documentPictureInPictureWindowControllerDidClose(_ controller: WebKit.RetainPtrWKDocumentPictureInPictureWindowController) {
        if documentPictureInPictureWindowController === controller.get() {
            documentPictureInPictureWindowController = nil
        }
    }
    #endif

    // MARK: - Text indicator layer and media controls

    @cxx
    @implementation
    func videoControlsManagerDidChange() {
        #if HAVE_TOUCH_BAR
        updateTouchBar()
        #endif

        #if ENABLE_FULLSCREEN_API
        if let controller = fullScreenWindowControllerValue {
            controller.videoControlsManagerDidChange()
        }
        #endif
    }

    // MARK: - Playback controls manager (Picture-in-Picture)

    #if HAVE_TOUCH_BAR
    #if ENABLE_WEB_PLAYBACK_CONTROLS_MANAGER
    private func playbackControlsManager() -> WebPlaybackControlsManager? {
        let manager = playbackControlsManagerForSwift()
        return manager.get()
    }

    @cxx
    @implementation
    func isPictureInPictureActive() -> Bool {
        playbackControlsManager()?.isPictureInPictureActive ?? false
    }

    @cxx
    @implementation
    func togglePictureInPicture() {
        playbackControlsManager()?.togglePictureInPicture()
    }

    @cxx
    @implementation
    func isInWindowFullscreenActive() -> Bool {
        guard let interface = playbackSessionInterface() else {
            return false
        }
        return interface.isInWindowFullscreenActive()
    }

    @cxx
    @implementation
    func enterInWindowFullscreen() {
        if let interface = playbackSessionInterface() {
            interface.enterInWindowFullscreen()
        }
    }

    @cxx
    @implementation
    func exitInWindowFullscreen() {
        if let interface = playbackSessionInterface() {
            interface.exitInWindowFullscreen()
        }
    }
    #endif

    @cxx
    @implementation
    func canTogglePictureInPicture() -> Bool {
        #if ENABLE_WEB_PLAYBACK_CONTROLS_MANAGER
        playbackControlsManager()?.canTogglePictureInPicture ?? false
        #else
        false
        #endif
    }
    #endif
}

#endif // WTF_PLATFORM_MAC
