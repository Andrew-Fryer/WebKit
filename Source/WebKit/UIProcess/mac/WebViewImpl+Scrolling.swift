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

extension WebKit.WebViewImpl {
    #if ENABLE_CONTENT_INSET_BACKGROUND_FILL
    @cxx
    @implementation
    func updateScrollPocketVisibilityWhenScrolledToTopAndNonEditable() {
        guard let view = protectedWebView else {
            return
        }
        if view._usesAutomaticContentInsetBackgroundFill, pageIsScrolledToTopValue(), !protectedPage.isEditable() {
            view._addReason(toHideTopScrollPocket: .ScrolledToTop)
        } else {
            view._removeReason(toHideTopScrollPocket: .ScrolledToTop)
        }
    }

    @cxx
    @implementation
    func updateTopScrollPocketCaptureColor() {
        guard let view = protectedWebView else {
            topScrollPocketObject?.captureColor = nil
            return
        }
        if view._usesAutomaticContentInsetBackgroundFill {
            return
        }

        var captureColor = view._overrideTopScrollEdgeEffectColor
        if captureColor == nil {
            captureColor = view._sampledTopFixedPositionContentColor
        }

        if captureColor == nil {
            let backgroundColor = protectedPage.underPageBackgroundColorIgnoringPlatformColor()
            if backgroundColor.isValid() {
                let cocoaColor = WebCore.cocoaColor(backgroundColor)
                captureColor = cocoaColor.get()
            } else {
                captureColor = NSColor.controlBackgroundColor
            }
        }

        captureColor = view._adjustedColorForTopContentInsetColor(fromUIDelegate: captureColor)
        topScrollPocketObject?.captureColor = captureColor

        let attachedInspectorWebViewPointer = view._horizontallyAttachedInspectorWebView
        if let attachedInspectorWebView = attachedInspectorWebViewPointer.get() {
            attachedInspectorWebView._overrideTopScrollEdgeEffectColor = captureColor
        }
    }
    #endif // ENABLE_CONTENT_INSET_BACKGROUND_FILL

    @cxx
    @implementation
    func scrollToRect(_ targetRect: WebCore.FloatRect, _ origin: WebCore.FloatPoint) {
        protectedPage.scrollToRect(targetRect, origin)
    }

    @cxx
    @implementation
    func setOverlayScrollbarStyle(_ scrollbarStyle: WebKit.OptionalScrollbarOverlayStyle) {
        protectedPage.setOverlayScrollbarStyle(scrollbarStyle)
    }

    @cxx
    @implementation
    func overlayScrollbarStyle() -> WebKit.OptionalScrollbarOverlayStyle {
        protectedPage.overlayScrollbarStyle()
    }
}

#endif // WTF_PLATFORM_MAC
