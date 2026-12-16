// Copyright (C) 2023 Apple Inc. All rights reserved.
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

#if WTF_PLATFORM_MAC && HAVE_REDESIGNED_TEXT_CURSOR

import AppKit
import WebKit_Internal
internal import WebCore
import wtf

@objc
@implementation
extension _WKWebViewTextInputNotifications {
    private weak var view: WKWebView?
    private var currentCaretType: WebCore.CaretAnimatorType = .Default

    @objc(initWithView:)
    init(view: WKWebView?) {
        self.view = view
        super.init()
    }

    @objc(subscribedNotificationsForView:)
    class func subscribedNotifications(for view: WKWebView?) -> _WKWebViewTextInputNotifications? {
        if !WebCore.redesignedTextCursorEnabled() {
            return nil
        }

        let textInputNotifications = _WKWebViewTextInputNotifications(view: view)

        let center = NotificationCenter.default
        center.addObserver(
            textInputNotifications,
            selector: #selector(dictationDidStart),
            name: NSNotification.Name("_NSTextInputContextDictationDidStartNotification"),
            object: nil
        )
        center.addObserver(
            textInputNotifications,
            selector: #selector(dictationDidEnd),
            name: NSNotification.Name("_NSTextInputContextDictationDidEndNotification"),
            object: nil
        )
        center.addObserver(
            textInputNotifications,
            selector: #selector(dictationDidPause),
            name: NSNotification.Name("_NSTextInputContextDictationDidPauseNotification"),
            object: nil
        )
        center.addObserver(
            textInputNotifications,
            selector: #selector(dictationDidResume),
            name: NSNotification.Name("_NSTextInputContextDictationDidResumeNotification"),
            object: nil
        )

        return textInputNotifications
    }

    @objc(caretType)
    func caretType() -> WebCore.CaretAnimatorType {
        currentCaretType
    }

    @objc(dictationDidStart)
    func dictationDidStart() {
        if currentCaretType == .Dictation {
            view?._impl()?.protectedPage.setCaretBlinkingSuspended(false)
            return
        }

        currentCaretType = .Dictation
        if let impl = view?._impl() {
            impl.inputContext()?.showsCursorAccessories = true
            impl.protectedPage.setCaretAnimatorType(.Dictation)
        }
    }

    @objc(dictationDidEnd)
    func dictationDidEnd() {
        if currentCaretType == .Default {
            return
        }

        currentCaretType = .Default
        view?._impl()?.protectedPage.setCaretAnimatorType(.Default)
    }

    @objc(dictationDidPause)
    func dictationDidPause() {
        view?._impl()?.protectedPage.setCaretBlinkingSuspended(true)
    }

    @objc(dictationDidResume)
    func dictationDidResume() {
        if currentCaretType == .Dictation {
            view?._impl()?.protectedPage.setCaretBlinkingSuspended(false)
            return
        }

        currentCaretType = .Dictation
        view?._impl()?.protectedPage.setCaretAnimatorType(.Dictation)
    }
}

#endif // WTF_PLATFORM_MAC && HAVE_REDESIGNED_TEXT_CURSOR
