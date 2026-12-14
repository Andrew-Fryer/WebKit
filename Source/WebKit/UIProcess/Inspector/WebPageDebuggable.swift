// Copyright (C) 2018, 2026 Apple Inc. All rights reserved.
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
// THIS SOFTWARE IS PROVIDED BY APPLE INC. ``AS IS'' AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE INC. OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
// EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
// PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
// OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

#if ENABLE_REMOTE_INSPECTOR

internal import WebKit_Internal
internal import wtf

@_expose(Cxx)
@used
func webPageDebuggableName(_ page: WebKit.WebPageProxy?) -> WTF.String {
    guard let page else {
        return WTF.String()
    }

    return WebKit.WebPageDebuggableSupport.mainFrameTitle(page)
}

@_expose(Cxx)
@used
func webPageDebuggableURL(_ page: WebKit.WebPageProxy?) -> WTF.String {
    let aboutBlank = WTF.String(fromUTF8: "about:blank")
    guard let page else {
        return aboutBlank
    }

    let url = WebKit.WebPageDebuggableSupport.mainFrameURL(page)
    return url.isEmpty() ? aboutBlank : url
}

@_expose(Cxx)
@used
func webPageDebuggableHasLocalDebugger(_ page: WebKit.WebPageProxy?) -> Bool {
    guard let page else {
        return false
    }

    return WebKit.WebPageDebuggableSupport.hasLocalFrontend(page)
}

@_expose(Cxx)
@used
func webPageDebuggableDispatchMessageFromRemote(
    _ page: WebKit.WebPageProxy?,
    _ message: consuming WTF.String
) {
    guard let page else {
        return
    }

    WebKit.WebPageDebuggableSupport.dispatchMessageFromFrontend(page, message)
}

@_expose(Cxx)
@used
func webPageDebuggableSetIndicating(_ page: WebKit.WebPageProxy?, _ indicating: Bool) {
    guard let page else {
        return
    }

    WebKit.WebPageDebuggableSupport.setIndicating(page, indicating)
}

#endif
