// Copyright (C) 2010-2025 Apple Inc. All rights reserved.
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

// FIXME: Remove this when converting a non-`Sendable` C++ reference to `any Sendable` is an error, not a warning.
// swift-format-ignore: AvoidRetroactiveConformances
@available(*, unavailable)
extension WebKit.WebContextMenuProxyMac: @retroactive Sendable {}

extension WebKit.WebContextMenuProxyMac {
    var menu: NSMenu? {
        get { m_menu.get() }
        set { m_menu = .init(newValue) }
    }

    func window() -> NSWindow? {
        windowOf(webView)
    }

    var webView: NSView? {
        retainedWebView
    }

    private var retainedWebView: NSView? {
        unsafe m_webView.get().get() // Safety: a retained copy, or nil once the view is gone
    }

    private func windowOf(_ view: NSView?) -> NSWindow? {
        unsafe view?.window // Safety: copied out and retained at once
    }
}

extension WebKit.WebContextMenuProxyMac {
    func requiredPage() -> WebKit.WebPageProxy {
        guard let page = page() else {
            preconditionFailure("The context menu proxy has no page")
        }
        return page
    }

    func contextMenuItemSelected(_ item: WebKit.WebContextMenuItemData) {
        #if ENABLE_SERVICE_CONTROLS
        clearServicesMenu()
        #endif

        let page = requiredPage()
        page.contextMenuItemSelected(item, frameInfoData())
    }

    func didDismissContextMenu(_ menu: NSMenu) {
        let page = requiredPage()
        page.didDismissContextMenu(frameInfoData())

        let existingController = existingCaptionStyleMenuController()
        if let captionStyleMenuController = existingController.get(), captionStyleMenuController.hasAncestor(menu) {
            captionStyleMenuDidClose()
        }
    }

    func captionStyleMenuSetPreviewProfileID(_ profileID: String) {
        let page = requiredPage()
        page.setCaptionDisplaySettingsPreviewProfileID(processContainingFrame(in: page).ptr(), WTF.String(profileID))
    }

    func captionStyleMenuWillOpen() {
        guard let identifier = Optional(fromCxx: contextData().mediaElementIdentifier()) else {
            return
        }

        let page = requiredPage()
        page.showCaptionDisplaySettingsPreview(processContainingFrame(in: page).ptr(), identifier)
    }

    func captionStyleMenuDidClose() {
        guard let identifier = Optional(fromCxx: contextData().mediaElementIdentifier()) else {
            return
        }

        let page = requiredPage()
        page.hideCaptionDisplaySettingsPreview(processContainingFrame(in: page).ptr(), identifier)
    }

    private func processContainingFrame(in page: WebKit.WebPageProxy) -> WebKit.RefWebProcessProxy {
        page.processContainingFrame(.init(frameInfoData().frameID))
    }
}

#endif // WTF_PLATFORM_MAC
