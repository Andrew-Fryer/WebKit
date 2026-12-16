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
import OSLog
import WebKit_Internal
internal import WebCore
import wtf

@MainActor
final class WKDOMPasteMenuDelegate: NSObject, NSMenuDelegate {
    private weak var view: WKWebView?
    private let category: WebCore.DOMPasteAccessCategory

    init(view: WKWebView?, category: WebCore.DOMPasteAccessCategory) {
        self.view = view
        self.category = category
        super.init()
    }

    func menuDidClose(_ menu: NSMenu) {
        view?._impl()?
            .dispatchOnMainRunLoopForSwift { [weak view] in
                view?._impl()?.hideDOMPasteMenuWithResult(.DeniedForGesture)
            }
    }

    func numberOfItems(in menu: NSMenu) -> Int {
        1
    }

    @objc(_web_grantDOMPasteAccess)
    func grantDOMPasteAccess() {
        view?._impl()?.handleDOMPasteRequestForCategoryWithResult(category, .GrantedForGesture)
    }
}

private func pasteboardNameForAccessCategory(_ category: WebCore.DOMPasteAccessCategory) -> NSPasteboard.Name {
    switch category {
    case .General:
        return .general
    case .Fonts:
        return .font
    @unknown default:
        return .general
    }
}

private func pasteboardForAccessCategory(_ category: WebCore.DOMPasteAccessCategory) -> NSPasteboard {
    NSPasteboard(name: pasteboardNameForAccessCategory(category))
}

extension WebKit.WebViewImpl {
    // MARK: - DOM paste access

    @cxx
    @implementation
    func requestDOMPasteAccess(
        _ pasteAccessCategory: WebCore.DOMPasteAccessCategory,
        _ requiresInteraction: WebCore.DOMPasteRequiresInteraction,
        _ frameID: WebCore.FrameIdentifier,
        _ elementRect: WebCore.IntRect,
        _ originIdentifier: WTF.String,
        _ completion: WebKit.DOMPasteAccessReply
    ) {
        assert(!hasDOMPasteState())
        hideDOMPasteMenuWithResult(.DeniedForGesture)

        let pasteboard = pasteboardForAccessCategory(pasteAccessCategory)
        let originMatches = pasteboardCustomDataOriginMatches(WebKit.RetainPtrNSPasteboard(pasteboard), originIdentifier)
        if requiresInteraction == .No && originMatches {
            grantAccessToCurrentPasteboardDataThenReply(
                WTF.String(pasteboardNameForAccessCategory(pasteAccessCategory).rawValue),
                frameID,
                completion
            )
            return
        }

        let menuDelegate = WKDOMPasteMenuDelegate(view: protectedWebView, category: pasteAccessCategory)
        let pasteTitle = WebCore.contextMenuItemTagPaste().description
        let menu = NSMenu(title: pasteTitle)
        menu.delegate = menuDelegate
        menu.allowsContextMenuPlugIns = false

        setDOMPasteState(WebKit.RetainPtrNSMenu(menu), WebKit.RetainPtrNSObject(menuDelegate), completion, frameID)

        let pasteMenuItem = menu.insertItem(
            withTitle: pasteTitle,
            action: #selector(WKDOMPasteMenuDelegate.grantDOMPasteAccess),
            keyEquivalent: "",
            at: 0
        )
        pasteMenuItem.target = menuDelegate

        let window: NSWindow? = window()
        let location = window?.convertPoint(fromScreen: NSEvent.mouseLocation) ?? .zero
        let event = protectedPage.createSyntheticEventForContextMenu(WebCore.FloatPoint(location)).get()
        guard let event, let view = window?.contentView else {
            return
        }
        NSMenu.popUpContextMenu(menu, with: event, for: view)
    }

    func handleDOMPasteRequestForCategoryWithResult(
        _ pasteAccessCategory: WebCore.DOMPasteAccessCategory,
        _ response: WebCore.DOMPasteAccessResponse
    ) {
        if response == .GrantedForCommand || response == .GrantedForGesture {
            grantAccessToCurrentPasteboardDataForState(WTF.String(pasteboardNameForAccessCategory(pasteAccessCategory).rawValue))
        }

        hideDOMPasteMenuWithResult(response)
    }

    // MARK: - Services

    func writeSelectionToPasteboard(_ pasteboard: NSPasteboard, _ types: [NSPasteboard.PasteboardType]) -> Bool {
        let page = protectedPage
        pasteboard.clearContents()
        if page.sessionID().isEphemeral() {
            setPasteboardExpirationForSwift(WebKit.RetainPtrNSPasteboard(pasteboard))
        }
        pasteboard.addTypes(types, owner: nil)
        for type in types {
            let wantsPlainText = type == Self.legacyStringPasteboardType
            let releaseLog = WebKit.LogChannel.Pasteboard().releaseLog
            releaseLog.log(
                "Synchronously requesting \(wantsPlainText ? "plain text" : "data", privacy: .public) for selected range"
            )
            if wantsPlainText {
                pasteboard.setString(page.stringSelectionForPasteboard().description, forType: Self.legacyStringPasteboardType)
            } else {
                let buffer = page.dataSelectionForPasteboard(WTF.String(type.rawValue)).get()
                pasteboard.setData(buffer?.createNSData().get() as Data?, forType: type)
            }
        }
        return true
    }

    func readSelectionFromPasteboard(_ pasteboard: NSPasteboard) -> Bool {
        protectedPage.readSelectionFromPasteboard(WTF.String(pasteboard.name.rawValue))
    }
}

// Reflection would read main-actor state from any thread.
extension WKDOMPasteMenuDelegate: CustomReflectable {
    nonisolated var customMirror: Mirror { Mirror(self, children: [:]) }
}

#endif // WTF_PLATFORM_MAC
