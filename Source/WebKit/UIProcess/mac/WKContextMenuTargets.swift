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

#if WTF_PLATFORM_MAC

import AppKit
internal import WebCore
import WebKit_Internal
import wtf

// swift-format-ignore: AvoidRetroactiveConformances
@available(*, unavailable)
extension WKUserDataWrapper: @retroactive Sendable {}

// swift-format-ignore: AvoidRetroactiveConformances
@available(*, unavailable)
extension WKMenuTarget: @retroactive Sendable {}

// swift-format-ignore: AvoidRetroactiveConformances
@available(*, unavailable)
extension WKMenuDelegate: @retroactive Sendable {}

private func answer<Value>(_ value: Value?, to selector: StaticString) -> Value {
    guard let value else {
        preconditionFailure("The sender does not answer \(selector)")
    }
    return value
}

@objc
@implementation
extension WKUserDataWrapper {
    @nonobjc
    let userData: API.Object?

    init?(userData: API.Object?) {
        self.userData = userData
        super.init()
    }
}

extension WKUserDataWrapper {
    // FIXME: Remove this when calling an `@objc @implementation` initializer from another file no longer breaks the class's file under an internal import.
    static func wrapping(_ userData: API.Object?) -> WKUserDataWrapper? {
        WKUserDataWrapper(userData: userData)
    }
}

@objc
@implementation
extension WKMenuTarget {
    @nonobjc
    private static let sharedInstance = WKMenuTarget()

    @objc(sharedMenuTarget)
    class func shared() -> WKMenuTarget! {
        sharedInstance
    }

    @nonobjc
    private var menuProxy = WebKit.WeakPtrWebContextMenuProxyMac()

    override init() {
        super.init()
    }

    func setMenuProxy(_ menuProxy: WebKit.WebContextMenuProxyMac!) {
        self.menuProxy = WebKit.CxxInteropSupport.makeWeakPtr(menuProxy)
    }

    func forwardContextMenuAction(_ sender: Any!) {
        guard let menuProxy = menuProxy.get() else {
            return
        }

        let sender = sender.map { $0 as AnyObject }
        let representedObject: Any? = sender.flatMap { answer($0.representedObject, to: "-representedObject") }

        // NSMenuItems with a represented selection handler belong solely to the UI process
        // and don't need any further processing after the selection handler is called.
        if let selectionHandler = representedObject as? WKSelectionHandlerWrapper {
            selectionHandler.executeSelectionHandler()
            return
        }

        assert(sender == nil || sender is NSMenuItem, "The sender is not an NSMenuItem")
        let tag = sender.map { answer($0.tag as Int?, to: "-tag") } ?? 0
        let title = sender.map { answer($0.title as String?, to: "-title") }
        let isEnabled = sender.map { answer($0.isEnabled as Bool?, to: "-isEnabled") } ?? false
        let state = sender.map { answer($0.state as NSControl.StateValue?, to: "-state") }

        var item = WebKit.WebContextMenuItemData(
            .Action,
            WebCore.ContextMenuAction(rawValue: .init(truncatingIfNeeded: tag)),
            consuming: title.map { WTF.String($0) } ?? WTF.String(),
            isEnabled,
            state == .on
        )
        if let representedObject {
            guard let userDataWrapper = representedObject as? WKUserDataWrapper else {
                preconditionFailure("The represented object is not a WKUserDataWrapper")
            }
            item.setUserData(userDataWrapper.userData)
        }

        menuProxy.contextMenuItemSelected(item)
    }

    #if ENABLE_WRITING_TOOLS
    func showWritingTools(_ sender: Any!) {
        guard let menuProxy = menuProxy.get() else {
            return
        }

        let tag = sender.map { answer(($0 as AnyObject).tag as Int?, to: "-tag") } ?? 0
        let tool = WebKit.WebViewImpl.webRequestedToolFromTag(tag)

        menuProxy.requiredPage().handleContextMenuWritingTools(tool)
    }
    #endif

    func performShare(_ sender: Any?) {
        menuProxy.get()?.handleShareMenuItem()
    }
}

@objc
@implementation
extension WKMenuDelegate {
    @nonobjc
    private let menuProxy: WebKit.WeakPtrWebContextMenuProxyMac

    init?(menuProxy: WebKit.WebContextMenuProxyMac) {
        self.menuProxy = WebKit.CxxInteropSupport.makeWeakPtr(menuProxy)
        super.init()
    }

    @nonobjc
    private final var proxy: WebKit.WebContextMenuProxyMac {
        guard let menuProxy = menuProxy.get() else {
            preconditionFailure("The menu proxy is gone")
        }
        return menuProxy
    }

    // MARK: - NSMenuDelegate

    func menuWillOpen(_ menu: NSMenu) {
        proxy.requiredPage().didShowContextMenu()
    }

    func menuDidClose(_ menu: NSMenu) {
        proxy.didDismissContextMenu(menu)
    }

    // MARK: - WKCaptionStyleMenuControllerDelegate

    func captionStyleMenuWillOpen(_ menu: NSMenu) {
        proxy.captionStyleMenuWillOpen()
    }

    func captionStyleMenuDidClose(_ menu: NSMenu) {
        proxy.captionStyleMenuDidClose()
    }

    func captionStyleMenu(_ menu: NSMenu, setPreviewProfileID profileID: String) {
        proxy.captionStyleMenuSetPreviewProfileID(profileID)
    }
}

#endif // WTF_PLATFORM_MAC
