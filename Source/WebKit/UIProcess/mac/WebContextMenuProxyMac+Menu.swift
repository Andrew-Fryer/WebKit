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
private import WebKit_Private.WKMenuItemIdentifiersPrivate

private enum MenuBuild<Built> {
    case built(Built)
    case never
}

extension WebKit.WebContextMenuProxyMac {
    @cxx
    @implementation
    override func cancelTracking() {
        menu?.cancelTrackingWithoutAnimation()
    }

    @cxx
    @implementation
    override func show() {
        #if ENABLE_SERVICE_CONTROLS
        if contextData().isServicesMenu() {
            useNoContextMenuItems()
            return
        }
        #endif

        if !showAfterPostProcessingContextData() {
            showBaseContextMenu()
        }
    }

    private func showAfterPostProcessingContextData() -> Bool {
        #if ENABLE_CONTEXT_MENU_QR_CODE_DETECTION
        guard requiredPage().preferences().contextMenuQRCodeDetectionEnabled() else {
            return false
        }

        if !hitTestData().absoluteLinkURL.isEmpty() {
            return false
        }

        func showWithPayload(_ result: NSString?) {
            setContextQRCodePayloadString(result.map { WTF.String($0) } ?? WTF.String())
            showBaseContextMenu()
        }

        if hasQRCodeSource(.Image) {
            requestQRCodePayload(
                .Image,
                consuming: WebKit.ContextMenuStringCompletionHandler { result in
                    showWithPayload(result as NSString?)
                }
            )
            return true
        }

        if hasQRCodeSource(.NodeSnapshot) {
            requestQRCodePayload(
                .NodeSnapshot,
                consuming: WebKit.ContextMenuStringCompletionHandler { result in
                    if !self.hasQRCodeSource(.ViewportSnapshot) || (result as NSString?)?.length ?? 0 > 0 {
                        showWithPayload(result as NSString?)
                        return
                    }

                    self.requestQRCodePayload(
                        .ViewportSnapshot,
                        consuming: WebKit.ContextMenuStringCompletionHandler { result in
                            showWithPayload(result as NSString?)
                        }
                    )
                }
            )
            return true
        }
        return false
        #else
        return false
        #endif
    }

    @cxx
    @implementation
    func usePlatformContextMenuItems(_ items: WebKit.WebContextMenuItemDataVector) {
        guard case .built(let proposedMenu) = getContextMenuFromItems(items) else {
            return
        }

        guard let page = page() else {
            useNoContextMenuItems()
            return
        }

        WKMenuTarget.shared().setMenuProxy(self)

        guard contextData().type() == .ContextMenu else {
            self.menu = proposedMenu
            self.menu?.delegate = menuDelegate()
            useNoContextMenuItems()
            return
        }

        #if ENABLE_WK_WEB_EXTENSIONS
        if let webExtensionController = page.webExtensionController() {
            webExtensionController.addItemsToContextMenu(page, contextData(), proposedMenu)
        }
        #endif

        useMenuFromProposedMenu(proposedMenu, page)
    }

    @cxx
    @implementation
    func showPlatformContextMenu() {
        let page = requiredPage()
        guard let view = webView else {
            return
        }
        let location = menuLocation()
        let locationInWindow = view.convert(NSPoint(location), to: nil)
        guard let menu else {
            return
        }
        let eventLocation = WebCore.FloatPoint(Float(locationInWindow.x), Float(locationInWindow.y))
        let syntheticEvent = page.createSyntheticEventForContextMenu(eventLocation)
        if let event = syntheticEvent.get() {
            NSMenu.popUpContextMenu(menu, with: event, for: view)
        }
    }

    private func getContextMenuFromItems(_ items: WebKit.WebContextMenuItemDataVector) -> MenuBuild<NSMenu> {
        let menu = NSMenu(title: "")
        menu.autoenablesItems = false

        if items.isEmpty() {
            return .built(menu)
        }

        let isPopover = window()?._childWindowOrderingPriority() == NSWindowChildOrderingPriorityPopover
        let isLookupDisabled = UserDefaults.standard.bool(forKey: "LULookupDisabled")

        var filtered = Array(items)

        if isLookupDisabled || isPopover {
            filtered.removeAll { $0.action() == WebCore.ContextMenuItemTagLookUpInDictionary }
        }

        var copySubjectItem: WebKit.WebContextMenuItemData?
        var lookUpImageItem: WebKit.WebContextMenuItemData?

        #if ENABLE_IMAGE_ANALYSIS
        for index in filtered.indices {
            switch filtered[index].action() {
            case WebCore.ContextMenuItemTagLookUpImage:
                assert(lookUpImageItem == nil)
                filtered[index].setEnabled(false)
                lookUpImageItem = filtered[index]
            case WebCore.ContextMenuItemTagCopySubject:
                assert(copySubjectItem == nil)
                filtered[index].setEnabled(false)
                copySubjectItem = filtered[index]
            default:
                break
            }
        }
        #endif

        #if HAVE_TRANSLATION_UI_SERVICES
        if !requiredPage().canHandleContextMenuTranslation() || isPopover {
            filtered.removeAll { $0.action() == WebCore.ContextMenuItemTagTranslate }
        }
        #endif

        #if ENABLE_WRITING_TOOLS
        if !requiredPage().canHandleContextMenuWritingTools() || isPopover {
            filtered.removeAll {
                let action = $0.action()
                return action == WebCore.ContextMenuItemTagWritingTools || action == WebCore.ContextMenuItemTagProofread
                    || action == WebCore.ContextMenuItemTagRewrite || action == WebCore.ContextMenuItemTagSummarize
            }
        }
        #endif

        let hitTestData = hitTestData()
        let imageBitmap = hitTestData.imageBitmap

        var builtItems: [NSMenuItem] = []
        for item in filtered {
            guard case .built(let menuItem) = getContextMenuItem(item) else {
                return .never
            }
            if let menuItem {
                builtItems.append(menuItem)
            }
        }
        if filtered.isEmpty {
            return .never
        }

        menu.items = builtItems

        if page() != nil, imageBitmap.get() != nil {
            #if ENABLE_IMAGE_ANALYSIS
            if let lookUpImageItem {
                requestVisualSearchResults(
                    consuming: WTF.BoolCompletionHandler { hasVisualSearchResults in
                        if hasVisualSearchResults {
                            self.enableMenuItem(withTag: lookUpImageItem.action())
                        }
                    }
                )
            }

            if let copySubjectItem {
                requestCopySubject(
                    consuming: WTF.BoolCompletionHandler { gotSubject in
                        if gotSubject {
                            self.enableMenuItem(withTag: copySubjectItem.action())
                        }
                    }
                )
            }
            #endif
        }

        return .built(menu)
    }

    #if ENABLE_IMAGE_ANALYSIS
    private func enableMenuItem(withTag tag: WebCore.ContextMenuAction) {
        guard let menu else {
            return
        }
        let index = menu.indexOfItem(withTag: Int(tag.rawValue))
        if index >= 0 {
            menu.item(at: index)?.isEnabled = true
        }
    }
    #endif

    private func getContextMenuItem(_ item: WebKit.WebContextMenuItemData) -> MenuBuild<NSMenuItem?> {
        #if ENABLE_SERVICE_CONTROLS
        if item.action() == WebCore.ContextMenuItemTagShareMenu {
            let shareMenuItem = createShareMenuItem(.Placeholder)
            return .built(shareMenuItem.get())
        }
        #endif

        #if ENABLE_WRITING_TOOLS && !ENABLE_TOP_LEVEL_WRITING_TOOLS_CONTEXT_MENU_ITEMS
        if item.action() == WebCore.ContextMenuItemTagWritingTools {
            let menuItem = NSMenuItem.standardWritingToolsMenuItem
            menuItem.submenu?.autoenablesItems = false

            for subItem in menuItem.submenu?.items ?? [] {
                if subItem.isSeparatorItem {
                    continue
                }

                let requestedTool = WebKit.WebViewImpl.requestedToolFromTag(subItem.tag)
                let shouldEnableItem =
                    page()?.shouldEnableWritingToolsRequestedTool(WebKit.convertToWebRequestedTool(requestedTool)) ?? false

                subItem.isEnabled = shouldEnableItem
                subItem.target = WKMenuTarget.shared()
            }

            return .built(menuItem)
        }
        #endif

        let titleString = Self.itemTitle(item).createNSString()
        let title = titleString.get() ?? ""

        switch item.type() {
        case .Action, .CheckableAction:
            let menuItem = createMenuActionItem(item, title: title)
            #if ENABLE_CONTEXT_MENU_IMAGES_ON_MAC
            updateMenuItemImage(menuItem, item.action(), Self.itemTitle(item))
            #endif
            return .built(menuItem)

        case .Separator:
            return .built(NSMenuItem.separator())

        case .Submenu:
            let menuItem = NSMenuItem(title: title, action: nil, keyEquivalent: "")
            menuItem.isEnabled = item.enabled()
            menuItem.indentationLevel = Int(item.indentationLevel())
            menuItem.identifier = menuItemIdentifier(item.action())
            #if ENABLE_CONTEXT_MENU_IMAGES_ON_MAC
            updateMenuItemImage(menuItem, item.action(), Self.itemTitle(item))
            #endif

            #if ENABLE_VIDEO
            if item.action() == WebCore.ContextMenuItemCaptionDisplayStyleSubmenu {
                menuItem.submenu = captionStyleMenuController().captionStyleMenu
                return .built(menuItem)
            }
            #endif

            guard case .built(let submenu) = getContextMenuFromItems(Self.submenuItems(item)) else {
                return .never
            }
            menuItem.submenu = submenu

            // "Convert to Simplified Chinese" and "Convert to Traditional Chinese" are potential items which will
            // display adjacent to one another with the same image. If both are present, keep only the top-most image.
            if item.action() == WebCore.ContextMenuItemTagTransformationsMenu {
                let simplifiedChineseItem = submenu.item(withTag: Int(WebCore.ContextMenuItemTagConvertToSimplifiedChinese.rawValue))
                let traditionalChineseItem = submenu.item(withTag: Int(WebCore.ContextMenuItemTagConvertToTraditionalChinese.rawValue))
                if simplifiedChineseItem != nil && traditionalChineseItem != nil {
                    simplifiedChineseItem?.image = nil
                }
            }
            return .built(menuItem)

        @unknown default:
            return .never
        }
    }

    private func createMenuActionItem(_ item: WebKit.WebContextMenuItemData, title: String) -> NSMenuItem {
        assert(item.type() == .Action || item.type() == .CheckableAction)

        let menuItem = NSMenuItem(title: title, action: #selector(WKMenuTarget.forwardContextMenuAction(_:)), keyEquivalent: "")

        menuItem.tag = Int(item.action().rawValue)
        menuItem.isEnabled = item.enabled()
        menuItem.state = item.checked() ? .on : .off
        menuItem.indentationLevel = Int(item.indentationLevel())
        menuItem.target = WKMenuTarget.shared()
        menuItem.identifier = menuItemIdentifier(item.action())

        if let userData = item.userData() {
            menuItem.representedObject = WKUserDataWrapper.wrapping(userData)
        }

        return menuItem
    }

    #if ENABLE_CONTEXT_MENU_IMAGES_ON_MAC
    private func updateMenuItemImage(_ menuItem: NSMenuItem, _ action: WebCore.ContextMenuAction, _ title: WTF.String) {
        let useAlternateImage: Bool
        switch action {
        case WebCore.ContextMenuItemTagMediaPlayPause:
            useAlternateImage = title == WebCore.contextMenuItemTagMediaPause()
        case WebCore.ContextMenuItemTagShowSpellingPanel:
            useAlternateImage = title == WebCore.contextMenuItemTagShowSpellingPanel(false)
        case WebCore.ContextMenuItemTagShowSubstitutions:
            useAlternateImage = title == WebCore.contextMenuItemTagShowSubstitutions(false)
        case WebCore.ContextMenuItemTagToggleMediaControls:
            useAlternateImage = title == WebCore.contextMenuItemTagShowMediaControls()
        case WebCore.ContextMenuItemTagTogglePictureInPicture:
            useAlternateImage = title == WebCore.contextMenuItemTagExitPictureInPicture()
        case WebCore.ContextMenuItemTagToggleVideoFullscreen:
            useAlternateImage = title == WebCore.contextMenuItemTagExitVideoFullscreen()
        case WebCore.ContextMenuItemTagToggleVideoViewer:
            useAlternateImage = title == WebCore.contextMenuItemTagExitVideoViewer()
        default:
            useAlternateImage = false
        }

        WebKit.addImageToMenuItem(menuItem, action, useAlternateImage)
    }
    #endif

    private func menuItemIdentifier(_ action: WebCore.ContextMenuAction) -> NSUserInterfaceItemIdentifier? {
        let identifier: String?
        switch action {
        case WebCore.ContextMenuItemTagCopy:
            identifier = _WKMenuItemIdentifierCopy
        case WebCore.ContextMenuItemTagCopyImageToClipboard:
            identifier = _WKMenuItemIdentifierCopyImage
        case WebCore.ContextMenuItemTagCopyLinkToClipboard:
            identifier = _WKMenuItemIdentifierCopyLink
        case WebCore.ContextMenuItemTagCopyMediaLinkToClipboard:
            identifier = _WKMenuItemIdentifierCopyMediaLink
        case WebCore.ContextMenuItemTagDownloadImageToDisk:
            identifier = _WKMenuItemIdentifierDownloadImage
        case WebCore.ContextMenuItemTagDownloadLinkToDisk:
            identifier = _WKMenuItemIdentifierDownloadLinkedFile
        case WebCore.ContextMenuItemTagDownloadMediaToDisk:
            identifier = _WKMenuItemIdentifierDownloadMedia
        case WebCore.ContextMenuItemTagGoBack:
            identifier = _WKMenuItemIdentifierGoBack
        case WebCore.ContextMenuItemTagGoForward:
            identifier = _WKMenuItemIdentifierGoForward
        case WebCore.ContextMenuItemTagInspectElement:
            identifier = _WKMenuItemIdentifierInspectElement
        case WebCore.ContextMenuItemTagLookUpInDictionary:
            identifier = _WKMenuItemIdentifierLookUp
        case WebCore.ContextMenuItemTagAddHighlightToCurrentQuickNote:
            identifier = _WKMenuItemIdentifierAddHighlightToCurrentQuickNote
        case WebCore.ContextMenuItemTagAddHighlightToNewQuickNote:
            identifier = _WKMenuItemIdentifierAddHighlightToNewQuickNote
        case WebCore.ContextMenuItemTagCopyLinkWithHighlight:
            identifier = _WKMenuItemIdentifierCopyLinkWithHighlight
        case WebCore.ContextMenuItemTagOpenFrameInNewWindow:
            identifier = _WKMenuItemIdentifierOpenFrameInNewWindow
        case WebCore.ContextMenuItemTagOpenImageInNewWindow:
            identifier = _WKMenuItemIdentifierOpenImageInNewWindow
        case WebCore.ContextMenuItemTagOpenLink:
            identifier = _WKMenuItemIdentifierOpenLink
        case WebCore.ContextMenuItemTagOpenLinkInNewWindow:
            identifier = _WKMenuItemIdentifierOpenLinkInNewWindow
        case WebCore.ContextMenuItemTagOpenMediaInNewWindow:
            identifier = _WKMenuItemIdentifierOpenMediaInNewWindow
        case WebCore.ContextMenuItemTagPaste:
            identifier = _WKMenuItemIdentifierPaste
        case WebCore.ContextMenuItemTagReload:
            identifier = _WKMenuItemIdentifierReload
        case WebCore.ContextMenuItemTagLookUpImage:
            identifier = _WKMenuItemIdentifierRevealImage
        case WebCore.ContextMenuItemTagSearchWeb:
            identifier = _WKMenuItemIdentifierSearchWeb
        case WebCore.ContextMenuItemTagToggleMediaControls:
            identifier = _WKMenuItemIdentifierShowHideMediaControls
        case WebCore.ContextMenuItemTagShowMediaStats:
            identifier = _WKMenuItemIdentifierShowHideMediaStats
        case WebCore.ContextMenuItemTagTogglePictureInPicture:
            identifier = _WKMenuItemIdentifierTogglePictureInPicture
        case WebCore.ContextMenuItemTagToggleVideoFullscreen:
            identifier = _WKMenuItemIdentifierToggleFullScreen
        case WebCore.ContextMenuItemTagToggleVideoViewer:
            identifier = _WKMenuItemIdentifierToggleVideoViewer
        case WebCore.ContextMenuItemTagTranslate:
            identifier = _WKMenuItemIdentifierTranslate
        case WebCore.ContextMenuItemTagWritingTools:
            identifier = _WKMenuItemIdentifierWritingTools
        case WebCore.ContextMenuItemTagProofread:
            identifier = _WKMenuItemIdentifierProofread
        case WebCore.ContextMenuItemTagRewrite:
            identifier = _WKMenuItemIdentifierRewrite
        case WebCore.ContextMenuItemTagSummarize:
            identifier = _WKMenuItemIdentifierSummarize
        case WebCore.ContextMenuItemTagCopySubject:
            identifier = _WKMenuItemIdentifierCopySubject
        case WebCore.ContextMenuItemTagShareMenu:
            identifier = _WKMenuItemIdentifierShareMenu
        case WebCore.ContextMenuItemTagSpeechMenu:
            identifier = _WKMenuItemIdentifierSpeechMenu
        case WebCore.ContextMenuItemTagSpellingMenu:
            identifier = _WKMenuItemIdentifierSpellingMenu
        case WebCore.ContextMenuItemTagShowSpellingPanel:
            identifier = _WKMenuItemIdentifierShowSpellingPanel
        case WebCore.ContextMenuItemTagCheckSpelling:
            identifier = _WKMenuItemIdentifierCheckSpelling
        case WebCore.ContextMenuItemTagCheckSpellingWhileTyping:
            identifier = _WKMenuItemIdentifierCheckSpellingWhileTyping
        case WebCore.ContextMenuItemTagCheckGrammarWithSpelling:
            identifier = _WKMenuItemIdentifierCheckGrammarWithSpelling
        #if ENABLE_ACCESSIBILITY_ANIMATION_CONTROL
        case WebCore.ContextMenuItemTagPlayAllAnimations:
            identifier = _WKMenuItemIdentifierPlayAllAnimations
        case WebCore.ContextMenuItemTagPauseAllAnimations:
            identifier = _WKMenuItemIdentifierPauseAllAnimations
        case WebCore.ContextMenuItemTagPlayAnimation:
            identifier = _WKMenuItemIdentifierPlayAnimation
        case WebCore.ContextMenuItemTagPauseAnimation:
            identifier = _WKMenuItemIdentifierPauseAnimation
        #endif
        case WebCore.ContextMenuItemTagSubstitutionsMenu:
            identifier = _WKMenuItemIdentifierSubstitutionsMenu
        case WebCore.ContextMenuItemTagShowSubstitutions:
            identifier = _WKMenuItemIdentifierShowSubstitutions
        case WebCore.ContextMenuItemTagSmartCopyPaste:
            identifier = _WKMenuItemIdentifierSmartCopyPaste
        case WebCore.ContextMenuItemTagSmartQuotes:
            identifier = _WKMenuItemIdentifierSmartQuotes
        case WebCore.ContextMenuItemTagSmartDashes:
            identifier = _WKMenuItemIdentifierSmartDashes
        case WebCore.ContextMenuItemTagSmartLinks:
            identifier = _WKMenuItemIdentifierSmartLinks
        case WebCore.ContextMenuItemTagTextReplacement:
            identifier = _WKMenuItemIdentifierTextReplacement
        default:
            identifier = nil
        }
        return identifier.map { NSUserInterfaceItemIdentifier($0) }
    }
}

#endif // WTF_PLATFORM_MAC
