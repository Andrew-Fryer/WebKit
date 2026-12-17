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

#if WTF_PLATFORM_MAC && HAVE_TOUCH_BAR

import AppKit
import WebKit_Internal
internal import WebCore
private import pal.spi.cocoa.NSTouchBarSPI
import wtf
private import WebKit_Private.WKWebViewPrivateForTestingMac

private final class WebViewImplTouchBarState: NSObject {
    var canCreateTouchBars = false
    var startedListeningToCustomizationEvents = false
    var isUpdatingTextTouchBar = false
    var isCustomizingTouchBar = false

    var currentTouchBar: NSTouchBar?
    var richTextTouchBar: NSTouchBar?
    var plainTextTouchBar: NSTouchBar?
    var passwordTextTouchBar: NSTouchBar?
    var textTouchBarItemController: WKTextTouchBarItemController?
    var richTextCandidateListTouchBarItem: NSCandidateListTouchBarItem<AnyObject>?
    var plainTextCandidateListTouchBarItem: NSCandidateListTouchBarItem<AnyObject>?
    var passwordTextCandidateListTouchBarItem: NSCandidateListTouchBarItem<AnyObject>?
}

private let listControlSegmentWidth: CGFloat = 67
private let noListSegment = 0
private let unorderedListSegment = 1
private let orderedListSegment = 2

@MainActor
@objc(WKTextListTouchBarViewController)
private final class WKTextListTouchBarViewController: NSViewController {
    private weak var webView: WKWebView?
    private var listType = WebKit.ListType.None

    init(webView: WKWebView?) {
        self.webView = webView
        super.init(nibName: nil, bundle: nil)

        let insertListControl = NSSegmentedControl(
            labels: [
                WebCore.insertListTypeNone().description,
                WebCore.insertListTypeBulleted().description,
                WebCore.insertListTypeNumbered().description,
            ],
            trackingMode: .selectOne,
            target: self,
            action: #selector(selectList(_:))
        )
        insertListControl.setWidth(listControlSegmentWidth, forSegment: noListSegment)
        insertListControl.setWidth(listControlSegmentWidth, forSegment: unorderedListSegment)
        insertListControl.setWidth(listControlSegmentWidth, forSegment: orderedListSegment)
        insertListControl.font = NSFont.systemFont(ofSize: 15)

        if let segmentElement = NSAccessibility.unignoredDescendant(of: insertListControl) as? NSObject,
            let segments = (segmentElement as AnyObject).legacyAttributeValue(.children) as? [NSObject]
        {
            assert(segments.count == 3)
            _ = (segments[noListSegment] as AnyObject)
                .legacySetOverrideValue(
                    WebCore.insertListTypeNone().description,
                    forAttribute: .description
                )
            _ = (segments[unorderedListSegment] as AnyObject)
                .legacySetOverrideValue(
                    WebCore.insertListTypeBulletedAccessibilityTitle().description,
                    forAttribute: .description
                )
            _ = (segments[orderedListSegment] as AnyObject)
                .legacySetOverrideValue(
                    WebCore.insertListTypeNumberedAccessibilityTitle().description,
                    forAttribute: .description
                )
        }

        view = insertListControl
    }

    required init?(coder: NSCoder) {
        fatalError("init(coder:) is not used")
    }

    func didDestroyView() {
        webView = nil
    }

    @objc(_selectList:)
    func selectList(_ sender: Any?) {
        guard let impl = webView?._impl() else {
            return
        }

        let page = impl.protectedPage
        switch (view as? NSSegmentedControl)?.selectedSegment {
        case noListSegment:
            // There is no "remove list" edit command, but InsertOrderedList and InsertUnorderedList both
            // behave as toggles, so we can invoke the appropriate edit command depending on our listType
            // to remove an existing list. We don't have to do anything if listType is NoList.
            if listType == .OrderedList {
                page.executeEditCommand(WTF.String("InsertOrderedList"), WTF.String(""))
            } else if listType == .UnorderedList {
                page.executeEditCommand(WTF.String("InsertUnorderedList"), WTF.String(""))
            }
        case unorderedListSegment:
            page.executeEditCommand(WTF.String("InsertUnorderedList"), WTF.String(""))
        case orderedListSegment:
            page.executeEditCommand(WTF.String("InsertOrderedList"), WTF.String(""))
        default:
            break
        }

        impl.dismissTextTouchBarPopoverItem(withIdentifier: .textList)
    }

    func setCurrentListType(_ listType: WebKit.ListType) {
        let control = view as? NSSegmentedControl
        switch listType {
        case .None:
            control?.setSelected(true, forSegment: noListSegment)
        case .OrderedList:
            control?.setSelected(true, forSegment: orderedListSegment)
        case .UnorderedList:
            control?.setSelected(true, forSegment: unorderedListSegment)
        @unknown default:
            break
        }
        self.listType = listType
    }
}

@MainActor
@objc(WKTextTouchBarItemController)
private final class WKTextTouchBarItemController: WKTextTouchBarItemControllerBase,
    NSCandidateListTouchBarItemDelegate, NSTouchBarDelegate
{
    private weak var webView: WKWebView?
    private var textIsBold = false
    private var textIsItalic = false
    private var textIsUnderlined = false
    private var currentTextAlignment = NSTextAlignment.left
    private var storedTextColor: NSColor?
    private var listViewController: WKTextListTouchBarViewController?

    init(webView: WKWebView?) {
        self.webView = webView
        super.init()
    }

    override func makeTextListTouchBarViewController() -> NSViewController? {
        let controller = WKTextListTouchBarViewController(webView: webView)
        listViewController = controller
        return controller
    }

    func didDestroyView() {
        NotificationCenter.default.removeObserver(self)
        webView = nil
        listViewController?.didDestroyView()
    }

    // MARK: NSTouchBarDelegate

    func touchBar(
        _ touchBar: NSTouchBar,
        makeItemForIdentifier identifier: NSTouchBarItem.Identifier
    )
        -> NSTouchBarItem?
    {
        item(forIdentifier: identifier.rawValue)
    }

    // MARK: NSCandidateListTouchBarItemDelegate

    func candidateListTouchBarItem(_ anItem: NSCandidateListTouchBarItem<AnyObject>, endSelectingCandidateAt index: Int) {
        if index == NSNotFound {
            return
        }

        guard let impl = webView?._impl() else {
            return
        }

        let candidates = anItem.candidates
        if index >= candidates.count {
            return
        }

        // swift-format-ignore: NeverForceUnwrap
        let candidate = candidates[index] as! NSTextCheckingResult
        impl.handleAcceptedCandidate(WebKit.RetainPtrNSTextCheckingResult(candidate))
    }

    func candidateListTouchBarItem(_ anItem: NSCandidateListTouchBarItem<AnyObject>, changedCandidateListVisibility isVisible: Bool) {
        guard let impl = webView?._impl() else {
            return
        }

        if isVisible {
            impl.requestCandidatesForSelectionIfNeeded()
        }

        impl.updateTouchBar()
    }

    // MARK: NSNotificationCenter observers

    @objc(touchBarDidExitCustomization:)
    func touchBarDidExitCustomization(_ notification: Notification) {
        guard let impl = webView?._impl() else {
            return
        }

        impl.touchBarState.isCustomizingTouchBar = false
        impl.updateTouchBar()
    }

    @objc(touchBarWillEnterCustomization:)
    func touchBarWillEnterCustomization(_ notification: Notification) {
        webView?._impl()?.touchBarState.isCustomizingTouchBar = true
    }

    @objc(didChangeAutomaticTextCompletion:)
    func didChangeAutomaticTextCompletion(_ notification: Notification) {
        webView?._impl()?.updateTouchBarAndRefreshTextBarIdentifiers()
    }

    // MARK: NSTextTouchBarItemController

    var textListTouchBarViewController: WKTextListTouchBarViewController {
        // swift-format-ignore: NeverForceUnwrap
        textListViewController as! WKTextListTouchBarViewController
    }

    func setTextIsBold(_ bold: Bool) {
        textIsBold = bold
        if let textStyle, textStyle.isSelected(forSegment: 0) != bold {
            textStyle.setSelected(bold, forSegment: 0)
        }
    }

    func setTextIsItalic(_ italic: Bool) {
        textIsItalic = italic
        if let textStyle, textStyle.isSelected(forSegment: 1) != italic {
            textStyle.setSelected(italic, forSegment: 1)
        }
    }

    func setTextIsUnderlined(_ underlined: Bool) {
        textIsUnderlined = underlined
        if let textStyle, textStyle.isSelected(forSegment: 2) != underlined {
            textStyle.setSelected(underlined, forSegment: 2)
        }
    }

    @objc(_wkChangeTextStyle:)
    func changeTextStyle(_ sender: Any?) {
        guard let impl = webView?._impl() else {
            return
        }

        let textStyle = self.textStyle
        if (textStyle?.isSelected(forSegment: 0) ?? false) != textIsBold {
            textIsBold.toggle()
            impl.protectedPage.executeEditCommand(WTF.String("ToggleBold"), WTF.String(""))
        }

        if (textStyle?.isSelected(forSegment: 1) ?? false) != textIsItalic {
            textIsItalic.toggle()
            impl.protectedPage.executeEditCommand(WTF.String("ToggleItalic"), WTF.String(""))
        }

        if (textStyle?.isSelected(forSegment: 2) ?? false) != textIsUnderlined {
            textIsUnderlined.toggle()
            impl.protectedPage.executeEditCommand(WTF.String("ToggleUnderline"), WTF.String(""))
        }
    }

    func setCurrentTextAlignment(_ alignment: NSTextAlignment) {
        currentTextAlignment = alignment
        textAlignments?.selectSegment(withTag: alignment.rawValue)
    }

    @objc(_wkChangeTextAlignment:)
    func changeTextAlignment(_ sender: Any?) {
        guard let impl = webView?._impl() else {
            return
        }

        let selectedSegment = textAlignments?.selectedSegment ?? 0
        let tag = (textAlignments?.cell as? NSSegmentedCell)?.tag(forSegment: selectedSegment) ?? 0
        let page = impl.protectedPage
        switch NSTextAlignment(rawValue: tag) {
        case .left:
            currentTextAlignment = .left
            page.executeEditCommand(WTF.String("AlignLeft"), WTF.String(""))
        case .right:
            currentTextAlignment = .right
            page.executeEditCommand(WTF.String("AlignRight"), WTF.String(""))
        case .center:
            currentTextAlignment = .center
            page.executeEditCommand(WTF.String("AlignCenter"), WTF.String(""))
        case .justified:
            currentTextAlignment = .justified
            page.executeEditCommand(WTF.String("AlignJustified"), WTF.String(""))
        default:
            break
        }

        impl.dismissTextTouchBarPopoverItem(withIdentifier: .textAlignment)
    }

    var textColor: NSColor? {
        storedTextColor
    }

    func setTextColor(_ color: NSColor?) {
        storedTextColor = color
        if let colorPickerItem {
            if let color {
                colorPickerItem.color = color
            } else {
                colorPickerItem.setValue(nil, forKey: "color")
            }
        }
    }

    @objc(_wkChangeColor:)
    func changeColor(_ sender: Any?) {
        guard let impl = webView?._impl() else {
            return
        }

        storedTextColor = colorPickerItem?.color
        impl.protectedPage.executeEditCommand(
            WTF.String("ForeColor"),
            WebCore.serializationForHTML(WebCore.colorFromCocoaColor(storedTextColor))
        )
    }
}

extension WebKit.WebViewImpl {
    private static let textTouchBarCustomizationAllowedIdentifiers: [NSTouchBarItem.Identifier] = [
        .characterPicker, .textColorPicker, .textStyle, .textAlignment, .textList, .flexibleSpace,
    ]
    private static let plainTextTouchBarDefaultItemIdentifiers: [NSTouchBarItem.Identifier] = [.characterPicker, .candidateList]
    private static let richTextTouchBarDefaultItemIdentifiers: [NSTouchBarItem.Identifier] = [
        .characterPicker, .textFormat, .candidateList,
    ]
    private static let passwordTextTouchBarDefaultItemIdentifiers: [NSTouchBarItem.Identifier] = [.candidateList]

    private static func nsTextAlignment(_ textAlignment: WebKit.TextAlignment) -> NSTextAlignment {
        switch textAlignment {
        case .Natural:
            return .natural
        case .Left:
            return .left
        case .Right:
            return .right
        case .Center:
            return .center
        case .Justified:
            return .justified
        @unknown default:
            assertionFailure("unknown TextAlignment")
            return .natural
        }
    }

    // MARK: - State

    fileprivate var touchBarState: WebViewImplTouchBarState {
        let storage = touchBarStateStorage()
        if let state = storage.get() as? WebViewImplTouchBarState {
            return state
        }
        let state = WebViewImplTouchBarState()
        setTouchBarStateStorage(state)
        return state
    }

    @cxx
    @implementation
    static func didDestroyTouchBars(_ touchBarStateStorage: WebKit.RetainPtrNSObject) {
        (touchBarStateStorage.get() as? WebViewImplTouchBarState)?.textTouchBarItemController?.didDestroyView()
    }

    // MARK: - The Touch Bar

    @cxx
    @implementation
    func makeTouchBar() -> WebKit.RetainPtrNSTouchBar {
        let state = touchBarState
        if !state.canCreateTouchBars {
            state.canCreateTouchBars = true
            updateTouchBar()
        }
        return WebKit.RetainPtrNSTouchBar(state.currentTouchBar)
    }

    @cxx
    @implementation
    func forceRequestCandidatesForTesting() {
        touchBarState.canCreateTouchBars = true
        updateTouchBar()
    }

    @cxx
    @implementation
    func updateTouchBar() {
        let state = touchBarState
        if !state.canCreateTouchBars {
            return
        }

        let page = protectedPage
        var touchBar: NSTouchBar?
        let userActionRequirementsHaveBeenMet =
            !requiresUserActionForEditingControlsManager() || page.hasFocusedElementWithUserInteraction()
        if touchBarEditorState(.No).isContentEditable && !page.isTouchBarUpdateSuppressedForHiddenContentEditable() {
            updateTextTouchBar()
            if userActionRequirementsHaveBeenMet {
                touchBar = textTouchBar()
            }
        } else {
            let mediaTouchBar = mediaTouchBarForUpdate()
            touchBar = mediaTouchBar.get()
        }

        if touchBar === state.currentTouchBar {
            return
        }

        // If an editable element is focused, then we may have a non-editable selection right now just because the
        // user is clicking or tabbing between editable fields.
        if editableElementIsFocused() && touchBar !== textTouchBar() {
            return
        }

        state.currentTouchBar = touchBar
        let view = protectedWebView
        view?.willChangeValue(forKey: "touchBar")
        view?.touchBar = touchBar
        view?.didChangeValue(forKey: "touchBar")
    }

    func candidateListTouchBarItem() -> NSCandidateListTouchBarItem<AnyObject>? {
        candidateListItem(touchBarEditorState(.No))
    }

    private func candidateListItem(_ editorState: TouchBarEditorState) -> NSCandidateListTouchBarItem<AnyObject>? {
        let state = touchBarState
        if editorState.isInPasswordField {
            return state.passwordTextCandidateListTouchBarItem
        }
        return isRichlyEditableForTouchBar(editorState)
            ? state.richTextCandidateListTouchBarItem : state.plainTextCandidateListTouchBarItem
    }

    func dismissTextTouchBarPopoverItem(withIdentifier identifier: NSTouchBarItem.Identifier) {
        var foundItem: NSTouchBarItem?
        for item in textTouchBar()?.items ?? [] {
            if item.identifier == identifier {
                foundItem = item
                break
            }

            if item.identifier == .textFormat {
                // swift-format-ignore: NeverForceUnwrap
                let group = item as! NSGroupTouchBarItem
                for childItem in group.groupTouchBar.items ?? [] where childItem.identifier == identifier {
                    foundItem = childItem
                    break
                }
                break
            }
        }

        (foundItem as? NSPopoverTouchBarItem)?.dismissPopover(nil)
    }

    func updateTouchBarAndRefreshTextBarIdentifiers() {
        let state = touchBarState
        if let touchBar = state.richTextTouchBar {
            setUpTextTouchBar(touchBar)
        }

        if let touchBar = state.plainTextTouchBar {
            setUpTextTouchBar(touchBar)
        }

        if let touchBar = state.passwordTextTouchBar {
            setUpTextTouchBar(touchBar)
        }

        updateTouchBar()
    }

    private func setUpTextTouchBar(_ touchBar: NSTouchBar) {
        let state = touchBarState
        var templateItems = Set<NSTouchBarItem>()
        var defaultItemIdentifiers: [NSTouchBarItem.Identifier] = []
        var customizationAllowedItemIdentifiers: [NSTouchBarItem.Identifier] = []

        if touchBar === state.passwordTextTouchBar {
            if let item = state.passwordTextCandidateListTouchBarItem {
                templateItems.insert(item)
            }
            defaultItemIdentifiers = Self.passwordTextTouchBarDefaultItemIdentifiers
        } else if touchBar === state.richTextTouchBar {
            if let item = state.richTextCandidateListTouchBarItem {
                templateItems.insert(item)
            }
            defaultItemIdentifiers = Self.richTextTouchBarDefaultItemIdentifiers
            customizationAllowedItemIdentifiers = Self.textTouchBarCustomizationAllowedIdentifiers
        } else if touchBar === state.plainTextTouchBar {
            if let item = state.plainTextCandidateListTouchBarItem {
                templateItems.insert(item)
            }
            defaultItemIdentifiers = Self.plainTextTouchBarDefaultItemIdentifiers
            customizationAllowedItemIdentifiers = Self.textTouchBarCustomizationAllowedIdentifiers
        }

        touchBar.delegate = state.textTouchBarItemController
        touchBar.templateItems = templateItems
        touchBar.defaultItemIdentifiers = defaultItemIdentifiers
        touchBar.customizationAllowedItemIdentifiers = customizationAllowedItemIdentifiers

        if let item = touchBar.item(forIdentifier: .textFormat) {
            // swift-format-ignore: NeverForceUnwrap
            (item as! NSGroupTouchBarItem).groupTouchBar.customizationIdentifier = "WKTextFormatTouchBar"
        }
    }

    private func isRichlyEditableForTouchBar(_ editorState: TouchBarEditorState) -> Bool {
        editorState.isContentRichlyEditable && !protectedPage.isNeverRichlyEditableForTouchBar()
    }

    private func textTouchBar() -> NSTouchBar? {
        let editorState = touchBarEditorState(.No)
        let state = touchBarState
        if editorState.isInPasswordField {
            return state.passwordTextTouchBar
        }

        return isRichlyEditableForTouchBar(editorState) ? state.richTextTouchBar : state.plainTextTouchBar
    }

    private func updateTextTouchBar() {
        if !touchBarEditorState(.No).isContentEditable {
            return
        }

        let state = touchBarState
        if state.isUpdatingTextTouchBar {
            return
        }

        state.isUpdatingTextTouchBar = true
        defer { state.isUpdatingTextTouchBar = false }

        let controller: WKTextTouchBarItemController
        if let existing = state.textTouchBarItemController {
            controller = existing
        } else {
            controller = WKTextTouchBarItemController(webView: protectedWebView)
            state.textTouchBarItemController = controller
        }

        if !state.startedListeningToCustomizationEvents {
            let center = NotificationCenter.default
            center.addObserver(
                controller,
                selector: #selector(WKTextTouchBarItemController.touchBarDidExitCustomization(_:)),
                name: NSNotification.Name.touchBarDidExitCustomization,
                object: nil
            )
            center.addObserver(
                controller,
                selector: #selector(WKTextTouchBarItemController.touchBarWillEnterCustomization(_:)),
                name: NSNotification.Name.touchBarWillEnterCustomization,
                object: nil
            )
            center.addObserver(
                controller,
                selector: #selector(WKTextTouchBarItemController.didChangeAutomaticTextCompletion(_:)),
                name: NSSpellChecker.didChangeAutomaticTextCompletionNotification,
                object: nil
            )

            state.startedListeningToCustomizationEvents = true
        }

        if state.richTextCandidateListTouchBarItem == nil || state.plainTextCandidateListTouchBarItem == nil
            || state.passwordTextCandidateListTouchBarItem == nil
        {
            let richItem = NSCandidateListTouchBarItem<AnyObject>(identifier: .candidateList)
            richItem.delegate = controller
            state.richTextCandidateListTouchBarItem = richItem
            let plainItem = NSCandidateListTouchBarItem<AnyObject>(identifier: .candidateList)
            plainItem.delegate = controller
            state.plainTextCandidateListTouchBarItem = plainItem
            let passwordItem = NSCandidateListTouchBarItem<AnyObject>(identifier: .candidateList)
            passwordItem.delegate = controller
            state.passwordTextCandidateListTouchBarItem = passwordItem
            requestCandidatesForSelectionIfNeeded()
        }

        if state.richTextTouchBar == nil {
            let touchBar = NSTouchBar()
            state.richTextTouchBar = touchBar
            setUpTextTouchBar(touchBar)
            touchBar.customizationIdentifier = "WKRichTextTouchBar"
        }

        if state.plainTextTouchBar == nil {
            let touchBar = NSTouchBar()
            state.plainTextTouchBar = touchBar
            setUpTextTouchBar(touchBar)
            touchBar.customizationIdentifier = "WKPlainTextTouchBar"
        }

        if NSSpellChecker.isAutomaticTextCompletionEnabled && !state.isCustomizingTouchBar {
            let editorState = touchBarEditorState(.No)
            let showCandidatesList = !editorState.isRangeSelection || editorState.isHandlingAcceptedCandidate
            candidateListItem(editorState)?.update(withInsertionPointVisibility: showCandidatesList)
            protectedWebView?._didUpdateCandidateListVisibility(showCandidatesList)
        }

        if touchBarEditorState(.No).isInPasswordField {
            if state.passwordTextTouchBar == nil {
                let touchBar = NSTouchBar()
                state.passwordTextTouchBar = touchBar
                setUpTextTouchBar(touchBar)
            }
            state.passwordTextCandidateListTouchBarItem?
                .setCandidates(
                    [],
                    forSelectedRange: NSRange(location: 0, length: 0),
                    in: nil
                )
        }

        let textTouchBar = textTouchBar()
        let isShowingCombinedTextFormatItem = textTouchBar?.defaultItemIdentifiers.contains(.textFormat) ?? false
        textTouchBar?.principalItemIdentifier = isShowingCombinedTextFormatItem ? .textFormat : nil

        // Set current typing attributes for rich text. This will ensure that the buttons reflect the state of
        // the text when changing selection throughout the document.
        let editorState = touchBarEditorState(.Yes)
        if isRichlyEditableForTouchBar(editorState) {
            if editorState.hasPostLayoutData {
                controller.setTextIsBold(editorState.isBold)
                controller.setTextIsItalic(editorState.isItalic)
                controller.setTextIsUnderlined(editorState.isUnderlined)
                controller.setTextColor(editorState.textColor.get())
                controller.textListTouchBarViewController.setCurrentListType(editorState.enclosingListType)
                controller.setCurrentTextAlignment(Self.nsTextAlignment(editorState.textAlignment))
            }
            let isShowingCandidateListItem =
                (textTouchBar?.defaultItemIdentifiers.contains(.candidateList) ?? false)
                && NSSpellChecker.isAutomaticTextReplacementEnabled
            controller.usesNarrowTextStyleItem = isShowingCombinedTextFormatItem && isShowingCandidateListItem
        }
    }
}

// Reflection would read main-actor state from any thread.
extension WebViewImplTouchBarState: CustomReflectable {
    nonisolated var customMirror: Mirror { Mirror(self, children: [:]) }
}

// Reflection would read main-actor state from any thread.
extension WKTextListTouchBarViewController: CustomReflectable {
    nonisolated var customMirror: Mirror { Mirror(self, children: [:]) }
}

// Reflection would read main-actor state from any thread.
extension WKTextTouchBarItemController: CustomReflectable {
    nonisolated var customMirror: Mirror { Mirror(self, children: [:]) }
}

#endif // WTF_PLATFORM_MAC && HAVE_TOUCH_BAR
