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

#if WTF_PLATFORM_MAC && ENABLE_SERVICE_CONTROLS

import AppKit
import UniformTypeIdentifiers
import WebKit_Internal
internal import WebCore
import wtf
private import pal.spi.mac.NSMenuSPI
private import pal.spi.mac.NSSharingServicePickerSPI

extension WebKit.WebContextMenuProxyMac {
    func handleShareMenuItem() {
        let sharedItem = createShareMenuItem(.Popover)
        guard let shareMenuItem = sharedItem.get() else { return }
        let menu = self.menu
        attachMenu(menu, to: shareMenuItem)
        if let action = shareMenuItem.action {
            NSApplication.shared.sendAction(action, to: shareMenuItem.target, from: shareMenuItem)
        }
        withExtendedLifetime(menu) {}
    }

    private func swiftString(_ string: WTF.String) -> String? {
        let nsString = string.createNSString()
        return nsString.get()
    }

    private func itemProvider(_ data: Data?, _ typeIdentifier: String) -> NSItemProvider? {
        let provider = WebKit.WebContextMenuProxyMac.itemProviderWithData(data, typeIdentifier)
        return provider.get()
    }

    private func attachMenu(_ menu: NSMenu?, to item: NSMenuItem) {
        // Safety: m_menu and handleShareMenuItem's local strong reference keep the menu alive for as long as the item, a local of that function, is used.
        unsafe item.menu = menu
    }

    func clearServicesMenu() {
        WKSharingServicePickerDelegate.shared.picker = nil
        menu = nil
    }

    @cxx
    @implementation
    func showServicesMenu() {
        setupServicesMenu()
        WKSharingServicePickerDelegate.shared.setMenuProxy(self)
        let location = menuLocation()
        menu?.popUp(positioning: nil, at: NSPoint(location), in: webView)
    }

    private func setupServicesMenu() {
        let context = contextData()
        let includeEditorServices = context.controlledDataIsEditable()
        let hasControlledImage = context.controlledImage() != nil
        var isPDFAttachment = false
        var attachmentDataObject: Data?
        let attachmentRef = requiredPage().attachmentForIdentifier(context.controlledImageAttachmentID())
        let attachment = attachmentRef.get()
        if let attachment {
            isPDFAttachment = attachment.utiType() == WTF.String(UTType.pdf.identifier)
            let attachmentData = attachment.associatedElementNSData()
            attachmentDataObject = attachmentData.get()
        }
        var items: [Any]
        if hasControlledImage {
            if let attachment {
                guard let provider = itemProvider(attachmentDataObject, swiftString(attachment.utiType()) ?? "") else { return }
                items = [provider]
            } else {
                let tiffData = controlledImageTIFFRepresentation()
                guard let provider = itemProvider(tiffData.get().map { $0 as Data }, UTType.tiff.identifier) else { return }
                items = [provider]
            }
        } else {
            let selectionObject = controlledSelection()
            if let selection = selectionObject.get() {
                items = [selection]
            } else if isPDFAttachment, let attachment {
                guard let provider = itemProvider(attachmentDataObject, swiftString(attachment.utiType()) ?? "") else { return }
                items = [provider]
            } else {
                WebKit.LogChannel.ContextMenu().debugLog.error("No service controlled item represented in the context")
                return
            }
        }

        let delegate = WKSharingServicePickerDelegate.shared
        let picker = NSSharingServicePicker(items: items)
        picker.style = hasControlledImage || isPDFAttachment ? .rollover : .textSelection
        picker.delegate = delegate
        delegate.picker = picker
        delegate.filtersEditingServices = !includeEditorServices
        delegate.handlesEditingReplacement = includeEditorServices

        let bounds = context.controlledImageBounds()
        var imageRect = NSRect.zero
        if let view = webView, let window = window() {
            imageRect = window.convertToScreen(view.convert(NSRect(bounds), to: nil))
        }
        delegate.sourceFrame = imageRect
        delegate.attachmentID = swiftString(context.controlledImageAttachmentID())

        menu = picker.menu()?.copy() as? NSMenu
        if !hasControlledImage {
            menu?.showsStateColumn = true
        }

        appendRemoveBackgroundItemToControlledImageMenuIfNeeded()

        // Explicitly add a menu item for each telephone number that is in the selection.
        var telephoneNumberMenuItems: [NSMenuItem] = []
        for number in selectedTelephoneNumbers() {
            if let item = WebKit.menuItemForTelephoneNumber(number) {
                item.indentationLevel = 1
                telephoneNumberMenuItems.append(item)
            }
        }

        if !telephoneNumberMenuItems.isEmpty {
            if let existing = menu {
                existing.insertItem(.separator(), at: 0)
            } else {
                menu = NSMenu()
            }
            let groupTitle = WebKit.menuItemTitleForTelephoneNumberGroup()
            let groupEntry = NSMenuItem(title: groupTitle.get() ?? "", action: nil, keyEquivalent: "")
            groupEntry.isEnabled = false
            menu?.insertItem(groupEntry, at: 0)
            for (index, item) in telephoneNumberMenuItems.enumerated() {
                menu?.insertItem(item, at: index + 1)
            }
        }

        // If there is no services menu, then the existing services on the system have changed, so refresh that list of services.
        if menu == nil {
            Self.refreshExistingServices()
        }
    }
}

#endif
