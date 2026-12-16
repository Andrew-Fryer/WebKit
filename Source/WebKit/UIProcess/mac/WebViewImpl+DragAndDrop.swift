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
import UniformTypeIdentifiers
import WebKit_Internal
internal import WebCore
import wtf

extension WebKit.WebViewImpl {
    // FIXME: (rdar://191370661) Read these from LegacyNSPasteboardTypes.h once its inline functions no longer over-release under thin LTO.
    static let legacyStringPasteboardType = NSPasteboard.PasteboardType("NSStringPboardType")
    private static let legacyFilenamesPasteboardType = NSPasteboard.PasteboardType("NSFilenamesPboardType")
    private static let legacyTIFFPasteboardType = NSPasteboard.PasteboardType("NeXT TIFF v4.0 pasteboard type")
    private static let legacyURLPasteboardType = NSPasteboard.PasteboardType("Apple URL pasteboard type")
    private static let legacyFilesPromisePasteboardType = NSPasteboard.PasteboardType("Apple files promise pasteboard type")

    private static let webArchivePasteboardType = NSPasteboard.PasteboardType(WebKit.PasteboardTypes.WebArchivePboardType)
    private static let webURLsWithTitlesPasteboardType = NSPasteboard.PasteboardType(WebKit.PasteboardTypes.WebURLsWithTitlesPboardType)
    private static let webURLPasteboardType = NSPasteboard.PasteboardType(WebKit.PasteboardTypes.WebURLPboardType)
    private static let webURLNamePasteboardType = NSPasteboard.PasteboardType(WebKit.PasteboardTypes.WebURLNamePboardType)
    private static let dummyPasteboardType = NSPasteboard.PasteboardType(WebKit.PasteboardTypes.WebDummyPboardType)

    static func pasteboardTypes(_ types: [Any]) -> [NSPasteboard.PasteboardType] {
        types.compactMap { $0 as? String }.map { NSPasteboard.PasteboardType($0) }
    }

    static let editingPasteboardTypes = pasteboardTypes(WebKit.PasteboardTypes.forEditingSingleton())
    private static let urlPasteboardTypes = pasteboardTypes(WebKit.PasteboardTypes.forURLSingleton())
}

#if ENABLE_DRAG_SUPPORT

private struct DragApplicationFlags: OptionSet {
    let rawValue: UInt8

    static let isModal = Self(rawValue: WebCore.DragApplicationFlags.IsModal.rawValue)
    static let isSource = Self(rawValue: WebCore.DragApplicationFlags.IsSource.rawValue)
    static let hasAttachedSheet = Self(rawValue: WebCore.DragApplicationFlags.HasAttachedSheet.rawValue)
    static let isCopyKeyDown = Self(rawValue: WebCore.DragApplicationFlags.IsCopyKeyDown.rawValue)
}

extension WebKit.WebViewImpl {
    // MARK: - Helpers

    fileprivate func dragLocations(_ draggingInfo: (any NSDraggingInfo)?) -> (client: WebCore.IntPoint, global: WebCore.IntPoint) {
        let view = protectedWebView
        let location = draggingInfo?.draggingLocation ?? .zero
        let client = WebCore.IntPoint(view?.convert(location, from: nil) ?? .zero)
        let global = globalPointForSwift(location, WebKit.RetainPtrNSWindow(window()))
        return (client, global)
    }

    fileprivate func applicationFlagsForDrag(_ view: NSView?, _ draggingInfo: (any NSDraggingInfo)?) -> DragApplicationFlags {
        assert(WTF.hasProcessPrivilege(.CanCommunicateWithWindowServer))

        var flags: DragApplicationFlags = []
        if NSApp.modalWindow != nil {
            flags.insert(.isModal)
        }
        if window()?.attachedSheet != nil {
            flags.insert(.hasAttachedSheet)
        }
        if let source = draggingInfo?.draggingSource, let view, (source as AnyObject) === view {
            flags.insert(.isSource)
        }
        if let event = NSApp.currentEvent, event.modifierFlags.contains(.option) {
            flags.insert(.isCopyKeyDown)
        }
        return flags
    }

    fileprivate func dragDataForDrop(
        _ draggingInfo: (any NSDraggingInfo)?,
        _ view: NSView?,
        destinationAction: UInt?,
        mimeTypes: [String]?
    ) -> WebCore.DragData {
        let (client, global) = dragLocations(draggingInfo)
        return makeDragDataForSwift(
            WebKit.RetainPtrNSObject(draggingInfo.flatMap { $0 as AnyObject as? NSObject }),
            client,
            global,
            draggingInfo?.draggingSourceOperationMask ?? [],
            applicationFlagsForDrag(view, draggingInfo).rawValue,
            destinationAction != nil,
            destinationAction ?? 0,
            WebKit.RetainPtrNSArray(mimeTypes ?? [])
        )
    }

    func promisedFileMIMETypes(_ info: any NSDraggingInfo) -> [String] {
        let receiverTypes = promiseReceiverFileTypesForSwift(WebKit.RetainPtrNSObject(info as AnyObject as? NSObject))
        var mimeTypes = ((receiverTypes.get() as? [String]) ?? []).compactMap { UTType($0)?.preferredMIMEType }

        if mimeTypes.isEmpty {
            guard let filenames = info.draggingPasteboard.propertyList(forType: Self.legacyFilenamesPasteboardType) as? [Any] else {
                return []
            }
            for name in filenames {
                guard let pathExtension = (name as? String).map({ ($0 as NSString).pathExtension }), !pathExtension.isEmpty else {
                    continue
                }
                guard let type = UTType(filenameExtension: pathExtension) else {
                    continue
                }
                if let mimeType = type.preferredMIMEType {
                    mimeTypes.append(mimeType)
                }
            }
        }
        return mimeTypes
    }

    // MARK: - Destination

    @cxx
    @implementation
    func draggedImage(_ image: WebKit.RetainPtrNSImage, _ endPoint: CGPoint, _ operation: NSDragOperation) {
        sendDragEndToPage(endPoint, operation)
    }

    func sendDragEndToPage(_ endPoint: CGPoint, _ dragOperationMask: NSDragOperation) {
        let dragWindow = window()
        let windowImageLoc = dragWindow?.convertPoint(fromScreen: NSPointFromCGPoint(endPoint)) ?? .zero
        let windowMouseLoc = windowImageLoc

        // Prevent queued mouseDragged events from coming after the drag and fake mouseUp event.
        setIgnoresMouseDraggedEvents(true)

        let view = protectedWebView
        let clientLocation = WebCore.IntPoint(view?.convert(windowImageLoc, from: nil) ?? .zero)
        dragEndedForSwift(clientLocation, globalPointForSwift(windowMouseLoc, WebKit.RetainPtrNSWindow(dragWindow)), dragOperationMask)
    }

    func draggingEntered(_ draggingInfo: any NSDraggingInfo) -> NSDragOperation {
        let view = protectedWebView
        let page = protectedPage
        var dragData = dragDataForDrop(
            draggingInfo,
            view,
            destinationAction: view?._web_dragDestinationAction(for: draggingInfo).rawValue ?? 0,
            mimeTypes: promisedFileMIMETypes(draggingInfo)
        )

        page.resetCurrentDragInformation()
        page.dragEntered(&dragData, WTF.String(draggingInfo.draggingPasteboard.name.rawValue))
        setInitialNumberOfValidItemsForDrop(draggingInfo.numberOfValidItemsForDrop)
        return .copy
    }

    private func nsDragOperation(_ dragOperation: WebCore.DragOperation?) -> NSDragOperation {
        guard let dragOperation else {
            return []
        }
        switch dragOperation {
        case .Copy: return .copy
        case .Link: return .link
        case .Generic: return .generic
        case .Private: return .private
        case .Move: return .move
        case .Delete: return .delete
        @unknown default:
            return []
        }
    }

    func draggingUpdated(_ draggingInfo: any NSDraggingInfo) -> NSDragOperation {
        let view = protectedWebView
        let page = protectedPage
        var dragData = dragDataForDrop(
            draggingInfo,
            view,
            destinationAction: view?._web_dragDestinationAction(for: draggingInfo).rawValue ?? 0,
            mimeTypes: promisedFileMIMETypes(draggingInfo)
        )
        page.dragUpdated(&dragData, WTF.String(draggingInfo.draggingPasteboard.name.rawValue))

        var numberOfValidItemsForDrop = Int(page.currentDragNumberOfFilesToBeAccepted())

        let currentOperation = Optional(fromCxx: page.currentDragOperation())
        if currentOperation == nil {
            numberOfValidItemsForDrop = initialNumberOfValidItemsForDrop()
        }

        var draggingFormation = NSDraggingFormation.none
        if page.currentDragIsOverFileInput() && numberOfValidItemsForDrop > 0 {
            draggingFormation = .list
        }

        if draggingInfo.numberOfValidItemsForDrop != numberOfValidItemsForDrop {
            draggingInfo.numberOfValidItemsForDrop = numberOfValidItemsForDrop
        }
        if draggingInfo.draggingFormation != draggingFormation {
            draggingInfo.draggingFormation = draggingFormation
        }

        return nsDragOperation(currentOperation)
    }

    func draggingExited(_ draggingInfo: (any NSDraggingInfo)?) {
        let view = protectedWebView
        let page = protectedPage
        var dragData = dragDataForDrop(draggingInfo, view, destinationAction: nil, mimeTypes: nil)
        page.dragExited(&dragData)
        page.resetCurrentDragInformation()
        draggingInfo?.numberOfValidItemsForDrop = initialNumberOfValidItemsForDrop()
        setInitialNumberOfValidItemsForDrop(0)
    }

    func prepareForDragOperation(_ draggingInfo: any NSDraggingInfo) -> Bool {
        true
    }

    // MARK: - Performing a drop

    func performDragOperation(_ draggingInfo: any NSDraggingInfo) -> Bool {
        let view = protectedWebView
        let dragData = dragDataForDrop(draggingInfo, view, destinationAction: nil, mimeTypes: nil)

        let types = draggingInfo.draggingPasteboard.types ?? []

        // https://bugs.webkit.org/show_bug.cgi?id=307601
        let hasWebArchive = types.contains(Self.webArchivePasteboardType)
        let hasFilePromises = types.contains(Self.legacyFilesPromisePasteboardType)
        let isDragFromSelf = applicationFlagsForDrag(view, draggingInfo).contains(.isSource)
        if hasFilePromises && !(hasWebArchive && isDragFromSelf) {
            return handleLegacyFilesPromisePasteboardForSwift(WebKit.RetainPtrNSObject(draggingInfo as AnyObject as? NSObject), dragData)
        }

        if types.contains(Self.legacyFilenamesPasteboardType) {
            return handleLegacyFilesPasteboardForSwift(WebKit.RetainPtrNSObject(draggingInfo as AnyObject as? NSObject), dragData)
        }

        performDragOperationWithoutFiles(dragData, WTF.String(draggingInfo.draggingPasteboard.name.rawValue))
        return true
    }

    @cxx
    @implementation
    func registerDraggedTypes() {
        var types = Set(Self.editingPasteboardTypes).union(Self.urlPasteboardTypes)
        types.insert(Self.dummyPasteboardType)
        protectedWebView?.registerForDraggedTypes(Array(types))
    }

    // MARK: - File promise provider

    func fileNameForFilePromiseProvider(_ provider: NSFilePromiseProvider, _ fileType: String) -> String? {
        if let userInfo = provider.userInfo as? WKPromisedAttachmentContext {
            return userInfo.fileName
        }

        if let data = promisedImageDragData {
            return data.filename.description
        }

        return nil
    }

    private func webKitUnknownError() -> NSError {
        NSError(domain: WKErrorDomain, code: WKError.Code.unknown.rawValue, userInfo: nil)
    }

    func didPerformDragOperation(_ handled: Bool) {
        protectedWebView?._web_didPerformDragOperation(handled)
    }

    func writeToURLForFilePromiseProvider(
        _ provider: NSFilePromiseProvider,
        _ fileURL: URL,
        _ completionHandler: @escaping @Sendable ((any Error)?) -> Void
    ) {
        if let userInfo = provider.userInfo as? WKPromisedAttachmentContext {
            if writeAttachmentFileWrapperToURL(WTF.String(userInfo.attachmentIdentifier), WebKit.RetainPtrNSURL(fileURL), completionHandler)
            {
                return
            }
            completionHandler(webKitUnknownError())
            return
        }

        if let data = promisedImageDragData {
            var imageData: Data?
            let promisedData = promisedImageDataForSwift()
            if let nsData = promisedData.get(), nsData.count > 0 {
                imageData = nsData as Data
            }
            if imageData == nil && !data.url.isEmpty() {
                if let imageURL = NSURL(string: data.url.description) {
                    imageData = try? Data(contentsOf: imageURL as URL)
                }
            }
            if let imageData {
                do {
                    try imageData.write(to: fileURL, options: .atomic)
                    if !data.url.isEmpty() {
                        WTF.FileSystemImpl.setMetadataURL(WTF.String(fileURL.path), data.url, WTF.String())
                    }
                    completionHandler(nil)
                } catch {
                    completionHandler(error)
                }
                return
            }
        }

        completionHandler(webKitUnknownError())
    }

    // MARK: - Source

    func dragSourceOperationMask(_ session: NSDraggingSession, _ context: NSDraggingContext) -> NSDragOperation {
        let defaultOperationMask: NSDragOperation =
            (context == .outsideApplication || protectedPage.currentDragIsOverFileInput()) ? .copy : [.generic, .move, .copy]
        #if ENABLE_DRAG_SOURCE_CUSTOMIZATION
        if let view = protectedWebView {
            return view._web_dragSourceOperationMask(for: context, defaultMask: defaultOperationMask)
        }
        #endif
        return defaultOperationMask
    }

    func draggingSessionWillBegin(_ session: NSDraggingSession, _ point: NSPoint) {
        #if ENABLE_DRAG_SOURCE_CUSTOMIZATION
        protectedWebView?._web_draggingSession(session, willBeginAt: point)
        #endif
    }

    func draggingSessionEnded(_ session: NSDraggingSession, _ endPoint: NSPoint, _ operation: NSDragOperation) {
        sendDragEndToPage(NSPointToCGPoint(endPoint), operation)
        #if HAVE_APPKIT_GESTURES_SUPPORT
        let gestureController = protectedAppKitGestureController()
        gestureController.get()?.clearGestureDragState()
        #endif
        #if ENABLE_DRAG_SOURCE_CUSTOMIZATION
        protectedWebView?._web_draggingSession(session, endedAt: endPoint, operation: operation)
        #endif
    }

    @cxx
    @implementation
    func cancelDrag() {
        protectedPage.dragCancelled(WebKit.OptionalFrameIdentifier())
        #if HAVE_APPKIT_GESTURES_SUPPORT
        let gestureController = protectedAppKitGestureController()
        gestureController.get()?.clearGestureDragState()
        #endif
    }

    // MARK: - Promised image data

    @cxx
    @implementation
    func writePromisedImageDragDataToPasteboard(_ pasteboardPointer: WebKit.RetainPtrNSPasteboard) {
        guard let pasteboard = pasteboardPointer.get(), let data = promisedImageDragData else {
            return
        }

        let visibleURLString = data.visibleURL.description
        let titleString = data.title.description

        pasteboard.setString(visibleURLString, forType: Self.legacyStringPasteboardType)
        pasteboard.setString(visibleURLString, forType: Self.webURLPasteboardType)
        pasteboard.setString(titleString, forType: Self.webURLNamePasteboardType)
        pasteboard.setPropertyList([[visibleURLString], [titleString]], forType: Self.webURLsWithTitlesPasteboardType)

        if let nsURL = NSURL(string: visibleURLString) {
            if let baseCocoaURL = nsURL.baseURL {
                pasteboard.setPropertyList([nsURL.relativeString, baseCocoaURL.absoluteString], forType: Self.legacyURLPasteboardType)
            } else {
                pasteboard.setPropertyList([nsURL.absoluteString ?? "", ""], forType: Self.legacyURLPasteboardType)
            }
        } else {
            pasteboard.setPropertyList(["", ""], forType: Self.legacyURLPasteboardType)
        }

        let imageData = promisedImageDataForSwift()
        if !data.imageUTI.isEmpty(), let nsData = imageData.get(), nsData.count > 0 {
            pasteboard.setData(nsData as Data, forType: NSPasteboard.PasteboardType(data.imageUTI.description))
        }

        if let tiffData = promisedImageTIFFDataForSwift().get() {
            pasteboard.setData(tiffData as Data, forType: Self.legacyTIFFPasteboardType)
        }

        let archiveData = promisedImageArchiveDataForSwift()
        if let nsData = archiveData.get() {
            pasteboard.setData(nsData as Data, forType: NSPasteboard.PasteboardType(UTType.webArchive.identifier))
            pasteboard.setData(nsData as Data, forType: Self.webArchivePasteboardType)
        }

        if !data.originIdentifier.isEmpty() {
            writePromisedImageOriginForSwift(WebKit.RetainPtrNSPasteboard(pasteboard))
        }
    }

    func pasteboardChangedOwner(_ pasteboard: NSPasteboard) {
        clearPromisedImageDragData()
    }

    func provideDataForPasteboard(_ pasteboard: NSPasteboard?, _ type: String) {
        guard promisedImageDragData != nil else {
            return
        }

        let promisedData = promisedImageDataForSwift()
        if type == promisedImageUTIForSwift().description, let platformData = promisedData.get() {
            pasteboard?.setData(platformData as Data, forType: NSPasteboard.PasteboardType(type))
        }

        if NSPasteboard.PasteboardType(type) == Self.legacyTIFFPasteboardType {
            pasteboard?.setData(promisedImageTIFFDataForSwift().get() as Data?, forType: Self.legacyTIFFPasteboardType)
        }
    }

    private func fileExists(_ path: String) -> Bool {
        (try? FileManager.default.attributesOfItem(atPath: path)) != nil
    }

    private func pathWithUniqueFilenameForPath(_ path: String) -> String {
        // "Fix" the filename of the path.
        let filename: String = filenameByFixingIllegalCharacters((path as NSString).lastPathComponent)
        var updatedPath = ((path as NSString).deletingLastPathComponent as NSString).appendingPathComponent(filename)

        if fileExists(updatedPath) {
            // Don't overwrite existing file by appending "-n", "-n.ext" or "-n.ext.ext" to the filename.
            var extensions: String?
            var pathWithoutExtensions: String
            var lastPathComponent = (updatedPath as NSString).lastPathComponent
            let periodRange = (lastPathComponent as NSString).range(of: ".")

            if periodRange.location == NSNotFound {
                pathWithoutExtensions = updatedPath
            } else {
                extensions = (lastPathComponent as NSString).substring(from: periodRange.location + 1)
                lastPathComponent = (lastPathComponent as NSString).substring(to: periodRange.location)
                pathWithoutExtensions = ((updatedPath as NSString).deletingLastPathComponent as NSString)
                    .appendingPathComponent(lastPathComponent)
            }

            var i: UInt32 = 1
            while true {
                let pathWithAppendedNumber = "\(pathWithoutExtensions)-\(i)"
                if let extensions, !extensions.isEmpty {
                    updatedPath = (pathWithAppendedNumber as NSString).appendingPathExtension(extensions) ?? pathWithAppendedNumber
                } else {
                    updatedPath = pathWithAppendedNumber
                }
                if !fileExists(updatedPath) {
                    break
                }
                i += 1
            }
        }

        return updatedPath
    }

    @cxx
    @implementation
    func namesOfPromisedFilesDroppedAtDestination(_ dropDestination: WebKit.RetainPtrNSURL) -> WebKit.RetainPtrNSArray {
        guard let data = promisedImageDragData else {
            return WebKit.RetainPtrNSArray()
        }

        var wrapper: FileWrapper?
        let promisedData = promisedImageDataForSwift()
        if promisedImageHasDataForSwift() {
            if let nsData = promisedData.get() {
                wrapper = FileWrapper(regularFileWithContents: nsData as Data)
            }
        } else if !data.url.isEmpty() {
            if let url = NSURL(string: data.url.description) {
                wrapper = try? FileWrapper(url: url as URL, options: .immediate)
            }
        }

        guard let wrapper else {
            #if ASSERT_ENABLED
            WebKit.LogChannel.DragAndDrop().releaseLog.error("Failed to create image file.")
            #endif
            return WebKit.RetainPtrNSArray()
        }

        wrapper.preferredFilename = data.filename.description

        // FIXME: Report an error if we fail to create a file.
        let destinationPath = dropDestination.get()?.path ?? ""
        var path = (destinationPath as NSString).appendingPathComponent(wrapper.preferredFilename ?? "")
        path = pathWithUniqueFilenameForPath(path)
        do {
            try wrapper.write(to: URL(fileURLWithPath: path, isDirectory: false), options: .withNameUpdating, originalContentsURL: nil)
        } catch {
            #if ASSERT_ENABLED
            WebKit.LogChannel.DragAndDrop().releaseLog
                .error("Failed to create image file via -[NSFileWrapper writeToURL:options:originalContentsURL:error:]")
            #endif
        }

        if !data.url.isEmpty() {
            WTF.FileSystemImpl.setMetadataURL(WTF.String(path), data.url, WTF.String())
        }

        return WebKit.RetainPtrNSArray([(path as NSString).lastPathComponent])
    }

    func mightBeginDragWhileInactive() -> Bool {
        if window()?.isKeyWindow == true {
            return false
        }
        return editorStateSelectionIsRange()
    }
}

#endif // ENABLE_DRAG_SUPPORT

extension WebKit.WebViewImpl {
    func startWindowDrag() {
        guard let event = lastMouseDownEvent else {
            return
        }
        window()?.performDrag(with: event)
    }
}

#endif // WTF_PLATFORM_MAC
