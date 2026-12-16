// Copyright (C) 2015-2022 Apple Inc. All rights reserved.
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
import Foundation
import WebKit_Internal
import wtf
private import pal.spi.mac.NSTextFinderSPI

// FIXME: Implement scrollFindMatchToVisible.
// FIXME: The NSTextFinder overlay doesn't move with scrolling; we should have a mode where we manage the overlay.

extension WKTextFinderClient {
    fileprivate static let maximumFindMatches: UInt = 1000

    private static let findOptionsBackwards: UInt = 1 << 0
    private static let findOptionsWrap: UInt = 1 << 1
    private static let findOptionsCaseInsensitive: UInt = 1 << 2
    private static let findOptionsStartsWith: UInt = 1 << 3

    fileprivate static func kitFindOptions(_ findOptions: NSTextFinderAsynchronousDocumentFindOptions, usePlatformFindUI: Bool) -> UInt16 {
        let textFinderOptions = UInt(findOptions.rawValue)
        var kitFindOptions: UInt16 = 0

        if textFinderOptions & findOptionsBackwards != 0 {
            kitFindOptions |= WebKit.FindOptions.Backwards.rawValue
        }
        if textFinderOptions & findOptionsWrap != 0 {
            kitFindOptions |= WebKit.FindOptions.WrapAround.rawValue
        }
        if textFinderOptions & findOptionsCaseInsensitive != 0 {
            kitFindOptions |= WebKit.FindOptions.CaseInsensitive.rawValue
        }
        if textFinderOptions & findOptionsStartsWith != 0 {
            kitFindOptions |= WebKit.FindOptions.AtWordStarts.rawValue
        }

        if !usePlatformFindUI {
            kitFindOptions |= WebKit.FindOptions.ShowOverlay.rawValue
            kitFindOptions |= WebKit.FindOptions.ShowFindIndicator.rawValue
            kitFindOptions |= WebKit.FindOptions.DetermineMatchIndex.rawValue
        }
        return kitFindOptions
    }
}

@objc
@implementation
extension WKTextFinderClient {
    @nonobjc
    private var page = WebKit.WeakPtrWebPageProxy()

    @nonobjc
    private var findReplyCallbacks: [([Any]?, Bool) -> Void] = []

    @nonobjc
    private var imageReplyCallbacks: [(NSImage?) -> Void] = []

    @nonobjc
    private let usePlatformFindUI: Bool

    @nonobjc
    private weak var view: NSView?

    @nonobjc
    final private var protectedPage: WebKit.WebPageProxy {
        guard let page = page.get() else {
            preconditionFailure("The text finder client's page is gone")
        }
        return page
    }

    @MainActor
    init(webView: WKWebView, usePlatformFindUI: Bool) {
        self.usePlatformFindUI = usePlatformFindUI
        super.init()

        let webViewPage = webView._protectedPage()
        guard let page = webViewPage.get() else {
            preconditionFailure("The web view has no page")
        }

        self.page = WebKit.CxxInteropSupport.makeWeakPtr(page)
        view = webView
        WebKit.setTextFinderFindClients(page, self)
    }

    @objc(willDestroyView:)
    func willDestroy(_ view: NSView) {
        let page = protectedPage
        self.page = WebKit.WeakPtrWebPageProxy()

        WebKit.setTextFinderFindClients(page, nil)
        self.view = nil
    }

    // MARK: - NSTextFinderClient SPI

    @objc(replaceMatches:withString:inSelectionOnly:resultCollector:)
    override func replaceMatches(
        _ matches: [Any]?,
        with replacementText: String?,
        inSelectionOnly selectionOnly: Bool,
        resultCollector: ((Int) -> Void)?
    ) {
        let matches = matches ?? []
        var matchIndices = WebKit.TextFinderMatchIndices()
        matchIndices.reserveCapacity(matches.count)
        for match in matches {
            // Replacing no matches replaces the selection, which is where a step's match is.
            if let match = match as? WKTextFinderMatch, !match.representsSelection {
                matchIndices.append(consuming: match.index)
            }
        }

        protectedPage.replaceMatches(
            consuming: matchIndices,
            WTF.String(nullableNSString: replacementText),
            selectionOnly,
            consuming: .init { numberOfReplacements in
                guard let resultCollector else {
                    preconditionFailure("The replace has no result collector")
                }
                resultCollector(Int(truncatingIfNeeded: numberOfReplacements))
            }
        )
    }

    @objc(findMatchesForString:relativeToMatch:findOptions:maxResults:resultCollector:)
    override func findMatches(
        for targetString: String?,
        relativeTo relativeMatch: (any NSTextFinderAsynchronousDocumentFindMatch)?,
        findOptions: NSTextFinderAsynchronousDocumentFindOptions,
        maxResults: Int,
        resultCollector: (([Any]?, Bool) -> Void)?
    ) {
        // Limit the number of results, for performance reasons; NSTextFinder always
        // passes either 1 or NSUIntegerMax, which results in search time being
        // proportional to document length.
        let maxResults = min(UInt(bitPattern: maxResults), Self.maximumFindMatches)
        let kitFindOptions = Self.kitFindOptions(findOptions, usePlatformFindUI: usePlatformFindUI)

        let progress = Progress(totalUnitCount: 1)
        findReplyCallbacks.append { matches, didWrap in
            progress.completedUnitCount = 1
            guard let resultCollector else {
                preconditionFailure("The find has no result collector")
            }
            resultCollector(matches, didWrap)
        }

        // NSTextFinder asks for one match when stepping, but WebKit's find UI still counts and highlights the others.
        let page = protectedPage
        if maxResults == 1 {
            WebKit.findStringForTextFinder(
                page,
                targetString,
                kitFindOptions,
                UInt32(usePlatformFindUI ? maxResults : Self.maximumFindMatches)
            )
        } else {
            WebKit.findStringMatchesForTextFinder(page, targetString, kitFindOptions, UInt32(maxResults))
        }
    }

    @objc(getSelectedText:)
    override func getSelectedText(_ completionHandler: ((String?) -> Void)?) {
        WebKit.getSelectedTextForTextFinder(protectedPage) { string in
            guard let completionHandler else {
                preconditionFailure("The selected text request has no completion handler")
            }
            completionHandler(string)
        }
    }

    @objc(selectFindMatch:completionHandler:)
    override func select(
        _ findMatch: (any NSTextFinderAsynchronousDocumentFindMatch)?,
        completionHandler: (() -> Void)?
    ) {
        assert(completionHandler == nil)

        guard let textFinderMatch = findMatch as? WKTextFinderMatch else {
            assertionFailure("The find match is not a WKTextFinderMatch")
            return
        }

        if textFinderMatch.representsSelection {
            return
        }

        protectedPage.selectFindMatch(Int32(bitPattern: textFinderMatch.index))
    }

    @objc(scrollFindMatchToVisible:)
    override func scrollFindMatchToVisible(_ findMatch: (any NSTextFinderAsynchronousDocumentFindMatch)?) {
        if usePlatformFindUI {
            return
        }

        guard let textFinderMatch = findMatch as? WKTextFinderMatch else {
            assertionFailure("The find match is not a WKTextFinderMatch")
            return
        }

        if textFinderMatch.representsSelection {
            return
        }

        protectedPage.indicateFindMatch(Int32(bitPattern: textFinderMatch.index))
    }
}

@objc(TextFinderFindClient)
@implementation
extension WKTextFinderClient {
    var hasPendingImageReply: Bool {
        !imageReplyCallbacks.isEmpty
    }

    @objc(didFindStringMatchesWithRects:didWrapAround:)
    func didFindStringMatches(withRects rectsForMatches: [[NSValue]], didWrapAround: Bool) {
        if findReplyCallbacks.isEmpty {
            return
        }

        let matches = rectsForMatches.enumerated().map { match(withIndex: $0.offset, rects: $0.element, representsSelection: false) }
        findReplyCallbacks.removeFirst()(matches, didWrapAround)
    }

    @objc(didFindSelectedMatchWithRects:didWrapAround:)
    func didFindSelectedMatch(withRects rects: [NSValue], didWrapAround: Bool) {
        if findReplyCallbacks.isEmpty {
            return
        }

        findReplyCallbacks.removeFirst()([match(withIndex: 0, rects: rects, representsSelection: true)], didWrapAround)
    }

    @nonobjc
    final private func match(withIndex index: Int, rects: [NSValue], representsSelection: Bool) -> WKTextFinderMatch {
        WKTextFinderMatch(
            client: self,
            view: view,
            index: UInt32(index),
            rects: usePlatformFindUI ? rects : [],
            representsSelection: representsSelection
        )
    }

    @objc(didGetImageForMatchResult:)
    func didGetImage(forMatchResult image: NSImage) {
        if imageReplyCallbacks.isEmpty {
            return
        }

        let callback = imageReplyCallbacks.removeFirst()
        callback(image)
    }

    // MARK: - WKTextFinderMatch callbacks

    @objc(getImageForMatchResult:completionHandler:)
    func getImageForMatchResult(_ findMatch: WKTextFinderMatch, completionHandler: @escaping (NSImage?) -> Void) {
        if !usePlatformFindUI {
            completionHandler(nil)
            return
        }

        imageReplyCallbacks.append(completionHandler)

        // FIXME: There is no guarantee that this will ever result in didGetImageForMatchResult
        // being called (and thus us calling our completion handler); we should harden this
        // against all of the early returns in FindController::getImageForFindMatch.
        // FIXME: A match that represents the selection has no index of its own, so this snapshots the first
        // match from the last find-all, if there was one, instead of the selection.
        protectedPage.getImageForFindMatch(Int32(bitPattern: findMatch.index))
    }
}

// Reflection would read the page, view and reply callbacks, which only the main thread touches, from any thread.
extension WKTextFinderClient: CustomReflectable {
    nonisolated var customMirror: Mirror { Mirror(self, children: [:]) }
}

#endif // WTF_PLATFORM_MAC
