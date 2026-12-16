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
import WebKit_Internal
internal import WebCore
import wtf

extension WebKit.WebViewImpl {
    // MARK: - Writing Tools

    #if ENABLE_WRITING_TOOLS
    @cxx
    @implementation
    func showWritingTools(_ tool: WTRequestedTool) {
        let page = protectedPage
        var selectionRect = NSRect.zero
        if page.editorState.selectionType == .Range {
            let rect = page.selectionBoundingRectInRootViewCoordinates()
            selectionRect = NSRect(rect)
        }

        Self.showWritingToolsForSwift(tool, selectionRect, protectedWebView)
    }

    @cxx
    @implementation
    func shouldAllowWritingToolsAffordance() -> Bool {
        let page = protectedPage
        return page.writingToolsBehavior() != .None
            && page.editorState.isEditableOrRanged()
            && !WebKit.isSingleLineInputType(focusedElementInputType)
    }

    @cxx
    @implementation
    func shouldSendSelectionUpdatesForWritingToolsAffordance() -> Bool {
        let page = protectedPage
        if !page.preferences().textInputClientSelectionUpdatesEnabled() {
            return false
        }

        if !isEditable() && configurationWritingToolsBehaviorForSwift() == .None {
            return false
        }

        #if HAVE_APPKIT_SIRI_AFFORDANCE
        if !PAL.isWritingToolsUIFrameworkAvailable() {
            return false
        }

        // FIXME: We shouldn't need to consult `isEnhancedSiriAvailable` once rdar://189956835 is fixed.
        return Self.writingToolsViewControllerIsEnhancedSiriAvailableForSwift()
        #else
        return false
        #endif
    }

    #if ENABLE_CONTEXT_MENUS
    @cxx
    @implementation
    func canHandleContextMenuWritingTools() -> Bool {
        if !PAL.isWritingToolsUIFrameworkAvailable() || !Self.writingToolsViewControllerIsAvailableForSwift()
            || protectedPage.writingToolsBehavior() == .None
        {
            return false
        }

        #if HAVE_APPKIT_SIRI_AFFORDANCE
        if Self.writingToolsViewControllerIsEnhancedSiriAvailableForSwift() {
            return false
        }
        #endif

        return true
    }
    #endif

    // MARK: - Text animations

    @cxx
    @implementation
    func removeTextAnimationForAnimationID(_ uuid: WTF.UUID) {
        if !protectedPage.preferences().textAnimationsEnabled() {
            return
        }

        let manager = textAnimationTypeManagerForSwift()
        let animationID = uuid.createNSUUID()
        manager.get()?.removeTextAnimation(forAnimationID: animationID.get())
    }

    @cxx
    @implementation
    func hideTextAnimationView() {
        let manager = textAnimationTypeManagerForSwift()
        manager.get()?.hideTextAnimationView()
    }
    #endif
}

#endif // WTF_PLATFORM_MAC
