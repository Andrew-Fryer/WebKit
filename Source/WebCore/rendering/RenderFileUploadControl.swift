// Copyright (C) 2026 Apple Inc. All rights reserved.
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

internal import WebCore_Private.Core.FormControlsBoundaryTypesInlines
internal import WebCore_Private.Core.HTMLInputElement
internal import WebCore_Private.Core.LayoutPoint
internal import WebCore_Private.Core.LayoutUnit
internal import WebCore_Private.Core.Node
internal import WebCore_Private.Core.NodeInlines
internal import WebCore_Private.Core.PaintInfo
internal import WebCore_Private.Core.RenderBoxInlines
internal import WebCore_Private.Core.RenderFileUploadControl

// Holds a +1 Ref on an HTMLInputElement across DOM-mutating or event-dispatching calls.
@inline(never)
private func withProtectedElement(
    _ element: consuming WebCore.HTMLInputElement,
    _ body: (WebCore.HTMLInputElement) -> Void
) {
    withExtendedLifetime(element) {
        body(element)
    }
}

extension WebCore.RenderFileUploadControl {
    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    func maxFilenameLogicalWidth() -> Int32 {
        #if WTF_PLATFORM_COCOA
        let iconLogicalWidth = Self.nodeLogicalHeight(uploadButton())
        #else
        let iconLogicalWidth = Self.iconLogicalWidth
        #endif
        let iconSpace: Int32 = inputElement().icon() != nil ? iconLogicalWidth + Self.iconFilenameSpacing : 0
        return max(
            0,
            contentBoxLogicalWidth().round() &- Self.nodeLogicalWidth(uploadButton()) &- Self.afterButtonSpacing &- iconSpace
        )
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    override func updateFromElement() {
        assert(inputElement().isFileUpload())

        if let button = uploadButton() {
            let newCanReceiveDroppedFilesState = inputElement().canReceiveDroppedFiles()
            if m_canReceiveDroppedFiles != newCanReceiveDroppedFilesState {
                m_canReceiveDroppedFiles = newCanReceiveDroppedFilesState
                withProtectedElement(button) {
                    $0.setActive(newCanReceiveDroppedFilesState, .All)
                }
            }
        }
        // This only supports clearing out the files, but that's OK because for
        // security reasons that's the only change the DOM is allowed to make.
        let files = inputElement().files()
        assert(files != nil)
        if let files, files.isEmpty() {
            repaint()
        }
    }
}
