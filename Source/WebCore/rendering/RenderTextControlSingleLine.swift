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
internal import WebCore_Private.Core.HTMLElement
internal import WebCore_Private.Core.HTMLInputElement
internal import WebCore_Private.Core.IntPoint
internal import WebCore_Private.Core.LayoutPoint
internal import WebCore_Private.Core.LayoutRect
internal import WebCore_Private.Core.LayoutUnit
internal import WebCore_Private.Core.Node
internal import WebCore_Private.Core.NodeInlines
internal import WebCore_Private.Core.RenderBoxInlines
internal import WebCore_Private.Core.RenderObjectStyle
internal import WebCore_Private.Core.RenderTextControl
internal import WebCore_Private.Core.RenderTextControlSingleLine
internal import WebCore_Private.Core.TextControlInnerElements

extension WebCore.RenderTextControlSingleLine {
    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func innerTextElementHasNonVisibleOverflow() -> Bool {
        innerTextRenderer()?.hasNonVisibleOverflow() ?? false
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    override func hasControlClip() -> Bool {
        // Apply control clip for text fields with decorations.
        let input = inputElement()
        return input.containerElement()?.renderBox() != nil
            || input.placeholderElement()?.renderBox() != nil
            || input.innerTextElement().get()?.renderBox() != nil
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    override func computeControlLogicalHeight(
        _ lineHeight: WebCore.LayoutUnit,
        _ nonContentHeight: WebCore.LayoutUnit
    ) -> WebCore.LayoutUnit {
        lineHeight + nonContentHeight
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    override func scrollWidth() -> Int32 {
        guard let inner = innerTextRenderer() else { return super.scrollWidth() }
        // Include the input element's horizontal paddings and decoration width.
        // FIXME: (rdar://N) Swift binds a member call to the furthest C++ base's member, not the nearest override.
        let adjustment = (self as WebCore.RenderBox).paddingBoxWidth() - inner.paddingBoxWidth()
        return (WebCore.LayoutUnit(inner.scrollWidth()) + adjustment).toInt()
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    override func scrollHeight() -> Int32 {
        guard let inner = innerTextRenderer() else { return super.scrollHeight() }
        // Include the input element's vertical paddings and decoration height.
        // FIXME: (rdar://N) Swift binds a member call to the furthest C++ base's member, not the nearest override.
        let adjustment = (self as WebCore.RenderBox).paddingBoxHeight() - inner.paddingBoxHeight()
        return (WebCore.LayoutUnit(inner.scrollHeight()) + adjustment).toInt()
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    override func scrollLeft() -> Int32 {
        guard let inner = innerTextRenderer() else { return super.scrollLeft() }
        return inner.scrollLeft()
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    override func scrollTop() -> Int32 {
        guard let inner = innerTextRenderer() else { return super.scrollTop() }
        return inner.scrollTop()
    }
}
