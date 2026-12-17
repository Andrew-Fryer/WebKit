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
internal import WebCore_Private.Core.HTMLAttachmentElement
internal import WebCore_Private.Core.HTMLElement
internal import WebCore_Private.Core.LayoutPoint
internal import WebCore_Private.Core.LayoutRect
internal import WebCore_Private.Core.LayoutSize
internal import WebCore_Private.Core.NaturalDimensions
internal import WebCore_Private.Core.PaintInfo
internal import WebCore_Private.Core.RenderAttachment
internal import WebCore_Private.Core.RenderBox
internal import WebCore_Private.Core.RenderObject
internal import WebCore_Private.Core.RenderReplaced
internal import WebCore_Private.Core.RenderTheme
internal import WebCore_Private.Core.StyleAppearance

#if ENABLE_ATTACHMENT_ELEMENT
// Holds a +1 Ref on an HTMLAttachmentElement across DOM-mutating or event-dispatching calls.
@inline(never)
private func withProtectedElement(
    _ element: consuming WebCore.HTMLAttachmentElement,
    _ body: (WebCore.HTMLAttachmentElement) -> Void
) {
    withExtendedLifetime(element) {
        body(element)
    }
}

// swift-format-ignore: AllPublicDeclarationsHaveDocumentation
@cxx
@implementation
public func renderAttachmentPaintReplaced(
    _ self: WebCore.RenderAttachment,
    _ paintInfo: WebCore.PaintInfoView,
    _ offset: WebCore.LayoutPoint
) {
    assert(!self.isSkippedContentRootForSwift())

    if paintInfo.phase() != .Selection || !self.hasVisibleBoxDecorations() || !self[.Style].hasUsedAppearance() {
        return
    }

    var paintRect = self.borderBoxRect()
    paintRect.moveBy(offset)

    // C++: RenderAttachment.cpp:136
    _ = self.theme().paint(self, paintInfo, paintRect)
}

extension WebCore.RenderAttachment {
    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    override func layout() {
        let size = layoutWideLayoutAttachmentOnly()
        if !size.isEmpty() {
            setIntrinsicSize(size)
            replacedLayoutForSwift()
            if hasShadowContent() {
                layoutShadowContent(intrinsicSize())
            }
            return
        }

        var newIntrinsicSize = theme().attachmentIntrinsicSize(self)

        if !theme().attachmentShouldAllowWidthToShrink(self) {
            m_minimumIntrinsicWidth = max(m_minimumIntrinsicWidth, newIntrinsicSize.width())
            newIntrinsicSize.setWidth(m_minimumIntrinsicWidth)
        }

        setIntrinsicSize(newIntrinsicSize)

        replacedLayoutForSwift()

        if hasShadowContent() {
            layoutShadowContent(newIntrinsicSize)
        }
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func layoutWideLayoutAttachmentOnly() -> WebCore.LayoutSize {
        if let container = attachmentElement().wideLayoutShadowContainer(),
            let renderer = WebCore.downcastRenderBox(container.renderer())
        {
            if renderer.needsLayout() {
                renderer.layout()
            }
            assert(!renderer.needsLayout())
            return renderer.borderBoxSize()
        }
        return WebCore.LayoutSize()
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func shouldDrawBorder() -> Bool {
        if self[.Style].usedAppearance() == .BorderlessAttachment {
            return false
        }
        return m_shouldDrawBorder
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func setSelectionState(_ state: WebCore.RenderObject.HighlightState) {
        // Safety: calls the base setter on this renderer, which is alive for the call. C++: RenderAttachment.cpp:115
        unsafe replacedSetSelectionStateForSwift(state)

        let mapped: WebCore.HTMLAttachmentElement.HighlightState =
            switch state {
            case .None: .None
            case .Start: .Start
            case .Inside: .Inside
            case .End: .End
            case .Both: .Both
            @unknown default: .None
            }
        withProtectedElement(attachmentElement()) {
            $0.addSelectionClasses(mapped)
        }
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func zoomedNaturalDimensions() -> WebCore.NaturalDimensions {
        let size = intrinsicSize()
        return WebCore.NaturalDimensions.fixed(WebCore.FloatSize(size.width().toFloat(), size.height().toFloat()))
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func paintWideLayoutAttachmentOnly(
        _ paintInfo: WebCore.PaintInfoView,
        _ offset: WebCore.LayoutPoint
    ) -> Bool {
        if paintInfo.phase() != .Foreground && paintInfo.phase() != .Selection {
            return false
        }

        if let container = attachmentElement().wideLayoutShadowContainer() {
            if let renderer = container.renderer() {
                paintWideLayoutShadow(renderer, paintInfo, offset)
            }

            withProtectedElement(attachmentElement()) {
                $0.requestWideLayoutIconIfNeeded()
            }
            return true
        }
        return false
    }
}
#endif
