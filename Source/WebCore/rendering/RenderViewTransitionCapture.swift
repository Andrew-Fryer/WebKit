// Copyright (C) 2024 Apple Inc. All rights reserved.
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

internal import WebCore_Private

private func toFloatRect(_ rect: WebCore.LayoutRect) -> WebCore.FloatRect {
    WebCore.FloatRect(rect.x().toFloat(), rect.y().toFloat(), rect.width().toFloat(), rect.height().toFloat())
}

private func toFloatSize(_ size: WebCore.LayoutSize) -> WebCore.FloatSize {
    WebCore.FloatSize(size.width().toFloat(), size.height().toFloat())
}

extension WebCore.RenderViewTransitionCapture {
    /// Returns whether the capture can reuse existing composited layers.
    @cxx
    @implementation
    public func canUseExistingLayers() -> Bool {
        !hasNonVisibleOverflow() && hasNoObjectViewBox()
    }

    /// Updates the captured intrinsic size, overflow rect, and layer offset.
    @cxx
    @implementation
    public func setCapturedSize(
        _ size: WebCore.LayoutSize,
        _ overflowRect: WebCore.LayoutRect,
        _ layerToLayoutOffset: WebCore.LayoutPoint
    ) -> Bool {
        if m_overflowRect == overflowRect && intrinsicSize() == size && m_layerToLayoutOffset == layerToLayoutOffset {
            return false
        }
        m_imageIntrinsicSize = size
        renderReplacedSetIntrinsicSize(size)
        m_overflowRect = overflowRect
        m_layerToLayoutOffset = layerToLayoutOffset
        return true
    }

    @cxx
    @implementation
    public override func intrinsicSizeChanged() {
        if intrinsicSize() == m_imageIntrinsicSize {
            return
        }
        renderReplacedSetIntrinsicSize(m_imageIntrinsicSize)
        invalidateContentLogicalWidths()
        setNeedsLayout()
    }

    /// Paints the captured image buffer into the replaced content rect.
    @cxx
    @implementation
    public func paintReplacedBody(_ context: WebCore.LentGraphicsContext, _ paintOffset: WebCore.LayoutPoint) {
        if context.detectingContentfulPaint() {
            return
        }

        guard let imageLogicalSize = oldImageLogicalSize().value else {
            return
        }

        var contentRect = replacedContentRect()
        contentRect.moveBy(paintOffset)

        let viewBox = resolvedObjectViewBox(toFloatSize(intrinsicSize())).value

        // dstRect: where to draw on screen.
        // srcRect: which portion of the snapshot to draw (defaults to the full image).
        var dstRect = toFloatRect(m_localOverflowRect)
        var srcRect = WebCore.FloatRect(WebCore.FloatPoint(), imageLogicalSize)

        if let viewBox {
            if hasNonVisibleOverflow() {
                // Clipped (e.g. contain: paint): map only the view-box region onto replacedContentRect.
                dstRect = toFloatRect(contentRect)
                srcRect = viewBox
            } else {
                // Overflow-visible: scale the full image so the view-box region maps onto replacedContentRect.
                dstRect = WebCore.snapRectToDevicePixels(
                    computePaintRectForObjectViewBox(contentRect),
                    document().deviceScaleFactor()
                )
            }
        }

        drawOldImageBuffer(context, dstRect, srcRect)
    }

    @cxx
    @implementation
    public override func layout() {
        renderReplacedLayout()
        // Move the overflow rect of the captured renderer into layout coords, and then scale/position so that the intrinsic size subset covers
        // our replaced content rect.
        m_localOverflowRect = m_overflowRect
        m_localOverflowRect.moveBy(
            WebCore.LayoutPoint(
                WebCore.LayoutUnit() - m_layerToLayoutOffset.x(),
                WebCore.LayoutUnit() - m_layerToLayoutOffset.y()
            )
        )
        let contentRect = replacedContentRect()
        let currentIntrinsicSize = intrinsicSize()
        m_scale = WebCore.FloatSize(
            contentRect.width().toFloat() / currentIntrinsicSize.width().toFloat(),
            contentRect.height().toFloat() / currentIntrinsicSize.height().toFloat()
        )
        m_localOverflowRect.scale(m_scale.width(), m_scale.height())
        m_localOverflowRect.moveBy(contentRect.location())

        let viewBox = resolvedObjectViewBox(toFloatSize(currentIntrinsicSize)).value

        // For the clipped view-box case, don't expand visual overflow: the element clips to its
        // own border, and expanding would expose stale CA contents outside the painted area.
        if viewBox != nil && hasNonVisibleOverflow() {
            return
        }

        var overflowRect = m_localOverflowRect
        if viewBox != nil {
            overflowRect.unite(computePaintRectForObjectViewBox(contentRect))
        }
        addVisualOverflow(overflowRect)
    }

    @cxx
    @implementation
    public override func updateFromStyle() {
        renderReplacedUpdateFromStyle()

        // The ::view-transition-new(root) capture should hold exactly the snapshot containing
        // block without overflow, but can host layers that extend outside this area. Force overflow
        // clipping.
        // effectiveOverflowX/Y checks paintContainmentApplies(), which requires element() != null and
        // therefore always returns false for pseudo-elements. Check usedContain() directly so that
        // contain: paint on ::view-transition-old/new correctly triggers overflow clipping.
        if effectiveOverflowX() != .Visible
            || effectiveOverflowY() != .Visible
            || hasPaintContainment()
            || (m_isRootElementCapture && self[.Style].pseudoElementType().value == .ViewTransitionNew)
        {
            markHasNonVisibleOverflow()
        }
    }

    /// Returns the inset of the scaled capture from the visual overflow rect.
    @cxx
    @implementation
    public func captureContentInset() -> WebCore.LayoutPoint {
        var location = m_localOverflowRect.location()
        let visualOrigin = visualOverflowRect().location()
        location.moveBy(
            WebCore.LayoutPoint(
                WebCore.LayoutUnit() - visualOrigin.x(),
                WebCore.LayoutUnit() - visualOrigin.y()
            )
        )
        return location
    }

    @cxx
    @implementation
    public override func paintsContent() -> Bool {
        if self[.Style].pseudoElementType().value == .ViewTransitionOld {
            return true
        }
        return !canUseExistingLayers()
    }

    @cxx
    @implementation
    public override func zoomedNaturalDimensions() -> WebCore.NaturalDimensions {
        WebCore.NaturalDimensions.fixed(toFloatSize(intrinsicSize()))
    }
}
