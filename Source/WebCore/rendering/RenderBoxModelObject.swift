// Copyright (C) 1999 Lars Knoll (knoll@kde.org)
//           (C) 1999 Antti Koivisto (koivisto@kde.org)
//           (C) 2005 Allan Sandfeld Jensen (kde@carewolf.com)
//           (C) 2005, 2006 Samuel Weinig (sam.weinig@gmail.com)
// Copyright (C) 2005-2025 Apple Inc. All rights reserved.
// Copyright (C) 2010-2018 Google Inc. All rights reserved.
//
// This library is free software; you can redistribute it and/or
// modify it under the terms of the GNU Library General Public
// License as published by the Free Software Foundation; either
// version 2 of the License, or (at your option) any later version.
//
// This library is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
// Library General Public License for more details.
//
// You should have received a copy of the GNU Library General Public License
// along with this library; see the file COPYING.LIB.  If not, write to
// the Free Software Foundation, Inc., 51 Franklin Street, Fifth Floor,
// Boston, MA 02110-1301, USA.

internal import WebCore_Private

private func toFloatRect(_ rect: WebCore.LayoutRect) -> WebCore.FloatRect {
    WebCore.FloatRect(rect.x().toFloat(), rect.y().toFloat(), rect.width().toFloat(), rect.height().toFloat())
}

extension WebCore.RenderBoxModelObject {
    /// Returns the containing block used for percentage height resolution, if any.
    @cxx
    @implementation
    public func containingBlockForAutoHeightDetectionImpl() -> WebCore.RenderObject.RendererSlot {
        let obj = self as WebCore.RenderObject
        // For percentage heights: The percentage is calculated with respect to the
        // height of the generated box's containing block. If the height of the
        // containing block is not specified explicitly (i.e., it depends on content
        // height), and this element is not absolutely positioned, the used height is
        // calculated as if 'auto' was specified.
        if obj.isOutOfFlowPositioned() {
            return WebCore.RenderObject.RendererSlot()
        }

        // Anonymous block boxes are ignored when resolving percentage values that
        // would refer to it: the closest non-anonymous ancestor box is used instead.
        var ancestor = obj.containingBlockSwift()
        while let current = ancestor, current.shouldSkipForPercentageResolution() {
            ancestor = (current as WebCore.RenderObject).containingBlockSwift()
        }
        guard let ancestor else {
            assertionFailure()
            return WebCore.RenderObject.RendererSlot()
        }

        let ancestorObj = ancestor as WebCore.RenderObject
        // Matching RenderBox::percentageLogicalHeightIsResolvable() by
        // ignoring table cell's attribute value, where it says that table cells
        // violate what the CSS spec says to do with heights. Basically we don't care
        // if the cell specified a height or not.
        if ancestorObj.isRenderTableCell() {
            return WebCore.RenderObject.RendererSlot()
        }

        // Match RenderBox::availableLogicalHeightUsing by special casing the layout
        // view. The available height is taken from the frame.
        if ancestorObj.isRenderView() {
            return WebCore.RenderObject.RendererSlot()
        }

        if WebCore.RenderBoxModelObject.isOutOfFlowWithImplicitHeight(ancestor) {
            return WebCore.RenderObject.RendererSlot()
        }

        return WebCore.RenderObject.RendererSlot(ancestorObj)
    }

    /// Determines the image decoding mode for drawing a bitmap image.
    @cxx
    @implementation
    public func decodingModeForImageDrawBody(
        _ bitmapImage: WebCore.BitmapImage?,
        _ paintBehavior: WebCore.RenderBoxModelObject.PaintBehaviorFlags,
        _ elementDecodingMode: WebCore.DecodingMode
    ) -> WebCore.DecodingMode {
        // Some document types force synchronous decoding.
        if document().isImageDocument() {
            return .Synchronous
        }

        // A PaintBehavior may force synchronous decoding.
        if paintBehavior.contains(WebCore.PaintBehavior.Snapshotting) {
            return .Synchronous
        }

        guard let bitmapImage else {
            return .Synchronous
        }

        let defaultDecodingMode = { () -> WebCore.DecodingMode in
            if paintBehavior.contains(WebCore.PaintBehavior.ForceSynchronousImageDecode) {
                return .Synchronous
            }

            // First tile paint.
            if paintBehavior.contains(WebCore.PaintBehavior.DefaultAsynchronousImageDecode) {
                // No image has been painted in this element yet and it should not flicker with previous painting.
                let mayOverlapOtherClients = self.bitmapImageMayOverlapOtherClients(bitmapImage)
                if let element = self.element(), !element.hasEverPaintedImages() && !mayOverlapOtherClients {
                    return .Asynchronous
                }
            }

            // FIXME: Calling isVisibleInViewport() is not cheap. Find a way to make this faster.
            return (self as WebCore.RenderElement).isVisibleInViewportSwift() ? .Synchronous : .Asynchronous
        }

        // <img decoding="sync"> forces synchronous decoding.
        if elementDecodingMode == .Synchronous {
            return .Synchronous
        }

        // <img decoding="async"> forces asynchronous decoding but make sure this
        // will not cause flickering.
        if elementDecodingMode == .Asynchronous {
            if bitmapImage.isAsyncDecodingEnabledForTesting() || bitmapImage.isAnimated() {
                return .Asynchronous
            }

            // Choose a decodingMode such that the image does not flicker.
            return defaultDecodingMode()
        }

        // isAsyncDecodingEnabledForTesting() forces async image decoding regardless of the size.
        if bitmapImage.isAsyncDecodingEnabledForTesting() {
            return .Asynchronous
        }

        // Animated image case.
        if bitmapImage.isAnimated() {
            if bitmapImage.isLargeForDecoding() && settings().animatedImageAsyncDecodingEnabled() {
                return .Asynchronous
            }
            return .Synchronous
        }

        // Large image case.
        if !(bitmapImage.isLargeForDecoding() && settings().largeImageAsyncDecodingEnabled()) {
            return .Synchronous
        }

        // Choose a decodingMode such that the image does not flicker.
        return defaultDecodingMode()
    }

    func relativePositionOffsetSwift() -> WebCore.LayoutSize {
        let kinds = insetEdgeKinds()
        if (kinds & 0x249) == 0x249 {
            return WebCore.LayoutSize()
        }

        let obj = self as WebCore.RenderObject
        // This is a workaround for anonymous blocks interfering with percentage
        // offset resolution. The proper fix is to not construct anonymous blocks in the
        // first place (see webkit.org/b/307004).
        var containingBlock = obj.containingBlockSwift()
        while let current = containingBlock, current.isAnonymousBlock() {
            containingBlock = (current as WebCore.RenderObject).containingBlockSwift()
        }
        guard let cb = containingBlock else {
            return WebCore.LayoutSize()
        }
        let cbObj = cb as WebCore.RenderObject

        let leftKind = kinds & 0x7
        let rightKind = (kinds >> 3) & 0x7
        let topKind = (kinds >> 6) & 0x7
        let bottomKind = (kinds >> 9) & 0x7

        let leftIsAuto = (leftKind & 1) != 0
        let rightIsAuto = (rightKind & 1) != 0
        let topIsAuto = (topKind & 1) != 0
        let bottomIsAuto = (bottomKind & 1) != 0

        let leftIsFixed = (leftKind & 2) != 0
        let rightIsFixed = (rightKind & 2) != 0
        let topIsFixed = (topKind & 2) != 0
        let bottomIsFixed = (bottomKind & 2) != 0

        let topIsPercentOrCalc = (topKind & 4) != 0
        let bottomIsPercentOrCalc = (bottomKind & 4) != 0

        var offset = WebCore.LayoutSize()
        if topIsFixed && leftIsFixed && bottomIsAuto && rightIsAuto && cbObj.writingMode().isAnyLeftToRight() {
            offset.expand(
                evaluateInsetLength(.Left, WebCore.LayoutUnit()),
                evaluateInsetLength(.Top, WebCore.LayoutUnit())
            )
            return offset
        }

        // Objects that shrink to avoid floats normally use available line width when computing containing block width. However
        // in the case of relative positioning using percentages, we can't do this. The offset should always be resolved using the
        // available width of the containing block. Therefore we don't use containingBlockLogicalWidthForContent() here, but instead explicitly
        // call availableWidth on our containing block.
        if !leftIsAuto || !rightIsAuto {
            let availableWidth = { () -> WebCore.LayoutUnit in
                guard let renderBox = obj.asRenderBox(), renderBox.isGridItem() else {
                    return cb.contentBoxWidth()
                }
                // For grid items the containing block is the grid area, so offsets should be resolved against that.
                return self.gridAreaContentDimensionForRelativeOffset(renderBox, true, cb.contentBoxWidth())
            }
            if !leftIsAuto {
                if !rightIsAuto && !cbObj.writingMode().isAnyLeftToRight() {
                    let refWidth = !rightIsFixed ? availableWidth() : WebCore.LayoutUnit()
                    offset.setWidth(WebCore.LayoutUnit() - evaluateInsetLength(.Right, refWidth))
                } else {
                    let refWidth = !leftIsFixed ? availableWidth() : WebCore.LayoutUnit()
                    offset.expand(evaluateInsetLength(.Left, refWidth), WebCore.LayoutUnit())
                }
            } else if !rightIsAuto {
                let refWidth = !rightIsFixed ? availableWidth() : WebCore.LayoutUnit()
                offset.expand(WebCore.LayoutUnit() - evaluateInsetLength(.Right, refWidth), WebCore.LayoutUnit())
            }
        }

        // If the containing block of a relatively positioned element does not
        // specify a height, a percentage top or bottom offset should be resolved as
        // auto. An exception to this is if the containing block has the WinIE quirk
        // where <html> and <body> assume the size of the viewport. In this case,
        // calculate the percent offset based on this height.
        // See <https://bugs.webkit.org/show_bug.cgi?id=26396>.
        // Another exception is a grid item, as the containing block is the grid area:
        // https://drafts.csswg.org/css-grid/#grid-item-sizing
        if topIsAuto && bottomIsAuto {
            return offset
        }

        let containingBlockHasDefiniteHeight = cb.hasDefiniteLogicalHeightForPercentageResolutionFromStyle()
        verifyDefiniteHeightConsistencyIfEnabled(cb, containingBlockHasDefiniteHeight)

        let availableHeight = { () -> WebCore.LayoutUnit in
            guard let renderBox = obj.asRenderBox(), renderBox.isGridItem() else {
                return cb.contentBoxHeight()
            }
            // For grid items the containing block is the grid area, so offsets should be resolved against that.
            return self.gridAreaContentDimensionForRelativeOffset(renderBox, false, cb.contentBoxHeight())
        }
        if !topIsAuto && (!topIsPercentOrCalc || containingBlockHasDefiniteHeight) {
            // FIXME: The computation of the available height is repeated later for "bottom".
            // We could refactor this and move it to some common code for both ifs, however moving it outside of the ifs
            // is not possible as it'd cause performance regressions.
            let refHeight = !topIsFixed ? availableHeight() : WebCore.LayoutUnit()
            offset.expand(WebCore.LayoutUnit(), evaluateInsetLength(.Top, refHeight))
        } else if !bottomIsAuto && (!bottomIsPercentOrCalc || containingBlockHasDefiniteHeight) {
            // FIXME: Check comment above for "top", it applies here too.
            let refHeight = !bottomIsFixed ? availableHeight() : WebCore.LayoutUnit()
            offset.expand(WebCore.LayoutUnit(), WebCore.LayoutUnit() - evaluateInsetLength(.Bottom, refHeight))
        }
        return offset
    }

    /// Computes the relative positioning offset for this box model object.
    @cxx
    @implementation
    public func relativePositionOffset() -> WebCore.LayoutSize {
        relativePositionOffsetSwift()
    }

    /// Computes the position relative to the offset parent starting from `startPoint`.
    @cxx
    @implementation
    public func adjustedPositionRelativeToOffsetParent(_ startPoint: WebCore.LayoutPoint) -> WebCore.LayoutPoint {
        let obj = self as WebCore.RenderObject
        // If the element is the HTML body element or doesn't have a parent
        // return 0 and stop this algorithm.
        if obj.isBody() || obj.parent() == nil {
            return WebCore.LayoutPoint()
        }

        var referencePoint = startPoint

        // If the offsetParent of the element is null, or is the HTML body element,
        // return the distance between the canvas origin and the left border edge
        // of the element and stop this algorithm.
        if let offsetParent = self.offsetParent() {
            let offsetParentObj = offsetParent as WebCore.RenderObject
            if let renderBox = offsetParentObj.asRenderBox(), !offsetParentObj.isBody() && !offsetParentObj.isRenderTable() {
                referencePoint.move(
                    WebCore.LayoutUnit() - renderBox.borderLeft(),
                    WebCore.LayoutUnit() - renderBox.borderTop()
                )
            } else if offsetParentObj.isInlineBox() && !obj.isOutOfFlowPositioned() {
                // In-flow content is positioned relative to the inline formatting context root, while out-of-flow boxes are already positioned
                // relative to the inline box.
                let topLeft = offsetParent.firstFragmentBorderBoxRect().location()
                referencePoint.move(WebCore.LayoutUnit() - topLeft.x(), WebCore.LayoutUnit() - topLeft.y())
            }

            if !obj.isOutOfFlowPositioned() || obj.fragmentedFlowState() != .NotInsideFlow {
                if obj.isRelativelyPositioned() {
                    referencePoint.move(self.relativePositionOffset())
                } else if obj.isStickilyPositioned() {
                    referencePoint.move(self.stickyPositionOffsetSwift())
                }

                var ancestor = obj.parent()
                while let current = ancestor, !WebCore.RenderObject.isSameRenderer(current, offsetParentObj) {
                    // FIXME: What are we supposed to do inside SVG content?
                    let currentObj = current as WebCore.RenderObject
                    if currentObj.isRenderFragmentedFlow() {
                        // Translate from the flow into the column the point falls in.
                        if let topLeft = multiColumnFlowFragmentTopLeft(currentObj, &referencePoint).value {
                            referencePoint.moveBy(topLeft)
                        }
                    } else if !obj.isOutOfFlowPositioned() {
                        if let renderBox = currentObj.asRenderBox() {
                            referencePoint.moveBy(renderBox.topLeftLocation())
                        }
                    }

                    ancestor = currentObj.parent()
                }

                if let renderBox = offsetParentObj.asRenderBox(), offsetParentObj.isBody() && !offsetParentObj.isPositioned() {
                    referencePoint.moveBy(renderBox.topLeftLocation())
                }
            }
        }

        return referencePoint
    }

    /// Computes sticky positioning constraints relative to the scrolling ancestor.
    @cxx
    @implementation
    public func computeStickyPositionConstraintsData(
        _ constrainingRect: WebCore.FloatRect
    ) -> WebCore.RenderBoxModelObject.StickyConstraintsData {
        let obj = self as WebCore.RenderObject
        var data = WebCore.RenderBoxModelObject.StickyConstraintsData()

        // Do not use anonymous containing blocks to determine sticky constraints. We want the size
        // of the first true containing block, because that is what imposes the limitation on the
        // movement of stickily positioned items.
        // Table rows are also skipped because a sticky cell should be constrained by its section
        // (thead/tbody/tfoot), not by the individual row whose content box is the same height as the cell.
        var containingBlock = obj.containingBlockSwift()
        while let current = containingBlock {
            let currentObj = current as WebCore.RenderObject
            guard !currentObj.isRenderBlock() || current.isAnonymousBlock() || currentObj.isRenderTableRow() else {
                break
            }
            containingBlock = currentObj.containingBlockSwift()
        }
        guard let cb = containingBlock else {
            assertionFailure()
            return data
        }
        let cbObj = cb as WebCore.RenderObject

        let enclosingClippingLayer = hasLayer() ? layer()?.enclosingOverflowClipLayer(WebCore.ExcludeSelf) : nil
        let enclosingClippingBox: WebCore.RenderBox
        if let enclosingClippingLayer,
            let clippingBox = (enclosingClippingLayer.renderer() as WebCore.RenderObject).asRenderBox()
        {
            enclosingClippingBox = clippingBox
        } else {
            enclosingClippingBox = view()
        }

        var containerContentRect: WebCore.LayoutRect
        if enclosingClippingLayer == nil || !WebCore.RenderObject.isSameRenderer(cbObj, enclosingClippingBox) {
            // In this case either the scrolling element is the view or there is another containing block in
            // the hierarchy between this stickily positioned item and its scrolling ancestor. In both cases,
            // we use the content box rectangle of the containing block, which is what should constrain the
            // movement.
            containerContentRect = cb.computedCSSContentBoxRect()
        } else {
            containerContentRect = cb.layoutOverflowRect()
            containerContentRect.contract(
                WebCore.LayoutBoxExtent(
                    cb.computedCSSPaddingTop(),
                    cb.computedCSSPaddingRight(),
                    cb.computedCSSPaddingBottom(),
                    cb.computedCSSPaddingLeft()
                )
            )
        }

        let maxWidth = cb.contentBoxLogicalWidth()

        // Sticky positioned element ignore any override logical width on the containing block (as they don't call
        // containingBlockLogicalWidthForContent). It's unclear whether this is totally fine.
        let minMargin = stickyMinMargin(maxWidth)

        // Compute the container-relative area within which the sticky element is allowed to move.
        containerContentRect.contract(minMargin)

        // Finally compute container rect relative to the scrolling ancestor. We pass an empty
        // mode here, because sticky positioning should ignore transforms.
        var containerRectRelativeToScrollingAncestor = WebCore.RenderBoxModelObject.localToContainerBoundingBox(
            cbObj,
            containerContentRect,
            enclosingClippingBox,
            WebCore.RenderObject.MapCoordinatesFlags()
        )
        if let enclosingClippingLayer {
            var containerLocationRelativeToScrollingAncestor =
                containerRectRelativeToScrollingAncestor.location()
                - WebCore.FloatSize(
                    (enclosingClippingBox.borderLeft() + enclosingClippingBox.paddingLeft()).toFloat(),
                    (enclosingClippingBox.borderTop() + enclosingClippingBox.paddingTop()).toFloat()
                )
            if !WebCore.RenderObject.isSameRenderer(enclosingClippingBox, cbObj) {
                if let scrollableArea = enclosingClippingLayer.scrollableArea() {
                    let scrollOffset = scrollableArea.scrollOffset()
                    containerLocationRelativeToScrollingAncestor =
                        containerLocationRelativeToScrollingAncestor + WebCore.FloatSize(Float(scrollOffset.x()), Float(scrollOffset.y()))
                }
            }
            containerRectRelativeToScrollingAncestor.setLocation(containerLocationRelativeToScrollingAncestor)
        }
        data.containingBlockRect = containerRectRelativeToScrollingAncestor

        // Now compute the sticky box rect, also relative to the scrolling ancestor.
        var stickyBoxRect = self.borderBoxRectInContainer()

        // Ideally, it would be possible to call this->localToContainerQuad to determine the frame
        // rectangle in the coordinate system of the scrolling ancestor, but localToContainerQuad
        // itself depends on sticky positioning! Instead, start from the parent but first adjusting
        // the rectangle for the writing mode of this stickily-positioned element. We also pass an
        // empty mode here because sticky positioning should ignore transforms.
        //
        // FIXME: It would also be nice to not have to call localToContainerQuad again since we
        // have already done a similar call to move from the containing block to the scrolling
        // ancestor above, but localToContainerQuad takes care of a lot of complex situations
        // involving inlines, tables, and transformations.
        guard let parent = obj.parent() else {
            assertionFailure()
            return data
        }
        let parentObj = parent as WebCore.RenderObject
        if let parentBox = parentObj.asRenderBox() {
            parentBox.blockStartRelativeToPhysical(&stickyBoxRect)
        }
        var stickyBoxRelativeToScrollingAncestor = WebCore.RenderBoxModelObject.localToContainerBoundingBox(
            parentObj,
            stickyBoxRect,
            enclosingClippingBox,
            WebCore.RenderObject.MapCoordinatesFlags()
        )

        if let enclosingClippingLayer {
            stickyBoxRelativeToScrollingAncestor.move(
                WebCore.FloatSize(
                    -(enclosingClippingBox.borderLeft() + enclosingClippingBox.paddingLeft()).toFloat(),
                    -(enclosingClippingBox.borderTop() + enclosingClippingBox.paddingTop()).toFloat()
                )
            )

            if !WebCore.RenderObject.isSameRenderer(enclosingClippingBox, parentObj) {
                if let scrollableArea = enclosingClippingLayer.scrollableArea() {
                    let scrollOffset = scrollableArea.scrollOffset()
                    stickyBoxRelativeToScrollingAncestor.moveBy(WebCore.FloatPoint(Float(scrollOffset.x()), Float(scrollOffset.y())))
                }
            }
        }
        data.stickyBoxRect = stickyBoxRelativeToScrollingAncestor

        let kinds = insetEdgeKinds()
        if (kinds & 1) == 0 {
            data.leftOffset = evaluateInsetFloat(.Left, constrainingRect.width())
            data.anchorEdges |= WebCore.AnchorEdgeLeft.rawValue
        }

        if ((kinds >> 3) & 1) == 0 {
            data.rightOffset = evaluateInsetFloat(.Right, constrainingRect.width())
            data.anchorEdges |= WebCore.AnchorEdgeRight.rawValue
        }

        if ((kinds >> 6) & 1) == 0 {
            data.topOffset = evaluateInsetFloat(.Top, constrainingRect.height())
            data.anchorEdges |= WebCore.AnchorEdgeTop.rawValue
        }

        if ((kinds >> 9) & 1) == 0 {
            data.bottomOffset = evaluateInsetFloat(.Bottom, constrainingRect.height())
            data.anchorEdges |= WebCore.AnchorEdgeBottom.rawValue
        }

        let hasRight = (data.anchorEdges & WebCore.AnchorEdgeRight.rawValue) != 0
        let hasLeft = (data.anchorEdges & WebCore.AnchorEdgeLeft.rawValue) != 0
        if hasRight && hasLeft {
            let availableSpace = constrainingRect.width() - data.leftOffset - data.rightOffset
            if data.stickyBoxRect.width() > availableSpace {
                let delta = data.stickyBoxRect.width() - availableSpace
                if cbObj.writingMode().isAnyLeftToRight() {
                    data.rightOffset -= delta
                } else {
                    data.leftOffset -= delta
                }
            }
        }

        let hasBottom = (data.anchorEdges & WebCore.AnchorEdgeBottom.rawValue) != 0
        let hasTop = (data.anchorEdges & WebCore.AnchorEdgeTop.rawValue) != 0
        if hasBottom && hasTop {
            let availableSpace = constrainingRect.height() - data.topOffset - data.bottomOffset
            if data.stickyBoxRect.height() > availableSpace {
                let delta = data.stickyBoxRect.height() - availableSpace
                if cbObj.writingMode().isAnyTopToBottom() {
                    data.bottomOffset -= delta
                } else {
                    data.topOffset -= delta
                }
            }
        }

        return data
    }

    /// Returns the constraining rectangle used for sticky positioning.
    @cxx
    @implementation
    public func constrainingRectForStickyPosition() -> WebCore.FloatRect {
        let obj = self as WebCore.RenderObject
        let enclosingClippingLayer = hasLayer() ? layer()?.enclosingOverflowClipLayer(WebCore.ExcludeSelf) : nil

        if let enclosingClippingLayer,
            let enclosingClippingBox = (enclosingClippingLayer.renderer() as WebCore.RenderObject).asRenderBox()
        {
            var clipRect = enclosingClippingBox.overflowClipRect(WebCore.LayoutPoint(), .IgnoreOverlayScrollbarSize, .BlockBackground)
            clipRect.contract(
                WebCore.LayoutSize(
                    enclosingClippingBox.paddingLeft() + enclosingClippingBox.paddingRight(),
                    enclosingClippingBox.paddingTop() + enclosingClippingBox.paddingBottom()
                )
            )

            var constrainingRect = (enclosingClippingBox as WebCore.RenderObject)
                .localToContainerQuadForSwift(
                    WebCore.FloatQuad(toFloatRect(clipRect)),
                    view()
                )
                .boundingBox()

            let scrollableArea = enclosingClippingLayer.scrollableArea()
            var scrollOffset = WebCore.FloatPoint()
            if let scrollableArea {
                let offset = scrollableArea.scrollOffset()
                scrollOffset = WebCore.FloatPoint(Float(offset.x()), Float(offset.y()))
            }

            var scrollbarOffset: Float = 0
            if let scrollableArea, enclosingClippingBox.hasLayer() && enclosingClippingBox.shouldPlaceVerticalScrollbarOnLeft() {
                scrollbarOffset = Float(scrollableArea.verticalScrollbarWidth(.IgnoreOverlayScrollbarSize, obj.isHorizontalWritingMode()))
            }

            constrainingRect.setLocation(WebCore.FloatPoint(scrollOffset.x() + scrollbarOffset, scrollOffset.y()))
            return constrainingRect
        }

        return toFloatRect(view().frameView().rectForFixedPositionLayout())
    }

    private static func computeStickyOffsetSwift(
        _ data: WebCore.RenderBoxModelObject.StickyConstraintsData,
        _ constrainingRect: WebCore.FloatRect
    ) -> WebCore.LayoutSize {
        let sticky = data.stickyBoxRect
        let cb = data.containingBlockRect
        var dx: Float = 0
        var dy: Float = 0

        if (data.anchorEdges & WebCore.AnchorEdgeRight.rawValue) != 0 {
            let rightLimit = constrainingRect.maxX() - data.rightOffset
            let rightDelta = min(Float(0), rightLimit - sticky.maxX())
            let availableSpace = min(Float(0), cb.x() - sticky.x())
            dx += max(rightDelta, availableSpace)
        }

        if (data.anchorEdges & WebCore.AnchorEdgeLeft.rawValue) != 0 {
            let leftLimit = constrainingRect.x() + data.leftOffset
            let leftDelta = max(Float(0), leftLimit - sticky.x())
            let availableSpace = max(Float(0), cb.maxX() - sticky.maxX())
            dx += min(leftDelta, availableSpace)
        }

        if (data.anchorEdges & WebCore.AnchorEdgeBottom.rawValue) != 0 {
            let bottomLimit = constrainingRect.maxY() - data.bottomOffset
            let bottomDelta = min(Float(0), bottomLimit - sticky.maxY())
            let availableSpace = min(Float(0), cb.y() - sticky.y())
            dy += max(bottomDelta, availableSpace)
        }

        if (data.anchorEdges & WebCore.AnchorEdgeTop.rawValue) != 0 {
            let topLimit = constrainingRect.y() + data.topOffset
            let topDelta = max(Float(0), topLimit - sticky.y())
            let availableSpace = max(Float(0), cb.maxY() - sticky.maxY())
            dy += min(topDelta, availableSpace)
        }

        return WebCore.LayoutSize(WebCore.FloatSize(dx, dy))
    }

    func stickyPositionOffsetSwift() -> WebCore.LayoutSize {
        let constrainingRect = self.constrainingRectForStickyPosition()
        let data = computeStickyPositionConstraintsData(constrainingRect)
        // The sticky offset is physical, so we can just return the delta computed in absolute coords (though it may be wrong with transforms).
        return WebCore.RenderBoxModelObject.computeStickyOffsetSwift(data, constrainingRect)
    }

    /// Computes the current sticky positioning offset.
    @cxx
    @implementation
    public func stickyPositionOffset() -> WebCore.LayoutSize {
        stickyPositionOffsetSwift()
    }

    @inline(__always)
    func offsetForInFlowPositionSwift() -> WebCore.LayoutSize {
        let obj = self as WebCore.RenderObject
        if obj.isRelativelyPositioned() {
            return self.relativePositionOffsetSwift()
        }

        if obj.isStickilyPositioned() {
            return self.stickyPositionOffsetSwift()
        }

        return WebCore.LayoutSize()
    }

    /// Computes the in-flow positioning offset for relative or sticky positioning.
    @cxx
    @implementation
    public func offsetForInFlowPosition() -> WebCore.LayoutSize {
        offsetForInFlowPositionSwift()
    }

    /// Returns the horizontal offset relative to the offset parent.
    @cxx
    @implementation
    public func offsetLeft() -> WebCore.LayoutUnit {
        self.adjustedPositionRelativeToOffsetParent(self.firstFragmentBorderBoxRect().location()).x()
    }

    /// Returns the vertical offset relative to the offset parent.
    @cxx
    @implementation
    public func offsetTop() -> WebCore.LayoutUnit {
        self.adjustedPositionRelativeToOffsetParent(self.firstFragmentBorderBoxRect().location()).y()
    }

    /// Returns whether a fixed background paints in local coordinates.
    @cxx
    @implementation
    public func fixedBackgroundPaintsInLocalCoordinates() -> Bool {
        let obj = self as WebCore.RenderObject
        if !obj.isDocumentElementRenderer() {
            return false
        }

        if view().frameView().paintBehavior().contains(WebCore.PaintBehavior.FlattenCompositingLayers) {
            return false
        }

        guard let rootLayer = view().layer(), rootLayer.isComposited(), let backing = rootLayer.backing() else {
            return false
        }

        return backing.backgroundLayerPaintsFixedRootBackground()
    }

    /// Returns the logical width of the containing block for content layout.
    @cxx
    @implementation
    public func containingBlockLogicalWidthForContent() -> WebCore.LayoutUnit {
        if let containingBlock = (self as WebCore.RenderObject).containingBlockSwift() {
            return containingBlock.contentBoxLogicalWidth()
        }
        return WebCore.LayoutUnit()
    }

    /// Registers an out-of-flow positioned box with this containing block.
    @cxx
    @implementation
    public func addOutOfFlowBox(_ outOfFlowBox: WebCore.RenderBox) {
        let boxObj = outOfFlowBox as WebCore.RenderObject
        assert(boxObj.isOutOfFlowPositioned())
        assert(!isAnonymousBlock())

        outOfFlowBox.clearGridAreaContentSize()

        if boxObj.isRenderFragmentedFlow() {
            return
        }
        // FIXME: Find out if we can do this as part of outOfFlowBox.setChildNeedsLayout(MarkingBehavior::OnlyThis)
        if boxObj.needsLayout() {
            // We should turn this bit on only while in layout.
            assert(outOfFlowChildNeedsLayout() || isInLayout())
            (self as WebCore.RenderObject).setOutOfFlowChildNeedsLayoutSwift(true)
        }
        addOutOfFlowDescendantToMap(outOfFlowBox)
    }

    /// Updates out-of-flow box registrations when containing block status changes on style update.
    @cxx
    @implementation
    public func removeOutOfFlowBoxesIfNeededOnStyleChangeBody(
        _ wasContainingBlockForFixedContent: Bool,
        _ wasContainingBlockForAbsoluteContent: Bool,
        _ isContainingBlockForFixedContent: Bool,
        _ isContainingBlockForAbsoluteContent: Bool
    ) {
        let obj = self as WebCore.RenderObject
        // Only a block keeps a list of out-of-flow boxes, so any other box has its descendants on the nearest non-anonymous block.
        guard let containingBlockForOutOfFlowBoxes = nearestNonAnonymousContainingBlockIncludingSelf() else {
            return
        }

        // FIXME: If an inline becomes a containing block, but that block was already one (or vice-versa),
        // then we don't really need to remove the out-of-flows from it only for them to be re-added
        // to the same spot. We would need to correctly mark for layout instead though.

        if (wasContainingBlockForFixedContent && !isContainingBlockForFixedContent)
            || (wasContainingBlockForAbsoluteContent && !isContainingBlockForAbsoluteContent)
        {
            // We are no longer the containing block for out-of-flow descendants.
            containingBlockForOutOfFlowBoxes.removeOutOfFlowBoxes(nil, .NewContainingBlock)
        }

        if !wasContainingBlockForFixedContent && isContainingBlockForFixedContent {
            // We are a new containing block for all out-of-flow boxes. Find first ancestor that has our fixed positioned boxes and remove them.
            // They will be inserted into our positioned objects list during their static position layout.
            if let containingBlock = WebCore.RenderObject.containingBlockForPositionTypeSwift(.Fixed, obj) {
                containingBlock.removeOutOfFlowBoxes(self, .NewContainingBlock)
            }
        }

        if !wasContainingBlockForAbsoluteContent && isContainingBlockForAbsoluteContent {
            // We are a new containing block for absolute positioning.
            // Remove our absolutely positioned descendants from their current containing block.
            // They will be inserted into our positioned objects list during layout.
            if let containingBlock = WebCore.RenderObject.containingBlockForPositionTypeSwift(.Absolute, obj) {
                containingBlock.removeOutOfFlowBoxes(self, .NewContainingBlock)
            }
        }
    }

    @inline(__always)
    func isPaintOffsetCacheEnabledSwift() -> Bool {
        isPaintOffsetCacheEnabled()
    }

    @inline(__always)
    func layoutStatePaintOffsetSwift() -> WebCore.LayoutSize {
        layoutStatePaintOffset()
    }

    @inline(__always)
    func layerOffsetForInFlowPositionSwift() -> WebCore.LayoutSize {
        layerOffsetForInFlowPosition()
    }

    @inline(__always)
    func translateMultiColumnFlowVisibleRectLocationSwift(
        _ box: WebCore.RenderBox,
        _ rectLocation: inout WebCore.LayoutPoint
    ) -> WebCore.RenderBox? {
        translateMultiColumnFlowVisibleRectLocation(box, &rectLocation)
    }

    @inline(__always)
    func computeVisibleRectsUsingPaintOffsetInlineSwift(
        _ rects: WebCore.RenderObject.RepaintRects
    ) -> WebCore.RenderObject.RepaintRects {
        var adjustedRects = rects

        // We can't trust the bits on RenderObject, because this might be called while re-resolving style.
        if self[.Style].hasInFlowPosition(), layer() != nil {
            adjustedRects.moveSwift(layerOffsetForInFlowPosition())
        }

        adjustedRects.moveSwift(layoutStatePaintOffset())
        if let clipRect = layoutStateClipRect().value {
            adjustedRects.clippedOverflowRect.intersect(clipRect)
        }
        return adjustedRects
    }

    @inline(never)
    func computeVisibleRectsUsingPaintOffsetSwift(
        _ rects: WebCore.RenderObject.RepaintRects
    ) -> WebCore.RenderObject.RepaintRects {
        let obj = self as WebCore.RenderObject
        if obj.isRenderBox(), let box = obj.asRenderBox() {
            var adjustedRects = rects
            if obj.hasLayer(), let boxLayer = layer(), WebCore.renderLayerHasTransform(boxLayer),
                let transform = boxLayer.transformValue().value
            {
                adjustedRects.transform(transform, obj.document().deviceScaleFactor())
            }
            adjustedRects.moveBySwift(box.location())
            return computeVisibleRectsUsingPaintOffsetInlineSwift(adjustedRects)
        }
        return computeVisibleRectsUsingPaintOffsetInlineSwift(rects)
    }

    /// Computes visible repaint rectangles using the cached layout state paint offset.
    @cxx
    @implementation
    public func computeVisibleRectsUsingPaintOffset(
        _ rects: WebCore.RenderObject.RepaintRects
    ) -> WebCore.RenderObject.RepaintRects {
        computeVisibleRectsUsingPaintOffsetInlineSwift(rects)
    }

    /// Converts a child's block-start-relative point to physical coordinates.
    @cxx
    @implementation
    public func blockStartRelativeToPhysicalForChild(
        _ child: borrowing WebCore.RenderBox,
        _ point: WebCore.LayoutPoint
    ) -> WebCore.LayoutPoint {
        let obj = self as WebCore.RenderObject
        if !obj.writingMode().isBlockFlipped() {
            return point
        }

        // An inline box positions the out-of-flow boxes it contains relative to the border box of its first fragment.
        let borderBoxSize = self.blockStartRelativeFirstFragmentBorderBoxRect().size()
        if obj.isHorizontalWritingMode() {
            return WebCore.LayoutPoint(
                point.x(),
                point.y() + borderBoxSize.height() - child.borderBoxHeight() - (WebCore.LayoutUnit(Int32(2)) * child.y())
            )
        }
        return WebCore.LayoutPoint(
            point.x() + borderBoxSize.width() - child.borderBoxWidth() - (WebCore.LayoutUnit(Int32(2)) * child.x()),
            point.y()
        )
    }

    // An inline box is only ever the containing block of out-of-flow boxes, so its geometry here is that of the containing block
    // rectangle it forms (see paddingBoxLogicalWidth() and paddingBoxLogicalHeight()).
    /// Returns the physical padding box width for an inline box.
    @cxx
    @implementation
    public func paddingBoxWidth() -> WebCore.LayoutUnit {
        let obj = self as WebCore.RenderObject
        assert(obj.isInlineBox())
        return obj.isHorizontalWritingMode() ? self.paddingBoxLogicalWidth() : self.paddingBoxLogicalHeight()
    }

    /// Returns the physical padding box height for an inline box.
    @cxx
    @implementation
    public func paddingBoxHeight() -> WebCore.LayoutUnit {
        let obj = self as WebCore.RenderObject
        assert(obj.isInlineBox())
        return obj.isHorizontalWritingMode() ? self.paddingBoxLogicalHeight() : self.paddingBoxLogicalWidth()
    }

    /// Returns the logical content box width for an inline box.
    @cxx
    @implementation
    public func contentBoxLogicalWidth() -> WebCore.LayoutUnit {
        assert((self as WebCore.RenderObject).isInlineBox())
        let result = self.paddingBoxLogicalWidth() - self.paddingStart() - self.paddingEnd()
        return result.rawValue() > 0 ? result : WebCore.LayoutUnit()
    }

    /// Returns the logical content box height for an inline box.
    @cxx
    @implementation
    public func contentBoxLogicalHeight() -> WebCore.LayoutUnit {
        assert((self as WebCore.RenderObject).isInlineBox())
        let result = self.paddingBoxLogicalHeight() - self.paddingBefore() - self.paddingAfter()
        return result.rawValue() > 0 ? result : WebCore.LayoutUnit()
    }

    /// Returns the physical content box width.
    @cxx
    @implementation
    public func contentBoxWidth() -> WebCore.LayoutUnit {
        (self as WebCore.RenderObject).isHorizontalWritingMode() ? self.contentBoxLogicalWidth() : self.contentBoxLogicalHeight()
    }

    /// Returns the physical content box height.
    @cxx
    @implementation
    public func contentBoxHeight() -> WebCore.LayoutUnit {
        (self as WebCore.RenderObject).isHorizontalWritingMode() ? self.contentBoxLogicalHeight() : self.contentBoxLogicalWidth()
    }

    /// Returns the physical content box size.
    @cxx
    @implementation
    public func contentBoxSize() -> WebCore.LayoutSize {
        WebCore.LayoutSize(self.contentBoxWidth(), self.contentBoxHeight())
    }

    /// Returns the available logical height for percentage resolution.
    @cxx
    @implementation
    public func availableLogicalHeight(_ heightType: WebCore.AvailableLogicalHeightType) -> WebCore.LayoutUnit {
        assert((self as WebCore.RenderObject).isInlineBox())
        if heightType == .ExcludeMarginBorderPadding {
            return self.contentBoxLogicalHeight()
        }
        return self.paddingBoxLogicalHeight() + self.borderBefore() + self.borderAfter()
    }

    /// Returns whether this object has a definite logical height.
    @cxx
    @implementation
    public func hasDefiniteLogicalHeight() -> Bool {
        self.availableLogicalHeightForPercentageComputation().value != nil
    }

    /// Returns whether style alone implies a definite logical height for percentage resolution.
    @cxx
    @implementation
    public func hasDefiniteLogicalHeightForPercentageResolutionFromStyle() -> Bool {
        assert((self as WebCore.RenderObject).isInlineBox())
        return true
    }

    /// Computes the offset from the given container renderer.
    @cxx
    @implementation
    public func offsetFromContainerBody(
        _ container: borrowing WebCore.RenderElement,
        _ point: WebCore.LayoutPoint
    ) -> WebCore.LayoutSize {
        let obj = self as WebCore.RenderObject
        let containerObj = (copy container) as WebCore.RenderObject
        assert(WebCore.RenderObject.isSameRenderer(containerObj, obj.containerSwift()) || containerObj.isRenderFragmentContainer())

        var offset = WebCore.LayoutSize()
        if obj.isInFlowPositioned() {
            offset += self.offsetForInFlowPositionSwift()
        }

        if containerObj.isRenderBox(), containerObj.hasNonVisibleOverflow(), let boxContainer = containerObj.asRenderBox() {
            let scrollPos = boxContainer.scrollPositionSwift()
            offset -= WebCore.LayoutSize(WebCore.LayoutUnit(scrollPos.x()), WebCore.LayoutUnit(scrollPos.y()))
        }

        return offset
    }

    @cxx
    @implementation
    public override func rectWithOutlineForRepaint(
        _ repaintContainer: WebCore.RenderLayerModelObject?,
        _ outlineWidth: WebCore.LayoutUnit
    ) -> WebCore.LayoutRect {
        let obj = self as WebCore.RenderObject
        var rect = obj.clippedOverflowRectForRepaintSwift(repaintContainer)
        rect.inflate(outlineWidth)
        if !obj.isInlineBox() {
            return rect
        }

        var child = firstChild()
        while let current = child {
            if let elementChild = current.asRenderElement() {
                rect.unite((elementChild as WebCore.RenderObject).rectWithOutlineForRepaint(repaintContainer, outlineWidth))
            }
            child = current.nextSibling()
        }
        return rect
    }
}
