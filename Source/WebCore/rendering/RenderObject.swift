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

// Copyright (C) 1999 Lars Knoll (knoll@kde.org)
//           (C) 1999 Antti Koivisto (koivisto@kde.org)
//           (C) 2000 Dirk Mueller (mueller@kde.org)
//           (C) 2004 Allan Sandfeld Jensen (kde@carewolf.com)
// Copyright (C) 2004-2024 Apple Inc. All rights reserved.
// Copyright (C) 2009 Google Inc. All rights reserved.
// Copyright (C) 2009 Torch Mobile Inc. All rights reserved. (http://www.torchmobile.com/)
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

@inline(__always)
private func saturatingAddInt32(_ a: Int32, _ b: Int32) -> Int32 {
    let (sum, overflow) = a.addingReportingOverflow(b)
    return overflow ? (a >= 0 ? Int32.max : Int32.min) : sum
}

@inline(__always)
private func saturatingSubInt32(_ a: Int32, _ b: Int32) -> Int32 {
    let (diff, overflow) = a.subtractingReportingOverflow(b)
    return overflow ? (a >= 0 ? Int32.max : Int32.min) : diff
}

extension WebCore.LayoutRect {
    @inline(__always)
    mutating func intersectSwift(_ other: WebCore.LayoutRect) -> Bool {
        let ax = x().rawValue()
        let ay = y().rawValue()
        let bx = other.x().rawValue()
        let by = other.y().rawValue()
        let newX = ax > bx ? ax : bx
        let newY = ay > by ? ay : by
        let aMaxX = saturatingAddInt32(ax, width().rawValue())
        let bMaxX = saturatingAddInt32(bx, other.width().rawValue())
        let aMaxY = saturatingAddInt32(ay, height().rawValue())
        let bMaxY = saturatingAddInt32(by, other.height().rawValue())
        let newMaxX = aMaxX < bMaxX ? aMaxX : bMaxX
        let newMaxY = aMaxY < bMaxY ? aMaxY : bMaxY
        if newX >= newMaxX || newY >= newMaxY {
            self = WebCore.LayoutRect()
            return false
        }
        self = WebCore.LayoutRect(
            WebCore.LayoutUnit.fromRawValue(newX),
            WebCore.LayoutUnit.fromRawValue(newY),
            WebCore.LayoutUnit.fromRawValue(saturatingSubInt32(newMaxX, newX)),
            WebCore.LayoutUnit.fromRawValue(saturatingSubInt32(newMaxY, newY))
        )
        return true
    }

    @inline(__always)
    mutating func edgeInclusiveIntersectSwift(_ other: WebCore.LayoutRect) -> Bool {
        let ax = x().rawValue()
        let ay = y().rawValue()
        let bx = other.x().rawValue()
        let by = other.y().rawValue()
        let newX = ax > bx ? ax : bx
        let newY = ay > by ? ay : by
        let aMaxX = saturatingAddInt32(ax, width().rawValue())
        let bMaxX = saturatingAddInt32(bx, other.width().rawValue())
        let aMaxY = saturatingAddInt32(ay, height().rawValue())
        let bMaxY = saturatingAddInt32(by, other.height().rawValue())
        let newMaxX = aMaxX < bMaxX ? aMaxX : bMaxX
        let newMaxY = aMaxY < bMaxY ? aMaxY : bMaxY
        if newX > newMaxX || newY > newMaxY {
            self = WebCore.LayoutRect()
            return false
        }
        self = WebCore.LayoutRect(
            WebCore.LayoutUnit.fromRawValue(newX),
            WebCore.LayoutUnit.fromRawValue(newY),
            WebCore.LayoutUnit.fromRawValue(saturatingSubInt32(newMaxX, newX)),
            WebCore.LayoutUnit.fromRawValue(saturatingSubInt32(newMaxY, newY))
        )
        return true
    }
}

extension WebCore.RenderObject.RepaintRects {
    @inline(__always)
    mutating func intersectSwift(_ clipRect: WebCore.LayoutRect) -> Bool {
        clippedOverflowRect.intersectSwift(clipRect)
    }

    @inline(__always)
    mutating func edgeInclusiveIntersectSwift(_ clipRect: WebCore.LayoutRect) -> Bool {
        clippedOverflowRect.edgeInclusiveIntersectSwift(clipRect)
    }

    @inline(__always)
    mutating func moveSwift(_ size: WebCore.LayoutSize) {
        if size.isZero() {
            return
        }
        clippedOverflowRect.move(size)
        if var outline = outlineBoundsRect.value {
            outline.move(size)
            outlineBoundsRect = .init(outline)
        }
    }

    @inline(__always)
    mutating func moveBySwift(_ offset: WebCore.LayoutPoint) {
        if offset.x().rawValue() == 0 && offset.y().rawValue() == 0 {
            return
        }
        clippedOverflowRect.moveBy(offset)
        if var outline = outlineBoundsRect.value {
            outline.moveBy(offset)
            outlineBoundsRect = .init(outline)
        }
    }
}

extension WebCore.RenderObject {
    private static func isLayoutBoundary(_ renderer: WebCore.RenderElement) -> Bool {
        // FIXME: In future it may be possible to broaden these conditions in order to improve performance.
        let renderObject = renderer as WebCore.RenderObject
        if renderObject.isRenderView() {
            return true
        }

        if renderObject.isRenderTextControl(), let box = renderObject.asRenderBox() {
            if !box.isFlexItem() && !box.isGridItem() && !renderObject.isFieldSizingContent() {
                // Flexing type of layout systems may compute different size than what input's preferred width is which won't happen unless they run their layout as well.
                return true
            }
        }

        if renderer.shouldApplyLayoutContainment() && renderer.shouldApplySizeContainment() {
            return true
        }

        if renderObject.isRenderOrLegacyRenderSVGRoot() {
            return true
        }

        if !renderObject.hasNonVisibleOverflow() {
            // While createsNewFormattingContext (a few lines below) covers this case, overflow visible is a super common value so we should be able
            // to bail out here fast.
            return false
        }

        if renderObject.hasAutoOrPercentHeightOrAutoWidthForLayoutBoundary() {
            return false
        }

        if renderObject.document().settings().layerBasedSVGEngineEnabled() && renderObject.isSVGLayerAwareRenderer() {
            return false
        }

        // Table parts can't be relayout roots since the table is responsible for layouting all the parts.
        if renderObject.isTablePart() {
            return false
        }

        if !renderObject.createsNewFormattingContextForLayoutBoundary() {
            return false
        }

        return true
    }
    /// C++ `RenderObject::isDescendantOf` implementation.
    @cxx
    @implementation
    public func isDescendantOf(_ ancestor: WebCore.RenderObject?) -> Bool {
        var renderer: WebCore.RenderObject? = self
        while let current = renderer {
            if WebCore.RenderObject.isSameRenderer(current, ancestor) {
                return true
            }
            renderer = current.parent()
        }
        return false
    }

    /// C++ `RenderObject::setFragmentedFlowStateIncludingDescendants` implementation.
    @cxx
    @implementation
    public func setFragmentedFlowStateIncludingDescendants(
        _ state: WebCore.RenderObject.FragmentedFlowState,
        _ skipDescendentFragmentedFlow: WebCore.RenderObject.SkipDescendentFragmentedFlow
    ) {
        setFragmentedFlowState(state)

        guard let renderElement = asRenderElement() else {
            return
        }

        var child = renderElement.firstChild()
        while let current = child {
            let next = current.nextSibling()
            // If the child is a fragmentation context it already updated the descendants flag accordingly.
            if current.isRenderFragmentedFlow() && skipDescendentFragmentedFlow == .Yes {
                child = next
                continue
            }
            if current.isOutOfFlowPositioned() {
                // Fragmented status propagation stops at out-of-flow boundary.
                let isInsideMulticolumnFlow: Bool
                if let containingBlock = current.containingBlockSwift() {
                    isInsideMulticolumnFlow = (containingBlock as WebCore.RenderObject).fragmentedFlowState() == .InsideFlow
                } else {
                    assertionFailure()
                    isInsideMulticolumnFlow = false
                }
                if !isInsideMulticolumnFlow {
                    child = next
                    continue
                }
            }
            assert(skipDescendentFragmentedFlow == .No || state != current.fragmentedFlowState())
            current.setFragmentedFlowStateIncludingDescendants(state, skipDescendentFragmentedFlow)
            child = next
        }
    }

    /// C++ `RenderObject::computedFragmentedFlowState` implementation.
    @cxx
    @implementation
    public static func computedFragmentedFlowState(
        _ renderer: borrowing WebCore.RenderObject
    ) -> WebCore.RenderObject.FragmentedFlowState {
        guard let parent = renderer.parent() else {
            return renderer.fragmentedFlowState()
        }

        if renderer.isRenderMultiColumnFlow() {
            // Multicolumn flows do not inherit the flow state.
            return .InsideFlow
        }

        let inheritedFlowState: WebCore.RenderObject.FragmentedFlowState
        if renderer.isRenderText() {
            inheritedFlowState = (parent as WebCore.RenderObject).fragmentedFlowState()
        } else if renderer.isRenderSVGBlock() || renderer.isRenderSVGInline() || renderer.isLegacyRenderSVGModelObject() {
            // containingBlock() skips svg boundary (SVG root is a RenderReplaced).
            if let svgRoot = renderer.findSVGTreeRootObjectForFragmentedFlow() {
                inheritedFlowState = svgRoot.fragmentedFlowState()
            } else {
                inheritedFlowState = .NotInsideFlow
            }
        } else if let container = renderer.containerSwift() {
            inheritedFlowState = (container as WebCore.RenderObject).fragmentedFlowState()
        } else {
            // Splitting lines, so just keep the current state.
            inheritedFlowState = renderer.fragmentedFlowState()
        }
        return inheritedFlowState
    }

    /// C++ `RenderObject::initializeFragmentedFlowStateOnInsertion` implementation.
    @cxx
    @implementation
    public func initializeFragmentedFlowStateOnInsertion() {
        assert(parent() != nil)

        // A RenderFragmentedFlow is always considered to be inside itself, so it never has to change its state in response to parent changes.
        if isRenderFragmentedFlow() {
            return
        }

        let computedState = WebCore.RenderObject.computedFragmentedFlowState(self)
        if fragmentedFlowState() == computedState {
            return
        }

        setFragmentedFlowStateIncludingDescendants(computedState, .No)
    }

    /// C++ `RenderObject::resetFragmentedFlowStateOnRemoval` implementation.
    @cxx
    @implementation
    public func resetFragmentedFlowStateOnRemoval() {
        assert(!renderTreeBeingDestroyed())

        if fragmentedFlowState() == .NotInsideFlow {
            return
        }

        if let renderElement = asRenderElement() {
            renderElement.removeFromRenderFragmentedFlow()
            return
        }

        // A RenderFragmentedFlow is always considered to be inside itself, so it never has to change its state in response to parent changes.
        if isRenderFragmentedFlow() {
            return
        }

        setFragmentedFlowStateIncludingDescendants(.NotInsideFlow, .Yes)
    }

    func enclosingLayerModelObjectSwift() -> WebCore.RenderLayerModelObject? {
        var current: WebCore.RenderObject? = self
        while let renderer = current {
            if renderer.hasLayer(), let layerModel = renderer.asRenderLayerModelObject() {
                return layerModel
            }
            current = renderer.parent()
        }
        return nil
    }

    @inline(__always)
    func enclosingLayerSwift() -> WebCore.RenderLayer? {
        enclosingLayerModelObjectSwift()?.layer()
    }

    func enclosingBoxModelObjectSwift() -> WebCore.RenderBoxModelObject {
        var current: WebCore.RenderObject? = self
        while let renderer = current {
            if renderer.isRenderBoxModelObject(), let boxModel = renderer.asRenderBoxModelObject() {
                return boxModel
            }
            current = renderer.parent()
        }
        preconditionFailure("RenderObject has no enclosing RenderBoxModelObject")
    }

    /// C++ `RenderObject::markContainingBlocksForLayoutImpl` implementation.
    @cxx
    @implementation
    public func markContainingBlocksForLayoutImpl(_ layoutRoot: WebCore.RenderElement?) -> WebCore.RenderObject.RendererSlot {
        assert(!isSetNeedsLayoutForbidden())
        if isRenderView() {
            return WebCore.RenderObject.RendererSlot(asRenderElement())
        }

        var ancestor = containerSwift()

        var simplifiedNormalFlowLayout = needsSimplifiedNormalFlowLayout() && !selfNeedsLayout() && !normalChildNeedsLayout()
        var hasOutOfFlowPosition = isOutOfFlowPositioned()

        while let currentAncestor = ancestor {
            let ancestorObj = currentAncestor as WebCore.RenderObject
            // FIXME: Remove this once we remove the special cases for counters, quotes and mathml calling setNeedsLayout during preferred width computation.
            let previousForbidden = ancestorObj.exchangeSetNeedsLayoutForbidden(isSetNeedsLayoutForbidden())
            defer {
                _ = ancestorObj.exchangeSetNeedsLayoutForbidden(previousForbidden)
            }

            // Don't mark the outermost object of an unrooted subtree. That object will be
            // marked when the subtree is added to the document.
            var containerObj = ancestorObj.containerSwift()
            if containerObj == nil && !ancestorObj.isRenderView() {
                // Internal render tree shuffle.
                return WebCore.RenderObject.RendererSlot()
            }

            if simplifiedNormalFlowLayout && currentAncestor.overflowChangesMayAffectLayout() {
                simplifiedNormalFlowLayout = false
            }

            var activeAncestor: WebCore.RenderElement = currentAncestor
            if hasOutOfFlowPosition {
                let willSkipRelativelyPositionedInlines = !ancestorObj.isRenderBlock() || currentAncestor.isAnonymousBlock()
                // Skip relatively positioned inlines and anonymous blocks to get to the enclosing RenderBlock.
                var walker: WebCore.RenderElement? = currentAncestor
                while let w = walker {
                    let wObj = w as WebCore.RenderObject
                    if wObj.isRenderBlock() && !w.isAnonymousBlock() {
                        break
                    }
                    walker = wObj.containerSwift()
                }
                guard let resolved = walker else {
                    return WebCore.RenderObject.RendererSlot()
                }
                let resolvedObj = resolved as WebCore.RenderObject
                if resolvedObj.outOfFlowChildNeedsLayout() {
                    return WebCore.RenderObject.RendererSlot()
                }
                if willSkipRelativelyPositionedInlines {
                    containerObj = resolvedObj.containerSwift()
                }
                resolvedObj.setOutOfFlowChildNeedsLayoutBit(true)
                simplifiedNormalFlowLayout = true
                activeAncestor = resolved
            } else if simplifiedNormalFlowLayout {
                if ancestorObj.needsSimplifiedNormalFlowLayout() {
                    return WebCore.RenderObject.RendererSlot()
                }
                ancestorObj.setNeedsSimplifiedNormalFlowLayoutBit(true)
            } else {
                if ancestorObj.normalChildNeedsLayout() {
                    return WebCore.RenderObject.RendererSlot()
                }
                ancestorObj.setNormalChildNeedsLayoutBit(true)
            }
            let activeAncestorObj = activeAncestor as WebCore.RenderObject
            assert(!activeAncestorObj.isSetNeedsLayoutForbidden())

            if let layoutRoot {
                // Having a valid layout root also mean we should not stop at layout boundaries.
                if WebCore.RenderObject.isSameRenderer(activeAncestorObj, layoutRoot) {
                    return WebCore.RenderObject.RendererSlot(layoutRoot)
                }
            } else if WebCore.RenderObject.isLayoutBoundary(activeAncestor) {
                return WebCore.RenderObject.RendererSlot(activeAncestor)
            }

            if let container = containerObj, (container as WebCore.RenderObject).isExtrinsicallySizedGrid() {
                simplifiedNormalFlowLayout = true
            }

            hasOutOfFlowPosition = activeAncestorObj.isOutOfFlowPositioned()
            ancestor = containerObj
        }
        return WebCore.RenderObject.RendererSlot()
    }

    /// C++ `RenderObject::invalidateContentLogicalWidths` implementation.
    @cxx
    @implementation
    public func invalidateContentLogicalWidths(
        _ markParents: WebCore.MarkingBehavior,
        _ ancestorUpdateBoundary: WebCore.RenderBoxModelObject?
    ) {
        assert(ancestorUpdateBoundary == nil || markParents == .ContainingBlockChain)

        if hasInvalidContentLogicalWidths() && !contentLogicalWidthsInvalidationIsMarkOnlyThis() {
            // Both this and our ancestor chain are already marked dirty.
            return
        }

        setStateFlagForSwift(.ContentLogicalWidthsInvalidated, true)
        if isOutOfFlowPositioned() {
            // A positioned object has no effect on the min/max width of its containing block ever. No need to mark ancestor chain.
            return
        }

        if markParents == .OnlyThis {
            setRareDataBooleanFlag(0, true)
            return
        }

        invalidateContainerContentLogicalWidths(ancestorUpdateBoundary)
        if hasRareData() {
            setRareDataBooleanFlag(0, false)
        }
    }

    /// C++ `RenderObject::invalidateContainerContentLogicalWidths` implementation.
    @cxx
    @implementation
    public func invalidateContainerContentLogicalWidths(_ ancestorUpdateBoundary: WebCore.RenderBoxModelObject?) {
        // In order to avoid pathological behavior when inlines are deeply nested, we do include them
        // in the chain that we mark dirty (even though they're kind of irrelevant).
        var ancestor: WebCore.RenderElement? = isRenderTableCell() ? containingBlockSwift() : containerSwift()
        while let current = ancestor {
            let currentObj = current as WebCore.RenderObject
            if WebCore.RenderObject.isSameRenderer(currentObj, ancestorUpdateBoundary) {
                break
            }
            if currentObj.hasInvalidContentLogicalWidths() && !currentObj.contentLogicalWidthsInvalidationIsMarkOnlyThis() {
                break
            }
            // Don't invalidate the outermost object of an unrooted subtree. That object will be
            // invalidated when the subtree is added to the document.
            let nextContainer: WebCore.RenderElement? =
                currentObj.isRenderTableCell()
                ? currentObj.containingBlockSwift()
                : currentObj.containerSwift()
            if nextContainer == nil && !currentObj.isRenderView() {
                break
            }

            currentObj.setStateFlagForSwift(.ContentLogicalWidthsInvalidated, true)
            if currentObj[.Style].hasOutOfFlowPosition() {
                // A positioned object has no effect on the min/max width of its containing block ever.
                // We can optimize this case and not go up any further.
                break
            }
            ancestor = nextContainer
        }
    }

    /// C++ `RenderObject::setLayerNeedsFullRepaint` implementation.
    @cxx
    @implementation
    public func setLayerNeedsFullRepaint() {
        assert(hasLayer())
        asRenderLayerModelObject()?.layer()?.setRepaintStatus(.NeedsFullRepaint)
    }

    /// C++ `RenderObject::setLayerNeedsFullRepaintForOutOfFlowMovementLayout` implementation.
    @cxx
    @implementation
    public func setLayerNeedsFullRepaintForOutOfFlowMovementLayout() {
        assert(hasLayer())
        asRenderLayerModelObject()?.layer()?.setRepaintStatus(.NeedsFullRepaintForOutOfFlowMovementLayout)
    }

    static func containingBlockForPositionTypeSwift(
        _ positionType: WebCore.PositionType,
        _ renderer: borrowing WebCore.RenderObject
    ) -> WebCore.RenderBlock? {
        if positionType == .Static || positionType == .Relative || positionType == .Sticky {
            var ancestor = renderer.parent()
            while let current = ancestor {
                let currentObj = current as WebCore.RenderObject
                if !((currentObj.isInline() && !currentObj.isBlockLevelReplacedOrAtomicInline()) || !currentObj.isRenderBlock()) {
                    return currentObj.asRenderBlock()
                }
                ancestor = currentObj.parent()
            }
            return nil
        }

        // The containing block of an out-of-flow box is established by its nearest ancestor that can contain it, which maps to its nearest
        // non-anonymous block (e.g. a relatively positioned inline box forwards its absolutely positioned descendants to its nearest non-anonymous
        // containing block).
        func containingBlockForOutOfFlowBox(_ ancestor: WebCore.RenderElement?) -> WebCore.RenderBlock? {
            var current = ancestor
            while let elem = current {
                let obj = elem as WebCore.RenderObject
                if obj.isRenderBlock() && !elem.isAnonymousBlock() {
                    return obj.asRenderBlock()
                }
                current = obj.containingBlockSwift()
            }
            return nil
        }

        if positionType == .Absolute {
            var ancestor = renderer.parent()
            while let current = ancestor, !current.canContainAbsolutelyPositionedObjectsForSwift() {
                ancestor = (current as WebCore.RenderObject).parent()
            }
            return containingBlockForOutOfFlowBox(ancestor)
        }

        if positionType == .Fixed {
            var ancestor = renderer.parent()
            while let current = ancestor, !current.canContainFixedPositionObjectsForSwift() {
                if current.isInTopLayerOrBackdropForSwift() {
                    return (renderer.view() as WebCore.RenderObject).asRenderBlock()
                }
                ancestor = (current as WebCore.RenderObject).parent()
            }
            return containingBlockForOutOfFlowBox(ancestor)
        }

        assertionFailure()
        return nil
    }

    func containingBlockSwift() -> WebCore.RenderBlock? {
        // FIXME: See https://bugs.webkit.org/show_bug.cgi?id=270977 for RenderLineBreak special treatment.
        if isRenderText() || isRenderLineBreak() {
            return WebCore.RenderObject.containingBlockForPositionTypeSwift(.Static, self)
        }

        func containingBlockForRenderer(_ renderer: WebCore.RenderElement) -> WebCore.RenderBlock? {
            let rendererObj = renderer as WebCore.RenderObject
            if renderer.isInTopLayerOrBackdropForSwift() {
                return (rendererObj.view() as WebCore.RenderObject).asRenderBlock()
            }
            return WebCore.RenderObject.containingBlockForPositionTypeSwift(rendererObj[.Style].position(), rendererObj)
        }

        if isRenderScrollbarPart() && parent() == nil {
            if let scrollbarPart = rendererOwningScrollbarForContainingBlock(), let element = scrollbarPart.asRenderElement() {
                return containingBlockForRenderer(element)
            }
            return nil
        }
        guard let element = asRenderElement() else {
            return nil
        }
        return containingBlockForRenderer(element)
    }

    /// C++ `RenderObject::containingBlockForPositionTypeImpl` implementation.
    @cxx
    @implementation
    public static func containingBlockForPositionTypeImpl(
        _ positionType: WebCore.PositionType,
        _ renderer: borrowing WebCore.RenderObject
    ) -> WebCore.RenderObject.RendererSlot {
        WebCore.RenderObject.RendererSlot(containingBlockForPositionTypeSwift(positionType, renderer))
    }

    /// C++ `RenderObject::containingBlockImpl` implementation.
    @cxx
    @implementation
    public func containingBlockImpl() -> WebCore.RenderObject.RendererSlot {
        WebCore.RenderObject.RendererSlot(containingBlockSwift())
    }

    // MARK: - Repaint & Visible Rects

    /// C++ `RenderObject::addAbsoluteRectForLayerBody` implementation.
    @cxx
    @implementation
    public func addAbsoluteRectForLayerBody(
        _ result: WebCore.LayoutRect,
        _ respectTransforms: WebCore.RenderObject.RespectTransforms
    ) -> WebCore.LayoutRect {
        var accumulated = result
        if hasLayer() {
            let bounds = absoluteBoundingBoxRectForSwift(respectTransforms == .Yes)
            accumulated.unite(WebCore.LayoutRect(bounds))
        }

        guard let renderElement = asRenderElement() else {
            return accumulated
        }

        var child = renderElement.firstChild()
        while let current = child {
            accumulated = current.addAbsoluteRectForLayerBody(accumulated, respectTransforms)
            child = current.nextSibling()
        }
        return accumulated
    }

    /// C++ `RenderObject::subtreePaintRootRectBody` implementation.
    @cxx
    @implementation
    public func subtreePaintRootRectBody(
        _ topLevelRect: WebCore.LayoutRect,
        _ respectTransforms: WebCore.RenderObject.RespectTransforms
    ) -> WebCore.LayoutRect {
        var result = topLevelRect
        if let renderElement = asRenderElement() {
            var child = renderElement.firstChild()
            while let current = child {
                result = current.addAbsoluteRectForLayerBody(result, respectTransforms)
                child = current.nextSibling()
            }
        }
        return result
    }

    private func containerForRepaintSwift() -> (
        fullRepaintIsScheduled: Bool,
        renderer: WebCore.RenderLayerModelObject?,
        usesCompositing: Bool,
        renderView: WebCore.RenderView
    ) {
        var repaintContainer: WebCore.RenderLayerModelObject? = nil
        var fullRepaintAlreadyScheduled = false

        let renderView = view()
        let usesCompositing = renderView.usesCompositingSwift()
        let hasRenderersWithPixelMovingFilter = renderView.hasRenderersWithPixelMovingFilter()
        if usesCompositing || hasRenderersWithPixelMovingFilter {
            if let enclosingLayer = enclosingLayerSwift() {
                if usesCompositing {
                    var scheduled = false
                    if let compRenderer = enclosingCompositingLayerForRepaintRenderer(enclosingLayer, &scheduled) {
                        repaintContainer = compRenderer
                        fullRepaintAlreadyScheduled = scheduled
                    }
                }
                if hasRenderersWithPixelMovingFilter {
                    if let pixelMovingFilterLayer = enclosingLayer.enclosingPixelMovingFilterLayer() {
                        fullRepaintAlreadyScheduled = enclosingLayer.scheduledFullRepaintCoversContentPaintedBy(enclosingLayer)
                        return (fullRepaintAlreadyScheduled, pixelMovingFilterLayer.renderer(), usesCompositing, renderView)
                    }
                }
            }
        }

        // If we have a flow thread, then we need to do individual repaints within the RenderFragmentContainers instead.
        // Return the flow thread as a repaint container in order to create a chokepoint that allows us to change
        // repainting to do individual region repaints.
        if let parentRenderFragmentedFlow = enclosingFragmentedFlowAsLayerModelObject() {
            // If we have already found a repaint container then we will repaint into that container only if it is part of the same
            // flow thread. Otherwise we will need to catch the repaint call and send it to the flow thread.
            let repaintContainerFragmentedFlow = (repaintContainer as WebCore.RenderObject?)?.enclosingFragmentedFlowAsLayerModelObject()
            if repaintContainerFragmentedFlow == nil
                || !WebCore.RenderObject.isSameRenderer(repaintContainerFragmentedFlow, parentRenderFragmentedFlow)
            {
                repaintContainer = parentRenderFragmentedFlow
            }
        }
        return (fullRepaintAlreadyScheduled, repaintContainer, usesCompositing, renderView)
    }

    /// C++ `RenderObject::containerForRepaintImpl` implementation.
    @cxx
    @implementation
    public func containerForRepaintImpl() -> WebCore.RenderObject.RendererSlot {
        let status = containerForRepaintSwift()
        return WebCore.RenderObject.RendererSlot(status.renderer, status.fullRepaintIsScheduled)
    }

    /// C++ `RenderObject::propagateRepaintToParentWithOutlineAutoIfNeeded` implementation.
    @cxx
    @implementation
    public func propagateRepaintToParentWithOutlineAutoIfNeeded(
        _ repaintContainer: borrowing WebCore.RenderLayerModelObject,
        _ repaintRect: WebCore.LayoutRect
    ) {
        if !hasOutlineAutoAncestor() {
            return
        }

        let repaintContainerRef = copy repaintContainer
        // FIXME: We should really propagate only when the child renderer sticks out.
        var repaintRectNeedsConverting = false
        // Issue repaint on the renderer with outline: auto.
        var renderer: WebCore.RenderObject? = self
        while var current = renderer {
            let originalRenderer = current
            if let placeholder = current.columnSpannerPlaceholderForPreviousMultiColumnSet() {
                current = placeholder
            }

            let rendererHasOutlineAutoAncestor = current.hasOutlineAutoAncestor() || originalRenderer.hasOutlineAutoAncestor()
            assert(rendererHasOutlineAutoAncestor || originalRenderer.isOutlineStyleAuto())
            if WebCore.RenderObject.isSameRenderer(originalRenderer, repaintContainerRef) && rendererHasOutlineAutoAncestor {
                repaintRectNeedsConverting = true
            }
            if rendererHasOutlineAutoAncestor {
                renderer = current.parent()
                continue
            }
            // Issue repaint on the correct repaint container.
            var adjustedRepaintRect = repaintRect
            adjustedRepaintRect.inflate(WebCore.LayoutUnit(Double(originalRenderer.usedStyleOutlineSize())))
            if !repaintRectNeedsConverting {
                (repaintContainerRef as WebCore.RenderObject)
                    .repaintRectangleSwift(
                        adjustedRepaintRect,
                        .Yes,
                        .No,
                        WebCore.RenderObject.OptionalLayoutBoxExtent()
                    )
            } else if let rendererWithOutline = originalRenderer.asRenderLayerModelObject() {
                let quad = (repaintContainerRef as WebCore.RenderObject)
                    .localToContainerQuadForSwift(
                        WebCore.FloatQuad(toFloatRect(adjustedRepaintRect)),
                        rendererWithOutline
                    )
                adjustedRepaintRect = WebCore.LayoutRect(quad.boundingBox())
                (rendererWithOutline as WebCore.RenderObject)
                    .repaintRectangleSwift(
                        adjustedRepaintRect,
                        .Yes,
                        .No,
                        WebCore.RenderObject.OptionalLayoutBoxExtent()
                    )
            }
            return
        }
        assertionFailure()
    }

    @inline(__always)
    private func repaintUsingContainerSwift(
        _ repaintContainerArg: borrowing WebCore.RenderLayerModelObject?,
        _ r: WebCore.LayoutRect,
        _ clipRepaintToLayer: WebCore.RenderObject.ClipRepaintToLayer,
        _ rectIsPartial: WebCore.RenderObject.RepaintRectIsPartial,
        usesCompositing: Bool? = nil
    ) {
        if r.isEmpty() {
            return
        }

        let repaintContainer: WebCore.RenderLayerModelObject = (copy repaintContainerArg) ?? view()

        requestCanvasPaintEventIfNeededOn(repaintContainer)

        if repaintContainer.isRenderFragmentedFlow() {
            repaintRectangleInFragmentsIfFragmentedFlow(repaintContainer, r)
            return
        }

        propagateRepaintToParentWithOutlineAutoIfNeeded(repaintContainer, r)

        if repaintContainer.hasFilter(), let layer = repaintContainer.layer(), layer.requiresFullLayerImageForFilters() {
            // The full repaint rect of a RenderBox is its visual overflow, which already includes the filter outsets.
            var useFilterOutsets = WebCore.RenderLayer.UseFilterOutsets.Add
            if rectIsPartial == .No && WebCore.RenderObject.isSameRenderer(repaintContainer, self) && isRenderBox() {
                useFilterOutsets = .AlreadyIncluded
            }
            layer.setFilterBackendNeedsRepaintingInRect(r, useFilterOutsets)
            return
        }

        if repaintContainer.isRenderView() {
            let renderView = view()
            assert(WebCore.RenderObject.isSameRenderer(repaintContainer, renderView))
            let viewHasCompositedLayer = renderView.isComposited()
            let paintsIntoWindow = renderView.layer()?.backing()?.paintsIntoWindow() ?? false
            if !viewHasCompositedLayer || paintsIntoWindow {
                var rect = r
                if viewHasCompositedLayer, let layer = renderView.layer(), WebCore.renderLayerHasTransform(layer),
                    let transform = layer.transformValue().value
                {
                    rect = WebCore.LayoutRect(transform.mapRect(WebCore.snapRectToDevicePixels(rect, document().deviceScaleFactor())))
                }
                renderView.repaintViewRectangle(rect)
                return
            }
        }

        if usesCompositing ?? view().usesCompositingSwift() {
            assert(repaintContainer.isComposited())
            if let layer = repaintContainer.layer() {
                layer.setBackingNeedsRepaintInRect(
                    r,
                    clipRepaintToLayer == .Yes ? .Clip : .DoNotClip
                )
            }
        }
    }

    /// C++ `RenderObject::repaintUsingContainerBody` implementation.
    @cxx
    @implementation
    public func repaintUsingContainerBody(
        _ repaintContainerArg: WebCore.RenderLayerModelObject?,
        _ r: WebCore.LayoutRect,
        _ clipRepaintToLayer: WebCore.RenderObject.ClipRepaintToLayer,
        _ rectIsPartial: WebCore.RenderObject.RepaintRectIsPartial
    ) {
        repaintUsingContainerSwift(repaintContainerArg, r, clipRepaintToLayer, rectIsPartial)
    }

    @inline(never)
    private func fullRepaintIsScheduledWalk() -> Bool {
        var ancestorLayer = enclosingLayerSwift()
        var paintingLayer: WebCore.RenderLayer? = nil
        while let current = ancestorLayer {
            if paintingLayer == nil && current.isSelfPaintingLayer() {
                paintingLayer = current
            }
            if let paintingLayer, current.scheduledFullRepaintCoversContentPaintedBy(paintingLayer) {
                return true
            }
            ancestorLayer = current.paintOrderParent()
        }
        return false
    }

    private static var repaintContextOptions: UInt8 {
        WebCore.VisibleRectContext.Option.ApplyContainerClip.rawValue
            | WebCore.VisibleRectContext.Option.ApplyCompositedContainerScrolls.rawValue
    }

    @inline(__always)
    func layoutDeltaSwift() -> WebCore.LayoutSize {
        layoutDelta()
    }

    @inline(__always)
    func setOutOfFlowChildNeedsLayoutSwift(_ value: Bool) {
        setStateFlagForSwift(.OutOfFlowChildNeedsLayout, value)
    }

    @inline(__always)
    func localRectsForRepaintSwift(_ repaintOutlineBounds: WebCore.RepaintOutlineBounds) -> WebCore.RenderObject.RepaintRects {
        if isRenderBox(), !isRenderReplaced(), !isRenderTableCell(), let box = asRenderBox() {
            return box.localRectsForRepaintBoxSwift(repaintOutlineBounds)
        }
        return callLocalRectsForRepaint(repaintOutlineBounds)
    }

    @inline(__always)
    func computeRectForRepaintSwift(
        _ rect: WebCore.LayoutRect,
        _ repaintContainer: borrowing WebCore.RenderLayerModelObject?
    ) -> WebCore.LayoutRect {
        let result = computeVisibleRectsInContainerBody(
            WebCore.RenderObject.RepaintRects(rect, .init()),
            repaintContainer,
            WebCore.RenderObject.repaintContextOptions,
            false,
            WebCore.VisibleRectState()
        )
        precondition(result.hasValue)
        return result.value.clippedOverflowRect
    }

    @inline(__always)
    func clippedOverflowRectForRepaintSwift(
        _ repaintContainer: borrowing WebCore.RenderLayerModelObject?
    ) -> WebCore.LayoutRect {
        let repaintRects = localRectsForRepaintSwift(.No)
        if repaintRects.clippedOverflowRect.isEmpty() {
            return WebCore.LayoutRect()
        }
        let result = computeVisibleRectsInContainerBody(
            repaintRects,
            repaintContainer,
            WebCore.RenderObject.repaintContextOptions,
            false,
            WebCore.VisibleRectState()
        )
        precondition(result.hasValue)
        return result.value.clippedOverflowRect
    }

    private func issueRepaintSwift(
        _ partialRepaintRect: WebCore.RenderObject.OptionalLayoutRect,
        _ clipRepaintToLayer: WebCore.RenderObject.ClipRepaintToLayer,
        _ forceRepaint: WebCore.RenderObject.ForceRepaint,
        _ additionalRepaintOutsets: WebCore.RenderObject.OptionalLayoutBoxExtent
    ) {
        let status = containerForRepaintSwift()
        var repaintContainerRenderer = status.renderer
        var fullRepaintScheduled = status.fullRepaintIsScheduled
        if repaintContainerRenderer == nil {
            if status.usesCompositing || document().ownerElement() != nil {
                fullRepaintScheduled = fullRepaintIsScheduledWalk()
            } else {
                fullRepaintScheduled = false
            }
            repaintContainerRenderer = status.renderView
        }

        if fullRepaintScheduled && forceRepaint == .No {
            requestCanvasPaintEventIfNeededOn(repaintContainerRenderer)
            return
        }

        var repaintRect: WebCore.LayoutRect
        if partialRepaintRect.hasValue {
            repaintRect = computeRectForRepaintSwift(partialRepaintRect.value, repaintContainerRenderer)
            if additionalRepaintOutsets.hasValue {
                repaintRect.expand(additionalRepaintOutsets.value)
            }
        } else {
            repaintRect = clippedOverflowRectForRepaintSwift(repaintContainerRenderer)
        }

        repaintUsingContainerSwift(
            repaintContainerRenderer,
            repaintRect,
            clipRepaintToLayer,
            partialRepaintRect.hasValue ? .Yes : .No,
            usesCompositing: status.usesCompositing
        )
    }

    /// C++ `RenderObject::issueRepaintBody` implementation.
    @cxx
    @implementation
    public func issueRepaintBody(
        _ partialRepaintRect: WebCore.RenderObject.OptionalLayoutRect,
        _ clipRepaintToLayer: WebCore.RenderObject.ClipRepaintToLayer,
        _ forceRepaint: WebCore.RenderObject.ForceRepaint,
        _ additionalRepaintOutsets: WebCore.RenderObject.OptionalLayoutBoxExtent
    ) {
        issueRepaintSwift(partialRepaintRect, clipRepaintToLayer, forceRepaint, additionalRepaintOutsets)
    }

    /// C++ `RenderObject::repaint` implementation.
    @cxx
    @implementation
    public func repaint(_ forceRepaint: WebCore.RenderObject.ForceRepaint) {
        if repaintsBlocked() {
            return
        }

        assert(isDescendantOf(view()) || isRenderScrollbarPart() || isRenderReplica())

        if view().printing() {
            return
        }
        issueRepaintSwift(
            WebCore.RenderObject.OptionalLayoutRect(),
            .No,
            forceRepaint,
            WebCore.RenderObject.OptionalLayoutBoxExtent()
        )
    }

    private func repaintRectangleSwift(
        _ repaintRect: WebCore.LayoutRect,
        _ shouldClipToLayer: WebCore.RenderObject.ClipRepaintToLayer,
        _ forceRepaint: WebCore.RenderObject.ForceRepaint,
        _ additionalRepaintOutsets: WebCore.RenderObject.OptionalLayoutBoxExtent
    ) {
        assert(isDescendantOf(view()) || isRenderScrollbarPart() || isRenderReplica())

        if view().printing() {
            return
        }
        // FIXME: layoutDelta needs to be applied in parts before/after transforms and
        // repaint containers. https://bugs.webkit.org/show_bug.cgi?id=23308
        var dirtyRect = repaintRect
        dirtyRect.move(layoutDelta())
        issueRepaintSwift(
            WebCore.RenderObject.OptionalLayoutRect(dirtyRect),
            shouldClipToLayer,
            forceRepaint,
            additionalRepaintOutsets
        )
    }

    /// C++ `RenderObject::repaintRectangleBody` implementation.
    @cxx
    @implementation
    public func repaintRectangleBody(
        _ repaintRect: WebCore.LayoutRect,
        _ shouldClipToLayer: WebCore.RenderObject.ClipRepaintToLayer,
        _ forceRepaint: WebCore.RenderObject.ForceRepaint,
        _ additionalRepaintOutsets: WebCore.RenderObject.OptionalLayoutBoxExtent
    ) {
        repaintRectangleSwift(repaintRect, shouldClipToLayer, forceRepaint, additionalRepaintOutsets)
    }

    /// C++ `RenderObject::repaintSlowRepaintObject` implementation.
    @cxx
    @implementation
    public func repaintSlowRepaintObject() {
        assert(isDescendantOf(view()) || isRenderScrollbarPart() || isRenderReplica())

        let renderView = view()
        if renderView.printing() {
            return
        }

        let repaintContainer = containerForRepaintSwift().renderer

        var clipRepaintToLayer = WebCore.RenderObject.ClipRepaintToLayer.Yes
        let repaintRect: WebCore.IntRect
        // If this is the root background, we need to check if there is an extended background rect. If
        // there is, then we should not allow painting to clip to the layer size.
        if isDocumentElementRenderer() || isBody() {
            clipRepaintToLayer = renderView.frameView().hasExtendedBackgroundRectForPainting() ? .No : .Yes
            repaintRect = WebCore.snappedIntRect(renderView.backgroundRect())
        } else {
            repaintRect = WebCore.snappedIntRect(clippedOverflowRectForRepaintSwift(repaintContainer))
        }

        repaintUsingContainerSwift(repaintContainer, WebCore.LayoutRect(repaintRect), clipRepaintToLayer, .No)
    }

    /// C++ `RenderObject::pixelSnappedAbsoluteClippedOverflowRect` implementation.
    @cxx
    @implementation
    public func pixelSnappedAbsoluteClippedOverflowRect() -> WebCore.IntRect {
        WebCore.snappedIntRect(clippedOverflowRectForRepaintSwift(nil))
    }

    /// C++ `RenderObject::rectWithOutlineForRepaint` implementation.
    @cxx
    @implementation
    public func rectWithOutlineForRepaint(
        _ repaintContainer: WebCore.RenderLayerModelObject?,
        _ outlineWidth: WebCore.LayoutUnit
    ) -> WebCore.LayoutRect {
        var r = clippedOverflowRectForRepaintSwift(repaintContainer)
        r.inflate(outlineWidth)
        return r
    }

    /// C++ `RenderObject::rectsForRepaintingAfterLayout` implementation.
    @cxx
    @implementation
    public func rectsForRepaintingAfterLayout(
        _ repaintContainer: WebCore.RenderLayerModelObject?,
        _ repaintOutlineBounds: WebCore.RepaintOutlineBounds
    ) -> WebCore.RenderObject.RepaintRects {
        let localRects = localRectsForRepaintSwift(repaintOutlineBounds)
        if localRects.clippedOverflowRect.isEmpty() {
            return WebCore.RenderObject.RepaintRects(WebCore.LayoutRect(), .init())
        }

        let computed = computeVisibleRectsInContainerBody(
            localRects,
            repaintContainer,
            WebCore.RenderObject.repaintContextOptions,
            false,
            WebCore.VisibleRectState()
        )
        precondition(computed.hasValue)
        var result = computed.value
        if let outline = result.outlineBoundsRect.value {
            result.outlineBoundsRect = .init(
                WebCore.LayoutRect(WebCore.snapRectToDevicePixels(outline, document().deviceScaleFactor()))
            )
        }
        return result
    }

    /// C++ `RenderObject::computeClippedRectInContentCoordinatesBody` implementation.
    @cxx
    @implementation
    public func computeClippedRectInContentCoordinatesBody(_ localRect: WebCore.LayoutRect) -> WebCore.RenderObject.OptionalLayoutRect {
        if isSkippedContent() {
            return WebCore.RenderObject.OptionalLayoutRect()
        }

        let options =
            WebCore.VisibleRectContext.Option.UseEdgeInclusiveIntersection.rawValue
            | WebCore.VisibleRectContext.Option.ApplyCompositedClips.rawValue
            | WebCore.VisibleRectContext.Option.ApplyCompositedContainerScrolls.rawValue
        let rects = computeVisibleRectsInContainerBody(
            WebCore.RenderObject.RepaintRects(localRect, .init()),
            view(),
            options,
            false,
            WebCore.VisibleRectState()
        )
        if !rects.hasValue {
            return WebCore.RenderObject.OptionalLayoutRect()
        }
        return WebCore.RenderObject.OptionalLayoutRect(rects.value.clippedOverflowRect)
    }

    // MARK: - Coordinate Mapping & Containers

    /// C++ `RenderObject::mapLocalToContainerBody` implementation.
    @cxx
    @implementation
    public func mapLocalToContainerBody(
        _ ancestorContainer: WebCore.RenderLayerModelObject?,
        _ transformState: WebCore.TransformStateView,
        _ modeArg: WebCore.RenderObject.MapCoordinatesFlags
    ) -> Int8 {
        var current: WebCore.RenderObject = self
        var mode = modeArg
        var wasFixedState: Int8 = -1
        var isFirst = true

        while true {
            if WebCore.RenderObject.isSameRenderer(ancestorContainer, current) {
                return wasFixedState
            }

            if !isFirst && (current.isSVGRenderer() || current.isRenderFragmentedFlow()) {
                current.callRendererMapLocalToContainer(ancestorContainer, transformState, mode, &wasFixedState)
                return wasFixedState
            }
            isFirst = false

            if current.isRenderView() {
                let renderView = current.view()
                assert(WebCore.RenderObject.isSameRenderer(current, renderView))
                assert(ancestorContainer == nil || WebCore.RenderObject.isSameRenderer(ancestorContainer, renderView))
                let isFixed = mode.contains(.IsFixed)
                assert(wasFixedState < 0 || (wasFixedState != 0) == isFixed)
                if isFixed {
                    transformState.move(WebCore.toLayoutSize(renderView.frameView().scrollPositionRespectingCustomFixedPosition()))
                }
                if ancestorContainer == nil && mode.contains(.UseTransforms) && current.shouldUseTransformFromContainerSwift(nil) {
                    var matrix = WebCore.TransformationMatrix()
                    current.computeTransformFromContainerSwift(WebCore.LayoutSize(), into: &matrix)
                    transformState.applyTransform(matrix)
                }
                return wasFixedState
            }

            guard current.isRenderBoxModelObject(), let boxModel = current.asRenderBoxModelObject() else {
                guard let parent = current.parent() else {
                    return wasFixedState
                }
                let parentObj = parent as WebCore.RenderObject
                if parentObj.isRenderBox(), let parentAsBox = parentObj.asRenderBox() {
                    if mode.contains(.ApplyContainerFlip) {
                        if parentObj.writingMode().isBlockFlipped() {
                            let centerPoint = WebCore.LayoutPoint(transformState.mappedPoint())
                            let flipped = parentAsBox.blockStartRelativeToPhysicalPointSwift(centerPoint)
                            transformState.move(flipped - centerPoint, WebCore.TransformState.FlattenTransform)
                        }
                        mode.remove(WebCore.RenderObject.MapCoordinatesFlags(.ApplyContainerFlip))
                    }
                    if parentObj.hasNonVisibleOverflow() {
                        let scrollPos = parentAsBox.scrollPositionSwift()
                        transformState.move(
                            WebCore.LayoutUnit(-scrollPos.x()),
                            WebCore.LayoutUnit(-scrollPos.y()),
                            WebCore.TransformState.FlattenTransform
                        )
                    }
                }
                current = parentObj
                continue
            }

            let isBox = current.isRenderBox()

            if ancestorContainer == nil && boxModel.isPaintOffsetCacheEnabledSwift() {
                var offset = boxModel.layoutStatePaintOffsetSwift()
                if isBox, let box = current.asRenderBox() {
                    offset += box.locationOffset()
                }
                if current[.Style].hasInFlowPosition() && current.hasLayer() && boxModel.layer() != nil {
                    offset += boxModel.layerOffsetForInFlowPositionSwift()
                }
                transformState.move(offset, WebCore.TransformState.FlattenTransform)
                return wasFixedState
            }

            var containerSkipped = false
            guard let container = current.containerSwift(ancestorContainer, &containerSkipped) else {
                return wasFixedState
            }

            if boxModel.isFixedPositioned() {
                mode.add(WebCore.RenderObject.MapCoordinatesFlags(.IsFixed))
            } else if mode.contains(.IsFixed) && boxModel.canContainFixedPositionObjectsForSwift() {
                mode.remove(WebCore.RenderObject.MapCoordinatesFlags(.IsFixed))
            }

            wasFixedState = mode.contains(.IsFixed) ? 1 : 0

            if !isBox && mode.contains(.ApplyContainerFlip) {
                if container.isRenderBox(), let containerAsBox = container.asRenderBox() {
                    if container.writingMode().isBlockFlipped() {
                        let centerPoint = WebCore.LayoutPoint(transformState.mappedPoint())
                        transformState.move(
                            containerAsBox.blockStartRelativeToPhysicalPointSwift(centerPoint) - centerPoint,
                            WebCore.TransformState.FlattenTransform
                        )
                    }
                    mode.remove(WebCore.RenderObject.MapCoordinatesFlags(.ApplyContainerFlip))
                }
            }

            let referencePoint =
                container.isRenderFragmentedFlow()
                ? WebCore.LayoutPoint(transformState.mappedPoint())
                : WebCore.LayoutPoint()
            var containerOffset = current.offsetFromContainerSwift(container, referencePoint)

            if mode.contains(.IgnoreStickyOffsets) && current.isStickilyPositioned() {
                containerOffset -= boxModel.stickyPositionOffsetSwift()
            }

            if mode.contains(.ClampOverscroll), container.isRenderBox(), let containerAsBox = container.asRenderBox(),
                containerAsBox.hasPotentiallyScrollableOverflow()
            {
                let delta = containerAsBox.scrollPositionSwift() - containerAsBox.constrainedScrollPositionSwift()
                containerOffset += WebCore.LayoutSize(WebCore.LayoutUnit(delta.width()), WebCore.LayoutUnit(delta.height()))
            }

            current.pushOntoTransformStateSwift(transformState, mode, ancestorContainer, container, containerOffset, containerSkipped)
            if containerSkipped {
                return wasFixedState
            }

            if isBox {
                mode.remove(WebCore.RenderObject.MapCoordinatesFlags(.ApplyContainerFlip))
            }

            current = container
        }
    }

    /// C++ `RenderObject::computeVisibleRectsInContainerBody` implementation.
    @cxx
    @implementation
    public func computeVisibleRectsInContainerBody(
        _ initialRects: WebCore.RenderObject.RepaintRects,
        _ container: borrowing WebCore.RenderLayerModelObject?,
        _ contextOptions: UInt8,
        _ hasScrollContainerClipRectAdjuster: Bool,
        _ stateArg: WebCore.VisibleRectState
    ) -> WebCore.RenderObject.OptionalRepaintRects {
        var current: WebCore.RenderObject = self
        var rects = initialRects
        var state = stateArg
        let useEdgeInclusive = (contextOptions & WebCore.VisibleRectContext.Option.UseEdgeInclusiveIntersection.rawValue) != 0
        let canUsePaintOffsetCache = container == nil && !useEdgeInclusive && view().isPaintOffsetCacheEnabledSwift()
        var isFirst = true

        while true {
            if !isFirst && current.isSVGRenderer() {
                return current.callRendererComputeVisibleRectsWithActiveContext(rects, container, contextOptions, state)
            }
            isFirst = false

            if current.isRenderView() {
                let renderView = current.view()
                assert(WebCore.RenderObject.isSameRenderer(current, renderView))
                assert(container == nil || WebCore.isSameLayerModelContainer(container, renderView))
                if renderView.printing() {
                    return WebCore.RenderObject.OptionalRepaintRects(rects)
                }
                var adjustedRects = rects
                let wm = current.writingMode()
                if wm.isBlockFlipped() {
                    adjustedRects.blockStartRelativeToPhysical(
                        WebCore.LayoutSize(WebCore.LayoutUnit(renderView.viewWidth()), WebCore.LayoutUnit(renderView.viewHeight())),
                        wm.isHorizontal()
                    )
                }
                if state.hasPositionFixedDescendant {
                    adjustedRects.moveBySwift(renderView.frameView().scrollPositionRespectingCustomFixedPosition())
                }
                if container == nil && current.hasLayer(),
                    let viewLayer = renderView.layer(),
                    WebCore.renderLayerHasTransform(viewLayer),
                    let transform = viewLayer.transformValue().value
                {
                    adjustedRects.transform(transform, current.document().deviceScaleFactor())
                }
                return WebCore.RenderObject.OptionalRepaintRects(adjustedRects)
            }

            guard current.isRenderBoxModelObject() else {
                if WebCore.isSameLayerModelContainer(container, current) {
                    return WebCore.RenderObject.OptionalRepaintRects(rects)
                }
                guard let parent = current.parent() else {
                    return WebCore.RenderObject.OptionalRepaintRects(rects)
                }
                let parentObj = parent as WebCore.RenderObject
                var adjustedRects = rects
                if parentObj.hasNonVisibleOverflow() {
                    let isEmpty: Bool
                    if parentObj.isRenderBox(), let parentBox = parentObj.asRenderBox() {
                        isEmpty = !parentBox.applyCachedClipAndScrollPositionSwift(
                            &adjustedRects,
                            container,
                            contextOptions,
                            hasScrollContainerClipRectAdjuster
                        )
                    } else if parentObj.isSVGRenderer(), let layerParent = parentObj.asRenderLayerModelObject() {
                        isEmpty = !current.applySVGClipAndScrollPositionWithActiveContext(
                            layerParent,
                            &adjustedRects,
                            container,
                            contextOptions
                        )
                    } else {
                        isEmpty = true
                    }
                    if isEmpty {
                        if useEdgeInclusive {
                            return WebCore.RenderObject.OptionalRepaintRects()
                        }
                        return WebCore.RenderObject.OptionalRepaintRects(adjustedRects)
                    }
                }
                rects = adjustedRects
                current = parentObj
                continue
            }

            let isBox = current.isRenderBox()
            var adjustedRects = rects
            var containerIsSkipped = false
            let localContainer: WebCore.RenderElement

            if isBox, let box = current.asRenderBox() {
                if canUsePaintOffsetCache && current[.Style].position() != .Fixed {
                    return WebCore.RenderObject.OptionalRepaintRects(box.computeVisibleRectsUsingPaintOffsetSwift(rects))
                }

                if current.hasReflection() {
                    adjustedRects.unite(WebCore.RenderObject.RepaintRects(box.reflectedRect(adjustedRects.clippedOverflowRect), .init()))
                }

                if WebCore.isSameLayerModelContainer(container, current) {
                    if let targetContainer = copy container, targetContainer.writingMode().isBlockFlipped() {
                        box.blockStartRelativeToPhysicalSwift(&adjustedRects)
                    }
                    if state.descendantNeedsEnclosingIntRect {
                        adjustedRects.encloseToIntRects()
                    }
                    return WebCore.RenderObject.OptionalRepaintRects(adjustedRects)
                }

                guard let foundContainer = current.containerSwift(container, &containerIsSkipped) else {
                    return WebCore.RenderObject.OptionalRepaintRects(adjustedRects)
                }
                localContainer = foundContainer

                if box.isWritingModeRoot() {
                    if !current.isOutOfFlowPositioned() || !state.dirtyRectWasConvertedToPhysical {
                        box.blockStartRelativeToPhysicalSwift(&adjustedRects)
                        state.dirtyRectWasConvertedToPhysical = true
                    }
                }

                var locationOffset = box.locationOffset()

                if current.isRenderReplaced() && current.isRenderWidget() {
                    let flooredLocationOffset = WebCore.LayoutSize(WebCore.flooredIntSize(locationOffset))
                    adjustedRects.expand(locationOffset - flooredLocationOffset)
                    locationOffset = flooredLocationOffset
                    state.descendantNeedsEnclosingIntRect = true
                } else if current.isRenderFragmentedFlow() {
                    var rectLocation = adjustedRects.clippedOverflowRect.location()
                    if let fragment = box.translateMultiColumnFlowVisibleRectLocationSwift(box, &rectLocation) {
                        adjustedRects.clippedOverflowRect.setLocation(rectLocation)
                        rects = adjustedRects
                        current = fragment
                        continue
                    }
                }

                if current.isTransformed() && current.hasLayer(), let boxLayer = box.layer(), boxLayer.isTransformed() {
                    state.hasPositionFixedDescendant = current[.Style].position() == .Fixed
                    var layerTransform = WebCore.TransformationMatrix()
                    boxLayer.currentTransformSwift(into: &layerTransform)
                    adjustedRects.transform(layerTransform, current.document().deviceScaleFactor())
                } else if current[.Style].position() == .Fixed {
                    state.hasPositionFixedDescendant = true
                }

                adjustedRects.moveSwift(locationOffset)

                if current[.Style].hasOutOfFlowPosition() && (localContainer as WebCore.RenderObject).isInlineBox() {
                    if let inlineBox = localContainer.asRenderBoxModelObject() {
                        adjustedRects.moveSwift(WebCore.toLayoutSize(inlineBox.blockStartRelativeFirstFragmentBorderBoxRect().location()))
                    }
                } else if current[.Style].hasInFlowPosition() && current.hasLayer() {
                    adjustedRects.moveSwift(box.layerOffsetForInFlowPositionSwift())
                }
            } else if let boxModel = current.asRenderBoxModelObject() {
                if canUsePaintOffsetCache && current[.Style].position() != .Fixed {
                    return WebCore.RenderObject.OptionalRepaintRects(boxModel.computeVisibleRectsUsingPaintOffsetSwift(rects))
                }

                if WebCore.isSameLayerModelContainer(container, current) {
                    return WebCore.RenderObject.OptionalRepaintRects(adjustedRects)
                }

                guard let foundContainer = current.containerSwift(container, &containerIsSkipped) else {
                    return WebCore.RenderObject.OptionalRepaintRects(adjustedRects)
                }
                localContainer = foundContainer

                if current[.Style].hasOutOfFlowPosition() && (localContainer as WebCore.RenderObject).isInlineBox() {
                    if let inlineBox = localContainer.asRenderBoxModelObject() {
                        adjustedRects.moveSwift(WebCore.toLayoutSize(inlineBox.blockStartRelativeFirstFragmentBorderBoxRect().location()))
                    }
                } else if current[.Style].hasInFlowPosition() && current.hasLayer() {
                    adjustedRects.moveSwift(boxModel.layerOffsetForInFlowPositionSwift())
                }
            } else {
                return WebCore.RenderObject.OptionalRepaintRects(adjustedRects)
            }

            if localContainer.hasNonVisibleOverflow() {
                var effectiveOptions = contextOptions
                if !isBox {
                    effectiveOptions |= WebCore.VisibleRectContext.Option.ApplyCompositedContainerScrolls.rawValue
                }
                let isEmpty: Bool
                if localContainer.isRenderBox(), let boxContainer = localContainer.asRenderBox() {
                    isEmpty = !boxContainer.applyCachedClipAndScrollPositionSwift(
                        &adjustedRects,
                        container,
                        effectiveOptions,
                        hasScrollContainerClipRectAdjuster
                    )
                } else if localContainer.isSVGRenderer(), let layerContainer = localContainer.asRenderLayerModelObject() {
                    isEmpty = !current.applySVGClipAndScrollPositionWithActiveContext(
                        layerContainer,
                        &adjustedRects,
                        container,
                        effectiveOptions
                    )
                } else {
                    isEmpty = true
                }
                if isEmpty {
                    if useEdgeInclusive {
                        return WebCore.RenderObject.OptionalRepaintRects()
                    }
                    return WebCore.RenderObject.OptionalRepaintRects(adjustedRects)
                }
            }

            if containerIsSkipped, let targetContainer = copy container {
                adjustedRects.moveSwift(
                    WebCore.LayoutSize() - targetContainer.offsetFromAncestorContainerSwift(localContainer)
                )
                return WebCore.RenderObject.OptionalRepaintRects(adjustedRects)
            }

            rects = adjustedRects
            current = localContainer
        }
    }

    func mapAbsoluteToLocalPointSwift(
        _ modeArg: WebCore.RenderObject.MapCoordinatesFlags,
        _ transformState: WebCore.TransformStateView,
        allowVirtualDispatch: Bool = true
    ) {
        if allowVirtualDispatch && (isSVGRenderer() || isRenderFragmentedFlow()) {
            callRendererMapAbsoluteToLocalPoint(modeArg, transformState)
            return
        }

        if isRenderView() {
            let renderView = view()
            if modeArg.contains(.UseTransforms) && shouldUseTransformFromContainerSwift(nil) {
                var matrix = WebCore.TransformationMatrix()
                computeTransformFromContainerSwift(WebCore.LayoutSize(), into: &matrix)
                transformState.applyTransform(matrix)
            }
            if modeArg.contains(.IsFixed) {
                transformState.move(WebCore.toLayoutSize(renderView.frameView().scrollPositionRespectingCustomFixedPosition()))
            }
            return
        }

        if isRenderBoxModelObject(), let boxModel = asRenderBoxModelObject() {
            var mode = modeArg
            if isRenderBox() {
                if (boxModel as WebCore.RenderElement).isFixedPositioned() {
                    mode.add(WebCore.RenderObject.MapCoordinatesFlags(.IsFixed))
                } else if mode.contains(.IsFixed) && (boxModel as WebCore.RenderElement).canContainFixedPositionObjectsForSwift() {
                    mode.remove(WebCore.RenderObject.MapCoordinatesFlags(.IsFixed))
                }
            }
            guard let container = containerSwift() else {
                return
            }
            (container as WebCore.RenderObject).mapAbsoluteToLocalPointSwift(mode, transformState)
            let containerOffset = offsetFromContainerSwift(container, WebCore.LayoutPoint())
            pushOntoTransformStateSwift(transformState, mode, nil, container, containerOffset, false)
            return
        }

        if let parent = parent() {
            let parentObj = parent as WebCore.RenderObject
            parentObj.mapAbsoluteToLocalPointSwift(modeArg, transformState)
            if parentObj.isRenderBox(), parentObj.hasNonVisibleOverflow(), let box = parentObj.asRenderBox() {
                let scrollPos = box.scrollPositionSwift()
                transformState.move(
                    WebCore.LayoutUnit(scrollPos.x()),
                    WebCore.LayoutUnit(scrollPos.y()),
                    WebCore.TransformState.FlattenTransform
                )
            }
        }
    }

    /// C++ `RenderObject::mapAbsoluteToLocalPointBody` implementation.
    @cxx
    @implementation
    public func mapAbsoluteToLocalPointBody(
        _ mode: WebCore.RenderObject.MapCoordinatesFlags,
        _ transformState: WebCore.TransformStateView
    ) {
        mapAbsoluteToLocalPointSwift(mode, transformState, allowVirtualDispatch: false)
    }

    @inline(__always)
    func shouldUseTransformFromContainerSwift(_ containerObject: WebCore.RenderElement?) -> Bool {
        if isTransformed() {
            return true
        }
        if hasLayer(), let layer = asRenderLayerModelObject()?.layer(), layer.anchorScrollAdjustment().value != nil {
            return true
        }
        if let containerObject, !containerObject[.Style].perspectiveIsNone() {
            return WebCore.RenderObject.isSameRenderer(containerObject, parent())
        }
        return false
    }

    /// C++ `RenderObject::shouldUseTransformFromContainer` implementation.
    @cxx
    @implementation
    public func shouldUseTransformFromContainer(_ containerObject: WebCore.RenderElement?) -> Bool {
        shouldUseTransformFromContainerSwift(containerObject)
    }

    func computeTransformFromContainerSwift(
        _ offsetInContainer: WebCore.LayoutSize,
        into transform: inout WebCore.TransformationMatrix
    ) {
        let hasOffset = !offsetInContainer.isZero()
        if hasLayer(), let layer = asRenderLayerModelObject()?.layer(), WebCore.renderLayerHasTransform(layer) {
            layer.currentTransformSwift(into: &transform)
            if hasOffset {
                transform.translateRightBy(Double(offsetInContainer.width().toFloat()), Double(offsetInContainer.height().toFloat()))
            }
        } else if document().settings().layerBasedSVGEngineEnabled() && isSVGLayerAwareRenderer(),
            let layerModel = asRenderLayerModelObject()
        {
            let svgTransform = layerModel.nominalTransform()
            if !svgTransform.isIdentity() {
                transform = WebCore.TransformationMatrix(svgTransform)
                if hasOffset {
                    transform.translateRightBy(Double(offsetInContainer.width().toFloat()), Double(offsetInContainer.height().toFloat()))
                }
            } else {
                transform = WebCore.TransformationMatrix()
                if hasOffset {
                    transform.translateBy(Double(offsetInContainer.width().toFloat()), Double(offsetInContainer.height().toFloat()))
                }
            }
        } else {
            transform = WebCore.TransformationMatrix()
            if hasOffset {
                transform.translateBy(Double(offsetInContainer.width().toFloat()), Double(offsetInContainer.height().toFloat()))
            }
        }

        guard let perspectiveObject = parent() else {
            return
        }
        let perspectiveObj = perspectiveObject as WebCore.RenderObject
        if !perspectiveObj.hasLayer() || perspectiveObj[.Style].perspectiveIsNone() {
            return
        }

        // Perspective on the container affects us, so we have to factor it in here.
        guard let perspectiveLayer = perspectiveObj.asRenderLayerModelObject()?.layer() else {
            return
        }
        let perspectiveOrigin = perspectiveLayer.perspectiveOrigin()

        var perspectiveMatrix = WebCore.TransformationMatrix()
        perspectiveMatrix.applyPerspectiveBy(Double(perspectiveObj.evaluatedPerspectiveIfPresent()))

        transform.translateRightBy(Double(-perspectiveOrigin.x()), Double(-perspectiveOrigin.y()))
        transformationMatrixMultiply(&perspectiveMatrix, transform)
        transform = perspectiveMatrix
        transform.translateRightBy(Double(perspectiveOrigin.x()), Double(perspectiveOrigin.y()))
    }

    /// C++ `RenderObject::computeTransformFromContainer` implementation.
    @cxx
    @implementation
    public func computeTransformFromContainer(
        _ offsetInContainer: WebCore.LayoutSize
    ) -> WebCore.TransformationMatrix {
        var transform = WebCore.TransformationMatrix()
        computeTransformFromContainerSwift(offsetInContainer, into: &transform)
        return transform
    }

    @inline(__always)
    func usedStyleOutlineSizeSwift() -> Float {
        usedStyleOutlineSize()
    }

    @inline(__always)
    func participatesInPreserve3DSwift() -> Bool {
        hasLayer() && (asRenderLayerModelObject()?.layer()?.participatesInPreserve3D() ?? false)
    }

    func pushOntoTransformStateSwift(
        _ transformState: WebCore.TransformStateView,
        _ mode: WebCore.RenderObject.MapCoordinatesFlags,
        _ repaintContainer: WebCore.RenderLayerModelObject?,
        _ container: WebCore.RenderElement?,
        _ offsetInContainer: WebCore.LayoutSize,
        _ containerSkipped: Bool
    ) {
        let useTransforms = mode.contains(.UseTransforms)
        let preserve3D = useTransforms && participatesInPreserve3DSwift()
        let accumulation = preserve3D ? WebCore.TransformState.AccumulateTransform : WebCore.TransformState.FlattenTransform
        if useTransforms && shouldUseTransformFromContainerSwift(container) {
            var matrix = WebCore.TransformationMatrix()
            computeTransformFromContainerSwift(offsetInContainer, into: &matrix)
            transformState.applyTransform(matrix, accumulation)
        } else {
            transformState.move(offsetInContainer.width(), offsetInContainer.height(), accumulation)
        }

        if containerSkipped, let repaintContainer, let container {
            // There can't be a transform between repaintContainer and container, because transforms create containers, so it should be safe
            // to just subtract the delta between the repaintContainer and container.
            let containerOffset = repaintContainer.offsetFromAncestorContainerSwift(container)
            transformState.move(
                WebCore.LayoutUnit() - containerOffset.width(),
                WebCore.LayoutUnit() - containerOffset.height(),
                accumulation
            )
        }
    }

    /// C++ `RenderObject::pushOntoTransformStateBody` implementation.
    @cxx
    @implementation
    public func pushOntoTransformStateBody(
        _ transformState: WebCore.TransformStateView,
        _ mode: WebCore.RenderObject.MapCoordinatesFlags,
        _ repaintContainer: WebCore.RenderLayerModelObject?,
        _ container: WebCore.RenderElement?,
        _ offsetInContainer: WebCore.LayoutSize,
        _ containerSkipped: Bool
    ) {
        pushOntoTransformStateSwift(transformState, mode, repaintContainer, container, offsetInContainer, containerSkipped)
    }

    func offsetFromContainerSwift(
        _ container: borrowing WebCore.RenderElement,
        _ point: WebCore.LayoutPoint
    ) -> WebCore.LayoutSize {
        if container.isRenderFragmentedFlow() {
            if isRenderBox(), let box = asRenderBox() {
                return box.offsetFromContainerWithPointForSwift(container, point)
            }
        }

        var offset = WebCore.LayoutSize()
        if isRenderBox(), let box = asRenderBox() {
            if isOutOfFlowPositioned() && (copy container as WebCore.RenderObject).isInlineBox() {
                return box.offsetFromContainerWithPointForSwift(container, point)
            }
            assert(WebCore.RenderObject.isSameRenderer(copy container, containerSwift()) || container.isRenderFragmentContainer())
            if isInFlowPositioned() {
                offset += box.offsetForInFlowPositionSwift()
            }
            if !isInline() || isBlockLevelReplacedOrAtomicInline() {
                offset += box.topLeftLocationOffsetSwift()
            }
        } else if isRenderBoxModelObject(), let boxModel = asRenderBoxModelObject() {
            assert(WebCore.RenderObject.isSameRenderer(copy container, containerSwift()) || container.isRenderFragmentContainer())
            if isInFlowPositioned() {
                offset += boxModel.offsetForInFlowPositionSwift()
            }
        } else {
            assert(WebCore.RenderObject.isSameRenderer(copy container, containerSwift()))
        }

        if container.isRenderBox(), container.hasNonVisibleOverflow(), let boxContainer = container.asRenderBox() {
            let scrollPos = boxContainer.scrollPositionSwift()
            offset -= WebCore.LayoutSize(WebCore.LayoutUnit(scrollPos.x()), WebCore.LayoutUnit(scrollPos.y()))
        }
        return offset
    }

    /// C++ `RenderObject::offsetFromContainerBody` implementation.
    @cxx
    @implementation
    public func offsetFromContainerBody(
        _ container: borrowing WebCore.RenderElement,
        _ point: WebCore.LayoutPoint
    ) -> WebCore.LayoutSize {
        let containerRef = copy container
        assert(WebCore.RenderObject.isSameRenderer(containerRef, containerSwift()))

        var offset = WebCore.LayoutSize()
        let containerObj = containerRef as WebCore.RenderObject
        if containerObj.isRenderBox(), containerObj.hasNonVisibleOverflow(), let box = containerObj.asRenderBox() {
            let scrollPos = box.scrollPositionSwift()
            offset = offset - WebCore.LayoutSize(WebCore.LayoutUnit(scrollPos.x()), WebCore.LayoutUnit(scrollPos.y()))
        }
        return offset
    }

    func offsetFromAncestorContainerSwift(_ targetContainer: WebCore.RenderElement) -> WebCore.LayoutSize {
        var offset = WebCore.LayoutSize()
        var referencePoint = WebCore.LayoutPoint()
        var currentContainer: WebCore.RenderObject = self
        repeat {
            guard let nextContainer = currentContainer.containerSwift() else {
                assertionFailure()
                break
            }
            assert(!currentContainer.isTransformed())
            let currentOffset = currentContainer.offsetFromContainerSwift(nextContainer, referencePoint)
            offset = offset + currentOffset
            referencePoint.move(currentOffset)
            currentContainer = nextContainer
        } while !WebCore.RenderObject.isSameRenderer(currentContainer, targetContainer)

        return offset
    }

    /// C++ `RenderObject::offsetFromAncestorContainer` implementation.
    @cxx
    @implementation
    public func offsetFromAncestorContainer(_ container: borrowing WebCore.RenderElement) -> WebCore.LayoutSize {
        offsetFromAncestorContainerSwift(copy container)
    }

    /// C++ `RenderObject::participatesInPreserve3D` implementation.
    @cxx
    @implementation
    public func participatesInPreserve3D() -> Bool {
        participatesInPreserve3DSwift()
    }

    /// C++ `RenderObject::isRooted` implementation.
    @cxx
    @implementation
    public func isRooted() -> Bool {
        isDescendantOf(view())
    }

    @inline(never)
    private func containerSlowSwift(
        _ repaintContainer: borrowing WebCore.RenderLayerModelObject?,
        _ repaintContainerSkipped: inout Bool,
        _ position: WebCore.PositionType
    ) -> WebCore.RenderElement? {
        assert(isRenderElement())
        var currentParent = parent()
        let hasRepaintContainer = repaintContainer != nil

        if isInTopLayerOrBackdropForSwift() {
            let result = view() as WebCore.RenderElement
            if hasRepaintContainer && !WebCore.RenderObject.isSameRenderer(result, currentParent) {
                while let current = currentParent, !WebCore.RenderObject.isSameRenderer(current, result) {
                    if WebCore.isSameLayerModelContainer(repaintContainer, current) {
                        repaintContainerSkipped = true
                        break
                    }
                    currentParent = (current as WebCore.RenderObject).parent()
                }
            }
            return result
        }

        if position == .Static || position == .Relative || position == .Sticky {
            return currentParent
        }

        if position == .Absolute {
            while let p = currentParent,
                p[.Style].position() == .Static && !p.canContainAbsolutelyPositionedObjectsForSwift()
            {
                if hasRepaintContainer && WebCore.isSameLayerModelContainer(repaintContainer, p) {
                    repaintContainerSkipped = true
                }
                currentParent = (p as WebCore.RenderObject).parent()
            }
            return currentParent
        }

        while let p = currentParent, !p.canContainFixedPositionObjectsForSwift() {
            if hasRepaintContainer && WebCore.isSameLayerModelContainer(repaintContainer, p) {
                repaintContainerSkipped = true
            }
            if p.isInTopLayerOrBackdropForSwift() {
                let result = view() as WebCore.RenderElement
                if hasRepaintContainer && !repaintContainerSkipped {
                    var rest = (p as WebCore.RenderObject).parent()
                    while let current = rest, !WebCore.RenderObject.isSameRenderer(current, result) {
                        if WebCore.isSameLayerModelContainer(repaintContainer, current) {
                            repaintContainerSkipped = true
                            break
                        }
                        rest = (current as WebCore.RenderObject).parent()
                    }
                }
                return result
            }
            currentParent = (p as WebCore.RenderObject).parent()
        }
        return currentParent
    }

    @inline(__always)
    func containerSwift(
        _ repaintContainer: borrowing WebCore.RenderLayerModelObject?,
        _ repaintContainerSkipped: inout Bool
    ) -> WebCore.RenderElement? {
        repaintContainerSkipped = false
        if !isRenderElement() || isRenderText() || isRenderLineBreak() {
            return parent()
        }
        let position = self[.Style].position()
        if (position == .Static || position == .Relative || position == .Sticky)
            && !isInTopLayerOrBackdropForSwift()
        {
            return parent()
        }
        return containerSlowSwift(repaintContainer, &repaintContainerSkipped, position)
    }

    @inline(__always)
    func containerSwift() -> WebCore.RenderElement? {
        var skipped = false
        return containerSwift(nil, &skipped)
    }

    /// C++ `RenderObject::containerImpl` implementation.
    @cxx
    @implementation
    public func containerImpl() -> WebCore.RenderObject.RendererSlot {
        WebCore.RenderObject.RendererSlot(containerSwift())
    }

    /// C++ `RenderObject::containerWithRepaintContainerImpl` implementation.
    @cxx
    @implementation
    public func containerWithRepaintContainerImpl(
        _ repaintContainer: WebCore.RenderLayerModelObject?
    ) -> WebCore.RenderObject.RendererSlot {
        var skipped = false
        let result = containerSwift(repaintContainer, &skipped)
        return WebCore.RenderObject.RendererSlot(result, skipped)
    }

    /// C++ `RenderObject::isAncestorContainerOfRenderer` implementation.
    @cxx
    @implementation
    public func isAncestorContainerOfRenderer(_ descendant: borrowing WebCore.RenderObject) -> Bool {
        var renderer: WebCore.RenderObject? = copy descendant
        while let current = renderer {
            if WebCore.RenderObject.isSameRenderer(current, self) {
                return true
            }
            renderer = current.containerSwift()
        }
        return false
    }

    /// C++ `RenderObject::isSelectionBorder` implementation.
    @cxx
    @implementation
    public func isSelectionBorder() -> Bool {
        let st = selectionState()
        return st == .Start || st == .End || st == .Both || isSelectionStartOrEnd()
    }

    /// C++ `RenderObject::setCapturedInViewTransition` implementation.
    @cxx
    @implementation
    public func setCapturedInViewTransition(_ captured: Bool) -> Bool {
        if capturedInViewTransition() == captured {
            return false
        }

        setStateFlagForSwift(.CapturedInViewTransition, captured)

        var layerToInvalidate: WebCore.RenderLayer? = nil
        if isDocumentElementRenderer() {
            let renderView = view()
            layerToInvalidate = renderView.layer()
            renderView.compositor().setRootElementCapturedInViewTransition(captured)
        } else if hasLayer() {
            layerToInvalidate = asRenderLayerModelObject()?.layer()
        }

        if let layerToInvalidate {
            layerToInvalidate.setNeedsPostLayoutCompositingUpdate()
            layerToInvalidate.setNeedsCompositingConfigurationUpdate()

            // Invalidate transform applied by `RenderLayerBacking::updateTransform`.
            layerToInvalidate.setNeedsCompositingGeometryUpdate()
        }

        if let renderBox = asRenderBox() {
            renderBox.invalidateAncestorBackgroundObscurationStatus()
        }

        notifyViewTransitionCapturedElementIfNeeded()

        return true
    }

    // MARK: - Hit Testing, Caret, Style & SVG Defaults

    /// C++ `RenderObject::isComposited` implementation.
    @cxx
    @implementation
    public func isComposited() -> Bool {
        hasLayer() && (asRenderLayerModelObject()?.layer()?.isComposited() ?? false)
    }

    /// C++ `RenderObject::caretMinOffset` implementation.
    @cxx
    @implementation
    public func caretMinOffset() -> Int32 {
        0
    }

    /// C++ `RenderObject::caretMaxOffset` implementation.
    @cxx
    @implementation
    public func caretMaxOffset() -> Int32 {
        if isBlockLevelReplacedOrAtomicInline() {
            if let node = node() {
                return Int32(max(1, node.countChildNodes()))
            }
            return 1
        }
        if isHR() {
            return 1
        }
        return 0
    }

    /// C++ `RenderObject::previousOffset` implementation.
    @cxx
    @implementation
    public func previousOffset(_ current: Int32) -> Int32 {
        // Wrap on overflow to match C++ without an overflow trap.
        current &- 1
    }

    /// C++ `RenderObject::previousOffsetForBackwardDeletion` implementation.
    @cxx
    @implementation
    public func previousOffsetForBackwardDeletion(_ current: Int32) -> Int32 {
        // Wrap on overflow to match C++ without an overflow trap.
        current &- 1
    }

    /// C++ `RenderObject::nextOffset` implementation.
    @cxx
    @implementation
    public func nextOffset(_ current: Int32) -> Int32 {
        // Wrap on overflow to match C++ without an overflow trap.
        current &+ 1
    }

    /// C++ `RenderObject::canUpdateSelectionOnRootLineBoxes` implementation.
    @cxx
    @implementation
    public func canUpdateSelectionOnRootLineBoxes() -> Bool {
        if needsLayout() {
            return false
        }

        guard let containingBlock = containingBlockSwift() else {
            return true
        }
        return !(containingBlock as WebCore.RenderObject).needsLayout()
    }

    // We only create "generated" child renderers like one for first-letter if:
    // - the firstLetterBlock can have children in the DOM and
    // - the block doesn't have any special assumption on its text children.
    // This correctly prevents form controls from having such renderers.
    /// C++ `RenderObject::canHaveGeneratedChildren` implementation.
    @cxx
    @implementation
    public func canHaveGeneratedChildren() -> Bool {
        canHaveChildren()
    }

    /// C++ `RenderObject::setNeedsBoundariesUpdate` implementation.
    @cxx
    @implementation
    public func setNeedsBoundariesUpdate() {
    }

    /// C++ `RenderObject::invalidateCachedBoundaries` implementation.
    @cxx
    @implementation
    public func invalidateCachedBoundaries() {
        var renderer: WebCore.RenderObject? = self
        while let current = renderer, current.isSVGRenderer() {
            if current.usesBoundaryCaching() {
                current.setNeedsBoundariesUpdate()
                break
            }
            renderer = current.parent()
        }
    }

    /// C++ `RenderObject::setHasReflection` implementation.
    @cxx
    @implementation
    public func setHasReflection(_ hasReflection: Bool) {
        setRareDataBooleanFlag(1, hasReflection)
    }

    /// C++ `RenderObject::setHasOutlineAutoAncestor` implementation.
    @cxx
    @implementation
    public func setHasOutlineAutoAncestor(_ hasOutlineAutoAncestor: Bool) {
        setRareDataBooleanFlag(2, hasOutlineAutoAncestor)
    }

    /// C++ `RenderObject::markIsYouTubeReplacement` implementation.
    @cxx
    @implementation
    public func markIsYouTubeReplacement() {
        setRareDataBooleanFlag(3, true)
    }

    /// C++ `RenderObject::hasEmptyVisibleRectRespectingParentFrames` implementation.
    @cxx
    @implementation
    public func hasEmptyVisibleRectRespectingParentFrames() -> Bool {
        let emptyCheckOptions =
            WebCore.VisibleRectContext.Option.UseEdgeInclusiveIntersection.rawValue
            | WebCore.VisibleRectContext.Option.ApplyCompositedClips.rawValue
        func hasEmptyVisibleRect(_ renderer: WebCore.RenderObject) -> Bool {
            let box = renderer.enclosingBoxModelObjectSwift()
            let boxObj = box as WebCore.RenderObject
            let clippedBounds = boxObj.computeVisibleRectsInContainerBody(
                WebCore.RenderObject.RepaintRects(box.borderBoundingBox(), .init()),
                boxObj.view(),
                emptyCheckOptions,
                false,
                WebCore.VisibleRectState()
            )
            return !clippedBounds.hasValue || clippedBounds.value.clippedOverflowRect.isEmpty()
        }

        var renderer: WebCore.RenderObject? = self
        while let current = renderer {
            if hasEmptyVisibleRect(current) {
                return true
            }
            renderer = current.document().ownerElement()?.renderer()
        }

        return false
    }

    /// C++ `RenderObject::effectiveCapturedInViewTransition` implementation.
    @cxx
    @implementation
    public func effectiveCapturedInViewTransition() -> Bool {
        if isDocumentElementRenderer() {
            return false
        }
        if isRenderView() {
            return document().activeViewTransitionCapturedDocumentElement()
        }
        return capturedInViewTransition()
    }

    /// C++ `RenderObject::usedPointerEvents` implementation.
    @cxx
    @implementation
    public func usedPointerEvents() -> WebCore.PointerEvents {
        if document().renderingIsSuppressedForViewTransition() && !isDocumentElementRenderer() {
            return .None
        }
        return self[.Style].usedPointerEvents()
    }

    /// C++ `RenderObject::isSkippedContent` implementation.
    @cxx
    @implementation
    public func isSkippedContent() -> Bool {
        if isRenderText() {
            return self[.Style].isSkippedRootOrSkippedContent()
        }

        if isRenderBox(), let renderBox = asRenderBox(), renderBox.isColumnSpanner() {
            // Checking if parent is root or part of a skipped tree does not work in cases when the renderer is
            // moved out of its original position (e.g. column spanners).
            return self[.Style].isSkippedRootOrSkippedContent() && !renderBox.isSkippedContentRootForSwift()
        }
        guard let parent = parent() else {
            return false
        }
        return (parent as WebCore.RenderObject)[.Style].isSkippedRootOrSkippedContent()
    }
}

extension WebCore.RenderBox {
    @inline(__always)
    func localRectsForRepaintBoxSwift(_ repaintOutlineBounds: WebCore.RepaintOutlineBounds) -> WebCore.RenderObject.RepaintRects {
        if (self as WebCore.RenderElement).isInsideEntirelyHiddenLayer() {
            return WebCore.RenderObject.RepaintRects(WebCore.LayoutRect(), .init())
        }

        var overflowRect = visualOverflowRect()
        overflowRect.move((self as WebCore.RenderObject).layoutDeltaSwift())

        if repaintOutlineBounds == .Yes {
            return WebCore.RenderObject.RepaintRects(
                overflowRect,
                .init(localOutlineBoundsRepaintRectSwift())
            )
        }
        return WebCore.RenderObject.RepaintRects(overflowRect, .init())
    }

    @inline(__always)
    func applyCachedClipAndScrollPositionSwift(
        _ rects: inout WebCore.RenderObject.RepaintRects,
        _ container: borrowing WebCore.RenderLayerModelObject?,
        _ contextOptions: UInt8,
        _ hasScrollContainerClipRectAdjuster: Bool
    ) -> Bool {
        let isTargetContainer = container != nil && WebCore.isSameLayerModelContainer(container, self)

        let applyCompositedClips = (contextOptions & WebCore.VisibleRectContext.Option.ApplyCompositedClips.rawValue) != 0
        let applyCompositedContainerScrolls =
            (contextOptions & WebCore.VisibleRectContext.Option.ApplyCompositedContainerScrolls.rawValue) != 0
        let useEdgeInclusiveIntersection =
            (contextOptions & WebCore.VisibleRectContext.Option.UseEdgeInclusiveIntersection.rawValue) != 0
        let applyContainerClip = (contextOptions & WebCore.VisibleRectContext.Option.ApplyContainerClip.rawValue) != 0

        let isBlockFlipped = writingMode().isBlockFlipped()
        if isBlockFlipped {
            rects.blockStartRelativeToPhysical(borderBoxSize(), isHorizontalWritingMode())
        }

        var cachedCompositedScrolling: Int8 = -1
        var shouldScroll = applyCompositedContainerScrolls || !isTargetContainer
        if !shouldScroll {
            let composited = usesCompositedScrollingSwift()
            cachedCompositedScrolling = composited ? 1 : 0
            shouldScroll = !composited
        }
        if shouldScroll {
            let scrollPos = scrollPositionSwift()
            if scrollPos.x() != 0 || scrollPos.y() != 0 {
                rects.moveBySwift(WebCore.LayoutPoint(WebCore.LayoutUnit(-scrollPos.x()), WebCore.LayoutUnit(-scrollPos.y())))
            }
        }

        if !applyContainerClip && isTargetContainer {
            if isBlockFlipped {
                rects.blockStartRelativeToPhysical(borderBoxSize(), isHorizontalWritingMode())
            }
            return true
        }
        if !applyCompositedClips {
            let composited = cachedCompositedScrolling >= 0 ? (cachedCompositedScrolling != 0) : usesCompositedScrollingSwift()
            if composited {
                if isBlockFlipped {
                    rects.blockStartRelativeToPhysical(borderBoxSize(), isHorizontalWritingMode())
                }
                return true
            }
        }

        var clipRect = WebCore.LayoutRect(WebCore.LayoutPoint(), cachedSizeForOverflowClipSwift())
        if !paintContainmentApplies() {
            if self[.Style].overflowX() == .Visible {
                clipRect.expandToInfiniteX()
            }
            if self[.Style].overflowY() == .Visible {
                clipRect.expandToInfiniteY()
            }
        }

        if hasScrollContainerClipRectAdjuster && (isScrollContainerX() || isScrollContainerY()) {
            var scrollportRect = clipRect
            scrollportRect.contract(borderWidths())
            if let adjustedClipRect = WebCore.RenderObject.adjustScrollContainerClipRectWithActiveContext(self, scrollportRect).value {
                clipRect = adjustedClipRect
            }
        }

        let intersects: Bool
        if useEdgeInclusiveIntersection {
            intersects = rects.edgeInclusiveIntersectSwift(clipRect)
        } else {
            intersects = rects.intersectSwift(clipRect)
        }

        if isBlockFlipped {
            rects.blockStartRelativeToPhysical(borderBoxSize(), isHorizontalWritingMode())
        }
        return intersects
    }
}
