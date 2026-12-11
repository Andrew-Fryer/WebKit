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

// Copyright (C) 2026 Igalia S.L.
//
// This library is free software; you can redistribute it and/or
// modify it under the terms of the GNU Lesser General Public
// License as published by the Free Software Foundation; either
// version 2.1 of the License, or (at your option) any later version.
//
// This library is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
// Lesser General Public License for more details.
//
// You should have received a copy of the GNU Lesser General Public
// License along with this library; if not, write to the Free Software
// Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA  02110-1301  USA

private import Synchronization
public import WebCore_Private

private func svgBackingFloatRect(_ rect: WebCore.LayoutRect) -> WebCore.FloatRect {
    WebCore.FloatRect(rect.x().toFloat(), rect.y().toFloat(), rect.width().toFloat(), rect.height().toFloat())
}

private func svgBackingFloatSize(_ size: WebCore.LayoutSize) -> WebCore.FloatSize {
    WebCore.FloatSize(size.width().toFloat(), size.height().toFloat())
}

// MARK: - SVG paint-order segmentation

// A composited SVG child splits its container's DOM-order paint list (childrenInDOMOrderForSVG) at its
// index. Non-composited content painting after a composited child goes into a single overlay
// "(svg segment N)" GraphicsLayer above the composited child's layer, rather than giving each such
// sibling its own RenderLayer. Segments cover the flat list in order: the primary segment =
// [0, firstCompositedChild] paints into the primary graphics layer (layerSlot < 0). Each later
// segment = (prevCompositedChild, thisCompositedChild] paints into its own overlay.
private struct SVGPaintOrderSegment: Sendable {
    var begin: UInt32
    var end: UInt32
    var precedingCompositedChildOwnerHandle: UInt64
    var layerSlot: Int
    var boundsX: Float = 0
    var boundsY: Float = 0
    var boundsWidth: Float = 0
    var boundsHeight: Float = 0

    init(
        begin: UInt32,
        end: UInt32,
        precedingCompositedChildOwnerHandle: UInt64,
        layerSlot: Int
    ) {
        self.begin = begin == end ? 0 : begin
        self.end = begin == end ? 0 : end
        self.precedingCompositedChildOwnerHandle = precedingCompositedChildOwnerHandle
        self.layerSlot = layerSlot
    }

    var segmentBoundsInLayerSpace: WebCore.FloatRect {
        get {
            WebCore.FloatRect(boundsX, boundsY, boundsWidth, boundsHeight)
        }
        set {
            boundsX = newValue.x()
            boundsY = newValue.y()
            boundsWidth = newValue.width()
            boundsHeight = newValue.height()
        }
    }
}

private let svgPaintOrderSegmentsTable = Synchronization.Mutex<[UInt64: [SVGPaintOrderSegment]]>([:])
private let svgPaintOrderSegmentsCount = Synchronization.Atomic<Int>(0)

@inline(always)
func hasAnySVGPaintOrderSegments() -> Bool {
    svgPaintOrderSegmentsCount.load(ordering: .relaxed) != 0
}

private func svgPaintOrderSegments(for backingID: UInt64) -> [SVGPaintOrderSegment]? {
    guard hasAnySVGPaintOrderSegments() else {
        return nil
    }
    precondition(WTF.isMainThread())
    return svgPaintOrderSegmentsTable.withLock { $0[backingID] }
}

@inline(always)
private func svgPaintOrderSegments(for backing: WebCore.RenderLayerBacking) -> [SVGPaintOrderSegment]? {
    guard hasAnySVGPaintOrderSegments() else {
        return nil
    }
    return svgPaintOrderSegments(for: backing.backingKey())
}

private func setSVGPaintOrderSegments(_ segments: [SVGPaintOrderSegment], for backingID: UInt64) {
    precondition(WTF.isMainThread())
    svgPaintOrderSegmentsTable.withLock { table in
        if segments.isEmpty {
            _ = table.removeValue(forKey: backingID)
        } else {
            table[backingID] = segments
        }
        svgPaintOrderSegmentsCount.store(table.count, ordering: .relaxed)
    }
}

@discardableResult
private func removeSVGPaintOrderSegments(for backingID: UInt64) -> [SVGPaintOrderSegment]? {
    guard hasAnySVGPaintOrderSegments() else {
        return nil
    }
    precondition(WTF.isMainThread())
    return svgPaintOrderSegmentsTable.withLock { table in
        let removed = table.removeValue(forKey: backingID)
        svgPaintOrderSegmentsCount.store(table.count, ordering: .relaxed)
        return removed
    }
}

private func setSVGPaintOrderSegmentBounds(_ bounds: WebCore.FloatRect, for backingID: UInt64, at index: Int) {
    precondition(WTF.isMainThread())
    let x = bounds.x()
    let y = bounds.y()
    let width = bounds.width()
    let height = bounds.height()
    svgPaintOrderSegmentsTable.withLock { table in
        table[backingID]?[index].boundsX = x
        table[backingID]?[index].boundsY = y
        table[backingID]?[index].boundsWidth = width
        table[backingID]?[index].boundsHeight = height
    }
}

extension WebCore.RenderLayerBacking {
    private struct PendingSVGSegment {
        var begin: UInt32
        var end: UInt32
        var precedingCompositedChild: WebCore.RenderLayer?

        var canonicalBegin: UInt32 {
            begin == end ? 0 : begin
        }

        var canonicalEnd: UInt32 {
            begin == end ? 0 : end
        }
    }

    private func resolveSVGSegmentLayer(_ segment: SVGPaintOrderSegment) -> WebCore.GraphicsLayer? {
        segment.layerSlot >= 0 ? svgSegmentLayerAt(segment.layerSlot) : nil
    }

    @inline(always)
    func hasSVGPaintOrderSegments() -> Bool {
        guard let segments = svgPaintOrderSegments(for: self) else {
            return false
        }
        return !segments.isEmpty
    }

    @inline(always)
    func svgSegmentCountForSwift() -> Int {
        svgPaintOrderSegments(for: self)?.count ?? 0
    }

    func svgSegmentLayerForSwift(_ index: Int) -> WebCore.GraphicsLayer? {
        guard let segment = svgPaintOrderSegments(for: self)?[index] else {
            return nil
        }
        return resolveSVGSegmentLayer(segment)
    }

    func hasSVGSegmentRange(_ graphicsLayer: WebCore.GraphicsLayer?) -> Bool {
        guard let graphicsLayer,
            let segments = svgPaintOrderSegments(for: self),
            !segments.isEmpty
        else {
            return false
        }
        if WebCore.RenderLayerBacking.isSameLayer(graphicsLayer, primaryGraphicsLayer) {
            return true
        }
        for index in 1..<segments.count
        where WebCore.RenderLayerBacking.isSameLayer(resolveSVGSegmentLayer(segments[index]), graphicsLayer) {
            return true
        }
        return false
    }

    func updateSVGSegmentLayers() -> Bool {
        // Recompute the segment boundaries from the current compositing state. A composited child splits the
        // container's DOM-order paint list (childrenInDOMOrderForSVG) at its index. The segments cover that
        // list in order with no gaps, so non-composited content after a composited child can paint above it.
        // Only SVG container layers have such a flat list to split.
        // FIXME: we make an overlay for every composited child with non-composited content after it, even when
        // that content overlaps no earlier composited child and could just stay in the primary segment. It is
        // only really needed when the content overlaps one (the visible paint-order inversion). Checking each
        // candidate against the earlier composited children's combined bounds would skip those overlays, at the
        // cost of tracking and re-testing bounds.
        let owningLayer = self.owningLayer()
        if !owningLayer.isSVGLayer() || owningLayer.renderer().isRenderSVGForeignObject() {
            // RenderSVGForeignObject is an SVG layer but paints its HTML subtree with HTML-style z-order and
            // keeps the foreground-layer path, so it must not also build segments (the two are mutually
            // exclusive, see the assert in updatePaintingPhases).
            if !hasSVGPaintOrderSegments() {
                return false
            }
            tearDownSVGSegmentLayers()
            return true
        }

        let itemCount = Int(owningLayer.childrenInDOMOrderCountForSVG())
        var newSegments: [PendingSVGSegment] = []
        var segmentStart: UInt32 = 0
        var lastCompositedChild: WebCore.RenderLayer? = nil

        for index in 0..<itemCount {
            // A composited child that composites only because it hosts a composited descendant is both a
            // segment boundary and painted inline, so its segment must be emitted even when the run before it
            // is empty, otherwise the child's own content is never painted.
            guard let childLayer = owningLayer.childLayerInDOMOrderForSVG(UInt32(index)),
                childLayer.isCompositedSVGPaintOrderChild()
            else {
                continue
            }

            if newSegments.isEmpty || Int(segmentStart) < index || childLayer.paintsInlineInSVGContainer() {
                // The primary segment (the primary layer) is always emitted, covering any non-composited
                // content before the first composited child plus that child. A later composited child gets its
                // own segment when the run ending at it paints something inline: non-composited siblings in the
                // gap before it, or a composited child that also paints inline. Two own-backing children next to
                // each other leave an empty run and get no overlay, since each paints through its own
                // GraphicsLayer. Together the ranges cover every inline-painted index of the flat list.
                newSegments.append(
                    PendingSVGSegment(
                        begin: segmentStart,
                        end: UInt32(index + 1),
                        precedingCompositedChild: lastCompositedChild
                    )
                )
            }
            segmentStart = UInt32(index + 1)
            lastCompositedChild = childLayer
        }

        // Trailing segment after the last composited child, dropped when it is the last item.
        if lastCompositedChild != nil && Int(segmentStart) < itemCount {
            newSegments.append(
                PendingSVGSegment(
                    begin: segmentStart,
                    end: UInt32(itemCount),
                    precedingCompositedChild: lastCompositedChild
                )
            )
        }

        if lastCompositedChild == nil {
            if !hasSVGPaintOrderSegments() {
                return false
            }
            tearDownSVGSegmentLayers()
            return true
        }

        let backingID = backingKey()
        let existingSegments = svgPaintOrderSegments(for: backingID) ?? []

        // Check for a structural change (count, ranges, or composited-child associations) before changing the existing
        // segments. Callers rebuild the layer hierarchy based on the returned flag.
        var segmentsChanged = newSegments.count != existingSegments.count
        if !segmentsChanged {
            for index in 0..<newSegments.count {
                let candidateHandle = newSegments[index].precedingCompositedChild?.ownerHandleValue ?? 0
                if newSegments[index].canonicalBegin != existingSegments[index].begin
                    || newSegments[index].canonicalEnd != existingSegments[index].end
                    || candidateHandle != existingSegments[index].precedingCompositedChildOwnerHandle
                {
                    segmentsChanged = true
                    break
                }
            }
        }

        // Update the overlay GraphicsLayers to match the segments: the primary segment paints into the primary graphics layer
        // (layerSlot < 0), while every later segment needs its own "(svg segment N)" layer. Reuse existing
        // overlays by position so their backing stores survive a recompute (same as updateForegroundLayer).
        var reusableLayers: [WebCore.GraphicsLayer] = []
        reusableLayers.reserveCapacity(existingSegments.count)
        for existing in existingSegments {
            if let existingLayer = resolveSVGSegmentLayer(existing) {
                reusableLayers.append(existingLayer)
            }
        }
        removeSVGPaintOrderSegments(for: backingID)
        clearSVGSegmentLayers()

        var updatedSegments: [SVGPaintOrderSegment] = []
        updatedSegments.reserveCapacity(newSegments.count)
        var nextReusable = 0
        var nextLayerSlot = 0
        var layerChanged = false

        for index in 0..<newSegments.count {
            let segment = newSegments[index]
            let precedingHandle = segment.precedingCompositedChild?.ownerHandleValue ?? 0
            if index == 0 {
                updatedSegments.append(
                    SVGPaintOrderSegment(
                        begin: segment.begin,
                        end: segment.end,
                        precedingCompositedChildOwnerHandle: precedingHandle,
                        layerSlot: -1
                    )
                )
                continue
            }

            let assignedLayer: WebCore.GraphicsLayer
            if nextReusable < reusableLayers.count {
                assignedLayer = reusableLayers[nextReusable]
                nextReusable += 1
            } else {
                assignedLayer = makeSVGSegmentGraphicsLayer(index)
                assignedLayer.setDrawsContent(true)
                layerChanged = true
            }
            let slot = nextLayerSlot
            nextLayerSlot += 1
            appendSVGSegmentLayer(assignedLayer)
            updatedSegments.append(
                SVGPaintOrderSegment(
                    begin: segment.begin,
                    end: segment.end,
                    precedingCompositedChildOwnerHandle: precedingHandle,
                    layerSlot: slot
                )
            )
        }

        setSVGPaintOrderSegments(updatedSegments, for: backingID)

        for index in nextReusable..<reusableLayers.count {
            let leftover = reusableLayers[index]
            willDestroySVGSegmentLayer(leftover)
            leftover.removeFromParent()
            leftover.clearClient()
            layerChanged = true
        }

        // Even when only the composited-child associations change (overlay count unchanged, but a segment now
        // follows a different composited child), the hierarchy still needs rebuilding. We run inside updateConfiguration, part of
        // the backing pass, so we ask for a layer connection here (the same flag the caller sets when
        // updateConfiguration returns true). setNeedsCompositingPaintOrderChildrenUpdate would set a
        // requirements-pass flag that this update has already passed.
        if segmentsChanged && !layerChanged {
            owningLayer.setNeedsCompositingLayerConnection()
        }

        return layerChanged
    }

    func tearDownSVGSegmentLayers(_ owningLayerHandle: UInt64? = nil) {
        guard hasAnySVGPaintOrderSegments() else {
            return
        }
        let key = owningLayerHandle ?? backingKey()
        guard let removed = removeSVGPaintOrderSegments(for: key), !removed.isEmpty else {
            clearSVGSegmentLayers()
            return
        }
        var layersToDestroy: [WebCore.GraphicsLayer] = []
        layersToDestroy.reserveCapacity(removed.count)
        for segment in removed {
            if let layer = resolveSVGSegmentLayer(segment) {
                layersToDestroy.append(layer)
            }
        }
        clearSVGSegmentLayers()
        // Destroying a segment's layer can call into this backing, so the segments are out of their table first.
        for layer in layersToDestroy {
            willDestroySVGSegmentLayer(layer)
            layer.removeFromParent()
            layer.clearClient()
        }
    }

    /// The range of SVG paint-order items painted into the given graphics layer.
    @cxx
    @implementation
    public func svgSegmentRangeForGraphicsLayer(
        _ graphicsLayer: borrowing WebCore.GraphicsLayer
    ) -> WebCore.RenderLayer.OptionalPaintOrderItemRange {
        guard let segments = svgPaintOrderSegments(for: self),
            !segments.isEmpty
        else {
            return WebCore.RenderLayer.OptionalPaintOrderItemRange()
        }

        let target = copy graphicsLayer
        if WebCore.RenderLayerBacking.isSameLayer(target, primaryGraphicsLayer) {
            return WebCore.RenderLayer.OptionalPaintOrderItemRange(
                WebCore.RenderLayer.PaintOrderItemRange(segments[0].begin, segments[0].end)
            )
        }

        for index in 1..<segments.count where WebCore.RenderLayerBacking.isSameLayer(resolveSVGSegmentLayer(segments[index]), target) {
            return WebCore.RenderLayer.OptionalPaintOrderItemRange(
                WebCore.RenderLayer.PaintOrderItemRange(segments[index].begin, segments[index].end)
            )
        }

        return WebCore.RenderLayer.OptionalPaintOrderItemRange()
    }

    func computeSVGSegmentBounds(_ segmentIndex: Int) -> WebCore.FloatRect {
        // Bounds are collected in compositedBounds()'s coordinate space and used to crop a non-transformed
        // container's overlays. Only non-transformed containers are cropped, so we never reach here through
        // an intermediate transform.
        //
        // Layer children use the same calculateLayerBounds() machinery as compositedBounds(), so they land in
        // that space directly. Non-layer children come back in the owner renderer's local space. Since
        // compositedBounds() moves its content to its own origin, the two spaces differ by the content's
        // top-left when the content does not start at the container origin. Shift non-layer children by that
        // delta so every segment shares one space and the crop lines up.
        var bounds = WebCore.FloatRect()
        guard let segments = svgPaintOrderSegments(for: self),
            segmentIndex < segments.count
        else {
            return bounds
        }

        let owningLayer = self.owningLayer()
        let owningLayerRenderer = owningLayer.renderer()
        let repaintOrigin = owningLayerRenderer.repaintRectInLocalCoordinates(.Fast).location()
        let compositedOrigin = svgBackingFloatRect(compositedBounds()).location()
        let rendererToCompositedBoundsSpace = WebCore.FloatSize(
            repaintOrigin.x() - compositedOrigin.x(),
            repaintOrigin.y() - compositedOrigin.y()
        )

        let itemCount = owningLayer.childrenInDOMOrderCountForSVG()
        let rangeBegin = segments[segmentIndex].begin
        let rangeEnd = min(segments[segmentIndex].end, itemCount)
        if rangeBegin >= rangeEnd {
            return bounds
        }

        for index in rangeBegin..<rangeEnd {
            guard let renderer = owningLayer.childRendererInDOMOrderForSVG(index) else {
                continue
            }
            if let childLayer = owningLayer.childLayerInDOMOrderForSVG(index) {
                // A composited child that owns a backing store paints through its own GraphicsLayer, not this
                // overlay, so it does not contribute to the segment's painted bounds.
                if !childLayer.paintsInlineInSVGContainer() {
                    continue
                }
                // Same machinery compositedBounds() uses for descendant layers, so the result is in the
                // identical coordinate space.
                let layerBounds = childLayer.calculateLayerBounds(
                    owningLayer,
                    childLayer.offsetFromAncestor(owningLayer, WebCore.RenderLayer.DontAdjustForColumns),
                    WebCore.RenderLayer.defaultCalculateLayerBoundsFlags()
                )
                bounds.unite(svgBackingFloatRect(layerBounds))
                continue
            }

            // An SVG renderer's repaint rect is in its own local coordinates, which already include its layout
            // location. Move back to the renderer's origin first, so localToContainerQuad does not add it a
            // second time. Fast repaint bounds are a safe over-approximation. Shapes, images and containers
            // carry the location through RenderSVGModelObject, text and foreignObject through RenderSVGBlock.
            var localRect = renderer.repaintRectInLocalCoordinates(.Fast)
            let isSVGModelOrBlock = renderer.isRenderSVGModelObject() || renderer.isRenderSVGBlock()
            if isSVGModelOrBlock, let layerModelObject = renderer.asRenderLayerModelObject() {
                let layoutLocation = layerModelObject.currentSVGLayoutLocation()
                localRect.moveBy(WebCore.FloatPoint(-layoutLocation.x().toFloat(), -layoutLocation.y().toFloat()))
            }
            var mapped = renderer.localToContainerQuadForSwift(WebCore.FloatQuad(localRect), owningLayerRenderer).boundingBox()
            mapped.move(WebCore.FloatSize(-rendererToCompositedBoundsSpace.width(), -rendererToCompositedBoundsSpace.height()))
            bounds.unite(mapped)
        }
        return bounds
    }

    func svgSegmentHasInlineContent(_ segmentIndex: Int) -> Bool {
        // An overlay paints only the children in its segment that paint inline, so it has nothing to draw
        // when its segment holds only composited children that paint through their own GraphicsLayer.
        guard let segments = svgPaintOrderSegments(for: self),
            segmentIndex < segments.count
        else {
            return false
        }
        let owningLayer = self.owningLayer()
        let itemCount = owningLayer.childrenInDOMOrderCountForSVG()
        let rangeBegin = segments[segmentIndex].begin
        let rangeEnd = min(segments[segmentIndex].end, itemCount)
        if rangeBegin >= rangeEnd {
            return false
        }

        for index in rangeBegin..<rangeEnd {
            if let childLayer = owningLayer.childLayerInDOMOrderForSVG(index) {
                if childLayer.paintsInlineInSVGContainer() {
                    return true
                }
            } else if owningLayer.childRendererInDOMOrderForSVG(index) != nil {
                return true
            }
        }
        return false
    }

    func svgSegmentLayerAfterCompositedChild(_ compositedChild: WebCore.RenderLayer) -> WebCore.GraphicsLayer? {
        let childHandle = compositedChild.ownerHandleValue
        guard childHandle != 0, let segments = svgPaintOrderSegments(for: self) else {
            return nil
        }
        for segment in segments where segment.precedingCompositedChildOwnerHandle == childHandle {
            if let segmentLayer = resolveSVGSegmentLayer(segment) {
                return segmentLayer
            }
        }
        return nil
    }

    func updateSVGSegmentLayerGeometry(
        _ foregroundLikeSize: WebCore.FloatSize,
        _ foregroundLikeOffset: WebCore.FloatSize,
        _ needsDisplayOnOffsetChange: WebCore.GraphicsLayer.ShouldSetNeedsDisplay
    ) {
        // Crop the overlay to its segment's bounds only in the plain (non-scrolled, non-clipping)
        // non-transformed case: offsetFromRenderer and position shift by the segment's origin together,
        // landing the content at the backing's top-left while keeping its on-screen location fixed. A
        // transformed container keeps the full foreground-sized backing (no crop): shifting the origin
        // makes the overlay a positioned child of the transformed primary layer, which the compositor
        // misplaces because the layer's anchor point does not seem to be honoured under the transform.
        // That appears to be the underlying cause and needs a follow-up investigation, so for now the
        // origin is kept foreground-aligned to composite identically.
        guard hasAnySVGPaintOrderSegments() else {
            return
        }
        let backingID = backingKey()
        guard let count = svgPaintOrderSegments(for: backingID)?.count, count > 0 else {
            return
        }

        let canCrop = scrolledContentsGraphicsLayer == nil && !hasClippingLayer() && !owningLayer().isTransformed()
        let contentOrigin = svgBackingFloatRect(compositedBounds()).location()

        for index in 0..<count {
            setSVGPaintOrderSegmentBounds(WebCore.FloatRect(), for: backingID, at: index)
            guard let segment = svgPaintOrderSegments(for: backingID)?[index],
                let segmentLayer = resolveSVGSegmentLayer(segment)
            else {
                continue
            }

            var segmentSize = foregroundLikeSize
            var segmentOffset = foregroundLikeOffset
            var segmentPosition = WebCore.FloatPoint()

            if canCrop {
                let segmentBounds = computeSVGSegmentBounds(index)
                if !segmentBounds.isEmpty() {
                    // The segment in foreground-local space, rounded out so the backing always covers its
                    // content and clamped to the foreground area.
                    var localBounds = WebCore.FloatRect(
                        WebCore.FloatPoint(segmentBounds.x() - contentOrigin.x(), segmentBounds.y() - contentOrigin.y()),
                        segmentBounds.size()
                    )
                    localBounds = WebCore.FloatRect(WebCore.enclosingIntRect(localBounds))
                    localBounds.intersect(WebCore.FloatRect(WebCore.FloatPoint(), foregroundLikeSize))
                    if !localBounds.isEmpty() {
                        setSVGPaintOrderSegmentBounds(localBounds, for: backingID, at: index)
                        // Shift offsetFromRenderer by the segment's origin so the paint lands at the
                        // backing's top-left. The matching position keeps the on-screen location fixed.
                        segmentSize = localBounds.size()
                        segmentOffset = WebCore.FloatSize(
                            foregroundLikeOffset.width() + localBounds.x(),
                            foregroundLikeOffset.height() + localBounds.y()
                        )
                        segmentPosition = localBounds.location()
                    }
                }
            }

            segmentLayer.setPosition(segmentPosition)
            segmentLayer.setSize(segmentSize)
            segmentLayer.setOffsetFromRenderer(segmentOffset, needsDisplayOnOffsetChange)
        }
    }

    func updateSVGSegmentLayersDrawsContent(_ hasPaintedContent: Bool) {
        // Gate each overlay here so it never allocates a backing store for content it does not paint.
        let count = svgSegmentCountForSwift()
        for index in 0..<count {
            if let segmentLayer = svgSegmentLayerForSwift(index) {
                segmentLayer.setDrawsContent(hasPaintedContent && svgSegmentHasInlineContent(index))
            }
        }
    }

    func setSVGSegmentLayersNeedDisplayInRect(
        _ pixelSnappedRectForPainting: WebCore.FloatRect,
        _ shouldClip: WebCore.GraphicsLayerShouldClipToLayer
    ) {
        // Repaint only the overlays whose segment overlaps the dirty rect. The segment's bounds in layer space (set in
        // updateGeometry) hold the segment in foreground-local space, the same space the dirty rect lands in
        // once the foreground's offset is removed. Empty bounds mean we do not know them
        // (for example the overlay was not cropped), so just repaint it.
        guard let primaryGraphicsLayer = primaryGraphicsLayer,
            let segments = svgPaintOrderSegments(for: self),
            !segments.isEmpty
        else {
            return
        }
        let subpixelOffset = svgBackingFloatSize(subpixelOffsetFromRenderer())
        let primaryOffsetFromRenderer = primaryGraphicsLayer.offsetFromRenderer()
        var foregroundLocalDirtyRect = pixelSnappedRectForPainting
        foregroundLocalDirtyRect.move(
            WebCore.FloatSize(
                -primaryOffsetFromRenderer.width() - subpixelOffset.width(),
                -primaryOffsetFromRenderer.height() - subpixelOffset.height()
            )
        )
        for segment in segments {
            guard let segmentLayer = resolveSVGSegmentLayer(segment), segmentLayer.drawsContent() else {
                continue
            }
            let segmentBoundsInLayerSpace = segment.segmentBoundsInLayerSpace
            if !segmentBoundsInLayerSpace.isEmpty() && !segmentBoundsInLayerSpace.intersects(foregroundLocalDirtyRect) {
                continue
            }
            var layerDirtyRect = pixelSnappedRectForPainting
            let offsetFromRenderer = segmentLayer.offsetFromRenderer()
            layerDirtyRect.move(
                WebCore.FloatSize(
                    -offsetFromRenderer.width() - subpixelOffset.width(),
                    -offsetFromRenderer.height() - subpixelOffset.height()
                )
            )
            segmentLayer.setNeedsDisplayInRect(layerDirtyRect, shouldClip)
        }
    }
}
