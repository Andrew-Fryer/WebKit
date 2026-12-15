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

/*
 * Copyright (C) 2009-2026 Apple Inc. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY APPLE INC. ``AS IS'' AND ANY
 * EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE INC. OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
 * PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
 * OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/*
 * Copyright (C) 2009, 2010, 2011 Apple Inc. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY APPLE INC. ``AS IS'' AND ANY
 * EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE INC. OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
 * PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
 * OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/*
 * Copyright (C) 2026 Igalia S.L.
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with this library; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA  02110-1301  USA
 */

// RenderLayerBacking's GraphicsLayers: the layers a backing adds around its primary layer (foreground, background,
// contents containment, viewport anchor and clipping, child clipping, 3D flattening, overflow controls, scrolling),
// tile coverage, and the GraphicsLayerClient callbacks it forwards to the compositor. WebCore.RenderLayerBacking names
// this file in SWIFT_PRIVATE_FILEID.

public import WebCore_Private

// MARK: - Layers

extension WebCore.RenderLayerBacking {
    @cxx
    @implementation
    public func updateAppliesPageScale() {
        // Only the root frame's RenderView layer applies page scale to its own geometry, and only when scaling
        // isn't delegated. The compositor's root contents layer does it otherwise, see ensureRootLayer().
        if !m_isRootFrameRenderViewLayer {
            return
        }

        #if os(iOS) || os(visionOS) || os(tvOS) || os(watchOS) // PLATFORM(IOS_FAMILY)
        // iOS always delegates scaling. Page::delegatesScaling() isn't set until didCommitLoad, so it would read
        // false for layers created before then.
        let appliesPageScale = false
        #else
        // updateConfiguration() calls this again, since delegatesScaling is set at didCommitLoad, which can
        // happen after this layer is created.
        let appliesPageScale = !renderer().page().delegatesScaling()
        #endif

        // A fixed root background splits the RenderView's layers, and the contents containment layer carries the
        // flag for the pair. Only one of the two may apply the scale, and neither may when the root contents layer
        // above already does, or we scale twice.
        if let containment = graphicsLayerForSwift(.ContentsContainment) {
            containment.setAppliesPageScale(appliesPageScale)
            requiredGraphicsLayer(.Primary).setAppliesPageScale(false)
            return
        }

        requiredGraphicsLayer(.Primary).setAppliesPageScale(appliesPageScale)
    }

    @cxx
    @implementation
    public func updateReflectionLayer() {
        if m_owningLayer.hasReflection() {
            if let reflectionBacking = m_owningLayer.reflectionLayer()!.backing() {
                requiredGraphicsLayer(.Primary).setReplicatedByLayerForSwift(reflectionBacking.graphicsLayerForSwift(.Primary))
            }
        } else {
            requiredGraphicsLayer(.Primary).setReplicatedByLayerForSwift(nil)
        }
    }

    @cxx
    @implementation
    func willDestroyLayer(_ layer: WebCore.GraphicsLayer?) {
        if let layer, layer.type() == .Normal, layer.tiledBacking() != nil {
            compositor().layerTiledBackingUsageChanged(layer, false)
        }
    }

    func willDestroySVGSegmentLayer(_ layer: WebCore.GraphicsLayer) {
        willDestroyLayer(layer)
    }

    func makeSVGSegmentGraphicsLayer(_ segmentNumber: Int) -> WebCore.GraphicsLayer {
        guard let layer = createGraphicsLayer(.SVGSegment, .Normal, segmentNumber).get() else {
            preconditionFailure()
        }
        return layer
    }

    func backingKey() -> UInt64 {
        m_owningLayer.ownerHandleValue
    }

    static func isSameLayer(_ a: WebCore.GraphicsLayer?, _ b: WebCore.GraphicsLayer?) -> Bool {
        isSameGraphicsLayer(a, b)
    }

    private func requiredGraphicsLayer(_ name: WebCore.RenderLayerBacking.GraphicsLayerName) -> WebCore.GraphicsLayer {
        guard let layer = graphicsLayerForSwift(name) else {
            preconditionFailure()
        }
        return layer
    }

    var requiredPrimaryGraphicsLayer: WebCore.GraphicsLayer {
        requiredGraphicsLayer(.Primary)
    }

    var primaryGraphicsLayer: WebCore.GraphicsLayer? {
        graphicsLayerForSwift(.Primary)
    }

    var viewportAnchorGraphicsLayer: WebCore.GraphicsLayer? {
        graphicsLayerForSwift(.ViewportAnchor)
    }

    var viewportClippingOrAnchorGraphicsLayer: WebCore.GraphicsLayer? {
        graphicsLayerForSwift(.ViewportClipping) ?? graphicsLayerForSwift(.ViewportAnchor)
    }

    var foregroundGraphicsLayer: WebCore.GraphicsLayer? {
        graphicsLayerForSwift(.Foreground)
    }

    var overflowControlsContainerGraphicsLayer: WebCore.GraphicsLayer? {
        graphicsLayerForSwift(.OverflowControlsContainer)
    }

    var scrollContainerGraphicsLayer: WebCore.GraphicsLayer? {
        graphicsLayerForSwift(.ScrollContainer)
    }

    var scrolledContentsGraphicsLayer: WebCore.GraphicsLayer? {
        graphicsLayerForSwift(.ScrolledContents)
    }

    private func tileCacheFlatteningLayerForSwift() -> WebCore.GraphicsLayer? {
        m_isFrameLayerWithTiledBacking ? graphicsLayerForSwift(.ChildClipping) : nil
    }

    private func destroyGraphicsLayer(_ name: WebCore.RenderLayerBacking.GraphicsLayerName) -> Bool {
        guard let layer = graphicsLayerForSwift(name) else {
            return false
        }
        willDestroyLayer(layer)
        clearGraphicsLayer(name, true)
        return true
    }

    @cxx
    @implementation
    public func updateForegroundLayer(_ needsForegroundLayer: Bool) -> Bool {
        var layerChanged = false
        if needsForegroundLayer {
            if graphicsLayerForSwift(.Foreground) == nil {
                _ = createGraphicsLayer(.Foreground, .Normal, 0)
                requiredGraphicsLayer(.Foreground).setDrawsContent(true)
                layerChanged = true
            }
        } else if destroyGraphicsLayer(.Foreground) {
            layerChanged = true
        }

        return layerChanged
    }

    @cxx
    @implementation
    public func updateBackgroundLayer(_ needsBackgroundLayer: Bool) -> Bool {
        var layerChanged = false
        if needsBackgroundLayer {
            if graphicsLayerForSwift(.Background) == nil {
                _ = createGraphicsLayer(.Background, .Normal, 0)
                requiredGraphicsLayer(.Background).setDrawsContent(true)
                requiredGraphicsLayer(.Background).setAnchorPoint(WebCore.FloatPoint3D())
                layerChanged = true
            }
            if !WebCore.RenderLayerBacking.modelProcessEnabledForSwift() && graphicsLayerForSwift(.ContentsContainment) == nil {
                _ = createGraphicsLayer(.ContentsContainment, .Normal, 0)
                requiredGraphicsLayer(.ContentsContainment).setAppliesPageScale(true)
                requiredGraphicsLayer(.Primary).setAppliesPageScale(false)
                layerChanged = true
            }
        } else {
            if destroyGraphicsLayer(.Background) {
                layerChanged = true
            }
            if !WebCore.RenderLayerBacking.modelProcessEnabledForSwift() && destroyGraphicsLayer(.ContentsContainment) {
                layerChanged = true
                requiredGraphicsLayer(.Primary).setAppliesPageScale(true)
            }
        }

        #if ENABLE_MODEL_PROCESS
        if updateContentsContainmentLayer() {
            layerChanged = true
        }
        #endif

        return layerChanged
    }

    #if ENABLE_MODEL_PROCESS
    @cxx
    @implementation
    func updateContentsContainmentLayer() -> Bool {
        #if USE_SYSTEM_PREVIEW
        let needsContainment = graphicsLayerForSwift(.Background) != nil || systemPreviewBadgeLayerForSwift() != nil
        #else
        let needsContainment = graphicsLayerForSwift(.Background) != nil
        #endif
        var layerChanged = false
        if needsContainment {
            if graphicsLayerForSwift(.ContentsContainment) == nil {
                _ = createGraphicsLayer(.ContentsContainment, .Normal, 0)
                requiredGraphicsLayer(.ContentsContainment).setAppliesPageScale(true)
                requiredGraphicsLayer(.Primary).setAppliesPageScale(false)
                layerChanged = true
            }
        } else if destroyGraphicsLayer(.ContentsContainment) {
            layerChanged = true
            requiredGraphicsLayer(.Primary).setAppliesPageScale(true)
        }
        return layerChanged
    }
    #endif

    @cxx
    @implementation
    public func updateTransformFlatteningLayer(_ compositingAncestor: WebCore.RenderLayer?) -> Bool {
        var needsFlatteningLayer = false
        // If our parent layer has preserve-3d or perspective, and it's not our DOM parent, then we need a flattening layer to block that
        // from being applied in 3d.
        if ancestorLayerWillCombineTransform(compositingAncestor) && !m_owningLayer.ancestorLayerIsDOMParent(compositingAncestor) {
            needsFlatteningLayer = true
        }

        var layerChanged = false
        if needsFlatteningLayer {
            if transformFlatteningLayer() == nil {
                _ = createGraphicsLayer(.TransformFlattening, .Normal, 0)
                layerChanged = true
            }
        } else if destroyGraphicsLayer(.TransformFlattening) {
            layerChanged = true
        }

        return layerChanged
    }

    @cxx
    @implementation
    public func updateViewportConstrainedSublayers(_ sublayers: WebCore.ViewportConstrainedSublayers) -> Bool {
        var layerChanged = false

        var needsAnchorLayer = false
        var needsClippingLayer = false
        switch sublayers {
        case .None:
            break
        case .ClippingAndAnchor:
            needsClippingLayer = true
            needsAnchorLayer = true
        case .Anchor:
            needsAnchorLayer = true
        @unknown default:
            break
        }

        if needsAnchorLayer {
            if graphicsLayerForSwift(.ViewportAnchor) == nil {
                _ = createGraphicsLayer(.ViewportAnchor, .Structural, 0)
                layerChanged = true
            }
        } else if destroyGraphicsLayer(.ViewportAnchor) {
            layerChanged = true
        }

        if needsClippingLayer {
            if graphicsLayerForSwift(.ViewportClipping) == nil {
                _ = createGraphicsLayer(.ViewportClipping, .Normal, 0)
                graphicsLayerForSwift(.ViewportClipping)!.setMasksToBounds(true)
                layerChanged = true
            }
        } else if destroyGraphicsLayer(.ViewportClipping) {
            layerChanged = true
        }

        return layerChanged
    }

    // Returns true if the layer changed.
    @cxx
    @implementation
    public func updateDescendantClippingLayer(_ needsDescendantClip: Bool) -> Bool {
        var layersChanged = false

        if needsDescendantClip {
            if childContainmentLayer() == nil && !m_isFrameLayerWithTiledBacking {
                _ = createGraphicsLayer(.ChildClipping, .Normal, 0)
                childContainmentLayer()!.setMasksToBounds(true)
                childContainmentLayer()!.setContentsRectClipsDescendants(true)
                layersChanged = true
            }
        } else if hasClippingLayer() {
            _ = destroyGraphicsLayer(.ChildClipping)
            layersChanged = true
        }

        return layersChanged
    }

    @cxx
    @implementation
    public func updateOverflowControlsLayers(
        _ needsHorizontalScrollbarLayer: Bool,
        _ needsVerticalScrollbarLayer: Bool,
        _ needsScrollCornerLayer: Bool
    ) -> Bool {
        func createOrDestroyLayer(_ name: WebCore.RenderLayerBacking.GraphicsLayerName, _ needLayer: Bool, _ drawsContent: Bool) -> Bool {
            if needLayer == (graphicsLayerForSwift(name) != nil) {
                return false
            }

            if needLayer {
                _ = createGraphicsLayer(name, .Normal, 0)
                let layer = graphicsLayerForSwift(name)!
                if drawsContent {
                    layer.setAllowsBackingStoreDetaching(false)
                    layer.setAllowsTiling(false)
                } else {
                    layer.setPaintingPhase(WebCore.GraphicsLayerPaintingPhases())
                    layer.setDrawsContent(false)
                }
            } else {
                _ = destroyGraphicsLayer(name)
            }
            return true
        }

        var layersChanged = createOrDestroyLayer(
            .OverflowControlsContainer,
            needsHorizontalScrollbarLayer || needsVerticalScrollbarLayer || needsScrollCornerLayer,
            false
        )

        let horizontalScrollbarLayerChanged = createOrDestroyLayer(.HorizontalScrollbar, needsHorizontalScrollbarLayer, true)
        layersChanged = layersChanged || horizontalScrollbarLayerChanged

        let verticalScrollbarLayerChanged = createOrDestroyLayer(.VerticalScrollbar, needsVerticalScrollbarLayer, true)
        layersChanged = layersChanged || verticalScrollbarLayerChanged

        let scrollCornerLayerChanged = createOrDestroyLayer(.ScrollCorner, needsScrollCornerLayer, true)
        layersChanged = layersChanged || scrollCornerLayerChanged

        if horizontalScrollbarLayerChanged {
            scrollableAreaScrollbarLayerDidChange(.Horizontal)
        }
        if verticalScrollbarLayerChanged {
            scrollableAreaScrollbarLayerDidChange(.Vertical)
        }

        return layersChanged
    }

    var filterAnimationOutsetsValue: WebCore.IntOutsets {
        m_filterAnimationOutsets
    }

    fileprivate func scrollableAreaScrollbarLayerDidChange(_ orientation: WebCore.ScrollbarOrientation) {
        if let scrollingCoordinator = m_owningLayer.page().scrollingCoordinator(),
            let scrollableArea = m_owningLayer.scrollableArea()
        {
            WebCore.notifyScrollableAreaScrollbarLayerDidChange(
                scrollingCoordinator,
                scrollableArea,
                orientation
            )
        }
    }

    @cxx
    @implementation
    public func clearOverflowControlsLayers() {
        _ = destroyGraphicsLayer(.OverflowControlsContainer)
        _ = destroyGraphicsLayer(.HorizontalScrollbar)
        _ = destroyGraphicsLayer(.VerticalScrollbar)
        _ = destroyGraphicsLayer(.ScrollCorner)
    }

    @cxx
    @implementation
    public func positionOverflowControlsLayers() {
        guard let scrollableArea = m_owningLayer.scrollableArea(), scrollableArea.hasScrollbars() else {
            return
        }
        // FIXME: Should do device-pixel snapping.
        let box = renderBox()!
        let borderBox = WebCore.snappedIntRect(box.borderBoxRect())

        // The overflow controls container is positioned using the paddingBoxRectIncludingScrollbar.
        let paddingBox = WebCore.snappedIntRect(box.paddingBoxRectIncludingScrollbar())
        let paddingBoxInset = paddingBox.location() - borderBox.location()

        func positionScrollbarLayer(_ layer: WebCore.GraphicsLayer, _ scrollbarRect: WebCore.IntRect) {
            layer.setPosition(WebCore.FloatPoint(scrollbarRect.location() - paddingBoxInset))
            layer.setSize(WebCore.FloatSize(scrollbarRect.size()))
            if layer.usesContentsLayer() {
                let barRect = WebCore.IntRect(WebCore.IntPoint(), scrollbarRect.size())
                layer.setContentsRect(WebCore.FloatRect(barRect))
                layer.setContentsClippingRect(WebCore.FloatRoundedRect(WebCore.FloatRect(barRect), WebCore.CornerRadii()))
            }
        }

        // These rects are relative to the borderBoxRect.
        let rects = scrollableArea.overflowControlsRects()
        if let layer = graphicsLayerForSwift(.HorizontalScrollbar) {
            positionScrollbarLayer(layer, rects.horizontalScrollbar)
            layer.setDrawsContent(scrollableArea.horizontalScrollbar() != nil && !layer.usesContentsLayer())
        }

        if let layer = graphicsLayerForSwift(.VerticalScrollbar) {
            positionScrollbarLayer(layer, rects.verticalScrollbar)
            layer.setDrawsContent(scrollableArea.verticalScrollbar() != nil && !layer.usesContentsLayer())
        }

        if let layer = graphicsLayerForSwift(.ScrollCorner) {
            let cornerRect = rects.scrollCornerOrResizerRect()
            layer.setPosition(WebCore.FloatPoint(cornerRect.location() - paddingBoxInset))
            layer.setSize(WebCore.FloatSize(cornerRect.size()))
            layer.setDrawsContent(!cornerRect.isEmpty())
        }
    }

    @cxx
    @implementation
    public func updateScrollingLayers(_ needsScrollingLayers: Bool) -> Bool {
        if needsScrollingLayers == (graphicsLayerForSwift(.ScrollContainer) != nil) {
            return false
        }

        if graphicsLayerForSwift(.ScrollContainer) == nil {
            // Outer layer which corresponds with the scroll view. This never paints content.
            _ = createGraphicsLayer(.ScrollContainer, .ScrollContainer, 0)
            let container = requiredGraphicsLayer(.ScrollContainer)
            container.setPaintingPhase(WebCore.GraphicsLayerPaintingPhases())
            container.setDrawsContent(false)
            container.setMasksToBounds(true)

            // Inner layer which renders the content that scrolls.
            _ = createGraphicsLayer(.ScrolledContents, .ScrolledContents, 0)
            let contents = requiredGraphicsLayer(.ScrolledContents)
            contents.setDrawsContent(true)
            contents.setAnchorPoint(WebCore.FloatPoint3D())
            container.addChildForSwift(contents)
        } else {
            compositor().willRemoveScrollingLayerWithBacking(self)

            willDestroyLayer(graphicsLayerForSwift(.ScrollContainer))
            willDestroyLayer(graphicsLayerForSwift(.ScrolledContents))

            clearGraphicsLayer(.ScrollContainer, true)
            clearGraphicsLayer(.ScrolledContents, true)
        }

        if graphicsLayerForSwift(.ScrollContainer) != nil {
            compositor().didAddScrollingLayer(m_owningLayer)
        }

        return true
    }

    @cxx
    @implementation
    public func didConstruct(_ requiresFullscreenBackdropLayer: Bool) {
        if m_owningLayer.isRenderViewLayer() {
            m_isMainFrameRenderViewLayer = renderer().frame().isMainFrame()
            m_isRootFrameRenderViewLayer = renderer().frame().isRootFrame()
        }

        createPrimaryGraphicsLayer()
        setRequiresBackgroundLayer(requiresFullscreenBackdropLayer)

        if let tiledBacking = tiledBacking() {
            tiledBacking.setIsInWindow(renderer().page().isInWindow())

            if m_isFrameLayerWithTiledBacking {
                tiledBacking.setScrollingPerformanceTestingEnabled(renderer().settings().scrollingPerformanceTestingEnabled())
                adjustTiledBackingCoverage()
            }
        }

        m_owningLayer.setAncestorsHaveDescendantNeedingEventRegionUpdate()
    }

    /// Tears down owned graphics layers and detaches from the scrolling coordinator when destroyed.
    @cxx
    @implementation
    public func didDestroy(_ owningLayerHandle: UInt64) {
        // Note that m_owningLayer->backing() is null here.
        clearAncestorClippingStack()
        _ = updateDescendantClippingLayer(false)
        clearOverflowControlsLayers()
        _ = updateForegroundLayer(false)
        tearDownSVGSegmentLayers(owningLayerHandle)
        _ = updateBackgroundLayer(false)
        _ = updateMaskingLayer(false, false)
        _ = updateScrollingLayers(false)

        assert(!hasAnyScrollingNodeID())

        destroyGraphicsLayers(owningLayerHandle)
    }

    fileprivate func createPrimaryGraphicsLayer() {
        _ = createGraphicsLayer(.Primary, m_isFrameLayerWithTiledBacking ? .PageTiledBacking : .Normal, 0)

        if m_isFrameLayerWithTiledBacking {
            _ = createGraphicsLayer(.PageTiledBackingContainment, .Normal, 0)
            guard let containmentLayer = childContainmentLayer() else {
                preconditionFailure()
            }
            requiredGraphicsLayer(.Primary).addChildForSwift(containmentLayer)
        }

        #if !WTF_PLATFORM_IOS_FAMILY
        if m_isMainFrameRenderViewLayer {
            var ignoredColor = WebCore.Color()
            requiredGraphicsLayer(.Primary).setContentsOpaque(!compositor().viewHasTransparentBackgroundForSwift(&ignoredColor))
        }
        #endif
        updateAppliesPageScale()

        if WebCore.RenderLayerBacking.usesCAForSwift() && !compositor().acceleratedDrawingEnabled() && renderer().isRenderHTMLCanvas() {
            if canvasShouldAccelerate() {
                requiredGraphicsLayer(.Primary).setAcceleratesDrawing(true)
            }
        }
        updateOpacity()
        updateTransform()
        updateFilters(renderer()[.Style])
        updateBackdropFilters(renderer()[.Style])
        #if canImport(Darwin) // HAVE(CORE_MATERIAL)
        updateAppleVisualEffect(renderer()[.Style])
        #endif
        updateBackdropRoot()
        updateScreenCaptureProtection()
        updateIsHostedInSpatialPortalSceneForSwift()
        updateBlendMode()
        if WebCore.RenderLayerBacking.videoEnabledForSwift() {
            updateVideoGravity()
        }
        updateContentsScalingFilters()
    }

    fileprivate func destroyGraphicsLayers(_ owningLayerHandle: UInt64? = nil) {
        if graphicsLayerForSwift(.Primary) != nil {
            if requiredGraphicsLayer(.Primary).hasContentsDisplayDelegate() {
                clearCanvasContentsFromLayer()
            }
            requiredGraphicsLayer(.Primary).setMaskLayerForSwift(nil)
            requiredGraphicsLayer(.Primary).setReplicatedByLayerForSwift(nil)
            willDestroyLayer(graphicsLayerForSwift(.Primary))
        }

        clearGraphicsLayer(.Mask, false)

        if clippingStack(.Ancestor) != nil {
            removeClippingStackLayers(.Ancestor)
        }

        if clippingStack(.OverflowControlsHost) != nil {
            removeClippingStackLayers(.OverflowControlsHost)
        }

        clearGraphicsLayer(.TransformFlattening, true)
        clearGraphicsLayer(.ViewportAnchor, true)
        clearGraphicsLayer(.ViewportClipping, true)
        clearGraphicsLayer(.ContentsContainment, true)
        clearGraphicsLayer(.Foreground, true)
        tearDownSVGSegmentLayers(owningLayerHandle)
        clearGraphicsLayer(.Background, true)
        clearGraphicsLayer(.ChildClipping, true)
        clearGraphicsLayer(.ScrollContainer, true)
        clearGraphicsLayer(.ScrolledContents, true)
        unparentAndClearSystemPreviewLayers()
        clearGraphicsLayer(.Primary, true)
    }

    @cxx
    @implementation
    public func updateInternalHierarchy() {
        // The foreground layer has to be inserted in the correct order with child layers,
        // so it's not inserted here.
        var lastClippingLayer: WebCore.GraphicsLayer? = nil
        if let ancestorStack = clippingStack(.Ancestor) {
            connectClippingStackLayers(.Ancestor)
            // The stack is not empty here, so this cannot overflow.
            lastClippingLayer = ancestorStack.entryParentForSublayers(ancestorStack.entryCount() &- 1)
        }

        var orderedLayers: [WebCore.GraphicsLayer] = []

        if let lastClippingLayer {
            orderedLayers.append(lastClippingLayer)
        }

        if let viewportClipping = graphicsLayerForSwift(.ViewportClipping) {
            orderedLayers.append(viewportClipping)
        }

        if let viewportAnchor = graphicsLayerForSwift(.ViewportAnchor) {
            orderedLayers.append(viewportAnchor)
        }

        // Insert the system-preview wrapper above the contents containment so the badge layer (added
        // as a sibling below) composites in front of the model's separated portal subtree.
        if let systemPreviewWrapper = systemPreviewWrapperLayerForSwift() {
            orderedLayers.append(systemPreviewWrapper)
        }

        if let containment = graphicsLayerForSwift(.ContentsContainment) {
            containment.removeAllChildren()

            if let background = graphicsLayerForSwift(.Background) {
                containment.addChildForSwift(background)
            }

            // The loop below will add a second child to the contents containment layer.
            orderedLayers.append(containment)
        }

        orderedLayers.append(requiredGraphicsLayer(.Primary))

        // The transform flattening layer is outside the clipping stack, so we need
        // to make sure we add the first layer in the clipping stack as its child.
        if let flattening = transformFlatteningLayer() {
            if lastClippingLayer != nil {
                guard let firstClippingLayer = clippingStack(.Ancestor)?.entryLayer(0, .Clipping) else {
                    preconditionFailure()
                }
                flattening.addChildForSwift(firstClippingLayer)
            } else {
                flattening.addChildForSwift(orderedLayers[0])
            }
        }

        if let childContainment = childContainmentLayer() {
            orderedLayers.append(childContainment)
        }

        if let scrollContainer = graphicsLayerForSwift(.ScrollContainer) {
            orderedLayers.append(scrollContainer)
        }

        var previousLayer: WebCore.GraphicsLayer? = nil
        for layer in orderedLayers {
            if let previousLayer {
                previousLayer.addChildForSwift(layer)
            }

            previousLayer = layer
        }

        // Add the badge as the topmost child of the wrapper, after the loop has already parented
        // the contents containment layer (or the primary layer) under the wrapper. The badge therefore
        // composites in front of the model subtree.
        if let systemPreviewWrapper = systemPreviewWrapperLayerForSwift(), let systemPreviewBadge = systemPreviewBadgeLayerForSwift() {
            systemPreviewWrapper.addChildForSwift(systemPreviewBadge)
        }

        // The clip for child layers does not include space for overflow controls, so they exist as
        // siblings of the clipping layer if we have one. Normal children of this layer are set as
        // children of the clipping layer.
        if let overflowControls = graphicsLayerForSwift(.OverflowControlsContainer) {
            if let horizontalScrollbar = graphicsLayerForSwift(.HorizontalScrollbar) {
                overflowControls.addChildForSwift(horizontalScrollbar)
            }

            if let verticalScrollbar = graphicsLayerForSwift(.VerticalScrollbar) {
                overflowControls.addChildForSwift(verticalScrollbar)
            }

            if let scrollCorner = graphicsLayerForSwift(.ScrollCorner) {
                overflowControls.addChildForSwift(scrollCorner)
            }

            // The overflow controls container may get reparented later.
            requiredGraphicsLayer(.Primary).addChildForSwift(overflowControls)
        }
    }

    @cxx
    @implementation
    public func updateMaskingLayer(_ hasMask: Bool, _ hasClipPath: Bool) -> Bool {
        var layerChanged = false
        if hasMask || hasClipPath {
            var maskPhases = WebCore.GraphicsLayerPaintingPhases()
            if hasMask {
                maskPhases = WebCore.GraphicsLayerPaintingPhases(.Mask)
            }

            func shouldAddClipPathPaintingPhase() -> Bool {
                if !hasClipPath {
                    return false
                }

                // If we have a mask, we need to paint the combined clip-path and mask into the mask layer.
                if hasMask {
                    return true
                }

                if clipPathIsReferencePath() {
                    return true
                }

                if !WebCore.GraphicsLayer.supportsLayerType(.Shape) {
                    return true
                }

                return false
            }
            if shouldAddClipPathPaintingPhase() {
                maskPhases.add(WebCore.GraphicsLayerPaintingPhases(.ClipPath))
            }

            let paintsContent = !maskPhases.isEmpty()
            let requiredLayerType: WebCore.GraphicsLayerType = paintsContent ? .Normal : .Shape
            if maskLayer() != nil && maskLayer()!.type() != requiredLayerType {
                requiredGraphicsLayer(.Primary).setMaskLayerForSwift(nil)
                willDestroyLayer(maskLayer())
                clearGraphicsLayer(.Mask, false)
            }

            if maskLayer() == nil {
                _ = createGraphicsLayer(.Mask, requiredLayerType, 0)
                layerChanged = true
                requiredGraphicsLayer(.Primary).setMaskLayerForSwift(maskLayer())
                // We need a geometry update to size the new mask layer.
                m_owningLayer.setNeedsCompositingGeometryUpdate()
            }
            maskLayer()!.setDrawsContent(paintsContent)
            maskLayer()!.setPaintingPhase(maskPhases)
        } else if maskLayer() != nil {
            requiredGraphicsLayer(.Primary).setMaskLayerForSwift(nil)
            willDestroyLayer(maskLayer())
            clearGraphicsLayer(.Mask, false)
            layerChanged = true
        }

        return layerChanged
    }

    @cxx
    @implementation
    public func setBackgroundLayerPaintsFixedRootBackground(_ backgroundLayerPaintsFixedRootBackground: Bool) {
        if backgroundLayerPaintsFixedRootBackground == m_backgroundLayerPaintsFixedRootBackground {
            return
        }

        m_backgroundLayerPaintsFixedRootBackground = backgroundLayerPaintsFixedRootBackground

        if m_backgroundLayerPaintsFixedRootBackground {
            assert(m_isFrameLayerWithTiledBacking)
            renderer().view().frameView().removeSlowRepaintObject(renderer().view().rendererForRootBackground()!)
        }
    }

    @cxx
    @implementation
    public func setRequiresBackgroundLayer(_ requiresBackgroundLayer: Bool) {
        if requiresBackgroundLayer == m_requiresBackgroundLayer {
            return
        }

        m_requiresBackgroundLayer = requiresBackgroundLayer
        m_owningLayer.setNeedsCompositingConfigurationUpdate()
    }

    @cxx
    @implementation
    public func requiresLayerForScrollbar(_ scrollbar: WebCore.Scrollbar?) -> Bool {
        guard let scrollbar else {
            return false
        }
        #if !(os(iOS) || os(tvOS) || os(watchOS) || os(visionOS)) // !PLATFORM(IOS_FAMILY)
        return scrollbar.isOverlayScrollbar() || renderer().settings().asyncOverflowScrollingEnabled()
        #else
        return scrollbar.isOverlayScrollbar()
        #endif
    }

    @cxx
    @implementation
    public func requiresHorizontalScrollbarLayer() -> Bool {
        if let scrollableArea = m_owningLayer.scrollableArea() {
            return requiresLayerForScrollbar(scrollableArea.horizontalScrollbar())
        }
        return false
    }

    @cxx
    @implementation
    public func requiresVerticalScrollbarLayer() -> Bool {
        if let scrollableArea = m_owningLayer.scrollableArea() {
            return requiresLayerForScrollbar(scrollableArea.verticalScrollbar())
        }
        return false
    }

    @cxx
    @implementation
    public func requiresScrollCornerLayer() -> Bool {
        if m_owningLayer.renderer().asRenderBox() == nil {
            return false
        }

        guard let scrollableArea = m_owningLayer.scrollableArea() else {
            return false
        }

        let cornerRect = scrollableArea.overflowControlsRects().scrollCornerOrResizerRect()
        if cornerRect.isEmpty() {
            return false
        }

        let verticalScrollbar = scrollableArea.verticalScrollbar()
        let scrollbar = verticalScrollbar != nil ? verticalScrollbar : scrollableArea.horizontalScrollbar()
        return requiresLayerForScrollbar(scrollbar)
    }

    @cxx
    @implementation
    public func compositingOpacity(_ rendererOpacity: Float) -> Float {
        var finalOpacity = rendererOpacity

        var current = m_owningLayer.stackingContext()
        while let layer = current {
            // If we found a compositing layer, we want to compute opacity
            // relative to it. So we can break here.
            if layer.isComposited() {
                break
            }

            finalOpacity *= layer.renderer().opacity()
            current = layer.stackingContext()
        }

        return finalOpacity
    }
}

private func ancestorLayerWillCombineTransform(_ compositingAncestor: WebCore.RenderLayer?) -> Bool {
    guard let compositingAncestor else {
        return false
    }

    let renderer = compositingAncestor.renderer()
    return renderer[.Style].usedTransformStyle3D() == .Preserve3D || !renderer[.Style].perspectiveIsNone()
}

// MARK: - Ancestor clipping stacks and scrolling nodes

extension WebCore.RenderLayerBacking {
    @cxx
    @implementation
    public func ensureClippingStackLayers(_ stackName: WebCore.RenderLayerBacking.ClippingStackName) {
        guard let stack = clippingStack(stackName) else {
            return
        }
        for index in 0..<stack.entryCount() {
            if stack.entryLayer(index, .Clipping) == nil {
                createClippingStackEntryLayer(stackName, index, .Clipping)
                guard let clippingLayer = stack.entryLayer(index, .Clipping) else {
                    preconditionFailure()
                }
                clippingLayer.setMasksToBounds(true)
                clippingLayer.setPaintingPhase(WebCore.GraphicsLayerPaintingPhases())
            }

            if clippingStackEntryNeedsShapeMask(stackName, index) {
                if stack.entryLayer(index, .ShapeMask) == nil {
                    createClippingStackEntryLayer(stackName, index, .ShapeMask)
                    guard let clippingLayer = stack.entryLayer(index, .Clipping) else {
                        preconditionFailure()
                    }
                    clippingLayer.setMaskLayerForSwift(stack.entryLayer(index, .ShapeMask))
                }
            } else if stack.entryLayer(index, .ShapeMask) != nil {
                guard let clippingLayer = stack.entryLayer(index, .Clipping) else {
                    preconditionFailure()
                }
                clippingLayer.setMaskLayerForSwift(nil)
                stack.unparentAndClearLayer(index, .ShapeMask)
            }

            if stack.entryIsOverflowScroll(index) {
                if stack.entryLayer(index, .Scrolling) == nil {
                    createClippingStackEntryLayer(stackName, index, .Scrolling)
                }
            } else if stack.entryLayer(index, .Scrolling) != nil {
                stack.unparentAndClearLayer(index, .Scrolling)
            }
        }
    }

    @cxx
    @implementation
    public func removeClippingStackLayers(_ stackName: WebCore.RenderLayerBacking.ClippingStackName) {
        guard let stack = clippingStack(stackName) else {
            return
        }
        for index in 0..<stack.entryCount() {
            if let clippingLayer = stack.entryLayer(index, .Clipping),
                stack.entryLayer(index, .ShapeMask) != nil
            {
                clippingLayer.setMaskLayerForSwift(nil)
            }
            stack.unparentAndClearLayer(index, .ShapeMask)
            stack.unparentAndClearLayer(index, .Clipping)
            stack.unparentAndClearLayer(index, .Scrolling)
        }
    }

    @cxx
    @implementation
    public func connectClippingStackLayers(_ stackName: WebCore.RenderLayerBacking.ClippingStackName) {
        guard let stack = clippingStack(stackName) else {
            preconditionFailure()
        }
        func connectEntryLayers(_ index: Int) {
            if let scrollingLayer = stack.entryLayer(index, .Scrolling) {
                guard let clippingLayer = stack.entryLayer(index, .Clipping) else {
                    preconditionFailure()
                }
                setChildrenOfGraphicsLayer(clippingLayer, [scrollingLayer])
            }
        }

        let count = stack.entryCount()
        precondition(count > 0)
        for index in 0..<(count - 1) {
            connectEntryLayers(index)

            guard let entryParentForSublayers = stack.entryParentForSublayers(index),
                let childLayer = stack.entryLayer(index + 1, .Clipping)
            else {
                preconditionFailure()
            }
            setChildrenOfGraphicsLayer(entryParentForSublayers, [childLayer])
        }

        connectEntryLayers(count - 1)
        guard let lastParentForSublayers = stack.entryParentForSublayers(count - 1) else {
            preconditionFailure()
        }
        lastParentForSublayers.removeAllChildren()
    }

    @inline(never)
    private func hasClippingStackForSwift(_ stackName: WebCore.RenderLayerBacking.ClippingStackName) -> Bool {
        clippingStack(stackName) != nil
    }

    @inline(never)
    private func unparentClippingStackLayersForDestroy(_ stackName: WebCore.RenderLayerBacking.ClippingStackName) -> Bool {
        guard let stack = clippingStack(stackName) else {
            return false
        }
        for index in 0..<stack.entryCount() {
            stack.unparentAndClearLayer(index, .Clipping)
            stack.unparentAndClearLayer(index, .Scrolling)
        }
        return true
    }

    // Returns true if the layer changed.
    @cxx
    @implementation
    public func updateAncestorClipping(_ needsAncestorClip: Bool, _ compositingAncestor: WebCore.RenderLayer?) -> Bool {
        var layersChanged = false

        if needsAncestorClip {
            if compositor().updateAncestorClippingStack(m_owningLayer, compositingAncestor) {
                if hasClippingStackForSwift(.Ancestor) {
                    ensureClippingStackLayers(.Ancestor)
                }

                layersChanged = true
            }
        } else if hasClippingStackForSwift(.Ancestor) {
            clearClippingStack(.Ancestor)

            if hasClippingStackForSwift(.OverflowControlsHost) {
                clearClippingStack(.OverflowControlsHost)
            }

            layersChanged = true
        }

        return layersChanged
    }

    fileprivate func clearAncestorClippingStack() {
        if unparentClippingStackLayersForDestroy(.Ancestor) {
            destroyClippingStack(.Ancestor)
        }
        if unparentClippingStackLayersForDestroy(.OverflowControlsHost) {
            destroyClippingStack(.OverflowControlsHost)
        }
    }

    @cxx
    @implementation
    public func detachFromScrollingCoordinator(_ roles: WebCore.ScrollCoordinationRoles) {
        if !hasAnyScrollingNodeID() {
            return
        }

        // The owning layer may be being destroyed (willBeDestroyed()): reading m_owningLayer would retain it.
        guard let scrollingCoordinator = renderer().page().scrollingCoordinator() else {
            return
        }

        if roles.contains(.Scrolling) && scrollingNodeIDForRole(.Scrolling).value != nil {
            scrollingCoordinator.unparentChildrenAndDestroyNode(scrollingNodeIDForRole(.Scrolling))
            m_scrollingNodeID = .init()

            #if os(macOS) || ENABLE_SCROLLING_THREAD // ENABLE(SCROLLING_THREAD)
            graphicsLayerForSwift(.ScrollContainer)?.setScrollingNodeID(.init())
            graphicsLayerForSwift(.HorizontalScrollbar)?.setScrollingNodeID(.init())
            graphicsLayerForSwift(.VerticalScrollbar)?.setScrollingNodeID(.init())
            graphicsLayerForSwift(.ScrollCorner)?.setScrollingNodeID(.init())
            #endif
        }

        if roles.contains(.ScrollingProxy), let ancestorStack = clippingStack(.Ancestor) {
            ancestorStack.detachFromScrollingCoordinator(compositor())
        }

        if roles.contains(.FrameHosting) && scrollingNodeIDForRole(.FrameHosting).value != nil {
            scrollingCoordinator.unparentChildrenAndDestroyNode(scrollingNodeIDForRole(.FrameHosting))
            m_frameHostingNodeID = .init()
        }

        if roles.contains(.PluginHosting) && scrollingNodeIDForRole(.PluginHosting).value != nil {
            scrollingCoordinator.unparentChildrenAndDestroyNode(scrollingNodeIDForRole(.PluginHosting))
            m_pluginHostingNodeID = .init()
        }

        if roles.contains(.ViewportConstrained) && scrollingNodeIDForRole(.ViewportConstrained).value != nil {
            scrollingCoordinator.unparentChildrenAndDestroyNode(scrollingNodeIDForRole(.ViewportConstrained))
            m_viewportConstrainedNodeID = .init()
        }

        if roles.contains(.Positioning) && scrollingNodeIDForRole(.Positioning).value != nil {
            scrollingCoordinator.unparentChildrenAndDestroyNode(scrollingNodeIDForRole(.Positioning))
            m_positioningNodeID = .init()
            #if os(macOS) || ENABLE_SCROLLING_THREAD // ENABLE(SCROLLING_THREAD)
            requiredGraphicsLayer(.Primary).setScrollingNodeID(.init())
            #endif
        }
    }

    @cxx
    @implementation
    public func setScrollingNodeIDForRole(_ nodeID: WebCore.ScrollingNodeID, _ role: WebCore.ScrollCoordinationRole) {
        switch role {
        case .Scrolling:
            m_scrollingNodeID = .init(nodeID)
            #if os(macOS) || ENABLE_SCROLLING_THREAD // ENABLE(SCROLLING_THREAD)
            graphicsLayerForSwift(.ScrollContainer)?.setScrollingNodeID(scrollingNodeIDForRole(.Scrolling))
            graphicsLayerForSwift(.HorizontalScrollbar)?.setScrollingNodeID(scrollingNodeIDForRole(.Scrolling))
            graphicsLayerForSwift(.VerticalScrollbar)?.setScrollingNodeID(scrollingNodeIDForRole(.Scrolling))
            graphicsLayerForSwift(.ScrollCorner)?.setScrollingNodeID(scrollingNodeIDForRole(.Scrolling))
            #endif
        case .ScrollingProxy:
            // These node IDs are stored in the ancestor clipping stack.
            assertionFailure()
        case .FrameHosting:
            m_frameHostingNodeID = .init(nodeID)
        case .PluginHosting:
            m_pluginHostingNodeID = .init(nodeID)
        case .ViewportConstrained:
            m_viewportConstrainedNodeID = .init(nodeID)
        case .Positioning:
            m_positioningNodeID = .init(nodeID)
            #if os(macOS) || ENABLE_SCROLLING_THREAD // ENABLE(SCROLLING_THREAD)
            requiredGraphicsLayer(.Primary).setScrollingNodeID(scrollingNodeIDForRole(.Positioning))
            #endif
        @unknown default:
            break
        }
    }
}

private func setChildrenOfGraphicsLayer(_ parent: WebCore.GraphicsLayer, _ children: [WebCore.GraphicsLayer]) {
    var childList = WebCore.GraphicsLayerChildList()
    for child in children {
        childList.append(child)
    }
    childList.setAsChildrenOf(parent)
}

// MARK: - Tiled backing

private func coverage(_ value: Int) -> WebCore.TiledBacking.TileCoverage {
    WebCore.TiledBacking.TileCoverage(value)
}

extension WebCore.RenderLayerBacking {
    private func computePageTiledBackingCoverage() -> WebCore.TiledBacking.TileCoverage {
        // If the page is non-visible, don't incur the cost of keeping extra tiles for scrolling.
        if !m_owningLayer.page().isVisible() {
            return coverage(WebCore.TiledBacking.CoverageForVisibleArea)
        }

        let frameView = m_owningLayer.renderer().view().frameView()

        var tileCoverage = coverage(WebCore.TiledBacking.CoverageForVisibleArea)
        let useMinimalTilesDuringLiveResize = frameView.inLiveResize()
        if frameView.speculativeTilingEnabled() && !useMinimalTilesDuringLiveResize {
            let clipsToExposedRect = frameView.viewExposedRect().value != nil
            if frameView.horizontalScrollbarMode() != .AlwaysOff || clipsToExposedRect {
                tileCoverage |= coverage(WebCore.TiledBacking.CoverageForHorizontalScrolling)
            }

            if frameView.verticalScrollbarMode() != .AlwaysOff || clipsToExposedRect {
                tileCoverage |= coverage(WebCore.TiledBacking.CoverageForVerticalScrolling)
            }
        }
        return tileCoverage
    }

    private func computeOverflowTiledBackingCoverage() -> WebCore.TiledBacking.TileCoverage {
        // If the page is non-visible, don't incur the cost of keeping extra tiles for scrolling.
        if !m_owningLayer.page().isVisible() {
            return coverage(WebCore.TiledBacking.CoverageForVisibleArea)
        }

        var tileCoverage = coverage(WebCore.TiledBacking.CoverageForVisibleArea)
        let useMinimalTilesDuringLiveResize = m_owningLayer.renderer().view().frameView().inLiveResize()
        if !useMinimalTilesDuringLiveResize {
            if let scrollableArea = m_owningLayer.scrollableArea() {
                if scrollableArea.hasScrollableHorizontalOverflow() {
                    tileCoverage |= coverage(WebCore.TiledBacking.CoverageForHorizontalScrolling)
                }

                if scrollableArea.hasScrollableVerticalOverflow() {
                    tileCoverage |= coverage(WebCore.TiledBacking.CoverageForVerticalScrolling)
                }
            }
        }
        return tileCoverage
    }
}

extension WebCore.RenderLayerBacking {
    @cxx
    @implementation
    public func adjustTiledBackingCoverage() {
        if m_isFrameLayerWithTiledBacking {
            requiredGraphicsLayer(.Primary).setTileCoverage(computePageTiledBackingCoverage())
        }

        if m_owningLayer.hasCompositedScrollableOverflow(), let scrolled = graphicsLayerForSwift(.ScrolledContents) {
            let tileCoverage = computeOverflowTiledBackingCoverage()
            scrolled.setTileCoverage(tileCoverage)
        }
    }

    @cxx
    @implementation
    public func setTiledBackingHasMargins(_ margins: WebCore.BoxSideSet) {
        if !m_isFrameLayerWithTiledBacking {
            return
        }

        tiledBacking()!.setHasMargins(margins.contains(.Top), margins.contains(.Bottom), margins.contains(.Left), margins.contains(.Right))
    }
}

// MARK: - GraphicsLayerClient

extension WebCore.RenderLayerBacking {
    @cxx
    @implementation
    public func tiledBackingUsageChanged(_ layer: WebCore.GraphicsLayer?, _ usingTiledBacking: Bool) {
        compositor().layerTiledBackingUsageChanged(layer, usingTiledBacking)
    }

    @cxx
    @implementation
    public func pageScaleFactor() -> Float {
        compositor().pageScaleFactor()
    }

    @cxx
    @implementation
    public func zoomedOutPageScaleFactor() -> Float {
        compositor().zoomedOutPageScaleFactor()
    }

    @cxx
    @implementation
    public func delegatesScaling() -> Bool {
        compositor().delegatesScaling()
    }

    @cxx
    @implementation
    public func enclosingFrameViewVisibleSize() -> WebCore.FloatSize {
        compositor().enclosingFrameViewVisibleSize()
    }

    @cxx
    @implementation
    public func deviceScaleFactor() -> Float {
        compositor().deviceScaleFactor()
    }

    @cxx
    @implementation
    public func pixelSnappingScaleFactor() -> Float {
        renderer().document().pixelSnappingScaleFactor()
    }

    @cxx
    @implementation
    public func contentsScaleMultiplierForNewTiles(_ layer: WebCore.GraphicsLayer?) -> Float {
        compositor().contentsScaleMultiplierForNewTiles(layer)
    }

    @cxx
    @implementation
    public func paintsOpaquelyAtNonIntegralScales(_: WebCore.GraphicsLayer?) -> Bool {
        m_isMainFrameRenderViewLayer
    }

    @cxx
    @implementation
    public func didChangePlatformLayerForLayer(_ layer: WebCore.GraphicsLayer?) {
        compositor().didChangePlatformLayerForLayer(m_owningLayer, layer)
    }

    @cxx
    @implementation
    public func shouldSkipLayerInDump(_ layer: WebCore.GraphicsLayer?, _ options: WebCore.LayerTreeAsTextOptionSet) -> Bool {
        if options.contains(.Debug) {
            return false
        }

        // Skip the root tile cache's flattening layer.
        return m_isMainFrameRenderViewLayer && layer != nil
            && WebCore.RenderLayerBacking.isSameGraphicsLayer(layer, childContainmentLayer())
    }

    @cxx
    @implementation
    public func shouldAggressivelyRetainTiles(_: WebCore.GraphicsLayer?) -> Bool {
        // Only the main frame TileController has enough information about in-window state to
        // correctly implement aggressive tile retention.
        if !m_isMainFrameRenderViewLayer {
            return false
        }

        return renderer().settings().aggressiveTileRetentionEnabled()
    }

    @cxx
    @implementation
    public func shouldTemporarilyRetainTileCohorts(_: WebCore.GraphicsLayer?) -> Bool {
        renderer().settings().temporaryTileCohortRetentionEnabled()
    }

    @cxx
    @implementation
    public func useGiantTiles() -> Bool {
        renderer().settings().useGiantTiles()
    }

    @cxx
    @implementation
    public func cssUnprefixedBackdropFilterEnabled() -> Bool {
        renderer().settings().cssUnprefixedBackdropFilterEnabled()
    }

    @cxx
    @implementation
    public func setNeedsFixedContainerEdgesUpdateIfNeeded() {
        if !m_owningLayer.isViewportConstrained() {
            return
        }

        setNeedsFixedContainerEdgesUpdateViaChromeClient()
    }

    /// Whether the owning compositor is currently flushing pending layer changes.
    @cxx
    @implementation
    public func isFlushingLayers() -> Bool {
        compositor().isFlushingLayers()
    }

    /// Whether the owning compositor is recording repaint rects.
    @cxx
    @implementation
    public func isTrackingRepaints() -> Bool {
        compositor().isTrackingRepaints()
    }

    #if WTF_PLATFORM_IOS_FAMILY
    /// Whether DumpRenderTree requires reporting the main-frame root layer as opaque.
    @cxx
    @implementation
    public func needsIOSDumpRenderTreeMainFrameRenderViewLayerIsAlwaysOpaqueHack(_ layer: borrowing WebCore.GraphicsLayer) -> Bool {
        if m_isMainFrameRenderViewLayer && WTF.CocoaApplication.isDumpRenderTree() {
            assert(!layer.contentsOpaque())
            return true
        }
        return false
    }
    #endif
}

// MARK: - Configuration

extension WebCore.RenderLayerBacking {
    @cxx
    @implementation
    public func updateConfigurationAfterStyleChange() {
        WebCore.RenderLayer.enterLayerFreeForbiddenScope()
        defer { WebCore.RenderLayer.leaveLayerFreeForbiddenScope() }
        updateConfigurationAfterStyleChangeInScope()
    }

    /// Updates the backing's structural graphics layers and returns whether the layer hierarchy changed.
    @cxx
    @implementation
    public func updateConfiguration(_ compositingAncestor: WebCore.RenderLayer?) -> Bool {
        WebCore.RenderLayer.enterLayerFreeForbiddenScope()
        defer { WebCore.RenderLayer.leaveLayerFreeForbiddenScope() }
        return updateConfigurationInScope(compositingAncestor)
    }

    /// Updates clipped bounds, draws-content flags, scrolling state, and registration after descendant backings update.
    @cxx
    @implementation
    public func updateAfterDescendants() {
        WebCore.RenderLayer.enterLayerFreeForbiddenScope()
        defer { WebCore.RenderLayer.leaveLayerFreeForbiddenScope() }
        updateAnimationExtent()
        updateAfterDescendantsInScope()
    }

    /// Updates whether each graphics layer draws painted content or composited image contents.
    @cxx
    @implementation
    public func updateDrawsContent() {
        WebCore.RenderLayer.enterLayerFreeForbiddenScope()
        defer { WebCore.RenderLayer.leaveLayerFreeForbiddenScope() }
        updateDrawsContentInScope()
    }

    // The body of updateConfiguration(), called inside its LayerFreeForbiddenScope.
    fileprivate func updateConfigurationInScope(_ compositingAncestor: WebCore.RenderLayer?) -> Bool {
        assert(!m_owningLayer.normalFlowListDirty())
        assert(!m_owningLayer.zOrderListsDirty())
        assert(!renderer().view().needsLayout())

        var layerConfigChanged = false
        let compositor = self.compositor()

        if updateTransformFlatteningLayer(compositingAncestor) {
            layerConfigChanged = true
        }

        if updateViewportConstrainedSublayers(compositor.viewportConstrainedSublayers(m_owningLayer, compositingAncestor)) {
            layerConfigChanged = true
        }

        setBackgroundLayerPaintsFixedRootBackground(compositor.needsFixedRootBackgroundLayer(m_owningLayer))

        if updateBackgroundLayer(m_backgroundLayerPaintsFixedRootBackground || m_requiresBackgroundLayer) {
            layerConfigChanged = true
        }

        // Page::delegatesScaling() is set at didCommitLoad, which can be after this backing was created. Has to
        // come after updateBackgroundLayer(), which decides whether there's a contents containment layer.
        updateAppliesPageScale()

        if updateForegroundLayer(compositor.needsContentsCompositingLayer(m_owningLayer)) {
            layerConfigChanged = true
        }

        // SVG overlay segment layers depend on which children composited this pass, so recompute after
        // foreground (the two are mutually exclusive for SVG, see updatePaintingPhases).
        if updateSVGSegmentLayers() {
            layerConfigChanged = true
        }

        if updateSystemPreviewBadgeLayerForSwift() {
            layerConfigChanged = true
        }

        var needsDescendantsClippingLayer = false
        let usesCompositedScrolling = m_owningLayer.hasCompositedScrollableOverflow()

        if usesCompositedScrolling {
            needsDescendantsClippingLayer = scrollContainerClipHasNonZeroRadii()
        } else {
            needsDescendantsClippingLayer = WebCore.RenderLayerCompositor.clipsCompositingDescendants(m_owningLayer)
        }

        if updateScrollingLayers(usesCompositedScrolling) {
            layerConfigChanged = true
        }

        if updateDescendantClippingLayer(needsDescendantsClippingLayer) {
            layerConfigChanged = true
        }

        if updateAncestorClipping(compositor.clippedByAncestor(m_owningLayer, compositingAncestor), compositingAncestor) {
            layerConfigChanged = true
        }

        if updateOverflowControlsLayers(requiresHorizontalScrollbarLayer(), requiresVerticalScrollbarLayer(), requiresScrollCornerLayer()) {
            layerConfigChanged = true
        }

        if layerConfigChanged {
            updateInternalHierarchy()
        }

        // RenderLayerCompositor::adjustOverflowScrollbarContainerLayers() may have reparented the overflowControlsContainer
        // in an earlier update, so always put it back here. We don't yet know if it will get reparented again.
        if let overflowControls = graphicsLayerForSwift(.OverflowControlsContainer),
            !WebCore.RenderLayerBacking.isSameGraphicsLayer(overflowControls.parent(), graphicsLayerForSwift(.Primary))
        {
            requiredGraphicsLayer(.Primary).addChildForSwift(overflowControls)
            // Ensure that we fix up the position of m_overflowControlsContainer.
            m_owningLayer.setNeedsCompositingGeometryUpdate()
        }

        // FIXME: Overlow controls need to be above the flattening layer?
        if let flatteningLayer = tileCacheFlatteningLayerForSwift() {
            let isChildOfPrimary = WebCore.RenderLayerBacking.isSameGraphicsLayer(
                flatteningLayer.parent(),
                graphicsLayerForSwift(.Primary)
            )
            if layerConfigChanged || !isChildOfPrimary {
                // FIXME: m_graphicsLayer children are clobbered in RenderLayerCompositor::updateBackingAndHierarchy(); this probably
                // doesn't work.
                requiredGraphicsLayer(.Primary).addChildForSwift(flatteningLayer)
            }
        }

        if updateMaskingLayer(renderer().hasMask(), renderer().hasClipPath()) {
            layerConfigChanged = true
        }

        updateReflectionLayer()

        var contentsInfo = PaintedContentsInfo()

        // Requires layout.
        if !m_owningLayer.isRenderViewLayer() {
            var didUpdateContentsRect = false
            updateDirectlyCompositedBoxDecorations(&contentsInfo, &didUpdateContentsRect)
        } else {
            updateRootLayerConfiguration()
        }

        // Requires layout.
        if contentsInfo.isDirectlyCompositedImage(self) {
            updateImageContents(&contentsInfo)
        }

        let unscaledBitmap = contentsInfo.isUnscaledBitmapOnly(self)
        if unscaledBitmap == requiredGraphicsLayer(.Primary).appliesDeviceScale() {
            requiredGraphicsLayer(.Primary).setAppliesDeviceScale(!unscaledBitmap)
            layerConfigChanged = true
        }

        let shouldPaintUsingCompositeCopy = unscaledBitmap && renderer().isRenderHTMLCanvas() && m_owningLayer.hasVisibleContent()
        if shouldPaintUsingCompositeCopy != m_shouldPaintUsingCompositeCopy {
            m_shouldPaintUsingCompositeCopy = shouldPaintUsingCompositeCopy
            requiredGraphicsLayer(.Primary).setShouldPaintUsingCompositeCopy(shouldPaintUsingCompositeCopy)
            layerConfigChanged = true
        }

        if updateContentsLayerForReplacedRenderer() {
            layerConfigChanged = true
        }

        // FIXME: Why do we do this twice?
        if compositor.attachWidgetContentLayersIfNecessaryForSwift(renderer()).layerHierarchyChanged {
            m_owningLayer.setNeedsCompositingGeometryUpdate()
            layerConfigChanged = true
        }

        #if os(visionOS) // HAVE(CORE_ANIMATION_SEPARATED_LAYERS)
        let clipsDescendants =
            WebCore.RenderLayerCompositor.hasCompositedWidgetContents(renderer())
            || WebCore.RenderLayerCompositor.isSeparated(renderer())
        updateSeparatedProperties()
        #else
        let clipsDescendants = WebCore.RenderLayerCompositor.hasCompositedWidgetContents(renderer())
        #endif
        if clipsDescendants {
            requiredGraphicsLayer(.Primary).setContentsRectClipsDescendants(true)
            updateContentsRects()
        }

        if updateBackdropRoot() {
            layerConfigChanged = true
        }

        updateScreenCaptureProtection()

        if layerConfigChanged {
            updatePaintingPhases()
        }

        return layerConfigChanged
    }

    // The body of updateConfigurationAfterStyleChange(), called inside its LayerFreeForbiddenScope.
    fileprivate func updateConfigurationAfterStyleChangeInScope() {
        _ = updateMaskingLayer(renderer().hasMask(), renderer().hasClipPath())

        updateReflectionLayer()

        // FIXME: do we care if opacity is animating?
        updateOpacity()
        updateFilters(renderer()[.Style])

        updateBackdropFilters(renderer()[.Style])
        #if canImport(Darwin) // HAVE(CORE_MATERIAL)
        updateAppleVisualEffect(renderer()[.Style])
        #endif
        _ = updateBackdropRoot()
        updateScreenCaptureProtection()
        updateBlendMode()
        updateContentsScalingFilters()

        if WebCore.RenderLayerBacking.videoEnabledForSwift() {
            updateVideoGravity()
        }
    }

    fileprivate func updateRootLayerConfiguration() {
        if !m_isFrameLayerWithTiledBacking {
            return
        }

        var backgroundColor = WebCore.Color()
        let viewIsTransparent = compositor().viewHasTransparentBackgroundForSwift(&backgroundColor)

        if m_backgroundLayerPaintsFixedRootBackground, let background = graphicsLayerForSwift(.Background) {
            if m_isMainFrameRenderViewLayer {
                background.setBackgroundColor(backgroundColor)
                background.setContentsOpaque(!viewIsTransparent)
            }

            requiredGraphicsLayer(.Primary).setBackgroundColor(WebCore.Color())
            requiredGraphicsLayer(.Primary).setContentsOpaque(false)
        } else if m_isMainFrameRenderViewLayer {
            requiredGraphicsLayer(.Primary).setBackgroundColor(backgroundColor)
            requiredGraphicsLayer(.Primary).setContentsOpaque(!viewIsTransparent)
        }
    }

    fileprivate func updatePaintingPhases() {
        // Phases for m_maskLayer are set elsewhere.
        var primaryLayerPhases = WebCore.GraphicsLayerPaintingPhases(.Background)
        primaryLayerPhases.add(WebCore.GraphicsLayerPaintingPhases(.Foreground))

        if let foreground = graphicsLayerForSwift(.Foreground) {
            var foregroundLayerPhases = WebCore.GraphicsLayerPaintingPhases(.Foreground)

            if graphicsLayerForSwift(.ScrolledContents) != nil {
                foregroundLayerPhases.add(WebCore.GraphicsLayerPaintingPhases(.OverflowContents))
            }

            foreground.setPaintingPhase(foregroundLayerPhases)
            primaryLayerPhases.remove(WebCore.GraphicsLayerPaintingPhases(.Foreground))
        }

        if let background = graphicsLayerForSwift(.Background) {
            background.setPaintingPhase(WebCore.GraphicsLayerPaintingPhases(.Background))
            primaryLayerPhases.remove(WebCore.GraphicsLayerPaintingPhases(.Background))
        }

        if let scrolledContents = graphicsLayerForSwift(.ScrolledContents) {
            var scrolledContentLayerPhases = WebCore.GraphicsLayerPaintingPhases(.OverflowContents)
            scrolledContentLayerPhases.add(WebCore.GraphicsLayerPaintingPhases(.CompositedScroll))
            if graphicsLayerForSwift(.Foreground) == nil {
                scrolledContentLayerPhases.add(WebCore.GraphicsLayerPaintingPhases(.Foreground))
            }
            scrolledContents.setPaintingPhase(scrolledContentLayerPhases)

            primaryLayerPhases.remove(WebCore.GraphicsLayerPaintingPhases(.Foreground))
            primaryLayerPhases.add(WebCore.GraphicsLayerPaintingPhases(.CompositedScroll))
        }

        requiredGraphicsLayer(.Primary).setPaintingPhase(primaryLayerPhases)

        // Overlay segment layers paint the foreground of their flat-list range. The primary graphics layer
        // keeps the Foreground phase (it paints the primary segment). Each layer's content is scoped by limiting its range,
        // not by removing a phase. A foreground layer and segments are never used together.
        assert(graphicsLayerForSwift(.Foreground) == nil || !hasSVGPaintOrderSegments())
        for index in 0..<svgSegmentCountForSwift() {
            svgSegmentLayerForSwift(index)?.setPaintingPhase(WebCore.GraphicsLayerPaintingPhases(.Foreground))
        }
    }
}

// MARK: - Bounds, anchor points and backdrop roots

private func floatRect(_ rect: WebCore.LayoutRect) -> WebCore.FloatRect {
    WebCore.FloatRect(rect.x().toFloat(), rect.y().toFloat(), rect.width().toFloat(), rect.height().toFloat())
}

private func layerOrAncestorIsTransformedOrUsingCompositedScrolling(_ layer: WebCore.RenderLayer) -> Bool {
    var current: WebCore.RenderLayer? = layer
    while let curr = current {
        if curr.isTransformed() || curr.hasCompositedScrollableOverflow() {
            return true
        }
        current = curr.parent()
    }

    return false
}

private func expandClipRectByFilterSamplingOutsets(_ clipRect: inout WebCore.LayoutRect, _ outsets: WebCore.IntOutsets) {
    // Preserve empty / infinite rects.
    if outsets.isZero() || clipRect.isEmpty() || clipRect.isInfinite() {
        return
    }
    clipRect.expand(WebCore.toLayoutBoxExtent(outsets))
}

extension WebCore.RenderLayerBacking {
    // Intersects clipRect with the clips that apply to the layer before the filters of its ancestors sample it, in rootLayer's
    // coordinates, and returns the outsets that the filters of the layer and its ancestors sample.
    fileprivate static func intersectClipsSampledByFilters(
        _ layer: WebCore.RenderLayer,
        _ rootLayer: WebCore.RenderLayer,
        _ clipRect: inout WebCore.LayoutRect
    ) -> WebCore.IntOutsets {
        var accumulatedOutsets = filterSamplingOutsetsSwift(layer)
        var pendingClipRoot: WebCore.RenderLayer? = nil
        let layerIsFixed = layer.renderer().isFixedPositioned()

        traverseRenderLayerAncestors(layer) { ancestorLayer, isContainingBlockChain, _ in
            let ancestorRenderer = ancestorLayer.renderer()
            if (layerIsFixed && ancestorRenderer.hasClip()) || (isContainingBlockChain && ancestorRenderer.hasClipOrNonVisibleOverflow()) {
                pendingClipRoot = ancestorLayer
            }

            let outsets = filterSamplingOutsetsSwift(ancestorLayer)
            if outsets.isZero() {
                return false
            }

            if let clipRoot = pendingClipRoot {
                // The clips from this layer up to and including clipRoot apply before the filter of ancestorLayer.
                let clipsBeforeFilter = layer.backgroundClipRect(
                    RenderLayerClipRectsContext(clipRoot, WebCore.AbsoluteClipRects, WebCore.RenderLayer.clipRectTemporaryOptionsForSwift())
                )
                if !clipsBeforeFilter.isInfinite() {
                    var rect = clipsBeforeFilter.rectValue()
                    rect.moveBy(clipRoot.convertToLayerCoords(rootLayer, WebCore.LayoutPoint(), WebCore.RenderLayer.AdjustForColumns))
                    expandClipRectByFilterSamplingOutsets(&rect, accumulatedOutsets)
                    clipRect.intersect(rect)
                }
                pendingClipRoot = nil
            }

            accumulatedOutsets = WebCore.RenderLayerBacking.accumulatedFilterSamplingOutsets(accumulatedOutsets, outsets)
            return false
        }

        return accumulatedOutsets
    }
}

private func backgroundRectForBox(_ box: WebCore.RenderBox, _ clip: WebCore.FillBox) -> WebCore.LayoutRect {
    switch clip {
    case .BorderBox:
        return box.borderBoxRect()
    case .PaddingBox:
        return box.paddingBoxRect()
    case .ContentBox:
        return box.contentBoxRect()
    default:
        break
    }

    assertionFailure()
    return WebCore.LayoutRect()
}

extension WebCore.RenderLayerBacking {
    @cxx
    @implementation
    public func updateChildrenTransformAndAnchorPoint(
        _ primaryGraphicsLayerRect: WebCore.LayoutRect,
        _ offsetFromParentGraphicsLayer: WebCore.LayoutSize
    ) {
        let defaultAnchorPoint =
            m_owningLayer.isRenderViewLayer() || renderer().effectiveCapturedInViewTransition()
            ? WebCore.FloatPoint3D() : WebCore.FloatPoint3D(0.5, 0.5, 0)

        if !renderer().hasTransformRelatedProperty() || renderer().effectiveCapturedInViewTransition() {
            requiredGraphicsLayer(.Primary).setAnchorPoint(defaultAnchorPoint)
            if let containment = graphicsLayerForSwift(.ContentsContainment) {
                containment.setAnchorPoint(defaultAnchorPoint)
            }

            if let childContainment = childContainmentLayer() {
                childContainment.setAnchorPoint(defaultAnchorPoint)
            }

            if let scrollContainer = graphicsLayerForSwift(.ScrollContainer) {
                scrollContainer.setAnchorPoint(defaultAnchorPoint)
            }

            if let scrolledContents = graphicsLayerForSwift(.ScrolledContents) {
                scrolledContents.setPreserves3D(false)
            }
            return
        }

        let pixelSnappingScaleFactor = self.pixelSnappingScaleFactor()
        let transformOrigin = m_owningLayer.transformOriginPixelSnappedIfNeeded()
        let layerOffset = WebCore.roundPointToDevicePixels(WebCore.toLayoutPoint(offsetFromParentGraphicsLayer), pixelSnappingScaleFactor)
        let anchor = WebCore.FloatPoint3D(
            primaryGraphicsLayerRect.width().rawValue() != 0
                ? ((layerOffset.x() - primaryGraphicsLayerRect.x().toFloat()) + transformOrigin.x())
                    / primaryGraphicsLayerRect.width().toFloat() : 0.5,
            primaryGraphicsLayerRect.height().rawValue() != 0
                ? ((layerOffset.y() - primaryGraphicsLayerRect.y().toFloat()) + transformOrigin.y())
                    / primaryGraphicsLayerRect.height().toFloat() : 0.5,
            transformOrigin.z()
        )

        if let containment = graphicsLayerForSwift(.ContentsContainment) {
            containment.setAnchorPoint(anchor)
        } else {
            requiredGraphicsLayer(.Primary).setAnchorPoint(anchor)
        }

        func removeChildrenTransformFromLayers(_ layerToIgnore: WebCore.GraphicsLayer? = nil) {
            if let clippingLayer = clippingLayer(), !WebCore.RenderLayerBacking.isSameGraphicsLayer(clippingLayer, layerToIgnore) {
                clippingLayer.setChildrenTransform(WebCore.TransformationMatrix())
                clippingLayer.setAnchorPoint(defaultAnchorPoint)
            }

            if let scrollContainer = graphicsLayerForSwift(.ScrollContainer),
                !WebCore.RenderLayerBacking.isSameGraphicsLayer(scrollContainer, layerToIgnore)
            {
                scrollContainer.setChildrenTransform(WebCore.TransformationMatrix())
                scrollContainer.setAnchorPoint(defaultAnchorPoint)
                requiredGraphicsLayer(.ScrolledContents).setPreserves3D(false)
            }

            if !WebCore.RenderLayerBacking.isSameGraphicsLayer(graphicsLayerForSwift(.Primary), layerToIgnore) {
                requiredGraphicsLayer(.Primary).setChildrenTransform(WebCore.TransformationMatrix())
            }
        }

        if renderer()[.Style].perspectiveIsNone() {
            removeChildrenTransformFromLayers()
            return
        }

        let layerForPerspective: WebCore.GraphicsLayer
        let layerForPerspectiveRect: WebCore.FloatRect
        if let scrollContainer = graphicsLayerForSwift(.ScrollContainer) {
            // Scroll container layers are only created for RenderBox derived renderers.
            layerForPerspective = scrollContainer
            layerForPerspectiveRect = floatRect(renderer().asRenderBox()!.paddingBoxRect())
        } else if let clipping = clippingLayer() {
            layerForPerspective = clipping
            layerForPerspectiveRect = floatRect(clippingLayerBox(renderer()))
        } else {
            layerForPerspective = requiredGraphicsLayer(.Primary)
            layerForPerspectiveRect = renderer().transformReferenceBoxRect(renderer()[.Style])
        }

        if !WebCore.RenderLayerBacking.isSameGraphicsLayer(layerForPerspective, graphicsLayerForSwift(.Primary)) {
            // If we have scrolling layers, we need the children transform on m_scrollContainerLayer to
            // affect children of m_scrolledContentsLayer, so set setPreserves3D(true).
            if WebCore.RenderLayerBacking.isSameGraphicsLayer(layerForPerspective, graphicsLayerForSwift(.ScrollContainer)) {
                requiredGraphicsLayer(.ScrolledContents).setPreserves3D(true)
            }

            let perspectiveAnchorPoint = WebCore.FloatPoint3D(
                layerForPerspectiveRect.width() != 0
                    ? (transformOrigin.x() - layerForPerspectiveRect.x()) / layerForPerspectiveRect.width() : 0.5,
                layerForPerspectiveRect.height() != 0
                    ? (transformOrigin.y() - layerForPerspectiveRect.y()) / layerForPerspectiveRect.height() : 0.5,
                transformOrigin.z()
            )

            layerForPerspective.setAnchorPoint(perspectiveAnchorPoint)
        }

        layerForPerspective.setChildrenTransform(m_owningLayer.perspectiveTransform())
        removeChildrenTransformFromLayers(layerForPerspective)
    }

    @cxx
    @implementation
    public func updateBackdropRoot() -> Bool {
        // Don't try to make the RenderView's layer a backdrop root if it's going to
        // paint into the window since it won't work (WebKitLegacy only).
        var willBeBackdropRoot = m_owningLayer.isBackdropRoot() && !paintsIntoWindow()

        // If the RenderView is opaque, then that will occlude any pixels behind it and we don't need
        // to isolate it as a backdrop root.
        //
        // Always allow for the main frame so that clients can intentionally allow backdrop blending outside of the webview by setting it to
        // transparent.
        if m_owningLayer.isRenderViewLayer() {
            var ignoredColor = WebCore.Color()
            if m_isMainFrameRenderViewLayer || !compositor().viewHasTransparentBackgroundForSwift(&ignoredColor) {
                willBeBackdropRoot = false
            }
        }

        if requiredGraphicsLayer(.Primary).isBackdropRoot() == willBeBackdropRoot {
            return false
        }

        requiredGraphicsLayer(.Primary).setIsBackdropRoot(willBeBackdropRoot)
        return true
    }

    @cxx
    @implementation
    public func shouldClipCompositedBounds() -> Bool {
        #if !(os(iOS) || os(tvOS) || os(watchOS) || os(visionOS)) // !PLATFORM(IOS_FAMILY)
        // Scrollbar layers use this layer for relative positioning, so don't clip.
        if graphicsLayerForSwift(.HorizontalScrollbar) != nil || graphicsLayerForSwift(.VerticalScrollbar) != nil {
            return false
        }
        #endif

        if renderer().effectiveCapturedInViewTransition() {
            return false
        }
        if renderer()[.Style].pseudoElementType().value == .ViewTransitionNew {
            return false
        }

        if m_isFrameLayerWithTiledBacking {
            return false
        }

        if layerOrAncestorIsTransformedOrUsingCompositedScrolling(m_owningLayer) {
            return false
        }

        return true
    }

    // Returns true if changed.
    @cxx
    @implementation
    public func updateCompositedBounds() -> Bool {
        var boundsFlags = WebCore.RenderLayer.defaultCalculateLayerBoundsFlags()
        boundsFlags.add(WebCore.RenderLayer.CalculateLayerBoundsFlags(WebCore.RenderLayer.ExcludeHiddenDescendants))
        boundsFlags.add(WebCore.RenderLayer.CalculateLayerBoundsFlags(WebCore.RenderLayer.DontConstrainForMask))

        var layerBounds = m_owningLayer.calculateLayerBounds(m_owningLayer, WebCore.LayoutSize(), boundsFlags)
        // Clip to the size of the document or enclosing overflow-scroll layer.
        // If this or an ancestor is transformed, we can't currently compute the correct rect to intersect with.
        // We'd need RenderObject::convertContainerToLocalQuad(), which doesn't yet exist.
        if shouldClipCompositedBounds() {
            let view = renderer().view()
            let rootLayer = view.layer()!

            var clippingBounds: WebCore.LayoutRect
            if renderer().isFixedPositioned() && WebCore.RenderObject.isSameRenderer(renderer().container(), view) {
                clippingBounds = view.frameView().rectForFixedPositionLayout()
            } else {
                clippingBounds = WebCore.LayoutRect(view.unscaledDocumentRect())
            }

            if !isSameRenderLayer(m_owningLayer, rootLayer) {
                var outsetsForFilters = WebCore.IntOutsets()
                if view.hasRenderersWithPixelMovingFilter() {
                    var clipsSampledByFilters = WebCore.LayoutRect.infiniteRect()
                    outsetsForFilters = WebCore.RenderLayerBacking.intersectClipsSampledByFilters(
                        m_owningLayer,
                        rootLayer,
                        &clipsSampledByFilters
                    )
                    expandClipRectByFilterSamplingOutsets(&clippingBounds, outsetsForFilters)
                    clippingBounds.intersect(clipsSampledByFilters)
                }

                var backgroundClipRect = m_owningLayer.backgroundClipRect(RenderLayerClipRectsContext(rootLayer, WebCore.AbsoluteClipRects))
                    .rectValue() // FIXME: Incorrect for CSS regions.
                expandClipRectByFilterSamplingOutsets(&backgroundClipRect, outsetsForFilters)
                clippingBounds.intersect(backgroundClipRect)
            }

            let delta = m_owningLayer.convertToLayerCoords(rootLayer, WebCore.LayoutPoint(), WebCore.RenderLayer.AdjustForColumns)
            clippingBounds.move(WebCore.LayoutSize() - WebCore.toLayoutSize(delta))

            layerBounds.intersect(clippingBounds)
        }

        // If the backing provider has overflow:clip, we know all sharing layers are affected by the clip because they are containing-block
        // descendants.
        if !renderer().hasNonVisibleOverflow() {
            let sharingLayers = backingSharingLayersForSwift()
            for index in 0..<sharingLayers.size() {
                guard let layer = sharingLayers.layerAt(index) else {
                    continue
                }
                let boundsRootLayer = m_owningLayer
                assert(layer.isDescendantOf(m_owningLayer))
                let offset = layer.offsetFromAncestor(m_owningLayer, WebCore.RenderLayer.DontAdjustForColumns)
                let bounds = layer.calculateLayerBounds(boundsRootLayer, offset, boundsFlags)
                layerBounds.unite(bounds)
            }
        }

        // If the element has a transform-origin that has fixed lengths, and the renderer has zero size,
        // then we need to ensure that the compositing layer has non-zero size so that we can apply
        // the transform-origin via the GraphicsLayer anchorPoint (which is expressed as a fractional value).
        if layerBounds.isEmpty() && (rendererHasNonZeroTransformOrigin() || !renderer()[.Style].perspectiveIsNone()) {
            layerBounds.setWidth(WebCore.LayoutUnit(Int32(1)))
            layerBounds.setHeight(WebCore.LayoutUnit(Int32(1)))
            m_artificiallyInflatedBounds = true
        } else {
            m_artificiallyInflatedBounds = false
        }

        return setCompositedBounds(layerBounds)
    }

    @cxx
    @implementation
    public func updateAllowsBackingStoreDetaching(_ allowDetachingForFixed: Bool) {
        func setAllowsBackingStoreDetaching(_ allowDetaching: Bool) {
            if requiredGraphicsLayer(.Primary).allowsBackingStoreDetaching() == allowDetaching {
                return
            }

            // isDirectlyCompositedImage depends on this value
            m_owningLayer.setNeedsCompositingConfigurationUpdate()

            requiredGraphicsLayer(.Primary).setAllowsBackingStoreDetaching(allowDetaching)
            if let foreground = graphicsLayerForSwift(.Foreground) {
                foreground.setAllowsBackingStoreDetaching(allowDetaching)
            }
            for index in 0..<svgSegmentCountForSwift() {
                svgSegmentLayerForSwift(index)?.setAllowsBackingStoreDetaching(allowDetaching)
            }
            if let background = graphicsLayerForSwift(.Background) {
                background.setAllowsBackingStoreDetaching(allowDetaching)
            }
            if let scrolledContents = graphicsLayerForSwift(.ScrolledContents) {
                scrolledContents.setAllowsBackingStoreDetaching(allowDetaching)
            }
        }

        if !m_owningLayer.behavesAsFixed() {
            setAllowsBackingStoreDetaching(!isInPromotedSpatialPortalChildForSwift())
            return
        }

        setAllowsBackingStoreDetaching(allowDetachingForFixed)
    }

    @cxx
    @implementation
    public func updateAfterLayout(_ needsClippingUpdate: Bool, _ needsFullRepaint: Bool) {
        // This is the main trigger for layout changing layer geometry, but we have to do the work again in updateBackingAndHierarchy()
        // when we know the final compositing hierarchy. We can't just set dirty bits from RenderLayer::setSize() because that doesn't
        // take overflow into account.
        if updateCompositedBounds() {
            m_owningLayer.setNeedsCompositingGeometryUpdate()
            // This layer's geometry affects those of its children.
            m_owningLayer.setChildrenNeedCompositingGeometryUpdate()
            m_owningLayer.setSubsequentLayersNeedCompositingRequirementsTraversal()
        } else if needsClippingUpdate {
            m_owningLayer.setNeedsCompositingConfigurationUpdate()
            m_owningLayer.setNeedsCompositingGeometryUpdate()
        }

        if needsFullRepaint && canIssueSetNeedsDisplay() {
            setContentsNeedDisplay(.Clip)
        }
    }

    @cxx
    @implementation
    public func paintsIntoWindow() -> Bool {
        #if USE_COORDINATED_GRAPHICS // USE(COORDINATED_GRAPHICS)
        return false
        #else
        if m_isFrameLayerWithTiledBacking {
            return false
        }

        if m_owningLayer.isRenderViewLayer() {
            #if os(iOS) || os(tvOS) || os(watchOS) || os(visionOS) // PLATFORM(IOS_FAMILY)
            if compositor().inForcedCompositingMode() {
                return false
            }
            #endif

            // Site-isolated root frames don't have a window to paint into.
            if m_isRootFrameRenderViewLayer && !m_isMainFrameRenderViewLayer {
                return false
            }

            return compositor().rootLayerAttachment() != WebCore.RenderLayerCompositor.RootLayerAttachedViaEnclosingFrame
        }

        return false
        #endif
    }

    @cxx
    @implementation
    public func setRequiresOwnBackingStore(_ requiresOwnBacking: Bool) {
        if requiresOwnBacking == m_requiresOwnBackingStore {
            return
        }

        m_requiresOwnBackingStore = requiresOwnBacking

        // This affects the answer to paintsIntoCompositedAncestor(), which in turn affects
        // cached clip rects, so we have to notify the layer.
        m_owningLayer.compositingStatusChangedForCompositor(.Yes)

        compositor().repaintInCompositedAncestor(m_owningLayer, compositedBounds())

        // This change can make m_owningLayer start or stop being a segment anchor in its enclosing SVG
        // container, so re-run that container's segmentation.
        m_owningLayer.invalidateEnclosingSVGContainerSegmentation()

        #if os(visionOS) // ENABLE(INTERACTION_REGIONS_IN_EVENT_REGION)
        if !requiresOwnBacking {
            clearInteractionRegions()
        }
        #endif
    }

    @cxx
    @implementation
    public func backgroundBoxForSimpleContainerPainting() -> WebCore.FloatRect {
        guard let box = renderer().asRenderBox() else {
            return WebCore.FloatRect()
        }

        var backgroundBox = backgroundRectForBox(box, renderer()[.Style].backgroundFirstLayerClip())
        backgroundBox.move(contentOffsetInCompositingLayer())
        return WebCore.snapRectToDevicePixels(backgroundBox, pixelSnappingScaleFactor())
    }
}

// MARK: - Painted contents

private enum PaintedContentsType {
    case unknown
    case simpleContainer
    case directlyCompositedImage
    case unscaledBitmapOnly
    case painted
}

// This acts as a cache of what we know about what is painting into a RenderLayerBacking.
private struct PaintedContentsInfo {
    var boxDecorations = WebCore.RequestState.Unknown
    var content = WebCore.RequestState.Unknown
    #if os(macOS) || os(iOS) || os(visionOS) // HAVE(SUPPORT_HDR_DISPLAY)
    var hdrContent = WebCore.RequestState.DontCare
    var rendererHDRContent = WebCore.RequestState.DontCare
    #endif
    var contentsType = PaintedContentsType.unknown

    #if os(macOS) || os(iOS) || os(visionOS) // HAVE(SUPPORT_HDR_DISPLAY)
    mutating func setDetectsHDRContent() {
        hdrContent = .Unknown
        rendererHDRContent = .Unknown
    }
    #endif

    mutating func determinePaintsBoxDecorations(_ backing: WebCore.RenderLayerBacking) {
        if boxDecorations != .Unknown {
            return
        }

        boxDecorations = backing.paintsBoxDecorations() ? .True : .False
    }

    mutating func paintsBoxDecorations(_ backing: WebCore.RenderLayerBacking) -> Bool {
        determinePaintsBoxDecorations(backing)
        return boxDecorations == .True || boxDecorations == .Undetermined
    }

    func isPaintsContentSatisfied() -> Bool {
        #if os(macOS) || os(iOS) || os(visionOS) // HAVE(SUPPORT_HDR_DISPLAY)
        if hdrContent == .Unknown {
            return false
        }
        #endif
        return content != .Unknown
    }

    mutating func determinePaintsContent(_ backing: WebCore.RenderLayerBacking) {
        if isPaintsContentSatisfied() {
            return
        }

        var contentRequest = WebCore.RenderLayer.PaintedContentRequest()
        #if os(macOS) || os(iOS) || os(visionOS) // HAVE(SUPPORT_HDR_DISPLAY)
        contentRequest.setHDRRequestState(hdrContent)
        #endif

        backing.determinePaintsContent(&contentRequest)
        content = contentRequest.hasPaintedContent
        #if os(macOS) || os(iOS) || os(visionOS) // HAVE(SUPPORT_HDR_DISPLAY)
        hdrContent = contentRequest.hasHDRContent
        #endif
    }

    mutating func paintsContent(_ backing: WebCore.RenderLayerBacking) -> Bool {
        determinePaintsContent(backing)
        return content == .True || content == .Undetermined
    }

    #if os(macOS) || os(iOS) || os(visionOS) // HAVE(SUPPORT_HDR_DISPLAY)
    mutating func paintsHDRContent(_ backing: WebCore.RenderLayerBacking) -> Bool {
        determinePaintsContent(backing)
        return hdrContent == .True
    }
    #endif

    func isContentsTypeSatisfied() -> Bool {
        #if os(macOS) || os(iOS) || os(visionOS) // HAVE(SUPPORT_HDR_DISPLAY)
        if rendererHDRContent == .Unknown {
            return false
        }
        #endif
        return contentsType != .unknown
    }

    mutating func determineContentsType(_ backing: WebCore.RenderLayerBacking) {
        if isContentsTypeSatisfied() {
            return
        }

        contentsType = backing.contentsType(&self)

        #if os(macOS) || os(iOS) || os(visionOS) // HAVE(SUPPORT_HDR_DISPLAY)
        if rendererHDRContent == .Unknown {
            rendererHDRContent = backing.owningLayer().rendererHasHDRContent() ? .True : .False
        }
        #endif
    }

    mutating func isSimpleContainer(_ backing: WebCore.RenderLayerBacking) -> Bool {
        determineContentsType(backing)
        return contentsType == .simpleContainer
    }

    mutating func isDirectlyCompositedImage(_ backing: WebCore.RenderLayerBacking) -> Bool {
        determineContentsType(backing)
        return contentsType == .directlyCompositedImage
    }

    mutating func isUnscaledBitmapOnly(_ backing: WebCore.RenderLayerBacking) -> Bool {
        determineContentsType(backing)
        return contentsType == .unscaledBitmapOnly
    }

    #if os(macOS) || os(iOS) || os(visionOS) // HAVE(SUPPORT_HDR_DISPLAY)
    mutating func rendererHasHDRContent(_ backing: WebCore.RenderLayerBacking) -> Bool { // FIXME: Why do we need this?
        determineContentsType(backing)
        return rendererHDRContent == .True
    }
    #endif
}

// FIXME: Code is duplicated in RenderLayer. Also, we should probably not consider filters a box decoration here.
private func hasVisibleBoxDecorations(_ renderer: WebCore.RenderLayerModelObject) -> Bool {
    renderer[.Style].borderHasVisibleBorder()
        || renderer[.Style].hasBorderRadius()
        || renderer[.Style].hasOutline()
        || renderer[.Style].hasUsedAppearance()
        || !renderer[.Style].boxShadowIsNone()
        || renderer[.Style].hasFilter()
}

private func hasPerspectiveOrPreserves3D(_ renderer: WebCore.RenderLayerModelObject) -> Bool {
    !renderer[.Style].perspectiveIsNone() || renderer[.Style].usedTransformStyle3D() == .Preserve3D
}

extension WebCore.RenderLayerBacking {
    fileprivate func hasPaintedBoxDecorationsOrBackgroundImage() -> Bool {
        if hasVisibleBoxDecorations(renderer()) {
            return true
        }

        if !renderer()[.Style].hasImageInAnyBackgroundLayer() {
            return false
        }

        return !canDirectlyCompositeBackgroundImage()
    }

    fileprivate func supportsDirectlyCompositedBoxDecorations() -> Bool {
        if renderer().hasClip() {
            return false
        }

        if renderer()[.Style].borderHasNonRoundCornerShape() {
            return false
        }

        if hasPaintedBoxDecorationsOrBackgroundImage() {
            return false
        }

        // FIXME: We can't create a directly composited background if this
        // layer will have children that intersect with the background layer.
        // A better solution might be to introduce a flattening layer if
        // we do direct box decoration composition.
        // https://bugs.webkit.org/show_bug.cgi?id=119461
        if hasPerspectiveOrPreserves3D(renderer()) {
            return false
        }

        return true
    }

    fileprivate func paintsBoxDecorations() -> Bool {
        if !m_owningLayer.hasVisibleBoxDecorations() {
            return false
        }

        return !supportsDirectlyCompositedBoxDecorations()
    }

    fileprivate func determinePaintsContent(_ request: inout WebCore.RenderLayer.PaintedContentRequest) {
        m_owningLayer.updateDescendantDependentFlagsBody()
        var shouldScanDescendants = m_owningLayer.hasVisibleContent()

        #if os(macOS) || os(iOS) || os(visionOS) // HAVE(SUPPORT_HDR_DISPLAY)
        if !request.isHDRContentSatisfied() {
            shouldScanDescendants = true
        }
        #endif

        if shouldScanDescendants {
            m_owningLayer.determineNonLayerDescendantsPaintedContent(&request)

            if request.isSatisfied() {
                return
            }
        }

        determineNonCompositedLayerDescendantsPaintedContent(&request)

        if request.isSatisfied() {
            return
        }

        if m_owningLayer.renderer().isRenderSVGModelObject() {
            // FIXME: [LBSE] Eventually cache if we're part of a RenderSVGHiddenContainer subtree to avoid tree walks.
            // FIXME: [LBSE] Eventually refine the logic to end up with a narrower set of conditions (webkit.org/b/243417).
            if m_owningLayer.hasVisibleContent() && !isInRenderSVGHiddenContainer(m_owningLayer.renderer()) {
                request.setHasPaintedContent()
            }

            if request.isSatisfied() {
                return
            }
        }

        if request.hasPaintedContent == .Unknown {
            request.hasPaintedContent = .False
        }

        #if os(macOS) || os(iOS) || os(visionOS) // HAVE(SUPPORT_HDR_DISPLAY)
        if request.hasHDRContent == .Unknown {
            request.hasHDRContent = .False
        }
        #endif
    }

    // A "simple container layer" is a RenderLayer which has no visible content to render.
    // It may have no children, or all its children may be themselves composited.
    // This is a useful optimization, because it allows us to avoid allocating backing store.
    fileprivate func isSimpleContainerCompositingLayer(_ contentsInfo: inout PaintedContentsInfo) -> Bool {
        if m_owningLayer.isRenderViewLayer() {
            return false
        }

        if (rendererIsSpatialPortal() || isInPromotedSpatialPortalChildForSwift()) && rendererBackgroundColor().isVisible() {
            return false
        }

        // Scroll containers intentionally use the bitmap path for their background
        // in updateDrawsContent(), so they are not simple containers.
        if graphicsLayerForSwift(.ScrollContainer) != nil {
            return false
        }

        if hasBackingSharingLayers() {
            return false
        }

        if rendererIsReplacedAndPaintsContent() {
            return false
        }

        if renderer().isRenderTextControl() {
            return false
        }

        if contentsInfo.paintsBoxDecorations(self) || contentsInfo.paintsContent(self) {
            return false
        }

        if renderer()[.Style].backgroundFirstLayerClip() == .Text
            || renderer()[.Style].backgroundFirstLayerClip() == .BorderAreaText
        {
            return false
        }

        if renderer().isDocumentElementRenderer() && m_owningLayer.isolatesCompositedBlending() {
            return false
        }

        return true
    }

    fileprivate func contentsType(_ contentsInfo: inout PaintedContentsInfo) -> PaintedContentsType {
        if isSimpleContainerCompositingLayer(&contentsInfo) {
            return .simpleContainer
        }
        if isDirectlyCompositedImage() {
            return .directlyCompositedImage
        }
        if isUnscaledBitmapOnly() {
            return .unscaledBitmapOnly
        }
        return .painted
    }

    fileprivate func determineNonCompositedLayerDescendantsPaintedContent(_ request: inout WebCore.RenderLayer.PaintedContentRequest) {
        var hasPaintingDescendant = false
        _ = traverseLayersForPaintedContentDetection(m_owningLayer) { layer in
            var localRequest = WebCore.RenderLayer.PaintedContentRequest()
            #if os(macOS) || os(iOS) || os(visionOS) // HAVE(SUPPORT_HDR_DISPLAY)
            localRequest.setHDRRequestState(request.hasHDRContent)
            #endif
            if layer.isVisuallyNonEmptyForSwift(&localRequest) {
                let mayIntersect = intersectsWithAncestor(layer, m_owningLayer, compositedBounds()) ?? true
                if mayIntersect {
                    hasPaintingDescendant = true
                    request.setHasPaintedContent()
                }
            }
            #if os(macOS) || os(iOS) || os(visionOS) // HAVE(SUPPORT_HDR_DISPLAY)
            if localRequest.probablyHasPaintedContent() && localRequest.hasHDRContent == .True {
                request.hasHDRContent = .True
            }
            #endif
            return (hasPaintingDescendant && request.isSatisfied()) ? .stop : .continue
        }
    }

    fileprivate func hasVisibleNonCompositedDescendants() -> Bool {
        var hasVisibleDescendant = false
        _ = traverseVisibleNonCompositedDescendantLayers(m_owningLayer) { layer in
            hasVisibleDescendant = hasVisibleDescendant || layer.hasVisibleContent()
            return hasVisibleDescendant ? .stop : .continue
        }

        return hasVisibleDescendant
    }

    fileprivate func containsPaintedContent(_ contentsInfo: inout PaintedContentsInfo) -> Bool {
        if contentsInfo.isSimpleContainer(self) || paintsIntoWindow() || paintsIntoCompositedAncestor() || m_artificiallyInflatedBounds
            || m_owningLayer.isReflection()
        {
            return false
        }

        return rendererContainsPaintedContent(contentsInfo.isDirectlyCompositedImage(self))
    }

    fileprivate func updateDirectlyCompositedBoxDecorations(_ contentsInfo: inout PaintedContentsInfo, _ didUpdateContentsRect: inout Bool)
    {
        if !m_owningLayer.hasVisibleContent() {
            return
        }

        // The order of operations here matters, since the last valid type of contents needs
        // to also update the contentsRect.
        updateDirectlyCompositedBackgroundColor(&contentsInfo, &didUpdateContentsRect)
        updateDirectlyCompositedBackgroundImage(&contentsInfo, &didUpdateContentsRect)
    }

    fileprivate func updateDirectlyCompositedBackgroundColor(_ contentsInfo: inout PaintedContentsInfo, _ didUpdateContentsRect: inout Bool)
    {
        if let background = graphicsLayerForSwift(.Background),
            !m_backgroundLayerPaintsFixedRootBackground,
            !contentsInfo.paintsBoxDecorations(self)
        {
            requiredGraphicsLayer(.Primary).setContentsToSolidColor(WebCore.Color())
            background.setContentsToSolidColor(rendererBackgroundColor())

            var contentsRect = backgroundBoxForSimpleContainerPainting()
            // NOTE: This is currently only used by RenderFullScreen, which we want to be
            // big enough to hide overflow areas of the root.
            contentsRect.inflate(contentsRect.size())
            background.setContentsRect(contentsRect)
            background.setContentsClippingRect(WebCore.FloatRoundedRect(contentsRect, WebCore.CornerRadii()))
            return
        }

        if !contentsInfo.isSimpleContainer(self) || (renderer().asRenderBox() != nil && !boxPaintsOwnBackground()) {
            requiredGraphicsLayer(.Primary).setContentsToSolidColor(WebCore.Color())
            return
        }

        let backgroundColor = rendererBackgroundColor()

        // An unset (invalid) color will remove the solid color.
        requiredGraphicsLayer(.Primary).setContentsToSolidColor(backgroundColor)
        let contentsRect = backgroundBoxForSimpleContainerPainting()
        requiredGraphicsLayer(.Primary).setContentsRect(contentsRect)
        requiredGraphicsLayer(.Primary).setContentsClippingRect(WebCore.FloatRoundedRect(contentsRect, WebCore.CornerRadii()))
        didUpdateContentsRect = true
    }

    fileprivate func updateDirectlyCompositedBackgroundImage(_ contentsInfo: inout PaintedContentsInfo, _ didUpdateContentsRect: inout Bool)
    {
        if !WebCore.GraphicsLayer.supportsContentsTiling() {
            return
        }

        if contentsInfo.isDirectlyCompositedImage(self) {
            return
        }

        if updateDirectlyCompositedBackgroundImage(contentsInfo.isSimpleContainer(self)) {
            didUpdateContentsRect = true
        }
    }

    fileprivate func updateImageContents(_ contentsInfo: inout PaintedContentsInfo) {
        if !updateImageContents() {
            return
        }

        updateContentsRects()
        updateDrawsContent(&contentsInfo)
    }

    // The body of updateAfterDescendants(), called inside its LayerFreeForbiddenScope.
    fileprivate func updateAfterDescendantsInScope() {
        updateAnimationExtent()

        let primaryLayer = requiredGraphicsLayer(.Primary)

        // FIXME: this potentially duplicates work we did in updateConfiguration().
        var contentsInfo = PaintedContentsInfo()

        if !m_owningLayer.isRenderViewLayer() {
            var didUpdateContentsRect = false
            updateDirectlyCompositedBoxDecorations(&contentsInfo, &didUpdateContentsRect)
            if !didUpdateContentsRect && primaryLayer.usesContentsLayer() {
                resetContentsRect()
            }
        }

        updateDrawsContent(&contentsInfo)

        if !m_isMainFrameRenderViewLayer && !m_isFrameLayerWithTiledBacking && !m_requiresBackgroundLayer {
            // For non-root layers, background is always painted by the primary graphics layer.
            assert(graphicsLayerForSwift(.Background) == nil)
            primaryLayer
                .setContentsOpaque(!m_hasSubpixelRounding && m_owningLayer.backgroundIsKnownToBeOpaqueInRect(compositedBounds()))
        }

        primaryLayer.setContentsVisible(m_owningLayer.hasVisibleContent() || hasVisibleNonCompositedDescendants())
        if let scrollContainer = graphicsLayerForSwift(.ScrollContainer) {
            scrollContainer.setContentsVisible(renderer().usedVisibility() == .Visible)

            let userInteractive = renderer().visibleToHitTesting(.init())
            scrollContainer.setUserInteractionEnabled(userInteractive)
            graphicsLayerForSwift(.HorizontalScrollbar)?.setUserInteractionEnabled(userInteractive)
            graphicsLayerForSwift(.VerticalScrollbar)?.setUserInteractionEnabled(userInteractive)
            graphicsLayerForSwift(.ScrollCorner)?.setUserInteractionEnabled(userInteractive)
        }

        updatePortalPromotedChildrenForSwift()
    }

    fileprivate func resetContentsRect() {
        updateContentsRects()
        let primaryLayer = requiredGraphicsLayer(.Primary)
        primaryLayer.setContentsTileSize(WebCore.FloatSize())
        primaryLayer.setContentsTilePhase(WebCore.FloatSize())
    }

    // The body of updateDrawsContent(), called inside its LayerFreeForbiddenScope.
    fileprivate func updateDrawsContentInScope() {
        var contentsInfo = PaintedContentsInfo()
        updateDrawsContent(&contentsInfo)
    }

    fileprivate func updateDrawsContent(_ contentsInfo: inout PaintedContentsInfo) {
        if graphicsLayerForSwift(.ScrollContainer) != nil {
            // We don't have to consider overflow controls, because we know that the scrollbars are drawn elsewhere.
            // m_graphicsLayer only needs backing store if the non-scrolling parts (background, outlines, borders, shadows etc) need to
            // paint.
            // m_scrollContainerLayer never has backing store.
            // m_scrolledContentsLayer only needs backing store if the scrolled contents need to paint.
            let hasNonScrollingPaintedContent = m_owningLayer.hasVisibleContent() && m_owningLayer.hasVisibleBoxDecorationsOrBackground()
            requiredGraphicsLayer(.Primary).setDrawsContent(hasNonScrollingPaintedContent)

            let hasScrollingPaintedContent =
                hasBackingSharingLayers()
                || (m_owningLayer.hasVisibleContent() && (renderer().hasBackground() || contentsInfo.paintsContent(self)))
            requiredGraphicsLayer(.ScrolledContents).setDrawsContent(hasScrollingPaintedContent)
            return
        }

        #if os(macOS) || os(iOS) || os(visionOS) // HAVE(SUPPORT_HDR_DISPLAY)
        if renderer().document().drawsHDRContent() {
            contentsInfo.setDetectsHDRContent()
        }
        #endif

        let hasPaintedContent = containsPaintedContent(&contentsInfo)

        // FIXME: we could refine this to only allocate backing for one of these layers if possible.
        requiredGraphicsLayer(.Primary).setDrawsContent(hasPaintedContent)
        if let foreground = graphicsLayerForSwift(.Foreground) {
            foreground.setDrawsContent(hasPaintedContent)
        }

        if hasSVGPaintOrderSegments() {
            updateSVGSegmentLayersDrawsContent(hasPaintedContent)
        }

        if let background = graphicsLayerForSwift(.Background) {
            background.setDrawsContent(
                m_backgroundLayerPaintsFixedRootBackground ? hasPaintedContent : contentsInfo.paintsBoxDecorations(self)
            )
        }

        #if os(macOS) || os(iOS) || os(visionOS) // HAVE(SUPPORT_HDR_DISPLAY)
        updateDrawsHDRContent(contentsInfo.paintsHDRContent(self) || contentsInfo.rendererHasHDRContent(self))
        #endif
    }

    // The body of contentChanged(), called inside its LayerFreeForbiddenScope.
    @cxx
    @implementation
    public func contentChangedInScope(_ changeType: WebCore.ContentChangeType, _ dirtyRect: WebCore.RenderLayer.OptionalFloatRect) {
        var contentsInfo = PaintedContentsInfo()
        #if os(visionOS) // HAVE(CORE_ANIMATION_SEPARATED_LAYERS)
        if changeType == .Image && WebCore.RenderLayerCompositor.isSeparated(renderer()) {
            updateSeparatedProperties()
        }
        #endif
        if changeType == .Image || changeType == .Canvas {
            if contentsInfo.isDirectlyCompositedImage(self) {
                updateImageContents(&contentsInfo)
                return
            }
            if contentsInfo.isUnscaledBitmapOnly(self) != requiredGraphicsLayer(.Primary).appliesDeviceScale() {
                compositor().scheduleCompositingLayerUpdate()
                return
            }
        }

        if changeType == .Video {
            compositor().scheduleCompositingLayerUpdate()
            return
        }

        if WebCore.RenderLayerBacking.modelElementEnabledForSwift() && changeType == .Model {
            compositor().scheduleCompositingLayerUpdate()
            return
        }

        if changeType == .BackgroundImage && canDirectlyCompositeBackgroundImage() {
            m_owningLayer.setNeedsCompositingConfigurationUpdate()
        }

        if changeType == .MaskImage && maskLayer() != nil {
            m_owningLayer.setNeedsCompositingConfigurationUpdate()
        }

        if WebCore.RenderLayerBacking.webGLOrOffscreenCanvasEnabledForSwift() {
            if (changeType == .Canvas || changeType == .CanvasPixels) && renderer().isRenderHTMLCanvas()
                && WebCore.canvasCompositingStrategy(renderer()) == WebCore.CanvasAsLayerContents
            {
                if changeType == .Canvas {
                    compositor().scheduleCompositingLayerUpdate()
                }

                if let rect = dirtyRect.value {
                    requiredGraphicsLayer(.Primary).setContentsNeedsDisplayInRect(rect)
                } else {
                    requiredGraphicsLayer(.Primary).setContentsNeedsDisplay()
                }
                return
            }
        }
    }
}

private func isInRenderSVGHiddenContainer(_ renderer: WebCore.RenderLayerModelObject) -> Bool {
    if renderer.isRenderSVGHiddenContainer() {
        return true
    }

    var ancestor: WebCore.RenderElement? = (renderer as WebCore.RenderObject).parent()
    while let element = ancestor {
        if element.isRenderSVGHiddenContainer() {
            return true
        }
        ancestor = (element as WebCore.RenderObject).parent()
    }
    return false
}

// Returning .stop stops the traversal.
private enum LayerTraversal {
    case `continue`
    case stop
}

private func traverseVisibleNonCompositedLayers(
    in parent: WebCore.RenderLayer,
    _ list: WebCore.PaintOrderList,
    _ layerFunc: (WebCore.RenderLayer) -> LayerTraversal
) -> LayerTraversal {
    var index = 0
    while index < parent.paintOrderListCount(list) {
        let childLayer = parent.paintOrderListLayer(list, index)
        index += 1
        if WebCore.compositedWithOwnBackingStore(childLayer) || childLayer.paintsIntoProvidedBacking() {
            continue
        }

        if layerFunc(childLayer) == .stop {
            return .stop
        }

        if traverseVisibleNonCompositedDescendantLayers(childLayer, layerFunc) == .stop {
            return .stop
        }
    }
    return .continue
}

private func traverseVisibleNonCompositedDescendantLayers(
    _ parent: WebCore.RenderLayer,
    _ layerFunc: (WebCore.RenderLayer) -> LayerTraversal
) -> LayerTraversal {
    // FIXME: We shouldn't be called with a stale z-order lists. See bug 85512.
    parent.updateLayerListsIfNeededBody()

    return parent.withLayerListMutationForbidden { () -> LayerTraversal in
        if traverseVisibleNonCompositedLayers(in: parent, .NormalFlow, layerFunc) == .stop {
            return .stop
        }

        if parent.isStackingContext() && !parent.hasVisibleDescendant() {
            return .continue
        }

        // Use the m_hasCompositingDescendant bit to optimize?
        if traverseVisibleNonCompositedLayers(in: parent, .Negative, layerFunc) == .stop {
            return .stop
        }

        return traverseVisibleNonCompositedLayers(in: parent, .Positive, layerFunc)
    }
}

private func traverseLayersForPaintedContentDetection(
    _ backingOwnerLayer: WebCore.RenderLayer,
    _ layerFunc: (WebCore.RenderLayer) -> LayerTraversal
) -> LayerTraversal {
    if traverseVisibleNonCompositedDescendantLayers(backingOwnerLayer, layerFunc) == .stop {
        return .stop
    }

    if backingOwnerLayer.isComposited(), let backing = backingOwnerLayer.backing(), backing.hasBackingSharingLayers() {
        let sharingLayers = backing.backingSharingLayersForSwift()
        for index in 0..<sharingLayers.size() {
            guard let sharingLayer = sharingLayers.layerAt(index) else {
                continue
            }

            if layerFunc(sharingLayer) == .stop {
                return .stop
            }

            if traverseVisibleNonCompositedDescendantLayers(sharingLayer, layerFunc) == .stop {
                return .stop
            }
        }
    }

    return .continue
}

private func intersectsWithAncestor(
    _ child: WebCore.RenderLayer,
    _ ancestor: WebCore.RenderLayer,
    _ ancestorCompositedBounds: WebCore.LayoutRect
) -> Bool? {
    // If any layers between child and ancestor are transformed, then adjusting the offset is
    // insufficient to convert coordinates into ancestor's coordinate space.
    if !child.canUseOffsetFromAncestor(ancestor) {
        return nil
    }

    let overlap = child.boundingBox(
        ancestor,
        child.offsetFromAncestor(ancestor, WebCore.RenderLayer.DontAdjustForColumns),
        WebCore.RenderLayer.CalculateLayerBoundsFlags(WebCore.RenderLayer.UseFragmentBoxesExcludingCompositing)
    )
    return overlap.intersects(ancestorCompositedBounds)
}

// MARK: - Style

extension WebCore.RenderLayerBacking {
    fileprivate func updateOpacity() {
        requiredGraphicsLayer(.Primary).setOpacity(compositingOpacity(renderer()[.Style].opacityValue()))
    }

    fileprivate func updateBlendMode() {
        // FIXME: where is the blend mode updated when m_ancestorClippingStacks come and go?
        let blendMode = renderer()[.Style].usedBlendMode()
        if let ancestorStack = clippingStack(.Ancestor) {
            guard let clippingLayer = ancestorStack.entryLayer(0, .Clipping) else {
                preconditionFailure()
            }
            clippingLayer.setBlendMode(blendMode)
            requiredGraphicsLayer(.Primary).setBlendMode(.Normal)
        } else {
            requiredGraphicsLayer(.Primary).setBlendMode(blendMode)
        }
    }

    fileprivate func updateVideoGravity() {
        if !renderer().isRenderVideo() {
            return
        }

        let videoGravity: WebCore.MediaPlayerVideoGravity
        if !renderer()[.Style].objectViewBoxIsNone() {
            // The cropped-frame geometry computed for object-view-box already bakes in
            // object-fit/object-position, so let it fill its (precomputed) contents rect as-is.
            videoGravity = .Resize
        } else {
            switch renderer()[.Style].objectFit() {
            case .Contain:
                videoGravity = .ResizeAspect
            case .Cover:
                videoGravity = .ResizeAspectFill
            default:
                // Fill, and None and ScaleDown.
                // FIXME: Add support for "None" and "ScaleDown" with video gravity modes
                videoGravity = .Resize
            }
        }
        requiredGraphicsLayer(.Primary).setVideoGravity(videoGravity)
    }

    fileprivate func updateContentsScalingFilters() {
        if !renderer().isRenderHTMLCanvas() || WebCore.canvasCompositingStrategy(renderer()) != WebCore.CanvasAsLayerContents {
            return
        }
        var minificationFilter = WebCore.GraphicsLayer.ScalingFilter.Linear
        var magnificationFilter = WebCore.GraphicsLayer.ScalingFilter.Linear
        switch renderer()[.Style].imageRendering() {
        case .CrispEdges, .Pixelated:
            // FIXME: In order to match other code-paths, we treat these the same.
            minificationFilter = .Nearest
            magnificationFilter = .Nearest
        default:
            break
        }
        requiredGraphicsLayer(.Primary).setContentsMinificationFilter(minificationFilter)
        requiredGraphicsLayer(.Primary).setContentsMagnificationFilter(magnificationFilter)
    }
}

// MARK: - Geometry

private func negated(_ size: WebCore.LayoutSize) -> WebCore.LayoutSize {
    WebCore.LayoutSize() - size
}

private func negated(_ size: WebCore.FloatSize) -> WebCore.FloatSize {
    WebCore.FloatSize(-size.width(), -size.height())
}

private func floatSize(_ size: WebCore.LayoutSize) -> WebCore.FloatSize {
    WebCore.FloatSize(size.width().toFloat(), size.height().toFloat())
}

private func floatPoint(_ point: WebCore.LayoutPoint) -> WebCore.FloatPoint {
    WebCore.FloatPoint(point.x().toFloat(), point.y().toFloat())
}

private func isSameLayoutSize(_ a: WebCore.LayoutSize, _ b: WebCore.LayoutSize) -> Bool {
    a.width().rawValue() == b.width().rawValue() && a.height().rawValue() == b.height().rawValue()
}

private func isSameFloatSize(_ a: WebCore.FloatSize, _ b: WebCore.FloatSize) -> Bool {
    a.width() == b.width() && a.height() == b.height()
}

private func moved(_ point: WebCore.LayoutPoint, by size: WebCore.LayoutSize) -> WebCore.LayoutPoint {
    WebCore.toLayoutPoint(WebCore.toLayoutSize(point) + size)
}

private func moved(_ point: WebCore.LayoutPoint, back size: WebCore.LayoutSize) -> WebCore.LayoutPoint {
    WebCore.toLayoutPoint(WebCore.toLayoutSize(point) - size)
}

private func subpixelOffsetFromRendererChanged(
    _ oldSubpixelOffsetFromRenderer: WebCore.LayoutSize,
    _ newSubpixelOffsetFromRenderer: WebCore.LayoutSize,
    _ pixelSnappingScaleFactor: Float
) -> Bool {
    let previous = WebCore.snapSizeToDevicePixel(oldSubpixelOffsetFromRenderer, WebCore.LayoutPoint(), pixelSnappingScaleFactor)
    let current = WebCore.snapSizeToDevicePixel(newSubpixelOffsetFromRenderer, WebCore.LayoutPoint(), pixelSnappingScaleFactor)
    return !isSameFloatSize(previous, current)
}

private func subpixelForLayerPainting(_ point: WebCore.LayoutPoint, _ pixelSnappingFactor: Float) -> WebCore.FloatSize {
    var x = point.x()
    var y = point.y()
    x =
        x.rawValue() >= 0
        ? WebCore.LayoutUnit(Double(WebCore.floorToDevicePixel(x, pixelSnappingFactor)))
        : WebCore.LayoutUnit(Double(WebCore.ceilToDevicePixel(x, pixelSnappingFactor)))
    y =
        y.rawValue() >= 0
        ? WebCore.LayoutUnit(Double(WebCore.floorToDevicePixel(y, pixelSnappingFactor)))
        : WebCore.LayoutUnit(Double(WebCore.ceilToDevicePixel(y, pixelSnappingFactor)))
    return floatSize(WebCore.toLayoutSize(point) - WebCore.toLayoutSize(WebCore.LayoutPoint(x, y)))
}

private struct OffsetFromRenderer {
    // 1.2px - > { devicePixelOffset = 1px subpixelOffset = 0.2px }
    var devicePixelOffset: WebCore.LayoutSize
    var subpixelOffset: WebCore.LayoutSize
}

private func computeOffsetFromRenderer(_ offset: WebCore.LayoutSize, _ pixelSnappingScaleFactor: Float) -> OffsetFromRenderer {
    let subpixelOffset = WebCore.LayoutSize(subpixelForLayerPainting(WebCore.toLayoutPoint(offset), pixelSnappingScaleFactor))
    return OffsetFromRenderer(devicePixelOffset: offset - subpixelOffset, subpixelOffset: subpixelOffset)
}

private struct SnappedRectInfo {
    var snappedRect: WebCore.LayoutRect
    var snapDelta: WebCore.LayoutSize
}

private func snappedGraphicsLayer(
    _ offset: WebCore.LayoutSize,
    _ size: WebCore.LayoutSize,
    _ renderer: WebCore.RenderLayerModelObject
) -> SnappedRectInfo {
    let graphicsLayerRect = WebCore.LayoutRect(WebCore.toLayoutPoint(offset), size)
    let snappedRect = WebCore.LayoutRect(WebCore.snapRectToDevicePixelsIfNeeded(graphicsLayerRect, renderer))
    return SnappedRectInfo(snappedRect: snappedRect, snapDelta: WebCore.toLayoutSize(snappedRect.location()) - offset)
}

private func computeOffsetFromAncestorGraphicsLayer(
    _ compositedAncestor: WebCore.RenderLayer?,
    _ location: WebCore.LayoutPoint,
    _ pixelSnappingScaleFactor: Float
) -> WebCore.LayoutSize {
    guard let compositedAncestor else {
        return WebCore.toLayoutSize(location)
    }

    // FIXME: This is a workaround until after webkit.org/b/162634 gets fixed. ancestorSubpixelOffsetFromRenderer
    // could be stale when a dynamic composited state change triggers a pre-order updateGeometry() traversal.
    let ancestorBacking = compositedAncestor.backing()!
    let ancestorSubpixelOffsetFromRenderer = ancestorBacking.subpixelOffsetFromRenderer()
    let ancestorCompositedBounds = ancestorBacking.compositedBounds()
    let floored = WebCore.toLayoutSize(
        WebCore.LayoutPoint(
            WebCore.floorPointToDevicePixels(
                moved(ancestorCompositedBounds.location(), back: ancestorSubpixelOffsetFromRenderer),
                pixelSnappingScaleFactor
            )
        )
    )
    let ancestorRendererOffsetFromAncestorGraphicsLayer = negated(floored + ancestorSubpixelOffsetFromRenderer)
    return ancestorRendererOffsetFromAncestorGraphicsLayer + WebCore.toLayoutSize(location)
}

// FIXME: Make this private once a private type links under ThinLTO on Windows ("Invalid weak external").
struct ComputedOffsets {
    let renderLayer: WebCore.RenderLayer
    let compositingAncestor: WebCore.RenderLayer?
    // Location is relative to the renderer.
    let location: WebCore.LayoutPoint
    let parentGraphicsLayerOffset: WebCore.LayoutSize
    let primaryGraphicsLayerOffset: WebCore.LayoutSize
    let pixelSnappingScaleFactor: Float
    var cachedFromAncestorGraphicsLayer: WebCore.LayoutSize?
    var cachedFromParentGraphicsLayer: WebCore.LayoutSize?
    var cachedFromPrimaryGraphicsLayer: WebCore.LayoutSize?

    init(
        _ renderLayer: WebCore.RenderLayer,
        _ compositingAncestor: WebCore.RenderLayer?,
        _ localRect: WebCore.LayoutRect,
        _ parentGraphicsLayerRect: WebCore.LayoutRect,
        _ primaryGraphicsLayerRect: WebCore.LayoutRect
    ) {
        self.renderLayer = renderLayer
        self.compositingAncestor = compositingAncestor
        self.location = localRect.location()
        self.parentGraphicsLayerOffset = WebCore.toLayoutSize(parentGraphicsLayerRect.location())
        self.primaryGraphicsLayerOffset = WebCore.toLayoutSize(primaryGraphicsLayerRect.location())
        self.pixelSnappingScaleFactor = renderLayer.renderer().document().pixelSnappingScaleFactor()
    }

    mutating func fromParentGraphicsLayer() -> WebCore.LayoutSize {
        if let offset = cachedFromParentGraphicsLayer {
            return offset
        }
        let offset = fromAncestorGraphicsLayer() - parentGraphicsLayerOffset
        cachedFromParentGraphicsLayer = offset
        return offset
    }

    mutating func fromPrimaryGraphicsLayer() -> WebCore.LayoutSize {
        if let offset = cachedFromPrimaryGraphicsLayer {
            return offset
        }
        let offset = fromAncestorGraphicsLayer() - parentGraphicsLayerOffset - primaryGraphicsLayerOffset
        cachedFromPrimaryGraphicsLayer = offset
        return offset
    }

    private mutating func fromAncestorGraphicsLayer() -> WebCore.LayoutSize {
        if let offset = cachedFromAncestorGraphicsLayer {
            return offset
        }
        let localPointInAncestorRenderLayerCoords = renderLayer.convertToLayerCoords(
            compositingAncestor,
            location,
            WebCore.RenderLayer.AdjustForColumns
        )
        let offset = computeOffsetFromAncestorGraphicsLayer(
            compositingAncestor,
            localPointInAncestorRenderLayerCoords,
            pixelSnappingScaleFactor
        )
        cachedFromAncestorGraphicsLayer = offset
        return offset
    }
}

extension WebCore.RenderLayerBacking {
    fileprivate func computePrimaryGraphicsLayerRect(
        _ compositedAncestor: WebCore.RenderLayer?,
        _ parentGraphicsLayerRect: WebCore.LayoutRect
    ) -> WebCore.LayoutRect {
        var compositedBoundsOffset = ComputedOffsets(
            m_owningLayer,
            compositedAncestor,
            compositedBounds(),
            parentGraphicsLayerRect,
            WebCore.LayoutRect()
        )
        return WebCore.LayoutRect(
            WebCore.encloseRectToDevicePixels(
                WebCore.LayoutRect(WebCore.toLayoutPoint(compositedBoundsOffset.fromParentGraphicsLayer()), compositedBounds().size()),
                pixelSnappingScaleFactor()
            )
        )
    }

    // FIXME: See if we need this now that updateGeometry() is always called in post-order traversal.
    @cxx
    @implementation
    public func computeParentGraphicsLayerRect(_ compositedAncestor: WebCore.RenderLayer?) -> WebCore.LayoutRect {
        guard let compositedAncestor, let ancestorBacking = compositedAncestor.backing() else {
            return WebCore.LayoutRect(renderer().view().documentRect())
        }

        var parentGraphicsLayerRect = WebCore.LayoutRect()
        if m_owningLayer.isInsideFragmentedFlow() {
            // FIXME: flows/columns need work.
            var ancestorCompositedBounds = ancestorBacking.compositedBounds()
            ancestorCompositedBounds.setLocation(WebCore.LayoutPoint())
            parentGraphicsLayerRect = ancestorCompositedBounds
        }

        guard let ancestorRenderBox = compositedAncestor.renderer().asRenderBox() else {
            return parentGraphicsLayerRect
        }

        if ancestorBacking.hasClippingLayer() {
            // If the compositing ancestor has a layer to clip children, we parent in that, and therefore position relative to it.
            let clippingBox = clippingLayerBox(ancestorBacking.renderer())
            let clippingBoxOffset = computeOffsetFromAncestorGraphicsLayer(
                compositedAncestor,
                clippingBox.location(),
                pixelSnappingScaleFactor()
            )
            parentGraphicsLayerRect = snappedGraphicsLayer(clippingBoxOffset, clippingBox.size(), renderer()).snappedRect
        }

        if compositedAncestor.hasCompositedScrollableOverflow() {
            let scrollableArea = compositedAncestor.scrollableArea()!

            let ancestorCompositedBounds = ancestorBacking.compositedBounds()
            let scrollContainerBox = ancestorRenderBox.paddingBoxRect()
            let scrollOffset = scrollableArea.scrollOffsetForSwift()
            var scrolledContentsLocation =
                WebCore.toLayoutSize(scrollContainerBox.location()) - WebCore.toLayoutSize(ancestorCompositedBounds.location())
            if !ancestorBacking.hasClippingLayer() {
                // Match the pixel-snapped position of the ancestor's scroll container layer (see updateGeometry()).
                let scrollContainerOffset = computeOffsetFromAncestorGraphicsLayer(
                    compositedAncestor,
                    scrollContainerBox.location(),
                    pixelSnappingScaleFactor()
                )
                scrolledContentsLocation = WebCore.toLayoutSize(
                    snappedGraphicsLayer(scrollContainerOffset, scrollContainerBox.size(), renderer()).snappedRect.location()
                )
            }
            let location = scrolledContentsLocation - WebCore.toLayoutSize(WebCore.LayoutPoint(scrollOffset))
            parentGraphicsLayerRect = WebCore.LayoutRect(WebCore.toLayoutPoint(location), scrollContainerBox.size())
        }

        return parentGraphicsLayerRect
    }

    @cxx
    @implementation
    public func updateClippingStackLayerGeometry(
        _ stack: WebCore.RenderLayerBacking.ClippingStackName,
        _ compositedAncestor: WebCore.RenderLayer?,
        _ parentGraphicsLayerRect: WebCore.LayoutRect
    ) -> WebCore.LayoutRect {
        // All clipRects in the stack are computed relative to m_owningLayer, so convert them back to compositedAncestor.
        let offsetFromCompositedAncestor = WebCore.toLayoutSize(
            m_owningLayer.convertToLayerCoords(compositedAncestor, WebCore.LayoutPoint(), WebCore.RenderLayer.AdjustForColumns)
        )
        var lastClipLayerRect = parentGraphicsLayerRect

        let pixelSnappingScaleFactor = self.pixelSnappingScaleFactor()
        guard let clippingStackObj = clippingStack(stack) else {
            preconditionFailure()
        }
        for index in 0..<clippingStackObj.entryCount() {
            let clipRect = clippingStackObj.entryClipRect(index)
            let clippingOffset = computeOffsetFromAncestorGraphicsLayer(
                compositedAncestor,
                moved(clipRect.location(), by: offsetFromCompositedAncestor),
                pixelSnappingScaleFactor
            )
            let snappedClippingLayerRect = snappedGraphicsLayer(clippingOffset, clipRect.size(), renderer()).snappedRect

            guard let clippingLayer = clippingStackObj.entryLayer(index, .Clipping) else {
                preconditionFailure()
            }
            let clippingLayerPosition =
                WebCore.toLayoutSize(snappedClippingLayerRect.location()) - WebCore.toLayoutSize(lastClipLayerRect.location())
            clippingLayer.setPosition(floatPoint(WebCore.toLayoutPoint(clippingLayerPosition)))
            clippingLayer.setSize(floatSize(snappedClippingLayerRect.size()))

            updateClippingStackEntryContentsClipping(stack, index, floatSize(snappedClippingLayerRect.size()))

            lastClipLayerRect = snappedClippingLayerRect

            if clippingStackObj.entryIsOverflowScroll(index) {
                var scrollOffset = WebCore.ScrollOffset()
                if let scrollableArea = clippingStackObj.entryRenderLayer(index)?.scrollableArea() {
                    scrollOffset = scrollableArea.scrollOffsetForSwift()
                }

                // scrollingLayer size and position are always 0,0.
                guard let scrollingLayer = clippingStackObj.entryLayer(index, .Scrolling) else {
                    preconditionFailure()
                }
                scrollingLayer.setBoundsOrigin(WebCore.FloatPoint(scrollOffset))
                // Wraps at INT_MIN, as int negation does in practice.
                lastClipLayerRect.moveBy(WebCore.LayoutPoint(WebCore.IntPoint(0 &- scrollOffset.x(), 0 &- scrollOffset.y())))
            }
        }

        return lastClipLayerRect
    }

    @cxx
    @implementation
    public func updateAnimationExtent() {
        var animationExtent = WebCore.RenderLayer.OptionalFloatRect()
        if rendererIsRunningOrAboutToRunAcceleratedTransformRelatedAnimation() {
            var animatedBounds = WebCore.LayoutRect()
            if m_owningLayer.getOverlapBoundsIncludingChildrenAccountingForTransformAnimations(
                &animatedBounds,
                WebCore.RenderLayer.CalculateLayerBoundsFlags(WebCore.RenderLayer.IncludeCompositedDescendants)
            ) {
                animationExtent = WebCore.RenderLayer.OptionalFloatRect(floatRect(animatedBounds))
            }
        }
        requiredGraphicsLayer(.Primary).setAnimationExtent(animationExtent)
    }

    fileprivate func updateScrollOffset(_ scrollOffset: WebCore.ScrollOffset) {
        let scrollableArea = m_owningLayer.scrollableArea()!

        if scrollableArea.currentScrollTypeForSwift() == .User {
            // If scrolling is happening externally, we don't want to touch the layer bounds origin here because that will cause jitter.
            requiredGraphicsLayer(.ScrollContainer).syncBoundsOrigin(WebCore.FloatPoint(scrollOffset))
            scrollableArea.setRequiresScrollPositionReconciliation(true)
        } else {
            // Note that we implement the contents offset via the bounds origin on this layer, rather than a position on the sublayer.
            requiredGraphicsLayer(.ScrollContainer).setBoundsOrigin(WebCore.FloatPoint(scrollOffset))
            scrollableArea.setRequiresScrollPositionReconciliation(false)
        }

        assert(requiredGraphicsLayer(.ScrolledContents).positionForSwift().isZero())
    }

    @cxx
    @implementation
    public func updateGeometry(_ compositedAncestor: WebCore.RenderLayer?) {
        assert(!m_owningLayer.normalFlowListDirty())
        assert(!m_owningLayer.zOrderListsDirty())
        assert(!renderer().view().needsLayout())

        let pixelSnappingScaleFactor = self.pixelSnappingScaleFactor()

        updateTransform()
        updateOpacity()
        updateFilters(renderer()[.Style])
        updateBackdropFilters(renderer()[.Style])
        #if canImport(Darwin) // HAVE(CORE_MATERIAL)
        updateAppleVisualEffect(renderer()[.Style])
        #endif
        _ = updateBackdropRoot()
        updateScreenCaptureProtection()
        updateIsHostedInSpatialPortalSceneForSwift()
        updateBlendMode()
        updateContentsScalingFilters()

        if WebCore.RenderLayerBacking.videoEnabledForSwift() {
            updateVideoGravity()
        }

        assert(isSameRenderLayer(compositedAncestor, m_owningLayer.ancestorCompositingLayer()))
        var parentGraphicsLayerRect = computeParentGraphicsLayerRect(compositedAncestor)

        // If our content is being used in a view-transition, then all positioning is handled using a synthesized 'transform' property on
        // the wrapping
        // ::view-transition-new element. Set the parent graphics layer rect to that of the pseudo, adjusted into coordinates of the parent
        // layer.
        if let captureOverflowRect = viewTransitionCaptureOverflowRect() {
            var computedOffsets = ComputedOffsets(
                m_owningLayer,
                compositedAncestor,
                captureOverflowRect,
                WebCore.LayoutRect(),
                WebCore.LayoutRect()
            )
            parentGraphicsLayerRect = WebCore.LayoutRect(
                WebCore.snapRectToDevicePixelsIfNeeded(
                    WebCore.LayoutRect(WebCore.toLayoutPoint(computedOffsets.fromParentGraphicsLayer()), captureOverflowRect.size()),
                    renderer()
                )
            )
        }

        if clippingStack(.Ancestor) != nil {
            parentGraphicsLayerRect = updateClippingStackLayerGeometry(.Ancestor, compositedAncestor, parentGraphicsLayerRect)
        }

        let primaryGraphicsLayerRect = computePrimaryGraphicsLayerRect(compositedAncestor, parentGraphicsLayerRect)

        var compositedBoundsOffset = ComputedOffsets(
            m_owningLayer,
            compositedAncestor,
            compositedBounds(),
            parentGraphicsLayerRect,
            primaryGraphicsLayerRect
        )
        var rendererOffset = ComputedOffsets(
            m_owningLayer,
            compositedAncestor,
            WebCore.LayoutRect(),
            parentGraphicsLayerRect,
            primaryGraphicsLayerRect
        )

        m_compositedBoundsOffsetFromGraphicsLayer = compositedBoundsOffset.fromPrimaryGraphicsLayer()

        var primaryLayerPosition = primaryGraphicsLayerRect.location()

        // FIXME: reflections should force transform-style to be flat in the style: https://bugs.webkit.org/show_bug.cgi?id=106959
        let preserves3D = renderer()[.Style].usedTransformStyle3D() == .Preserve3D && !renderer().hasReflection()

        if let viewportAnchorLayer = graphicsLayerForSwift(.ViewportAnchor) {
            if let viewportClippingLayer = graphicsLayerForSwift(.ViewportClipping) {
                assert(isSameRenderLayer(compositedAncestor, renderer().view().layer()))
                var fixedPositionRect = renderer().view().frameView().rectForFixedPositionLayout()
                if let ancestorStack = clippingStack(.Ancestor) {
                    for index in 0..<ancestorStack.entryCount() {
                        if let clippingLayer = ancestorStack.entryLayer(index, .Clipping) {
                            fixedPositionRect.move(negated(WebCore.toLayoutSize(WebCore.LayoutPoint(clippingLayer.positionForSwift()))))
                        }
                    }
                }

                // RenderView's layer has a non-zero offsetFromGraphicsLayer in RTL content; we have to account
                // for that to map rectForFixedPositionLayout from content to GraphicsLayer coordinates.
                let renderViewLayer = renderer().view().layer()!
                assert(renderViewLayer.isComposited())
                fixedPositionRect.move(renderViewLayer.backing()!.contentOffsetInCompositingLayer())

                viewportClippingLayer.setPosition(floatPoint(fixedPositionRect.location()))
                viewportClippingLayer.setSize(floatSize(fixedPositionRect.size()))
                primaryLayerPosition = moved(primaryLayerPosition, by: negated(WebCore.toLayoutSize(fixedPositionRect.location())))
            }
            viewportAnchorLayer.setPosition(floatPoint(primaryLayerPosition))
            primaryLayerPosition = WebCore.LayoutPoint()
        }

        setNeedsFixedContainerEdgesUpdateIfNeeded()

        if let systemPreviewWrapperLayer = systemPreviewWrapperLayerForSwift() {
            systemPreviewWrapperLayer.setPreserves3D(preserves3D)
            systemPreviewWrapperLayer.setPosition(floatPoint(primaryLayerPosition))
            primaryLayerPosition = WebCore.LayoutPoint()
            systemPreviewWrapperLayer.setSize(floatSize(primaryGraphicsLayerRect.size()))
        }

        if let contentsContainmentLayer = graphicsLayerForSwift(.ContentsContainment) {
            contentsContainmentLayer.setPreserves3D(preserves3D)
            contentsContainmentLayer.setPosition(floatPoint(primaryLayerPosition))
            primaryLayerPosition = WebCore.LayoutPoint()
            // Use the same size as m_graphicsLayer so transforms behave correctly.
            contentsContainmentLayer.setSize(floatSize(primaryGraphicsLayerRect.size()))
        }

        let graphicsLayer = self.requiredGraphicsLayer(.Primary)
        updateAnimationExtent()
        graphicsLayer.setPreserves3D(preserves3D)
        graphicsLayer.setBackfaceVisibility(renderer()[.Style].backfaceVisibility() == .Visible)

        graphicsLayer.setPosition(floatPoint(primaryLayerPosition))
        graphicsLayer.setSize(floatSize(primaryGraphicsLayerRect.size()))
        if hasTiledBackingFlatteningLayer() {
            childContainmentLayer()!.setSize(floatSize(primaryGraphicsLayerRect.size()))
        }

        // Compute renderer offset from primary graphics layer. Note that primaryGraphicsLayerRect is in parentGraphicsLayer's coordinate
        // system which is not necessarily
        // the same as the ancestor graphics layer.
        let oldSubpixelOffsetFromRenderer = m_subpixelOffsetFromRenderer
        let primaryGraphicsLayerOffsetFromRenderer = computeOffsetFromRenderer(
            negated(rendererOffset.fromPrimaryGraphicsLayer()),
            pixelSnappingScaleFactor
        )
        m_subpixelOffsetFromRenderer = primaryGraphicsLayerOffsetFromRenderer.subpixelOffset
        m_hasSubpixelRounding =
            !m_subpixelOffsetFromRenderer.isZero() || !isSameLayoutSize(compositedBounds().size(), primaryGraphicsLayerRect.size())

        if !isSameFloatSize(floatSize(primaryGraphicsLayerOffsetFromRenderer.devicePixelOffset), graphicsLayer.offsetFromRenderer()) {
            graphicsLayer.setOffsetFromRenderer(floatSize(primaryGraphicsLayerOffsetFromRenderer.devicePixelOffset), .Set)
        }

        // If we have a layer that clips children, position it.
        var clippingBox = WebCore.LayoutRect()
        if let clipLayer = clippingLayer() {
            // clipLayer is the m_childContainmentLayer.
            clippingBox = clippingLayerBox(renderer())
            // Clipping layer is parented in the primary graphics layer.
            let clipBoxOffsetFromGraphicsLayer = WebCore.toLayoutSize(clippingBox.location()) + rendererOffset.fromPrimaryGraphicsLayer()
            let snappedClippingGraphicsLayer = snappedGraphicsLayer(clipBoxOffsetFromGraphicsLayer, clippingBox.size(), renderer())
            clipLayer.setPosition(floatPoint(snappedClippingGraphicsLayer.snappedRect.location()))
            clipLayer.setSize(floatSize(snappedClippingGraphicsLayer.snappedRect.size()))
            clipLayer.setOffsetFromRenderer(
                floatSize(WebCore.toLayoutSize(moved(clippingBox.location(), back: snappedClippingGraphicsLayer.snapDelta))),
                .Set
            )

            if renderer().hasClipPath() || renderer()[.Style].hasBorderRadius() {
                clipLayer.setContentsClippingRect(innerBorderShapeContentsClippingRect(clipLayer.offsetFromRenderer()))
            } else {
                clipLayer.setContentsClippingRect(
                    WebCore.FloatRoundedRect(
                        WebCore.FloatRect(WebCore.FloatPoint(), floatSize(snappedClippingGraphicsLayer.snappedRect.size())),
                        WebCore.CornerRadii()
                    )
                )
            }

            setClippingLayerContentsClipShapePath(clipLayer)
        }

        if maskLayer() != nil {
            updateMaskingLayerGeometry()
        }

        updateChildrenTransformAndAnchorPoint(primaryGraphicsLayerRect, rendererOffset.fromParentGraphicsLayer())

        if let reflectionLayer = m_owningLayer.reflectionLayer(), reflectionLayer.isComposited() {
            let reflectionBacking = reflectionLayer.backing()!
            reflectionBacking.updateGeometry(m_owningLayer)

            // The reflection layer has the bounds of m_owningLayer.reflectionLayer(),
            // but the reflected layer is the bounds of this layer, so we need to position it appropriately.
            let layerBounds = floatRect(compositedBounds())
            let reflectionLayerBounds = floatRect(reflectionBacking.compositedBounds())
            reflectionBacking.requiredGraphicsLayer(.Primary)
                .setReplicatedLayerPosition(
                    WebCore.FloatPoint(layerBounds.x() - reflectionLayerBounds.x(), layerBounds.y() - reflectionLayerBounds.y())
                )
        }

        if let scrollContainerLayer = graphicsLayerForSwift(.ScrollContainer) {
            let scrolledContentsLayer = requiredGraphicsLayer(.ScrolledContents)
            let scrollContainerBox = renderer().asRenderBox()!.paddingBoxRect()
            let parentLayerBounds = clippingLayer() != nil ? scrollContainerBox : compositedBounds()

            let unsnappedScrollContainerPosition =
                WebCore.toLayoutSize(scrollContainerBox.location()) - WebCore.toLayoutSize(parentLayerBounds.location())
            var scrollContainerSnapOffset = WebCore.LayoutSize()
            if clippingLayer() == nil {
                // Snap the same way the clipping layers of descendants are snapped (see updateClippingStackLayerGeometry()),
                // so that content clipped by this layer and content clipped by those layers agree on the first device pixel row.
                // The scrolled contents must not move along with the clip, so the offset from the renderer absorbs the snap.
                let scrollContainerOffsetFromGraphicsLayer =
                    WebCore.toLayoutSize(scrollContainerBox.location()) + rendererOffset.fromPrimaryGraphicsLayer()
                let snappedScrollContainerPosition = snappedGraphicsLayer(
                    scrollContainerOffsetFromGraphicsLayer,
                    scrollContainerBox.size(),
                    renderer()
                )
                .snappedRect.location()
                scrollContainerSnapOffset = WebCore.toLayoutSize(snappedScrollContainerPosition) - unsnappedScrollContainerPosition
            }
            let scrollContainerPosition = unsnappedScrollContainerPosition + scrollContainerSnapOffset
            scrollContainerLayer.setPosition(
                WebCore.FloatPoint(scrollContainerPosition.width().toFloat(), scrollContainerPosition.height().toFloat())
            )
            scrollContainerLayer.setSize(
                WebCore.FloatSize(WebCore.roundedIntSize(WebCore.LayoutSize(scrollContainerBox.width(), scrollContainerBox.height())))
            )

            let scrollableArea = m_owningLayer.scrollableArea()!

            let scrollOffset = scrollableArea.scrollOffsetForSwift()
            updateScrollOffset(scrollOffset)

            let oldScrollingLayerOffset = scrollContainerLayer.offsetFromRenderer()
            scrollContainerLayer.setOffsetFromRenderer(
                floatSize(WebCore.toLayoutSize(scrollContainerBox.location()) + scrollContainerSnapOffset),
                .Set
            )

            let paddingBoxOffsetChanged = !isSameFloatSize(oldScrollingLayerOffset, scrollContainerLayer.offsetFromRenderer())

            let scrollSize = WebCore.FloatSize(WebCore.IntSize(scrollableArea.scrollWidth(), scrollableArea.scrollHeight()))
            if !isSameFloatSize(scrollSize, scrolledContentsLayer.sizeForSwift()) || paddingBoxOffsetChanged {
                scrolledContentsLayer.setNeedsDisplay()
            }

            scrolledContentsLayer.setSize(scrollSize)
            scrolledContentsLayer.setScrollOffset(scrollOffset, .DoNotSet)
            scrolledContentsLayer.setOffsetFromRenderer(
                floatSize(WebCore.toLayoutSize(scrollContainerBox.location()) + scrollContainerSnapOffset),
                .DoNotSet
            )

            adjustTiledBackingCoverage()
        }

        if let overflowControlsContainer = graphicsLayerForSwift(.OverflowControlsContainer) {
            let overflowControlsBox = renderer().asRenderBox()!.paddingBoxRectIncludingScrollbar()
            let boxOffsetFromGraphicsLayer =
                WebCore.toLayoutSize(overflowControlsBox.location()) + rendererOffset.fromPrimaryGraphicsLayer()
            let snappedBoxInfo = snappedGraphicsLayer(boxOffsetFromGraphicsLayer, overflowControlsBox.size(), renderer())

            overflowControlsContainer.setPosition(floatPoint(snappedBoxInfo.snappedRect.location()))
            overflowControlsContainer.setSize(floatSize(snappedBoxInfo.snappedRect.size()))
            overflowControlsContainer.setMasksToBounds(true)
        }

        // Computes the base size and offset shared by the foreground layer and the SVG segment overlay
        // layers. All of them start from the primary graphics layer's geometry. A segment paints only part
        // of the content, but which part is decided by its range in the flat item list, not by geometry, so
        // every overlay starts at this full size and gets cropped down to its slice.
        // FIXME: an overlay crops only the far (bottom-right) edge of its backing, never the near
        // (top-left) edge, so it keeps the primary layer's origin and stays larger than its slice.
        // Cropping the near edge too would move that origin and shift the paint coordinate system. Making
        // that work reliably needs a follow-up investigation.
        func foregroundLikeGeometry() -> (
            size: WebCore.FloatSize, offset: WebCore.FloatSize, needsDisplay: WebCore.GraphicsLayer.ShouldSetNeedsDisplay
        ) {
            if let scrolledContentsLayer = graphicsLayerForSwift(.ScrolledContents) {
                let offsetFromRenderer = scrolledContentsLayer.offsetFromRenderer()
                let scrollOffset = floatSize(WebCore.toLayoutSize(WebCore.LayoutPoint(scrolledContentsLayer.scrollOffset())))
                return (
                    scrolledContentsLayer.sizeForSwift(),
                    WebCore.FloatSize(
                        offsetFromRenderer.width() - scrollOffset.width(),
                        offsetFromRenderer.height() - scrollOffset.height()
                    ), .DoNotSet
                )
            }
            if hasClippingLayer() {
                // If we have a clipping layer (which clips descendants), then the foreground layer is a child of it,
                // so that it gets correctly sorted with children. In that case, position relative to the clipping layer.
                return (floatSize(clippingBox.size()), floatSize(WebCore.toLayoutSize(clippingBox.location())), .Set)
            }
            return (floatSize(primaryGraphicsLayerRect.size()), graphicsLayer.offsetFromRenderer(), .Set)
        }

        if let foregroundLayer = graphicsLayerForSwift(.Foreground) {
            let geometry = foregroundLikeGeometry()
            foregroundLayer.setPosition(WebCore.FloatPoint())
            foregroundLayer.setSize(geometry.size)
            foregroundLayer.setOffsetFromRenderer(geometry.offset, geometry.needsDisplay)
        }

        if hasSVGPaintOrderSegments() {
            let geometry = foregroundLikeGeometry()
            updateSVGSegmentLayerGeometry(geometry.size, geometry.offset, geometry.needsDisplay)
        }

        updateSystemPreviewBadgeGeometryIfNeeded()

        if let backgroundLayer = graphicsLayerForSwift(.Background) {
            var backgroundPosition: WebCore.FloatPoint
            var backgroundSize: WebCore.FloatSize
            if backgroundLayerPaintsFixedRootBackground() {
                let frameView = renderer().view().frameView()
                backgroundPosition = floatPoint(frameView.scrollPositionForFixedPosition())
                backgroundSize = WebCore.FloatSize(frameView.layoutSize())
            } else {
                let boundingBox = renderer().objectBoundingBox()
                backgroundPosition = boundingBox.location()
                backgroundSize = boundingBox.size()
            }
            backgroundLayer.setPosition(backgroundPosition)
            backgroundLayer.setSize(backgroundSize)
            backgroundLayer.setOffsetFromRenderer(graphicsLayer.offsetFromRenderer(), .Set)
        }

        // If this layer was created just for clipping or to apply perspective, it doesn't need its own backing store.
        let ancestorCompositedBounds = compositedAncestor.map { $0.backing()!.compositedBounds() } ?? WebCore.LayoutRect()
        setRequiresOwnBackingStore(
            compositor()
                .requiresOwnBackingStore(
                    m_owningLayer,
                    compositedAncestor,
                    WebCore.LayoutRect(WebCore.toLayoutPoint(compositedBoundsOffset.fromParentGraphicsLayer()), compositedBounds().size()),
                    ancestorCompositedBounds
                )
        )
        updateBackdropFiltersGeometry()
        updateAfterWidgetResize()

        positionOverflowControlsLayers()

        if subpixelOffsetFromRendererChanged(oldSubpixelOffsetFromRenderer, m_subpixelOffsetFromRenderer, pixelSnappingScaleFactor)
            && canIssueSetNeedsDisplay()
        {
            setContentsNeedDisplay(.Clip)
        }

        rendererSizeMayHaveChanged()
    }

    @cxx
    @implementation
    public func adjustOverflowControlsPositionRelativeToAncestor(_ borrowedAncestorLayer: borrowing WebCore.RenderLayer) {
        let ancestorLayer = copy borrowedAncestorLayer
        assert(graphicsLayerForSwift(.OverflowControlsContainer) != nil)
        assert(ancestorLayer.isComposited())
        if ancestorLayer.backing() == nil {
            return
        }

        var parentGraphicsLayerRect = computeParentGraphicsLayerRect(ancestorLayer)
        let primaryGraphicsLayerRect = computePrimaryGraphicsLayerRect(ancestorLayer, parentGraphicsLayerRect)

        let overflowControlsRect = renderer().asRenderBox()!.paddingBoxRectIncludingScrollbar()

        if clippingStack(.OverflowControlsHost) != nil {
            parentGraphicsLayerRect = updateClippingStackLayerGeometry(.OverflowControlsHost, ancestorLayer, parentGraphicsLayerRect)
        }

        var rendererOffset = ComputedOffsets(
            m_owningLayer,
            ancestorLayer,
            WebCore.LayoutRect(),
            parentGraphicsLayerRect,
            primaryGraphicsLayerRect
        )

        let boxOffsetFromGraphicsLayer = WebCore.toLayoutSize(overflowControlsRect.location()) + rendererOffset.fromParentGraphicsLayer()
        let snappedBoxInfo = snappedGraphicsLayer(boxOffsetFromGraphicsLayer, overflowControlsRect.size(), renderer())

        let overflowControlsContainer = requiredGraphicsLayer(.OverflowControlsContainer)
        overflowControlsContainer.setPosition(floatPoint(snappedBoxInfo.snappedRect.location()))
        overflowControlsContainer.setSize(floatSize(snappedBoxInfo.snappedRect.size()))
    }

    @cxx
    @implementation
    public func compositedBoundsIncludingMargin() -> WebCore.LayoutRect {
        guard let tiledBacking = tiledBacking(), tiledBacking.hasMargins() else {
            return compositedBounds()
        }

        var boundsIncludingMargin = compositedBounds()
        let leftMarginWidth = WebCore.LayoutUnit(tiledBacking.leftMarginWidth())
        let topMarginHeight = WebCore.LayoutUnit(tiledBacking.topMarginHeight())

        boundsIncludingMargin.move(negated(WebCore.LayoutSize(leftMarginWidth, topMarginHeight)))
        boundsIncludingMargin.expand(
            WebCore.LayoutSize(leftMarginWidth, topMarginHeight)
                + WebCore.LayoutSize(
                    WebCore.LayoutUnit(tiledBacking.rightMarginWidth()),
                    WebCore.LayoutUnit(tiledBacking.bottomMarginHeight())
                )
        )

        return boundsIncludingMargin
    }
}

// MARK: - Display

extension WebCore.RenderLayerBacking {
    @cxx
    @implementation
    public func setContentsNeedDisplay(_ shouldClip: WebCore.GraphicsLayerShouldClipToLayer) {
        assert(!paintsIntoCompositedAncestor())

        // Use the repaint as a trigger to re-evaluate direct compositing (which is never used on the root layer).
        if !m_owningLayer.isRenderViewLayer() {
            m_owningLayer.setNeedsCompositingConfigurationUpdate()
        }

        _ = m_owningLayer.invalidateEventRegion(.Paint)

        setNeedsTextBackdropUpdateForCustomColorMode()

        let frameView = renderer().view().frameView()
        if m_isMainFrameRenderViewLayer && frameView.isTrackingRepaints() {
            frameView.addTrackedRepaintRect(m_owningLayer.absoluteBoundingBoxForPainting())
        }

        if let graphicsLayer = graphicsLayerForSwift(.Primary), graphicsLayer.drawsContent() {
            // By default, setNeedsDisplay will clip to the size of the GraphicsLayer, which does not include margin tiles.
            // So if the TiledBacking has a margin that needs to be invalidated, we need to send in a rect to setNeedsDisplayInRect
            // that is large enough to include the margin. TiledBacking::bounds() includes the margin.
            let rectToRepaint: WebCore.FloatRect
            if let tiledBacking = tiledBacking() {
                rectToRepaint = WebCore.FloatRect(tiledBacking.bounds())
            } else {
                rectToRepaint = WebCore.FloatRect(WebCore.FloatPoint(), graphicsLayer.sizeForSwift())
            }
            graphicsLayer.setNeedsDisplayInRect(rectToRepaint, shouldClip)
        }

        if let foregroundLayer = graphicsLayerForSwift(.Foreground), foregroundLayer.drawsContent() {
            foregroundLayer.setNeedsDisplay()
        }

        for index in 0..<svgSegmentCountForSwift() {
            if let segmentLayer = svgSegmentLayerForSwift(index), segmentLayer.drawsContent() {
                segmentLayer.setNeedsDisplay()
            }
        }

        if let backgroundLayer = graphicsLayerForSwift(.Background), backgroundLayer.drawsContent() {
            backgroundLayer.setNeedsDisplay()
        }

        if let maskLayer = maskLayer(), maskLayer.drawsContent() {
            maskLayer.setNeedsDisplay()
        }

        if let scrolledContentsLayer = graphicsLayerForSwift(.ScrolledContents), scrolledContentsLayer.drawsContent() {
            scrolledContentsLayer.setNeedsDisplay()
        }

        setNeedsFixedContainerEdgesUpdateIfNeeded()
    }

    // r is in the coordinate space of the layer's render object
    @cxx
    @implementation
    public func setContentsNeedDisplayInRect(_ r: WebCore.LayoutRect, _ shouldClip: WebCore.GraphicsLayerShouldClipToLayer) {
        assert(!paintsIntoCompositedAncestor())

        // Use the repaint as a trigger to re-evaluate direct compositing (which is never used on the root layer).
        if !m_owningLayer.isRenderViewLayer() {
            m_owningLayer.setNeedsCompositingConfigurationUpdate()
        }

        _ = m_owningLayer.invalidateEventRegion(.Paint)

        setNeedsTextBackdropUpdateForCustomColorMode()

        let pixelSnappedRectForPainting = WebCore.snapRectToDevicePixelsIfNeeded(r, renderer())
        let frameView = renderer().view().frameView()
        if m_isMainFrameRenderViewLayer && frameView.isTrackingRepaints() {
            frameView.addTrackedRepaintRect(pixelSnappedRectForPainting)
        }

        let subpixelOffset = floatSize(m_subpixelOffsetFromRenderer)
        func setLayerNeedsDisplay(_ layer: WebCore.GraphicsLayer, scrollOffset: WebCore.FloatSize? = nil) {
            var layerDirtyRect = pixelSnappedRectForPainting
            let offsetFromRenderer = layer.offsetFromRenderer()
            if let scrollOffset {
                layerDirtyRect.move(
                    WebCore.FloatSize(
                        -offsetFromRenderer.width() + scrollOffset.width() - subpixelOffset.width(),
                        -offsetFromRenderer.height() + scrollOffset.height() - subpixelOffset.height()
                    )
                )
            } else {
                layerDirtyRect.move(
                    WebCore.FloatSize(
                        -offsetFromRenderer.width() - subpixelOffset.width(),
                        -offsetFromRenderer.height() - subpixelOffset.height()
                    )
                )
            }
            layer.setNeedsDisplayInRect(layerDirtyRect, shouldClip)
        }

        if let graphicsLayer = graphicsLayerForSwift(.Primary), graphicsLayer.drawsContent() {
            setLayerNeedsDisplay(graphicsLayer)
        }

        if let foregroundLayer = graphicsLayerForSwift(.Foreground), foregroundLayer.drawsContent() {
            setLayerNeedsDisplay(foregroundLayer)
        }

        setSVGSegmentLayersNeedDisplayInRect(pixelSnappedRectForPainting, shouldClip)

        // FIXME: need to split out repaints for the background.
        if let backgroundLayer = graphicsLayerForSwift(.Background), backgroundLayer.drawsContent() {
            setLayerNeedsDisplay(backgroundLayer)
        }

        if let maskLayer = maskLayer(), maskLayer.drawsContent() {
            setLayerNeedsDisplay(maskLayer)
        }

        if let scrolledContentsLayer = graphicsLayerForSwift(.ScrolledContents), scrolledContentsLayer.drawsContent() {
            var scrollOffset = WebCore.ScrollOffset()
            if let scrollableArea = m_owningLayer.scrollableArea() {
                scrollOffset = scrollableArea.scrollOffsetForSwift()
            }
            setLayerNeedsDisplay(scrolledContentsLayer, scrollOffset: floatSize(WebCore.toLayoutSize(WebCore.LayoutPoint(scrollOffset))))
        }

        setNeedsFixedContainerEdgesUpdateIfNeeded()
    }

    @cxx
    @implementation
    public func paintFlagsForLayer(_ borrowedGraphicsLayer: borrowing WebCore.GraphicsLayer) -> WebCore.RenderLayer.PaintLayerFlags {
        let graphicsLayer = copy borrowedGraphicsLayer
        var paintFlags = WebCore.RenderLayer.PaintLayerFlags()

        let paintingPhase = graphicsLayer.paintingPhase()
        if paintingPhase.contains(.Background) {
            paintFlags.add(WebCore.RenderLayer.PaintLayerFlags(.PaintingCompositingBackgroundPhase))
        }
        if paintingPhase.contains(.Foreground) {
            paintFlags.add(WebCore.RenderLayer.PaintLayerFlags(.PaintingCompositingForegroundPhase))
        }
        if paintingPhase.contains(.Mask) {
            paintFlags.add(WebCore.RenderLayer.PaintLayerFlags(.PaintingCompositingMaskPhase))
        }
        if paintingPhase.contains(.ClipPath) {
            paintFlags.add(WebCore.RenderLayer.PaintLayerFlags(.PaintingCompositingClipPathPhase))
        }
        if paintingPhase.contains(.ChildClippingMask) {
            paintFlags.add(WebCore.RenderLayer.PaintLayerFlags(.PaintingChildClippingMaskPhase))
        }
        if paintingPhase.contains(.OverflowContents) {
            paintFlags.add(WebCore.RenderLayer.PaintLayerFlags(.PaintingOverflowContents))
            paintFlags.add(WebCore.RenderLayer.PaintLayerFlags(.PaintingOverflowContentsRoot))
        }

        if paintingPhase.contains(.CompositedScroll) {
            if WebCore.RenderLayerBacking.isSameGraphicsLayer(graphicsLayer, self.graphicsLayerForSwift(.Primary)) {
                paintFlags.add(WebCore.RenderLayer.PaintLayerFlags(.PaintingOverflowContainer))
            }
        }

        if WebCore.RenderLayerBacking.isSameGraphicsLayer(graphicsLayer, graphicsLayerForSwift(.Background))
            && m_backgroundLayerPaintsFixedRootBackground
        {
            // Need PaintingCompositingForegroundPhase to walk child layers.
            paintFlags.add(WebCore.RenderLayer.PaintLayerFlags(.PaintingRootBackgroundOnly))
            paintFlags.add(WebCore.RenderLayer.PaintLayerFlags(.PaintingCompositingForegroundPhase))
        } else if compositor().fixedRootBackgroundLayer() != nil {
            paintFlags.add(WebCore.RenderLayer.PaintLayerFlags(.PaintingSkipRootBackground))
        }

        return paintFlags
    }

    @cxx
    @implementation
    public func updateDebugIndicators(_ showBorder: Bool, _ showRepaintCounter: Bool) {
        // The remote frame's process draws its own repaint counter at the same corner.
        let graphicsLayer = self.requiredGraphicsLayer(.Primary)
        graphicsLayer.setShowDebugBorder(showBorder)
        graphicsLayer.setShowRepaintCounter(showRepaintCounter && !rendererHostsRemoteFrame())

        // m_viewportAnchorLayer can't show layer borders because it's a structural layer.

        graphicsLayerForSwift(.ViewportClipping)?.setShowDebugBorder(showBorder)

        if let ancestorStack = clippingStack(.Ancestor) {
            for index in 0..<ancestorStack.entryCount() {
                guard let clippingLayer = ancestorStack.entryLayer(index, .Clipping) else {
                    preconditionFailure()
                }
                clippingLayer.setShowDebugBorder(showBorder)
            }
        }

        if let foregroundLayer = graphicsLayerForSwift(.Foreground) {
            foregroundLayer.setShowDebugBorder(showBorder)
            foregroundLayer.setShowRepaintCounter(showRepaintCounter)
        }

        for index in 0..<svgSegmentCountForSwift() {
            if let segmentLayer = svgSegmentLayerForSwift(index) {
                segmentLayer.setShowDebugBorder(showBorder)
                segmentLayer.setShowRepaintCounter(showRepaintCounter)
            }
        }

        graphicsLayerForSwift(.ContentsContainment)?.setShowDebugBorder(showBorder)

        if let childContainmentLayer = childContainmentLayer() {
            childContainmentLayer.setShowDebugBorder(showBorder)
            let showFrameProcessBorders = renderer().settings().showFrameProcessBorders() && m_owningLayer.isRenderViewLayer()
            // depth() is 1-based and counts through cross-process ancestor frames, so subtract 1 to keep the
            // mainframe's indicator unstaggered while nested frames offset further with each level of nesting. depth() is at
            // least 1, so this cannot wrap.
            let frameNestingDepth: UInt32 = showFrameProcessBorders ? frameTreeDepthForSwift() &- 1 : 0
            childContainmentLayer.setShowFrameProcessBorders(showFrameProcessBorders, frameNestingDepth, renderer().frame().frameID())
        }

        if let backgroundLayer = graphicsLayerForSwift(.Background) {
            backgroundLayer.setShowDebugBorder(showBorder)
            backgroundLayer.setShowRepaintCounter(showRepaintCounter)
        }

        if let maskLayer = maskLayer() {
            maskLayer.setShowDebugBorder(showBorder)
            maskLayer.setShowRepaintCounter(showRepaintCounter)
        }

        graphicsLayerForSwift(.HorizontalScrollbar)?.setShowDebugBorder(showBorder)
        graphicsLayerForSwift(.VerticalScrollbar)?.setShowDebugBorder(showBorder)
        graphicsLayerForSwift(.ScrollCorner)?.setShowDebugBorder(showBorder)
        graphicsLayerForSwift(.ScrollContainer)?.setShowDebugBorder(showBorder)

        if let scrolledContentsLayer = graphicsLayerForSwift(.ScrolledContents) {
            scrolledContentsLayer.setShowDebugBorder(showBorder)
            scrolledContentsLayer.setShowRepaintCounter(showRepaintCounter)
        }

        graphicsLayerForSwift(.OverflowControlsContainer)?.setShowDebugBorder(showBorder)
    }

    @cxx
    @implementation
    public func notifyFlushRequired(_ layer: WebCore.GraphicsLayer?) {
        if renderer().renderTreeBeingDestroyed() {
            return
        }

        compositor().notifyFlushRequired(layer)
    }

    @cxx
    @implementation
    public func notifySubsequentFlushRequired(_ layer: WebCore.GraphicsLayer?) {
        compositor().notifySubsequentFlushRequired(layer)
    }
}

// MARK: - Sublayer hierarchy, clipping boxes and transforms

private func scrollContainerLayerBox(_ renderBox: WebCore.RenderBox) -> WebCore.LayoutRect {
    renderBox.paddingBoxRect()
}

private func clippingLayerBox(_ renderer: WebCore.RenderLayerModelObject) -> WebCore.LayoutRect {
    var result = WebCore.LayoutRect.infiniteRect()
    if renderer.hasNonVisibleOverflow() {
        if let box = renderer.asRenderBox() {
            result = box.overflowClipRect(WebCore.LayoutPoint(), .IgnoreOverlayScrollbarSize, .BlockBackground)
        } else if let modelObject = renderer.asRenderSVGModelObject() {
            result = modelObject.overflowClipRect(WebCore.LayoutPoint(), .IgnoreOverlayScrollbarSize, .BlockBackground)
        }
        // overflow: clip on one axis only leaves the other axis infinite.
        result.makeRenderable()
    }

    if renderer.hasClip() {
        if let box = renderer.asRenderBox() {
            result.intersect(box.clipRect(WebCore.LayoutPoint()))
        }
    }

    return result
}

extension WebCore.RenderLayerBacking {
    @cxx
    @implementation
    func shouldSetContentsDisplayDelegate() -> Bool {
        if !renderer().isRenderHTMLCanvas() {
            return false
        }
        return WebCore.canvasCompositingStrategy(renderer()) == WebCore.CanvasAsLayerContents
    }

    /// Whether the primary graphics layer has a contents display delegate.
    @cxx
    @implementation
    public func hasContentsDisplayDelegate() -> Bool {
        graphicsLayerForSwift(.Primary)?.hasContentsDisplayDelegate() ?? false
    }

    fileprivate func updateTransform() {
        var transform = WebCore.TransformationMatrix()
        let renderer = self.renderer()
        if renderer.effectiveCapturedInViewTransition() {
            if let activeViewTransition = renderer.document().activeViewTransition() {
                if let viewTransitionCapture = activeViewTransition.viewTransitionNewPseudoForCapturedElement(renderer) {
                    transform.scaleBy(
                        Double(viewTransitionCapture.scale().width()),
                        Double(viewTransitionCapture.scale().height())
                    )
                    transform.translateRightBy(
                        viewTransitionCapture.captureContentInset().x().toDouble(),
                        viewTransitionCapture.captureContentInset().y().toDouble()
                    )
                }
                if m_owningLayer.isRenderViewLayer() {
                    let scrollPosition = renderer.view().frameView().scrollPosition()
                    transform.translateBy(Double(-scrollPosition.x()), Double(-scrollPosition.y()))
                }
            }
        } else if m_owningLayer.isTransformed() {
            m_owningLayer.updateTransformFromStyle(
                &transform,
                renderer[.Style],
                WebCore.RenderLayer.individualTransformOperations()
            )
        }

        let graphicsLayer = self.requiredGraphicsLayer(.Primary)
        if let contentsContainmentLayer = self.graphicsLayerForSwift(.ContentsContainment) {
            contentsContainmentLayer.setTransform(transform)
            graphicsLayer.setTransform(WebCore.TransformationMatrix())
        } else {
            graphicsLayer.setTransform(transform)
        }
    }

    fileprivate func viewTransitionCaptureOverflowRect() -> WebCore.LayoutRect? {
        if !renderer().effectiveCapturedInViewTransition() || renderer().element() == nil {
            return nil
        }
        guard let activeViewTransition = renderer().document().activeViewTransition(),
            let viewTransitionCapture = activeViewTransition.viewTransitionNewPseudoForCapturedElement(renderer())
        else {
            return nil
        }
        return viewTransitionCapture.captureOverflowRect()
    }

    /// The offset from the renderer's origin to the coordinate space of descendant graphics layers.
    @cxx
    @implementation
    public func offsetRelativeToRendererOriginForDescendantLayers() -> WebCore.LayoutSize {
        if graphicsLayerForSwift(.ScrolledContents) != nil {
            guard let box = renderer().asRenderBox() else {
                preconditionFailure()
            }
            return WebCore.toLayoutSize(scrollContainerLayerBox(box).location())
        }
        if hasClippingLayer() {
            return WebCore.toLayoutSize(clippingLayerBox(renderer()).location())
        }
        return WebCore.LayoutSize()
    }

    @cxx
    @implementation
    func hasCurrentTransformForGraphicsLayer(_ graphicsLayer: WebCore.GraphicsLayer?) -> Bool {
        let transformedLayer = graphicsLayerForSwift(.ContentsContainment) ?? self.graphicsLayerForSwift(.Primary)
        if !WebCore.RenderLayerBacking.isSameGraphicsLayer(graphicsLayer, transformedLayer) {
            return false
        }
        return m_owningLayer.isTransformed()
    }

    @cxx
    @implementation
    func currentTransformForGraphicsLayer() -> WebCore.TransformationMatrix {
        m_owningLayer.currentTransform(WebCore.RenderLayer.individualTransformOperations())
    }
}

// MARK: - Bounds, animated properties and testing

extension WebCore.RenderLayerBacking {
    @cxx
    @implementation
    public func compositedBounds() -> WebCore.LayoutRect {
        m_compositedBounds
    }

    @cxx
    @implementation
    public func setCompositedBounds(_ bounds: WebCore.LayoutRect) -> Bool {
        if isSameLayoutRect(bounds, m_compositedBounds) {
            return false
        }

        m_compositedBounds = bounds
        return true
    }

    @cxx
    @implementation
    public func contentOffsetInCompositingLayer() -> WebCore.LayoutSize {
        negated(WebCore.LayoutSize(m_compositedBounds.x(), m_compositedBounds.y())) + m_compositedBoundsOffsetFromGraphicsLayer
    }

    @cxx
    @implementation
    public func compositingLayerType() -> WebCore.CompositingLayerType {
        let graphicsLayer = self.requiredGraphicsLayer(.Primary)
        if graphicsLayer.usesContentsLayer() {
            return WebCore.MediaCompositingLayer
        }

        if graphicsLayer.drawsContent() {
            return graphicsLayer.tiledBacking() != nil ? WebCore.TiledCompositingLayer : WebCore.NormalCompositingLayer
        }

        return WebCore.ContainerCompositingLayer
    }

    @cxx
    @implementation
    public func backingStoreMemoryEstimate() -> Double {
        // Layers in m_ancestorClippingStack, m_contentsContainmentLayer and m_childContainmentLayer are just used for masking or
        // containment, so have no backing.
        var backingMemory = requiredGraphicsLayer(.Primary).backingStoreMemoryEstimate()
        if let foregroundLayer = graphicsLayerForSwift(.Foreground) {
            backingMemory += foregroundLayer.backingStoreMemoryEstimate()
        }
        for index in 0..<svgSegmentCountForSwift() {
            if let segmentLayer = svgSegmentLayerForSwift(index) {
                backingMemory += segmentLayer.backingStoreMemoryEstimate()
            }
        }
        if let backgroundLayer = graphicsLayerForSwift(.Background) {
            backingMemory += backgroundLayer.backingStoreMemoryEstimate()
        }
        if let maskLayer = maskLayer() {
            backingMemory += maskLayer.backingStoreMemoryEstimate()
        }

        if let scrolledContentsLayer = graphicsLayerForSwift(.ScrolledContents) {
            backingMemory += scrolledContentsLayer.backingStoreMemoryEstimate()
        }

        if let layer = graphicsLayerForSwift(.HorizontalScrollbar) {
            backingMemory += layer.backingStoreMemoryEstimate()
        }

        if let layer = graphicsLayerForSwift(.VerticalScrollbar) {
            backingMemory += layer.backingStoreMemoryEstimate()
        }

        if let layer = graphicsLayerForSwift(.ScrollCorner) {
            backingMemory += layer.backingStoreMemoryEstimate()
        }

        return backingMemory
    }

    /// Propagates display-list drawing configuration to the backing's graphics layers.
    @cxx
    @implementation
    public func setUsesDisplayListDrawing(_ usesDisplayListDrawing: Bool) {
        WebCore.RenderLayer.enterLayerFreeForbiddenScope()
        defer { WebCore.RenderLayer.leaveLayerFreeForbiddenScope() }
        // Note that this only affects the primary layer.
        let graphicsLayer = requiredGraphicsLayer(.Primary)
        if usesDisplayListDrawing == graphicsLayer.usesDisplayListDrawing() {
            return
        }

        graphicsLayer.setUsesDisplayListDrawing(usesDisplayListDrawing)
        if graphicsLayer.drawsContent() {
            graphicsLayer.setNeedsDisplay()
        }
    }

    /// Propagates display-list replay tracking configuration to the backing's graphics layers.
    @cxx
    @implementation
    public func setIsTrackingDisplayListReplay(_ isTrackingReplay: Bool) {
        WebCore.RenderLayer.enterLayerFreeForbiddenScope()
        defer { WebCore.RenderLayer.leaveLayerFreeForbiddenScope() }
        requiredGraphicsLayer(.Primary).setIsTrackingDisplayListReplay(isTrackingReplay)
    }

    @cxx
    @implementation
    public func purgeFrontBufferForTesting() {
        graphicsLayerForSwift(.Primary)?.purgeFrontBufferForTesting()
    }

    @cxx
    @implementation
    public func purgeBackBufferForTesting() {
        graphicsLayerForSwift(.Primary)?.purgeBackBufferForTesting()
    }

    @cxx
    @implementation
    public func markFrontBufferVolatileForTesting() {
        graphicsLayerForSwift(.Primary)?.markFrontBufferVolatileForTesting()
    }
}

private func isSameLayoutRect(_ a: WebCore.LayoutRect, _ b: WebCore.LayoutRect) -> Bool {
    a.x().rawValue() == b.x().rawValue() && a.y().rawValue() == b.y().rawValue() && a.width().rawValue() == b.width().rawValue()
        && a.height().rawValue() == b.height().rawValue()
}

// MARK: - Images and contents boxes

extension WebCore.RenderLayerBacking {
    // An image can be directly compositing if it's the sole content of the layer, and has no box decorations
    // that require painting. Direct compositing saves backing store.
    fileprivate func isDirectlyCompositedImage() -> Bool {
        // Cannot be painted, so it is composited whatever else the layer has.
        // FIXME: A clip, corner shape, or filter that has to be painted is not applied to it.
        if renderer().isRenderViewTransitionCapture() && viewTransitionCaptureHasDisplayOnlyImage() {
            return true
        }

        if isInPromotedSpatialPortalChildForSwift() {
            return false
        }

        if m_owningLayer.hasVisibleBoxDecorationsOrBackground() || m_owningLayer.shouldPaintWithFilters(.init()) || renderer().hasClip() {
            return false
        }

        if renderer()[.Style].borderHasNonRoundCornerShape() {
            return false
        }

        // Fixed layers that allow detaching won't have a backing store,
        // so using a directly composited image doesn't help (and has non-zero cost)
        if m_owningLayer.behavesAsFixed() && requiredGraphicsLayer(.Primary).allowsBackingStoreDetaching() {
            return false
        }

        if renderer().isRenderViewTransitionCapture() {
            return viewTransitionCaptureImageIsDirectlyComposited()
        }

        guard let imageRenderer = renderer().asRenderImage() else {
            return false
        }

        if WebCore.RenderLayerBacking.videoEnabledForSwift() && renderer().isRenderMedia() {
            return false
        }

        // A directly composited image is never painted, so it could not be inverted.
        if WebCore.RenderLayerBacking.shouldForceInvertBitmapImageForSwift(imageRenderer) {
            return false
        }

        if let cachedImage = imageRenderer.cachedImage() {
            if !Self.hasUnorientedBitmapImage(cachedImage) {
                return false
            }

            return requiredGraphicsLayer(.Primary).canDirectlyCompositeNativeImage()
        }

        return false
    }

    fileprivate static func hasUnorientedBitmapImage(_ cachedImage: WebCore.CachedImage) -> Bool {
        if !cachedImage.hasImage() {
            return false
        }
        guard let bitmapImage = WebCore.RenderLayerBacking.asBitmapImage(cachedImage.image()) else {
            return false
        }
        return bitmapImage.currentFrameOrientation().orientation() == .None
    }

    fileprivate func isUnscaledBitmapOnly() -> Bool {
        if !renderer().isRenderImage() && !renderer().isRenderHTMLCanvas() {
            return false
        }

        if isInPromotedSpatialPortalChildForSwift() {
            return false
        }

        if m_owningLayer.hasVisibleBoxDecorationsOrBackground() {
            return false
        }

        if compositor().pageScaleFactor() < 1.0 {
            return false
        }

        let contents = contentsBox()
        if contents.x().rawValue() != 0 || contents.y().rawValue() != 0 {
            return false
        }

        if let imageRenderer = renderer().asRenderImage() {
            if let cachedImage = imageRenderer.cachedImage() {
                if !Self.hasUnorientedBitmapImage(cachedImage) {
                    return false
                }

                guard let bitmapImage = WebCore.RenderLayerBacking.asBitmapImage(cachedImage.image()) else {
                    return false
                }
                let imageSize = bitmapImage.size(WebCore.ImageOrientation(.FromImage))
                return contents.width().toFloat() == imageSize.width() && contents.height().toFloat() == imageSize.height()
            }
            return false
        }

        if renderer()[.Style].imageRendering() == .CrispEdges || renderer()[.Style].imageRendering() == .Pixelated {
            return false
        }

        let snappedSize = WebCore.snappedIntRect(contents).size()
        var canvasSize = WebCore.IntSize()
        var ignoredHDR = false
        guard WebCore.asRenderHTMLCanvas(renderer(), &canvasSize, &ignoredHDR) != nil else {
            preconditionFailure()
        }
        return snappedSize.width() == canvasSize.width() && snappedSize.height() == canvasSize.height()
    }

    // Returns true if the layer has the image as its contents.
    fileprivate func updateImageContents() -> Bool {
        if renderer().isRenderViewTransitionCapture() {
            setViewTransitionCaptureImageAsContents()
        } else {
            let imageRenderer = renderer().asRenderImage()!

            guard let cachedImage = imageRenderer.cachedImage() else {
                return false
            }

            guard let image = cachedImage.image() else {
                return false
            }

            // We have to wait until the image is fully loaded before setting it on the layer.
            if !cachedImage.isLoaded() {
                return false
            }

            if let nativeImage = WebCore.RenderLayerBacking.nativeImageForDirectlyCompositedImage(image).get() {
                requiredGraphicsLayer(.Primary).setContentsToNativeImage(nativeImage)
            }

            // Image animation is "lazy", in that it automatically stops unless someone is drawing
            // the image. So we have to kick the animation each time; this has the downside that the
            // image will keep animating, even if its layer is not visible.
            image.startAnimation()
        }

        return true
    }

    // The part of containsPaintedContent() that depends on the kind of renderer.
    fileprivate func rendererContainsPaintedContent(_ isDirectlyCompositedImage: Bool) -> Bool {
        if renderer().isRenderViewTransitionCapture() && viewTransitionCaptureHasDisplayOnlyImage() {
            return m_owningLayer.hasVisibleBoxDecorationsOrBackground()
        }

        if isDirectlyCompositedImage {
            return false
        }

        if !rendererMayHaveNonZeroOpacity() {
            return false
        }

        // FIXME: we could optimize cases where the image, video or canvas is known to fill the border box entirely,
        // and set background color on the layer in that case, instead of allocating backing store and painting.
        if WebCore.RenderLayerBacking.videoEnabledForSwift(), let video = rendererAsRenderVideo(), video.shouldDisplayVideo() {
            return m_owningLayer.hasVisibleBoxDecorationsOrBackground()
                || (!video.supportsAcceleratedRendering() && m_requiresOwnBackingStore)
        }

        if WebCore.RenderLayerBacking.webGLOrOffscreenCanvasEnabledForSwift() && renderer().isRenderHTMLCanvas()
            && WebCore.canvasCompositingStrategy(renderer()) == WebCore.CanvasAsLayerContents
        {
            var ignoredSize = WebCore.IntSize()
            var ignoredHDR = false
            if let canvasRenderer = WebCore.asRenderHTMLCanvas(renderer(), &ignoredSize, &ignoredHDR), canvasRenderer.hasDrawableContent() {
                return true
            }
            return m_owningLayer.hasVisibleBoxDecorationsOrBackground()
        }

        return true
    }

    fileprivate func rendererIsReplacedAndPaintsContent() -> Bool {
        rendererAsRenderReplaced()?.paintsContent() ?? false
    }

    @cxx
    @implementation
    public func rendererBackgroundColor() -> WebCore.Color {
        var backgroundRenderer: WebCore.RenderElement? = nil
        if renderer().isDocumentElementRenderer() {
            backgroundRenderer = renderer().view().rendererForRootBackground()
        }

        return (backgroundRenderer ?? renderer())[.Style].visitedDependentUsedBackgroundColorApplyingColorFilter()
    }

    @cxx
    @implementation
    public func contentsBox() -> WebCore.LayoutRect {
        guard let renderBox = renderer().asRenderBox() else {
            return WebCore.LayoutRect()
        }

        var contentsRect: WebCore.LayoutRect
        if WebCore.RenderLayerBacking.videoEnabledForSwift(), let video = rendererAsRenderVideo() {
            contentsRect = WebCore.LayoutRect(video.videoBox())
        } else if rendererIsSpatialPortal() {
            // The portal StereoLayer should cover the whole padding box.
            contentsRect = renderBox.paddingBoxRect()
        } else if renderer().isRenderViewTransitionCapture() {
            contentsRect = viewTransitionCaptureLocalOverflowRect()
        } else if let replaced = rendererAsRenderReplaced() {
            contentsRect = replaced.replacedContentPaintRect()
        } else {
            contentsRect = renderBox.contentBoxRect()
        }

        contentsRect.move(contentOffsetInCompositingLayer())
        return contentsRect
    }

    @cxx
    @implementation
    public func inlineVideoContentsBox() -> WebCore.LayoutRect {
        if WebCore.RenderLayerBacking.videoEnabledForSwift(), let video = rendererAsRenderVideo() {
            var contentsRect = video.inlineVideoBox()
            contentsRect.move(contentOffsetInCompositingLayer())
            return contentsRect
        }
        return contentsBox()
    }
}

// MARK: - Mask layer geometry

extension WebCore.RenderLayerBacking {
    // FIXME: Avoid repaints when clip path changes.
    fileprivate func updateMaskingLayerGeometry() {
        let maskLayer = maskLayer()!
        maskLayer.setSize(requiredGraphicsLayer(.Primary).sizeForSwift())
        maskLayer.setPosition(WebCore.FloatPoint())
        maskLayer.setOffsetFromRenderer(requiredGraphicsLayer(.Primary).offsetFromRenderer(), .Set)

        if maskLayer.drawsContent() {
            return
        }

        if renderer().hasClipPath() {
            assert(!clipPathIsReferencePath())

            // FIXME: Use correct reference box for inlines: https://bugs.webkit.org/show_bug.cgi?id=129047,
            // https://github.com/w3c/csswg-drafts/issues/6383
            let boundingBox = m_owningLayer.boundingBox(m_owningLayer, WebCore.LayoutSize(), .init())
            let referenceBoxForClippedInline = WebCore.LayoutRect(WebCore.snapRectToDevicePixelsIfNeeded(boundingBox, renderer()))
            let offset = WebCore.LayoutSize(
                WebCore.snapSizeToDevicePixel(negated(m_subpixelOffsetFromRenderer), WebCore.LayoutPoint(), pixelSnappingScaleFactor())
            )
            var windRule = WebCore.WindRule.NonZero
            var clipPath = WebCore.computeClipPathForSwift(renderer(), offset, referenceBoxForClippedInline, &windRule)

            let pathOffset = maskLayer.offsetFromRenderer()
            if !pathOffset.isZero() {
                clipPath.translate(negated(pathOffset))
            }

            maskLayer.setShapeLayerPath(clipPath)
            maskLayer.setShapeLayerWindRule(windRule)
        }
    }
}

// MARK: - Event regions

#if ENABLE_ASYNC_SCROLLING // ENABLE(ASYNC_SCROLLING)
extension WebCore.RenderLayerBacking {
    @cxx
    @implementation
    public func maintainsEventRegion() -> Bool {
        if m_owningLayer.page().scrollingCoordinator() == nil {
            return false
        }

        if paintsIntoCompositedAncestor() {
            return false
        }

        if renderer().view().needsEventRegionUpdateForNonCompositedFrame() {
            return true
        }

        if documentOrPageRequiresEventRegion() {
            return true
        }

        if m_owningLayer.isRenderViewLayer() {
            return false
        }

        let settings = renderer().settings()
        if !settings.asyncFrameScrollingEnabled() && !settings.asyncOverflowScrollingEnabled() {
            return false
        }

        if !m_owningLayer.page().scrollingCoordinator()!.hasSubscrollers(renderer().view().frame().rootFrame().frameID()) {
            return false
        }

        return true
    }

    @cxx
    @implementation
    public func setNeedsEventRegionUpdate(_ needsUpdate: Bool) {
        m_needsEventRegionUpdate = needsUpdate
    }
}
#endif

// MARK: - Animations

extension WebCore.RenderLayerBacking {
    @cxx
    @implementation
    public func animationPaused(_ timeOffset: Double, _ animationName: WTF.String) {
        requiredGraphicsLayer(.Primary).pauseAnimation(animationName, timeOffset)
    }

    @cxx
    @implementation
    public func animationFinished(_ animationName: WTF.String) {
        requiredGraphicsLayer(.Primary).removeAnimation(animationName, nil)
        m_owningLayer.setNeedsPostLayoutCompositingUpdate()
        m_owningLayer.setNeedsCompositingGeometryUpdate()
        removeFilterAnimationOutsetsForSwift(animationName)
    }

    @cxx
    @implementation
    public func transformRelatedPropertyDidChange() {
        requiredGraphicsLayer(.Primary).transformRelatedPropertyDidChange()
    }

    @cxx
    @implementation
    public func startAnimation(
        _ timeOffset: Double,
        _ animation: borrowing WebCore.GraphicsLayerAnimation,
        _ keyframes: WebCore.BlendingKeyframesView,
        _ filterAnimationOutsets: WebCore.IntOutsets
    ) -> Bool {
        if renderer().capturedInViewTransition() {
            return false
        }

        let shouldApplyAnimationsToTargetRenderer = renderer().isRenderBox() || renderer().isSVGLayerAwareRenderer()

        let hasOpacity = keyframes.containsProperty(.Opacity)
        let hasRotate = shouldApplyAnimationsToTargetRenderer && keyframes.containsProperty(.Rotate)
        let hasScale = shouldApplyAnimationsToTargetRenderer && keyframes.containsProperty(.Scale)
        let hasTranslate = shouldApplyAnimationsToTargetRenderer && keyframes.containsProperty(.Translate)
        let hasTransform = shouldApplyAnimationsToTargetRenderer && keyframes.containsProperty(.Transform)
        let hasFilter = keyframes.containsProperty(.Filter)
        let hasBackdropFilter = keyframes.containsProperty(.WebkitBackdropFilter) || keyframes.containsProperty(.BackdropFilter)

        if !hasOpacity && !hasRotate && !hasScale && !hasTranslate && !hasTransform && !hasFilter && !hasBackdropFilter {
            return false
        }

        var referenceBoxRect = renderer().transformReferenceBoxRect(renderer()[.Style])
        if !renderer().isSVGLayerAwareRenderer() {
            referenceBoxRect = WebCore.FloatRect(WebCore.snappedIntRect(WebCore.LayoutRect(referenceBoxRect)))
        }
        let referenceBoxSize = referenceBoxRect.size()

        var didAnimate = false
        func addAnimation(_ property: WebCore.AnimatedProperty) {
            if addAnimationForSwift(property, keyframes, referenceBoxSize, animation, timeOffset) {
                didAnimate = true
            }
        }

        if hasRotate {
            addAnimation(.Rotate)
        }
        if hasScale {
            addAnimation(.Scale)
        }
        if hasTranslate {
            addAnimation(.Translate)
        }
        if hasTransform {
            addAnimation(.Transform)
        }
        if hasOpacity {
            addAnimation(.Opacity)
        }
        var didAnimateFilter = false
        if hasFilter {
            didAnimateFilter = addAnimationForSwift(.Filter, keyframes, referenceBoxSize, animation, timeOffset)
            if didAnimateFilter {
                didAnimate = true
            }
        }
        if hasBackdropFilter {
            addAnimation(.WebkitBackdropFilter)
        }

        if didAnimate {
            m_owningLayer.setNeedsPostLayoutCompositingUpdate()
            m_owningLayer.setNeedsCompositingGeometryUpdate()
        }

        updateFilterAnimationOutsetsForSwift(keyframes, didAnimateFilter && !filterAnimationOutsets.isZero(), filterAnimationOutsets)

        return didAnimate
    }

    @cxx
    @implementation
    public func transformMatrixForProperty(_ property: WebCore.AnimatedProperty) -> WebCore.TransformationMatrix {
        var matrix = WebCore.TransformationMatrix()
        let boxSize = WebCore.FloatSize(WebCore.snappedIntRect(m_owningLayer.rendererBorderBoxRectForBacking()).size())

        switch property {
        case .Translate:
            renderer()[.Style].applyTranslate(&matrix, boxSize)
        case .Scale:
            renderer()[.Style].applyScale(&matrix, boxSize)
        case .Rotate:
            renderer()[.Style].applyRotate(&matrix, boxSize)
        case .Transform:
            renderer()[.Style].applyTransform(&matrix, boxSize)
        default:
            assertionFailure()
        }

        return matrix
    }
}

// MARK: - Contents rects and backdrop geometry

extension WebCore.RenderLayerBacking {
    @cxx
    @implementation
    public func updateContentsRects() {
        let contentOffset = contentOffsetInCompositingLayer()
        let contentOffsetAsFloatSize = WebCore.FloatSize(contentOffset.width().toFloat(), contentOffset.height().toFloat())

        if WebCore.RenderLayerBacking.videoEnabledForSwift(), let video = rendererAsRenderVideo(),
            !renderer()[.Style].objectViewBoxIsNone()
        {
            var croppedContentsRect = video.croppedVideoBoxForCompositing()
            croppedContentsRect.move(contentOffset)
            requiredGraphicsLayer(.Primary).setContentsRect(WebCore.snapRectToDevicePixelsIfNeeded(croppedContentsRect, renderer()))

            if updateContentsClippingForSeparatedLayer(false) {
                return
            }

            var contentsClippingRect: WebCore.FloatRoundedRect
            if video.isBypassingObjectViewBoxForPictureInPicture() {
                // Nothing to crop to: the contents rect above is already the full, uncropped
                // natural-size rect. Clamping to the (small, pre-transition) border box below,
                // as the cropping case does, would clip this PiP-sized layer down to the inline
                // box size, showing only its top-left corner.
                contentsClippingRect = WebCore.FloatRoundedRect(requiredGraphicsLayer(.Primary).contentsRect(), WebCore.CornerRadii())
            } else {
                guard let replacedRenderer = rendererAsRenderReplaced() else {
                    preconditionFailure()
                }
                contentsClippingRect = replacedContentsClippingRect(replacedRenderer, true)
                contentsClippingRect.move(contentOffsetAsFloatSize)
            }
            requiredGraphicsLayer(.Primary).setContentsClippingRect(contentsClippingRect)
            return
        }

        requiredGraphicsLayer(.Primary).setContentsRect(WebCore.snapRectToDevicePixelsIfNeeded(contentsBox(), renderer()))

        if updateContentsClippingForSeparatedLayer(true) {
            return
        }

        if let replaced = rendererAsRenderReplaced() {
            if renderer().isRenderViewTransitionCapture() && !renderer().hasNonVisibleOverflow() {
                let primary = requiredGraphicsLayer(.Primary)
                primary.setContentsClippingRect(WebCore.FloatRoundedRect(primary.contentsRect(), WebCore.CornerRadii()))
            } else {
                // FIXME: Support visible overflow for replaced content.
                var contentsClippingRect = replacedContentsClippingRect(replaced, false)
                contentsClippingRect.move(contentOffsetAsFloatSize)
                requiredGraphicsLayer(.Primary).setContentsClippingRect(contentsClippingRect)
            }
        }
    }

    fileprivate func updateBackdropFiltersGeometry() {
        var shouldUpdateBackdropFiltersGeometry = m_canCompositeBackdropFilters
        #if canImport(Darwin) // HAVE(CORE_MATERIAL)
        shouldUpdateBackdropFiltersGeometry =
            shouldUpdateBackdropFiltersGeometry || renderer().hasAppleVisualEffectRequiringBackdropFilter()
        #endif
        if !shouldUpdateBackdropFiltersGeometry {
            return
        }

        guard let renderBox = renderer().asRenderBox() else {
            return
        }

        let backdropFiltersRect: WebCore.FloatRoundedRect
        if renderBox[.Style].hasBorderRadius() && !renderBox.hasClip() {
            backdropFiltersRect = backdropFiltersRoundedRect(renderBox)
        } else {
            var boxRect = renderBox.borderBoxRect()
            if renderBox.hasClip() {
                boxRect.intersect(renderBox.clipRect(WebCore.LayoutPoint()))
            }
            boxRect.move(contentOffsetInCompositingLayer())
            backdropFiltersRect = WebCore.FloatRoundedRect(
                WebCore.snapRectToDevicePixels(boxRect, pixelSnappingScaleFactor()),
                WebCore.CornerRadii()
            )
            requiredGraphicsLayer(.Primary).setBackdropFiltersShapePath(WebCore.Path())
        }

        requiredGraphicsLayer(.Primary).setBackdropFiltersRect(backdropFiltersRect)
    }

    fileprivate func scrollContainerClipHasNonZeroRadii() -> Bool {
        // If it's scrollable, it has to be a box.
        guard let renderBox = renderBox() else {
            preconditionFailure()
        }
        let borderShape = WebCore.borderShapeForRendererRect(renderBox, renderBox.borderBoxRect())
        let contentsClippingRect = borderShape.deprecatedPixelSnappedInnerRoundedRect(pixelSnappingScaleFactor())
        return contentsClippingRect.hasNonZeroRadii()
    }

    fileprivate func contentsClippingRectForCornerShape(
        _ clippingRect: WebCore.FloatRoundedRect,
        _ elementRenderer: WebCore.RenderElement
    ) -> WebCore.FloatRoundedRect {
        if elementRenderer[.Style].borderHasNonRoundCornerShape() {
            var copy = clippingRect
            copy.setRadii(WebCore.CornerRadii())
            return copy
        }
        return clippingRect
    }

    fileprivate func applyContentsClipShapePath(
        _ graphicsLayer: WebCore.GraphicsLayer,
        _ elementRenderer: WebCore.RenderElement,
        _ borderShape: borrowing WebCore.BorderShape,
        _ pixelSnappingScaleFactor: Float,
        _ offset: WebCore.FloatSize
    ) {
        if !WebCore.rendererHasCornerShapeOutsideRoundedRect(elementRenderer) {
            graphicsLayer.setContentsClipShapePath(WebCore.Path())
            return
        }

        var shapePath = borderShape.pathForInnerShape(pixelSnappingScaleFactor)
        shapePath.translate(offset)
        graphicsLayer.setContentsClipShapePath(shapePath)
    }

    fileprivate func innerBorderShapeContentsClippingRect(_ offsetFromRenderer: WebCore.FloatSize) -> WebCore.FloatRoundedRect {
        let borderShape = WebCore.borderShapeForRendererRect(renderer(), m_owningLayer.rendererBorderBoxRectForBacking())
        var contentsClippingRect = contentsClippingRectForCornerShape(
            borderShape.deprecatedPixelSnappedInnerRoundedRect(pixelSnappingScaleFactor()),
            renderer()
        )
        let negatedOffset = negated(offsetFromRenderer)
        contentsClippingRect.move(
            WebCore.FloatSize(
                WebCore.LayoutUnit(Double(negatedOffset.width())).toFloat(),
                WebCore.LayoutUnit(Double(negatedOffset.height())).toFloat()
            )
        )
        return contentsClippingRect
    }

    fileprivate func replacedContentsClippingRect(
        _ replacedRenderer: WebCore.RenderReplaced,
        _ clipToVideoBox: Bool
    ) -> WebCore.FloatRoundedRect {
        let offset = contentOffsetInCompositingLayer()
        let floatOffset = WebCore.FloatSize(offset.width().toFloat(), offset.height().toFloat())
        let borderShape = replacedRenderer.borderShapeForContentClipping(replacedRenderer.borderBoxRect())
        let scaleFactor = pixelSnappingScaleFactor()
        applyContentsClipShapePath(
            requiredGraphicsLayer(.Primary),
            replacedRenderer,
            borderShape,
            scaleFactor,
            floatOffset
        )
        var contentsClippingRect = borderShape.deprecatedPixelSnappedInnerRoundedRect(scaleFactor)
        #if ENABLE_VIDEO
        if clipToVideoBox, let video = rendererAsRenderVideo() {
            let innerEdgeRect = borderShape.innerEdgeRect()
            let innerRect =
                innerEdgeRect.isEmpty()
                ? WebCore.FloatRect(
                    innerEdgeRect.x().toFloat(),
                    innerEdgeRect.y().toFloat(),
                    innerEdgeRect.width().toFloat(),
                    innerEdgeRect.height().toFloat()
                )
                : borderShape.snappedInnerRect(scaleFactor)
            contentsClippingRect.setRect(WebCore.intersection(innerRect, WebCore.FloatRect(video.videoBox())))
        }
        #else
        _ = clipToVideoBox
        #endif
        return contentsClippingRectForCornerShape(contentsClippingRect, replacedRenderer)
    }

    fileprivate func updateContentsClippingForSeparatedLayer(_ includeSpatialPortal: Bool) -> Bool {
        #if HAVE_CORE_ANIMATION_SEPARATED_LAYERS || ENABLE_SPATIAL_PORTAL
        var needsContentsClippingRectUpdate = false
        #if HAVE_CORE_ANIMATION_SEPARATED_LAYERS
        if WebCore.RenderLayerCompositor.isSeparated(renderer()) {
            needsContentsClippingRectUpdate = true
        }
        #endif
        #if ENABLE_SPATIAL_PORTAL
        if includeSpatialPortal && rendererIsSpatialPortal() {
            needsContentsClippingRectUpdate = true
        }
        #else
        _ = includeSpatialPortal
        #endif

        if needsContentsClippingRectUpdate, let renderBox = renderer().asRenderBox() {
            let borderShape = WebCore.borderShapeForRendererRect(renderBox, renderBox.borderBoxRect())
            var contentsClippingRect = contentsClippingRectForCornerShape(
                borderShape.deprecatedPixelSnappedInnerRoundedRect(pixelSnappingScaleFactor()),
                renderBox
            )
            let offset = contentOffsetInCompositingLayer()
            let floatOffset = WebCore.FloatSize(offset.width().toFloat(), offset.height().toFloat())
            contentsClippingRect.move(floatOffset)
            requiredGraphicsLayer(.Primary).setContentsClippingRect(contentsClippingRect)
            applyContentsClipShapePath(requiredGraphicsLayer(.Primary), renderBox, borderShape, pixelSnappingScaleFactor(), floatOffset)
            return true
        }

        return false
        #else
        _ = includeSpatialPortal
        return false
        #endif
    }

    fileprivate func backdropFiltersRoundedRect(_ renderBox: WebCore.RenderBox) -> WebCore.FloatRoundedRect {
        let borderShape = WebCore.borderShapeForRendererRect(renderBox, renderBox.borderBoxRect())
        var roundedBoxRect = borderShape.deprecatedRoundedRect()
        let offset = contentOffsetInCompositingLayer()
        roundedBoxRect.move(offset)
        let backdropFiltersRect = roundedBoxRect.pixelSnappedRoundedRectForPainting(pixelSnappingScaleFactor())

        if renderBox[.Style].borderHasNonRoundCornerShape() {
            var shapePath = borderShape.pathForOuterShape(pixelSnappingScaleFactor())
            shapePath.translate(WebCore.FloatSize(offset.width().toFloat(), offset.height().toFloat()))
            requiredGraphicsLayer(.Primary).setBackdropFiltersShapePath(shapePath)
        } else {
            requiredGraphicsLayer(.Primary).setBackdropFiltersShapePath(WebCore.Path())
        }
        return backdropFiltersRect
    }

    fileprivate func setClippingLayerContentsClipShapePath(_ clipLayer: WebCore.GraphicsLayer) {
        if let box = renderer().asRenderBox() {
            let borderShape = WebCore.borderShapeForRendererRect(box, m_owningLayer.rendererBorderBoxRectForBacking())
            applyContentsClipShapePath(
                clipLayer,
                renderer(),
                borderShape,
                pixelSnappingScaleFactor(),
                negated(clipLayer.offsetFromRenderer())
            )
        }
    }

    fileprivate func updateClippingStackEntryContentsClipping(
        _ name: WebCore.RenderLayerBacking.ClippingStackName,
        _ index: Int,
        _ snappedClippingLayerSize: WebCore.FloatSize
    ) {
        guard let stack = clippingStack(name), let clippingGraphicsLayer = stack.entryLayer(index, .Clipping) else {
            preconditionFailure()
        }
        var unusedBounds = WebCore.LayoutRect()
        var roundedClipRect = WebCore.FloatRoundedRect(clippingStackEntryClipRect(name, index, &unusedBounds))
        roundedClipRect.setLocation(WebCore.FloatPoint())
        let clippingRenderLayer = clippingStackEntryClippingLayer(name, index)

        if clippingStackEntryNeedsShapeMask(name, index),
            let shapeMaskLayer = stack.entryLayer(index, .ShapeMask),
            let box = clippingRenderLayer?.renderer().asRenderBox()
        {
            clippingGraphicsLayer.setContentsClippingRect(contentsClippingRectForCornerShape(roundedClipRect, box))

            let borderShape = WebCore.borderShapeForRendererRect(box, box.borderBoxRect())
            var shapePath = borderShape.pathForInnerShape(pixelSnappingScaleFactor())
            let clipOffsetInBox = box.overflowClipRect(WebCore.LayoutPoint(), .IgnoreOverlayScrollbarSize, .BlockBackground).location()
            shapePath.translate(WebCore.FloatSize(-clipOffsetInBox.x().toFloat(), -clipOffsetInBox.y().toFloat()))

            shapeMaskLayer.setSize(snappedClippingLayerSize)
            shapeMaskLayer.setPosition(WebCore.FloatPoint())
            shapeMaskLayer.setShapeLayerPath(shapePath)
            shapeMaskLayer.setShapeLayerWindRule(.NonZero)
        } else if let clippingRenderLayer, clippingRenderLayer.renderer()[.Style].borderHasNonRoundCornerShape() {
            clippingGraphicsLayer.setContentsClippingRect(
                contentsClippingRectForCornerShape(roundedClipRect, clippingRenderLayer.renderer())
            )
        } else {
            clippingGraphicsLayer.setContentsClippingRect(roundedClipRect)
        }
        clippingGraphicsLayer.setContentsRectClipsDescendants(true)
    }

    /// Updates the ancestor clipping stack for the overflow controls host layer.
    @cxx
    @implementation
    public func ensureOverflowControlsHostLayerAncestorClippingStack(_ compositedAncestor: WebCore.RenderLayer?) {
        syncOverflowControlsHostClippingStackData()
        ensureClippingStackLayers(.OverflowControlsHost)
        _ = updateClippingStackLayerGeometry(.OverflowControlsHost, compositedAncestor, computeParentGraphicsLayerRect(compositedAncestor))
        connectClippingStackLayers(.OverflowControlsHost)
    }

    /// Whether scrolling this composited layer requires repainting.
    @cxx
    @implementation
    public func needsRepaintOnCompositedScroll() -> Bool {
        if !hasScrollingLayer() {
            return false
        }

        if renderer()[.Style].hasImageInAnyBackgroundLayer() && rendererHasLocalBackgroundAttachmentImage() {
            return true
        }

        if let scrollingCoordinator = m_owningLayer.page().scrollingCoordinator() {
            return scrollingCoordinator.hasSynchronousScrollingReasons(scrollingNodeIDForRole(.Scrolling))
        }

        return false
    }

    private static func clampedFilterSamplingOutsets(_ outsets: WebCore.IntOutsets) -> WebCore.IntOutsets {
        // Cap like LayoutRect::infiniteRect(), to leave room for expanding clip rects.
        let maximumFilterSamplingOutset = (WebCore.LayoutUnit.nearlyMax().rawValue() / 2) / Int32(WebCore.kFixedPointDenominator)
        func clampSide(_ side: Int32) -> Int32 {
            min(max(side, 0), maximumFilterSamplingOutset)
        }
        return WebCore.IntOutsets(
            clampSide(outsets.valueAt(.Top)),
            clampSide(outsets.valueAt(.Right)),
            clampSide(outsets.valueAt(.Bottom)),
            clampSide(outsets.valueAt(.Left))
        )
    }

    @inline(always)
    private static func filterSamplingOutsetsSwift(_ layer: borrowing WebCore.RenderLayer) -> WebCore.IntOutsets {
        let hasFilter = layer.hasFilter()
        let backing = layer.backing()
        if !hasFilter && (backing?.m_filterAnimationOutsets.isZero() ?? true) {
            return WebCore.IntOutsets()
        }

        let renderer = layer.renderer()
        if hasFilter {
            if renderer[.Style].filterHasReferenceFilter() {
                return WebCore.IntOutsets()
            }
            if let backing, !backing.canCompositeFilters() {
                return WebCore.IntOutsets()
            }
        }

        var outsets = backing?.m_filterAnimationOutsets ?? WebCore.IntOutsets()
        if hasFilter && renderer[.Style].filterHasFilterThatMovesPixels() {
            let filterOutsets = renderer.computeFilterOutsets()
            outsets = WebCore.IntOutsets(
                max(outsets.valueAt(.Top), filterOutsets.valueAt(.Top)),
                max(outsets.valueAt(.Right), filterOutsets.valueAt(.Right)),
                max(outsets.valueAt(.Bottom), filterOutsets.valueAt(.Bottom)),
                max(outsets.valueAt(.Left), filterOutsets.valueAt(.Left))
            )
        }
        if outsets.isZero() {
            return outsets
        }
        return clampedFilterSamplingOutsets(outsets).xyFlippedCopy()
    }

    @cxx
    @implementation
    static func filterSamplingOutsets(_ borrowedLayer: borrowing WebCore.RenderLayer) -> WebCore.IntOutsets {
        filterSamplingOutsetsSwift(borrowedLayer)
    }

    fileprivate static func accumulatedFilterSamplingOutsets(
        _ accumulatedOutsets: WebCore.IntOutsets,
        _ outsets: WebCore.IntOutsets
    ) -> WebCore.IntOutsets {
        let top = Int32(clamping: Int64(accumulatedOutsets.valueAt(.Top)) + Int64(outsets.valueAt(.Top)))
        let right = Int32(clamping: Int64(accumulatedOutsets.valueAt(.Right)) + Int64(outsets.valueAt(.Right)))
        let bottom = Int32(clamping: Int64(accumulatedOutsets.valueAt(.Bottom)) + Int64(outsets.valueAt(.Bottom)))
        let left = Int32(clamping: Int64(accumulatedOutsets.valueAt(.Left)) + Int64(outsets.valueAt(.Left)))
        let sum = WebCore.IntOutsets(top, right, bottom, left)
        return clampedFilterSamplingOutsets(sum)
    }

    @cxx
    @implementation
    func updateScreenCaptureProtection() {
        let hides = WebCore.rendererShouldHideFromScreenCapture(renderer())
        requiredGraphicsLayer(.Primary).setHidesFromScreenCapture(hides)
    }

    /// Updates inner frame compositor geometry and contents layer position after a widget resize.
    @cxx
    @implementation
    public func updateAfterWidgetResize() {
        if !renderer().isRenderWidget() {
            return
        }

        if let innerCompositor = renderer().contentRenderViewForSwift()?.compositor() {
            innerCompositor.frameViewDidChangeSize()
            let snappedContentOrigin = WebCore.roundPointToDevicePixels(contentsBox().location(), pixelSnappingScaleFactor())
            innerCompositor.frameViewDidChangeLocation(snappedContentOrigin)
        }

        if let contentsLayer = layerForContents() {
            contentsLayer.setPosition(WebCore.FloatPoint(WebCore.flooredIntPoint(contentsBox().location())))
        }
    }

    fileprivate func updateDrawsHDRContent(_ drawsHDRContent: Bool) {
        #if HAVE_SUPPORT_HDR_DISPLAY
        let graphicsLayer = self.requiredGraphicsLayer(.Primary)
        graphicsLayer.setDrawsHDRContent(drawsHDRContent)
        if drawsHDRContent {
            graphicsLayer.setNeedsDisplayIfEDRHeadroomExceeds(m_owningLayer.page().displayEDRHeadroom().headroom)
            graphicsLayer.setTonemappingEnabled(m_owningLayer.page().hdrLayersRequireTonemapping())
        } else {
            graphicsLayer.setTonemappingEnabled(false)
        }
        #else
        _ = drawsHDRContent
        #endif
    }

    fileprivate func updateSeparatedProperties() {
        #if HAVE_CORE_ANIMATION_SEPARATED_LAYERS
        let renderer = self.renderer()
        let isSeparated = WebCore.RenderLayerCompositor.isSeparated(renderer)
        let graphicsLayer = requiredGraphicsLayer(.Primary)
        graphicsLayer.setIsSeparated(isSeparated)
        if let imageRenderer = renderer.asRenderImage() {
            let bitmapImage: WebCore.BitmapImage?
            if let cachedImage = imageRenderer.cachedImage(), !cachedImage.errorOccurred() {
                bitmapImage = WebCore.RenderLayerBacking.asBitmapImage(cachedImage.image())
            } else {
                bitmapImage = nil
            }
            let isSeparatedImage: Bool
            if isSeparated, let bitmapImage {
                isSeparatedImage = !bitmapImage.isAnimated() && bitmapImage.primaryNativeImage().get() != nil
            } else {
                isSeparatedImage = false
            }
            graphicsLayer.setIsSeparatedImage(isSeparatedImage)
        }
        #endif
    }

    fileprivate func clearInteractionRegions() {
        #if ENABLE_INTERACTION_REGIONS_IN_EVENT_REGION
        let clearLayer = { (layer: WebCore.GraphicsLayer) in
            WebCore.updateGraphicsLayerEventRegion(
                nil,
                layer,
                WebCore.FloatRoundedRect(),
                nil,
                0,
                WebCore.IntRect(),
                WebCore.IntSize(),
                false,
                false,
                false
            )
        }
        clearLayer(requiredGraphicsLayer(.Primary))

        if let scrolledContentsLayer = graphicsLayerForSwift(.ScrolledContents) {
            clearLayer(scrolledContentsLayer)
        }

        if let foregroundLayer = graphicsLayerForSwift(.Foreground) {
            clearLayer(foregroundLayer)
        }

        for index in 0..<svgSegmentCountForSwift() {
            if let segmentLayer = svgSegmentLayerForSwift(index) {
                clearLayer(segmentLayer)
            }
        }

        if let systemPreviewBadgeLayer = systemPreviewBadgeLayerForSwift() {
            clearLayer(systemPreviewBadgeLayer)
        }
        #endif
    }

    fileprivate func documentOrPageRequiresEventRegion() -> Bool {
        #if ENABLE_TOUCH_ACTION_REGIONS || ENABLE_EDITABLE_REGION || ENABLE_WHEEL_EVENT_REGIONS || ENABLE_TOUCH_EVENT_REGIONS
        let document = renderer().document()
        #endif
        #if ENABLE_TOUCH_ACTION_REGIONS
        if document.mayHaveElementsWithNonAutoTouchAction() {
            return true
        }
        #endif
        #if ENABLE_EDITABLE_REGION
        if document.mayHaveEditableElements() && m_owningLayer.page().shouldBuildEditableRegion() {
            return true
        }
        #endif
        #if ENABLE_WHEEL_EVENT_REGIONS
        if document.hasWheelEventHandlers() || document.mayHaveListBoxes() {
            return true
        }
        #endif
        #if ENABLE_INTERACTION_REGIONS_IN_EVENT_REGION
        if m_owningLayer.page().shouldBuildInteractionRegions() {
            return true
        }
        #endif
        #if ENABLE_TOUCH_EVENT_REGIONS
        if document.shouldUseTouchEventRegions()
            && (document.hasTouchEventHandlers() || document.needsPointerEventHandlingForPopoverOrDialog())
        {
            return true
        }
        #endif
        return false
    }

    fileprivate func rendererAsRenderVideo() -> WebCore.RenderVideo? {
        #if ENABLE_VIDEO
        return WebCore.asRenderVideo(renderer())
        #else
        return nil
        #endif
    }

    fileprivate func rendererIsSpatialPortal() -> Bool {
        #if ENABLE_SPATIAL_PORTAL
        return WebCore.RenderLayerCompositor.isSpatialPortalRenderer(renderer())
        #else
        return false
        #endif
    }

    #if ENABLE_ASYNC_SCROLLING // ENABLE(ASYNC_SCROLLING)
    @cxx
    @implementation
    func updateEventRegionInScope() {
        let visibleToHitTesting = renderer().visibleToHitTesting(.init())
        #if ENABLE_EDITABLE_REGION
        let shouldBuildEditableRegion = m_owningLayer.page().shouldBuildEditableRegion()
        #else
        let shouldBuildEditableRegion = false
        #endif

        func setEventRegionToLayerBounds(_ graphicsLayer: WebCore.GraphicsLayer?) {
            guard let graphicsLayer else {
                return
            }
            WebCore.updateGraphicsLayerEventRegion(
                nil,
                graphicsLayer,
                WebCore.FloatRoundedRect(WebCore.FloatRect(WebCore.FloatPoint(), graphicsLayer.sizeForSwift()), WebCore.CornerRadii()),
                renderer(),
                visibleToHitTesting ? 1 : 0,
                WebCore.IntRect(),
                WebCore.IntSize(),
                false,
                false,
                false
            )
        }

        func updateEventRegionForLayer(_ graphicsLayer: WebCore.GraphicsLayer) {
            let scrollOffset = graphicsLayer.scrollOffset()
            let offsetFromRenderer = graphicsLayer.offsetFromRenderer()
            let layerOffset = WebCore.FloatPoint(
                Float(scrollOffset.x()) - offsetFromRenderer.width(),
                Float(scrollOffset.y()) - offsetFromRenderer.height()
            )
            let layerBounds = WebCore.FloatRoundedRect(
                WebCore.FloatRect(WebCore.FloatPoint(-layerOffset.x(), -layerOffset.y()), graphicsLayer.sizeForSwift()),
                WebCore.CornerRadii()
            )

            var initialBoundsUniteCount: UInt32 = 0
            if visibleToHitTesting
                && WebCore.RenderLayerBacking.isSameGraphicsLayer(graphicsLayer, graphicsLayerForSwift(.ScrolledContents))
            {
                // Initialize scrolled contents layer with layer-sized event region as it can all used for scrolling.
                // This avoids generating unnecessarily complex event regions. We still need to to do the paint to capture touch-action regions.
                initialBoundsUniteCount += 1
            }

            if m_owningLayer.isRenderViewLayer()
                && (WebCore.RenderLayerBacking.isSameGraphicsLayer(graphicsLayer, self.graphicsLayerForSwift(.Primary))
                    || WebCore.RenderLayerBacking.isSameGraphicsLayer(graphicsLayer, graphicsLayerForSwift(.Foreground)))
            {
                // Event handlers on the root cover the entire layer.
                initialBoundsUniteCount += 1
            }

            let dirtyRect = WebCore.enclosingIntRect(
                WebCore.FloatRect(WebCore.FloatPoint(graphicsLayer.offsetFromRenderer()), graphicsLayer.sizeForSwift())
            )
            WebCore.updateGraphicsLayerEventRegion(
                self,
                graphicsLayer,
                layerBounds,
                renderer(),
                initialBoundsUniteCount,
                dirtyRect,
                WebCore.toIntSize(WebCore.roundedIntPoint(layerOffset)),
                shouldBuildEditableRegion,
                false,
                false
            )
        }

        updateEventRegionForLayer(requiredGraphicsLayer(.Primary))

        setEventRegionToLayerBounds(graphicsLayerForSwift(.ScrollContainer))
        setEventRegionToLayerBounds(graphicsLayerForSwift(.HorizontalScrollbar))
        setEventRegionToLayerBounds(graphicsLayerForSwift(.VerticalScrollbar))
        setEventRegionToLayerBounds(graphicsLayerForSwift(.ScrollCorner))

        if let scrolledContentsLayer = graphicsLayerForSwift(.ScrolledContents) {
            updateEventRegionForLayer(scrolledContentsLayer)
        }

        if let foregroundLayer = graphicsLayerForSwift(.Foreground) {
            updateEventRegionForLayer(foregroundLayer)
        }

        for index in 0..<svgSegmentCountForSwift() {
            if let segmentLayer = svgSegmentLayerForSwift(index) {
                updateEventRegionForLayer(segmentLayer)
            }
        }

        #if USE_SYSTEM_PREVIEW && ENABLE_MODEL_PROCESS && ENABLE_INTERACTION_REGIONS_IN_EVENT_REGION
        if let systemPreviewBadgeLayer = systemPreviewBadgeLayerForSwift() {
            // Give the system-preview badge its own interaction region so gaze hover lights it up
            // the way it would for the (anchor-wrapped) model itself, AND make it click-through
            // outside the actual badge rect so users can still click the model area for AR launch.
            let layerBounds = WebCore.FloatRect(WebCore.FloatPoint(), systemPreviewBadgeLayer.sizeForSwift())
            // Match ARKitBadgeSystemImage::draw: top-right corner with size 35+8 (small) or 70+20 (large).
            let minimumSizeForLarge: Float = 180
            let useSmallBadge = layerBounds.width() < minimumSizeForLarge || layerBounds.height() < minimumSizeForLarge
            let badgeOffset: Float = useSmallBadge ? 8 : 20
            let badgeDimension: Float = useSmallBadge ? 35 : 70
            let badgeRect = WebCore.FloatRect(
                layerBounds.width() - badgeDimension - badgeOffset,
                badgeOffset,
                badgeDimension,
                badgeDimension
            )
            WebCore.updateGraphicsLayerEventRegion(
                nil,
                systemPreviewBadgeLayer,
                WebCore.FloatRoundedRect(badgeRect, WebCore.CornerRadii(badgeDimension / 2.0)),
                renderer(),
                visibleToHitTesting ? 1 : 0,
                WebCore.IntRect(),
                WebCore.IntSize(),
                false,
                true,
                false
            )
        }
        #endif

        // A portal scene draws the layers of promoted children, and so their interaction regions too.
        notifyPromotedChildEventRegionDidChange()

        setNeedsEventRegionUpdate(false)
    }
    #endif

    @cxx
    @implementation
    func paintIntoLayerInScope(
        _ graphicsLayer: WebCore.GraphicsLayer?,
        _ context: WebCore.LentGraphicsContext,
        _ paintDirtyRect: WebCore.IntRect,
        _ paintBehavior: WebCore.RenderLayer.PaintBehaviors,
        _ regionContext: WebCore.RegionContext?,
        _ isEventRegion: Bool
    ) {
        guard let graphicsLayer else {
            return
        }
        if (paintsIntoWindow() || paintsIntoCompositedAncestor())
            && graphicsLayer.paintingPhase().toRaw() != WebCore.GraphicsLayerPaintingPhases(.ChildClippingMask).toRaw()
        {
            #if !WTF_PLATFORM_IOS_FAMILY && !os(Windows)
            // FIXME: Looks like the CALayer tree is out of sync with the GraphicsLayer heirarchy
            // when pages are restored from the BackForwardCache.
            // <rdar://problem/8712587> ASSERT: When Going Back to Page with Plugins in BackForwardCache
            assertionFailure()
            #endif
            return
        }

        var paintFlags = paintFlagsForLayer(graphicsLayer)
        if isEventRegion {
            paintFlags.add(WebCore.RenderLayer.PaintLayerFlags(.CollectingEventRegion))
        }

        // Limit the owning SVG layer's DOM-order child walk to the part of the flat list this GraphicsLayer
        // owns: the primary segment for the primary layer, the matching segment for each overlay. std::nullopt (no segments)
        // leaves the common path unchanged. Only m_owningLayer has a flat list.
        paintOneLayerWithInstrumentationForSwift(
            m_owningLayer,
            graphicsLayer,
            context,
            paintDirtyRect,
            paintBehavior,
            paintFlags,
            regionContext
        )

        // FIXME: Need to check m_foregroundLayer, masking etc. webkit.org/b/197565.
        let destinationForSharingLayers = graphicsLayerForSwift(.ScrolledContents) ?? self.graphicsLayerForSwift(.Primary)
        if WebCore.RenderLayerBacking.isSameGraphicsLayer(graphicsLayer, destinationForSharingLayers) {
            var sharingLayerPaintFlags = WebCore.RenderLayer.PaintLayerFlags(.PaintingCompositingBackgroundPhase)
            sharingLayerPaintFlags.add(WebCore.RenderLayer.PaintLayerFlags(.PaintingCompositingForegroundPhase))

            if graphicsLayer.paintingPhase().contains(.OverflowContents) {
                sharingLayerPaintFlags.add(WebCore.RenderLayer.PaintLayerFlags(.PaintingOverflowContents))
            }

            if isEventRegion {
                sharingLayerPaintFlags.add(WebCore.RenderLayer.PaintLayerFlags(.CollectingEventRegion))
            }

            let sharingLayers = backingSharingLayersForSwift()
            for index in 0..<sharingLayers.size() {
                if let layer = sharingLayers.layerAt(index) {
                    paintOneLayerWithInstrumentationForSwift(
                        layer,
                        graphicsLayer,
                        context,
                        paintDirtyRect,
                        paintBehavior,
                        sharingLayerPaintFlags,
                        regionContext
                    )
                }
            }
        }

        if regionContext == nil {
            compositor().didPaintBacking(self)
        }
    }

    // Up-call from compositing layer drawing callback.
    @cxx
    @implementation
    func paintContentsInScope(
        _ graphicsLayerOpt: WebCore.GraphicsLayer?,
        _ context: WebCore.LentGraphicsContext,
        _ clip: WebCore.FloatRect,
        _ layerPaintBehaviorInput: WebCore.GraphicsLayerPaintBehaviors
    ) {
        guard let graphicsLayer = graphicsLayerOpt else {
            preconditionFailure()
        }
        var layerPaintBehavior = layerPaintBehaviorInput

        // The dirtyRect is in the coords of the painting root.
        var adjustedClipRect = clip
        adjustedClipRect.move(
            WebCore.FloatSize(m_subpixelOffsetFromRenderer.width().toFloat(), m_subpixelOffsetFromRenderer.height().toFloat())
        )
        var dirtyRect = WebCore.enclosingIntRect(adjustedClipRect)

        if !layerPaintBehavior.contains(.ForceSynchronousImageDecode) {
            if graphicsLayer.repaintCount() == 0 {
                layerPaintBehavior.add(WebCore.GraphicsLayerPaintBehaviors(.DefaultAsynchronousImageDecode))
            }
        }

        let isContentLayer =
            WebCore.RenderLayerBacking.isSameGraphicsLayer(graphicsLayer, self.graphicsLayerForSwift(.Primary))
            || WebCore.RenderLayerBacking.isSameGraphicsLayer(graphicsLayer, graphicsLayerForSwift(.Foreground))
            || WebCore.RenderLayerBacking.isSameGraphicsLayer(graphicsLayer, graphicsLayerForSwift(.Background))
            || WebCore.RenderLayerBacking.isSameGraphicsLayer(graphicsLayer, maskLayer())
            || WebCore.RenderLayerBacking.isSameGraphicsLayer(graphicsLayer, graphicsLayerForSwift(.ScrolledContents))
            || hasSVGSegmentRange(graphicsLayer)

        if isContentLayer {
            if !graphicsLayer.paintingPhase().contains(.OverflowContents) {
                dirtyRect.intersect(WebCore.enclosingIntRect(floatRect(compositedBoundsIncludingMargin())))
            }

            // We have to use the same root as for hit testing, because both methods can compute and cache clipRects.
            var behavior = WebCore.RenderLayer.PaintBehaviors(.Normal)
            if layerPaintBehavior.contains(.ForceSynchronousImageDecode) {
                behavior.add(WebCore.RenderLayer.PaintBehaviors(.ForceSynchronousImageDecode))
            } else if layerPaintBehavior.contains(.DefaultAsynchronousImageDecode) {
                behavior.add(WebCore.RenderLayer.PaintBehaviors(.DefaultAsynchronousImageDecode))
            }

            #if HAVE_SUPPORT_HDR_DISPLAY
            if graphicsLayer.drawsHDRContent() {
                behavior.add(WebCore.RenderLayer.PaintBehaviors(.DrawsHDRContent))
            }
            #endif

            paintIntoLayer(graphicsLayer, context, dirtyRect, behavior, nil)

            if WebCore.RenderLayerBacking.isSameGraphicsLayer(graphicsLayer, self.graphicsLayerForSwift(.Primary)) {
                notifyPromotedChildDidPaint()
            }

            let rawRegions = UInt32(renderer().settings().visibleDebugOverlayRegions())
            let overlayMask =
                UInt32(WebCore.DebugOverlayRegions.TouchActionRegion.rawValue)
                | UInt32(WebCore.DebugOverlayRegions.TouchEventRegion.rawValue)
                | UInt32(WebCore.DebugOverlayRegions.EditableElementRegion.rawValue)
                | UInt32(WebCore.DebugOverlayRegions.WheelEventHandlerRegion.rawValue)
                | UInt32(WebCore.DebugOverlayRegions.InteractionRegion.rawValue)
            if (rawRegions & overlayMask) != 0 {
                paintDebugOverlays(graphicsLayer, context)
            }
            return
        }

        #if USE_SYSTEM_PREVIEW && ENABLE_MODEL_PROCESS
        if WebCore.RenderLayerBacking.isSameGraphicsLayer(graphicsLayer, systemPreviewBadgeLayerForSwift()) {
            paintSystemPreviewBadgeLayer(context, clip)
            return
        }
        #endif

        if WebCore.RenderLayerBacking.isSameGraphicsLayer(graphicsLayer, graphicsLayerForSwift(.HorizontalScrollbar)) {
            if m_owningLayer.hasVisibleContent(), let scrollableArea = m_owningLayer.scrollableArea() {
                if let scrollbar = scrollableArea.horizontalScrollbar() {
                    WebCore.RenderLayerScrollableArea.paintScrollbar(
                        scrollbar,
                        context,
                        dirtyRect,
                        WebCore.RenderLayerScrollableArea.ScrollbarPaintBehaviors()
                    )
                }
            }
        } else if WebCore.RenderLayerBacking.isSameGraphicsLayer(graphicsLayer, graphicsLayerForSwift(.VerticalScrollbar)) {
            if m_owningLayer.hasVisibleContent(), let scrollableArea = m_owningLayer.scrollableArea() {
                if let scrollbar = scrollableArea.verticalScrollbar() {
                    WebCore.RenderLayerScrollableArea.paintScrollbar(
                        scrollbar,
                        context,
                        dirtyRect,
                        WebCore.RenderLayerScrollableArea.ScrollbarPaintBehaviors()
                    )
                }
            }
        } else if WebCore.RenderLayerBacking.isSameGraphicsLayer(graphicsLayer, graphicsLayerForSwift(.ScrollCorner)) {
            guard let scrollableArea = m_owningLayer.scrollableArea() else {
                preconditionFailure()
            }
            let controlsRects = scrollableArea.overflowControlsRects()
            let cornerRect = controlsRects.scrollCornerOrResizerRect()
            context.save()
            defer {
                context.restore()
            }
            context.translate(WebCore.FloatSize(Float(0 &- cornerRect.x()), Float(0 &- cornerRect.y())))
            var transformedClip = WebCore.LayoutRect(clip)
            transformedClip.moveBy(WebCore.LayoutPoint(cornerRect.location()))

            scrollableArea.paintScrollCorner(
                context,
                WebCore.IntPoint(),
                controlsRects.scrollCorner,
                WebCore.snappedIntRect(transformedClip)
            )
            scrollableArea.paintResizer(context, WebCore.LayoutPoint(), controlsRects.resizer, transformedClip)
        }
    }

    fileprivate func rendererIsRunningOrAboutToRunAcceleratedTransformRelatedAnimation() -> Bool {
        let styleable = WebCore.Styleable.fromRenderer(renderer())
        if let styleable = styleable.value {
            return styleable.isRunningOrAboutToRunAcceleratedTransformRelatedAnimation()
        }
        return false
    }
}
