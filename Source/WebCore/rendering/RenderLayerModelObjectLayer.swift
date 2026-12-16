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
 * Copyright (C) 1999 Lars Knoll (knoll@kde.org)
 *           (C) 1999 Antti Koivisto (koivisto@kde.org)
 *           (C) 2005 Allan Sandfeld Jensen (kde@carewolf.com)
 *           (C) 2005, 2006 Samuel Weinig (sam.weinig@gmail.com)
 * Copyright (C) 2005-2025 Apple Inc. All rights reserved.
 * Copyright (C) 2010-2015 Google Inc. All rights reserved.
 * Copyright (C) 2023, 2024 Igalia S.L.
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Library General Public
 * License as published by the Free Software Foundation; either
 * version 2 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Library General Public License for more details.
 *
 * You should have received a copy of the GNU Library General Public License
 * along with this library; see the file COPYING.LIB.  If not, write to
 * the Free Software Foundation, Inc., 51 Franklin Street, Fifth Floor,
 * Boston, MA 02110-1301, USA.
 */

// RenderLayerModelObject's layer, style transitions, SVG coordinate/transform helpers, and SVG painting.
// WebCore.RenderLayerModelObject names this file in SWIFT_PRIVATE_FILEID.

private import Synchronization
public import WebCore_Private

// Used to store state between styleWillChange and styleDidChange
private struct StyleChangeFlags: ~Copyable {
    var wasFloating = false
    var hadLayer = false
    var wasTransformed = false
    var layerWasSelfPainting = false

    struct Snapshot {
        let wasFloating: Bool
        let hadLayer: Bool
        let wasTransformed: Bool
        let layerWasSelfPainting: Bool
    }

    func snapshot() -> Snapshot {
        Snapshot(
            wasFloating: wasFloating,
            hadLayer: hadLayer,
            wasTransformed: wasTransformed,
            layerWasSelfPainting: layerWasSelfPainting
        )
    }
}

@available(*, unavailable)
extension StyleChangeFlags: Sendable {}

private let styleChangeFlags = Mutex(StyleChangeFlags())

private func currentStyleChangeFlags() -> StyleChangeFlags.Snapshot {
    styleChangeFlags.withLock { $0.snapshot() }
}

private func modelObjectFloatRect(_ rect: WebCore.LayoutRect) -> WebCore.FloatRect {
    WebCore.FloatRect(rect.x().toFloat(), rect.y().toFloat(), rect.width().toFloat(), rect.height().toFloat())
}

private func isSameAffineTransform(_ lhs: WebCore.AffineTransform, _ rhs: WebCore.AffineTransform) -> Bool {
    lhs.a() == rhs.a()
        && lhs.b() == rhs.b()
        && lhs.c() == rhs.c()
        && lhs.d() == rhs.d()
        && lhs.e() == rhs.e()
        && lhs.f() == rhs.f()
}

private func safeFPDivision(_ u: Double, _ v: Double) -> Double {
    if v < 1 && u > v * Double.greatestFiniteMagnitude {
        return Double.greatestFiniteMagnitude
    }
    if v > 1 && u < v * Double.leastNormalMagnitude {
        return 0
    }
    return u / v
}

private func areEssentiallyEqual(_ u: Double, _ v: Double) -> Bool {
    if u == v {
        return true
    }
    let delta = abs(u - v)
    let epsilon = Double.ulpOfOne
    return safeFPDivision(delta, abs(u)) <= epsilon && safeFPDivision(delta, abs(v)) <= epsilon
}

extension WebCore.RenderLayerModelObject {
    @cxx
    @implementation
    public func hasSelfPaintingLayer() -> Bool {
        layer()?.isSelfPaintingLayer() ?? false
    }

    @cxx
    @implementation
    public func createLayerIfAllowed() -> Bool {
        if layer() != nil || !isLayerCreationAllowedForSubtree {
            return false
        }
        createLayer()
        if parentRendererOfRenderObject(self) != nil && !needsLayout(), let createdLayer = layer() {
            createdLayer.setRepaintStatusBody(.NeedsFullRepaint)
        }
        return true
    }

    /// Whether this SVG renderer requires a layer for grouping, transforms, reflections, or filter references.
    @cxx
    @implementation
    public func requiresLayerForSVGIntrinsicReasons() -> Bool {
        if WebCore.isSVGElementReferencedByFEImage(self) {
            return true
        }

        // Plain 2D transforms need no layer, paintRendererByApplyingTransformForSVG() handles them.
        // 3D transforms require compositing, hence a layer, as do grouping effects, z-index, etc.
        return WebCore.RenderElement.createsGroupForStyleExcludingClipPathAndMask(self[.Style])
            || hasSVGGroupingWillChangeProperty()
            || hasSVG3DTransformRelatedProperty()
            || hasReflection()
            || WebCore.rendererHasNonAutoSpecifiedZIndex(self)
            || self[.Style].isolation() != .Auto
    }

    /// Whether this SVG renderer has any 3D transform, perspective, or backface-visibility property.
    @cxx
    @implementation
    public func hasSVG3DTransformRelatedProperty() -> Bool {
        self[.Style].has3DTransformOperation()
            || WebCore.rendererHasPreserve3DTransformStyle(self)
            || !self[.Style].perspectiveIsNone()
            || hasHiddenBackface()
    }

    @cxx
    @implementation
    func styleWillChangeForSwift(_ diff: WebCore.Style.Difference, _ clipChanged: Bool) {
        let wasFloating = isFloating()
        let currentLayer = layer()
        let hadLayer = hasLayer()
        let wasTransformed = isTransformed()
        let layerWasSelfPainting = hadLayer ? (currentLayer?.isSelfPaintingLayer() ?? false) : false
        styleChangeFlags.withLock { flags in
            flags.wasFloating = wasFloating
            flags.hadLayer = hadLayer
            flags.wasTransformed = wasTransformed
            flags.layerWasSelfPainting = layerWasSelfPainting
        }

        if diff.result == .RepaintLayer && parentRendererOfRenderObject(self) != nil && clipChanged, let currentLayer {
            currentLayer.clearClipRectsIncludingDescendants()
        }
    }

    @inline(never)
    private func prepareToRemoveLayerIfParented() -> Bool {
        guard let currentLayer = layer(), currentLayer.parent() != nil else {
            return false
        }
        if hasOldStyle() && self[.OldStyle].usedBlendMode() != .Normal {
            currentLayer.willRemoveChildWithBlendMode()
        }
        return true
    }

    @cxx
    @implementation
    func styleDidChangeForSwift(
        _ diff: WebCore.Style.Difference,
        _ previousSVGTransform: WebCore.RenderLayer.OptionalAffineTransform,
        _ fillOrStrokeChanged: Bool
    ) -> Bool {
        // Drop the cached paint-server resolution only when fill/stroke actually changed. SVG animation
        // restyles the element every frame (e.g. the transform presentation attribute) without touching
        // fill/stroke, and the cache must survive those to be worthwhile.
        if fillOrStrokeChanged {
            invalidateSVGPaintServerCache()
        }

        let flags = currentStyleChangeFlags()
        var gainedOrLostLayer = false
        if requiresLayer() {
            if createLayerIfAllowed() {
                gainedOrLostLayer = true
                if flags.wasFloating && isFloating() {
                    setChildNeedsLayout()
                }
            }
        } else if prepareToRemoveLayerIfParented() {
            gainedOrLostLayer = true
            // For CSS renderers every transform-related property forces a layer, so reaching the
            // layer-removal branch means there is no transform and these flags can be cleared. Under
            // LBSE a plain 2D SVG transform needs no layer, so an SVG renderer can lose its layer while
            // still being transformed. updateFromStyle() above already set the correct flags for it, so
            // leave them untouched here.
            removeOnlyThisLayerWithRepaint()
            updateCachedNominalTransform()
            if flags.wasFloating && isFloating() {
                setChildNeedsLayout()
            }
            if flags.wasTransformed {
                setNeedsLayoutAndInvalidateContentLogicalWidths()
            }
        }

        if let currentLayer = layer() {
            currentLayer.styleChanged(diff)
            #if ENABLE_IOS_TOUCH_EVENTS
            if diff.result == .RecompositeLayer
                || diff.result.rawValue >= WebCore.Style.DifferenceResult.LayoutOutOfFlowMovementOnly.rawValue
            {
                document().invalidateRenderingDependentRegions()
            }
            #endif
            if flags.hadLayer && currentLayer.isSelfPaintingLayer() != flags.layerWasSelfPainting {
                setChildNeedsLayout()
            }
        }

        if let previousTransform = previousSVGTransform.value {
            _ = markSVGTextForRelayoutIfScaleChanged(previousTransform, nominalTransform())
        }

        let newStyleIsViewportConstrained = self[.Style].hasViewportConstrainedPosition()
        let oldStyleIsViewportConstrained = hasOldStyle() && self[.OldStyle].hasViewportConstrainedPosition()
        if newStyleIsViewportConstrained != oldStyleIsViewportConstrained {
            if newStyleIsViewportConstrained && layer() != nil {
                view().frameView().addViewportConstrainedObject(self)
            } else {
                view().frameView().removeViewportConstrainedObject(self)
            }
        }

        if hasOldStyle() && !self[.OldStyle].scrollPaddingEqual(self[.Style]) {
            if isDocumentElementRenderer() {
                view().frameView().updateScrollbarSteps()
            } else if let currentLayer = layer() {
                currentLayer.updateScrollbarSteps()
            }
        }

        if hasOldStyle() && !self[.OldStyle].scrollSnapDataEquivalent(self[.Style]) {
            if let scrollSnapBox = enclosingScrollableContainer() {
                scrollSnapBox.setNeedsLayout()
            }
        }

        return gainedOrLostLayer
    }

    @cxx
    @implementation
    public func hasAcceleratedCompositing() -> Bool {
        view().compositor().hasAcceleratedCompositing()
    }

    @cxx
    @implementation
    public func shouldPlaceVerticalScrollbarOnLeft() -> Bool {
        // RTL Scrollbars require some system support, and this system support does not exist on certain versions of macOS. iOS uses a
        // separate mechanism.
        #if os(iOS) || os(tvOS) || os(watchOS) || os(visionOS) // PLATFORM(IOS_FAMILY)
        return false
        #else
        switch settings().userInterfaceDirectionPolicy() {
        case .Content:
            return self[.Style].shouldPlaceVerticalScrollbarOnLeft()
        case .System:
            return settings().systemLayoutDirection() == .RTL
        @unknown default:
            assertionFailure()
            return self[.Style].shouldPlaceVerticalScrollbarOnLeft()
        }
        #endif
    }

    @cxx
    @implementation
    public override func transformRelatedPropertyDidChange() {
        guard let layer = layer(), let backing = layer.backing() else {
            return
        }
        backing.transformRelatedPropertyDidChange()
    }

    // MARK: SVG transforms & coordinate mapping

    /// Updates the supplemental and layer transforms for an SVG renderer.
    @cxx
    @implementation
    public func updateTransform() {
        assert(document().settings().layerBasedSVGEngineEnabled())
        updateSupplementalTransform()
        if hasLayer() {
            updateLayerTransform()
        } else {
            updateCachedNominalTransform()
        }
    }

    @cxx
    @implementation
    func adjustSVGVisibleRects(
        _ rects: WebCore.RenderObject.RepaintRects
    ) -> WebCore.RenderObject.RepaintRects {
        var adjustedRects = rects

        var locationOffset = WebCore.LayoutSize()
        if isRenderSVGModelObject() {
            let loc = currentSVGLayoutLocation()
            locationOffset = WebCore.LayoutSize(loc.x(), loc.y())
        } else if isRenderSVGBlock(), let box = asRenderBox() {
            locationOffset = box.locationOffset()
        }

        // We are now in our parent container's coordinate space. Apply our transform to obtain a bounding box
        // in the parent's coordinate space that encloses us.
        if !hasLayer() {
            // Apply the transform before locationOffset, like the layer path. Don't check isTransformed():
            // the flags may already reflect the new transform, while the cache still holds the old one.
            let svgTransform = nominalTransform()
            if !svgTransform.isIdentity() {
                adjustedRects.transform(svgTransform.toTransformationMatrix())
            }
        } else if let currentLayer = layer(), let layerTransform = currentLayer.transformValue().value {
            adjustedRects.transform(layerTransform)
        }

        adjustedRects.move(locationOffset)
        return adjustedRects
    }

    @cxx
    @implementation
    func applySVGTransformForSwift(
        _ initialTransform: WebCore.TransformationMatrix,
        _ cssTransform: WebCore.TransformationMatrix,
        _ hasCSSTransform: Bool,
        _ cssAffectedByTransformOrigin: Bool,
        _ resolvedOriginTranslate: WebCore.FloatPoint3D,
        _ svgTransform: WebCore.AffineTransform,
        _ motionTransform: WebCore.RenderLayer.OptionalAffineTransform,
        _ preApplyTransform: WebCore.RenderLayer.OptionalAffineTransform,
        _ postApplyTransform: WebCore.RenderLayer.OptionalAffineTransform,
        _ options: WebCore.RenderLayer.TransformResolverOptions
    ) -> WebCore.TransformationMatrix {
        let motionValue = motionTransform.value
        let preValue = preApplyTransform.value
        let postValue = postApplyTransform.value
        let hasMotionOrExternalTransform = preValue != nil || postValue != nil || motionValue != nil
        let hasSVGTransform = !svgTransform.isIdentity() || hasMotionOrExternalTransform

        // Common case: 'viewBox' set on outermost <svg> element -> 'preApplyTransform'
        // passed by RenderSVGViewportContainer::applyTransform(), the anonymous single child
        // of RenderSVGRoot, that wraps all direct children from <svg> as present in DOM. All
        // other transformations are unset (no need to compute transform-origin, etc. in that case).
        if !hasCSSTransform && !hasSVGTransform {
            return initialTransform
        }

        var affectedByTransformOrigin = false
        if WebCore.RenderLayer.includesTransformOrigin(options) {
            if let preValue, !preValue.isIdentityOrTranslation() {
                affectedByTransformOrigin = true
            } else if let postValue, !postValue.isIdentityOrTranslation() {
                affectedByTransformOrigin = true
            } else if let motionValue, !motionValue.isIdentityOrTranslation() {
                affectedByTransformOrigin = true
            } else if hasCSSTransform {
                affectedByTransformOrigin = cssAffectedByTransformOrigin
            } else {
                affectedByTransformOrigin = !svgTransform.isIdentityOrTranslation()
            }
        }

        let originTranslate = affectedByTransformOrigin ? resolvedOriginTranslate : WebCore.FloatPoint3D()

        func applyAffine(_ matrix: inout WebCore.TransformationMatrix, _ affine: WebCore.AffineTransform) {
            if affine.isIdentity() {
                return
            }
            if affine.isIdentityOrTranslation() {
                matrix.translateBy(affine.e(), affine.f())
            } else {
                matrix.multiplyBy(affine.toTransformationMatrix())
            }
        }

        var transform = initialTransform
        if !originTranslate.isZero() {
            transform.translateBy(Double(originTranslate.x()), Double(originTranslate.y()), Double(originTranslate.z()))
        }

        if let motionValue {
            applyAffine(&transform, motionValue)
        }

        if let preValue {
            applyAffine(&transform, preValue)
        }

        // CSS transforms take precedence over SVG transforms.
        if hasCSSTransform {
            transform.multiplyBy(cssTransform)
        } else if !svgTransform.isIdentity() {
            applyAffine(&transform, svgTransform)
        }

        if let postValue {
            applyAffine(&transform, postValue)
        }

        if !originTranslate.isZero() {
            transform.translateBy(Double(-originTranslate.x()), Double(-originTranslate.y()), Double(-originTranslate.z()))
        }
        return transform
    }

    @cxx
    @implementation
    func didUpdateSVGTransformFlagsForSwift(_ wasTransformed: Bool) {
        // When the isTransformed() state changes, the enclosing layer's SVG children order cache
        // must be rebuilt. A transformed non-layer renderer is collected as a single atomic entry
        // without recursing into its subtree, so any layered descendants are not registered in
        // the DOM-order list. A stale classification either drops those descendants (when toggled
        // to transformed) or leaves them un-wrapped by the new transform (when toggled away).
        if isTransformed() != wasTransformed {
            // dirtyChildrenInDOMOrderForSVG() asserts isSVGLayer(), so only an SVG layer may receive it. A
            // non-SVG enclosing layer (reachable for an SVG renderer reparented under non-SVG content) has
            // no DOM-order cache to rebuild.
            if let layer = enclosingLayer(), layer.isSVGLayer() {
                layer.dirtyChildrenInDOMOrderForSVG()
            }
        }
    }

    @cxx
    @implementation
    public func svgTransformAttributeChangeInducesLayerComposition() -> Bool {
        // True when a just-parsed SVG transform attribute flips whether this container needs a layer,
        // so the change must create or destroy one. A 2D transform gates layer creation for any SVG
        // container (requiresLayer() returns true for isTransformed() && isRenderSVGContainer()), which
        // covers both <g> (RenderSVGTransformableContainer) and nested <svg> (RenderSVGViewportContainer).
        if !isRenderSVGContainer() {
            return false
        }
        // requiresLayer() reads the cached hasSVGTransform() flag - so make sure it's not stale.
        updateHasSVGTransformFlags()
        return requiresLayer() != hasLayer()
    }

    /// Refreshes SVG transforms, invalidates affected stroke caches, and schedules repaints after an attribute change.
    @cxx
    @implementation
    public func updateTransformAndRepaintForSVGAfterAttributeChange(
        _ repaintMode: WebCore.RenderLayerModelObject.SVGAttributeChangeRepaintMode
    ) {
        assert(document().settings().layerBasedSVGEngineEnabled())

        updateHasSVGTransformFlags()

        // A layer is neither created nor destroyed below, so probe it once up front.
        let isLayered = hasLayer()
        assert(!isRenderSVGContainer() || requiresLayer() == isLayered)

        let identity = WebCore.AffineTransform()

        // Refresh the transform, returning the (previous, current) pair. Non-layered text is only probed.
        let refreshTransform: () -> (WebCore.AffineTransform, WebCore.AffineTransform) = {
            if isLayered, let currentLayer = self.layer() {
                let previousTransform = currentLayer.transformValue().value?.toAffineTransform() ?? identity
                self.updateTransform()
                let currentTransform = currentLayer.transformValue().value?.toAffineTransform() ?? identity
                if previousTransform.isIdentity() && !currentTransform.isIdentity() {
                    currentLayer.forceStackingContextIfNeeded()
                }
                currentLayer.setSelfAndDescendantsNeedPositionUpdate()
                return (previousTransform, currentTransform)
            }
            if self.isRenderSVGModelObject() {
                let previousTransform = self.nominalTransform()
                self.updateTransform()
                return (previousTransform, self.nominalTransform())
            }
            // Caching it now would feed updateScaledFont() a reference box that is only final after layout.
            if self.isRenderSVGText() {
                return (self.nominalTransform(), self.computeNominalTransform())
            }
            return (identity, identity)
        }

        let (previousTransform, currentTransform) = refreshTransform()

        // A scale change re-measures the text at the new on-screen font size (SVG sizes glyphs by the
        // transform scale). Mark the affected text - this renderer when the transform is on a <text>,
        // otherwise the transformed container's text descendants - and let layout recompute its metrics,
        // refresh its cached transform and repaint. setNeedsLayout() also defers the flush's position
        // update, which would otherwise run with the new transform but pre-relayout metrics.
        if markSVGTextForRelayoutIfScaleChanged(previousTransform, currentTransform) {
            repaintClientsOfReferencedSVGResources()
            return
        }

        // An ancestor container's own bounding boxes (its object, stroke and repaint bounding boxes) and
        // cached visual overflow rect are computed from its descendants, so they include this renderer's
        // transformed bounds and go stale when its transform changes. This path skips the layout that would
        // recompute them, so when the transform actually
        // changed, invalidate both up the ancestor chain to the SVG root, giving getBBox() and paint or
        // hit-test culling a fresh rect. The scale-change paths above already scheduled a relayout for this.
        if !isSameAffineTransform(previousTransform, currentTransform) {
            invalidateCachedSVGBoundingBoxesOfAncestors()
        }

        // Scale unchanged, so no relayout is needed - just repaint the move. For a non-layered renderer
        // the batched transform flush repaints the moved region by comparing the renderer's repaint rect
        // from before and after the change, but it skips RenderSVGText because a text rect depends on
        // metrics the flush does not recompute. So non-layered text caches its transform here
        // (refreshTransform() only probed it) and compares its own before and after rects. Other
        // non-layered renderers were already cached by refreshTransform() and repainted by the flush.
        // Layered renderers repaint through their layer position update.
        if isRenderSVGText() && !isLayered {
            repaintAfterSVGTransformChangeForSwift()
        } else if !isLayered && repaintMode == .Issue {
            repaint(.No)
        }

        // Renderers inside <clipPath>/<mask>/<pattern>/etc. don't paint directly - a transform
        // change is only visible by repainting the resource's clients.
        repaintClientsOfReferencedSVGResources()
    }

    private func markSVGTextForRelayoutIfScaleChanged(
        _ previousTransform: WebCore.AffineTransform,
        _ currentTransform: WebCore.AffineTransform
    ) -> Bool {
        // A re-layout is only necessary when the effective x/y scale changes: the next RenderSVGText
        // layout then sees a different screen font scaling factor, text metrics, etc.
        if isSameAffineTransform(previousTransform, currentTransform)
            || (areEssentiallyEqual(previousTransform.xScale(), currentTransform.xScale())
                && areEssentiallyEqual(previousTransform.yScale(), currentTransform.yScale()))
        {
            return false
        }

        if isRenderSVGText() {
            WebCore.markSVGTextNeedsRelayout(self)
            return true
        }

        var markedAny = false
        var current = firstChild()
        while let node = current {
            if node.isRenderSVGText(), let elementNode = node.asRenderElement() {
                WebCore.markSVGTextNeedsRelayout(elementNode)
                markedAny = true
            }
            if let elementRenderer = node.asRenderElement(), let child = elementRenderer.firstChild() {
                current = child
            } else {
                var walk: WebCore.RenderObject? = node
                var nextNode: WebCore.RenderObject? = nil
                while let ancestor = walk, !WebCore.RenderObject.isSameRenderer(ancestor, self) {
                    if let sibling = ancestor.nextSibling() {
                        nextNode = sibling
                        break
                    }
                    walk = parentRendererOfRenderObject(ancestor)
                }
                current = nextNode
            }
        }
        return markedAny
    }

    @cxx
    @implementation
    public func invalidateCachedSVGBoundingBoxesOfAncestors() {
        var ancestor = parentRendererOfRenderObject(self)
        while let current = ancestor {
            if let svgAncestor = current.asRenderLayerModelObject() {
                svgAncestor.invalidateCachedSVGTransformDependentBoundingBoxes()
                svgAncestor.invalidateCachedVisualOverflowRect()
                if svgAncestor.hasLayer(), let ancestorLayer = svgAncestor.layer() {
                    ancestorLayer.setNeedsPositionUpdate()
                }
            }
            if current.isRenderSVGRoot() {
                break
            }
            ancestor = parentRendererOfRenderObject(current)
        }
    }

    private static func invalidateNonScalingStrokeCachesInSubtree(
        _ renderer: WebCore.RenderElement
    ) {
        if renderer.isRenderSVGShape() || renderer.isRenderSVGText() {
            WebCore.invalidateSVGLeafNonScalingStrokeCaches(renderer)
            return
        }

        if let svgRenderer = renderer.asRenderLayerModelObject() {
            svgRenderer.invalidateCachedSVGTransformDependentBoundingBoxes()
            svgRenderer.invalidateCachedVisualOverflowRect()
        }

        var child = renderer.firstChild()
        while let current = child {
            if let elementChild = current.asRenderElement(), elementChild.mayHaveNonScalingStrokeInSubtree() {
                invalidateNonScalingStrokeCachesInSubtree(elementChild)
            }
            child = current.nextSibling()
        }
    }

    /// Invalidates cached non-scaling stroke paths across the SVG subtree when the transform changes.
    @cxx
    @implementation
    public func invalidateNonScalingStrokeCachesInSubtreeForSVG(
        _ oldTransform: WebCore.RenderLayer.OptionalAffineTransform,
        _ newTransform: WebCore.AffineTransform
    ) {
        if !mayHaveNonScalingStrokeInSubtree() {
            return
        }

        // Translations leave non scaling stroke boxes unchanged.
        if let old = oldTransform.value,
            old.a() == newTransform.a()
                && old.b() == newTransform.b()
                && old.c() == newTransform.c()
                && old.d() == newTransform.d()
        {
            return
        }

        Self.invalidateNonScalingStrokeCachesInSubtree(self)
        invalidateCachedSVGBoundingBoxesOfAncestors()
    }

    // MARK: SVG clipping & painting

    /// Whether this SVG leaf renderer should paint in the current paint phase and root.
    @cxx
    @implementation
    public func shouldPaintSVGLeafRenderer(
        _ paintInfo: WebCore.PaintInfoView,
        _ relevantPaintPhases: WebCore.RenderLayerModelObject.PaintPhases
    ) -> Bool {
        if paintInfo.paintingDisabled() {
            return false
        }

        if !relevantPaintPhases.contains(paintInfo.phase()) {
            return false
        }

        if !paintInfo.shouldPaintWithinRoot(self) {
            return false
        }

        if usedVisibility() == .Hidden || self[.Style].displayIsNone() {
            return false
        }

        return true
    }

    @cxx
    @implementation
    public func shouldPaintSVGContainerRenderer(
        _ paintInfo: WebCore.PaintInfoView,
        _ relevantPaintPhases: WebCore.RenderLayerModelObject.PaintPhases
    ) -> Bool {
        let phase = paintInfo.phase()
        if phase != .EventRegion {
            if paintInfo.paintingDisabled() {
                return false
            }
        }

        if !relevantPaintPhases.contains(phase) {
            return false
        }

        if !paintInfo.shouldPaintWithinRoot(self) {
            return false
        }

        if self[.Style].displayIsNone() {
            return false
        }

        // Children can override with "visibility: visible", per SVG spec.
        let paintedIfHidden = phase == .Foreground || phase == .ClippingMask || phase == .Mask
        if !paintedIfHidden && usedVisibility() == .Hidden {
            return false
        }

        return true
    }

    @cxx
    @implementation
    public func paintSVGEventRegion(_ paintInfo: WebCore.PaintInfoView, _ paintOffset: WebCore.LayoutPoint) {
        let phase = paintInfo.phase()
        assert(phase == .EventRegion)
        if usedVisibility() == .Hidden || objectBoundingBox().isEmpty() {
            return
        }

        let adjustedPaintOffset = paintOffset + currentSVGLayoutLocation()
        let coordinateSystemOriginTranslation = adjustedPaintOffset - nominalSVGLayoutLocation()
        var eventRegionBounds = strokeBoundingBox()
        eventRegionBounds.move(
            WebCore.FloatSize(coordinateSystemOriginTranslation.width().toFloat(), coordinateSystemOriginTranslation.height().toFloat())
        )
        guard let eventRegionContext = paintInfo.eventRegionContext() else {
            preconditionFailure()
        }
        eventRegionContext.unite(WebCore.FloatRoundedRect(eventRegionBounds, WebCore.CornerRadii()), self, self[.Style], false)
    }

    // MARK: Content change

    @cxx
    @implementation
    public func contentChanged(_ changeType: WebCore.ContentChangeType, _ dirtyRect: WebCore.RenderLayer.OptionalFloatRect) {
        if let layer = layer() {
            layer.contentChanged(changeType, dirtyRect)
        }
    }

    // MARK: Nominal & user-space transforms

    /// Computes the nominal local-to-parent transform for an SVG renderer.
    @cxx
    @implementation
    public func computeNominalTransform() -> WebCore.AffineTransform {
        assert(document().settings().layerBasedSVGEngineEnabled())
        var transform = WebCore.TransformationMatrix()
        let referenceBoxRect = transformReferenceBoxRect(self[.Style])
        applyTransform(
            &transform,
            self[.Style],
            referenceBoxRect,
            WebCore.RenderLayer.allTransformOperations()
        )
        return transform.toAffineTransform()
    }

    /// Returns the cached layer transform or computes the nominal SVG transform.
    @cxx
    @implementation
    public func nominalTransform() -> WebCore.AffineTransform {
        if hasLayer() {
            if let currentLayer = layer(), let transform = currentLayer.transformValue().value {
                return transform.toAffineTransform()
            }
            return WebCore.AffineTransform()
        }
        return cachedNominalTransform().value ?? WebCore.AffineTransform()
    }

    @cxx
    @implementation
    public func computeUserSpaceTransform() -> WebCore.AffineTransform {
        if !isTransformed() {
            return WebCore.AffineTransform()
        }
        return convertToUserSpaceTransform(computeNominalTransform())
    }

    // The nominal transform is relative to nominalSVGLayoutLocation(); this one is relative to the user space origin.
    private func convertToUserSpaceTransform(_ nominalTransform: WebCore.AffineTransform) -> WebCore.AffineTransform {
        if nominalTransform.isIdentity() {
            return nominalTransform
        }
        let location = nominalSVGLayoutLocation()
        let offsetX = Double(location.x().toFloat())
        let offsetY = Double(location.y().toFloat())
        return WebCore.AffineTransform(1, 0, 0, 1, offsetX, offsetY)
            * nominalTransform
            * WebCore.AffineTransform(1, 0, 0, 1, -offsetX, -offsetY)
    }
}

extension WebCore {
    /// Whether geometry for the renderer is snapped to device pixels.
    @cxx
    @implementation
    public static func rendererNeedsPixelSnapping(_ renderer: borrowing WebCore.RenderLayerModelObject) -> Bool {
        let renderer = copy renderer
        if renderer.document().settings().layerBasedSVGEngineEnabled()
            && renderer.isSVGLayerAwareRenderer()
            && !renderer.isRenderSVGRoot()
        {
            return false
        }
        return true
    }

    /// Snaps the rectangle to device pixels when pixel snapping applies to the renderer.
    @cxx
    @implementation
    public static func snapRectToDevicePixelsIfNeeded(
        _ rect: WebCore.LayoutRect,
        _ renderer: borrowing WebCore.RenderLayerModelObject
    ) -> WebCore.FloatRect {
        let renderer = copy renderer
        if !WebCore.rendererNeedsPixelSnapping(renderer) {
            return modelObjectFloatRect(rect)
        }
        return WebCore.snapRectToDevicePixels(rect, renderer.document().pixelSnappingScaleFactor())
    }

    /// Snaps the rectangle to device pixels when pixel snapping applies to the renderer.
    @cxx
    @implementation
    public static func snapRectToDevicePixelsIfNeeded(
        _ rect: WebCore.FloatRect,
        _ renderer: borrowing WebCore.RenderLayerModelObject
    ) -> WebCore.FloatRect {
        let renderer = copy renderer
        if !WebCore.rendererNeedsPixelSnapping(renderer) {
            return rect
        }
        return WebCore.snapRectToDevicePixels(WebCore.LayoutRect(rect), renderer.document().pixelSnappingScaleFactor())
    }
}
