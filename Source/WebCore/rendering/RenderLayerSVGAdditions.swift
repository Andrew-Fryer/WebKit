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

// Paint order item scalar metadata; child renderer weak references live on RenderLayer.
private struct SVGPaintOrderItem: Sendable {
    var expectedLayerOwner: UInt64
    var zIndex: Int32
    // Only relevant for non-layer items:
    var phasesRaw: UInt16
    // Accumulated offset of split non-layered ancestors, relative to the
    // SVG container layer's renderer.
    var offsetWidthRaw: Int32
    var offsetHeightRaw: Int32

    init(expectedLayerOwner: UInt64, zIndex: Int32, phasesRaw: UInt16, accumulatedAncestorOffset: WebCore.LayoutSize) {
        self.expectedLayerOwner = expectedLayerOwner
        self.zIndex = zIndex
        self.phasesRaw = phasesRaw
        self.offsetWidthRaw = accumulatedAncestorOffset.width().rawValue()
        self.offsetHeightRaw = accumulatedAncestorOffset.height().rawValue()
    }

    var accumulatedAncestorOffset: WebCore.LayoutSize {
        WebCore.LayoutSize(
            WebCore.LayoutUnit.fromRawValue(offsetWidthRaw),
            WebCore.LayoutUnit.fromRawValue(offsetHeightRaw)
        )
    }
}

// FIXME: Make this private once a private type links under ThinLTO on Windows ("Invalid weak external").
struct SVGPaintOrderEntry {
    enum Kind {
        case layered
        case atomic
        case outlineOnly
    }

    var kind: Kind
    var renderer: WebCore.RenderElement
    var layer: WebCore.RenderLayer?
    var zIndex: Int32
    var accumulatedAncestorOffset: WebCore.LayoutSize

    init(
        kind: Kind,
        renderer: WebCore.RenderElement,
        layer: WebCore.RenderLayer?,
        zIndex: Int32,
        accumulatedAncestorOffset: WebCore.LayoutSize
    ) {
        self.kind = kind
        self.renderer = renderer
        self.layer = layer
        self.zIndex = zIndex
        self.accumulatedAncestorOffset = accumulatedAncestorOffset
    }

    init(atomic renderer: WebCore.RenderElement, _ ancestorOffset: WebCore.LayoutSize) {
        self.init(kind: .atomic, renderer: renderer, layer: nil, zIndex: 0, accumulatedAncestorOffset: ancestorOffset)
    }
}

private struct SVGTransformValues: Sendable, Equatable {
    var m11: Double
    var m12: Double
    var m13: Double
    var m14: Double
    var m21: Double
    var m22: Double
    var m23: Double
    var m24: Double
    var m31: Double
    var m32: Double
    var m33: Double
    var m34: Double
    var m41: Double
    var m42: Double
    var m43: Double
    var m44: Double

    init(_ matrix: WebCore.TransformationMatrix) {
        m11 = matrix.m11()
        m12 = matrix.m12()
        m13 = matrix.m13()
        m14 = matrix.m14()
        m21 = matrix.m21()
        m22 = matrix.m22()
        m23 = matrix.m23()
        m24 = matrix.m24()
        m31 = matrix.m31()
        m32 = matrix.m32()
        m33 = matrix.m33()
        m34 = matrix.m34()
        m41 = matrix.m41()
        m42 = matrix.m42()
        m43 = matrix.m43()
        m44 = matrix.m44()
    }
}

// Per-layer SVG scalar state; weak renderer references live on RenderLayer.
private struct RenderLayerSVGData: Sendable {
    var childrenInDOMOrderDirty = true
    var containerTransformForRepaintRects: SVGTransformValues? = nil
    var childrenInDOMOrder: [SVGPaintOrderItem] = []

    mutating func dirtyChildrenInDOMOrder() {
        childrenInDOMOrderDirty = true
        // Use shrink(0) instead of clear() to retain our capacity.
        childrenInDOMOrder.removeAll(keepingCapacity: true)
    }
}

private let renderLayerSVGDataTable = Synchronization.Mutex<[UInt64: RenderLayerSVGData]>([:])
private let renderLayerSVGDataCount = Synchronization.Atomic<Int>(0)

@inline(always)
func removeRenderLayerSVGState(for owner: UInt64) {
    guard renderLayerSVGDataCount.load(ordering: .relaxed) != 0 else {
        return
    }
    precondition(WTF.isMainThread())
    renderLayerSVGDataTable.withLock { table in
        _ = table.removeValue(forKey: owner)
        renderLayerSVGDataCount.store(table.count, ordering: .relaxed)
    }
}

private func rebuildSVGChildrenInDOMOrder(for layer: WebCore.RenderLayer) -> [SVGPaintOrderItem] {
    var entries: [SVGPaintOrderEntry] = []
    var anyNonZeroZIndex = false
    _ = layer.appendChildrenInDOMOrderForSVG(layer.renderer(), WebCore.LayoutSize(), &anyNonZeroZIndex, &entries)

    // Sort by z-index; for equal z-index, the sort keeps DOM order.
    // Skip entirely when no child uses z-index — collection order already matches DOM order.
    if anyNonZeroZIndex {
        entries = entries.enumerated().sorted { ($0.element.zIndex, $0.offset) < ($1.element.zIndex, $1.offset) }
            .map { $0.element }
    }

    layer.clearSVGChildRenderers()
    var rebuiltItems: [SVGPaintOrderItem] = []
    rebuiltItems.reserveCapacity(entries.count)
    for entry in entries {
        switch entry.kind {
        case .layered:
            guard let childLayer = entry.layer else {
                preconditionFailure()
            }
            layer.appendSVGChildRenderer(entry.renderer)
            rebuiltItems.append(
                SVGPaintOrderItem(
                    expectedLayerOwner: childLayer.ownerHandleValue,
                    zIndex: entry.zIndex,
                    phasesRaw: 0,
                    accumulatedAncestorOffset: WebCore.LayoutSize()
                )
            )
        case .atomic:
            let phasesRaw = WebCore.PaintPhase.Foreground.rawValue | WebCore.PaintPhase.Outline.rawValue
            layer.appendSVGChildRenderer(entry.renderer)
            rebuiltItems.append(
                SVGPaintOrderItem(
                    expectedLayerOwner: 0,
                    zIndex: 0,
                    phasesRaw: phasesRaw,
                    accumulatedAncestorOffset: entry.accumulatedAncestorOffset
                )
            )
        case .outlineOnly:
            let phasesRaw = WebCore.PaintPhase.SelfOutline.rawValue
            layer.appendSVGChildRenderer(entry.renderer)
            rebuiltItems.append(
                SVGPaintOrderItem(
                    expectedLayerOwner: 0,
                    zIndex: 0,
                    phasesRaw: phasesRaw,
                    accumulatedAncestorOffset: entry.accumulatedAncestorOffset
                )
            )
        }
    }
    return rebuiltItems
}

private func paintSVGNonLayerMaskPhase(
    _ svgChild: WebCore.RenderLayerModelObject,
    _ context: WebCore.LentGraphicsContext,
    _ paintingInfo: WebCore.RenderLayer.LayerPaintingInfo,
    _ phase: WebCore.PaintPhase,
    _ paintBehavior: WebCore.RenderLayer.PaintBehaviors,
    _ subtreePaintRoot: WebCore.RenderObject?,
    _ hostLayer: WebCore.RenderLayer,
    _ paintOffset: WebCore.LayoutPoint
) {
    guard let rootLayer = paintingInfo.rootLayer() else {
        preconditionFailure()
    }
    hostLayer.paintSVGNonLayerRenderer(
        svgChild,
        context,
        paintingInfo.paintDirtyRect,
        phase,
        paintBehavior,
        subtreePaintRoot,
        rootLayer.renderer(),
        false,
        .No,
        paintOffset,
        false
    )
}

// Applies clip-path and mask to a non-layer SVG renderer for the lifetime of the scope, the
// non-layer counterpart of the layer paint flow. A clip-path clips with a path via ClipPathScope
// when possible. A mask, and a clip-path that cannot be a path, need a transparency layer capturing
// the renderer's foreground, which the destructor composites the mask and the clipper over with
// destination-in once the content is done.
private func finishSVGNonLayerMaskingAndBody(
    _ context: WebCore.LentGraphicsContext,
    _ svgChild: WebCore.RenderLayerModelObject,
    _ offset: WebCore.LayoutSize,
    _ paintingInfo: WebCore.RenderLayer.LayerPaintingInfo,
    _ paintBehavior: WebCore.RenderLayer.PaintBehaviors,
    _ subtreePaintRoot: WebCore.RenderObject?,
    _ hostLayer: WebCore.RenderLayer,
    _ needsMaskClipping: Bool,
    _ body: (Bool) -> Void
) {
    // The mask, and a clip that can't be a path, composite over the foreground, so they need a
    // painting context. While only the event region is collected there is nothing to composite.
    var paintsMask = false
    var paintsClippingMask = false
    var beganMaskLayer = false
    if !context.paintingDisabled() {
        paintsMask = svgChild.hasMask()
        paintsClippingMask = needsMaskClipping
        if paintsMask || paintsClippingMask {
            context.beginTransparencyLayer(1)
            beganMaskLayer = true
        }
    }

    body(beganMaskLayer)

    if beganMaskLayer {
        if paintsMask {
            paintSVGNonLayerMaskPhase(
                svgChild,
                context,
                paintingInfo,
                .Mask,
                paintBehavior,
                subtreePaintRoot,
                hostLayer,
                WebCore.LayoutPoint(offset)
            )
        }

        if paintsClippingMask {
            var maskOriginTranslation = offset
            if svgChild.isSVGLayerAwareRenderer() {
                maskOriginTranslation =
                    maskOriginTranslation
                    + WebCore.toLayoutSize(svgChild.currentSVGLayoutLocation())
                    - WebCore.toLayoutSize(svgChild.nominalSVGLayoutLocation())
            }

            var savedCTM = false
            if !maskOriginTranslation.isZero() {
                context.save()
                savedCTM = true
                context.translate(
                    WebCore.FloatSize(maskOriginTranslation.width().toFloat(), maskOriginTranslation.height().toFloat())
                )
            }

            paintSVGNonLayerMaskPhase(
                svgChild,
                context,
                paintingInfo,
                .ClippingMask,
                paintBehavior,
                subtreePaintRoot,
                hostLayer,
                WebCore.LayoutPoint()
            )

            if savedCTM {
                context.restore()
            }
        }

        context.endTransparencyLayer()
    }
}

private func dispatchSVGNonLayerBody(
    _ context: WebCore.LentGraphicsContext,
    _ svgChild: WebCore.RenderLayerModelObject,
    _ selfPaintOffset: WebCore.LayoutPoint,
    _ adjustedPaintOffset: WebCore.LayoutPoint,
    _ paintingInfo: WebCore.RenderLayer.LayerPaintingInfo,
    _ paintFlags: WebCore.RenderLayer.PaintLayerFlags,
    _ paintBehavior: WebCore.RenderLayer.PaintBehaviors,
    _ subtreePaintRoot: WebCore.RenderObject?,
    _ hostLayer: WebCore.RenderLayer,
    _ stateSavedByCaller: WebCore.StateSavedByCaller,
    _ beganMaskLayer: Bool,
    _ callKind: UInt8,
    _ itemIndex: UInt32,
    _ accumulatedAncestorOffset: WebCore.LayoutSize,
    _ layerFragments: WebCore.LayerFragments,
    _ containerBaseOffset: WebCore.LayoutPoint,
    _ isSVGRoot: Bool,
    _ sharedClipApplied: Bool
) {
    switch callKind {
    case 0:
        hostLayer.paintNonLayerRendererInTransformScopeForSVG(
            context: context,
            svgChild,
            selfPaintOffset,
            paintingInfo,
            paintFlags,
            paintBehavior,
            subtreePaintRoot,
            stateSavedByCaller,
            beganMaskLayer
        )
    case 1:
        hostLayer.paintNonLayerChildInTransformScopeForSVG(
            context: context,
            svgChild,
            selfPaintOffset,
            adjustedPaintOffset,
            paintingInfo,
            paintFlags,
            paintBehavior,
            subtreePaintRoot
        )
    default:
        hostLayer.paintNonLayerChildInDOMOrderForSVG(
            context: context,
            svgChild,
            itemIndex,
            accumulatedAncestorOffset,
            layerFragments,
            paintingInfo,
            paintFlags,
            paintBehavior,
            subtreePaintRoot,
            containerBaseOffset,
            isSVGRoot,
            sharedClipApplied
        )
    }
}

private func runSVGNonLayerClippingAndMasking(
    _ context: WebCore.LentGraphicsContext,
    _ child: WebCore.RenderElement,
    _ selfPaintOffset: WebCore.LayoutPoint,
    _ adjustedPaintOffset: WebCore.LayoutPoint,
    _ offsetFromRoot: WebCore.LayoutSize?,
    _ paintingInfo: WebCore.RenderLayer.LayerPaintingInfo,
    _ paintFlags: WebCore.RenderLayer.PaintLayerFlags,
    _ paintBehavior: WebCore.RenderLayer.PaintBehaviors,
    _ subtreePaintRoot: WebCore.RenderObject?,
    _ hostLayer: WebCore.RenderLayer,
    _ stateSavedByCaller: WebCore.StateSavedByCaller,
    _ callKind: UInt8,
    _ itemIndex: UInt32,
    _ accumulatedAncestorOffset: WebCore.LayoutSize,
    _ layerFragments: WebCore.LayerFragments,
    _ containerBaseOffset: WebCore.LayoutPoint,
    _ isSVGRoot: Bool,
    _ sharedClipApplied: Bool,
    _ unmaskedBody: () -> Void
) {
    let isCollectingEventRegion = paintFlags.contains(.CollectingEventRegion)
    guard let svgChild = child.asRenderLayerModelObject(),
        child.hasClipPath() || child.hasMask(),
        let offset = offsetFromRoot,
        !context.paintingDisabled() || isCollectingEventRegion,
        !paintingInfo.paintDirtyRect.isEmpty()
    else {
        unmaskedBody()
        return
    }

    if child.hasClipPath() {
        WebCore.RenderLayer.paintSVGNonLayerWithClipPath(
            context,
            svgChild,
            selfPaintOffset,
            adjustedPaintOffset,
            offset,
            paintingInfo,
            paintFlags,
            paintBehavior,
            subtreePaintRoot,
            hostLayer,
            stateSavedByCaller,
            callKind,
            itemIndex,
            accumulatedAncestorOffset,
            layerFragments,
            containerBaseOffset,
            isSVGRoot,
            sharedClipApplied
        )
        return
    }

    finishSVGNonLayerMaskingAndBody(
        context,
        svgChild,
        offset,
        paintingInfo,
        paintBehavior,
        subtreePaintRoot,
        hostLayer,
        false
    ) { beganMaskLayer in
        dispatchSVGNonLayerBody(
            context,
            svgChild,
            selfPaintOffset,
            adjustedPaintOffset,
            paintingInfo,
            paintFlags,
            paintBehavior,
            subtreePaintRoot,
            hostLayer,
            stateSavedByCaller,
            beganMaskLayer,
            callKind,
            itemIndex,
            accumulatedAncestorOffset,
            layerFragments,
            containerBaseOffset,
            isSVGRoot,
            sharedClipApplied
        )
    }
}

extension WebCore.RenderLayer {
    static func isOverflowHiddenForSVG(_ renderer: WebCore.RenderElement) -> Bool {
        assert(!renderer.isDocumentElementRenderer())
        return WebCore.isNonVisibleOverflow(renderer[.Style].overflowX())
    }

    static func clipsSubtreeForSVG(_ renderer: WebCore.RenderElement) -> Bool {
        WebCore.RenderSVGModelObject.clipsSubtree(renderer)
    }

    static func viewportForSVG(_ viewportContainer: WebCore.RenderElement) -> WebCore.FloatRect {
        WebCore.asRenderSVGViewportContainer(viewportContainer)?.viewport() ?? WebCore.FloatRect()
    }

    func viewBoxDisablesPaintingForSVG() -> Bool {
        let renderer = self.renderer()
        if let svgRoot = WebCore.asRenderSVGRoot(renderer) {
            return svgRoot.svgSVGElement().viewBoxDisablesPainting()
        }
        if let viewportContainer = WebCore.asRenderSVGViewportContainer(renderer) {
            return viewportContainer.svgSVGElement().viewBoxDisablesPainting()
        }
        return false
    }

    func svgViewportClipExcludesForSVG(_ hitTestLocation: WebCore.HitTestLocation) -> Bool {
        assert(isSVGLayer())
        assert(!renderer().isRenderSVGForeignObject())
        // RenderSVGRoot: viewport-clip points outside the SVG content box.
        // Ignore points outside a nested <svg> viewport. hitTestLayer() would only clip them after the children were tested.
        let renderer = self.renderer()
        if let svgRoot = WebCore.asRenderSVGRoot(renderer) {
            if svgRoot.shouldApplyViewportClip() && !hitTestLocation.intersects(svgRoot.contentBoxRect()) {
                return true
            }
        }
        if let viewportContainer = WebCore.asRenderSVGViewportContainer(renderer) {
            if Self.isOverflowHiddenForSVG(viewportContainer)
                && !hitTestLocation.intersects(
                    viewportContainer.overflowClipRect(WebCore.LayoutPoint(), .IgnoreOverlayScrollbarSize, .BlockBackground)
                )
            {
                return true
            }
        }
        return false
    }

    func hasFailedFilterForSVG() -> Bool {
        assert(isSVGLayer())
        assert(renderer().document().settings().layerBasedSVGEngineEnabled())
        // Per the SVG spec, a referenced filter that cannot be applied (missing reference,
        // empty filter) means the element must not be rendered.
        if !hasLayerFilters() || hasLayerFilterRenderer() {
            return false
        }
        return WebCore.svgHasResolvableReferenceFilterOnly(renderer())
    }

    func setupClipPathIfNeededForSVG(_ paintFlags: inout WebCore.RenderLayer.PaintLayerFlags) -> Bool {
        assert(isSVGLayer())
        assert(renderer().document().settings().layerBasedSVGEngineEnabled())

        // Applying clip-path on <clipPath> enforces us to use mask based clipping, so disable path based clipping.
        // If isPaintingResourceLayerForSVG() is true, this function was invoked via paintResourceLayerForSVG() -- clipping on <clipPath> is already
        // handled in RenderSVGResourceClipper::applyMaskClipping(), so do not set paintSVGClippingMask to true here.
        guard let container = enclosingHiddenOrResourceContainerRendererForSVG(), container.isRenderSVGResourceClipper() else {
            return false
        }

        if isPaintingSVGResourceLayerFlag {
            paintFlags.remove(WebCore.RenderLayer.PaintLayerFlags(.PaintingSVGClippingMask))
        } else {
            paintFlags.add(WebCore.RenderLayer.PaintLayerFlags(.PaintingSVGClippingMask))
        }
        return true
    }

    /// Paints this layer as an SVG resource such as a mask or pattern.
    @cxx
    @implementation
    public func paintResourceLayerForSwiftForSVG(
        _ context: WebCore.LentGraphicsContext,
        _ paintingInfo: WebCore.RenderLayer.LayerPaintingInfo,
        _ layerContentTransform: WebCore.AffineTransform
    ) {
        let wasPaintingSVGResourceLayer = isPaintingSVGResourceLayerFlag
        isPaintingSVGResourceLayerFlag = true
        context.concatCTM(layerContentTransform)

        var flags = WebCore.RenderLayer.PaintLayerFlags(.TemporaryClipRects)
        if !renderer().hasNonVisibleOverflow() {
            flags.add(WebCore.RenderLayer.PaintLayerFlags(.PaintingOverflowContents))
            flags.add(WebCore.RenderLayer.PaintLayerFlags(.PaintingOverflowContentsRoot))
        }

        paintLayer(context: context, paintingInfo, flags)

        isPaintingSVGResourceLayerFlag = wasPaintingSVGResourceLayer
    }

    func paintNonLayerRendererWithClippingAndMaskingForSVG(
        _ context: WebCore.LentGraphicsContext,
        _ rendererToPaint: WebCore.RenderElement,
        _ selfPaintOffset: WebCore.LayoutPoint,
        _ transformedPaintingInfo: WebCore.RenderLayer.LayerPaintingInfo,
        _ adjustedPaintFlags: WebCore.RenderLayer.PaintLayerFlags,
        _ paintBehavior: WebCore.RenderLayer.PaintBehaviors,
        _ subtreePaintRoot: WebCore.RenderObject?,
        _ stateSavedByCaller: WebCore.StateSavedByCaller
    ) {
        runSVGNonLayerClippingAndMasking(
            context,
            rendererToPaint,
            selfPaintOffset,
            WebCore.LayoutPoint(),
            WebCore.toLayoutSize(selfPaintOffset),
            transformedPaintingInfo,
            adjustedPaintFlags,
            paintBehavior,
            subtreePaintRoot,
            self,
            stateSavedByCaller,
            0,
            0,
            WebCore.LayoutSize(),
            WebCore.LayerFragments(),
            WebCore.LayoutPoint(),
            false,
            false
        ) {
            paintNonLayerRendererInTransformScopeForSVG(
                context: context,
                rendererToPaint,
                selfPaintOffset,
                transformedPaintingInfo,
                adjustedPaintFlags,
                paintBehavior,
                subtreePaintRoot,
                stateSavedByCaller,
                false
            )
        }
    }

    func paintNonLayerChildWithClippingAndMaskingForSVG(
        _ context: WebCore.LentGraphicsContext,
        _ child: WebCore.RenderElement,
        _ paintOffset: WebCore.LayoutPoint,
        _ adjustedPaintOffset: WebCore.LayoutPoint,
        _ paintingInfo: WebCore.RenderLayer.LayerPaintingInfo,
        _ paintFlags: WebCore.RenderLayer.PaintLayerFlags,
        _ paintBehavior: WebCore.RenderLayer.PaintBehaviors,
        _ subtreePaintRoot: WebCore.RenderObject?
    ) {
        runSVGNonLayerClippingAndMasking(
            context,
            child,
            paintOffset,
            adjustedPaintOffset,
            WebCore.toLayoutSize(paintOffset),
            paintingInfo,
            paintFlags,
            paintBehavior,
            subtreePaintRoot,
            self,
            .No,
            1,
            0,
            WebCore.LayoutSize(),
            WebCore.LayerFragments(),
            WebCore.LayoutPoint(),
            false,
            false
        ) {
            paintNonLayerChildInTransformScopeForSVG(
                context: context,
                child,
                paintOffset,
                adjustedPaintOffset,
                paintingInfo,
                paintFlags,
                paintBehavior,
                subtreePaintRoot
            )
        }
    }

    func paintNonLayerChildInDOMOrderWithClippingAndMaskingForSVG(
        _ context: WebCore.LentGraphicsContext,
        _ child: WebCore.RenderElement,
        _ itemIndex: UInt32,
        _ offsetFromRoot: WebCore.LayoutSize?,
        _ accumulatedAncestorOffset: WebCore.LayoutSize,
        _ layerFragments: WebCore.LayerFragments,
        _ localPaintingInfo: WebCore.RenderLayer.LayerPaintingInfo,
        _ localPaintFlags: WebCore.RenderLayer.PaintLayerFlags,
        _ paintBehavior: WebCore.RenderLayer.PaintBehaviors,
        _ subtreePaintRootForRenderer: WebCore.RenderObject?,
        _ containerBaseOffset: WebCore.LayoutPoint,
        _ isSVGRoot: Bool,
        _ sharedClipApplied: Bool
    ) {
        runSVGNonLayerClippingAndMasking(
            context,
            child,
            WebCore.LayoutPoint(),
            WebCore.LayoutPoint(),
            offsetFromRoot,
            localPaintingInfo,
            localPaintFlags,
            paintBehavior,
            subtreePaintRootForRenderer,
            self,
            .No,
            2,
            itemIndex,
            accumulatedAncestorOffset,
            layerFragments,
            containerBaseOffset,
            isSVGRoot,
            sharedClipApplied
        ) {
            paintNonLayerChildInDOMOrderForSVG(
                context: context,
                child,
                itemIndex,
                accumulatedAncestorOffset,
                layerFragments,
                localPaintingInfo,
                localPaintFlags,
                paintBehavior,
                subtreePaintRootForRenderer,
                containerBaseOffset,
                isSVGRoot,
                sharedClipApplied
            )
        }
    }

    /// Paints a non-layered SVG child inside an active clip-path, mask, and transparency scope.
    @cxx
    @implementation
    public static func finishSVGNonLayerPaintInClipPathScope(
        _ context: WebCore.LentGraphicsContext,
        _ svgChild: WebCore.RenderLayerModelObject,
        _ selfPaintOffset: WebCore.LayoutPoint,
        _ adjustedPaintOffset: WebCore.LayoutPoint,
        _ offsetFromRoot: WebCore.LayoutSize,
        _ paintingInfo: WebCore.RenderLayer.LayerPaintingInfo,
        _ paintFlags: WebCore.RenderLayer.PaintLayerFlags,
        _ paintBehavior: WebCore.RenderLayer.PaintBehaviors,
        _ subtreePaintRoot: WebCore.RenderObject?,
        _ hostLayer: WebCore.RenderLayer,
        _ stateSavedByCaller: WebCore.StateSavedByCaller,
        _ needsMaskClipping: Bool,
        _ callKind: UInt8,
        _ itemIndex: UInt32,
        _ accumulatedAncestorOffset: WebCore.LayoutSize,
        _ layerFragmentsView: WebCore.LayerFragmentsView,
        _ containerBaseOffset: WebCore.LayoutPoint,
        _ isSVGRoot: Bool,
        _ sharedClipApplied: Bool
    ) {
        let fragments = layerFragmentsView.pointee
        finishSVGNonLayerMaskingAndBody(
            context,
            svgChild,
            offsetFromRoot,
            paintingInfo,
            paintBehavior,
            subtreePaintRoot,
            hostLayer,
            needsMaskClipping
        ) { beganMaskLayer in
            dispatchSVGNonLayerBody(
                context,
                svgChild,
                selfPaintOffset,
                adjustedPaintOffset,
                paintingInfo,
                paintFlags,
                paintBehavior,
                subtreePaintRoot,
                hostLayer,
                stateSavedByCaller,
                beganMaskLayer,
                callKind,
                itemIndex,
                accumulatedAncestorOffset,
                fragments,
                containerBaseOffset,
                isSVGRoot,
                sharedClipApplied
            )
        }
    }

    // Recursively collect children, splitting non-layered containers that have
    // layered descendants to ensure proper DOM-order interleaving. Returns true
    // if any layered child was found in this subtree.
    fileprivate func appendChildrenInDOMOrderForSVG(
        _ parent: WebCore.RenderElement,
        _ ancestorOffset: WebCore.LayoutSize,
        _ anyNonZeroZIndex: inout Bool,
        _ allChildren: inout [SVGPaintOrderEntry]
    ) -> Bool {
        var hasIndependentlyPaintedDescendant = false
        var next = parent.firstChild()
        while let object = next {
            next = object.nextSibling()
            guard let child = object.asRenderElement() else {
                continue
            }

            // Never directly paint children of <defs>, <linearGradient>, etc.
            if child.isRenderSVGHiddenContainer() {
                continue
            }

            if child.hasSelfPaintingLayer() {
                guard let modelObject = child.asRenderLayerModelObject(), let childLayer = modelObject.layer() else {
                    preconditionFailure()
                }
                let zIndex = childLayer.zIndex()
                if zIndex != 0 {
                    anyNonZeroZIndex = true
                }
                allChildren.append(
                    SVGPaintOrderEntry(
                        kind: .layered,
                        renderer: child,
                        layer: childLayer,
                        zIndex: zIndex,
                        accumulatedAncestorOffset: WebCore.LayoutSize()
                    )
                )
                hasIndependentlyPaintedDescendant = true
                continue
            }

            // Transformed non-layer children are painted atomically by the consumer:
            // its transform is applied and children are painted recursively.
            if child.isTransformed() {
                allChildren.append(SVGPaintOrderEntry(atomic: child, ancestorOffset))
                hasIndependentlyPaintedDescendant = true
                continue
            }

            // Paint a non-layer child that clips its subtree together with that subtree as one unit, so the
            // clip covers all of it. Splitting it apart would move its descendants into the parent's
            // z-order list and paint them outside the clip.
            if WebCore.RenderLayer.clipsSubtreeForSVG(child) {
                allChildren.append(SVGPaintOrderEntry(atomic: child, ancestorOffset))
                hasIndependentlyPaintedDescendant = true
                continue
            }

            // Leaf nodes (no children) are always painted atomically.
            if child.firstChild() == nil {
                allChildren.append(SVGPaintOrderEntry(atomic: child, ancestorOffset))
                continue
            }

            // Compute the offset that this child contributes to its descendants.
            var childOffset = ancestorOffset
            if let svgModel = (child as WebCore.RenderObject).asRenderSVGModelObject() {
                childOffset = childOffset + WebCore.toLayoutSize(svgModel.currentSVGLayoutLocation())
            }

            // We don't yet know whether this non-layered container has any independently painted
            // descendants (layered or transformed non-layer children), so recurse speculatively and
            // decide what to keep based on the result.
            //
            // No independently painted descendants: the subtree paints atomically as part of the
            // container's own normal paint walk, so the speculative entries are discarded and the
            // container gets a single entry. Otherwise their entries are kept (so they sort into the
            // overall z-order) and the container gets an outline-only entry: the consumer paints only
            // its own outline and skips child recursion, since each independently painted descendant
            // is painted from the sorted list.
            let startIndex = allChildren.count
            let subtreeHasIndependentlyPaintedDescendant = appendChildrenInDOMOrderForSVG(
                child,
                childOffset,
                &anyNonZeroZIndex,
                &allChildren
            )
            if subtreeHasIndependentlyPaintedDescendant {
                assert(!WebCore.RenderLayer.clipsSubtreeForSVG(child))
                allChildren.append(
                    SVGPaintOrderEntry(
                        kind: .outlineOnly,
                        renderer: child,
                        layer: nil,
                        zIndex: 0,
                        accumulatedAncestorOffset: ancestorOffset
                    )
                )
                hasIndependentlyPaintedDescendant = true
            } else {
                allChildren.removeSubrange(startIndex...)
                allChildren.append(SVGPaintOrderEntry(atomic: child, ancestorOffset))
            }
        }
        return hasIndependentlyPaintedDescendant
    }
}

private func ensureRebuiltSVGItems(_ layer: WebCore.RenderLayer) -> [SVGPaintOrderItem] {
    let owner = layer.ownerHandleValue
    precondition(owner != 0 && layer.isOwnedForSwift())
    if renderLayerSVGDataCount.load(ordering: .relaxed) != 0,
        let existing: [SVGPaintOrderItem] = renderLayerSVGDataTable.withLock({ table in
            guard let svgData = table[owner], !svgData.childrenInDOMOrderDirty else {
                return nil
            }
            return svgData.childrenInDOMOrder
        })
    {
        return existing
    }

    let rebuilt = rebuildSVGChildrenInDOMOrder(for: layer)
    renderLayerSVGDataTable.withLock { table in
        var svgData = table[owner] ?? RenderLayerSVGData()
        svgData.childrenInDOMOrder = rebuilt
        svgData.childrenInDOMOrderDirty = false
        table[owner] = svgData
        renderLayerSVGDataCount.store(table.count, ordering: .relaxed)
    }
    return rebuilt
}

extension WebCore.RenderLayer {
    /// Marks the cached DOM-order SVG child list as needing to be rebuilt.
    @cxx
    @implementation
    public func dirtyChildrenInDOMOrderForSVG() {
        assert(isSVGLayer())
        let owner = ownerHandleValue
        guard owner != 0, isOwnedForSwift() else {
            return
        }
        clearSVGChildRenderers()
        if renderLayerSVGDataCount.load(ordering: .relaxed) != 0 {
            renderLayerSVGDataTable.withLock { table in
                if table[owner] != nil {
                    table[owner]?.dirtyChildrenInDOMOrder()
                }
            }
        }

        // Segment ranges index into this flat list, so a rebuild invalidates them. Schedule a configuration
        // update so the segments are recomputed off the fresh list.
        if isComposited(), let backing = self.backing(), backing.hasSVGPaintOrderSegments() {
            setNeedsCompositingConfigurationUpdate()
        }
    }

    func updateAncestorDependentStateForSVG() {
        assert(isSVGLayer())
        assert(renderer().document().settings().layerBasedSVGEngineEnabled())
        let owner = ownerHandleValue
        guard owner != 0, isOwnedForSwift() else {
            return
        }
        var foundContainer: WebCore.RenderElement? = nil
        var ancestor = parentRendererOfRenderObject(renderer())
        while let current = ancestor {
            if current.isRenderSVGHiddenContainer() {
                foundContainer = current
                break
            }
            ancestor = parentRendererOfRenderObject(current)
        }
        setEnclosingSVGContainerRenderer(foundContainer)
        if renderer().isRenderSVGRoot() {
            updateEstablishesBlendingIsolationGroupInTree()
        }
    }

    func enclosingHiddenOrResourceContainerRendererForSVG() -> WebCore.RenderObject? {
        enclosingSVGContainerRenderer()
    }

    func updateContainerTransformForRepaintRectsForSVG() {
        assert(isSVGLayer())
        let owner = ownerHandleValue
        guard owner != 0, isOwnedForSwift() else {
            return
        }
        // Hidden containers never paint, so their transform needs no repaint.
        let transform = WebCore.computeSVGContainerTransformForRepaint(renderer()).value.map(SVGTransformValues.init)
        renderLayerSVGDataTable.withLock { table in
            var svgData = table[owner] ?? RenderLayerSVGData()
            svgData.containerTransformForRepaintRects = transform
            table[owner] = svgData
            renderLayerSVGDataCount.store(table.count, ordering: .relaxed)
        }
    }

    func hasMatchingContainerTransformForRepaintRectsForSVGImpl() -> Bool {
        assert(isSVGLayer())
        let currentTransform = WebCore.computeSVGContainerTransformForRepaint(renderer()).value.map(SVGTransformValues.init)
        let owner = ownerHandleValue
        guard renderLayerSVGDataCount.load(ordering: .relaxed) != 0, owner != 0, isOwnedForSwift(),
            let svgData = renderLayerSVGDataTable.withLock({ $0[owner] })
        else {
            return currentTransform == nil
        }
        return svgData.containerTransformForRepaintRects == currentTransform
    }

    /// Schedules a full repaint when an SVG container's transform has changed since last recorded.
    @cxx
    @implementation
    public func setNeedsFullRepaintIfSVGContainerTransformChanged(_ repaintContainer: WebCore.RenderLayerModelObject?) {
        guard isSVGLayer() else {
            return
        }
        if let repaintContainer, WebCore.RenderObject.isSameRenderer(repaintContainer, renderer()) {
            return
        }
        let owner = ownerHandleValue
        guard renderLayerSVGDataCount.load(ordering: .relaxed) != 0, owner != 0, isOwnedForSwift(),
            let storedTransform = renderLayerSVGDataTable.withLock({ $0[owner]?.containerTransformForRepaintRects })
        else {
            return
        }
        if storedTransform != WebCore.computeSVGContainerTransformForRepaint(renderer()).value.map(SVGTransformValues.init) {
            markRepaintStatusNeedsFullRepaintWithoutPositionUpdate()
        }
    }

    /// The number of children in the rebuilt DOM-order SVG paint list.
    @cxx
    @implementation
    public func childrenInDOMOrderCountForSVG() -> UInt32 {
        assert(isSVGLayer())
        return UInt32(clamping: ensureRebuiltSVGItems(self).count)
    }

    func childLayerInDOMOrderForSVG(_ index: UInt32) -> WebCore.RenderLayer? {
        assert(isSVGLayer())
        let items = ensureRebuiltSVGItems(self)
        let itemIndex = Int(index)
        guard itemIndex >= 0 && itemIndex < items.count else {
            return nil
        }
        let expectedOwner = items[itemIndex].expectedLayerOwner
        guard expectedOwner != 0,
            let renderer = svgChildRendererAt(itemIndex),
            let modelObject = renderer.asRenderLayerModelObject(),
            let childLayer = modelObject.layer(),
            childLayer.ownerHandleValue == expectedOwner
        else {
            return nil
        }
        return childLayer
    }

    func childRendererInDOMOrderForSVG(_ index: UInt32) -> WebCore.RenderElement? {
        assert(isSVGLayer())
        let items = ensureRebuiltSVGItems(self)
        let itemIndex = Int(index)
        guard itemIndex >= 0 && itemIndex < items.count else {
            return nil
        }
        return svgChildRendererAt(itemIndex)
    }

    func childPhasesToPaintInDOMOrderForSVG(_ index: UInt32) -> WebCore.RenderLayerModelObject.PaintPhases {
        assert(isSVGLayer())
        let items = ensureRebuiltSVGItems(self)
        let itemIndex = Int(index)
        guard itemIndex >= 0 && itemIndex < items.count else {
            return WebCore.RenderLayerModelObject.PaintPhases.fromRaw(0)
        }
        return WebCore.RenderLayerModelObject.PaintPhases.fromRaw(items[itemIndex].phasesRaw)
    }

    func childAccumulatedAncestorOffsetInDOMOrderForSVG(_ index: UInt32) -> WebCore.LayoutSize {
        assert(isSVGLayer())
        let items = ensureRebuiltSVGItems(self)
        let itemIndex = Int(index)
        guard itemIndex >= 0 && itemIndex < items.count else {
            return WebCore.LayoutSize()
        }
        return items[itemIndex].accumulatedAncestorOffset
    }
}
