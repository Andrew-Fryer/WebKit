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

// Copyright (C) 2012 Adobe Systems Incorporated. All rights reserved.
// Copyright (C) 2013-2023 Apple Inc. All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
//
// 1. Redistributions of source code must retain the above
//    copyright notice, this list of conditions and the following
//    disclaimer.
// 2. Redistributions in binary form must reproduce the above
//    copyright notice, this list of conditions and the following
//    disclaimer in the documentation and/or other materials
//    provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDER "AS IS" AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY,
// OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
// PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
// THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR
// TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF
// THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
// SUCH DAMAGE.

private import Synchronization
internal import WebCore_Private

private func filterFloatRect(_ rect: WebCore.LayoutRect) -> WebCore.FloatRect {
    WebCore.FloatRect(rect.x().toFloat(), rect.y().toFloat(), rect.width().toFloat(), rect.height().toFloat())
}

private func isSameFilterFloatSize(_ a: WebCore.FloatSize, _ b: WebCore.FloatSize) -> Bool {
    a.width() == b.width() && a.height() == b.height()
}

private func isSameFilterFloatRect(_ a: WebCore.FloatRect, _ b: WebCore.FloatRect) -> Bool {
    a.x() == b.x() && a.y() == b.y() && a.width() == b.width() && a.height() == b.height()
}

private struct FilterPaintSetup {
    var hasActiveSwitcher = false
    var paintScopeGeneration: UInt32 = 0
    var repaintRect = WebCore.LayoutRect()
    var hasSourceImage = false
    var hasFilterThatMovesPixels = false
    var restrictSecurityOrigin = false
    var usesSVGUserSpace = false
}

// Per-layer software filter scalar state; filter renderer and element references live on RenderLayer.
private struct RenderLayerFilters: Sendable {
    private var dirtySourceX: Int32 = 0
    private var dirtySourceY: Int32 = 0
    private var dirtySourceWidth: Int32 = 0
    private var dirtySourceHeight: Int32 = 0
    private var repaintX: Int32 = 0
    private var repaintY: Int32 = 0
    private var repaintWidth: Int32 = 0
    private var repaintHeight: Int32 = 0
    private var lastUnclampedScaleWidth: Float = 1
    private var lastUnclampedScaleHeight: Float = 1
    private var preferredFilterRenderingModesRaw: UInt8 = WebCore.FilterRenderingMode.Software.rawValue
    fileprivate var switcherHasSourceImage: Bool? = nil
    // True while a RenderLayer::FilterPaintScope paints into the context beginFilterEffect() returned.
    var hasPaintScope = false
    var paintScopeGeneration: UInt32 = 0

    var dirtySourceRect: WebCore.LayoutRect {
        get {
            WebCore.LayoutRect(
                WebCore.LayoutUnit.fromRawValue(dirtySourceX),
                WebCore.LayoutUnit.fromRawValue(dirtySourceY),
                WebCore.LayoutUnit.fromRawValue(dirtySourceWidth),
                WebCore.LayoutUnit.fromRawValue(dirtySourceHeight)
            )
        }
        set {
            dirtySourceX = newValue.x().rawValue()
            dirtySourceY = newValue.y().rawValue()
            dirtySourceWidth = newValue.width().rawValue()
            dirtySourceHeight = newValue.height().rawValue()
        }
    }

    // Per render
    var repaintRect: WebCore.LayoutRect {
        get {
            WebCore.LayoutRect(
                WebCore.LayoutUnit.fromRawValue(repaintX),
                WebCore.LayoutUnit.fromRawValue(repaintY),
                WebCore.LayoutUnit.fromRawValue(repaintWidth),
                WebCore.LayoutUnit.fromRawValue(repaintHeight)
            )
        }
        set {
            repaintX = newValue.x().rawValue()
            repaintY = newValue.y().rawValue()
            repaintWidth = newValue.width().rawValue()
            repaintHeight = newValue.height().rawValue()
        }
    }

    private var lastUnclampedFilterScale: WebCore.FloatSize {
        get {
            WebCore.FloatSize(lastUnclampedScaleWidth, lastUnclampedScaleHeight)
        }
        set {
            lastUnclampedScaleWidth = newValue.width()
            lastUnclampedScaleHeight = newValue.height()
        }
    }

    func hasSourceImage() -> Bool {
        switcherHasSourceImage ?? false
    }

    mutating func expandDirtySourceRect(_ rect: WebCore.LayoutRect) {
        var current = dirtySourceRect
        current.unite(rect)
        dirtySourceRect = current
    }

    mutating func resetDirtySourceRect() {
        dirtySourceRect = WebCore.LayoutRect()
    }

    static func calculateOutsets(_ layer: WebCore.RenderLayer, _ targetBoundingBox: WebCore.FloatRect) -> WebCore.IntOutsets {
        let renderer = layer.renderer()
        if !renderer[.Style].filterHasFilterThatMovesPixels() {
            return WebCore.IntOutsets()
        }
        return layer.calculateStyleFilterOutsets(targetBoundingBox)
    }

    fileprivate mutating func beginFilterEffect(
        for layer: WebCore.RenderLayer,
        context: WebCore.LentGraphicsContext,
        preferredModesRaw: UInt8,
        contextScale: WebCore.FloatSize,
        paintBehaviorRaw: UInt32,
        filterBoxRect: WebCore.LayoutRect,
        dirtyRect: WebCore.LayoutRect,
        layerRepaintRect: WebCore.LayoutRect
    ) -> FilterPaintSetup {
        let renderer = layer.renderer()
        let outsets = Self.calculateOutsets(layer, filterFloatRect(filterBoxRect))

        var dirtyFilterRegion = dirtyRect
        var filterRegion = dirtyRect

        // LBSE seeds the filter region with objectBoundingBox, expandFilterRegionForSVGReferences()
        // grows it to cover <filter> reference regions. The caller passes the nominal SVG position
        // as the offset, so the buffer shares the SVG coordinate space and needs no shift compensation.
        let usesSVGUserSpace = renderer.isSVGLayerAwareRenderer() && !renderer.isRenderSVGRoot()
        if usesSVGUserSpace {
            let boundingBox = renderer.objectBoundingBox()
            filterRegion = WebCore.enclosingLayoutRect(boundingBox)
            dirtyFilterRegion = filterRegion
        } else {
            if !outsets.isZero() {
                // FIXME: This flipping was added for drop-shadow, but it's not obvious that it's correct.
                dirtyFilterRegion.expand(WebCore.toLayoutBoxExtent(outsets.xyFlippedCopy()))
            }

            dirtyFilterRegion = WebCore.intersection(filterBoxRect, dirtyFilterRegion)
            // Nothing to filter when the target doesn't overlap the dirty rect.
            if dirtyFilterRegion.isEmpty() {
                return FilterPaintSetup()
            }
            filterRegion = dirtyFilterRegion

            if !outsets.isZero() {
                filterRegion.expand(WebCore.toLayoutBoxExtent(outsets))
            }
        }

        if filterRegion.isEmpty() && !usesSVGUserSpace {
            return FilterPaintSetup()
        }

        // The reference box must stay in the original SVG coordinate system (objectBoundingBox,
        // as legacy does) with no shift, otherwise filter region resolution is wrong.
        var referenceBox = filterBoxRect
        if usesSVGUserSpace {
            referenceBox = WebCore.enclosingLayoutRect(renderer.objectBoundingBox())
        }

        let deviceScaleFactor = layer.page().deviceScaleFactor()
        var filterScale = WebCore.FloatSize(deviceScaleFactor, deviceScaleFactor)
        if usesSVGUserSpace {
            let svgScale = layer.computeAccumulatedSVGAncestorTransformScale()
            filterScale = filterScale.scaled(svgScale.width(), svgScale.height()).expandedTo(contextScale)
        }

        let referenceBoxFloat = filterFloatRect(referenceBox)
        let filterRegionFloat = filterFloatRect(filterRegion)

        let existingFilter = layer.styleFilterRenderer()
        var hasUpdatedBackingStore = false
        let needsRebuild: Bool
        if let existingFilter {
            needsRebuild =
                !isSameFilterFloatRect(existingFilter.referenceBox(), referenceBoxFloat)
                || !isSameFilterFloatSize(existingFilter.filterScale(), filterScale)
                || preferredFilterRenderingModesRaw != preferredModesRaw
        } else {
            needsRebuild = true
        }

        let currentFilter: WebCore.CSSFilterRenderer?
        if needsRebuild {
            // FIXME: This rebuilds the entire effects chain even if the filter style didn't change.
            var renderingOptionsRaw: UInt8 = 0
            if renderer.settings().showDebugBorders() {
                renderingOptionsRaw |= WebCore.FilterRenderingOption.ShowDebugOverlay.rawValue
            }
            if (paintBehaviorRaw & WebCore.PaintBehavior.FastAndLowQualityFilters.rawValue) != 0 {
                renderingOptionsRaw |= WebCore.FilterRenderingOption.FastAndLowQuality.rawValue
            }
            if usesSVGUserSpace {
                renderingOptionsRaw |= WebCore.FilterRenderingOption.ApplyToSVGRenderer.rawValue
            }
            currentFilter = layer.updateStyleFilterRenderer(
                context,
                referenceBoxFloat,
                filterRegionFloat,
                filterScale,
                preferredModesRaw,
                renderingOptionsRaw
            )
            lastUnclampedFilterScale = filterScale
            hasUpdatedBackingStore = true
        } else {
            if !usesSVGUserSpace, let existingFilter,
                !isSameFilterFloatRect(filterRegionFloat, existingFilter.filterRegion())
            {
                existingFilter.setFilterRegion(filterRegionFloat)
                hasUpdatedBackingStore = true
            }
            currentFilter = existingFilter
        }

        // Read back the region expandFilterRegionForSVGReferences() produced - it may have
        // grown to cover SVG reference regions and clamped the scale.
        if usesSVGUserSpace, let currentFilter {
            filterRegion = WebCore.enclosingLayoutRect(currentFilter.filterRegion())
            dirtyFilterRegion = filterRegion
        }

        preferredFilterRenderingModesRaw = preferredModesRaw

        guard let currentFilter, !filterRegion.isEmpty() else {
            return FilterPaintSetup()
        }

        // Like the legacy engine, paint the whole SVG source graphic, so the result does not depend on the dirty rect.
        if usesSVGUserSpace {
            repaintRect = filterRegion
        } else if !currentFilter.hasFilterThatMovesPixels() {
            repaintRect = dirtyRect
        } else if hasUpdatedBackingStore || !hasSourceImage() {
            repaintRect = filterRegion
        } else {
            var updatedRepaint = dirtyRect
            updatedRepaint.unite(layerRepaintRect)
            updatedRepaint.intersect(filterRegion)
            repaintRect = updatedRepaint
        }

        resetDirtySourceRect()

        if switcherHasSourceImage == nil || hasUpdatedBackingStore {
            let sourceImageRect: WebCore.FloatRect
            if usesSVGUserSpace {
                // If the region was clamped to MaxClampedArea, source from the bounding box to
                // avoid a huge mostly-transparent buffer. Otherwise source the full region.
                let filterRegionOversized =
                    !referenceBox.isEmpty() && !isSameFilterFloatSize(currentFilter.filterScale(), lastUnclampedFilterScale)
                sourceImageRect = filterRegionOversized ? filterFloatRect(referenceBox) : filterFloatRect(dirtyFilterRegion)
            } else {
                sourceImageRect = filterFloatRect(dirtyFilterRegion)
            }

            // SVG spec: color-interpolation-filters defaults to linearRGB, so SVG filter
            // operations should happen in linear color space. Match legacy SVG filter behavior.
            switcherHasSourceImage =
                layer.ensureFilterContextSwitcher(
                    context,
                    sourceImageRect,
                    usesSVGUserSpace
                )
                .value
        }

        guard let hasSourceImage = switcherHasSourceImage else {
            return FilterPaintSetup()
        }

        hasPaintScope = true
        paintScopeGeneration &+= 1
        if paintScopeGeneration == 0 {
            paintScopeGeneration = 1
        }

        var setup = FilterPaintSetup()
        setup.hasActiveSwitcher = true
        setup.paintScopeGeneration = paintScopeGeneration
        setup.repaintRect = repaintRect
        setup.hasSourceImage = hasSourceImage
        setup.hasFilterThatMovesPixels = currentFilter.hasFilterThatMovesPixels()
        setup.restrictSecurityOrigin = currentFilter.hasFilterThatShouldBeRestrictedBySecurityOrigin()
        setup.usesSVGUserSpace = usesSVGUserSpace
        return setup
    }
}

private let renderLayerFiltersTable = Synchronization.Mutex<[UInt64: RenderLayerFilters]>([:])
private let renderLayerFiltersCount = Synchronization.Atomic<Int>(0)

@inline(always)
func removeRenderLayerFilterState(for owner: UInt64) {
    guard renderLayerFiltersCount.load(ordering: .relaxed) != 0 else {
        return
    }
    precondition(WTF.isMainThread())
    renderLayerFiltersTable.withLock { table in
        _ = table.removeValue(forKey: owner)
        renderLayerFiltersCount.store(table.count, ordering: .relaxed)
    }
}

extension WebCore.RenderLayer {
    func hasLayerFilters() -> Bool {
        hasLayerFiltersFlag
    }

    func makeLayerFilters() {
        guard !hasLayerFiltersFlag else {
            return
        }
        let owner = ownerHandleValue
        guard owner != 0 else {
            return
        }
        hasLayerFiltersFlag = true
        renderLayerFiltersTable.withLock { table in
            if table[owner] == nil {
                table[owner] = RenderLayerFilters()
            }
            renderLayerFiltersCount.store(table.count, ordering: .relaxed)
        }
    }

    func clearLayerFilters() {
        guard hasLayerFiltersFlag else {
            return
        }
        hasLayerFiltersFlag = false
        let owner = ownerHandleValue
        let inPaintScope: Bool
        if owner != 0 {
            inPaintScope = renderLayerFiltersTable.withLock { table in
                let removed = table.removeValue(forKey: owner)?.hasPaintScope ?? false
                renderLayerFiltersCount.store(table.count, ordering: .relaxed)
                return removed
            }
        } else {
            inPaintScope = false
        }
        resetFilterAttachments(inPaintScope)
    }

    @cxx
    @implementation
    func clearFilters() {
        guard hasLayerFiltersFlag else {
            return
        }
        clearStyleFilterRenderer()
    }

    func hasLayerFilterRenderer() -> Bool {
        guard hasLayerFiltersFlag else {
            return false
        }
        return styleFilterRenderer() != nil
    }

    fileprivate func layerFiltersDirtySourceRect() -> WebCore.LayoutRect {
        guard hasLayerFiltersFlag else {
            return WebCore.LayoutRect()
        }
        let owner = ownerHandleValue
        guard owner != 0,
            let filters = renderLayerFiltersTable.withLock({ $0[owner] })
        else {
            return WebCore.LayoutRect()
        }
        return filters.dirtySourceRect
    }

    func expandLayerFiltersDirtySourceRect(_ rect: WebCore.LayoutRect) {
        guard hasLayerFiltersFlag else {
            return
        }
        let owner = ownerHandleValue
        guard owner != 0,
            var filters = renderLayerFiltersTable.withLock({ $0[owner] })
        else {
            return
        }
        filters.expandDirtySourceRect(rect)
        renderLayerFiltersTable.withLock { table in
            if table[owner] != nil {
                table[owner] = filters
            }
        }
    }

    func updateLayerFiltersReferenceClients() {
        let owner = ownerHandleValue
        guard owner != 0 else {
            return
        }
        hasLayerFiltersFlag = true
        renderLayerFiltersTable.withLock { table in
            if table[owner] == nil {
                table[owner] = RenderLayerFilters()
            }
            renderLayerFiltersCount.store(table.count, ordering: .relaxed)
        }
        updateStyleReferenceFilterClients()
    }

    func removeLayerFiltersReferenceClients() {
        guard hasLayerFiltersFlag else {
            return
        }
        removeStyleReferenceFilterClients()
    }

    fileprivate func beginLayerFilterEffect(
        context: WebCore.LentGraphicsContext,
        preferredModesRaw: UInt8,
        contextScale: WebCore.FloatSize,
        paintBehaviorRaw: UInt32,
        filterBoxRect: WebCore.LayoutRect,
        dirtyRect: WebCore.LayoutRect,
        layerRepaintRect: WebCore.LayoutRect
    ) -> FilterPaintSetup {
        let owner = ownerHandleValue
        guard owner != 0 else {
            return FilterPaintSetup()
        }
        hasLayerFiltersFlag = true
        var filters = renderLayerFiltersTable.withLock { $0[owner] } ?? RenderLayerFilters()
        precondition(!filters.hasPaintScope, "RenderLayerFilters: re-entered beginFilterEffect while paint scope is active")
        let setup = filters.beginFilterEffect(
            for: self,
            context: context,
            preferredModesRaw: preferredModesRaw,
            contextScale: contextScale,
            paintBehaviorRaw: paintBehaviorRaw,
            filterBoxRect: filterBoxRect,
            dirtyRect: dirtyRect,
            layerRepaintRect: layerRepaintRect
        )
        if hasLayerFiltersFlag {
            renderLayerFiltersTable.withLock { table in
                table[owner] = filters
                renderLayerFiltersCount.store(table.count, ordering: .relaxed)
            }
        }
        return setup
    }

    fileprivate func hasMatchingLayerFilterPaintScope(_ generation: UInt32) -> Bool {
        guard hasLayerFiltersFlag else {
            return false
        }
        let owner = ownerHandleValue
        guard owner != 0,
            let filters = renderLayerFiltersTable.withLock({ $0[owner] })
        else {
            return false
        }
        return filters.hasPaintScope && filters.paintScopeGeneration == generation
    }

    fileprivate func endLayerFilterPaintScope(_ generation: UInt32) {
        guard hasLayerFiltersFlag else {
            return
        }
        let owner = ownerHandleValue
        guard owner != 0 else {
            return
        }
        renderLayerFiltersTable.withLock { table in
            if table[owner]?.paintScopeGeneration == generation {
                table[owner]?.hasPaintScope = false
            }
        }
    }
}

func calculateRenderLayerFiltersOutsets(_ layer: WebCore.RenderLayer) -> WebCore.IntOutsets {
    let localBounds = layer.localBoundingBox(WebCore.RenderLayer.CalculateLayerBoundsFlags())
    return RenderLayerFilters.calculateOutsets(layer, filterFloatRect(localBounds))
}

func paintLayerContentsWithActiveFilterScope(
    _ layer: WebCore.RenderLayer,
    _ destinationContext: WebCore.LentGraphicsContext,
    _ paintingInfo: WebCore.RenderLayer.LayerPaintingInfo,
    _ localPaintFlags: WebCore.RenderLayer.PaintLayerFlags,
    _ svgPaintOrderItemRange: WebCore.RenderLayer.OptionalPaintOrderItemRange,
    _ layerFragments: inout WebCore.LayerFragments,
    _ paintBehavior: WebCore.RenderLayer.PaintBehaviors,
    _ offsetFromRoot: WebCore.LayoutSize,
    _ columnAwareOffsetFromRoot: WebCore.LayoutSize,
    _ svgFilterOffset: WebCore.LayoutSize,
    _ svgFilterCompensation: WebCore.LayoutSize,
    _ backgroundRect: WebCore.ClipRect,
    _ shouldPaintContent: Bool,
    _ subtreePaintRootForRenderer: WebCore.RenderObject?
) -> Bool? {
    precondition(WTF.isMainThread())
    layer.makeLayerFilters()

    var filterRepaintRect = layer.layerFiltersDirtySourceRect()
    filterRepaintRect.move(svgFilterOffset)

    var boundsFlags = WebCore.RenderLayer.CalculateLayerBoundsFlags(WebCore.RenderLayer.PreserveAncestorFlags)
    boundsFlags.add(WebCore.RenderLayer.CalculateLayerBoundsFlags(WebCore.RenderLayer.IncludeDescendantTransforms))
    let rootRelativeBounds = layer.calculateLayerBounds(paintingInfo.rootLayer(), svgFilterOffset, boundsFlags)

    var preferredModesRaw: UInt8 = 0
    let contextScale = layer.filterContextScaleAndPreferredModes(destinationContext, &preferredModesRaw)
    let setup = layer.beginLayerFilterEffect(
        context: destinationContext,
        preferredModesRaw: preferredModesRaw,
        contextScale: contextScale,
        paintBehaviorRaw: paintingInfo.paintBehavior.toRaw(),
        filterBoxRect: WebCore.LayoutRect(WebCore.enclosingIntRect(filterFloatRect(rootRelativeBounds))),
        dirtyRect: WebCore.LayoutRect(WebCore.enclosingIntRect(filterFloatRect(paintingInfo.paintDirtyRect))),
        layerRepaintRect: WebCore.LayoutRect(WebCore.enclosingIntRect(filterFloatRect(filterRepaintRect)))
    )
    if !setup.hasActiveSwitcher {
        return nil
    }

    defer {
        if setup.paintScopeGeneration != 0 {
            layer.endLayerFilterPaintScope(setup.paintScopeGeneration)
        }
    }

    var localPaintingInfo = paintingInfo
    localPaintingInfo.paintDirtyRect = setup.repaintRect
    var adjustedLocalPaintFlags = localPaintFlags
    if setup.hasFilterThatMovesPixels {
        layer.suppressAncestorClippingInsideFilterFlag = true
        adjustedLocalPaintFlags.add(WebCore.RenderLayer.PaintLayerFlags(.TemporaryClipRects))
    }
    localPaintingInfo.requireSecurityOriginAccessForWidgets = setup.restrictSecurityOrigin

    var adjustedPaintBehavior = paintBehavior
    adjustedPaintBehavior.add(WebCore.RenderLayer.PaintBehaviors(.DontShowVisitedLinks))

    let paintOutcome =
        layer.beginAndPaintFilterSwitcher(
            destinationContext,
            setup.repaintRect,
            backgroundRect,
            paintingInfo,
            localPaintingInfo,
            adjustedLocalPaintFlags,
            svgPaintOrderItemRange,
            &layerFragments,
            adjustedPaintBehavior,
            offsetFromRoot,
            columnAwareOffsetFromRoot,
            svgFilterOffset,
            shouldPaintContent,
            subtreePaintRootForRenderer
        )
        .value
    layer.suppressAncestorClippingInsideFilterFlag = false
    guard let paintedContent = paintOutcome else {
        return nil
    }

    var filterCompensationSaver = RenderLayerGraphicsContextStateSaver()
    if !svgFilterCompensation.isZero() {
        filterCompensationSaver.save(destinationContext)
        destinationContext.translate(
            WebCore.FloatSize(svgFilterCompensation.width().toFloat(), svgFilterCompensation.height().toFloat())
        )
    }

    var stateSaver = RenderLayerGraphicsContextStateSaver()
    if setup.hasSourceImage {
        var regionContextStateSaver = RenderLayerRegionContextStateSaver(paintingInfo.regionContext())
        layer.clipToRect(
            destinationContext,
            &stateSaver,
            &regionContextStateSaver,
            paintingInfo,
            adjustedPaintBehavior,
            backgroundRect,
            WebCore.DoNotIncludeSelfForBorderRadius
        )
        regionContextStateSaver.end()
    }

    let hasMatchingScope = layer.hasMatchingLayerFilterPaintScope(setup.paintScopeGeneration)
    let useLinearSRGB = hasMatchingScope && setup.usesSVGUserSpace
    layer.endFilterSwitcherDraw(destinationContext, useLinearSRGB, hasMatchingScope)
    stateSaver.end(destinationContext)
    filterCompensationSaver.end(destinationContext)

    return paintedContent
}
