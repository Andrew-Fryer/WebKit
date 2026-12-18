// Copyright (C) 1999 Lars Knoll (knoll@kde.org)
// Copyright (C) 2004, 2005, 2006, 2007, 2008, 2009 Apple Inc. All rights reserved.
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

extension WebCore.RenderView {
    private func shouldRepaint(_ rect: WebCore.LayoutRect) -> Bool {
        !printing() && !rect.isEmpty()
    }

    private func shouldUsePrintingLayout() -> Bool {
        if !printing() {
            return false
        }
        return frameShouldUsePrintingLayout()
    }

    @cxx
    @implementation
    public override func computeLogicalHeight(
        _ logicalHeight: WebCore.LayoutUnit,
        _ logicalTop: WebCore.LayoutUnit
    ) -> WebCore.RenderBox.LogicalExtentComputedValues {
        let extent = !shouldUsePrintingLayout() ? WebCore.LayoutUnit(viewLogicalHeight()) : logicalHeight
        return WebCore.RenderBox.LogicalExtentComputedValues(
            extent: extent,
            position: WebCore.LayoutUnit(),
            margins: WebCore.RenderBox.ComputedMarginValues()
        )
    }

    /// Returns the view width along the root inline axis.
    @cxx
    @implementation
    public func viewLogicalWidth() -> Int32 {
        writingMode().isHorizontal() ? viewWidth() : viewHeight()
    }

    @cxx
    @implementation
    public override func updateLogicalWidth() {
        if shouldUsePrintingLayout(), let size = m_pageLogicalSize.value {
            setLogicalWidth(size.width())
        } else {
            setLogicalWidth(WebCore.LayoutUnit(viewLogicalWidth()))
        }
    }

    @cxx
    @implementation
    public override func availableLogicalHeight(
        _ heightType: WebCore.AvailableLogicalHeightType
    ) -> WebCore.LayoutUnit {
        // Make sure block progression pagination for percentages uses the column extent and
        // not the view's extent. See https://bugs.webkit.org/show_bug.cgi?id=135204.
        if let columnHeight = firstMultiColumnSetHeight().value {
            return columnHeight
        }

        let view = frameView()
        #if WTF_PLATFORM_IOS_FAMILY
        // Workaround for <rdar://problem/7166808>.
        if document().isPluginDocument() && view.useFixedLayout() {
            return WebCore.LayoutUnit(view.fixedLayoutSize().height())
        }
        #endif
        if let pageAreaLogicalSize = printedPageAreaLogicalSize().value {
            return pageAreaLogicalSize.height()
        }
        let layoutSize = view.layoutSize()
        return WebCore.LayoutUnit(isHorizontalWritingMode() ? layoutSize.height() : layoutSize.width())
    }

    @cxx
    @implementation
    public override func layout() {
        if !document().paginated() {
            m_pageLogicalSize = .init()
        }

        if shouldUsePrintingLayout() {
            let resolvedPageSize: WebCore.LayoutSize
            if let currentPageSize = m_pageLogicalSize.value {
                resolvedPageSize = currentPageSize
            } else {
                resolvedPageSize = WebCore.LayoutSize(logicalWidth(), WebCore.LayoutUnit())
                m_pageLogicalSize = .init(resolvedPageSize)
            }
            setContentLogicalWidthContributions(resolvedPageSize.width())
        }

        // Use calcWidth/Height to get the new width/height, since this will take the full page zoom factor into account.
        let relayoutChildren =
            !shouldUsePrintingLayout()
            && (borderBoxWidth().rawValue() != WebCore.LayoutUnit(viewWidth()).rawValue()
                || borderBoxHeight().rawValue() != WebCore.LayoutUnit(viewHeight()).rawValue())
        if relayoutChildren {
            setChildNeedsLayout(.OnlyThis)

            var child = firstChild()
            while let current = child {
                if let box = current.asRenderBox() {
                    if box.hasRelativeLogicalHeight()
                        || boxHasPercentOrCalculatedHeight(box)
                        || box.isRenderOrLegacyRenderSVGRoot()
                    {
                        box.setChildNeedsLayout(.OnlyThis)
                    }
                }
                child = current.nextSibling()
            }
        }

        assertNoLayoutState()
        if !needsLayout() {
            return
        }

        let pageLogicalHeight = m_pageLogicalSize.value?.height() ?? WebCore.LayoutUnit()
        let didPageLogicalHeightChange = m_pageLogicalHeightChanged
        m_pageLogicalHeightChanged = false
        renderBlockFlowLayout(pageLogicalHeight, didPageLogicalHeightChange)
    }

    /// Returns the page height when printing or paginated, otherwise the view logical height.
    @cxx
    @implementation
    public func pageOrViewLogicalHeight() -> WebCore.LayoutUnit {
        if shouldUsePrintingLayout(), let size = m_pageLogicalSize.value {
            return size.height()
        }

        if hasMultiColumnFlow() && !self[.Style].hasInlineColumnAxis() {
            let pageLength = frameViewPagination().pageLength
            if pageLength != 0 {
                return WebCore.LayoutUnit(pageLength)
            }
        }

        return WebCore.LayoutUnit(viewLogicalHeight())
    }

    /// Returns the inline-axis client dimension used to size fixed-positioned elements.
    @cxx
    @implementation
    public func clientLogicalWidthForFixedPosition() -> WebCore.LayoutUnit {
        let view = frameView()
        if view.fixedElementsLayoutRelativeToFrame() {
            let dimension = Float(isHorizontalWritingMode() ? view.visibleWidth() : view.visibleHeight())
            return WebCore.LayoutUnit(Double(dimension / frameViewFrameScaleFactorForSwift()))
        }

        #if WTF_PLATFORM_IOS_FAMILY
        if view.useCustomFixedPositionLayoutRect() {
            let rect = view.customFixedPositionLayoutRect()
            return WebCore.LayoutUnit(isHorizontalWritingMode() ? rect.width() : rect.height())
        }
        #endif

        if settings().visualViewportEnabled() {
            let rect = view.layoutViewportRect()
            return isHorizontalWritingMode() ? rect.width() : rect.height()
        }

        return paddingBoxLogicalWidth()
    }

    /// Returns the block-axis client dimension used to size fixed-positioned elements.
    @cxx
    @implementation
    public func clientLogicalHeightForFixedPosition() -> WebCore.LayoutUnit {
        let view = frameView()
        if view.fixedElementsLayoutRelativeToFrame() {
            let dimension = Float(isHorizontalWritingMode() ? view.visibleHeight() : view.visibleWidth())
            return WebCore.LayoutUnit(Double(dimension / frameViewFrameScaleFactorForSwift()))
        }

        #if WTF_PLATFORM_IOS_FAMILY
        if view.useCustomFixedPositionLayoutRect() {
            let rect = view.customFixedPositionLayoutRect()
            return WebCore.LayoutUnit(isHorizontalWritingMode() ? rect.height() : rect.width())
        }
        #endif

        if settings().visualViewportEnabled() {
            let rect = view.layoutViewportRect()
            return isHorizontalWritingMode() ? rect.height() : rect.width()
        }

        return paddingBoxLogicalHeight()
    }

    /// Maps local coordinates to an ancestor container through the root view.
    @cxx
    @implementation
    public func mapLocalToContainerBody(
        _ ancestorContainer: WebCore.RenderLayerModelObject?,
        _ transformState: WebCore.TransformStateView,
        _ rawMode: UInt8,
        _ hasWasFixed: Bool,
        _ wasFixedValue: Bool
    ) {
        // If a container was specified, and was not nullptr or the RenderView,
        // then we should have found it by now.
        assert(ancestorContainer == nil || WebCore.RenderObject.isSameRenderer(ancestorContainer, self))
        let isFixed = (rawMode & WebCore.MapCoordinatesMode.IsFixed.rawValue) != 0
        let useTransforms = (rawMode & WebCore.MapCoordinatesMode.UseTransforms.rawValue) != 0
        assert(!hasWasFixed || wasFixedValue == isFixed)

        if isFixed {
            transformState.move(WebCore.toLayoutSize(frameView().scrollPositionRespectingCustomFixedPosition()))
        }

        if ancestorContainer == nil && useTransforms && shouldUseTransformFromContainer(nil) {
            transformState.applyTransform(transformFromContainerForView())
        }
    }

    @inline(__always)
    func transformFromContainerForViewSwift() -> WebCore.TransformationMatrix {
        transformFromContainerForView()
    }

    /// Computes the scroll offset and optional root transform for RenderGeometryMap.
    @cxx
    @implementation
    public func computeViewMappingToContainer(
        _ ancestorToStopAt: WebCore.RenderLayerModelObject?
    ) -> WebCore.RenderView.ViewMappingToContainer {
        // If a container was specified, and was not nullptr or the RenderView,
        // then we should have found it by now.
        assert(ancestorToStopAt == nil || WebCore.RenderObject.isSameRenderer(ancestorToStopAt, self))

        let scrollPosition = frameView().scrollPositionRespectingCustomFixedPosition()
        let scrollOffset = WebCore.toLayoutSize(scrollPosition)

        if ancestorToStopAt == nil && shouldUseTransformFromContainer(nil) {
            return WebCore.RenderView.ViewMappingToContainer(
                scrollOffset: scrollOffset,
                transform: .init(transformFromContainerForView())
            )
        }
        return WebCore.RenderView.ViewMappingToContainer(
            scrollOffset: scrollOffset,
            transform: .init()
        )
    }

    /// Maps an absolute point into RenderView local coordinates.
    @cxx
    @implementation
    public func mapAbsoluteToLocalPointBody(
        _ rawMode: UInt8,
        _ transformState: WebCore.TransformStateView
    ) {
        let useTransforms = (rawMode & WebCore.MapCoordinatesMode.UseTransforms.rawValue) != 0
        let isFixed = (rawMode & WebCore.MapCoordinatesMode.IsFixed.rawValue) != 0

        if useTransforms && shouldUseTransformFromContainer(nil) {
            transformState.applyTransform(transformFromContainerForView())
        }

        if isFixed {
            transformState.move(WebCore.toLayoutSize(frameView().scrollPositionRespectingCustomFixedPosition()))
        }
    }

    @cxx
    @implementation
    public override func requiresFragmentedFlow() -> Bool {
        frameViewPagination().mode != .Unpaginated
    }

    @cxx
    @implementation
    public override func computeColumnCountAndWidth() {
        var columnWidth = contentBoxLogicalWidth().toInt()
        if self[.Style].hasInlineColumnAxis() {
            let pageLength = Int32(bitPattern: frameViewPagination().pageLength)
            if pageLength != 0 {
                columnWidth = pageLength
            }
        }
        renderBlockFlowSetComputedColumnCountAndWidth(1, WebCore.LayoutUnit(columnWidth))
    }

    /// Repaints the root view contents and any composited root-element backing.
    @cxx
    @implementation
    public func repaintRootContents() {
        // The contents background could come from the root (document element) renderer.
        // If the root is not composited, repainting this RenderView should repaint it and
        // its background. But if it's composited, then the background doesn't get repainted
        // unless we explicitly repaint its layers.
        if let rootElement = document().documentElement(),
            let rootRenderer = rootElement.renderer()?.asRenderLayerModelObject(),
            let rootLayer = rootRenderer.layer(),
            WebCore.compositedWithOwnBackingStore(rootLayer)
        {
            // Only repaint if its has its own backing. Otherwise, it paints into its
            // ancestor layer (this RenderView), which we're repainting anyway.
            rootLayer.setBackingNeedsRepaint(.DoNotClip)
        }

        if let viewLayer = layer(), viewLayer.isComposited() {
            viewLayer.setBackingNeedsRepaint(.DoNotClip)
            return
        }

        // Always use layoutOverflowRect() to fix rdar://problem/27182267.
        // This should be cleaned up via webkit.org/b/159913 and webkit.org/b/159914.
        let repaintContainer = containerForRepaint().renderer.get()
        repaintUsingContainerForSwift(repaintContainer, computeRectForRepaint(layoutOverflowRect(), repaintContainer))
    }

    /// Repaints a rectangle in view coordinates, propagating to the owner renderer for subframes.
    @cxx
    @implementation
    public func repaintViewRectangle(_ repaintRect: WebCore.LayoutRect) {
        if !shouldRepaint(repaintRect) {
            return
        }

        // FIXME: enclosingRect is needed as long as we integral snap ScrollView/FrameView/RenderWidget size/position.
        let enclosingRect = WebCore.enclosingIntRect(repaintRect)
        let currentViewRect = viewRect()

        let doc = document()
        if let ownerElement = doc.ownerElement() {
            guard let ownerBox = ownerElement.renderBox() else {
                return
            }

            let adjustedRect = WebCore.intersection(WebCore.LayoutRect(enclosingRect), currentViewRect)
            if adjustedRect.isEmpty() {
                return
            }

            if hasAccumulatedRepaintRegion() {
                let entireViewDirty = accumulateRepaintRect(
                    WebCore.enclosingIntRect(adjustedRect),
                    WebCore.enclosingIntRect(currentViewRect)
                )
                if entireViewDirty {
                    setNeedsFullRepaint()
                }
            } else {
                if adjustedRect == currentViewRect {
                    // We know this RenderView isn't composited here, which means it has no composited descendants, so it's OK to trigger `setNeedsFullRepaint`
                    // which would otherwise force all compositing layers to repaint.
                    assert(!isComposited())
                    setNeedsFullRepaint()
                }

                ownerBox.repaintRectangle(mapRepaintRectToOwnerCoordinates(adjustedRect, ownerBox))
            }
            return
        }

        let view = frameView()
        view.addTrackedRepaintRect(WebCore.snapRectToDevicePixels(repaintRect, doc.deviceScaleFactor()))

        if hasAccumulatedRepaintRegion() {
            _ = accumulateRepaintRect(enclosingRect, WebCore.enclosingIntRect(currentViewRect))
        } else {
            view.repaintContentRectangle(enclosingRect)
        }
    }

    /// Repaints the root view contents and all composited layers when compositing is active.
    @cxx
    @implementation
    public func repaintViewAndCompositedLayers() {
        repaintRootContents()

        if compositor().usesCompositing() {
            repaintCompositedLayersWithScope()
        }
    }

    /// Computes visible rects in the container coordinate space for the root view.
    @cxx
    @implementation
    public func computeVisibleRectsInContainerBody(
        _ rects: WebCore.RenderObject.RepaintRects,
        _ container: WebCore.RenderLayerModelObject?,
        _ context: WebCore.VisibleRectContext,
        _ state: WebCore.VisibleRectState
    ) -> WebCore.RenderObject.RepaintRects {
        // If a container was specified, and was not nullptr or the RenderView,
        // then we should have found it by now.
        assert(container == nil || WebCore.RenderObject.isSameRenderer(container, self))

        if printing() {
            return rects
        }

        var adjustedRects = rects
        if writingMode().isBlockFlipped() {
            // We have to convert by hand since the view's logical height has not been determined. We
            // can use the viewport width and height.
            adjustedRects.blockStartRelativeToPhysical(
                WebCore.LayoutSize(WebCore.LayoutUnit(viewWidth()), WebCore.LayoutUnit(viewHeight())),
                writingMode().isHorizontal()
            )
        }

        if state.hasPositionFixedDescendant {
            adjustedRects.moveBy(frameView().scrollPositionRespectingCustomFixedPosition())
        }

        // Apply our transform if we have one (because of full page zooming).
        if container == nil && hasLayer(), let viewLayer = layer(), let transform = viewLayer.transformValue().value {
            adjustedRects.transform(transform, document().deviceScaleFactor())
        }

        return adjustedRects
    }

    @cxx
    @implementation
    public override func isScrollableOrRubberbandableBox() -> Bool {
        // The main frame might be allowed to rubber-band even if there is no content to scroll to. This is unique to
        // the main frame; subframes and overflow areas have to have content that can be scrolled to in order to rubber-band.
        let defineScrollable: WebCore.LocalFrameView.Scrollability =
            frame().ownerElement() != nil ? .Scrollable : .ScrollableOrRubberbandable
        return frameView().isScrollable(defineScrollable)
    }

    /// Returns whether the document is currently printing.
    @cxx
    @implementation
    public func printing() -> Bool {
        document().printing()
    }

    /// Returns the visible view rect in RenderView coordinates.
    @cxx
    @implementation
    public func viewRect() -> WebCore.LayoutRect {
        if shouldUsePrintingLayout() {
            return WebCore.LayoutRect(WebCore.LayoutPoint(), borderBoxSize())
        }
        return WebCore.LayoutRect(frameViewLegacyIOSDocumentVisibleRectForSwift())
    }

    /// Returns the frame view scroll position for fixed-positioned elements.
    @cxx
    @implementation
    public func frameViewScrollPositionForFixedPositionForSwift() -> WebCore.LayoutPoint {
        frameView().scrollPositionForFixedPosition()
    }

    /// Returns whether the frame view has flipped block renderers.
    @cxx
    @implementation
    public func frameViewHasFlippedBlockRenderersForSwift() -> Bool {
        frameView().hasFlippedBlockRenderers()
    }

    /// Returns the frame view layout viewport rect.
    @cxx
    @implementation
    public func frameViewLayoutViewportRectForSwift() -> WebCore.LayoutRect {
        frameView().layoutViewportRect()
    }

    /// Returns the frame scale factor from the frame view's frame.
    @cxx
    @implementation
    public func frameViewFrameScaleFactorForSwift() -> Float {
        frameView().frame().frameScaleFactor()
    }

    /// Returns the unscaled document bounding rect in physical coordinates.
    @cxx
    @implementation
    public func unscaledDocumentRect() -> WebCore.IntRect {
        var overflowRect = layoutOverflowRect()
        blockStartRelativeToPhysical(&overflowRect)
        return WebCore.snappedIntRect(overflowRect)
    }

    /// Returns whether the root background has only fixed-attachment background images.
    @cxx
    @implementation
    public func rootBackgroundIsEntirelyFixed() -> Bool {
        if let rootBackgroundRenderer = rendererForRootBackground() {
            return rootBackgroundHasEntirelyFixedBackground(rootBackgroundRenderer)
        }
        return false
    }

    /// Returns whether the root element should paint the base background.
    @cxx
    @implementation
    public func rootElementShouldPaintBaseBackground() -> Bool {
        if let documentElement = document().documentElement(),
            let rootRenderer = documentElement.renderer()
        {
            // The document element's renderer is currently forced to be a block, but may not always be.
            if let rootBox = rootRenderer.asRenderBox(), rootBox.hasLayer(), let rootLayer = rootBox.layer() {
                if rootLayer.isolatesBlending() || rootLayer.isBackdropRoot() {
                    return false
                }
            }
        }
        return shouldPaintBaseBackground()
    }

    /// Returns the unextended background rect for the root view.
    @cxx
    @implementation
    public func unextendedBackgroundRect() -> WebCore.LayoutRect {
        // FIXME: What is this? Need to patch for new columns?
        WebCore.LayoutRect(unscaledDocumentRect())
    }

    /// Returns the background rect, accounting for extended background painting.
    @cxx
    @implementation
    public func backgroundRect() -> WebCore.LayoutRect {
        // FIXME: New columns care about this?
        let view = frameView()
        if view.hasExtendedBackgroundRectForPainting() {
            return WebCore.LayoutRect(view.extendedBackgroundRectForPainting())
        }

        return unextendedBackgroundRect()
    }

    /// Returns the transformed document bounding rect.
    @cxx
    @implementation
    public func documentRect() -> WebCore.IntRect {
        var overflowRect = WebCore.FloatRect(unscaledDocumentRect())
        if isTransformed(), let viewLayer = layer() {
            overflowRect = viewLayer.currentTransform().mapRect(overflowRect)
        }
        return WebCore.IntRect(overflowRect)
    }

    /// Returns the view height in CSS pixels, or 0 while using printing layout.
    @cxx
    @implementation
    public func viewHeight() -> Int32 {
        var height: Int32 = 0
        if !shouldUsePrintingLayout() {
            let view = frameView()
            height = view.layoutHeight()
            if view.useFixedLayout() {
                height = Int32((self[.Style].usedZoom() * Float(height)).rounded(.up))
            }
        }
        return height
    }

    /// Returns the view width in CSS pixels, or 0 while using printing layout.
    @cxx
    @implementation
    public func viewWidth() -> Int32 {
        var width: Int32 = 0
        if !shouldUsePrintingLayout() {
            let view = frameView()
            width = view.layoutWidth()
            if view.useFixedLayout() {
                width = Int32((self[.Style].usedZoom() * Float(width)).rounded(.up))
            }
        }
        return width
    }

    /// Returns the view height along the root block axis.
    @cxx
    @implementation
    public func viewLogicalHeight() -> Int32 {
        writingMode().isHorizontal() ? viewHeight() : viewWidth()
    }

    /// Updates the logical page size for printing and refreshes viewport units.
    @cxx
    @implementation
    public func setPageLogicalSize(_ size: WebCore.LayoutSize) {
        if let existingSize = m_pageLogicalSize.value {
            if existingSize == size {
                return
            }
            if existingSize.height().rawValue() != size.height().rawValue() {
                m_pageLogicalHeightChanged = true
            }
        } else {
            m_pageLogicalHeightChanged = true
        }

        m_pageLogicalSize = .init(size)
        // Viewport units resolve against the page area while printing.
        document().updateViewportUnitsOnResize()
    }

    /// Returns the page area logical size while printing, if non-empty.
    @cxx
    @implementation
    public func printedPageAreaLogicalSize() -> WebCore.RenderView.OptionalLayoutSize {
        guard shouldUsePrintingLayout(), let size = m_pageLogicalSize.value, !size.isEmpty() else {
            return .init()
        }
        return .init(size)
    }

    /// Returns the viewport size used for CSS small viewport units.
    @cxx
    @implementation
    public func sizeForCSSSmallViewportUnits() -> WebCore.FloatSize {
        frameView().sizeForCSSSmallViewportUnits()
    }

    /// Returns the viewport size used for CSS large viewport units.
    @cxx
    @implementation
    public func sizeForCSSLargeViewportUnits() -> WebCore.FloatSize {
        frameView().sizeForCSSLargeViewportUnits()
    }

    /// Returns the viewport size used for CSS dynamic viewport units.
    @cxx
    @implementation
    public func sizeForCSSDynamicViewportUnits() -> WebCore.FloatSize {
        frameView().sizeForCSSDynamicViewportUnits()
    }

    /// Returns the viewport size used for CSS default viewport units.
    @cxx
    @implementation
    public func sizeForCSSDefaultViewportUnits() -> WebCore.FloatSize {
        frameView().sizeForCSSDefaultViewportUnits()
    }

    @inline(__always)
    func usesCompositingSwift() -> Bool {
        hasActiveCompositorForSwift()
    }

    /// Returns whether this view has an active compositor using compositing.
    @cxx
    @implementation
    public func usesCompositing() -> Bool {
        hasActiveCompositorForSwift()
    }

    /// Notifies the compositor when the view moves into or out of a native window.
    @cxx
    @implementation
    public func setIsInWindow(_ isInWindow: Bool) {
        if hasCompositor() {
            compositor().setIsInWindow(isInWindow)
        }
    }
}
