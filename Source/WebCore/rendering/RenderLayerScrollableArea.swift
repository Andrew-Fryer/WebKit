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

// Copyright (C) 2006-2023 Apple Inc. All rights reserved.
// Copyright (C) 2019 Adobe. All rights reserved.
// Copyright (C) 2014 Google. All rights reserved.
// Copyright (C) 2020 Igalia S.L.
//
// Portions are Copyright (C) 1998 Netscape Communications Corporation.
//
// Other contributors:
//   Robert O'Callahan <roc+@cs.cmu.edu>
//   David Baron <dbaron@fas.harvard.edu>
//   Christian Biesinger <cbiesinger@web.de>
//   Randall Jesup <rjesup@wgate.com>
//   Roland Mainz <roland.mainz@informatik.med.uni-giessen.de>
//   Josh Soref <timeless@mac.com>
//   Boris Zbarsky <bzbarsky@mit.edu>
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
//
// Alternatively, the contents of this file may be used under the terms
// of either the Mozilla Public License Version 1.1, found at
// http://www.mozilla.org/MPL/ (the "MPL") or the GNU General Public
// License Version 2.0, found at http://www.fsf.org/copyleft/gpl.html
// (the "GPL"), in which case the provisions of the MPL or the GPL are
// applicable instead of those above.  If you wish to allow use of your
// version of this file only under the terms of one of those two
// licenses (the MPL or the GPL) and not to allow others to use your
// version of this file under the LGPL, indicate your decision by
// deletingthe provisions above and replace them with the notice and
// other provisions required by the MPL or the GPL, as the case may be.
// If you do not delete the provisions above, a recipient may use your
// version of this file under any of the LGPL, the MPL or the GPL.

public import WebCore_Private

// LayoutRect's conversion to FloatRect does not import; this is its body.
private func floatRect(_ rect: WebCore.LayoutRect) -> WebCore.FloatRect {
    WebCore.FloatRect(rect.x().toFloat(), rect.y().toFloat(), rect.width().toFloat(), rect.height().toFloat())
}

private func isSameLayoutRect(_ a: WebCore.LayoutRect, _ b: WebCore.LayoutRect) -> Bool {
    a.x() == b.x() && a.y() == b.y() && a.width() == b.width() && a.height() == b.height()
}

extension WebCore.RenderLayerScrollableArea {
    private func requiredRenderBox() -> WebCore.RenderBox {
        guard let box = m_layer.renderBox() else {
            preconditionFailure()
        }
        return box
    }

    // MARK: Overflow controls geometry

    /// Computes the layout rectangles for horizontal and vertical scrollbars, scroll corner, and resizer.
    @cxx
    @implementation
    public func overflowControlsRects() -> WebCore.RenderLayer.OverflowControlRects {
        let renderBox = requiredRenderBox()
        // Scrollbars sit inside the border box.
        let overflowControlsPositioningRect = WebCore.snappedIntRect(renderBox.paddingBoxRectIncludingScrollbar())

        let hBar = m_hBar.get()
        let vBar = m_vBar.get()
        let horizontalScrollbarHeight: Int32 = hBar?.height() ?? 0
        let verticalScrollbarWidth: Int32 = vBar?.width() ?? 0

        let haveNonOverlayHorizontalScrollbar = hBar.map { !$0.isOverlayScrollbar() } ?? false
        let haveNonOverlayVerticalScrollbar = vBar.map { !$0.isOverlayScrollbar() } ?? false
        let placeVerticalScrollbarOnTheLeft = placesVerticalScrollbarOnLeft()
        let haveResizer = renderBox[.Style].hasResize() && renderBox[.Style].pseudoElementType().value == nil
        let scrollbarsAvoidCorner =
            ((haveNonOverlayHorizontalScrollbar && haveNonOverlayVerticalScrollbar)
                || (haveResizer && (haveNonOverlayHorizontalScrollbar || haveNonOverlayVerticalScrollbar)))
            && !renderBox[.Style].scrollbarWidthIsNone()

        var cornerSize = WebCore.IntSize()
        if scrollbarsAvoidCorner {
            // If only one scrollbar is present, the corner is square.
            cornerSize = WebCore.IntSize(
                verticalScrollbarWidth != 0 ? verticalScrollbarWidth : horizontalScrollbarHeight,
                horizontalScrollbarHeight != 0 ? horizontalScrollbarHeight : verticalScrollbarWidth
            )
        }

        var result = WebCore.RenderLayer.OverflowControlRects()

        // The edges wrap on overflow, as int arithmetic does in practice.
        if hBar != nil {
            var barRect = overflowControlsPositioningRect
            barRect.shiftYEdgeTo(barRect.maxY() &- horizontalScrollbarHeight)
            if scrollbarsAvoidCorner {
                if placeVerticalScrollbarOnTheLeft {
                    barRect.shiftXEdgeTo(barRect.x() &+ cornerSize.width())
                } else {
                    barRect.contract(cornerSize.width(), 0)
                }
            }

            result.horizontalScrollbar = barRect
        }

        if vBar != nil {
            var barRect = overflowControlsPositioningRect
            if placeVerticalScrollbarOnTheLeft {
                barRect.setWidth(verticalScrollbarWidth)
            } else {
                barRect.shiftXEdgeTo(barRect.maxX() &- verticalScrollbarWidth)
            }

            if scrollbarsAvoidCorner {
                barRect.contract(0, cornerSize.height())
            }

            result.verticalScrollbar = barRect
        }

        if scrollbarsAvoidCorner {
            result.scrollCorner = overflowControlsCornerRect(overflowControlsPositioningRect, cornerSize, placeVerticalScrollbarOnTheLeft)
        }

        if haveResizer {
            if scrollbarsAvoidCorner {
                result.resizer = result.scrollCorner
            } else {
                let scrollbarThickness = WebCore.RenderLayerScrollableArea.themeScrollbarThickness(scrollbarStyle(), .Auto)
                result.resizer = overflowControlsCornerRect(
                    overflowControlsPositioningRect,
                    WebCore.IntSize(scrollbarThickness, scrollbarThickness),
                    placeVerticalScrollbarOnTheLeft
                )
            }
        }

        return result
    }

    /// Whether any scrollbar, scroll corner, or resizer intersects the given local rectangle.
    @cxx
    @implementation
    public func overflowControlsIntersectRect(_ localRect: WebCore.IntRect) -> Bool {
        let rects = overflowControlsRects()

        if rects.horizontalScrollbar.intersects(localRect) {
            return true
        }

        if rects.verticalScrollbar.intersects(localRect) {
            return true
        }

        if rects.scrollCorner.intersects(localRect) {
            return true
        }

        if rects.resizer.intersects(localRect) {
            return true
        }

        return false
    }

    /// The layout rectangle of the scroll corner.
    @cxx
    @implementation
    public func scrollCornerRect() -> WebCore.IntRect {
        overflowControlsRects().scrollCorner
    }

    /// Whether the scroll corner rectangle is non-empty.
    @cxx
    @implementation
    public func isScrollCornerVisible() -> Bool {
        assert(m_layer.renderer().isRenderBox())
        return !overflowControlsRects().scrollCorner.isEmpty()
    }

    /// The width occupied by the vertical scrollbar for layout sizing.
    @cxx
    @implementation
    public func verticalScrollbarWidth(_ relevancy: WebCore.OverlayScrollbarSizeRelevancy, _ isHorizontalWritingMode: Bool) -> Int32 {
        let vBar = m_vBar.get()
        if let vBar, vBar.isOverlayScrollbar() && (relevancy == .IgnoreOverlayScrollbarSize || !vBar.shouldParticipateInHitTesting()) {
            return 0
        }

        if vBar == nil && isHorizontalWritingMode
            && !(scrollbarGutterStyle().isAuto() || usesOverlayScrollbars())
        {
            return WebCore.RenderLayerScrollableArea.themeScrollbarThickness(scrollbarStyle(), layerScrollbarWidthStyle())
        }

        guard let vBar, showsOverflowControls() else {
            return 0
        }

        return vBar.width()
    }

    /// The height occupied by the horizontal scrollbar for layout sizing.
    @cxx
    @implementation
    public func horizontalScrollbarHeight(_ relevancy: WebCore.OverlayScrollbarSizeRelevancy, _ isHorizontalWritingMode: Bool) -> Int32 {
        let hBar = m_hBar.get()
        if let hBar, hBar.isOverlayScrollbar() && (relevancy == .IgnoreOverlayScrollbarSize || !hBar.shouldParticipateInHitTesting()) {
            return 0
        }

        if hBar == nil && !isHorizontalWritingMode
            && !(scrollbarGutterStyle().isAuto() || usesOverlayScrollbars())
        {
            return WebCore.RenderLayerScrollableArea.themeScrollbarThickness(scrollbarStyle(), layerScrollbarWidthStyle())
        }

        guard let hBar, showsOverflowControls() else {
            return 0
        }

        return hBar.height()
    }

    // MARK: Scroll extent

    /// The visible viewport size of the scrollable layer.
    @cxx
    @implementation
    public func visibleSize() -> WebCore.IntSize {
        m_layer.visibleSize()
    }

    /// The scrollable content size of the layer.
    @cxx
    @implementation
    public func contentsSize() -> WebCore.IntSize {
        WebCore.IntSize(scrollWidth(), scrollHeight())
    }

    /// The scrollable content size reachable by user scrolling.
    @cxx
    @implementation
    public func reachableTotalContentsSize() -> WebCore.IntSize {
        reachableContentsSize()
    }

    // reachableTotalContentsSize(), which Swift resolves to ScrollableArea's.
    private func reachableContentsSize() -> WebCore.IntSize {
        var contentsSize = self.contentsSize()

        if !hasScrollableHorizontalOverflow() {
            contentsSize.setWidth(min(contentsSize.width(), m_layer.visibleSize().width()))
        }

        if !hasScrollableVerticalOverflow() {
            contentsSize.setHeight(min(contentsSize.height(), m_layer.visibleSize().height()))
        }

        return contentsSize
    }

    // MARK: Scrollability

    /// Whether scrollbar updates are forced onto the main thread for scrolling performance tests.
    @cxx
    @implementation
    public func forceUpdateScrollbarsOnMainThreadForPerformanceTesting() -> Bool {
        m_layer.renderer().settings().scrollingPerformanceTestingEnabled()
    }

    // FIXME: this is only valid after we've made layers.
    /// Whether this scrollable area uses coordinated asynchronous scrolling.
    @cxx
    @implementation
    public func usesAsyncScrolling() -> Bool {
        usesAsyncScrollingInLayer()
    }

    private func usesAsyncScrollingInLayer() -> Bool {
        m_layer.compositor().useCoordinatedScrollingForLayer(m_layer)
    }

    private func computeScrollDimensions() {
        m_scrollDimensionsDirty = false

        let box = requiredRenderBox()

        let overflowRect = box.layoutOverflowRect()

        m_scrollWidth = WebCore.roundToInt(overflowRect.width())
        m_scrollHeight = WebCore.roundToInt(overflowRect.height())

        computeScrollOrigin()
        computeHasCompositedScrollableOverflow(.Yes)
    }

    /// Recomputes whether this area has scrollable overflow eligible for composited scrolling.
    @cxx
    @implementation
    public func computeHasCompositedScrollableOverflow(_ layoutUpToDate: WebCore.LayoutUpToDate) {
        var hasCompositedScrollableOverflow = m_hasCompositedScrollableOverflow

        switch layoutUpToDate {
        case .No:
            // If layout is not up to date, the only thing we can reliably know is that style prevents overflow scrolling.
            if !canUseCompositedScrolling() {
                hasCompositedScrollableOverflow = false
            }
        case .Yes:
            hasCompositedScrollableOverflow =
                canUseCompositedScrolling() && (hasScrollableHorizontalOverflow() || hasScrollableVerticalOverflow())
        @unknown default:
            break
        }

        if hasCompositedScrollableOverflow == m_hasCompositedScrollableOverflow {
            return
        }

        m_layer.setSelfAndDescendantsNeedPositionUpdate()

        // Whether this layer does composited scrolling affects the configuration of descendant sticky layers. We have to
        // dirty from the enclosing stacking context because overflow scroll doesn't create stacking context so those
        // containing block descendants may not be paint-order descendants, and the compositing dirty bits on RenderLayer act in paint
        // order.
        if let paintParent = m_layer.stackingContext() {
            paintParent.setDescendantsNeedUpdateBackingAndHierarchyTraversal()
        }

        m_hasCompositedScrollableOverflow = hasCompositedScrollableOverflow
        if m_hasCompositedScrollableOverflow {
            m_layer.compositor().layerGainedCompositedScrollableOverflow(m_layer)
        }
    }

    /// Updates descendant compositing layers and scrolled contents offset after a scroll.
    @cxx
    @implementation
    public func updateCompositingLayersAfterScroll() {
        if m_layer.compositor().hasContentCompositingLayers() {
            // Our stacking container is guaranteed to contain all of our descendants that may need
            // repositioning, so update compositing layers from there.
            guard let stackingContext = m_layer.stackingContext() else {
                preconditionFailure()
            }
            if let compositingAncestor = stackingContext.enclosingCompositingLayer() {
                // usesCompositedScrolling(), which Swift resolves to ScrollableArea's.
                if hasCompositedScrollableOverflow() && m_layer.isComposited() {
                    _ = m_layer.compositor().updateCompositingLayers(.OnCompositedScroll, compositingAncestor)
                } else {
                    // FIXME: would be nice to only dirty layers whose positions were affected by scrolling.
                    compositingAncestor.setDescendantsNeedUpdateBackingAndHierarchyTraversal()
                    _ = m_layer.compositor().updateCompositingLayers(.OnScroll, compositingAncestor)
                }
            }
        }
    }

    /// Updates line and page step sizes on active scrollbars from font metrics and padding box dimensions.
    @cxx
    @implementation
    public func updateScrollbarSteps() {
        if m_hBar.get() == nil && m_vBar.get() == nil {
            return
        }

        let box = requiredRenderBox()

        var paddedLayerBounds = WebCore.LayoutRect(
            WebCore.LayoutUnit(),
            WebCore.LayoutUnit(),
            box.paddingBoxWidth(),
            box.paddingBoxHeight()
        )
        paddedLayerBounds.contract(box.scrollPaddingForViewportRect(paddedLayerBounds))

        // Set up the  page step/line step.
        if let hBar = m_hBar.get() {
            let width = WebCore.roundToInt(paddedLayerBounds.width())
            hBar.setSteps(WebCore.Scrollbar.pixelsPerLineStep(width), WebCore.Scrollbar.pageStep(width))
        }
        if let vBar = m_vBar.get() {
            let height = WebCore.roundToInt(paddedLayerBounds.height())
            vBar.setSteps(WebCore.Scrollbar.pixelsPerLineStep(height), WebCore.Scrollbar.pageStep(height))
        }
    }

    /// The horizontal scrollable content width in CSS pixels.
    @cxx
    @implementation
    public func scrollWidth() -> Int32 {
        assert(m_layer.renderBox() != nil)
        if m_scrollDimensionsDirty {
            computeScrollDimensions()
        }
        // FIXME: This should use snappedIntSize() instead with absolute coordinates.
        return m_scrollWidth
    }

    /// The vertical scrollable content height in CSS pixels.
    @cxx
    @implementation
    public func scrollHeight() -> Int32 {
        assert(m_layer.renderBox() != nil)
        if m_scrollDimensionsDirty {
            computeScrollDimensions()
        }
        // FIXME: This should use snappedIntSize() instead with absolute coordinates.
        return m_scrollHeight
    }

    /// Whether horizontal content overflows and horizontal overflow scrolling is enabled.
    @cxx
    @implementation
    public func hasScrollableHorizontalOverflow() -> Bool {
        hasHorizontalOverflow() && requiredRenderBox().scrollsOverflowX()
    }

    /// Whether vertical content overflows and vertical overflow scrolling is enabled.
    @cxx
    @implementation
    public func hasScrollableVerticalOverflow() -> Bool {
        hasVerticalOverflow() && requiredRenderBox().scrollsOverflowY()
    }

    private func hasHorizontalOverflow() -> Bool {
        assert(!m_scrollDimensionsDirty)

        return scrollWidth() > WebCore.roundToInt(requiredRenderBox().paddingBoxWidth())
    }

    private func hasVerticalOverflow() -> Bool {
        assert(!m_scrollDimensionsDirty)

        return scrollHeight() > WebCore.roundToInt(requiredRenderBox().paddingBoxHeight())
    }

    private func showsOverflowControls() -> Bool {
        #if WTF_PLATFORM_IOS_FAMILY
        // On iOS, the scrollbars are made in the UI process.
        return !canUseCompositedScrolling()
        #else
        return true
        #endif
    }

    /// Whether this scrollable area satisfies style and renderer requirements for composited scrolling.
    @cxx
    @implementation
    public func canUseCompositedScrolling() -> Bool {
        let renderer = m_layer.renderer()
        let isVisible = renderer.usedVisibility() == .Visible
        if renderer.settings().asyncOverflowScrollingEnabled() {
            return isVisible && scrollsOverflow() && !m_layer.insideSVGForeignObject()
        }

        return false
    }

    /// Whether this scrollable area currently scrolls via composited layers.
    @cxx
    @implementation
    public func usesCompositedScrolling() -> Bool {
        usesCompositedScrollingForSwift()
    }

    @inline(always)
    func usesCompositedScrollingForSwift() -> Bool {
        hasCompositedScrollableOverflow() && m_layer.isComposited()
    }

    /// Whether overflow controls use a dark appearance.
    @cxx
    @implementation
    public func useDarkAppearance() -> Bool {
        m_layer.renderer().useDarkAppearance()
    }

    /// Whether the owning box scrolls overflow.
    @cxx
    @implementation
    public func scrollsOverflow() -> Bool {
        m_layer.renderer().asRenderBox()?.scrollsOverflow() ?? false
    }

    /// Whether this area can scroll or rubber-band along either axis.
    @cxx
    @implementation
    public func isScrollableOrRubberbandable() -> Bool {
        scrollableOrRubberbandable()
    }

    private func scrollableOrRubberbandable() -> Bool {
        m_layer.renderer().isScrollableOrRubberbandableBox()
    }

    /// Whether an enclosing containing-block layer or frame is scrollable or rubber-bandable.
    @cxx
    @implementation
    public func hasScrollableOrRubberbandableAncestor() -> Bool {
        var nextLayer = m_layer.enclosingContainingBlockLayer(WebCore.CrossFrameBoundaries(rawValue: true))
        while let layer = nextLayer {
            if layer.renderer().isScrollableOrRubberbandableBox() {
                return true
            }
            nextLayer = layer.enclosingContainingBlockLayer(WebCore.CrossFrameBoundaries(rawValue: true))
        }

        return false
    }

    /// The computed custom scrollbar thumb color, or an invalid color when unset.
    @cxx
    @implementation
    public func scrollbarThumbColorStyle() -> WebCore.Color {
        if let renderer = m_layer.renderBox() {
            return renderer[.Style].usedScrollbarThumbColor()
        }
        return WebCore.Color()
    }

    /// The computed custom scrollbar track color, or an invalid color when unset.
    @cxx
    @implementation
    public func scrollbarTrackColorStyle() -> WebCore.Color {
        if let renderer = m_layer.renderBox() {
            return renderer[.Style].usedScrollbarTrackColor()
        }
        return WebCore.Color()
    }

    /// Hit-tests the resizer and scrollbars at the given local point.
    @cxx
    @implementation
    public func hitTestOverflowControls(_ result: WebCore.HitTestResultView, _ localPoint: WebCore.IntPoint) -> Bool {
        hitTestOverflowControls(result: &result.pointee, localPoint)
    }

    func hitTestOverflowControls(result: inout WebCore.HitTestResult, _ localPoint: WebCore.IntPoint) -> Bool {
        if m_hBar.get() == nil && m_vBar.get() == nil && !m_layer.canResize() {
            return false
        }

        let rects = overflowControlsRects()

        if m_layer.renderer()[.Style].hasResize() {
            if rects.resizer.contains(localPoint) {
                return true
            }
        }

        // FIXME: We should hit test the m_scrollCorner and pass it back through the result.
        if let vBar = m_vBar.get(), vBar.shouldParticipateInHitTesting() {
            if rects.verticalScrollbar.contains(localPoint) {
                result.setScrollbarForSwift(vBar)
                return true
            }
        }

        if let hBar = m_hBar.get(), hBar.shouldParticipateInHitTesting() {
            if rects.horizontalScrollbar.contains(localPoint) {
                result.setScrollbarForSwift(hBar)
                return true
            }
        }

        return false
    }

    @inline(never)
    func hitTestResizerInFragments(
        _ layerFragments: WebCore.LayerFragments,
        _ hitTestLocation: WebCore.HitTestLocation,
        _ pointInFragment: inout WebCore.LayoutPoint
    ) -> Bool {
        if layerFragments.isEmpty() {
            return false
        }

        let renderer = m_layer.renderer()
        if !renderer.visibleToHitTesting(.init()) {
            return false
        }

        guard let renderBox = renderer.asRenderBox() else {
            preconditionFailure()
        }
        let borderBoxRect = WebCore.snappedIntRect(renderBox.borderBoxRect())
        let rects = overflowControlsRects()
        let placesVerticalScrollbarOnLeft = self.placesVerticalScrollbarOnLeft()

        func cornerRectInFragment(_ fragmentBounds: WebCore.IntRect, _ resizerRect: WebCore.IntRect) -> WebCore.IntRect {
            if placesVerticalScrollbarOnLeft {
                let offsetFromBottomLeft = borderBoxRect.minXMaxYCorner() - resizerRect.minXMaxYCorner()
                return WebCore.IntRect(
                    fragmentBounds.minXMaxYCorner() - offsetFromBottomLeft - WebCore.IntSize(0, resizerRect.height()),
                    resizerRect.size()
                )
            }
            let offsetFromBottomRight = borderBoxRect.maxXMaxYCorner() - resizerRect.maxXMaxYCorner()
            return WebCore.IntRect(fragmentBounds.maxXMaxYCorner() - offsetFromBottomRight - resizerRect.size(), resizerRect.size())
        }

        var index = Int(layerFragments.size())
        while index > 0 {
            index -= 1
            let fragment = layerFragments[index]
            let resizerRectInFragment = cornerRectInFragment(WebCore.snappedIntRect(fragment.layerBounds()), rects.resizer)
            if fragment.dirtyBackgroundRect().intersects(hitTestLocation) && resizerRectInFragment.contains(hitTestLocation.roundedPoint())
            {
                pointInFragment = WebCore.toLayoutPoint(hitTestLocation.point() - fragment.layerBounds().location())
                return true
            }
        }

        return false
    }

    // MARK: Scrollbar presence

    private func updateScrollbarPresenceAndState(
        _ hasHorizontalOverflow: Bool? = nil,
        _ hasVerticalOverflow: Bool? = nil
    ) {
        let box = requiredRenderBox()

        enum ScrollbarState {
            case noScrollbar
            case enabled
            case disabled
        }

        func stateForScrollbar(
            _ orientation: WebCore.ScrollbarOrientation,
            _ hasOverflow: Bool?,
            _ nonScrollableState: ScrollbarState
        ) -> ScrollbarState {
            if let hasOverflow {
                return hasOverflow ? .enabled : nonScrollableState
            }

            // If we don't have information about overflow (because we haven't done layout yet), just return the current state of the
            // scrollbar.
            let existingScrollbar = orientation == .Horizontal ? m_hBar.get() : m_vBar.get()
            return (existingScrollbar?.enabled() ?? false) ? .enabled : nonScrollableState
        }

        func stateForScrollbarOnAxis(_ orientation: WebCore.ScrollbarOrientation, _ hasOverflow: Bool?) -> ScrollbarState {
            if box.hasAlwaysPresentScrollbar(orientation) {
                return stateForScrollbar(orientation, hasOverflow, .disabled)
            }

            if box.hasAutoScrollbar(orientation) {
                return stateForScrollbar(orientation, hasOverflow, .noScrollbar)
            }

            return .noScrollbar
        }

        let horizontalBarState = stateForScrollbarOnAxis(.Horizontal, hasHorizontalOverflow)
        setHasHorizontalScrollbar(horizontalBarState != .noScrollbar)
        if horizontalBarState != .noScrollbar {
            guard let hBar = m_hBar.get() else {
                preconditionFailure()
            }
            hBar.setEnabled(horizontalBarState == .enabled)
        }

        let verticalBarState = stateForScrollbarOnAxis(.Vertical, hasVerticalOverflow)
        setHasVerticalScrollbar(verticalBarState != .noScrollbar)
        if verticalBarState != .noScrollbar {
            guard let vBar = m_vBar.get() else {
                preconditionFailure()
            }
            vBar.setEnabled(verticalBarState == .enabled)
        }
    }

    /// The native visibility state of the horizontal scrollbar.
    @cxx
    @implementation
    public func horizontalNativeScrollbarVisibility() -> WebCore.NativeScrollbarVisibility {
        WebCore.Scrollbar.nativeScrollbarVisibility(m_hBar.get())
    }

    /// The native visibility state of the vertical scrollbar.
    @cxx
    @implementation
    public func verticalNativeScrollbarVisibility() -> WebCore.NativeScrollbarVisibility {
        WebCore.Scrollbar.nativeScrollbarVisibility(m_vBar.get())
    }

    /// Whether rubber-banding or overscroll can expose the area behind the scrolled contents.
    @cxx
    @implementation
    public func scrollingMayRevealBackground() -> Bool {
        // usesCompositedScrolling(), which Swift resolves to ScrollableArea's.
        scrollsOverflow() || (hasCompositedScrollableOverflow() && m_layer.isComposited())
    }

    // MARK: Settings and descriptions

    /// Whether mock scrollbars are enabled in document settings.
    @cxx
    @implementation
    public func mockScrollbarsControllerEnabled() -> Bool {
        m_layer.renderer().settings().mockScrollbarsControllerEnabled()
    }

    /// The device scale factor of the owning document.
    @cxx
    @implementation
    public func deviceScaleFactor() -> Float {
        m_layer.renderer().document().deviceScaleFactor()
    }

    /// A human-readable description of this scrollable area and its renderer.
    @cxx
    @implementation
    public func debugDescription() -> WTF.String {
        // Also called while the layer is destroyed (ScrollAnchoringController's logging): reading m_layer would retain it.
        layerDebugDescriptionForSwift()
    }

    // MARK: Overflow controls positioning and scrollbars

    /// Whether any scrollbar, scroll corner, or resizer is present.
    @cxx
    @implementation
    public func hasOverflowControls() -> Bool {
        m_hBar.get() != nil || m_vBar.get() != nil || scrollCornerForSwift() != nil || m_layer.renderer()[.Style].hasResize()
    }

    /// Positions scrollbar and scroll corner widgets relative to the root view.
    @cxx
    @implementation
    public func positionOverflowControls(_ offsetFromRoot: WebCore.IntSize) -> Bool {
        if m_hBar.get() == nil && m_vBar.get() == nil && !m_layer.canResize() {
            return false
        }

        if m_layer.renderBox() == nil {
            return false
        }

        var rects = overflowControlsRects()
        var changed = false

        if let vBar = m_vBar.get() {
            rects.verticalScrollbar.move(offsetFromRoot)
            if !isSameIntRect(vBar.frameRect(), rects.verticalScrollbar) {
                vBar.setFrameRect(rects.verticalScrollbar)
                changed = true
            }
        }

        if let hBar = m_hBar.get() {
            rects.horizontalScrollbar.move(offsetFromRoot)
            if !isSameIntRect(hBar.frameRect(), rects.horizontalScrollbar) {
                hBar.setFrameRect(rects.horizontalScrollbar)
                changed = true
            }
        }

        if let scrollCorner = scrollCornerForSwift(),
            !isSameLayoutRect(scrollCorner.borderBoxRectInContainer(), WebCore.LayoutRect(rects.scrollCorner))
        {
            scrollCorner.setBorderBoxInContainer(WebCore.LayoutRect(rects.scrollCorner))
            changed = true
        }

        if let resizer = resizerForSwift(), !isSameLayoutRect(resizer.borderBoxRectInContainer(), WebCore.LayoutRect(rects.resizer)) {
            resizer.setBorderBoxInContainer(WebCore.LayoutRect(rects.resizer))
            changed = true
        }
        return changed
    }

    private func computeScrollOrigin() {
        let box = requiredRenderBox()

        var overflowRect = box.layoutOverflowRect()
        box.blockStartRelativeToPhysical(&overflowRect)

        // Wraps on overflow, as int arithmetic does in practice.
        var scrollableLeftOverflow = WebCore.roundToInt(overflowRect.x() - box.borderLeft())
        if placesVerticalScrollbarOnLeft() {
            scrollableLeftOverflow =
                scrollableLeftOverflow &- verticalScrollbarWidth(.IgnoreOverlayScrollbarSize, box.writingMode().isHorizontal())
        }

        let scrollableTopOverflow = WebCore.roundToInt(overflowRect.y() - box.borderTop())
        setScrollOriginForSwift(WebCore.IntPoint(0 &- scrollableLeftOverflow, 0 &- scrollableTopOverflow))

        // Horizontal scrollbar offsets depend on the scroll origin when vertical
        // scrollbars are on the left.
        if let hBar = m_hBar.get() {
            hBar.offsetDidChange()
        }
    }

    #if WTF_PLATFORM_MAC // HAVE(RUBBER_BANDING)
    private func scrollElasticityForNewScrollbar() -> WebCore.ScrollElasticity {
        scrollsOverflow() && m_layer.renderer().settings().rubberBandingForSubScrollableRegionsEnabled() ? .Automatic : .None
    }
    #endif

    /// Creates or destroys the horizontal scrollbar and updates sibling scrollbar styles.
    @cxx
    @implementation
    public func setHasHorizontalScrollbar(_ hasScrollbar: Bool) {
        if hasScrollbar == (m_hBar.get() != nil) {
            return
        }

        if hasScrollbar {
            m_hBar = .init(createScrollbar(.Horizontal).get())
            #if WTF_PLATFORM_MAC // HAVE(RUBBER_BANDING)
            setHorizontalScrollElasticityForSwift(scrollElasticityForNewScrollbar())
            #endif
        } else {
            destroyScrollbar(.Horizontal)
            #if WTF_PLATFORM_MAC // HAVE(RUBBER_BANDING)
            setHorizontalScrollElasticityForSwift(.None)
            #endif
        }

        // Destroying or creating one bar can cause our scrollbar corner to come and go. We need to update the opposite scrollbar's style.
        if let hBar = m_hBar.get() {
            hBar.styleChanged()
        }
        if let vBar = m_vBar.get() {
            vBar.styleChanged()
        }
    }

    /// Creates or destroys the vertical scrollbar and updates sibling scrollbar styles.
    @cxx
    @implementation
    public func setHasVerticalScrollbar(_ hasScrollbar: Bool) {
        if hasScrollbar == (m_vBar.get() != nil) {
            return
        }

        if hasScrollbar {
            m_vBar = .init(createScrollbar(.Vertical).get())
            #if WTF_PLATFORM_MAC // HAVE(RUBBER_BANDING)
            setVerticalScrollElasticityForSwift(scrollElasticityForNewScrollbar())
            #endif
        } else {
            destroyScrollbar(.Vertical)
            #if WTF_PLATFORM_MAC // HAVE(RUBBER_BANDING)
            setVerticalScrollElasticityForSwift(.None)
            #endif
        }

        // Destroying or creating one bar can cause our scrollbar corner to come and go. We need to update the opposite scrollbar's style.
        if let hBar = m_hBar.get() {
            hBar.styleChanged()
        }
        if let vBar = m_vBar.get() {
            vBar.styleChanged()
        }
    }

    private func destroyScrollbar(_ orientation: WebCore.ScrollbarOrientation) {
        guard let scrollbar = orientation == .Horizontal ? m_hBar.get() : m_vBar.get() else {
            return
        }

        if !scrollbar.isCustomScrollbar() {
            willRemoveScrollbarForSwift(scrollbar, orientation)
        }

        scrollbar.removeFromParent()
        if orientation == .Horizontal {
            m_hBar = .init()
        } else {
            m_vBar = .init()
        }
    }

    /// The current rubber-band overhang size beyond the scrollable content bounds.
    @cxx
    @implementation
    public func overhangAmount() -> WebCore.IntSize {
        #if WTF_PLATFORM_MAC // HAVE(RUBBER_BANDING)
        let renderer = m_layer.renderer()
        if !renderer.settings().rubberBandingForSubScrollableRegionsEnabled() {
            return WebCore.IntSize()
        }

        var stretch = WebCore.IntSize()

        // FIXME: use maximumScrollOffset(), or just move this to ScrollableArea.
        let scrollOffset = scrollOffsetFromPositionForSwift(scrollPosition())
        let reachableSize = reachableContentsSize()
        let visibleSize = m_layer.visibleSize()
        // Wraps on overflow, as int arithmetic does in practice.
        if scrollOffset.y() < 0 {
            stretch.setHeight(scrollOffset.y())
        } else if reachableSize.height() != 0 && scrollOffset.y() > reachableSize.height() &- visibleSize.height() {
            stretch.setHeight(scrollOffset.y() &- (reachableSize.height() &- visibleSize.height()))
        }

        if scrollOffset.x() < 0 {
            stretch.setWidth(scrollOffset.x())
        } else if reachableSize.width() != 0 && scrollOffset.x() > reachableSize.width() &- visibleSize.width() {
            stretch.setWidth(scrollOffset.x() &- (reachableSize.width() &- visibleSize.width()))
        }

        return stretch
        #else
        return WebCore.IntSize()
        #endif
    }

    // MARK: Overflow controls painting

    /// Paints scrollbars, scroll corner, and resizer for the layer.
    @cxx
    @implementation
    public func paintOverflowControls(
        _ context: WebCore.LentGraphicsContext,
        _ paintBehavior: WebCore.RenderLayer.PaintBehaviors,
        _ paintOffset: WebCore.IntPoint,
        _ damageRect: WebCore.IntRect,
        _ paintingOverlayControls: Bool
    ) {
        // Don't do anything if we have no overflow.
        let renderer = m_layer.renderer()
        if !renderer.hasNonVisibleOverflow() {
            return
        }

        if !showsOverflowControls() {
            return
        }

        // Overlay scrollbars paint in a second pass through the layer tree so that they will paint
        // on top of everything else. If this is the normal painting pass, paintingOverlayControls
        // will be false, and we should just tell the root layer that there are overlay scrollbars
        // that need to be painted. That will cause the second pass through the layer tree to run,
        // and we'll paint the scrollbars then. In the meantime, cache tx and ty so that the
        // second pass doesn't need to re-enter the RenderTree to get it right.
        if hasOverlayScrollbars() && !paintingOverlayControls {
            m_cachedOverlayScrollbarOffset = paintOffset

            // It's not necessary to do the second pass if the scrollbars paint into layers.
            if (m_hBar.get() != nil && layerForHorizontalScrollbar() != nil) || (m_vBar.get() != nil && layerForVerticalScrollbar() != nil)
            {
                return
            }
            var localDamageRect = damageRect
            // Wraps at INT_MIN, as int negation does in practice.
            localDamageRect.moveBy(WebCore.IntPoint(0 &- paintOffset.x(), 0 &- paintOffset.y()))
            if !overflowControlsIntersectRect(localDamageRect) {
                return
            }

            guard let paintingRoot = m_layer.enclosingCompositingLayer() ?? renderer.view().layer() else {
                preconditionFailure()
            }

            if let scrollableArea = paintingRoot.scrollableArea() {
                scrollableArea.setContainsDirtyOverlayScrollbars(true)
            }
            return
        }

        // This check is required to avoid painting custom CSS scrollbars twice.
        if paintingOverlayControls && !hasOverlayScrollbars() {
            return
        }

        var adjustedPaintOffset = paintOffset
        if paintingOverlayControls {
            adjustedPaintOffset = m_cachedOverlayScrollbarOffset
        }

        var controlRects: WebCore.RenderLayer.OverflowControlRects? = nil

        func paintScrollBarIfNecessary(_ scrollbar: WebCore.Scrollbar?, _ damageRect: WebCore.IntRect) {
            guard let scrollbar else {
                return
            }

            let layerForScrollbar = scrollbar.orientation() == .Horizontal ? layerForHorizontalScrollbar() : layerForVerticalScrollbar()
            if layerForScrollbar != nil && !paintBehavior.contains(.FlattenCompositingLayers) {
                return
            }

            var rects: WebCore.RenderLayer.OverflowControlRects
            if let existingRects = controlRects {
                rects = existingRects
            } else {
                let computedRects = overflowControlsRects()
                controlRects = computedRects
                rects = computedRects
            }

            let contentPaintOffset = adjustedPaintOffset + rects.scrollbarRect(scrollbar.orientation()).location()
            let widgetLocation = scrollbar.location()
            let widgetPaintOffset = contentPaintOffset - widgetLocation

            var damageRect = damageRect
            var saved = false
            defer {
                if saved {
                    context.restore()
                }
            }

            if !widgetPaintOffset.isZero() {
                context.save()
                saved = true
                context.translate(WebCore.FloatSize(widgetPaintOffset))
                // Wraps at INT_MIN, as int negation does in practice.
                damageRect.move(0 &- widgetPaintOffset.width(), 0 &- widgetPaintOffset.height())
            }

            var scrollbarPaintBehavior = WebCore.RenderLayerScrollableArea.ScrollbarPaintBehaviors()
            if paintBehavior.contains(.Snapshotting) {
                scrollbarPaintBehavior.add(WebCore.RenderLayerScrollableArea.ScrollbarPaintBehaviors(.Snapshot))
            }
            WebCore.RenderLayerScrollableArea.paintScrollbar(scrollbar, context, damageRect, scrollbarPaintBehavior)
        }

        paintScrollBarIfNecessary(m_hBar.get(), damageRect)
        paintScrollBarIfNecessary(m_vBar.get(), damageRect)

        if layerForScrollCorner() != nil && !paintBehavior.contains(.FlattenCompositingLayers) {
            return
        }

        let rects = controlRects ?? overflowControlsRects()

        // We fill our scroll corner with white if we have a scrollbar that doesn't run all the way up to the
        // edge of the box.
        paintScrollCorner(context, adjustedPaintOffset, rects.scrollCorner, damageRect)

        // Paint our resizer last, since it sits on top of the scroll corner.
        paintResizer(context, WebCore.LayoutPoint(adjustedPaintOffset), rects.resizer, WebCore.LayoutRect(damageRect))
    }

    // MARK: Scroll state

    /// Restores a saved scroll position on the owning element if queued.
    @cxx
    @implementation
    public func restoreScrollPosition() {
        guard let element = m_layer.renderer().element() else {
            return
        }

        if m_layer.renderBox() != nil {
            // We save and restore only the scrollOffset as the other scroll values are recalculated.
            m_scrollPosition = element.savedLayerScrollPosition()
            if !m_scrollPosition.isZero() {
                setScrollAnimatorCurrentPosition(m_scrollPosition)
            }
        }

        element.setSavedLayerScrollPosition(WebCore.ScrollPosition())
    }

    /// Whether an active user scroll gesture is affecting this scrollable area.
    @cxx
    @implementation
    public func isUserScrollInProgress() -> Bool {
        userScrollInProgress()
    }

    private func isScrollProgressing(
        coordinatorCheck: (WebCore.ScrollingCoordinator, WebCore.OptionalScrollingNodeID) -> Bool,
        animatorCheck: () -> Bool
    ) -> Bool {
        if !scrollsOverflow() {
            return false
        }
        if let scrollingCoordinator = m_layer.page().scrollingCoordinator(),
            coordinatorCheck(scrollingCoordinator, layerScrollingNodeID())
        {
            return true
        }
        return animatorCheck()
    }

    // ScrollableArea's overrides that Swift calls on self: a call by the member's name resolves to ScrollableArea's.
    func userScrollInProgress() -> Bool {
        isScrollProgressing(
            coordinatorCheck: { $0.isUserScrollInProgress($1) },
            animatorCheck: existingScrollAnimatorIsUserScrollInProgress
        )
    }

    /// Whether rubber-banding is currently in progress on this scrollable area.
    @cxx
    @implementation
    public func isRubberBandInProgress() -> Bool {
        rubberBandInProgress()
    }

    func rubberBandInProgress() -> Bool {
        #if WTF_PLATFORM_MAC // HAVE(RUBBER_BANDING)
        return isScrollProgressing(
            coordinatorCheck: { $0.isRubberBandInProgress($1) },
            animatorCheck: existingScrollAnimatorIsRubberBandInProgress
        )
        #else
        return false
        #endif
    }

    /// Whether a scroll-snap animation is currently in progress on this scrollable area.
    @cxx
    @implementation
    public func isScrollSnapInProgress() -> Bool {
        isScrollProgressing(
            coordinatorCheck: { $0.isScrollSnapInProgress($1) },
            animatorCheck: existingScrollAnimatorIsScrollSnapInProgress
        )
    }

    // MARK: Overflow controls invalidation

    /// The offset of the given scrollbar relative to the renderer.
    @cxx
    @implementation
    public func scrollbarOffset(_ scrollbar: borrowing WebCore.Scrollbar) -> WebCore.IntSize {
        let rects = overflowControlsRects()

        if WebCore.RenderLayerScrollableArea.isSameScrollbar(copy scrollbar, m_vBar.get()) {
            return WebCore.toIntSize(rects.verticalScrollbar.location())
        }

        if WebCore.RenderLayerScrollableArea.isSameScrollbar(copy scrollbar, m_hBar.get()) {
            return WebCore.toIntSize(rects.horizontalScrollbar.location())
        }

        assertionFailure()
        return WebCore.IntSize()
    }

    /// Invalidates the given dirty rectangle within a scrollbar's layer or repaint container.
    @cxx
    @implementation
    public func invalidateScrollbarRectInLayer(_ scrollbar: borrowing WebCore.Scrollbar, _ rect: WebCore.IntRect) {
        if !showsOverflowControls() {
            return
        }

        let isVerticalScrollbar = WebCore.RenderLayerScrollableArea.isSameScrollbar(copy scrollbar, m_vBar.get())
        if isVerticalScrollbar {
            if let layer = layerForVerticalScrollbar() {
                layer.setNeedsDisplayInRect(WebCore.FloatRect(rect), .Clip)
                return
            }
        } else {
            if let layer = layerForHorizontalScrollbar() {
                layer.setNeedsDisplayInRect(WebCore.FloatRect(rect), .Clip)
                return
            }
        }

        var scrollRect = rect
        let box = requiredRenderBox()
        // If we are not yet inserted into the tree, there is no need to repaint.
        if parentRendererOfRenderObject(box) == nil {
            return
        }

        let rects = overflowControlsRects()

        if isVerticalScrollbar {
            scrollRect.moveBy(rects.verticalScrollbar.location())
        } else {
            scrollRect.moveBy(rects.horizontalScrollbar.location())
        }

        var repaintRect = WebCore.LayoutRect(scrollRect)
        box.physicalToBlockStartRelative(&repaintRect)
        box.repaintRectangle(repaintRect, true)
    }

    /// Invalidates the given dirty rectangle within the scroll corner layer or repaint container.
    @cxx
    @implementation
    public func invalidateScrollCornerRectInLayer(_ rect: WebCore.IntRect) {
        if !showsOverflowControls() {
            return
        }

        if layerForScrollCorner() != nil {
            invalidateScrollCornerForSwift(rect)
            return
        }

        if let scrollCorner = scrollCornerForSwift() {
            scrollCorner.repaintRectangle(WebCore.LayoutRect(rect), true)
        }
        if let resizer = resizerForSwift() {
            resizer.repaintRectangle(WebCore.LayoutRect(rect), true)
        }
    }

    /// Whether non-overlay scrollbars can be shown for this box.
    @cxx
    @implementation
    public func canShowNonOverlayScrollbars() -> Bool {
        canHaveScrollbars() && !(m_layer.renderBox()?.canUseOverlayScrollbars() ?? false)
    }

    // MARK: Scrollbar update

    /// Updates scrollbar presence, thickness, and placement after a style change.
    @cxx
    @implementation
    public func updateScrollbarsAfterStyleChange(_ hasOldStyle: Bool, _ oldStyleShouldPlaceVerticalScrollbarOnLeft: Bool) {
        // Overflow is a box concept.
        guard let box = m_layer.renderBox() else {
            return
        }

        // List box parts handle the scrollbars by themselves so we have nothing to do.
        if box[.Style].usedAppearance() == .Listbox {
            return
        }

        let hadVerticalScrollbar = hasVerticalScrollbar()
        updateScrollbarPresenceAndState()
        let hasVerticalScrollbar = self.hasVerticalScrollbar()

        if hadVerticalScrollbar != hasVerticalScrollbar
            || (hasVerticalScrollbar && hasOldStyle
                && oldStyleShouldPlaceVerticalScrollbarOnLeft != box[.Style].shouldPlaceVerticalScrollbarOnLeft())
        {
            computeScrollOrigin()
        }

        if !m_scrollDimensionsDirty {
            updateScrollableAreaSet(hasScrollableHorizontalOverflow() || hasScrollableVerticalOverflow())
        }

        let scrollbarsHaveDarkAppearance = useDarkAppearanceForScrollbars()
        if scrollbarsHaveDarkAppearance != m_useDarkAppearanceForScrollbars {
            m_useDarkAppearanceForScrollbars = scrollbarsHaveDarkAppearance
            m_layer.setNeedsCompositingGeometryUpdate()
            // The scroll corner must be repainted to match the new scrollbar appearance.
            invalidateScrollCornerForSwift(overflowControlsRects().scrollCorner)
        }
    }

    /// Notifies active scrollbars and the scroll animator of scrollbar style updates.
    @cxx
    @implementation
    public func updateAllScrollbarRelatedStyle() {
        if let hBar = m_hBar.get() {
            hBar.styleChanged()
        }
        if let vBar = m_vBar.get() {
            vBar.styleChanged()
        }
        updateScrollCornerStyle()
        updateResizerStyle()
    }

    // MARK: Scroll position

    /// Records a scroll position to apply once layout finishes.
    @cxx
    @implementation
    public func setPostLayoutScrollPosition(_ position: WebCore.RenderLayerScrollableArea.OptionalScrollPosition) {
        m_postLayoutScrollPosition = position
    }

    /// Applies and clears any deferred post-layout scroll position.
    @cxx
    @implementation
    public func applyPostLayoutScrollPositionIfNeeded() {
        guard let position = m_postLayoutScrollPosition.value else {
            return
        }

        m_postLayoutScrollPosition = .init()
        _ = scrollToOffset(scrollOffsetFromPositionForSwift(position), .createProgrammatic())
    }

    private func clampScrollOffset(_ scrollOffset: WebCore.ScrollOffset) -> WebCore.ScrollOffset {
        scrollOffset.constrainedBetween(minimumScrollOffset(), maximumScrollOffset())
    }

    /// Dispatches a pending scrollend event on the owning element when scrolling finishes.
    @cxx
    @implementation
    public func scrollDidEnd() {
        if !isAwaitingScrollend() {
            return
        }
        setIsAwaitingScrollendForSwift(false)
        if let element = m_layer.renderer().element() {
            element.document().addPendingScrollEventTarget(element, .Scrollend)
        }
    }

    /// Computes the visible content rectangle with or without scrollbars.
    @cxx
    @implementation
    public func visibleContentRectInternal(
        _ scrollbarInclusion: WebCore.RenderLayerScrollableArea.VisibleContentRectIncludesScrollbars,
        _ behavior: WebCore.RenderLayerScrollableArea.VisibleContentRectBehavior
    ) -> WebCore.IntRect {
        var scrollbarSpace = WebCore.IntSize()
        if showsOverflowControls() && scrollbarInclusion == .Yes {
            scrollbarSpace = scrollbarIntrusion()
        }

        let visibleSize = m_layer.visibleSize()
        // Wraps on overflow, as int arithmetic does in practice.
        return WebCore.IntRect(
            scrollPosition(),
            WebCore.IntSize(max(0, visibleSize.width() &- scrollbarSpace.width()), max(0, visibleSize.height() &- scrollbarSpace.height()))
        )
    }

    // MARK: Page and frame queries

    /// Whether scroll animations are suspended on the owning frame view.
    @cxx
    @implementation
    public func shouldSuspendScrollAnimations() -> Bool {
        m_layer.renderer().view().frameView().shouldSuspendScrollAnimations()
    }

    /// The last known mouse position in the owning frame view.
    @cxx
    @implementation
    public func lastKnownMousePositionInView() -> WebCore.IntPoint {
        m_layer.renderer().view().frameView().lastKnownMousePositionInView()
    }

    /// Whether smooth scroll animation is enabled in document settings.
    @cxx
    @implementation
    public func scrollAnimatorEnabled() -> Bool {
        m_layer.renderer().settings().scrollAnimatorEnabled()
    }
}

extension WebCore.RenderLayerScrollableArea {
    // MARK: Scrolling

    /// Scrolls horizontally to the target coordinate with the given options.
    @cxx
    @implementation
    public func scrollToXPosition(_ x: Int32, _ options: WebCore.ScrollPositionChangeOptions) {
        let position = WebCore.ScrollPosition(x, m_scrollPosition.y())
        setScrollPosition(position, options)
    }

    /// Scrolls vertically to the target coordinate with the given options.
    @cxx
    @implementation
    public func scrollToYPosition(_ y: Int32, _ options: WebCore.ScrollPositionChangeOptions) {
        let position = WebCore.ScrollPosition(m_scrollPosition.x(), y)
        setScrollPosition(position, options)
    }

    /// Scrolls to the given scroll position with the specified change options.
    @cxx
    @implementation
    public func setScrollPosition(_ position: WebCore.ScrollPosition, _ options: WebCore.ScrollPositionChangeOptions) {
        _ = scrollToOffset(scrollOffsetFromPositionForSwift(position), options)
    }

    /// Updates the stored scroll position, repaints or syncs composited layers, and notifies observers.
    @cxx
    @implementation
    public func scrollTo(_ position: WebCore.ScrollPosition) {
        let layer = m_layer
        guard let box = layer.renderBox() else {
            return
        }

        let newPosition = position
        if !box.isHTMLMarquee() {
            // Ensure that the dimensions will be computed if they need to be (for overflow:hidden blocks).
            if m_scrollDimensionsDirty {
                computeScrollDimensions()
            }
        }

        if isSameIntPoint(m_scrollPosition, newPosition) && scrollAnimationStatus() == .NotAnimating {
            // FIXME: Nothing guarantees we get a scrollTo() with an unchanged position at the end of a user gesture.
            // The ScrollingCoordinator probably needs to message the main thread when a gesture ends.
            if requiresScrollPositionReconciliation() {
                layer.setNeedsCompositingGeometryUpdate()
                updateCompositingLayersAfterScroll()
            }
            return
        }

        m_scrollPosition = newPosition
        layer.setSelfAndDescendantsNeedPositionUpdate()

        let renderer = layer.renderer()
        let element = renderer.element()
        let view = renderer.view()
        let frameView = view.frameView()
        let frame = renderer.frame()

        if let element {
            element.setSavedLayerScrollPosition(m_scrollPosition)
        }

        // Update the positions of our child layers (if needed as only fixed layers should be impacted by a scroll).
        // We don't update compositing layers, because we need to do a deep update from the compositing ancestor.
        if !frameView.isInRenderTreeLayoutForSwift() {
            // If we're in the middle of layout, we'll just update layers once layout has finished.
            frameView.updateLayerPositionsAfterOverflowScroll(layer)

            if !m_updatingMarqueePosition {
                // Avoid updating compositing layers if, higher on the stack, we're already updating layer
                // positions. Updating layer positions requires a full walk of up-to-date RenderLayers, and
                // in this case we're still updating their positions; we'll update compositing layers later
                // when that completes.
                // usesCompositedScrolling(), which Swift resolves to ScrollableArea's.
                if hasCompositedScrollableOverflow() && layer.isComposited() {
                    layer.setNeedsCompositingGeometryUpdate()

                    // Scroll position can affect the location of a composited descendant (which may be a sibling in z-order),
                    // so trigger a descendant walk from the stacking context.
                    if let paintParent = layer.stackingContext() {
                        paintParent.setDescendantsNeedUpdateBackingAndHierarchyTraversal()
                    }
                }

                updateCompositingLayersAfterScroll()
            }

            // Update regions, scrolling may change the clip of a particular region.
            renderer.document().invalidateRenderingDependentRegions()
            frame.debugPageOverlaysDidLayoutForSwift()
        }

        let repaintContainer = renderer.containerForRepaint().renderer.get()
        // The caret rect needs to be invalidated after scrolling
        frame.setCaretRectNeedsUpdateForSwift()

        let rectForRepaint = layer.cachedClippedOverflowRect().value ?? renderer.clippedOverflowRectForRepaint(repaintContainer)

        var quadForFakeMouseMoveEvent = WebCore.FloatQuad(floatRect(rectForRepaint))
        if let repaintContainer {
            quadForFakeMouseMoveEvent = repaintContainer.localToAbsoluteQuadForSwift(quadForFakeMouseMoveEvent)
        }
        frame.dispatchFakeMouseMoveEventSoonInQuadForSwift(quadForFakeMouseMoveEvent)

        var requiresRepaint = true
        // usesCompositedScrolling(), which Swift resolves to ScrollableArea's.
        if hasCompositedScrollableOverflow() && layer.isComposited() {
            layer.setNeedsCompositingGeometryUpdate()
            layer.setDescendantsNeedUpdateBackingAndHierarchyTraversal()
            guard let backing = layer.backing() else {
                preconditionFailure()
            }
            requiresRepaint = backing.needsRepaintOnCompositedScroll()
        }

        // Just schedule a full repaint of our object.
        if requiresRepaint {
            renderer.repaintUsingContainerForSwift(repaintContainer, rectForRepaint)
            // We also have to repaint any descendant composited layers that have fixed backgrounds.
            layer.compositor().repaintSlowRepaintObjectsScrolledByLayer(layer)
        }

        // Schedule the scroll and scroll-related DOM events.
        if let element {
            setIsAwaitingScrollendForSwift(true)
            element.document().addPendingScrollEventTarget(element, .Scroll)
        }

        if scrollsOverflow() {
            frameView.didChangeScrollOffset()
        }

        if !frameView.isInRenderTreeLayoutForSwift() {
            frameView.viewportContentsChanged()
        }

        frame.renderLayerDidScrollForSwift(layer)
    }

    /// Scrolls this box so the target rectangle becomes visible according to the alignment options.
    @cxx
    @implementation
    public func scrollRectToVisible(_ absoluteRect: WebCore.LayoutRect, _ options: WebCore.ScrollRectToVisibleOptions) -> WebCore.LayoutRect
    {
        let box = requiredRenderBox()

        let scrollingViewport = box.paddingBoxRect()

        var scrollPadding = box.scrollPaddingForViewportRect(scrollingViewport)
        if (scrollPadding.valueAt(.Left) + scrollPadding.valueAt(.Right)).rawValue() > scrollingViewport.width().rawValue() {
            let shrinkFactor =
                scrollingViewport.width().toFloat() / (scrollPadding.valueAt(.Left) + scrollPadding.valueAt(.Right)).toFloat()
            scrollPadding.setLeft(scaledLayoutUnit(scrollPadding.valueAt(.Left), shrinkFactor))
            scrollPadding.setRight(scaledLayoutUnit(scrollPadding.valueAt(.Right), shrinkFactor))
        }

        if (scrollPadding.valueAt(.Top) + scrollPadding.valueAt(.Bottom)).rawValue() > scrollingViewport.height().rawValue() {
            let shrinkFactor =
                scrollingViewport.height().toFloat() / (scrollPadding.valueAt(.Top) + scrollPadding.valueAt(.Bottom)).toFloat()
            scrollPadding.setTop(scaledLayoutUnit(scrollPadding.valueAt(.Top), shrinkFactor))
            scrollPadding.setBottom(scaledLayoutUnit(scrollPadding.valueAt(.Bottom), shrinkFactor))
        }

        var scrollingViewportWithPadding = scrollingViewport
        scrollingViewportWithPadding.contract(scrollPadding)

        let localExposeRect = computeLocalExposeRect(absoluteRect, box)
        var localVisiblityRect = WebCore.RenderLayer.OptionalLayoutRect()
        if let visibilityCheckRect = options.visibilityCheckRect.value {
            localVisiblityRect = WebCore.RenderLayer.OptionalLayoutRect(computeLocalExposeRect(visibilityCheckRect, box))
        }

        var revealRect = getRectToExposeForScrollIntoView(
            scrollingViewportWithPadding,
            localExposeRect,
            options.alignX,
            options.alignY,
            localVisiblityRect
        )
        revealRect.move(
            WebCore.LayoutSize(
                WebCore.LayoutUnit() - scrollingViewportWithPadding.x(),
                WebCore.LayoutUnit() - scrollingViewportWithPadding.y()
            )
        )

        var scrollPositionOptions = WebCore.ScrollPositionChangeOptions.createProgrammatic()
        if !box.frame().autoscrollInProgressForSwift(), let element = box.element(), WebCore.useSmoothScrolling(options.behavior, element) {
            scrollPositionOptions.animated = .Yes
        }

        if let result = updateScrollPositionForScrollIntoView(
            scrollPositionOptions,
            WebCore.toLayoutSize(revealRect.location()),
            localExposeRect
        ) {
            return result
        }

        return absoluteRect
    }

    private func updateScrollPositionForScrollIntoView(
        _ options: WebCore.ScrollPositionChangeOptions,
        _ revealOffset: WebCore.LayoutSize,
        _ localExposeRect: WebCore.LayoutRect
    ) -> WebCore.LayoutRect? {
        let box = requiredRenderBox()

        let clampedScrollOffset = clampScrollOffset(scrollOffset() + WebCore.roundedIntSize(revealOffset))
        if isSameIntPoint(clampedScrollOffset, scrollOffset()) && scrollAnimationStatus() == .NotAnimating {
            return nil
        }

        let oldScrollOffset = scrollOffset()
        let realScrollOffset = scrollToOffset(clampedScrollOffset, options)

        let scrollOffsetDifference = realScrollOffset - oldScrollOffset
        var localExposeRectScrolled = localExposeRect
        localExposeRectScrolled.move(WebCore.LayoutSize(negatedIntSize(scrollOffsetDifference)))
        return WebCore.LayoutRect(box.localToAbsoluteQuadForSwift(WebCore.FloatQuad(floatRect(localExposeRectScrolled))).boundingBox())
    }

    // MARK: Scrollable area sets

    /// Unregisters listeners and destroys scrollbars when the scrollable area is torn down.
    @cxx
    @implementation
    public func clear() {
        // The layer is being destroyed: reading m_layer would retain it.
        let renderer = layerRendererForSwift()
        if m_registeredScrollableArea {
            _ = removeFromFrameViewScrollableAreas()
        }

        if m_isRegisteredForAnimatedScroll {
            removeFromFrameViewAnimatedScrollAreas()
            m_isRegisteredForAnimatedScroll = false
        }

        updateTouchEventListenerForScrolling(false)
        if let element = renderer.element() {
            element.setSavedLayerScrollPosition(m_scrollPosition)
        }

        destroyScrollbar(.Horizontal)
        destroyScrollbar(.Vertical)

        clearScrollCorner()
        clearResizer()
    }

    /// Registers or unregisters this area in the frame view's scrollable area set.
    @cxx
    @implementation
    public func updateScrollableAreaSet(_ hasOverflow: Bool) {
        let renderer = m_layer.renderer()
        let frameView = renderer.view().frameView()

        var isVisibleToHitTest = renderer.visibleToHitTesting(.init())
        if let owner = frameView.frame().ownerElement() {
            let ownerIsVisibleToHitTest = owner.renderer()?.visibleToHitTesting(.init()) ?? false
            isVisibleToHitTest = isVisibleToHitTest && ownerIsVisibleToHitTest
        }

        let needsToBeRegistered = (hasOverflow && isVisibleToHitTest) || scrollAnimationStatus() == .Animating
        var addedOrRemoved = false

        if needsToBeRegistered {
            if !m_registeredScrollableArea {
                addedOrRemoved = addToFrameViewScrollableAreas()
                m_registeredScrollableArea = true
            }
        } else if m_registeredScrollableArea {
            addedOrRemoved = removeFromFrameViewScrollableAreas()
            m_registeredScrollableArea = false
        }

        if addedOrRemoved {
            updateTouchEventListenerForScrolling(needsToBeRegistered)
        }
    }

    private func registerScrollableAreaForAnimatedScroll() {
        if !m_registeredScrollableArea {
            addToFrameViewAnimatedScrollAreas()
            m_isRegisteredForAnimatedScroll = true
        }
    }

    /// Cleans up frame-view registration and updates compositing when an animated scroll finishes.
    @cxx
    @implementation
    public func animatedScrollDidEnd() {
        if m_isRegisteredForAnimatedScroll {
            m_isRegisteredForAnimatedScroll = false
            removeFromFrameViewAnimatedScrollAreas()
        }
    }

    // MARK: Layout

    /// Updates scroll dimensions, snap offsets, and scrollbars from layout before layer positions update.
    @cxx
    @implementation
    public func updateScrollInfoAfterLayoutForScope() -> WebCore.RenderLayerScrollableArea.ScrollInfoAfterLayout {
        guard let box = m_layer.renderBox() else {
            return WebCore.RenderLayerScrollableArea.ScrollInfoAfterLayout()
        }

        m_scrollDimensionsDirty = true
        let originalScrollPosition = scrollPosition()

        computeScrollDimensions()
        m_layer.updateSelfPaintingLayerForScrollableArea()

        // FIXME: Ensure that offsets are also updated in case of programmatic style changes.
        // https://bugs.webkit.org/show_bug.cgi?id=135964
        updateLayerSnapOffsets()

        if !box.isHTMLMarquee() && !rubberBandInProgress() && !userScrollInProgress() {
            // Layout may cause us to be at an invalid scroll position. In this case we need
            // to pull our scroll offsets back to the max (or push them up to the min).
            let scrollOffset = self.scrollOffset()
            if !isSameIntPoint(scrollOffset, minimumScrollOffset()) {
                let clampedScrollOffset = clampScrollOffset(scrollOffset)
                if !isSameIntPoint(clampedScrollOffset, scrollOffset) {
                    _ = scrollToOffset(clampedScrollOffset, .createProgrammatic())
                }
            }
        }

        // List box parts handle the scrollbars by themselves so we have nothing to do.
        if box[.Style].usedAppearance() == .Listbox {
            return WebCore.RenderLayerScrollableArea.ScrollInfoAfterLayout()
        }

        let hadHorizontalScrollbar = hasHorizontalScrollbar()
        let hadVerticalScrollbar = hasVerticalScrollbar()

        let hasHorizontalOverflow = self.hasHorizontalOverflow()
        let hasVerticalOverflow = self.hasVerticalOverflow()

        updateScrollbarPresenceAndState(hasHorizontalOverflow, hasVerticalOverflow)

        // Scrollbars with auto behavior may need to lay out again if scrollbars got added or removed.
        let horizontalAutoScrollbarChanged = box.hasAutoScrollbar(.Horizontal) && (hadHorizontalScrollbar != hasHorizontalScrollbar())
        let verticalAutoScrollbarChanged = box.hasAutoScrollbar(.Vertical) && (hadVerticalScrollbar != hasVerticalScrollbar())

        if horizontalAutoScrollbarChanged || verticalAutoScrollbarChanged {
            if verticalAutoScrollbarChanged && placesVerticalScrollbarOnLeft() {
                computeScrollOrigin()
            }
            m_layer.updateSelfPaintingLayerForScrollableArea()
        }

        var info = WebCore.RenderLayerScrollableArea.ScrollInfoAfterLayout()
        info.originalScrollPosition = originalScrollPosition
        info.needsScrollbarUpdateScope = true
        info.horizontalAutoScrollbarChanged = horizontalAutoScrollbarChanged
        info.verticalAutoScrollbarChanged = verticalAutoScrollbarChanged
        info.hasHorizontalOverflow = hasHorizontalOverflow
        info.hasVerticalOverflow = hasVerticalOverflow
        return info
    }

    // MARK: Scroll corner and resizer painting

    /// Paints the scroll corner into the graphics context when it intersects the damage rect.
    @cxx
    @implementation
    public func paintScrollCorner(
        _ context: WebCore.LentGraphicsContext,
        _ paintOffset: WebCore.IntPoint,
        _ scrollCornerRect: WebCore.IntRect,
        _ damageRect: WebCore.IntRect
    ) {
        var absRect = scrollCornerRect
        absRect.moveBy(paintOffset)
        if !absRect.intersects(damageRect) {
            return
        }

        if context.invalidatingControlTints() {
            updateScrollCornerStyle()
            return
        }

        if scrollCornerForSwift() != nil {
            paintScrollCornerPart(context, WebCore.LayoutPoint(paintOffset), WebCore.LayoutRect(absRect))
            return
        }

        // We don't want to paint a corner if we have overlay scrollbars, since we need
        // to see what is behind it.
        if !hasOverlayScrollbarsForSwift() {
            paintScrollCornerWithTheme(context, absRect)
        }
    }

    /// Paints the resize control into the graphics context when it intersects the damage rect.
    @cxx
    @implementation
    public func paintResizer(
        _ context: WebCore.LentGraphicsContext,
        _ paintOffset: WebCore.LayoutPoint,
        _ resizerRect: WebCore.IntRect,
        _ damageRect: WebCore.LayoutRect
    ) {
        let renderer = m_layer.renderer()
        if !renderer[.Style].hasResize() {
            return
        }

        var resizerAbsRect = WebCore.LayoutRect(resizerRect)
        resizerAbsRect.moveBy(paintOffset)
        if !resizerAbsRect.intersects(damageRect) {
            return
        }

        if context.invalidatingControlTints() {
            updateResizerStyle()
            return
        }

        if resizerForSwift() != nil {
            paintResizerPart(context, paintOffset, resizerAbsRect)
            return
        }

        paintPlatformResizer(context, resizerAbsRect)

        // Draw a frame around the resizer if there are any scrollbars present.
        if !hasOverlayScrollbarsForSwift() && (m_vBar.get() != nil || m_hBar.get() != nil) && !renderer[.Style].scrollbarWidthIsNone() {
            paintPlatformResizerFrame(context, resizerAbsRect)
        }
    }

    // MARK: Scrollbar coordinates

    /// Converts a rectangle or point from scrollbar coordinates to the containing frame view.
    @cxx
    @implementation
    public func convertFromScrollbarToContainingViewInLayer(
        _ scrollbar: borrowing WebCore.Scrollbar,
        _ scrollbarRect: WebCore.IntRect
    ) -> WebCore.IntRect {
        let renderer = m_layer.renderer()
        var rect = scrollbarRect
        rect.move(scrollbarOffset(scrollbar))
        return renderer.view().frameView().convertFromRendererToContainingView(renderer, rect)
    }

    /// Converts a rectangle or point from the containing frame view to scrollbar coordinates.
    @cxx
    @implementation
    public func convertFromContainingViewToScrollbarInLayer(
        _ scrollbar: borrowing WebCore.Scrollbar,
        _ parentRect: WebCore.IntRect
    ) -> WebCore.IntRect {
        let renderer = m_layer.renderer()
        var rect = renderer.view().frameView().convertFromContainingViewToRenderer(renderer, parentRect)
        rect.move(negatedIntSize(scrollbarOffset(scrollbar)))
        return rect
    }

    /// Converts a rectangle or point from scrollbar coordinates to the containing frame view.
    @cxx
    @implementation
    public func convertFromScrollbarToContainingViewInLayer(
        _ scrollbar: borrowing WebCore.Scrollbar,
        _ scrollbarPoint: WebCore.IntPoint
    ) -> WebCore.IntPoint {
        let renderer = m_layer.renderer()
        var point = scrollbarPoint
        point.move(scrollbarOffset(scrollbar))
        return renderer.view().frameView().convertFromRendererToContainingView(renderer, point)
    }

    /// Converts a rectangle or point from the containing frame view to scrollbar coordinates.
    @cxx
    @implementation
    public func convertFromContainingViewToScrollbarInLayer(
        _ scrollbar: borrowing WebCore.Scrollbar,
        _ parentPoint: WebCore.IntPoint
    ) -> WebCore.IntPoint {
        let renderer = m_layer.renderer()
        var point = renderer.view().frameView().convertFromContainingViewToRenderer(renderer, parentPoint)
        point.move(negatedIntSize(scrollbarOffset(scrollbar)))
        return point
    }

    // MARK: Page, frame and style queries

    /// Whether the owning page's focus controller is active.
    @cxx
    @implementation
    public func isActive() -> Bool {
        m_layer.page().focusControllerIsActiveForSwift()
    }

    /// Whether the owning frame is currently handling a wheel event.
    @cxx
    @implementation
    public func isHandlingWheelEvent() -> Bool {
        m_layer.renderer().frame().isHandlingWheelEventForSwift()
    }

    /// Whether the owning renderer and frame view are visible to hit-testing.
    @cxx
    @implementation
    public func isVisibleToHitTesting() -> Bool {
        let renderer = m_layer.renderer()
        let frameView = renderer.view().frameView()
        return renderer.visibleToHitTesting(.init()) && frameView.isVisibleToHitTesting()
    }

    /// The computed horizontal overscroll behavior for this box.
    @cxx
    @implementation
    public func horizontalOverscrollBehavior() -> WebCore.OverscrollBehavior {
        if m_layer.renderBox() != nil {
            return m_layer.renderer()[.Style].overscrollBehaviorX()
        }
        return .Auto
    }

    /// The computed vertical overscroll behavior for this box.
    @cxx
    @implementation
    public func verticalOverscrollBehavior() -> WebCore.OverscrollBehavior {
        if m_layer.renderBox() != nil {
            return m_layer.renderer()[.Style].overscrollBehaviorY()
        }
        return .Auto
    }
}

// IntSize's unary minus. Wraps at INT_MIN, as int negation does in practice.
private func negatedIntSize(_ size: WebCore.IntSize) -> WebCore.IntSize {
    WebCore.IntSize(0 &- size.width(), 0 &- size.height())
}

private func isSameIntPoint(_ a: WebCore.IntPoint, _ b: WebCore.IntPoint) -> Bool {
    a.x() == b.x() && a.y() == b.y()
}

private func isSameIntRect(_ a: WebCore.IntRect, _ b: WebCore.IntRect) -> Bool {
    a.x() == b.x() && a.y() == b.y() && a.width() == b.width() && a.height() == b.height()
}

extension WebCore.RenderLayerScrollableArea {
    /// Clamps and scrolls to the given scroll offset, returning the resulting offset.
    @cxx
    @implementation
    public func scrollToOffset(_ scrollOffset: WebCore.ScrollOffset, _ options: WebCore.ScrollPositionChangeOptions) -> WebCore.ScrollOffset
    {
        let clampedScrollOffset = options.clamping == .Clamped ? clampScrollOffset(scrollOffset) : scrollOffset
        let snappedOffset = WebCore.ceiledIntPoint(
            scrollOffsetAdjustedForSnappingForSwift(WebCore.FloatPoint(clampedScrollOffset), options.snapPointSelectionMethod)
        )
        let snappedPosition = scrollPositionFromOffsetForSwift(snappedOffset)

        // The scrolling tree applies originalScrollDelta without snapping, so send the snapped position instead.
        var adjustedOptions = options
        if !isSameIntPoint(snappedOffset, clampedScrollOffset) {
            adjustedOptions.originalScrollDelta = .init()
        }

        if scrollAnimationStatus() == .Animating {
            // If a smooth scroll animation is already running and the new request is also
            // animated, retarget the running animation to the new destination instead of
            // cancelling it. Cancelling tears the animation down, which prematurely fires a
            // scrollend event at the current intermediate position rather than running to
            // the new destination.
            if options.animated == .Yes && retargetRunningAnimationForSwift(WebCore.FloatPoint(snappedPosition), options.animationCurve) {
                return snappedOffset
            }
            cancelAnimationsForSwift()
            stopAsyncAnimatedScroll()
        }

        if isSameIntPoint(clampedScrollOffset, scrollOffsetForSwift()) {
            return clampedScrollOffset
        }

        let previousScrollType = currentScrollTypeForSwift()
        setCurrentScrollTypeForSwift(options.type)
        defer { setCurrentScrollTypeForSwift(previousScrollType) }
        setCurrentScrollRelativityForSwift(WebCore.scrollRelativityFor(options.snapPointSelectionMethod))

        if options.animated == .Yes {
            registerScrollableAreaForAnimatedScroll()
            scrollToPositionWithAnimationForSwift(WebCore.FloatPoint(snappedPosition), adjustedOptions)
        } else if !requestScrollToPosition(snappedPosition, adjustedOptions) {
            _ = scrollToPositionWithoutAnimationForSwift(WebCore.FloatPoint(snappedPosition), options.clamping)
        }

        return snappedOffset
    }

    // MARK: Scrollbar parts and recursive scrolling

    /// Whether the vertical scrollbar is placed on the left edge of the box.
    @cxx
    @implementation
    public func shouldPlaceVerticalScrollbarOnLeft() -> Bool {
        placesVerticalScrollbarOnLeft()
    }

    private func placesVerticalScrollbarOnLeft() -> Bool {
        m_layer.renderer().shouldPlaceVerticalScrollbarOnLeft()
    }

    /// The scrolling tree node identifier for this scrollable area, if composited.
    @cxx
    @implementation
    public func scrollingNodeID() -> WebCore.OptionalScrollingNodeID {
        layerScrollingNodeID()
    }

    private func layerScrollingNodeID() -> WebCore.OptionalScrollingNodeID {
        guard m_layer.isComposited(), let backing = m_layer.backing() else {
            return .init()
        }

        return backing.scrollingNodeIDForRole(.Scrolling)
    }

    /// Routes a wheel event through the scroll animator for overflow scrolling.
    @cxx
    @implementation
    public func handleWheelEventForScrollingInLayer(
        _ wheelEvent: WebCore.PlatformWheelEvent,
        _ gestureState: WebCore.OptionalWheelScrollGestureState
    ) -> Bool {
        if !scrollableOrRubberbandable() {
            return false
        }

        if usesAsyncScrollingInLayer(), let nodeID = layerScrollingNodeID().value {
            if let scrollingCoordinator = m_layer.page().scrollingCoordinator() {
                let result = scrollingCoordinator.handleWheelEventForScrolling(wheelEvent, nodeID, gestureState)
                if !result.needsMainThreadProcessing() {
                    return result.wasHandled
                }
            }
        }

        return handleWheelEventInBaseScrollableArea(wheelEvent, gestureState)
    }

    /// Updates scrollbars and scroll position after the available content size changes.
    @cxx
    @implementation
    public func availableContentSizeChanged(_ reason: WebCore.RenderLayerScrollableArea.AvailableSizeChangeReason) {
        layerAvailableContentSizeChanged(reason)
    }

    private func layerAvailableContentSizeChanged(_ reason: WebCore.RenderLayerScrollableArea.AvailableSizeChangeReason) {
        notifyBaseAvailableContentSizeChanged(reason)

        if reason == .ScrollbarsChanged {
            setNeedsLayoutForScrollbarsChange()
        }
    }

    private func setNeedsLayoutForScrollbarsChange() {
        let renderer = m_layer.renderer()
        if let renderBlock = renderer.asRenderBlock() {
            renderBlock.setShouldForceRelayoutChildren(true)
        }
        renderer.setNeedsLayout()
    }

    /// Updates scrollbar layout, presence, and composited layers when the scrollbar style changes.
    @cxx
    @implementation
    public func scrollbarStyleChanged(_ newStyle: WebCore.ScrollbarStyle, _ forceUpdate: Bool) {
        // With overlay scroll bars, overflow: scroll behaves like overflow: auto, and layout only adds the scroll bars
        // that are always present after laying out the content.
        updateScrollbarsAfterStyleChange(false, false)

        // The base class would create a scroll animator and a scrollbars controller, which areas without scroll bars
        // don't need, and would then keep.
        if !hasExistingScrollbarsController() {
            setNeedsLayoutForScrollbarsChange()
            return
        }

        notifyBaseScrollbarStyleChanged(newStyle, forceUpdate)
    }

    /// The computed CSS scrollbar-width style for this box.
    @cxx
    @implementation
    public func scrollbarWidthStyle() -> WebCore.ScrollbarWidth {
        layerScrollbarWidthStyle()
    }

    private func layerScrollbarWidthStyle() -> WebCore.ScrollbarWidth {
        if m_layer.renderBox() != nil {
            return WebCore.scrollbarWidth(m_layer.renderer())
        }
        return .Auto
    }

    /// The computed CSS scrollbar-color pair for this box, if specified.
    @cxx
    @implementation
    public func scrollbarColorStyle() -> WebCore.OptionalScrollbarColor {
        if let renderer = m_layer.renderBox() {
            let thumbColor = renderer[.Style].usedScrollbarThumbColor()
            if thumbColor.isValid() {
                var color = WebCore.ScrollbarColor()
                color.thumbColor = thumbColor
                color.trackColor = renderer[.Style].usedScrollbarTrackColor()
                return WebCore.OptionalScrollbarColor(color)
            }
        }

        return .init()
    }

    /// Recomputes scroll-snap offsets from the box's layout and style.
    @cxx
    @implementation
    public func updateSnapOffsets() {
        updateLayerSnapOffsets()
    }

    private func updateLayerSnapOffsets() {
        // FIXME: Extend support beyond HTMLElements.
        guard let enclosingElement = m_layer.enclosingElement(), enclosingElement.isHTMLElement() else {
            return
        }

        guard let box = enclosingElement.renderBox() else {
            return
        }

        if !WebCore.mayHaveScrollSnappedBoxes(box) {
            clearSnapOffsetsForSwift()
            return
        }
        let document = m_layer.renderer().document()
        updateSnapOffsetsForBox(box, box.paddingBoxRect(), document.focusedElement(), document.cssTarget())
    }

    /// Scrolls the box continuously based on pointer distance from the pan-scroll origin.
    @cxx
    @implementation
    public func panScrollFromPoint(_ sourcePoint: WebCore.IntPoint) {
        // We need to check if the last known mouse position is out of the window. When the mouse is out of the window, the position is incoherent
        let lastKnownMousePosition = coherentLastKnownMousePositionForPanScroll()

        var delta = WebCore.IntSize(
            lastKnownMousePosition.x() &- sourcePoint.x(),
            lastKnownMousePosition.y() &- sourcePoint.y()
        )

        let radius = WebCore.ScrollView.noPanScrollRadius
        if delta.width() >= -radius && delta.width() <= radius { // at the center we let the space for the icon
            delta.setWidth(0)
        }
        if delta.height() >= -radius && delta.height() <= radius {
            delta.setHeight(0)
        }

        _ = scrollByRecursivelyImpl(adjustedPanScrollDelta(delta))
    }

    /// Scrolls by the given delta, chaining remaining delta to scrollable ancestors when appropriate.
    @cxx
    @implementation
    public func scrollByRecursivelyInLayer(_ delta: WebCore.IntSize) -> WebCore.RenderLayerScrollableArea.RecursiveScrollResult {
        guard let scrolled = scrollByRecursivelyImpl(delta) else {
            return .init()
        }
        var result = WebCore.RenderLayerScrollableArea.RecursiveScrollResult()
        result.layerHandle = scrolled.layer.ownerHandleValue
        result.scrolledFrameView = scrolled.scrolledFrameView
        return result
    }

    private func scrollByRecursivelyImpl(_ delta: WebCore.IntSize) -> (layer: WebCore.RenderLayer, scrolledFrameView: Bool)? {
        if delta.isZero() {
            return nil
        }

        let renderer = m_layer.renderer()
        let parent = parentRendererOfRenderObject(renderer)
        let restrictedByLineClamp = parent.map { $0[.Style].hasLegacyLineClamp() } ?? false

        if renderer.hasNonVisibleOverflow() && !restrictedByLineClamp {
            let currentOffset = scrollOffsetForSwift()
            let newScrollOffset = WebCore.ScrollOffset(
                currentOffset.x() &+ delta.width(),
                currentOffset.y() &+ delta.height()
            )
            _ = scrollToOffset(newScrollOffset, .createProgrammatic())
            var result: (layer: WebCore.RenderLayer, scrolledFrameView: Bool) = (m_layer, false)

            // If this layer can't do the scroll we ask the next layer up that can scroll to try
            let updatedOffset = scrollOffsetForSwift()
            let remainingScrollOffset = WebCore.IntSize(
                newScrollOffset.x() &- updatedOffset.x(),
                newScrollOffset.y() &- updatedOffset.y()
            )
            if !remainingScrollOffset.isZero() && parent != nil {
                // FIXME: This skips scrollable frames.
                let crossFrame = WebCore.CrossFrameBoundaries(rawValue: true)
                if let enclosingScrollableLayer = m_layer.enclosingScrollableLayer(WebCore.ExcludeSelf, crossFrame),
                    let scrollableArea = enclosingScrollableLayer.scrollableArea(),
                    let ancestorScrolled = scrollableArea.scrollByRecursivelyImpl(remainingScrollOffset)
                {
                    result = ancestorScrolled
                }

                updateFrameAutoscrollRenderer()
            }
            return result
        }

        // If we are here, we were called on a renderer that can be programmatically scrolled, but doesn't
        // have an overflow clip. Which means that it is a document node that can be scrolled.
        renderer.view().frameView().scrollBy(delta)

        // FIXME: If we didn't scroll the whole way, do we want to try looking at the frames ownerElement?
        // https://bugs.webkit.org/show_bug.cgi?id=28237
        return (m_layer, true)
    }

    /// Schedules a scroll rendering update when a scroll animation begins.
    @cxx
    @implementation
    public func didStartScrollAnimation() {
        m_layer.page().scheduleRenderingUpdate(WebCore.RenderingUpdateSteps(.Scroll))
    }

    /// Updates anchor-positioned elements in the view after scrolling.
    @cxx
    @implementation
    public func updateAnchorPositionedAfterScroll() {
        WebCore.Style.AnchorPositionEvaluator.updateScrollAdjustments(m_layer.renderer().view())
    }

    @cxx
    @implementation
    func updateTouchEventListenerForScrolling(_ needsToBeRegistered: Bool) {
        #if ENABLE_IOS_TOUCH_EVENTS
        if needsToBeRegistered && !canUseCompositedScrolling() {
            registerAsTouchEventListenerForScrolling()
        } else {
            // We only need the touch listener for unaccelerated overflow scrolling, so if we became
            // accelerated, remove ourselves as a touch event listener.
            unregisterAsTouchEventListenerForScrolling()
        }
        #else
        _ = needsToBeRegistered
        #endif
    }
}

private func adjustedPanScrollAxisDelta(_ beginningDelta: Int32) -> Int32 {
    // This implemention matches Firefox's.
    // http://mxr.mozilla.org/firefox/source/toolkit/content/widgets/browser.xml#856.
    let speedReducer: Int32 = 12

    var adjustedDelta = beginningDelta / speedReducer
    if adjustedDelta > 1 {
        adjustedDelta = clampToInt32(Double(adjustedDelta) * Double(adjustedDelta).squareRoot()) &- 1
    } else if adjustedDelta < -1 {
        adjustedDelta = clampToInt32(Double(adjustedDelta) * Double(-adjustedDelta).squareRoot()) &+ 1
    }

    return adjustedDelta
}

private func adjustedPanScrollDelta(_ delta: WebCore.IntSize) -> WebCore.IntSize {
    WebCore.IntSize(adjustedPanScrollAxisDelta(delta.width()), adjustedPanScrollAxisDelta(delta.height()))
}
