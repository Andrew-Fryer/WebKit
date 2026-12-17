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
// THIS SOFTWARE IS PROVIDED BY APPLE INC. ``AS IS'' AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE INC. OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
// EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
// PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
// OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

internal import Synchronization
internal import WebCore_Private.Core.FormControlsBoundaryTypesInlines
internal import WebCore_Private.Core.HTMLElement
internal import WebCore_Private.Core.HTMLOptGroupElement
internal import WebCore_Private.Core.HTMLOptionElement
internal import WebCore_Private.Core.HTMLSelectElement
internal import WebCore_Private.Core.HitTestLocation
internal import WebCore_Private.Core.HitTestRequest
internal import WebCore_Private.Core.HitTestResult
internal import WebCore_Private.Core.IntPoint
internal import WebCore_Private.Core.IntRect
internal import WebCore_Private.Core.IntSize
internal import WebCore_Private.Core.LayoutPoint
internal import WebCore_Private.Core.LayoutRect
internal import WebCore_Private.Core.LayoutSize
internal import WebCore_Private.Core.LayoutUnit
internal import WebCore_Private.Core.Node
internal import WebCore_Private.Core.Page
internal import WebCore_Private.Core.PaintInfo
internal import WebCore_Private.Core.RenderBox
internal import WebCore_Private.Core.RenderFlexibleBox
internal import WebCore_Private.Core.RenderListBox
internal import WebCore_Private.Core.ScrollableArea
internal import WebCore_Private.Core.Scrollbar

// The last mouse position seen inside the window, for panScroll().
private let panScrollPreviousMousePosition = Mutex(WebCore.IntPoint())

// Holds a +1 Ref on an HTMLSelectElement across DOM-mutating or event-dispatching calls.
@inline(never)
private func withProtectedElement(
    _ element: consuming WebCore.HTMLSelectElement,
    _ body: (WebCore.HTMLSelectElement) -> Void
) {
    withExtendedLifetime(element) {
        body(element)
    }
}

extension WebCore.RenderListBox {
    // Default size when the multiple attribute is present but size attribute is absent.
    private static let defaultSize: UInt32 = 4

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func selectionChanged() {
        repaint()
        if !m_inAutoscroll {
            if m_optionsChanged || needsLayout() {
                m_scrollToRevealSelectionAfterLayout = true
            } else {
                scrollToRevealSelection()
            }
        }
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func scrollToRevealSelection() {
        m_scrollToRevealSelectionAfterLayout = false

        let firstIndex = selectElement().activeSelectionStartListIndex()
        if firstIndex >= 0 && !listIndexIsVisible(selectElement().activeSelectionEndListIndex()) {
            _ = scrollToRevealElementAtListIndex(firstIndex)
        }
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func itemBoundingBoxRect(_ additionalOffset: WebCore.LayoutPoint, _ index: Int32) -> WebCore.LayoutRect {
        var x = additionalOffset.x() + borderLeft() + paddingLeft()
        let y = additionalOffset.y() + borderTop() + paddingTop()

        if let vBar = verticalScrollbar(), shouldPlaceVerticalScrollbarOnLeft() {
            x += WebCore.LayoutUnit(vBar.occupiedWidth())
        }

        var itemOffset = itemLogicalHeight() * (index &- indexOffset())
        if writingMode().isBlockFlipped() {
            itemOffset = contentBoxLogicalHeight() - itemLogicalHeight() - itemOffset
        }

        // FIXME: (rdar://N) Swift binds a member call to the furthest C++ base's member, not the nearest override.
        if writingMode().isVertical() {
            return WebCore.LayoutRect(x + itemOffset, y, itemLogicalHeight(), (self as WebCore.RenderBox).contentBoxHeight())
        }

        return WebCore.LayoutRect(x, y + itemOffset, (self as WebCore.RenderBox).contentBoxWidth(), itemLogicalHeight())
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func localBoundsOfOption(_ optionElement: borrowing WebCore.HTMLOptionElement) -> FormControlsOptionalLayoutRect {
        guard let rowIndex = optionRowIndex(optionElement) else {
            return FormControlsOptionalLayoutRect()
        }
        return FormControlsOptionalLayoutRect(itemBoundingBoxRect(WebCore.LayoutPoint(), rowIndex))
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func localBoundsOfOptGroup(_ optGroupElement: borrowing WebCore.HTMLOptGroupElement) -> FormControlsOptionalLayoutRect {
        let select = selectElement()
        guard let owner = optGroupElement.ownerSelectElement(), owner.isSameNode(select) else {
            return FormControlsOptionalLayoutRect()
        }

        let optGroup = copy optGroupElement
        var boundingBox: WebCore.LayoutRect? = nil
        for rowIndex in 0..<WebCore.formControlsListItemCount(select) {
            let item = WebCore.formControlsListItem(select, rowIndex)
            if var box = boundingBox {
                if !item.isDescendantOf(optGroup) {
                    break
                }
                box.setHeight(box.height() + itemBoundingBoxRect(WebCore.LayoutPoint(), rowIndex).height())
                boundingBox = box
            } else if item.isSameNode(optGroup) {
                boundingBox = itemBoundingBoxRect(WebCore.LayoutPoint(), rowIndex)
            }
        }

        guard let box = boundingBox else {
            return FormControlsOptionalLayoutRect()
        }
        return FormControlsOptionalLayoutRect(box)
    }

    private func optionRowIndex(_ optionElement: WebCore.HTMLOptionElement) -> Int32? {
        // We can't use optionElement.index(), because it doesn't account for optgroup items.
        let select = selectElement()
        for rowIndex in 0..<WebCore.formControlsListItemCount(select)
        where WebCore.formControlsListItem(select, rowIndex).isSameNode(optionElement) {
            return rowIndex
        }
        return nil
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func numItems() -> Int32 {
        WebCore.formControlsListItemCount(selectElement())
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func listLogicalHeight() -> WebCore.LayoutUnit {
        itemLogicalHeight() * numItems() - WebCore.LayoutUnit(Self.itemBlockSpacing)
    }

    @cxx
    @implementation
    override func computeLogicalHeight(
        _ unusedLogicalHeight: WebCore.LayoutUnit,
        _ logicalTop: WebCore.LayoutUnit
    ) -> WebCore.RenderBox.LogicalExtentComputedValues {
        var logicalHeight = itemLogicalHeight() * size() - WebCore.LayoutUnit(Self.itemBlockSpacing)

        if shouldApplySizeContainment(),
            let explicitIntrinsicHeight = Optional(fromCxx: explicitIntrinsicInnerLogicalHeight())
        {
            logicalHeight = explicitIntrinsicHeight
        }

        if let flexContainer = WebCore.dynamicDowncastRenderFlexibleBox((self as WebCore.RenderObject).parent()) {
            flexContainer.setFlexItemContentLogicalHeightFromLayout(self, logicalHeight)
        }
        logicalHeight += writingMode().isHorizontal() ? verticalBorderAndPaddingExtent() : horizontalBorderAndPaddingExtent()
        return super.computeLogicalHeight(logicalHeight, logicalTop)
    }
}

extension WebCore.RenderListBox {
    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func listIndexAtOffset(_ offset: WebCore.LayoutSize) -> Int32 {
        if numItems() == 0 {
            return -1
        }

        let scrollbarHeight: Int32 =
            if let hBar = horizontalScrollbar() {
                hBar.height()
            } else {
                0
            }

        if offset.height() < borderTop()
            || offset.height() > borderBoxHeight() - borderBottom() - WebCore.LayoutUnit(scrollbarHeight)
        {
            return -1
        }

        let scrollbarWidth: Int32 =
            if let vBar = verticalScrollbar() {
                vBar.width()
            } else {
                0
            }

        if shouldPlaceVerticalScrollbarOnLeft()
            && (offset.width() < borderLeft() + paddingLeft() + WebCore.LayoutUnit(scrollbarWidth)
                || offset.width() > borderBoxWidth() - borderRight() - paddingRight())
        {
            return -1
        }
        if !shouldPlaceVerticalScrollbarOnLeft()
            && (offset.width() < borderLeft() + paddingLeft()
                || offset.width() > borderBoxWidth() - borderRight() - paddingRight() - WebCore.LayoutUnit(scrollbarWidth))
        {
            return -1
        }

        let offsetLogicalHeight = writingMode().isHorizontal() ? offset.height() : offset.width()

        let blockOffset =
            writingMode().isBlockFlipped()
            ? logicalHeight() - borderAndPaddingBefore() - offsetLogicalHeight
            : offsetLogicalHeight - borderAndPaddingBefore()
        let newOffset = (blockOffset / itemLogicalHeight() + WebCore.LayoutUnit(indexOffset())).toInt()

        return newOffset < numItems() ? newOffset : -1
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func stopAutoscroll() {
        if selectElement().isDisabledFormControl() {
            return
        }

        withProtectedElement(selectElement()) {
            $0.handleListBoxMouseRelease()
        }
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func scrollToRevealElementAtListIndex(_ index: Int32) -> Bool {
        if index < 0 || index >= numItems() || listIndexIsVisible(index) {
            return false
        }

        let newOffset = index < indexOffset() ? index : index &- numVisibleItems(.No) &+ 1
        scrollToPosition(writingMode().isBlockFlipped() ? 0 &- newOffset : newOffset)
        return true
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func listIndexIsVisible(_ index: Int32) -> Bool {
        let firstIndex = Optional(fromCxx: m_indexOfFirstVisibleItemInsidePaddingBeforeArea) ?? indexOffset()
        let endIndex: Int32
        if let afterIndex = Optional(fromCxx: m_indexOfFirstVisibleItemInsidePaddingAfterArea) {
            endIndex = afterIndex &+ numberOfVisibleItemsInPaddingAfter()
        } else {
            endIndex = indexOffset() &+ numVisibleItems(.No)
        }

        return index >= firstIndex && index < endIndex
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func indexOffset() -> Int32 {
        let scrollPosition = writingMode().isHorizontal() ? m_scrollPosition : m_scrollPosition.transposedPoint()
        return abs(scrollPosition.y())
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func scrollPosition() -> WebCore.ScrollPosition {
        m_scrollPosition
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func maximumScrollPosition() -> WebCore.ScrollPosition {
        let offset = WebCore.IntPoint(0, numItems() &- numVisibleItems(.No))
        let maximumScrollOffset = writingMode().isHorizontal() ? offset : offset.transposedPoint()
        return scrollPositionFromOffset(maximumScrollOffset)
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func scrollTo(_ position: WebCore.ScrollPosition) {
        if position.x() == m_scrollPosition.x() && position.y() == m_scrollPosition.y() {
            return
        }

        m_scrollPosition = position

        computeFirstIndexesVisibleInPaddingBeforeAfterAreas()

        repaint()
        addPendingScrollEventForSwift(.Scroll)
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func computeFirstIndexesVisibleInPaddingBeforeAfterAreas() {
        var before = FormControlsOptionalInt()
        var after = FormControlsOptionalInt()

        let maximumNumberOfItemsThatFitInPaddingBeforeArea = (paddingBefore() / itemLogicalHeight()).toInt()
        if maximumNumberOfItemsThatFitInPaddingBeforeArea != 0 {
            if indexOffset() != 0 {
                before = FormControlsOptionalInt(max(0, indexOffset() &- maximumNumberOfItemsThatFitInPaddingBeforeArea))
            }
        }

        if maximumNumberOfItemsThatFitInPaddingAfterArea() != 0 {
            let visible = numVisibleItems(.No)
            if numItems() > indexOffset() &+ visible {
                after = FormControlsOptionalInt(indexOffset() &+ visible)
            }
        }

        m_indexOfFirstVisibleItemInsidePaddingBeforeArea = before
        m_indexOfFirstVisibleItemInsidePaddingAfterArea = after
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func scrollWidth() -> Int32 {
        scrollWidthValue()
    }

    // FIXME: (rdar://N) Swift binds a member call to the furthest C++ base's member, not the nearest override.
    fileprivate func scrollWidthValue() -> Int32 {
        // FIXME: We ignore padding in the vertical direction as far as these values are concerned, since that's
        // how the control currently paints.
        if writingMode().isHorizontal() {
            return (self as WebCore.RenderBox).paddingBoxWidth().round()
        }

        return max((self as WebCore.RenderBox).paddingBoxWidth(), listLogicalHeight()).round()
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func scrollHeight() -> Int32 {
        scrollHeightValue()
    }

    // FIXME: (rdar://N) Swift binds a member call to the furthest C++ base's member, not the nearest override.
    fileprivate func scrollHeightValue() -> Int32 {
        if writingMode().isHorizontal() {
            return max((self as WebCore.RenderBox).paddingBoxHeight(), listLogicalHeight()).round()
        }

        return (self as WebCore.RenderBox).paddingBoxHeight().round()
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func scrollLeft() -> Int32 {
        if writingMode().isHorizontal() {
            return 0
        }
        return logicalScrollTop()
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func scrollTop() -> Int32 {
        if writingMode().isHorizontal() {
            return logicalScrollTop()
        }
        return 0
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func isActive() -> Bool {
        page().focusControllerIsActiveForSwift()
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func didStartScrollAnimation() {
        scheduleScrollRenderingUpdateForSwift()
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    func size() -> UInt32 {
        if self.fieldSizingIsContentForSwift() {
            return UInt32(truncatingIfNeeded: numItems())
        }
        let specifiedSize = selectElement().size()
        if specifiedSize >= 1 {
            return specifiedSize
        }
        return Self.defaultSize
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    func contentsSize() -> WebCore.IntSize {
        WebCore.IntSize(scrollWidthValue(), scrollHeightValue())
    }

    fileprivate func scrollToward(_ destination: WebCore.IntPoint) -> Int32 {
        // FIXME: This doesn't work correctly with transforms.
        let absPos = self.localToAbsoluteForSwift()
        let positionOffset = WebCore.roundedIntSize(
            WebCore.FloatSize(Float(destination.x()) - absPos.x(), Float(destination.y()) - absPos.y())
        )
        let positionOffsetLogicalHeight = WebCore.LayoutUnit(
            writingMode().isHorizontal() ? positionOffset.height() : positionOffset.width()
        )

        let rows = numVisibleItems(.No)
        let offset = indexOffset()

        if writingMode().isBlockFlipped() {
            if positionOffsetLogicalHeight < borderAndPaddingAfter()
                && scrollToRevealElementAtListIndex(offset &+ rows)
            {
                return offset &+ rows &- 1
            }
            if positionOffsetLogicalHeight > (logicalHeight() - borderAndPaddingBefore())
                && scrollToRevealElementAtListIndex(offset &- 1)
            {
                return offset &- 1
            }
        } else {
            if positionOffsetLogicalHeight < borderAndPaddingBefore()
                && scrollToRevealElementAtListIndex(offset &- 1)
            {
                return offset &- 1
            }
            if positionOffsetLogicalHeight > (logicalHeight() - borderAndPaddingAfter())
                && scrollToRevealElementAtListIndex(offset &+ rows)
            {
                return offset &+ rows &- 1
            }
        }

        return listIndexAtOffset(WebCore.LayoutSize(positionOffset))
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func performAutoscroll() {
        let pos = lastKnownMousePositionInContentsForSwift()
        let endIndex = scrollToward(pos)
        if selectElement().isDisabledFormControl() {
            return
        }
        if endIndex >= 0 {
            m_inAutoscroll = true
            withProtectedElement(selectElement()) {
                $0.updateListBoxSelectionForDrag(endIndex)
            }
            m_inAutoscroll = false
        }
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func performPanScroll(_ panStartMousePosition: WebCore.IntPoint) {
        // FIXME: This does not support vertical writing mode or flipped block directions.
        let maxSpeed: Int32 = 20
        let iconRadius: Int32 = 7
        let speedReducer: Int32 = 4

        // FIXME: This doesn't work correctly with transforms.
        var absOffset = localToAbsoluteForSwift()

        var lastKnownMousePosition = lastKnownMousePositionForSwift()
        // We need to check if the last known mouse position is out of the window. When the mouse is out of the window, the position is incoherent
        if lastKnownMousePosition.y() < 0 {
            lastKnownMousePosition = panScrollPreviousMousePosition.withLock { $0 }
        } else {
            let position = lastKnownMousePosition
            panScrollPreviousMousePosition.withLock { $0 = position }
        }

        var yDelta = lastKnownMousePosition.y() &- panStartMousePosition.y()

        // If the point is too far from the center we limit the speed
        yDelta = max(min(yDelta, maxSpeed), -maxSpeed)

        if abs(yDelta) < iconRadius { // at the center we let the space for the icon
            return
        }

        if yDelta > 0 {
            absOffset.move(0, listLogicalHeight().toFloat())
        } else if yDelta < 0 {
            yDelta -= 1
        }

        // Let's attenuate the speed
        yDelta /= speedReducer

        var scrollPoint = WebCore.IntPoint(0, 0)
        let scrollY = absOffset.y() + Float(yDelta)
        if scrollY.isNaN {
            scrollPoint.setY(0)
        } else if scrollY >= Float(Int32.max) {
            scrollPoint.setY(Int32.max)
        } else if scrollY < Float(Int32.min) {
            scrollPoint.setY(Int32.min)
        } else {
            scrollPoint.setY(Int32(scrollY))
        }
        let newOffset = scrollToward(scrollPoint)
        if newOffset < 0 {
            return
        }

        m_inAutoscroll = true
        withProtectedElement(selectElement()) {
            $0.updateListBoxSelection(!$0.multiple())
        }
        m_inAutoscroll = false
    }

    fileprivate func logicalScrollTop() -> Int32 {
        let logicalTop = (itemLogicalHeight() * indexOffset()).toInt()
        return writingMode().isBlockFlipped() ? logicalTop &* -1 : logicalTop
    }

    fileprivate func scrollToPosition(_ positionIndex: Int32) {
        let orientation = scrollbarOrientationForWritingMode()
        let scrollOrigin = currentScrollOrigin

        let offsetIndex = positionIndex &+ (orientation == .Vertical ? scrollOrigin.y() : scrollOrigin.x())

        scrollToOffsetWithoutAnimationForSwift(orientation, Float(offsetIndex))
    }

    // The scroll origin, copied out of this list box.
    // C++: RenderListBox.cpp:950, auto scrollOrigin = this->scrollOrigin();
    private var currentScrollOrigin: WebCore.IntPoint {
        // Safety: scrollOrigin() returns a reference into self, which the caller holds, and the point is copied here.
        #if compiler(>=6.2) && hasFeature(ImportUnsafeCxxMethodsAsAlwaysUnsafe)
        unsafe scrollOrigin().pointee
        #else
        unsafe __scrollOriginUnsafe().pointee
        #endif
    }

    fileprivate func setLogicalScrollTop(_ newLogicalScrollTop: Int32) {
        let isFlipped = writingMode().isBlockFlipped()

        let newTop = isFlipped ? newLogicalScrollTop &* -1 : newLogicalScrollTop

        var index = (WebCore.LayoutUnit(newTop) / itemLogicalHeight()).toInt()
        index = min(max(index, 0), max(0, numItems() &- 1))
        if index == indexOffset() {
            return
        }

        if isFlipped {
            index = index &* -1
        }

        setupWheelEventTestMonitorForSwift()
        scrollToPosition(index)
    }
}

// swift-format-ignore: AllPublicDeclarationsHaveDocumentation
@cxx
@implementation
public func renderListBoxIsPointInOverflowControl(
    _ self: WebCore.RenderListBox,
    _ result: WebCore.HitTestResultView,
    _ locationInContainer: WebCore.LayoutPoint,
    _ accumulatedOffset: WebCore.LayoutPoint
) -> Bool {
    guard let activeScrollbar = self.verticalScrollbar() ?? self.horizontalScrollbar(),
        activeScrollbar.shouldParticipateInHitTesting()
    else {
        return false
    }

    var scrollbarRect = listBoxRectForScrollbar(self, activeScrollbar)
    scrollbarRect.moveBy(accumulatedOffset)

    if !scrollbarRect.contains(locationInContainer) {
        return false
    }

    result.pointee.setScrollbarForSwift(activeScrollbar)
    return true
}

// swift-format-ignore: AllPublicDeclarationsHaveDocumentation
@cxx
@implementation
public func renderListBoxControlClipRect(
    _ self: borrowing WebCore.RenderListBox,
    _ additionalOffset: WebCore.LayoutPoint
) -> WebCore.LayoutRect {
    // Clip against the padding box, to give <option>s and overlay scrollbar some extra space to get painted.
    var clipRect = self.paddingBoxRect()
    clipRect.moveBy(additionalOffset)
    return clipRect
}

extension WebCore.RenderListBox {
    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func rectForScrollbar(_ scrollbar: borrowing WebCore.Scrollbar) -> WebCore.LayoutRect {
        listBoxRectForScrollbar(self, scrollbar)
    }
}

// FIXME: (rdar://N) Swift cannot call a private member it implements: "'rectForScrollbar' is inaccessible due to '@_spi' protection level".
private func listBoxRectForScrollbar(
    _ self: borrowing WebCore.RenderListBox,
    _ scrollbar: borrowing WebCore.Scrollbar
) -> WebCore.LayoutRect {
    let left: WebCore.LayoutUnit
    let top: WebCore.LayoutUnit
    let width: WebCore.LayoutUnit
    let height: WebCore.LayoutUnit

    if scrollbar.orientation() == .Vertical {
        left =
            self.shouldPlaceVerticalScrollbarOnLeft()
            ? self.borderLeft() : self.borderBoxWidth() - self.borderRight() - WebCore.LayoutUnit(scrollbar.width())
        top = self.borderTop()
        width = WebCore.LayoutUnit(scrollbar.width())
        height = self.borderBoxHeight() - self.verticalBorderExtent()
    } else {
        left = self.borderLeft()
        top = self.borderBoxHeight() - self.borderBottom() - WebCore.LayoutUnit(scrollbar.height())
        width = self.borderBoxWidth() - self.horizontalBorderExtent()
        height = WebCore.LayoutUnit(scrollbar.height())
    }

    return WebCore.LayoutRect(left, top, width, height)
}

// swift-format-ignore: AllPublicDeclarationsHaveDocumentation
@cxx
@implementation
public func renderListBoxInvalidateScrollbarRect(
    _ self: WebCore.RenderListBox,
    _ scrollbar: WebCore.Scrollbar,
    _ rect: WebCore.IntRect
) {
    var scrollRect = rect
    let scrollbarLocation = listBoxRectForScrollbar(self, scrollbar).location()
    scrollRect.move(scrollbarLocation.x().toInt(), scrollbarLocation.y().toInt())
    let shouldClipToLayer = true
    self.repaintRectangle(WebCore.LayoutRect(scrollRect), shouldClipToLayer)
}

// swift-format-ignore: AllPublicDeclarationsHaveDocumentation
@cxx
@implementation
public func renderListBoxSetScrollLeft(_ self: WebCore.RenderListBox, _ newLeft: Int32) {
    if self.writingMode().isHorizontal() {
        return
    }

    self.setLogicalScrollTop(newLeft)
}

// swift-format-ignore: AllPublicDeclarationsHaveDocumentation
@cxx
@implementation
public func renderListBoxSetScrollTop(_ self: WebCore.RenderListBox, _ newTop: Int32) {
    if !self.writingMode().isHorizontal() {
        return
    }

    self.setLogicalScrollTop(newTop)
}
