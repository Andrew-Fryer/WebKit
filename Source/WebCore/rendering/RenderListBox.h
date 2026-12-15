/*
 * This file is part of the select element renderer in WebCore.
 *
 * Copyright (C) 2006-2024 Apple Inc. All rights reserved.
 * Copyright (C) 2014 Google Inc. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1.  Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer. 
 * 2.  Redistributions in binary form must reproduce the above copyright
 *     notice, this list of conditions and the following disclaimer in the
 *     documentation and/or other materials provided with the distribution. 
 * 3.  Neither the name of Apple Inc. ("Apple") nor the names of
 *     its contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission. 
 *
 * THIS SOFTWARE IS PROVIDED BY APPLE AND ITS CONTRIBUTORS "AS IS" AND ANY
 * EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL APPLE OR ITS CONTRIBUTORS BE LIABLE FOR ANY
 * DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
 * ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
 * THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#pragma once

#include "RenderBlockFlow.h"
#include "ScrollableArea.h"

namespace WebCore {

class HTMLOptGroupElement;
class HTMLOptionElement;
class HTMLSelectElement;
class HitTestResultView;

class RenderListBox final : public RenderBlockFlow, public ScrollableArea {
    WTF_MAKE_TZONE_ALLOCATED(RenderListBox);
    WTF_OVERRIDE_DELETE_FOR_CHECKED_PTR(RenderListBox);
public:
    RenderListBox(HTMLSelectElement&, UniqueRef<Style::ComputedStyle>&&);
    virtual ~RenderListBox();

    // CheckedPtr interface
    uint32_t checkedPtrCount() const final { return RenderBlockFlow::checkedPtrCount(); }
    uint32_t checkedPtrCountWithoutThreadCheck() const final { return RenderBlockFlow::checkedPtrCountWithoutThreadCheck(); }
    SWIFT_UNSAFE void incrementCheckedPtrCount() const final { RenderBlockFlow::incrementCheckedPtrCount(); }
    SWIFT_UNSAFE void decrementCheckedPtrCount() const final { RenderBlockFlow::decrementCheckedPtrCount(); }
    SWIFT_UNSAFE void setDidBeginCheckedPtrDeletion() final { RenderBlockFlow::setDidBeginCheckedPtrDeletion(); }

    NODELETE HTMLSelectElement& selectElement() const;

    void selectionChanged();

    void setOptionsChanged(bool changed) { m_optionsChanged = changed; }

    int listIndexAtOffset(LayoutSize) const;
    LayoutRect itemBoundingBoxRect(LayoutPoint, int index) const;

    std::optional<LayoutRect> localBoundsOfOption(const HTMLOptionElement&) const;
    std::optional<LayoutRect> localBoundsOfOptGroup(const HTMLOptGroupElement&) const;

    bool scrollToRevealElementAtListIndex(int index);
    bool listIndexIsVisible(int index);

    unsigned size() const;

    bool scroll(ScrollDirection, ScrollGranularity, unsigned stepCount = 1, Element** stopElement = nullptr, RenderBox* startBox = nullptr, const IntPoint& wheelEventAbsolutePoint = IntPoint()) override;
    std::optional<FrameIdentifier> rootFrameID() const final;

    void scrollDidEnd() final;

    NODELETE bool isScrollableOrRubberbandable() final;

private:
    // FIXME: (rdar://186743273) A static constexpr data member is not imported into Swift, so this is static const.
    static const int itemBlockSpacing = 1;

    bool isVisibleToHitTesting() const final;

    void willBeDestroyed() override;

    void element() const = delete;

    ASCIILiteral renderName() const override { return "RenderListBox"_s; }

    void updateFromElement() override;
    bool hasControlClip() const override { return true; }
    void paintObject(PaintInfo&, const LayoutPoint&) override;
    LayoutRect controlClipRect(const LayoutPoint&) const override;

    bool isPointInOverflowControl(HitTestResult&, const LayoutPoint& locationInContainer, const LayoutPoint& accumulatedOffset) override;

    bool logicalScroll(ScrollLogicalDirection, ScrollGranularity, unsigned stepCount = 1, Element** stopElement = nullptr) override;

    void styleDidChange(Style::Difference, const Style::ComputedStyle* oldStyle) override;

    std::pair<LayoutUnit, LayoutUnit> computeIntrinsicLogicalWidths() const override;
    std::pair<LayoutUnit, LayoutUnit> computeIntrinsicLogicalWidthContributions() override;
    LogicalExtentComputedValues computeLogicalHeight(LayoutUnit logicalHeight, LayoutUnit logicalTop) const override;

    void layout() override;

    bool canBeProgramaticallyScrolled() const override { return true; }
    void autoscroll(const IntPoint&) override;
    void stopAutoscroll() override;

    void panScroll(const IntPoint&) override;

    int verticalScrollbarWidth() const override;
    int horizontalScrollbarHeight() const override;
    int scrollLeft() const override;
    int scrollTop() const override;
    int scrollWidth() const override;
    int scrollHeight() const override;
    void setScrollLeft(int, const ScrollPositionChangeOptions&) override;
    void setScrollTop(int, const ScrollPositionChangeOptions&) override;

    bool nodeAtPoint(const HitTestRequest&, HitTestResult&, const HitTestLocation& locationInContainer, const LayoutPoint& accumulatedOffset, HitTestAction) override;

    // ScrollableArea interface.
    bool hasSteppedScrolling() const final { return true; }

    void setScrollOffset(const ScrollOffset&) final;

    NODELETE ScrollPosition scrollPosition() const final;
    ScrollPosition minimumScrollPosition() const final;
    ScrollPosition maximumScrollPosition() const final;

    void invalidateScrollbarRect(Scrollbar&, const IntRect&) final;
    NODELETE bool isActive() const final;
    bool isScrollCornerVisible() const final { return false; } // We don't support resize on list boxes yet. If we did these would have to change.
    IntRect scrollCornerRect() const final { return IntRect(); }
    void invalidateScrollCornerRect(const IntRect&) final { }
    IntRect convertFromScrollbarToContainingView(const Scrollbar&, const IntRect&) const final;
    IntRect convertFromContainingViewToScrollbar(const Scrollbar&, const IntRect&) const final;
    IntPoint convertFromScrollbarToContainingView(const Scrollbar&, const IntPoint&) const final;
    IntPoint convertFromContainingViewToScrollbar(const Scrollbar&, const IntPoint&) const final;
    NODELETE Scrollbar* verticalScrollbar() const final;
    NODELETE Scrollbar* horizontalScrollbar() const final;
    IntSize contentsSize() const final;
    IntSize visibleSize() const final { return IntSize(borderBoxWidth(), borderBoxHeight()); }
    IntPoint lastKnownMousePositionInView() const final;
    bool isHandlingWheelEvent() const final;
    bool shouldSuspendScrollAnimations() const final;
    NODELETE bool forceUpdateScrollbarsOnMainThreadForPerformanceTesting() const final;

    ScrollableArea* enclosingScrollableArea() const final;
    bool hasScrollableOrRubberbandableAncestor() final;
    IntRect scrollableAreaBoundingBox(bool* = nullptr) const final;
    NODELETE bool mockScrollbarsControllerEnabled() const final;
    void logMockScrollbarsControllerMessage(const String&) const final;
    String debugDescription() const final;
    void didStartScrollAnimation() final;

    bool useDarkAppearance() const final;
    std::optional<ScrollbarStyle> scrollbarStyleOverride() const final;

    // NOTE: This should only be called by the overridden setScrollOffset from ScrollableArea.
    void scrollTo(ScrollPosition);

    using PaintFunction = Function<void(PaintInfo&, const LayoutPoint&, int listItemIndex)>;
    void paintItem(PaintInfo&, const LayoutPoint&, NOESCAPE const PaintFunction&);

    void setHasScrollbar(ScrollbarOrientation);
    Ref<Scrollbar> createScrollbar(ScrollbarOrientation);
    void destroyScrollbar();

    int maximumNumberOfItemsThatFitInPaddingAfterArea() const;

    int numberOfVisibleItemsInPaddingBefore() const;
    int numberOfVisibleItemsInPaddingAfter() const;

    void computeFirstIndexesVisibleInPaddingBeforeAfterAreas();

    LayoutUnit itemLogicalHeight() const;

    enum class ConsiderPadding : bool { No, Yes };
    int numVisibleItems(ConsiderPadding = ConsiderPadding::No) const;
    int numItems() const;
    LayoutUnit listLogicalHeight() const;

    NODELETE float deviceScaleFactor() const final;

    LayoutRect rectForScrollbar(const Scrollbar&) const;

    void paintScrollbar(PaintInfo&, const LayoutPoint&, Scrollbar&);
    void paintItemForeground(PaintInfo&, const LayoutPoint&, int listIndex);
    void paintItemBackground(PaintInfo&, const LayoutPoint&, int listIndex);
    void scrollToRevealSelection();

    NODELETE ScrollbarOrientation scrollbarOrientationForWritingMode() const;

    bool shouldPlaceVerticalScrollbarOnLeft() const final { return RenderBlockFlow::shouldPlaceVerticalScrollbarOnLeft(); }

    int indexOffset() const;

    // Defined in RenderListBox.swift. autoscroll() and panScroll(), which take a const reference, forward to these.
    void performAutoscroll();
    void performPanScroll(IntPoint);

    // Helpers RenderListBox.swift calls.
    // FIXME: (rdar://N) Swift imports the ScrollableArea members that scroll as mutating, which it cannot call on a renderer.
    void scrollToOffsetWithoutAnimationForSwift(ScrollbarOrientation orientation, float offset) { scrollToOffsetWithoutAnimation(orientation, offset); }
    // FIXME: (rdar://N) Swift imports ScrollAnimator as an opaque pointer.
    void setupWheelEventTestMonitorForSwift();
    // FIXME: (rdar://N) Swift cannot protect a Document or Page for a call.
    void addPendingScrollEventForSwift(ScrollEventType);
    // FIXME: (rdar://N) Swift cannot protect a Document or Page for a call.
    void scheduleScrollRenderingUpdateForSwift();
    // FIXME: (rdar://N) Swift does not import LocalFrame::eventHandler().
    IntPoint lastKnownMousePositionForSwift() const;
    // FIXME: (rdar://N) Swift does not import LocalFrame::eventHandler().
    IntPoint lastKnownMousePositionInContentsForSwift() const;
    // FIXME: (rdar://N) Swift does not import the members of ComputedStyle's bases.
    bool fieldSizingIsContentForSwift() const;
    // FIXME: (rdar://N) Swift does not import default arguments.
    FloatPoint localToAbsoluteForSwift() const;

    bool m_optionsChanged { true };
    bool m_scrollToRevealSelectionAfterLayout { false };
    bool m_inAutoscroll { false };
    int m_optionsLogicalWidth { 0 };

    RefPtr<Scrollbar> m_scrollbar;

    // Note: This is based on item index rather than a pixel offset.
    ScrollPosition m_scrollPosition;

    std::optional<int> m_indexOfFirstVisibleItemInsidePaddingBeforeArea;
    std::optional<int> m_indexOfFirstVisibleItemInsidePaddingAfterArea;

} DERIVED_CLASS_SWIFT_SHARED_REFERENCE(.incrementCheckedPtrCount, .decrementCheckedPtrCount) SWIFT_PRIVATE_FILEID("WebCore/RenderListBox.swift");

} // namepace WebCore

// Defined in RenderListBox.swift: overrides that take a C++ reference to a value. Swift cannot implement such a member
// without @unsafe, since C++ callers may change the value through another reference during the call.
WebCore::LayoutRect renderListBoxControlClipRect(const WebCore::RenderListBox& self, WebCore::LayoutPoint additionalOffset);
bool renderListBoxIsPointInOverflowControl(WebCore::RenderListBox& self, WebCore::HitTestResultView, WebCore::LayoutPoint locationInContainer, WebCore::LayoutPoint accumulatedOffset);
void renderListBoxInvalidateScrollbarRect(WebCore::RenderListBox& self, WebCore::Scrollbar&, WebCore::IntRect);
void renderListBoxSetScrollLeft(WebCore::RenderListBox& self, int newLeft);
void renderListBoxSetScrollTop(WebCore::RenderListBox& self, int newTop);

SPECIALIZE_TYPE_TRAITS_BEGIN(WebCore::RenderListBox)
    static bool isType(const WebCore::RenderObject& renderer) { return renderer.isRenderListBox(); }
    static bool isType(const WebCore::ScrollableArea& area) { return area.isListBox(); }
SPECIALIZE_TYPE_TRAITS_END()
