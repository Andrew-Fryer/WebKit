/*
 * Copyright (C) 2006-2024 Apple Inc. All rights reserved.
 * Copyright (C) 2014 Google Inc. All rights reserved.
 *               2009 Torch Mobile Inc. All rights reserved. (http://www.torchmobile.com/)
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

#include "config.h"
#include "RenderListBox.h"

#include <wtf/Borrow.h>
#include "CSSFontSelector.h"
#include "DocumentInlines.h"
#include "DocumentView.h"
#include "EventHandler.h"
#include "FocusController.h"
#include "FontCascadeInlines.h"
#include "FrameSelection.h"
#include "GraphicsContext.h"
#include "HTMLNames.h"
#include "HTMLOptionElement.h"
#include "HTMLOptGroupElement.h"
#include "HTMLSelectElement.h"
#include "HitTestResult.h"
#include "LocalFrame.h"
#include "LocalFrameView.h"
#include "NodeRenderStyle.h"
#include "Page.h"
#include "PaintInfo.h"
#include "RenderBoxInlines.h"
#include "RenderBoxModelObjectInlines.h"
#include "RenderElementInlines.h"
#include "RenderElementStyleInlines.h"
#include "RenderFlexibleBox.h"
#include "RenderLayer.h"
#include "RenderLayerScrollableArea.h"
#include "RenderLayoutState.h"
#include "RenderObjectInlines.h"
#include "RenderScrollbar.h"
#include "RenderText.h"
#include "RenderTheme.h"
#include "RenderView.h"
#include "ScrollAnimator.h"
#include "Scrollbar.h"
#include "ScrollbarTheme.h"
#include "Settings.h"
#include "SpatialNavigation.h"
#include "StylePrimitiveNumericTypes+Evaluation.h"
#include "StyleResolver.h"
#include "StyleTreeResolver.h"
#include "UnicodeBidi.h"
#include "WheelEventTestMonitor.h"
#include <JavaScriptCore/ConsoleTypes.h>
#include <math.h>
#include <wtf/StackStats.h>
#include <wtf/TZoneMallocInlines.h>
#include <wtf/text/MakeString.h>

namespace WebCore {

using namespace HTMLNames;

WTF_MAKE_TZONE_ALLOCATED_IMPL(RenderListBox);
 
const int optionsSpacingInlineStart = 2;

RenderListBox::RenderListBox(HTMLSelectElement& element, UniqueRef<Style::ComputedStyle>&& style)
    : RenderBlockFlow(Type::ListBox, element, WTF::move(style))
{
    protect(view().frameView())->addScrollableArea(this);
    protect(document())->setMayHaveListBoxes();
}

// Do not add any code in below destructor. Add it to willBeDestroyed() instead.
RenderListBox::~RenderListBox() = default;

void RenderListBox::willBeDestroyed()
{
    destroyScrollbar();
    protect(view().frameView())->removeScrollableArea(this);
    RenderBlockFlow::willBeDestroyed();
}

NODELETE HTMLSelectElement& RenderListBox::selectElement() const
{
    return downcast<HTMLSelectElement>(nodeForNonAnonymous());
}

static FontCascade bolder(Document& document, const FontCascade& font)
{
    auto description = font.fontDescription();
    description.setWeight(description.bolderWeight());
    FontCascade result(WTF::move(description), font);
    result.update(&document.fontSelector());
    return result;
}

void RenderListBox::updateFromElement()
{
    if (m_optionsChanged) {
        float logicalWidth = 0;
        CheckedRef style = this->style();
        std::optional<FontCascade> boldFont;
        for (auto& element : protect(selectElement())->listItems()) {
            String text;
            bool isGroupLabel = false;
            if (RefPtr optionElement = dynamicDowncast<HTMLOptionElement>(element.get()))
                text = optionElement->textIndentedToRespectGroupLabel();
            else if (RefPtr optGroupElement = dynamicDowncast<HTMLOptGroupElement>(element.get())) {
                text = optGroupElement->groupLabelText();
                isGroupLabel = true;
            }
            if (text.isEmpty())
                continue;
            if (isGroupLabel && !boldFont) {
                FontCascade bolderFont = bolder(protect(document()), protect(style->fontCascade()));
                boldFont = WTF::move(bolderFont);
            }
            CheckedRef font = isGroupLabel ? *boldFont : style->fontCascade();
            text = applyTextTransform(style, text);
            auto textRun = constructTextRun(text, style, ExpansionBehavior::allowRightOnly());
            logicalWidth = std::max(logicalWidth, font->width(textRun));
        }
        // FIXME: Is ceiling right here, or should we be doing some kind of rounding instead?
        m_optionsLogicalWidth = static_cast<int>(std::ceil(logicalWidth));
        m_optionsChanged = false;

        setHasScrollbar(scrollbarOrientationForWritingMode());

        computeFirstIndexesVisibleInPaddingBeforeAfterAreas();

        setNeedsLayoutAndInvalidateContentLogicalWidths();
    }
}

void RenderListBox::layout()
{
    StackStats::LayoutCheckPoint layoutCheckPoint;
    RenderBlockFlow::layout();

    if (m_scrollbar) {
        bool enabled = numVisibleItems() < numItems();
        protect(m_scrollbar)->setEnabled(enabled);
        m_scrollbar->setSteps(1, std::max(1, numVisibleItems() - 1), itemLogicalHeight());
        protect(m_scrollbar)->setProportion(numVisibleItems(), numItems());
        if (!enabled) {
            scrollToOffsetWithoutAnimation(m_scrollbar->orientation(), 0);
            m_scrollPosition = { };
        }

        if (writingMode().isBlockFlipped()) {
            auto scrollOrigin = IntPoint(0, numItems() - numVisibleItems());
            if (m_scrollbar->orientation() == ScrollbarOrientation::Horizontal)
                scrollOrigin = scrollOrigin.transposedPoint();
            setScrollOrigin(scrollOrigin);
            protect(m_scrollbar)->offsetDidChange();
        } else
            setScrollOrigin(IntPoint());
    }

    if (m_scrollToRevealSelectionAfterLayout) {
        LayoutStateDisabler layoutStateDisabler(protect(view().frameView().layoutContext()));
        scrollToRevealSelection();
    }
}

void RenderListBox::styleDidChange(Style::Difference diff, const Style::ComputedStyle* oldStyle)
{
    RenderBlockFlow::styleDidChange(diff, oldStyle);

    if (oldStyle && oldStyle->writingMode() != style().writingMode()) {
        if (m_scrollbar)
            setHasScrollbar(scrollbarOrientationForWritingMode());
    }
}

std::pair<LayoutUnit, LayoutUnit> RenderListBox::computeIntrinsicLogicalWidths() const
{
    auto minLogicalWidth = LayoutUnit { };
    auto maxLogicalWidth = LayoutUnit { };

    if (shouldApplySizeOrInlineSizeContainment()) {
        if (auto logicalWidth = explicitIntrinsicInnerLogicalWidth())
            maxLogicalWidth = logicalWidth.value();
        else
            maxLogicalWidth = 2 * optionsSpacingInlineStart;
    } else
        maxLogicalWidth = 2 * optionsSpacingInlineStart + m_optionsLogicalWidth;

    if (m_scrollbar)
        maxLogicalWidth += m_scrollbar->orientation() == ScrollbarOrientation::Vertical ? protect(m_scrollbar)->width() : protect(m_scrollbar)->height();

    auto& logicalWidth = style().logicalWidth();
    if (logicalWidth.isCalculated())
        minLogicalWidth = std::max(0_lu, Style::evaluate<LayoutUnit>(logicalWidth, 0_lu, style().usedZoomForLength()));
    else if (!logicalWidth.isPercent())
        minLogicalWidth = maxLogicalWidth;

    return { minLogicalWidth, maxLogicalWidth };
}

std::pair<LayoutUnit, LayoutUnit> RenderListBox::computeIntrinsicLogicalWidthContributions()
{
    // Nested style recal do not fire post recal callbacks. see webkit.org/b/153767
    ASSERT(!m_optionsChanged || Style::postResolutionCallbacksAreSuspended());

    if (auto fixedLogicalWidth = style().logicalWidth().tryFixed(); fixedLogicalWidth && fixedLogicalWidth->isPositive()) {
        auto logicalWidth = adjustContentBoxLogicalWidthForBoxSizing(style().logicalWidth(), LayoutUnit { fixedLogicalWidth->resolveZoom(style().usedZoomForLength()) }, 0_lu);
        return { logicalWidth, logicalWidth };
    }

    auto [minContentLogicalWidth, maxContentLogicalWidth] = computeIntrinsicLogicalWidths();
    auto& logicalWidth = style().logicalWidth();
    if (logicalWidth.isCalcSize() && (logicalWidth.isMinContent() || logicalWidth.isMaxContent())) {
        // A calc-size() contributes the result of its calculation, not the size of its basis.
        auto keywordLogicalWidth = logicalWidth.isMaxContent() ? maxContentLogicalWidth : minContentLogicalWidth;
        auto calcSizeLogicalWidth = resolveCalcSizeLogicalWidth(logicalWidth.calcSize(), keywordLogicalWidth, 0_lu);
        return { calcSizeLogicalWidth, calcSizeLogicalWidth };
    }
    return { minContentLogicalWidth, maxContentLogicalWidth };
}


int RenderListBox::numVisibleItems(ConsiderPadding considerPadding) const
{
    // Only count fully visible rows. But don't return 0 even if only part of a row shows.
    int visibleItemsExcludingPadding = std::max<int>(1, (contentBoxLogicalHeight() + itemBlockSpacing) / itemLogicalHeight());
    if (considerPadding == ConsiderPadding::No)
        return visibleItemsExcludingPadding;

    return numberOfVisibleItemsInPaddingBefore() + visibleItemsExcludingPadding + numberOfVisibleItemsInPaddingAfter();
}

void RenderListBox::paintItem(PaintInfo& paintInfo, const LayoutPoint& paintOffset, NOESCAPE const PaintFunction& paintFunction)
{
    int listItemsSize = numItems();
    int firstVisibleItem = m_indexOfFirstVisibleItemInsidePaddingBeforeArea.value_or(indexOffset());
    int endIndex = firstVisibleItem + numVisibleItems(ConsiderPadding::Yes);
    for (int i = firstVisibleItem; i < listItemsSize && i < endIndex; ++i)
        paintFunction(paintInfo, paintOffset, i);
}

void RenderListBox::paintObject(PaintInfo& paintInfo, const LayoutPoint& paintOffset)
{
    if (usedStyle().visibility() != UsedVisibility::Visible)
        return;
    
    if (paintInfo.phase == PaintPhase::Foreground) {
        paintItem(paintInfo, paintOffset, [this](PaintInfo& paintInfo, const LayoutPoint& paintOffset, int listItemIndex) {
            paintItemForeground(paintInfo, paintOffset, listItemIndex);
        });
    }

    // Paint the children.
    RenderBlockFlow::paintObject(paintInfo, paintOffset);

    switch (paintInfo.phase) {
    // Depending on whether we have overlay scrollbars they
    // get rendered in the foreground or background phases
    case PaintPhase::Foreground:
        if (protect(m_scrollbar)->isOverlayScrollbar())
            paintScrollbar(paintInfo, paintOffset, protect(*m_scrollbar));
        break;
    case PaintPhase::BlockBackground:
        if (!protect(m_scrollbar)->isOverlayScrollbar())
            paintScrollbar(paintInfo, paintOffset, protect(*m_scrollbar));
        break;
    case PaintPhase::ChildBlockBackground:
    case PaintPhase::ChildBlockBackgrounds: {
        paintItem(paintInfo, paintOffset, [this](PaintInfo& paintInfo, const LayoutPoint& paintOffset, int listItemIndex) {
            paintItemBackground(paintInfo, paintOffset, listItemIndex);
        });
        break;
    }
    default:
        break;
    }
}

bool RenderListBox::useDarkAppearance() const
{
    return RenderBlockFlow::useDarkAppearance();
}

std::optional<ScrollbarStyle> RenderListBox::scrollbarStyleOverride() const
{
    return page().scrollbarStyleOverride();
}

void RenderListBox::paintScrollbar(PaintInfo& paintInfo, const LayoutPoint& paintOffset, Scrollbar& scrollbar)
{
    auto scrollRect = rectForScrollbar(scrollbar);
    scrollRect.moveBy(paintOffset);
    scrollbar.setFrameRect(snappedIntRect(scrollRect));
    scrollbar.paint(paintInfo.context(), snappedIntRect(paintInfo.rect));
}

static LayoutSize itemOffsetForAlignment(TextRun textRun, const Style::ComputedStyle& elementStyle, const Style::ComputedStyle* itemStyle, FontCascade itemFont, LayoutRect itemBoundingBox)
{
    Style::TextAlign actualAlignment = itemStyle->textAlign();
    // FIXME: Firefox doesn't respect Style::TextAlign::Justify. Should we?
    // FIXME: Handle Style::TextAlign::End here
    if (actualAlignment == Style::TextAlign::Start || actualAlignment == Style::TextAlign::Justify)
        actualAlignment = itemStyle->writingMode().isLogicalLeftInlineStart() ? Style::TextAlign::Left : Style::TextAlign::Right;

    bool isHorizontalWritingMode = elementStyle.writingMode().isHorizontal();

    auto itemBoundingBoxLogicalWidth = isHorizontalWritingMode ? itemBoundingBox.width() : itemBoundingBox.height();
    auto itemBoundingBoxLogicalHeight = isHorizontalWritingMode ? itemBoundingBox.height() : itemBoundingBox.width();
    auto offset = LayoutSize(0, itemFont.metricsOfPrimaryFont().intAscent());
    if (actualAlignment == Style::TextAlign::Right || actualAlignment == Style::TextAlign::WebKitRight) {
        float textWidth = itemFont.width(textRun);
        offset.setWidth(itemBoundingBoxLogicalWidth - textWidth - optionsSpacingInlineStart);
    } else if (actualAlignment == Style::TextAlign::Center || actualAlignment == Style::TextAlign::WebKitCenter) {
        float textWidth = itemFont.width(textRun);
        offset.setWidth((itemBoundingBoxLogicalWidth - textWidth) / 2);
    } else
        offset.setWidth(optionsSpacingInlineStart);

    if (elementStyle.writingMode().isLineOverLeft()) {
        offset.setWidth(offset.width() + itemFont.width(textRun));
        offset.setHeight(itemBoundingBoxLogicalHeight - offset.height());
    }

    if (!isHorizontalWritingMode)
        return LayoutSize { -offset.height(), offset.width() };

    return offset;
}

void RenderListBox::paintItemForeground(PaintInfo& paintInfo, const LayoutPoint& paintOffset, int listIndex)
{
    Ref element = selectElement();
    const auto& listItems = element->listItems();
    RefPtr listItemElement = listItems[listIndex].get();

    CheckedPtr itemStyle = listItemElement->computedStyleForEditability();
    if (!itemStyle)
        return;

    if ((itemStyle->visibility() == Visibility::Hidden || itemStyle->isForceHidden()))
        return;

    String itemText;
    RefPtr optionElement = dynamicDowncast<HTMLOptionElement>(*listItemElement);
    RefPtr optGroupElement = dynamicDowncast<HTMLOptGroupElement>(*listItemElement);
    if (optionElement)
        itemText = optionElement->textIndentedToRespectGroupLabel();
    else if (optGroupElement)
        itemText = optGroupElement->groupLabelText();
    CheckedRef style = this->style();
    itemText = applyTextTransform(style, itemText);

    if (itemText.isNull())
        return;

    Color textColor = itemStyle->visitedDependentColorApplyingColorFilter();
    if (optionElement && optionElement->selected()) {
        if (frame().selection().isFocusedAndActive() && document().focusedElement() == &selectElement())
            textColor = theme().activeListBoxSelectionForegroundColor(styleColorOptions(StyleColorOptionsPurpose::Rendering));
        // Honor the foreground color for disabled items
        else if (!listItemElement->isDisabledFormControl() && !selectElement().isDisabledFormControl())
            textColor = theme().inactiveListBoxSelectionForegroundColor(styleColorOptions(StyleColorOptionsPurpose::Rendering));
    }

    GraphicsContextStateSaver stateSaver(paintInfo.context());

    paintInfo.context().setFillColor(textColor);

    TextRun textRun(itemText, 0, 0, ExpansionBehavior::allowRightOnly(), itemStyle->writingMode().bidiDirection(), isOverride(itemStyle->unicodeBidi()), true);
    FontCascade itemFont { CheckedRef { style->fontCascade() } };
    LayoutRect r = itemBoundingBoxRect(paintOffset, listIndex);
    r.move(itemOffsetForAlignment(textRun, style, itemStyle, itemFont, r));

    bool isHorizontalWritingMode = writingMode().isHorizontal();
    if (!isHorizontalWritingMode) {
        auto rotationOrigin = roundedIntPoint(r.maxXMinYCorner());
        paintInfo.context().translate(rotationOrigin);
        if (writingMode().isLineOverLeft())
            paintInfo.context().rotate(-piOverTwoFloat);
        else
            paintInfo.context().rotate(piOverTwoFloat);
        paintInfo.context().translate(-rotationOrigin);
    }

    if (optGroupElement) {
        auto description = itemFont.fontDescription();
        description.setWeight(description.bolderWeight());
        itemFont = FontCascade(WTF::move(description), itemFont);
        itemFont.update(&protect(document())->fontSelector());
    }

    // Draw the item text
    paintInfo.context().drawBidiText(itemFont, textRun, roundedIntPoint(isHorizontalWritingMode ? r.location() : r.maxXMinYCorner()));
}

void RenderListBox::paintItemBackground(PaintInfo& paintInfo, const LayoutPoint& paintOffset, int listIndex)
{
    Ref element = selectElement();
    const auto& listItems = element->listItems();
    RefPtr listItemElement = listItems[listIndex].get();
    CheckedPtr itemStyle = listItemElement->computedStyleForEditability();
    if (!itemStyle)
        return;

    Color backColor;
    if (RefPtr option = dynamicDowncast<HTMLOptionElement>(*listItemElement); option && option->selected()) {
        if (frame().selection().isFocusedAndActive() && document().focusedElement() == &selectElement())
            backColor = theme().activeListBoxSelectionBackgroundColor(styleColorOptions(StyleColorOptionsPurpose::Rendering));
        else
            backColor = theme().inactiveListBoxSelectionBackgroundColor(styleColorOptions(StyleColorOptionsPurpose::Rendering));
    } else
        backColor = itemStyle->visitedDependentUsedBackgroundColorApplyingColorFilter();

    // Draw the background for this list box item
    if ((itemStyle->visibility() == Visibility::Hidden || itemStyle->isForceHidden()))
        return;

    LayoutRect itemRect = itemBoundingBoxRect(paintOffset, listIndex);
    itemRect.intersect(controlClipRect(paintOffset));
    paintInfo.context().fillRect(snappedIntRect(itemRect), backColor);
}

bool RenderListBox::isPointInOverflowControl(HitTestResult& result, const LayoutPoint& locationInContainer, const LayoutPoint& accumulatedOffset)
{
    return renderListBoxIsPointInOverflowControl(*this, HitTestResultView { result }, locationInContainer, accumulatedOffset);
}

void RenderListBox::panScroll(const IntPoint& panStartMousePosition)
{
    performPanScroll(panStartMousePosition);
}

void RenderListBox::autoscroll(const IntPoint&)
{
    performAutoscroll();
}

bool RenderListBox::scroll(ScrollDirection direction, ScrollGranularity granularity, unsigned stepCount, Element**, RenderBox*, const IntPoint&)
{
    return ScrollableArea::scroll(direction, granularity, stepCount);
}

bool RenderListBox::logicalScroll(ScrollLogicalDirection direction, ScrollGranularity granularity, unsigned stepCount, Element**)
{
    return ScrollableArea::scroll(logicalToPhysical(direction, writingMode().isHorizontal(), writingMode().isBlockFlipped()), granularity, stepCount);
}

ScrollPosition RenderListBox::minimumScrollPosition() const
{
    return scrollPositionFromOffset(ScrollOffset());
}

void RenderListBox::setScrollOffset(const ScrollOffset& offset)
{
    scrollTo(scrollPositionFromOffset(offset));
}

int RenderListBox::maximumNumberOfItemsThatFitInPaddingAfterArea() const
{
    return paddingAfter() / itemLogicalHeight();
}

int RenderListBox::numberOfVisibleItemsInPaddingBefore() const
{
    if (!m_indexOfFirstVisibleItemInsidePaddingBeforeArea)
        return 0;

    return indexOffset() - m_indexOfFirstVisibleItemInsidePaddingBeforeArea.value();
}

int RenderListBox::numberOfVisibleItemsInPaddingAfter() const
{
    if (!m_indexOfFirstVisibleItemInsidePaddingAfterArea)
        return 0;

    return std::min(maximumNumberOfItemsThatFitInPaddingAfterArea(), numItems() - indexOffset() - numVisibleItems());
}

LayoutUnit RenderListBox::itemLogicalHeight() const
{
    return protect(style())->metricsOfPrimaryFont().intHeight() + itemBlockSpacing;
}

int RenderListBox::verticalScrollbarWidth() const
{
    if (RefPtr vBar = verticalScrollbar())
        return vBar->occupiedWidth();

    return 0;
}

int RenderListBox::horizontalScrollbarHeight() const
{
    if (RefPtr hBar = horizontalScrollbar())
        return hBar->occupiedHeight();

    return 0;
}

Scrollbar* RenderListBox::verticalScrollbar() const
{
    if (m_scrollbar && m_scrollbar->orientation() == ScrollbarOrientation::Vertical)
        return m_scrollbar.get();

    return nullptr;
}

Scrollbar* RenderListBox::horizontalScrollbar() const
{
    if (m_scrollbar && m_scrollbar->orientation() == ScrollbarOrientation::Horizontal)
        return m_scrollbar.get();

    return nullptr;
}

ScrollbarOrientation RenderListBox::scrollbarOrientationForWritingMode() const
{
    if (writingMode().isHorizontal())
        return ScrollbarOrientation::Vertical;
    return ScrollbarOrientation::Horizontal;
}

void RenderListBox::setScrollLeft(int newLeft, const ScrollPositionChangeOptions&)
{
    renderListBoxSetScrollLeft(*this, newLeft);
}

void RenderListBox::setupWheelEventTestMonitorForSwift()
{
    if (!page().isMonitoringWheelEvents())
        return;

    scrollAnimator().setWheelEventTestMonitor(page().wheelEventTestMonitor());
}

void RenderListBox::setScrollTop(int newTop, const ScrollPositionChangeOptions&)
{
    renderListBoxSetScrollTop(*this, newTop);
}

bool RenderListBox::nodeAtPoint(const HitTestRequest& request, HitTestResult& result, const HitTestLocation& locationInContainer, const LayoutPoint& accumulatedOffset, HitTestAction hitTestAction)
{
    if (!RenderBlockFlow::nodeAtPoint(request, result, locationInContainer, accumulatedOffset, hitTestAction))
        return false;
    Ref element = selectElement();
    const auto& listItems = element->listItems();
    int size = numItems();
    LayoutPoint adjustedLocation = accumulatedOffset + location();

    for (int i = 0; i < size; ++i) {
        if (!itemBoundingBoxRect(adjustedLocation, i).contains(locationInContainer.point()))
            continue;
        if (RefPtr node = listItems[i].get()) {
            result.setInnerNode(node.get());
            if (!result.innerNonSharedNode())
                result.setInnerNonSharedNode(node.get());
            result.setLocalPoint(locationInContainer.point() - toLayoutSize(adjustedLocation));
            break;
        }
    }

    return true;
}

LayoutRect RenderListBox::controlClipRect(const LayoutPoint& additionalOffset) const
{
    return renderListBoxControlClipRect(*this, additionalOffset);
}

void RenderListBox::invalidateScrollbarRect(Scrollbar& scrollbar, const IntRect& rect)
{
    renderListBoxInvalidateScrollbarRect(*this, scrollbar, rect);
}

IntRect RenderListBox::convertFromScrollbarToContainingView(const Scrollbar& scrollbar, const IntRect& scrollbarRect) const
{
    auto rect = scrollbarRect;
    auto scrollbarLocation = rectForScrollbar(scrollbar).location();
    rect.move(scrollbarLocation.x(), scrollbarLocation.y());
    return protect(view().frameView())->convertFromRendererToContainingView(this, rect);
}

IntRect RenderListBox::convertFromContainingViewToScrollbar(const Scrollbar& scrollbar, const IntRect& parentRect) const
{
    IntRect rect = protect(view().frameView())->convertFromContainingViewToRenderer(this, parentRect);
    auto scrollbarLocation = rectForScrollbar(scrollbar).location();
    rect.move(-scrollbarLocation.x(), -scrollbarLocation.y());
    return rect;
}

IntPoint RenderListBox::convertFromScrollbarToContainingView(const Scrollbar& scrollbar, const IntPoint& scrollbarPoint) const
{
    auto point = scrollbarPoint;
    auto scrollbarLocation = rectForScrollbar(scrollbar).location();
    point.move(scrollbarLocation.x(), scrollbarLocation.y());
    return protect(view().frameView())->convertFromRendererToContainingView(this, point);
}

IntPoint RenderListBox::convertFromContainingViewToScrollbar(const Scrollbar& scrollbar, const IntPoint& parentPoint) const
{
    IntPoint point = protect(view().frameView())->convertFromContainingViewToRenderer(this, parentPoint);
    auto scrollbarLocation = rectForScrollbar(scrollbar).location();
    point.move(-scrollbarLocation.x(), -scrollbarLocation.y());
    return point;
}

IntPoint RenderListBox::lastKnownMousePositionInView() const
{
    return protect(view().frameView())->lastKnownMousePositionInView();
}

bool RenderListBox::isHandlingWheelEvent() const
{
    return view().frameView().isHandlingWheelEvent();
}

bool RenderListBox::shouldSuspendScrollAnimations() const
{
    return view().frameView().shouldSuspendScrollAnimations();
}

bool RenderListBox::forceUpdateScrollbarsOnMainThreadForPerformanceTesting() const
{
    return settings().scrollingPerformanceTestingEnabled();
}

ScrollableArea* RenderListBox::enclosingScrollableArea() const
{
    CheckedPtr layer = enclosingLayer();
    if (!layer)
        return nullptr;

    CheckedPtr enclosingScrollableLayer = layer->enclosingScrollableLayer(IncludeSelfOrNot::ExcludeSelf, CrossFrameBoundaries::No);
    if (!enclosingScrollableLayer)
        return nullptr;

    return enclosingScrollableLayer->scrollableArea();
}

bool RenderListBox::isScrollableOrRubberbandable()
{
    return !!m_scrollbar;
}

bool RenderListBox::hasScrollableOrRubberbandableAncestor()
{
    if (CheckedPtr scrollableArea = enclosingLayer() ? enclosingLayer()->scrollableArea() : nullptr)
        return scrollableArea->hasScrollableOrRubberbandableAncestor();
    return false;
}

IntRect RenderListBox::scrollableAreaBoundingBox(bool*) const
{
    return absoluteBoundingBoxRect();
}

bool RenderListBox::mockScrollbarsControllerEnabled() const
{
    return settings().mockScrollbarsControllerEnabled();
}

void RenderListBox::logMockScrollbarsControllerMessage(const String& message) const
{
    protect(document())->addConsoleMessage(MessageSource::Other, MessageLevel::Debug, makeString("RenderListBox: "_s, message));
}

String RenderListBox::debugDescription() const
{
    return RenderObject::debugDescription();
}

Ref<Scrollbar> RenderListBox::createScrollbar(ScrollbarOrientation orientation)
{
    RefPtr<Scrollbar> widget;
    bool usesLegacyScrollbarStyle = style().usesLegacyScrollbarStyle();
    if (usesLegacyScrollbarStyle)
        widget = RenderScrollbar::createCustomScrollbar(*this, orientation, protect(&selectElement()));
    else {
        widget = Scrollbar::createNativeScrollbar(*this, orientation, theme().scrollbarWidthStyleForPart(StyleAppearance::Listbox));
        didAddScrollbar(widget.get(), orientation);
        if (page().isMonitoringWheelEvents())
            scrollAnimator().setWheelEventTestMonitor(page().wheelEventTestMonitor());
    }
    protect(view().frameView())->addChild(*widget);
    return widget.releaseNonNull();
}

void RenderListBox::destroyScrollbar()
{
    if (!m_scrollbar)
        return;

    if (!m_scrollbar->isCustomScrollbar())
        ScrollableArea::willRemoveScrollbar(*protect(m_scrollbar), m_scrollbar->orientation());
    protect(m_scrollbar)->removeFromParent();
    m_scrollbar = nullptr;
}

void RenderListBox::setHasScrollbar(ScrollbarOrientation orientation)
{
    if (verticalScrollbar() && orientation == ScrollbarOrientation::Vertical)
        return;

    if (horizontalScrollbar() && orientation == ScrollbarOrientation::Horizontal)
        return;

    destroyScrollbar();
    m_scrollbar = createScrollbar(orientation);
    protect(m_scrollbar)->styleChanged();
}

float RenderListBox::deviceScaleFactor() const
{
    return page().deviceScaleFactor();
}
    
bool RenderListBox::isVisibleToHitTesting() const
{
    return visibleToHitTesting();
}

std::optional<FrameIdentifier> RenderListBox::rootFrameID() const
{
    return view().frameView().frame().rootFrame().frameID();
}

void RenderListBox::scrollDidEnd()
{
    if (ScrollAnimator* scrollAnimator = existingScrollAnimator(); scrollAnimator && !scrollAnimator->isUserScrollInProgress() && !isAwaitingScrollend()) {
        setIsAwaitingScrollend(false);
        protect(selectElement().document())->addPendingScrollEventTarget(protect(selectElement()), ScrollEventType::Scrollend);
    }
}

void RenderListBox::addPendingScrollEventForSwift(ScrollEventType type)
{
    protect(document())->addPendingScrollEventTarget(protect(selectElement()), type);
}

void RenderListBox::scheduleScrollRenderingUpdateForSwift()
{
    protect(page())->scheduleRenderingUpdate({ RenderingUpdateStep::Scroll });
}

IntPoint RenderListBox::lastKnownMousePositionForSwift() const
{
    return flooredIntPoint(frame().eventHandler().lastKnownMousePosition());
}

IntPoint RenderListBox::lastKnownMousePositionInContentsForSwift() const
{
    return flooredIntPoint(protect(frame().view())->windowToContents(frame().eventHandler().lastKnownMousePosition()));
}

bool RenderListBox::fieldSizingIsContentForSwift() const
{
    return style().fieldSizing() == FieldSizing::Content;
}

FloatPoint RenderListBox::localToAbsoluteForSwift() const
{
    return localToAbsolute();
}

} // namespace WebCore
