/*
 * Copyright (C) 2006-2023 Apple Inc. All rights reserved.
 * Copyright (C) 2019 Adobe. All rights reserved.
 * Copyright (C) 2014 Google. All rights reserved.
 * Copyright (C) 2020 Igalia S.L.
 *
 * Portions are Copyright (C) 1998 Netscape Communications Corporation.
 *
 * Other contributors:
 *   Robert O'Callahan <roc+@cs.cmu.edu>
 *   David Baron <dbaron@fas.harvard.edu>
 *   Christian Biesinger <cbiesinger@web.de>
 *   Randall Jesup <rjesup@wgate.com>
 *   Roland Mainz <roland.mainz@informatik.med.uni-giessen.de>
 *   Josh Soref <timeless@mac.com>
 *   Boris Zbarsky <bzbarsky@mit.edu>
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
 *
 * Alternatively, the contents of this file may be used under the terms
 * of either the Mozilla Public License Version 1.1, found at
 * http://www.mozilla.org/MPL/ (the "MPL") or the GNU General Public
 * License Version 2.0, found at http://www.fsf.org/copyleft/gpl.html
 * (the "GPL"), in which case the provisions of the MPL or the GPL are
 * applicable instead of those above.  If you wish to allow use of your
 * version of this file only under the terms of one of those two
 * licenses (the MPL or the GPL) and not to allow others to use your
 * version of this file under the LGPL, indicate your decision by
 * deletingthe provisions above and replace them with the notice and
 * other provisions required by the MPL or the GPL, as the case may be.
 * If you do not delete the provisions above, a recipient may use your
 * version of this file under any of the LGPL, the MPL or the GPL.
 */

#include "config.h"
#include "RenderLayerScrollableArea.h"

#include "Chrome.h"
#include "ChromeClient.h"
#include "ContainerNodeInlines.h"
#include "DocumentInlines.h"
#include "ElementInlines.h"
#include "EventHandler.h"
#include "FrameInlines.h"
#include "GraphicsLayer.h"
#include "HTMLBodyElement.h"
#include "HTMLHtmlElement.h"
#include "LocalFrameView.h"
#include "Logging.h"
#include "PseudoElementRequest.h"
#include "RenderBoxInlines.h"
#include "RenderElementInlines.h"
#include "RenderLayerBacking.h"
#include "RenderLayerInlines.h"
#include "RenderMarquee.h"
#include "RenderObjectInlines.h"
#include "RenderScrollbar.h"
#include "RenderScrollbarPart.h"
#include "RenderTheme.h"
#include "RenderView.h"
#include "ScrollAnchoringController.h"
#include "ScrollAnimator.h"
#include "ScrollSnapOffsetsInfo.h"
#include "ScrollbarUpdateScope.h"
#include "ScrollbarsController.h"
#include "ScrollingCoordinator.h"
#include "StyleComputedStyle+GettersInlines.h"
#include <JavaScriptCore/ConsoleTypes.h>
#include <wtf/SetForScope.h>
#include <wtf/TZoneMallocInlines.h>
#include <wtf/text/MakeString.h>

namespace WebCore {

WTF_MAKE_TZONE_ALLOCATED_IMPL(RenderLayerScrollableArea);

RenderLayerScrollableArea::RenderLayerScrollableArea(RenderLayer& layer)
    : m_layer(layer)
{
    auto& renderer = m_layer.renderer();
    if (renderer.settings().cssScrollAnchoringEnabled() && !is<HTMLHtmlElement>(renderer.element()) && !is<HTMLBodyElement>(renderer.element()))
        lazyInitialize(m_scrollAnchoringController, WTF::makeUnique<ScrollAnchoringController>(*this));
}

RenderLayerScrollableArea::~RenderLayerScrollableArea() = default;

bool RenderLayerScrollableArea::addToFrameViewScrollableAreas()
{
    return protect(m_layer.renderer().view().frameView())->addScrollableArea(this);
}

bool RenderLayerScrollableArea::removeFromFrameViewScrollableAreas()
{
    return protect(m_layer.renderer().view().frameView())->removeScrollableArea(this);
}

void RenderLayerScrollableArea::addToFrameViewAnimatedScrollAreas()
{
    protect(m_layer.renderer().view().frameView())->addScrollableAreaForAnimatedScroll(this);
}

void RenderLayerScrollableArea::removeFromFrameViewAnimatedScrollAreas()
{
    protect(m_layer.renderer().view().frameView())->removeScrollableAreaForAnimatedScroll(this);
}

void RenderLayerScrollableArea::setScrollAnimatorCurrentPosition(ScrollPosition position)
{
    scrollAnimator().setCurrentPosition(position);
}

FloatPoint RenderLayerScrollableArea::scrollOffsetAdjustedForSnappingForSwift(FloatPoint offset, ScrollSnapPointSelectionMethod method) const
{
    return scrollAnimator().scrollOffsetAdjustedForSnapping(offset, method);
}

bool RenderLayerScrollableArea::retargetRunningAnimationForSwift(FloatPoint position, ScrollAnimationCurve curve)
{
    return scrollAnimator().retargetRunningAnimation(position, curve);
}

void RenderLayerScrollableArea::cancelAnimationsForSwift()
{
    scrollAnimator().cancelAnimations();
}

bool RenderLayerScrollableArea::existingScrollAnimatorIsUserScrollInProgress() const
{
    auto* scrollAnimator = existingScrollAnimator();
    return scrollAnimator && scrollAnimator->isUserScrollInProgress();
}

bool RenderLayerScrollableArea::existingScrollAnimatorIsRubberBandInProgress() const
{
    auto* scrollAnimator = existingScrollAnimator();
    return scrollAnimator && scrollAnimator->isRubberBandInProgress();
}

bool RenderLayerScrollableArea::existingScrollAnimatorIsScrollSnapInProgress() const
{
    auto* scrollAnimator = existingScrollAnimator();
    return scrollAnimator && scrollAnimator->isScrollSnapInProgress();
}

#if ENABLE(IOS_TOUCH_EVENTS)
bool RenderLayerScrollableArea::handleTouchEvent(const PlatformTouchEvent& touchEvent)
{
    // If we have accelerated scrolling, let the scrolling be handled outside of WebKit.
    if (hasCompositedScrollableOverflow())
        return false;

    return ScrollableArea::handleTouchEvent(touchEvent);
}

void RenderLayerScrollableArea::registerAsTouchEventListenerForScrolling()
{
    auto& renderer = m_layer.renderer();
    if (!renderer.element() || m_registeredAsTouchEventListenerForScrolling)
        return;

    renderer.document().addTouchEventHandler(*renderer.element());
    m_registeredAsTouchEventListenerForScrolling = true;
}

void RenderLayerScrollableArea::unregisterAsTouchEventListenerForScrolling()
{
    auto& renderer = m_layer.renderer();
    if (!renderer.element() || !m_registeredAsTouchEventListenerForScrolling)
        return;

    renderer.document().removeTouchEventHandler(*renderer.element());
    m_registeredAsTouchEventListenerForScrolling = false;
}
#endif // ENABLE(IOS_TOUCH_EVENTS)

IntRect RenderLayerScrollableArea::scrollableAreaBoundingBox(bool* isInsideFixed) const
{
    return protect(m_layer.renderer())->absoluteBoundingBoxRect(/* useTransforms */ true, isInsideFixed);
}

bool RenderLayerScrollableArea::requestScrollToPosition(const ScrollPosition& position, const ScrollPositionChangeOptions& options)
{
#if ENABLE(ASYNC_SCROLLING)
    LOG_WITH_STREAM(Scrolling, stream << "RenderLayerScrollableArea::requestScrollToPosition " << position << " options  " << options);

    if (RefPtr scrollingCoordinator = protect(m_layer.page())->scrollingCoordinator())
        return scrollingCoordinator->requestScrollToPosition(*this, position, options);
#else
    UNUSED_PARAM(position);
    UNUSED_PARAM(options);
#endif
    return false;
}

bool RenderLayerScrollableArea::requestStartKeyboardScrollAnimation(const KeyboardScroll& scrollData)
{
    if (RefPtr scrollingCoordinator = protect(m_layer.page())->scrollingCoordinator())
        return scrollingCoordinator->requestStartKeyboardScrollAnimation(*this, scrollData);

    return false;
}

bool RenderLayerScrollableArea::requestStopKeyboardScrollAnimation(bool immediate)
{
    if (RefPtr scrollingCoordinator = protect(m_layer.page())->scrollingCoordinator())
        return scrollingCoordinator->requestStopKeyboardScrollAnimation(*this, immediate);

    return false;
}

void RenderLayerScrollableArea::stopAsyncAnimatedScroll()
{
#if ENABLE(ASYNC_SCROLLING)
    LOG_WITH_STREAM(Scrolling, stream << m_layer << " stopAsyncAnimatedScroll");

    if (RefPtr scrollingCoordinator = protect(m_layer.page())->scrollingCoordinator())
        return scrollingCoordinator->stopAnimatedScroll(*this);
#endif
}

void RenderLayerScrollableArea::updateMarqueePosition()
{
    if (!m_marquee)
        return;

    SetForScope updatingMarqueePosition(m_updatingMarqueePosition, true);
    protect(*m_marquee)->updateMarqueePosition();
}

void RenderLayerScrollableArea::createOrDestroyMarquee()
{
    auto& renderer = m_layer.renderer();
    if (renderer.isHTMLMarquee() && renderer.style().marqueeBehavior() != MarqueeBehavior::None && renderer.isRenderBox()) {
        if (!m_marquee)
            m_marquee = makeUnique<RenderMarquee>(&m_layer);
        protect(*m_marquee)->updateMarqueeStyle();
    } else if (m_marquee)
        m_marquee = nullptr;
}

void RenderLayerScrollableArea::setScrollOffset(const ScrollOffset& offset)
{
    scrollTo(scrollPositionFromOffset(offset));
}

bool RenderLayerScrollableArea::handleWheelEventForScrolling(const PlatformWheelEvent& wheelEvent, std::optional<WheelScrollGestureState> gestureState)
{
    return handleWheelEventForScrollingInLayer(wheelEvent, gestureState);
}

#if PLATFORM(IOS_FAMILY)
void RenderLayerScrollableArea::didStartScroll()
{
    m_layer.page().chrome().client().didStartOverflowScroll();
}

void RenderLayerScrollableArea::didEndScroll()
{
    m_layer.page().chrome().client().didEndOverflowScroll();
}

void RenderLayerScrollableArea::didUpdateScroll()
{
    // Send this notification when we scroll, since this is how we keep selection updated.
    m_layer.page().chrome().client().didLayout(ChromeClient::Scroll);
}
#endif

void RenderLayerScrollableArea::createScrollbarsController()
{
    m_layer.page().chrome().client().ensureScrollbarsController(protect(m_layer.page()), *this);
}

RenderBox* RenderLayerScrollableArea::scrollCornerForSwift() const
{
    return m_scrollCorner.get();
}

NODELETE static inline RenderElement* rendererForScrollbar(RenderLayerModelObject& renderer)
{
    if (auto* element = renderer.element()) {
        if (auto* shadowRoot = element->containingShadowRoot()) {
            if (shadowRoot->mode() == ShadowRootMode::UserAgent) {
                if (auto* hostRenderer = shadowRoot->host()->renderer())
                    return hostRenderer;
            }
        }
    }

    return &renderer;
}

RenderBox* RenderLayerScrollableArea::resizerForSwift() const
{
    return m_resizer.get();
}

Ref<Scrollbar> RenderLayerScrollableArea::createScrollbar(ScrollbarOrientation orientation)
{
    auto& renderer = m_layer.renderer();
    RefPtr<Scrollbar> widget;
    ASSERT(rendererForScrollbar(renderer));
    CheckedRef actualRenderer = *rendererForScrollbar(renderer);
    CheckedPtr actualRenderBox = dynamicDowncast<RenderBox>(actualRenderer);
    bool usesLegacyScrollbarStyle = actualRenderBox && actualRenderBox->style().usesLegacyScrollbarStyle();
    RefPtr element = actualRenderBox ? actualRenderBox->element() : nullptr;
    if (usesLegacyScrollbarStyle && element)
        widget = RenderScrollbar::createCustomScrollbar(*this, orientation, element.get());
    else {
        widget = Scrollbar::createNativeScrollbar(*this, orientation, scrollbarWidthStyle());
        
        didAddScrollbar(widget.get(), orientation);
        if (Ref page = m_layer.page(); page->isMonitoringWheelEvents())
            scrollAnimator().setWheelEventTestMonitor(page->wheelEventTestMonitor());
    }
    protect(renderer.view().frameView())->addChild(*widget);
    return widget.releaseNonNull();
}

ScrollableArea* RenderLayerScrollableArea::enclosingScrollableArea() const
{
    if (auto* scrollableLayer = m_layer.enclosingScrollableLayer(IncludeSelfOrNot::ExcludeSelf, CrossFrameBoundaries::No))
        return scrollableLayer->scrollableArea();

    auto& renderer = m_layer.renderer();
    return &renderer.view().frameView();
}

Style::ScrollbarGutter RenderLayerScrollableArea::scrollbarGutterStyle()  const
{
    if (auto* renderer = m_layer.renderBox())
        return renderer->style().scrollbarGutter();
    return CSS::Keyword::Auto { };
}

std::optional<ScrollbarStyle> RenderLayerScrollableArea::scrollbarStyleOverride() const
{
    return m_layer.page().scrollbarStyleOverride();
}

void RenderLayerScrollableArea::updateScrollbarsAfterStyleChange(const Style::ComputedStyle* oldStyle)
{
    updateScrollbarsAfterStyleChange(!!oldStyle, oldStyle && oldStyle->shouldPlaceVerticalScrollbarOnLeft());
}

std::optional<ScrollbarUpdateScope> RenderLayerScrollableArea::updateScrollInfoAfterLayout()
{
    auto info = updateScrollInfoAfterLayoutForScope();
    if (!info.needsScrollbarUpdateScope)
        return { };

    EnumSet<ScrollbarOrientation> autoScrollbarChanges;
    if (info.horizontalAutoScrollbarChanged)
        autoScrollbarChanges.add(ScrollbarOrientation::Horizontal);
    if (info.verticalAutoScrollbarChanged)
        autoScrollbarChanges.add(ScrollbarOrientation::Vertical);

    return std::optional<ScrollbarUpdateScope> { std::in_place, *this, info.originalScrollPosition, autoScrollbarChanges, info.hasHorizontalOverflow ? HasHorizontalOverflow::Yes : HasHorizontalOverflow::No, info.hasVerticalOverflow ? HasVerticalOverflow::Yes : HasVerticalOverflow::No };
}

void RenderLayerScrollableArea::paintScrollCornerPart(NOESCAPE LentGraphicsContext context, LayoutPoint paintOffset, LayoutRect rect)
{
    m_scrollCorner->paintIntoRect(*context, paintOffset, rect);
}

void RenderLayerScrollableArea::paintResizerPart(NOESCAPE LentGraphicsContext context, LayoutPoint paintOffset, LayoutRect rect)
{
    m_resizer->paintIntoRect(*context, paintOffset, rect);
}

void RenderLayerScrollableArea::paintPlatformResizer(NOESCAPE LentGraphicsContext context, LayoutRect rect)
{
    auto& renderer = m_layer.renderer();
    renderer.theme().paintPlatformResizer(renderer, *context, rect);
}

void RenderLayerScrollableArea::paintPlatformResizerFrame(NOESCAPE LentGraphicsContext context, LayoutRect rect)
{
    auto& renderer = m_layer.renderer();
    renderer.theme().paintPlatformResizerFrame(renderer, *context, rect);
}

bool RenderLayerScrollableArea::scroll(ScrollDirection direction, ScrollGranularity granularity, unsigned stepCount)
{
    return ScrollableArea::scroll(direction, granularity, stepCount);
}

void RenderLayerScrollableArea::paintOverlayScrollbars(GraphicsContext& context, const LayoutRect& damageRect, OptionSet<PaintBehavior> paintBehavior, RenderObject* subtreePaintRoot)
{
    if (!m_containsDirtyOverlayScrollbars)
        return;

    LayerFreeForbiddenScope layerFreeForbiddenScope;
    RenderLayer::LayerPaintingInfoObjects paintingInfoObjects { subtreePaintRoot, nullptr, nullptr };
    RenderLayer::LayerPaintingInfo paintingInfo(&m_layer, enclosingIntRect(damageRect), paintBehavior, LayoutSize(), paintingInfoObjects);
    m_layer.paintLayer(LentGraphicsContext { context }, paintingInfo, RenderLayer::PaintLayerFlag::PaintingOverlayScrollbars);

    m_containsDirtyOverlayScrollbars = false;
}

GraphicsLayer* RenderLayerScrollableArea::layerForHorizontalScrollbar() const
{
    return m_layer.backing() ? m_layer.backing()->layerForHorizontalScrollbar() : nullptr;
}

GraphicsLayer* RenderLayerScrollableArea::layerForVerticalScrollbar() const
{
    return m_layer.backing() ? m_layer.backing()->layerForVerticalScrollbar() : nullptr;
}

GraphicsLayer* RenderLayerScrollableArea::layerForScrollCorner() const
{
    return m_layer.backing() ? m_layer.backing()->layerForScrollCorner() : nullptr;
}

void RenderLayerScrollableArea::updateScrollCornerStyle()
{
    auto& renderer = m_layer.renderer();
    CheckedPtr actualRenderer = rendererForScrollbar(renderer);
    auto corner = (renderer.hasNonVisibleOverflow() && !renderer.style().usesStandardScrollbarStyle()) ? actualRenderer->resolvePseudoElementStyle({ PseudoElementType::WebKitScrollbarCorner }, protect(&actualRenderer->style()).get()) : nullptr;

    if (!corner) {
        clearScrollCorner();
        return;
    }

    if (!m_scrollCorner) {
        m_scrollCorner = createRenderer<RenderScrollbarPart>(protect(renderer.document()), makeUniqueRefFromNonNullUniquePtr(WTF::move(corner)));
        // FIXME: A renderer should be a child of its parent!
        m_scrollCorner->setParent(&renderer);
        protect(*m_scrollCorner)->initializeStyle();
    } else
        protect(*m_scrollCorner)->setStyle(makeUniqueRefFromNonNullUniquePtr(WTF::move(corner)));
}

void RenderLayerScrollableArea::clearScrollCorner()
{
    if (!m_scrollCorner)
        return;
    m_scrollCorner->setParent(nullptr);
    m_scrollCorner = nullptr;
}

void RenderLayerScrollableArea::updateResizerStyle()
{
    if (!m_resizer && !m_layer.canResize())
        return;

    auto& renderer = m_layer.renderer();
    CheckedPtr actualRenderer = rendererForScrollbar(renderer);
    auto resizer = renderer.hasNonVisibleOverflow() ? actualRenderer->resolvePseudoElementStyle({ PseudoElementType::WebKitResizer }, protect(&actualRenderer->style()).get()) : nullptr;

    if (!resizer) {
        clearResizer();
        return;
    }

    if (!m_resizer) {
        m_resizer = createRenderer<RenderScrollbarPart>(protect(renderer.document()), makeUniqueRefFromNonNullUniquePtr(WTF::move(resizer)));
        // FIXME: A renderer should be a child of its parent!
        m_resizer->setParent(&renderer);
        protect(*m_resizer)->initializeStyle();
    } else
        protect(*m_resizer)->setStyle(makeUniqueRefFromNonNullUniquePtr(WTF::move(resizer)));
}

void RenderLayerScrollableArea::clearResizer()
{
    if (!m_resizer)
        return;
    m_resizer->setParent(nullptr);
    m_resizer = nullptr;
}

void RenderLayerScrollableArea::updateSnapOffsetsForBox(const RenderBox& box, LayoutRect viewportRect, Element* focusedElement, Element* targetElement)
{
    updateSnapOffsetsForScrollableArea(*this, box, protect(box.style()), viewportRect, box.style().writingMode(), focusedElement, targetElement);
}

IntPoint RenderLayerScrollableArea::coherentLastKnownMousePositionForPanScroll() const
{
    IntPoint lastKnownMousePosition = flooredIntPoint(m_layer.renderer().frame().eventHandler().lastKnownMousePosition());
    static IntPoint previousMousePosition;
    if (lastKnownMousePosition.x() < 0 || lastKnownMousePosition.y() < 0)
        lastKnownMousePosition = previousMousePosition;
    else
        previousMousePosition = lastKnownMousePosition;
    return lastKnownMousePosition;
}

void RenderLayerScrollableArea::updateFrameAutoscrollRenderer()
{
    m_layer.renderer().frame().eventHandler().updateAutoscrollRenderer();
}

void RenderLayerScrollableArea::scrollByRecursively(const IntSize& delta, ScrollableArea** scrolledArea)
{
    auto result = scrollByRecursivelyInLayer(delta);
    if (!scrolledArea)
        return;
    if (CheckedPtr scrolledLayer = RenderLayer::fromOwnerHandle(result.layerHandle))
        *scrolledArea = result.scrolledFrameView ? static_cast<ScrollableArea*>(&scrolledLayer->renderer().view().frameView()) : scrolledLayer->scrollableArea();
}

void RenderLayerScrollableArea::logMockScrollbarsControllerMessage(const String& message) const
{
    protect(m_layer.renderer().document())->addConsoleMessage(MessageSource::Other, MessageLevel::Debug, makeString("RenderLayer: "_s, message));
}

std::optional<FrameIdentifier> RenderLayerScrollableArea::rootFrameID() const
{
    return m_layer.renderer().frame().rootFrame().frameID();
}

void RenderLayerScrollableArea::scrollbarWidthChanged(ScrollbarWidth width)
{
    scrollbarsController().scrollbarWidthChanged(width);
    availableContentSizeChanged(AvailableSizeChangeReason::ScrollbarsChanged);
}

#if ENABLE(FORM_CONTROL_REFRESH)
bool RenderLayerScrollableArea::formControlRefreshEnabled() const
{
    return m_layer.page().settings().formControlRefreshEnabled();
}
#endif

} // namespace WebCore
