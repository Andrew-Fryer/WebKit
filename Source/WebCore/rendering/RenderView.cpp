/*
 * Copyright (C) 1999 Lars Knoll (knoll@kde.org)
 * Copyright (C) 2004, 2005, 2006, 2007, 2008, 2009 Apple Inc. All rights reserved.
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

#include "config.h"
#include "RenderView.h"

#include "ContainerNodeInlines.h"
#include "DocumentLoader.h"
#include "DocumentPage.h"
#include "Element.h"
#include "FloatQuad.h"
#include "FrameInlines.h"
#include "GraphicsContext.h"
#include "GraphicsLayerEnums.h"
#include "HTMLBodyElement.h"
#include "HTMLFrameOwnerElement.h"
#include "HTMLFrameSetElement.h"
#include "HTMLHtmlElement.h"
#include "HTMLIFrameElement.h"
#include "HTMLImageElement.h"
#include "HitTestResult.h"
#include "ImageQualityController.h"
#include "ImageTypes.h"
#include "LayoutBoxGeometry.h"
#include "LayoutInitialContainingBlock.h"
#include "LayoutIntegrationFormattingContextLayout.h"
#include "LayoutState.h"
#include "LegacyRenderSVGRoot.h"
#include "LocalFrame.h"
#include "LocalFrameView.h"
#include "Logging.h"
#include "NodeTraversal.h"
#include "Page.h"
#include "PaintInfo.h"
#include "RenderBoxInlines.h"
#include "RenderBoxModelObjectInlines.h"
#include "RenderCoreSwiftViews.h"
#include "RenderCounter.h"
#include "RenderDescendantIterator.h"
#include "RenderElementInlines.h"
#include "RenderGeometryMap.h"
#include "RenderIterator.h"
#include "RenderLayerBacking.h"
#include "RenderLayerCompositor.h"
#include "RenderLayerInlines.h"
#include "RenderLayoutState.h"
#include "RenderMultiColumnFlow.h"
#include "RenderMultiColumnSet.h"
#include "RenderMultiColumnSpannerPlaceholder.h"
#include "RenderSVGRoot.h"
#include "RenderTreeBuilder.h"
#include "RenderWidget.h"
#include "SVGElementTypeHelpers.h"
#include "SVGSVGElement.h"
#include "Settings.h"
#include "StyleComputedStyle+GettersInlines.h"
#include "StyleDocumentScope.h"
#include "TransformState.h"
#include <wtf/SetForScope.h>
#include <wtf/StackStats.h>
#include <wtf/TZoneMallocInlines.h>

#if ENABLE(AX_CUSTOM_COLOR_MODE)
#include <WebKitAdditions/RenderViewAdditions.cpp>
#endif

namespace WebCore {

WTF_MAKE_TZONE_ALLOCATED_IMPL(RenderView);

RenderView::RenderView(Document& document, UniqueRef<Style::ComputedStyle>&& style)
    : RenderBlockFlow(Type::View, document, WTF::move(style))
    , m_frameView(*document.view())
    , m_initialContainingBlock(makeUniqueRef<Layout::InitialContainingBlock>(*this, Style::ComputedStyle::clone(this->style())))
    , m_layoutState(makeUniqueRef<Layout::LayoutState>(document, m_initialContainingBlock, Layout::LayoutState::Type::Primary, LayoutIntegration::layoutWithFormattingContextForBox, LayoutIntegration::formattingContextRootLogicalWidthForType, LayoutIntegration::formattingContextRootLogicalHeightForType, LayoutIntegration::layoutWithFormattingContextForBlockInInline))
    , m_selection(*this)
{
    // FIXME: We should find a way to enforce this at compile time.
    ASSERT(document.view());

    // init RenderObject attributes
    setInline(false);

    m_minContentLogicalWidthContribution = 0_lu;
    m_maxContentLogicalWidthContribution = 0_lu;

    invalidateContentLogicalWidths(MarkingBehavior::OnlyThis);

    setPositionState(PositionType::Absolute); // to 0,0 :)

    ASSERT(isRenderView());
}

RenderView::~RenderView()
{
    ASSERT_WITH_MESSAGE(!m_rendererCount, "All renderers should be in the process of being deleted.");
}

void RenderView::willBeDestroyed()
{
    invalidateLineLayout(RenderBlockFlow::InsertionOrRemoval);
    RenderBlockFlow::willBeDestroyed();
}

void RenderView::styleDidChange(Style::Difference diff, const Style::ComputedStyle* oldStyle)
{
    RenderBlockFlow::styleDidChange(diff, oldStyle);

    if (!oldStyle)
        return;

    bool writingModeChanged = writingMode().computedWritingMode() != oldStyle->writingMode().computedWritingMode();
    bool directionChanged = writingMode().bidiDirection() != oldStyle->writingMode().bidiDirection();

    if ((writingModeChanged || directionChanged) && multiColumnFlow()) {
        if (frameView().pagination().mode != Pagination::Mode::Unpaginated)
            updateColumnProgressionFromStyle(protect(style()));
        updateStylesForColumnChildren(oldStyle);
    }

    if (directionChanged)
        frameView().topContentDirectionDidChange();
}

bool RenderView::isChildAllowed(const RenderObject& child, const Style::ComputedStyle&) const
{
    return child.isRenderBox();
}

void RenderView::assertNoLayoutState() const
{
    ASSERT(!frameView().layoutContext().layoutState());
}

void RenderView::renderBlockFlowLayout(LayoutUnit pageLogicalHeight, bool pageLogicalHeightChanged)
{
    StackStats::LayoutCheckPoint layoutCheckPoint;
    LayoutStateMaintainer statePusher(*this, { }, false, pageLogicalHeight, pageLogicalHeightChanged);

    // FIXME: This should be called only when frame view (or the canvas we render onto) size changes.
    updateInitialContainingBlockSize();
    RenderBlockFlow::layout();

#ifndef NDEBUG
    frameView().layoutContext().checkLayoutState();
#endif
}

bool RenderView::boxHasPercentOrCalculatedHeight(const RenderBox& box) const
{
    return box.style().logicalHeight().isPercentOrCalculated()
        || box.style().logicalMinHeight().isPercentOrCalculated()
        || box.style().logicalMaxHeight().isPercentOrCalculated();
}

void RenderView::updateQuirksMode()
{
    m_layoutState->updateQuirksMode(protect(document()));
}

void RenderView::updateInitialContainingBlockSize()
{
    // Initial containing block has no margin/padding/border.
    m_layoutState->ensureGeometryForBox(m_initialContainingBlock).setContentBoxSize(frameView().size());
}

void RenderView::mapLocalToContainer(const RenderLayerModelObject* ancestorContainer, TransformState& transformState, OptionSet<MapCoordinatesMode> mode, bool* wasFixed) const
{
    mapLocalToContainerBody(ancestorContainer, TransformStateView { transformState }, mode.toRaw(), !!wasFixed, wasFixed && *wasFixed);
}

const RenderElement* RenderView::pushMappingToContainer(const RenderLayerModelObject* ancestorToStopAt, RenderGeometryMap& geometryMap) const
{
    auto mapping = computeViewMappingToContainer(ancestorToStopAt);
    geometryMap.pushView(this, mapping.scrollOffset, mapping.transform ? &*mapping.transform : nullptr);
    return nullptr;
}

void RenderView::mapAbsoluteToLocalPoint(OptionSet<MapCoordinatesMode> mode, TransformState& transformState) const
{
    mapAbsoluteToLocalPointBody(mode.toRaw(), TransformStateView { transformState });
}

RenderView::OptionalLayoutUnit RenderView::firstMultiColumnSetHeight() const
{
    if (multiColumnFlow() && multiColumnFlow()->firstMultiColumnSet())
        return multiColumnFlow()->firstMultiColumnSet()->computedColumnHeight();
    return std::nullopt;
}

Pagination RenderView::frameViewPagination() const
{
    return frameView().pagination();
}

bool RenderView::frameShouldUsePrintingLayout() const
{
    return frameView().frame().shouldUsePrintingLayout();
}

TransformationMatrix RenderView::transformFromContainerForView() const
{
    TransformationMatrix matrix;
    getTransformFromContainer(LayoutSize(), matrix);
    return matrix;
}

void RenderView::paint(PaintInfo& paintInfo, const LayoutPoint& paintOffset)
{
    // If we ever require layout but receive a paint anyway, something has gone horribly wrong.
    ASSERT(!needsLayout());
    // RenderViews should never be called to paint with an offset not on device pixels. Where the page scale joins
    // the layer rather than the layout, the backing store grid is the device scale times the page scale, so
    // snapping an integral position to it can land a fraction of a CSS pixel.
    ASSERT(LayoutPoint(IntPoint(paintOffset.x(), paintOffset.y())) == paintOffset
        || (document().pixelSnappingScaleFactor() != document().deviceScaleFactor() && paintOffset.x().abs() < 1 && paintOffset.y().abs() < 1));

    // This avoids painting garbage between columns if there is a column gap.
    Ref frameView = this->frameView();
    if (frameView->pagination().mode != Pagination::Mode::Unpaginated && paintInfo.shouldPaintWithinRoot(*this))
        paintInfo.context().fillRect(paintInfo.rect, frameView->baseBackgroundColor());

    paintObject(paintInfo, paintOffset);
}

RenderElement* RenderView::rendererForRootBackground() const
{
    auto* firstChild = this->firstChild();
    if (!firstChild)
        return nullptr;

    auto& documentRenderer = downcast<RenderElement>(*firstChild);
    if (documentRenderer.hasBackground())
        return &documentRenderer;

    // We propagate the background only for HTML content.
    if (!is<HTMLHtmlElement>(documentRenderer.element()))
        return &documentRenderer;

    if (documentRenderer.shouldApplyAnyContainment())
        return nullptr;

    if (RefPtr body = document().body()) {
        if (auto* renderer = body->renderer()) {
            if (!renderer->shouldApplyAnyContainment())
                return renderer;
        }
    }
    return &documentRenderer;
}

Node* RenderView::nodeForHitTest() const
{
    return document().documentElement();
}

LayoutRect RenderView::mapRepaintRectToOwnerCoordinates(LayoutRect rect, const RenderBox& ownerRenderer) const
{
    // A dirty rect in an iframe is relative to the contents of that iframe.
    // When we traverse between parent frames and child frames, we need to make sure
    // that the coordinate system is mapped appropriately between the iframe's contents
    // and the Renderer that contains the iframe. This transformation must account for a
    // left scrollbar (if one exists).
    Ref frameView = this->frameView();
    rect.moveBy(-viewRect().location());
    rect.scale(frameView->frameScaleFactor());
    if (auto* ownerWidget = dynamicDowncast<RenderWidget>(ownerRenderer))
        rect.moveBy(ownerWidget->widgetContentLocation());
    else
        rect.moveBy(ownerRenderer.contentBoxRect().location());
    if (frameView->verticalScrollbar() && frameView->shouldPlaceVerticalScrollbarOnLeft())
        rect.move(LayoutSize(protect(frameView->verticalScrollbar())->occupiedWidth(), 0));
    return rect;
}

void RenderView::setNeedsFullRepaint() const
{
    frameView().layoutContext().setNeedsFullRepaint();
}

bool RenderView::accumulateRepaintRect(IntRect rect, IntRect viewRect)
{
    m_accumulatedRepaintRegion->unite(rect);

    bool entireViewDirty = false;
    // Region will get slow if it gets too complex. Merge all rects so far to bounds if this happens.
    // FIXME: Maybe there should be a region type that does this automatically.
    static const unsigned maximumRepaintRegionGridSize = 16 * 16;
    if (m_accumulatedRepaintRegion->gridSize() > maximumRepaintRegionGridSize) {
        auto dirtyBounds = m_accumulatedRepaintRegion->bounds();
        auto dirtyArea = dirtyBounds.area<RecordOverflow>();
        auto viewArea = viewRect.area<RecordOverflow>();
        static constexpr auto dirtyEntireViewThreshold = 0.75f; // Derived empirically.
        if (!dirtyArea.hasOverflowed() && !viewArea.hasOverflowed() && dirtyArea.value() >= viewArea.value() * dirtyEntireViewThreshold) {
            dirtyBounds = viewRect;
            entireViewDirty = true;
        }

        m_accumulatedRepaintRegion = makeUnique<Region>(dirtyBounds);
    } else
        entireViewDirty = rect.contains(viewRect);

    return entireViewDirty;
}

void RenderView::flushAccumulatedRepaintRegion() const
{
    CheckedPtr<RenderBox> iframeOwnerRenderer;
    if (RefPtr ownerElement = document().ownerElement()) {
        iframeOwnerRenderer = ownerElement->renderBox();
        if (!iframeOwnerRenderer) {
            m_accumulatedRepaintRegion = nullptr;
            return;
        }
    }

    ASSERT(m_accumulatedRepaintRegion);
    auto repaintRects = m_accumulatedRepaintRegion->rects();
    for (auto rect : repaintRects) {
        if (iframeOwnerRenderer)
            iframeOwnerRenderer->repaintRectangle(mapRepaintRectToOwnerCoordinates(rect, *iframeOwnerRenderer));
        else
            frameView().repaintContentRectangle(rect);
    }
    m_accumulatedRepaintRegion = nullptr;
}

void RenderView::repaintCompositedLayersWithScope()
{
    LayerFreeForbiddenScope layerFreeForbiddenScope;
    compositor().repaintCompositedLayers();
}

auto RenderView::computeVisibleRectsInContainer(const RepaintRects& rects, const RenderLayerModelObject* container, const VisibleRectContext& context, VisibleRectState state) const -> std::optional<RepaintRects>
{
    return computeVisibleRectsInContainerBody(rects, container, context, state);
}

Vector<FloatRect> RenderView::localBorderBoxRects() const
{
    // FIXME: It's weird that this gets is size from the layer.
    return { FloatRect { { }, layer()->size() } };
}

void RenderView::absoluteQuads(Vector<FloatQuad>& quads, bool* wasFixed) const
{
    if (wasFixed)
        *wasFixed = false;
    quads.append(FloatRect(FloatPoint(), layer()->size()));
}

IntRect RenderView::frameViewLegacyIOSDocumentVisibleRectForSwift() const
{
    return frameView().visibleContentRect(ScrollableArea::LegacyIOSDocumentVisibleRect);
}

bool RenderView::rootBackgroundHasEntirelyFixedBackground(const RenderElement& rootBackgroundRenderer) const
{
    return Style::hasEntirelyFixedBackground(rootBackgroundRenderer.style().backgroundLayers());
}

bool RenderView::shouldPaintBaseBackground() const
{
    Ref document = this->document();
    Ref frameView = this->frameView();

    // Fill with a base color if we're the root document.
    if (frameView->frame().isMainFrame())
        return !frameView->isTransparent();

    if (auto* ownerElement = document->ownerElement(); ownerElement && ownerElement->hasTagName(HTMLNames::frameTag))
        return true;

    // Locate the <body> element using the DOM. This is easier than trying
    // to crawl around a render tree with potential :before/:after content and
    // anonymous blocks created by inline <body> tags etc. We can locate the <body>
    // render object very easily via the DOM.
    RefPtr body = document->bodyOrFrameset();

    // SVG documents and XML documents with SVG root nodes are transparent.
    if (!body)
        return !document->hasSVGRootNode();

    // Can't scroll a frameset document anyway.
    if (is<HTMLFrameSetElement>(*body))
        return true;

    if (RefPtr parentFrame = frameView->frame().parent()) {
        if (auto* documentLoader = document->loader(); documentLoader && documentLoader->isInitialAboutBlank() == IsInitialAboutBlank::Yes) {
            // https://github.com/w3c/csswg-drafts/issues/9624#issuecomment-1944425637
            // > RESOLVED: initial about:blank iframes are always transparent
            return false;
        }

        if (RefPtr parentFrameView = parentFrame->virtualView()) {
            // iframes should fill with a base color if the used color scheme of the
            // element and the used color scheme of the embedded document’s root
            // element do not match.
            bool useDarkAppearance = parentFrameView->appearanceOfOwnerElementOfChildFrame(protect(frameView->frame())).contains(FrameOwnerElementAppearance::IsDark);
            if (frameView->useDarkAppearance() != useDarkAppearance)
                return !frameView->isTransparent();
        }
    }

    return false;
}

void RenderView::updateHitTestResult(HitTestResult& result, const LayoutPoint& point) const
{
    if (result.innerNode())
        return;

    if (multiColumnFlow()) {
        if (CheckedPtr firstMultiColumnSet = multiColumnFlow()->firstMultiColumnSet())
            return firstMultiColumnSet->updateHitTestResult(result, point);
    }

    if (RefPtr node = nodeForHitTest()) {
        result.setInnerNode(node.get());
        if (!result.innerNonSharedNode())
            result.setInnerNonSharedNode(node.get());

        LayoutPoint adjustedPoint = point;
        offsetForContents(adjustedPoint);

        result.setLocalPoint(adjustedPoint);
    }
}

RenderLayerCompositor& RenderView::compositor()
{
    if (!m_compositor)
        lazyInitialize(m_compositor, makeUnique<RenderLayerCompositor>(*this));

    return *m_compositor;
}

ImageQualityController& RenderView::imageQualityController()
{
    if (!m_imageQualityController)
        lazyInitialize(m_imageQualityController, makeUnique<ImageQualityController>(*this));
    return *m_imageQualityController;
}

void RenderView::registerForVisibleInViewportCallback(RenderElement& renderer)
{
    ASSERT(!m_visibleInViewportRenderers.contains(renderer));
    m_visibleInViewportRenderers.add(renderer);
}

void RenderView::unregisterForVisibleInViewportCallback(RenderElement& renderer)
{
    ASSERT(m_visibleInViewportRenderers.contains(renderer));
    m_visibleInViewportRenderers.remove(renderer);
}

void RenderView::updateVisibleViewportRect(const IntRect& visibleRect)
{
    resumePausedImageAnimationsIfNeeded(visibleRect);

    for (CheckedRef renderer : m_visibleInViewportRenderers) {
        auto state = visibleRect.intersects(enclosingIntRect(renderer->absoluteClippedOverflowRectForRepaint())) ? VisibleInViewportState::Yes : VisibleInViewportState::No;
        renderer->setVisibleInViewportState(state);
    }
}

void RenderView::addRendererWithPausedImageAnimations(RenderElement& renderer)
{
    ASSERT(!renderer.hasPausedImageAnimations() || m_renderersWithPausedImageAnimation.contains(renderer));

    renderer.setHasPausedImageAnimations(true);
    m_renderersWithPausedImageAnimation.add(renderer);
}

void RenderView::removeRendererWithPausedImageAnimations(RenderElement& renderer)
{
    ASSERT(renderer.hasPausedImageAnimations());
    ASSERT(m_renderersWithPausedImageAnimation.contains(renderer));

    renderer.setHasPausedImageAnimations(false);
    m_renderersWithPausedImageAnimation.remove(renderer);
}

void RenderView::resumePausedImageAnimationsIfNeeded(const IntRect& visibleRect)
{
    Vector<SingleThreadWeakPtr<RenderElement>, 10> toRemove;
    for (CheckedRef renderer : m_renderersWithPausedImageAnimation) {
        if (renderer->repaintForPausedImageAnimationsIfNeeded(visibleRect))
            toRemove.append(renderer.get());
    }
    for (auto& renderer : toRemove)
        removeRendererWithPausedImageAnimations(protect(*renderer));

    m_SVGSVGElementsWithPausedImageAnimation.removeIf([&](auto& svgSvgElement) {
        return svgSvgElement.resumePausedAnimationsIfNeeded(visibleRect);
    });
}

NODELETE static SVGSVGElement* svgSvgElementFrom(RenderElement& renderElement)
{
    if (auto* svgSvgElement = dynamicDowncast<SVGSVGElement>(renderElement.element()))
        return svgSvgElement;
    if (auto* svgRoot = dynamicDowncast<RenderSVGRoot>(renderElement))
        return &svgRoot->svgSVGElement();
    if (auto* svgRoot = dynamicDowncast<LegacyRenderSVGRoot>(renderElement))
        return &svgRoot->svgSVGElement();

    return nullptr;
}

void RenderView::updatePlayStateForAllAnimations(const IntRect& visibleRect)
{
    bool animationEnabled = page().imageAnimationEnabled();
    for (CheckedRef renderElement : descendantsOfType<RenderElement>(*this)) {
        bool needsRepaint = false;
        bool shouldAnimate = animationEnabled && renderElement->isVisibleInDocumentRect(visibleRect);
        bool hasPausedAnimation = renderElement->hasPausedImageAnimations();
        bool shouldResume = shouldAnimate && hasPausedAnimation;
        bool shouldPause = !hasPausedAnimation;
        bool hasAnimation = false;

        RefPtr imageElement = dynamicDowncast<HTMLImageElement>(renderElement->element());
        renderElement->forEachStyleImage([&](Style::Image& image) {
            if (image.drawsSVGImage()) {
                if (shouldResume)
                    image.startAnimation();
                else if (shouldPause)
                    image.stopAnimation();
                hasAnimation = true;
            } else if (image.isAnimated()) {
                // Override any individual animation play state that may have been set.
                if (imageElement)
                    imageElement->setAnimationOverride(ImageAnimationOverride::None);
                else
                    image.clearAnimationOverride();

                // Animations of this type require a repaint to be paused or resumed.
                if (shouldResume || shouldPause)
                    needsRepaint = true;
                hasAnimation = true;
            }
        });

        if (hasAnimation && shouldResume)
            removeRendererWithPausedImageAnimations(renderElement);
        else if (hasAnimation && shouldPause)
            addRendererWithPausedImageAnimations(renderElement);

        if (needsRepaint)
            renderElement->repaint();

        if (RefPtr svgSvgElement = svgSvgElementFrom(renderElement)) {
            if (shouldAnimate) {
                svgSvgElement->unpauseAnimations();
                m_SVGSVGElementsWithPausedImageAnimation.remove(*svgSvgElement);
            } else {
                svgSvgElement->pauseAnimations();
                m_SVGSVGElementsWithPausedImageAnimation.add(*svgSvgElement);
            }
        }
    }
}

RenderView::RepaintRegionAccumulator::RepaintRegionAccumulator(RenderView* view)
{
    if (!view)
        return;

    m_wasAccumulatingRepaintRegion = !!view->m_accumulatedRepaintRegion;
    if (!m_wasAccumulatingRepaintRegion)
        view->m_accumulatedRepaintRegion = makeUnique<Region>();
    m_view = *view;
}

RenderView::RepaintRegionAccumulator::~RepaintRegionAccumulator()
{
    if (m_wasAccumulatingRepaintRegion)
        return;
    if (CheckedPtr view = m_view)
        view->flushAccumulatedRepaintRegion();
}

unsigned RenderView::pageNumberForBlockProgressionOffset(int offset) const
{
    int columnNumber = 0;
    const Pagination& pagination = page().pagination();
    if (pagination.mode == Pagination::Mode::Unpaginated)
        return columnNumber;

    bool progressionIsInline = false;
    bool progressionIsReversed = false;

    if (multiColumnFlow()) {
        progressionIsInline = multiColumnFlow()->progressionIsInline();
        progressionIsReversed = multiColumnFlow()->progressionIsReversed();
    } else
        return columnNumber;

    if (!progressionIsInline) {
        if (!progressionIsReversed)
            columnNumber = (pagination.pageLength + pagination.gap - offset) / (pagination.pageLength + pagination.gap);
        else
            columnNumber = offset / (pagination.pageLength + pagination.gap);
    }

    return columnNumber;
}

unsigned RenderView::pageCount() const
{
    const Pagination& pagination = page().pagination();
    if (pagination.mode == Pagination::Mode::Unpaginated)
        return 0;

    if (multiColumnFlow() && multiColumnFlow()->firstMultiColumnSet())
        return multiColumnFlow()->firstMultiColumnSet()->columnCount();

    return 0;
}

void RenderView::registerBoxWithScrollSnapPositions(const RenderBox& box)
{
    m_boxesWithScrollSnapPositions.add(box);
}

void RenderView::unregisterBoxWithScrollSnapPositions(const RenderBox& box)
{
    m_boxesWithScrollSnapPositions.remove(box);
}

void RenderView::registerContainerQueryBox(const RenderBox& box)
{
    m_containerQueryBoxes.add(box);
}

void RenderView::unregisterContainerQueryBox(const RenderBox& box)
{
    m_containerQueryBoxes.remove(box);
}

void RenderView::registerScrollStateQueryBox(const RenderBox& box)
{
    m_scrollStateQueryBoxes.add(box);
}

void RenderView::unregisterScrollStateQueryBox(const RenderBox& box)
{
    m_scrollStateQueryBoxes.remove(box);
}

void RenderView::registerAnchor(const RenderBoxModelObject& renderer)
{
    m_anchors.add(renderer);
}

void RenderView::unregisterAnchor(const RenderBoxModelObject& renderer)
{
    m_anchors.remove(renderer);
}

void RenderView::registerPositionTryBox(const RenderBox& box)
{
    m_positionTryBoxes.add(box);
}

void RenderView::unregisterPositionTryBox(const RenderBox& box)
{
    m_positionTryBoxes.remove(box);

    // Explicitly forget the last successful position option here, so if the box
    // ever comes back (i.e display: none to non-none), we don't accidentally reuse
    // the last successful position option.
    if (auto styleable = Styleable::fromRenderer(box))
        protect(document().styleScope())->forgetLastSuccessfulPositionOptionIndex(*styleable);
}

void RenderView::addCounterNeedingUpdate(RenderCounter& renderer)
{
    m_countersNeedingUpdate.add(renderer);
}

SingleThreadWeakHashSet<RenderCounter> RenderView::takeCountersNeedingUpdate()
{
    return std::exchange(m_countersNeedingUpdate, { });
}

void RenderView::addRendererNeedingCounterNodes(RenderElement& renderer)
{
    m_renderersNeedingCounterNodes.add(renderer);
}

SingleThreadWeakHashSet<RenderElement> RenderView::takeRenderersNeedingCounterNodes()
{
    return std::exchange(m_renderersNeedingCounterNodes, { });
}

SingleThreadWeakPtr<RenderBlockFlow> RenderView::viewTransitionContainingBlock() const
{
    return m_viewTransitionContainingBlock;
}

void RenderView::setViewTransitionContainingBlock(RenderBlockFlow& renderer)
{
    m_viewTransitionContainingBlock = renderer;
}

void RenderView::addViewTransitionGroup(const AtomString& name, RenderBox& group)
{
    m_viewTransitionGroups.set(name, &group);
}

void RenderView::removeViewTransitionGroup(const AtomString& name)
{
    m_viewTransitionGroups.remove(name);
}

RenderBox* RenderView::viewTransitionGroupForName(const AtomString& name)
{
    return m_viewTransitionGroups.get(name);
}

} // namespace WebCore
