/*
 * Copyright (C) 1999 Lars Knoll (knoll@kde.org)
 *           (C) 1999 Antti Koivisto (koivisto@kde.org)
 *           (C) 2005 Allan Sandfeld Jensen (kde@carewolf.com)
 * Copyright (C) 2005-2025 Samuel Weinig (sam@webkit.org)
 * Copyright (C) 2005-2025 Apple Inc. All rights reserved.
 * Copyright (C) 2015-2019 Google Inc. All rights reserved.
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
 *
 */

#include "config.h"
#include "RenderBox.h"

#include "AnchorPositionEvaluator.h"
#include "BackgroundPainter.h"
#include "BorderPainter.h"
#include "BorderShape.h"
#include "ContainerNodeInlines.h"
#include "CSSFilter.h"
#include "CSSFontSelector.h"
#include "Document.h"
#include "EditingInlines.h"
#include "EventHandler.h"
#include "FlexFormattingUtils.h"
#include "FloatQuad.h"
#include "FloatRoundedRect.h"
#include "FloatingObjects.h"
#include "FontBaseline.h"
#include "FormControlsBoundaryTypesInlines.h"
#include "GraphicsContext.h"
#include "HTMLBodyElement.h"
#include "HTMLButtonElement.h"
#include "HTMLFieldSetElement.h"
#include "HTMLFrameOwnerElement.h"
#include "HTMLHtmlElement.h"
#include "HTMLImageElement.h"
#include "HTMLInputElement.h"
#include "HTMLLegendElement.h"
#include "HTMLNames.h"
#include "HTMLSelectElement.h"
#include "HTMLTableElement.h"
#include "HTMLTextAreaElement.h"
#include "HitTestResult.h"
#include "InlineIteratorBoxInlines.h"
#include "InlineIteratorInlineBox.h"
#include "InlineIteratorLineBox.h"
#include "InlineRunAndOffset.h"
#include "LayoutIntegrationLineLayout.h"
#include "LegacyRenderSVGResourceClipper.h"
#include "LineClampUpdater.h"
#include "LocalFrame.h"
#include "LocalFrameViewInlines.h"
#include "Page.h"
#include "PaintInfo.h"
#include "PositionedLayoutConstraints.h"
#include "RenderBlockFlowInlines.h"
#include "RenderBlockInlines.h"
#include "RenderBoxFragmentInfo.h"
#include "RenderBoxInlines.h"
#include "RenderChildIterator.h"
#include "RenderDeprecatedFlexibleBox.h"
#include "RenderElementInlines.h"
#include "RenderElementStyleInlines.h"
#include "RenderFlexibleBox.h"
#include "RenderFragmentContainer.h"
#include "RenderGeometryMap.h"
#include "RenderGrid.h"
#include "RenderImage.h"
#include "RenderIterator.h"
#include "RenderLayerCompositor.h"
#include "RenderLayerInlines.h"
#include "RenderLayerScrollableArea.h"
#include "RenderLayoutState.h"
#include "RenderListItem.h"
#include "RenderMathMLBlock.h"
#include "RenderMultiColumnFlow.h"
#include "RenderObjectInlines.h"
#include "RenderSVGResourceClipper.h"
#include "RenderTableCellInlines.h"
#include "RenderTableCell.h"
#include "RenderTheme.h"
#include "RenderView.h"
#include "ResizeObserverSize.h"
#include "SVGClipPathElement.h"
#include "SVGElementTypeHelpers.h"
#include "ScrollAnimator.h"
#include "ScrollbarTheme.h"
#include "ScrollbarsController.h"
#include "Settings.h"
#include "StyleBackgroundImageSizing.h"
#include "StyleBoxShadow.h"
#include "StyleComputedStyle+GettersInlines.h"
#include "StyleComputedStyle+InitialInlines.h"
#include "StylePrimitiveNumericTypes+Evaluation.h"
#include "StylePrimitiveNumericTypes+EvaluationMinimum.h"
#include "StyleSelfAlignmentData.h"
#include "StyleSizing.h"
#include "StyleTransformResolver.h"
#include "TransformOperationData.h"
#include "TransformState.h"
#include <algorithm>
#include <math.h>
#include <wtf/Assertions.h>
#include <wtf/RuntimeApplicationChecks.h>
#include <wtf/ScopedLambda.h>
#include <wtf/StackStats.h>
#include <wtf/TZoneMallocInlines.h>

#if ENABLE(SPATIAL_PORTAL)
#include "ElementAncestorIteratorInlines.h"
#include "HTMLModelElement.h"
#include "SpatialPortalController.h"
#include "StylePortalTransform.h"
#include "TypedElementDescendantIteratorInlines.h"
#endif

#if ENABLE(SMART_IMAGE_RESIZER)
#include <WebKitAdditions/RenderBoxAdditions.cpp>
#endif

namespace WebCore {

WTF_MAKE_TZONE_ALLOCATED_IMPL(RenderBox);

struct SameSizeAsRenderBox : public RenderBoxModelObject {
    virtual ~SameSizeAsRenderBox() = default;
    LayoutRect borderBoxRectInContainer;
    LayoutBoxExtent marginBox;
    LayoutUnit preferredLogicalWidths[2];
    void* pointers[2];
};

static_assert(sizeof(RenderBox) == sizeof(SameSizeAsRenderBox), "RenderBox should stay small");

using namespace HTMLNames;

struct RenderBoxOverridingSizes {
    WTF_MAKE_TZONE_ALLOCATED_INLINE(RenderBoxOverridingSizes);
public:
    std::optional<LayoutUnit> borderBoxLogicalWidth;
    std::optional<LayoutUnit> borderBoxLogicalHeight;
    std::optional<Style::PreferredSize> logicalWidthForFlexBasisComputation;
    std::optional<Style::PreferredSize> logicalHeightForFlexBasisComputation;
    // FIXME: We should store these based on physical direction.
    std::optional<RenderBox::GridAreaSize> gridAreaContentLogicalWidth;
    std::optional<RenderBox::GridAreaSize> gridAreaContentLogicalHeight;
};

// Size of border belt for autoscroll. When mouse pointer in border belt,
// autoscroll is started.
static const int autoscrollBeltSize = 20;
static const unsigned backgroundObscurationTestMaxDepth = 4;

bool RenderBox::s_hadNonVisibleOverflow = false;

#if ASSERT_ENABLED
static bool canHaveBoxInfoInFragment(auto& renderer)
{
    return !renderer.isFloating()
        && !renderer.isBlockLevelReplacedOrAtomicInline()
        && !renderer.isInline()
        && !renderer.isRenderTableCell()
        && renderer.isRenderBlock()
        && !renderer.isRenderSVGBlock();
}
#endif

RenderBox::RenderBox(Type type, Element& element, UniqueRef<Style::ComputedStyle>&& style, OptionSet<TypeFlag> flags, TypeSpecificFlags typeSpecificFlags)
    : RenderBoxModelObject(type, element, WTF::move(style), flags | TypeFlag::IsBox, typeSpecificFlags)
{
    ASSERT(isRenderBox());
}

RenderBox::RenderBox(Type type, Document& document, UniqueRef<Style::ComputedStyle>&& style, OptionSet<TypeFlag> flags, TypeSpecificFlags typeSpecificFlags)
    : RenderBoxModelObject(type, document, WTF::move(style), flags | TypeFlag::IsBox, typeSpecificFlags)
{
    ASSERT(isRenderBox());
}

// Do not add any code in below destructor. Add it to willBeDestroyed() instead.
RenderBox::~RenderBox() = default;

void RenderBox::willBeDestroyed()
{
    if (frame().eventHandler().autoscrollRenderer() == this)
        protect(frame().eventHandler())->stopAutoscrollTimer(true);

    if (hasInitializedStyle()) {
        if (!style().scrollSnapAlign().isNone())
            protect(view())->unregisterBoxWithScrollSnapPositions(*this);
        if (style().containerType().hasSizeContainment())
            protect(view())->unregisterContainerQueryBox(*this);
        if (style().containerType().hasScrollState())
            protect(view())->unregisterScrollStateQueryBox(*this);
        if (!style().anchorNames().isNone())
            protect(view())->unregisterAnchor(*this);
        if (!style().positionTryFallbacks().isNone())
            protect(view())->unregisterPositionTryBox(*this);
        if (Style::AnchorPositionEvaluator::isAnchorPositioned(style())) // Keep this in sync with styleDidChange().
            protect(layoutContext())->unregisterAnchorScrollAdjusterFor(*this);
        if (hasPotentiallyScrollableOverflow()) // Keep this in sync with AnchorScrollAdjuster::addSnapshot() calls.
            protect(layoutContext())->removeScrollerFromAnchorScrollAdjusters(*this);
    }

#if ENABLE(SPATIAL_PORTAL)
    if (hasInitializedStyle() && style().spatial() == SpatialType::Portal && !renderTreeBeingDestroyed()) {
        if (RefPtr element = this->element())
            element->clearSpatialPortalController();
    }
#endif

    RenderBoxModelObject::willBeDestroyed();
}

RenderFragmentContainer* RenderBox::clampToStartAndEndFragments(RenderFragmentContainer* fragment) const
{
    CheckedPtr fragmentedFlow = enclosingFragmentedFlow();

    ASSERT(isRenderView() || (fragment && fragmentedFlow));
    if (isRenderView())
        return fragment;

    // We need to clamp to the block, since we want any lines or blocks that overflow out of the
    // logical top or logical bottom of the block to size as though the border box in the first and
    // last fragments extended infinitely. Otherwise the lines are going to size according to the fragments
    // they overflow into, which makes no sense when this block doesn't exist in |fragment| at all.
    RenderFragmentContainer* startFragment = nullptr;
    RenderFragmentContainer* endFragment = nullptr;
    if (!fragmentedFlow->getFragmentRangeForBox(*this, startFragment, endFragment))
        return fragment;

    if (fragment->logicalTopForFragmentedFlowContent() < startFragment->logicalTopForFragmentedFlowContent())
        return startFragment;
    if (fragment->logicalTopForFragmentedFlowContent() > endFragment->logicalTopForFragmentedFlowContent())
        return endFragment;

    return fragment;
}

bool RenderBox::hasFragmentRangeInFragmentedFlow() const
{
    if (CheckedPtr fragmentedFlow = enclosingFragmentedFlow(); fragmentedFlow && fragmentedFlow->hasValidFragmentInfo())
        return fragmentedFlow->hasCachedFragmentRangeForBox(*this);

    return false;
}

NODELETE static RenderBlockFlow* outermostBlockContainingFloatingObject(RenderBox& box)
{
    ASSERT(box.isFloating());
    RenderBlockFlow* parentBlock = nullptr;
    for (auto& ancestor : ancestorsOfType<RenderBlockFlow>(box)) {
        if (!parentBlock || ancestor.containsFloat(box))
            parentBlock = &ancestor;
    }
    return parentBlock;
}

void RenderBox::removeFloatingAndInvalidateForLayout()
{
    ASSERT(isFloating());

    if (renderTreeBeingDestroyed())
        return;

    if (CheckedPtr ancestor = outermostBlockContainingFloatingObject(*this)) {
        ancestor->markSiblingsWithFloatsForLayout(this);
        ancestor->markAllDescendantsWithFloatsForLayout(this, false);
    }
}

void RenderBox::removeFloatingOrOutOfFlowChildFromBlockLists()
{
    ASSERT(!renderTreeBeingDestroyed());

    if (isFloating())
        return removeFloatingAndInvalidateForLayout();

    if (isOutOfFlowPositioned())
        return RenderBoxModelObject::removeOutOfFlowBox(*this);

    ASSERT_NOT_REACHED();
}

void RenderBox::styleWillChange(Style::Difference diff, const Style::ComputedStyle& newStyle)
{
    s_hadNonVisibleOverflow = hasNonVisibleOverflow();

    const Style::ComputedStyle* oldStyle = hasInitializedStyle() ? &style() : nullptr;
    if (oldStyle) {
        // The background of the root element or the body element could propagate up to
        // the canvas. Issue full repaint, when our style changes substantially.
        if (diff >= Style::DifferenceResult::Repaint && (isDocumentElementRenderer() || isBody())) {
            view().repaintRootContents();
            if (Style::hasEntirelyFixedBackground(oldStyle->backgroundLayers()) != Style::hasEntirelyFixedBackground(newStyle.backgroundLayers()))
                view().compositor().rootLayerConfigurationChanged();
        }

        // When a layout hint happens and an object's position style changes, we have to do a layout
        // to dirty the render tree using the old position value now.
        if (diff == Style::DifferenceResult::Layout && parent() && oldStyle->position() != newStyle.position()) {
            if (!oldStyle->hasOutOfFlowPosition() && newStyle.hasOutOfFlowPosition()) {
                // We are about to go out of flow. Before that takes place, we need to mark the
                // current containing block chain for preferred widths recalculation.
                setNeedsLayoutAndInvalidateContentLogicalWidths();
                if (CheckedPtr flexContainer = dynamicDowncast<RenderFlexibleBox>(parent()))
                    flexContainer->flexItemWillBeRemoved(*this);
                if (isInTopLayerOrBackdrop(style(), element())) {
                    // Since top layer's containing block is driven by the associated element's state (see Element::isInTopLayerOrBackdrop)
                    // and this state is set before styleWillChange call, dirtying ancestors starting from _this_ fails to mark the current ancestor chain properly.
                    parent()->setChildNeedsLayout();
                }
            } else
                scheduleLayout(markContainingBlocksForLayout());

            if (oldStyle->position() != PositionType::Static && newStyle.hasOutOfFlowPosition())
                parent()->setChildNeedsLayout();
            if (isFloating() && !isOutOfFlowPositioned() && newStyle.hasOutOfFlowPosition())
                removeFloatingOrOutOfFlowChildFromBlockLists();
        }
    } else if (isBody())
        view().repaintRootContents();

    bool boxContributesSnapPositions = !newStyle.scrollSnapAlign().isNone();
    if (boxContributesSnapPositions || (oldStyle && !oldStyle->scrollSnapAlign().isNone())) {
        if (boxContributesSnapPositions)
            view().registerBoxWithScrollSnapPositions(*this);
        else
            view().unregisterBoxWithScrollSnapPositions(*this);
    }

    if (newStyle.containerType().hasSizeContainment())
        view().registerContainerQueryBox(*this);
    else if (oldStyle && oldStyle->containerType().hasSizeContainment())
        view().unregisterContainerQueryBox(*this);

    // A pseudo-element is never selected as a query container, so there is nothing to track for it.
    if (newStyle.containerType().hasScrollState() && nonPseudoElement())
        view().registerScrollStateQueryBox(*this);
    else if (oldStyle && oldStyle->containerType().hasScrollState())
        view().unregisterScrollStateQueryBox(*this);

    if (!newStyle.positionTryFallbacks().isNone() && newStyle.hasOutOfFlowPosition())
        view().registerPositionTryBox(*this);
    else if (oldStyle && !oldStyle->positionTryFallbacks().isNone() && oldStyle->hasOutOfFlowPosition())
        view().unregisterPositionTryBox(*this);

    if (oldStyle && Style::AnchorPositionEvaluator::isAnchorPositioned(newStyle) != Style::AnchorPositionEvaluator::isAnchorPositioned(*oldStyle))
        view().frameView().clearCachedHasAnchorPositionedViewportConstrainedObjects();

    RenderBoxModelObject::styleWillChange(diff, newStyle);
}

void RenderBox::invalidateAncestorBackgroundObscurationStatus()
{
    auto parentToInvalidate = parent();
    for (unsigned i = 0; i < backgroundObscurationTestMaxDepth && parentToInvalidate; ++i) {
        parentToInvalidate->invalidateBackgroundObscurationStatus();
        parentToInvalidate = parentToInvalidate->parent();
    }
}

#if ENABLE(SPATIAL_PORTAL)
static bool isNestedInsideSpatialPortal(const Element& element)
{
    for (Ref ancestor : ancestorsOfType<Element>(element)) {
        if (ancestor->establishesSpatialPortal())
            return true;
    }
    return false;
}

static PortalActionKind portalActionKind(PortalActionType portalAction)
{
    switch (portalAction) {
    case PortalActionType::None:
        return PortalActionKind::None;
    case PortalActionType::Orbit:
        return PortalActionKind::Orbit;
    }
    RELEASE_ASSERT_NOT_REACHED();
}

// `portal-action: orbit` requires `auto` to be part of the `portal-transform`.
static PortalActionKind usedPortalActionKind(PortalActionKind portalAction, const Style::PortalTransform& portalTransform)
{
    if (!portalTransform.hasAuto())
        return PortalActionKind::None;
    return portalAction;
}

static void pushSpatialPortalProperties(Element& element, const RenderBox& box)
{
    auto& style = box.style();
    if (CheckedPtr controller = element.spatialPortalController()) {
        controller->updatePortalTransform(box);
        controller->setPortalAction(usedPortalActionKind(portalActionKind(style.portalAction()), style.portalTransform()));
    }
}

#if ENABLE(MODEL_ELEMENT_ENVIRONMENT_MAP)
static void notifyEnvironmentMapStyleDidChange(Element& element)
{
    if (CheckedPtr controller = element.spatialPortalController())
        controller->environmentMapStyleDidChange();
}
#endif

static void updateSpatialPortalController(Element& element)
{
    bool hadController = element.establishesSpatialPortal();

    CheckedPtr box = dynamicDowncast<RenderBox>(element.renderer());
    if (box && box->style().spatial() == SpatialType::Portal && !isNestedInsideSpatialPortal(element))
        element.ensureSpatialPortalController();
    else
        element.clearSpatialPortalController();

    if (box && hadController != element.establishesSpatialPortal()) {
        pushSpatialPortalProperties(element, *box);
#if ENABLE(MODEL_ELEMENT_ENVIRONMENT_MAP)
        notifyEnvironmentMapStyleDidChange(element);
#endif

        if (CheckedPtr layer = box->layer()) {
            layer->setNeedsCompositingConfigurationUpdate();
            layer->setDescendantsNeedCompositingRequirementsTraversal();
        }
    }
}

static void spatialPortalStyleDidChange(Element& element)
{
    updateSpatialPortalController(element);

    for (Ref descendant : descendantsOfType<Element>(element)) {
        if (CheckedPtr box = dynamicDowncast<RenderBox>(descendant->renderer()); box && box->style().spatial() == SpatialType::Portal)
            updateSpatialPortalController(descendant);
    }

    for (Ref model : descendantsOfType<HTMLModelElement>(element))
        model->spatialPortalContextDidChange();
}
#endif

void RenderBox::styleDidChange(Style::Difference diff, const Style::ComputedStyle* oldStyle)
{
    RenderBoxModelObject::styleDidChange(diff, oldStyle);

    const Style::ComputedStyle& newStyle = style();
    if (needsLayout() && oldStyle) {
        RenderBlock::removePercentHeightDescendant(*this);

        // Normally we can do optimized positioning layout for absolute/fixed positioned objects. There is one special case, however, which is
        // when the positioned object's margin-before is changed. In this case the parent has to get a layout in order to run margin collapsing
        // to determine the new static position.
        if (isOutOfFlowPositioned() && newStyle.hasStaticBlockPosition(isHorizontalWritingMode()) && oldStyle->marginBefore() != newStyle.marginBefore()
            && parent() && !parent()->normalChildNeedsLayout())
            parent()->setChildNeedsLayout();
    }

#if ENABLE(SMART_IMAGE_RESIZER)
    if (imageResizerNeedsUpdateDueToStyleChange(oldStyle, newStyle))
        view().setSmartImageResizerNeedsUpdate();
#endif

    if (RenderBlock::hasPercentHeightContainerMap() && firstChild() && oldStyle && oldStyle->writingMode().isHorizontal() != newStyle.writingMode().isHorizontal())
        RenderBlock::clearPercentHeightDescendantsFrom(*this);

    // If our zoom factor changes and we have a defined scrollLeft/Top, we need to adjust that value into the
    // new zoomed coordinate space.
    if (hasNonVisibleOverflow() && layer() && oldStyle && oldStyle->usedZoom() != newStyle.usedZoom()) {
        if (CheckedPtr scrollableArea = layer()->scrollableArea()) {
            ScrollPosition scrollPosition = scrollableArea->scrollPosition();
            float zoomScaleFactor = newStyle.usedZoom() / oldStyle->usedZoom();
            scrollPosition.scale(zoomScaleFactor);
            scrollableArea->setPostLayoutScrollPosition(scrollPosition);
        }
    }

    if (layer() && oldStyle && oldStyle->shouldPlaceVerticalScrollbarOnLeft() != newStyle.shouldPlaceVerticalScrollbarOnLeft()) {
        if (CheckedPtr scrollableArea = layer()->scrollableArea())
            scrollableArea->scrollbarsController().scrollbarLayoutDirectionChanged(shouldPlaceVerticalScrollbarOnLeft() ? UserInterfaceLayoutDirection::RTL : UserInterfaceLayoutDirection::LTR);
    }

    bool isDocElementRenderer = isDocumentElementRenderer();

    if (layer() && oldStyle && oldStyle->scrollbarWidth() != newStyle.scrollbarWidth()) {
        if (isDocElementRenderer)
            view().frameView().scrollbarWidthChanged(Style::toPlatform(newStyle.scrollbarWidth()));
        else if (CheckedPtr scrollableArea = layer()->scrollableArea())
            scrollableArea->scrollbarWidthChanged(Style::toPlatform(newStyle.scrollbarWidth()));
    }

    if (layer() && oldStyle && oldStyle->scrollbarColor() != newStyle.scrollbarColor()) {
        std::optional<ScrollbarColor> scrollbarColor;

        if (auto value = newStyle.scrollbarColor().tryValue()) {
            Style::ColorResolver colorResolver { newStyle };
            scrollbarColor = ScrollbarColor {
                .thumbColor = colorResolver.colorResolvingCurrentColorApplyingColorFilter(value->thumb),
                .trackColor = colorResolver.colorResolvingCurrentColorApplyingColorFilter(value->track)
            };
        }

        if (isDocElementRenderer)
            view().frameView().scrollbarColorDidChange(scrollbarColor);
        else if (auto* scrollableArea = layer()->scrollableArea())
            scrollableArea->scrollbarColorDidChange(scrollbarColor);
    }

#if ENABLE(DARK_MODE_CSS)
    if (layer() && oldStyle && oldStyle->colorScheme() != newStyle.colorScheme()) {
        if (CheckedPtr scrollableArea = layer()->scrollableArea())
            scrollableArea->invalidateScrollbars();
    }
#endif

    // Our opaqueness might have changed without triggering layout.
    if (diff >= Style::DifferenceResult::Repaint && diff <= Style::DifferenceResult::RepaintLayer)
        invalidateAncestorBackgroundObscurationStatus();

    bool isBodyRenderer = isBody();

    if (isDocElementRenderer || isBodyRenderer) {
        view().frameView().recalculateScrollbarOverlayStyle();

        if (diff != Style::DifferenceResult::Equal)
            view().compositor().rootOrBodyStyleChanged(*this, oldStyle);
    }

    if ((oldStyle && !oldStyle->shapeOutside().isNone()) || !style().shapeOutside().isNone())
        updateShapeOutsideInfoAfterStyleChange(style(), oldStyle, diff);
    updateGridPositionAfterStyleChange(style(), oldStyle);

    // Changing the position from/to absolute can potentially create/remove flex/grid items, as absolutely positioned
    // children of a flex/grid box are out-of-flow, and thus, not flex/grid items. This means that we need to clear
    // any override content size set by our container, because it would likely be incorrect after the style change.
    if (isOutOfFlowPositioned() && parent() && parent()->style().display().isFlexibleBoxIncludingDeprecatedOrGridFormattingContextBox())
        clearOverridingSize();

    if (oldStyle && oldStyle->hasOutOfFlowPosition() != style().hasOutOfFlowPosition()) {
        clearGridAreaContentSize();
        if (auto* containingBlock = this->containingBlock(); containingBlock && oldStyle->hasOutOfFlowPosition()) {
            // When going from out-of-flow to inflow, the containing block gains new descendant content and its preferred width becomes invalid.
            containingBlock->setNeedsLayoutAndInvalidateContentLogicalWidths();
        }
    }
    if (oldStyle && Style::AnchorPositionEvaluator::isAnchorPositioned(*oldStyle)
        && !Style::AnchorPositionEvaluator::isAnchorPositioned(style())) {
        // Only out-of-flow code manages these, so if we're changing we need to clear them.
        // Keep this in sync with willBeDestroyed().
        layoutContext().unregisterAnchorScrollAdjusterFor(*this);
    }

    if ((layer() && diff == Style::DifferenceResult::Layout && hasNonVisibleOverflow())
        || (oldStyle && oldStyle->isOverflowVisible() != style().isOverflowVisible()))
        layoutContext().invalidateAnchorDependenciesForScroller(*this);

#if ENABLE(SPATIAL_PORTAL)
    if (RefPtr element = this->element()) {
        auto oldSpatial = oldStyle ? oldStyle->spatial() : SpatialType::None;
        if (oldSpatial != newStyle.spatial())
            spatialPortalStyleDidChange(*element);

        if (newStyle.spatial() == SpatialType::Portal) {
            pushSpatialPortalProperties(*element, *this);
#if ENABLE(MODEL_ELEMENT_ENVIRONMENT_MAP)
            if (!oldStyle || oldStyle->environmentMap() != newStyle.environmentMap())
                notifyEnvironmentMapStyleDidChange(*element);
#endif
        }
    }
#endif
}

NODELETE static bool hasEquivalentGridPositioningStyle(const Style::ComputedStyle& style, const Style::ComputedStyle& oldStyle)
{
    return oldStyle.gridItemColumnStart() == style.gridItemColumnStart()
        && oldStyle.gridItemColumnEnd() == style.gridItemColumnEnd()
        && oldStyle.gridItemRowStart() == style.gridItemRowStart()
        && oldStyle.gridItemRowEnd() == style.gridItemRowEnd()
        && oldStyle.order() == style.order()
        && oldStyle.hasOutOfFlowPosition() == style.hasOutOfFlowPosition()
        && (oldStyle.gridTemplateColumns().subgrid == style.gridTemplateColumns().subgrid || style.gridTemplateColumns().orderedNamedLines.map.isEmpty())
        && (oldStyle.gridTemplateRows().subgrid == style.gridTemplateRows().subgrid || style.gridTemplateRows().orderedNamedLines.map.isEmpty());
}

void RenderBox::updateGridPositionAfterStyleChange(const Style::ComputedStyle& style, const Style::ComputedStyle* oldStyle)
{
    if (!oldStyle)
        return;
    CheckedPtr parentGrid = dynamicDowncast<RenderGrid>(parent());
    if (!parentGrid)
        return;

    // Positioned items don't participate on the layout of the grid,
    // so we don't need to mark the grid as dirty if they change positions.
    if ((oldStyle->hasOutOfFlowPosition() && style.hasOutOfFlowPosition()) || hasEquivalentGridPositioningStyle(style, *oldStyle))
        return;

    // It should be possible to not dirty the grid in some cases (like moving an
    // explicitly placed grid item).
    // For now, it's more simple to just always recompute the grid.
    parentGrid->setNeedsItemPlacement();
}

void RenderBox::updateShapeOutsideInfoAfterStyleChange(const Style::ComputedStyle& style, const Style::ComputedStyle* oldStyle, Style::Difference diff)
{
    Style::ShapeOutside shapeOutside = style.shapeOutside();
    Style::ShapeOutside oldShapeOutside = oldStyle ? oldStyle->shapeOutside() : Style::ComputedStyle::initialShapeOutside();

    if (diff <= Style::DifferenceResult::RecompositeLayer)
        return;

    if (shapeOutside.isNone())
        removeShapeOutsideInfo();
    else
        ensureShapeOutsideInfo().markShapeAsDirty();

    if (!shapeOutside.isNone() || shapeOutside != oldShapeOutside)
        markShapeOutsideDependentsForLayout();
}

void RenderBox::updateFromStyle()
{
    RenderBoxModelObject::updateFromStyle();

    const Style::ComputedStyle& styleToUse = style();
    bool isDocElementRenderer = isDocumentElementRenderer();
    bool isViewObject = isRenderView();

    // The root and the RenderView always paint their backgrounds/borders.
    if (isDocElementRenderer || isViewObject)
        setHasVisibleBoxDecorations(true);

    setFloating(!isOutOfFlowPositioned() && styleToUse.floating() != Float::None);

    // We also handle <body> and <html>, whose overflow applies to the viewport.
    if (!(effectiveOverflowX() == Overflow::Visible && effectiveOverflowY() == Overflow::Visible) && !isDocElementRenderer && isRenderBlock()) {
        bool boxHasNonVisibleOverflow = true;
        if (isBody()) {
            // Overflow on the body can propagate to the viewport under the following conditions.
            // (1) The root element is <html>.
            // (2) We are the primary <body> (can be checked by looking at document.body).
            // (3) The root element has visible overflow.
            // (4) No containment is set either on the body or on the html document element.
            Ref documentElement = *document().documentElement();
            auto& documentElementRenderer = *documentElement->renderer();
            if (is<HTMLHtmlElement>(documentElement)
                && document().body() == element()
                && documentElementRenderer.effectiveOverflowX() == Overflow::Visible
                && styleToUse.usedContain().isNone()
                && documentElementRenderer.style().usedContain().isNone()) {
                boxHasNonVisibleOverflow = false;
            }
        }
        // Check for overflow clip.
        // It's sufficient to just check one direction, since it's illegal to have visible on only one overflow value.
        if (boxHasNonVisibleOverflow) {
            if (!s_hadNonVisibleOverflow && hasRenderOverflow()) {
                // Erase the overflow.
                // Overflow changes have to result in immediate repaints of the entire layout overflow area because
                // repaints issued by removal of descendants get clipped using the updated style when they shouldn't.
                issueRepaint(visualOverflowRect(), ClipRepaintToLayer::Yes, ForceRepaint::Yes);
                issueRepaint(layoutOverflowRect(), ClipRepaintToLayer::Yes, ForceRepaint::Yes);
            }
            setHasNonVisibleOverflow();
        }
    }
    setHasTransformRelatedProperty(computeHasTransformRelatedProperty(styleToUse));
    setHasReflection(!styleToUse.boxReflect().isNone());
}

bool RenderBox::computeHasTransformRelatedProperty(const Style::ComputedStyle& styleToUse) const
{
    if (styleToUse.hasTransformRelatedProperty())
        return true;

    if (!settings().css3DTransformBackfaceVisibilityInteroperabilityEnabled())
        return false;

    if (styleToUse.backfaceVisibility() != BackfaceVisibility::Hidden)
        return false;

    if (!element())
        return false;

    auto* parent = element()->parentElement();
    if (!parent)
        return false;

    auto* parentRenderer = parent->renderer();
    if (!parentRenderer)
        return false;

    return parentRenderer->style().usedTransformStyle3D() == TransformStyle3D::Preserve3D;
}

void RenderBox::layout()
{
    StackStats::LayoutCheckPoint layoutCheckPoint;
    ASSERT(needsLayout());

    RenderObject* child = firstChild();
    if (!child) {
        clearNeedsLayout();
        return;
    }

    LayoutStateMaintainer statePusher(*this, locationOffset(), writingMode().isBlockFlipped());
    while (child) {
        if (child->needsLayout())
            downcast<RenderElement>(*child).layout();
        ASSERT(!child->needsLayout());
        child = child->nextSibling();
    }
    invalidateBackgroundObscurationStatus();
    clearNeedsLayout();
}

bool RenderBox::shouldResetLogicalHeightBeforeLayout() const
{
    // A flex item resets its logical height while its container is stretching items along the cross axis, so the
    // stretch relayout starts from a clean height. This runs inside the item's own layout, after its LayoutRepainter
    // has captured the pre-stretch bounds, so repaint stays minimal (see webkit.org/b/204380).
    auto* flexBoxParent = dynamicDowncast<RenderFlexibleBox>(parent());
    return flexBoxParent && flexBoxParent->isInCrossAxisStretchLayout();
}

void RenderBox::resetLogicalHeightBeforeLayoutIfNeeded()
{
    if (shouldResetLogicalHeightBeforeLayout())
        setLogicalHeight(0_lu);
}

static void setupWheelEventMonitor(RenderLayerScrollableArea& scrollableArea)
{
    Ref page = scrollableArea.layer().renderer().page();
    if (!page->isMonitoringWheelEvents())
        return;
    scrollableArea.scrollAnimator().setWheelEventTestMonitor(page->wheelEventTestMonitor());
}

void RenderBox::setScrollLeft(int newLeft, const ScrollPositionChangeOptions& options)
{
    if (!hasPotentiallyScrollableOverflow() || !layer())
        return;
    CheckedPtr scrollableArea = layer()->scrollableArea();
    ASSERT(scrollableArea);
    setupWheelEventMonitor(*scrollableArea);
    scrollableArea->scrollToXPosition(newLeft, options);
}

void RenderBox::setScrollTop(int newTop, const ScrollPositionChangeOptions& options)
{
    if (!hasPotentiallyScrollableOverflow() || !layer())
        return;
    CheckedPtr scrollableArea = layer()->scrollableArea();
    ASSERT(scrollableArea);
    setupWheelEventMonitor(*scrollableArea);
    scrollableArea->scrollToYPosition(newTop, options);
}

void RenderBox::setScrollPosition(const ScrollPosition& position, const ScrollPositionChangeOptions& options)
{
    if (!hasPotentiallyScrollableOverflow() || !layer())
        return;
    CheckedPtr scrollableArea = layer()->scrollableArea();
    ASSERT(scrollableArea);
    setupWheelEventMonitor(*scrollableArea);
    scrollableArea->setScrollPosition(position, options);
}

Vector<FloatRect> RenderBox::localBorderBoxRects() const
{
    return { FloatRect { { }, borderBoxSize() } };
}

void RenderBox::absoluteQuads(Vector<FloatQuad>& quads, bool* wasFixed) const
{
    if (CheckedPtr fragmentedFlow = enclosingFragmentedFlow(); fragmentedFlow && fragmentedFlow->absoluteQuadsForBox(quads, wasFixed, *this))
        return;

    RenderBoxModelObject::absoluteQuads(quads, wasFixed);
}

void RenderBox::applyTransform(TransformationMatrix& t, const Style::ComputedStyle& style, const FloatRect& boundingBox, OptionSet<Style::TransformResolverOption> options) const
{
    Style::TransformResolver::applyTransform(t, style, TransformOperationData(boundingBox, this), options);
}

void RenderBox::constrainLogicalMinMaxSizesByAspectRatio(LayoutUnit& computedMinSize, LayoutUnit& computedMaxSize, LayoutUnit computedSize, MinimumSizeIsAutomaticContentBased minimumSizeType, ConstrainDimension dimension) const
{
    std::tie(computedMinSize, computedMaxSize) = constrainLogicalMinMaxSizesByAspectRatioBody(computedMinSize, computedMaxSize, computedSize, minimumSizeType == MinimumSizeIsAutomaticContentBased::Yes, dimension == ConstrainDimension::Width);
}

LayoutRoundedRect::Radii RenderBox::borderRadii() const
{
    auto borderShape = BorderShape::shapeForBorderRect(usedStyle(), paddingBoxRectIncludingScrollbar());
    return borderShape.deprecatedRoundedRect().radii();
}

IntRect absoluteInteractionBounds(const RenderObject& renderer)
{
    if (CheckedPtr box = dynamicDowncast<RenderBox>(renderer)) {
        FloatRect rect;
        // FIXME: want borders or not?
        if (box->style().isOverflowVisible())
            rect = box->layoutOverflowRect();
        else
            rect = LayoutRect(box->borderLeft(), box->borderTop(), box->paddingBoxWidth(), box->paddingBoxHeight());
        return box->localToAbsoluteQuad(rect).enclosingBoundingBox();
    }

    auto borderWidths = renderer.usedStyle().borderWidths<float>();

    FloatRect boundingBox = renderer.absoluteBoundingBoxRect(true /* use transforms*/);
    // This is wrong. It's subtracting borders after converting to absolute coords on something that probably doesn't represent a rectangular element.
    boundingBox.move(borderWidths.left(), borderWidths.top());
    boundingBox.setWidth(boundingBox.width() - borderWidths.left() - borderWidths.right());
    boundingBox.setHeight(boundingBox.height() - borderWidths.bottom() - borderWidths.top());
    return enclosingIntRect(boundingBox);
}

#if ENABLE(CSS_TAP_HIGHLIGHT_COLOR)
Color tapHighlightColor(const RenderObject& renderer)
{
    return renderer.style().tapHighlightColorResolvingCurrentColor();
}
#endif

ScrollbarWidth scrollbarWidth(const RenderObject& renderer)
{
    return Style::toPlatform(renderer.style().scrollbarWidth());
}

LayoutRect RenderBox::outlineBoundsForRepaint(const RenderLayerModelObject* repaintContainer, const RenderGeometryMap* geometryMap) const
{
    auto box = localOutlineBoundsRepaintRect();

    if (repaintContainer != this) {
        FloatQuad containerRelativeQuad;
        if (geometryMap)
            containerRelativeQuad = geometryMap->mapToContainer(box, repaintContainer);
        else
            containerRelativeQuad = localToContainerQuad(FloatRect(box), repaintContainer);

        box = LayoutRect(containerRelativeQuad.boundingBox());
    }

    // FIXME: layoutDelta needs to be applied in parts before/after transforms and
    // repaint containers. https://bugs.webkit.org/show_bug.cgi?id=23308
    box.move(view().frameView().layoutContext().layoutDelta());

    return LayoutRect(snapRectToDevicePixels(box, document().deviceScaleFactor()));
}

bool RenderBox::scrollLayer(ScrollDirection direction, ScrollGranularity granularity, unsigned stepCount, Element** stopElement)
{
    CheckedPtr scrollableArea = layer() ? layer()->scrollableArea() : nullptr;
    if (scrollableArea && scrollableArea->scroll(direction, granularity, stepCount)) {
        if (stopElement)
            *stopElement = element();

        return true;
    }

    return false;
}

bool RenderBox::scroll(ScrollDirection direction, ScrollGranularity granularity, unsigned stepCount, Element** stopElement, RenderBox* startBox, const IntPoint& wheelEventAbsolutePoint)
{
    if (scrollLayer(direction, granularity, stepCount, stopElement))
        return true;

    if (stopElement && *stopElement && *stopElement == element())
        return true;

    CheckedPtr<RenderBoxModelObject> containingBlock = this->containingBlock();
    // Inline boxes don't scroll, so continue with their containing block.
    if (containingBlock && containingBlock->isInlineBox())
        containingBlock = containingBlock->containingBlock();

    if (containingBlock && !containingBlock->isRenderView())
        return downcast<RenderBox>(*containingBlock).scroll(direction, granularity, stepCount, stopElement, startBox, wheelEventAbsolutePoint);

    return false;
}

bool RenderBox::logicalScroll(ScrollLogicalDirection direction, ScrollGranularity granularity, unsigned stepCount, Element** stopElement)
{
    bool scrolled = false;

    if (CheckedPtr scrollableArea = layer() ? layer()->scrollableArea() : nullptr) {
#if PLATFORM(COCOA)
        // On Mac only we reset the inline direction position when doing a document scroll (e.g., hitting Home/End).
        if (granularity == ScrollGranularity::Document)
            scrolled = scrollableArea->scroll(logicalToPhysical(ScrollInlineDirectionBackward, isHorizontalWritingMode(), writingMode().isBlockFlipped()), ScrollGranularity::Document, stepCount);
#endif
        if (scrollableArea->scroll(logicalToPhysical(direction, isHorizontalWritingMode(), writingMode().isBlockFlipped()), granularity, stepCount))
            scrolled = true;

        if (scrolled) {
            if (stopElement)
                *stopElement = element();
            return true;
        }
    }

    if (stopElement && *stopElement && *stopElement == element())
        return true;

    CheckedPtr<RenderBoxModelObject> containingBlock = this->containingBlock();
    // Inline boxes don't scroll, so continue with their containing block.
    if (containingBlock && containingBlock->isInlineBox())
        containingBlock = containingBlock->containingBlock();
    if (containingBlock && !containingBlock->isRenderView())
        return downcast<RenderBox>(*containingBlock).logicalScroll(direction, granularity, stepCount, stopElement);
    return false;
}

void RenderBox::autoscroll(const IntPoint& position)
{
    if (layer())
        protect(layer())->autoscroll(position);
}

// There are two kinds of renderer that can autoscroll.
bool RenderBox::canAutoscroll() const
{
    if (isRenderView())
        return protect(view().frameView())->isScrollable();

    // Check for a box that can be scrolled in its own right.
    if (canBeScrolledAndHasScrollableArea())
        return true;

    return false;
}

// If specified point is in border belt, returned offset denotes direction of
// scrolling.
IntSize RenderBox::calculateAutoscrollDirection(const IntPoint& windowPoint) const
{
    IntRect box(absoluteBoundingBoxRect());
    Ref frameView = view().frameView();
    box.moveBy(frameView->scrollPosition());
    IntRect windowBox = frameView->contentsToWindow(box);

    IntPoint windowAutoscrollPoint = windowPoint;

    if (windowAutoscrollPoint.x() < windowBox.x() + autoscrollBeltSize)
        windowAutoscrollPoint.move(-autoscrollBeltSize, 0);
    else if (windowAutoscrollPoint.x() > windowBox.maxX() - autoscrollBeltSize)
        windowAutoscrollPoint.move(autoscrollBeltSize, 0);

    if (windowAutoscrollPoint.y() < windowBox.y() + autoscrollBeltSize)
        windowAutoscrollPoint.move(0, -autoscrollBeltSize);
    else if (windowAutoscrollPoint.y() > windowBox.maxY() - autoscrollBeltSize)
        windowAutoscrollPoint.move(0, autoscrollBeltSize);

    return windowAutoscrollPoint - windowPoint;
}

RenderBox* RenderBox::findAutoscrollable(RenderObject* renderer)
{
    while (renderer) {
        if (CheckedPtr box = dynamicDowncast<RenderBox>(*renderer); box && box->canAutoscroll())
            break;
        if (is<RenderView>(*renderer) && renderer->document().ownerElement())
            renderer = renderer->document().ownerElement()->renderer();
        else
            renderer = renderer->parent();
    }

    return dynamicDowncast<RenderBox>(renderer);
}

void RenderBox::panScroll(const IntPoint& source)
{
    if (CheckedPtr scrollableArea = layer() ? layer()->scrollableArea() : nullptr)
        scrollableArea->panScrollFromPoint(source);
}

bool RenderBox::applyCachedClipAndScrollPosition(RepaintRects& rects, const RenderLayerModelObject* container, const VisibleRectContext& context) const
{
    if (!context.scrollContainerClipRectAdjuster) {
        auto result = applyCachedClipAndScrollPositionBody(rects, container, context.options.toRaw(), false);
        rects = result.value;
        return result.hasValue;
    }
    auto* previous = swapActiveVisibleRectContext(&context);
    auto result = applyCachedClipAndScrollPositionBody(rects, container, context.options.toRaw(), true);
    swapActiveVisibleRectContext(previous);
    rects = result.value;
    return result.hasValue;
}

void RenderBox::computeIntrinsicLogicalWidthContributionsIfNeeded()
{
    if (!hasInvalidContentLogicalWidths())
        return;

    SetLayoutNeededForbiddenScope layoutForbiddenScope(*this);
    auto intrinsicWidthComputationScope = IntrinsicLogicalWidthComputationScope { view().frameView().layoutContext(), *this };
    auto [minContentLogicalWidth, maxContentLogicalWidth] = computeIntrinsicLogicalWidthContributions();

    // A RenderReplaced transfers sizes through its natural aspect ratio itself.
    if (!isRenderReplaced() && !style().logicalWidth().isFixed() && shouldComputeLogicalHeightFromAspectRatio())
        applyTransferredMinMaxSizesFromAspectRatio(minContentLogicalWidth, maxContentLogicalWidth);

    auto borderAndPadding = borderAndPaddingLogicalWidth();
    m_minContentLogicalWidthContribution = minContentLogicalWidth + borderAndPadding;
    m_maxContentLogicalWidthContribution = maxContentLogicalWidth + borderAndPadding;
    clearContentLogicalWidthsInvalidation();
}

std::pair<LayoutUnit, LayoutUnit> RenderBox::intrinsicLogicalWidthContributionsIgnoringMinMax() const
{
    const_cast<RenderBox&>(*this).computeIntrinsicLogicalWidthContributionsIfNeeded();
    return { m_minContentLogicalWidthContribution, m_maxContentLogicalWidthContribution };
}

LayoutUnit RenderBox::minContentLogicalWidthContribution() const
{
    auto [minContentLogicalWidthContribution, maxContentLogicalWidthContribution] = intrinsicLogicalWidthContributionsIgnoringMinMax();
    constrainIntrinsicLogicalWidthContributionsByMinMax(minContentLogicalWidthContribution, maxContentLogicalWidthContribution);
    return minContentLogicalWidthContribution;
}

LayoutUnit RenderBox::maxContentLogicalWidthContribution() const
{
    auto [minContentLogicalWidthContribution, maxContentLogicalWidthContribution] = intrinsicLogicalWidthContributionsIgnoringMinMax();
    constrainIntrinsicLogicalWidthContributionsByMinMax(minContentLogicalWidthContribution, maxContentLogicalWidthContribution);
    return maxContentLogicalWidthContribution;
}

RenderBoxOverridingSizes& RenderBox::ensureOverridingSizes()
{
    if (!m_overridingSizes)
        lazyInitialize(m_overridingSizes, makeUnique<RenderBoxOverridingSizes>());
    return *m_overridingSizes;
}

void RenderBox::setOverridingBorderBoxLogicalHeight(LayoutUnit height)
{
    ensureOverridingSizes().borderBoxLogicalHeight = height;
}

void RenderBox::setOverridingBorderBoxLogicalWidth(LayoutUnit width)
{
    ensureOverridingSizes().borderBoxLogicalWidth = width;
}

void RenderBox::clearOverridingBorderBoxLogicalHeight()
{
    if (m_overridingSizes)
        m_overridingSizes->borderBoxLogicalHeight = std::nullopt;
}

void RenderBox::clearOverridingBorderBoxLogicalWidth()
{
    if (m_overridingSizes)
        m_overridingSizes->borderBoxLogicalWidth = std::nullopt;
}

void RenderBox::clearOverridingSize()
{
    clearOverridingBorderBoxLogicalHeight();
    clearOverridingBorderBoxLogicalWidth();
}

std::optional<LayoutUnit> RenderBox::overridingBorderBoxLogicalWidth() const
{
    return m_overridingSizes ? m_overridingSizes->borderBoxLogicalWidth : std::nullopt;
}

std::optional<LayoutUnit> RenderBox::overridingBorderBoxLogicalHeight() const
{
    return m_overridingSizes ? m_overridingSizes->borderBoxLogicalHeight : std::nullopt;
}

std::optional<RenderBox::GridAreaSize> RenderBox::gridAreaContentWidth(WritingMode writingMode) const
{
    if (writingMode.isHorizontal())
        return gridAreaContentLogicalWidth();
    return gridAreaContentLogicalHeight();
}

std::optional<RenderBox::GridAreaSize> RenderBox::gridAreaContentHeight(WritingMode writingMode) const
{
    if (writingMode.isHorizontal())
        return gridAreaContentLogicalHeight();
    return gridAreaContentLogicalWidth();
}

std::optional<RenderBox::GridAreaSize> RenderBox::gridAreaContentLogicalWidth() const
{
    return m_overridingSizes ? m_overridingSizes->gridAreaContentLogicalWidth : std::nullopt;
}

std::optional<RenderBox::GridAreaSize> RenderBox::gridAreaContentLogicalHeight() const
{
    return m_overridingSizes ? m_overridingSizes->gridAreaContentLogicalHeight : std::nullopt;
}

void RenderBox::setGridAreaContentLogicalWidth(GridAreaSize logicalWidth)
{
    ensureOverridingSizes().gridAreaContentLogicalWidth = logicalWidth;
}

void RenderBox::setGridAreaContentLogicalHeight(GridAreaSize logicalHeight)
{
    ensureOverridingSizes().gridAreaContentLogicalHeight = logicalHeight;
}

void RenderBox::clearGridAreaContentSize()
{
    if (!m_overridingSizes)
        return;
    m_overridingSizes->gridAreaContentLogicalWidth = std::nullopt;
    m_overridingSizes->gridAreaContentLogicalHeight = std::nullopt;
}

void RenderBox::clearGridAreaContentLogicalHeight()
{
    if (m_overridingSizes)
        m_overridingSizes->gridAreaContentLogicalHeight = std::nullopt;
}

std::optional<Style::PreferredSize> RenderBox::overridingLogicalHeightForFlexBasisComputation() const
{
    return m_overridingSizes ? m_overridingSizes->logicalHeightForFlexBasisComputation : std::nullopt;
}

void RenderBox::setOverridingBorderBoxLogicalHeightForFlexBasisComputation(const Style::PreferredSize& logicalHeight)
{
    ensureOverridingSizes().logicalHeightForFlexBasisComputation = logicalHeight;
}

void RenderBox::clearOverridingLogicalHeightForFlexBasisComputation()
{
    if (m_overridingSizes)
        m_overridingSizes->logicalHeightForFlexBasisComputation = std::nullopt;
}

std::optional<Style::PreferredSize> RenderBox::overridingLogicalWidthForFlexBasisComputation() const
{
    return m_overridingSizes ? m_overridingSizes->logicalWidthForFlexBasisComputation : std::nullopt;
}

void RenderBox::setOverridingBorderBoxLogicalWidthForFlexBasisComputation(const Style::PreferredSize& logicalWidth)
{
    ensureOverridingSizes().logicalWidthForFlexBasisComputation = logicalWidth;
}

void RenderBox::clearOverridingLogicalWidthForFlexBasisComputation()
{
    if (m_overridingSizes)
        m_overridingSizes->logicalWidthForFlexBasisComputation = std::nullopt;
}

bool RenderBox::hitTestVisualOverflow(const HitTestLocation& hitTestLocation, const LayoutPoint& accumulatedOffset) const
{
    if (isRenderView())
        return true;
    return hitTestVisualOverflowBody(HitTestLocationView { hitTestLocation }, accumulatedOffset);
}

bool RenderBox::hitTestClipPath(const HitTestLocation& hitTestLocation, const LayoutPoint& accumulatedOffset) const
{
    if (!hasClipPath())
        return true;
    return hitTestClipPathBody(HitTestLocationView { hitTestLocation }, accumulatedOffset);
}

bool RenderBox::hitTestBorderRadius(const HitTestLocation& hitTestLocation, const LayoutPoint& accumulatedOffset) const
{
    if (isRenderView() || !usedStyle().hasBorderRadius())
        return true;
    return hitTestBorderRadiusBody(HitTestLocationView { hitTestLocation }, accumulatedOffset);
}

bool RenderBox::nodeAtPoint(const HitTestRequest& request, HitTestResult& result, const HitTestLocation& locationInContainer, const LayoutPoint& accumulatedOffset, HitTestAction action)
{
    return nodeAtPointBody(request, HitTestResultView { result }, HitTestLocationView { locationInContainer }, accumulatedOffset, action);
}

// --------------------- painting stuff -------------------------------

ControlPart* RenderBox::ensureControlPart()
{
    auto& rareData = ensureRareData();
    auto type = style().usedAppearance();

    // Some form-controls may change because of zooming without recreating
    // a new renderer (e.g Menulist <-> MenulistButton).
    if (!rareData.controlPart || type != rareData.controlPart->type())
        rareData.controlPart = theme().createControlPart(*this);

    return rareData.controlPart.get();
}

ControlPart* RenderBox::ensureControlPartForRenderer()
{
    return theme().canCreateControlPartForRenderer(*this) ? ensureControlPart() : nullptr;
}

ControlPart* RenderBox::ensureControlPartForBorderOnly()
{
    return theme().canCreateControlPartForBorderOnly(*this) ? ensureControlPart() : nullptr;
}

ControlPart* RenderBox::ensureControlPartForDecorations()
{
    return theme().canCreateControlPartForDecorations(*this) ? ensureControlPart() : nullptr;
}

bool RenderBox::getBackgroundPaintedExtent(const LayoutPoint& paintOffset, LayoutRect& paintedExtent) const
{
    ASSERT(hasBackground());
    LayoutRect backgroundRect = snappedIntRect(borderBoxRect());

    Color backgroundColor = style().visitedDependentUsedBackgroundColorApplyingColorFilter();
    if (backgroundColor.isVisible()) {
        paintedExtent = backgroundRect;
        return true;
    }

    auto& layers = style().backgroundLayers();
    if (!layers.usedFirst().hasImage() || layers.usedLength() > 1) {
        paintedExtent =  backgroundRect;
        return true;
    }

    auto geometry = Paint::BackgroundPainter::calculateFillLayerImageGeometry(*this, nullptr, layers.usedFirst(), style().usedZoomForLength(), paintOffset, backgroundRect);
    paintedExtent = geometry.destinationRect;
    return !geometry.hasNonLocalGeometry;
}

bool RenderBox::backgroundIsKnownToBeOpaqueInRect(const LayoutRect& localRect) const
{
    if (!Paint::BackgroundPainter::paintsOwnBackground(*this))
        return false;

    Color backgroundColor = style().visitedDependentUsedBackgroundColorApplyingColorFilter();
    if (!backgroundColor.isOpaque())
        return false;

    // If the element has appearance, it might be painted by theme.
    // We cannot be sure if theme paints the background opaque.
    // In this case it is safe to not assume opaqueness.
    // FIXME: May be ask theme if it paints opaque.
    if (style().hasUsedAppearance())
        return false;
    // FIXME: Check the opaqueness of background images.

    if (hasClip() || hasClipPath())
        return false;

    // FIXME: Use rounded rect if border radius is present.
    if (usedStyle().hasBorderRadius())
        return false;

    // FIXME: The background color clip is defined by the last layer.
    if (style().backgroundLayers().usedLength() > 1)
        return false;
    LayoutRect backgroundRect;
    switch (style().backgroundLayers().usedFirst().clip()) {
    case FillBox::BorderBox:
        backgroundRect = borderBoxRect();
        break;
    case FillBox::PaddingBox:
        backgroundRect = paddingBoxRect();
        break;
    case FillBox::ContentBox:
        backgroundRect = contentBoxRect();
        break;
    default:
        break;
    }
    return backgroundRect.contains(localRect);
}

static bool isCandidateForOpaquenessTest(const RenderBox& childBox)
{
    const Style::ComputedStyle& childStyle = childBox.style();
    if (childStyle.position() != PositionType::Static && childBox.containingBlock() != childBox.parent())
        return false;
    if (childBox.usedStyle().visibility() != UsedVisibility::Visible)
        return false;
    if (!childStyle.shapeOutside().isNone())
        return false;
    if (childBox.hasClip())
        return false;
    if (!childBox.borderBoxWidth() || !childBox.borderBoxHeight())
        return false;
    if (CheckedPtr childLayer = childBox.layer()) {
        if (childLayer->isComposited())
            return false;
        // FIXME: Deal with z-index.
        if (!childStyle.usedZIndex().isAuto())
            return false;
        if (childLayer->isTransformed() || childLayer->isTransparent() || childLayer->hasFilter())
            return false;
        if (!childBox.scrollPosition().isZero())
            return false;
    }
    return true;
}

bool RenderBox::foregroundIsKnownToBeOpaqueInRect(const LayoutRect& localRect, unsigned maxDepthToTest) const
{
    ASSERT(!isSkippedContentRoot(*this));

    if (!maxDepthToTest)
        return false;

    for (auto& childBox : childrenOfType<RenderBox>(*this)) {
        if (!isCandidateForOpaquenessTest(childBox))
            continue;
        LayoutPoint childLocation = childBox.location();
        if (childBox.isRelativelyPositioned())
            childLocation.move(childBox.relativePositionOffset());
        LayoutRect childLocalRect = localRect;
        childLocalRect.moveBy(-childLocation);
        if (childLocalRect.y() < 0 || childLocalRect.x() < 0) {
            // If there is unobscured area above/left of a static positioned box then the rect is probably not covered.
            if (childBox.style().position() == PositionType::Static)
                return false;
            continue;
        }
        if (childLocalRect.maxY() > childBox.borderBoxHeight() || childLocalRect.maxX() > childBox.borderBoxWidth())
            continue;
        if (childBox.backgroundIsKnownToBeOpaqueInRect(childLocalRect))
            return true;
        if (isSkippedContentRoot(childBox))
            continue;
        if (childBox.foregroundIsKnownToBeOpaqueInRect(childLocalRect, maxDepthToTest - 1))
            return true;
    }
    return false;
}

bool RenderBox::computeBackgroundIsKnownToBeObscured(const LayoutPoint& paintOffset)
{
    ASSERT(!isSkippedContentRoot(*this));
    // Test to see if the children trivially obscure the background.
    // FIXME: This test can be much more comprehensive.
    if (!hasBackground())
        return false;
    // Root background painting is special.
    if (isDocumentElementRenderer())
        return false;

    LayoutRect backgroundRect;
    if (!getBackgroundPaintedExtent(paintOffset, backgroundRect))
        return false;

    if (CheckedPtr scrollableArea = layer() ? layer()->scrollableArea() : nullptr) {
        if (scrollableArea->scrollingMayRevealBackground())
            return false;
    }
    return foregroundIsKnownToBeOpaqueInRect(backgroundRect, backgroundObscurationTestMaxDepth);
}

LayoutRect RenderBox::maskClipRect(const LayoutPoint& paintOffset)
{
    auto& maskBorder = style().maskBorder();
    if (!maskBorder.source().isNone()) {
        LayoutRect borderImageRect = borderBoxRect();

        // Apply outsets to the border box.
        borderImageRect.expand(style().maskBorderOutsets(style().deviceScaleFactor()));
        return borderImageRect;
    }

    auto zoom = style().usedZoomForLength();

    LayoutRect result;
    LayoutRect borderBox = borderBoxRect();
    for (auto& maskLayer : style().maskLayers().usedValues()) {
        if (maskLayer.hasImage()) {
            // Masks should never have fixed attachment, so it's OK for paintContainer to be null.
            result.unite(Paint::BackgroundPainter::calculateFillLayerImageGeometry(*this, nullptr, maskLayer, zoom, paintOffset, borderBox).destinationRect);
        }
    }
    return result;
}

void RenderBox::imageChanged(const Style::Image& image, const IntRect*)
{
    if (RefPtr source = style().borderImageSource().tryStyleImage(); source == &image) {
        if (parent())
            repaint();
        return;
    }

    if (RefPtr source = style().maskBorderSource().tryStyleImage(); source.get() == &image) {
        if (parent())
            repaint();
        return;
    }

    if (!view().frameView().layoutContext().isInRenderTreeLayout() && isFloating()) {
        if (style().shapeOutside().tryStyleImage().get() == &image) {
            ensureShapeOutsideInfo().markShapeAsDirty();
            markShapeOutsideDependentsForLayout();
        }
    }

    bool didFullRepaint = false;

    auto repaintForBackgroundAndMask = [&](const Style::ComputedStyle& style) {
        if (!parent())
            return;

        if (!didFullRepaint)
            didFullRepaint = repaintLayerRectsForImage(image, style.backgroundLayers(), style.usedZoomForLength(), true);
        if (!didFullRepaint)
            didFullRepaint = repaintLayerRectsForImage(image, style.maskLayers(), style.usedZoomForLength(), false);
    };

    repaintForBackgroundAndMask(style());

    if (CheckedPtr firstLineStyle = style().pseudoElementStyle({ PseudoElementType::FirstLine }))
        repaintForBackgroundAndMask(*firstLineStyle);

    bool isNonEmpty;
    RefPtr styleImage = Style::findLayerUsedImage(style().backgroundLayers(), image, isNonEmpty);
    if (styleImage && isNonEmpty) {
        incrementVisuallyNonEmptyPixelCountIfNeeded(flooredIntSize(calculateImageIntrinsicDimensions(*styleImage, Style::BackgroundImageSizing {
            borderBoxRect().size(),
            ObjectSizeNegotiation::SpecifiedSize::none(),
            ObjectSizeNegotiation::SizingConstraint::None,
        }, ScaleByUsedZoom::Yes)));
        if (auto styleable = Styleable::fromRenderer(*this))
            protect(document())->didLoadImage(styleable->element, protect(styleImage->cachedImage()));
    }

    if (!isComposited())
        return;

    if (layer()->hasCompositedMask() && Style::findLayerUsedImage(style().maskLayers(), image, isNonEmpty))
        protect(layer())->contentChanged(ContentChangeType::MaskImage);

    if (styleImage)
        protect(layer())->contentChanged(ContentChangeType::BackgroundImage);
}

void RenderBox::incrementVisuallyNonEmptyPixelCountIfNeeded(const IntSize& size)
{
    if (didContributeToVisuallyNonEmptyPixelCount())
        return;

    view().frameView().incrementVisuallyNonEmptyPixelCount(size);
    setDidContributeToVisuallyNonEmptyPixelCount();
}

template<typename Layers>
bool RenderBox::repaintLayerRectsForImage(const Style::Image& image, const Layers& layers, Style::ZoomFactor zoom, bool drawingBackground)
{
    LayoutRect rendererRect;
    CheckedPtr<RenderBox> layerRenderer;

    for (auto& layer : layers.usedValues()) {
        if (RefPtr layerImage = layer.image().tryStyleImage(); layerImage.get() == &image && (layerImage->isLoaded(this) || layerImage->canRender(this))) {
            // Now that we know this image is being used, compute the renderer and the rect if we haven't already.
            bool drawingRootBackground = drawingBackground && (isDocumentElementRenderer() || (isBody() && !protect(document().documentElement()->renderer())->hasBackground()));
            if (!layerRenderer) {
                if (drawingRootBackground) {
                    layerRenderer = &view();

                    CheckedRef renderView = downcast<RenderView>(*layerRenderer);
                    LayoutUnit rw = renderView->frameView().contentsWidth();
                    LayoutUnit rh = renderView->frameView().contentsHeight();

                    rendererRect = LayoutRect(-layerRenderer->marginLeft(),
                        -layerRenderer->marginTop(),
                        std::max(layerRenderer->borderBoxWidth() + layerRenderer->horizontalMarginExtent() + layerRenderer->borderLeft() + layerRenderer->borderRight(), rw),
                        std::max(layerRenderer->borderBoxHeight() + layerRenderer->verticalMarginExtent() + layerRenderer->borderTop() + layerRenderer->borderBottom(), rh));

                    // If we're drawing the root background, then we want to use the bounds of the view
                    // (since root backgrounds cover the canvas, not just the element). If the root element
                    // is composited though, we need to issue the repaint to that root element.
                    CheckedPtr documentElementRenderer = downcast<RenderBox>(document().documentElement()->renderer());
                    CheckedPtr rendererLayer = documentElementRenderer->layer();
                    if (rendererLayer && rendererLayer->isComposited())
                        layerRenderer = documentElementRenderer;
                } else {
                    layerRenderer = this;
                    rendererRect = borderBoxRect();
                }
            }
            // FIXME: Figure out how to pass absolute position to calculateFillLayerImageGeometry (for pixel snapping)
            auto geometry = Paint::BackgroundPainter::calculateFillLayerImageGeometry(*layerRenderer, nullptr, layer, zoom, LayoutPoint(), rendererRect);
            if (geometry.hasNonLocalGeometry) {
                // Rather than incur the costs of computing the paintContainer for renderers with fixed backgrounds
                // in order to get the right destRect, just repaint the entire renderer.
                layerRenderer->repaint();
                return true;
            }

            LayoutRect rectToRepaint = geometry.destinationRect;
            bool shouldClipToLayer = true;

            // If this is the root background layer, we may need to extend the repaintRect if the FrameView has an
            // extendedBackground. We should only extend the rect if it is already extending the full width or height
            // of the rendererRect.
            if (drawingRootBackground && protect(view().frameView())->hasExtendedBackgroundRectForPainting()) {
                shouldClipToLayer = false;
                IntRect extendedBackgroundRect = protect(view().frameView())->extendedBackgroundRectForPainting();
                if (rectToRepaint.width() == rendererRect.width()) {
                    rectToRepaint.move(extendedBackgroundRect.x(), 0);
                    rectToRepaint.setWidth(extendedBackgroundRect.width());
                }
                if (rectToRepaint.height() == rendererRect.height()) {
                    rectToRepaint.move(0, extendedBackgroundRect.y());
                    rectToRepaint.setHeight(extendedBackgroundRect.height());
                }
            }

            layerRenderer->repaintRectangle(rectToRepaint, shouldClipToLayer);
            if (geometry.destinationRect == rendererRect)
                return true;
        }
    }
    return false;
}

void RenderBox::clipToPaddingBoxShape(GraphicsContext& context, const LayoutPoint& accumulatedOffset, float deviceScaleFactor) const
{
    auto borderShape = BorderShape::shapeForBorderRect(usedStyle(), LayoutRect(accumulatedOffset, borderBoxSize()));
    borderShape.clipToInnerShape(context, deviceScaleFactor);
}

void RenderBox::clipToContentBoxShape(GraphicsContext& context, const LayoutPoint& accumulatedOffset, float deviceScaleFactor) const
{
    auto borderShape = borderShapeForContentClipping(LayoutRect { accumulatedOffset, borderBoxSize() });
    borderShape.clipToInnerShape(context, deviceScaleFactor);
}

bool RenderBox::pushContentsClip(PaintInfo& paintInfo, const LayoutPoint& accumulatedOffset)
{
    if (paintInfo.phase == PaintPhase::BlockBackground || paintInfo.phase == PaintPhase::SelfOutline || paintInfo.phase == PaintPhase::Mask)
        return false;

    bool isControlClip = paintInfo.phase != PaintPhase::EventRegion && hasControlClip();
    bool isOverflowClip = hasNonVisibleOverflow() && !layer()->isSelfPaintingLayer();

    if (!isControlClip && !isOverflowClip)
        return false;

    if (paintInfo.phase == PaintPhase::Outline)
        paintInfo.phase = PaintPhase::ChildOutlines;
    else if (paintInfo.phase == PaintPhase::ChildBlockBackground) {
        paintInfo.phase = PaintPhase::BlockBackground;
        paintObject(paintInfo, accumulatedOffset);
        paintInfo.phase = PaintPhase::ChildBlockBackgrounds;
    }
    float snappingScaleFactor = document().pixelSnappingScaleFactor();
    FloatRect clipRect = snapRectToDevicePixels((isControlClip ? controlClipRect(accumulatedOffset) : overflowClipRect(accumulatedOffset, OverlayScrollbarSizeRelevancy::IgnoreOverlayScrollbarSize, paintInfo.phase)), snappingScaleFactor);
    paintInfo.context().save();
    if (usedStyle().hasBorderRadius())
        clipToPaddingBoxShape(paintInfo.context(), accumulatedOffset, snappingScaleFactor);

    paintInfo.context().clip(clipRect);

    if (paintInfo.phase == PaintPhase::EventRegion || paintInfo.phase == PaintPhase::Accessibility)
        paintInfo.regionContext()->pushClip(enclosingIntRect(clipRect));

    return true;
}

void RenderBox::popContentsClip(PaintInfo& paintInfo, PaintPhase originalPhase, const LayoutPoint& accumulatedOffset)
{
    ASSERT(hasControlClip() || (hasNonVisibleOverflow() && !layer()->isSelfPaintingLayer()));

    if (paintInfo.phase == PaintPhase::EventRegion || paintInfo.phase == PaintPhase::Accessibility)
        paintInfo.regionContext()->popClip();

    paintInfo.context().restore();
    if (originalPhase == PaintPhase::Outline) {
        paintInfo.phase = PaintPhase::SelfOutline;
        paintObject(paintInfo, accumulatedOffset);
        paintInfo.phase = originalPhase;
    } else if (originalPhase == PaintPhase::ChildBlockBackground)
        paintInfo.phase = originalPhase;
}

LayoutRect RenderBox::overflowClipRect(const LayoutPoint& location, OverlayScrollbarSizeRelevancy relevancy, PaintPhase phase) const
{
    return overflowClipRectBody(location, relevancy, phase);
}

LayoutUnit RenderBox::paddingBoxLogicalWidth() const
{
    return paddingBoxLogicalWidthBody();
}

LayoutUnit RenderBox::paddingBoxLogicalHeight() const
{
    return paddingBoxLogicalHeightBody();
}

LayoutUnit RenderBox::containingBlockLogicalWidthForContent() const
{
    return containingBlockLogicalWidthForContentBody();
}

bool RenderBox::canBeProgramaticallyScrolled() const
{
    return canBeProgramaticallyScrolledBody();
}

std::optional<double> RenderBox::preferredAspectRatio() const
{
    return preferredAspectRatioBody();
}

FloatSize RenderBox::styleAspectRatioLogicalSize() const
{
    return FloatSize::narrowPrecision(style().aspectRatioLogicalWidth().value, style().aspectRatioLogicalHeight().value);
}

bool RenderBox::hasRelativeLogicalHeight() const
{
    return hasRelativeLogicalHeightBody();
}

LayoutOptionalOutsets RenderBox::allowedLayoutOverflow() const
{
    return allowedLayoutOverflowBody();
}

LayoutUnit RenderBox::adjustIntrinsicLogicalHeightForBoxSizing(LayoutUnit height) const
{
    return adjustIntrinsicLogicalHeightForBoxSizingBody(height);
}

std::optional<LayoutRect> RenderBox::blockEndClipRectForSwift(const RenderElement& paintingRoot) const
{
    return LineClampUpdater::blockEndClipRect(*this, paintingRoot);
}

bool RenderBox::isSkippedContentRootForSwift() const
{
    return isSkippedContentRoot(*this);
}

LayoutRect RenderBox::clipRect(const LayoutPoint& location) const
{
    auto borderBoxRect = this->borderBoxRect();
    auto clipRect = LayoutRect(borderBoxRect.location() + location, borderBoxRect.size());

    return WTF::switchOn(style().clip(),
        [&](const CSS::Keyword::Auto&) {
            return clipRect;
        },
        [&](const Style::ClipRect& rect) {
            if (auto clipLeft = rect.value->left().tryLength()) {
                auto c = LayoutUnit { clipLeft->resolveZoom(style().usedZoomForLength()) };
                clipRect.move(c, 0_lu);
                clipRect.contract(c, 0_lu);
            }

            // We don't use the fragment-specific border box's width and height since clip offsets are (stupidly) specified
            // from the left and top edges. Therefore it's better to avoid constraining to smaller widths and heights.

            if (auto clipRight = rect.value->right().tryLength())
                clipRect.contract(borderBoxWidth() - LayoutUnit { clipRight->resolveZoom(style().usedZoomForLength()) }, 0_lu);

            if (auto clipTop = rect.value->top().tryLength()) {
                auto c = LayoutUnit { clipTop->resolveZoom(style().usedZoomForLength()) };
                clipRect.move(0_lu, c);
                clipRect.contract(0_lu, c);
            }

            if (auto clipBottom = rect.value->bottom().tryLength())
                clipRect.contract(0_lu, borderBoxHeight() - LayoutUnit { clipBottom->resolveZoom(style().usedZoomForLength()) });

            return clipRect;
        }
    );
}

void RenderBox::mapAbsoluteToLocalPoint(OptionSet<MapCoordinatesMode> mode, TransformState& transformState) const
{
    runMapAbsoluteToLocalPoint(mode, transformState);
}

LayoutSize RenderBox::offsetFromContainer(const RenderElement& container, const LayoutPoint& point, bool* offsetDependsOnPoint) const
{
    auto offset = RenderBoxModelObject::offsetFromContainer(container, point, offsetDependsOnPoint);

    if (isOutOfFlowPositioned() && container.isInlineBox()) {
        // An out-of-flow box is only mapped to an inline box when the inline box is its containing block. The box is positioned relative
        // to the border box of the inline box's first fragment, which is in the coordinate space of the inline box's block container.
        auto& inlineBox = downcast<RenderBoxModelObject>(container);
        auto borderBoxRect = LayoutRect { location() + toLayoutSize(inlineBox.blockStartRelativeFirstFragmentBorderBoxRect().location()), borderBoxSize() };
        if (inlineBox.writingMode().isBlockFlipped()) {
            if (CheckedPtr blockContainer = LayoutIntegration::LineLayout::blockContainer(inlineBox))
                blockContainer->blockStartRelativeToPhysical(borderBoxRect);
        }
        return offset + toLayoutSize(borderBoxRect.location());
    }

    if (!isInline() || isBlockLevelReplacedOrAtomicInline())
        offset += topLeftLocationOffset();

    return offset;
}

void RenderBox::repaintDuringLayoutIfMoved(const LayoutRect& oldRect)
{
    if (oldRect.location() != m_borderBoxRectInContainer.location()) {
        LayoutRect newRect = m_borderBoxRectInContainer;
        // The child moved. Invalidate the object's old and new positions. We have to do this
        // since the object may not have gotten a layout.
        m_borderBoxRectInContainer = oldRect;
        repaint();
        m_borderBoxRectInContainer = newRect;
        repaint();
    }
}

void RenderBox::updateLogicalWidth()
{
    LogicalExtentComputedValues computedValues;
    computeLogicalWidth(computedValues);

    setLogicalWidth(computedValues.extent);
    setLogicalLeft(computedValues.position);
    setMarginStart(computedValues.margins.start);
    setMarginEnd(computedValues.margins.end);
}

NODELETE static bool shouldMarginInlineEndContributeToScrollableOverflow(auto& renderer)
{
    auto isSupportedContent = renderer.isGridItem() || renderer.isFlexItemIncludingDeprecated() || (renderer.isInFlow() && renderer.parent()->isBlockContainer());
    if (!isSupportedContent)
        return false;

    auto& parentStyle = renderer.parent()->style();
    if (parentStyle.overflowX() != Overflow::Visible && parentStyle.overflowX() != Overflow::Clip)
        return true;
    return parentStyle.overflowY() != Overflow::Visible && parentStyle.overflowY() != Overflow::Clip;
}

void RenderBox::computeLogicalWidth(LogicalExtentComputedValues& computedValues) const
{
    computedValues.extent = logicalWidth();
    computedValues.position = logicalLeft();
    computedValues.margins.start = marginStart(writingMode());
    computedValues.margins.end = marginEnd(writingMode());

    if (isOutOfFlowPositioned()) {
        ASSERT(!overridingBorderBoxLogicalWidth());
        ASSERT(!overridingLogicalWidthForFlexBasisComputation());
        // FIXME: This calculation is not patched for block-flow yet.
        // https://bugs.webkit.org/show_bug.cgi?id=46500
        computeOutOfFlowPositionedLogicalWidth(computedValues);
        return;
    }

    // The parent box is flexing us, so it has increased or decreased our width. Use the width from the style context.
    // FIXME: Account for block-flow in flexible boxes (webkit.org/b/46418)
    if (auto logicalWidth = (parent()->isFlexibleBoxIncludingDeprecated() ? this->overridingBorderBoxLogicalWidth() : std::nullopt)) {
        computedValues.extent = *logicalWidth;
        return;
    }

    // FIXME: Stretching is the only reason why we don't want the box to be treated as a replaced element, so we could perhaps
    // refactor all this logic, not only for flex and grid since alignment is intended to be applied to any block.
    auto treatAsReplaced = [&] {
        // FIXME: Account for block-flow in flexible boxes.
        // https://bugs.webkit.org/show_bug.cgi?id=46418
        auto& parent = *this->parent();
        bool inVerticalBox = parent.isRenderDeprecatedFlexibleBox() && (parent.style().boxOrient() == BoxOrient::Vertical);
        bool stretching = (parent.style().boxAlign() == BoxAlignment::Stretch);
        auto isReplaced = is<RenderReplaced>(*this) && (!inVerticalBox || !stretching);
        if (!isReplaced)
            return false;
        return !isGridItem() || !hasStretchedLogicalWidth();
    }();

    auto usedLogicalWidthLength = [&] -> Style::PreferredSize {
        if (auto overridingLogicalWidthLength = overridingLogicalWidthForFlexBasisComputation())
            return *overridingLogicalWidthLength;
        return style().logicalWidth();
    }();

    auto containerLogicalWidth = std::max(0_lu, containingBlockLogicalWidthForContent());
    if (isInline() && is<RenderReplaced>(*this)) {
        // just calculate margins
        computedValues.margins.start = usedStyle().marginStart(containerLogicalWidth).value_or(0_lu);
        computedValues.margins.end = usedStyle().marginEnd(containerLogicalWidth).value_or(0_lu);
        if (treatAsReplaced) {
            auto evaluatedWidth = downcast<RenderReplaced>(*this).computeReplacedLogicalWidth();
            auto totalWidth = evaluatedWidth + borderAndPaddingLogicalWidth();
            computedValues.extent = std::max(totalWidth, minContentLogicalWidthContribution());
        }
        return;
    }

    const RenderBoxModelObject& containingBlock = *this->containingBlock();
    bool hasPerpendicularContainingBlock = containingBlock.isHorizontalWritingMode() != isHorizontalWritingMode();

    // Width calculations
    auto logicalWidth = [&] {
        if (auto overridingLogicalWidth = this->overridingBorderBoxLogicalWidth())
            return *overridingLogicalWidth;
        if (treatAsReplaced)
            return downcast<RenderReplaced>(*this).computeReplacedLogicalWidth() + borderAndPaddingLogicalWidth();

        auto containerWidthInInlineDirection = !hasPerpendicularContainingBlock ? containerLogicalWidth : perpendicularContainingBlockLogicalHeight();
        // CSS Sizing 4 section 5.1: "A preferred aspect ratio only ever has an effect if at least one of the
        // box's sizes is automatic." Width is the ratio-dependent axis here; it must be auto for the
        // aspect ratio to determine it. (Height as ratio-dependent is handled by shouldComputeLogicalHeightFromAspectRatio.)
        if (style().logicalWidth().isAuto() && shouldComputeLogicalWidthFromAspectRatio()) {
            auto logicalWidthFromAspectRatio = computeLogicalWidthFromAspectRatio();
            if (auto& styleLogicalWidth = style().logicalWidth(); styleLogicalWidth.isCalcSize())
                logicalWidthFromAspectRatio = resolveCalcSizeLogicalWidth(styleLogicalWidth.calcSize(), std::max(0_lu, logicalWidthFromAspectRatio - borderAndPaddingLogicalWidth()), containerWidthInInlineDirection) + borderAndPaddingLogicalWidth();
            return constrainLogicalWidthByMinMax(logicalWidthFromAspectRatio, containerWidthInInlineDirection, containingBlock, AllowIntrinsic::No);
        }

        auto preferredWidth = computeLogicalWidthUsing(usedLogicalWidthLength, containerWidthInInlineDirection, containingBlock);
        return constrainLogicalWidthByMinMax(preferredWidth, containerWidthInInlineDirection, containingBlock);
    };
    computedValues.extent = logicalWidth();

    // Margin calculations.
    if (hasPerpendicularContainingBlock || isFloating() || isInline()) {
        computedValues.margins.start = usedStyle().marginStart(containerLogicalWidth).value_or(0_lu);
        computedValues.margins.end = usedStyle().marginEnd(containerLogicalWidth).value_or(0_lu);
        if (auto* blockFlow = dynamicDowncast<RenderBlockFlow>(containingBlock); hasPerpendicularContainingBlock && blockFlow) {
            if (blockFlow->shouldTrimChildMargin(Style::MarginTrimSide::BlockStart, *this))
                computedValues.margins.start = 0_lu;
            if (blockFlow->shouldTrimChildMargin(Style::MarginTrimSide::BlockEnd, *this))
                computedValues.margins.end = 0_lu;
        }
    } else {
        auto containerLogicalWidthForAutoMargins = containerLogicalWidth;
        if (CheckedPtr block = dynamicDowncast<RenderBlock>(containingBlock); block && avoidsFloats() && block->containsFloats())
            containerLogicalWidthForAutoMargins = block->availableLogicalWidthForLine(logicalTop(), availableLogicalHeight(AvailableLogicalHeightType::IncludeMarginBorderPadding));
        bool hasInvertedDirection = containingBlock.writingMode().isInlineOpposing(writingMode());
        computeInlineDirectionMargins(containingBlock, containerLogicalWidth, containerLogicalWidthForAutoMargins, computedValues.extent,
            hasInvertedDirection ? computedValues.margins.end : computedValues.margins.start,
            hasInvertedDirection ? computedValues.margins.start : computedValues.margins.end);
    }

    auto shouldIgnoreOverconstrainedMargin = [&] {
        if (isGridItem() || isFlexItemIncludingDeprecated())
            return true;
        // Is this replaced inline?
        if (isFloating() || isInline())
            return true;
#if ENABLE(MATHML)
        // RenderMathMLBlocks take the size of their content so we must not adjust the margin to fill the container size.
        if (containingBlock.isRenderMathMLBlock())
            return true;
#endif
        if (hasPerpendicularContainingBlock)
            return true;

        if (shouldMarginInlineEndContributeToScrollableOverflow(*this))
            return true;

        // A block-level box with an explicit justify-self is aligned within its containing block, so the over-constraint is resolved by alignment
        // rather than by adjusting a margin, leaving the used margins at their specified values.
        // https://drafts.csswg.org/css-align-3/#justify-block
        if (is<RenderBlockFlow>(containingBlock) && !isAnonymous()) {
            if (!style().justifySelf().resolve(&containingBlock.style()).isNormalStretchOrLegacy())
                return true;
        }

        return !containerLogicalWidth || containerLogicalWidth == (computedValues.extent + computedValues.margins.start + computedValues.margins.end);
    };
    if (!shouldIgnoreOverconstrainedMargin()) {
        auto availableSpaceForMargin = containerLogicalWidth - computedValues.extent;
        bool hasInvertedDirection = containingBlock.writingMode().isInlineOpposing(writingMode());
        if (hasInvertedDirection)
            computedValues.margins.start = availableSpaceForMargin - computedValues.margins.end;
        else
            computedValues.margins.end = availableSpaceForMargin - computedValues.margins.start;
    }
}

LayoutUnit RenderBox::fillAvailableMeasure(LayoutUnit availableLogicalWidth, LayoutUnit& marginStart, LayoutUnit& marginEnd) const
{
    auto result = fillAvailableMeasureBody(availableLogicalWidth);
    marginStart = result.marginStart;
    marginEnd = result.marginEnd;
    return result.width;
}

void RenderBox::computeInlineDirectionMargins(const RenderBoxModelObject& containingBlock, LayoutUnit containerWidth, std::optional<LayoutUnit> availableSpaceAdjustedWithFloats, LayoutUnit childWidth, LayoutUnit& marginStart, LayoutUnit& marginEnd) const
{
    auto& containingBlockStyle = containingBlock.style();
    auto marginStartLength = style().marginStart(containingBlockStyle.writingMode());
    auto marginEndLength = style().marginEnd(containingBlockStyle.writingMode());

    const auto& zoomFactor = style().usedZoomForLength();

    // Floats, and inline-level boxes such as inline blocks/tables, don't have their margins increased.
    if (isFloating() || isInline()) {
        marginStart = Style::evaluateMinimum<LayoutUnit>(marginStartLength, containerWidth, zoomFactor);
        marginEnd = Style::evaluateMinimum<LayoutUnit>(marginEndLength, containerWidth, zoomFactor);
        return;
    }

    if (is<RenderFlexibleBox>(containingBlock)) {
        // We need to let flexbox handle the margin adjustment - otherwise, flexbox
        // will think we're wider than we actually are and calculate line sizes
        // wrong. See also http://dev.w3.org/csswg/css-flexbox/#auto-margins
        if (marginStartLength.isAuto())
            marginStartLength = 0_css_px;
        if (marginEndLength.isAuto())
            marginEndLength = 0_css_px;
    }

    if (auto* grid = dynamicDowncast<RenderGrid>(containingBlock); grid && grid->isComputingTrackSizes()) {
        if (marginStartLength.isAuto())
            marginStartLength = 0_css_px;
        if (marginEndLength.isAuto())
            marginEndLength = 0_css_px;
    }

    auto handleMarginAuto = [&] {
        auto containerWidthForMarginAuto = availableSpaceAdjustedWithFloats.value_or(containerWidth);
        // When justify-self provides a modern alignment, it is applied at positioning time with
        // unadjusted margins and supersedes the legacy -webkit-* text-align folding here. A legacy
        // (or normal/stretch) value yields to that folding instead.
        // https://drafts.csswg.org/css-align-3/#justify-block
        auto justifySelfYieldsToTextAlign = !is<RenderBlockFlow>(containingBlock) || isAnonymous() || style().justifySelf().resolve(&containingBlockStyle).isNormalStretchOrLegacy();
        // Case One: The object is being centered in the containing block's available logical width.
        auto marginAutoCenter = marginStartLength.isAuto() && marginEndLength.isAuto() && childWidth < containerWidthForMarginAuto;
        auto alignModeCenter = justifySelfYieldsToTextAlign && containingBlock.style().textAlign() == Style::TextAlign::WebKitCenter && !marginStartLength.isAuto() && !marginEndLength.isAuto();
        if (marginAutoCenter || alignModeCenter) {
            // Other browsers center the margin box for align=center elements so we match them here.
            auto marginStartWidth = Style::evaluateMinimum<LayoutUnit>(marginStartLength, containerWidthForMarginAuto, zoomFactor);
            auto marginEndWidth = Style::evaluateMinimum<LayoutUnit>(marginEndLength, containerWidthForMarginAuto, zoomFactor);
            auto centeredMarginBoxStart = std::max<LayoutUnit>(0, (containerWidthForMarginAuto - childWidth - marginStartWidth - marginEndWidth) / 2);
            marginStart = centeredMarginBoxStart + marginStartWidth;
            marginEnd = containerWidthForMarginAuto - childWidth - marginStart + marginEndWidth;
            return true;
        }

        // Case Two: The object is being pushed to the start of the containing block's available logical width.
        if (marginEndLength.isAuto() && childWidth < containerWidthForMarginAuto) {
            marginStart = Style::evaluate<LayoutUnit>(marginStartLength, containerWidthForMarginAuto, zoomFactor);
            marginEnd = containerWidthForMarginAuto - childWidth - marginStart;
            return true;
        }

        // Case Three: The object is being pushed to the end of the containing block's available logical width.
        auto pushToEndFromTextAlign = justifySelfYieldsToTextAlign && !marginEndLength.isAuto() && ((!containingBlockStyle.writingMode().isBidiLTR() && containingBlockStyle.textAlign() == Style::TextAlign::WebKitLeft)
            || (containingBlockStyle.writingMode().isBidiLTR() && containingBlockStyle.textAlign() == Style::TextAlign::WebKitRight));
        if ((marginStartLength.isAuto() || pushToEndFromTextAlign) && childWidth < containerWidthForMarginAuto) {
            marginEnd = Style::evaluate<LayoutUnit>(marginEndLength, containerWidthForMarginAuto, zoomFactor);
            marginStart = containerWidthForMarginAuto - childWidth - marginEnd;
            return true;
        }
        return false;
    };
    if (handleMarginAuto())
        return;

    // Case Four: Either no auto margins, or our width is >= the container width (css2.1, 10.3.3). In that case
    // auto margins will just turn into 0.
    marginStart = Style::evaluateMinimum<LayoutUnit>(marginStartLength, containerWidth, zoomFactor);
    marginEnd = Style::evaluateMinimum<LayoutUnit>(marginEndLength, containerWidth, zoomFactor);
}

RenderBoxFragmentInfo* RenderBox::renderBoxFragmentInfo(RenderFragmentContainer* fragment, RenderBoxFragmentInfoFlags cacheFlag) const
{
    // Make sure nobody is trying to call this with a null fragment.
    if (!fragment)
        return nullptr;

    // If we have computed our width in this fragment already, it will be cached, and we can
    // just return it.
    RenderBoxFragmentInfo* boxInfo = fragment->renderBoxFragmentInfo(*this);
    if (boxInfo && cacheFlag == RenderBoxFragmentInfoFlags::CacheRenderBoxFragmentInfo)
        return boxInfo;

    return nullptr;
}

NODELETE static bool shouldFlipBeforeAfterMargins(WritingMode containingBlockWritingMode, WritingMode childWritingMode)
{
    ASSERT(containingBlockWritingMode.isOrthogonal(childWritingMode));
    auto childBlockFlowDirection = childWritingMode.blockDirection();
    bool shouldFlip = false;
    switch (containingBlockWritingMode.blockDirection()) {
    case FlowDirection::TopToBottom:
        shouldFlip = (childBlockFlowDirection == FlowDirection::RightToLeft);
        break;
    case FlowDirection::BottomToTop:
        shouldFlip = (childBlockFlowDirection == FlowDirection::RightToLeft);
        break;
    case FlowDirection::RightToLeft:
        shouldFlip = (childBlockFlowDirection == FlowDirection::BottomToTop);
        break;
    case FlowDirection::LeftToRight:
        shouldFlip = (childBlockFlowDirection == FlowDirection::BottomToTop);
        break;
    }

    if (containingBlockWritingMode.isInlineFlipped())
        shouldFlip = !shouldFlip;

    return shouldFlip;
}

void RenderBox::overrideLogicalHeightForSizeContainment()
{
    LayoutUnit intrinsicHeight;
    if (auto height = explicitIntrinsicInnerLogicalHeight())
        intrinsicHeight = height.value();
    else if (isRenderMenuList()) {
        // RenderMenuList has its own theme, if there isn't explicitIntrinsicInnerLogicalHeight,
        // as a size containment, it should be treated as if there is no content, and the height
        // should the original logical height for theme.
        return;
    }

    // We need the exact width of border and padding here, yet we can't use borderAndPadding* interfaces.
    // Because these interfaces evetually call borderAfter/Before, and RenderBlock::borderBefore
    // adds extra border to fieldset by adding intrinsicBorderForFieldset which is not needed here.
    auto borderAndPadding = RenderBox::borderBefore() + RenderBox::paddingBefore() + RenderBox::borderAfter() + RenderBox::paddingAfter();
    setLogicalHeight(intrinsicHeight + borderAndPadding + scrollbarLogicalHeight());
}

void RenderBox::updateLogicalHeight()
{
    if (shouldApplySizeContainment() && !isRenderGrid())
        overrideLogicalHeightForSizeContainment();

    if (CheckedPtr flexContainer = dynamicDowncast<RenderFlexibleBox>(parent()))
        flexContainer->setFlexItemContentLogicalHeightFromLayout(*this, contentBoxLogicalHeight());
    auto computedValues = computeLogicalHeight(logicalHeight(), logicalTop());
    setLogicalHeight(computedValues.extent);
    setLogicalTop(computedValues.position);
    setMarginBefore(computedValues.margins.before);
    setMarginAfter(computedValues.margins.after);
}

RenderBox::LogicalExtentComputedValues RenderBox::computeLogicalHeight(LayoutUnit logicalHeight, LayoutUnit logicalTop) const
{
    LogicalExtentComputedValues computedValues;
    computedValues.extent = logicalHeight;
    computedValues.position = logicalTop;

    // Inline non-replaced elements do not support a height property.
    if (isInline() && !isBlockLevelReplacedOrAtomicInline())
        return computedValues;

    // Let's allow the table cell to compute its preferred size.
    if (auto* tableCell = dynamicDowncast<RenderTableCell>(*this); tableCell && !tableCell->isComputingPreferredSize()) {
        // Use the value set by table layout for orthogonal cells which in this case the logical width of the cell from the table's point of view.
        // see RenderTableCell::setCellLogicalWidth.
        if (tableCell->isOrthogonal())
            computedValues.extent = overridingBorderBoxLogicalHeight().value_or(computedValues.extent);
        return computedValues;
    }

    if (isOutOfFlowPositioned()) {
        computeOutOfFlowPositionedLogicalHeight(computedValues);
        return computedValues;
    }

    auto& parent = *this->parent();

    // Context here refers to the general term and not necessarily a formatting context
    // since, for example, we might compute the logical height from the aspect ratio.
    auto usedLogicalHeightFromContext = [&] -> std::optional<LayoutUnit> {
        // Tables use the passed-in height (not the style height or the aspect ratio, which RenderTable::layout() applies) even when
        // they are flex/grid items.
        if (is<RenderTable>(*this))
            return logicalHeight;

        if (is<RenderFlexibleBox>(parent)) {
            if (auto overridingLogicalHeight = overridingLogicalHeightForFlexBasisComputation()) {
                ASSERT(!this->overridingBorderBoxLogicalHeight());
                return { };
            }

            if (auto overridingLogicalHeight = this->overridingBorderBoxLogicalHeight())
                return *overridingLogicalHeight;

            if (CheckedPtr replaced = dynamicDowncast<RenderReplaced>(*this))
                return replaced->computeReplacedLogicalHeight() + borderAndPaddingLogicalHeight();
            return { };
        }


        if (CheckedPtr deprecatedFlexBox = dynamicDowncast<RenderDeprecatedFlexibleBox>(parent)) {
            if (auto overridingLogicalHeight = this->overridingBorderBoxLogicalHeight())
                return *overridingLogicalHeight;

            auto& flexBoxStyle = deprecatedFlexBox->style();
            auto treatAsReplaced = [&] {
                if (!is<RenderReplaced>(*this))
                    return false;
                bool inHorizontalBox = flexBoxStyle.boxOrient() == BoxOrient::Horizontal;
                bool stretching = flexBoxStyle.boxAlign() == BoxAlignment::Stretch;
                return !inHorizontalBox || !stretching;
            };
            if (treatAsReplaced())
                return downcast<RenderReplaced>(*this).computeReplacedLogicalHeight() + borderAndPaddingLogicalHeight();

            // Block children of horizontal flexible boxes fill the height of the box.
            if (style().logicalHeight().isAuto() && flexBoxStyle.boxOrient() == BoxOrient::Horizontal && deprecatedFlexBox->isStretchingChildren())
                return deprecatedFlexBox->contentBoxLogicalHeight() - marginBefore(writingMode()) - marginAfter(writingMode());

            return { };
        }
        if (is<RenderGrid>(parent)) {
            if (auto overridingLogicalHeight = this->overridingBorderBoxLogicalHeight())
                return *overridingLogicalHeight;

            if (CheckedPtr replaced = dynamicDowncast<RenderReplaced>(*this))
                return replaced->computeReplacedLogicalHeight() + borderAndPaddingLogicalHeight();

            return { };
        }

        // Shadow content of a replaced element, sized by RenderReplaced::layoutShadowContent().
        if (is<RenderReplaced>(parent)) {
            if (auto overridingLogicalHeight = this->overridingBorderBoxLogicalHeight())
                return *overridingLogicalHeight;
        }

        if (CheckedPtr replaced = dynamicDowncast<RenderReplaced>(*this))
            return replaced->computeReplacedLogicalHeight() + borderAndPaddingLogicalHeight();

        return { };
    };

    auto computedLogicalHeight = [&] -> Style::PreferredSize {
        if (is<RenderFlexibleBox>(parent)) {
            if (auto overridingLogicalHeight = overridingLogicalHeightForFlexBasisComputation()) {
                ASSERT(!this->overridingBorderBoxLogicalHeight());
                return *overridingLogicalHeight;
            }
        }
        return style().logicalHeight();
    }();

    auto usedLogicalHeight = [&] {
        // When this box is being laid out only to measure its intrinsic size
        // contribution (e.g. an orthogonal child probed by its block container),
        // its own min/max block-size must resolve per the intrinsic-size rules of
        // CSS Sizing 3 section 5.1 rather than against the not-yet-known container.
        auto isComputingIntrinsicSize = view().frameView().layoutContext().isInOrthogonalIntrinsicContributionLayout(*this) ? IsComputingIntrinsicSize::Yes : IsComputingIntrinsicSize::No;
        if (auto heightFromFormattingContext = usedLogicalHeightFromContext())
            return *heightFromFormattingContext;

        // Callers passing LayoutUnit::max() for logicalHeight means an indefinite height, so
        // translate this to a nullopt intrinsic height for further logical height computations.
        auto intrinsicHeight = logicalHeight != LayoutUnit::max() ? std::make_optional(logicalHeight) : std::nullopt;
        if (shouldComputeLogicalHeightFromAspectRatio()) {
            if (intrinsicHeight && style().boxSizing() == BoxSizing::ContentBox)
                *intrinsicHeight -= RenderBox::borderBefore() + RenderBox::paddingBefore() + RenderBox::borderAfter() + RenderBox::paddingAfter();
            auto heightFromAspectRatio = blockSizeFromAspectRatio(horizontalBorderAndPaddingExtent(), verticalBorderAndPaddingExtent(), style().logicalAspectRatio(), style().boxSizingForAspectRatio(), logicalWidth(), style().aspectRatio(), is<RenderReplaced>(*this));
            if (computedLogicalHeight.isCalcSize()) {
                auto keywordContentLogicalHeight = std::max(0_lu, heightFromAspectRatio - borderAndPaddingLogicalHeight());
                heightFromAspectRatio = adjustBorderBoxLogicalHeightForBoxSizing(resolveCalcSizeLogicalHeight(computedLogicalHeight.calcSize(), keywordContentLogicalHeight, 0_lu));
            }
            return constrainLogicalHeightByMinMax(heightFromAspectRatio, intrinsicHeight, isComputingIntrinsicSize);
        }

        if (intrinsicHeight)
            *intrinsicHeight -= borderAndPaddingLogicalHeight();
        auto mainOrPreferredHeight = computeLogicalHeightUsing(computedLogicalHeight, intrinsicHeight).value_or(computedValues.extent);
        return constrainLogicalHeightByMinMax(mainOrPreferredHeight, intrinsicHeight, isComputingIntrinsicSize);
    };
    computedValues.extent = usedLogicalHeight();

    auto computeMargins = [&] {
        auto& containingBlock = *this->containingBlock();
        bool hasPerpendicularContainingBlock = containingBlock.isHorizontalWritingMode() != isHorizontalWritingMode();
        bool shouldFlipBeforeAfter = hasPerpendicularContainingBlock ? shouldFlipBeforeAfterMargins(containingBlock.writingMode(), writingMode()) : containingBlock.writingMode().isBlockOpposing(writingMode());
        auto marginBefore = shouldFlipBeforeAfter ? computedValues.margins.after : computedValues.margins.before;
        auto marginAfter = shouldFlipBeforeAfter ? computedValues.margins.before : computedValues.margins.after;

        hasPerpendicularContainingBlock ? computeInlineDirectionMargins(containingBlock, containingBlockLogicalWidthForContent(), { }, computedValues.extent, marginBefore, marginAfter) : computeBlockDirectionMargins(containingBlock, marginBefore, marginAfter);
        computedValues.margins.before = shouldFlipBeforeAfter ? marginAfter : marginBefore;
        computedValues.margins.after = shouldFlipBeforeAfter ? marginBefore : marginAfter;
    };
    computeMargins();

    // WinIE quirk: The <html> block always fills the entire canvas in quirks mode. The <body> always fills the
    // <html> block in quirks mode. Only apply this quirk if the block is normal flow and no height
    // is specified. When we're printing, we also need this quirk if the body or root has a percentage
    // height since we don't set a height in RenderView when we're printing. So without this quirk, the
    // height has nothing to be a percentage of, and it ends up being 0. That is bad.
    auto paginatedContentNeedsBaseHeight = [&] {
        if (!document().printing() || !computedLogicalHeight.isPercentOrCalculated() || isInline())
            return false;
        if (isDocumentElementRenderer())
            return true;
        auto* documentElementRenderer = document().documentElement()->renderer();
        return isBody() && &parent == documentElementRenderer && documentElementRenderer->style().logicalHeight().isPercentOrCalculated();
    };
    if (stretchesToViewport() || paginatedContentNeedsBaseHeight()) {
        auto margins = collapsedMarginBefore() + collapsedMarginAfter();
        auto visibleHeight = view().pageOrViewLogicalHeight();
        if (isDocumentElementRenderer())
            computedValues.extent = std::max(computedValues.extent, visibleHeight - margins);
        else if (CheckedPtr parentBox = dynamicDowncast<RenderBox>(parent)) {
            auto marginsBordersPadding = margins + parentBox->marginBefore(parentBox->writingMode()) + parentBox->marginAfter(parentBox->writingMode()) + parentBox->borderAndPaddingLogicalHeight();
            computedValues.extent = std::max(computedValues.extent, visibleHeight - marginsBordersPadding);
        }
    }
    return computedValues;
}

LayoutUnit RenderBox::computeLogicalHeightForIntrinsicWidthContribution() const
{
    // FIXME:: We should probably return something other than just
    // border + padding, but for now we have no good way to do anything else
    // without layout, so we just use that.
    auto estimatedHeight = borderAndPaddingLogicalHeight();
    if (shouldApplySizeContainment()) {
        if (auto height = explicitIntrinsicInnerLogicalHeight())
            estimatedHeight += height.value() + scrollbarLogicalHeight();
    }
    auto intrinsicHeight = std::make_optional(estimatedHeight - borderAndPaddingLogicalHeight());
    auto logicalHeight = computeLogicalHeightUsing(style().logicalHeight(), intrinsicHeight).value_or(estimatedHeight);
    return constrainLogicalHeightByMinMax(logicalHeight, intrinsicHeight, IsComputingIntrinsicSize::Yes);
}

LayoutUnit RenderBox::computeIntrinsicLogicalHeight()
{
    // Mark the box as being measured for its intrinsic size so its own cyclic-percentage min/max block-size
    // resolves per CSS Sizing 3 section 5.1 (as none/zero) instead of against the not-yet-known container.
    auto orthogonalIntrinsicContributionLayoutScope = OrthogonalIntrinsicContributionLayoutScope { view().frameView().layoutContext(), *this };

    // The block-axis size of an already-laid-out box is simply its logical height.
    if (!needsLayout())
        return logicalHeight();

    auto& styleToUse = style();
    if (auto fixedLogicalWidth = styleToUse.logicalWidth().tryFixed(); fixedLogicalWidth && shouldComputeLogicalHeightFromAspectRatio()) {
        return blockSizeFromAspectRatio(horizontalBorderAndPaddingExtent(), verticalBorderAndPaddingExtent(), styleToUse.logicalAspectRatio()
            , styleToUse.boxSizingForAspectRatio(), LayoutUnit { fixedLogicalWidth->resolveZoom(styleToUse.usedZoomForLength()) }
            , styleToUse.aspectRatio(), isRenderReplaced());
    }

    // Lay the box out to compute its content-based logical height, then setNeedsLayout() so it lays
    // out again during the normal layout pass. Marking only this box (OnlyThis), and not its
    // descendants, is enough: a descendant whose logical height resolves against this box (a
    // percentage/calc logical height, or stretch/fill-available) is added to this box's
    // percentHeightDescendants while laying out here, so dirtyForLayoutFromPercentageHeightDescendants()
    // marks it for layout when this box lays out again and it resolves against the final logical
    // height. A descendant that does not resolve against this box's logical height is unaffected and need not lay out again.
    layoutIfNeeded();
    auto blockSize = logicalHeight();
    setNeedsLayout(MarkingBehavior::OnlyThis);
    return blockSize;
}

std::pair<LayoutUnit, LayoutUnit> RenderBox::computeIntrinsicLogicalWidthContributions()
{
    ASSERT(hasInvalidContentLogicalWidths());
    return { };
}

void RenderBox::constrainIntrinsicLogicalWidthContributionsByMinMax(LayoutUnit& minContentLogicalWidthContribution, LayoutUnit& maxContentLogicalWidthContribution) const
{
    auto& minLogicalWidth = style().logicalMinWidth();
    auto& maxLogicalWidth = style().logicalMaxWidth();
    if (minLogicalWidth.isAuto() && maxLogicalWidth.isNone())
        return;

    // min-width and max-width apply to the content box.
    auto borderAndPadding = borderAndPaddingLogicalWidth();
    auto minIntrinsicLogicalWidth = minContentLogicalWidthContribution - borderAndPadding;
    auto maxIntrinsicLogicalWidth = maxContentLogicalWidthContribution - borderAndPadding;

    // A fixed inline width has already replaced the contributions with itself in
    // computeIntrinsicLogicalWidthContributions(), so a keyword minimum or maximum cannot read the
    // content based size back out of them and has to measure it again. So has a fit-content() with a
    // fixed argument.
    // (A zero-width deprecated flex item still flexes, so its 0 is not a usable fixed width.)
    auto hasFixedLogicalWidth = [&] {
        auto logicalWidth = overridingLogicalWidthForFlexBasisComputation().value_or(style().logicalWidth());
        if (logicalWidth.isFitContentFunction())
            return !!logicalWidth.fitContentArgument().tryFixed();
        auto fixedLogicalWidth = logicalWidth.tryFixed();
        return fixedLogicalWidth && fixedLogicalWidth->isPositiveOrZero() && !(isDeprecatedFlexItem() && !static_cast<int>(fixedLogicalWidth->resolveZoom(style().usedZoomForLength())));
    };

    auto measureKeywordLogicalWidth = [&](bool isMaxContent) {
        // The contributions are constrained when they are read, which may be outside of their computation.
        SetLayoutNeededForbiddenScope layoutForbiddenScope(*this);
        std::optional<IntrinsicLogicalWidthComputationScope> intrinsicWidthComputationScope;
        if (!layoutContext().isComputingIntrinsicLogicalWidthFor(*this))
            intrinsicWidthComputationScope.emplace(layoutContext(), *this);
        if (isMaxContent)
            return computeSizingKeywordLogicalWidthUsing(CSS::Keyword::MaxContent { }, contentBoxLogicalWidth(), { });
        return computeSizingKeywordLogicalWidthUsing(CSS::Keyword::MinContent { }, contentBoxLogicalWidth(), { });
    };

    // A fit-content() bound clamps its argument between the box's own min-content and max-content sizes. A percentage
    // argument resolves to the initial value here, so "For a maximum size property, treat it as max-content. For a
    // minimum size property, treat it as min-content." (https://drafts.csswg.org/css-sizing-4/#cyclic-percentage-contribution)
    auto fitContentFunctionBound = [&](const auto& bound) {
        auto [minContentLogicalWidth, maxContentLogicalWidth] = hasFixedLogicalWidth()
            ? std::pair { measureKeywordLogicalWidth(false), measureKeywordLogicalWidth(true) }
            : std::pair { minIntrinsicLogicalWidth, maxIntrinsicLogicalWidth };
        auto initialValueFallback = std::same_as<std::decay_t<decltype(bound)>, Style::MaximumSize> ? maxContentLogicalWidth : minContentLogicalWidth;
        return fitContentFunctionContentLogicalWidthContribution(bound.fitContentArgument(), minContentLogicalWidth, maxContentLogicalWidth).value_or(initialValueFallback);
    };

    // Otherwise a keyword bound is the box's own min-content/max-content size, which includes the min/max sizes transferred
    // through the aspect ratio: an indefinite maximum doesn't cap those (CSS Sizing 4 section 5.3).
    // A stretch() bound takes its margins off, resolved against zero as the contributions resolve them.
    auto usedMaxLogicalWidth = [&] {
        // FIXME: We should be able to handle other values for the max logical width here.
        if (auto fixedMaxLogicalWidth = maxLogicalWidth.tryFixed())
            return adjustContentBoxLogicalWidthForBoxSizing(maxLogicalWidth, LayoutUnit { fixedMaxLogicalWidth->resolveZoom(style().usedZoomForLength()) }, 0_lu);

        if (maxLogicalWidth.isFitContentFunction())
            return fitContentFunctionBound(maxLogicalWidth);

        if (maxLogicalWidth.isMinContent() || maxLogicalWidth.isMaxContent()) {
            auto keywordLogicalWidth = [&] {
                if (hasFixedLogicalWidth())
                    return measureKeywordLogicalWidth(maxLogicalWidth.isMaxContent());
                return maxLogicalWidth.isMaxContent() ? maxIntrinsicLogicalWidth : minIntrinsicLogicalWidth;
            }();

            if (maxLogicalWidth.isCalcSize())
                keywordLogicalWidth = resolveCalcSizeLogicalWidth(maxLogicalWidth.calcSize(), keywordLogicalWidth, 0_lu);
            return keywordLogicalWidth;
        }

        return LayoutUnit::max();
    }();

    auto usedMinLogicalWidth = [&] -> LayoutUnit {
        // FIXME: We should be able to handle other values for the min logical width here.
        if (auto fixedMinLogicalWidth = minLogicalWidth.tryFixed(); fixedMinLogicalWidth && fixedMinLogicalWidth->isPositive())
            return adjustContentBoxLogicalWidthForBoxSizing(minLogicalWidth, LayoutUnit { fixedMinLogicalWidth->resolveZoom(style().usedZoomForLength()) }, 0_lu);

        if (minLogicalWidth.isFitContentFunction())
            return fitContentFunctionBound(minLogicalWidth);

        // A min-content minimum floors the contribution at the box's own min-content size,
        // so a smaller max-width cannot clamp it below that (min wins over max).
        if (minLogicalWidth.isMinContent() || minLogicalWidth.isMaxContent()) {
            auto keywordLogicalWidth = [&] {
                if (hasFixedLogicalWidth())
                    return measureKeywordLogicalWidth(minLogicalWidth.isMaxContent());
                return minLogicalWidth.isMaxContent() ? maxIntrinsicLogicalWidth : minIntrinsicLogicalWidth;
            }();

            if (minLogicalWidth.isCalcSize())
                keywordLogicalWidth = resolveCalcSizeLogicalWidth(minLogicalWidth.calcSize(), keywordLogicalWidth, 0_lu);
            return keywordLogicalWidth;
        }

        return { };
    }();

    maxIntrinsicLogicalWidth = std::min(maxIntrinsicLogicalWidth, usedMaxLogicalWidth);
    minIntrinsicLogicalWidth = std::min(minIntrinsicLogicalWidth, usedMaxLogicalWidth);

    maxIntrinsicLogicalWidth = std::max(maxIntrinsicLogicalWidth, usedMinLogicalWidth);
    minIntrinsicLogicalWidth = std::max(minIntrinsicLogicalWidth, usedMinLogicalWidth);

    minContentLogicalWidthContribution = minIntrinsicLogicalWidth + borderAndPadding;
    maxContentLogicalWidthContribution = maxIntrinsicLogicalWidth + borderAndPadding;
}

void RenderBox::computeBlockDirectionMargins(const RenderBoxModelObject& containingBlock, LayoutUnit& marginBefore, LayoutUnit& marginAfter) const
{
    // First assert that we're not calling this method on box types that don't support margins.
    ASSERT(!isRenderTableCell());
    ASSERT(!isRenderTableRow());
    ASSERT(!isRenderTableSection());
    ASSERT(!isRenderTableCol());

    // Margins are calculated with respect to the logical width of the containing block (8.3)
    auto availableSpace = containingBlockLogicalWidthForContent();
    marginBefore = usedStyle().marginBefore(containingBlock.writingMode(), availableSpace).value_or(0_lu);
    marginAfter = usedStyle().marginAfter(containingBlock.writingMode(), availableSpace).value_or(0_lu);
}

void RenderBox::computeAndSetBlockDirectionMargins(const RenderBlock& containingBlock)
{
    LayoutUnit marginBefore;
    LayoutUnit marginAfter;
    computeBlockDirectionMargins(containingBlock, marginBefore, marginAfter);
    containingBlock.setMarginBeforeForChild(*this, marginBefore);
    containingBlock.setMarginAfterForChild(*this, marginAfter);
}

// MARK: - Positioned Layout

inline static LayoutRange getScrollableContainingBlockRange(const RenderBox& containingBlock, BoxAxis physicalAxis)
{
    if (BoxAxis::Horizontal == physicalAxis) {
        // PositionedLayoutConstraints expects us to not have adjusted for left-side scrollbars yet.
        // FIXME: Get PositionedLayoutConstraints to work in pre-corrected coordinates instead of doing "fixup" afterwards.
        auto range = containingBlock.scrollablePaddingAreaOverflowRect().xRange();
        if (containingBlock.isHorizontalWritingMode() && containingBlock.shouldPlaceVerticalScrollbarOnLeft())
            range.moveBy(-containingBlock.verticalScrollbarWidth());
        return range;
    }
    return containingBlock.scrollablePaddingAreaOverflowRect().yRange();
}

LayoutRange RenderBox::containingBlockRangeForPositioned(const RenderBoxModelObject& container, BoxAxis physicalAxis) const
{
    ASSERT(container.canContainAbsolutelyPositionedObjects() || container.canContainFixedPositionObjects());

    bool isContainerInlineAxis = physicalAxis == container.writingMode().inlineAxis();
    auto startEdge = isContainerInlineAxis ? container.borderLogicalLeft() : container.borderBefore();

    if (isFixedPositioned()) {
        if (auto* renderView = dynamicDowncast<RenderView>(container)) {
            return isContainerInlineAxis
                ? LayoutRange(startEdge, renderView->clientLogicalWidthForFixedPosition())
                : LayoutRange(startEdge, renderView->clientLogicalHeightForFixedPosition());
        }
    }

    // Inline containing blocks are formed by positioned (e.g. relative, sticky) inline boxes and by inline boxes with (backdrop-)filter.
    // A replaced element with children (e.g. a positioned canvas with drawable content) is a containing block as well.
    if (container.isInlineBox() || is<RenderReplaced>(container)) {
        return isContainerInlineAxis
            ? LayoutRange(startEdge, container.paddingBoxLogicalWidth())
            : LayoutRange(startEdge, container.paddingBoxLogicalHeight());
    }

    // The block that keeps this out-of-flow box: the container itself, or the nearest non-anonymous block for a container that
    // is not a block (e.g. a positioned table section).
    auto* containingBlock = container.nearestNonAnonymousContainingBlockIncludingSelf();
    if (!containingBlock) {
        ASSERT_NOT_REACHED();
        return { };
    }

    if (auto* fragmentedFlow = dynamicDowncast<RenderFragmentedFlow>(containingBlock)) {
        return isContainerInlineAxis
            ? LayoutRange(startEdge, fragmentedFlow->contentLogicalWidthOfFirstFragment())
            : LayoutRange(startEdge, fragmentedFlow->contentLogicalHeightOfFirstFragment());
    }

    if (enclosingFragmentedFlow() && enclosingFragmentedFlow()->writingMode().inlineAxis() == physicalAxis) {
        LayoutUnit pageOffset = containingBlock->offsetFromLogicalTopOfFirstPage();
        if (RenderFragmentContainer* fragment = containingBlock->fragmentAtBlockOffset(pageOffset)) {
            if (auto boxInfo = containingBlock->renderBoxFragmentInfo(fragment)) {
                auto size = boxInfo->logicalWidth();
                if (BoxAxis::Horizontal == physicalAxis)
                    size -= containingBlock->borderBoxWidth() - containingBlock->paddingBoxWidth();
                else
                    size -= containingBlock->borderBoxHeight() - containingBlock->paddingBoxHeight();
                return LayoutRange(startEdge, std::max<LayoutUnit>(0, size));
            }
        }
    }

    if (!style().positionArea().isNone() && containingBlock->hasRenderOverflow() && containingBlock->hasPotentiallyScrollableOverflow())
        return getScrollableContainingBlockRange(*containingBlock, physicalAxis);

    return BoxAxis::Horizontal == physicalAxis
        ? LayoutRange(startEdge, containingBlock->paddingBoxWidth())
        : LayoutRange(startEdge, containingBlock->paddingBoxHeight());
}

void RenderBox::computeOutOfFlowPositionedLogicalWidth(LogicalExtentComputedValues& computedValues) const
{
    ASSERT(isOutOfFlowPositioned());

    if (CheckedPtr replaced = dynamicDowncast<RenderReplaced>(this))
        return replaced->computeReplacedOutOfFlowPositionedLogicalWidth(computedValues);

    // QUESTIONS
    // FIXME 1: Should we still deal with these the cases of 'left' or 'right' having
    // the type 'static' in determining whether to calculate the static distance?
    // NOTE: 'static' is not a legal value for 'left' or 'right' as of CSS 2.1.

    // FIXME 2: Can perhaps optimize out cases when max-width/min-width are greater
    // than or less than the computed width(). Be careful of box-sizing and
    // percentage issues.

    // The following is based off of the W3C Working Draft from April 11, 2006 of
    // CSS 2.1: Section 10.3.7 "Absolutely positioned, non-replaced elements"
    // <http://www.w3.org/TR/CSS21/visudet.html#abs-non-replaced-width>
    // (block-style-comments in this function and in computeOutOfFlowPositionedLogicalWidthUsing()
    // correspond to text from the spec)

    PositionedLayoutConstraints inlineConstraints(*this, LogicalBoxAxis::Inline);
    inlineConstraints.computeInsets();

    // Calculate the used width. See CSS2 § 10.3.7.
    auto& styleToUse = style();
    auto usedWidth = computeOutOfFlowPositionedLogicalWidthUsing(styleToUse.logicalWidth(), inlineConstraints);

    LayoutUnit transferredMinSize = LayoutUnit::min();
    LayoutUnit transferredMaxSize = LayoutUnit::max();
    if (shouldComputeLogicalHeightFromAspectRatio())
        std::tie(transferredMinSize, transferredMaxSize) = computeMinMaxLogicalWidthFromAspectRatio();

    // Clamp by max-width.
    auto usedMaxWidth = LayoutUnit::max();
    if (auto& logicalMaxWidth = styleToUse.logicalMaxWidth(); !logicalMaxWidth.isNone())
        usedMaxWidth = computeOutOfFlowPositionedLogicalWidthUsing(logicalMaxWidth, inlineConstraints);
    if (transferredMaxSize < usedMaxWidth)
        usedMaxWidth = computeOutOfFlowPositionedLogicalWidthUsing(Style::MaximumSize { Style::MaximumSize::Fixed { transferredMaxSize } }, inlineConstraints);
    if (usedWidth > usedMaxWidth)
        usedWidth = usedMaxWidth;

    // Clamp by min-width.
    auto usedMinWidth = LayoutUnit::min();
    if (auto& logicalMinWidth = styleToUse.logicalMinWidth(); !logicalMinWidth.isKnownZero())
        usedMinWidth = computeOutOfFlowPositionedLogicalWidthUsing(logicalMinWidth, inlineConstraints);
    if (transferredMinSize > usedMinWidth)
        usedMinWidth = computeOutOfFlowPositionedLogicalWidthUsing(Style::MinimumSize { Style::MinimumSize::Fixed { transferredMinSize } }, inlineConstraints);

    if (is<RenderTable>(*this)) {
        // The used width of a table is the greater of the resolved table width, and the used min-width of the table.
        usedMinWidth = std::max(usedMinWidth, minContentLogicalWidthContribution() - inlineConstraints.bordersPlusPadding());
    }

    if (usedWidth < usedMinWidth)
        usedWidth = usedMinWidth;

    bool hasWidthBorderBoxAspectRatio = style().aspectRatio().hasRatio()
        && style().boxSizingForAspectRatio() == BoxSizing::BorderBox
        && style().logicalWidth().isAuto();

    // Set the final width value.
    computedValues.extent = hasWidthBorderBoxAspectRatio ? usedWidth : usedWidth + inlineConstraints.bordersPlusPadding();

    // Calculate the position.
    inlineConstraints.resolvePosition(computedValues);
    inlineConstraints.fixupLogicalLeftPosition(computedValues);

    // Adjust logicalLeft if we need to for the flipped version of our writing mode in fragments.
    // FIXME: Add support for other types of objects as containerBlock, not only RenderBlock.
    if (enclosingFragmentedFlow() && isWritingModeRoot() && inlineConstraints.isOrthogonal()) {
        if (CheckedPtr container = dynamicDowncast<RenderBlock>(inlineConstraints.container())) {
            ASSERT(canHaveBoxInfoInFragment(inlineConstraints.container()));
            LayoutUnit logicalLeftPos = computedValues.position;
            LayoutUnit cbPageOffset = container->offsetFromLogicalTopOfFirstPage();
            RenderFragmentContainer* cbFragment = container->fragmentAtBlockOffset(cbPageOffset);
            if (cbFragment) {
                RenderBoxFragmentInfo* boxInfo = container->renderBoxFragmentInfo(cbFragment);
                if (boxInfo) {
                    logicalLeftPos += boxInfo->logicalLeft();
                    computedValues.position = logicalLeftPos;
                }
            }
        }
    }
}

template<typename SizeType> LayoutUnit RenderBox::computeOutOfFlowPositionedLogicalWidthUsing(const SizeType& logicalWidth, const PositionedLayoutConstraints& inlineConstraints) const
{
    auto fallback = [&] -> LayoutUnit {
        bool shrinkToFit = inlineConstraints.insetFitsContent() || !inlineConstraints.alignmentAppliesStretch(ItemPosition::Stretch);
        if (shrinkToFit) {
            auto preferredWidth = maxContentLogicalWidthContribution() - inlineConstraints.bordersPlusPadding();
            auto preferredMinWidth = minContentLogicalWidthContribution() - inlineConstraints.bordersPlusPadding();
            return std::min(std::max(preferredMinWidth, inlineConstraints.availableContentSpace()), preferredWidth);
        }
        return inlineConstraints.availableContentSpace();
    };

    auto intrinsic = [&](const auto& keyword) -> LayoutUnit {
        auto availableSpace = inlineConstraints.containingSize();
        availableSpace -= inlineConstraints.insetBeforeValue();
        availableSpace -= inlineConstraints.insetAfterValue();
        auto intrinsicWidthComputationScope = IntrinsicLogicalWidthComputationScope { view().frameView().layoutContext(), *this };
        return std::max(0_lu, computeSizingKeywordLogicalWidthUsing(keyword, availableSpace, inlineConstraints.bordersPlusPadding()) - inlineConstraints.bordersPlusPadding());
    };

    auto keywordLogicalWidth = WTF::switchOn(logicalWidth,
        [&](const typename SizeType::Fixed& fixedLogicalWidth) -> LayoutUnit {
            return adjustContentBoxLogicalWidthForBoxSizing(logicalWidth, LayoutUnit { fixedLogicalWidth.resolveZoom(style().usedZoomForLength()) }, inlineConstraints.containingInlineSize());
        },
        [&](const typename SizeType::Percentage& percentageLogicalWidth) -> LayoutUnit {
            return adjustContentBoxLogicalWidthForBoxSizing(logicalWidth, Style::evaluate<LayoutUnit>(percentageLogicalWidth, inlineConstraints.containingSize()), inlineConstraints.containingInlineSize());
        },
        [&](const typename SizeType::Calc& calculatedLogicalWidth) -> LayoutUnit {
            return adjustContentBoxLogicalWidthForBoxSizing(logicalWidth, Style::evaluate<LayoutUnit>(calculatedLogicalWidth, inlineConstraints.containingSize(), style().usedZoomForLength()), inlineConstraints.containingInlineSize());
        },
        [&](const typename SizeType::CalcSize& calcSizeLogicalWidth) -> LayoutUnit {
            return adjustContentBoxLogicalWidthForBoxSizing(Style::evaluate<LayoutUnit>(calcSizeLogicalWidth, inlineConstraints.containingSize(), style().usedZoomForLength()));
        },
        [&](const CSS::Keyword::FitContent& keyword) -> LayoutUnit {
            if (!logicalWidth.isFitContentFunction())
                return intrinsic(keyword);
            // "The <length-percentage> argument is resolved exactly as for <length-percentage> values standing alone",
            // so against the containing block rather than the space the insets leave.
            auto intrinsicWidthComputationScope = IntrinsicLogicalWidthComputationScope { view().frameView().layoutContext(), *this };
            return std::max(0_lu, computeFitContentFunctionLogicalWidthUsing(logicalWidth.fitContentArgument(), inlineConstraints.containingSize(), inlineConstraints.bordersPlusPadding()) - inlineConstraints.bordersPlusPadding());
        },
        [&](const CSS::Keyword::Stretch&) -> LayoutUnit {
            return inlineConstraints.availableContentSpace();
        },
        [&](const CSS::Keyword::WebkitFillAvailable&) -> LayoutUnit {
            return inlineConstraints.availableContentSpace();
        },
        [&](const CSS::Keyword::MinContent& keyword) -> LayoutUnit {
            return intrinsic(keyword);
        },
        [&](const CSS::Keyword::MaxContent& keyword) -> LayoutUnit {
            return intrinsic(keyword);
        },
        [&](const CSS::Keyword::Intrinsic&) -> LayoutUnit {
            if (shouldComputeLogicalWidthFromAspectRatio())
                return inlineConstraints.containingSize();
            return fallback();
        },
        [&](const CSS::Keyword::MinIntrinsic&) -> LayoutUnit {
            if (shouldComputeLogicalWidthFromAspectRatio())
                return inlineConstraints.containingSize();
            return fallback();
        },
        [&](const CSS::Keyword::Auto&) -> LayoutUnit {
            if constexpr (std::same_as<SizeType, Style::MinimumSize>) {
                if (shouldComputeLogicalWidthFromAspectRatio()) {
                    auto intrinsicWidthComputationScope = IntrinsicLogicalWidthComputationScope { view().frameView().layoutContext(), *this };
                    auto [minLogicalWidth, maxLogicalWidth] = computeIntrinsicLogicalWidths();
                    return minLogicalWidth;
                }
                return 0_lu;
            } else {
                if (shouldComputeLogicalWidthFromAspectRatio()) {
                    auto logicalWidth = constrainLogicalWidthByMinMax(computeLogicalWidthFromAspectRatio(), inlineConstraints.containingSize(), *containingBlock(), AllowIntrinsic::No);
                    return style().boxSizingForAspectRatio() == BoxSizing::BorderBox ? logicalWidth : logicalWidth - inlineConstraints.bordersPlusPadding();
                }
                return fallback();
            }
        },
        [&](const CSS::Keyword::None&) -> LayoutUnit {
            return inlineConstraints.containingSize();
        }
    );

    if (logicalWidth.isCalcSize()) {
        auto calcSizeLogicalWidth = logicalWidth.calcSize();
        if (calcSizeLogicalWidth.behavesAsKeyword())
            return resolveCalcSizeLogicalWidth(calcSizeLogicalWidth, keywordLogicalWidth, inlineConstraints.containingSize());
    }

    return keywordLogicalWidth;
}

void RenderBox::computeOutOfFlowPositionedLogicalHeight(LogicalExtentComputedValues& computedValues) const
{
    ASSERT(isOutOfFlowPositioned());

    if (CheckedPtr replaced = dynamicDowncast<RenderReplaced>(this))
        return replaced->computeReplacedOutOfFlowPositionedLogicalHeight(computedValues);

    PositionedLayoutConstraints blockConstraints(*this, LogicalBoxAxis::Block);
    blockConstraints.computeInsets();

    // Calculate the used height. See CSS2 § 10.6.4.
    auto& styleToUse = style();
    LayoutUnit computedHeight = computedValues.extent;
    LayoutUnit usedHeight = computeOutOfFlowPositionedLogicalHeightUsing(styleToUse.logicalHeight(), computedHeight, blockConstraints);

    // Clamp by max-height.
    if (auto logicalMaxHeight = styleToUse.logicalMaxHeight(); !logicalMaxHeight.isNone()) {
        auto usedMaxHeight = computeOutOfFlowPositionedLogicalHeightUsing(logicalMaxHeight, computedHeight, blockConstraints);
        if (usedHeight > usedMaxHeight)
            usedHeight = usedMaxHeight;
    }

    // Clamp by min-height.
    if (auto& logicalMinHeight = styleToUse.logicalMinHeight(); logicalMinHeight.isAuto() || !logicalMinHeight.isKnownZero()) {
        auto usedMinHeight = computeOutOfFlowPositionedLogicalHeightUsing(logicalMinHeight, computedHeight, blockConstraints);
        if (usedHeight < usedMinHeight)
            usedHeight = usedMinHeight;
    }

    // Set the final height value.
    if (is<RenderTable>(*this)) {
        // Table content can expand the table beyond the specified height. The out-of-flow constraint
        // equation can produce a height smaller than content (e.g. height: 100% of a 0px
        // containing block). In-flow tables don't need this because their logicalHeight
        // is the accumulated section height and nothing overrides it.
        usedHeight = std::max(usedHeight, computedValues.extent - blockConstraints.bordersPlusPadding());
    }

    computedValues.extent = usedHeight + blockConstraints.bordersPlusPadding();

    // Calculate the position.
    blockConstraints.resolvePosition(computedValues);
    blockConstraints.adjustLogicalTopWithLogicalHeightIfNeeded(computedValues);

    // Adjust logicalTop if we need to for perpendicular writing modes in fragments.
    // FIXME: Add support for other types of objects as containerBlock, not only RenderBlock.
    if (enclosingFragmentedFlow() && blockConstraints.isOrthogonal()) {
        if (CheckedPtr container = dynamicDowncast<RenderBlock>(blockConstraints.container())) {
            ASSERT(canHaveBoxInfoInFragment(blockConstraints.container()));
            LayoutUnit logicalTopPos = computedValues.position;
            LayoutUnit cbPageOffset = container->offsetFromLogicalTopOfFirstPage() - logicalLeft();
            RenderFragmentContainer* cbFragment = container->fragmentAtBlockOffset(cbPageOffset);
            if (cbFragment) {
                RenderBoxFragmentInfo* boxInfo = container->renderBoxFragmentInfo(cbFragment);
                if (boxInfo) {
                    logicalTopPos += boxInfo->logicalLeft();
                    computedValues.position = logicalTopPos;
                }
            }
        }
    }
}

LayoutUnit RenderBox::computeOutOfFlowPositionedLogicalHeightUsing(const Style::PreferredSize& logicalHeight, LayoutUnit computedHeight, const PositionedLayoutConstraints& blockConstraints) const
{
    auto contentLogicalHeight = computedHeight - blockConstraints.bordersPlusPadding();

    // Table height is determined by content when height is auto (tables don't stretch to fill insets).
    if (isRenderTable() && logicalHeight.isAuto())
        return contentLogicalHeight;

    bool fromAspectRatio = shouldComputeLogicalHeightFromAspectRatio();
    bool logicalHeightIsAuto = logicalHeight.isAuto() && !fromAspectRatio;

    if (!logicalHeightIsAuto) {
        if (logicalHeight.isFillAvailable())
            return adjustContentBoxLogicalHeightForBoxSizing(computeSizingKeywordLogicalContentHeightUsing(logicalHeight, contentLogicalHeight, blockConstraints.bordersPlusPadding()).value_or(0_lu));
        if (logicalHeight.isStretch())
            return blockConstraints.availableContentSpace();
        // Intrinsic sizing keywords behave as auto in the block axis, so they resolve through the aspect ratio too.
        if (fromAspectRatio) {
            auto resolvedLogicalHeight = blockSizeFromAspectRatio(horizontalBorderAndPaddingExtent(), verticalBorderAndPaddingExtent(), style().logicalAspectRatio(), style().boxSizingForAspectRatio(), logicalWidth(), style().aspectRatio(), isRenderReplaced());
            return std::max(LayoutUnit(), resolvedLogicalHeight - blockConstraints.bordersPlusPadding());
        }
        if (logicalHeight.isIntrinsic())
            return adjustContentBoxLogicalHeightForBoxSizing(computeSizingKeywordLogicalContentHeightUsing(logicalHeight, contentLogicalHeight, blockConstraints.bordersPlusPadding()).value_or(0_lu));
        return adjustContentBoxLogicalHeightForBoxSizing(logicalHeight, Style::evaluate<LayoutUnit>(logicalHeight, blockConstraints.containingSize(), style().usedZoomForLength()), blockConstraints.containingInlineSize());
    }

    bool shrinkToFit = blockConstraints.insetFitsContent() || !blockConstraints.alignmentAppliesStretch(ItemPosition::Stretch);
    if (!shrinkToFit)
        return blockConstraints.availableContentSpace();

    return contentLogicalHeight;
}

LayoutUnit RenderBox::computeOutOfFlowPositionedLogicalHeightUsing(const Style::MinimumSize& originalLogicalHeight, LayoutUnit computedHeight, const PositionedLayoutConstraints& blockConstraints) const
{
    auto contentLogicalHeight = computedHeight - blockConstraints.bordersPlusPadding();

    auto logicalHeight = originalLogicalHeight;

    if (logicalHeight.isAuto()) {
        if (shouldComputeLogicalHeightFromAspectRatio())
            logicalHeight = Style::MinimumSize::Fixed { computedHeight };
        else
            logicalHeight = 0_css_px;
    }

    if (logicalHeight.isFillAvailable() || logicalHeight.isIntrinsic())
        return adjustContentBoxLogicalHeightForBoxSizing(computeSizingKeywordLogicalContentHeightUsing(logicalHeight, contentLogicalHeight, blockConstraints.bordersPlusPadding()).value_or(0_lu));
    if (logicalHeight.isStretch())
        return blockConstraints.availableContentSpace();
    return adjustContentBoxLogicalHeightForBoxSizing(logicalHeight, Style::evaluate<LayoutUnit>(logicalHeight, blockConstraints.containingSize(), style().usedZoomForLength()), blockConstraints.containingInlineSize());
}

LayoutUnit RenderBox::computeOutOfFlowPositionedLogicalHeightUsing(const Style::MaximumSize& logicalHeight, LayoutUnit computedHeight, const PositionedLayoutConstraints& blockConstraints) const
{
    auto contentLogicalHeight = computedHeight - blockConstraints.bordersPlusPadding();

    if (logicalHeight.isFillAvailable() || logicalHeight.isIntrinsic())
        return adjustContentBoxLogicalHeightForBoxSizing(computeSizingKeywordLogicalContentHeightUsing(logicalHeight, contentLogicalHeight, blockConstraints.bordersPlusPadding()).value_or(0_lu));
    if (logicalHeight.isStretch())
        return blockConstraints.availableContentSpace();
    return adjustContentBoxLogicalHeightForBoxSizing(logicalHeight, Style::evaluate<LayoutUnit>(logicalHeight, blockConstraints.containingSize(), style().usedZoomForLength()), blockConstraints.containingInlineSize());
}

PositionWithAffinity RenderBox::positionForPoint(const LayoutPoint& point, HitTestSource source, const RenderFragmentContainer* fragment)
{
    // no children...return this render object's element, if there is one, and offset 0
    if (!firstChild())
        return createPositionWithAffinity(nonPseudoElement() ? firstPositionInOrBeforeNode(protect(nonPseudoElement())) : Position());

    if (isRenderTable() && nonPseudoElement()) {
        LayoutUnit right = contentBoxWidth() + horizontalBorderAndPaddingExtent();
        LayoutUnit bottom = contentBoxHeight() + verticalBorderAndPaddingExtent();

        if (point.x() < 0 || point.x() > right || point.y() < 0 || point.y() > bottom) {
            if (point.x() <= right / 2)
                return createPositionWithAffinity(firstPositionInOrBeforeNode(protect(nonPseudoElement())));
            return createPositionWithAffinity(lastPositionInOrAfterNode(protect(nonPseudoElement())));
        }
    }

    // Pass off to the closest child.
    LayoutUnit minDist = LayoutUnit::max();
    RenderBox* closestRenderer = nullptr;

    for (CheckedRef renderer : childrenOfType<RenderBox>(*this)) {
        if (CheckedPtr fragmentedFlow = dynamicDowncast<RenderFragmentedFlow>(*this)) {
            ASSERT(fragment || fragmentedFlow->isSkippedContent());
            if (!fragmentedFlow->objectShouldFragmentInFlowFragment(renderer.ptr(), fragment))
                continue;
        }

        if ((!renderer->firstChild() && !renderer->isInline() && !is<RenderBlockFlow>(renderer))
            || (source == HitTestSource::Script ? renderer->style().visibility() != Visibility::Visible : renderer->usedStyle().visibility() != UsedVisibility::Visible))
            continue;

        LayoutUnit top = renderer->borderTop() + renderer->paddingTop() + renderer->y();
        LayoutUnit bottom = top + renderer->contentBoxHeight();
        LayoutUnit left = renderer->borderLeft() + renderer->paddingLeft() + renderer->x();
        LayoutUnit right = left + renderer->contentBoxWidth();

        if (point.x() <= right && point.x() >= left && point.y() >= top && point.y() <= bottom)
            return renderer->positionForPoint(point - renderer->locationOffset(), source, fragment);

        // Find the distance from (x, y) to the box. Split the space around the box into 8 pieces
        // and use a different compare depending on which piece (x, y) is in.
        LayoutPoint cmp;
        if (point.x() > right) {
            if (point.y() < top)
                cmp = LayoutPoint(right, top);
            else if (point.y() > bottom)
                cmp = LayoutPoint(right, bottom);
            else
                cmp = LayoutPoint(right, point.y());
        } else if (point.x() < left) {
            if (point.y() < top)
                cmp = LayoutPoint(left, top);
            else if (point.y() > bottom)
                cmp = LayoutPoint(left, bottom);
            else
                cmp = LayoutPoint(left, point.y());
        } else {
            if (point.y() < top)
                cmp = LayoutPoint(point.x(), top);
            else
                cmp = LayoutPoint(point.x(), bottom);
        }

        LayoutSize difference = cmp - point;

        LayoutUnit dist = difference.width() * difference.width() + difference.height() * difference.height();
        if (dist < minDist) {
            closestRenderer = renderer.ptr();
            minDist = dist;
        }
    }

    if (closestRenderer)
        return closestRenderer->positionForPoint(point - closestRenderer->locationOffset(), source, fragment);

    return createPositionWithAffinity(firstPositionInOrBeforeNode(protect(nonPseudoElement())));
}

bool RenderBox::shrinkToAvoidFloats() const
{
    // Floating objects don't shrink. Objects that don't avoid floats don't shrink. Non-inline box type of inline level elements don't shrink.
    if (isInline() || isFloating() || !avoidsFloats())
        return false;

    // Only auto width objects can possibly shrink to avoid floats.
    return style().width().isAuto();
}

bool RenderBox::avoidsFloats() const
{
    if (is<RenderReplaced>(*this) || isLegend() || (element() && element()->isFormControlElement()))
        return true;

#if ENABLE(MATHML)
    if (is<RenderMathMLBlock>(*this))
        return true;
#endif

    if (CheckedPtr renderBlock = dynamicDowncast<RenderBlock>(*this))
        return renderBlock->createsNewFormattingContext();

    return false;
}

void RenderBox::addOverflowFromFloatBox(const FloatingObject& floatBox)
{
    if (!floatBox.renderer())
        return;
    CheckedPtr blockFlow = dynamicDowncast<RenderBlockFlow>(*this);
    auto options = blockFlow && blockFlow->establishesLineClampContainer() ? OptionSet { ComputeOverflowOptions::DoesNotContributeToScrollableOverflow } : OptionSet<ComputeOverflowOptions> { };
    addOverflowWithRendererOffset(*floatBox.renderer(), floatBox.locationOffsetOfBorderBox(), options);
}

RenderOverflow& RenderBox::ensureOverflow()
{
    if (!m_overflow)
        m_overflow = makeUnique<RenderOverflow>(blockStartRelativePaddingBoxRect(), borderBoxRect(), blockStartRelativeContentBoxRect());

    return *m_overflow;
}

void RenderBox::blockStartRelativeToPhysical(LayoutRect& rect) const
{
    if (!writingMode().isBlockFlipped())
        return;

    if (isHorizontalWritingMode())
        rect.setY(borderBoxHeight() - rect.maxY());
    else
        rect.setX(borderBoxWidth() - rect.maxX());
}

void RenderBox::blockStartRelativeToPhysical(FloatRect& rect) const
{
    if (!writingMode().isBlockFlipped())
        return;

    if (isHorizontalWritingMode())
        rect.setY(borderBoxHeight() - rect.maxY());
    else
        rect.setX(borderBoxWidth() - rect.maxX());
}

void RenderBox::blockStartRelativeToPhysical(RepaintRects& rects) const
{
    if (!writingMode().isBlockFlipped())
        return;

    rects.blockStartRelativeToPhysical(borderBoxSize(), isHorizontalWritingMode());
}

void RenderBox::applyAutomaticContentBasedMinimumSize(LayoutUnit& minLogicalWidth, LayoutUnit& maxLogicalWidth) const
{
    std::tie(minLogicalWidth, maxLogicalWidth) = applyAutomaticContentBasedMinimumSizeBody(minLogicalWidth, maxLogicalWidth);
}

void RenderBox::applyTransferredMinMaxSizesFromAspectRatio(LayoutUnit& minContentLogicalWidth, LayoutUnit& maxContentLogicalWidth) const
{
    std::tie(minContentLogicalWidth, maxContentLogicalWidth) = applyTransferredMinMaxSizesFromAspectRatioBody(minContentLogicalWidth, maxContentLogicalWidth);
}

LayoutUnit RenderBox::offsetFromLogicalTopOfFirstPage() const
{
    auto* layoutState = view().frameView().layoutContext().layoutState();
    if ((layoutState && !layoutState->isPaginated()) || (!layoutState && !enclosingFragmentedFlow()))
        return 0;

    if (CheckedPtr inlineBox = dynamicDowncast<RenderBoxModelObject>(container()); inlineBox && inlineBox->isInlineBox() && isOutOfFlowPositioned()) {
        // The box is positioned relative to the inline box, which is positioned in its block container.
        auto inlineBoxOffset = toLayoutSize(inlineBox->blockStartRelativeFirstFragmentBorderBoxRect().location());
        auto logicalTopInBlockContainer = logicalTop() + (inlineBox->isHorizontalWritingMode() ? inlineBoxOffset.height() : inlineBoxOffset.width());
        return protect(LayoutIntegration::LineLayout::blockContainer(*inlineBox))->offsetFromLogicalTopOfFirstPage() + logicalTopInBlockContainer;
    }
    return protect(containingBlock())->offsetFromLogicalTopOfFirstPage() + logicalTop();
}

LayoutBoxExtent RenderBox::scrollPaddingForViewportRect(const LayoutRect& viewportRect)
{
    return Style::extentForRect(style().scrollPaddingBox(), viewportRect, style().usedZoomForLength());
}

// hasAutoZIndex only returns true if the element is positioned or a flex-item since
// position:static elements that are not flex-items get their z-index coerced to auto.
bool RenderBox::requiresLayer() const
{
    return RenderBoxModelObject::requiresLayer()
        || isDocumentElementRenderer()
        || hasTransformRelatedProperty()
        || hasHiddenBackface()
        || hasReflection()
        || isRenderViewTransitionCapture()
        || hasNonVisibleOverflow()
        || style().specifiesColumns()
        || style().usedContain().contains(Style::ContainValue::Layout)
#if ENABLE(SPATIAL_PORTAL)
        || style().spatial() == SpatialType::Portal
#endif
        || !style().usedZIndex().isAuto();
}

using ShapeOutsideInfoMap = SingleThreadWeakHashMap<const RenderBox, std::unique_ptr<ShapeOutsideInfo>>;
NODELETE static ShapeOutsideInfoMap& shapeOutsideInfoMap()
{
    static NeverDestroyed<ShapeOutsideInfoMap> staticInfoMap;
    return staticInfoMap;
}

ShapeOutsideInfo* RenderBox::shapeOutsideInfo() const
{
    if (!renderBoxHasShapeOutsideInfo())
        return nullptr;

    if (!ShapeOutsideInfo::isEnabledFor(*this))
        return nullptr;

    return shapeOutsideInfoMap().get(*this);
}

ShapeOutsideInfo& RenderBox::ensureShapeOutsideInfo()
{
    setRenderBoxHasShapeOutsideInfo(true);
    return *shapeOutsideInfoMap().ensure(*this, [&] {
        return makeUnique<ShapeOutsideInfo>(*this);
    }).iterator->value;
}

void RenderBox::removeShapeOutsideInfo()
{
    if (!renderBoxHasShapeOutsideInfo())
        return;

    setRenderBoxHasShapeOutsideInfo(false);
    shapeOutsideInfoMap().remove(*this);
    if (layoutBox().shape())
        layoutBox().setShape({ });
}

bool RenderBox::fixedElementLaysOutRelativeToFrame(const LocalFrameView& frameView) const
{
    return isFixedPositioned() && container()->isRenderView() && frameView.fixedElementsLayoutRelativeToFrame();
}

LayoutBoxExtent RenderBox::boxShadowOutsetExtent() const
{
    return Style::shadowOutsetExtent(style().boxShadow(), style().usedZoomForLength());
}

int RenderBox::evaluatedReflectionOffset(LayoutUnit referenceLength) const
{
    return Style::evaluate<int>(style().boxReflect().tryReflection()->offset, referenceLength, style().usedZoomForLength());
}

bool RenderBox::borderShapeIntersectsHitTestLocation(LayoutRect borderRect, NOESCAPE HitTestLocationView hitTestLocation) const
{
    return BorderShape::shapeForBorderRect(usedStyle(), borderRect).shapeIntersectsHitTestLocation(*hitTestLocation, style().deviceScaleFactor());
}

bool RenderBox::basicShapeClipPathContainsPoint(LayoutPoint localPoint) const
{
    auto clipPath = style().clipPath().tryBasicShape();
    if (!clipPath)
        return false;
    return Style::path(clipPath->shape(), referenceBoxRect(clipPath->referenceBox()), style().usedZoomForLength()).contains(localPoint, Style::windRule(clipPath->shape()));
}

bool RenderBox::referenceClipPathHitsPoint(LayoutPoint localPoint) const
{
    auto clipPath = style().clipPath().tryReference();
    if (!clipPath)
        return true;
    RefPtr element = protect(document())->getElementById(clipPath->fragment());
    if (!is<SVGClipPathElement>(element) || !element->renderer())
        return true;
    if (CheckedPtr clipper = dynamicDowncast<RenderSVGResourceClipper>(element->renderer()))
        return clipper->hitTestClipContent(FloatRect { borderBoxRect() }, localPoint);
    if (CheckedPtr clipper = dynamicDowncast<LegacyRenderSVGResourceClipper>(element->renderer()))
        return clipper->hitTestClipContent(FloatRect { borderBoxRect() }, FloatPoint { localPoint });
    return true;
}

bool RenderBox::hitTestChildAtPoint(RenderObject& child, HitTestRequest request, NOESCAPE HitTestResultView result, NOESCAPE HitTestLocationView locationInContainer, LayoutPoint adjustedLocation, HitTestAction action)
{
    return child.nodeAtPoint(request, *result, *locationInContainer, adjustedLocation, action);
}

void RenderBox::updateHitTestResultAtPoint(NOESCAPE HitTestResultView result, LayoutPoint localPoint) const
{
    updateHitTestResult(*result, localPoint);
}

bool RenderBox::addHitTestResultNode(NOESCAPE HitTestResultView result, HitTestRequest request, NOESCAPE HitTestLocationView locationInContainer, LayoutPoint localPoint, LayoutRect boundsRect) const
{
    updateHitTestResult(*result, localPoint);
    return (*result).addNodeToListBasedTestResult(protect(nodeForHitTest()).get(), request, *locationInContainer, boundsRect) == HitTestProgress::Stop;
}

bool RenderBox::nodeAtPointInRenderBoxModelObject(HitTestRequest request, NOESCAPE HitTestResultView result, NOESCAPE HitTestLocationView locationInContainer, LayoutPoint accumulatedOffset, HitTestAction action)
{
    return RenderBoxModelObject::nodeAtPoint(request, *result, *locationInContainer, accumulatedOffset, action);
}

bool RenderBox::isPercentHeightResolveDisabled() const
{
    return view().frameView().layoutContext().isPercentHeightResolveDisabledFor(*this);
}

LayoutUnit RenderBox::computeIntrinsicSizingKeywordWidthInScope(Style::PreferredSize logicalWidth, LayoutUnit availableWidth, LayoutUnit borderAndPadding) const
{
    IntrinsicLogicalWidthComputationScope scope { view().frameView().layoutContext(), *this };
    return computeSizingKeywordLogicalWidthUsing(logicalWidth, availableWidth, borderAndPadding);
}

LayoutUnit RenderBox::computeIntrinsicSizingKeywordWidthInScope(Style::MinimumSize logicalWidth, LayoutUnit availableWidth, LayoutUnit borderAndPadding) const
{
    IntrinsicLogicalWidthComputationScope scope { view().frameView().layoutContext(), *this };
    return computeSizingKeywordLogicalWidthUsing(logicalWidth, availableWidth, borderAndPadding);
}

LayoutUnit RenderBox::computeIntrinsicSizingKeywordWidthInScope(Style::MaximumSize logicalWidth, LayoutUnit availableWidth, LayoutUnit borderAndPadding) const
{
    IntrinsicLogicalWidthComputationScope scope { view().frameView().layoutContext(), *this };
    return computeSizingKeywordLogicalWidthUsing(logicalWidth, availableWidth, borderAndPadding);
}

LayoutUnit RenderBox::computeIntrinsicSizingKeywordWidthInScope(Style::FlexBasis logicalWidth, LayoutUnit availableWidth, LayoutUnit borderAndPadding) const
{
    IntrinsicLogicalWidthComputationScope scope { view().frameView().layoutContext(), *this };
    return computeSizingKeywordLogicalWidthUsing(logicalWidth, availableWidth, borderAndPadding);
}

RenderBox::LayoutUnitPair RenderBox::computeIntrinsicLogicalWidthsInScope() const
{
    IntrinsicLogicalWidthComputationScope scope { protect(view().frameView().layoutContext()), *this };
    return computeIntrinsicLogicalWidths();
}

RenderBox::LayoutUnitPair RenderBox::usedBlockDirectionMarginsForContainingBlockWidth() const
{
    return {
        usedStyle().marginBefore(ReferenceSize::ContainingBlockLogicalWidth).value_or(0_lu),
        usedStyle().marginAfter(ReferenceSize::ContainingBlockLogicalWidth).value_or(0_lu)
    };
}

bool RenderBox::isNonMockIOSTheme()
{
#if PLATFORM(IOS_FAMILY)
    return !ScrollbarTheme::theme().isMockTheme();
#else
    return false;
#endif
}

Style::MinimumSize RenderBox::minContentMinimumSize()
{
    return CSS::Keyword::MinContent { };
}

Style::MinimumSize RenderBox::fixedMinimumSize(float value)
{
    return Style::MinimumSize::Fixed { value };
}

Style::PreferredSize RenderBox::hundredPercentPreferredSize()
{
    return Style::PreferredSize::Percentage { 100 };
}

bool RenderBox::hasExplicitBlockJustifySelf(const RenderBlockFlow& blockContainer) const
{
    return !style().justifySelf().resolve(&blockContainer.style()).isNormalStretchOrLegacy();
}

float RenderBox::firstLineUsedLineHeight() const
{
    return firstLineStyle().usedLineHeight();
}

const RenderReplaced* RenderBox::asRenderReplaced(const RenderObject& renderer)
{
    return dynamicDowncast<RenderReplaced>(&renderer);
}

const RenderBlockFlow* RenderBox::asRenderBlockFlow(const RenderObject& renderer)
{
    return dynamicDowncast<RenderBlockFlow>(&renderer);
}

const RenderFlexibleBox* RenderBox::asRenderFlexibleBox(const RenderObject& renderer)
{
    return dynamicDowncast<RenderFlexibleBox>(&renderer);
}

Style::PreferredSize RenderBox::stylePreferredSize(bool isLogical, bool isWidth) const
{
    if (isLogical)
        return isWidth ? style().logicalWidth() : style().logicalHeight();
    return isWidth ? style().width() : style().height();
}

Style::MinimumSize RenderBox::styleMinimumSize(bool isLogical, bool isWidth) const
{
    if (isLogical)
        return isWidth ? style().logicalMinWidth() : style().logicalMinHeight();
    return isWidth ? style().minWidth() : style().minHeight();
}

Style::MaximumSize RenderBox::styleMaximumSize(bool isLogical, bool isWidth) const
{
    if (isLogical)
        return isWidth ? style().logicalMaxWidth() : style().logicalMaxHeight();
    return isWidth ? style().maxWidth() : style().maxHeight();
}

Style::ZoomFactor RenderBox::styleUsedZoomForLength() const
{
    return style().usedZoomForLength();
}

LayoutUnit RenderBox::resolveNonnegativeLengthZoom(NonnegativeLength length, Style::ZoomFactor zoom)
{
    return LayoutUnit { length.resolveZoom(zoom) };
}

bool RenderBox::arePreferredSizesEqual(Style::PreferredSize a, Style::PreferredSize b)
{
    return a == b;
}

uint8_t RenderBox::boxElementFlags() const
{
    RefPtr el = element();
    if (!el)
        return 0;
    return (el->hasEditableStyle() ? 1 : 0)
        | (isAnyOf<HTMLInputElement, HTMLSelectElement, HTMLButtonElement, HTMLTextAreaElement, HTMLLegendElement>(el.get()) ? 2 : 0)
        | ((is<HTMLFormControlElement>(el) && !is<HTMLFieldSetElement>(el)) ? 4 : 0)
        | (is<HTMLTableElement>(el) ? 8 : 0);
}

LayoutUnit RenderBox::blockAvailableLogicalWidthForLine(const RenderBlock& containingBlock, LayoutUnit position, LayoutUnit logicalHeight)
{
    return containingBlock.availableLogicalWidthForLine(position, logicalHeight);
}

LayoutUnit RenderBox::blockStartOffsetForLine(const RenderBlock& containingBlock, LayoutUnit position, LayoutUnit logicalHeight)
{
    return containingBlock.startOffsetForLine(position, logicalHeight);
}

LayoutUnit RenderBox::blockEndOffsetForLine(const RenderBlock& containingBlock, LayoutUnit position, LayoutUnit logicalHeight)
{
    return containingBlock.endOffsetForLine(position, logicalHeight);
}

Style::ScrollbarGutter RenderBox::styleScrollbarGutter() const
{
    return style().scrollbarGutter();
}

LayoutBoxExtent RenderBox::styleBorderImageOutsets() const
{
    return style().borderImageOutsets(style().deviceScaleFactor());
}

std::optional<ReflectionDirection> RenderBox::styleReflectionDirection() const
{
    if (auto reflection = style().boxReflect().tryReflection())
        return reflection->direction;
    return std::nullopt;
}

uint8_t RenderBox::styleClipPathKind() const
{
    if (style().clipPath().isBasicShape())
        return 1;
    if (style().clipPath().isReference())
        return 2;
    return 0;
}

Style::ContainIntrinsicSize RenderBox::styleContainIntrinsicSize(bool isWidth) const
{
    return isWidth ? style().containIntrinsicWidth() : style().containIntrinsicHeight();
}

RenderBox::OptionalLayoutUnit RenderBox::styleContainIntrinsicLength(bool isWidth) const
{
    auto length = isWidth ? style().containIntrinsicWidth().tryLength() : style().containIntrinsicHeight().tryLength();
    if (!length)
        return std::nullopt;
    return LayoutUnit { length->resolveZoom(style().usedZoomForLength()) };
}

uint8_t RenderBox::elementLayoutFlags(const RenderElement& element)
{
    const auto& s = element.style();
    auto display = s.display();
    auto dir = s.marqueeDirection();
    return ((display == Style::DisplayType::BlockFlow || display == Style::DisplayType::InlineFlowRoot) ? 1 : 0)
        | (s.logicalWidth().isFixed() ? 2 : 0)
        | ((dir == MarqueeDirection::Auto || dir == MarqueeDirection::Forward || dir == MarqueeDirection::Backward || dir == MarqueeDirection::Left || dir == MarqueeDirection::Right) ? 4 : 0)
        | (s.flexWrap().isMultiline() ? 8 : 0)
        | ((s.boxOrient() == BoxOrient::Vertical && s.boxAlign() == BoxAlignment::Stretch) ? 16 : 0)
        | ((s.boxOrient() == BoxOrient::Horizontal || s.boxAlign() != BoxAlignment::Stretch) ? 32 : 0);
}

uint8_t RenderBox::tableCellLayoutFlags(const RenderBox& cell)
{
    auto* tableCell = dynamicDowncast<RenderTableCell>(cell);
    if (!tableCell)
        return 0;
    auto* table = tableCell->table();
    return (table ? 1 : 0) | ((table && table->style().logicalHeight().isAuto()) ? 2 : 0);
}

void RenderBox::addFragmentsVisualEffectOverflowIfNeeded()
{
    if (CheckedPtr fragmentedFlow = enclosingFragmentedFlow())
        fragmentedFlow->addFragmentsVisualEffectOverflow(*this);
}

void RenderBox::addFragmentsOverflowFromChildIfNeeded(const RenderBox& renderer, LayoutSize offsetFromThis)
{
    if (CheckedPtr fragmentedFlow = enclosingFragmentedFlow())
        fragmentedFlow->addFragmentsOverflowFromChild(*this, renderer, offsetFromThis);
}

bool RenderBox::addFragmentsVisualOverflowIfNeeded(LayoutRect visualOverflowRect)
{
    if (CheckedPtr fragmentedFlow = enclosingFragmentedFlow()) {
        fragmentedFlow->addFragmentsVisualOverflow(*this, visualOverflowRect);
        return true;
    }
    return false;
}

void RenderBox::clearFragmentsOverflowIfNeeded()
{
    if (CheckedPtr fragmentedFlow = enclosingFragmentedFlow())
        fragmentedFlow->clearFragmentsOverflow(*this);
}

std::pair<LayoutUnit, LayoutUnit> RenderBox::positionedContainingSizes(LogicalBoxAxis axis) const
{
    PositionedLayoutConstraints constraints(*this, axis);
    return { constraints.containingSize(), constraints.containingInlineSize() };
}

LayoutUnit RenderBox::evaluatedMinimumMargin(LogicalBoxSide side, LayoutUnit availableWidth) const
{
    auto zoom = style().usedZoomForLength();
    switch (side) {
    case LogicalBoxSide::InlineStart:
        return Style::evaluateMinimum<LayoutUnit>(style().marginStart(), availableWidth, zoom);
    case LogicalBoxSide::InlineEnd:
        return Style::evaluateMinimum<LayoutUnit>(style().marginEnd(), availableWidth, zoom);
    case LogicalBoxSide::BlockStart:
        return Style::evaluateMinimum<LayoutUnit>(style().marginBefore(), availableWidth, zoom);
    case LogicalBoxSide::BlockEnd:
        return Style::evaluateMinimum<LayoutUnit>(style().marginAfter(), availableWidth, zoom);
    default:
        ASSERT_NOT_REACHED();
        return 0_lu;
    }
}

LayoutUnit RenderBox::evaluatePreferredSize(Style::PreferredSize size, LayoutUnit ref, Style::ZoomFactor zoom)
{
    return Style::evaluate<LayoutUnit>(size, ref, zoom);
}

LayoutUnit RenderBox::evaluateMinimumSize(Style::MinimumSize size, LayoutUnit ref, Style::ZoomFactor zoom)
{
    return Style::evaluate<LayoutUnit>(size, ref, zoom);
}

LayoutUnit RenderBox::evaluateMaximumSize(Style::MaximumSize size, LayoutUnit ref, Style::ZoomFactor zoom)
{
    return Style::evaluate<LayoutUnit>(size, ref, zoom);
}

LayoutUnit RenderBox::evaluateFlexBasis(Style::FlexBasis size, LayoutUnit ref, Style::ZoomFactor zoom)
{
    return Style::evaluate<LayoutUnit>(size, ref, zoom);
}

LayoutUnit RenderBox::evaluateLengthPercentage(Style::LengthPercentage<CSS::NonnegativeLayoutUnitClamped, float> size, LayoutUnit ref, Style::ZoomFactor zoom)
{
    return Style::evaluate<LayoutUnit>(size, ref, zoom);
}

LayoutUnit RenderBox::evaluateCalcSize(Style::UnevaluatedCalcSize size, LayoutUnit ref, Style::ZoomFactor zoom)
{
    return Style::evaluate<LayoutUnit>(size, ref, zoom);
}

LayoutUnit RenderBox::evaluateCalculation(Style::UnevaluatedCalculation<CSS::LengthPercentage<CSS::NonnegativeLayoutUnitClamped, float>> size, LayoutUnit ref, Style::ZoomFactor zoom)
{
    return Style::evaluate<LayoutUnit>(size, ref, zoom);
}

LayoutUnit RenderBox::evaluatePercentage(Style::Percentage<CSS::NonnegativeLayoutUnitClamped, float> size, LayoutUnit ref)
{
    return Style::evaluate<LayoutUnit>(size, ref);
}

LayoutUnit RenderBox::evaluateMinimumSizeZero(Style::MinimumSize size, Style::ZoomFactor zoom)
{
    return Style::evaluateMinimum<LayoutUnit>(size, 0_lu, zoom);
}

bool RenderBox::isFlexContainerHorizontalFlow(const RenderFlexibleBox& flexBox)
{
    return FlexFormattingUtils::isHorizontalFlow(flexBox);
}

bool RenderBox::flexItemUsesContentBasedMinimumBlockSize(const RenderBox& box)
{
    return FlexFormattingUtils::useContentBasedMinimumBlockSize(box);
}

bool RenderBox::flexItemMainAxisIsInlineAxis(const RenderBlock& block)
{
    return FlexFormattingUtils::mainAxisIsFlexItemInlineAxis(block);
}

bool RenderBox::flexItemHasDefiniteCrossSize(const RenderBlock& block)
{
    return FlexFormattingUtils::hasDefiniteCrossSizeForFlexItem(block);
}

FloatRoundedRect formControlsControlPartBorderRect(const RenderBox& box, FloatRect zoomedRect, float deviceScaleFactor)
{
    return BorderShape::shapeForBorderRect(box.usedStyle(), LayoutRect(zoomedRect)).deprecatedPixelSnappedRoundedRect(deviceScaleFactor);
}

} // namespace WebCore
