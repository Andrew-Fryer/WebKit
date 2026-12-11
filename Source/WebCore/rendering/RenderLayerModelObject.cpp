/*
 * Copyright (C) 1999 Lars Knoll (knoll@kde.org)
 *           (C) 1999 Antti Koivisto (koivisto@kde.org)
 *           (C) 2005 Allan Sandfeld Jensen (kde@carewolf.com)
 *           (C) 2005, 2006 Samuel Weinig (sam.weinig@gmail.com)
 * Copyright (C) 2005-2025 Apple Inc. All rights reserved.
 * Copyright (C) 2010-2015 Google Inc. All rights reserved.
 * Copyright (C) 2023, 2024 Igalia S.L.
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
#include "RenderLayerModelObject.h"

#include "BlendingKeyframes.h"
#include "ContainerNodeInlines.h"
#include "InspectorInstrumentation.h"
#include "LocalFrameView.h"
#include "MotionPath.h"
#include "ReferencedSVGResources.h"
#include "RenderElementInlines.h"
#include "RenderElementStyleInlines.h"
#include "RenderLayer.h"
#include "RenderLayerBacking.h"
#include "RenderObjectInlines.h"
#include "RenderSVGBlock.h"
#include "RenderSVGModelObject.h"
#include "RenderSVGResourceClipper.h"
#include "RenderSVGResourceFilter.h"
#include "RenderSVGResourceMarker.h"
#include "RenderSVGResourceMasker.h"
#include "RenderSVGShape.h"
#include "RenderSVGText.h"
#include "RenderView.h"
#include "SVGClipPathElement.h"
#include "SVGFilterElement.h"
#include "SVGGraphicsElement.h"
#include "SVGMarkerElement.h"
#include "SVGMaskElement.h"
#include "SVGPaintServerCacheInlines.h"
#include "SVGURIReference.h"
#include "Settings.h"
#include "StyleComputedStyle+GettersInlines.h"
#include "StyleTransformResolver.h"
#include "TransformOperationData.h"
#include "TransformState.h"
#include <wtf/SetForScope.h>
#include <wtf/TZoneMallocInlines.h>

#if ENABLE(SPATIAL_PORTAL)
#include "SpatialPortalController.h"
#endif

namespace WebCore {

WTF_MAKE_TZONE_ALLOCATED_IMPL(RenderLayerModelObject);
WTF_MAKE_TZONE_ALLOCATED_IMPL(SVGPaintServerCache);

RenderLayerModelObject::StyleChange RenderLayerModelObject::s_styleChange;

RenderLayerModelObject::RenderLayerModelObject(Type type, Element& element, UniqueRef<Style::ComputedStyle>&& style, OptionSet<TypeFlag> baseTypeFlags, TypeSpecificFlags typeSpecificFlags)
    : RenderElement(type, element, WTF::move(style), baseTypeFlags | TypeFlag::IsLayerModelObject, typeSpecificFlags)
{
    ASSERT(isRenderLayerModelObject());
}

RenderLayerModelObject::RenderLayerModelObject(Type type, Document& document, UniqueRef<Style::ComputedStyle>&& style, OptionSet<TypeFlag> baseTypeFlags, TypeSpecificFlags typeSpecificFlags)
    : RenderElement(type, document, WTF::move(style), baseTypeFlags | TypeFlag::IsLayerModelObject, typeSpecificFlags)
{
    ASSERT(isRenderLayerModelObject());
}

void RenderLayerModelObject::willBeDestroyed()
{
    if (isPositioned()) {
        if (style().hasViewportConstrainedPosition())
            protect(view().frameView())->removeViewportConstrainedObject(*this);
    }

    destroyLayer();

    RenderElement::willBeDestroyed();
}

void RenderLayerModelObject::removeOnlyThisLayerWithRepaint()
{
    if (!isSVGLayerAwareRenderer()) {
        setHasTransformRelatedProperty(false);
        setHasSVGTransform(false);
    }
    setHasReflection(false);

    ASSERT(m_layer && m_layer->parent());
    // Repaint the about-to-be-destroyed self-painting layer when a repaint is pending.
    if (m_layer->isSelfPaintingLayer() && m_layer->repaintStatus() == RepaintStatus::NeedsFullRepaint && m_layer->cachedClippedOverflowRect())
        repaintUsingContainer(containerForRepaint().renderer.get(), *m_layer->cachedClippedOverflowRect());
    m_layer->removeOnlyThisLayer();
}

bool RenderLayerModelObject::hasSVGGroupingWillChangeProperty() const
{
    auto& willChange = style().willChange();
    return willChange.containsProperty(CSSPropertyID::Opacity)
        || willChange.containsProperty(CSSPropertyID::Filter)
        || willChange.containsProperty(CSSPropertyID::BackdropFilter)
        || willChange.containsProperty(CSSPropertyID::WebkitBackdropFilter)
        || willChange.containsProperty(CSSPropertyID::MixBlendMode);
}

const Style::ComputedStyle& RenderLayerModelObject::operator[](RenderLayerModelObjectOldStyleTag) const
{
    RELEASE_ASSERT(hasOldStyle());
    return *s_styleChange.oldStyle;
}

void RenderLayerModelObject::styleWillChange(Style::Difference diff, const Style::ComputedStyle& newStyle)
{
    auto* oldStyle = hasInitializedStyle() ? &style() : nullptr;
    styleWillChangeForSwift(diff, oldStyle && oldStyle->clip() != newStyle.clip());
    RenderElement::styleWillChange(diff, newStyle);
}

void RenderLayerModelObject::styleDidChange(Style::Difference diff, const Style::ComputedStyle* oldStyle)
{
    SetForScope styleChangeScope(s_styleChange, StyleChange { this, oldStyle });
    // Read before updateFromStyle() and RenderLayer::styleChanged() refresh the transform.
    bool svgTransformChanged = oldStyle && (isRenderSVGContainer() || isRenderSVGRoot()) && (oldStyle->transform() != style().transform() || oldStyle->translate() != style().translate() || oldStyle->scale() != style().scale() || oldStyle->rotate() != style().rotate());
    auto previousSVGTransform = svgTransformChanged && document().settings().layerBasedSVGEngineEnabled() ? std::optional<AffineTransform>(nominalTransform()) : std::nullopt;
    updateFromStyle();
    RenderElement::styleDidChange(diff, oldStyle);
    bool gainedOrLostLayer = styleDidChangeForSwift(diff, previousSVGTransform, !oldStyle || oldStyle->fill() != style().fill() || oldStyle->stroke() != style().stroke());
    if (gainedOrLostLayer)
        InspectorInstrumentation::didAddOrRemoveScrollbars(*this);
#if ENABLE(SPATIAL_PORTAL)
    if (oldStyle && (oldStyle->positionAnchor() != style().positionAnchor() || oldStyle->positionContext() != style().positionContext())) {
        RefPtr parentElement = element() ? element()->parentElement() : nullptr;
        if (CheckedPtr controller = parentElement ? parentElement->spatialPortalController() : nullptr)
            controller->scheduleAnchorUpdate();
    }
#endif
}

bool RenderLayerModelObject::pointInSVGClippingArea(const FloatPoint& point) const
{
    auto clipPathReferenceBox = [&](CSSBoxType boxType) -> FloatRect {
        FloatRect referenceBox;
        switch (boxType) {
        case CSSBoxType::BorderBox:
        case CSSBoxType::HalfBorderBox:
        case CSSBoxType::MarginBox:
        case CSSBoxType::StrokeBox:
        case CSSBoxType::BoxMissing:
            // FIXME: strokeBoundingBox() takes dasharray into account but shouldn't.
            referenceBox = strokeBoundingBox();
            break;
        case CSSBoxType::ViewBox:
            if (element()) {
                // FIXME: [LBSE] This should not need to use SVGLengthContext, RenderSVGRoot holds that information.
                auto viewportSize = SVGLengthContext(protect(downcast<SVGElement>(element())).get()).viewportSize();
                if (viewportSize)
                    referenceBox.setSize(*viewportSize);
                break;
            }
            [[fallthrough]];
        case CSSBoxType::ContentBox:
        case CSSBoxType::FillBox:
        case CSSBoxType::PaddingBox:
            referenceBox = objectBoundingBox();
            break;
        }
        return referenceBox;
    };

    return WTF::switchOn(style().clipPath(),
        [&](const Style::BasicShapePath& clipPath) {
            auto referenceBox = clipPathReferenceBox(clipPath.referenceBox());
            if (!referenceBox.contains(point))
                return false;
            return Style::path(clipPath.shape(), referenceBox, style().usedZoomForLength()).contains(point, Style::windRule(clipPath.shape()));
        },
        [&](const Style::BoxPath& clipPath) {
            auto referenceBox = clipPathReferenceBox(clipPath.referenceBox());
            if (!referenceBox.contains(point))
                return false;
            return FloatRoundedRect { referenceBox }.path().contains(point);
        },
        [&](const auto&) {
            if (CheckedPtr referencedClipperRenderer = svgClipperResourceFromStyle())
                return referencedClipperRenderer->hitTestClipContent(objectBoundingBox(), point);
            return true;
        }
    );
}

void RenderLayerModelObject::repaintAfterSVGTransformChangeForSwift()
{
    auto repaintContainer = containerForRepaint().renderer;
    auto oldRects = rectsForRepaintingAfterLayout(repaintContainer.get(), RepaintOutlineBounds::Yes);
    updateCachedNominalTransform();
    auto newRects = rectsForRepaintingAfterLayout(repaintContainer.get(), RepaintOutlineBounds::Yes);
    repaintAfterLayoutIfNeeded(SingleThreadWeakPtr<const RenderLayerModelObject> { repaintContainer.get() }, RequiresFullRepaint::No, oldRects, newRects);
}

bool RenderLayerModelObject::applyCachedClipAndScrollPosition(RepaintRects&, const RenderLayerModelObject*, const VisibleRectContext&) const
{
    return false;
}

bool RenderLayerModelObject::startAnimation(double timeOffset, const GraphicsLayerAnimation& animation, const BlendingKeyframes& keyframes, const IntOutsets& filterAnimationOutsets)
{
    if (!layer() || !layer()->backing())
        return false;
    return layer()->backing()->startAnimation(timeOffset, animation, keyframes, filterAnimationOutsets);
}

void RenderLayerModelObject::animationPaused(double timeOffset, const BlendingKeyframes& keyframes)
{
    if (!layer() || !layer()->backing())
        return;
    layer()->backing()->animationPaused(timeOffset, keyframes.acceleratedAnimationName());
}

void RenderLayerModelObject::animationFinished(const BlendingKeyframes& keyframes)
{
    if (!layer() || !layer()->backing())
        return;
    layer()->backing()->animationFinished(keyframes.acceleratedAnimationName());
}

TransformationMatrix* RenderLayerModelObject::layerTransform() const
{
    if (hasLayer())
        return layer()->transform();
    return nullptr;
}

void RenderLayerModelObject::updateLayerTransform()
{
    if (auto* box = dynamicDowncast<RenderBox>(this); box && !box->isOutOfFlowPositioned() && MotionPath::needsUpdateAfterContainingBlockLayout(style().offsetPath())) {
        if (auto* containingBlock = this->containingBlock()) {
            view().frameView().layoutContext().setBoxNeedsTransformUpdateAfterContainerLayout(*box, *containingBlock);
            return;
        }
    }
    // Transform-origin depends on box size, so we need to update the layer transform after layout.
    if (hasLayer())
        layer()->updateTransform();
}

auto RenderLayerModelObject::computeVisibleRectsInSVGContainer(const RepaintRects& rects, const RenderLayerModelObject* container, const VisibleRectContext& context, VisibleRectState state) const -> std::optional<RepaintRects>
{
    ASSERT(is<RenderSVGModelObject>(this) || is<RenderSVGBlock>(this));
    ASSERT(!style().hasInFlowPosition());

    if (container == this)
        return rects;

    bool containerIsSkipped;
    CheckedPtr localContainer = this->container(container, containerIsSkipped);
    if (!localContainer)
        return rects;

    ASSERT_UNUSED(containerIsSkipped, !containerIsSkipped);

    auto adjustedRects = adjustSVGVisibleRects(rects);

    if (localContainer->hasNonVisibleOverflow()) {
        bool isEmpty = !downcast<RenderLayerModelObject>(*localContainer).applyCachedClipAndScrollPosition(adjustedRects, container, context);
        if (isEmpty) {
            if (context.options.contains(VisibleRectContext::Option::UseEdgeInclusiveIntersection))
                return std::nullopt;
            return adjustedRects;
        }
    }

    return localContainer->computeVisibleRectsInContainer(adjustedRects, container, context, state);
}

void RenderLayerModelObject::mapLocalToSVGContainer(const RenderLayerModelObject* ancestorContainer, TransformState& transformState, OptionSet<MapCoordinatesMode> mode, bool* wasFixed) const
{
    ASSERT(is<RenderSVGModelObject>(this) || is<RenderSVGBlock>(this));
    ASSERT(style().position() == PositionType::Static);

    if (ancestorContainer == this)
        return;

    ASSERT(ancestorContainer || !view().frameView().layoutContext().isPaintOffsetCacheEnabled());

    bool ancestorSkipped;
    CheckedPtr container = this->container(ancestorContainer, ancestorSkipped);
    if (!container)
        return;

    ASSERT_UNUSED(ancestorSkipped, !ancestorSkipped);

    // If this box has a transform, it acts as a fixed position container for fixed descendants,
    // and may itself also be fixed position. So propagate 'fixed' up only if this box is fixed position.
    if (isTransformed())
        mode.remove(MapCoordinatesMode::IsFixed);

    if (wasFixed)
        *wasFixed = mode.contains(MapCoordinatesMode::IsFixed);

    auto containerOffset = offsetFromContainer(*container, LayoutPoint(transformState.mappedPoint()));

    pushOntoTransformState(transformState, mode, nullptr, container.get(), containerOffset, false);

    mode.remove(MapCoordinatesMode::ApplyContainerFlip);

    container->mapLocalToContainer(ancestorContainer, transformState, mode, wasFixed);
}

void RenderLayerModelObject::applySVGTransform(TransformationMatrix& transform, const SVGGraphicsElement& graphicsElement, const Style::ComputedStyle& style, const FloatRect& boundingBox, const std::optional<AffineTransform>& preApplyTransform, const std::optional<AffineTransform>& postApplyTransform, OptionSet<Style::TransformResolverOption> options) const
{
    // SMIL <animateMotion> sets the supplemental transform.
    // FIXME: Switch from "const AffineTransform*" to "std::optional<AffineTransform>" for supplementalTransform().
    applySVGTransform(transform, graphicsElement.concatenatedTransform(), graphicsElement.supplementalTransform(), style, boundingBox, preApplyTransform, postApplyTransform, options);
}

void RenderLayerModelObject::applySVGTransform(TransformationMatrix& transform, const AffineTransform& svgTransform, const AffineTransform* motionTransform, const Style::ComputedStyle& style, const FloatRect& boundingBox, const std::optional<AffineTransform>& preApplyTransform, const std::optional<AffineTransform>& postApplyTransform, OptionSet<Style::TransformResolverOption> options) const
{
    TransformationMatrix cssTransform;
    bool hasCSSTransform = style.affectsTransform();
    if (hasCSSTransform)
        Style::TransformResolver { cssTransform, style }.applyCSSTransform(TransformOperationData(boundingBox, this), options);
    auto originTranslate = (!hasCSSTransform && !preApplyTransform && !postApplyTransform && !motionTransform ? cachedTransformOriginForReferenceBox(style, boundingBox) : std::nullopt).value_or(RenderLayer::computeTransformOrigin(style, boundingBox));
    transform = applySVGTransformForSwift(transform, cssTransform, hasCSSTransform, hasCSSTransform && Style::TransformResolver::affectedByTransformOrigin(style), originTranslate, svgTransform, motionTransform ? std::optional<AffineTransform>(*motionTransform) : std::nullopt, preApplyTransform, postApplyTransform, options);
}

void RenderLayerModelObject::updateHasSVGTransformFlags()
{
    ASSERT(document().settings().layerBasedSVGEngineEnabled());

    bool wasTransformed = isTransformed();
    bool hasSVGTransform = needsHasSVGTransformFlags();
    setHasTransformRelatedProperty(hasSVGTransform || style().hasTransformRelatedProperty());
    setHasSVGTransform(hasSVGTransform);
    didUpdateSVGTransformFlagsForSwift(wasTransformed);
}

RenderSVGResourceClipper* RenderLayerModelObject::svgClipperResourceFromStyle() const
{
    if (!document().settings().layerBasedSVGEngineEnabled())
        return nullptr;

    return WTF::switchOn(style().clipPath(),
        [&](const Style::ReferencePath& clipPath) -> RenderSVGResourceClipper* {
            if (RefPtr referencedClipPathElement = ReferencedSVGResources::referencedClipPathElement(protect(treeScopeForSVGReferences()), clipPath)) {
                if (auto* referencedClipperRenderer = dynamicDowncast<RenderSVGResourceClipper>(referencedClipPathElement->renderer()))
                    return referencedClipperRenderer;
            }

            if (RefPtr svgElement = dynamicDowncast<SVGElement>(this->element()))
                protect(document())->addPendingSVGResource(clipPath.fragment(), *svgElement);

            return nullptr;

        },
        [&](const auto&) -> RenderSVGResourceClipper* {
            return nullptr;
        }
    );
}

RenderSVGResourceFilter* RenderLayerModelObject::svgFilterResourceFromStyle() const
{
    if (!document().settings().layerBasedSVGEngineEnabled())
        return nullptr;

    if (style().filter().size() != 1)
        return nullptr;

    return WTF::switchOn(style().filter().first(),
        [&](const Style::FilterReference& filterReference) -> RenderSVGResourceFilter* {
            if (RefPtr referencedFilterElement = ReferencedSVGResources::referencedFilterElement(protect(treeScopeForSVGReferences()), filterReference)) {
                if (auto* referencedFilterRenderer = dynamicDowncast<RenderSVGResourceFilter>(referencedFilterElement->renderer()))
                    return referencedFilterRenderer;
            }

            if (RefPtr svgElement = dynamicDowncast<SVGElement>(this->element()))
                protect(document())->addPendingSVGResource(filterReference.cachedFragment, *svgElement);

            return nullptr;
        },
        []<CSSValueID C, typename T>(const FunctionNotation<C, T>&) -> RenderSVGResourceFilter* {
            return nullptr;
        }
    );
}

RenderSVGResourceMasker* RenderLayerModelObject::svgMaskerResourceFromStyle() const
{
    if (!document().settings().layerBasedSVGEngineEnabled())
        return nullptr;

    RefPtr maskImage = style().maskLayers().usedFirst().image().tryStyleImage();
    if (!maskImage)
        return nullptr;

    auto resourceID = SVGURIReference::fragmentIdentifierFromIRIString(maskImage->url(), protect(document()));

    if (RefPtr referencedMaskElement = ReferencedSVGResources::referencedMaskElement(protect(treeScopeForSVGReferences()), *maskImage)) {
        if (auto* referencedMaskerRenderer = dynamicDowncast<RenderSVGResourceMasker>(referencedMaskElement->renderer()))
            return referencedMaskerRenderer;
    }

    if (RefPtr element = this->element())
        protect(document())->addPendingSVGResource(resourceID, downcast<SVGElement>(*element));

    return nullptr;
}

RenderSVGResourceMarker* RenderLayerModelObject::svgMarkerStartResourceFromStyle() const
{
    return svgMarkerResourceFromStyle(style().markerStart());
}

RenderSVGResourceMarker* RenderLayerModelObject::svgMarkerMidResourceFromStyle() const
{
    return svgMarkerResourceFromStyle(style().markerMid());
}

RenderSVGResourceMarker* RenderLayerModelObject::svgMarkerEndResourceFromStyle() const
{
    return svgMarkerResourceFromStyle(style().markerEnd());
}

RenderSVGResourceMarker* RenderLayerModelObject::svgMarkerResourceFromStyle(const Style::SVGMarkerResource& markerResource) const
{
    if (!document().settings().layerBasedSVGEngineEnabled())
        return nullptr;

    auto markerResourceURL = markerResource.tryURL();
    if (!markerResourceURL)
        return nullptr;

    if (RefPtr referencedMarkerElement = ReferencedSVGResources::referencedMarkerElement(protect(treeScopeForSVGReferences()), *markerResourceURL)) {
        if (auto* referencedMarkerRenderer = dynamicDowncast<RenderSVGResourceMarker>(referencedMarkerElement->renderer()))
            return referencedMarkerRenderer;
    }

    if (RefPtr element = dynamicDowncast<SVGElement>(this->element())) {
        Ref document = this->document();
        auto resourceID = SVGURIReference::fragmentIdentifierFromIRIString(markerResourceURL->resolved.string(), document);
        document->addPendingSVGResource(resourceID, *element);
    }

    return nullptr;
}

RenderSVGResourcePaintServer* RenderLayerModelObject::svgPaintServerResourceFromStyle(const Style::SVGPaint& paint, const Style::ComputedStyle& style, SVGPaintType paintType) const
{
    if (!document().settings().layerBasedSVGEngineEnabled())
        return nullptr;

    // Only the renderer's own style is cached. A foreign style from the text selection or
    // decoration painters resolves fresh.
    CheckedPtr cache = &style == &this->style() ? svgPaintServerCache() : nullptr;
    if (cache) {
        if (auto* cached = cache->paintServer(paintType))
            return cached;
    }

    auto paintURL = paint.tryAnyURL();
    if (!paintURL)
        return nullptr;

    // A paint server in an external document yields an empty fragment identifier here, since the
    // URL does not match this document's. Such a reference registers no CSSSVGResourceElementClient,
    // and that client is what drops the cache when the referenced element changes, so it has to
    // resolve fresh every time.
    auto resourceID = SVGURIReference::fragmentIdentifierFromIRIString(*paintURL, protect(document()));
    if (resourceID.isEmpty())
        cache = nullptr;

    if (RefPtr referencedElement = ReferencedSVGResources::referencedPaintServerElement(protect(treeScopeForSVGReferences()), *paintURL)) {
        if (auto* referencedPaintServerRenderer = dynamicDowncast<RenderSVGResourcePaintServer>(referencedElement->renderer())) {
            if (cache)
                cache->setPaintServer(paintType, *referencedPaintServerRenderer);
            return referencedPaintServerRenderer;
        }
    }

    if (!resourceID.isEmpty()) {
        if (RefPtr element = dynamicDowncast<SVGElement>(this->element()))
            protect(treeScopeForSVGReferences())->addPendingSVGResource(resourceID, *element);
    }

    return nullptr;
}

RenderSVGResourcePaintServer* RenderLayerModelObject::svgFillPaintServerResourceFromStyle(const Style::ComputedStyle& style) const
{
    return svgPaintServerResourceFromStyle(style.fill(), style, SVGPaintType::Fill);
}

RenderSVGResourcePaintServer* RenderLayerModelObject::svgStrokePaintServerResourceFromStyle(const Style::ComputedStyle& style) const
{
    return svgPaintServerResourceFromStyle(style.stroke(), style, SVGPaintType::Stroke);
}

void RenderLayerModelObject::invalidateSVGPaintServerCache() const
{
    if (CheckedPtr cache = svgPaintServerCache())
        cache->clear();
}

LegacyRenderSVGResourceClipper* RenderLayerModelObject::legacySVGClipperResourceFromStyle() const
{
    return WTF::switchOn(style().clipPath(),
        [&](const Style::ReferencePath& clipPath) -> LegacyRenderSVGResourceClipper* {
            return ReferencedSVGResources::referencedClipperRenderer(protect(treeScopeForSVGReferences()), clipPath);
        },
        [&](const auto&) -> LegacyRenderSVGResourceClipper* {
            return nullptr;
        }
    );
}

bool RenderLayerModelObject::transformReferenceBoxIsSVGViewport() const
{
    return transformBoxToCSSBoxType(style().transformBox()) == CSSBoxType::ViewBox;
}

void RenderLayerModelObject::paintSVGClippingMask(PaintInfo& paintInfo, const FloatRect& objectBoundingBox) const
{
    ASSERT(paintInfo.phase == PaintPhase::ClippingMask);
    auto& context = paintInfo.context();
    // No visibility check: visible descendants of hidden containers must still be clipped.
    if (!paintInfo.shouldPaintWithinRoot(*this) || context.paintingDisabled())
        return;

    ASSERT(document().settings().layerBasedSVGEngineEnabled());
    if (CheckedPtr referencedClipperRenderer = svgClipperResourceFromStyle())
        referencedClipperRenderer->applyMaskClipping(paintInfo, *this, objectBoundingBox);
}

void RenderLayerModelObject::paintSVGMask(PaintInfo& paintInfo, const LayoutPoint& adjustedPaintOffset) const
{
    ASSERT(paintInfo.phase == PaintPhase::Mask);
    auto& context = paintInfo.context();
    if (!paintInfo.shouldPaintWithinRoot(*this) || context.paintingDisabled())
        return;

    ASSERT(isSVGLayerAwareRenderer());
    if (CheckedPtr referencedMaskerRenderer = svgMaskerResourceFromStyle())
        referencedMaskerRenderer->applyMask(paintInfo, *this, adjustedPaintOffset);
}

#if ASSERT_ENABLED
bool RenderLayerModelObject::layerAccessPreventedSlow() const
{
    return view().frameView().layerAccessPrevented();
}
#endif

} // namespace WebCore
