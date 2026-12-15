/*
 * Copyright (C) 2026 Apple Inc. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS''
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
 * THE POSSIBILITY OF SUCH DAMAGE.
 */

// The headers the RenderLayer subsystem's Swift (WebCore_RENDER_LAYER_SWIFT_SOURCES) imports, for the ports whose
// WebCore_Private module (CMakeLists.txt) names its headers one by one: there `internal import WebCore_Private` sees
// only its non-explicit submodules, of which this header is one. The Apple ports' WebCore_Private is an umbrella over
// every private header. The list is what RenderLayer's, RenderLayerCompositor's, RenderLayerBacking's,
// RenderLayerScrollableArea's and RenderLayerModelObject's C++ included before the Swift replaced most of it.

#pragma once

#include <wtf/Platform.h>

#if __has_include("RenderBoxFragmentInfo.h")

// FIXME: Drop this once the importer no longer instantiates std::unique_ptr destructors for unused fields:
// with libstdc++ it instantiates RenderFragmentContainer's map destructor, which needs RenderBoxFragmentInfo's definition.
#include "RenderBoxFragmentInfo.h"

#include "RenderLayer.h"
#include "AccessibilityRegionContext.h"
#include "BitmapImage.h"
#include "BorderShape.h"
#include "BoxLayoutShape.h"
#include "CSSFilterRenderer.h"
#include "CSSPositionTryRule.h"
#include "CSSPropertyNames.h"
#include "CSSRule.h"
#include "CSSViewTransitionRule.h"
#include "Chrome.h"
#include "ContainerNodeInlines.h"
#include "DebugPageOverlays.h"
#include "DisplayListRecorderImpl.h"
#include "Document.h"
#include "DocumentMarkerController.h"
#include "Editor.h"
#include "Element.h"
#include "ElementInlines.h"
#include "EventHandler.h"
#include "FEColorMatrix.h"
#include "FEMerge.h"
#include "FloatConversion.h"
#include "FloatPoint3D.h"
#include "FloatRect.h"
#include "FloatRoundedRect.h"
#include "FocusController.h"
#include "FrameInlines.h"
#include "FrameLoader.h"
#include "FrameSelection.h"
#include "FrameTree.h"
#include "Gradient.h"
#include "GraphicsContext.h"
#include "GraphicsLayer.h"
#include "HTMLCanvasElement.h"
#include "HTMLFormControlElement.h"
#include "HTMLFrameElement.h"
#include "HTMLFrameOwnerElement.h"
#include "HTMLIFrameElement.h"
#include "HTMLNames.h"
#include "HitTestRequest.h"
#include "HitTestResult.h"
#include "ImageDocument.h"
#include "InspectorInstrumentation.h"
#include "LayoutIntegrationLineLayout.h"
#include "LegacyRenderSVGForeignObject.h"
#include "LegacyRenderSVGImage.h"
#include "LegacyRenderSVGResourceClipper.h"
#include "LegacyRenderSVGRoot.h"
#include "LineClampUpdater.h"
#include "LocalFrame.h"
#include "LocalFrameLoaderClient.h"
#include "LocalFrameView.h"
#include "Logging.h"
#include "OverlapTestRequestClient.h"
#include "Page.h"
#include "PaintClipPathScope.h"
#include "PlatformMouseEvent.h"
#include "PositionedLayoutConstraints.h"
#include "ReferencedSVGResources.h"
#include "RenderAncestorIterator.h"
#include "RenderBoxInlines.h"
#include "RenderCoreSwiftViews.h"
#include "RenderDescendantIterator.h"
#include "RenderElementInlines.h"
#include "RenderElementStyleInlines.h"
#include "RenderFlexibleBox.h"
#include "RenderFragmentContainer.h"
#include "RenderFragmentedFlow.h"
#include "RenderHTMLCanvas.h"
#include "RenderImage.h"
#include "RenderIterator.h"
#include "RenderLayerBacking.h"
#include "RenderLayerCompositor.h"
#include "RenderLayerInlines.h"
#include "RenderLayerModelObjectInlines.h"
#include "RenderLayerSVGAdditionsInlines.h"
#include "RenderLayerScrollableArea.h"
#include "RenderMarquee.h"
#include "RenderMultiColumnFlow.h"
#include "RenderObjectInlines.h"
#include "RenderReplica.h"
#include "RenderSVGForeignObject.h"
#include "RenderSVGHiddenContainer.h"
#include "RenderSVGInline.h"
#include "RenderSVGModelObject.h"
#include "RenderSVGResourceClipper.h"
#include "RenderSVGResourceContainer.h"
#include "RenderSVGRoot.h"
#include "RenderSVGText.h"
#include "RenderSVGViewportContainer.h"
#include "RenderScrollbar.h"
#include "RenderScrollbarPart.h"
#include "RenderTableCell.h"
#include "RenderTableRow.h"
#include "RenderText.h"
#include "RenderTextControlSingleLine.h"
#include "RenderTheme.h"
#include "RenderTreeAsText.h"
#include "RenderTreeMutationDisallowedScope.h"
#include "RenderView.h"
#include "SVGClipPathElement.h"
#include "SVGFilterElement.h"
#include "SVGNames.h"
#include "ScrollAnimator.h"
#include "ScrollSnapOffsetsInfo.h"
#include "Scrollbar.h"
#include "ScrollbarTheme.h"
#include "ScrollbarUpdateScope.h"
#include "ScrollingCoordinator.h"
#include "Settings.h"
#include "ShadowRoot.h"
#include "SourceGraphic.h"
#include "SpatialPortalController.h"
#include "StyleAdjuster.h"
#include "StyleAttributeMutationScope.h"
#include "StyleComputedStyle+SettersInlines.h"
#include "StylePrimitiveNumericTypes+Evaluation.h"
#include "StylePrimitiveNumericTypes+EvaluationMinimum.h"
#include "StyleProperties.h"
#include "StyleResolver.h"
#include "StyleScaleTransformFunction.h"
#include "StyleSheetContents.h"
#include "StyleTransformResolver.h"
#include "StyleTranslateTransformFunction.h"
#include "Styleable.h"
#include "TransformOperationData.h"
#include "TransformationMatrix.h"
#include "ViewTransition.h"
#include "WheelEventTestMonitor.h"
#include "AsyncScrollingCoordinator.h"
#include "BorderData.h"
#include "CanvasRenderingContext.h"
#include "ChromeClient.h"
#include "DocumentFullscreen.h"
#include "FixedContainerEdges.h"
#include "GraphicsLayerFactory.h"
#include "HTMLAnchorElement.h"
#include "HTMLModelElement.h"
#include "KeyframeEffectStack.h"
#include "LayerAncestorClippingStack.h"
#include "NodeList.h"
#include "PageOverlayController.h"
#include "PathOperation.h"
#include "RemoteFrame.h"
#include "RenderEmbeddedObject.h"
#include "RenderGeometryMap.h"
#include "RenderIFrame.h"
#include "RenderVideo.h"
#include "RenderViewTransitionCapture.h"
#include "RenderWidgetInlines.h"
#include "RotateTransformOperation.h"
#include "SVGGraphicsElement.h"
#include "ScaleTransformOperation.h"
#include "ScrollingConstraints.h"
#include "StyleComputedStyle+GettersInlines.h"
#include "StyleOffsetRotate.h"
#include "TiledBacking.h"
#include "TransformState.h"
#include "TranslateTransformOperation.h"
#if PLATFORM(IOS_FAMILY)
#include "LegacyTileCache.h"
#endif
#if PLATFORM(MAC)
#include "LocalDefaultSystemAppearance.h"
#endif
#if ENABLE(MODEL_ELEMENT)
#include "RenderModel.h"
#endif
#include "BackgroundPainter.h"
#include "BlendingKeyframes.h"
#include "CachedImage.h"
#include "CanvasRenderingContext2DBase.h"
#include "ColorBlending.h"
#include "CornerRadii.h"
#include "DebugOverlayRegions.h"
#include "DocumentPage.h"
#include "EventRegion.h"
#include "FontCascade.h"
#include "FontSelector.h"
#include "GraphicsLayerFilterAnimationValue.h"
#include "GraphicsLayerFloatAnimationValue.h"
#include "GraphicsLayerKeyframeValueList.h"
#include "GraphicsLayerTransformAnimationValue.h"
#include "HTMLBodyElement.h"
#include "HTMLPlugInElement.h"
#include "HTMLVideoElement.h"
#include "ImageObserver.h"
#include "Model.h"
#include "PaintInfo.h"
#include "PerformanceLoggingClient.h"
#include "PluginViewBase.h"
#include "ProgressTracker.h"
#include "RemoteFrameClient.h"
#include "RenderMedia.h"
#if ENABLE(THREADED_ANIMATIONS)
#include "AcceleratedEffect.h"
#include "AcceleratedEffectStack.h"
#include "AcceleratedEffectValues.h"
#include "KeyframeEffect.h"
#endif
#if ENABLE(MODEL_CONTEXT)
#include "ModelContext.h"
#endif
#if USE(SYSTEM_PREVIEW) && ENABLE(MODEL_PROCESS) && ENABLE(INTERACTION_REGIONS_IN_EVENT_REGION)
#include "ARKitBadgeSystemImage.h"
#endif
#include "AnchorPositionEvaluator.h"
#include "DocumentInlines.h"
#include "DocumentView.h"
#include "ElementInlinesLight.h"
#include "HTMLHtmlElement.h"
#include "LayoutScope.h"
#include "RenderBoxModelObjectInlines.h"
#include "ScrollAnchoringController.h"
#include "ScrollbarsController.h"
#include "RenderLayerModelObject.h"
#include "MotionPath.h"
#include "RenderChildIterator.h"
#include "RenderMultiColumnSet.h"
#include "RenderSVGBlock.h"
#include "RenderSVGContainer.h"
#include "RenderSVGResourceFilter.h"
#include "RenderSVGResourceLinearGradient.h"
#include "RenderSVGResourceMarker.h"
#include "RenderSVGResourceMasker.h"
#include "RenderSVGResourceRadialGradient.h"
#include "RenderSVGShape.h"
#include "SVGMarkerElement.h"
#include "SVGMaskElement.h"
#include "SVGPaintServerCacheInlines.h"
#include "SVGRenderSupport.h"
#include "SVGSVGElement.h"
#include "SVGTextElement.h"
#include "SVGURIReference.h"
#include <wtf/CheckedArithmetic.h>
#include <wtf/MathExtras.h>
#include <wtf/text/TextStream.h>
#include <wtf/text/WTFString.h>

namespace WebCore {

inline void updateGraphicsLayerEventRegion(RenderLayerBacking* backing, GraphicsLayer& graphicsLayer, const FloatRoundedRect& bounds, RenderObject* renderer, unsigned uniteCount = 0, IntRect paintDirtyRect = { }, IntSize translationOffset = { }, [[maybe_unused]] bool shouldBuildEditableRegion = false, [[maybe_unused]] bool includeBadgeInteractionRegions = false, bool useDefaultStyle = false)
{
    if (!renderer) {
#if ENABLE(INTERACTION_REGIONS_IN_EVENT_REGION)
        if (!graphicsLayer.eventRegion().interactionRegions().isEmpty()) {
            EventRegion eventRegion = graphicsLayer.eventRegion();
            eventRegion.clearInteractionRegions();
            graphicsLayer.setEventRegion(WTF::move(eventRegion));
        }
#endif
        return;
    }
    EventRegion eventRegion;
    auto context = eventRegion.makeContext();
    const auto& style = useDefaultStyle ? Style::ComputedStyle::defaultStyleSingleton() : renderer->style();
#if ENABLE(EDITABLE_REGION)
    if (backing && shouldBuildEditableRegion)
        eventRegion.ensureEditableRegion();
#endif
#if ENABLE(INTERACTION_REGIONS_IN_EVENT_REGION)
    if (auto capacity = backing ? graphicsLayer.eventRegion().interactionRegions().size() : 0)
        context->reserveCapacityForInteractionRegions(capacity);
#endif
    for (unsigned i = 0; i < uniteCount; ++i)
        context->unite(bounds, *renderer, style);
    if (backing)
        backing->paintIntoNullGraphicsContext(graphicsLayer, paintDirtyRect, context.ptr());
#if ENABLE(INTERACTION_REGIONS_IN_EVENT_REGION)
    if (includeBadgeInteractionRegions)
        context->uniteInteractionRegions(*renderer, bounds.rect(), { }, std::nullopt);
    context->copyInteractionRegionsToEventRegion(renderer->document().settings().interactionRegionMinimumCornerRadius());
#endif
    if (!translationOffset.isZero())
        eventRegion.translate(translationOffset);
    graphicsLayer.setEventRegion(WTF::move(eventRegion));
}

inline Path computeClipPathForSwift(const RenderLayerModelObject& renderer, LayoutSize offsetFromRoot, LayoutRect rootRelativeBoundsForNonBoxes, WindRule& windRule)
{
    auto [path, computedWindRule] = Paint::ClipPathScope::computeClipPath(renderer, offsetFromRoot, rootRelativeBoundsForNonBoxes);
    windRule = computedWindRule;
    return WTF::move(path);
}

inline BorderShape borderShapeForRendererRect(const RenderElement& renderer, LayoutRect borderRect)
{
    return BorderShape::shapeForBorderRect(renderer.usedStyle(), borderRect);
}

inline void writeDebugAddress(WTF::TextStream& ts, const RenderLayer* layer, const RenderLayerScrollableArea* scrollableArea = nullptr, const RenderObject* object = nullptr)
{
    ts << (layer ? static_cast<const void*>(layer) : scrollableArea ? static_cast<const void*>(scrollableArea) : static_cast<const void*>(object));
}

inline void clipToInnerBorderShape(NOESCAPE LentGraphicsContext context, const BorderShape& innerClipShape, float deviceScaleFactor)
{
    innerClipShape.clipToInnerShape(*context, deviceScaleFactor);
}

inline void paintFrameViewScrollCorner(NOESCAPE LentGraphicsContext context, LocalFrameView& frameView, IntRect rect)
{
    frameView.paintScrollCorner(*context, rect);
}

inline void fillGraphicsContextRect(NOESCAPE LentGraphicsContext context, IntRect rect, const Color& color)
{
    (*context).fillRect(rect, color);
}

inline GraphicsLayer* graphicsLayerChildAt(const GraphicsLayer& layer, size_t index)
{
    return index < layer.children().size() ? layer.children()[index].ptr() : nullptr;
}

inline GraphicsLayer* graphicsLayerReplicaLayer(const GraphicsLayer& layer)
{
    return layer.replicaLayer();
}

inline GraphicsLayer* graphicsLayerMaskLayer(const GraphicsLayer& layer)
{
    return layer.maskLayer();
}

#if PLATFORM(IOS_FAMILY)
inline float lowScaleTilesMultiplierForMainFrame(Page& page)
{
    RefPtr localMainFrame = page.localMainFrame();
    RefPtr frameView = localMainFrame ? localMainFrame->view() : nullptr;
    RefPtr tileCache = frameView ? frameView->legacyTileCache() : nullptr;
    return tileCache && tileCache->tileControllerShouldUseLowScaleTiles() ? 0.125 : 1;
}
#endif

inline RenderElement* capturedNewStyleableRendererForViewTransition(RenderLayerModelObject& renderer)
{
    CheckedPtr viewTransitionCapture = dynamicDowncast<RenderViewTransitionCapture>(renderer);
    if (!viewTransitionCapture || !viewTransitionCapture->canUseExistingLayers())
        return nullptr;
    RefPtr activeViewTransition = renderer.document().activeViewTransition();
    if (!activeViewTransition)
        return nullptr;
    auto* capturedElement = activeViewTransition->namedElements().find(renderer.style().pseudoElementNameArgument());
    if (!capturedElement)
        return nullptr;
    auto newStyleable = capturedElement->newElement.styleable();
    return newStyleable ? newStyleable->renderer() : nullptr;
}

#if PLATFORM(IOS_FAMILY)
inline void chromeClientDidFlushCompositingLayers(Page& page)
{
    page.chrome().client().didFlushCompositingLayers();
}
#endif

inline bool pageHasDocumentOverlays(Page& page)
{
    return page.pageOverlayController().hasDocumentOverlays();
}

inline LocalFrame* nextLocalFrameInTree(Page& page, const LocalFrameView* renderedRootView, const LocalFrame* current)
{
    RefPtr<Frame> frame = renderedRootView
        ? (current ? current->tree().traverseNextRendered() : RefPtr<Frame> { renderedRootView->frame().tree().firstRenderedChild() })
        : RefPtr<Frame> { current ? current->tree().traverseNext() : &page.mainFrame() };
    while (frame) {
        if (auto* localFrame = dynamicDowncast<LocalFrame>(*frame))
            return localFrame;
        frame = renderedRootView ? frame->tree().traverseNextRendered() : RefPtr<Frame> { frame->tree().traverseNext() };
    }
    return nullptr;
}

inline void notifyScrollableAreaScrollbarLayerDidChange(ScrollingCoordinator& scrollingCoordinator, RenderLayerScrollableArea& scrollableArea, ScrollbarOrientation orientation)
{
    scrollingCoordinator.scrollableAreaScrollbarLayerDidChange(scrollableArea, orientation);
}

inline void updatePluginScrollingNodeAttachment(ScrollingCoordinator& scrollingCoordinator, RenderLayerModelObject& renderer, FrameIdentifier rootFrameID, ScrollingNodeID pluginHostingNodeID, bool isVisible)
{
    CheckedPtr renderEmbeddedObject = dynamicDowncast<RenderEmbeddedObject>(renderer);
    if (!renderEmbeddedObject)
        return;
    renderEmbeddedObject->willAttachScrollingNode();
    if (auto pluginScrollingNodeID = renderEmbeddedObject->scrollingNodeID()) {
        if (isVisible) {
            scrollingCoordinator.insertNode(rootFrameID, ScrollingNodeType::PluginScrolling, *pluginScrollingNodeID, pluginHostingNodeID, 0);
            renderEmbeddedObject->didAttachScrollingNode();
        } else
            scrollingCoordinator.unparentNode(*pluginScrollingNodeID);
    }
}

inline bool rendererIsCurrentlyAffectingProperty(RenderLayerModelObject& renderer, CSSPropertyID property)
{
    auto styleable = Styleable::fromRenderer(renderer);
    auto* effectsStack = styleable ? styleable->keyframeEffectStack() : nullptr;
    return effectsStack && effectsStack->isCurrentlyAffectingProperty(property);
}

inline bool styleTransformOperationsAreRepresentableIn2DForCompositor(const Style::ComputedStyle& style)
{
    return style.transform().isRepresentableIn2D()
        && style.translate().isRepresentableIn2D()
        && style.scale().isRepresentableIn2D()
        && style.rotate().isRepresentableIn2D();
}

inline bool styleIndirectTransformOrReflectionChanged(const Style::ComputedStyle& oldStyle, const Style::ComputedStyle& newStyle)
{
    return (!newStyle.transform().isNone() || !newStyle.offsetPath().isNone()) != (!oldStyle.transform().isNone() || !oldStyle.offsetPath().isNone())
        || newStyle.boxReflect().isNone() != oldStyle.boxReflect().isNone();
}

inline RenderHTMLCanvas* asRenderHTMLCanvas(RenderLayerModelObject& renderer, IntSize& sizeOut, [[maybe_unused]] bool& hasHDROut)
{
    auto* canvas = dynamicDowncast<RenderHTMLCanvas>(renderer);
    if (canvas)
        sizeOut = canvas->canvasElement().size();
    hasHDROut = false;
#if ENABLE(PIXEL_FORMAT_RGBA16F)
    if (RefPtr renderingContext = canvas ? canvas->canvasElement().renderingContext() : nullptr)
        hasHDROut = renderingContext->isHDR();
#endif
    return canvas;
}

inline void lockScrollingTreeHitTestingAndFlushRootLayer([[maybe_unused]] ScrollingCoordinator* scrollingCoordinator, GraphicsLayer& rootLayer, FloatRect visibleRect)
{
#if ENABLE(ASYNC_SCROLLING) && ENABLE(SCROLLING_THREAD)
    LayerTreeHitTestLocker layerLocker(RefPtr { scrollingCoordinator });
#endif
    rootLayer.flushCompositingState(visibleRect);
#if ENABLE(TREE_DEBUGGING)
    if (LogLayers.state == WTFLogChannelState::On) {
        LOG(Layers, "RenderLayerCompositor::flushPendingLayerChanges");
        showGraphicsLayerTree(&rootLayer);
    }
#endif
}

#if ENABLE(VIDEO)
inline RenderVideo* asRenderVideo(RenderObject& renderer)
{
    return dynamicDowncast<RenderVideo>(renderer);
}
#endif

inline bool rendererRequiresLayerForScreenCaptureProtection(const RenderObject& renderer)
{
    CheckedPtr inner = dynamicDowncast<RenderTextControlInnerBlock>(renderer);
    return inner && inner->requiresLayerForScreenCaptureProtection();
}

inline bool rendererShouldHideFromScreenCapture(const RenderObject& renderer)
{
    CheckedPtr inner = dynamicDowncast<RenderTextControlInnerBlock>(renderer);
    return inner && inner->shouldHideFromScreenCapture();
}

inline bool rendererHasCornerShapeOutsideRoundedRect(const RenderElement& renderer)
{
    return renderer.style().border().hasCornerShapeOutsideRoundedRect();
}

inline bool rendererHasNonAutoSpecifiedZIndex(const RenderElement& renderer)
{
    return !renderer.style().specifiedZIndex().isAuto();
}

inline bool rendererHasPreserve3DTransformStyle(const RenderElement& renderer)
{
    return renderer.style().transformStyle3D() == TransformStyle3D::Preserve3D;
}

bool rendererHasHDRContent(const RenderElement&);

inline bool isSVGElementReferencedByFEImage(const RenderLayerModelObject& renderer)
{
    RefPtr svgElement = dynamicDowncast<SVGElement>(renderer.element());
    return svgElement && svgElement->isReferencedByFEImage();
}

inline void markSVGTextNeedsRelayout(RenderElement& renderer)
{
    if (CheckedPtr text = dynamicDowncast<RenderSVGText>(renderer)) {
        text->setNeedsTextMetricsUpdate();
        text->setNeedsLayout();
    }
}

inline void invalidateSVGLeafNonScalingStrokeCaches(RenderElement& renderer)
{
    if (CheckedPtr text = dynamicDowncast<RenderSVGText>(renderer))
        text->invalidateNonScalingStrokeCaches();
    else if (CheckedPtr shape = dynamicDowncast<RenderSVGShape>(renderer))
        shape->invalidateNonScalingStrokeCaches();
}

inline const RenderSVGRoot* asRenderSVGRoot(const RenderObject& renderer)
{
    return dynamicDowncast<RenderSVGRoot>(renderer);
}

inline const RenderSVGViewportContainer* asRenderSVGViewportContainer(const RenderObject& renderer)
{
    return dynamicDowncast<RenderSVGViewportContainer>(renderer);
}

inline bool svgHasResolvableReferenceFilterOnly(const RenderLayerModelObject& renderer)
{
    const auto& filter = renderer.style().filter();
    if (!filter.isReferenceFilter())
        return false;
    return WTF::switchOn(filter.first(),
        [&](const Style::FilterReference& filterReference) {
            return ReferencedSVGResources::referencedFilterElement(protect(renderer.treeScopeForSVGReferences()), filterReference) != nullptr;
        },
        [](const auto&) {
            return false;
        }
    );
}

inline std::optional<TransformationMatrix> computeSVGContainerTransformForRepaint(const RenderLayerModelObject& renderer)
{
    CheckedPtr container = dynamicDowncast<RenderSVGContainer>(renderer);
    if (!container || is<RenderSVGHiddenContainer>(*container))
        return std::nullopt;
    return container->computeChildrenToParentUserSpaceTransform();
}

} // namespace WebCore

#endif // __has_include("RenderBoxFragmentInfo.h")
