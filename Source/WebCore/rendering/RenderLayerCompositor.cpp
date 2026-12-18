/*
 * Copyright (C) 2009-2020 Apple Inc. All rights reserved.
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
 * THIS SOFTWARE IS PROVIDED BY APPLE INC. ``AS IS'' AND ANY
 * EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE INC. OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
 * PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
 * OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE. 
 */

#include "config.h"
#include "RenderLayerCompositor.h"

#include "AsyncScrollingCoordinator.h"
#include "BorderData.h"
#include "BorderShape.h"
#include "CSSPropertyNames.h"
#include "CanvasRenderingContext.h"
#include "Chrome.h"
#include "ChromeClient.h"
#include "ContainerNodeInlines.h"
#include "DocumentFullscreen.h"
#include "FixedContainerEdges.h"
#include "GraphicsLayer.h"
#include "GraphicsLayerFactory.h"
#include "HTMLAnchorElement.h"
#include "HTMLCanvasElement.h"
#include "HTMLIFrameElement.h"
#include "HTMLModelElement.h"
#include "HTMLNames.h"
#include "HitTestResult.h"
#include "InspectorInstrumentation.h"
#include "KeyframeEffectStack.h"
#include "LayerAncestorClippingStack.h"
#include "LocalFrame.h"
#include "LocalFrameView.h"
#include "Logging.h"
#include "NodeList.h"
#include "Page.h"
#include "PageOverlayController.h"
#include "PathOperation.h"
#include "RemoteFrame.h"
#include "RenderBoxInlines.h"
#include "RenderElementInlines.h"
#include "RenderElementStyleInlines.h"
#include "RenderEmbeddedObject.h"
#include "RenderFragmentedFlow.h"
#include "RenderHTMLCanvas.h"
#include "RenderIFrame.h"
#include "RenderImage.h"
#include "RenderLayerBacking.h"
#include "RenderLayerInlines.h"
#include "RenderLayerScrollableArea.h"
#include "RenderLayerSwiftImports.h"
#include "RenderObjectInlines.h"
#include "RenderTextControlSingleLine.h"
#include "RenderVideo.h"
#include "RenderView.h"
#include "RenderViewTransitionCapture.h"
#include "RenderWidgetInlines.h"
#include "RotateTransformOperation.h"
#include "SVGGraphicsElement.h"
#include "ScaleTransformOperation.h"
#include "ScrollingConstraints.h"
#include "Settings.h"
#include "StyleComputedStyle+GettersInlines.h"
#include "StyleOffsetRotate.h"
#include "TiledBacking.h"
#include "TransformState.h"
#include "TranslateTransformOperation.h"
#include "ViewTransition.h"
#include <wtf/HexNumber.h>
#include <wtf/InlineWeakPtr.h>
#include <wtf/MemoryPressureHandler.h>
#include <wtf/ObjectIdentifier.h>
#include <wtf/Scope.h>
#include <wtf/SetForScope.h>
#include <wtf/SystemTracing.h>
#include <wtf/TZoneMallocInlines.h>
#include <wtf/text/CString.h>
#include <wtf/text/MakeString.h>
#include <wtf/text/StringBuilder.h>
#include <wtf/text/TextStream.h>

#if PLATFORM(IOS_FAMILY)
#include "LegacyTileCache.h"
#include "RenderScrollbar.h"
#endif

#if PLATFORM(MAC)
#include "LocalDefaultSystemAppearance.h"
#endif

#if ENABLE(TREE_DEBUGGING)
#include "RenderTreeAsText.h"
#endif

#if ENABLE(MODEL_ELEMENT)
#include "RenderModel.h"
#endif

#if !PLATFORM(MAC) && !PLATFORM(IOS_FAMILY) && !PLATFORM(GTK) && !PLATFORM(WPE)
#define USE_COMPOSITING_FOR_SMALL_CANVASES 1
#endif

namespace WebCore {

#if PLATFORM(IOS_FAMILY)
WTF_MAKE_TZONE_ALLOCATED_IMPL(LegacyWebKitScrollingLayerCoordinator);
#endif

WTF_MAKE_TZONE_ALLOCATED_IMPL(RenderLayerCompositor);

using namespace HTMLNames;

#if !LOG_DISABLED || ENABLE(TREE_DEBUGGING)
static inline bool compositingLogEnabled()
{
    return LogCompositing.state == WTFLogChannelState::On;
}
#endif

static constexpr Seconds conservativeCompositingPolicyHysteresisDuration { 2_s };

static constexpr Seconds initialWillChangeBudgetBackoff { 2_s };

RenderLayerCompositor::RenderLayerCompositor(RenderView& renderView)
    : m_renderView(renderView)
    , m_updateCompositingLayersTimer(*this, &RenderLayerCompositor::updateCompositingLayersTimerFired)
    , m_updateRenderingTimer(*this, &RenderLayerCompositor::scheduleRenderingUpdate)
    , m_compositingPolicy { CompositingPolicy::Normal }
    , m_compositingPolicyHysteresis([](PAL::HysteresisState) { }, conservativeCompositingPolicyHysteresisDuration)
    , m_willChangeBudgetBackoffDuration(initialWillChangeBudgetBackoff)
{
#if PLATFORM(IOS_FAMILY)
    if (m_renderView->frameView().platformWidget())
        lazyInitialize(m_legacyScrollingLayerCoordinator, makeUnique<LegacyWebKitScrollingLayerCoordinator>(page().chrome().client(), isRootFrameCompositor()));
#endif
}

RenderLayerCompositor::~RenderLayerCompositor()
{
    // Take care that the owned GraphicsLayers are deleted first as their destructors may call back here.
    GraphicsLayer::unparentAndClear(m_rootContentsLayer);
    
    GraphicsLayer::unparentAndClear(m_clipLayer);
    GraphicsLayer::unparentAndClear(m_scrollContainerLayer);
    GraphicsLayer::unparentAndClear(m_scrolledContentsLayer);

    GraphicsLayer::unparentAndClear(m_overflowControlsHostLayer);

    GraphicsLayer::unparentAndClear(m_layerForHorizontalScrollbar);
    GraphicsLayer::unparentAndClear(m_layerForVerticalScrollbar);
    GraphicsLayer::unparentAndClear(m_layerForScrollCorner);

#if HAVE(RUBBER_BANDING)
    GraphicsLayer::unparentAndClear(m_layerForOverhangAreas);
    GraphicsLayer::unparentAndClear(m_contentShadowLayer);
    GraphicsLayer::unparentAndClear(m_layerForTopOverhangColorExtension);
    GraphicsLayer::unparentAndClear(m_layerForTopOverhangImage);
    GraphicsLayer::unparentAndClear(m_layerForBottomOverhangArea);
    GraphicsLayer::unparentAndClear(m_layerForHeader);
    GraphicsLayer::unparentAndClear(m_layerForFooter);
#endif

    ASSERT(m_rootLayerAttachment == RootLayerUnattached);
}

ChromeClient::CompositingTriggerFlags RenderLayerCompositor::allowedCompositingTriggers() const
{
    return page().chrome().client().allowedCompositingTriggers();
}

bool RenderLayerCompositor::useDynamicContentScalingDisplayListsForDOMRendering(const Settings& settings)
{
#if ENABLE(RE_DYNAMIC_CONTENT_SCALING)
    return settings.useCGDisplayListsForDOMRendering();
#else
    UNUSED_PARAM(settings);
    return false;
#endif
}

void RenderLayerCompositor::impulseCompositingPolicyHysteresis()
{
    m_compositingPolicyHysteresis.impulse();
}

bool RenderLayerCompositor::canUpdateCompositingPolicy() const
{
    return m_compositingPolicyHysteresis.state() == PAL::HysteresisState::Stopped;
}

void RenderLayerCompositor::customPositionForVisibleRectComputation(const GraphicsLayer* graphicsLayer, FloatPoint& position) const
{
    if (graphicsLayer != m_scrolledContentsLayer.get())
        return;

    FloatPoint scrollPosition = -position;
    Ref frameView = m_renderView->frameView();

    if (frameView->scrollBehaviorForFixedElements() == ScrollBehaviorForFixedElements::StickToDocumentBounds)
        scrollPosition = frameView->constrainScrollPositionForOverhang(roundedIntPoint(scrollPosition));

    position = -scrollPosition;
}

bool RenderLayerCompositor::shouldDumpPropertyForLayer(const GraphicsLayer* layer, ASCIILiteral propertyName, OptionSet<LayerTreeAsTextOptions>) const
{
    if (propertyName == "anchorPoint"_s)
        return layer->anchorPoint() != FloatPoint3D(0.5f, 0.5f, 0);

    return true;
}

#if PLATFORM(IOS_FAMILY)
void RenderLayerCompositor::updateScrollCoordinatedLayersAfterFlush()
{
    if (m_legacyScrollingLayerCoordinator) {
        m_legacyScrollingLayerCoordinator->registerAllViewportConstrainedLayers(*this);
        m_legacyScrollingLayerCoordinator->registerAllScrollingLayers();
    }
}

void RenderLayerCompositor::unregisterScrollCoordinatedLayers()
{
    if (m_legacyScrollingLayerCoordinator) {
        m_legacyScrollingLayerCoordinator->unregisterAllViewportConstrainedLayers();
        m_legacyScrollingLayerCoordinator->unregisterAllScrollingLayers();
    }
}
#endif

#if ENABLE(THREADED_ANIMATIONS)
std::optional<MonotonicTime> RenderLayerCompositor::renderingUpdateTimestamp() const
{
    if (auto timestamp = page().lastRenderingUpdateTimestamp())
        return timestamp;
    return std::nullopt;
}
#endif

void RenderLayerCompositor::notifySubsequentFlushRequired(const GraphicsLayer*)
{
    if (!m_updateRenderingTimer.isActive())
        m_updateRenderingTimer.startOneShot(0_s);
}

void RenderLayerCompositor::scheduleCompositingLayerUpdate()
{
    if (!m_updateCompositingLayersTimer.isActive())
        m_updateCompositingLayersTimer.startOneShot(0_s);
}

void RenderLayerCompositor::cancelCompositingLayerUpdate()
{
    m_updateCompositingLayersTimer.stop();
}

// Returns true on a successful update.
bool RenderLayerCompositor::updateCompositingLayers(CompositingUpdateType updateType, RenderLayer* updateRootArg)
{
    LOG_WITH_STREAM(Compositing, stream << "RenderLayerCompositor " << this << " [" << m_renderView->frameView() << "] updateCompositingLayers " << updateType << " contentLayersCount " << m_contentLayersCount);

    TraceScope tracingScope(CompositingUpdateStart, CompositingUpdateEnd);
    LayerFreeForbiddenScope layerFreeForbiddenScope;

    updateLayerPositionsForTreeDebugging(rootRenderLayer());

    ASSERT(m_renderView->document().backForwardCacheState() == Document::NotInBackForwardCache
        || m_renderView->document().backForwardCacheState() == Document::AboutToEnterBackForwardCache);

    return updateCompositingLayersInScope(updateType, updateRootArg);
}

int RenderLayerCompositor::pageOverlayCount() const
{
    return page().pageOverlayController().overlayCount();
}

void RenderLayerCompositor::setViewportConstrainedLayersNeedCompositingGeometryUpdate()
{
    if (auto* viewportConstrainedObjects = m_renderView->frameView().viewportConstrainedObjects()) {
        for (auto& renderer : *viewportConstrainedObjects) {
            if (auto* layer = renderer.layer())
                layer->setNeedsCompositingGeometryUpdate();
        }
    }
}

void RenderLayerCompositor::updateLayerPositionsForTreeDebugging(RenderLayer& layer)
{
#if ENABLE(TREE_DEBUGGING)
    if (compositingLogEnabled())
        showPaintOrderTree(m_renderView->layer());
    layer.updateLayerPositionsAfterLayout(false, false);
#else
    UNUSED_PARAM(layer);
#endif
}

bool RenderLayerCompositor::clippingChanged(const Style::ComputedStyle& oldStyle, const Style::ComputedStyle& newStyle)
{
    return oldStyle.overflowX() != newStyle.overflowX()
        || oldStyle.overflowY() != newStyle.overflowY()
        || oldStyle.clip() != newStyle.clip();
}

bool RenderLayerCompositor::styleAffectsLayerGeometry(const Style::ComputedStyle& style)
{
    return !style.clip().isAuto()
        || !style.clipPath().isNone()
        || style.border().hasBorderRadius();
}

bool RenderLayerCompositor::filterOutsetsChanged(const Style::ComputedStyle& oldStyle, const Style::ComputedStyle& newStyle)
{
    if (oldStyle.filter() == newStyle.filter())
        return false;

    return oldStyle.filter().calculateOutsets(oldStyle.usedZoomForLength()) != newStyle.filter().calculateOutsets(newStyle.usedZoomForLength());
}

bool RenderLayerCompositor::recompositeChangeRequiresGeometryUpdate(const Style::ComputedStyle& oldStyle, const Style::ComputedStyle& newStyle)
{
    return oldStyle.transform() != newStyle.transform()
        || oldStyle.translate() != newStyle.translate()
        || oldStyle.scale() != newStyle.scale()
        || oldStyle.rotate() != newStyle.rotate()
        || oldStyle.transformBox() != newStyle.transformBox()
        || oldStyle.transformOriginX() != newStyle.transformOriginX()
        || oldStyle.transformOriginY() != newStyle.transformOriginY()
        || oldStyle.transformOriginZ() != newStyle.transformOriginZ()
        || oldStyle.usedTransformStyle3D() != newStyle.usedTransformStyle3D()
        || oldStyle.perspective() != newStyle.perspective()
        || oldStyle.perspectiveOrigin() != newStyle.perspectiveOrigin()
        || oldStyle.backfaceVisibility() != newStyle.backfaceVisibility()
        || oldStyle.offsetPath() != newStyle.offsetPath()
        || oldStyle.offsetAnchor() != newStyle.offsetAnchor()
        || oldStyle.offsetPosition() != newStyle.offsetPosition()
        || oldStyle.offsetDistance() != newStyle.offsetDistance()
        || oldStyle.offsetRotate() != newStyle.offsetRotate()
        || oldStyle.clipPath() != newStyle.clipPath()
        || oldStyle.overscrollBehaviorX() != newStyle.overscrollBehaviorX()
        || oldStyle.overscrollBehaviorY() != newStyle.overscrollBehaviorY();
}

bool RenderLayerCompositor::borderChanged(const Style::ComputedStyle& oldStyle, const Style::ComputedStyle& newStyle)
{
    return oldStyle.border() != newStyle.border();
}

bool RenderLayerCompositor::appleColorFilterOverrideChanged(const Style::ComputedStyle& oldStyle, const Style::ComputedStyle& newStyle)
{
#if ENABLE(AX_CUSTOM_COLOR_MODE)
    return oldStyle.appleColorFilterOverride() != newStyle.appleColorFilterOverride();
#else
    UNUSED_PARAM(oldStyle);
    UNUSED_PARAM(newStyle);
    return false;
#endif
}

void RenderLayerCompositor::widgetDidChangeSize(RenderWidget& widget)
{
    widgetDidChangeSizeForRenderer(widget);
}

String RenderLayerCompositor::layerTreeAsText(OptionSet<LayerTreeAsTextOptions> options, uint32_t baseIndent)
{
    return layerTreeAsTextImpl(options, baseIndent);
}

RenderLayer& RenderLayerCompositor::rootRenderLayer() const
{
    return *m_renderView->layer();
}

GraphicsLayer* RenderLayerCompositor::rootGraphicsLayer() const
{
    if (m_overflowControlsHostLayer)
        return m_overflowControlsHostLayer.get();
    return m_rootContentsLayer.get();
}

// Note that this returns the ScrollingNodeID of the scroller this layer is embedded in, not the layer's own ScrollingNodeID if it has one.
bool RenderLayerCompositor::hasCompositedWidgetContents(const RenderObject& renderer)
{
    auto* renderWidget = dynamicDowncast<RenderWidget>(renderer);
    if (!renderWidget)
        return false;

    return renderWidget->requiresAcceleratedCompositing();
}

bool RenderLayerCompositor::isCompositedPlugin(const RenderObject& renderer)
{
    auto* renderEmbeddedObject = dynamicDowncast<RenderEmbeddedObject>(renderer);
    if (!renderEmbeddedObject)
        return false;

    return renderEmbeddedObject->requiresAcceleratedCompositing();
}

bool RenderLayerCompositor::isLayerForPluginWithScrollCoordinatedContents(const RenderLayer& layer) const
{
    CheckedPtr renderEmbeddedObject = dynamicDowncast<RenderEmbeddedObject>(layer.renderer());
    if (!renderEmbeddedObject)
        return false;

    return renderEmbeddedObject->usesAsyncScrolling();
}

bool RenderLayerCompositor::isModelInSystemPreviewLink(RenderLayerModelObject& renderer)
{
#if ENABLE(MODEL_PROCESS)
    if (CheckedPtr renderModel = dynamicDowncast<RenderModel>(renderer)) {
        RefPtr anchor = dynamicDowncast<HTMLAnchorElement>(renderModel->modelElement().parentElement());
        return anchor && anchor->isSystemPreviewLink();
    }
#else
    UNUSED_PARAM(renderer);
#endif
    return false;
}

void paintScrollbar(Scrollbar* scrollbar, GraphicsContext& context, const IntRect& clip, const Color& backgroundColor)
{
    RenderLayerCompositor::paintScrollbarWithContext(scrollbar, LentGraphicsContext(context), clip, backgroundColor);
}

void RenderLayerCompositor::paintContents(const GraphicsLayer& graphicsLayer, GraphicsContext& context, const FloatRect& clip, OptionSet<GraphicsLayerPaintBehavior> behavior)
{
#if PLATFORM(MAC)
    LocalDefaultSystemAppearance localAppearance(m_renderView->useDarkAppearance());
#endif
    paintContentsWithContext(graphicsLayer, LentGraphicsContext(context), clip, behavior);
}

GraphicsLayer* RenderLayerCompositor::fixedRootBackgroundLayer() const
{
    auto* viewLayer = m_renderView->layer();
    if (!viewLayer)
        return nullptr;

    if (viewLayer->isComposited() && viewLayer->backing()->backgroundLayerPaintsFixedRootBackground())
        return viewLayer->backing()->backgroundLayer();

    return nullptr;
}

RefPtr<GraphicsLayer>& RenderLayerCompositor::graphicsLayerField(GraphicsLayerName name)
{
    switch (name) {
#if HAVE(RUBBER_BANDING)
    case GraphicsLayerName::TopOverhangImage: return m_layerForTopOverhangImage;
    case GraphicsLayerName::TopOverhangColorExtension: return m_layerForTopOverhangColorExtension;
    case GraphicsLayerName::BottomOverhang: return m_layerForBottomOverhangArea;
    case GraphicsLayerName::Header: return m_layerForHeader;
    case GraphicsLayerName::Footer: return m_layerForFooter;
    case GraphicsLayerName::OverhangAreas: return m_layerForOverhangAreas;
    case GraphicsLayerName::ContentShadow: return m_contentShadowLayer;
#else
    case GraphicsLayerName::TopOverhangImage:
    case GraphicsLayerName::TopOverhangColorExtension:
    case GraphicsLayerName::BottomOverhang:
    case GraphicsLayerName::Header:
    case GraphicsLayerName::Footer:
    case GraphicsLayerName::OverhangAreas:
    case GraphicsLayerName::ContentShadow:
        break;
#endif
    case GraphicsLayerName::HorizontalScrollbarContainer: return m_layerForHorizontalScrollbar;
    case GraphicsLayerName::VerticalScrollbarContainer: return m_layerForVerticalScrollbar;
    case GraphicsLayerName::ScrollCorner: return m_layerForScrollCorner;
    case GraphicsLayerName::ContentRoot: return m_rootContentsLayer;
    case GraphicsLayerName::OverflowControlsHost: return m_overflowControlsHostLayer;
    case GraphicsLayerName::FrameScrolledContents: return m_scrolledContentsLayer;
    case GraphicsLayerName::ScrollContainer: return m_scrollContainerLayer;
    case GraphicsLayerName::FrameClipping: return m_clipLayer;
    }
    RELEASE_ASSERT_NOT_REACHED();
}

GraphicsLayer* RenderLayerCompositor::graphicsLayerForSwift(GraphicsLayerName name)
{
#if !HAVE(RUBBER_BANDING)
    if (name <= GraphicsLayerName::ContentShadow)
        return nullptr;
#endif
    return graphicsLayerField(name).get();
}

void RenderLayerCompositor::unparentAndClearGraphicsLayer(GraphicsLayerName name)
{
    RefPtr layer = std::exchange(graphicsLayerField(name), nullptr);
    if (!layer)
        return;
    layer->removeFromParent();
    layer->clearClient();
}

void RenderLayerCompositor::createGraphicsLayer(GraphicsLayerName name, GraphicsLayer::Type type)
{
    unparentAndClearGraphicsLayer(name);
    Ref layer = GraphicsLayer::create(graphicsLayerFactory(), *this, type);
    auto& field = graphicsLayerField(name);
    RELEASE_ASSERT(!field);
    field = layer.copyRef();
    switch (name) {
    case GraphicsLayerName::TopOverhangImage: layer->setName(MAKE_STATIC_STRING_IMPL("top overhang (image)")); break;
    case GraphicsLayerName::TopOverhangColorExtension: layer->setName(MAKE_STATIC_STRING_IMPL("top overhang (color extension)")); break;
    case GraphicsLayerName::BottomOverhang: layer->setName(MAKE_STATIC_STRING_IMPL("bottom overhang")); break;
    case GraphicsLayerName::Header: layer->setName(MAKE_STATIC_STRING_IMPL("header")); break;
    case GraphicsLayerName::Footer: layer->setName(MAKE_STATIC_STRING_IMPL("footer")); break;
    case GraphicsLayerName::OverhangAreas: layer->setName(MAKE_STATIC_STRING_IMPL("overhang areas")); break;
    case GraphicsLayerName::ContentShadow: layer->setName(MAKE_STATIC_STRING_IMPL("content shadow")); break;
    case GraphicsLayerName::HorizontalScrollbarContainer: layer->setName(MAKE_STATIC_STRING_IMPL("horizontal scrollbar container")); break;
    case GraphicsLayerName::VerticalScrollbarContainer: layer->setName(MAKE_STATIC_STRING_IMPL("vertical scrollbar container")); break;
    case GraphicsLayerName::ScrollCorner: layer->setName(MAKE_STATIC_STRING_IMPL("scroll corner")); break;
    case GraphicsLayerName::ContentRoot: layer->setName(MAKE_STATIC_STRING_IMPL("content root")); break;
    case GraphicsLayerName::OverflowControlsHost: layer->setName(MAKE_STATIC_STRING_IMPL("overflow controls host")); break;
    case GraphicsLayerName::FrameScrolledContents: layer->setName(MAKE_STATIC_STRING_IMPL("frame scrolled contents")); break;
    case GraphicsLayerName::ScrollContainer: layer->setName(MAKE_STATIC_STRING_IMPL("scroll container")); break;
    case GraphicsLayerName::FrameClipping: layer->setName(MAKE_STATIC_STRING_IMPL("frame clipping")); break;
    }
}

void RenderLayerCompositor::chromeClientDidAddHeaderLayer(GraphicsLayer& layer)
{
    page().chrome().client().didAddHeaderLayer(layer);
}

void RenderLayerCompositor::chromeClientDidAddFooterLayer(GraphicsLayer& layer)
{
    page().chrome().client().didAddFooterLayer(layer);
}

void RenderLayerCompositor::attachRootGraphicsLayerViaChromeClient(GraphicsLayer* layer)
{
    page().chrome().client().attachRootGraphicsLayer(protect(m_renderView->frameView().frame()), layer);
}

GraphicsLayer& RenderLayerCompositor::layerWithDocumentOverlays() const
{
    return page().pageOverlayController().layerWithDocumentOverlaysForFrame(&m_renderView->frameView().frame());
}

Color RenderLayerCompositor::fixedContainerEdgesTopColor() const
{
    return page().fixedContainerEdges().predominantColor(BoxSide::Top);
}

void RenderLayerCompositor::chromeClientPageExtendedBackgroundColorDidChange()
{
    page().chrome().client().pageExtendedBackgroundColorDidChange();
}

void RenderLayerCompositor::frameViewScrollbarLayerDidChange(ScrollbarOrientation orientation)
{
    if (RefPtr scrollingCoordinator = this->scrollingCoordinator())
        scrollingCoordinator->scrollableAreaScrollbarLayerDidChange(m_renderView->frameView(), orientation);
}

// We can't rely on getting layerStyleChanged() for a style change that affects the root background, because the style change may
// be on the body which has no RenderLayer.
void RenderLayerCompositor::rootOrBodyStyleChanged(RenderElement& renderer, const Style::ComputedStyle* oldStyle)
{
    if (!usesCompositing())
        return;

    rootOrBodyStyleChangedWithValues(renderer, oldStyle != nullptr, oldStyle ? oldStyle->visitedDependentUsedBackgroundColorApplyingColorFilter() : Color(), oldStyle && Style::hasEntirelyFixedBackground(oldStyle->backgroundLayers()), Style::hasEntirelyFixedBackground(renderer.style().backgroundLayers()), oldStyle ? oldStyle->overscrollBehaviorX() : OverscrollBehavior::Auto, oldStyle ? oldStyle->overscrollBehaviorY() : OverscrollBehavior::Auto);
}

bool RenderLayerCompositor::documentIsFullscreenForSwift() const
{
#if ENABLE(FULLSCREEN_API)
    if (RefPtr fullscreen = m_renderView->document().fullscreenIfExists(); fullscreen && fullscreen->isFullscreen())
        return true;
#endif
    return false;
}

RenderElement* RenderElementList::rendererAt(size_t index) const
{
    return m_renderers[index].get();
}

ScrollingNodeIDList RenderLayerCompositor::scrollingNodeIDsForSwift() const
{
    HashSet<ScrollingNodeID> nodesToClear;
    nodesToClear.reserveInitialCapacity(m_scrollingNodeToLayerMap.size());
    for (auto key : m_scrollingNodeToLayerMap.keys())
        nodesToClear.add(key);

    ScrollingNodeIDList nodeIDs;
    for (auto nodeID : nodesToClear)
        nodeIDs.append(nodeID);
    return nodeIDs;
}

RenderLayerWeakList RenderLayerCompositor::layersWithUnresolvedRelationsForSwift() const
{
    RenderLayerWeakList layers;
    for (auto& layer : m_layersWithUnresolvedRelations | dereferenceView)
        layers.append(layer);
    return layers;
}

void RenderLayerCompositor::clearLayersWithUnresolvedRelationsForSwift()
{
    m_layersWithUnresolvedRelations.clear();
}

RenderElementList RenderLayerCompositor::slowRepaintObjectsForSwift() const
{
    RenderElementList renderers;
    if (auto slowRepaintObjects = m_renderView->frameView().slowRepaintObjects()) {
        for (auto& renderer : *slowRepaintObjects | dereferenceView)
            renderers.m_renderers.append(renderer);
    }
    return renderers;
}

void RenderLayerCompositor::addScrollingNodeLayerForSwift(ScrollingNodeID nodeID, RenderLayer& layer)
{
    m_scrollingNodeToLayerMap.add(nodeID, layer);
}

void RenderLayerCompositor::removeScrollingNodeLayerForSwift(ScrollingNodeID nodeID)
{
    m_scrollingNodeToLayerMap.remove(nodeID);
}

void RenderLayerCompositor::addLayerWithUnresolvedRelationsForSwift(RenderLayer& layer)
{
    m_layersWithUnresolvedRelations.add(layer);
}

void RenderLayerCompositor::setScrollingNodeScrollableAreaGeometryForSwift(ScrollingCoordinator& scrollingCoordinator, ScrollingNodeID nodeID, RenderLayerScrollableArea& scrollableArea)
{
    scrollingCoordinator.setScrollingNodeScrollableAreaGeometry(nodeID, scrollableArea);
}

void RenderLayerCompositor::setScrollingNodeScrollableAreaGeometryForSwift(ScrollingCoordinator& scrollingCoordinator, ScrollingNodeID nodeID, LocalFrameView& frameView)
{
    scrollingCoordinator.setScrollingNodeScrollableAreaGeometry(nodeID, frameView);
}

void RenderLayerCompositor::ensureScrollbarsControllerForSwift(RenderLayerScrollableArea& scrollableArea)
{
    page().chrome().client().ensureScrollbarsController(protect(page()), scrollableArea, true);
}

void RenderLayerCompositor::ensureScrollbarsControllerForSwift(LocalFrameView& frameView)
{
    page().chrome().client().ensureScrollbarsController(protect(page()), frameView, true);
}

void RenderLayerCompositor::setFixedViewportConstraintsForSwift(ScrollingCoordinator& scrollingCoordinator, ScrollingNodeID nodeID, RenderLayer& layer)
{
    RELEASE_ASSERT(layer.backing());
    scrollingCoordinator.setViewportConstraintedNodeConstraints(nodeID, computeFixedViewportConstraints(layer));
}

void RenderLayerCompositor::setStickyViewportConstraintsForSwift(ScrollingCoordinator& scrollingCoordinator, ScrollingNodeID nodeID, RenderLayer& layer)
{
    RELEASE_ASSERT(layer.backing());
    scrollingCoordinator.setViewportConstraintedNodeConstraints(nodeID, computeStickyViewportConstraints(layer));
}

void RenderLayerCompositor::setLayerHostingContextIdentifierForSwift(ScrollingCoordinator& scrollingCoordinator, ScrollingNodeID nodeID, RenderLayer& layer)
{
    if (auto* renderWidget = dynamicDowncast<RenderWidget>(layer.renderer())) {
        if (RefPtr frame = renderWidget->frameOwnerElement().contentFrame()) {
            if (auto* remoteFrame = dynamicDowncast<RemoteFrame>(frame.get()))
                scrollingCoordinator.setLayerHostingContextIdentifierForFrameHostingNode(nodeID, remoteFrame->layerHostingContextIdentifier());
        }
    }
}

#if PLATFORM(IOS_FAMILY)
void RenderLayerCompositor::updateLegacyViewportConstrainedLayer(RenderLayer& layer, bool isViewportConstrained)
{
    if (m_legacyScrollingLayerCoordinator) {
        if (isViewportConstrained)
            m_legacyScrollingLayerCoordinator->addViewportConstrainedLayer(layer);
        else
            m_legacyScrollingLayerCoordinator->removeViewportConstrainedLayer(layer);
    }
}

void RenderLayerCompositor::removeFromLegacyScrollingLayerCoordinator(RenderLayerBacking& backing)
{
    if (m_legacyScrollingLayerCoordinator)
        m_legacyScrollingLayerCoordinator->removeLayer(backing.owningLayer());
}
#endif

FixedPositionViewportConstraints RenderLayerCompositor::computeFixedViewportConstraints(RenderLayer& layer) const
{
    ASSERT(layer.isComposited());

    RefPtr scrollingNodeLayer = layer.backing()->viewportClippingOrAnchorLayer();
    if (!scrollingNodeLayer) {
        ASSERT_NOT_REACHED();
        return { };
    }

    FixedPositionViewportConstraints constraints;
    constraints.setLayerPositionAtLastLayout(scrollingNodeLayer->position());
    constraints.setViewportRectAtLastLayout(m_renderView->frameView().rectForFixedPositionLayout());
    constraints.setAlignmentOffset(scrollingNodeLayer->pixelAlignmentOffset());

    CheckedRef style = layer.renderer().style();
    if (!style->left().isAuto())
        constraints.addAnchorEdge(ViewportConstraints::AnchorEdgeLeft);

    if (!style->right().isAuto())
        constraints.addAnchorEdge(ViewportConstraints::AnchorEdgeRight);

    if (!style->top().isAuto())
        constraints.addAnchorEdge(ViewportConstraints::AnchorEdgeTop);

    if (!style->bottom().isAuto())
        constraints.addAnchorEdge(ViewportConstraints::AnchorEdgeBottom);

    // If left and right are auto, use left.
    if (style->left().isAuto() && style->right().isAuto())
        constraints.addAnchorEdge(ViewportConstraints::AnchorEdgeLeft);

    // If top and bottom are auto, use top.
    if (style->top().isAuto() && style->bottom().isAuto())
        constraints.addAnchorEdge(ViewportConstraints::AnchorEdgeTop);

    return constraints;
}

StickyPositionViewportConstraints RenderLayerCompositor::computeStickyViewportConstraints(RenderLayer& layer) const
{
    ASSERT(layer.isComposited());

    auto& renderer = downcast<RenderBoxModelObject>(layer.renderer());

    RefPtr scrollingNodeLayer = layer.backing()->viewportClippingOrAnchorLayer();
    if (!scrollingNodeLayer) {
        ASSERT_NOT_REACHED();
        return { };
    }

    RefPtr anchorLayer = layer.backing()->viewportAnchorLayer();
    if (!anchorLayer) {
        ASSERT_NOT_REACHED();
        return { };
    }

    StickyPositionViewportConstraints constraints;
    renderer.computeStickyPositionConstraints(constraints, renderer.constrainingRectForStickyPosition());

    constraints.setViewportRectAtLastLayout(m_renderView->frameView().rectForFixedPositionLayout());
    constraints.setLayerPositionAtLastLayout(scrollingNodeLayer->position());
    if (scrollingNodeLayer != anchorLayer)
        constraints.setAnchorLayerOffsetAtLastLayout(toFloatSize(anchorLayer->position()));
    constraints.setStickyOffsetAtLastLayout(renderer.stickyPositionOffset());
    constraints.setAlignmentOffset(scrollingNodeLayer->pixelAlignmentOffset());

    return constraints;
}

void RenderLayerCompositor::setNeedsScrollingTreeUpdateForChildrenOfNode(ScrollingCoordinator& scrollingCoordinator, ScrollingNodeID nodeID)
{
    for (auto childNodeID : scrollingCoordinator.childrenOfNode(nodeID)) {
        if (auto weakLayer = m_scrollingNodeToLayerMap.get(childNodeID))
            weakLayer->setNeedsScrollingTreeUpdate();
    }
}

ScrollableArea* RenderLayerCompositor::scrollableAreaForScrollingNodeID(std::optional<ScrollingNodeID> nodeID) const
{
    if (!nodeID)
        return nullptr;

    if (*nodeID == m_renderView->frameView().scrollingNodeID())
        return &m_renderView->frameView();

    if (auto weakLayer = m_scrollingNodeToLayerMap.get(*nodeID))
        return weakLayer->scrollableArea();

    return nullptr;
}

void RenderLayerCompositor::willRemoveScrollingLayerWithBacking(RenderLayerBacking& backing)
{
    if (scrollingCoordinator())
        return;

#if PLATFORM(IOS_FAMILY)
    ASSERT(m_renderView->document().backForwardCacheState() == Document::NotInBackForwardCache);
    if (m_legacyScrollingLayerCoordinator)
        m_legacyScrollingLayerCoordinator->removeScrollingLayer(backing.owningLayer(), backing);
#else
    UNUSED_PARAM(backing);
#endif
}

// FIXME: This should really be called from the updateBackingAndHierarchy.
void RenderLayerCompositor::didAddScrollingLayer(RenderLayer& layer)
{
    if (scrollingCoordinator())
        return;

#if PLATFORM(IOS_FAMILY)
    ASSERT(m_renderView->document().backForwardCacheState() == Document::NotInBackForwardCache);
    if (m_legacyScrollingLayerCoordinator)
        m_legacyScrollingLayerCoordinator->addScrollingLayer(layer);
#else
    UNUSED_PARAM(layer);
#endif
}

ScrollingCoordinator* RenderLayerCompositor::scrollingCoordinator() const
{
    RefPtr frame = m_renderView->document().frame();
    if (!frame)
        return nullptr;

    RefPtr page = frame->page();
    if (!page)
        return nullptr;

    return page->scrollingCoordinator();
}

GraphicsLayerFactory* RenderLayerCompositor::graphicsLayerFactory() const
{
    return page().chrome().client().graphicsLayerFactory();
}

Page& RenderLayerCompositor::page() const
{
    return m_renderView->page();
}

static ASCIILiteral compositingReasonToString(CompositingReason reason)
{
    switch (reason) {
    case CompositingReason::Transform3D: return "3D transform"_s;
    case CompositingReason::Video: return "video"_s;
    case CompositingReason::Canvas: return "canvas"_s;
    case CompositingReason::Plugin: return "plugin"_s;
    case CompositingReason::IFrame: return "iframe"_s;
    case CompositingReason::BackfaceVisibilityHidden: return "backface-visibility: hidden"_s;
    case CompositingReason::ClipsCompositingDescendants: return "clips compositing descendants"_s;
    case CompositingReason::Animation: return "animation"_s;
    case CompositingReason::Filters: return "filters"_s;
    case CompositingReason::PositionFixed: return "position: fixed"_s;
    case CompositingReason::PositionSticky: return "position: sticky"_s;
    case CompositingReason::OverflowScrolling: return "async overflow scrolling"_s;
    case CompositingReason::Stacking: return "stacking"_s;
    case CompositingReason::Overlap: return "overlap"_s;
    case CompositingReason::OverflowScrollPositioning: return "overflow scroll positioning"_s;
    case CompositingReason::NegativeZIndexChildren: return "negative z-index children"_s;
    case CompositingReason::TransformWithCompositedDescendants: return "transform with composited descendants"_s;
    case CompositingReason::OpacityWithCompositedDescendants: return "opacity with composited descendants"_s;
    case CompositingReason::MaskWithCompositedDescendants: return "mask with composited descendants"_s;
    case CompositingReason::ReflectionWithCompositedDescendants: return "reflection with composited descendants"_s;
    case CompositingReason::FilterWithCompositedDescendants: return "filter with composited descendants"_s;
    case CompositingReason::BlendingWithCompositedDescendants: return "blending with composited descendants"_s;
    case CompositingReason::IsolatesCompositedBlendingDescendants: return "isolates composited blending descendants"_s;
    case CompositingReason::Perspective: return "perspective"_s;
    case CompositingReason::Preserve3D: return "preserve-3d"_s;
    case CompositingReason::WillChange: return "will-change"_s;
    case CompositingReason::Root: return "root"_s;
    case CompositingReason::Model: return "model"_s;
    case CompositingReason::SpatialPortal: return "spatial-portal"_s;
    case CompositingReason::SpatialPortalHosting: return "spatial-portal-hosting"_s;
    case CompositingReason::BackdropRoot: return "backdrop root"_s;
    case CompositingReason::AnchorPositioning: return "anchor positioning"_s;
    case CompositingReason::ScreenCaptureProtection: return "screen capture protection"_s;
    }
    return ""_s;
}

TextStream& operator<<(TextStream& ts, CompositingUpdateType updateType)
{
    switch (updateType) {
    case CompositingUpdateType::AfterStyleChange: ts << "after style change"_s; break;
    case CompositingUpdateType::AfterLayout: ts << "after layout"_s; break;
    case CompositingUpdateType::OnScroll: ts << "on scroll"_s; break;
    case CompositingUpdateType::OnCompositedScroll: ts << "on composited scroll"_s; break;
    }
    return ts;
}

TextStream& operator<<(TextStream& ts, CompositingPolicy compositingPolicy)
{
    switch (compositingPolicy) {
    case CompositingPolicy::Normal: ts << "normal"_s; break;
    case CompositingPolicy::Conservative: ts << "conservative"_s; break;
    }
    return ts;
}

TextStream& operator<<(TextStream& ts, CompositingReason compositingReason)
{
    return ts << compositingReasonToString(compositingReason);
}

#if PLATFORM(IOS_FAMILY)
// The form C++ calls, with the enclosing accelerated overflow layer as an out-parameter. RenderLayerCompositor.swift has
// its own for the Swift callers.
bool RenderLayerCompositor::isAsyncScrollableStickyLayer(const RenderLayer& layer, const RenderLayer** enclosingAcceleratedOverflowLayer) const
{
    ASSERT(layer.renderer().isStickilyPositioned());

    auto* enclosingOverflowLayer = layer.enclosingOverflowClipLayer(ExcludeSelf);

    if (enclosingOverflowLayer && enclosingOverflowLayer->hasCompositedScrollableOverflow()) {
        if (enclosingAcceleratedOverflowLayer)
            *enclosingAcceleratedOverflowLayer = enclosingOverflowLayer;
        return true;
    }

    // If the layer is inside normal overflow, it's not async-scrollable.
    if (enclosingOverflowLayer)
        return false;

    // No overflow ancestor, so see if the frame supports async scrolling.
    if (hasCoordinatedScrolling())
        return true;

    // iOS WK1 has fixed/sticky support in the main frame via WebFixedPositionContent.
    return isMainFrameCompositor();
}

typedef HashMap<PlatformLayer*, std::unique_ptr<ViewportConstraints>> LayerMap;
typedef HashMap<PlatformLayer*, PlatformLayer*> StickyContainerMap;

void LegacyWebKitScrollingLayerCoordinator::registerAllViewportConstrainedLayers(RenderLayerCompositor& compositor)
{
    if (!m_coordinateViewportConstrainedLayers)
        return;

    LayerMap layerMap;
    StickyContainerMap stickyContainerMap;

    for (auto& layer : m_viewportConstrainedLayers | dereferenceView) {
        ASSERT(layer.isComposited());

        std::unique_ptr<ViewportConstraints> constraints;
        if (layer.renderer().isStickilyPositioned()) {
            constraints = makeUnique<StickyPositionViewportConstraints>(compositor.computeStickyViewportConstraints(layer));
            const RenderLayer* enclosingTouchScrollableLayer = nullptr;
            if (compositor.isAsyncScrollableStickyLayer(layer, &enclosingTouchScrollableLayer) && enclosingTouchScrollableLayer) {
                ASSERT(enclosingTouchScrollableLayer->isComposited());
                // what
                stickyContainerMap.add(protect(layer.backing()->graphicsLayer())->platformLayer(), protect(enclosingTouchScrollableLayer->backing()->scrollContainerLayer())->platformLayer());
            }
        } else if (layer.renderer().isFixedPositioned())
            constraints = makeUnique<FixedPositionViewportConstraints>(compositor.computeFixedViewportConstraints(layer));
        else
            continue;

        layerMap.add(protect(layer.backing()->graphicsLayer())->platformLayer(), WTF::move(constraints));
    }
    
    m_chromeClient.updateViewportConstrainedLayers(layerMap, stickyContainerMap);
}

void LegacyWebKitScrollingLayerCoordinator::unregisterAllViewportConstrainedLayers()
{
    if (!m_coordinateViewportConstrainedLayers)
        return;

    LayerMap layerMap;
    m_chromeClient.updateViewportConstrainedLayers(layerMap, { });
}

void LegacyWebKitScrollingLayerCoordinator::updateScrollingLayer(RenderLayer& layer)
{
    auto* backing = layer.backing();
    ASSERT(backing);

    CheckedPtr scrollableArea = layer.scrollableArea();
    ASSERT(scrollableArea);

    bool allowHorizontalScrollbar = scrollableArea->horizontalNativeScrollbarVisibility() != NativeScrollbarVisibility::HiddenByStyle;
    bool allowVerticalScrollbar = scrollableArea->verticalNativeScrollbarVisibility() != NativeScrollbarVisibility::HiddenByStyle;

    m_chromeClient.addOrUpdateScrollingLayer(protect(layer.renderer().element()).get(), protect(backing->scrollContainerLayer())->platformLayer(), protect(backing->scrolledContentsLayer())->platformLayer(),
        scrollableArea->reachableTotalContentsSize(), allowHorizontalScrollbar, allowVerticalScrollbar);
}

void LegacyWebKitScrollingLayerCoordinator::registerAllScrollingLayers()
{
    for (auto& layer : m_scrollingLayers | dereferenceView)
        updateScrollingLayer(layer);
}

void LegacyWebKitScrollingLayerCoordinator::unregisterAllScrollingLayers()
{
    for (auto& layer : m_scrollingLayers | dereferenceView) {
        auto* backing = layer.backing();
        ASSERT(backing);
        m_chromeClient.removeScrollingLayer(protect(layer.renderer().element()).get(), protect(backing->scrollContainerLayer())->platformLayer(), protect(backing->scrolledContentsLayer())->platformLayer());
    }
}

void LegacyWebKitScrollingLayerCoordinator::addScrollingLayer(RenderLayer& layer)
{
    m_scrollingLayers.add(layer);
}

void LegacyWebKitScrollingLayerCoordinator::removeScrollingLayer(RenderLayer& layer, RenderLayerBacking& backing)
{
    if (m_scrollingLayers.remove(layer)) {
        auto* scrollContainerLayer = protect(backing.scrollContainerLayer())->platformLayer();
        auto* scrolledContentsLayer = protect(backing.scrolledContentsLayer())->platformLayer();
        m_chromeClient.removeScrollingLayer(protect(layer.renderer().element()).get(), scrollContainerLayer, scrolledContentsLayer);
    }
}

void LegacyWebKitScrollingLayerCoordinator::removeLayer(RenderLayer& layer)
{
    removeScrollingLayer(layer, *layer.backing());

    // We'll put the new set of layers to the client via registerAllViewportConstrainedLayers() at flush time.
    m_viewportConstrainedLayers.remove(layer);
}

void LegacyWebKitScrollingLayerCoordinator::addViewportConstrainedLayer(RenderLayer& layer)
{
    m_viewportConstrainedLayers.add(layer);
}

void LegacyWebKitScrollingLayerCoordinator::removeViewportConstrainedLayer(RenderLayer& layer)
{
    m_viewportConstrainedLayers.remove(layer);
}

#endif

void RenderLayerCompositor::layerBecameNonComposited(const RenderLayer& layer)
{
    // Inform the inspector that the given RenderLayer was destroyed.
    // FIXME: "destroyed" is a misnomer.
    InspectorInstrumentation::renderLayerDestroyed(protect(m_renderView->frame()), layer);

    if (&layer != m_renderView->layer()) {
        ASSERT(m_contentLayersCount > 0);
        --m_contentLayersCount;
    }
}

} // namespace WebCore

#if ENABLE(TREE_DEBUGGING)
void showGraphicsLayerTreeForCompositor(WebCore::RenderLayerCompositor& compositor)
{
    showGraphicsLayerTree(compositor.rootGraphicsLayer());
}
#endif
