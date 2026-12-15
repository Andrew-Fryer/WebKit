/*
 * Copyright (C) 1999 Lars Knoll (knoll@kde.org)
 *           (C) 1999 Antti Koivisto (koivisto@kde.org)
 *           (C) 2000 Dirk Mueller (mueller@kde.org)
 *           (C) 2004 Allan Sandfeld Jensen (kde@carewolf.com)
 * Copyright (C) 2004-2024 Apple Inc. All rights reserved.
 * Copyright (C) 2009 Google Inc. All rights reserved.
 * Copyright (C) 2009 Torch Mobile Inc. All rights reserved. (http://www.torchmobile.com/)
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
#include "RenderObject.h"

#include "AXObjectCache.h"
#include "AXUtilities.h"
#include "BoundaryPointInlines.h"
#include "ContainerNodeInlines.h"
#include "DocumentFullscreen.h"
#include "DocumentView.h"
#include "Editing.h"
#include "EditingInlines.h"
#include "Editor.h"
#include "ElementAncestorIteratorInlines.h"
#include "FloatQuad.h"
#include "FrameSelection.h"
#include "FrameView.h"
#include "GeometryUtilities.h"
#include "GraphicsContext.h"
#include "GraphicsLayer.h"
#include "HTMLBRElement.h"
#include "HTMLNames.h"
#include "HitTestResult.h"
#include "InspectorInstrumentation.h"
#include "LayoutBox.h"
#include "LegacyRenderSVGModelObject.h"
#include "LegacyRenderSVGRoot.h"
#include "LocalFrame.h"
#include "LocalFrameView.h"
#include "OutlinePainter.h"
#include "Page.h"
#include "PlatformRenderTheme.h"
#include "PseudoElement.h"
#include "ReferencedSVGResources.h"
#include "RemoteFrame.h"
#include "RenderChildIterator.h"
#include "RenderCoreSwiftViews.h"
#include "RenderCounter.h"
#include "RenderElementInlines.h"
#include "RenderElementStyleInlines.h"
#include "RenderFragmentedFlow.h"
#include "RenderGrid.h"
#include "RenderHTMLCanvas.h"
#include "RenderImage.h"
#include "RenderIterator.h"
#include "RenderLayer.h"
#include "RenderLayerBacking.h"
#include "RenderLayerCompositor.h"
#include "RenderLayerScrollableArea.h"
#include "RenderLineBreak.h"
#include "RenderListItem.h"
#include "RenderMultiColumnFlow.h"
#include "RenderMultiColumnSet.h"
#include "RenderMultiColumnSpannerPlaceholder.h"
#include "RenderObjectInlines.h"
#include "RenderReplica.h"
#include "RenderSVGBlock.h"
#include "RenderSVGInline.h"
#include "RenderSVGModelObject.h"
#include "RenderScrollbarPart.h"
#include "RenderTableRow.h"
#include "RenderTextControl.h"
#include "RenderTextFragment.h"
#include "RenderTheme.h"
#include "RenderTreeBuilder.h"
#include "RenderView.h"
#include "RenderViewTransitionCapture.h"
#include "RenderWidget.h"
#include "RenderWidgetInlines.h"
#include "RenderedPosition.h"
#include "SVGRenderSupport.h"
#include "ScrollAnchoringController.h"
#include "SelectionGeometry.h"
#include "Settings.h"
#include "StyleDocumentScope.h"
#include "StyleImage.h"
#include "StylePrimitiveNumericTypes+Evaluation.h"
#include "StyleResolver.h"
#include "StyleTransformResolver.h"
#include "TransformState.h"
#include "ViewTransition.h"
#include "VisibleRectContext.h"
#include <algorithm>
#include <stdio.h>
#include <wtf/HexNumber.h>
#include <wtf/ScopedLambda.h>
#include <wtf/Seconds.h>
#include <wtf/SetForScope.h>
#include <wtf/TZoneMallocInlines.h>
#include <wtf/WeakRandomNumber.h>
#include <wtf/text/TextStream.h>

#if ENABLE(AX_CUSTOM_COLOR_MODE)
#include <WebKitAdditions/AXCustomColorSVGClassifier.h>
#endif

namespace WebCore {

using namespace HTMLNames;

WTF_MAKE_PREFERABLY_COMPACT_TZONE_ALLOCATED_IMPL(RenderObject);
WTF_MAKE_PREFERABLY_COMPACT_TZONE_ALLOCATED_IMPL(RenderObject::RenderObjectRareData);
WTF_MAKE_TZONE_ALLOCATED_IMPL(RenderObject::StyleImageClient);

#if ASSERT_ENABLED

RenderObject::SetLayoutNeededForbiddenScope::SetLayoutNeededForbiddenScope(const RenderObject& renderObject, bool isForbidden)
    : m_renderObject(renderObject)
    , m_preexistingForbidden(m_renderObject->isSetNeedsLayoutForbidden())
{
    m_renderObject->setNeedsLayoutIsForbidden(isForbidden);
}

RenderObject::SetLayoutNeededForbiddenScope::~SetLayoutNeededForbiddenScope()
{
    m_renderObject->setNeedsLayoutIsForbidden(m_preexistingForbidden);
}

#endif

struct SameSizeAsRenderObject : public CanMakeSingleThreadWeakPtr<SameSizeAsRenderObject>, public CanMakeCheckedPtr<SameSizeAsRenderObject> {
    WTF_DEPRECATED_MAKE_STRUCT_FAST_ALLOCATED(SameSizeAsRenderObject);
    WTF_STRUCT_OVERRIDE_DELETE_FOR_CHECKED_PTR(SameSizeAsRenderObject);

    virtual ~SameSizeAsRenderObject() = default; // Allocate vtable pointer.
#if ASSERT_ENABLED
    unsigned m_debugBitfields : 2;
#endif
    unsigned m_stateBitfields;
    WeakRef<Node, WeakPtrImplWithEventTargetData> node;
    SingleThreadWeakPtr<RenderObject> pointers;
    SingleThreadPackedWeakPtr<RenderObject> m_previous;
    uint16_t m_typeFlags;
    SingleThreadPackedWeakPtr<RenderObject> m_next;
    uint8_t m_type;
    uint8_t m_typeSpecificFlags;
    void* cachedResourceClient;
};

#if CPU(ADDRESS64)
static_assert(sizeof(RenderObject) == sizeof(SameSizeAsRenderObject), "RenderObject should stay small");
#endif

void RenderObjectDeleter::operator() (RenderObject* renderer) const
{
    renderer->destroy();
}

RenderObject::RenderObject(Type type, Node& node, OptionSet<TypeFlag> typeFlags, TypeSpecificFlags typeSpecificFlags)
    : CanMakeSingleThreadWeakPtr<RenderObject>()
#if ASSERT_ENABLED
    , m_setNeedsLayoutForbidden(false)
#endif
    , m_node(node)
    , m_typeFlags(node.isDocumentNode() ? (typeFlags | TypeFlag::IsAnonymous) : typeFlags)
    , m_type(type)
    , m_typeSpecificFlags(typeSpecificFlags)
{
    ASSERT(!typeFlags.contains(TypeFlag::IsAnonymous));
    if (auto* renderView = node.document().renderView())
        renderView->didCreateRenderer();
}

RenderObject::~RenderObject()
{
    ASSERT(!hasRareData());
}

RenderTheme& RenderObject::theme() const
{
    return RenderTheme::singleton();
}

bool RenderObject::isLegend() const
{
    return node() && node()->hasTagName(legendTag);
}

bool RenderObject::isFieldset() const
{
    return node() && node()->hasTagName(fieldsetTag);
}

bool RenderObject::isHTMLMarquee() const
{
    return node() && node()->renderer() == this && node()->hasTagName(marqueeTag);
}

const RenderObject* RenderObject::findSVGTreeRootObjectForFragmentedFlow() const
{
    auto* element = dynamicDowncast<RenderElement>(*this);
    return element ? SVGRenderSupport::findTreeRootObject(*element) : nullptr;
}

bool RenderObject::isExtrinsicallySizedGrid() const
{
    auto* renderGrid = dynamicDowncast<RenderGrid>(*this);
    return renderGrid && renderGrid->isExtrinsicallySized();
}

bool RenderObject::isFieldSizingContent() const
{
    return style().fieldSizing() == FieldSizing::Content;
}

bool RenderObject::hasAutoOrPercentHeightOrAutoWidthForLayoutBoundary() const
{
    auto& style = this->style();
    return style.width().isSizingKeywordOrAuto() || style.height().isSizingKeywordOrAuto() || style.height().isPercentOrCalculated();
}

bool RenderObject::createsNewFormattingContextForLayoutBoundary() const
{
    auto* renderBlock = dynamicDowncast<RenderBlock>(*this);
    return renderBlock && renderBlock->createsNewFormattingContext();
}

RenderObject* RenderObject::rendererOwningScrollbarForContainingBlock() const
{
    auto* part = dynamicDowncast<RenderScrollbarPart>(*this);
    return part ? part->rendererOwningScrollbar() : nullptr;
}

RenderElement* RenderObject::firstNonAnonymousAncestor() const
{
    auto* ancestor = parent();
    while (ancestor && ancestor->isAnonymous())
        ancestor = ancestor->parent();
    return ancestor;
}

RenderObject* RenderObject::nextInPreOrder() const
{
    if (RenderObject* o = firstChildSlow())
        return o;

    return nextInPreOrderAfterChildren();
}

RenderObject* RenderObject::nextInPreOrderAfterChildren() const
{
    RenderObject* o;
    if (!(o = nextSibling())) {
        o = parent();
        while (o && !o->nextSibling())
            o = o->parent();
        if (o)
            o = o->nextSibling();
    }

    return o;
}

RenderObject* RenderObject::nextInPreOrder(const RenderObject* stayWithin) const
{
    if (RenderObject* o = firstChildSlow())
        return o;

    return nextInPreOrderAfterChildren(stayWithin);
}

RenderObject* RenderObject::nextInPreOrderAfterChildren(const RenderObject* stayWithin) const
{
    if (this == stayWithin)
        return nullptr;

    const RenderObject* current = this;
    RenderObject* next;
    while (!(next = current->nextSibling())) {
        current = current->parent();
        if (!current || current == stayWithin)
            return nullptr;
    }
    return next;
}

RenderObject* RenderObject::previousInPreOrder() const
{
    if (RenderObject* o = previousSibling()) {
        while (CheckedPtr last = o->lastChildSlow())
            o = last;
        return o;
    }

    return parent();
}

RenderObject* RenderObject::previousInPreOrder(const RenderObject* stayWithin) const
{
    if (this == stayWithin)
        return nullptr;

    return previousInPreOrder();
}

RenderObject* RenderObject::childAt(unsigned index) const
{
    RenderObject* child = firstChildSlow();
    for (unsigned i = 0; child && i < index; i++)
        child = child->nextSibling();
    return child;
}

RenderObject* RenderObject::firstLeafChild() const
{
    RenderObject* r = firstChildSlow();
    while (r) {
        CheckedPtr<RenderObject> n;
        n = r->firstChildSlow();
        if (!n)
            break;
        r = n;
    }
    return r;
}

RenderObject* RenderObject::lastLeafChild() const
{
    RenderObject* r = lastChildSlow();
    while (r) {
        CheckedPtr<RenderObject> n;
        n = r->lastChildSlow();
        if (!n)
            break;
        r = n;
    }
    return r;
}

RenderLayer* RenderObject::enclosingLayer() const
{
    for (auto& renderer : lineageOfType<RenderLayerModelObject>(*this)) {
        if (renderer.hasLayer())
            return renderer.layer();
    }
    return nullptr;
}

RenderBox& RenderObject::enclosingBox() const
{
    return *lineageOfType<RenderBox>(const_cast<RenderObject&>(*this)).first();
}

RenderBoxModelObject& RenderObject::enclosingBoxModelObject() const
{
    return *lineageOfType<RenderBoxModelObject>(const_cast<RenderObject&>(*this)).first();
}

RenderBox* RenderObject::enclosingScrollableContainer() const
{
    // Walk up the container chain to find the scrollable container that contains
    // this RenderObject. The important thing here is that `container()` respects
    // the containing block chain for positioned elements. This is important because
    // scrollable overflow does not establish a new containing block for children.
    for (auto* candidate = container(); candidate; candidate = candidate->container()) {
        // Currently the RenderView can look like it has scrollable overflow, but we never
        // want to return this as our container. Instead we should use the root element.
        if (candidate->isRenderView())
            break;
        if (candidate->hasPotentiallyScrollableOverflow())
            return downcast<RenderBox>(candidate);
    }

    // If we reach the root, then the root element is the scrolling container.
    return document().documentElement() ? document().documentElement()->renderBox() : nullptr;
}

RenderElement* RenderObject::markContainingBlocksForLayout(RenderElement* layoutRoot)
{
    return downcast<RenderElement>(markContainingBlocksForLayoutImpl(layoutRoot).renderer());
}

RenderBlock* RenderObject::containingBlockForPositionType(PositionType positionType, const RenderObject& renderer)
{
    return downcast<RenderBlock>(containingBlockForPositionTypeImpl(positionType, renderer).renderer());
}

RenderBlock* RenderObject::containingBlock() const
{
    return downcast<RenderBlock>(containingBlockImpl().renderer());
}

void RenderObject::clearNeedsLayout(HadSkippedLayout hadSkippedLayout)
{
    // FIXME: Consider not setting the "ever had layout" bit to true when "hadSkippedLayout"
    setEverHadLayout();
    setHadSkippedLayout(hadSkippedLayout == HadSkippedLayout::Yes);

    if (hasLayer())
        downcast<RenderLayerModelObject>(*this).layer()->setSelfAndChildrenNeedPositionUpdate();
    m_stateBitfields.clearFlags(needsLayoutStateFlags);
#if ASSERT_ENABLED
    auto checkIfOutOfFlowDescendantsNeedLayout = [&](auto& renderBlock) {
        // Style-interleaved layout doesn't lay out the content of query containers with unresolved descendants (see RenderBlock::layout()).
        if (document().styleScope().isQueryContainerWithUnresolvedDescendants(dynamicDowncast<Element>(node())))
            return;
        if (auto* outOfFlowDescendants = renderBlock.outOfFlowBoxes()) {
            for (auto& renderer : *outOfFlowDescendants)
                ASSERT(!renderer.needsLayout());
        }
    };
    if (auto* renderBlock = dynamicDowncast<RenderBlock>(*this))
        checkIfOutOfFlowDescendantsNeedLayout(*renderBlock);
#endif // ASSERT_ENABLED
}

auto RenderObject::needsLayoutState() const -> NeedsLayoutState
{
    return NeedsLayoutState { m_stateBitfields.flags() & needsLayoutStateFlags };
}

void RenderObject::restoreNeedsLayoutState(NeedsLayoutState state)
{
    if (state.m_flags.contains(StateFlag::NeedsLayout) && !selfNeedsLayout() && hasLayer())
        setLayerNeedsFullRepaint();
    m_stateBitfields.addFlags(state.m_flags);
}

void RenderObject::scheduleLayout(RenderElement* layoutRoot)
{
    if (auto* renderView = dynamicDowncast<RenderView>(layoutRoot))
        return protect(renderView->frameView().layoutContext())->scheduleLayout();

    if (layoutRoot && layoutRoot->isRooted())
        protect(layoutRoot->view().frameView().layoutContext())->scheduleSubtreeLayout(*layoutRoot);
}

void RenderObject::setParent(RenderElement* parent)
{
    m_parent = parent;
}

// Non-recursive version of the DFS search.
CheckedPtr<RenderObject> RenderObject::traverseNext(const RenderObject* stayWithin, HeightTypeTraverseNextInclusionFunction inclusionFunction, int& currentDepth, int& newFixedDepth) const
{
    BlockContentHeightType overflowType;

    // Check for suitable children.
    for (CheckedPtr child = firstChildSlow(); child; child = child->nextSibling()) {
        overflowType = inclusionFunction(*child);
        if (overflowType != FixedHeight) {
            currentDepth++;
            if (overflowType == OverflowHeight)
                newFixedDepth = currentDepth;
            ASSERT(!stayWithin || child->isDescendantOf(stayWithin));
            return child;
        }
    }

    if (this == stayWithin)
        return nullptr;

    // Now we traverse other nodes if they exist, otherwise
    // we go to the parent node and try doing the same.
    const RenderObject* n = this;
    while (n) {
        while (n && !n->nextSibling() && (!stayWithin || n->parent() != stayWithin)) {
            n = n->parent();
            currentDepth--;
        }
        if (!n)
            return nullptr;
        for (CheckedPtr sibling = n->nextSibling(); sibling; sibling = sibling->nextSibling()) {
            overflowType = inclusionFunction(*sibling);
            if (overflowType != FixedHeight) {
                if (overflowType == OverflowHeight)
                    newFixedDepth = currentDepth;
                ASSERT(!stayWithin || !n->nextSibling() || n->nextSibling()->isDescendantOf(stayWithin));
                return sibling;
            }
        }
        if (!stayWithin || n->parent() != stayWithin) {
            n = n->parent();
            currentDepth--;
        } else
            return nullptr;
    }
    return nullptr;
}

void RenderObject::notifyInspectorOfLayoutInvalidate()
{
    InspectorInstrumentation::willInvalidateLayout(*this);
}

RenderBlock* RenderElement::nearestNonAnonymousContainingBlockIncludingSelf() const
{
    auto* renderer = const_cast<RenderElement*>(this);
    while (renderer && (!is<RenderBlock>(*renderer) || renderer->isAnonymousBlock()))
        renderer = renderer->containingBlock();
    return downcast<RenderBlock>(renderer);
}

const RenderSVGModelObject* RenderObject::asRenderSVGModelObject() const
{
    return dynamicDowncast<RenderSVGModelObject>(*this);
}

const RenderImage* RenderObject::asRenderImage() const
{
    return dynamicDowncast<RenderImage>(*this);
}

const RenderMultiColumnFlow* RenderObject::asRenderMultiColumnFlow() const
{
    return dynamicDowncast<RenderMultiColumnFlow>(*this);
}

FloatQuad RenderObject::localToAbsoluteQuadForSwift(const FloatQuad& quad) const
{
    return localToAbsoluteQuad(quad);
}

FloatQuad RenderObject::localToContainerQuadForSwift(const FloatQuad& quad, const RenderLayerModelObject* container) const
{
    return localToContainerQuad(quad, container);
}

LayoutRect RenderObject::fragmentsBoundingBoxForSwift(const LayoutRect& layerBoundingBox) const
{
    return downcast<RenderFragmentedFlow>(*this).fragmentsBoundingBox(layerBoundingBox);
}

void RenderObject::collectLayerFragmentsForSwift(LayerFragments& fragments, const LayoutRect& layerBoundingBox, const LayoutRect& dirtyRect) const
{
    downcast<RenderFragmentedFlow>(*this).collectLayerFragments(fragments, layerBoundingBox, dirtyRect);
}

bool RenderObject::hasRemoteContentFrameForSwift() const
{
    auto* renderWidget = dynamicDowncast<RenderWidget>(*this);
    if (!renderWidget)
        return false;
    RefPtr frame = renderWidget->frameOwnerElement().contentFrame();
    return frame && is<RemoteFrame>(frame);
}

RenderView* RenderObject::contentRenderViewForSwift() const
{
    auto* renderWidget = dynamicDowncast<RenderWidget>(*this);
    if (!renderWidget)
        return nullptr;
    RefPtr contentDocument = renderWidget->frameOwnerElement().contentDocument();
    return contentDocument ? contentDocument->renderView() : nullptr;
}

bool RenderObject::frameIsMainFrameForSwift() const
{
    return frame().isMainFrame();
}

bool RenderObject::hasEnclosingFragmentedFlowForSwift() const
{
    return enclosingFragmentedFlow();
}

RenderLayerModelObject* RenderObject::fullscreenElementRendererForSwift() const
{
#if ENABLE(FULLSCREEN_API)
    RefPtr documentFullscreen = document().fullscreenIfExists();
    if (!documentFullscreen)
        return nullptr;
    RefPtr fullscreenElement = documentFullscreen->fullscreenElement();
    if (!fullscreenElement)
        return nullptr;
    return dynamicDowncast<RenderLayerModelObject>(fullscreenElement->renderer());
#else
    return nullptr;
#endif
}

bool RenderObject::documentHasActiveViewTransitionForSwift() const
{
    return document().activeViewTransition();
}

// This function is similar in spirit to RenderText::absoluteRectsForRange, but returns rectangles
// which are annotated with additional state which helps iOS draw selections in its unique way.
// No annotations are added in this class.
// FIXME: Move to RenderText with absoluteRectsForRange()?
void RenderObject::collectSelectionGeometries(Vector<SelectionGeometry>& geometries, unsigned start, unsigned end)
{
    Vector<FloatQuad> quads;

    if (!firstChildSlow()) {
        // FIXME: WebKit's position for an empty span after a BR is incorrect, so we can't trust 
        // quads for them. We don't need selection geometries for those anyway though, since they 
        // are just empty containers. See <https://bugs.webkit.org/show_bug.cgi?id=49358>.
        CheckedPtr previous = previousSibling();
        RefPtr node = this->node();
        if (!previous || !previous->isBR() || !node || !node->isContainerNode() || !isInline()) {
            // For inline elements we don't use absoluteQuads, since it takes into account continuations and leads to wrong results.
            absoluteQuadsForSelection(quads);
        }
    } else {
        unsigned offset = start;
        for (CheckedPtr child = childAt(start); child && offset < end; child = child->nextSibling(), ++offset)
            child->absoluteQuads(quads);
    }

    for (auto& quad : quads)
        geometries.append(SelectionGeometry(quad, HTMLElement::selectionRenderingBehavior(protect(node())), isHorizontalWritingMode(), view().pageNumberForBlockProgressionOffset(quad.enclosingBoundingBox().x())));
}

IntRect RenderObject::absoluteBoundingBoxRect(bool useTransforms, bool* wasFixed) const
{
    if (useTransforms) {
        Vector<FloatQuad> quads;
        absoluteQuads(quads, wasFixed);
        return enclosingIntRect(unitedBoundingBoxes(quads)).toRectWithExtentsClippedToNumericLimits();
    }

    FloatPoint absPos = localToAbsolute(FloatPoint(), { } /* ignore transforms */, wasFixed);
    Vector<LayoutRect> rects;
    boundingRects(rects, flooredLayoutPoint(absPos));

    size_t n = rects.size();
    if (!n)
        return IntRect();

    LayoutRect result = unionRect(rects);
    return snappedIntRect(result).toRectWithExtentsClippedToNumericLimits();
}

void RenderObject::absoluteFocusRingQuads(Vector<FloatQuad>& quads)
{
    CheckedPtr elementRenderer = dynamicDowncast<RenderElement>(*this);
    if (!elementRenderer)
        return;

    // FIXME: collectFocusRingRects() needs to be passed this transform-unaware
    // localToAbsolute() offset here because OutlinePainter::collectFocusRingRects()
    // implicitly assumes that. This doesn't work correctly with transformed
    // descendants.
    FloatPoint absolutePoint = localToAbsolute();
    auto rects = Paint::OutlinePainter::collectFocusRingRects(*elementRenderer, flooredLayoutPoint(absolutePoint), nullptr);
    float deviceScaleFactor = document().deviceScaleFactor();
    for (auto rect : rects) {
        rect.moveBy(LayoutPoint(-absolutePoint));
        quads.append(localToAbsoluteQuad(FloatQuad(snapRectToDevicePixels(rect, deviceScaleFactor))));
    }
}

void RenderObject::addAbsoluteRectForLayer(LayoutRect& result, RespectTransforms respectTransforms)
{
    result = addAbsoluteRectForLayerBody(result, respectTransforms);
}

LayoutRect RenderObject::subtreePaintRootRect(LayoutRect& topLevelRect, RespectTransforms respectTransforms)
{
    topLevelRect = absoluteBoundingBoxRect(respectTransforms == RespectTransforms::Yes);
    return subtreePaintRootRectBody(topLevelRect, respectTransforms);
}

static const VisibleRectContext* s_activeVisibleRectContext = nullptr;

const VisibleRectContext* RenderObject::swapActiveVisibleRectContext(const VisibleRectContext* context)
{
    return std::exchange(s_activeVisibleRectContext, context);
}

RenderObject::RepaintContainerStatus RenderObject::containerForRepaint() const
{
    auto result = containerForRepaintImpl();
    return { result.flag, downcast<RenderLayerModelObject>(result.renderer()) };
}

void RenderObject::repaintUsingContainerForSwift(const RenderLayerModelObject* repaintContainer, LayoutRect rect) const
{
    repaintUsingContainer(repaintContainer, rect);
}

void RenderObject::repaintUsingContainer(SingleThreadWeakPtr<const RenderLayerModelObject>&& repaintContainer, const LayoutRect& r, ClipRepaintToLayer clipRepaintToLayer, RepaintRectIsPartial rectIsPartial) const
{
    repaintUsingContainerBody(repaintContainer.get(), r, clipRepaintToLayer, rectIsPartial);
}

void RenderObject::issueRepaint(std::optional<LayoutRect> partialRepaintRect, ClipRepaintToLayer clipRepaintToLayer, ForceRepaint forceRepaint, std::optional<LayoutBoxExtent> additionalRepaintOutsets) const
{
    issueRepaintBody(
        partialRepaintRect ? OptionalLayoutRect(*partialRepaintRect) : OptionalLayoutRect(),
        clipRepaintToLayer,
        forceRepaint,
        additionalRepaintOutsets ? OptionalLayoutBoxExtent(*additionalRepaintOutsets) : OptionalLayoutBoxExtent()
    );
}

void RenderObject::repaintRectangle(LayoutRect repaintRect, ClipRepaintToLayer shouldClipToLayer, ForceRepaint forceRepaint, std::optional<LayoutBoxExtent> additionalRepaintOutsets) const
{
    repaintRectangleBody(
        repaintRect,
        shouldClipToLayer,
        forceRepaint,
        additionalRepaintOutsets ? OptionalLayoutBoxExtent(*additionalRepaintOutsets) : OptionalLayoutBoxExtent()
    );
}

void RenderObject::repaintRectangle(const LayoutRect& repaintRect, bool shouldClipToLayer) const
{
    ASSERT(isDescendantOf(&view()) || is<RenderScrollbarPart>(this));
    repaintRectangle(repaintRect, shouldClipToLayer ? ClipRepaintToLayer::Yes : ClipRepaintToLayer::No, ForceRepaint::No);
}

auto RenderObject::localRectsForRepaint(RepaintOutlineBounds) const -> RepaintRects
{
    ASSERT_NOT_REACHED();
    return { };
}

auto RenderObject::callLocalRectsForRepaint(RepaintOutlineBounds bounds) const -> RepaintRects
{
    return localRectsForRepaint(bounds);
}

void RenderObject::callRendererMapLocalToContainer(const RenderLayerModelObject* ancestorContainer, NOESCAPE TransformStateView transformState, OptionSet<MapCoordinatesMode> mode, int8_t& wasFixedState) const
{
    bool fixedFlag = wasFixedState > 0;
    mapLocalToContainer(ancestorContainer, *transformState, mode, wasFixedState >= 0 ? &fixedFlag : nullptr);
    if (wasFixedState >= 0)
        wasFixedState = fixedFlag ? 1 : 0;
}

void RenderObject::callRendererMapAbsoluteToLocalPoint(OptionSet<MapCoordinatesMode> mode, NOESCAPE TransformStateView transformState) const
{
    mapAbsoluteToLocalPoint(mode, *transformState);
}

auto RenderObject::callRendererComputeVisibleRectsWithActiveContext(RepaintRects rects, const RenderLayerModelObject* targetContainer, uint8_t contextOptions, VisibleRectState state) const -> OptionalRepaintRects
{
    VisibleRectContext ctx = s_activeVisibleRectContext ? *s_activeVisibleRectContext : VisibleRectContext { };
    ctx.options = OptionSet<VisibleRectContext::Option>::fromRaw(contextOptions);
    auto result = computeVisibleRectsInContainer(rects, targetContainer, ctx, state);
    return result ? OptionalRepaintRects(*result) : OptionalRepaintRects();
}

bool RenderObject::applySVGClipAndScrollPositionWithActiveContext(const RenderLayerModelObject& containerRenderer, RepaintRects& rects, const RenderLayerModelObject* repaintContainer, uint8_t contextOptions) const
{
    VisibleRectContext ctx = s_activeVisibleRectContext ? *s_activeVisibleRectContext : VisibleRectContext { };
    ctx.options = OptionSet<VisibleRectContext::Option>::fromRaw(contextOptions);
    return containerRenderer.applyCachedClipAndScrollPosition(rects, repaintContainer, ctx);
}

std::optional<LayoutRect> RenderObject::adjustScrollContainerClipRectWithActiveContext(const RenderBox& scrollContainer, LayoutRect scrollportRect)
{
    RELEASE_ASSERT(s_activeVisibleRectContext);
    return s_activeVisibleRectContext->adjustScrollContainerClipRect(scrollContainer.frame(), scrollportRect);
}

std::optional<RenderObject::RepaintRects> RenderObject::runComputeVisibleRectsInContainer(const RepaintRects& rects, const RenderLayerModelObject* container, const VisibleRectContext& context, VisibleRectState state) const
{
    SetForScope activeContext(s_activeVisibleRectContext, &context);
    auto result = computeVisibleRectsInContainerBody(
        rects,
        container,
        context.options.toRaw(),
        static_cast<bool>(context.scrollContainerClipRectAdjuster),
        state
    );
    if (!result.hasValue)
        return std::nullopt;
    return result.value;
}

LayoutRect RenderObject::clippedOverflowRect(const RenderLayerModelObject* repaintContainer, const VisibleRectContext& context) const
{
    auto repaintRects = localRectsForRepaint(RepaintOutlineBounds::No);
    if (repaintRects.clippedOverflowRect.isEmpty())
        return { };

    return computeRects(repaintRects, repaintContainer, context).clippedOverflowRect;
}

auto RenderObject::computeRects(const RepaintRects& rects, const RenderLayerModelObject* repaintContainer, const VisibleRectContext& context) const -> RepaintRects
{
    auto result = computeVisibleRectsInContainer(rects, repaintContainer, context, { });
    RELEASE_ASSERT(result);
    return *result;
}

FloatRect RenderObject::computeFloatRectForRepaint(const FloatRect& rect, const RenderLayerModelObject* repaintContainer) const
{
    auto result = computeFloatVisibleRectInContainer(rect, repaintContainer, visibleRectContextForRepaint(), { });
    RELEASE_ASSERT(result);
    return *result;
}

auto RenderObject::computeVisibleRectsInContainer(const RepaintRects& rects, const RenderLayerModelObject* container, const VisibleRectContext& context, VisibleRectState state) const -> std::optional<RepaintRects>
{
    return runComputeVisibleRectsInContainer(rects, container, context, state);
}

std::optional<FloatRect> RenderObject::computeFloatVisibleRectInContainer(const FloatRect&, const RenderLayerModelObject*, const VisibleRectContext&, VisibleRectState) const
{
    ASSERT_NOT_REACHED();
    return FloatRect();
}

std::optional<LayoutRect> RenderObject::computeClippedRectInContentCoordinates(LayoutRect localRect) const
{
    auto result = computeClippedRectInContentCoordinatesBody(localRect);
    if (!result.hasValue)
        return std::nullopt;
    return result.value;
}

const RenderLayerModelObject* RenderObject::enclosingFragmentedFlowAsLayerModelObject() const
{
    return enclosingFragmentedFlow();
}

RenderLayerModelObject* RenderObject::enclosingCompositingLayerForRepaintRenderer(const RenderLayer& layer, bool& fullRepaintScheduled) const
{
    auto status = layer.enclosingCompositingLayerForRepaint();
    CheckedPtr compositingLayer = status.layer();
    fullRepaintScheduled = compositingLayer ? status.fullRepaintAlreadyScheduled : false;
    return compositingLayer ? &compositingLayer->renderer() : nullptr;
}

bool RenderObject::repaintsBlocked() const
{
    return view().frameView().layoutContext().repaintsBlocked();
}

void RenderObject::requestCanvasPaintEventIfNeededOn(const RenderLayerModelObject* repaintContainer) const
{
    auto* renderElement = dynamicDowncast<RenderElement>(*this);
    if (!renderElement)
        return;
    CheckedPtr canvasRenderer = dynamicDowncast<RenderHTMLCanvas>(repaintContainer);
    if (canvasRenderer && canvasRenderer.get() != renderElement)
        canvasRenderer->requestPaintEventIfNeeded(*renderElement);
}

void RenderObject::repaintRectangleInFragmentsIfFragmentedFlow(const RenderLayerModelObject& repaintContainer, LayoutRect rect) const
{
    if (CheckedPtr fragmentedFlow = dynamicDowncast<RenderFragmentedFlow>(repaintContainer))
        fragmentedFlow->repaintRectangleInFragments(rect);
}

RenderObject* RenderObject::columnSpannerPlaceholderForPreviousMultiColumnSet() const
{
    auto* box = dynamicDowncast<RenderBox>(*this);
    if (!box)
        return nullptr;
    if (CheckedPtr previousMultiColumnSet = dynamicDowncast<RenderMultiColumnSet>(previousSibling()); previousMultiColumnSet && !isRenderMultiColumnSet() && !isLegend()) {
        auto* enclosingMultiColumnFlow = previousMultiColumnSet->multiColumnFlow();
        return enclosingMultiColumnFlow ? enclosingMultiColumnFlow->findColumnSpannerPlaceholder(*box) : nullptr;
    }
    return nullptr;
}

bool RenderObject::isOutlineStyleAuto() const
{
    return style().outlineStyle() == OutlineStyle::Auto;
}

float RenderObject::usedStyleOutlineSize() const
{
    return usedStyle().outlineSize();
}

LayoutRect RenderObject::localBoundsForIntersection() const
{
    if (CheckedPtr renderBox = dynamicDowncast<RenderBox>(*this))
        return renderBox->borderBoundingBox();

    if (isInlineBox()) {
        Vector<LayoutRect> rects;
        boundingRects(rects, { });
        return unionRect(rects);
    }

    if (CheckedPtr renderLineBreak = dynamicDowncast<RenderLineBreak>(*this))
        return renderLineBreak->linesBoundingBox();

    if (auto* svgModelObject = dynamicDowncast<RenderSVGModelObject>(*this))
        return svgModelObject->borderBoxRectEquivalent();

    if (CheckedPtr legacySVGModelObject = dynamicDowncast<LegacyRenderSVGModelObject>(*this))
        return enclosingLayoutRect(legacySVGModelObject->strokeBoundingBox());

    return { };
}

static std::optional<LayoutRect> clippedRectInContentsSpace(const RenderObject& renderer, const LayoutRect& rect, const ClipRectAdjuster* clipRectAdjuster)
{
    auto rects = renderer.computeVisibleRectsInContainer({ rect }, protect(renderer.view()).ptr(), {
        .options = {
            VisibleRectContext::Option::UseEdgeInclusiveIntersection,
            VisibleRectContext::Option::ApplyCompositedClips,
            VisibleRectContext::Option::ApplyCompositedContainerScrolls
        },
        .scrollContainerClipRectAdjuster = clipRectAdjuster
    }, { });
    if (!rects)
        return std::nullopt;
    return rects->clippedOverflowRect;
}

// Given a rectangle in the coordinate space of rendererOrFrame, compute the visible
// rectangle in the content coordinate space of the root's (main frame) RenderView.
// This is done by computing the visible rectangle in the nearest frame, then its
// parent frame, ... up to the main frame.
//
// If rendererOrFrame is a:
// * Renderer: rect is in the coordinate space of the renderer.
// * Frame: rect is in the coordinate space of the frame's owner renderer.
//   This is only used in Site Isolation mode, when the frame is out-of-process
//   and its owner renderer is not available.
//
// clipRectAdjuster is given the chance to adjust each scroll container and frame
// viewport clip encountered along the way, from the innermost frame outwards.
static std::optional<LayoutRect> computeClippedRectInMainFrameContentCoordinates(const LayoutRect& rect, Variant<const RenderObject*, const Frame*> rendererOrFrame, NOESCAPE const ClipRectAdjuster& clipRectAdjuster)
{
    RefPtr<const Frame> enclosingFrame = WTF::visit(WTF::makeVisitor(
        [&] (const RenderObject* renderer) { return static_cast<const Frame*>(&renderer->frame()); },
        [&] (const Frame* frame) { return static_cast<const Frame*>(frame->tree().parent()); }
    ), rendererOrFrame);

    if (!enclosingFrame)
        return std::nullopt;

    RefPtr<const FrameView> enclosingFrameView = enclosingFrame->virtualView();
    ASSERT(enclosingFrameView);
    if (!enclosingFrameView)
        return std::nullopt;

    auto absoluteClippedRect = WTF::visit(WTF::makeVisitor(
        [&] (const RenderObject* renderer) {
            return clippedRectInContentsSpace(*renderer, rect, &clipRectAdjuster);
        },
        [&] (const Frame* frame) -> std::optional<LayoutRect> {
            // This rect is in coordinate space of parent frame. It doesn't give clipRectAdjuster
            // a chance to adjust the out-of-process frame's clips, since they aren't available here.
            auto visibleRectInParentFrame = enclosingFrameView->visibleRectOfChild(*frame);
            if (!visibleRectInParentFrame)
                return std::nullopt;

            // rect is in coordinate space of the frame's owner renderer,
            // it needs to be converted to parent frame's coordinate space first before intersecting.
            auto absoluteRect = LayoutRect { enclosingFrameView->childFrameOwnerToRootContentTransform(*frame).mapRect(rect) };
            if (!absoluteRect.edgeInclusiveIntersect(*visibleRectInParentFrame))
                return std::nullopt;

            return std::make_optional(absoluteRect);
    }), rendererOrFrame);

    if (!absoluteClippedRect)
        return std::nullopt;

    // Stop here if there are no more parent frames to traverse to.
    RefPtr enclosingFrameParent = enclosingFrame->parent();
    if (!enclosingFrameParent)
        return absoluteClippedRect;

    RefPtr enclosingFrameParentView = enclosingFrameParent->virtualView();
    if (!enclosingFrameParentView)
        return absoluteClippedRect;

    // The computed visible rect is in the coordinate space of enclosingFrame.
    // But only the iframe's viewport is visible, so clip by the iframe's viewport.

    // Compute the frame's viewport (this is in the coordinate space of enclosingFrame too.)
    auto frameRect = enclosingFrameView->layoutViewportRect();
    if (auto adjustedFrameRect = clipRectAdjuster(*enclosingFrame, frameRect))
        frameRect = *adjustedFrameRect;

    if (!absoluteClippedRect->edgeInclusiveIntersect(frameRect))
        return std::nullopt;

    // Then convert it to the view coordinate space of enclosingFrame.
    // This is now the visible portion in enclosingFrame's owner renderer's content box.
    absoluteClippedRect = LayoutRect { enclosingFrameView->contentsToView(*absoluteClippedRect) };

    if (RefPtr ownerRenderer = enclosingFrame->ownerRenderer()) {
        // Adjust for where the owner renderer places the frame.
        absoluteClippedRect->moveBy(ownerRenderer->widgetContentLocation());
        return computeClippedRectInMainFrameContentCoordinates(*absoluteClippedRect, ownerRenderer.get(), clipRectAdjuster);
    }

    absoluteClippedRect->moveBy(enclosingFrameParentView->childFrameOwnerContentBoxLocation(*enclosingFrame));
    return computeClippedRectInMainFrameContentCoordinates(*absoluteClippedRect, enclosingFrame.get(), clipRectAdjuster);
}

std::optional<LayoutRect> RenderObject::computeClippedRectInMainFrameContentCoordinates(const LayoutRect& localRect, NOESCAPE const ClipRectAdjuster& clipRectAdjuster) const
{
    if (isSkippedContent())
        return std::nullopt;

    return WebCore::computeClippedRectInMainFrameContentCoordinates(localRect, this, clipRectAdjuster);
}

#if ENABLE(TREE_DEBUGGING)

static void outputRenderTreeLegend(TextStream& stream)
{
    stream.nextLine();
    stream << "(B)lock/(I)nline Box/(A)tomic inline, (A)bsolute/Fi(X)ed/(R)elative/Stic(K)y, (F)loating, (O)verflow clip, Anon(Y)mous/(P)seudo, has(L)ayer, (C)omposited, Content-visibility:(H)idden/(A)uto, (S)kipped content, (M)odern/(L)egacy/Not(-)applicable layout, (+)Needs style recalc, (+)Needs layout";
    stream.nextLine();
}

void RenderObject::showNodeTreeForThis() const
{
    if (RefPtr node = this->node())
        node->showTreeForThis();
}

void RenderObject::showRenderTreeForThis() const
{
    CheckedPtr root = this;
    while (root->parent())
        root = root->parent();
    TextStream stream(TextStream::LineMode::MultipleLine, TextStream::Formatting::SVGStyleRect);
    outputRenderTreeLegend(stream);
    root->outputRenderSubTreeAndMark(stream, this, 1);
    SAFE_WTFLOGALWAYS("%s", makeUTF8CString(stream.release()));
}

void RenderObject::showSubtreeForThis() const
{
    TextStream stream(TextStream::LineMode::MultipleLine, TextStream::Formatting::SVGStyleRect);
    outputRenderTreeLegend(stream);
    outputRenderSubTreeAndMark(stream, this, 1);
    SAFE_WTFLOGALWAYS("%s", makeUTF8CString(stream.release()));
}

void RenderObject::showLineTreeForThis() const
{
    auto* blockFlow = dynamicDowncast<RenderBlockFlow>(*this);
    if (!blockFlow)
        return;
    TextStream stream(TextStream::LineMode::MultipleLine, TextStream::Formatting::SVGStyleRect);
    outputRenderTreeLegend(stream);
    outputRenderObject(stream, false, 1);
    blockFlow->outputLineTree(stream, 2);
    SAFE_WTFLOGALWAYS("%s", makeUTF8CString(stream.release()));
}

static const RenderFragmentedFlow* enclosingFragmentedFlowFromRenderer(const RenderObject* renderer)
{
    if (!renderer)
        return nullptr;

    if (renderer->fragmentedFlowState() == RenderObject::FragmentedFlowState::NotInsideFlow)
        return nullptr;

    if (auto* block = dynamicDowncast<RenderBlock>(*renderer))
        return block->cachedEnclosingFragmentedFlow();

    return nullptr;
}

void RenderObject::outputFragmentInformation(TextStream& stream) const
{
    if (CheckedPtr renderFlagmentedFlow = dynamicDowncast<RenderFragmentedFlow>(*this)) {
        auto fragmentContainers = renderFlagmentedFlow->renderFragmentContainerList();

        stream << " [fragment containers ";
        bool first = true;
        for (const auto& fragment : fragmentContainers) {
            if (!first)
                stream << ", ";
            first = false;
            stream << &fragment;
        }
        stream << "]";
    }

    CheckedPtr fragmentedFlow = enclosingFragmentedFlowFromRenderer(this);

    if (!fragmentedFlow) {
        // Only boxes have fragment range information.
        // Try to get the flow thread containing block information
        // from the containing block of this box.
        if (is<RenderBox>(*this))
            fragmentedFlow = enclosingFragmentedFlowFromRenderer(protect(containingBlock()).get());
    }

    if (!fragmentedFlow)
        return;

    auto* box = dynamicDowncast<RenderBox>(*this);
    if (!box)
        return;

    RenderFragmentContainer* startContainer = nullptr;
    RenderFragmentContainer* endContainer = nullptr;
    fragmentedFlow->getFragmentRangeForBox(*box, startContainer, endContainer);
    stream << " [spans fragment containers in flow " << fragmentedFlow.get() << " from " << startContainer << " to " << endContainer << "]";
}

void RenderObject::outputRenderObject(TextStream& stream, bool mark, int depth) const
{
    if (isNonReplacedAtomicInlineLevelBox())
        stream << "A";
    else if (isInline())
        stream << "I";
    else
        stream << "B";

    if (isPositioned()) {
        if (isRelativelyPositioned())
            stream << "R";
        else if (isStickilyPositioned())
            stream << "K";
        else if (isOutOfFlowPositioned()) {
            if (downcast<RenderElement>(*this).isAbsolutelyPositioned())
                stream << "A";
            else
                stream << "X";
        }
    } else
        stream << "-";

    stream << (isFloating() ? "F" : "-");

    stream << (hasNonVisibleOverflow() ? "O" : "-");

    if (isAnonymous())
        stream << "Y";
    else if (isPseudoElement())
        stream << "P";
    else
        stream << "-";

    stream << (hasLayer() ? "L" : "-");

    stream << (isComposited() ? "C" : "-");

    auto contentVisibility = style().contentVisibility();
    if (contentVisibility == ContentVisibility::Hidden)
        stream << "H";
    else if (contentVisibility == ContentVisibility::Auto)
        stream << "A";
    else
        stream << "-";

    stream << (isSkippedContent() ? "S" : "-");

    if (CheckedPtr renderBlock = dynamicDowncast<RenderBlock>(*this); renderBlock && renderBlock->createsNewFormattingContext()) {
        if (CheckedPtr blockBox = dynamicDowncast<RenderBlockFlow>(*renderBlock))
            stream << (blockBox->childrenInline() ? "M" : "L");
        else if (is<RenderFlexibleBox>(*renderBlock))
            stream << "M";
        else
            stream << "L";
    } else
        stream << "-";

    stream << " ";

    stream << (node() && node()->needsStyleRecalc() ? "+" : "-");

    stream << (needsLayout() ? "+" : "-");

    int printedCharacters = 0;
    if (mark) {
        stream << "*";
        ++printedCharacters;
    }

    while (++printedCharacters <= depth * 2)
        stream << " ";

    if (node())
        stream << node()->nodeName() << " ";

    ASCIILiteral name = renderName();
    StringView nameView { name };
    // FIXME: Renderer's name should not include property value listing.
    int pos = nameView.find('(');
    if (pos > 0)
        stream << nameView.left(pos - 1);
    else
        stream << nameView;

    if (style().pseudoElementType())
        stream << " (::" << *style().pseudoElementType() << ")";

    if (auto* renderBox = dynamicDowncast<RenderBox>(*this)) {
        FloatRect boxRect = renderBox->borderBoxRectInContainer();
        if (renderBox->isInFlowPositioned())
            boxRect.move(renderBox->offsetForInFlowPosition());
        stream << " " << boxRect;
    } else if (auto* renderSVGModelObject = dynamicDowncast<RenderSVGModelObject>(*this)) {
        ASSERT(!renderSVGModelObject->isInFlowPositioned());
        stream << " " << renderSVGModelObject->frameRectEquivalent();
    } else if (isInlineBox() && isInFlowPositioned()) {
        FloatSize inlineOffset = downcast<RenderBoxModelObject>(*this).offsetForInFlowPosition();
        stream << "  (" << inlineOffset.width() << ", " << inlineOffset.height() << ")";
    }

    stream << " renderer (" << this << ")";

    if (node())
        stream << " node (" << node() << ")";

    if (auto* renderText = dynamicDowncast<RenderText>(*this)) {
        auto value = renderText->text();
        stream << " length->(" << value.length() << ")";

        value = makeStringByReplacingAll(value, '\\', "\\\\"_s);
        value = makeStringByReplacingAll(value, '\n', "\\n"_s);

        const int maxPrintedLength = 80;
        if (value.length() > maxPrintedLength) {
            auto substring = StringView(value).left(maxPrintedLength);
            stream << " \"" << substring << "\"...";
        } else
            stream << " \"" << value << "\"";
    }

    if (auto* box = dynamicDowncast<RenderBox>(*this)) {
        if (box->hasRenderOverflow()) {
            auto layoutOverflow = box->layoutOverflowRect();
            stream << " (layout overflow " << layoutOverflow.x() << "," << layoutOverflow.y() << " " << layoutOverflow.width() << "x" << layoutOverflow.height() << ")";
            
            if (box->hasVisualOverflow()) {
                auto visualOverflow = box->visualOverflowRect();
                stream << " (visual overflow " << visualOverflow.x() << "," << visualOverflow.y() << " " << visualOverflow.width() << "x" << visualOverflow.height() << ")";
            }
        }
    }

    if (auto* renderSVGModelObject = dynamicDowncast<RenderSVGModelObject>(*this)) {
        if (renderSVGModelObject->hasVisualOverflow()) {
            auto visualOverflow = renderSVGModelObject->visualOverflowRectEquivalent();
            stream << " (visual overflow " << visualOverflow.x() << "," << visualOverflow.y() << " " << visualOverflow.width() << "x" << visualOverflow.height() << ")";
        }
    }

    if (auto* multicolSet = dynamicDowncast<RenderMultiColumnSet>(*this))
        stream << " (column count " << multicolSet->computedColumnCount() << ", size " << multicolSet->computedColumnWidth() << "x" << multicolSet->computedColumnHeight() << ", gap " << multicolSet->columnGap() << ")";

    outputFragmentInformation(stream);

    if (needsLayout()) {
        stream << " layout->";
        if (selfNeedsLayout())
            stream << "[self]";
        if (normalChildNeedsLayout())
            stream << "[normal child]";
        if (outOfFlowChildNeedsLayout())
            stream << "[out-of-flow child]";
        if (needsSimplifiedNormalFlowLayout())
            stream << "[simplified]";
        if (needsOutOfFlowMovementLayout())
            stream << "[out-of-flow movement]";
        if (outOfFlowChildNeedsStaticPositionLayout())
            stream << "[out of flow child needs parent layout]";
    }

    if (RefPtr element = dynamicDowncast<Element>(node()))
        stream << element->attributesForDescription();

    stream.nextLine();
}

void RenderObject::outputRenderSubTreeAndMark(TextStream& stream, const RenderObject* markedObject, int depth) const
{
    outputRenderObject(stream, markedObject == this, depth);

    if (auto* blockFlow = dynamicDowncast<RenderBlockFlow>(*this)) {
        blockFlow->outputFloatingObjects(stream, depth + 1);
        blockFlow->outputLineTree(stream, depth + 1);
    }

    for (CheckedPtr child = firstChildSlow(); child; child = child->nextSibling())
        child->outputRenderSubTreeAndMark(stream, markedObject, depth + 1);
}

#endif // NDEBUG

FloatPoint RenderObject::localToAbsolute(const FloatPoint& localPoint, OptionSet<MapCoordinatesMode> mode, bool* wasFixed) const
{
    TransformState transformState(TransformState::ApplyTransformDirection, localPoint);
    mapLocalToContainer(nullptr, transformState, mode | MapCoordinatesMode::ApplyContainerFlip, wasFixed);

    return transformState.mappedPoint();
}

// https://drafts.csswg.org/css-view-transitions-1/#capture-old-state-algorithm
// "a <transform-function> that would map element’s border box from the snapshot containing block origin to its current visual position."
TransformState RenderObject::viewTransitionTransform() const
{
    TransformState transformState(TransformState::ApplyTransformDirection, FloatPoint { });
    OptionSet<MapCoordinatesMode> mode { MapCoordinatesMode::UseTransforms, MapCoordinatesMode::ApplyContainerFlip };
    mapLocalToContainer(nullptr, transformState, mode, nullptr);
    return transformState;
}

// FIXME: Should this exist? It is lossy but not obvious when called.
FloatPoint RenderObject::absoluteToLocal(const DoublePoint& containerPoint, OptionSet<MapCoordinatesMode> mode) const
{
    TransformState transformState(TransformState::UnapplyInverseTransformDirection, FloatPoint(containerPoint));
    mapAbsoluteToLocalPoint(mode, transformState);

    return transformState.mappedPoint();
}

FloatQuad RenderObject::absoluteToLocalQuad(const FloatQuad& quad, OptionSet<MapCoordinatesMode> mode) const
{
    TransformState transformState(TransformState::UnapplyInverseTransformDirection, quad.boundingBox().center(), quad);
    mapAbsoluteToLocalPoint(mode, transformState);
    return transformState.mappedQuad();
}

void RenderObject::runMapLocalToContainer(const RenderLayerModelObject* ancestorContainer, TransformState& transformState, OptionSet<MapCoordinatesMode> mode, bool* wasFixed) const
{
    int8_t wasFixedState = mapLocalToContainerBody(ancestorContainer, TransformStateView(transformState), mode);
    if (wasFixed && wasFixedState >= 0)
        *wasFixed = static_cast<bool>(wasFixedState);
}

void RenderObject::mapLocalToContainer(const RenderLayerModelObject* ancestorContainer, TransformState& transformState, OptionSet<MapCoordinatesMode> mode, bool* wasFixed) const
{
    runMapLocalToContainer(ancestorContainer, transformState, mode, wasFixed);
}

void RenderObject::runMapAbsoluteToLocalPoint(OptionSet<MapCoordinatesMode> mode, TransformState& transformState) const
{
    mapAbsoluteToLocalPointBody(mode, TransformStateView(transformState));
}

void RenderObject::mapAbsoluteToLocalPoint(OptionSet<MapCoordinatesMode> mode, TransformState& transformState) const
{
    runMapAbsoluteToLocalPoint(mode, transformState);
}

void RenderObject::getTransformFromContainer(const LayoutSize& offsetInContainer, TransformationMatrix& transform) const
{
    transform = computeTransformFromContainer(offsetInContainer);
}

void RenderObject::pushOntoTransformState(TransformState& transformState, OptionSet<MapCoordinatesMode> mode, const RenderLayerModelObject* repaintContainer, const RenderElement* container, const LayoutSize& offsetInContainer, bool containerSkipped) const
{
    pushOntoTransformStateBody(TransformStateView(transformState), mode, repaintContainer, container, offsetInContainer, containerSkipped);
}

FloatQuad RenderObject::localToContainerQuad(const FloatQuad& localQuad, const RenderLayerModelObject* container, OptionSet<MapCoordinatesMode> mode, bool* wasFixed) const
{
    // Track the point at the center of the quad's bounding box. As mapLocalToContainer() calls offsetFromContainer(),
    // it will use that point as the reference point to decide which column's transform to apply in multiple-column blocks.
    TransformState transformState(TransformState::ApplyTransformDirection, localQuad.boundingBox().center(), localQuad);
    mapLocalToContainer(container, transformState, mode | MapCoordinatesMode::ApplyContainerFlip, wasFixed);

    return transformState.mappedQuad();
}

FloatPoint RenderObject::localToContainerPoint(const FloatPoint& localPoint, const RenderLayerModelObject* container, OptionSet<MapCoordinatesMode> mode, bool* wasFixed) const
{
    TransformState transformState(TransformState::ApplyTransformDirection, localPoint);
    mapLocalToContainer(container, transformState, mode | MapCoordinatesMode::ApplyContainerFlip, wasFixed);

    return transformState.mappedPoint();
}

LayoutSize RenderObject::offsetFromContainer(const RenderElement& container, const LayoutPoint& point, bool* offsetDependsOnPoint) const
{
    if (offsetDependsOnPoint)
        *offsetDependsOnPoint = is<RenderFragmentedFlow>(container);
    return offsetFromContainerBody(container, point);
}

HostWindow* RenderObject::hostWindow() const
{
    return view().frameView().root() ? protect(view().frameView().root())->hostWindow() : nullptr;
}

RenderElement* RenderObject::container() const
{
    return downcast<RenderElement>(containerImpl().renderer());
}

RenderElement* RenderObject::container(const RenderLayerModelObject* repaintContainer, bool& repaintContainerSkipped) const
{
    auto result = containerWithRepaintContainerImpl(repaintContainer);
    repaintContainerSkipped = result.flag;
    return downcast<RenderElement>(result.renderer());
}

void RenderObject::willBeDestroyed()
{
    ASSERT(!m_parent);
    ASSERT(renderTreeBeingDestroyed() || !is<RenderElement>(*this) || !view().frameView().hasSlowRepaintObject(downcast<RenderElement>(*this)));

    if (SUPPRESS_UNCOUNTED_ARG CheckedPtr cache = document().existingAXObjectCache())
        cache->remove(*this);

    setCapturedInViewTransition(false);

    if (RefPtr node = this->node()) {
        ASSERT(!node->renderer() || node->renderer() == this);
        if (node->renderer() == this)
            node->setRenderer(nullptr);
    }

    view().willDestroyRenderer();

    removeRareData();
}

void RenderObject::insertedIntoTree()
{
#if ENABLE(AX_CUSTOM_COLOR_MODE)
    AXCustomColorSVGClassifier::invalidateCharacteristics(*this);
#endif
}

void RenderObject::willBeRemovedFromTree()
{
    // FIXME: We should ASSERT(isRooted()) but we have some out-of-order removals which would need to be fixed first.
    // Update cached boundaries in SVG renderers, if a child is removed.
    parent()->invalidateCachedBoundaries();

#if ENABLE(AX_CUSTOM_COLOR_MODE)
    AXCustomColorSVGClassifier::invalidateCharacteristics(*this);
#endif
}

float RenderObject::evaluatedPerspectiveIfPresent() const
{
    CheckedRef style = this->style();
    if (style->perspective().isNone())
        return 0;
    return Style::evaluate<float>(style->perspective(), style->usedZoomForLength());
}

bool RenderObject::isSelectionStartOrEnd() const
{
    return view().selection().start() == this || view().selection().end() == this;
}

void RenderObject::notifyViewTransitionCapturedElementIfNeeded()
{
    if (CheckedPtr layerModelRenderer = dynamicDowncast<RenderLayerModelObject>(this)) {
        if (RefPtr activeViewTransition = document().activeViewTransition()) {
            if (CheckedPtr viewTransitionCapture = activeViewTransition->viewTransitionNewPseudoForCapturedElement(*layerModelRenderer)) {
                if (viewTransitionCapture->hasLayer())
                    viewTransitionCapture->layer()->setNeedsCompositingLayerConnection();
            }
        }
    }
}

bool RenderObject::useDarkAppearance() const
{
    return protect(document())->useDarkAppearance(&style());
}

OptionSet<StyleColorOptions> RenderObject::styleColorOptions(StyleColorOptionsPurpose purpose) const
{
    return protect(document())->styleColorOptions(&style(), purpose);
}

void RenderObject::setRareDataBooleanFlag(uint8_t which, bool value)
{
    switch (which) {
    case 0:
        ensureRareData().contentLogicalWidthsInvalidationIsMarkOnlyThis = value;
        break;
    case 1:
        if (value || hasRareData())
            ensureRareData().hasReflection = value;
        break;
    case 2:
        if (value || hasRareData())
            ensureRareData().hasOutlineAutoAncestor = value;
        break;
    case 3:
        ensureRareData().isYouTubeReplacement = value;
        break;
    default:
        ASSERT_NOT_REACHED();
        break;
    }
}

bool RenderObject::isOutsideListMarker() const
{
    // An inside marker is an inline box, so a block with the ::marker style can only be an outside one.
    CheckedPtr blockFlow = dynamicDowncast<RenderBlockFlow>(*this);
    return blockFlow && blockFlow->style().isListMarkerStyle();
}

void RenderObject::destroy()
{
    RELEASE_ASSERT(!m_parent);
    RELEASE_ASSERT(!m_next);
    RELEASE_ASSERT(!m_previous);
    RELEASE_ASSERT(!m_stateBitfields.hasFlag(StateFlag::BeingDestroyed));

    setIsBeingDestroyed();

    willBeDestroyed();

    if (auto* widgetRenderer = dynamicDowncast<RenderWidget>(*this)) {
        widgetRenderer->deref();
        return;
    }
    delete this;
}

Position RenderObject::positionForPoint(const LayoutPoint& point, HitTestSource source)
{
    return positionForPoint(point, source, nullptr).position();
}

PositionWithAffinity RenderObject::positionForPoint(const LayoutPoint&, HitTestSource, const RenderFragmentContainer*)
{
    return createPositionWithAffinity(caretMinOffset(), Affinity::Downstream);
}

VisiblePosition RenderObject::visiblePositionForPoint(const LayoutPoint& point, HitTestSource source, AllowUserSelectNone allowUserSelectNone)
{
    auto positionWithAffinity = positionForPoint(point, source, nullptr);
    return VisiblePosition(positionWithAffinity.position(), positionWithAffinity.affinity(), allowUserSelectNone);
}

bool RenderObject::hitTest(const HitTestRequest& request, HitTestResult& result, const HitTestLocation& locationInContainer, const LayoutPoint& accumulatedOffset, HitTestFilter hitTestFilter)
{
    bool inside = false;
    if (hitTestFilter != HitTestFilter::Self) {
        // First test the foreground layer (lines and inlines).
        inside = nodeAtPoint(request, result, locationInContainer, accumulatedOffset, HitTestAction::Foreground);

        // Test floats next.
        if (!inside)
            inside = nodeAtPoint(request, result, locationInContainer, accumulatedOffset, HitTestAction::Float);

        // Finally test to see if the mouse is in the background (within a child block's background).
        if (!inside)
            inside = nodeAtPoint(request, result, locationInContainer, accumulatedOffset, HitTestAction::ChildBlockBackgrounds);
    }

    // See if the mouse is inside us but not any of our descendants
    if (hitTestFilter != HitTestFilter::Descendants && !inside)
        inside = nodeAtPoint(request, result, locationInContainer, accumulatedOffset, HitTestAction::BlockBackground);

    return inside;
}

Node* RenderObject::nodeForHitTest() const
{
    auto* node = this->node();
    // If we hit the anonymous renderers inside generated content we should
    // actually hit the generated content so walk up to the PseudoElement.
    // A marker has no element of its own, so hitting it or its content is hitting the list item.
    if (!node && (isOutsideListMarker() || (parent() && (parent()->isBeforeOrAfterContent() || parent()->style().isListMarkerStyle())))) {
        for (auto* renderer = parent(); renderer && !node; renderer = renderer->parent())
            node = renderer->element();
    }
    return node;
}

void RenderObject::updateHitTestResult(HitTestResult& result, const LayoutPoint& point) const
{
    if (result.innerNode())
        return;

    if (RefPtr node = nodeForHitTest()) {
        result.setInnerNode(node.get());
        if (!result.innerNonSharedNode())
            result.setInnerNonSharedNode(node.get());
        // Text in generated content like ::before or ::marker reports the pseudo-element of its parent.
        result.setPseudoElementIdentifier((isRenderText() ? parent()->style() : style()).pseudoElementIdentifier());
        result.setLocalPoint(point);
    }
}

bool RenderObject::nodeAtPoint(const HitTestRequest&, HitTestResult&, const HitTestLocation& /*locationInContainer*/, const LayoutPoint& /*accumulatedOffset*/, HitTestAction)
{
    return false;
}

PositionWithAffinity RenderObject::createPositionWithAffinity(int offset, Affinity affinity) const
{
    // If this is a non-anonymous renderer in an editable area, then it's simple.
    if (RefPtr node = nonPseudoNode()) {
        if (!node->hasEditableStyle()) {
            // If it can be found, we prefer a visually equivalent position that is editable. 
            Position position = makeDeprecatedLegacyPosition(node.get(), convertOffsetInTextFragmentToNodeOffset(*this, offset));
            Position candidate = position.downstream(EditingBoundaryCrossingRule::CanCross);
            if (protect(candidate.deprecatedNode())->hasEditableStyle())
                return PositionWithAffinity(candidate, affinity);
            candidate = position.upstream(EditingBoundaryCrossingRule::CanCross);
            if (protect(candidate.deprecatedNode())->hasEditableStyle())
                return PositionWithAffinity(candidate, affinity);
        }
        // FIXME: Eliminate legacy editing positions
        return PositionWithAffinity(makeDeprecatedLegacyPosition(node.get(), convertOffsetInTextFragmentToNodeOffset(*this, offset)), affinity);
    }

    // We don't want to cross the boundary between editable and non-editable
    // regions of the document, but that is either impossible or at least
    // extremely unlikely in any normal case because we stop as soon as we
    // find a single non-anonymous renderer.

    // Find a nearby non-anonymous renderer.
    CheckedPtr child = this;
    while (CheckedPtr parent = child->parent()) {
        // Find non-anonymous content after.
        CheckedPtr renderer = child;
        while ((renderer = renderer->nextInPreOrder(parent.get()))) {
            if (RefPtr node = renderer->nonPseudoNode())
                return PositionWithAffinity(firstPositionInOrBeforeNode(node.get()));
        }

        // Find non-anonymous content before.
        renderer = child;
        while ((renderer = renderer->previousInPreOrder())) {
            if (renderer == parent)
                break;
            if (RefPtr node = renderer->nonPseudoNode())
                return PositionWithAffinity(lastPositionInOrAfterNode(node.get()));
        }

        // Use the parent itself unless it too is anonymous.
        if (RefPtr element = parent->nonPseudoElement())
            return PositionWithAffinity(firstPositionInOrBeforeNode(element.get()));

        // Repeat at the next level up.
        child = WTF::move(parent);
    }

    // Everything was anonymous. Give up.
    return PositionWithAffinity();
}

PositionWithAffinity RenderObject::createPositionWithAffinity(const Position& position) const
{
    if (position.isNotNull())
        return PositionWithAffinity(position);

    ASSERT(!node());
    return createPositionWithAffinity(0, Affinity::Downstream);
}

CursorDirective RenderObject::getCursor(const LayoutPoint&, Cursor&) const
{
    return CursorDirective::SetBasedOnStyle;
}

void RenderObject::setSelectionState(HighlightState state)
{
    m_stateBitfields.setSelectionState(state);
}

FloatRect RenderObject::objectBoundingBox() const
{
    ASSERT_NOT_REACHED();
    return FloatRect();
}

FloatRect RenderObject::strokeBoundingBox() const
{
    ASSERT_NOT_REACHED();
    return FloatRect();
}

FloatRect RenderObject::repaintRectInLocalCoordinates(RepaintRectCalculation) const
{
    ASSERT_NOT_REACHED();
    return FloatRect();
}

FloatRect RenderObject::decoratedBoundingBox() const
{
    ASSERT_NOT_REACHED();
    return { };
}

AffineTransform RenderObject::localTransform() const
{
    return AffineTransform();
}

const AffineTransform& RenderObject::localToParentTransform() const
{
    return identity;
}

bool RenderObject::nodeAtFloatPoint(const HitTestRequest&, HitTestResult&, const FloatPoint&, HitTestAction)
{
    ASSERT_NOT_REACHED();
    return false;
}

RenderFragmentedFlow* RenderObject::locateEnclosingFragmentedFlow() const
{
    CheckedPtr containingBlock = this->containingBlock();
    return containingBlock ? containingBlock->enclosingFragmentedFlow() : nullptr;
}

RenderObject::RareDataMap& RenderObject::rareDataMap()
{
    static NeverDestroyed<RareDataMap> map;
    return map;
}

const RenderObject::RenderObjectRareData& RenderObject::rareData() const
{
    ASSERT(hasRareData());
    return *rareDataMap().get(*this);
}

RenderObject::RenderObjectRareData& RenderObject::ensureRareData()
{
    m_stateBitfields.setFlag(StateFlag::HasRareData);
    return *rareDataMap().ensure(*this, [] { return makeUnique<RenderObjectRareData>(); }).iterator->value;
}

void RenderObject::removeRareData()
{
    if (!hasRareData())
        return;
    rareDataMap().remove(*this);
    m_stateBitfields.clearFlag(StateFlag::HasRareData);
}

RenderObject::RenderObjectRareData::RenderObjectRareData() = default;
RenderObject::RenderObjectRareData::~RenderObjectRareData() = default;

Vector<FloatQuad> RenderObject::absoluteTextQuads(const SimpleRange& range, OptionSet<RenderObject::BoundingRectBehavior> behavior)
{
    Vector<FloatQuad> quads;
    for (Ref node : intersectingNodes(range)) {
        CheckedPtr renderer = node->renderer();
        if (!renderer)
            continue;
        if (CheckedPtr lineBreakRenderer = dynamicDowncast<RenderLineBreak>(*renderer); lineBreakRenderer && lineBreakRenderer->isBR())
            lineBreakRenderer->absoluteQuads(quads);
        else if (CheckedPtr renderText = dynamicDowncast<RenderText>(*renderer)) {
            auto offsetRange = characterDataOffsetRange(range, downcast<CharacterData>(node.get()));
            quads.appendVector(renderText->absoluteQuadsForRange(offsetRange.start, offsetRange.end, behavior));
        }
    }
    return quads;
}

static Vector<FloatRect> absoluteRectsForRangeInText(const SimpleRange& range, Text& node, OptionSet<RenderObject::BoundingRectBehavior> behavior)
{
    CheckedPtr renderer = node.renderer();
    if (!renderer)
        return { };

    auto offsetRange = characterDataOffsetRange(range, node);
    // Move to surrogate pair start for Range start and past surrogate pair end for Range end in case the trailing surrogate is indexed.
    if (offsetRange.start < node.data().length() && offsetRange.start && U16_IS_TRAIL(node.data()[offsetRange.start]) && U16_IS_LEAD(node.data()[offsetRange.start - 1]))
        offsetRange.start--;
    if (offsetRange.end < node.data().length() && offsetRange.end && U16_IS_TRAIL(node.data()[offsetRange.end]) && U16_IS_LEAD(node.data()[offsetRange.end - 1]))
        offsetRange.end++;

    Vector<FloatQuad> textQuads;
    auto handleFirstLetterQuads = [&] {
        CheckedPtr textFragmentWithRemainingTextAfterFirstLetter = dynamicDowncast<RenderTextFragment>(*renderer);
        if (!textFragmentWithRemainingTextAfterFirstLetter || !textFragmentWithRemainingTextAfterFirstLetter->firstLetter())
            return false;

        auto remainingTextStart = textFragmentWithRemainingTextAfterFirstLetter->start();
        if (offsetRange.start < remainingTextStart) {
            if (CheckedPtr firstLetterRenderer = dynamicDowncast<RenderText>(textFragmentWithRemainingTextAfterFirstLetter->firstLetter()->firstChild())) {
                auto firstLetterEnd = std::min(offsetRange.end, remainingTextStart);
                textQuads.appendVector(firstLetterRenderer->absoluteQuadsForRange(offsetRange.start, firstLetterEnd, behavior));
            }
            offsetRange.start = 0;
            offsetRange.end = offsetRange.end > remainingTextStart ? offsetRange.end - remainingTextStart : 0;
            return true;
        }

        ASSERT(offsetRange.start >= remainingTextStart);
        ASSERT(offsetRange.end >= remainingTextStart);
        offsetRange.start -= remainingTextStart;
        offsetRange.end -= remainingTextStart;
        return true;
    };

    auto hasFirstLetter = handleFirstLetterQuads();
    if (!hasFirstLetter || offsetRange.start < offsetRange.end)
        textQuads.appendVector(renderer->absoluteQuadsForRange(offsetRange.start, offsetRange.end, behavior));

    if (behavior.contains(RenderObject::BoundingRectBehavior::RespectClipping)) {
        auto absoluteClippedOverflowRect = renderer->absoluteClippedOverflowRectForRepaint();
        return WTF::compactMap(textQuads, [&](auto& quad) -> std::optional<FloatRect> {
            auto clippedRect = intersection(quad.boundingBox(), absoluteClippedOverflowRect);
            if (!clippedRect.isEmpty())
                return clippedRect;
            return std::nullopt;
        });
    }

    return boundingBoxes(textQuads);
}

// FIXME: This should return Vector<FloatRect> like the other similar functions.
// FIXME: Find a way to share with absoluteTextQuads rather than repeating so much of the logic from that function.
Vector<IntRect> RenderObject::absoluteTextRects(const SimpleRange& range, OptionSet<BoundingRectBehavior> behavior)
{
    ASSERT(!behavior.contains(BoundingRectBehavior::UseVisibleBounds));
    ASSERT(!behavior.contains(BoundingRectBehavior::IgnoreTinyRects));
    Vector<LayoutRect> rects;
    for (Ref node : intersectingNodes(range)) {
        CheckedPtr renderer = node->renderer();
        if (CheckedPtr lineBreakRenderer = dynamicDowncast<RenderLineBreak>(renderer); lineBreakRenderer && lineBreakRenderer->isBR())
            lineBreakRenderer->boundingRects(rects, flooredLayoutPoint(renderer->localToAbsolute()));
        else if (RefPtr textNode = dynamicDowncast<Text>(node)) {
            for (auto& rect : absoluteRectsForRangeInText(range, *textNode, behavior))
                rects.append(LayoutRect { rect });
        }
    }

    return WTF::map(rects, [](auto& layoutRect) {
        return enclosingIntRect(layoutRect);
    });
}

static RefPtr<Node> nodeAfter(const BoundaryPoint& point)
{
    if (auto* node = point.container->traverseToChildAt(point.offset + 1))
        return node;
    return point.container.ptr();
}

enum class CoordinateSpace { Client, Absolute };

enum class TextOnly : bool { No, Yes };

static Vector<FloatRect> borderAndTextRects(const SimpleRange& range, CoordinateSpace space, OptionSet<RenderObject::BoundingRectBehavior> behavior, TextOnly textOnly = TextOnly::No)
{
    Vector<FloatRect> rects;

    protect(range.start.document())->updateLayoutIgnorePendingStylesheets();

    bool useVisibleBounds = behavior.contains(RenderObject::BoundingRectBehavior::UseVisibleBounds);

    HashSet<Ref<Element>> selectedElementsSet;
    for (Ref node : intersectingNodesWithDeprecatedZeroOffsetStartQuirk(range)) {
        if (RefPtr element = dynamicDowncast<Element>(WTF::move(node)))
            selectedElementsSet.add(element.releaseNonNull());
    }

    // Don't include elements at the end of the range that are only partially selected.
    // FIXME: What about the start of the range? The asymmetry here does not make sense. Seems likely this logic is not quite right in other respects, too.
    if (RefPtr lastNode = nodeAfter(range.end)) {
        for (CheckedRef ancestor : lineageOfType<Element>(*lastNode))
            selectedElementsSet.remove(ancestor);
    }

    for (Ref node : intersectingNodesWithDeprecatedZeroOffsetStartQuirk(range)) {
        RefPtr element = dynamicDowncast<Element>(node);
        if (textOnly == TextOnly::No && element && selectedElementsSet.contains(element.get()) && (useVisibleBounds || !node->parentElement() || !selectedElementsSet.contains(node->parentElement()))) {
            if (CheckedPtr renderer = element->renderBoxModelObject()) {
                if (useVisibleBounds) {
                    auto rootClippedBounds = renderer->computeClippedRectInContentCoordinates(renderer->borderBoundingBox());
                    if (!rootClippedBounds)
                        continue;
                    auto snappedBounds = snapRectToDevicePixels(*rootClippedBounds, node->document().deviceScaleFactor());
                    if (space == CoordinateSpace::Client)
                        protect(node->document())->convertAbsoluteToClientRect(snappedBounds, protect(renderer->style()));
                    rects.append(snappedBounds);
                    continue;
                }

                Vector<FloatQuad> elementQuads;
                renderer->absoluteQuads(elementQuads);
                if (space == CoordinateSpace::Client)
                    protect(node->document())->convertAbsoluteToClientQuads(elementQuads, protect(renderer->style()));
                rects.appendVector(boundingBoxes(elementQuads));
            }
        } else if (RefPtr textNode = dynamicDowncast<Text>(node)) {
            if (CheckedPtr renderer = textNode->renderer()) {
                auto clippedRects = absoluteRectsForRangeInText(range, *textNode, behavior);
                if (space == CoordinateSpace::Client)
                    protect(node->document())->convertAbsoluteToClientRects(clippedRects, protect(renderer->style()));
                rects.appendVector(clippedRects);
            }
        }
    }

    if (behavior.contains(RenderObject::BoundingRectBehavior::IgnoreTinyRects)) {
        rects.removeAllMatching([&] (const FloatRect& rect) -> bool {
            return rect.area() <= 1;
        });
    }

    return rects;
}

Vector<FloatRect> RenderObject::absoluteBorderAndTextRects(const SimpleRange& range, OptionSet<BoundingRectBehavior> behavior)
{
    return borderAndTextRects(range, CoordinateSpace::Absolute, behavior);
}

Vector<FloatRect> RenderObject::clientBorderAndTextRects(const SimpleRange& range)
{
    return borderAndTextRects(range, CoordinateSpace::Client, { });
}

Vector<FloatRect> RenderObject::clientTextRects(const SimpleRange& range)
{
    return borderAndTextRects(range, CoordinateSpace::Client, { }, TextOnly::Yes);
}

ScrollAnchoringController* RenderObject::searchParentChainForScrollAnchoringController(const RenderObject& renderer)
{
    if (renderer.hasLayer()) {
        if (auto* scrollableArea = downcast<RenderLayerModelObject>(renderer).layer()->scrollableArea()) {
            auto* controller = scrollableArea->scrollAnchoringController();
            if (controller && controller->hasAnchorElement())
                return controller;
        }
    }
    for (CheckedPtr enclosingLayer = renderer.enclosingLayer(); enclosingLayer; enclosingLayer = enclosingLayer->parent()) {
        if (RenderLayerScrollableArea* scrollableArea = enclosingLayer->scrollableArea()) {
            auto* controller = scrollableArea->scrollAnchoringController();
            if (controller && controller->hasAnchorElement())
                return controller;
        }
    }
    return protect(renderer.view().frameView())->scrollAnchoringController();
}

void RenderObject::RepaintRects::transform(const TransformationMatrix& matrix)
{
    clippedOverflowRect = matrix.mapRect(clippedOverflowRect);
    if (outlineBoundsRect)
        *outlineBoundsRect = matrix.mapRect(*outlineBoundsRect);
}

void RenderObject::RepaintRects::transform(const TransformationMatrix& matrix, float deviceScaleFactor)
{
    bool identicalRects = outlineBoundsRect && *outlineBoundsRect == clippedOverflowRect;
    clippedOverflowRect = LayoutRect(encloseRectToDevicePixels(matrix.mapRect(clippedOverflowRect), deviceScaleFactor));
    if (identicalRects)
        *outlineBoundsRect = clippedOverflowRect;
    else if (outlineBoundsRect)
        *outlineBoundsRect = LayoutRect(encloseRectToDevicePixels(matrix.mapRect(*outlineBoundsRect), deviceScaleFactor));
}

NODELETE static bool intervalsSufficientlyOverlap(int startA, int endA, int startB, int endB)
{
    if (endA <= startA || endB <= startB)
        return false;

    const float sufficientOverlap = .75;

    int lengthA = endA - startA;
    int lengthB = endB - startB;

    int maxStart = std::max(startA, startB);
    int minEnd = std::min(endA, endB);

    if (maxStart > minEnd)
        return false;

    return minEnd - maxStart >= sufficientOverlap * std::min(lengthA, lengthB);
}

static inline void adjustLineHeightOfSelectionGeometries(Vector<SelectionGeometry>& geometries, size_t numberOfGeometries, int lineNumber, int lineTop, int lineHeight)
{
    ASSERT(geometries.size() >= numberOfGeometries);
    for (size_t i = numberOfGeometries; i; ) {
        --i;
        if (geometries[i].lineNumber())
            break;
        if (geometries[i].behavior() == SelectionRenderingBehavior::UseIndividualQuads)
            continue;
        geometries[i].setLineNumber(lineNumber);
        geometries[i].setLogicalTop(lineTop);
        geometries[i].setLogicalHeight(lineHeight);
    }
}

static SelectionGeometry coalesceSelectionGeometries(const SelectionGeometry& original, const SelectionGeometry& previous)
{
    SelectionGeometry result({ unionRect(previous.rect(), original.rect()) }, SelectionRenderingBehavior::CoalesceBoundingRects, original.isHorizontal(), original.pageNumber());
    result.setDirection(original.containsStart() || original.containsEnd() ? original.direction() : previous.direction());
    result.setContainsStart(previous.containsStart() || original.containsStart());
    result.setContainsEnd(previous.containsEnd() || original.containsEnd());
    result.setIsFirstOnLine(previous.isFirstOnLine() || original.isFirstOnLine());
    result.setIsLastOnLine(previous.isLastOnLine() || original.isLastOnLine());
    return result;
}

Vector<SelectionGeometry> RenderObject::collectSelectionGeometriesWithoutUnionInteriorLines(const SimpleRange& range)
{
    return collectSelectionGeometriesInternal(range).geometries;
}

#if PLATFORM(IOS_FAMILY)
static bool areOnSameLine(const SelectionGeometry& a, const SelectionGeometry& b)
{
    if (a.lineNumber() && a.lineNumber() == b.lineNumber())
        return true;

    auto quadA = a.quad();
    auto quadB = b.quad();
    return FloatQuad { quadA.p1(), quadA.p2(), quadB.p2(), quadB.p1() }.isEmpty()
        && FloatQuad { quadA.p4(), quadA.p3(), quadB.p3(), quadB.p4() }.isEmpty();
}
#endif // PLATFORM(IOS_FAMILY)

static bool usesVisuallyContiguousBidiTextSelection(const SimpleRange& range)
{
#if !PLATFORM(IOS_FAMILY)
    UNUSED_PARAM(range);
    return false;
#else
    return protect(range.startContainer().document())->settings().visuallyContiguousBidiTextSelectionEnabled();
#endif
}

struct SelectionEndpointDirections {
    TextDirection firstLine { TextDirection::LTR };
    TextDirection lastLine { TextDirection::LTR };
    bool isSingleLine { false };
};

static SelectionEndpointDirections computeSelectionEndpointDirections(const SimpleRange& range)
{
    auto [start, end] = positionsForRange(range);
    if (inSameLine(start, end)) {
        auto direction = primaryDirectionForSingleLineRange(start, end);
        return { direction, direction, true };
    }
    return { start.primaryDirection(), end.primaryDirection(), false };
}

static void makeBidiSelectionVisuallyContiguousIfNeeded(const SelectionEndpointDirections directions, const SimpleRange& range, Vector<SelectionGeometry>& geometries)
{
#if !PLATFORM(IOS_FAMILY)
    UNUSED_PARAM(directions);
    UNUSED_PARAM(range);
    UNUSED_PARAM(geometries);
#else
    if (!protect(protect(range.startContainer().document())->editor())->shouldDrawVisuallyContiguousBidiSelection())
        return;

    FloatPoint selectionStartTop;
    FloatPoint selectionStartBottom;
    FloatPoint selectionEndTop;
    FloatPoint selectionEndBottom;

    auto [start, end] = positionsForRange(range);
    bool flipEndpointsAtStart = false;
    bool flipEndpointsAtEnd = false;

    auto anyGeometryHasSameDirectionAsLine = [&](TextDirection direction) {
        return geometries.containsIf([direction](auto& geometry) {
            return geometry.direction() == direction;
        });
    };

    auto atVisualBoundaryOfBidiRun = [](const Position& position) {
        RenderedPosition renderedPosition { position };
        return renderedPosition.atLeftBoundaryOfBidiRun() || renderedPosition.atRightBoundaryOfBidiRun();
    };

    if (geometries.size() > 1 && directions.isSingleLine && !anyGeometryHasSameDirectionAsLine(directions.firstLine)) {
        flipEndpointsAtStart = atVisualBoundaryOfBidiRun(start);
        flipEndpointsAtEnd = atVisualBoundaryOfBidiRun(end);
    }

    std::optional<SelectionGeometry> startGeometry;
    std::optional<SelectionGeometry> endGeometry;
    for (auto& geometry : geometries) {
        if (!geometry.isHorizontal())
            return;

        bool isRightToLeft = geometry.direction() == TextDirection::RTL;
        if (geometry.containsStart()) {
            selectionStartTop = flipEndpointsAtStart == isRightToLeft ? geometry.quad().p1() : geometry.quad().p2();
            selectionStartBottom = flipEndpointsAtStart == isRightToLeft ? geometry.quad().p4() : geometry.quad().p3();
            startGeometry = { geometry };
        }

        if (geometry.containsEnd()) {
            selectionEndTop = flipEndpointsAtEnd == isRightToLeft ? geometry.quad().p2() : geometry.quad().p1();
            selectionEndBottom = flipEndpointsAtEnd == isRightToLeft ? geometry.quad().p3() : geometry.quad().p4();
            endGeometry = { geometry };
        }
    }

    if (!startGeometry || !endGeometry)
        return;

    unsigned geometryCountOnFirstLine = 0;
    unsigned geometryCountOnLastLine = 0;
    IntRect selectionBoundsOnFirstLine;
    IntRect selectionBoundsOnLastLine;
    geometries.removeAllMatching([&](auto& geometry) {
        if (geometry.containsStart() || areOnSameLine(*startGeometry, geometry)) {
            selectionBoundsOnFirstLine.uniteIfNonZero(geometry.rect());
            geometryCountOnFirstLine++;
            return true;
        }

        if (geometry.containsEnd() || areOnSameLine(*endGeometry, geometry)) {
            selectionBoundsOnLastLine.uniteIfNonZero(geometry.rect());
            geometryCountOnLastLine++;
            return true;
        }

        // Keep selection geometries that lie in the interior of the selection.
        return false;
    });

    if (areOnSameLine(*startGeometry, *endGeometry)) {
        // For a single line selection, simply merge the end into the start and remove other selection geometries on the same line.
        startGeometry->setQuad({ selectionStartTop, selectionEndTop, selectionEndBottom, selectionStartBottom });
        startGeometry->setContainsEnd(true);
        geometries.append(WTF::move(*startGeometry));
        return;
    }

    auto makeSelectionQuad = [](const Position& position, const IntRect& selectionBounds, bool caretIsOnVisualLeftEdge) -> FloatQuad {
        VisiblePosition visiblePosition { position };
        RenderedPosition renderedPosition { position };
        auto boundingRect = selectionBounds;
        boundingRect.uniteIfNonZero(caretIsOnVisualLeftEdge
            ? renderedPosition.rightBoundaryOfBidiRun(0).absoluteRect(CaretRectMode::ExpandToEndOfLine)
            : renderedPosition.leftBoundaryOfBidiRun(0).absoluteRect(CaretRectMode::ExpandToEndOfLine));
        auto caretRect = visiblePosition.absoluteCaretBounds();
        auto rectOnLeftEdge = caretIsOnVisualLeftEdge ? caretRect : boundingRect;
        auto rectOnRightEdge = caretIsOnVisualLeftEdge ? boundingRect : caretRect;
        return {
            rectOnLeftEdge.minXMinYCorner(),
            rectOnRightEdge.maxXMinYCorner(),
            rectOnRightEdge.maxXMaxYCorner(),
            rectOnLeftEdge.minXMaxYCorner(),
        };
    };

    startGeometry->setDirection(directions.firstLine);
    startGeometry->setQuad(makeSelectionQuad(start, selectionBoundsOnFirstLine, directions.firstLine == TextDirection::LTR));
    endGeometry->setDirection(directions.lastLine);
    endGeometry->setQuad(makeSelectionQuad(end, selectionBoundsOnLastLine, directions.lastLine == TextDirection::RTL));
    geometries.appendList({ WTF::move(*startGeometry), WTF::move(*endGeometry) });
#endif
}

static void adjustTextDirectionForCoalescedGeometries(const SelectionEndpointDirections& directions, const SimpleRange& range, Vector<SelectionGeometry>& geometries)
{
    if (!usesVisuallyContiguousBidiTextSelection(range))
        return;

    for (auto& geometry : geometries) {
        if (geometry.containsStart())
            geometry.setDirection(directions.firstLine);
        if (geometry.containsEnd())
            geometry.setDirection(directions.lastLine);
    }
}

NODELETE static bool shouldRenderSelectionOnSeparateLine(const RenderObject* currentRenderer)
{
    if (!currentRenderer)
        return false;

    if (currentRenderer->isOutOfFlowPositioned())
        return true;

    if (auto* blockFlow = dynamicDowncast<const RenderBlockFlow>(*currentRenderer))
        return blockFlow->multiColumnFlow();

    return false;
}

NODELETE static bool hasAncestorWithSelectionOnSeparateLine(RenderObject* descendant, const RenderObject* stayWithin)
{
    for (auto* current = descendant; current; current = current->parent()) {
        if (current->isOutOfFlowPositioned())
            return true;
        if (current->isRenderMultiColumnFlow())
            return true;
        if (current == stayWithin)
            break;
    }
    return false;
}

NODELETE static bool shouldRenderPreviousSelectionOnSeparateLine(RenderObject* previousRenderer, const RenderObject* stayWithin)
{
    if (!previousRenderer || !stayWithin)
        return false;
    return hasAncestorWithSelectionOnSeparateLine(previousRenderer, stayWithin);
}

static std::optional<PlatformLayerIdentifier> primaryLayerID(const RenderObject& renderer)
{
    CheckedPtr layerRenderer = dynamicDowncast<RenderLayerModelObject>(renderer);
    if (!layerRenderer)
        return { };

    CheckedPtr layer = layerRenderer->layer();
    if (!layer)
        return { };

    auto* layerBacking = layer->backing();
    if (!layerBacking)
        return { };

    RefPtr graphicsLayer = layerBacking->graphicsLayer();
    if (!graphicsLayer)
        return { };

    return graphicsLayer->primaryLayerID();
}

auto RenderObject::collectSelectionGeometriesInternal(const SimpleRange& range) -> SelectionGeometriesInternal
{
    Vector<PlatformLayerIdentifier> intersectingLayerIDs;
    Vector<SelectionGeometry> geometries;
    Vector<SelectionGeometry> newGeometries;
    bool hasFlippedWritingMode = range.start.container->renderer() && range.start.container->renderer()->writingMode().isBlockFlipped();
    bool containsDifferentWritingModes = false;
    bool hasLeftToRightText = false;
    bool hasRightToLeftText = false;
    bool separateFromPreviousLine = false;
    SingleThreadWeakPtr<RenderObject> previousRenderer;
    for (Ref node : intersectingNodesWithDeprecatedZeroOffsetStartQuirk(range)) {
        CheckedPtr renderer = node->renderer();
        if (!renderer)
            continue;

        if (auto layerID = primaryLayerID(*renderer))
            intersectingLayerIDs.append(WTF::move(*layerID));

        if (!separateFromPreviousLine)
            separateFromPreviousLine = shouldRenderSelectionOnSeparateLine(renderer.get()) || shouldRenderPreviousSelectionOnSeparateLine(previousRenderer.get(), renderer->previousSibling());
        previousRenderer = renderer.get();

        // Only ask leaf render objects for their line box rects.
        if (!renderer->firstChildSlow() && renderer->style().usedUserSelect() != UserSelect::None) {
            bool isStartNode = renderer->node() == range.start.container.ptr();
            bool isEndNode = renderer->node() == range.end.container.ptr();
            if (hasFlippedWritingMode != renderer->writingMode().isBlockFlipped())
                containsDifferentWritingModes = true;
            // FIXME: Sending 0 for the startOffset is a weird way of telling the renderer that the selection
            // doesn't start inside it, since we'll also send 0 if the selection *does* start in it, at offset 0.
            //
            // FIXME: Selection endpoints aren't always inside leaves, and we only build SelectionGeometries for leaves,
            // so we can't accurately determine which SelectionGeometries contain the selection start and end using
            // only the offsets of the start and end. We need to pass the whole Range.
            int beginSelectionOffset = isStartNode ? range.start.offset : 0;
            int endSelectionOffset = isEndNode ? range.end.offset : std::numeric_limits<int>::max();
            renderer->collectSelectionGeometries(newGeometries, beginSelectionOffset, endSelectionOffset);
            for (auto& selectionGeometry : newGeometries) {
                if (separateFromPreviousLine) {
                    selectionGeometry.setSeparateFromPreviousLine(true);
                    separateFromPreviousLine = false;
                }
                if (selectionGeometry.containsStart() && !isStartNode)
                    selectionGeometry.setContainsStart(false);
                if (selectionGeometry.containsEnd() && !isEndNode)
                    selectionGeometry.setContainsEnd(false);
                if (selectionGeometry.logicalWidth() || selectionGeometry.logicalHeight())
                    geometries.append(selectionGeometry);
                if (selectionGeometry.direction() == TextDirection::RTL)
                    hasRightToLeftText = true;
                else
                    hasLeftToRightText = true;
            }
            newGeometries.shrink(0);
        }
    }

    // The range could span nodes with different writing modes.
    // If this is the case, we use the writing mode of the common ancestor.
    if (containsDifferentWritingModes) {
        if (auto* ancestor = commonInclusiveAncestor<ComposedTree>(range)) {
            if (auto* renderer = ancestor->renderer())
                hasFlippedWritingMode = renderer->writingMode().isBlockFlipped();
        }
    }

    auto numberOfGeometries = geometries.size();

    // If the selection ends in a BR, then add the line break bit to the last rect we have.
    // This will cause its selection rect to extend to the end of the line.
    if (numberOfGeometries) {
        // Only set the line break bit if the end of the range actually
        // extends all the way to include the <br>. VisiblePosition helps to
        // figure this out.
        if (is<HTMLBRElement>(VisiblePosition(makeContainerOffsetPosition(range.end)).deepEquivalent().firstNode()))
            geometries.last().setIsLineBreak(true);
    }

    int lineTop = std::numeric_limits<int>::max();
    int lineBottom = std::numeric_limits<int>::min();
    int lastLineTop = lineTop;
    int lastLineBottom = lineBottom;
    int lineNumber = 0;

    for (size_t i = 0; i < numberOfGeometries; ++i) {
        int currentRectTop = geometries[i].logicalTop();
        int currentRectBottom = currentRectTop + geometries[i].logicalHeight();

        if (intervalsSufficientlyOverlap(currentRectTop, currentRectBottom, lineTop, lineBottom)) {
            // Grow the current line bounds.
            lineTop = std::min(lineTop, currentRectTop);
            lineBottom = std::max(lineBottom, currentRectBottom);
            // Avoid overlap with the previous line.
            if (!hasFlippedWritingMode)
                lineTop = std::max(lastLineBottom, lineTop);
            else
                lineBottom = std::min(lastLineTop, lineBottom);
        } else {
            adjustLineHeightOfSelectionGeometries(geometries, i, lineNumber, lineTop, lineBottom - lineTop);
            if (geometries[i].separateFromPreviousLine()) {
                lastLineTop = std::numeric_limits<int>::max();
                lastLineBottom = std::numeric_limits<int>::min();
                lineTop = currentRectTop;
                lineBottom = currentRectBottom;
            } else if (!hasFlippedWritingMode) {
                lastLineTop = lineTop;
                if (currentRectBottom >= lastLineTop) {
                    lastLineBottom = lineBottom;
                    lineTop = lastLineBottom;
                } else {
                    lineTop = currentRectTop;
                    lastLineBottom = std::numeric_limits<int>::min();
                }
                lineBottom = currentRectBottom;
            } else {
                lastLineBottom = lineBottom;
                if (currentRectTop <= lastLineBottom && i && geometries[i].pageNumber() == geometries[i - 1].pageNumber()) {
                    lastLineTop = lineTop;
                    lineBottom = lastLineTop;
                } else {
                    lastLineTop = std::numeric_limits<int>::max();
                    lineBottom = currentRectBottom;
                }
                lineTop = currentRectTop;
            }
            ++lineNumber;
        }
    }

    adjustLineHeightOfSelectionGeometries(geometries, numberOfGeometries, lineNumber, lineTop, lineBottom - lineTop);

    // When using SelectionRenderingBehavior::CoalesceBoundingRects, sort the rectangles and make sure there are no gaps.
    //
    // Note that for selection geometries with SelectionRenderingBehavior::UseIndividualQuads, we avoid sorting in order to
    // preserve the fact that the resulting geometries correspond to the order in which the quads are discovered during DOM
    // traversal. This allows us to efficiently coalesce adjacent selection quads.
    size_t firstRectWithCurrentLineNumber = 0;
    for (size_t currentRect = 1; currentRect < numberOfGeometries; ++currentRect) {
        if (geometries[currentRect].lineNumber() != geometries[currentRect - 1].lineNumber()) {
            firstRectWithCurrentLineNumber = currentRect;
            continue;
        }
        if (geometries[currentRect].logicalLeft() >= geometries[currentRect - 1].logicalLeft())
            continue;

        if (geometries[currentRect].behavior() != SelectionRenderingBehavior::CoalesceBoundingRects)
            continue;

        auto selectionRect = geometries[currentRect];
        size_t i;
        for (i = currentRect; i > firstRectWithCurrentLineNumber && selectionRect.logicalLeft() < geometries[i - 1].logicalLeft(); --i)
            geometries[i] = geometries[i - 1];
        geometries[i] = selectionRect;
    }

    bool visuallyContiguousBidiTextSelection = usesVisuallyContiguousBidiTextSelection(range);
    for (size_t j = 1; j < numberOfGeometries; ++j) {
        if (geometries[j].lineNumber() != geometries[j - 1].lineNumber())
            continue;
        if (geometries[j].behavior() == SelectionRenderingBehavior::UseIndividualQuads)
            continue;
        auto& previousRect = geometries[j - 1];
        bool previousRectMayNotReachRightEdge = (previousRect.direction() == TextDirection::LTR && previousRect.containsEnd()) || (previousRect.direction() == TextDirection::RTL && previousRect.containsStart());
        if (previousRectMayNotReachRightEdge)
            continue;
        int adjustedWidth = geometries[j].logicalLeft() - previousRect.logicalLeft();
        if (adjustedWidth > previousRect.logicalWidth() && (!visuallyContiguousBidiTextSelection || previousRect.direction() == geometries[j].direction()))
            previousRect.setLogicalWidth(adjustedWidth);
    }

    int maxLineNumber = lineNumber;

    // Extend rects out to edges as needed.
    for (size_t i = 0; i < numberOfGeometries; ++i) {
        auto& selectionGeometry = geometries[i];
        if (!selectionGeometry.isLineBreak() && selectionGeometry.lineNumber() >= maxLineNumber)
            continue;
        if (selectionGeometry.behavior() == SelectionRenderingBehavior::UseIndividualQuads)
            continue;
        if (selectionGeometry.direction() == TextDirection::RTL && selectionGeometry.isFirstOnLine()) {
            selectionGeometry.setLogicalWidth(selectionGeometry.logicalWidth() + selectionGeometry.logicalLeft() - selectionGeometry.minX());
            selectionGeometry.setLogicalLeft(selectionGeometry.minX());
        } else if (selectionGeometry.direction() == TextDirection::LTR && selectionGeometry.isLastOnLine())
            selectionGeometry.setLogicalWidth(selectionGeometry.maxX() - selectionGeometry.logicalLeft());
    }

    return { WTF::move(geometries), maxLineNumber, hasRightToLeftText && hasLeftToRightText, WTF::move(intersectingLayerIDs) };
}

static bool coalesceSelectionGeometryWithAdjacentQuadsIfPossible(SelectionGeometry& current, const SelectionGeometry& next)
{
    auto nextQuad = next.quad();
    if (nextQuad.isEmpty())
        return true;

    auto areCloseEnoughToCoalesce = [](const FloatPoint& first, const FloatPoint& second) {
        constexpr float maxDistanceBetweenBoundaryPoints = 8;
        return (first - second).diagonalLengthSquared() <= maxDistanceBetweenBoundaryPoints * maxDistanceBetweenBoundaryPoints;
    };

    auto currentQuad = current.quad();

    if (std::abs(rotatedBoundingRectWithMinimumAngleOfRotation(currentQuad).angleInRadians - rotatedBoundingRectWithMinimumAngleOfRotation(nextQuad).angleInRadians) > radiansPerDegreeFloat)
        return false;

    if (!areCloseEnoughToCoalesce(currentQuad.p2(), nextQuad.p1()) || !areCloseEnoughToCoalesce(currentQuad.p3(), nextQuad.p4()))
        return false;

    currentQuad.setP2(nextQuad.p2());
    currentQuad.setP3(nextQuad.p3());
    current.setQuad(currentQuad);
    current.setDirection(current.containsStart() || current.containsEnd() ? current.direction() : next.direction());
    current.setContainsStart(current.containsStart() || next.containsStart());
    current.setContainsEnd(current.containsEnd() || next.containsEnd());
    current.setIsFirstOnLine(current.isFirstOnLine() || next.isFirstOnLine());
    current.setIsLastOnLine(current.isLastOnLine() || next.isLastOnLine());
    return true;
}

static bool canCoalesceGeometries(const SimpleRange& range, const SelectionGeometry& first, const SelectionGeometry& second)
{
    auto firstRect = first.rect();
    auto secondRect = second.rect();
    if (firstRect.intersects(secondRect))
        return true;

    if (first.logicalTop() == second.logicalTop() && first.isHorizontal() == second.isHorizontal() && usesVisuallyContiguousBidiTextSelection(range)) {
        if (first.logicalLeftExtent() == second.logicalLeft())
            return true;

        if (second.logicalLeftExtent() == first.logicalLeft())
            return true;
    }

    return false;
}

auto RenderObject::collectSelectionGeometries(const SimpleRange& range) -> SelectionGeometries
{
    auto [geometries, maxLineNumber, hasBidirectionalText, intersectingLayerIDs] = RenderObject::collectSelectionGeometriesInternal(range);
    auto numberOfGeometries = geometries.size();

    // Union all the rectangles on interior lines (i.e. not first or last).
    // On first and last lines, just avoid having overlaps by merging intersecting rectangles.
    Vector<SelectionGeometry> coalescedGeometries;
    IntRect interiorUnionRect;
    for (size_t i = 0; i < numberOfGeometries; ++i) {
        auto& currentGeometry = geometries[i];
        if (currentGeometry.behavior() == SelectionRenderingBehavior::UseIndividualQuads) {
            if (currentGeometry.quad().isEmpty())
                continue;

            if (coalescedGeometries.isEmpty() || !coalesceSelectionGeometryWithAdjacentQuadsIfPossible(coalescedGeometries.last(), currentGeometry))
                coalescedGeometries.append(currentGeometry);
            continue;
        }

        if (currentGeometry.lineNumber() == 1) {
            ASSERT(interiorUnionRect.isEmpty());
            if (!coalescedGeometries.isEmpty()) {
                auto& previousGeometry = coalescedGeometries.last();
                if (canCoalesceGeometries(range, previousGeometry, currentGeometry)) {
                    previousGeometry = coalesceSelectionGeometries(currentGeometry, previousGeometry);
                    continue;
                }
            }
            // Couldn't merge with previous rect, so just appending.
            coalescedGeometries.append(currentGeometry);
        } else if (currentGeometry.lineNumber() < maxLineNumber) {
            if (interiorUnionRect.isEmpty()) {
                // Start collecting interior rects.
                interiorUnionRect = currentGeometry.rect();
            } else if (!currentGeometry.separateFromPreviousLine()
                && (interiorUnionRect.intersects(currentGeometry.rect())
                    || interiorUnionRect.maxX() == currentGeometry.rect().x()
                    || interiorUnionRect.maxY() == currentGeometry.rect().y()
                    || interiorUnionRect.x() == currentGeometry.rect().maxX()
                    || interiorUnionRect.y() == currentGeometry.rect().maxY())) {
                // Only union the lines that are attached.
                // For Apple Books, the interior lines may cross multiple horizontal pages.
                interiorUnionRect.unite(currentGeometry.rect());
            } else {
                coalescedGeometries.append(SelectionGeometry({ interiorUnionRect }, SelectionRenderingBehavior::CoalesceBoundingRects, currentGeometry.isHorizontal(), currentGeometry.pageNumber()));
                interiorUnionRect = currentGeometry.rect();
            }
        } else {
            // Processing last line.
            if (!interiorUnionRect.isEmpty()) {
                coalescedGeometries.append(SelectionGeometry({ interiorUnionRect }, SelectionRenderingBehavior::CoalesceBoundingRects, currentGeometry.isHorizontal(), currentGeometry.pageNumber()));
                interiorUnionRect = IntRect();
            }

            ASSERT(!coalescedGeometries.isEmpty());
            auto& previousGeometry = coalescedGeometries.last();
            if (previousGeometry.logicalTop() == currentGeometry.logicalTop() && canCoalesceGeometries(range, previousGeometry, currentGeometry)) {
                // previousRect is also on the last line, and intersects the current one.
                previousGeometry = coalesceSelectionGeometries(currentGeometry, previousGeometry);
                continue;
            }
            // Couldn't merge with previous rect, so just appending.
            coalescedGeometries.append(currentGeometry);
        }
    }

    if (hasBidirectionalText) {
        auto directions = computeSelectionEndpointDirections(range);
        makeBidiSelectionVisuallyContiguousIfNeeded(directions, range, coalescedGeometries);
        adjustTextDirectionForCoalescedGeometries(directions, range, coalescedGeometries);
    }

    return { WTF::move(coalescedGeometries), WTF::move(intersectingLayerIDs) };
}

String RenderObject::description() const
{
    StringBuilder builder;

    builder.append(renderName(), ' ');
    if (node())
        builder.append(' ', protect(node())->description());
    
    return builder.toString();
}

String RenderObject::debugDescription() const
{
    StringBuilder builder;

    builder.append(renderName(), " 0x"_s, hex(reinterpret_cast<uintptr_t>(this), Lowercase));
    if (node())
        builder.append(' ', protect(node())->debugDescription());
    
    return builder.toString();
}

TextStream& operator<<(TextStream& ts, const RenderObject& renderer)
{
    ts << renderer.debugDescription();
    return ts;
}

TextStream& operator<<(TextStream& ts, const RenderObject::RepaintRects& repaintRects)
{
    ts << " (clipped overflow "_s << repaintRects.clippedOverflowRect << ')';
    if (repaintRects.outlineBoundsRect && repaintRects.outlineBoundsRect != repaintRects.clippedOverflowRect)
        ts << " (outline bounds "_s << repaintRects.outlineBoundsRect << ')';
    return ts;
}

auto RenderObject::StyleImageClient::create(RenderObject& renderer) -> Ref<StyleImageClient>
{
    return adoptRef(*new StyleImageClient(renderer));
}

RenderObject::StyleImageClient::StyleImageClient(RenderObject& renderer)
    : m_renderer(renderer)
{
}

void RenderObject::StyleImageClient::imageChanged(const Style::Image& image, const IntRect* changedRect)
{
    if (CheckedPtr renderer = m_renderer.get())
        renderer->imageChanged(image, changedRect);
}

void RenderObject::StyleImageClient::imageFinishedLoading(const Style::Image& image)
{
    if (CheckedPtr renderer = m_renderer.get())
        renderer->imageFinishedLoading(image);
}

void RenderObject::StyleImageClient::imageFrameAvailable(const Style::Image& image)
{
    if (CheckedPtr renderer = m_renderer.get())
        renderer->imageFrameAvailable(image);
}

void RenderObject::StyleImageClient::imageContentChanged(const Style::Image& image)
{
    if (CheckedPtr renderer = m_renderer.get())
        renderer->imageContentChanged(image);
}

void RenderObject::StyleImageClient::imageAnimationPaused(const Style::Image& image)
{
    if (CheckedPtr renderer = m_renderer.get())
        renderer->imageAnimationPaused(image);
}

void RenderObject::StyleImageClient::scheduleRenderingUpdateForImage(const Style::Image& image)
{
    if (CheckedPtr renderer = m_renderer.get())
        renderer->scheduleRenderingUpdateForImage(image);
}

bool RenderObject::StyleImageClient::isShowingImageVisibly(const Style::Image&) const
{
    if (CheckedPtr renderer = m_renderer.get())
        return renderer->isShowingImageVisibly();
    return false;
}

bool RenderObject::StyleImageClient::isShowingImageVisiblyInDocument(const Style::Image&, const Document& document) const
{
    if (CheckedPtr renderer = m_renderer.get())
        return renderer->isShowingImageVisiblyInDocument(document);
    return false;
}

bool RenderObject::StyleImageClient::allowsImageAnimation(const Style::Image&) const
{
    if (CheckedPtr renderer = m_renderer.get())
        return renderer->allowsAnimation();
    return true;
}

void RenderObject::StyleImageClient::collectElementsShowingImage(const Style::Image&, HashSet<Ref<Element>>& elements) const
{
    if (CheckedPtr renderer = dynamicDowncast<RenderElement>(m_renderer)) {
        if (RefPtr element = renderer->element())
            elements.add(element.releaseNonNull());
    }
}

#if ENABLE(TREE_DEBUGGING)

void printPaintOrderTreeForLiveDocuments()
{
    for (auto& document : Document::allDocuments()) {
        if (!document->renderView())
            continue;
        if (document->frame() && document->frame()->isRootFrame())
            WTFLogAlways("----------------------root frame--------------------------\n");
        SAFE_WTFLOGALWAYS("%s", makeUTF8CString(document->url().string()));
        showPaintOrderTree(document->renderView());
    }
}

void printRenderTreeForLiveDocuments()
{
    for (auto& document : Document::allDocuments()) {
        if (!document->renderView())
            continue;
        if (document->frame() && document->frame()->isRootFrame())
            WTFLogAlways("----------------------root frame--------------------------\n");
        SAFE_WTFLOGALWAYS("%s", makeUTF8CString(document->url().string()));
        showRenderTree(document->renderView());
    }
}

void printLayerTreeForLiveDocuments()
{
    for (auto& document : Document::allDocuments()) {
        if (!document->renderView())
            continue;
        if (document->frame() && document->frame()->isRootFrame())
            WTFLogAlways("----------------------root frame--------------------------\n");
        SAFE_WTFLOGALWAYS("%s", makeUTF8CString(document->url().string()));
        showLayerTree(document->renderView());
    }
}

void printAccessibilityTreeForLiveDocumentsAfterDelay()
{
    // This is useful when debugging pages with frames and site isolation enabled. If all processes
    // dump their tree at once, they will interleave in stderr, making it hard to understand.
    // It's still possible for this to happen with this random delay, but is much less likely.
    auto randomSeconds = Seconds { static_cast<double>(weakRandomNumber<unsigned>() % 21) };
    sleep(randomSeconds);

    printAccessibilityTreeForLiveDocuments();
}

void printAccessibilityTreeForLiveDocuments()
{
    for (auto& document : Document::allDocuments()) {
        if (!document->renderView())
            continue;
        if (document->frame()) {
            if (document->frame()->isRootFrame())
                SAFE_WTFLOGALWAYS("\nPID %d: Accessibility tree for root document %p %s", getpid(), document.ptr(), makeUTF8CString(document->url().string()));
            else
                SAFE_WTFLOGALWAYS("\nPID %d: Accessibility tree for non-root document %p %s", getpid(), document.ptr(), makeUTF8CString(document->url().string()));
            dumpAccessibilityTreeToStderr(document.get());
        }
    }
}

void printGraphicsLayerTreeForLiveDocuments()
{
    for (auto& document : Document::allDocuments()) {
        if (!document->renderView())
            continue;
        if (document->frame() && document->frame()->isRootFrame()) {
            SAFE_WTFLOGALWAYS("Graphics layer tree for root document %p %s", document.ptr(), makeUTF8CString(document->url().string()));
            showGraphicsLayerTreeForCompositor(protect(document->renderView())->compositor());
        }
    }
}

#endif // ENABLE(TREE_DEBUGGING)

} // namespace WebCore

#if ENABLE(TREE_DEBUGGING)

void showNodeTree(const WebCore::RenderObject* object)
{
    if (!object)
        return;
    object->showNodeTreeForThis();
}

void showLineTree(const WebCore::RenderObject* object)
{
    if (!object)
        return;
    object->showLineTreeForThis();
}

void showRenderTree(const WebCore::RenderObject* object)
{
    if (!object)
        return;
    object->showRenderTreeForThis();
}

#endif
