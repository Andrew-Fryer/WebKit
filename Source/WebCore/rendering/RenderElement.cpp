/*
 * Copyright (C) 1999 Lars Knoll (knoll@kde.org)
 *           (C) 1999 Antti Koivisto (koivisto@kde.org)
 *           (C) 2005 Allan Sandfeld Jensen (kde@carewolf.com)
 * Copyright (C) 2005-2026 Samuel Weinig (sam@webkit.org)
 * Copyright (C) 2005-2026 Apple Inc. All rights reserved.
 * Copyright (C) 2010-2018 Google Inc. All rights reserved.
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
#include "RenderElement.h"

#include "AXObjectCache.h"
#include "AnchorPositionEvaluator.h"
#include "BorderShape.h"
#include "CachedResourceLoader.h"
#include "ContainerNodeInlines.h"
#include "ContentVisibilityDocumentState.h"
#include "DocumentPage.h"
#include "DocumentResourceLoader.h"
#include "DocumentView.h"
#include "ElementChildIteratorInlines.h"
#include "ElementRareData.h"
#include "EventHandler.h"
#include "FocusController.h"
#include "FrameSelection.h"
#include "HTMLAnchorElement.h"
#include "HTMLBodyElement.h"
#include "HTMLHtmlElement.h"
#include "HTMLImageElement.h"
#include "HTMLNames.h"
#include "HTMLTableCellElement.h"
#include "HTMLTableElement.h"
#include "ImageAnimationTimeline.h"
#include "InlineIteratorLineBox.h"
#include "InlineIteratorTextBox.h"
#include "InlineWalker.h"
#include "InspectorInstrumentation.h"
#include "LayoutElementBox.h"
#include "LayoutIntegrationBoxTreeUpdater.h"
#include "LayoutIntegrationLineLayout.h"
#include "LocalFrame.h"
#include "LocalFrameViewLayoutContext.h"
#include "Logging.h"
#include "OutlinePainter.h"
#include "Page.h"
#include "PathUtilities.h"
#include "ReferencedSVGResources.h"
#include "RenderAncestorIterator.h"
#include "RenderBlock.h"
#include "RenderBlockFlowInlines.h"
#include "RenderBoxModelObjectInlines.h"
#include "RenderChildIterator.h"
#include "RenderCounter.h"
#include "RenderDeprecatedFlexibleBox.h"
#include "RenderDescendantIterator.h"
#include "RenderElementInlines.h"
#include "RenderElementStyleInlines.h"
#include "RenderFlexibleBox.h"
#include "RenderFragmentContainer.h"
#include "RenderFragmentedFlow.h"
#include "RenderGeometryMap.h"
#include "RenderGrid.h"
#include "RenderHTMLCanvas.h"
#include "RenderImage.h"
#include "RenderIterator.h"
#include "RenderLayer.h"
#include "RenderLayerCompositor.h"
#include "RenderLayerInlines.h"
#include "RenderLayerSVGAdditionsInlines.h"
#include "RenderLayerScrollableArea.h"
#include "RenderLineBreak.h"
#include "RenderListItem.h"
#include "RenderMultiColumnSpannerPlaceholder.h"
#include "RenderObjectInlines.h"
#include "RenderSVGResourceContainer.h"
#include "RenderSVGText.h"
#include "RenderSVGViewportContainer.h"
#include "RenderTableCaption.h"
#include "RenderTableCell.h"
#include "RenderTableCol.h"
#include "RenderTableRow.h"
#include "RenderText.h"
#include "RenderTheme.h"
#include "RenderTreeBuilder.h"
#include "RenderTreeBuilderRuby.h"
#include "RenderView.h"
#include "ResolvedStyle.h"
#include "SVGElementTypeHelpers.h"
#include "SVGLengthContext.h"
#include "SVGRenderSupport.h"
#include "SVGSVGElement.h"
#include "ScrollAnchoringController.h"
#include "Settings.h"
#include "ShadowRoot.h"
#include "StyleComputedStyle+SettersInlines.h"
#include "StyleDifference.h"
#include "StylePendingResources.h"
#include "StylePrimitiveNumericTypes+Evaluation.h"
#include "StyleResolver.h"
#include "StyleScope.h"
#include "Styleable.h"
#include "TextAutoSizing.h"
#include "TextManipulationController.h"
#include "ViewTransition.h"
#include <wtf/MathExtras.h>
#include <wtf/ScopedLambda.h>
#include <wtf/StackStats.h>
#include <wtf/TZoneMallocInlines.h>
#include <wtf/text/TextStream.h>

#if ENABLE(CONTENT_CHANGE_OBSERVER)
#include "ContentChangeObserver.h"
#endif

namespace WebCore {

WTF_MAKE_TZONE_ALLOCATED_IMPL(RenderElement);

struct SameSizeAsRenderElement : public RenderObject, private Layout::ElementBox {
    SingleThreadPackedWeakPtr<RenderObject> firstChild;
    SingleThreadPackedWeakPtr<RenderObject> lastChild;
    unsigned bitfields : 21;
};

float opacity(const RenderElement& renderer)
{
    return renderer.opacity();
}

static_assert(sizeof(RenderElement) == sizeof(SameSizeAsRenderElement), "RenderElement should stay small");

NODELETE static Visibility visibilityIncludingForceHidden(const Style::ComputedStyle& style)
{
    return style.isForceHidden() ? Visibility::Hidden : style.visibility();
}

inline RenderElement::RenderElement(Type type, ContainerNode& elementOrDocument, UniqueRef<Style::ComputedStyle>&& style, OptionSet<TypeFlag> flags, TypeSpecificFlags typeSpecificFlags)
    : RenderObject(type, elementOrDocument, flags, typeSpecificFlags)
    , Layout::ElementBox(WTF::move(style), LayoutIntegration::BoxTreeUpdater::elementAttributes(*this))
    , m_firstChild(nullptr)
    , m_lastChild(nullptr)
{
    ASSERT(RenderObject::isRenderElement());
    ASSERT(&RenderObject::layoutBox() == &layoutBox());
}

RenderElement::RenderElement(Type type, Element& element, UniqueRef<Style::ComputedStyle>&& style, OptionSet<TypeFlag> baseTypeFlags, TypeSpecificFlags typeSpecificFlags)
    : RenderElement(type, static_cast<ContainerNode&>(element), WTF::move(style), baseTypeFlags, typeSpecificFlags)
{
}

RenderElement::RenderElement(Type type, Document& document, UniqueRef<Style::ComputedStyle>&& style, OptionSet<TypeFlag> baseTypeFlags, TypeSpecificFlags typeSpecificFlags)
    : RenderElement(type, static_cast<ContainerNode&>(document), WTF::move(style), baseTypeFlags, typeSpecificFlags)
{
}

RenderElement::~RenderElement()
{
    // Do not add any code here. Add it to willBeDestroyed() instead.
    ASSERT(!m_firstChild);
}

NODELETE static RefPtr<Style::Image> minimallySupportedContentDataImage(const Style::Content& content)
{
    // Minimal support for content properties replacing an entire element.
    // Works only if we have exactly one piece of content and it's a URL.
    // Otherwise acts as if we didn't support this feature.
    auto* data = content.tryData();
    if (!data)
        return nullptr;
    if (data->visible.size() != 1)
        return nullptr;
    auto* image = std::get_if<Style::Content::Image>(&data->visible[0]);
    if (!image)
        return nullptr;
    return image->image.value.ptr();
}

bool RenderElement::isContentDataSupported(const Style::Content& content)
{
    return minimallySupportedContentDataImage(content) != nullptr;
}

RenderPtr<RenderElement> RenderElement::createFor(Element& element, UniqueRef<Style::ComputedStyle>&& style, OptionSet<ConstructBlockLevelRendererFor> rendererTypeOverride)
{
    if (!rendererTypeOverride) {
        if (RefPtr styleImage = minimallySupportedContentDataImage(style->content()); styleImage && !element.isPseudoElement()) {
            Style::loadPendingResources(style, protect(element.document()), &element);
            auto image = createRenderer<RenderImage>(RenderObject::Type::Image, element, WTF::move(style), styleImage.get());
            image->setIsGeneratedContent();
            image->updateAltText();
            return image;
        }
    }

    switch (style->display().value) {
    case Style::DisplayType::None:
    case Style::DisplayType::Contents:
        return nullptr;
    case Style::DisplayType::InlineFlow:
        if (rendererTypeOverride.contains(ConstructBlockLevelRendererFor::Inline))
            return createRenderer<RenderBlockFlow>(RenderObject::Type::BlockFlow, element, WTF::move(style));
        return createRenderer<RenderBoxModelObject>(RenderObject::Type::Inline, element, WTF::move(style));
    case Style::DisplayType::BlockFlow:
    case Style::DisplayType::BlockFlowRoot:
    case Style::DisplayType::InlineFlowRoot:
        return createRenderer<RenderBlockFlow>(RenderObject::Type::BlockFlow, element, WTF::move(style));
    case Style::DisplayType::BlockFlowListItem:
        if (rendererTypeOverride.contains(ConstructBlockLevelRendererFor::ListItem))
            return createRenderer<RenderBlockFlow>(RenderObject::Type::BlockFlow, element, WTF::move(style));
        return createRenderer<RenderListItem>(element, WTF::move(style));
    case Style::DisplayType::BlockFlex:
    case Style::DisplayType::InlineFlex:
        return createRenderer<RenderFlexibleBox>(RenderObject::Type::FlexibleBox, element, WTF::move(style));
    case Style::DisplayType::BlockGrid:
    case Style::DisplayType::InlineGrid:
    case Style::DisplayType::BlockGridLanes:
    case Style::DisplayType::InlineGridLanes:
        return createRenderer<RenderGrid>(element, WTF::move(style));
    case Style::DisplayType::BlockDeprecatedFlex:
    case Style::DisplayType::InlineDeprecatedFlex:
        if (rendererTypeOverride.contains(ConstructBlockLevelRendererFor::DeprecatedFlexBox))
            return createRenderer<RenderBlockFlow>(RenderObject::Type::BlockFlow, element, WTF::move(style));
        return createRenderer<RenderDeprecatedFlexibleBox>(element, WTF::move(style));
    case Style::DisplayType::RubyBase:
        return createRenderer<RenderBoxModelObject>(RenderObject::Type::Inline, element, WTF::move(style));
    case Style::DisplayType::RubyText:
        return createRenderer<RenderBlockFlow>(RenderObject::Type::BlockFlow, element, WTF::move(style));
    case Style::DisplayType::InlineRuby:
        return createRenderer<RenderBoxModelObject>(RenderObject::Type::Inline, element, WTF::move(style));
    case Style::DisplayType::BlockRuby:
        return createRenderer<RenderBlockFlow>(RenderObject::Type::BlockFlow, element, WTF::move(style));

    default: {
        if (style->display().isTableOrTablePart() && rendererTypeOverride.contains(ConstructBlockLevelRendererFor::TableOrTablePart))
            return createRenderer<RenderBlockFlow>(RenderObject::Type::BlockFlow, element, WTF::move(style));

        switch (style->display().value) {
        case Style::DisplayType::BlockTable:
        case Style::DisplayType::InlineTable:
            return createRenderer<RenderTable>(RenderObject::Type::Table, element, WTF::move(style));
        case Style::DisplayType::TableCell:
            return createRenderer<RenderTableCell>(element, WTF::move(style));
        case Style::DisplayType::TableCaption:
            return createRenderer<RenderTableCaption>(element, WTF::move(style));
        case Style::DisplayType::TableRowGroup:
        case Style::DisplayType::TableHeaderGroup:
        case Style::DisplayType::TableFooterGroup:
            return createRenderer<RenderTableSection>(element, WTF::move(style));
        case Style::DisplayType::TableRow:
            return createRenderer<RenderTableRow>(element, WTF::move(style));
        case Style::DisplayType::TableColumnGroup:
        case Style::DisplayType::TableColumn:
            return createRenderer<RenderTableCol>(element, WTF::move(style));
        default:
            break;
        }
        break;
    }
    }
    ASSERT_NOT_REACHED();
    return nullptr;
}

const Style::ComputedStyle& RenderElement::firstLineStyle() const
{
    // FIXME: It would be better to just set anonymous block first-line styles correctly.
    if (isAnonymousBlock()) {
        if (!previousInFlowSibling()) {
            if (auto* firstLineStyle = parent()->style().pseudoElementStyle({ PseudoElementType::FirstLine }))
                return *firstLineStyle;
        }
        return style();
    }

    if (auto* firstLineStyle = style().pseudoElementStyle({ PseudoElementType::FirstLine }))
        return *firstLineStyle;

    return style();
}

static inline bool hasNonWhitespaceTextContent(const RenderElement& renderer)
{
    if (!renderer.childrenInline())
        return false;

    if (auto* blockContainer = dynamicDowncast<RenderBlockFlow>(renderer)) {
        for (InlineWalker walker(*blockContainer); !walker.atEnd(); walker.advance()) {
            if (auto* textRenderer = dynamicDowncast<RenderText>(*walker.current()); textRenderer && !textRenderer->containsOnlyCollapsibleWhitespace())
                return true;
        }
        return false;
    }

    for (auto& textRenderer : childrenOfType<RenderText>(renderer)) {
        if (!textRenderer.containsOnlyCollapsibleWhitespace())
            return true;
    }
    return false;
}

bool RenderElement::isInLineLayoutHelper() const
{
    return LayoutIntegration::LineLayout::containing(*this) != nullptr;
}

bool RenderElement::willChangeCanTriggerCompositingHelper() const
{
    return style().willChange().canTriggerCompositing();
}

bool RenderElement::hasNonWhitespaceTextContentHelper() const
{
    return hasNonWhitespaceTextContent(*this);
}

static void forEachRegisteredImageInStyle(const Style::ComputedStyle& style, NOESCAPE const auto& function)
{
    auto callFunction = [&](RefPtr<Style::Image> image) {
        if (image)
            function(*image);
    };

    for (auto& backgroundLayer : style.backgroundLayers().usedValues())
        callFunction(backgroundLayer.image().tryStyleImage());
    for (auto& maskLayer : style.maskLayers().usedValues())
        callFunction(maskLayer.image().tryStyleImage());
    callFunction(style.borderImageSource().tryStyleImage());
    callFunction(style.maskBorderSource().tryStyleImage());
    callFunction(style.shapeOutside().tryStyleImage());
}

void RenderElement::forEachStyleImage(NOESCAPE const ScopedLambda<void(Style::Image&)>& function)
{
    forEachRegisteredImageInStyle(style(), function);
    if (auto* firstLineStyle = style().pseudoElementStyle({ PseudoElementType::FirstLine }))
        forEachRegisteredImageInStyle(*firstLineStyle, function);
}

template<typename FillLayers> void RenderElement::updateFillImages(const FillLayers* oldLayers, const FillLayers* newLayers)
{
    auto fillImagesAreIdentical = [](const FillLayers* layers1, const FillLayers* layers2) -> bool {
        if (layers1 == layers2)
            return true;
        if (!layers1 || !layers2)
            return false;
        if (layers1->usedLength() != layers2->usedLength())
            return false;

        for (auto [layer1, layer2] : zippedRange(layers1->usedValues(), layers2->usedValues())) {
            if (layer1.image() != layer2.image())
                return false;
            if (RefPtr image = layer1.image().tryStyleImage(); image && (image->errorOccurred() || !image->hasImage() || image->usesDataProtocol()))
                return false;
        }
        return true;
    };

    auto isRegisteredWithNewFillImages = [&]() -> bool {
        if (!newLayers)
            return true;
        for (auto& layer : newLayers->usedValues()) {
            if (RefPtr image = layer.image().tryStyleImage(); image && !image->hasClient(styleImageClient()))
                return false;
        }
        return true;
    };

    // If images have the same characteristics and this element is already registered as a
    // client to the new images, there is nothing to do.
    if (fillImagesAreIdentical(oldLayers, newLayers) && isRegisteredWithNewFillImages())
        return;

    // A rebuilt style holds new images equal to the old ones.
    auto oldLayersHaveEqualImage = [&](const Style::Image& image) {
        return oldLayers && std::ranges::any_of(oldLayers->usedValues(), [&](auto& layer) {
            RefPtr oldImage = layer.image().tryStyleImage();
            return oldImage && *oldImage == image;
        });
    };

    // Add before removing, to avoid removing all clients of an image that is in both sets.
    if (newLayers) {
        for (auto& layer : newLayers->usedValues()) {
            if (RefPtr image = layer.image().tryStyleImage()) {
                image->addClient(styleImageClient());
                if (!oldLayersHaveEqualImage(*image))
                    didStartShowingImage(*image);
            }
        }
    }
    if (oldLayers) {
        for (auto& layer : oldLayers->usedValues()) {
            if (RefPtr image = layer.image().tryStyleImage())
                image->removeClient(styleImageClient());
        }
    }
}

void RenderElement::updateImage(Style::Image* oldImage, Style::Image* newImage)
{
    if (oldImage == newImage)
        return;
    if (oldImage)
        oldImage->removeClient(styleImageClient());
    if (newImage) {
        newImage->addClient(styleImageClient());
        if (!oldImage || *oldImage != *newImage)
            didStartShowingImage(*newImage);
    }
}

void RenderElement::didStartShowingImage(const Style::Image& image)
{
    image.sendInitialNotifications(protect(styleImageClient()), image);
}

void RenderElement::updateShapeImage(const Style::ShapeOutside* oldShapeValue, const Style::ShapeOutside* newShapeValue)
{
    if (oldShapeValue || newShapeValue)
        updateImage(oldShapeValue ? oldShapeValue->tryStyleImage().get() : nullptr, newShapeValue ? newShapeValue->tryStyleImage().get() : nullptr);
}

bool RenderElement::repaintBeforeStyleChange(Style::Difference diff, const Style::ComputedStyle& oldStyle, const Style::ComputedStyle& newStyle)
{
    enum class RequiredRepaint { None, RendererOnly, RendererAndDescendantsRenderersWithLayers };
    auto shouldRepaintBeforeStyleChange = [&]() -> RequiredRepaint {
        if (!parent()) {
            // Can't resolve absolute coordinates.
            return RequiredRepaint::None;
        }

        if (is<RenderLayerModelObject>(this) && hasLayer()) {
            if (diff == Style::DifferenceResult::RepaintLayer)
                return RequiredRepaint::RendererAndDescendantsRenderersWithLayers;

            if (diff == Style::DifferenceResult::Layout || diff == Style::DifferenceResult::Overflow) {
                // Certain style changes require layer repaint, since the layer could end up being destroyed.
                auto layerMayGetDestroyed = oldStyle.position() != newStyle.position()
                    || oldStyle.usedZIndex() != newStyle.usedZIndex()
                    || oldStyle.clip() != newStyle.clip()
                    || oldStyle.clip().isAuto() != newStyle.clip().isAuto()
                    || oldStyle.opacity().isOpaque() != newStyle.opacity().isOpaque()
                    || (!oldStyle.transform().isNone() || !oldStyle.offsetPath().isNone()) != (!newStyle.transform().isNone() || !newStyle.offsetPath().isNone())
                    || oldStyle.filter().isNone() != newStyle.filter().isNone();
                if (layerMayGetDestroyed)
                    return RequiredRepaint::RendererAndDescendantsRenderersWithLayers;
            }
        }

        if (shouldRepaintForStyleDifference(diff))
            return RequiredRepaint::RendererOnly;

        if (diff == Style::DifferenceResult::Overflow && !diff.contextSensitiveProperties.contains(Style::DifferenceContextSensitiveProperty::Transform))
            return RequiredRepaint::RendererOnly;

        auto deviceScaleFactor = newStyle.deviceScaleFactor();
        if (Style::effectiveOutlineSize(newStyle, newStyle.usedZoomForLength(), deviceScaleFactor) < Style::effectiveOutlineSize(oldStyle, oldStyle.usedZoomForLength(), deviceScaleFactor))
            return RequiredRepaint::RendererOnly;

        if (auto* modelObject = dynamicDowncast<RenderLayerModelObject>(*this)) {
            // If we don't have a layer yet, but we are going to get one because of transform or opacity, then we need to repaint the old position of the object.
            bool hasLayer = modelObject->hasLayer();
            bool willHaveLayer = !newStyle.usedZIndex().isAuto();
            if (!hasLayer && willHaveLayer)
                return RequiredRepaint::RendererOnly;
        }

        // Note that RenderObject::setNeedsLayout issues setLayerNeedsFullRepaint on renderers with layers.
        if (is<RenderBox>(*this)) {
            if (oldStyle.position() != newStyle.position() && oldStyle.position() == PositionType::Static) {
                ASSERT(diff == Style::DifferenceResult::Layout);
                return RequiredRepaint::RendererOnly;
            }

            auto willBecomeHiddenSkippedContent = newStyle.usedContentVisibility() == ContentVisibility::Hidden && oldStyle.usedContentVisibility() != ContentVisibility::Hidden && visibilityIncludingForceHidden(oldStyle) == Visibility::Visible;
            if (willBecomeHiddenSkippedContent) {
                ASSERT(diff == Style::DifferenceResult::Layout);
                return RequiredRepaint::RendererOnly;
            }
        }

        if (diff > Style::DifferenceResult::RepaintLayer && visibilityIncludingForceHidden(oldStyle) != visibilityIncludingForceHidden(newStyle)) {
            if (auto* enclosingLayer = this->enclosingLayer()) {
                bool rendererWillBeHidden = visibilityIncludingForceHidden(newStyle) != Visibility::Visible;
                if (rendererWillBeHidden && enclosingLayer->hasVisibleContent() && (this == &enclosingLayer->renderer() || enclosingLayer->renderer().usedStyle().visibility() != UsedVisibility::Visible))
                    return RequiredRepaint::RendererOnly;
            }
        }

        if (diff == Style::DifferenceResult::Layout && parent()->writingMode().isBlockFlipped()) {
            // FIXME: Repaint during (after) layout is currently broken for flipped writing modes in block direction (mostly affecting vertical-rl) (see webkit.org/b/70762)
            // This repaint call here ensures we invalidate at least the current rect which should cover the non-moving type of cases.
            return RequiredRepaint::RendererOnly;
        }

        return RequiredRepaint::None;
    }();

    if (shouldRepaintBeforeStyleChange == RequiredRepaint::RendererAndDescendantsRenderersWithLayers) {
        ASSERT(hasLayer());
        protect(downcast<RenderLayerModelObject>(*this).layer())->repaintIncludingDescendants();
        return true;
    }

    if (shouldRepaintBeforeStyleChange == RequiredRepaint::RendererOnly) {
        if (isOutOfFlowPositioned() && downcast<RenderLayerModelObject>(*this).layer()->isSelfPaintingLayer()) {
            if (visibilityIncludingForceHidden(oldStyle) == Visibility::Hidden) {
                // Repaint on hidden renderer is a no-op.
                return false;
            }
            if (auto cachedClippedOverflowRect = downcast<RenderLayerModelObject>(*this).layer()->cachedClippedOverflowRect()) {
                repaintUsingContainer(containerForRepaint().renderer.get(), *cachedClippedOverflowRect);
                return true;
            }
        }
        repaint();
        return true;
    }

    return false;
}

void RenderElement::initializeStyle()
{
    Style::loadPendingResources(style(), protect(document()), protect(element()).get());

    styleWillChange(Style::DifferenceResult::NewStyle, style());
    m_hasInitializedStyle = true;
    LayoutIntegration::BoxTreeUpdater::updateFirstLineStyleState(*this);
    styleDidChange(Style::DifferenceResult::NewStyle, nullptr);

    // We shouldn't have any text children that would need styleDidChange at this point.
    ASSERT(!childrenOfType<RenderText>(*this).first());

    // It would be nice to assert that !parent() here, but some RenderLayer subrenderers
    // have their parent set before getting a call to initializeStyle() :|

    if (auto styleable = Styleable::fromRenderer(*this))
        setCapturedInViewTransition(styleable->capturedInViewTransition());
}

#if !LOG_DISABLED
static void logStyleDifference(const RenderElement& renderer, const Style::ComputedStyle& style1, const Style::ComputedStyle& style2, Style::Difference diff)
{
    if (LogStyle.state != WTFLogChannelState::On)
        return;

    TextStream diffStream(TextStream::LineMode::MultipleLine, TextStream::Formatting::NumberRespectingIntegers);
    diffStream.increaseIndent(2);
    Style::dumpDifferences(diffStream, style1, style2);
    if (!diffStream.isEmpty())
        LOG_WITH_STREAM(Style, stream << renderer << " " << diff << ":\n" << diffStream.release());
}
#endif

UniqueRef<Style::ComputedStyle> RenderElement::setStyle(UniqueRef<Style::ComputedStyle>&& style, Style::DifferenceResult minimalStyleDifference)
{
    // FIXME: Should change RenderView so it can use initializeStyle too.
    // If we do that, we can assert m_hasInitializedStyle unconditionally,
    // and remove the check of m_hasInitializedStyle below too.
    ASSERT(m_hasInitializedStyle || isRenderView());

    auto diff = Style::Difference { };
    if (m_hasInitializedStyle) {
        diff = Style::difference(this->style(), style);
#if !LOG_DISABLED
        logStyleDifference(*this, this->style(), style, diff);
#endif
    }

    diff.result = std::max(diff.result, minimalStyleDifference);
    diff = adjustStyleDifference(diff);

    Style::loadPendingResources(style, protect(document()), protect(element()).get());

    auto didRepaint = repaintBeforeStyleChange(diff, this->style(), style);
    styleWillChange(diff, style);
    auto oldStyle = mutableStyle().replace(WTF::move(style));
    bool detachedFromParent = !parent();
    // Also on equal style changes, since the first-line style of an inline box can change with them. Text reads it below.
    LayoutIntegration::BoxTreeUpdater::updateFirstLineStyleState(*this);

    // Text renderers inherit from their parent.
    bool hasTextChildren = false;
    for (CheckedRef child : childrenOfType<RenderText>(*this)) {
        child->inheritStyleFromParent();
        hasTextChildren = true;
    }

    adjustFragmentedFlowStateOnContainingBlockChangeIfNeeded(oldStyle, this->style());

    styleDidChange(diff, &oldStyle);

    if (hasTextChildren) {
        // The old style has the old inherited values of the text.
        for (CheckedRef child : childrenOfType<RenderText>(*this)) {
            if (!child->inheritsStyleFromDisplayContentsParent())
                child->styleDidChange(diff, &oldStyle);
        }
    }

    // FIXME: |this| might be destroyed here. This can currently happen for a RenderTextFragment when
    // its first-letter block gets an update in RenderTextFragment::styleDidChange. For RenderTextFragment(s),
    // we will safely bail out with the detachedFromParent flag. We might want to broaden this condition
    // in the future as we move renderer changes out of layout and into style changes.
    if (detachedFromParent)
        return oldStyle;

    // Now that the layer (if any) has been updated, we need to adjust the diff again,
    // check whether we should layout now, and decide if we need to repaint.
    auto updatedDiff = adjustStyleDifference(diff);

    if (diff <= Style::DifferenceResult::LayoutOutOfFlowMovementOnly)
        setNeedsLayoutForStyleDifference(updatedDiff, &oldStyle);

    if (!didRepaint && (updatedDiff.result == Style::DifferenceResult::RepaintLayer || shouldRepaintForStyleDifference(updatedDiff))) {
        // Do a repaint with the new style now, e.g., for example if we go from
        // not having an outline to having an outline.
        repaint();
    }

    return oldStyle;
}

void RenderElement::notifyTextChildAttached(RenderObject& child)
{
    if (CheckedPtr textRenderer = dynamicDowncast<RenderText>(child))
        textRenderer->styleDidChange(Style::DifferenceResult::Equal, nullptr);
}

void RenderElement::willInvalidateLayoutForInspector()
{
    InspectorInstrumentation::willInvalidateLayout(*this);
}

bool RenderElement::isRunningOrAboutToRunAcceleratedTransformRelatedAnimation() const
{
    auto styleable = Styleable::fromRenderer(*this);
    return styleable && styleable->isRunningOrAboutToRunAcceleratedTransformRelatedAnimation();
}

void RenderElement::captureAnchorScrollSnapshotsIfNeeded()
{
    if (auto* box = dynamicDowncast<RenderBox>(*this); box && Style::AnchorPositionEvaluator::isAnchorPositioned(style()))
        Style::AnchorPositionEvaluator::captureScrollSnapshots(*box);
}

void RenderElement::clearIntrinsicBorderForFieldsetParent()
{
    if (CheckedPtr fieldset = dynamicDowncast<RenderBlock>(parent()); fieldset && fieldset->isFieldset())
        fieldset->setIntrinsicBorderForFieldset({ });
}

void RenderElement::repaintAllClientsOfEnclosingSVGResourceContainer() const
{
    if (auto* enclosingResourceContainer = lineageOfType<RenderSVGResourceContainer>(*this).first())
        enclosingResourceContainer->repaintAllClients();
}

bool RenderElement::hasEnclosingSVGResourceContainer() const
{
    return lineageOfType<RenderSVGResourceContainer>(*this).first() != nullptr;
}

bool RenderElement::queryLayoutContextFlagHelper(uint8_t kind) const
{
    switch (kind) {
    case 0:
        return view().frameView().layoutContext().subtreeLayoutRoot() == this;
    case 1:
        return layoutContext().isSkippedContentForLayout(*this);
    case 2:
        return document().view()->layoutContext().needsFullRepaint();
    case 3:
        return document().view()->layoutContext().isInLayout();
    default:
        return false;
    }
}

void RenderElement::performLayoutContextActionHelper(uint8_t kind) const
{
    if (!kind)
        view().frameView().layoutContext().clearSubtreeLayoutRoot();
    else if (kind == 1)
        view().layoutContext().markForUpdateLayerPositionsAfterSVGTransformChange();
}

void RenderElement::removeOnlyThisLayerHelper(RenderObject& child)
{
    if (auto* modelObject = dynamicDowncast<RenderLayerModelObject>(child); modelObject && modelObject->layer() && modelObject->layer()->parent())
        modelObject->layer()->removeOnlyThisLayer();
}

bool RenderElement::hasEnclosingSVGHiddenContainer() const
{
    return ancestorsOfType<RenderSVGHiddenContainer>(*this).first() != nullptr;
}

bool RenderElement::hasEnclosingHiddenOrResourceContainerForSVG() const
{
    return enclosingLayer()->enclosingHiddenOrResourceContainerForSVG() != nullptr;
}

bool RenderElement::areActiveDOMObjectsSuspended() const
{
    return document().activeDOMObjectsAreSuspended();
}

bool RenderElement::hasOutlineAutoStyleHelper() const
{
    return style().outlineStyle() == OutlineStyle::Auto;
}

RenderObject* RenderElement::attachRendererInternal(RenderPtr<RenderObject> child, RenderObject* beforeChild)
{
    document().incRenderTreeVersion();
    child->setParent(this);
    if (CheckedPtr textChild = dynamicDowncast<RenderText>(*child))
        textChild->inheritStyleFromParent();
    else if (CheckedPtr element = dynamicDowncast<RenderElement>(*child); element && element->isAnonymousBlock()) {
        // An anonymous block uses the first-line style of its parent.
        LayoutIntegration::BoxTreeUpdater::updateFirstLineStyleState(*element);
    }

    if (m_firstChild == beforeChild)
        m_firstChild = child.get();

    if (beforeChild) {
        CheckedPtr previousSibling = beforeChild->previousSibling();
        if (previousSibling)
            previousSibling->setNextSibling(child.get());
        child->setPreviousSibling(previousSibling.get());
        child->setNextSibling(beforeChild);
        beforeChild->setPreviousSibling(child.get());
        return child.release();
    }
    {
        CheckedPtr lastChild = m_lastChild.get();
        if (lastChild)
            lastChild->setNextSibling(child.get());
        child->setPreviousSibling(lastChild.get());
    }
    m_lastChild = child.get();
    return child.release();
}

RenderPtr<RenderObject> RenderElement::detachRendererInternal(RenderObject& renderer)
{
    document().incRenderTreeVersion();
    CheckedPtr parent = renderer.parent();
    ASSERT(parent);
    CheckedPtr nextSibling = renderer.nextSibling();

    if (auto* previousSibling = renderer.previousSibling())
        previousSibling->setNextSibling(nextSibling.get());
    if (nextSibling)
        nextSibling->setPreviousSibling(renderer.previousSibling());

    if (parent->firstChild() == &renderer)
        parent->m_firstChild = nextSibling.get();
    if (parent->lastChild() == &renderer)
        parent->m_lastChild = renderer.previousSibling();

    renderer.setPreviousSibling(nullptr);
    renderer.setNextSibling(nullptr);
    renderer.setParent(nullptr);
    return RenderPtr<RenderObject>(&renderer);
}

RenderLayer* RenderElement::layerParent() const
{
    return RenderLayer::fromOwnerHandle(linkLayerParent());
}

void RenderElement::propagateStyleToAnonymousChildren(StylePropagationType propagationType)
{
    // FIXME: We could save this call when the change only affected non-inherited properties.
    for (CheckedRef elementChild : childrenOfType<RenderElement>(*this)) {
        if (!elementChild->isAnonymous() || elementChild->style().pseudoElementType() || elementChild->isViewTransitionContainingBlock())
            continue;

        auto display = elementChild->style().display();
        bool isBlockOrRuby = is<RenderBlock>(elementChild.get()) || display == Style::DisplayType::InlineRuby || display == Style::DisplayType::RubyBase;
        if (propagationType == StylePropagationType::BlockAndRubyChildren && !isBlockOrRuby)
            continue;

        // RenderFragmentedFlows are updated through the RenderView::styleDidChange function.
        if (is<RenderFragmentedFlow>(elementChild.get()))
            continue;

        auto newStyle = [&] {
            if (display == Style::DisplayType::RubyBase || display == Style::DisplayType::InlineRuby)
                return createAnonymousStyleForRuby(style(), display);
            return Style::ComputedStyle::createAnonymousStyleWithDisplay(style(), display);
        }();

        if (style().specifiesColumns()) {
            if (elementChild->style().specifiesColumns())
                newStyle->inheritColumnPropertiesFrom(style());
            if (elementChild->style().columnSpan() == ColumnSpan::All)
                newStyle->setColumnSpan(ColumnSpan::All);
        }

        updateAnonymousChildStyle(newStyle);

        elementChild->setStyle(WTF::move(newStyle));
    }
}

static inline bool rendererHasBackground(const RenderElement* renderer)
{
    return renderer && renderer->hasBackground();
}

void RenderElement::styleWillChange(Style::Difference diff, const Style::ComputedStyle& newStyle)
{
    ASSERT(settings().shouldAllowUserInstalledFonts() || newStyle.fontDescription().shouldAllowUserInstalledFonts() == AllowUserInstalledFonts::No);

    auto* oldStyle = hasInitializedStyle() ? &style() : nullptr;

    auto updateContentVisibilityDocumentStateIfNeeded = [&] () {
        if (!element())
            return;
        bool contentVisibilityChanged = oldStyle && oldStyle->contentVisibility() != newStyle.contentVisibility();
        if (contentVisibilityChanged) {
            if (oldStyle->contentVisibility() == ContentVisibility::Auto)
                ContentVisibilityDocumentState::unobserve(*protect(element()));
            auto wasSkippedContent = oldStyle->contentVisibility() == ContentVisibility::Hidden ? IsSkippedContent::Yes : IsSkippedContent::No;
            auto isSkippedContent = newStyle.contentVisibility() == ContentVisibility::Hidden ? IsSkippedContent::Yes : IsSkippedContent::No;
            ContentVisibilityDocumentState::updateAnimations(protect(*element()), wasSkippedContent, isSkippedContent);
        }
        if ((contentVisibilityChanged || !oldStyle) && newStyle.contentVisibility() == ContentVisibility::Auto)
            ContentVisibilityDocumentState::observe(*protect(element()));
    };

    if (oldStyle) {
        if (diff >= Style::DifferenceResult::Repaint) {
            // FIXME: It is highly unlikely that a style mutation has effect on both the formatting context the box lives in
            // and the one it establishes but calling only one would require to come up with a list of properties that only affects one or the other.
            if (auto* inlineFormattingContextRoot = dynamicDowncast<RenderBlockFlow>(*this); inlineFormattingContextRoot && inlineFormattingContextRoot->inlineLayout())
                inlineFormattingContextRoot->inlineLayout()->rootStyleWillChange(*inlineFormattingContextRoot, newStyle);
            if (LayoutIntegration::BoxTreeUpdater::isInLiveFormattingContext(*this)) {
                if (auto* lineLayout = LayoutIntegration::LineLayout::containing(*this))
                    lineLayout->styleWillChange(*this, newStyle, diff);
            }
        }
        // If our z-index changes value or our visibility changes,
        // we need to dirty our stacking context's z-order list.
        bool visibilityChanged = visibilityIncludingForceHidden(style()) != visibilityIncludingForceHidden(newStyle)
            || style().usedZIndex() != newStyle.usedZIndex();

        if (visibilityChanged)
            document().invalidateRenderingDependentRegions();

        bool inertChanged = style().effectiveInert() != newStyle.effectiveInert();

        if (visibilityChanged || inertChanged) {
            Ref document = this->document();
            if (CheckedPtr cache = document->existingAXObjectCache())
                cache->onInertOrVisibilityChange(*this);
        }

        // Keep layer hierarchy visibility bits up to date if visibility or skipped content state changes.
        if (visibilityIncludingForceHidden(style()) != visibilityIncludingForceHidden(newStyle)) {
            if (auto* layer = enclosingLayer())
                layer->dirtyVisibleContentStatusIncludingAncestors();
        }

        if (style().usedContentVisibility() != newStyle.usedContentVisibility()) {
            if (auto* layer = enclosingLayer())
                layer->dirtyVisibleContentStatus();
        }

        auto needsInvalidateEventRegion = [&] {
            if (style().usedPointerEvents() != newStyle.usedPointerEvents())
                return true;
#if ENABLE(TOUCH_ACTION_REGIONS)
            if (style().usedTouchAction() != newStyle.usedTouchAction())
                return true;
#endif
            if (style().eventListenerRegionTypes() != newStyle.eventListenerRegionTypes())
                return true;
#if ENABLE(EDITABLE_REGION)
            bool wasEditable = style().usedUserModify() != UserModify::ReadOnly;
            bool isEditable = newStyle.usedUserModify() != UserModify::ReadOnly;
            if (wasEditable != isEditable)
                return protect(page())->shouldBuildEditableRegion();
#endif
            return false;
        };

        if (needsInvalidateEventRegion()) {
            // Usually the event region gets updated as a result of paint invalidation. Here we need to request an update explicitly.
            if (CheckedPtr layer = enclosingLayer())
                layer->invalidateEventRegion(RenderLayer::EventRegionInvalidationReason::Style);
        }

        if (isFloating() && style().floating() != newStyle.floating()) {
            // For changes in float styles, we need to conceivably remove ourselves
            // from the floating objects list.
            downcast<RenderBox>(*this).removeFloatingOrOutOfFlowChildFromBlockLists();
        } else if (isOutOfFlowPositioned() && style().position() != newStyle.position()) {
            // For changes in positioning styles, we need to conceivably remove ourselves
            // from the positioned objects list.
            downcast<RenderBox>(*this).removeFloatingOrOutOfFlowChildFromBlockLists();
        }

        auto invalidateEnclosingFragmentedFlowInfoIfNeeded = [&] {
            if (fragmentedFlowState() == FragmentedFlowState::NotInsideFlow)
                return;
            ASSERT(locateEnclosingFragmentedFlow());
            if (oldStyle->position() == newStyle.position())
                return;
            auto* newContainingBlock = RenderObject::containingBlockForPositionType(newStyle.position(), *this);
            ASSERT(containingBlock() && newContainingBlock);
            if (containingBlock() == newContainingBlock || !newContainingBlock)
                return;
            if (CheckedPtr enclosingFragmentedFlow = locateEnclosingFragmentedFlow(); enclosingFragmentedFlow && !newContainingBlock->isDescendantOf(enclosingFragmentedFlow.get()))
                enclosingFragmentedFlow->removeFlowChildInfo(*this);
        };
        invalidateEnclosingFragmentedFlowInfoIfNeeded();

        // reset style flags
        if (diff == Style::DifferenceResult::Layout || diff == Style::DifferenceResult::LayoutOutOfFlowMovementOnly) {
            setFloating(false);
            clearPositionedState();
        }

        setHorizontalWritingMode(true);
        setHasVisibleBoxDecorations(false);
        setHasNonVisibleOverflow(false);
        setHasTransformRelatedProperty(false);
        setHasReflection(false);
    }

    updateContentVisibilityDocumentStateIfNeeded();

    bool hadOutline = oldStyle && oldStyle->hasOutline();
    bool hasOutline = newStyle.hasOutline();
    if (hadOutline != hasOutline) {
        if (hasOutline)
            view().incrementRendersWithOutline();
        else
            view().decrementRendersWithOutline();
    }

    bool hadNamedPage = oldStyle && oldStyle->pageName().isCustomIdent();
    bool hasNamedPage = newStyle.pageName().isCustomIdent();
    if (hadNamedPage != hasNamedPage) {
        if (hasNamedPage)
            view().frameView().layoutContext().incrementRenderersWithNamedPage();
        else
            view().frameView().layoutContext().decrementRenderersWithNamedPage();
    }

    bool hadPixelMovingFilter = oldStyle && oldStyle->filter().hasFilterThatMovesPixels();
    bool hasPixelMovingFilter = newStyle.filter().hasFilterThatMovesPixels();
    if (hadPixelMovingFilter != hasPixelMovingFilter) {
        if (hasPixelMovingFilter)
            view().incrementRenderersWithPixelMovingFilter();
        else
            view().decrementRenderersWithPixelMovingFilter();
    }

    bool newStyleSlowScroll = false;
    if (Style::hasImageWithAttachment(newStyle.backgroundLayers(), FillAttachment::FixedBackground) && !settings().fixedBackgroundsPaintRelativeToDocument()) {
        newStyleSlowScroll = true;
        bool drawsRootBackground = isDocumentElementRenderer() || (isBody() && !rendererHasBackground(document().documentElement()->renderer()));
        if (drawsRootBackground && Style::hasEntirelyFixedBackground(newStyle.backgroundLayers()) && view().compositor().supportsFixedRootBackgroundCompositing())
            newStyleSlowScroll = false;
    }

    if (view().frameView().hasSlowRepaintObject(*this)) {
        if (!newStyleSlowScroll)
            view().frameView().removeSlowRepaintObject(*this);
    } else if (newStyleSlowScroll)
        view().frameView().addSlowRepaintObject(*this);

    if (isDocumentElementRenderer() || isBody())
        view().frameView().updateExtendBackgroundIfNecessary();
}

inline void RenderCounter::rendererStyleChanged(RenderElement& renderer, const Style::ComputedStyle* oldStyle, const Style::ComputedStyle& newStyle)
{
    if ((!oldStyle || oldStyle->usedCounterDirectives().map.isEmpty()) && newStyle.usedCounterDirectives().map.isEmpty())
        return;

    rendererStyleChangedSlowCase(renderer, oldStyle, newStyle);
}

void RenderElement::styleDidChange(Style::Difference diff, const Style::ComputedStyle* oldStyle)
{
    RefPtr protectedElement = element();
    if (protectedElement && protectedElement->shouldNotifyTextManipulationControllerIfDisplayed() && !isSkippedContent()) {
        protectedElement->clearShouldNotifyTextManipulationControllerIfDisplayed();
        if (auto* textManipulationController = document().textManipulationControllerIfExists())
            textManipulationController->didAddOrCreateRendererForNode(*protectedElement);
    }

    auto registerImages = [this](auto* style, auto* oldStyle) {
        if (!style && !oldStyle)
            return;
        if ((style && Style::hasImageInAnyLayer(style->backgroundLayers())) || (oldStyle && Style::hasImageInAnyLayer(oldStyle->backgroundLayers())))
            updateFillImages(oldStyle ? &oldStyle->backgroundLayers() : nullptr, style ? &style->backgroundLayers() : nullptr);
        if ((style && Style::hasImageInAnyLayer(style->maskLayers())) || (oldStyle && Style::hasImageInAnyLayer(oldStyle->maskLayers())))
            updateFillImages(oldStyle ? &oldStyle->maskLayers() : nullptr, style ? &style->maskLayers() : nullptr);
        updateImage(oldStyle ? oldStyle->borderImageSource().tryStyleImage().get() : nullptr, style ? style->borderImageSource().tryStyleImage().get() : nullptr);
        updateImage(oldStyle ? oldStyle->maskBorderSource().tryStyleImage().get() : nullptr, style ? style->maskBorderSource().tryStyleImage().get() : nullptr);
        updateShapeImage(oldStyle ? &oldStyle->shapeOutside() : nullptr, style ? &style->shapeOutside() : nullptr);
    };

    registerImages(&style(), oldStyle);

    // Are there other pseudo-elements that need the resources to be registered?
    registerImages(style().pseudoElementStyle({ PseudoElementType::FirstLine }), oldStyle ? oldStyle->pseudoElementStyle({ PseudoElementType::FirstLine }) : nullptr);

    SVGRenderSupport::styleChanged(*this, oldStyle);

    if (diff >= Style::DifferenceResult::Repaint) {
        updateReferencedSVGResources();
        if (oldStyle && diff <= Style::DifferenceResult::RepaintLayer)
            repaintClientsOfReferencedSVGResources();
    }

    if (!parent())
        return;

    // When effective style containment changes, quote and counter scoping
    // boundaries change, so all quotes and the counter tree need to be recalculated.
    if (oldStyle && element()) {
        bool oldAppliesStyleContainment = Style::ContainmentChecker { *oldStyle, *element() }.shouldApplyStyleContainment();
        if (oldAppliesStyleContainment != shouldApplyStyleContainment()) {
            view().setHasQuotesNeedingUpdate(true);
            view().setHasCounterTreeNeedingUpdate(true);
        }
    }

    if (diff == Style::DifferenceResult::Layout || diff == Style::DifferenceResult::Overflow) {
        RenderCounter::rendererStyleChanged(*this, oldStyle, style());

        // If the object already needs layout, then setNeedsLayout won't do
        // any work. But if the containing block has changed, then we may need
        // to mark the new containing blocks for layout. The change that can
        // directly affect the containing block of this object is a change to
        // the position style.
        if (needsLayout() && oldStyle && oldStyle->position() != style().position())
            scheduleLayout(markContainingBlocksForLayout());
    }

    setNeedsLayoutForStyleDifference(diff, oldStyle);

    // In paginated layout, descendants with page auto use this page value, and their break points are checked when their parent lays out.
    if (oldStyle && oldStyle->pageName() != style().pageName() && document().paginated()) {
        for (CheckedRef descendant : descendantsOfType<RenderBox>(*this))
            descendant->setNeedsLayout(MarkingBehavior::OnlyThis);
    }

    if (isOutOfFlowPositioned() && oldStyle && oldStyle->originalDisplay().isBlockType() != style().originalDisplay().isBlockType()) {
        if (CheckedPtr ancestor = RenderObject::containingBlockForPositionType(PositionType::Static, *this)) {
            ancestor->setNeedsLayout();
            ancestor->setOutOfFlowChildNeedsStaticPositionLayout();
        }
    }

    // Don't check for repaint here; we need to wait until the layer has been
    // updated by subclasses before we know if we have to repaint (in setStyle()).

#if !PLATFORM(IOS_FAMILY)
    if (oldStyle && oldStyle->cursor() != style().cursor())
        frame().eventHandler().scheduleCursorUpdate();
#endif

    bool hadOutlineAuto = oldStyle && oldStyle->outlineStyle() == OutlineStyle::Auto;
    bool hasOutlineAuto = style().outlineStyle() == OutlineStyle::Auto;
    if (hasOutlineAuto != hadOutlineAuto) {
        updateOutlineAutoAncestor(hasOutlineAuto);
        issueRepaintForOutlineAuto(hasOutlineAuto ? usedStyle().outlineSize() : Style::effectiveOutlineSize(*oldStyle, oldStyle->usedZoomForLength(), style().deviceScaleFactor()));
    }

    auto isLayoutDiff = [](Style::Difference diff) {
        switch (diff.result) {
        case Style::DifferenceResult::Equal:
        case Style::DifferenceResult::Repaint:
        case Style::DifferenceResult::RepaintIfText:
        case Style::DifferenceResult::RepaintLayer:
        case Style::DifferenceResult::NewStyle:
            return false;
        case Style::DifferenceResult::Overflow:
        case Style::DifferenceResult::RecompositeLayer:
            return diff.contextSensitiveProperties.contains(Style::DifferenceContextSensitiveProperty::Transform);
        case Style::DifferenceResult::LayoutOutOfFlowMovementOnly:
        case Style::DifferenceResult::OverflowAndOutOfFlowMovement:
        case Style::DifferenceResult::Layout:
            return true;
        }
        return false;
    };

    if (settings().cssScrollAnchoringEnabled() && isLayoutDiff(diff) && style().scrollAnchoringSuppressionStyleDidChange(oldStyle)) {
        auto findNearestScrollAnchoringController = [](const RenderElement& renderer) -> CheckedPtr<ScrollAnchoringController> {
            // At this point we can't find the appropriate enclosing ScrollAnchoringController, because we haven't done layout.
            // We will, however, have created a ScrollAnchoringController for potentially scrollable ancestors, so store
            // the bit there. It will be propagated later. FIXME: Propagation not implemented yet.
            // Note that this doesn't do a containing block walk; the spec talks about "element within the scrollable element".
            for (CheckedPtr ancestor = renderer.parent(); ancestor; ancestor = ancestor->parent()) {
                if (ancestor->hasLayer()) {
                    if (CheckedPtr scrollableArea = downcast<RenderLayerModelObject>(*ancestor).layer()->scrollableArea()) {
                        if (CheckedPtr controller = scrollableArea->scrollAnchoringController())
                            return controller;
                    }
                }
            }
            return protect(renderer.view().frameView())->scrollAnchoringController();
        };

        // https://drafts.csswg.org/css-scroll-anchoring/#suppression-triggers
        // Any change to the computed value of the position property...
        if (style().outOfFlowPositionStyleDidChange(oldStyle)) {
            if (CheckedPtr controller = findNearestScrollAnchoringController(*this))
                controller->notifyChildHadSuppressingStyleChange(*this);
        }

        LOG_WITH_STREAM(ScrollAnchoring, stream << "RenderElement::styleDidChange: scroll anchoring suppression style change on " << *this);
        setScrollAnchoringSuppressionStyleChanged(true);
    }
}

void RenderElement::willBeDestroyed()
{
#if ENABLE(CONTENT_CHANGE_OBSERVER)
    if (!renderTreeBeingDestroyed() && element())
        protect(protect(document())->contentChangeObserver())->rendererWillBeDestroyed(protect(*element()));
#endif
    if (Style::hasImageWithAttachment(style().backgroundLayers(), FillAttachment::FixedBackground) && !settings().fixedBackgroundsPaintRelativeToDocument())
        protect(view().frameView())->removeSlowRepaintObject(*this);

    unregisterForVisibleInViewportCallback();

    if (hasCounterNodeMap())
        RenderCounter::destroyCounterNodes(*this);

    RenderObject::willBeDestroyed();

    clearSubtreeLayoutRootIfNeeded();

    auto unregisterImages = [&](const Style::ComputedStyle& style) {
        forEachRegisteredImageInStyle(style, [&](Style::Image& image) {
            image.removeClient(styleImageClient());
        });
    };

    if (hasInitializedStyle()) {
        unregisterImages(style());

        if (protect(style())->hasOutline())
            view().decrementRendersWithOutline();

        if (style().filter().hasFilterThatMovesPixels())
            view().decrementRenderersWithPixelMovingFilter();

        if (style().pageName().isCustomIdent())
            view().frameView().layoutContext().decrementRenderersWithNamedPage();

        if (CheckedPtr firstLineStyle = style().pseudoElementStyle({ PseudoElementType::FirstLine }))
            unregisterImages(*firstLineStyle);
    }

    if (m_hasPausedImageAnimations)
        protect(view())->removeRendererWithPausedImageAnimations(*this);

    if (style().contentVisibility() == ContentVisibility::Auto && element())
        ContentVisibilityDocumentState::rendererWillBeDestroyed(*protect(element()));
}

void RenderElement::setNeedsOutOfFlowMovementLayout(const Style::ComputedStyle* oldStyle)
{
    ASSERT(!isSetNeedsLayoutForbidden());
    if (needsOutOfFlowMovementLayout())
        return;
    InspectorInstrumentation::willInvalidateLayout(*this);
    setNeedsOutOfFlowMovementLayoutBit(true);
    scheduleLayout(markContainingBlocksForLayout());
    if (hasLayer()) {
        if (oldStyle && Style::differenceRequiresLayerRepaint(style(), *oldStyle, downcast<RenderLayerModelObject>(*this).layer()->isComposited()))
            setLayerNeedsFullRepaint();
        else
            setLayerNeedsFullRepaintForOutOfFlowMovementLayout();
    }
}

void RenderElement::clearChildNeedsLayout()
{
    setNormalChildNeedsLayoutBit(false);
    setOutOfFlowChildNeedsLayoutBit(false);
    setNeedsSimplifiedNormalFlowLayoutBit(false);
    setNeedsOutOfFlowMovementLayoutBit(false);
    setOutOfFlowChildNeedsStaticPositionLayoutBit(false);
}

void RenderElement::setNeedsLayoutForStyleDifference(Style::Difference diff, const Style::ComputedStyle* oldStyle)
{
    if (diff == Style::DifferenceResult::Layout)
        setNeedsLayoutAndInvalidateContentLogicalWidths();
    else if (diff == Style::DifferenceResult::LayoutOutOfFlowMovementOnly)
        setNeedsOutOfFlowMovementLayout(oldStyle);
    else if (diff == Style::DifferenceResult::OverflowAndOutOfFlowMovement) {
        setNeedsOutOfFlowMovementLayout(oldStyle);
        setNeedsLayoutForOverflowChange();
    } else if (diff == Style::DifferenceResult::Overflow)
        setNeedsLayoutForOverflowChange();
    else if (diff < Style::DifferenceResult::LayoutOutOfFlowMovementOnly && diff.contextSensitiveProperties.contains(Style::DifferenceContextSensitiveProperty::Transform))
        setContainingBlockNeedsLayoutForOverflowChange();
}

static inline void paintPhase(RenderElement& element, PaintPhase phase, PaintInfo& paintInfo, const LayoutPoint& childPoint)
{
    paintInfo.phase = phase;
    element.paint(paintInfo, childPoint);
}

void RenderElement::paintAsInlineBlock(PaintInfo& paintInfo, const LayoutPoint& childPoint)
{
    // Paint all phases atomically, as though the element established its own stacking context.
    // (See Appendix E.2, section 6.4 on inline block/table/replaced elements in the CSS2.1 specification.)
    // This is also used by other elements (e.g. flex items and grid items).
    PaintPhase paintPhaseToUse = isExcludedAndPlacedInBorder() ? paintInfo.phase : PaintPhase::Foreground;
    bool paintsAllPhasesAtomically = paintInfo.phase == PaintPhase::Selection
        || paintInfo.phase == PaintPhase::TextClip
        || paintInfo.phase == PaintPhase::EventRegion
        || paintInfo.phase == PaintPhase::Accessibility
#if ENABLE(AX_CUSTOM_COLOR_MODE)
        || paintInfo.phase == PaintPhase::AXCustomColorComputeBackdrops
        || paintInfo.phase == PaintPhase::AXCustomColorCollectBackgrounds
#endif
        ;
    if (paintsAllPhasesAtomically)
        paint(paintInfo, childPoint);
    else if (paintInfo.phase == paintPhaseToUse) {
        paintPhase(*this, PaintPhase::BlockBackground, paintInfo, childPoint);
        paintPhase(*this, PaintPhase::ChildBlockBackgrounds, paintInfo, childPoint);
        paintPhase(*this, PaintPhase::Float, paintInfo, childPoint);
        paintPhase(*this, PaintPhase::Foreground, paintInfo, childPoint);
        paintPhase(*this, PaintPhase::Outline, paintInfo, childPoint);

        // Reset |paintInfo| to the original phase.
        paintInfo.phase = paintPhaseToUse;
    }
}

IntBoxExtent RenderElement::computeFilterOutsets() const
{
    if (!hasFilter())
        return { };

    auto zoom = style().usedZoomForLength();

    if (auto outsets = style().filter().calculateOutsets(zoom))
        return *outsets;

    // FIXME: Need to compute outsets for reference filters: webkit.org/b/237538.
    return { };
}

template<typename FillLayers> static bool mustRepaintFillLayers(const RenderElement& renderer, const FillLayers& layers)
{
    // Nobody will use multiple layers without wanting fancy positioning.
    if (layers.usedLength() > 1)
        return true;

    auto& layer = layers.usedFirst();

    // Make sure we have a valid image.
    RefPtr image = layer.image().tryStyleImage();
    if (!image || !image->canRender(&renderer))
        return false;

    if (!layer.positionX().isKnownZero() || !layer.positionY().isKnownZero())
        return true;

    return WTF::switchOn(layer.size(),
        [](const CSS::Keyword::Contain&) {
            return true;
        },
        [](const CSS::Keyword::Cover&) {
            return true;
        },
        [&](const Style::BackgroundSize::LengthSize& size) {
            if (size.width().isPercentOrCalculated() || size.height().isPercentOrCalculated())
                return true;
            // If the image has neither an intrinsic width nor an intrinsic height, its size is determined as for 'contain'.
            if ((size.width().isAuto() || size.height().isAuto()) && image->isGeneratedImage())
                return true;
            return false;
        }
    );
}

bool RenderElement::mustFullRepaintOnSizeChangeHelper(LayoutRect oldOutlineBounds, LayoutRect newOutlineBounds) const
{
    if (hasMask() && mustRepaintFillLayers(*this, style().maskLayers()))
        return true;
    if (usedStyle().hasBorderRadius()
        && BorderShape::shapeForBorderRect(usedStyle(), oldOutlineBounds).radii() != BorderShape::shapeForBorderRect(usedStyle(), newOutlineBounds).radii()) {
        return true;
    }
    if (!hasVisibleBoxDecorations())
        return false;
    if (mustRepaintFillLayers(*this, style().backgroundLayers()))
        return true;
    return style().border().hasBorder() && borderImageIsLoadedAndCanBeRendered();
}

RenderElement::RepaintDecorationMetrics RenderElement::repaintDecorationMetricsHelper() const
{
    CheckedRef style = this->style();
    auto zoom = style->usedZoomForLength();
    auto insetShadowExtent = Style::shadowInsetExtent(style->boxShadow(), zoom);
    auto [shadowLeft, shadowRight] = Style::shadowHorizontalExtent(style->boxShadow(), zoom);
    auto [shadowTop, shadowBottom] = Style::shadowVerticalExtent(style->boxShadow(), zoom);
    LayoutUnit borderRightExtent;
    LayoutUnit borderBottomExtent;
    if (auto* renderBox = dynamicDowncast<RenderBox>(*this)) {
        auto borderBoxSize = renderBox->borderBoxSize();
        borderRightExtent = std::max({ renderBox->borderRight(), renderBox->usedStyle().borderTopRightRadius(borderBoxSize).width(), renderBox->usedStyle().borderBottomRightRadius(borderBoxSize).width() });
        borderBottomExtent = std::max({ renderBox->borderBottom(), renderBox->usedStyle().borderBottomLeftRadius(borderBoxSize).height(), renderBox->usedStyle().borderBottomRightRadius(borderBoxSize).height() });
    }
    return {
        LayoutUnit { usedStyle().outlineSize() },
        LayoutUnit { usedStyle().outlineOffset() },
        borderRightExtent,
        borderBottomExtent,
        insetShadowExtent.right(),
        insetShadowExtent.bottom(),
        shadowLeft,
        shadowRight,
        shadowTop,
        shadowBottom,
    };
}

bool RenderElement::repaintAfterLayoutIfNeeded(SingleThreadWeakPtr<const RenderLayerModelObject>&& repaintContainer, RequiresFullRepaint requiresFullRepaint, const RepaintRects& oldRects, const RepaintRects& newRects)
{
    return repaintAfterLayoutIfNeededBody(repaintContainer.get(), requiresFullRepaint, oldRects, newRects);
}

bool RenderElement::borderImageIsLoadedAndCanBeRendered() const
{
    ASSERT(style().border().hasBorder());

    RefPtr borderImage = style().borderImageSource().tryStyleImage();
    return borderImage && borderImage->canRender(this) && borderImage->isLoaded(this);
}

bool RenderElement::mayCauseRepaintInsideViewport(const IntRect* optionalViewportRect) const
{
    return mayCauseRepaintInsideViewportBody(optionalViewportRect != nullptr, optionalViewportRect ? *optionalViewportRect : IntRect { });
}

void RenderElement::imageFrameAvailable(const Style::Image& image)
{
    if (RefPtr element = this->element()) {
        if (RefPtr cachedImage = image.cachedImage(); cachedImage && protect(cachedImage->image())->isBitmapImage())
            element->dispatchWebKitImageReadyEventForTesting();
    }
}

void RenderElement::imageAnimationPaused(const Style::Image&)
{
    protect(view())->addRendererWithPausedImageAnimations(*this);
}

bool RenderElement::isShowingImageVisiblyInDocument(const Document& document) const
{
    return &this->document() == &document && isVisibleInViewport();
}

void RenderElement::imageFinishedLoading(const Style::Image& image)
{
    imageContentChanged(image);
}

bool RenderElement::allowsAnimation() const
{
    if (RefPtr imageElement = dynamicDowncast<HTMLImageElement>(element()))
        return imageElement->allowsAnimation();
    return page().imageAnimationEnabled();
}

Ref<ImageAnimationTimeline> RenderElement::imageAnimationTimeline() const
{
    if (RefPtr imageElement = dynamicDowncast<HTMLImageElement>(element()))
        return imageElement->imageAnimationTimeline();
    return page().imageAnimationTimeline();
}

void RenderElement::imageContentChanged(const Style::Image& image)
{
#if HAVE(SUPPORT_HDR_DISPLAY)
    bool hasHDRContent = image.hasHDRContent();

    if (!document().hasHDRContent()) {
        if (hasHDRContent)
            protect(document())->setHasHDRContent();
    }

    if (document().hasHDRContent()) {
        if (hasHDRContent) {
            RefPtr element = this->element();
            if (element)
                element->invalidateStyleAndLayerComposition();
        }

        if (CheckedPtr layer = enclosingLayer()) {
            auto changeType = hasHDRContent ? ContentChangeType::HDRImage : ContentChangeType::Image;
            layer->contentChanged(changeType);
        }
    }
#else
    UNUSED_PARAM(image);
#endif
}

void RenderElement::scheduleRenderingUpdateForImage(const Style::Image& image)
{
    if (RefPtr cachedImage = image.cachedImage())
        protect(protect(document())->cachedResourceLoader())->scheduleRenderingUpdateForImage(*cachedImage);
}

bool RenderElement::repaintForPausedImageAnimationsIfNeeded(const IntRect& visibleRect)
{
    ASSERT(m_hasPausedImageAnimations);

    bool hasAnimation = false;
    forEachStyleImage([&](Style::Image& image) {
        hasAnimation = hasAnimation || image.hasAnimation();
    });
    if (!hasAnimation)
        return true;

    if (!allowsAnimation() || !isVisibleInDocumentRect(visibleRect))
        return false;

    repaint();

    forEachStyleImage([](Style::Image& image) {
        image.startAnimation();
    });

    // For directly-composited animated GIFs it does not suffice to call repaint() to resume animation. We need to mark the image as changed.
    if (CheckedPtr modelObject = dynamicDowncast<RenderBoxModelObject>(*this))
        modelObject->contentChanged(ContentChangeType::Image);

    return true;
}

const Style::ComputedStyle* RenderElement::lazyPseudoElementStyle(const Style::PseudoElementIdentifier& pseudoElementIdentifier, const Style::ComputedStyle* parentStyle) const
{
    ASSERT(Style::isHighlightPseudoElement(pseudoElementIdentifier.type) || pseudoElementIdentifier.type == PseudoElementType::InternalWritingSuggestions);

    // hasPseudoStyle is only tracked for public pseudo types.
    if (allPublicPseudoElementTypes.contains(pseudoElementIdentifier.type) && !style().hasPseudoStyle(pseudoElementIdentifier.type))
        return nullptr;

    auto* cachedStyle = style().pseudoElementStyle(pseudoElementIdentifier);
    if (cachedStyle)
        return cachedStyle;

    std::unique_ptr<Style::ComputedStyle> result = resolvePseudoElementStyle(pseudoElementIdentifier, parentStyle);
    if (result) {
        return protect(const_cast<Style::ComputedStyle&>(style()))->addPseudoElementStyle(WTF::move(result));
    }
    return nullptr;
}

std::unique_ptr<Style::ComputedStyle> RenderElement::resolvePseudoElementStyle(const Style::PseudoElementRequest& pseudoElementRequest, const Style::ComputedStyle* parentStyle, const Style::ComputedStyle* ownStyle) const
{
    if (allPublicPseudoElementTypes.contains(pseudoElementRequest.type()) && !ownStyle && !style().hasPseudoStyle(pseudoElementRequest.type()))
        return nullptr;

    if (!parentStyle) {
        ASSERT(!ownStyle);
        parentStyle = &style();
    }

    if (isAnonymous())
        return nullptr;

    Ref element = *this->element();
    Ref styleResolver = element->styleResolver();

    auto resolvedStyle = styleResolver->styleForPseudoElement(element, pseudoElementRequest, { parentStyle });
    if (!resolvedStyle)
        return nullptr;

    Style::loadPendingResources(protect(*resolvedStyle->style), protect(document()), element.ptr());

    return WTF::move(resolvedStyle->style);
}

RenderElement* RenderElement::rendererForPseudoStyleAcrossShadowBoundary() const
{
    if (auto* root = element()->containingShadowRoot()) {
        if (root->mode() == ShadowRootMode::UserAgent) {
            auto* currentElement = element()->shadowHost();
            // When an element has display: contents, this element doesn't have a renderer
            // and its children will render as children of the parent element.
            while (currentElement && currentElement->hasDisplayContents())
                currentElement = currentElement->parentElement();
            if (currentElement)
                return currentElement->renderer();
        }
    }

    return nullptr;
}

const Style::ComputedStyle* RenderElement::textSegmentPseudoStyle(PseudoElementType pseudoElementType) const
{
    if (isAnonymous())
        return nullptr;

    if (auto* pseudoStyle = lazyPseudoElementStyle({ pseudoElementType })) {
        // We intentionally return the pseudo style here if it exists before ascending to the
        // shadow host element. This allows us to apply pseudo styles in user agent shadow
        // roots, instead of always deferring to the shadow host's selection pseudo style.
        return pseudoStyle;
    }

    if (auto* renderer = rendererForPseudoStyleAcrossShadowBoundary())
        return renderer->lazyPseudoElementStyle({ pseudoElementType });

    return nullptr;
}

template<typename Property>
Color RenderElement::selectionColor() const
{
    // If the element is unselectable, or we are only painting the selection,
    // don't override the foreground color with the selection foreground color.
    if (style().usedUserSelect() == UserSelect::None
        || (view().frameView().paintBehavior().containsAny({ PaintBehavior::SelectionOnly, PaintBehavior::SelectionAndBackgroundsOnly })))
        return Color();

    if (CheckedPtr pseudoStyle = selectionPseudoStyle(); pseudoStyle && pseudoStyle->hasAuthorHighlightColors()) {
        Style::ColorPropertyResolver<Style::ColorPropertyTraits<Property>> colorPropertyResolver { *pseudoStyle };
        auto color = colorPropertyResolver.visitedDependentColorApplyingColorFilter();
        if (!color.isValid())
            color = pseudoStyle->visitedDependentColorApplyingColorFilter();
        return color;
    }

    auto styleColorOptions = this->styleColorOptions(StyleColorOptionsPurpose::Rendering);

    if (frame().selection().isFocusedAndActive())
        return theme().activeSelectionForegroundColor(styleColorOptions);
    return theme().inactiveSelectionForegroundColor(styleColorOptions);
}

const Style::ComputedStyle* RenderElement::selectionPseudoStyle() const
{
    return textSegmentPseudoStyle(PseudoElementType::Selection);
}

Color RenderElement::selectionForegroundColor() const
{
    return selectionColor<PropertyNameConstant<CSSPropertyID::WebkitTextFillColor>>();
}

Color RenderElement::selectionEmphasisMarkColor() const
{
    return selectionColor<PropertyNameConstant<CSSPropertyID::TextEmphasisColor>>();
}

Color RenderElement::selectionBackgroundColor() const
{
    if (style().usedUserSelect() == UserSelect::None)
        return Color();

    auto styleColorOptions = this->styleColorOptions(StyleColorOptionsPurpose::Rendering);

    if (frame().selection().shouldShowBlockCursor() && frame().selection().isCaret())
        return theme().transformSelectionBackgroundColor(protect(style())->visitedDependentColorApplyingColorFilter(), styleColorOptions);

    auto pseudoStyleCandidate = this;
    if (pseudoStyleCandidate->isAnonymous())
        pseudoStyleCandidate = pseudoStyleCandidate->firstNonAnonymousAncestor();

    if (pseudoStyleCandidate) {
        CheckedPtr pseudoStyle = pseudoStyleCandidate->selectionPseudoStyle();
        if (pseudoStyle && pseudoStyle->hasAuthorHighlightColors() && pseudoStyle->visitedDependentUsedBackgroundColorApplyingColorFilter().isValid())
            return theme().transformSelectionBackgroundColor(pseudoStyle->visitedDependentUsedBackgroundColorApplyingColorFilter(), styleColorOptions);
    }

    if (frame().selection().isFocusedAndActive())
        return theme().activeSelectionBackgroundColor(styleColorOptions);
    return theme().inactiveSelectionBackgroundColor(styleColorOptions);
}

const Style::ComputedStyle* RenderElement::spellingErrorPseudoStyle() const
{
    return textSegmentPseudoStyle(PseudoElementType::SpellingError);
}

const Style::ComputedStyle* RenderElement::grammarErrorPseudoStyle() const
{
    return textSegmentPseudoStyle(PseudoElementType::GrammarError);
}

const Style::ComputedStyle* RenderElement::targetTextPseudoStyle() const
{
    return textSegmentPseudoStyle(PseudoElementType::TargetText);
}

FloatPoint RenderElement::svgTextOrLayerNominalLocationHelper() const
{
    if (auto* text = RenderSVGText::locateRenderSVGTextAncestor(*this))
        return text->nominalSVGLayoutLocation();
    if (auto* modelObject = dynamicDowncast<RenderLayerModelObject>(*this))
        return modelObject->nominalSVGLayoutLocation();
    return { };
}

FloatRect RenderElement::localToAbsoluteStrokeBoundingBoxHelper() const
{
    return localToAbsoluteQuad(strokeBoundingBoxInLocalCoordinates(), MapCoordinatesMode::UseTransforms).boundingBox();
}

RenderElement::AnchorPointResult RenderElement::localToAbsolutePointWithFixedHelper(const RenderObject& renderer, FloatPoint point) const
{
    bool insideFixed = false;
    auto mapped = renderer.localToAbsolute(point, MapCoordinatesMode::UseTransforms, &insideFixed);
    return { mapped, insideFixed, true };
}

bool RenderElement::isNodeEqualToElementHelper(const RenderObject& renderer) const
{
    return renderer.node() && renderer.node() == element();
}

bool RenderElement::textHasLeftmostTextBoxHelper(const RenderObject& renderer) const
{
    auto* textRenderer = dynamicDowncast<RenderText>(renderer);
    return textRenderer && InlineIterator::lineLeftmostTextBoxFor(*textRenderer);
}

LayoutRect RenderElement::textLinesBoundingBoxHelper(const RenderObject& renderer) const
{
    auto* textRenderer = dynamicDowncast<RenderText>(renderer);
    return textRenderer ? textRenderer->linesBoundingBox() : LayoutRect { };
}

LayoutRect RenderElement::absoluteAnchorRect(bool* insideFixed) const
{
    auto result = absoluteAnchorRectBody();
    if (insideFixed)
        *insideFixed = result.insideFixed;
    return result.rect;
}

MarginRect RenderElement::absoluteAnchorRectWithScrollMargin(bool* insideFixed) const
{
    auto anchorRect = absoluteAnchorRect(insideFixed);

    auto& scrollMarginBox = style().scrollMarginBox();
    if (Style::isZero(scrollMarginBox))
        return { anchorRect, anchorRect };

    // The scroll snap specification says that the scroll-margin should be applied in the
    // coordinate system of the scroll container and applied to the rectangular bounding
    // box of the transformed border box of the target element.
    // See https://www.w3.org/TR/css-scroll-snap-1/#scroll-margin.
    auto marginRect = anchorRect;
    marginRect.expand(Style::extentForRect(scrollMarginBox, anchorRect, style().usedZoomForLength()));
    return { marginRect, anchorRect };
}

void RenderElement::paintOutline(PaintInfo& paintInfo, const LayoutRect& paintRect)
{
    if (paintInfo.context().paintingDisabled())
        return;

    if (!hasOutline())
        return;

    Paint::OutlinePainter { paintInfo }.paintOutline(*this, paintRect);
}

void RenderElement::issueRepaintForOutlineAuto(float outlineSize)
{
    auto focusRingRects = Paint::OutlinePainter::collectFocusRingRects(*this, LayoutPoint(), containerForRepaint().renderer.get());

    LayoutRect repaintRect;
    for (auto rect : focusRingRects) {
        rect.inflate(outlineSize);
        repaintRect.unite(rect);
    }
    repaintRectangle(repaintRect);
}

RenderElement* RenderElement::multiColumnSpannerIfPlaceholderHelper() const
{
    if (auto* placeholder = dynamicDowncast<RenderMultiColumnSpannerPlaceholder>(*this))
        return placeholder->spanner();
    return nullptr;
}

void RenderElement::setHasOutlineAutoAncestorHelper(RenderObject& renderer, bool hasOutlineAuto)
{
    renderer.setHasOutlineAutoAncestor(hasOutlineAuto);
}

void RenderElement::pushOntoGeometryMap(RenderGeometryMap& geometryMap, const RenderLayerModelObject* repaintContainer, RenderElement* container, bool containerSkipped) const
{
    bool isFixedPos = isFixedPositioned();
    LayoutSize adjustmentForSkippedAncestor;
    if (containerSkipped) {
        // There can't be a transform between repaintContainer and container, because transforms create containers, so it should be safe
        // to just subtract the delta between the ancestor and container.
        adjustmentForSkippedAncestor = -repaintContainer->offsetFromAncestorContainer(*container);
    }

    bool offsetDependsOnPoint = false;
    LayoutSize containerOffset = offsetFromContainer(*container, LayoutPoint(), &offsetDependsOnPoint);

    bool preserve3D = participatesInPreserve3D();
    if (shouldUseTransformFromContainer(container) && (geometryMap.mapCoordinatesFlags() & MapCoordinatesMode::UseTransforms)) {
        TransformationMatrix t;
        getTransformFromContainer(containerOffset, t);
        t.translateRight(adjustmentForSkippedAncestor.width(), adjustmentForSkippedAncestor.height());

        geometryMap.push(this, t, preserve3D, offsetDependsOnPoint, isFixedPos, isTransformed());
    } else {
        containerOffset += adjustmentForSkippedAncestor;
        geometryMap.push(this, containerOffset, preserve3D, offsetDependsOnPoint, isFixedPos, isTransformed());
    }
}

const RenderElement* RenderElement::pushMappingToContainer(const RenderLayerModelObject* ancestorToStopAt, RenderGeometryMap& geometryMap) const
{
    ASSERT_UNUSED(ancestorToStopAt, ancestorToStopAt != this);

    auto* container = parent();
    if (!container)
        return nullptr;

    // FIXME: this should call offsetFromContainer to share code, but I'm not sure it's ever called.
    LayoutSize offset;
    if (auto* box = dynamicDowncast<RenderBox>(*container))
        offset = -toLayoutSize(box->scrollPosition());

    geometryMap.push(this, offset, false);

    return container;
}

RenderBoxModelObject* RenderElement::offsetParent() const
{
    // If any of the following holds true return null and stop this algorithm:
    // A is the root element.
    // A is the HTML body element.
    // The computed value of the position property for element A is fixed.
    if (isDocumentElementRenderer() || isBody() || (isFixedPositioned() && is<RenderView>(container())))
        return nullptr;

    // If A is an area HTML element which has a map HTML element somewhere in the ancestor
    // chain return the nearest ancestor map HTML element and stop this algorithm.
    // FIXME: Implement!

    // Return the nearest ancestor element of A for which at least one of the following is
    // true and stop this algorithm if such an ancestor is found:
    //     * The element is a containing block of absolutely-positioned descendants (regardless
    //       of whether there are any absolutely-positioned descendants).
    //     * The element is a containing block of fixed-positioned descendants.
    //     * It is the HTML body element.
    //     * The computed value of the position property of A is static and the ancestor
    //       is one of the following HTML elements: td, th, or table.
    //     * Our own extension: if there is a difference in the effective zoom

    bool skipTables = isPositioned();
    float currZoom = style().usedZoom();
    auto* current = parent();
    while (current && (!current->element() || (!current->isBody() && !(isFixedPositioned() ? current->canContainFixedPositionObjects() : current->canContainAbsolutelyPositionedObjects())))) {
        auto* element = current->element();
        if (!skipTables && isAnyOf<HTMLTableElement, HTMLTableCellElement>(element))
            break;

        float newZoom = current->style().usedZoom();
        if (currZoom != newZoom)
            break;
        currZoom = newZoom;
        current = current->parent();
    }

    return dynamicDowncast<RenderBoxModelObject>(current);
}

bool RenderElement::hasViewTransitionName() const
{
    return !style().viewTransitionName().isNone();
}

ImageOrientation RenderElement::imageOrientation() const
{
    auto* imageElement = dynamicDowncast<HTMLImageElement>(element());
    return (imageElement && !imageElement->allowsOrientationOverride())
        ? ImageOrientation(ImageOrientation::Orientation::FromImage)
        : Style::toPlatform(style().imageOrientation());
}

void RenderElement::adjustFragmentedFlowStateOnContainingBlockChangeIfNeeded(const Style::ComputedStyle& oldStyle, const Style::ComputedStyle& newStyle)
{
    if (fragmentedFlowState() == FragmentedFlowState::NotInsideFlow)
        return;

    // Make sure we invalidate the containing block cache for flows when the contianing block context changes
    // so that styleDidChange can safely use RenderBlock::locateEnclosingFragmentedFlow()
    // FIXME: Share some code with RenderElement::canContain*.
    auto mayNotBeContainingBlockForDescendantsAnymore = oldStyle.position() != style().position()
        || oldStyle.hasTransformRelatedProperty() != style().hasTransformRelatedProperty()
        || oldStyle.willChange() != newStyle.willChange()
        || oldStyle.backdropFilter().isNone() != newStyle.backdropFilter().isNone()
#if HAVE(CORE_MATERIAL)
        || appleVisualEffectNeedsBackdrop(oldStyle.appleVisualEffect()) != appleVisualEffectNeedsBackdrop(newStyle.appleVisualEffect())
#endif
        || oldStyle.usedContain().contains(Style::ContainValue::Layout) != newStyle.usedContain().contains(Style::ContainValue::Layout)
        || oldStyle.usedContain().contains(Style::ContainValue::Size) != newStyle.usedContain().contains(Style::ContainValue::Size);
    if (!mayNotBeContainingBlockForDescendantsAnymore)
        return;

    // Invalidate the containing block caches.
    if (CheckedPtr block = dynamicDowncast<RenderBlock>(*this))
        block->resetEnclosingFragmentedFlowAndChildInfoIncludingDescendants();
    else {
        // Relatively positioned inline boxes can have absolutely positioned block descendants. We need to reset them as well.
        for (CheckedRef descendant : descendantsOfType<RenderBlock>(*this))
            descendant->resetEnclosingFragmentedFlowAndChildInfoIncludingDescendants();
    }

    // Adjust the flow tread state on the subtree.
    setFragmentedFlowState(RenderObject::computedFragmentedFlowState(*this));
    for (CheckedRef descendant : descendantsOfType<RenderObject>(*this))
        descendant->setFragmentedFlowState(RenderObject::computedFragmentedFlowState(descendant));
}

void RenderElement::removeFromRenderFragmentedFlow()
{
    ASSERT(fragmentedFlowState() != FragmentedFlowState::NotInsideFlow);
    // Sometimes we remove the element from the flow, but it's not destroyed at that time.
    // It's only until later when we actually destroy it and remove all the children from it.
    // Currently, that happens for firstLetter elements and list markers.
    // Pass in the flow thread so that we don't have to look it up for all the children.
    removeFromRenderFragmentedFlowIncludingDescendants(true);
}

void RenderElement::removeFromRenderFragmentedFlowIncludingDescendants(bool shouldUpdateState)
{
    // Once we reach another flow thread we don't need to update the flow thread state
    // but we have to continue cleanup the flow thread info.
    if (isRenderFragmentedFlow())
        shouldUpdateState = false;

    for (CheckedRef child : childrenOfType<RenderObject>(*this)) {
        if (auto* element = dynamicDowncast<RenderElement>(child.get())) {
            element->removeFromRenderFragmentedFlowIncludingDescendants(shouldUpdateState);
            continue;
        }
        if (shouldUpdateState)
            child->setFragmentedFlowState(FragmentedFlowState::NotInsideFlow);
    }

    // We have to ask for our containing flow thread as it may be above the removed sub-tree.
    CheckedPtr enclosingFragmentedFlow = this->enclosingFragmentedFlow();
    while (enclosingFragmentedFlow) {
        enclosingFragmentedFlow->removeFlowChildInfo(*this);

        if (enclosingFragmentedFlow->fragmentedFlowState() == FragmentedFlowState::NotInsideFlow)
            break;
        CheckedPtr parent = enclosingFragmentedFlow->parent();
        if (!parent)
            break;
        enclosingFragmentedFlow = parent->enclosingFragmentedFlow();
    }
    if (CheckedPtr block = dynamicDowncast<RenderBlock>(*this))
        block->setCachedEnclosingFragmentedFlowNeedsUpdate();

    if (shouldUpdateState)
        setFragmentedFlowState(FragmentedFlowState::NotInsideFlow);
}

void RenderElement::resetEnclosingFragmentedFlowAndChildInfoIncludingDescendants(RenderFragmentedFlow* fragmentedFlow)
{
    if (fragmentedFlow)
        fragmentedFlow->removeFlowChildInfo(*this);

    for (CheckedRef child : childrenOfType<RenderElement>(*this))
        child->resetEnclosingFragmentedFlowAndChildInfoIncludingDescendants(fragmentedFlow);
}

ReferencedSVGResources& RenderElement::ensureReferencedSVGResources()
{
    auto& rareData = ensureRareData();
    if (!rareData.referencedSVGResources)
        rareData.referencedSVGResources = makeUnique<ReferencedSVGResources>(*this);

    return *rareData.referencedSVGResources;
}

ReferencedSVGResources* RenderElement::referencedSVGResources() const
{
    if (!hasRareData())
        return nullptr;

    return rareData().referencedSVGResources.get();
}

void RenderElement::clearReferencedSVGResources()
{
    if (!hasRareData())
        return;

    ensureRareData().referencedSVGResources = nullptr;
}

// This needs to run when the entire render tree has been constructed, so can't be called from styleDidChange.
void RenderElement::updateReferencedSVGResources()
{
    auto referencedElementIDs = ReferencedSVGResources::referencedSVGResourceIDs(protect(style()), protect(document()));
    if (!referencedElementIDs.isEmpty())
        ensureReferencedSVGResources().updateReferencedResources(protect(treeScopeForSVGReferences()), referencedElementIDs);
    else
        clearReferencedSVGResources();
}

bool RenderElement::addReferencedSVGResourceIfNeeded(SVGElement& targetElement, const AtomString& targetID)
{
    return ensureReferencedSVGResources().addReferencedSVGResourceIfNeeded(targetElement, targetID);
}

static RenderObject::BlockContentHeightType includeNonFixedHeight(const RenderObject& renderer)
{
    const Style::ComputedStyle& style = renderer.style();
    if (auto fixedHeight = style.height().tryFixed()) {
        if (CheckedPtr block = dynamicDowncast<RenderBlock>(renderer)) {
            // For fixed height styles, if the overflow size of the element spills out of the specified
            // height, assume we can apply text auto-sizing.
            if (block->effectiveOverflowY() == Overflow::Visible && fixedHeight->resolveZoom(style.usedZoomForLength()) < block->layoutOverflowRect().maxY())
                return RenderObject::OverflowHeight;
        }
        return RenderObject::FixedHeight;
    }
    return RenderObject::FlexibleHeight;
}

void RenderElement::adjustFontSizesOnBlocks(float size, float visibleWidth)
{
    RefPtr document = view().frameView().frame().document();
    if (!document)
        return;

    Vector<int> depthStack;
    int currentDepth = 0;
    int newFixedDepth = 0;

    // We don't apply autosizing to nodes with fixed height normally.
    // But we apply it to nodes which are located deep enough
    // (nesting depth is greater than some const) inside of a parent block
    // which has fixed height but its content overflows intentionally.
    for (CheckedPtr descendant = traverseNext(this, includeNonFixedHeight, currentDepth, newFixedDepth); descendant; descendant = descendant->traverseNext(this, includeNonFixedHeight, currentDepth, newFixedDepth)) {
        while (!depthStack.isEmpty() && currentDepth <= depthStack.last())
            depthStack.removeLast();
        if (newFixedDepth)
            depthStack.append(newFixedDepth);

        int stackSize = depthStack.size();
        if (CheckedPtr blockFlow = dynamicDowncast<RenderBlockFlow>(*descendant); blockFlow && !blockFlow->isRenderListItem() && (!stackSize || currentDepth - depthStack[stackSize - 1] > TextAutoSizingFixedHeightDepth))
            blockFlow->adjustFontSizes(size, visibleWidth);
        newFixedDepth = 0;
    }

    // Remove style from auto-sizing table that are no longer valid.
    document->textAutoSizing().updateRenderTree();
}

void RenderElement::resetTextAutosizing()
{
    RefPtr document = view().frameView().frame().document();
    if (!document)
        return;

    LOG(TextAutosizing, "RenderElement::resetTextAutosizing()");

    document->textAutoSizing().reset();

    Vector<int> depthStack;
    int currentDepth = 0;
    int newFixedDepth = 0;

    for (CheckedPtr descendant = traverseNext(this, includeNonFixedHeight, currentDepth, newFixedDepth); descendant; descendant = descendant->traverseNext(this, includeNonFixedHeight, currentDepth, newFixedDepth)) {
        while (!depthStack.isEmpty() && currentDepth <= depthStack.last())
            depthStack.removeLast();
        if (newFixedDepth)
            depthStack.append(newFixedDepth);

        int stackSize = depthStack.size();
        if (auto* blockFlow = dynamicDowncast<RenderBlockFlow>(*descendant); blockFlow && !blockFlow->isRenderListItem() && (!stackSize || currentDepth - depthStack[stackSize - 1] > TextAutoSizingFixedHeightDepth))
            blockFlow->resetFontSize();
        newFixedDepth = 0;
    }
}

std::unique_ptr<Style::ComputedStyle> RenderElement::animatedStyle()
{
    std::unique_ptr<Style::ComputedStyle> result;

    if (auto styleable = Styleable::fromRenderer(*this))
        result = styleable->computeAnimatedStyle();

    if (!result)
        result = Style::ComputedStyle::clonePtr(style());

    return result;
}

static constexpr size_t pseudoElementRendererIndex(PseudoElementType type)
{
    switch (type) {
    case PseudoElementType::Backdrop:   return 0;
    case PseudoElementType::Checkmark:  return 1;
    case PseudoElementType::PickerIcon: return 2;
    default: WTF_UNREACHABLE();
    }
}

SingleThreadWeakPtr<RenderBlockFlow> RenderElement::pseudoElementRenderer(PseudoElementType type) const
{
    if (!hasRareData())
        return nullptr;
    return rareData().pseudoElementRenderers[pseudoElementRendererIndex(type)];
}

bool RenderElement::hasBackdropRendererForSwift(const RenderObject& renderer) const
{
    auto backdropRenderer = pseudoElementRenderer(PseudoElementType::Backdrop);
    return backdropRenderer && backdropRenderer.get() == &renderer;
}

void RenderElement::setPseudoElementRenderer(PseudoElementType type, RenderBlockFlow& renderer)
{
    ensureRareData().pseudoElementRenderers[pseudoElementRendererIndex(type)] = renderer;
}

bool RenderElement::isSVGElementOrSVGViewportContainerHelper() const
{
    return is<SVGElement>(element()) || is<RenderSVGViewportContainer>(*this);
}

FloatSize RenderElement::determineSVGViewportSizeHelper() const
{
    RefPtr viewportElement = dynamicDowncast<SVGElement>(element());

    // RenderSVGViewportContainer is the only possible anonymous renderer in the SVG tree.
    if (!viewportElement && document().settings().layerBasedSVGEngineEnabled()) {
        if (auto* container = dynamicDowncast<RenderSVGViewportContainer>(*this))
            viewportElement = &container->svgSVGElement();
    }

    if (!viewportElement)
        return { };

    // FIXME: [LBSE] Upstream: Cache the immutable SVGLengthContext per SVGElement, to avoid the repeated RenderSVGRoot size queries in determineViewport().
    return SVGLengthContext(viewportElement.get()).viewportSize().value_or(FloatSize { });
}

bool RenderElement::hasEligibleContainmentForSizeQuery() const
{
    auto& type = style().containerType();
    if (type.hasSize())
        return shouldApplySizeContainment();
    if (type.hasInlineSize())
        return shouldApplyInlineSizeContainment();
    // `scroll-state` (without a size axis) establishes no size containment, same as `normal`.
    if (type.isNormal() || type.hasScrollState())
        return true;
    ASSERT_NOT_REACHED();
    return false;
}

RenderHTMLCanvas* RenderElement::drawableCanvas() const
{
    auto* canvasRenderer = ancestorsOfType<RenderHTMLCanvas>(*this).first();
    return canvasRenderer && canvasRenderer->hasDrawableContent() ? const_cast<RenderHTMLCanvas*>(canvasRenderer) : nullptr;
}

}
