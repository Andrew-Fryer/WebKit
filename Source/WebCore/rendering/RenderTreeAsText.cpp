/*
 * Copyright (C) 2004-2017 Apple Inc. All rights reserved.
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
#include "RenderTreeAsText.h"

#include "ClipRect.h"
#include "ColorSerialization.h"
#include "ContainerNodeInlines.h"
#include "Document.h"
#include "DocumentView.h"
#include "ElementInlines.h"
#include "FrameSelection.h"
#include "GraphicsLayer.h"
#include "HTMLElement.h"
#include "HTMLNames.h"
#include "HTMLSpanElement.h"
#include "InlineIteratorBoxInlines.h"
#include "InlineIteratorTextBox.h"
#include "LegacyRenderSVGContainer.h"
#include "LegacyRenderSVGImage.h"
#include "LegacyRenderSVGResourceContainer.h"
#include "LegacyRenderSVGRoot.h"
#include "LegacyRenderSVGShape.h"
#include "LocalFrame.h"
#include "LocalFrameView.h"
#include "Logging.h"
#include "PrintContext.h"
#include "PseudoElement.h"
#include "RemoteFrame.h"
#include "RemoteFrameView.h"
#include "RenderBlockFlow.h"
#include "RenderBoxInlines.h"
#include "RenderBoxModelObjectInlines.h"
#include "RenderCounter.h"
#include "RenderElementInlines.h"
#include "RenderFileUploadControl.h"
#include "RenderFragmentContainer.h"
#include "RenderIterator.h"
#include "RenderLayerBacking.h"
#include "RenderLayerInlines.h"
#include "RenderLayerScrollableArea.h"
#include "RenderLineBreak.h"
#include "RenderListItem.h"
#include "RenderObjectInlines.h"
#include "RenderSVGContainer.h"
#include "RenderSVGGradientStop.h"
#include "RenderSVGInlineText.h"
#include "RenderSVGRoot.h"
#include "RenderSVGShapeInlines.h"
#include "RenderSVGText.h"
#include "RenderTableCell.h"
#include "RenderView.h"
#include "RenderWidget.h"
#include "SVGRenderTreeAsText.h"
#include "ScriptDisallowedScope.h"
#include "ShadowRoot.h"
#include "StylePropertiesInlines.h"
#include "StyleKeyword+Logging.h"
#include "StylePrimitiveNumericTypes+Logging.h"
#include <wtf/HexNumber.h>
#include <wtf/Vector.h>
#include <wtf/text/TextStream.h>
#include <wtf/unicode/CharacterNames.h>

#if PLATFORM(MAC)
#include "ScrollbarThemeMac.h"
#endif

namespace WebCore {

using namespace HTMLNames;

Node* RenderTreeAsText::SelectionInfo::startNode() const
{
    return m_startNode.get();
}

Node* RenderTreeAsText::SelectionInfo::endNode() const
{
    return m_endNode.get();
}

void RenderTreeAsText::writeRenderName(NOESCAPE TextStreamView tsView, const RenderObject& o)
{
    *tsView << o.renderName();
}

std::optional<int> RenderTreeAsText::usedZIndexValue(const RenderObject& o)
{
    if (is<RenderText>(o) && !o.parent())
        return std::nullopt;
    CheckedRef zIndexStyle = is<RenderText>(o) ? o.parent()->style() : o.style();
    if (auto value = zIndexStyle->usedZIndex().tryValue())
        return value->value;
    return std::nullopt;
}

bool RenderTreeAsText::isEmptyOrUnstyledAppleStyleSpan(const Node& node)
{
    auto* element = dynamicDowncast<HTMLSpanElement>(&node);
    if (!element)
        return false;

    if (element->getAttribute(classAttr) != "Apple-style-span"_s)
        return false;

    if (!node.hasChildNodes())
        return true;

    SUPPRESS_UNCOUNTED_LOCAL const StyleProperties* inlineStyleDecl = element->inlineStyle();
    return (!inlineStyleDecl || inlineStyleDecl->isEmpty());
}

std::optional<LayoutRect> RenderTreeAsText::textOrLineBreakLinesBoundingBox(const RenderObject& o)
{
    if (auto* text = dynamicDowncast<RenderText>(o))
        return text->linesBoundingBox();
    if (auto* br = dynamicDowncast<RenderLineBreak>(o); br && br->isBR())
        return br->linesBoundingBox();
    return std::nullopt;
}

std::optional<LayoutRect> RenderTreeAsText::tableCellGeometryRect(const RenderObject& o)
{
    auto* cell = dynamicDowncast<RenderTableCell>(o);
    if (!cell)
        return std::nullopt;
    // FIXME: Deliberately dump the "inner" box of table cells, since that is what current results reflect. We'd like
    // to clean up the results to dump both the outer box and the intrinsic padding so that both bits of information are
    // captured by the results.
    // FIXME: Cell positions are row-relative but we dump them as section-relative to avoid rebaselining every table test.
    auto rowOffset = cell->parent() ? downcast<RenderBox>(*cell->parent()).location() : LayoutPoint();
    return LayoutRect(cell->x() + rowOffset.x(), cell->y() + rowOffset.y() + cell->intrinsicPaddingBefore(), cell->borderBoxWidth(), cell->borderBoxHeight() - cell->intrinsicPaddingBefore() - cell->intrinsicPaddingAfter());
}

void RenderTreeAsText::writeSVGModelObjectDetails(NOESCAPE TextStreamView tsView, const RenderSVGModelObject& svgModelObject, RenderAsTextFlags behavior)
{
    TextStream& ts = *tsView;
    writeSVGPaintingFeatures(ts, svgModelObject, behavior);
    if (CheckedPtr svgShape = dynamicDowncast<RenderSVGShape>(svgModelObject))
        writeSVGGraphicsElement(ts, protect(svgShape->graphicsElement()));
}

std::optional<String> RenderTreeAsText::fileUploadControlTextValue(const RenderElement& renderElement)
{
    if (CheckedPtr control = dynamicDowncast<RenderFileUploadControl>(renderElement))
        return control->fileTextValue();
    return std::nullopt;
}

void RenderTreeAsText::writeElementColorsForDump(NOESCAPE TextStreamView tsView, const RenderElement& renderElement, const RenderElement& parent)
{
    TextStream& ts = *tsView;
    CheckedRef style = renderElement.style();
    CheckedRef parentStyle = parent.style();
    auto color = style->visitedDependentColor();
    if (!equalIgnoringSemanticColor(parentStyle->visitedDependentColor(), color))
        ts << " [color="_s << serializationForRenderTreeAsText(color) << ']';

    // Do not dump invalid or transparent backgrounds, since that is the default.
    auto backgroundColor = style->visitedDependentUsedBackgroundColor();
    if (!equalIgnoringSemanticColor(parentStyle->visitedDependentUsedBackgroundColor(), backgroundColor)
        && backgroundColor != Color::transparentBlack)
        ts << " [bgcolor="_s << serializationForRenderTreeAsText(backgroundColor) << ']';

    auto textFillColor = style->visitedDependentTextFillColor();
    if (!equalIgnoringSemanticColor(parentStyle->visitedDependentTextFillColor(), textFillColor)
        && textFillColor != color && textFillColor != Color::transparentBlack)
        ts << " [textFillColor="_s << serializationForRenderTreeAsText(textFillColor) << ']';

    auto textStrokeColor = style->visitedDependentTextStrokeColor();
    if (!equalIgnoringSemanticColor(parentStyle->visitedDependentTextStrokeColor(), textStrokeColor)
        && textStrokeColor != color && textStrokeColor != Color::transparentBlack)
        ts << " [textStrokeColor="_s << serializationForRenderTreeAsText(textStrokeColor) << ']';

    if (parentStyle->textStrokeWidth() != style->textStrokeWidth() && style->textStrokeWidth().isPositive())
        ts << " [textStrokeWidth="_s << Style::evaluate<float>(style->textStrokeWidth(), style->usedZoomForLength()) << ']';
}

bool RenderTreeAsText::borderImageOverridesWidths(const RenderElement& renderElement)
{
    return renderElement.style().borderImageWidth().overridesBorderWidths();
}

BorderStyle RenderTreeAsText::borderStyleForSide(const RenderElement& renderElement, unsigned side)
{
    CheckedRef style = renderElement.style();
    return !side ? style->borderTopStyle() : side == 1 ? style->borderRightStyle() : side == 2 ? style->borderBottomStyle() : style->borderLeftStyle();
}

void RenderTreeAsText::writeBorderColorForSide(NOESCAPE TextStreamView tsView, const RenderElement& renderElement, unsigned side)
{
    CheckedRef style = renderElement.style();
    auto color = !side ? style->borderTopColorResolvingCurrentColor() : side == 1 ? style->borderRightColorResolvingCurrentColor() : side == 2 ? style->borderBottomColorResolvingCurrentColor() : style->borderLeftColorResolvingCurrentColor();
    *tsView << serializationForRenderTreeAsText(color);
}

bool RenderTreeAsText::borderSideDiffersFromPrevious(const RenderElement& renderElement, unsigned side)
{
    CheckedRef style = renderElement.style();
    return side == 1 ? style->borderRight() != style->borderTop() : side == 2 ? style->borderBottom() != style->borderRight() : side == 3 ? style->borderLeft() != style->borderBottom() : true;
}

LayoutUnit RenderTreeAsText::fieldsetIntrinsicBorder(const RenderBoxModelObject& box)
{
    auto* block = dynamicDowncast<RenderBlock>(box);
    return block ? block->intrinsicBorderForFieldset() : 0_lu;
}

void RenderTreeAsText::writeTableCellInfo(NOESCAPE TextStreamView tsView, const RenderObject& o)
{
    if (auto* cell = dynamicDowncast<RenderTableCell>(o))
        *tsView << " [r="_s << cell->rowIndex() << " c="_s << cell->col() << " rs="_s << cell->rowSpan() << " cs="_s << cell->colSpan() << ']';
}

void RenderTreeAsText::writeElementIDAndClass(NOESCAPE TextStreamView tsView, const Node& node)
{
    RefPtr element = dynamicDowncast<Element>(&node);
    if (!element)
        return;

    TextStream& ts = *tsView;
    if (element->hasID())
        ts << " id=\"" << element->getIdAttribute() << '"';

    if (element->hasClass()) {
        ts << " class=\""_s;
        for (size_t i = 0; i < element->classNames().size(); ++i) {
            if (i > 0)
                ts << ' ';
            ts << element->classNames()[i];
        }
        ts << '"';
    }
}

bool RenderTreeAsText::tryWriteTextRuns(NOESCAPE TextStreamView tsView, const RenderObject& renderer)
{
    auto* textRenderer = dynamicDowncast<RenderText>(renderer);
    if (!textRenderer)
        return false;

    TextStream& ts = *tsView;
    auto writeTextRun = [&](auto& textRun) {
        ts << indent;

        auto rect = textRun.blockStartRelativePhysicalRect();
        int x = rect.x();
        int y = rect.y();
        // FIXME: Use non-logical width. webkit.org/b/206809.
        int logicalWidth = ceilf(rect.x() + (textRun.isHorizontal() ? rect.width() : rect.height())) - x;
        // FIXME: Table cell adjustment is temporary until results can be updated.
        if (auto* tableCell = dynamicDowncast<RenderTableCell>(textRun.formattingContextRoot()))
            y -= floorToInt(tableCell->intrinsicPaddingBefore());

        ts << "text run at ("_s << x << ',' << y << ") width "_s << logicalWidth;
        if (!textRun.isLeftToRightDirection())
            ts << " RTL"_s;
        ts << ": "_s
            << quoteAndEscapeNonPrintables(textRun.originalText());
        if (textRun.hasHyphen())
            ts << " + hyphen string "_s << quoteAndEscapeNonPrintables(protect(textRenderer->style())->hyphenString());
        ts << '\n';
    };

    for (auto& run : InlineIterator::textBoxesFor(*textRenderer))
        writeTextRun(run);
    return true;
}

bool RenderTreeAsText::tryWriteLegacySVGRenderer(NOESCAPE TextStreamView tsView, const RenderObject& renderer, RenderAsTextFlags behavior)
{
    if (!isAnyOf<LegacyRenderSVGShape, RenderSVGGradientStop, LegacyRenderSVGResourceContainer, LegacyRenderSVGContainer, LegacyRenderSVGRoot, RenderSVGText, RenderSVGInlineText, LegacyRenderSVGImage>(renderer))
        return false;

    TextStream& ts = *tsView;
    if (auto* svgShape = dynamicDowncast<LegacyRenderSVGShape>(renderer))
        write(ts, *svgShape, behavior);
    else if (auto* svgGradientStop = dynamicDowncast<RenderSVGGradientStop>(renderer))
        writeSVGGradientStop(ts, *svgGradientStop, behavior);
    else if (auto* svgResourceContainer = dynamicDowncast<LegacyRenderSVGResourceContainer>(renderer))
        writeSVGResourceContainer(ts, *svgResourceContainer, behavior);
    else if (auto* svgContainer = dynamicDowncast<LegacyRenderSVGContainer>(renderer))
        writeSVGContainer(ts, *svgContainer, behavior);
    else if (auto* svgRoot = dynamicDowncast<LegacyRenderSVGRoot>(renderer))
        write(ts, *svgRoot, behavior);
    else if (auto* text = dynamicDowncast<RenderSVGText>(renderer))
        writeSVGText(ts, *text, behavior);
    else if (auto* inlineText = dynamicDowncast<RenderSVGInlineText>(renderer))
        writeSVGInlineText(ts, *inlineText, behavior);
    else if (auto* svgImage = dynamicDowncast<LegacyRenderSVGImage>(renderer))
        writeSVGImage(ts, *svgImage, behavior);
    return true;
}

void RenderTreeAsText::writeWidgetAndSVGResources(NOESCAPE TextStreamView tsView, const RenderObject& renderer, RenderAsTextFlags behavior)
{
    TextStream& ts = *tsView;
    if (CheckedPtr renderWidget = dynamicDowncast<RenderWidget>(renderer); renderWidget && renderWidget->widget() && is<FrameView>(renderWidget->widget()))
        protect(dynamicDowncast<FrameView>(renderWidget->widget()))->writeRenderTreeAsText(ts, behavior);

    if (isAnyOf<RenderSVGModelObject, RenderSVGRoot>(renderer))
        writeResources(ts, renderer, behavior);
}

void RenderTreeAsText::writeScrollableAreaAddress(NOESCAPE TextStreamView tsView, const RenderLayer& layer)
{
    if (CheckedPtr scrollableArea = layer.scrollableArea())
        *tsView << "scrollableArea "_s << scrollableArea.get() << ' ';
}

bool RenderTreeAsText::hasRTLLayoutDirectionVerticalScrollbar(const RenderLayer& layer)
{
#if PLATFORM(MAC)
    ScrollbarTheme& scrollbarTheme = ScrollbarTheme::theme();
    if (CheckedPtr scrollableArea = layer.scrollableArea(); !scrollbarTheme.isMockTheme() && scrollableArea && scrollableArea->hasVerticalScrollbar()) {
        ScrollbarThemeMac& macTheme = *downcast<ScrollbarThemeMac>(&scrollbarTheme);
        return macTheme.isLayoutDirectionRTL(*protect(scrollableArea->verticalScrollbar()));
    }
#else
    UNUSED_PARAM(layer);
#endif
    return false;
}

void RenderTreeAsText::writeCompositingReasons(NOESCAPE TextStreamView tsView, const RenderLayer& layer)
{
    *tsView << protect(layer.compositor())->reasonsForCompositing(layer);
}

bool RenderTreeAsText::backingDrawsContent(const RenderLayer& layer)
{
    auto* backing = layer.backing();
    return backing && backing->graphicsLayer() && backing->graphicsLayer()->drawsContent();
}

void RenderTreeAsText::writeCompositeOperatorName(NOESCAPE TextStreamView tsView, BlendMode blendMode)
{
    *tsView << compositeOperatorName(CompositeOperator::SourceOver, blendMode);
}

RenderTreeAsText::SelectionInfo RenderTreeAsText::selectionInfo(const RenderBox& renderer)
{
    SelectionInfo info;
    if (!renderer.isRenderView())
        return info;
    RefPtr frame = renderer.document().frame();
    if (!frame)
        return info;
    VisibleSelection selection = frame->selection().selection();
    if (selection.isCaret())
        info.kind = 1;
    else if (selection.isRange())
        info.kind = 2;
    else
        return info;
    info.startOffset = selection.start().deprecatedEditingOffset();
    info.m_startNode = selection.start().deprecatedNode();
    info.endOffset = selection.end().deprecatedEditingOffset();
    info.m_endNode = selection.end().deprecatedNode();
    info.hasUpstreamAffinity = selection.affinity() == Affinity::Upstream;
    return info;
}

String quoteAndEscapeNonPrintables(StringView s)
{
    return RenderTreeAsText::quoteAndEscapeNonPrintablesString(s.toString());
}

void RenderTreeAsText::writeRenderObject(TextStream& ts, const RenderObject& o, RenderAsTextFlags behavior)
{
    writeRenderObjectView(TextStreamView { ts }, o, behavior);
}

void writeDebugInfo(TextStream& ts, const RenderObject& object, OptionSet<RenderAsTextFlag> behavior)
{
    RenderTreeAsText::writeDebugInfoView(TextStreamView { ts }, object, behavior);
}

void write(TextStream& ts, const RenderObject& renderer, OptionSet<RenderAsTextFlag> behavior)
{
    RenderTreeAsText::writeView(TextStreamView { ts }, renderer, behavior);
}

NODELETE inline bool shouldEnableSubpixelPrecisionForTextDump(const Document& document)
{
    // If LBSE is activated and the document contains outermost <svg> elements, generate the text
    // representation with subpixel precision. It would be awkward to only see the SVG part of a
    // compound document with subpixel precision in the render tree dumps, and not the surrounding content.
    return document.settings().layerBasedSVGEngineEnabled() && document.mayHaveRenderedSVGRootElements();
}

static TextStream createTextStream(const Document& document)
{
    auto formattingFlags = [&document] -> OptionSet<TextStream::Formatting> {
        if (shouldEnableSubpixelPrecisionForTextDump(document))
            return { TextStream::Formatting::SVGStyleRect };
        return { TextStream::Formatting::SVGStyleRect, TextStream::Formatting::LayoutUnitsAsIntegers };
    };

    return { TextStream::LineMode::MultipleLine, formattingFlags() };
}

TextStream createTextStream(const RenderView& view)
{
    return createTextStream(protect(view.document()));
}

static String externalRepresentation(RenderBox& renderer, OptionSet<RenderAsTextFlag> behavior)
{
    auto ts = createTextStream(protect(renderer.document()));
    if (!renderer.hasLayer())
        return ts.release();

    LOG(Layout, "externalRepresentation: dumping layer tree");

    ScriptDisallowedScope scriptDisallowedScope;
    LayerFreeForbiddenScope layerFreeForbiddenScope;
    RenderTreeAsText::writeLayersAndSelectionView(TextStreamView { ts }, renderer, behavior);
    return ts.release();
}

String externalRepresentation(LocalFrame* frame, OptionSet<RenderAsTextFlag> behavior)
{
    ASSERT(frame);
    ASSERT(frame->document());

    if (!(behavior.contains(RenderAsTextFlag::DontUpdateLayout)) && frame->view())
        protect(frame->view())->updateLayoutAndStyleIfNeededRecursive({ LayoutOptions::IgnorePendingStylesheets, LayoutOptions::UpdateCompositingLayers });

    CheckedPtr renderer = frame->contentRenderer();
    if (!renderer)
        return String();

    Ref printContext = PrintContext::create(frame);
    if (behavior.contains(RenderAsTextFlag::PrintingMode))
        printContext->begin(renderer->borderBoxWidth());

    return externalRepresentation(*renderer, behavior);
}

void externalRepresentationForLocalFrame(TextStream &ts, LocalFrame& frame, OptionSet<RenderAsTextFlag> behavior)
{
    ASSERT(frame.document());

    if (CheckedPtr root = frame.contentRenderer()) {
        LayerFreeForbiddenScope layerFreeForbiddenScope;
        if (CheckedPtr layer = root->layer())
            RenderTreeAsText::writeLayersView(TextStreamView { ts }, *layer, *layer, layer->rect(), behavior);
    }
}

String externalRepresentation(Element* element, OptionSet<RenderAsTextFlag> behavior)
{
    ASSERT(element);

    // This function doesn't support printing mode.
    ASSERT(!(behavior.contains(RenderAsTextFlag::PrintingMode)));

    if (!(behavior.contains(RenderAsTextFlag::DontUpdateLayout)) && element->document().view())
        protect(element->document().view())->updateLayoutAndStyleIfNeededRecursive({ LayoutOptions::IgnorePendingStylesheets, LayoutOptions::UpdateCompositingLayers });

    CheckedPtr renderer = dynamicDowncast<RenderBox>(element->renderer());
    if (!renderer)
        return String();

    return externalRepresentation(*renderer, behavior | RenderAsTextFlag::ShowAllLayers);
}

static void writeCounterValuesFromChildren(TextStream& stream, const RenderElement* parent, bool& isFirstCounter)
{
    if (!parent)
        return;
    for (CheckedRef counter : childrenOfType<RenderCounter>(*parent)) {
        if (!isFirstCounter)
            stream << " ";
        isFirstCounter = false;
        String str(counter->text());
        stream << str;
    }
}

String counterValueForElement(Element* element)
{
    // Make sure the element is not freed during the layout.
    RefPtr<Element> elementRef(element);
    Ref document = elementRef->document();
    document->updateLayout();
    auto stream = createTextStream(document);
    bool isFirstCounter = true;
    // The counter renderers should be children of :before or :after pseudo-elements.
    if (RefPtr before = element->beforePseudoElement())
        writeCounterValuesFromChildren(stream, protect(before->renderer()), isFirstCounter);
    if (RefPtr after = element->afterPseudoElement())
        writeCounterValuesFromChildren(stream, protect(after->renderer()), isFirstCounter);
    return stream.release();
}

String markerTextForListItem(Element* element)
{
    // Make sure the element is not freed during the layout.
    RefPtr protectedElement { element };
    protect(element->document())->updateLayout();

    CheckedPtr renderer = dynamicDowncast<RenderListItem>(element->renderer());
    if (!renderer)
        return String();
    return renderer->markerText(ListMarkerIncludeSuffix::No);
}

} // namespace WebCore
