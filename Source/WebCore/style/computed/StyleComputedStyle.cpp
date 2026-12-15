/*
 * Copyright (C) 1999 Antti Koivisto (koivisto@kde.org)
 * Copyright (C) 2004-2023 Apple Inc. All rights reserved.
 * Copyright (C) 2011 Adobe Systems Incorporated. All rights reserved.
 * Copyright (C) 2025 Samuel Weinig <sam@webkit.org>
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
#include "StyleComputedStyle.h"
#include "StyleComputedStyle+GettersInlines.h"
#include "StyleComputedStyle+SettersInlines.h"

#include "ColorBlending.h"
#include "Document.h"
#include "FontCascadeInlines.h"
#include "Pagination.h"
#include "PlatformRenderTheme.h"
#include "RenderBlock.h"
#include "RenderTheme.h"
#include "StyleComputedStyle+ConstructionInlines.h"
#include "StyleCustomPropertyRegistry.h"
#include "StyleLengthResolution.h"
#include "StyleLineHeight.h"
#include "StylePrimitiveNumericTypes+Evaluation.h"
#include "StylePrimitiveNumericTypes+EvaluationMinimum.h"
#include "StyleScaleTransformFunction.h"
#include "WebCore-Swift.h"
#include <wtf/MathExtras.h>
#include <wtf/StdLibExtras.h>
#include <wtf/TZoneMalloc.h>
#include <wtf/unicode/CharacterNames.h>

namespace WebCore::Style {

struct SameSizeAsBorderValue {
    Color m_color;
    float m_width;
    int m_restBits;
};

static_assert(sizeof(BorderValue) == sizeof(SameSizeAsBorderValue), "BorderValue should not grow");

IGNORE_CLANG_WARNINGS_BEGIN("unused-private-field")

struct SameSizeAsComputedStyle : CanMakeCheckedPtr<SameSizeAsComputedStyle> {
    WTF_MAKE_TZONE_ALLOCATED(SameSizeAsComputedStyle);
    WTF_OVERRIDE_DELETE_FOR_CHECKED_PTR(SameSizeAsComputedStyle);
    struct NonInheritedFlags {
        uint32_t m_bitfields[3];
    } m_nonInheritedFlags;
    struct InheritedFlags {
        uint32_t m_bitfields[2];
    } m_inheritedFlags;
    void* nonInheritedDataRefs[1];
    void* inheritedDataRefs[2];
    void* dataRefSvgStyle;
    HashMap<PseudoElementIdentifier, std::unique_ptr<ComputedStyle>> pseudos;

#if ASSERT_ENABLED || ENABLE(SECURITY_ASSERTIONS)
    bool deletionCheck;
#endif
};

WTF_MAKE_TZONE_ALLOCATED_IMPL(SameSizeAsComputedStyle);

IGNORE_CLANG_WARNINGS_END

static_assert(sizeof(ComputedStyle) == sizeof(SameSizeAsComputedStyle), "ComputedStyle should stay small");

ComputedStyle::ComputedStyle(ComputedStyle&&) = default;

SUPPRESS_NODELETE ComputedStyle& ComputedStyle::defaultStyleSingleton()
{
    static NeverDestroyed<UniqueRef<ComputedStyle>> style { UniqueRef { *new ComputedStyle(CreateDefaultStyle) } };
    return style.get();
}

UniqueRef<ComputedStyle> ComputedStyle::create()
{
    return clone(defaultStyleSingleton());
}

std::unique_ptr<ComputedStyle> ComputedStyle::createPtr()
{
    return clonePtr(defaultStyleSingleton());
}

std::unique_ptr<ComputedStyle> ComputedStyle::createPtrWithRegisteredInitialValues(const Style::CustomPropertyRegistry& registry)
{
    return clonePtr(protect(registry.initialValuePrototypeStyle()));
}

SUPPRESS_NODELETE UniqueRef<ComputedStyle> ComputedStyle::clone(const ComputedStyle& style)
{
    return UniqueRef { *new ComputedStyle(style, Clone) };
}

UniqueRef<ComputedStyle> ComputedStyle::cloneIncludingPseudoElements(const ComputedStyle& style)
{
    auto newStyle = clone(style);
    newStyle->copyPseudoElementsFrom(style);
    return newStyle;
}

std::unique_ptr<ComputedStyle> ComputedStyle::clonePtr(const ComputedStyle& style)
{
    return std::unique_ptr<ComputedStyle>(new ComputedStyle(style, Clone));
}

UniqueRef<ComputedStyle> ComputedStyle::createAnonymousStyleWithDisplay(const ComputedStyle& parentStyle, Style::Display display)
{
    auto newStyle = create();
    newStyle->inheritFrom(parentStyle);
    newStyle->inheritUnicodeBidiFrom(parentStyle);
    newStyle->setDisplay(display);
    return newStyle;
}

UniqueRef<ComputedStyle> ComputedStyle::createStyleInheritingFromPseudoStyle(const ComputedStyle& pseudoStyle)
{
    ASSERT(pseudoStyle.pseudoElementType() == PseudoElementType::Before
        || pseudoStyle.pseudoElementType() == PseudoElementType::After
        || pseudoStyle.pseudoElementType() == PseudoElementType::Marker
        || pseudoStyle.pseudoElementType() == PseudoElementType::Checkmark
        || pseudoStyle.pseudoElementType() == PseudoElementType::PickerIcon);

    auto style = create();
    style->inheritFrom(pseudoStyle);
    return style;
}

SUPPRESS_NODELETE UniqueRef<ComputedStyle> ComputedStyle::replace(UniqueRef<ComputedStyle>&& newStyle)
{
    swapData(newStyle);
    return WTF::move(newStyle);
}

void ComputedStyle::cloneFrom(const ComputedStyle& other)
{
    cloneDataFrom(other);
}

void ComputedStyle::copyPseudoElementsFrom(const ComputedStyle& other)
{
    for (auto& [key, pseudoElementStyle] : other.pseudoElementStyles()) {
        if (!pseudoElementStyle) {
            ASSERT_NOT_REACHED();
            continue;
        }
        addPseudoElementStyle(cloneIncludingPseudoElements(protect(*pseudoElementStyle)).moveToUniquePtr());
    }
}


void ComputedStyle::inheritFrom(const ComputedStyle& inheritParent)
{
    m_inheritedRareData = inheritParent.m_inheritedRareData;
    m_inheritedData = inheritParent.m_inheritedData;
    m_inheritedFlags = inheritParent.m_inheritedFlags;

    if (m_svgData != inheritParent.m_svgData)
        m_svgData.access().inheritFrom(inheritParent.m_svgData.get());
}

bool ComputedStyle::isListItemType() const
{
    return display().isListItemType();
}

float ComputedStyle::opacityValueForSwift() const
{
    return Style::evaluate<float>(opacity());
}

LayoutUnit ComputedStyle::evaluatedMinWidthForSwift(LayoutUnit referenceLength) const
{
    return evaluateMinimum<LayoutUnit>(minWidth(), referenceLength, usedZoomForLength());
}

LayoutUnit ComputedStyle::evaluatedMinHeightForSwift(LayoutUnit referenceLength) const
{
    return evaluateMinimum<LayoutUnit>(minHeight(), referenceLength, usedZoomForLength());
}

void ComputedStyle::inheritIgnoringCustomPropertiesFrom(const ComputedStyle& inheritParent)
{
    auto oldCustomProperties = m_inheritedRareData->customProperties;
    inheritFrom(inheritParent);
    if (oldCustomProperties != m_inheritedRareData->customProperties)
        m_inheritedRareData.access().customProperties = oldCustomProperties;
}

void ComputedStyle::inheritUnicodeBidiFrom(const ComputedStyle& inheritParent)
{
    m_nonInheritedFlags.unicodeBidi = inheritParent.m_nonInheritedFlags.unicodeBidi;
}

void ComputedStyle::fastPathInheritFrom(const ComputedStyle& inheritParent)
{
    ASSERT(!disallowsFastPathInheritance());

    // FIXME: Use this mechanism for other properties too, like variables.
    m_inheritedFlags.visibility = inheritParent.m_inheritedFlags.visibility;
    m_inheritedFlags.hasExplicitlySetColor = inheritParent.m_inheritedFlags.hasExplicitlySetColor;

    if (m_inheritedData.ptr() != inheritParent.m_inheritedData.ptr()) {
        if (m_inheritedData->nonFastPathInheritedEqual(*inheritParent.m_inheritedData)) {
            m_inheritedData = inheritParent.m_inheritedData;
            return;
        }
        m_inheritedData.access().fastPathInheritFrom(*inheritParent.m_inheritedData);
    }
}

void ComputedStyle::copyNonInheritedFrom(const ComputedStyle& other)
{
    m_nonInheritedData = other.m_nonInheritedData;
    m_nonInheritedFlags.copyNonInheritedFrom(other.m_nonInheritedFlags);

    if (m_svgData != other.m_svgData)
        m_svgData.access().copyNonInheritedFrom(other.m_svgData.get());

    ASSERT(zoom() == initialZoom());
}

void ComputedStyle::copyContentFrom(const ComputedStyle& other)
{
    if (!other.m_nonInheritedData->miscData->content.isData())
        return;
    m_nonInheritedData.access().miscData.access().content = other.m_nonInheritedData->miscData->content;
}

void ComputedStyle::copyPseudoElementBitsFrom(const ComputedStyle& other)
{
    m_nonInheritedFlags.pseudoBits = other.m_nonInheritedFlags.pseudoBits;
    m_nonInheritedFlags.pseudoElementBoxGeneration = other.m_nonInheritedFlags.pseudoElementBoxGeneration;
}

bool ComputedStyle::operator==(const ComputedStyle& other) const
{
    // compare everything except the pseudoStyle pointer
    return m_inheritedFlags == other.m_inheritedFlags
        && m_nonInheritedFlags == other.m_nonInheritedFlags
        && m_nonInheritedData == other.m_nonInheritedData
        && m_inheritedRareData == other.m_inheritedRareData
        && m_inheritedData == other.m_inheritedData
        && m_svgData == other.m_svgData;
}

bool ComputedStyle::inheritedEqual(const ComputedStyle& other) const
{
    return m_inheritedFlags == other.m_inheritedFlags
        && m_inheritedData == other.m_inheritedData
        && (m_svgData.ptr() == other.m_svgData.ptr() || m_svgData->inheritedEqual(other.m_svgData))
        && m_inheritedRareData == other.m_inheritedRareData;
}

bool ComputedStyle::nonInheritedEqual(const ComputedStyle& other) const
{
    return m_nonInheritedFlags == other.m_nonInheritedFlags
        && m_nonInheritedData == other.m_nonInheritedData
        && (m_svgData.ptr() == other.m_svgData.ptr() || m_svgData->nonInheritedEqual(other.m_svgData));
}

bool ComputedStyle::fastPathInheritedEqual(const ComputedStyle& other) const
{
    if (m_inheritedFlags.visibility != other.m_inheritedFlags.visibility)
        return false;
    if (m_inheritedFlags.hasExplicitlySetColor != other.m_inheritedFlags.hasExplicitlySetColor)
        return false;
    if (m_inheritedData.ptr() == other.m_inheritedData.ptr())
        return true;
    return m_inheritedData->fastPathInheritedEqual(*other.m_inheritedData);
}

bool ComputedStyle::nonFastPathInheritedEqual(const ComputedStyle& other) const
{
    auto withoutFastPathFlags = [](auto flags) {
        flags.visibility = { };
        flags.hasExplicitlySetColor = { };
        return flags;
    };
    if (withoutFastPathFlags(m_inheritedFlags) != withoutFastPathFlags(other.m_inheritedFlags))
        return false;
    if (m_inheritedData.ptr() != other.m_inheritedData.ptr() && !m_inheritedData->nonFastPathInheritedEqual(*other.m_inheritedData))
        return false;
    if (m_inheritedRareData != other.m_inheritedRareData)
        return false;
    if (m_svgData.ptr() != other.m_svgData.ptr() && !m_svgData->inheritedEqual(other.m_svgData))
        return false;
    return true;
}

bool ComputedStyle::descendantAffectingNonInheritedPropertiesEqual(const ComputedStyle& other) const
{
    if (m_nonInheritedData.ptr() == other.m_nonInheritedData.ptr()
        || m_nonInheritedData->miscData.ptr() == other.m_nonInheritedData->miscData.ptr())
        return true;

    if (m_nonInheritedData->miscData->alignItems != other.m_nonInheritedData->miscData->alignItems)
        return false;

    if (m_nonInheritedData->miscData->justifyItems != other.m_nonInheritedData->miscData->justifyItems)
        return false;

    if (m_nonInheritedData->miscData->usedAppearance != other.m_nonInheritedData->miscData->usedAppearance)
        return false;

    return true;
}

bool ComputedStyle::borderAndBackgroundEqual(const ComputedStyle& other) const
{
    return border() == other.border()
        && backgroundLayers() == other.backgroundLayers()
        && usedBackgroundColor() == other.usedBackgroundColor();
}

float ComputedStyle::usedLineHeight() const
{
    return evaluate<float>(textAutosizingAdjustedLineHeight(), LineHeightEvaluationContext {
        usedFontSize(),
        metricsOfPrimaryFont().lineSpacing()
    }, usedZoomForLength());
}

bool ComputedStyle::scrollSnapDataEquivalent(const ComputedStyle& other) const
{
    if (m_nonInheritedData.ptr() == other.m_nonInheritedData.ptr()
        || m_nonInheritedData->rareData.ptr() == other.m_nonInheritedData->rareData.ptr())
        return true;

    return m_nonInheritedData->rareData->scrollMargin == other.m_nonInheritedData->rareData->scrollMargin
        && m_nonInheritedData->rareData->scrollSnapAlign == other.m_nonInheritedData->rareData->scrollSnapAlign
        && m_nonInheritedData->rareData->scrollSnapStop == other.m_nonInheritedData->rareData->scrollSnapStop;
}



// MARK: - Specific style change queries

bool ComputedStyle::scrollAnchoringSuppressionStyleDidChange(const ComputedStyle* other) const
{
    // https://drafts.csswg.org/css-scroll-anchoring/#suppression-triggers
    // Determine if there are any style changes that should result in an scroll anchoring suppression
    if (!other)
        return false;

    if (m_nonInheritedData->boxData.ptr() != other->m_nonInheritedData->boxData.ptr()) {
        SUPPRESS_UNCOUNTED_LOCAL auto& boxData = m_nonInheritedData->boxData.get();
        SUPPRESS_UNCOUNTED_LOCAL auto& otherBoxData = other->m_nonInheritedData->boxData.get();
        if (boxData.width != otherBoxData.width
            || boxData.minWidth != otherBoxData.minWidth
            || boxData.maxWidth != otherBoxData.maxWidth
            || boxData.height != otherBoxData.height
            || boxData.minHeight != otherBoxData.minHeight
            || boxData.maxHeight != otherBoxData.maxHeight)
            return true;
    }

    if (overflowAnchor() != other->overflowAnchor() && overflowAnchor() == OverflowAnchor::None)
        return true;

    if (position() != other->position())
        return true;

    if (m_nonInheritedData->surroundData.ptr() != other->m_nonInheritedData->surroundData.ptr()) {
        SUPPRESS_UNCOUNTED_LOCAL auto& surroundData = m_nonInheritedData->surroundData.get();
        SUPPRESS_UNCOUNTED_LOCAL auto& otherSurroundData = other->m_nonInheritedData->surroundData.get();
        if (surroundData.margin != otherSurroundData.margin)
            return true;

        if (surroundData.padding != otherSurroundData.padding)
            return true;

        if (position() != PositionType::Static) {
            if (surroundData.inset != otherSurroundData.inset)
                return true;
        }
    }

    if (m_nonInheritedData->miscData.ptr() != other->m_nonInheritedData->miscData.ptr()) {
        SUPPRESS_UNCOUNTED_LOCAL auto& miscData = m_nonInheritedData->miscData.get();
        SUPPRESS_UNCOUNTED_LOCAL auto& otherMiscData = other->m_nonInheritedData->miscData.get();
        if (miscData.transform != otherMiscData.transform)
            return true;
    }

    // The spec doesn't list `translate`, `rotate`, `scale` but test them here.
    // https://github.com/w3c/csswg-drafts/issues/13489
    if (m_nonInheritedData->rareData.ptr() != other->m_nonInheritedData->rareData.ptr()) {
        SUPPRESS_UNCOUNTED_LOCAL auto& rareData = m_nonInheritedData->rareData.get();
        SUPPRESS_UNCOUNTED_LOCAL auto& otherRareData = other->m_nonInheritedData->rareData.get();
        if (rareData.translate != otherRareData.translate
            || rareData.rotate != otherRareData.rotate
            || rareData.scale != otherRareData.scale) {
            return true;
        }
    }
    return false;
}

bool ComputedStyle::outOfFlowPositionStyleDidChange(const ComputedStyle* other) const
{
    // https://drafts.csswg.org/css-scroll-anchoring/#suppression-triggers
    // Determine if there is a style change that causes an element to become or stop
    // being absolutely or fixed positioned
    return other && hasOutOfFlowPosition() != other->hasOutOfFlowPosition();
}

// MARK: - Used Values

const WTF::String& ComputedStyle::hyphenString() const
{
    ASSERT(hyphens() != Hyphens::None);

    return WTF::switchOn(hyphenateCharacter(),
        [&](const CSS::Keyword::Auto&) -> const WTF::String& {
            // FIXME: This should depend on locale.
            static MainThreadNeverDestroyed<const WTF::String> hyphenMinusString(span(hyphenMinus));
            static MainThreadNeverDestroyed<const WTF::String> hyphenString(span(hyphen));

            return protect(protect(fontCascade())->primaryFont())->glyphForCharacter(hyphen) ? hyphenString : hyphenMinusString;
        },
        [](const String& string) -> const WTF::String& {
            return string.value;
        }
    );
}

float ComputedStyle::usedStrokeWidth(const IntSize& viewportSize) const
{
    // Use the stroke-width and stroke-color value combination only if stroke-color has been explicitly specified.
    // Since there will be no visible stroke when stroke-color is not specified (transparent by default), we fall
    // back to the legacy Webkit text stroke combination in that case.
    if (!hasExplicitlySetStrokeColor())
        return Style::evaluate<float>(textStrokeWidth(), usedZoomForLength());

    return WTF::switchOn(strokeWidth(),
        [&](const Style::StrokeWidth::Fixed& fixedStrokeWidth) -> float {
            return Style::evaluate<float>(fixedStrokeWidth, usedZoomForLength());
        },
        [&](const Style::StrokeWidth::Percentage& percentageStrokeWidth) -> float {
            // According to the spec, https://drafts.fxtf.org/paint/#stroke-width, the percentage is relative to the scaled viewport size.
            // The scaled viewport size is the geometric mean of the viewport width and height.
            return percentageStrokeWidth.value * (viewportSize.width() + viewportSize.height()) / 200.0f;
        },
        [&](const Style::StrokeWidth::Calc& calcStrokeWidth) -> float {
            // FIXME: It is almost certainly wrong that calc and percentage are being handled differently - https://bugs.webkit.org/show_bug.cgi?id=296482
            return Style::evaluate<float>(calcStrokeWidth, viewportSize.width(), usedZoomForLength());
        }
    );
}

WebCore::Color ComputedStyle::usedStrokeColor(StyleColorOptionsPurpose purpose) const
{
    auto strokeColor = strokeColorResolver().visitedDependentResolveColor({ }, purpose);
    auto textStrokeColor = textStrokeColorResolver().visitedDependentResolveColor({ }, purpose);
    return hasExplicitlySetStrokeColor() ? strokeColor : textStrokeColor;
}

WebCore::Color ComputedStyle::usedStrokeColorApplyingColorFilter() const
{
    return hasExplicitlySetStrokeColor() ? visitedDependentStrokeColorApplyingColorFilter() : visitedDependentTextStrokeColorApplyingColorFilter();
}

static_assert(Style::Contain { Style::ContainValue::Size }.toRaw() == (1u << 0) && Style::Contain { Style::ContainValue::InlineSize }.toRaw() == (1u << 1) && Style::Contain { Style::ContainValue::Style }.toRaw() == (1u << 3) && !static_cast<uint8_t>(OutlineStyle::Auto) && static_cast<uint8_t>(OutlineStyle::None) == 1 && !static_cast<uint8_t>(UserSelect::None));

// FIXME: Move usedContain/usedUserSelect/effective* helpers to Swift once Swift imports ComputedStyle DataRef accessors directly.
Style::Contain ComputedStyle::usedContain() const
{
    return Style::Contain::fromRaw(WebCore::styleUsedContain(contain().toRaw(), containerType().hasSize(), containerType().hasInlineSize()));
}

UserSelect ComputedStyle::usedUserSelect() const
{
    return static_cast<UserSelect>(WebCore::styleUsedUserSelect(effectiveInert(), m_inheritedRareData->usedUserSelect));
}

WebCore::Color ComputedStyle::usedScrollbarThumbColor() const
{
    return WTF::switchOn(scrollbarColor(),
        [&](const CSS::Keyword::Auto&) -> WebCore::Color {
            return { };
        },
        [&](const auto& parts) -> WebCore::Color {
            Style::ColorResolver colorResolver { *this };
            if (!appleColorFilter().isNone())
                return colorResolver.colorResolvingCurrentColorApplyingColorFilter(parts.thumb);
            return colorResolver.colorResolvingCurrentColor(parts.thumb);
        }
    );
}

WebCore::Color ComputedStyle::usedScrollbarTrackColor() const
{
    return WTF::switchOn(scrollbarColor(),
        [&](const CSS::Keyword::Auto&) -> WebCore::Color {
            return { };
        },
        [&](const auto& parts) -> WebCore::Color {
            Style::ColorResolver colorResolver { *this };
            if (!appleColorFilter().isNone())
                return colorResolver.colorResolvingCurrentColorApplyingColorFilter(parts.track);
            return colorResolver.colorResolvingCurrentColor(parts.track);
        }
    );
}

WebCore::Color ComputedStyle::usedAccentColor(OptionSet<StyleColorOptions> styleColorOptions) const
{
    return WTF::switchOn(accentColor(),
        [](const CSS::Keyword::Auto&) -> WebCore::Color {
            return { };
        },
        [&](const Color& color) -> WebCore::Color {
            ColorResolver colorResolver { *this };

            auto resolvedAccentColor = colorResolver.colorResolvingCurrentColorApplyingColorFilter(color);

            if (!resolvedAccentColor.isOpaque()) {
                auto computedCanvasColor = RenderTheme::singleton().systemColor(CSSValueID::Canvas, styleColorOptions);
                resolvedAccentColor = blendSourceOver(computedCanvasColor, resolvedAccentColor);
            }

            return resolvedAccentColor;
        }
    );
}

Style::LineWidth effectiveColumnRuleWidth(const ComputedStyle& style)
{
    return Style::LineWidth { WebCore::styleEffectiveColumnRuleWidth(isVisibleBorderStyle(style.columnRuleStyle()), style.columnRuleWidth().unresolvedValue()) };
}

Style::UsedOutlineOffset effectiveOutlineOffset(const ComputedStyle& style)
{
    auto& outline = style.outline();
    if (outline.outlineOffset.isInset())
        return Style::Length<> { -effectiveOutlineWidth(style).unresolvedValue() };
    return *outline.outlineOffset.tryLength();
}

Style::LineWidth effectiveOutlineWidth(const ComputedStyle& style)
{
    auto& outline = style.outline();
    auto outlineStyleRaw = static_cast<uint8_t>(static_cast<OutlineStyle>(outline.outlineStyle));
    return Style::LineWidth { WebCore::styleEffectiveOutlineWidth(outlineStyleRaw, outline.outlineWidth.unresolvedValue(), outlineStyleRaw == static_cast<uint8_t>(OutlineStyle::Auto) ? RenderTheme::singleton().platformFocusRingWidth() : 0.0f) };
}

float effectiveOutlineSize(const ComputedStyle& style, Style::ZoomFactor zoom, float deviceScaleFactor)
{
    return std::max(0.0f, Style::evaluate<float>(effectiveOutlineWidth(style), zoom, deviceScaleFactor) + Style::evaluate<float>(effectiveOutlineOffset(style), zoom, deviceScaleFactor));
}

BlendMode ComputedStyle::usedBlendMode() const
{
    if (m_nonInheritedData->rareData->overrideBlendMode) [[unlikely]]
        return *m_nonInheritedData->rareData->overrideBlendMode;

    return blendMode();
}

// MARK: - Used background color.

Color ComputedStyle::usedBackgroundColor() const
{
    return m_nonInheritedData->backgroundData->usedBackgroundColor();
}

WebCore::Color ComputedStyle::usedBackgroundColorResolvingCurrentColor(StyleColorOptionsPurpose purpose) const
{
    return ColorResolver { *this }.resolveColor(usedBackgroundColor(), purpose);
}

WebCore::Color ComputedStyle::usedBackgroundColorResolvingCurrentColorApplyingColorFilter() const
{
    return ColorResolver { *this }.colorResolvingCurrentColorApplyingColorFilter(usedBackgroundColor());
}

WebCore::Color ComputedStyle::visitedDependentUsedBackgroundColor(OptionSet<PaintBehavior> paintBehavior, StyleColorOptionsPurpose purpose) const
{
    auto colorResolver = backgroundColorResolver();
    auto unvisitedLinkColor = usedBackgroundColorResolvingCurrentColor(purpose);

    if (colorResolver.visitedDependentShouldReturnUnvisitedLinkColor(paintBehavior))
        return unvisitedLinkColor;

    auto visitedLinkColor = colorResolver.resolveVisitedLinkColor(purpose);
    if (ColorPropertyTraits<PropertyNameConstant<CSSPropertyID::BackgroundColor>>::excludesVisitedLinkColor(visitedLinkColor))
        return unvisitedLinkColor;

    // Take the alpha from the unvisited color, but get the RGB values from the visited color.
    return visitedLinkColor.colorWithAlpha(unvisitedLinkColor.alphaAsFloat());
}

WebCore::Color ComputedStyle::visitedDependentUsedBackgroundColorApplyingColorFilter(OptionSet<PaintBehavior> paintBehavior) const
{
    auto colorResolver = backgroundColorResolver();
    auto unvisitedLinkColor = usedBackgroundColorResolvingCurrentColorApplyingColorFilter();

    if (colorResolver.visitedDependentShouldReturnUnvisitedLinkColor(paintBehavior))
        return unvisitedLinkColor;

    auto visitedLinkColor = visitedLinkBackgroundColorResolvingCurrentColorApplyingColorFilter();
    if (ColorPropertyTraits<PropertyNameConstant<CSSPropertyID::BackgroundColor>>::excludesVisitedLinkColor(visitedLinkColor))
        return unvisitedLinkColor;

    // Take the alpha from the unvisited color, but get the RGB values from the visited color.
    return visitedLinkColor.colorWithAlpha(unvisitedLinkColor.alphaAsFloat());
}

// MARK: - Derived Values

template<typename OutsetValue>
static LayoutUnit computeOutset(const OutsetValue& outsetValue, const Style::LineWidth& borderWidth, Style::ZoomFactor zoom, float deviceScaleFactor)
{
    return WTF::switchOn(outsetValue,
        [&](const typename OutsetValue::Number& number) {
            return LayoutUnit(Style::evaluate<LayoutUnit>(borderWidth, zoom, deviceScaleFactor) * number.value);
        },
        [&](const typename OutsetValue::Length& length) {
            return Style::evaluate<LayoutUnit>(length, zoom);
        }
    );
}

static LayoutBoxExtent computeOutsets(const auto& outsets, const auto& borderWidths, Style::ZoomFactor zoom, float deviceScaleFactor)
{
    return {
        computeOutset(outsets.top(), borderWidths.top(), zoom, deviceScaleFactor),
        computeOutset(outsets.right(), borderWidths.right(), zoom, deviceScaleFactor),
        computeOutset(outsets.bottom(), borderWidths.bottom(), zoom, deviceScaleFactor),
        computeOutset(outsets.left(), borderWidths.left(), zoom, deviceScaleFactor),
    };
}

LayoutBoxExtent ComputedStyle::imageOutsets(const Style::BorderImage& image, float deviceScaleFactor) const
{
    return computeOutsets(image.outset().values, Style::effectiveBorderWidths(*this), usedZoomForLength(), deviceScaleFactor);
}

LayoutBoxExtent ComputedStyle::imageOutsets(const Style::MaskBorder& image, float deviceScaleFactor) const
{
    return computeOutsets(image.outset().values, Style::effectiveBorderWidths(*this), usedZoomForLength(), deviceScaleFactor);
}

LayoutBoxExtent ComputedStyle::borderImageOutsets(float deviceScaleFactor) const
{
    return imageOutsets(borderImage(), deviceScaleFactor);
}

LayoutBoxExtent ComputedStyle::maskBorderOutsets(float deviceScaleFactor) const
{
    return imageOutsets(maskBorder(), deviceScaleFactor);
}

// MARK: - Logical

const BorderValue& ComputedStyle::borderBefore(const WritingMode writingMode) const
{
    switch (writingMode.blockDirection()) {
    case FlowDirection::TopToBottom:
        return borderTop();
    case FlowDirection::BottomToTop:
        return borderBottom();
    case FlowDirection::LeftToRight:
        return borderLeft();
    case FlowDirection::RightToLeft:
        return borderRight();
    }
    ASSERT_NOT_REACHED();
    return borderTop();
}

const BorderValue& ComputedStyle::borderAfter(const WritingMode writingMode) const
{
    switch (writingMode.blockDirection()) {
    case FlowDirection::TopToBottom:
        return borderBottom();
    case FlowDirection::BottomToTop:
        return borderTop();
    case FlowDirection::LeftToRight:
        return borderRight();
    case FlowDirection::RightToLeft:
        return borderLeft();
    }
    ASSERT_NOT_REACHED();
    return borderBottom();
}

const BorderValue& ComputedStyle::borderStart(const WritingMode writingMode) const
{
    if (writingMode.isHorizontal())
        return writingMode.isInlineLeftToRight() ? borderLeft() : borderRight();
    return writingMode.isInlineTopToBottom() ? borderTop() : borderBottom();
}

const BorderValue& ComputedStyle::borderEnd(const WritingMode writingMode) const
{
    if (writingMode.isHorizontal())
        return writingMode.isInlineLeftToRight() ? borderRight() : borderLeft();
    return writingMode.isInlineTopToBottom() ? borderBottom() : borderTop();
}

} // namespace WebCore::Style

namespace WebCore {

// MARK: - Lent style views

void LentComputedStyle::setUsedAppearance(StyleAppearance appearance) const
{
    (**this).setUsedAppearance(appearance);
}

void LentComputedStyle::setDisplayMaintainingOriginalDisplay(Style::DisplayType display) const
{
    (**this).setDisplayMaintainingOriginalDisplay(display);
}

void LentComputedStyle::setBoxShadowNone() const
{
    (**this).setBoxShadow(CSS::Keyword::None { });
}

void LentComputedStyle::setBorderTopWidth(const Style::LineWidth& width) const
{
    (**this).setBorderTopWidth(Style::LineWidth { width });
}

void LentComputedStyle::setBorderRightWidth(const Style::LineWidth& width) const
{
    (**this).setBorderRightWidth(Style::LineWidth { width });
}

void LentComputedStyle::setBorderBottomWidth(const Style::LineWidth& width) const
{
    (**this).setBorderBottomWidth(Style::LineWidth { width });
}

void LentComputedStyle::setBorderLeftWidth(const Style::LineWidth& width) const
{
    (**this).setBorderLeftWidth(Style::LineWidth { width });
}

void LentComputedStyle::resetBorderTop() const
{
    (**this).resetBorderTop();
}

void LentComputedStyle::resetBorderRight() const
{
    (**this).resetBorderRight();
}

void LentComputedStyle::resetBorderBottom() const
{
    (**this).resetBorderBottom();
}

void LentComputedStyle::resetBorderLeft() const
{
    (**this).resetBorderLeft();
}

void LentComputedStyle::setPaddingBox(const Style::PaddingBox& box) const
{
    (**this).setPaddingBox(Style::PaddingBox { box });
}

void LentComputedStyle::setWhiteSpaceCollapse(WhiteSpaceCollapse value) const
{
    (**this).setWhiteSpaceCollapse(value);
}

void LentComputedStyle::setTextWrapMode(TextWrapMode value) const
{
    (**this).setTextWrapMode(value);
}

void LentComputedStyle::setWidth(const Style::PreferredSize& width) const
{
    (**this).setWidth(Style::PreferredSize { width });
}

void LentComputedStyle::setHeight(const Style::PreferredSize& height) const
{
    (**this).setHeight(Style::PreferredSize { height });
}

void LentComputedStyle::setLogicalWidth(const Style::PreferredSize& width) const
{
    (**this).setLogicalWidth(Style::PreferredSize { width });
}

void LentComputedStyle::setLogicalHeight(const Style::PreferredSize& height) const
{
    (**this).setLogicalHeight(Style::PreferredSize { height });
}

void LentComputedStyle::setMinWidth(const Style::MinimumSize& width) const
{
    (**this).setMinWidth(Style::MinimumSize { width });
}

void LentComputedStyle::setMinHeight(const Style::MinimumSize& height) const
{
    (**this).setMinHeight(Style::MinimumSize { height });
}

void LentComputedStyle::setInitialLineHeight() const
{
    (**this).setLineHeight(Style::ComputedStyle::initialLineHeight());
}

void LentComputedStyle::setInitialTextAutosizingAdjustedLineHeight() const
{
    (**this).setTextAutosizingAdjustedLineHeight(Style::ComputedStyle::initialLineHeight());
}

void LentComputedStyle::setInsideDefaultButton(bool value) const
{
    (**this).setInsideDefaultButton(value);
}

void LentComputedStyle::setOverflowX(Overflow overflow) const
{
    (**this).setOverflowX(overflow);
}

void LentComputedStyle::setOverflowY(Overflow overflow) const
{
    (**this).setOverflowY(overflow);
}

void LentComputedStyle::resetBorder() const
{
    (**this).resetBorder();
}

void LentComputedStyle::setAlignSelfStretch() const
{
    (**this).setAlignSelf(CSS::Keyword::Stretch { });
}

void LentComputedStyle::setColor(const Color& color) const
{
    (**this).setColor(Color { color });
}

void LentComputedStyle::setInsideSubmitButton(bool value) const
{
    (**this).setInsideSubmitButton(value);
}

void LentComputedStyle::setMarginEnd(float value) const
{
    (**this).setMarginEnd(Style::MarginEdge::Fixed { value });
}

FloatBoxExtent LentConstComputedStyle::evaluatedBorderWidths() const
{
    return Style::evaluate<FloatBoxExtent>(Style::effectiveBorderWidths(**this).to<Style::LineWidthBox>(), (**this).usedZoomForLength(), (**this).deviceScaleFactor());
}

std::optional<int> LentConstComputedStyle::truncatedFixedWidthResolvingZoom() const
{
    auto fixedWidth = (**this).width().tryFixed();
    if (!fixedWidth)
        return std::nullopt;
    return static_cast<int>(fixedWidth->resolveZoom((**this).usedZoomForLength()));
}

std::optional<int> LentConstComputedStyle::truncatedFixedHeightResolvingZoom() const
{
    auto fixedHeight = (**this).height().tryFixed();
    if (!fixedHeight)
        return std::nullopt;
    return static_cast<int>(fixedHeight->resolveZoom((**this).usedZoomForLength()));
}

int LentConstComputedStyle::emToPxZoomedInt(double value) const
{
    return Style::emToPxZoomed<int>(value, **this);
}

float LentConstComputedStyle::emToPx(double value, const Document& document) const
{
    return Style::emToPx<float>(value, **this, document);
}

OptionSet<StyleColorOptions> LentConstComputedStyle::styleColorOptions(const Document& document, StyleColorOptionsPurpose purpose) const
{
    return document.styleColorOptions(&**this, purpose);
}

} // namespace WebCore
