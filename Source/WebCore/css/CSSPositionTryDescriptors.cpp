/*
 * Copyright (C) 2025 Samuel Weinig <sam@webkit.org>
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
 * PROFITS;OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
 * OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "config.h"
#include "CSSPositionTryDescriptors.h"

#include "CSSPositionTryRule.h"
#include "CSSStyleSheet.h"
#include "ExceptionOr.h"
#include "StyleDocumentScope.h"
#include <wtf/TZoneMallocInlines.h>

namespace WebCore {

WTF_MAKE_TZONE_ALLOCATED_IMPL(CSSPositionTryDescriptors);

CSSPositionTryDescriptors::CSSPositionTryDescriptors(MutableStyleProperties& propertySet, CSSPositionTryRule& parentRule)
    : PropertySetCSSDescriptors(propertySet, parentRule)
{
}

CSSPositionTryDescriptors::~CSSPositionTryDescriptors() = default;

StyleRuleType CSSPositionTryDescriptors::ruleType() const
{
    return StyleRuleType::PositionTry;
}

// MARK: - Descriptors

ExceptionOr<void> CSSPositionTryDescriptors::setMargin(const String& value)
{
    return setPropertyInternal(CSSPropertyID::Margin, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setMarginTop(const String& value)
{
    return setPropertyInternal(CSSPropertyID::MarginTop, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setMarginRight(const String& value)
{
    return setPropertyInternal(CSSPropertyID::MarginRight, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setMarginBottom(const String& value)
{
    return setPropertyInternal(CSSPropertyID::MarginBottom, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setMarginLeft(const String& value)
{
    return setPropertyInternal(CSSPropertyID::MarginLeft, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setMarginBlock(const String& value)
{
    return setPropertyInternal(CSSPropertyID::MarginBlock, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setMarginBlockStart(const String& value)
{
    return setPropertyInternal(CSSPropertyID::MarginBlockStart, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setMarginBlockEnd(const String& value)
{
    return setPropertyInternal(CSSPropertyID::MarginBlockEnd, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setMarginInline(const String& value)
{
    return setPropertyInternal(CSSPropertyID::MarginInline, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setMarginInlineStart(const String& value)
{
    return setPropertyInternal(CSSPropertyID::MarginInlineStart, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setMarginInlineEnd(const String& value)
{
    return setPropertyInternal(CSSPropertyID::MarginInlineEnd, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setInset(const String& value)
{
    return setPropertyInternal(CSSPropertyID::Inset, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setInsetBlock(const String& value)
{
    return setPropertyInternal(CSSPropertyID::InsetBlock, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setInsetBlockStart(const String& value)
{
    return setPropertyInternal(CSSPropertyID::InsetBlockStart, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setInsetBlockEnd(const String& value)
{
    return setPropertyInternal(CSSPropertyID::InsetBlockEnd, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setInsetInline(const String& value)
{
    return setPropertyInternal(CSSPropertyID::InsetInline, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setInsetInlineStart(const String& value)
{
    return setPropertyInternal(CSSPropertyID::InsetInlineStart, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setInsetInlineEnd(const String& value)
{
    return setPropertyInternal(CSSPropertyID::InsetInlineEnd, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setTop(const String& value)
{
    return setPropertyInternal(CSSPropertyID::Top, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setLeft(const String& value)
{
    return setPropertyInternal(CSSPropertyID::Left, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setRight(const String& value)
{
    return setPropertyInternal(CSSPropertyID::Right, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setBottom(const String& value)
{
    return setPropertyInternal(CSSPropertyID::Bottom, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setWidth(const String& value)
{
    return setPropertyInternal(CSSPropertyID::Width, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setMinWidth(const String& value)
{
    return setPropertyInternal(CSSPropertyID::MinWidth, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setMaxWidth(const String& value)
{
    return setPropertyInternal(CSSPropertyID::MaxWidth, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setHeight(const String& value)
{
    return setPropertyInternal(CSSPropertyID::Height, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setMinHeight(const String& value)
{
    return setPropertyInternal(CSSPropertyID::MinHeight, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setMaxHeight(const String& value)
{
    return setPropertyInternal(CSSPropertyID::MaxHeight, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setBlockSize(const String& value)
{
    return setPropertyInternal(CSSPropertyID::BlockSize, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setMinBlockSize(const String& value)
{
    return setPropertyInternal(CSSPropertyID::MinBlockSize, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setMaxBlockSize(const String& value)
{
    return setPropertyInternal(CSSPropertyID::MaxBlockSize, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setInlineSize(const String& value)
{
    return setPropertyInternal(CSSPropertyID::InlineSize, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setMinInlineSize(const String& value)
{
    return setPropertyInternal(CSSPropertyID::MinInlineSize, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setMaxInlineSize(const String& value)
{
    return setPropertyInternal(CSSPropertyID::MaxInlineSize, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setPlaceSelf(const String& value)
{
    return setPropertyInternal(CSSPropertyID::PlaceSelf, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setAlignSelf(const String& value)
{
    return setPropertyInternal(CSSPropertyID::AlignSelf, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setJustifySelf(const String& value)
{
    return setPropertyInternal(CSSPropertyID::JustifySelf, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setPositionAnchor(const String& value)
{
    return setPropertyInternal(CSSPropertyID::PositionAnchor, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setPositionArea(const String& value)
{
    return setPropertyInternal(CSSPropertyID::PositionArea, value, IsImportant::No);
}

ExceptionOr<void> CSSPositionTryDescriptors::setPropertyInternal(CSSPropertyID propertyID, const String& value, IsImportant isImportant)
{
    auto result = PropertySetCSSDescriptors::setPropertyInternal(propertyID, value, isImportant);

    auto invalidateAllRememberedLastSuccessfulPositionOptions = [&] () {
        RefPtr strongParentRule = m_parentRule.get();
        ASSERT(strongParentRule);
        if (!strongParentRule)
            return;

        RefPtr parentStyleSheet = strongParentRule->parentStyleSheet();
        ASSERT(parentStyleSheet);
        if (!parentStyleSheet)
            return;

        if (CheckedPtr parentStyleSheetScope = parentStyleSheet->styleScope()) {
            // FIXME: only invalidate elements that use this position-try rule in position-try-fallbacks
            protect(parentStyleSheetScope->documentScope())->setLastSuccessfulPositionOptionIndexMap({ });
        }
    };

    invalidateAllRememberedLastSuccessfulPositionOptions();

    return result;
}

} // namespace WebCore
