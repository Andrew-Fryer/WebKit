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

#pragma once

// Types and entry points of the form-control Swift boundary: the aliases Swift cannot spell, the views C++ lends it,
// the global functions that RenderTheme's and RenderThemeMac's C++ forwarders call, and the helpers only the
// form-control Swift calls. The other forwarders call functions declared in their own classes' headers.
// Swift imports this module as WebCore_Private.Core.FormControlsBoundaryTypesInlines.

#include "ColorTypes.h"
#include "ControlPart.h"
#include "ControlStyle.h"
#include "HTMLButtonElement.h"
#include "HTMLInputElement.h"
#include "HTMLSelectElement.h"
#include "LayoutRect.h"
#include "RenderBox.h"
#include "RenderFlexibleBox.h"
#include "RenderMeter.h"
#include "RenderTheme.h"
#include "StyleColorOptions.h"
#include "StyleComputedStyle+GettersInlines.h"
#include "StyleLineWidth.h"
#include "StylePadding.h"
#include "WritingMode.h"
#if PLATFORM(MAC)
#include "PaintInfo.h"
#include "RenderThemeMac.h"
#endif
#include <optional>
#include <utility>
#include <wtf/OptionSet.h>
#include <wtf/RefPtr.h>
#include <wtf/Vector.h>
#include <wtf/text/WTFString.h>

namespace WebCore {

class Color;
class Document;
class Element;
class FloatRect;
class FloatRoundedRect;
class FragmentedSharedBuffer;
class HTMLElement;
class RenderElement;
class Scrollbar;
class TextControlInnerTextElement;

} // namespace WebCore

using FormControlsStyleColorOptionSet = OptionSet<WebCore::StyleColorOptions>;
using FormControlsControlStyleStateSet = OptionSet<WebCore::ControlStyle::State>;
using FormControlsControlPartPtr = RefPtr<WebCore::ControlPart>;
using FormControlsStringVector4 = Vector<String, 4>;
using FormControlsStringVector2 = Vector<String, 2>;
using FormControlsSharedBufferPtr = RefPtr<WebCore::FragmentedSharedBuffer>;
using FormControlsLayoutUnitPair = std::pair<WebCore::LayoutUnit, WebCore::LayoutUnit>;
using FormControlsOptionalInt = std::optional<int>;
using FormControlsOptionalLayoutRect = std::optional<WebCore::LayoutRect>;
using FormControlsInnerTextElementPtr = RefPtr<WebCore::TextControlInnerTextElement>;
using FormControlsScrollbarRef = Ref<WebCore::Scrollbar>;
using FormControlsOptionalBool = std::optional<bool>;
using FormControlsOptionalLineWidthBox = std::optional<WebCore::Style::LineWidthBox>;
using FormControlsOptionalLayoutPoint = std::optional<WebCore::LayoutPoint>;
using FormControlsScrollbarPtr = RefPtr<WebCore::Scrollbar>;
using FormControlsSRGBA8 = WebCore::SRGBA<uint8_t>;

// Defined in RenderTheme+Adjust.swift and RenderTheme+States.swift: RenderTheme's members that keep a C++ forwarder call these.
WEBCORE_EXPORT WebCore::Style::PaddingBox renderThemePlatformPopupInternalPaddingBox(const WebCore::RenderTheme& self, WebCore::LentConstComputedStyle);
WEBCORE_EXPORT WebCore::Style::PaddingBox renderThemePopupInternalPaddingBoxForWritingMode(WebCore::Style::PaddingBox, WebCore::WritingMode);
WEBCORE_EXPORT bool renderThemeIsControlStyled(const WebCore::RenderTheme& self, WebCore::LentConstComputedStyle);
WEBCORE_EXPORT bool renderThemeSupportsFocusRing(const WebCore::RenderTheme& self, const WebCore::RenderElement&, WebCore::LentConstComputedStyle);
WEBCORE_EXPORT void renderThemeAdjustMenuListStyle(const WebCore::RenderTheme& self, WebCore::LentComputedStyle, const WebCore::Element*);

namespace WebCore {

// Helpers that only WebCore's form-control Swift calls, each for a limitation its FIXME names.

// FIXME: Move elementIsListButtonPart() to Swift when the generated UserAgentParts.h is a private header.
bool elementIsListButtonPart(const Element&);

// FIXME: (rdar://N) Swift does not import Document::frame().
bool documentFrameSelectionIsFocusedAndActive(const Document&);

// FIXME: (rdar://N) A C++ member taking a bool* imports into Swift as unsafe.
void htmlElementSetBackgroundColor(HTMLElement&, const Color&);

// FIXME: (rdar://N) Swift cannot downcast a foreign reference type.
inline HTMLButtonElement* dynamicDowncastHTMLButtonElement(Node* node) { return dynamicDowncast<HTMLButtonElement>(node); }
// FIXME: (rdar://N) Swift cannot downcast a foreign reference type.
inline HTMLInputElement* dynamicDowncastHTMLInputElement(Node* node) { return dynamicDowncast<HTMLInputElement>(node); }

// FIXME: (rdar://N) Swift imports listItems(), a const reference, as an unsafe pointer.
inline int formControlsListItemCount(const HTMLSelectElement& select) { return select.listItems().size(); }
// FIXME: (rdar://N) Swift imports listItems(), a const reference, as an unsafe pointer.
inline HTMLElement& formControlsListItem(const HTMLSelectElement& select, int index) { return *select.listItems()[index]; }

// FIXME: (rdar://N) Swift cannot downcast a foreign reference type.
inline RenderBox* downcastRenderBox(RenderObject* object) { return downcast<RenderBox>(object); }
// FIXME: (rdar://N) Swift cannot downcast a foreign reference type.
inline const RenderBox* dynamicDowncastRenderBox(const RenderObject* object) { return dynamicDowncast<RenderBox>(object); }

// The box's border shape for the rect, as a rounded rect snapped to device pixels: the rect a control part draws in.
// FIXME: (rdar://N) Swift imports UsedStyle, which refers to the renderer's style, as an unsafe type.
FloatRoundedRect formControlsControlPartBorderRect(const RenderBox&, FloatRect zoomedRect, float deviceScaleFactor);

// FIXME: (rdar://N) Swift cannot downcast a foreign reference type.
inline RenderFlexibleBox* dynamicDowncastRenderFlexibleBox(RenderObject* object) { return dynamicDowncast<RenderFlexibleBox>(object); }

// FIXME: (rdar://N) Swift cannot downcast a foreign reference type.
inline const RenderMeter* dynamicDowncastRenderMeter(const RenderObject* object) { return dynamicDowncast<RenderMeter>(object); }

#if PLATFORM(COCOA)
// Defined in RenderThemeCocoa.mm.

// FIXME: (rdar://N) Swift cannot iterate HTMLDataListElement::suggestions(), a FilteredElementDescendantRange.
Vector<double> formControlsSliderTickValues(HTMLInputElement&);

// FIXME: (rdar://N) Swift imports Element::existingComputedStyle() only as an unsafe pointer.
StyleAppearance formControlsShadowHostUsedAppearance(const Element&);

// FIXME: (rdar://N) Swift does not import ComputedStyle::outlineStyle(): "value of type 'WebCore.Style.ComputedStyle' has no member 'outlineStyle'".
bool formControlsOutlineStyleIsAuto(const Style::ComputedStyle&);

// FIXME: (rdar://N) Swift does not import Style::Content.
bool formControlsStyleHasDataOrNoContent(const Style::ComputedStyle&);
#endif

} // namespace WebCore

#if PLATFORM(MAC)
// Defined in RenderThemeMac.swift: RenderThemeMac's members that keep a C++ forwarder call these.
// FIXME: (rdar://N) Swift cannot implement a member taking a C++ reference to a value without @unsafe.
WEBCORE_EXPORT bool renderThemeMacCanPaint(const WebCore::RenderThemeMac& self, WebCore::PaintInfoView, bool formControlRefreshEnabled, WebCore::StyleAppearance);
// FIXME: (rdar://N) Swift cannot implement a member taking a C++ reference to a value without @unsafe.
WEBCORE_EXPORT WebCore::FloatRect renderThemeMacInflateRectForControlRenderer(WebCore::RenderThemeMac& self, const WebCore::RenderElement& renderer, WebCore::FloatRect);
// FIXME: (rdar://N) Swift cannot implement a member taking a C++ reference to a value without @unsafe.
WEBCORE_EXPORT int renderThemeMacMinimumMenuListSize(const WebCore::RenderThemeMac& self, WebCore::LentConstComputedStyle);
#endif
