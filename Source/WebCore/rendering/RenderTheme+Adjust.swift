// Copyright (C) 2026 Apple Inc. All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
// 1. Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright
//    notice, this list of conditions and the following disclaimer in the
//    documentation and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY APPLE INC. ``AS IS'' AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE INC. OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
// EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
// PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
// OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

internal import WebCore_Private.Core.BoxSides
internal import WebCore_Private.Core.Color
internal import WebCore_Private.Core.ColorBlending
internal import WebCore_Private.Core.DeprecatedGlobalSettings
internal import WebCore_Private.Core.Element
internal import WebCore_Private.Core.FormControlsBoundaryTypesInlines
internal import WebCore_Private.Core.HTMLElement
internal import WebCore_Private.Core.HTMLInputElement
internal import WebCore_Private.Core.HTMLTreeBuilderSwiftSupport
internal import WebCore_Private.Core.LayoutUnit
internal import WebCore_Private.Core.LocalizedStrings
internal import WebCore_Private.Core.RectEdges
internal import WebCore_Private.Core.RenderBox
internal import WebCore_Private.Core.RenderTheme
internal import WebCore_Private.Core.StyleAppearance
internal import WebCore_Private.Core.StylePadding
internal import WebCore_Private.Core.TagName
internal import WebCore_Private.Core.WritingMode

// RenderTheme's style adjustments, padding and baseline defaults, and the small per-theme queries and labels.

private func zeroPaddingBox() -> WebCore.Style.PaddingBox {
    WebCore.Style.PaddingBox(WebCore.Style.PaddingEdge.fixed(0))
}

// swift-format-ignore: AllPublicDeclarationsHaveDocumentation
@cxx
@implementation
public func renderThemeAdjustMenuListStyle(
    _ self: borrowing WebCore.RenderTheme,
    _ style: WebCore.LentComputedStyle,
    _: WebCore.Element?
) {
    style.setOverflowX(.Visible)
    style.setOverflowY(.Visible)
}

// swift-format-ignore: AllPublicDeclarationsHaveDocumentation
@cxx
@implementation
public func renderThemePlatformPopupInternalPaddingBox(
    _ self: borrowing WebCore.RenderTheme,
    _ style: WebCore.LentConstComputedStyle
) -> WebCore.Style.PaddingBox {
    zeroPaddingBox()
}

// swift-format-ignore: AllPublicDeclarationsHaveDocumentation
@cxx
@implementation
public func renderThemePopupInternalPaddingBoxForWritingMode(
    _ padding: WebCore.Style.PaddingBox,
    _ writingMode: WebCore.WritingMode
) -> WebCore.Style.PaddingBox {
    // Platform returns padding in horizontal-tb LTR.
    var result = zeroPaddingBox()
    if writingMode.isLineInverted() {
        result.setAfter(padding.valueAt(.Top), writingMode)
        result.setBefore(padding.valueAt(.Bottom), writingMode)
    } else {
        result.setBefore(padding.valueAt(.Top), writingMode)
        result.setAfter(padding.valueAt(.Bottom), writingMode)
    }
    result.setStart(padding.valueAt(.Left), writingMode)
    result.setEnd(padding.valueAt(.Right), writingMode)
    return result
}

extension WebCore.RenderTheme {
    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public static func hasAppearanceForElementTypeFromUAStyle(_ element: borrowing WebCore.Element) -> Bool {
        // NOTE: This is just a legacy hard-coded list of elements that have some appearance value in html.css
        // FIXME: Remove when devolvable widgets are universally enabled.
        // FIXME: Should these be hasTagName() checks to also enforce the namespace?
        element.hasLocalName(WebCore.tagNameString(.input))
            || element.hasLocalName(WebCore.tagNameString(.textarea))
            || element.hasLocalName(WebCore.tagNameString(.button))
            || element.hasLocalName(WebCore.tagNameString(.progress))
            || element.hasLocalName(WebCore.tagNameString(.select))
            || element.hasLocalName(WebCore.tagNameString(.meter))
            || (element.isInUserAgentShadowTree() && WebCore.elementIsListButtonPart(element))
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func isControlContainer(_ appearance: WebCore.StyleAppearance) -> Bool {
        // There are more leaves than this, but we'll patch this function as we add support for
        // more controls.
        appearance != .Checkbox && appearance != .Radio
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func baselinePosition(_ box: borrowing WebCore.RenderBox) -> Int32 {
        if box.isHorizontalWritingMode() {
            return box.borderBoxHeight().toInt()
        }
        return WebCore.LayoutUnit(Double(box.borderBoxWidth().toFloat() / 2)).toInt()
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func controlPadding(
        _ appearance: WebCore.StyleAppearance,
        _ padding: WebCore.Style.PaddingBox,
        _ zoomFactor: Float
    ) -> WebCore.Style.PaddingBox {
        switch appearance {
        case .Menulist, .MenulistButton, .Checkbox, .Radio:
            return zeroPaddingBox()
        default:
            return padding
        }
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func shouldHaveSpinButton(_ inputElement: borrowing WebCore.HTMLInputElement) -> Bool {
        inputElement.isSteppable() && !inputElement.isRangeControl()
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func setColorWellSwatchBackground(_ swatch: WebCore.HTMLElement, _ color: WebCore.Color) {
        let backgroundColor = color.isOpaque() ? color : WebCore.blendSourceOver(.white, color)
        WebCore.htmlElementSetBackgroundColor(swatch, backgroundColor)
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func fileListDefaultLabel(_ multipleFilesAllowed: Bool) -> WTF.String {
        if multipleFilesAllowed {
            return WebCore.fileButtonNoFilesSelectedLabel()
        }
        return WebCore.fileButtonNoFileSelectedLabel()
    }

    #if ENABLE_ATTACHMENT_ELEMENT
    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func attachmentStyleSheet() -> WTF.String {
        assert(WebCore.DeprecatedGlobalSettings.attachmentElementEnabled())
        return WTF.String("attachment { appearance: auto; }")
    }
    #endif
}
