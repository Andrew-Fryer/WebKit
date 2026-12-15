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

internal import WebCore_Private.Core.Document
internal import WebCore_Private.Core.Element
internal import WebCore_Private.Core.FormControlsBoundaryTypesInlines
internal import WebCore_Private.Core.FrameSelection
internal import WebCore_Private.Core.HTMLInputElement
internal import WebCore_Private.Core.RenderElement
internal import WebCore_Private.Core.RenderObject
internal import WebCore_Private.Core.RenderTheme
internal import WebCore_Private.Core.StyleAppearance

// RenderTheme's state queries and the style tests the theme's callers make.

// swift-format-ignore: AllPublicDeclarationsHaveDocumentation
@cxx
@implementation
public func renderThemeIsControlStyled(_ self: borrowing WebCore.RenderTheme, _ style: WebCore.LentConstComputedStyle) -> Bool {
    switch style.pointee.usedAppearance() {
    case .PushButton, .SquareButton, .ColorWell, .DefaultButton, .Button, .Listbox, .Menulist, .ProgressBar, .Meter,
        // FIXME: SearchFieldPart should be included here when making search fields style-able.
        .TextField, .TextArea:
        // Test the style to see if the UA border and background match.
        return style.nativeAppearanceDisabled()
    default:
        return false
    }
}

// swift-format-ignore: AllPublicDeclarationsHaveDocumentation
@cxx
@implementation
public func renderThemeSupportsFocusRing(
    _ self: borrowing WebCore.RenderTheme,
    _: borrowing WebCore.RenderElement,
    _ style: WebCore.LentConstComputedStyle
) -> Bool {
    let appearance = style.pointee.usedAppearance()
    return style.pointee.hasUsedAppearance()
        && appearance != .TextField
        && appearance != .TextArea
        && appearance != .MenulistButton
        && appearance != .Listbox
}

extension WebCore.RenderTheme {
    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func isChecked(_ renderer: borrowing WebCore.RenderElement) -> Bool {
        guard let element = WebCore.dynamicDowncastHTMLInputElement(renderer.element()) else { return false }
        return element.matchesCheckedPseudoClass()
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func isIndeterminate(_ renderer: borrowing WebCore.RenderElement) -> Bool {
        // This does not currently support multiple elements and therefore radio buttons are excluded.
        // FIXME: However, what about <progress>?
        guard let input = WebCore.dynamicDowncastHTMLInputElement(renderer.element()) else { return false }
        return input.isCheckbox() && input.matchesIndeterminatePseudoClass()
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func isEnabled(_ renderer: borrowing WebCore.RenderElement) -> Bool {
        guard let element = renderer.element() else { return false }
        return !element.isDisabledFormControl()
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func isFocused(_ renderer: borrowing WebCore.RenderElement) -> Bool {
        guard let element = renderer.element() else { return false }

        // FIXME: This should be part of RenderTheme::extractControlStyleForRenderer().
        var delegate = element
        if element.isSliderThumbElement() {
            guard let host = element.shadowHost(), WebCore.dynamicDowncastHTMLInputElement(host) != nil else {
                fatalError("A slider thumb has no host input.")
            }
            delegate = host
        }

        let document = delegate.document()
        return delegate.isSameNode(document.focusedElement()) && WebCore.documentFrameSelectionIsFocusedAndActive(document)
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func isDefault(_ renderer: borrowing WebCore.RenderElement) -> Bool {
        let renderer = copy renderer

        // A button should only have the default appearance if the page is active
        if !isWindowActive(renderer) {
            return false
        }

        return renderer[.Style].usedAppearance() == .DefaultButton
    }
}
