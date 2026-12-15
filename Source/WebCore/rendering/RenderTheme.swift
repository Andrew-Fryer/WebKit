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

internal import WebCore_Private.Core.Color
internal import WebCore_Private.Core.ColorBlending
internal import WebCore_Private.Core.ControlPart
internal import WebCore_Private.Core.Element
internal import WebCore_Private.Core.FloatRect
internal import WebCore_Private.Core.FloatSize
internal import WebCore_Private.Core.FormControlsBoundaryTypesInlines
internal import WebCore_Private.Core.HTMLElement
internal import WebCore_Private.Core.HTMLInputElement
internal import WebCore_Private.Core.LayoutRect
internal import WebCore_Private.Core.PaintInfo
internal import WebCore_Private.Core.RenderBox
internal import WebCore_Private.Core.RenderElement
internal import WebCore_Private.Core.RenderLayerModelObject
internal import WebCore_Private.Core.RenderMeter
internal import WebCore_Private.Core.RenderObject
internal import WebCore_Private.Core.RenderText
internal import WebCore_Private.Core.RenderTheme
internal import WebCore_Private.Core.StyleAppearance

#if WTF_PLATFORM_COCOA
internal import wtf.Core.cocoa.RuntimeApplicationChecksCocoa
#endif

// MARK: Colors

extension WebCore.Color {
    // FIXME: (rdar://N) A static constexpr data member is not imported into Swift, so these copy Color's named colors, which RenderTheme.cpp pins.
    static var black: Self { .srgba(0, 0, 0) }
    static var white: Self { .srgba(255, 255, 255) }
    static var darkGray: Self { .srgba(128, 128, 128) }
    static var lightGray: Self { .srgba(192, 192, 192) }
    static var yellow: Self { .srgba(255, 255, 0) }
    static var red: Self { .srgba(255, 0, 0) }
    static var blue: Self { .srgba(0, 0, 255) }
    static var green: Self { .srgba(0, 255, 0) }

    static func srgba(_ red: UInt8, _ green: UInt8, _ blue: UInt8, _ alpha: UInt8 = 255) -> Self {
        Self(FormControlsSRGBA8(red, green, blue, alpha))
    }
}

extension WebCore.RenderTheme {
    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func transformSelectionBackgroundColor(_ color: WebCore.Color, _ options: FormControlsStyleColorOptionSet) -> WebCore.Color {
        WebCore.blendWithWhite(color)
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func platformActiveSelectionBackgroundColor(_ options: FormControlsStyleColorOptionSet) -> WebCore.Color {
        // Use a blue color by default if the platform theme doesn't define anything.
        .blue
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func platformActiveSelectionForegroundColor(_ options: FormControlsStyleColorOptionSet) -> WebCore.Color {
        // Use a white color by default if the platform theme doesn't define anything.
        .white
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func platformInactiveSelectionBackgroundColor(_ options: FormControlsStyleColorOptionSet) -> WebCore.Color {
        // Use a grey color by default if the platform theme doesn't define anything.
        // This color matches Firefox's inactive color.
        .srgba(176, 176, 176)
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func platformInactiveSelectionForegroundColor(_ options: FormControlsStyleColorOptionSet) -> WebCore.Color {
        // Use a black color by default.
        .black
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func platformTextSearchHighlightColor(_ options: FormControlsStyleColorOptionSet) -> WebCore.Color {
        .yellow
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func platformAnnotationHighlightBackgroundColor(_ options: FormControlsStyleColorOptionSet) -> WebCore.Color {
        .yellow
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func platformDefaultButtonTextColor(_ options: FormControlsStyleColorOptionSet) -> WebCore.Color {
        self.systemColor(WebCore.CSSValueID.Activebuttontext, options)
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func platformSpellingMarkerColor(_ options: FormControlsStyleColorOptionSet) -> WebCore.Color {
        .red
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func platformDictationAlternativesMarkerColor(_ options: FormControlsStyleColorOptionSet) -> WebCore.Color {
        .green
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func platformAutocorrectionReplacementMarkerColor(_ options: FormControlsStyleColorOptionSet) -> WebCore.Color {
        .green
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func platformGrammarMarkerColor(_ options: FormControlsStyleColorOptionSet) -> WebCore.Color {
        .green
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func systemColor(_ cssValueId: WebCore.CSSValueID, _ options: FormControlsStyleColorOptionSet) -> WebCore.Color {
        let useDarkAppearance = options.contains(.UseDarkAppearance)
        let forVisitedLink = options.contains(.ForVisitedLink)

        switch cssValueId {
        // https://drafts.csswg.org/css-color-4/#valdef-system-color-canvas
        // Background of application content or documents.
        case .Canvas:
            return .white

        // https://drafts.csswg.org/css-color-4/#valdef-system-color-canvastext
        // Text in application content or documents.
        case .Canvastext:
            return .black

        // https://drafts.csswg.org/css-color-4/#valdef-system-color-linktext
        // Text in non-active, non-visited links. For light backgrounds, traditionally blue.
        case .Linktext:
            return defaultLinkColor(useDarkAppearance)

        // https://drafts.csswg.org/css-color-4/#valdef-system-color-visitedtext
        // Text in visited links. For light backgrounds, traditionally purple.
        case .Visitedtext:
            return defaultVisitedLinkColor(useDarkAppearance)

        // https://drafts.csswg.org/css-color-4/#valdef-system-color-activetext
        // Text in active links. For light backgrounds, traditionally red.
        case .Activetext,
            .WebkitActivelink: // Non-standard addition.
            // Color::red when light.
            return (useDarkAppearance ? WebCore.Color.srgba(255, 158, 158) : WebCore.Color.red).semanticColor()

        // https://drafts.csswg.org/css-color-4/#valdef-system-color-buttonface
        // The face background color for push buttons.
        case .Buttonface:
            return .lightGray

        // https://drafts.csswg.org/css-color-4/#valdef-system-color-buttontext
        // Text on push buttons.
        case .Buttontext:
            return .black

        // https://drafts.csswg.org/css-color-4/#valdef-system-color-buttonborder
        // The base border color for push buttons.
        case .Buttonborder:
            return .white

        // https://drafts.csswg.org/css-color-4/#valdef-system-color-field
        // Background of input fields.
        case .Field:
            return .white

        // https://drafts.csswg.org/css-color-4/#valdef-system-color-fieldtext
        // Text in input fields.
        case .Fieldtext:
            return .black

        // https://drafts.csswg.org/css-color-4/#valdef-system-color-highlight
        // Background of selected text, for example from ::selection.
        case .Highlight:
            return .srgba(181, 213, 255)

        // https://drafts.csswg.org/css-color-4/#valdef-system-color-highlighttext
        // Text of selected text.
        case .Highlighttext:
            return .black

        // https://drafts.csswg.org/css-color-4/#valdef-system-color-selecteditem
        // Background of selected items, for example a selected checkbox.
        case .Selecteditem:
            return .lightGray

        // https://drafts.csswg.org/css-color-4/#valdef-system-color-selecteditemtext
        // Text of selected items.
        case .Selecteditemtext:
            return .black

        // https://drafts.csswg.org/css-color-4/#valdef-system-color-mark
        // Background of text that has been specially marked (such as by the HTML mark element).
        case .Mark:
            return .yellow

        // https://drafts.csswg.org/css-color-4/#valdef-system-color-marktext
        // Text that has been specially marked (such as by the HTML mark element).
        case .Marktext:
            return .black

        // https://drafts.csswg.org/css-color-4/#valdef-system-color-graytext
        // Disabled text. (Often, but not necessarily, gray.)
        case .Graytext:
            return .darkGray

        // https://drafts.csswg.org/css-color-4/#valdef-system-color-accentcolor
        // Background of accented user interface controls.
        case .Accentcolor:
            return .srgba(0, 122, 255)

        // https://drafts.csswg.org/css-color-4/#valdef-system-color-accentcolortext
        // Text of accented user interface controls.
        case .Accentcolortext:
            return .black

        // Non-standard addition.
        case .Activebuttontext:
            return .black

        // Non-standard addition.
        case .WebkitLink:
            if forVisitedLink {
                return defaultVisitedLinkColor(useDarkAppearance)
            }
            return defaultLinkColor(useDarkAppearance)

        // Deprecated system-colors:
        // https://drafts.csswg.org/css-color-4/#deprecated-system-colors

        // https://drafts.csswg.org/css-color-4/#activeborder
        // DEPRECATED: Active window border.
        case .Activeborder:
            return self.systemColor(.Buttonborder, options)

        // https://drafts.csswg.org/css-color-4/#activecaption
        // DEPRECATED: Active window caption.
        case .Activecaption:
            #if WTF_PLATFORM_COCOA
            if !WTF.linkedOnOrAfterSDKWithBehavior(WTF.SDKAlignedBehavior.DeprecatedSystemColorsUseCSSColor4Mappings) {
                return self.systemColor(.Canvastext, options)
            }
            #endif
            return self.systemColor(.Canvas, options)

        // https://drafts.csswg.org/css-color-4/#appworkspace
        // DEPRECATED: Background color of multiple document interface.
        case .Appworkspace:
            return self.systemColor(.Canvas, options)

        // https://drafts.csswg.org/css-color-4/#background
        // DEPRECATED: Desktop background.
        case .Background:
            return self.systemColor(.Canvas, options)

        // https://drafts.csswg.org/css-color-4/#buttonhighlight
        // DEPRECATED: The color of the border facing the light source for 3-D elements that
        // appear 3-D due to one layer of surrounding border.
        case .Buttonhighlight:
            return self.systemColor(.Buttonface, options)

        // https://drafts.csswg.org/css-color-4/#buttonshadow
        // DEPRECATED: The color of the border away from the light source for 3-D elements that
        // appear 3-D due to one layer of surrounding border.
        case .Buttonshadow:
            return self.systemColor(.Buttonface, options)

        // https://drafts.csswg.org/css-color-4/#captiontext
        // DEPRECATED: Text in caption, size box, and scrollbar arrow box.
        case .Captiontext:
            return self.systemColor(.Canvastext, options)

        // https://drafts.csswg.org/css-color-4/#inactiveborder
        // DEPRECATED: Inactive window border.
        case .Inactiveborder:
            return self.systemColor(.Buttonborder, options)

        // https://drafts.csswg.org/css-color-4/#inactivecaption
        // DEPRECATED: Inactive window caption.
        case .Inactivecaption:
            return self.systemColor(.Canvas, options)

        // https://drafts.csswg.org/css-color-4/#inactivecaptiontext
        // DEPRECATED: Color of text in an inactive caption.
        case .Inactivecaptiontext:
            return self.systemColor(.Graytext, options)

        // https://drafts.csswg.org/css-color-4/#infobackground
        // DEPRECATED: Background color for tooltip controls.
        case .Infobackground:
            return self.systemColor(.Canvas, options)

        // https://drafts.csswg.org/css-color-4/#infotext
        // DEPRECATED: Text color for tooltip controls.
        case .Infotext:
            return self.systemColor(.Canvastext, options)

        // https://drafts.csswg.org/css-color-4/#menu
        // DEPRECATED: Menu background.
        case .Menu:
            return self.systemColor(.Canvas, options)

        // https://drafts.csswg.org/css-color-4/#menutext
        // DEPRECATED: Text in menus.
        case .Menutext:
            return self.systemColor(.Canvastext, options)

        // https://drafts.csswg.org/css-color-4/#scrollbar
        // DEPRECATED: Scroll bar gray area.
        case .Scrollbar:
            return self.systemColor(.Canvas, options)

        // https://drafts.csswg.org/css-color-4/#threeddarkshadow
        // DEPRECATED: The color of the darker (generally outer) of the two borders away from
        // thelight source for 3-D elements that appear 3-D due to two concentric layers of
        // surrounding border.
        case .Threeddarkshadow:
            return self.systemColor(.Buttonborder, options)

        // https://drafts.csswg.org/css-color-4/#threedface
        // DEPRECATED: The face background color for 3-D elements that appear 3-D due to two
        // concentric layers of surrounding border
        case .Threedface:
            return self.systemColor(.Buttonface, options)

        // https://drafts.csswg.org/css-color-4/#threedhighlight
        // DEPRECATED: The color of the lighter (generally outer) of the two borders facing
        // the light source for 3-D elements that appear 3-D due to two concentric layers of
        // surrounding border.
        case .Threedhighlight:
            return self.systemColor(.Buttonborder, options)

        // https://drafts.csswg.org/css-color-4/#threedlightshadow
        // DEPRECATED: The color of the darker (generally inner) of the two borders facing
        // the light source for 3-D elements that appear 3-D due to two concentric layers of
        // surrounding border
        case .Threedlightshadow:
            return self.systemColor(.Buttonborder, options)

        // https://drafts.csswg.org/css-color-4/#threedshadow
        // DEPRECATED: The color of the lighter (generally inner) of the two borders away
        // from the light source for 3-D elements that appear 3-D due to two concentric layers
        // of surrounding border.
        case .Threedshadow:
            return self.systemColor(.Buttonborder, options)

        // https://drafts.csswg.org/css-color-4/#window
        // DEPRECATED: Window background.
        case .Window:
            return self.systemColor(.Canvas, options)

        // https://drafts.csswg.org/css-color-4/#windowframe
        // DEPRECATED: Window frame.
        case .Windowframe:
            return self.systemColor(.Buttonborder, options)

        // https://drafts.csswg.org/css-color-4/#windowtext
        // DEPRECATED: Text in windows.
        case .Windowtext:
            return self.systemColor(.Canvastext, options)

        default:
            return WebCore.Color()
        }
    }
}

private func defaultLinkColor(_ useDarkAppearance: Bool) -> WebCore.Color {
    (useDarkAppearance ? WebCore.Color.srgba(158, 158, 255) : WebCore.Color.srgba(0, 0, 238)).semanticColor()
}

private func defaultVisitedLinkColor(_ useDarkAppearance: Bool) -> WebCore.Color {
    (useDarkAppearance ? WebCore.Color.srgba(208, 173, 240) : WebCore.Color.srgba(85, 26, 139)).semanticColor()
}
