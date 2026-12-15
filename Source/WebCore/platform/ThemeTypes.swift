// Copyright (C) 2019-2023 Apple Inc. All rights reserved.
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

internal import WebCore_Private.Core.ThemeTypes

extension WebCore.ThemeFont {
    fileprivate var name: StaticString {
        switch self {
        case .CaptionFont: "caption-font"
        case .IconFont: "icon-font"
        case .MenuFont: "menu-font"
        case .MessageBoxFont: "messagebox-font"
        case .SmallCaptionFont: "small-caption-font"
        case .StatusBarFont: "statusbar-font"
        case .MiniControlFont: "minicontrol-font"
        case .SmallControlFont: "small-control-font"
        case .ControlFont: "control-font"
        @unknown default: ""
        }
    }
}

// swift-format-ignore: AllPublicDeclarationsHaveDocumentation
@cxx
@implementation
public func themeFontDescription(_ value: WebCore.ThemeFont) -> WTF.String {
    WTF.String(value.name.description)
}

extension WebCore.ThemeColor {
    fileprivate var name: StaticString {
        switch self {
        case .ActiveBorderColor: "active-border-color"
        case .ActiveCaptionColor: "active-caption-color"
        case .ActiveTextColor: "active-text-color"
        case .AppWorkspaceColor: "app-workspace-color"
        case .BackgroundColor: "background-color"
        case .ButtonFaceColor: "button-face-color"
        case .ButtonHighlightColor: "button-highlight-color"
        case .ButtonShadowColor: "button-shadow-color"
        case .ButtonTextColor: "button-text-color"
        case .CanvasColor: "canvas-color"
        case .CanvasTextColor: "canvas-text-color"
        case .CaptionTextColor: "caption-text-color"
        case .FieldColor: "field-color"
        case .FieldTextColor: "field-text-color"
        case .GrayTextColor: "gray-text-color"
        case .HighlightColor: "highlight-color"
        case .HighlightTextColor: "highlight-text-color"
        case .InactiveBorderColor: "inactive-border-color"
        case .InactiveCaptionColor: "inactive-caption-color"
        case .InactiveCaptionTextColor: "inactive-caption-text-color"
        case .InfoBackgroundColor: "info-background-color"
        case .InfoTextColor: "info-text-color"
        case .LinkTextColor: "link-text-color"
        case .MatchColor: "match-color"
        case .MenuTextColor: "menu-text-color"
        case .ScrollbarColor: "scrollbar-color"
        case .ThreeDDarkShadowColor: "threeD-dark-shadow-color"
        case .ThreeDFaceColor: "threeD-face-color"
        case .ThreeDHighlightColor: "threeD-highlight-color"
        case .ThreeDLightShadowColor: "threeD-light-shadow-color"
        case .ThreeDShadowColor: "threeD-shadow-color"
        case .VisitedTextColor: "visited-text-color"
        case .WindowColor: "window-color"
        case .WindowFrameColor: "window-frame-color"
        case .WindowTextColor: "window-text-color"
        case .FocusRingColor: "focus-ring-color"
        @unknown default: ""
        }
    }
}

// swift-format-ignore: AllPublicDeclarationsHaveDocumentation
@cxx
@implementation
public func themeColorDescription(_ value: WebCore.ThemeColor) -> WTF.String {
    WTF.String(value.name.description)
}
