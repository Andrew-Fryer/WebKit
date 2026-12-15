// Copyright (C) 2019-2022 Apple Inc. All rights reserved.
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

internal import WebCore_Private.Core.StyleAppearance

extension WebCore.StyleAppearance {
    fileprivate var name: StaticString {
        switch self {
        case .None: "none"
        case .Auto: "auto"
        case .Base: "base"
        case .BaseSelect: "base-select"
        case .Checkbox: "checkbox"
        case .Radio: "radio"
        case .PushButton: "push-button"
        case .SquareButton: "square-button"
        case .Button: "button"
        case .DefaultButton: "default-button"
        case .Listbox: "listbox"
        case .Menulist: "menulist"
        case .MenulistButton: "menulist-button"
        case .Meter: "meter"
        case .ProgressBar: "progress-bar"
        case .SliderHorizontal: "slider-horizontal"
        case .SliderVertical: "slider-vertical"
        case .SearchField: "searchfield"
        #if ENABLE_APPLE_PAY
        case .ApplePayButton: "apple-pay-button"
        #endif
        #if ENABLE_ATTACHMENT_ELEMENT
        case .Attachment: "attachment"
        case .BorderlessAttachment: "borderless-attachment"
        #endif
        case .TextArea: "textarea"
        case .TextField: "textfield"
        case .ColorWell: "color-well"
        case .ColorWellSwatch: "color-well-swatch"
        case .ColorWellSwatchOverlay: "color-well-swatch-overlay"
        case .ColorWellSwatchWrapper: "color-well-swatch-wrapper"
        #if ENABLE_SERVICE_CONTROLS
        case .ImageControlsButton: "image-controls-button"
        #endif
        case .InnerSpinButton: "inner-spin-button"
        case .ListButton: "list-button"
        case .SearchFieldDecoration: "searchfield-decoration"
        case .SearchFieldResultsDecoration: "searchfield-results-decoration"
        case .SearchFieldResultsButton: "searchfield-results-button"
        case .SearchFieldCancelButton: "searchfield-cancel-button"
        case .SliderThumbHorizontal: "sliderthumb-horizontal"
        case .SliderThumbVertical: "sliderthumb-vertical"
        case .Switch: "switch"
        @unknown default: ""
        }
    }
}

// swift-format-ignore: AllPublicDeclarationsHaveDocumentation
@cxx
@implementation
public func styleAppearanceDescription(_ value: WebCore.StyleAppearance) -> WTF.String {
    WTF.String(value.name.description)
}
