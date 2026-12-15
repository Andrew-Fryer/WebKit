// Copyright (C) 2022 Apple Inc. All rights reserved.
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

internal import WebCore_Private.Core.ControlStyle

extension WebCore.ControlStyle.State {
    fileprivate var name: StaticString {
        switch self {
        case .Hovered: "hovered"
        case .Pressed: "pressed"
        case .Focused: "focused"
        case .Enabled: "enabled"
        case .Checked: "checked"
        case .Default: "default"
        case .WindowActive: "window-active"
        case .Indeterminate: "indeterminate"
        case .SpinUp: "spin-up"
        case .Presenting: "presenting"
        case .FormSemanticContext: "form-semantic-context"
        case .DarkAppearance: "dark-appearance"
        case .InlineFlippedWritingMode: "inline-flipped-writing-mode"
        case .LargeControls: "large-controls"
        case .ReadOnly: "read-only"
        case .ListButton: "list-button"
        case .ListButtonPressed: "list-button-pressed"
        case .VerticalWritingMode: "vertical-writing-mode"
        @unknown default: ""
        }
    }
}

// swift-format-ignore: AllPublicDeclarationsHaveDocumentation
@cxx
@implementation
public func controlStyleStateDescription(_ value: WebCore.ControlStyle.State) -> WTF.String {
    WTF.String(value.name.description)
}
