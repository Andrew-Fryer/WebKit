// Copyright (C) 2022-2026 Apple Inc. All rights reserved.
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

// Copyright (C) 2023-2026 Apple Inc. All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
// 1.  Redistributions of source code must retain the above copyright
//     notice, this list of conditions and the following disclaimer.
// 2.  Redistributions in binary form must reproduce the above copyright
//     notice, this list of conditions and the following disclaimer in the
//     documentation and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS'' AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
// WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
// DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS BE LIABLE FOR ANY
// DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
// (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON
// ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
// SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

#if WTF_PLATFORM_MAC

internal import WebCore_Private.Core.ControlPart
internal import WebCore_Private.Core.ControlStyle
internal import WebCore_Private.Core.FormControlsBoundaryTypesInlines
internal import WebCore_Private.Core.MacControlPainter
internal import WebCore_Private.Core.MeterPart
internal import WebCore_Private.Core.PlatformControlMac
internal import WebCore_Private.Core.ProgressBarPart
internal import WebCore_Private.Core.SliderTrackPart
internal import WebCore_Private.Core.SwitchPart

// swift-format-ignore: AllPublicDeclarationsHaveDocumentation
@cxx
@implementation
public func platformControlMacState(_ owningPart: WebCore.ControlPart, _ style: WebCore.ControlStyle) -> WebCore.MacControlState {
    let states = style.states

    var state = WebCore.MacControlState()
    state.appearance = owningPart.type()
    state.isPressed = states.contains(.Pressed)
    state.isFocused = states.contains(.Focused)
    state.isEnabled = states.contains(.Enabled)
    state.isChecked = states.contains(.Checked)
    state.isWindowActive = states.contains(.WindowActive)
    state.isIndeterminate = states.contains(.Indeterminate)
    state.isSpinUp = states.contains(.SpinUp)
    state.isPresenting = states.contains(.Presenting)
    state.isInFormSemanticContext = states.contains(.FormSemanticContext)
    state.usesDarkAppearance = states.contains(.DarkAppearance)
    state.isInlineFlipped = states.contains(.InlineFlippedWritingMode)
    state.usesLargeControls = states.contains(.LargeControls)
    state.isReadOnly = states.contains(.ReadOnly)
    state.hasListButton = states.contains(.ListButton)
    state.isListButtonPressed = states.contains(.ListButtonPressed)
    state.isVertical = states.contains(.VerticalWritingMode)
    state.fontSize = style.fontSize
    state.zoomFactor = style.zoomFactor
    state.borderTop = style.borderWidth[.Top]
    state.borderRight = style.borderWidth[.Right]
    state.borderBottom = style.borderWidth[.Bottom]
    state.borderLeft = style.borderWidth[.Left]

    if let meter = WebCore.MeterPart.fromControlPart(owningPart) {
        state.meterValue = meter.value()
        state.meterMinimum = meter.minimum()
        state.meterMaximum = meter.maximum()
        state.meterGaugeRegion = meter.gaugeRegion().rawValue
    } else if let progressBar = WebCore.ProgressBarPart.fromControlPart(owningPart) {
        state.progressPosition = progressBar.position()
        state.progressAnimationStartTime = progressBar.animationStartTime().seconds()
    } else if let switchPart = WebCore.SwitchPart.fromControlPart(owningPart) {
        state.switchIsOn = switchPart.isOn()
        state.switchProgress = switchPart.progress()
    } else if let sliderTrack = WebCore.SliderTrackPart.fromControlPart(owningPart) {
        let thumbSize = sliderTrack.thumbSize()
        let trackBounds = sliderTrack.trackBounds()
        state.sliderThumbWidth = thumbSize.width()
        state.sliderThumbHeight = thumbSize.height()
        state.sliderTrackX = trackBounds.x()
        state.sliderTrackY = trackBounds.y()
        state.sliderTrackWidth = trackBounds.width()
        state.sliderTrackHeight = trackBounds.height()
    }
    return state
}

#endif
