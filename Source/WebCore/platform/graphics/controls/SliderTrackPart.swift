// Copyright (C) 2023 Apple Inc. All rights reserved.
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
internal import WebCore_Private.Core.FloatPoint
internal import WebCore_Private.Core.FloatRect
internal import WebCore_Private.Core.FloatSize
internal import WebCore_Private.Core.FormControlsBoundaryTypesInlines
internal import WebCore_Private.Core.GraphicsContext
internal import WebCore_Private.Core.IntPoint
internal import WebCore_Private.Core.IntRect
internal import WebCore_Private.Core.SliderTrackPart

private let sliderTickSize = WebCore.FloatSize(1, 3)
private let sliderTickOffsetFromTrackCenter: Int32 = -9

// swift-format-ignore: AllPublicDeclarationsHaveDocumentation
@cxx
@implementation
public func sliderTrackPartDrawTicks(
    _ self: borrowing WebCore.SliderTrackPart,
    _ context: WebCore.LentGraphicsContext,
    _ rect: WebCore.FloatRect,
    _ style: WebCore.ControlStyle
) {
    let tickRatioCount = self.tickRatioCount()
    guard tickRatioCount != 0 else {
        return
    }

    let isHorizontal = self.type() == .SliderHorizontal

    var trackBounds = self.trackBounds()
    trackBounds.moveBy(WebCore.IntPoint(rect.location()))

    let thumbSize = self.thumbSize()
    var tickSize = isHorizontal ? sliderTickSize : sliderTickSize.transposedSize()
    tickSize.scale(style.zoomFactor)

    let tickLocation: WebCore.FloatPoint
    let tickRegionMargin: Float
    let tickRegionWidth: Float
    let offsetFromTrackCenter = Float(sliderTickOffsetFromTrackCenter) * style.zoomFactor

    if isHorizontal {
        tickLocation = WebCore.FloatPoint(0, rect.center().y() + offsetFromTrackCenter)
        tickRegionMargin = Float(Double(trackBounds.x()) + Double(Float(thumbSize.width()) - tickSize.width()) / 2.0)
        tickRegionWidth = Float(trackBounds.width() &- thumbSize.width())
    } else {
        tickLocation = WebCore.FloatPoint(rect.center().x() + offsetFromTrackCenter, 0)
        tickRegionMargin = Float(Double(trackBounds.y()) + Double(Float(thumbSize.height()) - tickSize.height()) / 2.0)
        tickRegionWidth = Float(trackBounds.height() &- thumbSize.height())
    }

    var tickRect = WebCore.FloatRect(tickLocation, tickSize)

    context.save()
    defer {
        context.restore()
    }
    context.setFillColor(style.textColor)

    let isVerticalWritingMode = style.states.contains(.VerticalWritingMode)
    let isInlineFlippedWritingMode = style.states.contains(.InlineFlippedWritingMode)
    let isInlineFlipped = (!isHorizontal && !isVerticalWritingMode) || isInlineFlippedWritingMode

    for index in 0..<tickRatioCount {
        let tickRatio = self.tickRatio(index)
        let value = isInlineFlipped ? 1.0 - tickRatio : tickRatio
        let tickPosition = (Double(tickRegionMargin) + Double(tickRegionWidth) * value).rounded()
        if isHorizontal {
            tickRect.setX(Float(tickPosition))
        } else {
            tickRect.setY(Float(tickPosition))
        }
        context.fillRect(tickRect)
    }
}
