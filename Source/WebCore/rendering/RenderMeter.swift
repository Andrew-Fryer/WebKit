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

internal import WebCore_Private.Core.FloatRect
internal import WebCore_Private.Core.FormControlsBoundaryTypesInlines
internal import WebCore_Private.Core.HTMLMeterElement
internal import WebCore_Private.Core.IntRect
internal import WebCore_Private.Core.LayoutRect
internal import WebCore_Private.Core.LayoutUnit
internal import WebCore_Private.Core.RenderBox
internal import WebCore_Private.Core.RenderElement
internal import WebCore_Private.Core.RenderMeter
internal import WebCore_Private.Core.RenderTheme

extension WebCore.RenderMeter {
    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    override func updateLogicalWidth() {
        super.updateLogicalWidth()

        let frameSize = theme().meterSizeForBounds(self, WebCore.FloatRect(WebCore.snappedIntRect(borderBoxRectInContainer())))
        setLogicalWidth(WebCore.LayoutUnit(Double(isHorizontalWritingMode() ? frameSize.width() : frameSize.height())))
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    override func computeLogicalHeight(
        _ logicalHeight: WebCore.LayoutUnit,
        _ logicalTop: WebCore.LayoutUnit
    ) -> WebCore.RenderBox.LogicalExtentComputedValues {
        var computedValues = super.computeLogicalHeight(logicalHeight, logicalTop)
        var frame = borderBoxRectInContainer()
        if isHorizontalWritingMode() {
            frame.setHeight(computedValues.extent)
        } else {
            frame.setWidth(computedValues.extent)
        }
        let frameSize = theme().meterSizeForBounds(self, WebCore.FloatRect(WebCore.snappedIntRect(frame)))
        computedValues.extent = WebCore.LayoutUnit(Double(isHorizontalWritingMode() ? frameSize.height() : frameSize.width()))
        return computedValues
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public override func updateFromElement() {
        repaint()
    }
}
