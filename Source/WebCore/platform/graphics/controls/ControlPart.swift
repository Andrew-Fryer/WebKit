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

internal import WebCore_Private.Core.ControlFactory
internal import WebCore_Private.Core.ControlPart
internal import WebCore_Private.Core.ControlStyle
internal import WebCore_Private.Core.FloatRect
internal import WebCore_Private.Core.FloatRoundedRect
internal import WebCore_Private.Core.FloatSize
internal import WebCore_Private.Core.FormControlsBoundaryTypesInlines
internal import WebCore_Private.Core.GraphicsContext
internal import WebCore_Private.Core.PlatformControl

extension WebCore.ControlPart {
    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func sizeForBounds(_ bounds: WebCore.FloatRect, _ style: WebCore.ControlStyle) -> WebCore.FloatSize {
        guard let platformControl = platformControl() else {
            return bounds.size()
        }

        platformControl.updateCellStates(bounds, style)
        return platformControl.sizeForBounds(bounds, style)
    }

    // swift-format-ignore: AllPublicDeclarationsHaveDocumentation
    @cxx
    @implementation
    public func rectForBounds(_ bounds: WebCore.FloatRect, _ style: WebCore.ControlStyle) -> WebCore.FloatRect {
        guard let platformControl = platformControl() else {
            return bounds
        }

        platformControl.updateCellStates(bounds, style)
        return platformControl.rectForBounds(bounds, style)
    }

    fileprivate func drawPlatformControl(
        _ context: WebCore.LentGraphicsContext,
        _ borderRect: WebCore.FloatRoundedRect,
        _ deviceScaleFactor: Float,
        _ style: WebCore.ControlStyle
    ) {
        guard let platformControl = platformControl() else {
            return
        }

        // It's important to get the clip from the context, because it may be significantly
        // smaller than the layer bounds (e.g. tiled layers)
        platformControl.setFocusRingClipRect(WebCore.FloatRect(context.clipBounds()))

        platformControl.updateCellStates(rectOf(borderRect), style)
        context.drawPlatformControl(platformControl, borderRect, deviceScaleFactor, style)

        platformControl.setFocusRingClipRect(WebCore.FloatRect())
    }
}

// swift-format-ignore: AllPublicDeclarationsHaveDocumentation
@cxx
@implementation
public func controlPartDraw(
    _ self: borrowing WebCore.ControlPart,
    _ context: WebCore.LentGraphicsContext,
    _ borderRect: WebCore.FloatRoundedRect,
    _ deviceScaleFactor: Float,
    _ style: WebCore.ControlStyle
) {
    self.drawPlatformControl(context, borderRect, deviceScaleFactor, style)
}

// The rect of a rounded rect the caller holds.
private func rectOf(_ roundedRect: borrowing WebCore.FloatRoundedRect) -> WebCore.FloatRect {
    // Safety: rect() returns a reference into the copy of roundedRect that Swift passes as its self, and that copy
    // lives until the reference is loaded here.
    #if compiler(>=6.2) && hasFeature(ImportUnsafeCxxMethodsAsAlwaysUnsafe)
    unsafe roundedRect.rect().pointee
    #else
    unsafe roundedRect.__rectUnsafe().pointee
    #endif
}
