// Copyright (C) 2015-2017 Apple Inc. All rights reserved.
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

internal import WebCore_Private.Core.FloatPoint
internal import WebCore_Private.Core.FloatRect
internal import WebCore_Private.Core.FloatSize
internal import WebCore_Private.Core.FormControlsBoundaryTypesInlines
internal import WebCore_Private.Core.GeometryUtilities
internal import WebCore_Private.Core.GraphicsContextSwiftBridge
internal import WebCore_Private.Core.Path

#if ENABLE_APPLE_PAY
internal import WebCore_Private.Core.ApplePayLogoSystemImage
#endif

func cocoaInvertedNamedImage(_ name: WTF.String) -> WTF.String {
    #if ENABLE_APPLE_PAY
    if name.equalsASCII("apple-pay-logo-black", ignoringASCIICase: false) {
        return WTF.String("apple-pay-logo-white")
    }

    if name.equalsASCII("apple-pay-logo-white", ignoringASCIICase: false) {
        return WTF.String("apple-pay-logo-black")
    }
    #endif

    return name
}

func drawCocoaNamedImage(_ name: WTF.String, _ context: WebCore.LentGraphicsContext, _ size: WebCore.FloatSize) {
    if name.equalsASCII("wireless-playback", ignoringASCIICase: false) {
        context.save()
        defer {
            context.restore()
        }
        context.setFillColor(WebCore.GraphicsContextSwiftBridge.blackColor())

        let wirelessPlaybackSrcSize = WebCore.FloatSize(32, 24.016)
        let largestRect = WebCore.largestRectWithAspectRatioInsideRect(
            wirelessPlaybackSrcSize.aspectRatio(),
            WebCore.FloatRect(WebCore.FloatPoint(), size)
        )
        context.translate(largestRect.x(), largestRect.y())
        context.scale(largestRect.width() / wirelessPlaybackSrcSize.width())

        var outline = WebCore.Path()
        outline.moveTo(WebCore.FloatPoint(24.066, 18))
        outline.addLineTo(WebCore.FloatPoint(22.111, 16))
        outline.addLineTo(WebCore.FloatPoint(30, 16))
        outline.addLineTo(WebCore.FloatPoint(30, 2))
        outline.addLineTo(WebCore.FloatPoint(2, 2))
        outline.addLineTo(WebCore.FloatPoint(2, 16))
        outline.addLineTo(WebCore.FloatPoint(9.908, 16))
        outline.addLineTo(WebCore.FloatPoint(7.953, 18))
        outline.addLineTo(WebCore.FloatPoint(0, 18))
        outline.addLineTo(WebCore.FloatPoint(0, 0))
        outline.addLineTo(WebCore.FloatPoint(32, 0))
        outline.addLineTo(WebCore.FloatPoint(32, 18))
        outline.addLineTo(WebCore.FloatPoint(24.066, 18))
        outline.closeSubpath()
        outline.moveTo(WebCore.FloatPoint(26.917, 24.016))
        outline.addLineTo(WebCore.FloatPoint(5.04, 24.016))
        outline.addLineTo(WebCore.FloatPoint(15.978, 12.828))
        outline.addLineTo(WebCore.FloatPoint(26.917, 24.016))
        outline.closeSubpath()

        context.fillPath(outline)
        return
    }

    #if ENABLE_APPLE_PAY
    if name.equalsASCII("apple-pay-logo-black", ignoringASCIICase: false) {
        context.drawSystemImage(WebCore.ApplePayLogoSystemImage.create(.Black).get(), WebCore.FloatRect(WebCore.FloatPoint(), size))
        return
    }

    if name.equalsASCII("apple-pay-logo-white", ignoringASCIICase: false) {
        context.drawSystemImage(WebCore.ApplePayLogoSystemImage.create(.White).get(), WebCore.FloatRect(WebCore.FloatPoint(), size))
        return
    }
    #endif

    drawGenericNamedImage(name, context, size)
}
