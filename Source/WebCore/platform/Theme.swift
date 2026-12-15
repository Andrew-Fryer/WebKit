// Copyright (C) 2008-2017 Apple Inc. All rights reserved.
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
internal import WebCore_Private.Core.FloatSize
internal import WebCore_Private.Core.FormControlsBoundaryTypesInlines
internal import WebCore_Private.Core.GraphicsContextSwiftBridge
internal import WebCore_Private.Core.Path
internal import WebCore_Private.Core.Theme

// swift-format-ignore: AllPublicDeclarationsHaveDocumentation
@cxx
@implementation
public func themeInvertedNamedImage(_ name: WTF.String) -> WTF.String {
    #if WTF_PLATFORM_COCOA
    cocoaInvertedNamedImage(name)
    #else
    name
    #endif
}

// swift-format-ignore: AllPublicDeclarationsHaveDocumentation
@cxx
@implementation
public func themeDrawNamedImage(_ name: WTF.String, _ context: WebCore.LentGraphicsContext, _ size: WebCore.FloatSize) {
    #if WTF_PLATFORM_COCOA
    drawCocoaNamedImage(name, context, size)
    #else
    drawGenericNamedImage(name, context, size)
    #endif
}

func drawGenericNamedImage(_ name: WTF.String, _ context: WebCore.LentGraphicsContext, _ size: WebCore.FloatSize) {
    // We only handle one icon at the moment.
    guard name.equalsASCII("wireless-playback", ignoringASCIICase: false) else {
        return
    }

    context.save()
    defer {
        context.restore()
    }
    context.setFillColor(WebCore.GraphicsContextSwiftBridge.blackColor())

    // Draw a generic Wireless Playback icon.

    context.scale(WebCore.FloatSize(size.width() / 100, size.height() / 100))
    context.translate(8, 1)

    var outline = WebCore.Path()
    outline.moveTo(WebCore.FloatPoint(59, 58.7))
    outline.addBezierCurveTo(WebCore.FloatPoint(58.1, 58.7), WebCore.FloatPoint(57.2, 58.4), WebCore.FloatPoint(56.4, 57.7))
    outline.addLineTo(WebCore.FloatPoint(42, 45.5))
    outline.addLineTo(WebCore.FloatPoint(27.6, 57.8))
    outline.addBezierCurveTo(WebCore.FloatPoint(25.9, 59.2), WebCore.FloatPoint(23.4, 59), WebCore.FloatPoint(22, 57.3))
    outline.addBezierCurveTo(WebCore.FloatPoint(20.6, 55.6), WebCore.FloatPoint(20.8, 53.1), WebCore.FloatPoint(22.5, 51.7))
    outline.addLineTo(WebCore.FloatPoint(39.5, 37.3))
    outline.addBezierCurveTo(WebCore.FloatPoint(41, 36), WebCore.FloatPoint(43.2, 36), WebCore.FloatPoint(44.7, 37.3))
    outline.addLineTo(WebCore.FloatPoint(61.7, 51.7))
    outline.addBezierCurveTo(WebCore.FloatPoint(63.4, 53.1), WebCore.FloatPoint(63.6, 55.7), WebCore.FloatPoint(62.2, 57.3))
    outline.addBezierCurveTo(WebCore.FloatPoint(61.3, 58.2), WebCore.FloatPoint(60.1, 58.7), WebCore.FloatPoint(59, 58.7))
    outline.addLineTo(WebCore.FloatPoint(59, 58.7))
    outline.closeSubpath()

    outline.moveTo(WebCore.FloatPoint(42, 98))
    outline.addBezierCurveTo(WebCore.FloatPoint(39.8, 98), WebCore.FloatPoint(38, 96.3), WebCore.FloatPoint(38, 94.2))
    outline.addLineTo(WebCore.FloatPoint(38, 43.6))
    outline.addBezierCurveTo(WebCore.FloatPoint(38, 41.5), WebCore.FloatPoint(39.8, 39.8), WebCore.FloatPoint(42, 39.8))
    outline.addBezierCurveTo(WebCore.FloatPoint(44.2, 39.8), WebCore.FloatPoint(46, 41.5), WebCore.FloatPoint(46, 43.6))
    outline.addLineTo(WebCore.FloatPoint(46, 94.2))
    outline.addBezierCurveTo(WebCore.FloatPoint(46, 96.3), WebCore.FloatPoint(44.2, 98), WebCore.FloatPoint(42, 98))
    outline.addLineTo(WebCore.FloatPoint(42, 98))
    outline.closeSubpath()

    outline.moveTo(WebCore.FloatPoint(83.6, 41.6))
    outline.addBezierCurveTo(WebCore.FloatPoint(83.6, 18.6), WebCore.FloatPoint(65, 0), WebCore.FloatPoint(42, 0))
    outline.addBezierCurveTo(WebCore.FloatPoint(19, 0), WebCore.FloatPoint(0.4, 18.6), WebCore.FloatPoint(0.4, 41.6))
    outline.addBezierCurveTo(WebCore.FloatPoint(0.4, 62.2), WebCore.FloatPoint(15, 79.2), WebCore.FloatPoint(35, 82.6))
    outline.addLineTo(WebCore.FloatPoint(35, 74.5))
    outline.addBezierCurveTo(WebCore.FloatPoint(20, 71.2), WebCore.FloatPoint(8.4, 57.7), WebCore.FloatPoint(8.4, 41.6))
    outline.addBezierCurveTo(WebCore.FloatPoint(8.4, 23.1), WebCore.FloatPoint(23.5, 8), WebCore.FloatPoint(42, 8))
    outline.addBezierCurveTo(WebCore.FloatPoint(60.5, 8), WebCore.FloatPoint(75.5, 23.1), WebCore.FloatPoint(75.5, 41.6))
    outline.addBezierCurveTo(WebCore.FloatPoint(75.6, 57.7), WebCore.FloatPoint(64, 71.2), WebCore.FloatPoint(49, 74.5))
    outline.addLineTo(WebCore.FloatPoint(49, 82.6))
    outline.addBezierCurveTo(WebCore.FloatPoint(69, 79.3), WebCore.FloatPoint(83.6, 62.2), WebCore.FloatPoint(83.6, 41.6))
    outline.addLineTo(WebCore.FloatPoint(83.6, 41.6))
    outline.closeSubpath()

    context.fillPath(outline)
}
