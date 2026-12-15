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

#if ENABLE_WEBGL

public import WebCore_Private.Core.GraphicsContextGLImageExtractor
internal import CxxStdlib
internal import WebCore_Private.Core.AlphaPremultiplication

extension WebCore.GraphicsContextGLImageExtractor {
    /// Whether uploading an image in format reads the alpha of the image.
    @cxx
    @implementation
    static func formatUsesAlpha(_ format: UInt32) -> Bool {
        switch format {
        case GL.red, GL.redInteger, GL.rg, GL.rgInteger, GL.rgb, GL.rgbInteger, GL.luminance, GL.depthComponent,
            GL.depthStencil:
            return false
        default:
            // ALPHA, LUMINANCE_ALPHA, RGBA, RGBA_INTEGER and any unexpected value.
            return true
        }
    }

    /// The alpha op that converts contents of sourceAlphaPremultiplication to the premultiplication the upload needs.
    @cxx
    @implementation
    static func alphaOpForPremultiplication(
        _ sourceAlphaPremultiplication: WebCore.AlphaPremultiplication,
        _ premultiplyAlpha: Bool
    ) -> AlphaOp {
        if sourceAlphaPremultiplication == .Premultiplied {
            if !premultiplyAlpha {
                return alphaOpDoUnmultiply
            }
        } else if premultiplyAlpha {
            return alphaOpDoPremultiply
        }
        return alphaOpDoNothing
    }

    /// AlphaOp's values, spelled by their raw values because AlphaOp is an unscoped enum.
    private static var alphaOpDoNothing: AlphaOp { .init(rawValue: 0) }
    private static var alphaOpDoPremultiply: AlphaOp { .init(rawValue: 1) }
    private static var alphaOpDoUnmultiply: AlphaOp { .init(rawValue: 2) }
}

#endif
