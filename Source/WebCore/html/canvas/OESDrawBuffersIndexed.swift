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

public import WebCore_Private.Core.OESDrawBuffersIndexed
internal import WebCore_Private.Core.GraphicsContextGL
internal import WebCore_Private.Core.WebGLRenderingContextBase

extension WebCore.OESDrawBuffersIndexed {
    /// Whether the context has the GL extensions this WebGL extension needs.
    @cxx
    @implementation
    public static func supported(_ context: WebCore.GraphicsContextGL) -> Bool {
        context.supportsExtension(.OES_draw_buffers_indexed)
    }

    /// Sets the color write mask of draw buffer buf, unless the context is lost.
    @cxx
    @implementation
    public func colorMaskiOES(
        _ buf: GCGLuint,
        _ red: GCGLboolean,
        _ green: GCGLboolean,
        _ blue: GCGLboolean,
        _ alpha: GCGLboolean
    ) {
        guard let context = contextIfNotLost() else {
            return
        }
        // Used in WebGLRenderingContextBase::clearIfComposited
        if buf == 0 {
            context.recordDrawBuffer0ColorMask(red, green, blue, alpha)
        }
        context.liveGraphicsContextGL.colorMaskiOES(buf, red, green, blue, alpha)
    }

    /// Enables capability target for draw buffer index, unless the context is lost.
    @cxx
    @implementation
    public func enableiOES(_ target: GCGLenum, _ index: GCGLuint) {
        guard let context = contextIfNotLost() else {
            return
        }
        context.liveGraphicsContextGL.enableiOES(target, index)
    }

    /// Disables capability target for draw buffer index, unless the context is lost.
    @cxx
    @implementation
    public func disableiOES(_ target: GCGLenum, _ index: GCGLuint) {
        guard let context = contextIfNotLost() else {
            return
        }
        context.liveGraphicsContextGL.disableiOES(target, index)
    }

    /// Sets the blend equation of draw buffer buf, unless the context is lost.
    @cxx
    @implementation
    public func blendEquationiOES(_ buf: GCGLuint, _ mode: GCGLenum) {
        guard let context = contextIfNotLost() else {
            return
        }
        context.liveGraphicsContextGL.blendEquationiOES(buf, mode)
    }

    /// Sets the RGB and alpha blend equations of draw buffer buf, unless the context is lost.
    @cxx
    @implementation
    public func blendEquationSeparateiOES(_ buf: GCGLuint, _ modeRGB: GCGLenum, _ modeAlpha: GCGLenum) {
        guard let context = contextIfNotLost() else {
            return
        }
        context.liveGraphicsContextGL.blendEquationSeparateiOES(buf, modeRGB, modeAlpha)
    }

    /// Sets the blend factors of draw buffer buf, unless the context is lost.
    @cxx
    @implementation
    public func blendFunciOES(_ buf: GCGLuint, _ src: GCGLenum, _ dst: GCGLenum) {
        guard let context = contextIfNotLost() else {
            return
        }
        context.liveGraphicsContextGL.blendFunciOES(buf, src, dst)
    }

    /// Sets the RGB and alpha blend factors of draw buffer buf, unless the context is lost.
    @cxx
    @implementation
    public func blendFuncSeparateiOES(
        _ buf: GCGLuint,
        _ srcRGB: GCGLenum,
        _ dstRGB: GCGLenum,
        _ srcAlpha: GCGLenum,
        _ dstAlpha: GCGLenum
    ) {
        guard let context = contextIfNotLost() else {
            return
        }
        context.liveGraphicsContextGL.blendFuncSeparateiOES(buf, srcRGB, dstRGB, srcAlpha, dstAlpha)
    }
}

#endif
