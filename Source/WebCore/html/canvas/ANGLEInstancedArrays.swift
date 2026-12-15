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

public import WebCore_Private.Core.ANGLEInstancedArrays
internal import WebCore_Private.Core.GraphicsContextGL
internal import WebCore_Private.Core.WebGLRenderingContextBase

extension WebCore.ANGLEInstancedArrays {
    /// Whether the context has the GL extensions this WebGL extension needs.
    @cxx
    @implementation
    public static func supported(_ context: WebCore.GraphicsContextGL) -> Bool {
        context.supportsExtension(.ANGLE_instanced_arrays)
    }

    /// The context's drawArraysInstanced, unless the context is lost.
    @cxx
    @implementation
    public func drawArraysInstancedANGLE(_ mode: GCGLenum, _ first: GCGLint, _ count: GCGLsizei, _ primcount: GCGLsizei) {
        guard let context = contextIfNotLost() else {
            return
        }
        context.drawArraysInstanced(mode, first, count, primcount)
    }

    /// The context's drawElementsInstanced, unless the context is lost.
    @cxx
    @implementation
    public func drawElementsInstancedANGLE(
        _ mode: GCGLenum,
        _ count: GCGLsizei,
        _ type: GCGLenum,
        _ offset: CLongLong,
        _ primcount: GCGLsizei
    ) {
        guard let context = contextIfNotLost() else {
            return
        }
        context.drawElementsInstanced(mode, count, type, offset, primcount)
    }

    /// The context's vertexAttribDivisor, unless the context is lost.
    @cxx
    @implementation
    public func vertexAttribDivisorANGLE(_ index: GCGLuint, _ divisor: GCGLuint) {
        guard let context = contextIfNotLost() else {
            return
        }
        context.vertexAttribDivisor(index, divisor)
    }
}

#endif
