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

public import WebCore_Private.Core.WebGLDebugShaders
internal import WebCoreANGLE
internal import WebCore_Private.Core.GraphicsContextGL
internal import WebCore_Private.Core.WebGLObject
internal import WebCore_Private.Core.WebGLRenderingContextBase
internal import WebCore_Private.Core.WebGLShader
internal import wtf

extension WebCore.WebGLDebugShaders {
    /// Whether the context has the GL extensions this WebGL extension needs.
    @cxx
    @implementation
    public static func supported(_ context: WebCore.GraphicsContextGL) -> Bool {
        context.supportsExtension(.ANGLE_translated_shader_source)
    }

    /// The source ANGLE translated shader to, or the null string if the context is lost.
    @cxx
    @implementation
    public func getTranslatedShaderSource(_ shader: WebCore.WebGLShader) -> WTF.String {
        guard let context = contextIfNotLost() else {
            return WTF.String()
        }
        if !context.isValidObject(
            ASCIILiteral("getTranslatedShaderSource"),
            shader as WebCore.WebGLObject,
            isUsable: shader.isUsable(),
            deletedObjectError: GLenum(GL_INVALID_VALUE)
        ) {
            return WTF.String(swiftString: "")
        }
        let source = context.liveGraphicsContextGL.getTranslatedShaderSourceANGLE(shader.object())
        // String::fromUTF8 takes a std::span, which Swift cannot build safely: decode the bytes here instead, and give the
        // null string for bytes that are not UTF-8, as fromUTF8 does.
        let bytes: Span<UInt8> = source.span()
        guard let characters = try? UTF8Span(validating: bytes) else {
            return WTF.String()
        }
        return WTF.String(swiftString: Swift.String(copying: characters))
    }
}

#endif
