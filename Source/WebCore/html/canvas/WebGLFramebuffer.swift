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

internal import WebCoreANGLE
internal import WebCore_Private.Core.GraphicsContextGL
public import WebCore_Private.Core.WebGLFramebuffer
public import WebCore_Private.Core.WebGLRenderingContextBase

extension WebCore.WebGLFramebuffer {
    /// The buffer that draw buffer drawBuffer draws into: the one drawBuffers set, or the GL default.
    @cxx
    @implementation
    public func getDrawBuffer(_ drawBuffer: UInt32) -> UInt32 {
        let index = Int32(bitPattern: drawBuffer &- GLenum(GL_DRAW_BUFFER0_EXT))
        assert(index >= 0)
        if index < Int32(m_drawBuffers.size()) {
            return m_drawBuffers[Int(index)]
        }
        if drawBuffer == GLenum(GL_DRAW_BUFFER0_EXT) {
            return GLenum(GL_COLOR_ATTACHMENT0)
        }
        return GLenum(GL_NONE)
    }

    /// Whether this framebuffer is the one the context binds to target.
    @cxx
    @implementation
    public func isBound(_ target: UInt32) -> Bool {
        guard let context = context() else {
            preconditionFailure("isBound on a framebuffer without a context")
        }
        guard let bound = context.getFramebufferBinding(target) else {
            return false
        }
        return bound.isSameObject(self)
    }

    /// Sets the read buffer of this framebuffer, NONE or COLOR_ATTACHMENTi, and records it when GL accepts it.
    @cxx
    @implementation
    public func readBuffer(_ src: UInt32) {
        guard let context = context() else {
            preconditionFailure("readBuffer on a framebuffer without a context")
        }
        // readBuffer() is WebGL 2 only.
        assert(isContextWebGL2())
        // Track the value only when GL will accept it, so that the tracked value cannot diverge from
        // the GL state. ANGLE synthesizes the error for the values it rejects.
        if src == GLenum(GL_NONE)
            || (src >= GLenum(GL_COLOR_ATTACHMENT0)
                && src < GLenum(GL_COLOR_ATTACHMENT0) &+ UInt32(bitPattern: context.maxColorAttachments()))
        {
            m_readBuffer = src
        }
        context.liveGraphicsContextGL.readBuffer(src)
    }

    /// Passes m_drawBuffers to the context, as drawBuffers or drawBuffersEXT.
    @cxx
    @implementation
    func drawBuffersBody() {
        // ANGLE handles filtering of draw buffers for unattached color attachments internally,
        // so we pass the user-specified buffers directly.
        guard let context = context() else {
            preconditionFailure("drawBuffers on a framebuffer without a context")
        }
        let buffers: Span<GCGLenum> = m_drawBuffers.span()
        if isContextWebGL2() {
            context.liveGraphicsContextGL.drawBuffers(buffers)
        } else if context.hasWebGLDrawBuffers() {
            context.liveGraphicsContextGL.drawBuffersEXT(buffers)
        }
    }
}

#endif
