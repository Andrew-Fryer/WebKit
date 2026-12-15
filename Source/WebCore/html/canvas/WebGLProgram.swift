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
public import WebCore_Private.Core.WebGLProgram
public import WebCore_Private.Core.WebGLShader

extension WebCore.WebGLProgram {
    /// Counts a link of the program and drops the state cached from the last one.
    @cxx
    @implementation
    public func increaseLinkCount() {
        m_linkCount &+= 1
        m_state = .init()
    }

    /// The attached fragment shader, or null.
    @cxx
    @implementation
    public func fragmentShader() -> WebCore.RefPtrWebGLShader {
        m_fragmentShader
    }

    /// The attached vertex shader, or null.
    @cxx
    @implementation
    public func vertexShader() -> WebCore.RefPtrWebGLShader {
        m_vertexShader
    }

    /// attachShader's body, which the C++ attachShader calls holding the object graph lock: attaches shader unless
    /// one of its type is attached already.
    @cxx
    @implementation
    public func attachShaderBody(_ held: WebCore.WebGLObjectGraphLockHeld, _ shader: WebCore.WebGLShader) -> Bool {
        checkObjectGraphLock(held)
        if shader.object() == 0 {
            return false
        }
        switch shader.getType() {
        case GLenum(GL_VERTEX_SHADER):
            if m_vertexShader.get() != nil {
                return false
            }
            shader.checkLinkableUnder(held)
            m_vertexShader = WebCore.RefPtrWebGLShader(shader)
            return true
        case GLenum(GL_FRAGMENT_SHADER):
            if m_fragmentShader.get() != nil {
                return false
            }
            shader.checkLinkableUnder(held)
            m_fragmentShader = WebCore.RefPtrWebGLShader(shader)
            return true
        default:
            return false
        }
    }

    /// detachShader's body, which the C++ detachShader calls holding the object graph lock: detaches shader if it is
    /// the one attached.
    @cxx
    @implementation
    public func detachShaderBody(_ held: WebCore.WebGLObjectGraphLockHeld, _ shader: WebCore.WebGLShader) -> Bool {
        checkObjectGraphLock(held)
        if shader.object() == 0 {
            return false
        }
        switch shader.getType() {
        case GLenum(GL_VERTEX_SHADER):
            guard let attached = m_vertexShader.get(), attached.isSameObject(shader) else {
                return false
            }
            m_vertexShader = WebCore.RefPtrWebGLShader()
            return true
        case GLenum(GL_FRAGMENT_SHADER):
            guard let attached = m_fragmentShader.get(), attached.isSameObject(shader) else {
                return false
            }
            m_fragmentShader = WebCore.RefPtrWebGLShader()
            return true
        default:
            return false
        }
    }

    /// deleteObjectImpl's body: deletes the program, then detaches its shaders.
    @cxx
    @implementation
    func deleteObjectImplBody(_ held: WebCore.WebGLObjectGraphLockHeld, _ context3d: WebCore.GraphicsContextGL, _ obj: PlatformGLObject) {
        checkObjectGraphLock(held)
        context3d.deleteProgram(obj)
        if let vertexShader = m_vertexShader.get() {
            vertexShader.onDetached(held, context3d)
            m_vertexShader = WebCore.RefPtrWebGLShader()
        }
        if let fragmentShader = m_fragmentShader.get() {
            fragmentShader.onDetached(held, context3d)
            m_fragmentShader = WebCore.RefPtrWebGLShader()
        }
    }
}

#endif
