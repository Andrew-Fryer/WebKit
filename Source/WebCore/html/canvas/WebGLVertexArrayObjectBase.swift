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

internal import WebCore_Private.Core.GraphicsContextGL
public import WebCore_Private.Core.WebGLVertexArrayObjectBase

extension WebCore.WebGLVertexArrayObjectBase {
    /// Enables or disables vertex attribute index, and drops the cached binding check when that can change it.
    @cxx
    @implementation
    public func setVertexAttribEnabled(_ index: Int32, _ flag: Bool) {
        let i = Int(index)
        if m_vertexAttribState[i].enabled == flag {
            return
        }
        m_vertexAttribState[i].enabled = flag
        if !m_vertexAttribState[i].validateBinding() {
            m_allEnabledAttribBuffersBoundCache = .init(false)
        } else {
            m_allEnabledAttribBuffersBoundCache = .init()
        }
    }

    /// Records the instancing divisor of vertex attribute index.
    @cxx
    @implementation
    public func setVertexAttribDivisor(_ index: UInt32, _ divisor: UInt32) {
        m_vertexAttribState[Int(index)].divisor = divisor
    }

    /// Whether every enabled vertex attribute has a buffer bound, cached until a binding changes.
    @cxx
    @implementation
    public func areAllEnabledAttribBuffersBound() -> Bool {
        if let cached = m_allEnabledAttribBuffersBoundCache.value {
            return cached
        }
        let result = (0..<Int(m_vertexAttribState.size())).allSatisfy { m_vertexAttribState[$0].validateBinding() }
        m_allEnabledAttribBuffersBoundCache = .init(result)
        return result
    }

    /// setElementArrayBuffer's body, which the C++ setElementArrayBuffer calls holding the object graph lock: binds
    /// buffer, or none for null, as the element array buffer.
    @cxx
    @implementation
    public func setElementArrayBufferBody(_ held: WebCore.WebGLObjectGraphLockHeld, _ buffer: WebCore.RefPtrWebGLBuffer) {
        checkObjectGraphLock(held)
        if let b = buffer.get() {
            b.checkLinkableUnder(held)
            b.onAttached()
        }
        if let bound = m_boundElementArrayBuffer.get() {
            bound.onDetached(held, graphicsContextGL())
        }
        m_boundElementArrayBuffer.set(buffer)
    }

    /// setVertexAttribState's body, which the C++ setVertexAttribState calls holding the object graph lock: binds
    /// buffer to vertex attribute index and records the attribute's layout.
    @cxx
    @implementation
    public func setVertexAttribStateBody(
        _ held: WebCore.WebGLObjectGraphLockHeld,
        _ index: UInt32,
        _ bytesPerElement: Int32,
        _ size: Int32,
        _ type: UInt32,
        _ normalized: UInt8,
        _ stride: Int32,
        _ offset: Int,
        _ isInteger: Bool,
        _ buffer: WebCore.RefPtrWebGLBuffer
    ) {
        checkObjectGraphLock(held)
        if let b = buffer.get() {
            b.checkLinkableUnder(held)
        }
        let i = Int(index)
        let bindingWasValid = m_vertexAttribState[i].validateBinding()
        if let b = buffer.get() {
            b.onAttached()
        }
        if let bound = m_vertexAttribState[i].bufferBinding.get() {
            bound.onDetached(held, graphicsContextGL())
        }
        m_vertexAttribState[i].bufferBinding.set(buffer)
        if !m_vertexAttribState[i].validateBinding() {
            m_allEnabledAttribBuffersBoundCache = .init(false)
        } else if !bindingWasValid {
            m_allEnabledAttribBuffersBoundCache = .init()
        }
        m_vertexAttribState[i].bytesPerElement = bytesPerElement
        m_vertexAttribState[i].size = size
        m_vertexAttribState[i].type = type
        m_vertexAttribState[i].normalized = normalized != 0
        m_vertexAttribState[i].stride = stride != 0 ? stride : bytesPerElement
        m_vertexAttribState[i].originalStride = stride
        m_vertexAttribState[i].offset = offset
        m_vertexAttribState[i].isInteger = isInteger
    }

    /// unbindBuffer's body, which the C++ unbindBuffer calls holding the object graph lock: unbinds buffer as the
    /// element array buffer and from every vertex attribute.
    @cxx
    @implementation
    public func unbindBufferBody(_ held: WebCore.WebGLObjectGraphLockHeld, _ buffer: WebCore.WebGLBuffer) {
        checkObjectGraphLock(held)
        let gl = graphicsContextGL()
        if let bound = m_boundElementArrayBuffer.get(), bound.isSameObject(buffer) {
            bound.onDetached(held, gl)
            m_boundElementArrayBuffer.set(WebCore.RefPtrWebGLBuffer())
        }
        for i in 0..<Int(m_vertexAttribState.size()) {
            if let bound = m_vertexAttribState[i].bufferBinding.get(), bound.isSameObject(buffer) {
                buffer.onDetached(held, gl)
                m_vertexAttribState[i].bufferBinding.set(WebCore.RefPtrWebGLBuffer())
                if !m_vertexAttribState[i].validateBinding() {
                    m_allEnabledAttribBuffersBoundCache = .init(false)
                }
            }
        }
    }

    /// The body of both subclasses' deleteObjectImpl: deletes a user vertex array, then detaches its buffers.
    @cxx
    @implementation
    func deleteObjectImplBody(
        _ held: WebCore.WebGLObjectGraphLockHeld,
        _ context3d: WebCore.GraphicsContextGL,
        _ object: PlatformGLObject
    ) {
        checkObjectGraphLock(held)
        // m_type is Default or User: only a user vertex array has a GL object of its own.
        if !isDefaultObject() {
            context3d.deleteVertexArray(object)
        }
        if let bound = m_boundElementArrayBuffer.get() {
            bound.onDetached(held, context3d)
        }
        for i in 0..<Int(m_vertexAttribState.size()) {
            if let bound = m_vertexAttribState[i].bufferBinding.get() {
                bound.onDetached(held, context3d)
            }
        }
    }
}

#endif
