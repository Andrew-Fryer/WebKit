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

public import WebCore_Private.Core.WebGLBuffer
public import WebCore_Private.Core.WebGLProgram
public import WebCore_Private.Core.WebGLTransformFeedback

extension WebCore.WebGLTransformFeedback {
    /// Binds buffer, or none for null, at index, under the context's object graph lock.
    @cxx
    @implementation
    public func setBoundIndexedTransformFeedbackBuffer(
        _ held: WebCore.WebGLObjectGraphLockHeld,
        _ index: UInt32,
        _ buffer: WebCore.RefPtrWebGLBuffer
    ) {
        checkObjectGraphLock(held)
        if let b = buffer.get() {
            b.checkLinkableUnder(held)
        }
        assert(Int(index) < m_boundIndexedTransformFeedbackBuffers.size())
        m_boundIndexedTransformFeedbackBuffers[Int(index)].set(buffer)
    }

    /// Whether program is the active program, unchanged since it was set, so that the transform feedback can resume.
    @cxx
    @implementation
    public func validateProgramForResume(_ program: WebCore.RefPtrWebGLProgram) -> Bool {
        guard let program = program.get(), let current = m_program.get() else {
            return false
        }
        return current.isSameObject(program) && program.getLinkCount() == m_programLinkCount
    }

    /// Records program, and its link count, as the active program, under the context's object graph lock.
    @cxx
    @implementation
    public func setProgram(_ held: WebCore.WebGLObjectGraphLockHeld, _ program: WebCore.WebGLProgram) {
        checkObjectGraphLock(held)
        program.checkLinkableUnder(held)
        m_program = WebCore.RefPtrWebGLProgram(program)
        m_programLinkCount = program.getLinkCount()
    }

    /// unbindBuffer's body, which the C++ unbindBuffer calls holding the object graph lock: unbinds buffer from every
    /// index.
    @cxx
    @implementation
    public func unbindBufferBody(_ held: WebCore.WebGLObjectGraphLockHeld, _ buffer: WebCore.WebGLBuffer) {
        checkObjectGraphLock(held)
        for i in 0..<m_boundIndexedTransformFeedbackBuffers.size() {
            if let bound = m_boundIndexedTransformFeedbackBuffers[i].get(), bound.isSameObject(buffer) {
                m_boundIndexedTransformFeedbackBuffers[i].set(WebCore.RefPtrWebGLBuffer())
            }
        }
    }

    /// Whether a buffer is bound at each of the first numRequired indices.
    @cxx
    @implementation
    public func hasEnoughBuffers(_ numRequired: UInt32) -> Bool {
        if Int(numRequired) > m_boundIndexedTransformFeedbackBuffers.size() {
            return false
        }
        return (0..<Int(numRequired)).allSatisfy { m_boundIndexedTransformFeedbackBuffers[$0].get() != nil }
    }
}

#endif
