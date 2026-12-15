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
public import WebCore_Private.Core.WebGLObject
public import WebCore_Private.Core.WebGLRenderingContextBase

extension WebCore.WebGLObject {
    /// onDetached's body, which the C++ onDetached calls holding the object graph lock: deletes the object once it is
    /// deleted and no longer attached.
    @cxx
    @implementation
    public func onDetachedBody(_ held: WebCore.WebGLObjectGraphLockHeld, _ context3d: WebCore.GraphicsContextGL?) {
        checkObjectGraphLock(held)
        // FIXME: handle attachment with WebGLAttachmentPoint RAII object and remove the ifs.
        assert(m_attachmentCount != 0)
        if m_attachmentCount != 0 {
            m_attachmentCount &-= 1
        }
        if m_deleted {
            deleteObjectBody(held, context3d)
        }
    }

    /// runDestructor's body, which the C++ runDestructor calls holding the object graph lock: deletes the object.
    ///
    /// When runDestructor finds the lock held already, as in a chain of destructions GC starts, held shows only that
    /// some thread holds the lock, not that this one does.
    @cxx
    @implementation
    public func runDestructorBody(_ held: WebCore.WebGLObjectGraphLockHeld) {
        checkObjectGraphLock(held)
        deleteObjectBody(held, nil)
    }
}

#endif
