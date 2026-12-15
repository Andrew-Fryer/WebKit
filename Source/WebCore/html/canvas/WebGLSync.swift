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
public import WebCore_Private.Core.WebGLSync

extension WebCore.WebGLSync {
    /// The value of sync parameter pname, from the status this object last read.
    @cxx
    @implementation
    public func getCachedResult(_ pname: UInt32) -> Int32 {
        switch pname {
        case GLenum(GL_OBJECT_TYPE):
            return GLint(GL_SYNC_FENCE)
        case GLenum(GL_SYNC_STATUS):
            return m_syncStatus
        case GLenum(GL_SYNC_CONDITION):
            return GLint(GL_SYNC_GPU_COMMANDS_COMPLETE)
        case GLenum(GL_SYNC_FLAGS):
            return 0
        default:
            assertionFailure()
            return 0
        }
    }

    /// Whether the status this object last read is SIGNALED.
    @cxx
    @implementation
    public func isSignaled() -> Bool {
        m_syncStatus == GLint(GL_SIGNALED)
    }
}

#endif
