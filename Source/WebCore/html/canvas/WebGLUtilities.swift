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

public import WebCore_Private.Core.WebGLUtilities
internal import WebCoreANGLE
internal import WebCore_Private.Core.GraphicsContextGL
internal import WebCore_Private.Core.WebGLObject
internal import WebCore_Private.Core.WebGLRenderingContextBase

extension WebCore.WebGLRenderingContextBase {
    /// The graphics context of a context that is not lost, which always has one.
    var liveGraphicsContextGL: WebCore.GraphicsContextGL {
        guard let graphicsContext = graphicsContextGL() else {
            preconditionFailure("A context that is not lost has a graphics context")
        }
        return graphicsContext
    }

    /// queryCounterEXT's checks, for a query of either timer query extension, after an error if one fails: the query
    /// belongs to this context and is not deleted, the target is TIMESTAMP_EXT, and the query has no other target.
    func isValidQueryCounter(_ query: WebCore.WebGLObject, isUsable: Bool, queryTarget: GCGLenum, _ target: GCGLenum) -> Bool {
        let functionName = ASCIILiteral("queryCounterEXT")
        if !isValidObject(functionName, query, isUsable: isUsable) {
            return false
        }
        if target != GLenum(GL_TIMESTAMP_EXT) {
            reportGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("invalid target"))
            return false
        }
        if queryTarget != 0 && queryTarget != target {
            reportGLError(GLenum(GL_INVALID_OPERATION), functionName, ASCIILiteral("query type does not match target"))
            return false
        }
        return true
    }

    /// Whether a multi-draw call's drawcount is not negative, after an error if it is.
    func isValidMultiDrawCount(_ functionName: ASCIILiteral, _ drawcount: GCGLsizei) -> Bool {
        if drawcount < 0 {
            reportGLError(GLenum(GL_INVALID_VALUE), functionName, ASCIILiteral("negative drawcount"))
            return false
        }
        return true
    }

    /// Whether a multi-draw call's drawcount elements from offset fit in an array of size elements, after an error if not.
    ///
    /// The comparisons are unsigned, with drawcount converted by its bit pattern, so a negative drawcount is out of
    /// bounds.
    func isValidMultiDrawOffset(
        _ functionName: ASCIILiteral,
        _ outOfBoundsDescription: ASCIILiteral,
        _ size: Int,
        _ offset: GCGLuint,
        _ drawcount: GCGLsizei
    ) -> Bool {
        let count = UInt(bitPattern: Int(drawcount))
        let bound = UInt(bitPattern: size)
        if count > bound {
            reportGLError(GLenum(GL_INVALID_OPERATION), functionName, ASCIILiteral("drawcount out of bounds"))
            return false
        }
        if UInt(offset) > bound - count {
            reportGLError(GLenum(GL_INVALID_OPERATION), functionName, outOfBoundsDescription)
            return false
        }
        return true
    }
}

#endif
