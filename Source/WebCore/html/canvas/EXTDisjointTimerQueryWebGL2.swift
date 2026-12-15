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

public import WebCore_Private.Core.EXTDisjointTimerQueryWebGL2
internal import WebCoreANGLE
internal import WebCore_Private.Core.GraphicsContextGL
internal import WebCore_Private.Core.WebGLObject
internal import WebCore_Private.Core.WebGLQuery
internal import WebCore_Private.Core.WebGLRenderingContextBase

extension WebCore.EXTDisjointTimerQueryWebGL2 {
    /// Whether the context has the GL extensions this WebGL extension needs.
    @cxx
    @implementation
    public static func supported(_ context: WebCore.GraphicsContextGL) -> Bool {
        context.supportsExtension(.EXT_disjoint_timer_query)
    }

    /// queryCounterEXT up to its microtask, which its C++ caller queues when this returns true.
    @cxx
    @implementation
    func queryCounterEXTBody(_ query: WebCore.WebGLQuery, _ target: GCGLenum) -> Bool {
        guard let context = contextIfNotLost() else {
            return false
        }
        if !context.isValidQueryCounter(query as WebCore.WebGLObject, isUsable: query.isUsable(), queryTarget: query.target(), target) {
            return false
        }
        query.setTarget(target)
        context.liveGraphicsContextGL.queryCounterEXT(query.object(), target)
        return true
    }
}

#endif
