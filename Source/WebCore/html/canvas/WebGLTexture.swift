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

public import WebCore_Private.Core.WebGLTexture
internal import WebCore_Private.Core.GraphicsTypesGL

extension WebCore.WebGLTexture {
    /// Records target as the texture's target the first time the texture is bound.
    @cxx
    @implementation
    public func didBind(_ target: UInt32) {
        if object() == 0 {
            return
        }
        // Target is finalized the first time bindTexture() is called.
        if m_target != 0 {
            return
        }
        m_target = target
    }

    /// The number of mipmap levels of a full chain for a level 0 of width by height, or 0 for an empty one.
    @cxx
    @implementation
    public static func computeLevelCount(_ width: Int32, _ height: Int32) -> Int32 {
        // return 1 + log2Floor(std::max(width, height));
        let n = max(width, height)
        if n <= 0 {
            return 0
        }
        var log: Int32 = 0
        var value = n
        for ii in stride(from: 4, through: 0, by: -1) {
            let shift = Int32(1) << Int32(ii)
            let x = value >> shift
            if x != 0 {
                value = x
                log += shift
            }
        }
        assert(value == 1)
        return log + 1
    }
}

#endif
