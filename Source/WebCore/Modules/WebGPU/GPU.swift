// swift-format-ignore-file: AllPublicDeclarationsHaveDocumentation
// Copyright (C) 2021-2025 Apple Inc. All rights reserved.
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
// THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS''
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
// THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS
// BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
// THE POSSIBILITY OF SUCH DAMAGE.

public import WebCore_Private.Core.GPU
public import WebCore_Private.Core.GPUTextureFormat
public import WebCore_Private.Core.WebGPU

extension WebCore.GPU {
    @cxx
    @implementation
    public func getPreferredCanvasFormat() -> WebCore.GPUTextureFormat {
        .Bgra8unorm
    }

    @cxx
    @implementation
    public func backing() -> WebCore.RefWebGPUIntegration {
        // A backing whose GPU process has exited stays lost, so whatever is made from here on has to come
        // from a new one. There is no backoff: if the GPU process cannot come back, each new backing is
        // lost straight away, and each call that finds it lost makes another, with its own connection.
        // That is bounded by how often the page asks for something, which then fails as it would anyway.
        let isLost: Bool
        do {
            let b = m_backing
            isLost = b.get().isLost()
        }
        if isLost && Bool(fromCxx: m_createBacking) {
            let created = m_createBacking()
            if let backing = created.get() {
                m_backing = .init(backing)
            }
        }
        return m_backing
    }
}
