/*
 * Copyright (C) 2021-2025 Apple Inc. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS''
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
 * THE POSSIBILITY OF SUCH DAMAGE.
 */

#pragma once

#if ENABLE(GPU_PROCESS_WEBGPU_SWIFT)

#include "RemoteBindGroupProxy.h"
#include "RemoteBufferProxy.h"
#include "RemoteCommandEncoderProxy.h"
#include "RemoteRenderBundleProxy.h"
#include "RemoteRenderPassEncoderMessages.h"
#include "RemoteRenderPipelineProxy.h"
#include "WebGPUIdentifier.h"
#include "WebGPURenderPassDescriptor.h"
#include <WebCore/WebGPUCppAPI.h>
#include <wtf/TZoneMalloc.h>

namespace WebKit::WebGPU {

class SWIFT_PRIVATE_FILEID("WebKit/RemoteRenderPassEncoderProxy.swift") RemoteRenderPassEncoderProxy final : public ::WebGPU::RenderPassEncoder {
    WTF_MAKE_TZONE_ALLOCATED(RemoteRenderPassEncoderProxy);
public:
    static Ref<RemoteRenderPassEncoderProxy> create(RemoteCommandEncoderProxy& parent, WebGPURenderPassEncoderIdentifier identifier)
    {
        return adoptRef(*new RemoteRenderPassEncoderProxy(parent, identifier));
    }
    // FIXME: (rdar://191135319) An @cxx @implementation member retains a foreign reference parameter across its C++ calls.
    static RefPtr<::WebGPU::RenderPassEncoder> createRefPtr(RemoteCommandEncoderProxy& parent, WebGPURenderPassEncoderIdentifier identifier, const RenderPassDescriptor& descriptor) { Ref result = create(parent, identifier); Messages::RemoteRenderPassEncoder::sendSetLabel(result->streamClientConnection(), result->m_backing, descriptor.label); return result; }

    virtual ~RemoteRenderPassEncoderProxy();

    RemoteGPUProxy& root() const LIFETIME_BOUND { return m_root; }
    WebGPURenderPassEncoderIdentifier backing() const { return m_backing; }
    IPC::StreamClientConnection& streamClientConnection() const { return root().streamClientConnection(); }

    void setPipeline(const ::WebGPU::RenderPipeline&) final;
    void setIndexBuffer(::WebGPU::Buffer&, ::WebGPU::IndexFormat, uint64_t offset, std::optional<uint64_t>) final;
    void setVertexBuffer(uint32_t slot, ::WebGPU::Buffer*, uint64_t offset, std::optional<uint64_t>) final;
    void draw(uint32_t vertexCount, uint32_t instanceCount,
        uint32_t firstVertex, uint32_t firstInstance) final;
    void drawIndexed(uint32_t indexCount, uint32_t instanceCount,
        uint32_t firstIndex,
        int32_t baseVertex,
        uint32_t firstInstance) final;
    void drawIndirect(::WebGPU::Buffer& indirectBuffer, uint64_t indirectOffset) final;
    void drawIndexedIndirect(::WebGPU::Buffer& indirectBuffer, uint64_t indirectOffset) final;
    void setBindGroup(uint32_t, const ::WebGPU::BindGroup*, std::optional<Vector<uint32_t>> dynamicOffsets) final;
    void pushDebugGroup(String groupLabel) final;
    void popDebugGroup() final;
    void insertDebugMarker(String markerLabel) final;
    void setViewport(float x, float y,
        float width, float height,
        float minDepth, float maxDepth) final;
    void setScissorRect(uint32_t x, uint32_t y,
        uint32_t width, uint32_t height) final;
    void setBlendConstant(::WebGPU::Color) final;
    void setStencilReference(uint32_t) final;
    void beginOcclusionQuery(uint32_t queryIndex) final;
    void endOcclusionQuery() final;
    void executeBundles(Vector<Ref<::WebGPU::RenderBundle>>) final;
    void end() final;

    void makeInvalid(String&& error) final;
    void setLabel(String) final;
    bool isValid() const final;

private:
    RemoteRenderPassEncoderProxy(RemoteCommandEncoderProxy&, WebGPURenderPassEncoderIdentifier);

    RemoteRenderPassEncoderProxy(const RemoteRenderPassEncoderProxy&) = delete;
    RemoteRenderPassEncoderProxy(RemoteRenderPassEncoderProxy&&) = delete;
    RemoteRenderPassEncoderProxy& operator=(const RemoteRenderPassEncoderProxy&) = delete;
    RemoteRenderPassEncoderProxy& operator=(RemoteRenderPassEncoderProxy&&) = delete;

    template<typename T>
    [[nodiscard]] IPC::Error send(T&& message)
    {
        return protect(root().streamClientConnection())->send(std::forward<T>(message), backing());
    }

    // FIXME: (rdar://191135319) An @cxx @implementation member retains a foreign reference parameter across its C++ calls.
    ALWAYS_INLINE void sendSetPipeline(const ::WebGPU::RenderPipeline&);
    ALWAYS_INLINE void sendSetIndexBuffer(::WebGPU::Buffer&, ::WebGPU::IndexFormat, uint64_t offset, std::optional<uint64_t> size);
    ALWAYS_INLINE void sendSetVertexBuffer(uint32_t slot, ::WebGPU::Buffer&, uint64_t offset, std::optional<uint64_t> size);
    ALWAYS_INLINE void sendDrawIndirect(::WebGPU::Buffer& indirectBuffer, uint64_t indirectOffset);
    ALWAYS_INLINE void sendDrawIndexedIndirect(::WebGPU::Buffer& indirectBuffer, uint64_t indirectOffset);
    ALWAYS_INLINE void sendSetBindGroup(uint32_t index, const ::WebGPU::BindGroup*, const std::optional<Vector<uint32_t>>& dynamicOffsets);
    ALWAYS_INLINE void sendExecuteBundles(const Vector<Ref<::WebGPU::RenderBundle>>&);

    WebGPURenderPassEncoderIdentifier m_backing;
    const Ref<RemoteGPUProxy> m_root;
};

ALWAYS_INLINE void RemoteRenderPassEncoderProxy::sendSetPipeline(const ::WebGPU::RenderPipeline& renderPipeline)
{
    Messages::RemoteRenderPassEncoder::sendSetPipeline(protect(streamClientConnection()), m_backing, downcast<RemoteRenderPipelineProxy>(renderPipeline).backing());
}

ALWAYS_INLINE void RemoteRenderPassEncoderProxy::sendSetIndexBuffer(::WebGPU::Buffer& buffer, ::WebGPU::IndexFormat indexFormat, uint64_t offset, std::optional<uint64_t> size)
{
    Messages::RemoteRenderPassEncoder::sendSetIndexBuffer(protect(streamClientConnection()), m_backing, downcast<RemoteBufferProxy>(buffer).backing(), indexFormat, offset, size);
}

ALWAYS_INLINE void RemoteRenderPassEncoderProxy::sendSetVertexBuffer(uint32_t slot, ::WebGPU::Buffer& buffer, uint64_t offset, std::optional<uint64_t> size)
{
    Messages::RemoteRenderPassEncoder::sendSetVertexBuffer(protect(streamClientConnection()), m_backing, slot, downcast<RemoteBufferProxy>(buffer).backing(), offset, size);
}

ALWAYS_INLINE void RemoteRenderPassEncoderProxy::sendDrawIndirect(::WebGPU::Buffer& indirectBuffer, uint64_t indirectOffset)
{
    Messages::RemoteRenderPassEncoder::sendDrawIndirect(protect(streamClientConnection()), m_backing, downcast<RemoteBufferProxy>(indirectBuffer).backing(), indirectOffset);
}

ALWAYS_INLINE void RemoteRenderPassEncoderProxy::sendDrawIndexedIndirect(::WebGPU::Buffer& indirectBuffer, uint64_t indirectOffset)
{
    Messages::RemoteRenderPassEncoder::sendDrawIndexedIndirect(protect(streamClientConnection()), m_backing, downcast<RemoteBufferProxy>(indirectBuffer).backing(), indirectOffset);
}

ALWAYS_INLINE void RemoteRenderPassEncoderProxy::sendSetBindGroup(uint32_t index, const ::WebGPU::BindGroup* bindGroup, const std::optional<Vector<uint32_t>>& dynamicOffsets)
{
    Messages::RemoteRenderPassEncoder::sendSetBindGroup(protect(streamClientConnection()), m_backing, index, bindGroup ? std::optional { downcast<RemoteBindGroupProxy>(*bindGroup).backing() } : std::nullopt, dynamicOffsets);
}

ALWAYS_INLINE void RemoteRenderPassEncoderProxy::sendExecuteBundles(const Vector<Ref<::WebGPU::RenderBundle>>& renderBundles)
{
    Messages::RemoteRenderPassEncoder::sendExecuteBundles(protect(streamClientConnection()), m_backing, WTF::compactMap(renderBundles, [&](auto& renderBundle) -> std::optional<WebGPURenderBundleIdentifier> {
        return downcast<RemoteRenderBundleProxy>(renderBundle).backing();
    }));
}

} // namespace WebKit::WebGPU

SPECIALIZE_TYPE_TRAITS_BEGIN(WebKit::WebGPU::RemoteRenderPassEncoderProxy)
    // In the Web Process, every WebGPU::RenderPassEncoder is a RemoteRenderPassEncoderProxy.
    static bool isType(const ::WebGPU::RenderPassEncoder&) { return true; }
SPECIALIZE_TYPE_TRAITS_END()

#endif // ENABLE(GPU_PROCESS_WEBGPU_SWIFT)
