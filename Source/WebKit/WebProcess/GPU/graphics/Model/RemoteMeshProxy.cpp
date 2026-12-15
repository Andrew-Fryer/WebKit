/*
 * Copyright (C) 2025 Apple Inc. All rights reserved.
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

#include "config.h"
#include "RemoteMeshProxy.h"

#if ENABLE(GPU_PROCESS_WEBGPU_SWIFT)

#include "ModelConvertToBackingContext.h"
#include "RemoteMeshMessages.h"
#include <wtf/StdLibExtras.h>
#include <wtf/TZoneMallocInlines.h>

#if ENABLE(GPU_PROCESS_MODEL)
#include "Float3.h"
#include "Float4x4.h"
#include "ModelTypes.h"
#endif

namespace WebKit {

WTF_MAKE_TZONE_ALLOCATED_IMPL(RemoteMeshProxy);

#if ENABLE(GPU_PROCESS_MODEL)
#if ENABLE(SPATIAL_PORTAL)
static void transformBoundingBox(simd_float3 extents, simd_float3 center, const simd_float4x4& matrix, simd_float3& minimum, simd_float3& maximum)
{
    simd_float3 halfExtents = extents / 2;

    for (int corner = 0; corner < 8; ++corner) {
        simd_float3 offset = simd_make_float3(
            (corner & 1) ? halfExtents.x : -halfExtents.x,
            (corner & 2) ? halfExtents.y : -halfExtents.y,
            (corner & 4) ? halfExtents.z : -halfExtents.z
        );
        simd_float3 point = simd_make_float3(simd_mul(matrix, simd_make_float4(center + offset, 1.0f)));

        minimum = corner ? simd_min(minimum, point) : point;
        maximum = corner ? simd_max(maximum, point) : point;
    }
}
#endif
#endif

RemoteMeshProxy::RemoteMeshProxy(Ref<RemoteGPUProxy>&& root, ModelConvertToBackingContext& convertToBackingContext, WebModelIdentifier identifier)
    : m_backing(identifier)
    , m_convertToBackingContext(convertToBackingContext)
    , m_root(WTF::move(root))
{
}

RemoteMeshProxy::~RemoteMeshProxy()
{
#if ENABLE(GPU_PROCESS_MODEL)
    auto sendResult = send(Messages::RemoteMesh::Destruct());
    UNUSED_VARIABLE(sendResult);
#endif
}

void RemoteMeshProxy::render(uint32_t textureIndex, Function<void(bool)>&& completionHandler)
{
#if ENABLE(GPU_PROCESS_MODEL)
    auto sendResult = sendWithAsyncReply(Messages::RemoteMesh::Render(textureIndex), [completionHandler = WTF::move(completionHandler)](bool result) mutable {
        completionHandler(result);
    });
    UNUSED_PARAM(sendResult);
#endif
}

void RemoteMeshProxy::updateTexture(Vector<WebModel::UpdateTextureDescriptor>&& descriptor)
{
#if ENABLE(GPU_PROCESS_MODEL)
    auto sendResult = sendWithAsyncReply(Messages::RemoteMesh::UpdateTexture(WTF::move(descriptor)), [](auto) mutable {
    });
    UNUSED_VARIABLE(sendResult);
#else
    UNUSED_PARAM(descriptor);
#endif
}

void RemoteMeshProxy::updateMaterial(Vector<WebModel::UpdateMaterialDescriptor>&& descriptor)
{
#if ENABLE(GPU_PROCESS_MODEL)
    auto sendResult = sendWithAsyncReply(Messages::RemoteMesh::UpdateMaterial(WTF::move(descriptor)), [](auto) mutable {
    });
    UNUSED_VARIABLE(sendResult);
#else
    UNUSED_PARAM(descriptor);
#endif
}

#if PLATFORM(COCOA)
static std::pair<simd_float4, simd_float4> makeCenterAndExtents(simd_float4 minCorner, simd_float4 maxCorner)
{
    auto center = .5f * (minCorner + maxCorner);
    auto extents = maxCorner - minCorner;
    return std::make_pair(center, extents);
}

std::pair<simd_float4, simd_float4> RemoteMeshProxy::mergedCenterAndExtents() const
{
    ModelBounds merged;
    for (auto& bounds : m_modelBounds.values()) {
        merged.minCorner = simd_min(merged.minCorner, bounds.minCorner);
        merged.maxCorner = simd_max(merged.maxCorner, bounds.maxCorner);
    }

    if (merged.boundsAreEmpty())
        return { simd_make_float4(0.f), simd_make_float4(0.f) };

    return makeCenterAndExtents(merged.minCorner, merged.maxCorner);
}

#endif

void RemoteMeshProxy::setEnvironmentMap(WebModel::UpdateTextureDescriptor&& imageAsset)
{
#if ENABLE(GPU_PROCESS_MODEL)
    auto sendResult = send(Messages::RemoteMesh::SetEnvironmentMap(WTF::move(imageAsset)));
    UNUSED_PARAM(sendResult);
#endif
}


#if PLATFORM(COCOA)
void RemoteMeshProxy::sizeDidChange(unsigned width, unsigned height, CompletionHandler<void(Vector<MachSendRight>&&)>&& callback)
{
#if ENABLE(GPU_PROCESS_MODEL)
    auto sendResult = sendWithAsyncReply(Messages::RemoteMesh::UpdateRenderBuffers(width, height), WTF::move(callback));
    UNUSED_PARAM(sendResult);
#else
    UNUSED_PARAM(width);
    UNUSED_PARAM(height);
    callback({ });
#endif
}

#endif

void RemoteMeshProxy::processRemovals(Vector<WebModel::TypedResourceId>&& meshRemovals, Vector<WebModel::TypedResourceId>&& materialRemovals, Vector<WebModel::TypedResourceId>&& textureRemovals, CompletionHandler<void(bool)>&& completion)
{
#if ENABLE(GPU_PROCESS_MODEL)
    auto sendResult = sendWithAsyncReply(Messages::RemoteMesh::ProcessRemovals(WTF::move(meshRemovals), WTF::move(materialRemovals), WTF::move(textureRemovals)), [completion = WTF::move(completion)](bool success) mutable {
        completion(success);
    });
    UNUSED_VARIABLE(sendResult);
#else
    UNUSED_PARAM(meshRemovals);
    UNUSED_PARAM(materialRemovals);
    UNUSED_PARAM(textureRemovals);
    completion(false);
#endif
}


#if ENABLE(SPATIAL_PORTAL) && PLATFORM(COCOA)
void RemoteMeshProxy::setPortalChildQuads(Vector<PortalChildQuad>&& quads)
{
#if ENABLE(GPU_PROCESS_MODEL)
    m_portalChildQuads = WTF::move(quads);
    updatePortalChildQuads();
#else
    UNUSED_PARAM(quads);
#endif
}

#if ENABLE(GPU_PROCESS_MODEL)
void RemoteMeshProxy::sendPortalContentSourcesIfChanged(Vector<WebModel::PortalContentSource>&& sources)
{
    if (sources == m_sentPortalContentSources)
        return;

    m_sentPortalContentSources = sources;
    auto sendResult = sendWithAsyncReply(Messages::RemoteMesh::SetPortalContentSources(WTF::move(sources)), [](bool) { });
    UNUSED_VARIABLE(sendResult);
}
#endif

#endif

#if ENABLE(SPATIAL_PORTAL) && ENABLE(GPU_PROCESS_MODEL)
std::pair<simd_float4, simd_float4> RemoteMeshProxy::portalContentCenterAndExtents(const simd_float4x4& transformBeforeAuto) const
{
    ModelBounds merged;
    for (auto& bounds : m_modelBounds.values()) {
        if (bounds.boundsAreEmpty())
            continue;

        simd_float3 minimum;
        simd_float3 maximum;
        transformBoundingBox(simd_make_float3(bounds.maxCorner - bounds.minCorner), simd_make_float3(.5f * (bounds.minCorner + bounds.maxCorner)), transformBeforeAuto, minimum, maximum);
        merged.minCorner = simd_min(merged.minCorner, simd_make_float4(minimum, 1.f));
        merged.maxCorner = simd_max(merged.maxCorner, simd_make_float4(maximum, 1.f));
    }

    if (merged.boundsAreEmpty())
        return { simd_make_float4(0.f), simd_make_float4(0.f) };

    return makeCenterAndExtents(merged.minCorner, merged.maxCorner);
}
#endif


}

#endif // ENABLE(GPU_PROCESS_WEBGPU_SWIFT)
