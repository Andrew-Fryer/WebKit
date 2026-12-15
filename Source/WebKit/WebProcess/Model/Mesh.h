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

#pragma once

#include <WebCore/NodeIdentifier.h>
#include <wtf/CompletionHandler.h>
#include <wtf/Ref.h>
#include <wtf/RefCounted.h>
#include <wtf/RefCountedAndCanMakeWeakPtr.h>
#include <wtf/WeakPtr.h>
#include <wtf/text/WTFString.h>

#if ENABLE(SPATIAL_PORTAL)
#include "Float4x4.h"
#include <WebCore/PortalTransform.h>
#endif

#if PLATFORM(COCOA)
#include <WebCore/RenderingResourceIdentifier.h>
#include <simd/simd.h>
#include <wtf/MachSendRight.h>
#endif

#if ENABLE(SPATIAL_PORTAL) && PLATFORM(COCOA)
#include "ImageBufferSetIdentifier.h"
#include <IOSurface/IOSurfaceRef.h>
#include <WebCore/FloatRect.h>
#include <WebCore/FloatSize.h>
#include <WebCore/TransformationMatrix.h>
#endif

namespace WebModel {
struct ResizeMeshDescriptor;
}

namespace WebCore {
class NativeImage;
class TransformationMatrix;
struct UsedPortalTransform;
enum class StageModeOperation : bool;
}

namespace WebModel {
struct Float3;
struct Float4x4;
struct ImageAsset;
struct MeshDescriptor;
struct TextureDescriptor;
struct TypedResourceId;
struct UpdateMaterialDescriptor;
struct UpdateMeshDescriptor;
struct UpdateTextureDescriptor;
}

namespace WebKit {

#if ENABLE(SPATIAL_PORTAL) && PLATFORM(COCOA)
struct PortalChildQuad {
    WebCore::NodeIdentifier nodeID;
    WebCore::NodeIdentifier rootNodeID;
    ImageBufferSetIdentifier bufferSet;
    bool isOpaque { false };
    WebCore::FloatRect quadRectInChildSpace;
    WebCore::FloatPoint childOriginInPortal;
    WebCore::TransformationMatrix transform;

    bool operator==(const PortalChildQuad&) const = default;
};
#endif

class Mesh : public RefCountedAndCanMakeWeakPtr<Mesh> {
public:
    virtual ~Mesh() = default;

    String label() const { return m_label; }

    void setLabel(String&& label)
    {
        m_label = WTF::move(label);
        setLabelInternal(m_label);
    }

    virtual void updateModel(WebCore::NodeIdentifier, Vector<WebModel::UpdateMeshDescriptor>) = 0;
    virtual void updateTexture(Vector<WebModel::UpdateTextureDescriptor>&&) = 0;
    virtual void updateMaterial(Vector<WebModel::UpdateMaterialDescriptor>&&) = 0;
    virtual bool isRemoteMeshProxy() const { return false; }
    virtual void setEntityTransform(WebModel::Float4x4) = 0;
    virtual void setScale(float) { }
    virtual void setFOV(float) { }
    virtual void setViewportSize(float, float) { }
    virtual void setStageMode(WebCore::StageModeOperation) { }
    virtual void setRotation(float, float = 0.f, float = 0.f) { }
#if ENABLE(SPATIAL_PORTAL)
    virtual void setPortalTransform(WebCore::UsedPortalTransform) { }
    virtual void setPortalChildTransform(WebCore::NodeIdentifier, WebModel::Float4x4) { }
#if PLATFORM(COCOA)
    virtual void setPortalChildQuads(Vector<PortalChildQuad>&&) { }
    virtual bool updatePortalContentTexture(const WebModel::TypedResourceId&, IOSurfaceRef, bool, uint64_t) { return false; }
    virtual void removePortalContentTexture(uint64_t) { }
    virtual void clearPortalContentTextures() { }
#endif
#endif
    virtual void play(bool) = 0;
    virtual void setEnvironmentMap(WebModel::UpdateTextureDescriptor&&) = 0;
#if ENABLE(SPATIAL_PORTAL)
    virtual void setDefaultEnvironmentMap() = 0;
    virtual void removeEnvironmentMap() = 0;
#endif
    virtual void updateContentsHeadroom(float) = 0;

    virtual void render(uint32_t textureIndex, Function<void(bool)>&&) = 0;
    virtual void processRemovals(Vector<WebModel::TypedResourceId>&& meshRemovals, Vector<WebModel::TypedResourceId>&& materialRemovals, Vector<WebModel::TypedResourceId>&& textureRemovals, CompletionHandler<void(bool)>&&) = 0;
#if PLATFORM(COCOA)
    virtual std::optional<WebModel::Float4x4> entityTransform() const = 0;
#if ENABLE(SPATIAL_PORTAL)
    virtual std::optional<WebModel::Float4x4> resolvedPortalTransform() const = 0;
#endif
    virtual Vector<MachSendRight> ioSurfaceHandles() { return { }; }
    virtual void paintCurrentFrameToImageBuffer(WebCore::RenderingResourceIdentifier, uint32_t) { }
    virtual RefPtr<WebCore::NativeImage> getCurrentFrameAsNativeImage(uint32_t) { return nullptr; }
    virtual void updateRenderBuffers(WebModel::ResizeMeshDescriptor&&) { }
    virtual void sizeDidChange(unsigned, unsigned, CompletionHandler<void(Vector<MachSendRight>&&)>&& callback) { callback({ }); }
    virtual std::optional<std::pair<simd_float4, simd_float4>> centerAndExtents(WebCore::NodeIdentifier) const { return std::nullopt; }
    virtual void removeModel(WebCore::NodeIdentifier) { }
#endif

protected:
    Mesh() = default;

private:
    Mesh(const Mesh&) = delete;
    Mesh(Mesh&&) = delete;
    Mesh& operator=(const Mesh&) = delete;
    Mesh& operator=(Mesh&&) = delete;

    virtual void setLabelInternal(String) = 0;

    String m_label;
};

// The default diffuse and specular textures: cube maps of R16float with their mipmap chains, which the GPU process checks
// the web process's textures against.
inline constexpr size_t defaultDiffuseTextureSize = 64;
inline constexpr size_t defaultDiffuseTextureMipmapLevelCount = 1;
inline constexpr size_t defaultSpecularTextureSize = 256;
inline constexpr size_t defaultSpecularTextureMipmapLevelCount = 9;
inline constexpr size_t defaultTextureCubeFaceCount = 6;

constexpr size_t cubeTextureByteCount(size_t size, size_t mipmapLevelCount)
{
    constexpr size_t bytesPerTexel = 2;
    size_t texelCount = 0;
    for (size_t level = 0; level < mipmapLevelCount; ++level)
        texelCount += (size >> level) * (size >> level);
    return texelCount * defaultTextureCubeFaceCount * bytesPerTexel;
}

inline constexpr size_t defaultDiffuseTextureByteCount = cubeTextureByteCount(defaultDiffuseTextureSize, defaultDiffuseTextureMipmapLevelCount);
inline constexpr size_t defaultSpecularTextureByteCount = cubeTextureByteCount(defaultSpecularTextureSize, defaultSpecularTextureMipmapLevelCount);
static_assert(defaultDiffuseTextureByteCount == 49152);
static_assert(defaultSpecularTextureByteCount == 1048572);

#define WEBMODEL_WEB_MODEL_PLAYER_DECLARE_DIFFUSE_AND_SPECULAR_TEXTURES \
WebModel::ImageAsset diffuseTexture { \
    .dataHandle = loadData(adoptCF(static_cast<CFStringRef>(@"modelDefaultDiffuseData"))), \
    .width = defaultDiffuseTextureSize, \
    .height = defaultDiffuseTextureSize, \
    .depth = 1, \
    .textureType = ::WebGPU::TextureViewDimension::Cube, \
    .pixelFormat = ::WebGPU::TextureFormat::R16float, \
    .mipmapLevelCount = defaultDiffuseTextureMipmapLevelCount, \
    .arrayLength = defaultTextureCubeFaceCount, \
    .textureUsage = ::WebGPU::TextureUsage::TextureBinding, \
    .swizzle = { } \
}; \
WebModel::ImageAsset specularTexture { \
    .dataHandle = loadData(adoptCF(static_cast<CFStringRef>(@"modelDefaultSpecularData"))), \
    .width = defaultSpecularTextureSize, \
    .height = defaultSpecularTextureSize, \
    .depth = 1, \
    .textureType = ::WebGPU::TextureViewDimension::Cube, \
    .pixelFormat = ::WebGPU::TextureFormat::R16float, \
    .mipmapLevelCount = defaultSpecularTextureMipmapLevelCount, \
    .arrayLength = defaultTextureCubeFaceCount, \
    .textureUsage = ::WebGPU::TextureUsage::TextureBinding, \
    .swizzle = { } \
};

}
