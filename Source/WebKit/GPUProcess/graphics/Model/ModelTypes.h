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

#include <wtf/Platform.h>

#if PLATFORM(COCOA)

#ifdef __cplusplus
#include "ImageBufferSetIdentifier.h"
#include <WebCore/SharedMemory.h>
#include <WebCore/WebGPUCppAPI.h>
#include <WebKit/Float3.h>
#include <WebKit/Float4x4.h>
#include <wtf/ExportMacros.h>
#include <wtf/RetainPtr.h>
#include <wtf/UUID.h>
#include <wtf/UniqueRef.h>
#include <wtf/Vector.h>
#include <wtf/text/WTFString.h>
#endif

typedef struct __IOSurface *IOSurfaceRef;

static const long WKBridgeMaximumTextureDimension = 16384;

#define WKBridgePortalChildQuadGraphName "WKPortalChildQuad"

#ifdef __cplusplus

namespace WebCore {
class IOSurface;
class ProcessIdentity;
}

namespace WebModel {

using NumberOrString = Variant<String, double>;

struct ImageAssetSwizzle {
    uint8_t red { 0 };
    uint8_t green { 0 };
    uint8_t blue { 0 };
    uint8_t alpha { 0 };
};

struct ImageAsset {
    std::optional<WebCore::SharedMemory::Handle> dataHandle;
    long width { 0 };
    long height { 0 };
    long depth { 0 };
    ::WebGPU::TextureViewDimension textureType { ::WebGPU::TextureViewDimension::_2d };
    ::WebGPU::TextureFormat pixelFormat { ::WebGPU::TextureFormat::R8unorm };
    long mipmapLevelCount { 0 };
    long arrayLength { 0 };
    OptionSet<::WebGPU::TextureUsage> textureUsage { };
    ImageAssetSwizzle swizzle { };
};

enum class VertexStepFunction : uint8_t {
    Constant,
    PerVertex,
    PerInstance,
    PerPatch,
    PerPatchControlPoint,
};

struct VertexLayout {
    long bufferIndex;
    long bufferOffset;
    long bufferStride;
    VertexStepFunction stepFunction;
    long stepRate;
};

struct MeshPart {
    uint32_t indexOffset;
    uint32_t indexCount;
    ::WebGPU::PrimitiveTopology topology;
    uint32_t materialIndex;
    Float3 boundsMin;
    Float3 boundsMax;
};

enum class VertexSemantic : uint8_t {
    Position,
    Color,
    Normal,
    Tangent,
    Bitangent,
    UV0, // NOLINT
    UV1, // NOLINT
    UV2, // NOLINT
    UV3, // NOLINT
    UV4, // NOLINT
    UV5, // NOLINT
    UV6, // NOLINT
    UV7, // NOLINT
    Unspecified,
};

struct VertexAttributeFormat {
    VertexSemantic semantic;
    ::WebGPU::VertexFormat format;
    long layoutIndex;
    long offset;
};

enum class IndexType : uint8_t {
    UInt16,
    UInt32,
};

struct MeshDescriptor {
    long vertexBufferCount;
    long vertexCapacity;
    Vector<VertexAttributeFormat> vertexAttributes;
    Vector<VertexLayout> vertexLayouts;
    long indexCapacity;
    IndexType indexType;
};

struct SWIFT_SELF_CONTAINED Edge {
    String outputNode;
    String outputPort;
    String inputNode;
    String inputPort;
};

enum class DataType : uint8_t {
    kBool,
    kUchar,
    kInt,
    kUint,
    kInt2,
    kInt3,
    kInt4,
    kFloat,
    kColor3f,
    kColor3h,
    kColor4f,
    kColor4h,
    kFloat2,
    kFloat3,
    kFloat4,
    kHalf,
    kHalf2,
    kHalf3,
    kHalf4,
    kMatrix2f,
    kMatrix3f,
    kMatrix4f,
    kMatrix2h,
    kMatrix3h,
    kMatrix4h,
    kQuat,
    kSurfaceShader,
    kGeometryModifier,
    kPostLightingShader,
    kString,
    kToken,
    kAsset
};

struct Primvar {
    String name;
    String referencedGeomPropName;
    uint64_t attributeFormat;
};

enum class Constant : uint8_t {
    kBool,
    kUchar,
    kInt,
    kUint,
    kHalf,
    kFloat,
    kTimecode,
    kString,
    kToken,
    kAsset,
    kMatrix2f,
    kMatrix3f,
    kMatrix4f,
    kMatrix2h,
    kMatrix3h,
    kMatrix4h,
    kQuatf,
    kQuath,
    kFloat2,
    kHalf2,
    kInt2,
    kFloat3,
    kHalf3,
    kInt3,
    kFloat4,
    kHalf4,
    kInt4,
    kPoint3f,
    kPoint3h,
    kNormal3f,
    kNormal3h,
    kVector3f,
    kVector3h,
    kColor3f,
    kColor3h,
    kColor4f,
    kColor4h,
    kTexCoord2h,
    kTexCoord2f,
    kTexCoord3h,
    kTexCoord3f
};

enum class NodeType : uint8_t {
    Builtin,
    Constant,
    Arguments,
    Results
};

struct ConstantContainer {
    Constant constant;
    Vector<Variant<String, double>> constantValues;
    String name;
    std::optional<String> colorSpaceName;
};

struct SWIFT_SELF_CONTAINED InputOutput {
    DataType type;
    String name;
    std::optional<String> semanticTypeName;
    std::optional<ConstantContainer> defaultValue;
};

struct Builtin {
    String definition;
    String name;
};

struct SWIFT_SELF_CONTAINED Node {
    NodeType bridgeNodeType;
    Builtin builtin;
    ConstantContainer constant;
};

struct SWIFT_SELF_CONTAINED MaterialGraph {
    String graphName;
    Vector<Node> nodes;
    Vector<Edge> edges;
    Node arguments;
    Node results;
    Vector<InputOutput> inputs;
    Vector<InputOutput> outputs;
    Vector<String> primvarMappingPrimvarNames;
    Vector<String> primvarMappingTexcoordNames;
    Vector<String> functionConstantInputNames;
};

struct SWIFT_SELF_CONTAINED TypedResourceId {
    String value;
    String path;
    int64_t hashValue;

    bool operator==(const TypedResourceId&) const = default;
};

#if ENABLE(SPATIAL_PORTAL)
inline constexpr size_t maximumPortalContentSources = 256;

struct PortalContentSource {
    WebKit::ImageBufferSetIdentifier bufferSet;
    TypedResourceId textureIdentifier;
    bool isOpaque { false };

    bool operator==(const PortalContentSource&) const = default;
};
#endif

struct SWIFT_SELF_CONTAINED UpdateMaterialDescriptor {
    MaterialGraph materialGraph;
    TypedResourceId identifier;
#if ENABLE(SPATIAL_PORTAL)
    std::optional<TypedResourceId> portalContentTextureIdentifier;
#endif
};

struct TextureLevelInfo {
    long dataOffset;
    long byteCountPerRow;
    long byteCountPerImage;
};

struct UpdateTextureDescriptor {
    ImageAsset imageAsset;
    TypedResourceId identifier;
    String hashString;
    Vector<TextureLevelInfo> layout;
};

struct SkinningData {
    uint8_t influencePerVertexCount;
    Vector<Float4x4> jointTransforms;
    Vector<Float4x4> inverseBindPoses;
    Vector<uint32_t> influenceJointIndices;
    Vector<float> influenceWeights;
    Float4x4 geometryBindTransform;
    // Indices into jointTransforms/inverseBindPoses for joints with no parent in the
    // skeleton hierarchy. Computed from the USD joint token paths at load time.
    // Empty means the caller should fall back to index 0 (single-root assumption).
    Vector<uint32_t> rootJointIndices;
};

// FIXME: Swift imports a Vector of Vectors as unsafe, though BlendShapeData owns its vectors.
struct SWIFT_SELF_CONTAINED BlendShapeData {
    Vector<float> weights;
    Vector<Vector<Float3>> positionOffsets;
    Vector<Vector<Float3>> normalOffsets;
};

struct RenormalizationData {
    Vector<uint32_t> vertexIndicesPerTriangle;
    Vector<uint32_t> vertexAdjacencies;
    Vector<uint32_t> vertexAdjacencyEndIndices;
};

struct DeformationData {
    std::optional<SkinningData> skinningData;
    std::optional<BlendShapeData> blendShapeData;
    std::optional<RenormalizationData> renormalizationData;
};

struct UpdateMeshDescriptor {
    TypedResourceId identifier;
    uint8_t updateType;
    MeshDescriptor descriptor;
    Vector<MeshPart> parts;
    Vector<uint8_t> indexData;
    Vector<Vector<uint8_t>> vertexData;
    Float4x4 transform;
    Vector<Float4x4> instanceTransforms;
    Vector<TypedResourceId> assignedMaterials;
    std::optional<DeformationData> deformationData;

    // FIXME: Swift copies an imported std::optional's payload to read it, and imports Vector<Vector<uint8_t>> as unsafe.
    // These read the optional deformation data in place, without a copy of its payload.
    std::span<const SkinningData> skinningDataSpan() const LIFETIME_BOUND { return deformationData && deformationData->skinningData ? singleElementSpan(*deformationData->skinningData) : std::span<const SkinningData> { }; }
    std::span<const BlendShapeData> blendShapeDataSpan() const LIFETIME_BOUND { return deformationData && deformationData->blendShapeData ? singleElementSpan(*deformationData->blendShapeData) : std::span<const BlendShapeData> { }; }
    std::span<const RenormalizationData> renormalizationDataSpan() const LIFETIME_BOUND { return deformationData && deformationData->renormalizationData ? singleElementSpan(*deformationData->renormalizationData) : std::span<const RenormalizationData> { }; }

    std::span<const uint8_t> vertexDataSpan(size_t index) const LIFETIME_BOUND { return vertexData.at(index).span(); }
};

struct ResizeMeshDescriptor {
    unsigned width;
    unsigned height;
};

}


#endif

#endif
