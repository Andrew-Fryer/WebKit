// Copyright (C) 2025 Apple Inc. All rights reserved.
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

#if ENABLE_GPU_PROCESS_MODEL && ENABLE_GPU_PROCESS_WEBGPU_SWIFT

import Foundation
import Metal
import WebKit_Internal
// Defines the WebGPU enums this converts to, which WebCore's Swift module, absent from WebKit's installapi, would otherwise import.
internal import WebGPU_Private
import simd

// The loader's values to the IPC values.

func makeUpdateMeshDescriptors(_ updates: [WKBridgeUpdateMesh]) -> WebModel.VectorUpdateMeshDescriptor {
    var result = WebModel.VectorUpdateMeshDescriptor()
    result.reserveCapacity(updates.count)
    for update in updates {
        result.append(consuming: convert(update))
    }
    return result
}

func makeUpdateTextureDescriptors(_ updates: [WKBridgeUpdateTexture]) -> WebModel.VectorUpdateTextureDescriptor {
    var result = WebModel.VectorUpdateTextureDescriptor()
    result.reserveCapacity(updates.count)
    for update in updates {
        result.append(consuming: makeUpdateTextureDescriptor(update))
    }
    return result
}

func makeUpdateMaterialDescriptors(_ updates: [WKBridgeUpdateMaterial]) -> WebModel.VectorUpdateMaterialDescriptor {
    var result = WebModel.VectorUpdateMaterialDescriptor()
    result.reserveCapacity(updates.count)
    for update in updates {
        result.append(consuming: convert(update))
    }
    return result
}

func makeTypedResourceIds(_ identifiers: [WKBridgeTypedResourceId]) -> WebModel.VectorTypedResourceId {
    var result = WebModel.VectorTypedResourceId()
    result.reserveCapacity(identifiers.count)
    for identifier in identifiers {
        result.append(consuming: convert(identifier))
    }
    return result
}

func makeUpdateTextureDescriptor(_ update: WKBridgeUpdateTexture) -> WebModel.UpdateTextureDescriptor {
    var result = WebModel.UpdateTextureDescriptor()
    result.imageAsset = convert(update.imageAsset)
    result.identifier = convert(update.identifier)
    result.hashString = WTF.String(update.hashString)
    result.layout.reserveCapacity(update.layout.count)
    for level in update.layout {
        result.layout.append(
            consuming: WebModel.TextureLevelInfo(
                dataOffset: level.dataOffset,
                byteCountPerRow: level.byteCountPerRow,
                byteCountPerImage: level.byteCountPerImage
            )
        )
    }
    return result
}

// MARK: Metal to WebGPU

private func corrupt(_ function: StaticString = #function) -> Never {
    fatalError("\(function) - USD file is corrupt")
}

private func toVertexSemantic(_ semantic: WKBridgeVertexSemantic) -> WebModel.VertexSemantic {
    switch semantic {
    case .position: .Position
    case .color: .Color
    case .normal: .Normal
    case .tangent: .Tangent
    case .bitangent: .Bitangent
    case .UV0: .UV0
    case .UV1: .UV1
    case .UV2: .UV2
    case .UV3: .UV3
    case .UV4: .UV4
    case .UV5: .UV5
    case .UV6: .UV6
    case .UV7: .UV7
    case .unspecified: .Unspecified
    }
}

private func toVertexFormat(_ format: MTLVertexFormat) -> WebGPU.VertexFormat {
    switch format {
    case .uchar: .Uint8
    case .uchar2: .Uint8x2
    case .uchar4: .Uint8x4
    case .char: .Sint8
    case .char2: .Sint8x2
    case .char4: .Sint8x4
    case .ucharNormalized: .Unorm8
    case .uchar2Normalized: .Unorm8x2
    case .uchar4Normalized: .Unorm8x4
    case .charNormalized: .Snorm8
    case .char2Normalized: .Snorm8x2
    case .char4Normalized: .Snorm8x4
    case .ushort: .Uint16
    case .ushort2: .Uint16x2
    case .ushort4: .Uint16x4
    case .short: .Sint16
    case .short2: .Sint16x2
    case .short4: .Sint16x4
    case .ushortNormalized: .Unorm16
    case .ushort2Normalized: .Unorm16x2
    case .ushort4Normalized: .Unorm16x4
    case .shortNormalized: .Snorm16
    case .short2Normalized: .Snorm16x2
    case .short4Normalized: .Snorm16x4
    case .half: .Float16
    case .half2: .Float16x2
    case .half4: .Float16x4
    case .float: .Float32
    case .float2: .Float32x2
    case .float3: .Float32x3
    case .float4: .Float32x4
    case .uint: .Uint32
    case .uint2: .Uint32x2
    case .uint3: .Uint32x3
    case .uint4: .Uint32x4
    case .int: .Sint32
    case .int2: .Sint32x2
    case .int3: .Sint32x3
    case .int4: .Sint32x4
    case .int1010102Normalized: .Snorm1010102
    case .uint1010102Normalized: .Unorm1010102
    case .uchar4Normalized_bgra: .Unorm8x4Bgra
    default: corrupt()
    }
}

private func toPrimitiveTopology(_ topology: MTLPrimitiveType) -> WebGPU.PrimitiveTopology {
    switch topology {
    case .point: .PointList
    case .line: .LineList
    case .lineStrip: .LineStrip
    case .triangle: .TriangleList
    case .triangleStrip: .TriangleStrip
    @unknown default: corrupt()
    }
}

private func toIndexType(_ indexType: MTLIndexType) -> WebModel.IndexType {
    switch indexType {
    case .uint16: .UInt16
    case .uint32: .UInt32
    @unknown default: corrupt()
    }
}

private func toStepFunction(_ stepFunction: MTLVertexStepFunction) -> WebModel.VertexStepFunction {
    switch stepFunction {
    case .constant: .Constant
    case .perVertex: .PerVertex
    case .perInstance: .PerInstance
    case .perPatch: .PerPatch
    case .perPatchControlPoint: .PerPatchControlPoint
    @unknown default: corrupt()
    }
}

private func toTextureViewDimension(_ textureType: MTLTextureType) -> WebGPU.TextureViewDimension {
    switch textureType {
    case .type1D: ._1d
    case .type2D: ._2d
    case .type2DArray: ._2dArray
    case .typeCube: .Cube
    case .typeCubeArray: .CubeArray
    case .type3D: ._3d
    default: corrupt()
    }
}

private func toTextureFormat(_ pixelFormat: MTLPixelFormat) -> WebGPU.TextureFormat {
    switch pixelFormat {
    case .r8Unorm: .R8unorm
    case .r8Snorm: .R8snorm
    case .r8Uint: .R8uint
    case .r8Sint: .R8sint
    case .r16Uint: .R16uint
    case .r16Sint: .R16sint
    case .r16Float: .R16float
    case .rg8Unorm: .Rg8unorm
    case .rg8Snorm: .Rg8snorm
    case .rg8Uint: .Rg8uint
    case .rg8Sint: .Rg8sint
    case .r32Float: .R32float
    case .r32Uint: .R32uint
    case .r32Sint: .R32sint
    case .rg16Uint: .Rg16uint
    case .rg16Sint: .Rg16sint
    case .rg16Float: .Rg16float
    case .rgba8Unorm: .Rgba8unorm
    case .rgba8Unorm_srgb: .Rgba8unormSRGB
    case .rgba8Snorm: .Rgba8snorm
    case .rgba8Uint: .Rgba8uint
    case .rgba8Sint: .Rgba8sint
    case .bgra8Unorm: .Bgra8unorm
    case .bgra8Unorm_srgb: .Bgra8unormSRGB
    case .rgb10a2Unorm: .Rgb10a2unorm
    case .rg11b10Float: .Rg11b10ufloat
    case .rgb9e5Float: .Rgb9e5ufloat
    case .rgb10a2Uint: .Rgb10a2uint
    case .rg32Float: .Rg32float
    case .rg32Uint: .Rg32uint
    case .rg32Sint: .Rg32sint
    case .rgba16Uint: .Rgba16uint
    case .rgba16Sint: .Rgba16sint
    case .rgba16Float: .Rgba16float
    case .rgba32Float: .Rgba32float
    case .rgba32Uint: .Rgba32uint
    case .rgba32Sint: .Rgba32sint
    case .stencil8: .Stencil8
    case .depth16Unorm: .Depth16unorm
    case .depth32Float: .Depth24plus
    case .depth32Float_stencil8: .Depth24plusStencil8
    case .etc2_rgb8: .Etc2Rgb8unorm
    case .etc2_rgb8_srgb: .Etc2Rgb8unormSRGB
    case .etc2_rgb8a1: .Etc2Rgb8a1unorm
    case .etc2_rgb8a1_srgb: .Etc2Rgb8a1unormSRGB
    case .eac_rgba8: .Etc2Rgba8unorm
    case .eac_rgba8_srgb: .Etc2Rgba8unormSRGB
    case .eac_r11Unorm: .EacR11unorm
    case .eac_r11Snorm: .EacR11snorm
    case .eac_rg11Unorm: .EacRg11unorm
    case .eac_rg11Snorm: .EacRg11snorm
    case .astc_4x4_ldr: .Astc4x4Unorm
    case .astc_4x4_srgb: .Astc4x4UnormSRGB
    case .astc_5x4_ldr: .Astc5x4Unorm
    case .astc_5x4_srgb: .Astc5x4UnormSRGB
    case .astc_5x5_ldr: .Astc5x5Unorm
    case .astc_5x5_srgb: .Astc5x5UnormSRGB
    case .astc_6x5_ldr: .Astc6x5Unorm
    case .astc_6x5_srgb: .Astc6x5UnormSRGB
    case .astc_6x6_ldr: .Astc6x6Unorm
    case .astc_6x6_srgb: .Astc6x6UnormSRGB
    case .astc_8x5_ldr: .Astc8x5Unorm
    case .astc_8x5_srgb: .Astc8x5UnormSRGB
    case .astc_8x6_ldr: .Astc8x6Unorm
    case .astc_8x6_srgb: .Astc8x6UnormSRGB
    case .astc_8x8_ldr: .Astc8x8Unorm
    case .astc_8x8_srgb: .Astc8x8UnormSRGB
    case .astc_10x5_ldr: .Astc10x5Unorm
    case .astc_10x5_srgb: .Astc10x5UnormSRGB
    case .astc_10x6_ldr: .Astc10x6Unorm
    case .astc_10x6_srgb: .Astc10x6UnormSRGB
    case .astc_10x8_ldr: .Astc10x8Unorm
    case .astc_10x8_srgb: .Astc10x8UnormSRGB
    case .astc_10x10_ldr: .Astc10x10Unorm
    case .astc_10x10_srgb: .Astc10x10UnormSRGB
    case .astc_12x10_ldr: .Astc12x10Unorm
    case .astc_12x10_srgb: .Astc12x10UnormSRGB
    case .astc_12x12_ldr: .Astc12x12Unorm
    case .astc_12x12_srgb: .Astc12x12UnormSRGB
    #if !WTF_PLATFORM_WATCHOS
    case .bc1_rgba: .Bc1RgbaUnorm
    case .bc1_rgba_srgb: .Bc1RgbaUnormSRGB
    case .bc2_rgba: .Bc2RgbaUnorm
    case .bc2_rgba_srgb: .Bc2RgbaUnormSRGB
    case .bc3_rgba: .Bc3RgbaUnorm
    case .bc3_rgba_srgb: .Bc3RgbaUnormSRGB
    case .bc4_rUnorm: .Bc4RUnorm
    case .bc4_rSnorm: .Bc4RSnorm
    case .bc5_rgUnorm: .Bc5RgUnorm
    case .bc5_rgSnorm: .Bc5RgSnorm
    case .bc6H_rgbuFloat: .Bc6hRgbUfloat
    case .bc6H_rgbFloat: .Bc6hRgbFloat
    case .bc7_rgbaUnorm: .Bc7RgbaUnorm
    case .bc7_rgbaUnorm_srgb: .Bc7RgbaUnormSRGB
    #endif
    case .r16Unorm: .R16unorm
    case .r16Snorm: .R16snorm
    case .rg16Unorm: .Rg16unorm
    case .rg16Snorm: .Rg16snorm
    case .rgba16Unorm: .Rgba16unorm
    case .rgba16Snorm: .Rgba16snorm
    default: corrupt()
    }
}

private func addTextureUsage(_ textureUsage: MTLTextureUsage, to asset: inout WebModel.ImageAsset) {
    if textureUsage.contains(.shaderRead) {
        asset.textureUsage.add(.init(WebGPU.TextureUsage.TextureBinding))
    }
    if textureUsage.contains(.shaderWrite) {
        asset.textureUsage.add(.init(WebGPU.TextureUsage.StorageBinding))
    }
    if textureUsage.contains(.renderTarget) {
        asset.textureUsage.add(.init(WebGPU.TextureUsage.RenderAttachment))
    }
    if textureUsage.contains(.pixelFormatView) {
        asset.textureUsage.add(.init(WebGPU.TextureUsage.CopySource))
    }
}

// MARK: Loader bytes to vectors

// The whole elements of size bytes in bytes; trailing bytes are dropped.
private func wholeCount(_ bytes: RawSpan, _ size: Int) -> Int {
    bytes.byteCount / size
}

private func loadFloat(_ bytes: RawSpan, _ byteOffset: Int) -> Float {
    Float(bitPattern: bytes.load(fromByteOffset: byteOffset, as: UInt32.self))
}

private func loadFloat4(_ bytes: RawSpan, _ byteOffset: Int) -> simd_float4 {
    simd_float4(
        loadFloat(bytes, byteOffset),
        loadFloat(bytes, byteOffset + 4),
        loadFloat(bytes, byteOffset + 8),
        loadFloat(bytes, byteOffset + 12)
    )
}

private func loadFloat3(_ bytes: RawSpan, _ byteOffset: Int) -> WebModel.Float3 {
    WebModel.Float3(
        loadFloat(bytes, byteOffset),
        loadFloat(bytes, byteOffset + 4),
        loadFloat(bytes, byteOffset + 8),
        loadFloat(bytes, byteOffset + 12)
    )
}

private func loadFloat4x4(_ bytes: RawSpan, _ byteOffset: Int) -> WebModel.Float4x4 {
    WebModel.Float4x4(
        simd_float4x4(
            loadFloat4(bytes, byteOffset),
            loadFloat4(bytes, byteOffset + 16),
            loadFloat4(bytes, byteOffset + 32),
            loadFloat4(bytes, byteOffset + 48)
        )
    )
}

private let float3Size = 16
private let float4x4Size = 64

// MARK: Mesh

private func convert(_ format: WKBridgeVertexAttributeFormat) -> WebModel.VertexAttributeFormat {
    WebModel.VertexAttributeFormat(
        semantic: toVertexSemantic(format.semantic),
        format: toVertexFormat(format.format),
        layoutIndex: format.layoutIndex,
        offset: format.offset
    )
}

private func convert(_ layout: WKBridgeVertexLayout) -> WebModel.VertexLayout {
    WebModel.VertexLayout(
        bufferIndex: layout.bufferIndex,
        bufferOffset: layout.bufferOffset,
        bufferStride: layout.bufferStride,
        stepFunction: toStepFunction(layout.stepFunction),
        stepRate: layout.stepRate
    )
}

private func convert(_ part: WKBridgeMeshPart) -> WebModel.MeshPart {
    WebModel.MeshPart(
        indexOffset: UInt32(truncatingIfNeeded: part.indexOffset),
        indexCount: UInt32(truncatingIfNeeded: part.indexCount),
        topology: toPrimitiveTopology(part.topology),
        materialIndex: UInt32(truncatingIfNeeded: part.materialIndex),
        boundsMin: WebModel.Float3(part.boundsMin),
        boundsMax: WebModel.Float3(part.boundsMax)
    )
}

// A nil descriptor converts as the zero descriptor.
private func convert(_ descriptor: WKBridgeMeshDescriptor?) -> WebModel.MeshDescriptor {
    var result = WebModel.MeshDescriptor()
    guard let descriptor else {
        return result
    }
    result.vertexBufferCount = descriptor.vertexBufferCount
    result.vertexCapacity = descriptor.vertexCapacity
    result.vertexAttributes.reserveCapacity(descriptor.vertexAttributes.count)
    for attribute in descriptor.vertexAttributes {
        result.vertexAttributes.append(consuming: convert(attribute))
    }
    result.vertexLayouts.reserveCapacity(descriptor.vertexLayouts.count)
    for layout in descriptor.vertexLayouts {
        result.vertexLayouts.append(consuming: convert(layout))
    }
    result.indexCapacity = descriptor.indexCapacity
    result.indexType = toIndexType(descriptor.indexType)
    return result
}

private func convert(_ data: WKBridgeSkinningData) -> WebModel.SkinningData {
    var result = WebModel.SkinningData()
    result.influencePerVertexCount = data.influencePerVertexCount
    if let jointTransforms = data.jointTransformsData {
        let bytes = jointTransforms.bytes
        let count = wholeCount(bytes, float4x4Size)
        result.jointTransforms.reserveCapacity(count)
        for i in 0..<count {
            result.jointTransforms.append(consuming: loadFloat4x4(bytes, i * float4x4Size))
        }
    }
    if let inverseBindPoses = data.inverseBindPosesData {
        let bytes = inverseBindPoses.bytes
        let count = wholeCount(bytes, float4x4Size)
        result.inverseBindPoses.reserveCapacity(count)
        for i in 0..<count {
            result.inverseBindPoses.append(consuming: loadFloat4x4(bytes, i * float4x4Size))
        }
    }
    if let influenceJointIndices = data.influenceJointIndicesData {
        let bytes = influenceJointIndices.bytes
        let count = wholeCount(bytes, 4)
        result.influenceJointIndices.reserveCapacity(count)
        for i in 0..<count {
            result.influenceJointIndices.append(consuming: bytes.load(fromByteOffset: i * 4, as: UInt32.self))
        }
    }
    if let influenceWeights = data.influenceWeightsData {
        let bytes = influenceWeights.bytes
        let count = wholeCount(bytes, 4)
        result.influenceWeights.reserveCapacity(count)
        for i in 0..<count {
            result.influenceWeights.append(consuming: loadFloat(bytes, i * 4))
        }
    }
    result.geometryBindTransform = WebModel.Float4x4(data.geometryBindTransform)
    if let rootJointIndices = data.rootJointIndicesData {
        let bytes = rootJointIndices.bytes
        let count = wholeCount(bytes, 4)
        result.rootJointIndices.reserveCapacity(count)
        for i in 0..<count {
            result.rootJointIndices.append(consuming: bytes.load(fromByteOffset: i * 4, as: UInt32.self))
        }
    }
    return result
}

private func makeFloat3Vector(_ data: Data) -> WebModel.VectorFloat3 {
    var result = WebModel.VectorFloat3()
    let bytes = data.bytes
    let count = wholeCount(bytes, float3Size)
    result.reserveCapacity(count)
    for i in 0..<count {
        result.append(consuming: loadFloat3(bytes, i * float3Size))
    }
    return result
}

private func convert(_ data: WKBridgeBlendShapeData) -> WebModel.BlendShapeData {
    var result = WebModel.BlendShapeData()
    let weights = data.weightsData.bytes
    let weightCount = wholeCount(weights, 4)
    result.weights.reserveCapacity(weightCount)
    for i in 0..<weightCount {
        result.weights.append(consuming: loadFloat(weights, i * 4))
    }
    for offsets in data.positionOffsetsData {
        WebModel.appendPositionOffsets(&result, consuming: makeFloat3Vector(offsets))
    }
    for offsets in data.normalOffsetsData {
        WebModel.appendNormalOffsets(&result, consuming: makeFloat3Vector(offsets))
    }
    return result
}

private func convert(_ data: WKBridgeRenormalizationData) -> WebModel.RenormalizationData {
    var result = WebModel.RenormalizationData()
    let indices = data.vertexIndicesPerTriangleData.bytes
    let indexCount = wholeCount(indices, 4)
    result.vertexIndicesPerTriangle.reserveCapacity(indexCount)
    for i in 0..<indexCount {
        result.vertexIndicesPerTriangle.append(consuming: indices.load(fromByteOffset: i * 4, as: UInt32.self))
    }
    let adjacencies = data.vertexAdjacenciesData.bytes
    let adjacencyCount = wholeCount(adjacencies, 4)
    result.vertexAdjacencies.reserveCapacity(adjacencyCount)
    for i in 0..<adjacencyCount {
        result.vertexAdjacencies.append(consuming: adjacencies.load(fromByteOffset: i * 4, as: UInt32.self))
    }
    let endIndices = data.vertexAdjacencyEndIndicesData.bytes
    let endIndexCount = wholeCount(endIndices, 4)
    result.vertexAdjacencyEndIndices.reserveCapacity(endIndexCount)
    for i in 0..<endIndexCount {
        result.vertexAdjacencyEndIndices.append(consuming: endIndices.load(fromByteOffset: i * 4, as: UInt32.self))
    }
    return result
}

private func convert(_ data: WKBridgeDeformationData) -> WebModel.DeformationData {
    var result = WebModel.DeformationData()
    if let skinningData = data.skinningData {
        result.skinningData = .init(convert(skinningData))
    }
    if let blendShapeData = data.blendShapeData {
        result.blendShapeData = .init(convert(blendShapeData))
    }
    if let renormalizationData = data.renormalizationData {
        result.renormalizationData = .init(convert(renormalizationData))
    }
    return result
}

private func convert(_ identifier: WKBridgeTypedResourceId) -> WebModel.TypedResourceId {
    WebModel.TypedResourceId(
        value: WTF.String(identifier.value),
        path: WTF.String(identifier.path),
        hashValue: Int64(identifier.cachedHashValue)
    )
}

private func convert(_ update: WKBridgeUpdateMesh) -> WebModel.UpdateMeshDescriptor {
    var result = WebModel.UpdateMeshDescriptor()
    result.identifier = convert(update.identifier)
    result.updateType = update.updateType.rawValue
    result.descriptor = convert(update.descriptor)
    result.parts.reserveCapacity(update.parts.count)
    for part in update.parts {
        result.parts.append(consuming: convert(part))
    }
    if let indexData = update.indexData {
        result.indexData = WebModel.makeByteVector(indexData)
    }
    result.vertexData.reserveCapacity(update.vertexData.count)
    for data in update.vertexData {
        result.vertexData.append(consuming: WebModel.makeByteVector(data))
    }
    if let instanceTransforms = update.instanceTransformsData {
        let bytes = instanceTransforms.bytes
        let count = wholeCount(bytes, float4x4Size)
        result.instanceTransforms.reserveCapacity(count)
        for i in 0..<count {
            result.instanceTransforms.append(consuming: loadFloat4x4(bytes, i * float4x4Size))
        }
    }
    result.assignedMaterials.reserveCapacity(update.assignedMaterials.count)
    for material in update.assignedMaterials {
        result.assignedMaterials.append(consuming: convert(material))
    }
    if let deformationData = update.deformationData {
        result.deformationData = .init(convert(deformationData))
    }
    return result
}

// MARK: Material graph

private func convert(_ nodeType: WKBridgeNodeType) -> WebModel.NodeType {
    switch nodeType {
    case .builtin: .Builtin
    case .constant: .Constant
    case .arguments: .Arguments
    case .results: .Results
    }
}

private func convert(_ constant: WKBridgeConstant) -> WebModel.Constant {
    switch constant {
    case .bool: .bool
    case .uchar: .uchar
    case .int: .int
    case .uint: .uint
    case .half: .half
    case .float: .float
    case .timecode: .timecode
    case .string: .string
    case .token: .token
    case .asset: .asset
    case .matrix2f: .matrix2f
    case .matrix3f: .matrix3f
    case .matrix4f: .matrix4f
    case .matrix2h: .matrix2h
    case .matrix3h: .matrix3h
    case .matrix4h: .matrix4h
    case .quatf: .quatf
    case .quath: .quath
    case .float2: .float2
    case .half2: .half2
    case .int2: .int2
    case .float3: .float3
    case .half3: .half3
    case .int3: .int3
    case .float4: .float4
    case .half4: .half4
    case .int4: .int4
    case .point3f: .point3f
    case .point3h: .point3h
    case .normal3f: .normal3f
    case .normal3h: .normal3h
    case .vector3f: .vector3f
    case .vector3h: .vector3h
    case .cgColor3: .color3f
    case .cgColor4: .color4f
    case .texCoord2h: .texCoord2h
    case .texCoord2f: .texCoord2f
    case .texCoord3h: .texCoord3h
    case .texCoord3f: .texCoord3f
    case .color4f: .color4f
    case .color4h: .color4h
    case .color3f: .color3f
    case .color3h: .color3h
    }
}

private func convert(_ type: WKBridgeDataType) -> WebModel.DataType {
    switch type {
    case .bool: .bool
    case .uchar: .uchar
    case .int: .int
    case .uint: .uint
    case .int2: .int2
    case .int3: .int3
    case .int4: .int4
    case .float: .float
    case .cgColor3: .color3f
    case .color3h: .color3h
    case .cgColor4: .color4f
    case .color4h: .color4h
    case .float2: .float2
    case .float3: .float3
    case .float4: .float4
    case .half: .half
    case .half2: .half2
    case .half3: .half3
    case .half4: .half4
    case .matrix2f: .matrix2f
    case .matrix3f: .matrix3f
    case .matrix4f: .matrix4f
    case .matrix2h: .matrix2h
    case .matrix3h: .matrix3h
    case .matrix4h: .matrix4h
    case .quat: .quat
    case .surfaceShader: .surfaceShader
    case .geometryModifier: .geometryModifier
    case .postLightingShader: .postLightingShader
    case .string: .string
    case .token: .token
    case .asset: .asset
    }
}

// A nil builtin converts as two null strings.
private func convert(_ builtin: WKBridgeBuiltin?) -> WebModel.Builtin {
    guard let builtin else {
        return WebModel.Builtin()
    }
    return WebModel.Builtin(definition: WTF.String(builtin.definition), name: WTF.String(builtin.name))
}

// A nil container converts as the zero container.
private func convert(_ container: WKBridgeConstantContainer?) -> WebModel.ConstantContainer {
    var result = WebModel.ConstantContainer()
    guard let container else {
        return result
    }
    result.constant = convert(container.constant)
    result.constantValues.reserveCapacity(container.constantValues.count)
    for value in container.constantValues {
        if value.isString {
            result.constantValues.append(consuming: WebModel.makeNumberOrString(WTF.String(value.string)))
        } else {
            result.constantValues.append(consuming: WebModel.makeNumberOrString(value.number.doubleValue))
        }
    }
    result.name = WTF.String(container.name)
    if let colorSpaceName = container.colorSpaceName {
        result.colorSpaceName = .init(WTF.String(colorSpaceName))
    }
    return result
}

private func convert(_ node: WKBridgeNode) -> WebModel.Node {
    WebModel.Node(bridgeNodeType: convert(node.bridgeNodeType), builtin: convert(node.builtin), constant: convert(node.constant))
}

private func convert(_ edge: WKBridgeEdge) -> WebModel.Edge {
    WebModel.Edge(
        outputNode: WTF.String(edge.outputNode),
        outputPort: WTF.String(edge.outputPort),
        inputNode: WTF.String(edge.inputNode),
        inputPort: WTF.String(edge.inputPort)
    )
}

private func convert(_ inputOutput: WKBridgeInputOutput) -> WebModel.InputOutput {
    var result = WebModel.InputOutput()
    result.type = convert(inputOutput.type)
    result.name = WTF.String(inputOutput.name)
    if let semanticTypeName = inputOutput.semanticTypeName {
        result.semanticTypeName = .init(WTF.String(semanticTypeName))
    }
    if let defaultValue = inputOutput.defaultValue {
        result.defaultValue = .init(convert(defaultValue))
    }
    return result
}

// A nil graph converts as the zero graph.
private func convert(_ materialGraph: WKBridgeMaterialGraph?) -> WebModel.MaterialGraph {
    var result = WebModel.MaterialGraph()
    guard let materialGraph else {
        return result
    }
    result.graphName = WTF.String(materialGraph.graphName)
    result.nodes.reserveCapacity(materialGraph.nodes.count)
    for node in materialGraph.nodes {
        result.nodes.append(consuming: convert(node))
    }
    result.edges.reserveCapacity(materialGraph.edges.count)
    for edge in materialGraph.edges {
        result.edges.append(consuming: convert(edge))
    }
    result.arguments = convert(materialGraph.arguments)
    result.results = convert(materialGraph.results)
    result.inputs.reserveCapacity(materialGraph.inputs.count)
    for input in materialGraph.inputs {
        result.inputs.append(consuming: convert(input))
    }
    result.outputs.reserveCapacity(materialGraph.outputs.count)
    for output in materialGraph.outputs {
        result.outputs.append(consuming: convert(output))
    }
    for name in materialGraph.primvarMappingPrimvarNames {
        result.primvarMappingPrimvarNames.append(consuming: WTF.String(name))
    }
    for name in materialGraph.primvarMappingTexcoordNames {
        result.primvarMappingTexcoordNames.append(consuming: WTF.String(name))
    }
    for name in materialGraph.functionConstantInputNames {
        result.functionConstantInputNames.append(consuming: WTF.String(name))
    }
    return result
}

private func convert(_ update: WKBridgeUpdateMaterial) -> WebModel.UpdateMaterialDescriptor {
    var result = WebModel.UpdateMaterialDescriptor()
    result.materialGraph = convert(update.materialGraph)
    result.identifier = convert(update.identifier)
    return result
}

// MARK: Texture

private func convert(_ imageAsset: WKBridgeImageAsset) -> WebModel.ImageAsset {
    var result = WebModel.ImageAsset()
    if let data = imageAsset.data, !data.isEmpty {
        result.dataHandle = WebModel.makeImageAssetDataHandle(data)
    }
    result.width = imageAsset.width
    result.height = imageAsset.height
    result.depth = imageAsset.depth
    result.textureType = toTextureViewDimension(imageAsset.textureType)
    result.pixelFormat = toTextureFormat(imageAsset.pixelFormat)
    result.mipmapLevelCount = imageAsset.mipmapLevelCount
    result.arrayLength = imageAsset.arrayLength
    addTextureUsage(imageAsset.textureUsage, to: &result)
    result.swizzle = WebModel.ImageAssetSwizzle(
        red: imageAsset.swizzle.red.rawValue,
        green: imageAsset.swizzle.green.rawValue,
        blue: imageAsset.swizzle.blue.rawValue,
        alpha: imageAsset.swizzle.alpha.rawValue
    )
    return result
}

#endif
