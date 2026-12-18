// Copyright (c) 2025 Apple Inc. All rights reserved.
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

#if ENABLE_GPU_PROCESS_MODEL && ENABLE_GPU_PROCESS_WEBGPU_SWIFT

import Foundation
import Metal
@_spi(WebKitGPU) internal import WebCore
import WebKit_Internal
internal import WebGPU_Private
import simd

// MARK: The IPC types into the backend's

// FIXME: Swift cannot make the bytes of a generic Span of BitwiseCopyable without unsafe, so each element type has its own.
// nil if empty.
private func makeOptionalData(_ elements: Span<UInt8>) -> Data? {
    elements.isEmpty ? nil : Data(copying: elements.bytes)
}

private func makeOptionalData(_ elements: Span<UInt32>) -> Data? {
    elements.isEmpty ? nil : Data(copying: elements.bytes)
}

private func makeOptionalData(_ elements: Span<Float>) -> Data? {
    elements.isEmpty ? nil : Data(copying: elements.bytes)
}

// FIXME: Swift imports the bytes of a Span of Float4x4 or Float3 as unsafe.
// Column-major; a Float3's fourth lane, its padding, is written as zero.
private func makeOptionalData(_ elements: Span<WebModel.Float4x4>) -> Data? {
    guard !elements.isEmpty else {
        return nil
    }
    var data = Data(count: elements.count * 64)
    var destination = data.mutableBytes
    for index in elements.indices {
        let matrix = elements[index].v
        for column in 0..<4 {
            destination.storeBytes(of: matrix[column], toByteOffset: index * 64 + column * 16, as: SIMD4<Float>.self)
        }
    }
    return data
}

private func makeOptionalData(_ elements: Span<WebModel.Float3>) -> Data? {
    guard !elements.isEmpty else {
        return nil
    }
    var data = Data(count: elements.count * 16)
    var destination = data.mutableBytes
    for index in elements.indices {
        let vector = elements[index].v
        destination.storeBytes(of: SIMD4<Float>(vector.x, vector.y, vector.z, 0), toByteOffset: index * 16, as: SIMD4<Float>.self)
    }
    return data
}

func convert(_ identifier: borrowing WebModel.TypedResourceId) -> WKBridgeTypedResourceId? {
    guard let value = UUID(uuidString: identifier.value.description) else {
        return nil
    }
    return WKBridgeTypedResourceId(value: value, path: identifier.path.description, hashValue: Int(identifier.hashValue))
}

func convert(_ identifiers: borrowing WebModel.VectorTypedResourceId) -> [WKBridgeTypedResourceId]? {
    var result: [WKBridgeTypedResourceId] = []
    result.reserveCapacity(Int(identifiers.size()))
    for identifier in identifiers {
        guard let converted = convert(identifier) else {
            return nil
        }
        result.append(converted)
    }
    return result
}

// Helper conversion functions from WebGPU types to Metal types
private func toMetal(_ semantic: WebModel.VertexSemantic) -> WKBridgeVertexSemantic {
    switch semantic {
    case .Position: .position
    case .Color: .color
    case .Normal: .normal
    case .Tangent: .tangent
    case .Bitangent: .bitangent
    case .UV0: .UV0
    case .UV1: .UV1
    case .UV2: .UV2
    case .UV3: .UV3
    case .UV4: .UV4
    case .UV5: .UV5
    case .UV6: .UV6
    case .UV7: .UV7
    case .Unspecified: .unspecified
    @unknown default: .unspecified
    }
}

private func toMetal(_ format: WebGPU.VertexFormat) -> MTLVertexFormat {
    switch format {
    case .Uint8: .uchar
    case .Uint8x2: .uchar2
    case .Uint8x4: .uchar4
    case .Sint8: .char
    case .Sint8x2: .char2
    case .Sint8x4: .char4
    case .Unorm8: .ucharNormalized
    case .Unorm8x2: .uchar2Normalized
    case .Unorm8x4: .uchar4Normalized
    case .Snorm8: .charNormalized
    case .Snorm8x2: .char2Normalized
    case .Snorm8x4: .char4Normalized
    case .Uint16: .ushort
    case .Uint16x2: .ushort2
    case .Uint16x4: .ushort4
    case .Sint16: .short
    case .Sint16x2: .short2
    case .Sint16x4: .short4
    case .Unorm16: .ushortNormalized
    case .Unorm16x2: .ushort2Normalized
    case .Unorm16x4: .ushort4Normalized
    case .Snorm16: .shortNormalized
    case .Snorm16x2: .short2Normalized
    case .Snorm16x4: .short4Normalized
    case .Float16: .half
    case .Float16x2: .half2
    case .Float16x4: .half4
    case .Float32: .float
    case .Float32x2: .float2
    case .Float32x3: .float3
    case .Float32x4: .float4
    case .Uint32: .uint
    case .Uint32x2: .uint2
    case .Uint32x3: .uint3
    case .Uint32x4: .uint4
    case .Sint32: .int
    case .Sint32x2: .int2
    case .Sint32x3: .int3
    case .Sint32x4: .int4
    case .Snorm1010102: .int1010102Normalized
    case .Unorm1010102: .uint1010102Normalized
    case .Unorm8x4Bgra: .uchar4Normalized_bgra
    @unknown default: .invalid
    }
}

private func toMetal(_ dimension: WebGPU.TextureViewDimension) -> MTLTextureType {
    switch dimension {
    case ._1d: .type1D
    case ._2d: .type2D
    case ._2dArray: .type2DArray
    case .Cube: .typeCube
    case .CubeArray: .typeCubeArray
    case ._3d: .type3D
    @unknown default: .type2D
    }
}

private func toMetal(_ flags: WebModel.OptionSetTextureUsage) -> MTLTextureUsage {
    var usage: MTLTextureUsage = []
    if flags.contains(.TextureBinding) {
        usage.insert(.shaderRead)
    }
    if flags.contains(.StorageBinding) {
        usage.insert(.shaderWrite)
    }
    if flags.contains(.RenderAttachment) {
        usage.insert(.renderTarget)
    }
    if flags.contains(.CopySource) || flags.contains(.CopyDestination) {
        usage.insert(.pixelFormatView)
    }
    return usage
}

private func toMetal(_ topology: WebGPU.PrimitiveTopology) -> MTLPrimitiveType {
    switch topology {
    case .PointList: .point
    case .LineList: .line
    case .LineStrip: .lineStrip
    case .TriangleList: .triangle
    case .TriangleStrip: .triangleStrip
    @unknown default: .triangle
    }
}

private func toMetal(_ indexType: WebModel.IndexType) -> MTLIndexType {
    switch indexType {
    case .UInt16: .uint16
    case .UInt32: .uint32
    @unknown default: .uint32
    }
}

private func toMetal(_ stepFunction: WebModel.VertexStepFunction) -> MTLVertexStepFunction {
    switch stepFunction {
    case .Constant: .constant
    case .PerVertex: .perVertex
    case .PerInstance: .perInstance
    case .PerPatch: .perPatch
    case .PerPatchControlPoint: .perPatchControlPoint
    @unknown default: .perVertex
    }
}

private func toMetal(_ textureFormat: WebGPU.TextureFormat) -> MTLPixelFormat {
    switch textureFormat {
    case .R8unorm: .r8Unorm
    case .R8snorm: .r8Snorm
    case .R8uint: .r8Uint
    case .R8sint: .r8Sint
    case .R16unorm: .r16Unorm
    case .R16snorm: .r16Snorm
    case .R16uint: .r16Uint
    case .R16sint: .r16Sint
    case .R16float: .r16Float
    case .Rg8unorm: .rg8Unorm
    case .Rg8snorm: .rg8Snorm
    case .Rg8uint: .rg8Uint
    case .Rg8sint: .rg8Sint
    case .R32float: .r32Float
    case .R32uint: .r32Uint
    case .R32sint: .r32Sint
    case .Rg16unorm: .rg16Unorm
    case .Rg16snorm: .rg16Snorm
    case .Rg16uint: .rg16Uint
    case .Rg16sint: .rg16Sint
    case .Rg16float: .rg16Float
    case .Rgba8unorm: .rgba8Unorm
    case .Rgba8unormSRGB: .rgba8Unorm_srgb
    case .Rgba8snorm: .rgba8Snorm
    case .Rgba8uint: .rgba8Uint
    case .Rgba8sint: .rgba8Sint
    case .Bgra8unorm: .bgra8Unorm
    case .Bgra8unormSRGB: .bgra8Unorm_srgb
    case .Rgb10a2unorm: .rgb10a2Unorm
    case .Rg11b10ufloat: .rg11b10Float
    case .Rgb9e5ufloat: .rgb9e5Float
    case .Rgb10a2uint: .rgb10a2Uint
    case .Rg32float: .rg32Float
    case .Rg32uint: .rg32Uint
    case .Rg32sint: .rg32Sint
    case .Rgba16unorm: .rgba16Unorm
    case .Rgba16snorm: .rgba16Snorm
    case .Rgba16uint: .rgba16Uint
    case .Rgba16sint: .rgba16Sint
    case .Rgba16float: .rgba16Float
    case .Rgba32float: .rgba32Float
    case .Rgba32uint: .rgba32Uint
    case .Rgba32sint: .rgba32Sint
    case .Stencil8: .stencil8
    case .Depth16unorm: .depth16Unorm
    case .Depth24plus: .depth32Float
    case .Depth24plusStencil8: .depth32Float_stencil8
    case .Depth32float: .depth32Float
    case .Depth32floatStencil8: .depth32Float_stencil8
    case .Bc1RgbaUnorm: .bc1_rgba
    case .Bc1RgbaUnormSRGB: .bc1_rgba_srgb
    case .Bc2RgbaUnorm: .bc2_rgba
    case .Bc2RgbaUnormSRGB: .bc2_rgba_srgb
    case .Bc3RgbaUnorm: .bc3_rgba
    case .Bc3RgbaUnormSRGB: .bc3_rgba_srgb
    case .Bc4RUnorm: .bc4_rUnorm
    case .Bc4RSnorm: .bc4_rSnorm
    case .Bc5RgUnorm: .bc5_rgUnorm
    case .Bc5RgSnorm: .bc5_rgSnorm
    case .Bc6hRgbUfloat: .bc6H_rgbuFloat
    case .Bc6hRgbFloat: .bc6H_rgbFloat
    case .Bc7RgbaUnorm: .bc7_rgbaUnorm
    case .Bc7RgbaUnormSRGB: .bc7_rgbaUnorm_srgb
    case .Etc2Rgb8unorm: .etc2_rgb8
    case .Etc2Rgb8unormSRGB: .etc2_rgb8_srgb
    case .Etc2Rgb8a1unorm: .etc2_rgb8a1
    case .Etc2Rgb8a1unormSRGB: .etc2_rgb8a1_srgb
    case .Etc2Rgba8unorm: .eac_rgba8
    case .Etc2Rgba8unormSRGB: .eac_rgba8_srgb
    case .EacR11unorm: .eac_r11Unorm
    case .EacR11snorm: .eac_r11Snorm
    case .EacRg11unorm: .eac_rg11Unorm
    case .EacRg11snorm: .eac_rg11Snorm
    case .Astc4x4Unorm: .astc_4x4_ldr
    case .Astc4x4UnormSRGB: .astc_4x4_srgb
    case .Astc5x4Unorm: .astc_5x4_ldr
    case .Astc5x4UnormSRGB: .astc_5x4_srgb
    case .Astc5x5Unorm: .astc_5x5_ldr
    case .Astc5x5UnormSRGB: .astc_5x5_srgb
    case .Astc6x5Unorm: .astc_6x5_ldr
    case .Astc6x5UnormSRGB: .astc_6x5_srgb
    case .Astc6x6Unorm: .astc_6x6_ldr
    case .Astc6x6UnormSRGB: .astc_6x6_srgb
    case .Astc8x5Unorm: .astc_8x5_ldr
    case .Astc8x5UnormSRGB: .astc_8x5_srgb
    case .Astc8x6Unorm: .astc_8x6_ldr
    case .Astc8x6UnormSRGB: .astc_8x6_srgb
    case .Astc8x8Unorm: .astc_8x8_ldr
    case .Astc8x8UnormSRGB: .astc_8x8_srgb
    case .Astc10x5Unorm: .astc_10x5_ldr
    case .Astc10x5UnormSRGB: .astc_10x5_srgb
    case .Astc10x6Unorm: .astc_10x6_ldr
    case .Astc10x6UnormSRGB: .astc_10x6_srgb
    case .Astc10x8Unorm: .astc_10x8_ldr
    case .Astc10x8UnormSRGB: .astc_10x8_srgb
    case .Astc10x10Unorm: .astc_10x10_ldr
    case .Astc10x10UnormSRGB: .astc_10x10_srgb
    case .Astc12x10Unorm: .astc_12x10_ldr
    case .Astc12x10UnormSRGB: .astc_12x10_srgb
    case .Astc12x12Unorm: .astc_12x12_ldr
    case .Astc12x12UnormSRGB: .astc_12x12_srgb
    @unknown default: .invalid
    }
}

private func convert(_ constant: WebModel.Constant) -> WKBridgeConstant {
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

    // semantic:
    case .point3f: .point3f
    case .point3h: .point3h
    case .normal3f: .normal3f
    case .normal3h: .normal3h
    case .vector3f: .vector3f
    case .vector3h: .vector3h
    case .color3f: .color3f
    case .color3h: .color3h
    case .color4f: .color4f
    case .color4h: .color4h
    case .texCoord2h: .texCoord2h
    case .texCoord2f: .texCoord2f
    case .texCoord3h: .texCoord3h
    case .texCoord3f: .texCoord3f
    @unknown default: preconditionFailure("unknown constant")
    }
}

private func convert(_ type: WebModel.DataType) -> WKBridgeDataType {
    switch type {
    case .bool: .bool
    case .uchar: .uchar
    case .int: .int
    case .uint: .uint
    case .int2: .int2
    case .int3: .int3
    case .int4: .int4
    case .float: .float
    case .color3f: .cgColor3
    case .color3h: .color3h
    case .color4f: .cgColor4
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
    @unknown default: preconditionFailure("unknown data type")
    }
}

private func convert(_ type: WebModel.NodeType) -> WKBridgeNodeType {
    switch type {
    case .Builtin: .builtin
    case .Constant: .constant
    case .Arguments: .arguments
    case .Results: .results
    @unknown default: preconditionFailure("unknown node type")
    }
}

private func convert(_ descriptor: borrowing WebModel.MeshDescriptor) -> WKBridgeMeshDescriptor? {
    guard descriptor.vertexBufferCount != 0 else {
        return nil
    }
    var attributes: [WKBridgeVertexAttributeFormat] = []
    for format in descriptor.vertexAttributes {
        attributes.append(
            WKBridgeVertexAttributeFormat(
                semantic: toMetal(format.semantic),
                format: toMetal(format.format),
                layoutIndex: format.layoutIndex,
                offset: format.offset
            )
        )
    }
    var layouts: [WKBridgeVertexLayout] = []
    for layout in descriptor.vertexLayouts {
        layouts.append(
            WKBridgeVertexLayout(
                bufferIndex: layout.bufferIndex,
                bufferOffset: layout.bufferOffset,
                bufferStride: layout.bufferStride,
                stepFunction: toMetal(layout.stepFunction),
                stepRate: layout.stepRate
            )
        )
    }
    return WKBridgeMeshDescriptor(
        vertexBufferCount: descriptor.vertexBufferCount,
        vertexCapacity: descriptor.vertexCapacity,
        vertexAttributes: attributes,
        vertexLayouts: layouts,
        indexCapacity: descriptor.indexCapacity,
        indexType: toMetal(descriptor.indexType)
    )
}

private func convert(_ data: borrowing WebModel.SkinningData) -> WKBridgeSkinningData {
    WKBridgeSkinningData(
        influencePerVertexCount: data.influencePerVertexCount,
        jointTransforms: makeOptionalData(data.jointTransforms.span()),
        inverseBindPoses: makeOptionalData(data.inverseBindPoses.span()),
        influenceJointIndices: makeOptionalData(data.influenceJointIndices.span()),
        influenceWeights: makeOptionalData(data.influenceWeights.span()),
        geometryBindTransform: data.geometryBindTransform.v,
        rootJointIndices: makeOptionalData(data.rootJointIndices.span())
    )
}

// The inner vectors through the boundary's accessors, skipping empty ones.
private func convert(_ data: borrowing WebModel.BlendShapeData) -> WKBridgeBlendShapeData {
    var positionOffsets: [Data] = []
    for index in 0..<WebModel.blendShapePositionOffsetCount(data) {
        let offsets = WebModel.blendShapePositionOffsets(data, index)
        if let bytes = makeOptionalData(offsets.span()) {
            positionOffsets.append(bytes)
        }
    }
    var normalOffsets: [Data] = []
    for index in 0..<WebModel.blendShapeNormalOffsetCount(data) {
        let offsets = WebModel.blendShapeNormalOffsets(data, index)
        if let bytes = makeOptionalData(offsets.span()) {
            normalOffsets.append(bytes)
        }
    }
    return WKBridgeBlendShapeData(
        weights: makeOptionalData(data.weights.span()) ?? Data(),
        positionOffsets: positionOffsets,
        normalOffsets: normalOffsets
    )
}

private func convert(_ data: borrowing WebModel.RenormalizationData) -> WKBridgeRenormalizationData {
    WKBridgeRenormalizationData(
        vertexIndicesPerTriangle: makeOptionalData(data.vertexIndicesPerTriangle.span()) ?? Data(),
        vertexAdjacencies: makeOptionalData(data.vertexAdjacencies.span()) ?? Data(),
        vertexAdjacencyEndIndices: makeOptionalData(data.vertexAdjacencyEndIndices.span()) ?? Data()
    )
}

private func convertDeformationData(_ input: borrowing WebModel.UpdateMeshDescriptor) -> WKBridgeDeformationData? {
    guard WebModel.hasDeformationData(input) else {
        return nil
    }
    let skinning: Span<WebModel.SkinningData> = input.skinningDataSpan()
    let blendShape: Span<WebModel.BlendShapeData> = input.blendShapeDataSpan()
    let renormalization: Span<WebModel.RenormalizationData> = input.renormalizationDataSpan()
    return WKBridgeDeformationData(
        skinningData: skinning.isEmpty ? nil : convert(skinning[0]),
        blendShapeData: blendShape.isEmpty ? nil : convert(blendShape[0]),
        renormalizationData: renormalization.isEmpty ? nil : convert(renormalization[0])
    )
}

func convert(_ input: borrowing WebModel.UpdateMeshDescriptor) -> WKBridgeUpdateMesh? {
    guard let identifier = convert(input.identifier) else {
        return nil
    }
    var assignedMaterials: [WKBridgeTypedResourceId] = []
    assignedMaterials.reserveCapacity(Int(input.assignedMaterials.size()))
    for material in input.assignedMaterials {
        guard let converted = convert(material) else {
            return nil
        }
        assignedMaterials.append(converted)
    }
    var parts: [WKBridgeMeshPart] = []
    for part in input.parts {
        parts.append(
            WKBridgeMeshPart(
                indexOffset: Int(part.indexOffset),
                indexCount: Int(part.indexCount),
                topology: toMetal(part.topology),
                materialIndex: Int(part.materialIndex),
                boundsMin: part.boundsMin.v,
                boundsMax: part.boundsMax.v
            )
        )
    }
    var vertexData: [Data] = []
    for index in 0..<WebModel.vertexDataCount(input) {
        if let bytes = makeOptionalData(input.vertexDataSpan(index)) {
            vertexData.append(bytes)
        }
    }
    // The backend reads any update type other than .initial as a delta.
    let updateType = WKBridgeDataUpdateType(rawValue: input.updateType) ?? .delta
    return WKBridgeUpdateMesh(
        identifier: identifier,
        updateType: updateType,
        descriptor: convert(input.descriptor),
        parts: parts,
        indexData: makeOptionalData(input.indexData.span()),
        vertexData: vertexData,
        instanceTransforms: makeOptionalData(input.instanceTransforms.span()),
        instanceTransformsCount: Int(input.instanceTransforms.size()),
        assignedMaterials: assignedMaterials,
        deformationData: convertDeformationData(input)
    )
}

private func convert(_ swizzle: WebModel.ImageAssetSwizzle) -> MTLTextureSwizzleChannels {
    MTLTextureSwizzleChannels(
        red: MTLTextureSwizzle(rawValue: swizzle.red) ?? .zero,
        green: MTLTextureSwizzle(rawValue: swizzle.green) ?? .zero,
        blue: MTLTextureSwizzle(rawValue: swizzle.blue) ?? .zero,
        alpha: MTLTextureSwizzle(rawValue: swizzle.alpha) ?? .zero
    )
}

func convert(_ imageAsset: borrowing WebModel.ImageAsset) -> WKBridgeImageAsset {
    let data: Data? = WebModel.createMappedImageAssetNSData(imageAsset)
    return WKBridgeImageAsset(
        data: data,
        width: imageAsset.width,
        height: imageAsset.height,
        depth: imageAsset.depth,
        textureType: toMetal(imageAsset.textureType),
        pixelFormat: toMetal(imageAsset.pixelFormat),
        mipmapLevelCount: imageAsset.mipmapLevelCount,
        arrayLength: imageAsset.arrayLength,
        textureUsage: toMetal(imageAsset.textureUsage),
        swizzle: convert(imageAsset.swizzle)
    )
}

func convert(_ input: borrowing WebModel.UpdateTextureDescriptor) -> WKBridgeUpdateTexture? {
    guard let identifier = convert(input.identifier) else {
        return nil
    }
    var layout: [WKBridgeTextureLevelInfo] = []
    for level in input.layout {
        layout.append(
            WKBridgeTextureLevelInfo(
                dataOffset: level.dataOffset,
                byteCountPerRow: level.byteCountPerRow,
                byteCountPerImage: level.byteCountPerImage
            )
        )
    }
    return WKBridgeUpdateTexture(
        imageAsset: convert(input.imageAsset),
        identifier: identifier,
        hashString: input.hashString.description,
        layout: layout
    )
}

private func convert(_ constant: borrowing WebModel.ConstantContainer) -> WKBridgeConstantContainer {
    var values: [WKBridgeValueString] = []
    for index in 0..<WebModel.constantValueCount(constant) {
        if WebModel.constantValueIsString(constant, index) {
            values.append(WKBridgeValueString(string: WebModel.constantStringValue(constant, index).description))
        } else {
            values.append(WKBridgeValueString(number: NSNumber(value: WebModel.constantNumberValue(constant, index))))
        }
    }
    return WKBridgeConstantContainer(
        constant: convert(constant.constant),
        constantValues: values,
        name: constant.name.description,
        colorSpaceName: constant.colorSpaceName.value.map { $0.description }
    )
}

private func convert(_ inputOutputs: borrowing WebModel.VectorInputOutput) -> [WKBridgeInputOutput] {
    var result: [WKBridgeInputOutput] = []
    for io in inputOutputs {
        result.append(
            WKBridgeInputOutput(
                type: convert(io.type),
                name: io.name.description,
                semanticTypeName: io.semanticTypeName.value.map { $0.description },
                defaultValue: io.defaultValue.value.map { convert($0) }
            )
        )
    }
    return result
}

private func convert(_ node: borrowing WebModel.Node) -> WKBridgeNode {
    WKBridgeNode(
        bridgeNodeType: convert(node.bridgeNodeType),
        builtin: WKBridgeBuiltin(definition: node.builtin.definition.description, name: node.builtin.name.description),
        constant: convert(node.constant)
    )
}

private func convertStrings(_ strings: borrowing WebModel.VectorString) -> [String] {
    var result: [String] = []
    result.reserveCapacity(Int(strings.size()))
    for string in strings {
        result.append(string.description)
    }
    return result
}

private func convert(_ material: borrowing WebModel.MaterialGraph) -> WKBridgeMaterialGraph {
    var nodes: [WKBridgeNode] = []
    for node in material.nodes {
        nodes.append(convert(node))
    }
    var edges: [WKBridgeEdge] = []
    for edge in material.edges {
        edges.append(
            WKBridgeEdge(
                outputNode: edge.outputNode.description,
                outputPort: edge.outputPort.description,
                inputNode: edge.inputNode.description,
                inputPort: edge.inputPort.description
            )
        )
    }
    return WKBridgeMaterialGraph(
        graphName: material.graphName.description,
        nodes: nodes,
        edges: edges,
        arguments: convert(material.arguments),
        results: convert(material.results),
        inputs: convert(material.inputs),
        outputs: convert(material.outputs),
        primvarMappingPrimvarNames: convertStrings(material.primvarMappingPrimvarNames),
        primvarMappingTexcoordNames: convertStrings(material.primvarMappingTexcoordNames),
        functionConstantInputNames: convertStrings(material.functionConstantInputNames)
    )
}

func convert(_ input: borrowing WebModel.UpdateMaterialDescriptor) -> WKBridgeUpdateMaterial? {
    guard let identifier = convert(input.identifier) else {
        return nil
    }
    var portalContentTextureIdentifier: WKBridgeTypedResourceId?
    #if ENABLE_SPATIAL_PORTAL
    if let portalIdentifier = input.portalContentTextureIdentifier.value {
        guard let converted = convert(portalIdentifier) else {
            return nil
        }
        portalContentTextureIdentifier = converted
    }
    #endif
    return WKBridgeUpdateMaterial(
        materialGraph: convert(input.materialGraph),
        identifier: identifier,
        portalContentTextureIdentifier: portalContentTextureIdentifier
    )
}

#endif
