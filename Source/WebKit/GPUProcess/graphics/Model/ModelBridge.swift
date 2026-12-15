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

import Metal
import WebKit_Internal

#if ENABLE_GPU_PROCESS_MODEL && USE_APPLE_INTERNAL_SDK && canImport(RealityCoreDeformation, _version: 23.0.2) && canImport(ShaderGraph, _version: 159.0.3) && arch(arm64)
import RealityKit
import USDKit
import _USDKit_RealityKit
#endif

enum WKBridgeDataUpdateType: UInt8 {
    case initial
    case delta
}

// swift-format-ignore: AlwaysUseLowerCamelCase
enum WKBridgeVertexSemantic: UInt8 {
    case position
    case color
    case normal
    case tangent
    case bitangent
    case UV0
    case UV1
    case UV2
    case UV3
    case UV4
    case UV5
    case UV6
    case UV7
    case unspecified
}

enum WKBridgeSemantic: Int {
    case color
    case vector
    case scalar
    case unknown
}

enum WKBridgeDataType: Int {
    case bool
    case uchar
    case int
    case uint
    case int2
    case int3
    case int4
    case float
    case cgColor3
    case cgColor4
    case color3h
    case color4h
    case float2
    case float3
    case float4
    case half
    case half2
    case half3
    case half4
    case matrix2f
    case matrix3f
    case matrix4f
    case matrix2h
    case matrix3h
    case matrix4h
    case quat
    case surfaceShader
    case geometryModifier
    case postLightingShader
    case string
    case token
    case asset
}

enum WKBridgeConstant: Int {
    case bool
    case uchar
    case int
    case uint
    case half
    case float
    case timecode
    case string
    case token
    case asset
    case matrix2f
    case matrix3f
    case matrix4f
    case matrix2h
    case matrix3h
    case matrix4h
    case quatf
    case quath
    case float2
    case half2
    case int2
    case float3
    case half3
    case int3
    case float4
    case half4
    case int4

    // semantic types
    case point3f
    case point3h
    case normal3f
    case normal3h
    case vector3f
    case vector3h
    case cgColor3
    case cgColor4
    case texCoord2h
    case texCoord2f
    case texCoord3h
    case texCoord3f

    // USD/MaterialX native color types encoded as float components (not through CGColor).
    // color4f/color4h both encode as 4 floats; color3f/color3h both encode as 3 floats.
    case color4f
    case color4h
    case color3f
    case color3h
}

enum WKBridgeNodeType: Int {
    case builtin
    case constant
    case arguments
    case results
}

final class WKBridgeVertexAttributeFormat: Sendable {
    let semantic: WKBridgeVertexSemantic
    let format: MTLVertexFormat
    let layoutIndex: Int
    let offset: Int

    init(
        semantic: WKBridgeVertexSemantic,
        format: MTLVertexFormat,
        layoutIndex: Int,
        offset: Int
    ) {
        self.semantic = semantic
        self.format = format
        self.layoutIndex = layoutIndex
        self.offset = offset
    }
}

final class WKBridgeVertexLayout: Sendable {
    let bufferIndex: Int
    let bufferOffset: Int
    let bufferStride: Int
    let stepFunction: MTLVertexStepFunction
    let stepRate: Int

    init(
        bufferIndex: Int,
        bufferOffset: Int,
        bufferStride: Int,
        stepFunction: MTLVertexStepFunction,
        stepRate: Int
    ) {
        self.bufferIndex = bufferIndex
        self.bufferOffset = bufferOffset
        self.bufferStride = bufferStride
        self.stepFunction = stepFunction
        self.stepRate = stepRate
    }
}

final class WKBridgeMeshPart: Sendable {
    let indexOffset: Int
    let indexCount: Int
    let topology: MTLPrimitiveType
    let materialIndex: Int
    let boundsMin: simd_float3
    let boundsMax: simd_float3

    init(
        indexOffset: Int,
        indexCount: Int,
        topology: MTLPrimitiveType,
        materialIndex: Int,
        boundsMin: simd_float3,
        boundsMax: simd_float3
    ) {
        self.indexOffset = indexOffset
        self.indexCount = indexCount
        self.topology = topology
        self.materialIndex = materialIndex
        self.boundsMin = boundsMin
        self.boundsMax = boundsMax
    }
}

final class WKBridgeMeshDescriptor: Sendable {
    let vertexBufferCount: Int
    let vertexCapacity: Int
    let vertexAttributes: [WKBridgeVertexAttributeFormat]
    let vertexLayouts: [WKBridgeVertexLayout]
    let indexCapacity: Int
    let indexType: MTLIndexType

    init(
        vertexBufferCount: Int,
        vertexCapacity: Int,
        vertexAttributes: [WKBridgeVertexAttributeFormat],
        vertexLayouts: [WKBridgeVertexLayout],
        indexCapacity: Int,
        indexType: MTLIndexType
    ) {
        self.vertexBufferCount = vertexBufferCount
        self.vertexCapacity = vertexCapacity
        self.vertexAttributes = vertexAttributes
        self.vertexLayouts = vertexLayouts
        self.indexCapacity = indexCapacity
        self.indexType = indexType
    }
}

final class WKBridgeSkinningData: Sendable {
    let influencePerVertexCount: UInt8
    let jointTransformsData: Data?
    let inverseBindPosesData: Data?
    let influenceJointIndicesData: Data?
    let influenceWeightsData: Data?
    let geometryBindTransform: simd_float4x4
    let rootJointIndicesData: Data?

    init(
        influencePerVertexCount: UInt8,
        jointTransforms: Data?,
        inverseBindPoses: Data?,
        influenceJointIndices: Data?,
        influenceWeights: Data?,
        geometryBindTransform: simd_float4x4,
        rootJointIndices: Data?
    ) {
        self.influencePerVertexCount = influencePerVertexCount
        self.jointTransformsData = jointTransforms
        self.inverseBindPosesData = inverseBindPoses
        self.influenceJointIndicesData = influenceJointIndices
        self.influenceWeightsData = influenceWeights
        self.geometryBindTransform = geometryBindTransform
        self.rootJointIndicesData = rootJointIndices
    }
}

final class WKBridgeBlendShapeData: Sendable {
    let weightsData: Data
    let positionOffsetsData: [Data]
    let normalOffsetsData: [Data]

    init(
        weights: Data,
        positionOffsets: [Data],
        normalOffsets: [Data]
    ) {
        self.weightsData = weights
        self.positionOffsetsData = positionOffsets
        self.normalOffsetsData = normalOffsets
    }
}

final class WKBridgeRenormalizationData: Sendable {
    let vertexIndicesPerTriangleData: Data
    let vertexAdjacenciesData: Data
    let vertexAdjacencyEndIndicesData: Data

    init(
        vertexIndicesPerTriangle: Data,
        vertexAdjacencies: Data,
        vertexAdjacencyEndIndices: Data
    ) {
        self.vertexIndicesPerTriangleData = vertexIndicesPerTriangle
        self.vertexAdjacenciesData = vertexAdjacencies
        self.vertexAdjacencyEndIndicesData = vertexAdjacencyEndIndices
    }
}

final class WKBridgeDeformationData: Sendable {
    let skinningData: WKBridgeSkinningData?
    let blendShapeData: WKBridgeBlendShapeData?
    let renormalizationData: WKBridgeRenormalizationData?

    init(
        skinningData: WKBridgeSkinningData?,
        blendShapeData: WKBridgeBlendShapeData?,
        renormalizationData: WKBridgeRenormalizationData?
    ) {
        self.skinningData = skinningData
        self.blendShapeData = blendShapeData
        self.renormalizationData = renormalizationData
    }
}

final class WKBridgeTypedResourceId: Hashable, CustomStringConvertible, Sendable {
    let value: String
    let path: String
    let cachedHashValue: Int

    init(
        value: UUID,
        path: String,
        hashValue: Int
    ) {
        self.value = value.uuidString
        self.path = path
        self.cachedHashValue = hashValue
    }

    func hash(into hasher: inout Swift.Hasher) {
        hasher.combine(cachedHashValue)
    }

    static func == (lhs: WKBridgeTypedResourceId, rhs: WKBridgeTypedResourceId) -> Bool {
        lhs.cachedHashValue == rhs.cachedHashValue
    }

    var description: Swift.String {
        path + "@" + value
    }
}

final class WKBridgeRemovals: Sendable {
    let meshRemovals: [WKBridgeTypedResourceId]
    let materialRemovals: [WKBridgeTypedResourceId]
    let textureRemovals: [WKBridgeTypedResourceId]

    func isEmpty() -> Bool {
        meshRemovals.isEmpty && materialRemovals.isEmpty && textureRemovals.isEmpty
    }

    init(
        meshRemovals: [WKBridgeTypedResourceId],
        materialRemovals: [WKBridgeTypedResourceId],
        textureRemovals: [WKBridgeTypedResourceId]
    ) {
        self.meshRemovals = meshRemovals
        self.materialRemovals = materialRemovals
        self.textureRemovals = textureRemovals
    }
}

final class WKBridgeUpdateMesh: Sendable {
    let identifier: WKBridgeTypedResourceId
    let updateType: WKBridgeDataUpdateType
    let descriptor: WKBridgeMeshDescriptor?
    let parts: [WKBridgeMeshPart]
    let indexData: Data?
    let vertexData: [Data]
    let instanceTransformsData: Data? // [float4x4]
    let instanceTransformsCount: Int
    let assignedMaterials: [WKBridgeTypedResourceId]
    let deformationData: WKBridgeDeformationData?

    init(
        identifier: WKBridgeTypedResourceId,
        updateType: WKBridgeDataUpdateType,
        descriptor: WKBridgeMeshDescriptor?,
        parts: [WKBridgeMeshPart],
        indexData: Data?,
        vertexData: [Data],
        instanceTransforms: Data?,
        instanceTransformsCount: Int,
        assignedMaterials: [WKBridgeTypedResourceId],
        deformationData: WKBridgeDeformationData?
    ) {
        self.identifier = identifier
        self.updateType = updateType
        self.descriptor = descriptor
        self.parts = parts
        self.indexData = indexData
        self.vertexData = vertexData
        self.instanceTransformsData = instanceTransforms
        self.instanceTransformsCount = instanceTransformsCount
        self.assignedMaterials = assignedMaterials
        self.deformationData = deformationData
    }
}

#if ENABLE_GPU_PROCESS_MODEL && USE_APPLE_INTERNAL_SDK && canImport(RealityCoreDeformation, _version: 23.0.2) && canImport(ShaderGraph, _version: 159.0.3) && arch(arm64)
func decodeValues<T>(from data: Data) -> [T] where T: BitwiseCopyable {
    let stride = MemoryLayout<T>.stride
    guard !data.isEmpty, data.count % stride == 0 else { return [] }
    // rdar://164559261 - this is needed because there is no way to represnt an NSArray of
    // primitive types in Objective-C
    return unsafe data.withUnsafeBytes { unsafe Array(unsafe $0.bindMemory(to: T.self)) }
}

extension WKBridgeBlendShapeData {
    var weights: [Float] {
        decodeValues(from: weightsData)
    }

    var positionOffsets: [[SIMD3<Float>]] {
        positionOffsetsData.enumerated()
            .compactMap { index, data in
                let values: [SIMD3<Float>] = decodeValues(from: data)
                if values.isEmpty && data.count > 0 {
                    assertionFailure(
                        "positionOffsets[\(index)] data size (\(data.count)) is not a multiple of SIMD3<Float> stride (\(MemoryLayout<SIMD3<Float>>.stride))"
                    )
                    return nil
                }
                return values
            }
    }

    var normalOffsets: [[SIMD3<Float>]] {
        normalOffsetsData.enumerated()
            .compactMap { index, data in
                let values: [SIMD3<Float>] = decodeValues(from: data)
                if values.isEmpty && data.count > 0 {
                    assertionFailure(
                        "normalOffsets[\(index)] data size (\(data.count)) is not a multiple of SIMD3<Float> stride (\(MemoryLayout<SIMD3<Float>>.stride))"
                    )
                    return nil
                }
                return values
            }
    }
}

extension WKBridgeRenormalizationData {
    var vertexIndicesPerTriangle: [UInt32] { decodeValues(from: vertexIndicesPerTriangleData) }
    var vertexAdjacencies: [UInt32] { decodeValues(from: vertexAdjacenciesData) }
    var vertexAdjacencyEndIndices: [UInt32] { decodeValues(from: vertexAdjacencyEndIndicesData) }
}

extension WKBridgeUpdateMesh {
    var instanceTransforms: [simd_float4x4] {
        guard let data = instanceTransformsData, instanceTransformsCount > 0 else {
            return []
        }

        let expectedSize = MemoryLayout<simd_float4x4>.stride * instanceTransformsCount

        guard data.count >= expectedSize else {
            assertionFailure("instanceTransforms data size (\(data.count)) is less than expected (\(expectedSize))")
            return []
        }

        return decodeValues(from: data.prefix(expectedSize))
    }
}
#endif

final class WKBridgeImageAsset: Sendable {
    let data: Data?
    let width: Int
    let height: Int
    let depth: Int
    let textureType: MTLTextureType
    let pixelFormat: MTLPixelFormat
    let mipmapLevelCount: Int
    let arrayLength: Int
    let textureUsage: MTLTextureUsage
    let swizzle: MTLTextureSwizzleChannels

    init(
        data: Data?,
        width: Int,
        height: Int,
        depth: Int,
        textureType: MTLTextureType,
        pixelFormat: MTLPixelFormat,
        mipmapLevelCount: Int,
        arrayLength: Int,
        textureUsage: MTLTextureUsage,
        swizzle: MTLTextureSwizzleChannels
    ) {
        self.data = data
        self.width = width
        self.height = height
        self.depth = depth
        self.textureType = textureType
        self.pixelFormat = pixelFormat
        self.mipmapLevelCount = mipmapLevelCount
        self.arrayLength = arrayLength
        self.textureUsage = textureUsage
        self.swizzle = swizzle
    }
}

final class WKBridgeTextureLevelInfo: Sendable {
    let dataOffset: Int
    let byteCountPerRow: Int
    let byteCountPerImage: Int

    init(
        dataOffset: Int,
        byteCountPerRow: Int,
        byteCountPerImage: Int
    ) {
        self.dataOffset = dataOffset
        self.byteCountPerRow = byteCountPerRow
        self.byteCountPerImage = byteCountPerImage
    }
}

final class WKBridgeUpdateTexture: Sendable {
    let imageAsset: WKBridgeImageAsset
    let identifier: WKBridgeTypedResourceId
    let hashString: String
    let layout: [WKBridgeTextureLevelInfo]

    init(
        imageAsset: WKBridgeImageAsset,
        identifier: WKBridgeTypedResourceId,
        hashString: String,
        layout: [WKBridgeTextureLevelInfo]
    ) {
        self.imageAsset = imageAsset
        self.identifier = identifier
        self.hashString = hashString
        self.layout = layout
    }
}

final class WKBridgeUpdateMaterial: Sendable {
    let materialGraph: WKBridgeMaterialGraph?
    let identifier: WKBridgeTypedResourceId
    let portalContentTextureIdentifier: WKBridgeTypedResourceId?

    init(
        materialGraph: WKBridgeMaterialGraph?,
        identifier: WKBridgeTypedResourceId,
        portalContentTextureIdentifier: WKBridgeTypedResourceId?,
    ) {
        self.materialGraph = materialGraph
        self.identifier = identifier
        self.portalContentTextureIdentifier = portalContentTextureIdentifier
    }
}

final class WKBridgeInputOutput: Sendable {
    let type: WKBridgeDataType
    let name: String
    let semanticTypeName: String?
    let defaultValue: WKBridgeConstantContainer?

    init(
        type: WKBridgeDataType,
        name: String,
        semanticTypeName: String?,
        defaultValue: WKBridgeConstantContainer?
    ) {
        self.type = type
        self.name = name
        self.semanticTypeName = semanticTypeName
        self.defaultValue = defaultValue
    }
}

final class WKBridgeConstantContainer: Sendable {
    let constant: WKBridgeConstant
    let constantValues: [WKBridgeValueString]
    let name: String
    let colorSpaceName: String?

    init(
        constant: WKBridgeConstant,
        constantValues: [WKBridgeValueString],
        name: String,
        colorSpaceName: String?
    ) {
        self.constant = constant
        self.constantValues = constantValues
        self.name = name
        self.colorSpaceName = colorSpaceName
    }
}

final class WKBridgeBuiltin: Sendable {
    let definition: String
    let name: String

    init(
        definition: String,
        name: String
    ) {
        self.definition = definition
        self.name = name
    }
}

final class WKBridgeEdge: Sendable {
    let outputNode: String
    let outputPort: String
    let inputNode: String
    let inputPort: String

    init(
        outputNode: String,
        outputPort: String,
        inputNode: String,
        inputPort: String
    ) {
        self.outputNode = outputNode
        self.outputPort = outputPort
        self.inputNode = inputNode
        self.inputPort = inputPort
    }
}

final class WKBridgeValueString: Sendable {
    let number: NSNumber
    let string: String
    let isString: Bool

    init(
        string: String
    ) {
        self.number = NSNumber(value: 0)
        self.string = string
        self.isString = true
    }

    init(
        number: NSNumber
    ) {
        self.number = number
        self.string = ""
        self.isString = false
    }
}

final class WKBridgeNode: Sendable {
    let bridgeNodeType: WKBridgeNodeType
    let builtin: WKBridgeBuiltin?
    let constant: WKBridgeConstantContainer?

    init(
        bridgeNodeType: WKBridgeNodeType,
        builtin: WKBridgeBuiltin,
        constant: WKBridgeConstantContainer
    ) {
        self.bridgeNodeType = bridgeNodeType
        self.builtin = builtin
        self.constant = constant
    }
}

final class WKBridgeMaterialGraph: Sendable {
    let graphName: String
    let nodes: [WKBridgeNode]
    let edges: [WKBridgeEdge]
    let arguments: WKBridgeNode
    let results: WKBridgeNode
    let inputs: [WKBridgeInputOutput]
    let outputs: [WKBridgeInputOutput]
    let primvarMappingPrimvarNames: [String]
    let primvarMappingTexcoordNames: [String]
    let functionConstantInputNames: [String]

    init(
        graphName: String = "",
        nodes: [WKBridgeNode],
        edges: [WKBridgeEdge],
        arguments: WKBridgeNode,
        results: WKBridgeNode,
        inputs: [WKBridgeInputOutput],
        outputs: [WKBridgeInputOutput],
        primvarMappingPrimvarNames: [String] = [],
        primvarMappingTexcoordNames: [String] = [],
        functionConstantInputNames: [String] = []
    ) {
        self.graphName = graphName
        self.nodes = nodes
        self.edges = edges
        self.arguments = arguments
        self.results = results
        self.inputs = inputs
        self.outputs = outputs
        self.primvarMappingPrimvarNames = primvarMappingPrimvarNames
        self.primvarMappingTexcoordNames = primvarMappingTexcoordNames
        self.functionConstantInputNames = functionConstantInputNames
    }
}

#if ENABLE_GPU_PROCESS_MODEL && USE_APPLE_INTERNAL_SDK && canImport(RealityCoreDeformation, _version: 23.0.2) && canImport(ShaderGraph, _version: 159.0.3) && arch(arm64)

func toData<T>(_ input: [T]) -> Data {
    // rdar://164559261 - this is needed because there is no way to represnt an NSArray of
    // primitive types in Objective-C
    #if compiler(>=6.4)
    // Safety: the bytes are copied into the Data inside the closure, so none outlive the array.
    input.withUnsafeBytes { unsafe Data($0) }
    #else
    // Safety: the bytes are copied into the Data inside the closure, so none outlive the array.
    unsafe input.withUnsafeBytes { unsafe Data($0) }
    #endif
}

func toDataArray<T>(_ input: [[T]]) -> [Data] {
    input.map { toData($0) }
}

private func convertSemantic(_ semantic: LowLevelMesh.VertexSemantic) -> WKBridgeVertexSemantic {
    switch semantic {
    case .position: .position
    case .color: .color
    case .normal: .normal
    case .tangent: .tangent
    case .bitangent: .bitangent
    case .uv0: .UV0
    case .uv1: .UV1
    case .uv2: .UV2
    case .uv3: .UV3
    case .uv4: .UV4
    case .uv5: .UV5
    case .uv6: .UV6
    case .uv7: .UV7
    default: .unspecified
    }
}

private func webAttributesFromAttributes(_ attributes: [LowLevelMesh.Attribute]) -> [WKBridgeVertexAttributeFormat] {
    attributes.map({ a in
        WKBridgeVertexAttributeFormat(
            semantic: convertSemantic(a.semantic),
            format: a.format,
            layoutIndex: a.layoutIndex,
            offset: a.offset
        )
    })
}

private func webLayoutsFromLayouts(_ attributes: [LowLevelMesh.Layout]) -> [WKBridgeVertexLayout] {
    attributes.map({ a in
        WKBridgeVertexLayout(
            bufferIndex: a.bufferIndex,
            bufferOffset: a.bufferOffset,
            bufferStride: a.bufferStride,
            stepFunction: a.stepFunction,
            stepRate: a.stepRate
        )
    })
}

extension WKBridgeMeshDescriptor {
    convenience init(request: LowLevelMesh.Descriptor) {
        self.init(
            vertexBufferCount: request.vertexBufferCount,
            vertexCapacity: request.vertexCapacity,
            vertexAttributes: webAttributesFromAttributes(request.vertexAttributes),
            vertexLayouts: webLayoutsFromLayouts(request.vertexLayouts),
            indexCapacity: request.indexCapacity,
            indexType: request.indexType
        )
    }
}
extension WKBridgeSkinningData {
    var jointTransforms: [simd_float4x4] { jointTransformsData.map { decodeValues(from: $0) } ?? [] }
    var inverseBindPoses: [simd_float4x4] { inverseBindPosesData.map { decodeValues(from: $0) } ?? [] }
    var influenceJointIndices: [UInt32] { influenceJointIndicesData.map { decodeValues(from: $0) } ?? [] }
    var influenceWeights: [Float] { influenceWeightsData.map { decodeValues(from: $0) } ?? [] }
    var rootJointIndices: [UInt32] { rootJointIndicesData.map { decodeValues(from: $0) } ?? [] }
}
extension WKBridgeDeformationData {
    convenience init?(_ request: USDPlayer.DeformationData?, rootJointIndices: [UInt32] = []) {
        guard let request else {
            return nil
        }

        let skinning = request.skinning.map {
            WKBridgeSkinningData(
                influencePerVertexCount: $0.influencePerVertexCount,
                jointTransforms: toData($0.jointTransforms),
                inverseBindPoses: toData($0.inverseBindPoses),
                influenceJointIndices: toData($0.influenceJointIndices),
                influenceWeights: toData($0.influenceWeights),
                geometryBindTransform: $0.geometryBindTransform,
                rootJointIndices: rootJointIndices.isEmpty ? nil : toData(rootJointIndices)
            )
        }
        let blendShape = request.blendShapes.map {
            WKBridgeBlendShapeData(
                weights: toData($0.weights),
                positionOffsets: toDataArray($0.positionOffsets),
                normalOffsets: []
            )
        }
        let renormalization = request.renormalization.map {
            WKBridgeRenormalizationData(
                vertexIndicesPerTriangle: toData($0.vertexIndicesPerTriangle),
                vertexAdjacencies: toData($0.vertexAdjacencies),
                vertexAdjacencyEndIndices: toData($0.vertexAdjacencyEndIndices)
            )
        }
        self.init(
            skinningData: skinning,
            blendShapeData: blendShape,
            renormalizationData: renormalization
        )
    }
}
extension WKBridgeImageAsset {
    convenience init(_ asset: LowLevelTexture.Descriptor, data: Data) {
        self.init(
            data: data,
            width: asset.width,
            height: asset.height,
            depth: asset.depth,
            textureType: asset.textureType,
            pixelFormat: asset.pixelFormat,
            mipmapLevelCount: asset.mipmapLevelCount,
            arrayLength: asset.arrayLength,
            textureUsage: asset.textureUsage,
            swizzle: asset.swizzle
        )
    }
}

#endif
