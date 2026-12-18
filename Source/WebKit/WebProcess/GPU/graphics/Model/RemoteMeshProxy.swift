// swift-format-ignore-file: AllPublicDeclarationsHaveDocumentation
// Copyright (C) 2025-2026 Apple Inc. All rights reserved.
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

#if ENABLE_GPU_PROCESS && ENABLE_GPU_PROCESS_WEBGPU_SWIFT

internal import CxxStdlib
internal import Darwin
internal import simd
internal import WebKit_Internal
internal import WebCore_Private
internal import wtf

#if ENABLE_GPU_PROCESS_MODEL
private let tolerance: Float = 1e-5

private func areSameSignAndAlmostEqual(_ a: Float, _ b: Float) -> Bool {
    if a * b < 0 {
        return false
    }

    let absA = abs(a)
    let absB = abs(b)
    return abs(absA - absB) < tolerance * min(absA, absB)
}

private func makeTransformMatrix(_ translation: simd_float3, _ scale: simd_float3, _ rotation: simd_float3x3) -> simd_float4x4 {
    simd_float4x4(
        columns: (
            simd_float4(rotation.columns.0 * scale[0], 0),
            simd_float4(rotation.columns.1 * scale[1], 0),
            simd_float4(rotation.columns.2 * scale[2], 0),
            simd_float4(translation, 1)
        )
    )
}

private func rootSkinMatrices(_ descriptor: borrowing WebModel.UpdateMeshDescriptor) -> [simd_float4x4] {
    let skinningData: Span<WebModel.SkinningData> = descriptor.skinningDataSpan()
    guard !skinningData.isEmpty, !skinningData[0].jointTransforms.isEmpty() else {
        return [matrix_identity_float4x4]
    }
    return rootSkinMatrices(skinningData[0])
}

private func rootSkinMatrices(_ skinning: borrowing WebModel.SkinningData) -> [simd_float4x4] {
    let geomBind = skinning.geometryBindTransform.v
    let rootIndices: Span<UInt32> = skinning.rootJointIndices.span()
    let jointTransforms: Span<WebModel.Float4x4> = skinning.jointTransforms.span()
    let inverseBindPoses: Span<WebModel.Float4x4> = skinning.inverseBindPoses.span()
    let hasRootIndices = !rootIndices.isEmpty
    let iterCount = hasRootIndices ? rootIndices.count : 1
    var result: [simd_float4x4] = []
    result.reserveCapacity(iterCount)
    for r in 0..<iterCount {
        let rootIdx = hasRootIndices ? Int(rootIndices[r]) : 0
        if rootIdx >= jointTransforms.count {
            continue
        }
        let invBind =
            rootIdx < inverseBindPoses.count ? inverseBindPoses[rootIdx].v : matrix_identity_float4x4
        result.append(simd_mul(simd_mul(jointTransforms[rootIdx].v, invBind), geomBind))
    }
    return result
}

private func computeMinAndMaxCorners(_ descriptor: borrowing WebModel.UpdateMeshDescriptor) -> (simd_float4, simd_float4) {
    var minCorner4 = simd_float4(.greatestFiniteMagnitude, .greatestFiniteMagnitude, .greatestFiniteMagnitude, 1)
    var maxCorner4 = simd_float4(-.greatestFiniteMagnitude, -.greatestFiniteMagnitude, -.greatestFiniteMagnitude, 1)

    let parts: Span<WebModel.MeshPart> = descriptor.parts.span()
    if parts.isEmpty {
        return (minCorner4, maxCorner4)
    }
    let skinMatrices = rootSkinMatrices(descriptor)
    let instanceTransforms: Span<WebModel.Float4x4> = descriptor.instanceTransforms.span()

    for p in parts.indices {
        // The 8 corners of the axis-aligned bounding box.
        let boundsMin = parts[p].boundsMin
        let boundsMax = parts[p].boundsMax
        let corners: InlineArray<8, simd_float3> = [
            simd_float3(boundsMin.x, boundsMin.y, boundsMin.z),
            simd_float3(boundsMax.x, boundsMin.y, boundsMin.z),
            simd_float3(boundsMin.x, boundsMax.y, boundsMin.z),
            simd_float3(boundsMax.x, boundsMax.y, boundsMin.z),
            simd_float3(boundsMin.x, boundsMin.y, boundsMax.z),
            simd_float3(boundsMax.x, boundsMin.y, boundsMax.z),
            simd_float3(boundsMin.x, boundsMax.y, boundsMax.z),
            simd_float3(boundsMax.x, boundsMax.y, boundsMax.z),
        ]

        for t in instanceTransforms.indices {
            let transform = instanceTransforms[t].v
            for skinMatrix in skinMatrices {
                let worldTransform = simd_mul(transform, skinMatrix)
                for j in corners.indices {
                    let transformedCorner = simd_mul(worldTransform, simd_float4(corners[j], 1))
                    minCorner4 = simd_min(transformedCorner, minCorner4)
                    maxCorner4 = simd_max(transformedCorner, maxCorner4)
                }
            }
        }
    }

    return (minCorner4, maxCorner4)
}

// FIXME: A span of a function's own borrowed parameter cannot outlive its statement.
private func growBounds(_ bounds: inout WebKit.RemoteMeshProxy.ModelBounds, _ descriptorArray: borrowing WebKit.VectorUpdateMeshDescriptor)
{
    let descriptors: Span<WebModel.UpdateMeshDescriptor> = descriptorArray.span()
    for i in descriptors.indices {
        let (minCorner, maxCorner) = computeMinAndMaxCorners(descriptors[i])
        bounds.minCorner = simd_min(bounds.minCorner, minCorner)
        bounds.maxCorner = simd_max(bounds.maxCorner, maxCorner)
    }
}

private let kCSSPixelsPerMeter = Float(WebCore.CSS.pixelsPerCm * 100)

#if ENABLE_SPATIAL_PORTAL
private enum TranslationUnits {
    case rendering
    case reporting
}

private func applyContentTransform(
    _ portalTransform: borrowing WebCore.UsedPortalTransform,
    _ fittedTransform: simd_float4x4,
    _ translationUnits: TranslationUnits
) -> simd_float4x4 {
    if !portalTransform.hasContentTransform() {
        return fittedTransform
    }

    let beforeAuto = WebKit.RemoteMeshProxy.matrixOf(portalTransform.transformBeforeAuto)
    var afterAuto = WebKit.RemoteMeshProxy.matrixOf(portalTransform.transformAfterAuto)

    let enclosing = simd_mul(fittedTransform, beforeAuto)
    let enclosingLinear = simd_matrix(
        simd_make_float3(enclosing.columns.0),
        simd_make_float3(enclosing.columns.1),
        simd_make_float3(enclosing.columns.2)
    )

    let cssPixelsPerUnit: Float = translationUnits == .rendering ? kCSSPixelsPerMeter : 1
    let translation = simd_mul(simd_inverse(enclosingLinear), simd_make_float3(afterAuto.columns.3) / cssPixelsPerUnit)
    if translation.x.isFinite && translation.y.isFinite && translation.z.isFinite {
        afterAuto.columns.3 = simd_float4(translation, afterAuto.columns.3.w)
    }

    return simd_mul(fittedTransform, simd_mul(beforeAuto, afterAuto))
}

#if WTF_PLATFORM_COCOA
private enum PortalChildQuadResource: UInt64 {
    case mesh = 1
    case material = 2
    case texture = 3
}

private func paddedHex(_ value: UInt64, _ minimumDigits: Int) -> Swift.String {
    let digits = Swift.String(value, radix: 16, uppercase: true)
    return Swift.String(repeating: "0", count: max(0, minimumDigits - digits.count)) + digits
}

private func portalChildQuadResourceID(_ nodeID: WebCore.NodeIdentifier, _ resource: PortalChildQuadResource) -> WebModel.TypedResourceId {
    let raw = nodeID.toUInt64()
    let resourceValue = resource.rawValue

    var identifier = WebModel.TypedResourceId()
    identifier.value = WTF.String(
        "50524C51-" + paddedHex(resourceValue, 4) + "-4000-" + paddedHex(raw >> 48, 4) + "-" + paddedHex(raw & 0xFFFF_FFFF_FFFF, 12)
    )
    identifier.path = WTF.String("/\(WKBridgePortalChildQuadGraphName)/\(raw)/\(resourceValue)")
    identifier.hashValue = Int64(bitPattern: 0x5052_4C51_0000_0000 ^ (raw &* 4 &+ resourceValue))
    return identifier
}

private func portalChildQuadMaterialUpdate(
    _ materialID: consuming WebModel.TypedResourceId,
    _ textureID: consuming WebModel.TypedResourceId
) -> WebModel.UpdateMaterialDescriptor {
    var graph = WebModel.MaterialGraph()
    graph.graphName = WTF.String(WKBridgePortalChildQuadGraphName)
    var update = WebModel.UpdateMaterialDescriptor()
    update.materialGraph = graph
    update.identifier = materialID
    update.portalContentTextureIdentifier = .init(textureID)
    return update
}

private func portalChildQuadMeshUpdate(
    _ meshID: consuming WebModel.TypedResourceId,
    _ materialID: consuming WebModel.TypedResourceId
) -> WebModel.UpdateMeshDescriptor {
    let vertices: [Float] = [
        -0.5, -0.5, 0, 0, 0, 1, 0, 1,
        0.5, -0.5, 0, 0, 0, 1, 1, 1,
        0.5, 0.5, 0, 0, 0, 1, 1, 0,
        -0.5, 0.5, 0, 0, 0, 1, 0, 0,
    ]
    let indices: [UInt16] = [0, 1, 2, 0, 2, 3, 0, 2, 1, 0, 3, 2]

    var descriptor = WebModel.MeshDescriptor()
    descriptor.vertexBufferCount = 1
    descriptor.vertexCapacity = 4
    descriptor.vertexAttributes.append(
        consuming: WebModel.VertexAttributeFormat(semantic: .Position, format: .Float32x3, layoutIndex: 0, offset: 0)
    )
    descriptor.vertexAttributes.append(
        consuming: WebModel.VertexAttributeFormat(semantic: .Normal, format: .Float32x3, layoutIndex: 0, offset: 12)
    )
    descriptor.vertexAttributes.append(
        consuming: WebModel.VertexAttributeFormat(semantic: .UV0, format: .Float32x2, layoutIndex: 0, offset: 24)
    )
    descriptor.vertexLayouts.append(
        consuming: WebModel.VertexLayout(bufferIndex: 0, bufferOffset: 0, bufferStride: 32, stepFunction: .PerVertex, stepRate: 1)
    )
    descriptor.indexCapacity = 12
    descriptor.indexType = .UInt16

    var update = WebModel.UpdateMeshDescriptor()
    update.identifier = meshID
    update.updateType = 0
    update.descriptor = descriptor
    update.parts.append(
        consuming: WebModel.MeshPart(
            indexOffset: 0,
            indexCount: 12,
            topology: .TriangleList,
            materialIndex: 0,
            boundsMin: WebModel.Float3(-0.5, -0.5, -0.01, 0),
            boundsMax: WebModel.Float3(0.5, 0.5, 0.01, 0)
        )
    )
    update.indexData = WebModel.makeByteVector(Data(copying: indices.span.bytes))
    update.vertexData.append(consuming: WebModel.makeByteVector(Data(copying: vertices.span.bytes)))
    update.transform = WebModel.Float4x4(matrix_identity_float4x4)
    update.instanceTransforms.append(consuming: WebModel.Float4x4(matrix_identity_float4x4))
    update.assignedMaterials.append(consuming: materialID)
    return update
}
#endif
#endif

private func buildRotation(_ azimuth: Float, _ elevation: Float) -> simd_float4x4 {
    let cosAz = cos(azimuth)
    let sinAz = sin(azimuth)
    let cosEl = cos(elevation)
    let sinEl = sin(elevation)

    return simd_float4x4(
        columns: (
            simd_float4(cosAz, sinAz * sinEl, sinAz * cosEl, 0),
            simd_float4(0, cosEl, -sinEl, 0),
            simd_float4(-sinAz, cosAz * sinEl, cosAz * cosEl, 0),
            simd_float4(0, 0, 0, 1)
        )
    )
}
#endif

#if WTF_PLATFORM_COCOA
private func makeCenterAndExtents(_ minCorner: simd_float4, _ maxCorner: simd_float4) -> WebKit.MeshCenterAndExtents {
    let center = 0.5 * (minCorner + maxCorner)
    let extents = maxCorner - minCorner
    return WebKit.MeshCenterAndExtents(first: center, second: extents)
}
#endif

extension WebKit.RemoteMeshProxy {
    @cxx
    @implementation
    public override func updateModel(_ nodeID: WebCore.NodeIdentifier, _ descriptorArray: WebKit.VectorUpdateMeshDescriptor) {
        #if ENABLE_GPU_PROCESS_MODEL
        var needBoundingBoxUpdate = false

        var bounds = addModelBounds(nodeID)
        if bounds.boundsAreEmpty() {
            growBounds(&bounds, descriptorArray)
            setModelBounds(nodeID, bounds)
            needBoundingBoxUpdate = !bounds.boundsAreEmpty()
        }

        _ = Messages.RemoteMesh.sendUpdateModel(streamClientConnection(), m_backing, nodeID, descriptorArray)

        if needBoundingBoxUpdate {
            computeTransform()
        }
        #endif
    }

    @cxx
    @implementation
    public override func setLabelInternal(_ label: WTF.String) {
        #if ENABLE_GPU_PROCESS_MODEL
        _ = Messages.RemoteMesh.sendSetLabel(streamClientConnection(), m_backing, label)
        #endif
    }

    #if WTF_PLATFORM_COCOA
    @cxx
    @implementation
    public override func centerAndExtents(_ nodeID: WebCore.NodeIdentifier) -> WebKit.OptionalMeshCenterAndExtents {
        let bounds = m_modelBounds.get(nodeID)
        if bounds.boundsAreEmpty() {
            return .init()
        }

        return .init(makeCenterAndExtents(bounds.minCorner, bounds.maxCorner))
    }

    @cxx
    @implementation
    public override func removeModel(_ nodeID: WebCore.NodeIdentifier) {
        #if ENABLE_GPU_PROCESS_MODEL
        _ = Messages.RemoteMesh.sendRemoveModel(streamClientConnection(), m_backing, nodeID)
        #endif

        if !m_modelBounds.remove(nodeID) {
            return
        }

        #if ENABLE_GPU_PROCESS_MODEL
        computeTransform()
        #endif
    }
    #endif

    @cxx
    @implementation
    public override func setEntityTransform(_ transform: WebModel.Float4x4) {
        #if ENABLE_GPU_PROCESS_MODEL
        m_entityTransformSetByScript = true
        m_transform = .init(transform)
        m_computedTransform = .init(transform)
        setEntityTransformInternal(transform)
        #endif
    }

    @cxx
    @implementation
    public func setEntityTransformInternal(_ transform: WebModel.Float4x4) {
        #if ENABLE_GPU_PROCESS_MODEL
        #if ENABLE_SPATIAL_PORTAL
        m_sentEntityTransform = .init(transform)
        #endif
        _ = Messages.RemoteMesh.sendUpdateTransform(streamClientConnection(), m_backing, transform)
        #endif
    }

    @cxx
    @implementation
    public override func play(_ playing: Bool) {
        #if ENABLE_GPU_PROCESS_MODEL
        _ = Messages.RemoteMesh.sendPlay(streamClientConnection(), m_backing, playing)
        #endif
    }

    #if ENABLE_SPATIAL_PORTAL
    @cxx
    @implementation
    public override func setDefaultEnvironmentMap() {
        #if ENABLE_GPU_PROCESS_MODEL
        _ = Messages.RemoteMesh.sendSetDefaultEnvironmentMap(streamClientConnection(), m_backing)
        #endif
    }

    @cxx
    @implementation
    public override func removeEnvironmentMap() {
        #if ENABLE_GPU_PROCESS_MODEL
        _ = Messages.RemoteMesh.sendRemoveEnvironmentMap(streamClientConnection(), m_backing)
        #endif
    }
    #endif

    @cxx
    @implementation
    public override func updateContentsHeadroom(_ headroom: Float) {
        #if ENABLE_GPU_PROCESS_MODEL
        _ = Messages.RemoteMesh.sendUpdateContentsHeadroom(streamClientConnection(), m_backing, headroom)
        #endif
    }

    #if WTF_PLATFORM_COCOA
    @cxx
    @implementation
    public override func paintCurrentFrameToImageBuffer(_ imageBufferIdentifier: WebCore.RenderingResourceIdentifier, _ bufferIndex: UInt32)
    {
        #if ENABLE_GPU_PROCESS_MODEL
        _ = Messages.RemoteMesh.sendPaintCurrentFrameToImageBuffer(streamClientConnection(), m_backing, imageBufferIdentifier, bufferIndex)
        #endif
    }

    @cxx
    @implementation
    public override func entityTransform() -> WebKit.OptionalFloat4x4 {
        m_computedTransform
    }
    #endif

    @cxx
    @implementation
    public override func setFOV(_ fovY: Float) {
        #if ENABLE_GPU_PROCESS_MODEL
        _ = Messages.RemoteMesh.sendSetFOV(streamClientConnection(), m_backing, fovY)
        #endif
    }

    @cxx
    @implementation
    public static func supportsTransform(_ transformationMatrix: WebCore.TransformationMatrix) -> Bool {
        #if ENABLE_GPU_PROCESS_MODEL
        let matrix = matrixOf(transformationMatrix)

        let upperLeft = simd_float3x3(
            simd_make_float3(matrix.columns.0),
            simd_make_float3(matrix.columns.1),
            simd_make_float3(matrix.columns.2)
        )

        let scale = simd_float3(simd_length(upperLeft.columns.0), simd_length(upperLeft.columns.1), simd_length(upperLeft.columns.2))

        if !areSameSignAndAlmostEqual(simd_reduce_max(scale), simd_reduce_min(scale)) {
            return false
        }

        let rotation = simd_float3x3(upperLeft.columns.0 / scale[0], upperLeft.columns.1 / scale[1], upperLeft.columns.2 / scale[2])

        let translation = simd_make_float3(matrix.columns.3)
        let noShearMatrix = makeTransformMatrix(translation, scale, rotation)
        return simd_almost_equal_elements(matrix, noShearMatrix, tolerance)
        #else
        return false
        #endif
    }

    @cxx
    @implementation
    public override func setScale(_ scale: Float) {
        #if ENABLE_GPU_PROCESS_MODEL
        var transform = matrix_identity_float4x4
        if let existing = Optional(fromCxx: m_transform) {
            transform = existing.v
        } else {
            m_transform = .init(WebModel.Float4x4(transform))
        }
        transform.columns.0 = simd_normalize(transform.columns.0) * scale
        transform.columns.1 = simd_normalize(transform.columns.1) * scale
        transform.columns.2 = simd_normalize(transform.columns.2) * scale

        self.setEntityTransform(WebModel.Float4x4(transform))
        #endif
    }

    @cxx
    @implementation
    public override func setViewportSize(_ width: Float, _ height: Float) {
        #if ENABLE_GPU_PROCESS_MODEL
        m_viewportWidth = width
        m_viewportHeight = height
        computeTransform()
        #endif
    }

    // ENABLE(MODEL_ELEMENT_STAGE_MODE): generate-platform-args passes Swift only macros that are 1 or name another macro.
    #if ENABLE_MODEL_PROCESS || ENABLE_GPU_PROCESS_MODEL
    @cxx
    @implementation
    public override func setStageMode(_ stageMode: WebCore.StageModeOperation) {
        #if ENABLE_GPU_PROCESS_MODEL
        let previousStageMode = m_stageMode
        m_stageMode = stageMode
        if m_stageMode == .Orbit {
            m_entityTransformSetByScript = false
        }
        let returningToNoneFromOrbit = m_stageMode == .None && previousStageMode != .None

        #if ENABLE_SPATIAL_PORTAL
        if m_portalTransform.hasValue && returningToNoneFromOrbit {
            m_transform = .init()
            computeTransform()
            return
        }
        #endif

        if !returningToNoneFromOrbit {
            computeTransform()
        }
        #endif
    }
    #endif

    #if ENABLE_GPU_PROCESS_MODEL
    @cxx
    @implementation
    public func computeTransform() {
        if m_entityTransformSetByScript {
            return
        }

        // Fixed camera distance matching the ModelRenderer
        let kCameraDistance: Float = 0.5

        #if ENABLE_SPATIAL_PORTAL
        let portalTransform = Optional(fromCxx: m_portalTransform)
        let centerAndExtents =
            portalTransform.map { portalContentCenterAndExtents(Self.matrixOf($0.transformBeforeAuto)) } ?? mergedCenterAndExtents()
        let hasModelGeometry =
            simd_length(simd_make_float3(centerAndExtents.second.x, centerAndExtents.second.y, centerAndExtents.second.z)) > Float.ulpOfOne
        let fitsContent = portalTransform.map { $0.fitsContent && hasModelGeometry } ?? true
        #else
        let centerAndExtents = mergedCenterAndExtents()
        let fitsContent = true
        #endif
        let center = centerAndExtents.first
        let extents = centerAndExtents.second

        let viewportWidth = m_viewportWidth / kCSSPixelsPerMeter
        let viewportHeight = m_viewportHeight / kCSSPixelsPerMeter

        var scale: Float = 0
        var depth: Float = 0

        if !fitsContent {
            scale = 1 / kCSSPixelsPerMeter
            depth = extents.z
        } else if m_stageMode == .None {
            if fmin(extents.x, extents.y) > Float.ulpOfOne {
                scale = fmin(viewportWidth / extents.x, viewportHeight / extents.y)
            }
            depth = extents.z
        } else {
            let boundingDiameter = simd_length(simd_float3(extents.x, extents.y, extents.z))
            if boundingDiameter > Float.ulpOfOne {
                scale = fmin(viewportWidth, viewportHeight) / boundingDiameter
            }
            depth = boundingDiameter
        }

        var result = matrix_identity_float4x4
        if let existingTransform = Optional(fromCxx: m_transform) {
            result = existingTransform.v
        }

        result.columns.0 = scale * simd_normalize(result.columns.0)
        result.columns.1 = scale * simd_normalize(result.columns.1)
        result.columns.2 = scale * simd_normalize(result.columns.2)
        let center3 = simd_make_float3(center)
        result.columns.3 = simd_float4(
            -simd_dot(center3, simd_float3(result.columns.0.x, result.columns.1.x, result.columns.2.x)),
            -simd_dot(center3, simd_float3(result.columns.0.y, result.columns.1.y, result.columns.2.y)),
            -simd_dot(center3, simd_float3(result.columns.0.z, result.columns.1.z, result.columns.2.z)) - scale * depth / 2,
            1
        )

        _ = Messages.RemoteMesh.sendSetFOV(streamClientConnection(), m_backing, 2 * atan(viewportHeight / (2 * kCameraDistance)))

        m_computedTransform = .init(WebModel.Float4x4(result))

        #if ENABLE_SPATIAL_PORTAL
        if let portalTransform {
            m_fittedPortalTransform = .init(WebModel.Float4x4(result))
            result = applyContentTransform(portalTransform, result, .rendering)
        }
        #endif

        setEntityTransformInternal(WebModel.Float4x4(result))

        #if ENABLE_SPATIAL_PORTAL
        updatePortalChildQuads()
        #endif
    }
    #endif

    #if ENABLE_SPATIAL_PORTAL && WTF_PLATFORM_COCOA
    @cxx
    @implementation
    public override func setPortalTransform(_ portalTransform: WebCore.UsedPortalTransform) {
        #if ENABLE_GPU_PROCESS_MODEL
        if let current = Optional(fromCxx: m_portalTransform), current == portalTransform {
            return
        }

        m_portalTransform = .init(portalTransform)
        m_entityTransformSetByScript = false
        computeTransform()
        #endif
    }

    @cxx
    @implementation
    public override func setPortalChildTransform(_ nodeID: WebCore.NodeIdentifier, _ transform: WebModel.Float4x4) {
        #if ENABLE_GPU_PROCESS_MODEL
        var matrix = transform.v
        matrix.columns.3 = simd_float4(simd_make_float3(matrix.columns.3) / kCSSPixelsPerMeter, 1)

        _ = Messages.RemoteMesh.sendUpdatePortalChildTransform(streamClientConnection(), m_backing, nodeID, WebModel.Float4x4(matrix))
        #endif
    }

    @cxx
    @implementation
    public override func resolvedPortalTransform() -> WebKit.OptionalFloat4x4 {
        #if ENABLE_GPU_PROCESS_MODEL
        guard let portalTransform = Optional(fromCxx: m_portalTransform), let fitted = Optional(fromCxx: m_fittedPortalTransform) else {
            return .init()
        }

        let fittedTransform = fitted.v
        if portalTransform.fitsContent {
            return .init(WebModel.Float4x4(applyContentTransform(portalTransform, fittedTransform, .reporting)))
        }

        var matrix = applyContentTransform(portalTransform, fittedTransform, .rendering)
        matrix.columns.0 = simd_float4(simd_make_float3(matrix.columns.0) * kCSSPixelsPerMeter, 0)
        matrix.columns.1 = simd_float4(simd_make_float3(matrix.columns.1) * kCSSPixelsPerMeter, 0)
        matrix.columns.2 = simd_float4(simd_make_float3(matrix.columns.2) * kCSSPixelsPerMeter, 0)
        matrix.columns.3 = simd_float4(simd_make_float3(matrix.columns.3) * kCSSPixelsPerMeter, 1)

        return .init(WebModel.Float4x4(matrix))
        #else
        return .init()
        #endif
    }
    #endif

    #if ENABLE_SPATIAL_PORTAL && ENABLE_GPU_PROCESS_MODEL && WTF_PLATFORM_COCOA
    @cxx
    @implementation
    public func portalChildQuadTransform(_ quad: WebKit.PortalChildQuad) -> WebKit.OptionalFloat4x4 {
        guard let portalTransform = Optional(fromCxx: m_portalTransform),
            let sentEntityTransform = Optional(fromCxx: m_sentEntityTransform)
        else {
            return .init()
        }
        if quad.quadRectInChildSpace.isEmpty() || m_viewportWidth <= 0 || m_viewportHeight <= 0 {
            return .init()
        }

        let entityTransform = sentEntityTransform.v
        let determinant = simd_determinant(entityTransform)
        if !determinant.isFinite || abs(determinant) <= Float.ulpOfOne * Float.ulpOfOne * Float.ulpOfOne {
            return .init()
        }

        let quadCenter = quad.quadRectInChildSpace.center()
        let quadToChild = simd_float4x4(
            columns: (
                simd_float4(quad.quadRectInChildSpace.width(), 0, 0, 0),
                simd_float4(0, -quad.quadRectInChildSpace.height(), 0, 0),
                simd_float4(0, 0, 1, 0),
                simd_float4(quadCenter.x(), quadCenter.y(), 0, 1)
            )
        )

        let childTransform = Self.matrixOf(quad.transform)

        var childToPortalContent = matrix_identity_float4x4
        childToPortalContent.columns.3 = simd_float4(quad.childOriginInPortal.x(), quad.childOriginInPortal.y(), 0, 1)

        let metersPerPixel: Float = 1 / kCSSPixelsPerMeter
        let portalContentToWorld = simd_float4x4(
            columns: (
                simd_float4(metersPerPixel, 0, 0, 0),
                simd_float4(0, -metersPerPixel, 0, 0),
                simd_float4(0, 0, metersPerPixel, 0),
                simd_float4(-m_viewportWidth * metersPerPixel / 2, m_viewportHeight * metersPerPixel / 2, 0, 1)
            )
        )

        var orbitRotation = matrix_identity_float4x4
        if let transform = Optional(fromCxx: m_transform) {
            let orbit = transform.v
            orbitRotation = simd_float4x4(
                columns: (
                    simd_float4(simd_normalize(simd_make_float3(orbit.columns.0)), 0),
                    simd_float4(simd_normalize(simd_make_float3(orbit.columns.1)), 0),
                    simd_float4(simd_normalize(simd_make_float3(orbit.columns.2)), 0),
                    simd_float4(0, 0, 0, 1)
                )
            )
        }

        var afterAuto = Self.matrixOf(portalTransform.transformAfterAuto)
        afterAuto.columns.3 = simd_float4(simd_make_float3(afterAuto.columns.3) * metersPerPixel, afterAuto.columns.3.w)

        let boxSpace = simd_mul(orbitRotation, afterAuto)
        let quadToWorld = simd_mul(
            boxSpace,
            simd_mul(portalContentToWorld, simd_mul(childToPortalContent, simd_mul(childTransform, quadToChild)))
        )

        return .init(WebModel.Float4x4(simd_mul(simd_inverse(entityTransform), quadToWorld)))
    }

    private struct PortalChildQuadUpdates {
        var sources = WebModel.VectorPortalContentSource()
        var newMaterials = WebModel.VectorUpdateMaterialDescriptor()
        var newMeshNodes: [WebCore.NodeIdentifier] = []
        var changedTransforms: [(WebCore.NodeIdentifier, WebModel.Float4x4)] = []
        var transforms: [(WebCore.NodeIdentifier, WebModel.Float4x4)] = []
    }

    private struct PortalChildQuadRemovals {
        var nodes: [WebCore.NodeIdentifier] = []
        var meshes = WebModel.VectorTypedResourceId()
        var materials = WebModel.VectorTypedResourceId()
        var textures = WebModel.VectorTypedResourceId()
    }

    private func collectPortalChildQuadUpdates() -> PortalChildQuadUpdates {
        var updates = PortalChildQuadUpdates()
        let quads: Span<WebKit.PortalChildQuad> = m_portalChildQuads.span()
        for index in quads.indices {
            guard let transform = Optional(fromCxx: portalChildQuadTransform(quads[index])) else {
                continue
            }

            let nodeID = quads[index].nodeID
            let textureID = portalChildQuadResourceID(nodeID, .texture)
            updates.sources.append(
                consuming: WebModel.PortalContentSource(
                    bufferSet: quads[index].bufferSet,
                    textureIdentifier: textureID,
                    isOpaque: quads[index].isOpaque
                )
            )
            updates.transforms.append((nodeID, transform))

            let previous = Optional(fromCxx: sentPortalChildTransform(nodeID))
            if previous == nil {
                updates.newMaterials.append(
                    consuming: portalChildQuadMaterialUpdate(
                        portalChildQuadResourceID(nodeID, .material),
                        textureID
                    )
                )
                updates.newMeshNodes.append(nodeID)
            }

            let isUnchanged = previous.map { $0.v == transform.v } ?? false
            if !isUnchanged {
                updates.changedTransforms.append((nodeID, transform))
            }
        }
        return updates
    }

    private func collectPortalChildQuadRemovals(keeping transformNodes: Set<UInt64>) -> PortalChildQuadRemovals {
        var removals = PortalChildQuadRemovals()
        let sentNodes = sentPortalChildNodes()
        for index in 0..<sentNodes.size() {
            let nodeID = sentNodes[index]
            if transformNodes.contains(nodeID.toUInt64()) {
                continue
            }

            removals.nodes.append(nodeID)
            removals.meshes.append(consuming: portalChildQuadResourceID(nodeID, .mesh))
            removals.materials.append(consuming: portalChildQuadResourceID(nodeID, .material))
            removals.textures.append(consuming: portalChildQuadResourceID(nodeID, .texture))
        }
        return removals
    }

    @cxx
    @implementation
    public func updatePortalChildQuads() {
        let updates = collectPortalChildQuadUpdates()
        let removals = collectPortalChildQuadRemovals(keeping: Set(updates.transforms.map { $0.0.toUInt64() }))

        clearSentPortalChildTransforms()
        for (nodeID, transform) in updates.transforms {
            setSentPortalChildTransform(nodeID, transform)
        }

        if !updates.newMaterials.isEmpty() {
            updateMaterial(consuming: updates.newMaterials)
        }

        for nodeID in updates.newMeshNodes {
            var meshes = WebKit.VectorUpdateMeshDescriptor()
            meshes.append(
                consuming: portalChildQuadMeshUpdate(
                    portalChildQuadResourceID(nodeID, .mesh),
                    portalChildQuadResourceID(nodeID, .material)
                )
            )
            _ = Messages.RemoteMesh.sendUpdateModel(streamClientConnection(), m_backing, nodeID, meshes)
        }

        for (nodeID, transform) in updates.changedTransforms {
            _ = Messages.RemoteMesh.sendUpdatePortalChildTransform(streamClientConnection(), m_backing, nodeID, transform)
        }

        sendPortalContentSourcesIfChanged(consuming: updates.sources)

        for nodeID in removals.nodes {
            _ = Messages.RemoteMesh.sendRemoveModel(streamClientConnection(), m_backing, nodeID)
        }

        if !removals.meshes.isEmpty() {
            processRemovals(
                consuming: removals.meshes,
                consuming: removals.materials,
                consuming: removals.textures,
                consuming: .init(isolation: nil) { _ in }
            )
        }
    }
    #endif

    #if ENABLE_GPU_PROCESS_MODEL
    @cxx
    @implementation
    public override func setRotation(_ yaw: Float, _ pitch: Float, _ roll: Float) {
        m_transform = .init(WebModel.Float4x4(buildRotation(yaw, pitch)))
        self.setStageMode(m_stageMode)
    }
    #endif
}

#endif
