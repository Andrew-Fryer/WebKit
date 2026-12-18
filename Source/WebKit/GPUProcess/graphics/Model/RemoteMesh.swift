// Copyright (C) 2025 Apple Inc. All rights reserved.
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

import CoreGraphics
import IOSurface
import Synchronization
@_spi(WebKitGPU) internal import WebCore
import WebKit_Internal
internal import WebGPU_Private

// The meshes of a GPU's model receiver, each with the registration of its messages, by identifier. Only used on the
// owner's work queue.
final class RemoteMeshRegistry {
    private struct Entry {
        let mesh: RemoteMesh
        let registration: IPC.SwiftStreamReceiverRegistration?
    }

    private let owner: IPC.SwiftReceiverOwner
    private var entries: [UInt64: Entry] = [:]

    init(_ owner: IPC.SwiftReceiverOwner) {
        self.owner = owner
    }

    func contains(_ identifier: UInt64) -> Bool {
        entries[identifier] != nil
    }

    // The caller has checked that no other mesh has the identifier.
    func add(_ identifier: UInt64, mesh: RemoteMesh) {
        let registration = IPC.registerSwiftStreamReceiver(owner, mesh.getMessageReceiver(), .RemoteMesh, identifier)
        entries[identifier] = Entry(mesh: mesh, registration: registration)
    }

    func remove(_ identifier: UInt64) {
        let entry = entries.removeValue(forKey: identifier)
        withExtendedLifetime(entry) {}
    }

    // Empties the registry before the meshes go, as their going can reach it.
    func removeAll() {
        let removed = entries
        entries = [:]
        withExtendedLifetime(removed) {}
    }
}

// A render's reply, which the backing's completion hands back to the work queue. The model holds it from the render
// until its stop, so that a render whose completion never comes, as on the backing's stub path, replies only then.
final class RemoteMeshPendingRender: Sendable {
    private let reply: Mutex<RemoteMeshRenderReply?>

    init(_ reply: consuming sending RemoteMeshRenderReply) {
        self.reply = Mutex(.some(reply))
    }

    var isPending: Bool {
        reply.withLock { $0 != nil }
    }

    // Sends the reply the first time only.
    func send(_ success: Bool) {
        reply.withLock { reply in
            reply.take()?.send(success)
        }
    }
}

// The bytes a vertex attribute of the format takes.
private func vertexFormatByteSize(_ format: WebGPU.VertexFormat) -> Int64 {
    switch format {
    case .Uint8, .Sint8, .Unorm8, .Snorm8:
        return 1
    case .Uint8x2, .Sint8x2, .Unorm8x2, .Snorm8x2, .Uint16, .Sint16, .Unorm16, .Snorm16, .Float16:
        return 2
    case .Uint8x4, .Sint8x4, .Unorm8x4, .Snorm8x4, .Uint16x2, .Sint16x2, .Unorm16x2, .Snorm16x2, .Float16x2, .Float32, .Uint32,
        .Sint32, .Snorm1010102, .Unorm1010102, .Unorm8x4Bgra:
        return 4
    case .Uint16x4, .Sint16x4, .Unorm16x4, .Snorm16x4, .Float16x4, .Float32x2, .Uint32x2, .Sint32x2:
        return 8
    case .Float32x3, .Uint32x3, .Sint32x3:
        return 12
    case .Float32x4, .Uint32x4, .Sint32x4:
        return 16
    default:
        return 0
    }
}

// The bytes the deformed attribute of the semantic takes.
private func deformedAttributeByteSize(_ semantic: WebModel.VertexSemantic) -> Int64 {
    switch semantic {
    case .Position, .Normal, .Tangent, .Bitangent:
        return 12
    case .UV0, .UV1, .UV2, .UV3, .UV4, .UV5, .UV6, .UV7:
        return 8
    default:
        return 0
    }
}

private func indexByteSize(_ indexType: WebModel.IndexType) -> Int64 {
    switch indexType {
    case .UInt16:
        return 2
    case .UInt32:
        return 4
    default:
        return 0
    }
}

// Nil on an overflow, as CheckedInt64.
private func checkedSum(_ a: Int64?, _ b: Int64?) -> Int64? {
    guard let a, let b else {
        return nil
    }
    let (sum, overflow) = a.addingReportingOverflow(b)
    return overflow ? nil : sum
}

private func checkedProduct(_ a: Int64, _ b: Int64) -> Int64? {
    let (product, overflow) = a.multipliedReportingOverflow(by: b)
    return overflow ? nil : product
}

private func isSameDescriptor(_ a: borrowing WebModel.MeshDescriptor, _ b: borrowing WebModel.MeshDescriptor) -> Bool {
    // A guard, not || and &&: an operand of those is a closure, which can't capture a borrowing parameter without a copy.
    guard
        a.vertexBufferCount == b.vertexBufferCount,
        a.vertexCapacity == b.vertexCapacity,
        a.indexCapacity == b.indexCapacity,
        a.indexType == b.indexType
    else {
        return false
    }

    let aLayouts: Span<WebModel.VertexLayout> = a.vertexLayouts.span()
    let bLayouts: Span<WebModel.VertexLayout> = b.vertexLayouts.span()
    let aAttributes: Span<WebModel.VertexAttributeFormat> = a.vertexAttributes.span()
    let bAttributes: Span<WebModel.VertexAttributeFormat> = b.vertexAttributes.span()
    if aLayouts.count != bLayouts.count || aAttributes.count != bAttributes.count {
        return false
    }

    for i in aLayouts.indices {
        let x = aLayouts[i]
        let y = bLayouts[i]
        if x.bufferIndex != y.bufferIndex || x.bufferOffset != y.bufferOffset || x.bufferStride != y.bufferStride
            || x.stepFunction != y.stepFunction || x.stepRate != y.stepRate
        {
            return false
        }
    }

    for i in aAttributes.indices {
        let x = aAttributes[i]
        let y = bAttributes[i]
        if x.semantic != y.semantic || x.format != y.format || x.layoutIndex != y.layoutIndex || x.offset != y.offset {
            return false
        }
    }

    return true
}

private func declaredBufferCount(_ descriptor: borrowing WebModel.MeshDescriptor) -> Int {
    let layouts: Span<WebModel.VertexLayout> = descriptor.vertexLayouts.span()
    var count = 0
    for i in layouts.indices {
        // bufferIndex is bounded by isValidDescriptor, so this cannot wrap.
        count = max(count, layouts[i].bufferIndex &+ 1)
    }
    return count
}

private func isValidDescriptor(_ descriptor: borrowing WebModel.MeshDescriptor, deformed: Bool) -> Bool {
    guard
        descriptor.vertexBufferCount > 0,
        descriptor.vertexCapacity >= 0,
        descriptor.indexCapacity >= 0
    else {
        return false
    }

    let vertexBufferCount = descriptor.vertexBufferCount
    let layouts: Span<WebModel.VertexLayout> = descriptor.vertexLayouts.span()
    for i in layouts.indices {
        let layout = layouts[i]
        if layout.bufferIndex < 0 || layout.bufferIndex >= vertexBufferCount {
            return false
        }
        if layout.bufferOffset < 0 || layout.bufferStride < 0 || layout.stepRate < 0 {
            return false
        }
    }

    let attributes: Span<WebModel.VertexAttributeFormat> = descriptor.vertexAttributes.span()
    for i in attributes.indices {
        let attribute = attributes[i]
        if attribute.layoutIndex < 0 || attribute.layoutIndex >= layouts.count {
            return false
        }
        if attribute.offset < 0 {
            return false
        }

        let layout = layouts[attribute.layoutIndex]

        var attributeByteSize = vertexFormatByteSize(attribute.format)
        if deformed {
            attributeByteSize = max(attributeByteSize, deformedAttributeByteSize(attribute.semantic))
        }

        if descriptor.vertexCapacity != 0 && attributeByteSize > Int64(layout.bufferStride) {
            return false
        }

        let vertexBufferByteCount = checkedSum(
            checkedSum(Int64(layout.bufferOffset), Int64(attribute.offset)),
            checkedProduct(Int64(descriptor.vertexCapacity), Int64(layout.bufferStride))
        )
        if vertexBufferByteCount == nil {
            return false
        }
    }

    return true
}

private func isValidGeometry(_ descriptor: borrowing WebModel.MeshDescriptor, _ update: borrowing WebModel.UpdateMeshDescriptor) -> Bool {
    if !isValidDescriptor(descriptor, deformed: WebModel.hasDeformationData(update)) {
        return false
    }

    // One vertex buffer is created per declared buffer; data for a buffer that was never declared has nowhere to go.
    if WebModel.vertexDataCount(update) > declaredBufferCount(descriptor) {
        return false
    }

    let parts: Span<WebModel.MeshPart> = update.parts.span()
    if descriptor.vertexCapacity == 0 {
        for i in parts.indices where parts[i].indexCount != 0 {
            return false
        }
    }

    let indexSize = indexByteSize(descriptor.indexType)
    guard let indexBufferByteCount = checkedProduct(Int64(descriptor.indexCapacity), indexSize) else {
        return false
    }

    for i in parts.indices {
        let part = parts[i]
        let partByteCount = checkedSum(Int64(part.indexOffset), checkedProduct(Int64(part.indexCount), indexSize))
        guard let partByteCount, partByteCount <= indexBufferByteCount else {
            return false
        }
    }

    return true
}

// A descriptor held by reference, so that an update's check reads it without copying its vectors.
private final class StoredMeshDescriptor {
    let descriptor: WebModel.MeshDescriptor

    init(_ descriptor: WebModel.MeshDescriptor) {
        self.descriptor = descriptor
    }
}

// The receiver of a mesh's messages, on the owner's work queue, from its creation until its destruction or the owner's
// stop; it checks them and hands them to its backing.
final class RemoteMesh {
    // Not owning: the model's registry holds the mesh until its stop.
    private unowned let model: RemoteGPUModel
    private let identifier: UInt64
    private let backing: WebMesh
    private let standardDynamicRange: Bool
    // The descriptor of each mesh resource the backing has, by identifier, which updates are checked against.
    private var meshDescriptors: [Int64: StoredMeshDescriptor] = [:]
    #if ENABLE_SPATIAL_PORTAL
    private var portalContentSources = WebModel.VectorPortalContentSource()
    // One for each of the portal content sources.
    private var portalContentTextureStates: [RemoteMeshPortalContentTextureState] = []
    #endif

    init(_ model: RemoteGPUModel, identifier: UInt64, backing: WebMesh, standardDynamicRange: Bool) {
        self.model = model
        self.identifier = identifier
        self.backing = backing
        self.standardDynamicRange = standardDynamicRange
    }

    func getMessageReceiver() -> RefRemoteMeshMessageForwarder {
        WebKit.RemoteMeshMessageForwarder.create(target: self)
    }

    func sharedPreferencesForWebProcess() -> WebKit.OptionalSharedPreferencesForWebProcess {
        model.sharedPreferencesForWebProcess()
    }

    func setLabel(connection: IPC.StreamServerConnection, label: consuming WTF.String) {
        backing.setLabel(label)
    }

    func destruct(connection: IPC.StreamServerConnection) {
        model.removeMesh(identifier)
    }

    func updateModel(
        connection: IPC.StreamServerConnection,
        nodeIdentifier: WebCore.NodeIdentifier,
        descriptor: consuming WebModel.VectorUpdateMeshDescriptor
    ) throws(InvalidMessage) {
        let newDescriptors = try messageChecked(checkedNewDescriptors(descriptor))
        try backing.updateModel(nodeID: nodeIdentifier, descriptors: descriptor)
        addMeshDescriptors(descriptor, newDescriptors: newDescriptors)
    }

    // The index in the updates of the descriptor of each mesh resource they declare, or nil if one fails a check.
    private func checkedNewDescriptors(_ updateVector: borrowing WebModel.VectorUpdateMeshDescriptor) -> [Int64: Int]? {
        let updates: Span<WebModel.UpdateMeshDescriptor> = updateVector.span()
        var newDescriptors: [Int64: Int] = [:]
        for i in updates.indices {
            let identifier = updates[i].identifier.hashValue
            if identifier == Int64.min || identifier == Int64.max {
                return nil
            }

            let declaresDescriptor = updates[i].descriptor.vertexBufferCount != 0
            let isValid: Bool
            if let newIndex = newDescriptors[identifier] {
                isValid = isValidUpdate(updates[newIndex].descriptor, update: updates[i], declaresDescriptor: declaresDescriptor)
            } else if let existing = meshDescriptors[identifier] {
                isValid = isValidUpdate(existing.descriptor, update: updates[i], declaresDescriptor: declaresDescriptor)
            } else {
                guard declaresDescriptor, isValidGeometry(updates[i].descriptor, updates[i]) else {
                    return nil
                }
                newDescriptors[identifier] = i
                continue
            }
            if !isValid {
                return nil
            }
        }
        return newDescriptors
    }

    private func isValidUpdate(
        _ resourceDescriptor: borrowing WebModel.MeshDescriptor,
        update: borrowing WebModel.UpdateMeshDescriptor,
        declaresDescriptor: Bool
    ) -> Bool {
        if update.updateType == WKBridgeDataUpdateType.initial.rawValue {
            if !declaresDescriptor {
                return false
            }
            if !isSameDescriptor(resourceDescriptor, update.descriptor) {
                return false
            }
        }
        if declaresDescriptor {
            if !isValidDescriptor(update.descriptor, deformed: WebModel.hasDeformationData(update)) {
                return false
            }
        }
        return isValidGeometry(resourceDescriptor, update)
    }

    // Keeps the descriptor a resource already has.
    private func addMeshDescriptors(_ updateVector: borrowing WebModel.VectorUpdateMeshDescriptor, newDescriptors: [Int64: Int]) {
        let updates: Span<WebModel.UpdateMeshDescriptor> = updateVector.span()
        for (identifier, index) in newDescriptors where meshDescriptors[identifier] == nil {
            meshDescriptors[identifier] = StoredMeshDescriptor(updates[index].descriptor)
        }
    }

    func removeModel(connection: IPC.StreamServerConnection, nodeIdentifier: WebCore.NodeIdentifier) {
        backing.removeModel(nodeID: nodeIdentifier)
    }

    // The backing's completion can come on another thread; the reply goes from the work queue.
    func render(textureIndex: UInt32, reply: consuming sending RemoteMeshRenderReply) {
        #if ENABLE_SPATIAL_PORTAL && HAVE_IOSURFACE
        let portalContentIsReady = updatePortalContentTextures(portalContentSources)
        #else
        let portalContentIsReady = true
        #endif
        let pendingRender = RemoteMeshPendingRender(reply)
        model.holdRender(pendingRender)
        let scheduler = model.scheduler
        backing.render(textureIndex: textureIndex) { result in
            scheduler.schedule {
                pendingRender.send(result && portalContentIsReady)
            }
        }
    }

    func processRemovals(
        connection: IPC.StreamServerConnection,
        meshRemovals: consuming WebModel.VectorTypedResourceId,
        materialRemovals: consuming WebModel.VectorTypedResourceId,
        textureRemovals: consuming WebModel.VectorTypedResourceId
    ) throws(InvalidMessage) -> Bool {
        let removedIdentifiers = hashValues(meshRemovals)
        let success = try backing.processRemovals(mesh: meshRemovals, material: materialRemovals, texture: textureRemovals)
        if success {
            for identifier in removedIdentifiers {
                meshDescriptors.removeValue(forKey: identifier)
            }
        }
        return success
    }

    private func hashValues(_ removalVector: borrowing WebModel.VectorTypedResourceId) -> [Int64] {
        let removals: Span<WebModel.TypedResourceId> = removalVector.span()
        var identifiers: [Int64] = []
        identifiers.reserveCapacity(removals.count)
        for i in removals.indices {
            identifiers.append(removals[i].hashValue)
        }
        return identifiers
    }

    func updateTexture(
        connection: IPC.StreamServerConnection,
        descriptor: consuming WebModel.VectorUpdateTextureDescriptor
    ) throws(InvalidMessage) -> Bool {
        try backing.updateTexture(descriptor)
    }

    func updateMaterial(
        connection: IPC.StreamServerConnection,
        descriptor: consuming WebModel.VectorUpdateMaterialDescriptor
    ) throws(InvalidMessage) -> Bool {
        try backing.updateMaterial(descriptor)
    }

    func updateTransform(connection: IPC.StreamServerConnection, transform: WebModel.Float4x4) {
        backing.setEntityTransform(transform)
    }

    #if ENABLE_SPATIAL_PORTAL
    func updatePortalChildTransform(
        connection: IPC.StreamServerConnection,
        nodeIdentifier: WebCore.NodeIdentifier,
        transform: WebModel.Float4x4
    ) {
        backing.setPortalChildTransform(nodeID: nodeIdentifier, transform: transform)
    }

    func setPortalContentSources(
        connection: IPC.StreamServerConnection,
        sources: consuming WebModel.VectorPortalContentSource
    ) throws(InvalidMessage) -> Bool {
        let sourceCount = sources.size()
        try messageCheck(orReply: false) { sourceCount <= WebModel.maximumPortalContentSources }
        let sourceSpan: Span<WebModel.PortalContentSource> = sources.span()
        for i in sourceSpan.indices {
            let isValidIdentifier = convert(sourceSpan[i].textureIdentifier) != nil
            try messageCheck(orReply: false) { isValidIdentifier }
        }

        if WebModel.portalContentSourcesEqual(sources, portalContentSources) {
            return true
        }

        portalContentSources = sources
        portalContentTextureStates = Array(repeating: RemoteMeshPortalContentTextureState(), count: portalContentSources.size())
        backing.clearPortalContentTextures()
        return true
    }

    #if HAVE_IOSURFACE
    // Gives the backing the front buffer of each source that it has not bound yet, and whether every source has content.
    private func updatePortalContentTextures(_ sourceVector: borrowing WebModel.VectorPortalContentSource) -> Bool {
        if sourceVector.isEmpty() {
            return true
        }

        let maximumMappedBuffersPerSource = 3

        let sources: Span<WebModel.PortalContentSource> = sourceVector.span()
        var requests: [RemoteGPUModelPortalContentRequest] = []
        requests.reserveCapacity(sources.count)
        for i in sources.indices {
            requests.append(
                RemoteGPUModelPortalContentRequest(
                    bufferSet: sources[i].bufferSet,
                    mappedBuffers: portalContentTextureStates[i].mappedBuffers
                )
            )
        }

        let surfaces = model.fetchPortalContentSurfaces(requests)

        var isReady = true
        for i in 0..<min(sources.count, surfaces.count) {
            let surface = surfaces[i]

            if surface.isBusy {
                isReady = false
                continue
            }

            if surface.bufferIdentifier == 0 {
                if portalContentTextureStates[i].boundBuffer == 0 {
                    isReady = false
                }
                continue
            }

            if portalContentTextureStates[i].boundBuffer == surface.bufferIdentifier {
                continue
            }

            if surface.surface != nil && portalContentTextureStates[i].mappedBuffers.size() >= maximumMappedBuffersPerSource {
                backing.removePortalContentTexture(WebModel.takeFirstMappedBuffer(&portalContentTextureStates[i].mappedBuffers))
            }

            let didUpdateTexture = backing.updatePortalContentTexture(
                sources[i].textureIdentifier,
                surface: surface.surface,
                isOpaque: sources[i].isOpaque,
                bufferIdentifier: surface.bufferIdentifier
            )
            if !didUpdateTexture {
                if portalContentTextureStates[i].boundBuffer == 0 {
                    isReady = false
                }
                continue
            }

            if surface.surface != nil {
                portalContentTextureStates[i].mappedBuffers.append(consuming: surface.bufferIdentifier)
            }
            portalContentTextureStates[i].boundBuffer = surface.bufferIdentifier
        }

        return isReady
    }
    #endif

    func setDefaultEnvironmentMap(connection: IPC.StreamServerConnection) {
        backing.setDefaultEnvironmentMap()
    }

    func removeEnvironmentMap(connection: IPC.StreamServerConnection) {
        backing.removeEnvironmentMap()
    }
    #endif

    func setFOV(connection: IPC.StreamServerConnection, fovY: Float) {
        backing.setFOV(fovY)
    }

    func play(connection: IPC.StreamServerConnection, playing: Bool) {
        backing.play(playing)
    }

    func setEnvironmentMap(connection: IPC.StreamServerConnection, imageAsset: consuming WebModel.UpdateTextureDescriptor) throws(InvalidMessage) {
        try backing.setEnvironmentMap(imageAsset)
    }

    func updateContentsHeadroom(connection: IPC.StreamServerConnection, headroom: Float) {
        #if HAVE_SUPPORT_HDR_DISPLAY
        backing.updateContentsHeadroom(headroom)
        #endif
    }

    func updateRenderBuffers(
        connection: IPC.StreamServerConnection,
        width: UInt32,
        height: UInt32
    ) throws(InvalidMessage) -> WTF.VectorMachSendRight {
        try messageCheck {
            Int(width) <= WKBridgeMaximumTextureDimension && Int(height) <= WKBridgeMaximumTextureDimension
        }
        // An empty reply once the GPU connection has gone.
        guard let ownerIdentity = model.memoryOwner() else {
            return WTF.VectorMachSendRight()
        }
        let renderBuffers = ownerIdentity.withTaskIdToken { memoryOwner in
            RemoteGPUModel.createRenderBuffers(
                width: width,
                height: height,
                standardDynamicRange: standardDynamicRange,
                memoryOwner: memoryOwner
            )
        }
        backing.updateRenderBuffers(width: width, height: height, renderBuffers: renderBuffers)
        return backing.renderBufferRights()
    }

    // The image of the frame in the render buffer (forced opaque, in the render buffers' colour space), kept out of CG's
    // cache, painted into the image buffer.
    func paintCurrentFrameToImageBuffer(
        connection: IPC.StreamServerConnection,
        imageBufferIdentifier: WebCore.RenderingResourceIdentifier,
        bufferIndex: UInt32
    ) {
        guard Int(bufferIndex) < backing.renderBufferCount else {
            return
        }
        let surface = backing.renderBufferSurface(at: Int(bufferIndex))
        let ioSurface = IOSurfaceCore(
            surface: surface,
            colorSpace: RemoteGPUModel.renderBufferColorSpace(standardDynamicRange: standardDynamicRange)
        )
        guard let context = ioSurface.createPlatformContextForNativeImage(forceOpaque: true),
            let image = ioSurface.createImage(context)
        else {
            return
        }
        // The image of the surface is drawn while the context it was made with lives, as IOSurface requires.
        withExtendedLifetime(context) {
            guard let nativeImage = WebKit.RemoteRenderingBackend.createTransientNativeImage(image).get() else {
                return
            }
            model.renderingBackend.paintNativeImageToImageBuffer(nativeImage, imageBufferIdentifier)
        }
    }
}

#if ENABLE_SPATIAL_PORTAL
// The buffers of a portal content source that a mesh has given its backing.
struct RemoteMeshPortalContentTextureState {
    // The identifiers of the buffers whose surfaces the backing has mapped, oldest first.
    var mappedBuffers = WebModel.VectorUInt64()
    // The buffer whose surface the backing's texture shows, or 0.
    var boundBuffer: UInt64 = 0
}
#endif

#endif
