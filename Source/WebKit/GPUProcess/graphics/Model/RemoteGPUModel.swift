// Copyright (C) 2021-2023 Apple Inc. All rights reserved.
// Copyright (C) 2021-2025 Apple Inc. All rights reserved.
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
@_spi(WebKitGPU) internal import WebCore
import WebKit_Internal

// The receiver of a GPU's model messages, on the work queue of its owner, the receiver of the GPU's WebGPU messages,
// which holds it from its start until its stop; it creates the meshes, and owns their registry.
@_expose(Cxx)
final class RemoteGPUModel {
    private let owner: IPC.SwiftReceiverOwner
    // The meshes paint their frames into its image buffers, and read their portal content from its image buffer sets.
    @_expose(!Cxx)
    let renderingBackend: WebKit.RemoteRenderingBackend
    // The GPU's, which runs work on the work queue.
    @_expose(!Cxx)
    let scheduler: RemoteGPUWorkScheduler
    // The web process's connection, whose identity the render buffers' memory is charged to.
    private let connection: WebKit.GPUConnectionToWebProcessWeakRef
    // Only used on the work queue.
    private let registry: RemoteMeshRegistry
    // The renders' replies, from each render until its reply goes, or the stop.
    private var pendingRenders: [RemoteMeshPendingRender] = []

    @_expose(!Cxx)
    private init(
        _ owner: IPC.SwiftReceiverOwner,
        _ renderingBackend: WebKit.RemoteRenderingBackend,
        _ scheduler: RemoteGPUWorkScheduler,
        _ connection: WebKit.GPUConnectionToWebProcessWeakRef
    ) {
        self.owner = owner
        self.renderingBackend = renderingBackend
        self.scheduler = scheduler
        self.connection = connection
        self.registry = RemoteMeshRegistry(owner)
    }

    // On the main thread, before the owner starts.
    @_expose(!Cxx)
    static func start(
        _ owner: IPC.SwiftReceiverOwner,
        _ renderingBackend: WebKit.RemoteRenderingBackend,
        _ identifier: UInt64,
        _ scheduler: RemoteGPUWorkScheduler,
        _ connection: WebKit.GPUConnectionToWebProcessWeakRef
    ) -> RemoteGPUModel {
        let model = RemoteGPUModel(owner, renderingBackend, scheduler, connection)
        _ = WebKit.startReceivingGPUModelMessages(owner, model.getMessageReceiver(), identifier)
        return model
    }

    @_expose(!Cxx)
    func getMessageReceiver() -> RefRemoteGPUModelMessageForwarder {
        WebKit.RemoteGPUModelMessageForwarder.create(target: self)
    }

    @_expose(!Cxx)
    func sharedPreferencesForWebProcess() -> WebKit.OptionalSharedPreferencesForWebProcess {
        owner.sharedPreferencesForWebProcess()
    }

    // On the work queue, once the owner stops receiving: the meshes go, and the replies of the renders whose completions
    // never came go with them.
    @_expose(!Cxx)
    func stop() {
        registry.removeAll()
        let renders = pendingRenders
        pendingRenders = []
        withExtendedLifetime(renders) {}
    }

    @_expose(!Cxx)
    func removeMesh(_ identifier: UInt64) {
        registry.remove(identifier)
    }

    // Holds a render's reply until it goes, and lets go of the replies that went before.
    @_expose(!Cxx)
    func holdRender(_ pendingRender: RemoteMeshPendingRender) {
        pendingRenders.removeAll { !$0.isPending }
        pendingRenders.append(pendingRender)
    }

    // The memory owner of the connection's web process, read at each use, or nil once the connection has gone. The token is
    // the identity's: keep the identity alive across the token's uses.
    @_expose(!Cxx)
    func memoryOwner() -> WebCore.ProcessIdentity? {
        Optional(fromCxx: connection.webProcessIdentity())
    }

    // The colour space of the render buffers, and of the images of their frames.
    @_expose(!Cxx)
    static func renderBufferColorSpace(standardDynamicRange: Bool) -> CGColorSpace? {
        CGColorSpace(name: standardDynamicRange ? CGColorSpace.linearDisplayP3 : CGColorSpace.extendedLinearDisplayP3)
    }

    // Two surfaces for the backing to render into, charged to the memory owner; a surface that can't be made is left out.
    @_expose(!Cxx)
    static func createRenderBuffers(
        width: UInt32,
        height: UInt32,
        standardDynamicRange: Bool,
        memoryOwner ownershipIdentity: task_id_token_t
    ) -> [IOSurfaceCore] {
        #if ENABLE_PIXEL_FORMAT_RGBA16F
        let colorFormat: IOSurfaceFormat = standardDynamicRange ? .BGRA : .RGBA16F
        #else
        let colorFormat: IOSurfaceFormat = .BGRA
        #endif
        guard let colorSpace = Self.renderBufferColorSpace(standardDynamicRange: standardDynamicRange) else {
            return []
        }

        let surfaceCount = 2
        var surfaces: [IOSurfaceCore] = []
        surfaces.reserveCapacity(surfaceCount)
        for _ in 0..<surfaceCount {
            guard
                let surface = IOSurfaceCore.create(
                    pool: nil,
                    width: Int32(truncatingIfNeeded: width),
                    height: Int32(truncatingIfNeeded: height),
                    colorSpace: colorSpace,
                    name: .WebGPU,
                    format: colorFormat
                )
            else {
                continue
            }
            surface.setOwnershipIdentity(ownershipIdentity)
            surfaces.append(surface)
        }
        return surfaces
    }

    // The header of the default diffuse or specular texture, as WebProcess/Model/Mesh.h declares it.
    private static func hasTextureHeader(
        _ asset: borrowing WebModel.ImageAsset,
        size: Int,
        mipmapLevelCount: Int,
        byteCount: Int
    ) -> Bool {
        guard
            WebModel.imageAssetHasByteCount(asset, byteCount),
            asset.width == size, asset.height == size, asset.depth == 1,
            asset.textureType == .Cube, asset.pixelFormat == .R16float,
            asset.mipmapLevelCount == mipmapLevelCount, asset.arrayLength == WebKit.defaultTextureCubeFaceCount,
            asset.textureUsage.toRaw() == WebGPU.TextureUsage.TextureBinding.rawValue
        else {
            return false
        }
        return true
    }

    func createModelBacking(
        connection: IPC.StreamServerConnection,
        width: UInt32,
        height: UInt32,
        diffuseAsset: consuming WebModel.ImageAsset,
        specularAsset: consuming WebModel.ImageAsset,
        identifier: WebKit.WebModelIdentifier,
        standardDynamicRange: Bool
    ) throws(InvalidMessage) -> WTF.VectorMachSendRight {
        try messageCheck {
            Int(width) <= WKBridgeMaximumTextureDimension && Int(height) <= WKBridgeMaximumTextureDimension
        }
        try messageCheck {
            Self.hasTextureHeader(
                diffuseAsset,
                size: WebKit.defaultDiffuseTextureSize,
                mipmapLevelCount: WebKit.defaultDiffuseTextureMipmapLevelCount,
                byteCount: WebKit.defaultDiffuseTextureByteCount
            )
        }
        try messageCheck {
            Self.hasTextureHeader(
                specularAsset,
                size: WebKit.defaultSpecularTextureSize,
                mipmapLevelCount: WebKit.defaultSpecularTextureMipmapLevelCount,
                byteCount: WebKit.defaultSpecularTextureByteCount
            )
        }
        let ownerIdentity = try messageChecked(memoryOwner())
        // The body below is a closure, which cannot consume a parameter, so the textures it takes are optionals it empties.
        var diffuseTexture: WebModel.ImageAsset? = consume diffuseAsset
        var specularTexture: WebModel.ImageAsset? = consume specularAsset
        return ownerIdentity.withTaskIdToken { ownerToken in
            let renderBuffers = Self.createRenderBuffers(
                width: width,
                height: height,
                standardDynamicRange: standardDynamicRange,
                memoryOwner: ownerToken
            )
            guard let diffuse = diffuseTexture.take(), let specular = specularTexture.take() else {
                preconditionFailure("the closure runs once, so the textures are still there")
            }
            let backing = WebMesh(
                width: width,
                height: height,
                renderBuffers: renderBuffers,
                diffuseTexture: diffuse,
                specularTexture: specular,
                memoryOwner: ownerToken,
                standardDynamicRange: standardDynamicRange
            )
            let renderBufferRights = backing.renderBufferRights()
            // A second mesh with an identifier leaves the first, and its registration, in place.
            let meshIdentifier = identifier.toUInt64()
            if !registry.contains(meshIdentifier) {
                registry.add(
                    meshIdentifier,
                    mesh: RemoteMesh(self, identifier: meshIdentifier, backing: backing, standardDynamicRange: standardDynamicRange)
                )
            }
            return renderBufferRights
        }
    }

    #if ENABLE_SPATIAL_PORTAL && HAVE_IOSURFACE
    // The front buffer's surface of each request's image buffer set, in the order of the requests, read on the rendering
    // backend's work queue, which this waits for.
    @_expose(!Cxx)
    func fetchPortalContentSurfaces(_ requests: [RemoteGPUModelPortalContentRequest]) -> [RemoteGPUModelPortalContentSurface] {
        var surfaces: [RemoteGPUModelPortalContentSurface] = []
        let renderingBackend = renderingBackend
        renderingBackend.performOnWorkQueueAndWait {
            surfaces = requests.map { request in
                #if ENABLE_GPU_PROCESS_IMAGE_BUFFER_SET_SWIFT
                if renderingBackend.imageBufferSetIsPreparingForDisplay(request.bufferSet) {
                    return RemoteGPUModelPortalContentSurface(isBusy: true)
                }
                guard let frontBuffer = renderingBackend.imageBufferSetFrontBuffer(request.bufferSet).get() else {
                    return RemoteGPUModelPortalContentSurface()
                }
                let result = WebKit.frontBufferSurfaceForExternalRead(frontBuffer, request.mappedBuffers)
                #else
                guard let bufferSet = renderingBackend.imageBufferSet(request.bufferSet).get() else {
                    return RemoteGPUModelPortalContentSurface()
                }
                let result = bufferSet.frontBufferSurfaceForExternalRead(request.mappedBuffers)
                #endif
                return RemoteGPUModelPortalContentSurface(
                    isBusy: result.isBusy,
                    bufferIdentifier: result.bufferIdentifier,
                    surface: WebModel.portalContentSurface(result)
                )
            }
        }
        return surfaces
    }
    #endif
}

#if ENABLE_SPATIAL_PORTAL && HAVE_IOSURFACE
// A portal content source's image buffer set, and the buffers of it that the mesh has mapped.
struct RemoteGPUModelPortalContentRequest {
    var bufferSet: WebKit.ImageBufferSetIdentifier
    var mappedBuffers: WebModel.VectorUInt64
}

// What a mesh reads of a portal content source's front buffer: whether the set is preparing it for display, the buffer's
// identifier (0 if there is none to read), and its surface, nil where it is already mapped or can't be shared.
struct RemoteGPUModelPortalContentSurface {
    var isBusy = false
    var bufferIdentifier: UInt64 = 0
    var surface: IOSurfaceRef?
}
#endif

extension WebCore.ProcessIdentity {
    // The identity's task id token, null for an empty identity, for the body, which the identity outlives.
    func withTaskIdToken<Result>(_ body: (task_id_token_t) -> Result) -> Result {
        let token = Bool(fromCxx: self) ? taskIdToken() : task_id_token_t(MACH_PORT_NULL)
        return withExtendedLifetime(self) { body(token) }
    }
}

extension WebMesh {
    // The rights that the web process draws the render buffers with.
    func renderBufferRights() -> WTF.VectorMachSendRight {
        var rights = WTF.VectorMachSendRight()
        for index in 0..<renderBufferCount {
            WebModel.appendSurfaceSendRight(&rights, renderBufferSurface(at: index))
        }
        return rights
    }
}

#endif
