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
//
// Copyright (c) 2025 Apple Inc. All rights reserved.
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

import CoreGraphics
import Foundation
import IOSurface
import Metal
import Synchronization
@_spi(WebKitGPU) internal import WebCore
import WebKit_Internal
import simd

// A model's backing in the GPU process: its render buffers, their Metal textures, and the backend's receiver.
final class WebMesh {
    private let receiver: WKBridgeReceiver?
    private let standardDynamicRange: Bool
    private var textures: [any MTLTexture]
    private var renderBuffers: [IOSurfaceCore]
    private var meshDataExists = false
    #if ENABLE_SPATIAL_PORTAL
    private let device: (any MTLDevice)?
    private var portalContentTextures: [UInt64: any MTLTexture] = [:]
    #endif

    init(
        width: UInt32,
        height: UInt32,
        renderBuffers: [IOSurfaceCore],
        diffuseTexture: consuming WebModel.ImageAsset,
        specularTexture: consuming WebModel.ImageAsset,
        memoryOwner: task_id_token_t,
        standardDynamicRange: Bool
    ) {
        let device = MTLCreateSystemDefaultDevice()
        self.textures = Self.makeMetalTextures(
            device: device,
            renderBuffers: renderBuffers,
            width: width,
            height: height,
            pixelFormat: Self.pixelFormatForDynamicRange(standardDynamicRange)
        )
        self.receiver = Self.makeReceiver(
            device: device,
            diffuseTexture: diffuseTexture,
            specularTexture: specularTexture,
            memoryOwner: memoryOwner,
            standardDynamicRange: standardDynamicRange
        )
        self.standardDynamicRange = standardDynamicRange
        self.renderBuffers = renderBuffers
        #if ENABLE_SPATIAL_PORTAL
        self.device = device
        #endif
    }

    private static func makeReceiver(
        device: (any MTLDevice)?,
        diffuseTexture: consuming WebModel.ImageAsset,
        specularTexture: consuming WebModel.ImageAsset,
        memoryOwner: task_id_token_t,
        standardDynamicRange: Bool
    ) -> WKBridgeReceiver? {
        guard let device else {
            return nil
        }
        let configuration = WKBridgeUSDConfiguration(device: device, memoryOwner: memoryOwner)
        let diffuseAsset = convert(diffuseTexture)
        let specularAsset = convert(specularTexture)
        configuration.standardDynamicRange = standardDynamicRange
        let ready = WebMeshSetUpWait.run(.standaloneResources, configuration)
        ready.createMaterialCompiler()
        let configured = WebMeshSetUpWait.run(.rendererResources, ready)
        configured.createRenderer()
        do {
            return try WKBridgeReceiver(
                configuration: configured,
                diffuseAsset: diffuseAsset,
                specularAsset: specularAsset
            )
        } catch {
            logAlways("Could not initialize USD renderer: \(error)\n") {
                genericLog.log("Could not initialize USD renderer: \(String(describing: error), privacy: .public)")
            }
            return nil
        }
    }

    func setLabel(_ label: WTF.String) {
        // FIXME: Implement this.
    }

    func updateModel(nodeID: WebCore.NodeIdentifier, descriptors: borrowing WebModel.VectorUpdateMeshDescriptor) throws(InvalidMessage) {
        guard descriptors.size() != 0 else {
            return
        }
        var updates: [WKBridgeUpdateMesh] = []
        updates.reserveCapacity(Int(descriptors.size()))
        for descriptor in descriptors {
            updates.append(try messageChecked(convert(descriptor)))
        }
        guard let receiver else {
            return
        }
        receiver.updateMesh(updates, forNode: nodeID.toUInt64())
        meshDataExists = true
    }

    func updateTexture(_ descriptors: consuming WebModel.VectorUpdateTextureDescriptor) throws(InvalidMessage) -> Bool {
        var updates: [WKBridgeUpdateTexture] = []
        updates.reserveCapacity(Int(descriptors.size()))
        for descriptor in descriptors {
            let converted = convert(descriptor)
            try messageCheck(orReply: false) { converted != nil }
            guard let converted else {
                return false
            }
            updates.append(converted)
        }
        guard let receiver else {
            return false
        }
        receiver.updateTexture(updates)
        return true
    }

    func updateMaterial(_ descriptors: consuming WebModel.VectorUpdateMaterialDescriptor) throws(InvalidMessage) -> Bool {
        var updates: [WKBridgeUpdateMaterial] = []
        updates.reserveCapacity(Int(descriptors.size()))
        for descriptor in descriptors {
            let converted = convert(descriptor)
            try messageCheck(orReply: false) { converted != nil }
            guard let converted else {
                return false
            }
            updates.append(converted)
        }
        guard let receiver else {
            return false
        }
        receiver.updateMaterial(updates)
        return true
    }

    func render(textureIndex: UInt32, completion: @escaping @Sendable (Bool) -> Void) {
        guard meshDataExists else {
            completion(false)
            return
        }
        guard Int(textureIndex) < textures.count else {
            completion(false)
            return
        }
        let modelBacking = textures[Int(textureIndex)]
        // Without a receiver or a command buffer nothing renders and the completion is never called.
        guard let receiver, let commandBuffer = receiver.commandBuffer() else {
            return
        }
        commandBuffer.addCompletedHandler { completed in
            completion(completed.status == .completed)
        }
        receiver.render(with: modelBacking, commandBuffer: commandBuffer)
    }

    func setEntityTransform(_ transform: WebModel.Float4x4) {
        receiver?.setTransform(transform.v)
    }

    #if ENABLE_SPATIAL_PORTAL
    func setPortalChildTransform(nodeID: WebCore.NodeIdentifier, transform: WebModel.Float4x4) {
        receiver?.setTransform(transform.v, forNode: nodeID.toUInt64())
    }

    func updatePortalContentTexture(
        _ identifier: borrowing WebModel.TypedResourceId,
        surface: IOSurfaceRef?,
        isOpaque: Bool,
        bufferIdentifier: UInt64
    ) -> Bool {
        guard let receiver, let convertedIdentifier = convert(identifier) else {
            return false
        }
        let texture: any MTLTexture
        if let existing = portalContentTextures[bufferIdentifier] {
            texture = existing
        } else {
            guard let surface, let device else {
                return false
            }
            let width = IOSurfaceGetWidth(surface)
            let height = IOSurfaceGetHeight(surface)
            guard width != 0, height != 0, width <= WKBridgeMaximumTextureDimension, height <= WKBridgeMaximumTextureDimension
            else {
                return false
            }
            guard let pixelFormat = metalPixelFormatForPortalContent(surface) else {
                return false
            }
            let descriptor = MTLTextureDescriptor.texture2DDescriptor(
                pixelFormat: pixelFormat,
                width: width,
                height: height,
                mipmapped: false
            )
            guard let made = device.makeTexture(descriptor: descriptor, iosurface: surface, plane: 0) else {
                return false
            }
            portalContentTextures[bufferIdentifier] = made
            texture = made
        }
        return receiver.updatePortalContentTexture(convertedIdentifier, texture: texture, forceOpaque: isOpaque)
    }

    func removePortalContentTexture(_ bufferIdentifier: UInt64) {
        portalContentTextures[bufferIdentifier] = nil
    }

    func clearPortalContentTextures() {
        portalContentTextures.removeAll()
    }
    #endif

    func removeModel(nodeID: WebCore.NodeIdentifier) {
        receiver?.removeNode(nodeID.toUInt64())
    }

    func setFOV(_ fovY: Float) {
        receiver?.setFOV(fovY)
    }

    func play(_ playing: Bool) {
        receiver?.setPlaying(playing)
    }

    func setEnvironmentMap(_ descriptor: consuming WebModel.UpdateTextureDescriptor) throws(InvalidMessage) {
        let converted = try messageChecked(convert(descriptor))
        guard let receiver else {
            return
        }
        receiver.setEnvironmentMap(converted)
    }

    #if ENABLE_SPATIAL_PORTAL
    func setDefaultEnvironmentMap() {
        receiver?.setDefaultEnvironmentMap()
    }

    func removeEnvironmentMap() {
        receiver?.removeEnvironmentMap()
    }
    #endif

    func updateContentsHeadroom(_ headroom: Float) {
        #if HAVE_SUPPORT_HDR_DISPLAY
        for renderBuffer in renderBuffers {
            renderBuffer.setContentEDRHeadroom(headroom)
        }
        #endif
    }

    var renderBufferCount: Int {
        renderBuffers.count
    }

    func renderBufferSurface(at index: Int) -> IOSurfaceRef {
        renderBuffers[index].surface
    }

    func updateRenderBuffers(width: UInt32, height: UInt32, renderBuffers: [IOSurfaceCore]) {
        textures = Self.makeMetalTextures(
            device: MTLCreateSystemDefaultDevice(),
            renderBuffers: renderBuffers,
            width: width,
            height: height,
            pixelFormat: Self.pixelFormatForDynamicRange(standardDynamicRange)
        )
        self.renderBuffers = renderBuffers
    }

    func processRemovals(
        mesh meshRemovals: consuming WebModel.VectorTypedResourceId,
        material materialRemovals: consuming WebModel.VectorTypedResourceId,
        texture textureRemovals: consuming WebModel.VectorTypedResourceId
    ) throws(InvalidMessage) -> Bool {
        let meshes = convert(meshRemovals)
        let materials = convert(materialRemovals)
        let textures = convert(textureRemovals)
        try messageCheck(orReply: false) { meshes != nil && materials != nil && textures != nil }
        guard let receiver, let meshes, let materials, let textures else {
            return false
        }
        return receiver.processRemovals(meshes, materialRemovals: materials, textureRemovals: textures)
    }

    private static func pixelFormatForDynamicRange(_ standardRange: Bool) -> MTLPixelFormat {
        standardRange ? .bgra8Unorm : .rgba16Float
    }

    private static func makeMetalTextures(
        device: (any MTLDevice)?,
        renderBuffers: [IOSurfaceCore],
        width: UInt32,
        height: UInt32,
        pixelFormat: MTLPixelFormat
    ) -> [any MTLTexture] {
        guard !renderBuffers.isEmpty, let device,
            width != 0, height != 0,
            Int(width) <= WKBridgeMaximumTextureDimension,
            Int(height) <= WKBridgeMaximumTextureDimension
        else {
            return []
        }
        let descriptor = MTLTextureDescriptor.texture2DDescriptor(
            pixelFormat: pixelFormat,
            width: Int(width),
            height: Int(height),
            mipmapped: false
        )
        return renderBuffers.compactMap { renderBuffer in
            device.makeTexture(descriptor: descriptor, iosurface: renderBuffer.surface, plane: 0)
        }
    }
}

#if ENABLE_SPATIAL_PORTAL
private func metalPixelFormatForPortalContent(_ surface: IOSurfaceRef) -> MTLPixelFormat? {
    switch IOSurfaceGetPixelFormat(surface) {
    case kCVPixelFormatType_32BGRA, kCVPixelFormatType_Lossless_32BGRA:
        return .bgra8Unorm
    default:
        return nil
    }
}
#endif

private let genericLog = Logger(subsystem: "com.apple.WebKit", category: "Generic")

// Logs as WTFLogAlways() does: `toGenericLog` logs the text with its format to the WebKit subsystem's generic log when
// WTF forwards standard error there, and the text always goes to standard error.
//
// FIXME: Share one helper and Logger with Sandbox.swift's logAlways(_:toGenericLog:) and MachMessage.swift's
// logToStandardError(_:toGenericLog:). WebKit's Swift cannot import the WebKitPlatform module, which needs
// WebKit_Platform_IPC; no radar tracks that yet.
private func logAlways(_ line: String, toGenericLog: () -> Void) {
    if IPC.forwardsStandardErrorToOSLog() {
        toGenericLog()
    }
    try? FileHandle.standardError.write(contentsOf: Data(line.utf8))
}

// A configuration handed between the thread that sets the backend up and the task that runs a step of it.
private final class WebMeshSetUpHandOff: Sendable {
    private let configuration: Mutex<WKBridgeUSDConfiguration?>

    init(_ configuration: consuming sending WKBridgeUSDConfiguration) {
        self.configuration = Mutex(configuration)
    }

    // The configuration, the first time only. The slot is given a new value, so the one taken is not the slot's.
    func take() -> sending WKBridgeUSDConfiguration? {
        configuration.withLock { configuration in
            let taken = configuration
            configuration = nil
            return taken
        }
    }
}

// CreateModelBacking replies synchronously, so each set-up step of the backend's configuration runs on a task and is waited
// for on a semaphore.
private final class WebMeshSetUpWait: Sendable {
    enum Step {
        case standaloneResources
        case rendererResources
    }

    private let input: WebMeshSetUpHandOff
    private let output = Mutex<WebMeshSetUpHandOff?>(nil)
    private let done = DispatchSemaphore(value: 0)

    private init(_ configuration: consuming sending WKBridgeUSDConfiguration) {
        self.input = WebMeshSetUpHandOff(configuration)
    }

    static func run(_ step: Step, _ configuration: consuming sending WKBridgeUSDConfiguration) -> sending WKBridgeUSDConfiguration {
        let wait = WebMeshSetUpWait(configuration)
        Task { await wait.perform(step) }
        wait.done.wait()
        guard let configured = wait.output.withLock({ $0.take() })?.take() else {
            preconditionFailure("The set-up step kept the configuration")
        }
        return configured
    }

    private func perform(_ step: Step) async {
        guard let configuration = input.take() else {
            preconditionFailure("The set-up step has no configuration")
        }
        switch step {
        case .standaloneResources:
            await configuration.makeStandaloneResources()
        case .rendererResources:
            await configuration.makeRendererResources()
        }
        let configured = WebMeshSetUpHandOff(configuration)
        output.withLock { $0 = configured }
        done.signal()
    }
}

#endif
