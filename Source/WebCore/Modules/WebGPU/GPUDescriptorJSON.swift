// Copyright (C) 2026 Apple Inc. All rights reserved.
// Copyright (C) 2026 Devin Rousso <webkit@devinrousso.com>. All rights reserved.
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

internal import CxxStdlib
internal import WebCore_Private.Core.GPUDescriptorJSON
internal import wtf
internal import wtf.Core.JSONValues

extension WTF.JSONImpl.Object {
    fileprivate func set(_ key: Swift.String, _ value: WTF.String) {
        setString(asciiString(key), value)
    }

    fileprivate func set(_ key: Swift.String, _ value: Swift.String) {
        set(key, asciiString(value))
    }

    fileprivate func set(_ key: Swift.String, _ value: Double) {
        setDouble(asciiString(key), value)
    }

    fileprivate func set(_ key: Swift.String, _ value: Bool) {
        setBoolean(asciiString(key), value)
    }

    fileprivate func set(_ key: Swift.String, object: WebCore.RefJSONObject) {
        WebCore.setJSONObject(self, asciiString(key), object)
    }

    fileprivate func set(_ key: Swift.String, array: WebCore.RefJSONArray) {
        WebCore.setJSONArray(self, asciiString(key), array)
    }

    fileprivate func set(_ key: Swift.String, color: borrowing WebCore.GPUColor) {
        if WebCore.gpuVariantIsSequence(color) {
            let array = WTF.JSONImpl.Array.create()
            for index in 0..<WebCore.gpuVariantSequenceSize(color) {
                array.get().pushDouble(WebCore.gpuVariantSequenceItem(color, index))
            }
            set(key, array: array)
        } else {
            set(key, object: WebCore.toJSON(WebCore.gpuVariantDictionary(color)))
        }
    }

    fileprivate func set(_ key: Swift.String, extent: borrowing WebCore.GPUExtent3D) {
        if WebCore.gpuVariantIsSequence(extent) {
            let array = WTF.JSONImpl.Array.create()
            for index in 0..<WebCore.gpuVariantSequenceSize(extent) {
                array.get().pushDouble(WebCore.gpuVariantSequenceItem(extent, index))
            }
            set(key, array: array)
        } else {
            set(key, object: WebCore.toJSON(WebCore.gpuVariantDictionary(extent)))
        }
    }

    fileprivate func set(_ key: Swift.String, origin: borrowing WebCore.GPUOrigin2D) {
        if WebCore.gpuVariantIsSequence(origin) {
            let array = WTF.JSONImpl.Array.create()
            for index in 0..<WebCore.gpuVariantSequenceSize(origin) {
                array.get().pushDouble(WebCore.gpuVariantSequenceItem(origin, index))
            }
            set(key, array: array)
        } else {
            set(key, object: WebCore.toJSON(WebCore.gpuVariantDictionary(origin)))
        }
    }

    fileprivate func set(_ key: Swift.String, origin: borrowing WebCore.GPUOrigin3D) {
        if WebCore.gpuVariantIsSequence(origin) {
            let array = WTF.JSONImpl.Array.create()
            for index in 0..<WebCore.gpuVariantSequenceSize(origin) {
                array.get().pushDouble(WebCore.gpuVariantSequenceItem(origin, index))
            }
            set(key, array: array)
        } else {
            set(key, object: WebCore.toJSON(WebCore.gpuVariantDictionary(origin)))
        }
    }
}

extension WTF.JSONImpl.Array {
    fileprivate func push(_ value: WTF.String) {
        pushString(value)
    }

    fileprivate func push(object: WebCore.RefJSONObject) {
        WebCore.pushJSONObject(self, object)
    }

    fileprivate func pushNull() {
        pushValue(consuming: WTF.JSONImpl.Value.null())
    }
}

private func labeledJSON(_ label: WTF.String) -> WebCore.RefJSONObject {
    let json = WTF.JSONImpl.Object.create()
    if !label.isNull() {
        json.get().set("label", label)
    }
    return json
}

private func addLayout(_ layout: WebCore.GPULayoutMode, to json: WebCore.RefJSONObject) -> WebCore.RefJSONObject {
    // `GPUPipelineLayout` is not JSON serializable.
    if WebCore.gpuLayoutIsAuto(layout) {
        json.get().set("layout", "auto")
    }
    return json
}

private func layoutJSON(_ label: WTF.String, _ layout: WebCore.GPULayoutMode) -> WebCore.RefJSONObject {
    addLayout(layout, to: labeledJSON(label))
}

extension WebCore {
    @cxx
    @implementation
    static func toJSON(_ descriptor: WebCore.GPUObjectDescriptorBase) -> WebCore.RefJSONObject {
        labeledJSON(descriptor.label)
    }

    @cxx
    @implementation
    static func toJSON(_ entry: WebCore.GPUBindGroupLayoutEntry) -> WebCore.RefJSONObject {
        let json = WTF.JSONImpl.Object.create()
        json.get().set("binding", Double(entry.binding))
        json.get().set("visibility", Double(entry.visibility))
        if let buffer = Optional(fromCxx: entry.buffer) {
            json.get().set("buffer", object: toJSON(buffer))
        }
        if let sampler = Optional(fromCxx: entry.sampler) {
            json.get().set("sampler", object: toJSON(sampler))
        }
        if let texture = Optional(fromCxx: entry.texture) {
            json.get().set("texture", object: toJSON(texture))
        }
        if let storageTexture = Optional(fromCxx: entry.storageTexture) {
            json.get().set("storageTexture", object: toJSON(storageTexture))
        }
        if let externalTexture = Optional(fromCxx: entry.externalTexture) {
            json.get().set("externalTexture", object: toJSON(externalTexture))
        }
        return json
    }

    static func toJSON(_ component: WebCore.GPUBlendComponent) -> WebCore.RefJSONObject {
        let json = WTF.JSONImpl.Object.create()
        json.get().set("operation", gpuEnumName(component.operation))
        json.get().set("srcFactor", gpuEnumName(component.srcFactor))
        json.get().set("dstFactor", gpuEnumName(component.dstFactor))
        return json
    }

    static func toJSON(_ state: WebCore.GPUBlendState) -> WebCore.RefJSONObject {
        let json = WTF.JSONImpl.Object.create()
        json.get().set("color", object: toJSON(state.color))
        json.get().set("alpha", object: toJSON(state.alpha))
        return json
    }

    static func toJSON(_ layout: WebCore.GPUBufferBindingLayout) -> WebCore.RefJSONObject {
        let json = WTF.JSONImpl.Object.create()
        json.get().set("type", gpuEnumName(layout.type))
        json.get().set("hasDynamicOffset", layout.hasDynamicOffset)
        json.get().set("minBindingSize", Double(layout.minBindingSize))
        return json
    }

    @cxx
    @implementation
    static func toJSON(_ descriptor: WebCore.GPUBufferDescriptor) -> WebCore.RefJSONObject {
        let json = labeledJSON(descriptor.label)
        json.get().set("size", Double(descriptor.size))
        json.get().set("usage", Double(descriptor.usage))
        json.get().set("mappedAtCreation", descriptor.mappedAtCreation)
        return json
    }

    @cxx
    @implementation
    static func toJSON(_ dict: WebCore.GPUColorDict) -> WebCore.RefJSONObject {
        let json = WTF.JSONImpl.Object.create()
        json.get().set("r", dict.r)
        json.get().set("g", dict.g)
        json.get().set("b", dict.b)
        json.get().set("a", dict.a)
        return json
    }

    static func toJSON(_ state: WebCore.GPUColorTargetState) -> WebCore.RefJSONObject {
        let json = WTF.JSONImpl.Object.create()
        json.get().set("format", gpuEnumName(state.format))
        if let blend = Optional(fromCxx: state.blend) {
            json.get().set("blend", object: toJSON(blend))
        }
        json.get().set("writeMask", Double(state.writeMask))
        return json
    }

    @cxx
    @implementation
    static func toJSON(_ descriptor: WebCore.GPUComputePassDescriptor) -> WebCore.RefJSONObject {
        let json = labeledJSON(descriptor.label)
        if let timestampWrites = Optional(fromCxx: descriptor.timestampWrites) {
            json.get().set("timestampWrites", object: toJSON(timestampWrites))
        }
        return json
    }

    @cxx
    @implementation
    static func toJSON(_ timestampWrites: WebCore.GPUComputePassTimestampWrites) -> WebCore.RefJSONObject {
        let json = WTF.JSONImpl.Object.create()
        // `GPUQuerySet` is not JSON serializable.
        if let index = Optional(fromCxx: timestampWrites.beginningOfPassWriteIndex) {
            json.get().set("beginningOfPassWriteIndex", Double(index))
        }
        if let index = Optional(fromCxx: timestampWrites.endOfPassWriteIndex) {
            json.get().set("endOfPassWriteIndex", Double(index))
        }
        return json
    }

    static func toJSON(_ state: WebCore.GPUDepthStencilState) -> WebCore.RefJSONObject {
        let json = WTF.JSONImpl.Object.create()
        json.get().set("format", gpuEnumName(state.format))
        if let depthWriteEnabled = Optional(fromCxx: state.depthWriteEnabled) {
            json.get().set("depthWriteEnabled", depthWriteEnabled)
        }
        if let depthCompare = Optional(fromCxx: state.depthCompare) {
            json.get().set("depthCompare", gpuEnumName(depthCompare))
        }
        if let stencilFront = Optional(fromCxx: state.stencilFront) {
            json.get().set("stencilFront", object: toJSON(stencilFront))
        }
        if let stencilBack = Optional(fromCxx: state.stencilBack) {
            json.get().set("stencilBack", object: toJSON(stencilBack))
        }
        json.get().set("stencilReadMask", Double(state.stencilReadMask))
        json.get().set("stencilWriteMask", Double(state.stencilWriteMask))
        json.get().set("depthBias", Double(state.depthBias))
        json.get().set("depthBiasSlopeScale", Double(state.depthBiasSlopeScale))
        json.get().set("depthBiasClamp", Double(state.depthBiasClamp))
        return json
    }

    @cxx
    @implementation
    static func toJSON(_ destination: WebCore.GPUDrawElementImageDestination) -> WebCore.RefJSONObject {
        let json = imageCopyTextureTaggedJSON(
            destination.mipLevel,
            Optional(fromCxx: destination.origin),
            destination.aspect,
            destination.colorSpace,
            destination.premultipliedAlpha
        )
        if let size = Optional(fromCxx: destination.size) {
            json.get().set("size", extent: size)
        }
        return json
    }

    @cxx
    @implementation
    static func toJSON(_ source: WebCore.GPUDrawElementImageSource) -> WebCore.RefJSONObject {
        let json = WTF.JSONImpl.Object.create()
        // `CanvasElementImageSource` is not JSON serializable.
        if let sourceX = Optional(fromCxx: source.sourceX) {
            json.get().set("sourceX", Double(sourceX))
        }
        if let sourceY = Optional(fromCxx: source.sourceY) {
            json.get().set("sourceY", Double(sourceY))
        }
        if let sourceWidth = Optional(fromCxx: source.sourceWidth) {
            json.get().set("sourceWidth", Double(sourceWidth))
        }
        if let sourceHeight = Optional(fromCxx: source.sourceHeight) {
            json.get().set("sourceHeight", Double(sourceHeight))
        }
        return json
    }

    @cxx
    @implementation
    static func toJSON(_ dict: WebCore.GPUExtent3DDict) -> WebCore.RefJSONObject {
        let json = WTF.JSONImpl.Object.create()
        json.get().set("width", Double(dict.width))
        json.get().set("height", Double(dict.height))
        json.get().set("depthOrArrayLayers", Double(dict.depthOrArrayLayers))
        return json
    }

    static func toJSON(_ layout: WebCore.GPUExternalTextureBindingLayout) -> WebCore.RefJSONObject {
        WTF.JSONImpl.Object.create()
    }

    @cxx
    @implementation
    static func toJSON(_ state: WebCore.GPUFragmentState) -> WebCore.RefJSONObject {
        let json = programmableStageJSON(state.entryPoint, state.constants.size()) {
            (state.constants[$0].key, state.constants[$0].value)
        }
        let targets = WTF.JSONImpl.Array.create()
        // FIXME: Swift cannot iterate a WTF::Vector member of a C++ value with for-in.
        for index in 0..<state.targets.size() {
            let target = state.targets[index]
            if let target = Optional(fromCxx: target) {
                targets.get().push(object: toJSON(target))
            } else {
                targets.get().pushNull()
            }
        }
        json.get().set("targets", array: targets)
        return json
    }

    @cxx
    @implementation
    static func toJSON(_ imageCopyBuffer: WebCore.GPUImageCopyBuffer) -> WebCore.RefJSONObject {
        // `GPUBuffer` is not JSON serializable.
        imageDataLayoutJSON(
            imageCopyBuffer.offset,
            Optional(fromCxx: imageCopyBuffer.bytesPerRow),
            Optional(fromCxx: imageCopyBuffer.rowsPerImage)
        )
    }

    @cxx
    @implementation
    static func toJSON(_ descriptor: WebCore.GPUExternalTextureDescriptor) -> WebCore.RefJSONObject {
        let json = labeledJSON(descriptor.label)
        // `GPUVideoSource` is not JSON serializable.
        json.get().set("colorSpace", gpuEnumName(descriptor.colorSpace))
        return json
    }

    @cxx
    @implementation
    static func toJSON(_ imageCopyExternalImage: WebCore.GPUImageCopyExternalImage) -> WebCore.RefJSONObject {
        let json = WTF.JSONImpl.Object.create()
        // `SourceType` is not JSON serializable.
        if let origin = Optional(fromCxx: imageCopyExternalImage.origin) {
            json.get().set("origin", origin: origin)
        }
        json.get().set("flipY", imageCopyExternalImage.flipY)
        return json
    }

    private static func imageCopyTextureJSON(
        _ mipLevel: WebCore.GPUIntegerCoordinate,
        _ origin: WebCore.GPUOrigin3D?,
        _ aspect: WebCore.GPUTextureAspect
    ) -> WebCore.RefJSONObject {
        let json = WTF.JSONImpl.Object.create()
        // `GPUTexture` is not JSON serializable.
        json.get().set("mipLevel", Double(mipLevel))
        if let origin {
            json.get().set("origin", origin: origin)
        }
        json.get().set("aspect", gpuEnumName(aspect))
        return json
    }

    private static func imageCopyTextureTaggedJSON(
        _ mipLevel: WebCore.GPUIntegerCoordinate,
        _ origin: WebCore.GPUOrigin3D?,
        _ aspect: WebCore.GPUTextureAspect,
        _ colorSpace: WebCore.PredefinedColorSpace,
        _ premultipliedAlpha: Bool
    ) -> WebCore.RefJSONObject {
        let json = imageCopyTextureJSON(mipLevel, origin, aspect)
        json.get().set("colorSpace", gpuEnumName(colorSpace))
        json.get().set("premultipliedAlpha", premultipliedAlpha)
        return json
    }

    @cxx
    @implementation
    static func toJSON(_ imageCopyTexture: WebCore.GPUImageCopyTexture) -> WebCore.RefJSONObject {
        imageCopyTextureJSON(imageCopyTexture.mipLevel, Optional(fromCxx: imageCopyTexture.origin), imageCopyTexture.aspect)
    }

    @cxx
    @implementation
    static func toJSON(_ imageCopyTexture: WebCore.GPUImageCopyTextureTagged) -> WebCore.RefJSONObject {
        imageCopyTextureTaggedJSON(
            imageCopyTexture.mipLevel,
            Optional(fromCxx: imageCopyTexture.origin),
            imageCopyTexture.aspect,
            imageCopyTexture.colorSpace,
            imageCopyTexture.premultipliedAlpha
        )
    }

    private static func imageDataLayoutJSON(
        _ offset: WebCore.GPUSize64,
        _ bytesPerRow: WebCore.GPUSize32?,
        _ rowsPerImage: WebCore.GPUSize32?
    ) -> WebCore.RefJSONObject {
        let json = WTF.JSONImpl.Object.create()
        json.get().set("offset", Double(offset))
        if let bytesPerRow {
            json.get().set("bytesPerRow", Double(bytesPerRow))
        }
        if let rowsPerImage {
            json.get().set("rowsPerImage", Double(rowsPerImage))
        }
        return json
    }

    @cxx
    @implementation
    static func toJSON(_ layout: WebCore.GPUImageDataLayout) -> WebCore.RefJSONObject {
        imageDataLayoutJSON(layout.offset, Optional(fromCxx: layout.bytesPerRow), Optional(fromCxx: layout.rowsPerImage))
    }

    static func toJSON(_ state: WebCore.GPUMultisampleState) -> WebCore.RefJSONObject {
        let json = WTF.JSONImpl.Object.create()
        json.get().set("count", Double(state.count))
        json.get().set("mask", Double(state.mask))
        json.get().set("alphaToCoverageEnabled", state.alphaToCoverageEnabled)
        return json
    }

    static func toJSON(_ dict: WebCore.GPUOrigin2DDict) -> WebCore.RefJSONObject {
        let json = WTF.JSONImpl.Object.create()
        json.get().set("x", Double(dict.x))
        json.get().set("y", Double(dict.y))
        return json
    }

    static func toJSON(_ dict: WebCore.GPUOrigin3DDict) -> WebCore.RefJSONObject {
        let json = WTF.JSONImpl.Object.create()
        json.get().set("x", Double(dict.x))
        json.get().set("y", Double(dict.y))
        json.get().set("z", Double(dict.z))
        return json
    }

    @cxx
    @implementation
    static func toJSON(_ descriptor: WebCore.GPUPipelineDescriptorBase) -> WebCore.RefJSONObject {
        layoutJSON(descriptor.label, descriptor.layout)
    }

    static func toJSON(_ state: WebCore.GPUPrimitiveState) -> WebCore.RefJSONObject {
        let json = WTF.JSONImpl.Object.create()
        json.get().set("topology", gpuEnumName(state.topology))
        if let stripIndexFormat = Optional(fromCxx: state.stripIndexFormat) {
            json.get().set("stripIndexFormat", gpuEnumName(stripIndexFormat))
        }
        json.get().set("frontFace", gpuEnumName(state.frontFace))
        json.get().set("cullMode", gpuEnumName(state.cullMode))
        json.get().set("unclippedDepth", state.unclippedDepth)
        return json
    }

    // FIXME: (rdar://170854276) Swift cannot spell a C++ class template instantiation.
    private static func programmableStageJSON(
        _ entryPoint: WTF.String,
        _ constantCount: Int,
        _ constant: (Int) -> (WTF.String, Double)
    ) -> WebCore.RefJSONObject {
        let json = WTF.JSONImpl.Object.create()
        // `GPUShaderModule` is not JSON serializable.
        if !entryPoint.isNull() {
            json.get().set("entryPoint", entryPoint)
        }
        if constantCount != 0 {
            let constants = WTF.JSONImpl.Object.create()
            for index in 0..<constantCount {
                let (key, value) = constant(index)
                constants.get().setDouble(key, value)
            }
            json.get().set("constants", object: constants)
        }
        return json
    }

    @cxx
    @implementation
    static func toJSON(_ stage: WebCore.GPUProgrammableStage) -> WebCore.RefJSONObject {
        programmableStageJSON(stage.entryPoint, stage.constants.size()) { (stage.constants[$0].key, stage.constants[$0].value) }
    }

    @cxx
    @implementation
    static func toJSON(_ descriptor: WebCore.GPUQuerySetDescriptor) -> WebCore.RefJSONObject {
        let json = labeledJSON(descriptor.label)
        json.get().set("type", gpuEnumName(descriptor.type))
        json.get().set("count", Double(descriptor.count))
        return json
    }

    @cxx
    @implementation
    static func toJSON(_ descriptor: WebCore.GPURenderBundleEncoderDescriptor) -> WebCore.RefJSONObject {
        let json = labeledJSON(descriptor.label)
        let colorFormats = WTF.JSONImpl.Array.create()
        // FIXME: Swift cannot iterate a WTF::Vector member of a C++ value with for-in,
        // and accessing base-class Vector fields triggers a ClangImporter SourceLocation assertion.
        for index in 0..<descriptor.colorFormatCount() {
            if let colorFormat = Optional(fromCxx: descriptor.colorFormatAt(index)) {
                colorFormats.get().push(gpuEnumName(colorFormat))
            } else {
                colorFormats.get().pushNull()
            }
        }
        json.get().set("colorFormats", array: colorFormats)
        if let depthStencilFormat = Optional(fromCxx: descriptor.depthStencilFormat) {
            json.get().set("depthStencilFormat", gpuEnumName(depthStencilFormat))
        }
        json.get().set("sampleCount", Double(descriptor.sampleCount))
        json.get().set("depthReadOnly", descriptor.depthReadOnly)
        json.get().set("stencilReadOnly", descriptor.stencilReadOnly)
        return json
    }

    @cxx
    @implementation
    static func toJSON(_ colorAttachment: WebCore.GPURenderPassColorAttachment) -> WebCore.RefJSONObject {
        let json = WTF.JSONImpl.Object.create()
        // `GPURenderPassColorAttachmentView` is not JSON serializable.
        if let depthSlice = Optional(fromCxx: colorAttachment.depthSlice) {
            json.get().set("depthSlice", Double(depthSlice))
        }
        // `GPURenderPassResolveAttachmentView` is not JSON serializable.
        if let clearValue = Optional(fromCxx: colorAttachment.clearValue) {
            json.get().set("clearValue", color: clearValue)
        }
        json.get().set("loadOp", gpuEnumName(colorAttachment.loadOp))
        json.get().set("storeOp", gpuEnumName(colorAttachment.storeOp))
        return json
    }

    @cxx
    @implementation
    static func toJSON(_ attachment: WebCore.GPURenderPassDepthStencilAttachment) -> WebCore.RefJSONObject {
        let json = WTF.JSONImpl.Object.create()
        // `GPURenderPassDepthAttachmentView` is not JSON serializable.
        if let depthClearValue = Optional(fromCxx: attachment.depthClearValue) {
            json.get().set("depthClearValue", Double(depthClearValue))
        }
        if let depthLoadOp = Optional(fromCxx: attachment.depthLoadOp) {
            json.get().set("depthLoadOp", gpuEnumName(depthLoadOp))
        }
        if let depthStoreOp = Optional(fromCxx: attachment.depthStoreOp) {
            json.get().set("depthStoreOp", gpuEnumName(depthStoreOp))
        }
        json.get().set("depthReadOnly", attachment.depthReadOnly)
        json.get().set("stencilClearValue", Double(attachment.stencilClearValue))
        if let stencilLoadOp = Optional(fromCxx: attachment.stencilLoadOp) {
            json.get().set("stencilLoadOp", gpuEnumName(stencilLoadOp))
        }
        if let stencilStoreOp = Optional(fromCxx: attachment.stencilStoreOp) {
            json.get().set("stencilStoreOp", gpuEnumName(stencilStoreOp))
        }
        json.get().set("stencilReadOnly", attachment.stencilReadOnly)
        return json
    }

    @cxx
    @implementation
    static func toJSON(_ timestampWrites: WebCore.GPURenderPassTimestampWrites) -> WebCore.RefJSONObject {
        let json = WTF.JSONImpl.Object.create()
        // `GPUQuerySet` is not JSON serializable.
        if let index = Optional(fromCxx: timestampWrites.beginningOfPassWriteIndex) {
            json.get().set("beginningOfPassWriteIndex", Double(index))
        }
        if let index = Optional(fromCxx: timestampWrites.endOfPassWriteIndex) {
            json.get().set("endOfPassWriteIndex", Double(index))
        }
        return json
    }

    @cxx
    @implementation
    static func toJSON(_ descriptor: WebCore.GPURenderPipelineDescriptor) -> WebCore.RefJSONObject {
        let json = layoutJSON(descriptor.label, descriptor.layout)
        json.get().set("vertex", object: toJSON(descriptor.vertex))
        if let primitive = Optional(fromCxx: descriptor.primitive) {
            json.get().set("primitive", object: toJSON(primitive))
        }
        if let depthStencil = Optional(fromCxx: descriptor.depthStencil) {
            json.get().set("depthStencil", object: toJSON(depthStencil))
        }
        if let multisample = Optional(fromCxx: descriptor.multisample) {
            json.get().set("multisample", object: toJSON(multisample))
        }
        if let fragment = Optional(fromCxx: descriptor.fragment) {
            json.get().set("fragment", object: toJSON(fragment))
        }
        return json
    }

    static func toJSON(_ layout: WebCore.GPUSamplerBindingLayout) -> WebCore.RefJSONObject {
        let json = WTF.JSONImpl.Object.create()
        json.get().set("type", gpuEnumName(layout.type))
        return json
    }

    @cxx
    @implementation
    static func toJSON(_ descriptor: WebCore.GPUSamplerDescriptor) -> WebCore.RefJSONObject {
        let json = labeledJSON(descriptor.label)
        json.get().set("addressModeU", gpuEnumName(descriptor.addressModeU))
        json.get().set("addressModeV", gpuEnumName(descriptor.addressModeV))
        json.get().set("addressModeW", gpuEnumName(descriptor.addressModeW))
        json.get().set("magFilter", gpuEnumName(descriptor.magFilter))
        json.get().set("minFilter", gpuEnumName(descriptor.minFilter))
        json.get().set("mipmapFilter", gpuEnumName(descriptor.mipmapFilter))
        json.get().set("lodMinClamp", Double(descriptor.lodMinClamp))
        json.get().set("lodMaxClamp", Double(descriptor.lodMaxClamp))
        if let compare = Optional(fromCxx: descriptor.compare) {
            json.get().set("compare", gpuEnumName(compare))
        }
        json.get().set("maxAnisotropy", Double(descriptor.maxAnisotropy))
        return json
    }

    @cxx
    @implementation
    static func toJSON(_ hint: WebCore.GPUShaderModuleCompilationHint) -> WebCore.RefJSONObject {
        addLayout(hint.layout, to: WTF.JSONImpl.Object.create())
    }

    static func toJSON(_ state: WebCore.GPUStencilFaceState) -> WebCore.RefJSONObject {
        let json = WTF.JSONImpl.Object.create()
        json.get().set("compare", gpuEnumName(state.compare))
        json.get().set("failOp", gpuEnumName(state.failOp))
        json.get().set("depthFailOp", gpuEnumName(state.depthFailOp))
        json.get().set("passOp", gpuEnumName(state.passOp))
        return json
    }

    static func toJSON(_ layout: WebCore.GPUStorageTextureBindingLayout) -> WebCore.RefJSONObject {
        let json = WTF.JSONImpl.Object.create()
        json.get().set("access", gpuEnumName(layout.access))
        json.get().set("format", gpuEnumName(layout.format))
        json.get().set("viewDimension", gpuEnumName(layout.viewDimension))
        return json
    }

    static func toJSON(_ layout: WebCore.GPUTextureBindingLayout) -> WebCore.RefJSONObject {
        let json = WTF.JSONImpl.Object.create()
        json.get().set("sampleType", gpuEnumName(layout.sampleType))
        json.get().set("viewDimension", gpuEnumName(layout.viewDimension))
        json.get().set("multisampled", layout.multisampled)
        return json
    }

    @cxx
    @implementation
    static func toJSON(_ descriptor: WebCore.GPUTextureDescriptor) -> WebCore.RefJSONObject {
        let json = labeledJSON(descriptor.label)
        json.get().set("size", extent: descriptor.size)
        json.get().set("mipLevelCount", Double(descriptor.mipLevelCount))
        json.get().set("sampleCount", Double(descriptor.sampleCount))
        json.get().set("dimension", gpuEnumName(descriptor.dimension))
        json.get().set("format", gpuEnumName(descriptor.format))
        json.get().set("usage", Double(descriptor.usage))

        let viewFormats = WTF.JSONImpl.Array.create()
        // FIXME: Swift cannot iterate a WTF::Vector member of a C++ value with for-in.
        for index in 0..<descriptor.viewFormats.size() {
            let viewFormat = descriptor.viewFormats[index]
            viewFormats.get().push(gpuEnumName(viewFormat))
        }
        json.get().set("viewFormats", array: viewFormats)
        return json
    }

    @cxx
    @implementation
    static func toJSON(_ descriptor: WebCore.GPUTextureViewDescriptor) -> WebCore.RefJSONObject {
        let json = labeledJSON(descriptor.label)
        if let format = Optional(fromCxx: descriptor.format) {
            json.get().set("format", gpuEnumName(format))
        }
        if let dimension = Optional(fromCxx: descriptor.dimension) {
            json.get().set("dimension", gpuEnumName(dimension))
        }
        json.get().set("usage", Double(descriptor.usage))
        json.get().set("aspect", gpuEnumName(descriptor.aspect))
        json.get().set("baseMipLevel", Double(descriptor.baseMipLevel))
        if let mipLevelCount = Optional(fromCxx: descriptor.mipLevelCount) {
            json.get().set("mipLevelCount", Double(mipLevelCount))
        }
        json.get().set("baseArrayLayer", Double(descriptor.baseArrayLayer))
        if let arrayLayerCount = Optional(fromCxx: descriptor.arrayLayerCount) {
            json.get().set("arrayLayerCount", Double(arrayLayerCount))
        }
        json.get().set("swizzle", descriptor.swizzle)
        return json
    }

    static func toJSON(_ attribute: WebCore.GPUVertexAttribute) -> WebCore.RefJSONObject {
        let json = WTF.JSONImpl.Object.create()
        json.get().set("format", gpuEnumName(attribute.format))
        json.get().set("offset", Double(attribute.offset))
        json.get().set("shaderLocation", Double(attribute.shaderLocation))
        return json
    }

    static func toJSON(_ layout: WebCore.GPUVertexBufferLayout) -> WebCore.RefJSONObject {
        let json = WTF.JSONImpl.Object.create()
        json.get().set("arrayStride", Double(layout.arrayStride))
        json.get().set("stepMode", gpuEnumName(layout.stepMode))

        let attributes = WTF.JSONImpl.Array.create()
        // FIXME: Swift cannot iterate a WTF::Vector member of a C++ value with for-in.
        for index in 0..<layout.attributes.size() {
            let attribute = layout.attributes[index]
            attributes.get().push(object: toJSON(attribute))
        }
        json.get().set("attributes", array: attributes)
        return json
    }

    @cxx
    @implementation
    static func toJSON(_ state: WebCore.GPUVertexState) -> WebCore.RefJSONObject {
        let json = programmableStageJSON(state.entryPoint, state.constants.size()) {
            (state.constants[$0].key, state.constants[$0].value)
        }
        if !state.buffers.isEmpty() {
            let buffers = WTF.JSONImpl.Array.create()
            // FIXME: Swift cannot iterate a WTF::Vector member of a C++ value with for-in.
            for index in 0..<state.buffers.size() {
                let buffer = state.buffers[index]
                if let buffer = Optional(fromCxx: buffer) {
                    buffers.get().push(object: toJSON(buffer))
                } else {
                    buffers.get().pushNull()
                }
            }
            json.get().set("buffers", array: buffers)
        }
        return json
    }
}
