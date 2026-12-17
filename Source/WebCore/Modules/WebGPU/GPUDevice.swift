// Copyright (C) 2021-2026 Apple Inc. All rights reserved.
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

internal import WebCore_Private.Core.ExceptionOr
internal import WebCore_Private.Core.GPUBuffer
internal import WebCore_Private.Core.GPUBufferDescriptor
internal import WebCore_Private.Core.GPUCommandEncoder
internal import WebCore_Private.Core.GPUCommandEncoderDescriptor
internal import WebCore_Private.Core.GPUDevice
internal import WebCore_Private.Core.GPUSampler
internal import WebCore_Private.Core.GPUSamplerDescriptor
internal import WebCore_Private.Core.GPUSupportedLimits
internal import WebCore_Private.Core.GPUTextureFormat
internal import WebCore_Private.Core.WebGPUCppAPI
internal import wtf
internal import wtf.Core.RAMSize
internal import wtf.Core.StdLibExtras

private func exception(_ code: WebCore.ExceptionCode, _ message: Swift.String) -> WebCore.Exception {
    WebCore.Exception(code, asciiString(message))
}

private func memoryCostIfAllocatable(_ memoryCost: UInt) -> Int {
    memoryCost <= UInt(bitPattern: WTF.ramSize()) ? Int(bitPattern: memoryCost) : 0
}

private func convertToBacking(_ samplerDescriptor: borrowing WebCore.OptionalGPUSamplerDescriptor) -> WebGPU.SamplerDescriptor {
    guard let descriptor = Optional(fromCxx: copy samplerDescriptor) else {
        return WebGPU.SamplerDescriptor(
            label: WTF.String(),
            addressModeU: .ClampToEdge,
            addressModeV: .ClampToEdge,
            addressModeW: .ClampToEdge,
            magFilter: .Nearest,
            minFilter: .Nearest,
            mipmapFilter: .Nearest,
            lodMinClamp: 0,
            lodMaxClamp: 32,
            compare: WebCore.OptionalWebGPUCompareFunction(),
            maxAnisotropy: 1
        )
    }
    return WebCore.convertToBacking(descriptor)
}

extension WebCore.GPUDevice {
    @cxx
    @implementation
    func requiredFeature(_ format: WebCore.GPUTextureFormat) -> WebCore.GPUDevice.FormatFeature {
        switch format {
        case .Depth32floatStencil8:
            return .Depth32floatStencil8
        // BC compressed formats usable if texture-compression-bc is both supported by the device/user agent and enabled in requestDevice.
        case .Bc1RgbaUnorm, .Bc1RgbaUnormSRGB, .Bc2RgbaUnorm, .Bc2RgbaUnormSRGB, .Bc3RgbaUnorm, .Bc3RgbaUnormSRGB,
            .Bc4RUnorm, .Bc4RSnorm, .Bc5RgUnorm, .Bc5RgSnorm, .Bc6hRgbUfloat, .Bc6hRgbFloat, .Bc7RgbaUnorm, .Bc7RgbaUnormSRGB:
            return .TextureCompressionBC
        // ETC2 compressed formats usable if texture-compression-etc2 is both supported by the device/user agent and enabled in requestDevice.
        case .Etc2Rgb8unorm, .Etc2Rgb8unormSRGB, .Etc2Rgb8a1unorm, .Etc2Rgb8a1unormSRGB, .Etc2Rgba8unorm, .Etc2Rgba8unormSRGB,
            .EacR11unorm, .EacR11snorm, .EacRg11unorm, .EacRg11snorm:
            return .TextureCompressionETC2
        // ASTC compressed formats usable if texture-compression-astc is both supported by the device/user agent and enabled in requestDevice.
        case .Astc4x4Unorm, .Astc4x4UnormSRGB, .Astc5x4Unorm, .Astc5x4UnormSRGB, .Astc5x5Unorm, .Astc5x5UnormSRGB,
            .Astc6x5Unorm, .Astc6x5UnormSRGB, .Astc6x6Unorm, .Astc6x6UnormSRGB, .Astc8x5Unorm, .Astc8x5UnormSRGB,
            .Astc8x6Unorm, .Astc8x6UnormSRGB, .Astc8x8Unorm, .Astc8x8UnormSRGB, .Astc10x5Unorm, .Astc10x5UnormSRGB,
            .Astc10x6Unorm, .Astc10x6UnormSRGB, .Astc10x8Unorm, .Astc10x8UnormSRGB, .Astc10x10Unorm, .Astc10x10UnormSRGB,
            .Astc12x10Unorm, .Astc12x10UnormSRGB, .Astc12x12Unorm, .Astc12x12UnormSRGB:
            return .TextureCompressionASTC
        case .R16unorm, .R16snorm, .Rg16unorm, .Rg16snorm, .Rgba16unorm, .Rgba16snorm:
            return .TextureFormatsTier1
        default:
            return .NoFeature
        }
    }

    @cxx
    @implementation
    func label() -> WTF.String {
        m_label
    }

    @cxx
    @implementation
    func features() -> WebCore.RefGPUSupportedFeatures {
        m_features
    }

    @cxx
    @implementation
    func limits() -> WebCore.RefGPUSupportedLimits {
        m_limits
    }

    @cxx
    @implementation
    func queue() -> WebCore.RefGPUQueue {
        m_queue
    }

    @cxx
    @implementation
    func adapterInfo() -> WebCore.RefGPUAdapterInfo {
        m_adapterInfo
    }

    @cxx
    @implementation
    func createBuffer(_ bufferDescriptor: WebCore.GPUBufferDescriptor) -> WebCore.ExceptionOrRefGPUBuffer {
        let bufferSize = bufferDescriptor.size
        if bufferDescriptor.mappedAtCreation {
            if bufferSize > limits().get().maxBufferSize() {
                return .init(
                    consuming: exception(
                        .RangeError,
                        "GPUDevice.createBuffer: mappedAtCreation = true and bufferSize(\(bufferSize)) exceeds max buffer size"
                    )
                )
            }
            if bufferSize % 4 != 0 {
                return .init(
                    consuming: exception(
                        .RangeError,
                        "GPUDevice.createBuffer: mappedAtCreation = true and bufferSize(\(bufferSize)) is not a multiple of 4"
                    )
                )
            }
        }

        let usage = bufferDescriptor.usage
        let mappedAtCreation = bufferDescriptor.mappedAtCreation
        let backingDescriptor = WebCore.convertToBacking(bufferDescriptor)
        // withExtendedLifetime keeps self, which owns the backing, alive until the call into the backing returns.
        guard let buffer = m_backing.get().createBuffer(backingDescriptor).get() else {
            return .init(consuming: exception(.InvalidStateError, "GPUDevice.createBuffer: Unable to create buffer."))
        }

        let result = WebCore.GPUBuffer.create(
            consuming: .init(buffer),
            Int(bitPattern: UInt(bufferSize)),
            usage,
            mappedAtCreation,
            consuming: backingDescriptor.label,
            self
        )
        if mappedAtCreation {
            addBufferToUnmap(result.get())
        }
        // A buffer over the device's limits is invalid, so it holds no memory.
        if bufferSize <= limits().get().maxBufferSize() {
            result.get().setMemoryCost(memoryCostIfAllocatable(UInt(bufferSize)))
        }
        // Safety: the set holds the buffer weakly, and its result is dropped.
        unsafe m_buffers.add(result.get()) // C++: Source/WebCore/Modules/WebGPU/GPUDevice.cpp:344
        didChangeBufferMemoryCost(result.get())
        return .init(consuming: result)
    }

    @cxx
    @implementation
    func createSampler(_ samplerDescriptor: WebCore.OptionalGPUSamplerDescriptor) -> WebCore.ExceptionOrRefGPUSampler {
        let backingDescriptor = convertToBacking(samplerDescriptor)
        guard let sampler = m_backing.get().createSampler(backingDescriptor).get() else {
            return .init(consuming: exception(.InvalidStateError, "GPUDevice.createSampler: Unable to create sampler."))
        }
        return .init(
            consuming: WebCore.GPUSampler.create(
                consuming: .init(sampler),
                consuming: Optional(fromCxx: samplerDescriptor).map(\.label) ?? WTF.String(),
                self
            )
        )
    }

    @cxx
    @implementation
    func addBufferToUnmap(_ buffer: WebCore.GPUBuffer) {
        // Safety: the set holds the buffer weakly, and its result is dropped.
        unsafe m_buffersToUnmap.add(buffer) // C++: Source/WebCore/Modules/WebGPU/GPUDevice.cpp:219
    }

    @cxx
    @implementation
    func removeBufferToUnmap(_ buffer: WebCore.GPUBuffer) {
        // Safety: the set holds the buffer weakly, and returns only whether it held it.
        unsafe m_buffersToUnmap.remove(buffer) // C++: Source/WebCore/Modules/WebGPU/GPUDevice.cpp:224
    }
}
