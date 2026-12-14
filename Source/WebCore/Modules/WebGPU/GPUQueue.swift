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

internal import WebCore_Private.Core.GPUQueue
internal import WebCore_Private.Core.GPUTexture
internal import wtf

func checkedAdd<Integer: FixedWidthInteger>(_ lhs: Integer?, _ rhs: Integer?) -> Integer? {
    guard let lhs, let rhs else {
        return nil
    }
    let (value, overflow) = lhs.addingReportingOverflow(rhs)
    return overflow ? nil : value
}

func checkedMultiply<Integer: FixedWidthInteger>(_ lhs: Integer?, _ rhs: Integer?) -> Integer? {
    guard let lhs, let rhs else {
        return nil
    }
    let (value, overflow) = lhs.multipliedReportingOverflow(by: rhs)
    return overflow ? nil : value
}

private func requiredBytesInCopy(
    _ textureFormat: WebCore.GPUTextureFormat,
    _ aspect: WebCore.GPUTextureAspect,
    _ width: UInt32,
    _ height: UInt32,
    _ depth: UInt32,
    _ optionalBytesPerRow: WebCore.OptionalGPUSize32,
    _ optionalRowsPerImage: WebCore.OptionalGPUSize32
) -> UInt64 {
    let format = WebCore.GPUTexture.aspectSpecificFormat(textureFormat, aspect)
    let blockWidth = WebCore.GPUTexture.texelBlockWidth(format)
    let blockHeight = WebCore.GPUTexture.texelBlockHeight(format)
    let blockSize = WebCore.GPUTexture.texelBlockSize(format)
    let bytesPerRow = Optional(fromCxx: optionalBytesPerRow)
    let rowsPerImage = Optional(fromCxx: optionalRowsPerImage)

    if width % blockWidth != 0 || height % blockHeight != 0 {
        return 0
    }
    let widthInBlocks = width / blockWidth
    let heightInBlocks = height / blockHeight
    let bytesInLastRow = UInt64(blockSize) * UInt64(widthInBlocks)

    let required: UInt64
    if heightInBlocks > 1 {
        guard let bytesPerRow else {
            return 0
        }
        required = UInt64(bytesPerRow &* heightInBlocks)
    } else {
        required = bytesInLastRow
    }
    if depth > 1 && (bytesPerRow == nil || rowsPerImage == nil) {
        return 0
    }
    if let bytesPerRow, UInt64(bytesPerRow) < bytesInLastRow {
        return 0
    }
    if let rowsPerImage, rowsPerImage < heightInBlocks {
        return 0
    }
    if depth > 0 {
        var total: UInt64? = 0
        if heightInBlocks > 1, let bytesPerRow {
            total = checkedAdd(total, checkedMultiply(UInt64(bytesPerRow), UInt64(heightInBlocks - 1)))
        }
        if heightInBlocks > 0 {
            total = checkedAdd(total, bytesInLastRow)
        }
        if depth > 1, let bytesPerRow, let rowsPerImage {
            let bytesPerImage = checkedMultiply(UInt64(bytesPerRow), UInt64(rowsPerImage))
            total = checkedAdd(total, checkedMultiply(bytesPerImage, UInt64(depth - 1)))
        }
        return total ?? 0
    }
    return required
}

func queueWriteBufferRange(
    _ elementSize: UInt64,
    _ byteLength: UInt64,
    _ optionalDataOffset: UInt64,
    _ optionalSize: WebCore.OptionalGPUSize64
) -> WebCore.GPUQueueCopyRange {
    let dataOffset = elementSize &* optionalDataOffset
    let contentSize = if let size = Optional(fromCxx: optionalSize) { elementSize &* UInt64(size) } else { byteLength &- dataOffset }
    let valid = dataOffset <= byteLength && dataOffset &+ contentSize <= byteLength && contentSize % 4 == 0
    return WebCore.GPUQueueCopyRange(offset: dataOffset, size: contentSize, valid: valid)
}

func queueWriteTextureRange(
    _ format: WebCore.GPUTextureFormat,
    _ aspect: WebCore.GPUTextureAspect,
    _ width: UInt32,
    _ height: UInt32,
    _ depth: UInt32,
    _ bytesPerRow: WebCore.OptionalGPUSize32,
    _ rowsPerImage: WebCore.OptionalGPUSize32,
    _ layoutOffset: UInt64,
    _ spanLength: UInt64
) -> WebCore.GPUQueueCopyRange {
    if layoutOffset >= spanLength {
        return WebCore.GPUQueueCopyRange(offset: 0, size: spanLength, valid: false)
    }
    let requiredBytes = requiredBytesInCopy(format, aspect, width, height, depth, bytesPerRow, rowsPerImage)
    return WebCore.GPUQueueCopyRange(offset: layoutOffset, size: min(spanLength - layoutOffset, requiredBytes), valid: true)
}

extension WebCore.GPUQueue {
    @cxx
    @implementation
    func label() -> WTF.String {
        m_label
    }

    @cxx
    @implementation
    func writeBufferRange(
        _ elementSize: UInt64,
        _ byteLength: UInt64,
        _ optionalDataOffset: UInt64,
        _ optionalSize: WebCore.OptionalGPUSize64
    ) -> WebCore.GPUQueueCopyRange {
        queueWriteBufferRange(elementSize, byteLength, optionalDataOffset, optionalSize)
    }

    @cxx
    @implementation
    func writeTextureRange(
        _ format: WebCore.GPUTextureFormat,
        _ aspect: WebCore.GPUTextureAspect,
        _ width: UInt32,
        _ height: UInt32,
        _ depth: UInt32,
        _ bytesPerRow: WebCore.OptionalGPUSize32,
        _ rowsPerImage: WebCore.OptionalGPUSize32,
        _ layoutOffset: UInt64,
        _ spanLength: UInt64
    ) -> WebCore.GPUQueueCopyRange {
        queueWriteTextureRange(format, aspect, width, height, depth, bytesPerRow, rowsPerImage, layoutOffset, spanLength)
    }
}
