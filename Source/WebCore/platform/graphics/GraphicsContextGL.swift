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

#if ENABLE_WEBGL

internal import WebCoreANGLE
public import WebCore_Private.Core.GraphicsContextGL

// The values of GraphicsContextGL.h's GCGLenum constants, which Swift does not import, from the ANGLE headers.
// GraphicsContextGLImageExtractor.swift uses them too.
enum GL {
    static let alpha = UInt32(GL_ALPHA)
    static let luminance = UInt32(GL_LUMINANCE)
    static let red = UInt32(GL_RED)
    static let redInteger = UInt32(GL_RED_INTEGER)
    static let depthComponent = UInt32(GL_DEPTH_COMPONENT)
    static let depthStencil = UInt32(GL_DEPTH_STENCIL)
    static let luminanceAlpha = UInt32(GL_LUMINANCE_ALPHA)
    static let rg = UInt32(GL_RG)
    static let rgInteger = UInt32(GL_RG_INTEGER)
    static let rgb = UInt32(GL_RGB)
    static let rgbInteger = UInt32(GL_RGB_INTEGER)
    static let srgbExt = UInt32(GL_SRGB_EXT)
    static let rgba = UInt32(GL_RGBA)
    static let rgbaInteger = UInt32(GL_RGBA_INTEGER)
    static let bgraExt = UInt32(GL_BGRA_EXT)
    static let srgbAlphaExt = UInt32(GL_SRGB_ALPHA_EXT)
    static let unsignedShort565 = UInt32(GL_UNSIGNED_SHORT_5_6_5)
    static let unsignedShort4444 = UInt32(GL_UNSIGNED_SHORT_4_4_4_4)
    static let unsignedShort5551 = UInt32(GL_UNSIGNED_SHORT_5_5_5_1)
    static let unsignedInt248 = UInt32(GL_UNSIGNED_INT_24_8)
    static let unsignedInt10f11f11fRev = UInt32(GL_UNSIGNED_INT_10F_11F_11F_REV)
    static let unsignedInt5999Rev = UInt32(GL_UNSIGNED_INT_5_9_9_9_REV)
    static let unsignedInt2101010Rev = UInt32(GL_UNSIGNED_INT_2_10_10_10_REV)
    static let byte = UInt32(GL_BYTE)
    static let unsignedByte = UInt32(GL_UNSIGNED_BYTE)
    static let short = UInt32(GL_SHORT)
    static let unsignedShort = UInt32(GL_UNSIGNED_SHORT)
    static let halfFloat = UInt32(GL_HALF_FLOAT)
    static let halfFloatOes = UInt32(GL_HALF_FLOAT_OES)
    static let int = UInt32(GL_INT)
    static let unsignedInt = UInt32(GL_UNSIGNED_INT)
    static let float = UInt32(GL_FLOAT)
    static let float32UnsignedInt248Rev = UInt32(GL_FLOAT_32_UNSIGNED_INT_24_8_REV)
}

extension WebCore.GraphicsContextGL {
    /// The bytes of one pixel group of a format and type, or zero when either is not valid.
    @cxx
    @implementation
    public static func computeBytesPerGroup(_ format: UInt32, _ type: UInt32) -> UInt32 {
        let componentsPerGroup: UInt32
        switch format {
        case GL.alpha, GL.luminance, GL.red, GL.redInteger, GL.depthComponent, GL.depthStencil:
            componentsPerGroup = 1
        case GL.luminanceAlpha, GL.rg, GL.rgInteger:
            componentsPerGroup = 2
        case GL.rgb, GL.rgbInteger, GL.srgbExt:
            componentsPerGroup = 3
        case GL.rgba, GL.rgbaInteger, GL.bgraExt, GL.srgbAlphaExt:
            componentsPerGroup = 4
        default:
            return 0
        }

        switch type {
        case GL.unsignedShort565, GL.unsignedShort4444, GL.unsignedShort5551:
            return 2
        case GL.unsignedInt248, GL.unsignedInt10f11f11fRev, GL.unsignedInt5999Rev, GL.unsignedInt2101010Rev:
            return 4
        case GL.byte, GL.unsignedByte:
            return componentsPerGroup
        case GL.short, GL.unsignedShort, GL.halfFloat, GL.halfFloatOes:
            return componentsPerGroup * 2
        case GL.int, GL.unsignedInt, GL.float:
            return componentsPerGroup * 4
        case GL.float32UnsignedInt248Rev:
            return componentsPerGroup * 8
        default:
            return 0
        }
    }

    /// Whether the extension is enabled or can be requested.
    @cxx
    @implementation
    public func supportsExtension(_ ext: WebCore.GCGLExtension) -> Bool {
        m_knownActiveExtensions.contains(ext) || m_requestableExtensions.contains(ext)
    }

    /// The base context has no drawing buffer of its own, so it ignores the colour space.
    @cxx
    @implementation
    public func setDrawingBufferColorSpace(_ colorSpace: WebCore.ColorSpace) {}

    /// The value of a float parameter.
    @cxx
    @implementation
    public func getFloat(_ pname: UInt32) -> Float {
        var value = InlineArray<1, Float>(repeating: 0)
        var span = value.mutableSpan
        getFloatv(pname, &span)
        return value[0]
    }

    /// The value of a boolean parameter.
    @cxx
    @implementation
    public func getBoolean(_ pname: UInt32) -> UInt8 {
        var value = InlineArray<1, UInt8>(repeating: 0)
        var span = value.mutableSpan
        getBooleanv(pname, &span)
        return value[0]
    }

    /// The value of an integer parameter.
    @cxx
    @implementation
    public func getInteger(_ pname: UInt32) -> Int32 {
        var value = InlineArray<1, Int32>(repeating: 0)
        var span = value.mutableSpan
        getIntegerv(pname, &span)
        return value[0]
    }

    /// The first value of an indexed integer parameter.
    @cxx
    @implementation
    public func getIntegeri(_ pname: UInt32, _ index: UInt32) -> Int32 {
        var value = InlineArray<4, Int32>(repeating: 0)
        var span = value.mutableSpan
        getIntegeri_v(pname, index, &span)
        return value[0]
    }

    /// The value of an integer parameter of a uniform block.
    @cxx
    @implementation
    public func getActiveUniformBlocki(_ program: UInt32, _ uniformBlockIndex: UInt32, _ pname: UInt32) -> Int32 {
        var value = InlineArray<1, Int32>(repeating: 0)
        var span = value.mutableSpan
        getActiveUniformBlockiv(program, uniformBlockIndex, pname, &span)
        return value[0]
    }

    /// The value of an integer parameter of an internal format.
    @cxx
    @implementation
    public func getInternalformati(_ target: UInt32, _ internalformat: UInt32, _ pname: UInt32) -> Int32 {
        var value = InlineArray<1, Int32>(repeating: 0)
        var span = value.mutableSpan
        getInternalformativ(target, internalformat, pname, &span)
        return value[0]
    }

    /// The data format of a destination format and type, or Invalid.
    @cxx
    @implementation
    public static func getDataFormat(_ destinationFormat: UInt32, _ destinationType: UInt32) -> DataFormat {
        switch destinationType {
        case GL.byte:
            switch destinationFormat {
            case GL.red, GL.redInteger: return .R8_S
            case GL.rg, GL.rgInteger: return .RG8_S
            case GL.rgb, GL.rgbInteger: return .RGB8_S
            case GL.rgba, GL.rgbaInteger: return .RGBA8_S
            default: return .Invalid
            }
        case GL.unsignedByte:
            switch destinationFormat {
            case GL.rgb, GL.rgbInteger, GL.srgbExt: return .RGB8
            case GL.rgba, GL.rgbaInteger, GL.srgbAlphaExt: return .RGBA8
            case GL.alpha: return .A8
            case GL.luminance, GL.red, GL.redInteger: return .R8
            case GL.rg, GL.rgInteger: return .RG8
            case GL.luminanceAlpha: return .RA8
            default: return .Invalid
            }
        case GL.short:
            switch destinationFormat {
            case GL.redInteger: return .R16_S
            case GL.rgInteger: return .RG16_S
            case GL.rgbInteger: return .RGB16_S
            case GL.rgbaInteger: return .RGBA16_S
            default: return .Invalid
            }
        case GL.unsignedShort:
            switch destinationFormat {
            case GL.redInteger: return .R16
            case GL.depthComponent: return .D16
            case GL.rgInteger: return .RG16
            case GL.rgbInteger: return .RGB16
            case GL.rgbaInteger: return .RGBA16
            default: return .Invalid
            }
        case GL.int:
            switch destinationFormat {
            case GL.redInteger: return .R32_S
            case GL.rgInteger: return .RG32_S
            case GL.rgbInteger: return .RGB32_S
            case GL.rgbaInteger: return .RGBA32_S
            default: return .Invalid
            }
        case GL.unsignedInt:
            switch destinationFormat {
            case GL.redInteger: return .R32
            case GL.depthComponent: return .D32
            case GL.rgInteger: return .RG32
            case GL.rgbInteger: return .RGB32
            case GL.rgbaInteger: return .RGBA32
            default: return .Invalid
            }
        case GL.halfFloatOes, GL.halfFloat:
            switch destinationFormat {
            case GL.rgba, GL.srgbAlphaExt: return .RGBA16F
            case GL.rgb, GL.srgbExt: return .RGB16F
            case GL.rg: return .RG16F
            case GL.alpha: return .A16F
            case GL.luminance, GL.red: return .R16F
            case GL.luminanceAlpha: return .RA16F
            default: return .Invalid
            }
        case GL.float:
            switch destinationFormat {
            case GL.rgba, GL.srgbAlphaExt: return .RGBA32F
            case GL.rgb, GL.srgbExt: return .RGB32F
            case GL.rg: return .RG32F
            case GL.alpha: return .A32F
            case GL.luminance, GL.red: return .R32F
            case GL.depthComponent: return .D32F
            case GL.luminanceAlpha: return .RA32F
            default: return .Invalid
            }
        case GL.unsignedShort4444: return .RGBA4444
        case GL.unsignedShort5551: return .RGBA5551
        case GL.unsignedShort565: return .RGB565
        case GL.unsignedInt5999Rev: return .RGB5999
        case GL.unsignedInt248: return .DS24_8
        case GL.unsignedInt10f11f11fRev: return .RGB10F11F11F
        case GL.unsignedInt2101010Rev: return .RGBA2_10_10_10
        default: return .Invalid
        }
    }

    /// The sizes of a pixel rectangle's data, or nil when a size is negative, overflows, or the format and type are invalid.
    @cxx
    @implementation
    public static func computeImageSize(
        _ format: UInt32,
        _ type: UInt32,
        _ size: WebCore.IntSize,
        _ inDepth: Int32,
        _ parameters: PixelStoreParameters
    ) -> OptionalPixelRectangleSizes {
        assert(parameters.alignment == 1 || parameters.alignment == 2 || parameters.alignment == 4 || parameters.alignment == 8)
        assert(parameters.rowLength >= 0)
        assert(parameters.imageHeight >= 0)
        assert(parameters.skipPixels >= 0)
        assert(parameters.skipRows >= 0)
        assert(parameters.skipImages >= 0)

        let bytesPerGroup = computeBytesPerGroup(format, type)
        if bytesPerGroup == 0 {
            return OptionalPixelRectangleSizes()
        }
        if size.width() == 0 || size.height() == 0 || inDepth == 0 {
            return OptionalPixelRectangleSizes(PixelRectangleSizes())
        }

        // A nil is an overflow, which the sums and products keep until the end, as a CheckedUint32 does.
        let width = UInt32(exactly: size.width())
        let height = UInt32(exactly: size.height())
        let depth = UInt32(exactly: inDepth)
        let rowLength = UInt32(exactly: parameters.rowLength > 0 ? parameters.rowLength : size.width())
        let imageHeight = UInt32(exactly: parameters.imageHeight > 0 ? parameters.imageHeight : size.height())
        let alignment = UInt32(exactly: parameters.alignment)

        let paddedRowBytes = CheckedMath.multiply(rowLength, bytesPerGroup)
        let alignedRowBytes = CheckedMath.roundUp(paddedRowBytes, toMultipleOf: alignment)

        // The last image is not affected by `parameters.imageHeight`.
        let rows = CheckedMath.add(CheckedMath.multiply(imageHeight, CheckedMath.subtract(depth, 1)), height)

        // The last row is not affected by `parameters.alignment` or `parameters.rowLength`.
        let lastRowBytes = CheckedMath.multiply(width, bytesPerGroup)
        let imageBytes = CheckedMath.add(CheckedMath.multiply(alignedRowBytes, CheckedMath.subtract(rows, 1)), lastRowBytes)

        let skipImages = UInt32(exactly: parameters.skipImages)
        let skipRows = UInt32(exactly: parameters.skipRows)
        let skipPixels = UInt32(exactly: parameters.skipPixels)
        let skippedRows = CheckedMath.add(CheckedMath.multiply(imageHeight, skipImages), skipRows)
        let initialSkipBytes = CheckedMath.add(
            CheckedMath.multiply(alignedRowBytes, skippedRows),
            CheckedMath.multiply(bytesPerGroup, skipPixels)
        )

        let totalBytes = CheckedMath.add(initialSkipBytes, imageBytes) // Validated only.
        guard let imageBytes, let initialSkipBytes, let alignedRowBytes, let lastRowBytes, totalBytes != nil else {
            return OptionalPixelRectangleSizes()
        }
        return OptionalPixelRectangleSizes(
            PixelRectangleSizes(
                initialSkipBytes: initialSkipBytes,
                imageBytes: imageBytes,
                alignedRowBytes: alignedRowBytes,
                lastRowBytes: lastRowBytes
            )
        )
    }

    /// Packs the sub-rectangle of `depth` source images into tightly packed rows of a destination format and type.
    ///
    /// It flips and converts as asked, and returns false when the destination format and type are invalid or the
    /// conversion fails. A `sourceUnpackAlignment` of zero means that the source rows are tightly packed.
    @cxx
    @implementation
    public static func packPixels(
        _ sourceData: consuming WebCore.GCGLLentBytes,
        _ sourceDataFormat: DataFormat,
        _ sourceDataWidth: UInt32,
        _: UInt32, // The source height is derived from sourceDataSubRectangle.height().
        _ sourceDataSubRectangle: WebCore.IntRect,
        _ depth: Int32,
        _ sourceUnpackAlignment: UInt32,
        _ inUnpackImageHeight: Int32,
        _ destinationFormat: UInt32,
        _ destinationType: UInt32,
        _ inAlphaOp: AlphaOp,
        _ destinationData: consuming WebCore.GCGLLentMutableBytes,
        _ flipY: Bool
    ) -> Bool {
        assert(depth >= 1)
        let source: Span<UInt8> = sourceData.span()
        var destination: MutableSpan<UInt8> = destinationData.span()
        let rectangle = sourceDataSubRectangle
        let unpackImageHeight = inUnpackImageHeight != 0 ? inUnpackImageHeight : rectangle.height()

        // These are unsigned products stored in ints, as in C++; the bit patterns are kept.
        let sourceTexelBytes = texelBytes(sourceDataFormat)
        let validSrc = Int32(bitPattern: sourceDataWidth &* sourceTexelBytes)
        let remainder = sourceUnpackAlignment != 0 ? Int32(bitPattern: UInt32(bitPattern: validSrc) % sourceUnpackAlignment) : 0
        let srcStride =
            remainder != 0
            ? Int32(bitPattern: UInt32(bitPattern: validSrc) &+ sourceUnpackAlignment &- UInt32(bitPattern: remainder)) : validSrc
        let srcRowOffset = Int32(bitPattern: UInt32(bitPattern: rectangle.x()) &* sourceTexelBytes)

        let dstDataFormat = getDataFormat(destinationFormat, destinationType)
        if dstDataFormat == .Invalid {
            return false
        }
        var dstStride = Int32(bitPattern: UInt32(bitPattern: rectangle.width()) &* texelBytes(dstDataFormat))
        // The offset of the destination cursor, which is always a suffix of the destination.
        var destinationCursor = 0
        if flipY {
            let delta = Int(dstStride &* ((depth &* rectangle.height()) &- 1))
            destinationCursor = clampedMoveCursor(destinationCursor, delta, within: destination.count)
            dstStride = 0 &- dstStride
        }
        var alphaOp = inAlphaOp
        if !hasAlpha(sourceDataFormat) || !hasColor(sourceDataFormat) || !hasColor(dstDataFormat) {
            alphaOp = alphaOpDoNothing
        }

        if sourceDataFormat == dstDataFormat && alphaOp == alphaOpDoNothing {
            assert(srcStride >= 0)
            var baseSpanOffset = UInt(bitPattern: Int(srcStride &* rectangle.y()))

            // If packing multiple images into a 3D texture, and flipY is true,
            // then the sub-rectangle is pointing at the start of the
            // "bottommost" of those images. Since the source pointer strides in
            // the positive direction, we need to back it up to point at the
            // last, or "topmost", of these images.
            if flipY && depth > 1 {
                let distanceToTopImage = Int((depth &- 1) &* srcStride &* unpackImageHeight)
                baseSpanOffset &-= UInt(bitPattern: distanceToTopImage)
            }

            let baseSpanLength = UInt(bitPattern: Int(srcStride &* rectangle.maxY() &- srcStride &* rectangle.y()))
            var baseSpan = clampedSubrange(source.count, baseSpanOffset, baseSpanLength)
            let rowSize = Int(UInt32(bitPattern: dstStride > 0 ? dstStride : 0 &- dstStride))
            let rowStart = Int(srcRowOffset)
            for _ in stride(from: Int32(0), to: depth, by: 1) {
                var sourceCursor = baseSpan
                while !sourceCursor.isEmpty {
                    let row = source.extracting(sourceCursor).extracting(rowStart..<(rowStart + rowSize))
                    WebCore.GraphicsContextGLPixelSpans.copyRow(&destination, destinationCursor, row)
                    let skipped = Int(min(UInt(bitPattern: Int(srcStride)), UInt(sourceCursor.count)))
                    sourceCursor = (sourceCursor.lowerBound + skipped)..<sourceCursor.upperBound
                    destinationCursor = clampedMoveCursor(destinationCursor, Int(dstStride), within: destination.count)
                }
                let nextOffset = UInt(bitPattern: baseSpan.lowerBound &+ Int(unpackImageHeight &* srcStride))
                baseSpan = clampedSubrange(source.count, nextOffset, UInt(baseSpan.count))
            }
            return true
        }

        return WebCore.GraphicsContextGLPixelSpans.convertPixels(
            rectangle,
            depth,
            unpackImageHeight,
            source,
            &destination,
            destinationCursor,
            srcStride,
            srcRowOffset,
            dstStride,
            sourceDataFormat,
            dstDataFormat,
            alphaOp
        )
    }

    /// AlphaOp::DoNothing, spelled by its raw value because AlphaOp is an unscoped enum.
    private static var alphaOpDoNothing: AlphaOp { AlphaOp(rawValue: 0) }

    /// The bytes of one texel of a data format, or zero for a format packPixels does not write.
    private static func texelBytes(_ format: DataFormat) -> UInt32 {
        switch format {
        case .R8, .R8_S, .A8:
            return 1
        case .RG8, .RG8_S, .RA8, .AR8, .RGBA5551, .RGBA4444, .RGB565, .A16F, .R16, .R16_S, .R16F, .D16:
            return 2
        case .RGB8, .RGB8_S, .BGR8:
            return 3
        case .RGBA8, .RGBA8_S, .ARGB8, .ABGR8, .BGRA8, .R32, .R32_S, .R32F, .A32F, .RA16F, .RGBA2_10_10_10, .RGB10F11F11F,
            .RGB5999, .RG16, .RG16_S, .RG16F, .D32, .D32F, .DS24_8:
            return 4
        case .RGB16, .RGB16_S, .RGB16F:
            return 6
        case .RGBA16, .RGBA16_S, .RA32F, .RGBA16F, .RG32, .RG32_S, .RG32F:
            return 8
        case .RGB32, .RGB32_S, .RGB32F:
            return 12
        case .RGBA32, .RGBA32_S, .RGBA32F:
            return 16
        default:
            return 0
        }
    }

    /// The range `span.subspan(min(offset, count), min(count - clampedOffset, length))` covers.
    private static func clampedSubrange(_ count: Int, _ offset: UInt, _ length: UInt) -> Range<Int> {
        let clampedOffset = min(offset, UInt(count))
        let clampedLength = min(UInt(count) - clampedOffset, length)
        return Int(clampedOffset)..<Int(clampedOffset + clampedLength)
    }

    /// A cursor offset moved by `delta` and clamped to the container, whose suffix the cursor is.
    private static func clampedMoveCursor(_ cursor: Int, _ delta: Int, within count: Int) -> Int {
        assert(cursor >= 0 && cursor <= count)
        return min(max(cursor &+ delta, 0), count)
    }

    #if ENABLE_VIDEO
    /// The record of the last copyTextureFromVideoFrame() call, for tests.
    @cxx
    @implementation
    public func lastVideoUploadForTesting() -> OptionalVideoUploadRecord {
        OptionalVideoUploadRecord(m_lastVideoUploadForTesting)
    }
    #endif
}

/// UInt32 arithmetic in which a nil is an overflowed result and stays one, as a CheckedUint32 does.
private enum CheckedMath {
    static func add(_ a: UInt32?, _ b: UInt32?) -> UInt32? {
        guard let a, let b else { return nil }
        let (result, overflow) = a.addingReportingOverflow(b)
        return overflow ? nil : result
    }

    static func subtract(_ a: UInt32?, _ b: UInt32?) -> UInt32? {
        guard let a, let b else { return nil }
        let (result, overflow) = a.subtractingReportingOverflow(b)
        return overflow ? nil : result
    }

    static func multiply(_ a: UInt32?, _ b: UInt32?) -> UInt32? {
        guard let a, let b else { return nil }
        let (result, overflow) = a.multipliedReportingOverflow(by: b)
        return overflow ? nil : result
    }

    static func roundUp(_ x: UInt32?, toMultipleOf divisor: UInt32?) -> UInt32? {
        guard let x, let divisor else { return nil }
        let remainder = x % divisor
        if remainder == 0 {
            return x
        }
        return add(x, divisor - remainder)
    }
}

#endif
