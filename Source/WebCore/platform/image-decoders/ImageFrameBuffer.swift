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

// The pixel and colour arithmetic of WebCore::ImageBackingStore
// (graphics/ImageBackingStore.h) that the image decoders do on a
// frame's pixels, and the statuses of the frame cache those decoders write into.
//
//  * A frame's pixels are its ImageBackingStore's, one ARGB word per pixel,
//    reached as a MutableSpan<UInt32> (ImageDecoderFrameCache.withPixels) for
//    the duration of a write. Every subscript is bounds-checked.
//  * Sizes are WebCore's `int` (Int32).
//  * The colour arithmetic (fastDivideBy255, premultipliedFlooring,
//    PackedColor::ARGB) is copied from the Color headers.

internal import WebCore_Private.ImageDecoderSwiftTypes

// MARK: - IntSize, IntRect

/// WebCore::IntSize.
struct PixelSize: Equatable {
    var width: Int32
    var height: Int32

    init(width: Int32, height: Int32) {
        self.width = width
        self.height = height
    }

    init(_ size: WebCore.ImageDecoderSize) {
        self.init(width: size.width, height: size.height)
    }

    var imageDecoderSize: WebCore.ImageDecoderSize {
        WebCore.ImageDecoderSize(width: width, height: height)
    }

    /// IntSize::isEmpty.
    var isEmpty: Bool { width <= 0 || height <= 0 }
}

/// WebCore::IntRect, for the operations ImageBackingStore uses. maxX and maxY
/// are Int64, so they do not overflow where IntRect's int sums would.
struct PixelRect {
    var x: Int32
    var y: Int32
    var width: Int32
    var height: Int32

    init(x: Int32, y: Int32, width: Int32, height: Int32) {
        self.x = x
        self.y = y
        self.width = width
        self.height = height
    }

    init(size: PixelSize) {
        self.init(x: 0, y: 0, width: size.width, height: size.height)
    }

    init(_ rect: WebCore.ImageDecoderRect) {
        self.init(x: rect.x, y: rect.y, width: rect.width, height: rect.height)
    }

    var imageDecoderRect: WebCore.ImageDecoderRect {
        WebCore.ImageDecoderRect(x: x, y: y, width: width, height: height)
    }

    var maxX: Int64 { Int64(x) + Int64(width) }
    var maxY: Int64 { Int64(y) + Int64(height) }

    /// IntSize::isEmpty: handles negative widths too.
    var isEmpty: Bool { width <= 0 || height <= 0 }

    /// IntRect::contains(const IntRect&).
    func contains(_ other: PixelRect) -> Bool {
        Int64(x) <= Int64(other.x) && maxX >= other.maxX && Int64(y) <= Int64(other.y)
            && maxY >= other.maxY
    }

    /// IntRect::contains(int, int).
    func contains(x px: Int32, y py: Int32) -> Bool {
        Int64(px) >= Int64(x) && Int64(px) < maxX && Int64(py) >= Int64(y) && Int64(py) < maxY
    }

    /// IntRect::intersect: a rect at 0, 0 of size 0 when they do not intersect.
    func intersection(_ other: PixelRect) -> PixelRect {
        let left = max(x, other.x)
        let top = max(y, other.y)
        let right = min(maxX, other.maxX)
        let bottom = min(maxY, other.maxY)
        if Int64(left) >= right || Int64(top) >= bottom {
            return PixelRect(x: 0, y: 0, width: 0, height: 0)
        }
        // Each side is at most the side of the rect it starts in.
        return PixelRect(x: left, y: top, width: Int32(right - Int64(left)), height: Int32(bottom - Int64(top)))
    }
}

// MARK: - Colour arithmetic

/// SRGBA<uint8_t>.
struct SRGBA8 {
    var red: UInt8
    var green: UInt8
    var blue: UInt8
    var alpha: UInt8
}

enum ImageBackingStoreColor {
    /// fastDivideBy255 (ColorUtilities.h) for a value of at most 65535, in wrapping 32-bit arithmetic:
    /// (v + 1 + (v >> 8)) >> 8 is approximation + ((value - approximation * 255 + 1) >> 8), and no
    /// intermediate can overflow (v + 1 + (v >> 8) <= 65791).
    @inline(always)
    static func fastDivideBy255(_ value: UInt32) -> UInt32 {
        (value &+ 1 &+ (value &>> 8)) &>> 8
    }

    /// premultipliedFlooring(SRGBA<uint8_t>), without a branch: alpha 0 gives 0 for every channel
    /// and alpha 255 gives the channel (fastDivideBy255(c * a) <= c <= 255, so the clamp of
    /// clampedComponent never changes it).
    @inline(always)
    static func premultipliedFlooring(_ color: SRGBA8) -> SRGBA8 {
        let a = UInt32(color.alpha)
        @inline(always)
        func premultiply(_ c: UInt8) -> UInt8 {
            UInt8(truncatingIfNeeded: fastDivideBy255(UInt32(c) &* a))
        }
        return SRGBA8(
            red: premultiply(color.red),
            green: premultiply(color.green),
            blue: premultiply(color.blue),
            alpha: color.alpha
        )
    }

    /// PackedColor::ARGB(ResolvedColorType<SRGBA<uint8_t>>).
    static func packARGB(_ color: SRGBA8) -> UInt32 {
        UInt32(color.alpha) << 24 | UInt32(color.red) << 16 | UInt32(color.green) << 8
            | UInt32(color.blue)
    }

    /// asSRGBA(PackedColor::ARGB).
    static func unpackARGB(_ value: UInt32) -> SRGBA8 {
        SRGBA8(
            red: UInt8(truncatingIfNeeded: value >> 16),
            green: UInt8(truncatingIfNeeded: value >> 8),
            blue: UInt8(truncatingIfNeeded: value),
            alpha: UInt8(truncatingIfNeeded: value >> 24)
        )
    }

    /// unpremultiplied(ResolvedPremultiplied<SRGBA<uint8_t>>).
    static func unpremultiplied(_ color: SRGBA8) -> SRGBA8 {
        let a = color.alpha
        if a == 0 || a == 255 {
            return color
        }
        // unpremultipliedComponentByte, clamped: (c * 255 + a - 1) / a. c * 255 + a - 1 <= 65279.
        let divisor = UInt32(a)
        func unpremultiply(_ c: UInt8) -> UInt8 {
            UInt8(truncatingIfNeeded: min((UInt32(c) &* 255 &+ divisor &- 1) / divisor, 255))
        }
        return SRGBA8(
            red: unpremultiply(color.red),
            green: unpremultiply(color.green),
            blue: unpremultiply(color.blue),
            alpha: a
        )
    }
}

// MARK: - ImageBackingStore's pixel operations

/// ImageBackingStore's operations on its pixels, for a store of `size` whose
/// pixels are `pixels` (the store's m_pixelsSpan, row by row).
enum ImageBackingStorePixels {
    /// ImageBackingStore::pixelValue.
    @inline(always)
    static func pixelValue(premultiplyAlpha: Bool, r: UInt8, g: UInt8, b: UInt8, a: UInt8) -> UInt32
    {
        var result = SRGBA8(red: r, green: g, blue: b, alpha: a)

        // Alpha 0 premultiplies to 0 and alpha 255 to the colour, so neither needs a branch.
        if premultiplyAlpha {
            result = ImageBackingStoreColor.premultipliedFlooring(result)
        }

        return ImageBackingStoreColor.packARGB(result)
    }

    /// ImageBackingStore::blendPixel: the value of `destination` with (r, g,
    /// b, a) blended over it.
    static func blendedPixelValue(
        _ destination: UInt32,
        premultiplyAlpha: Bool,
        r: UInt8,
        g: UInt8,
        b: UInt8,
        a: UInt8
    ) -> UInt32 {
        if a == 0 {
            return destination
        }

        let destinationColor = ImageBackingStoreColor.unpackARGB(destination)

        if a == 255 || destinationColor.alpha == 0 {
            return pixelValue(premultiplyAlpha: premultiplyAlpha, r: r, g: g, b: b, a: a)
        }

        let pixel = premultiplyAlpha ? destinationColor : ImageBackingStoreColor.premultipliedFlooring(destinationColor)

        let d = 255 - a

        // c * a + p * d <= 255 * 255, and the alpha sum <= a + d.
        let alpha = UInt32(a)
        let inverse = UInt32(d)
        @inline(always)
        func blend(_ c: UInt8, _ p: UInt8) -> UInt8 {
            UInt8(
                truncatingIfNeeded: ImageBackingStoreColor.fastDivideBy255(
                    UInt32(c) &* alpha &+ UInt32(p) &* inverse
                )
            )
        }
        let result = SRGBA8(
            red: blend(r, pixel.red),
            green: blend(g, pixel.green),
            blue: blend(b, pixel.blue),
            alpha: a
                &+ UInt8(
                    truncatingIfNeeded: ImageBackingStoreColor.fastDivideBy255(inverse &* UInt32(pixel.alpha))
                )
        )

        return ImageBackingStoreColor.packARGB(premultiplyAlpha ? result : ImageBackingStoreColor.unpremultiplied(result))
    }

    /// inBounds(const IntRect&).
    static func inBounds(_ rect: PixelRect, size: PixelSize) -> Bool {
        PixelRect(size: size).contains(rect)
    }

    /// The index of (x, y): pixelsStartingAt / pixelAt.
    /// (x, y) must be in bounds.
    static func pixelIndex(x: Int32, y: Int32, size: PixelSize) -> Int {
        precondition(PixelRect(size: size).contains(x: x, y: y))
        return Int(y) * Int(size.width) + Int(x)
    }

    /// ImageBackingStore::clear.
    static func clear(_ pixels: inout MutableSpan<UInt32>) {
        for i in pixels.indices {
            pixels[i] = 0
        }
    }

    /// ImageBackingStore::clearRect, and fillRect with `value` its pixelValue.
    /// No-op for an empty or out-of-bounds rect.
    static func fill(
        _ pixels: inout MutableSpan<UInt32>, size: PixelSize, _ rect: PixelRect, with value: UInt32
    ) {
        guard !rect.isEmpty, inBounds(rect, size: size) else { return }
        // In bounds: every index below is < width*height, which fits in Int.
        let rowWidth = Int(size.width)
        let rectWidth = Int(rect.width)
        for row in 0..<Int(rect.height) {
            let start = (Int(rect.y) + row) * rowWidth + Int(rect.x)
            for i in start..<(start + rectWidth) {
                pixels[i] = value
            }
        }
    }

    /// ImageBackingStore::repeatFirstRow: copies the rect's first row into each
    /// following row of the rect. A one-row rect copies nothing.
    static func repeatFirstRow(
        _ pixels: inout MutableSpan<UInt32>, size: PixelSize, _ rect: PixelRect
    ) {
        guard !rect.isEmpty, inBounds(rect, size: size) else { return }
        let rowWidth = Int(size.width)
        let rectWidth = Int(rect.width)
        let source = Int(rect.y) * rowWidth + Int(rect.x)
        var destination = source
        for _ in 1..<Int(rect.height) {  // height >= 1: the rect is not empty
            destination += rowWidth
            // The row's last pixel is the last one read or written, so one check
            // per row covers the copy, which then needs none per pixel.
            precondition(destination + rectWidth <= pixels.count)
            for j in 0..<rectWidth {
                // Cannot overflow: source + j < destination + j < destination + rectWidth,
                // which is checked above.
                pixels[destination + j] = pixels[source + j]
            }
        }
    }
}

// MARK: - Statuses

/// EncodedDataStatus, as raw values (SwiftImageDecoder.cpp pins them).
enum DecoderStatus {
    static let error: UInt8 = 0
    static let typeAvailable: UInt8 = 2
    static let sizeAvailable: UInt8 = 3
    static let complete: UInt8 = 4
}

/// DecodingStatus.
enum FrameStatus: UInt8 {
    case invalid = 0
    case partial = 1
    case complete = 2
}

/// How a frame is disposed of before the next is drawn.
enum FrameDisposalMethod: UInt8 {
    case unspecified = 0
    case doNotDispose = 1
    case restoreToBackground = 2
    case restoreToPrevious = 3
}
