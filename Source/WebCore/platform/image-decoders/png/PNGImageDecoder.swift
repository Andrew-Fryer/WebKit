// Copyright (C) 2006 Apple Inc. All rights reserved.
// Copyright (C) 2007-2009 Torch Mobile, Inc.
// Copyright (C) Research In Motion Limited 2009-2010. All rights reserved.
//
// Portions are Copyright (C) 2001 mozilla.org
//
// Other contributors:
//   Stuart Parmenter <stuart@mozilla.com>
//   Max Stepin <maxstepin@gmail.com>
//
// This library is free software; you can redistribute it and/or
// modify it under the terms of the GNU Lesser General Public
// License as published by the Free Software Foundation; either
// version 2.1 of the License, or (at your option) any later version.
//
// This library is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
// Lesser General Public License for more details.
//
// You should have received a copy of the GNU Lesser General Public
// License along with this library; if not, write to the Free Software
// Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA  02110-1301  USA
//
// Alternatively, the contents of this file may be used under the terms
// of either the Mozilla Public License Version 1.1, found at
// http://www.mozilla.org/MPL/ (the "MPL") or the GNU General Public
// License Version 2.0, found at http://www.fsf.org/copyleft/gpl.html
// (the "GPL"), in which case the provisions of the MPL or the GPL are
// applicable instead of those above.  If you wish to allow use of your
// version of this file only under the terms of one of those two
// licenses (the MPL or the GPL) and not to allow others to use your
// version of this file under the LGPL, indicate your decision by
// deletingthe provisions above and replace them with the notice and
// other provisions required by the MPL or the GPL, as the case may be.
// If you do not delete the provisions above, a recipient may use your
// version of this file under any of the LGPL, the MPL or the GPL.

// PNGImageDecoder, over PNGImageReader (PNGImageReader.swift), which does what
// libpng's progressive reader does, with zlib under it. The animation (APNG)
// half is in PNGAnimation.swift.

internal import WebCoreImageCodecLibraries
internal import WebCore_Private.ImageDecoderSwiftTypes

// MARK: - The decoder's state

/// What a row's work reads of the decoder and the reader.
struct PNGRowTarget {
    let header: PNGImageHeader
    let channels: Int
    let frameIndex: Int
    let frameLimit: Int
    /// Whether an ICC transform applies to the image's rows (set in the header, so fixed for the target).
    let hasICC: Bool
}

/// PNGImageDecoder's members other than the frame cache.
///
/// Reached only from ImageDecoderCore (or ICOImageDecoderState, for an ICO's
/// PNG entries), with its lock held.
final class PNGImageDecoderState {
    // Gamma constants.
    static let maxGamma = 21474.83
    static let defaultGamma = 2.2
    static let inverseGamma = 0.45455

    // Protect against APNGs with huge amounts of frames, and PNGs with large amounts
    // of pixel data in general. See bug #302220 and Mozilla's bug #251381 for more info.
    //
    // The maximum frame count limits the memory used for array of frames
    // to take at most 10MiB on 64-bit platforms, and it is large enough to cover ~70 minutes
    // of animation at 60 FPS.
    static let maxFrameCount = (1 << 18) - 1
    static let maxPNGSize = 1_000_000
    // cMaxDecodedPixels is the product of two uint32_t, so it wraps modulo 2^32 (3567587328); the limit is that value.
    static let maxDecodedPixels = Int(UInt32(maxPNGSize) &* UInt32(maxPNGSize))

    // libpng's gamma limits (PNG_LIB_GAMMA_MIN, PNG_LIB_GAMMA_MAX): png_set_gamma
    // stores nothing for a value outside them.
    static let libraryGammaMinimum = 1000
    static let libraryGammaMaximum = 10_000_000

    static let maxPlayCount = 0x7fff_ffff // PNG_UINT_31_MAX

    var frameCount = 1

    let ignoreGammaAndColorProfile: Bool
    var reader: PNGImageReader?
    var decodingSizeOnly = false
    var hasAlpha = false
    var interlaceBuffer: [UInt8] = []
    var decodedPixelCount = 0
    #if USE_LCMS
    var iccTransform: ColorTransform?
    #endif

    // The animation (PNGImageDecoder's APNG members).
    var currentFrame = 0
    var isAnimated = false
    var frameInfo = false
    var frameIsHidden = false
    var hasInfo = false
    /// The main image's gamma, truncated to libpng's fixed point, replayed into every frame's stream.
    var gamma = 45455
    var playCount = 0
    var totalFrames = 0
    var sequenceNumber = 0
    var frameWidth = 0
    var frameHeight = 0
    var xOffset = 0
    var yOffset = 0
    var delayNumerator = 1
    var delayDenominator = 1
    var dispose = 0
    var blend = 0
    /// The chunks a frame's stream starts with (IHDR, PLTE, tRNS), without their CRCs.
    var dataIHDR: [UInt8] = []
    var dataPLTE: [UInt8] = []
    var datatRNS: [UInt8] = []
    /// The frame being decoded: its reader and the stream it has been given.
    var frameReader: PNGImageReader?
    var frameStream: [UInt8] = []
    /// Set when a frame's stream fails the whole image.
    var frameFailedImage = false

    init(ignoreGammaAndColorProfile: Bool) {
        self.ignoreGammaAndColorProfile = ignoreGammaAndColorProfile
    }

    func clear() {
        reader = nil
        frameReader = nil
        frameStream = []
        interlaceBuffer = []
        #if USE_LCMS
        iccTransform = nil
        #endif
    }

    @discardableResult
    func setFailed(_ frames: inout ImageDecoderFrameCache) -> Bool {
        clear()
        return frames.setFailed()
    }

    func isComplete(_ frames: borrowing ImageDecoderFrameCache) -> Bool {
        if frames.frameCount() == 0 {
            return false
        }
        for index in 0..<frames.frameCount() where !frames.isFrameComplete(index) {
            return false
        }
        return true
    }

    func isCompleteAtIndex(_ frames: borrowing ImageDecoderFrameCache, _ index: Int) -> Bool {
        index < frames.frameCount() && frames.isFrameComplete(index)
    }

    /// Decodes the image.
    ///
    /// If `onlySize` is true, stops decoding after
    /// calculating the image size. If decoding fails but there is no more
    /// data coming, sets the "decode failure" flag.
    func decode(
        _ frames: inout ImageDecoderFrameCache,
        _ data: Span<UInt8>,
        onlySize: Bool,
        haltAtFrame: Int,
        allDataReceived: Bool
    ) {
        if frames.failed() {
            return
        }

        if reader == nil {
            clear()
            reader = PNGImageReader()
            initialize()
        }

        // If we couldn't decode the image but we've received all the data, decoding
        // has failed.
        if !readerDecode(&frames, data, onlySize: onlySize, haltAtFrame: haltAtFrame) && allDataReceived {
            setFailed(&frames)
        }
        // If we're done decoding the image, we don't need the PNGImageReader
        // anymore.  (If we failed, setFailed has already cleared it.)
        else if isComplete(frames) {
            clear()
        }
    }

    func readerDecode(
        _ frames: inout ImageDecoderFrameCache,
        _ data: Span<UInt8>,
        onlySize: Bool,
        haltAtFrame: Int
    ) -> Bool {
        guard let reader else {
            return false
        }
        decodingSizeOnly = onlySize
        // What a row reads of the decoder and the reader; only a header or a chunk event changes it.
        var target: PNGRowTarget?
        let result = reader.process(data) { event, row in
            switch event {
            case .header:
                target = nil
                return headerAvailable(&frames, reader)
            case .row(let index):
                if target == nil {
                    target = rowTarget(reader)
                }
                guard let rowTarget = target else {
                    // No header: the row has nothing to be written into (frame preparation still runs first).
                    return rowAvailableWithoutHeader(&frames)
                }
                return rowAvailable(&frames, reader, rowTarget, index, row)
            case .chunk(let type, let chunk):
                target = nil
                return readChunks(&frames, reader, type, chunk)
            }
        }
        switch result {
        case .failed:
            return setFailed(&frames)
        case .complete:
            pngComplete(&frames)
        case .needMoreData, .paused:
            break
        }

        if onlySize {
            return frames.isSizeAvailable()
        }
        return isCompleteAtIndex(frames, haltAtFrame)
    }

    /// convert_gamma_value: a gamma under 128 is a factor, scaled to libpng's
    /// fixed point; png_set_gamma's arguments are below 21474.84, so the result
    /// is in range.
    static func fixedGamma(_ gamma: Double) -> Int {
        var value = gamma
        if value > 0 && value < 128 {
            value *= 100_000
        }
        return Int((value + 0.5).rounded(.down))
    }

    func headerAvailable(_ frames: inout ImageDecoderFrameCache, _ reader: PNGImageReader) -> PNGImageReaderReply {
        guard let header = reader.header else {
            return .fail
        }

        // Protect against large images.
        let pixelCount = header.width.multipliedReportingOverflow(by: header.height)
        guard !pixelCount.overflow, pixelCount.partialValue <= Self.maxDecodedPixels - decodedPixelCount else {
            return .fail
        }
        decodedPixelCount += pixelCount.partialValue

        let size = WebCore.ImageDecoderSize(width: Int32(header.width), height: Int32(header.height))
        if !frames.setSize(size) {
            return .fail
        }

        hasInfo = true
        if isAnimated {
            dataIHDR = Self.chunkHeader(13, [0x49, 0x48, 0x44, 0x52]) // "IHDR"
            Self.append32(&dataIHDR, header.width)
            Self.append32(&dataIHDR, header.height)
            dataIHDR += [
                UInt8(header.bitDepth), UInt8(header.colorType), 0, 0, header.interlaced ? 1 : 0,
            ]
            if header.colorType == PNGImageHeader.colorTypePalette {
                dataPLTE = Self.chunkHeader(3 * reader.paletteCount, [0x50, 0x4C, 0x54, 0x45]) // "PLTE"
                dataPLTE += reader.palette[0..<(3 * reader.paletteCount)]
            }
            if reader.hasTransparency {
                switch header.colorType {
                case PNGImageHeader.colorTypeRGB:
                    datatRNS = Self.chunkHeader(6, [0x74, 0x52, 0x4E, 0x53]) // "tRNS"
                    Self.append16(&datatRNS, reader.transparentRed)
                    Self.append16(&datatRNS, reader.transparentGreen)
                    Self.append16(&datatRNS, reader.transparentBlue)
                case PNGImageHeader.colorTypeGray:
                    datatRNS = Self.chunkHeader(2, [0x74, 0x52, 0x4E, 0x53]) // "tRNS"
                    Self.append16(&datatRNS, reader.transparentGray)
                case PNGImageHeader.colorTypePalette:
                    datatRNS = Self.chunkHeader(reader.transparencyCount, [0x74, 0x52, 0x4E, 0x53]) // "tRNS"
                    datatRNS += reader.transparencyAlpha[0..<reader.transparencyCount]
                default:
                    break
                }
            }
        }

        // Deal with gamma and keep it under our control.
        var fileGamma = Self.inverseGamma
        if !ignoreGammaAndColorProfile, let storedGamma = reader.fileGamma {
            fileGamma = Double(storedGamma) * 0.00001
            if fileGamma <= 0 || fileGamma > Self.maxGamma {
                fileGamma = Self.inverseGamma
            }
            gamma = Int(fileGamma * 100_000)
        }
        // png_set_gamma(png, cDefaultGamma, fileGamma).
        let screen = Self.fixedGamma(Self.defaultGamma)
        let file = Self.fixedGamma(fileGamma)
        let supported = { (gamma: Int) in gamma >= Self.libraryGammaMinimum && gamma <= Self.libraryGammaMaximum }
        reader.startRows(gamma: supported(file) && supported(screen) ? (screen: screen, file: file) : nil)

        #if USE_LCMS
        if !ignoreGammaAndColorProfile, let iccProfile = reader.iccProfile {
            if let profile = ColorProfile(iccData: iccProfile.span), profile.isRGB, let srgbProfile = ColorProfile.sRGB() {
                iccTransform = ColorTransform(from: profile, to: srgbProfile)
            }
        }
        #endif

        hasAlpha = reader.outputChannels == 4

        if decodingSizeOnly {
            // If we only needed the size, halt the reader.
            return .pause
        }
        return .proceed
    }

    /// currentFrameBuffer: whether the current frame has a buffer to paint
    /// into, or nil when the buffer cannot be made, which fails the image.
    func prepareFrameBuffer(_ frames: inout ImageDecoderFrameCache) -> Bool? {
        prepareFrameBuffer(&frames, frameIndex: currentFrame, frameLimit: frameCount)
    }

    func prepareFrameBuffer(_ frames: inout ImageDecoderFrameCache, frameIndex: Int, frameLimit: Int) -> Bool? {
        if frames.frameCount() == 0 || frameIndex >= frameLimit {
            return false
        }
        precondition(frameIndex < frames.frameCount())
        if frames.frameStatus(frameIndex) == .invalid {
            if !frames.initialize(frameIndex, frames.size) {
                return nil
            }
            frames.setDecodingStatus(frameIndex, .partial)
            frames.setHasAlpha(frameIndex, false)
        }
        return true
    }

    /// What `rowAvailable` reads of the decoder and the reader, fixed between two header or chunk events.
    func rowTarget(_ reader: PNGImageReader) -> PNGRowTarget? {
        guard let header = reader.header else {
            return nil
        }
        #if USE_LCMS
        let hasICC = iccTransform != nil
        #else
        let hasICC = false
        #endif
        return PNGRowTarget(
            header: header,
            channels: hasAlpha ? 4 : 3,
            frameIndex: currentFrame,
            frameLimit: frameCount,
            hasICC: hasICC
        )
    }

    /// `rowAvailable` of a reader without a header.
    func rowAvailableWithoutHeader(_ frames: inout ImageDecoderFrameCache) -> PNGImageReaderReply {
        guard prepareFrameBuffer(&frames) != nil else {
            return .fail
        }
        return .proceed
    }

    /// The columns `x` of `0..<width` with `x % increment >= start`, copied from `row` to `buffer` at `rowStart`:
    /// the run of columns from `start` to the end of each block of `increment` columns.
    static func combineRow(
        _ row: Span<UInt8>,
        into buffer: inout MutableSpan<UInt8>,
        at rowStart: Int,
        width: Int,
        channels: Int,
        increment: Int,
        start: Int
    ) {
        // The copies are 16-byte (a whole row) or 4-byte (a 4-channel pixel)
        // vector loads and stores, one bounds check each, where a byte loop
        // pays two checks a byte.
        let rowLength = width * channels
        let sourceRow = row.extracting(0..<rowLength)
        let source = sourceRow.bytes
        precondition(rowStart >= 0 && rowLength <= buffer.count - rowStart)
        var destination = buffer.mutableBytes
        if increment == 1 {
            var index = 0
            while index + 16 <= rowLength {
                destination.storeBytes(
                    of: source.load(fromByteOffset: index, as: SIMD16<UInt8>.self),
                    toByteOffset: rowStart + index,
                    as: SIMD16<UInt8>.self
                )
                index += 16
            }
            while index < rowLength {
                destination.storeBytes(of: sourceRow[index], toByteOffset: rowStart + index, as: UInt8.self)
                index += 1
            }
            return
        }
        var blockStart = 0
        if channels == 4 {
            while blockStart < width {
                let blockEnd = min(blockStart + increment, width)
                var pixel = blockStart + start
                while pixel < blockEnd {
                    let offset = pixel * 4
                    destination.storeBytes(
                        of: source.load(fromByteOffset: offset, as: SIMD4<UInt8>.self),
                        toByteOffset: rowStart + offset,
                        as: SIMD4<UInt8>.self
                    )
                    pixel += 1
                }
                blockStart += increment
            }
            return
        }
        while blockStart < width {
            let end = min(blockStart + increment, width) * channels
            var index = (blockStart + start) * channels
            while index < end {
                destination.storeBytes(of: sourceRow[index], toByteOffset: rowStart + index, as: UInt8.self)
                index += 1
            }
            blockStart += increment
        }
    }

    /// Writes the `width` pixels of `sourceRow`, RGBA when `hasAlpha` and RGB otherwise, to `pixels` at
    /// `destinationStart`, and returns the OR of 255 - alpha over the row.
    static func writeRowPixels(
        _ sourceRow: Span<UInt8>,
        into pixels: inout MutableSpan<UInt32>,
        at destinationStart: Int,
        width: Int,
        hasAlpha: Bool,
        premultiplyAlpha: Bool
    ) -> UInt8 {
        var nonTrivialAlphaMask: UInt8 = 0
        var x = 0
        if hasAlpha {
            // Four pixels per iteration. c * a / 255 is (v + (v >> 8) + 1) >> 8 with
            // v = c * a, the same value as fastDivideBy255; a == 0 gives 0 and
            // a == 255 gives c, so the premultiply needs no branches.
            let source = sourceRow.extracting(0..<(4 * width)).bytes
            var destination = pixels.mutableBytes
            var alphaMask = SIMD4<UInt32>()
            while width - x >= 4 {
                let word = source.load(fromByteOffset: 4 * x, as: SIMD4<UInt32>.self)
                let a = word &>> 24
                alphaMask |= 255 &- a
                let r = word & 255
                let g = (word &>> 8) & 255
                let b = (word &>> 16) & 255
                var packed: SIMD4<UInt32>
                if premultiplyAlpha {
                    let pr = ((r &* a) &+ ((r &* a) &>> 8) &+ 1) &>> 8
                    let pg = ((g &* a) &+ ((g &* a) &>> 8) &+ 1) &>> 8
                    let pb = ((b &* a) &+ ((b &* a) &>> 8) &+ 1) &>> 8
                    packed = (a &<< 24) | (pr &<< 16) | (pg &<< 8) | pb
                } else {
                    packed = (a &<< 24) | (r &<< 16) | (g &<< 8) | b
                }
                destination.storeBytes(of: packed, toByteOffset: 4 * (destinationStart + x), as: SIMD4<UInt32>.self)
                x += 4
            }
            nonTrivialAlphaMask = UInt8(truncatingIfNeeded: alphaMask[0] | alphaMask[1] | alphaMask[2] | alphaMask[3])
            while x < width {
                let offset = 4 * x
                let alpha = sourceRow[offset + 3]
                pixels[destinationStart + x] = ImageBackingStorePixels.pixelValue(
                    premultiplyAlpha: premultiplyAlpha,
                    r: sourceRow[offset],
                    g: sourceRow[offset + 1],
                    b: sourceRow[offset + 2],
                    a: alpha
                )
                nonTrivialAlphaMask |= 255 - alpha
                x += 1
            }
        } else {
            // Four pixels per iteration: one 16-byte load (12 bytes of pixels, 4 spare), one shuffle to the
            // B, G, R, 255 bytes of four pixels and one 16-byte store.
            let source = sourceRow.extracting(0..<(3 * width)).bytes
            var destination = pixels.mutableBytes
            while 3 * x + 16 <= 3 * width {
                let v = source.load(fromByteOffset: 3 * x, as: SIMD16<UInt8>.self)
                let shuffled = SIMD16<UInt8>(
                    v[2],
                    v[1],
                    v[0],
                    255,
                    v[5],
                    v[4],
                    v[3],
                    255,
                    v[8],
                    v[7],
                    v[6],
                    255,
                    v[11],
                    v[10],
                    v[9],
                    255
                )
                destination.storeBytes(of: shuffled, toByteOffset: 4 * (destinationStart + x), as: SIMD16<UInt8>.self)
                x += 4
            }
            while x < width {
                let offset = 3 * x
                pixels[destinationStart + x] =
                    0xFF00_0000 | UInt32(sourceRow[offset]) << 16 | UInt32(sourceRow[offset + 1]) << 8
                    | UInt32(sourceRow[offset + 2])
                x += 1
            }
        }
        return nonTrivialAlphaMask
    }

    func rowAvailable(
        _ frames: inout ImageDecoderFrameCache,
        _ reader: PNGImageReader,
        _ target: PNGRowTarget,
        _ rowIndex: Int,
        _ row: Span<UInt8>
    ) -> PNGImageReaderReply {
        guard
            let hasBuffer = prepareFrameBuffer(&frames, frameIndex: target.frameIndex, frameLimit: target.frameLimit)
        else {
            return .fail
        }
        guard hasBuffer else {
            return .proceed
        }
        let header = target.header

        let width = header.width
        let channels = target.channels
        if header.interlaced && interlaceBuffer.isEmpty {
            interlaceBuffer = [UInt8](repeating: 0, count: channels * width * header.height)
        }

        // Nothing to do if the row is unchanged, or the row is outside
        // the image bounds: libpng may send extra rows, ignore them to
        // make our lives easier.
        if row.isEmpty || rowIndex < 0 || rowIndex >= header.height {
            return .proceed
        }

        let rowLength = channels * width
        precondition(width == Int(frames.size.width) && header.height == Int(frames.size.height))
        precondition(row.count >= rowLength)
        let premultiplyAlpha = frames.premultiplyAlpha
        let frameIndex = target.frameIndex
        #if USE_LCMS
        let hasICC = target.hasICC
        #endif
        let nonTrivialAlphaMask: UInt8
        if header.interlaced {
            // png_progressive_combine_row in its blocky display mode: a pass's
            // pixels are written over their pass's block of the row.
            let rowStart = rowIndex * rowLength
            let pass = reader.transformedRowPass
            precondition(pass >= 0)
            let increment = pass < 6 ? PNGAdam7.increment[pass] : 1
            let start = pass < 6 ? PNGAdam7.start[pass] : 0
            var buffer: [UInt8] = []
            swap(&buffer, &interlaceBuffer)
            do {
                var destination = buffer.mutableSpan
                Self.combineRow(
                    row,
                    into: &destination,
                    at: rowStart,
                    width: width,
                    channels: channels,
                    increment: increment,
                    start: start
                )
            }
            // Write the decoded row pixels to the frame buffer.
            nonTrivialAlphaMask = frames.withPixels(frameIndex) { pixels in
                let destinationStart = rowIndex * width
                precondition(destinationStart >= 0 && width <= pixels.count - destinationStart)
                let mask = Self.writeRowPixels(
                    buffer.span.extracting(rowStart..<(rowStart + rowLength)),
                    into: &pixels,
                    at: destinationStart,
                    width: width,
                    hasAlpha: channels == 4,
                    premultiplyAlpha: premultiplyAlpha
                )
                #if USE_LCMS
                if hasICC {
                    var destinationRow = pixels._mutatingExtracting(destinationStart..<(destinationStart + width))
                    iccTransform?.transform(&destinationRow)
                }
                #endif
                return mask
            }
            interlaceBuffer = buffer
        } else {
            // Write the decoded row pixels to the frame buffer.
            nonTrivialAlphaMask = frames.withPixels(frameIndex) { pixels in
                let destinationStart = rowIndex * width
                precondition(destinationStart >= 0 && width <= pixels.count - destinationStart)
                let mask = Self.writeRowPixels(
                    row.extracting(0..<rowLength),
                    into: &pixels,
                    at: destinationStart,
                    width: width,
                    hasAlpha: channels == 4,
                    premultiplyAlpha: premultiplyAlpha
                )
                #if USE_LCMS
                if hasICC {
                    var destinationRow = pixels._mutatingExtracting(destinationStart..<(destinationStart + width))
                    iccTransform?.transform(&destinationRow)
                }
                #endif
                return mask
            }
        }

        if nonTrivialAlphaMask != 0 && !frames.frameHasAlpha(frameIndex) {
            frames.setHasAlpha(frameIndex, true)
        }
        return .proceed
    }

    func pngComplete(_ frames: inout ImageDecoderFrameCache) {
        if isAnimated {
            switch processingFinish(&frames) {
            case .failedImage:
                setFailed(&frames)
                return
            case .finished where frameCount == currentFrame:
                return
            case .finished, .failedFrame:
                fallbackNotAnimated()
            }
        }
        if frames.frameCount() > 0 {
            frames.setDecodingStatus(0, .complete)
        }
    }
}

// MARK: - ImageDecoderCore's calls

extension PNGImageDecoderState {
    func decodeSize(_ frames: inout ImageDecoderFrameCache, _ data: Span<UInt8>, allDataReceived: Bool) {
        decode(&frames, data, onlySize: true, haltAtFrame: 0, allDataReceived: allDataReceived)
    }

    /// frameBufferAtIndex: the index of the frame it decoded, or nil when the
    /// size is not known yet.
    @discardableResult
    func decodeFrame(_ frames: inout ImageDecoderFrameCache, _ data: Span<UInt8>, _ index: Int) -> Int? {
        if frames.encodedDataStatus < DecoderStatus.sizeAvailable {
            return nil
        }

        if frames.frameCount() == 0 {
            frames.setFrameCount(1)
        }

        // A malformed acTL can advertise more frames than there are buffers.
        let index = min(index, frames.frameCount() - 1)
        if !frames.isFrameComplete(index) {
            decode(&frames, data, onlySize: false, haltAtFrame: index, allDataReceived: frames.isAllDataReceived())
        }
        return index
    }

    /// The backing store of frame `index` (createFrameImageAtIndex).
    func frameBackingStore(_ frames: inout ImageDecoderFrameCache, _ data: Span<UInt8>, _ index: Int) -> WebCore.ImageBackingStore? {
        guard let index = decodeFrame(&frames, data, index), index < frames.frameCount(),
            frames.frameStatus(index) != .invalid
        else {
            return nil
        }
        return frames.frameBackingStore(index)
    }
}
