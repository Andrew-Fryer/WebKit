// Copyright (C) 2006 Apple Inc. All rights reserved.
//
// Portions are Copyright (C) 2001-6 mozilla.org
//
// Other contributors:
//   Stuart Parmenter <stuart@mozilla.com>
//
// Copyright (C) 2007-2009 Torch Mobile, Inc.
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

// JPEGImageDecoder and JPEGImageReader, over libjpeg (JPEGReader, in
// WebCoreImageCodecLibraries).
//
// libjpeg reads the bytes received so far on every call and suspends, which
// JPEGReader throws as JPEGStop.suspend, at the first read past them; the state
// machine here starts the call over from the phase it stopped in.

internal import WebCoreImageCodecLibraries
internal import WebCore_Private.ImageDecoderSwiftTypes

// MARK: - The decoder's state

/// JPEGImageDecoder's members other than the frame cache, and JPEGImageReader's.
///
/// Reached only from ImageDecoderCore, with its lock held.
final class JPEGImageDecoderState {
    private enum Phase {
        case header // Reading JFIF headers
        case startDecompress
        case decompressProgressive // Output progressive pixels
        case decompressSequential // Output sequential pixels
        case done
    }

    private static let exifMarker: UInt8 = 0xE1 // JPEG_APP0 + 1
    #if USE_LCMS
    private static let iccMarker: UInt8 = 0xE2 // JPEG_APP0 + 2
    private static let iccHeaderSize = 14
    #endif

    private let ignoreGammaAndColorProfile: Bool
    private var decompressor: JPEGReader?
    private var phase = Phase.header
    private var decodingSizeOnly = false
    /// One row of the decompressor's output: 4 bytes a pixel, B, G, R, 0xFF or C, M, Y, K.
    private var samples: [UInt8] = []
    /// Set when outputScanlines made no progress in the pass being output, so that the pass is not started again.
    private var skipsStartOutput = false
    /// The raw value of an ImageOrientation::Orientation: None.
    private(set) var orientation: UInt8 = 1
    #if USE_LCMS
    private var iccTransform: ColorTransform?
    #endif

    init(ignoreGammaAndColorProfile: Bool) {
        self.ignoreGammaAndColorProfile = ignoreGammaAndColorProfile
    }

    private func clear() {
        decompressor = nil
        #if USE_LCMS
        iccTransform = nil
        #endif
    }

    @discardableResult
    private func setFailed(_ frames: inout ImageDecoderFrameCache) -> Bool {
        clear()
        return frames.setFailed()
    }

    // MARK: Exif and ICC

    private static func readUInt16(_ data: [UInt8], _ offset: Int, isBigEndian: Bool) -> Int {
        if isBigEndian {
            return Int(data[offset]) << 8 | Int(data[offset + 1])
        }
        return Int(data[offset + 1]) << 8 | Int(data[offset])
    }

    private static func readUInt32(_ data: [UInt8], _ offset: Int, isBigEndian: Bool) -> Int {
        if isBigEndian {
            return Int(data[offset]) << 24 | Int(data[offset + 1]) << 16 | Int(data[offset + 2]) << 8
                | Int(data[offset + 3])
        }
        return Int(data[offset + 3]) << 24 | Int(data[offset + 2]) << 16 | Int(data[offset + 1]) << 8
            | Int(data[offset])
    }

    private static func checkExifHeader(_ marker: JPEGReader.Marker) -> (isBigEndian: Bool, ifdOffset: Int)? {
        // For exif data, the APP1 block is followed by 'E', 'x', 'i', 'f', '\0',
        // then a fill byte, and then a tiff file that contains the metadata.
        // A tiff file starts with 'I', 'I' (intel / little endian byte order) or
        // 'M', 'M' (motorola / big endian byte order), followed by (uint16_t)42,
        // followed by an uint32_t with the offset to the tag block, relative to the
        // tiff file start.
        let exifHeaderSize = 14
        let data = marker.data
        guard marker.marker == exifMarker,
            data.count >= exifHeaderSize,
            data[0] == 0x45, // 'E'
            data[1] == 0x78, // 'x'
            data[2] == 0x69, // 'i'
            data[3] == 0x66, // 'f'
            data[4] == 0,
            // data[5] is a fill byte
            (data[6] == 0x49 && data[7] == 0x49) || (data[6] == 0x4D && data[7] == 0x4D) // "II" or "MM"
        else {
            return nil
        }

        let isBigEndian = data[6] == 0x4D
        if readUInt16(data, 8, isBigEndian: isBigEndian) != 42 {
            return nil
        }

        return (isBigEndian, readUInt32(data, 10, isBigEndian: isBigEndian))
    }

    /// The raw value of an ImageOrientation::Orientation.
    private static func readImageOrientation(_ markers: [JPEGReader.Marker]) -> UInt8 {
        // The JPEG decoder looks at EXIF metadata.
        // FIXME: Possibly implement XMP and IPTC support.
        let orientationTag = 0x112
        let shortType = 3
        for marker in markers {
            guard let (isBigEndian, ifdOffset) = checkExifHeader(marker) else {
                continue
            }
            let offsetToTiffData = 6 // Account for 'Exif\0<fill byte>' header.
            let data = marker.data
            if data.count < offsetToTiffData || ifdOffset >= data.count - offsetToTiffData {
                continue
            }
            var offset = ifdOffset + offsetToTiffData

            // The jpeg exif container format contains a tiff block for metadata.
            // A tiff image file directory (ifd) consists of a uint16_t describing
            // the number of ifd entries, followed by that many entries.
            // When touching this code, it's useful to look at the tiff spec:
            // http://partners.adobe.com/public/developer/en/tiff/TIFF6.pdf
            if data.count - offset < 2 {
                continue
            }
            let tagCount = readUInt16(data, offset, isBigEndian: isBigEndian)
            offset += 2 // Skip over the uint16 that was just read.

            // Every ifd entry is 2 bytes of tag, 2 bytes of contents datatype,
            // 4 bytes of number-of-elements, and 4 bytes of either offset to the
            // tag data, or if the data is small enough, the inlined data itself.
            let ifdEntrySize = 12
            var index = 0
            while index < tagCount && data.count - offset >= ifdEntrySize {
                let tag = readUInt16(data, offset, isBigEndian: isBigEndian)
                let type = readUInt16(data, offset + 2, isBigEndian: isBigEndian)
                let count = readUInt32(data, offset + 4, isBigEndian: isBigEndian)
                if tag == orientationTag && type == shortType && count == 1 {
                    // ImageOrientation::fromEXIFValue.
                    let value = readUInt16(data, offset + 8, isBigEndian: isBigEndian)
                    return (1...8).contains(value) ? UInt8(value) : 1
                }
                index += 1
                offset += ifdEntrySize
            }
        }

        return 1
    }

    #if USE_LCMS
    private static func isICCMarker(_ marker: JPEGReader.Marker) -> Bool {
        marker.marker == iccMarker && marker.data.count >= iccHeaderSize
            && marker.data.starts(with: [0x49, 0x43, 0x43, 0x5F, 0x50, 0x52, 0x4F, 0x46, 0x49, 0x4C, 0x45, 0]) // "ICC_PROFILE\0"
    }

    private static func readICCProfile(_ markers: [JPEGReader.Marker]) -> [UInt8]? {
        var buffer: [UInt8] = []
        for marker in markers {
            if !isICCMarker(marker) {
                continue
            }

            let sequenceNumber = Int(marker.data[12])
            if sequenceNumber == 0 {
                return nil
            }

            let markerCount = Int(marker.data[13])
            if sequenceNumber > markerCount {
                return nil
            }

            buffer += marker.data[iccHeaderSize...]
        }

        if buffer.isEmpty {
            return nil
        }

        return buffer
    }

    private func setICCProfile(_ buffer: [UInt8]?) {
        guard let buffer else {
            return
        }

        guard let profile = ColorProfile(iccData: buffer.span), profile.isRGB, let srgbProfile = ColorProfile.sRGB()
        else {
            return
        }
        iccTransform = ColorTransform(from: profile, to: srgbProfile)
    }
    #endif

    // MARK: Output

    /// Whether every row was output; `false` when the decompressor suspends first, or the
    /// frame buffer cannot be made, which fails the image.
    private func outputScanlines(
        _ frames: inout ImageDecoderFrameCache,
        _ decompressor: JPEGReader,
        _ data: Span<UInt8>
    ) throws(JPEGReader.Stop) -> Bool {
        if frames.frameCount() == 0 {
            return false
        }

        // Initialize the framebuffer if needed.
        if frames.frameStatus(0) == .invalid {
            if !frames.initialize(0, frames.size) {
                return setFailed(&frames)
            }
            frames.setDecodingStatus(0, .partial)
            // The buffer is transparent outside the decoded area while the image is
            // loading. The completed image will be marked fully opaque in jpegComplete().
            frames.setHasAlpha(0, true)
        }

        let width = decompressor.outputWidth
        let isCMYK = decompressor.outputsCMYK
        let height = decompressor.outputHeight
        precondition(width == Int(frames.size.width) && height == Int(frames.size.height))
        if isCMYK {
            precondition(samples.count >= width * 4)
        }
        while decompressor.outputScanline < height {
            // jpeg_read_scanlines will increase the scanline counter, so we
            // save the scanline before calling it.
            let sourceY = decompressor.outputScanline
            precondition(sourceY >= 0 && sourceY < height)
            // Request one scanline.  Returns 0 or 1 scanlines.
            if isCMYK {
                if !(try decompressor.readScanline(data, into: &samples)) {
                    return false
                }
            }

            var stop: JPEGReader.Stop?
            frames.withPixels(0) { pixels in
                let rowStart = sourceY * width
                precondition(rowStart >= 0 && width <= pixels.count - rowStart)
                if !isCMYK {
                    // libjpeg writes B, G, R, 0xFF straight into the frame.
                    var row = pixels._mutatingExtracting(rowStart..<(rowStart + width))
                    do throws(JPEGReader.Stop) {
                        if !(try decompressor.readScanline(data, into: &row)) {
                            stop = .suspend
                            return
                        }
                    } catch {
                        stop = error
                        return
                    }
                } else {
                    // Source is 'Inverted CMYK', output is RGB.
                    // See: http://www.easyrgb.com/math.php?MATH=M12#text12
                    // Or: http://www.ilkeratalay.com/colorspacesfaq.php#rgb
                    // From CMYK to CMY:
                    // X =   X    * (1 -   K   ) +   K  [for X = C, M, or Y]
                    // Thus, from Inverted CMYK to CMY is:
                    // X = (1-iX) * (1 - (1-iK)) + (1-iK) => 1 - iX*iK
                    // From CMY (0..1) to RGB (0..1):
                    // R = 1 - C => 1 - (1 - iC*iK) => iC*iK  [G and B similar]
                    for x in 0..<width {
                        let k = UInt32(samples[x * 4 + 3])
                        let red = UInt32(samples[x * 4]) * k / 255
                        let green = UInt32(samples[x * 4 + 1]) * k / 255
                        let blue = UInt32(samples[x * 4 + 2]) * k / 255
                        pixels[rowStart + x] = 0xFF00_0000 | red << 16 | green << 8 | blue
                    }
                }

                #if USE_LCMS
                var row = pixels._mutatingExtracting(rowStart..<(rowStart + width))
                iccTransform?.transform(&row)
                #endif
            }
            switch stop {
            case .none:
                break
            case .suspend:
                return false
            case .error:
                throw .error
            }
        }
        return true
    }

    private func jpegComplete(_ frames: inout ImageDecoderFrameCache) {
        if frames.frameCount() == 0 {
            return
        }

        // Hand back an appropriately sized buffer, even if the image ended up being
        // empty.
        frames.setHasAlpha(0, false)
        frames.setDecodingStatus(0, .complete)
    }

    // MARK: Decoding

    /// Whether the decoding is done: `false` when the decompressor suspends, or when it fails the decoder.
    private func readerDecode(
        _ frames: inout ImageDecoderFrameCache,
        _ decompressor: JPEGReader,
        _ data: Span<UInt8>,
        onlySize: Bool
    ) -> Bool {
        decodingSizeOnly = onlySize

        do throws(JPEGReader.Stop) {
            return try decodeStep(&frames, decompressor, data)
        } catch {
            switch error {
            case .suspend:
                return false // I/O suspension.
            case .error:
                return setFailed(&frames)
            }
        }
    }

    private func decodeStep(
        _ frames: inout ImageDecoderFrameCache,
        _ decompressor: JPEGReader,
        _ data: Span<UInt8>
    ) throws(JPEGReader.Stop) -> Bool {
        if phase == .header {
            // Read file parameters with jpeg_read_header().
            try decompressor.readHeader(data)

            switch decompressor.colorSpace {
            case .grayscale, .rgb, .yCbCr:
                // libjpeg can convert GRAYSCALE and YCbCr image pixels to RGB.
                break
            case .cmyk, .ycck:
                // libjpeg can convert YCCK to CMYK, but neither to RGB, so we
                // manually convert CMKY to RGB.
                break
            case .unknown:
                return setFailed(&frames)
            }

            phase = .startDecompress

            // We can fill in the size now that the header is available.
            if !frames.setSize(WebCore.ImageDecoderSize(width: Int32(decompressor.imageWidth), height: Int32(decompressor.imageHeight))) {
                return false
            }

            orientation = Self.readImageOrientation(decompressor.savedMarkers)
            #if USE_LCMS
            if !ignoreGammaAndColorProfile && !decompressor.outputsCMYK {
                setICCProfile(Self.readICCProfile(decompressor.savedMarkers))
            }
            #endif

            // Make a one-row-high sample array that will go away when done with
            // image. Always make it big enough to hold an RGB row.
            samples = [UInt8](repeating: 0, count: decompressor.imageWidth * 4)

            if decodingSizeOnly {
                // We can stop here.
                return true
            }
        }

        if phase == .startDecompress {
            // Set parameters for decompression.
            // FIXME -- Should reset dct_method and dither mode for final pass
            // of progressive JPEG.
            // Start decompressor.
            try decompressor.startDecompress(data)

            // If this is a progressive JPEG ...
            phase = decompressor.bufferedImage ? .decompressProgressive : .decompressSequential
        }

        if phase == .decompressSequential {
            if !(try outputScanlines(&frames, decompressor, data)) {
                return false // I/O suspension.
            }

            // If we've completed image output...
            precondition(decompressor.outputScanline == decompressor.imageHeight)
            phase = .done
        }

        if phase == .decompressProgressive {
            var status: JPEGReader.ConsumeStatus
            repeat {
                status = try decompressor.consumeInput(data)
            } while status != .suspended && status != .reachedEOI

            while true {
                if decompressor.outputScanline == 0 && !skipsStartOutput {
                    var scan = decompressor.inputScanNumber

                    // If we haven't displayed anything yet
                    // (output_scan_number == 0) and we have enough data for
                    // a complete scan, force output of the last full scan.
                    if decompressor.outputScanNumber == 0 && scan > 1 && status != .reachedEOI {
                        scan -= 1
                    }

                    try decompressor.startOutput(data, scan: scan)
                }
                skipsStartOutput = false

                if !(try outputScanlines(&frames, decompressor, data)) {
                    if frames.failed() {
                        return false
                    }
                    if decompressor.outputScanline == 0 {
                        // Didn't manage to read any lines - flag so we
                        // don't call jpeg_start_output() multiple times for
                        // the same scan.
                        skipsStartOutput = true
                    }
                    return false // I/O suspension.
                }

                if decompressor.outputScanline == decompressor.imageHeight {
                    try decompressor.finishOutput(data)

                    if decompressor.inputComplete && decompressor.inputScanNumber == decompressor.outputScanNumber {
                        break
                    }

                    decompressor.resetOutputScanline()
                }
            }

            phase = .done
        }

        // Finish decompression.
        try decompressor.finishDecompress(data)
        jpegComplete(&frames)
        return true
    }

    /// Decodes the image.
    ///
    /// If `onlySize` is true, stops decoding after
    /// calculating the image size. If decoding fails but there is no more
    /// data coming, sets the "decode failure" flag.
    private func decode(
        _ frames: inout ImageDecoderFrameCache,
        _ data: Span<UInt8>,
        onlySize: Bool,
        allDataReceived: Bool
    ) {
        if frames.failed() {
            return
        }

        if decompressor == nil {
            clear()
            #if USE_LCMS
            // Keep APP2 blocks, for obtaining ICC profile data.
            let savesICCMarkers = !ignoreGammaAndColorProfile
            #else
            let savesICCMarkers = false
            #endif
            guard let decompressor = JPEGReader(savesICCMarkers: savesICCMarkers) else {
                setFailed(&frames)
                return
            }
            self.decompressor = decompressor
        }

        guard let decompressor else {
            return
        }

        // If we couldn't decode the image but we've received all the data, decoding
        // has failed.
        if !readerDecode(&frames, decompressor, data, onlySize: onlySize) && allDataReceived {
            setFailed(&frames)
        }
        // If we're done decoding the image, we don't need the JPEGImageReader
        // anymore.  (If we failed, setFailed has already cleared it.)
        else if frames.frameCount() > 0 && frames.isFrameComplete(0) {
            clear()
        }
    }
}

// MARK: - ImageDecoderCore's calls

extension JPEGImageDecoderState {
    func decodeSize(_ frames: inout ImageDecoderFrameCache, _ data: Span<UInt8>, allDataReceived: Bool) {
        decode(&frames, data, onlySize: true, allDataReceived: allDataReceived)
    }

    /// Whether frame `index` exists.
    @discardableResult
    func decodeFrame(_ frames: inout ImageDecoderFrameCache, _ data: Span<UInt8>, _ index: Int) -> Bool {
        if index != 0 {
            return false
        }

        if frames.frameCount() == 0 {
            frames.setFrameCount(1)
        }

        if !frames.isFrameComplete(0) {
            decode(&frames, data, onlySize: false, allDataReceived: frames.isAllDataReceived())
        }
        return true
    }

    /// The backing store of frame `index`.
    func frameBackingStore(_ frames: inout ImageDecoderFrameCache, _ data: Span<UInt8>, _ index: Int) -> WebCore.ImageBackingStore? {
        guard decodeFrame(&frames, data, index), frames.frameStatus(index) != .invalid else {
            return nil
        }
        return frames.frameBackingStore(index)
    }
}
