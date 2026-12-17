/*
 * Copyright (C) 2006 Apple Inc. All rights reserved.
 * Copyright (C) 2026 Apple Inc. All rights reserved.
 *
 * Portions are Copyright (C) 2001 mozilla.org
 *
 * Other contributors:
 *   Stuart Parmenter <stuart@mozilla.com>
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with this library; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA  02110-1301  USA
 *
 * Alternatively, the contents of this file may be used under the terms
 * of either the Mozilla Public License Version 1.1, found at
 * http://www.mozilla.org/MPL/ (the "MPL") or the GNU General Public
 * License Version 2.0, found at http://www.fsf.org/copyleft/gpl.html
 * (the "GPL"), in which case the provisions of the MPL or the GPL are
 * applicable instead of those above.  If you wish to allow use of your
 * version of this file only under the terms of one of those two
 * licenses (the MPL or the GPL) and not to allow others to use your
 * version of this file under the LGPL, indicate your decision by
 * deletingthe provisions above and replace them with the notice and
 * other provisions required by the MPL or the GPL, as the case may be.
 * If you do not delete the provisions above, a recipient may use your
 * version of this file under any of the LGPL, the MPL or the GPL.
 */

// The library calls of JPEGImageDecoder.cpp's JPEGImageReader, one function each (ImageCodecJPEG.h).

#include "ImageCodecJPEG.h"

#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <jpeglib.h>

enum {
    exifMarker = JPEG_APP0 + 1,
    iccMarker = JPEG_APP0 + 2,
};

struct WKJPEGErrorManager {
    struct jpeg_error_mgr pub; // "public" fields for IJG library
    jmp_buf setjmpBuffer; // For handling catastropic errors
};

struct WKJPEGReader {
    struct jpeg_decompress_struct info;
    struct WKJPEGErrorManager error;
    struct jpeg_source_mgr source;
    // The offset in the received bytes of the next byte libjpeg reads, kept between calls.
    size_t readOffset;
    // Bytes skip_input_data asked to skip past the ones received.
    size_t bytesToSkip;
    // The start of the bytes the current call was given, null between calls.
    const uint8_t* callData;
    // Whether a call failed, after which libjpeg's state is not used again.
    bool failed;
    // Whether jpeg_finish_output completed the previous buffered-image pass, allowing output_scanline reset.
    bool outputFinished;
    // A row for libjpeg's own RGB output (3 bytes a pixel), when the library has no BGRA output.
    JSAMPLE* rgbRow;
    size_t rgbRowSize;
};

// Override the standard error method in the IJG JPEG decoder code.
static void errorExit(j_common_ptr cinfo)
{
    // Return control to the setjmp point.
    struct WKJPEGErrorManager* error = (struct WKJPEGErrorManager*)cinfo->err;
    longjmp(error->setjmpBuffer, -1);
}

static void initSource(j_decompress_ptr info)
{
    (void)info;
}

static boolean fillInputBuffer(j_decompress_ptr info)
{
    (void)info;
    // Each call sets things up properly, so if this function is ever called, then we have hit the end of the
    // buffer. A return value of false indicates that we have no data to supply yet.
    return FALSE;
}

static void skipInputData(j_decompress_ptr info, long numBytes)
{
    if (numBytes <= 0)
        return;
    struct jpeg_source_mgr* source = info->src;
    size_t bytesToSkip = (size_t)numBytes < source->bytes_in_buffer ? (size_t)numBytes : source->bytes_in_buffer;
    source->bytes_in_buffer -= bytesToSkip;
    source->next_input_byte += bytesToSkip;
    struct WKJPEGReader* reader = (struct WKJPEGReader*)info->client_data;
    reader->bytesToSkip += (size_t)numBytes - bytesToSkip;
}

static void termSource(j_decompress_ptr info)
{
    (void)info;
}

WKJPEGReader* wkJPEGReaderCreate(bool savesICCMarkers)
{
    WKJPEGReader* reader = calloc(1, sizeof(WKJPEGReader));
    if (!reader)
        return NULL;

    // We set up the normal JPEG error routines, then override error_exit.
    reader->info.err = jpeg_std_error(&reader->error.pub);
    reader->error.pub.error_exit = errorExit;
    reader->info.client_data = reader;

    if (setjmp(reader->error.setjmpBuffer)) {
        jpeg_destroy_decompress(&reader->info);
        free(reader);
        return NULL;
    }

    // Allocate and initialize JPEG decompression object.
    jpeg_create_decompress(&reader->info);

    reader->source.init_source = initSource;
    reader->source.fill_input_buffer = fillInputBuffer;
    reader->source.skip_input_data = skipInputData;
    reader->source.resync_to_restart = jpeg_resync_to_restart;
    reader->source.term_source = termSource;
    reader->info.src = &reader->source;

    // Keep APP1 blocks, for obtaining exif data.
    jpeg_save_markers(&reader->info, exifMarker, 0xFFFF);
    // Keep APP2 blocks, for obtaining ICC profile data.
    if (savesICCMarkers)
        jpeg_save_markers(&reader->info, iccMarker, 0xFFFF);
    return reader;
}

void wkJPEGReaderDestroy(WKJPEGReader* reader)
{
    jpeg_destroy_decompress(&reader->info);
    free(reader->rgbRow);
    free(reader);
}

// Points the source at the received bytes past those already read, skipping what skip_input_data left to skip.
// False when the bytes are fewer than were read before.
static bool beginCall(WKJPEGReader* reader, const uint8_t* data, size_t size)
{
    if (reader->failed || size < reader->readOffset || (!data && size))
        return false;
    size_t available = size - reader->readOffset;
    size_t skipped = reader->bytesToSkip < available ? reader->bytesToSkip : available;
    reader->readOffset += skipped;
    reader->bytesToSkip -= skipped;
    reader->callData = data;
    reader->source.next_input_byte = data ? data + reader->readOffset : NULL;
    reader->source.bytes_in_buffer = size - reader->readOffset;
    return true;
}

// Records how far libjpeg read and clears the source, so no pointer into the bytes outlives the call.
static void endCall(WKJPEGReader* reader)
{
    if (reader->callData)
        reader->readOffset = (size_t)(reader->source.next_input_byte - reader->callData);
    reader->callData = NULL;
    reader->source.next_input_byte = NULL;
    reader->source.bytes_in_buffer = 0;
}

static WKJPEGResult fail(WKJPEGReader* reader)
{
    reader->failed = true;
    reader->outputFinished = false;
    reader->callData = NULL;
    reader->source.next_input_byte = NULL;
    reader->source.bytes_in_buffer = 0;
    return WKJPEGResultError;
}

static bool hasBGRAOutput(void)
{
#if defined(JCS_ALPHA_EXTENSIONS)
    return true;
#else
    return false;
#endif
}

WKJPEGResult wkJPEGReaderReadHeader(WKJPEGReader* reader, const uint8_t* data, size_t size)
{
    if (!beginCall(reader, data, size))
        return fail(reader);
    if (setjmp(reader->error.setjmpBuffer))
        return fail(reader);

    // Read file parameters with jpeg_read_header().
    if (jpeg_read_header(&reader->info, TRUE) == JPEG_SUSPENDED) {
        endCall(reader);
        return WKJPEGResultSuspended; // I/O suspension.
    }

    switch (reader->info.jpeg_color_space) {
    case JCS_GRAYSCALE:
    case JCS_RGB:
    case JCS_YCbCr:
        // libjpeg can convert GRAYSCALE and YCbCr image pixels to RGB.
#if defined(JCS_ALPHA_EXTENSIONS)
        reader->info.out_color_space = JCS_EXT_BGRA;
#else
        reader->info.out_color_space = JCS_RGB;
#endif
        break;
    case JCS_CMYK:
    case JCS_YCCK:
        // libjpeg can convert YCCK to CMYK, but neither to RGB, so the caller converts CMKY to RGB.
        reader->info.out_color_space = JCS_CMYK;
        break;
    default:
        // The caller fails the image.
        endCall(reader);
        return WKJPEGResultDone;
    }

    // Don't allocate a giant and superfluous memory buffer when the image is a sequential JPEG.
    reader->info.buffered_image = jpeg_has_multiple_scans(&reader->info);

    // Used to set up image size so arrays can be allocated.
    jpeg_calc_output_dimensions(&reader->info);
    endCall(reader);
    return WKJPEGResultDone;
}

WKJPEGResult wkJPEGReaderStartDecompress(WKJPEGReader* reader, const uint8_t* data, size_t size)
{
    if (!beginCall(reader, data, size))
        return fail(reader);
    if (setjmp(reader->error.setjmpBuffer))
        return fail(reader);

    // Set parameters for decompression.
    // FIXME -- Should reset dct_method and dither mode for final pass of progressive JPEG.
    reader->info.dct_method = JDCT_ISLOW;
    reader->info.dither_mode = JDITHER_FS;
    reader->info.do_fancy_upsampling = TRUE;
    reader->info.enable_2pass_quant = FALSE;
    reader->info.do_block_smoothing = TRUE;

    // Start decompressor.
    reader->outputFinished = false;
    boolean started = jpeg_start_decompress(&reader->info);
    endCall(reader);
    return started ? WKJPEGResultDone : WKJPEGResultSuspended;
}

WKJPEGResult wkJPEGReaderReadScanline(WKJPEGReader* reader, const uint8_t* data, size_t size, uint8_t* row, size_t rowSize)
{
    if (reader->failed)
        return WKJPEGResultError;
    if (reader->info.output_scanline >= reader->info.output_height)
        return fail(reader);
    size_t width = reader->info.output_width;
    if (!width || width > SIZE_MAX / 4 || rowSize < width * 4)
        return fail(reader);
    bool convertsRGB = !hasBGRAOutput() && reader->info.out_color_space == JCS_RGB;
    if (convertsRGB) {
        if (width > SIZE_MAX / 3)
            return fail(reader);
        size_t neededSize = width * 3;
        if (reader->rgbRowSize < neededSize) {
            JSAMPLE* newRow = realloc(reader->rgbRow, neededSize);
            if (!newRow)
                return fail(reader);
            reader->rgbRow = newRow;
            reader->rgbRowSize = neededSize;
        }
    }
    reader->outputFinished = false;
    if (!beginCall(reader, data, size))
        return fail(reader);
    if (setjmp(reader->error.setjmpBuffer))
        return fail(reader);

    // Request one scanline. Returns 0 or 1 scanlines.
    JSAMPROW rows[1] = { convertsRGB ? reader->rgbRow : row };
    JDIMENSION read = jpeg_read_scanlines(&reader->info, rows, 1);
    endCall(reader);
    if (read != 1)
        return WKJPEGResultSuspended;
    if (convertsRGB) {
        for (size_t x = 0; x < width; ++x) {
            row[x * 4] = reader->rgbRow[x * 3 + 2];
            row[x * 4 + 1] = reader->rgbRow[x * 3 + 1];
            row[x * 4 + 2] = reader->rgbRow[x * 3];
            row[x * 4 + 3] = 0xFF;
        }
    }
    return WKJPEGResultDone;
}

WKJPEGConsumeResult wkJPEGReaderConsumeInput(WKJPEGReader* reader, const uint8_t* data, size_t size)
{
    if (!beginCall(reader, data, size)) {
        fail(reader);
        return WKJPEGConsumeError;
    }
    if (setjmp(reader->error.setjmpBuffer)) {
        fail(reader);
        return WKJPEGConsumeError;
    }

    int status = jpeg_consume_input(&reader->info);
    endCall(reader);
    switch (status) {
    case JPEG_SUSPENDED:
        return WKJPEGConsumeSuspended;
    case JPEG_REACHED_SOS:
        return WKJPEGConsumeReachedSOS;
    case JPEG_REACHED_EOI:
        return WKJPEGConsumeReachedEOI;
    case JPEG_ROW_COMPLETED:
        return WKJPEGConsumeRowCompleted;
    case JPEG_SCAN_COMPLETED:
        return WKJPEGConsumeScanCompleted;
    default:
        fail(reader);
        return WKJPEGConsumeError;
    }
}

WKJPEGResult wkJPEGReaderStartOutput(WKJPEGReader* reader, const uint8_t* data, size_t size, int scan)
{
    if (!beginCall(reader, data, size))
        return fail(reader);
    if (setjmp(reader->error.setjmpBuffer))
        return fail(reader);

    reader->outputFinished = false;
    boolean started = jpeg_start_output(&reader->info, scan);
    endCall(reader);
    return started ? WKJPEGResultDone : WKJPEGResultSuspended;
}

WKJPEGResult wkJPEGReaderFinishOutput(WKJPEGReader* reader, const uint8_t* data, size_t size)
{
    if (!beginCall(reader, data, size))
        return fail(reader);
    if (setjmp(reader->error.setjmpBuffer))
        return fail(reader);

    boolean finished = jpeg_finish_output(&reader->info);
    if (finished)
        reader->outputFinished = true;
    endCall(reader);
    return finished ? WKJPEGResultDone : WKJPEGResultSuspended;
}

WKJPEGResult wkJPEGReaderFinishDecompress(WKJPEGReader* reader, const uint8_t* data, size_t size)
{
    if (!beginCall(reader, data, size))
        return fail(reader);
    if (setjmp(reader->error.setjmpBuffer))
        return fail(reader);

    reader->outputFinished = false;
    boolean finished = jpeg_finish_decompress(&reader->info);
    endCall(reader);
    return finished ? WKJPEGResultDone : WKJPEGResultSuspended;
}

void wkJPEGReaderResetOutputScanline(WKJPEGReader* reader)
{
    // Only reset output_scanline in buffered-image mode after finishOutput has completed a pass,
    // so callers cannot desynchronize libjpeg's internal row buffers mid-scan or after failure.
    if (reader->failed || !reader->info.buffered_image || !reader->outputFinished)
        return;
    reader->outputFinished = false;
    reader->info.output_scanline = 0;
}

WKJPEGColorSpace wkJPEGReaderColorSpace(const WKJPEGReader* reader)
{
    if (reader->failed)
        return WKJPEGColorSpaceUnknown;
    switch (reader->info.jpeg_color_space) {
    case JCS_GRAYSCALE:
        return WKJPEGColorSpaceGrayscale;
    case JCS_RGB:
        return WKJPEGColorSpaceRGB;
    case JCS_YCbCr:
        return WKJPEGColorSpaceYCbCr;
    case JCS_CMYK:
        return WKJPEGColorSpaceCMYK;
    case JCS_YCCK:
        return WKJPEGColorSpaceYCCK;
    default:
        return WKJPEGColorSpaceUnknown;
    }
}

bool wkJPEGReaderOutputsCMYK(const WKJPEGReader* reader)
{
    return !reader->failed && reader->info.out_color_space == JCS_CMYK;
}

bool wkJPEGReaderBufferedImage(const WKJPEGReader* reader)
{
    return !reader->failed && reader->info.buffered_image;
}

uint32_t wkJPEGReaderImageWidth(const WKJPEGReader* reader)
{
    return reader->failed ? 0 : reader->info.image_width;
}

uint32_t wkJPEGReaderImageHeight(const WKJPEGReader* reader)
{
    return reader->failed ? 0 : reader->info.image_height;
}

uint32_t wkJPEGReaderOutputWidth(const WKJPEGReader* reader)
{
    return reader->failed ? 0 : reader->info.output_width;
}

uint32_t wkJPEGReaderOutputHeight(const WKJPEGReader* reader)
{
    return reader->failed ? 0 : reader->info.output_height;
}

uint32_t wkJPEGReaderOutputScanline(const WKJPEGReader* reader)
{
    return reader->failed ? 0 : reader->info.output_scanline;
}

int wkJPEGReaderInputScanNumber(const WKJPEGReader* reader)
{
    return reader->failed ? 0 : reader->info.input_scan_number;
}

int wkJPEGReaderOutputScanNumber(const WKJPEGReader* reader)
{
    return reader->failed ? 0 : reader->info.output_scan_number;
}

bool wkJPEGReaderInputComplete(WKJPEGReader* reader)
{
    if (reader->failed)
        return false;
    if (setjmp(reader->error.setjmpBuffer)) {
        fail(reader);
        return false;
    }
    return jpeg_input_complete(&reader->info);
}

static jpeg_saved_marker_ptr markerAt(const WKJPEGReader* reader, size_t index)
{
    if (reader->failed)
        return NULL;
    jpeg_saved_marker_ptr marker = reader->info.marker_list;
    for (size_t i = 0; marker && i < index; ++i)
        marker = marker->next;
    return marker;
}

size_t wkJPEGReaderMarkerCount(const WKJPEGReader* reader)
{
    if (reader->failed)
        return 0;
    size_t count = 0;
    for (jpeg_saved_marker_ptr marker = reader->info.marker_list; marker; marker = marker->next)
        ++count;
    return count;
}

uint8_t wkJPEGReaderMarkerCode(const WKJPEGReader* reader, size_t index)
{
    jpeg_saved_marker_ptr marker = markerAt(reader, index);
    return marker ? marker->marker : 0;
}

size_t wkJPEGReaderMarkerLength(const WKJPEGReader* reader, size_t index)
{
    jpeg_saved_marker_ptr marker = markerAt(reader, index);
    return marker ? marker->data_length : 0;
}

size_t wkJPEGReaderMarkerData(const WKJPEGReader* reader, size_t index, uint8_t* buffer, size_t bufferSize)
{
    jpeg_saved_marker_ptr marker = markerAt(reader, index);
    if (!marker || marker->data_length > bufferSize)
        return 0;
    if (marker->data_length)
        memcpy(buffer, marker->data, marker->data_length);
    return marker->data_length;
}
