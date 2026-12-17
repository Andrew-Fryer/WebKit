/*
 * Copyright (C) 2006 Apple Inc. All rights reserved.
 * Copyright (C) 2007-2009 Torch Mobile, Inc.
 * Copyright (C) Research In Motion Limited 2009-2010. All rights reserved.
 *
 * Portions are Copyright (C) 2001 mozilla.org
 *
 * Other contributors:
 *   Stuart Parmenter <stuart@mozilla.com>
 *   Max Stepin <maxstepin@gmail.com>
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

// The library calls of PNGImageDecoder.cpp's PNGImageReader and of its APNG frame streams (ImageCodecPNG.h).

#include "ImageCodecPNG.h"

#include <setjmp.h>
#include <stdlib.h>
#include <string.h>

#include <png.h>

struct WKPNGReader {
    png_structp png;
    png_infop info;
    bool isFrameStream;
    bool failed;
    bool complete;
    bool paused;
    bool hasInfo;
    bool inHeader;
    // Set by the handler during the header event.
    bool hasGamma;
    png_fixed_point screenGamma;
    png_fixed_point fileGamma;
    int pass;
    // The IHDR's values, and the channels the transforms make, kept at the header event: png_read_update_info
    // changes the info struct's to the transformed rows'.
    uint32_t width;
    uint32_t height;
    int bitDepth;
    int colorType;
    bool interlaced;
    int channels;
    size_t rowBytes;
    // How many of the received bytes libpng has been given.
    size_t readOffset;
    // The bytes the current call gave libpng, for png_process_data_pause's count.
    size_t currentBufferSize;
    WKPNGHandler handler;
    void* context;
};

// Called if the decoding of the image fails.
static void PNGAPI decodingFailed(png_structp png, png_const_charp message)
{
    (void)message;
    longjmp(png_jmpbuf(png), 1);
}

// Callbacks given to the read struct. The first is for warnings (we want to treat a particular warning as an
// error, which is why we have to register this callback).
static void PNGAPI decodingWarning(png_structp png, png_const_charp warningMsg)
{
    // Mozilla did this, so we will too.
    // Convert a tRNS warning to be an error (see
    // http://bugzilla.mozilla.org/show_bug.cgi?id=251381 )
    static const char missingPLTE[] = "Missing PLTE before tRNS";
    if (!strncmp(warningMsg, missingPLTE, sizeof(missingPLTE) - 1))
        png_error(png, warningMsg);
}

static void replied(WKPNGReader* reader, WKPNGReply reply)
{
    switch (reply) {
    case WKPNGReplyProceed:
        return;
    case WKPNGReplyPause:
        // '0' argument to png_process_data_pause means: Do not cache unprocessed data.
        reader->readOffset = reader->currentBufferSize - png_process_data_pause(reader->png, 0);
        reader->paused = true;
        return;
    case WKPNGReplyFail:
        longjmp(png_jmpbuf(reader->png), 1);
    }
}

static int expectedChannels(const WKPNGReader* reader)
{
    int colorType = png_get_color_type(reader->png, reader->info);
    bool hasAlpha = (colorType & PNG_COLOR_MASK_ALPHA) || png_get_valid(reader->png, reader->info, PNG_INFO_tRNS);
    return hasAlpha ? 4 : 3;
}

// Called when we have obtained the header information (including the size).
static void PNGAPI headerAvailable(png_structp png, png_infop info)
{
    WKPNGReader* reader = png_get_progressive_ptr(png);
    reader->hasInfo = true;
    reader->hasGamma = false;

    // The options we set here match what Mozilla does.
    int colorType = png_get_color_type(png, info);
    int bitDepth = png_get_bit_depth(png, info);
    reader->width = png_get_image_width(png, info);
    reader->height = png_get_image_height(png, info);
    reader->bitDepth = bitDepth;
    reader->colorType = colorType;
    reader->interlaced = png_get_interlace_type(png, info) == PNG_INTERLACE_ADAM7;
    reader->channels = expectedChannels(reader);

    // Expand to ensure we use 24-bit for RGB and 32-bit for RGBA.
    if (colorType == PNG_COLOR_TYPE_PALETTE)
        png_set_expand(png);

    if (colorType == PNG_COLOR_TYPE_GRAY && bitDepth < 8)
        png_set_expand(png);

    if (png_get_valid(png, info, PNG_INFO_tRNS))
        png_set_expand(png);

    if (bitDepth == 16)
        png_set_strip_16(png);

    if (colorType == PNG_COLOR_TYPE_GRAY || colorType == PNG_COLOR_TYPE_GRAY_ALPHA)
        png_set_gray_to_rgb(png);

    reader->inHeader = true;
    WKPNGReply reply = reader->handler(reader->context, WKPNGEventHeader, 0, NULL, 0, 0);
    reader->inHeader = false;
    if (reply == WKPNGReplyFail)
        longjmp(png_jmpbuf(png), 1);

    // Deal with gamma and keep it under our control.
    if (reader->hasGamma)
        png_set_gamma_fixed(png, reader->screenGamma, reader->fileGamma);

    // Tell libpng to send us rows for interlaced pngs.
    if (reader->isFrameStream || reader->interlaced)
        png_set_interlace_handling(png);

    // Update our info now.
    png_read_update_info(png, info);
    if (png_get_channels(png, info) != reader->channels)
        longjmp(png_jmpbuf(png), 1);
    reader->rowBytes = png_get_rowbytes(png, info);
    if (reader->channels <= 0 || reader->width > SIZE_MAX / (size_t)reader->channels || reader->rowBytes < (size_t)reader->width * (size_t)reader->channels)
        longjmp(png_jmpbuf(png), 1);

    replied(reader, reply);
}

// Called when a row is ready.
static void PNGAPI rowAvailable(png_structp png, png_bytep rowBuffer, png_uint_32 rowIndex, int interlacePass)
{
    WKPNGReader* reader = png_get_progressive_ptr(png);
    if (!reader->hasInfo || interlacePass < 0 || interlacePass > 6)
        longjmp(png_jmpbuf(png), 1);
    reader->pass = interlacePass;
    WKPNGReply reply = reader->handler(reader->context, WKPNGEventRow, rowIndex, rowBuffer, rowBuffer ? reader->rowBytes : 0, 0);
    replied(reader, reply);
}

// Called when we have completely finished decoding the image.
static void PNGAPI pngComplete(png_structp png, png_infop info)
{
    (void)info;
    WKPNGReader* reader = png_get_progressive_ptr(png);
    reader->complete = true;
}

// Called when we found user chunks.
static int PNGAPI readChunks(png_structp png, png_unknown_chunkp chunk)
{
    WKPNGReader* reader = png_get_user_chunk_ptr(png);
    uint32_t type = (uint32_t)chunk->name[0] << 24 | (uint32_t)chunk->name[1] << 16 | (uint32_t)chunk->name[2] << 8 | chunk->name[3];
    WKPNGReply reply = reader->handler(reader->context, WKPNGEventChunk, 0, chunk->data, chunk->size, type);
    replied(reader, reply);
    return 1;
}

WKPNGReader* wkPNGReaderCreate(bool isFrameStream)
{
    WKPNGReader* reader = calloc(1, sizeof(WKPNGReader));
    if (!reader)
        return NULL;
    reader->isFrameStream = isFrameStream;
    reader->png = png_create_read_struct(PNG_LIBPNG_VER_STRING, 0, decodingFailed, isFrameStream ? 0 : decodingWarning);
    if (!reader->png) {
        free(reader);
        return NULL;
    }
    reader->info = png_create_info_struct(reader->png);
    if (!reader->info) {
        png_destroy_read_struct(&reader->png, NULL, NULL);
        free(reader);
        return NULL;
    }
    if (setjmp(png_jmpbuf(reader->png))) {
        png_destroy_read_struct(&reader->png, &reader->info, NULL);
        free(reader);
        return NULL;
    }
    if (isFrameStream)
        png_set_crc_action(reader->png, PNG_CRC_QUIET_USE, PNG_CRC_QUIET_USE);
    png_set_progressive_read_fn(reader->png, reader, headerAvailable, rowAvailable, pngComplete);
    if (!isFrameStream) {
        png_byte apngChunks[] = { "acTL\0fcTL\0fdAT\0" };
        png_set_keep_unknown_chunks(reader->png, 1, apngChunks, 3);
        png_set_read_user_chunk_fn(reader->png, reader, readChunks);
    }
    return reader;
}

void wkPNGReaderDestroy(WKPNGReader* reader)
{
    // This will zero the pointers.
    png_destroy_read_struct(&reader->png, &reader->info, NULL);
    free(reader);
}

WKPNGResult wkPNGReaderProcess(WKPNGReader* reader, const uint8_t* data, size_t size, WKPNGHandler handler, void* context)
{
    if (reader->failed || reader->handler || size < reader->readOffset || (!data && size)) {
        reader->failed = true;
        return WKPNGResultFailed;
    }
    if (reader->complete)
        return WKPNGResultComplete;

    reader->handler = handler;
    reader->context = context;
    reader->paused = false;

    // We need to do the setjmp here. Otherwise bad things will happen.
    if (setjmp(png_jmpbuf(reader->png))) {
        reader->inHeader = false;
        reader->handler = NULL;
        reader->context = NULL;
        reader->failed = true;
        return WKPNGResultFailed;
    }

    size_t bytesToSkip = reader->readOffset;
    size_t bytesToUse = size - bytesToSkip;
    reader->readOffset += bytesToUse;
    reader->currentBufferSize = reader->readOffset;
    if (bytesToUse)
        png_process_data(reader->png, reader->info, (png_bytep)(data + bytesToSkip), bytesToUse);

    reader->handler = NULL;
    reader->context = NULL;
    if (reader->complete)
        return WKPNGResultComplete;
    return reader->paused ? WKPNGResultPaused : WKPNGResultNeedMoreData;
}

void wkPNGReaderSetGamma(WKPNGReader* reader, int32_t screenGamma, int32_t fileGamma)
{
    if (reader->failed || !reader->inHeader)
        return;
    reader->hasGamma = true;
    reader->screenGamma = screenGamma;
    reader->fileGamma = fileGamma;
}

uint32_t wkPNGReaderWidth(const WKPNGReader* reader)
{
    if (reader->failed)
        return 0;
    return reader->hasInfo ? reader->width : png_get_image_width(reader->png, reader->info);
}

uint32_t wkPNGReaderHeight(const WKPNGReader* reader)
{
    if (reader->failed)
        return 0;
    return reader->hasInfo ? reader->height : png_get_image_height(reader->png, reader->info);
}

int wkPNGReaderBitDepth(const WKPNGReader* reader)
{
    if (reader->failed)
        return 0;
    return reader->hasInfo ? reader->bitDepth : png_get_bit_depth(reader->png, reader->info);
}

int wkPNGReaderColorType(const WKPNGReader* reader)
{
    if (reader->failed)
        return 0;
    return reader->hasInfo ? reader->colorType : png_get_color_type(reader->png, reader->info);
}

bool wkPNGReaderInterlaced(const WKPNGReader* reader)
{
    if (reader->failed)
        return false;
    return reader->hasInfo ? reader->interlaced : png_get_interlace_type(reader->png, reader->info) == PNG_INTERLACE_ADAM7;
}

int wkPNGReaderOutputChannels(const WKPNGReader* reader)
{
    return reader->failed ? 0 : reader->channels;
}

int wkPNGReaderPass(const WKPNGReader* reader)
{
    return reader->failed ? 0 : reader->pass;
}

size_t wkPNGReaderPalette(const WKPNGReader* reader, uint8_t* buffer, size_t bufferSize)
{
    png_colorp palette = NULL;
    int count = 0;
    if (reader->failed || !reader->hasInfo || !png_get_PLTE(reader->png, reader->info, &palette, &count) || count <= 0)
        return 0;
    size_t entries = (size_t)count < bufferSize / 3 ? (size_t)count : bufferSize / 3;
    for (size_t i = 0; i < entries; ++i) {
        buffer[3 * i] = palette[i].red;
        buffer[3 * i + 1] = palette[i].green;
        buffer[3 * i + 2] = palette[i].blue;
    }
    return entries;
}

bool wkPNGReaderTransparency(const WKPNGReader* reader, uint8_t* buffer, size_t bufferSize, size_t* alphaCount, uint16_t* red, uint16_t* green, uint16_t* blue, uint16_t* gray)
{
    *alphaCount = 0;
    *red = *green = *blue = *gray = 0;
    if (reader->failed || !reader->hasInfo || !png_get_valid(reader->png, reader->info, PNG_INFO_tRNS))
        return false;
    png_bytep trns = NULL;
    int trnsCount = 0;
    png_color_16p transValues = NULL;
    png_get_tRNS(reader->png, reader->info, &trns, &trnsCount, &transValues);
    if (trns && trnsCount > 0) {
        size_t count = (size_t)trnsCount < bufferSize ? (size_t)trnsCount : bufferSize;
        memcpy(buffer, trns, count);
        *alphaCount = count;
    }
    if (transValues) {
        *red = transValues->red;
        *green = transValues->green;
        *blue = transValues->blue;
        *gray = transValues->gray;
    }
    return true;
}

bool wkPNGReaderGamma(const WKPNGReader* reader, int32_t* gamma)
{
    png_fixed_point value = 0;
    if (reader->failed || !reader->hasInfo || !png_get_gAMA_fixed(reader->png, reader->info, &value))
        return false;
    *gamma = value;
    return true;
}

static bool iccProfile(const WKPNGReader* reader, png_bytep* data, png_uint_32* length)
{
    png_charp name = NULL;
    int compressionType = 0;
    return !reader->failed && reader->hasInfo && png_get_iCCP(reader->png, reader->info, &name, &compressionType, data, length);
}

size_t wkPNGReaderICCProfileLength(const WKPNGReader* reader)
{
    png_bytep data = NULL;
    png_uint_32 length = 0;
    return iccProfile(reader, &data, &length) && data ? length : 0;
}

size_t wkPNGReaderICCProfile(const WKPNGReader* reader, uint8_t* buffer, size_t bufferSize)
{
    png_bytep data = NULL;
    png_uint_32 length = 0;
    if (!iccProfile(reader, &data, &length) || !data || length > bufferSize)
        return 0;
    memcpy(buffer, data, length);
    return length;
}
