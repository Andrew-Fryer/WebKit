/*
 * Copyright (C) 2010, 2016 Apple Inc. All rights reserved.
 * Copyright (C) 2010 Google Inc. All rights reserved.
 * Copyright (C) 2010 Mozilla Corporation. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY APPLE INC. ``AS IS'' AND ANY
 * EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE INC. OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
 * PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
 * OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE. 
 */

#include "config.h"
#include "GraphicsContextGL.h"

#if ENABLE(WEBGL)

#include "FormatConverter.h"
#include "GCGLSpan.h"
#include "GraphicsContext.h"
#include "HostWindow.h"
#include "ImageBuffer.h"
#include "NativeImage.h"
#include "NotImplemented.h"
#include "PixelBuffer.h"
#include "VideoFrame.h"
#include <wtf/StdLibExtras.h>
#include <wtf/text/ParsingUtilities.h>

namespace WebCore {

GraphicsContextGL::Client::Client() = default;

GraphicsContextGL::Client::~Client() = default;

GraphicsContextGL::GraphicsContextGL(GraphicsContextGLAttributes attrs)
    : m_attrs(attrs)
{
}

GraphicsContextGL::~GraphicsContextGL() = default;

bool GraphicsContextGL::packImageData(std::span<const uint8_t> pixels, GCGLenum format, GCGLenum type, bool flipY, AlphaOp alphaOp, DataFormat sourceFormat, unsigned sourceImageWidth, unsigned sourceImageHeight, const IntRect& sourceImageSubRectangle, int depth, unsigned sourceUnpackAlignment, int unpackImageHeight, Vector<uint8_t>& data)
{
    if (!pixels.data())
        return false;

    // Output data is tightly packed (alignment == 1).
    PixelStoreParameters params;
    params.alignment = 1;
    auto packSizes = computeImageSize(format, type, sourceImageSubRectangle.size(), depth, params);
    if (!packSizes)
        return false;
    data.resize(packSizes->imageBytes);

    if (!packPixels(GCGLLentBytes { pixels }, sourceFormat, sourceImageWidth, sourceImageHeight, sourceImageSubRectangle, depth, sourceUnpackAlignment, unpackImageHeight, format, type, alphaOp, GCGLLentMutableBytes { data.mutableSpan() }, flipY))
        return false;
    return true;
}

bool GraphicsContextGL::extractPixelBuffer(const PixelBuffer& pixelBuffer, DataFormat sourceDataFormat, const IntRect& sourceImageSubRectangle, int depth, int unpackImageHeight, GCGLenum format, GCGLenum type, bool flipY, bool premultiplyAlpha, Vector<uint8_t>& data)
{
    int width = pixelBuffer.size().width();
    int height = pixelBuffer.size().height();

    // Output data is tightly packed (alignment == 1).
    PixelStoreParameters params;
    params.alignment = 1;
    auto packSizes = computeImageSize(format, type, sourceImageSubRectangle.size(), depth, params);
    if (!packSizes)
        return false;
    data.resize(packSizes->imageBytes);

    if (!packPixels(GCGLLentBytes { pixelBuffer.bytes() }, sourceDataFormat, width, height, sourceImageSubRectangle, depth, 0, unpackImageHeight, format, type, premultiplyAlpha ? AlphaOp::DoPremultiply : AlphaOp::DoNothing, GCGLLentMutableBytes { data.mutableSpan() }, flipY))
        return false;

    return true;
}

bool GraphicsContextGL::extractTextureData(unsigned width, unsigned height, GCGLenum format, GCGLenum type, const PixelStoreParameters& unpackParams, bool flipY, bool premultiplyAlpha, std::span<const uint8_t> pixels, Vector<uint8_t>& data)
{
    // Assumes format, type, etc. have already been validated.
    DataFormat sourceDataFormat = getDataFormat(format, type);
    if (sourceDataFormat == GraphicsContextGL::DataFormat::Invalid)
        return false;
    unsigned bytesPerPixel = computeBytesPerGroup(format, type);
    if (!bytesPerPixel)
        return false;
    auto packSizes = computeImageSize(format, type, { static_cast<int>(width), static_cast<int>(height) }, 1, unpackParams);
    if (!packSizes)
        return false;
    data.resize(width * height * bytesPerPixel);
    skip(pixels, packSizes->initialSkipBytes);
    if (!packPixels(GCGLLentBytes { pixels }, sourceDataFormat, unpackParams.rowLength ? unpackParams.rowLength : width, height, IntRect(0, 0, width, height), 1, unpackParams.alignment, 0, format, type, (premultiplyAlpha ? AlphaOp::DoPremultiply : AlphaOp::DoNothing), GCGLLentMutableBytes { data.mutableSpan() }, flipY))
        return false;
    return true;
}

void GraphicsContextGL::framebufferDiscard(GCGLenum, std::span<const GCGLenum>)
{
    notImplemented();
}

#if ENABLE(WEBXR)
void GraphicsContextGL::framebufferResolveRenderbuffer(GCGLenum, GCGLenum, GCGLenum, PlatformGLObject)
{
    notImplemented();
}
#endif

bool GraphicsContextGLPixelSpans::convertPixels(IntRect sourceDataSubRectangle, int depth, int unpackImageHeight, std::span<const unsigned char> source NOESCAPE, std::span<unsigned char> destination NOESCAPE, size_t destinationCursorOffset, int srcStride, int srcRowOffset, int dstStride, GraphicsContextGL::DataFormat sourceFormat, GraphicsContextGL::DataFormat destinationFormat, GraphicsContextGL::AlphaOp alphaOp)
{
    FormatConverter converter(sourceDataSubRectangle, depth, unpackImageHeight, source, destination.subspan(destinationCursorOffset), destination, srcStride, srcRowOffset, dstStride);
    converter.convert(sourceFormat, destinationFormat, alphaOp);
    return converter.success();
}

void GraphicsContextGLPixelSpans::copyRow(std::span<unsigned char> destination NOESCAPE, size_t destinationOffset, std::span<const unsigned char> source NOESCAPE)
{
    memcpySpan(destination.subspan(destinationOffset), source);
}

void GraphicsContextGL::paintToCanvas(NativeImage& image, const IntSize& canvasSize, GraphicsContext& context)
{
    if (canvasSize.isEmpty())
        return;

    auto imageSize = image.size();

    // CSS styling may cause the canvas's content to be resized on
    // the page. Go back to the Canvas to figure out the correct
    // width and height to draw.
    FloatRect canvasRect(FloatPoint(), canvasSize);
    // We want to completely overwrite the previous frame's
    // rendering results.

    GraphicsContextStateSaver stateSaver(context);
    context.setImageInterpolationQuality(InterpolationQuality::DoNotInterpolate);
    context.drawNativeImage(image, canvasRect, FloatRect { { }, imageSize }, { CompositeOperator::Copy });
}

void GraphicsContextGL::forceContextLost()
{
    m_contextLost = true;
    if (m_client)
        m_client->forceContextLost();
}

void GraphicsContextGL::didChangeMemoryCost()
{
    if (m_client)
        m_client->didChangeMemoryCost();
}

#if ENABLE(VIDEO)
RefPtr<NativeImage> GraphicsContextGL::videoFrameToNativeImage(VideoFrame& frame)
{
    auto size = frame.rotatedSize();
    auto imageBuffer = ImageBuffer::create(size, RenderingMode::Unaccelerated, RenderingPurpose::Unspecified, 1, ColorSpace::SRGB(), PixelFormat::BGRA8);
    if (!imageBuffer)
        return { };
    imageBuffer->context().drawVideoFrame(frame, { { }, size }, ShouldDiscardAlpha::Yes, { frame.orientation() });
    return ImageBuffer::sinkIntoNativeImage(WTF::move(imageBuffer));
}
#endif

} // namespace WebCore

#endif // ENABLE(WEBGL)
