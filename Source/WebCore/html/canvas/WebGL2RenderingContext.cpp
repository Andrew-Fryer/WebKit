/*
 * Copyright (C) 2015-2023 Apple Inc. All rights reserved.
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
#include "WebGL2RenderingContext.h"

#if ENABLE(WEBGL)

#include "BufferSource.h"
#include "CachedImage.h"
#include "ContextDestructionObserverInlines.h"
#include "EXTClipControl.h"
#include "EXTColorBufferFloat.h"
#include "EXTColorBufferHalfFloat.h"
#include "EXTConservativeDepth.h"
#include "EXTDepthClamp.h"
#include "EXTDisjointTimerQueryWebGL2.h"
#include "EXTFloatBlend.h"
#include "EXTPolygonOffsetClamp.h"
#include "EXTRenderSnorm.h"
#include "EXTTextureCompressionBPTC.h"
#include "EXTTextureCompressionRGTC.h"
#include "EXTTextureFilterAnisotropic.h"
#include "EXTTextureMirrorClampToEdge.h"
#include "EXTTextureNorm16.h"
#include "EventLoop.h"
#include "HTMLCanvasElement.h"
#include "HTMLImageElement.h"
#include "HTMLVideoElement.h"
#include "ImageBitmap.h"
#include "ImageData.h"
#include "InspectorInstrumentation.h"
#include "KHRParallelShaderCompile.h"
#include "Logging.h"
#include "NVShaderNoperspectiveInterpolation.h"
#include "OESDrawBuffersIndexed.h"
#include "OESSampleVariables.h"
#include "OESShaderMultisampleInterpolation.h"
#include "OESTextureFloatLinear.h"
#include "OffscreenCanvas.h"
#include "RenderBox.h"
#include "ScriptExecutionContextInlines.h"
#include "Settings.h"
#include "WebCodecsVideoFrame.h"
#include "WebCoreOpaqueRootInlines.h"
#include "WebGLActiveInfo.h"
#include "WebGLBlendFuncExtended.h"
#include "WebGLBuffer.h"
#include "WebGLClipCullDistance.h"
#include "WebGLCompressedTextureASTC.h"
#include "WebGLCompressedTextureETC.h"
#include "WebGLCompressedTextureETC1.h"
#include "WebGLCompressedTexturePVRTC.h"
#include "WebGLCompressedTextureS3TC.h"
#include "WebGLCompressedTextureS3TCsRGB.h"
#include "WebGLDebugRendererInfo.h"
#include "WebGLDebugShaders.h"
#include "WebGLDefaultFramebuffer.h"
#include "WebGLDrawInstancedBaseVertexBaseInstance.h"
#include "WebGLFramebuffer.h"
#include "WebGLLoseContext.h"
#include "WebGLMultiDraw.h"
#include "WebGLMultiDrawInstancedBaseVertexBaseInstance.h"
#include "WebGLPolygonMode.h"
#include "WebGLProgram.h"
#include "WebGLProvokingVertex.h"
#include "WebGLQuery.h"
#include "WebGLRenderSharedExponent.h"
#include "WebGLRenderbuffer.h"
#include "WebGLSampler.h"
#include "WebGLStencilTexturing.h"
#include "WebGLSync.h"
#include "WebGLTexture.h"
#include "WebGLTransformFeedback.h"
#include "WebGLUniformLocation.h"
#include "WebGLUtilities.h"
#include "WebGLVertexArrayObject.h"
#include "WebGLVertexArrayObjectOES.h"
#include <JavaScriptCore/GenericTypedArrayViewInlines.h>
#include <JavaScriptCore/HeapInlines.h>
#include <JavaScriptCore/JSGenericTypedArrayViewInlines.h>
#include <JavaScriptCore/SlotVisitor.h>
#include <JavaScriptCore/SlotVisitorInlines.h>
#include <JavaScriptCore/TypedArrayType.h>
#include <algorithm>
#include <wtf/Lock.h>
#include <wtf/Locker.h>
#include <wtf/TZoneMallocInlines.h>
#include <wtf/Compiler.h>

namespace WebCore {

WTF_MAKE_TZONE_ALLOCATED_IMPL(WebGL2RenderingContext);

// WebGLRenderingContextBase.swift keeps copies of these values, since Swift does not import GraphicsContextGL's constants.
static_assert(GraphicsContextGL::WAIT_FAILED_WEBGL == 0x911D);
static_assert(GraphicsContextGL::MAX_CLIENT_WAIT_TIMEOUT_WEBGL == 0x9247);

std::unique_ptr<WebGL2RenderingContext> WebGL2RenderingContext::create(CanvasBase& canvas, WebGLContextAttributes&& attributes)
{
    return std::unique_ptr<WebGL2RenderingContext>(new WebGL2RenderingContext(canvas, Type::WebGL2, WTF::move(attributes)));
}

WebGL2RenderingContext::~WebGL2RenderingContext()
{
    // The object -> context WeakPtr might be used with upcasting. This is not
    // safe, so mark the context lost.
    m_contextObjectWeakPtrFactory.revokeAll();
}

void WebGL2RenderingContext::initializeContextState()
{
    WebGLRenderingContextBase::initializeContextState();

    RefPtr context = m_context;
    m_maxTransformFeedbackSeparateAttribs = context->maxTransformFeedbackSeparateAttribs();

    m_defaultTransformFeedback = WebGLTransformFeedback::create(*this);
    m_boundTransformFeedback = m_defaultTransformFeedback;
    if (m_defaultTransformFeedback)
        context->bindTransformFeedback(GraphicsContextGL::TRANSFORM_FEEDBACK, m_defaultTransformFeedback->object());

    m_boundIndexedUniformBuffers.resize(context->maxUniformBufferBindings());
    m_uniformBufferOffsetAlignment = context->uniformBufferOffsetAlignment();

    m_max3DTextureSize = context->max3DTextureSize();
    m_max3DTextureLevel = WebGLTexture::computeLevelCount(m_max3DTextureSize, m_max3DTextureSize);
    m_maxArrayTextureLayers = context->maxArrayTextureLayers();

    m_boundSamplers.resize(m_textureUnits.size());
}

void WebGL2RenderingContext::initializeDefaultObjects()
{
    WebGLRenderingContextBase::initializeDefaultObjects();
    m_defaultVertexArrayObject = WebGLVertexArrayObject::create(*this, WebGLVertexArrayObject::Type::Default);
    m_boundVertexArrayObject = m_defaultVertexArrayObject;
    if (m_defaultVertexArrayObject)
        protect(graphicsContextGL())->bindVertexArray(m_defaultVertexArrayObject->object());
}

void WebGL2RenderingContext::detachAndRemoveAllObjects()
{
    WebGLRenderingContextBase::detachAndRemoveAllObjects();
    m_readFramebufferBinding = nullptr;
    m_boundTransformFeedback = nullptr;
    m_defaultTransformFeedback = nullptr;
    m_boundCopyReadBuffer = nullptr;
    m_boundCopyWriteBuffer = nullptr;
    m_boundPixelPackBuffer = nullptr;
    m_boundPixelUnpackBuffer = nullptr;
    m_boundTransformFeedbackBuffer = nullptr;
    m_boundUniformBuffer = nullptr;
    m_boundIndexedUniformBuffers.clear();
    for (auto& activeQuery : m_activeQueries)
        activeQuery = nullptr;
    m_boundSamplers.clear();
}

bool WebGL2RenderingContext::validateAndCacheBufferBinding(const AbstractLocker& locker, ASCIILiteral functionName, GCGLenum target, RefPtr<WebGLBuffer> buffer)
{
    return validateAndCacheBufferBindingBody(WebGLObjectGraphLockHeld { locker, objectGraphLock() }, functionName, target, WTF::move(buffer));
}

RefPtr<ArrayBufferView> WebGL2RenderingContext::arrayBufferViewSliceFactory(ASCIILiteral functionName, const ArrayBufferView& data, size_t startByte, size_t numElements)
{
    RefPtr<ArrayBufferView> slice;

    switch (data.getType()) {
#define FACTORY_CASE(type) \
    case JSC::Type##type: \
        slice = JSC::type##Array::tryCreate(data.possiblySharedBuffer(), startByte, numElements); \
        break;

    FOR_EACH_TYPED_ARRAY_TYPE_EXCLUDING_DATA_VIEW(FACTORY_CASE);
#undef FACTORY_CASE
    case JSC::TypeDataView:
        slice = Uint8Array::tryCreate(data.possiblySharedBuffer(), startByte, numElements);
        break;
    default:
        ASSERT_NOT_REACHED();
        return nullptr;
    }

    if (!slice)
        synthesizeGLError(GraphicsContextGL::OUT_OF_MEMORY, functionName, "Could not create intermediate ArrayBufferView"_s);

    return slice;
}

RefPtr<ArrayBufferView> WebGL2RenderingContext::sliceArrayBufferView(ASCIILiteral functionName, const ArrayBufferView& data, uint64_t srcOffset, GCGLuint length)
{
    if (data.getType() == JSC::NotTypedArray) {
        synthesizeGLError(GraphicsContextGL::INVALID_OPERATION, functionName, "Invalid type of Array Buffer View"_s);
        return nullptr;
    }

    auto elementSize = JSC::elementSize(data.getType());
    // An offset a size_t cannot hold is past the end of any view. Narrowing it here also keeps the
    // arithmetic below in one width: Checked's result type for mixed widths differs between platforms.
    if (!isInBounds<size_t>(srcOffset)) {
        synthesizeGLError(GraphicsContextGL::INVALID_VALUE, functionName, "srcOffset or length is out of bounds"_s);
        return nullptr;
    }
    size_t offsetInElements = srcOffset;

    CheckedSize checkedByteSrcOffset = CheckedSize { offsetInElements } * elementSize;
    // A zero length means the remainder of the buffer.
    CheckedSize checkedLength = length ? CheckedSize { length } : CheckedSize { data.byteLength() / elementSize } - offsetInElements;
    CheckedSize checkedByteLength = checkedLength * elementSize;

    if (checkedLength.hasOverflowed() || checkedByteSrcOffset.hasOverflowed()
        || checkedByteLength.hasOverflowed()
        || checkedByteSrcOffset > data.byteLength()
        || checkedByteLength > data.byteLength() - checkedByteSrcOffset.value()) {
        synthesizeGLError(GraphicsContextGL::INVALID_VALUE, functionName, "srcOffset or length is out of bounds"_s);
        return nullptr;
    }

    return arrayBufferViewSliceFactory(functionName, data, data.byteOffset() + checkedByteSrcOffset.value(), checkedLength);
}

void WebGL2RenderingContext::bufferData(GCGLenum target, const ArrayBufferView& data, GCGLenum usage, uint64_t srcOffset, GCGLuint length)
{
    if (RefPtr slice = sliceArrayBufferView("bufferData"_s, data, srcOffset, length))
        bufferDataBody(target, WebGLLentBytes { slice->span() }, usage);
}

void WebGL2RenderingContext::bufferSubData(GCGLenum target, long long offset, const ArrayBufferView& data, uint64_t srcOffset, GCGLuint length)
{
    if (RefPtr slice = sliceArrayBufferView("bufferSubData"_s, data, srcOffset, length))
        bufferSubDataBody(target, offset, WebGLLentBytes { slice->span() });
}

void WebGL2RenderingContext::getBufferSubData(GCGLenum target, long long srcByteOffset, RefPtr<ArrayBufferView> dstData, uint64_t dstOffset, GCGLuint length)
{
    if (isContextLost())
        return;
    RefPtr<WebGLBuffer> buffer = validateBufferDataParameters("getBufferSubData"_s, target, GraphicsContextGL::STATIC_DRAW);
    if (!buffer)
        return;

    // FIXME: Implement "If target is TRANSFORM_FEEDBACK_BUFFER, and any transform feedback object is currently active, an INVALID_OPERATION error is generated."

    if (!dstData) {
        synthesizeGLError(GraphicsContextGL::INVALID_OPERATION, "getBufferSubData"_s, "Null dstData"_s);
        return;
    }

    if (dstData->getType() == JSC::NotTypedArray) {
        synthesizeGLError(GraphicsContextGL::INVALID_OPERATION, "getBufferSubData"_s, "Invalid type of Array Buffer View"_s);
        return;
    }

    auto elementSize = JSC::elementSize(dstData->getType());
    size_t dstDataLength = dstData->byteLength() / elementSize;

    if (dstOffset > dstDataLength) {
        synthesizeGLError(GraphicsContextGL::INVALID_VALUE, "getBufferSubData"_s, "dstOffset is larger than the length of the destination buffer."_s);
        return;
    }
    size_t dstElementOffset = dstOffset;

    // A zero length means the remainder of the destination.
    size_t copyLength = length ? length : dstDataLength - dstElementOffset;

    CheckedSize checkedDestinationEnd = CheckedSize { dstElementOffset } + copyLength;
    if (checkedDestinationEnd.hasOverflowed()) {
        synthesizeGLError(GraphicsContextGL::INVALID_VALUE, "getBufferSubData"_s, "dstOffset + copyLength is too high"_s);
        return;
    }

    if (checkedDestinationEnd.value() > dstDataLength) {
        synthesizeGLError(GraphicsContextGL::INVALID_VALUE, "getBufferSubData"_s, "end of written destination is past the end of the buffer"_s);
        return;
    }

    if (srcByteOffset < 0) {
        synthesizeGLError(GraphicsContextGL::INVALID_VALUE, "getBufferSubData"_s, "srcByteOffset is less than 0"_s);
        return;
    }

    if (!copyLength)
        return;

    // FIXME: Coalesce multiple getBufferSubData() calls to use a single map() call
    protect(graphicsContextGL())->getBufferSubData(target, srcByteOffset, dstData->mutableSpan().subspan(dstElementOffset * elementSize, copyLength * elementSize));
}

void WebGL2RenderingContext::bindFramebuffer(GCGLenum target, RefPtr<WebGLFramebuffer> buffer)
{
    Locker locker { objectGraphLock() };

    bindFramebufferBody(WebGLObjectGraphLockHeld { locker, objectGraphLock() }, target, buffer.get());
}

void WebGL2RenderingContext::deleteFramebuffer(RefPtr<WebGLFramebuffer> framebuffer)
{
    Locker locker { objectGraphLock() };

    deleteFramebufferBody(WebGLObjectGraphLockHeld { locker, objectGraphLock() }, framebuffer.get());
}

WebGLAny WebGL2RenderingContext::getInternalformatParameter(GCGLenum target, GCGLenum internalformat, GCGLenum pname)
{
    if (isContextLost())
        return nullptr;

    if (pname != GraphicsContextGL::SAMPLES) {
        synthesizeGLError(GraphicsContextGL::INVALID_ENUM, "getInternalformatParameter"_s, "invalid parameter name"_s);
        return nullptr;
    }

    if (!validateForbiddenInternalFormats("getInternalformatParameter"_s, internalformat))
        return nullptr;

    updateErrors();
    RefPtr context = m_context;
    GCGLint numValues = context->getInternalformati(target, internalformat, GraphicsContextGL::NUM_SAMPLE_COUNTS);
    if (updateErrors() || numValues < 0)
        return nullptr;

    // Integer formats do not support multisampling, so numValues == 0 may occur.

    Vector<GCGLint> params(numValues);
    if (numValues > 0) {
        context->getInternalformativ(target, internalformat, pname, params);
        if (updateErrors())
            return nullptr;
    }

    return toWebGLAny(Int32Array::tryCreate(params.span()));
}

void WebGL2RenderingContext::readBuffer(GCGLenum src)
{
    if (isContextLost())
        return;

    if (m_readFramebufferBinding) {
        if (src == GraphicsContextGL::BACK) {
            synthesizeGLError(GraphicsContextGL::INVALID_OPERATION, "readBuffer"_s, "BACK is valid for default framebuffer only"_s);
            return;
        }
        protect(m_readFramebufferBinding)->readBuffer(src);
        return;
    }
    if (src != GraphicsContextGL::BACK && src != GraphicsContextGL::NONE) {
        synthesizeGLError(GraphicsContextGL::INVALID_OPERATION, "readBuffer"_s, "default framebuffer only supports NONE or BACK"_s);
        return;
    }
    m_defaultFramebuffer->readBuffer(src);
}

void WebGL2RenderingContext::texImage2D(GCGLenum target, GCGLint level, GCGLenum internalformat, GCGLsizei width, GCGLsizei height, GCGLint border, GCGLenum format, GCGLenum type, RefPtr<ArrayBufferView> data)
{
    if (!isClientDataUploadAllowed("texImage2D"_s))
        return;
    WebGLRenderingContextBase::texImage2D(target, level, internalformat, width, height, border, format, type, WTF::move(data));
}

ExceptionOr<void> WebGL2RenderingContext::texImage2D(GCGLenum target, GCGLint level, GCGLenum internalformat, GCGLenum format, GCGLenum type, std::optional<TexImageSource> data)
{
    if (!isClientDataUploadAllowed("texImage2D"_s))
        return { };
    return WebGLRenderingContextBase::texImage2D(target, level, internalformat, format, type, data);
}

ExceptionOr<void> WebGL2RenderingContext::texImage2D(GCGLenum target, GCGLint level, GCGLint internalformat, GCGLsizei width, GCGLsizei height, GCGLint border, GCGLenum format, GCGLenum type, TexImageSource source)
{
    if (!isClientDataUploadAllowed("texImage2D"_s))
        return { };
    return WebGLRenderingContextBase::texImageSourceHelper(TexImageFunctionID::TexImage2D, target, level, internalformat, border, format, type, 0, 0, 0, getTextureSourceSubRectangle(width, height), 1, 0, WTF::move(source));
}

void WebGL2RenderingContext::texImage2D(GCGLenum target, GCGLint level, GCGLint internalformat, GCGLsizei width, GCGLsizei height, GCGLint border, GCGLenum format, GCGLenum type, RefPtr<ArrayBufferView> srcData, uint64_t srcOffset)
{
    if (!isClientDataUploadAllowed("texImage2D"_s))
        return;
    texImageArrayBufferViewHelper(TexImageFunctionID::TexImage2D, target, level, internalformat, width, height, 1, border, format, type, 0, 0, 0, WTF::move(srcData), NullNotReachable, srcOffset);
}

ExceptionOr<void> WebGL2RenderingContext::texImage3D(GCGLenum target, GCGLint level, GCGLint internalformat, GCGLsizei width, GCGLsizei height, GCGLsizei depth, GCGLint border, GCGLenum format, GCGLenum type, TexImageSource source)
{
    if (!isClientDataUploadAllowed("texImage3D"_s))
        return { };
    return WebGLRenderingContextBase::texImageSourceHelper(TexImageFunctionID::TexImage3D, target, level, internalformat, border, format, type, 0, 0, 0, getTextureSourceSubRectangle(width, height), depth, m_unpackParameters.imageHeight, WTF::move(source));
}

void WebGL2RenderingContext::texImage3D(GCGLenum target, GCGLint level, GCGLint internalformat, GCGLsizei width, GCGLsizei height, GCGLsizei depth, GCGLint border, GCGLenum format, GCGLenum type, RefPtr<ArrayBufferView> srcData)
{
    if (!isClientData3DUploadAllowed("texImage3D"_s, !!srcData))
        return;
    texImageArrayBufferViewHelper(TexImageFunctionID::TexImage3D, target, level, internalformat, width, height, depth, border, format, type, 0, 0, 0, WTF::move(srcData), NullAllowed, 0);
}

void WebGL2RenderingContext::texImage3D(GCGLenum target, GCGLint level, GCGLint internalformat, GCGLsizei width, GCGLsizei height, GCGLsizei depth, GCGLint border, GCGLenum format, GCGLenum type, RefPtr<ArrayBufferView> srcData, uint64_t srcOffset)
{
    if (!isClientData3DUploadAllowed("texImage3D"_s, true))
        return;
    texImageArrayBufferViewHelper(TexImageFunctionID::TexImage3D, target, level, internalformat, width, height, depth, border, format, type, 0, 0, 0, WTF::move(srcData), NullNotReachable, srcOffset);
}

ExceptionOr<void> WebGL2RenderingContext::texElementSubImage2D(GCGLenum target, GCGLint level, GCGLint xoffset, GCGLint yoffset, std::optional<CanvasElementImageSource> source, std::optional<WebGLCopyElementImageConfig> config)
{
    if (!isClientDataUploadAllowed("texElementSubImage2D"_s))
        return { };
    return WebGLRenderingContextBase::texElementSubImage2D(target, level, xoffset, yoffset, WTF::move(source), WTF::move(config));
}

void WebGL2RenderingContext::texSubImage2D(GCGLenum target, GCGLint level, GCGLint xoffset, GCGLint yoffset, GCGLsizei width, GCGLsizei height, GCGLenum format, GCGLenum type, RefPtr<ArrayBufferView> srcData)
{
    if (!isClientDataUploadAllowed("texSubImage2D"_s))
        return;
    WebGLRenderingContextBase::texSubImage2D(target, level, xoffset, yoffset, width, height, format, type, WTF::move(srcData));
}

ExceptionOr<void> WebGL2RenderingContext::texSubImage2D(GCGLenum target, GCGLint level, GCGLint xoffset, GCGLint yoffset, GCGLenum format, GCGLenum type, std::optional<TexImageSource> data)
{
    if (!isClientDataUploadAllowed("texSubImage2D"_s))
        return { };
    return WebGLRenderingContextBase::texSubImage2D(target, level, xoffset, yoffset, format, type, WTF::move(data));
}

ExceptionOr<void> WebGL2RenderingContext::texSubImage2D(GCGLenum target, GCGLint level, GCGLint xoffset, GCGLint yoffset, GCGLsizei width, GCGLsizei height, GCGLenum format, GCGLenum type, TexImageSource source)
{
    if (!isClientDataUploadAllowed("texSubImage2D"_s))
        return { };
    return WebGLRenderingContextBase::texImageSourceHelper(TexImageFunctionID::TexSubImage2D, target, level, 0, 0, format, type, xoffset, yoffset, 0, getTextureSourceSubRectangle(width, height), 1, 0, WTF::move(source));
}

void WebGL2RenderingContext::texSubImage2D(GCGLenum target, GCGLint level, GCGLint xoffset, GCGLint yoffset, GCGLsizei width, GCGLsizei height, GCGLenum format, GCGLenum type, RefPtr<ArrayBufferView> srcData, uint64_t srcOffset)
{
    if (!isClientDataUploadAllowed("texSubImage2D"_s))
        return;
    texImageArrayBufferViewHelper(TexImageFunctionID::TexSubImage2D, target, level, 0, width, height, 1, 0, format, type, xoffset, yoffset, 0, WTF::move(srcData), NullNotReachable, srcOffset);
}

void WebGL2RenderingContext::texSubImage3D(GCGLenum target, GCGLint level, GCGLint xoffset, GCGLint yoffset, GCGLint zoffset, GCGLsizei width, GCGLsizei height, GCGLsizei depth, GCGLenum format, GCGLenum type, RefPtr<ArrayBufferView> srcData, uint64_t srcOffset)
{
    if (!isClientData3DUploadAllowed("texSubImage3D"_s, true))
        return;
    texImageArrayBufferViewHelper(TexImageFunctionID::TexSubImage3D, target, level, 0, width, height, depth, 0, format, type, xoffset, yoffset, zoffset, WTF::move(srcData), NullNotReachable, srcOffset);
}

ExceptionOr<void> WebGL2RenderingContext::texSubImage3D(GCGLenum target, GCGLint level, GCGLint xoffset, GCGLint yoffset, GCGLint zoffset, GCGLsizei width, GCGLsizei height, GCGLsizei depth, GCGLenum format, GCGLenum type, TexImageSource source)
{
    if (!isClientDataUploadAllowed("texSubImage3D"_s))
        return { };
    return WebGLRenderingContextBase::texImageSourceHelper(TexImageFunctionID::TexSubImage3D, target, level, 0, 0, format, type, xoffset, yoffset, zoffset, getTextureSourceSubRectangle(width, height), depth, m_unpackParameters.imageHeight, WTF::move(source));
}

void WebGL2RenderingContext::compressedTexImage2D(GCGLenum target, GCGLint level, GCGLenum internalformat, GCGLsizei width, GCGLsizei height, GCGLint border, ArrayBufferView& srcData)
{
    if (isContextLost())
        return;
    if (m_boundPixelUnpackBuffer) {
        synthesizeGLError(
            GraphicsContextGL::INVALID_OPERATION, "compressedTexImage2D"_s,
            "a buffer is bound to PIXEL_UNPACK_BUFFER"_s);
        return;
    }
    WebGLRenderingContextBase::compressedTexImage2D(target, level, internalformat, width, height, border, srcData);
}

void WebGL2RenderingContext::compressedTexImage2D(GCGLenum target, GCGLint level, GCGLenum internalformat, GCGLsizei width, GCGLsizei height, GCGLint border, ArrayBufferView& srcData, uint64_t srcOffset, GCGLuint srcLengthOverride)
{
    if (isContextLost())
        return;
    if (m_boundPixelUnpackBuffer) {
        synthesizeGLError(
            GraphicsContextGL::INVALID_OPERATION, "compressedTexImage2D"_s,
            "a buffer is bound to PIXEL_UNPACK_BUFFER"_s);
        return;
    }
    if (!validateTexture2DBinding("compressedTexImage2D"_s, target))
        return;
    if (!validateCompressedTexFormat("compressedTexImage2D"_s, internalformat))
        return;
    auto slice = sliceArrayBufferView("compressedTexImage2D"_s, srcData, srcOffset, srcLengthOverride);
    if (!slice)
        return;
    protect(graphicsContextGL())->compressedTexImage2D(target, level, internalformat, width, height, border, slice->span());
}

void WebGL2RenderingContext::compressedTexImage3D(GCGLenum target, GCGLint level, GCGLenum internalformat, GCGLsizei width, GCGLsizei height, GCGLsizei depth, GCGLint border, ArrayBufferView& srcData, uint64_t srcOffset, GCGLuint srcLengthOverride)
{
    if (isContextLost())
        return;
    if (m_boundPixelUnpackBuffer) {
        synthesizeGLError(
            GraphicsContextGL::INVALID_OPERATION, "compressedTexImage3D"_s,
            "a buffer is bound to PIXEL_UNPACK_BUFFER"_s);
        return;
    }
    if (!validateTexture3DBinding("compressedTexImage3D"_s, target))
        return;
    if (!validateCompressedTexFormat("compressedTexImage3D"_s, internalformat))
        return;
    auto slice = sliceArrayBufferView("compressedTexImage3D"_s, srcData, srcOffset, srcLengthOverride);
    if (!slice)
        return;
    protect(graphicsContextGL())->compressedTexImage3D(target, level, internalformat, width, height, depth, border, slice->span());
}

void WebGL2RenderingContext::compressedTexSubImage2D(GCGLenum target, GCGLint level, GCGLint xoffset, GCGLint yoffset, GCGLsizei width, GCGLsizei height, GCGLenum format, ArrayBufferView& srcData)
{
    if (isContextLost())
        return;
    if (m_boundPixelUnpackBuffer) {
        synthesizeGLError(
            GraphicsContextGL::INVALID_OPERATION, "compressedTexSubImage2D"_s,
            "a buffer is bound to PIXEL_UNPACK_BUFFER"_s);
        return;
    }
    WebGLRenderingContextBase::compressedTexSubImage2D(target, level, xoffset, yoffset, width, height, format, srcData);
}

void WebGL2RenderingContext::compressedTexSubImage2D(GCGLenum target, GCGLint level, GCGLint xoffset, GCGLint yoffset, GCGLsizei width, GCGLsizei height, GCGLenum format, ArrayBufferView& srcData, uint64_t srcOffset, GCGLuint srcLengthOverride)
{
    if (isContextLost())
        return;
    if (m_boundPixelUnpackBuffer) {
        synthesizeGLError(
            GraphicsContextGL::INVALID_OPERATION, "compressedTexSubImage2D"_s,
            "a buffer is bound to PIXEL_UNPACK_BUFFER"_s);
        return;
    }
    if (!validateTexture2DBinding("compressedTexSubImage2D"_s, target))
        return;
    if (!validateCompressedTexFormat("compressedTexSubImage2D"_s, format))
        return;
    auto slice = sliceArrayBufferView("compressedTexSubImage2D"_s, srcData, srcOffset, srcLengthOverride);
    if (!slice)
        return;
    protect(graphicsContextGL())->compressedTexSubImage2D(target, level, xoffset, yoffset, width, height, format, slice->span());
}

void WebGL2RenderingContext::compressedTexSubImage3D(GCGLenum target, GCGLint level, GCGLint xoffset, GCGLint yoffset, GCGLint zoffset, GCGLsizei width, GCGLsizei height, GCGLsizei depth, GCGLenum format, ArrayBufferView& srcData, uint64_t srcOffset, GCGLuint srcLengthOverride)
{
    if (isContextLost())
        return;
    if (m_boundPixelUnpackBuffer) {
        synthesizeGLError(
            GraphicsContextGL::INVALID_OPERATION, "compressedTexSubImage3D"_s,
            "a buffer is bound to PIXEL_UNPACK_BUFFER"_s);
        return;
    }
    if (!validateTexture3DBinding("compressedTexSubImage3D"_s, target))
        return;
    if (!validateCompressedTexFormat("compressedTexSubImage3D"_s, format))
        return;
    auto slice = sliceArrayBufferView("compressedTexSubImage3D"_s, srcData, srcOffset, srcLengthOverride);
    if (!slice)
        return;
    protect(graphicsContextGL())->compressedTexSubImage3D(target, level, xoffset, yoffset, zoffset, width, height, depth, format, slice->span());
}

void WebGL2RenderingContext::uniform1uiv(RefPtr<WebGLUniformLocation> location, Uint32List value, uint64_t srcOffset, GCGLuint srcLength)
{
    if (isContextLost())
        return;
    auto data = validateUniformParameters("uniform1uiv"_s, location, value, 1, srcOffset, srcLength);
    if (!data)
        return;
    protect(graphicsContextGL())->uniform1uiv(location->location(), data.value());
}

void WebGL2RenderingContext::uniform2uiv(RefPtr<WebGLUniformLocation> location, Uint32List value, uint64_t srcOffset, GCGLuint srcLength)
{
    if (isContextLost())
        return;
    auto data = validateUniformParameters("uniform2uiv"_s, location, value, 2, srcOffset, srcLength);
    if (!data)
        return;
    protect(graphicsContextGL())->uniform2uiv(location->location(), data.value());
}

void WebGL2RenderingContext::uniform3uiv(RefPtr<WebGLUniformLocation> location, Uint32List value, uint64_t srcOffset, GCGLuint srcLength)
{
    if (isContextLost())
        return;
    auto data = validateUniformParameters("uniform3uiv"_s, location, value, 3, srcOffset, srcLength);
    if (!data)
        return;
    protect(graphicsContextGL())->uniform3uiv(location->location(), data.value());
}

void WebGL2RenderingContext::uniform4uiv(RefPtr<WebGLUniformLocation> location, Uint32List value, uint64_t srcOffset, GCGLuint srcLength)
{
    if (isContextLost())
        return;
    auto data = validateUniformParameters("uniform4uiv"_s, location, value, 4, srcOffset, srcLength);
    if (!data)
        return;
    protect(graphicsContextGL())->uniform4uiv(location->location(), data.value());
}

void WebGL2RenderingContext::uniformMatrix2x3fv(RefPtr<WebGLUniformLocation> location, GCGLboolean transpose, Float32List v, uint64_t srcOffset, GCGLuint srcLength)
{
    if (isContextLost())
        return;
    auto data = validateUniformMatrixParameters("uniformMatrix2x3fv"_s, location, transpose, v, 6, srcOffset, srcLength);
    if (!data)
        return;
    protect(graphicsContextGL())->uniformMatrix2x3fv(location->location(), transpose, data.value());
}

void WebGL2RenderingContext::uniformMatrix3x2fv(RefPtr<WebGLUniformLocation> location, GCGLboolean transpose, Float32List v, uint64_t srcOffset, GCGLuint srcLength)
{
    if (isContextLost())
        return;
    auto data = validateUniformMatrixParameters("uniformMatrix3x2fv"_s, location, transpose, v, 6, srcOffset, srcLength);
    if (!data)
        return;
    protect(graphicsContextGL())->uniformMatrix3x2fv(location->location(), transpose, data.value());
}

void WebGL2RenderingContext::uniformMatrix2x4fv(RefPtr<WebGLUniformLocation> location, GCGLboolean transpose, Float32List v, uint64_t srcOffset, GCGLuint srcLength)
{
    if (isContextLost())
        return;
    auto data = validateUniformMatrixParameters("uniformMatrix2x4fv"_s, location, transpose, v, 8, srcOffset, srcLength);
    if (!data)
        return;
    protect(graphicsContextGL())->uniformMatrix2x4fv(location->location(), transpose, data.value());
}

void WebGL2RenderingContext::uniformMatrix4x2fv(RefPtr<WebGLUniformLocation> location, GCGLboolean transpose, Float32List v, uint64_t srcOffset, GCGLuint srcLength)
{
    if (isContextLost())
        return;
    auto data = validateUniformMatrixParameters("uniformMatrix4x2fv"_s, location, transpose, v, 8, srcOffset, srcLength);
    if (!data)
        return;
    protect(graphicsContextGL())->uniformMatrix4x2fv(location->location(), transpose, data.value());
}

void WebGL2RenderingContext::uniformMatrix3x4fv(RefPtr<WebGLUniformLocation> location, GCGLboolean transpose, Float32List v, uint64_t srcOffset, GCGLuint srcLength)
{
    if (isContextLost())
        return;
    auto data = validateUniformMatrixParameters("uniformMatrix3x4fv"_s, location, transpose, v, 12, srcOffset, srcLength);
    if (!data)
        return;
    protect(graphicsContextGL())->uniformMatrix3x4fv(location->location(), transpose, data.value());
}

void WebGL2RenderingContext::uniformMatrix4x3fv(RefPtr<WebGLUniformLocation> location, GCGLboolean transpose, Float32List v, uint64_t srcOffset, GCGLuint srcLength)
{
    if (isContextLost())
        return;
    auto data = validateUniformMatrixParameters("uniformMatrix4x3fv"_s, location, transpose, v, 12, srcOffset, srcLength);
    if (!data)
        return;
    protect(graphicsContextGL())->uniformMatrix4x3fv(location->location(), transpose, data.value());
}

void WebGL2RenderingContext::vertexAttribI4iv(GCGLuint index, Int32List list)
{
    if (isContextLost())
        return;
    auto data = list.span();
    if (!data.data()) {
        synthesizeGLError(GraphicsContextGL::INVALID_VALUE, "vertexAttribI4iv"_s, "no array"_s);
        return;
    }
    vertexAttribI4ivBody(index, { data });
}

void WebGL2RenderingContext::vertexAttribI4uiv(GCGLuint index, Uint32List list)
{
    if (isContextLost())
        return;
    auto data = list.span();
    if (!data.data()) {
        synthesizeGLError(GraphicsContextGL::INVALID_VALUE, "vertexAttribI4uiv"_s, "no array"_s);
        return;
    }
    vertexAttribI4uivBody(index, { data });
}

void WebGL2RenderingContext::vertexAttribIPointer(GCGLuint index, GCGLint size, GCGLenum type, GCGLsizei stride, GCGLint64 offset)
{
    Locker locker { objectGraphLock() };

    vertexAttribIPointerBody(WebGLObjectGraphLockHeld { locker, objectGraphLock() }, index, size, type, stride, offset);
}

void WebGL2RenderingContext::drawRangeElements(GCGLenum mode, GCGLuint start, GCGLuint end, GCGLsizei count, GCGLenum type, GCGLint64 offset)
{
    if (isContextLost())
        return;
    if (!validateVertexArrayObject("drawRangeElements"_s))
        return;

    if (m_currentProgram && InspectorInstrumentation::isWebGLProgramDisabled(*this, *protect(m_currentProgram)))
        return;

    willUpdateDrawingBufferContents();
    if (!m_framebufferBinding) {
        if (!ensureDefaultFramebufferSize())
            return;
        clearIfComposited(CallerTypeDrawOrClear);
    }

    {
        ScopedInspectorShaderProgramHighlight scopedHighlight { *this };

        protect(graphicsContextGL())->drawRangeElements(mode, start, end, count, type, offset);
    }
}

void WebGL2RenderingContext::drawBuffers(Vector<GCGLenum> buffers)
{
    if (isContextLost())
        return;
    GCGLsizei n = buffers.size();
    auto bufs = buffers.span();
    for (GCGLsizei i = 0; i < n; ++i) {
        switch (bufs[i]) {
        case GraphicsContextGL::NONE:
        case GraphicsContextGL::BACK:
        case GraphicsContextGL::COLOR_ATTACHMENT0:
            continue;
        default:
            if (bufs[i] > GraphicsContextGL::COLOR_ATTACHMENT0
                && bufs[i] < GraphicsContextGL::COLOR_ATTACHMENT0 + maxColorAttachments()) {
                continue;
            }
            synthesizeGLError(GraphicsContextGL::INVALID_ENUM, "drawBuffers"_s, "invalid buffer"_s);
            return;
        }
    }
    if (!m_framebufferBinding) {
        if (n != 1) {
            synthesizeGLError(GraphicsContextGL::INVALID_OPERATION, "drawBuffers"_s, "more than one buffer"_s);
            return;
        }
        if (bufs[0] != GraphicsContextGL::BACK && bufs[0] != GraphicsContextGL::NONE) {
            synthesizeGLError(GraphicsContextGL::INVALID_OPERATION, "drawBuffers"_s, "BACK or NONE"_s);
            return;
        }
        m_defaultFramebuffer->drawBuffers(bufs[0]);
    } else {
        if (n > maxDrawBuffers()) {
            synthesizeGLError(GraphicsContextGL::INVALID_VALUE, "drawBuffers"_s, "more than max draw buffers"_s);
            return;
        }
        for (GCGLsizei i = 0; i < n; ++i) {
            if (bufs[i] != GraphicsContextGL::NONE && bufs[i] != static_cast<GCGLenum>(GraphicsContextGL::COLOR_ATTACHMENT0 + i)) {
                synthesizeGLError(GraphicsContextGL::INVALID_OPERATION, "drawBuffers"_s, "COLOR_ATTACHMENTi or NONE"_s);
                return;
            }
        }
        protect(m_framebufferBinding)->drawBuffers(WTF::move(buffers));
    }
}

void WebGL2RenderingContext::clearBufferiv(GCGLenum buffer, GCGLint drawbuffer, Int32List values, uint64_t srcOffset)
{
    if (isContextLost())
        return;
    auto data = validateClearBuffer("clearBufferiv"_s, buffer, values, srcOffset);
    if (!data)
        return;
    clearBufferivBody(buffer, drawbuffer, { *data });
}

void WebGL2RenderingContext::clearBufferuiv(GCGLenum buffer, GCGLint drawbuffer, Uint32List values, uint64_t srcOffset)
{
    if (isContextLost())
        return;
    auto data = validateClearBuffer("clearBufferuiv"_s, buffer, values, srcOffset);
    if (!data)
        return;
    clearBufferuivBody(buffer, drawbuffer, { *data });
}

void WebGL2RenderingContext::clearBufferfv(GCGLenum buffer, GCGLint drawbuffer, Float32List values, uint64_t srcOffset)
{
    if (isContextLost())
        return;
    auto data = validateClearBuffer("clearBufferfv"_s, buffer, values, srcOffset);
    if (!data)
        return;
    clearBufferfvBody(buffer, drawbuffer, { *data });
}

void WebGL2RenderingContext::deleteQuery(RefPtr<WebGLQuery> query)
{
    Locker locker { objectGraphLock() };

    deleteQueryBody(WebGLObjectGraphLockHeld { locker, objectGraphLock() }, query.get());
}

std::optional<WebGL2RenderingContext::ActiveQueryKey> WebGL2RenderingContext::validateQueryTarget(ASCIILiteral functionName, GCGLenum target)
{
    switch (target) {
    case GraphicsContextGL::ANY_SAMPLES_PASSED:
    case GraphicsContextGL::ANY_SAMPLES_PASSED_CONSERVATIVE:
        return ActiveQueryKey::SamplesPassed;
    case GraphicsContextGL::TRANSFORM_FEEDBACK_PRIMITIVES_WRITTEN:
        return ActiveQueryKey::PrimitivesWritten;
    case GraphicsContextGL::TIME_ELAPSED_EXT:
        if (m_extDisjointTimerQueryWebGL2)
            return ActiveQueryKey::TimeElapsed;
        synthesizeGLError(GraphicsContextGL::INVALID_ENUM, functionName, "invalid target, EXT_disjoint_timer_query_webgl2 not enabled"_s);
        return std::nullopt;
    }
    synthesizeGLError(GraphicsContextGL::INVALID_ENUM, functionName, "invalid target"_s);
    return std::nullopt;
}

void WebGL2RenderingContext::beginQuery(GCGLenum target, WebGLQuery& query)
{
    Locker locker { objectGraphLock() };

    beginQueryBody(WebGLObjectGraphLockHeld { locker, objectGraphLock() }, target, query);
}

void WebGL2RenderingContext::endQuery(ScriptExecutionContext& scriptExecutionContext, GCGLenum target)
{
    Locker locker { objectGraphLock() };

    RefPtr query = endQueryBody(WebGLObjectGraphLockHeld { locker, objectGraphLock() }, target);
    if (!query)
        return;

    // A query's result must not be made available until control has returned to the user agent's main loop.
    protect(scriptExecutionContext.eventLoop())->queueMicrotask(scriptExecutionContext.vm(), [query = query.releaseNonNull()] {
        query->makeResultAvailable();
    });
}

void WebGL2RenderingContext::deleteSampler(RefPtr<WebGLSampler> sampler)
{
    Locker locker { objectGraphLock() };

    deleteSamplerBody(WebGLObjectGraphLockHeld { locker, objectGraphLock() }, sampler.get());
}

void WebGL2RenderingContext::bindSampler(GCGLuint unit, RefPtr<WebGLSampler> sampler)
{
    Locker locker { objectGraphLock() };

    bindSamplerBody(WebGLObjectGraphLockHeld { locker, objectGraphLock() }, unit, sampler.get());
}

void WebGL2RenderingContext::deleteSync(RefPtr<WebGLSync> sync)
{
    Locker locker { objectGraphLock() };

    deleteSyncBody(WebGLObjectGraphLockHeld { locker, objectGraphLock() }, sync.get());
}

void WebGL2RenderingContext::deleteTransformFeedback(RefPtr<WebGLTransformFeedback> feedbackObject)
{
    Locker locker { objectGraphLock() };

    deleteTransformFeedbackBody(WebGLObjectGraphLockHeld { locker, objectGraphLock() }, feedbackObject.get());
}

void WebGL2RenderingContext::bindTransformFeedback(GCGLenum target, RefPtr<WebGLTransformFeedback> feedbackObject)
{
    Locker locker { objectGraphLock() };

    bindTransformFeedbackBody(WebGLObjectGraphLockHeld { locker, objectGraphLock() }, target, feedbackObject.get());
}

void WebGL2RenderingContext::beginTransformFeedback(GCGLenum primitiveMode)
{
    Locker locker { objectGraphLock() };

    beginTransformFeedbackBody(WebGLObjectGraphLockHeld { locker, objectGraphLock() }, primitiveMode);
}

RefPtr<WebGLActiveInfo> WebGL2RenderingContext::getTransformFeedbackVarying(WebGLProgram& program, GCGLuint index)
{
    if (isContextLost())
        return nullptr;
    if (!validateWebGLObject("getTransformFeedbackVarying"_s, program))
        return nullptr;
    if (!program.linkStatus()) {
        synthesizeGLError(GraphicsContextGL::INVALID_OPERATION, "getTransformFeedbackVarying"_s, "program not linked"_s);
        return nullptr;
    }
    auto info = protect(graphicsContextGL())->getTransformFeedbackVarying(program.object(), index);
    if (!info)
        return nullptr;
    return WebGLActiveInfo::create(String::fromUTF8(info->name.span()), info->type, info->size);
}

bool WebGL2RenderingContext::setIndexedBufferBinding(ASCIILiteral functionName, GCGLenum target, GCGLuint index, RefPtr<WebGLBuffer> buffer)
{
    Locker locker { objectGraphLock() };

    return setIndexedBufferBindingBody(WebGLObjectGraphLockHeld { locker, objectGraphLock() }, functionName, target, index, WTF::move(buffer));
}

Vector<bool> WebGL2RenderingContext::getIndexedBooleanArrayParameter(GCGLenum pname, GCGLuint index)
{
    ASSERT(pname == GraphicsContextGL::COLOR_WRITEMASK);
    std::array<GCGLint, 4> value;
    protect(graphicsContextGL())->getIntegeri_v(pname, index, value);
    return Vector<bool>(4, [&](size_t i) -> bool {
        return value[i];
    });
}

std::optional<Vector<GCGLuint>> WebGL2RenderingContext::getUniformIndices(WebGLProgram& program, Vector<String> names)
{
    if (isContextLost())
        return std::nullopt;
    if (!validateWebGLObject("getUniformIndices"_s, program))
        return std::nullopt;
    auto& uniformIndices = program.uniformIndices();
    return names.map([&](const String& uniformName) -> GCGLuint {
        return uniformIndices.getOptional(uniformName).value_or(GraphicsContextGL::INVALID_INDEX);
    });
}

WebGLAny WebGL2RenderingContext::getActiveUniforms(WebGLProgram& program, Vector<GCGLuint> uniformIndices, GCGLenum pname)
{
    if (isContextLost())
        return nullptr;
    if (!validateWebGLObject("getActiveUniforms"_s, program))
        return nullptr;
    auto activeUniforms = program.activeUniforms();
    if (uniformIndices.size() > activeUniforms.size()) {
        synthesizeGLError(GraphicsContextGL::INVALID_VALUE, "getActiveUniforms"_s, "uniformIndices length must be less than program active uniform count"_s);
        return nullptr;
    }
    for (auto uniformIndex : uniformIndices) {
        if (uniformIndex >= activeUniforms.size()) {
            synthesizeGLError(GraphicsContextGL::INVALID_VALUE, "getActiveUniforms"_s, "index must be less than program active uniform count"_s);
            return nullptr;
        }
    }
    switch (pname) {
    case GraphicsContextGL::UNIFORM_TYPE: {
        return uniformIndices.map([&](GCGLuint index) -> GCGLenum {
            return activeUniforms[index].type;
        });
    }
    case GraphicsContextGL::UNIFORM_SIZE: {
        return uniformIndices.map([&](GCGLuint index) -> GCGLuint {
            return activeUniforms[index].size;
        });
    }
    case GraphicsContextGL::UNIFORM_BLOCK_INDEX:
        return uniformIndices.map([&](GCGLuint index) -> GCGLint {
            return activeUniforms[index].blockIndex;
        });
    case GraphicsContextGL::UNIFORM_OFFSET:
        return uniformIndices.map([&](GCGLuint index) -> GCGLint {
            return activeUniforms[index].offset;
        });
    case GraphicsContextGL::UNIFORM_ARRAY_STRIDE:
        return uniformIndices.map([&](GCGLuint index) -> GCGLint {
            return activeUniforms[index].arrayStride;
        });
    case GraphicsContextGL::UNIFORM_MATRIX_STRIDE:
        return uniformIndices.map([&](GCGLuint index) -> GCGLint {
            return activeUniforms[index].matrixStride;
        });
    case GraphicsContextGL::UNIFORM_IS_ROW_MAJOR:
        return uniformIndices.map([&](GCGLuint index) -> bool {
            return static_cast<bool>(activeUniforms[index].isRowMajor);
        });
    default:
        synthesizeGLError(GraphicsContextGL::INVALID_ENUM, "getActiveUniforms"_s, "invalid parameter name"_s);
        return nullptr;
    }
}

WebGLAny WebGL2RenderingContext::getActiveUniformBlockParameter(WebGLProgram& program, GCGLuint uniformBlockIndex, GCGLenum pname)
{
    if (isContextLost())
        return nullptr;
    if (!validateWebGLObject("getActiveUniformBlockParameter"_s, program))
        return nullptr;
    switch (pname) {
    case GraphicsContextGL::UNIFORM_BLOCK_BINDING:
    case GraphicsContextGL::UNIFORM_BLOCK_DATA_SIZE:
    case GraphicsContextGL::UNIFORM_BLOCK_ACTIVE_UNIFORMS:
        return static_cast<GCGLuint>(protect(graphicsContextGL())->getActiveUniformBlocki(program.object(), uniformBlockIndex, pname));
    case GraphicsContextGL::UNIFORM_BLOCK_ACTIVE_UNIFORM_INDICES: {
        RefPtr context = m_context;
        GCGLint size = context->getActiveUniformBlocki(program.object(), uniformBlockIndex, GraphicsContextGL::UNIFORM_BLOCK_ACTIVE_UNIFORMS);
        Vector<GCGLint> params(FillWith { }, size, 0);
        context->getActiveUniformBlockiv(program.object(), uniformBlockIndex, pname, params);
        return toWebGLAny(Uint32Array::tryCreate(spanReinterpretCast<const GCGLuint>(params.span())));
    }
    case GraphicsContextGL::UNIFORM_BLOCK_REFERENCED_BY_VERTEX_SHADER:
    case GraphicsContextGL::UNIFORM_BLOCK_REFERENCED_BY_FRAGMENT_SHADER:
        return static_cast<bool>(protect(graphicsContextGL())->getActiveUniformBlocki(program.object(), uniformBlockIndex, pname));
    default:
        synthesizeGLError(GraphicsContextGL::INVALID_ENUM, "getActiveUniformBlockParameter"_s, "invalid parameter name"_s);
        return nullptr;
    }
}

void WebGL2RenderingContext::deleteVertexArray(RefPtr<WebGLVertexArrayObject> arrayObject)
{
    Locker locker { objectGraphLock() };

    deleteVertexArrayBody(WebGLObjectGraphLockHeld { locker, objectGraphLock() }, arrayObject.get());
}

void WebGL2RenderingContext::bindVertexArray(RefPtr<WebGLVertexArrayObject> arrayObject)
{
    Locker locker { objectGraphLock() };

    bindVertexArrayBody(WebGLObjectGraphLockHeld { locker, objectGraphLock() }, arrayObject.get());
}

std::optional<WebGLExtensionAny> WebGL2RenderingContext::getExtension(String name)
{
    if (isContextLost())
        return std::nullopt;

    RefPtr executionContext = scriptExecutionContext();
    // When adding extensions that use enableDraftExtensions, add them to the webgl-draft-extensions-flag.js test.
    const bool enableDraftExtensions = executionContext->settingsValues().webGLDraftExtensionsEnabled;

#define ENABLE_IF_REQUESTED(type, variable, nameLiteral, canEnable) \
    if (equalIgnoringASCIICase(name, nameLiteral)) { \
        if (!(canEnable)) \
            return std::nullopt; \
        if (!variable) { \
            variable = adoptRef(new type(*this)); \
            InspectorInstrumentation::didEnableExtension(*this, name); \
        } \
        return *variable; \
    }

    RefPtr context = m_context;
    ENABLE_IF_REQUESTED(EXTClipControl, m_extClipControl, "EXT_clip_control"_s, EXTClipControl::supported(*context));
    ENABLE_IF_REQUESTED(EXTColorBufferFloat, m_extColorBufferFloat, "EXT_color_buffer_float"_s, EXTColorBufferFloat::supported(*context));
    ENABLE_IF_REQUESTED(EXTColorBufferHalfFloat, m_extColorBufferHalfFloat, "EXT_color_buffer_half_float"_s, EXTColorBufferHalfFloat::supported(*context));
    ENABLE_IF_REQUESTED(EXTConservativeDepth, m_extConservativeDepth, "EXT_conservative_depth"_s, EXTConservativeDepth::supported(*context));
    ENABLE_IF_REQUESTED(EXTDepthClamp, m_extDepthClamp, "EXT_depth_clamp"_s, EXTDepthClamp::supported(*context));
    ENABLE_IF_REQUESTED(EXTDisjointTimerQueryWebGL2, m_extDisjointTimerQueryWebGL2, "EXT_disjoint_timer_query_webgl2"_s, EXTDisjointTimerQueryWebGL2::supported(*context) && executionContext->settingsValues().webGLTimerQueriesEnabled);
    ENABLE_IF_REQUESTED(EXTFloatBlend, m_extFloatBlend, "EXT_float_blend"_s, EXTFloatBlend::supported(*context));
    ENABLE_IF_REQUESTED(EXTPolygonOffsetClamp, m_extPolygonOffsetClamp, "EXT_polygon_offset_clamp"_s, EXTPolygonOffsetClamp::supported(*context));
    ENABLE_IF_REQUESTED(EXTRenderSnorm, m_extRenderSnorm, "EXT_render_snorm"_s, EXTRenderSnorm::supported(*context));
    ENABLE_IF_REQUESTED(EXTTextureCompressionBPTC, m_extTextureCompressionBPTC, "EXT_texture_compression_bptc"_s, EXTTextureCompressionBPTC::supported(*context));
    ENABLE_IF_REQUESTED(EXTTextureCompressionRGTC, m_extTextureCompressionRGTC, "EXT_texture_compression_rgtc"_s, EXTTextureCompressionRGTC::supported(*context));
    ENABLE_IF_REQUESTED(EXTTextureFilterAnisotropic, m_extTextureFilterAnisotropic, "EXT_texture_filter_anisotropic"_s, EXTTextureFilterAnisotropic::supported(*context));
    ENABLE_IF_REQUESTED(EXTTextureMirrorClampToEdge, m_extTextureMirrorClampToEdge, "EXT_texture_mirror_clamp_to_edge"_s, EXTTextureMirrorClampToEdge::supported(*context));
    ENABLE_IF_REQUESTED(EXTTextureNorm16, m_extTextureNorm16, "EXT_texture_norm16"_s, EXTTextureNorm16::supported(*context));
    ENABLE_IF_REQUESTED(KHRParallelShaderCompile, m_khrParallelShaderCompile, "KHR_parallel_shader_compile"_s, KHRParallelShaderCompile::supported(*context));
    ENABLE_IF_REQUESTED(NVShaderNoperspectiveInterpolation, m_nvShaderNoperspectiveInterpolation, "NV_shader_noperspective_interpolation"_s, NVShaderNoperspectiveInterpolation::supported(*context));
    ENABLE_IF_REQUESTED(OESDrawBuffersIndexed, m_oesDrawBuffersIndexed, "OES_draw_buffers_indexed"_s, OESDrawBuffersIndexed::supported(*context));
    ENABLE_IF_REQUESTED(OESSampleVariables, m_oesSampleVariables, "OES_sample_variables"_s, OESSampleVariables::supported(*context));
    ENABLE_IF_REQUESTED(OESShaderMultisampleInterpolation, m_oesShaderMultisampleInterpolation, "OES_shader_multisample_interpolation"_s, OESShaderMultisampleInterpolation::supported(*context));
    ENABLE_IF_REQUESTED(OESTextureFloatLinear, m_oesTextureFloatLinear, "OES_texture_float_linear"_s, OESTextureFloatLinear::supported(*context));
    ENABLE_IF_REQUESTED(WebGLBlendFuncExtended, m_webglBlendFuncExtended, "WEBGL_blend_func_extended"_s, WebGLBlendFuncExtended::supported(*context));
    ENABLE_IF_REQUESTED(WebGLClipCullDistance, m_webglClipCullDistance, "WEBGL_clip_cull_distance"_s, WebGLClipCullDistance::supported(*context));
    ENABLE_IF_REQUESTED(WebGLCompressedTextureASTC, m_webglCompressedTextureASTC, "WEBGL_compressed_texture_astc"_s, WebGLCompressedTextureASTC::supported(*context));
    ENABLE_IF_REQUESTED(WebGLCompressedTextureETC, m_webglCompressedTextureETC, "WEBGL_compressed_texture_etc"_s, WebGLCompressedTextureETC::supported(*context));
    ENABLE_IF_REQUESTED(WebGLCompressedTextureETC1, m_webglCompressedTextureETC1, "WEBGL_compressed_texture_etc1"_s, WebGLCompressedTextureETC1::supported(*context));
    ENABLE_IF_REQUESTED(WebGLCompressedTexturePVRTC, m_webglCompressedTexturePVRTC, "WEBGL_compressed_texture_pvrtc"_s, WebGLCompressedTexturePVRTC::supported(*context));
    ENABLE_IF_REQUESTED(WebGLCompressedTexturePVRTC, m_webglCompressedTexturePVRTC, "WEBKIT_WEBGL_compressed_texture_pvrtc"_s, WebGLCompressedTexturePVRTC::supported(*context));
    ENABLE_IF_REQUESTED(WebGLCompressedTextureS3TC, m_webglCompressedTextureS3TC, "WEBGL_compressed_texture_s3tc"_s, WebGLCompressedTextureS3TC::supported(*context));
    ENABLE_IF_REQUESTED(WebGLCompressedTextureS3TCsRGB, m_webglCompressedTextureS3TCsRGB, "WEBGL_compressed_texture_s3tc_srgb"_s, WebGLCompressedTextureS3TCsRGB::supported(*context));
    ENABLE_IF_REQUESTED(WebGLDebugRendererInfo, m_webglDebugRendererInfo, "WEBGL_debug_renderer_info"_s, true);
    ENABLE_IF_REQUESTED(WebGLDebugShaders, m_webglDebugShaders, "WEBGL_debug_shaders"_s, WebGLDebugShaders::supported(*context));
    ENABLE_IF_REQUESTED(WebGLDrawInstancedBaseVertexBaseInstance, m_webglDrawInstancedBaseVertexBaseInstance, "WEBGL_draw_instanced_base_vertex_base_instance"_s, WebGLDrawInstancedBaseVertexBaseInstance::supported(*context) && enableDraftExtensions);
    ENABLE_IF_REQUESTED(WebGLLoseContext, m_webglLoseContext, "WEBGL_lose_context"_s, true);
    ENABLE_IF_REQUESTED(WebGLMultiDraw, m_webglMultiDraw, "WEBGL_multi_draw"_s, WebGLMultiDraw::supported(*context));
    ENABLE_IF_REQUESTED(WebGLMultiDrawInstancedBaseVertexBaseInstance, m_webglMultiDrawInstancedBaseVertexBaseInstance, "WEBGL_multi_draw_instanced_base_vertex_base_instance"_s, WebGLMultiDrawInstancedBaseVertexBaseInstance::supported(*context) && enableDraftExtensions);
    ENABLE_IF_REQUESTED(WebGLPolygonMode, m_webglPolygonMode, "WEBGL_polygon_mode"_s, WebGLPolygonMode::supported(*context));
    ENABLE_IF_REQUESTED(WebGLProvokingVertex, m_webglProvokingVertex, "WEBGL_provoking_vertex"_s, WebGLProvokingVertex::supported(*context));
    ENABLE_IF_REQUESTED(WebGLRenderSharedExponent, m_webglRenderSharedExponent, "WEBGL_render_shared_exponent"_s, WebGLRenderSharedExponent::supported(*context));
    ENABLE_IF_REQUESTED(WebGLStencilTexturing, m_webglStencilTexturing, "WEBGL_stencil_texturing"_s, WebGLStencilTexturing::supported(*context));
    return std::nullopt;
}

std::optional<Vector<String>> WebGL2RenderingContext::getSupportedExtensions()
{
    if (isContextLost())
        return std::nullopt;

    Vector<String> result;

    RefPtr executionContext = scriptExecutionContext();
    const bool enableDraftExtensions = executionContext->settingsValues().webGLDraftExtensionsEnabled;

#define APPEND_IF_SUPPORTED(nameLiteral, condition) \
    if (condition) \
        result.append(nameLiteral ## _s);

    RefPtr context = m_context;
    APPEND_IF_SUPPORTED("EXT_clip_control", EXTClipControl::supported(*context))
    APPEND_IF_SUPPORTED("EXT_color_buffer_float", EXTColorBufferFloat::supported(*context))
    APPEND_IF_SUPPORTED("EXT_color_buffer_half_float", EXTColorBufferHalfFloat::supported(*context))
    APPEND_IF_SUPPORTED("EXT_conservative_depth", EXTConservativeDepth::supported(*context))
    APPEND_IF_SUPPORTED("EXT_depth_clamp", EXTDepthClamp::supported(*context))
    APPEND_IF_SUPPORTED("EXT_disjoint_timer_query_webgl2", EXTDisjointTimerQueryWebGL2::supported(*context) && executionContext->settingsValues().webGLTimerQueriesEnabled)
    APPEND_IF_SUPPORTED("EXT_float_blend", EXTFloatBlend::supported(*context))
    APPEND_IF_SUPPORTED("EXT_polygon_offset_clamp", EXTPolygonOffsetClamp::supported(*context))
    APPEND_IF_SUPPORTED("EXT_render_snorm", EXTRenderSnorm::supported(*context))
    APPEND_IF_SUPPORTED("EXT_texture_compression_bptc", EXTTextureCompressionBPTC::supported(*context))
    APPEND_IF_SUPPORTED("EXT_texture_compression_rgtc", EXTTextureCompressionRGTC::supported(*context))
    APPEND_IF_SUPPORTED("EXT_texture_filter_anisotropic", EXTTextureFilterAnisotropic::supported(*context))
    APPEND_IF_SUPPORTED("EXT_texture_mirror_clamp_to_edge", EXTTextureMirrorClampToEdge::supported(*context))
    APPEND_IF_SUPPORTED("EXT_texture_norm16", EXTTextureNorm16::supported(*context))
    APPEND_IF_SUPPORTED("KHR_parallel_shader_compile", KHRParallelShaderCompile::supported(*context))
    APPEND_IF_SUPPORTED("NV_shader_noperspective_interpolation", NVShaderNoperspectiveInterpolation::supported(*context))
    APPEND_IF_SUPPORTED("OES_draw_buffers_indexed", OESDrawBuffersIndexed::supported(*context))
    APPEND_IF_SUPPORTED("OES_sample_variables", OESSampleVariables::supported(*context))
    APPEND_IF_SUPPORTED("OES_shader_multisample_interpolation", OESShaderMultisampleInterpolation::supported(*context))
    APPEND_IF_SUPPORTED("OES_texture_float_linear", OESTextureFloatLinear::supported(*context))
    APPEND_IF_SUPPORTED("WEBGL_blend_func_extended", WebGLBlendFuncExtended::supported(*context))
    APPEND_IF_SUPPORTED("WEBGL_clip_cull_distance", WebGLClipCullDistance::supported(*context))
    APPEND_IF_SUPPORTED("WEBGL_compressed_texture_astc", WebGLCompressedTextureASTC::supported(*context))
    APPEND_IF_SUPPORTED("WEBGL_compressed_texture_etc", WebGLCompressedTextureETC::supported(*context))
    APPEND_IF_SUPPORTED("WEBGL_compressed_texture_etc1", WebGLCompressedTextureETC1::supported(*context))
    APPEND_IF_SUPPORTED("WEBGL_compressed_texture_pvrtc", WebGLCompressedTexturePVRTC::supported(*context))
    APPEND_IF_SUPPORTED("WEBKIT_WEBGL_compressed_texture_pvrtc", WebGLCompressedTexturePVRTC::supported(*context))
    APPEND_IF_SUPPORTED("WEBGL_compressed_texture_s3tc", WebGLCompressedTextureS3TC::supported(*context))
    APPEND_IF_SUPPORTED("WEBGL_compressed_texture_s3tc_srgb", WebGLCompressedTextureS3TCsRGB::supported(*context))
    APPEND_IF_SUPPORTED("WEBGL_debug_renderer_info", true)
    APPEND_IF_SUPPORTED("WEBGL_debug_shaders", WebGLDebugShaders::supported(*context))
    APPEND_IF_SUPPORTED("WEBGL_draw_instanced_base_vertex_base_instance", WebGLDrawInstancedBaseVertexBaseInstance::supported(*context) && enableDraftExtensions)
    APPEND_IF_SUPPORTED("WEBGL_lose_context", true)
    APPEND_IF_SUPPORTED("WEBGL_multi_draw", WebGLMultiDraw::supported(*context))
    APPEND_IF_SUPPORTED("WEBGL_multi_draw_instanced_base_vertex_base_instance", WebGLMultiDrawInstancedBaseVertexBaseInstance::supported(*context) && enableDraftExtensions)
    APPEND_IF_SUPPORTED("WEBGL_polygon_mode", WebGLPolygonMode::supported(*context))
    APPEND_IF_SUPPORTED("WEBGL_provoking_vertex", WebGLProvokingVertex::supported(*context))
    APPEND_IF_SUPPORTED("WEBGL_render_shared_exponent", WebGLRenderSharedExponent::supported(*context))
    APPEND_IF_SUPPORTED("WEBGL_stencil_texturing", WebGLStencilTexturing::supported(*context))

    return result;
}

NODELETE static bool validateDefaultFramebufferAttachment(GCGLenum attachment)
{
    switch (attachment) {
    case GraphicsContextGL::BACK:
    case GraphicsContextGL::DEPTH:
    case GraphicsContextGL::STENCIL:
        return true;
    }

    return false;
}

WebGLAny WebGL2RenderingContext::getFramebufferAttachmentParameter(GCGLenum target, GCGLenum attachment, GCGLenum pname)
{
    if (isContextLost())
        return nullptr;

    auto functionName = "getFramebufferAttachmentParameter"_s;
    if (!validateFramebufferTarget(target)) {
        synthesizeGLError(GraphicsContextGL::INVALID_ENUM, functionName, "invalid target"_s);
        return nullptr;
    }
    RefPtr<WebGLFramebuffer> targetFramebuffer = (target == GraphicsContextGL::READ_FRAMEBUFFER) ? m_readFramebufferBinding : m_framebufferBinding;

    if (!targetFramebuffer) {
        if (!validateDefaultFramebufferAttachment(attachment)) {
            synthesizeGLError(GraphicsContextGL::INVALID_ENUM, functionName, "invalid attachment"_s);
            return nullptr;
        }

        // We can look directly at m_attributes because in WebGL 2,
        // they are required to be honored.
        bool hasDepth = m_attributes.depth;
        bool hasStencil = m_attributes.stencil;
        bool missingImage = (attachment == GraphicsContextGL::DEPTH && !hasDepth) || (attachment == GraphicsContextGL::STENCIL && !hasStencil);
        if (missingImage) {
            switch (pname) {
            case GraphicsContextGL::FRAMEBUFFER_ATTACHMENT_OBJECT_TYPE:
                return static_cast<unsigned>(GraphicsContextGL::NONE);
            default:
                synthesizeGLError(GraphicsContextGL::INVALID_OPERATION, functionName, "invalid parameter name"_s);
                return nullptr;
            }
        }

        switch (pname) {
        case GraphicsContextGL::FRAMEBUFFER_ATTACHMENT_OBJECT_TYPE:
            return static_cast<unsigned>(GraphicsContextGL::FRAMEBUFFER_DEFAULT);
        case GraphicsContextGL::FRAMEBUFFER_ATTACHMENT_RED_SIZE:
        case GraphicsContextGL::FRAMEBUFFER_ATTACHMENT_BLUE_SIZE:
        case GraphicsContextGL::FRAMEBUFFER_ATTACHMENT_GREEN_SIZE:
            return attachment == GraphicsContextGL::BACK ? 8 : 0;
        case GraphicsContextGL::FRAMEBUFFER_ATTACHMENT_ALPHA_SIZE:
            return attachment == GraphicsContextGL::BACK && m_attributes.alpha ? 8 : 0;
        case GraphicsContextGL::FRAMEBUFFER_ATTACHMENT_DEPTH_SIZE:
            return attachment == GraphicsContextGL::DEPTH ? m_defaultFramebuffer->depthBits() : 0;
        case GraphicsContextGL::FRAMEBUFFER_ATTACHMENT_STENCIL_SIZE:
            return attachment == GraphicsContextGL::STENCIL ? m_defaultFramebuffer->stencilBits() : 0;
        case GraphicsContextGL::FRAMEBUFFER_ATTACHMENT_COMPONENT_TYPE:
            return static_cast<unsigned>(GraphicsContextGL::UNSIGNED_NORMALIZED);
        case GraphicsContextGL::FRAMEBUFFER_ATTACHMENT_COLOR_ENCODING:
            return static_cast<unsigned>(GraphicsContextGL::LINEAR);
        default:
            synthesizeGLError(GraphicsContextGL::INVALID_ENUM, functionName, "invalid parameter name"_s);
            return nullptr;
        }
    }

#if ENABLE(WEBXR)
    if (targetFramebuffer->isOpaque()) {
        synthesizeGLError(GraphicsContextGL::INVALID_OPERATION, "getFramebufferAttachmentParameter"_s, "An opaque framebuffer's attachments cannot be inspected or changed"_s);
        return nullptr;
    }
#endif

    if (!validateNonDefaultFramebufferAttachment(functionName, attachment))
        return nullptr;

    std::optional<WebGLFramebuffer::AttachmentObject> attachmentObject;
    if (attachment == GraphicsContextGL::DEPTH_STENCIL_ATTACHMENT) {
        attachmentObject = targetFramebuffer->getAttachmentObject(GraphicsContextGL::DEPTH_ATTACHMENT);
        auto stencilAttachment = targetFramebuffer->getAttachmentObject(GraphicsContextGL::STENCIL_ATTACHMENT);
        if (attachmentObject != stencilAttachment) {
            synthesizeGLError(GraphicsContextGL::INVALID_OPERATION, functionName, "different objects bound to DEPTH_ATTACHMENT and STENCIL_ATTACHMENT"_s);
            return nullptr;
        }
    } else
        attachmentObject = targetFramebuffer->getAttachmentObject(attachment);

    if (!attachmentObject) {
        if (pname == GraphicsContextGL::FRAMEBUFFER_ATTACHMENT_OBJECT_TYPE)
            return static_cast<unsigned>(GraphicsContextGL::NONE);
        if (pname == GraphicsContextGL::FRAMEBUFFER_ATTACHMENT_OBJECT_NAME)
            return nullptr;
        synthesizeGLError(GraphicsContextGL::INVALID_OPERATION, functionName, "invalid parameter name"_s);
        return nullptr;
    }

    const bool isTexture = std::holds_alternative<RefPtr<WebGLTexture>>(*attachmentObject);
    switch (pname) {
    case GraphicsContextGL::FRAMEBUFFER_ATTACHMENT_OBJECT_TYPE:
        if (isTexture)
            return static_cast<unsigned>(GraphicsContextGL::TEXTURE);
        return static_cast<unsigned>(GraphicsContextGL::RENDERBUFFER);
    case GraphicsContextGL::FRAMEBUFFER_ATTACHMENT_OBJECT_NAME:
        if (isTexture)
            return toWebGLAny(std::get<RefPtr<WebGLTexture>>(WTF::move(*attachmentObject)));
        return toWebGLAny(std::get<RefPtr<WebGLRenderbuffer>>(WTF::move(*attachmentObject)));
    case GraphicsContextGL::FRAMEBUFFER_ATTACHMENT_TEXTURE_LEVEL:
    case GraphicsContextGL::FRAMEBUFFER_ATTACHMENT_TEXTURE_CUBE_MAP_FACE:
    case GraphicsContextGL::FRAMEBUFFER_ATTACHMENT_TEXTURE_LAYER:
        if (!isTexture)
            break;
        [[fallthrough]];
    case GraphicsContextGL::FRAMEBUFFER_ATTACHMENT_RED_SIZE:
    case GraphicsContextGL::FRAMEBUFFER_ATTACHMENT_GREEN_SIZE:
    case GraphicsContextGL::FRAMEBUFFER_ATTACHMENT_BLUE_SIZE:
    case GraphicsContextGL::FRAMEBUFFER_ATTACHMENT_ALPHA_SIZE:
    case GraphicsContextGL::FRAMEBUFFER_ATTACHMENT_DEPTH_SIZE:
    case GraphicsContextGL::FRAMEBUFFER_ATTACHMENT_STENCIL_SIZE:
    case GraphicsContextGL::FRAMEBUFFER_ATTACHMENT_COLOR_ENCODING:
        return protect(graphicsContextGL())->getFramebufferAttachmentParameteri(target, attachment, pname);
    case GraphicsContextGL::FRAMEBUFFER_ATTACHMENT_COMPONENT_TYPE:
        if (attachment == GraphicsContextGL::DEPTH_STENCIL_ATTACHMENT) {
            synthesizeGLError(GraphicsContextGL::INVALID_OPERATION, functionName, "component type cannot be queried for DEPTH_STENCIL_ATTACHMENT"_s);
            return nullptr;
        }
        return protect(graphicsContextGL())->getFramebufferAttachmentParameteri(target, attachment, pname);
    }

    synthesizeGLError(GraphicsContextGL::INVALID_ENUM, functionName, "invalid parameter name"_s);
    return nullptr;
}

WebGLFramebuffer* WebGL2RenderingContext::getFramebufferBinding(GCGLenum target)
{
    switch (target) {
    case GraphicsContextGL::READ_FRAMEBUFFER:
        return m_readFramebufferBinding.get();
    case GraphicsContextGL::DRAW_FRAMEBUFFER:
        return m_framebufferBinding.get();
    }
    return WebGLRenderingContextBase::getFramebufferBinding(target);
}

bool WebGL2RenderingContext::checkAndTranslateAttachments(ASCIILiteral functionName, GCGLenum target, Vector<GCGLenum>& attachments)
{
    if (!validateFramebufferTarget(target)) {
        synthesizeGLError(GraphicsContextGL::INVALID_ENUM, functionName, "invalid target"_s);
        return false;
    }

    if (!getFramebufferBinding(target)) {
        // For the default framebuffer, translate GL_COLOR/GL_DEPTH/GL_STENCIL.
        // The default framebuffer of WebGL is not fb 0, it is an internal fbo.
        for (size_t i = 0; i < attachments.size(); ++i) {
            switch (attachments[i]) {
            case GraphicsContextGL::COLOR:
                attachments[i] = GraphicsContextGL::COLOR_ATTACHMENT0;
                break;
            case GraphicsContextGL::DEPTH:
                attachments[i] = GraphicsContextGL::DEPTH_ATTACHMENT;
                break;
            case GraphicsContextGL::STENCIL:
                attachments[i] = GraphicsContextGL::STENCIL_ATTACHMENT;
                break;
            default:
                synthesizeGLError(GraphicsContextGL::INVALID_ENUM, functionName, "invalid attachment"_s);
                return false;
            }
        }
    }
    return true;
}

IGNORE_CLANG_STATIC_ANALYZER_WARNINGS_ATTRIBUTE_ON_FUNCTION("alpha.webkit.UncountedCallArgsChecker")
void WebGL2RenderingContext::addMembersToOpaqueRoots(JSC::AbstractSlotVisitor& visitor)
{
    WebGLRenderingContextBase::addMembersToOpaqueRoots(visitor);

    Locker locker { objectGraphLock() };

    addWebCoreOpaqueRoot(visitor, m_readFramebufferBinding.get());
    if (m_readFramebufferBinding)
        m_readFramebufferBinding->addMembersToOpaqueRoots(locker, visitor);

    addWebCoreOpaqueRoot(visitor, m_boundTransformFeedback.get());
    if (m_boundTransformFeedback)
        m_boundTransformFeedback->addMembersToOpaqueRoots(locker, visitor);

    addWebCoreOpaqueRoot(visitor, m_boundCopyReadBuffer.get());
    addWebCoreOpaqueRoot(visitor, m_boundCopyWriteBuffer.get());
    addWebCoreOpaqueRoot(visitor, m_boundPixelPackBuffer.get());
    addWebCoreOpaqueRoot(visitor, m_boundPixelUnpackBuffer.get());
    addWebCoreOpaqueRoot(visitor, m_boundTransformFeedbackBuffer.get());
    addWebCoreOpaqueRoot(visitor, m_boundUniformBuffer.get());

    for (auto& buffer : m_boundIndexedUniformBuffers)
        addWebCoreOpaqueRoot(visitor, buffer.get());

    for (auto& entry : m_activeQueries)
        addWebCoreOpaqueRoot(visitor, entry.get());

    for (auto& entry : m_boundSamplers)
        addWebCoreOpaqueRoot(visitor, entry.get());
}

template<typename T, typename TypedArrayType>
std::optional<std::span<const T>> WebGL2RenderingContext::validateClearBuffer(ASCIILiteral functionName, GCGLenum buffer, TypedList<TypedArrayType, T>& values, uint64_t srcOffset)
{
    auto span = values.span();
    if (srcOffset > span.size()) {
        synthesizeGLError(GraphicsContextGL::INVALID_VALUE, functionName, "invalid array size / srcOffset"_s);
        return { };
    }
    size_t offset = srcOffset;
    size_t size = span.size() - offset;
    switch (buffer) {
    case GraphicsContextGL::COLOR:
        if (size < 4) {
            synthesizeGLError(GraphicsContextGL::INVALID_VALUE, functionName, "invalid array size / srcOffset"_s);
            return { };
        }
        return span.subspan(offset, 4);
    case GraphicsContextGL::DEPTH:
    case GraphicsContextGL::STENCIL:
        if (size < 1) {
            synthesizeGLError(GraphicsContextGL::INVALID_VALUE, functionName, "invalid array size / srcOffset"_s);
            return { };
        }
        return span.subspan(offset, 1);

    default:
        synthesizeGLError(GraphicsContextGL::INVALID_ENUM, functionName, "invalid buffer"_s);
        return { };
    }
}

void WebGL2RenderingContext::uniform1fv(RefPtr<WebGLUniformLocation> location, Float32List data, uint64_t srcOffset, GCGLuint srcLength)
{
    if (isContextLost())
        return;
    auto result = validateUniformParameters("uniform1fv"_s, location, data, 1, srcOffset, srcLength);
    if (!result)
        return;
    protect(graphicsContextGL())->uniform1fv(location->location(), result.value());
}

void WebGL2RenderingContext::uniform2fv(RefPtr<WebGLUniformLocation> location, Float32List data, uint64_t srcOffset, GCGLuint srcLength)
{
    if (isContextLost())
        return;
    auto result = validateUniformParameters("uniform2fv"_s, location, data, 2, srcOffset, srcLength);
    if (!result)
        return;
    protect(graphicsContextGL())->uniform2fv(location->location(), result.value());
}

void WebGL2RenderingContext::uniform3fv(RefPtr<WebGLUniformLocation> location, Float32List data, uint64_t srcOffset, GCGLuint srcLength)
{
    if (isContextLost())
        return;
    auto result = validateUniformParameters("uniform3fv"_s, location, data, 3, srcOffset, srcLength);
    if (!result)
        return;
    protect(graphicsContextGL())->uniform3fv(location->location(), result.value());
}

void WebGL2RenderingContext::uniform4fv(RefPtr<WebGLUniformLocation> location, Float32List data, uint64_t srcOffset, GCGLuint srcLength)
{
    if (isContextLost())
        return;
    auto result = validateUniformParameters("uniform4fv"_s, location, data, 4, srcOffset, srcLength);
    if (!result)
        return;
    protect(graphicsContextGL())->uniform4fv(location->location(), result.value());
}

void WebGL2RenderingContext::uniform1iv(RefPtr<WebGLUniformLocation> location, Int32List data, uint64_t srcOffset, GCGLuint srcLength)
{
    if (isContextLost())
        return;
    auto result = validateUniformParameters("uniform1iv"_s, location, data, 1, srcOffset, srcLength);
    if (!result)
        return;
    protect(graphicsContextGL())->uniform1iv(location->location(), result.value());
}

void WebGL2RenderingContext::uniform2iv(RefPtr<WebGLUniformLocation> location, Int32List data, uint64_t srcOffset, GCGLuint srcLength)
{
    if (isContextLost())
        return;
    auto result = validateUniformParameters("uniform2iv"_s, location, data, 2, srcOffset, srcLength);
    if (!result)
        return;
    protect(graphicsContextGL())->uniform2iv(location->location(), result.value());
}

void WebGL2RenderingContext::uniform3iv(RefPtr<WebGLUniformLocation> location, Int32List data, uint64_t srcOffset, GCGLuint srcLength)
{
    if (isContextLost())
        return;
    auto result = validateUniformParameters("uniform3iv"_s, location, data, 3, srcOffset, srcLength);
    if (!result)
        return;
    protect(graphicsContextGL())->uniform3iv(location->location(), result.value());
}

void WebGL2RenderingContext::uniform4iv(RefPtr<WebGLUniformLocation> location, Int32List data, uint64_t srcOffset, GCGLuint srcLength)
{
    if (isContextLost())
        return;
    auto result = validateUniformParameters("uniform4iv"_s, location, data, 4, srcOffset, srcLength);
    if (!result)
        return;
    protect(graphicsContextGL())->uniform4iv(location->location(), result.value());
}

void WebGL2RenderingContext::uniformMatrix2fv(RefPtr<WebGLUniformLocation> location, GCGLboolean transpose, Float32List data, uint64_t srcOffset, GCGLuint srcLength)
{
    if (isContextLost())
        return;
    auto result = validateUniformMatrixParameters("uniformMatrix2fv"_s, location, transpose, data, 2*2, srcOffset, srcLength);
    if (!result)
        return;
    protect(graphicsContextGL())->uniformMatrix2fv(location->location(), transpose, result.value());
}

void WebGL2RenderingContext::uniformMatrix3fv(RefPtr<WebGLUniformLocation> location, GCGLboolean transpose, Float32List data, uint64_t srcOffset, GCGLuint srcLength)
{
    if (isContextLost())
        return;
    auto result = validateUniformMatrixParameters("uniformMatrix3fv"_s, location, transpose, data, 3*3, srcOffset, srcLength);
    if (!result)
        return;
    protect(graphicsContextGL())->uniformMatrix3fv(location->location(), transpose, result.value());
}

void WebGL2RenderingContext::uniformMatrix4fv(RefPtr<WebGLUniformLocation> location, GCGLboolean transpose, Float32List data, uint64_t srcOffset, GCGLuint srcLength)
{
    if (isContextLost())
        return;
    auto result = validateUniformMatrixParameters("uniformMatrix4fv"_s, location, transpose, data, 4*4, srcOffset, srcLength);
    if (!result)
        return;
    protect(graphicsContextGL())->uniformMatrix4fv(location->location(), transpose, result.value());
}

void WebGL2RenderingContext::readPixels(GCGLint x, GCGLint y, GCGLsizei width, GCGLsizei height, GCGLenum format, GCGLenum type, RefPtr<ArrayBufferView> pixels)
{
    if (isContextLost())
        return;
    if (m_boundPixelPackBuffer) {
        synthesizeGLError(
            GraphicsContextGL::INVALID_OPERATION, "readPixels"_s,
            "a buffer is bound to PIXEL_PACK_BUFFER"_s);
        return;
    }
    WebGLRenderingContextBase::readPixels(x, y, width, height, format, type, WTF::move(pixels));
}

void WebGL2RenderingContext::readPixels(GCGLint x, GCGLint y, GCGLsizei width, GCGLsizei height, GCGLenum format, GCGLenum type, GCGLintptr offset)
{
    if (isContextLost())
        return;
    if (!m_boundPixelPackBuffer) {
        synthesizeGLError(
            GraphicsContextGL::INVALID_OPERATION, "readPixels"_s,
            "no buffer is bound to PIXEL_PACK_BUFFER"_s);
        return;
    }
    if (offset < 0) {
        synthesizeGLError(GraphicsContextGL::INVALID_VALUE, "readPixels"_s, "negative offset"_s);
        return;
    }
    if (type == GraphicsContextGL::UNSIGNED_INT_24_8) {
        // This type is always invalid for readbacks in WebGL.
        synthesizeGLError(GraphicsContextGL::INVALID_ENUM, "readPixels"_s, "invalid type UNSIGNED_INT_24_8"_s);
        return;
    }
    if (!validateImageFormatAndType("readPixels"_s, format, type))
        return;

    if (!validateReadPixelsDimensions(width, height))
        return;

    IntRect rect { x, y, width, height };
    auto packSizes = GraphicsContextGL::computeImageSize(format, type, rect.size(), 1, m_packParameters);
    if (!packSizes) {
        synthesizeGLError(GraphicsContextGL::INVALID_VALUE, "readPixels"_s, "invalid texture dimensions"_s);
        return;
    }
    auto offsetAndSkip = checkedSum<GCGLintptr>(offset, packSizes->initialSkipBytes);
    if (offsetAndSkip.hasOverflowed()) {
        synthesizeGLError(GraphicsContextGL::INVALID_VALUE, "readPixels"_s, "invalid pack parameters"_s);
        return;
    }
    // Due to WebGL's same-origin restrictions, it is not possible to
    // taint the origin using the WebGL API.
    ASSERT(canvasBase().originClean());

    if (!validateDefaultFramebufferRead("readPixels"_s))
        return;

    if (isDefaultFramebufferBoundForRead()) {
        if (!ensureDefaultFramebufferSize())
            return;
        clearIfComposited(CallerTypeOther);
    }

    auto restoreReadBinding = prepareDefaultFramebufferForReadIfBound(rect);
    protect(graphicsContextGL())->readPixelsBufferObject(rect, format, type, offsetAndSkip.value(), m_packParameters.alignment, m_packParameters.rowLength);
}

void WebGL2RenderingContext::readPixels(GCGLint x, GCGLint y, GCGLsizei width, GCGLsizei height, GCGLenum format, GCGLenum type, ArrayBufferView& dstData, uint64_t dstOffset)
{
    if (isContextLost())
        return;
    if (m_boundPixelPackBuffer) {
        synthesizeGLError(
            GraphicsContextGL::INVALID_OPERATION, "readPixels"_s,
            "a buffer is bound to PIXEL_PACK_BUFFER"_s);
        return;
    }
    auto slice = sliceArrayBufferView("readPixels"_s, dstData, dstOffset, 0);
    if (!slice)
        return;
    WebGLRenderingContextBase::readPixels(x, y, width, height, format, type, WTF::move(slice));
}

PlatformGLObject WebGL2RenderingContext::defaultFramebufferObjectOrZero() const
{
    return m_defaultFramebuffer ? m_defaultFramebuffer->object() : 0;
}

void WebGL2RenderingContext::markBuffersClearOnDefaultFramebuffer(GCGLbitfield buffers)
{
    RELEASE_ASSERT(m_defaultFramebuffer);
    m_defaultFramebuffer->markBuffersClear(buffers);
}

bool WebGL2RenderingContext::readBufferIsNoneOnDefaultFramebuffer() const
{
    RELEASE_ASSERT(m_defaultFramebuffer);
    return m_defaultFramebuffer->readBufferIsNone();
}

void WebGL2RenderingContext::uncacheDeletedBuffer(const AbstractLocker& locker, RefPtr<WebGLBuffer> buffer)
{
    RELEASE_ASSERT(buffer);
    uncacheDeletedBufferBody(WebGLObjectGraphLockHeld { locker, objectGraphLock() }, *buffer);

    WebGLRenderingContextBase::uncacheDeletedBuffer(locker, WTF::move(buffer));
}

} // namespace WebCore

#undef ENABLE_IF_REQUESTED

#endif // ENABLE(WEBGL)
