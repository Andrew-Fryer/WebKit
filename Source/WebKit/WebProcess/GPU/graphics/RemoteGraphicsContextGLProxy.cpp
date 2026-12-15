/*
 * Copyright (C) 2020-2023 Apple Inc. All rights reserved.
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
 * THIS SOFTWARE IS PROVIDED BY APPLE INC. AND ITS CONTRIBUTORS ``AS IS''
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL APPLE INC. OR ITS CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
 * THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "config.h"
#include "RemoteGraphicsContextGLProxy.h"

#if ENABLE(GPU_PROCESS) && ENABLE(WEBGL)

#include "GPUConnectionToWebProcess.h"
#include "GPUProcessConnection.h"
#include "RemoteGraphicsContextGLInitializationState.h"
#include "RemoteGraphicsContextGLMessages.h"
#include "RemoteGraphicsContextGLProxyMessages.h"
#include "RemoteNativeImageProxy.h"
#include "RemoteRenderingBackendProxy.h"
#include "RemoteSharedResourceCacheProxy.h"
#include "RemoteVideoFrameObjectHeapProxy.h"
#include "WebPage.h"
#include "WebProcess.h"
#include <WebCore/BitmapImage.h>
#include <WebCore/GCGLSpan.h>
#include <WebCore/ImageBuffer.h>
#include <WebCore/PixelBufferConversion.h>
#include <limits>
#include <wtf/StdLibExtras.h>
#include <wtf/text/ParsingUtilities.h>

#if ENABLE(VIDEO)
#include "RemoteVideoFrameObjectHeapProxy.h"
#include "RemoteVideoFrameProxy.h"
#include <WebCore/MediaPlayer.h>
#endif

namespace WebKit {

using namespace WebCore;

RefPtr<RemoteGraphicsContextGLProxy> RemoteGraphicsContextGLProxy::create(const WebCore::GraphicsContextGLAttributes& attributes, WebPage& page)
{
    return RemoteGraphicsContextGLProxy::create(attributes, protect(page.ensureRemoteRenderingBackendProxy()), RunLoop::mainSingleton());
}

RefPtr<RemoteGraphicsContextGLProxy> RemoteGraphicsContextGLProxy::create(const WebCore::GraphicsContextGLAttributes& attributes, RemoteRenderingBackendProxy& renderingBackend, SerialFunctionDispatcher& dispatcher)
{
    constexpr unsigned defaultConnectionBufferSizeLog2 = 21;
    unsigned connectionBufferSizeLog2 = defaultConnectionBufferSizeLog2;
    if (attributes.failContextCreationForTesting == WebCore::GraphicsContextGLAttributes::SimulatedCreationFailure::IPCBufferOOM)
        connectionBufferSizeLog2 = 50; // Expect this to fail.
    auto connectionPair = IPC::StreamClientConnection::create(connectionBufferSizeLog2, WebProcess::singleton().gpuProcessTimeoutDuration());
    if (!connectionPair)
        return nullptr;
    auto [clientConnection, serverConnectionHandle] = WTF::move(*connectionPair);
    Ref instance = platformCreate(attributes, renderingBackend);
    instance->initializeIPC(WTF::move(clientConnection), renderingBackend.ensureBackendCreated(), WTF::move(serverConnectionHandle), dispatcher);
    if (attributes.failContextCreationForTesting == WebCore::GraphicsContextGLAttributes::SimulatedCreationFailure::CreationTimeout)
        instance->markContextLost();
    // TODO: We must wait until initialized, because at the moment we cannot receive IPC messages
    // during wait while in synchronous stream send. Should be fixed as part of https://bugs.webkit.org/show_bug.cgi?id=217211.
    instance->waitUntilInitialized();
    return instance;
}

RemoteGraphicsContextGLProxy::RemoteGraphicsContextGLProxy(const GraphicsContextGLAttributes& attributes, RemoteRenderingBackendProxy& renderingBackend)
    : GraphicsContextGL(attributes)
    , m_renderingBackend(renderingBackend)
{
}

RemoteGraphicsContextGLProxy::~RemoteGraphicsContextGLProxy()
{
    disconnectGpuProcessIfNeeded();
}

void RemoteGraphicsContextGLProxy::initializeIPC(Ref<IPC::StreamClientConnection>&& streamConnection, RemoteRenderingBackendIdentifier renderingBackend, IPC::StreamServerConnection::Handle&& serverHandle, SerialFunctionDispatcher& dispatcher)
{
    m_streamConnection = streamConnection.ptr();
    streamConnection->open(*this, dispatcher);
    callOnMainRunLoopAndWait([&]() {
        Ref gpuProcessConnection = WebProcess::singleton().ensureGPUProcessConnection();
        gpuProcessConnection->createGraphicsContextGL(m_identifier, contextAttributes(), renderingBackend, WTF::move(serverHandle));
        m_gpuProcessConnection = gpuProcessConnection.get();
        lazyInitialize(m_sharedResourceCache, gpuProcessConnection->sharedResourceCache());
#if ENABLE(VIDEO)
        lazyInitialize(m_videoFrameObjectHeapProxy, Ref { gpuProcessConnection->videoFrameObjectHeapProxy() });
        lazyInitialize(m_gpuProcessIPCConnection, Ref { gpuProcessConnection->connection() });
#endif
    });

}

bool RemoteGraphicsContextGLProxy::enableExtension(GCGLExtension extension)
{
    if (m_knownActiveExtensions.contains(extension))
        return true;
    waitUntilInitialized();
    if (!m_requestableExtensions.contains(extension))
        return false;
    m_knownActiveExtensions.add(extension);
    if (!isContextLost()) {
        auto sendResult = send(Messages::RemoteGraphicsContextGL::EnsureExtensionEnabled(std::to_underlying(extension)));
        if (sendResult != IPC::Error::NoError)
            markContextLost();
    }
    return true;
}

std::optional<size_t> RemoteGraphicsContextGLProxy::estimatedMemoryCostFromIPC(RemoteGraphicsContextGLMemoryCost memoryCost)
{
    if (!memoryCost || *memoryCost > std::numeric_limits<size_t>::max())
        return std::nullopt;
    return static_cast<size_t>(*memoryCost);
}

void RemoteGraphicsContextGLProxy::initialize(const RemoteGraphicsContextGLInitializationState& initializationState)
{
    setContextAttributes(initializationState.attributes);
    m_knownActiveExtensions = EnumSet<GCGLExtension>::fromRaw(initializationState.knownActiveExtensions);
    m_requestableExtensions = EnumSet<GCGLExtension>::fromRaw(initializationState.requestableExtensions);
    m_maxCombinedTextureImageUnits = initializationState.maxCombinedTextureImageUnits;
    m_maxVertexAttribs = initializationState.maxVertexAttribs;
    m_maxTextureSize = initializationState.maxTextureSize;
    m_maxCubeMapTextureSize = initializationState.maxCubeMapTextureSize;
    m_maxRenderbufferSize = initializationState.maxRenderbufferSize;
    m_maxViewportDims = initializationState.maxViewportDims;
    m_maxDrawingBufferSize = initializationState.maxDrawingBufferSize;
    m_maxSamples = initializationState.maxSamples;
    m_maxTransformFeedbackSeparateAttribs = initializationState.maxTransformFeedbackSeparateAttribs;
    m_maxUniformBufferBindings = initializationState.maxUniformBufferBindings;
    m_uniformBufferOffsetAlignment = initializationState.uniformBufferOffsetAlignment;
    m_max3DTextureSize = initializationState.max3DTextureSize;
    m_maxArrayTextureLayers = initializationState.maxArrayTextureLayers;
    m_estimatedMemoryCost = estimatedMemoryCostFromIPC(initializationState.estimatedMemoryCost);
}

RefPtr<NativeImage> RemoteGraphicsContextGLProxy::copyNativeImage(SurfaceBuffer buffer)
{
    if (isContextLost()) [[unlikely]]
        return nullptr;
    RefPtr renderingBackend = m_renderingBackend.get();
    if (!renderingBackend) [[unlikely]]
        return nullptr;
    RefPtr sharedResourceCache = m_sharedResourceCache;
    if (!sharedResourceCache) [[unlikely]]
        return nullptr;
    auto size = getInternalFramebufferSize();
    if (size.isEmpty()) [[unlikely]]
        return nullptr;
    if (buffer == SurfaceBuffer::DisplayBuffer && !m_hasPreparedForDisplay) [[unlikely]]
        return nullptr;
    auto attributes = contextAttributes();
    // The image contents will be published in the shared resource cache by the GPU process. Adopt it
    // into this backend's cache right away, so that drawing it needs no further set up.
    Ref nativeImage = RemoteNativeImageProxy::create(size, m_drawingBufferColorSpace.platformColorSpace(), attributes.alpha, sharedResourceCache.releaseNonNull());
    renderingBackend->cacheNativeImageFromSharedNativeImage(nativeImage);
    auto sendResult = send(Messages::RemoteGraphicsContextGLCompanion::CopyNativeImage(buffer, nativeImage->reference()));
    if (sendResult != IPC::Error::NoError) [[unlikely]] {
        markContextLost();
        return nullptr;
    }
    return RefPtr<NativeImage> { WTF::move(nativeImage) };
}

#if ENABLE(MEDIA_STREAM) || ENABLE(WEB_CODECS)
RefPtr<WebCore::VideoFrame> RemoteGraphicsContextGLProxy::surfaceBufferToVideoFrame(SurfaceBuffer buffer)
{
    ASSERT(isMainRunLoop());
    if (isContextLost())
        return nullptr;
    auto reference = RemoteVideoFrameReference::generateForAdd();
    auto sendResult = sendSync(Messages::RemoteGraphicsContextGLCompanion::SurfaceBufferToVideoFrame(buffer, reference));
    if (!sendResult.succeeded()) {
        markContextLost();
        return nullptr;
    }
    auto [result] = sendResult.takeReply();
    if (!result)
        return nullptr;
    return RemoteVideoFrameProxy::create(*m_gpuProcessIPCConnection, *m_videoFrameObjectHeapProxy, reference, WTF::move(*result));
}
#endif

#if ENABLE(VIDEO)
bool RemoteGraphicsContextGLProxy::copyTextureFromVideoFrame(WebCore::VideoFrame& videoFrame, PlatformGLObject texture, GCGLenum target, GCGLint level, GCGLenum internalFormat, GCGLenum type, bool unpackFlipY, bool unpackPremultiplyAlpha)
{
#if PLATFORM(COCOA)
    recordVideoUploadForTesting(VideoUploadOutcome::NotTransferable, videoFrame.pixelFormat());
    m_lastVideoUploadWasSentForTesting = false;
    if (isContextLost()) {
        m_lastVideoUploadForTesting.outcome = VideoUploadOutcome::ContextLost;
        return false;
    }

    auto sharedVideoFrame = m_sharedVideoFrameWriter.write(videoFrame, *m_gpuProcessIPCConnection, [this, protectedThis = protect(*this)](auto& semaphore) {
        auto sendResult = send(Messages::RemoteGraphicsContextGLCompanion::SetSharedVideoFrameSemaphore { semaphore });
        if (sendResult != IPC::Error::NoError)
            markContextLost();
    }, [this, protectedThis = protect(*this)](SharedMemory::Handle&& handle) {
        auto sendResult = send(Messages::RemoteGraphicsContextGLCompanion::SetSharedVideoFrameMemory { WTF::move(handle) });
        if (sendResult != IPC::Error::NoError)
            markContextLost();
    });
    if (!sharedVideoFrame || isContextLost()) {
        if (isContextLost())
            m_lastVideoUploadForTesting.outcome = VideoUploadOutcome::ContextLost;
        return false;
    }

    m_lastVideoUploadWasSentForTesting = true;
    ++m_videoUploadsSentForTesting;
    auto sendResult = sendSync(Messages::RemoteGraphicsContextGLCompanion::CopyTextureFromVideoFrame(WTF::move(*sharedVideoFrame), texture, target, level, internalFormat, type, unpackFlipY, unpackPremultiplyAlpha));
    if (!sendResult.succeeded()) {
        markContextLost();
        return false;
    }

    auto [result] = sendResult.takeReply();
    return result;
#else
    recordVideoUploadForTesting(VideoUploadOutcome::Unsupported, 0);
    return false;
#endif
}

std::optional<GraphicsContextGL::VideoUploadRecord> RemoteGraphicsContextGLProxy::lastVideoUploadForTesting()
{
#if PLATFORM(COCOA)
    if (!m_lastVideoUploadWasSentForTesting)
        return m_lastVideoUploadForTesting;
    // The GPU process rejects the test-only messages, and the sender with them, unless AllowTestOnlyIPC is set.
    if (isContextLost() || !WebProcess::singleton().sharedPreferencesForWebProcessValue().allowTestOnlyIPC)
        return std::nullopt;
    auto sendResult = sendSync(Messages::RemoteGraphicsContextGLCompanion::GetLastVideoUploadForTesting());
    if (!sendResult.succeeded()) {
        markContextLost();
        return std::nullopt;
    }
    auto [record] = sendResult.takeReply();
    // The stream is ordered, so the GPU process has handled every call sent so far.
    if (record.sequence != m_videoUploadsSentForTesting)
        return std::nullopt;
    record.sequence = m_lastVideoUploadForTesting.sequence;
    return record;
#else
    return GraphicsContextGL::lastVideoUploadForTesting();
#endif
}

RefPtr<NativeImage> RemoteGraphicsContextGLProxy::videoFrameToNativeImage(WebCore::VideoFrame& frame)
{
    if (isContextLost())
        return { };

#if PLATFORM(COCOA)
    RefPtr<NativeImage> nativeImage;
    callOnMainRunLoopAndWait([&] {
        // FIXME: WebGL uploads the native image as is, so the rotation has to be applied in GPU process. Apply the rotation when drawing instead.
        nativeImage = m_videoFrameObjectHeapProxy->getNativeImage(frame, ShouldApplyRotation::Yes);
    });
    return nativeImage;
#else
    return GraphicsContextGL::videoFrameToNativeImage(frame);
#endif
}
#endif

std::optional<size_t> RemoteGraphicsContextGLProxy::estimatedMemoryCost()
{
    if (isContextLost())
        return std::nullopt;
    return m_estimatedMemoryCost;
}

void RemoteGraphicsContextGLProxy::getBufferSubData(GCGLenum target, GCGLintptr offset, std::span<uint8_t> data NOESCAPE)
{
    getBufferSubDataBody(target, offset, WebCore::GCGLLentMutableBytes { data });
}

void RemoteGraphicsContextGLProxy::readPixels(IntRect rect, GCGLenum format, GCGLenum type, std::span<uint8_t> dataStore NOESCAPE, GCGLint alignment, GCGLint rowLength, GCGLboolean packReverseRowOrder)
{
    readPixelsBody(rect, format, type, WebCore::GCGLLentMutableBytes { dataStore }, alignment, rowLength, packReverseRowOrder);
}

void RemoteGraphicsContextGLProxy::multiDrawArraysANGLE(GCGLenum mode, GCGLSpanTuple<const GCGLint, const GCGLsizei> firstsAndCounts)
{
    multiDrawArraysANGLEBody(mode, WebCore::GCGLLentInt32s { firstsAndCounts.span<0>() }, WebCore::GCGLLentInt32s { firstsAndCounts.span<1>() });
}

void RemoteGraphicsContextGLProxy::multiDrawArraysInstancedANGLE(GCGLenum mode, GCGLSpanTuple<const GCGLint, const GCGLsizei, const GCGLsizei> firstsCountsAndInstanceCounts)
{
    multiDrawArraysInstancedANGLEBody(mode, WebCore::GCGLLentInt32s { firstsCountsAndInstanceCounts.span<0>() }, WebCore::GCGLLentInt32s { firstsCountsAndInstanceCounts.span<1>() }, WebCore::GCGLLentInt32s { firstsCountsAndInstanceCounts.span<2>() });
}

void RemoteGraphicsContextGLProxy::multiDrawElementsANGLE(GCGLenum mode, GCGLSpanTuple<const GCGLsizei, const GCGLsizei> countsAndOffsets, GCGLenum type)
{
    multiDrawElementsANGLEBody(mode, WebCore::GCGLLentInt32s { countsAndOffsets.span<0>() }, WebCore::GCGLLentInt32s { countsAndOffsets.span<1>() }, type);
}

void RemoteGraphicsContextGLProxy::multiDrawElementsInstancedANGLE(GCGLenum mode, GCGLSpanTuple<const GCGLsizei, const GCGLsizei, const GCGLsizei> countsOffsetsAndInstanceCounts, GCGLenum type)
{
    multiDrawElementsInstancedANGLEBody(mode, WebCore::GCGLLentInt32s { countsOffsetsAndInstanceCounts.span<0>() }, WebCore::GCGLLentInt32s { countsOffsetsAndInstanceCounts.span<1>() }, WebCore::GCGLLentInt32s { countsOffsetsAndInstanceCounts.span<2>() }, type);
}

void RemoteGraphicsContextGLProxy::multiDrawArraysInstancedBaseInstanceANGLE(GCGLenum mode, GCGLSpanTuple<const GCGLint, const GCGLsizei, const GCGLsizei, const GCGLuint> firstsCountsInstanceCountsAndBaseInstances)
{
    multiDrawArraysInstancedBaseInstanceANGLEBody(mode, WebCore::GCGLLentInt32s { firstsCountsInstanceCountsAndBaseInstances.span<0>() }, WebCore::GCGLLentInt32s { firstsCountsInstanceCountsAndBaseInstances.span<1>() }, WebCore::GCGLLentInt32s { firstsCountsInstanceCountsAndBaseInstances.span<2>() }, WebCore::GCGLLentUInt32s { firstsCountsInstanceCountsAndBaseInstances.span<3>() });
}

void RemoteGraphicsContextGLProxy::multiDrawElementsInstancedBaseVertexBaseInstanceANGLE(GCGLenum mode, GCGLSpanTuple<const GCGLsizei, const GCGLsizei, const GCGLsizei, const GCGLint, const GCGLuint> countsOffsetsInstanceCountsBaseVerticesAndBaseInstances, GCGLenum type)
{
    multiDrawElementsInstancedBaseVertexBaseInstanceANGLEBody(mode, WebCore::GCGLLentInt32s { countsOffsetsInstanceCountsBaseVerticesAndBaseInstances.span<0>() }, WebCore::GCGLLentInt32s { countsOffsetsInstanceCountsBaseVerticesAndBaseInstances.span<1>() }, WebCore::GCGLLentInt32s { countsOffsetsInstanceCountsBaseVerticesAndBaseInstances.span<2>() }, WebCore::GCGLLentInt32s { countsOffsetsInstanceCountsBaseVerticesAndBaseInstances.span<3>() }, WebCore::GCGLLentUInt32s { countsOffsetsInstanceCountsBaseVerticesAndBaseInstances.span<4>() }, type);
}

void RemoteGraphicsContextGLProxy::drawBuffers(std::span<const GCGLenum> bufs NOESCAPE)
{
    drawBuffersBody(WebCore::GCGLLentUInt32s { bufs });
}

void RemoteGraphicsContextGLProxy::drawBuffersEXT(std::span<const GCGLenum> bufs NOESCAPE)
{
    drawBuffersEXTBody(WebCore::GCGLLentUInt32s { bufs });
}

void RemoteGraphicsContextGLProxy::invalidateFramebuffer(GCGLenum target, std::span<const GCGLenum> attachments NOESCAPE)
{
    invalidateFramebufferBody(target, WebCore::GCGLLentUInt32s { attachments });
}

void RemoteGraphicsContextGLProxy::invalidateSubFramebuffer(GCGLenum target, std::span<const GCGLenum> attachments NOESCAPE, GCGLint x, GCGLint y, GCGLsizei width, GCGLsizei height)
{
    invalidateSubFramebufferBody(target, WebCore::GCGLLentUInt32s { attachments }, x, y, width, height);
}

#if ENABLE(WEBXR)
void RemoteGraphicsContextGLProxy::framebufferDiscard(GCGLenum target, std::span<const GCGLenum> attachments)
{
    if (isContextLost())
        return;
    auto sendResult = send(Messages::RemoteGraphicsContextGLCompanion::FramebufferDiscard(target, attachments));
    if (sendResult != IPC::Error::NoError) {
        markContextLost();
        return;
    }
}
#endif

void RemoteGraphicsContextGLProxy::addDebugMessage(GCGLenum type, GCGLenum id, GCGLenum severity, std::span<const char8_t> message)
{
    if (isContextLost())
        return;
    if (m_client)
        m_client->addDebugMessage(type, id, severity, message);
}

bool RemoteGraphicsContextGLProxy::handleMessageToRemovedDestination(IPC::Connection&, IPC::Decoder& decoder)
{
    // Skip messages intended for already removed messageReceiverMap() destinations.
    // These are business as usual. These can happen for example by:
    //  - The object is created and immediately destroyed, before WasCreated was handled.
    //  - A send to GPU process times out, we remove the object. If the GPU process delivers the message at the same
    //    time, it might be in the message delivery callback.
    // When adding new messages to RemoteGraphicsContextGLProxy, add them to this list.
    ASSERT(decoder.messageName() == Messages::RemoteGraphicsContextGLProxy::WasCreated::name()
        || decoder.messageName() == Messages::RemoteGraphicsContextGLProxy::WasLost::name()
        || decoder.messageName() == Messages::RemoteGraphicsContextGLProxy::MemoryCostChanged::name());
    return true;
}

void RemoteGraphicsContextGLProxy::waitUntilInitialized()
{
    if (isContextLost())
        return;
    if (m_didInitialize)
        return;
    if (protect(m_streamConnection)->waitForAndDispatchImmediately<Messages::RemoteGraphicsContextGLProxy::WasCreated>(m_identifier) == IPC::Error::NoError)
        return;
    markContextLost();
}

void RemoteGraphicsContextGLProxy::abandonGpuProcess()
{
    if (!m_streamConnection)
        return;
    protect(m_streamConnection)->invalidate();
    m_streamConnection = nullptr;
    m_gpuProcessConnection = nullptr;
}

void RemoteGraphicsContextGLProxy::disconnectGpuProcessIfNeeded()
{
#if PLATFORM(COCOA)
    m_sharedVideoFrameWriter.disable();
#endif
    if (!m_streamConnection)
        return;
    protect(m_streamConnection)->invalidate();
    m_streamConnection = nullptr;
    ensureOnMainRunLoop([identifier = m_identifier, weakGPUProcessConnection = WTF::move(m_gpuProcessConnection)]() {
        RefPtr gpuProcessConnection = weakGPUProcessConnection.get();
        if (!gpuProcessConnection)
            return;
        gpuProcessConnection->releaseGraphicsContextGL(identifier);
    });
    ASSERT(isContextLost());
}

// FIXME: Remove once the generated senders take their spans as not escaping and Swift can call them from a Span safely.
namespace RemoteGraphicsContextGLProxySpanSenders {

bool sendMultiDrawArraysANGLE(IPC::StreamClientConnection& connection, RemoteGraphicsContextGLIdentifier identifier, GCGLenum mode, std::span<const GCGLint> firsts NOESCAPE, std::span<const GCGLsizei> counts NOESCAPE)
{
    return connection.send(Messages::RemoteGraphicsContextGL::MultiDrawArraysANGLE(mode, firsts, counts), identifier) == IPC::Error::NoError;
}

bool sendMultiDrawArraysInstancedANGLE(IPC::StreamClientConnection& connection, RemoteGraphicsContextGLIdentifier identifier, GCGLenum mode, std::span<const GCGLint> firsts NOESCAPE, std::span<const GCGLsizei> counts NOESCAPE, std::span<const GCGLsizei> instanceCounts NOESCAPE)
{
    return connection.send(Messages::RemoteGraphicsContextGL::MultiDrawArraysInstancedANGLE(mode, firsts, counts, instanceCounts), identifier) == IPC::Error::NoError;
}

bool sendMultiDrawElementsANGLE(IPC::StreamClientConnection& connection, RemoteGraphicsContextGLIdentifier identifier, GCGLenum mode, std::span<const GCGLsizei> counts NOESCAPE, std::span<const GCGLsizei> offsets NOESCAPE, GCGLenum type)
{
    return connection.send(Messages::RemoteGraphicsContextGL::MultiDrawElementsANGLE(mode, counts, offsets, type), identifier) == IPC::Error::NoError;
}

bool sendMultiDrawElementsInstancedANGLE(IPC::StreamClientConnection& connection, RemoteGraphicsContextGLIdentifier identifier, GCGLenum mode, std::span<const GCGLsizei> counts NOESCAPE, std::span<const GCGLsizei> offsets NOESCAPE, std::span<const GCGLsizei> instanceCounts NOESCAPE, GCGLenum type)
{
    return connection.send(Messages::RemoteGraphicsContextGL::MultiDrawElementsInstancedANGLE(mode, counts, offsets, instanceCounts, type), identifier) == IPC::Error::NoError;
}

bool sendMultiDrawArraysInstancedBaseInstanceANGLE(IPC::StreamClientConnection& connection, RemoteGraphicsContextGLIdentifier identifier, GCGLenum mode, std::span<const GCGLint> firsts NOESCAPE, std::span<const GCGLsizei> counts NOESCAPE, std::span<const GCGLsizei> instanceCounts NOESCAPE, std::span<const GCGLuint> baseInstances NOESCAPE)
{
    return connection.send(Messages::RemoteGraphicsContextGL::MultiDrawArraysInstancedBaseInstanceANGLE(mode, firsts, counts, instanceCounts, baseInstances), identifier) == IPC::Error::NoError;
}

bool sendMultiDrawElementsInstancedBaseVertexBaseInstanceANGLE(IPC::StreamClientConnection& connection, RemoteGraphicsContextGLIdentifier identifier, GCGLenum mode, std::span<const GCGLsizei> counts NOESCAPE, std::span<const GCGLsizei> offsets NOESCAPE, std::span<const GCGLsizei> instanceCounts NOESCAPE, std::span<const GCGLint> baseVertices NOESCAPE, std::span<const GCGLuint> baseInstances NOESCAPE, GCGLenum type)
{
    return connection.send(Messages::RemoteGraphicsContextGL::MultiDrawElementsInstancedBaseVertexBaseInstanceANGLE(mode, counts, offsets, instanceCounts, baseVertices, baseInstances, type), identifier) == IPC::Error::NoError;
}

bool sendDrawBuffers(IPC::StreamClientConnection& connection, RemoteGraphicsContextGLIdentifier identifier, std::span<const GCGLenum> bufs NOESCAPE)
{
    return connection.send(Messages::RemoteGraphicsContextGL::DrawBuffers(bufs), identifier) == IPC::Error::NoError;
}

bool sendDrawBuffersEXT(IPC::StreamClientConnection& connection, RemoteGraphicsContextGLIdentifier identifier, std::span<const GCGLenum> bufs NOESCAPE)
{
    return connection.send(Messages::RemoteGraphicsContextGL::DrawBuffersEXT(bufs), identifier) == IPC::Error::NoError;
}

bool sendInvalidateFramebuffer(IPC::StreamClientConnection& connection, RemoteGraphicsContextGLIdentifier identifier, GCGLenum target, std::span<const GCGLenum> attachments NOESCAPE)
{
    return connection.send(Messages::RemoteGraphicsContextGL::InvalidateFramebuffer(target, attachments), identifier) == IPC::Error::NoError;
}

bool sendInvalidateSubFramebuffer(IPC::StreamClientConnection& connection, RemoteGraphicsContextGLIdentifier identifier, GCGLenum target, std::span<const GCGLenum> attachments NOESCAPE, GCGLint x, GCGLint y, GCGLsizei width, GCGLsizei height)
{
    return connection.send(Messages::RemoteGraphicsContextGL::InvalidateSubFramebuffer(target, attachments, x, y, width, height), identifier) == IPC::Error::NoError;
}

GetBufferSubDataInlineResult sendGetBufferSubDataInline(IPC::StreamClientConnection& connection, RemoteGraphicsContextGLIdentifier identifier, GCGLenum target, uint64_t offset, std::span<uint8_t> data NOESCAPE, size_t dataOffset, size_t dataSize)
{
    auto sendResult = connection.sendSync(Messages::RemoteGraphicsContextGLCompanion::GetBufferSubDataInline(target, offset, dataSize), identifier);
    if (!sendResult.succeeded())
        return { };
    auto [inlineBuffer] = sendResult.takeReply();
    if (inlineBuffer.empty())
        return { true, false };
    RELEASE_ASSERT(dataSize == inlineBuffer.size());
    std::ranges::copy(inlineBuffer, data.subspan(dataOffset, dataSize).begin());
    return { true, true };
}

bool sendReadPixelsInline(IPC::StreamClientConnection& connection, RemoteGraphicsContextGLIdentifier identifier, const IntRect& rect, GCGLenum format, GCGLenum type, bool packReverseRowOrder, unsigned bytesPerGroup, std::span<uint8_t> data NOESCAPE, size_t dataOffset, unsigned dataRowBytes)
{
    auto sendResult = connection.sendSync(Messages::RemoteGraphicsContextGLCompanion::ReadPixelsInline(rect, format, type, packReverseRowOrder), identifier);
    if (!sendResult.succeeded())
        return false;
    auto [readArea, inlineReply] = sendResult.takeReply();
    if (readArea && !readArea->isEmpty())
        WebCore::copyRows(rect.width() * bytesPerGroup, inlineReply, dataRowBytes, data.subspan(dataOffset), readArea->height(), readArea->width() * bytesPerGroup);
    return true;
}

void copyRowsFromSharedMemory(const SharedMemory& source, unsigned sourceRowBytes, std::span<uint8_t> data NOESCAPE, size_t dataOffset, unsigned dataRowBytes, unsigned rows, unsigned rowBytes)
{
    WebCore::copyRows(sourceRowBytes, source.span(), dataRowBytes, data.subspan(dataOffset), rows, rowBytes);
}

} // namespace RemoteGraphicsContextGLProxySpanSenders

} // namespace WebKit

#endif
