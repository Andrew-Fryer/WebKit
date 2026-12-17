/*
 * Copyright (C) 2022, 2026 Apple Inc. All rights reserved.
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
#include "SharedVideoFrame.h"

#if ENABLE(GPU_PROCESS) && PLATFORM(COCOA) && ENABLE(VIDEO)

#include "Logging.h"
#include "RemoteVideoFrameObjectHeap.h"
#include "RemoteVideoFrameProxy.h"
#include "SharedVideoFrameImplBridge.h"
#include "WebKit-Swift.h"
#include <WebCore/CMUtilities.h>
#include <WebCore/CVUtilities.h>
#include <WebCore/IOSurface.h>
#include <WebCore/SharedVideoFrameInfo.h>
#include <WebCore/VideoFrameCV.h>
#include <WebCore/VideoFrameLibWebRTC.h>
#include <array>
#include <new>
#include <wtf/Scope.h>
#include <wtf/TZoneMallocInlines.h>

#if USE(LIBWEBRTC)

WTF_IGNORE_WARNINGS_IN_THIRD_PARTY_CODE_BEGIN
#include <webrtc/webkit_sdk/WebKit/WebKitUtilities.h>
WTF_IGNORE_WARNINGS_IN_THIRD_PARTY_CODE_END

#endif

#include <pal/cf/CoreMediaSoftLink.h>
#include <WebCore/CoreVideoSoftLink.h>

namespace WebKit {
using namespace WebCore;

// The protocol state and decisions are in SharedVideoFrameImpl.swift.

static_assert(sizeof(SharedVideoFrameWriterImpl) == sizeof(void*) && alignof(SharedVideoFrameWriterImpl) == alignof(void*));
static_assert(sizeof(SharedVideoFrameSource) == sizeof(void*) && alignof(SharedVideoFrameSource) == alignof(void*));

// Swift traps when it passes a span with a null base back to C++, so empty storage is handed over with a valid one.
static std::span<uint8_t> spanWithNonNullBase(std::span<uint8_t> bytes)
{
    static std::array<uint8_t, 1> emptyBytes { };
    return bytes.data() ? bytes : std::span { emptyBytes }.first(0);
}

SharedVideoFrameWriterContext::SharedVideoFrameWriterContext(SharedVideoFrameWriter& writer, const Function<void(IPC::Semaphore&)>& newSemaphoreCallback, const Function<void(SharedMemory::Handle&&)>& newMemoryCallback)
    : m_writer(writer)
    , m_newSemaphoreCallback(newSemaphoreCallback)
    , m_newMemoryCallback(newMemoryCallback)
{
}

void SharedVideoFrameWriterContext::sendSemaphore() const
{
    m_newSemaphoreCallback(m_writer.m_semaphore.get());
}

bool SharedVideoFrameWriterContext::waitForSemaphore() const
{
    return m_writer.m_semaphore->waitFor(SharedVideoFrameWriter::defaultTimeout);
}

void SharedVideoFrameWriterContext::signalSemaphore() const
{
    m_writer.m_semaphore->signal();
}

bool SharedVideoFrameWriterContext::hasStorage() const
{
    return !!m_writer.m_storage;
}

size_t SharedVideoFrameWriterContext::storageSize() const
{
    RefPtr storage = m_writer.m_storage;
    return storage ? storage->size() : 0;
}

bool SharedVideoFrameWriterContext::allocateStorage(size_t size)
{
    if (m_writer.m_storage)
        m_writer.m_retiredStorage.append(m_writer.m_storage.releaseNonNull());

    RefPtr storage = SharedMemory::allocate(size);
    m_writer.m_storage = storage;
    if (!storage)
        return false;

    auto handle = storage->createHandle(SharedMemory::Protection::ReadOnly);
    if (!handle)
        return false;

    m_newMemoryCallback(WTF::move(*handle));
    return true;
}

std::span<uint8_t> SharedVideoFrameWriterContext::storageBytes()
{
    return spanWithNonNullBase(m_writer.m_storage->mutableSpan());
}

RetainPtr<CVPixelBufferRef> SharedVideoFrameWriterContext::convertCompressedPixelBuffer(CVPixelBufferRef pixelBuffer) const
{
    auto& conformer = m_writer.m_compressedPixelBufferConformer;
    if (!conformer)
        conformer = makeUnique<WebCore::PixelBufferConformerCV>(kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange);
    return conformer->convert(pixelBuffer);
}

CVPixelBufferRef convertCompressedSharedVideoFramePixelBuffer(SharedVideoFrameWriterContext& context, CVPixelBufferRef pixelBuffer)
{
    return context.convertCompressedPixelBuffer(pixelBuffer).leakRef();
}

WTF_MAKE_TZONE_ALLOCATED_IMPL(SharedVideoFrameWriter);

SharedVideoFrameWriter::SharedVideoFrameWriter()
    : m_semaphore(makeUniqueRef<IPC::Semaphore>())
{
    new (m_impl) SharedVideoFrameWriterImpl(SharedVideoFrameWriterImpl::init());
}

// Moving a Swift reference copies it, so the moved-from writer gets a new Impl rather than sharing the moved one.
SharedVideoFrameWriter::SharedVideoFrameWriter(SharedVideoFrameWriter&& other)
    : m_semaphore(WTF::move(other.m_semaphore))
    , m_storage(WTF::move(other.m_storage))
    , m_compressedPixelBufferConformer(WTF::move(other.m_compressedPixelBufferConformer))
{
    new (m_impl) SharedVideoFrameWriterImpl(other.swiftImpl());
    other.swiftImpl() = SharedVideoFrameWriterImpl::init();
}

SharedVideoFrameWriter& SharedVideoFrameWriter::operator=(SharedVideoFrameWriter&& other)
{
    if (this == &other)
        return *this;
    m_semaphore = WTF::move(other.m_semaphore);
    m_storage = WTF::move(other.m_storage);
    m_compressedPixelBufferConformer = WTF::move(other.m_compressedPixelBufferConformer);
    swiftImpl() = other.swiftImpl();
    other.swiftImpl() = SharedVideoFrameWriterImpl::init();
    return *this;
}

SharedVideoFrameWriter::~SharedVideoFrameWriter()
{
    std::destroy_at(&swiftImpl());
}

SharedVideoFrameWriterImpl& SharedVideoFrameWriter::swiftImpl()
{
    return *std::launder(reinterpret_cast<SharedVideoFrameWriterImpl*>(m_impl));
}

std::optional<SharedVideoFrame> SharedVideoFrameWriter::write(const VideoFrame& frame, const IPC::Connection& connection, NOESCAPE const Function<void(IPC::Semaphore&)>& newSemaphoreCallback, NOESCAPE const Function<void(SharedMemory::Handle&&)>& newMemoryCallback)
{
    auto buffer = writeBuffer(frame, connection, newSemaphoreCallback, newMemoryCallback);
    if (!buffer)
        return { };
    return SharedVideoFrame { frame.presentationTime(), frame.isMirrored(), frame.rotation(), frame.colorSpace(), frame.shouldIgnoreAlpha(), WTF::move(*buffer) };
}

std::optional<SharedVideoFrame::Buffer> SharedVideoFrameWriter::writeBuffer(const VideoFrame& frame, const IPC::Connection& connection, NOESCAPE const Function<void(IPC::Semaphore&)>& newSemaphoreCallback, NOESCAPE const Function<void(SharedMemory::Handle&&)>& newMemoryCallback)
{
    if (auto* frameProxy = dynamicDowncast<RemoteVideoFrameProxy>(frame)) {
        // The frames of another GPU process are not in the GPU process of `connection`.
        auto reference = frameProxy->newReadReference(connection);
        if (!reference)
            return { };
        return WTF::move(*reference);
    }

#if USE(LIBWEBRTC)
    if (RefPtr webrtcFrame = dynamicDowncast<VideoFrameLibWebRTC>(frame)) {
        auto buffer = webrtcFrame->buffer();
        if (buffer->type() == webrtc::VideoFrameBuffer::Type::kI420 || buffer->type() == webrtc::VideoFrameBuffer::Type::kI010)
            return writeBuffer(*buffer, webrtcFrame->colorSpace().fullRange.value_or(false), newSemaphoreCallback, newMemoryCallback);
    }
#endif

    return writeBuffer(protect(frame.pixelBuffer()).get(), newSemaphoreCallback, newMemoryCallback);
}

std::optional<SharedVideoFrame::Buffer> SharedVideoFrameWriter::writeBuffer(CVPixelBufferRef pixelBuffer, NOESCAPE const Function<void(IPC::Semaphore&)>& newSemaphoreCallback, NOESCAPE const Function<void(SharedMemory::Handle&&)>& newMemoryCallback, bool canUseIOSurface)
{
    if (!pixelBuffer)
        return { };

    if (canUseIOSurface) {
        if (RetainPtr surface = CVPixelBufferGetIOSurface(pixelBuffer))
            return MachSendRight::adopt(IOSurfaceCreateMachPort(surface.get()));
    }

    auto releaseRetiredStorage = makeScopeExit([this] { m_retiredStorage.clear(); });
    SharedVideoFrameWriterContext context { *this, newSemaphoreCallback, newMemoryCallback };
    if (!swiftImpl().writePixelBuffer(pixelBuffer, context))
        return { };
    return nullptr;
}

#if USE(LIBWEBRTC)
std::optional<SharedVideoFrame::Buffer> SharedVideoFrameWriter::writeBuffer(const webrtc::VideoFrame& frame, const IPC::Connection& connection, NOESCAPE const Function<void(IPC::Semaphore&)>& newSemaphoreCallback, NOESCAPE const Function<void(SharedMemory::Handle&&)>& newMemoryCallback)
{
    if (auto* provider = webrtc::videoFrameBufferProvider(frame))
        return writeBuffer(*static_cast<VideoFrame*>(provider), connection, newSemaphoreCallback, newMemoryCallback);

    if (auto pixelBuffer = adoptCF(webrtc::copyPixelBufferForFrame(frame)))
        return writeBuffer(pixelBuffer.get(), newSemaphoreCallback, newMemoryCallback);

    auto colorSpace = frame.color_space();
    bool isFullRange = colorSpace && colorSpace->range() == webrtc::ColorSpace::RangeID::kFull;
    return writeBuffer(*frame.video_frame_buffer(), isFullRange, newSemaphoreCallback, newMemoryCallback);
}

std::optional<SharedVideoFrame::Buffer> SharedVideoFrameWriter::writeBuffer(webrtc::VideoFrameBuffer& frameBuffer, bool isFullRange, NOESCAPE const Function<void(IPC::Semaphore&)>& newSemaphoreCallback, NOESCAPE const Function<void(SharedMemory::Handle&&)>& newMemoryCallback)
{
    auto releaseRetiredStorage = makeScopeExit([this] { m_retiredStorage.clear(); });
    SharedVideoFrameWriterContext context { *this, newSemaphoreCallback, newMemoryCallback };
    auto info = SharedVideoFrameInfo::fromVideoFrameBuffer(frameBuffer, isFullRange);
    if (!swiftImpl().prepareWriting(info, context) || !info.writeVideoFrameBuffer(frameBuffer, m_storage->mutableSpan())) {
        swiftImpl().signalInCaseOfError(context);
        return { };
    }
    return nullptr;
}
#endif

void SharedVideoFrameWriter::disable()
{
    swiftImpl().disable();
    m_semaphore->signal();
}

bool SharedVideoFrameWriter::isDisabled()
{
    return swiftImpl().isDisabled();
}

void attachSharedVideoFrameColorSpace(CVPixelBufferRef pixelBuffer, SharedVideoFrameColorSpace colorSpace)
{
    PlatformVideoColorSpace platformColorSpace;
    if (colorSpace.hasPrimaries)
        platformColorSpace.primaries = colorSpace.primaries;
    if (colorSpace.hasTransfer)
        platformColorSpace.transfer = colorSpace.transfer;
    if (colorSpace.hasMatrix)
        platformColorSpace.matrix = colorSpace.matrix;
    if (colorSpace.hasChromaLocation)
        platformColorSpace.chromaLocation = colorSpace.chromaLocation;
    attachColorSpaceToPixelBuffer(platformColorSpace, pixelBuffer);
}

CVPixelBufferPoolRef createSharedVideoFrameBufferPool(uint32_t width, uint32_t height, OSType pixelFormat)
{
    auto result = createIOSurfaceCVPixelBufferPool(width, height, pixelFormat);
    if (!result)
        return nullptr;
    return result->leakRef();
}

CVPixelBufferRef createSharedVideoFramePixelBuffer(mach_port_t port)
{
    auto surface = WebCore::IOSurface::createFromSendRight(MachSendRight::create(port));
    if (!surface) {
        RELEASE_LOG_ERROR(WebRTC, "SharedVideoFrameReader::readBuffer no surface");
        return nullptr;
    }
    return WebCore::createCVPixelBuffer(protect(surface->surface()).get()).value_or(nullptr).leakRef();
}

CVPixelBufferRef createSharedVideoFrameBlackPixelBuffer(int32_t width, int32_t height, bool shouldUseIOSurface)
{
    return WebCore::createBlackPixelBuffer(width, height, shouldUseIOSurface).leakRef();
}

SharedVideoFrameWriterForSwift* SharedVideoFrameWriterForSwift::create()
{
    return &adoptRef(*new SharedVideoFrameWriterForSwift).leakRef();
}

bool SharedVideoFrameWriterForSwift::writeToSharedMemory(CVPixelBufferRef pixelBuffer, const SharedVideoFrameSemaphoreFunction& newSemaphore, const SharedVideoFrameMemoryFunction& newMemory)
{
    Locker locker { m_lock };
    return !!m_writer.writeBuffer(pixelBuffer, [&](auto& semaphore) {
        auto sendRight = semaphore.createSendRight();
        newSemaphore(sendRight.sendRight());
    }, [&](SharedMemory::Handle&& handle) {
        auto size = handle.size();
        auto sendRight = handle.releaseHandle();
        newMemory(sendRight.sendRight(), size);
    }, false);
}

WTF_MAKE_TZONE_ALLOCATED_IMPL(SharedVideoFrameReader);

SharedVideoFrameReader::SharedVideoFrameReader(RefPtr<RemoteVideoFrameObjectHeap>&& objectHeap, const ProcessIdentity& resourceOwner, UseIOSurfaceBufferPool useIOSurfaceBufferPool)
{
    new (m_impl) SharedVideoFrameSource(SharedVideoFrameSource::init(objectHeap.get(), resourceOwner, !!resourceOwner, useIOSurfaceBufferPool == UseIOSurfaceBufferPool::Yes));
}

SharedVideoFrameReader::SharedVideoFrameReader()
    : SharedVideoFrameReader(nullptr, { }, UseIOSurfaceBufferPool::No)
{
}

SharedVideoFrameReader::~SharedVideoFrameReader()
{
    std::destroy_at(&swiftSource());
}

SharedVideoFrameSource& SharedVideoFrameReader::swiftSource()
{
    return *std::launder(reinterpret_cast<SharedVideoFrameSource*>(m_impl));
}

void SharedVideoFrameReader::setSemaphore(IPC::Semaphore&& semaphore)
{
    auto sendRight = semaphore.createSendRight();
    swiftSource().setSemaphore(sendRight.sendRight());
}

bool SharedVideoFrameReader::setSharedMemory(SharedMemory::Handle&& handle)
{
    auto size = handle.size();
    auto sendRight = handle.releaseHandle();
    return swiftSource().setSharedMemory(sendRight.sendRight(), size);
}

static SharedVideoFrameBufferTag bufferTag(const SharedVideoFrame::Buffer& buffer)
{
    return WTF::switchOn(buffer, [](std::nullptr_t) {
        return SharedVideoFrameBufferTag { };
    }, [](const RemoteVideoFrameReadReference& reference) {
        return SharedVideoFrameBufferTag { .kind = SharedVideoFrameBufferKind::HeapReference, .identifier = reference.identifier().toUInt64(), .version = reference.version() };
    }, [](const MachSendRight& sendRight) {
        return SharedVideoFrameBufferTag { .kind = SharedVideoFrameBufferKind::IOSurface, .port = sendRight.sendRight() };
    }, [](IntSize size) {
        return SharedVideoFrameBufferTag { .kind = SharedVideoFrameBufferKind::BlackFrame, .width = size.width(), .height = size.height() };
    });
}

SharedVideoFrameBufferTag SharedVideoFrame::bufferTag() const
{
    return WebKit::bufferTag(buffer);
}

RetainPtr<CVPixelBufferRef> SharedVideoFrameReader::readBuffer(SharedVideoFrame::Buffer&& buffer)
{
    // The send right of an IOSurface stays in `buffer` until the read returns.
    return adoptCF(swiftSource().readBuffer(bufferTag(buffer)));
}

RefPtr<VideoFrame> SharedVideoFrameReader::read(SharedVideoFrame&& sharedVideoFrame)
{
    auto pixelBuffer = readBuffer(WTF::move(sharedVideoFrame.buffer));
    if (!pixelBuffer)
        return nullptr;

    return VideoFrameCV::create(sharedVideoFrame.time, sharedVideoFrame.mirrored, sharedVideoFrame.rotation, WTF::move(pixelBuffer), WTF::move(sharedVideoFrame.colorSpace), sharedVideoFrame.shouldIgnoreAlpha ? VideoFrameCV::ShouldIgnoreAlpha::Yes : VideoFrameCV::ShouldIgnoreAlpha::No);
}

}

#endif
