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

#pragma once

#if ENABLE(GPU_PROCESS)

#if ENABLE(GPU_PROCESS_CG_RENDERER_SWIFT) && !ENABLE(RE_DYNAMIC_CONTENT_SCALING)

// With the CG renderer in Swift, a layer's image buffer set is RemoteImageBufferSet.swift.

#include "PrepareBackingStoreBuffersData.h"
#include "RemoteImageBufferSetConfiguration.h"
#include "RenderingUpdateID.h"
#include <wtf/Forward.h>
#include <wtf/RetainPtr.h>
#include <wtf/Vector.h>

#if HAVE(IOSURFACE)
#include <IOSurface/IOSurfaceRef.h>
#endif

namespace IPC {
template<typename> class CxxDecodedArgument;
class SwiftReplyEncoder;
}

namespace WebCore {
class ImageBuffer;
}

namespace WebKit {

// The reply to a set's EndPrepareForDisplay, for RemoteImageBufferSet.swift: the front buffer's backend handle is a C++ variant.
void encodeImageBufferSetEndPrepareForDisplayReply(IPC::SwiftReplyEncoder&, IPC::CxxDecodedArgument<RenderingUpdateID>&, WebCore::ImageBuffer* WTF_NULLABLE frontBuffer, WebCore::ImageBuffer* WTF_NULLABLE backBuffer, WebCore::ImageBuffer* WTF_NULLABLE secondaryBackBuffer);

#if HAVE(IOSURFACE)
// What another process reads of a set's front buffer: the IOSurface, null where the buffer is already mapped there (its
// identifier is among the buffers it has mapped) or can't be shared, and the buffer's identifier, which is 0 where there is no
// buffer to read.
struct ImageBufferSetExternalReadResult {
    RetainPtr<IOSurfaceRef> surface;
    uint64_t bufferIdentifier { 0 };
    bool isBusy { false };
};

// The front buffer of a set that is not preparing it for display, as RemoteImageBufferSet::frontBufferSurfaceForExternalRead()
// gives it.
ImageBufferSetExternalReadResult frontBufferSurfaceForExternalRead(WebCore::ImageBuffer& frontBuffer, const Vector<uint64_t>& alreadyMappedBuffers);
#endif

} // namespace WebKit

#else

#include "IPCEvent.h"
#include <wtf/SwiftBridging.h>
#include "ImageBufferSetIdentifier.h"
#include "PrepareBackingStoreBuffersData.h"
#include "RemoteGraphicsContextIdentifier.h"
#include "RemoteImageBufferSetConfiguration.h"
#include "RenderingUpdateID.h"
#include "ScopedActiveMessageReceiveQueue.h"
#include "StreamConnectionWorkQueue.h"
#include "StreamMessageReceiver.h"
#include <WebCore/ImageBuffer.h>
#include <wtf/RetainPtr.h>

#if HAVE(IOSURFACE)
#include <IOSurface/IOSurfaceRef.h>
#include <wtf/MachSendRight.h>
#endif
#if ENABLE(RE_DYNAMIC_CONTENT_SCALING)
#include <WebCore/DynamicContentScalingDisplayList.h>
#endif

namespace WebKit {

class RemoteImageBufferGraphicsContext;
class RemoteRenderingBackend;

class RemoteImageBufferSet : public IPC::StreamMessageReceiver {
public:
    static Ref<RemoteImageBufferSet> create(ImageBufferSetIdentifier, RemoteGraphicsContextIdentifier, RemoteRenderingBackend&);
    ~RemoteImageBufferSet();
    void stopListeningForIPC();

    // Ensures frontBuffer is valid, either by swapping an existing back
    // buffer, or allocating a new one.
    SwapBuffersDisplayRequirement ensureBufferForDisplay(ImageBufferSetPrepareBufferForDisplayInputData& inputData, bool isSync)
    {
        auto displayRequirement = SwapBuffersDisplayRequirement::NeedsNormalDisplay;
        ensureBufferForDisplay(inputData, displayRequirement, isSync);
        return displayRequirement;
    }

    // Initializes the contents of the new front buffer using the previous
    // frames (if applicable), clips to the dirty region, and clears the pixels
    // to be drawn (unless drawing will be opaque).
    void prepareBufferForDisplay(const WebCore::Region& dirtyRegion, bool requiresClearedPixels);

    bool makeBuffersVolatile(OptionSet<BufferInSetType> requestedBuffers, OptionSet<BufferInSetType>& volatileBuffers, bool forcePurge);

    bool isPreparingForDisplay() const { return m_context.get(); }

#if HAVE(IOSURFACE)
    struct ExternalReadResult {
        RetainPtr<IOSurfaceRef> surface;
        uint64_t bufferIdentifier { 0 };
        bool isBusy { false };
    };
    ExternalReadResult frontBufferSurfaceForExternalRead(const Vector<uint64_t>& alreadyMappedBuffers);
#endif

#ifdef __swift__
    // FIXME: rdar://165684636 means we have to define these at this level of the type hierarchy.
    SWIFT_UNSAFE void ref() const { IPC::StreamMessageReceiver::ref(); }
    SWIFT_UNSAFE void deref() const { IPC::StreamMessageReceiver::deref(); }
#endif

private:
    RemoteImageBufferSet(ImageBufferSetIdentifier, RemoteGraphicsContextIdentifier, RemoteRenderingBackend&);

    void startListeningForIPC();
    NODELETE IPC::StreamConnectionWorkQueue& workQueue() const;

#if HAVE(IOSURFACE)
    struct ExternalReadSendRight {
        std::optional<MachSendRight> sendRight;
        uint64_t bufferIdentifier { 0 };
        bool isBusy { false };
    };
    ExternalReadSendRight frontBufferSendRightForExternalRead(const Vector<uint64_t>& alreadyMappedBuffers);
#endif

    void ensureBufferForDisplay(ImageBufferSetPrepareBufferForDisplayInputData&, SwapBuffersDisplayRequirement&, bool isSync);

    // Tries to swap one of the existing back buffers to the new front buffer, if any are
    // not currently in-use.
    SwapBuffersDisplayRequirement swapBuffersForDisplay(bool hasEmptyDirtyRegion, bool supportsPartialRepaint);

    // IPC::StreamMessageReceiver
    void didReceiveStreamMessage(IPC::StreamServerConnection&, IPC::Decoder&) final;

    // Messages
    void updateConfiguration(const RemoteImageBufferSetConfiguration&);
    void endPrepareForDisplay(RenderingUpdateID, CompletionHandler<void(ImageBufferSetPrepareBufferForDisplayOutputData, RenderingUpdateID)>&&);
    void submitDrawingCommands();

#if ENABLE(RE_DYNAMIC_CONTENT_SCALING)
    void dynamicContentScalingDisplayList(CompletionHandler<void(std::optional<WebCore::DynamicContentScalingDisplayList>&&)>&&);
    WebCore::DynamicContentScalingResourceCache ensureDynamicContentScalingResourceCache();
#endif

#if ENABLE(MODEL_PROCESS) && ENABLE(SPATIAL_PORTAL)
    void frontBufferForExternalRead(CompletionHandler<void(std::optional<MachSendRight>&&)>&&);
#endif

    bool isOpaque() const
    {
        return pixelFormatIsOpaque(m_configuration.bufferFormat.pixelFormat);
    }

    const ImageBufferSetIdentifier m_identifier;
    const RemoteGraphicsContextIdentifier m_contextIdentifier;
    const Ref<RemoteRenderingBackend> m_renderingBackend;
    RefPtr<WebCore::ImageBuffer> m_frontBuffer;
    RefPtr<WebCore::ImageBuffer> m_backBuffer;
    RefPtr<WebCore::ImageBuffer> m_secondaryBackBuffer;
    std::optional<WebCore::IntRect> m_previouslyPaintedRect;
    bool m_frontBufferIsCleared { false };
    RemoteImageBufferSetConfiguration m_configuration;
    IPC::ScopedActiveMessageReceiveQueue<RemoteImageBufferGraphicsContext> m_context;

#if ENABLE(RE_DYNAMIC_CONTENT_SCALING)
    WebCore::DynamicContentScalingResourceCache m_dynamicContentScalingResourceCache;
#endif
} DERIVED_CLASS_SWIFT_SHARED_REFERENCE(.ref, .deref);

// RemoteRenderingBackend.swift keeps the sets with dynamic content scaling too.
using RefRemoteImageBufferSet = Ref<RemoteImageBufferSet>;


} // namespace WebKit

#endif // ENABLE(GPU_PROCESS_CG_RENDERER_SWIFT) && !ENABLE(RE_DYNAMIC_CONTENT_SCALING)

#endif // ENABLE(GPU_PROCESS)
