/*
 * Copyright (C) 2026 Apple Inc. All rights reserved.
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

#pragma once

#if ENABLE(WEBGL) && PLATFORM(COCOA)

#include <WebCore/GraphicsLayer.h>
#include <WebCore/GraphicsLayerContentsDisplayDelegate.h>
#include <WebCore/IOSurface.h>
#include <WebCore/PlatformCALayerDelegatedContents.h>
#include <wtf/Condition.h>
#include <wtf/Lock.h>
#include <wtf/Noncopyable.h>
#include <wtf/TZoneMalloc.h>

// The display delegate of an in-process WebGL context (WebProcessGraphicsContextGLCocoa.mm), declared here so that
// its Swift implementation of the members below, and the context's calls of setDisplayBuffer, can name it.

namespace WebCore {

// Signalled when the frame of the display buffer has finished rendering.
class DisplayBufferFence final : public PlatformCALayerDelegatedContentsFence {
    WTF_MAKE_TZONE_ALLOCATED(DisplayBufferFence);
    WTF_MAKE_NONCOPYABLE(DisplayBufferFence);
public:
    static RefPtr<DisplayBufferFence> create()
    {
        return adoptRef(new DisplayBufferFence);
    }

    bool waitFor(Seconds timeout) final;
    void signalAll();

private:
    DisplayBufferFence() = default;
    Lock m_lock;
    bool m_isSet WTF_GUARDED_BY_LOCK(m_lock) { false };
    Condition m_condition;
};

class DisplayBufferDisplayDelegate final : public GraphicsLayerContentsDisplayDelegate {
public:
    NODELETE static Ref<DisplayBufferDisplayDelegate> create(bool isOpaque)
    {
        return adoptRef(*new DisplayBufferDisplayDelegate(isOpaque));
    }

    // GraphicsLayerContentsDisplayDelegate overrides.
    void prepareToDelegateDisplay(PlatformCALayer&) final;
    void display(PlatformCALayer&) final;
    GraphicsLayer::CompositingCoordinatesOrientation orientation() const final;

    void setDisplayBuffer(IOSurfaceRef, RefPtr<DisplayBufferFence>);

private:
    DisplayBufferDisplayDelegate(bool isOpaque)
        : m_isOpaque(isOpaque)
    {
    }

    std::unique_ptr<IOSurface> m_displayBuffer;
    RefPtr<DisplayBufferFence> m_finishedFence;
    const bool m_isOpaque;
};

} // namespace WebCore

#endif // ENABLE(WEBGL) && PLATFORM(COCOA)
