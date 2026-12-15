
/*
 * Copyright (C) 2009-2025 Apple Inc. All rights reserved.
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

#import "config.h"

#if ENABLE(WEBGL)
#import "WebProcessGraphicsContextGLCocoa.h"

#import "DisplayBufferDisplayDelegate.h"
#import "GraphicsContextGLCocoa.h" // NOLINT
#import "GraphicsLayer.h"
#import "GraphicsLayerContentsDisplayDelegate.h"
#import "PlatformCALayer.h"
#import "PlatformCALayerDelegatedContents.h"
#import "ProcessIdentity.h"
#import <wtf/Condition.h>
#import <wtf/Lock.h>
#import <wtf/Noncopyable.h>
#include <wtf/TZoneMallocInlines.h>

namespace WebCore {

WTF_MAKE_TZONE_ALLOCATED_IMPL(DisplayBufferFence);

bool DisplayBufferFence::waitFor(Seconds timeout)
{
    Locker locker { m_lock };
    auto absoluteTime = MonotonicTime::timePointFromNow(timeout);
    return m_condition.waitUntil(m_lock, absoluteTime, [&] {
        assertIsHeld(m_lock);
        return m_isSet;
    });
}

void DisplayBufferFence::signalAll()
{
    Locker locker { m_lock };
    if (m_isSet)
        return;
    m_isSet = true;
    m_condition.notifyAll();
}

void DisplayBufferDisplayDelegate::prepareToDelegateDisplay(PlatformCALayer& layer)
{
    layer.setOpaque(m_isOpaque);
}

void DisplayBufferDisplayDelegate::display(PlatformCALayer& layer)
{
    if (m_displayBuffer)
        layer.setDelegatedContents({ *m_displayBuffer, m_finishedFence });
    else
        layer.clearContents();
}

void DisplayBufferDisplayDelegate::setDisplayBuffer(IOSurfaceRef displayBuffer, RefPtr<DisplayBufferFence> finishedFence)
{
    if (!displayBuffer) {
        m_finishedFence = nullptr;
        m_displayBuffer.reset();
        return;
    }
    if (m_displayBuffer && displayBuffer == m_displayBuffer->surface())
        return;
    m_displayBuffer = IOSurface::createFromSurface(protect(displayBuffer).get(), { });
    m_finishedFence = WTF::move(finishedFence);
}

WTF_MAKE_TZONE_ALLOCATED_IMPL(WebProcessGraphicsContextGLCocoa);

WebProcessGraphicsContextGLCocoa::WebProcessGraphicsContextGLCocoa(GraphicsContextGLAttributes&& attributes)
    : GraphicsContextGLCocoa(WTF::move(attributes), { })
    , m_layerContentsDisplayDelegate(DisplayBufferDisplayDelegate::create(!attributes.alpha))
{
}

WebProcessGraphicsContextGLCocoa::~WebProcessGraphicsContextGLCocoa() = default;

void WebProcessGraphicsContextGLCocoa::prepareForDisplay()
{
    auto finishedFence = DisplayBufferFence::create();
    prepareForDisplayWithFinishedSignal([finishedFence] {
        finishedFence->signalAll();
    });
    // Here we do not record the finishedFence to be force signalled when context is lost.
    // Currently there's no mechanism to detect if scheduled commands were lost, so we
    // assume that scheduled fence will always be signalled. 
    // Here we trust that compositor does not advance too far with multiple frames.
    IOSurface* displayBuffer = displayBufferSurface();
    m_layerContentsDisplayDelegate->setDisplayBuffer(displayBuffer ? displayBuffer->surface() : nullptr, WTF::move(finishedFence));
}

RefPtr<GraphicsContextGL> createWebProcessGraphicsContextGL(const GraphicsContextGLAttributes& attributes)
{
    auto context = adoptRef(new WebProcessGraphicsContextGLCocoa(GraphicsContextGLAttributes { attributes }));
    if (!context->initialize())
        return nullptr;
    return context;
}

}

#endif
