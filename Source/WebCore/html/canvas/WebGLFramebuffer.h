/*
 * Copyright (C) 2009-2021 Apple Inc. All rights reserved.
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

#if ENABLE(WEBGL)

#include <WebCore/GraphicsContextGL.h>
#include <WebCore/WebGLObject.h>
#include <WebCore/WebGLTexture.h>
#include <wtf/HashMap.h>
#include <wtf/RefCounted.h>
#include <wtf/SwiftBridging.h>
#include <wtf/Vector.h>

namespace JSC {
class AbstractSlotVisitor;
}

namespace WTF {
class AbstractLocker;
}

namespace WebCore {

class WebGLRenderbuffer;
class WebGLTexture;
#if ENABLE(WEBXR)
class WebGLRenderingContextBase;
class WebXROpaqueFramebuffer;
#endif

class SWIFT_PRIVATE_FILEID("WebCore/WebGLFramebuffer.swift") WebGLFramebuffer final : public WebGLObject {
public:
    virtual ~WebGLFramebuffer();

    NODELETE static Ref<WebGLFramebuffer> createLost();
    static Ref<WebGLFramebuffer> create(WebGLRenderingContextBase&);
#if ENABLE(WEBXR)
    static RefPtr<WebGLFramebuffer> createOpaque(WebGLRenderingContextBase&);
#endif

    struct TextureAttachment {
        RefPtr<WebGLTexture> texture;
        GCGLenum texTarget;
        GCGLint level;
        friend bool operator==(const TextureAttachment&, const TextureAttachment&) = default;
    };
    struct TextureLayerAttachment {
        RefPtr<WebGLTexture> texture;
        GCGLint level;
        GCGLint layer;
        friend bool operator==(const TextureLayerAttachment&, const TextureLayerAttachment&) = default;
    };
    using AttachmentEntry = Variant<RefPtr<WebGLRenderbuffer>, TextureAttachment, TextureLayerAttachment>;

    void setAttachmentForBoundFramebuffer(GCGLenum target, GCGLenum attachment, AttachmentEntry);
    void setAttachmentForBoundFramebuffer(GCGLenum target, GCGLenum attachment, TextureLayerAttachment layerAttachment)
    {
        RELEASE_ASSERT(object() && context() && graphicsContextGL() && isBound(target));
        if (layerAttachment.texture)
            RELEASE_ASSERT(layerAttachment.texture->validate(*context()));
        setAttachmentForBoundFramebuffer(target, attachment, AttachmentEntry { WTF::move(layerAttachment) });
    }

    // Below are nonnull. RefPtr instead of Ref due to call site object identity
    // purposes, call site uses i.e pointer operator==.
    using AttachmentObject = Variant<RefPtr<WebGLRenderbuffer>, RefPtr<WebGLTexture>>;

    // If an object is attached to the currently bound framebuffer, remove it.
    void removeAttachmentFromBoundFramebuffer(const AbstractLocker&, GCGLenum target, AttachmentObject);
    std::optional<AttachmentObject> getAttachmentObject(GCGLenum) const;

    void didBind() { m_hasEverBeenBound = true; }

    // Set draw buffers for this framebuffer. ANGLE handles filtering internally.
    // FIXME: Move drawBuffers to Swift when an @implementation can take a consuming Vector parameter, which it refuses today.
    void drawBuffers(Vector<GCGLenum> bufs)
    {
        m_drawBuffers = WTF::move(bufs);
        drawBuffersBody();
    }
    // Passes m_drawBuffers to the context, as drawBuffers or drawBuffersEXT.
    void drawBuffersBody();

    NODELETE GCGLenum getDrawBuffer(GCGLenum);

    const Vector<GCGLenum>& getDrawBuffers() const { return m_drawBuffers; }

    // Set the read buffer for this framebuffer. NONE or COLOR_ATTACHMENTi.
    void readBuffer(GCGLenum src);

    GCGLenum getReadBuffer() const { return m_readBuffer; }

    void addMembersToOpaqueRoots(const AbstractLocker&, JSC::AbstractSlotVisitor&);

#if ENABLE(WEBXR)
    bool isOpaque() const { return m_isOpaque; }
#endif

    bool isUsable() const { return object() && !isDeleted(); }
    bool isInitialized() const { return m_hasEverBeenBound; }

private:
#if ENABLE(WEBXR)
    friend class WebGLRenderingContextBase;
    friend class WebXROpaqueFramebuffer;
#endif

    enum class Type : bool {
        Plain,
#if ENABLE(WEBXR)
        Opaque
#endif
    };
    WebGLFramebuffer(WebGLRenderingContextBase&, PlatformGLObject, Type);
    WebGLFramebuffer();

    SWIFT_UNAVAILABLE_IN_SWIFT void deleteObjectImpl(WEBGL_NOESCAPE_VIEW WebGLObjectGraphLockHeld, GraphicsContextGL*, PlatformGLObject) override;

    // If a given attachment point for the currently bound framebuffer is not null, remove the attached object.
    void removeAttachmentFromBoundFramebuffer(const AbstractLocker&, GCGLenum target, GCGLenum attachment);

    // Check if the framebuffer is currently bound to the given target.
    NODELETE bool isBound(GCGLenum target) const;
    // The context's isWebGL2, for Swift: that member is on a base class of the context that Swift does not import.
    // FIXME: Remove isContextWebGL2 when Swift imports the members of the context's base class that declares isWebGL2.
    NODELETE bool isContextWebGL2() const;

    void setAttachmentInternal(GCGLenum attachment, AttachmentEntry);
    // If a given attachment point for the currently bound framebuffer is not
    // null, remove the attached object.
    void removeAttachmentInternal(const AbstractLocker&, GCGLenum attachment);

#if ENABLE(WEBXR)
    void setInsideWebXRRAF(bool inside) { m_insideWebXRRAF = inside; }
    bool isInsideWebXRRAF() const { return m_insideWebXRRAF; }
#endif

    HashMap<GCGLenum, AttachmentEntry> m_attachments;
    bool m_hasEverBeenBound { false };
    Vector<GCGLenum> m_drawBuffers;
    // The GL default read buffer of a framebuffer object is COLOR_ATTACHMENT0.
    GCGLenum m_readBuffer { GraphicsContextGL::COLOR_ATTACHMENT0 };
#if ENABLE(WEBXR)
    const bool m_isOpaque;
    bool m_insideWebXRRAF { false };
#endif
};

} // namespace WebCore

#endif
