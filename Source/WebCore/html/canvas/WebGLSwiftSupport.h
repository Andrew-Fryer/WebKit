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

#if ENABLE(WEBGL)

#include <WebCore/WebGL2RenderingContext.h>
#include <WebCore/WebGLAny.h>
#include <WebCore/WebGLFramebuffer.h>
#include <WebCore/WebGLRenderingContextBase.h>
#include <WebCore/WebGLVertexArrayObject.h>
#include <WebCore/WebGLVertexArrayObjectBase.h>
#include <WebCore/WebGLVertexArrayObjectOES.h>
#include <wtf/Vector.h>
#include <wtf/text/WTFString.h>

// What the WebGL contexts' Swift needs from C++ that it cannot spell itself: the checked downcasts and the factories of
// WebGLAny.

namespace WebCore {

// FIXME: Remove these when Swift can downcast a foreign reference.
inline WebGLVertexArrayObject* dynamicDowncastWebGLVertexArrayObject(WebGLVertexArrayObjectBase* object) { return dynamicDowncast<WebGLVertexArrayObject>(object); }
inline WebGL2RenderingContext* dynamicDowncastWebGL2RenderingContext(WebGLRenderingContextBase* context) { return dynamicDowncast<WebGL2RenderingContext>(context); }

// Names for the RefPtr parameters of the members whose bodies are Swift.
// FIXME: Remove these when Swift can specialize a C++ class template.
using RefPtrWebGLBuffer = RefPtr<WebGLBuffer>;
using RefPtrWebGLFramebuffer = RefPtr<WebGLFramebuffer>;
using RefPtrWebGLProgram = RefPtr<WebGLProgram>;
using RefPtrWebGLQuery = RefPtr<WebGLQuery>;
using RefPtrWebGLRenderbuffer = RefPtr<WebGLRenderbuffer>;
using RefPtrWebGLSampler = RefPtr<WebGLSampler>;
using RefPtrWebGLShader = RefPtr<WebGLShader>;
using RefPtrWebGLSync = RefPtr<WebGLSync>;
using RefPtrWebGLTexture = RefPtr<WebGLTexture>;
using RefPtrWebGLTimerQueryEXT = RefPtr<WebGLTimerQueryEXT>;
using RefPtrWebGLTransformFeedback = RefPtr<WebGLTransformFeedback>;
using RefPtrWebGLUniformLocation = RefPtr<WebGLUniformLocation>;
using RefPtrWebGLVertexArrayObject = RefPtr<WebGLVertexArrayObject>;
using RefPtrWebGLVertexArrayObjectOES = RefPtr<WebGLVertexArrayObjectOES>;

// Names for the Ref results of the members whose bodies are Swift.
// FIXME: Remove these when Swift can specialize a C++ class template.
using RefWebGLBuffer = Ref<WebGLBuffer>;
using RefWebGLFramebuffer = Ref<WebGLFramebuffer>;
using RefWebGLRenderbuffer = Ref<WebGLRenderbuffer>;
using RefWebGLTexture = Ref<WebGLTexture>;

// String's constructor from a UTF8CString.
// FIXME: Remove when Swift can call a C++ constructor template.
inline String stringFromUTF8CString(const UTF8CString& string) { return string; }

// The factories of the arms of WebGLAny that the Swift returns.
// FIXME: Remove these when Swift can construct a C++ sum type.
inline WebGLAny webGLAnyNull() { return nullptr; }
inline WebGLAny webGLAnyBool(bool value) { return value; }
inline WebGLAny webGLAnyInt(int value) { return value; }
inline WebGLAny webGLAnyUnsigned(unsigned value) { return value; }
inline WebGLAny webGLAnyLongLong(long long value) { return value; }
inline WebGLAny webGLAnyUnsignedLongLong(unsigned long long value) { return value; }
inline WebGLAny webGLAnyFloat(float value) { return value; }
inline WebGLAny webGLAnyString(const String& value) { return value; }
inline WebGLAny webGLAnyBoolVector(Vector<bool> value) { return value; }
inline WebGLAny webGLAnyQuery(WebGLQuery& value) { return Ref { value }; }

// The object arms' nullable forms: null for a null object.
// FIXME: Remove these when Swift can construct a C++ sum type.
inline WebGLAny webGLAnyNullableBuffer(WebGLBuffer* value) { return toWebGLAny(value); }
inline WebGLAny webGLAnyNullableFramebuffer(WebGLFramebuffer* value) { return toWebGLAny(value); }
inline WebGLAny webGLAnyNullableRenderbuffer(WebGLRenderbuffer* value) { return toWebGLAny(value); }
inline WebGLAny webGLAnyNullableSampler(WebGLSampler* value) { return toWebGLAny(value); }
inline WebGLAny webGLAnyNullableTexture(WebGLTexture* value) { return toWebGLAny(value); }
inline WebGLAny webGLAnyNullableTimerQueryEXT(WebGLTimerQueryEXT* value) { return toWebGLAny(value); }
inline WebGLAny webGLAnyNullableTransformFeedback(WebGLTransformFeedback* value) { return toWebGLAny(value); }
inline WebGLAny webGLAnyNullableVertexArrayObject(WebGLVertexArrayObject* value) { return toWebGLAny(value); }

// The texture, or the renderbuffer, attached at the attachment point, or null when nothing or an object of the other
// kind is attached: WebGLFramebuffer::getAttachmentObject's result, which is a Variant.
// FIXME: Remove these when Swift can read a C++ sum type.
template<typename T> inline RefPtr<T> webGLFramebufferAttachedObject(const WebGLFramebuffer& framebuffer, GCGLenum attachment)
{
    auto object = framebuffer.getAttachmentObject(attachment);
    if (!object || !std::holds_alternative<RefPtr<T>>(*object))
        return nullptr;
    return std::get<RefPtr<T>>(WTF::move(*object));
}
inline RefPtrWebGLTexture webGLFramebufferAttachedTexture(const WebGLFramebuffer& framebuffer, GCGLenum attachment)
{
    return webGLFramebufferAttachedObject<WebGLTexture>(framebuffer, attachment);
}
inline RefPtrWebGLRenderbuffer webGLFramebufferAttachedRenderbuffer(const WebGLFramebuffer& framebuffer, GCGLenum attachment)
{
    return webGLFramebufferAttachedObject<WebGLRenderbuffer>(framebuffer, attachment);
}

} // namespace WebCore

#endif // ENABLE(WEBGL)
