/*
 * Copyright (C) 2009-2017 Apple Inc. All rights reserved.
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

#include <WebCore/GraphicsTypesGL.h>
#include <wtf/Forward.h>
#include <wtf/Noncopyable.h>
#include <wtf/RefCounted.h>
#include <wtf/SwiftBridging.h>
#include <wtf/WeakPtr.h>

namespace WebCore {

class GraphicsContextGL;
class WebCoreOpaqueRoot;
class WebGLRenderingContextBase;

template<typename T, unsigned target = 0>
class WebGLBindingPoint {
    WTF_MAKE_NONCOPYABLE(WebGLBindingPoint);
public:
    WebGLBindingPoint() = default;
    explicit WebGLBindingPoint(RefPtr<T> object)
        : m_object(WTF::move(object))
    {
        if (m_object)
            didBind(*m_object);
    }
    WebGLBindingPoint(WebGLBindingPoint&&) = default;
    WebGLBindingPoint& operator=(WebGLBindingPoint&&) = default;

    WebGLBindingPoint& operator=(RefPtr<T> object)
    {
        if (m_object == object)
            return *this;
        m_object = WTF::move(object);
        if (auto* object = m_object.get())
            didBind(*object);
        return *this;
    }
    // The assignment above, for Swift, which cannot call operator=.
    // FIXME: Remove set when Swift can call a C++ assignment operator.
    void set(RefPtr<T> object) { *this = WTF::move(object); }
    bool operator==(const T* a) const { return a == m_object; }
    bool operator==(const RefPtr<T>& a) const { return a == m_object; }
    explicit operator bool() const { return m_object; }
    T* get() const LIFETIME_BOUND { return m_object.get(); }
    T* operator->() const { return m_object.get(); }
    T& operator*() const { return *m_object; }
    operator RefPtr<T>() const { return m_object; }
    Ref<T> releaseNonNull() { return m_object.releaseNonNull(); }

private:
    void didBind(T& object)
    {
        if constexpr(!target)
            object.didBind();
        else
            object.didBind(target);
    }

    RefPtr<T> m_object;
};

} // namespace WebCore

namespace WTF {

template<typename T, unsigned target>
ALWAYS_INLINE RefPtr<T> protect(const WebCore::WebGLBindingPoint<T, target>& bindingPoint)
{
    return bindingPoint.get();
}

} // namespace WTF

namespace WebCore {

// States that the caller holds the object graph lock of a WebGL context, for one call into Swift. Only C++ that holds
// an AbstractLocker can make one, and Swift cannot store it or let it outlive the call it was given to. It names the
// lock it proves, so that an object can check that the lock is its own context's. The form without a lock is for an
// object that has no context, which is in no context's graph: it names no lock, so only an object without a context
// accepts it as its own, and it never names a context's lock.
struct SWIFT_VIEW SWIFT_NONSENDABLE WebGLObjectGraphLockHeld {
    SWIFT_UNAVAILABLE_IN_SWIFT explicit WebGLObjectGraphLockHeld(const AbstractLocker& locker, const Lock& lock)
        : m_locker(locker)
        , m_lock(&lock)
    {
    }
    SWIFT_UNAVAILABLE_IN_SWIFT explicit WebGLObjectGraphLockHeld(const AbstractLocker& locker)
        : m_locker(locker)
    {
    }

    const AbstractLocker& locker() const LIFETIME_BOUND { return m_locker; }
    SWIFT_UNAVAILABLE_IN_SWIFT const Lock& lock() const LIFETIME_BOUND
    {
        RELEASE_ASSERT(m_lock);
        return *m_lock;
    }

private:
    const AbstractLocker& m_locker;
    const Lock* m_lock { nullptr };
};

class SWIFT_PRIVATE_FILEID("WebCore/WebGLObject.swift") WebGLObject : public RefCounted<WebGLObject> {
public:
    virtual ~WebGLObject();

    NODELETE WebGLRenderingContextBase* context() const;
    NODELETE GraphicsContextGL* graphicsContextGL() const;

    PlatformGLObject object() const { return m_object; }

    // deleteObject may not always delete the OpenGL resource.  For programs and
    // shaders, deletion is delayed until they are no longer attached.
    // The AbstractLocker argument enforces at compile time that the objectGraphLock
    // is held. This isn't necessary for all object types, but enough of them that
    // it's done for all of them.
    void deleteObject(const AbstractLocker&, GraphicsContextGL*);
    void deleteObject(WEBGL_NOESCAPE_VIEW WebGLObjectGraphLockHeld, GraphicsContextGL*);
    // Begins with checkObjectGraphLock(held). It stays in C++: it calls deleteObjectImpl, which is SWIFT_UNAVAILABLE_IN_SWIFT.
    void deleteObjectBody(WEBGL_NOESCAPE_VIEW WebGLObjectGraphLockHeld, GraphicsContextGL*);

    void onAttached() { ++m_attachmentCount; }
    void onDetached(const AbstractLocker&, GraphicsContextGL*);
    void onDetached(WEBGL_NOESCAPE_VIEW WebGLObjectGraphLockHeld, GraphicsContextGL*);
    // Its Swift definition begins with checkObjectGraphLock(held).
    void onDetachedBody(WEBGL_NOESCAPE_VIEW WebGLObjectGraphLockHeld, GraphicsContextGL*);

    // Crashes unless held names this object's context's object graph lock: script can pass an object of one context
    // to another.
    void checkObjectGraphLock(WEBGL_NOESCAPE_VIEW WebGLObjectGraphLockHeld) const;
    // Crashes unless this object has a context and held names its object graph lock. A member that takes a
    // WebGLObjectGraphLockHeld calls it on each non-null object it stores into its graph, after its own check, so no object of another
    // context, or of a lost one, joins the graph.
    void checkLinkableUnder(WEBGL_NOESCAPE_VIEW WebGLObjectGraphLockHeld) const;

    // This indicates whether the client side issue a delete call already, not
    // whether the OpenGL resource is deleted.
    // object()==0 indicates the OpenGL resource is deleted.
    bool isDeleted() const { return m_deleted; }

    // True if this object belongs to the context.
    NODELETE bool validate(const WebGLRenderingContextBase&) const;
    // True if the other is this object. Swift cannot compare references to foreign reference types.
    // FIXME: Remove isSameObject when Swift can compare references to foreign reference types.
    bool isSameObject(const WebGLObject& other) const { return this == &other; }

    SWIFT_UNAVAILABLE_IN_SWIFT NODELETE Lock& objectGraphLockForContext();

    bool hasActiveInspectorCanvasCallTracer() const;

protected:
    WebGLObject(WebGLRenderingContextBase&, PlatformGLObject);
    // The WebGLObjectGraphLockHeld for the caller's locker, naming this object's context's lock, or none if it has no context.
    SWIFT_UNAVAILABLE_IN_SWIFT WebGLObjectGraphLockHeld lockHeld(const AbstractLocker&) const;
    WebGLObject() = default;

    void runDestructor();
    // Its Swift definition begins with checkObjectGraphLock(held).
    void runDestructorBody(WEBGL_NOESCAPE_VIEW WebGLObjectGraphLockHeld);

    // deleteObjectImpl should be only called once to delete the OpenGL resource.
    SWIFT_UNAVAILABLE_IN_SWIFT virtual void deleteObjectImpl(WEBGL_NOESCAPE_VIEW WebGLObjectGraphLockHeld, GraphicsContextGL*, PlatformGLObject) = 0;

    WeakPtr<WebGLRenderingContextBase> m_context;
private:
    PlatformGLObject m_object { 0 };
    unsigned m_attachmentCount { 0 };
    bool m_deleted { false };
};

template<typename T>
PlatformGLObject objectOrZero(const T& object)
{
    return object ? object->object() : 0;
}

NODELETE WebCoreOpaqueRoot root(WebGLObject*);

} // namespace WebCore

#endif
