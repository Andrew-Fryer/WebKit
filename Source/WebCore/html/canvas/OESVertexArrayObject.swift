// Copyright (C) 2026 Apple Inc. All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
// 1. Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright
//    notice, this list of conditions and the following disclaimer in the
//    documentation and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY APPLE INC. ``AS IS'' AND ANY
// EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
// PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL APPLE INC. OR
// CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
// EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
// PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY
// OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

#if ENABLE_WEBGL

public import WebCore_Private.Core.OESVertexArrayObject
internal import WebCoreANGLE
internal import WebCore_Private.Core.GraphicsContextGL
internal import WebCore_Private.Core.WebGLObject
internal import WebCore_Private.Core.WebGLRenderingContextBase
internal import WebCore_Private.Core.WebGLVertexArrayObjectOES

extension WebCore.OESVertexArrayObject {
    /// Whether the context has the GL extensions this WebGL extension needs.
    @cxx
    @implementation
    public static func supported(_ context: WebCore.GraphicsContextGL) -> Bool {
        context.supportsExtension(.OES_vertex_array_object)
    }

    /// deleteVertexArrayOES's body, which the C++ deleteVertexArrayOES calls holding the object graph lock.
    @cxx
    @implementation
    func deleteVertexArrayOESBody(_ held: WebCore.WebGLObjectGraphLockHeld, _ arrayObject: WebCore.WebGLVertexArrayObjectOES?) {
        guard let context = contextIfNotLost() else {
            return
        }
        context.checkObjectGraphLock(held)

        guard let arrayObject else {
            return
        }

        if !arrayObject.validate(context) {
            context.reportGLError(
                GLenum(GL_INVALID_OPERATION),
                ASCIILiteral("delete"),
                ASCIILiteral("object does not belong to this context")
            )
            return
        }

        if arrayObject.isDeleted() {
            return
        }

        if !arrayObject.isDefaultObject(), context.isBoundVertexArray(arrayObject) {
            context.bindVertexArrayObject(held, nil)
        }

        arrayObject.deleteObject(held, context.liveGraphicsContextGL)
    }

    /// isVertexArrayOES: false unless arrayObject is a live object of this context, else the GL query.
    @cxx
    @implementation
    public func isVertexArrayOES(_ arrayObject: WebCore.RefPtrWebGLVertexArrayObjectOES) -> GCGLboolean {
        guard let context = contextIfNotLost(), let object = arrayObject.get() else {
            return 0
        }
        if !context.isLiveObject(object as WebCore.WebGLObject, isUsable: object.isUsable(), isInitialized: object.isInitialized()) {
            return 0
        }
        return context.liveGraphicsContextGL.isVertexArray(object.object())
    }

    /// bindVertexArrayOES's body, which the C++ bindVertexArrayOES calls holding the object graph lock.
    @cxx
    @implementation
    func bindVertexArrayOESBody(_ held: WebCore.WebGLObjectGraphLockHeld, _ arrayObject: WebCore.WebGLVertexArrayObjectOES?) {
        guard let context = contextIfNotLost() else {
            return
        }
        context.checkObjectGraphLock(held)

        // Checks for already deleted objects and objects from other contexts.
        if let arrayObject,
            !context.isValidObject(ASCIILiteral("bindVertexArrayOES"), arrayObject as WebCore.WebGLObject, isUsable: arrayObject.isUsable())
        {
            return
        }

        let contextGL = context.liveGraphicsContextGL
        if let arrayObject, !arrayObject.isDefaultObject(), arrayObject.object() != 0 {
            contextGL.bindVertexArray(arrayObject.object())
            context.bindVertexArrayObject(held, arrayObject)
        } else {
            contextGL.bindVertexArray(0)
            context.bindVertexArrayObject(held, nil)
        }
    }
}

#endif
