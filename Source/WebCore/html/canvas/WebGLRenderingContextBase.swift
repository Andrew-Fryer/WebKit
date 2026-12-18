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

internal import CxxStdlib
internal import WebCoreANGLE
internal import WebCore_Private.Core.CanvasRenderingContext
internal import WebCore_Private.Core.EXTColorBufferFloat
internal import WebCore_Private.Core.EXTColorBufferHalfFloat
internal import WebCore_Private.Core.EXTDepthClamp
internal import WebCore_Private.Core.EXTDisjointTimerQuery
internal import WebCore_Private.Core.EXTDisjointTimerQueryWebGL2
internal import WebCore_Private.Core.EXTRenderSnorm
internal import WebCore_Private.Core.EXTTextureFilterAnisotropic
internal import WebCore_Private.Core.EXTTextureNorm16
public import WebCore_Private.Core.GraphicsContextGL
internal import WebCore_Private.Core.OESDrawBuffersIndexed
internal import WebCore_Private.Core.OESShaderMultisampleInterpolation
public import WebCore_Private.Core.WebGL2RenderingContext
internal import WebCore_Private.Core.WebGLBuffer
internal import WebCore_Private.Core.WebGLClipCullDistance
internal import WebCore_Private.Core.WebGLDefaultFramebuffer
internal import WebCore_Private.Core.WebGLDrawBuffers
internal import WebCore_Private.Core.WebGLFramebuffer
internal import WebCore_Private.Core.WebGLObject
internal import WebCore_Private.Core.WebGLPolygonMode
internal import WebCore_Private.Core.WebGLProgram
internal import WebCore_Private.Core.WebGLProvokingVertex
internal import WebCore_Private.Core.WebGLQuery
internal import WebCore_Private.Core.WebGLRenderSharedExponent
internal import WebCore_Private.Core.WebGLRenderbuffer
public import WebCore_Private.Core.WebGLRenderingContext
public import WebCore_Private.Core.WebGLRenderingContextBase
internal import WebCore_Private.Core.WebGLSampler
internal import WebCore_Private.Core.WebGLShader
internal import WebCore_Private.Core.WebGLSync
internal import WebCore_Private.Core.WebGLTexture
internal import WebCore_Private.Core.WebGLTimerQueryEXT
internal import WebCore_Private.Core.WebGLTransformFeedback
internal import WebCore_Private.Core.WebGLUniformLocation
internal import WebCore_Private.Core.WebGLUtilities
internal import WebCore_Private.Core.WebGLVertexArrayObject
internal import WebCore_Private.Core.WebGLVertexArrayObjectBase
internal import wtf

// The members of the context classes that reach a private or protected member. Swift sees those members only in this
// file, which SWIFT_PRIVATE_FILEID("WebCore/WebGLRenderingContextBase.swift") names on WebGLRenderingContextBase,
// WebGLRenderingContext and WebGL2RenderingContext. Each class's members are grouped by topic, one extension per topic.

// MARK: - WebGLRenderingContextBase: rendering state

extension WebCore.WebGLRenderingContextBase {
    @cxx
    @implementation
    func activeTexture(_ texture: GCGLenum) {
        guard !isContextLost() else {
            return
        }
        let textureUnit = texture &- GLenum(GL_TEXTURE0)
        if Int(textureUnit) >= Int(m_textureUnits.size()) {
            synthesizeGLError(
                GLenum(GL_INVALID_ENUM),
                ASCIILiteral("activeTexture"),
                ASCIILiteral("texture unit out of range")
            )
            return
        }
        m_activeTextureUnit = UInt(textureUnit)
        liveGraphicsContextGL.activeTexture(texture)
    }

    @cxx
    @implementation
    func blendColor(_ red: GCGLfloat, _ green: GCGLfloat, _ blue: GCGLfloat, _ alpha: GCGLfloat) {
        guard !isContextLost() else {
            return
        }
        liveGraphicsContextGL.blendColor(red, green, blue, alpha)
    }

    @cxx
    @implementation
    func blendEquation(_ mode: GCGLenum) {
        guard !isContextLost() else {
            return
        }
        liveGraphicsContextGL.blendEquation(mode)
    }

    @cxx
    @implementation
    func blendEquationSeparate(_ modeRGB: GCGLenum, _ modeAlpha: GCGLenum) {
        guard !isContextLost() else {
            return
        }
        liveGraphicsContextGL.blendEquationSeparate(modeRGB, modeAlpha)
    }

    @cxx
    @implementation
    func blendFunc(_ sfactor: GCGLenum, _ dfactor: GCGLenum) {
        guard !isContextLost() else {
            return
        }
        liveGraphicsContextGL.blendFunc(sfactor, dfactor)
    }

    @cxx
    @implementation
    func blendFuncSeparate(_ srcRGB: GCGLenum, _ dstRGB: GCGLenum, _ srcAlpha: GCGLenum, _ dstAlpha: GCGLenum) {
        guard !isContextLost() else {
            return
        }
        liveGraphicsContextGL.blendFuncSeparate(srcRGB, dstRGB, srcAlpha, dstAlpha)
    }

    @cxx
    @implementation
    func cullFace(_ mode: GCGLenum) {
        guard !isContextLost() else {
            return
        }
        liveGraphicsContextGL.cullFace(mode)
    }

    @cxx
    @implementation
    func depthFunc(_ function: GCGLenum) {
        guard !isContextLost() else {
            return
        }
        liveGraphicsContextGL.depthFunc(function)
    }

    @cxx
    @implementation
    func depthRange(_ zNear: GCGLfloat, _ zFar: GCGLfloat) {
        guard !isContextLost() else {
            return
        }
        liveGraphicsContextGL.depthRange(zNear, zFar)
    }

    @cxx
    @implementation
    func frontFace(_ mode: GCGLenum) {
        guard !isContextLost() else {
            return
        }
        liveGraphicsContextGL.frontFace(mode)
    }

    @cxx
    @implementation
    func disable(_ cap: GCGLenum) {
        guard !isContextLost(), validateCapability(ASCIILiteral("disable"), cap) else {
            return
        }
        recordCapability(cap, false)
        liveGraphicsContextGL.disable(cap)
    }

    @cxx
    @implementation
    func enable(_ cap: GCGLenum) {
        guard !isContextLost(), validateCapability(ASCIILiteral("enable"), cap) else {
            return
        }
        recordCapability(cap, true)
        liveGraphicsContextGL.enable(cap)
    }

    /// Records whether cap is enabled, for the capabilities the context tracks itself.
    fileprivate func recordCapability(_ cap: GCGLenum, _ enabled: Bool) {
        switch cap {
        case GLenum(GL_SCISSOR_TEST):
            m_scissorEnabled = enabled
        case GLenum(GL_RASTERIZER_DISCARD):
            m_rasterizerDiscardEnabled = enabled
        case GLenum(GL_DITHER):
            m_ditherEnabled = enabled
        default:
            break
        }
    }

    @cxx
    @implementation
    func hint(_ target: GCGLenum, _ mode: GCGLenum) {
        guard !isContextLost() else {
            return
        }
        liveGraphicsContextGL.hint(target, mode)
    }

    @cxx
    @implementation
    func isEnabled(_ cap: GCGLenum) -> GCGLboolean {
        guard !isContextLost(), validateCapability(ASCIILiteral("isEnabled"), cap) else {
            return 0
        }
        return liveGraphicsContextGL.isEnabled(cap)
    }

    @cxx
    @implementation
    func lineWidth(_ width: GCGLfloat) {
        guard !isContextLost() else {
            return
        }
        liveGraphicsContextGL.lineWidth(width)
    }

    @cxx
    @implementation
    func clearColor(_ r: GCGLfloat, _ g: GCGLfloat, _ b: GCGLfloat, _ a: GCGLfloat) {
        guard !isContextLost() else {
            return
        }
        let red = r.isNaN ? 0 : r
        let green = g.isNaN ? 0 : g
        let blue = b.isNaN ? 0 : b
        let alpha = a.isNaN ? 1 : a
        m_clearColor[0] = red
        m_clearColor[1] = green
        m_clearColor[2] = blue
        m_clearColor[3] = alpha
        liveGraphicsContextGL.clearColor(red, green, blue, alpha)
    }

    @cxx
    @implementation
    func clearDepth(_ depth: GCGLfloat) {
        guard !isContextLost() else {
            return
        }
        m_clearDepth = depth
        liveGraphicsContextGL.clearDepth(depth)
    }

    @cxx
    @implementation
    func clearStencil(_ s: GCGLint) {
        guard !isContextLost() else {
            return
        }
        m_clearStencil = s
        liveGraphicsContextGL.clearStencil(s)
    }

    @cxx
    @implementation
    func colorMask(_ red: GCGLboolean, _ green: GCGLboolean, _ blue: GCGLboolean, _ alpha: GCGLboolean) {
        guard !isContextLost() else {
            return
        }
        m_colorMask[0] = red
        m_colorMask[1] = green
        m_colorMask[2] = blue
        m_colorMask[3] = alpha
        liveGraphicsContextGL.colorMask(red, green, blue, alpha)
    }

    @cxx
    @implementation
    func depthMask(_ flag: GCGLboolean) {
        guard !isContextLost() else {
            return
        }
        m_depthMask = flag
        liveGraphicsContextGL.depthMask(flag)
    }

    @cxx
    @implementation
    func polygonOffset(_ factor: GCGLfloat, _ units: GCGLfloat) {
        guard !isContextLost() else {
            return
        }
        liveGraphicsContextGL.polygonOffset(factor, units)
    }

    @cxx
    @implementation
    func sampleCoverage(_ value: GCGLfloat, _ invert: GCGLboolean) {
        guard !isContextLost() else {
            return
        }
        liveGraphicsContextGL.sampleCoverage(value, invert)
    }

    @cxx
    @implementation
    func scissor(_ x: GCGLint, _ y: GCGLint, _ width: GCGLsizei, _ height: GCGLsizei) {
        guard !isContextLost(), validateSize(ASCIILiteral("scissor"), width, height, 0) else {
            return
        }
        liveGraphicsContextGL.scissor(x, y, width, height)
    }

    @cxx
    @implementation
    func stencilFunc(_ function: GCGLenum, _ ref: GCGLint, _ mask: GCGLuint) {
        guard !isContextLost() else {
            return
        }
        liveGraphicsContextGL.stencilFunc(function, ref, mask)
    }

    @cxx
    @implementation
    func stencilFuncSeparate(_ face: GCGLenum, _ function: GCGLenum, _ ref: GCGLint, _ mask: GCGLuint) {
        guard !isContextLost() else {
            return
        }
        liveGraphicsContextGL.stencilFuncSeparate(face, function, ref, mask)
    }

    @cxx
    @implementation
    func stencilMask(_ mask: GCGLuint) {
        guard !isContextLost() else {
            return
        }
        m_stencilMask = mask
        liveGraphicsContextGL.stencilMask(mask)
    }

    @cxx
    @implementation
    func stencilMaskSeparate(_ face: GCGLenum, _ mask: GCGLuint) {
        guard !isContextLost() else {
            return
        }
        if face == GLenum(GL_FRONT_AND_BACK) || face == GLenum(GL_FRONT) {
            m_stencilMask = mask
        }
        liveGraphicsContextGL.stencilMaskSeparate(face, mask)
    }

    @cxx
    @implementation
    func stencilOp(_ fail: GCGLenum, _ zfail: GCGLenum, _ zpass: GCGLenum) {
        guard !isContextLost() else {
            return
        }
        liveGraphicsContextGL.stencilOp(fail, zfail, zpass)
    }

    @cxx
    @implementation
    func stencilOpSeparate(_ face: GCGLenum, _ fail: GCGLenum, _ zfail: GCGLenum, _ zpass: GCGLenum) {
        guard !isContextLost() else {
            return
        }
        liveGraphicsContextGL.stencilOpSeparate(face, fail, zfail, zpass)
    }

    @cxx
    @implementation
    func viewport(_ x: GCGLint, _ y: GCGLint, _ width: GCGLsizei, _ height: GCGLsizei) {
        guard !isContextLost(), validateSize(ASCIILiteral("viewport"), width, height, 0) else {
            return
        }
        liveGraphicsContextGL.viewport(x, y, width, height)
    }
}

// MARK: - WebGLRenderingContextBase: object creation and queries

extension WebCore.WebGLRenderingContextBase {
    @cxx
    @implementation
    func createBuffer() -> WebCore.RefWebGLBuffer {
        guard !isContextLost() else {
            return WebCore.WebGLBuffer.createLost()
        }
        return WebCore.WebGLBuffer.create(self)
    }

    @cxx
    @implementation
    func createFramebuffer() -> WebCore.RefWebGLFramebuffer {
        guard !isContextLost() else {
            return WebCore.WebGLFramebuffer.createLost()
        }
        return WebCore.WebGLFramebuffer.create(self)
    }

    @cxx
    @implementation
    func createRenderbuffer() -> WebCore.RefWebGLRenderbuffer {
        guard !isContextLost() else {
            return WebCore.WebGLRenderbuffer.createLost()
        }
        return WebCore.WebGLRenderbuffer.create(self)
    }

    @cxx
    @implementation
    func createTexture() -> WebCore.RefWebGLTexture {
        guard !isContextLost() else {
            return WebCore.WebGLTexture.createLost()
        }
        return WebCore.WebGLTexture.create(self)
    }

    @cxx
    @implementation
    func isBuffer(_ buffer: WebCore.RefPtrWebGLBuffer) -> GCGLboolean {
        guard !isContextLost(), let object = buffer.get(),
            isLiveObject(object as WebCore.WebGLObject, isUsable: object.isUsable(), isInitialized: object.isInitialized())
        else {
            return 0
        }
        return liveGraphicsContextGL.isBuffer(object.object())
    }

    @cxx
    @implementation
    func isFramebuffer(_ framebuffer: WebCore.RefPtrWebGLFramebuffer) -> GCGLboolean {
        guard !isContextLost(), let object = framebuffer.get(),
            isLiveObject(object as WebCore.WebGLObject, isUsable: object.isUsable(), isInitialized: object.isInitialized())
        else {
            return 0
        }
        return liveGraphicsContextGL.isFramebuffer(object.object())
    }

    @cxx
    @implementation
    func isProgram(_ program: WebCore.RefPtrWebGLProgram) -> GCGLboolean {
        guard !isContextLost(), let object = program.get(),
            isLiveObject(object as WebCore.WebGLObject, isUsable: object.isUsable(), isInitialized: object.isInitialized())
        else {
            return 0
        }
        return liveGraphicsContextGL.isProgram(object.object())
    }

    @cxx
    @implementation
    func isRenderbuffer(_ renderbuffer: WebCore.RefPtrWebGLRenderbuffer) -> GCGLboolean {
        guard !isContextLost(), let object = renderbuffer.get(),
            isLiveObject(object as WebCore.WebGLObject, isUsable: object.isUsable(), isInitialized: object.isInitialized())
        else {
            return 0
        }
        return liveGraphicsContextGL.isRenderbuffer(object.object())
    }

    @cxx
    @implementation
    func isShader(_ shader: WebCore.RefPtrWebGLShader) -> GCGLboolean {
        guard !isContextLost(), let object = shader.get(),
            isLiveObject(object as WebCore.WebGLObject, isUsable: object.isUsable(), isInitialized: object.isInitialized())
        else {
            return 0
        }
        return liveGraphicsContextGL.isShader(object.object())
    }

    @cxx
    @implementation
    func isTexture(_ texture: WebCore.RefPtrWebGLTexture) -> GCGLboolean {
        guard !isContextLost(), let object = texture.get(),
            isLiveObject(object as WebCore.WebGLObject, isUsable: object.isUsable(), isInitialized: object.isInitialized())
        else {
            return 0
        }
        return liveGraphicsContextGL.isTexture(object.object())
    }
}

// MARK: - WebGLRenderingContextBase: buffers and textures

extension WebCore.WebGLRenderingContextBase {
    @cxx
    @implementation
    func getBufferParameter(_ target: GCGLenum, _ pname: GCGLenum) -> WebCore.WebGLAny {
        guard !isContextLost() else {
            return WebCore.webGLAnyNull()
        }
        let isWebGL2 = WebCore.dynamicDowncastWebGL2RenderingContext(self) != nil
        let valid: Bool
        switch target {
        case GLenum(GL_ARRAY_BUFFER), GLenum(GL_ELEMENT_ARRAY_BUFFER):
            valid = true
        case GLenum(GL_COPY_READ_BUFFER), GLenum(GL_COPY_WRITE_BUFFER), GLenum(GL_PIXEL_PACK_BUFFER),
            GLenum(GL_PIXEL_UNPACK_BUFFER), GLenum(GL_TRANSFORM_FEEDBACK_BUFFER), GLenum(GL_UNIFORM_BUFFER):
            valid = isWebGL2
        default:
            valid = false
        }
        if !valid {
            synthesizeGLError(GLenum(GL_INVALID_ENUM), ASCIILiteral("getBufferParameter"), ASCIILiteral("invalid target"))
            return WebCore.webGLAnyNull()
        }
        if pname != GLenum(GL_BUFFER_SIZE) && pname != GLenum(GL_BUFFER_USAGE) {
            synthesizeGLError(
                GLenum(GL_INVALID_ENUM),
                ASCIILiteral("getBufferParameter"),
                ASCIILiteral("invalid parameter name")
            )
            return WebCore.webGLAnyNull()
        }
        let value = liveGraphicsContextGL.getBufferParameteri(target, pname)
        if pname == GLenum(GL_BUFFER_SIZE) {
            return WebCore.webGLAnyInt(value)
        }
        return WebCore.webGLAnyUnsigned(UInt32(bitPattern: value))
    }

    @cxx
    @implementation
    func texParameterf(_ target: GCGLenum, _ pname: GCGLenum, _ param: GCGLfloat) {
        texParameter(target, pname, param, 0, true)
    }

    @cxx
    @implementation
    func texParameteri(_ target: GCGLenum, _ pname: GCGLenum, _ param: GCGLint) {
        texParameter(target, pname, 0, param, false)
    }

    @cxx
    @implementation
    static func texImageFunctionName(_ functionID: WebCore.WebGLRenderingContextBase.TexImageFunctionID) -> ASCIILiteral {
        switch functionID {
        case .image2D:
            return ASCIILiteral("texImage2D")
        case .subImage2D:
            return ASCIILiteral("texSubImage2D")
        case .subImage3D:
            return ASCIILiteral("texSubImage3D")
        case .image3D:
            return ASCIILiteral("texImage3D")
        @unknown default:
            assertionFailure()
            return ASCIILiteral("")
        }
    }

    @cxx
    @implementation
    func maxTextureLevelForTarget(_ target: GCGLenum) -> GCGLint {
        switch target {
        case GLenum(GL_TEXTURE_2D):
            return m_maxTextureLevel
        case GLenum(GL_TEXTURE_CUBE_MAP_POSITIVE_X), GLenum(GL_TEXTURE_CUBE_MAP_NEGATIVE_X),
            GLenum(GL_TEXTURE_CUBE_MAP_POSITIVE_Y), GLenum(GL_TEXTURE_CUBE_MAP_NEGATIVE_Y),
            GLenum(GL_TEXTURE_CUBE_MAP_POSITIVE_Z), GLenum(GL_TEXTURE_CUBE_MAP_NEGATIVE_Z):
            return m_maxCubeMapTextureLevel
        default:
            return 0
        }
    }
}

// MARK: - WebGLRenderingContextBase: vertex attributes

extension WebCore.WebGLRenderingContextBase {
    @cxx
    @implementation
    func vertexAttribDivisor(_ index: GCGLuint, _ divisor: GCGLuint) {
        guard !isContextLost() else {
            return
        }
        if Int(index) >= maxVertexAttribs() {
            synthesizeGLError(GLenum(GL_INVALID_VALUE), ASCIILiteral("vertexAttribDivisor"), ASCIILiteral("index out of range"))
            return
        }
        liveVertexArrayObjectBinding.setVertexAttribDivisor(index, divisor)
        liveGraphicsContextGL.vertexAttribDivisor(index, divisor)
    }

    @cxx
    @implementation
    func vertexAttrib1f(_ index: GCGLuint, _ v0: GCGLfloat) {
        vertexAttribfImpl(ASCIILiteral("vertexAttrib1f"), index, 1, v0, 0.0, 0.0, 1.0)
    }

    @cxx
    @implementation
    func vertexAttrib2f(_ index: GCGLuint, _ v0: GCGLfloat, _ v1: GCGLfloat) {
        vertexAttribfImpl(ASCIILiteral("vertexAttrib2f"), index, 2, v0, v1, 0.0, 1.0)
    }

    @cxx
    @implementation
    func vertexAttrib3f(_ index: GCGLuint, _ v0: GCGLfloat, _ v1: GCGLfloat, _ v2: GCGLfloat) {
        vertexAttribfImpl(ASCIILiteral("vertexAttrib3f"), index, 3, v0, v1, v2, 1.0)
    }

    @cxx
    @implementation
    func vertexAttrib4f(_ index: GCGLuint, _ v0: GCGLfloat, _ v1: GCGLfloat, _ v2: GCGLfloat, _ v3: GCGLfloat) {
        vertexAttribfImpl(ASCIILiteral("vertexAttrib4f"), index, 4, v0, v1, v2, v3)
    }

    /// disableVertexAttribArray and enableVertexAttribArray.
    private func setVertexAttribArrayEnabled(_ functionName: ASCIILiteral, _ index: GCGLuint, _ enabled: Bool) {
        guard !isContextLost() else {
            return
        }
        if Int(index) >= maxVertexAttribs() {
            synthesizeGLError(GLenum(GL_INVALID_VALUE), functionName, ASCIILiteral("index out of range"))
            return
        }
        liveVertexArrayObjectBinding.setVertexAttribEnabled(Int32(index), enabled)
        if enabled {
            liveGraphicsContextGL.enableVertexAttribArray(index)
        } else {
            liveGraphicsContextGL.disableVertexAttribArray(index)
        }
    }

    @cxx
    @implementation
    func disableVertexAttribArray(_ index: GCGLuint) {
        setVertexAttribArrayEnabled(ASCIILiteral("disableVertexAttribArray"), index, false)
    }

    @cxx
    @implementation
    func enableVertexAttribArray(_ index: GCGLuint) {
        setVertexAttribArrayEnabled(ASCIILiteral("enableVertexAttribArray"), index, true)
    }
}

// MARK: - WebGLRenderingContextBase: parameters

extension WebCore.WebGLRenderingContextBase {
    @cxx
    @implementation
    func getBooleanParameter(_ pname: GCGLenum) -> Bool {
        liveGraphicsContextGL.getBoolean(pname) != 0
    }

    @cxx
    @implementation
    func getFloatParameter(_ pname: GCGLenum) -> Float {
        liveGraphicsContextGL.getFloat(pname)
    }

    @cxx
    @implementation
    func getIntParameter(_ pname: GCGLenum) -> Int32 {
        liveGraphicsContextGL.getInteger(pname)
    }

    @cxx
    @implementation
    func getUnsignedIntParameter(_ pname: GCGLenum) -> UInt32 {
        UInt32(bitPattern: liveGraphicsContextGL.getInteger(pname))
    }

    @cxx
    @implementation
    func supportsDrawBuffers() -> Bool {
        if !m_drawBuffersWebGLRequirementsChecked {
            m_drawBuffersWebGLRequirementsChecked = true
            m_drawBuffersSupported = WebCore.WebGLDrawBuffers.supported(self)
        }
        return m_drawBuffersSupported
    }

    @cxx
    @implementation
    func isOpaque() -> Bool {
        !m_attributes.alpha
    }
}

// MARK: - WebGLRenderingContextBase: validation

extension WebCore.WebGLRenderingContextBase {
    /// Whether the object belongs to this context and is usable, after an error if not.
    ///
    /// validateWebGLObject, the base's template, for one object. A deleted program or shader is INVALID_VALUE, any
    /// other deleted object INVALID_OPERATION. The object's isUsable is passed in, as each object type declares its own.
    func isValidObject(
        _ functionName: ASCIILiteral,
        _ object: WebCore.WebGLObject,
        isUsable: Bool,
        deletedObjectError: GCGLenum = GLenum(GL_INVALID_OPERATION)
    ) -> Bool {
        if !object.validate(self) {
            reportGLError(GLenum(GL_INVALID_OPERATION), functionName, ASCIILiteral("object does not belong to this context"))
            return false
        }
        if !isUsable {
            reportGLError(deletedObjectError, functionName, ASCIILiteral("attempt to use a deleted object"))
            return false
        }
        return true
    }

    /// Whether the object belongs to this context, is usable and has been initialized, with no error.
    ///
    /// validateIsWebGLObject, the base's template, which the is* functions use. The object's isUsable and isInitialized
    /// are passed in, as each object type declares its own.
    @inline(always)
    func isLiveObject(_ object: WebCore.WebGLObject, isUsable: Bool, isInitialized: Bool) -> Bool {
        object.validate(self) && isUsable && isInitialized
    }

    @cxx
    @implementation
    func shouldPrintToConsole() -> Bool {
        m_numGLErrorsToConsoleAllowed != 0
    }

    @cxx
    @implementation
    func validateSize(_ functionName: ASCIILiteral, _ x: GCGLint, _ y: GCGLint, _ z: GCGLint) -> Bool {
        if x < 0 || y < 0 || z < 0 {
            synthesizeGLError(GLenum(GL_INVALID_VALUE), functionName, ASCIILiteral("size < 0"))
            return false
        }
        return true
    }

    @cxx
    @implementation
    func sizeInBytes(_ type: GCGLenum) -> UInt32 {
        switch type {
        case GLenum(GL_BYTE):
            return UInt32(MemoryLayout<GCGLbyte>.size)
        case GLenum(GL_UNSIGNED_BYTE):
            return UInt32(MemoryLayout<GCGLubyte>.size)
        case GLenum(GL_SHORT):
            return UInt32(MemoryLayout<GCGLshort>.size)
        case GLenum(GL_UNSIGNED_SHORT):
            return UInt32(MemoryLayout<GCGLushort>.size)
        case GLenum(GL_INT):
            return UInt32(MemoryLayout<GCGLint>.size)
        case GLenum(GL_UNSIGNED_INT):
            return UInt32(MemoryLayout<GCGLuint>.size)
        case GLenum(GL_FLOAT):
            return UInt32(MemoryLayout<GCGLfloat>.size)
        case GLenum(GL_HALF_FLOAT):
            return 2
        case GLenum(GL_INT_2_10_10_10_REV), GLenum(GL_UNSIGNED_INT_2_10_10_10_REV):
            return 4
        default:
            assertionFailure()
            return 0
        }
    }

    @cxx
    @implementation
    func validateLocationLength(_ functionName: ASCIILiteral, _ string: WTF.String) -> Bool {
        let maxWebGLLocationLength: UInt32 = WebCore.dynamicDowncastWebGL2RenderingContext(self) != nil ? 1024 : 256
        if string.length() > maxWebGLLocationLength {
            synthesizeGLError(GLenum(GL_INVALID_VALUE), functionName, ASCIILiteral("location length is too large"))
            return false
        }
        return true
    }

    @cxx
    @implementation
    func validateBufferTarget(_ functionName: ASCIILiteral, _ target: GCGLenum) -> Bool {
        switch target {
        case GLenum(GL_ARRAY_BUFFER), GLenum(GL_ELEMENT_ARRAY_BUFFER):
            return true
        default:
            synthesizeGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("invalid target"))
            return false
        }
    }

    @cxx
    @implementation
    func validateTexFuncLevel(_ functionName: ASCIILiteral, _ target: GCGLenum, _ level: GCGLint) -> Bool {
        if level < 0 {
            synthesizeGLError(GLenum(GL_INVALID_VALUE), functionName, ASCIILiteral("level < 0"))
            return false
        }
        // Called through self.: unqualified, Swift reports this protected member inaccessible here.
        let maxLevel = self.maxTextureLevelForTarget(target)
        if maxLevel != 0 && level >= maxLevel {
            synthesizeGLError(GLenum(GL_INVALID_VALUE), functionName, ASCIILiteral("level out of range"))
            return false
        }
        // This function only checks if level is legal, so we return true and don't
        // generate INVALID_ENUM if target is illegal.
        return true
    }

    @cxx
    @implementation
    func validateSettableTexInternalFormat(_ functionName: ASCIILiteral, _ internalFormat: GCGLenum) -> Bool {
        if WebCore.dynamicDowncastWebGL2RenderingContext(self) != nil {
            return true
        }
        switch internalFormat {
        case GLenum(GL_DEPTH_COMPONENT), GLenum(GL_DEPTH_STENCIL), GLenum(GL_DEPTH_COMPONENT16),
            GLenum(GL_DEPTH_COMPONENT24), GLenum(GL_DEPTH_COMPONENT32F), GLenum(GL_DEPTH24_STENCIL8),
            GLenum(GL_DEPTH32F_STENCIL8), GLenum(GL_STENCIL_INDEX8):
            synthesizeGLError(
                GLenum(GL_INVALID_OPERATION),
                functionName,
                ASCIILiteral("format can not be set, only rendered to")
            )
            return false
        default:
            return true
        }
    }

    @cxx
    @implementation
    func validateFramebufferTarget(_ target: GCGLenum) -> Bool {
        target == GLenum(GL_FRAMEBUFFER)
    }

    @cxx
    @implementation
    func validateReadPixelsDimensions(_ width: GCGLint, _ height: GCGLint) -> Bool {
        if width < 0 || height < 0 {
            synthesizeGLError(GLenum(GL_INVALID_VALUE), ASCIILiteral("readPixels"), ASCIILiteral("invalid dimensions"))
            return false
        }
        let dataStoreWidth = m_packParameters.rowLength != 0 ? m_packParameters.rowLength : width
        if dataStoreWidth < width {
            synthesizeGLError(GLenum(GL_INVALID_OPERATION), ASCIILiteral("readPixels"), ASCIILiteral("invalid pack parameters"))
            return false
        }
        let (skipAndWidth, overflowed) = m_packParameters.skipPixels.addingReportingOverflow(width)
        if overflowed || skipAndWidth > dataStoreWidth {
            synthesizeGLError(GLenum(GL_INVALID_OPERATION), ASCIILiteral("readPixels"), ASCIILiteral("invalid pack parameters"))
            return false
        }
        return true
    }

    @cxx
    @implementation
    func validateImageFormatAndType(_ functionName: ASCIILiteral, _ format: GCGLenum, _ type: GCGLenum) -> Bool {
        if WebCore.GraphicsContextGL.computeBytesPerGroup(format, type) == 0 {
            synthesizeGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("invalid format or type"))
            return false
        }
        return true
    }

    @cxx
    @implementation
    func validateCompressedTexFormat(_ functionName: ASCIILiteral, _ format: GCGLenum) -> Bool {
        if !m_compressedTextureFormats.contains(format) {
            synthesizeGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("invalid format"))
            return false
        }
        return true
    }
}

// MARK: - WebGLRenderingContextBase: context lifetime

extension WebCore.WebGLRenderingContextBase {
    @cxx
    @implementation
    func finish() {
        guard !isContextLost() else {
            return
        }
        liveGraphicsContextGL.finish()
    }

    @cxx
    @implementation
    func flush() {
        guard !isContextLost() else {
            return
        }
        liveGraphicsContextGL.flush()
    }

    @cxx
    @implementation
    func isContextUnrecoverablyLost() -> Bool {
        guard let state = Optional(fromCxx: m_contextLostState) else {
            return false
        }
        return !state.restoreRequested
    }

    @cxx
    @implementation
    func suspend(_: WebCore.ReasonForSuspension) {
        m_isSuspended = true
    }

    @cxx
    @implementation
    func resume() {
        m_isSuspended = false
    }

    @cxx
    @implementation
    func forceRestoreContext() {
        guard let state = Optional(fromCxx: m_contextLostState) else {
            synthesizeGLError(GLenum(GL_INVALID_OPERATION), ASCIILiteral("restoreContext"), ASCIILiteral("context not lost"))
            return
        }
        if !state.restoreRequested {
            if state.mode == WebCore.WebGLRenderingContextBase.SyntheticLostContext {
                synthesizeLostContextGLError(
                    GLenum(GL_INVALID_OPERATION),
                    ASCIILiteral("restoreContext"),
                    ASCIILiteral("context restoration not allowed")
                )
            }
            return
        }

        maybeRestoreContextSoon(WTF.Seconds(0))
    }

    @cxx
    @implementation
    func stop() {
        if !isContextLost() {
            forceLostContext(WebCore.WebGLRenderingContextBase.SyntheticLostContext)
            destroyGraphicsContextGL()
        }
    }

    /// Exported by WebCore (its C++ declaration is WEBCORE_EXPORT) for Internals and WorkerInternals, so public.
    @cxx
    @implementation
    public func simulateEventForTesting(_ event: WebCore.GraphicsContextGLSimulatedEventForTesting) {
        if let context = m_context.get() {
            context.simulateEventForTesting(event)
        }
    }
}

// MARK: - WebGLRenderingContextBase: wrappers for WebGL2RenderingContext

// The base's protected members that WebGL2RenderingContext's members reach. A subclass's Swift cannot call a protected
// member of its base, even in the file ID's file, so each is wrapped here, on the base, and used only in this file. No
// wrapper returns a reference or pointer into the context, or hands out the lock or a WebGLObjectGraphLockHeld: each
// returns a value or a reference-counted object, sets a value, or deletes, binds or sets under the caller's held.
// FIXME: Remove these wrappers when a Swift extension of a subclass can call its C++ base's protected members.
extension WebCore.WebGLRenderingContextBase {
    /// validateTexture2DBinding: the texture bound to target on the active texture unit, or null after an error.
    @inline(always)
    fileprivate func validatedTexture2DBinding(
        _ functionName: ASCIILiteral,
        _ target: GCGLenum
    ) -> WebCore.RefPtrWebGLTexture {
        validateTexture2DBinding(functionName, target)
    }

    /// validateUniformLocation: location when it belongs to the current program, nil (after an error unless location is
    /// null) otherwise.
    @inline(always)
    fileprivate func validatedUniformLocation(
        _ functionName: ASCIILiteral,
        _ location: WebCore.RefPtrWebGLUniformLocation
    ) -> WebCore.WebGLUniformLocation? {
        validateUniformLocation(functionName, location) ? location.get() : nil
    }

    /// validateSize: whether no size is negative, after an error if one is.
    @inline(always)
    fileprivate func isValidSize(_ functionName: ASCIILiteral, _ x: GCGLint, _ y: GCGLint) -> Bool {
        validateSize(functionName, x, y, 0)
    }

    /// validateForbiddenInternalFormats: whether internalformat is not one WebGL forbids, after an error if it is.
    @inline(always)
    fileprivate func isAllowedInternalFormat(_ functionName: ASCIILiteral, _ internalformat: GCGLenum) -> Bool {
        validateForbiddenInternalFormats(functionName, internalformat)
    }

    /// texImageFunctionName: the name of a texture image function, for errors.
    @inline(always)
    fileprivate static func nameOfTexImageFunction(_ functionID: TexImageFunctionID) -> ASCIILiteral {
        texImageFunctionName(functionID)
    }

    /// The bound renderbuffer, or nil.
    @inline(always)
    fileprivate var boundRenderbuffer: WebCore.WebGLRenderbuffer? {
        m_renderbufferBinding.get()
    }

    /// The texture bound to TEXTURE_2D on the active texture unit, or nil.
    @inline(always)
    fileprivate var activeTexture2DBinding: WebCore.WebGLTexture? {
        m_textureUnits[activeTextureUnitIndex].texture2DBinding.get()
    }

    /// The texture bound to TEXTURE_CUBE_MAP on the active texture unit, or nil.
    @inline(always)
    fileprivate var activeTextureCubeMapBinding: WebCore.WebGLTexture? {
        m_textureUnits[activeTextureUnitIndex].textureCubeMapBinding.get()
    }

    /// The texture bound to TEXTURE_3D on the active texture unit, or nil.
    @inline(always)
    fileprivate var activeTexture3DBinding: WebCore.WebGLTexture? {
        m_textureUnits[activeTextureUnitIndex].texture3DBinding.get()
    }

    /// The texture bound to TEXTURE_2D_ARRAY on the active texture unit, or nil.
    @inline(always)
    fileprivate var activeTexture2DArrayBinding: WebCore.WebGLTexture? {
        m_textureUnits[activeTextureUnitIndex].texture2DArrayBinding.get()
    }

    /// m_maxDrawBuffers, the cached MAX_DRAW_BUFFERS, or 0 before it is cached.
    @inline(always)
    fileprivate var cachedMaxDrawBuffers: GCGLint {
        get { m_maxDrawBuffers }
        set { m_maxDrawBuffers = newValue }
    }

    /// m_maxColorAttachments, the cached MAX_COLOR_ATTACHMENTS, or 0 before it is cached.
    @inline(always)
    fileprivate var cachedMaxColorAttachments: GCGLint {
        get { m_maxColorAttachments }
        set { m_maxColorAttachments = newValue }
    }

    /// m_currentProgram, the program in use, or null.
    @inline(always)
    fileprivate var currentProgram: WebCore.RefPtrWebGLProgram {
        m_currentProgram
    }

    /// m_maxTextureLevel, the level count of a TEXTURE_2D texture.
    @inline(always)
    fileprivate var maxTexture2DLevel: GCGLint {
        m_maxTextureLevel
    }

    /// m_maxCubeMapTextureLevel, the level count of a cube map texture.
    @inline(always)
    fileprivate var maxCubeMapTextureLevel: GCGLint {
        m_maxCubeMapTextureLevel
    }

    /// m_packParameters, the pack pixel store parameters, by value.
    @inline(always)
    fileprivate var packParameters: WebCore.GraphicsContextGL.PixelStoreParameters {
        get { m_packParameters }
        set { m_packParameters = newValue }
    }

    /// m_unpackParameters, the unpack pixel store parameters, by value.
    @inline(always)
    fileprivate var unpackParameters: WebCore.GraphicsContextGL.PixelStoreParameters {
        get { m_unpackParameters }
        set { m_unpackParameters = newValue }
    }

    /// Whether UNPACK_FLIP_Y_WEBGL or UNPACK_PREMULTIPLY_ALPHA_WEBGL is set.
    @inline(always)
    fileprivate var unpackFlipYOrPremultiplyAlpha: Bool {
        m_unpackFlipY || m_unpackPremultiplyAlpha
    }

    /// Whether WEBGL_stencil_texturing is enabled.
    @inline(always)
    fileprivate var isStencilTexturingEnabled: Bool {
        m_webglStencilTexturing.get() != nil
    }

    /// isDefaultFramebufferBoundForRead, which dispatches to the context's override.
    @inline(always)
    fileprivate func defaultFramebufferIsBoundForRead() -> Bool {
        isDefaultFramebufferBoundForRead()
    }

    /// willUpdateDrawingBufferContents for a caller that is not a draw or clear.
    @inline(always)
    fileprivate func willUpdateDrawingBufferContentsForOtherCaller() {
        willUpdateDrawingBufferContents(WebCore.WebGLRenderingContextBase.CallerTypeOther)
    }

    /// ensureDefaultFramebufferSize: false if the context is lost.
    @inline(always)
    fileprivate func didEnsureDefaultFramebufferSize() -> Bool {
        ensureDefaultFramebufferSize()
    }

    /// clearIfComposited for a caller that is not a draw or clear, its result unused.
    @inline(always)
    fileprivate func clearIfCompositedForOtherCaller() {
        _ = clearIfComposited(WebCore.WebGLRenderingContextBase.CallerTypeOther, 0)
    }

    /// validateDefaultFramebufferRead: false after an error if the default framebuffer is read with READ_BUFFER NONE.
    @inline(always)
    fileprivate func isValidDefaultFramebufferRead(_ functionName: ASCIILiteral) -> Bool {
        validateDefaultFramebufferRead(functionName)
    }

    /// Runs body with the default framebuffer prepared for a read of rect when it is bound for read.
    fileprivate func withDefaultFramebufferPreparedForRead(_ rect: WebCore.IntRect, _ body: () -> Void) {
        let needsRebind = prepareDefaultFramebufferForReadIfBoundWithoutRestore(
            WebCore.WebGL2RenderingContextOptionalIntRect(rect)
        )
        defer {
            if needsRebind {
                rebindFramebuffers()
            }
        }
        body()
    }

    /// validateTextureBinding: the texture bound to target on the active texture unit, or null after an error.
    @inline(always)
    fileprivate func validatedTextureBinding(_ functionName: ASCIILiteral, _ target: GCGLenum) -> WebCore.RefPtrWebGLTexture {
        validateTextureBinding(functionName, target)
    }

    /// validateCompressedTexFormat: whether format is an enabled compressed format, after an error if not.
    @inline(always)
    fileprivate func isValidCompressedTexFormat(_ functionName: ASCIILiteral, _ format: GCGLenum) -> Bool {
        validateCompressedTexFormat(functionName, format)
    }

    /// validateTexFunc for an upload from the bound PIXEL_UNPACK_BUFFER.
    @inline(always)
    fileprivate func isValidUnpackBufferTexFunc(
        _ functionID: TexImageFunctionID,
        _ target: GCGLenum,
        _ level: GCGLint,
        _ internalformat: GCGLenum,
        _ width: GCGLsizei,
        _ height: GCGLsizei,
        _ depth: GCGLsizei,
        _ border: GCGLint,
        _ format: GCGLenum,
        _ type: GCGLenum,
        _ xoffset: GCGLint,
        _ yoffset: GCGLint,
        _ zoffset: GCGLint
    ) -> Bool {
        validateTexFunc(
            functionID,
            WebCore.WebGLRenderingContextBase.SourceUnpackBuffer,
            target,
            level,
            internalformat,
            width,
            height,
            depth,
            border,
            format,
            type,
            xoffset,
            yoffset,
            zoffset
        )
    }

    /// validateFramebufferFuncParameters: whether target and attachment fit a framebuffer function, after an error if not.
    @inline(always)
    fileprivate func isValidFramebufferFuncParameters(
        _ functionName: ASCIILiteral,
        _ target: GCGLenum,
        _ attachment: GCGLenum
    ) -> Bool {
        validateFramebufferFuncParameters(functionName, target, attachment)
    }

    /// validateTexFuncLevel: whether level is in range for the target, after an error if not.
    @inline(always)
    fileprivate func isValidTexFuncLevel(_ functionName: ASCIILiteral, _ target: GCGLenum, _ level: GCGLint) -> Bool {
        validateTexFuncLevel(functionName, target, level)
    }

    /// getFramebufferBinding: the framebuffer bound to target, which the context's override picks, or nil.
    @inline(always)
    fileprivate func framebufferBound(to target: GCGLenum) -> WebCore.WebGLFramebuffer? {
        getFramebufferBinding(target)
    }

    /// Deletes object, as deleteObject does, under held, which the C++ caller made holding the object graph lock.
    ///
    /// It uses held for the call and hands out neither held nor the lock.
    @inline(always)
    fileprivate func deleteGraphObject(_ held: WebCore.WebGLObjectGraphLockHeld, _ object: WebCore.WebGLObject?) -> Bool {
        deleteObject(held, object)
    }

    /// m_boundVertexArrayObject, the bound vertex array object, which a context that is not lost always has.
    fileprivate var liveVertexArrayObjectBinding: WebCore.WebGLVertexArrayObjectBase {
        guard let vertexArrayObject = m_boundVertexArrayObject.get() else {
            preconditionFailure("A context that is not lost has a bound vertex array object")
        }
        return vertexArrayObject
    }

    /// m_defaultVertexArrayObject, the default vertex array object, or nil before it is made.
    @inline(always)
    fileprivate var defaultVertexArrayObject: WebCore.WebGLVertexArrayObjectBase? {
        m_defaultVertexArrayObject.get()
    }

    /// Whether framebuffer is the one bound for drawing.
    @inline(always)
    fileprivate func isDrawFramebuffer(_ framebuffer: WebCore.WebGLFramebuffer) -> Bool {
        guard let bound = m_framebufferBinding.get() else {
            return false
        }
        return bound.isSameObject(framebuffer)
    }

    /// Binds framebuffer at target, as setFramebuffer does, under held, which the C++ caller made holding the object
    /// graph lock.
    ///
    /// It uses held for the call and hands out neither held nor the lock.
    @inline(always)
    fileprivate func bindFramebufferObject(
        _ held: WebCore.WebGLObjectGraphLockHeld,
        _ target: GCGLenum,
        _ framebuffer: WebCore.RefPtrWebGLFramebuffer
    ) {
        setFramebuffer(held, target, framebuffer)
    }

    /// Sets m_boundArrayBuffer, the buffer bound to ARRAY_BUFFER, which the caller has checked, under held, as the
    /// collector reads it under the object graph lock.
    ///
    /// It uses held for the call and hands out neither held nor the lock.
    @inline(always)
    fileprivate func setArrayBufferBinding(_ held: WebCore.WebGLObjectGraphLockHeld, _ buffer: WebCore.RefPtrWebGLBuffer) {
        checkObjectGraphLock(held)
        m_boundArrayBuffer.set(buffer)
    }

    /// m_boundArrayBuffer, the buffer bound to ARRAY_BUFFER, or nil.
    @inline(always)
    fileprivate var boundArrayBuffer: WebCore.WebGLBuffer? {
        m_boundArrayBuffer.get()
    }

    /// The size in bytes of one element of vertex attribute type, or 0 for an unknown type.
    @inline(always)
    fileprivate func typeSizeInBytes(_ type: GCGLenum) -> UInt32 {
        sizeInBytes(type)
    }

    /// m_framebufferBinding, the bound draw framebuffer, or nil for the default framebuffer.
    @inline(always)
    fileprivate var drawFramebufferBinding: WebCore.WebGLFramebuffer? {
        m_framebufferBinding.get()
    }

    /// Whether the scissor test is enabled.
    @inline(always)
    fileprivate var isScissorTestEnabled: Bool {
        m_scissorEnabled
    }

    /// The number of vertex attributes, m_vertexAttribValue's size.
    @inline(always)
    fileprivate var vertexAttribCount: Int {
        Int(m_vertexAttribValue.size())
    }

    /// Records the integer value of a vertex attribute, as vertexAttribI4i does in m_vertexAttribValue.
    @inline(always)
    fileprivate func storeVertexAttribInts(_ index: Int, _ x: GCGLint, _ y: GCGLint, _ z: GCGLint, _ w: GCGLint) {
        m_vertexAttribValue[index].type = GLenum(GL_INT)
        m_vertexAttribValue[index].iValue[0] = x
        m_vertexAttribValue[index].iValue[1] = y
        m_vertexAttribValue[index].iValue[2] = z
        m_vertexAttribValue[index].iValue[3] = w
    }

    /// Records the unsigned integer value of a vertex attribute, as vertexAttribI4ui does in m_vertexAttribValue.
    @inline(always)
    fileprivate func storeVertexAttribUints(_ index: Int, _ x: GCGLuint, _ y: GCGLuint, _ z: GCGLuint, _ w: GCGLuint) {
        m_vertexAttribValue[index].type = GLenum(GL_UNSIGNED_INT)
        m_vertexAttribValue[index].uiValue[0] = x
        m_vertexAttribValue[index].uiValue[1] = y
        m_vertexAttribValue[index].uiValue[2] = z
        m_vertexAttribValue[index].uiValue[3] = w
    }

    /// willUpdateDrawingBufferContents, then, with the default framebuffer bound, ensureDefaultFramebufferSize and
    /// clearIfComposited, as a draw or clear does before it reaches the graphics context.
    ///
    /// False if the default framebuffer could not be sized, when the draw or clear does nothing.
    @inline(always)
    fileprivate func prepareDrawingBufferForDrawOrClear() -> Bool {
        willUpdateDrawingBufferContents(WebCore.WebGLRenderingContextBase.CallerTypeDrawOrClear)
        if m_framebufferBinding.get() == nil {
            if !ensureDefaultFramebufferSize() {
                return false
            }
            _ = clearIfComposited(WebCore.WebGLRenderingContextBase.CallerTypeDrawOrClear, 0)
        }
        return true
    }

    /// The index of the active texture unit.
    @inline(always)
    fileprivate var activeTextureUnitIndex: Int {
        Int(m_activeTextureUnit)
    }

    /// The value of integer parameter pname, from the graphics context.
    @inline(always)
    fileprivate func intParameter(_ pname: GCGLenum) -> GCGLint {
        getIntParameter(pname)
    }

    /// The value of unsigned integer parameter pname, from the graphics context.
    @inline(always)
    fileprivate func unsignedIntParameter(_ pname: GCGLenum) -> GCGLuint {
        getUnsignedIntParameter(pname)
    }

    /// The value of boolean parameter pname, from the graphics context.
    @inline(always)
    fileprivate func booleanParameter(_ pname: GCGLenum) -> Bool {
        getBooleanParameter(pname)
    }

    /// The value of float parameter pname, from the graphics context.
    @inline(always)
    fileprivate func floatParameter(_ pname: GCGLenum) -> GCGLfloat {
        getFloatParameter(pname)
    }

    // Whether each extension that WebGL2RenderingContext's members test is enabled.

    @inline(always)
    fileprivate var hasEXTColorBufferFloat: Bool { Bool(fromCxx: m_extColorBufferFloat) }

    @inline(always)
    fileprivate var hasEXTColorBufferHalfFloat: Bool { Bool(fromCxx: m_extColorBufferHalfFloat) }

    @inline(always)
    fileprivate var hasEXTDepthClamp: Bool { Bool(fromCxx: m_extDepthClamp) }

    @inline(always)
    fileprivate var hasEXTDisjointTimerQueryWebGL2: Bool { Bool(fromCxx: m_extDisjointTimerQueryWebGL2) }

    @inline(always)
    fileprivate var hasEXTRenderSnorm: Bool { Bool(fromCxx: m_extRenderSnorm) }

    @inline(always)
    fileprivate var hasEXTTextureFilterAnisotropic: Bool { Bool(fromCxx: m_extTextureFilterAnisotropic) }

    @inline(always)
    fileprivate var hasEXTTextureNorm16: Bool { Bool(fromCxx: m_extTextureNorm16) }

    @inline(always)
    fileprivate var hasOESDrawBuffersIndexed: Bool { Bool(fromCxx: m_oesDrawBuffersIndexed) }

    @inline(always)
    fileprivate var hasOESShaderMultisampleInterpolation: Bool { Bool(fromCxx: m_oesShaderMultisampleInterpolation) }

    @inline(always)
    fileprivate var hasWebGLClipCullDistance: Bool { Bool(fromCxx: m_webglClipCullDistance) }

    @inline(always)
    fileprivate var hasWebGLPolygonMode: Bool { Bool(fromCxx: m_webglPolygonMode) }

    @inline(always)
    fileprivate var hasWebGLProvokingVertex: Bool { Bool(fromCxx: m_webglProvokingVertex) }

    @inline(always)
    fileprivate var hasWebGLRenderSharedExponent: Bool { Bool(fromCxx: m_webglRenderSharedExponent) }
}

// MARK: - WebGLRenderingContextBase: wrappers for the extensions

// The base's protected members that the extensions (OESDrawBuffersIndexed and OESVertexArrayObject) and the base's
// members in WebGLUtilities.swift reach. The extensions are friends of the base in C++, and in Swift these are other
// files, which cannot see a protected member even through the file ID. So each member they reach is wrapped here, on
// the base, and the wrappers are internal rather than fileprivate. No wrapper returns a reference or pointer into the
// context, or hands out the lock or a WebGLObjectGraphLockHeld: each returns a value or a reference-counted object,
// sets a value, or binds the vertex array object under the caller's held.
// FIXME: Remove these wrappers when Swift can call the protected members of a C++ class that befriends the caller.
extension WebCore.WebGLRenderingContextBase {
    /// Records error for functionName, as synthesizeGLError does, and logs description to the console while it may.
    @inline(always)
    func reportGLError(_ error: GCGLenum, _ functionName: ASCIILiteral, _ description: ASCIILiteral) {
        synthesizeGLError(error, functionName, description)
    }

    /// m_colorMask for draw buffer 0, which clearIfComposited restores.
    @inline(always)
    func recordDrawBuffer0ColorMask(_ red: GCGLboolean, _ green: GCGLboolean, _ blue: GCGLboolean, _ alpha: GCGLboolean) {
        m_colorMask[0] = red
        m_colorMask[1] = green
        m_colorMask[2] = blue
        m_colorMask[3] = alpha
    }

    /// Whether object is the bound vertex array object.
    func isBoundVertexArray(_ object: WebCore.WebGLVertexArrayObjectBase) -> Bool {
        guard let bound = m_boundVertexArrayObject.get() else {
            return false
        }
        return bound.isSameObject(object)
    }

    /// Binds object, or the default vertex array object for nil, as setBoundVertexArrayObject does, under held, which
    /// the C++ caller, the WebGL 2 context's or OES_vertex_array_object's, made holding the object graph lock.
    ///
    /// It uses held for the call and hands out neither held nor the lock.
    @inline(always)
    func bindVertexArrayObject(
        _ held: WebCore.WebGLObjectGraphLockHeld,
        _ object: WebCore.WebGLVertexArrayObjectBase?
    ) {
        setBoundVertexArrayObject(held, object)
    }
}

// MARK: - WebGLRenderingContextBase: wrappers for WebGLRenderingContext

// The base's protected members the WebGL 1 context's own members read, which Swift makes private to the base.
// FIXME: Remove these wrappers when a Swift extension of a subclass can call its C++ base's protected members.
extension WebCore.WebGLRenderingContextBase {
    /// Whether the context has what WEBGL_draw_buffers needs, checked once.
    @inline(always)
    fileprivate func isDrawBuffersSupported() -> Bool {
        supportsDrawBuffers()
    }

    /// Whether EXT_sRGB is enabled.
    @inline(always)
    fileprivate var isSRGBEnabled: Bool {
        m_extsRGB.get() != nil
    }

    /// Whether EXT_color_buffer_half_float or WEBGL_color_buffer_float is enabled.
    @inline(always)
    fileprivate var isColorBufferHalfFloatOrFloatEnabled: Bool {
        m_extColorBufferHalfFloat.get() != nil || m_webglColorBufferFloat.get() != nil
    }
}

// MARK: - WebGL2RenderingContext: object deletion

extension WebCore.WebGL2RenderingContext {
    /// deleteSync's body, which the C++ deleteSync calls holding the object graph lock.
    @cxx
    @implementation
    func deleteSyncBody(_ held: WebCore.WebGLObjectGraphLockHeld, _ sync: WebCore.WebGLSync?) {
        checkObjectGraphLock(held)
        _ = deleteGraphObject(held, sync)
    }

    /// deleteSampler's body, which the C++ deleteSampler calls holding the object graph lock: deletes sampler and unbinds
    /// it from every texture unit.
    @cxx
    @implementation
    func deleteSamplerBody(_ held: WebCore.WebGLObjectGraphLockHeld, _ sampler: WebCore.WebGLSampler?) {
        checkObjectGraphLock(held)
        if !deleteGraphObject(held, sampler) {
            return
        }

        // One sampler can be bound to multiple texture units.
        if let sampler {
            for unit in 0..<Int(m_boundSamplers.size()) where m_boundSamplers[unit].get()?.isSameObject(sampler) == true {
                m_boundSamplers[unit] = WebCore.RefPtrWebGLSampler()
            }
        }
    }

    /// deleteTransformFeedback's body, which the C++ deleteTransformFeedback calls holding the object graph lock.
    @cxx
    @implementation
    func deleteTransformFeedbackBody(
        _ held: WebCore.WebGLObjectGraphLockHeld,
        _ feedbackObject: WebCore.WebGLTransformFeedback?
    ) {
        checkObjectGraphLock(held)
        // We have to short-circuit the deletion process if the transform feedback is
        // active. This requires duplication of some validation logic.
        guard let feedbackObject, !isContextLost() else {
            return
        }

        if !feedbackObject.validate(self) {
            reportGLError(GLenum(GL_INVALID_OPERATION), ASCIILiteral("delete"), ASCIILiteral("object does not belong to this context"))
            return
        }

        if feedbackObject.isDeleted() {
            return
        }

        if feedbackObject.isActive() {
            reportGLError(
                GLenum(GL_INVALID_OPERATION),
                ASCIILiteral("deleteTransformFeedback"),
                ASCIILiteral("attempt to delete an active transform feedback object")
            )
            return
        }

        assert(m_defaultTransformFeedback.get()?.isSameObject(feedbackObject) != true)

        if !deleteGraphObject(held, feedbackObject) {
            return
        }

        if let bound = m_boundTransformFeedback.get(), bound.isSameObject(feedbackObject) {
            m_boundTransformFeedback.set(m_defaultTransformFeedback)
        }
    }

    /// deleteVertexArray's body, which the C++ deleteVertexArray calls holding the object graph lock.
    @cxx
    @implementation
    func deleteVertexArrayBody(_ held: WebCore.WebGLObjectGraphLockHeld, _ arrayObject: WebCore.WebGLVertexArrayObject?) {
        checkObjectGraphLock(held)
        // validateWebGLObject generates an error if the object has already been
        // deleted, so we must replicate most of its checks here.
        guard let arrayObject, !isContextLost() else {
            return
        }

        if !arrayObject.validate(self) {
            reportGLError(GLenum(GL_INVALID_OPERATION), ASCIILiteral("delete"), ASCIILiteral("object does not belong to this context"))
            return
        }

        if arrayObject.isDeleted() {
            return
        }

        if !arrayObject.isDefaultObject(), isBoundVertexArray(arrayObject) {
            // The default VAO was removed in OpenGL 3.3 but not from WebGL 2; bind the default for WebGL to use.
            guard let defaultObject = defaultVertexArrayObject else {
                preconditionFailure("A WebGL 2 context has a default vertex array object")
            }
            liveGraphicsContextGL.bindVertexArray(defaultObject.object())
            bindVertexArrayObject(held, defaultObject)
        }

        arrayObject.deleteObject(held, liveGraphicsContextGL)
    }

    /// deleteFramebuffer's body, which the C++ deleteFramebuffer calls holding the object graph lock.
    @cxx
    @implementation
    func deleteFramebufferBody(_ held: WebCore.WebGLObjectGraphLockHeld, _ framebuffer: WebCore.WebGLFramebuffer?) {
        checkObjectGraphLock(held)
        #if ENABLE_WEBXR
        if let framebuffer, framebuffer.isOpaque() {
            reportGLError(
                GLenum(GL_INVALID_OPERATION),
                ASCIILiteral("deleteFramebuffer"),
                ASCIILiteral("An opaque framebuffer can't be deleted")
            )
            return
        }
        #endif

        // deleteObject returns false for a null framebuffer.
        guard deleteGraphObject(held, framebuffer), let framebuffer else {
            return
        }

        if let read = m_readFramebufferBinding.get(), read.isSameObject(framebuffer) {
            m_readFramebufferBinding.set(WebCore.RefPtrWebGLFramebuffer())
            if isDrawFramebuffer(framebuffer) {
                bindFramebufferObject(held, GLenum(GL_FRAMEBUFFER), WebCore.RefPtrWebGLFramebuffer())
            } else {
                bindFramebufferObject(held, GLenum(GL_READ_FRAMEBUFFER), WebCore.RefPtrWebGLFramebuffer())
            }
        } else if isDrawFramebuffer(framebuffer) {
            bindFramebufferObject(held, GLenum(GL_DRAW_FRAMEBUFFER), WebCore.RefPtrWebGLFramebuffer())
        }
    }

    /// deleteQuery's body, which the C++ deleteQuery calls holding the object graph lock.
    @cxx
    @implementation
    func deleteQueryBody(_ held: WebCore.WebGLObjectGraphLockHeld, _ query: WebCore.WebGLQuery?) {
        checkObjectGraphLock(held)
        guard !isContextLost(), let query, query.object() != 0,
            isValidObject(ASCIILiteral("deleteQuery"), query as WebCore.WebGLObject, isUsable: query.isUsable())
        else {
            return
        }
        if query.target() != 0,
            let index = (0..<Int(m_activeQueries.size())).first(where: { m_activeQueries[$0].get()?.isSameObject(query) == true })
        {
            liveGraphicsContextGL.endQuery(query.target())
            m_activeQueries[index] = WebCore.RefPtrWebGLQuery()
        }
        _ = deleteGraphObject(held, query)
    }
}

// MARK: - WebGL2RenderingContext: binding

extension WebCore.WebGL2RenderingContext {
    /// The bound transform feedback object, which a WebGL 2 context that is not lost always has.
    fileprivate var boundTransformFeedback: WebCore.WebGLTransformFeedback {
        guard let transformFeedback = m_boundTransformFeedback.get() else {
            preconditionFailure("A WebGL 2 context has a bound transform feedback object")
        }
        return transformFeedback
    }

    /// Whether the buffer is the one bound at the binding point.
    @inline(always)
    private func isBound(_ buffer: WebCore.WebGLBuffer, _ binding: WebCore.WebGLBuffer?) -> Bool {
        guard let binding else {
            return false
        }
        return buffer.isSameObject(binding as WebCore.WebGLObject)
    }

    /// bindSampler's body, which the C++ bindSampler calls holding the object graph lock.
    @cxx
    @implementation
    func bindSamplerBody(_ held: WebCore.WebGLObjectGraphLockHeld, _ unit: GCGLuint, _ sampler: WebCore.WebGLSampler?) {
        checkObjectGraphLock(held)
        guard !isContextLost() else {
            return
        }
        let functionName = ASCIILiteral("bindSampler")
        if let sampler, !isValidObject(functionName, sampler as WebCore.WebGLObject, isUsable: sampler.isUsable()) {
            return
        }
        if unit >= m_boundSamplers.size() {
            reportGLError(GLenum(GL_INVALID_VALUE), functionName, ASCIILiteral("invalid texture unit"))
            return
        }

        let bound = m_boundSamplers[Int(unit)].get()
        let isAlreadyBound =
            if let bound, let sampler {
                bound.isSameObject(sampler)
            } else {
                bound == nil && sampler == nil
            }
        if isAlreadyBound {
            return
        }
        liveGraphicsContextGL.bindSampler(unit, sampler?.object() ?? 0)
        m_boundSamplers[Int(unit)] = WebCore.RefPtrWebGLSampler(sampler)
    }

    /// bindTransformFeedback's body, which the C++ bindTransformFeedback calls holding the object graph lock.
    @cxx
    @implementation
    func bindTransformFeedbackBody(
        _ held: WebCore.WebGLObjectGraphLockHeld,
        _ target: GCGLenum,
        _ feedbackObject: WebCore.WebGLTransformFeedback?
    ) {
        checkObjectGraphLock(held)
        guard !isContextLost() else {
            return
        }
        let functionName = ASCIILiteral("bindTransformFeedback")
        if let feedbackObject,
            !isValidObject(functionName, feedbackObject as WebCore.WebGLObject, isUsable: feedbackObject.isUsable())
        {
            return
        }

        if target != GLenum(GL_TRANSFORM_FEEDBACK) {
            reportGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("target must be TRANSFORM_FEEDBACK"))
            return
        }
        let current = boundTransformFeedback
        if current.isActive() && !current.isPaused() {
            reportGLError(GLenum(GL_INVALID_OPERATION), functionName, ASCIILiteral("transform feedback is active and not paused"))
            return
        }

        let toBeBound: WebCore.WebGLTransformFeedback
        if let feedbackObject {
            toBeBound = feedbackObject
        } else {
            guard let defaultObject = m_defaultTransformFeedback.get() else {
                preconditionFailure("A WebGL 2 context has a default transform feedback object")
            }
            toBeBound = defaultObject
        }
        liveGraphicsContextGL.bindTransformFeedback(target, toBeBound.object())
        m_boundTransformFeedback.set(WebCore.RefPtrWebGLTransformFeedback(toBeBound))
    }

    /// bindVertexArray's body, which the C++ bindVertexArray calls holding the object graph lock.
    @cxx
    @implementation
    func bindVertexArrayBody(_ held: WebCore.WebGLObjectGraphLockHeld, _ arrayObject: WebCore.WebGLVertexArrayObject?) {
        checkObjectGraphLock(held)
        guard !isContextLost() else {
            return
        }
        if let arrayObject,
            !isValidObject(
                ASCIILiteral("bindVertexArray"),
                arrayObject as WebCore.WebGLObject,
                isUsable: arrayObject.isUsable()
            )
        {
            return
        }

        if let arrayObject, !arrayObject.isDefaultObject(), arrayObject.object() != 0 {
            liveGraphicsContextGL.bindVertexArray(arrayObject.object())
            bindVertexArrayObject(held, arrayObject)
        } else {
            guard let defaultObject = defaultVertexArrayObject else {
                preconditionFailure("A WebGL 2 context has a default vertex array object")
            }
            liveGraphicsContextGL.bindVertexArray(defaultObject.object())
            bindVertexArrayObject(held, defaultObject)
        }
    }

    /// bindFramebuffer's body, which the C++ bindFramebuffer calls holding the object graph lock.
    @cxx
    @implementation
    func bindFramebufferBody(_ held: WebCore.WebGLObjectGraphLockHeld, _ target: GCGLenum, _ buffer: WebCore.WebGLFramebuffer?) {
        checkObjectGraphLock(held)
        guard !isContextLost() else {
            return
        }
        let functionName = ASCIILiteral("bindFramebuffer")
        if let buffer, !isValidObject(functionName, buffer as WebCore.WebGLObject, isUsable: buffer.isUsable()) {
            return
        }

        let binding = WebCore.RefPtrWebGLFramebuffer(buffer)
        switch target {
        case GLenum(GL_DRAW_FRAMEBUFFER):
            break
        case GLenum(GL_FRAMEBUFFER), GLenum(GL_READ_FRAMEBUFFER):
            m_readFramebufferBinding.set(binding)
        default:
            reportGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("invalid target"))
            return
        }

        bindFramebufferObject(held, target, binding)
    }

    @cxx
    @implementation
    override func rebindFramebuffers() {
        guard let graphicsContext = graphicsContextGL() else {
            return
        }
        let defaultFBO = defaultFramebufferObjectOrZero()
        graphicsContext.bindFramebuffer(GLenum(GL_READ_FRAMEBUFFER), m_readFramebufferBinding.get()?.object() ?? defaultFBO)
        graphicsContext.bindFramebuffer(GLenum(GL_DRAW_FRAMEBUFFER), drawFramebufferBinding?.object() ?? defaultFBO)
    }

    @cxx
    @implementation
    func bindBufferBase(_ target: GCGLenum, _ index: GCGLuint, _ buffer: WebCore.RefPtrWebGLBuffer) {
        let bufferObject = buffer.get()?.object() ?? 0
        if setIndexedBufferBinding(ASCIILiteral("bindBufferBase"), target, index, buffer) {
            liveGraphicsContextGL.bindBufferBase(target, index, bufferObject)
        }
    }

    @cxx
    @implementation
    func bindBufferRange(
        _ target: GCGLenum,
        _ index: GCGLuint,
        _ buffer: WebCore.RefPtrWebGLBuffer,
        _ offset: GCGLint64,
        _ size: GCGLint64
    ) {
        if target == GLenum(GL_TRANSFORM_FEEDBACK_BUFFER) && (offset % 4 != 0 || size % 4 != 0) {
            reportGLError(GLenum(GL_INVALID_VALUE), ASCIILiteral("bindBufferRange"), ASCIILiteral("invalid offset or size"))
            return
        }
        // The alignment is 0 in a context whose creation failed; only a zero offset is a multiple of it then.
        let alignment = GCGLint64(m_uniformBufferOffsetAlignment)
        if target == GLenum(GL_UNIFORM_BUFFER) && offset.remainderReportingOverflow(dividingBy: alignment).partialValue != 0 {
            reportGLError(GLenum(GL_INVALID_VALUE), ASCIILiteral("bindBufferRange"), ASCIILiteral("invalid offset"))
            return
        }
        let bufferObject = buffer.get()?.object() ?? 0
        if setIndexedBufferBinding(ASCIILiteral("bindBufferRange"), target, index, buffer) {
            liveGraphicsContextGL.bindBufferRange(target, index, bufferObject, GCGLintptr(offset), GCGLsizeiptr(size))
        }
    }

    /// setIndexedBufferBinding's body, which the C++ setIndexedBufferBinding calls holding the object graph lock: false
    /// after an error.
    @cxx
    @implementation
    func setIndexedBufferBindingBody(
        _ held: WebCore.WebGLObjectGraphLockHeld,
        _ functionName: ASCIILiteral,
        _ target: GCGLenum,
        _ index: GCGLuint,
        _ buffer: WebCore.RefPtrWebGLBuffer
    ) -> Bool {
        checkObjectGraphLock(held)
        guard !isContextLost() else {
            return false
        }
        if let object = buffer.get(), !isValidObject(functionName, object as WebCore.WebGLObject, isUsable: object.isUsable()) {
            return false
        }

        switch target {
        case GLenum(GL_TRANSFORM_FEEDBACK_BUFFER):
            if boundTransformFeedback.isActive() {
                reportGLError(GLenum(GL_INVALID_OPERATION), functionName, ASCIILiteral("transform feedback is active"))
                return false
            }
            if index >= m_maxTransformFeedbackSeparateAttribs {
                reportGLError(GLenum(GL_INVALID_VALUE), functionName, ASCIILiteral("index out of range"))
                return false
            }
        case GLenum(GL_UNIFORM_BUFFER):
            if Int(index) >= Int(m_boundIndexedUniformBuffers.size()) {
                reportGLError(GLenum(GL_INVALID_VALUE), functionName, ASCIILiteral("index out of range"))
                return false
            }
        default:
            reportGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("invalid target"))
            return false
        }

        if !validateAndCacheBufferBindingBody(held, functionName, target, buffer) {
            return false
        }

        switch target {
        case GLenum(GL_TRANSFORM_FEEDBACK_BUFFER):
            boundTransformFeedback.setBoundIndexedTransformFeedbackBuffer(held, index, buffer)
        case GLenum(GL_UNIFORM_BUFFER):
            m_boundIndexedUniformBuffers[Int(index)].set(buffer)
        default:
            reportGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("invalid target"))
            return false
        }
        return true
    }

    /// validateAndCacheBufferBinding's body, which the C++ override calls with a WebGLObjectGraphLockHeld for the locker
    /// it was given.
    @cxx
    @implementation
    func validateAndCacheBufferBindingBody(
        _ held: WebCore.WebGLObjectGraphLockHeld,
        _ functionName: ASCIILiteral,
        _ target: GCGLenum,
        _ buffer: WebCore.RefPtrWebGLBuffer
    ) -> Bool {
        checkObjectGraphLock(held)
        if !isWebGL2BufferTarget(functionName, target) {
            return false
        }

        if let object = buffer.get(), !validateBufferTargetCompatibility(functionName, target, object) {
            return false
        }

        switch target {
        case GLenum(GL_ARRAY_BUFFER):
            setArrayBufferBinding(held, buffer)
        case GLenum(GL_COPY_READ_BUFFER):
            m_boundCopyReadBuffer.set(buffer)
        case GLenum(GL_COPY_WRITE_BUFFER):
            m_boundCopyWriteBuffer.set(buffer)
        case GLenum(GL_ELEMENT_ARRAY_BUFFER):
            let arrayObject = liveVertexArrayObjectBinding
            arrayObject.setElementArrayBufferBody(held, buffer)
        case GLenum(GL_PIXEL_PACK_BUFFER):
            m_boundPixelPackBuffer.set(buffer)
        case GLenum(GL_PIXEL_UNPACK_BUFFER):
            m_boundPixelUnpackBuffer.set(buffer)
        case GLenum(GL_TRANSFORM_FEEDBACK_BUFFER):
            m_boundTransformFeedbackBuffer.set(buffer)
        case GLenum(GL_UNIFORM_BUFFER):
            m_boundUniformBuffer.set(buffer)
        default:
            assertionFailure()
        }
        return true
    }

    /// uncacheDeletedBuffer's body, which the C++ override calls with a WebGLObjectGraphLockHeld for the locker it was
    /// given, before it calls the base's.
    @cxx
    @implementation
    func uncacheDeletedBufferBody(_ held: WebCore.WebGLObjectGraphLockHeld, _ deleted: WebCore.WebGLBuffer) {
        checkObjectGraphLock(held)

        // Each binding point is its own C++ type, so the helper takes what the binding holds and how to clear it.
        func clearIfBound(_ bound: WebCore.WebGLBuffer?, _ clearBinding: () -> Void) {
            if isBound(deleted, bound) {
                clearBinding()
            }
        }
        clearIfBound(m_boundCopyReadBuffer.get()) { m_boundCopyReadBuffer.set(WebCore.RefPtrWebGLBuffer()) }
        clearIfBound(m_boundCopyWriteBuffer.get()) { m_boundCopyWriteBuffer.set(WebCore.RefPtrWebGLBuffer()) }
        clearIfBound(m_boundPixelPackBuffer.get()) { m_boundPixelPackBuffer.set(WebCore.RefPtrWebGLBuffer()) }
        clearIfBound(m_boundPixelUnpackBuffer.get()) { m_boundPixelUnpackBuffer.set(WebCore.RefPtrWebGLBuffer()) }
        clearIfBound(m_boundTransformFeedbackBuffer.get()) { m_boundTransformFeedbackBuffer.set(WebCore.RefPtrWebGLBuffer()) }
        clearIfBound(m_boundUniformBuffer.get()) { m_boundUniformBuffer.set(WebCore.RefPtrWebGLBuffer()) }
        boundTransformFeedback.unbindBufferBody(held, deleted)

        for index in 0..<Int(m_boundIndexedUniformBuffers.size()) where isBound(deleted, m_boundIndexedUniformBuffers[index].get()) {
            m_boundIndexedUniformBuffers[index].set(WebCore.RefPtrWebGLBuffer())
        }
    }
}

// MARK: - WebGL2RenderingContext: buffers

extension WebCore.WebGL2RenderingContext {
    @cxx
    @implementation
    override func validateBufferTarget(_ functionName: ASCIILiteral, _ target: GCGLenum) -> Bool {
        isWebGL2BufferTarget(functionName, target)
    }

    /// Whether target is a WebGL 2 buffer target, as the WebGL 2 validateBufferTarget checks.
    ///
    /// That member is private to the context, so the Swift bodies in this file call this.
    @inline(always)
    fileprivate func isWebGL2BufferTarget(_ functionName: ASCIILiteral, _ target: GCGLenum) -> Bool {
        switch target {
        case GLenum(GL_ARRAY_BUFFER), GLenum(GL_COPY_READ_BUFFER), GLenum(GL_COPY_WRITE_BUFFER), GLenum(GL_ELEMENT_ARRAY_BUFFER),
            GLenum(GL_PIXEL_PACK_BUFFER), GLenum(GL_PIXEL_UNPACK_BUFFER), GLenum(GL_TRANSFORM_FEEDBACK_BUFFER),
            GLenum(GL_UNIFORM_BUFFER):
            return true
        default:
            reportGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("invalid target"))
            return false
        }
    }

    @cxx
    @implementation
    func validateBufferTargetCompatibility(
        _ functionName: ASCIILiteral,
        _ target: GCGLenum,
        _ buffer: WebCore.WebGLBuffer
    ) -> Bool {
        switch buffer.getTarget() {
        case GLenum(GL_ELEMENT_ARRAY_BUFFER):
            switch target {
            case GLenum(GL_ARRAY_BUFFER), GLenum(GL_PIXEL_PACK_BUFFER), GLenum(GL_PIXEL_UNPACK_BUFFER),
                GLenum(GL_TRANSFORM_FEEDBACK_BUFFER), GLenum(GL_UNIFORM_BUFFER):
                reportGLError(
                    GLenum(GL_INVALID_OPERATION),
                    functionName,
                    ASCIILiteral("element array buffers can not be bound to a different target")
                )
                return false
            default:
                break
            }
        case GLenum(GL_ARRAY_BUFFER), GLenum(GL_COPY_READ_BUFFER), GLenum(GL_COPY_WRITE_BUFFER), GLenum(GL_PIXEL_PACK_BUFFER),
            GLenum(GL_PIXEL_UNPACK_BUFFER), GLenum(GL_UNIFORM_BUFFER), GLenum(GL_TRANSFORM_FEEDBACK_BUFFER):
            if target == GLenum(GL_ELEMENT_ARRAY_BUFFER) {
                reportGLError(
                    GLenum(GL_INVALID_OPERATION),
                    functionName,
                    ASCIILiteral(
                        "buffers bound to non ELEMENT_ARRAY_BUFFER targets can not be bound to ELEMENT_ARRAY_BUFFER target"
                    )
                )
                return false
            }
        default:
            break
        }
        return true
    }

    @cxx
    @implementation
    override func validateBufferDataParameters(
        _ functionName: ASCIILiteral,
        _ target: GCGLenum,
        _ usage: GCGLenum
    ) -> WebCore.RefPtrWebGLBuffer {
        boundBufferForData(functionName, target, usage: usage)
    }

    @cxx
    @implementation
    override func validateBufferDataTarget(_ functionName: ASCIILiteral, _ target: GCGLenum) -> WebCore.RefPtrWebGLBuffer {
        boundBufferForData(functionName, target)
    }

    /// validateBufferDataParameters's body, which this file calls directly, as boundBufferForData(_:_:) is
    /// validateBufferDataTarget's.
    fileprivate func boundBufferForData(
        _ functionName: ASCIILiteral,
        _ target: GCGLenum,
        usage: GCGLenum
    ) -> WebCore.RefPtrWebGLBuffer {
        let buffer = boundBufferForData(functionName, target)
        if buffer.get() == nil {
            return WebCore.RefPtrWebGLBuffer()
        }
        switch usage {
        case GLenum(GL_STREAM_DRAW), GLenum(GL_STATIC_DRAW), GLenum(GL_DYNAMIC_DRAW), GLenum(GL_STREAM_COPY),
            GLenum(GL_STATIC_COPY), GLenum(GL_DYNAMIC_COPY), GLenum(GL_STREAM_READ), GLenum(GL_STATIC_READ),
            GLenum(GL_DYNAMIC_READ):
            return buffer
        default:
            reportGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("invalid usage"))
            return WebCore.RefPtrWebGLBuffer()
        }
    }

    /// validateBufferDataTarget's body, which this file calls directly: Swift cannot call an override of the base's
    /// protected member, and the class is final, so the virtual call reaches this body too.
    fileprivate func boundBufferForData(_ functionName: ASCIILiteral, _ target: GCGLenum) -> WebCore.RefPtrWebGLBuffer {
        let vertexArrayObject = liveVertexArrayObjectBinding
        let bound: WebCore.WebGLBuffer?
        switch target {
        case GLenum(GL_ELEMENT_ARRAY_BUFFER):
            bound = vertexArrayObject.getElementArrayBuffer()
        case GLenum(GL_ARRAY_BUFFER):
            bound = boundArrayBuffer
        case GLenum(GL_COPY_READ_BUFFER):
            bound = m_boundCopyReadBuffer.get()
        case GLenum(GL_COPY_WRITE_BUFFER):
            bound = m_boundCopyWriteBuffer.get()
        case GLenum(GL_PIXEL_PACK_BUFFER):
            bound = m_boundPixelPackBuffer.get()
        case GLenum(GL_PIXEL_UNPACK_BUFFER):
            bound = m_boundPixelUnpackBuffer.get()
        case GLenum(GL_TRANSFORM_FEEDBACK_BUFFER):
            bound = m_boundTransformFeedbackBuffer.get()
        case GLenum(GL_UNIFORM_BUFFER):
            bound = m_boundUniformBuffer.get()
        default:
            reportGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("invalid target"))
            return WebCore.RefPtrWebGLBuffer()
        }
        guard let buffer = bound else {
            reportGLError(GLenum(GL_INVALID_OPERATION), functionName, ASCIILiteral("no buffer"))
            return WebCore.RefPtrWebGLBuffer()
        }
        let transformFeedback = boundTransformFeedback
        if transformFeedback.hasBoundIndexedTransformFeedbackBuffer(buffer) {
            assert(!isBound(buffer, vertexArrayObject.getElementArrayBuffer()))
            let uniformBufferIndices = 0..<Int(m_boundIndexedUniformBuffers.size())
            let boundAsIndexedUniformBuffer = uniformBufferIndices.contains {
                isBound(buffer, m_boundIndexedUniformBuffers[$0].get())
            }
            if boundAsIndexedUniformBuffer || vertexArrayObject.hasArrayBuffer(buffer) || isBound(buffer, boundArrayBuffer)
                || isBound(buffer, m_boundCopyReadBuffer.get()) || isBound(buffer, m_boundCopyWriteBuffer.get())
                || isBound(buffer, m_boundPixelPackBuffer.get()) || isBound(buffer, m_boundPixelUnpackBuffer.get())
                || isBound(buffer, m_boundUniformBuffer.get())
            {
                reportGLError(
                    GLenum(GL_INVALID_OPERATION),
                    functionName,
                    ASCIILiteral("buffer is bound to an indexed transform feedback binding point and some other binding point")
                )
                return WebCore.RefPtrWebGLBuffer()
            }
        }
        return WebCore.RefPtrWebGLBuffer(buffer)
    }

    /// bufferData's body, which the C++ bufferData calls with the bytes of the source lent.
    @cxx
    @implementation
    func bufferDataBody(_ target: GCGLenum, _ data: WebCore.WebGLLentBytes, _ usage: GCGLenum) {
        guard !isContextLost() else {
            return
        }
        if boundBufferForData(ASCIILiteral("bufferData"), target, usage: usage).get() == nil {
            return
        }

        let bytes: Span<UInt8> = data.span()
        liveGraphicsContextGL.bufferData(target, bytes, usage)
    }

    /// bufferSubData's body, which the C++ bufferSubData calls with the bytes of the source lent.
    @cxx
    @implementation
    func bufferSubDataBody(_ target: GCGLenum, _ offset: CLongLong, _ data: WebCore.WebGLLentBytes) {
        let functionName = ASCIILiteral("bufferSubData")
        guard !isContextLost() else {
            return
        }
        if boundBufferForData(functionName, target, usage: GLenum(GL_STATIC_DRAW)).get() == nil {
            return
        }
        if offset < 0 {
            reportGLError(GLenum(GL_INVALID_VALUE), functionName, ASCIILiteral("offset < 0"))
            return
        }

        let bytes: Span<UInt8> = data.span()
        liveGraphicsContextGL.bufferSubData(target, GCGLintptr(truncatingIfNeeded: offset), bytes)
    }

    @cxx
    @implementation
    func copyBufferSubData(
        _ readTarget: GCGLenum,
        _ writeTarget: GCGLenum,
        _ readOffset: GCGLint64,
        _ writeOffset: GCGLint64,
        _ size: GCGLint64
    ) {
        let functionName = ASCIILiteral("copyBufferSubData")
        guard !isContextLost() else {
            return
        }

        let readBuffer = boundBufferForData(functionName, readTarget)
        guard let readObject = readBuffer.get() else {
            return
        }

        let writeBuffer = boundBufferForData(functionName, writeTarget)
        guard let writeObject = writeBuffer.get() else {
            return
        }

        if readOffset < 0 || writeOffset < 0 || size < 0 {
            reportGLError(GLenum(GL_INVALID_VALUE), functionName, ASCIILiteral("offset < 0"))
            return
        }

        let elementArrayBuffer = GLenum(GL_ELEMENT_ARRAY_BUFFER)
        if (readObject.getTarget() == elementArrayBuffer && writeObject.getTarget() != elementArrayBuffer)
            || (writeObject.getTarget() == elementArrayBuffer && readObject.getTarget() != elementArrayBuffer)
        {
            reportGLError(
                GLenum(GL_INVALID_OPERATION),
                functionName,
                ASCIILiteral("Cannot copy into an element buffer destination from a non-element buffer source")
            )
            return
        }

        guard let checkedReadOffset = GCGLintptr(exactly: readOffset), let checkedWriteOffset = GCGLintptr(exactly: writeOffset),
            let checkedSize = GCGLsizeiptr(exactly: size)
        else {
            reportGLError(GLenum(GL_INVALID_VALUE), functionName, ASCIILiteral("Offset or size is too big"))
            return
        }

        liveGraphicsContextGL.copyBufferSubData(readTarget, writeTarget, checkedReadOffset, checkedWriteOffset, checkedSize)
    }
}

// MARK: - WebGL2RenderingContext: textures and samplers

extension WebCore.WebGL2RenderingContext {
    @cxx
    @implementation
    override func validateTexImageBinding(
        _ functionID: WebCore.WebGLRenderingContextBase.TexImageFunctionID,
        _ target: GCGLenum
    ) -> WebCore.RefPtrWebGLTexture {
        let functionName = WebCore.WebGLRenderingContextBase.nameOfTexImageFunction(functionID)
        if functionID == .image3D || functionID == .subImage3D {
            return validateTexture3DBinding(functionName, target)
        }
        return validatedTexture2DBinding(functionName, target)
    }

    @cxx
    @implementation
    func validateTextureStorage2DBinding(_ functionName: ASCIILiteral, _ target: GCGLenum) -> WebCore.RefPtrWebGLTexture {
        let texture: WebCore.WebGLTexture?
        switch target {
        case GLenum(GL_TEXTURE_2D):
            texture = activeTexture2DBinding
        case GLenum(GL_TEXTURE_CUBE_MAP):
            texture = activeTextureCubeMapBinding
        default:
            reportGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("invalid texture target"))
            return WebCore.RefPtrWebGLTexture()
        }
        if texture == nil {
            reportGLError(GLenum(GL_INVALID_OPERATION), functionName, ASCIILiteral("no texture"))
        }
        return WebCore.RefPtrWebGLTexture(texture)
    }

    @cxx
    @implementation
    func validateTexture3DBinding(_ functionName: ASCIILiteral, _ target: GCGLenum) -> WebCore.RefPtrWebGLTexture {
        let texture: WebCore.WebGLTexture?
        switch target {
        case GLenum(GL_TEXTURE_2D_ARRAY):
            texture = activeTexture2DArrayBinding
        case GLenum(GL_TEXTURE_3D):
            texture = activeTexture3DBinding
        default:
            reportGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("invalid texture target"))
            return WebCore.RefPtrWebGLTexture()
        }
        if texture == nil {
            reportGLError(GLenum(GL_INVALID_OPERATION), functionName, ASCIILiteral("no texture bound to target"))
        }
        return WebCore.RefPtrWebGLTexture(texture)
    }

    @cxx
    @implementation
    func validateTexFuncLayer(_ functionName: ASCIILiteral, _ texTarget: GCGLenum, _ layer: GCGLint) -> Bool {
        if layer < 0 {
            reportGLError(GLenum(GL_INVALID_VALUE), functionName, ASCIILiteral("layer out of range"))
            return false
        }
        switch texTarget {
        case GLenum(GL_TEXTURE_3D):
            if layer > m_max3DTextureSize - 1 {
                reportGLError(GLenum(GL_INVALID_VALUE), functionName, ASCIILiteral("layer out of range"))
                return false
            }
        case GLenum(GL_TEXTURE_2D_ARRAY):
            if layer > m_maxArrayTextureLayers - 1 {
                reportGLError(GLenum(GL_INVALID_VALUE), functionName, ASCIILiteral("layer out of range"))
                return false
            }
        default:
            assertionFailure("validateTexFuncLayer takes a 3D or 2D array target")
            return false
        }
        return true
    }

    @cxx
    @implementation
    override func maxTextureLevelForTarget(_ target: GCGLenum) -> GCGLint {
        switch target {
        case GLenum(GL_TEXTURE_3D):
            return m_max3DTextureLevel
        case GLenum(GL_TEXTURE_2D_ARRAY):
            return maxTexture2DLevel
        // The base's cases: Swift cannot call the base's protected member through super.
        // FIXME: Call super.maxTextureLevelForTarget when Swift can call a C++ base's protected member through super.
        case GLenum(GL_TEXTURE_2D):
            return maxTexture2DLevel
        case GLenum(GL_TEXTURE_CUBE_MAP_POSITIVE_X), GLenum(GL_TEXTURE_CUBE_MAP_NEGATIVE_X),
            GLenum(GL_TEXTURE_CUBE_MAP_POSITIVE_Y), GLenum(GL_TEXTURE_CUBE_MAP_NEGATIVE_Y),
            GLenum(GL_TEXTURE_CUBE_MAP_POSITIVE_Z), GLenum(GL_TEXTURE_CUBE_MAP_NEGATIVE_Z):
            return maxCubeMapTextureLevel
        default:
            return 0
        }
    }

    @cxx
    @implementation
    func texStorage2D(
        _ target: GCGLenum,
        _ levels: GCGLsizei,
        _ internalFormat: GCGLenum,
        _ width: GCGLsizei,
        _ height: GCGLsizei
    ) {
        guard !isContextLost() else {
            return
        }
        if validateTextureStorage2DBinding(ASCIILiteral("texStorage2D"), target).get() == nil {
            return
        }
        if !isAllowedInternalFormat(ASCIILiteral("texStorage2D"), internalFormat) {
            return
        }
        liveGraphicsContextGL.texStorage2D(target, levels, internalFormat, width, height)
    }

    @cxx
    @implementation
    func texStorage3D(
        _ target: GCGLenum,
        _ levels: GCGLsizei,
        _ internalFormat: GCGLenum,
        _ width: GCGLsizei,
        _ height: GCGLsizei,
        _ depth: GCGLsizei
    ) {
        guard !isContextLost() else {
            return
        }
        if validateTexture3DBinding(ASCIILiteral("texStorage3D"), target).get() == nil {
            return
        }
        if !isAllowedInternalFormat(ASCIILiteral("texStorage3D"), internalFormat) {
            return
        }
        liveGraphicsContextGL.texStorage3D(target, levels, internalFormat, width, height, depth)
    }

    @cxx
    @implementation
    func getTextureSourceSubRectangle(_ width: GCGLsizei, _ height: GCGLsizei) -> WebCore.IntRect {
        let parameters = unpackParameters
        return WebCore.IntRect(parameters.skipPixels, parameters.skipRows, width, height)
    }

    @cxx
    @implementation
    override func pixelStorei(_ pname: GCGLenum, _ param: GCGLint) {
        guard !isContextLost() else {
            return
        }
        if param < 0 {
            reportGLError(GLenum(GL_INVALID_VALUE), ASCIILiteral("pixelStorei"), ASCIILiteral("negative value"))
            return
        }
        switch pname {
        case GLenum(GL_PACK_ROW_LENGTH):
            packParameters.rowLength = param
            return // Not sent to context, handled locally.
        case GLenum(GL_PACK_SKIP_PIXELS):
            packParameters.skipPixels = param
            return // Not sent to context, handled locally.
        case GLenum(GL_PACK_SKIP_ROWS):
            packParameters.skipRows = param
            return // Not sent to context, handled locally.
        case GLenum(GL_UNPACK_ROW_LENGTH):
            unpackParameters.rowLength = param
        case GLenum(GL_UNPACK_IMAGE_HEIGHT):
            unpackParameters.imageHeight = param
        case GLenum(GL_UNPACK_SKIP_PIXELS):
            unpackParameters.skipPixels = param
        case GLenum(GL_UNPACK_SKIP_ROWS):
            unpackParameters.skipRows = param
        case GLenum(GL_UNPACK_SKIP_IMAGES):
            unpackParameters.skipImages = param
        default:
            super.pixelStorei(pname, param)
            return
        }
        liveGraphicsContextGL.pixelStorei(pname, param)
    }

    @cxx
    @implementation
    override func getTexParameter(_ target: GCGLenum, _ pname: GCGLenum) -> WebCore.WebGLAny {
        let functionName = ASCIILiteral("getTexParameter")
        guard !isContextLost(), validatedTextureBinding(functionName, target).get() != nil else {
            return WebCore.webGLAnyNull()
        }
        switch pname {
        case GLenum(GL_TEXTURE_BASE_LEVEL), GLenum(GL_TEXTURE_MAX_LEVEL), GLenum(GL_TEXTURE_COMPARE_FUNC),
            GLenum(GL_TEXTURE_COMPARE_MODE), GLenum(GL_TEXTURE_IMMUTABLE_LEVELS), GLenum(GL_TEXTURE_WRAP_R):
            return WebCore.webGLAnyInt(liveGraphicsContextGL.getTexParameteri(target, pname))
        case GLenum(GL_TEXTURE_IMMUTABLE_FORMAT):
            return WebCore.webGLAnyBool(liveGraphicsContextGL.getTexParameteri(target, pname) != 0)
        case GLenum(GL_TEXTURE_MIN_LOD), GLenum(GL_TEXTURE_MAX_LOD):
            return WebCore.webGLAnyFloat(liveGraphicsContextGL.getTexParameterf(target, pname))
        case GLenum(GL_DEPTH_STENCIL_TEXTURE_MODE_ANGLE):
            if isStencilTexturingEnabled {
                return WebCore.webGLAnyInt(liveGraphicsContextGL.getTexParameteri(target, pname))
            }
            reportGLError(
                GLenum(GL_INVALID_ENUM),
                functionName,
                ASCIILiteral("invalid parameter name, WEBGL_stencil_texturing not enabled")
            )
            return WebCore.webGLAnyNull()
        default:
            return super.getTexParameter(target, pname)
        }
    }

    @cxx
    @implementation
    func texImage2D(
        _ target: GCGLenum,
        _ level: GCGLint,
        _ internalformat: GCGLint,
        _ width: GCGLsizei,
        _ height: GCGLsizei,
        _ border: GCGLint,
        _ format: GCGLenum,
        _ type: GCGLenum,
        _ offset: GCGLintptr
    ) {
        let functionName = ASCIILiteral("texImage2D")
        guard !isContextLost() else {
            return
        }
        if validatedTexture2DBinding(functionName, target).get() == nil {
            return
        }
        if !hasBoundPixelUnpackBuffer(functionName) {
            return
        }
        if !isUnpackFlipYAndPremultiplyAlphaUnset(
            functionName,
            ASCIILiteral("FLIP_Y or PREMULTIPLY_ALPHA isn't allowed while uploading from PBO")
        ) {
            return
        }
        let internalformatEnum = GCGLenum(bitPattern: internalformat)
        if !isValidUnpackBufferTexFunc(.image2D, target, level, internalformatEnum, width, height, 1, border, format, type, 0, 0, 0) {
            return
        }

        liveGraphicsContextGL.texImage2D(target, level, internalformatEnum, width, height, border, format, type, offset)
    }

    @cxx
    @implementation
    func texImage3D(
        _ target: GCGLenum,
        _ level: GCGLint,
        _ internalformat: GCGLint,
        _ width: GCGLsizei,
        _ height: GCGLsizei,
        _ depth: GCGLsizei,
        _ border: GCGLint,
        _ format: GCGLenum,
        _ type: GCGLenum,
        _ offset: GCGLint64
    ) {
        let functionName = ASCIILiteral("texImage3D")
        guard !isContextLost() else {
            return
        }
        if validateTexture3DBinding(functionName, target).get() == nil {
            return
        }
        if !hasBoundPixelUnpackBuffer(functionName) {
            return
        }
        if !isUnpackFlipYAndPremultiplyAlphaUnset(
            functionName,
            ASCIILiteral("FLIP_Y or PREMULTIPLY_ALPHA isn't allowed for uploading 3D textures")
        ) {
            return
        }
        let internalformatEnum = GCGLenum(bitPattern: internalformat)
        if !isValidUnpackBufferTexFunc(.image3D, target, level, internalformatEnum, width, height, depth, border, format, type, 0, 0, 0) {
            return
        }

        liveGraphicsContextGL.texImage3D(
            target,
            level,
            internalformat,
            width,
            height,
            depth,
            border,
            format,
            type,
            GCGLintptr(truncatingIfNeeded: offset)
        )
    }

    @cxx
    @implementation
    func texSubImage2D(
        _ target: GCGLenum,
        _ level: GCGLint,
        _ xoffset: GCGLint,
        _ yoffset: GCGLint,
        _ width: GCGLsizei,
        _ height: GCGLsizei,
        _ format: GCGLenum,
        _ type: GCGLenum,
        _ offset: GCGLintptr
    ) {
        let functionName = ASCIILiteral("texSubImage2D")
        guard !isContextLost() else {
            return
        }
        if validatedTexture2DBinding(functionName, target).get() == nil {
            return
        }
        if !hasBoundPixelUnpackBuffer(functionName) {
            return
        }
        if !isUnpackFlipYAndPremultiplyAlphaUnset(
            functionName,
            ASCIILiteral("FLIP_Y or PREMULTIPLY_ALPHA isn't allowed while uploading from PBO")
        ) {
            return
        }
        if !isValidUnpackBufferTexFunc(.subImage2D, target, level, 0, width, height, 1, 0, format, type, xoffset, yoffset, 0) {
            return
        }

        liveGraphicsContextGL.texSubImage2D(target, level, xoffset, yoffset, width, height, format, type, offset)
    }

    @cxx
    @implementation
    func texSubImage3D(
        _ target: GCGLenum,
        _ level: GCGLint,
        _ xoffset: GCGLint,
        _ yoffset: GCGLint,
        _ zoffset: GCGLint,
        _ width: GCGLsizei,
        _ height: GCGLsizei,
        _ depth: GCGLsizei,
        _ format: GCGLenum,
        _ type: GCGLenum,
        _ offset: GCGLint64
    ) {
        let functionName = ASCIILiteral("texSubImage3D")
        guard !isContextLost() else {
            return
        }
        if validateTexture3DBinding(functionName, target).get() == nil {
            return
        }
        if !hasBoundPixelUnpackBuffer(functionName) {
            return
        }
        if !isUnpackFlipYAndPremultiplyAlphaUnset(
            functionName,
            ASCIILiteral("FLIP_Y or PREMULTIPLY_ALPHA isn't allowed for uploading 3D textures")
        ) {
            return
        }
        if !isValidUnpackBufferTexFunc(.subImage3D, target, level, 0, width, height, depth, 0, format, type, xoffset, yoffset, zoffset) {
            return
        }

        liveGraphicsContextGL.texSubImage3D(
            target,
            level,
            xoffset,
            yoffset,
            zoffset,
            width,
            height,
            depth,
            format,
            type,
            GCGLintptr(truncatingIfNeeded: offset)
        )
    }

    @cxx
    @implementation
    func compressedTexImage2D(
        _ target: GCGLenum,
        _ level: GCGLint,
        _ internalformat: GCGLenum,
        _ width: GCGLsizei,
        _ height: GCGLsizei,
        _ border: GCGLint,
        _ imageSize: GCGLsizei,
        _ offset: GCGLint64
    ) {
        let functionName = ASCIILiteral("compressedTexImage2D")
        guard !isContextLost() else {
            return
        }
        if !hasBoundPixelUnpackBuffer(functionName) {
            return
        }
        if validatedTexture2DBinding(functionName, target).get() == nil {
            return
        }
        if !isValidCompressedTexFormat(functionName, internalformat) {
            return
        }
        liveGraphicsContextGL.compressedTexImage2D(
            target,
            level,
            internalformat,
            width,
            height,
            border,
            imageSize,
            GCGLintptr(truncatingIfNeeded: offset)
        )
    }

    @cxx
    @implementation
    func compressedTexImage3D(
        _ target: GCGLenum,
        _ level: GCGLint,
        _ internalformat: GCGLenum,
        _ width: GCGLsizei,
        _ height: GCGLsizei,
        _ depth: GCGLsizei,
        _ border: GCGLint,
        _ imageSize: GCGLsizei,
        _ offset: GCGLint64
    ) {
        let functionName = ASCIILiteral("compressedTexImage3D")
        guard !isContextLost() else {
            return
        }
        if !hasBoundPixelUnpackBuffer(functionName) {
            return
        }
        if validateTexture3DBinding(functionName, target).get() == nil {
            return
        }
        if !isValidCompressedTexFormat(functionName, internalformat) {
            return
        }
        liveGraphicsContextGL.compressedTexImage3D(
            target,
            level,
            internalformat,
            width,
            height,
            depth,
            border,
            imageSize,
            GCGLintptr(truncatingIfNeeded: offset)
        )
    }

    @cxx
    @implementation
    func compressedTexSubImage2D(
        _ target: GCGLenum,
        _ level: GCGLint,
        _ xoffset: GCGLint,
        _ yoffset: GCGLint,
        _ width: GCGLsizei,
        _ height: GCGLsizei,
        _ format: GCGLenum,
        _ imageSize: GCGLsizei,
        _ offset: GCGLintptr
    ) {
        let functionName = ASCIILiteral("compressedTexSubImage2D")
        guard !isContextLost() else {
            return
        }
        if !hasBoundPixelUnpackBuffer(functionName) {
            return
        }
        if validatedTexture2DBinding(functionName, target).get() == nil {
            return
        }
        if !isValidCompressedTexFormat(functionName, format) {
            return
        }
        liveGraphicsContextGL.compressedTexSubImage2D(target, level, xoffset, yoffset, width, height, format, imageSize, offset)
    }

    @cxx
    @implementation
    func compressedTexSubImage3D(
        _ target: GCGLenum,
        _ level: GCGLint,
        _ xoffset: GCGLint,
        _ yoffset: GCGLint,
        _ zoffset: GCGLint,
        _ width: GCGLsizei,
        _ height: GCGLsizei,
        _ depth: GCGLsizei,
        _ format: GCGLenum,
        _ imageSize: GCGLsizei,
        _ offset: GCGLint64
    ) {
        let functionName = ASCIILiteral("compressedTexSubImage3D")
        guard !isContextLost() else {
            return
        }
        if !hasBoundPixelUnpackBuffer(functionName) {
            return
        }
        if validateTexture3DBinding(functionName, target).get() == nil {
            return
        }
        if !isValidCompressedTexFormat(functionName, format) {
            return
        }
        liveGraphicsContextGL.compressedTexSubImage3D(
            target,
            level,
            xoffset,
            yoffset,
            zoffset,
            width,
            height,
            depth,
            format,
            imageSize,
            GCGLintptr(truncatingIfNeeded: offset)
        )
    }

    /// Whether a buffer is bound to PIXEL_UNPACK_BUFFER, which an upload from an offset reads, after an error if not.
    private func hasBoundPixelUnpackBuffer(_ functionName: ASCIILiteral) -> Bool {
        if m_boundPixelUnpackBuffer.get() == nil {
            reportGLError(GLenum(GL_INVALID_OPERATION), functionName, ASCIILiteral("no bound PIXEL_UNPACK_BUFFER"))
            return false
        }
        return true
    }

    /// Whether UNPACK_FLIP_Y_WEBGL and UNPACK_PREMULTIPLY_ALPHA_WEBGL are both unset, after an error with the
    /// description if not.
    private func isUnpackFlipYAndPremultiplyAlphaUnset(_ functionName: ASCIILiteral, _ description: ASCIILiteral) -> Bool {
        if unpackFlipYOrPremultiplyAlpha {
            reportGLError(GLenum(GL_INVALID_OPERATION), functionName, description)
            return false
        }
        return true
    }

    /// The prechecks of an upload from client data or an element.
    ///
    /// For texImage2D, texImage3D, texSubImage2D, texSubImage3D and texElementSubImage2D: false if the context is
    /// lost, or after an error if a PIXEL_UNPACK_BUFFER is bound. The C++ caller then calls the protected helper
    /// with the view or source Swift cannot take.
    @cxx
    @implementation
    func isClientDataUploadAllowed(_ functionName: ASCIILiteral) -> Bool {
        guard !isContextLost() else {
            return false
        }
        if m_boundPixelUnpackBuffer.get() != nil {
            reportGLError(GLenum(GL_INVALID_OPERATION), functionName, ASCIILiteral("a buffer is bound to PIXEL_UNPACK_BUFFER"))
            return false
        }
        return true
    }

    /// isClientDataUploadAllowed for a 3D upload from client data.
    ///
    /// Then false after an error if UNPACK_FLIP_Y_WEBGL or UNPACK_PREMULTIPLY_ALPHA_WEBGL is set and there is data.
    @cxx
    @implementation
    func isClientData3DUploadAllowed(_ functionName: ASCIILiteral, _ hasData: Bool) -> Bool {
        if !isClientDataUploadAllowed(functionName) {
            return false
        }
        if hasData
            && !isUnpackFlipYAndPremultiplyAlphaUnset(
                functionName,
                ASCIILiteral("FLIP_Y or PREMULTIPLY_ALPHA isn't allowed for uploading 3D textures")
            )
        {
            return false
        }
        return true
    }

    @cxx
    @implementation
    func copyTexSubImage3D(
        _ target: GCGLenum,
        _ level: GCGLint,
        _ xoffset: GCGLint,
        _ yoffset: GCGLint,
        _ zoffset: GCGLint,
        _ x: GCGLint,
        _ y: GCGLint,
        _ width: GCGLsizei,
        _ height: GCGLsizei
    ) {
        let functionName = ASCIILiteral("copyTexSubImage3D")
        guard !isContextLost() else {
            return
        }
        if validateTexture3DBinding(functionName, target).get() == nil {
            return
        }
        if !isValidDefaultFramebufferRead(functionName) {
            return
        }
        if defaultFramebufferIsBoundForRead() {
            if !didEnsureDefaultFramebufferSize() {
                return
            }
            clearIfCompositedForOtherCaller()
        }
        withDefaultFramebufferPreparedForRead(WebCore.IntRect(x, y, width, height)) {
            liveGraphicsContextGL.copyTexSubImage3D(target, level, xoffset, yoffset, zoffset, x, y, width, height)
        }
    }

    @cxx
    @implementation
    func samplerParameteri(_ sampler: WebCore.WebGLSampler, _ pname: GCGLenum, _ value: GCGLint) {
        guard !isContextLost() else {
            return
        }
        if !isValidObject(ASCIILiteral("samplerParameteri"), sampler as WebCore.WebGLObject, isUsable: sampler.isUsable()) {
            return
        }
        liveGraphicsContextGL.samplerParameteri(sampler.object(), pname, value)
    }

    @cxx
    @implementation
    func samplerParameterf(_ sampler: WebCore.WebGLSampler, _ pname: GCGLenum, _ value: GCGLfloat) {
        guard !isContextLost() else {
            return
        }
        if !isValidObject(ASCIILiteral("samplerParameterf"), sampler as WebCore.WebGLObject, isUsable: sampler.isUsable()) {
            return
        }
        liveGraphicsContextGL.samplerParameterf(sampler.object(), pname, value)
    }

    @cxx
    @implementation
    func getSamplerParameter(_ sampler: WebCore.WebGLSampler, _ pname: GCGLenum) -> WebCore.WebGLAny {
        guard !isContextLost() else {
            return WebCore.webGLAnyNull()
        }
        if !isValidObject(ASCIILiteral("getSamplerParameter"), sampler as WebCore.WebGLObject, isUsable: sampler.isUsable()) {
            return WebCore.webGLAnyNull()
        }

        switch pname {
        case GLenum(GL_TEXTURE_COMPARE_FUNC), GLenum(GL_TEXTURE_COMPARE_MODE), GLenum(GL_TEXTURE_MAG_FILTER),
            GLenum(GL_TEXTURE_MIN_FILTER), GLenum(GL_TEXTURE_WRAP_R), GLenum(GL_TEXTURE_WRAP_S), GLenum(GL_TEXTURE_WRAP_T):
            return WebCore.webGLAnyInt(liveGraphicsContextGL.getSamplerParameteri(sampler.object(), pname))
        case GLenum(GL_TEXTURE_MAX_LOD), GLenum(GL_TEXTURE_MIN_LOD):
            return WebCore.webGLAnyFloat(liveGraphicsContextGL.getSamplerParameterf(sampler.object(), pname))
        // EXT_texture_filter_anisotropic
        case GLenum(GL_TEXTURE_MAX_ANISOTROPY_EXT):
            if !hasEXTTextureFilterAnisotropic {
                reportGLError(
                    GLenum(GL_INVALID_ENUM),
                    ASCIILiteral("getSamplerParameter"),
                    ASCIILiteral("invalid parameter name, EXT_texture_filter_anisotropic not enabled")
                )
                return WebCore.webGLAnyNull()
            }
            return WebCore.webGLAnyFloat(liveGraphicsContextGL.getSamplerParameterf(sampler.object(), pname))
        default:
            reportGLError(GLenum(GL_INVALID_ENUM), ASCIILiteral("getSamplerParameter"), ASCIILiteral("invalid parameter name"))
            return WebCore.webGLAnyNull()
        }
    }
}

// MARK: - WebGL2RenderingContext: framebuffers and renderbuffers

extension WebCore.WebGL2RenderingContext {
    @cxx
    @implementation
    override func validateFramebufferTarget(_ target: GCGLenum) -> Bool {
        switch target {
        case GLenum(GL_FRAMEBUFFER), GLenum(GL_DRAW_FRAMEBUFFER), GLenum(GL_READ_FRAMEBUFFER):
            return true
        default:
            return false
        }
    }

    @cxx
    @implementation
    override func isDefaultFramebufferBoundForRead() -> Bool {
        // WebGL2: read FB is separate. Default framebuffer is bound for reading when m_readFramebufferBinding is null.
        m_readFramebufferBinding.get() == nil
    }

    @cxx
    @implementation
    func validateNonDefaultFramebufferAttachment(_ functionName: ASCIILiteral, _ attachment: GCGLenum) -> Bool {
        switch attachment {
        case GLenum(GL_DEPTH_ATTACHMENT), GLenum(GL_STENCIL_ATTACHMENT), GLenum(GL_DEPTH_STENCIL_ATTACHMENT):
            return true
        default:
            let firstColorAttachment = GLenum(GL_COLOR_ATTACHMENT0)
            if attachment >= firstColorAttachment
                && attachment < firstColorAttachment &+ GCGLenum(bitPattern: queriedMaxColorAttachments())
            {
                return true
            }
        }
        reportGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("invalid attachment"))
        return false
    }

    @cxx
    @implementation
    func blitFramebuffer(
        _ srcX0: GCGLint,
        _ srcY0: GCGLint,
        _ srcX1: GCGLint,
        _ srcY1: GCGLint,
        _ dstX0: GCGLint,
        _ dstY0: GCGLint,
        _ dstX1: GCGLint,
        _ dstY1: GCGLint,
        _ mask: GCGLbitfield,
        _ filter: GCGLenum
    ) {
        guard !isContextLost() else {
            return
        }
        willUpdateDrawingBufferContentsForOtherCaller()
        // If the default framebuffer is the source or the destination, it must be allocated to its
        // current size and hold its cleared contents.
        if defaultFramebufferIsBoundForRead() || drawFramebufferBinding == nil {
            if !didEnsureDefaultFramebufferSize() {
                return
            }
            clearIfCompositedForOtherCaller()
        }
        liveGraphicsContextGL.blitFramebuffer(srcX0, srcY0, srcX1, srcY1, dstX0, dstY0, dstX1, dstY1, mask, filter)
    }

    @cxx
    @implementation
    func framebufferTextureLayer(
        _ target: GCGLenum,
        _ attachment: GCGLenum,
        _ texture: WebCore.RefPtrWebGLTexture,
        _ level: GCGLint,
        _ layer: GCGLint
    ) {
        let functionName = ASCIILiteral("framebufferTextureLayer")
        guard !isContextLost(), isValidFramebufferFuncParameters(functionName, target, attachment) else {
            return
        }
        if let object = texture.get() {
            if !isValidObject(functionName, object as WebCore.WebGLObject, isUsable: object.isUsable()) {
                return
            }
            let texTarget = object.getTarget()
            if texTarget != GLenum(GL_TEXTURE_3D) && texTarget != GLenum(GL_TEXTURE_2D_ARRAY) {
                reportGLError(GLenum(GL_INVALID_OPERATION), functionName, ASCIILiteral("invalid texture type"))
                return
            }
            if !validateTexFuncLayer(functionName, texTarget, layer) || !isValidTexFuncLevel(functionName, texTarget, level) {
                return
            }
        }
        guard let framebuffer = framebufferBound(to: target), framebuffer.object() != 0 else {
            reportGLError(GLenum(GL_INVALID_OPERATION), functionName, ASCIILiteral("no framebuffer bound"))
            return
        }
        framebuffer.setAttachmentForBoundFramebuffer(
            target,
            attachment,
            WebCore.WebGLFramebuffer.TextureLayerAttachment(texture: texture, level: level, layer: layer)
        )
    }

    @cxx
    @implementation
    func renderbufferStorageMultisample(
        _ target: GCGLenum,
        _ samples: GCGLsizei,
        _ internalformat: GCGLenum,
        _ width: GCGLsizei,
        _ height: GCGLsizei
    ) {
        let functionName = ASCIILiteral("renderbufferStorageMultisample")
        guard !isContextLost() else {
            return
        }
        if target != GLenum(GL_RENDERBUFFER) {
            reportGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("invalid target"))
            return
        }
        guard let renderbuffer = boundRenderbuffer, renderbuffer.object() != 0 else {
            reportGLError(GLenum(GL_INVALID_OPERATION), functionName, ASCIILiteral("no bound renderbuffer"))
            return
        }
        if !isValidSize(functionName, width, height) {
            return
        }
        renderbufferStorageCheckingFormat(target, samples, internalformat, width, height, functionName)
    }

    @cxx
    @implementation
    func renderbufferStorageHelper(
        _ target: GCGLenum,
        _ samples: GCGLsizei,
        _ internalformat: GCGLenum,
        _ width: GCGLsizei,
        _ height: GCGLsizei
    ) {
        if samples != 0 {
            liveGraphicsContextGL.renderbufferStorageMultisample(target, samples, internalformat, width, height)
        } else {
            liveGraphicsContextGL.renderbufferStorage(target, internalformat, width, height)
        }
    }

    @cxx
    @implementation
    override func renderbufferStorageImpl(
        _ target: GCGLenum,
        _ samples: GCGLsizei,
        _ internalformat: GCGLenum,
        _ width: GCGLsizei,
        _ height: GCGLsizei,
        _ functionName: ASCIILiteral
    ) {
        renderbufferStorageCheckingFormat(target, samples, internalformat, width, height, functionName)
    }

    /// renderbufferStorageImpl's body, which this file calls directly: Swift cannot call the private override it
    /// implements, and the class is final, so the virtual call reaches this body too.
    fileprivate func renderbufferStorageCheckingFormat(
        _ target: GCGLenum,
        _ samples: GCGLsizei,
        _ internalformat: GCGLenum,
        _ width: GCGLsizei,
        _ height: GCGLsizei,
        _ functionName: ASCIILiteral
    ) {
        switch internalformat {
        case GLenum(GL_R8UI), GLenum(GL_R8I), GLenum(GL_R16UI), GLenum(GL_R16I), GLenum(GL_R32UI), GLenum(GL_R32I),
            GLenum(GL_RG8UI), GLenum(GL_RG8I), GLenum(GL_RG16UI), GLenum(GL_RG16I), GLenum(GL_RG32UI), GLenum(GL_RG32I),
            GLenum(GL_RGBA8UI), GLenum(GL_RGBA8I), GLenum(GL_RGB10_A2UI), GLenum(GL_RGBA16UI), GLenum(GL_RGBA16I),
            GLenum(GL_RGBA32UI), GLenum(GL_RGBA32I):
            if samples > 0 {
                reportGLError(
                    GLenum(GL_INVALID_OPERATION),
                    functionName,
                    ASCIILiteral("for integer formats, samples > 0 is not allowed")
                )
                return
            }
            renderbufferStorageHelper(target, samples, internalformat, width, height)
        case GLenum(GL_R8), GLenum(GL_RG8), GLenum(GL_RGB8), GLenum(GL_RGB565), GLenum(GL_RGBA8), GLenum(GL_SRGB8_ALPHA8),
            GLenum(GL_RGB5_A1), GLenum(GL_RGBA4), GLenum(GL_RGB10_A2), GLenum(GL_DEPTH_COMPONENT16),
            GLenum(GL_DEPTH_COMPONENT24), GLenum(GL_DEPTH_COMPONENT32F), GLenum(GL_DEPTH24_STENCIL8),
            GLenum(GL_DEPTH32F_STENCIL8), GLenum(GL_STENCIL_INDEX8):
            renderbufferStorageHelper(target, samples, internalformat, width, height)
        case GLenum(GL_DEPTH_STENCIL):
            // To be WebGL 1 backward compatible.
            if samples != 0 {
                reportGLError(GLenum(GL_INVALID_OPERATION), functionName, ASCIILiteral("invalid internalformat for samples > 0"))
                return
            }
            renderbufferStorageHelper(target, 0, GLenum(GL_DEPTH24_STENCIL8), width, height)
        case GLenum(GL_R16F), GLenum(GL_RG16F), GLenum(GL_RGBA16F):
            if !hasEXTColorBufferFloat && !hasEXTColorBufferHalfFloat {
                reportGLError(
                    GLenum(GL_INVALID_ENUM),
                    functionName,
                    ASCIILiteral("EXT_color_buffer_float or EXT_color_buffer_half_float not enabled")
                )
                return
            }
            renderbufferStorageHelper(target, samples, internalformat, width, height)
        case GLenum(GL_R32F), GLenum(GL_RG32F), GLenum(GL_RGBA32F), GLenum(GL_R11F_G11F_B10F):
            if !hasEXTColorBufferFloat {
                reportGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("EXT_color_buffer_float not enabled"))
                return
            }
            renderbufferStorageHelper(target, samples, internalformat, width, height)
        case GLenum(GL_RGB9_E5):
            if !hasWebGLRenderSharedExponent {
                reportGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("WEBGL_render_shared_exponent not enabled"))
                return
            }
            renderbufferStorageHelper(target, samples, internalformat, width, height)
        case GLenum(GL_R16_EXT), GLenum(GL_RG16_EXT), GLenum(GL_RGBA16_EXT):
            if !hasEXTTextureNorm16 {
                reportGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("EXT_texture_norm16 not enabled"))
                return
            }
            renderbufferStorageHelper(target, samples, internalformat, width, height)
        case GLenum(GL_R8_SNORM), GLenum(GL_RG8_SNORM), GLenum(GL_RGBA8_SNORM):
            if !hasEXTRenderSnorm {
                reportGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("EXT_render_snorm not enabled"))
                return
            }
            renderbufferStorageHelper(target, samples, internalformat, width, height)
        case GLenum(GL_R16_SNORM_EXT), GLenum(GL_RG16_SNORM_EXT), GLenum(GL_RGBA16_SNORM_EXT):
            if !hasEXTRenderSnorm || !hasEXTTextureNorm16 {
                reportGLError(
                    GLenum(GL_INVALID_ENUM),
                    functionName,
                    ASCIILiteral("EXT_render_snorm or EXT_texture_norm16 not enabled")
                )
                return
            }
            renderbufferStorageHelper(target, samples, internalformat, width, height)
        default:
            reportGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("invalid internalformat"))
            return
        }
        guard let renderbuffer = boundRenderbuffer else {
            preconditionFailure("renderbufferStorage validated the renderbuffer binding")
        }
        renderbuffer.setInternalFormat(internalformat)
        renderbuffer.setSize(width, height)
        renderbuffer.setIsValid(true)
    }
}

// MARK: - WebGL2RenderingContext: transform feedback

extension WebCore.WebGL2RenderingContext {
    /// Whether mode is a primitive mode beginTransformFeedback accepts.
    private func isValidTransformFeedbackPrimitiveMode(_ mode: GCGLenum) -> Bool {
        switch mode {
        case GLenum(GL_POINTS), GLenum(GL_LINES), GLenum(GL_TRIANGLES):
            return true
        default:
            return false
        }
    }

    /// beginTransformFeedback's body, which the C++ beginTransformFeedback calls holding the object graph lock.
    @cxx
    @implementation
    func beginTransformFeedbackBody(_ held: WebCore.WebGLObjectGraphLockHeld, _ primitiveMode: GCGLenum) {
        checkObjectGraphLock(held)
        guard !isContextLost() else {
            return
        }
        let functionName = ASCIILiteral("beginTransformFeedback")
        if !isValidTransformFeedbackPrimitiveMode(primitiveMode) {
            reportGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("invalid transform feedback primitive mode"))
            return
        }
        guard let program = currentProgram.get() else {
            reportGLError(GLenum(GL_INVALID_OPERATION), functionName, ASCIILiteral("no program is active"))
            return
        }
        let feedback = boundTransformFeedback
        if feedback.isActive() {
            reportGLError(GLenum(GL_INVALID_OPERATION), functionName, ASCIILiteral("transform feedback is already active"))
            return
        }
        let requiredBufferCount = program.requiredTransformFeedbackBufferCount()
        if requiredBufferCount == 0 {
            reportGLError(
                GLenum(GL_INVALID_OPERATION),
                functionName,
                ASCIILiteral("current active program does not specify any transform feedback varyings to record")
            )
            return
        }
        if !feedback.hasEnoughBuffers(GCGLuint(bitPattern: requiredBufferCount)) {
            reportGLError(GLenum(GL_INVALID_OPERATION), functionName, ASCIILiteral("not enough transform feedback buffers bound"))
            return
        }

        liveGraphicsContextGL.beginTransformFeedback(primitiveMode)

        feedback.setProgram(held, program)
        feedback.setActive(true)
        feedback.setPaused(false)
    }

    @cxx
    @implementation
    func endTransformFeedback() {
        guard !isContextLost() else {
            return
        }
        let transformFeedback = boundTransformFeedback
        if !transformFeedback.isActive() {
            reportGLError(
                GLenum(GL_INVALID_OPERATION),
                ASCIILiteral("endTransformFeedback"),
                ASCIILiteral("transform feedback is not active")
            )
            return
        }
        liveGraphicsContextGL.endTransformFeedback()
        transformFeedback.setPaused(false)
        transformFeedback.setActive(false)
    }

    @cxx
    @implementation
    func pauseTransformFeedback() {
        guard !isContextLost() else {
            return
        }
        let transformFeedback = boundTransformFeedback
        if !transformFeedback.isActive() {
            reportGLError(
                GLenum(GL_INVALID_OPERATION),
                ASCIILiteral("pauseTransformFeedback"),
                ASCIILiteral("transform feedback is not active")
            )
            return
        }
        if transformFeedback.isPaused() {
            reportGLError(
                GLenum(GL_INVALID_OPERATION),
                ASCIILiteral("pauseTransformFeedback"),
                ASCIILiteral("transform feedback is already paused")
            )
            return
        }
        transformFeedback.setPaused(true)
        liveGraphicsContextGL.pauseTransformFeedback()
    }

    @cxx
    @implementation
    func resumeTransformFeedback() {
        guard !isContextLost() else {
            return
        }
        let transformFeedback = boundTransformFeedback
        if !transformFeedback.validateProgramForResume(currentProgram) {
            reportGLError(
                GLenum(GL_INVALID_OPERATION),
                ASCIILiteral("resumeTransformFeedback"),
                ASCIILiteral("the current program is not the same as when beginTransformFeedback was called")
            )
            return
        }
        if !transformFeedback.isActive() || !transformFeedback.isPaused() {
            reportGLError(
                GLenum(GL_INVALID_OPERATION),
                ASCIILiteral("resumeTransformFeedback"),
                ASCIILiteral("transform feedback is not active or not paused")
            )
            return
        }
        transformFeedback.setPaused(false)
        liveGraphicsContextGL.resumeTransformFeedback()
    }

    @cxx
    @implementation
    func isTransformFeedbackActiveAndNotPaused() -> Bool {
        let transformFeedback = boundTransformFeedback
        return transformFeedback.isActive() && !transformFeedback.isPaused()
    }

    @cxx
    @implementation
    func transformFeedbackVaryings(
        _ program: WebCore.WebGLProgram,
        _ varyings: WebCore.WebGL2RenderingContextStringVector,
        _ bufferMode: GCGLenum
    ) {
        let functionName = ASCIILiteral("transformFeedbackVaryings")
        guard !isContextLost() else {
            return
        }
        if !isValidObject(
            functionName,
            program as WebCore.WebGLObject,
            isUsable: program.isUsable(),
            deletedObjectError: GLenum(GL_INVALID_VALUE)
        ) {
            return
        }

        switch bufferMode {
        case GLenum(GL_SEPARATE_ATTRIBS):
            if varyings.size() > UInt(m_maxTransformFeedbackSeparateAttribs) {
                reportGLError(GLenum(GL_INVALID_VALUE), functionName, ASCIILiteral("too many varyings"))
                return
            }
        case GLenum(GL_INTERLEAVED_ATTRIBS):
            break
        default:
            reportGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("invalid buffer mode"))
            return
        }
        let count = bufferMode == GLenum(GL_INTERLEAVED_ATTRIBS) ? min(1, varyings.size()) : varyings.size()
        program.setRequiredTransformFeedbackBufferCount(Int32(truncatingIfNeeded: count))
        var varyingsUTF8 = WebCore.WebGL2RenderingContextUTF8CStringVector()
        for index in 0..<Int(varyings.size()) {
            varyingsUTF8.append(consuming: WTF.makeUTF8CString(varyings[index]))
        }
        liveGraphicsContextGL.transformFeedbackVaryings(program.object(), varyingsUTF8, bufferMode)
    }

    @cxx
    @implementation
    func maxTransformFeedbackSeparateAttribs() -> GCGLuint {
        m_maxTransformFeedbackSeparateAttribs
    }
}

// MARK: - WebGL2RenderingContext: draw and clear

extension WebCore.WebGL2RenderingContext {
    /// clearBufferiv's body, which the C++ clearBufferiv calls with the values lent.
    @cxx
    @implementation
    func clearBufferivBody(_ buffer: GCGLenum, _ drawbuffer: GCGLint, _ values: WebCore.WebGLLentInts) {
        // This might be used to clear the stencil buffer of the default back buffer.
        // Notification is required to update the canvas.
        // Flush any pending implicit clears. This cannot be done after the
        // user-requested clearBuffer call because of scissor test side effects.
        if !prepareDrawingBufferForDrawOrClear() {
            return
        }
        let data: Span<GCGLint> = values.span()
        liveGraphicsContextGL.clearBufferiv(buffer, drawbuffer, data)
    }

    /// clearBufferuiv's body, which the C++ clearBufferuiv calls with the values lent.
    @cxx
    @implementation
    func clearBufferuivBody(_ buffer: GCGLenum, _ drawbuffer: GCGLint, _ values: WebCore.WebGLLentUints) {
        // This call is not applicable to the default framebuffer attachments
        // as they cannot have UINT type. Ignore any pending implicit clears.
        let data: Span<GCGLuint> = values.span()
        liveGraphicsContextGL.clearBufferuiv(buffer, drawbuffer, data)
    }

    /// clearBufferfv's body, which the C++ clearBufferfv calls with the values lent.
    @cxx
    @implementation
    func clearBufferfvBody(_ buffer: GCGLenum, _ drawbuffer: GCGLint, _ values: WebCore.WebGLLentFloats) {
        // This might be used to clear the color buffer of the default back buffer.
        // Notification is required to update the canvas.
        // Flush any pending implicit clears. This cannot be done after the
        // user-requested clearBuffer call because of scissor test side effects.
        if !prepareDrawingBufferForDrawOrClear() {
            return
        }
        let data: Span<GCGLfloat> = values.span()
        liveGraphicsContextGL.clearBufferfv(buffer, drawbuffer, data)
    }

    @cxx
    @implementation
    func clearBufferfi(_ buffer: GCGLenum, _ drawbuffer: GCGLint, _ depth: GCGLfloat, _ stencil: GCGLint) {
        guard !isContextLost() else {
            return
        }
        // This might be used to clear the depth and stencil buffers of the default back buffer.
        // Notification is required to update the canvas.
        // Flush any pending implicit clears. This cannot be done after the
        // user-requested clearBuffer call because of scissor test side effects.
        if !prepareDrawingBufferForDrawOrClear() {
            return
        }
        liveGraphicsContextGL.clearBufferfi(buffer, drawbuffer, depth, stencil)
    }

    @cxx
    @implementation
    func updateBuffersToAutoClear(
        _ caller: WebCore.WebGL2RenderingContext.ClearBufferCaller,
        _ buffer: GCGLenum,
        _ drawbuffer: GCGLint
    ) {
        // This method makes sure that we don't auto-clear any buffers which the
        // user has manually cleared using the new ES 3.0 clearBuffer* APIs.

        // If the user has a framebuffer bound, don't update the auto-clear
        // state of the built-in back buffer.
        if drawFramebufferBinding != nil {
            return
        }

        // If the scissor test is on, assume that we can't short-circuit
        // these clears.
        if isScissorTestEnabled {
            return
        }

        // The default back buffer only has one color attachment.
        if drawbuffer != 0 {
            return
        }

        // If the call to the driver generated an error, don't claim that
        // we've auto-cleared these buffers. The early returns below are for
        // cases where errors will be produced.

        // The default back buffer is currently always RGB(A)8, which
        // restricts the variants which can legally be used to clear the
        // color buffer. TODO(crbug.com/829632): this needs to be
        // generalized.
        switch caller {
        case .bufferiv:
            if buffer != GLenum(GL_STENCIL) {
                return
            }
        case .bufferfv:
            if buffer != GLenum(GL_COLOR) && buffer != GLenum(GL_DEPTH) {
                return
            }
        case .bufferuiv:
            return
        case .bufferfi:
            if buffer != GLenum(GL_DEPTH_STENCIL) {
                return
            }
        @unknown default:
            return
        }

        // Turn it into a bitfield and mask it off.
        let buffersToClear: GCGLbitfield
        switch buffer {
        case GLenum(GL_COLOR):
            buffersToClear = GLbitfield(GL_COLOR_BUFFER_BIT)
        case GLenum(GL_DEPTH):
            buffersToClear = GLbitfield(GL_DEPTH_BUFFER_BIT)
        case GLenum(GL_STENCIL):
            buffersToClear = GLbitfield(GL_STENCIL_BUFFER_BIT)
        case GLenum(GL_DEPTH_STENCIL):
            buffersToClear = GLbitfield(GL_DEPTH_BUFFER_BIT) | GLbitfield(GL_STENCIL_BUFFER_BIT)
        default:
            // Illegal value.
            return
        }

        markBuffersClearOnDefaultFramebuffer(buffersToClear)
    }
}

// MARK: - WebGL2RenderingContext: uniforms and vertex attributes

extension WebCore.WebGL2RenderingContext {
    @cxx
    @implementation
    func uniform1ui(_ location: WebCore.RefPtrWebGLUniformLocation, _ v0: GCGLuint) {
        guard !isContextLost(),
            let uniformLocation = validatedUniformLocation(ASCIILiteral("uniform1ui"), location)
        else {
            return
        }
        liveGraphicsContextGL.uniform1ui(uniformLocation.location(), v0)
    }

    @cxx
    @implementation
    func uniform2ui(_ location: WebCore.RefPtrWebGLUniformLocation, _ v0: GCGLuint, _ v1: GCGLuint) {
        guard !isContextLost(),
            let uniformLocation = validatedUniformLocation(ASCIILiteral("uniform2ui"), location)
        else {
            return
        }
        liveGraphicsContextGL.uniform2ui(uniformLocation.location(), v0, v1)
    }

    @cxx
    @implementation
    func uniform3ui(_ location: WebCore.RefPtrWebGLUniformLocation, _ v0: GCGLuint, _ v1: GCGLuint, _ v2: GCGLuint) {
        guard !isContextLost(),
            let uniformLocation = validatedUniformLocation(ASCIILiteral("uniform3ui"), location)
        else {
            return
        }
        liveGraphicsContextGL.uniform3ui(uniformLocation.location(), v0, v1, v2)
    }

    @cxx
    @implementation
    func uniform4ui(
        _ location: WebCore.RefPtrWebGLUniformLocation,
        _ v0: GCGLuint,
        _ v1: GCGLuint,
        _ v2: GCGLuint,
        _ v3: GCGLuint
    ) {
        guard !isContextLost(),
            let uniformLocation = validatedUniformLocation(ASCIILiteral("uniform4ui"), location)
        else {
            return
        }
        liveGraphicsContextGL.uniform4ui(uniformLocation.location(), v0, v1, v2, v3)
    }

    @cxx
    @implementation
    func uniformBlockBinding(_ program: WebCore.WebGLProgram, _ uniformBlockIndex: GCGLuint, _ uniformBlockBinding: GCGLuint) {
        guard !isContextLost() else {
            return
        }
        if !isValidObject(
            ASCIILiteral("uniformBlockBinding"),
            program as WebCore.WebGLObject,
            isUsable: program.isUsable(),
            deletedObjectError: GLenum(GL_INVALID_VALUE)
        ) {
            return
        }
        liveGraphicsContextGL.uniformBlockBinding(program.object(), uniformBlockIndex, uniformBlockBinding)
    }

    @cxx
    @implementation
    func getFragDataLocation(_ program: WebCore.WebGLProgram, _ name: WTF.String) -> GCGLint {
        guard !isContextLost() else {
            return -1
        }
        if !isValidObject(
            ASCIILiteral("getFragDataLocation"),
            program as WebCore.WebGLObject,
            isUsable: program.isUsable(),
            deletedObjectError: GLenum(GL_INVALID_VALUE)
        ) {
            return -1
        }
        return liveGraphicsContextGL.getFragDataLocation(program.object(), WTF.makeUTF8CString(name))
    }

    @cxx
    @implementation
    func getUniformBlockIndex(_ program: WebCore.WebGLProgram, _ uniformBlockName: WTF.String) -> GCGLuint {
        guard !isContextLost() else {
            return 0
        }
        if !isValidObject(
            ASCIILiteral("getUniformBlockIndex"),
            program as WebCore.WebGLObject,
            isUsable: program.isUsable(),
            deletedObjectError: GLenum(GL_INVALID_VALUE)
        ) {
            return 0
        }
        return liveGraphicsContextGL.getUniformBlockIndex(program.object(), WTF.makeUTF8CString(uniformBlockName))
    }

    @cxx
    @implementation
    func getActiveUniformBlockName(_ program: WebCore.WebGLProgram, _ index: GCGLuint) -> WTF.String {
        guard !isContextLost() else {
            return WTF.String()
        }
        if !isValidObject(
            ASCIILiteral("getActiveUniformBlockName"),
            program as WebCore.WebGLObject,
            isUsable: program.isUsable(),
            deletedObjectError: GLenum(GL_INVALID_VALUE)
        ) {
            return WTF.String()
        }
        if !program.linkStatus() {
            reportGLError(
                GLenum(GL_INVALID_OPERATION),
                ASCIILiteral("getActiveUniformBlockName"),
                ASCIILiteral("program not linked")
            )
            return WTF.String()
        }
        // Index not validated because the error will be set by the GraphicsContextGL and the return value will be
        // the expected null.
        return WebCore.stringFromUTF8CString(liveGraphicsContextGL.getActiveUniformBlockName(program.object(), index))
    }

    /// vertexAttribIPointer's body, which the C++ vertexAttribIPointer calls holding the object graph lock.
    @cxx
    @implementation
    func vertexAttribIPointerBody(
        _ held: WebCore.WebGLObjectGraphLockHeld,
        _ index: GCGLuint,
        _ size: GCGLint,
        _ type: GCGLenum,
        _ stride: GCGLsizei,
        _ offset: CLongLong
    ) {
        checkObjectGraphLock(held)
        guard !isContextLost() else {
            return
        }
        let functionName = ASCIILiteral("vertexAttribIPointer")
        switch type {
        case GLenum(GL_BYTE), GLenum(GL_UNSIGNED_BYTE), GLenum(GL_SHORT), GLenum(GL_UNSIGNED_SHORT), GLenum(GL_FLOAT),
            GLenum(GL_INT), GLenum(GL_UNSIGNED_INT):
            break
        default:
            reportGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("invalid type"))
            return
        }
        if Int(index) >= maxVertexAttribs() {
            reportGLError(GLenum(GL_INVALID_VALUE), functionName, ASCIILiteral("index out of range"))
            return
        }
        if size < 1 || size > 4 {
            reportGLError(GLenum(GL_INVALID_VALUE), functionName, ASCIILiteral("bad size"))
            return
        }
        if stride < 0 || stride > 255 {
            reportGLError(GLenum(GL_INVALID_VALUE), functionName, ASCIILiteral("bad stride"))
            return
        }
        if offset < 0 || offset > CLongLong(Int32.max) {
            reportGLError(GLenum(GL_INVALID_VALUE), functionName, ASCIILiteral("bad offset"))
            return
        }
        let arrayBuffer = boundArrayBuffer
        if arrayBuffer == nil && offset != 0 {
            reportGLError(GLenum(GL_INVALID_OPERATION), functionName, ASCIILiteral("no bound ARRAY_BUFFER"))
            return
        }
        // Determine the number of elements the bound buffer can hold, given the offset, size, type and stride.
        let typeSize = typeSizeInBytes(type)
        if typeSize == 0 {
            reportGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("invalid type"))
            return
        }
        if UInt32(stride) % typeSize != 0 || UInt32(offset) % typeSize != 0 {
            reportGLError(GLenum(GL_INVALID_OPERATION), functionName, ASCIILiteral("stride or offset not valid for type"))
            return
        }
        let bytesPerElement = GCGLsizei(size) * GCGLsizei(typeSize)
        let normalized: GCGLboolean = 0
        let isInteger = true

        let arrayObject = liveVertexArrayObjectBinding
        arrayObject.setVertexAttribStateBody(
            held,
            index,
            bytesPerElement,
            size,
            type,
            normalized,
            stride,
            GCGLintptr(offset),
            isInteger,
            WebCore.RefPtrWebGLBuffer(arrayBuffer)
        )
        liveGraphicsContextGL.vertexAttribIPointer(index, size, type, stride, GCGLintptr(offset))
    }

    @cxx
    @implementation
    func vertexAttribI4i(_ index: GCGLuint, _ x: GCGLint, _ y: GCGLint, _ z: GCGLint, _ w: GCGLint) {
        guard !isContextLost() else {
            return
        }
        liveGraphicsContextGL.vertexAttribI4i(index, x, y, z, w)
        if Int(index) < vertexAttribCount {
            storeVertexAttribInts(Int(index), x, y, z, w)
        }
    }

    /// vertexAttribI4iv's body, which the C++ vertexAttribI4iv calls with the values lent.
    @cxx
    @implementation
    func vertexAttribI4ivBody(_ index: GCGLuint, _ v: WebCore.WebGLLentInts) {
        let values: Span<GCGLint> = v.span()
        if values.count < 4 {
            reportGLError(GLenum(GL_INVALID_VALUE), ASCIILiteral("vertexAttribI4iv"), ASCIILiteral("array too small"))
            return
        }
        if Int(index) >= vertexAttribCount {
            reportGLError(GLenum(GL_INVALID_VALUE), ASCIILiteral("vertexAttribI4iv"), ASCIILiteral("index out of range"))
            return
        }
        liveGraphicsContextGL.vertexAttribI4iv(index, values.extracting(0..<4))
        storeVertexAttribInts(Int(index), values[0], values[1], values[2], values[3])
    }

    @cxx
    @implementation
    func vertexAttribI4ui(_ index: GCGLuint, _ x: GCGLuint, _ y: GCGLuint, _ z: GCGLuint, _ w: GCGLuint) {
        guard !isContextLost() else {
            return
        }
        liveGraphicsContextGL.vertexAttribI4ui(index, x, y, z, w)
        if Int(index) < vertexAttribCount {
            storeVertexAttribUints(Int(index), x, y, z, w)
        }
    }

    /// vertexAttribI4uiv's body, which the C++ vertexAttribI4uiv calls with the values lent.
    @cxx
    @implementation
    func vertexAttribI4uivBody(_ index: GCGLuint, _ v: WebCore.WebGLLentUints) {
        let values: Span<GCGLuint> = v.span()
        if values.count < 4 {
            reportGLError(GLenum(GL_INVALID_VALUE), ASCIILiteral("vertexAttribI4uiv"), ASCIILiteral("array too small"))
            return
        }
        if Int(index) >= vertexAttribCount {
            reportGLError(GLenum(GL_INVALID_VALUE), ASCIILiteral("vertexAttribI4uiv"), ASCIILiteral("index out of range"))
            return
        }
        liveGraphicsContextGL.vertexAttribI4uiv(index, values.extracting(0..<4))
        storeVertexAttribUints(Int(index), values[0], values[1], values[2], values[3])
    }
}

// GraphicsContextGL's WebGL-only constants, which Swift does not import; WebGL2RenderingContext.cpp asserts their values.
private let waitFailedWebGL: GCGLenum = 0x911D
private let maxClientWaitTimeoutWebGL: GCGLenum = 0x9247
// The largest timeout, in nanoseconds, that clientWaitSync accepts: MAX_CLIENT_WAIT_TIMEOUT_WEBGL's value.
private let maxClientWaitTimeoutNanoseconds: GCGLuint64 = 0

// MARK: - WebGL2RenderingContext: queries and sync

extension WebCore.WebGL2RenderingContext {
    /// beginQuery's body, which the C++ beginQuery calls holding the object graph lock.
    @cxx
    @implementation
    func beginQueryBody(_ held: WebCore.WebGLObjectGraphLockHeld, _ target: GCGLenum, _ query: WebCore.WebGLQuery) {
        checkObjectGraphLock(held)
        guard !isContextLost() else {
            return
        }
        let functionName = ASCIILiteral("beginQuery")
        if !isValidObject(functionName, query as WebCore.WebGLObject, isUsable: query.isUsable()) {
            return
        }
        guard let activeQueryKey = Optional(fromCxx: validateQueryTarget(functionName, target)) else {
            return
        }
        if query.target() != 0 && query.target() != target {
            reportGLError(GLenum(GL_INVALID_OPERATION), functionName, ASCIILiteral("query type does not match target"))
            return
        }

        // Only one query object can be active per target.
        let index = Int(activeQueryKey.rawValue)
        if m_activeQueries[index].get() != nil {
            reportGLError(GLenum(GL_INVALID_OPERATION), functionName, ASCIILiteral("query object of target is already active"))
            return
        }
        m_activeQueries[index] = WebCore.RefPtrWebGLQuery(query)
        liveGraphicsContextGL.beginQuery(target, query.object())
        query.setTarget(target)
    }

    /// Ends the active query of the target and returns it, for the C++ caller to make its result available from a
    /// microtask, or null after an error.
    @cxx
    @implementation
    func endQueryBody(_ held: WebCore.WebGLObjectGraphLockHeld, _ target: GCGLenum) -> WebCore.RefPtrWebGLQuery {
        checkObjectGraphLock(held)
        guard !isContextLost() else {
            return WebCore.RefPtrWebGLQuery()
        }
        let functionName = ASCIILiteral("endQuery")
        guard let activeQueryKey = Optional(fromCxx: validateQueryTarget(functionName, target)) else {
            return WebCore.RefPtrWebGLQuery()
        }
        let index = Int(activeQueryKey.rawValue)
        let active = m_activeQueries[index]
        if active.get() == nil {
            reportGLError(GLenum(GL_INVALID_OPERATION), functionName, ASCIILiteral("query object of target is not active"))
            return WebCore.RefPtrWebGLQuery()
        }
        liveGraphicsContextGL.endQuery(target)
        m_activeQueries[index] = WebCore.RefPtrWebGLQuery()
        return active
    }

    @cxx
    @implementation
    func getQuery(_ target: GCGLenum, _ pname: GCGLenum) -> WebCore.WebGLAny {
        guard !isContextLost() else {
            return WebCore.webGLAnyNull()
        }
        let context = liveGraphicsContextGL
        // Timestamp queries require special treatment because they are never active.
        if target == GLenum(GL_TIMESTAMP_EXT) {
            if !hasEXTDisjointTimerQueryWebGL2 {
                reportGLError(
                    GLenum(GL_INVALID_ENUM),
                    ASCIILiteral("getQuery"),
                    ASCIILiteral("invalid target, EXT_disjoint_timer_query_webgl2 not enabled")
                )
                return WebCore.webGLAnyNull()
            }
            if pname == GLenum(GL_QUERY_COUNTER_BITS_EXT) {
                return WebCore.webGLAnyInt(context.getQuery(target, pname))
            }
            if pname != GLenum(GL_CURRENT_QUERY) {
                reportGLError(GLenum(GL_INVALID_ENUM), ASCIILiteral("getQuery"), ASCIILiteral("invalid parameter name"))
            }
            return WebCore.webGLAnyNull()
        }

        guard let activeQueryKey = Optional(fromCxx: validateQueryTarget(ASCIILiteral("getQuery"), target)) else {
            return WebCore.webGLAnyNull()
        }

        // Time elapsed queries support one more parameter name.
        if target == GLenum(GL_TIME_ELAPSED_EXT) && pname == GLenum(GL_QUERY_COUNTER_BITS_EXT) {
            return WebCore.webGLAnyInt(context.getQuery(target, pname))
        }

        if pname != GLenum(GL_CURRENT_QUERY) {
            reportGLError(GLenum(GL_INVALID_ENUM), ASCIILiteral("getQuery"), ASCIILiteral("invalid parameter name"))
            return WebCore.webGLAnyNull()
        }

        guard let query = m_activeQueries[Int(activeQueryKey.rawValue)].get(), query.target() == target else {
            return WebCore.webGLAnyNull()
        }
        return WebCore.webGLAnyQuery(query)
    }

    @cxx
    @implementation
    func getQueryParameter(_ query: WebCore.WebGLQuery, _ pname: GCGLenum) -> WebCore.WebGLAny {
        guard !isContextLost() else {
            return WebCore.webGLAnyNull()
        }
        if !isValidObject(ASCIILiteral("getQueryParameter"), query as WebCore.WebGLObject, isUsable: query.isUsable()) {
            return WebCore.webGLAnyNull()
        }
        if query.target() == 0 {
            reportGLError(
                GLenum(GL_INVALID_OPERATION),
                ASCIILiteral("getQueryParameter"),
                ASCIILiteral("query has not been used by beginQuery")
            )
            return WebCore.webGLAnyNull()
        }
        for index in 0..<Int(WebCore.WebGL2RenderingContext.NumKeys.rawValue) {
            if let activeQuery = m_activeQueries[index].get(), activeQuery.isSameObject(query as WebCore.WebGLObject) {
                reportGLError(
                    GLenum(GL_INVALID_OPERATION),
                    ASCIILiteral("getQueryParameter"),
                    ASCIILiteral("query is currently active")
                )
                return WebCore.webGLAnyNull()
            }
        }
        switch pname {
        case GLenum(GL_QUERY_RESULT):
            if !query.isResultAvailable() {
                return WebCore.webGLAnyInt(0)
            }
            if query.target() == GLenum(GL_TIME_ELAPSED_EXT) || query.target() == GLenum(GL_TIMESTAMP_EXT) {
                return WebCore.webGLAnyUnsignedLongLong(
                    CUnsignedLongLong(liveGraphicsContextGL.getQueryObjectui64EXT(query.object(), pname))
                )
            }
            return WebCore.webGLAnyUnsigned(liveGraphicsContextGL.getQueryObjectui(query.object(), pname))
        case GLenum(GL_QUERY_RESULT_AVAILABLE):
            if !query.isResultAvailable() {
                return WebCore.webGLAnyBool(false)
            }
            return WebCore.webGLAnyBool(liveGraphicsContextGL.getQueryObjectui(query.object(), pname) != 0)
        default:
            reportGLError(GLenum(GL_INVALID_ENUM), ASCIILiteral("getQueryParameter"), ASCIILiteral("invalid parameter name"))
            return WebCore.webGLAnyNull()
        }
    }

    @cxx
    @implementation
    func fenceSync(_ condition: GCGLenum, _ flags: GCGLbitfield) -> WebCore.RefPtrWebGLSync {
        if condition != GLenum(GL_SYNC_GPU_COMMANDS_COMPLETE) {
            reportGLError(
                GLenum(GL_INVALID_ENUM),
                ASCIILiteral("fenceSync"),
                ASCIILiteral("condition must be SYNC_GPU_COMMANDS_COMPLETE")
            )
            return WebCore.RefPtrWebGLSync()
        }
        if flags != 0 {
            reportGLError(GLenum(GL_INVALID_VALUE), ASCIILiteral("fenceSync"), ASCIILiteral("flags must be zero"))
            return WebCore.RefPtrWebGLSync()
        }
        let sync = WebCore.WebGLSync.create(self).get()
        sync.scheduleAllowCacheUpdate(self)
        return WebCore.RefPtrWebGLSync(sync)
    }

    @cxx
    @implementation
    func clientWaitSync(_ sync: WebCore.WebGLSync, _ flags: GCGLbitfield, _ timeout: GCGLuint64) -> GCGLenum {
        guard !isContextLost() else {
            return waitFailedWebGL
        }
        if !isValidObject(ASCIILiteral("clientWaitSync"), sync as WebCore.WebGLObject, isUsable: sync.isUsable()) {
            return waitFailedWebGL
        }

        if timeout > maxClientWaitTimeoutNanoseconds {
            reportGLError(
                GLenum(GL_INVALID_OPERATION),
                ASCIILiteral("clientWaitSync"),
                ASCIILiteral("timeout > MAX_CLIENT_WAIT_TIMEOUT_WEBGL")
            )
            return waitFailedWebGL
        }

        if flags != 0 && flags != GLbitfield(GL_SYNC_FLUSH_COMMANDS_BIT) {
            reportGLError(GLenum(GL_INVALID_VALUE), ASCIILiteral("clientWaitSync"), ASCIILiteral("invalid flags"))
            return waitFailedWebGL
        }

        if sync.isSignaled() {
            return GLenum(GL_ALREADY_SIGNALED)
        }
        if flags & GLbitfield(GL_SYNC_FLUSH_COMMANDS_BIT) != 0 {
            flush()
        }
        sync.updateCache(self)
        if sync.isSignaled() {
            return GLenum(GL_CONDITION_SATISFIED)
        }
        return GLenum(GL_TIMEOUT_EXPIRED)
    }

    @cxx
    @implementation
    func waitSync(_ sync: WebCore.WebGLSync, _ flags: GCGLbitfield, _ timeout: GCGLint64) {
        guard !isContextLost() else {
            return
        }
        if !isValidObject(ASCIILiteral("waitSync"), sync as WebCore.WebGLObject, isUsable: sync.isUsable()) {
            return
        }

        if flags != 0 {
            reportGLError(GLenum(GL_INVALID_VALUE), ASCIILiteral("waitSync"), ASCIILiteral("flags must be zero"))
        } else if timeout != -1 {
            reportGLError(GLenum(GL_INVALID_VALUE), ASCIILiteral("waitSync"), ASCIILiteral("invalid timeout"))
        }

        // This function is a no-op in WebGL 2.
    }

    @cxx
    @implementation
    func getSyncParameter(_ sync: WebCore.WebGLSync, _ pname: GCGLenum) -> WebCore.WebGLAny {
        guard !isContextLost() else {
            return WebCore.webGLAnyNull()
        }
        if !isValidObject(ASCIILiteral("getSyncParameter"), sync as WebCore.WebGLObject, isUsable: sync.isUsable()) {
            return WebCore.webGLAnyNull()
        }

        switch pname {
        case GLenum(GL_OBJECT_TYPE), GLenum(GL_SYNC_STATUS), GLenum(GL_SYNC_CONDITION), GLenum(GL_SYNC_FLAGS):
            sync.updateCache(self)
            return WebCore.webGLAnyInt(sync.getCachedResult(pname))
        default:
            reportGLError(GLenum(GL_INVALID_ENUM), ASCIILiteral("getSyncParameter"), ASCIILiteral("invalid parameter name"))
            return WebCore.webGLAnyNull()
        }
    }
}

// MARK: - WebGL2RenderingContext: parameters

extension WebCore.WebGL2RenderingContext {
    @cxx
    @implementation
    override func getParameter(_ pname: GCGLenum) -> WebCore.WebGLAny {
        guard !isContextLost() else {
            return WebCore.webGLAnyNull()
        }

        switch pname {
        case GLenum(GL_SHADING_LANGUAGE_VERSION):
            return WebCore.webGLAnyString(WTF.String(ASCIILiteral("WebGL GLSL ES 3.00")))
        case GLenum(GL_VERSION):
            return WebCore.webGLAnyString(WTF.String(ASCIILiteral("WebGL 2.0")))
        // Values, not ANGLE's macros, which Mac Catalyst's OpenGLES headers also define (GraphicsContextGL.h has them).
        case GLenum(0x8F36): // GL_COPY_READ_BUFFER_BINDING
            return WebCore.webGLAnyNullableBuffer(m_boundCopyReadBuffer.get())
        case GLenum(0x8F37): // GL_COPY_WRITE_BUFFER_BINDING
            return WebCore.webGLAnyNullableBuffer(m_boundCopyWriteBuffer.get())
        // Named in full: TextResourceDecoder.swift's import of pal makes OpenGL's alias of this constant visible too.
        case GLenum(WebCoreANGLE.GL_DRAW_FRAMEBUFFER_BINDING):
            return WebCore.webGLAnyNullableFramebuffer(drawFramebufferBinding)
        case GLenum(GL_FRAGMENT_SHADER_DERIVATIVE_HINT), GLenum(GL_MAX_3D_TEXTURE_SIZE), GLenum(GL_MAX_ARRAY_TEXTURE_LAYERS):
            return WebCore.webGLAnyInt(intParameter(pname))
        case maxClientWaitTimeoutWebGL:
            return WebCore.webGLAnyLongLong(CLongLong(maxClientWaitTimeoutNanoseconds))
        case GLenum(GL_MAX_COLOR_ATTACHMENTS):
            return WebCore.webGLAnyInt(queriedMaxColorAttachments())
        case GLenum(GL_MAX_COMBINED_FRAGMENT_UNIFORM_COMPONENTS), GLenum(GL_MAX_COMBINED_VERTEX_UNIFORM_COMPONENTS):
            return WebCore.webGLAnyLongLong(liveGraphicsContextGL.getInteger64(pname))
        case GLenum(GL_MAX_COMBINED_UNIFORM_BLOCKS):
            return WebCore.webGLAnyInt(intParameter(pname))
        case GLenum(GL_MAX_DRAW_BUFFERS):
            return WebCore.webGLAnyInt(queriedMaxDrawBuffers())
        case GLenum(GL_MAX_ELEMENT_INDEX):
            return WebCore.webGLAnyLongLong(liveGraphicsContextGL.getInteger64(pname))
        case GLenum(GL_MAX_ELEMENTS_INDICES), GLenum(GL_MAX_ELEMENTS_VERTICES), GLenum(GL_MAX_FRAGMENT_INPUT_COMPONENTS),
            GLenum(GL_MAX_FRAGMENT_UNIFORM_BLOCKS), GLenum(GL_MAX_FRAGMENT_UNIFORM_COMPONENTS),
            GLenum(GL_MAX_PROGRAM_TEXEL_OFFSET):
            return WebCore.webGLAnyInt(intParameter(pname))
        case GLenum(GL_MAX_SAMPLES):
            return WebCore.webGLAnyInt(maxSamples())
        case GLenum(GL_MAX_SERVER_WAIT_TIMEOUT):
            return WebCore.webGLAnyLongLong(liveGraphicsContextGL.getInteger64(pname))
        case GLenum(GL_MAX_TEXTURE_LOD_BIAS), GLenum(GL_MAX_TRANSFORM_FEEDBACK_INTERLEAVED_COMPONENTS),
            GLenum(GL_MAX_TRANSFORM_FEEDBACK_SEPARATE_ATTRIBS), GLenum(GL_MAX_TRANSFORM_FEEDBACK_SEPARATE_COMPONENTS):
            return WebCore.webGLAnyInt(intParameter(pname))
        case GLenum(GL_MAX_UNIFORM_BLOCK_SIZE):
            return WebCore.webGLAnyLongLong(liveGraphicsContextGL.getInteger64(pname))
        case GLenum(GL_MAX_UNIFORM_BUFFER_BINDINGS), GLenum(GL_MAX_VARYING_COMPONENTS),
            GLenum(GL_MAX_VERTEX_OUTPUT_COMPONENTS), GLenum(GL_MAX_VERTEX_UNIFORM_BLOCKS),
            GLenum(GL_MAX_VERTEX_UNIFORM_COMPONENTS), GLenum(GL_MIN_PROGRAM_TEXEL_OFFSET):
            return WebCore.webGLAnyInt(intParameter(pname))
        case GLenum(GL_PACK_ROW_LENGTH):
            return WebCore.webGLAnyInt(packParameters.rowLength)
        case GLenum(GL_PACK_SKIP_PIXELS):
            return WebCore.webGLAnyInt(packParameters.skipPixels)
        case GLenum(GL_PACK_SKIP_ROWS):
            return WebCore.webGLAnyInt(packParameters.skipRows)
        case GLenum(GL_PIXEL_PACK_BUFFER_BINDING):
            return WebCore.webGLAnyNullableBuffer(m_boundPixelPackBuffer.get())
        case GLenum(GL_PIXEL_UNPACK_BUFFER_BINDING):
            return WebCore.webGLAnyNullableBuffer(m_boundPixelUnpackBuffer.get())
        case GLenum(GL_RASTERIZER_DISCARD):
            return WebCore.webGLAnyBool(booleanParameter(pname))
        case GLenum(GL_READ_BUFFER):
            guard let readFramebuffer = m_readFramebufferBinding.get() else {
                return WebCore.webGLAnyInt(GCGLint(bitPattern: readBufferIsNoneOnDefaultFramebuffer() ? GLenum(GL_NONE) : GLenum(GL_BACK)))
            }
            return WebCore.webGLAnyInt(GCGLint(bitPattern: readFramebuffer.getReadBuffer()))
        case GLenum(GL_READ_FRAMEBUFFER_BINDING):
            return WebCore.webGLAnyNullableFramebuffer(m_readFramebufferBinding.get())
        case GLenum(GL_SAMPLER_BINDING):
            return WebCore.webGLAnyNullableSampler(m_boundSamplers[activeTextureUnitIndex].get())
        case GLenum(GL_TEXTURE_BINDING_2D_ARRAY):
            return WebCore.webGLAnyNullableTexture(activeTexture2DArrayBinding)
        case GLenum(GL_TEXTURE_BINDING_3D):
            return WebCore.webGLAnyNullableTexture(activeTexture3DBinding)
        case GLenum(GL_TRANSFORM_FEEDBACK_ACTIVE):
            return WebCore.webGLAnyBool(booleanParameter(pname))
        case GLenum(GL_TRANSFORM_FEEDBACK_BUFFER_BINDING):
            return WebCore.webGLAnyNullableBuffer(m_boundTransformFeedbackBuffer.get())
        case GLenum(GL_TRANSFORM_FEEDBACK_BINDING):
            let transformFeedback = m_boundTransformFeedback.get()
            if let transformFeedback, let defaultTransformFeedback = m_defaultTransformFeedback.get(),
                transformFeedback.isSameObject(defaultTransformFeedback as WebCore.WebGLObject)
            {
                return WebCore.webGLAnyNull()
            }
            return WebCore.webGLAnyNullableTransformFeedback(transformFeedback)
        case GLenum(GL_TRANSFORM_FEEDBACK_PAUSED):
            return WebCore.webGLAnyBool(booleanParameter(pname))
        case GLenum(GL_UNIFORM_BUFFER_BINDING):
            return WebCore.webGLAnyNullableBuffer(m_boundUniformBuffer.get())
        case GLenum(GL_UNIFORM_BUFFER_OFFSET_ALIGNMENT):
            return WebCore.webGLAnyInt(intParameter(pname))
        case GLenum(GL_UNPACK_IMAGE_HEIGHT):
            return WebCore.webGLAnyInt(unpackParameters.imageHeight)
        case GLenum(GL_UNPACK_ROW_LENGTH):
            return WebCore.webGLAnyInt(unpackParameters.rowLength)
        case GLenum(GL_UNPACK_SKIP_IMAGES):
            return WebCore.webGLAnyInt(unpackParameters.skipImages)
        case GLenum(GL_UNPACK_SKIP_PIXELS):
            return WebCore.webGLAnyInt(unpackParameters.skipPixels)
        case GLenum(GL_UNPACK_SKIP_ROWS):
            return WebCore.webGLAnyInt(unpackParameters.skipRows)
        case GLenum(GL_VERTEX_ARRAY_BINDING):
            let vertexArrayObject = liveVertexArrayObjectBinding
            if vertexArrayObject.isDefaultObject() {
                return WebCore.webGLAnyNull()
            }
            return WebCore.webGLAnyNullableVertexArrayObject(WebCore.dynamicDowncastWebGLVertexArrayObject(vertexArrayObject))
        case GLenum(GL_MAX_CLIP_DISTANCES_ANGLE), GLenum(GL_MAX_CULL_DISTANCES_ANGLE),
            GLenum(GL_MAX_COMBINED_CLIP_AND_CULL_DISTANCES_ANGLE), GLenum(GL_CLIP_DISTANCE0_ANGLE),
            GLenum(GL_CLIP_DISTANCE1_ANGLE), GLenum(GL_CLIP_DISTANCE2_ANGLE), GLenum(GL_CLIP_DISTANCE3_ANGLE),
            GLenum(GL_CLIP_DISTANCE4_ANGLE), GLenum(GL_CLIP_DISTANCE5_ANGLE), GLenum(GL_CLIP_DISTANCE6_ANGLE),
            GLenum(GL_CLIP_DISTANCE7_ANGLE):
            if hasWebGLClipCullDistance {
                if pname >= GLenum(GL_CLIP_DISTANCE0_ANGLE) && pname <= GLenum(GL_CLIP_DISTANCE7_ANGLE) {
                    return WebCore.webGLAnyBool(booleanParameter(pname))
                }
                return WebCore.webGLAnyUnsigned(unsignedIntParameter(pname))
            }
            reportGLError(
                GLenum(GL_INVALID_ENUM),
                ASCIILiteral("getParameter"),
                ASCIILiteral("invalid parameter name, WEBGL_clip_cull_distance not enabled")
            )
            return WebCore.webGLAnyNull()
        case GLenum(GL_PROVOKING_VERTEX_ANGLE):
            if hasWebGLProvokingVertex {
                return WebCore.webGLAnyUnsigned(unsignedIntParameter(GLenum(GL_PROVOKING_VERTEX_ANGLE)))
            }
            reportGLError(
                GLenum(GL_INVALID_ENUM),
                ASCIILiteral("getParameter"),
                ASCIILiteral("invalid parameter name, WEBGL_provoking_vertex not enabled")
            )
            return WebCore.webGLAnyNull()
        case GLenum(GL_MIN_FRAGMENT_INTERPOLATION_OFFSET_OES), GLenum(GL_MAX_FRAGMENT_INTERPOLATION_OFFSET_OES),
            GLenum(GL_FRAGMENT_INTERPOLATION_OFFSET_BITS_OES):
            if hasOESShaderMultisampleInterpolation {
                if pname == GLenum(GL_FRAGMENT_INTERPOLATION_OFFSET_BITS_OES) {
                    return WebCore.webGLAnyInt(intParameter(pname))
                }
                return WebCore.webGLAnyFloat(floatParameter(pname))
            }
            reportGLError(
                GLenum(GL_INVALID_ENUM),
                ASCIILiteral("getParameter"),
                ASCIILiteral("invalid parameter name, OES_shader_multisample_interpolation not enabled")
            )
            return WebCore.webGLAnyNull()
        default:
            return super.getParameter(pname)
        }
    }

    @cxx
    @implementation
    override func getInt64Parameter(_ pname: GCGLenum) -> CLongLong {
        liveGraphicsContextGL.getInteger64(pname)
    }

    @cxx
    @implementation
    func getIndexedParameter(_ target: GCGLenum, _ index: GCGLuint) -> WebCore.WebGLAny {
        guard !isContextLost() else {
            return WebCore.webGLAnyNull()
        }

        switch target {
        case GLenum(GL_TRANSFORM_FEEDBACK_BUFFER_BINDING):
            var buffer = WebCore.RefPtrWebGLBuffer()
            if !boundTransformFeedback.getBoundIndexedTransformFeedbackBuffer(index, &buffer) {
                reportGLError(GLenum(GL_INVALID_VALUE), ASCIILiteral("getIndexedParameter"), ASCIILiteral("index out of range"))
                return WebCore.webGLAnyNull()
            }
            return WebCore.webGLAnyNullableBuffer(buffer.get())
        case GLenum(GL_TRANSFORM_FEEDBACK_BUFFER_SIZE), GLenum(GL_TRANSFORM_FEEDBACK_BUFFER_START),
            GLenum(GL_UNIFORM_BUFFER_SIZE), GLenum(GL_UNIFORM_BUFFER_START):
            return WebCore.webGLAnyLongLong(CLongLong(liveGraphicsContextGL.getInteger64i(target, index)))
        case GLenum(GL_UNIFORM_BUFFER_BINDING):
            if Int(index) >= Int(m_boundIndexedUniformBuffers.size()) {
                reportGLError(GLenum(GL_INVALID_VALUE), ASCIILiteral("getIndexedParameter"), ASCIILiteral("index out of range"))
                return WebCore.webGLAnyNull()
            }
            return WebCore.webGLAnyNullableBuffer(m_boundIndexedUniformBuffers[Int(index)].get())
        // OES_draw_buffers_indexed
        case GLenum(GL_BLEND_EQUATION_RGB), GLenum(GL_BLEND_EQUATION_ALPHA), GLenum(GL_BLEND_SRC_RGB),
            GLenum(GL_BLEND_SRC_ALPHA), GLenum(GL_BLEND_DST_RGB), GLenum(GL_BLEND_DST_ALPHA), GLenum(GL_COLOR_WRITEMASK):
            if !hasOESDrawBuffersIndexed {
                reportGLError(
                    GLenum(GL_INVALID_ENUM),
                    ASCIILiteral("getIndexedParameter"),
                    ASCIILiteral("invalid parameter name, OES_draw_buffers_indexed not enabled")
                )
                return WebCore.webGLAnyNull()
            }
            if index >= GCGLuint(bitPattern: queriedMaxDrawBuffers()) {
                reportGLError(GLenum(GL_INVALID_VALUE), ASCIILiteral("getIndexedParameter"), ASCIILiteral("index out of range"))
                return WebCore.webGLAnyNull()
            }
            if target == GLenum(GL_COLOR_WRITEMASK) {
                return WebCore.webGLAnyBoolVector(getIndexedBooleanArrayParameter(target, index))
            }
            return WebCore.webGLAnyInt(liveGraphicsContextGL.getIntegeri(target, index))
        default:
            reportGLError(GLenum(GL_INVALID_ENUM), ASCIILiteral("getIndexedParameter"), ASCIILiteral("invalid parameter name"))
            return WebCore.webGLAnyNull()
        }
    }

    @cxx
    @implementation
    override func validateCapability(_ functionName: ASCIILiteral, _ cap: GCGLenum) -> Bool {
        switch cap {
        case GLenum(GL_CLIP_DISTANCE0_ANGLE), GLenum(GL_CLIP_DISTANCE1_ANGLE), GLenum(GL_CLIP_DISTANCE2_ANGLE),
            GLenum(GL_CLIP_DISTANCE3_ANGLE), GLenum(GL_CLIP_DISTANCE4_ANGLE), GLenum(GL_CLIP_DISTANCE5_ANGLE),
            GLenum(GL_CLIP_DISTANCE6_ANGLE), GLenum(GL_CLIP_DISTANCE7_ANGLE):
            if hasWebGLClipCullDistance {
                return true
            }
            reportGLError(
                GLenum(GL_INVALID_ENUM),
                functionName,
                ASCIILiteral("invalid capability, WEBGL_clip_cull_distance not enabled")
            )
            return false
        case GLenum(GL_RASTERIZER_DISCARD):
            return true
        // The base's cases: Swift cannot call the base's protected member through super.
        // FIXME: Call super.validateCapability when Swift can call a C++ base's protected member through super.
        case GLenum(GL_BLEND), GLenum(GL_CULL_FACE), GLenum(GL_DEPTH_TEST), GLenum(GL_DITHER), GLenum(GL_POLYGON_OFFSET_FILL),
            GLenum(GL_SAMPLE_ALPHA_TO_COVERAGE), GLenum(GL_SAMPLE_COVERAGE), GLenum(GL_SCISSOR_TEST), GLenum(GL_STENCIL_TEST):
            return true
        case GLenum(GL_POLYGON_OFFSET_LINE_ANGLE):
            if hasWebGLPolygonMode {
                return true
            }
            reportGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("invalid capability, WEBGL_polygon_mode not enabled"))
            return false
        case GLenum(GL_DEPTH_CLAMP_EXT):
            if hasEXTDepthClamp {
                return true
            }
            reportGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("invalid capability, EXT_depth_clamp not enabled"))
            return false
        default:
            reportGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("invalid capability"))
            return false
        }
    }

    @cxx
    @implementation
    override func maxDrawBuffers() -> GCGLint {
        queriedMaxDrawBuffers()
    }

    /// maxDrawBuffers's body, which this file calls directly: Swift cannot call an override of the base's protected
    /// member, and the class is final, so the virtual call reaches this body too.
    fileprivate func queriedMaxDrawBuffers() -> GCGLint {
        if cachedMaxDrawBuffers == 0 {
            cachedMaxDrawBuffers = liveGraphicsContextGL.getInteger(GLenum(GL_MAX_DRAW_BUFFERS))
        }
        return cachedMaxDrawBuffers
    }

    @cxx
    @implementation
    override func maxColorAttachments() -> GCGLint {
        queriedMaxColorAttachments()
    }

    /// maxColorAttachments's body, which this file calls directly: Swift cannot call an override of the base's
    /// protected member, and the class is final, so the virtual call reaches this body too.
    fileprivate func queriedMaxColorAttachments() -> GCGLint {
        // DrawBuffers requires MAX_COLOR_ATTACHMENTS == MAX_DRAW_BUFFERS
        if cachedMaxColorAttachments == 0 {
            cachedMaxColorAttachments = liveGraphicsContextGL.getInteger(GLenum(GL_MAX_DRAW_BUFFERS))
        }
        return cachedMaxColorAttachments
    }
}

// MARK: - WebGLRenderingContext

// The WebGL 1 context's members that read m_activeQuery, which Swift sees only in the file that SWIFT_PRIVATE_FILEID
// names, this one.
extension WebCore.WebGLRenderingContext {
    /// Whether the query is the active one.
    private func isActiveQuery(_ query: WebCore.WebGLTimerQueryEXT) -> Bool {
        guard let active = m_activeQuery.get() else {
            return false
        }
        return active.isSameObject(query)
    }

    /// EXTDisjointTimerQuery's deleteQueryEXT, which its C++ caller calls holding the object graph lock.
    @cxx
    @implementation
    func deleteQueryEXTBody(_ held: WebCore.WebGLObjectGraphLockHeld, _ query: WebCore.WebGLTimerQueryEXT?) {
        checkObjectGraphLock(held)
        guard let query else {
            return
        }
        if !query.validate(self) {
            reportGLError(GLenum(GL_INVALID_OPERATION), ASCIILiteral("delete"), ASCIILiteral("object does not belong to this context"))
            return
        }
        if query.isDeleted() {
            return
        }
        if isActiveQuery(query) {
            m_activeQuery.set(WebCore.RefPtrWebGLTimerQueryEXT())
            assert(query.target() == GLenum(GL_TIME_ELAPSED_EXT))
            liveGraphicsContextGL.endQueryEXT(GLenum(GL_TIME_ELAPSED_EXT))
        }
        query.deleteObject(held, liveGraphicsContextGL)
    }

    /// EXTDisjointTimerQuery's beginQueryEXT, which its C++ caller calls holding the object graph lock.
    @cxx
    @implementation
    func beginQueryEXTBody(_ held: WebCore.WebGLObjectGraphLockHeld, _ target: GCGLenum, _ query: WebCore.WebGLTimerQueryEXT) {
        checkObjectGraphLock(held)
        let functionName = ASCIILiteral("beginQueryEXT")
        if !isValidObject(functionName, query as WebCore.WebGLObject, isUsable: query.isUsable()) {
            return
        }

        // The WebGL extension requires ending time elapsed queries when they are deleted.
        // Ending non-active queries is invalid so m_activeQuery is used to track them and
        // to defer query results until control is returned to the user agent's main loop.

        if target != GLenum(GL_TIME_ELAPSED_EXT) {
            reportGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("invalid target"))
            return
        }
        if query.target() != 0 && query.target() != target {
            reportGLError(GLenum(GL_INVALID_OPERATION), functionName, ASCIILiteral("query type does not match target"))
            return
        }
        if m_activeQuery.get() != nil {
            reportGLError(GLenum(GL_INVALID_OPERATION), functionName, ASCIILiteral("query object of target is already active"))
            return
        }
        m_activeQuery.set(WebCore.RefPtrWebGLTimerQueryEXT(query))
        liveGraphicsContextGL.beginQueryEXT(target, query.object())
    }

    /// Ends the active query and returns it, for the C++ caller to make its result available from a microtask, or null
    /// after an error.
    @cxx
    @implementation
    func endQueryEXTBody(_ held: WebCore.WebGLObjectGraphLockHeld, _ target: GCGLenum) -> WebCore.RefPtrWebGLTimerQueryEXT {
        checkObjectGraphLock(held)
        let functionName = ASCIILiteral("endQueryEXT")
        if target != GLenum(GL_TIME_ELAPSED_EXT) {
            reportGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("invalid target"))
            return WebCore.RefPtrWebGLTimerQueryEXT()
        }
        guard let active = m_activeQuery.get() else {
            reportGLError(GLenum(GL_INVALID_OPERATION), functionName, ASCIILiteral("query object of target is not active"))
            return WebCore.RefPtrWebGLTimerQueryEXT()
        }
        liveGraphicsContextGL.endQueryEXT(target)
        m_activeQuery.set(WebCore.RefPtrWebGLTimerQueryEXT())
        return WebCore.RefPtrWebGLTimerQueryEXT(active)
    }

    /// EXTDisjointTimerQuery's getQueryEXT for a context that is not lost: the value of query parameter pname for
    /// target, or null after an error.
    func getQueryEXT(_ target: GCGLenum, _ pname: GCGLenum) -> WebCore.WebGLAny {
        let functionName = ASCIILiteral("getQueryEXT")
        if target != GLenum(GL_TIME_ELAPSED_EXT) && target != GLenum(GL_TIMESTAMP_EXT) {
            reportGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("invalid target"))
            return WebCore.webGLAnyNull()
        }
        switch pname {
        case GLenum(GL_CURRENT_QUERY_EXT):
            if target == GLenum(GL_TIME_ELAPSED_EXT) {
                return WebCore.webGLAnyNullableTimerQueryEXT(m_activeQuery.get())
            }
            return WebCore.webGLAnyNull()
        case GLenum(GL_QUERY_COUNTER_BITS_EXT):
            return WebCore.webGLAnyInt(liveGraphicsContextGL.getQueryiEXT(target, pname))
        default:
            break
        }
        reportGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("invalid parameter name"))
        return WebCore.webGLAnyNull()
    }

    /// EXTDisjointTimerQuery's getQueryObjectEXT: the value of query parameter pname of query, or null after an error.
    @cxx
    @implementation
    func getQueryObjectEXTBody(_ query: WebCore.WebGLTimerQueryEXT, _ pname: GCGLenum) -> WebCore.WebGLAny {
        let functionName = ASCIILiteral("getQueryObjectEXT")
        if !isValidObject(functionName, query as WebCore.WebGLObject, isUsable: query.isUsable()) {
            return WebCore.webGLAnyNull()
        }
        if query.target() == 0 {
            reportGLError(GLenum(GL_INVALID_OPERATION), functionName, ASCIILiteral("query has not been used"))
            return WebCore.webGLAnyNull()
        }
        if isActiveQuery(query) {
            reportGLError(GLenum(GL_INVALID_OPERATION), functionName, ASCIILiteral("query is currently active"))
            return WebCore.webGLAnyNull()
        }
        switch pname {
        case GLenum(GL_QUERY_RESULT_EXT):
            if !query.isResultAvailable() {
                return WebCore.webGLAnyInt(0)
            }
            return WebCore.webGLAnyUnsignedLongLong(liveGraphicsContextGL.getQueryObjectui64EXT(query.object(), pname))
        case GLenum(GL_QUERY_RESULT_AVAILABLE_EXT):
            if !query.isResultAvailable() {
                return WebCore.webGLAnyBool(false)
            }
            return WebCore.webGLAnyBool(liveGraphicsContextGL.getQueryObjectiEXT(query.object(), pname) != 0)
        default:
            break
        }
        reportGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("invalid parameter name"))
        return WebCore.webGLAnyNull()
    }

    @cxx
    @implementation
    override func getInt64Parameter(_ pname: GCGLenum) -> CLongLong {
        liveGraphicsContextGL.getInteger64EXT(pname)
    }

    @cxx
    @implementation
    override func maxDrawBuffers() -> GCGLint {
        if !isDrawBuffersSupported() {
            return 0
        }
        let graphicsContext = liveGraphicsContextGL
        if cachedMaxDrawBuffers == 0 {
            cachedMaxDrawBuffers = graphicsContext.getInteger(GLenum(GL_MAX_DRAW_BUFFERS_EXT))
        }
        if cachedMaxColorAttachments == 0 {
            cachedMaxColorAttachments = graphicsContext.getInteger(GLenum(GL_MAX_COLOR_ATTACHMENTS_EXT))
        }
        // WEBGL_draw_buffers requires MAX_COLOR_ATTACHMENTS >= MAX_DRAW_BUFFERS.
        return min(cachedMaxDrawBuffers, cachedMaxColorAttachments)
    }

    @cxx
    @implementation
    override func maxColorAttachments() -> GCGLint {
        if !isDrawBuffersSupported() {
            return 0
        }
        if cachedMaxColorAttachments == 0 {
            cachedMaxColorAttachments = liveGraphicsContextGL.getInteger(GLenum(GL_MAX_COLOR_ATTACHMENTS_EXT))
        }
        return cachedMaxColorAttachments
    }

    @cxx
    @implementation
    override func getFramebufferAttachmentParameter(
        _ target: GCGLenum,
        _ attachment: GCGLenum,
        _ pname: GCGLenum
    ) -> WebCore.WebGLAny {
        guard !isContextLost() else {
            return WebCore.webGLAnyNull()
        }
        let functionName = ASCIILiteral("getFramebufferAttachmentParameter")
        if !isValidFramebufferFuncParameters(functionName, target, attachment) {
            return WebCore.webGLAnyNull()
        }
        guard let framebuffer = drawFramebufferBinding, framebuffer.object() != 0 else {
            reportGLError(GLenum(GL_INVALID_OPERATION), functionName, ASCIILiteral("no framebuffer bound"))
            return WebCore.webGLAnyNull()
        }
        #if ENABLE_WEBXR
        if framebuffer.isOpaque() {
            reportGLError(
                GLenum(GL_INVALID_OPERATION),
                functionName,
                ASCIILiteral("An opaque framebuffer's attachments cannot be inspected or changed")
            )
            return WebCore.webGLAnyNull()
        }
        #endif
        let texture = WebCore.webGLFramebufferAttachedTexture(framebuffer, attachment).get()
        let renderbuffer = WebCore.webGLFramebufferAttachedRenderbuffer(framebuffer, attachment).get()
        if texture == nil && renderbuffer == nil {
            if pname == GLenum(GL_FRAMEBUFFER_ATTACHMENT_OBJECT_TYPE) {
                return WebCore.webGLAnyUnsigned(UInt32(GL_NONE))
            }
            // OpenGL ES 2.0 specifies INVALID_ENUM in this case, while desktop GL specifies INVALID_OPERATION.
            reportGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("invalid parameter name"))
            return WebCore.webGLAnyNull()
        }
        let isTexture = texture != nil
        switch pname {
        case GLenum(GL_FRAMEBUFFER_ATTACHMENT_OBJECT_TYPE):
            return WebCore.webGLAnyUnsigned(isTexture ? UInt32(GL_TEXTURE) : UInt32(GL_RENDERBUFFER))
        case GLenum(GL_FRAMEBUFFER_ATTACHMENT_OBJECT_NAME):
            if let texture {
                return WebCore.webGLAnyNullableTexture(texture)
            }
            return WebCore.webGLAnyNullableRenderbuffer(renderbuffer)
        case GLenum(GL_FRAMEBUFFER_ATTACHMENT_TEXTURE_LEVEL), GLenum(GL_FRAMEBUFFER_ATTACHMENT_TEXTURE_CUBE_MAP_FACE):
            if !isTexture {
                break
            }
            return WebCore.webGLAnyInt(
                liveGraphicsContextGL.getFramebufferAttachmentParameteri(target, attachment, pname)
            )
        case GLenum(GL_FRAMEBUFFER_ATTACHMENT_COLOR_ENCODING_EXT):
            if !isSRGBEnabled {
                reportGLError(
                    GLenum(GL_INVALID_ENUM),
                    functionName,
                    ASCIILiteral("invalid parameter name, EXT_sRGB not enabled")
                )
                return WebCore.webGLAnyNull()
            }
            return WebCore.webGLAnyInt(
                liveGraphicsContextGL.getFramebufferAttachmentParameteri(target, attachment, pname)
            )
        case GLenum(GL_FRAMEBUFFER_ATTACHMENT_COMPONENT_TYPE_EXT):
            if !isColorBufferHalfFloatOrFloatEnabled {
                reportGLError(
                    GLenum(GL_INVALID_ENUM),
                    functionName,
                    ASCIILiteral(
                        "invalid parameter name, EXT_color_buffer_half_float or WEBGL_color_buffer_float not enabled"
                    )
                )
                return WebCore.webGLAnyNull()
            }
            if attachment == GLenum(GL_DEPTH_STENCIL_ATTACHMENT) {
                reportGLError(
                    GLenum(GL_INVALID_OPERATION),
                    functionName,
                    ASCIILiteral("component type cannot be queried for DEPTH_STENCIL_ATTACHMENT")
                )
                return WebCore.webGLAnyNull()
            }
            return WebCore.webGLAnyInt(
                liveGraphicsContextGL.getFramebufferAttachmentParameteri(target, attachment, pname)
            )
        default:
            break
        }
        reportGLError(GLenum(GL_INVALID_ENUM), functionName, ASCIILiteral("invalid parameter name"))
        return WebCore.webGLAnyNull()
    }
}

#endif
