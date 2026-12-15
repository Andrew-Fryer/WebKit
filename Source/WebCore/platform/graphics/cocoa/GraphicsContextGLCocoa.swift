// Copyright (C) 2009-2021 Apple Inc. All rights reserved.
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

internal import CoreGraphics
internal import CoreVideo
internal import IOSurface
internal import WebCoreANGLE
internal import WebCoreWebGL
import WebCore_Private.Core.GraphicsContextGLCocoa
import WebCore_Private.Core.PixelBufferConformerCV
import WebCore_Private.Core.PixelBufferSwiftBridge

// The drawing buffer surfaces of a Cocoa shell's island platform, of the context's colour space, alpha and owner, and
// the IOSurfaceCores of its last display buffers, which the shell's C++ adopts as IOSurfaces. The cache is as long as,
// and filled on the same misses as, the C++ shell's cache of their IOSurfaces.
final class GraphicsContextGLCocoaSurfaces: CocoaGLSurfaceFactory {
    private struct Cache {
        private var surfaces: [IOSurfaceCore] = []
        private var next = 0

        mutating func surface(_ surface: IOSurfaceRef) -> IOSurfaceCore {
            if let cached = surfaces.first(where: { $0.surface === surface }) {
                return cached
            }
            let core = IOSurfaceCore(surface: surface, colorSpace: nil)
            if surfaces.count < CocoaGLPlatform.maxReusedDrawingBuffers {
                surfaces.append(core)
            } else {
                surfaces[next] = core
                next = (next + 1) % CocoaGLPlatform.maxReusedDrawingBuffers
            }
            return core
        }
    }

    var colorSpace: CGColorSpace
    private let alphaPremultiplication: WebCore.AlphaPremultiplication?
    // The shell's resource owner's, which the shell keeps for its whole life, or MACH_PORT_NULL.
    private let ownershipIdentity: mach_port_t
    private var displayBufferSurfaces = Cache()

    init(colorSpace: CGColorSpace, alpha: Bool, premultipliedAlpha: Bool, ownershipIdentity: mach_port_t) {
        self.colorSpace = colorSpace
        self.alphaPremultiplication = alpha ? (premultipliedAlpha ? .Premultiplied : .Unpremultiplied) : nil
        self.ownershipIdentity = ownershipIdentity
    }

    func createDrawingBufferSurface(width: Int32, height: Int32) -> IOSurfaceRef? {
        guard let surface = IOSurfaceCore.create(pool: nil, width: width, height: height, colorSpace: colorSpace, name: .GraphicsContextGL, format: .BGRA, useLosslessCompression: false, alphaPremultiplication: alphaPremultiplication) else {
            return nil
        }
        if ownershipIdentity != mach_port_t(MACH_PORT_NULL) {
            surface.setOwnershipIdentity(ownershipIdentity)
        }
        return surface.surface
    }

    func displayBufferSurface(_ surface: IOSurfaceRef) -> IOSurfaceCore {
        displayBufferSurfaces.surface(surface)
    }
}

extension WebCore.GraphicsContextGLCocoa {
    private var shell: GLShell {
        // Safety: islandShell() is the reference made in the constructor, which only the destructor releases.
        unsafe GLShell.fromReference(islandShell())
    }

    private var surfaces: GraphicsContextGLCocoaSurfaces? {
        shell.cocoaSurfaceFactory as? GraphicsContextGLCocoaSurfaces
    }

    @cxx
    @implementation
    func swiftCreateCocoaPlatform(_ contextID: UInt64, _ isWebGL2: Bool, _ alpha: Bool, _ premultipliedAlpha: Bool, _ powerPreference: UInt8, _ windowGPUID: UInt64, _ xrCompatible: Bool, _ ownershipIdentity: UInt32, _ maximumSurfaceWidth: Int32, _ maximumSurfaceHeight: Int32) -> Bool {
        let surfaces = GraphicsContextGLCocoaSurfaces(colorSpace: WebCore.platformColorSpace(m_drawingBufferColorSpace), alpha: alpha, premultipliedAlpha: premultipliedAlpha, ownershipIdentity: ownershipIdentity)
        return shell.createCocoaPlatform(contextID: contextID, isWebGL2: isWebGL2, alpha: alpha, powerPreference: powerPreference, windowGPUID: windowGPUID, xrCompatible: xrCompatible, ownershipIdentity: ownershipIdentity, maximumSurfaceWidth: maximumSurfaceWidth, maximumSurfaceHeight: maximumSurfaceHeight, surfaceFactory: surfaces)
    }

    @cxx
    @implementation
    func swiftDisplayBufferSurfaceState() -> UInt {
        guard let surfaces, let surface = shell.cocoaDisplayBufferSurface() else {
            return 0
        }
        return IOSurfaceCore.retained(surfaces.displayBufferSurface(surface))
    }

    @cxx
    @implementation
    func swiftCopySurfaceBufferState(_ bufferType: WebCore.GraphicsContextGLSurfaceBuffer) -> UInt {
        guard let surface = shell.context?.copySurfaceBuffer(bufferType == .DisplayBuffer ? 1 : 0) else {
            return 0
        }
        return IOSurfaceCore.retained(IOSurfaceCore(surface: surface, colorSpace: nil))
    }

    // Only after the constructor made the platform.
    private var platform: CocoaGLPlatform {
        guard let platform = shell.platform else {
            preconditionFailure("The shell has no Cocoa platform yet")
        }
        return platform
    }

    /// The island's Cocoa platform reshapes the drawing buffers, so this is never called.
    @cxx
    @implementation
    public override func reshapeDrawingBuffer() -> Bool {
        // The island's Cocoa platform reshapes the drawing buffers.
        assertionFailure()
        return false
    }

    /// Sets the drawing buffer's colour space, which the next drawing buffers are made in.
    @cxx
    @implementation
    public override func setDrawingBufferColorSpace(_ colorSpace: WebCore.ColorSpace) {
        guard let context = shell.context, context.makeCurrentForPlatform() else {
            return
        }
        if m_drawingBufferColorSpace == colorSpace {
            return
        }
        m_drawingBufferColorSpace = colorSpace
        surfaces?.colorSpace = WebCore.platformColorSpace(m_drawingBufferColorSpace)
        context.drawingBufferColorSpaceDidChange()
    }

    #if ENABLE_WEBXR
    // Only after createIslandContext() made the context.
    private var island: GLContext {
        guard let context = shell.context else {
            preconditionFailure("The shell has no context yet")
        }
        return context
    }
    #endif

    /// Whether a spare drawing buffer is still in use by the compositor.
    @cxx
    @implementation
    public func hasSpareDrawingBuffersInUse() -> Bool {
        platform.hasSpareDrawingBuffersInUse()
    }

    /// Releases the spare drawing buffers that are not in use.
    @cxx
    @implementation
    public func releaseIdleSpareDrawingBuffers() {
        platform.releaseIdleSpareDrawingBuffers()
    }

    /// The number of spare drawing buffers, for tests.
    @cxx
    @implementation
    public func spareDrawingBufferCountForTesting() -> Int {
        platform.spareDrawingBufferCountForTesting()
    }

    /// The number of volatile spare drawing buffers, as the kernel has it, for tests.
    @cxx
    @implementation
    public func volatileSpareDrawingBufferCountForTesting() -> Int {
        platform.volatileSpareDrawingBufferCountForTesting()
    }

    /// Waits until the context's submitted work is scheduled.
    @cxx
    @implementation
    public func waitUntilWorkScheduled() {
        platform.waitUntilWorkScheduled()
    }

    // The unit tests' createPbufferAndAttachIOSurface() and destroyPbufferAndDetachIOSurface() forward to these. The
    // platform's display and config are the ones the C++ copied when it initialized the context: the platform keeps
    // them until the destructor, after which nothing calls these. Without a platform, as EGL does for the null
    // display the C++ would pass, they make no pbuffer.
    @cxx
    @implementation
    func createPbufferAndAttachIOSurfaceBody(
        _ target: GCGLenum,
        _ usage: WebCore.GraphicsContextGLCocoa.PbufferAttachmentUsage,
        _ internalFormat: GCGLenum,
        _ width: GCGLsizei,
        _ height: GCGLsizei,
        _ type: GCGLenum,
        _ surface: IOSurfaceRef?,
        _ plane: GCGLuint
    ) -> ANGLESurface {
        if target != GCGLenum(GL_TEXTURE_2D) {
            GLLog.debug("Unknown texture target \(Int32(bitPattern: target)).")
            return ANGLESurface()
        }
        let usageHint: EGLint =
            if usage == .Read {
                EGL_IOSURFACE_READ_HINT_ANGLE
            } else if usage == .Write {
                EGL_IOSURFACE_WRITE_HINT_ANGLE
            } else {
                EGL_IOSURFACE_READ_HINT_ANGLE | EGL_IOSURFACE_WRITE_HINT_ANGLE
            }
        guard let platform = shell.platform else {
            return ANGLESurface()
        }
        return platform.createPbufferAndAttachIOSurface(
            surface,
            width: width,
            height: height,
            plane: plane,
            target: target,
            internalFormat: internalFormat,
            type: type,
            usageHint: usageHint
        )
    }

    @cxx
    @implementation
    func destroyPbufferAndDetachIOSurfaceBody(_ handle: ANGLESurface) {
        shell.platform?.destroyPbufferAndDetachIOSurface(handle)
    }

    #if ENABLE_WEBXR
    /// Binds the external image to the target.
    @cxx
    @implementation
    public override func bindExternalImage(_ target: GCGLenum, _ image: GCGLExternalImage) {
        island.bindExternalImage(target, image)
    }

    /// Enables the extensions WebXR requires; returns false if one could not be enabled.
    @cxx
    @implementation
    public override func enableRequiredWebXRExtensions() -> Bool {
        island.enableRequiredWebXRExtensions()
    }
    #endif
}

#if ENABLE_VIDEO
extension WebCore.GLContextCallbacks {
    /// A frame converted to '420f', for the video uploads, or nil if it couldn't be.
    @cxx
    @implementation
    public static func convertPixelBufferTo420f(_ pixelBuffer: CVPixelBuffer?) -> CVPixelBuffer? {
        var conformer = WebCore.PixelBufferConformerCV(kCVPixelFormatType_420YpCbCr8BiPlanarFullRange)
        return WebCore.copyConvertedPixelBuffer(&conformer, pixelBuffer)
    }
}
#endif

#endif
