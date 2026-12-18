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

#if ENABLE_GPU_PROCESS && ENABLE_WEBGL

internal import CxxStdlib
internal import WebKit_Internal
internal import WebCore_Private
internal import wtf

private typealias SpanSenders = WebKit.RemoteGraphicsContextGLProxySpanSenders

// The web process side of the WebGL context: each call is a message on the context's stream to RemoteGraphicsContextGL
// in the GPU process (the sends are CxxStreamSenders'). A send or a reply that fails loses the context.
extension WebKit.RemoteGraphicsContextGLProxy {
    /// Runs send on the stream connection, unless the context is lost, and loses the context if send fails.
    ///
    /// Returns whether the message was sent.
    @discardableResult
    private func sendOrLoseContext(_ send: (IPC.StreamClientConnection) -> Bool) -> Bool {
        guard !isContextLost(), let connection = m_streamConnection.get() else {
            return false
        }
        if !send(connection) {
            markContextLost()
            return false
        }
        return true
    }

    /// Sends a simulated context event, for tests, to the GPU process.
    @cxx
    @implementation
    public func simulateEventForTesting(_ event: WebCore.GraphicsContextGLSimulatedEventForTesting) {
        sendOrLoseContext { connection in
            Messages.RemoteGraphicsContextGL.sendSimulateEventForTesting(connection, m_identifier, event) == .NoError
        }
    }

    /// The GPU process reports the context lost: lose it here too.
    @cxx
    @implementation
    public func wasLost() {
        guard !isContextLost() else {
            return
        }
        markContextLost()
    }

    /// Drops the GPU process connection and loses the context.
    @cxx
    @implementation
    public func markContextLost() {
        disconnectGpuProcessIfNeeded()
        forceContextLost()
    }

    /// The errors the GPU process holds for the context, or none once the context is lost.
    @cxx
    @implementation
    public func getErrors() -> GCGLErrorCodeSet {
        guard !isContextLost(), let connection = m_streamConnection.get() else {
            return GCGLErrorCodeSet()
        }
        let reply = Messages.RemoteGraphicsContextGL.sendGetErrors(connection, m_identifier)
        if !reply.succeeded {
            markContextLost()
        }
        // The reply is the error set's bits; only the set's members' bits are valid.
        let bits = reply.returnValue
        let validBits =
            GCGLErrorCode.ContextLost.rawValue | GCGLErrorCode.InvalidFramebufferOperation.rawValue
            | GCGLErrorCode.OutOfMemory.rawValue | GCGLErrorCode.InvalidOperation.rawValue
            | GCGLErrorCode.InvalidValue.rawValue | GCGLErrorCode.InvalidEnum.rawValue
        if bits & ~validBits != 0 {
            markContextLost()
            return GCGLErrorCodeSet()
        }
        return GCGLErrorCodeSet.fromRaw(bits)
    }

    /// The GPU process connection closed: forget it, and lose the context.
    @cxx
    @implementation
    public func didClose(_ connection: IPC.Connection) {
        assert(!isContextLost())
        abandonGpuProcess()
        markContextLost()
    }

    /// Sets the drawing buffer's colour space in the GPU process, and keeps it once it is sent.
    @cxx
    @implementation
    public func setDrawingBufferColorSpace(_ colorSpace: WebCore.ColorSpace) {
        let sent = sendOrLoseContext { connection in
            Messages.RemoteGraphicsContextGL.sendSetDrawingBufferColorSpace(connection, m_identifier, colorSpace) == .NoError
        }
        if sent {
            m_drawingBufferColorSpace = colorSpace
        }
    }

    /// The next name for a WebGL object, counted per context.
    @cxx
    @implementation
    public func createObjectName() -> UInt32 {
        m_nextObjectName &+= 1
        return m_nextObjectName
    }

    /// Whether the extension is enabled or can be requested, once the GPU process has said which.
    @cxx
    @implementation
    public func supportsExtension(_ ext: WebCore.GCGLExtension) -> Bool {
        waitUntilInitialized()
        return baseSupportsExtension(ext)
    }

    /// Resizes the drawing buffer in the GPU process, unless it already has the size.
    @cxx
    @implementation
    public func reshape(_ width: Int32, _ height: Int32) {
        guard !isContextLost(), let connection = m_streamConnection.get() else {
            return
        }
        let size = getInternalFramebufferSize()
        if size.width() == width && size.height() == height {
            return
        }
        m_hasPreparedForDisplay = false
        setInternalFramebufferSize(width, height)
        if Messages.RemoteGraphicsContextGLCompanion.sendReshape(connection, m_identifier, width, height) != .NoError {
            markContextLost()
        }
    }

    /// Sends the list of draw buffers.
    @cxx
    @implementation
    func drawBuffersBody(_ bufs: consuming WebCore.GCGLLentUInt32s) {
        sendOrLoseContext { connection in
            let values: Span<UInt32> = bufs.span()
            return SpanSenders.sendDrawBuffers(connection, m_identifier, values)
        }
    }

    /// Sends the list of draw buffers, for EXT_draw_buffers.
    @cxx
    @implementation
    func drawBuffersEXTBody(_ bufs: consuming WebCore.GCGLLentUInt32s) {
        sendOrLoseContext { connection in
            let values: Span<UInt32> = bufs.span()
            return SpanSenders.sendDrawBuffersEXT(connection, m_identifier, values)
        }
    }

    /// Sends the attachments of the framebuffer bound to target to invalidate.
    @cxx
    @implementation
    func invalidateFramebufferBody(_ target: UInt32, _ attachments: consuming WebCore.GCGLLentUInt32s) {
        sendOrLoseContext { connection in
            let values: Span<UInt32> = attachments.span()
            return SpanSenders.sendInvalidateFramebuffer(connection, m_identifier, target, values)
        }
    }

    /// Sends the attachments of the framebuffer bound to target to invalidate within a rectangle.
    @cxx
    @implementation
    func invalidateSubFramebufferBody(
        _ target: UInt32,
        _ attachments: consuming WebCore.GCGLLentUInt32s,
        _ x: Int32,
        _ y: Int32,
        _ width: Int32,
        _ height: Int32
    ) {
        sendOrLoseContext { connection in
            let values: Span<UInt32> = attachments.span()
            return SpanSenders.sendInvalidateSubFramebuffer(connection, m_identifier, target, values, x, y, width, height)
        }
    }

    /// Sends a draw of several ranges of vertices, ANGLE_multi_draw's.
    @cxx
    @implementation
    func multiDrawArraysANGLEBody(_ mode: UInt32, _ firsts: consuming WebCore.GCGLLentInt32s, _ counts: consuming WebCore.GCGLLentInt32s) {
        sendOrLoseContext { connection in
            let firstValues: Span<Int32> = firsts.span()
            let countValues: Span<Int32> = counts.span()
            return SpanSenders.sendMultiDrawArraysANGLE(connection, m_identifier, mode, firstValues, countValues)
        }
    }

    /// Sends an instanced draw of several ranges of vertices, ANGLE_multi_draw's.
    @cxx
    @implementation
    func multiDrawArraysInstancedANGLEBody(
        _ mode: UInt32,
        _ firsts: consuming WebCore.GCGLLentInt32s,
        _ counts: consuming WebCore.GCGLLentInt32s,
        _ instanceCounts: consuming WebCore.GCGLLentInt32s
    ) {
        sendOrLoseContext { connection in
            let firstValues: Span<Int32> = firsts.span()
            let countValues: Span<Int32> = counts.span()
            let instanceCountValues: Span<Int32> = instanceCounts.span()
            return SpanSenders.sendMultiDrawArraysInstancedANGLE(
                connection,
                m_identifier,
                mode,
                firstValues,
                countValues,
                instanceCountValues
            )
        }
    }

    /// Sends a draw of several ranges of indices, ANGLE_multi_draw's.
    @cxx
    @implementation
    func multiDrawElementsANGLEBody(
        _ mode: UInt32,
        _ counts: consuming WebCore.GCGLLentInt32s,
        _ offsets: consuming WebCore.GCGLLentInt32s,
        _ type: UInt32
    ) {
        sendOrLoseContext { connection in
            let countValues: Span<Int32> = counts.span()
            let offsetValues: Span<Int32> = offsets.span()
            return SpanSenders.sendMultiDrawElementsANGLE(connection, m_identifier, mode, countValues, offsetValues, type)
        }
    }

    /// Sends an instanced draw of several ranges of indices, ANGLE_multi_draw's.
    @cxx
    @implementation
    func multiDrawElementsInstancedANGLEBody(
        _ mode: UInt32,
        _ counts: consuming WebCore.GCGLLentInt32s,
        _ offsets: consuming WebCore.GCGLLentInt32s,
        _ instanceCounts: consuming WebCore.GCGLLentInt32s,
        _ type: UInt32
    ) {
        sendOrLoseContext { connection in
            let countValues: Span<Int32> = counts.span()
            let offsetValues: Span<Int32> = offsets.span()
            let instanceCountValues: Span<Int32> = instanceCounts.span()
            return SpanSenders.sendMultiDrawElementsInstancedANGLE(
                connection,
                m_identifier,
                mode,
                countValues,
                offsetValues,
                instanceCountValues,
                type
            )
        }
    }

    /// Sends an instanced draw of several ranges of vertices with base instances, ANGLE_base_vertex_base_instance's.
    @cxx
    @implementation
    func multiDrawArraysInstancedBaseInstanceANGLEBody(
        _ mode: UInt32,
        _ firsts: consuming WebCore.GCGLLentInt32s,
        _ counts: consuming WebCore.GCGLLentInt32s,
        _ instanceCounts: consuming WebCore.GCGLLentInt32s,
        _ baseInstances: consuming WebCore.GCGLLentUInt32s
    ) {
        sendOrLoseContext { connection in
            let firstValues: Span<Int32> = firsts.span()
            let countValues: Span<Int32> = counts.span()
            let instanceCountValues: Span<Int32> = instanceCounts.span()
            let baseInstanceValues: Span<UInt32> = baseInstances.span()
            return SpanSenders.sendMultiDrawArraysInstancedBaseInstanceANGLE(
                connection,
                m_identifier,
                mode,
                firstValues,
                countValues,
                instanceCountValues,
                baseInstanceValues
            )
        }
    }

    /// Sends an instanced draw of several ranges of indices with base vertices and instances,
    /// ANGLE_base_vertex_base_instance's.
    @cxx
    @implementation
    func multiDrawElementsInstancedBaseVertexBaseInstanceANGLEBody(
        _ mode: UInt32,
        _ counts: consuming WebCore.GCGLLentInt32s,
        _ offsets: consuming WebCore.GCGLLentInt32s,
        _ instanceCounts: consuming WebCore.GCGLLentInt32s,
        _ baseVertices: consuming WebCore.GCGLLentInt32s,
        _ baseInstances: consuming WebCore.GCGLLentUInt32s,
        _ type: UInt32
    ) {
        sendOrLoseContext { connection in
            let countValues: Span<Int32> = counts.span()
            let offsetValues: Span<Int32> = offsets.span()
            let instanceCountValues: Span<Int32> = instanceCounts.span()
            let baseVertexValues: Span<Int32> = baseVertices.span()
            let baseInstanceValues: Span<UInt32> = baseInstances.span()
            return SpanSenders.sendMultiDrawElementsInstancedBaseVertexBaseInstanceANGLE(
                connection,
                m_identifier,
                mode,
                countValues,
                offsetValues,
                instanceCountValues,
                baseVertexValues,
                baseInstanceValues,
                type
            )
        }
    }

    /// The GPU process created the context, with its state, or failed to.
    @cxx
    @implementation
    func wasCreated(_ initializationState: WebKit.OptionalRemoteGraphicsContextGLInitializationState) {
        guard !isContextLost() else {
            return
        }
        guard let state = Optional(fromCxx: initializationState) else {
            markContextLost()
            return
        }
        assert(!m_didInitialize)
        m_didInitialize = true
        initialize(state)
    }

    /// The GPU process reports the context's memory cost.
    @cxx
    @implementation
    func memoryCostChanged(_ memoryCost: WebKit.RemoteGraphicsContextGLMemoryCost) {
        guard !isContextLost() else {
            return
        }
        let cost = WebKit.RemoteGraphicsContextGLProxy.estimatedMemoryCostFromIPC(memoryCost)
        if Optional(fromCxx: cost) == Optional(fromCxx: m_estimatedMemoryCost) {
            return
        }
        m_estimatedMemoryCost = cost
        didChangeMemoryCost()
    }

    /// Reads data's size of the buffer bound to target, from offset, into data: through shared memory past the inline
    /// limit, a hundred megabytes at a time, and inline otherwise or when the shared memory cannot be made.
    @cxx
    @implementation
    func getBufferSubDataBody(_ target: UInt32, _ offset: Int, _ data: consuming WebCore.GCGLLentMutableBytes) {
        guard !isContextLost(), let connection = m_streamConnection.get() else {
            return
        }
        var destination: MutableSpan<UInt8> = data.span()
        let size = destination.count
        if size == 0 {
            return
        }
        // When changing the inline limit, change the value in RemoteGraphicsContextGL too.
        let inlineSizeLimit = 64 * 1024
        let sharedMemorySizeLimit = 100 * 1024 * 1024
        var sourceOffset = UInt64(bitPattern: Int64(offset))
        var done = 0
        if size > inlineSizeLimit, let replyBuffer = WebCore.SharedMemory.allocate(min(size, sharedMemorySizeLimit)).get() {
            while done < size {
                guard let handle = Optional(fromCxx: replyBuffer.createHandle(.ReadWrite)) else {
                    break
                }
                let transferSize = min(size - done, sharedMemorySizeLimit)
                let reply = Messages.RemoteGraphicsContextGLCompanion.sendGetBufferSubDataSharedMemory(
                    connection,
                    m_identifier,
                    target,
                    sourceOffset,
                    UInt64(transferSize),
                    handle
                )
                if !reply.succeeded {
                    markContextLost()
                    return
                }
                if !reply.valid {
                    return
                }
                let transferBytes = UInt32(transferSize)
                SpanSenders.copyRowsFromSharedMemory(replyBuffer, transferBytes, &destination, done, transferBytes, 1, transferBytes)
                done += transferSize
                sourceOffset &+= UInt64(transferSize)
            }
        }
        while done < size {
            let transferSize = min(size - done, inlineSizeLimit)
            let reply = SpanSenders.sendGetBufferSubDataInline(
                connection,
                m_identifier,
                target,
                sourceOffset,
                &destination,
                done,
                transferSize
            )
            if !reply.succeeded {
                markContextLost()
                return
            }
            if !reply.valid {
                return
            }
            done += transferSize
            sourceOffset &+= UInt64(transferSize)
        }
    }

    /// Reads the pixels of rect into data, whose rows are rowLength groups (or rect's width) wide, padded to alignment:
    /// through shared memory past the inline limit, and inline otherwise or when the shared memory cannot be made.
    @cxx
    @implementation
    func readPixelsBody(
        _ rect: WebCore.IntRect,
        _ format: UInt32,
        _ type: UInt32,
        _ data: consuming WebCore.GCGLLentMutableBytes,
        _ alignment: Int32,
        _ rowLength: Int32,
        _ packReverseRowOrder: Bool
    ) {
        guard !isContextLost(), let connection = m_streamConnection.get() else {
            return
        }
        // Each row of data is [out of bounds on the left][image][out of bounds on the right][rest of rowLength][alignment],
        // and each row of the reply is [image][out of bounds on the right]. The pixels left of or below the origin are out
        // of bounds, and are not touched; the GPU process says which of the others are. The caller has checked that none of
        // this overflows.
        var destination: MutableSpan<UInt8> = data.span()
        let bytesPerGroup = WebCore.GraphicsContextGL.computeBytesPerGroup(format, type)
        let dataWidth = rowLength > 0 ? UInt32(bitPattern: rowLength) : UInt32(bitPattern: rect.width())
        assert(alignment > 0 && alignment & (alignment - 1) == 0)
        let alignmentMask = UInt32(bitPattern: alignment) &- 1
        let dataRowBytes = (dataWidth &* bytesPerGroup &+ alignmentMask) & ~alignmentMask
        var rect = rect
        var outOfBoundsWidth: UInt32 = 0
        var outOfBoundsHeight: UInt32 = 0
        if rect.x() < 0 {
            outOfBoundsWidth = 0 &- UInt32(bitPattern: rect.x())
            let remainingWidth = Int64(rect.width()) + Int64(rect.x())
            rect.setX(0)
            rect.setWidth(remainingWidth > 0 ? Int32(remainingWidth) : 0)
        }
        if rect.y() < 0 {
            outOfBoundsHeight = 0 &- UInt32(bitPattern: rect.y())
            let remainingHeight = Int64(rect.height()) + Int64(rect.y())
            rect.setY(0)
            rect.setHeight(remainingHeight > 0 ? Int32(remainingHeight) : 0)
        }
        let replyRowBytes = UInt32(bitPattern: rect.width()) &* bytesPerGroup
        let replyImageBytes = UInt32(bitPattern: rect.height()) &* replyRowBytes
        var dataOffset = 0
        if !rect.isEmpty() && (outOfBoundsWidth != 0 || outOfBoundsHeight != 0) {
            let skipRowBytes = outOfBoundsWidth &* bytesPerGroup
            dataOffset = Int(dataRowBytes &* outOfBoundsHeight &+ skipRowBytes)
            precondition(dataOffset <= destination.count)
        }
        // When changing the inline limit, change the value in RemoteGraphicsContextGL too.
        let inlineSizeLimit: UInt32 = 64 * 1024
        if replyImageBytes > inlineSizeLimit, let replyBuffer = WebCore.SharedMemory.allocate(Int(replyImageBytes)).get(),
            let handle = Optional(fromCxx: replyBuffer.createHandle(.ReadWrite))
        {
            let reply = Messages.RemoteGraphicsContextGLCompanion.sendReadPixelsSharedMemory(
                connection,
                m_identifier,
                rect,
                format,
                type,
                packReverseRowOrder,
                handle
            )
            if !reply.succeeded {
                markContextLost()
                return
            }
            guard let readArea = Optional(fromCxx: reply.readArea), !readArea.isEmpty() else {
                return
            }
            SpanSenders.copyRowsFromSharedMemory(
                replyBuffer,
                replyRowBytes,
                &destination,
                dataOffset,
                dataRowBytes,
                UInt32(bitPattern: readArea.height()),
                UInt32(bitPattern: readArea.width()) &* bytesPerGroup
            )
            return
        }
        // Swift (6.5.0.113.4) makes no Span overload of this sender, so it takes the span's buffer.
        let sent = destination.withUnsafeMutableBufferPointer { buffer in
            // Safety: the sender writes at most the span's bytes, which the buffer holds during the call.
            unsafe SpanSenders.sendReadPixelsInline(
                connection,
                m_identifier,
                rect,
                format,
                type,
                packReverseRowOrder,
                bytesPerGroup,
                WTF.MutableSpanUInt8(buffer),
                dataOffset,
                dataRowBytes
            )
        }
        if !sent {
            markContextLost()
        }
    }
}

#endif
